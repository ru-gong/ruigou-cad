#include "ugnx/core/brand_identity.h"
#include "ugnx/feature/part_document.h"

#include "ugnx/kernel/curve_surface_ops.h"
#include "ugnx/kernel/modeling_ops.h"
#include "ugnx/kernel/sheet_metal_ops.h"
#include "ugnx/kernel/sync_ops.h"
#include "ugnx/kernel/tessellator.h"
#include "ugnx/sketch/sketch_solver.h"

#include <QUuid>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRep_Tool.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Wire.hxx>
#include <TopExp.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <gp_Pln.hxx>
#include <set>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>
#include <gp_Pnt.hxx>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <limits>
#include <map>
#include <numbers>
#include <mutex>
#include <unordered_set>
#include <nlohmann/json.hpp>
#include <sstream>

namespace ugnx {

namespace {

using json = nlohmann::json;

struct ImportedShapePool {
    std::mutex mutex;
    std::unordered_map<std::uint64_t, BrepBody> shapes;
};

ImportedShapePool& importedShapePool() {
    static ImportedShapePool pool;
    return pool;
}

void detachFeaturePayload(FeatureRecord& feature) {
    if (feature.ownedSketch) feature.ownedSketch = std::make_shared<Sketch>(*feature.ownedSketch);
    if (feature.ownedSheetMetal)
        feature.ownedSheetMetal = std::make_shared<SheetMetalPartModel>(*feature.ownedSheetMetal);
}

json vec2ToJson(const Vec2& v) { return json::array({v.x, v.y}); }
Vec2 jsonToVec2(const json& j, const Vec2& def = {}) {
    if (!j.is_array() || j.size() < 2) return def;
    return {j[0].get<double>(), j[1].get<double>()};
}

json vec3ToJson(const Vec3& v) { return json::array({v.x, v.y, v.z}); }
Vec3 jsonToVec3(const json& j, const Vec3& def = {}) {
    if (!j.is_array() || j.size() < 3) return def;
    return {j[0].get<double>(), j[1].get<double>(), j[2].get<double>()};
}

json csysToJson(const CoordinateSystem& c) {
    return {
        {"origin", vec3ToJson(c.origin)},
        {"xAxis", vec3ToJson(c.xAxis)},
        {"yAxis", vec3ToJson(c.yAxis)},
        {"zAxis", vec3ToJson(c.zAxis)},
    };
}

CoordinateSystem jsonToCsys(const json& j) {
    CoordinateSystem c;
    if (!j.is_object()) return c;
    c.origin = jsonToVec3(j.value("origin", json::array()), c.origin);
    c.xAxis = jsonToVec3(j.value("xAxis", json::array()), c.xAxis).normalized();
    c.yAxis = jsonToVec3(j.value("yAxis", json::array()), c.yAxis).normalized();
    c.zAxis = jsonToVec3(j.value("zAxis", json::array()), c.zAxis).normalized();
    return c;
}

json topoRefToJson(const TopoRef& r, const std::unordered_set<std::uint64_t>& pooledRevisions) {
    json ref = {
        {"bodyFeatureTag", r.bodyFeatureTag},
        {"kind", static_cast<int>(r.kind)},
        {"transientIndex", r.transientIndex},
        {"surfKind", static_cast<int>(r.surfKind)},
        {"curveKind", static_cast<int>(r.curveKind)},
        {"centroid", vec3ToJson(r.centroid)},
        {"direction", vec3ToJson(r.direction)},
        {"characteristicSize", r.characteristicSize},
        {"radius", r.radius},
        {"sceneBodyTag", r.sceneBodyTag},
        {"componentInstanceTag", r.componentInstanceTag},
        {"hasExactPickPoint", r.hasExactPickPoint},
        {"exactPickPoint", vec3ToJson(r.exactPickPoint)},
        {"normalizedBBoxUVW", vec3ToJson(r.normalizedBBoxUVW)},
        {"adjacentCount", r.adjacentCount},
    };
    if (r.hasPickUV) ref["pickUV"] = vec2ToJson(r.pickUV);
    if (pooledRevisions.contains(r.sourceShapeRevision)) ref["sourceShapeRevision"] = r.sourceShapeRevision;
    return ref;
}

TopoRef jsonToTopoRef(const json& j) {
    TopoRef r;
    if (!j.is_object()) return r;
    r.bodyFeatureTag = j.value("bodyFeatureTag", kNullTag);
    r.kind = static_cast<SubshapeKind>(j.value("kind", 2));
    r.transientIndex = j.value("transientIndex", 1);
    r.surfKind = static_cast<AnalyticSurfaceKind>(j.value("surfKind", 0));
    r.curveKind = static_cast<AnalyticCurveKind>(j.value("curveKind", 0));
    r.centroid = jsonToVec3(j.value("centroid", json::array()));
    r.direction = jsonToVec3(j.value("direction", json::array()), {0.0, 0.0, 1.0});
    r.characteristicSize = j.value("characteristicSize", 0.0);
    r.radius = j.value("radius", 0.0);
    r.sceneBodyTag = j.value("sceneBodyTag", kNullTag);
    r.componentInstanceTag = j.value("componentInstanceTag", kNullTag);
    r.hasExactPickPoint = j.value("hasExactPickPoint", false);
    r.exactPickPoint = jsonToVec3(j.value("exactPickPoint", json::array()));
    r.normalizedBBoxUVW = jsonToVec3(j.value("normalizedBBoxUVW", json::array()), {0.5, 0.5, 0.5});
    r.adjacentCount = j.value("adjacentCount", 0);
    r.sourceShapeRevision = j.value("sourceShapeRevision", std::uint64_t{0});
    r.hasPickUV = j.contains("pickUV");
    if (r.hasPickUV) r.pickUV = jsonToVec2(j.at("pickUV"));
    return r;
}

CoordinateSystem buildOrthonormalCsys(const Vec3& origin, const Vec3& zRaw, const Vec3& xHintRaw = {1.0, 0.0, 0.0}) {
    CoordinateSystem cs;
    cs.origin = origin;
    cs.zAxis = (zRaw.lengthSq() > 1e-14) ? zRaw.normalized() : Vec3{0.0, 0.0, 1.0};
    Vec3 xProj = xHintRaw - cs.zAxis * xHintRaw.dot(cs.zAxis);
    if (xProj.lengthSq() < 1e-12) {
        const Vec3 alt = (std::abs(cs.zAxis.z) < 0.9) ? Vec3{0.0, 0.0, 1.0} : Vec3{1.0, 0.0, 0.0};
        xProj = alt - cs.zAxis * alt.dot(cs.zAxis);
    }
    cs.xAxis = xProj.normalized();
    cs.yAxis = cs.zAxis.cross(cs.xAxis).normalized();
    return cs;
}

Vec3 rotateVecAroundAxis(const Vec3& v, const Vec3& unitAxis, double angleRad) {
    const double c = std::cos(angleRad);
    const double s = std::sin(angleRad);
    return v * c + unitAxis.cross(v) * s + unitAxis * (unitAxis.dot(v) * (1.0 - c));
}

std::string toLowerAscii(std::string s) {
    for (char& ch : s) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return s;
}

BooleanMode parseBooleanMode(const json& pj, BooleanMode defaultMode) {
    if (!pj.is_object()) return defaultMode;
    for (const char* key : {"mode", "booleanMode"}) {
        if (!pj.contains(key)) continue;
        const auto& v = pj[key];
        if (v.is_number_integer()) {
            const int iv = v.get<int>();
            if (iv >= 0 && iv <= 3) return static_cast<BooleanMode>(iv);
        } else if (v.is_string()) {
            const std::string sv = toLowerAscii(v.get<std::string>());
            if (sv == "none" || sv == "0" || sv == "create" || sv == "new") return BooleanMode::None;
            if (sv == "unite" || sv == "fuse" || sv == "union" || sv == "add" || sv == "1") return BooleanMode::Unite;
            if (sv == "subtract" || sv == "cut" || sv == "2") return BooleanMode::Subtract;
            if (sv == "intersect" || sv == "common" || sv == "3") return BooleanMode::Intersect;
        }
    }
    return defaultMode;
}

json sketchToJson(const Sketch& sk, const std::unordered_set<std::uint64_t>& pooledRevisions) {
    json pts = json::array();
    for (const auto& p : sk.points()) {
        pts.push_back({{"id", p.id}, {"pos", vec2ToJson(p.pos)}, {"fixed", p.fixed}, {"construction", p.construction}});
    }
    json crvs = json::array();
    for (const auto& c : sk.curves()) {
        crvs.push_back({
            {"id", c.id},
            {"type", static_cast<int>(c.type)},
            {"p1", c.p1}, {"p2", c.p2}, {"p3", c.p3},
            {"splinePoints", c.splinePoints},
            {"radius", c.radius},
            {"minorRadius", c.minorRadius},
            {"rotationRad", c.rotationRad},
            {"construction", c.construction},
        });
    }
    json cons = json::array();
    for (const auto& c : sk.constraints()) {
        cons.push_back({
            {"id", c.id},
            {"kind", static_cast<int>(c.kind)},
            {"entityA", c.entityA}, {"entityB", c.entityB}, {"entityC", c.entityC},
            {"entityAIsPoint", c.entityAIsPoint}, {"entityBIsPoint", c.entityBIsPoint},
            {"auxValue", c.auxValue},
        });
    }
    json dims = json::array();
    for (const auto& d : sk.dimensions()) {
        dims.push_back({
            {"id", d.id},
            {"kind", static_cast<int>(d.kind)},
            {"entityA", d.entityA}, {"entityB", d.entityB},
            {"entityAIsPoint", d.entityAIsPoint}, {"entityBIsPoint", d.entityBIsPoint},
            {"value", d.value},
            {"expressionName", d.expressionName},
            {"formulaText", d.formulaText},
            {"labelOffsetUV", vec2ToJson(d.labelOffsetUV)},
            {"referenceOnly", d.referenceOnly},
        });
    }
    return {
        {"attachedToFace", sk.attachment().attachedToFace},
        {"hostFaceRef", topoRefToJson(sk.attachment().hostFaceRef, pooledRevisions)},
        {"frame", csysToJson(sk.plane())},
        {"points", pts},
        {"curves", crvs},
        {"constraints", cons},
        {"dimensions", dims},
    };
}

std::shared_ptr<Sketch> jsonToSketch(const json& j) {
    auto sk = std::make_shared<Sketch>();
    if (!j.is_object()) return sk;
    sk->attachment().attachedToFace = j.value("attachedToFace", false);
    if (j.contains("hostFaceRef")) sk->attachment().hostFaceRef = jsonToTopoRef(j["hostFaceRef"]);
    if (j.contains("frame")) sk->setPlane(jsonToCsys(j["frame"]));

    int maxId = 1;
    for (const auto& pj : j.value("points", json::array())) {
        SketchPointEntity p;
        p.id = pj.value("id", maxId++);
        p.pos = jsonToVec2(pj.value("pos", json::array()));
        p.fixed = pj.value("fixed", false);
        p.construction = pj.value("construction", false);
        sk->pointsMut().push_back(p);
    }
    for (const auto& cj : j.value("curves", json::array())) {
        SketchCurveEntity c;
        c.id = cj.value("id", maxId++);
        c.type = static_cast<SketchCurveType>(cj.value("type", 0));
        c.p1 = cj.value("p1", 0);
        c.p2 = cj.value("p2", 0);
        c.p3 = cj.value("p3", 0);
        c.splinePoints = cj.value("splinePoints", std::vector<int>{});
        c.radius = cj.value("radius", 10.0);
        c.minorRadius = cj.value("minorRadius", 5.0);
        c.rotationRad = cj.value("rotationRad", 0.0);
        c.construction = cj.value("construction", false);
        sk->curvesMut().push_back(c);
    }
    for (const auto& cj : j.value("constraints", json::array())) {
        SketchConstraint c;
        c.id = cj.value("id", maxId++);
        c.kind = static_cast<SketchConstraintKind>(cj.value("kind", 0));
        c.entityA = cj.value("entityA", 0);
        c.entityB = cj.value("entityB", 0);
        c.entityC = cj.value("entityC", 0);
        c.entityAIsPoint = cj.value("entityAIsPoint", true);
        c.entityBIsPoint = cj.value("entityBIsPoint", true);
        c.auxValue = cj.value("auxValue", 0.0);
        sk->constraintsMut().push_back(c);
    }
    for (const auto& dj : j.value("dimensions", json::array())) {
        SketchDimension d;
        d.id = dj.value("id", maxId++);
        d.kind = static_cast<SketchDimensionKind>(dj.value("kind", 0));
        d.entityA = dj.value("entityA", 0);
        d.entityB = dj.value("entityB", 0);
        d.entityAIsPoint = dj.value("entityAIsPoint", true);
        d.entityBIsPoint = dj.value("entityBIsPoint", true);
        d.value = dj.value("value", 20.0);
        d.expressionName = dj.value("expressionName", "");
        d.formulaText = dj.value("formulaText", "");
        d.labelOffsetUV = jsonToVec2(dj.value("labelOffsetUV", json::array()), {0.0, 8.0});
        d.referenceOnly = dj.value("referenceOnly", false);
        sk->dimensionsMut().push_back(d);
    }
    return sk;
}

json sheetMetalToJson(const SheetMetalPartModel& sm) {
    json tab = json::array();
    for (const auto& v : sm.baseTabPolygonUV) tab.push_back(vec2ToJson(v));
    json fls = json::array();
    for (const auto& f : sm.flanges) {
        fls.push_back({
            {"id", f.id}, {"edgeSideIndex", f.edgeSideIndex},
            {"edgeStartUV", vec2ToJson(f.edgeStartUV)},
            {"edgeEndUV", vec2ToJson(f.edgeEndUV)},
            {"lengthMm", f.lengthMm},
            {"bendAngleDeg", f.bendAngleDeg},
            {"widthRatio", f.widthRatio},
            {"inset", static_cast<int>(f.inset)},
            {"hasHem", f.hasHem}, {"hemLengthMm", f.hemLengthMm},
            {"hasJog", f.hasJog}, {"jogOffsetMm", f.jogOffsetMm},
            {"parentFlangeIndex", f.parentFlangeIndex}, {"parentEdgeSlot", f.parentEdgeSlot},
        });
    }
    json cuts = json::array();
    for (const auto& c : sm.cutouts) {
        cuts.push_back({
            {"centerUV", vec2ToJson(c.centerUV)},
            {"circular", c.circular},
            {"diameterOrWidthMm", c.diameterOrWidthMm},
            {"heightMm", c.heightMm},
        });
    }
    json ffs = json::array();
    for (const auto& b : sm.formedFeatures) {
        ffs.push_back({
            {"kind", static_cast<int>(b.kind)},
            {"startUV", vec2ToJson(b.startUV)},
            {"endUV", vec2ToJson(b.endUV)},
            {"widthOrDiaMm", b.widthOrDiaMm},
            {"depthMm", b.depthMm},
        });
    }
    json bends = json::array();
    for (const auto& bend : sm.sketchedBends) {
        bends.push_back({{"lineStartUV", vec2ToJson(bend.lineStartUV)}, {"lineEndUV", vec2ToJson(bend.lineEndUV)},
                         {"bendAngleDeg", bend.bendAngleDeg}, {"bendPositiveSide", bend.bendPositiveSide}});
    }
    json corners = json::array();
    for (const auto& corner : sm.closedCorners) {
        corners.push_back({{"flangeIndexA", corner.flangeIndexA}, {"flangeIndexB", corner.flangeIndexB},
                           {"gapMm", corner.gapMm}, {"overlapType", corner.overlapType}});
    }
    return {
        {"sketchedBends", bends}, {"closedCorners", corners}, {"activeBendReplayStep", sm.activeBendReplayStep},
        {"thicknessMm", sm.prefs.thicknessMm},
        {"innerBendRadiusMm", sm.prefs.innerBendRadiusMm},
        {"neutralKFactor", sm.prefs.neutralKFactor},
        {"reliefWidthMm", sm.prefs.reliefWidthMm},
        {"reliefDepthMm", sm.prefs.reliefDepthMm},
        {"basePlane", csysToJson(sm.basePlane)},
        {"baseTabPolygonUV", tab},
        {"flanges", fls},
        {"cutouts", cuts},
        {"formedFeatures", ffs},
        {"breakCornerRadiusMm", sm.breakCornerRadiusMm},
        {"currentlyUnbent", sm.currentlyUnbent},
    };
}

std::shared_ptr<SheetMetalPartModel> jsonToSheetMetal(const json& j) {
    auto sm = std::make_shared<SheetMetalPartModel>();
    if (!j.is_object()) return sm;
    sm->prefs.thicknessMm = j.value("thicknessMm", 1.5);
    sm->prefs.innerBendRadiusMm = j.value("innerBendRadiusMm", 1.5);
    sm->prefs.neutralKFactor = j.value("neutralKFactor", 0.44);
    sm->prefs.reliefWidthMm = j.value("reliefWidthMm", 1.5);
    sm->prefs.reliefDepthMm = j.value("reliefDepthMm", 2.0);
    if (j.contains("basePlane")) sm->basePlane = jsonToCsys(j["basePlane"]);
    for (const auto& v : j.value("baseTabPolygonUV", json::array())) {
        sm->baseTabPolygonUV.push_back(jsonToVec2(v));
    }
    for (const auto& fj : j.value("flanges", json::array())) {
        FlangeSpec f;
        f.id = fj.value("id", "");
        f.edgeSideIndex = fj.value("edgeSideIndex", 0);
        f.edgeStartUV = jsonToVec2(fj.value("edgeStartUV", json::array()));
        f.edgeEndUV = jsonToVec2(fj.value("edgeEndUV", json::array()));
        f.lengthMm = fj.value("lengthMm", 25.0);
        f.bendAngleDeg = fj.value("bendAngleDeg", 90.0);
        f.widthRatio = fj.value("widthRatio", 1.0);
        f.inset = static_cast<FlangeInsetMode>(fj.value("inset", 0));
        f.hasHem = fj.value("hasHem", false);
        f.hemLengthMm = fj.value("hemLengthMm", 6.0);
        f.hasJog = fj.value("hasJog", false);
        f.jogOffsetMm = fj.value("jogOffsetMm", 8.0);
        f.parentFlangeIndex = fj.value("parentFlangeIndex", -1);
        f.parentEdgeSlot = fj.value("parentEdgeSlot", 0);
        sm->flanges.push_back(f);
    }
    for (const auto& cj : j.value("cutouts", json::array())) {
        SheetCutoutSpec c;
        c.centerUV = jsonToVec2(cj.value("centerUV", json::array()));
        c.circular = cj.value("circular", true);
        c.diameterOrWidthMm = cj.value("diameterOrWidthMm", 8.0);
        c.heightMm = cj.value("heightMm", 8.0);
        sm->cutouts.push_back(c);
    }
    for (const auto& bj : j.value("formedFeatures", json::array())) {
        SheetBeadOrDimpleSpec b;
        b.kind = static_cast<SheetBeadOrDimpleSpec::Kind>(bj.value("kind", 0));
        b.startUV = jsonToVec2(bj.value("startUV", json::array()));
        b.endUV = jsonToVec2(bj.value("endUV", json::array()));
        b.widthOrDiaMm = bj.value("widthOrDiaMm", 10.0);
        b.depthMm = bj.value("depthMm", 3.0);
        sm->formedFeatures.push_back(b);
    }
    sm->breakCornerRadiusMm = j.value("breakCornerRadiusMm", 0.0);
    sm->currentlyUnbent = j.value("currentlyUnbent", false);
    sm->activeBendReplayStep = j.value("activeBendReplayStep", -1);
    for (const auto& item : j.value("sketchedBends", json::array())) {
        SheetSketchedBendSpec bend;
        bend.lineStartUV = jsonToVec2(item.value("lineStartUV", json::array()), bend.lineStartUV);
        bend.lineEndUV = jsonToVec2(item.value("lineEndUV", json::array()), bend.lineEndUV);
        bend.bendAngleDeg = item.value("bendAngleDeg", bend.bendAngleDeg);
        bend.bendPositiveSide = item.value("bendPositiveSide", bend.bendPositiveSide);
        sm->sketchedBends.push_back(bend);
    }
    for (const auto& item : j.value("closedCorners", json::array())) {
        ClosedCornerSpec corner;
        corner.flangeIndexA = item.value("flangeIndexA", corner.flangeIndexA);
        corner.flangeIndexB = item.value("flangeIndexB", corner.flangeIndexB);
        corner.gapMm = item.value("gapMm", corner.gapMm);
        corner.overlapType = item.value("overlapType", corner.overlapType);
        sm->closedCorners.push_back(corner);
    }
    return sm;
}

double evalParamExpr(const json& pj, const char* key, const ExpressionTable& exprs, double fallback) {
    if (!pj.is_object() || !pj.contains(key)) return fallback;
    const auto& v = pj[key];
    if (v.is_number()) return v.get<double>();
    if (v.is_string()) {
        auto r = exprs.evaluateFormula(v.get<std::string>());
        if (!r.ok()) throw std::invalid_argument(std::string(key) + ": " + r.message);
        return *r.value;
    }
    return fallback;
}

bool featureScope(const json& params) {
    return params.value("patternScope", params.contains("sourceFeatureTag") || params.contains("featureTags")
        ? std::string("feature") : std::string("body")) == "feature";
}

RigidTransform faceTransform(const json& params, const ExpressionTable& expressions) {
    if (params.contains("transform")) {
        const auto& matrix = params.at("transform");
        const auto t = matrix.at("trans").get<std::array<double, 3>>();
        return {matrix.at("rot").get<std::array<double, 9>>(), {t[0], t[1], t[2]}};
    }
    const Vec3 delta = jsonToVec3(params.value("deltaXYZ", json::array()),
                                  params.contains("angleDeg") ? Vec3{} : Vec3{10, 0, 0});
    const double radians = evalParamExpr(params, "angleDeg", expressions, 0) * std::numbers::pi / 180;
    const Vec3 axis = jsonToVec3(params.value("axisDir", json::array()), {0, 0, 1});
    if (radians != 0 && axis.lengthSq() < 1e-16) throw std::invalid_argument("Rotation axis is zero");
    return RigidTransform::translation(delta).compose(RigidTransform::axisAngle(
        jsonToVec3(params.value("axisOrigin", json::array())), axis, radians));
}

BrepBody compoundOf(const std::vector<BrepBody>& parts) {
    if (parts.empty()) throw std::invalid_argument("No geometry to combine");
    if (parts.size() == 1) return parts.front();
    BRep_Builder builder;
    TopoDS_Compound compound;
    builder.MakeCompound(compound);
    for (const auto& part : parts) builder.Add(compound, part.shape());
    return BrepBody(compound);
}

std::vector<SafeTag> patternSources(const json& params, const FeatureRecord& rec) {
    auto tags = params.value("featureTags", std::vector<SafeTag>{});
    auto source = params.value("sourceFeatureTag", kNullTag);
    if (source && std::find(tags.begin(), tags.end(), source) == tags.end()) tags.push_back(source);
    const bool pickedFaces = std::any_of(rec.topoRefs.begin(), rec.topoRefs.end(),
        [](const auto& ref) { return ref.kind == SubshapeKind::Face; });
    if (tags.empty() && !pickedFaces && !params.contains("faceIndices")) {
        for (auto parent : rec.parentTags) {
            if (parent != params.value("targetBodyTag", kNullTag) && parent != params.value("pathTag", kNullTag) &&
                parent != params.value("datumTag", kNullTag)) tags.push_back(parent);
        }
    }
    return tags;
}

BrepBody datumFace(const CoordinateSystem& frame, double size) {
    gp_Pln plane(gp_Pnt(frame.origin.x, frame.origin.y, frame.origin.z),
                 gp_Dir(frame.zAxis.x, frame.zAxis.y, frame.zAxis.z));
    return BrepBody(BRepBuilderAPI_MakeFace(plane, -size, size, -size, size).Face());
}

} // namespace

// ============================================================================
// PartDocument Implementation
// ============================================================================
PartDocument::PartDocument() {
    resetNewPart("model1", true);
}

PartDocument::PartDocument(std::string partName, UnitSystem units)
    : partName_(std::move(partName)) {
    expressions_.setUnitSystem(units);
    resetNewPart(partName_, true);
}

void PartDocument::regeneratePrototypeUuid() {
    prototypeUuid_ = QUuid::createUuid().toString(QUuid::Id128).toStdString();
}

void PartDocument::setPrototypeUuid(const std::string& uuid) {
    if (uuid.empty()) regeneratePrototypeUuid();
    else prototypeUuid_ = uuid;
}

void PartDocument::resetNewPart(const std::string& name, bool createDefaultDatumCsys) {
    regeneratePrototypeUuid();
    materialId_ = "steel_45";
    materialSource_ = MaterialSource::DefaultAssumed;
    partName_ = name;
    filePath_.clear();
    expressions_.clear();
    layers_ = LayerManager{};
    wcs_ = CoordinateSystem::worldXY();
    wcsVisible_ = false;
    undo_.clear();
    meshCache_.clear();
    features_.clear();
    rollbackIndex_ = -1;
    activeBodies_.clear();
    activeDatums_.clear();
    pmiAnnotations_.clear();
    nextTag_ = 100;

    if (createDefaultDatumCsys) {
        FeatureRecord csysRec;
        csysRec.tag = allocateTag();
        csysRec.timestampOrder = 0;
        csysRec.kind = FeatureKind::DatumCsys;
        csysRec.name = "基准坐标系 (0)";
        csysRec.paramsJson = csysToJson(CoordinateSystem::worldXY()).dump();
        features_.push_back(std::move(csysRec));
        regenerateAll(nullptr);
    }
}

BoundingBox3D PartDocument::computeGeometryBounds() const {
    auto accumulate = [this](bool solidsOnly) {
        BoundingBox3D box;
        for (const auto& b : activeBodies_) {
            if (b.brep.isNull()) continue;
            if (solidsOnly && (b.isSheet || b.isCurve)) continue;
            const BoundingBox3D bb = b.mesh.bounds.valid() ? b.mesh.bounds : b.brep.boundingBox();
            if (bb.valid()) box.expand(bb);
        }
        return box;
    };
    BoundingBox3D box = accumulate(true);
    if (!box.valid()) box = accumulate(false);
    return box;
}

std::optional<Vec3> PartDocument::computeGeometryCenter() const {
    const BoundingBox3D box = computeGeometryBounds();
    if (!box.valid()) return std::nullopt;
    return box.center();
}

bool PartDocument::setPrimaryDatumCsysFrame(const CoordinateSystem& csys) {
    FeatureRecord* targetRec = nullptr;
    for (auto& f : features_) {
        if (f.kind == FeatureKind::DatumCsys && !f.suppressed) {
            targetRec = &f;
            break;
        }
    }
    if (!targetRec) {
        FeatureRecord csysRec;
        csysRec.tag = allocateTag();
        csysRec.timestampOrder = 0;
        csysRec.kind = FeatureKind::DatumCsys;
        csysRec.name = "基准坐标系 (0)";
        csysRec.paramsJson = nlohmann::json{{"csys", csysToJson(csys)}}.dump();
        features_.insert(features_.begin(), std::move(csysRec));
        for (std::size_t i = 0; i < features_.size(); ++i) {
            features_[i].timestampOrder = static_cast<int>(i);
        }
        if (rollbackIndex_ >= 0) ++rollbackIndex_;
        DatumObject d;
        d.featureTag = features_.front().tag;
        d.kind = FeatureKind::DatumCsys;
        d.name = features_.front().name;
        d.csys = csys;
        activeDatums_.insert(activeDatums_.begin(), d);
    } else {
        auto pj = nlohmann::json::parse(targetRec->paramsJson, nullptr, false);
        if (!pj.is_object()) pj = nlohmann::json::object();
        if (pj.contains("csys")) pj["csys"] = csysToJson(csys);
        else pj = csysToJson(csys);
        targetRec->paramsJson = pj.dump();
        bool updatedActive = false;
        for (auto& d : activeDatums_) {
            if (d.featureTag == targetRec->tag) {
                d.csys = csys;
                updatedActive = true;
                break;
            }
        }
        if (!updatedActive) {
            DatumObject d;
            d.featureTag = targetRec->tag;
            d.kind = FeatureKind::DatumCsys;
            d.name = targetRec->name;
            d.csys = csys;
            activeDatums_.insert(activeDatums_.begin(), d);
        }
    }
    wcs_ = csys;
    return true;
}

bool PartDocument::recenterDefaultDatumCsysToGeometry(bool onlyIfUntouchedOrigin) {
    const auto center = computeGeometryCenter();
    if (!center) return false;
    CoordinateSystem frame = CoordinateSystem::worldXY();
    for (const auto& d : activeDatums_) {
        if (d.kind == FeatureKind::DatumCsys) {
            if (onlyIfUntouchedOrigin && d.csys.origin.lengthSq() > 1e-9) return false;
            frame = d.csys;
            break;
        }
    }
    frame.origin = *center;
    return setPrimaryDatumCsysFrame(frame);
}

SafeTag PartDocument::addFeature(FeatureRecord rec, bool regenerateNow) {
    if (rec.tag == kNullTag) rec.tag = allocateTag();
    else if (findFeature(rec.tag)) return kNullTag;
    else if (rec.tag >= nextTag_) nextTag_ = rec.tag + 1;
    rec.timestampOrder = static_cast<int>(features_.size());

    // If rollback bar was active, insert right after rollbackIndex_ just like real NX!
    if (rollbackIndex_ >= 0 && rollbackIndex_ + 1 < static_cast<int>(features_.size())) {
        features_.insert(features_.begin() + rollbackIndex_ + 1, std::move(rec));
        ++rollbackIndex_;
        for (std::size_t i = 0; i < features_.size(); ++i) {
            features_[i].timestampOrder = static_cast<int>(i);
        }
        const SafeTag insertedTag = features_[rollbackIndex_].tag;
        if (regenerateNow && regenerateAll(nullptr) != ErrorCode::Ok) return kNullTag;
        return insertedTag;
    }

    const SafeTag tag = rec.tag;
    features_.push_back(std::move(rec));
    if (rollbackIndex_ >= 0) rollbackIndex_ = static_cast<int>(features_.size()) - 1;
    if (regenerateNow && regenerateAll(nullptr) != ErrorCode::Ok) return kNullTag;
    return tag;
}

// Regenerate against detached editable payloads. Do not copy the journal or
// tessellations into the transaction, and never replay a failed edit to undo it.
PartDocument PartDocument::detachedHistory() const {
    PartDocument candidate;
    candidate.nextTag_ = nextTag_;
    candidate.expressions_ = expressions_;
    candidate.rollbackIndex_ = rollbackIndex_;
    candidate.features_ = features_;
    for (auto& feature : candidate.features_) detachFeaturePayload(feature);
    return candidate;
}

PartDocument::PartDocument(const PartDocument& other) : PartDocument(other.detachedHistory()) {
    partName_ = other.partName_;
    materialId_ = other.materialId_;
    materialSource_ = other.materialSource_;
    layers_ = other.layers_;
    wcs_ = other.wcs_;
    wcsVisible_ = other.wcsVisible_;
    pmiAnnotations_ = other.pmiAnnotations_;
    activeBodies_ = other.activeBodies_;
    activeDatums_ = other.activeDatums_;
}

PartDocument& PartDocument::operator=(const PartDocument& other) {
    if (&other != this) *this = PartDocument(other);
    return *this;
}

std::shared_ptr<PartDocument> PartDocument::cloneIndependentVariant() const {
    return std::make_shared<PartDocument>(*this);
}

void PartDocument::commitRegeneratedState(PartDocument&& candidate) {
    nextTag_ = candidate.nextTag_;
    rollbackIndex_ = candidate.rollbackIndex_;
    expressions_ = std::move(candidate.expressions_);
    features_ = std::move(candidate.features_);
    activeBodies_ = std::move(candidate.activeBodies_);
    activeDatums_ = std::move(candidate.activeDatums_);
    meshCache_ = std::move(candidate.meshCache_);
}

Result<SafeTag> PartDocument::addFeatureAtomic(FeatureRecord rec) {
    auto candidate = detachedHistory();
    detachFeaturePayload(rec);
    const SafeTag tag = candidate.addFeature(std::move(rec), false);
    if (!tag) return Result<SafeTag>::failure(ErrorCode::InvalidInput, "特征标识重复");
    std::string error;
    const auto code = candidate.regenerateAll(&error);
    if (code != ErrorCode::Ok) return Result<SafeTag>::failure(code, std::move(error));
    commitRegeneratedState(std::move(candidate));
    return Result<SafeTag>::success(tag);
}

ErrorCode PartDocument::updateFeatureAtomic(SafeTag featureTag, const std::string& newParamsJson,
                                            std::string* errorOut) {
    auto candidate = detachedHistory();
    if (!candidate.updateFeature(featureTag, newParamsJson, {}, false)) {
        if (errorOut) *errorOut = "特征不存在或参数无效";
        return ErrorCode::InvalidInput;
    }
    const auto code = candidate.regenerateAll(errorOut);
    if (code != ErrorCode::Ok) return code;
    if (!candidate.findFeature(featureTag)->upToDate) {
        if (errorOut) *errorOut = "特征位于回滚条之后，无法验证修改";
        return ErrorCode::InvalidInput;
    }
    commitRegeneratedState(std::move(candidate));
    return ErrorCode::Ok;
}

bool PartDocument::updateFeature(
    SafeTag featureTag,
    const std::string& newParamsJson,
    const std::vector<TopoRef>& newTopoRefs,
    bool regenerateNow) {
    auto* f = findFeature(featureTag);
    if (!f) return false;
    if (f->kind == FeatureKind::TransformBody || f->kind == FeatureKind::UnsewSheets ||
        f->kind == FeatureKind::ConvertSolidToSheetMetal) {
        auto params = json::parse(newParamsJson, nullptr, false);
        if (!params.is_object()) return false;
        const auto previous = json::parse(f->paramsJson, nullptr, false);
        const char* retained = f->kind == FeatureKind::ConvertSolidToSheetMetal ? "recognizedSheetMetal" :
                               f->kind == FeatureKind::UnsewSheets ? "sheetBodyTags" : "additionalCopyTags";
        if (previous.contains(retained)) params[retained] = previous[retained];
        f->paramsJson = params.dump();
    } else {
        f->paramsJson = newParamsJson;
    }
    if (!newTopoRefs.empty()) f->topoRefs = newTopoRefs;
    return !regenerateNow || regenerateAll(nullptr) == ErrorCode::Ok;
}

bool PartDocument::deleteFeature(SafeTag featureTag, bool regenerateNow) {
    auto it = std::find_if(features_.begin(), features_.end(),
        [featureTag](const FeatureRecord& r) { return r.tag == featureTag; });
    if (it == features_.end()) return false;
    if (it->kind == FeatureKind::DatumCsys && it == features_.begin()) {
        return false; // Root Datum CSYS(0) is permanent in NX
    }
    features_.erase(it);
    for (std::size_t i = 0; i < features_.size(); ++i) {
        features_[i].timestampOrder = static_cast<int>(i);
    }
    if (rollbackIndex_ >= static_cast<int>(features_.size())) {
        rollbackIndex_ = -1;
    }
    if (regenerateNow) regenerateAll(nullptr);
    return true;
}

bool PartDocument::setFeatureSuppressed(SafeTag featureTag, bool suppressed, bool regenerateNow) {
    auto* f = findFeature(featureTag);
    if (!f) return false;
    f->suppressed = suppressed;
    if (regenerateNow) regenerateAll(nullptr);
    return true;
}

bool PartDocument::setFeatureSuppressExpression(SafeTag tag, const std::string& formula, bool regenerateNow) {
    auto* feature = findFeature(tag);
    if (!feature || (!formula.empty() && !expressions_.evaluateFormula(formula).ok())) return false;
    feature->suppressExpression = formula;
    feature->upToDate = false;
    return !regenerateNow || regenerateAll(nullptr) == ErrorCode::Ok;
}

void PartDocument::setFeaturesGroup(const std::vector<SafeTag>& tags, const std::string& group) {
    for (SafeTag tag : tags) if (auto* feature = findFeature(tag)) feature->groupName = group;
}

bool PartDocument::reorderFeature(SafeTag featureTag, int newIndex, bool regenerateNow) {
    int oldIndex = -1;
    for (int i = 0; i < static_cast<int>(features_.size()); ++i) {
        if (features_[i].tag == featureTag) { oldIndex = i; break; }
    }
    if (oldIndex <= 0 || newIndex <= 0 || newIndex >= static_cast<int>(features_.size()) || oldIndex == newIndex) {
        return false;
    }
    for (int i = std::min(oldIndex, newIndex); i <= std::max(oldIndex, newIndex); ++i) {
        if (i == oldIndex) continue;
        const auto& parentTags = oldIndex > newIndex ? features_[oldIndex].parentTags : features_[i].parentTags;
        const auto parent = oldIndex > newIndex ? features_[i].tag : featureTag;
        if (std::find(parentTags.begin(), parentTags.end(), parent) != parentTags.end()) return false;
    }
    FeatureRecord moved = std::move(features_[oldIndex]);
    features_.erase(features_.begin() + oldIndex);
    features_.insert(features_.begin() + newIndex, std::move(moved));
    for (std::size_t i = 0; i < features_.size(); ++i) {
        features_[i].timestampOrder = static_cast<int>(i);
    }
    if (regenerateNow) regenerateAll(nullptr);
    return true;
}

void PartDocument::setRollbackIndex(int index, bool regenerateNow) {
    rollbackIndex_ = index;
    if (regenerateNow) regenerateAll(nullptr);
}

FeatureRecord* PartDocument::findFeature(SafeTag tag) {
    for (auto& f : features_) {
        if (f.tag == tag) return &f;
    }
    return nullptr;
}

const FeatureRecord* PartDocument::findFeature(SafeTag tag) const {
    for (const auto& f : features_) {
        if (f.tag == tag) return &f;
    }
    return nullptr;
}

const SceneBodyObject* PartDocument::findBody(SafeTag bodyTag) const {
    for (const auto& b : activeBodies_) {
        if (b.bodyTag == bodyTag) return &b;
    }
    return nullptr;
}

SceneBodyObject* PartDocument::findBodyMut(SafeTag bodyTag) {
    for (auto& b : activeBodies_) {
        if (b.bodyTag == bodyTag) return &b;
    }
    return nullptr;
}

const SceneBodyObject* PartDocument::primarySolidBody() const {
    for (const auto& b : activeBodies_) {
        if (!b.isSheet && !b.isCurve && !b.brep.isNull()) return &b;
    }
    return activeBodies_.empty() ? nullptr : &activeBodies_.front();
}

// ============================================================================
// Full Parametric FREC Regeneration Pipeline
// ============================================================================
struct PartDocument::BodyUse {
    std::set<SafeTag> read, consumed;
};

bool PartDocument::removeParameters(const std::vector<SafeTag>& targetBodyTags) {
    std::vector<BodyUse> uses;
    if (regenerateWithBodyUses(nullptr, &uses) != ErrorCode::Ok) return false;
    std::set<SafeTag> selected(targetBodyTags.begin(), targetBodyTags.end());
    if (selected.empty()) for (const auto& b : activeBodies_) if (!b.isCurve) selected.insert(b.bodyTag);
    if (selected.empty()) return false;
    for (auto tag : selected) if (!findBody(tag) || findBody(tag)->isCurve) return false;

    const int last = rollbackIndex_ < 0 ? static_cast<int>(features_.size()) - 1
        : std::min(rollbackIndex_, static_cast<int>(features_.size()) - 1);
    std::vector<bool> keep(features_.size(), true);
    std::set<SafeTag> neededBodies, neededFeatures, foldedParents;
    const bool allSolids = std::all_of(activeBodies_.begin(), activeBodies_.end(),
        [&](const auto& body) { return body.isCurve || selected.contains(body.bodyTag); });
    for (const auto& b : activeBodies_) if (!selected.contains(b.bodyTag)) neededBodies.insert(b.bodyTag);
    // Walk the evaluated body versions backwards. A split, copy or boolean may have
    // inputs shared by a surviving branch, even in legacy records without parentTags.
    for (int i = static_cast<int>(features_.size()) - 1; i >= 0; --i) {
        const auto& f = features_[i];
        std::set<SafeTag> parents(f.parentTags.begin(), f.parentTags.end());
        auto params = json::parse(f.paramsJson, nullptr, false);
        if (params.is_object()) {
            for (const auto& [key, value] : params.items()) {
                if (key.ends_with("Tag") && value.is_number_unsigned()) parents.insert(value.get<SafeTag>());
                if (key == "featureTags" && value.is_array()) for (const auto& tag : value)
                    if (tag.is_number_unsigned()) parents.insert(tag.get<SafeTag>());
            }
        }
        for (const auto& ref : f.topoRefs) parents.insert(ref.bodyFeatureTag);
        if (i <= last && !neededFeatures.contains(f.tag)) {
            if (!f.producedBodyTags.empty()) {
                keep[i] = std::any_of(f.producedBodyTags.begin(), f.producedBodyTags.end(),
                    [&](SafeTag tag) { return neededBodies.contains(tag); });
            } else if (f.kind == FeatureKind::Sketch) {
                keep[i] = !foldedParents.contains(f.tag);
            } else if ((f.suppressed || !f.suppressExpression.empty()) && f.kind != FeatureKind::FeatureGroup &&
                       f.kind != FeatureKind::DatumCsys && f.kind != FeatureKind::DatumPlane && f.kind != FeatureKind::DatumAxis) {
                keep[i] = f.kind == FeatureKind::Curve3D || (!allSolids && (!params.is_object() ||
                    !selected.contains(params.value("targetBodyTag", kNullTag))));
            }
        }
        if (keep[i]) {
            neededFeatures.insert(parents.begin(), parents.end());
            for (auto tag : f.producedBodyTags) neededBodies.erase(tag);
            neededBodies.insert(uses[i].read.begin(), uses[i].read.end());
        } else foldedParents.insert(parents.begin(), parents.end());
    }

    const auto oldNextTag = nextTag_;
    const auto oldRollback = rollbackIndex_;
    std::map<int, std::vector<FeatureRecord>> inserts;
    std::set<SafeTag> reserved;
    for (size_t i = 0; i < features_.size(); ++i) if (keep[i]) reserved.insert(features_[i].tag);
    std::set<SafeTag> expected;
    for (const auto& body : activeBodies_) {
        expected.insert(body.bodyTag);
        if (!selected.contains(body.bodyTag)) continue;
        int position = -1;
        for (int i = 0; i <= last; ++i) {
            const auto& outputs = features_[i].producedBodyTags;
            const bool writes = std::find(outputs.begin(), outputs.end(), body.bodyTag) != outputs.end();
            if ((position < 0 && writes) || (keep[i] && (writes || uses[i].read.contains(body.bodyTag)))) position = i;
        }
        if (position < 0) { nextTag_ = oldNextTag; return false; }
        FeatureRecord frozen;
        frozen.tag = body.bodyTag;
        while (reserved.contains(frozen.tag) || (frozen.tag != body.bodyTag && findBody(frozen.tag))) frozen.tag = allocateTag();
        reserved.insert(frozen.tag);
        if (frozen.tag >= nextTag_) nextTag_ = frozen.tag + 1;
        frozen.kind = FeatureKind::ImportedBody;
        frozen.name = body.name;
        if (const auto* owner = findFeature(body.ownerFeatureTag)) frozen.groupName = owner->groupName;
        frozen.importedSourceBody = body.brep;
        frozen.paramsJson = json{{"bodyTag", body.bodyTag}}.dump();
        inserts[position].push_back(std::move(frozen));
    }

    // Retire any construction tool which was kept for a shared branch but consumed in the folded history.
    std::set<SafeTag> live;
    for (int i = 0; i <= last; ++i) {
        if (keep[i]) {
            for (auto tag : uses[i].consumed) live.erase(tag);
            live.insert(features_[i].producedBodyTags.begin(), features_[i].producedBodyTags.end());
        }
    }
    std::vector<SafeTag> retired;
    for (auto tag : live) if (!expected.contains(tag)) retired.push_back(tag);
    if (!retired.empty()) {
        auto& imports = inserts.rbegin()->second;
        auto cleanup = std::move(imports.back());
        imports.pop_back();
        auto params = json::parse(cleanup.paramsJson);
        params["retiredBodyTags"] = retired;
        cleanup.paramsJson = params.dump();
        inserts[last].push_back(std::move(cleanup));
    }

    std::map<SafeTag, BrepBody> preserved;
    for (const auto& body : activeBodies_) if (!selected.contains(body.bodyTag)) preserved.emplace(body.bodyTag, body.brep);
    auto original = std::move(features_);
    int replayEnd = -1;
    for (int i = 0; i < static_cast<int>(original.size()); ++i) {
        if (keep[i]) features_.push_back(original[i]);
        if (auto it = inserts.find(i); it != inserts.end())
            for (auto& frozen : it->second) features_.push_back(std::move(frozen));
        if (i == last) replayEnd = static_cast<int>(features_.size()) - 1;
    }
    for (size_t i = 0; i < features_.size(); ++i) features_[i].timestampOrder = static_cast<int>(i);
    rollbackIndex_ = oldRollback < 0 ? -1 : replayEnd;
    auto preservedBody = [&](const auto& entry) {
        const auto* current = findBody(entry.first);
        if (!current) return false;
        const auto& before = entry.second;
        const auto& after = current->brep;
        if (before.shape().IsSame(after.shape())) return true;
        if (before.solidCount() != after.solidCount() || before.faceCount() != after.faceCount() ||
            before.edgeCount() != after.edgeCount()) return false;
        auto hasRemainder = [&](const BrepBody& a, const BrepBody& b) {
            auto delta = ModelingOps::booleanOp(a, b, BooleanMode::Subtract);
            if (!delta.ok()) return true;
            if (a.solidCount()) return delta.value->solidCount() != 0;
            return a.faceCount() ? delta.value->faceCount() != 0 : delta.value->edgeCount() != 0;
        };
        return !hasRemainder(before, after) && !hasRemainder(after, before);
    };
    if (regenerateAll(nullptr) == ErrorCode::Ok && activeBodies_.size() == expected.size() &&
        std::all_of(expected.begin(), expected.end(), [&](SafeTag tag) { return findBody(tag) != nullptr; }) &&
        std::all_of(preserved.begin(), preserved.end(), preservedBody)) return true;

    features_ = std::move(original);
    rollbackIndex_ = oldRollback;
    nextTag_ = oldNextTag;
    regenerateAll(nullptr);
    return false;
}

ErrorCode PartDocument::regenerateAll(std::string* errorSummaryOut) {
    if (errorSummaryOut) errorSummaryOut->clear();
    try {
        return regenerateWithBodyUses(errorSummaryOut, nullptr);
    } catch (const Standard_Failure& e) {
        if (errorSummaryOut) *errorSummaryOut = e.GetMessageString() ? e.GetMessageString() : "零件再生失败";
        return ErrorCode::DegenerateGeometry;
    } catch (const std::exception& e) {
        if (errorSummaryOut) *errorSummaryOut = e.what();
        return ErrorCode::InvalidInput;
    }
}

ErrorCode PartDocument::regenerateWithBodyUses(std::string* errorSummaryOut, std::vector<BodyUse>* uses) {
    if (uses) uses->resize(features_.size());
    BodyUse* use = nullptr;
    auto readIndex = [&](int index) {
        if (use && index >= 0) use->read.insert(activeBodies_[index].bodyTag);
        return index;
    };
    std::string exprErr;
    const ErrorCode exprRc = expressions_.recomputeAll(&exprErr);
    if (exprRc != ErrorCode::Ok && errorSummaryOut) {
        *errorSummaryOut = exprErr;
    }

    for (auto& obj : activeBodies_) {
        auto cached = meshCache_.find(obj.brep.shapeRevisionId());
        if (cached != meshCache_.end() && !obj.mesh.empty() && obj.mesh.meshRevisionId == cached->second.pristineRevision)
            cached->second.idleMeshes.push_back(std::move(obj.mesh));
    }
    activeBodies_.clear();
    activeDatums_.clear();

    const int maxStep = (rollbackIndex_ < 0 || rollbackIndex_ >= static_cast<int>(features_.size()))
        ? static_cast<int>(features_.size()) - 1
        : rollbackIndex_;

    std::map<SafeTag, BrepBody> sketchBuiltProfiles;
    ErrorCode firstFailure = exprRc;
    // Retain pre/post shapes only for operations referenced by feature patterns in this replay.
    struct MaterialChange { BrepBody before; BrepBody after; SafeTag hostTag; };
    std::map<SafeTag, MaterialChange> changes;
    std::set<SafeTag> requestedSources;
    for (int i = 0; i <= maxStep; ++i) {
        const auto& f = features_[i];
        if (f.kind != FeatureKind::Pattern && f.kind != FeatureKind::Mirror) continue;
        auto params = json::parse(f.paramsJson, nullptr, false);
        try {
            if (params.is_object() && featureScope(params)) {
                const auto tags = patternSources(params, f);
                requestedSources.insert(tags.begin(), tags.end());
            }
        } catch (const json::exception&) { /* Report malformed feature parameters at their history step. */ }
    }

    std::map<SafeTag, SafeTag> upstreamBodyTags;
    auto findBodyIndexByTag = [&](SafeTag tag) -> int {
        if (tag == kNullTag) return -1;
        for (int i = 0; i < static_cast<int>(activeBodies_.size()); ++i) {
            if (activeBodies_[i].bodyTag == tag || activeBodies_[i].ownerFeatureTag == tag) {
                return readIndex(i);
            }
        }
        if (auto it = upstreamBodyTags.find(tag); it != upstreamBodyTags.end()) {
            for (int i = 0; i < static_cast<int>(activeBodies_.size()); ++i)
                if (activeBodies_[i].bodyTag == it->second) return readIndex(i);
        }
        return -1;
    };

    auto findTargetSolidIndex = [&](SafeTag preferredTag = kNullTag) -> int {
        const int byTag = findBodyIndexByTag(preferredTag);
        if (byTag >= 0) return byTag;
        for (int i = 0; i < static_cast<int>(activeBodies_.size()); ++i) {
            if (!activeBodies_[i].isSheet && !activeBodies_[i].isCurve && !activeBodies_[i].brep.isNull()) {
                return readIndex(i);
            }
        }
        return readIndex(activeBodies_.empty() ? -1 : 0);
    };

    auto resolveTargetBodyIndex = [&](const json& pj, const FeatureRecord& rec, bool preferSheet = false) -> int {
        if (pj.is_object() && pj.contains("targetBodyTag")) {
            const int idx = findBodyIndexByTag(pj.value("targetBodyTag", kNullTag));
            if (idx >= 0) return idx;
        }
        for (const TopoRef& ref : rec.topoRefs) {
            if (ref.sceneBodyTag != kNullTag) {
                const int idx = findBodyIndexByTag(ref.sceneBodyTag);
                if (idx >= 0) return idx;
            }
            if (ref.bodyFeatureTag != kNullTag) {
                const int idx = findBodyIndexByTag(ref.bodyFeatureTag);
                if (idx >= 0) return idx;
            }
        }
        if (preferSheet) {
            for (int i = static_cast<int>(activeBodies_.size()) - 1; i >= 0; --i) {
                if (activeBodies_[i].isSheet && !activeBodies_[i].brep.isNull()) return i;
            }
            return activeBodies_.empty() ? -1 : static_cast<int>(activeBodies_.size()) - 1;
        }
        return findTargetSolidIndex(kNullTag);
    };

    auto findDatumByTag = [&](SafeTag tag) -> const DatumObject* {
        if (tag == kNullTag) return nullptr;
        for (const auto& d : activeDatums_) {
            if (d.featureTag == tag) return &d;
        }
        return nullptr;
    };

    auto resolveBodyForRef = [&](const TopoRef& ref) -> const BrepBody* {
        int idx = findBodyIndexByTag(ref.sceneBodyTag);
        if (idx < 0) idx = findBodyIndexByTag(ref.bodyFeatureTag);
        if (idx < 0 && !ref.bodyFeatureTag && !ref.sceneBodyTag) idx = findTargetSolidIndex(kNullTag);
        if (idx >= 0 && idx < static_cast<int>(activeBodies_.size()) && !activeBodies_[idx].brep.isNull()) {
            return &activeBodies_[idx].brep;
        }
        return nullptr;
    };

    auto extractSubshapeAsBody = [&](const TopoRef& ref) -> BrepBody {
        const BrepBody* b = resolveBodyForRef(ref);
        if (!b) {
            if (auto it = sketchBuiltProfiles.find(ref.bodyFeatureTag); it != sketchBuiltProfiles.end()) {
                const auto* feature = findFeature(ref.bodyFeatureTag);
                if (feature && feature->ownedSketch) return it->second;
            }
            if (ref.kind == SubshapeKind::Vertex && ref.hasExactPickPoint) {
                return BrepBody(BRepBuilderAPI_MakeVertex(
                    gp_Pnt(ref.exactPickPoint.x, ref.exactPickPoint.y, ref.exactPickPoint.z)).Vertex());
            }
            return {};
        }
        switch (ref.kind) {
            case SubshapeKind::Face: {
                const int fIdx = b->resolveFaceRef(ref);
                if (fIdx >= 1 && fIdx <= b->faceCount()) return BrepBody(b->faceAt(fIdx));
                break;
            }
            case SubshapeKind::Edge: {
                const int eIdx = b->resolveEdgeRef(ref);
                if (eIdx >= 1 && eIdx <= b->edgeCount()) return BrepBody(b->edgeAt(eIdx));
                break;
            }
            case SubshapeKind::Vertex: {
                if (ref.hasExactPickPoint) {
                    return BrepBody(BRepBuilderAPI_MakeVertex(
                        gp_Pnt(ref.exactPickPoint.x, ref.exactPickPoint.y, ref.exactPickPoint.z)).Vertex());
                }
                const int vIdx = b->resolveVertexRef(ref);
                if (vIdx >= 1 && vIdx <= b->vertexCount()) return BrepBody(b->vertexAt(vIdx));
                break;
            }
            case SubshapeKind::Solid:
            case SubshapeKind::Shell:
                return *b;
        }
        return {};
    };

    auto bodyForTag = [&](SafeTag tag) -> BrepBody {
        const int idx = findBodyIndexByTag(tag);
        if (idx >= 0) return activeBodies_[idx].brep;
        if (auto it = sketchBuiltProfiles.find(tag); it != sketchBuiltProfiles.end()) return it->second;
        return {};
    };
    auto hostFaceIndex = [&](const BrepBody& host, const TopoRef& ref) {
        if (ref.kind != SubshapeKind::Face ||
            ((ref.sceneBodyTag || ref.bodyFeatureTag) && resolveBodyForRef(ref) != &host))
            throw std::invalid_argument("Selected face must belong to the target body");
        const int face = host.resolveFaceRef(ref);
        if (face < 1 || face > host.faceCount()) throw std::invalid_argument("Unresolved selected face");
        return face;
    };

    std::set<SafeTag> evaluatedSketches;
    auto profileSketchTag = [&](const FeatureRecord& rec, const json& pj) {
        if (pj.contains("sketchTag")) return pj.at("sketchTag").get<SafeTag>();
        for (SafeTag parent : rec.parentTags) {
            const auto* feature = findFeature(parent);
            if (feature && feature->kind == FeatureKind::Sketch) return parent;
        }
        return kNullTag;
    };
    auto profileFor = [&](const FeatureRecord& rec, const json& pj, SafeTag sketchTag,
                          const BrepBody& stop) -> Result<BrepBody> {
        using R = Result<BrepBody>;
        const auto* skFeat = findFeature(sketchTag);
        if (!pj.value("usePicked3DProfile", false) && skFeat && skFeat->ownedSketch) {
            if (!evaluatedSketches.contains(sketchTag)) return R::failure(ErrorCode::InvalidInput, "Sketch is unavailable at this step");
            if (pj.contains("sketchRegionIds") && !pj.at("sketchRegionIds").empty())
                return SketchSolverAndTools::buildRegionProfileFace(*skFeat->ownedSketch, pj.at("sketchRegionIds").get<std::vector<int>>());
            auto profile = SketchSolverAndTools::buildProfileFaceOrWire(*skFeat->ownedSketch, true);
            if (!profile.ok() && sketchBuiltProfiles.contains(sketchTag)) return R::success(sketchBuiltProfiles.at(sketchTag));
            return profile;
        }
        NCollection_List<TopoDS_Shape> edges;
        for (const auto& ref : rec.topoRefs) {
            if (ref.kind != SubshapeKind::Face && ref.kind != SubshapeKind::Edge) continue;
            if (findDatumByTag(ref.bodyFeatureTag)) continue;
            auto picked = extractSubshapeAsBody(ref);
            if (picked.isNull()) return R::failure(ErrorCode::InvalidInput, "Unresolved picked profile");
            if (!stop.isNull() && picked.shape().IsSame(stop.shape())) continue;
            if (ref.kind == SubshapeKind::Face) return R::success(BrepBody(BRepBuilderAPI_Copy(picked.shape()).Shape()));
            edges.Append(picked.shape());
        }
        if (edges.IsEmpty()) return R::failure(ErrorCode::InvalidInput, "No sketch or picked profile");
        BRepBuilderAPI_MakeWire wire;
        wire.Add(edges);
        if (!wire.IsDone() || BrepBody(wire.Wire()).edgeCount() != edges.Extent())
            return R::failure(ErrorCode::InvalidInput, "Picked edges must form one connected wire");
        if (!BRep_Tool::IsClosed(wire.Wire())) {
            if (pj.value("thinWall", false)) return R::success(BrepBody(wire.Wire()));
            return R::failure(ErrorCode::InvalidInput, "Picked profile is not closed");
        }
        BRepBuilderAPI_MakeFace face(wire.Wire(), true);
        if (!face.IsDone()) return R::failure(ErrorCode::InvalidInput, "Picked loop must enclose a planar face");
        return R::success(BrepBody(face.Face()));
    };

    auto faceOrDatum = [&](const TopoRef& ref) -> BrepBody {
        if (const auto* datum = findDatumByTag(ref.bodyFeatureTag)) return datumFace(datum->csys, datum->displayHalfSizeMm);
        if (ref.kind != SubshapeKind::Face) return {};
        return extractSubshapeAsBody(ref);
    };

    auto extractPointFromRef = [&](const TopoRef& ref, Vec3& outPt) -> bool {
        if (ref.hasExactPickPoint) {
            outPt = ref.exactPickPoint;
            return true;
        }
        const BrepBody* b = resolveBodyForRef(ref);
        if (!b) return false;
        if (ref.kind == SubshapeKind::Vertex) {
            const int vIdx = b->resolveVertexRef(ref);
            if (vIdx >= 1 && vIdx <= b->vertexCount()) {
                outPt = b->vertexPoint(vIdx);
                return true;
            }
        } else if (ref.kind == SubshapeKind::Edge) {
            const int eIdx = b->resolveEdgeRef(ref);
            if (eIdx >= 1 && eIdx <= b->edgeCount()) {
                const auto ei = b->inspectEdge(eIdx);
                outPt = (ei.kind == AnalyticCurveKind::Circle || ei.kind == AnalyticCurveKind::Ellipse)
                            ? ei.centerPt
                            : ei.midPt;
                return true;
            }
        } else if (ref.kind == SubshapeKind::Face) {
            const int fIdx = b->resolveFaceRef(ref);
            if (fIdx >= 1 && fIdx <= b->faceCount()) {
                outPt = b->inspectFace(fIdx).centroid;
                return true;
            }
        }
        return false;
    };

    auto pushNewSceneBody = [&](FeatureRecord& rec, BrepBody body, bool isSheet = false, bool isCurve = false,
                                SafeTag bodyTag = kNullTag) {
        SceneBodyObject obj;
        obj.bodyTag = bodyTag == kNullTag ? rec.tag : bodyTag;
        obj.ownerFeatureTag = rec.tag;
        obj.name = rec.name;
        obj.isSheet = isSheet || (!isCurve && body.isSheetBody());
        obj.isCurve = isCurve;
        if (requestedSources.contains(rec.tag))
            changes[rec.tag] = {BrepBody{}, body, obj.bodyTag};
        obj.brep = std::move(body);
        activeBodies_.push_back(std::move(obj));
        rec.producedBodyTags.push_back(activeBodies_.back().bodyTag);
    };

    auto replaceTargetBody = [&](int idx, FeatureRecord& rec, BrepBody newBody) {
        if (requestedSources.contains(rec.tag))
            changes[rec.tag] = {activeBodies_[idx].brep, newBody, activeBodies_[idx].bodyTag};
        readIndex(idx);
        activeBodies_[idx].brep = std::move(newBody);
        activeBodies_[idx].isSheet = !activeBodies_[idx].isCurve && activeBodies_[idx].brep.isSheetBody();
        rec.producedBodyTags = {activeBodies_[idx].bodyTag};
    };

    auto commitSolidWithBooleanMode = [&](FeatureRecord& rec, const json& pj, BrepBody createdBody) -> Result<bool> {
        const BooleanMode boolMode = parseBooleanMode(pj, BooleanMode::None);
        const int tgt = boolMode == BooleanMode::None ? -1 : resolveTargetBodyIndex(pj, rec, false);
        if (tgt >= 0) {
            auto bRes = ModelingOps::booleanOp(activeBodies_[tgt].brep, createdBody, boolMode);
            if (!bRes.ok()) {
                return Result<bool>::failure(bRes.code, bRes.message);
            }
            replaceTargetBody(tgt, rec, std::move(*bRes.value));
            return Result<bool>::success(true);
        }
        pushNewSceneBody(rec, std::move(createdBody));
        return Result<bool>::success(true);
    };

    auto patternTarget = [&](const FeatureRecord& rec, const json& pj) {
        if (!featureScope(pj) && pj.value("patternType", 0) != static_cast<int>(PatternParams::Type::AlongCurve))
            return resolveTargetBodyIndex(pj, rec);
        if (pj.contains("targetBodyTag")) return findBodyIndexByTag(pj.at("targetBodyTag").get<SafeTag>());
        if (featureScope(pj)) {
            auto sources = patternSources(pj, rec);
            for (auto tag : sources) if (changes.contains(tag) && !changes.at(tag).before.isNull())
                return findBodyIndexByTag(changes.at(tag).hostTag);
            if (!sources.empty() && changes.contains(sources.front()))
                return findBodyIndexByTag(changes.at(sources.front()).hostTag);
        }
        for (const auto& ref : rec.topoRefs) {
            if (ref.kind == SubshapeKind::Edge && pj.value("patternType", 0) == 2) continue;
            int idx = findBodyIndexByTag(ref.sceneBodyTag ? ref.sceneBodyTag : ref.bodyFeatureTag);
            if (idx >= 0) return idx;
        }
        return findTargetSolidIndex();
    };

    auto repeatFeature = [&](const FeatureRecord& rec, const json& pj, int tgt,
                             const PatternParams* pattern, const CoordinateSystem* plane) -> Result<BrepBody> {
        using R = Result<BrepBody>;
        auto host = R::success(activeBodies_[tgt].brep);
        auto apply = [&](const BrepBody& tool, BooleanMode mode) {
            host = pattern ? ModelingOps::patternFeatureToolOnBody(*host.value, tool, mode, *pattern)
                           : ModelingOps::mirrorFeatureToolOnBody(*host.value, tool, mode, *plane);
        };
        auto applyChange = [&](const BrepBody& before, const BrepBody& after) {
            if (before.isNull()) { apply(after, BooleanMode::Unite); return; }
            bool changed = false;
            for (auto mode : {BooleanMode::Subtract, BooleanMode::Unite}) {
                auto delta = mode == BooleanMode::Unite
                    ? ModelingOps::booleanOp(after, before, BooleanMode::Subtract)
                    : ModelingOps::booleanOp(before, after, BooleanMode::Subtract);
                if (!delta.ok()) { host = std::move(delta); return; }
                if (!delta.value->solidCount()) continue;
                apply(*delta.value, mode);
                if (!host.ok()) return;
                changed = true;
            }
            if (!changed) host = R::failure(ErrorCode::InvalidInput, "Selected feature has no solid material change");
        };
        const auto sources = patternSources(pj, rec);
        if (!sources.empty()) {
            for (auto tag : sources) {
                const auto it = changes.find(tag);
                if (it == changes.end()) return R::failure(ErrorCode::InvalidInput, "Source feature is unavailable at this step");
                if (sources.size() > 1 && !pj.contains("featureTags") && !pj.contains("sourceFeatureTag") &&
                    tag == activeBodies_[tgt].bodyTag && it->second.before.isNull()) continue;
                applyChange(it->second.before, it->second.after);
                if (!host.ok()) break;
            }
        } else {
            std::vector<int> faces = pj.value("faceIndices", std::vector<int>{});
            for (const auto& ref : rec.topoRefs) {
                if (ref.kind != SubshapeKind::Face) continue;
                if (resolveBodyForRef(ref) != &activeBodies_[tgt].brep)
                    return R::failure(ErrorCode::InvalidInput, "Feature faces must belong to the selected host");
                const int face = activeBodies_[tgt].brep.resolveFaceRef(ref);
                if (face < 1) return R::failure(ErrorCode::InvalidInput, "Unresolved feature face");
                faces.push_back(face);
            }
            auto healed = SyncModelingOps::deleteFacesAndHeal(activeBodies_[tgt].brep, faces);
            if (!healed.ok()) return healed;
            applyChange(*healed.value, activeBodies_[tgt].brep);
        }
        return host;
    };

    for (int step = 0; step < static_cast<int>(features_.size()); ++step) {
        auto& rec = features_[step];
        use = uses ? &uses->at(step) : nullptr;
        rec.failed = false;
        rec.errorMessage.clear();
        rec.producedBodyTags.clear();

        if (step > maxStep) {
            rec.upToDate = false;
            continue;
        }

        auto markError = [&](ErrorCode code, const std::string& msg) {
            rec.failed = true;
            rec.upToDate = false;
            rec.errorMessage = msg;
            if (firstFailure == ErrorCode::Ok) {
                firstFailure = code;
                if (errorSummaryOut) *errorSummaryOut = rec.name + ": " + msg;
            }
        };

        if (rec.suppressed) { rec.upToDate = true; continue; }
        if (!rec.suppressExpression.empty()) {
            auto value = expressions_.evaluateFormula(rec.suppressExpression);
            if (!value.ok()) { markError(value.code, value.message); continue; }
            if (*value.value > 0.5) { rec.upToDate = true; continue; }
        }
        try {
        json pj = rec.paramsJson.empty() ? json::object() : json::parse(rec.paramsJson);
        if (!pj.is_object()) throw std::invalid_argument("特征参数必须是对象");
        auto number = [&](const char* key, double fallback) { return evalParamExpr(pj, key, expressions_, fallback); };
        auto vector = [&](const char* key, Vec3 fallback = {}) { return jsonToVec3(pj.value(key, json::array()), fallback); };
        auto targetIndex = [&](bool preferSheet = false) {
            int idx = -1;
            if (auto tag = pj.value("targetBodyTag", kNullTag)) idx = findBodyIndexByTag(tag);
            else if (!rec.topoRefs.empty() && (rec.topoRefs.front().sceneBodyTag || rec.topoRefs.front().bodyFeatureTag)) {
                const auto& ref = rec.topoRefs.front();
                idx = findBodyIndexByTag(ref.sceneBodyTag);
                if (idx < 0) idx = findBodyIndexByTag(ref.bodyFeatureTag);
            } else if (!rec.parentTags.empty()) idx = findBodyIndexByTag(rec.parentTags.front());
            else idx = resolveTargetBodyIndex(pj, rec, preferSheet);
            if (idx < 0) throw std::invalid_argument("Target body is unavailable at this step");
            return idx;
        };
        auto inputAt = [&](size_t slot, const char* tagKey) -> BrepBody {
            if (pj.value(tagKey, kNullTag)) return bodyForTag(pj.at(tagKey).get<SafeTag>());
            if (slot < rec.topoRefs.size()) return extractSubshapeAsBody(rec.topoRefs[slot]);
            return slot < rec.parentTags.size() ? bodyForTag(rec.parentTags[slot]) : BrepBody{};
        };
        auto bodiesForTags = [&](const std::vector<SafeTag>& tags) {
            std::vector<BrepBody> bodies;
            for (SafeTag tag : tags) {
                auto body = bodyForTag(tag);
                if (body.isNull()) throw std::invalid_argument("Input body is unavailable at this step");
                bodies.push_back(std::move(body));
            }
            return bodies;
        };
        auto selectedFaces = [&](const BrepBody& host, size_t refCount, const char* key) {
            std::vector<int> faces;
            for (size_t i = 0; i < refCount; ++i) {
                const auto& ref = rec.topoRefs[i];
                if (ref.kind == SubshapeKind::Face) faces.push_back(hostFaceIndex(host, ref));
            }
            if (faces.empty()) faces = pj.value(key, std::vector<int>{});
            if (faces.empty() && pj.contains("faceIndex")) faces.push_back(pj.at("faceIndex").get<int>());
            return faces;
        };
        switch (rec.kind) {
        case FeatureKind::DatumCsys: {
            DatumObject d;
            d.featureTag = rec.tag;
            d.kind = rec.kind;
            d.name = rec.name;
            d.csys = pj.contains("csys") ? jsonToCsys(pj["csys"]) : jsonToCsys(pj);
            if (pj.contains("displayHalfSizeMm")) {
                d.displayHalfSizeMm = evalParamExpr(pj, "displayHalfSizeMm", expressions_, 40.0);
            }
            activeDatums_.push_back(d);
            rec.upToDate = true;
            break;
        }

        case FeatureKind::DatumPlane: {
            DatumObject d;
            d.featureTag = rec.tag;
            d.kind = rec.kind;
            d.name = rec.name;
            d.csys = pj.contains("csys") ? jsonToCsys(pj["csys"])
                                         : (pj.contains("origin") ? jsonToCsys(pj) : CoordinateSystem::worldXY());
            if (pj.contains("datumTag")) {
                if (const auto* baseDatum = findDatumByTag(pj.value("datumTag", kNullTag))) {
                    d.csys = baseDatum->csys;
                }
            }

            const std::string sub = toLowerAscii(pj.value("subType", pj.value("mode", pj.value("method", std::string{}))));

            // Collect any 3-point inputs from JSON or Vertex TopoRefs
            std::vector<Vec3> threePts;
            for (const char* arrKey : {"threePoints", "points"}) {
                if (pj.contains(arrKey) && pj[arrKey].is_array()) {
                    for (const auto& item : pj[arrKey]) threePts.push_back(jsonToVec3(item));
                }
            }
            if (threePts.size() < 3 && pj.contains("p1") && pj.contains("p2") && pj.contains("p3")) {
                threePts = {jsonToVec3(pj["p1"]), jsonToVec3(pj["p2"]), jsonToVec3(pj["p3"])};
            }
            if (threePts.size() < 3 && (sub == "threepoints" || sub == "three_points" || rec.topoRefs.size() >= 3)) {
                std::vector<Vec3> refPts;
                for (const auto& r : rec.topoRefs) {
                    Vec3 pt{};
                    if (extractPointFromRef(r, pt)) refPts.push_back(pt);
                }
                if (refPts.size() >= 3) threePts = std::move(refPts);
            }

            // Collect resolved planar faces from topoRefs
            std::vector<FaceInspectionInfo> pickedFaces;
            for (const auto& r : rec.topoRefs) {
                if (r.kind == SubshapeKind::Face) {
                    if (const BrepBody* b = resolveBodyForRef(r)) {
                        const int fIdx = b->resolveFaceRef(r);
                        if (fIdx >= 1 && fIdx <= b->faceCount()) {
                            pickedFaces.push_back(b->inspectFace(fIdx));
                        }
                    }
                }
            }

            if (threePts.size() >= 3) {
                const Vec3 v1 = threePts[1] - threePts[0];
                const Vec3 v2 = threePts[2] - threePts[0];
                const Vec3 norm = v1.cross(v2);
                if (norm.lengthSq() < 1e-12) {
                    markError(ErrorCode::InvalidInput, "三点共线，无法构造基准平面");
                    break;
                }
                const Vec3 center = (threePts[0] + threePts[1] + threePts[2]) / 3.0;
                d.csys = buildOrthonormalCsys(center, norm, v1);
            } else if ((sub == "bisector" || pickedFaces.size() >= 2) && pickedFaces.size() >= 2) {
                const Vec3 p1 = pickedFaces[0].centroid;
                const Vec3 n1 = pickedFaces[0].outwardNormal.normalized();
                const Vec3 p2 = pickedFaces[1].centroid;
                const Vec3 n2 = pickedFaces[1].outwardNormal.normalized();
                const Vec3 mid = (p1 + p2) * 0.5;
                const double dot12 = n1.dot(n2);

                if (std::abs(dot12) > 0.9999) {
                    // Parallel or anti-parallel faces -> exact midplane
                    d.csys = buildOrthonormalCsys(mid, n1, pickedFaces[0].localFrame.xAxis);
                } else {
                    // Angled faces -> bisector plane passing through intersection line and interior bisector
                    const Vec3 lineDir = n1.cross(n2).normalized();
                    const double b = dot12;
                    const double det = 1.0 - b * b;
                    const double rhs1 = (p1 - mid).dot(n1);
                    const double rhs2 = (p2 - mid).dot(n2);
                    const double alpha = (rhs1 - b * rhs2) / det;
                    const double beta = (rhs2 - b * rhs1) / det;
                    const Vec3 pOnLine = mid + n1 * alpha + n2 * beta;

                    Vec3 bisecNormal = (n1 - n2);
                    if (bisecNormal.lengthSq() < 1e-10) {
                        bisecNormal = (n1 + n2);
                    }
                    d.csys = buildOrthonormalCsys(pOnLine, bisecNormal, lineDir);
                }
            } else if (!pickedFaces.empty()) {
                d.csys = pickedFaces[0].localFrame;
            }

            // Optional hinge rotation (angleDeg) around picked linear edge, explicit axisDir, or plane X-axis
            if (pj.contains("angleDeg")) {
                const double angDeg = evalParamExpr(pj, "angleDeg", expressions_, 0.0);
                if (std::abs(angDeg) > 1e-7) {
                    Vec3 hingeOrigin = d.csys.origin;
                    Vec3 hingeDir = d.csys.xAxis;
                    if (pj.contains("axisDir")) {
                        hingeDir = jsonToVec3(pj["axisDir"], hingeDir).normalized();
                    }
                    if (pj.contains("axisOrigin")) {
                        hingeOrigin = jsonToVec3(pj["axisOrigin"], hingeOrigin);
                    }
                    for (const auto& r : rec.topoRefs) {
                        if (r.kind == SubshapeKind::Edge) {
                            if (const BrepBody* b = resolveBodyForRef(r)) {
                                const int eIdx = b->resolveEdgeRef(r);
                                if (eIdx >= 1 && eIdx <= b->edgeCount()) {
                                    const auto ei = b->inspectEdge(eIdx);
                                    hingeOrigin = ei.midPt;
                                    hingeDir = ei.midTangent.normalized();
                                    break;
                                }
                            }
                        }
                    }
                    const double angRad = angDeg * std::numbers::pi / 180.0;
                    const Vec3 relOrig = d.csys.origin - hingeOrigin;
                    d.csys.origin = hingeOrigin + rotateVecAroundAxis(relOrig, hingeDir, angRad);
                    d.csys.zAxis = rotateVecAroundAxis(d.csys.zAxis, hingeDir, angRad).normalized();
                    d.csys.xAxis = rotateVecAroundAxis(d.csys.xAxis, hingeDir, angRad).normalized();
                    d.csys.yAxis = d.csys.zAxis.cross(d.csys.xAxis).normalized();
                }
            }

            if (pj.contains("offsetMm")) {
                const double off = evalParamExpr(pj, "offsetMm", expressions_, 0.0);
                d.csys.origin = d.csys.origin + d.csys.zAxis * off;
            }
            if (pj.contains("reverseNormal") && pj.value("reverseNormal", false)) {
                d.csys.zAxis = -d.csys.zAxis;
                d.csys.yAxis = -d.csys.yAxis;
            }
            if (pj.contains("displayHalfSizeMm")) {
                d.displayHalfSizeMm = evalParamExpr(pj, "displayHalfSizeMm", expressions_, 40.0);
            }
            activeDatums_.push_back(d);
            rec.upToDate = true;
            break;
        }

        case FeatureKind::DatumAxis: {
            DatumObject d;
            d.featureTag = rec.tag;
            d.kind = rec.kind;
            d.name = rec.name;
            Vec3 axOrigin = jsonToVec3(pj.value("origin", json::array()), {0.0, 0.0, 0.0});
            Vec3 axDir = jsonToVec3(
                pj.contains("direction") ? pj["direction"]
                                         : (pj.contains("axisDir") ? pj["axisDir"] : pj.value("zAxis", json::array())),
                {0.0, 0.0, 1.0});
            if (pj.contains("csys")) {
                const CoordinateSystem cs = jsonToCsys(pj["csys"]);
                axOrigin = cs.origin;
                axDir = cs.zAxis;
            }

            if (pj.contains("p1") && pj.contains("p2")) {
                const Vec3 p1 = jsonToVec3(pj["p1"]);
                const Vec3 p2 = jsonToVec3(pj["p2"]);
                if ((p2 - p1).lengthSq() > 1e-12) {
                    axOrigin = p1;
                    axDir = (p2 - p1).normalized();
                }
            } else if (pj.contains("points") && pj["points"].is_array() && pj["points"].size() >= 2) {
                const Vec3 p1 = jsonToVec3(pj["points"][0]);
                const Vec3 p2 = jsonToVec3(pj["points"][1]);
                if ((p2 - p1).lengthSq() > 1e-12) {
                    axOrigin = p1;
                    axDir = (p2 - p1).normalized();
                }
            } else if (rec.topoRefs.size() >= 2) {
                // Two planar faces -> intersection axis; otherwise two points/vertices -> point-to-point axis
                bool resolvedPlaneInter = false;
                if (rec.topoRefs[0].kind == SubshapeKind::Face && rec.topoRefs[1].kind == SubshapeKind::Face) {
                    const BrepBody* b1 = resolveBodyForRef(rec.topoRefs[0]);
                    const BrepBody* b2 = resolveBodyForRef(rec.topoRefs[1]);
                    if (b1 && b2) {
                        const int f1 = b1->resolveFaceRef(rec.topoRefs[0]);
                        const int f2 = b2->resolveFaceRef(rec.topoRefs[1]);
                        if (f1 >= 1 && f2 >= 1) {
                            const auto fi1 = b1->inspectFace(f1);
                            const auto fi2 = b2->inspectFace(f2);
                            const Vec3 crossDir = fi1.outwardNormal.cross(fi2.outwardNormal);
                            if (crossDir.lengthSq() > 1e-8) {
                                const Vec3 mid = (fi1.centroid + fi2.centroid) * 0.5;
                                const double bDot = fi1.outwardNormal.dot(fi2.outwardNormal);
                                const double det = 1.0 - bDot * bDot;
                                const double r1 = (fi1.centroid - mid).dot(fi1.outwardNormal);
                                const double r2 = (fi2.centroid - mid).dot(fi2.outwardNormal);
                                axOrigin = mid + fi1.outwardNormal * ((r1 - bDot * r2) / det) +
                                           fi2.outwardNormal * ((r2 - bDot * r1) / det);
                                axDir = crossDir.normalized();
                                resolvedPlaneInter = true;
                            }
                        }
                    }
                }
                if (!resolvedPlaneInter) {
                    Vec3 p1{}, p2{};
                    if (extractPointFromRef(rec.topoRefs[0], p1) && extractPointFromRef(rec.topoRefs[1], p2) &&
                        (p2 - p1).lengthSq() > 1e-12) {
                        axOrigin = p1;
                        axDir = (p2 - p1).normalized();
                    }
                }
            } else if (rec.topoRefs.size() == 1) {
                const TopoRef& r = rec.topoRefs[0];
                if (const BrepBody* b = resolveBodyForRef(r)) {
                    if (r.kind == SubshapeKind::Face) {
                        const int fIdx = b->resolveFaceRef(r);
                        if (fIdx >= 1) {
                            const auto fi = b->inspectFace(fIdx);
                            axOrigin = fi.localFrame.origin;
                            axDir = fi.localFrame.zAxis;
                        }
                    } else if (r.kind == SubshapeKind::Edge) {
                        const int eIdx = b->resolveEdgeRef(r);
                        if (eIdx >= 1) {
                            const auto ei = b->inspectEdge(eIdx);
                            if (ei.kind == AnalyticCurveKind::Circle || ei.kind == AnalyticCurveKind::Ellipse) {
                                axOrigin = ei.centerPt;
                                axDir = ei.axisDir;
                            } else {
                                axOrigin = ei.midPt;
                                axDir = ei.midTangent;
                            }
                        }
                    }
                }
            }

            d.csys = buildOrthonormalCsys(axOrigin, axDir);
            if (pj.contains("displayHalfSizeMm")) {
                d.displayHalfSizeMm = evalParamExpr(pj, "displayHalfSizeMm", expressions_, 40.0);
            }
            activeDatums_.push_back(d);
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Sketch: {
            if (!rec.ownedSketch) rec.ownedSketch = std::make_shared<Sketch>();
            // Re-attach sketch plane dynamically if hosted on an upstream B-Rep planar face or DatumPlane!
            if (rec.ownedSketch->attachment().attachedToFace) {
                const TopoRef& hostRef = rec.ownedSketch->attachment().hostFaceRef;
                int hostIdx = findBodyIndexByTag(hostRef.sceneBodyTag);
                if (hostIdx < 0) hostIdx = findTargetSolidIndex(hostRef.bodyFeatureTag);
                if (hostIdx >= 0) {
                    const int fIdx = activeBodies_[hostIdx].brep.resolveFaceRef(hostRef);
                    if (fIdx >= 1) {
                        const auto fi = activeBodies_[hostIdx].brep.inspectFace(fIdx);
                        if (fi.kind == AnalyticSurfaceKind::Plane) {
                            rec.ownedSketch->setPlane(fi.localFrame);
                        }
                    }
                } else if (const auto* dtm = findDatumByTag(hostRef.bodyFeatureTag)) {
                    rec.ownedSketch->setPlane(dtm->csys);
                }
            }
            const auto solved = SketchSolverAndTools::solve(*rec.ownedSketch, &expressions_);
            if (!solved.converged || solved.state == SketchDofState::OverConstrained) {
                markError(std::isfinite(solved.maxResidual) ? ErrorCode::SketchOverConstrained
                                                           : ErrorCode::SketchSolverDiverged,
                          solved.statusTextZh);
                break;
            }
            evaluatedSketches.insert(rec.tag);
            auto faceOrWire = SketchSolverAndTools::buildProfileFaceOrWire(*rec.ownedSketch, false);
            if (faceOrWire.ok()) {
                sketchBuiltProfiles[rec.tag] = std::move(*faceOrWire.value);
            }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Block: {
            const Vec3 corner = jsonToVec3(pj.value("corner", json::array()), {0.0, 0.0, 0.0});
            const double dx = evalParamExpr(pj, "dx", expressions_, 100.0);
            const double dy = evalParamExpr(pj, "dy", expressions_, 60.0);
            const double dz = evalParamExpr(pj, "dz", expressions_, 40.0);
            auto res = ModelingOps::makeBlock(corner, dx, dy, dz);
            if (!res.ok()) { markError(res.code, res.message); break; }
            auto cRes = commitSolidWithBooleanMode(rec, pj, std::move(*res.value));
            if (!cRes.ok()) { markError(cRes.code, cRes.message); break; }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Cylinder: {
            CoordinateSystem csys = pj.contains("csys") ? jsonToCsys(pj["csys"]) : CoordinateSystem::worldXY();
            const double dia = evalParamExpr(pj, "diameter", expressions_, 40.0);
            const double h = evalParamExpr(pj, "height", expressions_, 60.0);
            auto res = ModelingOps::makeCylinder(csys, dia, h);
            if (!res.ok()) { markError(res.code, res.message); break; }
            auto cRes = commitSolidWithBooleanMode(rec, pj, std::move(*res.value));
            if (!cRes.ok()) { markError(cRes.code, cRes.message); break; }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Cone: {
            CoordinateSystem csys = pj.contains("csys") ? jsonToCsys(pj["csys"]) : CoordinateSystem::worldXY();
            const double d1 = evalParamExpr(pj, "baseDiameter", expressions_, 50.0);
            const double d2 = evalParamExpr(pj, "topDiameter", expressions_, 20.0);
            const double h = evalParamExpr(pj, "height", expressions_, 50.0);
            auto res = ModelingOps::makeCone(csys, d1, d2, h);
            if (!res.ok()) { markError(res.code, res.message); break; }
            auto cRes = commitSolidWithBooleanMode(rec, pj, std::move(*res.value));
            if (!cRes.ok()) { markError(cRes.code, cRes.message); break; }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Sphere: {
            const Vec3 c = jsonToVec3(pj.value("center", json::array()), {0.0, 0.0, 0.0});
            const double dia = evalParamExpr(pj, "diameter", expressions_, 50.0);
            auto res = ModelingOps::makeSphere(c, dia);
            if (!res.ok()) { markError(res.code, res.message); break; }
            auto cRes = commitSolidWithBooleanMode(rec, pj, std::move(*res.value));
            if (!cRes.ok()) { markError(cRes.code, cRes.message); break; }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Torus: {
            CoordinateSystem csys = pj.contains("csys") ? jsonToCsys(pj["csys"]) : CoordinateSystem::worldXY();
            const double rMaj = evalParamExpr(pj, "majorRadius", expressions_, 40.0);
            const double rMin = evalParamExpr(pj, "minorRadius", expressions_, 10.0);
            auto res = ModelingOps::makeTorus(csys, rMaj, rMin);
            if (!res.ok()) { markError(res.code, res.message); break; }
            auto cRes = commitSolidWithBooleanMode(rec, pj, std::move(*res.value));
            if (!cRes.ok()) { markError(cRes.code, cRes.message); break; }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Extrude: {
            const SafeTag skTag = profileSketchTag(rec, pj);
            ExtrudeParams ep;
            ep.limitType = static_cast<ExtrudeLimitType>(pj.value("limitType", 0));
            ep.untilFaceIndex = pj.value("untilFaceIndex", 0);
            if (ep.limitType == ExtrudeLimitType::UntilSelectedFace || ep.limitType == ExtrudeLimitType::UntilNext) {
                const TopoRef* stop = nullptr;
                TopoRef explicitRef;
                if (pj.contains("untilFaceRef")) {
                    if (pj.at("untilFaceRef").is_object()) {
                        explicitRef = jsonToTopoRef(pj.at("untilFaceRef"));
                        stop = &explicitRef;
                    } else ep.untilFaceIndex = pj.at("untilFaceRef").get<int>();
                } else if (!ep.untilFaceIndex && ep.limitType == ExtrudeLimitType::UntilSelectedFace && !rec.topoRefs.empty())
                    stop = &rec.topoRefs.back();
                if (stop) {
                    ep.untilCustomSurface = faceOrDatum(*stop);
                    if (ep.untilCustomSurface.isNull()) { markError(ErrorCode::InvalidInput, "Unresolved extrusion stop face"); break; }
                }
            }
            auto profile = profileFor(rec, pj, skTag, ep.untilCustomSurface);
            if (!profile.ok()) { markError(profile.code, profile.message); break; }
            ep.startDistanceMm = evalParamExpr(pj, "startDistanceMm", expressions_, 0.0);
            ep.endDistanceMm = evalParamExpr(pj, "endDistanceMm", expressions_, 25.0);
            ep.reverseDirection = pj.value("reverseDirection", false);
            ep.draftAngleDeg = evalParamExpr(pj, "draftAngleDeg", expressions_, 0.0);
            ep.thinWall = pj.value("thinWall", false);
            ep.thinWallInnerOffsetMm = evalParamExpr(pj, "thinWallInnerOffsetMm", expressions_, 0.0);
            ep.thinWallOuterOffsetMm = evalParamExpr(pj, "thinWallOuterOffsetMm", expressions_, 2.0);
            ep.booleanMode = parseBooleanMode(pj, BooleanMode::None);

            if (auto* skFeat = findFeature(skTag); !pj.value("usePicked3DProfile", false) && skFeat && skFeat->ownedSketch) {
                ep.direction = skFeat->ownedSketch->plane().zAxis;
            } else if (profile.value->faceCount()) ep.direction = profile.value->inspectFace(1).outwardNormal;
            if (pj.contains("direction")) {
                ep.direction = jsonToVec3(pj["direction"], ep.direction).normalized();
            }

            const bool needsHost = ep.booleanMode != BooleanMode::None || ep.limitType == ExtrudeLimitType::ThroughAll ||
                ((ep.limitType == ExtrudeLimitType::UntilNext || ep.limitType == ExtrudeLimitType::UntilSelectedFace) &&
                 ep.untilCustomSurface.isNull());
            const int tgt = needsHost ? resolveTargetBodyIndex(pj, rec) : -1;
            const BrepBody* tgtPtr = tgt >= 0 ? &activeBodies_[tgt].brep : nullptr;
            auto res = ModelingOps::extrude(*profile.value, ep, tgtPtr);
            if (!res.ok()) { markError(res.code, res.message); break; }
            if (tgtPtr && ep.booleanMode != BooleanMode::None) {
                replaceTargetBody(tgt, rec, std::move(*res.value));
            } else {
                pushNewSceneBody(rec, std::move(*res.value));
            }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Revolve: {
            const SafeTag skTag = profileSketchTag(rec, pj);
            auto profile = profileFor(rec, pj, skTag, {});
            if (!profile.ok()) { markError(profile.code, profile.message); break; }

            RevolveParams rp;
            rp.axisOrigin = jsonToVec3(pj.value("axisOrigin", json::array()), {0.0, 0.0, 0.0});
            rp.axisDirection = jsonToVec3(pj.value("axisDirection", json::array()), {0.0, 1.0, 0.0}).normalized();
            rp.startAngleDeg = evalParamExpr(pj, "startAngleDeg", expressions_, 0.0);
            rp.endAngleDeg = evalParamExpr(pj, "endAngleDeg", expressions_, 360.0);
            rp.booleanMode = parseBooleanMode(pj, BooleanMode::None);

            const int tgt = rp.booleanMode != BooleanMode::None ? resolveTargetBodyIndex(pj, rec) : -1;
            const BrepBody* tgtPtr = (rp.booleanMode != BooleanMode::None && tgt >= 0) ? &activeBodies_[tgt].brep : nullptr;
            auto res = ModelingOps::revolve(*profile.value, rp, tgtPtr);
            if (!res.ok()) { markError(res.code, res.message); break; }
            if (tgtPtr) replaceTargetBody(tgt, rec, std::move(*res.value));
            else pushNewSceneBody(rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Sweep: {
            const SafeTag secTag = pj.value("sectionTag", rec.parentTags.size() >= 1 ? rec.parentTags[0] : kNullTag);
            const SafeTag spineTag = pj.value("spineTag", rec.parentTags.size() >= 2 ? rec.parentTags[1] : kNullTag);
            BrepBody sec = sketchBuiltProfiles.count(secTag) ? sketchBuiltProfiles[secTag]
                : (findBody(secTag) ? findBody(secTag)->brep : BrepBody{});
            BrepBody spine = sketchBuiltProfiles.count(spineTag) ? sketchBuiltProfiles[spineTag]
                : (findBody(spineTag) ? findBody(spineTag)->brep : BrepBody{});
            if (sec.isNull() && !rec.topoRefs.empty()) {
                sec = extractSubshapeAsBody(rec.topoRefs[0]);
            }
            if (spine.isNull() && rec.topoRefs.size() >= 2) {
                spine = extractSubshapeAsBody(rec.topoRefs[1]);
            } else if (spine.isNull() && !sec.isNull() && rec.topoRefs.size() == 1) {
                spine = extractSubshapeAsBody(rec.topoRefs[0]);
            }
            if (sec.isNull() || spine.isNull()) { markError(ErrorCode::InvalidInput, "扫掠缺少截面或引导线"); break; }
            const BooleanMode boolMode = parseBooleanMode(pj, BooleanMode::None);
            const int tgt = resolveTargetBodyIndex(pj, rec, false);
            const BrepBody* tgtPtr = (boolMode != BooleanMode::None && tgt >= 0) ? &activeBodies_[tgt].brep : nullptr;
            auto res = ModelingOps::sweepAlongPath(sec, spine, pj.value("makeSolid", true), tgtPtr, boolMode);
            if (!res.ok()) { markError(res.code, res.message); break; }
            if (tgtPtr) replaceTargetBody(tgt, rec, std::move(*res.value));
            else pushNewSceneBody(rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Tube: {
            const SafeTag spineTag = pj.value("spineTag", rec.parentTags.empty() ? kNullTag : rec.parentTags.front());
            BrepBody spine = sketchBuiltProfiles.count(spineTag) ? sketchBuiltProfiles[spineTag]
                : (findBody(spineTag) ? findBody(spineTag)->brep : BrepBody{});
            if (spine.isNull() && !rec.topoRefs.empty()) {
                spine = extractSubshapeAsBody(rec.topoRefs.front());
            }
            if (spine.isNull()) { markError(ErrorCode::InvalidInput, "管道缺少中心路径曲线"); break; }
            const double od = evalParamExpr(pj, "outerDiameterMm", expressions_, 16.0);
            const double id = evalParamExpr(pj, "innerDiameterMm", expressions_, 0.0);
            auto res = ModelingOps::makeTube(spine, od, id);
            if (!res.ok()) { markError(res.code, res.message); break; }
            auto cRes = commitSolidWithBooleanMode(rec, pj, std::move(*res.value));
            if (!cRes.ok()) { markError(cRes.code, cRes.message); break; }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Loft: {
            std::vector<BrepBody> sections;
            std::vector<SafeTag> sectionTags = rec.parentTags;
            if (sectionTags.empty() && pj.contains("sectionTags") && pj["sectionTags"].is_array()) {
                sectionTags = pj["sectionTags"].get<std::vector<SafeTag>>();
            }
            for (SafeTag st : sectionTags) {
                if (sketchBuiltProfiles.count(st)) sections.push_back(sketchBuiltProfiles[st]);
                else if (const auto* b = findBody(st)) sections.push_back(b->brep);
            }
            if (sections.size() < 2 && !rec.topoRefs.empty()) {
                for (const auto& r : rec.topoRefs) {
                    BrepBody sb = extractSubshapeAsBody(r);
                    if (!sb.isNull()) sections.push_back(std::move(sb));
                }
            }
            if (sections.size() < 2) { markError(ErrorCode::InvalidInput, "放样至少需要 2 个截面"); break; }
            auto res = ModelingOps::loftSections(sections, pj.value("makeSolid", true), pj.value("ruled", false));
            if (!res.ok()) { markError(res.code, res.message); break; }
            auto cRes = commitSolidWithBooleanMode(rec, pj, std::move(*res.value));
            if (!cRes.ok()) { markError(cRes.code, cRes.message); break; }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Hole: {
            const TopoRef* host = nullptr;
            TopoRef explicitRef;
            int face = 0;
            if (pj.contains("targetFaceRef") || pj.contains("hostFace")) {
                const auto& selected = pj.contains("targetFaceRef") ? pj.at("targetFaceRef") : pj.at("hostFace");
                if (selected.is_object()) {
                    explicitRef = jsonToTopoRef(selected);
                    host = &explicitRef;
                    if (!selected.contains("surfKind") && !selected.contains("centroid") &&
                        !selected.contains("direction")) {
                        face = selected.value("faceIndex", selected.value("transientIndex", 0));
                        if (face < 1) throw std::invalid_argument("孔定位面无效");
                    }
                } else {
                    face = selected.get<int>();
                    if (face < 1) throw std::invalid_argument("孔定位面无效");
                }
            } else if (!rec.topoRefs.empty() && rec.topoRefs.front().kind == SubshapeKind::Face) {
                host = &rec.topoRefs.front();
            }
            int tgt;
            if (const auto tag = pj.value("targetBodyTag", kNullTag)) tgt = findBodyIndexByTag(tag);
            else if (host && (host->sceneBodyTag || host->bodyFeatureTag)) {
                tgt = findBodyIndexByTag(host->sceneBodyTag);
                if (tgt < 0) tgt = findBodyIndexByTag(host->bodyFeatureTag);
            } else tgt = resolveTargetBodyIndex(pj, rec, false);
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可打孔的目标实体"); break; }
            HoleParams hp;
            hp.type = static_cast<HoleType>(pj.value("holeType", 0));
            hp.diameterMm = evalParamExpr(pj, "diameterMm", expressions_, 10.0);
            hp.depthMm = evalParamExpr(pj, "depthMm", expressions_, 20.0);
            hp.throughAll = pj.value("throughAll", false);
            hp.tipAngleDeg = evalParamExpr(pj, "tipAngleDeg", expressions_, 118.0);
            hp.cboreDiameterMm = evalParamExpr(pj, "cboreDiameterMm", expressions_, 16.0);
            hp.cboreDepthMm = evalParamExpr(pj, "cboreDepthMm", expressions_, 6.0);
            hp.csinkDiameterMm = evalParamExpr(pj, "csinkDiameterMm", expressions_, 18.0);
            hp.csinkAngleDeg = evalParamExpr(pj, "csinkAngleDeg", expressions_, 90.0);
            hp.threadDesignation = pj.value("threadDesignation", "M8");
            hp.threadPitchMm = evalParamExpr(pj, "threadPitchMm", expressions_, 1.25);
            hp.threadDepthMm = evalParamExpr(pj, "threadDepthMm", expressions_, 16.0);
            hp.modelHelicalThread = pj.value("modelHelicalThread", false);

            const auto& body = activeBodies_[tgt].brep;
            if (host && !face) face = hostFaceIndex(body, *host);
            else if (host && (host->kind != SubshapeKind::Face ||
                     ((host->sceneBodyTag || host->bodyFeatureTag) && resolveBodyForRef(*host) != &body)))
                throw std::invalid_argument("孔定位面不属于目标体");
            if (face > body.faceCount()) throw std::invalid_argument("孔定位面无效");
            std::optional<FaceInspectionInfo> placement;
            if (face) {
                placement = body.inspectFace(face);
                hp.axisDirection = -placement->outwardNormal;
            }
            if (pj.contains("axisDirection")) hp.axisDirection = jsonToVec3(pj.at("axisDirection"));
            if (hp.axisDirection.lengthSq() < 1e-16) throw std::invalid_argument("孔轴方向无效");
            hp.axisDirection = hp.axisDirection.normalized();
            for (const auto& cj : pj.value("centers", json::array())) hp.centers.push_back(jsonToVec3(cj));
            if (hp.centers.empty()) {
                if (host && host->hasExactPickPoint) hp.centers.push_back(host->exactPickPoint);
                else hp.centers.push_back(placement ? placement->centroid : Vec3{});
            }
            // Saved centers locate the drill axes. Recompute the entry on the
            // current plane, including oblique axes and every hole in a pattern.
            if (placement && placement->kind == AnalyticSurfaceKind::Plane) {
                const auto& normal = placement->outwardNormal;
                const double slope = normal.dot(hp.axisDirection);
                if (std::abs(slope) < 1e-10) throw std::invalid_argument("孔轴与定位面平行");
                for (auto& center : hp.centers)
                    center = center + hp.axisDirection * (normal.dot(placement->centroid - center) / slope);
            }

            auto res = ModelingOps::makeHoles(activeBodies_[tgt].brep, hp);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::HelicalThread: {
            const int tgt = resolveTargetBodyIndex(pj, rec, false);
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可加工螺纹的目标实体"); break; }
            CoordinateSystem csys = pj.contains("csys") ? jsonToCsys(pj["csys"]) : CoordinateSystem::worldXY();
            double d = evalParamExpr(pj, "nominalDiaMm", expressions_, 12.0);
            bool internal = pj.value("internalThread", false);

            if (!rec.topoRefs.empty() && !pj.contains("csys")) {
                const int fIdx = activeBodies_[tgt].brep.resolveFaceRef(rec.topoRefs.front());
                if (fIdx >= 1) {
                    const auto fi = activeBodies_[tgt].brep.inspectFace(fIdx);
                    if (fi.kind == AnalyticSurfaceKind::Cylinder) {
                        csys = fi.localFrame;
                        if (!pj.contains("nominalDiaMm") && fi.radius > 1e-4) {
                            d = fi.radius * 2.0;
                        }
                        if (!pj.contains("internalThread")) {
                            // Outward normal pointing toward cylinder axis => internal bore!
                            const Vec3 toAxis = fi.localFrame.origin - fi.centroid;
                            internal = (toAxis.dot(fi.outwardNormal) > 0.0);
                        }
                    }
                }
            }

            const double pitch = evalParamExpr(pj, "pitchMm", expressions_, 1.75);
            const double len = evalParamExpr(pj, "lengthMm", expressions_, 20.0);
            auto res = ModelingOps::cutHelicalThread(activeBodies_[tgt].brep, csys, d, pitch, len, internal);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::EdgeBlend: {
            const int tgt = resolveTargetBodyIndex(pj, rec, false);
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可倒圆的目标实体"); break; }
            const double r1 = evalParamExpr(pj, "radiusStartMm", expressions_, evalParamExpr(pj, "radiusMm", expressions_, 3.0));
            const double r2 = evalParamExpr(pj, "radiusEndMm", expressions_, r1);
            std::vector<EdgeBlendItem> items;
            for (const auto& ref : rec.topoRefs) {
                const int eIdx = activeBodies_[tgt].brep.resolveEdgeRef(ref);
                if (eIdx >= 1) items.push_back(EdgeBlendItem{eIdx, r1, r2});
            }
            if (items.empty() && pj.contains("edgeIndices")) {
                for (int idx : pj["edgeIndices"].get<std::vector<int>>()) {
                    items.push_back(EdgeBlendItem{idx, r1, r2});
                }
            }
            auto res = ModelingOps::edgeBlend(activeBodies_[tgt].brep, items);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Chamfer: {
            const int tgt = resolveTargetBodyIndex(pj, rec, false);
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可倒斜角的目标实体"); break; }
            ChamferParams cp;
            cp.mode = static_cast<ChamferMode>(pj.value("mode", 0));
            cp.distance1Mm = evalParamExpr(pj, "distance1Mm", expressions_, 2.0);
            cp.distance2Mm = evalParamExpr(pj, "distance2Mm", expressions_, cp.distance1Mm);
            cp.angleDeg = evalParamExpr(pj, "angleDeg", expressions_, 45.0);
            for (const auto& ref : rec.topoRefs) {
                const int eIdx = activeBodies_[tgt].brep.resolveEdgeRef(ref);
                if (eIdx >= 1) cp.edgeIndices.push_back(eIdx);
            }
            if (cp.edgeIndices.empty() && pj.contains("edgeIndices")) {
                cp.edgeIndices = pj["edgeIndices"].get<std::vector<int>>();
            }
            auto res = ModelingOps::chamferEdges(activeBodies_[tgt].brep, cp);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Shell: {
            const int tgt = resolveTargetBodyIndex(pj, rec, false);
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可抽壳的目标实体"); break; }
            ShellParams sp;
            sp.defaultThicknessMm = evalParamExpr(pj, "thicknessMm", expressions_, 2.0);
            const double alternate = evalParamExpr(pj, "altThicknessMm", expressions_, sp.defaultThicknessMm);
            const auto& body = activeBodies_[tgt].brep;
            auto faceIndex = [&](const json& j) {
                return j.is_object() ? body.resolveFaceRef(jsonToTopoRef(j)) : j.get<int>();
            };
            std::map<int, double> thicknesses;
            for (const char* key : {"altFaceRefs", "altFaceIndices"}) {
                for (const auto& face : pj.value(key, json::array())) thicknesses[faceIndex(face)] = alternate;
            }
            const auto custom = pj.value("customFaceThicknesses", json::array());
            if (custom.is_object()) {
                for (const auto& [index, thickness] : custom.items()) thicknesses[std::stoi(index)] = thickness.get<double>();
            } else for (const auto& item : custom) {
                if (item.is_array()) thicknesses[faceIndex(item.at(0))] = item.at(1).get<double>();
                else {
                    const int face = faceIndex(item.contains("faceRef") ? item.at("faceRef") : item.at("faceIndex"));
                    thicknesses[face] = evalParamExpr(item, "thicknessMm", expressions_, alternate);
                }
            }
            sp.openFaceIndices = pj.value("openFaceIndices", std::vector<int>{});
            const bool hasAlternates = !thicknesses.empty() || pj.contains("altThicknessMm");
            const bool explicitOpen = pj.contains("openFaceIndices") && (hasAlternates || rec.topoRefs.empty());
            if (!explicitOpen) sp.openFaceIndices.clear();
            const auto colorSlots = pj.value("slotColorIndices", pj.value("slotColorIndex", json::array()));
            for (size_t i = 0; i < rec.topoRefs.size(); ++i) {
                if (rec.topoRefs[i].kind != SubshapeKind::Face) continue;
                const int index = body.resolveFaceRef(rec.topoRefs[i]);
                if (index < 1) throw std::invalid_argument("Unresolved shell face");
                const bool altSlot = colorSlots.is_array() ? (i < colorSlots.size() && colorSlots.at(i).get<int>() > 0)
                                                       : colorSlots.get<int>() > 0;
                if (altSlot || (explicitOpen && pj.contains("altThicknessMm") &&
                    std::find(sp.openFaceIndices.begin(), sp.openFaceIndices.end(), index) == sp.openFaceIndices.end()))
                    thicknesses.try_emplace(index, alternate);
                else if (!explicitOpen && !thicknesses.contains(index)) sp.openFaceIndices.push_back(index);
            }
            if (sp.openFaceIndices.empty() && !hasAlternates)
                sp.openFaceIndices = pj.value("openFaceIndices", std::vector<int>{});
            for (auto [index, thickness] : thicknesses) {
                if (index < 1 || index > body.faceCount() || std::abs(thickness) <= 1e-5 ||
                    std::find(sp.openFaceIndices.begin(), sp.openFaceIndices.end(), index) != sp.openFaceIndices.end())
                    throw std::invalid_argument("Invalid alternate shell wall or pierced face");
                sp.customFaceThicknesses.emplace_back(index, thickness);
            }
            auto res = ModelingOps::shellSolid(activeBodies_[tgt].brep, sp);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Draft: {
            const int tgt = resolveTargetBodyIndex(pj, rec, false);
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可拔模的目标实体"); break; }
            DraftFaceParams dp;
            dp.pullDirection = jsonToVec3(pj.value("pullDirection", json::array()), {0.0, 0.0, 1.0}).normalized();
            if (pj.contains("neutralPlane")) dp.neutralPlane = jsonToCsys(pj["neutralPlane"]);
            dp.angleDeg = evalParamExpr(pj, "angleDeg", expressions_, 3.0);
            for (const auto& ref : rec.topoRefs) {
                const int fIdx = activeBodies_[tgt].brep.resolveFaceRef(ref);
                if (fIdx >= 1) dp.faceIndices.push_back(fIdx);
            }
            if (dp.faceIndices.empty() && pj.contains("faceIndices")) {
                dp.faceIndices = pj["faceIndices"].get<std::vector<int>>();
            }
            auto res = ModelingOps::draftFaces(activeBodies_[tgt].brep, dp);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Rib: {
            const int tgt = resolveTargetBodyIndex(pj, rec, false);
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可添加加强筋的目标实体"); break; }
            CoordinateSystem plane = pj.contains("plane") ? jsonToCsys(pj["plane"]) : CoordinateSystem::worldZX();
            std::vector<Vec2> spine;
            for (const auto& v : pj.value("spineUV", json::array())) spine.push_back(jsonToVec2(v));
            if (spine.size() < 2) {
                const SafeTag skTag = pj.value("sketchTag", rec.parentTags.empty() ? kNullTag : rec.parentTags.front());
                if (auto* skFeat = findFeature(skTag); skFeat && skFeat->ownedSketch) {
                    plane = skFeat->ownedSketch->plane();
                    for (const auto& cv : skFeat->ownedSketch->curves()) {
                        if (cv.construction) continue;
                        if (cv.type == SketchCurveType::LineSegment) {
                            const auto* p1 = skFeat->ownedSketch->findPoint(cv.p1);
                            const auto* p2 = skFeat->ownedSketch->findPoint(cv.p2);
                            if (p1 && p2) {
                                if (spine.empty()) spine.push_back(p1->pos);
                                spine.push_back(p2->pos);
                            }
                        }
                    }
                }
            }
            const double thk = evalParamExpr(pj, "thicknessMm", expressions_, 3.0);
            const double dep = evalParamExpr(pj, "depthMm", expressions_, 20.0);
            auto res = ModelingOps::makeRib(activeBodies_[tgt].brep, plane, spine, thk, dep);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Boolean: {
            if (activeBodies_.size() < 2) { markError(ErrorCode::InvalidInput, "布尔运算至少需要两个实体"); break; }
            const BooleanMode mode = parseBooleanMode(pj, BooleanMode::Unite);
            const bool keepToolBody = pj.value("keepToolBody", false);

            auto operand = [&](const char* bodyKey, const char* featureKey, std::size_t slot) {
                SafeTag bodyTag = pj.value(bodyKey, kNullTag);
                const SafeTag featureTag = pj.value(featureKey, kNullTag);
                if (!bodyTag && !featureTag && slot < rec.topoRefs.size()) {
                    const auto& ref = rec.topoRefs[slot];
                    bodyTag = ref.sceneBodyTag ? ref.sceneBodyTag : ref.bodyFeatureTag;
                }
                if (!bodyTag && !featureTag) return -1;
                const int idx = findBodyIndexByTag(bodyTag ? bodyTag : featureTag);
                // An explicit feature must have produced a live body in this replay.
                if (idx < 0 || (featureTag && (!upstreamBodyTags.contains(featureTag) ||
                    findBodyIndexByTag(featureTag) != idx)))
                    throw std::invalid_argument(slot ? "布尔工具体已丢失或被抑制" : "布尔目标体已丢失或被抑制");
                return idx;
            };
            int targetIdx = operand("targetBodyTag", "targetFeatureTag", 0);
            int toolIdx = operand("toolBodyTag", "toolFeatureTag", 1);
            // Legacy operations may omit one or both operands. Never replace a
            // recorded operand, including a tool which now aliases its target.
            auto firstOther = [&](int exclude) {
                for (int i = 0; i < static_cast<int>(activeBodies_.size()); ++i) {
                    const auto& body = activeBodies_[i];
                    if (i != exclude && !body.isSheet && !body.isCurve) return i;
                }
                return exclude == 0 ? 1 : 0;
            };
            if (targetIdx < 0) targetIdx = firstOther(toolIdx);
            if (toolIdx < 0) toolIdx = firstOther(targetIdx);

            if (targetIdx < 0 || toolIdx < 0 || targetIdx == toolIdx) {
                markError(ErrorCode::InvalidInput, "请选择两个不同的目标体与工具体");
                break;
            }

            readIndex(targetIdx);
            readIndex(toolIdx);
            auto res = ModelingOps::booleanOp(activeBodies_[targetIdx].brep, activeBodies_[toolIdx].brep, mode);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(targetIdx, rec, std::move(*res.value));
            if (!keepToolBody) {
                if (use) use->consumed.insert(activeBodies_[toolIdx].bodyTag);
                activeBodies_.erase(activeBodies_.begin() + toolIdx);
            }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::SplitBody: {
            const int tgt = resolveTargetBodyIndex(pj, rec, false);
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可拆分的目标实体"); break; }

            CoordinateSystem plane = CoordinateSystem::worldZX();
            if (pj.contains("splitPlane")) {
                plane = jsonToCsys(pj["splitPlane"]);
            } else if (pj.contains("plane")) {
                plane = jsonToCsys(pj["plane"]);
            } else if (pj.contains("datumTag")) {
                if (const auto* dtm = findDatumByTag(pj.value("datumTag", kNullTag))) {
                    plane = dtm->csys;
                }
            } else {
                // Check if a planar face or datum was passed in topoRefs (e.g. Slot 2 split tool)
                for (std::size_t rIdx = 0; rIdx < rec.topoRefs.size(); ++rIdx) {
                    const TopoRef& r = rec.topoRefs[rIdx];
                    if (const auto* dtm = findDatumByTag(r.bodyFeatureTag)) {
                        plane = dtm->csys;
                        break;
                    }
                    if (r.kind == SubshapeKind::Face && (rIdx > 0 || pj.contains("targetBodyTag"))) {
                        if (const BrepBody* b = resolveBodyForRef(r)) {
                            const int fIdx = b->resolveFaceRef(r);
                            if (fIdx >= 1) {
                                const auto fi = b->inspectFace(fIdx);
                                if (fi.kind == AnalyticSurfaceKind::Plane) {
                                    plane = fi.localFrame;
                                    break;
                                }
                            }
                        }
                    }
                }
            }
            if (pj.contains("offsetMm")) {
                plane.origin = plane.origin + plane.zAxis * evalParamExpr(pj, "offsetMm", expressions_, 0.0);
            }

            auto res = ModelingOps::splitBodyByPlane(activeBodies_[tgt].brep, plane);
            if (!res.ok() || res.value->empty()) { markError(res.code, res.message); break; }

            const std::string baseName = activeBodies_[tgt].name.empty() ? rec.name : activeBodies_[tgt].name;
            replaceTargetBody(tgt, rec, std::move((*res.value)[0]));
            for (std::size_t k = 1; k < res.value->size(); ++k) {
                SceneBodyObject piece;
                piece.bodyTag = (k == 1 && findBodyIndexByTag(rec.tag) < 0)
                                    ? rec.tag
                                    : (rec.tag * 100 + static_cast<SafeTag>(k));
                piece.ownerFeatureTag = rec.tag;
                piece.name = baseName + " (拆分块 " + std::to_string(k + 1) + ")";
                piece.isSheet = (*res.value)[k].isSheetBody();
                piece.isCurve = false;
                piece.brep = std::move((*res.value)[k]);
                rec.producedBodyTags.push_back(piece.bodyTag);
                activeBodies_.push_back(std::move(piece));
            }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Pattern: {
            const int tgt = patternTarget(rec, pj);
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可阵列的目标实体"); break; }
            PatternParams pp;
            pp.type = static_cast<PatternParams::Type>(pj.value("patternType", 0));
            pp.dir1 = jsonToVec3(pj.value("dir1", json::array()), {1.0, 0.0, 0.0});
            pp.count1 = static_cast<int>(evalParamExpr(pj, "count1", expressions_, 3.0));
            pp.pitch1Mm = evalParamExpr(pj, "pitch1Mm", expressions_, 30.0);
            pp.dir2 = jsonToVec3(pj.value("dir2", json::array()), {0.0, 1.0, 0.0});
            pp.count2 = static_cast<int>(evalParamExpr(pj, "count2", expressions_, 1.0));
            pp.pitch2Mm = evalParamExpr(pj, "pitch2Mm", expressions_, 30.0);
            pp.axisOrigin = jsonToVec3(pj.value("axisOrigin", json::array()), {0.0, 0.0, 0.0});
            pp.axisDir = jsonToVec3(pj.value("axisDir", json::array()), {0.0, 0.0, 1.0});
            pp.circularCount = static_cast<int>(evalParamExpr(pj, "circularCount", expressions_, 6.0));
            pp.spanAngleDeg = evalParamExpr(pj, "spanAngleDeg", expressions_, 360.0);
            if (pp.type == PatternParams::Type::AlongCurve) {
                pp.pathCount = static_cast<int>(evalParamExpr(pj, "pathCount", expressions_, pp.pathCount));
                pp.alignToCurveTangent = pj.value("alignToCurveTangent", true);
                if (pj.contains("pathTag")) {
                    const auto tag = pj.at("pathTag").get<SafeTag>();
                    const int path = findBodyIndexByTag(tag);
                    if (path >= 0) pp.pathWireOrEdge = activeBodies_[path].brep;
                    else if (sketchBuiltProfiles.contains(tag)) pp.pathWireOrEdge = sketchBuiltProfiles.at(tag);
                } else {
                    for (const auto& ref : rec.topoRefs) if (ref.kind == SubshapeKind::Edge) {
                        pp.pathWireOrEdge = extractSubshapeAsBody(ref);
                        break;
                    }
                }
            }
            auto res = featureScope(pj) ? repeatFeature(rec, pj, tgt, &pp, nullptr)
                : ModelingOps::patternBody(activeBodies_[tgt].brep, pp, pj.value("uniteInstances", false));
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Mirror: {
            const int tgt = patternTarget(rec, pj);
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可镜像的目标实体"); break; }
            CoordinateSystem plane = pj.contains("mirrorPlane") ? jsonToCsys(pj["mirrorPlane"]) : CoordinateSystem::worldYZ();
            if (pj.contains("datumTag")) {
                if (const auto* dtm = findDatumByTag(pj.value("datumTag", kNullTag))) {
                    plane = dtm->csys;
                }
            }
            const bool uniteWithOrig = pj.value("uniteWithOriginal", true);
            auto res = featureScope(pj) ? repeatFeature(rec, pj, tgt, nullptr, &plane)
                : ModelingOps::mirrorBody(activeBodies_[tgt].brep, plane, uniteWithOrig);
            if (!res.ok()) { markError(res.code, res.message); break; }
            if (featureScope(pj) || uniteWithOrig) {
                replaceTargetBody(tgt, rec, std::move(*res.value));
            } else {
                pushNewSceneBody(rec, std::move(*res.value), activeBodies_[tgt].isSheet, activeBodies_[tgt].isCurve);
            }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::ScaleBody: {
            const int tgt = resolveTargetBodyIndex(pj, rec, false);
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可缩放的目标实体"); break; }
            const Vec3 c = jsonToVec3(pj.value("center", json::array()), {0.0, 0.0, 0.0});
            const double sf = evalParamExpr(pj, "scaleFactor", expressions_, 1.0);
            const bool anisotropic = pj.contains("scaleXYZ") || pj.contains("scaleX") || pj.contains("scaleY") || pj.contains("scaleZ");
            Vec3 scale{evalParamExpr(pj, "scaleX", expressions_, sf), evalParamExpr(pj, "scaleY", expressions_, sf),
                       evalParamExpr(pj, "scaleZ", expressions_, sf)};
            if (pj.contains("scaleXYZ")) {
                const auto& factors = pj.at("scaleXYZ");
                if (!factors.is_array() || factors.size() != 3) throw std::invalid_argument("scaleXYZ requires three factors");
                auto factor = [&](size_t i) {
                    const auto& value = factors.at(i);
                    if (value.is_number()) return value.get<double>();
                    auto result = expressions_.evaluateFormula(value.get<std::string>());
                    if (!result.ok()) throw std::invalid_argument(result.message);
                    return *result.value;
                };
                scale = {factor(0), factor(1), factor(2)};
            }
            auto res = anisotropic ? ModelingOps::scaleBodyAnisotropic(activeBodies_[tgt].brep, c, scale)
                                   : ModelingOps::scaleBodyUniform(activeBodies_[tgt].brep, c, sf);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        // Synchronous Modeling (ADM)
        case FeatureKind::SyncDeleteFace: {
            const int tgt = resolveTargetBodyIndex(pj, rec, false);
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有目标实体"); break; }
            const auto faces = selectedFaces(activeBodies_[tgt].brep, rec.topoRefs.size(), "faceIndices");
            auto res = SyncModelingOps::deleteFacesAndHeal(activeBodies_[tgt].brep, faces);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::SyncPullFace: {
            const int tgt = resolveTargetBodyIndex(pj, rec, false);
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有目标实体"); break; }
            const auto faces = selectedFaces(activeBodies_[tgt].brep, rec.topoRefs.size(), "faceIndices");
            const double dist = evalParamExpr(pj, "offsetDistanceMm", expressions_, 5.0);
            auto res = SyncModelingOps::pullOrOffsetFaces(activeBodies_[tgt].brep, faces, dist);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::SyncMoveFace:
        case FeatureKind::SyncCopyPasteFace:
        case FeatureKind::SyncPatternFace:
        case FeatureKind::SyncResizeChamfer:
        case FeatureKind::SyncRadiateFace:
        case FeatureKind::SyncOptimizeBody: {
            const int tgt = targetIndex();
            const auto& body = activeBodies_[tgt].brep;
            Result<BrepBody> res;
            if (rec.kind == FeatureKind::SyncOptimizeBody) {
                res = SyncModelingOps::optimizeAndHealBody(body, number("toleranceMm", 1e-3));
            } else {
                const auto faces = selectedFaces(body, rec.topoRefs.size(), "faceIndices");
                if (faces.empty()) throw std::invalid_argument("Select source faces");
                if (rec.kind == FeatureKind::SyncMoveFace)
                    res = SyncModelingOps::moveFaces(body, faces, faceTransform(pj, expressions_));
                else if (rec.kind == FeatureKind::SyncCopyPasteFace)
                    res = SyncModelingOps::copyPasteFaces(body, faces, faceTransform(pj, expressions_));
                else if (rec.kind == FeatureKind::SyncResizeChamfer)
                    res = SyncModelingOps::resizeChamferFace(body, faces.front(), number("newDistanceMm", 2.0));
                else if (rec.kind == FeatureKind::SyncRadiateFace)
                    res = SyncModelingOps::radiateFaces(body, faces, vector("axisOrigin"), vector("axisDir", {0, 0, 1}),
                                                        number("radialDeltaMm", 5.0));
                else if (pj.value("patternType", 0) == 0)
                    res = SyncModelingOps::patternFacesLinear(body, faces, vector("dir1", {1, 0, 0}),
                        static_cast<int>(number("count1", 3)), number("pitch1Mm", 30), vector("dir2", {0, 1, 0}),
                        static_cast<int>(number("count2", 1)), number("pitch2Mm", 20));
                else if (pj.value("patternType", 0) == 1)
                    res = SyncModelingOps::patternFacesCircular(body, faces, vector("axisOrigin"), vector("axisDir", {0, 0, 1}),
                        static_cast<int>(number("totalCount", number("circularCount", 6))), number("spanAngleDeg", 360));
                else throw std::invalid_argument("Unknown face pattern type");
            }
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::SyncReplaceFace:
        case FeatureKind::SyncMirrorFace: {
            const int tgt = targetIndex();
            const auto& body = activeBodies_[tgt].brep;
            const bool mirror = rec.kind == FeatureKind::SyncMirrorFace;
            const char* planeKey = mirror ? "mirrorPlane" : "replacementPlane";
            size_t sourceCount = rec.topoRefs.size();
            std::optional<CoordinateSystem> plane;
            BrepBody surface;
            const bool pickedReference = sourceCount > pj.value("firstSlotCount", sourceCount) ||
                (sourceCount && !pj.contains(planeKey) && !pj.value("replacementBodyTag", kNullTag) &&
                 (sourceCount >= 2 || pj.contains("faceIndices")));
            if (pickedReference) {
                const auto& reference = rec.topoRefs[--sourceCount];
                if (const auto* datum = findDatumByTag(reference.bodyFeatureTag)) plane = datum->csys;
                else surface = extractSubshapeAsBody(reference);
            } else if (!mirror && pj.value("replacementBodyTag", kNullTag)) {
                const auto tag = pj.at("replacementBodyTag").get<SafeTag>();
                if (sourceCount && (rec.topoRefs.back().sceneBodyTag == tag || rec.topoRefs.back().bodyFeatureTag == tag)
                    && (sourceCount > 1 || pj.contains("faceIndices"))) {
                    surface = extractSubshapeAsBody(rec.topoRefs[--sourceCount]);
                } else {
                    surface = bodyForTag(tag);
                }
            } else if (pj.contains(planeKey)) {
                plane = jsonToCsys(pj.at(planeKey));
            }
            auto faces = selectedFaces(body, sourceCount, "faceIndices");
            if (faces.empty()) throw std::invalid_argument("Select target faces");
            Result<BrepBody> res;
            if (mirror) {
                if (!plane && surface.faceCount() == 1 && surface.inspectFace(1).kind == AnalyticSurfaceKind::Plane)
                    plane = surface.inspectFace(1).localFrame;
                if (!plane) throw std::invalid_argument("Mirror requires a planar reference");
                res = SyncModelingOps::mirrorFaces(body, faces, *plane);
            } else if (plane && faces.size() == 1) {
                res = SyncModelingOps::replaceFaceWithPlane(body, faces.front(), *plane);
            } else {
                if (plane) {
                    const auto box = body.boundingBox();
                    surface = datumFace(*plane, box.diagonal() + (box.center() - plane->origin).length() + 1.0);
                }
                if (surface.isNull()) throw std::invalid_argument("Select a replacement face or sheet");
                res = SyncModelingOps::replaceFacesWithSurface(body, faces, surface);
            }
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::SyncRelation:
        case FeatureKind::SyncDriveDimension: {
            const int tgt = targetIndex();
            const auto& body = activeBodies_[tgt].brep;
            const bool relation = rec.kind == FeatureKind::SyncRelation;
            const int kind = relation ? pj.value("relationKind", 0) : pj.value("dimKind", 0);
            size_t motionCount = rec.topoRefs.size();
            int stationary = pj.value("stationaryFaceIndex", 0);
            if ((relation || kind < 2) && motionCount) {
                const auto& last = rec.topoRefs.back();
                if (last.kind == SubshapeKind::Face && (!stationary || hostFaceIndex(body, last) == stationary)) {
                    stationary = hostFaceIndex(body, last);
                    --motionCount;
                }
            }
            auto faces = selectedFaces(body, motionCount, "motionFaceIndices");
            if (faces.empty() && pj.contains("motionFaceIndex")) faces.push_back(pj.at("motionFaceIndex").get<int>());
            if (faces.empty()) throw std::invalid_argument("Select a motion face");
            Result<BrepBody> res;
            if (relation) {
                if (kind < 0 || kind > static_cast<int>(SyncRelationKind::Symmetric))
                    throw std::invalid_argument("Unknown face relation");
                const auto plane = pj.contains("symmetryPlane") ? jsonToCsys(pj.at("symmetryPlane")) : CoordinateSystem::worldYZ();
                res = SyncModelingOps::applyFaceRelation(body, static_cast<SyncRelationKind>(kind), faces, stationary, plane);
            } else {
                const double target = number("targetValue", std::numeric_limits<double>::quiet_NaN());
                switch (kind) {
                case 0: res = SyncModelingOps::driveLinearDimension(body, stationary, faces, target); break;
                case 1: res = SyncModelingOps::driveAngularDimension(body, stationary, faces, target); break;
                case 2:
                case 3: res = SyncModelingOps::driveRadialDimension(body, faces.front(), target, kind == 2); break;
                default: throw std::invalid_argument("Unknown driving dimension");
                }
            }
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::SyncResizeCylinder:
        case FeatureKind::SyncResizeBlend: {
            const int tgt = targetIndex();
            const auto& body = activeBodies_[tgt].brep;
            auto faces = selectedFaces(body, rec.topoRefs.size(), "faceIndices");
            if (faces.empty() && rec.topoRefs.empty() && !pj.contains("faceIndices")) faces.push_back(1);
            auto res = rec.kind == FeatureKind::SyncResizeCylinder
                ? SyncModelingOps::resizeCylinderFaces(body, faces, number("newDiameterMm", number("diameterMm", 12.0)))
                : SyncModelingOps::editBlendRadius(body, faces, number("newRadiusMm", number("radiusMm", 5.0)));
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        // 3D Curves & Surfaces
        case FeatureKind::Curve3D: {
            const std::string sub = toLowerAscii(pj.value("subType", pj.value("type", pj.value("mode", "helix"))));
            Result<BrepBody> res = Result<BrepBody>::failure(ErrorCode::InvalidInput, "未知的 3D 曲线子类型: " + sub);

            if (sub == "point" || sub == "point_set") {
                std::vector<Vec3> points;
                for (const auto& p : pj.value("points", json::array())) points.push_back(jsonToVec3(p));
                if (pj.contains("point")) points.push_back(vector("point"));
                if (points.empty() && sub == "point") {
                    Vec3 p = vector("position");
                    if (!rec.topoRefs.empty() && !extractPointFromRef(rec.topoRefs.front(), p))
                        throw std::invalid_argument("Unresolved point selection");
                    points.push_back(p);
                }
                if (points.empty() && !rec.topoRefs.empty() && rec.topoRefs.front().kind == SubshapeKind::Vertex) {
                    for (const auto& ref : rec.topoRefs) {
                        Vec3 p;
                        if (!extractPointFromRef(ref, p)) throw std::invalid_argument("Unresolved point selection");
                        points.push_back(p);
                    }
                }
                if (points.empty()) {
                    auto samples = CurveSurfaceOps::samplePointsAlongCurve(inputAt(0, "curveTag"),
                        static_cast<int>(number("pointCount", number("count", 10))));
                    if (!samples.ok()) { markError(samples.code, samples.message); break; }
                    points = std::move(*samples.value);
                }
                std::vector<BrepBody> vertices;
                for (const auto& p : points) vertices.emplace_back(BRepBuilderAPI_MakeVertex(gp_Pnt(p.x, p.y, p.z)).Vertex());
                res = Result<BrepBody>::success(compoundOf(vertices));
            } else if (sub == "line") {
                Vec3 p1 = jsonToVec3(pj.contains("p1") ? pj["p1"] : pj.value("startPoint", json::array()), {0.0, 0.0, 0.0});
                Vec3 p2 = jsonToVec3(pj.contains("p2") ? pj["p2"] : pj.value("endPoint", json::array()), {50.0, 0.0, 0.0});
                if (!pj.contains("p1") && !pj.contains("startPoint") && rec.topoRefs.size() >= 2) {
                    extractPointFromRef(rec.topoRefs[0], p1);
                    extractPointFromRef(rec.topoRefs[1], p2);
                }
                res = CurveSurfaceOps::makeLine3D(p1, p2);
            } else if (sub == "arc") {
                const Vec3 p1 = jsonToVec3(pj.value("p1", json::array()), {0.0, 0.0, 0.0});
                const Vec3 pm = jsonToVec3(pj.value("pMid", json::array()), {25.0, 15.0, 0.0});
                const Vec3 p2 = jsonToVec3(pj.value("p2", json::array()), {50.0, 0.0, 0.0});
                res = CurveSurfaceOps::makeArc3Points(p1, pm, p2);
            } else if (sub == "circle") {
                const CoordinateSystem csys = pj.contains("csys") ? jsonToCsys(pj["csys"]) : CoordinateSystem::worldXY();
                res = CurveSurfaceOps::makeCircle3D(csys, evalParamExpr(pj, "radiusMm", expressions_, 20.0));
            } else if (sub == "helix") {
                CoordinateSystem csys = pj.contains("csys") ? jsonToCsys(pj["csys"]) : CoordinateSystem::worldXY();
                const double rDef = evalParamExpr(pj, "radiusMm", expressions_, 20.0);
                const double rStart = evalParamExpr(pj, "radiusStartMm", expressions_, rDef);
                const double rEnd = evalParamExpr(pj, "radiusEndMm", expressions_, rStart);
                res = CurveSurfaceOps::makeHelix(
                    csys,
                    rStart,
                    rEnd,
                    evalParamExpr(pj, "pitchMm", expressions_, 8.0),
                    evalParamExpr(pj, "turns", expressions_, 4.0),
                    pj.value("rightHanded", true));
            } else if (sub == "spline" || sub == "studio_spline") {
                std::vector<Vec3> pts;
                for (const auto& v : pj.value("points", json::array())) pts.push_back(jsonToVec3(v));
                if (pts.size() < 2) {
                    for (const auto& r : rec.topoRefs) {
                        Vec3 p{};
                        if (extractPointFromRef(r, p)) pts.push_back(p);
                    }
                }
                std::optional<Vec3> sTan = std::nullopt;
                std::optional<Vec3> eTan = std::nullopt;
                if (pj.contains("startTangent")) sTan = jsonToVec3(pj["startTangent"]);
                if (pj.contains("endTangent")) eTan = jsonToVec3(pj["endTangent"]);
                res = CurveSurfaceOps::makeStudioSplineThroughPoints(pts, pj.value("closed", false), sTan, eTan);
            } else if (sub == "bridge") {
                BrepBody curveA = inputAt(0, "curveATag");
                BrepBody curveB = inputAt(1, "curveBTag");
                if (curveA.isNull() || curveB.isNull()) {
                    res = Result<BrepBody>::failure(ErrorCode::InvalidInput, "桥接曲线需要选择两条曲线或边");
                } else {
                    const double scale = evalParamExpr(
                        pj, "tangentMagnitudeScale", expressions_, evalParamExpr(pj, "tangentScale", expressions_, 1.0));
                    res = CurveSurfaceOps::makeBridgeCurve(
                        curveA,
                        pj.value("atEndOfA", true),
                        curveB,
                        pj.value("atStartOfB", true),
                        scale);
                }
            } else if (sub == "intersect" || sub == "intersection") {
                BrepBody bodyA = inputAt(0, "bodyATag");
                BrepBody bodyB = inputAt(1, "bodyBTag");
                if ((bodyA.isNull() || bodyB.isNull()) && activeBodies_.size() >= 2) {
                    if (bodyA.isNull()) bodyA = activeBodies_[0].brep;
                    if (bodyB.isNull()) bodyB = activeBodies_[1].brep;
                }
                if (bodyA.isNull() || bodyB.isNull()) {
                    res = Result<BrepBody>::failure(ErrorCode::InvalidInput, "求交曲线需要两个面或实体");
                } else {
                    res = CurveSurfaceOps::intersectionCurve(bodyA, bodyB);
                }
            } else if (sub == "project") {
                BrepBody crv = inputAt(0, "curveTag");
                BrepBody surf = inputAt(1, "targetBodyTag");
                if (surf.isNull()) {
                    const int sIdx = findTargetSolidIndex(kNullTag);
                    if (sIdx >= 0) surf = activeBodies_[sIdx].brep;
                }
                const Vec3 projDir = vector("projectionDir", vector("direction", {0, 0, -1}));
                res = CurveSurfaceOps::projectCurveOntoBody(crv, surf, projDir);
            } else if (sub == "combined_projection") {
                res = CurveSurfaceOps::makeCombinedProjectionCurve(inputAt(0, "curveATag"), vector("dirA", {0, 0, 1}),
                                                                   inputAt(1, "curveBTag"), vector("dirB", {0, 1, 0}));
            } else if (sub == "wrap_cylinder" || sub == "unwrap_cylinder") {
                auto frame = jsonToCsys(pj.value("axisCsys", pj.value("cylinderAxisFrame", pj.value("csys", json::object()))));
                double radius = number("cylinderRadiusMm", number("radiusMm", 20));
                if (rec.topoRefs.size() >= 2 && rec.topoRefs[1].kind == SubshapeKind::Face) {
                    const auto& ref = rec.topoRefs[1];
                    const auto* host = resolveBodyForRef(ref);
                    if (!host) throw std::invalid_argument("Unresolved cylinder face");
                    const auto info = host->inspectFace(hostFaceIndex(*host, ref));
                    if (info.kind != AnalyticSurfaceKind::Cylinder) throw std::invalid_argument("Select a cylindrical face");
                    frame = info.localFrame;
                    radius = info.radius;
                }
                const auto curve = inputAt(0, "curveTag");
                res = sub == "wrap_cylinder" ? CurveSurfaceOps::wrapCurveOntoCylinder(curve, frame, radius)
                                              : CurveSurfaceOps::unwrapCurveFromCylinder(curve, frame, radius);
            } else if (sub == "law_curve") {
                res = CurveSurfaceOps::makeLawCurve(pj.value("xtFormula", "t"), pj.value("ytFormula", "0"),
                    pj.value("ztFormula", "0"), number("tStart", 0), number("tEnd", 1),
                    static_cast<int>(number("sampleCount", 96)), &expressions_, jsonToCsys(pj.value("csys", json::object())));
            } else if (sub == "composite") {
                auto tags = pj.value("curveTags", pj.value("bodyTags", std::vector<SafeTag>{}));
                std::vector<BrepBody> curves;
                if (tags.empty() && !rec.topoRefs.empty()) {
                    for (const auto& ref : rec.topoRefs) curves.push_back(extractSubshapeAsBody(ref));
                } else {
                    curves = bodiesForTags(tags.empty() ? rec.parentTags : tags);
                }
                res = CurveSurfaceOps::makeCompositeCurve(curves);
            } else if (sub == "isoparametric") {
                const int tgt = targetIndex(true);
                const auto& body = activeBodies_[tgt].brep;
                const auto faces = selectedFaces(body, rec.topoRefs.size(), "faceIndices");
                auto curves = CurveSurfaceOps::extractIsoparametricCurves(body, faces.empty() ? 1 : faces.front(),
                    pj.value("uDirection", true), static_cast<int>(number("count", 5)));
                if (!curves.ok()) { markError(curves.code, curves.message); break; }
                res = Result<BrepBody>::success(compoundOf(*curves.value));
            }

            if (!res.ok()) { markError(res.code, res.message); break; }
            sketchBuiltProfiles[rec.tag] = *res.value;
            pushNewSceneBody(rec, std::move(*res.value), false, true);
            rec.upToDate = true;
            break;
        }

        case FeatureKind::SurfaceBuilder: {
            const std::string sub = toLowerAscii(pj.value("subType", pj.value("type", pj.value("mode", "throughcurves"))));
            std::vector<BrepBody> inputs;
            const bool pickedSlots = pj.contains("firstSlotCount") || sub == "through_curve_mesh" ||
                                     sub == "bridge_surface" || sub == "multi_guide_sweep";
            std::vector<SafeTag> inputTags = rec.parentTags;
            for (const char* arrKey : {"sectionTags", "wireTags", "inputTags"}) {
                if (inputTags.empty() && pj.contains(arrKey) && pj[arrKey].is_array()) {
                    inputTags = pj[arrKey].get<std::vector<SafeTag>>();
                }
            }
            if (rec.topoRefs.empty() || !pickedSlots) {
                for (SafeTag pt : inputTags) {
                    auto body = bodyForTag(pt);
                    if (!body.isNull()) inputs.push_back(std::move(body));
                }
            }
            for (const auto& r : rec.topoRefs) {
                BrepBody sb = extractSubshapeAsBody(r);
                if (!sb.isNull()) inputs.push_back(std::move(sb));
                else if (pickedSlots) throw std::invalid_argument("Unresolved surface construction input");
            }
            if (inputs.empty() && pj.contains("targetBodyTag")) {
                auto body = bodyForTag(pj.value("targetBodyTag", kNullTag));
                if (!body.isNull()) inputs.push_back(std::move(body));
            }

            Result<BrepBody> res = Result<BrepBody>::failure(ErrorCode::InvalidInput, "曲面构造输入不足 (" + sub + ")");
            if (sub == "ruled") {
                if (inputs.size() >= 2) {
                    res = CurveSurfaceOps::makeRuledSurface(inputs[0], inputs[1]);
                }
            } else if (sub == "throughcurves" || sub == "through_curves") {
                if (inputs.size() >= 2) {
                    res = CurveSurfaceOps::makeThroughCurvesSurface(inputs, pj.value("smooth", true));
                }
            } else if (sub == "nsided" || sub == "fill_nsided" || sub == "fill") {
                std::vector<Vec3> guides;
                for (const auto& gv : pj.value("guidePoints", json::array())) guides.push_back(jsonToVec3(gv));
                if (!inputs.empty()) {
                    res = CurveSurfaceOps::makeNSidedFillSurface(inputs, guides);
                }
            } else if (sub == "offset") {
                if (inputs.empty()) {
                    const int shIdx = resolveTargetBodyIndex(pj, rec, true);
                    if (shIdx >= 0) inputs.push_back(activeBodies_[shIdx].brep);
                }
                if (!inputs.empty()) {
                    res = CurveSurfaceOps::offsetSurface(inputs[0], evalParamExpr(pj, "offsetMm", expressions_, 5.0));
                }
            } else if (sub == "extend" || sub == "extend_sheet") {
                if (inputs.empty()) {
                    const int shIdx = resolveTargetBodyIndex(pj, rec, true);
                    if (shIdx >= 0) inputs.push_back(activeBodies_[shIdx].brep);
                }
                if (!inputs.empty()) {
                    res = CurveSurfaceOps::extendSheetUniform(inputs[0], number("extensionLengthMm", number("extensionMm", 10)));
                }
            } else if (sub == "boundedplane" || sub == "bounded_plane") {
                if (inputs.size() > 1 && (rec.topoRefs.size() > 1 || rec.topoRefs.empty())) {
                    BRepBuilderAPI_MakeWire loop;
                    for (const auto& boundary : inputs) {
                        for (int i = 1; i <= boundary.edgeCount(); ++i) {
                            loop.Add(boundary.edgeAt(i));
                            if (!loop.IsDone()) throw std::invalid_argument("Select connected planar boundary edges in order");
                        }
                    }
                    res = CurveSurfaceOps::makeBoundedPlane(BrepBody(loop.Wire()));
                } else if (!inputs.empty()) {
                    res = CurveSurfaceOps::makeBoundedPlane(inputs[0]);
                }
            } else if (sub == "extruded" || sub == "extrude" || sub == "extruded_sheet") {
                if (!inputs.empty()) {
                    const Vec3 dir = jsonToVec3(pj.value("direction", json::array()), {0.0, 0.0, 1.0});
                    res = CurveSurfaceOps::makeExtrudedSheet(inputs[0], dir, evalParamExpr(pj, "lengthMm", expressions_, 30.0));
                }
            } else if (sub == "revolved" || sub == "revolve" || sub == "revolved_sheet") {
                if (!inputs.empty()) {
                    const Vec3 orig = jsonToVec3(pj.value("axisOrigin", json::array()), {0.0, 0.0, 0.0});
                    const Vec3 dir = vector("axisDir", vector("axisDirection", {0, 1, 0}));
                    res = CurveSurfaceOps::makeRevolvedSheet(inputs[0], orig, dir, evalParamExpr(pj, "angleDeg", expressions_, 360.0));
                }
            } else if (sub == "through_curve_mesh") {
                auto u = bodiesForTags(pj.value("uBodyTags", std::vector<SafeTag>{}));
                auto v = bodiesForTags(pj.value("vBodyTags", std::vector<SafeTag>{}));
                if (u.empty() && v.empty() && !inputs.empty()) {
                    const size_t split = pj.value("uCurveCount", pj.value("uCount", inputs.size() / 2));
                    if (split > inputs.size()) throw std::invalid_argument("U curve count exceeds selected curves");
                    u.assign(inputs.begin(), inputs.begin() + split);
                    v.assign(inputs.begin() + split, inputs.end());
                } else if (u.empty() && v.empty()) {
                    // Both families lie on the same bilinear saddle, with nine exact intersections.
                    const auto frame = jsonToCsys(pj.value("csys", json::object()));
                    const double height = number("heightMm", 15);
                    const double halfWidth = number("widthMm", 80) / 2;
                    const double halfDepth = number("depthMm", 60) / 2;
                    auto station = [&](double x, double y) {
                        return frame.toWorld({x * halfWidth, y * halfDepth}, height * x * y);
                    };
                    for (int i = -1; i <= 1; ++i) {
                        auto row = CurveSurfaceOps::makeLine3D(station(-1, i), station(1, i));
                        auto column = CurveSurfaceOps::makeLine3D(station(i, -1), station(i, 1));
                        if (!row.ok() || !column.ok()) throw std::invalid_argument("Invalid showcase mesh dimensions");
                        u.push_back(std::move(*row.value));
                        v.push_back(std::move(*column.value));
                    }
                }
                res = CurveSurfaceOps::makeThroughCurveMesh(u, v);
            } else if (sub == "bridge_surface") {
                std::vector<const TopoRef*> faces, edges, wholeBodies;
                for (const auto& ref : rec.topoRefs) {
                    if (ref.kind == SubshapeKind::Face) faces.push_back(&ref);
                    else if (ref.kind == SubshapeKind::Edge) edges.push_back(&ref);
                    else wholeBodies.push_back(&ref);
                }
                struct Boundary { BrepBody body; int face; int edge; };
                auto boundary = [&](size_t slot, const char* tagKey, const char* faceKey, const char* edgeKey) {
                    const TopoRef* face = slot < faces.size() ? faces[slot] : nullptr;
                    const TopoRef* edge = slot < edges.size() ? edges[slot] : nullptr;
                    const TopoRef* pick = face ? face : edge ? edge : slot < wholeBodies.size() ? wholeBodies[slot] : nullptr;
                    Boundary b{{}, pj.value(faceKey, 0), pj.value(edgeKey, 0)};
                    if (pick) {
                        const auto* host = resolveBodyForRef(*pick);
                        if (!host || (edge && resolveBodyForRef(*edge) != host))
                            throw std::invalid_argument("Bridge face and edge must belong to the same body");
                        b.body = *host;
                        if (face) b.face = hostFaceIndex(*host, *face);
                        if (edge) b.edge = host->resolveEdgeRef(*edge);
                    } else if (pj.contains(tagKey)) b.body = bodyForTag(pj.at(tagKey).get<SafeTag>());
                    else if (slot < inputs.size()) b.body = inputs[slot];
                    if (!b.face && b.edge > 0) {
                        for (int f = 1; f <= b.body.faceCount(); ++f) {
                            const auto boundaryEdges = b.body.faceBoundaryEdges(f);
                            if (std::find(boundaryEdges.begin(), boundaryEdges.end(), b.edge) != boundaryEdges.end()) {
                                b.face = f;
                                break;
                            }
                        }
                    }
                    if (!b.face) b.face = 1;
                    if (!b.edge && b.face > 0 && b.face <= b.body.faceCount()) {
                        const auto boundaryEdges = b.body.faceBoundaryEdges(b.face);
                        if (!boundaryEdges.empty()) b.edge = boundaryEdges.front();
                    }
                    return b;
                };
                auto a = boundary(0, "bodyATag", "faceIndexA", "edgeIndexA");
                auto b = boundary(1, "bodyBTag", "faceIndexB", "edgeIndexB");
                res = CurveSurfaceOps::makeBridgeSurface(a.body, a.face, a.edge, b.body, b.face, b.edge, number("tangentMagnitude", 1));
            } else if (sub == "multi_guide_sweep") {
                auto sweepInput = [&](size_t slot, const char* key) {
                    return pj.contains(key) ? bodyForTag(pj.at(key).get<SafeTag>()) :
                           slot < inputs.size() ? inputs[slot] : BrepBody{};
                };
                const auto section = sweepInput(0, "sectionTag");
                const auto guide1 = sweepInput(1, "guide1Tag");
                const auto guide2 = sweepInput(2, "guide2Tag");
                if (pj.value("guide2Tag", kNullTag) && guide2.isNull()) throw std::invalid_argument("Unresolved second sweep guide");
                res = CurveSurfaceOps::makeMultiGuideSweep(section, guide1, guide2.isNull() ? nullptr : &guide2, pj.value("makeSolid", false));
            }

            if (!res.ok()) { markError(res.code, res.message); break; }
            pushNewSceneBody(rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::TrimSheet: {
            const int shIdx = targetIndex(true);
            if (pj.contains("toolBodyTag") || pj.value("trimMode", 0) == 1) {
                BrepBody tool;
                if (pj.value("toolBodyTag", kNullTag)) tool = bodyForTag(pj.at("toolBodyTag").get<SafeTag>());
                else if (rec.topoRefs.size() >= 2 || (pj.contains("targetBodyTag") && !rec.topoRefs.empty()))
                    tool = extractSubshapeAsBody(rec.topoRefs.back());
                if (tool.isNull()) throw std::invalid_argument("Select a trimming curve or sheet");
                auto res = CurveSurfaceOps::trimSheetByTool(activeBodies_[shIdx].brep, tool,
                    vector("projectionDir", {0, 0, 1}), pj.value("keepFirstRegion", pj.value("keepPositive", true)));
                if (!res.ok()) { markError(res.code, res.message); break; }
                replaceTargetBody(shIdx, rec, std::move(*res.value));
                rec.upToDate = true;
                break;
            }

            CoordinateSystem trimPl = CoordinateSystem::worldZX();
            if (pj.contains("trimPlane")) {
                trimPl = jsonToCsys(pj["trimPlane"]);
            } else if (pj.contains("plane")) {
                trimPl = jsonToCsys(pj["plane"]);
            } else if (pj.contains("datumTag")) {
                if (const auto* dtm = findDatumByTag(pj.value("datumTag", kNullTag))) {
                    trimPl = dtm->csys;
                }
            } else if (rec.topoRefs.size() >= 2) {
                const TopoRef& r = rec.topoRefs[1];
                if (const auto* dtm = findDatumByTag(r.bodyFeatureTag)) {
                    trimPl = dtm->csys;
                } else if (r.kind == SubshapeKind::Face) {
                    if (const BrepBody* b = resolveBodyForRef(r)) {
                        const int fIdx = b->resolveFaceRef(r);
                        if (fIdx >= 1) trimPl = b->inspectFace(fIdx).localFrame;
                    }
                }
            }

            const bool keepPos = pj.contains("keepPositiveNormalSide")
                                     ? pj.value("keepPositiveNormalSide", true)
                                     : pj.value("keepPositive", true);
            auto res = CurveSurfaceOps::trimSheetByWireOrPlane(activeBodies_[shIdx].brep, trimPl, keepPos);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(shIdx, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::UntrimSheet:
        case FeatureKind::NurbsPoleEdit: {
            const int tgt = targetIndex(true);
            const auto& body = activeBodies_[tgt].brep;
            const auto faces = selectedFaces(body, rec.topoRefs.size(), "faceIndices");
            const int face = faces.empty() ? 1 : faces.front();
            Result<BrepBody> res;
            if (rec.kind == FeatureKind::UntrimSheet) {
                if (body.solidCount() > 0 || body.faceCount() > 1) {
                    auto extracted = CurveSurfaceOps::unsewIntoSheets(body, {face});
                    if (!extracted.ok()) { markError(extracted.code, extracted.message); break; }
                    res = CurveSurfaceOps::untrimSheet(extracted.value->at(0), 1);
                    if (!res.ok()) { markError(res.code, res.message); break; }
                    pushNewSceneBody(rec, std::move(*res.value), true);
                    rec.upToDate = true;
                    break;
                }
                res = CurveSurfaceOps::untrimSheet(body, face);
            } else {
                NurbsControlGrid grid;
                grid.uCount = pj.at("uCount").get<int>();
                grid.vCount = pj.at("vCount").get<int>();
                for (const auto& pole : pj.at("poles")) {
                    const auto xyz = pole.get<std::array<double, 3>>();
                    grid.poles.emplace_back(xyz[0], xyz[1], xyz[2]);
                }
                res = CurveSurfaceOps::updateFaceFromNurbsPoles(body, face, grid);
            }
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::UnsewSheets: {
            const int tgt = targetIndex(true);
            const auto& body = activeBodies_[tgt].brep;
            const auto faces = selectedFaces(body, rec.topoRefs.size(), "faceIndices");
            auto result = CurveSurfaceOps::unsewIntoSheets(body, faces);
            if (!result.ok()) { markError(result.code, result.message); break; }
            auto& sheets = *result.value;
            if (sheets.empty()) throw std::invalid_argument("Unsew produced no sheets");
            if (sheets.size() < static_cast<size_t>(body.faceCount())) {
                const std::set<int> detached(faces.begin(), faces.end());
                std::vector<BrepBody> remainder;
                for (int i = 1; i <= body.faceCount(); ++i)
                    if (!detached.contains(i)) remainder.emplace_back(body.faceAt(i));
                auto shell = CurveSurfaceOps::sewSheets(remainder, number("toleranceMm", 0.02), false);
                if (!shell.ok()) { markError(shell.code, shell.message); break; }
                sheets.insert(sheets.begin(), std::move(*shell.value));
            }
            auto tags = pj.value("sheetBodyTags", std::vector<SafeTag>{});
            while (tags.size() + 1 < sheets.size()) {
                const auto tag = allocateTag();
                if (!findFeature(tag) && findBodyIndexByTag(tag) < 0) tags.push_back(tag);
            }
            pj["sheetBodyTags"] = tags;
            rec.paramsJson = pj.dump();
            replaceTargetBody(tgt, rec, std::move(sheets.front()));
            activeBodies_[tgt].ownerFeatureTag = rec.tag;
            for (size_t i = 1; i < sheets.size(); ++i) pushNewSceneBody(rec, std::move(sheets[i]), true, false, tags[i - 1]);
            rec.upToDate = true;
            break;
        }

        case FeatureKind::SewSheets: {
            std::vector<BrepBody> sheets;
            std::vector<int> sheetIndices;
            for (int i = 0; i < static_cast<int>(activeBodies_.size()); ++i) {
                if (activeBodies_[i].isSheet) {
                    sheets.push_back(activeBodies_[i].brep);
                    sheetIndices.push_back(i);
                }
            }
            if (sheets.empty()) { markError(ErrorCode::InvalidInput, "没有可缝合的片体"); break; }
            auto res = CurveSurfaceOps::sewSheets(sheets, evalParamExpr(pj, "toleranceMm", expressions_, 0.05), true);
            if (!res.ok()) { markError(res.code, res.message); break; }
            for (int k = static_cast<int>(sheetIndices.size()) - 1; k >= 0; --k) {
                if (use) {
                    const auto tag = activeBodies_[sheetIndices[k]].bodyTag;
                    use->read.insert(tag);
                    use->consumed.insert(tag);
                }
                activeBodies_.erase(activeBodies_.begin() + sheetIndices[k]);
            }
            pushNewSceneBody(rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::ThickenSheet: {
            int shIdx = -1;
            for (int i = static_cast<int>(activeBodies_.size()) - 1; i >= 0; --i) {
                if (activeBodies_[i].isSheet) { shIdx = i; break; }
            }
            if (shIdx < 0 && !activeBodies_.empty()) shIdx = static_cast<int>(activeBodies_.size()) - 1;
            if (shIdx < 0) { markError(ErrorCode::NoWorkPart, "没有可加厚的片体"); break; }
            const double t1 = evalParamExpr(pj, "thickness1Mm", expressions_, 2.0);
            const double t2 = evalParamExpr(pj, "thickness2Mm", expressions_, 0.0);
            auto res = CurveSurfaceOps::thickenSheet(activeBodies_[shIdx].brep, t1, t2);
            if (!res.ok()) { markError(res.code, res.message); break; }
            activeBodies_[shIdx].isSheet = false;
            replaceTargetBody(shIdx, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        // Sheet Metal (SMD)
        case FeatureKind::ConvertSolidToSheetMetal: {
            const int tgt = targetIndex();
            const auto& body = activeBodies_[tgt].brep;
            const auto selected = selectedFaces(body, rec.topoRefs.size(), "faceIndices");
            const int baseFace = selected.empty() ? pj.value("baseFaceIndex", 1) : selected.front();
            std::vector<int> rips;
            for (const auto& ref : rec.topoRefs) {
                if (ref.kind != SubshapeKind::Edge) continue;
                if ((ref.sceneBodyTag || ref.bodyFeatureTag) && resolveBodyForRef(ref) != &body)
                    throw std::invalid_argument("Rip edge must belong to the target solid");
                const int edge = body.resolveEdgeRef(ref);
                if (edge < 1) throw std::invalid_argument("Unresolved rip edge");
                rips.push_back(edge);
            }
            if (rips.empty()) rips = pj.value("ripEdgeIndices", std::vector<int>{});
            auto converted = SheetMetalOps::convertSolidToSheetMetal(body, baseFace, rips,
                number("overrideThicknessMm", number("thicknessMm", 0)), number("kFactor", 0.44));
            if (!converted.ok()) { markError(converted.code, converted.message); break; }
            auto model = std::make_shared<SheetMetalPartModel>(std::move(*converted.value));
            auto recognized = sheetMetalToJson(*model);
            // Reapply edits (including bend replay and unbend) to the newly recognized source geometry.
            if (rec.ownedSheetMetal) {
                const auto edited = sheetMetalToJson(*rec.ownedSheetMetal);
                const auto changes = json::diff(pj.value("recognizedSheetMetal", recognized), edited);
                if (!changes.empty()) model = jsonToSheetMetal(recognized.patch(changes));
            }
            auto formed = SheetMetalOps::buildSheetMetalBody(*model);
            if (!formed.ok()) { markError(formed.code, formed.message); break; }
            pj["recognizedSheetMetal"] = std::move(recognized);
            rec.paramsJson = pj.dump();
            rec.ownedSheetMetal = std::move(model);
            replaceTargetBody(tgt, rec, std::move(*formed.value));
            rec.upToDate = true;
            break;
        }
        case FeatureKind::SheetMetalPart: {
            if (!rec.ownedSheetMetal) rec.ownedSheetMetal = std::make_shared<SheetMetalPartModel>();
            auto res = SheetMetalOps::buildSheetMetalBody(*rec.ownedSheetMetal);
            if (!res.ok()) { markError(res.code, res.message); break; }
            pushNewSceneBody(rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::ContourFlange: {
            CoordinateSystem plane = pj.contains("plane") ? jsonToCsys(pj["plane"]) : CoordinateSystem::worldZX();
            std::vector<Vec2> chain;
            for (const auto& v : pj.value("openChainUV", json::array())) chain.push_back(jsonToVec2(v));
            SheetMetalPreferences prefs;
            prefs.thicknessMm = evalParamExpr(pj, "thicknessMm", expressions_, 1.5);
            prefs.innerBendRadiusMm = evalParamExpr(pj, "innerBendRadiusMm", expressions_, 2.0);
            const double w = evalParamExpr(pj, "widthMm", expressions_, 60.0);
            auto res = SheetMetalOps::makeContourFlange(plane, chain, w, prefs);
            if (!res.ok()) { markError(res.code, res.message); break; }
            pushNewSceneBody(rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::TransformBody: {
            const int tgt = resolveTargetBodyIndex(pj, rec, true);
            if (tgt < 0 || activeBodies_[tgt].brep.isNull()) {
                markError(ErrorCode::InvalidInput, "移动对象需要目标体");
                break;
            }
            const auto originalBodyCount = activeBodies_.size();
            try {
                auto vector3 = [](const json& j) -> Vec3 {
                    if (!j.is_array() || j.size() != 3) throw std::invalid_argument("需要三维向量");
                    return jsonToVec3(j);
                };
                RigidTransform xf;
                const auto mode = pj.value("mode", std::string("delta"));
                if (pj.contains("transform")) {
                    const auto& t = pj.at("transform");
                    if (t.at("rot").size() != 9) throw std::invalid_argument("旋转矩阵需要九个元素");
                    xf.rot = t.at("rot").get<std::array<double, 9>>();
                    xf.trans = vector3(t.at("trans"));
                } else if (mode == "delta") {
                    xf = RigidTransform::translation(vector3(pj.at("deltaXYZ")));
                } else if (mode == "axisAngle") {
                    const auto axis = vector3(pj.at("axisDir"));
                    if (axis.lengthSq() < 1e-16) throw std::invalid_argument("旋转轴方向无效");
                    xf = RigidTransform::axisAngle(vector3(pj.at("axisOrigin")), axis,
                                                   pj.at("angleDeg").get<double>() * std::numbers::pi / 180.0);
                } else if (mode == "pointToPoint") {
                    xf = RigidTransform::translation(vector3(pj.at("toPoint")) - vector3(pj.at("fromPoint")));
                } else if (mode == "csysToCsys") {
                    auto placement = [](const json& frame) {
                        if (!frame.is_object()) throw std::invalid_argument("需要坐标系");
                        const auto c = jsonToCsys(frame);
                        return RigidTransform{{c.xAxis.x, c.yAxis.x, c.zAxis.x, c.xAxis.y, c.yAxis.y, c.zAxis.y,
                                               c.xAxis.z, c.yAxis.z, c.zAxis.z}, c.origin};
                    };
                    xf = placement(pj.at("toCsys")).compose(placement(pj.at("fromCsys")).inverse());
                } else {
                    throw std::invalid_argument("未知移动方式");
                }
                const Vec3 x = xf.applyVector({1, 0, 0}), y = xf.applyVector({0, 1, 0}), z = xf.applyVector({0, 0, 1});
                if (std::abs(x.lengthSq() - 1) > 1e-5 || std::abs(y.lengthSq() - 1) > 1e-5 ||
                    std::abs(x.dot(y)) > 1e-5 || (x.cross(y) - z).length() > 1e-5)
                    throw std::invalid_argument("移动对象需要正交旋转矩阵");
                const int count = pj.value("copyCount", 0);
                if (!pj.value("copy", count > 0)) {
                    replaceTargetBody(tgt, rec, activeBodies_[tgt].brep.transformed(xf));
                } else {
                    // Reserve persistent document tags for additional copies, including across later count edits.
                    auto tags = pj.value("additionalCopyTags", std::vector<SafeTag>{});
                    const auto additional = static_cast<std::size_t>(std::max(1, count) - 1);
                    while (tags.size() < additional) {
                        const auto tag = allocateTag();
                        if (!findFeature(tag) && findBodyIndexByTag(tag) < 0) tags.push_back(tag);
                    }
                    if (!tags.empty()) {
                        pj["additionalCopyTags"] = tags;
                        rec.paramsJson = pj.dump();
                    }
                    RigidTransform cumulative = xf;
                    for (int i = 0; i < std::max(1, count); ++i) {
                        pushNewSceneBody(rec, activeBodies_[tgt].brep.transformed(cumulative),
                                         activeBodies_[tgt].isSheet, activeBodies_[tgt].isCurve,
                                         i == 0 ? rec.tag : tags[i - 1]);
                        cumulative = xf.compose(cumulative);
                    }
                }
                rec.upToDate = true;
            } catch (const std::exception& e) {
                activeBodies_.resize(originalBodyCount);
                rec.producedBodyTags.clear();
                markError(ErrorCode::InvalidInput, e.what());
            }
            break;
        }

        case FeatureKind::FeatureGroup:
            rec.upToDate = true;
            break;

        case FeatureKind::TextEmboss: {
            TextEmbossParams p;
            p.text = pj.value("text", p.text);
            p.fontFamily = pj.value("fontFamily", p.fontFamily);
            p.fontHeightMm = evalParamExpr(pj, "fontHeightMm", expressions_, p.fontHeightMm);
            p.thicknessOrDepthMm = evalParamExpr(pj, "thicknessOrDepthMm", expressions_, p.thicknessOrDepthMm);
            p.bold = pj.value("bold", p.bold);
            p.italic = pj.value("italic", p.italic);
            p.wrapOnCylinder = pj.value("wrapOnCylinder", false);
            p.booleanMode = parseBooleanMode(pj, BooleanMode::None);
            p.placementFrame = jsonToCsys(pj.value("placementFrame", json::object()));
            p.cylinderAxisFrame = jsonToCsys(pj.value("cylinderAxisFrame", json::object()));
            p.cylinderRadiusMm = evalParamExpr(pj, "cylinderRadiusMm", expressions_, p.cylinderRadiusMm);
            const bool needsTarget = p.booleanMode != BooleanMode::None || !rec.topoRefs.empty();
            const int tgt = needsTarget ? resolveTargetBodyIndex(pj, rec) : -1;
            if (tgt >= 0 && !rec.topoRefs.empty() && rec.topoRefs.front().kind == SubshapeKind::Face) {
                const auto& body = activeBodies_[tgt].brep;
                const int index = body.resolveFaceRef(rec.topoRefs.front());
                if (index < 1) throw std::invalid_argument("Unresolved text placement face");
                const auto face = body.inspectFace(index);
                if (!pj.contains("placementFrame") && face.kind == AnalyticSurfaceKind::Plane) p.placementFrame = face.localFrame;
                if (face.kind == AnalyticSurfaceKind::Cylinder) {
                    if (!pj.contains("cylinderAxisFrame")) p.cylinderAxisFrame = face.localFrame;
                    if (!pj.contains("cylinderRadiusMm")) p.cylinderRadiusMm = face.radius;
                }
            }
            auto result = ModelingOps::make3DTextOrEmboss(p, tgt >= 0 ? &activeBodies_[tgt].brep : nullptr);
            if (!result.ok()) { markError(result.code, result.message); break; }
            if (p.booleanMode == BooleanMode::None) pushNewSceneBody(rec, std::move(*result.value));
            else replaceTargetBody(tgt, rec, std::move(*result.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::ShaftGroove:
        case FeatureKind::MachinedSlot: {
            const int tgt = resolveTargetBodyIndex(pj, rec);
            if (tgt < 0) throw std::invalid_argument("Machining feature requires a host");
            const auto& body = activeBodies_[tgt].brep;
            CoordinateSystem placement;
            if (!rec.topoRefs.empty() && rec.topoRefs.front().kind == SubshapeKind::Face) {
                const int index = body.resolveFaceRef(rec.topoRefs.front());
                if (index < 1) throw std::invalid_argument("Unresolved machining placement");
                placement = body.inspectFace(index).localFrame;
            }
            Result<BrepBody> result;
            if (rec.kind == FeatureKind::ShaftGroove) {
                ShaftGrooveParams p;
                p.section = static_cast<GrooveCrossSection>(pj.value("section", 0));
                p.cylinderAxisFrame = pj.contains("cylinderAxisFrame") ? jsonToCsys(pj.at("cylinderAxisFrame")) : placement;
                p.outerShaftDiaMm = evalParamExpr(pj, "outerShaftDiaMm", expressions_, p.outerShaftDiaMm);
                p.grooveBottomDiaMm = evalParamExpr(pj, "grooveBottomDiaMm", expressions_, p.grooveBottomDiaMm);
                p.grooveWidthMm = evalParamExpr(pj, "grooveWidthMm", expressions_, p.grooveWidthMm);
                p.externalGroove = pj.value("externalGroove", true);
                result = ModelingOps::makeShaftGroove(body, p);
            } else {
                MachinedSlotParams p;
                p.kind = static_cast<MachinedSlotKind>(pj.value("kind", pj.value("slotKind", static_cast<int>(p.kind))));
                p.placementFrame = pj.contains("placementFrame") ? jsonToCsys(pj.at("placementFrame")) : placement;
                p.lengthMm = evalParamExpr(pj, "lengthMm", expressions_, p.lengthMm);
                p.widthMm = evalParamExpr(pj, "widthMm", expressions_, p.widthMm);
                p.totalDepthMm = evalParamExpr(pj, "totalDepthMm", expressions_, p.totalDepthMm);
                const bool angleSized = p.kind == MachinedSlotKind::DovetailSlot && pj.contains("dovetailAngleDeg");
                p.bottomWidthMm = evalParamExpr(pj, "bottomWidthMm", expressions_, angleSized ? 0 : p.bottomWidthMm);
                p.headHeightMm = evalParamExpr(pj, "headHeightMm", expressions_, p.headHeightMm);
                p.dovetailAngleDeg = evalParamExpr(pj, "dovetailAngleDeg", expressions_, p.dovetailAngleDeg);
                result = ModelingOps::makeMachinedSlot(body, p);
            }
            if (!result.ok()) { markError(result.code, result.message); break; }
            replaceTargetBody(tgt, rec, std::move(*result.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::TrimBody:
        case FeatureKind::DivideFace: {
            int tgt = pj.contains("targetBodyTag") || rec.topoRefs.size() > 1 ? resolveTargetBodyIndex(pj, rec) : findTargetSolidIndex();
            if (tgt < 0) throw std::invalid_argument("No target for splitting tool");
            const auto& body = activeBodies_[tgt].brep;
            const auto toolTag = pj.value("toolBodyTag", pj.value("sheetTag", pj.value("toolTag", pj.value("pathTag", kNullTag))));
            const int toolIdx = findBodyIndexByTag(toolTag);
            BrepBody tool;
            if (toolIdx >= 0 && toolIdx != tgt) tool = activeBodies_[toolIdx].brep;
            else if (auto* datum = findDatumByTag(pj.value("datumTag", toolTag)))
                tool = datumFace(datum->csys, std::max(1.0, body.boundingBox().diagonal()));
            else if (pj.contains("plane") || pj.contains("splitPlane"))
                tool = datumFace(jsonToCsys(pj.at(pj.contains("plane") ? "plane" : "splitPlane")), std::max(1.0, body.boundingBox().diagonal()));
            else if (!rec.topoRefs.empty()) {
                const auto& last = rec.topoRefs.back();
                if (last.kind == SubshapeKind::Face || findDatumByTag(last.bodyFeatureTag)) tool = faceOrDatum(last);
                else if (last.kind == SubshapeKind::Edge) {
                    NCollection_List<TopoDS_Shape> edges;
                    for (const auto& ref : rec.topoRefs) if (ref.kind == SubshapeKind::Edge) {
                        auto edge = extractSubshapeAsBody(ref);
                        if (edge.isNull()) throw std::invalid_argument("Unresolved splitting edge");
                        edges.Append(edge.shape());
                    }
                    BRepBuilderAPI_MakeWire wire;
                    wire.Add(edges);
                    if (wire.IsDone() && BrepBody(wire.Wire()).edgeCount() == edges.Extent()) tool = BrepBody(wire.Wire());
                } else tool = extractSubshapeAsBody(last);
            }
            auto res = rec.kind == FeatureKind::TrimBody ? ModelingOps::trimBodyBySheet(body, tool, pj.value("flipKeepSide", false))
                                                         : ModelingOps::divideFaces(body, tool);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::FaceBlend:
        case FeatureKind::ExtractGeometry: {
            const int tgt = pj.contains("sourceBodyTag") ? findBodyIndexByTag(pj.at("sourceBodyTag").get<SafeTag>())
                                                       : resolveTargetBodyIndex(pj, rec);
            if (tgt < 0) throw std::invalid_argument("Feature requires source geometry");
            const auto& body = activeBodies_[tgt].brep;
            auto faceList = [&](const char* key) {
                std::vector<int> indices;
                for (const auto& face : pj.value(key, json::array()))
                    indices.push_back(face.is_object() ? body.resolveFaceRef(jsonToTopoRef(face)) : face.get<int>());
                return indices;
            };
            std::vector<int> picked;
            for (const auto& ref : rec.topoRefs)
                if (ref.kind == SubshapeKind::Face) picked.push_back(body.resolveFaceRef(ref));
            if (rec.kind == FeatureKind::FaceBlend) {
                auto a = faceList("faceSetA"), b = faceList("faceSetB");
                if (a.empty() && b.empty()) {
                    const auto count = pj.value("faceSetACount", size_t(1));
                    if (count >= picked.size()) throw std::invalid_argument("Select both blend face sets");
                    a.assign(picked.begin(), picked.begin() + count);
                    b.assign(picked.begin() + count, picked.end());
                }
                auto res = ModelingOps::faceBlend(body, a, b, evalParamExpr(pj, "radiusMm", expressions_, 3.0));
                if (!res.ok()) { markError(res.code, res.message); break; }
                replaceTargetBody(tgt, rec, std::move(*res.value));
            } else {
                auto indices = faceList("faceIndices");
                if (indices.empty()) indices = picked;
                for (const auto& ref : rec.topoRefs) if (ref.kind == SubshapeKind::Shell) {
                    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> shells, faces;
                    TopExp::MapShapes(body.shape(), TopAbs_SHELL, shells);
                    if (ref.transientIndex < 1 || ref.transientIndex > shells.Extent())
                        throw std::invalid_argument("Unresolved shell to extract");
                    TopExp::MapShapes(shells(ref.transientIndex), TopAbs_FACE, faces);
                    for (int i = 1; i <= body.faceCount(); ++i) if (faces.Contains(body.faceAt(i))) indices.push_back(i);
                }
                if (pj.contains("selectionRule") && !indices.empty()) {
                    std::set<int> chain;
                    for (int index : indices) {
                        auto region = body.selectFacesByRule(static_cast<FaceSelectionRule>(pj.at("selectionRule").get<int>()), index);
                        chain.insert(region.begin(), region.end());
                    }
                    indices.assign(chain.begin(), chain.end());
                }
                const bool whole = pj.value("copyWholeBody", indices.empty() && !rec.topoRefs.empty() &&
                    (rec.topoRefs.front().kind == SubshapeKind::Solid || (body.isSheetBody() && rec.topoRefs.front().kind == SubshapeKind::Shell)));
                auto res = ModelingOps::extractGeometry(body, indices, whole);
                if (!res.ok()) { markError(res.code, res.message); break; }
                pushNewSceneBody(rec, std::move(*res.value), false, activeBodies_[tgt].isCurve);
            }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::ImportedBody: {
            if (rec.importedSourceBody.isNull()) {
                markError(ErrorCode::InvalidInput, "导入几何体为空");
                break;
            }
            const auto bodyTag = pj.value("bodyTag", rec.tag);
            auto existing = std::find_if(activeBodies_.begin(), activeBodies_.end(),
                [&](const auto& body) { return body.bodyTag == bodyTag; });
            if (existing == activeBodies_.end()) {
                pushNewSceneBody(rec, rec.importedSourceBody, false, pj.value("isCurve", false), bodyTag);
            } else {
                existing->ownerFeatureTag = rec.tag;
                existing->name = rec.name;
                existing->brep = rec.importedSourceBody;
                existing->isCurve = pj.value("isCurve", false);
                existing->isSheet = !existing->isCurve && existing->brep.isSheetBody();
                rec.producedBodyTags.push_back(bodyTag);
                if (requestedSources.contains(rec.tag)) changes[rec.tag] = {BrepBody{}, existing->brep, bodyTag};
            }
            for (const auto tag : pj.value("retiredBodyTags", std::vector<SafeTag>{})) {
                if (use) use->consumed.insert(tag);
                std::erase_if(activeBodies_, [&](const auto& body) { return body.bodyTag == tag; });
            }
            rec.upToDate = true;
            break;
        }
        default:
            markError(ErrorCode::UnsupportedOperation, "不支持的特征类型");
            break;
        }
        if (rec.upToDate && !rec.producedBodyTags.empty()) upstreamBodyTags.emplace(rec.tag, rec.producedBodyTags.front());
        } catch (const Standard_Failure& e) {
            markError(ErrorCode::DegenerateGeometry, e.GetMessageString() ? e.GetMessageString() : "OCCT feature failure");
        } catch (const std::exception& e) {
            markError(ErrorCode::InvalidInput, e.what());
        }
    }

    // Tessellate all active B-Rep bodies for 60FPS GPU display & BVH ray-picking
    std::unordered_map<std::uint64_t, const RenderMesh*> activeMeshes;
    for (auto& obj : activeBodies_) {
        if (obj.brep.isNull()) continue;
        const auto rev = obj.brep.shapeRevisionId();
        auto& cached = meshCache_[rev];
        if (!cached.idleMeshes.empty()) {
            obj.mesh = std::move(cached.idleMeshes.back());
            cached.idleMeshes.pop_back();
        } else if (auto prior = activeMeshes.find(rev); prior != activeMeshes.end()) {
            obj.mesh = *prior->second; // Two active scene objects own independent editable meshes.
        } else {
            obj.mesh = Tessellator::tessellate(obj.brep);
            cached.pristineRevision = obj.mesh.meshRevisionId;
        }
        activeMeshes.emplace(rev, &obj.mesh);
    }
    for (auto it = meshCache_.begin(); meshCache_.size() > 128 && it != meshCache_.end();) {
        if (activeMeshes.contains(it->first)) ++it;
        else it = meshCache_.erase(it);
    }

    return firstFailure;
}

// ============================================================================
// Native .ugnx Serialization & Undo Integration
// ============================================================================
std::string PartDocument::serializeToJsonString(bool embedHeavyBrepStrings, bool legacy) const {
    json exprArr = json::array();
    for (const auto& e : expressions_.allEntries()) {
        exprArr.push_back({
            {"name", e.name},
            {"formula", e.formula},
            {"unit", static_cast<int>(e.unit)},
            {"comment", e.comment},
            {"systemGenerated", e.systemGenerated},
        });
    }

    // Revisions can be reused only when the original process-local shape will be restored.
    std::unordered_set<std::uint64_t> pooledRevisions;
    if (!embedHeavyBrepStrings) {
        for (const auto& f : features_) {
            if (f.kind == FeatureKind::ImportedBody && !f.importedSourceBody.isNull())
                pooledRevisions.insert(f.importedSourceBody.shapeRevisionId());
        }
    }
    json featArr = json::array();
    for (const auto& f : features_) {
        json refs = json::array();
        for (const auto& r : f.topoRefs) refs.push_back(topoRefToJson(r, pooledRevisions));
        json item = {
            {"tag", f.tag},
            {"timestampOrder", f.timestampOrder},
            {"kind", static_cast<int>(f.kind)},
            {"name", f.name},
            {"parentTags", f.parentTags},
            {"suppressed", f.suppressed},
            {"suppressExpression", f.suppressExpression},
            {"groupName", f.groupName},
            {"paramsJson", f.paramsJson},
            {"topoRefs", refs},
        };
        if (f.ownedSketch) item["ownedSketch"] = sketchToJson(*f.ownedSketch, pooledRevisions);
        if (f.ownedSheetMetal) item["ownedSheetMetal"] = sheetMetalToJson(*f.ownedSheetMetal);
        if (f.kind == FeatureKind::ImportedBody && !f.importedSourceBody.isNull()) {
            if (embedHeavyBrepStrings) {
                item["importedBrep"] = f.importedSourceBody.toBrepString();
            } else {
                const auto rev = f.importedSourceBody.shapeRevisionId();
                auto& pool = importedShapePool();
                {
                    std::lock_guard lock(pool.mutex);
                    pool.shapes.try_emplace(rev, f.importedSourceBody);
                }
                item["importedShapePoolId"] = rev;
            }
        }
        featArr.push_back(std::move(item));
    }

    json pmiArr = json::array();
    for (const auto& p : pmiAnnotations_) {
        pmiArr.push_back({
            {"id", p.id},
            {"kind", static_cast<int>(p.kind)},
            {"attachPointA", vec3ToJson(p.attachPointA)},
            {"attachPointB", vec3ToJson(p.attachPointB)},
            {"textLeaderPos", vec3ToJson(p.textLeaderPos)},
            {"primaryText", p.primaryText},
            {"visible", p.visible},
            {"fcfChar", static_cast<int>(p.fcf.characteristic)},
            {"fcfDia", p.fcf.diameterZone},
            {"fcfTol", p.fcf.toleranceValueMm},
            {"fcfModifier", static_cast<int>(p.fcf.modifier)},
            {"fcfD1", p.fcf.primaryDatum},
            {"fcfD2", p.fcf.secondaryDatum},
            {"fcfD3", p.fcf.tertiaryDatum},
        });
    }

    json root = {
        {"format", brand::writeTag(brand::Fmt::Part, legacy)},
        {"generator", std::string(brand::kProductZh) + " " + brand::version()},
        {"author", brand::kAuthorZh}, {"copyright", brand::kCopyrightLine}, {"buildId", brand::buildId()},
        {"partName", partName_},
        {"prototypeUuid", prototypeUuid_},
        {"nextTag", nextTag_},
        {"materialId", materialId_},
        {"materialSource", static_cast<int>(materialSource_)},
        {"layerManagerJson", layers_.serializeToJsonString()},
        {"wcs", csysToJson(wcs_)},
        {"wcsVisible", wcsVisible_},
        {"unitSystem", static_cast<int>(expressions_.unitSystem())},
        {"rollbackIndex", rollbackIndex_},
        {"expressions", exprArr},
        {"features", featArr},
        {"pmiAnnotations", pmiArr},
    };
    return root.dump(2);
}

bool PartDocument::deserializeFromJsonString(const std::string& jsonText, std::string* errorOut) {
    try {
        json root = json::parse(jsonText);
        const auto format = root.value("format", "");
        if (!brand::acceptsTag(brand::Fmt::Part, format) &&
            format != "RGCAD_PART_V1" && format != "UGNX_STUDIO_PART_V1") {
            if (errorOut) *errorOut = "不支持的工程文件头";
            return false;
        }
        if (root.value("prototypeRef", false)) throw std::runtime_error("缺少原型表中的零件数据");
        PartDocument candidate;
        if (root.contains("prototypeUuid")) {
            candidate.prototypeUuid_ = root.at("prototypeUuid").get<std::string>();
            if (candidate.prototypeUuid_.empty()) throw std::runtime_error("零件原型标识为空");
        }
        if (root.contains("layerManagerJson") &&
            !candidate.layers_.deserializeFromJsonString(root.at("layerManagerJson").get<std::string>())) {
            if (errorOut) *errorOut = "无法读取图层和显示属性";
            return false;
        }
        candidate.wcs_ = jsonToCsys(root.value("wcs", json::object()));
        candidate.wcsVisible_ = root.value("wcsVisible", false);
        candidate.partName_ = root.value("partName", "model1");
        candidate.nextTag_ = root.value("nextTag", SafeTag{100});
        candidate.materialId_ = root.value("materialId", "steel_45");
        candidate.materialSource_ = static_cast<MaterialSource>(root.value("materialSource", 0));
        candidate.rollbackIndex_ = root.value("rollbackIndex", -1);

        candidate.expressions_.setLengthTolerance(expressions_.askLengthTolerance());
        candidate.expressions_.setUnitSystem(static_cast<UnitSystem>(root.value("unitSystem", 0)));
        std::vector<ExpressionEntry> entries;
        for (const auto& ej : root.value("expressions", json::array())) {
            auto& entry = entries.emplace_back();
            entry.name = ej.value("name", "");
            entry.formula = ej.value("formula", "0");
            entry.unit = static_cast<ExpressionUnit>(ej.value("unit", 1));
            entry.comment = ej.value("comment", "");
            entry.systemGenerated = ej.value("systemGenerated", false);
        }
        const auto batch = candidate.expressions_.loadExpressionEntriesBatch(entries);
        if (!batch.ok()) throw std::runtime_error(batch.message);

        candidate.features_.clear();
        const json emptyFeatures = json::array();
        const auto& featureList = root.contains("features") ? root.at("features") : emptyFeatures;
        if (!featureList.is_array()) throw std::runtime_error("零件特征列表格式无效");
        std::unordered_set<SafeTag> tags;
        for (const auto& fj : featureList) {
            FeatureRecord f;
            f.tag = fj.contains("tag") ? fj.at("tag").get<SafeTag>() : candidate.allocateTag();
            if (!f.tag || !tags.insert(f.tag).second) throw std::runtime_error("特征标识为空或重复");
            candidate.nextTag_ = std::max(candidate.nextTag_, f.tag + 1);
            f.timestampOrder = fj.value("timestampOrder", 0);
            f.kind = static_cast<FeatureKind>(fj.value("kind", 0));
            f.name = fj.value("name", "");
            f.parentTags = fj.value("parentTags", std::vector<SafeTag>{});
            f.suppressed = fj.value("suppressed", false);
            f.suppressExpression = fj.value("suppressExpression", "");
            f.groupName = fj.value("groupName", "");
            f.paramsJson = fj.value("paramsJson", "{}");
            for (const auto& rj : fj.value("topoRefs", json::array())) {
                f.topoRefs.push_back(jsonToTopoRef(rj));
            }
            if (fj.contains("ownedSketch")) f.ownedSketch = jsonToSketch(fj["ownedSketch"]);
            if (fj.contains("ownedSheetMetal")) f.ownedSheetMetal = jsonToSheetMetal(fj["ownedSheetMetal"]);
            if (f.kind == FeatureKind::ImportedBody) {
                if (fj.contains("importedBrep") && !fj.at("importedBrep").get_ref<const std::string&>().empty()) {
                    auto br = BrepBody::fromBrepString(fj.at("importedBrep").get_ref<const std::string&>());
                    if (!br.ok()) throw std::runtime_error(f.name + " 导入几何读取失败: " + br.message);
                    f.importedSourceBody = std::move(*br.value);
                } else if (fj.contains("importedShapePoolId")) {
                    auto& pool = importedShapePool();
                    std::lock_guard lock(pool.mutex);
                    auto it = pool.shapes.find(fj.at("importedShapePoolId").get<std::uint64_t>());
                    if (it != pool.shapes.end()) f.importedSourceBody = it->second;
                }
                if (f.importedSourceBody.isNull())
                    throw std::runtime_error(f.name + " 导入几何为空或撤销缓存已失效");
            }
            candidate.features_.push_back(std::move(f));
        }

        for (const auto& pj : root.value("pmiAnnotations", json::array())) {
            PmiAnnotation3D p;
            p.id = pj.contains("id") ? pj.at("id").get<SafeTag>() : candidate.allocateTag();
            p.kind = static_cast<PmiAnnotationKind>(pj.value("kind", 0));
            p.attachPointA = jsonToVec3(pj.value("attachPointA", json::array()));
            p.attachPointB = jsonToVec3(pj.value("attachPointB", json::array()));
            p.textLeaderPos = jsonToVec3(pj.value("textLeaderPos", json::array()));
            p.primaryText = pj.value("primaryText", "");
            p.visible = pj.value("visible", true);
            p.fcf.characteristic = static_cast<GdtCharacteristic>(pj.value("fcfChar", 9));
            p.fcf.diameterZone = pj.value("fcfDia", true);
            p.fcf.toleranceValueMm = pj.value("fcfTol", 0.02);
            p.fcf.modifier = static_cast<MaterialConditionModifier>(pj.value("fcfModifier", 0));
            p.fcf.primaryDatum = pj.value("fcfD1", "");
            p.fcf.secondaryDatum = pj.value("fcfD2", "");
            p.fcf.tertiaryDatum = pj.value("fcfD3", "");
            candidate.pmiAnnotations_.push_back(std::move(p));
        }

        if (candidate.regenerateAll(errorOut) != ErrorCode::Ok) return false;
        candidate.filePath_ = filePath_;
        candidate.undo_ = std::move(undo_);
        *this = std::move(candidate);
        return true;
    } catch (const Standard_Failure& ex) {
        if (errorOut) *errorOut = ex.GetMessageString() ? ex.GetMessageString() : "零件再生失败";
        return false;
    } catch (const std::exception& ex) {
        if (errorOut) *errorOut = ex.what();
        return false;
    }
}

bool PartDocument::saveToUgnxFile(const std::string& path, std::string* errorOut) {
    std::ofstream ofs(path, std::ios::binary);
    if (!ofs) {
        if (errorOut) *errorOut = "无法写入文件: " + path;
        return false;
    }
    ofs << serializeToJsonString(true, brand::isLegacyProjectPath(path));
    if (!ofs.good()) {
        if (errorOut) *errorOut = "写入文件失败: " + path;
        return false;
    }
    filePath_ = path;
    undo_.clearRecoverySnapshot();
    return true;
}

bool PartDocument::loadFromUgnxFile(const std::string& path, std::string* errorOut) {
    std::ifstream ifs(path, std::ios::binary);
    if (!ifs) {
        if (errorOut) *errorOut = "无法读取文件: " + path;
        return false;
    }
    std::ostringstream ss;
    ss << ifs.rdbuf();
    if (!deserializeFromJsonString(ss.str(), errorOut)) return false;
    filePath_ = path;
    undo_.clear();
    return true;
}

void PartDocument::pushUndoMark(const std::string& operationName, UndoVisibility vis) {
    undo_.setMark(vis, operationName, serializeForUndoMark());
}

bool PartDocument::restoreHistory(bool redo) {
    const auto* state = redo ? undo_.peekRedo() : undo_.peekUndo();
    if (!state) return false;
    const auto current = serializeForUndoMark();
    auto uuid = prototypeUuid_;
    if (!deserializeFromJsonString(*state, nullptr)) return false;
    prototypeUuid_ = std::move(uuid);
    if (redo) undo_.redo(current);
    else undo_.undo(current);
    return true;
}

bool PartDocument::performUndo() {
    return restoreHistory(false);
}

bool PartDocument::performRedo() {
    return restoreHistory(true);
}

} // namespace ugnx
