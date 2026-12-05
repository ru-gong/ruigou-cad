#include "ugnx/feature/part_document.h"

#include "ugnx/kernel/curve_surface_ops.h"
#include "ugnx/kernel/modeling_ops.h"
#include "ugnx/kernel/sheet_metal_ops.h"
#include "ugnx/kernel/sync_ops.h"
#include "ugnx/kernel/tessellator.h"
#include "ugnx/sketch/sketch_solver.h"

#include <algorithm>
#include <fstream>
#include <nlohmann/json.hpp>

namespace ugnx {

namespace {

using json = nlohmann::json;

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

json topoRefToJson(const TopoRef& r) {
    return {
        {"bodyFeatureTag", r.bodyFeatureTag},
        {"kind", static_cast<int>(r.kind)},
        {"transientIndex", r.transientIndex},
        {"surfKind", static_cast<int>(r.surfKind)},
        {"curveKind", static_cast<int>(r.curveKind)},
        {"centroid", vec3ToJson(r.centroid)},
        {"direction", vec3ToJson(r.direction)},
        {"characteristicSize", r.characteristicSize},
        {"radius", r.radius},
    };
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
    return r;
}

json sketchToJson(const Sketch& sk) {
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
        {"hostFaceRef", topoRefToJson(sk.attachment().hostFaceRef)},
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
    return {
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
    return sm;
}

double evalParamExpr(const json& pj, const char* key, const ExpressionTable& exprs, double fallback) {
    if (!pj.is_object() || !pj.contains(key)) return fallback;
    const auto& v = pj[key];
    if (v.is_number()) return v.get<double>();
    if (v.is_string()) {
        auto r = exprs.evaluateFormula(v.get<std::string>());
        return r.ok() ? *r.value : fallback;
    }
    return fallback;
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

void PartDocument::resetNewPart(const std::string& name, bool createDefaultDatumCsys) {
    partName_ = name;
    filePath_.clear();
    expressions_.clear();
    layers_ = LayerManager{};
    undo_.clear();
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

SafeTag PartDocument::addFeature(FeatureRecord rec, bool regenerateNow) {
    if (rec.tag == kNullTag) rec.tag = allocateTag();
    rec.timestampOrder = static_cast<int>(features_.size());

    // If rollback bar was active, insert right after rollbackIndex_ just like real NX!
    if (rollbackIndex_ >= 0 && rollbackIndex_ + 1 < static_cast<int>(features_.size())) {
        features_.insert(features_.begin() + rollbackIndex_ + 1, std::move(rec));
        ++rollbackIndex_;
        for (std::size_t i = 0; i < features_.size(); ++i) {
            features_[i].timestampOrder = static_cast<int>(i);
        }
        const SafeTag insertedTag = features_[rollbackIndex_].tag;
        if (regenerateNow) regenerateAll(nullptr);
        return insertedTag;
    }

    const SafeTag tag = rec.tag;
    features_.push_back(std::move(rec));
    if (rollbackIndex_ >= 0) rollbackIndex_ = static_cast<int>(features_.size()) - 1;
    if (regenerateNow) regenerateAll(nullptr);
    return tag;
}

bool PartDocument::updateFeature(
    SafeTag featureTag,
    const std::string& newParamsJson,
    const std::vector<TopoRef>& newTopoRefs,
    bool regenerateNow) {
    auto* f = findFeature(featureTag);
    if (!f) return false;
    f->paramsJson = newParamsJson;
    if (!newTopoRefs.empty()) f->topoRefs = newTopoRefs;
    if (regenerateNow) regenerateAll(nullptr);
    return true;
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

bool PartDocument::reorderFeature(SafeTag featureTag, int newIndex, bool regenerateNow) {
    int oldIndex = -1;
    for (int i = 0; i < static_cast<int>(features_.size()); ++i) {
        if (features_[i].tag == featureTag) { oldIndex = i; break; }
    }
    if (oldIndex <= 0 || newIndex <= 0 || newIndex >= static_cast<int>(features_.size()) || oldIndex == newIndex) {
        return false;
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
ErrorCode PartDocument::regenerateAll(std::string* errorSummaryOut) {
    std::string exprErr;
    const ErrorCode exprRc = expressions_.recomputeAll(&exprErr);
    if (exprRc != ErrorCode::Ok && errorSummaryOut) {
        *errorSummaryOut = exprErr;
    }

    activeBodies_.clear();
    activeDatums_.clear();

    const int maxStep = (rollbackIndex_ < 0 || rollbackIndex_ >= static_cast<int>(features_.size()))
        ? static_cast<int>(features_.size()) - 1
        : rollbackIndex_;

    std::map<SafeTag, BrepBody> sketchBuiltProfiles;
    ErrorCode firstFailure = ErrorCode::Ok;

    auto findTargetSolidIndex = [&](SafeTag preferredTag = kNullTag) -> int {
        if (preferredTag != kNullTag) {
            for (int i = 0; i < static_cast<int>(activeBodies_.size()); ++i) {
                if (activeBodies_[i].bodyTag == preferredTag || activeBodies_[i].ownerFeatureTag == preferredTag) {
                    return i;
                }
            }
        }
        for (int i = 0; i < static_cast<int>(activeBodies_.size()); ++i) {
            if (!activeBodies_[i].isSheet && !activeBodies_[i].isCurve) return i;
        }
        return activeBodies_.empty() ? -1 : 0;
    };

    auto pushNewSceneBody = [&](FeatureRecord& rec, BrepBody body, bool isSheet = false, bool isCurve = false) {
        SceneBodyObject obj;
        obj.bodyTag = rec.tag;
        obj.ownerFeatureTag = rec.tag;
        obj.name = rec.name;
        obj.isSheet = isSheet || body.isSheetBody();
        obj.isCurve = isCurve;
        obj.brep = std::move(body);
        activeBodies_.push_back(std::move(obj));
        rec.producedBodyTags = {rec.tag};
    };

    auto replaceTargetBody = [&](int idx, FeatureRecord& rec, BrepBody newBody) {
        activeBodies_[idx].brep = std::move(newBody);
        activeBodies_[idx].isSheet = activeBodies_[idx].brep.isSheetBody();
        rec.producedBodyTags = {activeBodies_[idx].bodyTag};
    };

    for (int step = 0; step < static_cast<int>(features_.size()); ++step) {
        auto& rec = features_[step];
        rec.failed = false;
        rec.errorMessage.clear();
        rec.producedBodyTags.clear();

        if (step > maxStep) {
            rec.upToDate = false;
            continue;
        }

        // Check explicit or expression-driven suppression (FREC_ask_suppress_exp)
        bool effectivelySuppressed = rec.suppressed;
        if (!effectivelySuppressed && !rec.suppressExpression.empty()) {
            auto supVal = expressions_.evaluateFormula(rec.suppressExpression);
            if (supVal.ok() && std::abs(*supVal.value) > 1e-9) {
                effectivelySuppressed = true;
            }
        }
        if (effectivelySuppressed) {
            rec.upToDate = true;
            continue;
        }

        json pj = json::object();
        if (!rec.paramsJson.empty()) {
            try { pj = json::parse(rec.paramsJson); } catch (...) {}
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

        switch (rec.kind) {
        case FeatureKind::DatumCsys:
        case FeatureKind::DatumPlane:
        case FeatureKind::DatumAxis: {
            DatumObject d;
            d.featureTag = rec.tag;
            d.kind = rec.kind;
            d.name = rec.name;
            d.csys = jsonToCsys(pj);
            if (pj.contains("offsetMm")) {
                const double off = evalParamExpr(pj, "offsetMm", expressions_, 0.0);
                d.csys.origin = d.csys.origin + d.csys.zAxis * off;
            }
            activeDatums_.push_back(d);
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Sketch: {
            if (!rec.ownedSketch) rec.ownedSketch = std::make_shared<Sketch>();
            // Re-attach sketch plane dynamically if hosted on an upstream B-Rep planar face!
            if (rec.ownedSketch->attachment().attachedToFace) {
                const int hostIdx = findTargetSolidIndex(rec.ownedSketch->attachment().hostFaceRef.bodyFeatureTag);
                if (hostIdx >= 0) {
                    const int fIdx = activeBodies_[hostIdx].brep.resolveFaceRef(rec.ownedSketch->attachment().hostFaceRef);
                    if (fIdx >= 1) {
                        const auto fi = activeBodies_[hostIdx].brep.inspectFace(fIdx);
                        if (fi.kind == AnalyticSurfaceKind::Plane) {
                            rec.ownedSketch->setPlane(fi.localFrame);
                        }
                    }
                }
            }
            SketchSolverAndTools::solve(*rec.ownedSketch, &expressions_);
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
            const auto boolMode = static_cast<BooleanMode>(pj.value("booleanMode", 0));
            auto res = ModelingOps::makeBlock(corner, dx, dy, dz);
            if (!res.ok()) { markError(res.code, res.message); break; }
            const int tgt = findTargetSolidIndex();
            if (boolMode != BooleanMode::None && tgt >= 0) {
                auto bRes = ModelingOps::booleanOp(activeBodies_[tgt].brep, *res.value, boolMode);
                if (!bRes.ok()) { markError(bRes.code, bRes.message); break; }
                replaceTargetBody(tgt, rec, std::move(*bRes.value));
            } else {
                pushNewSceneBody(rec, std::move(*res.value));
            }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Cylinder: {
            CoordinateSystem csys = pj.contains("csys") ? jsonToCsys(pj["csys"]) : CoordinateSystem::worldXY();
            const double dia = evalParamExpr(pj, "diameter", expressions_, 40.0);
            const double h = evalParamExpr(pj, "height", expressions_, 60.0);
            const auto boolMode = static_cast<BooleanMode>(pj.value("booleanMode", 0));
            auto res = ModelingOps::makeCylinder(csys, dia, h);
            if (!res.ok()) { markError(res.code, res.message); break; }
            const int tgt = findTargetSolidIndex();
            if (boolMode != BooleanMode::None && tgt >= 0) {
                auto bRes = ModelingOps::booleanOp(activeBodies_[tgt].brep, *res.value, boolMode);
                if (!bRes.ok()) { markError(bRes.code, bRes.message); break; }
                replaceTargetBody(tgt, rec, std::move(*bRes.value));
            } else {
                pushNewSceneBody(rec, std::move(*res.value));
            }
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
            pushNewSceneBody(rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Sphere: {
            const Vec3 c = jsonToVec3(pj.value("center", json::array()), {0.0, 0.0, 0.0});
            const double dia = evalParamExpr(pj, "diameter", expressions_, 50.0);
            auto res = ModelingOps::makeSphere(c, dia);
            if (!res.ok()) { markError(res.code, res.message); break; }
            pushNewSceneBody(rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Torus: {
            CoordinateSystem csys = pj.contains("csys") ? jsonToCsys(pj["csys"]) : CoordinateSystem::worldXY();
            const double rMaj = evalParamExpr(pj, "majorRadius", expressions_, 40.0);
            const double rMin = evalParamExpr(pj, "minorRadius", expressions_, 10.0);
            auto res = ModelingOps::makeTorus(csys, rMaj, rMin);
            if (!res.ok()) { markError(res.code, res.message); break; }
            pushNewSceneBody(rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Extrude: {
            const SafeTag skTag = pj.value("sketchTag", rec.parentTags.empty() ? kNullTag : rec.parentTags.front());
            BrepBody profile;
            if (auto it = sketchBuiltProfiles.find(skTag); it != sketchBuiltProfiles.end()) {
                profile = it->second;
            } else if (auto* skFeat = findFeature(skTag); skFeat && skFeat->ownedSketch) {
                auto built = SketchSolverAndTools::buildProfileFaceOrWire(*skFeat->ownedSketch, true);
                if (built.ok()) profile = *built.value;
            }
            if (profile.isNull()) { markError(ErrorCode::InvalidInput, "找不到有效的草图截面轮廓"); break; }

            ExtrudeParams ep;
            ep.limitType = static_cast<ExtrudeLimitType>(pj.value("limitType", 0));
            ep.startDistanceMm = evalParamExpr(pj, "startDistanceMm", expressions_, 0.0);
            ep.endDistanceMm = evalParamExpr(pj, "endDistanceMm", expressions_, 25.0);
            ep.reverseDirection = pj.value("reverseDirection", false);
            ep.draftAngleDeg = evalParamExpr(pj, "draftAngleDeg", expressions_, 0.0);
            ep.thinWall = pj.value("thinWall", false);
            ep.thinWallInnerOffsetMm = evalParamExpr(pj, "thinWallInnerOffsetMm", expressions_, 0.0);
            ep.thinWallOuterOffsetMm = evalParamExpr(pj, "thinWallOuterOffsetMm", expressions_, 2.0);
            ep.booleanMode = static_cast<BooleanMode>(pj.value("booleanMode", 0));

            if (auto* skFeat = findFeature(skTag); skFeat && skFeat->ownedSketch) {
                ep.direction = skFeat->ownedSketch->plane().zAxis;
            }
            if (pj.contains("direction")) {
                ep.direction = jsonToVec3(pj["direction"], ep.direction).normalized();
            }

            const int tgt = findTargetSolidIndex();
            const BrepBody* tgtPtr = (ep.booleanMode != BooleanMode::None && tgt >= 0) ? &activeBodies_[tgt].brep : nullptr;
            auto res = ModelingOps::extrude(profile, ep, tgtPtr);
            if (!res.ok()) { markError(res.code, res.message); break; }
            if (tgtPtr) {
                replaceTargetBody(tgt, rec, std::move(*res.value));
            } else {
                pushNewSceneBody(rec, std::move(*res.value));
            }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Revolve: {
            const SafeTag skTag = pj.value("sketchTag", rec.parentTags.empty() ? kNullTag : rec.parentTags.front());
            BrepBody profile;
            if (auto it = sketchBuiltProfiles.find(skTag); it != sketchBuiltProfiles.end()) profile = it->second;
            if (profile.isNull()) { markError(ErrorCode::InvalidInput, "找不到有效的旋转草图截面"); break; }

            RevolveParams rp;
            rp.axisOrigin = jsonToVec3(pj.value("axisOrigin", json::array()), {0.0, 0.0, 0.0});
            rp.axisDirection = jsonToVec3(pj.value("axisDirection", json::array()), {0.0, 1.0, 0.0}).normalized();
            rp.startAngleDeg = evalParamExpr(pj, "startAngleDeg", expressions_, 0.0);
            rp.endAngleDeg = evalParamExpr(pj, "endAngleDeg", expressions_, 360.0);
            rp.booleanMode = static_cast<BooleanMode>(pj.value("booleanMode", 0));

            const int tgt = findTargetSolidIndex();
            const BrepBody* tgtPtr = (rp.booleanMode != BooleanMode::None && tgt >= 0) ? &activeBodies_[tgt].brep : nullptr;
            auto res = ModelingOps::revolve(profile, rp, tgtPtr);
            if (!res.ok()) { markError(res.code, res.message); break; }
            if (tgtPtr) replaceTargetBody(tgt, rec, std::move(*res.value));
            else pushNewSceneBody(rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Sweep: {
            const SafeTag secTag = pj.value("sectionTag", kNullTag);
            const SafeTag spineTag = pj.value("spineTag", kNullTag);
            BrepBody sec = sketchBuiltProfiles.count(secTag) ? sketchBuiltProfiles[secTag]
                : (findBody(secTag) ? findBody(secTag)->brep : BrepBody{});
            BrepBody spine = sketchBuiltProfiles.count(spineTag) ? sketchBuiltProfiles[spineTag]
                : (findBody(spineTag) ? findBody(spineTag)->brep : BrepBody{});
            if (sec.isNull() || spine.isNull()) { markError(ErrorCode::InvalidInput, "扫掠缺少截面或引导线"); break; }
            const auto boolMode = static_cast<BooleanMode>(pj.value("booleanMode", 0));
            const int tgt = findTargetSolidIndex();
            const BrepBody* tgtPtr = (boolMode != BooleanMode::None && tgt >= 0) ? &activeBodies_[tgt].brep : nullptr;
            auto res = ModelingOps::sweepAlongPath(sec, spine, true, tgtPtr, boolMode);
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
            if (spine.isNull()) { markError(ErrorCode::InvalidInput, "管道缺少中心路径曲线"); break; }
            const double od = evalParamExpr(pj, "outerDiameterMm", expressions_, 16.0);
            const double id = evalParamExpr(pj, "innerDiameterMm", expressions_, 12.0);
            auto res = ModelingOps::makeTube(spine, od, id);
            if (!res.ok()) { markError(res.code, res.message); break; }
            pushNewSceneBody(rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Loft: {
            std::vector<BrepBody> sections;
            for (SafeTag st : rec.parentTags) {
                if (sketchBuiltProfiles.count(st)) sections.push_back(sketchBuiltProfiles[st]);
                else if (const auto* b = findBody(st)) sections.push_back(b->brep);
            }
            if (sections.size() < 2) { markError(ErrorCode::InvalidInput, "放样至少需要 2 个截面"); break; }
            auto res = ModelingOps::loftSections(sections, pj.value("makeSolid", true), pj.value("ruled", false));
            if (!res.ok()) { markError(res.code, res.message); break; }
            pushNewSceneBody(rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Hole: {
            const int tgt = findTargetSolidIndex();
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
            hp.modelHelicalThread = pj.value("modelHelicalThread", false);

            // Resolve placement face normal if a TopoRef face was selected!
            if (!rec.topoRefs.empty()) {
                const int fIdx = activeBodies_[tgt].brep.resolveFaceRef(rec.topoRefs.front());
                if (fIdx >= 1) {
                    const auto fi = activeBodies_[tgt].brep.inspectFace(fIdx);
                    hp.axisDirection = -fi.outwardNormal;
                    if (!pj.contains("centers")) hp.centers.push_back(fi.centroid);
                }
            }
            if (pj.contains("axisDirection")) {
                hp.axisDirection = jsonToVec3(pj["axisDirection"], hp.axisDirection).normalized();
            }
            for (const auto& cj : pj.value("centers", json::array())) {
                hp.centers.push_back(jsonToVec3(cj));
            }
            if (hp.centers.empty()) hp.centers.push_back({0.0, 0.0, 0.0});

            auto res = ModelingOps::makeHoles(activeBodies_[tgt].brep, hp);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::HelicalThread: {
            const int tgt = findTargetSolidIndex();
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可加工螺纹的目标实体"); break; }
            CoordinateSystem csys = pj.contains("csys") ? jsonToCsys(pj["csys"]) : CoordinateSystem::worldXY();
            const double d = evalParamExpr(pj, "nominalDiaMm", expressions_, 12.0);
            const double pitch = evalParamExpr(pj, "pitchMm", expressions_, 1.75);
            const double len = evalParamExpr(pj, "lengthMm", expressions_, 20.0);
            const bool internal = pj.value("internalThread", false);
            auto res = ModelingOps::cutHelicalThread(activeBodies_[tgt].brep, csys, d, pitch, len, internal);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::EdgeBlend: {
            const int tgt = findTargetSolidIndex();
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
            const int tgt = findTargetSolidIndex();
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
            const int tgt = findTargetSolidIndex();
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可抽壳的目标实体"); break; }
            ShellParams sp;
            sp.defaultThicknessMm = evalParamExpr(pj, "thicknessMm", expressions_, 2.0);
            for (const auto& ref : rec.topoRefs) {
                const int fIdx = activeBodies_[tgt].brep.resolveFaceRef(ref);
                if (fIdx >= 1) sp.openFaceIndices.push_back(fIdx);
            }
            if (sp.openFaceIndices.empty() && pj.contains("openFaceIndices")) {
                sp.openFaceIndices = pj["openFaceIndices"].get<std::vector<int>>();
            }
            auto res = ModelingOps::shellSolid(activeBodies_[tgt].brep, sp);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Draft: {
            const int tgt = findTargetSolidIndex();
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可拔模的目标实体"); break; }
            DraftFaceParams dp;
            dp.pullDirection = jsonToVec3(pj.value("pullDirection", json::array()), {0.0, 0.0, 1.0}).normalized();
            if (pj.contains("neutralPlane")) dp.neutralPlane = jsonToCsys(pj["neutralPlane"]);
            dp.angleDeg = evalParamExpr(pj, "angleDeg", expressions_, 3.0);
            for (const auto& ref : rec.topoRefs) {
                const int fIdx = activeBodies_[tgt].brep.resolveFaceRef(ref);
                if (fIdx >= 1) dp.faceIndices.push_back(fIdx);
            }
            auto res = ModelingOps::draftFaces(activeBodies_[tgt].brep, dp);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Rib: {
            const int tgt = findTargetSolidIndex();
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可添加加强筋的目标实体"); break; }
            CoordinateSystem plane = pj.contains("plane") ? jsonToCsys(pj["plane"]) : CoordinateSystem::worldZX();
            std::vector<Vec2> spine;
            for (const auto& v : pj.value("spineUV", json::array())) spine.push_back(jsonToVec2(v));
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
            const auto mode = static_cast<BooleanMode>(pj.value("booleanMode", 1));
            auto res = ModelingOps::booleanOp(activeBodies_[0].brep, activeBodies_.back().brep, mode);
            if (!res.ok()) { markError(res.code, res.message); break; }
            activeBodies_.pop_back();
            replaceTargetBody(0, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::SplitBody: {
            const int tgt = findTargetSolidIndex();
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可拆分的目标实体"); break; }
            CoordinateSystem plane = pj.contains("splitPlane") ? jsonToCsys(pj["splitPlane"]) : CoordinateSystem::worldZX();
            auto res = ModelingOps::splitBodyByPlane(activeBodies_[tgt].brep, plane);
            if (!res.ok() || res.value->empty()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, (*res.value)[0]);
            for (std::size_t k = 1; k < res.value->size(); ++k) {
                SceneBodyObject piece;
                piece.bodyTag = rec.tag * 100 + k;
                piece.ownerFeatureTag = rec.tag;
                piece.name = rec.name + "_" + std::to_string(k + 1);
                piece.brep = (*res.value)[k];
                activeBodies_.push_back(std::move(piece));
            }
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Pattern: {
            const int tgt = findTargetSolidIndex();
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
            auto res = ModelingOps::patternBody(activeBodies_[tgt].brep, pp, pj.value("uniteInstances", false));
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::Mirror: {
            const int tgt = findTargetSolidIndex();
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可镜像的目标实体"); break; }
            CoordinateSystem plane = pj.contains("mirrorPlane") ? jsonToCsys(pj["mirrorPlane"]) : CoordinateSystem::worldYZ();
            auto res = ModelingOps::mirrorBody(activeBodies_[tgt].brep, plane, pj.value("uniteWithOriginal", true));
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::ScaleBody: {
            const int tgt = findTargetSolidIndex();
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有可缩放的目标实体"); break; }
            const Vec3 c = jsonToVec3(pj.value("center", json::array()), {0.0, 0.0, 0.0});
            const double sf = evalParamExpr(pj, "scaleFactor", expressions_, 1.0);
            auto res = ModelingOps::scaleBodyUniform(activeBodies_[tgt].brep, c, sf);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        // Synchronous Modeling (ADM)
        case FeatureKind::SyncDeleteFace: {
            const int tgt = findTargetSolidIndex();
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有目标实体"); break; }
            std::vector<int> faces;
            for (const auto& ref : rec.topoRefs) {
                const int fIdx = activeBodies_[tgt].brep.resolveFaceRef(ref);
                if (fIdx >= 1) faces.push_back(fIdx);
            }
            if (faces.empty() && pj.contains("faceIndices")) faces = pj["faceIndices"].get<std::vector<int>>();
            auto res = SyncModelingOps::deleteFacesAndHeal(activeBodies_[tgt].brep, faces);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::SyncPullFace: {
            const int tgt = findTargetSolidIndex();
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有目标实体"); break; }
            std::vector<int> faces;
            for (const auto& ref : rec.topoRefs) {
                const int fIdx = activeBodies_[tgt].brep.resolveFaceRef(ref);
                if (fIdx >= 1) faces.push_back(fIdx);
            }
            if (faces.empty() && pj.contains("faceIndices")) faces = pj["faceIndices"].get<std::vector<int>>();
            const double dist = evalParamExpr(pj, "offsetDistanceMm", expressions_, 5.0);
            auto res = SyncModelingOps::pullOrOffsetFaces(activeBodies_[tgt].brep, faces, dist);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::SyncMoveFace: {
            const int tgt = findTargetSolidIndex();
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有目标实体"); break; }
            std::vector<int> faces;
            for (const auto& ref : rec.topoRefs) {
                const int fIdx = activeBodies_[tgt].brep.resolveFaceRef(ref);
                if (fIdx >= 1) faces.push_back(fIdx);
            }
            if (faces.empty() && pj.contains("faceIndices")) faces = pj["faceIndices"].get<std::vector<int>>();
            const Vec3 delta = jsonToVec3(pj.value("deltaXYZ", json::array()), {10.0, 0.0, 0.0});
            auto res = SyncModelingOps::moveFaces(activeBodies_[tgt].brep, faces, RigidTransform::translation(delta));
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::SyncResizeCylinder: {
            const int tgt = findTargetSolidIndex();
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有目标实体"); break; }
            int fIdx = pj.value("faceIndex", 1);
            if (!rec.topoRefs.empty()) fIdx = activeBodies_[tgt].brep.resolveFaceRef(rec.topoRefs.front());
            const double newDia = evalParamExpr(pj, "newDiameterMm", expressions_, 12.0);
            auto res = SyncModelingOps::resizeCylindricalFace(activeBodies_[tgt].brep, fIdx, newDia);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        case FeatureKind::SyncResizeBlend: {
            const int tgt = findTargetSolidIndex();
            if (tgt < 0) { markError(ErrorCode::NoWorkPart, "没有目标实体"); break; }
            int fIdx = pj.value("faceIndex", 1);
            if (!rec.topoRefs.empty()) fIdx = activeBodies_[tgt].brep.resolveFaceRef(rec.topoRefs.front());
            const double newR = evalParamExpr(pj, "newRadiusMm", expressions_, 5.0);
            auto res = SyncModelingOps::resizeBlendFace(activeBodies_[tgt].brep, fIdx, newR);
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(tgt, rec, std::move(*res.value));
            rec.upToDate = true;
            break;
        }

        // 3D Curves & Surfaces
        case FeatureKind::Curve3D: {
            const std::string sub = pj.value("subType", "helix");
            Result<BrepBody> res = Result<BrepBody>::failure(ErrorCode::InvalidInput, "Unknown Curve3D subtype");
            if (sub == "helix") {
                CoordinateSystem csys = pj.contains("csys") ? jsonToCsys(pj["csys"]) : CoordinateSystem::worldXY();
                res = CurveSurfaceOps::makeHelix(
                    csys,
                    evalParamExpr(pj, "radiusStartMm", expressions_, 20.0),
                    evalParamExpr(pj, "radiusEndMm", expressions_, 20.0),
                    evalParamExpr(pj, "pitchMm", expressions_, 8.0),
                    evalParamExpr(pj, "turns", expressions_, 4.0),
                    pj.value("rightHanded", true));
            } else if (sub == "spline") {
                std::vector<Vec3> pts;
                for (const auto& v : pj.value("points", json::array())) pts.push_back(jsonToVec3(v));
                res = CurveSurfaceOps::makeStudioSplineThroughPoints(pts, pj.value("closed", false));
            }
            if (!res.ok()) { markError(res.code, res.message); break; }
            sketchBuiltProfiles[rec.tag] = *res.value;
            pushNewSceneBody(rec, std::move(*res.value), false, true);
            rec.upToDate = true;
            break;
        }

        case FeatureKind::SurfaceBuilder: {
            const std::string sub = pj.value("subType", "through_curves");
            std::vector<BrepBody> inputs;
            for (SafeTag pt : rec.parentTags) {
                if (sketchBuiltProfiles.count(pt)) inputs.push_back(sketchBuiltProfiles[pt]);
                else if (const auto* b = findBody(pt)) inputs.push_back(b->brep);
            }
            Result<BrepBody> res = Result<BrepBody>::failure(ErrorCode::InvalidInput, "Insufficient surface inputs");
            if (sub == "ruled" && inputs.size() >= 2) {
                res = CurveSurfaceOps::makeRuledSurface(inputs[0], inputs[1]);
            } else if (sub == "through_curves" && inputs.size() >= 2) {
                res = CurveSurfaceOps::makeThroughCurvesSurface(inputs, pj.value("smooth", true));
            } else if (sub == "fill_nsided" && !inputs.empty()) {
                res = CurveSurfaceOps::makeNSidedFillSurface(inputs);
            } else if (sub == "offset" && !inputs.empty()) {
                res = CurveSurfaceOps::offsetSurface(inputs[0], evalParamExpr(pj, "offsetMm", expressions_, 5.0));
            } else if (sub == "extend" && !inputs.empty()) {
                res = CurveSurfaceOps::extendSheetUniform(inputs[0], evalParamExpr(pj, "extensionMm", expressions_, 10.0));
            }
            if (!res.ok()) { markError(res.code, res.message); break; }
            pushNewSceneBody(rec, std::move(*res.value), true, false);
            rec.upToDate = true;
            break;
        }

        case FeatureKind::TrimSheet: {
            if (activeBodies_.empty()) { markError(ErrorCode::NoWorkPart, "没有片体可修剪"); break; }
            CoordinateSystem trimPl = pj.contains("trimPlane") ? jsonToCsys(pj["trimPlane"]) : CoordinateSystem::worldZX();
            auto res = CurveSurfaceOps::trimSheetByWireOrPlane(activeBodies_.back().brep, trimPl, pj.value("keepPositive", true));
            if (!res.ok()) { markError(res.code, res.message); break; }
            replaceTargetBody(static_cast<int>(activeBodies_.size()) - 1, rec, std::move(*res.value));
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

        case FeatureKind::ImportedBody: {
            if (rec.importedSourceBody.isNull()) {
                markError(ErrorCode::InvalidInput, "导入几何体为空");
                break;
            }
            pushNewSceneBody(rec, rec.importedSourceBody);
            rec.upToDate = true;
            break;
        }
        }
    }

    // Tessellate all active B-Rep bodies for 60FPS GPU display & BVH ray-picking
    for (auto& obj : activeBodies_) {
        if (!obj.brep.isNull()) {
            obj.mesh = Tessellator::tessellate(obj.brep);
        }
    }

    return firstFailure;
}

// ============================================================================
// Native .ugnx Serialization & Undo Integration
// ============================================================================
std::string PartDocument::serializeToJsonString() const {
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

    json featArr = json::array();
    for (const auto& f : features_) {
        json refs = json::array();
        for (const auto& r : f.topoRefs) refs.push_back(topoRefToJson(r));
        json item = {
            {"tag", f.tag},
            {"timestampOrder", f.timestampOrder},
            {"kind", static_cast<int>(f.kind)},
            {"name", f.name},
            {"parentTags", f.parentTags},
            {"suppressed", f.suppressed},
            {"suppressExpression", f.suppressExpression},
            {"paramsJson", f.paramsJson},
            {"topoRefs", refs},
        };
        if (f.ownedSketch) item["ownedSketch"] = sketchToJson(*f.ownedSketch);
        if (f.ownedSheetMetal) item["ownedSheetMetal"] = sheetMetalToJson(*f.ownedSheetMetal);
        if (f.kind == FeatureKind::ImportedBody && !f.importedSourceBody.isNull()) {
            item["importedBrep"] = f.importedSourceBody.toBrepString();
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
            {"fcfD1", p.fcf.primaryDatum},
            {"fcfD2", p.fcf.secondaryDatum},
            {"fcfD3", p.fcf.tertiaryDatum},
        });
    }

    json root = {
        {"format", "UGNX_STUDIO_PART_V2"},
        {"partName", partName_},
        {"nextTag", nextTag_},
        {"materialId", materialId_},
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
        if (root.value("format", "") != "UGNX_STUDIO_PART_V2") {
            if (errorOut) *errorOut = "不支持的工程文件头";
            return false;
        }
        partName_ = root.value("partName", "model1");
        nextTag_ = root.value("nextTag", SafeTag{100});
        materialId_ = root.value("materialId", "steel_45");
        rollbackIndex_ = root.value("rollbackIndex", -1);

        expressions_.clear();
        expressions_.setUnitSystem(static_cast<UnitSystem>(root.value("unitSystem", 0)));
        // Load expressions directly then recompute topologically
        for (const auto& ej : root.value("expressions", json::array())) {
            expressions_.setExpression(
                ej.value("name", ""),
                ej.value("formula", "0"),
                static_cast<ExpressionUnit>(ej.value("unit", 1)),
                ej.value("comment", ""),
                ej.value("systemGenerated", false));
        }

        features_.clear();
        for (const auto& fj : root.value("features", json::array())) {
            FeatureRecord f;
            f.tag = fj.value("tag", allocateTag());
            f.timestampOrder = fj.value("timestampOrder", 0);
            f.kind = static_cast<FeatureKind>(fj.value("kind", 0));
            f.name = fj.value("name", "");
            f.parentTags = fj.value("parentTags", std::vector<SafeTag>{});
            f.suppressed = fj.value("suppressed", false);
            f.suppressExpression = fj.value("suppressExpression", "");
            f.paramsJson = fj.value("paramsJson", "{}");
            for (const auto& rj : fj.value("topoRefs", json::array())) {
                f.topoRefs.push_back(jsonToTopoRef(rj));
            }
            if (fj.contains("ownedSketch")) f.ownedSketch = jsonToSketch(fj["ownedSketch"]);
            if (fj.contains("ownedSheetMetal")) f.ownedSheetMetal = jsonToSheetMetal(fj["ownedSheetMetal"]);
            if (fj.contains("importedBrep")) {
                auto br = BrepBody::fromBrepString(fj["importedBrep"].get<std::string>());
                if (br.ok()) f.importedSourceBody = std::move(*br.value);
            }
            features_.push_back(std::move(f));
        }

        pmiAnnotations_.clear();
        for (const auto& pj : root.value("pmiAnnotations", json::array())) {
            PmiAnnotation3D p;
            p.id = pj.value("id", allocateTag());
            p.kind = static_cast<PmiAnnotationKind>(pj.value("kind", 0));
            p.attachPointA = jsonToVec3(pj.value("attachPointA", json::array()));
            p.attachPointB = jsonToVec3(pj.value("attachPointB", json::array()));
            p.textLeaderPos = jsonToVec3(pj.value("textLeaderPos", json::array()));
            p.primaryText = pj.value("primaryText", "");
            p.visible = pj.value("visible", true);
            p.fcf.characteristic = static_cast<GdtCharacteristic>(pj.value("fcfChar", 9));
            p.fcf.diameterZone = pj.value("fcfDia", true);
            p.fcf.toleranceValueMm = pj.value("fcfTol", 0.02);
            p.fcf.primaryDatum = pj.value("fcfD1", "");
            p.fcf.secondaryDatum = pj.value("fcfD2", "");
            p.fcf.tertiaryDatum = pj.value("fcfD3", "");
            pmiAnnotations_.push_back(std::move(p));
        }

        regenerateAll(errorOut);
        return true;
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
    ofs << serializeToJsonString();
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
    undo_.setMark(vis, operationName, serializeToJsonString());
}

bool PartDocument::performUndo() {
    auto state = undo_.undo(serializeToJsonString());
    if (!state) return false;
    return deserializeFromJsonString(*state, nullptr);
}

bool PartDocument::performRedo() {
    auto state = undo_.redo(serializeToJsonString());
    if (!state) return false;
    return deserializeFromJsonString(*state, nullptr);
}

} // namespace ugnx
