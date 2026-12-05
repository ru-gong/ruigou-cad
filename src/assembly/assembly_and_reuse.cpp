#include "ugnx/assembly/assembly_doc.h"

#include "ugnx/core/material.h"
#include "ugnx/feature/part_document.h"
#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/kernel/modeling_ops.h"
#include "ugnx/kernel/tessellator.h"

#include <Eigen/Dense>
#include <nlohmann/json.hpp>

#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepPrimAPI_MakeSphere.hxx>
#include <BRepPrimAPI_MakeTorus.hxx>
#include <BRep_Builder.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <NCollection_List.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Solid.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

namespace ugnx {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::string formatDoubleCompact(double v, int prec = 2) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(prec) << v;
    std::string s = oss.str();
    if (s.find('.') != std::string::npos) {
        while (!s.empty() && s.back() == '0') {
            s.pop_back();
        }
        if (!s.empty() && s.back() == '.') {
            s.pop_back();
        }
    }
    return s.empty() ? "0" : s;
}

std::string defaultMateNameZh(AssemblyMateKind kind) {
    switch (kind) {
    case AssemblyMateKind::Fix: return "固定约束";
    case AssemblyMateKind::Touch: return "接触对齐";
    case AssemblyMateKind::Align: return "共面/共轴对齐";
    case AssemblyMateKind::Concentric: return "同心约束";
    case AssemblyMateKind::Distance: return "距离约束";
    case AssemblyMateKind::Parallel: return "平行约束";
    case AssemblyMateKind::Perpendicular: return "垂直约束";
    case AssemblyMateKind::Angle: return "角度约束";
    case AssemblyMateKind::Center: return "居中约束";
    }
    return "装配约束";
}

RigidTransform orthonormalizeTransform(const RigidTransform& in) noexcept {
    RigidTransform out = in;
    Vec3 r0{in.rot[0], in.rot[1], in.rot[2]};
    Vec3 r1{in.rot[3], in.rot[4], in.rot[5]};
    r0 = r0.normalized();
    r1 = (r1 - r0 * r1.dot(r0)).normalized();
    if (r1.lengthSq() < 0.25) {
        Vec3 fallback = (std::abs(r0.x) < 0.85) ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0};
        r1 = (fallback - r0 * fallback.dot(r0)).normalized();
    }
    const Vec3 r2 = r0.cross(r1).normalized();
    out.rot = {
        r0.x, r0.y, r0.z,
        r1.x, r1.y, r1.z,
        r2.x, r2.y, r2.z,
    };
    return out;
}

Vec3 perpendicularUnit(const Vec3& n) noexcept {
    const Vec3 u = n.normalized();
    const Vec3 seed = (std::abs(u.x) < 0.8) ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0};
    return u.cross(seed).normalized();
}

const BrepBody* findComponentBrep(const AssemblyComponent& comp, SafeTag preferredBodyOrFeatTag = kNullTag) {
    if (!comp.part) {
        return nullptr;
    }
    if (preferredBodyOrFeatTag != kNullTag) {
        for (const auto& sb : comp.part->activeBodies()) {
            if ((sb.ownerFeatureTag == preferredBodyOrFeatTag || sb.bodyTag == preferredBodyOrFeatTag) &&
                !sb.brep.isNull()) {
                return &sb.brep;
            }
        }
    }
    if (const SceneBodyObject* primary = comp.part->primarySolidBody()) {
        if (!primary->brep.isNull()) {
            return &primary->brep;
        }
    }
    for (const auto& sb : comp.part->activeBodies()) {
        if (!sb.isCurve && !sb.brep.isNull()) {
            return &sb.brep;
        }
    }
    return nullptr;
}

struct ResolvedMateAnchor {
    Vec3 localPoint{0.0, 0.0, 0.0};
    Vec3 localDir{0.0, 0.0, 1.0};
    bool isAxisGeometry = false;
    double radius = 0.0;
};

ResolvedMateAnchor resolveLocalAnchor(const AssemblyComponent& comp, const TopoRef& ref) {
    ResolvedMateAnchor anchor;
    anchor.localPoint = ref.centroid;
    anchor.localDir = ref.direction.lengthSq() > 1e-15 ? ref.direction.normalized() : Vec3{0.0, 0.0, 1.0};
    anchor.isAxisGeometry = (ref.surfKind == AnalyticSurfaceKind::Cylinder ||
                             ref.surfKind == AnalyticSurfaceKind::Cone ||
                             ref.surfKind == AnalyticSurfaceKind::Revolution ||
                             ref.curveKind == AnalyticCurveKind::Circle ||
                             ref.curveKind == AnalyticCurveKind::Ellipse);
    anchor.radius = ref.radius;

    const BrepBody* brep = findComponentBrep(comp, ref.bodyFeatureTag);
    if (!brep || brep->isNull()) {
        return anchor;
    }

    if (ref.kind == SubshapeKind::Face && brep->faceCount() > 0) {
        int fIdx = brep->resolveFaceRef(ref);
        if (fIdx < 1 || fIdx > brep->faceCount()) {
            if (ref.transientIndex >= 1 && ref.transientIndex <= brep->faceCount()) {
                fIdx = ref.transientIndex;
            }
        }
        if (fIdx >= 1 && fIdx <= brep->faceCount()) {
            const FaceInspectionInfo fi = brep->inspectFace(fIdx);
            anchor.radius = fi.radius;
            if (fi.kind == AnalyticSurfaceKind::Cylinder ||
                fi.kind == AnalyticSurfaceKind::Cone ||
                fi.kind == AnalyticSurfaceKind::Revolution) {
                const Vec3 axis = fi.localFrame.zAxis.lengthSq() > 0.25
                                      ? fi.localFrame.zAxis.normalized()
                                      : anchor.localDir;
                const double axialProj = (fi.centroid - fi.localFrame.origin).dot(axis);
                anchor.localPoint = fi.localFrame.origin + axis * axialProj;
                anchor.localDir = axis;
                anchor.isAxisGeometry = true;
            } else if (fi.kind == AnalyticSurfaceKind::Sphere || fi.kind == AnalyticSurfaceKind::Torus) {
                anchor.localPoint = fi.localFrame.origin;
                anchor.localDir = fi.localFrame.zAxis.lengthSq() > 0.25
                                      ? fi.localFrame.zAxis.normalized()
                                      : fi.outwardNormal.normalized();
                anchor.isAxisGeometry = (fi.kind == AnalyticSurfaceKind::Torus);
            } else {
                anchor.localPoint = fi.centroid;
                anchor.localDir = fi.outwardNormal.normalized();
                anchor.isAxisGeometry = false;
            }
        }
    } else if (ref.kind == SubshapeKind::Edge && brep->edgeCount() > 0) {
        int eIdx = brep->resolveEdgeRef(ref);
        if (eIdx < 1 || eIdx > brep->edgeCount()) {
            if (ref.transientIndex >= 1 && ref.transientIndex <= brep->edgeCount()) {
                eIdx = ref.transientIndex;
            }
        }
        if (eIdx >= 1 && eIdx <= brep->edgeCount()) {
            const EdgeInspectionInfo ei = brep->inspectEdge(eIdx);
            anchor.radius = ei.radius;
            if (ei.kind == AnalyticCurveKind::Circle || ei.kind == AnalyticCurveKind::Ellipse) {
                anchor.localPoint = ei.centerPt;
                anchor.localDir = ei.axisDir.normalized();
                anchor.isAxisGeometry = true;
            } else {
                anchor.localPoint = ei.midPt;
                const Vec3 chord = ei.endPt - ei.startPt;
                anchor.localDir = chord.lengthSq() > 1e-12 ? chord.normalized() : ei.midTangent.normalized();
                anchor.isAxisGeometry = true;
            }
        }
    } else if (ref.kind == SubshapeKind::Vertex && brep->vertexCount() > 0) {
        int vIdx = brep->resolveVertexRef(ref);
        if (vIdx >= 1 && vIdx <= brep->vertexCount()) {
            anchor.localPoint = brep->vertexPoint(vIdx);
        }
    }
    return anchor;
}

struct PreparedMate {
    std::size_t mateIndex = 0;
    int compAIdx = -1;
    int compBIdx = -1;
    ResolvedMateAnchor anchorA;
    ResolvedMateAnchor anchorB;
};

int residualDimensionForMate(const AssemblyMate& m) noexcept {
    switch (m.kind) {
    case AssemblyMateKind::Fix: return 0;
    case AssemblyMateKind::Touch: return 4;        // 3 normal + 1 coplanar
    case AssemblyMateKind::Align: return 6;        // 3 normal/axis + up to 3 collinear/coplanar
    case AssemblyMateKind::Concentric: return 6;   // 3 axis + 3 perpendicular offset
    case AssemblyMateKind::Distance: return 4;     // 3 normal + 1 signed distance
    case AssemblyMateKind::Parallel: return 3;     // 3 normal/axis alignment
    case AssemblyMateKind::Perpendicular: return 1;// nA . nB = 0
    case AssemblyMateKind::Angle: return 1;        // nA . nB - cos(theta) = 0
    case AssemblyMateKind::Center: return 3;       // pB - pA = 0
    }
    return 0;
}

// Appends weighted residuals for LM and returns unweighted geometric max residual error
double appendMateResiduals(
    const AssemblyMate& mate,
    const PreparedMate& pm,
    const std::vector<RigidTransform>& xfs,
    std::vector<double>* outResiduals) {
    if (mate.kind == AssemblyMateKind::Fix || pm.compAIdx < 0) {
        return 0.0;
    }
    if (pm.compBIdx < 0) {
        return 0.0;
    }

    constexpr double kAngWeight = 45.0; // Balances radians (~1) with millimeters (~45 mm)

    const RigidTransform& xfA = xfs[static_cast<std::size_t>(pm.compAIdx)];
    const RigidTransform& xfB = xfs[static_cast<std::size_t>(pm.compBIdx)];

    const Vec3 pA = xfA.applyPoint(pm.anchorA.localPoint);
    const Vec3 nA = xfA.applyVector(pm.anchorA.localDir).normalized();
    const Vec3 pB = xfB.applyPoint(pm.anchorB.localPoint);
    const Vec3 nB = xfB.applyVector(pm.anchorB.localDir).normalized();
    const Vec3 dp = pB - pA;

    switch (mate.kind) {
    case AssemblyMateKind::Fix:
        return 0.0;

    case AssemblyMateKind::Touch: {
        // Opposing normals nA + nB = 0 (or codirectional if flipAlignment) & coplanar (pB - pA).nA = 0
        const Vec3 nSum = mate.flipAlignment ? (nB - nA) : (nA + nB);
        const double planeErr = dp.dot(nA);
        if (outResiduals) {
            outResiduals->push_back(kAngWeight * nSum.x);
            outResiduals->push_back(kAngWeight * nSum.y);
            outResiduals->push_back(kAngWeight * nSum.z);
            outResiduals->push_back(planeErr);
        }
        return std::max(nSum.length(), std::abs(planeErr));
    }

    case AssemblyMateKind::Align: {
        // Codirectional normals/axes (or flipped if flipAlignment)
        const double s = mate.flipAlignment ? -1.0 : 1.0;
        const Vec3 nDiff = nB - nA * s;
        if (pm.anchorA.isAxisGeometry && pm.anchorB.isAxisGeometry) {
            const Vec3 perp = dp.cross(nA);
            if (outResiduals) {
                outResiduals->push_back(kAngWeight * nDiff.x);
                outResiduals->push_back(kAngWeight * nDiff.y);
                outResiduals->push_back(kAngWeight * nDiff.z);
                outResiduals->push_back(perp.x);
                outResiduals->push_back(perp.y);
                outResiduals->push_back(perp.z);
            }
            return std::max(nDiff.length(), perp.length());
        } else {
            const double planeErr = dp.dot(nA);
            if (outResiduals) {
                outResiduals->push_back(kAngWeight * nDiff.x);
                outResiduals->push_back(kAngWeight * nDiff.y);
                outResiduals->push_back(kAngWeight * nDiff.z);
                outResiduals->push_back(planeErr);
                outResiduals->push_back(0.0);
                outResiduals->push_back(0.0);
            }
            return std::max(nDiff.length(), std::abs(planeErr));
        }
    }

    case AssemblyMateKind::Concentric: {
        // Axis cross product = 0 (enforced smoothly via nearest axis sense) & perpendicular center offset = 0
        const double s = mate.flipAlignment ? -1.0 : (nA.dot(nB) >= 0.0 ? 1.0 : -1.0);
        const Vec3 axisDiff = nB - nA * s;
        const Vec3 axisCross = nA.cross(nB);
        const Vec3 perpOffset = dp - nA * dp.dot(nA);
        if (outResiduals) {
            outResiduals->push_back(kAngWeight * axisDiff.x);
            outResiduals->push_back(kAngWeight * axisDiff.y);
            outResiduals->push_back(kAngWeight * axisDiff.z);
            outResiduals->push_back(perpOffset.x);
            outResiduals->push_back(perpOffset.y);
            outResiduals->push_back(perpOffset.z);
        }
        return std::max(axisCross.length(), perpOffset.length());
    }

    case AssemblyMateKind::Distance: {
        // Opposing planar normals (unless flipAlignment) + signed distance (pB - pA).nA - dist = 0
        const Vec3 nTarget = mate.flipAlignment ? nA : -nA;
        const Vec3 nDiff = nB - nTarget;
        const double targetDist = mate.flipAlignment ? -mate.valueMmOrDeg : mate.valueMmOrDeg;
        const double distErr = dp.dot(nA) - targetDist;
        if (outResiduals) {
            outResiduals->push_back(kAngWeight * nDiff.x);
            outResiduals->push_back(kAngWeight * nDiff.y);
            outResiduals->push_back(kAngWeight * nDiff.z);
            outResiduals->push_back(distErr);
        }
        return std::max(nDiff.length(), std::abs(distErr));
    }

    case AssemblyMateKind::Parallel: {
        const double s = mate.flipAlignment ? -1.0 : (nA.dot(nB) >= 0.0 ? 1.0 : -1.0);
        const Vec3 nDiff = nB - nA * s;
        if (outResiduals) {
            outResiduals->push_back(kAngWeight * nDiff.x);
            outResiduals->push_back(kAngWeight * nDiff.y);
            outResiduals->push_back(kAngWeight * nDiff.z);
        }
        return nA.cross(nB).length();
    }

    case AssemblyMateKind::Perpendicular: {
        const double dotErr = nA.dot(nB);
        if (outResiduals) {
            outResiduals->push_back(kAngWeight * dotErr);
        }
        return std::abs(dotErr);
    }

    case AssemblyMateKind::Angle: {
        const double thetaRad = mate.valueMmOrDeg * (kPi / 180.0);
        const double cosTarget = mate.flipAlignment ? -std::cos(thetaRad) : std::cos(thetaRad);
        const double angErr = nA.dot(nB) - cosTarget;
        if (outResiduals) {
            outResiduals->push_back(kAngWeight * angErr);
        }
        return std::abs(angErr);
    }

    case AssemblyMateKind::Center: {
        if (outResiduals) {
            outResiduals->push_back(dp.x);
            outResiduals->push_back(dp.y);
            outResiduals->push_back(dp.z);
        }
        return dp.length();
    }
    }
    return 0.0;
}

nlohmann::json topoRefToJson(const TopoRef& r) {
    return {
        {"bodyFeatureTag", r.bodyFeatureTag},
        {"kind", static_cast<int>(r.kind)},
        {"transientIndex", r.transientIndex},
        {"surfKind", static_cast<int>(r.surfKind)},
        {"curveKind", static_cast<int>(r.curveKind)},
        {"centroid", {r.centroid.x, r.centroid.y, r.centroid.z}},
        {"direction", {r.direction.x, r.direction.y, r.direction.z}},
        {"characteristicSize", r.characteristicSize},
        {"radius", r.radius},
    };
}

TopoRef topoRefFromJson(const nlohmann::json& j) {
    TopoRef r;
    if (!j.is_object()) {
        return r;
    }
    r.bodyFeatureTag = j.value("bodyFeatureTag", kNullTag);
    r.kind = static_cast<SubshapeKind>(j.value("kind", static_cast<int>(SubshapeKind::Face)));
    r.transientIndex = j.value("transientIndex", 1);
    r.surfKind = static_cast<AnalyticSurfaceKind>(j.value("surfKind", static_cast<int>(AnalyticSurfaceKind::Other)));
    r.curveKind = static_cast<AnalyticCurveKind>(j.value("curveKind", static_cast<int>(AnalyticCurveKind::Other)));
    if (j.contains("centroid") && j["centroid"].is_array() && j["centroid"].size() == 3) {
        r.centroid = {j["centroid"][0].get<double>(), j["centroid"][1].get<double>(), j["centroid"][2].get<double>()};
    }
    if (j.contains("direction") && j["direction"].is_array() && j["direction"].size() == 3) {
        r.direction = {
            j["direction"][0].get<double>(),
            j["direction"][1].get<double>(),
            j["direction"][2].get<double>(),
        };
    }
    r.characteristicSize = j.value("characteristicSize", 0.0);
    r.radius = j.value("radius", 0.0);
    return r;
}

TopoDS_Shape makeRevolvedPolygonZ(const std::vector<Vec2>& rzLoop) {
    BRepBuilderAPI_MakePolygon poly;
    for (const Vec2& pt : rzLoop) {
        poly.Add(gp_Pnt(pt.x, 0.0, pt.y));
    }
    poly.Close();
    TopoDS_Face profileFace = BRepBuilderAPI_MakeFace(poly.Wire(), true);
    const gp_Ax1 zAxis(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
    BRepPrimAPI_MakeRevol rev(profileFace, zAxis, 2.0 * kPi, true);
    rev.Build();
    return rev.Shape();
}

TopoDS_Shape makeHexPrismZ(double acrossFlatsMm, double zBottom, double heightMm) {
    const double circumR = acrossFlatsMm / std::sqrt(3.0);
    BRepBuilderAPI_MakePolygon hexPoly;
    for (int i = 0; i < 6; ++i) {
        const double ang = static_cast<double>(i) * (kPi / 3.0);
        hexPoly.Add(gp_Pnt(circumR * std::cos(ang), circumR * std::sin(ang), zBottom));
    }
    hexPoly.Close();
    TopoDS_Face hexFace = BRepBuilderAPI_MakeFace(hexPoly.Wire(), true);
    BRepPrimAPI_MakePrism prism(hexFace, gp_Vec(0.0, 0.0, heightMm), true);
    prism.Build();
    return prism.Shape();
}

TopoDS_Shape unwrapSingleSolidIfPossible(const TopoDS_Shape& s) {
    if (s.IsNull() || s.ShapeType() == TopAbs_SOLID) {
        return s;
    }
    int count = 0;
    TopoDS_Solid single;
    for (TopExp_Explorer exp(s, TopAbs_SOLID); exp.More(); exp.Next()) {
        single = TopoDS::Solid(exp.Current());
        ++count;
    }
    return (count == 1) ? TopoDS_Shape(single) : s;
}

bool containsFastenerKeyword(const std::string& text) {
    static const std::array<const char*, 14> kKeys = {
        "GB5783", "GB70", "GB6170", "GB97", "GB119", "GB276",
        "Bolt", "Screw", "Nut", "Washer", "Pin", "螺栓", "螺钉", "销",
    };
    for (const char* k : kKeys) {
        if (text.find(k) != std::string::npos) {
            return true;
        }
    }
    return false;
}

} // namespace

// ============================================================================
// AssemblyDocument Implementation
// ============================================================================

AssemblyDocument::AssemblyDocument() = default;

AssemblyDocument::AssemblyDocument(std::string name)
    : name_(name.empty() ? "assembly1" : std::move(name)) {}

SafeTag AssemblyDocument::addComponent(
    std::shared_ptr<PartDocument> part,
    const std::string& instanceName,
    const RigidTransform& initialXf) {
    if (!part) {
        return kNullTag;
    }
    const SafeTag tag = nextTag_++;

    std::string finalName = instanceName;
    if (finalName.empty()) {
        const std::string base = part->partName().empty() ? "component" : part->partName();
        int samePrefixCount = 1;
        for (const auto& c : components_) {
            if (c.part && c.part->partName() == part->partName()) {
                ++samePrefixCount;
            }
        }
        finalName = base + "_" + std::to_string(samePrefixCount);
    }

    AssemblyComponent comp;
    comp.instanceTag = tag;
    comp.instanceName = std::move(finalName);
    comp.part = std::move(part);
    comp.transform = orthonormalizeTransform(initialXf);
    components_.push_back(std::move(comp));
    return tag;
}

bool AssemblyDocument::removeComponent(SafeTag instanceTag) {
    const auto it = std::find_if(
        components_.begin(),
        components_.end(),
        [instanceTag](const AssemblyComponent& c) { return c.instanceTag == instanceTag; });
    if (it == components_.end()) {
        return false;
    }
    components_.erase(it);
    mates_.erase(
        std::remove_if(
            mates_.begin(),
            mates_.end(),
            [instanceTag](const AssemblyMate& m) {
                return m.compATag == instanceTag || m.compBTag == instanceTag;
            }),
        mates_.end());
    return true;
}

AssemblyComponent* AssemblyDocument::findComponent(SafeTag instanceTag) {
    for (auto& comp : components_) {
        if (comp.instanceTag == instanceTag) {
            return &comp;
        }
    }
    return nullptr;
}

const AssemblyComponent* AssemblyDocument::findComponent(SafeTag instanceTag) const {
    for (const auto& comp : components_) {
        if (comp.instanceTag == instanceTag) {
            return &comp;
        }
    }
    return nullptr;
}

SafeTag AssemblyDocument::addMate(AssemblyMate mate, bool solveNow) {
    if (mate.mateTag == kNullTag) {
        mate.mateTag = nextTag_++;
    } else if (mate.mateTag >= nextTag_) {
        nextTag_ = mate.mateTag + 1;
    }
    if (mate.name.empty()) {
        mate.name = defaultMateNameZh(mate.kind);
    }
    const SafeTag assignedTag = mate.mateTag;
    mates_.push_back(std::move(mate));
    if (solveNow) {
        solveMates();
    }
    return assignedTag;
}

bool AssemblyDocument::removeMate(SafeTag mateTag, bool solveNow) {
    const auto it = std::find_if(
        mates_.begin(),
        mates_.end(),
        [mateTag](const AssemblyMate& m) { return m.mateTag == mateTag; });
    if (it == mates_.end()) {
        return false;
    }
    mates_.erase(it);
    if (solveNow) {
        solveMates();
    }
    return true;
}

RigidTransform AssemblyDocument::effectiveTransform(const AssemblyComponent& comp) const noexcept {
    RigidTransform xf = comp.transform;
    if (explodedActive_) {
        xf.trans = xf.trans + comp.explosionOffset;
    }
    return xf;
}

void AssemblyDocument::clearExplosion() {
    for (auto& comp : components_) {
        comp.explosionOffset = {0.0, 0.0, 0.0};
    }
    explodedActive_ = false;
}

AssemblySolveReport AssemblyDocument::solveMates() {
    AssemblySolveReport report;
    if (components_.empty() || mates_.empty()) {
        report.converged = true;
        report.statusTextZh = "装配体无活动约束，全部自由度保持当前位姿。";
        return report;
    }

    std::unordered_map<SafeTag, int> tagToCompIdx;
    for (std::size_t i = 0; i < components_.size(); ++i) {
        tagToCompIdx[components_[i].instanceTag] = static_cast<int>(i);
    }

    // Identify fixed/grounded components: first component (when none explicitly fixed),
    // any component with fixed == true, or any component referenced by an active Fix mate.
    std::vector<bool> compFixed(components_.size(), false);
    bool anyExplicitlyFixed = false;
    for (std::size_t i = 0; i < components_.size(); ++i) {
        if (components_[i].fixed) {
            compFixed[i] = true;
            anyExplicitlyFixed = true;
        }
    }
    for (auto& mate : mates_) {
        if (mate.suppressed) {
            continue;
        }
        if (mate.kind == AssemblyMateKind::Fix) {
            const auto itA = tagToCompIdx.find(mate.compATag);
            if (itA != tagToCompIdx.end()) {
                compFixed[static_cast<std::size_t>(itA->second)] = true;
                anyExplicitlyFixed = true;
            }
            mate.satisfied = true;
            mate.residualError = 0.0;
        }
    }
    if (!anyExplicitlyFixed && !compFixed.empty()) {
        compFixed[0] = true;
    }

    // Map movable components to 6-DOF blocks [tx, ty, tz, rx, ry, rz]
    std::vector<int> movableCompIndices;
    std::vector<int> compToMovableSlot(components_.size(), -1);
    for (std::size_t i = 0; i < components_.size(); ++i) {
        if (!compFixed[i]) {
            compToMovableSlot[i] = static_cast<int>(movableCompIndices.size());
            movableCompIndices.push_back(static_cast<int>(i));
        }
    }

    // Compute local pivot centroids for numerically well-conditioned rotations
    std::vector<Vec3> localCentroids(components_.size(), Vec3{0.0, 0.0, 0.0});
    for (std::size_t i = 0; i < components_.size(); ++i) {
        if (const BrepBody* b = findComponentBrep(components_[i])) {
            const BoundingBox3D box = b->boundingBox();
            if (box.valid()) {
                localCentroids[i] = box.center();
            }
        }
    }

    // Resolve part-local anchors for all active non-Fix mates
    std::vector<PreparedMate> activeMates;
    int totalResidualDim = 0;
    for (std::size_t mIdx = 0; mIdx < mates_.size(); ++mIdx) {
        AssemblyMate& mate = mates_[mIdx];
        if (mate.suppressed || mate.kind == AssemblyMateKind::Fix) {
            continue;
        }
        const auto itA = tagToCompIdx.find(mate.compATag);
        const auto itB = tagToCompIdx.find(mate.compBTag);
        if (itA == tagToCompIdx.end() || itB == tagToCompIdx.end() || itA->second == itB->second) {
            mate.satisfied = false;
            mate.residualError = 1.0;
            continue;
        }

        PreparedMate pm;
        pm.mateIndex = mIdx;
        pm.compAIdx = itA->second;
        pm.compBIdx = itB->second;
        pm.anchorA = resolveLocalAnchor(components_[static_cast<std::size_t>(pm.compAIdx)], mate.refA);
        pm.anchorB = resolveLocalAnchor(components_[static_cast<std::size_t>(pm.compBIdx)], mate.refB);
        totalResidualDim += residualDimensionForMate(mate);
        activeMates.push_back(pm);
    }

    std::vector<RigidTransform> curXfs(components_.size());
    for (std::size_t i = 0; i < components_.size(); ++i) {
        curXfs[i] = orthonormalizeTransform(components_[i].transform);
    }

    // Escape exact 180-deg / collinear antipodal stationary points (where nA x nB == 0
    // causes rotational gradient to vanish before LM starts)
    if (!movableCompIndices.empty()) {
        for (const PreparedMate& pm : activeMates) {
            const AssemblyMate& mate = mates_[pm.mateIndex];
            const Vec3 nA = curXfs[static_cast<std::size_t>(pm.compAIdx)].applyVector(pm.anchorA.localDir).normalized();
            const Vec3 nB = curXfs[static_cast<std::size_t>(pm.compBIdx)].applyVector(pm.anchorB.localDir).normalized();
            const double crossLen = nA.cross(nB).length();
            if (crossLen < 1e-4) {
                const double initErr = appendMateResiduals(mate, pm, curXfs, nullptr);
                if (initErr > 1e-2) {
                    const int movIdx = !compFixed[static_cast<std::size_t>(pm.compBIdx)]
                                           ? pm.compBIdx
                                           : (!compFixed[static_cast<std::size_t>(pm.compAIdx)] ? pm.compAIdx : -1);
                    if (movIdx >= 0) {
                        const Vec3 pivot = curXfs[static_cast<std::size_t>(movIdx)]
                                               .applyPoint(localCentroids[static_cast<std::size_t>(movIdx)]);
                        const Vec3 nudgeAxis = perpendicularUnit(nB);
                        const RigidTransform nudge = RigidTransform::axisAngle(pivot, nudgeAxis, 0.12);
                        curXfs[static_cast<std::size_t>(movIdx)] =
                            orthonormalizeTransform(nudge.compose(curXfs[static_cast<std::size_t>(movIdx)]));
                    }
                }
            }
        }
    }

    const int numVars = static_cast<int>(movableCompIndices.size()) * 6;

    auto applyDeltaState = [&](const std::vector<RigidTransform>& baseXfs,
                               const Eigen::VectorXd& delta) -> std::vector<RigidTransform> {
        std::vector<RigidTransform> out = baseXfs;
        for (std::size_t m = 0; m < movableCompIndices.size(); ++m) {
            const int compIdx = movableCompIndices[m];
            const Eigen::Index base = static_cast<Eigen::Index>(m * 6);
            const Vec3 trans{delta(base + 0), delta(base + 1), delta(base + 2)};
            const Vec3 rotVec{delta(base + 3), delta(base + 4), delta(base + 5)};
            const double angle = rotVec.length();

            const Vec3 pivot = baseXfs[static_cast<std::size_t>(compIdx)]
                                   .applyPoint(localCentroids[static_cast<std::size_t>(compIdx)]);
            const RigidTransform rotXf =
                (angle > 1e-14) ? RigidTransform::axisAngle(pivot, rotVec / angle, angle)
                                : RigidTransform::identity();
            const RigidTransform stepXf = RigidTransform::translation(trans).compose(rotXf);
            out[static_cast<std::size_t>(compIdx)] =
                orthonormalizeTransform(stepXf.compose(baseXfs[static_cast<std::size_t>(compIdx)]));
        }
        return out;
    };

    auto evalResidualVec = [&](const std::vector<RigidTransform>& xfs) -> Eigen::VectorXd {
        std::vector<double> rStd;
        rStd.reserve(static_cast<std::size_t>(totalResidualDim));
        for (const PreparedMate& pm : activeMates) {
            appendMateResiduals(mates_[pm.mateIndex], pm, xfs, &rStd);
        }
        Eigen::VectorXd r(static_cast<Eigen::Index>(rStd.size()));
        for (std::size_t i = 0; i < rStd.size(); ++i) {
            r(static_cast<Eigen::Index>(i)) = rStd[i];
        }
        return r;
    };

    // Damped Levenberg-Marquardt loop on SE(3)^N
    int iterUsed = 0;
    if (numVars > 0 && totalResidualDim > 0) {
        constexpr int kMaxIters = 80;
        constexpr double kFdEps = 1e-7;
        double lambda = 1e-3;

        Eigen::VectorXd r = evalResidualVec(curXfs);
        double cost = 0.5 * r.squaredNorm();

        for (int iter = 0; iter < kMaxIters; ++iter) {
            if (r.lpNorm<Eigen::Infinity>() < 1e-8) {
                break;
            }
            iterUsed = iter + 1;

            Eigen::MatrixXd J(r.size(), numVars);
            Eigen::VectorXd pert = Eigen::VectorXd::Zero(numVars);
            for (int col = 0; col < numVars; ++col) {
                pert(col) = kFdEps;
                const Eigen::VectorXd rPlus = evalResidualVec(applyDeltaState(curXfs, pert));
                pert(col) = -kFdEps;
                const Eigen::VectorXd rMinus = evalResidualVec(applyDeltaState(curXfs, pert));
                pert(col) = 0.0;
                J.col(col) = (rPlus - rMinus) / (2.0 * kFdEps);
            }

            const Eigen::MatrixXd JtJ = J.transpose() * J;
            const Eigen::VectorXd g = J.transpose() * r;
            if (g.lpNorm<Eigen::Infinity>() < 1e-10) {
                break;
            }

            bool accepted = false;
            for (int subTrial = 0; subTrial < 10; ++subTrial) {
                Eigen::MatrixXd H = JtJ;
                H.diagonal().array() += lambda;

                Eigen::LDLT<Eigen::MatrixXd> ldlt(H);
                Eigen::VectorXd dx = (ldlt.info() == Eigen::Success)
                                         ? ldlt.solve(-g).eval()
                                         : H.colPivHouseholderQr().solve(-g).eval();

                // Clamp per-iteration step for global stability
                for (std::size_t m = 0; m < movableCompIndices.size(); ++m) {
                    const Eigen::Index b = static_cast<Eigen::Index>(m * 6);
                    const double tNorm = dx.segment<3>(b).norm();
                    if (tNorm > 120.0) {
                        dx.segment<3>(b) *= (120.0 / tNorm);
                    }
                    const double rNorm = dx.segment<3>(b + 3).norm();
                    if (rNorm > 0.65) {
                        dx.segment<3>(b + 3) *= (0.65 / rNorm);
                    }
                }

                std::vector<RigidTransform> candXfs = applyDeltaState(curXfs, dx);
                Eigen::VectorXd rCand = evalResidualVec(candXfs);
                const double costCand = 0.5 * rCand.squaredNorm();

                if (costCand < cost) {
                    curXfs = std::move(candXfs);
                    r = std::move(rCand);
                    cost = costCand;
                    lambda = std::max(1e-11, lambda * 0.3);
                    accepted = true;
                    if (dx.norm() < 1e-10) {
                        iter = kMaxIters;
                    }
                    break;
                }
                lambda = std::min(1e8, lambda * 4.0);
            }

            if (!accepted) {
                break;
            }
        }
    }

    for (std::size_t i = 0; i < components_.size(); ++i) {
        components_[i].transform = curXfs[i];
    }

    // Evaluate final per-mate satisfaction & report metrics
    double maxRes = 0.0;
    int unsatisfied = 0;
    int activeCount = 0;
    for (const auto& m : mates_) {
        if (!m.suppressed && m.kind == AssemblyMateKind::Fix) {
            ++activeCount;
        }
    }
    for (const PreparedMate& pm : activeMates) {
        ++activeCount;
        AssemblyMate& mate = mates_[pm.mateIndex];
        mate.residualError = appendMateResiduals(mate, pm, curXfs, nullptr);
        mate.satisfied = (mate.residualError <= 1e-3);
        maxRes = std::max(maxRes, mate.residualError);
        if (!mate.satisfied) {
            ++unsatisfied;
        }
    }
    for (const auto& mate : mates_) {
        if (!mate.suppressed && !mate.satisfied &&
            std::find_if(activeMates.begin(), activeMates.end(), [&](const PreparedMate& pm) {
                return pm.mateIndex == static_cast<std::size_t>(&mate - mates_.data());
            }) == activeMates.end()) {
            ++activeCount;
            ++unsatisfied;
            maxRes = std::max(maxRes, mate.residualError);
        }
    }

    report.iterations = iterUsed;
    report.maxResidual = maxRes;
    report.unsatisfiedCount = unsatisfied;
    report.converged = (unsatisfied == 0);

    std::ostringstream status;
    if (report.converged) {
        status << "装配约束求解成功：共 " << activeCount << " 项约束已全部满足（LM 迭代 "
               << report.iterations << " 次，最大残差 " << std::scientific << std::setprecision(2)
               << report.maxResidual << "）";
    } else {
        status << "装配约束存在冲突：" << report.unsatisfiedCount << " / " << activeCount
               << " 项约束未满足（最大残差 " << std::fixed << std::setprecision(3)
               << report.maxResidual << "）";
    }
    report.statusTextZh = status.str();
    return report;
}

void AssemblyDocument::autoComputeRadialAxialExplosion(double explosionFactor) {
    if (components_.empty()) {
        explodedActive_ = true;
        return;
    }

    const double factor = std::max(0.1, explosionFactor);
    std::vector<Vec3> worldCenters(components_.size());
    std::vector<double> compDiags(components_.size(), 20.0);
    BoundingBox3D assyBox;

    for (std::size_t i = 0; i < components_.size(); ++i) {
        const AssemblyComponent& comp = components_[i];
        if (const BrepBody* b = findComponentBrep(comp)) {
            const BoundingBox3D wb = b->transformed(comp.transform).boundingBox();
            if (wb.valid()) {
                worldCenters[i] = wb.center();
                compDiags[i] = std::max(8.0, wb.diagonal());
                assyBox.expand(wb);
                continue;
            }
        }
        worldCenters[i] = comp.transform.trans;
        assyBox.expand(worldCenters[i]);
    }

    const Vec3 assyCentroid = assyBox.center();
    const double assyDiag = std::max(40.0, assyBox.diagonal());

    for (std::size_t i = 0; i < components_.size(); ++i) {
        AssemblyComponent& comp = components_[i];
        if (comp.fixed || (i == 0 && components_.size() > 1)) {
            comp.explosionOffset = {0.0, 0.0, 0.0};
            continue;
        }

        // Detect fasteners / pins / shafts via naming or dominant cylindrical surface area
        bool isAxialPart = containsFastenerKeyword(comp.instanceName) ||
                           (comp.part && containsFastenerKeyword(comp.part->partName()));
        Vec3 bestCylAxisLocal{0.0, 0.0, 1.0};
        double maxCylArea = 0.0;
        double totalArea = 0.0;

        if (const BrepBody* brep = findComponentBrep(comp)) {
            const int nf = brep->faceCount();
            for (int f = 1; f <= nf; ++f) {
                const FaceInspectionInfo fi = brep->inspectFace(f);
                totalArea += fi.areaMm2;
                if (fi.kind == AnalyticSurfaceKind::Cylinder && fi.areaMm2 > maxCylArea) {
                    maxCylArea = fi.areaMm2;
                    bestCylAxisLocal = fi.localFrame.zAxis.normalized();
                }
            }
            if (totalArea > 1e-6 && (maxCylArea / totalArea) > 0.38) {
                isAxialPart = true;
            }
        }

        const Vec3 deltaFromCenter = worldCenters[i] - assyCentroid;

        if (isAxialPart) {
            Vec3 worldAxis = comp.transform.applyVector(bestCylAxisLocal).normalized();
            if (deltaFromCenter.lengthSq() > 1e-4 && deltaFromCenter.dot(worldAxis) < 0.0) {
                worldAxis = -worldAxis;
            }
            const double axialPush = std::max(compDiags[i] * 1.15, assyDiag * 0.25) * factor;
            const Vec3 radialNudge = (deltaFromCenter - worldAxis * deltaFromCenter.dot(worldAxis)) *
                                     (0.25 * std::max(0.0, factor - 1.0));
            comp.explosionOffset = worldAxis * axialPush + radialNudge;
        } else {
            Vec3 radialDir = deltaFromCenter;
            double baseDist = radialDir.length();
            if (baseDist < 1e-3) {
                const double ang = static_cast<double>(i) * (2.0 * kPi / std::max<std::size_t>(1, components_.size()));
                radialDir = Vec3{std::cos(ang), std::sin(ang), 0.35}.normalized();
                baseDist = assyDiag * 0.35;
            } else {
                radialDir = radialDir / baseDist;
            }
            const double travel = std::max(baseDist * std::max(0.25, factor - 0.6), compDiags[i] * 0.55 * factor);
            comp.explosionOffset = radialDir * travel;
        }
    }

    explodedActive_ = true;
}

std::vector<InterferencePair> AssemblyDocument::runInterferenceCheck() const {
    struct TransformedCompBody {
        SafeTag tag = kNullTag;
        std::string name;
        BrepBody worldBody;
        BoundingBox3D worldBox;
    };

    std::vector<TransformedCompBody> entries;
    entries.reserve(components_.size());

    for (const auto& comp : components_) {
        if (!comp.visible || !comp.part) {
            continue;
        }
        const BrepBody* srcBrep = findComponentBrep(comp);
        if (!srcBrep || srcBrep->isNull()) {
            continue;
        }
        TransformedCompBody entry;
        entry.tag = comp.instanceTag;
        entry.name = comp.instanceName;
        entry.worldBody = srcBrep->transformed(effectiveTransform(comp));
        entry.worldBox = entry.worldBody.boundingBox();
        if (entry.worldBox.valid()) {
            entries.push_back(std::move(entry));
        }
    }

    auto boxesOverlap = [](const BoundingBox3D& a, const BoundingBox3D& b) noexcept -> bool {
        constexpr double kBroadphasePad = 0.02;
        return (a.minPt.x <= b.maxPt.x + kBroadphasePad && a.maxPt.x >= b.minPt.x - kBroadphasePad) &&
               (a.minPt.y <= b.maxPt.y + kBroadphasePad && a.maxPt.y >= b.minPt.y - kBroadphasePad) &&
               (a.minPt.z <= b.maxPt.z + kBroadphasePad && a.maxPt.z >= b.minPt.z - kBroadphasePad);
    };

    std::vector<InterferencePair> interferences;
    for (std::size_t i = 0; i < entries.size(); ++i) {
        for (std::size_t j = i + 1; j < entries.size(); ++j) {
            if (!boxesOverlap(entries[i].worldBox, entries[j].worldBox)) {
                continue;
            }
            InterferencePair pair = AnalysisOps::checkInterference(
                entries[i].tag,
                entries[i].name,
                entries[i].worldBody,
                entries[j].tag,
                entries[j].name,
                entries[j].worldBody);
            if (pair.interferes) {
                interferences.push_back(std::move(pair));
            }
        }
    }
    return interferences;
}

std::string AssemblyDocument::serializeToJsonString() const {
    nlohmann::json root;
    root["schema"] = "ugnx.assembly.v2";
    root["name"] = name_;
    root["nextTag"] = nextTag_;
    root["explodedActive"] = explodedActive_;

    nlohmann::json compsJson = nlohmann::json::array();
    for (const auto& comp : components_) {
        nlohmann::json cj;
        cj["instanceTag"] = comp.instanceTag;
        cj["instanceName"] = comp.instanceName;
        cj["rot"] = comp.transform.rot;
        cj["trans"] = {comp.transform.trans.x, comp.transform.trans.y, comp.transform.trans.z};
        cj["overrideColor"] = {
            comp.overrideColor.r,
            comp.overrideColor.g,
            comp.overrideColor.b,
            comp.overrideColor.a,
        };
        cj["useOverrideColor"] = comp.useOverrideColor;
        cj["visible"] = comp.visible;
        cj["fixed"] = comp.fixed;
        cj["explosionOffset"] = {comp.explosionOffset.x, comp.explosionOffset.y, comp.explosionOffset.z};
        if (comp.part) {
            const std::string partStr = comp.part->serializeToJsonString();
            cj["partJson"] = partStr;
        }
        compsJson.push_back(std::move(cj));
    }
    root["components"] = std::move(compsJson);

    nlohmann::json matesJson = nlohmann::json::array();
    for (const auto& mate : mates_) {
        nlohmann::json mj;
        mj["mateTag"] = mate.mateTag;
        mj["kind"] = static_cast<int>(mate.kind);
        mj["name"] = mate.name;
        mj["compATag"] = mate.compATag;
        mj["refA"] = topoRefToJson(mate.refA);
        mj["compBTag"] = mate.compBTag;
        mj["refB"] = topoRefToJson(mate.refB);
        mj["valueMmOrDeg"] = mate.valueMmOrDeg;
        mj["flipAlignment"] = mate.flipAlignment;
        mj["suppressed"] = mate.suppressed;
        mj["satisfied"] = mate.satisfied;
        mj["residualError"] = mate.residualError;
        matesJson.push_back(std::move(mj));
    }
    root["mates"] = std::move(matesJson);

    return root.dump(2);
}

bool AssemblyDocument::deserializeFromJsonString(const std::string& jsonText, std::string* errorOut) {
    try {
        const nlohmann::json root = nlohmann::json::parse(jsonText);
        if (!root.is_object()) {
            if (errorOut) *errorOut = "Invalid assembly JSON root.";
            return false;
        }

        name_ = root.value("name", std::string("assembly1"));
        nextTag_ = root.value("nextTag", SafeTag{1000});
        explodedActive_ = root.value("explodedActive", false);
        components_.clear();
        mates_.clear();

        if (root.contains("components") && root["components"].is_array()) {
            for (const auto& cj : root["components"]) {
                AssemblyComponent comp;
                comp.instanceTag = cj.value("instanceTag", nextTag_++);
                nextTag_ = std::max(nextTag_, comp.instanceTag + 1);
                comp.instanceName = cj.value("instanceName", std::string("component"));

                if (cj.contains("rot") && cj["rot"].is_array() && cj["rot"].size() == 9) {
                    for (std::size_t k = 0; k < 9; ++k) {
                        comp.transform.rot[k] = cj["rot"][k].get<double>();
                    }
                }
                if (cj.contains("trans") && cj["trans"].is_array() && cj["trans"].size() == 3) {
                    comp.transform.trans = {
                        cj["trans"][0].get<double>(),
                        cj["trans"][1].get<double>(),
                        cj["trans"][2].get<double>(),
                    };
                }
                if (cj.contains("overrideColor") && cj["overrideColor"].is_array() && cj["overrideColor"].size() == 4) {
                    comp.overrideColor = {
                        cj["overrideColor"][0].get<float>(),
                        cj["overrideColor"][1].get<float>(),
                        cj["overrideColor"][2].get<float>(),
                        cj["overrideColor"][3].get<float>(),
                    };
                }
                comp.useOverrideColor = cj.value("useOverrideColor", false);
                comp.visible = cj.value("visible", true);
                comp.fixed = cj.value("fixed", false);
                if (cj.contains("explosionOffset") && cj["explosionOffset"].is_array() &&
                    cj["explosionOffset"].size() == 3) {
                    comp.explosionOffset = {
                        cj["explosionOffset"][0].get<double>(),
                        cj["explosionOffset"][1].get<double>(),
                        cj["explosionOffset"][2].get<double>(),
                    };
                }

                comp.part = std::make_shared<PartDocument>(comp.instanceName);
                if (cj.contains("partJson") && cj["partJson"].is_string()) {
                    std::string partErr;
                    if (!comp.part->deserializeFromJsonString(cj["partJson"].get<std::string>(), &partErr)) {
                        if (errorOut) *errorOut = "Nested part deserialize error: " + partErr;
                        return false;
                    }
                } else if (cj.contains("part") && cj["part"].is_object()) {
                    std::string partErr;
                    if (!comp.part->deserializeFromJsonString(cj["part"].dump(), &partErr)) {
                        if (errorOut) *errorOut = "Nested part deserialize error: " + partErr;
                        return false;
                    }
                }
                components_.push_back(std::move(comp));
            }
        }

        if (root.contains("mates") && root["mates"].is_array()) {
            for (const auto& mj : root["mates"]) {
                AssemblyMate mate;
                mate.mateTag = mj.value("mateTag", nextTag_++);
                nextTag_ = std::max(nextTag_, mate.mateTag + 1);
                mate.kind = static_cast<AssemblyMateKind>(
                    mj.value("kind", static_cast<int>(AssemblyMateKind::Touch)));
                mate.name = mj.value("name", defaultMateNameZh(mate.kind));
                mate.compATag = mj.value("compATag", kNullTag);
                if (mj.contains("refA")) {
                    mate.refA = topoRefFromJson(mj["refA"]);
                }
                mate.compBTag = mj.value("compBTag", kNullTag);
                if (mj.contains("refB")) {
                    mate.refB = topoRefFromJson(mj["refB"]);
                }
                mate.valueMmOrDeg = mj.value("valueMmOrDeg", 0.0);
                mate.flipAlignment = mj.value("flipAlignment", false);
                mate.suppressed = mj.value("suppressed", false);
                mate.satisfied = mj.value("satisfied", true);
                mate.residualError = mj.value("residualError", 0.0);
                mates_.push_back(std::move(mate));
            }
        }
        return true;
    } catch (const std::exception& e) {
        if (errorOut) {
            *errorOut = std::string("Assembly JSON parse exception: ") + e.what();
        }
        return false;
    }
}

// ============================================================================
// ReuseLibrary Implementation (GB/ISO Standard Parts & Involute Gears)
// ============================================================================

std::shared_ptr<PartDocument> ReuseLibrary::generateStandardPart(const StandardPartParams& params) {
    std::string partName;
    std::string matId = "steel_40cr";
    std::string featureTitle;
    TopoDS_Shape finalShape;

    nlohmann::json metaJson;
    metaJson["kind"] = static_cast<int>(params.kind);

    switch (params.kind) {
    case StandardPartKind::HexBolt_GB5783: {
        // GB/T 5783 Full-Thread Hex Head Bolt:
        // Hex head across-flats s = 1.6*d, head height k = 0.65*d with 30-deg top conical chamfer
        // + cylindrical shank of nominalDiaMm & lengthMm + 45-deg tip chamfer.
        const double d = std::max(2.0, params.nominalDiaMm);
        const double L = std::max(d * 1.2, params.lengthMm);
        const double s = 1.6 * d;
        const double k = 0.65 * d;
        const double rCircum = s / std::sqrt(3.0);
        const double rFlat = 0.5 * s;
        const double chamferDrop = (rCircum - rFlat) * std::tan(30.0 * kPi / 180.0);
        const double tipChamfer = std::min(0.12 * d, 0.25 * L);

        partName = "GB5783_M" + formatDoubleCompact(d) + "x" + formatDoubleCompact(L);
        featureTitle = "国标外六角螺栓 GB/T 5783";
        matId = "steel_40cr";

        // Hex head [0, k] intersected with 30-deg lathe chamfer envelope
        TopoDS_Shape rawHex = makeHexPrismZ(s, 0.0, k);
        const double rEnv = rCircum * 1.08;
        const double zSideTop = std::max(0.2 * k, k - (rEnv - rFlat) * std::tan(30.0 * kPi / 180.0));
        TopoDS_Shape headTurnEnv = makeRevolvedPolygonZ({
            {0.0, 0.0},
            {rEnv, 0.0},
            {rEnv, zSideTop},
            {rFlat * 0.96, k},
            {0.0, k},
        });
        BRepAlgoAPI_Common headCommon(rawHex, headTurnEnv);
        headCommon.Build();
        TopoDS_Shape headSolid = headCommon.IsDone() ? headCommon.Shape() : rawHex;
        (void)chamferDrop;

        // Cylindrical shank [-L, 0.1*k] with 45-deg end chamfer revolved cleanly
        const double rShank = 0.5 * d;
        const double rTip = std::max(0.2 * rShank, rShank - tipChamfer);
        TopoDS_Shape shankSolid = makeRevolvedPolygonZ({
            {0.0, -L},
            {rTip, -L},
            {rShank, -L + tipChamfer},
            {rShank, 0.15 * k},
            {0.0, 0.15 * k},
        });

        BRepAlgoAPI_Fuse fuse(headSolid, shankSolid);
        fuse.Build();
        finalShape = fuse.IsDone() ? unwrapSingleSolidIfPossible(fuse.Shape()) : headSolid;

        metaJson["nominalDiaMm"] = d;
        metaJson["lengthMm"] = L;
        break;
    }

    case StandardPartKind::SocketCapScrew_GB70: {
        // GB/T 70.1 Hexagon Socket Head Cap Screw:
        // Cylindrical head dk = 1.5*d, k = d, recessed hex Allen socket s = 0.75*d, + shank
        const double d = std::max(2.0, params.nominalDiaMm);
        const double L = std::max(d * 1.2, params.lengthMm);
        const double dk = 1.5 * d;
        const double k = d;
        const double sSocket = 0.75 * d;
        const double tSocket = 0.52 * d;
        const double headChamfer = 0.07 * d;
        const double tipChamfer = std::min(0.11 * d, 0.25 * L);

        partName = "GB70_M" + formatDoubleCompact(d) + "x" + formatDoubleCompact(L);
        featureTitle = "内六角圆柱头螺钉 GB/T 70.1";
        matId = "steel_40cr";

        const double rHead = 0.5 * dk;
        const double rShank = 0.5 * d;
        const double rTip = std::max(0.2 * rShank, rShank - tipChamfer);

        // Revolved body combining shank + cylindrical head with outer top & tip chamfers
        TopoDS_Shape bodyRev = makeRevolvedPolygonZ({
            {0.0, -L},
            {rTip, -L},
            {rShank, -L + tipChamfer},
            {rShank, 0.0},
            {rHead, 0.0},
            {rHead, k - headChamfer},
            {rHead - headChamfer, k},
            {0.0, k},
        });

        // Subtract recessed hexagonal Allen socket at top of head
        TopoDS_Shape hexSocketTool = makeHexPrismZ(sSocket, k - tSocket, tSocket + 0.5);
        BRepAlgoAPI_Cut cutSocket(bodyRev, hexSocketTool);
        cutSocket.Build();
        finalShape = cutSocket.IsDone() ? unwrapSingleSolidIfPossible(cutSocket.Shape()) : bodyRev;

        metaJson["nominalDiaMm"] = d;
        metaJson["lengthMm"] = L;
        break;
    }

    case StandardPartKind::HexNut_GB6170: {
        // GB/T 6170 Style-1 Hex Nut:
        // s = 1.6*d, m = 0.8*d, dual 30-deg washer-face chamfers + central bore & entry countersinks
        const double d = std::max(2.0, params.nominalDiaMm);
        const double s = 1.6 * d;
        const double m = 0.8 * d;
        const double rCircum = s / std::sqrt(3.0);
        const double rFlat = 0.5 * s;

        partName = "GB6170_M" + formatDoubleCompact(d);
        featureTitle = "I型六角螺母 GB/T 6170";
        matId = "steel_40cr";

        TopoDS_Shape rawHex = makeHexPrismZ(s, 0.0, m);

        // Dual 30-deg conical chamfer lathe envelope
        const double rEnv = rCircum * 1.08;
        const double zDrop = std::min(0.32 * m, (rEnv - rFlat) * std::tan(30.0 * kPi / 180.0));
        TopoDS_Shape dualChamferEnv = makeRevolvedPolygonZ({
            {0.0, 0.0},
            {rFlat * 0.96, 0.0},
            {rEnv, zDrop},
            {rEnv, m - zDrop},
            {rFlat * 0.96, m},
            {0.0, m},
        });

        BRepAlgoAPI_Common nutOuter(rawHex, dualChamferEnv);
        nutOuter.Build();
        TopoDS_Shape outerSolid = nutOuter.IsDone() ? nutOuter.Shape() : rawHex;

        // Cut central bore (tap minor diameter 0.85*d, pure cylinder so Concentric mate resolves cleanly)
        const double boreDia = 0.86 * d;
        const gp_Ax2 boreAx(gp_Pnt(0.0, 0.0, -1.0), gp_Dir(0.0, 0.0, 1.0));
        TopoDS_Shape boreCyl = BRepPrimAPI_MakeCylinder(boreAx, 0.5 * boreDia, m + 2.0).Shape();
        BRepAlgoAPI_Cut cutBore(outerSolid, boreCyl);
        cutBore.Build();
        finalShape = cutBore.IsDone() ? unwrapSingleSolidIfPossible(cutBore.Shape()) : outerSolid;

        metaJson["nominalDiaMm"] = d;
        break;
    }

    case StandardPartKind::FlatWasher_GB97: {
        // GB/T 97.1 Flat Washer: d_in = 1.05*d, d_out = 2.0*d, h = 0.2*d
        const double d = std::max(2.0, params.nominalDiaMm);
        const double dIn = 1.05 * d;
        const double dOut = 2.0 * d;
        const double h = std::max(0.4, 0.2 * d);

        partName = "GB97_M" + formatDoubleCompact(d);
        featureTitle = "平垫圈 GB/T 97.1";
        matId = "stainless_304";

        const gp_Ax2 baseAx(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
        TopoDS_Shape outerCyl = BRepPrimAPI_MakeCylinder(baseAx, 0.5 * dOut, h).Shape();
        const gp_Ax2 cutAx(gp_Pnt(0.0, 0.0, -0.5), gp_Dir(0.0, 0.0, 1.0));
        TopoDS_Shape innerCyl = BRepPrimAPI_MakeCylinder(cutAx, 0.5 * dIn, h + 1.0).Shape();

        BRepAlgoAPI_Cut cutRing(outerCyl, innerCyl);
        cutRing.Build();
        finalShape = cutRing.IsDone() ? unwrapSingleSolidIfPossible(cutRing.Shape()) : outerCyl;

        metaJson["nominalDiaMm"] = d;
        break;
    }

    case StandardPartKind::CylindricalPin_GB119: {
        // GB/T 119.1 Precision Cylindrical Dowel Pin with dual end chamfers
        const double d = std::max(1.5, params.nominalDiaMm);
        const double L = std::max(d * 1.5, params.lengthMm);
        const double r = 0.5 * d;
        const double c = std::min(0.12 * d, 0.2 * L);

        partName = "GB119_" + formatDoubleCompact(d) + "x" + formatDoubleCompact(L);
        featureTitle = "圆柱销 GB/T 119.1";
        matId = "steel_40cr";

        finalShape = unwrapSingleSolidIfPossible(makeRevolvedPolygonZ({
            {0.0, 0.0},
            {r - 0.6 * c, 0.0},
            {r, c},
            {r, L - c},
            {r - 0.6 * c, L},
            {0.0, L},
        }));

        metaJson["nominalDiaMm"] = d;
        metaJson["lengthMm"] = L;
        break;
    }

    case StandardPartKind::DeepGrooveBearing_GB276: {
        // GB/T 276 Deep-Groove Ball Bearing:
        // Outer ring + inner ring with toroidal raceway grooves + N spherical balls
        const double dIn = std::max(4.0, params.innerBoreMm);
        const double dOut = std::max(dIn + 8.0, params.outerDiaMm);
        const double B = std::max(4.0, params.widthMm);

        partName = "GB276_" + formatDoubleCompact(dIn) + "x" + formatDoubleCompact(dOut) + "x" +
                   formatDoubleCompact(B);
        featureTitle = "深沟球轴承 GB/T 276";
        matId = "steel_40cr";

        const double rIn = 0.5 * dIn;
        const double rOut = 0.5 * dOut;
        const double rPitch = 0.5 * (rIn + rOut);
        const double radialSpan = rOut - rIn;
        const double rBall = std::min(0.28 * radialSpan, 0.36 * B);
        const double gapHalf = 0.32 * rBall;

        // Inner ring [-B/2, +B/2], r in [rIn, rPitch - gapHalf]
        const gp_Ax2 ringAx(gp_Pnt(0.0, 0.0, -0.5 * B), gp_Dir(0.0, 0.0, 1.0));
        const gp_Ax2 cutBoreAx(gp_Pnt(0.0, 0.0, -0.5 * B - 1.0), gp_Dir(0.0, 0.0, 1.0));
        TopoDS_Shape innerBlank = BRepPrimAPI_MakeCylinder(ringAx, rPitch - gapHalf, B).Shape();
        TopoDS_Shape innerHole = BRepPrimAPI_MakeCylinder(cutBoreAx, rIn, B + 2.0).Shape();
        BRepAlgoAPI_Cut innerRingCut(innerBlank, innerHole);
        innerRingCut.Build();
        TopoDS_Shape innerRing = innerRingCut.IsDone() ? innerRingCut.Shape() : innerBlank;

        // Outer ring [-B/2, +B/2], r in [rPitch + gapHalf, rOut]
        TopoDS_Shape outerBlank = BRepPrimAPI_MakeCylinder(ringAx, rOut, B).Shape();
        TopoDS_Shape outerCore = BRepPrimAPI_MakeCylinder(cutBoreAx, rPitch + gapHalf, B + 2.0).Shape();
        BRepAlgoAPI_Cut outerRingCut(outerBlank, outerCore);
        outerRingCut.Build();
        TopoDS_Shape outerRing = outerRingCut.IsDone() ? outerRingCut.Shape() : outerBlank;

        // Cut deep-groove toroidal raceway on both rings
        const gp_Ax2 racewayAx(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
        TopoDS_Shape racewayTorus = BRepPrimAPI_MakeTorus(racewayAx, rPitch, rBall * 0.96).Shape();
        BRepAlgoAPI_Cut innerWithGroove(innerRing, racewayTorus);
        innerWithGroove.Build();
        if (innerWithGroove.IsDone()) {
            innerRing = innerWithGroove.Shape();
        }
        BRepAlgoAPI_Cut outerWithGroove(outerRing, racewayTorus);
        outerWithGroove.Build();
        if (outerWithGroove.IsDone()) {
            outerRing = outerWithGroove.Shape();
        }

        // Arrange N spherical balls evenly around circular pitch raceway
        const int numBalls = std::clamp(
            static_cast<int>(std::floor((2.0 * kPi * rPitch) / (2.75 * rBall))),
            6,
            14);

        NCollection_List<TopoDS_Shape> fuseArgs;
        NCollection_List<TopoDS_Shape> fuseTools;
        fuseArgs.Append(innerRing);
        fuseArgs.Append(outerRing);
        for (int i = 0; i < numBalls; ++i) {
            const double ang = static_cast<double>(i) * (2.0 * kPi / static_cast<double>(numBalls));
            const gp_Pnt ballCenter(rPitch * std::cos(ang), rPitch * std::sin(ang), 0.0);
            fuseTools.Append(BRepPrimAPI_MakeSphere(ballCenter, rBall).Shape());
        }

        BRepAlgoAPI_Fuse bearingFuse;
        bearingFuse.SetArguments(fuseArgs);
        bearingFuse.SetTools(fuseTools);
        bearingFuse.Build();
        if (bearingFuse.IsDone() && !bearingFuse.Shape().IsNull()) {
            finalShape = unwrapSingleSolidIfPossible(bearingFuse.Shape());
        } else {
            BRep_Builder builder;
            TopoDS_Compound comp;
            builder.MakeCompound(comp);
            builder.Add(comp, innerRing);
            builder.Add(comp, outerRing);
            for (const auto& ball : fuseTools) {
                builder.Add(comp, ball);
            }
            finalShape = comp;
        }

        metaJson["innerBoreMm"] = dIn;
        metaJson["outerDiaMm"] = dOut;
        metaJson["widthMm"] = B;
        metaJson["ballCount"] = numBalls;
        break;
    }

    case StandardPartKind::InvoluteSpurGear: {
        // True Involute Spur Gear:
        // rb = 0.5*m*z*cos(alpha), rf = m*(0.5*z - 1.25), ra = m*(0.5*z + 1.0)
        // Exact involute curve inv(phi) = tan(phi) - phi mirrored for tooth thickness pi*m/2
        const double m = std::max(0.5, params.gearModuleMm);
        const int z = std::max(6, params.gearTeeth);
        const double alphaRad = std::clamp(params.pressureAngleDeg, 14.5, 30.0) * (kPi / 180.0);
        const double faceWidth = std::max(1.0, params.gearFaceWidthMm);

        const double rp = 0.5 * m * static_cast<double>(z);
        const double rb = rp * std::cos(alphaRad);
        const double rf = std::max(0.8 * m, m * (0.5 * static_cast<double>(z) - 1.25));
        const double ra = m * (0.5 * static_cast<double>(z) + 1.0);
        const double invAlpha = std::tan(alphaRad) - alphaRad;
        const double halfPitchToothAng = kPi / (2.0 * static_cast<double>(z));

        partName = "SpurGear_m" + formatDoubleCompact(m) + "_z" + std::to_string(z);
        featureTitle = "标准渐开线直齿圆柱齿轮";
        matId = "steel_40cr";

        auto halfToothAngleAtRadius = [&](double r) noexcept -> double {
            if (r <= rb) {
                return halfPitchToothAng + invAlpha;
            }
            const double phi = std::acos(std::clamp(rb / r, -1.0, 1.0));
            const double invPhi = std::tan(phi) - phi;
            return std::max(0.002, halfPitchToothAng + invAlpha - invPhi);
        };

        constexpr int kInvoluteSteps = 8;
        const double rInvStart = std::max(rf, rb);

        // Sample closed 2D points around all z teeth
        std::vector<gp_Pnt> gearRingPts;
        gearRingPts.reserve(static_cast<std::size_t>(z * (2 * kInvoluteSteps + 6)));

        for (int k = 0; k < z; ++k) {
            const double thetaCenter = (2.0 * kPi * static_cast<double>(k)) / static_cast<double>(z);
            const double betaRoot = halfToothAngleAtRadius(rInvStart);

            // Dedendum radial foot if rf < rb
            if (rf < rb - 1e-4) {
                const double angFootRight = thetaCenter - betaRoot;
                gearRingPts.emplace_back(rf * std::cos(angFootRight), rf * std::sin(angFootRight), 0.0);
            }

            // Right involute flank (rInvStart -> ra)
            for (int sIdx = 0; sIdx <= kInvoluteSteps; ++sIdx) {
                const double t = static_cast<double>(sIdx) / static_cast<double>(kInvoluteSteps);
                const double r = rInvStart + t * (ra - rInvStart);
                const double beta = halfToothAngleAtRadius(r);
                const double ang = thetaCenter - beta;
                gearRingPts.emplace_back(r * std::cos(ang), r * std::sin(ang), 0.0);
            }

            // Addendum tip midpoint
            const double betaTip = halfToothAngleAtRadius(ra);
            if (betaTip > 0.004) {
                gearRingPts.emplace_back(ra * std::cos(thetaCenter), ra * std::sin(thetaCenter), 0.0);
            }

            // Left involute flank mirrored (ra -> rInvStart)
            for (int sIdx = kInvoluteSteps; sIdx >= 0; --sIdx) {
                const double t = static_cast<double>(sIdx) / static_cast<double>(kInvoluteSteps);
                const double r = rInvStart + t * (ra - rInvStart);
                const double beta = halfToothAngleAtRadius(r);
                const double ang = thetaCenter + beta;
                gearRingPts.emplace_back(r * std::cos(ang), r * std::sin(ang), 0.0);
            }

            if (rf < rb - 1e-4) {
                const double angFootLeft = thetaCenter + betaRoot;
                gearRingPts.emplace_back(rf * std::cos(angFootLeft), rf * std::sin(angFootLeft), 0.0);
            }

            // Root arc midpoint to next tooth
            const double thetaValley = thetaCenter + kPi / static_cast<double>(z);
            gearRingPts.emplace_back(rf * std::cos(thetaValley), rf * std::sin(thetaValley), 0.0);
        }

        // Deduplicate any near-coincident vertices and build closed wire + extruded gear blank
        BRepBuilderAPI_MakePolygon gearPoly;
        gp_Pnt prevPt(1e30, 1e30, 1e30);
        for (const gp_Pnt& pt : gearRingPts) {
            if (pt.Distance(prevPt) > 1e-4) {
                gearPoly.Add(pt);
                prevPt = pt;
            }
        }
        gearPoly.Close();

        TopoDS_Face gearFace = BRepBuilderAPI_MakeFace(gearPoly.Wire(), true);
        BRepPrimAPI_MakePrism gearPrism(gearFace, gp_Vec(0.0, 0.0, faceWidth), true);
        gearPrism.Build();
        TopoDS_Shape gearSolid = gearPrism.Shape();

        // Cut central shaft bore + GB/T 1095 rectangular keyway slot
        const double maxSafeBore = std::max(2.0, 2.0 * rf - 2.4 * m);
        const double boreDia = std::clamp(params.gearShaftBoreMm, 2.0, maxSafeBore);
        if (boreDia > 1.5 && boreDia < 2.0 * rf - 0.5 * m) {
            const double rBore = 0.5 * boreDia;
            const gp_Ax2 boreAx(gp_Pnt(0.0, 0.0, -1.0), gp_Dir(0.0, 0.0, 1.0));
            TopoDS_Shape boreCyl = BRepPrimAPI_MakeCylinder(boreAx, rBore, faceWidth + 2.0).Shape();

            const double keyWidth = std::clamp(0.28 * boreDia, 1.5, 0.75 * boreDia);
            const double keyHubDepth = std::min(0.14 * boreDia, std::max(0.5, (rf - rBore) * 0.45));
            TopoDS_Shape keyBox = BRepPrimAPI_MakeBox(
                                      gp_Pnt(-0.5 * keyWidth, 0.0, -1.0),
                                      gp_Pnt(0.5 * keyWidth, rBore + keyHubDepth, faceWidth + 1.0))
                                      .Shape();

            BRepAlgoAPI_Fuse boreAndKey(boreCyl, keyBox);
            boreAndKey.Build();
            const TopoDS_Shape cutTool = boreAndKey.IsDone() ? boreAndKey.Shape() : boreCyl;

            BRepAlgoAPI_Cut cutGearBore(gearSolid, cutTool);
            cutGearBore.Build();
            if (cutGearBore.IsDone() && !cutGearBore.Shape().IsNull()) {
                gearSolid = cutGearBore.Shape();
            }
        }

        finalShape = unwrapSingleSolidIfPossible(gearSolid);

        metaJson["gearModuleMm"] = m;
        metaJson["gearTeeth"] = z;
        metaJson["pressureAngleDeg"] = params.pressureAngleDeg;
        metaJson["gearFaceWidthMm"] = faceWidth;
        metaJson["gearShaftBoreMm"] = boreDia;
        break;
    }
    }

    auto doc = std::make_shared<PartDocument>(partName);
    doc->setMaterialId(matId);

    // Record key driving expressions in the part's ExpressionTable
    if (params.kind == StandardPartKind::InvoluteSpurGear) {
        doc->expressions().setExpression("m", formatDoubleCompact(params.gearModuleMm), ExpressionUnit::LengthMm, "齿轮模数");
        doc->expressions().setExpression("z", std::to_string(params.gearTeeth), ExpressionUnit::Unitless, "齿数");
        doc->expressions().setExpression("alpha", formatDoubleCompact(params.pressureAngleDeg), ExpressionUnit::AngleDeg, "压力角");
        doc->expressions().setExpression("b", formatDoubleCompact(params.gearFaceWidthMm), ExpressionUnit::LengthMm, "齿宽");
        doc->expressions().setExpression("d_bore", formatDoubleCompact(params.gearShaftBoreMm), ExpressionUnit::LengthMm, "轴孔直径");
    } else if (params.kind == StandardPartKind::DeepGrooveBearing_GB276) {
        doc->expressions().setExpression("d", formatDoubleCompact(params.innerBoreMm), ExpressionUnit::LengthMm, "轴承内径");
        doc->expressions().setExpression("D", formatDoubleCompact(params.outerDiaMm), ExpressionUnit::LengthMm, "轴承外径");
        doc->expressions().setExpression("B", formatDoubleCompact(params.widthMm), ExpressionUnit::LengthMm, "轴承宽度");
    } else {
        doc->expressions().setExpression("d", formatDoubleCompact(params.nominalDiaMm), ExpressionUnit::LengthMm, "公称直径");
        doc->expressions().setExpression("L", formatDoubleCompact(params.lengthMm), ExpressionUnit::LengthMm, "公称长度");
    }

    FeatureRecord rec;
    rec.kind = FeatureKind::ImportedBody;
    rec.name = featureTitle;
    rec.paramsJson = metaJson.dump();
    rec.importedSourceBody = BrepBody(finalShape);
    const SafeTag featTag = doc->addFeature(std::move(rec), true);

    if (!doc->primarySolidBody() && !finalShape.IsNull()) {
        SceneBodyObject fallbackBody;
        fallbackBody.bodyTag = doc->allocateTag();
        fallbackBody.ownerFeatureTag = featTag;
        fallbackBody.name = partName;
        fallbackBody.brep = BrepBody(finalShape);
        fallbackBody.mesh = Tessellator::tessellate(fallbackBody.brep);
        doc->activeBodiesMut().push_back(std::move(fallbackBody));
    }

    return doc;
}

} // namespace ugnx
