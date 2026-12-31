#include "ugnx/assembly/assembly_doc.h"
#include "../scene_bounds.h"

#include "ugnx/core/material.h"
#include "ugnx/core/standards_db.h"
#include "ugnx/feature/part_document.h"
#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/kernel/cad_exchange.h"
#include "ugnx/kernel/modeling_ops.h"
#include "ugnx/kernel/tessellator.h"

#include <Eigen/Dense>
#include <nlohmann/json.hpp>

#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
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
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <unordered_map>
#include <unordered_set>

namespace ugnx {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr std::array<Vec3, 3> kWorldAxes{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};

bool finiteVector(const Vec3& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

bool validDirection(const Vec3& v) noexcept {
    return finiteVector(v) && std::isfinite(v.lengthSq()) && v.lengthSq() > 1e-20;
}

// A bounded path also protects readers of the public mutable component list.
struct ComponentPath {
    std::array<const AssemblyComponent*, 64> nodes{};
    size_t size = 0;
    bool valid = true;
    bool suppressed = false;
    bool visible = true;

    ComponentPath(const AssemblyDocument& doc, const AssemblyComponent& leaf) noexcept {
        const AssemblyComponent* node = &leaf;
        while (node) {
            if (size == nodes.size() || std::find(nodes.begin(), nodes.begin() + size, node) != nodes.begin() + size) {
                valid = false;
                break;
            }
            nodes[size++] = node;
            suppressed |= node->suppressed;
            visible &= node->visible;
            if (!node->parentComponentTag) break;
            node = doc.findComponent(node->parentComponentTag);
            if (!node || !node->isSubAssemblyNode) {
                valid = false;
                break;
            }
        }
    }

    RigidTransform world(bool exploded) const noexcept {
        RigidTransform xf;
        Vec3 offset;
        for (size_t i = size; i > 0; --i) {
            xf = xf.compose(nodes[i - 1]->transform);
            if (exploded) offset = offset + nodes[i - 1]->explosionOffset;
        }
        xf.trans = xf.trans + offset;
        return xf;
    }
};

bool canAddChild(const AssemblyDocument& doc, SafeTag parentTag) {
    if (!parentTag) return true;
    const auto* parent = doc.findComponent(parentTag);
    if (!parent || !parent->isSubAssemblyNode) return false;
    const ComponentPath path(doc,*parent);
    return path.valid && path.size < path.nodes.size();
}

bool availablePart(const AssemblyDocument& doc, const AssemblyComponent* comp) {
    if (!comp || !comp->part || comp->isSubAssemblyNode) return false;
    const ComponentPath path(doc, *comp);
    return path.valid && !path.suppressed;
}

RigidTransform localPlacement(const AssemblyDocument& doc, const AssemblyComponent& comp,
                              RigidTransform desiredWorld) {
    return doc.parentDesignWorldTransform(comp).inverse().compose(desiredWorld);
}

SafeTag copyOccurrence(AssemblyDocument& doc, const AssemblyComponent& seed,
                       const RigidTransform& world, std::shared_ptr<PartDocument> part) {
    const auto local = localPlacement(doc, seed, world);
    const SafeTag tag = doc.addComponent(std::move(part), "", local);
    auto& copy = doc.componentsMut().back();
    copy.parentComponentTag = seed.parentComponentTag;
    copy.explosionOffset = seed.explosionOffset;
    copy.overrideColor = seed.overrideColor;
    copy.useOverrideColor = seed.useOverrideColor;
    copy.visible = seed.visible;
    copy.isStandardFastenerOrShaft = seed.isStandardFastenerOrShaft;
    return tag;
}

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

const BrepBody* findComponentBrep(
    const AssemblyComponent& comp,
    SafeTag preferredBodyOrFeatTag = kNullTag,
    SafeTag preferredSceneBodyTag = kNullTag) {
    if (!comp.part) {
        return nullptr;
    }
    if (preferredSceneBodyTag != kNullTag) {
        if (const SceneBodyObject* sb = comp.part->findBody(preferredSceneBodyTag)) {
            if (!sb->brep.isNull()) {
                return &sb->brep;
            }
        }
    }
    if (preferredBodyOrFeatTag != kNullTag) {
        if (const SceneBodyObject* sb = comp.part->findBody(preferredBodyOrFeatTag)) {
            if (!sb->brep.isNull()) {
                return &sb->brep;
            }
        }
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
    bool isCylindricalFace = false;
    bool isPlanarFace = false;
    bool isVertex = false;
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
    anchor.isCylindricalFace = (ref.kind == SubshapeKind::Face && ref.surfKind == AnalyticSurfaceKind::Cylinder);
    anchor.isPlanarFace = (ref.kind == SubshapeKind::Face && ref.surfKind == AnalyticSurfaceKind::Plane);
    anchor.isVertex = (ref.kind == SubshapeKind::Vertex);
    anchor.radius = ref.radius;

    const BrepBody* brep = findComponentBrep(comp, ref.bodyFeatureTag, ref.sceneBodyTag);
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
            anchor.isCylindricalFace = (fi.kind == AnalyticSurfaceKind::Cylinder);
            anchor.isPlanarFace = (fi.kind == AnalyticSurfaceKind::Plane);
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
        if (vIdx < 1 || vIdx > brep->vertexCount()) {
            if (ref.transientIndex >= 1 && ref.transientIndex <= brep->vertexCount()) {
                vIdx = ref.transientIndex;
            }
        }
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

struct MateError {
    double linearMm = 0.0;
    double angularRad = 0.0;

    bool satisfied() const noexcept {
        return std::abs(linearMm) <= 1e-3 && std::abs(angularRad) <= 1e-4;
    }

    double maximum() const noexcept {
        if (!std::isfinite(linearMm) || !std::isfinite(angularRad)) return std::numeric_limits<double>::max();
        return std::max(std::abs(linearMm), std::abs(angularRad));
    }
};

// LM uses scaled rows, while the acceptance test uses physical units.
MateError appendMateResiduals(const AssemblyMate& mate, const PreparedMate& pm,
                              const std::vector<RigidTransform>& xfs, std::vector<double>* rows) {
    const auto& xfA = xfs[pm.compAIdx];
    const auto& xfB = xfs[pm.compBIdx];
    const Vec3 pA = xfA.applyPoint(pm.anchorA.localPoint);
    const Vec3 pB = xfB.applyPoint(pm.anchorB.localPoint);
    const Vec3 nA = xfA.applyVector(pm.anchorA.localDir).normalized();
    const Vec3 nB = xfB.applyVector(pm.anchorB.localDir).normalized();
    const Vec3 dp = pB - pA;
    MateError error;
    auto vectorRows = [&](const Vec3& v) {
        if (rows) rows->insert(rows->end(), {v.x, v.y, v.z});
    };
    auto linear = [&](double mm) {
        error.linearMm = mm;
        if (rows) rows->push_back(mm);
    };
    auto position = [&](const Vec3& delta) {
        error.linearMm = delta.length();
        vectorRows(delta);
    };
    auto angle = [&](double targetRad) {
        constexpr double weight = 45.0;
        const Vec3 cross = nA.cross(nB);
        const double sine = cross.length();
        error.angularRad = std::atan2(sine, nA.dot(nB)) - targetRad;
        if (!rows) return;
        if (targetRad == 0 || targetRad == kPi) {
            // Parallelism constrains two angular DOFs. Resolve the angle along the
            // rotation axis to keep both derivatives at a coincident/antipodal solution.
            const Vec3 axis = sine > 1e-15 ? cross / sine : perpendicularUnit(nA);
            vectorRows(axis * (weight * error.angularRad));
        } else {
            rows->push_back(weight * error.angularRad);
        }
    };
    const double aligned = mate.flipAlignment ? kPi : 0.0;
    const double opposing = mate.flipAlignment ? 0.0 : kPi;
    const Vec3 transverse = dp - nA * dp.dot(nA);
    switch (mate.kind) {
    case AssemblyMateKind::Fix:
        break;
    case AssemblyMateKind::Touch: {
        const bool cylA = pm.anchorA.isCylindricalFace && pm.anchorA.radius > 1e-6;
        const bool cylB = pm.anchorB.isCylindricalFace && pm.anchorB.radius > 1e-6;
        if (cylA && cylB) {
            angle(aligned);
            const double target = mate.flipAlignment ? std::abs(pm.anchorA.radius - pm.anchorB.radius)
                                                     : pm.anchorA.radius + pm.anchorB.radius;
            if (target == 0) position(transverse);
            else linear(transverse.length() - target);
        } else if ((cylA && pm.anchorB.isPlanarFace) || (cylB && pm.anchorA.isPlanarFace)) {
            angle(kPi / 2);
            const double radius = cylA ? pm.anchorA.radius : pm.anchorB.radius;
            const double distance = cylA ? (-dp).dot(nB) : dp.dot(nA);
            linear(distance - (mate.flipAlignment ? -radius : radius));
        } else {
            angle(opposing);
            linear(dp.dot(nA));
        }
        break;
    }
    case AssemblyMateKind::Align:
        angle(aligned);
        if (pm.anchorA.isAxisGeometry && pm.anchorB.isAxisGeometry) position(transverse);
        else linear(dp.dot(nA));
        break;
    case AssemblyMateKind::Concentric:
        angle(aligned);
        position(transverse);
        break;
    case AssemblyMateKind::Distance:
        if (pm.anchorA.isVertex && pm.anchorB.isVertex) {
            if (mate.valueMmOrDeg == 0) position(dp);
            else linear(dp.length() - std::abs(mate.valueMmOrDeg));
        } else {
            angle(opposing);
            linear(dp.dot(nA) - (mate.flipAlignment ? -mate.valueMmOrDeg : mate.valueMmOrDeg));
        }
        break;
    case AssemblyMateKind::Parallel:
        angle(aligned);
        break;
    case AssemblyMateKind::Perpendicular:
        angle(kPi / 2);
        break;
    case AssemblyMateKind::Angle: {
        const double degrees = std::abs(std::remainder(mate.valueMmOrDeg, 360.0));
        const double target = mate.flipAlignment ? 180.0 - degrees : degrees;
        angle(target == 180.0 ? kPi : target * (kPi / 180.0));
        break;
    }
    case AssemblyMateKind::Center:
        if (!pm.anchorA.isVertex && !pm.anchorB.isVertex) angle(opposing);
        position(dp);
        break;
    }
    return error;
}

nlohmann::json topoRefToJson(const TopoRef& r) {
    return {
        {"bodyFeatureTag", r.bodyFeatureTag},
        {"sceneBodyTag", r.sceneBodyTag},
        {"componentInstanceTag", r.componentInstanceTag},
        {"kind", static_cast<int>(r.kind)},
        {"transientIndex", r.transientIndex},
        {"surfKind", static_cast<int>(r.surfKind)},
        {"curveKind", static_cast<int>(r.curveKind)},
        {"centroid", {r.centroid.x, r.centroid.y, r.centroid.z}},
        {"direction", {r.direction.x, r.direction.y, r.direction.z}},
        {"characteristicSize", r.characteristicSize},
        {"radius", r.radius},
        {"exactPickPoint", {r.exactPickPoint.x, r.exactPickPoint.y, r.exactPickPoint.z}},
        {"hasExactPickPoint", r.hasExactPickPoint},
        {"normalizedBBoxUVW", {r.normalizedBBoxUVW.x, r.normalizedBBoxUVW.y, r.normalizedBBoxUVW.z}},
        {"adjacentCount", r.adjacentCount},
    };
}

TopoRef topoRefFromJson(const nlohmann::json& j) {
    TopoRef r;
    if (!j.is_object()) {
        return r;
    }
    r.bodyFeatureTag = j.value("bodyFeatureTag", kNullTag);
    r.sceneBodyTag = j.value("sceneBodyTag", kNullTag);
    r.componentInstanceTag = j.value("componentInstanceTag", kNullTag);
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
    if (j.contains("normalizedBBoxUVW") && j["normalizedBBoxUVW"].is_array() && j["normalizedBBoxUVW"].size() == 3) {
        r.normalizedBBoxUVW = {
            j["normalizedBBoxUVW"][0].get<double>(),
            j["normalizedBBoxUVW"][1].get<double>(),
            j["normalizedBBoxUVW"][2].get<double>(),
        };
    }
    r.characteristicSize = j.value("characteristicSize", 0.0);
    r.radius = j.value("radius", 0.0);
    if (j.contains("exactPickPoint")) {
        const auto p = j.at("exactPickPoint").get<std::array<double, 3>>();
        r.exactPickPoint = {p[0], p[1], p[2]};
        r.hasExactPickPoint = j.value("hasExactPickPoint", false);
    }
    r.adjacentCount = j.value("adjacentCount", 0);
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
    static constexpr const char* kKeys[] = {
        "gb5783", "gb70", "gb6170", "gb97", "gb93", "gb119", "gb1096", "gb894",
        "bolt", "screw", "nut", "washer", "pin", "key", "circlip", "shaft",
        "螺栓", "螺钉", "螺母", "垫圈", "销", "平键", "卡簧", "挡圈",
    };
    // 轴承 is a bearing, and GB706 denotes structural steel rather than GB70 screws.
    std::string lower = text;
    std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    for (const char* k : kKeys) {
        const auto pos = lower.find(k);
        if (pos != std::string::npos) {
            if (std::string_view(k) == "gb70" && std::isdigit(static_cast<unsigned char>(lower[pos + 4]))) continue;
            return true;
        }
    }
    const auto shaft = text.find("轴");
    return shaft != std::string::npos && text.compare(shaft, sizeof("轴承") - 1, "轴承") != 0;
}

bool isStandardOccurrence(const std::string& name, const PartDocument& part) {
    if (containsFastenerKeyword(name) || containsFastenerKeyword(part.partName())) return true;
    for (const auto& feature : part.features()) {
        if (feature.kind != FeatureKind::ImportedBody ||
            feature.paramsJson.find("\"isStandardFastenerOrShaft\"") == std::string::npos) continue;
        const auto params = nlohmann::json::parse(feature.paramsJson, nullptr, false);
        if (params.is_object() && params.value("isStandardFastenerOrShaft", false)) return true;
    }
    return false;
}

MetricThreadSpec resolveFastenerThreadSpec(const StandardPartParams& params) {
    const auto first = params.standardCode.find_first_not_of(" \t\r\n");
    if (first != std::string::npos) {
        const char c0 = params.standardCode[first];
        if (c0 == 'M' || c0 == 'm' || c0 == 'G' || c0 == 'g') {
            // findThread retains exact fine pitches before falling back to nearest coarse.
            return StandardsDb::findThread(params.standardCode);
        }
    }
    const double dReq = std::isfinite(params.nominalDiaMm) ? std::max(1.0, params.nominalDiaMm) : 8.0;
    MetricThreadSpec spec = StandardsDb::findNearestThread(dReq);
    if (std::abs(spec.nominalDiaMm - dReq) > 0.35) {
        // Scale proportionally for non-table custom nominal diameters
        const double scale = dReq / std::max(1.0, spec.nominalDiaMm);
        spec.designation = "M" + formatDoubleCompact(dReq);
        spec.nominalDiaMm = dReq;
        spec.pitchMm *= scale;
        spec.tapDrillDiaMm *= scale;
        spec.minorDiaMm *= scale;
        spec.pitchDiaMm *= scale;
        spec.clearanceCloseMm = 1.05 * dReq;
        spec.clearanceMediumMm = 1.12 * dReq;
        spec.cboreDiaSocketMm = 1.8 * dReq;
        spec.cboreDepthSocketMm = 1.05 * dReq;
        spec.csinkDia90Mm = 2.0 * dReq;
        spec.hexAcrossFlatsMm = 1.6 * dReq;
        spec.hexHeadHeightMm = 0.65 * dReq;
        spec.nutThicknessMm = 0.84 * dReq;
        spec.socketHeadDiaMm = 1.5 * dReq;
        spec.socketHeadHeightMm = dReq;
        spec.countersunkHeadDiaMm = 0.0;
        spec.countersunkHeadHeightMm = 0.0;
        spec.socketKeyAcrossFlatsMm = 0.75 * dReq;
        spec.washerOuterDiaMm = 2.0 * dReq;
        spec.washerThicknessMm = std::max(0.3, 0.2 * dReq);
    }
    return spec;
}

std::string sanitizeAsciiPartToken(const std::string& raw) {
    std::string out;
    out.reserve(raw.size());
    for (unsigned char ch : raw) {
        if (std::isalnum(ch) || ch == '_' || ch == '-' || ch == '.') {
            out.push_back(static_cast<char>(ch));
        } else if (ch == '[') {
            out += "C";
        } else if (ch == '*') {
            out += "x";
        }
    }
    return out.empty() ? "Profile" : out;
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
    return addComponentUnder(kNullTag,std::move(part),instanceName,initialXf);
}

SafeTag AssemblyDocument::addComponentUnder(SafeTag parentTag, std::shared_ptr<PartDocument> part,
        const std::string& instanceName, const RigidTransform& localXf) {
    if (!part || !canAddChild(*this,parentTag)) return kNullTag;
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
    comp.isStandardFastenerOrShaft = isStandardOccurrence(comp.instanceName, *comp.part);
    comp.transform = orthonormalizeTransform(localXf);
    comp.parentComponentTag = parentTag;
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
    for (auto& child : components_) {
        if (child.parentComponentTag == instanceTag) {
            child.transform = it->transform.compose(child.transform);
            child.explosionOffset = child.explosionOffset + it->explosionOffset;
            child.parentComponentTag = it->parentComponentTag;
        }
    }
    if (activeWorkCompTag_ == instanceTag) activeWorkCompTag_ = kNullTag;
    std::erase_if(waveLinks_, [&](const auto& link) {
        return link.sourceCompTag == instanceTag || link.targetCompTag == instanceTag;
    });
    for (auto& arrangement : arrangements_) {
        std::erase_if(arrangement.componentTransforms, [&](const auto& pose) { return pose.first == instanceTag; });
        std::erase(arrangement.suppressedComponentTags, instanceTag);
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

SafeTag AssemblyDocument::createSubAssemblyNode(const std::string& name, SafeTag parentTag) {
    if (!canAddChild(*this,parentTag)) return kNullTag;
    AssemblyComponent node;
    node.instanceTag = nextTag_++;
    node.instanceName = name.empty() ? "子装配" : name;
    node.isSubAssemblyNode = true;
    node.parentComponentTag = parentTag;
    components_.push_back(std::move(node));
    return components_.back().instanceTag;
}

bool AssemblyDocument::reparentComponent(SafeTag childTag, SafeTag parentTag) {
    auto* child = findComponent(childTag);
    const auto* parent = findComponent(parentTag);
    if (!child || (parentTag && (!parent || !parent->isSubAssemblyNode))) return false;
    if (child->parentComponentTag == parentTag) return true;
    RigidTransform parentWorld;
    if (parent) {
        const ComponentPath ancestors(*this, *parent);
        if (!ancestors.valid || std::find(ancestors.nodes.begin(), ancestors.nodes.end(), child) != ancestors.nodes.end())
            return false;
        // Moving a folder must keep its deepest descendant within the depth limit.
        for (const auto& c : components_) {
            const ComponentPath path(*this, c);
            const auto end = path.nodes.begin() + path.size;
            const auto pos = std::find(path.nodes.begin(), end, child);
            if (pos != end && ancestors.size + (pos - path.nodes.begin()) + 1 > path.nodes.size()) return false;
        }
        parentWorld = designWorldTransform(*parent);
    }
    child->transform = parentWorld.inverse().compose(designWorldTransform(*child));
    child->parentComponentTag = parentTag;
    return true;
}

bool AssemblyDocument::setActiveWorkComponent(SafeTag tag) {
    if (tag && !availablePart(*this, findComponent(tag))) return false;
    activeWorkCompTag_ = tag;
    return true;
}

AssemblyComponent* AssemblyDocument::activeWorkComponent() { return findComponent(activeWorkCompTag_); }
const AssemblyComponent* AssemblyDocument::activeWorkComponent() const { return findComponent(activeWorkCompTag_); }

std::vector<SafeTag> AssemblyDocument::patternComponentLinear(
    SafeTag tag, const Vec3& dir1, int count1, double pitch1, const Vec3& dir2, int count2, double pitch2) {
    const auto* source = findComponent(tag);
    if (!availablePart(*this, source) || count1 < 1 || count2 < 1 ||
        (count1 > 1 && (!validDirection(dir1) || !std::isfinite(pitch1) || pitch1 == 0)) ||
        (count2 > 1 && (!validDirection(dir2) || !std::isfinite(pitch2) || pitch2 == 0))) return {};
    const AssemblyComponent seed = *source; // addComponent can reallocate components_.
    const auto pose = designWorldTransform(seed);
    const Vec3 step1 = count1 > 1 ? dir1.normalized() * pitch1 : Vec3{};
    const Vec3 step2 = count2 > 1 ? dir2.normalized() * pitch2 : Vec3{};
    std::vector<SafeTag> tags;
    for (int j = 0; j < count2; ++j) {
        for (int i = 0; i < count1; ++i) {
            if (i == 0 && j == 0) continue;
            auto xf = pose;
            xf.trans = xf.trans + step1 * i + step2 * j;
            tags.push_back(copyOccurrence(*this, seed, xf, seed.part));
        }
    }
    return tags;
}

std::vector<SafeTag> AssemblyDocument::patternComponentCircular(
    SafeTag tag, const Vec3& origin, const Vec3& axis, int count, double spanDeg) {
    const auto* source = findComponent(tag);
    if (!availablePart(*this, source) || count < 2 || !validDirection(axis) || !finiteVector(origin) ||
        !std::isfinite(spanDeg) || spanDeg == 0 || std::abs(spanDeg) > 360.0) return {};
    const AssemblyComponent seed = *source;
    const auto pose = designWorldTransform(seed);
    const bool closed = std::abs(std::abs(spanDeg) - 360.0) < 1e-9;
    const double step = spanDeg * (kPi / 180.0) / (closed ? count : count - 1);
    std::vector<SafeTag> tags;
    for (int i = 1; i < count; ++i) {
        const auto rot = RigidTransform::axisAngle(origin, axis.normalized(), step * i);
        tags.push_back(copyOccurrence(*this, seed, rot.compose(pose), seed.part));
    }
    return tags;
}

std::vector<SafeTag> AssemblyDocument::patternComponentOnHostHoles(SafeTag fastenerTag, SafeTag hostTag) {
    const auto* fastener = findComponent(fastenerTag);
    const auto* host = findComponent(hostTag);
    if (hostTag == fastenerTag || !availablePart(*this, fastener) || !availablePart(*this, host)) return {};
    const AssemblyComponent seed = *fastener;
    const auto hostPart = host->part;
    const auto hostWorld = designWorldTransform(*host);
    const auto seedWorld = designWorldTransform(seed);
    const Vec3 seedAxis = seedWorld.applyVector(kWorldAxes[2]);
    struct Bore {
        Vec3 low, high, axis; // Endpoints in host coordinates
        double lowRadius, highRadius, shankRadius;
        bool hasCylinder;
    };
    struct Seat {
        Vec3 point, normal;
        double length, entryRadius, shankRadius;
    };
    std::vector<Seat> seats;
    for (const auto& body : hostPart->activeBodies()) {
        if (body.isSheet || body.isCurve || body.brep.solidCount() == 0) continue;
        std::vector<Bore> bores;
        for (int i = 1; i <= body.brep.faceCount(); ++i) {
            const auto& face = body.brep.faceAt(i);
            BRepAdaptor_Surface surf(face, true);
            const bool cylindrical = surf.GetType() == GeomAbs_Cylinder;
            if (!cylindrical && surf.GetType() != GeomAbs_Cone) continue;
            // Include adjoining drill tips and countersinks when finding the actual mouth.
            const auto frame = cylindrical ? surf.Cylinder().Position() : surf.Cone().Position();
            if (frame.Direct() != (face.Orientation() == TopAbs_REVERSED)) continue;
            if (cylindrical && (surf.Cylinder().Radius() < 0.35 - 1e-8 || surf.Cylinder().Radius() > 25.0)) continue;
            const auto& p = frame.Location();
            const auto& n = frame.Direction();
            const Vec3 origin{p.X(), p.Y(), p.Z()}, axis{n.X(), n.Y(), n.Z()};
            auto section = [&](double v) {
                const auto point = surf.Value(surf.FirstUParameter(), v);
                const Vec3 radial = Vec3{point.X(), point.Y(), point.Z()} - origin;
                return std::pair{origin + axis * radial.dot(axis), radial.cross(axis).length()};
            };
            const auto [low, lowRadius] = section(surf.FirstVParameter());
            const auto [high, highRadius] = section(surf.LastVParameter());
            Bore bore{low, high, axis, lowRadius, highRadius, cylindrical ? lowRadius : 1e30, cylindrical};
            // Merge touching coaxial intervals, including split faces and counterbores.
            for (size_t j = 0; j < bores.size();) {
                const auto& other = bores[j];
                const Vec3 rel = other.low - bore.low;
                double a = rel.dot(axis), b = (other.high - bore.low).dot(axis);
                double radiusA = other.lowRadius, radiusB = other.highRadius;
                if (a > b) { std::swap(a, b); std::swap(radiusA, radiusB); }
                const double length = (bore.high - bore.low).dot(axis);
                if (axis.cross(other.axis).length() > 1e-5 || rel.cross(axis).length() > 1e-4 ||
                    b < -1e-4 || a > length + 1e-4) { ++j; continue; }
                bore.high = bore.low + axis * std::max(length, b);
                bore.low = bore.low + axis * std::min(0.0, a);
                if (a < -1e-4) bore.lowRadius = radiusA;
                if (b > length + 1e-4) bore.highRadius = radiusB;
                bore.shankRadius = std::min(bore.shankRadius, other.shankRadius);
                bore.hasCylinder |= other.hasCylinder;
                bores.erase(bores.begin() + j);
                j = 0;
            }
            bores.push_back(bore);
        }
        BRepClass3d_SolidClassifier classifier(body.brep.shape());
        for (const auto& bore : bores) {
            if (!bore.hasCylinder) continue;
            auto openEnd = [&](const Vec3& end, const Vec3& outward) {
                const Vec3 p = end + outward * 1e-3;
                classifier.Perform(gp_Pnt(p.x, p.y, p.z), 1e-7);
                return classifier.State() == TopAbs_OUT;
            };
            const bool highOpen = openEnd(bore.high, bore.axis);
            const bool lowOpen = openEnd(bore.low, -bore.axis);
            if (!highOpen && !lowOpen) continue;
            const Vec3 axisWorld = hostWorld.applyVector(bore.axis);
            const bool preferHigh = std::abs(bore.highRadius - bore.lowRadius) > 1e-4
                                    ? bore.highRadius > bore.lowRadius : seedAxis.dot(axisWorld) >= 0;
            const bool useHigh = highOpen && (!lowOpen || preferHigh);
            const Vec3 normal = useHigh ? axisWorld : -axisWorld;
            const Vec3 seat = hostWorld.applyPoint(useHigh ? bore.high : bore.low);
            seats.push_back({seat, normal, (bore.high - bore.low).length(),
                             useHigh ? bore.highRadius : bore.lowRadius, bore.shankRadius});
        }
    }
    const Seat* occupied = nullptr;
    double closest = std::numeric_limits<double>::infinity();
    double seedDepth = 0.0;
    for (const auto& seat : seats) {
        const auto delta = seedWorld.trans - seat.point;
        const double distance = delta.cross(seat.normal).length(), depth = -delta.dot(seat.normal);
        if (distance <= std::min(closest, seat.shankRadius + 1e-4) &&
            depth >= -2.0 && depth <= seat.length + 2.0) {
            occupied = &seat;
            closest = distance;
            seedDepth = std::clamp(depth, 0.0, seat.length);
        }
    }
    if (!occupied) return {}; // Do not guess a hole family for a seed away from the host.
    // Standard fasteners use their insertion origin. Also check external cylinder
    // spans for imported fasteners whose prototype origin is away from the shank.
    struct Span { Vec3 a, b; };
    std::vector<Span> existing;
    std::unordered_map<const PartDocument*, std::vector<Span>> shanks;
    for (const auto& comp : components_) {
        if (comp.instanceTag == hostTag || !availablePart(*this, &comp)) continue;
        const auto world = designWorldTransform(comp);
        existing.push_back({world.trans, world.trans});
        const auto [it, added] = shanks.try_emplace(comp.part.get());
        if (added) {
            for (const auto& body : comp.part->activeBodies()) {
                if (body.brep.isNull() || !body.brep.solidCount()) continue;
                for (int i = 1; i <= body.brep.faceCount(); ++i) {
                    const auto& face = body.brep.faceAt(i);
                    const BRepAdaptor_Surface surf(face, true);
                    if (surf.GetType() != GeomAbs_Cylinder || surf.LastUParameter() - surf.FirstUParameter() < kPi - 1e-6)
                        continue;
                    const auto cylinder = surf.Cylinder();
                    if (cylinder.Position().Direct() == (face.Orientation() == TopAbs_REVERSED) ||
                        cylinder.Radius() > occupied->shankRadius + 0.5) continue;
                    const auto& p = cylinder.Location();
                    const auto& n = cylinder.Axis().Direction();
                    const Vec3 origin{p.X(), p.Y(), p.Z()}, axis{n.X(), n.Y(), n.Z()};
                    it->second.push_back({origin + axis * surf.FirstVParameter(),
                                          origin + axis * surf.LastVParameter()});
                }
            }
        }
        for (const auto& span : it->second)
            existing.push_back({world.applyPoint(span.a), world.applyPoint(span.b)});
    }
    std::vector<SafeTag> tags;
    for (const auto& seat : seats) {
        if (&seat == occupied || std::abs(seat.shankRadius - occupied->shankRadius) > 0.15 + 1e-8 ||
            seat.normal.dot(occupied->normal) < 1.0 - 1e-8 ||
            std::abs((seat.point - occupied->point).dot(occupied->normal)) > 1e-3) continue;
        if (std::any_of(existing.begin(), existing.end(), [&](const Span& span) {
                const auto a = span.a - seat.point, b = span.b - seat.point;
                if (std::max(a.cross(seat.normal).length(), b.cross(seat.normal).length()) > seat.shankRadius + 1e-4)
                    return false;
                const double da = -a.dot(seat.normal), db = -b.dot(seat.normal);
                return std::max(da, db) >= -1e-3 && std::min(da, db) <= seat.length + 1e-3;
            })) continue;
        const Vec3 turnAxis = seedAxis.cross(seat.normal);
        const double angle = std::atan2(turnAxis.length(), seedAxis.dot(seat.normal));
        const auto align = RigidTransform::axisAngle({}, validDirection(turnAxis) ? turnAxis.normalized()
                                                                                 : perpendicularUnit(seedAxis), angle);
        auto pose = align.compose(seedWorld);
        // Transfer a recessed seed's seating depth to matching counterbores.
        const bool sameRecess = seat.entryRadius > seat.shankRadius + 1e-4 &&
            std::abs(seat.entryRadius - occupied->entryRadius) < 1e-4 &&
            std::abs(seat.shankRadius - occupied->shankRadius) < 1e-4;
        pose.trans = seat.point - seat.normal * (sameRecess ? std::min(seedDepth, seat.length) : 0.0);
        tags.push_back(copyOccurrence(*this, seed, pose, seed.part));
        existing.push_back({pose.trans, pose.trans});
    }
    return tags;
}

SafeTag AssemblyDocument::mirrorComponent(SafeTag tag, const CoordinateSystem& plane) {
    const auto* source = findComponent(tag);
    if (!availablePart(*this, source) || !validDirection(plane.zAxis) || !finiteVector(plane.origin)) return kNullTag;
    const AssemblyComponent seed = *source;
    const auto world = designWorldTransform(seed);
    auto mirrored = std::make_shared<PartDocument>(seed.part->partName() + "_镜像", seed.part->expressions().unitSystem());
    mirrored->setMaterialId(seed.part->materialId());
    mirrored->setMaterialSource(seed.part->materialSource());
    for (const auto& body : seed.part->activeBodies()) {
        auto shape = ModelingOps::mirrorBody(body.brep, CoordinateSystem::worldYZ());
        if (!shape.ok()) return kNullTag;
        FeatureRecord feature;
        feature.kind = FeatureKind::ImportedBody;
        feature.name = body.name;
        feature.paramsJson = nlohmann::json{{"isCurve", body.isCurve}}.dump();
        feature.importedSourceBody = std::move(*shape.value);
        mirrored->addFeature(std::move(feature), false);
    }
    if (mirrored->regenerateAll() != ErrorCode::Ok) return kNullTag;
    // Reflect the geometry locally and compensate in the occurrence frame to preserve handedness.
    const auto normal = plane.zAxis.normalized();
    auto reflect = [&](Vec3 v) { return v - normal * (2 * normal.dot(v)); };
    const Vec3 x = -reflect(world.applyVector(kWorldAxes[0]));
    const Vec3 y = reflect(world.applyVector(kWorldAxes[1]));
    const Vec3 z = reflect(world.applyVector(kWorldAxes[2]));
    RigidTransform pose{{x.x,y.x,z.x, x.y,y.y,z.y, x.z,y.z,z.z}, plane.origin + reflect(world.trans - plane.origin)};
    return copyOccurrence(*this, seed, pose, mirrored);
}

std::vector<SafeTag> AssemblyDocument::createComponentsFromMultiBodyPart(const PartDocument& master) {
    std::vector<std::shared_ptr<PartDocument>> parts;
    for (const auto& body : master.activeBodies()) {
        if (body.isSheet || body.isCurve || body.brep.solidCount() == 0) continue;
        auto part = std::make_shared<PartDocument>(master.partName() + "_" + std::to_string(body.bodyTag),
                                                   master.expressions().unitSystem());
        part->setMaterialId(master.materialId());
        part->setMaterialSource(master.materialSource());
        FeatureRecord feature;
        feature.kind = FeatureKind::ImportedBody;
        feature.name = body.name;
        feature.importedSourceBody = body.brep;
        feature.paramsJson = "{}";
        part->addFeature(std::move(feature), false);
        if (part->regenerateAll() != ErrorCode::Ok) return {};
        parts.push_back(std::move(part));
    }
    if (parts.empty()) return {};
    const auto* source = activeWorkComponent();
    if (!source || source->part.get() != &master) {
        const auto it = std::find_if(components_.begin(), components_.end(),
                                    [&](const auto& c) { return c.part.get() == &master; });
        source = it == components_.end() ? nullptr : &*it;
    }
    const auto placement = source ? source->transform : RigidTransform{};
    const auto offset = source ? source->explosionOffset : Vec3{};
    const auto parent = source ? source->parentComponentTag : kNullTag;
    if (source) {
        const ComponentPath path(*this, *source);
        if (!path.valid || path.size >= path.nodes.size()) return {};
    }
    auto folder = createSubAssemblyNode(master.partName(), parent);
    if (!folder) return {};
    auto* node = findComponent(folder);
    node->transform = placement;
    node->explosionOffset = offset;
    std::vector<SafeTag> tags;
    for (auto& part : parts) {
        tags.push_back(addComponent(std::move(part)));
        components_.back().parentComponentTag = folder;
    }
    return tags;
}

namespace {

// Links read evaluated geometry, so order dependencies by shared part definition.
bool orderWaveLinks(const AssemblyDocument& doc, const std::vector<WaveGeometryLink>& links,
                    std::vector<size_t>& order) {
    std::unordered_map<const PartDocument*, size_t> incoming;
    std::unordered_map<const PartDocument*, std::vector<size_t>> outgoing;
    for (size_t i = 0; i < links.size(); ++i) {
        const auto* src = doc.findComponent(links[i].sourceCompTag);
        const auto* dst = doc.findComponent(links[i].targetCompTag);
        if (!src || !dst || !src->part || !dst->part) return false;
        incoming.try_emplace(src->part.get(), 0);
        ++incoming[dst->part.get()];
        outgoing[src->part.get()].push_back(i);
    }
    std::vector<const PartDocument*> ready;
    for (const auto& [part, count] : incoming) if (!count) ready.push_back(part);
    for (size_t j = 0; j < ready.size(); ++j) {
        for (size_t i : outgoing[ready[j]]) {
            order.push_back(i);
            const auto* dst = doc.findComponent(links[i].targetCompTag)->part.get();
            if (--incoming[dst] == 0) ready.push_back(dst);
        }
    }
    return order.size() == links.size();
}

// Modeling edits must report a failed transform instead of importing geometry in the wrong frame.
Result<BrepBody> transformForModeling(const BrepBody& body, const RigidTransform& xf) {
    if (!finiteVector(xf.trans) || !std::all_of(xf.rot.begin(), xf.rot.end(), [](double n) { return std::isfinite(n); }))
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid component transform");
    try {
        gp_Trsf transform;
        transform.SetValues(xf.rot[0], xf.rot[1], xf.rot[2], xf.trans.x,
                            xf.rot[3], xf.rot[4], xf.rot[5], xf.trans.y,
                            xf.rot[6], xf.rot[7], xf.rot[8], xf.trans.z);
        BRepBuilderAPI_Transform copy(body.shape(), transform, true);
        if (copy.IsDone() && !copy.Shape().IsNull()) return Result<BrepBody>::success(BrepBody(copy.Shape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry,
                                          e.GetMessageString() ? e.GetMessageString() : "Body transform failed");
    }
    return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Body transform failed");
}

Result<BrepBody> linkedGeometry(const AssemblyDocument& doc, const WaveGeometryLink& link, TopoRef* boundRef = nullptr) {
    const auto* src = doc.findComponent(link.sourceCompTag);
    const auto* dst = doc.findComponent(link.targetCompTag);
    if (!src || !dst || !src->part || !dst->part)
        return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "inter-part link source or target part is missing");
    const auto& ref = link.sourceRef;
    const SceneBodyObject* body = src->part->findBody(ref.sceneBodyTag);
    if (!body && ref.bodyFeatureTag) {
        body = src->part->findBody(ref.bodyFeatureTag);
        if (!body) {
            const auto* feature = src->part->findFeature(ref.bodyFeatureTag);
            if (feature && !feature->producedBodyTags.empty()) body = src->part->findBody(feature->producedBodyTags.front());
        }
    }
    if (!body && !ref.sceneBodyTag && !ref.bodyFeatureTag) body = src->part->primarySolidBody();
    if (!body || body->brep.isNull())
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "inter-part link source body could not be resolved");
    const auto& brep = body->brep;
    TopoRef bound = ref;
    Result<BrepBody> extracted;
    if (link.copyWholeBody || ref.kind == SubshapeKind::Solid) {
        if (!brep.solidCount()) return Result<BrepBody>::failure(ErrorCode::InvalidInput, "inter-part link source is not a solid");
        extracted = ModelingOps::extractGeometry(brep, {}, true);
    } else if (ref.kind == SubshapeKind::Face) {
        const int face = ref.surfKind == AnalyticSurfaceKind::Other && ref.characteristicSize == 0
                         ? ref.transientIndex : brep.resolveFaceRef(ref);
        extracted = ModelingOps::extractGeometry(brep, {face}, false);
        if (boundRef && extracted.ok()) bound = brep.makeFaceRef(face, ref.bodyFeatureTag);
    } else if (ref.kind == SubshapeKind::Edge) {
        const int edge = ref.curveKind == AnalyticCurveKind::Other && ref.characteristicSize == 0
                         ? ref.transientIndex : brep.resolveEdgeRef(ref);
        if (edge < 1 || edge > brep.edgeCount()) return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid inter-part link edge");
        extracted = Result<BrepBody>::success(BrepBody(brep.edgeAt(edge)));
        if (boundRef) bound = brep.makeEdgeRef(edge, ref.bodyFeatureTag);
    } else {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Select a face, edge or solid for inter-part link");
    }
    if (!extracted.ok()) return extracted;
    if (boundRef) {
        bound.sceneBodyTag = body->bodyTag;
        bound.componentInstanceTag = src->instanceTag;
        bound.exactPickPoint = ref.exactPickPoint;
        bound.hasExactPickPoint = ref.hasExactPickPoint;
        *boundRef = bound;
    }
    const auto relative = doc.designWorldTransform(*dst).inverse().compose(doc.designWorldTransform(*src));
    return transformForModeling(*extracted.value, relative);
}

SafeTag insertWaveFeature(PartDocument& target, const WaveGeometryLink& link, BrepBody geometry) {
    FeatureRecord feature;
    feature.kind = FeatureKind::ImportedBody;
    feature.name = "关联链接几何";
    feature.paramsJson = nlohmann::json{{"waveLinkId", link.linkId},
        {"isCurve", !link.copyWholeBody && link.sourceRef.kind == SubshapeKind::Edge}}.dump();
    feature.importedSourceBody = std::move(geometry);
    return target.addFeature(std::move(feature), false);
}

bool ownsWaveFeature(const FeatureRecord* feature, SafeTag id) {
    if (!feature || feature->kind != FeatureKind::ImportedBody) return false;
    const auto params = nlohmann::json::parse(feature->paramsJson, nullptr, false);
    return params.is_object() && params.value("waveLinkId", kNullTag) == id;
}

} // namespace

Result<SafeTag> AssemblyDocument::createWaveLink(SafeTag source, const TopoRef& ref, SafeTag target, bool whole) {
    auto* dst = findComponent(target);
    if (!availablePart(*this, findComponent(source)) || !availablePart(*this, dst) ||
        (ref.componentInstanceTag && ref.componentInstanceTag != source))
        return Result<SafeTag>::failure(ErrorCode::InvalidInput, "Invalid inter-part link component selection");
    WaveGeometryLink link{nextTag_, source, target, ref, kNullTag, whole};
    auto proposed = waveLinks_;
    proposed.push_back(link);
    std::vector<size_t> order;
    if (!orderWaveLinks(*this, proposed, order))
        return Result<SafeTag>::failure(ErrorCode::AssemblyConflict, "Circular inter-part link part dependency");
    auto geometry = linkedGeometry(*this, link, &link.sourceRef);
    if (!geometry.ok()) return Result<SafeTag>::failure(geometry.code, geometry.message);
    const int rollback = dst->part->rollbackIndex();
    link.createdFeatureTagInTarget = insertWaveFeature(*dst->part, link, std::move(*geometry.value));
    std::string message;
    const auto status = dst->part->regenerateAll(&message);
    if (status != ErrorCode::Ok) {
        dst->part->deleteFeature(link.createdFeatureTagInTarget, false);
        dst->part->setRollbackIndex(rollback);
        return Result<SafeTag>::failure(status, message);
    }
    waveLinks_.push_back(link);
    ++nextTag_;
    return Result<SafeTag>::success(link.linkId);
}

ErrorCode AssemblyDocument::updateAllWaveLinks() {
    std::vector<size_t> order;
    if (!orderWaveLinks(*this, waveLinks_, order)) return ErrorCode::AssemblyConflict;
    struct Previous { PartDocument* part; FeatureRecord* feature; BrepBody body; };
    std::vector<Previous> previous;
    ErrorCode status = ErrorCode::Ok;
    for (size_t i : order) {
        const auto& link = waveLinks_[i];
        auto* dst = findComponent(link.targetCompTag);
        if (!availablePart(*this, dst) || !availablePart(*this, findComponent(link.sourceCompTag))) continue;
        auto* feature = dst->part->findFeature(link.createdFeatureTagInTarget);
        if (!ownsWaveFeature(feature, link.linkId)) { status = ErrorCode::InvalidInput; break; }
        auto geometry = linkedGeometry(*this, link);
        if (!geometry.ok()) { status = geometry.code; break; }
        previous.push_back({dst->part.get(), feature, feature->importedSourceBody});
        feature->importedSourceBody = std::move(*geometry.value);
        status = dst->part->regenerateAll();
        if (status != ErrorCode::Ok) break;
    }
    if (status != ErrorCode::Ok) {
        std::unordered_set<PartDocument*> dirty;
        for (auto& entry : previous) {
            entry.feature->importedSourceBody = std::move(entry.body);
            dirty.insert(entry.part);
        }
        for (auto* part : dirty) part->regenerateAll();
    }
    return status;
}

bool AssemblyDocument::replaceComponentPart(SafeTag tag, std::shared_ptr<PartDocument> replacement, bool solve) {
    auto* comp = findComponent(tag);
    if (!comp || comp->isSubAssemblyNode || !replacement) return false;
    auto original = comp->part;
    const auto previousMates = mates_;
    std::vector<RigidTransform> previousTransforms;
    for (const auto& c : components_) previousTransforms.push_back(c.transform);
    comp->part = replacement;
    const auto previousLinks = waveLinks_;
    const int rollback = replacement->rollbackIndex();
    std::vector<SafeTag> inserted;
    bool linked = false, success = true;
    for (auto& link : waveLinks_) {
        linked |= link.sourceCompTag == tag || link.targetCompTag == tag;
        if (link.targetCompTag != tag || ownsWaveFeature(replacement->findFeature(link.createdFeatureTagInTarget), link.linkId)) continue;
        auto geometry = linkedGeometry(*this, link);
        if (!geometry.ok()) { success = false; break; }
        link.createdFeatureTagInTarget = insertWaveFeature(*replacement, link, std::move(*geometry.value));
        inserted.push_back(link.createdFeatureTagInTarget);
    }
    // Solve before propagating geometry into any downstream prototype.
    if (!success || (!inserted.empty() && replacement->regenerateAll() != ErrorCode::Ok) ||
        (solve && !solveMates().converged) || (linked && updateAllWaveLinks() != ErrorCode::Ok)) {
        mates_ = previousMates;
        for (size_t i = 0; i < components_.size(); ++i) components_[i].transform = previousTransforms[i];
        for (auto id : inserted) replacement->deleteFeature(id, false);
        if (!inserted.empty()) replacement->setRollbackIndex(rollback);
        waveLinks_ = previousLinks;
        comp->part = original;
        return false;
    }
    comp->isStandardFastenerOrShaft = isStandardOccurrence(comp->instanceName, *replacement);
    return true;
}

ErrorCode AssemblyDocument::applyAssemblyCut(const BrepBody& toolWorld, const std::vector<SafeTag>& targets) {
    if (toolWorld.isNull() || toolWorld.solidCount() == 0 || targets.empty()) return ErrorCode::InvalidInput;
    struct Cut {
        AssemblyComponent* comp;
        std::shared_ptr<PartDocument> part;
        BrepBody tool;
        std::vector<SafeTag> solids, addedFeatures;
        int rollback;
    };
    std::vector<Cut> cuts;
    std::unordered_set<SafeTag> unique;
    for (auto tag : targets) {
        if (!unique.insert(tag).second) continue;
        auto* comp = findComponent(tag);
        if (!availablePart(*this, comp)) return ErrorCode::InvalidInput;
        auto localTool = transformForModeling(toolWorld, designWorldTransform(*comp).inverse());
        if (!localTool.ok()) return localTool.code;
        Cut cut{comp, comp->part, std::move(*localTool.value), {}, {}, comp->part->rollbackIndex()};
        // Occurrences of one prototype can require different part-local cuts.
        if (std::any_of(components_.begin(), components_.end(), [&](const auto& other) {
                return other.instanceTag != tag && other.part == cut.part;
            })) {
            cut.part = comp->part->cloneIndependentVariant();
            if (!cut.part) return ErrorCode::IoError;
            cut.part->setPartName(comp->part->partName() + "_装配切除_" + std::to_string(tag));
        }
        for (const auto& body : cut.part->activeBodies())
            if (!body.isSheet && !body.isCurve && body.brep.solidCount()) cut.solids.push_back(body.bodyTag);
        if (cut.solids.empty()) return ErrorCode::NoWorkPart;
        cuts.push_back(std::move(cut));
    }
    for (auto& cut : cuts) {
        FeatureRecord tool;
        tool.kind = FeatureKind::ImportedBody;
        tool.name = "装配切除刀具体";
        tool.paramsJson = "{}";
        tool.importedSourceBody = std::move(cut.tool);
        const auto toolTag = cut.part->addFeature(std::move(tool), false);
        cut.addedFeatures.push_back(toolTag);
        for (auto solid : cut.solids) {
            FeatureRecord subtract;
            subtract.kind = FeatureKind::Boolean;
            subtract.name = "装配切除";
            subtract.paramsJson = nlohmann::json{{"mode", static_cast<int>(BooleanMode::Subtract)},
                {"targetBodyTag", solid}, {"toolBodyTag", toolTag}, {"keepToolBody", solid != cut.solids.back()}}.dump();
            cut.addedFeatures.push_back(cut.part->addFeature(std::move(subtract), false));
        }
        auto status = cut.part->regenerateAll();
        if (status != ErrorCode::Ok) {
            for (auto& applied : cuts) {
                if (applied.part != applied.comp->part || applied.addedFeatures.empty()) continue;
                for (auto id : applied.addedFeatures) applied.part->deleteFeature(id, false);
                applied.part->setRollbackIndex(applied.rollback);
            }
            return status;
        }
    }
    for (auto& cut : cuts) cut.comp->part = std::move(cut.part);
    return ErrorCode::Ok;
}

AssemblySolveReport AssemblyDocument::solveCandidate(const AssemblyMate& mate, AssemblyDocument& trial) const {
    if (mate.mateTag && std::any_of(mates_.begin(), mates_.end(), [&](const auto& m) {
            return m.mateTag == mate.mateTag;
        })) return {false, 0, 1.0, 1, "约束标识重复"};
    // Prototypes provide read-only anchors. Never copy their geometry or the undo stacks.
    trial.nextTag_ = nextTag_;
    trial.components_ = components_;
    trial.mates_ = mates_;
    trial.addMate(mate, false);
    return trial.solveMates();
}

AssemblySolveReport AssemblyDocument::evaluateMateCandidate(const AssemblyMate& candidate) const {
    AssemblyDocument trial;
    return solveCandidate(candidate, trial);
}

Result<SafeTag> AssemblyDocument::tryAddMate(AssemblyMate mate) {
    AssemblyDocument trial;
    const auto report = solveCandidate(mate, trial);
    if (!report.converged)
        return Result<SafeTag>::failure(ErrorCode::AssemblyConflict, report.statusTextZh);
    for (size_t i = 0; i < components_.size(); ++i) components_[i].transform = trial.components_[i].transform;
    nextTag_ = trial.nextTag_;
    mates_ = std::move(trial.mates_);
    return Result<SafeTag>::success(mates_.back().mateTag);
}

SafeTag AssemblyDocument::addMate(AssemblyMate mate, bool solveNow) {
    if (solveNow) return tryAddMate(std::move(mate)).value.value_or(kNullTag);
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

RigidTransform AssemblyDocument::designWorldTransform(const AssemblyComponent& comp) const noexcept {
    return ComponentPath(*this, comp).world(false);
}

RigidTransform AssemblyDocument::displayWorldTransform(const AssemblyComponent& comp) const noexcept {
    return ComponentPath(*this, comp).world(explodedActive_);
}

RigidTransform AssemblyDocument::parentDesignWorldTransform(const AssemblyComponent& comp) const noexcept {
    const auto* parent = findComponent(comp.parentComponentTag);
    return parent ? designWorldTransform(*parent) : RigidTransform::identity();
}

bool AssemblyDocument::isEffectivelySuppressed(const AssemblyComponent& comp) const noexcept {
    const ComponentPath path(*this, comp);
    return !path.valid || path.suppressed;
}

bool AssemblyDocument::isEffectivelyVisible(const AssemblyComponent& comp) const noexcept {
    const ComponentPath path(*this, comp);
    return path.valid && !path.suppressed && path.visible;
}

RigidTransform AssemblyDocument::effectiveTransform(const AssemblyComponent& comp) const noexcept {
    return displayWorldTransform(comp);
}

namespace {
// Keep reference geometry in design coordinates even when the view is exploded.
BoundingBox3D designGeometryBounds(const AssemblyDocument& doc, bool forFraming) {
    BoundingBox3D all, solids;
    detail::FramingBounds framing;
    if (forFraming) framing.reserve(doc.components().size());
    for (const auto& comp : doc.components()) {
        if (!comp.part || comp.isSubAssemblyNode) continue;
        const ComponentPath path(doc, comp);
        if (!path.valid || path.suppressed || !path.visible) continue;
        const RigidTransform xf = path.world(false);
        for (const auto& b : comp.part->activeBodies()) {
            if (b.brep.isNull()) continue;
            if (forFraming) {
                const auto& layers = comp.part->layers();
                const auto tag = layers.allObjectProps().contains(b.bodyTag) ? b.bodyTag : b.ownerFeatureTag;
                if (!layers.isObjectVisible(tag)) continue;
            }
            const auto local = b.mesh.bounds.valid() ? b.mesh.bounds : b.brep.boundingBox();
            const auto placed = detail::placedBounds(local, xf);
            if (forFraming && !framing.expand(placed)) continue;
            if (!b.isSheet && !b.isCurve) solids.expand(placed);
            if (!forFraming) all.expand(placed);
        }
    }
    // Preserve the usual solids-first origin unless the visible geometry
    // establishes a separate core, which may itself include open sheets.
    if (forFraming) return framing.bounds(solids);
    return solids.valid() ? solids : all;
}
} // namespace

BoundingBox3D AssemblyDocument::computeWorldBoundingBox() const {
    return designGeometryBounds(*this, false);
}

bool AssemblyDocument::recenterReferenceCsysToGeometry() {
    const BoundingBox3D box = designGeometryBounds(*this, true);
    if (!box.valid()) return false;
    referenceCsys_.origin = box.center();
    return true;
}

void AssemblyDocument::clearExplosion() {
    for (auto& comp : components_) {
        comp.explosionOffset = {0.0, 0.0, 0.0};
    }
    explodedActive_ = false;
}

bool AssemblyDocument::setComponentExplosionOffset(SafeTag tag, const Vec3& delta) {
    auto* comp = findComponent(tag);
    if (!comp || !finiteVector(delta)) return false;
    comp->explosionOffset = delta;
    return true;
}

void AssemblyDocument::saveArrangement(const std::string& name) {
    AssemblyArrangement saved;
    if (!name.empty()) saved.name = name;
    saved.exploded = explodedActive_;
    for (const auto& c : components_) {
        saved.componentTransforms.emplace_back(c.instanceTag, designWorldTransform(c));
        if (c.suppressed) saved.suppressedComponentTags.push_back(c.instanceTag);
    }
    const auto it = std::find_if(arrangements_.begin(), arrangements_.end(),
                                 [&](const auto& a) { return a.name == saved.name; });
    if (it == arrangements_.end()) arrangements_.push_back(std::move(saved));
    else *it = std::move(saved);
}

bool AssemblyDocument::activateArrangement(const std::string& name) {
    const auto requested = name.empty() ? AssemblyArrangement{}.name : name;
    const auto it = std::find_if(arrangements_.begin(), arrangements_.end(),
                                 [&](const auto& a) { return a.name == requested; });
    if (it == arrangements_.end()) return false;
    // Restore ancestors before children, including after intervening reparenting.
    auto poses = it->componentTransforms;
    auto depth = [&](SafeTag tag) {
        const auto* c = findComponent(tag);
        return c ? ComponentPath(*this, *c).size : size_t{0};
    };
    std::stable_sort(poses.begin(), poses.end(), [&](const auto& a, const auto& b) { return depth(a.first) < depth(b.first); });
    for (const auto& [tag, world] : poses) {
        auto* c = findComponent(tag);
        if (!c) continue;
        c->transform = localPlacement(*this, *c, world);
        c->suppressed = std::find(it->suppressedComponentTags.begin(), it->suppressedComponentTags.end(), tag)
                         != it->suppressedComponentTags.end();
    }
    explodedActive_ = it->exploded;
    if (!availablePart(*this, activeWorkComponent())) activeWorkCompTag_ = kNullTag;
    return true;
}

void AssemblyDocument::stepKinematicMotion(SafeTag driverTag, const Vec3& origin, const Vec3& axis, double degrees,
    SafeTag drivenTag, const Vec3& drivenOrigin, const Vec3& drivenAxis, double ratio) {
    auto* driver = findComponent(driverTag);
    auto* driven = findComponent(drivenTag);
    if (!availablePart(*this, driver) || !finiteVector(origin) || !validDirection(axis) || !std::isfinite(degrees)) return;
    const bool coupled = drivenTag && ratio != 0;
    if (coupled && (driver == driven || !availablePart(*this, driven) || !finiteVector(drivenOrigin) ||
                    !validDirection(drivenAxis) || !std::isfinite(ratio * degrees))) return;
    auto rotate = [&](AssemblyComponent& c, const Vec3& p, const Vec3& n, double angle) {
        const auto rotation = RigidTransform::axisAngle(p, n.normalized(), angle * (kPi / 180));
        c.transform = localPlacement(*this, c, rotation.compose(designWorldTransform(c)));
    };
    rotate(*driver, origin, axis, degrees);
    if (coupled) rotate(*driven, drivenOrigin, drivenAxis, -degrees * ratio);
}

ComponentDofInfo AssemblyDocument::analyzeComponentDof(SafeTag tag) const {
    ComponentDofInfo info;
    info.instanceTag = tag;
    info.translationalDofCount = info.rotationalDofCount = 0;
    const auto* comp = findComponent(tag);
    if (!comp) { info.summaryZh = "组件不存在"; return info; }
    const ComponentPath path(*this, *comp);
    const auto pose = designWorldTransform(*comp);
    info.originWorld = pose.trans;
    if (!path.valid || path.suppressed) { info.summaryZh = "组件未激活"; return info; }
    std::unordered_set<SafeTag> fixed;
    std::unordered_map<SafeTag, std::vector<size_t>> edges;
    for (const auto& c : components_)
        if (c.fixed || c.isSubAssemblyNode) fixed.insert(c.instanceTag);
    for (size_t i = 0; i < mates_.size(); ++i) {
        const auto& m = mates_[i];
        if (m.suppressed) continue;
        if (m.kind == AssemblyMateKind::Fix) {
            fixed.insert(findComponent(m.compATag) ? m.compATag : m.compBTag);
            continue;
        }
        const auto* a = findComponent(m.compATag);
        const auto* b = findComponent(m.compBTag);
        if (!a || !b || a == b || a->isSubAssemblyNode || b->isSubAssemblyNode ||
            isEffectivelySuppressed(*a) || isEffectivelySuppressed(*b)) continue;
        edges[m.compATag].push_back(i);
        edges[m.compBTag].push_back(i);
    }
    if (fixed.contains(tag)) { info.summaryZh = "完全固定 (0 自由度)"; return info; }

    // Traverse the active mechanism. Grounded occurrences supply anchors only.
    std::vector<PreparedMate> prepared;
    std::vector<RigidTransform> poses{pose};
    std::unordered_map<SafeTag, int> index{{tag, 0}};
    std::vector<SafeTag> movable{tag};
    std::unordered_set<size_t> visited;
    auto slot = [&](const AssemblyComponent& c) {
        const auto [it, added] = index.try_emplace(c.instanceTag, static_cast<int>(poses.size()));
        if (added) {
            poses.push_back(designWorldTransform(c));
            if (!fixed.contains(c.instanceTag)) movable.push_back(c.instanceTag);
        }
        return it->second;
    };
    for (size_t pos = 0; pos < movable.size(); ++pos) {
        for (auto i : edges[movable[pos]]) {
            if (!visited.insert(i).second) continue;
            const auto& mate = mates_[i];
            const auto& a = *findComponent(mate.compATag);
            const auto& b = *findComponent(mate.compBTag);
            prepared.push_back({i, slot(a), slot(b), resolveLocalAnchor(a, mate.refA), resolveLocalAnchor(b, mate.refB)});
        }
    }
    if (prepared.empty()) {
        info.freeTranslationAxesWorld.assign(kWorldAxes.begin(), kWorldAxes.end());
        info.freeRotationAxesWorld = info.freeTranslationAxesWorld;
    } else {
        auto residual = [&]() -> Eigen::VectorXd {
            std::vector<double> values;
            values.reserve(prepared.size() * 6);
            for (const auto& pm : prepared) appendMateResiduals(mates_[pm.mateIndex], pm, poses, &values);
            return Eigen::Map<const Eigen::VectorXd>(values.data(), values.size());
        };
        constexpr double h = 1e-5;
        Eigen::MatrixXd full(residual().size(), 6 * movable.size());
        for (Eigen::Index col = 0; col < full.cols(); ++col) {
            const Vec3 axis = kWorldAxes[col % 3];
            auto& current = poses[index.at(movable[col / 6])];
            const auto initial = current;
            auto perturb = [&](double step) {
                const auto delta = col % 6 < 3 ? RigidTransform::translation(axis * step)
                                               : RigidTransform::axisAngle(initial.trans, axis, step);
                current = delta.compose(initial);
                return residual();
            };
            const auto plus = perturb(h);
            full.col(col) = (plus - perturb(-h)) / (2 * h);
            current = initial;
        }
        if (!full.allFinite()) { info.summaryZh = "约束雅可比矩阵存在非有限值"; return info; }
        // A target twist v is feasible iff J_target*v is in the range of J_neighbors.
        // Eliminate that range before splitting translation and rotation of this occurrence.
        Eigen::MatrixXd jacobian = full.leftCols(6);
        if (full.cols() > 6) {
            Eigen::JacobiSVD<Eigen::MatrixXd> neighbors(full.rightCols(full.cols() - 6), Eigen::ComputeThinU);
            const auto rank = (neighbors.singularValues().array() > 1e-7).count();
            const auto range = neighbors.matrixU().leftCols(rank);
            jacobian -= (range * (range.transpose() * jacobian)).eval();
        }
        // Jt*v + Jr*w = 0. Pure translations span ker(Jt). An angular velocity
        // is feasible if its residual lies in range(Jt), e.g. rotation about an offset pin.
        auto nullAxes = [](const Eigen::JacobiSVD<Eigen::MatrixXd>& svd, Eigen::Index rank, std::vector<Vec3>& axes) {
            for (Eigen::Index j = rank; j < 3; ++j) {
                const auto v = svd.matrixV().col(j);
                axes.emplace_back(v[0], v[1], v[2]);
            }
        };
        Eigen::JacobiSVD<Eigen::MatrixXd> translation(jacobian.leftCols(3), Eigen::ComputeThinU | Eigen::ComputeFullV);
        const Eigen::Index rank = (translation.singularValues().array() > 1e-7).count();
        nullAxes(translation, rank, info.freeTranslationAxesWorld);
        const auto range = translation.matrixU().leftCols(rank);
        Eigen::MatrixXd angular = jacobian.rightCols(3);
        angular -= (range * (range.transpose() * angular)).eval();
        Eigen::JacobiSVD<Eigen::MatrixXd> rotation(angular, Eigen::ComputeFullV);
        const double tolerance = 1e-7 * std::max(1.0, jacobian.rightCols(3).norm());
        nullAxes(rotation, (rotation.singularValues().array() > tolerance).count(), info.freeRotationAxesWorld);
    }
    info.translationalDofCount = static_cast<int>(info.freeTranslationAxesWorld.size());
    info.rotationalDofCount = static_cast<int>(info.freeRotationAxesWorld.size());
    info.summaryZh = info.translationalDofCount + info.rotationalDofCount == 0 ? "完全固定 (0 自由度)" :
        "剩余: " + std::to_string(info.translationalDofCount) + " 平移 + " + std::to_string(info.rotationalDofCount) + " 旋转自由度";
    return info;
}

std::vector<ExplosionTraceSegment> AssemblyDocument::computeExplosionTraceLines() const {
    std::vector<ExplosionTraceSegment> traces;
    traces.reserve(components_.size());

    for (const auto& comp : components_) {
        const ComponentPath path(*this, comp);
        if (!path.visible || path.suppressed || comp.isSubAssemblyNode) {
            continue;
        }
        Vec3 cog{0.0, 0.0, 0.0};
        if (const BrepBody* b = findComponentBrep(comp)) {
            const BoundingBox3D box = b->boundingBox();
            if (box.valid()) {
                cog = box.center();
            }
        }
        const Vec3 startWorld = designWorldTransform(comp).applyPoint(cog);
        const Vec3 endWorld = displayWorldTransform(comp).applyPoint(cog);
        if ((endWorld - startWorld).lengthSq() > 1e-6) {
            ExplosionTraceSegment seg;
            seg.startWorld = startWorld;
            seg.endWorld = endWorld;
            seg.compTag = comp.instanceTag;
            traces.push_back(seg);
        }
    }
    return traces;
}

AssemblySolveReport AssemblyDocument::solveMates() {
    AssemblySolveReport report;
    if (mates_.empty()) {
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
    std::vector<bool> inactive(components_.size(), false);
    bool anyExplicitlyFixed = false;
    for (std::size_t i = 0; i < components_.size(); ++i) {
        const ComponentPath path(*this, components_[i]);
        inactive[i] = components_[i].isSubAssemblyNode || path.suppressed || !path.valid;
        if (inactive[i]) { compFixed[i] = true; continue; }
        if (components_[i].fixed) {
            compFixed[i] = true;
            anyExplicitlyFixed = true;
        }
    }
    auto inactiveMate = [&](const AssemblyMate& m) {
        auto inactiveTag = [&](SafeTag tag) {
            const auto it = tagToCompIdx.find(tag);
            return it != tagToCompIdx.end() && inactive[it->second];
        };
        if (m.kind == AssemblyMateKind::Fix)
            return inactiveTag(tagToCompIdx.contains(m.compATag) ? m.compATag : m.compBTag);
        return inactiveTag(m.compATag) || inactiveTag(m.compBTag);
    };
    for (auto& mate : mates_) {
        if (mate.suppressed || inactiveMate(mate)) {
            continue;
        }
        if (mate.kind == AssemblyMateKind::Fix) {
            const auto itA = tagToCompIdx.find(mate.compATag);
            if (itA != tagToCompIdx.end()) {
                compFixed[static_cast<std::size_t>(itA->second)] = true;
                anyExplicitlyFixed = true;
            } else {
                const auto itB = tagToCompIdx.find(mate.compBTag);
                if (itB != tagToCompIdx.end()) {
                    compFixed[static_cast<std::size_t>(itB->second)] = true;
                    anyExplicitlyFixed = true;
                }
            }
            mate.satisfied = itA != tagToCompIdx.end() || tagToCompIdx.contains(mate.compBTag);
            mate.residualError = mate.satisfied ? 0.0 : 1.0;
        }
    }
    if (!anyExplicitlyFixed) {
        const auto first = std::find(inactive.begin(), inactive.end(), false);
        if (first != inactive.end()) compFixed[first - inactive.begin()] = true;
    }

    // Resolve part-local anchors for all active non-Fix mates
    std::vector<PreparedMate> activeMates;
    for (std::size_t mIdx = 0; mIdx < mates_.size(); ++mIdx) {
        AssemblyMate& mate = mates_[mIdx];
        if (mate.suppressed || inactiveMate(mate) || mate.kind == AssemblyMateKind::Fix) {
            continue;
        }
        const auto itA = tagToCompIdx.find(mate.compATag);
        const auto itB = tagToCompIdx.find(mate.compBTag);
        if (itA == tagToCompIdx.end() || itB == tagToCompIdx.end() || itA->second == itB->second ||
            !std::isfinite(mate.valueMmOrDeg) || !finiteVector(mate.refA.direction) ||
            !finiteVector(mate.refB.direction) || !finiteVector(mate.refA.centroid) ||
            !finiteVector(mate.refB.centroid) || mate.kind < AssemblyMateKind::Fix ||
            mate.kind > AssemblyMateKind::Center) {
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
        activeMates.push_back(pm);
    }

    // Allocate Jacobian blocks only for movable participants. A single new mate
    // in a large assembly should not solve for thousands of unrelated occurrences.
    std::vector<bool> participates(components_.size(), false);
    for (const auto& pm : activeMates) participates[pm.compAIdx] = participates[pm.compBIdx] = true;
    std::vector<int> movableCompIndices;
    std::vector<Vec3> localCentroids(components_.size());
    for (size_t i = 0; i < components_.size(); ++i) {
        if (compFixed[i] || !participates[i]) continue;
        movableCompIndices.push_back(static_cast<int>(i));
        if (const auto* body = findComponentBrep(components_[i]))
            localCentroids[i] = body->boundingBox().center();
    }

    // Hold all candidate poses separately. The document stays at its original local
    // transforms until every active constraint has passed both physical tolerances.
    auto finitePose = [](const RigidTransform& xf) {
        return finiteVector(xf.trans) && std::all_of(xf.rot.begin(), xf.rot.end(),
                                                    [](double n) { return std::isfinite(n); });
    };
    std::vector<RigidTransform> originalWorld;
    originalWorld.reserve(components_.size());
    for (const auto& comp : components_) {
        originalWorld.push_back(designWorldTransform(comp));
        if (!finitePose(originalWorld.back()))
            return {false, 0, std::numeric_limits<double>::max(), 1, "组件位姿存在非有限值，装配求解已取消"};
    }
    auto curXfs = originalWorld;
    bool diverged = false;

    // Escape exact 180-deg / collinear antipodal stationary points (where nA x nB == 0
    // causes rotational gradient to vanish before LM starts)
    if (!movableCompIndices.empty()) {
        for (const PreparedMate& pm : activeMates) {
            const AssemblyMate& mate = mates_[pm.mateIndex];
            const Vec3 nA = curXfs[static_cast<std::size_t>(pm.compAIdx)].applyVector(pm.anchorA.localDir).normalized();
            const Vec3 nB = curXfs[static_cast<std::size_t>(pm.compBIdx)].applyVector(pm.anchorB.localDir).normalized();
            const double crossLen = nA.cross(nB).length();
            if (crossLen < 1e-4) {
                const auto error = appendMateResiduals(mate, pm, curXfs, nullptr);
                if (std::abs(error.angularRad) > 1e-4) {
                    const int movIdx = !compFixed[static_cast<std::size_t>(pm.compBIdx)]
                                           ? pm.compBIdx
                                           : (!compFixed[static_cast<std::size_t>(pm.compAIdx)] ? pm.compAIdx : -1);
                    if (movIdx >= 0) {
                        const Vec3 pivot = curXfs[static_cast<std::size_t>(movIdx)]
                                               .applyPoint(localCentroids[static_cast<std::size_t>(movIdx)]);
                        const Vec3 nudgeAxis = perpendicularUnit(nB);
                        const RigidTransform nudge = RigidTransform::axisAngle(
                            pivot, nudgeAxis, std::min(0.12, std::abs(error.angularRad)));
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
            if (angle <= 1e-14 && trans.lengthSq() == 0) continue;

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
        rStd.reserve(activeMates.size() * 6);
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
    if (numVars > 0 && !activeMates.empty()) {
        constexpr int kMaxIters = 80;
        constexpr double kFdEps = 1e-7;
        double lambda = 1e-3;

        Eigen::VectorXd r = evalResidualVec(curXfs);
        double cost = 0.5 * r.squaredNorm();

        for (int iter = 0; iter < kMaxIters; ++iter) {
            if (!std::isfinite(cost) || !r.allFinite()) { diverged = true; break; }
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
            if (!JtJ.allFinite() || !g.allFinite()) { diverged = true; break; }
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

                if (!dx.allFinite()) { diverged = true; break; }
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

                if (!std::isfinite(costCand) || !std::all_of(candXfs.begin(), candXfs.end(), finitePose)) {
                    diverged = true;
                    break;
                }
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

    auto measure = [&](const std::vector<RigidTransform>& poses) {
        for (const auto& pm : activeMates) {
            auto& mate = mates_[pm.mateIndex];
            const auto error = appendMateResiduals(mate, pm, poses, nullptr);
            mate.satisfied = error.satisfied();
            mate.residualError = error.maximum();
        }
        report.maxResidual = 0;
        report.unsatisfiedCount = 0;
        int count = 0;
        for (const auto& mate : mates_) {
            if (mate.suppressed || inactiveMate(mate)) continue;
            ++count;
            if (!mate.satisfied) ++report.unsatisfiedCount;
            report.maxResidual = std::max(report.maxResidual, mate.residualError);
        }
        return count;
    };
    report.iterations = iterUsed;
    const int activeCount = measure(curXfs);
    report.converged = !diverged && report.unsatisfiedCount == 0;
    if (report.converged) {
        for (const int i : movableCompIndices) {
            // Preserve unrelated occurrences and their exact local coordinates.
            if (curXfs[i].rot == originalWorld[i].rot &&
                (curXfs[i].trans - originalWorld[i].trans).lengthSq() == 0) continue;
            components_[i].transform = localPlacement(*this, components_[i], curXfs[i]);
        }
    } else {
        // Reject even an improved least-squares compromise on contradictory mates.
        // Residuals shown to callers describe the actual retained assembly.
        measure(originalWorld);
    }

    std::ostringstream status;
    if (diverged) {
        status << "装配求解出现非有限结果，已保留原位姿";
    } else if (report.converged) {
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
        const ComponentPath path(*this, comp);
        if (path.suppressed || comp.isSubAssemblyNode) continue;
        const auto world = designWorldTransform(comp);
        if (const BrepBody* b = findComponentBrep(comp)) {
            const BoundingBox3D wb = b->transformed(world).boundingBox();
            if (wb.valid()) {
                worldCenters[i] = wb.center();
                compDiags[i] = std::max(8.0, wb.diagonal());
                assyBox.expand(wb);
                continue;
            }
        }
        worldCenters[i] = world.trans;
        assyBox.expand(worldCenters[i]);
    }

    const Vec3 assyCentroid = assyBox.center();
    const double assyDiag = std::max(40.0, assyBox.diagonal());

    for (std::size_t i = 0; i < components_.size(); ++i) {
        AssemblyComponent& comp = components_[i];
        const ComponentPath path(*this, comp);
        if (path.suppressed || comp.isSubAssemblyNode || comp.fixed || (i == 0 && components_.size() > 1)) {
            comp.explosionOffset = {0.0, 0.0, 0.0};
            continue;
        }

        // Detect fasteners / pins / shafts via naming or dominant cylindrical surface area
        bool isAxialPart = comp.isStandardFastenerOrShaft ||
                           (comp.part && comp.part->partName().find("GB276") != std::string::npos);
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
            Vec3 worldAxis = designWorldTransform(comp).applyVector(bestCylAxisLocal).normalized();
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
    return runInterferenceCheckWithClearance(0.0);
}

std::vector<InterferencePair> AssemblyDocument::runInterferenceCheckWithClearance(double requiredClearanceMm) const {
    if (!std::isfinite(requiredClearanceMm) || requiredClearanceMm < 0)
        throw std::invalid_argument("安全间隙必须为非负有限值");
    struct Entry {
        const AssemblyComponent& component;
        const BrepBody& local;
        RigidTransform pose;
        BoundingBox3D bounds;
        BrepBody world;

        const TopoDS_Shape& shape() {
            if (world.isNull()) {
                auto transformed = transformForModeling(local, pose);
                if (!transformed.ok()) throw std::runtime_error(component.instanceName + " " + transformed.message);
                world = std::move(*transformed.value);
            }
            return world.shape();
        }
    };

    std::vector<Entry> entries;
    for (const auto& comp : components_) {
        if (!comp.part || comp.isSubAssemblyNode || isEffectivelySuppressed(comp)) continue;
        const auto pose = designWorldTransform(comp);
        for (const auto& body : comp.part->activeBodies()) {
            if (body.brep.isNull() || body.brep.solidCount() == 0) continue;
            const auto box = detail::placedBounds(body.brep.boundingBox(), pose);
            if (!box.valid() || !finiteVector(box.minPt) || !finiteVector(box.maxPt))
                throw std::runtime_error("无法获取组件包围盒 " + comp.instanceName);
            entries.push_back({comp, body.brep, pose, box, {}});
        }
    }
    const double pad = requiredClearanceMm + 0.02;
    auto overlaps = [pad](const BoundingBox3D& a, const BoundingBox3D& b) {
        return a.minPt.x <= b.maxPt.x + pad && a.maxPt.x >= b.minPt.x - pad &&
               a.minPt.y <= b.maxPt.y + pad && a.maxPt.y >= b.minPt.y - pad &&
               a.minPt.z <= b.maxPt.z + pad && a.maxPt.z >= b.minPt.z - pad;
    };

    std::vector<InterferencePair> pairs;
    for (size_t i = 0; i < entries.size(); ++i) {
        auto& a = entries[i];
        for (size_t j = i + 1; j < entries.size(); ++j) {
            auto& b = entries[j];
            if (&a.component == &b.component || !overlaps(a.bounds, b.bounds)) continue;
            InterferencePair pair;
            pair.bodyATag = a.component.instanceTag;
            pair.bodyBTag = b.component.instanceTag;
            pair.bodyAName = a.component.instanceName;
            pair.bodyBName = b.component.instanceName;
            try {
                BRepExtrema_DistShapeShape distance(a.shape(), b.shape());
                if (!distance.IsDone() || !std::isfinite(distance.Value()))
                    throw std::runtime_error("无法计算实体最短距离");
                pair.minClearanceMm = distance.InnerSolution() ? 0.0 : std::max(0.0, distance.Value());
                if (pair.minClearanceMm <= 1e-3) {
                    BRepAlgoAPI_Common common(a.shape(), b.shape());
                    if (!common.IsDone() || common.Shape().IsNull())
                        throw std::runtime_error("无法计算实体交集");
                    GProp_GProps props;
                    BRepGProp::VolumeProperties(common.Shape(), props, false, true, false);
                    if (!std::isfinite(props.Mass())) throw std::runtime_error("实体交集体积无效");
                    if (std::abs(props.Mass()) > 1e-5) {
                        pair.interferes = true;
                        pair.minClearanceMm = 0;
                        pair.interferenceVolumeMm3 = std::abs(props.Mass());
                        pair.interferenceVolumeBody = BrepBody(common.Shape());
                    }
                }
                if (pair.interferes || (pair.minClearanceMm > 0 && pair.minClearanceMm < requiredClearanceMm))
                    pairs.push_back(std::move(pair));
            } catch (const Standard_Failure& failure) {
                throw std::runtime_error("干涉检查失败 " + pair.bodyAName + " / " + pair.bodyBName + " " +
                                         (failure.GetMessageString() ? failure.GetMessageString() : ""));
            }
        }
    }
    return pairs;
}

namespace {

nlohmann::json poseJson(const RigidTransform& pose) {
    return {{"rot", pose.rot}, {"trans", {pose.trans.x, pose.trans.y, pose.trans.z}}};
}

RigidTransform readPose(const nlohmann::json& json) {
    RigidTransform pose;
    if (json.contains("rot")) pose.rot = json.at("rot").get<std::array<double, 9>>();
    if (json.contains("trans")) {
        const auto v = json.at("trans").get<std::array<double, 3>>();
        pose.trans = {v[0], v[1], v[2]};
    }
    return pose;
}

} // namespace

AssemblyDocument::HistoryEntry AssemblyDocument::snapshot(const std::string& label) const {
    HistoryEntry entry;
    entry.label = label;
    entry.state = serializeWithPrototypes(entry.prototypes).dump();
    return entry;
}

void AssemblyDocument::pushUndoMark(const std::string& label) {
    undo_.push_back(snapshot(label));
    if (undo_.size() > 100) undo_.erase(undo_.begin());
    redo_.clear();
}

bool AssemblyDocument::restoreHistory(bool undo) {
    auto& source = undo ? undo_ : redo_;
    auto& destination = undo ? redo_ : undo_;
    if (source.empty()) return false;
    const auto& entry = source.back();
    AssemblyDocument restored;
    if (!restored.deserializeWithPrototypes(entry.state, entry.prototypes)) return false;
    destination.push_back(snapshot(entry.label));
    source.pop_back();
    restored.undo_ = std::move(undo_);
    restored.redo_ = std::move(redo_);
    *this = std::move(restored);
    return true;
}

bool AssemblyDocument::performUndo() { return restoreHistory(true); }
bool AssemblyDocument::performRedo() { return restoreHistory(false); }

std::string AssemblyDocument::serializeToJsonString() const {
    PrototypeMap prototypes;
    auto root = serializeWithPrototypes(prototypes);
    auto& table = root["prototypeTable"] = nlohmann::json::object();
    for (const auto& [uuid, part] : prototypes)
        table[uuid] = nlohmann::json::parse(part->serializeToJsonString());
    return root.dump(2);
}

nlohmann::json AssemblyDocument::serializeWithPrototypes(PrototypeMap& prototypes) const {
    nlohmann::json root;
    root["schema"] = "ugnx.assembly.v2";
    root["name"] = name_;
    root["nextTag"] = nextTag_;
    root["explodedActive"] = explodedActive_;
    root["activeWorkComponentTag"] = activeWorkCompTag_;
    root["referenceCsys"] = {
        {"origin", {referenceCsys_.origin.x, referenceCsys_.origin.y, referenceCsys_.origin.z}},
        {"xAxis", {referenceCsys_.xAxis.x, referenceCsys_.xAxis.y, referenceCsys_.xAxis.z}},
        {"yAxis", {referenceCsys_.yAxis.x, referenceCsys_.yAxis.y, referenceCsys_.yAxis.z}},
        {"zAxis", {referenceCsys_.zAxis.x, referenceCsys_.zAxis.y, referenceCsys_.zAxis.z}},
    };

    nlohmann::json compsJson = nlohmann::json::array();
    for (const auto& comp : components_) {
        auto cj = poseJson(comp.transform);
        cj["instanceTag"] = comp.instanceTag;
        cj["instanceName"] = comp.instanceName;
        cj["parentComponentTag"] = comp.parentComponentTag;
        cj["isSubAssemblyNode"] = comp.isSubAssemblyNode;
        cj["suppressed"] = comp.suppressed;
        cj["isStandardFastenerOrShaft"] = comp.isStandardFastenerOrShaft;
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
            const auto& uuid = comp.part->prototypeUuid();
            if (uuid.empty()) throw std::invalid_argument("Missing prototype UUID");
            const auto [it, inserted] = prototypes.try_emplace(uuid, comp.part);
            if (!inserted && it->second != comp.part &&
                (!it->second || it->second->serializeToJsonString() != comp.part->serializeToJsonString()))
                throw std::invalid_argument("Conflicting part data for prototype " + uuid);
            cj["prototypeUuid"] = uuid;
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

    auto& arrangements = root["arrangements"] = nlohmann::json::array();
    for (const auto& arrangement : arrangements_) {
        auto poses = nlohmann::json::array();
        for (const auto& [tag, pose] : arrangement.componentTransforms) {
            auto entry = poseJson(pose);
            entry["instanceTag"] = tag;
            poses.push_back(std::move(entry));
        }
        arrangements.push_back({{"name", arrangement.name}, {"componentTransforms", std::move(poses)},
            {"suppressedComponentTags", arrangement.suppressedComponentTags}, {"exploded", arrangement.exploded}});
    }
    auto& links = root["waveLinks"] = nlohmann::json::array();
    for (const auto& link : waveLinks_)
        links.push_back({{"linkId", link.linkId}, {"sourceCompTag", link.sourceCompTag}, {"targetCompTag", link.targetCompTag},
                         {"sourceRef", topoRefToJson(link.sourceRef)}, {"createdFeatureTagInTarget", link.createdFeatureTagInTarget},
                         {"copyWholeBody", link.copyWholeBody}});
    return root;
}

bool AssemblyDocument::deserializeFromJsonString(const std::string& jsonText, std::string* errorOut) {
    return deserializeWithPrototypes(jsonText, {}, errorOut);
}

bool AssemblyDocument::deserializeWithPrototypes(const std::string& jsonText, const PrototypeMap& prototypes,
                                                  std::string* errorOut) {
    try {
        const nlohmann::json root = nlohmann::json::parse(jsonText);
        if (!root.is_object()) {
            if (errorOut) *errorOut = "Invalid assembly JSON root.";
            return false;
        }

        AssemblyDocument loaded;
        loaded.name_ = root.value("name", std::string("assembly1"));
        loaded.nextTag_ = root.value("nextTag", SafeTag{1000});
        loaded.explodedActive_ = root.value("explodedActive", false);
        std::unordered_set<SafeTag> componentIds;
        std::unordered_map<SafeTag, std::shared_ptr<PartDocument>> legacyParts;
        std::unordered_map<SafeTag, std::string> legacyData;
        PrototypeMap local;
        auto readPart = [](const std::string& data) {
            auto part = std::make_shared<PartDocument>();
            std::string error;
            if (!part->deserializeFromJsonString(data, &error))
                throw std::invalid_argument("Nested part deserialize error: " + error);
            return part;
        };
        if (root.contains("prototypeTable")) {
            const auto& table = root.at("prototypeTable");
            if (!table.is_object()) throw std::invalid_argument("Invalid assembly prototype table");
            for (const auto& [uuid, record] : table.items()) {
                auto part = readPart(record.is_string() ? record.get<std::string>() : record.dump());
                if (uuid.empty() || uuid != part->prototypeUuid())
                    throw std::invalid_argument("Assembly prototype UUID mismatch");
                const auto it = prototypes.find(uuid);
                if (it != prototypes.end() && (!it->second ||
                    it->second->serializeToJsonString() != part->serializeToJsonString()))
                    throw std::invalid_argument("Conflicting assembly prototype " + uuid);
                local.emplace(uuid, std::move(part));
            }
        }

        if (root.contains("components") && !root["components"].is_array())
            throw std::invalid_argument("Invalid assembly components");
        if (root.contains("mates") && !root["mates"].is_array())
            throw std::invalid_argument("Invalid assembly mates");
        if (root.contains("components")) {
            for (const auto& cj : root["components"]) {
                AssemblyComponent comp;
                comp.instanceTag = cj.value("instanceTag", loaded.nextTag_);
                if (!comp.instanceTag || !componentIds.insert(comp.instanceTag).second)
                    throw std::invalid_argument("Duplicate or null component tag");
                loaded.nextTag_ = std::max(loaded.nextTag_, comp.instanceTag + 1);
                comp.instanceName = cj.value("instanceName", std::string("component"));

                comp.transform = readPose(cj);
                comp.parentComponentTag = cj.value("parentComponentTag", kNullTag);
                comp.isSubAssemblyNode = cj.value("isSubAssemblyNode", false);
                comp.suppressed = cj.value("suppressed", false);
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

                const bool hasInlinePart = cj.contains("partJson") || cj.contains("part");
                if ((cj.contains("partJson") && cj.contains("part")) ||
                    (hasInlinePart && cj.contains("prototypeUuid")) ||
                    (comp.isSubAssemblyNode && (hasInlinePart || cj.contains("prototypeUuid"))))
                    throw std::invalid_argument("Ambiguous component prototype data");
                if (!comp.isSubAssemblyNode) {
                    if (cj.contains("prototypeUuid")) {
                        const auto uuid = cj.at("prototypeUuid").get<std::string>();
                        if (const auto it = prototypes.find(uuid); it != prototypes.end()) comp.part = it->second;
                        else if (const auto nested = local.find(uuid); nested != local.end()) comp.part = nested->second;
                        if (uuid.empty() || !comp.part || comp.part->prototypeUuid() != uuid)
                            throw std::invalid_argument("Unresolved assembly prototype " + uuid);
                    } else if (hasInlinePart || cj.contains("prototypeId")) {
                        // Legacy numeric IDs are scoped to this assembly, never inferred from part names.
                        const auto id = cj.value("prototypeId", comp.instanceTag);
                        auto& part = legacyParts[id];
                        if (hasInlinePart) {
                            auto text = cj.contains("partJson") ? cj.at("partJson").get<std::string>()
                                                               : cj.at("part").dump();
                            if (part && text != legacyData.at(id) &&
                                nlohmann::json::parse(text) != nlohmann::json::parse(legacyData.at(id)))
                                throw std::invalid_argument("Conflicting legacy prototype data");
                            if (!part) {
                                part = readPart(text);
                                legacyData.emplace(id, std::move(text));
                            }
                        }
                        if (!part) throw std::invalid_argument("Missing legacy prototype");
                        comp.part = part;
                    }
                }
                comp.isStandardFastenerOrShaft = cj.contains("isStandardFastenerOrShaft") ? cj.at("isStandardFastenerOrShaft").get<bool>() :
                                                comp.part && isStandardOccurrence(comp.instanceName, *comp.part);
                loaded.components_.push_back(std::move(comp));
            }
        }

        if (root.contains("mates")) {
            for (const auto& mj : root["mates"]) {
                AssemblyMate mate;
                mate.mateTag = mj.value("mateTag", loaded.nextTag_);
                loaded.nextTag_ = std::max(loaded.nextTag_, mate.mateTag + 1);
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
                loaded.mates_.push_back(std::move(mate));
            }
        }
        for (const auto& comp : loaded.components_)
            if (!ComponentPath(loaded, comp).valid) throw std::invalid_argument("Invalid sub-assembly hierarchy");
        for (const auto& j : root.value("arrangements", nlohmann::json::array())) {
            AssemblyArrangement a;
            a.name = j.value("name", a.name);
            a.exploded = j.value("exploded", false);
            a.suppressedComponentTags = j.value("suppressedComponentTags", std::vector<SafeTag>{});
            for (const auto& entry : j.at("componentTransforms"))
                a.componentTransforms.emplace_back(entry.at("instanceTag").get<SafeTag>(), readPose(entry));
            loaded.arrangements_.push_back(std::move(a));
        }
        for (const auto& j : root.value("waveLinks", nlohmann::json::array())) {
            WaveGeometryLink link;
            link.linkId = j.at("linkId").get<SafeTag>();
            link.sourceCompTag = j.at("sourceCompTag").get<SafeTag>();
            link.targetCompTag = j.at("targetCompTag").get<SafeTag>();
            link.sourceRef = topoRefFromJson(j.at("sourceRef"));
            link.createdFeatureTagInTarget = j.at("createdFeatureTagInTarget").get<SafeTag>();
            link.copyWholeBody = j.value("copyWholeBody", false);
            loaded.nextTag_ = std::max(loaded.nextTag_, link.linkId + 1);
            loaded.waveLinks_.push_back(std::move(link));
        }
        std::vector<size_t> order;
        if (!orderWaveLinks(loaded, loaded.waveLinks_, order)) throw std::invalid_argument("Invalid inter-part link dependency graph");
        loaded.setActiveWorkComponent(root.value("activeWorkComponentTag", kNullTag));
        if (root.contains("referenceCsys") && root["referenceCsys"].is_object()) {
            const auto& rc = root["referenceCsys"];
            auto rd = [&](const char* k, Vec3 def) {
                if (rc.contains(k) && rc[k].is_array() && rc[k].size() == 3) {
                    return Vec3{rc[k][0].get<double>(), rc[k][1].get<double>(), rc[k][2].get<double>()};
                }
                return def;
            };
            loaded.referenceCsys_.origin = rd("origin", {0, 0, 0});
            loaded.referenceCsys_.xAxis = rd("xAxis", {1, 0, 0}).normalized();
            loaded.referenceCsys_.yAxis = rd("yAxis", {0, 1, 0}).normalized();
            loaded.referenceCsys_.zAxis = rd("zAxis", {0, 0, 1}).normalized();
        } else {
            loaded.recenterReferenceCsysToGeometry();
        }
        *this = std::move(loaded);
        if (errorOut) errorOut->clear();
        return true;
    } catch (const Standard_Failure& e) {
        if (errorOut) *errorOut = e.GetMessageString() ? e.GetMessageString() : "Assembly geometry load failed";
        return false;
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
    if (!params.standardCode.empty()) {
        metaJson["standardCode"] = params.standardCode;
    }

    switch (params.kind) {
    case StandardPartKind::HexBolt_GB5783: {
        // GB/T 5783 Full-Thread Hex Head Bolt using StandardsDb exact dimensions
        const MetricThreadSpec spec = resolveFastenerThreadSpec(params);
        const double d = spec.nominalDiaMm;
        const double L = std::max(d * 1.2, params.lengthMm);
        const double s = spec.hexAcrossFlatsMm;
        const double k = spec.hexHeadHeightMm;
        const double rCircum = s / std::sqrt(3.0);
        const double rFlat = 0.5 * s;
        const double tipChamfer = std::min(0.12 * d, 0.25 * L);

        partName = "GB5783_" + spec.designation + "x" + formatDoubleCompact(L);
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

        // Cylindrical shank [-L, 0.15*k] with 45-deg end chamfer revolved cleanly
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

        metaJson["designation"] = spec.designation;
        metaJson["nominalDiaMm"] = d;
        metaJson["lengthMm"] = L;
        metaJson["acrossFlatsMm"] = s;
        metaJson["headHeightMm"] = k;
        metaJson["pitchMm"] = spec.pitchMm;
        break;
    }

    case StandardPartKind::SocketCapScrew_GB70: {
        // GB/T 70.1 Hexagon Socket Head Cap Screw using StandardsDb exact dk & hex socket s
        const MetricThreadSpec spec = resolveFastenerThreadSpec(params);
        const double d = spec.nominalDiaMm;
        const double L = std::max(d * 1.2, params.lengthMm);
        const double dk = spec.socketHeadDiaMm;
        const double k = spec.socketHeadHeightMm > 0.0 ? spec.socketHeadHeightMm : d;
        const double sSocket = std::min(spec.socketKeyAcrossFlatsMm, 0.80 * dk);
        const double tSocket = 0.52 * k;
        const double headChamfer = 0.07 * d;
        const double tipChamfer = std::min(0.11 * d, 0.25 * L);

        partName = "GB70_" + spec.designation + "x" + formatDoubleCompact(L);
        featureTitle = "内六角圆柱头螺钉 GB/T 70.1";
        matId = "steel_40cr";

        const double rHead = 0.5 * dk;
        const double rShank = 0.5 * d;
        const double rTip = std::max(0.2 * rShank, rShank - tipChamfer);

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

        TopoDS_Shape hexSocketTool = makeHexPrismZ(sSocket, k - tSocket, tSocket + 0.5);
        BRepAlgoAPI_Cut cutSocket(bodyRev, hexSocketTool);
        cutSocket.Build();
        finalShape = cutSocket.IsDone() ? unwrapSingleSolidIfPossible(cutSocket.Shape()) : bodyRev;

        metaJson["designation"] = spec.designation;
        metaJson["nominalDiaMm"] = d;
        metaJson["lengthMm"] = L;
        metaJson["headDiameterMm"] = dk;
        metaJson["headHeightMm"] = k;
        metaJson["pitchMm"] = spec.pitchMm;
        break;
    }

    case StandardPartKind::HexNut_GB6170: {
        // GB/T 6170 Style-1 Hex Nut using StandardsDb exact s, m, and tapDrillDiaMm
        const MetricThreadSpec spec = resolveFastenerThreadSpec(params);
        const double d = spec.nominalDiaMm;
        const double s = spec.hexAcrossFlatsMm;
        const double m = spec.nutThicknessMm;
        const double rCircum = s / std::sqrt(3.0);
        const double rFlat = 0.5 * s;

        partName = "GB6170_" + spec.designation;
        featureTitle = "I型六角螺母 GB/T 6170";
        matId = "steel_40cr";

        TopoDS_Shape rawHex = makeHexPrismZ(s, 0.0, m);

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

        const double boreDia = std::clamp(spec.tapDrillDiaMm, 0.5 * d, 0.92 * s);
        const gp_Ax2 boreAx(gp_Pnt(0.0, 0.0, -1.0), gp_Dir(0.0, 0.0, 1.0));
        TopoDS_Shape boreCyl = BRepPrimAPI_MakeCylinder(boreAx, 0.5 * boreDia, m + 2.0).Shape();
        BRepAlgoAPI_Cut cutBore(outerSolid, boreCyl);
        cutBore.Build();
        finalShape = cutBore.IsDone() ? unwrapSingleSolidIfPossible(cutBore.Shape()) : outerSolid;

        metaJson["designation"] = spec.designation;
        metaJson["nominalDiaMm"] = d;
        metaJson["pitchMm"] = spec.pitchMm;
        break;
    }

    case StandardPartKind::FlatWasher_GB97: {
        // GB/T 97.1 Flat Washer using StandardsDb exact clearanceCloseMm, washerOuterDiaMm, washerThicknessMm
        const MetricThreadSpec spec = resolveFastenerThreadSpec(params);
        const double d = spec.nominalDiaMm;
        const double dIn = spec.clearanceCloseMm;
        const double dOut = spec.washerOuterDiaMm;
        const double h = spec.washerThicknessMm;

        partName = "GB97_" + spec.designation;
        featureTitle = "平垫圈 GB/T 97.1";
        matId = "stainless_304";

        const gp_Ax2 baseAx(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
        TopoDS_Shape outerCyl = BRepPrimAPI_MakeCylinder(baseAx, 0.5 * dOut, h).Shape();
        const gp_Ax2 cutAx(gp_Pnt(0.0, 0.0, -0.5), gp_Dir(0.0, 0.0, 1.0));
        TopoDS_Shape innerCyl = BRepPrimAPI_MakeCylinder(cutAx, 0.5 * dIn, h + 1.0).Shape();

        BRepAlgoAPI_Cut cutRing(outerCyl, innerCyl);
        cutRing.Build();
        finalShape = cutRing.IsDone() ? unwrapSingleSolidIfPossible(cutRing.Shape()) : outerCyl;

        metaJson["designation"] = spec.designation;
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
        // GB/T 276 Deep-Groove Ball Bearing: use StandardsDb lookup when standardCode is provided
        double dIn = std::max(4.0, params.innerBoreMm);
        double dOut = std::max(dIn + 8.0, params.outerDiaMm);
        double B = std::max(4.0, params.widthMm);
        std::string codeTag;

        if (!params.standardCode.empty()) {
            const BearingSpec bs = StandardsDb::findBearing(params.standardCode);
            dIn = bs.innerBoreMm;
            dOut = bs.outerDiaMm;
            B = bs.widthMm;
            codeTag = bs.code;
        } else if (params.outerDiaMm <= params.innerBoreMm + 2.0) {
            const BearingSpec bs = StandardsDb::findClosestBearingByBore(params.innerBoreMm);
            dIn = bs.innerBoreMm;
            dOut = bs.outerDiaMm;
            B = bs.widthMm;
            codeTag = bs.code;
        }

        partName = codeTag.empty()
                       ? ("GB276_" + formatDoubleCompact(dIn) + "x" + formatDoubleCompact(dOut) + "x" +
                          formatDoubleCompact(B))
                       : ("GB276_" + codeTag + "_" + formatDoubleCompact(dIn) + "x" +
                          formatDoubleCompact(dOut) + "x" + formatDoubleCompact(B));
        featureTitle = "深沟球轴承 GB/T 276";
        matId = "steel_40cr";

        const double rIn = 0.5 * dIn;
        const double rOut = 0.5 * dOut;
        const double rPitch = 0.5 * (rIn + rOut);
        const double radialSpan = rOut - rIn;
        const double rBall = std::min(0.28 * radialSpan, 0.36 * B);
        const double gapHalf = 0.30 * rBall;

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

        // Cut deep-groove toroidal raceway on both rings (slightly shallower than rBall so balls fuse cleanly)
        const gp_Ax2 racewayAx(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
        TopoDS_Shape racewayTorus = BRepPrimAPI_MakeTorus(racewayAx, rPitch, rBall * 0.92).Shape();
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
        bearingFuse.SetFuzzyValue(1e-4);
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

        metaJson["bearingCode"] = codeTag;
        metaJson["innerBoreMm"] = dIn;
        metaJson["outerDiaMm"] = dOut;
        metaJson["widthMm"] = B;
        metaJson["ballCount"] = numBalls;
        break;
    }

    case StandardPartKind::InvoluteSpurGear: {
        // True Involute Spur / Helical Cylindrical Gear with optional GB/T 1096 Hub Keyway
        const double m = std::max(0.5, params.gearModuleMm);
        const int z = std::max(6, params.gearTeeth);
        const double alphaRad = std::clamp(params.pressureAngleDeg, 14.5, 30.0) * (kPi / 180.0);
        const double faceWidth = std::max(1.0, params.gearFaceWidthMm);
        const double helixDeg = std::clamp(params.helixAngleDeg, -45.0, 45.0);
        const bool isHelical = std::abs(helixDeg) > 0.1;

        const double mt = isHelical ? (m / std::cos(helixDeg * kPi / 180.0)) : m;
        const double rp = 0.5 * mt * static_cast<double>(z);
        const double rb = rp * std::cos(alphaRad);
        const double rf = std::max(0.8 * m, rp - 1.25 * m);
        const double ra = rp + 1.0 * m;
        const double invAlpha = std::tan(alphaRad) - alphaRad;
        const double halfPitchToothAng = kPi / (2.0 * static_cast<double>(z));

        partName = (isHelical ? "HelicalGear_m" : "SpurGear_m") + formatDoubleCompact(m) + "_z" +
                   std::to_string(z);
        featureTitle = isHelical ? "标准渐开线斜齿圆柱齿轮" : "标准渐开线直齿圆柱齿轮";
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

        std::vector<gp_Pnt> gearRingPts;
        gearRingPts.reserve(static_cast<std::size_t>(z * (2 * kInvoluteSteps + 6)));

        for (int k = 0; k < z; ++k) {
            const double thetaCenter = (2.0 * kPi * static_cast<double>(k)) / static_cast<double>(z);
            const double betaRoot = halfToothAngleAtRadius(rInvStart);

            if (rf < rb - 1e-4) {
                const double angFootRight = thetaCenter - betaRoot;
                gearRingPts.emplace_back(rf * std::cos(angFootRight), rf * std::sin(angFootRight), 0.0);
            }

            for (int sIdx = 0; sIdx <= kInvoluteSteps; ++sIdx) {
                const double t = static_cast<double>(sIdx) / static_cast<double>(kInvoluteSteps);
                const double r = rInvStart + t * (ra - rInvStart);
                const double beta = halfToothAngleAtRadius(r);
                const double ang = thetaCenter - beta;
                gearRingPts.emplace_back(r * std::cos(ang), r * std::sin(ang), 0.0);
            }

            const double betaTip = halfToothAngleAtRadius(ra);
            if (betaTip > 0.004) {
                gearRingPts.emplace_back(ra * std::cos(thetaCenter), ra * std::sin(thetaCenter), 0.0);
            }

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

            const double thetaValley = thetaCenter + kPi / static_cast<double>(z);
            gearRingPts.emplace_back(rf * std::cos(thetaValley), rf * std::sin(thetaValley), 0.0);
        }

        BRepBuilderAPI_MakePolygon gearPoly;
        gp_Pnt prevPt(1e30, 1e30, 1e30);
        for (const gp_Pnt& pt : gearRingPts) {
            if (pt.Distance(prevPt) > 1e-4) {
                gearPoly.Add(pt);
                prevPt = pt;
            }
        }
        gearPoly.Close();
        const TopoDS_Wire baseWire = gearPoly.Wire();

        TopoDS_Shape gearSolid;
        if (isHelical) {
            const double totalTwistRad = (faceWidth * std::tan(helixDeg * kPi / 180.0)) / std::max(1.0, rp);
            const int numSlices = std::clamp(
                static_cast<int>(std::ceil(std::abs(totalTwistRad * 180.0 / kPi) / 3.5)) + 2,
                4,
                16);
            BRepOffsetAPI_ThruSections helicalLoft(true /*isSolid*/, true /*ruled*/);
            const gp_Ax1 zAx(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
            for (int i = 0; i <= numSlices; ++i) {
                const double frac = static_cast<double>(i) / static_cast<double>(numSlices);
                gp_Trsf rotTrsf;
                rotTrsf.SetRotation(zAx, frac * totalTwistRad);
                gp_Trsf zTrsf;
                zTrsf.SetTranslation(gp_Vec(0.0, 0.0, frac * faceWidth));
                const gp_Trsf combined = zTrsf * rotTrsf;
                BRepBuilderAPI_Transform wireXf(baseWire, combined, true);
                helicalLoft.AddWire(TopoDS::Wire(wireXf.Shape()));
            }
            helicalLoft.Build();
            if (helicalLoft.IsDone() && !helicalLoft.Shape().IsNull()) {
                gearSolid = helicalLoft.Shape();
            }
        }
        if (gearSolid.IsNull()) {
            TopoDS_Face gearFace = BRepBuilderAPI_MakeFace(baseWire, true);
            BRepPrimAPI_MakePrism gearPrism(gearFace, gp_Vec(0.0, 0.0, faceWidth), true);
            gearPrism.Build();
            gearSolid = gearPrism.Shape();
        }

        // Cut central shaft bore + optional exact GB/T 1096 rectangular hub keyway slot
        const double maxSafeBore = std::max(2.0, 2.0 * rf - 2.4 * m);
        const double boreDia = std::clamp(params.gearShaftBoreMm, 2.0, maxSafeBore);
        if (boreDia > 1.5 && boreDia < 2.0 * rf - 0.5 * m) {
            const double rBore = 0.5 * boreDia;
            const gp_Ax2 boreAx(gp_Pnt(0.0, 0.0, -1.0), gp_Dir(0.0, 0.0, 1.0));
            TopoDS_Shape cutTool = BRepPrimAPI_MakeCylinder(boreAx, rBore, faceWidth + 2.0).Shape();

            if (params.includeKeyway) {
                const KeywaySpec kw = StandardsDb::findFlatKeyGB1096(boreDia);
                const double keyWidth = std::min(kw.keyWidthBMm, 0.75 * boreDia);
                const double keyHubDepth = std::min(kw.hubGrooveDepthT2Mm, std::max(0.5, (rf - rBore) * 0.55));
                TopoDS_Shape keyBox = BRepPrimAPI_MakeBox(
                                          gp_Pnt(-0.5 * keyWidth, 0.0, -1.0),
                                          gp_Pnt(0.5 * keyWidth, rBore + keyHubDepth, faceWidth + 1.0))
                                          .Shape();
                BRepAlgoAPI_Fuse boreAndKey(cutTool, keyBox);
                boreAndKey.Build();
                if (boreAndKey.IsDone() && !boreAndKey.Shape().IsNull()) {
                    cutTool = boreAndKey.Shape();
                }
            }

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
        metaJson["helixAngleDeg"] = helixDeg;
        metaJson["includeKeyway"] = params.includeKeyway;
        break;
    }

    case StandardPartKind::CountersunkScrew_GB70_3: {
        // GB/T 70.3 Hexagon Socket 90-deg Countersunk Flat-Head Screw
        const MetricThreadSpec spec = resolveFastenerThreadSpec(params);
        const double d = spec.nominalDiaMm;
        // The mating recess includes clearance. For catalog rows without
        // head dimensions use a nominal 2d envelope and flag the estimate.
        const bool hasHeadDiameter = spec.countersunkHeadDiaMm > d;
        const double dk = hasHeadDiameter ? spec.countersunkHeadDiaMm : 2.0 * d;
        const double rHead = 0.5 * dk;
        const double rShank = 0.5 * d;
        const double coneH = rHead - rShank; // 90-degree included angle
        const double rimH = spec.countersunkHeadHeightMm > coneH
            ? spec.countersunkHeadHeightMm - coneH : 0.08 * d;
        const double kHead = rimH + coneH;
        metaJson["headDimensionsEstimated"] = !hasHeadDiameter || spec.countersunkHeadHeightMm <= coneH;
        const double L = std::max(kHead + 0.9 * d, params.lengthMm);
        const double tipChamfer = std::min(0.11 * d, 0.25 * (L - kHead));
        const double rTip = std::max(0.2 * rShank, rShank - tipChamfer);

        partName = "GB70_3_" + spec.designation + "x" + formatDoubleCompact(L);
        featureTitle = "内六角沉头螺钉 GB/T 70.3";
        matId = "steel_40cr";

        // Flush top face at Z = 0, conical countersunk head + cylindrical shank down to Z = -L
        TopoDS_Shape bodyRev = makeRevolvedPolygonZ({
            {0.0, -L},
            {rTip, -L},
            {rShank, -L + tipChamfer},
            {rShank, -kHead},
            {rHead, -rimH},
            {rHead, 0.0},
            {0.0, 0.0},
        });

        // GB/T 70.3 recessed hex socket sized to preserve generous conical wall margin
        const double sSocket = std::min(0.62 * d, spec.socketKeyAcrossFlatsMm * 0.85);
        const double tSocket = std::min(0.45 * kHead, 0.42 * d);
        TopoDS_Shape hexSocketTool = makeHexPrismZ(sSocket, -tSocket, tSocket + 0.5);
        BRepAlgoAPI_Cut cutSocket(bodyRev, hexSocketTool);
        cutSocket.Build();
        finalShape = cutSocket.IsDone() ? unwrapSingleSolidIfPossible(cutSocket.Shape()) : bodyRev;

        metaJson["designation"] = spec.designation;
        metaJson["nominalDiaMm"] = d;
        metaJson["lengthMm"] = L;
        metaJson["headDiameterMm"] = dk;
        metaJson["headHeightMm"] = kHead;
        metaJson["pitchMm"] = spec.pitchMm;
        break;
    }

    case StandardPartKind::SpringWasher_GB93: {
        // GB/T 93 Single-Coil Helical Split Spring Lock Washer
        const MetricThreadSpec spec = resolveFastenerThreadSpec(params);
        const double d = spec.nominalDiaMm;
        const double rIn = 0.5 * spec.clearanceCloseMm;
        const double bWidth = 0.33 * d;
        const double rOut = rIn + bWidth;
        const double sThick = 0.25 * d;
        const double helicalRise = 0.95 * sThick;

        partName = "GB93_" + spec.designation;
        featureTitle = "标准型弹簧垫圈 GB/T 93";
        matId = "steel_40cr";

        constexpr int kHelixSteps = 28;
        const double angStart = 8.0 * (kPi / 180.0);
        const double angEnd = 352.0 * (kPi / 180.0);

        BRepOffsetAPI_ThruSections springLoft(true /*isSolid*/, true /*ruled*/);
        for (int i = 0; i <= kHelixSteps; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(kHelixSteps);
            const double ang = angStart + t * (angEnd - angStart);
            const double z0 = t * helicalRise;
            const double ca = std::cos(ang);
            const double sa = std::sin(ang);

            BRepBuilderAPI_MakePolygon quad;
            quad.Add(gp_Pnt(rIn * ca, rIn * sa, z0));
            quad.Add(gp_Pnt(rOut * ca, rOut * sa, z0));
            quad.Add(gp_Pnt(rOut * ca, rOut * sa, z0 + sThick));
            quad.Add(gp_Pnt(rIn * ca, rIn * sa, z0 + sThick));
            quad.Close();
            springLoft.AddWire(quad.Wire());
        }
        springLoft.Build();
        if (springLoft.IsDone() && !springLoft.Shape().IsNull()) {
            finalShape = unwrapSingleSolidIfPossible(springLoft.Shape());
        } else {
            const gp_Ax2 ax(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0));
            TopoDS_Shape cylOut = BRepPrimAPI_MakeCylinder(ax, rOut, sThick).Shape();
            const gp_Ax2 cutAx(gp_Pnt(0.0, 0.0, -0.5), gp_Dir(0.0, 0.0, 1.0));
            TopoDS_Shape cylIn = BRepPrimAPI_MakeCylinder(cutAx, rIn, sThick + 1.0).Shape();
            BRepAlgoAPI_Cut ringCut(cylOut, cylIn);
            ringCut.Build();
            finalShape = ringCut.IsDone() ? unwrapSingleSolidIfPossible(ringCut.Shape()) : cylOut;
        }

        metaJson["designation"] = spec.designation;
        metaJson["nominalDiaMm"] = d;
        break;
    }

    case StandardPartKind::FlatKey_GB1096: {
        // GB/T 1096 Type-A Round-Ended Parallel Flat Key
        const double shaftDia = std::max(6.0, params.nominalDiaMm);
        const KeywaySpec kw = StandardsDb::findFlatKeyGB1096(shaftDia);
        const double b = kw.keyWidthBMm;
        const double h = kw.keyHeightHMm;
        const double L = std::max(b * 1.5, params.lengthMm);
        const double halfB = 0.5 * b;
        const double halfStraight = std::max(0.1, 0.5 * (L - b));

        partName = "GB1096_" + formatDoubleCompact(b) + "x" + formatDoubleCompact(h) + "x" +
                   formatDoubleCompact(L);
        featureTitle = "A型圆头普通平键 GB/T 1096";
        matId = "steel_45";

        const gp_Pnt pBR(halfStraight, -halfB, 0.0);
        const gp_Pnt pMidR(halfStraight + halfB, 0.0, 0.0);
        const gp_Pnt pTR(halfStraight, halfB, 0.0);
        const gp_Pnt pTL(-halfStraight, halfB, 0.0);
        const gp_Pnt pMidL(-halfStraight - halfB, 0.0, 0.0);
        const gp_Pnt pBL(-halfStraight, -halfB, 0.0);

        BRepBuilderAPI_MakeWire mw;
        mw.Add(BRepBuilderAPI_MakeEdge(pBL, pBR).Edge());
        GC_MakeArcOfCircle arcRight(pBR, pMidR, pTR);
        if (arcRight.IsDone()) {
            mw.Add(BRepBuilderAPI_MakeEdge(arcRight.Value()).Edge());
        } else {
            mw.Add(BRepBuilderAPI_MakeEdge(pBR, pTR).Edge());
        }
        mw.Add(BRepBuilderAPI_MakeEdge(pTR, pTL).Edge());
        GC_MakeArcOfCircle arcLeft(pTL, pMidL, pBL);
        if (arcLeft.IsDone()) {
            mw.Add(BRepBuilderAPI_MakeEdge(arcLeft.Value()).Edge());
        } else {
            mw.Add(BRepBuilderAPI_MakeEdge(pTL, pBL).Edge());
        }

        TopoDS_Face keyFace = BRepBuilderAPI_MakeFace(mw.Wire(), true);
        BRepPrimAPI_MakePrism keyPrism(keyFace, gp_Vec(0.0, 0.0, h), true);
        keyPrism.Build();
        finalShape = unwrapSingleSolidIfPossible(keyPrism.Shape());

        metaJson["shaftDiaMm"] = shaftDia;
        metaJson["keyWidthBMm"] = b;
        metaJson["keyHeightHMm"] = h;
        metaJson["lengthMm"] = L;
        break;
    }

    case StandardPartKind::RetainingRing_GB894: {
        // GB/T 894 External Shaft Circlip / Retaining Ring (C-Clip with dual plier lug holes)
        const double d = std::max(4.0, params.nominalDiaMm);
        const double rIn = 0.5 * (0.93 * d);
        const double sThick = std::clamp(0.08 * d, 0.6, 4.0);
        const double wTip = std::max(0.9, 0.11 * d);
        const double wSpine = std::max(1.4, 0.19 * d);
        const double rLug = rIn + std::max(2.0, 0.34 * d);

        partName = "GB894_d" + formatDoubleCompact(d);
        featureTitle = "轴用弹性挡圈(卡簧) GB/T 894";
        matId = "steel_40cr";

        // Gap centered at -Y (270 deg = -90 deg): inner arc runs CCW from -72 deg up to +252 deg
        const double angRightMouth = -72.0 * (kPi / 180.0);
        const double angRightLugEnd = -48.0 * (kPi / 180.0);
        const double angLeftLugStart = 228.0 * (kPi / 180.0);
        const double angLeftMouth = 252.0 * (kPi / 180.0);

        std::vector<Vec2> cClipLoop;
        cClipLoop.reserve(80);

        // 1. Inner bore circular arc (CW from angLeftMouth down to angRightMouth so full loop is CCW)
        constexpr int kInnerSegs = 36;
        for (int i = 0; i <= kInnerSegs; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(kInnerSegs);
            const double ang = angLeftMouth - t * (angLeftMouth - angRightMouth);
            cClipLoop.push_back({rIn * std::cos(ang), rIn * std::sin(ang)});
        }

        // 2. Right lug outer ear (angRightMouth -> angRightLugEnd at rLug)
        for (int i = 0; i <= 4; ++i) {
            const double t = static_cast<double>(i) / 4.0;
            const double ang = angRightMouth + t * (angRightLugEnd - angRightMouth);
            cClipLoop.push_back({rLug * std::cos(ang), rLug * std::sin(ang)});
        }

        // 3. Eccentric tapered outer spine (angRightLugEnd -> angLeftLugStart CCW through +X, +Y, -X)
        constexpr int kOuterSegs = 32;
        for (int i = 0; i <= kOuterSegs; ++i) {
            const double t = static_cast<double>(i) / static_cast<double>(kOuterSegs);
            const double ang = angRightLugEnd + t * (angLeftLugStart - angRightLugEnd);
            const double rOut = rIn + wTip + (wSpine - wTip) * (0.5 * (1.0 + std::sin(ang)));
            cClipLoop.push_back({rOut * std::cos(ang), rOut * std::sin(ang)});
        }

        // 4. Left lug outer ear (angLeftLugStart -> angLeftMouth at rLug)
        for (int i = 0; i <= 4; ++i) {
            const double t = static_cast<double>(i) / 4.0;
            const double ang = angLeftLugStart + t * (angLeftMouth - angLeftLugStart);
            cClipLoop.push_back({rLug * std::cos(ang), rLug * std::sin(ang)});
        }

        auto faceRes = ModelingOps::makePlanarProfileFace(CoordinateSystem::worldXY(), {cClipLoop});
        TopoDS_Shape ringBlank;
        if (faceRes.ok()) {
            BRepPrimAPI_MakePrism prism(faceRes.value->shape(), gp_Vec(0.0, 0.0, sThick), true);
            prism.Build();
            ringBlank = prism.Shape();
        }

        if (!ringBlank.IsNull()) {
            // Punch two cylindrical plier lug holes centered in the right and left lug ears
            const double rLugCenter = 0.5 * (rIn + rLug);
            const double rHole = std::min(0.26 * (rLug - rIn), std::max(0.45, 0.085 * d));
            const double angRightHole = 0.5 * (angRightMouth + angRightLugEnd);
            const double angLeftHole = 0.5 * (angLeftLugStart + angLeftMouth);

            const gp_Ax2 holeAxR(
                gp_Pnt(rLugCenter * std::cos(angRightHole), rLugCenter * std::sin(angRightHole), -0.5),
                gp_Dir(0.0, 0.0, 1.0));
            const gp_Ax2 holeAxL(
                gp_Pnt(rLugCenter * std::cos(angLeftHole), rLugCenter * std::sin(angLeftHole), -0.5),
                gp_Dir(0.0, 0.0, 1.0));

            NCollection_List<TopoDS_Shape> args;
            NCollection_List<TopoDS_Shape> tools;
            args.Append(ringBlank);
            tools.Append(BRepPrimAPI_MakeCylinder(holeAxR, rHole, sThick + 1.0).Shape());
            tools.Append(BRepPrimAPI_MakeCylinder(holeAxL, rHole, sThick + 1.0).Shape());

            BRepAlgoAPI_Cut punchHoles;
            punchHoles.SetArguments(args);
            punchHoles.SetTools(tools);
            punchHoles.Build();
            finalShape = punchHoles.IsDone() ? unwrapSingleSolidIfPossible(punchHoles.Shape())
                                             : unwrapSingleSolidIfPossible(ringBlank);
        }

        metaJson["nominalDiaMm"] = d;
        metaJson["thicknessMm"] = sThick;
        break;
    }

    case StandardPartKind::StructuralProfileBeam: {
        // GB/T 706 Structural Steel & Industrial T-Slot Aluminum Profile Extrusion
        const StructuralProfileSpec spec = StandardsDb::findStructuralProfile(params.standardCode);
        const double L = std::max(10.0, params.lengthMm);
        const std::vector<std::vector<Vec2>> loops = StandardsDb::buildStructuralProfileLoopsUV(spec);

        partName = "Profile_" + sanitizeAsciiPartToken(spec.code) + "_L" + formatDoubleCompact(L);
        featureTitle = "标准型材构件 " + spec.code;
        matId = (spec.kind == StructuralProfileKind::TSlotAluminum) ? "al_6061" : "q235b";

        auto faceRes = ModelingOps::makePlanarProfileFace(CoordinateSystem::worldXY(), loops);
        if (faceRes.ok()) {
            ExtrudeParams ep;
            ep.limitType = ExtrudeLimitType::Value;
            ep.startDistanceMm = 0.0;
            ep.endDistanceMm = L;
            ep.direction = {0.0, 0.0, 1.0};
            auto extRes = ModelingOps::extrude(*faceRes.value, ep, nullptr);
            if (extRes.ok()) {
                finalShape = unwrapSingleSolidIfPossible(extRes.value->shape());
            } else {
                BRepPrimAPI_MakePrism prism(faceRes.value->shape(), gp_Vec(0.0, 0.0, L), true);
                prism.Build();
                if (prism.IsDone()) {
                    finalShape = unwrapSingleSolidIfPossible(prism.Shape());
                }
            }
        }

        metaJson["profileCode"] = spec.code;
        metaJson["heightMm"] = spec.heightMm;
        metaJson["widthMm"] = spec.widthMm;
        metaJson["lengthMm"] = L;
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
        if (std::abs(params.helixAngleDeg) > 0.1) {
            doc->expressions().setExpression("beta", formatDoubleCompact(params.helixAngleDeg), ExpressionUnit::AngleDeg, "螺旋角");
        }
    } else if (params.kind == StandardPartKind::DeepGrooveBearing_GB276) {
        doc->expressions().setExpression("d", formatDoubleCompact(metaJson.value("innerBoreMm", params.innerBoreMm)), ExpressionUnit::LengthMm, "轴承内径");
        doc->expressions().setExpression("D", formatDoubleCompact(metaJson.value("outerDiaMm", params.outerDiaMm)), ExpressionUnit::LengthMm, "轴承外径");
        doc->expressions().setExpression("B", formatDoubleCompact(metaJson.value("widthMm", params.widthMm)), ExpressionUnit::LengthMm, "轴承宽度");
    } else if (params.kind == StandardPartKind::StructuralProfileBeam) {
        doc->expressions().setExpression("H", formatDoubleCompact(metaJson.value("heightMm", 40.0)), ExpressionUnit::LengthMm, "截面高度");
        doc->expressions().setExpression("W", formatDoubleCompact(metaJson.value("widthMm", 40.0)), ExpressionUnit::LengthMm, "截面宽度");
        doc->expressions().setExpression("L", formatDoubleCompact(metaJson.value("lengthMm", params.lengthMm)), ExpressionUnit::LengthMm, "型材长度");
    } else if (params.kind == StandardPartKind::FlatKey_GB1096) {
        doc->expressions().setExpression("b", formatDoubleCompact(metaJson.value("keyWidthBMm", 6.0)), ExpressionUnit::LengthMm, "键宽");
        doc->expressions().setExpression("h", formatDoubleCompact(metaJson.value("keyHeightHMm", 6.0)), ExpressionUnit::LengthMm, "键高");
        doc->expressions().setExpression("L", formatDoubleCompact(metaJson.value("lengthMm", params.lengthMm)), ExpressionUnit::LengthMm, "键长");
    } else {
        doc->expressions().setExpression("d", formatDoubleCompact(metaJson.value("nominalDiaMm", params.nominalDiaMm)), ExpressionUnit::LengthMm, "公称直径");
        doc->expressions().setExpression("L", formatDoubleCompact(params.lengthMm), ExpressionUnit::LengthMm, "公称长度");
    }

    FeatureRecord rec;
    rec.kind = FeatureKind::ImportedBody;
    rec.name = featureTitle;
    metaJson["isStandardFastenerOrShaft"] = containsFastenerKeyword(partName);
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

// Shared by Studio and the batch converter. An assembly is a design export:
// hiding or exploding a component changes only its presentation.
std::pair<std::vector<StepExportPrototype>, std::vector<StepExportOccurrence>> buildStepHierarchy(
    const std::vector<std::shared_ptr<AssemblyDocument>>& assemblies,
    const std::vector<std::shared_ptr<PartDocument>>& parts, std::string& rootName) {
    std::vector<StepExportPrototype> prototypes;
    std::vector<StepExportOccurrence> occurrences;
    std::unordered_set<std::string> defined;
    auto ensurePrototype = [&](const PartDocument& part) {
        if (defined.contains(part.prototypeUuid())) return true;
        StepExportPrototype proto;
        proto.prototypeId = part.prototypeUuid();
        proto.partName = part.partName();
        for (const auto& body : part.activeBodies()) {
            if (body.brep.isNull()) continue;
            const auto& layers = part.layers();
            auto props = layers.objectProps(layers.allObjectProps().contains(body.bodyTag)
                                            ? body.bodyTag : body.ownerFeatureTag);
            const auto color = props.hasCustomColor ? props.color : part.material().baseColor;
            if (proto.bodies.empty()) {
                proto.baseColor = color;
                proto.hasBaseColor = true;
            } else if (color.r != proto.baseColor.r || color.g != proto.baseColor.g ||
                       color.b != proto.baseColor.b || color.a != proto.baseColor.a) {
                // XCAF has one base style per prototype. Fill other body styles
                // on their unpainted faces without replacing individual paint.
                for (int i = 1, n = body.brep.faceCount(); i <= n; ++i)
                    props.faceColors.try_emplace(i, color);
            }
            proto.bodies.push_back(body.brep);
            proto.bodyFaceColors.emplace_back(props.faceColors.begin(), props.faceColors.end());
        }
        if (proto.bodies.empty()) return false;
        defined.insert(proto.prototypeId);
        prototypes.push_back(std::move(proto));
        return true;
    };

    // Preserve independent part tabs on batch conversion, without resurrecting
    // suppressed instances or exporting an open prototype as an extra copy.
    std::unordered_set<std::string> referenced;
    for (const auto& assy : assemblies) {
        if (!assy) continue;
        for (const auto& comp : assy->components())
            if (comp.part) referenced.insert(comp.part->prototypeUuid());
    }
    for (const auto& part : parts) {
        if (!part || !referenced.insert(part->prototypeUuid()).second || !ensurePrototype(*part)) continue;
        auto& occ = occurrences.emplace_back();
        occ.instanceName = part->partName();
        occ.prototypeId = part->prototypeUuid();
    }
    const bool groupAssemblies = assemblies.size() > 1 || !occurrences.empty();
    for (const auto& assy : assemblies) {
        if (!assy) continue;
        int root = -1;
        if (groupAssemblies) {
            root = static_cast<int>(occurrences.size());
            auto& group = occurrences.emplace_back();
            group.instanceName = assy->name();
            group.isSubAssembly = true;
        } else rootName = assy->name();

        // Build ancestor paths only for surviving leaves. This also handles
        // reparenting to a later node, and prevents empty XCAF subassemblies.
        std::unordered_map<SafeTag, int> indices;
        auto append = [&](auto&& self, const AssemblyComponent& comp) -> int {
            if (auto it = indices.find(comp.instanceTag); it != indices.end()) return it->second;
            const auto* parent = comp.parentComponentTag ? assy->findComponent(comp.parentComponentTag) : nullptr;
            const int parentIndex = parent ? self(self, *parent) : root;
            const int index = static_cast<int>(occurrences.size());
            auto& occ = occurrences.emplace_back();
            occ.instanceName = comp.instanceName;
            occ.parentOccurrenceIndex = parentIndex;
            occ.isSubAssembly = comp.isSubAssemblyNode;
            if (!occ.isSubAssembly) occ.prototypeId = comp.part->prototypeUuid();
            occ.localTransform = comp.transform;
            occ.hasOverrideColor = comp.useOverrideColor;
            if (occ.hasOverrideColor) occ.overrideColor = comp.overrideColor;
            indices.emplace(comp.instanceTag, index);
            return index;
        };
        for (const auto& comp : assy->components()) {
            if (comp.isSubAssemblyNode || !comp.part || assy->isEffectivelySuppressed(comp)) continue;
            if (ensurePrototype(*comp.part)) append(append, comp);
        }
        if (groupAssemblies && indices.empty()) occurrences.pop_back();
    }
    return {std::move(prototypes), std::move(occurrences)};
}

} // namespace ugnx
