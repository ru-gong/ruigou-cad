#include "ugnx/feature/sketch_placement.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRep_Tool.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS_Edge.hxx>
#include <nlohmann/json.hpp>

#include <cmath>
#include <numbers>

namespace ugnx {
namespace {

const DatumObject* datumFor(const PartDocument& doc, SafeTag tag) {
    if (tag) for (const auto& d : doc.activeDatums()) if (d.featureTag == tag) return &d;
    return nullptr;
}

const BrepBody* bodyFor(const PartDocument& doc, const TopoRef& ref) {
    if (ref.sceneBodyTag) {
        const auto* body = doc.findBody(ref.sceneBodyTag);
        return body ? &body->brep : nullptr;
    }
    if (!ref.bodyFeatureTag) return nullptr;
    for (const auto& body : doc.activeBodies())
        if (body.ownerFeatureTag == ref.bodyFeatureTag || body.bodyTag == ref.bodyFeatureTag) return &body.brep;
    return nullptr;
}

int edgeIndex(const BrepBody& body, const TopoRef& ref) {
    if (ref.kind != SubshapeKind::Edge || ref.transientIndex < 1) return 0;
    if (ref.transientIndex > body.edgeCount() &&
        (ref.sourceShapeRevision == body.shapeRevisionId() || ref.characteristicSize <= 0)) return 0;
    const int i = body.resolveEdgeRef(ref);
    return i > 0 && i <= body.edgeCount() ? i : 0;
}

std::optional<CoordinateSystem> pathPlane(const PartDocument& doc, const TopoRef& ref, double percent) {
    const auto* body = bodyFor(doc, ref);
    const int i = body ? edgeIndex(*body, ref) : 0;
    if (!i) return {};
    try {
        const auto& edge = body->edgeAt(i);
        if (edge.IsNull() || BRep_Tool::Degenerated(edge)) return {};
        const BRepAdaptor_Curve curve(edge);
        const double length = GCPnts_AbscissaPoint::Length(curve, Precision::Confusion());
        if (!std::isfinite(length) || length <= Precision::Confusion()) return {};
        const bool reversed = edge.Orientation() == TopAbs_REVERSED;
        const double fraction = (reversed ? 100.0 - percent : percent) / 100.0;
        double u = curve.FirstParameter();
        if (fraction == 1.0) u = curve.LastParameter();
        else if (fraction > 0) {
            GCPnts_AbscissaPoint sample(Precision::Confusion(), curve, fraction * length, u);
            if (!sample.IsDone()) return {};
            u = sample.Parameter();
        }
        gp_Pnt point;
        gp_Vec tangent;
        curve.D1(u, point, tangent);
        if (!(tangent.SquareMagnitude() > 1e-18)) return {};
        if (reversed) tangent.Reverse();
        const Vec3 z = Vec3{tangent.X(), tangent.Y(), tangent.Z()}.normalized();
        const Vec3 hint = std::abs(z.x) < 0.95 ? Vec3{1,0,0} : Vec3{0,1,0};
        const Vec3 y = z.cross(hint).normalized();
        return CoordinateSystem{{point.X(), point.Y(), point.Z()}, y.cross(z), y, z};
    } catch (const Standard_Failure&) {
        return {};
    }
}

std::optional<Vec3> referencePoint(const PartDocument& doc, const TopoRef& ref, const std::string& snap) {
    const auto* body = bodyFor(doc, ref);
    if (body && ref.kind == SubshapeKind::Vertex && ref.transientIndex > 0) {
        const int i = body->resolveVertexRef(ref);
        if (i > 0 && i <= body->vertexCount()) return body->vertexPoint(i);
    }
    if (body && ref.kind == SubshapeKind::Edge) {
        const int i = edgeIndex(*body, ref);
        if (!i) return {};
        const auto edge = body->inspectEdge(i);
        if (snap == "start") return edge.startPt;
        if (snap == "end") return edge.endPt;
        if (snap == "mid") return edge.midPt;
        if (snap == "center") return edge.centerPt;
        if (ref.hasExactPickPoint) return ref.exactPickPoint;
        if (edge.kind == AnalyticCurveKind::Circle || edge.kind == AnalyticCurveKind::Ellipse)
            return edge.centerPt;
        return edge.midPt;
    }
    if (ref.hasExactPickPoint && ref.kind == SubshapeKind::Vertex) return ref.exactPickPoint;
    return {};
}

} // namespace

CoordinateSystem principalPlane(const CoordinateSystem& base, int index) {
    if (index == 1) return {base.origin, base.yAxis, base.zAxis, base.xAxis};
    if (index == 2) return {base.origin, base.zAxis, base.xAxis, base.yAxis};
    return base;
}

TopoRef datumPlaneRef(const PartDocument& doc, SafeTag tag, const CoordinateSystem& frame) {
    TopoRef ref;
    ref.bodyFeatureTag = tag;
    ref.kind = SubshapeKind::Face;
    ref.direction = frame.zAxis;
    ref.centroid = frame.xAxis;
    ref.exactPickPoint = frame.origin;
    ref.hasExactPickPoint = true;
    // A datum has no B-rep face index. Keep its three planes distinct in
    // collectors and follow the same local axes if the datum moves later.
    ref.transientIndex = 0;
    const auto* datum = datumFor(doc, tag);
    if (!tag || (datum && datum->kind == FeatureKind::DatumCsys)) {
        const auto base = datum ? datum->csys : CoordinateSystem::worldXY();
        for (int i = 0; i < 3; ++i) {
            const auto plane = principalPlane(base, i);
            if (plane.zAxis.dot(frame.zAxis) > 0.999999 && plane.xAxis.dot(frame.xAxis) > 0.999999)
                ref.transientIndex = -1 - i;
        }
    }
    return ref;
}

std::optional<CoordinateSystem> pickedPlane(const PartDocument& doc, const TopoRef& ref) {
    if (ref.kind != SubshapeKind::Face) return {};
    if (!ref.sceneBodyTag) {
        const auto* datum = datumFor(doc, ref.bodyFeatureTag);
        if (datum && datum->kind == FeatureKind::DatumPlane) return datum->csys;
        if ((!ref.bodyFeatureTag || (datum && datum->kind == FeatureKind::DatumCsys)) &&
            ref.hasExactPickPoint && ref.direction.lengthSq() > 0.5) {
            if (datum && ref.transientIndex >= -3 && ref.transientIndex <= -1)
                return principalPlane(datum->csys, -1 - ref.transientIndex);
            const Vec3 z = ref.direction.normalized();
            Vec3 x = ref.centroid - z * z.dot(ref.centroid);
            if (x.lengthSq() < 1e-8) {
                const auto base = datum ? datum->csys : CoordinateSystem::worldXY();
                for (int i = 0; i < 3; ++i) {
                    const auto plane = principalPlane(base, i);
                    if (std::abs(z.dot(plane.zAxis)) > 0.999999) x = plane.xAxis;
                }
            }
            if (x.lengthSq() < 1e-8) return {};
            x = x.normalized();
            return CoordinateSystem{ref.exactPickPoint, x, z.cross(x), z};
        }
    }
    const auto* body = bodyFor(doc, ref);
    if (!body || ref.transientIndex < 1) return {};
    if (ref.transientIndex > body->faceCount() &&
        (ref.sourceShapeRevision == body->shapeRevisionId() || ref.characteristicSize <= 0)) return {};
    const int i = body->resolveFaceRef(ref);
    if (i < 1 || i > body->faceCount()) return {};
    const auto face = body->inspectFace(i);
    if (face.kind != AnalyticSurfaceKind::Plane) return {};
    return face.localFrame;
}

std::optional<ResolvedEntityInput> resolveDirectionEntity(
    const PartDocument& doc, const TopoRef& ref, const RigidTransform& worldXf) {
    ResolvedEntityInput entity;
    entity.ref = ref;
    entity.worldXf = worldXf;
    const auto* d = ref.sceneBodyTag ? nullptr : datumFor(doc, ref.bodyFeatureTag);
    if (!ref.sceneBodyTag && (d || ref.transientIndex <= 0)) {
        std::optional<CoordinateSystem> frame;
        if (ref.kind == SubshapeKind::Face) {
            frame = pickedPlane(doc, ref);
            entity.isDatumPlane = true;
        } else if (ref.kind == SubshapeKind::Edge) {
            entity.isDatumAxis = true;
            if (d && d->kind == FeatureKind::DatumAxis) frame = d->csys;
            else if ((!ref.bodyFeatureTag || (d && d->kind == FeatureKind::DatumCsys)) &&
                     ref.transientIndex >= -3 && ref.transientIndex <= -1) {
                // -1, -2, -3 identify X, Y, Z. Follow the owning frame on regeneration.
                frame = principalPlane(d ? d->csys : CoordinateSystem::worldXY(), (-ref.transientIndex) % 3);
                if (!d && ref.hasExactPickPoint) {
                    frame->origin = ref.exactPickPoint;
                    frame->zAxis = ref.direction;
                }
            }
        }
        if (frame) {
            entity.datumFrame = {worldXf.applyPoint(frame->origin), worldXf.applyVector(frame->xAxis),
                                 worldXf.applyVector(frame->yAxis), worldXf.applyVector(frame->zAxis)};
            if (d) entity.displayName = d->name;
            // The stored point is the original datum origin. A moved datum owns its new anchor.
            entity.ref.exactPickPoint = entity.datumFrame.origin;
            return entity;
        }
        if (entity.isDatumPlane || entity.isDatumAxis) return {};
    }
    if (!ref.sceneBodyTag && !ref.bodyFeatureTag) {
        if (ref.isDirectionPoint() && ref.hasExactPickPoint) return entity;
        if (const auto* primary = doc.primarySolidBody()) entity.body = &primary->brep;
    } else entity.body = bodyFor(doc, ref);
    if (!entity.body) return {};
    return entity;
}

ResolvedVector3D referenceDirection(const PartDocument& doc, std::span<const TopoRef> refs) {
    if (refs.empty() || refs.size() > 2) return {};
    UgVectorSpec spec;
    spec.primaryRef = resolveDirectionEntity(doc, refs.front());
    if (refs.size() == 2) {
        if (!refs.front().isDirectionPoint() || !refs.back().isDirectionPoint()) return {};
        spec.secondaryRef = resolveDirectionEntity(doc, refs.back());
        if (!spec.secondaryRef) return {};
    }
    return AnalysisOps::resolveVector(spec);
}

ResolvedVector3D datumAxisFromRefs(const PartDocument& doc, std::span<const TopoRef> refs) {
    if (refs.size() != 2 || refs[0].isDirectionPoint() || refs[1].isDirectionPoint())
        return referenceDirection(doc, refs);
    const auto a = pickedPlane(doc, refs[0]), b = pickedPlane(doc, refs[1]);
    if (!a || !b) return {};
    const Vec3 line = a->zAxis.cross(b->zAxis);
    if (line.lengthSq() <= 1e-12) return {};
    // Move along the first plane, perpendicular to the intersection, until reaching the second.
    const Vec3 step = line.cross(a->zAxis);
    const Vec3 point = a->origin + step * (b->zAxis.dot(b->origin - a->origin) / line.lengthSq());
    return {true, line.normalized(), point, "两平面交线"};
}

Result<SketchPlaneAttachment> evaluateSketchPlacement(
    const PartDocument& doc, const nlohmann::json& p, const std::vector<TopoRef>& refs,
    std::string* directionSummary) {
    if (directionSummary) directionSummary->clear();
    using Placement = Result<SketchPlaneAttachment>;
    auto invalid = [](const char* reason) { return Placement::failure(ErrorCode::InvalidInput, reason); };
    auto number = [&](const char* key) {
        return doc.expressions().evaluateFormula(p.value(key, "0")).value;
    };
    const bool alongPath = p.contains("pathPercent");
    const char* pathError = "请选择一条三维边或空间曲线作为草图路径";
    if (refs.empty()) return invalid(alongPath ? pathError : "请选择平面或基准面");
    for (const auto& ref : refs) if (ref.componentInstanceTag) return invalid("请选择当前工作部件中的几何对象");
    const auto& host = refs.front();
    CoordinateSystem frame;
    if (alongPath) {
        const auto percent = number("pathPercent");
        if (!percent || !(*percent >= 0 && *percent <= 100)) return invalid("弧长位置必须在 0 到 100% 之间");
        const auto plane = pathPlane(doc, host, *percent);
        if (!plane) return invalid(pathError);
        frame = *plane;
    } else {
        const auto plane = pickedPlane(doc, host);
        if (!plane) return invalid("所选表面不是平面，请选择实体平面或基准面");
        frame = *plane;
    }
    if (p.value("flipNormal", false)) {
        frame.zAxis = -frame.zAxis;
        frame.yAxis = -frame.yAxis;
    }
    if (p.contains("directionRef")) {
        const auto i = p.at("directionRef").get<size_t>();
        if (i >= refs.size()) return invalid("参考方向已失效，请重新选择");
        std::vector<TopoRef> direction{refs[i]};
        direction.front().pointSnap = p.value("directionStartSnap", refs[i].pointSnap);
        if (p.contains("directionEndRef")) {
            const auto end = p.at("directionEndRef").get<size_t>();
            if (end >= refs.size()) return invalid("参考终点已失效，请重新选择");
            direction.push_back(refs[end]);
            direction.back().pointSnap = p.value("directionEndSnap", refs[end].pointSnap);
        } else if (direction.front().isDirectionPoint()) {
            return invalid("已选第 1 个参考点，请继续选择第 2 个点建立方向向量（或清除参考方向）");
        }
        const auto vector = referenceDirection(doc, direction);
        if (!vector.valid) return invalid(direction.size() == 2 ? "两点重合或失效，请重新选择终点" :
                                        "请选择面、曲线、基准轴或两点作为参考方向");
        if (directionSummary) {
            *directionSummary = vector.summaryZh.substr(0, vector.summaryZh.find(" ("));
            if (*directionSummary == "圆弧法向") *directionSummary = "圆平面法向";
        }
        const Vec3 projected = vector.unitDir - frame.zAxis * vector.unitDir.dot(frame.zAxis);
        if (projected.lengthSq() <= 1e-8) return invalid("所选参考方向与草图平面法向平行，请改选侧面、边或两点");
        frame.xAxis = p.value("vertical", false) ? projected.normalized().cross(frame.zAxis) : projected.normalized();
        frame.yAxis = frame.zAxis.cross(frame.xAxis);
    }
    if (p.value("flipRefAxis", false)) {
        frame.xAxis = -frame.xAxis;
        frame.yAxis = -frame.yAxis;
    }
    const auto angle = number("inPlaneAngleDeg"), u = number("originOffsetU"), v = number("originOffsetV");
    if (!angle || !u || !v || !std::isfinite(*angle) || !std::isfinite(*u) || !std::isfinite(*v))
        return invalid("请检查平面内旋转角和原点偏置的表达式");
    const double radians = *angle * (std::numbers::pi / 180.0);
    frame.xAxis = frame.xAxis * std::cos(radians) + frame.yAxis * std::sin(radians);
    frame.yAxis = frame.zAxis.cross(frame.xAxis);
    if (p.contains("originRef")) {
        const auto i = p.at("originRef").get<size_t>();
        auto point = i < refs.size() ? referencePoint(doc, refs[i], p.value("originSnap", "")) : std::nullopt;
        if (!point) return invalid("请选择顶点、端点、中点或圆弧中心作为原点");
        frame.origin = frame.toWorld(frame.projectToUV(*point));
    }
    frame.origin = frame.toWorld({*u, *v});
    const bool onFace = !alongPath && (host.sceneBodyTag || (host.bodyFeatureTag && !datumFor(doc, host.bodyFeatureTag)));
    return Placement::success({onFace, host, frame});
}

} // namespace ugnx
