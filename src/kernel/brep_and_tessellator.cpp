#include "ugnx/kernel/brep_body.h"
#include "ugnx/kernel/tessellator.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepGProp.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_Curve.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <ElSLib.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GeomAbs_Shape.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <Geom_Curve.hxx>
#include <Geom_RectangularTrimmedSurface.hxx>
#include <Geom_Surface.hxx>
#include <NCollection_HSequence.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_List.hxx>
#include <OSD_Parallel.hxx>
#include <Poly_Polygon3D.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangle.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <ShapeAnalysis_Surface.hxx>
#include <ShapeFix_Face.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopAbs_State.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_FormatVersion.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Elips.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <exception>
#include <limits>
#include <mutex>
#include <numbers>
#include <numeric>
#include <queue>
#include <sstream>
#include <thread>
#include <unordered_map>
#include <utility>

#ifdef _WIN32
#include <latch>
#include <windows.h>
#endif

namespace ugnx {

namespace {

using ShapeIndexedMap = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;
using ShapeList = NCollection_List<TopoDS_Shape>;
using ShapeAncestorsMap = NCollection_IndexedDataMap<TopoDS_Shape, ShapeList, TopTools_ShapeMapHasher>;

constexpr double kPi = std::numbers::pi;
std::atomic<std::uint64_t> g_accelBuildCount{0};

bool hasSurface(const TopoDS_Face& face) {
    TopLoc_Location location;
    return !face.IsNull() && !BRep_Tool::Surface(face, location).IsNull();
}

inline Vec3 toVec3(const gp_Pnt& p) noexcept {
    return {p.X(), p.Y(), p.Z()};
}

inline Vec3 toVec3(const gp_Dir& d) noexcept {
    return {d.X(), d.Y(), d.Z()};
}

inline Vec3 toVec3(const gp_Vec& v) noexcept {
    return {v.X(), v.Y(), v.Z()};
}

inline gp_Pnt toGpPnt(const Vec3& v) noexcept {
    return gp_Pnt(v.x, v.y, v.z);
}

CoordinateSystem buildOrthonormalFrame(const Vec3& origin, const Vec3& zDirRaw, const Vec3& xHintRaw) noexcept {
    CoordinateSystem cs;
    cs.origin = origin;
    cs.zAxis = zDirRaw.normalized();

    Vec3 xProj = xHintRaw - cs.zAxis * xHintRaw.dot(cs.zAxis);
    if (xProj.lengthSq() < 1e-12) {
        const Vec3 fallback = (std::abs(cs.zAxis.z) < 0.9) ? Vec3{0.0, 0.0, 1.0} : Vec3{1.0, 0.0, 0.0};
        xProj = fallback - cs.zAxis * fallback.dot(cs.zAxis);
    }
    cs.xAxis = xProj.normalized();
    cs.yAxis = cs.zAxis.cross(cs.xAxis).normalized();
    return cs;
}

gp_Trsf toGpTrsf(const RigidTransform& xf) {
    gp_Trsf trsf;
    trsf.SetValues(
        xf.rot[0], xf.rot[1], xf.rot[2], xf.trans.x,
        xf.rot[3], xf.rot[4], xf.rot[5], xf.trans.y,
        xf.rot[6], xf.rot[7], xf.rot[8], xf.trans.z);
    return trsf;
}

bool isRigidIdentity(const RigidTransform& xf) noexcept {
    constexpr double kTol = 1e-11;
    return std::abs(xf.rot[0] - 1.0) < kTol && std::abs(xf.rot[1]) < kTol && std::abs(xf.rot[2]) < kTol &&
           std::abs(xf.rot[3]) < kTol && std::abs(xf.rot[4] - 1.0) < kTol && std::abs(xf.rot[5]) < kTol &&
           std::abs(xf.rot[6]) < kTol && std::abs(xf.rot[7]) < kTol && std::abs(xf.rot[8] - 1.0) < kTol &&
           std::abs(xf.trans.x) < kTol && std::abs(xf.trans.y) < kTol && std::abs(xf.trans.z) < kTol;
}

Vec3 computeNormalizedBBoxUVW(const Vec3& pt, const BoundingBox3D& bbox) noexcept {
    if (!bbox.valid()) {
        return {0.5, 0.5, 0.5};
    }
    const Vec3 sz = bbox.size();
    const double sx = std::max(sz.x, 1e-6);
    const double sy = std::max(sz.y, 1e-6);
    const double szz = std::max(sz.z, 1e-6);
    return {
        std::clamp((pt.x - bbox.minPt.x) / sx, 0.0, 1.0),
        std::clamp((pt.y - bbox.minPt.y) / sy, 0.0, 1.0),
        std::clamp((pt.z - bbox.minPt.z) / szz, 0.0, 1.0),
    };
}

int ancestorCount(const TopoDS_Shape& subshape, const ShapeAncestorsMap& ancestors) {
    return ancestors.Contains(subshape) ? static_cast<int>(ancestors.FindFromKey(subshape).Size()) : 0;
}

struct UVBounds {
    double uMin, uMax, vMin, vMax;
};

UVBounds boundedUV(const TopoDS_Face& face) {
    UVBounds b{};
    BRepTools::UVBounds(face, b.uMin, b.uMax, b.vMin, b.vMax);
    auto boundAxis = [](double& lo, double& hi) {
        const bool openLo = !std::isfinite(lo) || Precision::IsInfinite(lo);
        const bool openHi = !std::isfinite(hi) || Precision::IsInfinite(hi);
        if (openLo) lo = openHi ? -1000.0 : std::min(-1000.0, hi - 1000.0);
        if (openHi) hi = std::max(1000.0, lo + 1000.0);
        if (hi < lo) std::swap(hi, lo);
    };
    boundAxis(b.uMin, b.uMax);
    boundAxis(b.vMin, b.vMax);
    return b;
}

double trimParameter(double p, double lo, double hi, double period, double target) {
    // Select the equivalent periodic branch on a trim that crosses the seam.
    if (period > 0.0) {
        const double first = std::ceil((lo - p) / period);
        const double last = std::floor((hi - p) / period);
        const double shift = first <= last
            ? std::clamp(std::round((target - p) / period), first, last)
            : std::round((std::midpoint(lo, hi) - p) / period);
        p += shift * period;
    }
    return std::clamp(p, lo, hi);
}

// Move a coarse grid seed onto the local tangent plane before asking OCCT to
// converge. Large initial UV jumps can otherwise trigger its expensive fallback.
gp_Pnt2d refineGridSeed(const Geom_Surface& surface, const gp_Pnt& target,
                        const UVBounds& b, gp_Pnt2d uv) {
    for (int step = 0; step < 3; ++step) {
        gp_Pnt point;
        gp_Vec du, dv;
        surface.D1(uv.X(), uv.Y(), point, du, dv);
        const gp_Vec residual(point, target);
        if (residual.SquareMagnitude() < 1e-8) break;
        const double uu = du.SquareMagnitude(), vv = dv.SquareMagnitude(), uvDot = du.Dot(dv);
        const double det = uu * vv - uvDot * uvDot;
        if (det <= 1e-14 * uu * vv) break;
        const double ru = residual.Dot(du), rv = residual.Dot(dv);
        const double uCell = (b.uMax - b.uMin) * 0.25, vCell = (b.vMax - b.vMin) * 0.25;
        const double uStep = std::clamp((ru * vv - rv * uvDot) / det, -uCell, uCell);
        const double vStep = std::clamp((rv * uu - ru * uvDot) / det, -vCell, vCell);
        uv.SetCoord(std::clamp(uv.X() + uStep, b.uMin, b.uMax),
                    std::clamp(uv.Y() + vStep, b.vMin, b.vMax));
    }
    return uv;
}

AnalyticCurveKind curveKind(GeomAbs_CurveType type) noexcept {
    switch (type) {
        case GeomAbs_Line: return AnalyticCurveKind::Line;
        case GeomAbs_Circle: return AnalyticCurveKind::Circle;
        case GeomAbs_Ellipse: return AnalyticCurveKind::Ellipse;
        case GeomAbs_BSplineCurve: return AnalyticCurveKind::BSpline;
        case GeomAbs_BezierCurve: return AnalyticCurveKind::Bezier;
        default: return AnalyticCurveKind::Other;
    }
}

void addTriangleArea(const Vec3& a, const Vec3& b, const Vec3& c,
                     double area, double& total, Vec3& moment) {
    total += area;
    moment = moment + (a + b + c) * (area / 3.0);
}

bool edgeTangentAtVertex(const TopoDS_Edge& e, const gp_Pnt& vPt, bool outgoing, Vec3& outDir) {
    if (BRep_Tool::Degenerated(e)) {
        return false;
    }
    BRepAdaptor_Curve c(e);
    const double u0 = c.FirstParameter();
    const double u1 = c.LastParameter();
    const double d0 = c.Value(u0).SquareDistance(vPt);
    const double d1 = c.Value(u1).SquareDistance(vPt);
    const bool atStart = (d0 <= d1);
    const double uEval = atStart ? u0 : u1;

    gp_Pnt p;
    gp_Vec deriv;
    c.D1(uEval, p, deriv);
    if (deriv.SquareMagnitude() < 1e-18) {
        return false;
    }
    Vec3 dir = toVec3(deriv).normalized();
    // deriv points from u0 -> u1 (into edge at u0, out of edge at u1)
    if (outgoing) {
        if (atStart) {
            dir = -dir;
        }
    } else {
        if (!atStart) {
            dir = -dir;
        }
    }
    outDir = dir;
    return true;
}

bool evaluateFaceNormalAtEdgeMid(const TopoDS_Edge& edge, const TopoDS_Face& face, Vec3& outNormal) {
    try {
        if (!hasSurface(face)) return false;
        double cFirst = 0.0;
        double cLast = 0.0;
        occ::handle<Geom2d_Curve> pcurve = BRep_Tool::CurveOnSurface(edge, face, cFirst, cLast);
        if (pcurve.IsNull()) {
            return false;
        }
        const gp_Pnt2d uv = pcurve->Value(0.5 * (cFirst + cLast));
        BRepAdaptor_Surface surf(face, false);
        BRepLProp_SLProps slprops(surf, uv.X(), uv.Y(), 1, 1e-6);
        if (!slprops.IsNormalDefined()) {
            return false;
        }
        gp_Dir n = slprops.Normal();
        if (face.Orientation() == TopAbs_REVERSED) {
            n.Reverse();
        }
        outNormal = toVec3(n);
        return true;
    } catch (const Standard_Failure&) {
        return false;
    }
}

bool smoothAcross(const TopoDS_Edge& edge, const TopoDS_Face& a, const TopoDS_Face& b, double cosTol) {
    if (BRep_Tool::HasContinuity(edge, a, b) && BRep_Tool::Continuity(edge, a, b) >= GeomAbs_G1) return true;
    Vec3 na, nb;
    return evaluateFaceNormalAtEdgeMid(edge, a, na) && evaluateFaceNormalAtEdgeMid(edge, b, nb) &&
           na.dot(nb) >= cosTol;
}

bool rayBoxIntersect(const Vec3& rayOrigin, const Vec3& rayDir, const BoundingBox3D& box,
                     double pad, double& tMinOut, double rayTMin) {
    if (!box.valid()) {
        return false;
    }
    const Vec3 bMin{box.minPt.x - pad, box.minPt.y - pad, box.minPt.z - pad};
    const Vec3 bMax{box.maxPt.x + pad, box.maxPt.y + pad, box.maxPt.z + pad};

    double tmin = rayTMin;
    double tmax = 1e30;

    const double orig[3] = {rayOrigin.x, rayOrigin.y, rayOrigin.z};
    const double dir[3] = {rayDir.x, rayDir.y, rayDir.z};
    const double mn[3] = {bMin.x, bMin.y, bMin.z};
    const double mx[3] = {bMax.x, bMax.y, bMax.z};

    for (int i = 0; i < 3; ++i) {
        if (std::abs(dir[i]) < 1e-15) {
            if (orig[i] < mn[i] || orig[i] > mx[i]) {
                return false;
            }
        } else {
            const double invD = 1.0 / dir[i];
            double t1 = (mn[i] - orig[i]) * invD;
            double t2 = (mx[i] - orig[i]) * invD;
            if (t1 > t2) {
                std::swap(t1, t2);
            }
            tmin = std::max(tmin, t1);
            tmax = std::min(tmax, t2);
            if (tmin > tmax) {
                return false;
            }
        }
    }

    tMinOut = tmin;
    return true;
}

bool rayTriangleIntersect(
    const Vec3& rayOrigin,
    const Vec3& rayDir,
    const Vec3& v0,
    const Vec3& v1,
    const Vec3& v2,
    double& outT,
    double& w1, double& w2) {
    const Vec3 e1 = v1 - v0;
    const Vec3 e2 = v2 - v0;
    const Vec3 pvec = rayDir.cross(e2);
    const double det = e1.dot(pvec);
    if (det * det <= 1e-24 * e1.lengthSq() * e2.lengthSq()) {
        return false;
    }

    const double invDet = 1.0 / det;
    const Vec3 tvec = rayOrigin - v0;
    const double u = tvec.dot(pvec) * invDet;
    if (u < -1e-6 || u > 1.0 + 1e-6) {
        return false;
    }

    const Vec3 qvec = tvec.cross(e1);
    const double v = rayDir.dot(qvec) * invDet;
    if (v < -1e-6 || u + v > 1.0 + 1e-6) {
        return false;
    }

    outT = e2.dot(qvec) * invDet;
    w1 = u;
    w2 = v;
    return true;
}

// Minimize projected distance over the visible portion of the segment.
// This also handles an edge parallel to the ray crossing the section plane.
bool raySegmentClosest(const Ray3D& ray, const Vec3& p0, const Vec3& p1,
                       const std::vector<PickClipPlane>& planes, double rayTMin,
                       double& outRayT, Vec3& outPoint, double& outDist) {
    double lo = 0.0, hi = 1.0;
    auto clip = [&](double d0, double d1) {
        if (d0 > 0.0 && d1 > 0.0) return false;
        if (d0 > 0.0) lo = std::max(lo, d0 / (d0 - d1));
        if (d1 > 0.0) hi = std::min(hi, d0 / (d0 - d1));
        return lo <= hi;
    };
    const double t0 = (p0 - ray.origin).dot(ray.direction);
    const double t1 = (p1 - ray.origin).dot(ray.direction);
    if (!clip(rayTMin - t0, rayTMin - t1)) return false;
    for (const auto& plane : planes) {
        if (!clip((p0 - plane.origin).dot(plane.normal) - plane.tolerance,
                  (p1 - plane.origin).dot(plane.normal) - plane.tolerance)) return false;
    }
    const Vec3 edge = p1 - p0;
    const Vec3 projected = edge - ray.direction * edge.dot(ray.direction);
    const double lengthSq = projected.lengthSq();
    const Vec3 offset = (ray.origin - p0) + ray.direction * t0;
    double s = lengthSq > 1e-24 * edge.lengthSq()
        ? std::clamp(offset.dot(projected) / lengthSq, lo, hi)
        : (t0 < t1 ? lo : hi);
    // Keep a rounded section endpoint on the retained side of its plane.
    if ((s == lo && lo > 0.0) || (s == hi && hi < 1.0)) {
        s = std::lerp(s, std::midpoint(lo, hi), 16 * std::numeric_limits<double>::epsilon());
    }
    outPoint = p0 + edge * s;
    outRayT = std::max(rayTMin, std::lerp(t0, t1, s));
    outDist = (outPoint - (ray.origin + ray.direction * outRayT)).length();
    return true;
}

const char* surfaceKindChinese(AnalyticSurfaceKind k) noexcept {
    switch (k) {
        case AnalyticSurfaceKind::Plane: return "平面";
        case AnalyticSurfaceKind::Cylinder: return "圆柱面";
        case AnalyticSurfaceKind::Cone: return "圆锥面";
        case AnalyticSurfaceKind::Sphere: return "球面";
        case AnalyticSurfaceKind::Torus: return "圆环面";
        case AnalyticSurfaceKind::BSpline:
        case AnalyticSurfaceKind::Revolution:
        case AnalyticSurfaceKind::Extrusion:
        case AnalyticSurfaceKind::Other: return "自由曲面";
    }
    return "曲面";
}

const char* curveKindChinese(AnalyticCurveKind k) noexcept {
    switch (k) {
        case AnalyticCurveKind::Line: return "直线边";
        case AnalyticCurveKind::Circle: return "圆弧边";
        case AnalyticCurveKind::Ellipse: return "椭圆边";
        case AnalyticCurveKind::BSpline:
        case AnalyticCurveKind::Bezier: return "样条边";
        case AnalyticCurveKind::Other: return "边";
    }
    return "边";
}

} // namespace

struct BrepBody::Impl {
    TopoDS_Shape shape;
    mutable ShapeIndexedMap faces;
    mutable ShapeIndexedMap edges;
    mutable ShapeIndexedMap vertices;
    mutable bool facesBuilt = false;
    mutable bool edgesBuilt = false;
    mutable bool verticesBuilt = false;

    // Rigid placements share the underlying TShape and its mutable triangulations.
    std::shared_ptr<std::recursive_mutex> mutex = std::make_shared<std::recursive_mutex>();
    std::uint64_t revision = 0;
    mutable std::optional<BoundingBox3D> cachedBBox;
    mutable std::optional<bool> hasMeshOnlyFace;
    struct FaceMass {
        double area;
        Vec3 centroid;
    };
    mutable std::vector<FaceMass> meshFaceMass;
    mutable std::unordered_map<int, FaceQuickInfo> faceQuickCache;
    mutable std::unordered_map<int, FaceInspectionInfo> faceInfoCache, exactFaceInfoCache;
    mutable std::unordered_map<int, EdgeInspectionInfo> edgeInfoCache;
    mutable std::unordered_map<int, std::vector<int>> boundaryEdges;
    mutable std::unordered_map<int, UVBounds> faceBounds;
    struct Projection {
        occ::handle<ShapeAnalysis_Surface> analysis;
        std::optional<std::array<gp_Pnt, 25>> grid;
    };
    mutable std::unordered_map<int, Projection> projections;
    mutable std::optional<ShapeAncestorsMap> edgeToFaces, vertexToEdges;

    explicit Impl(const TopoDS_Shape& s = {}) : shape(s) {
        static std::atomic<std::uint64_t> nextRevision{1};
        if (!s.IsNull()) revision = nextRevision.fetch_add(1, std::memory_order_relaxed);
    }

    UVBounds boundsForFace(int index, const TopoDS_Face& face) const {
        std::lock_guard lock(*mutex);
        auto it = faceBounds.find(index);
        if (it != faceBounds.end()) return it->second;
        return faceBounds.emplace(index, boundedUV(face)).first->second;
    }

    const ShapeAncestorsMap& ancestors(TopAbs_ShapeEnum child) const {
        std::lock_guard lock(*mutex);
        auto& map = child == TopAbs_EDGE ? edgeToFaces : vertexToEdges;
        if (!map) {
            ShapeAncestorsMap built;
            TopExp::MapShapesAndUniqueAncestors(shape, child,
                child == TopAbs_EDGE ? TopAbs_FACE : TopAbs_EDGE, built);
            map.emplace(std::move(built));
        }
        return *map;
    }

    const std::vector<int>& boundaryForFace(int index) const {
        std::lock_guard lock(*mutex);
        ensureFaces();
        static const std::vector<int> empty;
        if (index < 1 || index > faces.Extent()) return empty;
        if (const auto it = boundaryEdges.find(index); it != boundaryEdges.end()) return it->second;
        ensureEdges();
        std::vector<int> result;
        for (TopExp_Explorer exp(faces.FindKey(index), TopAbs_EDGE); exp.More(); exp.Next()) {
            const auto& edge = TopoDS::Edge(exp.Current());
            if (BRep_Tool::Degenerated(edge)) continue;
            const int edgeIndex = edges.FindIndex(edge);
            if (edgeIndex > 0 && std::find(result.begin(), result.end(), edgeIndex) == result.end())
                result.push_back(edgeIndex);
        }
        return boundaryEdges.emplace(index, std::move(result)).first->second;
    }

    void ensureFaces() const {
        std::lock_guard lock(*mutex);
        if (!facesBuilt) {
            faces.Clear();
            if (!shape.IsNull()) {
                TopExp::MapShapes(shape, TopAbs_FACE, faces);
            }
            facesBuilt = true;
        }
    }

    void ensureEdges() const {
        std::lock_guard lock(*mutex);
        if (!edgesBuilt) {
            edges.Clear();
            if (!shape.IsNull()) {
                // Singular surface poles have a parametric boundary but no 3D curve to select.
                for (TopExp_Explorer it(shape, TopAbs_EDGE); it.More(); it.Next()) {
                    const auto& edge = TopoDS::Edge(it.Current());
                    if (!BRep_Tool::Degenerated(edge)) edges.Add(edge);
                }
            }
            edgesBuilt = true;
        }
    }

    void ensureVertices() const {
        std::lock_guard lock(*mutex);
        if (!verticesBuilt) {
            vertices.Clear();
            if (!shape.IsNull()) {
                TopExp::MapShapes(shape, TopAbs_VERTEX, vertices);
            }
            verticesBuilt = true;
        }
    }
};

BrepBody::BrepBody() : impl_(std::make_shared<Impl>()) {}

BrepBody::BrepBody(const TopoDS_Shape& shape) : impl_(std::make_shared<Impl>(shape)) {}

BrepBody::BrepBody(const BrepBody& other) = default;
BrepBody::BrepBody(BrepBody&& other) noexcept = default;
BrepBody& BrepBody::operator=(const BrepBody& other) = default;
BrepBody& BrepBody::operator=(BrepBody&& other) noexcept = default;

BrepBody::~BrepBody() = default;

bool BrepBody::isNull() const noexcept {
    return !impl_ || impl_->shape.IsNull();
}

bool BrepBody::isValidSolid() const {
    if (isNull() || solidCount() <= 0 || isTriangulationOnlyMesh()) {
        return false;
    }
    std::lock_guard lock(*impl_->mutex);
    try {
        BRepCheck_Analyzer analyzer(impl_->shape, false);
        if (!analyzer.IsValid()) {
            return false;
        }
        GProp_GProps vprops;
        BRepGProp::VolumeProperties(impl_->shape, vprops);
        return vprops.Mass() > 1e-9;
    } catch (const Standard_Failure&) {
        return false;
    }
}

bool BrepBody::isSheetBody() const {
    if (isNull()) {
        return false;
    }
    return solidCount() == 0 && faceCount() > 0;
}

bool BrepBody::isTriangulationOnlyMesh() const noexcept {
    if (isNull()) return false;
    try {
        std::lock_guard lock(*impl_->mutex);
        if (impl_->hasMeshOnlyFace) return *impl_->hasMeshOnlyFace;
        const int count = faceCount();
        for (int i = 1; i <= count; ++i) {
            const auto& face = TopoDS::Face(impl_->faces.FindKey(i));
            TopLoc_Location loc;
            if (!hasSurface(face) && !BRep_Tool::Triangulation(face, loc).IsNull()) {
                impl_->hasMeshOnlyFace = true;
                return true;
            }
        }
        impl_->hasMeshOnlyFace = false;
    } catch (...) {
        // Do not cache an unsuccessful query.
    }
    return false;
}

const TopoDS_Shape& BrepBody::shape() const {
    static const TopoDS_Shape kNullShape;
    return impl_ ? impl_->shape : kNullShape;
}

void BrepBody::setShape(const TopoDS_Shape& shape) {
    impl_ = std::make_shared<Impl>(shape);
}

std::uint64_t BrepBody::shapeRevisionId() const noexcept {
    return impl_ ? impl_->revision : 0;
}

int BrepBody::solidCount() const {
    if (isNull()) {
        return 0;
    }
    ShapeIndexedMap solids;
    TopExp::MapShapes(impl_->shape, TopAbs_SOLID, solids);
    return solids.Extent();
}

int BrepBody::shellCount() const {
    if (isNull()) {
        return 0;
    }
    ShapeIndexedMap shells;
    TopExp::MapShapes(impl_->shape, TopAbs_SHELL, shells);
    return shells.Extent();
}

int BrepBody::faceCount() const {
    if (isNull()) {
        return 0;
    }
    impl_->ensureFaces();
    return impl_->faces.Extent();
}

int BrepBody::edgeCount() const {
    if (isNull()) {
        return 0;
    }
    impl_->ensureEdges();
    return impl_->edges.Extent();
}

int BrepBody::vertexCount() const {
    if (isNull()) {
        return 0;
    }
    impl_->ensureVertices();
    return impl_->vertices.Extent();
}

const TopoDS_Face& BrepBody::faceAt(int oneBasedIndex) const {
    static const TopoDS_Face kNullFace;
    if (isNull()) {
        return kNullFace;
    }
    impl_->ensureFaces();
    if (oneBasedIndex < 1 || oneBasedIndex > impl_->faces.Extent()) {
        return kNullFace;
    }
    return TopoDS::Face(impl_->faces.FindKey(oneBasedIndex));
}

const TopoDS_Edge& BrepBody::edgeAt(int oneBasedIndex) const {
    static const TopoDS_Edge kNullEdge;
    if (isNull()) {
        return kNullEdge;
    }
    impl_->ensureEdges();
    if (oneBasedIndex < 1 || oneBasedIndex > impl_->edges.Extent()) {
        return kNullEdge;
    }
    return TopoDS::Edge(impl_->edges.FindKey(oneBasedIndex));
}

const TopoDS_Vertex& BrepBody::vertexAt(int oneBasedIndex) const {
    static const TopoDS_Vertex kNullVertex;
    if (isNull()) {
        return kNullVertex;
    }
    impl_->ensureVertices();
    if (oneBasedIndex < 1 || oneBasedIndex > impl_->vertices.Extent()) {
        return kNullVertex;
    }
    return TopoDS::Vertex(impl_->vertices.FindKey(oneBasedIndex));
}

namespace {

FaceQuickInfo quickFaceGeometry(const TopoDS_Face& face, int index, const UVBounds& b) {
    FaceQuickInfo info;
    info.faceIndex = index;
    try {
        BRepAdaptor_Surface surf(face, false);
        const bool reversed = face.Orientation() == TopAbs_REVERSED;
        switch (surf.GetType()) {
            case GeomAbs_Plane: info.kind = AnalyticSurfaceKind::Plane; break;
            case GeomAbs_Cylinder: info.kind = AnalyticSurfaceKind::Cylinder; break;
            case GeomAbs_Cone: info.kind = AnalyticSurfaceKind::Cone; break;
            case GeomAbs_Sphere: info.kind = AnalyticSurfaceKind::Sphere; break;
            case GeomAbs_Torus: info.kind = AnalyticSurfaceKind::Torus; break;
            case GeomAbs_BSplineSurface:
            case GeomAbs_BezierSurface: info.kind = AnalyticSurfaceKind::BSpline; break;
            case GeomAbs_SurfaceOfRevolution: info.kind = AnalyticSurfaceKind::Revolution; break;
            case GeomAbs_SurfaceOfExtrusion: info.kind = AnalyticSurfaceKind::Extrusion; break;
            default: info.kind = AnalyticSurfaceKind::Other; break;
        }

        if (info.kind == AnalyticSurfaceKind::BSpline) {
            info.uDegree = surf.UDegree();
            info.vDegree = surf.VDegree();
            info.uPoles = surf.NbUPoles();
            info.vPoles = surf.NbVPoles();
        }
        info.uMid = std::midpoint(b.uMin, b.uMax);
        info.vMid = std::midpoint(b.vMin, b.vMax);
        BRepLProp_SLProps props(surf, info.uMid, info.vMid, 1, 1e-6);
        info.samplePoint = toVec3(props.Value());
        if (props.IsNormalDefined()) {
            info.outwardNormal = toVec3(props.Normal());
            if (reversed) info.outwardNormal = -info.outwardNormal;
        }
        if (surf.GetType() == GeomAbs_Plane) {
            const gp_Pln pln = surf.Plane();
            gp_Dir n = pln.Axis().Direction();
            if (reversed) {
                n.Reverse();
            }
            info.outwardNormal = toVec3(n);
            info.localFrame = buildOrthonormalFrame(
                info.samplePoint,
                info.outwardNormal,
                toVec3(pln.XAxis().Direction()));
        } else if (surf.GetType() == GeomAbs_Cylinder) {
            const gp_Cylinder cyl = surf.Cylinder();
            info.radius = cyl.Radius();
            const Vec3 axOrigin = toVec3(cyl.Location());
            const Vec3 axDir = toVec3(cyl.Axis().Direction());
            const Vec3 projOnAxis = axOrigin + axDir * (info.samplePoint - axOrigin).dot(axDir);
            info.localFrame = buildOrthonormalFrame(
                projOnAxis,
                axDir,
                toVec3(cyl.XAxis().Direction()));
        } else if (surf.GetType() == GeomAbs_Cone) {
            const gp_Cone cone = surf.Cone();
            info.semiAngleRad = std::abs(cone.SemiAngle());
            const Vec3 axOrigin = toVec3(cone.Location());
            const Vec3 axDir = toVec3(cone.Axis().Direction());
            const Vec3 projOnAxis = axOrigin + axDir * (info.samplePoint - axOrigin).dot(axDir);
            info.radius = cone.RefRadius();
            info.localFrame = buildOrthonormalFrame(
                projOnAxis,
                axDir,
                toVec3(cone.XAxis().Direction()));
        } else if (surf.GetType() == GeomAbs_Sphere) {
            const gp_Sphere sph = surf.Sphere();
            info.radius = sph.Radius();
            info.localFrame = buildOrthonormalFrame(
                toVec3(sph.Location()),
                toVec3(sph.Position().Direction()),
                toVec3(sph.XAxis().Direction()));
        } else if (surf.GetType() == GeomAbs_Torus) {
            const gp_Torus tor = surf.Torus();
            info.radius = tor.MinorRadius();
            info.localFrame = buildOrthonormalFrame(
                toVec3(tor.Location()),
                toVec3(tor.Axis().Direction()),
                toVec3(tor.XAxis().Direction()));
        } else {
            info.localFrame = buildOrthonormalFrame(info.samplePoint, info.outwardNormal, {1.0, 0.0, 0.0});
        }
    } catch (const Standard_Failure&) {
    }
    return info;
}

} // namespace

FaceQuickInfo BrepBody::inspectFaceFast(int oneBasedIndex) const {
    FaceQuickInfo info;
    info.faceIndex = oneBasedIndex;
    if (isNull()) return info;
    std::lock_guard lock(*impl_->mutex);
    const auto it = impl_->faceQuickCache.find(oneBasedIndex);
    if (it != impl_->faceQuickCache.end()) return it->second;
    const auto& face = faceAt(oneBasedIndex);
    if (!hasSurface(face)) return info;
    try {
        info = quickFaceGeometry(face, oneBasedIndex, impl_->boundsForFace(oneBasedIndex, face));
        impl_->faceQuickCache.emplace(oneBasedIndex, info);
    } catch (const Standard_Failure&) {
    }
    return info;
}

FaceLocalSample BrepBody::sampleFaceAtPoint(int index, const Vec3& localPoint,
                                             std::optional<Vec2> uvHint) const {
    FaceLocalSample sample;
    const auto& face = faceAt(index);
    if (face.IsNull() || !std::isfinite(localPoint.x) || !std::isfinite(localPoint.y) ||
        !std::isfinite(localPoint.z)) return sample;
    std::lock_guard lock(*impl_->mutex);
    try {
        if (!hasSurface(face)) return sample;
        BRepAdaptor_Surface surf(face, false);
        const auto b = impl_->boundsForFace(index, face);
        const gp_Pnt point = toGpPnt(localPoint);
        if (uvHint && (!std::isfinite(uvHint->x) || !std::isfinite(uvHint->y))) uvHint.reset();
        double u = 0.0, v = 0.0;
        switch (surf.GetType()) {
            case GeomAbs_Plane: ElSLib::Parameters(surf.Plane(), point, u, v); break;
            case GeomAbs_Cylinder: ElSLib::Parameters(surf.Cylinder(), point, u, v); break;
            case GeomAbs_Cone: ElSLib::Parameters(surf.Cone(), point, u, v); break;
            case GeomAbs_Sphere: ElSLib::Parameters(surf.Sphere(), point, u, v); break;
            case GeomAbs_Torus: ElSLib::Parameters(surf.Torus(), point, u, v); break;
            default: {
                TopLoc_Location loc;
                const auto& geometry = BRep_Tool::Surface(face, loc);
                if (geometry.IsNull()) return sample;
                const gp_Pnt target = loc.IsIdentity() ? point : point.Transformed(loc.Transformation().Inverted());
                auto& projection = impl_->projections[index];
                if (projection.analysis.IsNull()) {
                    // NextValueOfUV may retry internally. Give even that fallback a finite carrier.
                    UVBounds natural;
                    geometry->Bounds(natural.uMin, natural.uMax, natural.vMin, natural.vMax);
                    occ::handle<Geom_Surface> carrier = geometry;
                    const auto unbounded = [](double p) { return !std::isfinite(p) || Precision::IsInfinite(p); };
                    if (unbounded(natural.uMin) || unbounded(natural.uMax) ||
                        unbounded(natural.vMin) || unbounded(natural.vMax)) {
                        carrier = new Geom_RectangularTrimmedSurface(geometry, b.uMin, b.uMax, b.vMin, b.vMax);
                    }
                    auto analysis = occ::handle<ShapeAnalysis_Surface>(new ShapeAnalysis_Surface(carrier));
                    analysis->SetDomain(b.uMin, b.uMax, b.vMin, b.vMax);
                    projection.analysis = std::move(analysis);
                }
                gp_Pnt2d seed;
                if (uvHint) {
                    seed.SetCoord(std::clamp(uvHint->x, b.uMin, b.uMax),
                                  std::clamp(uvHint->y, b.vMin, b.vMax));
                } else {
                    auto gridUV = [&b](int i) {
                        return gp_Pnt2d(std::lerp(b.uMin, b.uMax, (i % 5) * 0.25),
                                        std::lerp(b.vMin, b.vMax, (i / 5) * 0.25));
                    };
                    if (!projection.grid) {
                        std::array<gp_Pnt, 25> grid;
                        for (int i = 0; i < 25; ++i) {
                            const auto uv = gridUV(i);
                            grid[i] = geometry->Value(uv.X(), uv.Y());
                        }
                        projection.grid = grid;
                    }
                    const auto& grid = *projection.grid;
                    const auto closest = std::min_element(grid.begin(), grid.end(),
                        [&target](const gp_Pnt& a, const gp_Pnt& b) {
                            return target.SquareDistance(a) < target.SquareDistance(b);
                        });
                    seed = refineGridSeed(*geometry, target, b, gridUV(static_cast<int>(closest - grid.begin())));
                }
                const auto uv = projection.analysis->NextValueOfUV(seed, target, 1e-4);
                u = uv.X();
                v = uv.Y();
                break;
            }
        }
        if (!std::isfinite(u) || !std::isfinite(v)) return sample;
        u = trimParameter(u, b.uMin, b.uMax, surf.IsUPeriodic() ? surf.UPeriod() : 0.0,
                          uvHint ? uvHint->x : std::midpoint(b.uMin, b.uMax));
        v = trimParameter(v, b.vMin, b.vMax, surf.IsVPeriodic() ? surf.VPeriod() : 0.0,
                          uvHint ? uvHint->y : std::midpoint(b.vMin, b.vMax));
        BRepLProp_SLProps props(surf, u, v, 2, 1e-6);
        sample.pointOnFace = toVec3(props.Value());
        sample.uv = {u, v};
        const bool reversed = face.Orientation() == TopAbs_REVERSED;
        if (surf.GetType() == GeomAbs_Sphere) {
            // The U derivative vanishes at both poles. The limiting curvature
            // and oriented normal are still defined everywhere on a sphere.
            const gp_Sphere sphere = surf.Sphere();
            if (!(sphere.Radius() > 0.0)) return sample;
            const Vec3 radial = (sample.pointOnFace - toVec3(sphere.Location())).normalized();
            const double orientation = sphere.Direct() != reversed ? 1.0 : -1.0;
            sample.outwardNormal = radial * orientation;
            sample.uTangent = toVec3(sphere.YAxis().Direction()) * std::cos(u) -
                              toVec3(sphere.XAxis().Direction()) * std::sin(u);
            sample.vTangent = radial.cross(sample.uTangent) * (sphere.Direct() ? 1.0 : -1.0);
            sample.minCurvatureRadiusMm = sample.maxCurvatureRadiusMm = orientation * sphere.Radius();
            sample.meanCurvatureInvMm = -orientation / sphere.Radius();
            sample.gaussianCurvatureInvMm2 = 1.0 / (sphere.Radius() * sphere.Radius());
            sample.hasCurvature = sample.valid = true;
            return sample;
        }
        if (props.IsNormalDefined()) {
            sample.outwardNormal = toVec3(props.Normal());
            if (reversed) sample.outwardNormal = -sample.outwardNormal;
        }
        gp_Dir tangent;
        if (props.IsTangentUDefined()) {
            props.TangentU(tangent);
            sample.uTangent = toVec3(tangent);
        }
        if (props.IsTangentVDefined()) {
            props.TangentV(tangent);
            sample.vTangent = toVec3(tangent);
        }
        sample.valid = true;
        if (props.IsCurvatureDefined()) {
            // OCCT uses the second fundamental form. Convex outward curvature is negative.
            const double sign = reversed ? -1.0 : 1.0;
            double k1 = props.MinCurvature() * sign, k2 = props.MaxCurvature() * sign;
            if (std::abs(k1) < std::abs(k2)) std::swap(k1, k2);
            // The displayed radius convention remains positive for convex faces.
            sample.minCurvatureRadiusMm = std::abs(k1) > 1e-7 ? -1.0 / k1 : 0.0;
            sample.maxCurvatureRadiusMm = std::abs(k2) > 1e-7 ? -1.0 / k2 : 0.0;
            sample.meanCurvatureInvMm = sign * props.MeanCurvature();
            sample.gaussianCurvatureInvMm2 = props.GaussianCurvature();
            sample.hasCurvature = true;
        }
    } catch (const Standard_Failure&) {
    }
    return sample;
}

FaceInspectionInfo BrepBody::inspectFace(int index) const {
    return inspectFaceProperties(index, false);
}

FaceInspectionInfo BrepBody::inspectFaceExact(int index) const {
    return inspectFaceProperties(index, true);
}

FaceInspectionInfo BrepBody::inspectFaceProperties(int index, bool exact) const {
    FaceInspectionInfo info;
    info.faceIndex = index;
    if (isNull()) return info;
    std::lock_guard lock(*impl_->mutex);
    auto& cache = exact ? impl_->exactFaceInfoCache : impl_->faceInfoCache;
    if (const auto it = cache.find(index); it != cache.end()) return it->second;
    const auto& face = faceAt(index);
    if (face.IsNull()) return info;
    const auto quick = inspectFaceFast(index);
    info.kind = quick.kind;
    info.radius = quick.radius;
    info.semiAngleRad = quick.semiAngleRad;
    info.localFrame = quick.localFrame;
    info.outwardNormal = quick.outwardNormal;
    info.centroid = quick.samplePoint;

    try {
        TopLoc_Location loc;
        const auto& tri = BRep_Tool::Triangulation(face, loc);
        const bool meshOnly = !hasSurface(face);
        if ((meshOnly || (!exact && faceCount() > 128)) &&
            !tri.IsNull() && tri->HasGeometry() && tri->NbTriangles() > 0) {
            if (static_cast<std::size_t>(index) < impl_->meshFaceMass.size() &&
                impl_->meshFaceMass[index].area > 0.0) {
                info.areaMm2 = impl_->meshFaceMass[index].area;
                info.centroid = impl_->meshFaceMass[index].centroid;
            } else {
                Vec3 moment{};
                for (int t = 1; t <= tri->NbTriangles(); ++t) {
                    int i, j, k;
                    tri->Triangle(t).Get(i, j, k);
                    const int n = tri->NbNodes();
                    if (i < 1 || i > n || j < 1 || j > n || k < 1 || k > n) continue;
                    const Vec3 a = toVec3(tri->Node(i)), b = toVec3(tri->Node(j)), c = toVec3(tri->Node(k));
                    addTriangleArea(a, b, c, 0.5 * (b - a).cross(c - a).length(), info.areaMm2, moment);
                }
                if (info.areaMm2 > 0.0) {
                    const auto& xf = loc.Transformation();
                    info.centroid = toVec3(toGpPnt(moment / info.areaMm2).Transformed(xf));
                    info.areaMm2 *= xf.ScaleFactor() * xf.ScaleFactor();
                }
            }
        } else if (!meshOnly) {
            if (!exact) return cache.emplace(index, inspectFaceExact(index)).first->second;
            GProp_GProps props;
            BRepGProp::SurfaceProperties(face, props, 1e-4);
            info.areaMm2 = std::max(0.0, props.Mass());
            info.centroid = toVec3(props.CentreOfMass());
        }
        if (info.kind == AnalyticSurfaceKind::Cylinder || info.kind == AnalyticSurfaceKind::Cone) {
            auto& frame = info.localFrame;
            frame.origin = frame.origin + frame.zAxis * (info.centroid - frame.origin).dot(frame.zAxis);
            if (info.kind == AnalyticSurfaceKind::Cone && info.radius <= 1e-9)
                info.radius = (info.centroid - frame.origin).length();
        } else if (info.kind != AnalyticSurfaceKind::Sphere && info.kind != AnalyticSurfaceKind::Torus) {
            info.localFrame.origin = info.centroid;
        }
    } catch (const Standard_Failure&) {
    }
    cache.emplace(index, info);
    return info;
}

EdgeInspectionInfo BrepBody::inspectEdge(int oneBasedIndex) const {
    EdgeInspectionInfo info;
    info.edgeIndex = oneBasedIndex;

    if (isNull()) return info;
    std::lock_guard lock(*impl_->mutex);
    const auto it = impl_->edgeInfoCache.find(oneBasedIndex);
    if (it != impl_->edgeInfoCache.end()) return it->second;
    const TopoDS_Edge& edge = edgeAt(oneBasedIndex);
    if (edge.IsNull() || BRep_Tool::Degenerated(edge)) {
        return info;
    }

    try {
        BRepAdaptor_Curve curve(edge);
        info.kind = curveKind(curve.GetType());

        const double uFirst = curve.FirstParameter();
        const double uLast = curve.LastParameter();
        const double uMid = 0.5 * (uFirst + uLast);
        const bool reversed = (edge.Orientation() == TopAbs_REVERSED);

        const gp_Pnt pFirst = curve.Value(uFirst);
        const gp_Pnt pLast = curve.Value(uLast);
        if (info.kind == AnalyticCurveKind::Line) {
            info.lengthMm = pFirst.Distance(pLast);
        } else if (info.kind == AnalyticCurveKind::Circle) {
            info.lengthMm = curve.Circle().Radius() * std::abs(uLast - uFirst);
        } else {
            GProp_GProps lprops;
            BRepGProp::LinearProperties(edge, lprops);
            info.lengthMm = std::max(0.0, lprops.Mass());
        }
        gp_Pnt pMid;
        gp_Vec d1Mid;
        curve.D1(uMid, pMid, d1Mid);

        info.startPt = toVec3(reversed ? pLast : pFirst);
        info.endPt = toVec3(reversed ? pFirst : pLast);
        info.midPt = toVec3(pMid);

        if (d1Mid.SquareMagnitude() > 1e-18) {
            Vec3 tan = toVec3(d1Mid).normalized();
            if (reversed) {
                tan = -tan;
            }
            info.midTangent = tan;
        } else {
            info.midTangent = (info.endPt - info.startPt).normalized();
        }

        info.closed = BRep_Tool::IsClosed(edge) || (toVec3(pFirst) - toVec3(pLast)).length() < 1e-6;

        if (curve.GetType() == GeomAbs_Circle) {
            const gp_Circ circ = curve.Circle();
            info.centerPt = toVec3(circ.Location());
            info.axisDir = toVec3(circ.Axis().Direction());
            info.radius = circ.Radius();
        } else if (curve.GetType() == GeomAbs_Ellipse) {
            const gp_Elips elips = curve.Ellipse();
            info.centerPt = toVec3(elips.Location());
            info.axisDir = toVec3(elips.Axis().Direction());
            info.radius = elips.MajorRadius();
        }
    } catch (const Standard_Failure&) {
    }

    impl_->edgeInfoCache.emplace(oneBasedIndex, info);
    return info;
}

Vec3 BrepBody::curveTangentAtPoint(int index, const Vec3& localPoint) const {
    const auto& edge = edgeAt(index);
    if (!edge.IsNull() && !BRep_Tool::Degenerated(edge)) {
        std::lock_guard lock(*impl_->mutex);
        try {
            BRepAdaptor_Curve adaptor(edge);
            double lo = adaptor.FirstParameter(), hi = adaptor.LastParameter();
            double u = std::midpoint(lo, hi);
            if (adaptor.GetType() != GeomAbs_Line) {
                const auto curve = BRep_Tool::Curve(edge, lo, hi);
                if (!curve.IsNull()) {
                    const auto point = toGpPnt(localPoint);
                    const double startDist = adaptor.Value(lo).SquareDistance(point);
                    const double endDist = adaptor.Value(hi).SquareDistance(point);
                    u = startDist <= endDist ? lo : hi;
                    GeomAPI_ProjectPointOnCurve projection(point, curve, lo, hi);
                    if (projection.NbPoints() > 0 &&
                        projection.NearestPoint().SquareDistance(point) < std::min(startDist, endDist))
                        u = projection.LowerDistanceParameter();
                }
            }
            gp_Pnt p;
            gp_Vec tangent;
            adaptor.D1(u, p, tangent);
            if (tangent.SquareMagnitude() > 1e-18) {
                if (edge.Orientation() == TopAbs_REVERSED) tangent.Reverse();
                return toVec3(tangent).normalized();
            }
        } catch (const Standard_Failure&) {
        }
    }
    return {1.0, 0.0, 0.0};
}

int BrepBody::adjacentFaceCountForEdge(int index) const {
    const auto& edge = edgeAt(index);
    if (edge.IsNull()) return 0;
    return ancestorCount(edge, impl_->ancestors(TopAbs_EDGE));
}

Vec3 BrepBody::vertexPoint(int oneBasedIndex) const {
    const TopoDS_Vertex& vtx = vertexAt(oneBasedIndex);
    if (vtx.IsNull()) {
        return {};
    }
    return toVec3(BRep_Tool::Pnt(vtx));
}

std::vector<int> BrepBody::tangentEdgeChain(int seedEdgeIndex, double angleTolDeg) const {
    std::vector<int> chain;
    const int nEdges = edgeCount();
    if (seedEdgeIndex < 1 || seedEdgeIndex > nEdges) {
        return chain;
    }

    std::lock_guard lock(*impl_->mutex);
    try {
        const auto& vertexToEdges = impl_->ancestors(TopAbs_VERTEX);

        const double cosTol = std::cos(std::max(0.01, angleTolDeg) * kPi / 180.0);
        std::vector<bool> visited(static_cast<std::size_t>(nEdges + 1), false);
        std::queue<int> bfs;

        visited[seedEdgeIndex] = true;
        bfs.push(seedEdgeIndex);



        while (!bfs.empty()) {
            const int curIdx = bfs.front();
            bfs.pop();
            chain.push_back(curIdx);

            const TopoDS_Edge& curEdge = edgeAt(curIdx);
            if (curEdge.IsNull() || BRep_Tool::Degenerated(curEdge)) {
                continue;
            }

            for (TopExp_Explorer vExp(curEdge, TopAbs_VERTEX); vExp.More(); vExp.Next()) {
                const TopoDS_Vertex& sharedVtx = TopoDS::Vertex(vExp.Current());
                if (!vertexToEdges.Contains(sharedVtx)) {
                    continue;
                }
                const gp_Pnt vPt = BRep_Tool::Pnt(sharedVtx);
                Vec3 outTangent;
                if (!edgeTangentAtVertex(curEdge, vPt, true, outTangent)) {
                    continue;
                }

                const ShapeList& incidentEdges = vertexToEdges.FindFromKey(sharedVtx);
                for (ShapeList::Iterator it(incidentEdges); it.More(); it.Next()) {
                    const TopoDS_Edge& candEdge = TopoDS::Edge(it.Value());
                    const int candIdx = impl_->edges.FindIndex(candEdge);
                    if (candIdx < 1 || visited[candIdx]) {
                        continue;
                    }
                    Vec3 inTangent;
                    if (edgeTangentAtVertex(candEdge, vPt, false, inTangent)) {
                        if (outTangent.dot(inTangent) >= cosTol) {
                            visited[candIdx] = true;
                            bfs.push(candIdx);
                        }
                    }
                }
            }
        }
    } catch (const Standard_Failure&) {
    }

    return chain;
}

std::vector<int> BrepBody::faceBoundaryEdges(int faceIndex) const {
    if (isNull()) return {};
    return impl_->boundaryForFace(faceIndex);
}

std::vector<int> BrepBody::tangentFaceChain(int seedFaceIndex, double angleTolDeg) const {
    std::vector<int> chain;
    const int nFaces = faceCount();
    if (seedFaceIndex < 1 || seedFaceIndex > nFaces) {
        return chain;
    }

    std::lock_guard lock(*impl_->mutex);
    try {
        const auto& edgeToFaces = impl_->ancestors(TopAbs_EDGE);

        const double cosTol = std::cos(std::max(0.01, angleTolDeg) * kPi / 180.0);
        std::vector<bool> visited(static_cast<std::size_t>(nFaces + 1), false);
        std::queue<int> bfs;

        visited[seedFaceIndex] = true;
        bfs.push(seedFaceIndex);

        while (!bfs.empty()) {
            const int curIdx = bfs.front();
            bfs.pop();
            chain.push_back(curIdx);

            const TopoDS_Face& curFace = faceAt(curIdx);
            for (TopExp_Explorer eExp(curFace, TopAbs_EDGE); eExp.More(); eExp.Next()) {
                const TopoDS_Edge& sharedEdge = TopoDS::Edge(eExp.Current());
                if (BRep_Tool::Degenerated(sharedEdge) || !edgeToFaces.Contains(sharedEdge)) {
                    continue;
                }

                const ShapeList& adjFaces = edgeToFaces.FindFromKey(sharedEdge);
                for (ShapeList::Iterator it(adjFaces); it.More(); it.Next()) {
                    const TopoDS_Face& candFace = TopoDS::Face(it.Value());
                    const int candIdx = impl_->faces.FindIndex(candFace);
                    if (candIdx < 1 || visited[candIdx]) {
                        continue;
                    }

                    if (smoothAcross(sharedEdge, curFace, candFace, cosTol)) {
                        visited[candIdx] = true;
                        bfs.push(candIdx);
                    }
                }
            }
        }
    } catch (const Standard_Failure&) {
    }

    return chain;
}

std::vector<int> BrepBody::connectedEdgeChain(int seed, bool stopAtIntersection, double maxCornerDeg) const {
    const int count = edgeCount();
    if (seed < 1 || seed > count || BRep_Tool::Degenerated(edgeAt(seed))) return {};
    std::lock_guard lock(*impl_->mutex);
    const auto& atVertex = impl_->ancestors(TopAbs_VERTEX);
    const auto& onEdge = impl_->ancestors(TopAbs_EDGE);
    const double cosTol = std::cos(std::clamp(maxCornerDeg, 0.0, 180.0) * kPi / 180.0);
    std::vector<bool> seam(count + 1), visited(count + 1);
    for (int i = 1; i <= count; ++i) {
        const auto& edge = edgeAt(i);
        if (!stopAtIntersection || !onEdge.Contains(edge)) continue;
        for (ShapeList::Iterator it(onEdge.FindFromKey(edge)); it.More(); it.Next()) {
            if (BRep_Tool::IsClosed(edge, TopoDS::Face(it.Value()))) {
                seam[i] = true;
                break;
            }
        }
    }
    std::vector<int> chain{seed};
    visited[seed] = true;
    for (std::size_t head = 0; head < chain.size(); ++head) {
        const auto& current = edgeAt(chain[head]);
        for (TopExp_Explorer v(current, TopAbs_VERTEX); v.More(); v.Next()) {
            const auto& vertex = TopoDS::Vertex(v.Current());
            std::vector<int> incident;
            for (ShapeList::Iterator it(atVertex.FindFromKey(vertex)); it.More(); it.Next()) {
                const int idx = impl_->edges.FindIndex(it.Value());
                if (idx > 0 && !BRep_Tool::Degenerated(edgeAt(idx)) &&
                    std::find(incident.begin(), incident.end(), idx) == incident.end())
                    incident.push_back(idx);
            }
            if (stopAtIntersection &&
                std::count_if(incident.begin(), incident.end(), [&](int idx) { return !seam[idx]; }) >= 3) continue;
            for (int idx : incident) {
                if (visited[idx]) continue;
                if (maxCornerDeg < 180.0) {
                    const gp_Pnt p = BRep_Tool::Pnt(vertex);
                    Vec3 incoming, outgoing;
                    if (!edgeTangentAtVertex(current, p, true, incoming) ||
                        !edgeTangentAtVertex(edgeAt(idx), p, false, outgoing) ||
                        incoming.dot(outgoing) + 1e-12 < cosTol) continue;
                }
                visited[idx] = true;
                chain.push_back(idx);
            }
        }
    }
    return chain;
}

std::vector<int> BrepBody::selectFacesByRule(FaceSelectionRule rule, int seed, double angleTolDeg) const {
    const int count = faceCount();
    if (rule == FaceSelectionRule::AllBodyFaces) {
        std::vector<int> all(count);
        std::iota(all.begin(), all.end(), 1);
        return all;
    }
    if (seed < 1 || seed > count) return {};
    if (rule == FaceSelectionRule::SingleFace) return {seed};
    if (rule == FaceSelectionRule::TangentFaces) return tangentFaceChain(seed, angleTolDeg);

    std::lock_guard lock(*impl_->mutex);
    const auto& neighbors = impl_->ancestors(TopAbs_EDGE);
    const bool pocket = rule == FaceSelectionRule::BossPocketFaces;
    const bool blend = rule == FaceSelectionRule::FilletBlendFaces;
    std::vector<FaceInspectionInfo> info(count + 1);
    double totalArea = 0.0;
    if (pocket || blend) {
        for (int i = 1; i <= count; ++i) {
            info[i] = inspectFace(i);
            totalArea += info[i].areaMm2;
        }
    }
    const auto bounds = boundingBox();
    const double radiusLimit = bounds.diagonal() * 0.5;
    const double cosTol = std::cos(std::clamp(angleTolDeg, 0.0, 2.0) * kPi / 180.0);
    const auto outerWall = [&](const FaceInspectionInfo& face) {
        if (face.areaMm2 > 0.22 * totalArea) return true;
        // Axis-aligned exterior stock walls can be small on long, narrow parts.
        const auto& p = face.centroid;
        const auto& n = face.outwardNormal;
        const double tol = std::max(1e-5, bounds.diagonal() * 1e-6);
        auto onLimit = [tol](double normal, double coord, double lo, double hi) {
            return std::abs(normal) > 0.999999 && std::min(std::abs(coord-lo), std::abs(coord-hi)) < tol;
        };
        return onLimit(n.x, p.x, bounds.minPt.x, bounds.maxPt.x) ||
               onLimit(n.y, p.y, bounds.minPt.y, bounds.maxPt.y) ||
               onLimit(n.z, p.z, bounds.minPt.z, bounds.maxPt.z);
    };
    std::vector<int> region{seed};
    std::vector<bool> visited(count + 1);
    visited[seed] = true;
    for (std::size_t head = 0; head < region.size(); ++head) {
        const auto& current = faceAt(region[head]);
        for (TopExp_Explorer e(current, TopAbs_EDGE); e.More(); e.Next()) {
            const auto& edge = TopoDS::Edge(e.Current());
            if (BRep_Tool::Degenerated(edge) || !neighbors.Contains(edge)) continue;
            for (ShapeList::Iterator it(neighbors.FindFromKey(edge)); it.More(); it.Next()) {
                const int idx = impl_->faces.FindIndex(it.Value());
                if (idx < 1 || visited[idx]) continue;
                const auto& f = info[idx];
                if (blend) {
                    const bool round = f.kind == AnalyticSurfaceKind::Cylinder || f.kind == AnalyticSurfaceKind::Torus ||
                                       f.kind == AnalyticSurfaceKind::Sphere || f.kind == AnalyticSurfaceKind::Cone;
                    if (!(round && f.radius <= radiusLimit) && !smoothAcross(edge, current, faceAt(idx), cosTol)) continue;
                } else if (pocket && count > 2) {
                    if (region.size() >= static_cast<std::size_t>(count - 1)) return region;
                    if (f.kind == AnalyticSurfaceKind::Plane && !smoothAcross(edge, current, faceAt(idx), cosTol)) {
                        if (outerWall(f)) continue;
                        // A sharp inner-wire rim separates the feature from its support face.
                        const auto outer = BRepTools::OuterWire(faceAt(idx));
                        bool onOuter = false;
                        for (TopExp_Explorer rim(outer, TopAbs_EDGE); rim.More(); rim.Next())
                            if (rim.Current().IsSame(edge)) { onOuter = true; break; }
                        if (!onOuter) continue;
                    }
                }
                visited[idx] = true;
                region.push_back(idx);
            }
        }
        if (rule == FaceSelectionRule::AdjacentFaces) break;
    }
    return region;
}

TopoRef BrepBody::makeFaceRef(int oneBasedFaceIndex, SafeTag ownerFeature) const {
    TopoRef ref;
    ref.sourceShapeRevision = shapeRevisionId();
    ref.bodyFeatureTag = ownerFeature;
    ref.kind = SubshapeKind::Face;
    ref.transientIndex = oneBasedFaceIndex;

    const FaceInspectionInfo info = inspectFace(oneBasedFaceIndex);
    ref.surfKind = info.kind;
    ref.centroid = info.centroid;
    ref.direction = (info.kind == AnalyticSurfaceKind::Cylinder || info.kind == AnalyticSurfaceKind::Cone)
                        ? info.localFrame.zAxis
                        : info.outwardNormal;
    ref.characteristicSize = info.areaMm2;
    ref.radius = info.radius;
    ref.normalizedBBoxUVW = computeNormalizedBBoxUVW(info.centroid, boundingBox());
    ref.adjacentCount = isNull() ? 0 : static_cast<int>(impl_->boundaryForFace(oneBasedFaceIndex).size());
    return ref;
}

TopoRef BrepBody::makeEdgeRef(int oneBasedEdgeIndex, SafeTag ownerFeature) const {
    TopoRef ref;
    ref.sourceShapeRevision = shapeRevisionId();
    ref.bodyFeatureTag = ownerFeature;
    ref.kind = SubshapeKind::Edge;
    ref.transientIndex = oneBasedEdgeIndex;

    const EdgeInspectionInfo info = inspectEdge(oneBasedEdgeIndex);
    ref.curveKind = info.kind;
    ref.centroid = info.midPt;
    ref.direction = (info.kind == AnalyticCurveKind::Circle || info.kind == AnalyticCurveKind::Ellipse)
                        ? info.axisDir
                        : info.midTangent;
    ref.characteristicSize = info.lengthMm;
    ref.radius = info.radius;
    ref.normalizedBBoxUVW = computeNormalizedBBoxUVW(info.midPt, boundingBox());

    ref.adjacentCount = adjacentFaceCountForEdge(oneBasedEdgeIndex);
    return ref;
}

TopoRef BrepBody::makeVertexRef(int oneBasedVertexIndex, SafeTag ownerFeature) const {
    TopoRef ref;
    ref.sourceShapeRevision = shapeRevisionId();
    ref.bodyFeatureTag = ownerFeature;
    ref.kind = SubshapeKind::Vertex;
    ref.transientIndex = oneBasedVertexIndex;
    ref.centroid = vertexPoint(oneBasedVertexIndex);
    ref.normalizedBBoxUVW = computeNormalizedBBoxUVW(ref.centroid, boundingBox());

    const auto& vertex = vertexAt(oneBasedVertexIndex);
    if (!vertex.IsNull()) ref.adjacentCount = ancestorCount(vertex, impl_->ancestors(TopAbs_VERTEX));
    return ref;
}

int BrepBody::resolveFaceRef(const TopoRef& ref) const {
    const int n = faceCount();
    const bool validIndex = ref.transientIndex >= 1 && ref.transientIndex <= n;
    if (validIndex && ref.sourceShapeRevision != 0 && ref.sourceShapeRevision == shapeRevisionId())
        return ref.transientIndex;
    if (n <= 0) {
        return 0;
    }

    const BoundingBox3D bbox = boundingBox();
    const double diag = std::max(1.0, bbox.diagonal());
    const bool hasScaleSig =
        (ref.adjacentCount > 0) || ((ref.normalizedBBoxUVW - Vec3{0.5, 0.5, 0.5}).lengthSq() > 1e-9);

    auto scoreCandidate = [&](int i) {
        const FaceInspectionInfo info = inspectFace(i);
        double score = 0.0;

        if (info.kind != ref.surfKind) {
            score += 6.0;
        }

        const Vec3 candDir = (info.kind == AnalyticSurfaceKind::Cylinder || info.kind == AnalyticSurfaceKind::Cone)
                                 ? info.localFrame.zAxis
                                 : info.outwardNormal;
        const double dirDot = (info.kind == AnalyticSurfaceKind::Cylinder || info.kind == AnalyticSurfaceKind::Cone)
                                  ? std::abs(candDir.dot(ref.direction))
                                  : candDir.dot(ref.direction);
        score += (1.0 - std::clamp(dirDot, -1.0, 1.0)) * 3.5;

        const double worldDistNorm = (info.centroid - ref.centroid).length() / diag;
        if (hasScaleSig && bbox.valid()) {
            const Vec3 candUVW = computeNormalizedBBoxUVW(info.centroid, bbox);
            const double uvwDist = (candUVW - ref.normalizedBBoxUVW).length();
            score += uvwDist * 4.6 + std::min(worldDistNorm, 1.5) * 1.4;
        } else {
            score += worldDistNorm * 5.0;
        }

        if (ref.adjacentCount > 0) {
            const int candAdj = static_cast<int>(impl_->boundaryForFace(i).size());
            const double adjDiff = static_cast<double>(std::abs(candAdj - ref.adjacentCount)) /
                                   static_cast<double>(std::max({candAdj, ref.adjacentCount, 1}));
            score += adjDiff * 0.85;
        }

        if (ref.characteristicSize > 1e-6 || info.areaMm2 > 1e-6) {
            const double maxArea = std::max({info.areaMm2, ref.characteristicSize, 1e-4});
            score += (std::abs(info.areaMm2 - ref.characteristicSize) / maxArea) * 0.45;
        }

        if (ref.radius > 1e-6 || info.radius > 1e-6) {
            const double maxRad = std::max({info.radius, ref.radius, 1e-4});
            score += (std::abs(info.radius - ref.radius) / maxRad) * 0.65;
        }

        if (i == ref.transientIndex) {
            score -= 0.02;
        }

        return score;
    };

    int bestIdx = 0;
    double bestScore = std::numeric_limits<double>::infinity();
    bool filterByKind = n > 256 && validIndex && inspectFaceFast(ref.transientIndex).kind == ref.surfKind;
    if (n > 256 && !filterByKind) {
        for (int i = 1; i <= n; ++i) {
            if (inspectFaceFast(i).kind == ref.surfKind) {
                filterByKind = true;
                break;
            }
        }
    }
    const bool checkIndexFirst = !hasScaleSig && validIndex &&
        (!filterByKind || inspectFaceFast(ref.transientIndex).kind == ref.surfKind);
    if (checkIndexFirst) {
        bestIdx = ref.transientIndex;
        bestScore = scoreCandidate(bestIdx);
        if (bestScore <= 0.0) return bestIdx;
    }
    for (int i = 1; i <= n; ++i) {
        if (checkIndexFirst && i == ref.transientIndex) continue;
        if (filterByKind && inspectFaceFast(i).kind != ref.surfKind) continue;
        const double score = scoreCandidate(i);
        if (score < bestScore || (score == bestScore && i < bestIdx)) {
            bestScore = score;
            bestIdx = i;
        }
    }
    return bestIdx;
}

int BrepBody::resolveEdgeRef(const TopoRef& ref) const {
    const int n = edgeCount();
    const bool validIndex = ref.transientIndex >= 1 && ref.transientIndex <= n;
    if (validIndex && ref.sourceShapeRevision != 0 && ref.sourceShapeRevision == shapeRevisionId())
        return ref.transientIndex;
    if (n <= 0) {
        return 0;
    }

    const BoundingBox3D bbox = boundingBox();
    const double diag = std::max(1.0, bbox.diagonal());
    const bool hasScaleSig =
        (ref.adjacentCount > 0) || ((ref.normalizedBBoxUVW - Vec3{0.5, 0.5, 0.5}).lengthSq() > 1e-9);

    auto scoreCandidate = [&](int i) {
        const EdgeInspectionInfo info = inspectEdge(i);
        double score = 0.0;

        if (info.kind != ref.curveKind) {
            score += 5.0;
        }

        const Vec3 candDir = (info.kind == AnalyticCurveKind::Circle || info.kind == AnalyticCurveKind::Ellipse)
                                 ? info.axisDir
                                 : info.midTangent;
        const double dirDot = std::max(
            std::abs(candDir.dot(ref.direction)),
            std::abs(info.midTangent.dot(ref.direction)));
        score += (1.0 - std::clamp(dirDot, 0.0, 1.0)) * 2.4;

        const double worldDistNorm = (info.midPt - ref.centroid).length() / diag;
        if (hasScaleSig && bbox.valid()) {
            const Vec3 candUVW = computeNormalizedBBoxUVW(info.midPt, bbox);
            const double uvwDist = (candUVW - ref.normalizedBBoxUVW).length();
            score += uvwDist * 4.8 + std::min(worldDistNorm, 1.5) * 1.5;
        } else {
            score += worldDistNorm * 6.0;
        }

        if (ref.adjacentCount > 0) {
            const int candAdj = adjacentFaceCountForEdge(i);
            const double adjDiff = static_cast<double>(std::abs(candAdj - ref.adjacentCount)) /
                                   static_cast<double>(std::max({candAdj, ref.adjacentCount, 1}));
            score += adjDiff * 0.8;
        }

        if (ref.characteristicSize > 1e-6 || info.lengthMm > 1e-6) {
            const double maxLen = std::max({info.lengthMm, ref.characteristicSize, 1e-4});
            score += (std::abs(info.lengthMm - ref.characteristicSize) / maxLen) * 0.45;
        }

        if (ref.radius > 1e-6 || info.radius > 1e-6) {
            const double maxRad = std::max({info.radius, ref.radius, 1e-4});
            score += (std::abs(info.radius - ref.radius) / maxRad) * 0.65;
        }

        if (i == ref.transientIndex) {
            score -= 0.02;
        }

        return score;
    };

    int bestIdx = 0;
    double bestScore = std::numeric_limits<double>::infinity();
    const bool checkIndexFirst = !hasScaleSig && validIndex;
    if (checkIndexFirst) {
        bestIdx = ref.transientIndex;
        bestScore = scoreCandidate(bestIdx);
        if (bestScore <= 0.0) return bestIdx;
    }
    for (int i = 1; i <= n; ++i) {
        if (checkIndexFirst && i == ref.transientIndex) continue;
        const double score = scoreCandidate(i);
        if (score < bestScore || (score == bestScore && i < bestIdx)) {
            bestScore = score;
            bestIdx = i;
        }
    }
    return bestIdx;
}

int BrepBody::resolveVertexRef(const TopoRef& ref) const {
    const int n = vertexCount();
    const bool validIndex = ref.transientIndex >= 1 && ref.transientIndex <= n;
    if (validIndex && ref.sourceShapeRevision != 0 && ref.sourceShapeRevision == shapeRevisionId())
        return ref.transientIndex;
    if (n <= 0) {
        return 0;
    }

    const BoundingBox3D bbox = boundingBox();
    const double diag = std::max(1.0, bbox.diagonal());
    const bool hasScaleSig =
        (ref.adjacentCount > 0) || ((ref.normalizedBBoxUVW - Vec3{0.5, 0.5, 0.5}).lengthSq() > 1e-9);

    auto scoreCandidate = [&](int i) {
        const Vec3 vp = vertexPoint(i);
        const double worldDistNorm = (vp - ref.centroid).length() / diag;
        double score = 0.0;

        if (hasScaleSig && bbox.valid()) {
            const Vec3 candUVW = computeNormalizedBBoxUVW(vp, bbox);
            const double uvwDist = (candUVW - ref.normalizedBBoxUVW).length();
            score += uvwDist * 4.8 + std::min(worldDistNorm, 1.5) * 1.5;
        } else {
            score += worldDistNorm * 6.0;
        }

        if (ref.adjacentCount > 0) {
            const int candAdj = ancestorCount(vertexAt(i), impl_->ancestors(TopAbs_VERTEX));
            const double adjDiff = static_cast<double>(std::abs(candAdj - ref.adjacentCount)) /
                                   static_cast<double>(std::max({candAdj, ref.adjacentCount, 1}));
            score += adjDiff * 0.6;
        }

        if (i == ref.transientIndex) {
            score -= 0.015;
        }

        return score;
    };

    int bestIdx = 0;
    double bestScore = std::numeric_limits<double>::infinity();
    const bool checkIndexFirst = !hasScaleSig && validIndex;
    if (checkIndexFirst) {
        bestIdx = ref.transientIndex;
        bestScore = scoreCandidate(bestIdx);
        if (bestScore <= 0.0) return bestIdx;
    }
    for (int i = 1; i <= n; ++i) {
        if (checkIndexFirst && i == ref.transientIndex) continue;
        const double score = scoreCandidate(i);
        if (score < bestScore || (score == bestScore && i < bestIdx)) {
            bestScore = score;
            bestIdx = i;
        }
    }
    return bestIdx;
}

BoundingBox3D BrepBody::boundingBox() const {
    BoundingBox3D bbox;
    if (isNull()) {
        return bbox;
    }

    std::lock_guard lock(*impl_->mutex);
    if (impl_->cachedBBox) return *impl_->cachedBBox;
    try {
        Bnd_Box occtBox;
        const int count = faceCount();
        if (isTriangulationOnlyMesh()) {
            BRepBndLib::Add(impl_->shape, occtBox, true);
        } else if (count > 64) {
            bool hasTriangles = false;
            TopLoc_Location loc;
            for (int i = 1; i <= count && !hasTriangles; ++i) {
                const auto& tri = BRep_Tool::Triangulation(TopoDS::Face(impl_->faces.FindKey(i)), loc);
                hasTriangles = !tri.IsNull() && tri->NbTriangles() > 0;
            }
            BRepBndLib::Add(impl_->shape, occtBox, hasTriangles);
        } else {
            BRepBndLib::AddOptimal(impl_->shape, occtBox, false, false);
        }
        if (occtBox.IsVoid()) {
            BRepBndLib::Add(impl_->shape, occtBox, true);
        }
        if (!occtBox.IsVoid()) {
            double xmin = 0.0, ymin = 0.0, zmin = 0.0;
            double xmax = 0.0, ymax = 0.0, zmax = 0.0;
            occtBox.Get(xmin, ymin, zmin, xmax, ymax, zmax);
            bbox.minPt = {xmin, ymin, zmin};
            bbox.maxPt = {xmax, ymax, zmax};
        }
    } catch (const Standard_Failure&) {
    }
    impl_->cachedBBox = bbox;
    return bbox;
}

Result<BrepBody> BrepBody::tryTransformed(const RigidTransform& xf) const {
    using TransformResult = Result<BrepBody>;
    if (isNull()) return TransformResult::failure(ErrorCode::InvalidInput, "Cannot transform an empty body");
    if (isRigidIdentity(xf)) return TransformResult::success(*this);
    const Vec3 x = xf.applyVector({1, 0, 0});
    const Vec3 y = xf.applyVector({0, 1, 0});
    const Vec3 z = xf.applyVector({0, 0, 1});
    const double determinant = x.cross(y).dot(z);
    const double scaleSq = x.lengthSq();
    const double tol = 1e-7 * scaleSq;
    // gp_Trsf orthogonalizes its input. Reject invalid matrices instead of
    // silently replacing a shear or singular placement with a different pose.
    if (!std::isfinite(xf.trans.lengthSq()) || !std::isfinite(determinant) ||
        std::abs(determinant) < 1e-15 || std::abs(y.lengthSq() - scaleSq) > tol ||
        std::abs(z.lengthSq() - scaleSq) > tol || std::abs(x.dot(y)) > tol ||
        std::abs(x.dot(z)) > tol || std::abs(y.dot(z)) > tol) {
        return TransformResult::failure(ErrorCode::InvalidInput, "Invalid body transformation");
    }
    const bool rigid = std::abs(determinant - 1.0) <= 1e-7;
    std::lock_guard lock(*impl_->mutex);
    try {
        gp_Trsf trsf = toGpTrsf(xf);
        if (rigid) trsf.SetScaleFactor(1.0);
        TopoDS_Shape result;
        try {
            BRepBuilderAPI_Transform xform(impl_->shape, trsf, !rigid, !rigid);
            if (xform.IsDone()) result = xform.Shape();
        } catch (const std::exception&) {
            if (!rigid) throw;
        }
        if (result.IsNull() && rigid) result = impl_->shape.Moved(TopLoc_Location(trsf));
        if (result.IsNull()) {
            return TransformResult::failure(ErrorCode::InvalidOutput, "Body transformation returned no shape");
        }
        BrepBody placed(result);
        if (result.IsPartner(impl_->shape)) placed.impl_->mutex = impl_->mutex;
        return TransformResult::success(std::move(placed));
    } catch (const std::exception& failure) {
        return TransformResult::failure(ErrorCode::InvalidOutput,
            *failure.what() ? failure.what() : "Body transformation failed");
    }
}

BrepBody BrepBody::transformed(const RigidTransform& xf) const {
    auto result = tryTransformed(xf);
    return result.ok() ? std::move(*result.value) : BrepBody{};
}

std::string BrepBody::toBrepString() const {
    if (isNull()) {
        return {};
    }
    std::lock_guard lock(*impl_->mutex);
    try {
        std::ostringstream oss;
        BRepTools::Write(impl_->shape, oss, false, false, TopTools_FormatVersion_CURRENT);
        return oss.str();
    } catch (const Standard_Failure&) {
        return {};
    }
}

Result<BrepBody> BrepBody::fromBrepString(const std::string& brepData) {
    if (brepData.empty()) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Empty BREP payload");
    }
    try {
        std::istringstream iss(brepData);
        TopoDS_Shape restored;
        BRep_Builder builder;
        BRepTools::Read(restored, iss, builder);
        if (restored.IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::IoError, "Failed to read TopoDS_Shape from BREP stream");
        }
        return Result<BrepBody>::success(BrepBody(restored));
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(
            ErrorCode::IoError, *e.what() ? e.what() : "OCCT BRepTools::Read failure");
    }
}

// ============================================================================
// Tessellator
// ============================================================================

namespace {

struct FaceMeshData {
    std::vector<MeshVertex> vertices;
    std::vector<std::uint32_t> indices;
    FaceTriRange range;
    std::optional<std::pair<UVBounds, FaceQuickInfo>> quick;
};

FaceMeshData extractFaceMesh(const TopoDS_Face& face, int fIdx) {
    FaceMeshData data;
    if (face.IsNull()) {
        return {};
    }

    TopLoc_Location loc;
    const occ::handle<Poly_Triangulation>& tri = BRep_Tool::Triangulation(face, loc);
    if (tri.IsNull() || !tri->HasGeometry()) {
        return {};
    }

    const bool hasLoc = !loc.IsIdentity();
    const gp_Trsf trsf = loc.Transformation();
    const bool reversed = (face.Orientation() == TopAbs_REVERSED);

    const int nbNodes = tri->NbNodes();
    const int nbTris = tri->NbTriangles();

    std::vector<Vec3> worldPts(static_cast<std::size_t>(nbNodes));
    std::vector<Vec3> nodeNormals(static_cast<std::size_t>(nbNodes), Vec3{0.0, 0.0, 0.0});
    std::vector<bool> normalResolved(static_cast<std::size_t>(nbNodes), false);

    for (int i = 1; i <= nbNodes; ++i) {
        gp_Pnt p = tri->Node(i);
        if (hasLoc) {
            p.Transform(trsf);
        }
        const Vec3 wp = toVec3(p);
        worldPts[static_cast<std::size_t>(i - 1)] = wp;
        data.range.bounds.expand(wp);
    }

    if (tri->HasUVNodes() && hasSurface(face)) {
        try {
            BRepAdaptor_Surface surf(face, false);
            BRepLProp_SLProps slprops(surf, 1, 1e-6);
            for (int i = 1; i <= nbNodes; ++i) {
                const gp_Pnt2d uv = tri->UVNode(i);
                slprops.SetParameters(uv.X(), uv.Y());
                if (slprops.IsNormalDefined()) {
                    gp_Dir n = slprops.Normal();
                    if (reversed) {
                        n.Reverse();
                    }
                    nodeNormals[static_cast<std::size_t>(i - 1)] = toVec3(n);
                    normalResolved[static_cast<std::size_t>(i - 1)] = true;
                }
            }
        } catch (const Standard_Failure&) {
        }
    } else if (tri->HasNormals()) {
        for (int i = 1; i <= nbNodes; ++i) {
            gp_Dir n = tri->Normal(i);
            if (hasLoc) {
                n.Transform(trsf);
            }
            if (reversed) {
                n.Reverse();
            }
            nodeNormals[static_cast<std::size_t>(i - 1)] = toVec3(n);
            normalResolved[static_cast<std::size_t>(i - 1)] = true;
        }
    }

    std::vector<Vec3> accumTriNormals(static_cast<std::size_t>(nbNodes), Vec3{0.0, 0.0, 0.0});
    data.indices.reserve(static_cast<std::size_t>(nbTris) * 3);

    for (int t = 1; t <= nbTris; ++t) {
        int n1 = 0, n2 = 0, n3 = 0;
        tri->Triangle(t).Get(n1, n2, n3);
        if (n1 < 1 || n1 > nbNodes || n2 < 1 || n2 > nbNodes || n3 < 1 || n3 > nbNodes) {
            continue;
        }
        if (reversed) {
            std::swap(n2, n3);
        }

        const Vec3& p1 = worldPts[static_cast<std::size_t>(n1 - 1)];
        const Vec3& p2 = worldPts[static_cast<std::size_t>(n2 - 1)];
        const Vec3& p3 = worldPts[static_cast<std::size_t>(n3 - 1)];
        const Vec3 weightedN = (p2 - p1).cross(p3 - p1);

        addTriangleArea(p1, p2, p3, 0.5 * weightedN.length(),
                        data.range.meshAreaMm2, data.range.meshCentroid);
        accumTriNormals[static_cast<std::size_t>(n1 - 1)] =
            accumTriNormals[static_cast<std::size_t>(n1 - 1)] + weightedN;
        accumTriNormals[static_cast<std::size_t>(n2 - 1)] =
            accumTriNormals[static_cast<std::size_t>(n2 - 1)] + weightedN;
        accumTriNormals[static_cast<std::size_t>(n3 - 1)] =
            accumTriNormals[static_cast<std::size_t>(n3 - 1)] + weightedN;

        data.indices.push_back(static_cast<std::uint32_t>(n1 - 1));
        data.indices.push_back(static_cast<std::uint32_t>(n2 - 1));
        data.indices.push_back(static_cast<std::uint32_t>(n3 - 1));
    }

    data.vertices.reserve(static_cast<std::size_t>(nbNodes));
    for (int i = 1; i <= nbNodes; ++i) {
        const std::size_t idx = static_cast<std::size_t>(i - 1);
        const Vec3& wp = worldPts[idx];
        const Vec3 wn = normalResolved[idx] ? nodeNormals[idx] : accumTriNormals[idx].normalized();

        MeshVertex mv;
        mv.px = static_cast<float>(wp.x);
        mv.py = static_cast<float>(wp.y);
        mv.pz = static_cast<float>(wp.z);
        mv.nx = static_cast<float>(wn.x);
        mv.ny = static_cast<float>(wn.y);
        mv.nz = static_cast<float>(wn.z);
        if (tri->HasUVNodes()) {
            const gp_Pnt2d uv = tri->UVNode(i);
            mv.u = static_cast<float>(uv.X());
            mv.v = static_cast<float>(uv.Y());
        }
        mv.scalarField = 0.0f;
        mv.faceIndex = static_cast<std::int32_t>(fIdx);
        data.vertices.push_back(mv);
    }
    if (data.range.meshAreaMm2 > 0.0)
        data.range.meshCentroid = data.range.meshCentroid / data.range.meshAreaMm2;
    data.range.indexCount = static_cast<std::uint32_t>(data.indices.size());
    return data;
}

EdgePolyline extractEdgePolyline(const TopoDS_Edge& edge, int eIdx,
                                 const ShapeAncestorsMap& edgeToFaces, double linDefl) {
    if (edge.IsNull() || BRep_Tool::Degenerated(edge)) {
        return {};
    }

    EdgePolyline poly;
    poly.edgeIndex = eIdx;
    poly.isSharpOrBoundary = true;
    poly.isSeam = false;

    TopoDS_Face firstAncestorFace;
    if (edgeToFaces.Contains(edge)) {
        const ShapeList& ancestors = edgeToFaces.FindFromKey(edge);
        ShapeList::Iterator it(ancestors);
        if (it.More()) {
            firstAncestorFace = TopoDS::Face(it.Value());
            it.Next();
        }
        if (!firstAncestorFace.IsNull() && !it.More() && BRep_Tool::IsClosed(edge, firstAncestorFace)) {
            poly.isSeam = true;
            poly.isSharpOrBoundary = false;
        } else if (it.More()) {
            const auto& f1 = firstAncestorFace;
            const auto& f2 = TopoDS::Face(it.Value());
            constexpr double smoothAngle = kPi / 180.0;
            const double smoothCosTol = std::cos(smoothAngle);
            if (BRep_Tool::HasContinuity(edge, f1, f2)) {
                poly.isSharpOrBoundary = (BRep_Tool::Continuity(edge, f1, f2) < GeomAbs_G1);
            } else {
                Vec3 n1{}, n2{};
                if (evaluateFaceNormalAtEdgeMid(edge, f1, n1) &&
                    evaluateFaceNormalAtEdgeMid(edge, f2, n2)) {
                    poly.isSharpOrBoundary = (n1.dot(n2) < smoothCosTol);
                }
            }
        }
    }

    // 1. Prefer PolygonOnTriangulation for exact vertex coincidence with face triangles
    if (!firstAncestorFace.IsNull()) {
        TopLoc_Location fLoc;
        const occ::handle<Poly_Triangulation>& fTri = BRep_Tool::Triangulation(firstAncestorFace, fLoc);
        if (!fTri.IsNull()) {
            const occ::handle<Poly_PolygonOnTriangulation>& polyOnTri =
                BRep_Tool::PolygonOnTriangulation(edge, fTri, fLoc);
            if (!polyOnTri.IsNull() && polyOnTri->NbNodes() >= 2) {
                const bool hasLoc = !fLoc.IsIdentity();
                const gp_Trsf trsf = fLoc.Transformation();
                poly.points.reserve(static_cast<std::size_t>(polyOnTri->NbNodes()));
                for (int i = 1; i <= polyOnTri->NbNodes(); ++i) {
                    const int nodeIdx = polyOnTri->Node(i);
                    if (nodeIdx >= 1 && nodeIdx <= fTri->NbNodes()) {
                        gp_Pnt p = fTri->Node(nodeIdx);
                        if (hasLoc) {
                            p.Transform(trsf);
                        }
                        const Vec3 wp = toVec3(p);
                        poly.points.push_back(wp);
                    }
                }
            }
        }
    }

    // 2. Fallback to Polygon3D
    if (poly.points.size() < 2) {
        poly.points.clear();
        TopLoc_Location pLoc;
        const occ::handle<Poly_Polygon3D>& poly3d = BRep_Tool::Polygon3D(edge, pLoc);
        if (!poly3d.IsNull() && poly3d->NbNodes() >= 2) {
            const bool hasLoc = !pLoc.IsIdentity();
            const gp_Trsf trsf = pLoc.Transformation();
            const NCollection_Array1<gp_Pnt>& nodes = poly3d->Nodes();
            poly.points.reserve(static_cast<std::size_t>(poly3d->NbNodes()));
            for (int i = nodes.Lower(); i <= nodes.Upper(); ++i) {
                gp_Pnt p = nodes.Value(i);
                if (hasLoc) {
                    p.Transform(trsf);
                }
                const Vec3 wp = toVec3(p);
                poly.points.push_back(wp);
            }
        }
    }

    // 3. Fallback to analytical curve discretization (essential for 3D curves & wires!)
    if (poly.points.size() < 2) {
        poly.points.clear();
        try {
            BRepAdaptor_Curve curve(edge);
            if (curve.GetType() == GeomAbs_Line) {
                const Vec3 p0 = toVec3(curve.Value(curve.FirstParameter()));
                const Vec3 p1 = toVec3(curve.Value(curve.LastParameter()));
                poly.points.push_back(p0);
                poly.points.push_back(p1);
            } else {
                GCPnts_QuasiUniformDeflection discretizer(curve, std::max(linDefl * 0.5, 1e-3));
                if (discretizer.IsDone() && discretizer.NbPoints() >= 2) {
                    poly.points.reserve(static_cast<std::size_t>(discretizer.NbPoints()));
                    for (int i = 1; i <= discretizer.NbPoints(); ++i) {
                        const Vec3 wp = toVec3(discretizer.Value(i));
                        poly.points.push_back(wp);
                    }
                } else {
                    const double u0 = curve.FirstParameter();
                    const double u1 = curve.LastParameter();
                    constexpr int kSamples = 32;
                    poly.points.reserve(kSamples + 1);
                    for (int i = 0; i <= kSamples; ++i) {
                        const double u = u0 + (u1 - u0) * (static_cast<double>(i) / kSamples);
                        const Vec3 wp = toVec3(curve.Value(u));
                        poly.points.push_back(wp);
                    }
                }
            }
        } catch (const Standard_Failure&) {
        }
    }

    return poly;
}

// Configure OCCT before any import can start. Its mesher and our extraction
// share this pool, whose thread count includes the calling thread.
const auto& meshPool = []() -> const occ::handle<OSD_ThreadPool>& {
    const unsigned workers = std::max(2u, std::thread::hardware_concurrency()) - 1u;
    const auto& pool = OSD_ThreadPool::DefaultPool(static_cast<int>(workers));
    OSD_Parallel::SetUseOcctThreads(true);
#ifdef _WIN32
    OSD_ThreadPool::Launcher launcher(*pool);
    std::latch ready(launcher.NbThreads());
    launcher.Perform(0, launcher.NbThreads(), [&](int threadIndex, int) {
        if (threadIndex != launcher.UpperThreadIndex())
            SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
        ready.arrive_and_wait(); // Run once on each persistent worker.
    });
#endif
    return pool;
}();

template<class Extract>
void extractInParallel(int count, int threshold, const Extract& extract) {
    auto process = [&](int i) {
        try {
            extract(i);
        } catch (const Standard_Failure&) {
            // A malformed face or edge leaves its slot empty.
        }
    };
    if (count < threshold || !meshPool->HasThreads()) {
        for (int i = 1; i <= count; ++i) process(i);
        return;
    }
    OSD_ThreadPool::Launcher launcher(*meshPool, 8);
    launcher.Perform(1, count + 1, [&](int, int i) { process(i); });
}

TessellationOptions adaptiveOptions(const BrepBody& body, TessellationOptions opts) {
    if (opts.autoAdaptiveForLargeBodies && !opts.relativeToSize &&
        std::abs(opts.linearDeflectionMm - 0.08) < 1e-6 && body.faceCount() > 250) {
        opts.linearDeflectionMm = std::clamp(body.boundingBox().diagonal() * 0.0012, 0.08, 1.2);
        opts.angularDeflectionRad = std::max(opts.angularDeflectionRad, 0.28);
    }
    return opts;
}

Vec3 positionOf(const MeshVertex& v) { return {v.px, v.py, v.pz}; }

struct BvhPrimitive {
    BoundingBox3D box;
    Vec3 centroid;
    std::size_t id;
};

// Preorder layout. A missed node jumps past its entire subtree.
class FlatBvh {
    struct Node {
        BoundingBox3D box;
        std::size_t first = 0, count = 0, end = 0;
    };
    std::vector<Node> nodes_;
    std::vector<std::size_t> ids_;

    using Iterator = std::vector<BvhPrimitive>::iterator;

    static Iterator split(Iterator first, Iterator last, const BoundingBox3D& centers, int depth) {
        const Vec3 extent = centers.size();
        const int axis = extent.x >= extent.y && extent.x >= extent.z ? 0 : (extent.y >= extent.z ? 1 : 2);
        auto coord = [axis](const Vec3& p) { return axis == 0 ? p.x : (axis == 1 ? p.y : p.z); };
        constexpr int binCount = 12;
        const double span = coord(extent);
        if (span > 1e-15 && depth < 32) {
            struct Bin { BoundingBox3D box; std::size_t count = 0; };
            std::array<Bin, binCount> bins{};
            auto binOf = [&](const BvhPrimitive& p) {
                return std::clamp(static_cast<int>((coord(p.centroid) - coord(centers.minPt)) / span * binCount),
                                  0, binCount - 1);
            };
            for (auto i = first; i != last; ++i) {
                auto& bin = bins[binOf(*i)];
                ++bin.count;
                bin.box.expand(i->box);
            }
            auto cost = [](const Bin& bin) {
                const Vec3 d = bin.box.size();
                return (d.x * d.y + d.y * d.z + d.z * d.x) * static_cast<double>(bin.count);
            };
            std::array<double, binCount> rightCost{};
            Bin suffix;
            for (int i = binCount - 1; i > 0; --i) {
                suffix.count += bins[i].count;
                suffix.box.expand(bins[i].box);
                rightCost[i] = cost(suffix);
            }
            const auto total = static_cast<std::size_t>(last - first);
            Bin prefix;
            double best = std::numeric_limits<double>::infinity();
            int cut = -1;
            for (int i = 0; i < binCount - 1; ++i) {
                prefix.count += bins[i].count;
                prefix.box.expand(bins[i].box);
                if (!prefix.count || prefix.count == total) continue;
                const double candidate = cost(prefix) + rightCost[i + 1];
                if (candidate < best) {
                    cut = i;
                    best = candidate;
                }
            }
            if (cut >= 0)
                return std::partition(first, last, [&](const BvhPrimitive& p) { return binOf(p) <= cut; });
        }
        auto mid = first + (last - first) / 2;
        std::nth_element(first, mid, last, [&](const BvhPrimitive& a, const BvhPrimitive& b) {
            return coord(a.centroid) < coord(b.centroid);
        });
        return mid;
    }

    void buildNode(Iterator first, Iterator last, int depth) {
        const auto idx = nodes_.size();
        nodes_.emplace_back();
        BoundingBox3D centers;
        for (auto i = first; i != last; ++i) {
            nodes_[idx].box.expand(i->box);
            centers.expand(i->centroid);
        }
        if (last - first <= 8) {
            nodes_[idx].first = ids_.size();
            nodes_[idx].count = static_cast<std::size_t>(last - first);
            for (auto i = first; i != last; ++i) ids_.push_back(i->id);
        } else {
            const auto mid = split(first, last, centers, depth);
            buildNode(first, mid, depth + 1);
            buildNode(mid, last, depth + 1);
        }
        nodes_[idx].end = nodes_.size();
    }

public:
    void build(std::vector<BvhPrimitive> primitives) {
        if (primitives.empty()) return;
        nodes_.reserve(primitives.size() / 2 + 1);
        ids_.reserve(primitives.size());
        buildNode(primitives.begin(), primitives.end(), 0);
    }

    template<class Visit>
    void visit(const Ray3D& ray, double pad, double rayTMin, const Visit& candidate) const {
        double entry;
        for (std::size_t i = 0; i < nodes_.size();) {
            const auto& node = nodes_[i];
            if (!rayBoxIntersect(ray.origin, ray.direction, node.box, pad, entry, rayTMin)) {
                i = node.end;
                continue;
            }
            for (std::size_t j = 0; j < node.count; ++j) candidate(ids_[node.first + j]);
            ++i;
        }
    }

    // Visit near children first and shrink the search interval after each
    // improvement. Preorder subtree end offsets also identify right children.
    template<class Bound, class Visit>
    void nearest(double limit, const Bound& lowerBound, const Visit& candidate) const {
        auto descend = [&](auto&& self, std::size_t index, double bound) -> void {
            if (!std::isfinite(bound) || bound > limit) return;
            const auto& node = nodes_[index];
            if (node.count) {
                for (std::size_t j = 0; j < node.count; ++j) candidate(ids_[node.first + j], limit);
                return;
            }
            auto left = index + 1;
            auto right = nodes_[left].end;
            double a = lowerBound(nodes_[left].box);
            double b = lowerBound(nodes_[right].box);
            if (a > b) {
                std::swap(a, b);
                std::swap(left, right);
            }
            self(self, left, a);
            self(self, right, b);
        };
        if (!nodes_.empty()) descend(descend, 0, lowerBound(nodes_.front().box));
    }
};

struct VertexPickIndex {
    std::uint64_t revision;
    std::vector<Vec3> points;
    FlatBvh tree;

    explicit VertexPickIndex(const BrepBody& body) : revision(body.shapeRevisionId()) {
        const int n = body.vertexCount();
        points.reserve(n);
        std::vector<BvhPrimitive> primitives;
        if (n >= 64) primitives.reserve(n);
        for (int i = 1; i <= n; ++i) {
            const auto p = body.vertexPoint(i);
            points.push_back(p);
            if (n >= 64) primitives.push_back({{p, p}, p, static_cast<std::size_t>(i - 1)});
        }
        tree.build(std::move(primitives));
    }
};

struct EdgePickIndex {
    BoundingBox3D box;
    FlatBvh segments;
};

} // namespace

struct RenderMeshAccel {
    FlatBvh triangles, polylines;
    std::vector<EdgePickIndex> edgeData;
    mutable std::mutex vertexMutex;
    mutable std::shared_ptr<const VertexPickIndex> vertices;
    // An empty render mesh may require tessellation on its first pick.
    // Store the geometry without a back-reference to this index.
    mutable std::unique_ptr<RenderMesh> fallback;
    mutable std::uint64_t fallbackRevision = 0;

    explicit RenderMeshAccel(const RenderMesh& mesh) {
        g_accelBuildCount.fetch_add(1, std::memory_order_relaxed);
        std::vector<BvhPrimitive> primitives;
        primitives.reserve(mesh.triangleCount());
        for (std::size_t base = 0; base + 2 < mesh.indices.size(); base += 3) {
            const auto i = mesh.indices[base], j = mesh.indices[base + 1], k = mesh.indices[base + 2];
            if (i >= mesh.vertices.size() || j >= mesh.vertices.size() || k >= mesh.vertices.size()) continue;
            const Vec3 a = positionOf(mesh.vertices[i]), b = positionOf(mesh.vertices[j]), c = positionOf(mesh.vertices[k]);
            if (!std::isfinite(a.lengthSq() + b.lengthSq() + c.lengthSq())) continue;
            BoundingBox3D bounds;
            bounds.expand(a);
            bounds.expand(b);
            bounds.expand(c);
            primitives.push_back({bounds, (a + b + c) / 3.0, base});
        }
        triangles.build(std::move(primitives));

        edgeData.resize(mesh.edges.size());
        std::vector<BvhPrimitive> edgePrimitives;
        edgePrimitives.reserve(mesh.edges.size());
        for (std::size_t i = 0; i < mesh.edges.size(); ++i) {
            const auto& points = mesh.edges[i].points;
            if (points.size() < 2) continue;
            auto& data = edgeData[i];
            for (const auto& p : points) data.box.expand(p);
            edgePrimitives.push_back({data.box, data.box.center(), i});
            if (points.size() > 32) {
                std::vector<BvhPrimitive> segments;
                segments.reserve(points.size() - 1);
                for (std::size_t j = 0; j + 1 < points.size(); ++j) {
                    BoundingBox3D bounds;
                    bounds.expand(points[j]);
                    bounds.expand(points[j + 1]);
                    segments.push_back({bounds, bounds.center(), j});
                }
                data.segments.build(std::move(segments));
            }
        }
        polylines.build(std::move(edgePrimitives));
    }

    std::shared_ptr<const VertexPickIndex> vertexIndex(const BrepBody& body) const {
        std::lock_guard lock(vertexMutex);
        if (!vertices || vertices->revision != body.shapeRevisionId())
            vertices = std::make_shared<VertexPickIndex>(body);
        return vertices;
    }
};

namespace {
std::shared_ptr<const RenderMeshAccel> meshAccel(const RenderMesh& mesh, const BrepBody* body = nullptr) {
    const bool needsFallback = mesh.empty() && body && !body->isNull();
    const auto ready = [&](const auto& accel) {
        return accel && (!needsFallback || (accel->fallback && accel->fallbackRevision == body->shapeRevisionId()));
    };
    auto accel = std::atomic_load(&mesh.accel);
    if (ready(accel)) return accel;

    // Serialize lazy construction only. Subsequent queries just load the cache.
    static std::mutex buildMutex;
    std::lock_guard lock(buildMutex);
    accel = std::atomic_load(&mesh.accel);
    if (!ready(accel)) {
        if (needsFallback) {
            auto geometry = std::make_unique<RenderMesh>(Tessellator::tessellate(*body));
            accel = std::move(geometry->accel);
            accel->fallback = std::move(geometry);
            accel->fallbackRevision = body->shapeRevisionId();
        } else {
            accel = std::make_shared<RenderMeshAccel>(mesh);
        }
        std::atomic_store(&mesh.accel, accel);
    }
    return accel;
}

struct MeshTriangle {
    const MeshVertex &a, &b, &c;
    Vec3 p0, p1, p2;

    MeshTriangle(const RenderMesh& mesh, std::size_t base)
        : a(mesh.vertices[mesh.indices[base]]), b(mesh.vertices[mesh.indices[base + 1]]),
          c(mesh.vertices[mesh.indices[base + 2]]), p0(positionOf(a)), p1(positionOf(b)), p2(positionOf(c)) {}

    void setHit(PickHit& hit, const Vec3& point, double distance, double w1, double w2) const {
        const double w0 = 1.0 - w1 - w2;
        const Vec3 normal = Vec3{a.nx, a.ny, a.nz} * w0 + Vec3{b.nx, b.ny, b.nz} * w1 +
                            Vec3{c.nx, c.ny, c.nz} * w2;
        hit.kind = SubshapeKind::Face;
        hit.subshapeIndex = a.faceIndex;
        hit.distanceAlongRay = distance;
        hit.hitPoint = point;
        hit.hitNormal = normal.lengthSq() > 1e-18 ? normal.normalized() : (p1 - p0).cross(p2 - p0).normalized();
        hit.hitUV = {w0 * a.u + w1 * b.u + w2 * c.u, w0 * a.v + w1 * b.v + w2 * c.v};
        hit.hasHitUV = true;
    }

    // Orthogonal projection inside the triangle, or the closest boundary point.
    void closest(const Vec3& point, double& bestSq, std::optional<PickHit>& result) const {
        const Vec3 u = p1 - p0, v = p2 - p0, n = u.cross(v);
        const double areaSq = n.lengthSq();
        if (areaSq <= 0.0) return;
        auto consider = [&](double w1, double w2) {
            const Vec3 candidate = p0 + u * w1 + v * w2;
            const double distanceSq = (candidate - point).lengthSq();
            if (distanceSq <= bestSq) {
                bestSq = distanceSq;
                setHit(result.emplace(), candidate, std::sqrt(distanceSq), w1, w2);
            }
        };
        const Vec3 delta = point - p0;
        const double w1 = delta.cross(v).dot(n) / areaSq;
        const double w2 = u.cross(delta).dot(n) / areaSq;
        if (w1 >= 0.0 && w2 >= 0.0 && w1 + w2 <= 1.0) {
            consider(w1, w2);
            return;
        }
        auto fraction = [&](const Vec3& origin, const Vec3& edge) {
            return std::clamp((point - origin).dot(edge) / edge.lengthSq(), 0.0, 1.0);
        };
        consider(fraction(p0, u), 0.0);
        consider(0.0, fraction(p0, v));
        const double t = fraction(p1, p2 - p1);
        consider(1.0 - t, t);
    }
};
} // namespace

std::optional<PickHit> Tessellator::nearestMeshPoint(
    const RenderMesh& mesh, const Vec3& point, double maxDistanceMm) {
    if (mesh.indices.empty() || !(maxDistanceMm >= 0.0) || !std::isfinite(point.lengthSq())) return {};
    std::optional<PickHit> result;
    auto boxDistanceSq = [&](const BoundingBox3D& box) {
        const Vec3 closest{std::clamp(point.x, box.minPt.x, box.maxPt.x),
                           std::clamp(point.y, box.minPt.y, box.maxPt.y),
                           std::clamp(point.z, box.minPt.z, box.maxPt.z)};
        return (closest - point).lengthSq();
    };
    meshAccel(mesh)->triangles.nearest(maxDistanceMm * maxDistanceMm, boxDistanceSq,
        [&](std::size_t base, double& bestSq) { MeshTriangle(mesh, base).closest(point, bestSq, result); });
    return result;
}

std::optional<PickHit> Tessellator::firstOpposingMeshHit(
    const RenderMesh& mesh, const Ray3D& ray, double minDistanceMm, double maxDistanceMm, bool invertNormals) {
    if (mesh.indices.empty() || !(maxDistanceMm > minDistanceMm) || !(ray.direction.lengthSq() > 1e-30) ||
        !std::isfinite(ray.direction.lengthSq()) || !std::isfinite(ray.origin.lengthSq())) return {};
    const Vec3 direction = ray.direction.normalized();
    std::optional<PickHit> result;
    auto boxEntry = [&](const BoundingBox3D& box) {
        double entry;
        return rayBoxIntersect(ray.origin, direction, box, 1e-6, entry, minDistanceMm)
            ? entry : std::numeric_limits<double>::infinity();
    };
    meshAccel(mesh)->triangles.nearest(maxDistanceMm, boxEntry, [&](std::size_t base, double& best) {
        const MeshTriangle tri(mesh, base);
        double t, u, v;
        if (!rayTriangleIntersect(ray.origin, direction, tri.p0, tri.p1, tri.p2, t, u, v) ||
            t <= minDistanceMm || t > best) return;
        Vec3 normal = (tri.p1 - tri.p0).cross(tri.p2 - tri.p0).normalized();
        if (invertNormals) normal = -normal;
        if (normal.dot(direction) <= 0.1) return;
        best = t;
        tri.setHit(result.emplace(), ray.origin + direction * t, t, u, v);
        result->hitNormal = normal;
    });
    return result;
}

void Tessellator::rebuildSpatialIndex(RenderMesh& mesh) {
    mesh.accel = std::make_shared<RenderMeshAccel>(mesh);
}

TessellationOptions Tessellator::recommendedOptions(const BrepBody& body) {
    return adaptiveOptions(body, {});
}

std::uint64_t RenderMesh::nextRevisionId() noexcept {
    static std::atomic<std::uint64_t> next{1};
    return next.fetch_add(1, std::memory_order_relaxed);
}

void RenderMesh::bumpRevision() noexcept {
    meshRevisionId = nextRevisionId();
    accel.reset();
    scalarValidMask.clear();
}

void RenderMesh::bumpScalarRevision() noexcept {
    scalarRevisionId = nextRevisionId();
}

std::uint64_t RenderMesh::accelBuildCount() noexcept {
    return g_accelBuildCount.load(std::memory_order_relaxed);
}

void RenderMesh::resetAccelBuildCount() noexcept {
    g_accelBuildCount.store(0, std::memory_order_relaxed);
}

namespace {
// Mixed compounds can still supply ordinary faces for meshing and section
// wires. Keep their polygon-only companions out of surface-based algorithms.
TopoDS_Shape parametricFaces(const BrepBody& body) {
    TopoDS_Compound faces;
    BRep_Builder builder;
    builder.MakeCompound(faces);
    for (int i = 1, count = body.faceCount(); i <= count; ++i) {
        const auto& face = body.faceAt(i);
        if (hasSurface(face)) builder.Add(faces, face);
    }
    return faces.NbChildren() ? TopoDS_Shape(faces) : TopoDS_Shape{};
}
} // namespace

RenderMesh Tessellator::tessellate(const BrepBody& body, const TessellationOptions& opts) {
    RenderMesh mesh;
    if (body.isNull()) {
        mesh.faceRanges.resize(1);
        mesh.meshRevisionId = RenderMesh::nextRevisionId();
        rebuildSpatialIndex(mesh);
        return mesh;
    }

    // OCCT installs triangulations on the shared TShape. Hold the body lock until the
    // extraction workers have finished reading them. Workers only read published maps.
    std::unique_lock lock(*body.impl_->mutex);
    const int nFaces = body.faceCount(), nEdges = body.edgeCount();
    (void)body.adjacentFaceCountForEdge(1);
    const auto& edgeToFaces = body.impl_->ancestors(TopAbs_EDGE);
    const auto settings = adaptiveOptions(body, opts);
    try {
        const TopoDS_Shape toMesh = body.isTriangulationOnlyMesh() ? parametricFaces(body) : body.shape();
        if (nFaces > 0 && !toMesh.IsNull()) {
            BRepMesh_IncrementalMesh mesher(toMesh, settings.linearDeflectionMm,
                settings.relativeToSize, settings.angularDeflectionRad, true);
        }
    } catch (const Standard_Failure&) {
    }

    std::vector<FaceMeshData> perFaceData(nFaces);
    extractInParallel(nFaces, 64, [&](int i) {
        const auto& face = TopoDS::Face(body.impl_->faces.FindKey(i));
        auto& data = perFaceData[i - 1];
        data = extractFaceMesh(face, i);
        if (nFaces > 250 && !body.impl_->faceQuickCache.contains(i) && hasSurface(face)) {
            const auto bounds = boundedUV(face);
            data.quick.emplace(bounds, quickFaceGeometry(face, i, bounds));
        }
    });
    std::size_t vertexCount = 0, indexCount = 0;
    for (const auto& face : perFaceData) {
        vertexCount += face.vertices.size();
        indexCount += face.indices.size();
    }
    mesh.vertices.reserve(vertexCount);
    mesh.indices.reserve(indexCount);
    mesh.faceRanges.resize(nFaces + 1);
    if (nFaces > 128) {
        body.impl_->faceInfoCache.clear();
        body.impl_->meshFaceMass.resize(nFaces + 1);
    }
    for (int i = 1; i <= nFaces; ++i) {
        auto& face = perFaceData[i - 1];
        if (face.quick) {
            body.impl_->faceBounds.emplace(i, face.quick->first);
            body.impl_->faceQuickCache.emplace(i, face.quick->second);
        }
        face.range.firstIndex = static_cast<std::uint32_t>(mesh.indices.size());
        mesh.faceRanges[i] = face.range;
        mesh.bounds.expand(face.range.bounds);
        const auto offset = static_cast<std::uint32_t>(mesh.vertices.size());
        mesh.vertices.insert(mesh.vertices.end(), face.vertices.begin(), face.vertices.end());
        for (auto index : face.indices) mesh.indices.push_back(offset + index);
        if (nFaces > 128)
            body.impl_->meshFaceMass[i] = {face.range.meshAreaMm2, face.range.meshCentroid};
    }
    perFaceData.clear();

    std::vector<EdgePolyline> perEdgeData(nEdges);
    extractInParallel(nEdges, 128, [&](int i) {
        perEdgeData[i - 1] = extractEdgePolyline(TopoDS::Edge(body.impl_->edges.FindKey(i)), i,
                                                 edgeToFaces, settings.linearDeflectionMm);
    });
    lock.unlock();
    mesh.edges.reserve(nEdges);
    for (auto& edge : perEdgeData) {
        if (edge.points.size() < 2) continue;
        for (const auto& p : edge.points) mesh.bounds.expand(p);
        mesh.edges.push_back(std::move(edge));
    }
    mesh.meshRevisionId = RenderMesh::nextRevisionId();
    rebuildSpatialIndex(mesh);
    mesh.accel->vertexIndex(body);
    return mesh;
}

std::vector<PickHit> Tessellator::pickBody(
    SafeTag objectTag,
    const std::string& objectName,
    const BrepBody& body,
    const RenderMesh& inputMesh,
    const Ray3D& worldRay,
    double worldPickRadiusMm,
    bool allowFaces,
    bool allowEdges,
    bool allowVertices,
    const std::vector<PickClipPlane>& worldClipPlanes,
    double rayTMin) {
    std::vector<PickHit> results;
    if (body.isNull() && inputMesh.empty()) {
        return results;
    }

    const Vec3 rayOrigin = worldRay.origin;
    const Vec3 rayDir = worldRay.direction.normalized();
    const double pickRad = std::max(1e-3, worldPickRadiusMm);

    const Ray3D ray{rayOrigin, rayDir};
    const auto accel = meshAccel(inputMesh, &body);
    const RenderMesh& mesh = accel->fallback ? *accel->fallback : inputMesh;
    // Test visibility before merging candidates. A clipped front triangle
    // must not hide a visible back triangle of the very same face.
    const auto visible = [&](double t, const Vec3& point) {
        if (t < rayTMin) return false;
        for (const auto& plane : worldClipPlanes) {
            if ((point - plane.origin).dot(plane.normal) > plane.tolerance) return false;
        }
        return true;
    };
    const std::string prefix = objectName.empty() ? "实体" : objectName;
    if (allowVertices && !body.isNull()) {
        const auto vertices = accel->vertexIndex(body);
        const double radius = pickRad * 1.25;
        auto testVertex = [&](std::size_t i) {
            const auto& point = vertices->points[i];
            const double t = (point - rayOrigin).dot(rayDir);
            if (!visible(t, point)) return;
            const double d2 = (point - (rayOrigin + rayDir * t)).lengthSq();
            if (d2 > radius * radius) return;
            PickHit hit;
            hit.objectTag = objectTag;
            hit.kind = SubshapeKind::Vertex;
            hit.subshapeIndex = static_cast<int>(i + 1);
            hit.distanceAlongRay = t;
            hit.screenDistancePx = std::sqrt(d2) / pickRad;
            hit.hitPoint = point;
            hit.hitNormal = -rayDir;
            hit.displayLabel = prefix + " - 顶点 #" + std::to_string(hit.subshapeIndex);
            results.push_back(std::move(hit));
        };
        if (vertices->points.size() < 64) {
            for (std::size_t i = 0; i < vertices->points.size(); ++i) testVertex(i);
        } else {
            vertices->tree.visit(ray, radius, rayTMin, testVertex);
        }
    }

    if (allowEdges) {
        std::unordered_map<int, PickHit> edgeHits;
        accel->polylines.visit(ray, pickRad, rayTMin, [&](std::size_t i) {
            const auto& ep = mesh.edges[i];
            const auto& data = accel->edgeData[i];
            double entry;
            if (!rayBoxIntersect(rayOrigin, rayDir, data.box, pickRad, entry, rayTMin)) return;
            auto testSegment = [&](std::size_t j) {
                double t, dist;
                Vec3 point;
                if (!raySegmentClosest(ray, ep.points[j], ep.points[j + 1], worldClipPlanes,
                                       rayTMin, t, point, dist) || dist > pickRad || !visible(t, point)) return;
                auto [it, inserted] = edgeHits.try_emplace(ep.edgeIndex);
                auto& hit = it->second;
                if (!inserted && dist + 0.05 * (t - hit.distanceAlongRay) >= hit.screenDistancePx * pickRad) return;
                hit.kind = SubshapeKind::Edge;
                hit.subshapeIndex = ep.edgeIndex;
                hit.objectTag = objectTag;
                hit.distanceAlongRay = t;
                hit.screenDistancePx = dist / pickRad;
                hit.hitPoint = point;
                hit.hitNormal = (ep.points[j + 1] - ep.points[j]).normalized();
            };
            if (ep.points.size() > 32) {
                data.segments.visit(ray, pickRad, rayTMin, testSegment);
            } else {
                for (std::size_t j = 0; j + 1 < ep.points.size(); ++j) testSegment(j);
            }
        });
        for (auto& [idx, hit] : edgeHits) {
            AnalyticCurveKind kind = AnalyticCurveKind::Other;
            const auto& edge = body.edgeAt(idx);
            if (!edge.IsNull() && !BRep_Tool::Degenerated(edge)) {
                std::lock_guard lock(*body.impl_->mutex);
                try {
                    kind = curveKind(BRepAdaptor_Curve(edge).GetType());
                } catch (const Standard_Failure&) {
                }
            }
            hit.displayLabel = prefix + " - " + curveKindChinese(kind) + " #" + std::to_string(idx);
            results.push_back(std::move(hit));
        }
    }

    if (allowFaces) {
        std::unordered_map<int, PickHit> faceHits;
        accel->triangles.visit(ray, 1e-4, rayTMin, [&](std::size_t base) {
            const MeshTriangle tri(mesh, base);
            if (tri.a.faceIndex <= 0) return;
            double t, w1, w2;
            if (!rayTriangleIntersect(rayOrigin, rayDir, tri.p0, tri.p1, tri.p2, t, w1, w2)) return;
            const Vec3 point = rayOrigin + rayDir * t;
            if (!visible(t, point)) return;
            auto [it, inserted] = faceHits.try_emplace(tri.a.faceIndex);
            auto& hit = it->second;
            if (!inserted && hit.distanceAlongRay <= t) return;
            hit.objectTag = objectTag;
            tri.setHit(hit, point, t, w1, w2);
        });
        for (auto& [idx, hit] : faceHits) {
            hit.displayLabel = prefix + " - " + surfaceKindChinese(body.inspectFaceFast(idx).kind) +
                               " #" + std::to_string(idx);
            results.push_back(std::move(hit));
        }
    }

    // Sort hits: front-most Vertex > Edge > Face within pick tolerance, while keeping occluded Quick Pick hits behind
    auto effectiveSortKey = [pickRad](const PickHit& h) noexcept -> double {
        double priorityBias = 0.0;
        if (h.kind == SubshapeKind::Vertex) {
            priorityBias = -pickRad * 2.2 + h.screenDistancePx * (pickRad * 0.25);
        } else if (h.kind == SubshapeKind::Edge) {
            priorityBias = -pickRad * 1.1 + h.screenDistancePx * (pickRad * 0.25);
        }
        return h.distanceAlongRay + priorityBias;
    };

    std::sort(results.begin(), results.end(), [&effectiveSortKey](const PickHit& a, const PickHit& b) {
        return effectiveSortKey(a) < effectiveSortKey(b);
    });

    return results;
}

std::vector<PickHit> Tessellator::pickBodyTransformed(
    SafeTag objectTag,
    SafeTag componentInstanceTag,
    const std::string& objectName,
    const BrepBody& body,
    const RenderMesh& mesh,
    const RigidTransform& worldXf,
    const Ray3D& worldRay,
    double worldPickRadiusMm,
    bool allowFaces,
    bool allowEdges,
    bool allowVertices,
    const std::vector<PickClipPlane>& worldClipPlanes,
    double rayTMin) {
    const RigidTransform invXf = worldXf.inverse();
    Ray3D localRay;
    localRay.origin = invXf.applyPoint(worldRay.origin);
    localRay.direction = invXf.applyVector(worldRay.direction).normalized();

    std::vector<PickClipPlane> localPlanes;
    localPlanes.reserve(worldClipPlanes.size());
    for (const auto& plane : worldClipPlanes) {
        localPlanes.push_back({invXf.applyPoint(plane.origin), invXf.applyVector(plane.normal), plane.tolerance});
    }

    std::vector<PickHit> hits = pickBody(
        objectTag,
        objectName,
        body,
        mesh,
        localRay,
        worldPickRadiusMm,
        allowFaces,
        allowEdges,
        allowVertices,
        localPlanes,
        rayTMin);

    // Rigid placement preserves the signed ray parameter, including negative
    // values accepted by an orthographic near plane behind the ray origin.
    for (PickHit& h : hits) {
        h.objectTag = objectTag;
        h.componentInstanceTag = componentInstanceTag;
        h.hitPoint = worldXf.applyPoint(h.hitPoint);
        h.hitNormal = worldXf.applyVector(h.hitNormal).normalized();
    }

    return hits;
}

Vec3 Tessellator::snapPointOnHit(
    const BrepBody& body,
    const PickHit& hit,
    PointSnapMode snapMode,
    const RigidTransform& worldXf,
    std::string* snapBadgeOut) {
    auto setBadge = [&](const char* txt) {
        if (snapBadgeOut) {
            *snapBadgeOut = txt;
        }
    };

    if (body.isNull()) {
        setBadge(hit.kind == SubshapeKind::Vertex ? "端点" : "面上点");
        return hit.hitPoint;
    }

    if (hit.kind == SubshapeKind::Vertex) {
        setBadge("端点");
        if (hit.subshapeIndex >= 1 && hit.subshapeIndex <= body.vertexCount()) {
            return worldXf.applyPoint(body.vertexPoint(hit.subshapeIndex));
        }
        return hit.hitPoint;
    }

    if (hit.kind == SubshapeKind::Edge && hit.subshapeIndex >= 1 && hit.subshapeIndex <= body.edgeCount()) {
        std::lock_guard lock(*body.impl_->mutex);
        const auto& edge = body.edgeAt(hit.subshapeIndex);
        if (BRep_Tool::Degenerated(edge)) {
            setBadge("端点");
            const auto vertex = TopExp::FirstVertex(edge);
            return vertex.IsNull() ? hit.hitPoint : worldXf.applyPoint(toVec3(BRep_Tool::Pnt(vertex)));
        }
        try {
            BRepAdaptor_Curve curve(edge);
            const double u0 = curve.FirstParameter(), u1 = curve.LastParameter();
            Vec3 wStart = worldXf.applyPoint(toVec3(curve.Value(u0)));
            Vec3 wEnd = worldXf.applyPoint(toVec3(curve.Value(u1)));
            if (edge.Orientation() == TopAbs_REVERSED) std::swap(wStart, wEnd);
            const Vec3 wMid = worldXf.applyPoint(toVec3(curve.Value(std::midpoint(u0, u1))));
            const auto kind = curve.GetType();
            const bool isCircularOrElliptic = kind == GeomAbs_Circle || kind == GeomAbs_Ellipse;
            Vec3 wCenter;
            double radius = 0.0;
            if (kind == GeomAbs_Circle) {
                const auto circle = curve.Circle();
                wCenter = worldXf.applyPoint(toVec3(circle.Location()));
                radius = circle.Radius();
            } else if (kind == GeomAbs_Ellipse) {
                const auto ellipse = curve.Ellipse();
                wCenter = worldXf.applyPoint(toVec3(ellipse.Location()));
                radius = ellipse.MajorRadius();
            }

            auto exactCurveWorldPoint = [&] {
                try {
                    double lo, hi;
                    const auto geometry = BRep_Tool::Curve(edge, lo, hi);
                    if (!geometry.IsNull()) {
                        const Vec3 localHit = worldXf.inverse().applyPoint(hit.hitPoint);
                        GeomAPI_ProjectPointOnCurve projection(toGpPnt(localHit), geometry, lo, hi);
                        if (projection.NbPoints() > 0)
                            return worldXf.applyPoint(toVec3(projection.NearestPoint()));
                    }
                } catch (const Standard_Failure&) {
                }
                return hit.hitPoint;
            };
            auto closestQuadrant = [&] {
                Vec3 best;
                double distance = std::numeric_limits<double>::infinity();
                for (int i = 0; i < 4; ++i) {
                    const Vec3 point = worldXf.applyPoint(toVec3(curve.Value(i * 0.5 * kPi)));
                    const double d = (point - hit.hitPoint).lengthSq();
                    if (d < distance) {
                        best = point;
                        distance = d;
                    }
                }
                return best;
            };
            auto endTolerance = [&](double maximum) {
                double length = (wMid - wStart).length() + (wEnd - wMid).length();
                if (kind == GeomAbs_Circle) length = radius * std::abs(u1 - u0);
                else if (kind != GeomAbs_Line && length * 0.18 < maximum)
                    length = GCPnts_AbscissaPoint::Length(curve, u0, u1);
                return std::clamp(length * 0.18, 0.8, maximum);
            };

            switch (snapMode) {
                case PointSnapMode::Endpoint: {
                    setBadge("端点");
                    return ((hit.hitPoint - wStart).lengthSq() <= (hit.hitPoint - wEnd).lengthSq()) ? wStart : wEnd;
                }
                case PointSnapMode::Midpoint: {
                    setBadge("中点");
                    return wMid;
                }
                case PointSnapMode::ArcCenter: {
                    if (isCircularOrElliptic) {
                        setBadge("圆心");
                        return wCenter;
                    }
                    setBadge("中点");
                    return wMid;
                }
                case PointSnapMode::Quadrant: {
                    if (isCircularOrElliptic) {
                        setBadge("象限点");
                        return closestQuadrant();
                    }
                    setBadge("端点");
                    return ((hit.hitPoint - wStart).lengthSq() <= (hit.hitPoint - wEnd).lengthSq()) ? wStart : wEnd;
                }
                case PointSnapMode::FacePoint: {
                    setBadge("面上点");
                    return exactCurveWorldPoint();
                }
                case PointSnapMode::AutoInfer:
                case PointSnapMode::Intersection: {
                    if (isCircularOrElliptic) {
                        const double centerTol = std::clamp(radius * 0.45, 1.5, 8.0);
                        if ((hit.hitPoint - wCenter).length() <= centerTol) {
                            setBadge("圆心");
                            return wCenter;
                        }
                        if (!BRep_Tool::IsClosed(edge) && (wStart - wEnd).lengthSq() >= 1e-12) {
                            const double endTol = endTolerance(5.0);
                            const double dS = (hit.hitPoint - wStart).length();
                            const double dE = (hit.hitPoint - wEnd).length();
                            if (std::min(dS, dE) <= endTol) {
                                setBadge("端点");
                                return (dS <= dE) ? wStart : wEnd;
                            }
                            if ((hit.hitPoint - wMid).length() <= endTol) {
                                setBadge("中点");
                                return wMid;
                            }
                        } else {
                            const Vec3 qPt = closestQuadrant();
                            const double quadTol = std::clamp(radius * 0.22, 0.8, 4.5);
                            if ((hit.hitPoint - qPt).length() <= quadTol) {
                                setBadge("象限点");
                                return qPt;
                            }
                        }
                    } else {
                        const double tol = endTolerance(5.5);
                        const double dS = (hit.hitPoint - wStart).length();
                        const double dE = (hit.hitPoint - wEnd).length();
                        if (std::min(dS, dE) <= tol) {
                            setBadge("端点");
                            return (dS <= dE) ? wStart : wEnd;
                        }
                        if ((hit.hitPoint - wMid).length() <= tol) {
                            setBadge("中点");
                            return wMid;
                        }
                    }
                    setBadge("面上点");
                    return exactCurveWorldPoint();
                }
            }
        } catch (const Standard_Failure&) {
            setBadge("面上点");
            return hit.hitPoint;
        }
    }

    if (hit.kind == SubshapeKind::Face && hit.subshapeIndex >= 1 && hit.subshapeIndex <= body.faceCount()) {
        if (snapMode == PointSnapMode::ArcCenter) {
            const auto fi = body.inspectFaceFast(hit.subshapeIndex);
            if (fi.kind == AnalyticSurfaceKind::Sphere || fi.kind == AnalyticSurfaceKind::Torus) {
                setBadge("圆心");
                return worldXf.applyPoint(fi.localFrame.origin);
            }
            if (fi.kind == AnalyticSurfaceKind::Cylinder || fi.kind == AnalyticSurfaceKind::Cone) {
                const Vec3 localHit = worldXf.inverse().applyPoint(hit.hitPoint);
                const Vec3 axOrigin = fi.localFrame.origin;
                const Vec3 axDir = fi.localFrame.zAxis.normalized();
                const Vec3 projOnAxis = axOrigin + axDir * (localHit - axOrigin).dot(axDir);
                setBadge("圆心");
                return worldXf.applyPoint(projOnAxis);
            }
        }

        const Vec3 localHit = worldXf.inverse().applyPoint(hit.hitPoint);
        const auto sample = body.sampleFaceAtPoint(hit.subshapeIndex, localHit,
            hit.hasHitUV ? std::optional<Vec2>(hit.hitUV) : std::nullopt);
        setBadge("面上点");
        if (sample.valid && (snapMode == PointSnapMode::FacePoint || (sample.pointOnFace - localHit).lengthSq() < 0.25))
            return worldXf.applyPoint(sample.pointOnFace);
        return hit.hitPoint;
    }

    setBadge("面上点");
    return hit.hitPoint;
}

RenderMesh Tessellator::computeSectionCapMesh(
    const BrepBody& body,
    const CoordinateSystem& clipPlane,
    const RigidTransform& worldXf) {
    RenderMesh capMesh;
    if (body.isNull()) {
        return capMesh;
    }

    try {
        const BoundingBox3D bbox = body.boundingBox();
        if (!bbox.valid()) return capMesh;
        const CoordinateSystem planeCs = buildOrthonormalFrame(
            clipPlane.origin, clipPlane.zAxis, clipPlane.xAxis);
        const Vec3 n = planeCs.zAxis;

        // Project the local box onto the inverse-transformed normal. No
        // transformed shape or world-space bounds are needed for rejected bodies.
        const auto inverse = worldXf.inverse();
        const Vec3 localNormal = inverse.applyVector(n);
        const Vec3 half = bbox.size() * 0.5;
        const double radius = half.x * std::abs(localNormal.x) +
                              half.y * std::abs(localNormal.y) +
                              half.z * std::abs(localNormal.z);
        const double offset = (bbox.center() - inverse.applyPoint(planeCs.origin)).dot(localNormal);
        if (std::abs(offset) > radius + 1e-4) return capMesh;

        const BrepBody placed = body.isTriangulationOnlyMesh()
            ? BrepBody(parametricFaces(body)).transformed(worldXf) : body.transformed(worldXf);
        if (placed.isNull()) return capMesh;
        const double halfSpan = std::max(200.0, bbox.diagonal() * 3.0);
        const Vec2 centerUV = planeCs.projectToUV(worldXf.applyPoint(bbox.center()));

        std::vector<TopoDS_Face> capFaces;

        // 1. Primary path for solid bodies: intersect with half-space box along -clipPlane.zAxis (kept side)
        if (placed.solidCount() > 0) {
            try {
                const Vec3 boxCorner = planeCs.toWorld(
                    {centerUV.x - halfSpan, centerUV.y - halfSpan},
                    -halfSpan);
                const gp_Ax2 boxAx(
                    toGpPnt(boxCorner),
                    gp_Dir(n.x, n.y, n.z),
                    gp_Dir(planeCs.xAxis.x, planeCs.xAxis.y, planeCs.xAxis.z));
                BRepPrimAPI_MakeBox mkHalfBox(boxAx, 2.0 * halfSpan, 2.0 * halfSpan, halfSpan);
                mkHalfBox.Build();

                if (mkHalfBox.IsDone()) {
                    ShapeList args, tools;
                    args.Append(placed.shape());
                    tools.Append(mkHalfBox.Shape());

                    BRepAlgoAPI_Common commonOp;
                    commonOp.SetArguments(args);
                    commonOp.SetTools(tools);
                    commonOp.SetRunParallel(true);
                    commonOp.SetNonDestructive(true);
                    commonOp.SetFuzzyValue(1e-5);
                    commonOp.Build();

                    if (commonOp.IsDone() && !commonOp.Shape().IsNull()) {
                        ShapeIndexedMap facesMap;
                        TopExp::MapShapes(commonOp.Shape(), TopAbs_FACE, facesMap);
                        for (int i = 1; i <= facesMap.Extent(); ++i) {
                            const TopoDS_Face& f = TopoDS::Face(facesMap.FindKey(i));
                            BRepAdaptor_Surface surf(f, false);
                            if (surf.GetType() != GeomAbs_Plane) {
                                continue;
                            }
                            const Vec3 fn = toVec3(surf.Plane().Axis().Direction());
                            if (std::abs(fn.dot(n)) < 0.999) {
                                continue;
                            }
                            GProp_GProps sProps;
                            BRepGProp::SurfaceProperties(f, sProps);
                            if (sProps.Mass() <= 1e-5) {
                                continue;
                            }
                            const Vec3 fc = toVec3(sProps.CentreOfMass());
                            if (std::abs((fc - planeCs.origin).dot(n)) <= 1e-2) {
                                capFaces.push_back(f);
                            }
                        }
                    }
                }
            } catch (const Standard_Failure&) {
            }
        }

        // 2. Fallback path: BRepAlgoAPI_Section wires -> outer/inner hole loop planar face builder
        if (capFaces.empty()) {
            try {
                const gp_Pln secPln(gp_Ax3(
                    toGpPnt(planeCs.origin),
                    gp_Dir(n.x, n.y, n.z),
                    gp_Dir(planeCs.xAxis.x, planeCs.xAxis.y, planeCs.xAxis.z)));
                BRepBuilderAPI_MakeFace planeMaker(
                    secPln,
                    centerUV.x - halfSpan,
                    centerUV.x + halfSpan,
                    centerUV.y - halfSpan,
                    centerUV.y + halfSpan);
                if (planeMaker.IsDone()) {
                    BRepAlgoAPI_Section secOp(placed.shape(), planeMaker.Face(), false);
                    secOp.ComputePCurveOn2(true);
                    secOp.Approximation(true);
                    secOp.Build();
                    if (secOp.IsDone() && !secOp.Shape().IsNull()) {
                        occ::handle<NCollection_HSequence<TopoDS_Shape>> edges =
                            new NCollection_HSequence<TopoDS_Shape>();
                        for (TopExp_Explorer exp(secOp.Shape(), TopAbs_EDGE); exp.More(); exp.Next()) {
                            const TopoDS_Edge& e = TopoDS::Edge(exp.Current());
                            if (!e.IsNull() && !BRep_Tool::Degenerated(e)) {
                                edges->Append(e);
                            }
                        }
                        if (!edges->IsEmpty()) {
                            occ::handle<NCollection_HSequence<TopoDS_Shape>> wires =
                                ShapeAnalysis_FreeBounds::ConnectEdgesToWires(edges, 1e-3, false);
                            struct WireLoop {
                                TopoDS_Wire posWire;
                                TopoDS_Face singleFace;
                                double area = 0.0;
                                gp_Pnt samplePt;
                            };
                            std::vector<WireLoop> loops;
                            if (!wires.IsNull()) {
                                for (int wIdx = 1; wIdx <= wires->Length(); ++wIdx) {
                                    const TopoDS_Wire w = TopoDS::Wire(wires->Value(wIdx));
                                    if (w.IsNull() || !BRep_Tool::IsClosed(w)) {
                                        continue;
                                    }
                                    BRepBuilderAPI_MakeFace mf(secPln, w, true);
                                    if (!mf.IsDone()) continue;
                                    ShapeFix_Face sff(mf.Face());
                                    sff.Perform();
                                    const TopoDS_Face fixedF = sff.Face();
                                    if (fixedF.IsNull()) continue;
                                    GProp_GProps pr;
                                    BRepGProp::SurfaceProperties(fixedF, pr);
                                    const double area = std::abs(pr.Mass());
                                    if (area <= 1e-5) continue;

                                    gp_Pnt sample = toGpPnt(planeCs.origin);
                                    TopExp_Explorer eExp(fixedF, TopAbs_EDGE);
                                    if (eExp.More()) {
                                        BRepAdaptor_Curve ec(TopoDS::Edge(eExp.Current()));
                                        sample = ec.Value(0.5 * (ec.FirstParameter() + ec.LastParameter()));
                                    }
                                    TopoDS_Wire outerW = BRepTools::OuterWire(fixedF);
                                    if (outerW.IsNull()) outerW = w;
                                    loops.push_back({outerW, fixedF, area, sample});
                                }
                            }
                            std::sort(loops.begin(), loops.end(), [](const WireLoop& a, const WireLoop& b) {
                                return a.area > b.area;
                            });
                            const std::size_t nL = loops.size();
                            std::vector<int> depth(nL, 0);
                            std::vector<int> parent(nL, -1);
                            for (std::size_t j = 0; j < nL; ++j) {
                                for (std::size_t i = 0; i < j; ++i) {
                                    BRepClass_FaceClassifier cls(loops[i].singleFace, loops[j].samplePt, 1e-4);
                                    if (cls.State() == TopAbs_IN) {
                                        depth[j] += 1;
                                        parent[j] = static_cast<int>(i);
                                    }
                                }
                            }
                            for (std::size_t i = 0; i < nL; ++i) {
                                if (depth[i] % 2 != 0) continue;
                                BRepBuilderAPI_MakeFace mf(secPln, loops[i].posWire, true);
                                if (!mf.IsDone()) continue;
                                for (std::size_t h = i + 1; h < nL; ++h) {
                                    if (parent[h] == static_cast<int>(i) && depth[h] == depth[i] + 1) {
                                        mf.Add(TopoDS::Wire(loops[h].posWire.Reversed()));
                                    }
                                }
                                if (mf.IsDone()) {
                                    ShapeFix_Face fixer(mf.Face());
                                    fixer.FixWireMode() = 1;
                                    fixer.FixOrientationMode() = 1;
                                    fixer.Perform();
                                    for (TopExp_Explorer fExp(fixer.Result(), TopAbs_FACE); fExp.More(); fExp.Next()) {
                                        capFaces.push_back(TopoDS::Face(fExp.Current()));
                                    }
                                }
                            }
                        }
                    }
                }
            } catch (const Standard_Failure&) {
            }
        }

        if (capFaces.empty()) {
            return capMesh;
        }

        TopoDS_Compound capCompound;
        BRep_Builder builder;
        builder.MakeCompound(capCompound);
        for (const TopoDS_Face& cf : capFaces) {
            builder.Add(capCompound, cf);
        }

        const BrepBody capBody(capCompound);
        TessellationOptions opts;
        opts.linearDeflectionMm = std::clamp(bbox.diagonal() * 0.001, 0.02, 0.12);
        opts.angularDeflectionRad = 0.15;
        capMesh = tessellate(capBody, opts);

        // Orient cap vertex normals and triangle winding consistently toward -clipPlane.zAxis (viewer side)
        const Vec3 viewerNormal = -n;
        for (MeshVertex& mv : capMesh.vertices) {
            mv.nx = static_cast<float>(viewerNormal.x);
            mv.ny = static_cast<float>(viewerNormal.y);
            mv.nz = static_cast<float>(viewerNormal.z);
        }
        for (std::size_t base = 0; base + 2 < capMesh.indices.size(); base += 3) {
            const MeshVertex& a = capMesh.vertices[capMesh.indices[base]];
            const MeshVertex& b = capMesh.vertices[capMesh.indices[base + 1]];
            const MeshVertex& c = capMesh.vertices[capMesh.indices[base + 2]];
            const Vec3 pA{a.px, a.py, a.pz};
            const Vec3 pB{b.px, b.py, b.pz};
            const Vec3 pC{c.px, c.py, c.pz};
            if ((pB - pA).cross(pC - pA).dot(viewerNormal) < 0.0) {
                std::swap(capMesh.indices[base + 1], capMesh.indices[base + 2]);
            }
        }

        // Mark all boundary contour edges as sharp/boundary and build 2D UV segments for 45-degree hatching
        std::vector<std::pair<Vec2, Vec2>> boundarySegsUV;
        double uMin = 1e30, uMax = -1e30, vMin = 1e30, vMax = -1e30;

        for (EdgePolyline& ep : capMesh.edges) {
            ep.isSharpOrBoundary = true;
            ep.isSeam = false;
            for (std::size_t i = 0; i + 1 < ep.points.size(); ++i) {
                const Vec2 aUV = planeCs.projectToUV(ep.points[i]);
                const Vec2 bUV = planeCs.projectToUV(ep.points[i + 1]);
                if ((bUV - aUV).lengthSq() > 1e-12) {
                    boundarySegsUV.emplace_back(aUV, bUV);
                    uMin = std::min({uMin, aUV.x, bUV.x});
                    uMax = std::max({uMax, aUV.x, bUV.x});
                    vMin = std::min({vMin, aUV.y, bUV.y});
                    vMax = std::max({vMax, aUV.y, bUV.y});
                }
            }
        }

        // Generate 45-degree planar hatch polylines clipped cleanly against outer & inner hole loops
        if (!boundarySegsUV.empty() && uMin <= uMax && vMin <= vMax) {
            constexpr double kInvSqrt2 = 0.7071067811865475244;
            const Vec2 uHat{kInvSqrt2, kInvSqrt2};   // +45 deg hatch direction
            const Vec2 vHat{-kInvSqrt2, kInvSqrt2};  // +135 deg scanline normal

            double sMin = 1e30;
            double sMax = -1e30;
            for (const auto& [a, b] : boundarySegsUV) {
                const double sa = vHat.dot(a);
                const double sb = vHat.dot(b);
                sMin = std::min({sMin, sa, sb});
                sMax = std::max({sMax, sa, sb});
            }

            const double capDiagUV = std::hypot(uMax - uMin, vMax - vMin);
            const double hatchPitch = std::clamp(capDiagUV / 26.0, 1.5, 8.0);
            const double firstS = std::ceil(sMin / hatchPitch) * hatchPitch;

            std::vector<double> tIntersections;
            for (double s = firstS; s <= sMax - 1e-6; s += hatchPitch) {
                tIntersections.clear();
                for (const auto& [a, b] : boundarySegsUV) {
                    const double da = vHat.dot(a) - s;
                    const double db = vHat.dot(b) - s;
                    // Half-open scanline rule prevents double-counting shared polygon vertices
                    if ((da < 0.0 && db >= 0.0) || (db < 0.0 && da >= 0.0)) {
                        const double denom = da - db;
                        if (std::abs(denom) > 1e-15) {
                            const double alpha = da / denom;
                            const Vec2 hitUV = a + (b - a) * alpha;
                            tIntersections.push_back(uHat.dot(hitUV));
                        }
                    }
                }

                if (tIntersections.size() < 2) {
                    continue;
                }
                std::sort(tIntersections.begin(), tIntersections.end());

                for (std::size_t k = 0; k + 1 < tIntersections.size(); k += 2) {
                    const double t0 = tIntersections[k];
                    const double t1 = tIntersections[k + 1];
                    if (t1 - t0 <= 1e-2) {
                        continue;
                    }
                    const Vec2 uv0 = vHat * s + uHat * t0;
                    const Vec2 uv1 = vHat * s + uHat * t1;
                    EdgePolyline hatchLine;
                    hatchLine.edgeIndex = 0;
                    hatchLine.isSharpOrBoundary = false;
                    hatchLine.isSeam = false;
                    hatchLine.points = {
                        planeCs.toWorld(uv0),
                        planeCs.toWorld(uv1),
                    };
                    capMesh.edges.push_back(std::move(hatchLine));
                }
            }
        }
    } catch (const Standard_Failure&) {
        return RenderMesh{};
    } catch (const std::exception&) {
        return RenderMesh{};
    }

    capMesh.bumpRevision();
    rebuildSpatialIndex(capMesh);
    return capMesh;
}

} // namespace ugnx
