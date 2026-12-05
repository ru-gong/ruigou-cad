#include "ugnx/kernel/brep_body.h"
#include "ugnx/kernel/tessellator.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_Copy.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepGProp.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_Curve.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GeomAbs_Shape.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <Geom_Surface.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_List.hxx>
#include <Poly_Polygon3D.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangle.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_FormatVersion.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>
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
#include <cmath>
#include <numbers>
#include <queue>
#include <sstream>
#include <unordered_map>

namespace ugnx {

namespace {

using ShapeIndexedMap = NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher>;
using ShapeList = NCollection_List<TopoDS_Shape>;
using ShapeAncestorsMap = NCollection_IndexedDataMap<TopoDS_Shape, ShapeList, TopTools_ShapeMapHasher>;

constexpr double kPi = std::numbers::pi;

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

bool evaluateFaceNormalAtEdgeMid(const TopoDS_Edge& edge, const TopoDS_Face& face, Vec3& outNormal) {
    try {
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

bool rayBoxIntersect(const Vec3& rayOrigin, const Vec3& rayDir, const BoundingBox3D& box, double pad, double& tMinOut) {
    if (!box.valid()) {
        return false;
    }
    const Vec3 bMin{box.minPt.x - pad, box.minPt.y - pad, box.minPt.z - pad};
    const Vec3 bMax{box.maxPt.x + pad, box.maxPt.y + pad, box.maxPt.z + pad};

    double tmin = -1e30;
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

    if (tmax < 0.0) {
        return false;
    }
    tMinOut = std::max(0.0, tmin);
    return true;
}

bool rayTriangleIntersect(
    const Vec3& rayOrigin,
    const Vec3& rayDir,
    const Vec3& v0,
    const Vec3& v1,
    const Vec3& v2,
    double& outT,
    Vec3& outHitNormal) {
    constexpr double kEps = 1e-9;
    const Vec3 e1 = v1 - v0;
    const Vec3 e2 = v2 - v0;
    const Vec3 pvec = rayDir.cross(e2);
    const double det = e1.dot(pvec);
    if (std::abs(det) < kEps) {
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

    const double t = e2.dot(qvec) * invDet;
    if (t < 1e-7) {
        return false;
    }

    outT = t;
    Vec3 n = e1.cross(e2).normalized();
    if (n.dot(rayDir) > 0.0) {
        // Preserve outward geometric normal when oriented, or face viewer for back-faces
    }
    outHitNormal = n;
    return true;
}

// Closest distance between infinite ray R(t) = rayOrigin + t * rayDir (t >= 0) and segment S(s) = p0 + s*(p1 - p0), s in [0,1]
void raySegmentClosest(
    const Vec3& rayOrigin,
    const Vec3& rayDir,
    const Vec3& p0,
    const Vec3& p1,
    double& outRayT,
    Vec3& outSegPt,
    double& outDist) {
    const Vec3 u = rayDir;
    const Vec3 v = p1 - p0;
    const Vec3 w = rayOrigin - p0;

    const double a = u.dot(u); // ~1.0
    const double b = u.dot(v);
    const double c = v.dot(v);
    const double d = u.dot(w);
    const double e = v.dot(w);

    double tN = 0.0;
    double tD = 1.0;
    double sN = 0.0;
    double sD = 1.0;

    const double denom = a * c - b * b;
    if (c < 1e-16) {
        // Degenerate segment (single point p0)
        outSegPt = p0;
        outRayT = std::max(0.0, (p0 - rayOrigin).dot(u));
        const Vec3 rayPt = rayOrigin + u * outRayT;
        outDist = (outSegPt - rayPt).length();
        return;
    }

    if (denom < 1e-14) {
        // Ray and segment are parallel
        sN = 0.0;
        sD = 1.0;
        tN = -d;
        tD = a;
    } else {
        tN = (b * e - c * d);
        sN = (a * e - b * d);
        tD = denom;
        sD = denom;

        if (sN < 0.0) {
            sN = 0.0;
            tN = -d;
            tD = a;
        } else if (sN > sD) {
            sN = sD;
            tN = -d + b;
            tD = a;
        }
    }

    if (tN < 0.0) {
        tN = 0.0;
        if (e < 0.0) {
            sN = 0.0;
        } else if (e > c) {
            sN = sD;
        } else {
            sN = e;
            sD = c;
        }
    }

    const double t = (std::abs(tN) < 1e-16) ? 0.0 : (tN / tD);
    const double s = (std::abs(sN) < 1e-16) ? 0.0 : (sN / sD);

    outRayT = std::max(0.0, t);
    const double sClamped = std::clamp(s, 0.0, 1.0);
    outSegPt = p0 + v * sClamped;
    const Vec3 rayPt = rayOrigin + u * outRayT;
    outDist = (outSegPt - rayPt).length();
}

const char* surfaceKindChinese(AnalyticSurfaceKind k) noexcept {
    switch (k) {
        case AnalyticSurfaceKind::Plane: return "平面";
        case AnalyticSurfaceKind::Cylinder: return "圆柱面";
        case AnalyticSurfaceKind::Cone: return "圆锥面";
        case AnalyticSurfaceKind::Sphere: return "球面";
        case AnalyticSurfaceKind::Torus: return "圆环面";
        case AnalyticSurfaceKind::BSpline: return "自由曲面";
        case AnalyticSurfaceKind::Revolution: return "回转面";
        case AnalyticSurfaceKind::Extrusion: return "拉伸面";
        case AnalyticSurfaceKind::Other: return "曲面";
    }
    return "曲面";
}

const char* curveKindChinese(AnalyticCurveKind k) noexcept {
    switch (k) {
        case AnalyticCurveKind::Line: return "直线边";
        case AnalyticCurveKind::Circle: return "圆弧边";
        case AnalyticCurveKind::Ellipse: return "椭圆边";
        case AnalyticCurveKind::BSpline: return "样条边";
        case AnalyticCurveKind::Bezier: return "贝塞尔边";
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

    void invalidateCaches() const noexcept {
        faces.Clear();
        edges.Clear();
        vertices.Clear();
        facesBuilt = false;
        edgesBuilt = false;
        verticesBuilt = false;
    }

    void ensureFaces() const {
        if (!facesBuilt) {
            faces.Clear();
            if (!shape.IsNull()) {
                TopExp::MapShapes(shape, TopAbs_FACE, faces);
            }
            facesBuilt = true;
        }
    }

    void ensureEdges() const {
        if (!edgesBuilt) {
            edges.Clear();
            if (!shape.IsNull()) {
                TopExp::MapShapes(shape, TopAbs_EDGE, edges);
            }
            edgesBuilt = true;
        }
    }

    void ensureVertices() const {
        if (!verticesBuilt) {
            vertices.Clear();
            if (!shape.IsNull()) {
                TopExp::MapShapes(shape, TopAbs_VERTEX, vertices);
            }
            verticesBuilt = true;
        }
    }
};

BrepBody::BrepBody() : impl_(std::make_unique<Impl>()) {}

BrepBody::BrepBody(const TopoDS_Shape& shape) : impl_(std::make_unique<Impl>()) {
    impl_->shape = shape;
}

BrepBody::BrepBody(const BrepBody& other) : impl_(std::make_unique<Impl>()) {
    if (other.impl_) {
        impl_->shape = other.impl_->shape;
    }
}

BrepBody::BrepBody(BrepBody&& other) noexcept = default;

BrepBody& BrepBody::operator=(const BrepBody& other) {
    if (this != &other) {
        if (!impl_) {
            impl_ = std::make_unique<Impl>();
        }
        impl_->shape = other.impl_ ? other.impl_->shape : TopoDS_Shape();
        impl_->invalidateCaches();
    }
    return *this;
}

BrepBody& BrepBody::operator=(BrepBody&& other) noexcept = default;

BrepBody::~BrepBody() = default;

bool BrepBody::isNull() const noexcept {
    return !impl_ || impl_->shape.IsNull();
}

bool BrepBody::isValidSolid() const {
    if (isNull() || solidCount() <= 0) {
        return false;
    }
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

const TopoDS_Shape& BrepBody::shape() const {
    static const TopoDS_Shape kNullShape;
    return impl_ ? impl_->shape : kNullShape;
}

void BrepBody::setShape(const TopoDS_Shape& shape) {
    if (!impl_) {
        impl_ = std::make_unique<Impl>();
    }
    impl_->shape = shape;
    impl_->invalidateCaches();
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

FaceInspectionInfo BrepBody::inspectFace(int oneBasedIndex) const {
    FaceInspectionInfo info;
    info.faceIndex = oneBasedIndex;

    const TopoDS_Face& face = faceAt(oneBasedIndex);
    if (face.IsNull()) {
        return info;
    }

    try {
        GProp_GProps sprops;
        BRepGProp::SurfaceProperties(face, sprops);
        info.areaMm2 = std::max(0.0, sprops.Mass());
        info.centroid = toVec3(sprops.CentreOfMass());

        BRepAdaptor_Surface surf(face, true);
        const bool reversed = (face.Orientation() == TopAbs_REVERSED);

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

        // Compute outward surface normal at UV closest to centroid (fallback to UV bounds midpoint)
        double uMid = 0.5 * (surf.FirstUParameter() + surf.LastUParameter());
        double vMid = 0.5 * (surf.FirstVParameter() + surf.LastVParameter());
        double uMin = 0.0, uMax = 0.0, vMin = 0.0, vMax = 0.0;
        BRepTools::UVBounds(face, uMin, uMax, vMin, vMax);
        if (std::isfinite(uMin) && std::isfinite(uMax) && std::isfinite(vMin) && std::isfinite(vMax)) {
            uMid = 0.5 * (uMin + uMax);
            vMid = 0.5 * (vMin + vMax);
        }

        occ::handle<Geom_Surface> geomSurf = BRep_Tool::Surface(face);
        if (!geomSurf.IsNull() && surf.GetType() != GeomAbs_Plane) {
            try {
                GeomAPI_ProjectPointOnSurf proj(toGpPnt(info.centroid), geomSurf);
                if (proj.IsDone() && proj.NbPoints() > 0) {
                    proj.LowerDistanceParameters(uMid, vMid);
                }
            } catch (const Standard_Failure&) {
            }
        }

        BRepLProp_SLProps slprops(surf, uMid, vMid, 1, 1e-6);
        if (slprops.IsNormalDefined()) {
            gp_Dir n = slprops.Normal();
            if (reversed) {
                n.Reverse();
            }
            info.outwardNormal = toVec3(n);
        }

        if (surf.GetType() == GeomAbs_Plane) {
            const gp_Pln pln = surf.Plane();
            gp_Dir n = pln.Axis().Direction();
            if (reversed) {
                n.Reverse();
            }
            info.outwardNormal = toVec3(n);
            info.localFrame = buildOrthonormalFrame(
                info.centroid,
                info.outwardNormal,
                toVec3(pln.XAxis().Direction()));
        } else if (surf.GetType() == GeomAbs_Cylinder) {
            const gp_Cylinder cyl = surf.Cylinder();
            info.radius = cyl.Radius();
            const Vec3 axOrigin = toVec3(cyl.Location());
            const Vec3 axDir = toVec3(cyl.Axis().Direction());
            const Vec3 projOnAxis = axOrigin + axDir * (info.centroid - axOrigin).dot(axDir);
            info.localFrame = buildOrthonormalFrame(
                projOnAxis,
                axDir,
                toVec3(cyl.XAxis().Direction()));
        } else if (surf.GetType() == GeomAbs_Cone) {
            const gp_Cone cone = surf.Cone();
            info.semiAngleRad = std::abs(cone.SemiAngle());
            const Vec3 axOrigin = toVec3(cone.Location());
            const Vec3 axDir = toVec3(cone.Axis().Direction());
            const Vec3 projOnAxis = axOrigin + axDir * (info.centroid - axOrigin).dot(axDir);
            const double radialAtCentroid = (info.centroid - projOnAxis).length();
            info.radius = (cone.RefRadius() > 1e-9) ? cone.RefRadius() : radialAtCentroid;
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
            info.localFrame = buildOrthonormalFrame(info.centroid, info.outwardNormal, {1.0, 0.0, 0.0});
        }
    } catch (const Standard_Failure&) {
    }

    return info;
}

EdgeInspectionInfo BrepBody::inspectEdge(int oneBasedIndex) const {
    EdgeInspectionInfo info;
    info.edgeIndex = oneBasedIndex;

    const TopoDS_Edge& edge = edgeAt(oneBasedIndex);
    if (edge.IsNull() || BRep_Tool::Degenerated(edge)) {
        return info;
    }

    try {
        GProp_GProps lprops;
        BRepGProp::LinearProperties(edge, lprops);
        info.lengthMm = std::max(0.0, lprops.Mass());

        BRepAdaptor_Curve curve(edge);
        switch (curve.GetType()) {
            case GeomAbs_Line: info.kind = AnalyticCurveKind::Line; break;
            case GeomAbs_Circle: info.kind = AnalyticCurveKind::Circle; break;
            case GeomAbs_Ellipse: info.kind = AnalyticCurveKind::Ellipse; break;
            case GeomAbs_BSplineCurve: info.kind = AnalyticCurveKind::BSpline; break;
            case GeomAbs_BezierCurve: info.kind = AnalyticCurveKind::Bezier; break;
            default: info.kind = AnalyticCurveKind::Other; break;
        }

        const double uFirst = curve.FirstParameter();
        const double uLast = curve.LastParameter();
        const double uMid = 0.5 * (uFirst + uLast);
        const bool reversed = (edge.Orientation() == TopAbs_REVERSED);

        const gp_Pnt pFirst = curve.Value(uFirst);
        const gp_Pnt pLast = curve.Value(uLast);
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

    return info;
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

    try {
        ShapeAncestorsMap vertexToEdges;
        TopExp::MapShapesAndAncestors(impl_->shape, TopAbs_VERTEX, TopAbs_EDGE, vertexToEdges);

        const double cosTol = std::cos(std::max(0.01, angleTolDeg) * kPi / 180.0);
        std::vector<bool> visited(static_cast<std::size_t>(nEdges + 1), false);
        std::queue<int> bfs;

        visited[seedEdgeIndex] = true;
        bfs.push(seedEdgeIndex);

        auto edgeTangentAtVertex = [](const TopoDS_Edge& e, const gp_Pnt& vPt, bool outgoing, Vec3& outDir) -> bool {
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
        };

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
    std::vector<int> result;
    const TopoDS_Face& face = faceAt(faceIndex);
    if (face.IsNull()) {
        return result;
    }

    impl_->ensureEdges();
    for (TopExp_Explorer exp(face, TopAbs_EDGE); exp.More(); exp.Next()) {
        const TopoDS_Edge& e = TopoDS::Edge(exp.Current());
        if (BRep_Tool::Degenerated(e)) {
            continue;
        }
        const int idx = impl_->edges.FindIndex(e);
        if (idx >= 1 && std::find(result.begin(), result.end(), idx) == result.end()) {
            result.push_back(idx);
        }
    }
    return result;
}

std::vector<int> BrepBody::tangentFaceChain(int seedFaceIndex, double angleTolDeg) const {
    std::vector<int> chain;
    const int nFaces = faceCount();
    if (seedFaceIndex < 1 || seedFaceIndex > nFaces) {
        return chain;
    }

    try {
        ShapeAncestorsMap edgeToFaces;
        TopExp::MapShapesAndAncestors(impl_->shape, TopAbs_EDGE, TopAbs_FACE, edgeToFaces);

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

                    bool isTangent = false;
                    if (BRep_Tool::HasContinuity(sharedEdge, curFace, candFace) &&
                        BRep_Tool::Continuity(sharedEdge, curFace, candFace) >= GeomAbs_G1) {
                        isTangent = true;
                    } else {
                        Vec3 n1{}, n2{};
                        if (evaluateFaceNormalAtEdgeMid(sharedEdge, curFace, n1) &&
                            evaluateFaceNormalAtEdgeMid(sharedEdge, candFace, n2)) {
                            if (n1.dot(n2) >= cosTol) {
                                isTangent = true;
                            }
                        }
                    }

                    if (isTangent) {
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

TopoRef BrepBody::makeFaceRef(int oneBasedFaceIndex, SafeTag ownerFeature) const {
    TopoRef ref;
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
    return ref;
}

TopoRef BrepBody::makeEdgeRef(int oneBasedEdgeIndex, SafeTag ownerFeature) const {
    TopoRef ref;
    ref.bodyFeatureTag = ownerFeature;
    ref.kind = SubshapeKind::Edge;
    ref.transientIndex = oneBasedEdgeIndex;

    const EdgeInspectionInfo info = inspectEdge(oneBasedEdgeIndex);
    ref.curveKind = info.kind;
    ref.centroid = info.midPt;
    ref.direction = info.midTangent;
    ref.characteristicSize = info.lengthMm;
    ref.radius = info.radius;
    return ref;
}

TopoRef BrepBody::makeVertexRef(int oneBasedVertexIndex, SafeTag ownerFeature) const {
    TopoRef ref;
    ref.bodyFeatureTag = ownerFeature;
    ref.kind = SubshapeKind::Vertex;
    ref.transientIndex = oneBasedVertexIndex;
    ref.centroid = vertexPoint(oneBasedVertexIndex);
    return ref;
}

int BrepBody::resolveFaceRef(const TopoRef& ref) const {
    const int n = faceCount();
    if (n <= 0) {
        return 0;
    }

    const double diag = std::max(1.0, boundingBox().diagonal());
    int bestIdx = 0;
    double bestScore = 1e30;

    for (int i = 1; i <= n; ++i) {
        const FaceInspectionInfo info = inspectFace(i);
        double score = 0.0;

        if (info.kind != ref.surfKind) {
            score += 4.0;
        }

        const double distNorm = (info.centroid - ref.centroid).length() / diag;
        score += distNorm * 5.0;

        const Vec3 candDir = (info.kind == AnalyticSurfaceKind::Cylinder || info.kind == AnalyticSurfaceKind::Cone)
                                 ? info.localFrame.zAxis
                                 : info.outwardNormal;
        const double dirDot = (info.kind == AnalyticSurfaceKind::Cylinder || info.kind == AnalyticSurfaceKind::Cone)
                                  ? std::abs(candDir.dot(ref.direction))
                                  : candDir.dot(ref.direction);
        score += (1.0 - std::clamp(dirDot, -1.0, 1.0)) * 2.5;

        const double maxArea = std::max({info.areaMm2, ref.characteristicSize, 1e-4});
        score += (std::abs(info.areaMm2 - ref.characteristicSize) / maxArea) * 1.2;

        if (ref.radius > 1e-6 || info.radius > 1e-6) {
            const double maxRad = std::max({info.radius, ref.radius, 1e-4});
            score += (std::abs(info.radius - ref.radius) / maxRad) * 1.5;
        }

        if (i == ref.transientIndex) {
            score -= 0.02;
        }

        if (score < bestScore) {
            bestScore = score;
            bestIdx = i;
        }
    }

    return bestIdx;
}

int BrepBody::resolveEdgeRef(const TopoRef& ref) const {
    const int n = edgeCount();
    if (n <= 0) {
        return 0;
    }

    const double diag = std::max(1.0, boundingBox().diagonal());
    int bestIdx = 0;
    double bestScore = 1e30;

    for (int i = 1; i <= n; ++i) {
        const EdgeInspectionInfo info = inspectEdge(i);
        double score = 0.0;

        if (info.kind != ref.curveKind) {
            score += 3.5;
        }

        const double distNorm = (info.midPt - ref.centroid).length() / diag;
        score += distNorm * 6.0;

        const double tanDot = std::abs(info.midTangent.dot(ref.direction));
        score += (1.0 - std::clamp(tanDot, 0.0, 1.0)) * 2.0;

        const double maxLen = std::max({info.lengthMm, ref.characteristicSize, 1e-4});
        score += (std::abs(info.lengthMm - ref.characteristicSize) / maxLen) * 1.0;

        if (ref.radius > 1e-6 || info.radius > 1e-6) {
            const double maxRad = std::max({info.radius, ref.radius, 1e-4});
            score += (std::abs(info.radius - ref.radius) / maxRad) * 1.2;
        }

        if (i == ref.transientIndex) {
            score -= 0.02;
        }

        if (score < bestScore) {
            bestScore = score;
            bestIdx = i;
        }
    }

    return bestIdx;
}

int BrepBody::resolveVertexRef(const TopoRef& ref) const {
    const int n = vertexCount();
    if (n <= 0) {
        return 0;
    }

    int bestIdx = 1;
    double bestDistSq = 1e30;

    for (int i = 1; i <= n; ++i) {
        double dSq = (vertexPoint(i) - ref.centroid).lengthSq();
        if (i == ref.transientIndex) {
            dSq *= 0.999;
        }
        if (dSq < bestDistSq) {
            bestDistSq = dSq;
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

    try {
        Bnd_Box occtBox;
        BRepBndLib::AddOptimal(impl_->shape, occtBox, false, false);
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
    return bbox;
}

BrepBody BrepBody::transformed(const RigidTransform& xf) const {
    if (isNull()) {
        return {};
    }
    try {
        const gp_Trsf trsf = toGpTrsf(xf);
        BRepBuilderAPI_Transform xform(impl_->shape, trsf, true);
        if (xform.IsDone()) {
            return BrepBody(xform.Shape());
        }
    } catch (const Standard_Failure&) {
    }
    return *this;
}

std::string BrepBody::toBrepString() const {
    if (isNull()) {
        return {};
    }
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
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::IoError,
            e.GetMessageString() ? e.GetMessageString() : "OCCT BRepTools::Read failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::IoError, e.what());
    }
}

// ============================================================================
// Tessellator
// ============================================================================

RenderMesh Tessellator::tessellate(const BrepBody& body, const TessellationOptions& opts) {
    RenderMesh mesh;
    if (body.isNull()) {
        return mesh;
    }

    const double linDefl = std::max(1e-4, opts.linearDeflectionMm);
    const double angDefl = std::max(0.01, opts.angularDeflectionRad);

    try {
        if (body.faceCount() > 0) {
            BRepMesh_IncrementalMesh mesher(body.shape(), linDefl, opts.relativeToSize, angDefl, true);
            (void)mesher;
        }
    } catch (const Standard_Failure&) {
    }

    const int nFaces = body.faceCount();
    for (int fIdx = 1; fIdx <= nFaces; ++fIdx) {
        const TopoDS_Face& face = body.faceAt(fIdx);
        if (face.IsNull()) {
            continue;
        }

        TopLoc_Location loc;
        const occ::handle<Poly_Triangulation>& tri = BRep_Tool::Triangulation(face, loc);
        if (tri.IsNull() || !tri->HasGeometry()) {
            continue;
        }

        const bool hasLoc = !loc.IsIdentity();
        const gp_Trsf trsf = loc.Transformation();
        const bool reversed = (face.Orientation() == TopAbs_REVERSED);

        const int nbNodes = tri->NbNodes();
        const int nbTris = tri->NbTriangles();
        const auto baseVertex = static_cast<std::uint32_t>(mesh.vertices.size());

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
            mesh.bounds.expand(wp);
        }

        if (tri->HasUVNodes()) {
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
        mesh.indices.reserve(mesh.indices.size() + static_cast<std::size_t>(nbTris) * 3);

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

            accumTriNormals[static_cast<std::size_t>(n1 - 1)] =
                accumTriNormals[static_cast<std::size_t>(n1 - 1)] + weightedN;
            accumTriNormals[static_cast<std::size_t>(n2 - 1)] =
                accumTriNormals[static_cast<std::size_t>(n2 - 1)] + weightedN;
            accumTriNormals[static_cast<std::size_t>(n3 - 1)] =
                accumTriNormals[static_cast<std::size_t>(n3 - 1)] + weightedN;

            mesh.indices.push_back(baseVertex + static_cast<std::uint32_t>(n1 - 1));
            mesh.indices.push_back(baseVertex + static_cast<std::uint32_t>(n2 - 1));
            mesh.indices.push_back(baseVertex + static_cast<std::uint32_t>(n3 - 1));
        }

        mesh.vertices.reserve(mesh.vertices.size() + static_cast<std::size_t>(nbNodes));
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
            mesh.vertices.push_back(mv);
        }
    }

    // Discretize B-Rep edges and classify sharp / boundary / seam
    ShapeAncestorsMap edgeToFaces;
    try {
        TopExp::MapShapesAndAncestors(body.shape(), TopAbs_EDGE, TopAbs_FACE, edgeToFaces);
    } catch (const Standard_Failure&) {
    }

    const int nEdges = body.edgeCount();
    mesh.edges.reserve(static_cast<std::size_t>(nEdges));
    const double smoothCosTol = std::cos(1.0 * kPi / 180.0);

    for (int eIdx = 1; eIdx <= nEdges; ++eIdx) {
        const TopoDS_Edge& edge = body.edgeAt(eIdx);
        if (edge.IsNull() || BRep_Tool::Degenerated(edge)) {
            continue;
        }

        EdgePolyline poly;
        poly.edgeIndex = eIdx;
        poly.isSharpOrBoundary = true;
        poly.isSeam = false;

        TopoDS_Face firstAncestorFace;
        if (edgeToFaces.Contains(edge)) {
            const ShapeList& ancestors = edgeToFaces.FindFromKey(edge);
            std::vector<TopoDS_Face> uniqueFaces;
            for (ShapeList::Iterator it(ancestors); it.More(); it.Next()) {
                const TopoDS_Face& f = TopoDS::Face(it.Value());
                if (firstAncestorFace.IsNull()) {
                    firstAncestorFace = f;
                }
                const bool alreadyPresent = std::any_of(
                    uniqueFaces.begin(), uniqueFaces.end(), [&f](const TopoDS_Face& existing) {
                        return existing.IsSame(f);
                    });
                if (!alreadyPresent) {
                    uniqueFaces.push_back(f);
                }
            }

            if (uniqueFaces.size() == 1 && BRep_Tool::IsClosed(edge, uniqueFaces[0])) {
                poly.isSeam = true;
                poly.isSharpOrBoundary = false;
            } else if (uniqueFaces.size() >= 2) {
                const TopoDS_Face& f1 = uniqueFaces[0];
                const TopoDS_Face& f2 = uniqueFaces[1];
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
                            mesh.bounds.expand(wp);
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
                    mesh.bounds.expand(wp);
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
                    mesh.bounds.expand(p0);
                    mesh.bounds.expand(p1);
                } else {
                    GCPnts_QuasiUniformDeflection discretizer(curve, std::max(linDefl * 0.5, 1e-3));
                    if (discretizer.IsDone() && discretizer.NbPoints() >= 2) {
                        poly.points.reserve(static_cast<std::size_t>(discretizer.NbPoints()));
                        for (int i = 1; i <= discretizer.NbPoints(); ++i) {
                            const Vec3 wp = toVec3(discretizer.Value(i));
                            poly.points.push_back(wp);
                            mesh.bounds.expand(wp);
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
                            mesh.bounds.expand(wp);
                        }
                    }
                }
            } catch (const Standard_Failure&) {
            }
        }

        if (poly.points.size() >= 2) {
            mesh.edges.push_back(std::move(poly));
        }
    }

    return mesh;
}

std::vector<PickHit> Tessellator::pickBody(
    SafeTag objectTag,
    const std::string& objectName,
    const BrepBody& body,
    const RenderMesh& mesh,
    const Ray3D& worldRay,
    double worldPickRadiusMm,
    bool allowFaces,
    bool allowEdges,
    bool allowVertices) {
    std::vector<PickHit> results;
    if (body.isNull() && mesh.empty()) {
        return results;
    }

    const Vec3 rayOrigin = worldRay.origin;
    const Vec3 rayDir = worldRay.direction.normalized();
    const double pickRad = std::max(1e-3, worldPickRadiusMm);

    BoundingBox3D coarseBounds = mesh.bounds.valid() ? mesh.bounds : body.boundingBox();
    double boxEntryT = 0.0;
    if (coarseBounds.valid() && !rayBoxIntersect(rayOrigin, rayDir, coarseBounds, pickRad * 1.5, boxEntryT)) {
        return results;
    }

    const std::string prefix = objectName.empty() ? "实体" : objectName;

    // 1. Vertex Picking
    if (allowVertices && !body.isNull()) {
        const int nVerts = body.vertexCount();
        const double vtxRad = pickRad * 1.25;
        for (int vIdx = 1; vIdx <= nVerts; ++vIdx) {
            const Vec3 vp = body.vertexPoint(vIdx);
            const Vec3 delta = vp - rayOrigin;
            const double t = delta.dot(rayDir);
            if (t < 0.0) {
                continue;
            }
            const Vec3 proj = rayOrigin + rayDir * t;
            const double perpDist = (vp - proj).length();
            if (perpDist <= vtxRad) {
                PickHit hit;
                hit.objectTag = objectTag;
                hit.kind = SubshapeKind::Vertex;
                hit.subshapeIndex = vIdx;
                hit.distanceAlongRay = t;
                hit.screenDistancePx = perpDist / pickRad;
                hit.hitPoint = vp;
                hit.hitNormal = -rayDir;
                hit.displayLabel = prefix + " - 顶点 #" + std::to_string(vIdx);
                results.push_back(std::move(hit));
            }
        }
    }

    // 2. Edge Picking
    if (allowEdges) {
        std::unordered_map<int, PickHit> bestEdgeHits;
        for (const EdgePolyline& ep : mesh.edges) {
            if (ep.points.size() < 2) {
                continue;
            }
            BoundingBox3D edgeBox;
            for (const Vec3& p : ep.points) {
                edgeBox.expand(p);
            }
            double tEdgeBox = 0.0;
            if (!rayBoxIntersect(rayOrigin, rayDir, edgeBox, pickRad, tEdgeBox)) {
                continue;
            }

            for (std::size_t i = 0; i + 1 < ep.points.size(); ++i) {
                double segRayT = 0.0;
                Vec3 segPt{};
                double dist = 1e30;
                raySegmentClosest(rayOrigin, rayDir, ep.points[i], ep.points[i + 1], segRayT, segPt, dist);
                if (dist <= pickRad) {
                    auto it = bestEdgeHits.find(ep.edgeIndex);
                    if (it == bestEdgeHits.end() ||
                        dist + (segRayT - it->second.distanceAlongRay) * 0.05 <
                            it->second.screenDistancePx * pickRad) {
                        PickHit hit;
                        hit.objectTag = objectTag;
                        hit.kind = SubshapeKind::Edge;
                        hit.subshapeIndex = ep.edgeIndex;
                        hit.distanceAlongRay = segRayT;
                        hit.screenDistancePx = dist / pickRad;
                        hit.hitPoint = segPt;
                        hit.hitNormal = (ep.points[i + 1] - ep.points[i]).normalized();
                        const AnalyticCurveKind cKind = !body.isNull()
                                                            ? body.inspectEdge(ep.edgeIndex).kind
                                                            : AnalyticCurveKind::Other;
                        hit.displayLabel = prefix + " - " + curveKindChinese(cKind) + " #" + std::to_string(ep.edgeIndex);
                        bestEdgeHits[ep.edgeIndex] = std::move(hit);
                    }
                }
            }
        }
        for (auto& [idx, hit] : bestEdgeHits) {
            results.push_back(std::move(hit));
        }
    }

    // 3. Face Picking (Per-face AABB acceleration + exact Möller–Trumbore ray-triangle test)
    if (allowFaces && mesh.indices.size() >= 3) {
        struct FaceTriSpan {
            int faceIndex = 0;
            BoundingBox3D box;
            std::vector<std::size_t> triBaseOffsets;
        };

        std::unordered_map<int, FaceTriSpan> faceSpans;
        for (std::size_t base = 0; base + 2 < mesh.indices.size(); base += 3) {
            const MeshVertex& mv0 = mesh.vertices[mesh.indices[base]];
            const MeshVertex& mv1 = mesh.vertices[mesh.indices[base + 1]];
            const MeshVertex& mv2 = mesh.vertices[mesh.indices[base + 2]];
            const int fIdx = mv0.faceIndex;
            if (fIdx <= 0) {
                continue;
            }
            FaceTriSpan& span = faceSpans[fIdx];
            span.faceIndex = fIdx;
            span.box.expand({mv0.px, mv0.py, mv0.pz});
            span.box.expand({mv1.px, mv1.py, mv1.pz});
            span.box.expand({mv2.px, mv2.py, mv2.pz});
            span.triBaseOffsets.push_back(base);
        }

        for (const auto& [fIdx, span] : faceSpans) {
            double tFaceBox = 0.0;
            if (!rayBoxIntersect(rayOrigin, rayDir, span.box, 1e-4, tFaceBox)) {
                continue;
            }

            double bestT = 1e30;
            Vec3 bestNormal{0.0, 0.0, 1.0};
            bool found = false;

            for (const std::size_t base : span.triBaseOffsets) {
                const MeshVertex& mv0 = mesh.vertices[mesh.indices[base]];
                const MeshVertex& mv1 = mesh.vertices[mesh.indices[base + 1]];
                const MeshVertex& mv2 = mesh.vertices[mesh.indices[base + 2]];

                const Vec3 v0{mv0.px, mv0.py, mv0.pz};
                const Vec3 v1{mv1.px, mv1.py, mv1.pz};
                const Vec3 v2{mv2.px, mv2.py, mv2.pz};

                double t = 0.0;
                Vec3 triNormal{};
                if (rayTriangleIntersect(rayOrigin, rayDir, v0, v1, v2, t, triNormal)) {
                    if (t < bestT) {
                        bestT = t;
                        const Vec3 avgShadingNormal =
                            (Vec3{mv0.nx, mv0.ny, mv0.nz} + Vec3{mv1.nx, mv1.ny, mv1.nz} + Vec3{mv2.nx, mv2.ny, mv2.nz})
                                .normalized();
                        bestNormal = (avgShadingNormal.lengthSq() > 0.25) ? avgShadingNormal : triNormal;
                        found = true;
                    }
                }
            }

            if (found) {
                PickHit hit;
                hit.objectTag = objectTag;
                hit.kind = SubshapeKind::Face;
                hit.subshapeIndex = fIdx;
                hit.distanceAlongRay = bestT;
                hit.screenDistancePx = 0.0;
                hit.hitPoint = rayOrigin + rayDir * bestT;
                hit.hitNormal = bestNormal;
                const AnalyticSurfaceKind sKind = !body.isNull()
                                                      ? body.inspectFace(fIdx).kind
                                                      : AnalyticSurfaceKind::Other;
                hit.displayLabel = prefix + " - " + surfaceKindChinese(sKind) + " #" + std::to_string(fIdx);
                results.push_back(std::move(hit));
            }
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

} // namespace ugnx
