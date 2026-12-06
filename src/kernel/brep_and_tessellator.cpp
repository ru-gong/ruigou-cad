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
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <Geom2d_Curve.hxx>
#include <GeomAPI_ProjectPointOnCurve.hxx>
#include <GeomAPI_ProjectPointOnSurf.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GeomAbs_Shape.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Surface.hxx>
#include <NCollection_HSequence.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_List.hxx>
#include <Poly_Polygon3D.hxx>
#include <Poly_PolygonOnTriangulation.hxx>
#include <Poly_Triangle.hxx>
#include <Poly_Triangulation.hxx>
#include <Precision.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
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
#include <cmath>
#include <numbers>
#include <numeric>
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

int countUniqueAncestors(const TopoDS_Shape& subshape, const ShapeAncestorsMap& ancestorMap) {
    if (subshape.IsNull() || !ancestorMap.Contains(subshape)) {
        return 0;
    }
    const ShapeList& ancestors = ancestorMap.FindFromKey(subshape);
    std::vector<TopoDS_Shape> unique;
    for (ShapeList::Iterator it(ancestors); it.More(); it.Next()) {
        const TopoDS_Shape& cand = it.Value();
        const bool exists = std::any_of(unique.begin(), unique.end(), [&cand](const TopoDS_Shape& s) {
            return s.IsSame(cand);
        });
        if (!exists) {
            unique.push_back(cand);
        }
    }
    return static_cast<int>(unique.size());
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
    ShapeAncestorsMap atVertex, onEdge;
    TopExp::MapShapesAndAncestors(shape(), TopAbs_VERTEX, TopAbs_EDGE, atVertex);
    TopExp::MapShapesAndAncestors(shape(), TopAbs_EDGE, TopAbs_FACE, onEdge);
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

    ShapeAncestorsMap neighbors;
    TopExp::MapShapesAndAncestors(shape(), TopAbs_EDGE, TopAbs_FACE, neighbors);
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
    ref.adjacentCount = static_cast<int>(faceBoundaryEdges(oneBasedFaceIndex).size());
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
    ref.direction = (info.kind == AnalyticCurveKind::Circle || info.kind == AnalyticCurveKind::Ellipse)
                        ? info.axisDir
                        : info.midTangent;
    ref.characteristicSize = info.lengthMm;
    ref.radius = info.radius;
    ref.normalizedBBoxUVW = computeNormalizedBBoxUVW(info.midPt, boundingBox());

    if (!isNull()) {
        const TopoDS_Edge& edge = edgeAt(oneBasedEdgeIndex);
        if (!edge.IsNull()) {
            try {
                ShapeAncestorsMap edgeToFaces;
                TopExp::MapShapesAndAncestors(impl_->shape, TopAbs_EDGE, TopAbs_FACE, edgeToFaces);
                ref.adjacentCount = countUniqueAncestors(edge, edgeToFaces);
            } catch (const Standard_Failure&) {
            }
        }
    }
    return ref;
}

TopoRef BrepBody::makeVertexRef(int oneBasedVertexIndex, SafeTag ownerFeature) const {
    TopoRef ref;
    ref.bodyFeatureTag = ownerFeature;
    ref.kind = SubshapeKind::Vertex;
    ref.transientIndex = oneBasedVertexIndex;
    ref.centroid = vertexPoint(oneBasedVertexIndex);
    ref.normalizedBBoxUVW = computeNormalizedBBoxUVW(ref.centroid, boundingBox());

    if (!isNull()) {
        const TopoDS_Vertex& vtx = vertexAt(oneBasedVertexIndex);
        if (!vtx.IsNull()) {
            try {
                ShapeAncestorsMap vertexToEdges;
                TopExp::MapShapesAndAncestors(impl_->shape, TopAbs_VERTEX, TopAbs_EDGE, vertexToEdges);
                ref.adjacentCount = countUniqueAncestors(vtx, vertexToEdges);
            } catch (const Standard_Failure&) {
            }
        }
    }
    return ref;
}

int BrepBody::resolveFaceRef(const TopoRef& ref) const {
    const int n = faceCount();
    if (n <= 0) {
        return 0;
    }

    const BoundingBox3D bbox = boundingBox();
    const double diag = std::max(1.0, bbox.diagonal());
    const bool hasScaleSig =
        (ref.adjacentCount > 0) || ((ref.normalizedBBoxUVW - Vec3{0.5, 0.5, 0.5}).lengthSq() > 1e-9);

    int bestIdx = 0;
    double bestScore = 1e30;

    for (int i = 1; i <= n; ++i) {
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
            const int candAdj = static_cast<int>(faceBoundaryEdges(i).size());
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

    const BoundingBox3D bbox = boundingBox();
    const double diag = std::max(1.0, bbox.diagonal());
    const bool hasScaleSig =
        (ref.adjacentCount > 0) || ((ref.normalizedBBoxUVW - Vec3{0.5, 0.5, 0.5}).lengthSq() > 1e-9);

    ShapeAncestorsMap edgeToFaces;
    if (ref.adjacentCount > 0 && !isNull()) {
        try {
            TopExp::MapShapesAndAncestors(impl_->shape, TopAbs_EDGE, TopAbs_FACE, edgeToFaces);
        } catch (const Standard_Failure&) {
        }
    }

    int bestIdx = 0;
    double bestScore = 1e30;

    for (int i = 1; i <= n; ++i) {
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
            const int candAdj = countUniqueAncestors(edgeAt(i), edgeToFaces);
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

    const BoundingBox3D bbox = boundingBox();
    const double diag = std::max(1.0, bbox.diagonal());
    const bool hasScaleSig =
        (ref.adjacentCount > 0) || ((ref.normalizedBBoxUVW - Vec3{0.5, 0.5, 0.5}).lengthSq() > 1e-9);

    ShapeAncestorsMap vertexToEdges;
    if (ref.adjacentCount > 0 && !isNull()) {
        try {
            TopExp::MapShapesAndAncestors(impl_->shape, TopAbs_VERTEX, TopAbs_EDGE, vertexToEdges);
        } catch (const Standard_Failure&) {
        }
    }

    int bestIdx = 1;
    double bestScore = 1e30;

    for (int i = 1; i <= n; ++i) {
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
            const int candAdj = countUniqueAncestors(vertexAt(i), vertexToEdges);
            const double adjDiff = static_cast<double>(std::abs(candAdj - ref.adjacentCount)) /
                                   static_cast<double>(std::max({candAdj, ref.adjacentCount, 1}));
            score += adjDiff * 0.6;
        }

        if (i == ref.transientIndex) {
            score -= 0.015;
        }

        if (score < bestScore) {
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
    bool allowVertices) {
    const RigidTransform invXf = worldXf.inverse();
    Ray3D localRay;
    localRay.origin = invXf.applyPoint(worldRay.origin);
    localRay.direction = invXf.applyVector(worldRay.direction).normalized();

    RenderMesh fallbackMesh;
    const RenderMesh* meshToUse = &mesh;
    if (mesh.empty() && !body.isNull()) {
        fallbackMesh = tessellate(body);
        meshToUse = &fallbackMesh;
    }

    std::vector<PickHit> hits = pickBody(
        objectTag,
        objectName,
        body,
        *meshToUse,
        localRay,
        worldPickRadiusMm,
        allowFaces,
        allowEdges,
        allowVertices);

    const Vec3 wDir = worldRay.direction.normalized();
    for (PickHit& h : hits) {
        h.objectTag = objectTag;
        h.componentInstanceTag = componentInstanceTag;
        h.hitPoint = worldXf.applyPoint(h.hitPoint);
        h.hitNormal = worldXf.applyVector(h.hitNormal).normalized();
        h.distanceAlongRay = std::max(0.0, (h.hitPoint - worldRay.origin).dot(wDir));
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
        const EdgeInspectionInfo ei = body.inspectEdge(hit.subshapeIndex);
        const Vec3 wStart = worldXf.applyPoint(ei.startPt);
        const Vec3 wEnd = worldXf.applyPoint(ei.endPt);
        const Vec3 wMid = worldXf.applyPoint(ei.midPt);
        const Vec3 wCenter = worldXf.applyPoint(ei.centerPt);
        const bool isCircularOrElliptic =
            (ei.kind == AnalyticCurveKind::Circle || ei.kind == AnalyticCurveKind::Ellipse);

        // Compute exact point on 3D curve (projected from hitPoint) and 0/90/180/270 deg quadrant points if circular/elliptic
        Vec3 exactCurveWorldPt = hit.hitPoint;
        std::vector<Vec3> wQuadrants;
        try {
            const TopoDS_Edge& edge = body.edgeAt(hit.subshapeIndex);
            if (!edge.IsNull() && !BRep_Tool::Degenerated(edge)) {
                const Vec3 localHit = worldXf.inverse().applyPoint(hit.hitPoint);
                double cFirst = 0.0, cLast = 0.0;
                occ::handle<Geom_Curve> gCurve = BRep_Tool::Curve(edge, cFirst, cLast);
                if (!gCurve.IsNull()) {
                    GeomAPI_ProjectPointOnCurve proj(toGpPnt(localHit), gCurve, cFirst, cLast);
                    if (proj.NbPoints() > 0) {
                        const Vec3 candWorld = worldXf.applyPoint(toVec3(proj.NearestPoint()));
                        if ((candWorld - hit.hitPoint).length() < std::max(2.0, ei.lengthMm)) {
                            exactCurveWorldPt = candWorld;
                        }
                    }
                }

                BRepAdaptor_Curve adaptor(edge);
                const std::array<double, 4> kQuadAngles{0.0, 0.5 * kPi, kPi, 1.5 * kPi};
                if (adaptor.GetType() == GeomAbs_Circle) {
                    const gp_Circ circ = adaptor.Circle();
                    const Vec3 cLoc = toVec3(circ.Location());
                    const Vec3 xDir = toVec3(circ.XAxis().Direction());
                    const Vec3 yDir = toVec3(circ.YAxis().Direction());
                    const double r = circ.Radius();
                    for (double qa : kQuadAngles) {
                        const Vec3 qLocal = cLoc + xDir * (r * std::cos(qa)) + yDir * (r * std::sin(qa));
                        wQuadrants.push_back(worldXf.applyPoint(qLocal));
                    }
                } else if (adaptor.GetType() == GeomAbs_Ellipse) {
                    const gp_Elips el = adaptor.Ellipse();
                    const Vec3 cLoc = toVec3(el.Location());
                    const Vec3 xDir = toVec3(el.XAxis().Direction());
                    const Vec3 yDir = toVec3(el.YAxis().Direction());
                    const double rMaj = el.MajorRadius();
                    const double rMin = el.MinorRadius();
                    for (double qa : kQuadAngles) {
                        const Vec3 qLocal = cLoc + xDir * (rMaj * std::cos(qa)) + yDir * (rMin * std::sin(qa));
                        wQuadrants.push_back(worldXf.applyPoint(qLocal));
                    }
                }
            }
        } catch (const Standard_Failure&) {
        }

        auto closestQuadrant = [&]() -> Vec3 {
            Vec3 best = wQuadrants.front();
            double bestD = (hit.hitPoint - best).lengthSq();
            for (std::size_t i = 1; i < wQuadrants.size(); ++i) {
                const double d = (hit.hitPoint - wQuadrants[i]).lengthSq();
                if (d < bestD) {
                    bestD = d;
                    best = wQuadrants[i];
                }
            }
            return best;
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
                if (!wQuadrants.empty()) {
                    setBadge("象限点");
                    return closestQuadrant();
                }
                setBadge("端点");
                return ((hit.hitPoint - wStart).lengthSq() <= (hit.hitPoint - wEnd).lengthSq()) ? wStart : wEnd;
            }
            case PointSnapMode::FacePoint: {
                setBadge("面上点");
                return exactCurveWorldPt;
            }
            case PointSnapMode::AutoInfer:
            case PointSnapMode::Intersection: {
                if (isCircularOrElliptic) {
                    const double centerTol = std::clamp(ei.radius * 0.45, 1.5, 8.0);
                    if ((hit.hitPoint - wCenter).length() <= centerTol) {
                        setBadge("圆心");
                        return wCenter;
                    }
                    if (!ei.closed) {
                        const double endTol = std::clamp(ei.lengthMm * 0.18, 0.8, 5.0);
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
                    } else if (!wQuadrants.empty()) {
                        const Vec3 qPt = closestQuadrant();
                        const double quadTol = std::clamp(ei.radius * 0.22, 0.8, 4.5);
                        if ((hit.hitPoint - qPt).length() <= quadTol) {
                            setBadge("象限点");
                            return qPt;
                        }
                    }
                } else {
                    const double tol = std::clamp(ei.lengthMm * 0.18, 0.8, 5.5);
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
                return exactCurveWorldPt;
            }
        }
    }

    if (hit.kind == SubshapeKind::Face && hit.subshapeIndex >= 1 && hit.subshapeIndex <= body.faceCount()) {
        const FaceInspectionInfo fi = body.inspectFace(hit.subshapeIndex);
        if (snapMode == PointSnapMode::ArcCenter) {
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

        // Refine hitPoint onto exact analytic/B-Rep surface if within tessellation sagitta tolerance
        Vec3 refinedWorld = hit.hitPoint;
        try {
            const Vec3 localHit = worldXf.inverse().applyPoint(hit.hitPoint);
            if (fi.kind == AnalyticSurfaceKind::Plane) {
                const Vec3 projLocal = localHit - fi.outwardNormal * (localHit - fi.centroid).dot(fi.outwardNormal);
                if ((projLocal - localHit).length() < 0.5) {
                    refinedWorld = worldXf.applyPoint(projLocal);
                }
            } else {
                occ::handle<Geom_Surface> gSurf = BRep_Tool::Surface(body.faceAt(hit.subshapeIndex));
                if (!gSurf.IsNull()) {
                    GeomAPI_ProjectPointOnSurf proj(toGpPnt(localHit), gSurf);
                    if (proj.IsDone() && proj.NbPoints() > 0) {
                        const Vec3 pLocal = toVec3(proj.NearestPoint());
                        if ((pLocal - localHit).length() < 0.5) {
                            refinedWorld = worldXf.applyPoint(pLocal);
                        }
                    }
                }
            }
        } catch (const Standard_Failure&) {
        }

        setBadge("面上点");
        return refinedWorld;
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
        const BrepBody placed = isRigidIdentity(worldXf) ? body : body.transformed(worldXf);
        if (placed.isNull()) {
            return capMesh;
        }

        const BoundingBox3D bbox = placed.boundingBox();
        if (!bbox.valid()) {
            return capMesh;
        }

        const CoordinateSystem planeCs = buildOrthonormalFrame(
            clipPlane.origin,
            clipPlane.zAxis,
            clipPlane.xAxis);
        const Vec3 n = planeCs.zAxis;

        // Fast AABB straddle check against clipPlane before running OCCT boolean/section
        double dMin = 1e30;
        double dMax = -1e30;
        for (int ix = 0; ix < 2; ++ix) {
            for (int iy = 0; iy < 2; ++iy) {
                for (int iz = 0; iz < 2; ++iz) {
                    const Vec3 corner{
                        ix ? bbox.maxPt.x : bbox.minPt.x,
                        iy ? bbox.maxPt.y : bbox.minPt.y,
                        iz ? bbox.maxPt.z : bbox.minPt.z,
                    };
                    const double d = (corner - planeCs.origin).dot(n);
                    dMin = std::min(dMin, d);
                    dMax = std::max(dMax, d);
                }
            }
        }
        if (dMax < -1e-4 || dMin > 1e-4) {
            return capMesh;
        }

        const double halfSpan = std::max(200.0, bbox.diagonal() * 3.0);
        const Vec2 centerUV = planeCs.projectToUV(bbox.center());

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

    return capMesh;
}

} // namespace ugnx
