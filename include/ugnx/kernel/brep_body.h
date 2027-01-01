#pragma once

#include "ugnx/core/types.h"
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

class TopoDS_Shape;
class TopoDS_Face;
class TopoDS_Edge;
class TopoDS_Vertex;

namespace ugnx {

enum class SubshapeKind {
    Solid,
    Shell,
    Face,
    Edge,
    Vertex,
};

enum class FaceSelectionRule {
    SingleFace,
    TangentFaces,
    AdjacentFaces,
    BossPocketFaces,
    FilletBlendFaces,
    AllBodyFaces,
};

enum class AnalyticSurfaceKind {
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    BSpline,
    Revolution,
    Extrusion,
    Other,
};

enum class AnalyticCurveKind {
    Line,
    Circle,
    Ellipse,
    BSpline,
    Bezier,
    Other,
};

// Persistent Topological Naming Reference (survives upstream parametric regeneration!)
struct TopoRef {
    SafeTag bodyFeatureTag = kNullTag;
    SubshapeKind kind = SubshapeKind::Face;
    int transientIndex = 1; // 1-based TopExp_Explorer / IndexedMap index
    AnalyticSurfaceKind surfKind = AnalyticSurfaceKind::Other;
    AnalyticCurveKind curveKind = AnalyticCurveKind::Other;
    Vec3 centroid{0.0, 0.0, 0.0};
    Vec3 direction{0.0, 0.0, 1.0}; // Face normal, cylinder axis, or edge chord tangent
    double characteristicSize = 0.0; // Face area, edge length, or radius
    double radius = 0.0;

    // Extended v3.0 Multi-Body / Assembly / Exact-Pick & TNaming Scale-Invariant Signatures
    SafeTag sceneBodyTag = kNullTag;
    SafeTag componentInstanceTag = kNullTag;
    Vec3 exactPickPoint{0.0, 0.0, 0.0};
    bool hasExactPickPoint = false;
    Vec3 normalizedBBoxUVW{0.5, 0.5, 0.5}; // [0..1] relative to parent body bbox (survives 3x-5x scale changes!)
    int adjacentCount = 0;                 // Boundary edge count (Face) or adjacent face count (Edge)
    std::uint64_t sourceShapeRevision = 0; // BrepBody revision at pick time
    Vec2 pickUV{0.0, 0.0};
    bool hasPickUV = false;
    // A snap keeps the original topology so regeneration can find the same point.
    // Empty means a normal pick; exact is a world point without a geometric snap.
    std::string pointSnap{}; // start / end / mid / center / exact
    [[nodiscard]] bool isDirectionPoint() const noexcept {
        return kind == SubshapeKind::Vertex || !pointSnap.empty();
    }
};

struct FaceInspectionInfo {
    int faceIndex = 1; // 1-based
    AnalyticSurfaceKind kind = AnalyticSurfaceKind::Other;
    double areaMm2 = 0.0;
    Vec3 centroid{0.0, 0.0, 0.0};
    Vec3 outwardNormal{0.0, 0.0, 1.0};
    CoordinateSystem localFrame; // Exact sketch attachment CSYS for planar faces, or axis frame for cylinders
    double radius = 0.0;         // Populated for Cylinder, Sphere, Torus, Cone
    double semiAngleRad = 0.0;   // Populated for Cone
};

struct EdgeInspectionInfo {
    int edgeIndex = 1; // 1-based
    AnalyticCurveKind kind = AnalyticCurveKind::Other;
    double lengthMm = 0.0;
    Vec3 startPt{0.0, 0.0, 0.0};
    Vec3 midPt{0.0, 0.0, 0.0};
    Vec3 endPt{0.0, 0.0, 0.0};
    Vec3 midTangent{1.0, 0.0, 0.0};
    Vec3 centerPt{0.0, 0.0, 0.0}; // Populated for Circle / Arc / Ellipse
    Vec3 axisDir{0.0, 0.0, 1.0};
    double radius = 0.0;
    bool closed = false;
};

struct FaceQuickInfo {
    int faceIndex = 1;
    AnalyticSurfaceKind kind = AnalyticSurfaceKind::Other;
    Vec3 samplePoint{0.0, 0.0, 0.0};
    Vec3 outwardNormal{0.0, 0.0, 1.0};
    CoordinateSystem localFrame;
    double radius = 0.0;
    double semiAngleRad = 0.0;
    double uMid = 0.0;
    double vMid = 0.0;
    int uDegree = 0;
    int vDegree = 0;
    int uPoles = 0;
    int vPoles = 0;
};

struct FaceLocalSample {
    bool valid = false;
    Vec3 pointOnFace{0.0, 0.0, 0.0};
    Vec2 uv{0.0, 0.0};
    Vec3 outwardNormal{0.0, 0.0, 1.0};
    Vec3 uTangent{1.0, 0.0, 0.0};
    Vec3 vTangent{0.0, 1.0, 0.0};
    bool hasCurvature = false;
    double minCurvatureRadiusMm = 0.0; // Smaller |R|, positive for convex, zero for flat
    double maxCurvatureRadiusMm = 0.0; // Larger |R| (zero denotes infinite radius)
    double meanCurvatureInvMm = 0.0;
    double gaussianCurvatureInvMm2 = 0.0;
};

// Industrial B-Rep body backed by OpenCASCADE 8.0 TopoDS_Shape
class BrepBody {
public:
    BrepBody();
    explicit BrepBody(const TopoDS_Shape& shape);
    BrepBody(const BrepBody& other);
    BrepBody(BrepBody&& other) noexcept;
    BrepBody& operator=(const BrepBody& other);
    BrepBody& operator=(BrepBody&& other) noexcept;
    ~BrepBody();

    [[nodiscard]] bool isNull() const noexcept;
    [[nodiscard]] bool isValidSolid() const;
    [[nodiscard]] bool isSheetBody() const; // Open shell or single face without closed solid
    [[nodiscard]] bool isTriangulationOnlyMesh() const noexcept;

    [[nodiscard]] const TopoDS_Shape& shape() const;
    void setShape(const TopoDS_Shape& shape);
    [[nodiscard]] std::uint64_t shapeRevisionId() const noexcept;

    [[nodiscard]] int solidCount() const;
    [[nodiscard]] int shellCount() const;
    [[nodiscard]] int faceCount() const;
    [[nodiscard]] int edgeCount() const;
    [[nodiscard]] int vertexCount() const;

    [[nodiscard]] const TopoDS_Face& faceAt(int oneBasedIndex) const;
    [[nodiscard]] const TopoDS_Edge& edgeAt(int oneBasedIndex) const;
    [[nodiscard]] const TopoDS_Vertex& vertexAt(int oneBasedIndex) const;

    [[nodiscard]] FaceInspectionInfo inspectFace(int oneBasedIndex) const;
    [[nodiscard]] FaceQuickInfo inspectFaceFast(int oneBasedIndex) const;
    [[nodiscard]] FaceInspectionInfo inspectFaceExact(int oneBasedIndex) const;
    [[nodiscard]] FaceLocalSample sampleFaceAtPoint(int oneBasedIndex, const Vec3& localPoint,
                                                    std::optional<Vec2> uvHint = std::nullopt) const;
    [[nodiscard]] EdgeInspectionInfo inspectEdge(int oneBasedIndex) const;
    [[nodiscard]] Vec3 curveTangentAtPoint(int oneBasedEdgeIndex, const Vec3& localPoint) const;
    [[nodiscard]] int adjacentFaceCountForEdge(int oneBasedEdgeIndex) const;
    [[nodiscard]] Vec3 vertexPoint(int oneBasedIndex) const;

    // Selection Intent Chains (NX Tangent Edges / Face Boundary Edges / Tangent Faces)
    [[nodiscard]] std::vector<int> tangentEdgeChain(int seedEdgeIndex, double angleTolDeg = 0.5) const;
    [[nodiscard]] std::vector<int> faceBoundaryEdges(int faceIndex) const;
    [[nodiscard]] std::vector<int> tangentFaceChain(int seedFaceIndex, double angleTolDeg = 0.5) const;
    [[nodiscard]] std::vector<int> selectFacesByRule(FaceSelectionRule rule, int seedFaceIndex,
                                                     double angleTolDeg = 0.5) const;
    [[nodiscard]] std::vector<int> connectedEdgeChain(int seedEdgeIndex, bool stopAtIntersection = true,
                                                      double maxCornerDeg = 180.0) const;

    // Topological Naming creation & resilient re-binding across feature rebuilds
    [[nodiscard]] TopoRef makeFaceRef(int oneBasedFaceIndex, SafeTag ownerFeature = kNullTag) const;
    [[nodiscard]] TopoRef makeEdgeRef(int oneBasedEdgeIndex, SafeTag ownerFeature = kNullTag) const;
    [[nodiscard]] TopoRef makeVertexRef(int oneBasedVertexIndex, SafeTag ownerFeature = kNullTag) const;
    [[nodiscard]] int resolveFaceRef(const TopoRef& ref) const;
    [[nodiscard]] int resolveEdgeRef(const TopoRef& ref) const;
    [[nodiscard]] int resolveVertexRef(const TopoRef& ref) const;

    [[nodiscard]] BoundingBox3D boundingBox() const;
    [[nodiscard]] Result<BrepBody> tryTransformed(const RigidTransform& xf) const;
    [[nodiscard]] BrepBody transformed(const RigidTransform& xf) const;

    // Native BREP string serialization for .ugnx archive & fast Undo snapshots
    [[nodiscard]] std::string toBrepString() const;
    static Result<BrepBody> fromBrepString(const std::string& brepData);

private:
    friend class Tessellator;
    FaceInspectionInfo inspectFaceProperties(int oneBasedIndex, bool exact) const;
    struct Impl;
    std::shared_ptr<Impl> impl_;
};

} // namespace ugnx
