#pragma once

#include "ugnx/core/types.h"
#include "ugnx/kernel/brep_body.h"
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

namespace ugnx {

struct MeshVertex {
    float px = 0.0f, py = 0.0f, pz = 0.0f;
    float nx = 0.0f, ny = 0.0f, nz = 1.0f;
    float u = 0.0f, v = 0.0f;
    float scalarField = 0.0f;   // Used for Draft / Thickness / Curvature / Deviation heatmaps
    std::int32_t faceIndex = 0; // 1-based B-Rep face index
};

struct EdgePolyline {
    int edgeIndex = 1; // 1-based B-Rep edge index
    bool isSharpOrBoundary = true;
    bool isSeam = false;
    std::vector<Vec3> points;
};

struct RenderMeshAccel;

struct FaceTriRange {
    std::uint32_t firstIndex = 0;
    std::uint32_t indexCount = 0;
    BoundingBox3D bounds;
    double meshAreaMm2 = 0.0;
    Vec3 meshCentroid{0.0, 0.0, 0.0};
};

struct RenderMesh {
    std::vector<MeshVertex> vertices;
    std::vector<std::uint32_t> indices; // 3 per triangle
    std::vector<EdgePolyline> edges;
    BoundingBox3D bounds;
    std::uint64_t meshRevisionId = 0;
    std::vector<FaceTriRange> faceRanges; // Indexed by 1-based B-Rep face index
    mutable std::shared_ptr<const RenderMeshAccel> accel;

    void bumpRevision() noexcept;
    static std::uint64_t nextRevisionId() noexcept;

    [[nodiscard]] std::size_t triangleCount() const noexcept { return indices.size() / 3; }
    [[nodiscard]] bool empty() const noexcept { return indices.empty() && edges.empty(); }

    std::uint64_t scalarRevisionId = 0;
    std::vector<std::uint8_t> scalarValidMask{}; // Empty = all valid, otherwise 1 = valid, 0 = unknown.
    void bumpScalarRevision() noexcept;
    static std::uint64_t accelBuildCount() noexcept;
    static void resetAccelBuildCount() noexcept;
};

struct TessellationOptions {
    double linearDeflectionMm = 0.08;
    double angularDeflectionRad = 0.20; // ~11.5 deg smooth normals
    bool relativeToSize = false;
    bool autoAdaptiveForLargeBodies = true;
};

struct Ray3D {
    Vec3 origin;
    Vec3 direction; // unit vector
};

struct PickClipPlane {
    Vec3 origin{0.0, 0.0, 0.0};
    Vec3 normal{0.0, 0.0, 1.0}; // Keep P iff (P - origin).dot(normal) <= tolerance.
    double tolerance = 1e-4;
};

enum class PointSnapMode {
    AutoInfer,
    Endpoint,
    Midpoint,
    ArcCenter,
    Quadrant,
    FacePoint,
    Intersection,
};

struct PickHit {
    SafeTag objectTag = kNullTag;
    SubshapeKind kind = SubshapeKind::Face;
    int subshapeIndex = 0; // 1-based faceIndex, edgeIndex, or vertexIndex
    double distanceAlongRay = 1e30;
    double screenDistancePx = 0.0;
    Vec3 hitPoint{0.0, 0.0, 0.0};
    Vec3 hitNormal{0.0, 0.0, 1.0};
    std::string displayLabel; // For Quick Pick list, e.g. "拉伸(2) - 圆柱面 #4"
    SafeTag componentInstanceTag = kNullTag;
    Vec2 hitUV{0.0, 0.0};
    bool hasHitUV = false;
};

class Tessellator {
public:
    static TessellationOptions recommendedOptions(const BrepBody& body);
    static void rebuildSpatialIndex(RenderMesh& mesh);
    static RenderMesh tessellate(const BrepBody& body, const TessellationOptions& opts = {});

    // Local-space triangle queries reuse the picking BVH. distanceAlongRay is
    // the Euclidean distance from the query point or from the ray origin.
    static std::optional<PickHit> nearestMeshPoint(
        const RenderMesh& mesh, const Vec3& point, double maxDistanceMm);
    static std::optional<PickHit> firstOpposingMeshHit(
        const RenderMesh& mesh, const Ray3D& ray, double minDistanceMm, double maxDistanceMm,
        bool invertNormals = false);

    // BVH-accelerated 3D ray picking supporting Face, Edge, Vertex & overlapping Quick Pick candidates
    static std::vector<PickHit> pickBody(
        SafeTag objectTag,
        const std::string& objectName,
        const BrepBody& body,
        const RenderMesh& mesh,
        const Ray3D& worldRay,
        double worldPickRadiusMm,
        bool allowFaces = true,
        bool allowEdges = true,
        bool allowVertices = true,
        const std::vector<PickClipPlane>& worldClipPlanes = {},
        double rayTMin = 0.0);

    // Transformed picking for Assembly components & moved bodies
    static std::vector<PickHit> pickBodyTransformed(
        SafeTag objectTag,
        SafeTag componentInstanceTag,
        const std::string& objectName,
        const BrepBody& body,
        const RenderMesh& mesh,
        const RigidTransform& worldXf,
        const Ray3D& worldRay,
        double worldPickRadiusMm,
        bool allowFaces = true,
        bool allowEdges = true,
        bool allowVertices = true,
        const std::vector<PickClipPlane>& worldClipPlanes = {},
        double rayTMin = 0.0);

    // Exact 3D Point Constructor / Snap resolver on a picked entity
    static Vec3 snapPointOnHit(
        const BrepBody& body,
        const PickHit& hit,
        PointSnapMode snapMode,
        const RigidTransform& worldXf = RigidTransform::identity(),
        std::string* snapBadgeOut = nullptr);

    // True B-Rep Boolean Planar Section Cap Mesh + Section Contour Edges for Dynamic Sectioning!
    static RenderMesh computeSectionCapMesh(
        const BrepBody& body,
        const CoordinateSystem& clipPlane,
        const RigidTransform& worldXf = RigidTransform::identity());
};

} // namespace ugnx
