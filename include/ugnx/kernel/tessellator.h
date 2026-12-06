#pragma once

#include "ugnx/core/types.h"
#include "ugnx/kernel/brep_body.h"
#include <cstdint>
#include <memory>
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

struct RenderMesh {
    std::vector<MeshVertex> vertices;
    std::vector<std::uint32_t> indices; // 3 per triangle
    std::vector<EdgePolyline> edges;
    BoundingBox3D bounds;

    [[nodiscard]] std::size_t triangleCount() const noexcept { return indices.size() / 3; }
    [[nodiscard]] bool empty() const noexcept { return indices.empty() && edges.empty(); }
};

struct TessellationOptions {
    double linearDeflectionMm = 0.08;
    double angularDeflectionRad = 0.20; // ~11.5 deg smooth normals
    bool relativeToSize = false;
};

struct Ray3D {
    Vec3 origin;
    Vec3 direction; // unit vector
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
};

class Tessellator {
public:
    static RenderMesh tessellate(const BrepBody& body, const TessellationOptions& opts = {});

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
        bool allowVertices = true);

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
        bool allowVertices = true);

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
