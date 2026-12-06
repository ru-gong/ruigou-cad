#pragma once

#include "ugnx/core/material.h"
#include "ugnx/core/types.h"
#include "ugnx/kernel/brep_body.h"
#include "ugnx/kernel/tessellator.h"
#include <optional>
#include <string>
#include <vector>

namespace ugnx {

struct SingleEntityMeasurement {
    SubshapeKind kind = SubshapeKind::Solid;
    std::string summaryTitleZh;
    double lengthOrPerimeterMm = 0.0;
    double areaMm2 = 0.0;
    double volumeMm3 = 0.0;
    double massKg = 0.0;
    double radiusMm = 0.0;
    double diameterMm = 0.0;
    Vec3 keyPoint{0.0, 0.0, 0.0};          // Vertex / Edge mid / Arc center / Face centroid / Body COG
    Vec3 directionOrNormal{0.0, 0.0, 1.0}; // Face normal / Cylinder axis / Edge tangent
    bool hasDiameter = false;
    MassProperties fullMassProps;
};

struct DistanceMeasurement {
    double minDistanceMm = 0.0;
    Vec3 pointOnA{0.0, 0.0, 0.0};
    Vec3 pointOnB{0.0, 0.0, 0.0};
    Vec3 deltaXYZ{0.0, 0.0, 0.0};
    double angleBetweenNormalsOrAxesDeg = 0.0;

    // Extended Dual-Entity Engineering Readout (Hole/Cylinder Axis Center-to-Center, Parallelism, Coaxiality)
    bool hasAxisOrCenterDistance = false;
    double centerOrAxisDistanceMm = 0.0;
    Vec3 centerPointA{0.0, 0.0, 0.0};
    Vec3 centerPointB{0.0, 0.0, 0.0};
    bool isParallel = false;
    bool isConcentricOrCoaxial = false;
    std::string relationSummaryZh;
};

struct InterferencePair {
    SafeTag bodyATag = kNullTag;
    SafeTag bodyBTag = kNullTag;
    std::string bodyAName;
    std::string bodyBName;
    bool interferes = false;
    double interferenceVolumeMm3 = 0.0;
    double minClearanceMm = 0.0;
    BrepBody interferenceVolumeBody; // Highlighted in bright red in 3D viewport!
};

struct ScalarFieldStats {
    double minValue = 0.0;
    double maxValue = 0.0;
    double meanValue = 0.0;
    std::string unitLabel;
};

struct CurvatureCombTooth {
    Vec3 curvePoint;
    Vec3 combTipPoint;
    double curvatureInvMm = 0.0;
};

struct SectionInertiaReport {
    bool valid = false;
    double areaMm2 = 0.0;
    double perimeterMm = 0.0;
    Vec2 centroidUV{0.0, 0.0};
    Vec3 centroidWorld{0.0, 0.0, 0.0};
    // Second moments of area about centroidal UV axes (mm^4)
    double IxxMm4 = 0.0; // Integral(y^2 dA) — bending about U/X axis
    double IyyMm4 = 0.0; // Integral(x^2 dA) — bending about V/Y axis
    double IxyMm4 = 0.0; // Product of inertia Integral(x*y dA)
    double polarJzMm4 = 0.0; // Ixx + Iyy
    // Principal moments & orientation
    double ImaxPrincipalMm4 = 0.0;
    double IminPrincipalMm4 = 0.0;
    double principalAngleDeg = 0.0;
    // Elastic section moduli Wx = Ixx / y_max, Wy = Iyy / x_max (mm^3) & Radii of gyration rx, ry (mm)
    double sectionModulusWxMm3 = 0.0;
    double sectionModulusWyMm3 = 0.0;
    double radiusOfGyrationRxMm = 0.0;
    double radiusOfGyrationRyMm = 0.0;
    BrepBody sectionFaceBody; // Planar section face used for calculation & 3D preview!
};

struct GeometryDefectItem {
    enum class DefectKind {
        InvalidTopology,
        OpenFreeEdge,
        TinySliverEdge,
        TinySliverFace,
        SelfIntersection,
    } kind = DefectKind::TinySliverEdge;
    SubshapeKind subshapeKind = SubshapeKind::Edge;
    int subshapeIndex = 1;
    Vec3 locationWorld{0.0, 0.0, 0.0};
    double metricValue = 0.0; // e.g. edge length in mm or face area in mm^2
    std::string descriptionZh;
};

struct ExamineGeometryReport {
    bool passedClean = true;
    bool bRepCheckValid = true;
    bool isClosedWatertightSolid = false;
    int openFreeEdgeCount = 0;
    int tinyEdgeCount = 0;
    int tinyFaceCount = 0;
    int invalidShapeCount = 0;
    std::vector<GeometryDefectItem> defects;
    std::string summaryReportZh;
};

struct MinimumRadiusReport {
    bool foundConcave = false;
    double minConcaveRadiusMm = 0.0;
    double maxRecommendedEndmillDiaMm = 0.0; // 2 * minConcaveRadiusMm
    int minConcaveFaceIndex = 0;
    Vec3 minConcavePointWorld{0.0, 0.0, 0.0};
    double minOverallRadiusMm = 0.0;
    int minOverallFaceIndex = 0;
    std::string summaryZh;
};

class AnalysisOps {
public:
    // Exact BRepGProp volume, area, COG, inertia tensor & mass from EngineeringMaterial density
    static MassProperties computeMassProperties(
        const BrepBody& body,
        const EngineeringMaterial& material = MaterialLibrary::defaultMaterial());

    // Exact BRepExtrema_DistShapeShape minimum distance between bodies or subshapes
    static Result<DistanceMeasurement> measureDistance(
        const BrepBody& bodyA,
        SubshapeKind kindA,
        int indexA,
        const BrepBody& bodyB,
        SubshapeKind kindB,
        int indexB);

    // Rich Single-Object Inspection (Face / Edge / Vertex / Solid Body) with world transform
    static SingleEntityMeasurement inspectSingleEntity(
        const BrepBody& body,
        const TopoRef& ref,
        const EngineeringMaterial& material = MaterialLibrary::defaultMaterial(),
        const RigidTransform& worldXf = RigidTransform::identity());

    // Rich Dual-Object Measurement (Min Distance + ΔX/ΔY/ΔZ + Hole/Cylinder Center Distance + Angle)
    static Result<DistanceMeasurement> measureBetweenRefs(
        const BrepBody& bodyA,
        const TopoRef& refA,
        const BrepBody& bodyB,
        const TopoRef& refB,
        const RigidTransform& xfA = RigidTransform::identity(),
        const RigidTransform& xfB = RigidTransform::identity());

    // Assembly / Multi-body clearance & exact boolean intersection interference check
    static InterferencePair checkInterference(
        SafeTag tagA, const std::string& nameA, const BrepBody& bodyA,
        SafeTag tagB, const std::string& nameB, const BrepBody& bodyB);

    // Populates RenderMesh::vertices[*].scalarField for 3D Viewport Color Heatmaps!
    static ScalarFieldStats computeDraftAngleMap(
        const BrepBody& body,
        RenderMesh& meshInOut,
        const Vec3& pullDirection);

    static ScalarFieldStats computeWallThicknessMap(
        const BrepBody& body,
        RenderMesh& meshInOut,
        double maxSearchThicknessMm = 50.0);

    static ScalarFieldStats computeSurfaceCurvatureMap(
        const BrepBody& body,
        RenderMesh& meshInOut,
        bool gaussianCurvature = false); // false = Mean Curvature H, true = Gaussian K

    static ScalarFieldStats computeBodyDeviationMap(
        const BrepBody& referenceBody,
        const BrepBody& comparedBody,
        RenderMesh& comparedMeshInOut);

    // Generates 3D Curvature Comb spikes along a B-Rep edge
    static std::vector<CurvatureCombTooth> computeEdgeCurvatureComb(
        const BrepBody& body,
        int edgeIndex,
        int sampleCount = 64,
        double combScaleFactor = 200.0);

    // 1. 2D / Planar Section Inertia Analysis (accepts a planar face index on body, a planar profile BrepBody, OR slices a 3D solid by sectionPlane!)
    static Result<SectionInertiaReport> computeSectionInertia(
        const BrepBody& body,
        int planarFaceIndex = 0,
        const std::optional<CoordinateSystem>& slicePlane = std::nullopt);

    // 2. Examine Geometry (BRepCheck_Analyzer + ShapeAnalysis_Shell/FreeBounds + Sliver Edge/Face & Self-Intersection Check!)
    static ExamineGeometryReport examineGeometry(
        const BrepBody& body,
        double tinyEdgeThresholdMm = 0.05,
        double tinyFaceAreaThresholdMm2 = 0.02);

    // 3. Minimum Concave Fillet / Corner Radius Check (for CNC endmill tool clearance!)
    static MinimumRadiusReport computeMinimumRadiusCheck(const BrepBody& body);
};

} // namespace ugnx
