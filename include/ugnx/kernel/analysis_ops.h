#pragma once

#include "ugnx/core/material.h"
#include "ugnx/core/types.h"
#include "ugnx/kernel/brep_body.h"
#include "ugnx/kernel/tessellator.h"
#include <optional>
#include <string>
#include <utility>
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
    SafeTag subBodyATag = kNullTag;
    SafeTag subBodyBTag = kNullTag;
    bool belowRequiredClearance = false;
    bool isContact = false;
    bool checkFailed = false;
    std::string diagnostic{};
};

struct ScalarFieldStats {
    double minValue = 0.0;
    double maxValue = 0.0;
    double meanValue = 0.0;
    std::string unitLabel;
    int validSampleCount = 0;
    int unknownSampleCount = 0;
    double totalAreaMm2 = 0.0;
    double validAreaMm2 = 0.0;
    double unknownAreaMm2 = 0.0;
    double coverageRatio = 0.0;
    double areaWeightedMean = 0.0;
    double areaWeightedStdDev = 0.0;
    double rmsValue = 0.0;
    double p95Value = 0.0;
    double belowThresholdAreaMm2 = 0.0;
    double aboveThresholdAreaMm2 = 0.0;
    Vec3 minSamplePoint{0.0, 0.0, 0.0};
    Vec3 maxSamplePoint{0.0, 0.0, 0.0};
};

enum class WallThicknessMethod {
    NormalRay,
    DirectionalRay,
    InscribedRollingBall,
};

struct MoldUndercutReport {
    ScalarFieldStats draftStats;
    int occludedSampleCount = 0;
    double occludedAreaMm2 = 0.0;
    double totalEvaluatedAreaMm2 = 0.0;
    std::vector<int> undercutFaceIndices{}; // 1-based faces with pull-direction occlusion
};

struct WeightedBodyMassInput {
    BrepBody body;
    EngineeringMaterial material;
    RigidTransform worldTransform = RigidTransform::identity();
};

struct BidirectionalDeviationReport;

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
    BrepBody sectionFaceBody; // Material faces, or contour edges only for a zero-area slice.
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

enum class UgVectorMethod {
    Inferred, TwoPoints, PointAndSurface, FaceNormal, CurveOrAxis, PrincipalAxis, ByCoefficients
};

struct ResolvedEntityInput {
    const BrepBody* body = nullptr;
    const RenderMesh* mesh = nullptr;
    TopoRef ref; // exactPickPoint is in world coordinates; pickUV belongs to the prototype face.
    RigidTransform worldXf = RigidTransform::identity();
    std::string displayName;
    bool isDatumPlane = false;
    CoordinateSystem datumFrame = CoordinateSystem::worldXY(); // World frame of the datum.
    bool isDatumAxis = false; // datumFrame.zAxis is the selected world axis.
};

struct UgVectorSpec {
    UgVectorMethod method = UgVectorMethod::Inferred;
    int principalAxisIndex = 4;
    bool useWcsAxes = true;
    Vec3 customIJK{0, 0, 1};
    bool reversed = false;
    std::optional<ResolvedEntityInput> primaryRef;
    std::optional<ResolvedEntityInput> secondaryRef;
};

struct ResolvedVector3D {
    bool valid = false;
    Vec3 unitDir{0, 0, 1};
    Vec3 anchorWorld{};
    std::string summaryZh;
};

enum class DistanceMeasureSubtype { Minimum, Maximum, Projected, Perpendicular, CenterAxis, RadialLength };

struct ExtendedDistanceResult {
    DistanceMeasureSubtype subtype = DistanceMeasureSubtype::Minimum;
    double primaryValueMm = 0, minDistanceMm = 0, maxDistanceMm = 0;
    double projectedDistanceMm = 0, signedProjectedMm = 0;
    bool hasProjection = false;
    Vec3 projectionDir{0, 0, 1};
    Vec3 pointA{}, pointB{}, projectedFootB{}, deltaAbs{}, deltaWcs{};
    bool hasAxisOrCenterDistance = false;
    double centerOrAxisDistanceMm = 0;
    Vec3 centerA{}, centerB{};
    bool hasRadiusOrLength = false;
    double radiusMm = 0, diameterMm = 0, curveOrPerimeterMm = 0, angleDeg = 0;
    std::string primaryLabelZh, relationSummaryZh;
};

enum class AngleMeasureMethod { TwoVectors, ThreePoints, TwoObjects };

struct AngleMeasureResult {
    double primaryAngleDeg = 0, innerAngleDeg = 0, supplementaryAngleDeg = 0, reflexAngleDeg = 0;
    bool hasProjectedAngle = false;
    double projectedAngleDeg = 0;
    Vec3 vertexWorld{}, dir1Unit{1, 0, 0}, dir2Unit{0, 1, 0}, anchor1World{}, anchor2World{};
    std::string summaryZh;
};

struct MultiBodyMeasureResult {
    int solidCount = 0, sheetCount = 0;
    bool isApproximateMesh = false;
    double volumeMm3 = 0, surfaceAreaMm2 = 0, densityKgPerM3 = 7850, massKg = 0, massGrams = 0;
    Vec3 centerOfGravityWorld{};
    BoundingBox3D worldBounds;
    std::array<double, 9> inertiaTensorKgMm2{};
    std::array<double, 3> principalMomentsKgMm2{};
    std::string summaryZh;
};

struct MultiFaceMeasureResult {
    int faceCount = 0;
    double totalAreaMm2 = 0, totalPerimeterMm = 0;
    AnalyticSurfaceKind primaryKind = AnalyticSurfaceKind::Other;
    std::string surfaceTypeZh;
    double analyticRadiusMm = 0, semiAngleDeg = 0;
    Vec3 samplePointWorld{}, normalWorld{0, 0, 1};
    double draftAngleDeg = 0;
    bool hasLocalCurvature = false;
    double minCurvatureRadiusMm = 0, maxCurvatureRadiusMm = 0, gaussianCurvature = 0, meanCurvature = 0;
};

struct MultiCurveMeasureResult {
    int edgeCount = 0;
    double totalLengthMm = 0;
    AnalyticCurveKind primaryKind = AnalyticCurveKind::Other;
    std::string curveTypeZh;
    bool hasRadius = false;
    double radiusMm = 0, diameterMm = 0;
    Vec3 centerWorld{}, startWorld{}, endWorld{};
    double chordLengthMm = 0, minCurvatureRadiusMm = 0;
};

struct PointExtremeMeasureResult {
    bool isExtremeMode = false;
    Vec3 pointAbs{}, pointWcs{}, directionWorld{1, 0, 0}, minExtremeWorld{}, maxExtremeWorld{};
    double minProjMm = 0, maxProjMm = 0, spanAlongDirMm = 0;
    std::string summaryZh;
};

class AnalysisOps {
public:
    // Exact BRepGProp volume, area, COG, inertia tensor & mass from EngineeringMaterial density
    static MassProperties computeMassProperties(
        const BrepBody& body,
        const EngineeringMaterial& material = MaterialLibrary::defaultMaterial());
    static MassProperties computeHeterogeneousMassProperties(const std::vector<WeightedBodyMassInput>& items);

    [[nodiscard]] static bool hasCachedMassProperties(const BrepBody& body) noexcept;
    static MassProperties computeFastMassProperties(const BrepBody& body, const RenderMesh& mesh,
        const EngineeringMaterial& material = MaterialLibrary::defaultMaterial(), bool* isApproximateOut = nullptr);

    static ResolvedVector3D resolveVector(const UgVectorSpec& spec,
        const CoordinateSystem& wcs = CoordinateSystem::worldXY());
    static Result<ExtendedDistanceResult> measureDistanceExtended(const ResolvedEntityInput& inputA,
        const std::optional<ResolvedEntityInput>& inputB, DistanceMeasureSubtype subtype,
        const std::optional<ResolvedVector3D>& projectionVec = std::nullopt,
        const CoordinateSystem& wcs = CoordinateSystem::worldXY());
    static Result<AngleMeasureResult> measureAngleExtended(AngleMeasureMethod method,
        const std::optional<ResolvedVector3D>& vec1, const std::optional<ResolvedVector3D>& vec2,
        const std::vector<ResolvedEntityInput>& pickedEntities, int quadrantMode = 0,
        const std::optional<Vec3>& projectionPlaneNormal = std::nullopt);
    static Result<MultiBodyMeasureResult> measureBodies(const std::vector<ResolvedEntityInput>& bodies,
        double densityKgPerM3, bool allowFastMeshApproximation = true);
    static Result<MultiFaceMeasureResult> measureFaces(const std::vector<ResolvedEntityInput>& faces,
        const Vec3& pullDirectionWorld = {0, 0, 1});
    static Result<MultiCurveMeasureResult> measureCurves(const std::vector<ResolvedEntityInput>& edges);
    static Result<PointExtremeMeasureResult> measurePointOrExtremes(bool extremeMode,
        const std::vector<ResolvedEntityInput>& targets, const ResolvedVector3D& extremeDir,
        const CoordinateSystem& wcs = CoordinateSystem::worldXY());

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
        SafeTag tagB, const std::string& nameB, const BrepBody& bodyB,
        double requiredClearanceMm = 0.0);

    // Populates RenderMesh::vertices[*].scalarField for 3D Viewport Color Heatmaps!
    static ScalarFieldStats computeDraftAngleMap(
        const BrepBody& body,
        RenderMesh& meshInOut,
        const Vec3& pullDirection,
        const RigidTransform& bodyWorldXf = RigidTransform::identity());

    static ScalarFieldStats computeWallThicknessMap(
        const BrepBody& body,
        RenderMesh& meshInOut,
        double maxSearchThicknessMm = 50.0);

    // DirectionalRay uses the material-facing sign of a body-local direction.
    // Rolling-ball values at sharp corners use incident facet interior samples.
    static ScalarFieldStats computeWallThicknessMap(
        const BrepBody& body,
        RenderMesh& meshInOut,
        double maxSearchDistMm,
        WallThicknessMethod method,
        const Vec3& customDirection = {0.0, 0.0, 1.0});

    // Retains draft angles in the scalar field. Occluded areas use four pull
    // samples per triangle and depend on the supplied mesh resolution.
    static MoldUndercutReport analyzeMoldUndercuts(
        const BrepBody& body,
        RenderMesh& meshInOut,
        const Vec3& pullDirectionWorld,
        const RigidTransform& bodyWorldXf = RigidTransform::identity());

    static ScalarFieldStats computeSurfaceCurvatureMap(
        const BrepBody& body,
        RenderMesh& meshInOut,
        bool gaussianCurvature = false); // false = Mean Curvature H, true = Gaussian K

    static ScalarFieldStats computeCurvatureMap(const BrepBody& body, RenderMesh& meshInOut,
                                                bool gaussianCurvature = false) {
        return computeSurfaceCurvatureMap(body, meshInOut, gaussianCurvature);
    }

    // Unsigned surface distances, sampled on the compared body.
    static ScalarFieldStats computeBodyDeviationMap(
        const BrepBody& referenceBody,
        const BrepBody& comparedBody,
        RenderMesh& comparedMeshInOut,
        double maxSearchDistMm = 50.0,
        double toleranceThresholdMm = 0.10);
    static ScalarFieldStats computeDeviationMap(
        const BrepBody& referenceBody, const BrepBody& comparedBody, RenderMesh& comparedMeshInOut,
        double maxSearchDistMm = 50.0, double toleranceThresholdMm = 0.10) {
        return computeBodyDeviationMap(referenceBody, comparedBody, comparedMeshInOut,
                                       maxSearchDistMm, toleranceThresholdMm);
    }
    static BidirectionalDeviationReport computeBidirectionalDeviation(
        const BrepBody& referenceA, const BrepBody& targetB, RenderMesh* targetBMeshOut = nullptr,
        double maxSearchDistMm = 50.0, double toleranceThresholdMm = 0.10);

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

    // Sum component sections in one frame. Supply the design-world pose of each occurrence.
    static SectionInertiaReport computeMultiBodySectionInertia(
        const std::vector<std::pair<BrepBody, RigidTransform>>& solidBodiesWorld,
        const CoordinateSystem& sectionPlaneWorld);

    // 2. Examine Geometry (BRepCheck_Analyzer + ShapeAnalysis_Shell/FreeBounds + Sliver Edge/Face & Self-Intersection Check!)
    static ExamineGeometryReport examineGeometry(
        const BrepBody& body,
        double tinyEdgeThresholdMm = 0.05,
        double tinyFaceAreaThresholdMm2 = 0.02);

    // 3. Minimum Concave Fillet / Corner Radius Check (for CNC endmill tool clearance!)
    static MinimumRadiusReport computeMinimumRadiusCheck(const BrepBody& body);
};

struct BidirectionalDeviationReport {
    ScalarFieldStats aToB;
    ScalarFieldStats bToA;
    double symmetricRmsMm = 0.0;
    double maxAbsDeviationMm = 0.0;
    bool valid = false;
    std::string message;
};

} // namespace ugnx
