#pragma once

#include "ugnx/core/material.h"
#include "ugnx/core/types.h"
#include "ugnx/kernel/brep_body.h"
#include "ugnx/kernel/tessellator.h"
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
};

} // namespace ugnx
