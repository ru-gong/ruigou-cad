#pragma once

#include "ugnx/core/expression.h"
#include "ugnx/core/types.h"
#include "ugnx/kernel/brep_body.h"
#include <vector>

namespace ugnx {

struct NurbsControlGrid {
    int uCount = 0;
    int vCount = 0;
    std::vector<Vec3> poles; // Row-major [u * vCount + v], size == uCount * vCount
};

// 3D Curves & Shape Studio Freeform Surface Operations (mirrors UFX_CURVE + FF_* in nx-research)
class CurveSurfaceOps {
public:
    // 3D Curves
    static Result<BrepBody> makeLine3D(const Vec3& p1, const Vec3& p2);
    static Result<BrepBody> makeArc3Points(const Vec3& p1, const Vec3& pMid, const Vec3& p2);
    static Result<BrepBody> makeCircle3D(const CoordinateSystem& csys, double radiusMm);

    static Result<BrepBody> makeStudioSplineThroughPoints(
        const std::vector<Vec3>& points,
        bool closed = false,
        const std::optional<Vec3>& startTangent = std::nullopt,
        const std::optional<Vec3>& endTangent = std::nullopt);

    static Result<BrepBody> makeHelix(
        const CoordinateSystem& axisCsys,
        double radiusStartMm,
        double radiusEndMm,
        double pitchMm,
        double turns,
        bool rightHanded = true);

    static Result<BrepBody> makeBridgeCurve(
        const BrepBody& curveA,
        bool atEndOfA,
        const BrepBody& curveB,
        bool atStartOfB,
        double tangentMagnitudeScale = 1.0);

    static Result<BrepBody> projectCurveOntoBody(
        const BrepBody& wireOrEdge,
        const BrepBody& targetSurfaceOrSolid,
        const Vec3& projectionDir);

    static Result<BrepBody> intersectionCurve(
        const BrepBody& bodyA,
        const BrepBody& bodyB);

    // Freeform Surfaces
    static Result<BrepBody> makeBoundedPlane(const BrepBody& closedPlanarWire);
    static Result<BrepBody> makeExtrudedSheet(const BrepBody& sectionWire, const Vec3& dir, double lengthMm);
    static Result<BrepBody> makeRevolvedSheet(const BrepBody& sectionWire, const Vec3& axisOrigin, const Vec3& axisDir, double angleDeg);
    static Result<BrepBody> makeRuledSurface(const BrepBody& wire1, const BrepBody& wire2);
    static Result<BrepBody> makeThroughCurvesSurface(const std::vector<BrepBody>& sectionWires, bool smooth = true);

    // Coons / Plate N-Sided & Curve-Network Surface (BRepOffsetAPI_MakeFilling)
    static Result<BrepBody> makeNSidedFillSurface(
        const std::vector<BrepBody>& boundaryEdgesOrWires,
        const std::vector<Vec3>& guideThroughPoints = {});

    static Result<BrepBody> offsetSurface(const BrepBody& sheetBody, double offsetMm);
    static Result<BrepBody> extendSheetUniform(const BrepBody& sheetBody, double extensionLengthMm);
    static Result<BrepBody> trimSheetByWireOrPlane(
        const BrepBody& sheetBody,
        const CoordinateSystem& trimPlane,
        bool keepPositiveNormalSide = true);

    // Sew multiple sheets into a single shell or watertight solid (BRepBuilderAPI_Sewing)
    static Result<BrepBody> sewSheets(
        const std::vector<BrepBody>& sheets,
        double sewingToleranceMm = 0.02,
        bool tryPromoteToWatertightSolid = true);

    // Thicken a sheet body into a watertight solid
    static Result<BrepBody> thickenSheet(
        const BrepBody& sheetBody,
        double thickness1Mm,
        double thickness2Mm = 0.0);

    // Extended 3D curves
    static Result<std::vector<Vec3>> samplePointsAlongCurve(const BrepBody& curveOrEdge, int pointCount);

    static Result<BrepBody> makeLawCurve(
        const std::string& xtFormula,
        const std::string& ytFormula,
        const std::string& ztFormula,
        double tStart = 0.0,
        double tEnd = 1.0,
        int sampleCount = 96,
        const ExpressionTable* baseExpressions = nullptr,
        const CoordinateSystem& csys = CoordinateSystem::worldXY());

    static Result<BrepBody> makeCombinedProjectionCurve(
        const BrepBody& wireA,
        const Vec3& dirA,
        const BrepBody& wireB,
        const Vec3& dirB);

    // Accept local XY or the tangent plane x = R. Unwrap returns (R, R * theta, z).
    static Result<BrepBody> wrapCurveOntoCylinder(
        const BrepBody& planarWireOrEdge,
        const CoordinateSystem& cylinderAxisFrame,
        double cylinderRadiusMm);

    static Result<BrepBody> unwrapCurveFromCylinder(
        const BrepBody& cylindricalWireOrEdge,
        const CoordinateSystem& cylinderAxisFrame,
        double cylinderRadiusMm);

    static Result<BrepBody> makeCompositeCurve(const std::vector<BrepBody>& curvesOrEdges);

    // uDirection selects UIso (constant U). Holes may split a station into several edges.
    static Result<std::vector<BrepBody>> extractIsoparametricCurves(
        const BrepBody& body,
        int faceIndex,
        bool uDirection,
        int count = 5);

    // Extended Class-A freeform surfaces
    static Result<BrepBody> makeThroughCurveMesh(
        const std::vector<BrepBody>& primaryUCurves,
        const std::vector<BrepBody>& crossVCurves,
        const BrepBody* startTangentSupportFace = nullptr,
        const BrepBody* endTangentSupportFace = nullptr);

    static Result<BrepBody> makeBridgeSurface(
        const BrepBody& bodyA, int faceIndexA, int edgeIndexA,
        const BrepBody& bodyB, int faceIndexB, int edgeIndexB,
        double tangentMagnitude = 1.0);

    static Result<BrepBody> trimSheetByTool(
        const BrepBody& targetSheet,
        const BrepBody& trimmingCurveOrSheet,
        const Vec3& projectionDir = {0.0, 0.0, 1.0},
        bool keepFirstRegion = true);

    static Result<BrepBody> untrimSheet(const BrepBody& sheetOrBody, int faceIndex = 1);

    static Result<std::vector<BrepBody>> unsewIntoSheets(
        const BrepBody& body,
        const std::vector<int>& selectedFaceIndices = {});

    static Result<BrepBody> makeMultiGuideSweep(
        const BrepBody& sectionWire,
        const BrepBody& guideWire1,
        const BrepBody* guideWire2 = nullptr,
        bool makeSolid = false);

    static Result<NurbsControlGrid> extractFaceNurbsPoles(const BrepBody& body, int faceIndex = 1);
    static Result<BrepBody> updateFaceFromNurbsPoles(
        const BrepBody& body,
        int faceIndex,
        const NurbsControlGrid& modifiedGrid);
};

} // namespace ugnx
