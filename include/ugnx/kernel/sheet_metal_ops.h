#pragma once

#include "ugnx/core/types.h"
#include "ugnx/kernel/brep_body.h"
#include <string>
#include <vector>

namespace ugnx {

// Mirrors NX Sheet Metal (UFX_SMD) 3-state formed / unformed / flat-pattern pipeline
struct SheetMetalPreferences {
    double thicknessMm = 1.5;
    double innerBendRadiusMm = 1.5;
    double neutralKFactor = 0.44; // NX default K-factor
    double reliefWidthMm = 1.5;
    double reliefDepthMm = 2.0;
};

enum class FlangeInsetMode {
    MaterialInside,
    MaterialOutside,
    BendOutside,
};

struct FlangeSpec {
    std::string id;
    int edgeSideIndex = 0; // 0=+X, 1=+Y, 2=-X, 3=-Y or arbitrary base edge segment index
    Vec2 edgeStartUV;
    Vec2 edgeEndUV;
    double lengthMm = 25.0;
    double bendAngleDeg = 90.0; // Positive = UP (+Z), Negative = DOWN (-Z)
    double widthRatio = 1.0;    // 1.0 = Full Edge, <1.0 = Centered Tab Flange with auto reliefs
    FlangeInsetMode inset = FlangeInsetMode::MaterialInside;
    bool hasHem = false;
    double hemLengthMm = 6.0;
    bool hasJog = false;
    double jogOffsetMm = 8.0;
    int parentFlangeIndex = -1; // -1 attaches to the base tab, otherwise an earlier flange
    int parentEdgeSlot = 0;     // 0 distal tip, 1 start-side edge, 2 end-side edge
};

struct SheetSketchedBendSpec {
    Vec2 lineStartUV{-60.0, 0.0};
    Vec2 lineEndUV{60.0, 0.0};
    double bendAngleDeg = 45.0;
    bool bendPositiveSide = true; // Move the left side of the directed sketch line
};

struct ClosedCornerSpec {
    int flangeIndexA = 0;
    int flangeIndexB = 1;
    double gapMm = 0.5;
    bool overlapType = false;
};

struct BendSequenceStep {
    int stepNumber = 1;
    std::string bendId;
    int generationDepth = 1;
    double bendAngleDeg = 90.0;
    double innerRadiusMm = 1.5;
    double kFactor = 0.44;
    double bendAllowanceMm = 0.0;
    double bendDeductionMm = 0.0;
    double bendLengthMm = 0.0;
    std::string directionLabel;
};

struct SheetCutoutSpec {
    Vec2 centerUV{0.0, 0.0};
    bool circular = true;
    double diameterOrWidthMm = 8.0;
    double heightMm = 8.0;
};

struct SheetBeadOrDimpleSpec {
    enum class Kind { Dimple, Bead, Louver } kind = Kind::Dimple;
    Vec2 startUV{0.0, 0.0};
    Vec2 endUV{20.0, 0.0};
    double widthOrDiaMm = 10.0;
    double depthMm = 3.0;
};

struct FlatPatternBendLine {
    Vec2 startMm;
    Vec2 endMm;
    Vec2 tan1StartMm, tan1EndMm;
    Vec2 tan2StartMm, tan2EndMm;
    double bendAngleDeg = 90.0;
    double innerRadiusMm = 1.5;
    std::string callout; // e.g. "UP 90.0° R1.5"
};

enum class FlatCurveKind { Line, Arc, Circle };

struct FlatCurve2D {
    FlatCurveKind kind = FlatCurveKind::Line;
    Vec2 p1{0.0, 0.0};
    Vec2 p2{0.0, 0.0};
    Vec2 center{0.0, 0.0};
    double radiusMm = 0.0;
    // Angles measured CCW from +U. For clockwise wire traversal, DXF swaps the endpoints.
    double startAngleDeg = 0.0;
    double endAngleDeg = 360.0;
    bool ccw = true;
};

struct FlatContourLoop2D {
    bool isOuterBoundary = false;
    std::vector<FlatCurve2D> curves;
    std::vector<Vec2> sampledLoopMm;
};

struct FlatPatternResult {
    BrepBody unfoldedSolid3D;
    std::vector<std::vector<Vec2>> outerAndCutoutPolylinesMm;
    std::vector<FlatPatternBendLine> bendLines;
    double blankWidthMm = 0.0;
    double blankHeightMm = 0.0;
    double totalCutPerimeterMm = 0.0;
    BrepBody flatBody; // Same developed solid as unfoldedSolid3D, including downstream cuts.
    std::vector<FlatContourLoop2D> analyticLoops;
    std::vector<std::string> warnings;
};

struct SheetMetalPartModel {
    SheetMetalPreferences prefs;
    CoordinateSystem basePlane = CoordinateSystem::worldXY();
    std::vector<Vec2> baseTabPolygonUV; // Base Tab outer profile
    std::vector<FlangeSpec> flanges;
    std::vector<SheetCutoutSpec> cutouts;
    std::vector<SheetBeadOrDimpleSpec> formedFeatures;
    double breakCornerRadiusMm = 0.0;
    bool currentlyUnbent = false;
    std::vector<SheetSketchedBendSpec> sketchedBends;
    std::vector<ClosedCornerSpec> closedCorners;
    int activeBendReplayStep = -1; // Number of completed manufacturing steps, -1 for all
};

using SheetMetalModel = SheetMetalPartModel;

class SheetMetalOps {
public:
    // Bend allowance BA = angleRad * (R + K * T)
    static double computeBendAllowance(double bendAngleDeg, double innerRadiusMm, double thicknessMm, double kFactor);
    static double computeBendDeduction(double bendAngleDeg, double innerRadiusMm, double thicknessMm, double kFactor);

    // Builds the 3D formed (or unbent) watertight B-Rep sheet-metal solid
    static Result<BrepBody> buildSheetMetalBody(const SheetMetalPartModel& model);

    // Builds a Contour Flange from an open 2D polyline (auto-rounding sharp corners with innerBendRadius)
    static Result<BrepBody> makeContourFlange(
        const CoordinateSystem& sketchPlane,
        const std::vector<Vec2>& openChainUV,
        double widthMm,
        const SheetMetalPreferences& prefs);

    // Generates exact 1:1 unfolded Flat Pattern with bend centerlines, tangent lines & laser-cut blank dimensions
    static Result<FlatPatternResult> generateFlatPattern(const SheetMetalPartModel& model);
    static Result<FlatPatternResult> generateFlatPatternFromCurrentBody(
        const SheetMetalModel& model, const BrepBody* currentFormedBody);

    // Direct 3D Edge Picking: maps any picked straight thickness/plate edge on currentBody to a Flange or Hem!
    static Result<int> addFlangeOnPickedEdge(
        SheetMetalPartModel& model,
        const BrepBody& currentBody,
        int pickedEdgeIndex,
        double lengthMm,
        double bendAngleDeg,
        double widthRatio = 1.0,
        FlangeInsetMode inset = FlangeInsetMode::MaterialInside,
        bool addHem = false,
        double hemLengthMm = 6.0);

    static Vec2 projectWorldPickToSheetUV(const SheetMetalPartModel& model, const Vec3& worldPt);

    // Offset a parallel runout with two opposing bends on the selected edge.
    static Result<int> addJogOnPickedEdge(
        SheetMetalPartModel& model, const BrepBody& currentBody, int pickedEdgeIndex,
        double jogHeightOffsetMm, double runoutLengthMm = 18.0);

    // The directed line is extended across the tab and clipped to sheet material.
    static Result<int> addSketchedBend(
        SheetMetalPartModel& model, const Vec2& lineStartUV, const Vec2& lineEndUV,
        double bendAngleDeg = 45.0, bool bendPositiveSide = true);

    // Returns the zero-based corner index. Overlap carries flange A past flange B.
    static Result<int> applyClosedCorner(
        SheetMetalPartModel& model, int flangeIndexA, int flangeIndexB,
        double gapMm = 0.5, bool overlap = false);

    // Face and rip-edge indices use the one-based BrepBody topology numbering.
    static Result<SheetMetalPartModel> convertSolidToSheetMetal(
        const BrepBody& solidBody, int baseFaceIndex = 1,
        const std::vector<int>& ripEdgeIndices = {}, double overrideThicknessMm = 0.0,
        double kFactor = 0.44);

    // Manufacturing steps use the same one-based numbering as bend replay.
    static std::vector<BendSequenceStep> computeBendSequenceTable(const SheetMetalPartModel& model);
};

} // namespace ugnx
