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

struct FlatPatternResult {
    BrepBody unfoldedSolid3D;
    std::vector<std::vector<Vec2>> outerAndCutoutPolylinesMm;
    std::vector<FlatPatternBendLine> bendLines;
    double blankWidthMm = 0.0;
    double blankHeightMm = 0.0;
    double totalCutPerimeterMm = 0.0;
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
};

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
};

} // namespace ugnx
