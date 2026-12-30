#pragma once

#include "ugnx/core/expression.h"
#include "ugnx/kernel/brep_body.h"
#include "ugnx/sketch/sketch_entities.h"
#include <string>
#include <utility>
#include <vector>

namespace ugnx {

struct SketchSolveReport {
    SketchDofState state = SketchDofState::UnderConstrained;
    int remainingDof = 0;
    int redundantOrConflictingCount = 0;
    int iterations = 0; // Maximum LM iterations among independent components
    double maxResidual = 0.0;
    bool converged = true;
    std::vector<int> conflictingConstraintIds;
    std::vector<int> conflictingDimensionIds;
    std::string statusTextZh; // e.g. "草图完全约束" / "草图需要 2 个约束" / "草图存在过约束冲突"
};

enum class SketchSnapKind {
    None,
    Origin,
    Endpoint,
    Midpoint,
    Center,
    Quadrant,
    Intersection,
    PointOnCurve,
    Grid,
};

struct SketchSnapResult {
    SketchSnapKind kind = SketchSnapKind::None;
    Vec2 snappedUV{0.0, 0.0};
    int targetPointId = 0;
    int targetCurveId = 0;
    bool inferredHorizontal = false;
    bool inferredVertical = false;
    bool inferredTangent = false;
    bool inferredPerpendicular = false;
    Vec2 guideLineStartUV{0.0, 0.0};
    Vec2 guideLineEndUV{0.0, 0.0};
    std::string badgeLabel; // "端点", "中点", "圆心", "交点", "H", "V", "⊥", "T"
};

struct SketchClosedRegion {
    int regionId = 1;
    BrepBody planarFace;
    std::vector<Vec2> outerPolygonUV;
    std::vector<std::vector<Vec2>> holePolygonsUV;
    Vec2 interiorPointUV{0.0, 0.0};
    double areaMm2 = 0.0;
};

struct SketchRegionDetails {
    SketchClosedRegion region;
    // Canonical (source curve ID, reversed) pairs for the outer boundary, then
    // each hole. This key survives changes to the one-based display ordinal.
    using Boundary = std::vector<std::pair<int, bool>>;
    std::vector<Boundary> topologyKey;
};

struct SketchOpenEndDiagnostic {
    int pointId = 0;
    int curveId = 0;
    Vec2 posUV{0.0, 0.0};
    double nearestGapMm = 0.0;
};

class SketchSolverAndTools {
public:
    // Result.message reports open or invalid non-construction geometry, including
    // cases where other closed regions were successfully extracted.
    static Result<std::vector<SketchRegionDetails>> analyzeClosedRegions(const Sketch& sketch);
    static std::vector<SketchClosedRegion> extractClosedRegions(const Sketch& sketch);
    static Result<BrepBody> buildRegionProfileFace(const Sketch& sketch, const std::vector<int>& oneBasedRegionIds);
    static bool makeCorner(Sketch& sketch, int curveIdA, const Vec2& keepSideA, int curveIdB, const Vec2& keepSideB);
    static std::vector<int> patternLinear(Sketch& sketch, const std::vector<int>& curveIds,
        const Vec2& dir1UV, int count1, double pitch1Mm,
        const Vec2& dir2UV = {0.0, 1.0}, int count2 = 1, double pitch2Mm = 20.0);
    static std::vector<int> patternCircular(Sketch& sketch, const std::vector<int>& curveIds,
        const Vec2& centerUV, int totalCount, double spanAngleDeg = 360.0);
    static void transformCurves(Sketch& sketch, const std::vector<int>& curveIds, const Vec2& translationUV,
        const Vec2& pivotUV = {0.0, 0.0}, double rotateAngleRad = 0.0, double scaleFactor = 1.0);
    static std::vector<int> intersect3DBodyWithSketchPlane(Sketch& sketch, const BrepBody& body);
    static Result<int> importDxfIntoSketch(Sketch& sketch, const std::string& dxfFilePath, double scale = 1.0);
    static std::vector<SketchOpenEndDiagnostic> findOpenProfileEnds(const Sketch& sketch, double gapHintRadiusMm = 3.0);
    static std::vector<int> findMovableCurveIds(const Sketch& sketch);

    // Component-local Levenberg-Marquardt with QR rank diagnosis. A conflict
    // in any component preserves geometry and dimension values sketch-wide.
    static SketchSolveReport solve(Sketch& sketch, const ExpressionTable* expressions = nullptr);

    // Real-time Snap & Inferencing during interactive mouse drawing
    static SketchSnapResult snapCursor(
        const Sketch& sketch,
        const Vec2& rawCursorUV,
        double snapRadiusMm,
        const std::optional<Vec2>& strokeStartUV = std::nullopt,
        double gridSpacingMm = 0.0);

    // Real-time Snap including underlying 3D solid vertices, edges & circular hole centers!
    static SketchSnapResult snapCursorWith3DBackground(
        const Sketch& sketch,
        const Vec2& rawCursorUV,
        double snapRadiusMm,
        const std::vector<const BrepBody*>& backgroundBodies,
        const std::optional<Vec2>& strokeStartUV = std::nullopt,
        double gridSpacingMm = 0.0);

    // Interactive Sketch Editing Operations
    // Quick Trim: splits hit curve at intersections with all other sketch curves and removes the clicked sub-span!
    static bool quickTrimAt(Sketch& sketch, const Vec2& clickUV, double pickTolMm = 2.0);
    static bool quickExtendAt(Sketch& sketch, const Vec2& clickUV, double pickTolMm = 2.0);
    static Result<int> filletCorner(Sketch& sketch, int lineCurveA, int lineCurveB, double radiusMm);
    static Result<int> chamferCorner(Sketch& sketch, int lineCurveA, int lineCurveB, double dist1Mm, double dist2Mm);
    // Positive offsets expand closed paths and isolated circular arcs. Open
    // chains offset left along the first selected span's direction. A collapsed
    // or ambiguous path rejects the entire selection without inserting geometry.
    static std::vector<int> offsetChain(Sketch& sketch, const std::vector<int>& curveIds, double offsetMm);
    static std::vector<int> mirrorEntities(Sketch& sketch, const std::vector<int>& curveIds, int mirrorLineCurveId);
    static int project3DEdgeIntoSketch(Sketch& sketch, const BrepBody& body, int edgeIndex);
    static std::vector<int> project3DFaceLoopsIntoSketch(Sketch& sketch, const BrepBody& body, int faceIndex);

    // Interactive Geometric Constraint Application from 1 or 2 picked sketch entities ({id, isPoint})
    static Result<int> applyInteractiveConstraint(
        Sketch& sketch,
        SketchConstraintKind kind,
        const std::vector<std::pair<int, bool>>& pickedEntityIdAndIsPoint);
    static std::string constraintDisplayNameZh(SketchConstraintKind kind);

    // Converts non-construction Sketch curves into exact OCCT Planar Face(s) with automatic outer/inner hole island nesting,
    // or open/closed OCCT Wire(s) for Sweep/Revolve/Rib/Surface operations!
    static Result<BrepBody> buildProfileFaceOrWire(const Sketch& sketch, bool requireClosedFace = true);
    static std::vector<std::pair<Vec2, Vec2>> sampleCurveSegmentsForDisplay(const Sketch& sketch, int arcSubdiv = 48);
};

} // namespace ugnx
