#pragma once

#include "ugnx/core/expression.h"
#include "ugnx/kernel/brep_body.h"
#include "ugnx/sketch/sketch_entities.h"
#include <string>
#include <vector>

namespace ugnx {

struct SketchSolveReport {
    SketchDofState state = SketchDofState::UnderConstrained;
    int remainingDof = 0;
    int redundantOrConflictingCount = 0;
    int iterations = 0;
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

class SketchSolverAndTools {
public:
    // Nonlinear Sparse Levenberg-Marquardt + QR Rank DOF Diagnosis Solver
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
