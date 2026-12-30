#pragma once

#include "ugnx/core/types.h"
#include "ugnx/kernel/brep_body.h"
#include <optional>
#include <string>
#include <vector>

namespace ugnx {

// All 19 NX Geometric Constraints from nx-research/09-pipelines/sketch-pipeline.md
enum class SketchConstraintKind {
    Coincident,
    PointOnCurve,
    Tangent,
    Concentric,
    Parallel,
    Perpendicular,
    Horizontal,
    Vertical,
    Collinear,
    Midpoint,
    EqualLength,
    EqualRadius,
    Symmetric,
    Fixed,
    ConstantAngle,
    ConstantLength,
    Slope,
    Uniform,
    NonUniform,
};

enum class SketchDimensionKind {
    HorizontalDistance,
    VerticalDistance,
    LinearParallel,
    PointToLinePerpendicular,
    Angular,
    Radius,
    Diameter,
    Perimeter,
};

enum class SketchDofState {
    FullyConstrained, // Green / Black in NX
    UnderConstrained, // Brown / Blue in NX
    OverConstrained,  // Red highlight in NX
};

struct SketchPointEntity {
    int id = 0;
    Vec2 pos{0.0, 0.0};
    bool fixed = false;
    bool construction = false;
};

enum class SketchCurveType {
    LineSegment, // p1 -> p2
    Circle,      // center p1 + radius
    Arc,         // center p1, start p2, end p3 (CCW from p2 to p3 around p1)
    Ellipse,     // center p1, majorAxisAngleRad, majorRadius, minorRadius
    Spline,      // control/interpolation point ids
};

struct SketchCurveEntity {
    int id = 0;
    SketchCurveType type = SketchCurveType::LineSegment;
    int p1 = 0;
    int p2 = 0;
    int p3 = 0;
    std::vector<int> splinePoints;
    double radius = 10.0;
    double minorRadius = 5.0;
    double rotationRad = 0.0;
    bool construction = false; // Dashed reference geometry
};

struct SketchConstraint {
    int id = 0;
    SketchConstraintKind kind = SketchConstraintKind::Coincident;
    int entityA = 0; // Point id or Curve id depending on kind
    int entityB = 0;
    int entityC = 0; // Symmetry axis curve id for Symmetric
    bool entityAIsPoint = true;
    bool entityBIsPoint = true;
    double auxValue = 0.0; // For ConstantAngle / ConstantLength / Slope
    bool conflicting = false;
};

struct SketchDimension {
    int id = 0;
    SketchDimensionKind kind = SketchDimensionKind::LinearParallel;
    int entityA = 0;
    int entityB = 0;
    bool entityAIsPoint = true;
    bool entityBIsPoint = true;
    double value = 20.0;          // Driven value in mm or deg
    std::string expressionName;   // Optional link to ExpressionTable (e.g. "p0" or "plate_width")
    std::string formulaText;      // e.g. "80" or "length / 2"
    Vec2 labelOffsetUV{0.0, 8.0}; // On-canvas dimension annotation position
    bool referenceOnly = false;   // Driven (parentheses) vs Driving dimension
    bool conflicting = false;
};

struct SketchPlaneAttachment {
    bool attachedToFace = false;
    TopoRef hostFaceRef;
    CoordinateSystem frame = CoordinateSystem::worldXY();
};

class Sketch {
public:
    Sketch();
    explicit Sketch(const CoordinateSystem& planeFrame);

    SketchPlaneAttachment& attachment() noexcept { return attachment_; }
    [[nodiscard]] const SketchPlaneAttachment& attachment() const noexcept { return attachment_; }
    [[nodiscard]] const CoordinateSystem& plane() const noexcept { return attachment_.frame; }
    void setPlane(const CoordinateSystem& frame) noexcept { attachment_.frame = frame; }

    // Primitive creation
    int addPoint(const Vec2& uv, bool construction = false, bool fixed = false);
    int addLine(int p1Id, int p2Id, bool construction = false);
    int addLineSegment(const Vec2& a, const Vec2& b, bool construction = false);
    int addCircle(const Vec2& center, double radiusMm, bool construction = false);
    int addCircle3Points(const Vec2& p1, const Vec2& p2, const Vec2& p3, bool construction = false);
    int addArcCenterEndpoints(const Vec2& center, const Vec2& startPt, const Vec2& endPt, bool construction = false);
    int addArc3Points(const Vec2& startPt, const Vec2& midPt, const Vec2& endPt, bool construction = false);
    int addEllipse(const Vec2& center, double majorR, double minorR, double angleRad = 0.0, bool construction = false);
    int addSpline(const std::vector<Vec2>& throughPts, bool construction = false);

    // Compound CAD Sketch Macros (auto-generating H/V/Tangent/Equal/Parallel constraints!)
    std::vector<int> addRectangle2Point(const Vec2& cornerA, const Vec2& cornerB, bool addAutoConstraints = true);
    std::vector<int> addRotatedRectangle3Point(const Vec2& cornerA, const Vec2& cornerB, const Vec2& heightPoint, bool addAutoConstraints = true);
    int addCircle3Tangent(int curveIdA, int curveIdB, int curveIdC, const Vec2& hintCenterUV, bool construction = false);
    bool setCurveConstruction(int curveId, bool isConstruction);
    bool toggleCurveConstruction(int curveId);
    std::vector<int> addCenterRectangle(const Vec2& center, double width, double height, bool addAutoConstraints = true);
    std::vector<int> addObroundSlot(const Vec2& centerA, const Vec2& centerB, double diameterMm);
    std::vector<int> addRegularPolygon(const Vec2& center, int sides, double circumRadiusMm, double startAngleRad = 0.0);

    // Constraints & Dimensions
    int addConstraint(const SketchConstraint& c);
    int addDimension(const SketchDimension& d);
    bool removePoint(int pointId);
    bool removeCurve(int curveId);
    bool removeConstraint(int constraintId);
    bool removeDimension(int dimensionId);

    [[nodiscard]] SketchPointEntity* findPoint(int id);
    [[nodiscard]] const SketchPointEntity* findPoint(int id) const;
    [[nodiscard]] SketchCurveEntity* findCurve(int id);
    [[nodiscard]] const SketchCurveEntity* findCurve(int id) const;
    [[nodiscard]] SketchDimension* findDimension(int id);
    [[nodiscard]] const SketchDimension* findDimension(int id) const;

    [[nodiscard]] const std::vector<SketchPointEntity>& points() const noexcept { return points_; }
    [[nodiscard]] const std::vector<SketchCurveEntity>& curves() const noexcept { return curves_; }
    [[nodiscard]] std::vector<SketchPointEntity>& pointsMut() noexcept { return points_; }
    [[nodiscard]] std::vector<SketchCurveEntity>& curvesMut() noexcept { return curves_; }
    [[nodiscard]] std::vector<SketchConstraint>& constraintsMut() noexcept { return constraints_; }
    [[nodiscard]] std::vector<SketchDimension>& dimensionsMut() noexcept { return dimensions_; }
    [[nodiscard]] const std::vector<SketchConstraint>& constraints() const noexcept { return constraints_; }
    [[nodiscard]] const std::vector<SketchDimension>& dimensions() const noexcept { return dimensions_; }

    void clear();

private:
    // Offset chains allocate curves directly so adjacent spans share endpoint IDs.
    friend class SketchSolverAndTools;
    int allocateEntityId();
    SketchPlaneAttachment attachment_;
    int nextId_ = 1;
    std::vector<SketchPointEntity> points_;
    std::vector<SketchCurveEntity> curves_;
    std::vector<SketchConstraint> constraints_;
    std::vector<SketchDimension> dimensions_;
};

} // namespace ugnx
