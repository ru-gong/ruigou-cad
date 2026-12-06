#include "ugnx/sketch/sketch_entities.h"
#include "ugnx/sketch/sketch_solver.h"

#include "ugnx/kernel/cad_exchange.h"
#include <BOPTools_AlgoTools3D.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepBndLib.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <Bnd_Box.hxx>
#include <GccAna_Circ2d3Tan.hxx>
#include <GccEnt.hxx>
#include <GccEnt_QualifiedCirc.hxx>
#include <GccEnt_QualifiedLin.hxx>
#include <tuple>
#include <IntTools_Context.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Eigen/LU>
#include <Eigen/Core>
#include <Eigen/QR>

#include <BRepAdaptor_Curve.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <BRepGProp.hxx>
#include <BRepTools.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GC_MakeSegment.hxx>
#include <GProp_GProps.hxx>
#include <GeomAPI_Interpolate.hxx>
#include <GeomAbs_CurveType.hxx>
#include <NCollection_HArray1.hxx>
#include <NCollection_HSequence.hxx>
#include <Precision.hxx>
#include <ShapeAnalysis_FreeBounds.hxx>
#include <ShapeFix_Face.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopAbs_State.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Vertex.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Elips.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace ugnx {

namespace {

constexpr double kPi = 3.1415926535897932384626433832795;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

double wrapTwoPi(double angleRad) noexcept {
    double a = std::fmod(angleRad, kTwoPi);
    if (a < 0.0) {
        a += kTwoPi;
    }
    return a;
}

double wrapSignedPi(double angleRad) noexcept {
    double a = std::fmod(angleRad + kPi, kTwoPi);
    if (a < 0.0) {
        a += kTwoPi;
    }
    return a - kPi;
}

double ccwSweepRad(double startAngle, double endAngle) noexcept {
    double sweep = wrapTwoPi(endAngle - startAngle);
    if (sweep < 1e-9) {
        sweep = kTwoPi;
    }
    return sweep;
}

bool solveCircumcircle(const Vec2& p1, const Vec2& p2, const Vec2& p3, Vec2& centerOut, double& radiusOut) noexcept {
    const Vec2 a = p2 - p1;
    const Vec2 b = p3 - p1;
    const double d = 2.0 * a.cross(b);
    if (std::abs(d) < 1e-11) {
        return false;
    }
    const double aSq = a.lengthSq();
    const double bSq = b.lengthSq();
    const Vec2 rel{(b.y * aSq - a.y * bSq) / d, (a.x * bSq - b.x * aSq) / d};
    centerOut = p1 + rel;
    radiusOut = rel.length();
    return radiusOut > 1e-9 && std::isfinite(radiusOut);
}

bool angleInCcwSweep(double angle, double startAngle, double sweepRad, double tol = 1e-6) noexcept {
    if (sweepRad >= kTwoPi - 1e-7) {
        return true;
    }
    const double delta = wrapTwoPi(angle - startAngle);
    if (delta <= sweepRad + tol) {
        return true;
    }
    if (kTwoPi - delta <= tol) {
        return true;
    }
    return false;
}

// Evaluates Catmull-Rom interpolation spline through points P[0..N-1], parameter u in [0, 1]
Vec2 evalCatmullRomSpline(const std::vector<Vec2>& pts, double u, Vec2* tangentOut = nullptr) {
    if (pts.empty()) {
        if (tangentOut) *tangentOut = {1.0, 0.0};
        return {0.0, 0.0};
    }
    if (pts.size() == 1) {
        if (tangentOut) *tangentOut = {1.0, 0.0};
        return pts[0];
    }
    if (pts.size() == 2) {
        const Vec2 d = pts[1] - pts[0];
        if (tangentOut) *tangentOut = d;
        return pts[0] + d * std::clamp(u, 0.0, 1.0);
    }

    const int nSeg = static_cast<int>(pts.size()) - 1;
    const double scaled = std::clamp(u, 0.0, 1.0) * static_cast<double>(nSeg);
    int seg = static_cast<int>(std::floor(scaled));
    if (seg >= nSeg) {
        seg = nSeg - 1;
    }
    const double t = scaled - static_cast<double>(seg);

    const Vec2 p1 = pts[seg];
    const Vec2 p2 = pts[seg + 1];
    const Vec2 p0 = (seg > 0) ? pts[seg - 1] : (p1 * 2.0 - p2);
    const Vec2 p3 = (seg + 2 < static_cast<int>(pts.size())) ? pts[seg + 2] : (p2 * 2.0 - p1);

    const double t2 = t * t;
    const double t3 = t2 * t;

    const Vec2 a0 = p1 * 2.0;
    const Vec2 a1 = p2 - p0;
    const Vec2 a2 = p0 * 2.0 - p1 * 5.0 + p2 * 4.0 - p3;
    const Vec2 a3 = -p0 + p1 * 3.0 - p2 * 3.0 + p3;

    if (tangentOut) {
        *tangentOut = (a1 + a2 * (2.0 * t) + a3 * (3.0 * t2)) * (0.5 * static_cast<double>(nSeg));
    }
    return (a0 + a1 * t + a2 * t2 + a3 * t3) * 0.5;
}

gp_Pnt toGpPnt(const Vec3& v) noexcept {
    return gp_Pnt(v.x, v.y, v.z);
}

Vec3 fromGpPnt(const gp_Pnt& p) noexcept {
    return {p.X(), p.Y(), p.Z()};
}

} // namespace

// ============================================================================
// Sketch Implementation
// ============================================================================

Sketch::Sketch() = default;

Sketch::Sketch(const CoordinateSystem& planeFrame) {
    attachment_.frame = planeFrame;
}

int Sketch::allocateEntityId() {
    // Deserialization restores the vectors directly. Resume the shared ID sequence
    // on the first edit, including for old sketches with deleted or reordered IDs.
    if (nextId_ == 1) {
        auto resume = [&](const auto& entities) {
            for (const auto& entity : entities) nextId_ = std::max(nextId_, entity.id + 1);
        };
        resume(points_);
        resume(curves_);
        resume(constraints_);
        resume(dimensions_);
    }
    return nextId_++;
}

int Sketch::addPoint(const Vec2& uv, bool construction, bool fixed) {
    SketchPointEntity pt;
    pt.id = allocateEntityId();
    pt.pos = uv;
    pt.fixed = fixed;
    pt.construction = construction;
    points_.push_back(pt);
    return pt.id;
}

int Sketch::addLine(int p1Id, int p2Id, bool construction) {
    if (p1Id <= 0 || p2Id <= 0 || p1Id == p2Id) {
        return 0;
    }
    if (!findPoint(p1Id) || !findPoint(p2Id)) {
        return 0;
    }
    SketchCurveEntity cv;
    cv.id = allocateEntityId();
    cv.type = SketchCurveType::LineSegment;
    cv.p1 = p1Id;
    cv.p2 = p2Id;
    cv.construction = construction;
    curves_.push_back(cv);
    return cv.id;
}

int Sketch::addLineSegment(const Vec2& a, const Vec2& b, bool construction) {
    const int p1 = addPoint(a, construction, false);
    const int p2 = addPoint(b, construction, false);
    return addLine(p1, p2, construction);
}

int Sketch::addCircle(const Vec2& center, double radiusMm, bool construction) {
    const double r = std::abs(radiusMm);
    if (r < 1e-7) {
        return 0;
    }
    const int cId = addPoint(center, true, false);
    SketchCurveEntity cv;
    cv.id = allocateEntityId();
    cv.type = SketchCurveType::Circle;
    cv.p1 = cId;
    cv.radius = r;
    cv.construction = construction;
    curves_.push_back(cv);
    return cv.id;
}

int Sketch::addCircle3Points(const Vec2& p1, const Vec2& p2, const Vec2& p3, bool construction) {
    Vec2 center;
    double radius = 0.0;
    if (!solveCircumcircle(p1, p2, p3, center, radius)) {
        return 0;
    }
    return addCircle(center, radius, construction);
}

int Sketch::addArcCenterEndpoints(const Vec2& center, const Vec2& startPt, const Vec2& endPt, bool construction) {
    const double rStart = (startPt - center).length();
    const double rEnd = (endPt - center).length();
    const double r = 0.5 * (rStart + rEnd);
    if (r < 1e-7) {
        return 0;
    }
    const double angStart = std::atan2(startPt.y - center.y, startPt.x - center.x);
    const double angEnd = std::atan2(endPt.y - center.y, endPt.x - center.x);
    const Vec2 exactStart = center + Vec2{r * std::cos(angStart), r * std::sin(angStart)};
    const Vec2 exactEnd = center + Vec2{r * std::cos(angEnd), r * std::sin(angEnd)};

    const int cId = addPoint(center, true, false);
    const int sId = addPoint(exactStart, construction, false);
    const int eId = addPoint(exactEnd, construction, false);

    SketchCurveEntity cv;
    cv.id = allocateEntityId();
    cv.type = SketchCurveType::Arc;
    cv.p1 = cId;
    cv.p2 = sId;
    cv.p3 = eId;
    cv.radius = r;
    cv.construction = construction;
    curves_.push_back(cv);
    return cv.id;
}

int Sketch::addArc3Points(const Vec2& startPt, const Vec2& midPt, const Vec2& endPt, bool construction) {
    Vec2 center;
    double radius = 0.0;
    if (!solveCircumcircle(startPt, midPt, endPt, center, radius)) {
        return 0;
    }
    const double aStart = std::atan2(startPt.y - center.y, startPt.x - center.x);
    const double aMid = std::atan2(midPt.y - center.y, midPt.x - center.x);
    const double aEnd = std::atan2(endPt.y - center.y, endPt.x - center.x);

    const double ccwMid = wrapTwoPi(aMid - aStart);
    const double ccwEnd = wrapTwoPi(aEnd - aStart);
    if (ccwMid < ccwEnd) {
        return addArcCenterEndpoints(center, startPt, endPt, construction);
    }
    return addArcCenterEndpoints(center, endPt, startPt, construction);
}

int Sketch::addEllipse(const Vec2& center, double majorR, double minorR, double angleRad, bool construction) {
    double a = std::abs(majorR);
    double b = std::abs(minorR);
    double rot = angleRad;
    if (a < 1e-7 || b < 1e-7) {
        return 0;
    }
    if (b > a) {
        std::swap(a, b);
        rot += 0.5 * kPi;
    }
    const int cId = addPoint(center, true, false);
    SketchCurveEntity cv;
    cv.id = allocateEntityId();
    cv.type = SketchCurveType::Ellipse;
    cv.p1 = cId;
    cv.radius = a;
    cv.minorRadius = b;
    cv.rotationRad = rot;
    cv.construction = construction;
    curves_.push_back(cv);
    return cv.id;
}

int Sketch::addSpline(const std::vector<Vec2>& throughPts, bool construction) {
    if (throughPts.size() < 2) {
        return 0;
    }
    std::vector<int> ptIds;
    ptIds.reserve(throughPts.size());
    for (const Vec2& uv : throughPts) {
        if (!ptIds.empty()) {
            const SketchPointEntity* prev = findPoint(ptIds.back());
            if (prev && (prev->pos - uv).length() < 1e-7) {
                continue;
            }
        }
        ptIds.push_back(addPoint(uv, construction, false));
    }
    if (ptIds.size() < 2) {
        return 0;
    }
    SketchCurveEntity cv;
    cv.id = allocateEntityId();
    cv.type = SketchCurveType::Spline;
    cv.p1 = ptIds.front();
    cv.p2 = ptIds.back();
    cv.splinePoints = std::move(ptIds);
    cv.construction = construction;
    curves_.push_back(cv);
    return cv.id;
}

std::vector<int> Sketch::addRectangle2Point(const Vec2& cornerA, const Vec2& cornerB, bool addAutoConstraints) {
    if (std::abs(cornerB.x - cornerA.x) < 1e-7 || std::abs(cornerB.y - cornerA.y) < 1e-7) {
        return {};
    }
    const double xMin = std::min(cornerA.x, cornerB.x);
    const double xMax = std::max(cornerA.x, cornerB.x);
    const double yMin = std::min(cornerA.y, cornerB.y);
    const double yMax = std::max(cornerA.y, cornerB.y);

    const int p0 = addPoint({xMin, yMin}, false, false);
    const int p1 = addPoint({xMax, yMin}, false, false);
    const int p2 = addPoint({xMax, yMax}, false, false);
    const int p3 = addPoint({xMin, yMax}, false, false);

    const int lBottom = addLine(p0, p1, false);
    const int lRight = addLine(p1, p2, false);
    const int lTop = addLine(p2, p3, false);
    const int lLeft = addLine(p3, p0, false);

    if (addAutoConstraints) {
        auto makeCurveConstraint = [](SketchConstraintKind kind, int curveId) {
            SketchConstraint c;
            c.kind = kind;
            c.entityA = curveId;
            c.entityAIsPoint = false;
            return c;
        };
        addConstraint(makeCurveConstraint(SketchConstraintKind::Horizontal, lBottom));
        addConstraint(makeCurveConstraint(SketchConstraintKind::Vertical, lRight));
        addConstraint(makeCurveConstraint(SketchConstraintKind::Horizontal, lTop));
        addConstraint(makeCurveConstraint(SketchConstraintKind::Vertical, lLeft));
    }

    return {lBottom, lRight, lTop, lLeft};
}


std::vector<int> Sketch::addRotatedRectangle3Point(const Vec2& cornerA, const Vec2& cornerB,
                                                   const Vec2& heightPoint, bool addAutoConstraints) {
    const Vec2 edge = cornerB - cornerA;
    if (edge.length() < 1e-7) return {};
    const Vec2 normal = Vec2{-edge.y, edge.x} / edge.length();
    const double height = (heightPoint - cornerA).dot(normal);
    if (std::abs(height) < 1e-7) return {};
    const Vec2 offset = normal * height;
    const std::array<int, 4> points{addPoint(cornerA), addPoint(cornerB),
                                    addPoint(cornerB + offset), addPoint(cornerA + offset)};
    std::vector<int> sides;
    for (int i = 0; i < 4; ++i) sides.push_back(addLine(points[i], points[(i + 1) % 4]));
    if (addAutoConstraints) {
        addConstraint({0, SketchConstraintKind::Parallel, sides[0], sides[2], 0, false, false});
        addConstraint({0, SketchConstraintKind::Parallel, sides[1], sides[3], 0, false, false});
        addConstraint({0, SketchConstraintKind::Perpendicular, sides[0], sides[1], 0, false, false});
    }
    return sides;
}

bool Sketch::setCurveConstruction(int curveId, bool isConstruction) {
    if (auto* curve = findCurve(curveId)) curve->construction = isConstruction;
    else if (auto* point = findPoint(curveId)) point->construction = isConstruction;
    else return false;
    return true;
}

bool Sketch::toggleCurveConstruction(int curveId) {
    if (const auto* curve = findCurve(curveId)) return setCurveConstruction(curveId, !curve->construction);
    if (const auto* point = findPoint(curveId)) return setCurveConstruction(curveId, !point->construction);
    return false;
}

int Sketch::addCircle3Tangent(int curveIdA, int curveIdB, int curveIdC,
                              const Vec2& hintCenterUV, bool construction) {
    if (curveIdA == curveIdB || curveIdA == curveIdC || curveIdB == curveIdC) return 0;
    std::vector<GccEnt_QualifiedLin> lines;
    std::vector<GccEnt_QualifiedCirc> circles;
    std::optional<gp_Circ2d> best;
    try {
        for (int id : {curveIdA, curveIdB, curveIdC}) {
            const auto* curve = findCurve(id);
            if (!curve) return 0;
            const auto* p = findPoint(curve->p1);
            if (!p) return 0;
            const gp_Pnt2d origin(p->pos.x, p->pos.y);
            if (curve->type == SketchCurveType::LineSegment) {
                const auto* end = findPoint(curve->p2);
                if (!end) return 0;
                const Vec2 d = end->pos - p->pos;
                if (d.length() < 1e-7) return 0;
                lines.push_back(GccEnt::Unqualified(gp_Lin2d(origin, gp_Dir2d(d.x, d.y))));
            } else if (curve->type == SketchCurveType::Circle || curve->type == SketchCurveType::Arc) {
                circles.push_back(GccEnt::Unqualified(gp_Circ2d(gp_Ax2d(origin, gp_Dir2d(1, 0)), curve->radius)));
            } else return 0;
        }
        const gp_Pnt2d hint(hintCenterUV.x, hintCenterUV.y);
        auto choose = [&](const GccAna_Circ2d3Tan& solutions) {
            if (!solutions.IsDone()) return;
            for (int i = 1; i <= solutions.NbSolutions(); ++i) {
                const auto circle = solutions.ThisSolution(i);
                if (circle.Radius() > 1e-7 &&
                    (!best || circle.Location().Distance(hint) < best->Location().Distance(hint))) best = circle;
            }
        };
        switch (lines.size()) {
        case 0: choose(GccAna_Circ2d3Tan(circles[0], circles[1], circles[2], 1e-7)); break;
        case 1: choose(GccAna_Circ2d3Tan(circles[0], circles[1], lines[0], 1e-7)); break;
        case 2: choose(GccAna_Circ2d3Tan(circles[0], lines[0], lines[1], 1e-7)); break;
        case 3: choose(GccAna_Circ2d3Tan(lines[0], lines[1], lines[2], 1e-7)); break;
        }
    } catch (const Standard_Failure&) { return 0; }
    if (!best) return 0;
    const int id = addCircle({best->Location().X(), best->Location().Y()}, best->Radius(), construction);
    for (int target : {curveIdA, curveIdB, curveIdC})
        addConstraint({0, SketchConstraintKind::Tangent, id, target, 0, false, false});
    SketchSolverAndTools::solve(*this);
    return id;
}

std::vector<int> Sketch::addCenterRectangle(const Vec2& center, double width, double height, bool addAutoConstraints) {
    const double hw = 0.5 * std::abs(width);
    const double hh = 0.5 * std::abs(height);
    if (hw < 1e-7 || hh < 1e-7) {
        return {};
    }

    const int cId = addPoint(center, true, false);
    const int p0 = addPoint({center.x - hw, center.y - hh}, false, false);
    const int p1 = addPoint({center.x + hw, center.y - hh}, false, false);
    const int p2 = addPoint({center.x + hw, center.y + hh}, false, false);
    const int p3 = addPoint({center.x - hw, center.y + hh}, false, false);

    const int lBottom = addLine(p0, p1, false);
    const int lRight = addLine(p1, p2, false);
    const int lTop = addLine(p2, p3, false);
    const int lLeft = addLine(p3, p0, false);

    if (addAutoConstraints) {
        auto makeCurveConstraint = [](SketchConstraintKind kind, int curveId) {
            SketchConstraint c;
            c.kind = kind;
            c.entityA = curveId;
            c.entityAIsPoint = false;
            return c;
        };
        addConstraint(makeCurveConstraint(SketchConstraintKind::Horizontal, lBottom));
        addConstraint(makeCurveConstraint(SketchConstraintKind::Vertical, lRight));
        addConstraint(makeCurveConstraint(SketchConstraintKind::Horizontal, lTop));
        addConstraint(makeCurveConstraint(SketchConstraintKind::Vertical, lLeft));

        // Symmetric / Midpoint constraint tying opposite corners (p0, p2) symmetrically around center point cId
        SketchConstraint sym;
        sym.kind = SketchConstraintKind::Symmetric;
        sym.entityA = p0;
        sym.entityB = p2;
        sym.entityC = cId;
        sym.entityAIsPoint = true;
        sym.entityBIsPoint = true;
        addConstraint(sym);
    }

    return {lBottom, lRight, lTop, lLeft};
}

std::vector<int> Sketch::addObroundSlot(const Vec2& centerA, const Vec2& centerB, double diameterMm) {
    const double r = 0.5 * std::abs(diameterMm);
    const Vec2 axis = centerB - centerA;
    const double len = axis.length();
    if (r < 1e-7 || len < 1e-7) {
        return {};
    }

    const Vec2 dir = axis / len;
    const Vec2 perp{-dir.y, dir.x}; // +90 deg CCW

    const int cA = addPoint(centerA, true, false);
    const int cB = addPoint(centerB, true, false);

    // Arc A: CCW cap around centerA from +perp to -perp (through -dir)
    const int pA1 = addPoint(centerA + perp * r, false, false);
    const int pA2 = addPoint(centerA - perp * r, false, false);

    // Arc B: CCW cap around centerB from -perp to +perp (through +dir)
    const int pB1 = addPoint(centerB - perp * r, false, false);
    const int pB2 = addPoint(centerB + perp * r, false, false);

    SketchCurveEntity arcA;
    arcA.id = allocateEntityId();
    arcA.type = SketchCurveType::Arc;
    arcA.p1 = cA;
    arcA.p2 = pA1;
    arcA.p3 = pA2;
    arcA.radius = r;
    arcA.construction = false;
    curves_.push_back(arcA);

    const int lineBottom = addLine(pA2, pB1, false);

    SketchCurveEntity arcB;
    arcB.id = allocateEntityId();
    arcB.type = SketchCurveType::Arc;
    arcB.p1 = cB;
    arcB.p2 = pB1;
    arcB.p3 = pB2;
    arcB.radius = r;
    arcB.construction = false;
    curves_.push_back(arcB);

    const int lineTop = addLine(pB2, pA1, false);

    auto addCurvePairConstraint = [this](SketchConstraintKind kind, int curve1, int curve2) {
        SketchConstraint c;
        c.kind = kind;
        c.entityA = curve1;
        c.entityB = curve2;
        c.entityAIsPoint = false;
        c.entityBIsPoint = false;
        addConstraint(c);
    };

    addCurvePairConstraint(SketchConstraintKind::Tangent, lineBottom, arcA.id);
    addCurvePairConstraint(SketchConstraintKind::Tangent, lineBottom, arcB.id);
    addCurvePairConstraint(SketchConstraintKind::Tangent, lineTop, arcB.id);
    addCurvePairConstraint(SketchConstraintKind::Tangent, lineTop, arcA.id);
    addCurvePairConstraint(SketchConstraintKind::EqualRadius, arcA.id, arcB.id);
    addCurvePairConstraint(SketchConstraintKind::Parallel, lineBottom, lineTop);

    return {arcA.id, lineBottom, arcB.id, lineTop};
}

std::vector<int> Sketch::addRegularPolygon(const Vec2& center, int sides, double circumRadiusMm, double startAngleRad) {
    const double r = std::abs(circumRadiusMm);
    if (sides < 3 || r < 1e-7) {
        return {};
    }

    const int cId = addPoint(center, true, false);

    // Construction circumcircle sharing center point cId keeps all vertices concyclic around cId
    SketchCurveEntity circumCircle;
    circumCircle.id = allocateEntityId();
    circumCircle.type = SketchCurveType::Circle;
    circumCircle.p1 = cId;
    circumCircle.radius = r;
    circumCircle.construction = true;
    curves_.push_back(circumCircle);

    std::vector<int> vertIds;
    vertIds.reserve(sides);
    for (int i = 0; i < sides; ++i) {
        const double ang = startAngleRad + kTwoPi * static_cast<double>(i) / static_cast<double>(sides);
        const Vec2 vPos = center + Vec2{r * std::cos(ang), r * std::sin(ang)};
        const int vId = addPoint(vPos, false, false);
        vertIds.push_back(vId);

        SketchConstraint onCirc;
        onCirc.kind = SketchConstraintKind::PointOnCurve;
        onCirc.entityA = vId;
        onCirc.entityB = circumCircle.id;
        onCirc.entityAIsPoint = true;
        onCirc.entityBIsPoint = false;
        addConstraint(onCirc);
    }

    std::vector<int> edgeIds;
    edgeIds.reserve(sides);
    for (int i = 0; i < sides; ++i) {
        edgeIds.push_back(addLine(vertIds[i], vertIds[(i + 1) % sides], false));
    }

    for (int i = 1; i < sides; ++i) {
        SketchConstraint eqLen;
        eqLen.kind = SketchConstraintKind::EqualLength;
        eqLen.entityA = edgeIds[0];
        eqLen.entityB = edgeIds[i];
        eqLen.entityAIsPoint = false;
        eqLen.entityBIsPoint = false;
        addConstraint(eqLen);
    }

    return edgeIds;
}

int Sketch::addConstraint(const SketchConstraint& c) {
    SketchConstraint copy = c;
    copy.id = allocateEntityId();
    constraints_.push_back(copy);
    return copy.id;
}

int Sketch::addDimension(const SketchDimension& d) {
    SketchDimension copy = d;
    copy.id = allocateEntityId();
    dimensions_.push_back(copy);
    return copy.id;
}

bool Sketch::removeConstraint(int constraintId) {
    const auto oldSize = constraints_.size();
    constraints_.erase(
        std::remove_if(constraints_.begin(), constraints_.end(),
                       [constraintId](const SketchConstraint& c) { return c.id == constraintId; }),
        constraints_.end());
    return constraints_.size() != oldSize;
}

bool Sketch::removeDimension(int dimensionId) {
    const auto oldSize = dimensions_.size();
    dimensions_.erase(
        std::remove_if(dimensions_.begin(), dimensions_.end(),
                       [dimensionId](const SketchDimension& d) { return d.id == dimensionId; }),
        dimensions_.end());
    return dimensions_.size() != oldSize;
}

bool Sketch::removeCurve(int curveId) {
    const auto it = std::find_if(curves_.begin(), curves_.end(),
                                 [curveId](const SketchCurveEntity& cv) { return cv.id == curveId; });
    if (it == curves_.end()) {
        return false;
    }
    curves_.erase(it);

    constraints_.erase(
        std::remove_if(constraints_.begin(), constraints_.end(),
                       [curveId](const SketchConstraint& c) {
                           return (!c.entityAIsPoint && c.entityA == curveId) ||
                                  (!c.entityBIsPoint && c.entityB == curveId) ||
                                  (c.entityC == curveId);
                       }),
        constraints_.end());

    dimensions_.erase(
        std::remove_if(dimensions_.begin(), dimensions_.end(),
                       [curveId](const SketchDimension& d) {
                           return (!d.entityAIsPoint && d.entityA == curveId) ||
                                  (!d.entityBIsPoint && d.entityB == curveId);
                       }),
        dimensions_.end());

    return true;
}

bool Sketch::removePoint(int pointId) {
    const auto ptIt = std::find_if(points_.begin(), points_.end(),
                                   [pointId](const SketchPointEntity& pt) { return pt.id == pointId; });
    if (ptIt == points_.end()) {
        return false;
    }

    // Collect and remove all curves referencing this point
    std::vector<int> dependentCurves;
    for (const SketchCurveEntity& cv : curves_) {
        bool refs = false;
        switch (cv.type) {
            case SketchCurveType::LineSegment:
                refs = (cv.p1 == pointId || cv.p2 == pointId);
                break;
            case SketchCurveType::Circle:
            case SketchCurveType::Ellipse:
                refs = (cv.p1 == pointId);
                break;
            case SketchCurveType::Arc:
                refs = (cv.p1 == pointId || cv.p2 == pointId || cv.p3 == pointId);
                break;
            case SketchCurveType::Spline:
                refs = (std::find(cv.splinePoints.begin(), cv.splinePoints.end(), pointId) != cv.splinePoints.end());
                break;
        }
        if (refs) {
            dependentCurves.push_back(cv.id);
        }
    }
    for (int cid : dependentCurves) {
        removeCurve(cid);
    }

    constraints_.erase(
        std::remove_if(constraints_.begin(), constraints_.end(),
                       [pointId](const SketchConstraint& c) {
                           return (c.entityAIsPoint && c.entityA == pointId) ||
                                  (c.entityBIsPoint && c.entityB == pointId) ||
                                  (c.entityC == pointId);
                       }),
        constraints_.end());

    dimensions_.erase(
        std::remove_if(dimensions_.begin(), dimensions_.end(),
                       [pointId](const SketchDimension& d) {
                           return (d.entityAIsPoint && d.entityA == pointId) ||
                                  (d.entityBIsPoint && d.entityB == pointId);
                       }),
        dimensions_.end());

    points_.erase(
        std::remove_if(points_.begin(), points_.end(),
                       [pointId](const SketchPointEntity& pt) { return pt.id == pointId; }),
        points_.end());
    return true;
}

SketchPointEntity* Sketch::findPoint(int id) {
    for (auto& pt : points_) {
        if (pt.id == id) return &pt;
    }
    return nullptr;
}

const SketchPointEntity* Sketch::findPoint(int id) const {
    for (const auto& pt : points_) {
        if (pt.id == id) return &pt;
    }
    return nullptr;
}

SketchCurveEntity* Sketch::findCurve(int id) {
    for (auto& cv : curves_) {
        if (cv.id == id) return &cv;
    }
    return nullptr;
}

const SketchCurveEntity* Sketch::findCurve(int id) const {
    for (const auto& cv : curves_) {
        if (cv.id == id) return &cv;
    }
    return nullptr;
}

SketchDimension* Sketch::findDimension(int id) {
    for (auto& d : dimensions_) {
        if (d.id == id) return &d;
    }
    return nullptr;
}

const SketchDimension* Sketch::findDimension(int id) const {
    for (const auto& d : dimensions_) {
        if (d.id == id) return &d;
    }
    return nullptr;
}

void Sketch::clear() {
    points_.clear();
    curves_.clear();
    constraints_.clear();
    dimensions_.clear();
    nextId_ = 1;
}

// ============================================================================
// Sketch Geometry & Solver Helpers
// ============================================================================

namespace {

enum class RowOrigin {
    IntrinsicArc,
    Constraint,
    Dimension,
};

struct RowMeta {
    RowOrigin origin = RowOrigin::IntrinsicArc;
    int sourceId = 0;
};

struct SolverState {
    std::unordered_map<int, Vec2> pointPos;
    std::unordered_map<int, double> curveRadius;
    std::unordered_map<int, double> curveMinorRadius;
    std::unordered_map<int, double> curveRotationRad;

    std::unordered_map<int, int> varPointX;
    std::unordered_map<int, int> varPointY;
    std::unordered_map<int, int> varRadius;
    std::unordered_map<int, int> varMinorRadius;
    std::unordered_map<int, int> varRotation;

    // Initial snapshots for Fixed constraint & sign/branch preservation
    std::unordered_map<int, Vec2> initPointPos;
    std::unordered_map<int, double> initCurveRadius;
    std::unordered_map<int, double> initCurveMinorRadius;
    std::unordered_map<int, double> initCurveRotationRad;

    // Locked dimension signs/branches so driving dimensions expand monotonically without flipping
    std::unordered_map<int, double> dimSign;
    std::unordered_map<int, std::pair<double, double>> dimAngularBranch; // (dirSignB, angleSign)
    std::unordered_map<int, double> constraintAngleBranch;               // dirSign for undirected line angle
    std::unordered_map<int, std::vector<int>> perimeterCurveIds;

    static constexpr double kRotScaleMm = 10.0;
};

double computeCurveLengthInState(const Sketch& sketch, const SketchCurveEntity& cv, const SolverState& st) {
    switch (cv.type) {
        case SketchCurveType::LineSegment: {
            const auto it1 = st.pointPos.find(cv.p1);
            const auto it2 = st.pointPos.find(cv.p2);
            if (it1 == st.pointPos.end() || it2 == st.pointPos.end()) return 0.0;
            return (it2->second - it1->second).length();
        }
        case SketchCurveType::Circle: {
            const double r = std::max(1e-7, st.curveRadius.at(cv.id));
            return kTwoPi * r;
        }
        case SketchCurveType::Arc: {
            const Vec2 c = st.pointPos.at(cv.p1);
            const Vec2 s = st.pointPos.at(cv.p2);
            const Vec2 e = st.pointPos.at(cv.p3);
            const double r = std::max(1e-7, st.curveRadius.at(cv.id));
            const double aS = std::atan2(s.y - c.y, s.x - c.x);
            const double aE = std::atan2(e.y - c.y, e.x - c.x);
            return r * ccwSweepRad(aS, aE);
        }
        case SketchCurveType::Ellipse: {
            const double a = std::max(1e-7, st.curveRadius.at(cv.id));
            const double b = std::max(1e-7, st.curveMinorRadius.at(cv.id));
            // Ramanujan's high-accuracy ellipse perimeter formula
            const double term = std::max(0.0, (3.0 * a + b) * (a + 3.0 * b));
            return kPi * (3.0 * (a + b) - std::sqrt(term));
        }
        case SketchCurveType::Spline: {
            if (cv.splinePoints.size() < 2) return 0.0;
            std::vector<Vec2> pts;
            pts.reserve(cv.splinePoints.size());
            for (int pid : cv.splinePoints) {
                auto it = st.pointPos.find(pid);
                if (it != st.pointPos.end()) pts.push_back(it->second);
            }
            if (pts.size() < 2) return 0.0;
            const int samples = std::max(24, static_cast<int>(pts.size()) * 8);
            double total = 0.0;
            Vec2 prev = evalCatmullRomSpline(pts, 0.0);
            for (int i = 1; i <= samples; ++i) {
                const Vec2 cur = evalCatmullRomSpline(pts, static_cast<double>(i) / static_cast<double>(samples));
                total += (cur - prev).length();
                prev = cur;
            }
            return total;
        }
    }
    (void)sketch;
    return 0.0;
}

double signedPointToSplineDistance(const Vec2& pt, const std::vector<Vec2>& splinePts) {
    if (splinePts.size() < 2) return 0.0;
    const int samples = 48;
    double bestU = 0.0;
    double bestDistSq = std::numeric_limits<double>::max();
    for (int i = 0; i <= samples; ++i) {
        const double u = static_cast<double>(i) / static_cast<double>(samples);
        const Vec2 c = evalCatmullRomSpline(splinePts, u);
        const double dSq = (pt - c).lengthSq();
        if (dSq < bestDistSq) {
            bestDistSq = dSq;
            bestU = u;
        }
    }
    // Refine closest parameter with Gauss-Newton steps
    for (int iter = 0; iter < 5; ++iter) {
        Vec2 tang;
        const Vec2 c = evalCatmullRomSpline(splinePts, bestU, &tang);
        const double tangSq = tang.lengthSq();
        if (tangSq < 1e-14) break;
        const double du = (pt - c).dot(tang) / tangSq;
        bestU = std::clamp(bestU + du, 0.0, 1.0);
        if (std::abs(du) < 1e-9) break;
    }
    Vec2 tang;
    const Vec2 closest = evalCatmullRomSpline(splinePts, bestU, &tang);
    const Vec2 normal = Vec2{-tang.y, tang.x}.normalized();
    return (pt - closest).dot(normal);
}

// Find connected component of non-construction curves sharing endpoints with seedCurveId
std::vector<int> findConnectedNonConstructionChain(const Sketch& sketch, int seedCurveId) {
    const SketchCurveEntity* seed = sketch.findCurve(seedCurveId);
    if (!seed) return {};
    if (seed->type == SketchCurveType::Circle || seed->type == SketchCurveType::Ellipse) {
        return {seedCurveId};
    }

    auto curveEndpoints = [](const SketchCurveEntity& cv) -> std::vector<int> {
        switch (cv.type) {
            case SketchCurveType::LineSegment:
                return {cv.p1, cv.p2};
            case SketchCurveType::Arc:
                return {cv.p2, cv.p3};
            case SketchCurveType::Spline:
                if (cv.splinePoints.size() >= 2) {
                    return {cv.splinePoints.front(), cv.splinePoints.back()};
                }
                return {};
            default:
                return {};
        }
    };

    std::set<int> visitedCurves{seedCurveId};
    std::vector<int> queue{seedCurveId};
    while (!queue.empty()) {
        const int curId = queue.back();
        queue.pop_back();
        const SketchCurveEntity* curCv = sketch.findCurve(curId);
        if (!curCv) continue;
        const std::vector<int> curPts = curveEndpoints(*curCv);
        for (const SketchCurveEntity& other : sketch.curves()) {
            if (other.construction || visitedCurves.count(other.id)) continue;
            const std::vector<int> otherPts = curveEndpoints(other);
            bool shares = false;
            for (int pa : curPts) {
                for (int pb : otherPts) {
                    if (pa > 0 && pa == pb) {
                        shares = true;
                        break;
                    }
                }
                if (shares) break;
            }
            if (shares) {
                visitedCurves.insert(other.id);
                queue.push_back(other.id);
            }
        }
    }
    return std::vector<int>(visitedCurves.begin(), visitedCurves.end());
}

bool arePointsCoincidentInSketch(const Sketch& sketch, int ptA, int ptB) {
    if (ptA <= 0 || ptB <= 0) return false;
    if (ptA == ptB) return true;
    for (const SketchConstraint& c : sketch.constraints()) {
        if (c.kind == SketchConstraintKind::Coincident && c.entityAIsPoint && c.entityBIsPoint) {
            if ((c.entityA == ptA && c.entityB == ptB) || (c.entityA == ptB && c.entityB == ptA)) {
                return true;
            }
        }
    }
    return false;
}

void buildResiduals(
    const Sketch& sketch,
    const SolverState& st,
    std::vector<double>& residualsOut,
    std::vector<RowMeta>* metaOut) {
    residualsOut.clear();
    if (metaOut) {
        metaOut->clear();
    }

    auto pushRow = [&](double val, RowOrigin origin, int sourceId) {
        residualsOut.push_back(std::isfinite(val) ? val : 0.0);
        if (metaOut) {
            metaOut->push_back(RowMeta{origin, sourceId});
        }
    };

    // 1. Intrinsic Arc radius consistency equations: ||p2 - p1|| = R and ||p3 - p1|| = R
    for (const SketchCurveEntity& cv : sketch.curves()) {
        if (cv.type == SketchCurveType::Arc) {
            const Vec2 c = st.pointPos.at(cv.p1);
            const Vec2 s = st.pointPos.at(cv.p2);
            const Vec2 e = st.pointPos.at(cv.p3);
            const double r = std::max(1e-7, st.curveRadius.at(cv.id));
            pushRow((s - c).length() - r, RowOrigin::IntrinsicArc, cv.id);
            pushRow((e - c).length() - r, RowOrigin::IntrinsicArc, cv.id);
        }
    }

    auto resolvePoint = [&](int id, bool hintIsPoint) -> const Vec2* {
        if (id <= 0) return nullptr;
        if (hintIsPoint || sketch.findCurve(id) == nullptr) {
            auto it = st.pointPos.find(id);
            if (it != st.pointPos.end()) return &it->second;
        }
        return nullptr;
    };

    auto resolveCurve = [&](int id, bool hintIsPoint) -> const SketchCurveEntity* {
        if (id <= 0) return nullptr;
        if (!hintIsPoint || sketch.findPoint(id) == nullptr) {
            return sketch.findCurve(id);
        }
        return nullptr;
    };

    auto pointOnCurveResidual = [&](const Vec2& pt, const SketchCurveEntity& cv) -> double {
        switch (cv.type) {
            case SketchCurveType::LineSegment: {
                const Vec2 p1 = st.pointPos.at(cv.p1);
                const Vec2 p2 = st.pointPos.at(cv.p2);
                const Vec2 d = p2 - p1;
                const double len = std::max(1e-9, d.length());
                return (pt - p1).cross(d) / len;
            }
            case SketchCurveType::Circle:
            case SketchCurveType::Arc: {
                const Vec2 c = st.pointPos.at(cv.p1);
                const double r = std::max(1e-7, st.curveRadius.at(cv.id));
                return (pt - c).length() - r;
            }
            case SketchCurveType::Ellipse: {
                const Vec2 c = st.pointPos.at(cv.p1);
                const double a = std::max(1e-7, st.curveRadius.at(cv.id));
                const double b = std::max(1e-7, st.curveMinorRadius.at(cv.id));
                const double rot = st.curveRotationRad.at(cv.id);
                const Vec2 q = pt - c;
                const double cs = std::cos(rot);
                const double sn = std::sin(rot);
                const double u = q.x * cs + q.y * sn;
                const double v = -q.x * sn + q.y * cs;
                const double rho = std::sqrt((u / a) * (u / a) + (v / b) * (v / b));
                return (rho - 1.0) * std::sqrt(a * b);
            }
            case SketchCurveType::Spline: {
                std::vector<Vec2> pts;
                pts.reserve(cv.splinePoints.size());
                for (int pid : cv.splinePoints) {
                    pts.push_back(st.pointPos.at(pid));
                }
                return signedPointToSplineDistance(pt, pts);
            }
        }
        return 0.0;
    };

    // 2. All 19 Geometric Constraints
    for (const SketchConstraint& c : sketch.constraints()) {
        const Vec2* ptA = resolvePoint(c.entityA, c.entityAIsPoint);
        const Vec2* ptB = resolvePoint(c.entityB, c.entityBIsPoint);
        const SketchCurveEntity* cvA = resolveCurve(c.entityA, c.entityAIsPoint);
        const SketchCurveEntity* cvB = resolveCurve(c.entityB, c.entityBIsPoint);

        switch (c.kind) {
            case SketchConstraintKind::Coincident: {
                if (ptA && ptB) {
                    pushRow(ptA->x - ptB->x, RowOrigin::Constraint, c.id);
                    pushRow(ptA->y - ptB->y, RowOrigin::Constraint, c.id);
                } else if (ptA && cvB) {
                    pushRow(pointOnCurveResidual(*ptA, *cvB), RowOrigin::Constraint, c.id);
                } else if (cvA && ptB) {
                    pushRow(pointOnCurveResidual(*ptB, *cvA), RowOrigin::Constraint, c.id);
                } else if (cvA && cvB &&
                           (cvA->type == SketchCurveType::Circle || cvA->type == SketchCurveType::Arc) &&
                           (cvB->type == SketchCurveType::Circle || cvB->type == SketchCurveType::Arc)) {
                    const Vec2 c1 = st.pointPos.at(cvA->p1);
                    const Vec2 c2 = st.pointPos.at(cvB->p1);
                    pushRow(c1.x - c2.x, RowOrigin::Constraint, c.id);
                    pushRow(c1.y - c2.y, RowOrigin::Constraint, c.id);
                    pushRow(st.curveRadius.at(cvA->id) - st.curveRadius.at(cvB->id), RowOrigin::Constraint, c.id);
                }
                break;
            }

            case SketchConstraintKind::PointOnCurve: {
                if (ptA && cvB) {
                    pushRow(pointOnCurveResidual(*ptA, *cvB), RowOrigin::Constraint, c.id);
                } else if (cvA && ptB) {
                    pushRow(pointOnCurveResidual(*ptB, *cvA), RowOrigin::Constraint, c.id);
                }
                break;
            }

            case SketchConstraintKind::Tangent: {
                if (!cvA || !cvB) break;
                const SketchCurveEntity* lineCv = nullptr;
                const SketchCurveEntity* otherCv = nullptr;
                if (cvA->type == SketchCurveType::LineSegment && cvB->type != SketchCurveType::LineSegment) {
                    lineCv = cvA;
                    otherCv = cvB;
                } else if (cvB->type == SketchCurveType::LineSegment && cvA->type != SketchCurveType::LineSegment) {
                    lineCv = cvB;
                    otherCv = cvA;
                }

                if (lineCv && (otherCv->type == SketchCurveType::Circle || otherCv->type == SketchCurveType::Arc)) {
                    const Vec2 lp1 = st.pointPos.at(lineCv->p1);
                    const Vec2 lp2 = st.pointPos.at(lineCv->p2);
                    const Vec2 ld = lp2 - lp1;
                    const double lLen = std::max(1e-9, ld.length());
                    const Vec2 u = ld / lLen;
                    const Vec2 n{-u.y, u.x};
                    const Vec2 center = st.pointPos.at(otherCv->p1);
                    const double r = std::max(1e-7, st.curveRadius.at(otherCv->id));

                    int sharedArcPt = 0;
                    if (otherCv->type == SketchCurveType::Arc) {
                        if (arePointsCoincidentInSketch(sketch, lineCv->p1, otherCv->p2) ||
                            arePointsCoincidentInSketch(sketch, lineCv->p2, otherCv->p2)) {
                            sharedArcPt = otherCv->p2;
                        } else if (arePointsCoincidentInSketch(sketch, lineCv->p1, otherCv->p3) ||
                                   arePointsCoincidentInSketch(sketch, lineCv->p2, otherCv->p3)) {
                            sharedArcPt = otherCv->p3;
                        }
                    }

                    if (sharedArcPt > 0) {
                        // Exact orthogonality at shared line-arc junction (non-singular full-rank Jacobian!)
                        const Vec2 pShared = st.pointPos.at(sharedArcPt);
                        pushRow(u.dot(pShared - center), RowOrigin::Constraint, c.id);
                    } else {
                        const double signedDist = (center - lp1).dot(n);
                        const double absDist = (std::abs(signedDist) > 1e-11) ? std::abs(signedDist) : signedDist;
                        pushRow(absDist - r, RowOrigin::Constraint, c.id);
                    }
                } else if (lineCv && otherCv->type == SketchCurveType::Ellipse) {
                    const Vec2 lp1 = st.pointPos.at(lineCv->p1);
                    const Vec2 lp2 = st.pointPos.at(lineCv->p2);
                    const Vec2 u = (lp2 - lp1).normalized();
                    const Vec2 n{-u.y, u.x};
                    const Vec2 center = st.pointPos.at(otherCv->p1);
                    const double a = std::max(1e-7, st.curveRadius.at(otherCv->id));
                    const double b = std::max(1e-7, st.curveMinorRadius.at(otherCv->id));
                    const double rot = st.curveRotationRad.at(otherCv->id);
                    const double cs = std::cos(rot);
                    const double sn = std::sin(rot);
                    const double nu = n.x * cs + n.y * sn;
                    const double nv = -n.x * sn + n.y * cs;
                    const double supportH = std::sqrt(a * a * nu * nu + b * b * nv * nv);
                    const double dist = std::abs((center - lp1).dot(n));
                    pushRow(dist - supportH, RowOrigin::Constraint, c.id);
                } else if ((cvA->type == SketchCurveType::Circle || cvA->type == SketchCurveType::Arc) &&
                           (cvB->type == SketchCurveType::Circle || cvB->type == SketchCurveType::Arc)) {
                    const Vec2 c1 = st.pointPos.at(cvA->p1);
                    const Vec2 c2 = st.pointPos.at(cvB->p1);
                    const double r1 = std::max(1e-7, st.curveRadius.at(cvA->id));
                    const double r2 = std::max(1e-7, st.curveRadius.at(cvB->id));

                    int sharedPt = 0;
                    if (cvA->type == SketchCurveType::Arc && cvB->type == SketchCurveType::Arc) {
                        for (int pa : {cvA->p2, cvA->p3}) {
                            for (int pb : {cvB->p2, cvB->p3}) {
                                if (arePointsCoincidentInSketch(sketch, pa, pb)) {
                                    sharedPt = pa;
                                    break;
                                }
                            }
                            if (sharedPt > 0) break;
                        }
                    }
                    if (sharedPt > 0) {
                        const Vec2 pSh = st.pointPos.at(sharedPt);
                        const Vec2 dc = c2 - c1;
                        const double cLen = std::max(1.0, dc.length());
                        pushRow((pSh - c1).cross(dc) / cLen, RowOrigin::Constraint, c.id);
                    } else {
                        const double dist = (c2 - c1).length();
                        const double initDist = (st.initPointPos.at(cvB->p1) - st.initPointPos.at(cvA->p1)).length();
                        const double rSum0 = st.initCurveRadius.at(cvA->id) + st.initCurveRadius.at(cvB->id);
                        const double rDiff0 = std::abs(st.initCurveRadius.at(cvA->id) - st.initCurveRadius.at(cvB->id));
                        if (std::abs(initDist - rDiff0) < std::abs(initDist - rSum0)) {
                            pushRow(dist - std::abs(r1 - r2), RowOrigin::Constraint, c.id);
                        } else {
                            pushRow(dist - (r1 + r2), RowOrigin::Constraint, c.id);
                        }
                    }
                }
                break;
            }

            case SketchConstraintKind::Concentric: {
                if (cvA && cvB && cvA->p1 > 0 && cvB->p1 > 0) {
                    const Vec2 c1 = st.pointPos.at(cvA->p1);
                    const Vec2 c2 = st.pointPos.at(cvB->p1);
                    pushRow(c1.x - c2.x, RowOrigin::Constraint, c.id);
                    pushRow(c1.y - c2.y, RowOrigin::Constraint, c.id);
                }
                break;
            }

            case SketchConstraintKind::Parallel: {
                if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                    const Vec2 dA = st.pointPos.at(cvA->p2) - st.pointPos.at(cvA->p1);
                    const Vec2 dB = st.pointPos.at(cvB->p2) - st.pointPos.at(cvB->p1);
                    const double lenB = std::max(1e-9, dB.length());
                    pushRow(dA.cross(dB) / lenB, RowOrigin::Constraint, c.id);
                }
                break;
            }

            case SketchConstraintKind::Perpendicular: {
                if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                    const Vec2 dA = st.pointPos.at(cvA->p2) - st.pointPos.at(cvA->p1);
                    const Vec2 dB = st.pointPos.at(cvB->p2) - st.pointPos.at(cvB->p1);
                    const double lenB = std::max(1e-9, dB.length());
                    pushRow(dA.dot(dB) / lenB, RowOrigin::Constraint, c.id);
                }
                break;
            }

            case SketchConstraintKind::Horizontal: {
                if (cvA && cvA->type == SketchCurveType::LineSegment) {
                    pushRow(st.pointPos.at(cvA->p2).y - st.pointPos.at(cvA->p1).y, RowOrigin::Constraint, c.id);
                } else if (ptA && ptB) {
                    pushRow(ptB->y - ptA->y, RowOrigin::Constraint, c.id);
                } else if (cvA && cvA->type == SketchCurveType::Ellipse) {
                    pushRow(st.curveRadius.at(cvA->id) * std::sin(st.curveRotationRad.at(cvA->id)), RowOrigin::Constraint, c.id);
                }
                break;
            }

            case SketchConstraintKind::Vertical: {
                if (cvA && cvA->type == SketchCurveType::LineSegment) {
                    pushRow(st.pointPos.at(cvA->p2).x - st.pointPos.at(cvA->p1).x, RowOrigin::Constraint, c.id);
                } else if (ptA && ptB) {
                    pushRow(ptB->x - ptA->x, RowOrigin::Constraint, c.id);
                } else if (cvA && cvA->type == SketchCurveType::Ellipse) {
                    pushRow(st.curveRadius.at(cvA->id) * std::cos(st.curveRotationRad.at(cvA->id)), RowOrigin::Constraint, c.id);
                }
                break;
            }

            case SketchConstraintKind::Collinear: {
                if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                    const Vec2 a1 = st.pointPos.at(cvA->p1);
                    const Vec2 a2 = st.pointPos.at(cvA->p2);
                    const Vec2 b1 = st.pointPos.at(cvB->p1);
                    const Vec2 b2 = st.pointPos.at(cvB->p2);
                    const Vec2 dA = a2 - a1;
                    const Vec2 dB = b2 - b1;
                    const double lenA = std::max(1e-9, dA.length());
                    const Vec2 nA{-dA.y / lenA, dA.x / lenA};
                    pushRow(dA.cross(dB) / lenA, RowOrigin::Constraint, c.id);
                    const bool sharesEndpoint =
                        arePointsCoincidentInSketch(sketch, cvA->p1, cvB->p1) ||
                        arePointsCoincidentInSketch(sketch, cvA->p1, cvB->p2) ||
                        arePointsCoincidentInSketch(sketch, cvA->p2, cvB->p1) ||
                        arePointsCoincidentInSketch(sketch, cvA->p2, cvB->p2);
                    if (!sharesEndpoint) {
                        const Vec2 midB = (b1 + b2) * 0.5;
                        pushRow((midB - a1).dot(nA), RowOrigin::Constraint, c.id);
                    }
                }
                break;
            }

            case SketchConstraintKind::Midpoint: {
                const Vec2* midPt = ptA ? ptA : ptB;
                const SketchCurveEntity* segCv = cvB ? cvB : cvA;
                if (midPt && segCv) {
                    if (segCv->type == SketchCurveType::LineSegment) {
                        const Vec2 m = (st.pointPos.at(segCv->p1) + st.pointPos.at(segCv->p2)) * 0.5;
                        pushRow(midPt->x - m.x, RowOrigin::Constraint, c.id);
                        pushRow(midPt->y - m.y, RowOrigin::Constraint, c.id);
                    } else if (segCv->type == SketchCurveType::Arc) {
                        const Vec2 ctr = st.pointPos.at(segCv->p1);
                        const Vec2 s = st.pointPos.at(segCv->p2);
                        const Vec2 e = st.pointPos.at(segCv->p3);
                        const double r = std::max(1e-7, st.curveRadius.at(segCv->id));
                        const double aS = std::atan2(s.y - ctr.y, s.x - ctr.x);
                        const double aE = std::atan2(e.y - ctr.y, e.x - ctr.x);
                        const double aMid = aS + 0.5 * ccwSweepRad(aS, aE);
                        const Vec2 m = ctr + Vec2{r * std::cos(aMid), r * std::sin(aMid)};
                        pushRow(midPt->x - m.x, RowOrigin::Constraint, c.id);
                        pushRow(midPt->y - m.y, RowOrigin::Constraint, c.id);
                    }
                }
                break;
            }

            case SketchConstraintKind::EqualLength: {
                if (cvA && cvB) {
                    pushRow(computeCurveLengthInState(sketch, *cvA, st) - computeCurveLengthInState(sketch, *cvB, st),
                            RowOrigin::Constraint, c.id);
                }
                break;
            }

            case SketchConstraintKind::EqualRadius: {
                if (cvA && cvB && st.curveRadius.count(cvA->id) && st.curveRadius.count(cvB->id)) {
                    pushRow(st.curveRadius.at(cvA->id) - st.curveRadius.at(cvB->id), RowOrigin::Constraint, c.id);
                }
                break;
            }

            case SketchConstraintKind::Symmetric: {
                const SketchCurveEntity* axisCv = sketch.findCurve(c.entityC);
                const Vec2* symCenterPt = (axisCv == nullptr) ? resolvePoint(c.entityC, true) : nullptr;

                auto pushPointReflection = [&](const Vec2& p1, const Vec2& p2, const Vec2& m1, const Vec2& u, const Vec2& n) {
                    pushRow(((p1 + p2) * 0.5 - m1).dot(n), RowOrigin::Constraint, c.id);
                    pushRow((p2 - p1).dot(u), RowOrigin::Constraint, c.id);
                };

                if (axisCv && axisCv->type == SketchCurveType::LineSegment) {
                    const Vec2 m1 = st.pointPos.at(axisCv->p1);
                    const Vec2 m2 = st.pointPos.at(axisCv->p2);
                    const Vec2 u = (m2 - m1).normalized();
                    const Vec2 n{-u.y, u.x};

                    if (ptA && ptB) {
                        pushPointReflection(*ptA, *ptB, m1, u, n);
                    } else if (cvA && cvB) {
                        if (cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                            const Vec2 a10 = st.initPointPos.at(cvA->p1);
                            const Vec2 a20 = st.initPointPos.at(cvA->p2);
                            const Vec2 b10 = st.initPointPos.at(cvB->p1);
                            const Vec2 b20 = st.initPointPos.at(cvB->p2);
                            const Vec2 m10 = st.initPointPos.at(axisCv->p1);
                            const Vec2 u0 = (st.initPointPos.at(axisCv->p2) - m10).normalized();
                            const Vec2 n0{-u0.y, u0.x};
                            auto refl0 = [&](const Vec2& p) {
                                return m10 + u0 * (p - m10).dot(u0) - n0 * (p - m10).dot(n0);
                            };
                            const double directCost = (refl0(a10) - b10).length() + (refl0(a20) - b20).length();
                            const double swappedCost = (refl0(a10) - b20).length() + (refl0(a20) - b10).length();
                            if (directCost <= swappedCost) {
                                if (cvA->p1 != cvB->p1) pushPointReflection(st.pointPos.at(cvA->p1), st.pointPos.at(cvB->p1), m1, u, n);
                                if (cvA->p2 != cvB->p2) pushPointReflection(st.pointPos.at(cvA->p2), st.pointPos.at(cvB->p2), m1, u, n);
                            } else {
                                if (cvA->p1 != cvB->p2) pushPointReflection(st.pointPos.at(cvA->p1), st.pointPos.at(cvB->p2), m1, u, n);
                                if (cvA->p2 != cvB->p1) pushPointReflection(st.pointPos.at(cvA->p2), st.pointPos.at(cvB->p1), m1, u, n);
                            }
                        } else if ((cvA->type == SketchCurveType::Circle || cvA->type == SketchCurveType::Arc) &&
                                   (cvB->type == SketchCurveType::Circle || cvB->type == SketchCurveType::Arc)) {
                            pushPointReflection(st.pointPos.at(cvA->p1), st.pointPos.at(cvB->p1), m1, u, n);
                            pushRow(st.curveRadius.at(cvA->id) - st.curveRadius.at(cvB->id), RowOrigin::Constraint, c.id);
                            if (cvA->type == SketchCurveType::Arc && cvB->type == SketchCurveType::Arc) {
                                // Reflection reverses CCW/CW, so p2 reflects to p3 and p3 reflects to p2
                                if (cvA->p2 != cvB->p3) pushPointReflection(st.pointPos.at(cvA->p2), st.pointPos.at(cvB->p3), m1, u, n);
                                if (cvA->p3 != cvB->p2) pushPointReflection(st.pointPos.at(cvA->p3), st.pointPos.at(cvB->p2), m1, u, n);
                            }
                        }
                    }
                } else if (symCenterPt && ptA && ptB) {
                    pushRow(0.5 * (ptA->x + ptB->x) - symCenterPt->x, RowOrigin::Constraint, c.id);
                    pushRow(0.5 * (ptA->y + ptB->y) - symCenterPt->y, RowOrigin::Constraint, c.id);
                }
                break;
            }

            case SketchConstraintKind::Fixed: {
                auto fixPointId = [&](int pid) {
                    const SketchPointEntity* pe = sketch.findPoint(pid);
                    if (pe && !pe->fixed) {
                        const Vec2 cur = st.pointPos.at(pid);
                        const Vec2 init = st.initPointPos.at(pid);
                        pushRow(cur.x - init.x, RowOrigin::Constraint, c.id);
                        pushRow(cur.y - init.y, RowOrigin::Constraint, c.id);
                    }
                };
                if (ptA) {
                    fixPointId(c.entityA);
                } else if (cvA) {
                    switch (cvA->type) {
                        case SketchCurveType::LineSegment:
                            fixPointId(cvA->p1);
                            fixPointId(cvA->p2);
                            break;
                        case SketchCurveType::Circle:
                            fixPointId(cvA->p1);
                            pushRow(st.curveRadius.at(cvA->id) - st.initCurveRadius.at(cvA->id), RowOrigin::Constraint, c.id);
                            break;
                        case SketchCurveType::Arc:
                            fixPointId(cvA->p1);
                            fixPointId(cvA->p2);
                            fixPointId(cvA->p3);
                            break;
                        case SketchCurveType::Ellipse:
                            fixPointId(cvA->p1);
                            pushRow(st.curveRadius.at(cvA->id) - st.initCurveRadius.at(cvA->id), RowOrigin::Constraint, c.id);
                            pushRow(st.curveMinorRadius.at(cvA->id) - st.initCurveMinorRadius.at(cvA->id), RowOrigin::Constraint, c.id);
                            pushRow((st.curveRotationRad.at(cvA->id) - st.initCurveRotationRad.at(cvA->id)) * SolverState::kRotScaleMm,
                                    RowOrigin::Constraint, c.id);
                            break;
                        case SketchCurveType::Spline:
                            for (int pid : cvA->splinePoints) {
                                fixPointId(pid);
                            }
                            break;
                    }
                }
                break;
            }

            case SketchConstraintKind::ConstantAngle: {
                const double targetRad = c.auxValue * kDegToRad;
                if (cvA && cvA->type == SketchCurveType::LineSegment && !cvB) {
                    const Vec2 d = st.pointPos.at(cvA->p2) - st.pointPos.at(cvA->p1);
                    const double len = std::max(10.0, d.length());
                    const double dirSign = st.constraintAngleBranch.count(c.id) ? st.constraintAngleBranch.at(c.id) : 1.0;
                    const Vec2 uTarget{dirSign * std::cos(targetRad), dirSign * std::sin(targetRad)};
                    const double delta = std::atan2(uTarget.cross(d), uTarget.dot(d));
                    pushRow(len * delta, RowOrigin::Constraint, c.id);
                } else if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                    const Vec2 dA = st.pointPos.at(cvA->p2) - st.pointPos.at(cvA->p1);
                    const Vec2 dB = st.pointPos.at(cvB->p2) - st.pointPos.at(cvB->p1);
                    const double dirSign = st.constraintAngleBranch.count(c.id) ? st.constraintAngleBranch.at(c.id) : 1.0;
                    const Vec2 vB = dB * dirSign;
                    const double curAngle = std::atan2(dA.cross(vB), dA.dot(vB));
                    const double scale = std::max(10.0, 0.5 * (dA.length() + dB.length()));
                    pushRow(scale * wrapSignedPi(curAngle - targetRad), RowOrigin::Constraint, c.id);
                }
                break;
            }

            case SketchConstraintKind::ConstantLength: {
                if (ptA && ptB) {
                    pushRow((*ptB - *ptA).length() - c.auxValue, RowOrigin::Constraint, c.id);
                } else if (cvA) {
                    pushRow(computeCurveLengthInState(sketch, *cvA, st) - c.auxValue, RowOrigin::Constraint, c.id);
                }
                break;
            }

            case SketchConstraintKind::Slope: {
                if (cvA && cvA->type == SketchCurveType::LineSegment) {
                    const Vec2 d = st.pointPos.at(cvA->p2) - st.pointPos.at(cvA->p1);
                    const double m = c.auxValue;
                    const double invNorm = 1.0 / std::sqrt(1.0 + m * m);
                    pushRow((-m * d.x + d.y) * invNorm, RowOrigin::Constraint, c.id);
                } else if (cvA && cvA->type == SketchCurveType::Ellipse) {
                    const double m = c.auxValue;
                    const double targetRot = std::atan(m);
                    pushRow(st.curveRadius.at(cvA->id) * std::sin(st.curveRotationRad.at(cvA->id) - targetRot),
                            RowOrigin::Constraint, c.id);
                }
                break;
            }

            case SketchConstraintKind::Uniform: {
                if (cvA && cvA->type == SketchCurveType::Spline && cvA->splinePoints.size() >= 3) {
                    for (std::size_t i = 1; i + 1 < cvA->splinePoints.size(); ++i) {
                        const Vec2 pPrev = st.pointPos.at(cvA->splinePoints[i - 1]);
                        const Vec2 pCur = st.pointPos.at(cvA->splinePoints[i]);
                        const Vec2 pNext = st.pointPos.at(cvA->splinePoints[i + 1]);
                        pushRow((pNext - pCur).length() - (pCur - pPrev).length(), RowOrigin::Constraint, c.id);
                    }
                } else if (cvA && cvA->type == SketchCurveType::Ellipse && !cvB) {
                    const double ratio = (c.auxValue > 1e-9) ? c.auxValue : 1.0;
                    pushRow(st.curveRadius.at(cvA->id) - ratio * st.curveMinorRadius.at(cvA->id), RowOrigin::Constraint, c.id);
                } else if (cvA && cvB) {
                    const double ratio = (c.auxValue > 1e-9) ? c.auxValue : 1.0;
                    pushRow(computeCurveLengthInState(sketch, *cvA, st) - ratio * computeCurveLengthInState(sketch, *cvB, st),
                            RowOrigin::Constraint, c.id);
                }
                break;
            }

            case SketchConstraintKind::NonUniform: {
                if (cvA && cvA->type == SketchCurveType::Spline && cvA->splinePoints.size() >= 3 && c.auxValue > 1e-9) {
                    for (std::size_t i = 1; i + 1 < cvA->splinePoints.size(); ++i) {
                        const Vec2 pPrev = st.pointPos.at(cvA->splinePoints[i - 1]);
                        const Vec2 pCur = st.pointPos.at(cvA->splinePoints[i]);
                        const Vec2 pNext = st.pointPos.at(cvA->splinePoints[i + 1]);
                        pushRow((pNext - pCur).length() - c.auxValue * (pCur - pPrev).length(), RowOrigin::Constraint, c.id);
                    }
                } else if (cvA && cvA->type == SketchCurveType::Ellipse && c.auxValue > 1e-9) {
                    pushRow(st.curveRadius.at(cvA->id) - c.auxValue * st.curveMinorRadius.at(cvA->id),
                            RowOrigin::Constraint, c.id);
                } else if (cvA && cvB && c.auxValue > 1e-9) {
                    pushRow(computeCurveLengthInState(sketch, *cvA, st) - c.auxValue * computeCurveLengthInState(sketch, *cvB, st),
                            RowOrigin::Constraint, c.id);
                }
                break;
            }
        }
    }

    // 3. All 8 Non-Reference Driving Dimensions
    auto entityAnchorPos = [&](int id, bool isPt) -> std::optional<Vec2> {
        if (const Vec2* p = resolvePoint(id, isPt)) {
            return *p;
        }
        if (const SketchCurveEntity* cv = resolveCurve(id, isPt)) {
            if (cv->type == SketchCurveType::LineSegment) {
                return (st.pointPos.at(cv->p1) + st.pointPos.at(cv->p2)) * 0.5;
            }
            if (cv->p1 > 0 && st.pointPos.count(cv->p1)) {
                return st.pointPos.at(cv->p1);
            }
        }
        return std::nullopt;
    };

    for (const SketchDimension& d : sketch.dimensions()) {
        if (d.referenceOnly) {
            continue;
        }
        const Vec2* ptA = resolvePoint(d.entityA, d.entityAIsPoint);
        const Vec2* ptB = resolvePoint(d.entityB, d.entityBIsPoint);
        const SketchCurveEntity* cvA = resolveCurve(d.entityA, d.entityAIsPoint);
        const SketchCurveEntity* cvB = resolveCurve(d.entityB, d.entityBIsPoint);
        const double sgn = st.dimSign.count(d.id) ? st.dimSign.at(d.id) : 1.0;

        switch (d.kind) {
            case SketchDimensionKind::HorizontalDistance: {
                if (cvA && d.entityB == 0 && cvA->type == SketchCurveType::LineSegment) {
                    const double dx = st.pointPos.at(cvA->p2).x - st.pointPos.at(cvA->p1).x;
                    pushRow(sgn * dx - d.value, RowOrigin::Dimension, d.id);
                } else {
                    const auto aPos = entityAnchorPos(d.entityA, d.entityAIsPoint);
                    const auto bPos = entityAnchorPos(d.entityB, d.entityBIsPoint);
                    if (aPos && bPos) {
                        pushRow(sgn * (bPos->x - aPos->x) - d.value, RowOrigin::Dimension, d.id);
                    }
                }
                break;
            }

            case SketchDimensionKind::VerticalDistance: {
                if (cvA && d.entityB == 0 && cvA->type == SketchCurveType::LineSegment) {
                    const double dy = st.pointPos.at(cvA->p2).y - st.pointPos.at(cvA->p1).y;
                    pushRow(sgn * dy - d.value, RowOrigin::Dimension, d.id);
                } else {
                    const auto aPos = entityAnchorPos(d.entityA, d.entityAIsPoint);
                    const auto bPos = entityAnchorPos(d.entityB, d.entityBIsPoint);
                    if (aPos && bPos) {
                        pushRow(sgn * (bPos->y - aPos->y) - d.value, RowOrigin::Dimension, d.id);
                    }
                }
                break;
            }

            case SketchDimensionKind::LinearParallel: {
                if (cvA && d.entityB == 0) {
                    pushRow(computeCurveLengthInState(sketch, *cvA, st) - d.value, RowOrigin::Dimension, d.id);
                } else if (ptA && ptB) {
                    pushRow((*ptB - *ptA).length() - d.value, RowOrigin::Dimension, d.id);
                } else if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                    const Vec2 a1 = st.pointPos.at(cvA->p1);
                    const Vec2 a2 = st.pointPos.at(cvA->p2);
                    const Vec2 midB = (st.pointPos.at(cvB->p1) + st.pointPos.at(cvB->p2)) * 0.5;
                    const Vec2 uA = (a2 - a1).normalized();
                    const Vec2 nA{-uA.y, uA.x};
                    pushRow(sgn * (midB - a1).dot(nA) - d.value, RowOrigin::Dimension, d.id);
                } else {
                    const Vec2* p = ptA ? ptA : ptB;
                    const SketchCurveEntity* line = (cvB && cvB->type == SketchCurveType::LineSegment)
                                                        ? cvB
                                                        : ((cvA && cvA->type == SketchCurveType::LineSegment) ? cvA : nullptr);
                    if (p && line) {
                        const Vec2 l1 = st.pointPos.at(line->p1);
                        const Vec2 l2 = st.pointPos.at(line->p2);
                        const Vec2 u = (l2 - l1).normalized();
                        const Vec2 n{-u.y, u.x};
                        pushRow(sgn * (*p - l1).dot(n) - d.value, RowOrigin::Dimension, d.id);
                    }
                }
                break;
            }

            case SketchDimensionKind::PointToLinePerpendicular: {
                const Vec2* p = ptA ? ptA : ptB;
                const SketchCurveEntity* line = (cvB && cvB->type == SketchCurveType::LineSegment)
                                                    ? cvB
                                                    : ((cvA && cvA->type == SketchCurveType::LineSegment) ? cvA : nullptr);
                if (p && line) {
                    const Vec2 l1 = st.pointPos.at(line->p1);
                    const Vec2 l2 = st.pointPos.at(line->p2);
                    const Vec2 u = (l2 - l1).normalized();
                    const Vec2 n{-u.y, u.x};
                    pushRow(sgn * (*p - l1).dot(n) - d.value, RowOrigin::Dimension, d.id);
                }
                break;
            }

            case SketchDimensionKind::Angular: {
                const double targetRad = d.value * kDegToRad;
                if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                    const Vec2 dA = st.pointPos.at(cvA->p2) - st.pointPos.at(cvA->p1);
                    const Vec2 dB = st.pointPos.at(cvB->p2) - st.pointPos.at(cvB->p1);
                    const auto br = st.dimAngularBranch.count(d.id) ? st.dimAngularBranch.at(d.id) : std::make_pair(1.0, 1.0);
                    const Vec2 vB = dB * br.first;
                    const double ang = br.second * std::atan2(dA.cross(vB), dA.dot(vB));
                    const double scale = std::max(10.0, 0.5 * (dA.length() + dB.length()));
                    pushRow(scale * wrapSignedPi(ang - targetRad), RowOrigin::Dimension, d.id);
                } else if (cvA && d.entityB == 0 && cvA->type == SketchCurveType::Arc) {
                    const Vec2 ctr = st.pointPos.at(cvA->p1);
                    const Vec2 s = st.pointPos.at(cvA->p2);
                    const Vec2 e = st.pointPos.at(cvA->p3);
                    const double sweep = ccwSweepRad(std::atan2(s.y - ctr.y, s.x - ctr.x), std::atan2(e.y - ctr.y, e.x - ctr.x));
                    const double scale = std::max(10.0, st.curveRadius.at(cvA->id));
                    pushRow(scale * (sweep - targetRad), RowOrigin::Dimension, d.id);
                } else if (cvA && d.entityB == 0 && cvA->type == SketchCurveType::LineSegment) {
                    const Vec2 dir = st.pointPos.at(cvA->p2) - st.pointPos.at(cvA->p1);
                    const double ang = std::atan2(dir.y, dir.x);
                    const double scale = std::max(10.0, dir.length());
                    pushRow(scale * wrapSignedPi(ang - targetRad), RowOrigin::Dimension, d.id);
                }
                break;
            }

            case SketchDimensionKind::Radius: {
                if (cvA && st.curveRadius.count(cvA->id)) {
                    pushRow(st.curveRadius.at(cvA->id) - d.value, RowOrigin::Dimension, d.id);
                }
                break;
            }

            case SketchDimensionKind::Diameter: {
                if (cvA && st.curveRadius.count(cvA->id)) {
                    pushRow(2.0 * st.curveRadius.at(cvA->id) - d.value, RowOrigin::Dimension, d.id);
                }
                break;
            }

            case SketchDimensionKind::Perimeter: {
                double perim = 0.0;
                const auto itChain = st.perimeterCurveIds.find(d.id);
                if (itChain != st.perimeterCurveIds.end()) {
                    for (int cid : itChain->second) {
                        if (const SketchCurveEntity* pcv = sketch.findCurve(cid)) {
                            perim += computeCurveLengthInState(sketch, *pcv, st);
                        }
                    }
                }
                pushRow(perim - d.value, RowOrigin::Dimension, d.id);
                break;
            }
        }
    }
}

double measureDimensionValue(const Sketch& sketch, const SketchDimension& d, const SolverState& st) {
    auto resolvePoint = [&](int id, bool hintIsPoint) -> const Vec2* {
        if (id <= 0) return nullptr;
        if (hintIsPoint || sketch.findCurve(id) == nullptr) {
            auto it = st.pointPos.find(id);
            if (it != st.pointPos.end()) return &it->second;
        }
        return nullptr;
    };
    auto resolveCurve = [&](int id, bool hintIsPoint) -> const SketchCurveEntity* {
        if (id <= 0) return nullptr;
        if (!hintIsPoint || sketch.findPoint(id) == nullptr) {
            return sketch.findCurve(id);
        }
        return nullptr;
    };
    const Vec2* ptA = resolvePoint(d.entityA, d.entityAIsPoint);
    const Vec2* ptB = resolvePoint(d.entityB, d.entityBIsPoint);
    const SketchCurveEntity* cvA = resolveCurve(d.entityA, d.entityAIsPoint);
    const SketchCurveEntity* cvB = resolveCurve(d.entityB, d.entityBIsPoint);

    switch (d.kind) {
        case SketchDimensionKind::HorizontalDistance:
            if (cvA && d.entityB == 0 && cvA->type == SketchCurveType::LineSegment) {
                return std::abs(st.pointPos.at(cvA->p2).x - st.pointPos.at(cvA->p1).x);
            }
            if (ptA && ptB) return std::abs(ptB->x - ptA->x);
            break;
        case SketchDimensionKind::VerticalDistance:
            if (cvA && d.entityB == 0 && cvA->type == SketchCurveType::LineSegment) {
                return std::abs(st.pointPos.at(cvA->p2).y - st.pointPos.at(cvA->p1).y);
            }
            if (ptA && ptB) return std::abs(ptB->y - ptA->y);
            break;
        case SketchDimensionKind::LinearParallel:
            if (cvA && d.entityB == 0) return computeCurveLengthInState(sketch, *cvA, st);
            if (ptA && ptB) return (*ptB - *ptA).length();
            if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                const Vec2 a1 = st.pointPos.at(cvA->p1);
                const Vec2 uA = (st.pointPos.at(cvA->p2) - a1).normalized();
                const Vec2 nA{-uA.y, uA.x};
                const Vec2 midB = (st.pointPos.at(cvB->p1) + st.pointPos.at(cvB->p2)) * 0.5;
                return std::abs((midB - a1).dot(nA));
            }
            break;
        case SketchDimensionKind::PointToLinePerpendicular: {
            const Vec2* p = ptA ? ptA : ptB;
            const SketchCurveEntity* line = (cvB && cvB->type == SketchCurveType::LineSegment)
                                                ? cvB
                                                : ((cvA && cvA->type == SketchCurveType::LineSegment) ? cvA : nullptr);
            if (p && line) {
                const Vec2 l1 = st.pointPos.at(line->p1);
                const Vec2 u = (st.pointPos.at(line->p2) - l1).normalized();
                const Vec2 n{-u.y, u.x};
                return std::abs((*p - l1).dot(n));
            }
            break;
        }
        case SketchDimensionKind::Angular:
            if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                const Vec2 dA = (st.pointPos.at(cvA->p2) - st.pointPos.at(cvA->p1)).normalized();
                const Vec2 dB = (st.pointPos.at(cvB->p2) - st.pointPos.at(cvB->p1)).normalized();
                return std::acos(std::clamp(std::abs(dA.dot(dB)), 0.0, 1.0)) * kRadToDeg;
            }
            break;
        case SketchDimensionKind::Radius:
            if (cvA && st.curveRadius.count(cvA->id)) return st.curveRadius.at(cvA->id);
            break;
        case SketchDimensionKind::Diameter:
            if (cvA && st.curveRadius.count(cvA->id)) return 2.0 * st.curveRadius.at(cvA->id);
            break;
        case SketchDimensionKind::Perimeter: {
            double perim = 0.0;
            auto it = st.perimeterCurveIds.find(d.id);
            if (it != st.perimeterCurveIds.end()) {
                for (int cid : it->second) {
                    if (const SketchCurveEntity* pcv = sketch.findCurve(cid)) {
                        perim += computeCurveLengthInState(sketch, *pcv, st);
                    }
                }
            }
            return perim;
        }
    }
    return d.value;
}

} // namespace

// ============================================================================
// SketchSolverAndTools::solve
// ============================================================================

static SketchSolveReport solveSketch(Sketch& sketch, const ExpressionTable* expressions, std::vector<int>* movable) {
    SketchSolveReport report;

    for (SketchConstraint& c : sketch.constraintsMut()) {
        c.conflicting = false;
    }

    // 1. Dynamically evaluate formula-driven / expression-bound dimensions
    for (SketchDimension& d : sketch.dimensionsMut()) {
        d.conflicting = false;
        if (d.referenceOnly || expressions == nullptr) {
            continue;
        }
        const ExpressionUnit unit =
            (d.kind == SketchDimensionKind::Angular) ? ExpressionUnit::AngleDeg : ExpressionUnit::LengthMm;
        if (!d.expressionName.empty() && expressions->has(d.expressionName)) {
            if (const auto entry = expressions->get(d.expressionName); entry.has_value() && entry->valid) {
                if (!entry->formula.empty()) {
                    const auto liveVal = expressions->evaluateFormula(entry->formula, entry->unit);
                    d.value = liveVal.ok() ? *liveVal.value : entry->cachedValue;
                } else {
                    d.value = entry->cachedValue;
                }
            }
        } else if (!d.formulaText.empty()) {
            const auto evalRes = expressions->evaluateFormula(d.formulaText, unit);
            if (evalRes.ok()) {
                d.value = *evalRes.value;
            }
        }
    }

    if (sketch.points().empty() && sketch.curves().empty()) {
        report.state = SketchDofState::FullyConstrained;
        report.remainingDof = 0;
        report.converged = true;
        report.statusTextZh = "草图完全约束";
        return report;
    }

    // 2. Assemble initial state & parameter vector x
    SolverState st;
    std::vector<double> xInit;

    for (const SketchPointEntity& pt : sketch.points()) {
        st.pointPos[pt.id] = pt.pos;
        st.initPointPos[pt.id] = pt.pos;
        if (!pt.fixed) {
            st.varPointX[pt.id] = static_cast<int>(xInit.size());
            xInit.push_back(pt.pos.x);
            st.varPointY[pt.id] = static_cast<int>(xInit.size());
            xInit.push_back(pt.pos.y);
        }
    }

    for (const SketchCurveEntity& cv : sketch.curves()) {
        if (cv.type == SketchCurveType::Circle || cv.type == SketchCurveType::Arc || cv.type == SketchCurveType::Ellipse) {
            const double r0 = std::max(1e-6, cv.radius);
            st.curveRadius[cv.id] = r0;
            st.initCurveRadius[cv.id] = r0;
            st.varRadius[cv.id] = static_cast<int>(xInit.size());
            xInit.push_back(r0);
        }
        if (cv.type == SketchCurveType::Ellipse) {
            const double b0 = std::max(1e-6, cv.minorRadius);
            st.curveMinorRadius[cv.id] = b0;
            st.initCurveMinorRadius[cv.id] = b0;
            st.curveRotationRad[cv.id] = cv.rotationRad;
            st.initCurveRotationRad[cv.id] = cv.rotationRad;

            st.varMinorRadius[cv.id] = static_cast<int>(xInit.size());
            xInit.push_back(b0);
            st.varRotation[cv.id] = static_cast<int>(xInit.size());
            xInit.push_back(cv.rotationRad * SolverState::kRotScaleMm);
        }
    }

    // Lock initial orientation signs & branches for smooth differentiable residuals
    auto anchorInit = [&](int id, bool isPt) -> std::optional<Vec2> {
        if (id <= 0) return std::nullopt;
        if (isPt || sketch.findCurve(id) == nullptr) {
            auto it = st.initPointPos.find(id);
            if (it != st.initPointPos.end()) return it->second;
        }
        if (const SketchCurveEntity* cv = sketch.findCurve(id)) {
            if (cv->type == SketchCurveType::LineSegment) {
                return (st.initPointPos.at(cv->p1) + st.initPointPos.at(cv->p2)) * 0.5;
            }
            if (cv->p1 > 0 && st.initPointPos.count(cv->p1)) {
                return st.initPointPos.at(cv->p1);
            }
        }
        return std::nullopt;
    };

    for (const SketchConstraint& c : sketch.constraints()) {
        if (c.kind == SketchConstraintKind::ConstantAngle) {
            const double targetRad = c.auxValue * kDegToRad;
            const SketchCurveEntity* cvA = sketch.findCurve(c.entityA);
            const SketchCurveEntity* cvB = sketch.findCurve(c.entityB);
            if (cvA && cvA->type == SketchCurveType::LineSegment && !cvB) {
                const Vec2 d = st.initPointPos.at(cvA->p2) - st.initPointPos.at(cvA->p1);
                const Vec2 uPos{std::cos(targetRad), std::sin(targetRad)};
                st.constraintAngleBranch[c.id] = (uPos.dot(d) >= 0.0) ? 1.0 : -1.0;
            } else if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                const Vec2 dA = st.initPointPos.at(cvA->p2) - st.initPointPos.at(cvA->p1);
                const Vec2 dB = st.initPointPos.at(cvB->p2) - st.initPointPos.at(cvB->p1);
                const double errPos = std::abs(wrapSignedPi(std::atan2(dA.cross(dB), dA.dot(dB)) - targetRad));
                const double errNeg = std::abs(wrapSignedPi(std::atan2(dA.cross(-dB), dA.dot(-dB)) - targetRad));
                st.constraintAngleBranch[c.id] = (errPos <= errNeg) ? 1.0 : -1.0;
            }
        }
    }

    for (const SketchDimension& d : sketch.dimensions()) {
        if (d.kind == SketchDimensionKind::Perimeter) {
            if (d.entityA == 0) {
                std::vector<int> allProfileIds;
                for (const SketchCurveEntity& cv : sketch.curves()) {
                    if (!cv.construction) allProfileIds.push_back(cv.id);
                }
                st.perimeterCurveIds[d.id] = std::move(allProfileIds);
            } else {
                st.perimeterCurveIds[d.id] = findConnectedNonConstructionChain(sketch, d.entityA);
            }
        }

        if (d.kind == SketchDimensionKind::HorizontalDistance) {
            const SketchCurveEntity* cvA = (!d.entityAIsPoint) ? sketch.findCurve(d.entityA) : nullptr;
            if (cvA && d.entityB == 0 && cvA->type == SketchCurveType::LineSegment) {
                const double dx = st.initPointPos.at(cvA->p2).x - st.initPointPos.at(cvA->p1).x;
                st.dimSign[d.id] = (dx >= 0.0 || d.value < 0.0) ? 1.0 : -1.0;
            } else {
                const auto a0 = anchorInit(d.entityA, d.entityAIsPoint);
                const auto b0 = anchorInit(d.entityB, d.entityBIsPoint);
                if (a0 && b0) {
                    st.dimSign[d.id] = ((b0->x - a0->x) >= 0.0 || d.value < 0.0) ? 1.0 : -1.0;
                }
            }
        } else if (d.kind == SketchDimensionKind::VerticalDistance) {
            const SketchCurveEntity* cvA = (!d.entityAIsPoint) ? sketch.findCurve(d.entityA) : nullptr;
            if (cvA && d.entityB == 0 && cvA->type == SketchCurveType::LineSegment) {
                const double dy = st.initPointPos.at(cvA->p2).y - st.initPointPos.at(cvA->p1).y;
                st.dimSign[d.id] = (dy >= 0.0 || d.value < 0.0) ? 1.0 : -1.0;
            } else {
                const auto a0 = anchorInit(d.entityA, d.entityAIsPoint);
                const auto b0 = anchorInit(d.entityB, d.entityBIsPoint);
                if (a0 && b0) {
                    st.dimSign[d.id] = ((b0->y - a0->y) >= 0.0 || d.value < 0.0) ? 1.0 : -1.0;
                }
            }
        } else if (d.kind == SketchDimensionKind::LinearParallel || d.kind == SketchDimensionKind::PointToLinePerpendicular) {
            const SketchCurveEntity* cvA = (!d.entityAIsPoint) ? sketch.findCurve(d.entityA) : nullptr;
            const SketchCurveEntity* cvB = (!d.entityBIsPoint) ? sketch.findCurve(d.entityB) : nullptr;
            if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                const Vec2 a1 = st.initPointPos.at(cvA->p1);
                const Vec2 uA = (st.initPointPos.at(cvA->p2) - a1).normalized();
                const Vec2 nA{-uA.y, uA.x};
                const Vec2 midB = (st.initPointPos.at(cvB->p1) + st.initPointPos.at(cvB->p2)) * 0.5;
                st.dimSign[d.id] = ((midB - a1).dot(nA) >= 0.0 || d.value == 0.0) ? 1.0 : -1.0;
            } else {
                const auto pPt = d.entityAIsPoint ? anchorInit(d.entityA, true) : anchorInit(d.entityB, true);
                const SketchCurveEntity* line = (cvB && cvB->type == SketchCurveType::LineSegment)
                                                    ? cvB
                                                    : ((cvA && cvA->type == SketchCurveType::LineSegment) ? cvA : nullptr);
                if (pPt && line) {
                    const Vec2 l1 = st.initPointPos.at(line->p1);
                    const Vec2 u = (st.initPointPos.at(line->p2) - l1).normalized();
                    const Vec2 n{-u.y, u.x};
                    st.dimSign[d.id] = ((*pPt - l1).dot(n) >= 0.0 || d.value == 0.0) ? 1.0 : -1.0;
                }
            }
        } else if (d.kind == SketchDimensionKind::Angular) {
            const SketchCurveEntity* cvA = (!d.entityAIsPoint) ? sketch.findCurve(d.entityA) : nullptr;
            const SketchCurveEntity* cvB = (!d.entityBIsPoint) ? sketch.findCurve(d.entityB) : nullptr;
            if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                const Vec2 dA = st.initPointPos.at(cvA->p2) - st.initPointPos.at(cvA->p1);
                const Vec2 dB = st.initPointPos.at(cvB->p2) - st.initPointPos.at(cvB->p1);
                const double targetRad = d.value * kDegToRad;
                double bestErr = std::numeric_limits<double>::max();
                std::pair<double, double> bestBranch{1.0, 1.0};
                for (double dirS : {1.0, -1.0}) {
                    for (double angS : {1.0, -1.0}) {
                        const Vec2 vB = dB * dirS;
                        const double ang = angS * std::atan2(dA.cross(vB), dA.dot(vB));
                        const double err = std::abs(wrapSignedPi(ang - targetRad));
                        if (err < bestErr) {
                            bestErr = err;
                            bestBranch = {dirS, angS};
                        }
                    }
                }
                st.dimAngularBranch[d.id] = bestBranch;
            }
        }
    }

    auto unpackX = [&](const Eigen::VectorXd& xVec) {
        for (const auto& [pid, idxX] : st.varPointX) {
            const int idxY = st.varPointY.at(pid);
            st.pointPos[pid] = Vec2{xVec(idxX), xVec(idxY)};
        }
        for (const auto& [cid, idxR] : st.varRadius) {
            st.curveRadius[cid] = std::max(1e-6, std::abs(xVec(idxR)));
        }
        for (const auto& [cid, idxB] : st.varMinorRadius) {
            st.curveMinorRadius[cid] = std::max(1e-6, std::abs(xVec(idxB)));
        }
        for (const auto& [cid, idxRot] : st.varRotation) {
            st.curveRotationRad[cid] = xVec(idxRot) / SolverState::kRotScaleMm;
        }
    };

    const int numVars = static_cast<int>(xInit.size());
    Eigen::VectorXd x(numVars);
    for (int j = 0; j < numVars; ++j) {
        x(j) = xInit[j];
    }

    std::vector<double> rStd;
    std::vector<RowMeta> rowMeta;
    unpackX(x);
    buildResiduals(sketch, st, rStd, &rowMeta);
    const int numRows = static_cast<int>(rStd.size());

    auto evalR = [&](const Eigen::VectorXd& xVec) -> Eigen::VectorXd {
        unpackX(xVec);
        buildResiduals(sketch, st, rStd, nullptr);
        Eigen::VectorXd res(static_cast<Eigen::Index>(rStd.size()));
        for (std::size_t i = 0; i < rStd.size(); ++i) {
            res(static_cast<Eigen::Index>(i)) = rStd[i];
        }
        return res;
    };

    auto computeJacobian = [&](const Eigen::VectorXd& xBase) -> Eigen::MatrixXd {
        Eigen::MatrixXd J = Eigen::MatrixXd::Zero(numRows, numVars);
        if (numRows == 0 || numVars == 0) {
            return J;
        }
        Eigen::VectorXd xPert = xBase;
        for (int j = 0; j < numVars; ++j) {
            const double h = 1e-7 * std::max(1.0, std::abs(xBase(j)));
            xPert(j) = xBase(j) + h;
            const Eigen::VectorXd rPlus = evalR(xPert);
            xPert(j) = xBase(j) - h;
            const Eigen::VectorXd rMinus = evalR(xPert);
            xPert(j) = xBase(j);
            J.col(j) = (rPlus - rMinus) / (2.0 * h);
        }
        return J;
    };

    auto collectMovable = [&](const Eigen::MatrixXd* nullspace) {
        if (!movable) return;
        auto freeVariable = [&](const auto& indices, int id) {
            const auto it = indices.find(id);
            return it != indices.end() && (!nullspace || nullspace->row(it->second).norm() > 1e-7);
        };
        auto freePoint = [&](int id) { return freeVariable(st.varPointX, id) || freeVariable(st.varPointY, id); };
        for (const auto& c : sketch.curves()) {
            if (freePoint(c.p1) || freePoint(c.p2) || freePoint(c.p3) ||
                std::any_of(c.splinePoints.begin(), c.splinePoints.end(), freePoint) ||
                freeVariable(st.varRadius, c.id) || freeVariable(st.varMinorRadius, c.id) ||
                freeVariable(st.varRotation, c.id)) movable->push_back(c.id);
        }
    };

    if (numRows == 0) {
        collectMovable(nullptr);
        for (auto& d : sketch.dimensionsMut()) if (d.referenceOnly) d.value = measureDimensionValue(sketch, d, st);
        report.remainingDof = numVars;
        report.maxResidual = 0.0;
        report.converged = true;
        if (numVars == 0) {
            report.state = SketchDofState::FullyConstrained;
            report.statusTextZh = "草图完全约束";
        } else {
            report.state = SketchDofState::UnderConstrained;
            report.statusTextZh = "草图需要 " + std::to_string(numVars) + " 个约束";
        }
        return report;
    }

    Eigen::VectorXd r = evalR(x);
    double maxRes = (r.size() > 0) ? r.lpNorm<Eigen::Infinity>() : 0.0;
    double cost = 0.5 * r.squaredNorm();

    // 3. Damped Levenberg-Marquardt Solver ((J^T J + lambda I) dx = -J^T r)
    if (numVars > 0 && maxRes >= 1e-7) {
        double lambda = 1e-6;
        constexpr int kMaxIterations = 80;

        for (int iter = 0; iter < kMaxIterations; ++iter) {
            if (maxRes < 1e-7) {
                break;
            }
            const Eigen::MatrixXd J = computeJacobian(x);
            const Eigen::MatrixXd JtJ = J.transpose() * J;
            const Eigen::VectorXd negJtr = -J.transpose() * r;

            if (negJtr.lpNorm<Eigen::Infinity>() < 1e-13) {
                break;
            }

            bool accepted = false;
            Eigen::VectorXd dx = Eigen::VectorXd::Zero(numVars);
            for (int sub = 0; sub < 10; ++sub) {
                Eigen::MatrixXd lhs = JtJ;
                for (int j = 0; j < numVars; ++j) {
                    lhs(j, j) += lambda * std::max(1.0, JtJ(j, j)) + 1e-12;
                }

                Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qrSolver(lhs);
                dx = qrSolver.solve(negJtr);

                const double stepNorm = dx.norm();
                if (!std::isfinite(stepNorm)) {
                    lambda *= 10.0;
                    continue;
                }
                if (stepNorm > 250.0) {
                    dx *= (250.0 / stepNorm);
                }

                Eigen::VectorXd xTry = x + dx;
                // Keep radii strictly positive
                for (const auto& [cid, idxR] : st.varRadius) {
                    if (xTry(idxR) < 1e-5) xTry(idxR) = 1e-5;
                }
                for (const auto& [cid, idxB] : st.varMinorRadius) {
                    if (xTry(idxB) < 1e-5) xTry(idxB) = 1e-5;
                }

                const Eigen::VectorXd rTry = evalR(xTry);
                const double costTry = 0.5 * rTry.squaredNorm();
                const double maxResTry = rTry.lpNorm<Eigen::Infinity>();

                if (costTry < cost || maxResTry < maxRes) {
                    x = xTry;
                    r = rTry;
                    cost = costTry;
                    maxRes = maxResTry;
                    lambda = std::max(1e-11, lambda * 0.3);
                    accepted = true;
                    break;
                }
                lambda = std::min(1e9, lambda * 8.0);
            }

            report.iterations = iter + 1;
            if (!accepted || dx.lpNorm<Eigen::Infinity>() < 1e-12) {
                break;
            }
        }
    }

    // Write converged coordinates & curve parameters back into Sketch
    unpackX(x);
    r = evalR(x);
    maxRes = (r.size() > 0) ? r.lpNorm<Eigen::Infinity>() : 0.0;

    for (SketchPointEntity& pt : sketch.pointsMut()) {
        if (!pt.fixed && st.pointPos.count(pt.id)) {
            pt.pos = st.pointPos.at(pt.id);
        }
    }
    for (SketchCurveEntity& cv : sketch.curvesMut()) {
        if (st.curveRadius.count(cv.id)) {
            cv.radius = std::max(1e-6, st.curveRadius.at(cv.id));
        }
        if (st.curveMinorRadius.count(cv.id)) {
            cv.minorRadius = std::max(1e-6, st.curveMinorRadius.at(cv.id));
        }
        if (st.curveRotationRad.count(cv.id)) {
            cv.rotationRad = st.curveRotationRad.at(cv.id);
        }
    }

    // Update driven (reference-only) dimension values to live geometry
    for (SketchDimension& d : sketch.dimensionsMut()) {
        if (d.referenceOnly) {
            d.value = measureDimensionValue(sketch, d, st);
        }
    }

    // 4. Numerical Rank & Exact DOF / Over-Constrained Conflict Diagnosis via ColPivHouseholderQR
    int rank = 0;
    if (numVars > 0 && numRows > 0) {
        const Eigen::MatrixXd JFinal = computeJacobian(x);
        if (movable) {
            Eigen::FullPivLU<Eigen::MatrixXd> lu(JFinal);
            lu.setThreshold(1e-6);
            if (lu.dimensionOfKernel() > 0) {
                Eigen::MatrixXd kernel = lu.kernel();
                kernel.colwise().normalize();
                collectMovable(&kernel);
            }
        }
        Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qrRank(JFinal);
        qrRank.setThreshold(1e-6);
        if (qrRank.maxPivot() > 1e-9) {
            rank = static_cast<int>(qrRank.rank());
        }
    }

    const int remainingDof = std::max(0, numVars - rank);
    report.remainingDof = remainingDof;
    report.maxResidual = maxRes;

    if (maxRes > 1e-4) {
        report.state = SketchDofState::OverConstrained;
        report.converged = false;

        std::set<int> conflictConstraints;
        std::set<int> conflictDimensions;
        const double conflictThresh = std::max(1e-4, 0.1 * maxRes);

        for (int i = 0; i < numRows; ++i) {
            if (std::abs(r(i)) >= conflictThresh) {
                if (rowMeta[i].origin == RowOrigin::Constraint) {
                    conflictConstraints.insert(rowMeta[i].sourceId);
                } else if (rowMeta[i].origin == RowOrigin::Dimension) {
                    conflictDimensions.insert(rowMeta[i].sourceId);
                }
            }
        }

        for (SketchConstraint& c : sketch.constraintsMut()) {
            if (conflictConstraints.count(c.id)) {
                c.conflicting = true;
            }
        }
        for (SketchDimension& d : sketch.dimensionsMut()) {
            if (conflictDimensions.count(d.id)) {
                d.conflicting = true;
            }
        }

        report.conflictingConstraintIds.assign(conflictConstraints.begin(), conflictConstraints.end());
        report.conflictingDimensionIds.assign(conflictDimensions.begin(), conflictDimensions.end());
        report.redundantOrConflictingCount = std::max(
            1, std::max(numRows - rank, static_cast<int>(conflictConstraints.size() + conflictDimensions.size())));
        report.statusTextZh = "草图存在过约束冲突";
    } else {
        report.converged = true;
        report.redundantOrConflictingCount = std::max(0, numRows - rank);
        if (remainingDof == 0) {
            report.state = SketchDofState::FullyConstrained;
            report.statusTextZh = "草图完全约束";
        } else {
            report.state = SketchDofState::UnderConstrained;
            report.statusTextZh = "草图需要 " + std::to_string(remainingDof) + " 个约束";
        }
    }

    return report;
}

// ============================================================================
// 2D Curve Projection, Evaluation & Intersection Primitives for Sketch Tools
// ============================================================================

SketchSolveReport SketchSolverAndTools::solve(Sketch& sketch, const ExpressionTable* expressions) {
    return solveSketch(sketch, expressions, nullptr);
}

std::vector<int> SketchSolverAndTools::findMovableCurveIds(const Sketch& sketch) {
    Sketch copy = sketch;
    std::vector<int> ids;
    solveSketch(copy, nullptr, &ids);
    return ids;
}

namespace {

struct CurveClosestHit {
    Vec2 pointUV{0.0, 0.0};
    double param = 0.0; // Line/Arc/Spline: [0, 1]; Circle/Ellipse: [0, 2*pi)
    double distance = std::numeric_limits<double>::max();
};

CurveClosestHit closestPointOnSketchCurve(const Sketch& sketch, const SketchCurveEntity& cv, const Vec2& queryUV) {
    CurveClosestHit hit;
    switch (cv.type) {
        case SketchCurveType::LineSegment: {
            const auto* p1 = sketch.findPoint(cv.p1);
            const auto* p2 = sketch.findPoint(cv.p2);
            if (!p1 || !p2) return hit;
            const Vec2 d = p2->pos - p1->pos;
            const double lenSq = d.lengthSq();
            const double t = (lenSq > 1e-14) ? std::clamp((queryUV - p1->pos).dot(d) / lenSq, 0.0, 1.0) : 0.0;
            hit.param = t;
            hit.pointUV = p1->pos + d * t;
            hit.distance = (queryUV - hit.pointUV).length();
            return hit;
        }
        case SketchCurveType::Circle: {
            const auto* ctr = sketch.findPoint(cv.p1);
            if (!ctr) return hit;
            const Vec2 dir = queryUV - ctr->pos;
            const double ang = (dir.lengthSq() > 1e-14) ? wrapTwoPi(std::atan2(dir.y, dir.x)) : 0.0;
            hit.param = ang;
            hit.pointUV = ctr->pos + Vec2{cv.radius * std::cos(ang), cv.radius * std::sin(ang)};
            hit.distance = (queryUV - hit.pointUV).length();
            return hit;
        }
        case SketchCurveType::Arc: {
            const auto* ctr = sketch.findPoint(cv.p1);
            const auto* sPt = sketch.findPoint(cv.p2);
            const auto* ePt = sketch.findPoint(cv.p3);
            if (!ctr || !sPt || !ePt) return hit;
            const double aS = std::atan2(sPt->pos.y - ctr->pos.y, sPt->pos.x - ctr->pos.x);
            const double aE = std::atan2(ePt->pos.y - ctr->pos.y, ePt->pos.x - ctr->pos.x);
            const double sweep = ccwSweepRad(aS, aE);
            const Vec2 dir = queryUV - ctr->pos;
            const double ang = (dir.lengthSq() > 1e-14) ? std::atan2(dir.y, dir.x) : aS;
            const double delta = wrapTwoPi(ang - aS);
            if (delta <= sweep) {
                hit.param = delta / sweep;
                hit.pointUV = ctr->pos + Vec2{cv.radius * std::cos(ang), cv.radius * std::sin(ang)};
            } else {
                const double dStart = (queryUV - sPt->pos).length();
                const double dEnd = (queryUV - ePt->pos).length();
                if (dStart <= dEnd) {
                    hit.param = 0.0;
                    hit.pointUV = sPt->pos;
                } else {
                    hit.param = 1.0;
                    hit.pointUV = ePt->pos;
                }
            }
            hit.distance = (queryUV - hit.pointUV).length();
            return hit;
        }
        case SketchCurveType::Ellipse: {
            const auto* ctr = sketch.findPoint(cv.p1);
            if (!ctr) return hit;
            const double cs = std::cos(cv.rotationRad);
            const double sn = std::sin(cv.rotationRad);
            auto evalElips = [&](double ang) -> Vec2 {
                const double lx = cv.radius * std::cos(ang);
                const double ly = cv.minorRadius * std::sin(ang);
                return ctr->pos + Vec2{lx * cs - ly * sn, lx * sn + ly * cs};
            };
            const int N = 72;
            for (int i = 0; i < N; ++i) {
                const double ang = kTwoPi * static_cast<double>(i) / static_cast<double>(N);
                const Vec2 p = evalElips(ang);
                const double dist = (queryUV - p).length();
                if (dist < hit.distance) {
                    hit.distance = dist;
                    hit.param = ang;
                    hit.pointUV = p;
                }
            }
            // Refine angle via Newton steps
            double ang = hit.param;
            for (int it = 0; it < 6; ++it) {
                const Vec2 p = evalElips(ang);
                const Vec2 dp{
                    (-cv.radius * std::sin(ang)) * cs - (cv.minorRadius * std::cos(ang)) * sn,
                    (-cv.radius * std::sin(ang)) * sn + (cv.minorRadius * std::cos(ang)) * cs};
                const double dpSq = dp.lengthSq();
                if (dpSq < 1e-14) break;
                ang += (queryUV - p).dot(dp) / dpSq;
            }
            hit.param = wrapTwoPi(ang);
            hit.pointUV = evalElips(hit.param);
            hit.distance = (queryUV - hit.pointUV).length();
            return hit;
        }
        case SketchCurveType::Spline: {
            std::vector<Vec2> pts;
            for (int pid : cv.splinePoints) {
                if (const auto* pt = sketch.findPoint(pid)) pts.push_back(pt->pos);
            }
            if (pts.size() < 2) return hit;
            const int N = 64;
            for (int i = 0; i <= N; ++i) {
                const double u = static_cast<double>(i) / static_cast<double>(N);
                const Vec2 p = evalCatmullRomSpline(pts, u);
                const double dist = (queryUV - p).length();
                if (dist < hit.distance) {
                    hit.distance = dist;
                    hit.param = u;
                    hit.pointUV = p;
                }
            }
            return hit;
        }
    }
    return hit;
}

bool intersectInfiniteLines(const Vec2& a1, const Vec2& a2, const Vec2& b1, const Vec2& b2,
                            Vec2& ptOut, double* tAOut = nullptr, double* tBOut = nullptr) {
    const Vec2 dA = a2 - a1;
    const Vec2 dB = b2 - b1;
    const double denom = dA.cross(dB);
    if (std::abs(denom) < 1e-11 * std::max(1.0, std::sqrt(dA.lengthSq() * dB.lengthSq()))) {
        return false;
    }
    const Vec2 ab = b1 - a1;
    const double tA = ab.cross(dB) / denom;
    const double tB = ab.cross(dA) / denom;
    ptOut = a1 + dA * tA;
    if (tAOut) *tAOut = tA;
    if (tBOut) *tBOut = tB;
    return true;
}

std::vector<Vec2> intersectLineWithCircle(const Vec2& l1, const Vec2& l2, bool finiteSegment,
                                          const Vec2& center, double radius) {
    std::vector<Vec2> out;
    const Vec2 d = l2 - l1;
    const double a = d.lengthSq();
    if (a < 1e-14) return out;
    const Vec2 f = l1 - center;
    const double b = 2.0 * f.dot(d);
    const double c = f.lengthSq() - radius * radius;
    double disc = b * b - 4.0 * a * c;
    if (disc < -1e-9) return out;
    if (disc < 0.0) disc = 0.0;
    const double sqrtDisc = std::sqrt(disc);
    const double t1 = (-b - sqrtDisc) / (2.0 * a);
    const double t2 = (-b + sqrtDisc) / (2.0 * a);
    auto acceptT = [&](double t) {
        if (!finiteSegment || (t >= -1e-7 && t <= 1.0 + 1e-7)) {
            const Vec2 p = l1 + d * (finiteSegment ? std::clamp(t, 0.0, 1.0) : t);
            if (out.empty() || (out.back() - p).length() > 1e-6) {
                out.push_back(p);
            }
        }
    };
    acceptT(t1);
    acceptT(t2);
    return out;
}

std::vector<Vec2> intersectCircleWithCircle(const Vec2& c1, double r1, const Vec2& c2, double r2) {
    std::vector<Vec2> out;
    const Vec2 delta = c2 - c1;
    const double d = delta.length();
    if (d < 1e-10 || d > r1 + r2 + 1e-7 || d < std::abs(r1 - r2) - 1e-7) {
        return out;
    }
    const double a = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
    double hSq = r1 * r1 - a * a;
    if (hSq < -1e-8) return out;
    if (hSq < 0.0) hSq = 0.0;
    const double h = std::sqrt(hSq);
    const Vec2 u = delta / d;
    const Vec2 perp{-u.y, u.x};
    const Vec2 mid = c1 + u * a;
    out.push_back(mid + perp * h);
    if (h > 1e-7) {
        out.push_back(mid - perp * h);
    }
    return out;
}

bool pointOnArcFilter(const Sketch& sketch, const SketchCurveEntity& arcCv, const Vec2& pt, double tolRad = 1e-5) {
    if (arcCv.type != SketchCurveType::Arc) return true;
    const auto* ctr = sketch.findPoint(arcCv.p1);
    const auto* sPt = sketch.findPoint(arcCv.p2);
    const auto* ePt = sketch.findPoint(arcCv.p3);
    if (!ctr || !sPt || !ePt) return false;
    const double aS = std::atan2(sPt->pos.y - ctr->pos.y, sPt->pos.x - ctr->pos.x);
    const double aE = std::atan2(ePt->pos.y - ctr->pos.y, ePt->pos.x - ctr->pos.x);
    const double sweep = ccwSweepRad(aS, aE);
    const double ang = std::atan2(pt.y - ctr->pos.y, pt.x - ctr->pos.x);
    return angleInCcwSweep(ang, aS, sweep, tolRad);
}

std::vector<Vec2> sampleSingleCurvePolyline(const Sketch& sketch, const SketchCurveEntity& cv, int subdiv = 64) {
    std::vector<Vec2> poly;
    switch (cv.type) {
        case SketchCurveType::LineSegment: {
            const auto* p1 = sketch.findPoint(cv.p1);
            const auto* p2 = sketch.findPoint(cv.p2);
            if (p1 && p2) {
                poly.push_back(p1->pos);
                poly.push_back(p2->pos);
            }
            break;
        }
        case SketchCurveType::Circle: {
            const auto* ctr = sketch.findPoint(cv.p1);
            if (ctr) {
                for (int i = 0; i <= subdiv; ++i) {
                    const double a = kTwoPi * static_cast<double>(i) / static_cast<double>(subdiv);
                    poly.push_back(ctr->pos + Vec2{cv.radius * std::cos(a), cv.radius * std::sin(a)});
                }
            }
            break;
        }
        case SketchCurveType::Arc: {
            const auto* ctr = sketch.findPoint(cv.p1);
            const auto* sPt = sketch.findPoint(cv.p2);
            const auto* ePt = sketch.findPoint(cv.p3);
            if (ctr && sPt && ePt) {
                const double aS = std::atan2(sPt->pos.y - ctr->pos.y, sPt->pos.x - ctr->pos.x);
                const double aE = std::atan2(ePt->pos.y - ctr->pos.y, ePt->pos.x - ctr->pos.x);
                const double sweep = ccwSweepRad(aS, aE);
                const int n = std::max(6, static_cast<int>(std::ceil(subdiv * sweep / kTwoPi)));
                poly.push_back(sPt->pos);
                for (int i = 1; i < n; ++i) {
                    const double a = aS + sweep * static_cast<double>(i) / static_cast<double>(n);
                    poly.push_back(ctr->pos + Vec2{cv.radius * std::cos(a), cv.radius * std::sin(a)});
                }
                poly.push_back(ePt->pos);
            }
            break;
        }
        case SketchCurveType::Ellipse: {
            const auto* ctr = sketch.findPoint(cv.p1);
            if (ctr) {
                const double cs = std::cos(cv.rotationRad);
                const double sn = std::sin(cv.rotationRad);
                for (int i = 0; i <= subdiv; ++i) {
                    const double a = kTwoPi * static_cast<double>(i) / static_cast<double>(subdiv);
                    const double lx = cv.radius * std::cos(a);
                    const double ly = cv.minorRadius * std::sin(a);
                    poly.push_back(ctr->pos + Vec2{lx * cs - ly * sn, lx * sn + ly * cs});
                }
            }
            break;
        }
        case SketchCurveType::Spline: {
            std::vector<Vec2> pts;
            for (int pid : cv.splinePoints) {
                if (const auto* pt = sketch.findPoint(pid)) pts.push_back(pt->pos);
            }
            if (pts.size() >= 2) {
                for (int i = 0; i <= subdiv; ++i) {
                    poly.push_back(evalCatmullRomSpline(pts, static_cast<double>(i) / static_cast<double>(subdiv)));
                }
            }
            break;
        }
    }
    return poly;
}

std::vector<Vec2> intersectSketchCurves(const Sketch& sketch, const SketchCurveEntity& a, const SketchCurveEntity& b) {
    std::vector<Vec2> result;
    if (a.id == b.id) return result;

    const bool aCircLike = (a.type == SketchCurveType::Circle || a.type == SketchCurveType::Arc);
    const bool bCircLike = (b.type == SketchCurveType::Circle || b.type == SketchCurveType::Arc);

    if (a.type == SketchCurveType::LineSegment && b.type == SketchCurveType::LineSegment) {
        const auto* a1 = sketch.findPoint(a.p1);
        const auto* a2 = sketch.findPoint(a.p2);
        const auto* b1 = sketch.findPoint(b.p1);
        const auto* b2 = sketch.findPoint(b.p2);
        if (!a1 || !a2 || !b1 || !b2) return result;
        Vec2 ip;
        double tA = 0.0, tB = 0.0;
        if (intersectInfiniteLines(a1->pos, a2->pos, b1->pos, b2->pos, ip, &tA, &tB)) {
            if (tA >= -1e-7 && tA <= 1.0 + 1e-7 && tB >= -1e-7 && tB <= 1.0 + 1e-7) {
                result.push_back(ip);
            }
        }
        return result;
    }

    if (a.type == SketchCurveType::LineSegment && bCircLike) {
        const auto* a1 = sketch.findPoint(a.p1);
        const auto* a2 = sketch.findPoint(a.p2);
        const auto* ctr = sketch.findPoint(b.p1);
        if (!a1 || !a2 || !ctr) return result;
        for (const Vec2& p : intersectLineWithCircle(a1->pos, a2->pos, true, ctr->pos, b.radius)) {
            if (pointOnArcFilter(sketch, b, p)) {
                result.push_back(p);
            }
        }
        return result;
    }

    if (aCircLike && b.type == SketchCurveType::LineSegment) {
        return intersectSketchCurves(sketch, b, a);
    }

    if (aCircLike && bCircLike) {
        const auto* c1 = sketch.findPoint(a.p1);
        const auto* c2 = sketch.findPoint(b.p1);
        if (!c1 || !c2) return result;
        for (const Vec2& p : intersectCircleWithCircle(c1->pos, a.radius, c2->pos, b.radius)) {
            if (pointOnArcFilter(sketch, a, p) && pointOnArcFilter(sketch, b, p)) {
                result.push_back(p);
            }
        }
        return result;
    }

    // General fallback for Ellipse / Spline curves via dense polyline segment intersections
    const std::vector<Vec2> polyA = sampleSingleCurvePolyline(sketch, a, 96);
    const std::vector<Vec2> polyB = sampleSingleCurvePolyline(sketch, b, 96);
    for (std::size_t i = 0; i + 1 < polyA.size(); ++i) {
        for (std::size_t j = 0; j + 1 < polyB.size(); ++j) {
            Vec2 ip;
            double tA = 0.0, tB = 0.0;
            if (intersectInfiniteLines(polyA[i], polyA[i + 1], polyB[j], polyB[j + 1], ip, &tA, &tB)) {
                if (tA >= -1e-5 && tA <= 1.0 + 1e-5 && tB >= -1e-5 && tB <= 1.0 + 1e-5) {
                    bool dup = false;
                    for (const Vec2& ex : result) {
                        if ((ex - ip).length() < 1e-4) {
                            dup = true;
                            break;
                        }
                    }
                    if (!dup) result.push_back(ip);
                }
            }
        }
    }
    return result;
}

bool isPointUsedByAnyEntity(const Sketch& sketch, int pointId) {
    for (const SketchCurveEntity& cv : sketch.curves()) {
        if (cv.p1 == pointId || cv.p2 == pointId || cv.p3 == pointId) return true;
        if (std::find(cv.splinePoints.begin(), cv.splinePoints.end(), pointId) != cv.splinePoints.end()) return true;
    }
    for (const SketchConstraint& c : sketch.constraints()) {
        if ((c.entityAIsPoint && c.entityA == pointId) ||
            (c.entityBIsPoint && c.entityB == pointId) ||
            (c.entityC == pointId)) {
            return true;
        }
    }
    for (const SketchDimension& d : sketch.dimensions()) {
        if ((d.entityAIsPoint && d.entityA == pointId) ||
            (d.entityBIsPoint && d.entityB == pointId)) {
            return true;
        }
    }
    return false;
}

void cleanupOrphanPoints(Sketch& sketch, const std::vector<int>& candidatePointIds) {
    for (int pid : candidatePointIds) {
        if (pid > 0 && sketch.findPoint(pid) && !isPointUsedByAnyEntity(sketch, pid)) {
            sketch.removePoint(pid);
        }
    }
}

} // namespace

// ============================================================================
// SketchSolverAndTools::snapCursor
// ============================================================================

namespace {

std::pair<int, int> curveEndpoints(const SketchCurveEntity& c) {
    if (c.type == SketchCurveType::Arc) return {c.p2, c.p3};
    if (c.type == SketchCurveType::LineSegment || c.type == SketchCurveType::Spline) return {c.p1, c.p2};
    return {};
}

template<class F>
void visitCurvePointIds(SketchCurveEntity& c, F visit) {
    for (int* id : {&c.p1, &c.p2, &c.p3}) if (*id) visit(*id);
    for (int& id : c.splinePoints) visit(id);
}

// A spatial index scoped to one import or one pattern instance. Neighboring cells
// are searched as well so rounding at a cell boundary cannot leave a crack.
class EndpointIndex {
public:
    int findOrInsert(const Vec2& uv, int id) {
        const auto x = static_cast<long long>(std::floor(uv.x / tolerance));
        const auto y = static_cast<long long>(std::floor(uv.y / tolerance));
        for (int dx = -1; dx <= 1; ++dx) for (int dy = -1; dy <= 1; ++dy) {
            auto cell = cells.find({x + dx, y + dy});
            if (cell != cells.end()) for (const auto& [p, pointId] : cell->second)
                if ((p - uv).lengthSq() <= tolerance * tolerance) return pointId;
        }
        if (id) cells[{x, y}].emplace_back(uv, id);
        return id;
    }
private:
    static constexpr double tolerance = 1e-4;
    std::map<std::pair<long long, long long>, std::vector<std::pair<Vec2, int>>> cells;
};

void weldEndpoints(Sketch& sketch, SketchCurveEntity& curve, EndpointIndex& index) {
    const auto [first, last] = curveEndpoints(curve);
    for (int id : {first, last}) {
        const auto* pt = sketch.findPoint(id);
        if (!pt) continue;
        const int canonical = index.findOrInsert(pt->pos, id);
        if (canonical == id) continue;
        visitCurvePointIds(curve, [&](int& ref) { if (ref == id) ref = canonical; });
        cleanupOrphanPoints(sketch, {id});
    }
}

Vec2 rotatedUV(const Vec2& p, double angle) {
    const double c = std::cos(angle), s = std::sin(angle);
    return {c * p.x - s * p.y, s * p.x + c * p.y};
}

void appendPatternInstance(Sketch& sketch, const std::set<int>& ids, const Vec2& offset,
                           const Vec2& pivot, double angle, std::vector<int>& created) {
    std::unordered_map<int, int> mappedPoints;
    EndpointIndex endpoints;
    for (int id : ids) {
        const auto* source = sketch.findCurve(id);
        if (!source) continue;
        const auto original = *source; // Primitive creation can reallocate the curve vector.
        auto position = [&](int pid) {
            return pivot + rotatedUV(sketch.findPoint(pid)->pos - pivot, angle) + offset;
        };
        int copy = 0;
        switch (original.type) {
        case SketchCurveType::LineSegment:
            if ((position(original.p1) - position(original.p2)).length() < 1e-7) break;
            copy = sketch.addLineSegment(position(original.p1), position(original.p2), original.construction);
            break;
        case SketchCurveType::Arc:
            copy = sketch.addArcCenterEndpoints(position(original.p1), position(original.p2), position(original.p3),
                                                original.construction);
            break;
        case SketchCurveType::Circle:
            copy = sketch.addCircle(position(original.p1), original.radius, original.construction);
            break;
        case SketchCurveType::Ellipse:
            copy = sketch.addEllipse(position(original.p1), original.radius, original.minorRadius,
                                     original.rotationRad + angle, original.construction);
            break;
        case SketchCurveType::Spline: {
            std::vector<Vec2> pts;
            for (int pid : original.splinePoints) pts.push_back(position(pid));
            copy = sketch.addSpline(pts, original.construction);
            break;
        }
        }
        auto* curve = sketch.findCurve(copy);
        if (!curve) continue;
        std::vector<int> discarded;
        auto remap = [&](int oldId, int& newId, bool endpoint) {
            if (!oldId || !newId) return;
            const int generated = newId;
            const auto mapped = mappedPoints.find(oldId);
            if (mapped != mappedPoints.end()) newId = mapped->second;
            if (endpoint) newId = endpoints.findOrInsert(position(oldId), newId);
            mappedPoints[oldId] = newId;
            if (generated != newId) discarded.push_back(generated);
        };
        auto [a,b] = curveEndpoints(original);
        remap(original.p1, curve->p1, original.p1 == a || original.p1 == b);
        remap(original.p2, curve->p2, original.p2 == a || original.p2 == b);
        remap(original.p3, curve->p3, original.p3 == a || original.p3 == b);
        for (size_t i = 0; i < curve->splinePoints.size(); ++i)
            remap(original.splinePoints[i], curve->splinePoints[i], false);
        cleanupOrphanPoints(sketch, discarded);
        created.push_back(copy);
    }
}

} // namespace

bool SketchSolverAndTools::makeCorner(Sketch& sketch, int curveIdA, const Vec2& keepSideA,
                                     int curveIdB, const Vec2& keepSideB) {
    const auto* a = sketch.findCurve(curveIdA);
    const auto* b = sketch.findCurve(curveIdB);
    auto supported = [](const SketchCurveEntity* c) {
        return c && (c->type == SketchCurveType::LineSegment || c->type == SketchCurveType::Arc);
    };
    if (a == b || !supported(a) || !supported(b)) return false;
    auto pos = [&](int id) { return sketch.findPoint(id)->pos; };
    std::vector<Vec2> hits;
    const bool lineA = a->type == SketchCurveType::LineSegment, lineB = b->type == SketchCurveType::LineSegment;
    if (lineA && lineB) {
        Vec2 pt;
        if (intersectInfiniteLines(pos(a->p1), pos(a->p2), pos(b->p1), pos(b->p2), pt)) hits.push_back(pt);
    } else if (lineA || lineB) {
        const auto& line = *(lineA ? a : b);
        const auto& arc = *(lineA ? b : a);
        hits = intersectLineWithCircle(pos(line.p1), pos(line.p2), false, pos(arc.p1), arc.radius);
    } else {
        hits = intersectCircleWithCircle(pos(a->p1), a->radius, pos(b->p1), b->radius);
    }
    if (hits.empty()) return false;
    auto score = [&](Vec2 p) { return (p - keepSideA).lengthSq() + (p - keepSideB).lengthSq(); };
    const Vec2 corner = *std::min_element(hits.begin(), hits.end(), [&](Vec2 p, Vec2 q) { return score(p) < score(q); });
    auto endpointToMove = [&](const SketchCurveEntity& c, Vec2 keep) {
        const auto [first, last] = curveEndpoints(c);
        if ((corner - pos(first)).length() < 1e-7) return first;
        if ((corner - pos(last)).length() < 1e-7) return last;
        if (c.type == SketchCurveType::LineSegment)
            return (keep - corner).dot(pos(last) - pos(first)) >= 0 ? first : last;
        const Vec2 ctr = pos(c.p1);
        auto angle = [&](Vec2 p) { return std::atan2(p.y - ctr.y, p.x - ctr.x); };
        const double start = angle(pos(first)), end = angle(pos(last));
        const double section = wrapTwoPi(angle(corner) - start);
        const double sweep = ccwSweepRad(start, end);
        if (section < sweep) return wrapTwoPi(angle(keep) - start) < section ? last : first;
        return section - sweep < kTwoPi - section ? last : first;
    };
    const int joint = endpointToMove(*a, keepSideA), other = endpointToMove(*b, keepSideB);
    auto* jointPoint = sketch.findPoint(joint);
    const auto* otherPoint = sketch.findPoint(other);
    if ((jointPoint->fixed && (jointPoint->pos - corner).length() > 1e-7) ||
        (otherPoint->fixed && (otherPoint->pos - corner).length() > 1e-7)) return false;
    // Moving either retained endpoint would collapse one of the selected spans.
    const auto [a0, a1] = curveEndpoints(*a);
    const auto [b0, b1] = curveEndpoints(*b);
    if ((joint == a0 ? a1 : a0) == other || (other == b0 ? b1 : b0) == joint) return false;
    jointPoint->pos = corner;
    jointPoint->fixed |= otherPoint->fixed;
    if (joint != other) {
        auto merge = [&](int& id) { if (id == other) id = joint; };
        for (auto& c : sketch.curvesMut()) visitCurvePointIds(c, merge);
        for (auto& c : sketch.constraintsMut()) {
            if (c.entityAIsPoint) merge(c.entityA);
            if (c.entityBIsPoint) merge(c.entityB);
            merge(c.entityC);
        }
        for (auto& d : sketch.dimensionsMut()) {
            if (d.entityAIsPoint) merge(d.entityA);
            if (d.entityBIsPoint) merge(d.entityB);
        }
        std::erase_if(sketch.constraintsMut(), [](const auto& c) {
            return c.kind == SketchConstraintKind::Coincident && c.entityA == c.entityB;
        });
        sketch.removePoint(other);
    }
    return true;
}

std::vector<int> SketchSolverAndTools::patternLinear(Sketch& sketch, const std::vector<int>& curveIds,
        const Vec2& dir1UV, int count1, double pitch1Mm, const Vec2& dir2UV, int count2, double pitch2Mm) {
    std::vector<int> result;
    if (!std::isfinite(pitch1Mm) || !std::isfinite(pitch2Mm) || count1 < 1 || count2 < 1 || (count1 > 1 && dir1UV.length() < 1e-9) ||
        (count2 > 1 && dir2UV.length() < 1e-9)) return result;
    const Vec2 dx = dir1UV.normalized() * pitch1Mm, dy = dir2UV.normalized() * pitch2Mm;
    const std::set<int> ids(curveIds.begin(), curveIds.end());
    for (int j = 0; j < count2; ++j) for (int i = 0; i < count1; ++i)
        if (i || j) appendPatternInstance(sketch, ids, dx * i + dy * j, {}, 0, result);
    return result;
}

std::vector<int> SketchSolverAndTools::patternCircular(Sketch& sketch, const std::vector<int>& curveIds,
        const Vec2& centerUV, int totalCount, double spanAngleDeg) {
    std::vector<int> result;
    if (totalCount < 2 || !std::isfinite(spanAngleDeg)) return result;
    const bool full = std::abs(std::abs(spanAngleDeg) - 360.0) < 1e-8;
    const double step = spanAngleDeg * kDegToRad / (full ? totalCount : totalCount - 1);
    const std::set<int> ids(curveIds.begin(), curveIds.end());
    for (int i = 1; i < totalCount; ++i) appendPatternInstance(sketch, ids, {}, centerUV, step * i, result);
    return result;
}

void SketchSolverAndTools::transformCurves(Sketch& sketch, const std::vector<int>& curveIds,
        const Vec2& translationUV, const Vec2& pivotUV, double rotateAngleRad, double scaleFactor) {
    if (!std::isfinite(scaleFactor) || std::abs(scaleFactor) < 1e-12 || !std::isfinite(rotateAngleRad)) return;
    std::set<int> points;
    for (int id : std::set<int>(curveIds.begin(), curveIds.end())) {
        auto* curve = sketch.findCurve(id);
        if (!curve) continue;
        visitCurvePointIds(*curve, [&](int pid) { points.insert(pid); });
        if (curve->type == SketchCurveType::Arc || curve->type == SketchCurveType::Circle ||
            curve->type == SketchCurveType::Ellipse) curve->radius *= std::abs(scaleFactor);
        if (curve->type == SketchCurveType::Ellipse) {
            curve->minorRadius *= std::abs(scaleFactor);
            curve->rotationRad += rotateAngleRad + (scaleFactor < 0 ? kPi : 0);
        }
    }
    for (int id : points) if (auto* pt = sketch.findPoint(id))
        pt->pos = pivotUV + rotatedUV(pt->pos - pivotUV, rotateAngleRad) * scaleFactor + translationUV;
}

std::vector<SketchOpenEndDiagnostic> SketchSolverAndTools::findOpenProfileEnds(const Sketch& sketch, double gapHintRadiusMm) {
    EndpointIndex index;
    std::map<int, int> degrees;
    std::map<int, SketchOpenEndDiagnostic> endpoints;
    for (const auto& curve : sketch.curves()) {
        if (curve.construction) continue;
        const auto [first, last] = curveEndpoints(curve);
        for (int id : {first, last}) if (const auto* point = sketch.findPoint(id)) {
            const int key = index.findOrInsert(point->pos, id);
            ++degrees[key];
            endpoints[key] = {id, curve.id, point->pos, 0};
        }
    }
    std::vector<SketchOpenEndDiagnostic> result;
    for (auto& [key, end] : endpoints) {
        if (degrees[key] != 1) continue;
        double gap = std::numeric_limits<double>::infinity();
        for (const auto& curve : sketch.curves()) {
            if (!curve.construction && curve.id != end.curveId)
                gap = std::min(gap, closestPointOnSketchCurve(sketch, curve, end.posUV).distance);
        }
        const auto [first, last] = curveEndpoints(*sketch.findCurve(end.curveId));
        if (const auto* other = sketch.findPoint(first == end.pointId ? last : first))
            gap = std::min(gap, (other->pos - end.posUV).length());
        if (gap < std::min(2.0, gapHintRadiusMm)) end.nearestGapMm = gap;
        result.push_back(end);
    }
    return result;
}

Result<int> SketchSolverAndTools::importDxfIntoSketch(Sketch& sketch, const std::string& path, double scale) {
    if (!std::isfinite(scale) || scale == 0)
        return Result<int>::failure(ErrorCode::InvalidInput, "Invalid DXF scale");
    auto imported = CadExchange::importDxfCurves2D(path);
    if (!imported.ok()) return Result<int>::failure(imported.code, imported.message);
    EndpointIndex endpoints;
    for (const auto& c : sketch.curves()) {
        if (c.construction) continue;
        const auto [a, b] = curveEndpoints(c);
        for (int pid : {a,b}) if (const auto* p = sketch.findPoint(pid)) endpoints.findOrInsert(p->pos, pid);
    }
    int count = 0;
    auto record = [&](int id) {
        if (auto* c = sketch.findCurve(id)) {
            weldEndpoints(sketch, *c, endpoints);
            ++count;
        }
    };
    auto endpoint = [&](Vec2 uv) {
        const int existing = endpoints.findOrInsert(uv, 0);
        return existing ? existing : endpoints.findOrInsert(uv, sketch.addPoint(uv));
    };
    auto line = [&](Vec2 a, Vec2 b) {
        a = a * scale;
        b = b * scale;
        if ((a-b).length() <= 1e-4) return;
        const int first = endpoint(a), last = endpoint(b);
        if (sketch.addLine(first, last)) ++count;
    };
    for (const auto& item : *imported.value) {
        switch (item.kind) {
        case ImportedCurve2D::Kind::Line: line(item.p1, item.p2); break;
        case ImportedCurve2D::Kind::Circle: record(sketch.addCircle(item.center * scale, item.radius * scale)); break;
        case ImportedCurve2D::Kind::Arc: {
            auto point = [&](double a) { return (item.center + Vec2{std::cos(a), std::sin(a)} * item.radius) * scale; };
            record(sketch.addArcCenterEndpoints(item.center * scale, point(item.startAngleRad), point(item.endAngleRad)));
            break;
        }
        case ImportedCurve2D::Kind::Polyline:
            for (size_t i = 1; i < item.points.size(); ++i) line(item.points[i-1], item.points[i]);
            if (item.closed && item.points.size() > 2) line(item.points.back(), item.points.front());
            break;
        }
    }
    return Result<int>::success(count);
}

SketchSnapResult SketchSolverAndTools::snapCursor(
    const Sketch& sketch,
    const Vec2& rawCursorUV,
    double snapRadiusMm,
    const std::optional<Vec2>& strokeStartUV,
    double gridSpacingMm) {
    SketchSnapResult res;
    res.snappedUV = rawCursorUV;
    const double tol = std::max(1e-6, snapRadiusMm);

    // Track which points serve strictly as centers of circles/arcs/ellipses vs endpoints
    std::set<int> centerPointIds;
    std::unordered_map<int, int> centerToCurveId;
    for (const SketchCurveEntity& cv : sketch.curves()) {
        if (cv.type == SketchCurveType::Circle || cv.type == SketchCurveType::Arc || cv.type == SketchCurveType::Ellipse) {
            centerPointIds.insert(cv.p1);
            centerToCurveId[cv.p1] = cv.id;
        }
    }

    // 1. Origin snap (0, 0)
    if (rawCursorUV.length() <= tol) {
        res.kind = SketchSnapKind::Origin;
        res.snappedUV = {0.0, 0.0};
        res.badgeLabel = "原点";
    }

    // 2. Endpoint snap
    if (res.kind == SketchSnapKind::None) {
        double bestDist = tol;
        for (const SketchPointEntity& pt : sketch.points()) {
            if (centerPointIds.count(pt.id)) continue;
            const double d = (rawCursorUV - pt.pos).length();
            if (d <= bestDist) {
                bestDist = d;
                res.kind = SketchSnapKind::Endpoint;
                res.snappedUV = pt.pos;
                res.targetPointId = pt.id;
                res.badgeLabel = "端点";
            }
        }
    }

    // 3. Circle / Arc / Ellipse Center snap
    if (res.kind == SketchSnapKind::None) {
        double bestDist = tol;
        for (int cidPt : centerPointIds) {
            const auto* pt = sketch.findPoint(cidPt);
            if (!pt) continue;
            const double d = (rawCursorUV - pt->pos).length();
            if (d <= bestDist) {
                bestDist = d;
                res.kind = SketchSnapKind::Center;
                res.snappedUV = pt->pos;
                res.targetPointId = pt->id;
                res.targetCurveId = centerToCurveId[cidPt];
                res.badgeLabel = "圆心";
            }
        }
    }

    // 4. Midpoint snap (LineSegment & Arc)
    if (res.kind == SketchSnapKind::None) {
        double bestDist = tol;
        for (const SketchCurveEntity& cv : sketch.curves()) {
            Vec2 midUV{0.0, 0.0};
            bool valid = false;
            if (cv.type == SketchCurveType::LineSegment) {
                const auto* p1 = sketch.findPoint(cv.p1);
                const auto* p2 = sketch.findPoint(cv.p2);
                if (p1 && p2) {
                    midUV = (p1->pos + p2->pos) * 0.5;
                    valid = true;
                }
            } else if (cv.type == SketchCurveType::Arc) {
                const auto* ctr = sketch.findPoint(cv.p1);
                const auto* sPt = sketch.findPoint(cv.p2);
                const auto* ePt = sketch.findPoint(cv.p3);
                if (ctr && sPt && ePt) {
                    const double aS = std::atan2(sPt->pos.y - ctr->pos.y, sPt->pos.x - ctr->pos.x);
                    const double aE = std::atan2(ePt->pos.y - ctr->pos.y, ePt->pos.x - ctr->pos.x);
                    const double aMid = aS + 0.5 * ccwSweepRad(aS, aE);
                    midUV = ctr->pos + Vec2{cv.radius * std::cos(aMid), cv.radius * std::sin(aMid)};
                    valid = true;
                }
            }
            if (valid) {
                const double d = (rawCursorUV - midUV).length();
                if (d <= bestDist) {
                    bestDist = d;
                    res.kind = SketchSnapKind::Midpoint;
                    res.snappedUV = midUV;
                    res.targetCurveId = cv.id;
                    res.badgeLabel = "中点";
                }
            }
        }
    }

    // 5. Quadrant snap (N / S / E / W on Circle & Arc, vertices on Ellipse)
    if (res.kind == SketchSnapKind::None) {
        double bestDist = tol;
        const std::array<double, 4> quadAngles{0.0, 0.5 * kPi, kPi, 1.5 * kPi};
        for (const SketchCurveEntity& cv : sketch.curves()) {
            if (cv.type == SketchCurveType::Circle || cv.type == SketchCurveType::Arc) {
                const auto* ctr = sketch.findPoint(cv.p1);
                if (!ctr) continue;
                for (double qa : quadAngles) {
                    const Vec2 qPos = ctr->pos + Vec2{cv.radius * std::cos(qa), cv.radius * std::sin(qa)};
                    if (cv.type == SketchCurveType::Arc && !pointOnArcFilter(sketch, cv, qPos)) {
                        continue;
                    }
                    const double d = (rawCursorUV - qPos).length();
                    if (d <= bestDist) {
                        bestDist = d;
                        res.kind = SketchSnapKind::Quadrant;
                        res.snappedUV = qPos;
                        res.targetCurveId = cv.id;
                        res.badgeLabel = "象限点";
                    }
                }
            } else if (cv.type == SketchCurveType::Ellipse) {
                const auto* ctr = sketch.findPoint(cv.p1);
                if (!ctr) continue;
                const double cs = std::cos(cv.rotationRad);
                const double sn = std::sin(cv.rotationRad);
                for (double qa : quadAngles) {
                    const double lx = cv.radius * std::cos(qa);
                    const double ly = cv.minorRadius * std::sin(qa);
                    const Vec2 qPos = ctr->pos + Vec2{lx * cs - ly * sn, lx * sn + ly * cs};
                    const double d = (rawCursorUV - qPos).length();
                    if (d <= bestDist) {
                        bestDist = d;
                        res.kind = SketchSnapKind::Quadrant;
                        res.snappedUV = qPos;
                        res.targetCurveId = cv.id;
                        res.badgeLabel = "象限点";
                    }
                }
            }
        }
    }

    // 6. Curve-Curve Intersection snap
    if (res.kind == SketchSnapKind::None) {
        double bestDist = tol;
        const auto& curves = sketch.curves();
        for (std::size_t i = 0; i < curves.size(); ++i) {
            for (std::size_t j = i + 1; j < curves.size(); ++j) {
                for (const Vec2& ip : intersectSketchCurves(sketch, curves[i], curves[j])) {
                    const double d = (rawCursorUV - ip).length();
                    if (d <= bestDist) {
                        bestDist = d;
                        res.kind = SketchSnapKind::Intersection;
                        res.snappedUV = ip;
                        res.targetCurveId = curves[i].id;
                        res.badgeLabel = "交点";
                    }
                }
            }
        }
    }

    // 7. PointOnCurve snap
    if (res.kind == SketchSnapKind::None) {
        double bestDist = tol;
        for (const SketchCurveEntity& cv : sketch.curves()) {
            const CurveClosestHit hit = closestPointOnSketchCurve(sketch, cv, rawCursorUV);
            if (hit.distance <= bestDist) {
                bestDist = hit.distance;
                res.kind = SketchSnapKind::PointOnCurve;
                res.snappedUV = hit.pointUV;
                res.targetCurveId = cv.id;
                res.badgeLabel = "曲线上";
            }
        }
    }

    // 8. Grid snap
    if (res.kind == SketchSnapKind::None && gridSpacingMm > 1e-6) {
        const Vec2 gridUV{
            std::round(rawCursorUV.x / gridSpacingMm) * gridSpacingMm,
            std::round(rawCursorUV.y / gridSpacingMm) * gridSpacingMm};
        if ((rawCursorUV - gridUV).length() <= tol) {
            res.kind = SketchSnapKind::Grid;
            res.snappedUV = gridUV;
            res.badgeLabel = "栅格";
        }
    }

    // 9. Active Stroke Inferencing (H / V / Perpendicular / Tangent guide lines!)
    if (strokeStartUV.has_value()) {
        const Vec2 start = *strokeStartUV;
        const Vec2 delta = res.snappedUV - start;
        const double strokeLen = delta.length();
        const bool canAdjustPos = (res.kind == SketchSnapKind::None || res.kind == SketchSnapKind::Grid);

        if (strokeLen > 1e-4) {
            // Horizontal inference
            if (std::abs(delta.y) <= tol) {
                if (canAdjustPos) {
                    res.snappedUV.y = start.y;
                }
                if (std::abs(res.snappedUV.y - start.y) <= tol) {
                    res.inferredHorizontal = true;
                    res.guideLineStartUV = start;
                    res.guideLineEndUV = res.snappedUV;
                    if (res.badgeLabel.empty() || res.kind == SketchSnapKind::Grid) {
                        res.badgeLabel = "H";
                    }
                }
            }
            // Vertical inference
            else if (std::abs(delta.x) <= tol) {
                if (canAdjustPos) {
                    res.snappedUV.x = start.x;
                }
                if (std::abs(res.snappedUV.x - start.x) <= tol) {
                    res.inferredVertical = true;
                    res.guideLineStartUV = start;
                    res.guideLineEndUV = res.snappedUV;
                    if (res.badgeLabel.empty() || res.kind == SketchSnapKind::Grid) {
                        res.badgeLabel = "V";
                    }
                }
            }

            // Perpendicular & Tangent inference relative to curves near strokeStartUV or snappedUV
            if (!res.inferredHorizontal && !res.inferredVertical) {
                for (const SketchCurveEntity& cv : sketch.curves()) {
                    if (cv.type == SketchCurveType::LineSegment) {
                        const auto* p1 = sketch.findPoint(cv.p1);
                        const auto* p2 = sketch.findPoint(cv.p2);
                        if (!p1 || !p2) continue;
                        const CurveClosestHit startHit = closestPointOnSketchCurve(sketch, cv, start);
                        if (startHit.distance <= tol) {
                            const Vec2 uLine = (p2->pos - p1->pos).normalized();
                            const Vec2 nLine{-uLine.y, uLine.x};
                            const double alongError = std::abs(delta.dot(uLine));
                            if (alongError <= tol) {
                                if (canAdjustPos) {
                                    res.snappedUV = start + nLine * delta.dot(nLine);
                                }
                                res.inferredPerpendicular = true;
                                res.guideLineStartUV = start;
                                res.guideLineEndUV = res.snappedUV;
                                if (res.targetCurveId == 0) res.targetCurveId = cv.id;
                                if (res.badgeLabel.empty() || res.kind == SketchSnapKind::Grid) {
                                    res.badgeLabel = "⊥";
                                }
                                break;
                            }
                        }
                    } else if (cv.type == SketchCurveType::Circle || cv.type == SketchCurveType::Arc) {
                        const auto* ctr = sketch.findPoint(cv.p1);
                        if (!ctr) continue;
                        const double startRadialErr = std::abs((start - ctr->pos).length() - cv.radius);
                        if (startRadialErr <= tol) {
                            const Vec2 rDir = (start - ctr->pos).normalized();
                            const Vec2 tDir{-rDir.y, rDir.x};
                            if (std::abs(delta.dot(rDir)) <= tol) {
                                if (canAdjustPos) {
                                    res.snappedUV = start + tDir * delta.dot(tDir);
                                }
                                res.inferredTangent = true;
                                res.guideLineStartUV = start;
                                res.guideLineEndUV = res.snappedUV;
                                if (res.targetCurveId == 0) res.targetCurveId = cv.id;
                                if (res.badgeLabel.empty() || res.kind == SketchSnapKind::Grid) {
                                    res.badgeLabel = "T";
                                }
                                break;
                            }
                        } else {
                            // External tangent from strokeStartUV to Circle/Arc
                            const Vec2 toCtr = ctr->pos - start;
                            const double dCtr = toCtr.length();
                            if (dCtr > cv.radius + 1e-4) {
                                const double alpha = std::asin(std::clamp(cv.radius / dCtr, -1.0, 1.0));
                                const double baseAng = std::atan2(toCtr.y, toCtr.x);
                                for (double sgn : {1.0, -1.0}) {
                                    const double tanAng = baseAng + sgn * alpha;
                                    const Vec2 tanDir{std::cos(tanAng), std::sin(tanAng)};
                                    const double proj = delta.dot(tanDir);
                                    if (proj > 0.0) {
                                        const Vec2 foot = start + tanDir * proj;
                                        if ((res.snappedUV - foot).length() <= tol) {
                                            if (canAdjustPos || res.kind == SketchSnapKind::PointOnCurve) {
                                                res.snappedUV = foot;
                                            }
                                            res.inferredTangent = true;
                                            res.guideLineStartUV = start;
                                            res.guideLineEndUV = res.snappedUV;
                                            if (res.targetCurveId == 0) res.targetCurveId = cv.id;
                                            res.badgeLabel = "T";
                                            break;
                                        }
                                    }
                                }
                                if (res.inferredTangent) break;
                            }
                        }
                    }
                }
            }
        }
    }

    return res;
}

SketchSnapResult SketchSolverAndTools::snapCursorWith3DBackground(
    const Sketch& sketch,
    const Vec2& rawCursorUV,
    double snapRadiusMm,
    const std::vector<const BrepBody*>& backgroundBodies,
    const std::optional<Vec2>& strokeStartUV,
    double gridSpacingMm) {
    SketchSnapResult res = snapCursor(sketch, rawCursorUV, snapRadiusMm, strokeStartUV, gridSpacingMm);

    // High-priority 2D sketch snaps (Origin, Endpoint, Center, Midpoint, Quadrant, Intersection) always win
    if (res.kind == SketchSnapKind::Origin ||
        res.kind == SketchSnapKind::Endpoint ||
        res.kind == SketchSnapKind::Center ||
        res.kind == SketchSnapKind::Midpoint ||
        res.kind == SketchSnapKind::Quadrant ||
        res.kind == SketchSnapKind::Intersection) {
        return res;
    }

    if (backgroundBodies.empty()) {
        return res;
    }

    const double tol = std::max(1e-6, snapRadiusMm);
    const CoordinateSystem& frame = sketch.plane();
    const Vec3 planeN = frame.zAxis.normalized();

    double bestPrimaryDist = tol;
    SketchSnapKind bestPrimaryKind = SketchSnapKind::None;
    Vec2 bestPrimaryUV = rawCursorUV;
    std::string bestPrimaryBadge;

    double bestMidDist = tol;
    bool found3DMid = false;
    Vec2 bestMidUV = rawCursorUV;

    for (const BrepBody* body : backgroundBodies) {
        if (!body || body->isNull()) {
            continue;
        }

        // 1. 3D Vertices -> "3D端点"
        const int nVerts = body->vertexCount();
        for (int vIdx = 1; vIdx <= nVerts; ++vIdx) {
            const Vec2 uv = frame.projectToUV(body->vertexPoint(vIdx));
            const double d = (rawCursorUV - uv).length();
            if (d <= bestPrimaryDist) {
                bestPrimaryDist = d;
                bestPrimaryKind = SketchSnapKind::Endpoint;
                bestPrimaryUV = uv;
                bestPrimaryBadge = "3D端点";
            }
        }

        // 2. 3D Edges: Circular/Elliptic centers -> "3D圆心", open endpoints -> "3D端点", open midpoints -> "3D中点"
        const int nEdges = body->edgeCount();
        for (int eIdx = 1; eIdx <= nEdges; ++eIdx) {
            const EdgeInspectionInfo ei = body->inspectEdge(eIdx);
            if (ei.kind == AnalyticCurveKind::Circle || ei.kind == AnalyticCurveKind::Ellipse) {
                const Vec2 cUV = frame.projectToUV(ei.centerPt);
                const double dc = (rawCursorUV - cUV).length();
                if (dc <= bestPrimaryDist) {
                    bestPrimaryDist = dc;
                    bestPrimaryKind = SketchSnapKind::Center;
                    bestPrimaryUV = cUV;
                    bestPrimaryBadge = "3D圆心";
                }
            }
            if (!ei.closed && ei.lengthMm > 1e-6) {
                for (const Vec3& epPt : {ei.startPt, ei.endPt}) {
                    const Vec2 eUV = frame.projectToUV(epPt);
                    const double de = (rawCursorUV - eUV).length();
                    if (de <= bestPrimaryDist) {
                        bestPrimaryDist = de;
                        bestPrimaryKind = SketchSnapKind::Endpoint;
                        bestPrimaryUV = eUV;
                        bestPrimaryBadge = "3D端点";
                    }
                }
                const Vec2 mUV = frame.projectToUV(ei.midPt);
                const double dm = (rawCursorUV - mUV).length();
                if (dm <= bestMidDist) {
                    bestMidDist = dm;
                    found3DMid = true;
                    bestMidUV = mUV;
                }
            }
        }

        // 3. 3D Cylindrical / Conical / Spherical / Toroidal Hole & Boss Centers -> "3D圆心"
        const int nFaces = body->faceCount();
        for (int fIdx = 1; fIdx <= nFaces; ++fIdx) {
            const FaceInspectionInfo fi = body->inspectFace(fIdx);
            if (fi.kind == AnalyticSurfaceKind::Cylinder ||
                fi.kind == AnalyticSurfaceKind::Cone ||
                fi.kind == AnalyticSurfaceKind::Sphere ||
                fi.kind == AnalyticSurfaceKind::Torus) {
                Vec3 center3D = fi.localFrame.origin;
                if (fi.kind == AnalyticSurfaceKind::Cylinder || fi.kind == AnalyticSurfaceKind::Cone) {
                    const Vec3 axDir = fi.localFrame.zAxis.normalized();
                    const double denom = axDir.dot(planeN);
                    if (std::abs(denom) > 1e-3) {
                        const double t = (frame.origin - fi.localFrame.origin).dot(planeN) / denom;
                        center3D = fi.localFrame.origin + axDir * t;
                    }
                }
                const Vec2 cUV = frame.projectToUV(center3D);
                const double dc = (rawCursorUV - cUV).length();
                if (dc <= bestPrimaryDist) {
                    bestPrimaryDist = dc;
                    bestPrimaryKind = SketchSnapKind::Center;
                    bestPrimaryUV = cUV;
                    bestPrimaryBadge = "3D圆心";
                }
            }
        }
    }

    if (bestPrimaryKind != SketchSnapKind::None || found3DMid) {
        res = SketchSnapResult{};
        if (bestPrimaryKind != SketchSnapKind::None) {
            res.kind = bestPrimaryKind;
            res.snappedUV = bestPrimaryUV;
            res.badgeLabel = bestPrimaryBadge;
        } else {
            res.kind = SketchSnapKind::Midpoint;
            res.snappedUV = bestMidUV;
            res.badgeLabel = "3D中点";
        }
        res.targetPointId = 0;
        res.targetCurveId = 0;

        if (strokeStartUV.has_value()) {
            const Vec2 start = *strokeStartUV;
            const Vec2 delta = res.snappedUV - start;
            if (delta.length() > 1e-4) {
                if (std::abs(delta.y) <= tol * 0.25) {
                    res.inferredHorizontal = true;
                    res.guideLineStartUV = start;
                    res.guideLineEndUV = res.snappedUV;
                } else if (std::abs(delta.x) <= tol * 0.25) {
                    res.inferredVertical = true;
                    res.guideLineStartUV = start;
                    res.guideLineEndUV = res.snappedUV;
                }
            }
        }
    }

    return res;
}

// ============================================================================
// SketchSolverAndTools::quickTrimAt & quickExtendAt
// ============================================================================

bool SketchSolverAndTools::quickTrimAt(Sketch& sketch, const Vec2& clickUV, double pickTolMm) {
    int hitCurveId = 0;
    CurveClosestHit bestHit;
    bestHit.distance = std::max(1e-6, pickTolMm);

    for (const SketchCurveEntity& cv : sketch.curves()) {
        const CurveClosestHit h = closestPointOnSketchCurve(sketch, cv, clickUV);
        if (h.distance <= bestHit.distance) {
            bestHit = h;
            hitCurveId = cv.id;
        }
    }
    if (hitCurveId == 0) {
        return false;
    }

    const SketchCurveEntity target = *sketch.findCurve(hitCurveId);
    std::vector<Vec2> rawIntersections;
    for (const SketchCurveEntity& other : sketch.curves()) {
        if (other.id == target.id) continue;
        for (const Vec2& ip : intersectSketchCurves(sketch, target, other)) {
            rawIntersections.push_back(ip);
        }
    }

    if (target.type == SketchCurveType::LineSegment) {
        const Vec2 p1Pos = sketch.findPoint(target.p1)->pos;
        const Vec2 p2Pos = sketch.findPoint(target.p2)->pos;
        const Vec2 d = p2Pos - p1Pos;
        const double lenSq = d.lengthSq();
        if (lenSq < 1e-14) {
            return false;
        }

        std::vector<double> cuts;
        for (const Vec2& ip : rawIntersections) {
            const double t = (ip - p1Pos).dot(d) / lenSq;
            if (t > 1e-5 && t < 1.0 - 1e-5) {
                cuts.push_back(t);
            }
        }
        std::sort(cuts.begin(), cuts.end());
        cuts.erase(std::unique(cuts.begin(), cuts.end(),
                               [](double a, double b) { return std::abs(a - b) < 1e-5; }),
                   cuts.end());

        const int oldP1 = target.p1;
        const int oldP2 = target.p2;
        const bool isConstr = target.construction;

        if (cuts.empty()) {
            sketch.removeCurve(target.id);
            cleanupOrphanPoints(sketch, {oldP1, oldP2});
            return true;
        }

        std::vector<double> knots;
        knots.reserve(cuts.size() + 2);
        knots.push_back(0.0);
        knots.insert(knots.end(), cuts.begin(), cuts.end());
        knots.push_back(1.0);

        const double tClick = std::clamp(bestHit.param, 0.0, 1.0);
        std::size_t spanIdx = 0;
        for (std::size_t i = 0; i + 1 < knots.size(); ++i) {
            if (tClick >= knots[i] - 1e-7 && tClick <= knots[i + 1] + 1e-7) {
                spanIdx = i;
                break;
            }
        }

        sketch.removeCurve(target.id);
        if (spanIdx == 0) {
            const int cutPt = sketch.addPoint(p1Pos + d * knots[1], isConstr, false);
            sketch.addLine(cutPt, oldP2, isConstr);
            cleanupOrphanPoints(sketch, {oldP1});
        } else if (spanIdx + 2 == knots.size()) {
            const int cutPt = sketch.addPoint(p1Pos + d * knots[spanIdx], isConstr, false);
            sketch.addLine(oldP1, cutPt, isConstr);
            cleanupOrphanPoints(sketch, {oldP2});
        } else {
            const int cutPtA = sketch.addPoint(p1Pos + d * knots[spanIdx], isConstr, false);
            const int cutPtB = sketch.addPoint(p1Pos + d * knots[spanIdx + 1], isConstr, false);
            sketch.addLine(oldP1, cutPtA, isConstr);
            sketch.addLine(cutPtB, oldP2, isConstr);
        }
        return true;
    }

    if (target.type == SketchCurveType::Circle) {
        const Vec2 ctrPos = sketch.findPoint(target.p1)->pos;
        const int oldCenterId = target.p1;
        const double r = target.radius;
        const bool isConstr = target.construction;

        std::vector<double> angles;
        for (const Vec2& ip : rawIntersections) {
            angles.push_back(wrapTwoPi(std::atan2(ip.y - ctrPos.y, ip.x - ctrPos.x)));
        }
        std::sort(angles.begin(), angles.end());
        angles.erase(std::unique(angles.begin(), angles.end(),
                                 [](double a, double b) { return std::abs(a - b) < 1e-5; }),
                     angles.end());
        if (angles.size() >= 2 && (kTwoPi - angles.back() + angles.front()) < 1e-5) {
            angles.pop_back();
        }

        sketch.removeCurve(target.id);
        cleanupOrphanPoints(sketch, {oldCenterId});

        if (angles.size() < 2) {
            return true;
        }

        const double clickAng = wrapTwoPi(bestHit.param);
        std::size_t spanIdx = angles.size() - 1;
        for (std::size_t i = 0; i < angles.size(); ++i) {
            const double a0 = angles[i];
            const double a1 = angles[(i + 1) % angles.size()];
            const double sweep = ccwSweepRad(a0, a1);
            if (angleInCcwSweep(clickAng, a0, sweep, 1e-6)) {
                spanIdx = i;
                break;
            }
        }

        // Removing CCW interval [angles[spanIdx], angles[next]] leaves CCW arc from angles[next] to angles[spanIdx]
        const double keepStartAng = angles[(spanIdx + 1) % angles.size()];
        const double keepEndAng = angles[spanIdx];
        const Vec2 keepStart = ctrPos + Vec2{r * std::cos(keepStartAng), r * std::sin(keepStartAng)};
        const Vec2 keepEnd = ctrPos + Vec2{r * std::cos(keepEndAng), r * std::sin(keepEndAng)};
        sketch.addArcCenterEndpoints(ctrPos, keepStart, keepEnd, isConstr);
        return true;
    }

    if (target.type == SketchCurveType::Arc) {
        const Vec2 ctrPos = sketch.findPoint(target.p1)->pos;
        const Vec2 sPos = sketch.findPoint(target.p2)->pos;
        const Vec2 ePos = sketch.findPoint(target.p3)->pos;
        const int oldC = target.p1;
        const int oldS = target.p2;
        const int oldE = target.p3;
        const double r = target.radius;
        const bool isConstr = target.construction;

        const double aS = std::atan2(sPos.y - ctrPos.y, sPos.x - ctrPos.x);
        const double aE = std::atan2(ePos.y - ctrPos.y, ePos.x - ctrPos.x);
        const double sweep = ccwSweepRad(aS, aE);

        std::vector<double> cuts;
        for (const Vec2& ip : rawIntersections) {
            const double ang = std::atan2(ip.y - ctrPos.y, ip.x - ctrPos.x);
            const double t = wrapTwoPi(ang - aS) / sweep;
            if (t > 1e-5 && t < 1.0 - 1e-5) {
                cuts.push_back(t);
            }
        }
        std::sort(cuts.begin(), cuts.end());
        cuts.erase(std::unique(cuts.begin(), cuts.end(),
                               [](double a, double b) { return std::abs(a - b) < 1e-5; }),
                   cuts.end());

        sketch.removeCurve(target.id);
        if (cuts.empty()) {
            cleanupOrphanPoints(sketch, {oldC, oldS, oldE});
            return true;
        }

        std::vector<double> knots;
        knots.push_back(0.0);
        knots.insert(knots.end(), cuts.begin(), cuts.end());
        knots.push_back(1.0);

        const double tClick = std::clamp(bestHit.param, 0.0, 1.0);
        std::size_t spanIdx = 0;
        for (std::size_t i = 0; i + 1 < knots.size(); ++i) {
            if (tClick >= knots[i] - 1e-7 && tClick <= knots[i + 1] + 1e-7) {
                spanIdx = i;
                break;
            }
        }

        auto ptAtT = [&](double t) -> Vec2 {
            const double ang = aS + t * sweep;
            return ctrPos + Vec2{r * std::cos(ang), r * std::sin(ang)};
        };

        if (spanIdx == 0) {
            sketch.addArcCenterEndpoints(ctrPos, ptAtT(knots[1]), ePos, isConstr);
        } else if (spanIdx + 2 == knots.size()) {
            sketch.addArcCenterEndpoints(ctrPos, sPos, ptAtT(knots[spanIdx]), isConstr);
        } else {
            sketch.addArcCenterEndpoints(ctrPos, sPos, ptAtT(knots[spanIdx]), isConstr);
            sketch.addArcCenterEndpoints(ctrPos, ptAtT(knots[spanIdx + 1]), ePos, isConstr);
        }
        cleanupOrphanPoints(sketch, {oldC, oldS, oldE});
        return true;
    }

    // Spline / Ellipse fallback: remove whole curve
    sketch.removeCurve(target.id);
    return true;
}

bool SketchSolverAndTools::quickExtendAt(Sketch& sketch, const Vec2& clickUV, double pickTolMm) {
    int hitCurveId = 0;
    CurveClosestHit bestHit;
    bestHit.distance = std::max(1e-6, pickTolMm);

    for (const SketchCurveEntity& cv : sketch.curves()) {
        if (cv.type != SketchCurveType::LineSegment && cv.type != SketchCurveType::Arc) {
            continue;
        }
        const CurveClosestHit h = closestPointOnSketchCurve(sketch, cv, clickUV);
        if (h.distance <= bestHit.distance) {
            bestHit = h;
            hitCurveId = cv.id;
        }
    }
    if (hitCurveId == 0) {
        return false;
    }

    SketchCurveEntity* target = sketch.findCurve(hitCurveId);
    if (!target) return false;

    if (target->type == SketchCurveType::LineSegment) {
        SketchPointEntity* p1 = sketch.findPoint(target->p1);
        SketchPointEntity* p2 = sketch.findPoint(target->p2);
        if (!p1 || !p2) return false;

        auto tryExtendLineEnd = [&](bool extendEndP2) -> bool {
            const Vec2 origin = extendEndP2 ? p2->pos : p1->pos;
            const Vec2 rayDir = extendEndP2 ? (p2->pos - p1->pos).normalized() : (p1->pos - p2->pos).normalized();
            double bestRayDist = std::numeric_limits<double>::max();
            Vec2 bestPt{0.0, 0.0};

            for (const SketchCurveEntity& other : sketch.curves()) {
                if (other.id == target->id) continue;
                if (other.type == SketchCurveType::LineSegment) {
                    const auto* b1 = sketch.findPoint(other.p1);
                    const auto* b2 = sketch.findPoint(other.p2);
                    if (!b1 || !b2) continue;
                    Vec2 ip;
                    double tRay = 0.0, tSeg = 0.0;
                    if (intersectInfiniteLines(origin, origin + rayDir, b1->pos, b2->pos, ip, &tRay, &tSeg)) {
                        if (tRay > 1e-4 && tSeg >= -1e-6 && tSeg <= 1.0 + 1e-6 && tRay < bestRayDist) {
                            bestRayDist = tRay;
                            bestPt = ip;
                        }
                    }
                } else if (other.type == SketchCurveType::Circle || other.type == SketchCurveType::Arc) {
                    const auto* ctr = sketch.findPoint(other.p1);
                    if (!ctr) continue;
                    for (const Vec2& ip : intersectLineWithCircle(origin, origin + rayDir, false, ctr->pos, other.radius)) {
                        const double tRay = (ip - origin).dot(rayDir);
                        if (tRay > 1e-4 && pointOnArcFilter(sketch, other, ip) && tRay < bestRayDist) {
                            bestRayDist = tRay;
                            bestPt = ip;
                        }
                    }
                } else {
                    const std::vector<Vec2> poly = sampleSingleCurvePolyline(sketch, other, 96);
                    for (std::size_t i = 0; i + 1 < poly.size(); ++i) {
                        Vec2 ip;
                        double tRay = 0.0, tSeg = 0.0;
                        if (intersectInfiniteLines(origin, origin + rayDir, poly[i], poly[i + 1], ip, &tRay, &tSeg)) {
                            if (tRay > 1e-4 && tSeg >= -1e-5 && tSeg <= 1.0 + 1e-5 && tRay < bestRayDist) {
                                bestRayDist = tRay;
                                bestPt = ip;
                            }
                        }
                    }
                }
            }

            if (bestRayDist < std::numeric_limits<double>::max()) {
                if (extendEndP2) {
                    p2->pos = bestPt;
                } else {
                    p1->pos = bestPt;
                }
                return true;
            }
            return false;
        };

        const bool preferP2 = (bestHit.param >= 0.5);
        if (tryExtendLineEnd(preferP2)) return true;
        return tryExtendLineEnd(!preferP2);
    }

    if (target->type == SketchCurveType::Arc) {
        const auto* ctr = sketch.findPoint(target->p1);
        SketchPointEntity* sPt = sketch.findPoint(target->p2);
        SketchPointEntity* ePt = sketch.findPoint(target->p3);
        if (!ctr || !sPt || !ePt) return false;

        const double aS = std::atan2(sPt->pos.y - ctr->pos.y, sPt->pos.x - ctr->pos.x);
        const double aE = std::atan2(ePt->pos.y - ctr->pos.y, ePt->pos.x - ctr->pos.x);
        const double curSweep = ccwSweepRad(aS, aE);
        if (curSweep >= kTwoPi - 1e-4) return false;

        // Build temporary full circle on same center+radius to find candidate boundary hits
        SketchCurveEntity tempCircle;
        tempCircle.id = -1;
        tempCircle.type = SketchCurveType::Circle;
        tempCircle.p1 = target->p1;
        tempCircle.radius = target->radius;

        std::vector<Vec2> circleHits;
        for (const SketchCurveEntity& other : sketch.curves()) {
            if (other.id == target->id) continue;
            for (const Vec2& ip : intersectSketchCurves(sketch, tempCircle, other)) {
                circleHits.push_back(ip);
            }
        }
        if (circleHits.empty()) return false;

        auto tryExtendArcEnd = [&](bool extendEndP3) -> bool {
            double bestDeltaAngle = kTwoPi - curSweep - 1e-5;
            bool found = false;
            Vec2 bestPos{0.0, 0.0};
            for (const Vec2& ip : circleHits) {
                const double ang = std::atan2(ip.y - ctr->pos.y, ip.x - ctr->pos.x);
                const double delta = extendEndP3 ? wrapTwoPi(ang - aE) : wrapTwoPi(aS - ang);
                if (delta > 1e-4 && delta < bestDeltaAngle) {
                    bestDeltaAngle = delta;
                    bestPos = ip;
                    found = true;
                }
            }
            if (found) {
                if (extendEndP3) {
                    ePt->pos = bestPos;
                } else {
                    sPt->pos = bestPos;
                }
                return true;
            }
            return false;
        };

        const bool preferEnd = (bestHit.param >= 0.5);
        if (tryExtendArcEnd(preferEnd)) return true;
        return tryExtendArcEnd(!preferEnd);
    }

    return false;
}

// ============================================================================
// SketchSolverAndTools::filletCorner & chamferCorner
// ============================================================================

Result<int> SketchSolverAndTools::filletCorner(Sketch& sketch, int lineCurveA, int lineCurveB, double radiusMm) {
    if (radiusMm <= 1e-6 || lineCurveA == lineCurveB) {
        return Result<int>::failure(ErrorCode::InvalidInput, "Invalid fillet parameters");
    }
    SketchCurveEntity* ca = sketch.findCurve(lineCurveA);
    SketchCurveEntity* cb = sketch.findCurve(lineCurveB);
    if (!ca || !cb || ca->type != SketchCurveType::LineSegment || cb->type != SketchCurveType::LineSegment) {
        return Result<int>::failure(ErrorCode::InvalidInput, "Fillet requires two line segments");
    }

    const SketchPointEntity* a1 = sketch.findPoint(ca->p1);
    const SketchPointEntity* a2 = sketch.findPoint(ca->p2);
    const SketchPointEntity* b1 = sketch.findPoint(cb->p1);
    const SketchPointEntity* b2 = sketch.findPoint(cb->p2);
    if (!a1 || !a2 || !b1 || !b2) {
        return Result<int>::failure(ErrorCode::InvalidInput, "Missing line endpoints");
    }

    Vec2 vertexUV;
    if (!intersectInfiniteLines(a1->pos, a2->pos, b1->pos, b2->pos, vertexUV)) {
        return Result<int>::failure(ErrorCode::DegenerateGeometry, "Cannot fillet parallel lines");
    }

    const bool aNearIsP1 = (a1->pos - vertexUV).lengthSq() <= (a2->pos - vertexUV).lengthSq();
    const bool bNearIsP1 = (b1->pos - vertexUV).lengthSq() <= (b2->pos - vertexUV).lengthSq();

    const int oldNearA = aNearIsP1 ? ca->p1 : ca->p2;
    const int oldNearB = bNearIsP1 ? cb->p1 : cb->p2;
    const Vec2 farPosA = aNearIsP1 ? a2->pos : a1->pos;
    const Vec2 farPosB = bNearIsP1 ? b2->pos : b1->pos;

    const double maxDistA = (farPosA - vertexUV).length();
    const double maxDistB = (farPosB - vertexUV).length();
    if (maxDistA < 1e-6 || maxDistB < 1e-6) {
        return Result<int>::failure(ErrorCode::DegenerateGeometry, "Degenerate corner segment");
    }

    const Vec2 uA = (farPosA - vertexUV) / maxDistA;
    const Vec2 uB = (farPosB - vertexUV) / maxDistB;
    const double cosTheta = std::clamp(uA.dot(uB), -1.0, 1.0);
    const double theta = std::acos(cosTheta);
    if (theta < 1e-4 || (kPi - theta) < 1e-4) {
        return Result<int>::failure(ErrorCode::DegenerateGeometry, "Corner angle is collinear");
    }

    const double halfTheta = 0.5 * theta;
    const double trimDist = radiusMm / std::tan(halfTheta);
    if (trimDist >= maxDistA - 1e-5 || trimDist >= maxDistB - 1e-5) {
        return Result<int>::failure(ErrorCode::FilletFailed, "Fillet radius exceeds available segment length");
    }

    const Vec2 tanA = vertexUV + uA * trimDist;
    const Vec2 tanB = vertexUV + uB * trimDist;
    const Vec2 bisector = (uA + uB).normalized();
    const Vec2 arcCenter = vertexUV + bisector * (radiusMm / std::sin(halfTheta));

    const int idTanA = sketch.addPoint(tanA, false, false);
    const int idTanB = sketch.addPoint(tanB, false, false);
    const int idCtr = sketch.addPoint(arcCenter, true, false);

    // Re-fetch curve pointers after addPoint vector growth
    ca = sketch.findCurve(lineCurveA);
    cb = sketch.findCurve(lineCurveB);
    if (aNearIsP1) {
        ca->p1 = idTanA;
    } else {
        ca->p2 = idTanA;
    }
    if (bNearIsP1) {
        cb->p1 = idTanB;
    } else {
        cb->p2 = idTanB;
    }

    // Orient fillet arc CCW from p2 -> p3 around arcCenter (sweep = pi - theta < pi, so cross > 0 is CCW)
    const double crossOrient = (tanA - arcCenter).cross(tanB - arcCenter);
    SketchCurveEntity filletArc;
    filletArc.type = SketchCurveType::Arc;
    filletArc.p1 = idCtr;
    filletArc.p2 = (crossOrient >= 0.0) ? idTanA : idTanB;
    filletArc.p3 = (crossOrient >= 0.0) ? idTanB : idTanA;
    filletArc.radius = radiusMm;
    filletArc.construction = false;

    // Allocate unique ID via Sketch::addCircle-style insertion on curvesMut:
    // Use addArcCenterEndpoints pattern? Wait: we want filletArc to share exact point IDs idCtr, idTanA, idTanB!
    // Create a temporary dummy constraint to advance nextId_ safely or create an arc and rebind p1, p2, p3:
    const int arcId = sketch.addArcCenterEndpoints(arcCenter,
                                                   (crossOrient >= 0.0) ? tanA : tanB,
                                                   (crossOrient >= 0.0) ? tanB : tanA,
                                                   false);
    SketchCurveEntity* createdArc = sketch.findCurve(arcId);
    const int tempC = createdArc->p1;
    const int tempS = createdArc->p2;
    const int tempE = createdArc->p3;
    createdArc->p1 = idCtr;
    createdArc->p2 = (crossOrient >= 0.0) ? idTanA : idTanB;
    createdArc->p3 = (crossOrient >= 0.0) ? idTanB : idTanA;
    createdArc->radius = radiusMm;

    cleanupOrphanPoints(sketch, {oldNearA, oldNearB, tempC, tempS, tempE});

    SketchConstraint tan1;
    tan1.kind = SketchConstraintKind::Tangent;
    tan1.entityA = lineCurveA;
    tan1.entityB = arcId;
    tan1.entityAIsPoint = false;
    tan1.entityBIsPoint = false;
    sketch.addConstraint(tan1);

    SketchConstraint tan2 = tan1;
    tan2.entityA = lineCurveB;
    sketch.addConstraint(tan2);

    return Result<int>::success(arcId);
}

Result<int> SketchSolverAndTools::chamferCorner(Sketch& sketch, int lineCurveA, int lineCurveB, double dist1Mm, double dist2Mm) {
    if (dist1Mm <= 1e-6 || dist2Mm <= 1e-6 || lineCurveA == lineCurveB) {
        return Result<int>::failure(ErrorCode::InvalidInput, "Invalid chamfer distances");
    }
    SketchCurveEntity* ca = sketch.findCurve(lineCurveA);
    SketchCurveEntity* cb = sketch.findCurve(lineCurveB);
    if (!ca || !cb || ca->type != SketchCurveType::LineSegment || cb->type != SketchCurveType::LineSegment) {
        return Result<int>::failure(ErrorCode::InvalidInput, "Chamfer requires two line segments");
    }

    const SketchPointEntity* a1 = sketch.findPoint(ca->p1);
    const SketchPointEntity* a2 = sketch.findPoint(ca->p2);
    const SketchPointEntity* b1 = sketch.findPoint(cb->p1);
    const SketchPointEntity* b2 = sketch.findPoint(cb->p2);
    if (!a1 || !a2 || !b1 || !b2) {
        return Result<int>::failure(ErrorCode::InvalidInput, "Missing line endpoints");
    }

    Vec2 vertexUV;
    if (!intersectInfiniteLines(a1->pos, a2->pos, b1->pos, b2->pos, vertexUV)) {
        return Result<int>::failure(ErrorCode::DegenerateGeometry, "Cannot chamfer parallel lines");
    }

    const bool aNearIsP1 = (a1->pos - vertexUV).lengthSq() <= (a2->pos - vertexUV).lengthSq();
    const bool bNearIsP1 = (b1->pos - vertexUV).lengthSq() <= (b2->pos - vertexUV).lengthSq();

    const int oldNearA = aNearIsP1 ? ca->p1 : ca->p2;
    const int oldNearB = bNearIsP1 ? cb->p1 : cb->p2;
    const Vec2 farPosA = aNearIsP1 ? a2->pos : a1->pos;
    const Vec2 farPosB = bNearIsP1 ? b2->pos : b1->pos;

    const double maxDistA = (farPosA - vertexUV).length();
    const double maxDistB = (farPosB - vertexUV).length();
    if (dist1Mm >= maxDistA - 1e-5 || dist2Mm >= maxDistB - 1e-5) {
        return Result<int>::failure(ErrorCode::InvalidInput, "Chamfer distance exceeds segment length");
    }

    const Vec2 uA = (farPosA - vertexUV) / maxDistA;
    const Vec2 uB = (farPosB - vertexUV) / maxDistB;
    const int idChamA = sketch.addPoint(vertexUV + uA * dist1Mm, false, false);
    const int idChamB = sketch.addPoint(vertexUV + uB * dist2Mm, false, false);

    ca = sketch.findCurve(lineCurveA);
    cb = sketch.findCurve(lineCurveB);
    if (aNearIsP1) {
        ca->p1 = idChamA;
    } else {
        ca->p2 = idChamA;
    }
    if (bNearIsP1) {
        cb->p1 = idChamB;
    } else {
        cb->p2 = idChamB;
    }

    const int chamferLineId = sketch.addLine(idChamA, idChamB, false);
    cleanupOrphanPoints(sketch, {oldNearA, oldNearB});
    return Result<int>::success(chamferLineId);
}

// ============================================================================
// SketchSolverAndTools::offsetChain, mirrorEntities, project3DEdgeIntoSketch
// ============================================================================

std::vector<int> SketchSolverAndTools::offsetChain(Sketch& sketch, const std::vector<int>& curveIds, double offsetMm) {
    std::vector<int> created;
    if (curveIds.empty() || std::abs(offsetMm) < 1e-9) {
        return created;
    }

    std::vector<const SketchCurveEntity*> validCurves;
    for (int cid : curveIds) {
        if (const SketchCurveEntity* cv = sketch.findCurve(cid)) {
            validCurves.push_back(cv);
        }
    }
    if (validCurves.empty()) return created;

    // Check if validCurves form a connected polygon of LineSegments so we can miter corners cleanly
    bool allLines = true;
    for (const auto* cv : validCurves) {
        if (cv->type != SketchCurveType::LineSegment) {
            allLines = false;
            break;
        }
    }

    if (allLines && validCurves.size() >= 2) {
        struct DirectedSeg {
            Vec2 a;
            Vec2 b;
            int startPtId = 0;
            int endPtId = 0;
            bool construction = false;
        };
        std::vector<DirectedSeg> chain;
        std::vector<bool> used(validCurves.size(), false);
        chain.push_back({sketch.findPoint(validCurves[0]->p1)->pos,
                         sketch.findPoint(validCurves[0]->p2)->pos,
                         validCurves[0]->p1,
                         validCurves[0]->p2,
                         validCurves[0]->construction});
        used[0] = true;

        bool grew = true;
        while (grew) {
            grew = false;
            for (std::size_t i = 0; i < validCurves.size(); ++i) {
                if (used[i]) continue;
                const auto* cv = validCurves[i];
                const Vec2 p1 = sketch.findPoint(cv->p1)->pos;
                const Vec2 p2 = sketch.findPoint(cv->p2)->pos;
                if (cv->p1 == chain.back().endPtId || (p1 - chain.back().b).length() < 1e-5) {
                    chain.push_back({p1, p2, cv->p1, cv->p2, cv->construction});
                    used[i] = true;
                    grew = true;
                    break;
                }
                if (cv->p2 == chain.back().endPtId || (p2 - chain.back().b).length() < 1e-5) {
                    chain.push_back({p2, p1, cv->p2, cv->p1, cv->construction});
                    used[i] = true;
                    grew = true;
                    break;
                }
                if (cv->p2 == chain.front().startPtId || (p2 - chain.front().a).length() < 1e-5) {
                    chain.insert(chain.begin(), {p1, p2, cv->p1, cv->p2, cv->construction});
                    used[i] = true;
                    grew = true;
                    break;
                }
                if (cv->p1 == chain.front().startPtId || (p1 - chain.front().a).length() < 1e-5) {
                    chain.insert(chain.begin(), {p2, p1, cv->p2, cv->p1, cv->construction});
                    used[i] = true;
                    grew = true;
                    break;
                }
            }
        }

        if (chain.size() == validCurves.size()) {
            const bool isClosed = (chain.front().startPtId == chain.back().endPtId) ||
                                  ((chain.front().a - chain.back().b).length() < 1e-5);

            // For closed loops, positive offsetMm expands outward regardless of CW/CCW loop winding
            double outwardSign = 1.0;
            if (isClosed && chain.size() >= 3) {
                double signedArea2 = 0.0;
                for (const auto& s : chain) {
                    signedArea2 += s.a.x * s.b.y - s.b.x * s.a.y;
                }
                // For a CCW loop (signedArea2 > 0), right-hand normal (dir.y, -dir.x) points outward
                outwardSign = (signedArea2 >= 0.0) ? 1.0 : -1.0;
            }

            std::vector<std::pair<Vec2, Vec2>> shiftedLines;
            shiftedLines.reserve(chain.size());
            for (const auto& s : chain) {
                const Vec2 u = (s.b - s.a).normalized();
                const Vec2 nOut = isClosed ? Vec2{u.y * outwardSign, -u.x * outwardSign} : Vec2{-u.y, u.x};
                const Vec2 shift = nOut * offsetMm;
                shiftedLines.emplace_back(s.a + shift, s.b + shift);
            }

            if (isClosed) {
                const std::size_t n = shiftedLines.size();
                std::vector<int> miterPts(n, 0);
                for (std::size_t i = 0; i < n; ++i) {
                    const auto& prevL = shiftedLines[(i + n - 1) % n];
                    const auto& curL = shiftedLines[i];
                    Vec2 corner = curL.first;
                    intersectInfiniteLines(prevL.first, prevL.second, curL.first, curL.second, corner);
                    miterPts[i] = sketch.addPoint(corner, chain[i].construction, false);
                }
                for (std::size_t i = 0; i < n; ++i) {
                    created.push_back(sketch.addLine(miterPts[i], miterPts[(i + 1) % n], chain[i].construction));
                }
                return created;
            } else {
                const std::size_t n = shiftedLines.size();
                std::vector<int> chainPts(n + 1, 0);
                chainPts[0] = sketch.addPoint(shiftedLines.front().first, chain.front().construction, false);
                for (std::size_t i = 1; i < n; ++i) {
                    Vec2 corner = shiftedLines[i].first;
                    intersectInfiniteLines(shiftedLines[i - 1].first, shiftedLines[i - 1].second,
                                           shiftedLines[i].first, shiftedLines[i].second, corner);
                    chainPts[i] = sketch.addPoint(corner, chain[i].construction, false);
                }
                chainPts[n] = sketch.addPoint(shiftedLines.back().second, chain.back().construction, false);
                for (std::size_t i = 0; i < n; ++i) {
                    created.push_back(sketch.addLine(chainPts[i], chainPts[i + 1], chain[i].construction));
                }
                return created;
            }
        }
    }

    // Per-curve offset (Circles, Arcs, Ellipses, Splines, or disjoint mixed curves)
    for (int cid : curveIds) {
        const SketchCurveEntity* cvPtr = sketch.findCurve(cid);
        if (!cvPtr) continue;
        const SketchCurveEntity cv = *cvPtr;
        switch (cv.type) {
            case SketchCurveType::LineSegment: {
                const Vec2 a = sketch.findPoint(cv.p1)->pos;
                const Vec2 b = sketch.findPoint(cv.p2)->pos;
                const Vec2 u = (b - a).normalized();
                const Vec2 n{-u.y, u.x};
                const int nl = sketch.addLineSegment(a + n * offsetMm, b + n * offsetMm, cv.construction);
                if (nl > 0) created.push_back(nl);
                break;
            }
            case SketchCurveType::Circle: {
                const Vec2 c = sketch.findPoint(cv.p1)->pos;
                const double nr = cv.radius + offsetMm;
                if (nr > 1e-5) {
                    const int nc = sketch.addCircle(c, nr, cv.construction);
                    if (nc > 0) created.push_back(nc);
                }
                break;
            }
            case SketchCurveType::Arc: {
                const Vec2 c = sketch.findPoint(cv.p1)->pos;
                const Vec2 s = sketch.findPoint(cv.p2)->pos;
                const Vec2 e = sketch.findPoint(cv.p3)->pos;
                const double nr = cv.radius + offsetMm;
                if (nr > 1e-5) {
                    const Vec2 ns = c + (s - c).normalized() * nr;
                    const Vec2 ne = c + (e - c).normalized() * nr;
                    const int na = sketch.addArcCenterEndpoints(c, ns, ne, cv.construction);
                    if (na > 0) created.push_back(na);
                }
                break;
            }
            case SketchCurveType::Ellipse: {
                const Vec2 c = sketch.findPoint(cv.p1)->pos;
                const double na = cv.radius + offsetMm;
                const double nb = cv.minorRadius + offsetMm;
                if (na > 1e-5 && nb > 1e-5) {
                    const int ne = sketch.addEllipse(c, na, nb, cv.rotationRad, cv.construction);
                    if (ne > 0) created.push_back(ne);
                }
                break;
            }
            case SketchCurveType::Spline: {
                std::vector<Vec2> origPts;
                for (int pid : cv.splinePoints) {
                    if (const auto* p = sketch.findPoint(pid)) origPts.push_back(p->pos);
                }
                if (origPts.size() >= 2) {
                    std::vector<Vec2> offPts;
                    offPts.reserve(origPts.size());
                    for (std::size_t i = 0; i < origPts.size(); ++i) {
                        const double u = static_cast<double>(i) / static_cast<double>(origPts.size() - 1);
                        Vec2 tang;
                        evalCatmullRomSpline(origPts, u, &tang);
                        const Vec2 n = Vec2{-tang.y, tang.x}.normalized();
                        offPts.push_back(origPts[i] + n * offsetMm);
                    }
                    const int ns = sketch.addSpline(offPts, cv.construction);
                    if (ns > 0) created.push_back(ns);
                }
                break;
            }
        }
    }

    return created;
}

std::vector<int> SketchSolverAndTools::mirrorEntities(Sketch& sketch, const std::vector<int>& curveIds, int mirrorLineCurveId) {
    std::vector<int> created;
    const SketchCurveEntity* mirrorLine = sketch.findCurve(mirrorLineCurveId);
    if (!mirrorLine || mirrorLine->type != SketchCurveType::LineSegment) {
        return created;
    }
    const SketchPointEntity* mp1 = sketch.findPoint(mirrorLine->p1);
    const SketchPointEntity* mp2 = sketch.findPoint(mirrorLine->p2);
    if (!mp1 || !mp2 || (mp2->pos - mp1->pos).lengthSq() < 1e-14) {
        return created;
    }

    const Vec2 mOrigin = mp1->pos;
    const Vec2 uAxis = (mp2->pos - mp1->pos).normalized();
    const Vec2 nAxis{-uAxis.y, uAxis.x};
    const double axisAngle = std::atan2(uAxis.y, uAxis.x);

    auto reflectUV = [&](const Vec2& p) -> Vec2 {
        const Vec2 rel = p - mOrigin;
        return mOrigin + uAxis * rel.dot(uAxis) - nAxis * rel.dot(nAxis);
    };

    std::map<int, int> mirroredPoints;
    auto getOrCreateMirroredPoint = [&](int origPtId) -> int {
        auto it = mirroredPoints.find(origPtId);
        if (it != mirroredPoints.end()) {
            return it->second;
        }
        const SketchPointEntity* origPt = sketch.findPoint(origPtId);
        if (!origPt) return 0;
        const int newPtId = sketch.addPoint(reflectUV(origPt->pos), origPt->construction, false);
        mirroredPoints[origPtId] = newPtId;

        SketchConstraint sym;
        sym.kind = SketchConstraintKind::Symmetric;
        sym.entityA = origPtId;
        sym.entityB = newPtId;
        sym.entityC = mirrorLineCurveId;
        sym.entityAIsPoint = true;
        sym.entityBIsPoint = true;
        sketch.addConstraint(sym);
        return newPtId;
    };

    for (int cid : curveIds) {
        if (cid == mirrorLineCurveId) continue;
        const SketchCurveEntity* cvPtr = sketch.findCurve(cid);
        if (!cvPtr) continue;
        const SketchCurveEntity cv = *cvPtr;

        switch (cv.type) {
            case SketchCurveType::LineSegment: {
                const int np1 = getOrCreateMirroredPoint(cv.p1);
                const int np2 = getOrCreateMirroredPoint(cv.p2);
                const int nl = sketch.addLine(np1, np2, cv.construction);
                if (nl > 0) created.push_back(nl);
                break;
            }
            case SketchCurveType::Circle: {
                const int ncPt = getOrCreateMirroredPoint(cv.p1);
                const int tempCirc = sketch.addCircle(sketch.findPoint(ncPt)->pos, cv.radius, cv.construction);
                if (tempCirc > 0) {
                    SketchCurveEntity* newCv = sketch.findCurve(tempCirc);
                    const int orphanCtr = newCv->p1;
                    newCv->p1 = ncPt;
                    cleanupOrphanPoints(sketch, {orphanCtr});

                    SketchConstraint eqR;
                    eqR.kind = SketchConstraintKind::EqualRadius;
                    eqR.entityA = cid;
                    eqR.entityB = tempCirc;
                    eqR.entityAIsPoint = false;
                    eqR.entityBIsPoint = false;
                    sketch.addConstraint(eqR);
                    created.push_back(tempCirc);
                }
                break;
            }
            case SketchCurveType::Arc: {
                // Mirroring across a line reverses orientation, so swap p2 and p3 to preserve CCW convention!
                const int ncPt = getOrCreateMirroredPoint(cv.p1);
                const int nsPt = getOrCreateMirroredPoint(cv.p3);
                const int nePt = getOrCreateMirroredPoint(cv.p2);
                const int tempArc = sketch.addArcCenterEndpoints(
                    sketch.findPoint(ncPt)->pos,
                    sketch.findPoint(nsPt)->pos,
                    sketch.findPoint(nePt)->pos,
                    cv.construction);
                if (tempArc > 0) {
                    SketchCurveEntity* newCv = sketch.findCurve(tempArc);
                    const int oc = newCv->p1;
                    const int os = newCv->p2;
                    const int oe = newCv->p3;
                    newCv->p1 = ncPt;
                    newCv->p2 = nsPt;
                    newCv->p3 = nePt;
                    cleanupOrphanPoints(sketch, {oc, os, oe});

                    SketchConstraint eqR;
                    eqR.kind = SketchConstraintKind::EqualRadius;
                    eqR.entityA = cid;
                    eqR.entityB = tempArc;
                    eqR.entityAIsPoint = false;
                    eqR.entityBIsPoint = false;
                    sketch.addConstraint(eqR);
                    created.push_back(tempArc);
                }
                break;
            }
            case SketchCurveType::Ellipse: {
                const int ncPt = getOrCreateMirroredPoint(cv.p1);
                const double mirroredRot = 2.0 * axisAngle - cv.rotationRad;
                const int tempElips = sketch.addEllipse(
                    sketch.findPoint(ncPt)->pos, cv.radius, cv.minorRadius, mirroredRot, cv.construction);
                if (tempElips > 0) {
                    SketchCurveEntity* newCv = sketch.findCurve(tempElips);
                    const int oc = newCv->p1;
                    newCv->p1 = ncPt;
                    cleanupOrphanPoints(sketch, {oc});
                    created.push_back(tempElips);
                }
                break;
            }
            case SketchCurveType::Spline: {
                std::vector<int> newSplinePts;
                newSplinePts.reserve(cv.splinePoints.size());
                std::vector<Vec2> dummyUV;
                for (int pid : cv.splinePoints) {
                    const int mpid = getOrCreateMirroredPoint(pid);
                    newSplinePts.push_back(mpid);
                    dummyUV.push_back(sketch.findPoint(mpid)->pos);
                }
                const int tempSp = sketch.addSpline(dummyUV, cv.construction);
                if (tempSp > 0) {
                    SketchCurveEntity* newCv = sketch.findCurve(tempSp);
                    const std::vector<int> orphans = newCv->splinePoints;
                    newCv->splinePoints = newSplinePts;
                    newCv->p1 = newSplinePts.front();
                    newCv->p2 = newSplinePts.back();
                    cleanupOrphanPoints(sketch, orphans);
                    created.push_back(tempSp);
                }
                break;
            }
        }
    }

    return created;
}

int SketchSolverAndTools::project3DEdgeIntoSketch(Sketch& sketch, const BrepBody& body, int edgeIndex) {
    if (body.isNull() || edgeIndex < 1 || edgeIndex > body.edgeCount()) {
        return 0;
    }

    try {
        const TopoDS_Edge& edge = body.edgeAt(edgeIndex);
        if (edge.IsNull()) {
            return 0;
        }

        const CoordinateSystem& frame = sketch.plane();
        BRepAdaptor_Curve adaptor(edge);
        const double u0 = adaptor.FirstParameter();
        const double u1 = adaptor.LastParameter();
        if (!std::isfinite(u0) || !std::isfinite(u1) || std::abs(u1 - u0) < 1e-9) {
            return 0;
        }

        const GeomAbs_CurveType cType = adaptor.GetType();
        if (cType == GeomAbs_Line) {
            const Vec2 uv0 = frame.projectToUV(fromGpPnt(adaptor.Value(u0)));
            const Vec2 uv1 = frame.projectToUV(fromGpPnt(adaptor.Value(u1)));
            if ((uv1 - uv0).length() < 1e-6) {
                return 0;
            }
            return sketch.addLineSegment(uv0, uv1, false);
        }

        if (cType == GeomAbs_Circle) {
            const gp_Circ circ = adaptor.Circle();
            const gp_Dir cNorm = circ.Axis().Direction();
            const Vec3 cAxisVec{cNorm.X(), cNorm.Y(), cNorm.Z()};
            const double cosTilt = std::abs(cAxisVec.dot(frame.zAxis.normalized()));
            const bool isFullCircle = (std::abs((u1 - u0) - kTwoPi) < 1e-4);

            if (cosTilt > 1.0 - 1e-4) {
                if (isFullCircle) {
                    return sketch.addCircle(frame.projectToUV(fromGpPnt(circ.Location())), circ.Radius(), false);
                }
                const Vec2 uvStart = frame.projectToUV(fromGpPnt(adaptor.Value(u0)));
                const Vec2 uvMid = frame.projectToUV(fromGpPnt(adaptor.Value(0.5 * (u0 + u1))));
                const Vec2 uvEnd = frame.projectToUV(fromGpPnt(adaptor.Value(u1)));
                return sketch.addArc3Points(uvStart, uvMid, uvEnd, false);
            }

            if (isFullCircle && cosTilt > 1e-4) {
                const Vec2 centerUV = frame.projectToUV(fromGpPnt(circ.Location()));
                // Major axis direction in world is perpendicular to both cAxisVec and frame.zAxis
                const Vec3 majorWorld = cAxisVec.cross(frame.zAxis).normalized();
                const Vec2 majorUV{majorWorld.dot(frame.xAxis), majorWorld.dot(frame.yAxis)};
                const double rotRad = std::atan2(majorUV.y, majorUV.x);
                return sketch.addEllipse(centerUV, circ.Radius(), circ.Radius() * cosTilt, rotRad, false);
            }
        }

        if (cType == GeomAbs_Ellipse && std::abs(u1 - u0 - kTwoPi) < 1e-5) {
            const gp_Elips ellipse = adaptor.Ellipse();
            const auto axis = ellipse.Axis().Direction();
            if (std::abs(Vec3{axis.X(), axis.Y(), axis.Z()}.dot(frame.zAxis)) > 1.0 - 1e-8) {
                const auto x = ellipse.XAxis().Direction();
                const Vec3 dir{x.X(), x.Y(), x.Z()};
                return sketch.addEllipse(frame.projectToUV(fromGpPnt(ellipse.Location())),
                    ellipse.MajorRadius(), ellipse.MinorRadius(), std::atan2(dir.dot(frame.yAxis), dir.dot(frame.xAxis)));
            }
        }

        // General 3D curve projection (tilted arc, ellipse, BSpline, Bezier, etc.)
        constexpr int kSamples = 32;
        std::vector<Vec2> projectedPts;
        projectedPts.reserve(kSamples + 1);
        for (int i = 0; i <= kSamples; ++i) {
            const double u = u0 + (u1 - u0) * static_cast<double>(i) / static_cast<double>(kSamples);
            const Vec2 uv = frame.projectToUV(fromGpPnt(adaptor.Value(u)));
            if (projectedPts.empty() || (uv - projectedPts.back()).length() > 1e-5) {
                projectedPts.push_back(uv);
            }
        }
        if (projectedPts.size() < 2) {
            return 0;
        }

        // Check if projected curve collapsed into a straight segment (e.g. edge-on circle)
        const Vec2 chord = projectedPts.back() - projectedPts.front();
        const double chordLen = chord.length();
        if (chordLen > 1e-5) {
            double maxDev = 0.0;
            for (const Vec2& p : projectedPts) {
                maxDev = std::max(maxDev, std::abs((p - projectedPts.front()).cross(chord) / chordLen));
            }
            if (maxDev < 1e-4) {
                return sketch.addLineSegment(projectedPts.front(), projectedPts.back(), false);
            }
        }

        return sketch.addSpline(projectedPts, false);
    } catch (const Standard_Failure&) {
        return 0;
    }
}

std::vector<int> SketchSolverAndTools::project3DFaceLoopsIntoSketch(
    Sketch& sketch,
    const BrepBody& body,
    int faceIndex) {
    std::vector<int> createdCurves;
    if (body.isNull() || faceIndex < 1 || faceIndex > body.faceCount()) {
        return createdCurves;
    }

    const std::vector<int> boundaryEdges = body.faceBoundaryEdges(faceIndex);
    createdCurves.reserve(boundaryEdges.size());
    for (int eIdx : boundaryEdges) {
        const int cid = project3DEdgeIntoSketch(sketch, body, eIdx);
        if (cid > 0) {
            createdCurves.push_back(cid);
        }
    }

    // Weld coincident endpoints across the newly projected loop curves so connected loops share corner points!
    std::vector<int> candidateEndpointIds;
    for (int cid : createdCurves) {
        const SketchCurveEntity* cv = sketch.findCurve(cid);
        if (!cv) continue;
        if (cv->type == SketchCurveType::LineSegment) {
            candidateEndpointIds.push_back(cv->p1);
            candidateEndpointIds.push_back(cv->p2);
        } else if (cv->type == SketchCurveType::Arc) {
            candidateEndpointIds.push_back(cv->p2);
            candidateEndpointIds.push_back(cv->p3);
        } else if (cv->type == SketchCurveType::Spline && cv->splinePoints.size() >= 2) {
            candidateEndpointIds.push_back(cv->splinePoints.front());
            candidateEndpointIds.push_back(cv->splinePoints.back());
        }
    }

    std::map<int, int> remap;
    std::vector<int> canonicalIds;
    for (int pid : candidateEndpointIds) {
        if (remap.count(pid)) continue;
        const SketchPointEntity* pt = sketch.findPoint(pid);
        if (!pt) continue;
        int matchedCanon = 0;
        for (int canonId : canonicalIds) {
            const SketchPointEntity* canonPt = sketch.findPoint(canonId);
            if (canonPt && (canonPt->pos - pt->pos).length() <= 1e-4) {
                matchedCanon = canonId;
                break;
            }
        }
        if (matchedCanon > 0) {
            remap[pid] = matchedCanon;
        } else {
            canonicalIds.push_back(pid);
            remap[pid] = pid;
        }
    }

    std::vector<int> orphans;
    for (int cid : createdCurves) {
        SketchCurveEntity* cv = sketch.findCurve(cid);
        if (!cv) continue;
        auto remapSlot = [&](int& slot) {
            auto it = remap.find(slot);
            if (it != remap.end() && it->second != slot) {
                orphans.push_back(slot);
                slot = it->second;
            }
        };
        if (cv->type == SketchCurveType::LineSegment) {
            remapSlot(cv->p1);
            remapSlot(cv->p2);
        } else if (cv->type == SketchCurveType::Arc) {
            remapSlot(cv->p2);
            remapSlot(cv->p3);
        } else if (cv->type == SketchCurveType::Spline && cv->splinePoints.size() >= 2) {
            remapSlot(cv->splinePoints.front());
            remapSlot(cv->splinePoints.back());
            cv->p1 = cv->splinePoints.front();
            cv->p2 = cv->splinePoints.back();
        }
    }
    cleanupOrphanPoints(sketch, orphans);

    return createdCurves;
}

std::string SketchSolverAndTools::constraintDisplayNameZh(SketchConstraintKind kind) {
    switch (kind) {
        case SketchConstraintKind::Coincident:     return "重合";
        case SketchConstraintKind::PointOnCurve:   return "点在曲线上";
        case SketchConstraintKind::Tangent:        return "相切";
        case SketchConstraintKind::Concentric:     return "同心";
        case SketchConstraintKind::Parallel:       return "平行";
        case SketchConstraintKind::Perpendicular:  return "垂直";
        case SketchConstraintKind::Horizontal:     return "水平";
        case SketchConstraintKind::Vertical:       return "竖直";
        case SketchConstraintKind::Collinear:      return "共线";
        case SketchConstraintKind::Midpoint:       return "中点";
        case SketchConstraintKind::EqualLength:    return "等长";
        case SketchConstraintKind::EqualRadius:    return "等半径";
        case SketchConstraintKind::Symmetric:      return "对称";
        case SketchConstraintKind::Fixed:          return "固定";
        case SketchConstraintKind::ConstantAngle:  return "恒定角度";
        case SketchConstraintKind::ConstantLength: return "恒定长度";
        case SketchConstraintKind::Slope:          return "斜率";
        case SketchConstraintKind::Uniform:        return "均匀比例";
        case SketchConstraintKind::NonUniform:     return "非均匀比例";
    }
    return "几何约束";
}

Result<int> SketchSolverAndTools::applyInteractiveConstraint(
    Sketch& sketch,
    SketchConstraintKind kind,
    const std::vector<std::pair<int, bool>>& pickedEntityIdAndIsPoint) {
    // Deduplicate identical {id, isPoint} picks while preserving pick order
    std::vector<std::pair<int, bool>> picks;
    picks.reserve(pickedEntityIdAndIsPoint.size());
    for (const auto& item : pickedEntityIdAndIsPoint) {
        if (item.first <= 0) continue;
        if (std::find(picks.begin(), picks.end(), item) == picks.end()) {
            picks.push_back(item);
        }
    }

    if (picks.empty()) {
        return Result<int>::failure(ErrorCode::InvalidInput, "请先在草图中选择要添加约束的点或曲线对象");
    }

    for (const auto& [id, isPt] : picks) {
        if (isPt) {
            if (!sketch.findPoint(id)) {
                return Result<int>::failure(ErrorCode::InvalidInput, "所选草图点不存在或已被删除");
            }
        } else {
            if (!sketch.findCurve(id)) {
                return Result<int>::failure(ErrorCode::InvalidInput, "所选草图曲线不存在或已被删除");
            }
        }
    }

    auto isLineCurve = [&](int id) -> bool {
        const auto* cv = sketch.findCurve(id);
        return cv && cv->type == SketchCurveType::LineSegment;
    };
    auto isCircOrArcCurve = [&](int id) -> bool {
        const auto* cv = sketch.findCurve(id);
        return cv && (cv->type == SketchCurveType::Circle || cv->type == SketchCurveType::Arc);
    };
    auto hasCenterCurve = [&](int id) -> bool {
        const auto* cv = sketch.findCurve(id);
        return cv && (cv->type == SketchCurveType::Circle ||
                      cv->type == SketchCurveType::Arc ||
                      cv->type == SketchCurveType::Ellipse);
    };

    int lastAddedId = 0;

    switch (kind) {
        case SketchConstraintKind::Horizontal:
        case SketchConstraintKind::Vertical: {
            const std::string label = constraintDisplayNameZh(kind);
            if (picks.size() == 2 && picks[0].second && picks[1].second) {
                SketchConstraint c;
                c.kind = kind;
                c.entityA = picks[0].first;
                c.entityB = picks[1].first;
                c.entityAIsPoint = true;
                c.entityBIsPoint = true;
                lastAddedId = sketch.addConstraint(c);
                break;
            }
            bool allValidLinesOrEllipses = true;
            for (const auto& [id, isPt] : picks) {
                const auto* cv = isPt ? nullptr : sketch.findCurve(id);
                if (!cv || (cv->type != SketchCurveType::LineSegment && cv->type != SketchCurveType::Ellipse)) {
                    allValidLinesOrEllipses = false;
                    break;
                }
            }
            if (!allValidLinesOrEllipses) {
                return Result<int>::failure(
                    ErrorCode::InvalidInput,
                    label + "约束需要选择 1 条直线段（或椭圆），或选择 2 个草图点进行对齐");
            }
            for (const auto& [id, isPt] : picks) {
                (void)isPt;
                SketchConstraint c;
                c.kind = kind;
                c.entityA = id;
                c.entityAIsPoint = false;
                lastAddedId = sketch.addConstraint(c);
            }
            break;
        }

        case SketchConstraintKind::Fixed: {
            for (const auto& [id, isPt] : picks) {
                SketchConstraint c;
                c.kind = SketchConstraintKind::Fixed;
                c.entityA = id;
                c.entityAIsPoint = isPt;
                lastAddedId = sketch.addConstraint(c);
            }
            break;
        }

        case SketchConstraintKind::Coincident: {
            if (picks.size() != 2) {
                return Result<int>::failure(ErrorCode::InvalidInput, "重合约束需要选择 2 个草图对象（点与点、点与曲线、或两个圆/圆弧）");
            }
            const auto [idA, ptA] = picks[0];
            const auto [idB, ptB] = picks[1];
            const bool valid =
                (ptA && ptB) ||
                (ptA != ptB) ||
                (!ptA && !ptB && isCircOrArcCurve(idA) && isCircOrArcCurve(idB));
            if (!valid) {
                return Result<int>::failure(ErrorCode::InvalidInput, "重合约束仅支持：点+点、点+曲线、或两个圆/圆弧");
            }
            SketchConstraint c;
            c.kind = SketchConstraintKind::Coincident;
            c.entityA = idA;
            c.entityB = idB;
            c.entityAIsPoint = ptA;
            c.entityBIsPoint = ptB;
            lastAddedId = sketch.addConstraint(c);
            break;
        }

        case SketchConstraintKind::PointOnCurve: {
            if (picks.size() != 2 || picks[0].second == picks[1].second) {
                return Result<int>::failure(ErrorCode::InvalidInput, "点在曲线上约束需要选择 1 个草图点和 1 条曲线");
            }
            const int ptId = picks[0].second ? picks[0].first : picks[1].first;
            const int cvId = picks[0].second ? picks[1].first : picks[0].first;
            SketchConstraint c;
            c.kind = SketchConstraintKind::PointOnCurve;
            c.entityA = ptId;
            c.entityB = cvId;
            c.entityAIsPoint = true;
            c.entityBIsPoint = false;
            lastAddedId = sketch.addConstraint(c);
            break;
        }

        case SketchConstraintKind::Tangent: {
            if (picks.size() != 2 || picks[0].second || picks[1].second) {
                return Result<int>::failure(ErrorCode::InvalidInput, "相切约束需要选择 2 条曲线（直线与圆/圆弧/椭圆，或两个圆/圆弧）");
            }
            const int idA = picks[0].first;
            const int idB = picks[1].first;
            const bool valid =
                (isLineCurve(idA) && hasCenterCurve(idB)) ||
                (hasCenterCurve(idA) && isLineCurve(idB)) ||
                (isCircOrArcCurve(idA) && isCircOrArcCurve(idB));
            if (!valid) {
                return Result<int>::failure(ErrorCode::InvalidInput, "相切约束需要选择 1 条直线与 1 个圆/圆弧/椭圆，或 2 个圆/圆弧");
            }
            SketchConstraint c;
            c.kind = SketchConstraintKind::Tangent;
            c.entityA = idA;
            c.entityB = idB;
            c.entityAIsPoint = false;
            c.entityBIsPoint = false;
            lastAddedId = sketch.addConstraint(c);
            break;
        }

        case SketchConstraintKind::Concentric: {
            if (picks.size() != 2 || picks[0].second || picks[1].second ||
                !hasCenterCurve(picks[0].first) || !hasCenterCurve(picks[1].first)) {
                return Result<int>::failure(ErrorCode::InvalidInput, "同心约束需要选择 2 个圆、圆弧或椭圆");
            }
            SketchConstraint c;
            c.kind = SketchConstraintKind::Concentric;
            c.entityA = picks[0].first;
            c.entityB = picks[1].first;
            c.entityAIsPoint = false;
            c.entityBIsPoint = false;
            lastAddedId = sketch.addConstraint(c);
            break;
        }

        case SketchConstraintKind::Parallel:
        case SketchConstraintKind::Perpendicular:
        case SketchConstraintKind::Collinear: {
            const std::string label = constraintDisplayNameZh(kind);
            if (picks.size() != 2 || picks[0].second || picks[1].second ||
                !isLineCurve(picks[0].first) || !isLineCurve(picks[1].first)) {
                return Result<int>::failure(ErrorCode::InvalidInput, label + "约束需要选择 2 条直线段");
            }
            SketchConstraint c;
            c.kind = kind;
            c.entityA = picks[0].first;
            c.entityB = picks[1].first;
            c.entityAIsPoint = false;
            c.entityBIsPoint = false;
            lastAddedId = sketch.addConstraint(c);
            break;
        }

        case SketchConstraintKind::Midpoint: {
            if (picks.size() != 2 || picks[0].second == picks[1].second) {
                return Result<int>::failure(ErrorCode::InvalidInput, "中点约束需要选择 1 个草图点和 1 条直线段（或圆弧）");
            }
            const int ptId = picks[0].second ? picks[0].first : picks[1].first;
            const int cvId = picks[0].second ? picks[1].first : picks[0].first;
            const auto* cv = sketch.findCurve(cvId);
            if (!cv || (cv->type != SketchCurveType::LineSegment && cv->type != SketchCurveType::Arc)) {
                return Result<int>::failure(ErrorCode::InvalidInput, "中点约束的目标曲线必须是直线段或圆弧");
            }
            SketchConstraint c;
            c.kind = SketchConstraintKind::Midpoint;
            c.entityA = ptId;
            c.entityB = cvId;
            c.entityAIsPoint = true;
            c.entityBIsPoint = false;
            lastAddedId = sketch.addConstraint(c);
            break;
        }

        case SketchConstraintKind::EqualLength: {
            if (picks.size() != 2 || picks[0].second || picks[1].second) {
                return Result<int>::failure(ErrorCode::InvalidInput, "等长约束需要选择 2 条曲线（如两条直线段或圆弧）");
            }
            SketchConstraint c;
            c.kind = SketchConstraintKind::EqualLength;
            c.entityA = picks[0].first;
            c.entityB = picks[1].first;
            c.entityAIsPoint = false;
            c.entityBIsPoint = false;
            lastAddedId = sketch.addConstraint(c);
            break;
        }

        case SketchConstraintKind::EqualRadius: {
            if (picks.size() != 2 || picks[0].second || picks[1].second ||
                !hasCenterCurve(picks[0].first) || !hasCenterCurve(picks[1].first)) {
                return Result<int>::failure(ErrorCode::InvalidInput, "等半径约束需要选择 2 个圆或圆弧");
            }
            SketchConstraint c;
            c.kind = SketchConstraintKind::EqualRadius;
            c.entityA = picks[0].first;
            c.entityB = picks[1].first;
            c.entityAIsPoint = false;
            c.entityBIsPoint = false;
            lastAddedId = sketch.addConstraint(c);
            break;
        }

        case SketchConstraintKind::Symmetric: {
            if (picks.size() != 3) {
                return Result<int>::failure(
                    ErrorCode::InvalidInput,
                    "对称约束需要依次选择 3 个对象：2 个对称对象（点/直线/圆弧）与 1 条对称中心线（或中心点）");
            }
            std::vector<int> ptIds;
            std::vector<int> lineIds;
            std::vector<int> circIds;
            for (const auto& [id, isPt] : picks) {
                if (isPt) {
                    ptIds.push_back(id);
                } else if (isLineCurve(id)) {
                    lineIds.push_back(id);
                } else if (isCircOrArcCurve(id)) {
                    circIds.push_back(id);
                }
            }

            SketchConstraint c;
            c.kind = SketchConstraintKind::Symmetric;
            if (ptIds.size() == 2 && lineIds.size() == 1) {
                c.entityA = ptIds[0];
                c.entityB = ptIds[1];
                c.entityC = lineIds[0];
                c.entityAIsPoint = true;
                c.entityBIsPoint = true;
            } else if (ptIds.size() == 3) {
                c.entityA = ptIds[0];
                c.entityB = ptIds[1];
                c.entityC = ptIds[2];
                c.entityAIsPoint = true;
                c.entityBIsPoint = true;
            } else if (circIds.size() == 2 && lineIds.size() == 1) {
                c.entityA = circIds[0];
                c.entityB = circIds[1];
                c.entityC = lineIds[0];
                c.entityAIsPoint = false;
                c.entityBIsPoint = false;
            } else if (lineIds.size() == 3) {
                c.entityA = lineIds[0];
                c.entityB = lineIds[1];
                c.entityC = lineIds[2];
                c.entityAIsPoint = false;
                c.entityBIsPoint = false;
            } else {
                return Result<int>::failure(
                    ErrorCode::InvalidInput,
                    "对称约束仅支持：(2个点 + 1条对称轴直线)、(3个点)、(2条直线 + 第3条对称轴直线) 或 (2个圆/圆弧 + 1条对称轴直线)");
            }
            lastAddedId = sketch.addConstraint(c);
            break;
        }

        case SketchConstraintKind::ConstantAngle: {
            if (picks.size() == 1 && !picks[0].second && isLineCurve(picks[0].first)) {
                const auto* cv = sketch.findCurve(picks[0].first);
                const Vec2 d = sketch.findPoint(cv->p2)->pos - sketch.findPoint(cv->p1)->pos;
                SketchConstraint c;
                c.kind = SketchConstraintKind::ConstantAngle;
                c.entityA = cv->id;
                c.entityAIsPoint = false;
                c.auxValue = std::atan2(d.y, d.x) * kRadToDeg;
                lastAddedId = sketch.addConstraint(c);
            } else if (picks.size() == 2 && !picks[0].second && !picks[1].second &&
                       isLineCurve(picks[0].first) && isLineCurve(picks[1].first)) {
                const auto* cvA = sketch.findCurve(picks[0].first);
                const auto* cvB = sketch.findCurve(picks[1].first);
                const Vec2 dA = sketch.findPoint(cvA->p2)->pos - sketch.findPoint(cvA->p1)->pos;
                const Vec2 dB = sketch.findPoint(cvB->p2)->pos - sketch.findPoint(cvB->p1)->pos;
                SketchConstraint c;
                c.kind = SketchConstraintKind::ConstantAngle;
                c.entityA = cvA->id;
                c.entityB = cvB->id;
                c.entityAIsPoint = false;
                c.entityBIsPoint = false;
                c.auxValue = std::atan2(dA.cross(dB), dA.dot(dB)) * kRadToDeg;
                lastAddedId = sketch.addConstraint(c);
            } else {
                return Result<int>::failure(ErrorCode::InvalidInput, "恒定角度约束需要选择 1 条或 2 条直线段");
            }
            break;
        }

        case SketchConstraintKind::ConstantLength: {
            if (picks.size() == 1 && !picks[0].second && isLineCurve(picks[0].first)) {
                const auto* cv = sketch.findCurve(picks[0].first);
                const double len = (sketch.findPoint(cv->p2)->pos - sketch.findPoint(cv->p1)->pos).length();
                SketchConstraint c;
                c.kind = SketchConstraintKind::ConstantLength;
                c.entityA = cv->id;
                c.entityAIsPoint = false;
                c.auxValue = len;
                lastAddedId = sketch.addConstraint(c);
            } else if (picks.size() == 2 && picks[0].second && picks[1].second) {
                const double len = (sketch.findPoint(picks[1].first)->pos - sketch.findPoint(picks[0].first)->pos).length();
                SketchConstraint c;
                c.kind = SketchConstraintKind::ConstantLength;
                c.entityA = picks[0].first;
                c.entityB = picks[1].first;
                c.entityAIsPoint = true;
                c.entityBIsPoint = true;
                c.auxValue = len;
                lastAddedId = sketch.addConstraint(c);
            } else {
                return Result<int>::failure(ErrorCode::InvalidInput, "恒定长度约束需要选择 1 条直线段或 2 个草图点");
            }
            break;
        }

        case SketchConstraintKind::Slope: {
            if (picks.size() != 1 || picks[0].second || !isLineCurve(picks[0].first)) {
                return Result<int>::failure(ErrorCode::InvalidInput, "斜率约束需要选择 1 条直线段");
            }
            const auto* cv = sketch.findCurve(picks[0].first);
            const Vec2 d = sketch.findPoint(cv->p2)->pos - sketch.findPoint(cv->p1)->pos;
            SketchConstraint c;
            c.kind = SketchConstraintKind::Slope;
            c.entityA = cv->id;
            c.entityAIsPoint = false;
            c.auxValue = (std::abs(d.x) > 1e-6) ? (d.y / d.x) : 1e6;
            lastAddedId = sketch.addConstraint(c);
            break;
        }

        case SketchConstraintKind::Uniform:
        case SketchConstraintKind::NonUniform: {
            if (picks.size() != 1 || picks[0].second) {
                return Result<int>::failure(ErrorCode::InvalidInput, "比例约束需要选择 1 条样条或椭圆曲线");
            }
            SketchConstraint c;
            c.kind = kind;
            c.entityA = picks[0].first;
            c.entityAIsPoint = false;
            c.auxValue = 1.0;
            lastAddedId = sketch.addConstraint(c);
            break;
        }
    }

    const SketchSolveReport report = solve(sketch);
    return Result<int>::success(lastAddedId, report.statusTextZh);
}

// ============================================================================
// SketchSolverAndTools::buildProfileFaceOrWire & sampleCurveSegmentsForDisplay
// ============================================================================

namespace {

gp_Pln sketchPlane(const CoordinateSystem& frame) {
    return gp_Pln(gp_Ax3(toGpPnt(frame.origin), gp_Dir(frame.zAxis.x, frame.zAxis.y, frame.zAxis.z),
                         gp_Dir(frame.xAxis.x, frame.xAxis.y, frame.xAxis.z)));
}

TopoDS_Edge profileEdge(const Sketch& sketch, const SketchCurveEntity& cv, const gp_Ax3& axes) {
    const CoordinateSystem& frame = sketch.plane();
    const gp_Dir zDir = axes.Direction(), xDir = axes.XDirection();
    switch (cv.type) {
        case SketchCurveType::LineSegment: {
            const auto* p1 = sketch.findPoint(cv.p1);
            const auto* p2 = sketch.findPoint(cv.p2);
            if (!p1 || !p2) break;
            const gp_Pnt gp1 = toGpPnt(frame.toWorld(p1->pos));
            const gp_Pnt gp2 = toGpPnt(frame.toWorld(p2->pos));
            if (gp1.Distance(gp2) <= 1e-6) break;
            GC_MakeSegment segMaker(gp1, gp2);
            if (segMaker.IsDone()) {
                BRepBuilderAPI_MakeEdge me(segMaker.Value());
                if (me.IsDone()) {
                    return me.Edge();
                }
            }
            break;
        }

        case SketchCurveType::Circle: {
            const auto* ctr = sketch.findPoint(cv.p1);
            if (!ctr || cv.radius <= 1e-6) break;
            const gp_Pnt gpC = toGpPnt(frame.toWorld(ctr->pos));
            const gp_Circ circ(gp_Ax2(gpC, zDir, xDir), cv.radius);
            BRepBuilderAPI_MakeEdge me(circ);
            if (me.IsDone()) {
                return me.Edge();
            }
            break;
        }

        case SketchCurveType::Arc: {
            const auto* ctr = sketch.findPoint(cv.p1);
            const auto* sPt = sketch.findPoint(cv.p2);
            const auto* ePt = sketch.findPoint(cv.p3);
            if (!ctr || !sPt || !ePt || cv.radius <= 1e-6) break;
            const double aS = std::atan2(sPt->pos.y - ctr->pos.y, sPt->pos.x - ctr->pos.x);
            const double aE = std::atan2(ePt->pos.y - ctr->pos.y, ePt->pos.x - ctr->pos.x);
            const double sweep = ccwSweepRad(aS, aE);

            if ((sPt->pos - ePt->pos).length() <= 1e-5 || sweep >= kTwoPi - 1e-5) {
                const gp_Pnt gpC = toGpPnt(frame.toWorld(ctr->pos));
                const gp_Circ circ(gp_Ax2(gpC, zDir, xDir), cv.radius);
                BRepBuilderAPI_MakeEdge me(circ);
                if (me.IsDone()) {
                    return me.Edge();
                }
            } else {
                const double aMid = aS + 0.5 * sweep;
                const double rEff = 0.5 * ((sPt->pos - ctr->pos).length() + (ePt->pos - ctr->pos).length());
                const Vec2 midUV = ctr->pos + Vec2{rEff * std::cos(aMid), rEff * std::sin(aMid)};
                const gp_Pnt gpS = toGpPnt(frame.toWorld(sPt->pos));
                const gp_Pnt gpM = toGpPnt(frame.toWorld(midUV));
                const gp_Pnt gpE = toGpPnt(frame.toWorld(ePt->pos));

                GC_MakeArcOfCircle arcMaker(gpS, gpM, gpE);
                if (arcMaker.IsDone()) {
                    BRepBuilderAPI_MakeEdge me(arcMaker.Value());
                    if (me.IsDone()) {
                        return me.Edge();
                    }
                } else {
                    const gp_Pnt gpC = toGpPnt(frame.toWorld(ctr->pos));
                    const gp_Circ circ(gp_Ax2(gpC, zDir, xDir), cv.radius);
                    GC_MakeArcOfCircle fallbackArc(circ, gpS, gpE, true);
                    if (fallbackArc.IsDone()) {
                        BRepBuilderAPI_MakeEdge me(fallbackArc.Value());
                        if (me.IsDone()) {
                            return me.Edge();
                        }
                    }
                }
            }
            break;
        }

        case SketchCurveType::Ellipse: {
            const auto* ctr = sketch.findPoint(cv.p1);
            if (!ctr || cv.radius <= 1e-6 || cv.minorRadius <= 1e-6) break;
            double maj = cv.radius;
            double min = cv.minorRadius;
            double rot = cv.rotationRad;
            if (min > maj) {
                std::swap(maj, min);
                rot += 0.5 * kPi;
            }
            const Vec3 majWorld = (frame.xAxis * std::cos(rot) + frame.yAxis * std::sin(rot)).normalized();
            const gp_Pnt gpC = toGpPnt(frame.toWorld(ctr->pos));
            const gp_Dir gpMaj(majWorld.x, majWorld.y, majWorld.z);
            const gp_Elips elips(gp_Ax2(gpC, zDir, gpMaj), maj, min);
            BRepBuilderAPI_MakeEdge me(elips);
            if (me.IsDone()) {
                return me.Edge();
            }
            break;
        }

        case SketchCurveType::Spline: {
            std::vector<gp_Pnt> worldPts;
            for (int pid : cv.splinePoints) {
                if (const auto* pt = sketch.findPoint(pid)) {
                    const gp_Pnt wp = toGpPnt(frame.toWorld(pt->pos));
                    if (worldPts.empty() || wp.Distance(worldPts.back()) > 1e-6) {
                        worldPts.push_back(wp);
                    }
                }
            }
            if (worldPts.size() < 2) break;
            bool periodic = false;
            if (worldPts.size() >= 4 && worldPts.front().Distance(worldPts.back()) <= 1e-5) {
                periodic = true;
                worldPts.pop_back();
            }
            occ::handle<NCollection_HArray1<gp_Pnt>> hPts =
                new NCollection_HArray1<gp_Pnt>(1, static_cast<int>(worldPts.size()));
            for (std::size_t i = 0; i < worldPts.size(); ++i) {
                hPts->SetValue(static_cast<int>(i) + 1, worldPts[i]);
            }
            GeomAPI_Interpolate interp(hPts, periodic, 1e-6);
            interp.Perform();
            if (interp.IsDone()) {
                BRepBuilderAPI_MakeEdge me(interp.Curve());
                if (me.IsDone()) {
                    return me.Edge();
                }
            }
            break;
        }
    }
    return {};
}

occ::handle<NCollection_HSequence<TopoDS_Shape>> profileEdges(const Sketch& sketch, bool skipInvalid = false) {
    occ::handle<NCollection_HSequence<TopoDS_Shape>> edges = new NCollection_HSequence<TopoDS_Shape>();
    const gp_Ax3 axes = sketchPlane(sketch.plane()).Position();
    for (const auto& cv : sketch.curves()) {
        if (cv.construction) continue;
        try {
            const auto edge = profileEdge(sketch, cv, axes);
            if (!edge.IsNull()) edges->Append(edge);
        } catch (const Standard_Failure&) {
            if (!skipInvalid) throw;
        }
    }
    return edges;
}

} // namespace

Result<BrepBody> SketchSolverAndTools::buildProfileFaceOrWire(const Sketch& sketch, bool requireClosedFace) {
    try {
        const gp_Pln sketchPln = sketchPlane(sketch.plane());
        const gp_Pnt origin = sketchPln.Location();
        auto edgeSeq = profileEdges(sketch);

        if (edgeSeq->IsEmpty()) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Sketch has no non-construction profile curves");
        }

        occ::handle<NCollection_HSequence<TopoDS_Shape>> wireSeq =
            ShapeAnalysis_FreeBounds::ConnectEdgesToWires(edgeSeq, 1e-3, false);
        if (wireSeq.IsNull() || wireSeq->IsEmpty()) {
            return Result<BrepBody>::failure(ErrorCode::InvalidOutput, "Failed to connect sketch curves into wires");
        }

        std::vector<TopoDS_Wire> closedWires;
        std::vector<TopoDS_Wire> allWires;
        for (int i = 1; i <= wireSeq->Length(); ++i) {
            const TopoDS_Wire w = TopoDS::Wire(wireSeq->Value(i));
            if (w.IsNull()) continue;
            allWires.push_back(w);

            bool isClosed = BRep_Tool::IsClosed(w);
            if (!isClosed) {
                TopoDS_Vertex vf, vl;
                TopExp::Vertices(w, vf, vl);
                if (!vf.IsNull() && !vl.IsNull() &&
                    BRep_Tool::Pnt(vf).Distance(BRep_Tool::Pnt(vl)) <= 1e-3) {
                    isClosed = true;
                }
            }
            if (isClosed) {
                closedWires.push_back(w);
            }
        }

        if (!requireClosedFace) {
            if (allWires.empty()) {
                return Result<BrepBody>::failure(ErrorCode::InvalidOutput, "No valid wires constructed");
            }
            if (allWires.size() == 1) {
                return Result<BrepBody>::success(BrepBody(allWires.front()));
            }
            TopoDS_Compound comp;
            BRep_Builder builder;
            builder.MakeCompound(comp);
            for (const TopoDS_Wire& w : allWires) {
                builder.Add(comp, w);
            }
            return Result<BrepBody>::success(BrepBody(comp));
        }

        if (closedWires.empty()) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Sketch contains no closed profile loop");
        }

        struct LoopRecord {
            TopoDS_Wire positiveWire;
            TopoDS_Face singleFace;
            double area = 0.0;
            gp_Pnt samplePt;
        };

        std::vector<LoopRecord> loops;
        loops.reserve(closedWires.size());
        for (const TopoDS_Wire& w : closedWires) {
            BRepBuilderAPI_MakeFace mf(sketchPln, w, true);
            if (!mf.IsDone()) continue;
            ShapeFix_Face sff(mf.Face());
            sff.Perform();
            const TopoDS_Face fixedSingle = sff.Face();
            if (fixedSingle.IsNull()) continue;

            GProp_GProps props;
            BRepGProp::SurfaceProperties(fixedSingle, props);
            const double area = std::abs(props.Mass());
            if (area <= 1e-7) continue;

            gp_Pnt samplePt = origin;
            TopExp_Explorer expE(fixedSingle, TopAbs_EDGE);
            if (expE.More()) {
                BRepAdaptor_Curve ec(TopoDS::Edge(expE.Current()));
                samplePt = ec.Value(0.5 * (ec.FirstParameter() + ec.LastParameter()));
            }

            TopoDS_Wire outerPos = BRepTools::OuterWire(fixedSingle);
            if (outerPos.IsNull()) outerPos = w;
            loops.push_back(LoopRecord{outerPos, fixedSingle, area, samplePt});
        }

        if (loops.empty()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Closed sketch wires have zero planar area");
        }

        // Sort closed loops largest-area first for outer / hole / island containment hierarchy
        std::sort(loops.begin(), loops.end(),
                  [](const LoopRecord& a, const LoopRecord& b) { return a.area > b.area; });

        const std::size_t nLoops = loops.size();
        std::vector<int> depth(nLoops, 0);
        std::vector<int> parent(nLoops, -1);

        for (std::size_t j = 0; j < nLoops; ++j) {
            for (std::size_t i = 0; i < j; ++i) {
                BRepClass_FaceClassifier classifier(loops[i].singleFace, loops[j].samplePt, 1e-4);
                if (classifier.State() == TopAbs_IN) {
                    depth[j] += 1;
                    parent[j] = static_cast<int>(i); // loops[i] is sorted descending so last container is immediate parent
                }
            }
        }

        std::vector<TopoDS_Face> builtFaces;
        for (std::size_t i = 0; i < nLoops; ++i) {
            if (depth[i] % 2 != 0) {
                continue; // Odd depth = interior hole loop
            }
            BRepBuilderAPI_MakeFace mf(sketchPln, loops[i].positiveWire, true);
            if (!mf.IsDone()) continue;

            for (std::size_t h = i + 1; h < nLoops; ++h) {
                if (parent[h] == static_cast<int>(i) && depth[h] == depth[i] + 1) {
                    const TopoDS_Wire holeWire = TopoDS::Wire(loops[h].positiveWire.Reversed());
                    mf.Add(holeWire);
                }
            }

            if (mf.IsDone()) {
                ShapeFix_Face fixer(mf.Face());
                fixer.FixWireMode() = 1;
                fixer.FixOrientationMode() = 1;
                fixer.Perform();
                const TopoDS_Shape fixedShape = fixer.Result();
                for (TopExp_Explorer expF(fixedShape, TopAbs_FACE); expF.More(); expF.Next()) {
                    builtFaces.push_back(TopoDS::Face(expF.Current()));
                }
            }
        }

        if (builtFaces.empty()) {
            return Result<BrepBody>::failure(ErrorCode::InvalidOutput, "Failed to build planar profile face");
        }
        if (builtFaces.size() == 1) {
            return Result<BrepBody>::success(BrepBody(builtFaces.front()));
        }

        TopoDS_Compound comp;
        BRep_Builder builder;
        builder.MakeCompound(comp);
        for (const TopoDS_Face& f : builtFaces) {
            builder.Add(comp, f);
        }
        return Result<BrepBody>::success(BrepBody(comp));
    } catch (const Standard_Failure& ex) {
        return Result<BrepBody>::failure(
            ErrorCode::InvalidOutput,
            std::string("OCCT profile construction exception: ") + (ex.GetMessageString() ? ex.GetMessageString() : ""));
    }
}

namespace {

std::vector<Vec2> sampleWireUV(const CoordinateSystem& frame, const TopoDS_Face& face,
                               const TopoDS_Wire& wire) {
    std::vector<Vec2> polygon;
    for (BRepTools_WireExplorer it(wire, face); it.More(); it.Next()) {
        const TopoDS_Edge& edge = it.Current();
        BRepAdaptor_Curve curve(edge);
        double start = curve.FirstParameter(), end = curve.LastParameter();
        const auto type = curve.GetType();
        const int steps = type == GeomAbs_Line ? 1 :
            (type == GeomAbs_Circle || type == GeomAbs_Ellipse ?
             std::max(4, static_cast<int>(std::ceil(std::abs(end - start) * 96 / kTwoPi))) : 64);
        if (edge.Orientation() == TopAbs_REVERSED) std::swap(start, end);
        for (int i = 0; i < steps; ++i) {
            const Vec2 uv = frame.projectToUV(fromGpPnt(curve.Value(start + (end - start) * i / steps)));
            if (polygon.empty() || (uv - polygon.back()).lengthSq() > 1e-16) polygon.push_back(uv);
        }
    }
    return polygon;
}

std::optional<gp_Pnt> regionInterior(const TopoDS_Face& face, const gp_Pnt& centroid,
                                     const CoordinateSystem& plane, double area) {
    auto inside = [&](const gp_Pnt& p) { return BRepClass_FaceClassifier(face, p, 1e-7).State() == TopAbs_IN; };
    if (inside(centroid)) return centroid;
    gp_Pnt p;
    gp_Pnt2d uv;
    if (BOPTools_AlgoTools3D::PointInFace(face, p, uv, new IntTools_Context) == 0 && inside(p)) return p;
    // A short inward normal from an analytic boundary also works for very thin crescents.
    for (TopExp_Explorer it(face, TopAbs_EDGE); it.More(); it.Next()) {
        BRepAdaptor_Curve curve(TopoDS::Edge(it.Current()));
        gp_Vec tangent;
        gp_Pnt boundary;
        curve.D1((curve.FirstParameter() + curve.LastParameter()) * 0.5, boundary, tangent);
        if (tangent.SquareMagnitude() < 1e-18) continue;
        const Vec3 normal = plane.zAxis.cross({tangent.X(), tangent.Y(), tangent.Z()}).normalized();
        for (double step = std::max(1e-5, std::sqrt(area) * 0.1); step > 1e-7; step *= 0.25) {
            for (double sign : {1., -1.}) {
                p = toGpPnt(fromGpPnt(boundary) + normal * (sign * step));
                if (inside(p)) return p;
            }
        }
    }
    return {};
}

std::optional<SketchClosedRegion> describeRegion(const CoordinateSystem& plane, TopoDS_Face face) {
    const auto normal = BRepAdaptor_Surface(face).Plane().Axis().Direction();
    const double alignment = Vec3{normal.X(), normal.Y(), normal.Z()}.dot(plane.zAxis);
    face.Orientation(alignment > 0 ? TopAbs_FORWARD : TopAbs_REVERSED);
    GProp_GProps props;
    BRepGProp::SurfaceProperties(face, props);
    SketchClosedRegion region;
    region.areaMm2 = std::abs(props.Mass());
    if (region.areaMm2 <= Precision::SquareConfusion()) return {};
    const auto interior = regionInterior(face, props.CentreOfMass(), plane, region.areaMm2);
    if (!interior) return {};
    region.interiorPointUV = plane.projectToUV(fromGpPnt(*interior));
    const TopoDS_Wire outer = BRepTools::OuterWire(face);
    if (outer.IsNull()) return {};
    region.outerPolygonUV = sampleWireUV(plane, face, outer);
    if (region.outerPolygonUV.size() < 3) return {};
    for (TopExp_Explorer it(face, TopAbs_WIRE); it.More(); it.Next()) {
        const auto hole = TopoDS::Wire(it.Current());
        if (hole.IsSame(outer) || hole.Orientation() == TopAbs_INTERNAL) continue;
        auto polygon = sampleWireUV(plane, face, hole);
        if (polygon.size() >= 3) region.holePolygonsUV.push_back(std::move(polygon));
    }
    region.planarFace = BrepBody(face);
    return region;
}

} // namespace

std::vector<int> SketchSolverAndTools::intersect3DBodyWithSketchPlane(Sketch& sketch, const BrepBody& body) {
    if (body.isNull()) return {};
    std::vector<int> ids;
    try {
        BRepAlgoAPI_Section section(body.shape(), sketchPlane(sketch.plane()), false);
        section.SetRunParallel(false);
        section.Approximation(true);
        section.Build();
        if (!section.IsDone() || section.Shape().IsNull()) return {};
        const BrepBody edges(section.Shape());
        Sketch staged = sketch;
        EndpointIndex index;
        for (int i = 1; i <= edges.edgeCount(); ++i) {
            const int id = project3DEdgeIntoSketch(staged, edges, i);
            if (auto* curve = staged.findCurve(id)) {
                weldEndpoints(staged, *curve, index);
                ids.push_back(id);
            }
        }
        if (!ids.empty()) sketch = std::move(staged);
    } catch (const Standard_Failure&) { return {}; }
    return ids;
}

std::vector<SketchClosedRegion> SketchSolverAndTools::extractClosedRegions(const Sketch& sketch) {
    std::vector<SketchClosedRegion> regions;
    auto collect = [&](const TopoDS_Shape& shape, const std::vector<gp_Pnt>& corners) {
        for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next()) {
            const auto face = TopoDS::Face(it.Current());
            const bool exterior = std::any_of(corners.begin(), corners.end(), [&](const gp_Pnt& p) {
                const auto state = BRepClass_FaceClassifier(face, p, 1e-6).State();
                return state == TopAbs_IN || state == TopAbs_ON;
            });
            if (!exterior) {
                if (auto region = describeRegion(sketch.plane(), face)) regions.push_back(std::move(*region));
            }
        }
    };
    try {
        const auto edges = profileEdges(sketch, true);
        if (edges->IsEmpty()) return {};
        const gp_Pln plane = sketchPlane(sketch.plane());
        gp_Trsf toUV;
        toUV.SetTransformation(plane.Position());
        Bnd_Box bounds;
        NCollection_List<TopoDS_Shape> tools;
        for (int i = 1; i <= edges->Length(); ++i) {
            const auto& edge = edges->Value(i);
            tools.Append(edge);
            BRepBndLib::AddOptimal(edge.Moved(TopLoc_Location(toUV)), bounds, false, false);
        }
        if (bounds.IsVoid()) return {};
        double u0, v0, z0, u1, v1, z1;
        bounds.Get(u0, v0, z0, u1, v1, z1);
        const double margin = std::max(25.0, 0.35 * std::hypot(u1 - u0, v1 - v0));
        u0 -= margin;
        v0 -= margin;
        u1 += margin;
        v1 += margin;
        NCollection_List<TopoDS_Shape> arguments;
        arguments.Append(BRepBuilderAPI_MakeFace(plane, u0, u1, v0, v1).Face());
        BRepAlgoAPI_Splitter splitter;
        splitter.SetArguments(arguments);
        splitter.SetTools(tools);
        splitter.SetRunParallel(false);
        splitter.SetFuzzyValue(1e-4);
        splitter.Build();
        if (splitter.IsDone() && !splitter.Shape().IsNull()) {
            std::vector<gp_Pnt> corners;
            for (double u : {u0 + 1e-3, u1 - 1e-3})
                for (double v : {v0 + 1e-3, v1 - 1e-3})
                    corners.push_back(toGpPnt(sketch.plane().toWorld({u, v})));
            collect(splitter.Shape(), corners);
        }
    } catch (const Standard_Failure&) { regions.clear(); }
    if (regions.empty()) {
        const auto profile = buildProfileFaceOrWire(sketch, true);
        if (profile.ok()) {
            try { collect(profile.value->shape(), {}); }
            catch (const Standard_Failure&) { return {}; }
        }
    }
    auto key = [](const SketchClosedRegion& r) {
        return std::tuple(std::round(r.interiorPointUV.x * 1e7), std::round(r.interiorPointUV.y * 1e7),
                          r.areaMm2, r.interiorPointUV.x, r.interiorPointUV.y);
    };
    std::sort(regions.begin(), regions.end(), [&](const auto& a, const auto& b) { return key(a) < key(b); });
    for (size_t i = 0; i < regions.size(); ++i) regions[i].regionId = static_cast<int>(i + 1);
    return regions;
}

Result<BrepBody> SketchSolverAndTools::buildRegionProfileFace(const Sketch& sketch,
                                                             const std::vector<int>& oneBasedRegionIds) {
    if (oneBasedRegionIds.empty()) return buildProfileFaceOrWire(sketch, true);
    const auto regions = extractClosedRegions(sketch);
    const std::set<int> ids(oneBasedRegionIds.begin(), oneBasedRegionIds.end());
    if (*ids.begin() < 1 || *ids.rbegin() > static_cast<int>(regions.size()))
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Selected sketch region no longer exists");
    if (ids.size() == 1) return Result<BrepBody>::success(regions[*ids.begin() - 1].planarFace);
    try {
        NCollection_List<TopoDS_Shape> arguments, tools;
        for (int id : ids)
            (arguments.IsEmpty() ? arguments : tools).Append(regions[id - 1].planarFace.shape());
        BRepAlgoAPI_Fuse fuse;
        fuse.SetArguments(arguments);
        fuse.SetTools(tools);
        fuse.SetRunParallel(false);
        fuse.Build();
        if (!fuse.IsDone() || fuse.Shape().IsNull())
            return Result<BrepBody>::failure(ErrorCode::InvalidOutput, "Could not fuse selected sketch regions");
        ShapeUpgrade_UnifySameDomain unify(fuse.Shape(), true, true, false);
        unify.Build();
        const auto shape = unify.Shape();
        TopExp_Explorer faces(shape, TopAbs_FACE);
        if (!faces.More()) return Result<BrepBody>::failure(ErrorCode::InvalidOutput, "Empty region union");
        const auto first = faces.Current();
        faces.Next();
        return Result<BrepBody>::success(BrepBody(faces.More() ? shape : first));
    } catch (const Standard_Failure& ex) {
        return Result<BrepBody>::failure(ErrorCode::InvalidOutput,
            ex.GetMessageString() ? ex.GetMessageString() : "Failed to construct region union");
    }
}

std::vector<std::pair<Vec2, Vec2>> SketchSolverAndTools::sampleCurveSegmentsForDisplay(
    const Sketch& sketch,
    int arcSubdiv) {
    const int subdiv = std::max(8, arcSubdiv);
    std::vector<std::pair<Vec2, Vec2>> segments;

    for (const SketchCurveEntity& cv : sketch.curves()) {
        const std::vector<Vec2> poly = sampleSingleCurvePolyline(sketch, cv, subdiv);
        for (std::size_t i = 0; i + 1 < poly.size(); ++i) {
            segments.emplace_back(poly[i], poly[i + 1]);
        }
    }
    return segments;
}

} // namespace ugnx
