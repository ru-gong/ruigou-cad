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
#include <Eigen/SparseCholesky>
#include <Eigen/SparseQR>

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
#include <Message.hxx>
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
#include <deque>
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

bool finiteUV(Vec2 p) noexcept {
    return std::isfinite(p.x) && std::isfinite(p.y);
}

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
    const double sweep = wrapTwoPi(endAngle - startAngle);
    // Only coincident directions stand for a full turn. A tiny positive
    // angle can still represent a measurable length on a large radius.
    return sweep == 0.0 ? kTwoPi : sweep;
}

bool solveCircumcircle(const Vec2& p1, const Vec2& p2, const Vec2& p3, Vec2& centerOut, double& radiusOut) noexcept {
    const Vec2 a = p2 - p1;
    const Vec2 b = p3 - p1;
    const double d = 2.0 * a.cross(b);
    if (!std::isfinite(d) || std::abs(d) <= 1e-12 * a.length() * b.length()) {
        return false;
    }
    const double aSq = a.lengthSq();
    const double bSq = b.lengthSq();
    const Vec2 rel{(b.y * aSq - a.y * bSq) / d, (a.x * bSq - b.x * aSq) / d};
    centerOut = p1 + rel;
    radiusOut = rel.length();
    return radiusOut > 1e-9 && std::isfinite(radiusOut) && finiteUV(centerOut);
}

bool angleInCcwSweep(double angle, double startAngle, double sweepRad, double tol = 1e-6) noexcept {
    if (sweepRad >= kTwoPi - tol) {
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

bool pointOnArcFilter(const Sketch&, const SketchCurveEntity&, const Vec2&, double tolRad = 1e-5);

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
    if (!finiteUV(uv)) return 0;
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
    // Either input can alias a point in points_ and become invalid on insertion.
    const Vec2 end = b;
    if (!finiteUV(a) || !finiteUV(end)) return 0;
    const int p1 = addPoint(a, construction, false);
    const int p2 = addPoint(end, construction, false);
    return addLine(p1, p2, construction);
}

int Sketch::addCircle(const Vec2& center, double radiusMm, bool construction) {
    const double r = std::abs(radiusMm);
    if (!finiteUV(center) || !std::isfinite(r) || r < 1e-7) {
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
    if (!std::isfinite(r) || r < 1e-7 || rStart < 1e-12 || rEnd < 1e-12) {
        return 0;
    }
    const double angStart = std::atan2(startPt.y - center.y, startPt.x - center.x);
    const double angEnd = std::atan2(endPt.y - center.y, endPt.x - center.x);
    const Vec2 exactStart = center + Vec2{r * std::cos(angStart), r * std::sin(angStart)};
    const Vec2 exactEnd = center + Vec2{r * std::cos(angEnd), r * std::sin(angEnd)};
    if (!finiteUV(exactStart) || !finiteUV(exactEnd)) return 0;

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
    if (!finiteUV(center) || !std::isfinite(a) || !std::isfinite(b) || !std::isfinite(rot) ||
        a < 1e-7 || b < 1e-7) {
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
    if (throughPts.size() < 2 || !std::all_of(throughPts.begin(), throughPts.end(), finiteUV)) {
        return 0;
    }
    // Filter duplicates before mutating the sketch. An all-coincident spline
    // must not leave an orphan point or consume an entity id.
    if (std::none_of(throughPts.begin() + 1, throughPts.end(), [&](Vec2 p) {
            return (p - throughPts.front()).length() >= 1e-7;
        })) return 0;
    std::vector<int> ptIds;
    ptIds.reserve(throughPts.size());
    for (const Vec2& uv : throughPts) {
        if (!ptIds.empty() && (points_.back().pos - uv).length() < 1e-7) continue;
        ptIds.push_back(addPoint(uv, construction, false));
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
    if (!finiteUV(cornerA) || !finiteUV(cornerB) ||
        std::abs(cornerB.x - cornerA.x) < 1e-7 || std::abs(cornerB.y - cornerA.y) < 1e-7) {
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
    if (!std::isfinite(edge.length()) || edge.length() < 1e-7) return {};
    const Vec2 normal = Vec2{-edge.y, edge.x} / edge.length();
    const double height = (heightPoint - cornerA).dot(normal);
    if (!std::isfinite(height) || std::abs(height) < 1e-7) return {};
    const Vec2 offset = normal * height;
    const Vec2 a = cornerA, b = cornerB;
    if (!finiteUV(a + offset) || !finiteUV(b + offset)) return {};
    const std::array<int, 4> points{addPoint(a), addPoint(b), addPoint(b + offset), addPoint(a + offset)};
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
    if (!finiteUV(hintCenterUV) || curveIdA == curveIdB || curveIdA == curveIdC || curveIdB == curveIdC) return 0;
    std::vector<GccEnt_QualifiedLin> lines;
    std::vector<GccEnt_QualifiedCirc> circles;
    std::vector<const SketchCurveEntity*> arcs;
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
                if (curve->type == SketchCurveType::Arc) arcs.push_back(curve);
                circles.push_back(GccEnt::Unqualified(gp_Circ2d(gp_Ax2d(origin, gp_Dir2d(1, 0)), curve->radius)));
            } else return 0;
        }
        const gp_Pnt2d hint(hintCenterUV.x, hintCenterUV.y);
        auto choose = [&](const GccAna_Circ2d3Tan& solutions) {
            if (!solutions.IsDone()) return;
            for (int i = 1; i <= solutions.NbSolutions(); ++i) {
                const auto circle = solutions.ThisSolution(i);
                // The analytic solver sees infinite supporting circles. A
                // containing solution touches the far side of a finite arc.
                const Vec2 center{circle.Location().X(), circle.Location().Y()};
                if (!finiteUV(center) || !std::isfinite(circle.Radius())) continue;
                if (std::any_of(arcs.begin(), arcs.end(), [&](const auto* arc) {
                        const Vec2 c = findPoint(arc->p1)->pos;
                        const Vec2 dir = center - c;
                        if (dir.length() < 1e-9) return true;
                        const bool contains = circle.Radius() > arc->radius && circle.Radius() > dir.length();
                        const double r = contains ? -arc->radius : arc->radius;
                        return !pointOnArcFilter(*this, *arc, c + dir.normalized() * r);
                    })) continue;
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

std::vector<int> Sketch::addCenterRectangle(const Vec2& centerUV, double width, double height, bool addAutoConstraints) {
    const Vec2 center = centerUV;
    const double hw = 0.5 * std::abs(width);
    const double hh = 0.5 * std::abs(height);
    if (!finiteUV(center + Vec2{hw, hh}) || !finiteUV(center - Vec2{hw, hh}) || hw < 1e-7 || hh < 1e-7) {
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

std::vector<int> Sketch::addObroundSlot(const Vec2& a, const Vec2& b, double diameterMm) {
    const Vec2 centerA = a, centerB = b;
    const double r = 0.5 * std::abs(diameterMm);
    const Vec2 axis = centerB - centerA;
    const double len = axis.length();
    if (!std::isfinite(r) || !std::isfinite(len) || r < 1e-7 || len < 1e-7) {
        return {};
    }

    const Vec2 dir = axis / len;
    const Vec2 perp{-dir.y, dir.x}; // +90 deg CCW
    for (const auto& c : {centerA, centerB})
        if (!finiteUV(c + perp * r) || !finiteUV(c - perp * r)) return {};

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

std::vector<int> Sketch::addRegularPolygon(const Vec2& centerUV, int sides, double circumRadiusMm, double startAngleRad) {
    const Vec2 center = centerUV;
    const double r = std::abs(circumRadiusMm);
    if (sides < 3 || !std::isfinite(startAngleRad) || !finiteUV(center + Vec2{r,r}) ||
        !finiteUV(center - Vec2{r,r}) || r < 1e-7) {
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

// One block has fixed row count and touches only its incident scalar variables.
// The pointers refer to stable sketch storage for the duration of solveSketch.
struct ResidualBlock {
    const SketchCurveEntity* arc = nullptr;
    const SketchConstraint* constraint = nullptr;
    const SketchDimension* dimension = nullptr;
    std::vector<int> columns;
    int offset = 0;
    int rows = 0;
    int spanChecks = 0;
    // Perimeter is the one potentially sketch-wide dimension. Index its
    // additive terms in the same order as columns, for local differentiation.
    std::vector<std::vector<const SketchCurveEntity*>> perimeterTerms;
};

class DisjointSets {
    std::vector<int> parent;
    std::vector<int> size;
public:
    explicit DisjointSets(int count) : parent(count), size(count, 1) {
        std::iota(parent.begin(), parent.end(), 0);
    }
    int root(int i) {
        while (parent[i] != i) {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        return i;
    }
    void join(int a, int b) {
        a = root(a);
        b = root(b);
        if (a == b) return;
        if (size[a] < size[b]) std::swap(a, b);
        parent[b] = a;
        size[a] += size[b];
    }
};

struct SolverState {
    std::unordered_map<int, const SketchCurveEntity*> curves;
    std::unordered_map<int, int> pointClass;
    std::unordered_map<int, int> tangentBranch;

    const SketchCurveEntity* findCurve(int id) const {
        const auto it = curves.find(id);
        return it == curves.end() ? nullptr : it->second;
    }
    bool coincident(int a, int b) const {
        return a == b || pointClass.at(a) == pointClass.at(b);
    }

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

double computeCurveLengthInState(const SketchCurveEntity& cv, const SolverState& st) {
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
            // Complete elliptic integral E via the arithmetic-geometric
            // mean. Normalize first to cover very eccentric ellipses.
            const double major = std::max(a, b);
            const double ratio = std::min(a, b) / major;
            if (ratio < 1e-9) return 4.0 * major;
            double x = 1, y = ratio, factor = 0.5 * (1 + ratio * ratio);
            for (int i = 0; i < 16; ++i) {
                const double halfDiff = 0.5 * (x - y);
                if (halfDiff <= 1e-15 * x) break;
                factor -= std::ldexp(halfDiff * halfDiff, i);
                y = std::sqrt(x * y);
                x -= halfDiff;
            }
            return kTwoPi * major * (factor / x);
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
    return 0.0;
}

double signedPointToSplineDistance(const Vec2& pt, const std::vector<Vec2>& splinePts) {
    if (splinePts.size() < 2) return 0.0;
    const int samples = std::max(48, 8 * static_cast<int>(splinePts.size()));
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
    const Vec2 delta = pt - closest;
    // A point on the extension beyond a clamped endpoint is off the spline.
    if (bestU == 0.0 || bestU == 1.0 || tang.lengthSq() < 1e-14)
        return delta.length();
    return tang.cross(delta) / tang.length();
}

// Perimeter dimensions follow shared IDs and explicit point coincidences.
// Do not infer a permanent connection merely from a transient XY coincidence.
std::vector<int> findConnectedNonConstructionChain(const SolverState& st, int seed) {
    if (!st.findCurve(seed)) return {};
    std::unordered_map<int, std::vector<int>> incident;
    auto endpoints = [&](const SketchCurveEntity& cv) -> std::pair<int, int> {
        if (cv.type == SketchCurveType::LineSegment) return {cv.p1, cv.p2};
        if (cv.type == SketchCurveType::Arc) return {cv.p2, cv.p3};
        if (cv.type == SketchCurveType::Spline)
            return {cv.splinePoints.front(), cv.splinePoints.back()};
        return {0, 0};
    };
    for (const auto& [id, cv] : st.curves) {
        if (cv->construction) continue;
        const auto [a, b] = endpoints(*cv);
        if (a) incident[st.pointClass.at(a)].push_back(id);
        if (b) incident[st.pointClass.at(b)].push_back(id);
    }
    std::set<int> visited{seed};
    std::vector<int> queue{seed};
    while (!queue.empty()) {
        const auto [a, b] = endpoints(*st.findCurve(queue.back()));
        queue.pop_back();
        for (int p : {a, b}) {
            if (!p) continue;
            auto& adjacent = incident[st.pointClass.at(p)];
            for (int id : adjacent) if (visited.insert(id).second) queue.push_back(id);
            adjacent.clear();
        }
    }
    return {visited.begin(), visited.end()};
}

// A conic's support along a unit normal. Circular arcs use the same
// supporting circle, with the contact direction checked separately below.
struct ConicSupport {
    double a, b;
    Vec2 axis;
    ConicSupport(const SolverState& st, const SketchCurveEntity& cv)
        : a(st.curveRadius.at(cv.id)), b(a), axis{1, 0} {
        if (cv.type == SketchCurveType::Ellipse) {
            b = st.curveMinorRadius.at(cv.id);
            const double t = st.curveRotationRad.at(cv.id);
            axis = {std::cos(t), std::sin(t)};
        }
    }
    double height(Vec2 n) const {
        return a == b ? a : std::hypot(a * axis.dot(n), b * axis.cross(n));
    }
};

struct TangentContact {
    double gap;
    Vec2 normalA, normalB;
};

// External contact maximizes d.n - hA - hB. For internal contact flip
// the support of the contained curve. At a zero maximum the two supports
// have both the same location and the same tangent (stationary gap).
TangentContact tangentContact(const SolverState& st, const SketchCurveEntity& a,
                              const SketchCurveEntity& b, int branch) {
    const Vec2 d = st.pointPos.at(b.p1) - st.pointPos.at(a.p1);
    const ConicSupport sa(st, a), sb(st, b);
    const double signA = branch == -1 ? -1.0 : 1.0; // A inside B
    const double signB = branch == 1 ? -1.0 : 1.0;  // B inside A
    auto gap = [&](Vec2 n) { return d.dot(n) - signA * sa.height(n) - signB * sb.height(n); };
    Vec2 n = d.normalized();
    if (sa.a != sa.b || sb.a != sb.b) {
        // The center line need not be a common normal of rotated ellipses.
        // Bracket local maxima around the full turn, then refine in angle.
        constexpr int samples = 32;
        constexpr double step = kTwoPi / samples;
        auto unit = [](double t) { return Vec2{std::cos(t), std::sin(t)}; };
        std::array<double, samples> g;
        for (int i = 0; i < samples; ++i) g[i] = gap(unit(i * step));
        double best = gap(n);
        for (int i = 0; i < samples; ++i) {
            if (g[i] < g[(i + samples - 1) % samples] || g[i] < g[(i + 1) % samples]) continue;
            double lo = (i - 1) * step, hi = (i + 1) * step;
            for (int k = 0; k < 52; ++k) {
                const double l = (2 * lo + hi) / 3, r = (lo + 2 * hi) / 3;
                if (gap(unit(l)) < gap(unit(r))) lo = l;
                else hi = r;
            }
            const Vec2 candidate = unit((lo + hi) * 0.5);
            const double value = gap(candidate);
            if (value > best) { best = value; n = candidate; }
        }
    }
    return {gap(n), n * signA, n * -signB};
}

void evaluateBlock(const SolverState& st, const ResidualBlock& block,
                   std::vector<double>& residuals, int* spanChecks = nullptr) {
    residuals.clear();
    auto pushRow = [&](double value) { residuals.push_back(value); };
    if (block.arc) {
        const auto& cv = *block.arc;
        const Vec2 c = st.pointPos.at(cv.p1);
        const double r = st.curveRadius.at(cv.id);
        pushRow((st.pointPos.at(cv.p2) - c).length() - r);
        pushRow((st.pointPos.at(cv.p3) - c).length() - r);
        return;
    }

    auto resolvePoint = [&](int id, bool hintIsPoint) -> const Vec2* {
        if (id <= 0) return nullptr;
        if (hintIsPoint || st.findCurve(id) == nullptr) {
            auto it = st.pointPos.find(id);
            if (it != st.pointPos.end()) return &it->second;
        }
        return nullptr;
    };

    auto resolveCurve = [&](int id, bool hintIsPoint) -> const SketchCurveEntity* {
        if (id <= 0) return nullptr;
        if (!hintIsPoint || !st.pointPos.count(id)) {
            return st.findCurve(id);
        }
        return nullptr;
    };

    // Keep radial and span errors independent. A contact on the missing
    // part of a supporting circle cannot satisfy a finite-arc constraint.
    auto checkArcSpan = [&](const SketchCurveEntity& cv, const Vec2& direction) {
        if (cv.type != SketchCurveType::Arc) return;
        const Vec2 center = st.pointPos.at(cv.p1);
        const Vec2 s = st.pointPos.at(cv.p2) - center, e = st.pointPos.at(cv.p3) - center;
        const double a = std::atan2(s.y, s.x);
        const double sweep = ccwSweepRad(a, std::atan2(e.y, e.x));
        const double angle = wrapTwoPi(std::atan2(direction.y, direction.x) - a);
        const double miss = angle <= sweep ? 0.0 : std::min(angle - sweep, kTwoPi - angle);
        // Lock the scale. Shrinking a trial radius cannot buy a smaller
        // error while keeping the contact outside the allowed interval.
        pushRow(std::max(1.0, st.initCurveRadius.at(cv.id)) * miss);
        if (spanChecks) ++*spanChecks;
    };

    auto pointOnCurveResidual = [&](const Vec2& pt, const SketchCurveEntity& cv) -> double {
        switch (cv.type) {
            case SketchCurveType::LineSegment: {
                const Vec2 p1 = st.pointPos.at(cv.p1);
                const Vec2 p2 = st.pointPos.at(cv.p2);
                const Vec2 d = p2 - p1;
                const double len = d.length();
                return len > 1e-10 ? (pt - p1).cross(d) / len : (pt - p1).length();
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
                const double rho = std::hypot(u / a, v / b);
                // Convert the implicit error to millimetres along the radial ray.
                return rho > 1e-14 ? (rho - 1.0) * (std::hypot(u, v) / rho) : -std::min(a, b);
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

    auto constrainPoint = [&](const Vec2& p, const SketchCurveEntity& cv) {
        pushRow(pointOnCurveResidual(p, cv));
        if (cv.type == SketchCurveType::Arc) checkArcSpan(cv, p - st.pointPos.at(cv.p1));
    };

    // 2. All 19 Geometric Constraints
    if (block.constraint) {
        const auto& c = *block.constraint;
        const Vec2* ptA = resolvePoint(c.entityA, c.entityAIsPoint);
        const Vec2* ptB = resolvePoint(c.entityB, c.entityBIsPoint);
        const SketchCurveEntity* cvA = resolveCurve(c.entityA, c.entityAIsPoint);
        const SketchCurveEntity* cvB = resolveCurve(c.entityB, c.entityBIsPoint);

        auto alignEllipse = [&](double angle) {
            // A sin(angle) residual has a stationary point at a quarter
            // turn and could be satisfied by collapsing the ellipse.
            const double delta0 = st.initCurveRotationRad.at(cvA->id) - angle;
            const double target = angle + std::round(delta0 / kPi) * kPi;
            pushRow((st.curveRotationRad.at(cvA->id) - target) * SolverState::kRotScaleMm);
        };

        switch (c.kind) {
            case SketchConstraintKind::Coincident: {
                if (ptA && ptB) {
                    pushRow(ptA->x - ptB->x);
                    pushRow(ptA->y - ptB->y);
                } else if (ptA && cvB) {
                    constrainPoint(*ptA, *cvB);
                } else if (cvA && ptB) {
                    constrainPoint(*ptB, *cvA);
                } else if (cvA && cvB &&
                           (cvA->type == SketchCurveType::Circle || cvA->type == SketchCurveType::Arc) &&
                           (cvB->type == SketchCurveType::Circle || cvB->type == SketchCurveType::Arc)) {
                    const Vec2 c1 = st.pointPos.at(cvA->p1);
                    const Vec2 c2 = st.pointPos.at(cvB->p1);
                    pushRow(c1.x - c2.x);
                    pushRow(c1.y - c2.y);
                    pushRow(st.curveRadius.at(cvA->id) - st.curveRadius.at(cvB->id));
                }
                break;
            }

            case SketchConstraintKind::PointOnCurve: {
                if (ptA && cvB) {
                    constrainPoint(*ptA, *cvB);
                } else if (cvA && ptB) {
                    constrainPoint(*ptB, *cvA);
                }
                break;
            }

            case SketchConstraintKind::Tangent: {
                if (!cvA || !cvB) break;
                if (cvA->type == SketchCurveType::LineSegment || cvB->type == SketchCurveType::LineSegment) {
                    const auto& line = cvA->type == SketchCurveType::LineSegment ? *cvA : *cvB;
                    const auto& curve = &line == cvA ? *cvB : *cvA;
                    if (!st.curveRadius.count(curve.id)) break;
                    const Vec2 p = st.pointPos.at(line.p1);
                    const Vec2 v = st.pointPos.at(line.p2) - p;
                    const Vec2 u = v.normalized(), n{-u.y, u.x};
                    const Vec2 center = st.pointPos.at(curve.p1);
                    int shared = 0;
                    if (curve.type == SketchCurveType::Arc) {
                        for (int id : {curve.p2, curve.p3}) {
                            if (st.coincident(line.p1, id) || st.coincident(line.p2, id)) {
                                shared = id;
                                break;
                            }
                        }
                    }
                    if (v.lengthSq() < 1e-20) {
                        pushRow(std::numeric_limits<double>::infinity());
                    } else if (shared) {
                        // Orthogonality has full first-order sensitivity at a welded join.
                        pushRow(u.dot(st.pointPos.at(shared) - center));
                    } else {
                        const Vec2 start = st.initPointPos.at(line.p1);
                        const double side = (st.initPointPos.at(line.p2) - start).cross(
                            st.initPointPos.at(curve.p1) - start) < 0 ? -1.0 : 1.0;
                        pushRow(side * (center - p).dot(n) - ConicSupport(st, curve).height(n));
                        checkArcSpan(curve, n * -side);
                    }
                } else if (st.curveRadius.count(cvA->id) && st.curveRadius.count(cvB->id)) {
                    int shared = 0;
                    if (cvA->type == SketchCurveType::Arc && cvB->type == SketchCurveType::Arc) {
                        for (int pa : {cvA->p2, cvA->p3}) {
                            if (st.coincident(pa, cvB->p2) || st.coincident(pa, cvB->p3)) {
                                shared = pa;
                                break;
                            }
                        }
                    }
                    if (shared) {
                        const Vec2 p = st.pointPos.at(shared);
                        const Vec2 a = p - st.pointPos.at(cvA->p1), b = p - st.pointPos.at(cvB->p1);
                        pushRow(a.cross(b) / std::max({1e-9, a.length(), b.length()}));
                    } else {
                        const auto contact = tangentContact(st, *cvA, *cvB, st.tangentBranch.at(c.id));
                        pushRow(contact.gap);
                        checkArcSpan(*cvA, contact.normalA);
                        checkArcSpan(*cvB, contact.normalB);
                    }
                }
                break;
            }

            case SketchConstraintKind::Concentric: {
                if (cvA && cvB && cvA->p1 > 0 && cvB->p1 > 0) {
                    const Vec2 c1 = st.pointPos.at(cvA->p1);
                    const Vec2 c2 = st.pointPos.at(cvB->p1);
                    pushRow(c1.x - c2.x);
                    pushRow(c1.y - c2.y);
                }
                break;
            }

            case SketchConstraintKind::Parallel: {
                if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                    const Vec2 dA = st.pointPos.at(cvA->p2) - st.pointPos.at(cvA->p1);
                    const Vec2 dB = st.pointPos.at(cvB->p2) - st.pointPos.at(cvB->p1);
                    const double lenB = std::max(1e-9, dB.length());
                    pushRow(dA.cross(dB) / lenB);
                }
                break;
            }

            case SketchConstraintKind::Perpendicular: {
                if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                    const Vec2 dA = st.pointPos.at(cvA->p2) - st.pointPos.at(cvA->p1);
                    const Vec2 dB = st.pointPos.at(cvB->p2) - st.pointPos.at(cvB->p1);
                    const double lenB = std::max(1e-9, dB.length());
                    pushRow(dA.dot(dB) / lenB);
                }
                break;
            }

            case SketchConstraintKind::Horizontal: {
                if (cvA && cvA->type == SketchCurveType::LineSegment) {
                    pushRow(st.pointPos.at(cvA->p2).y - st.pointPos.at(cvA->p1).y);
                } else if (ptA && ptB) {
                    pushRow(ptB->y - ptA->y);
                } else if (cvA && cvA->type == SketchCurveType::Ellipse) {
                    alignEllipse(0.0);
                }
                break;
            }

            case SketchConstraintKind::Vertical: {
                if (cvA && cvA->type == SketchCurveType::LineSegment) {
                    pushRow(st.pointPos.at(cvA->p2).x - st.pointPos.at(cvA->p1).x);
                } else if (ptA && ptB) {
                    pushRow(ptB->x - ptA->x);
                } else if (cvA && cvA->type == SketchCurveType::Ellipse) {
                    alignEllipse(0.5 * kPi);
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
                    pushRow(dA.cross(dB) / lenA);
                    const bool sharesEndpoint =
                        st.coincident(cvA->p1, cvB->p1) ||
                        st.coincident(cvA->p1, cvB->p2) ||
                        st.coincident(cvA->p2, cvB->p1) ||
                        st.coincident(cvA->p2, cvB->p2);
                    if (!sharesEndpoint) {
                        const Vec2 midB = (b1 + b2) * 0.5;
                        pushRow((midB - a1).dot(nA));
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
                        pushRow(midPt->x - m.x);
                        pushRow(midPt->y - m.y);
                    } else if (segCv->type == SketchCurveType::Arc) {
                        const Vec2 ctr = st.pointPos.at(segCv->p1);
                        const Vec2 s = st.pointPos.at(segCv->p2);
                        const Vec2 e = st.pointPos.at(segCv->p3);
                        const double r = std::max(1e-7, st.curveRadius.at(segCv->id));
                        const double aS = std::atan2(s.y - ctr.y, s.x - ctr.x);
                        const double aE = std::atan2(e.y - ctr.y, e.x - ctr.x);
                        const double aMid = aS + 0.5 * ccwSweepRad(aS, aE);
                        const Vec2 m = ctr + Vec2{r * std::cos(aMid), r * std::sin(aMid)};
                        pushRow(midPt->x - m.x);
                        pushRow(midPt->y - m.y);
                    }
                }
                break;
            }

            case SketchConstraintKind::EqualLength: {
                if (cvA && cvB) {
                    pushRow(computeCurveLengthInState(*cvA, st) - computeCurveLengthInState(*cvB, st));
                }
                break;
            }

            case SketchConstraintKind::EqualRadius: {
                if (cvA && cvB && st.curveRadius.count(cvA->id) && st.curveRadius.count(cvB->id)) {
                    pushRow(st.curveRadius.at(cvA->id) - st.curveRadius.at(cvB->id));
                    if (cvA->type == SketchCurveType::Ellipse && cvB->type == SketchCurveType::Ellipse)
                        pushRow(st.curveMinorRadius.at(cvA->id) - st.curveMinorRadius.at(cvB->id));
                }
                break;
            }

            case SketchConstraintKind::Symmetric: {
                const SketchCurveEntity* axisCv = st.findCurve(c.entityC);
                const Vec2* symCenterPt = (axisCv == nullptr) ? resolvePoint(c.entityC, true) : nullptr;

                auto pushPointReflection = [&](const Vec2& p1, const Vec2& p2, const Vec2& m1, const Vec2& u, const Vec2& n) {
                    pushRow(((p1 + p2) * 0.5 - m1).dot(n));
                    pushRow((p2 - p1).dot(u));
                };

                if (axisCv && axisCv->type == SketchCurveType::LineSegment) {
                    const Vec2 m1 = st.pointPos.at(axisCv->p1);
                    const Vec2 m2 = st.pointPos.at(axisCv->p2);
                    if ((m2 - m1).lengthSq() < 1e-20) {
                        pushRow(std::numeric_limits<double>::infinity());
                        break;
                    }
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
                                pushPointReflection(st.pointPos.at(cvA->p1), st.pointPos.at(cvB->p1), m1, u, n);
                                pushPointReflection(st.pointPos.at(cvA->p2), st.pointPos.at(cvB->p2), m1, u, n);
                            } else {
                                pushPointReflection(st.pointPos.at(cvA->p1), st.pointPos.at(cvB->p2), m1, u, n);
                                pushPointReflection(st.pointPos.at(cvA->p2), st.pointPos.at(cvB->p1), m1, u, n);
                            }
                        } else if (cvA->type == SketchCurveType::Ellipse && cvB->type == SketchCurveType::Ellipse) {
                            pushPointReflection(st.pointPos.at(cvA->p1), st.pointPos.at(cvB->p1), m1, u, n);
                            pushRow(st.curveRadius.at(cvA->id) - st.curveRadius.at(cvB->id));
                            pushRow(st.curveMinorRadius.at(cvA->id) - st.curveMinorRadius.at(cvB->id));
                            // Ellipse axes are undirected, so headings are equivalent modulo pi.
                            const double delta = st.curveRotationRad.at(cvA->id) + st.curveRotationRad.at(cvB->id)
                                               - 2 * std::atan2(u.y, u.x);
                            const Vec2 initial = st.initPointPos.at(axisCv->p2) - st.initPointPos.at(axisCv->p1);
                            const double delta0 = st.initCurveRotationRad.at(cvA->id) + st.initCurveRotationRad.at(cvB->id)
                                                - 2 * std::atan2(initial.y, initial.x);
                            const double branch = std::round(delta0 / kPi) * kPi;
                            pushRow(SolverState::kRotScaleMm * wrapSignedPi(delta - branch));
                        } else if ((cvA->type == SketchCurveType::Circle || cvA->type == SketchCurveType::Arc) &&
                                   (cvB->type == SketchCurveType::Circle || cvB->type == SketchCurveType::Arc)) {
                            pushPointReflection(st.pointPos.at(cvA->p1), st.pointPos.at(cvB->p1), m1, u, n);
                            pushRow(st.curveRadius.at(cvA->id) - st.curveRadius.at(cvB->id));
                            if (cvA->type == SketchCurveType::Arc && cvB->type == SketchCurveType::Arc) {
                                // Reflection reverses CCW/CW, so p2 reflects to p3 and p3 reflects to p2
                                pushPointReflection(st.pointPos.at(cvA->p2), st.pointPos.at(cvB->p3), m1, u, n);
                                pushPointReflection(st.pointPos.at(cvA->p3), st.pointPos.at(cvB->p2), m1, u, n);
                            }
                        }
                    }
                } else if (symCenterPt && ptA && ptB) {
                    pushRow(0.5 * (ptA->x + ptB->x) - symCenterPt->x);
                    pushRow(0.5 * (ptA->y + ptB->y) - symCenterPt->y);
                }
                break;
            }

            case SketchConstraintKind::Fixed: {
                auto fixPointId = [&](int pid) {
                    if (st.varPointX.count(pid)) {
                        const Vec2 cur = st.pointPos.at(pid);
                        const Vec2 init = st.initPointPos.at(pid);
                        pushRow(cur.x - init.x);
                        pushRow(cur.y - init.y);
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
                            pushRow(st.curveRadius.at(cvA->id) - st.initCurveRadius.at(cvA->id));
                            break;
                        case SketchCurveType::Arc:
                            fixPointId(cvA->p1);
                            fixPointId(cvA->p2);
                            fixPointId(cvA->p3);
                            break;
                        case SketchCurveType::Ellipse:
                            fixPointId(cvA->p1);
                            pushRow(st.curveRadius.at(cvA->id) - st.initCurveRadius.at(cvA->id));
                            pushRow(st.curveMinorRadius.at(cvA->id) - st.initCurveMinorRadius.at(cvA->id));
                            pushRow((st.curveRotationRad.at(cvA->id) - st.initCurveRotationRad.at(cvA->id)) * SolverState::kRotScaleMm);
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
                    pushRow(len * delta);
                } else if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                    const Vec2 dA = st.pointPos.at(cvA->p2) - st.pointPos.at(cvA->p1);
                    const Vec2 dB = st.pointPos.at(cvB->p2) - st.pointPos.at(cvB->p1);
                    const double dirSign = st.constraintAngleBranch.count(c.id) ? st.constraintAngleBranch.at(c.id) : 1.0;
                    const Vec2 vB = dB * dirSign;
                    const double curAngle = std::atan2(dA.cross(vB), dA.dot(vB));
                    const double scale = std::max(10.0, 0.5 * (dA.length() + dB.length()));
                    pushRow(scale * wrapSignedPi(curAngle - targetRad));
                }
                break;
            }

            case SketchConstraintKind::ConstantLength: {
                if (ptA && ptB) {
                    pushRow((*ptB - *ptA).length() - c.auxValue);
                } else if (cvA) {
                    pushRow(computeCurveLengthInState(*cvA, st) - c.auxValue);
                }
                break;
            }

            case SketchConstraintKind::Slope: {
                if (cvA && cvA->type == SketchCurveType::LineSegment) {
                    const Vec2 d = st.pointPos.at(cvA->p2) - st.pointPos.at(cvA->p1);
                    const double m = c.auxValue;
                    const double norm = std::hypot(1.0, m);
                    pushRow(d.y / norm - (m / norm) * d.x);
                } else if (cvA && cvA->type == SketchCurveType::Ellipse) {
                    alignEllipse(std::atan(c.auxValue));
                }
                break;
            }

            case SketchConstraintKind::Uniform: {
                if (cvA && cvA->type == SketchCurveType::Spline && cvA->splinePoints.size() >= 3) {
                    for (std::size_t i = 1; i + 1 < cvA->splinePoints.size(); ++i) {
                        const Vec2 pPrev = st.pointPos.at(cvA->splinePoints[i - 1]);
                        const Vec2 pCur = st.pointPos.at(cvA->splinePoints[i]);
                        const Vec2 pNext = st.pointPos.at(cvA->splinePoints[i + 1]);
                        pushRow((pNext - pCur).length() - (pCur - pPrev).length());
                    }
                } else if (cvA && cvA->type == SketchCurveType::Ellipse && !cvB) {
                    const double ratio = (c.auxValue > 1e-9) ? c.auxValue : 1.0;
                    pushRow(st.curveRadius.at(cvA->id) - ratio * st.curveMinorRadius.at(cvA->id));
                } else if (cvA && cvB) {
                    const double ratio = (c.auxValue > 1e-9) ? c.auxValue : 1.0;
                    pushRow(computeCurveLengthInState(*cvA, st) - ratio * computeCurveLengthInState(*cvB, st));
                }
                break;
            }

            case SketchConstraintKind::NonUniform: {
                if (cvA && cvA->type == SketchCurveType::Spline && cvA->splinePoints.size() >= 3 && c.auxValue > 1e-9) {
                    for (std::size_t i = 1; i + 1 < cvA->splinePoints.size(); ++i) {
                        const Vec2 pPrev = st.pointPos.at(cvA->splinePoints[i - 1]);
                        const Vec2 pCur = st.pointPos.at(cvA->splinePoints[i]);
                        const Vec2 pNext = st.pointPos.at(cvA->splinePoints[i + 1]);
                        pushRow((pNext - pCur).length() - c.auxValue * (pCur - pPrev).length());
                    }
                } else if (cvA && cvA->type == SketchCurveType::Ellipse && c.auxValue > 1e-9) {
                    pushRow(st.curveRadius.at(cvA->id) - c.auxValue * st.curveMinorRadius.at(cvA->id));
                } else if (cvA && cvB && c.auxValue > 1e-9) {
                    pushRow(computeCurveLengthInState(*cvA, st) - c.auxValue * computeCurveLengthInState(*cvB, st));
                }
                break;
            }
        }
    }

    if (!block.dimension) return;
    // 3. Non-reference driving dimensions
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

    {
        const auto& d = *block.dimension;
        const Vec2* ptA = resolvePoint(d.entityA, d.entityAIsPoint);
        const Vec2* ptB = resolvePoint(d.entityB, d.entityBIsPoint);
        const SketchCurveEntity* cvA = resolveCurve(d.entityA, d.entityAIsPoint);
        const SketchCurveEntity* cvB = resolveCurve(d.entityB, d.entityBIsPoint);
        const double sgn = st.dimSign.count(d.id) ? st.dimSign.at(d.id) : 1.0;

        switch (d.kind) {
            case SketchDimensionKind::HorizontalDistance: {
                if (cvA && d.entityB == 0 && cvA->type == SketchCurveType::LineSegment) {
                    const double dx = st.pointPos.at(cvA->p2).x - st.pointPos.at(cvA->p1).x;
                    pushRow(sgn * dx - d.value);
                } else {
                    const auto aPos = entityAnchorPos(d.entityA, d.entityAIsPoint);
                    const auto bPos = entityAnchorPos(d.entityB, d.entityBIsPoint);
                    if (aPos && bPos) {
                        pushRow(sgn * (bPos->x - aPos->x) - d.value);
                    }
                }
                break;
            }

            case SketchDimensionKind::VerticalDistance: {
                if (cvA && d.entityB == 0 && cvA->type == SketchCurveType::LineSegment) {
                    const double dy = st.pointPos.at(cvA->p2).y - st.pointPos.at(cvA->p1).y;
                    pushRow(sgn * dy - d.value);
                } else {
                    const auto aPos = entityAnchorPos(d.entityA, d.entityAIsPoint);
                    const auto bPos = entityAnchorPos(d.entityB, d.entityBIsPoint);
                    if (aPos && bPos) {
                        pushRow(sgn * (bPos->y - aPos->y) - d.value);
                    }
                }
                break;
            }

            case SketchDimensionKind::LinearParallel: {
                if (cvA && d.entityB == 0) {
                    pushRow(computeCurveLengthInState(*cvA, st) - d.value);
                } else if (ptA && ptB) {
                    pushRow((*ptB - *ptA).length() - d.value);
                } else if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                    const Vec2 a1 = st.pointPos.at(cvA->p1);
                    const Vec2 a2 = st.pointPos.at(cvA->p2);
                    const Vec2 midB = (st.pointPos.at(cvB->p1) + st.pointPos.at(cvB->p2)) * 0.5;
                    const Vec2 uA = (a2 - a1).normalized();
                    const Vec2 nA{-uA.y, uA.x};
                    pushRow(sgn * (midB - a1).dot(nA) - d.value);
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
                        pushRow(sgn * (*p - l1).dot(n) - d.value);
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
                    pushRow(sgn * (*p - l1).dot(n) - d.value);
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
                    pushRow(scale * wrapSignedPi(ang - targetRad));
                } else if (cvA && d.entityB == 0 && cvA->type == SketchCurveType::Arc) {
                    const Vec2 ctr = st.pointPos.at(cvA->p1);
                    const Vec2 s = st.pointPos.at(cvA->p2);
                    const Vec2 e = st.pointPos.at(cvA->p3);
                    const double sweep = ccwSweepRad(std::atan2(s.y - ctr.y, s.x - ctr.x), std::atan2(e.y - ctr.y, e.x - ctr.x));
                    const double scale = std::max(10.0, st.curveRadius.at(cvA->id));
                    pushRow(scale * (sweep - targetRad));
                } else if (cvA && d.entityB == 0 && cvA->type == SketchCurveType::LineSegment) {
                    const Vec2 dir = st.pointPos.at(cvA->p2) - st.pointPos.at(cvA->p1);
                    const double ang = std::atan2(dir.y, dir.x);
                    const double scale = std::max(10.0, dir.length());
                    pushRow(scale * wrapSignedPi(ang - targetRad));
                }
                break;
            }

            case SketchDimensionKind::Radius: {
                if (cvA && st.curveRadius.count(cvA->id)) {
                    pushRow(st.curveRadius.at(cvA->id) - d.value);
                }
                break;
            }

            case SketchDimensionKind::Diameter: {
                if (cvA && st.curveRadius.count(cvA->id)) {
                    pushRow(2.0 * st.curveRadius.at(cvA->id) - d.value);
                }
                break;
            }

            case SketchDimensionKind::Perimeter: {
                double perim = 0.0;
                const auto itChain = st.perimeterCurveIds.find(d.id);
                if (itChain != st.perimeterCurveIds.end()) {
                    for (int cid : itChain->second) {
                        if (const SketchCurveEntity* pcv = st.findCurve(cid)) {
                            perim += computeCurveLengthInState(*pcv, st);
                        }
                    }
                }
                pushRow(perim - d.value);
                break;
            }
        }
    }
}

// Coordinates and radii live in the state maps. A perturbation writes one
// scalar, without copying a sketch or unpacking the other components.
struct SolverVariable {
    double* value = nullptr;
    double scale = 1.0;
    bool radius = false;
    void set(double x) const { *value = x / scale; }
};

struct SolverComponent {
    std::vector<ResidualBlock> blocks;
    std::vector<int> variables; // local -> global
    int rows = 0;
    std::vector<std::pair<int, int>> ellipseAxes;
};

std::vector<SolverComponent> buildComponents(const Sketch& sketch, const SolverState& st, int count) {
    DisjointSets graph(count);
    std::vector<ResidualBlock> blocks;
    std::vector<double> values;
    auto add = [&](ResidualBlock block) {
        evaluateBlock(st, block, values, &block.spanChecks);
        if (values.empty()) return;
        block.rows = static_cast<int>(values.size());
        auto& cols = block.columns;
        auto include = [&](const auto& map, int id) {
            auto it = map.find(id);
            if (it != map.end()) cols.push_back(it->second);
        };
        const auto* c = block.constraint;
        const auto* d = block.dimension;
        const bool xOnly = (c && c->kind == SketchConstraintKind::Vertical) ||
                           (d && d->kind == SketchDimensionKind::HorizontalDistance);
        const bool yOnly = (c && c->kind == SketchConstraintKind::Horizontal) ||
                           (d && d->kind == SketchDimensionKind::VerticalDistance);
        auto point = [&](int id) {
            if (!yOnly) include(st.varPointX, id);
            if (!xOnly) include(st.varPointY, id);
        };
        auto entity = [&](int id) {
            if (!id) return;
            const auto* cv = st.findCurve(id);
            if (!cv) { point(id); return; }
            if ((c && c->kind == SketchConstraintKind::EqualRadius) ||
                (d && (d->kind == SketchDimensionKind::Radius || d->kind == SketchDimensionKind::Diameter))) {
                include(st.varRadius, id);
                include(st.varMinorRadius, id);
                return;
            }
            if ((c && c->kind == SketchConstraintKind::Concentric) ||
                (d && (xOnly || yOnly) && cv->type != SketchCurveType::LineSegment)) {
                point(cv->p1);
                return;
            }
            if (c && cv->type == SketchCurveType::Ellipse && (xOnly || yOnly || c->kind == SketchConstraintKind::Slope)) {
                include(st.varRotation, id);
                return;
            }
            point(cv->p1);
            point(cv->p2);
            point(cv->p3);
            for (int pid : cv->splinePoints) point(pid);
            include(st.varRadius, id);
            include(st.varMinorRadius, id);
            include(st.varRotation, id);
        };
        std::unordered_map<int, std::vector<const SketchCurveEntity*>> terms;
        if (block.arc) entity(block.arc->id);
        if (c) {
            entity(c->entityA);
            entity(c->entityB);
            if (c->kind == SketchConstraintKind::Symmetric) entity(c->entityC);
        }
        if (d) {
            if (d->kind == SketchDimensionKind::Perimeter) {
                for (int id : st.perimeterCurveIds.at(d->id)) {
                    const auto* curve = st.findCurve(id);
                    const size_t first = cols.size();
                    entity(id);
                    for (size_t k = first; k < cols.size(); ++k) {
                        auto& list = terms[cols[k]];
                        if (list.empty() || list.back() != curve) list.push_back(curve);
                    }
                }
            } else {
                entity(d->entityA);
                entity(d->entityB);
            }
        }
        std::sort(cols.begin(), cols.end());
        cols.erase(std::unique(cols.begin(), cols.end()), cols.end());
        for (int col : cols) {
            graph.join(cols.front(), col);
            if (!terms.empty()) block.perimeterTerms.push_back(std::move(terms.at(col)));
        }
        blocks.push_back(std::move(block));
    };
    for (const auto& cv : sketch.curves())
        if (cv.type == SketchCurveType::Arc) add({&cv});
    for (const auto& c : sketch.constraints()) add({nullptr, &c});
    for (const auto& d : sketch.dimensions())
        if (!d.referenceOnly) add({nullptr, nullptr, &d});

    // Fixed-only equations still participate in conflict reporting. Unreferenced
    // variables have no component and contribute one free DOF each.
    std::vector<SolverComponent> components;
    std::vector<int> byRoot(count, -1), local(count, -1);
    for (auto& block : blocks) {
        int index = -1;
        if (!block.columns.empty()) {
            int& slot = byRoot[graph.root(block.columns.front())];
            if (slot < 0) slot = static_cast<int>(components.size());
            index = slot;
        }
        if (index < 0 || index == static_cast<int>(components.size())) components.emplace_back();
        auto& part = index < 0 ? components.back() : components[index];
        for (int& col : block.columns) {
            if (local[col] < 0) {
                local[col] = static_cast<int>(part.variables.size());
                part.variables.push_back(col);
            }
            col = local[col];
        }
        block.offset = part.rows;
        part.rows += block.rows;
        part.blocks.push_back(std::move(block));
    }
    for (const auto& curve : sketch.curves()) {
        if (curve.type != SketchCurveType::Ellipse) continue;
        const int a = st.varRadius.at(curve.id), b = st.varMinorRadius.at(curve.id);
        if (local[a] >= 0 && local[b] >= 0)
            components[byRoot[graph.root(a)]].ellipseAxes.emplace_back(local[a], local[b]);
    }
    return components;
}

using SparseJacobian = Eigen::SparseMatrix<double>;

// Numerical rank uses the undamped Jacobian. For selection queries solve
// R11 * x = -R12.col(j) one free direction at a time, without a dense kernel.
int sparseRank(const SparseJacobian& jac, const std::vector<int>& variables, std::vector<bool>* free) {
    double maxNorm = 0;
    for (int j = 0; j < jac.cols(); ++j) maxNorm = std::max(maxNorm, jac.col(j).norm());
    if (!std::isfinite(maxNorm)) return -1;
    if (maxNorm <= 1e-9) return 0;
    Eigen::SparseQR<SparseJacobian, Eigen::COLAMDOrdering<int>> qr;
    qr.setPivotThreshold(maxNorm * 1e-6);
    if (!free && jac.rows() < jac.cols()) {
        // Every row of the transposed input needs a structural entry.
        SparseJacobian transposed = jac.transpose();
        for (int j = 0; j < jac.cols(); ++j)
            if (jac.outerIndexPtr()[j] == jac.outerIndexPtr()[j + 1]) transposed.coeffRef(j, 0) = 0.0;
        transposed.makeCompressed();
        qr.compute(transposed);
    } else qr.compute(jac);
    if (qr.info() != Eigen::Success) return -1;
    const int rank = static_cast<int>(qr.rank());
    if (free && rank > 0) {
        const auto& order = qr.colsPermutation().indices();
        for (int i = 0; i < rank; ++i) (*free)[variables[order(i)]] = false;
        for (int j = rank; j < jac.cols(); ++j) {
            Eigen::VectorXd rhs = Eigen::VectorXd::Zero(rank);
            for (SparseJacobian::InnerIterator it(qr.matrixR(), j); it; ++it)
                if (it.row() < rank) rhs(it.row()) = -it.value();
            qr.matrixR().topLeftCorner(rank, rank).triangularView<Eigen::Upper>().solveInPlace(rhs);
            if (!rhs.allFinite()) return -1;
            const double tol = 1e-7 * std::hypot(1.0, rhs.norm());
            for (int i = 0; i < rank; ++i)
                if (std::abs(rhs(i)) > tol) (*free)[variables[order(i)]] = true;
        }
    }
    return rank;
}

// Constant one-row derivatives avoid subtracting close, translated
// coordinates and skip both perturbations on common drafting constraints.
std::optional<double> linearDerivative(const SolverState& st, const ResidualBlock& block, int global) {
    auto coefficient = [global](const auto& map, int id) -> double {
        auto it = map.find(id);
        return it != map.end() && it->second == global ? 1.0 : 0.0;
    };
    if (const auto* d = block.dimension) {
        if (d->kind == SketchDimensionKind::Radius || d->kind == SketchDimensionKind::Diameter)
            return coefficient(st.varRadius, d->entityA) * (d->kind == SketchDimensionKind::Diameter ? 2 : 1);
    }
    const auto* c = block.constraint;
    if (!c) return {};
    if (c->kind == SketchConstraintKind::EqualRadius && block.rows == 1)
        return coefficient(st.varRadius, c->entityA) - coefficient(st.varRadius, c->entityB);
    if (c->kind != SketchConstraintKind::Horizontal && c->kind != SketchConstraintKind::Vertical) return {};
    const auto* curve = st.findCurve(c->entityA);
    if (curve && curve->type == SketchCurveType::Ellipse) return coefficient(st.varRotation, curve->id);
    const auto& axis = c->kind == SketchConstraintKind::Horizontal ? st.varPointY : st.varPointX;
    return coefficient(axis, curve ? curve->p2 : c->entityB) - coefficient(axis, curve ? curve->p1 : c->entityA);
}

struct SolverDiagnostics {
    int rank = 0;
    int equations = 0;
    std::set<int> constraints, dimensions;
};

bool solveComponent(const SolverComponent& part, const SolverState& st,
                    const std::vector<SolverVariable>& variables, const std::vector<double>& initial,
                    SketchSolveReport& report, SolverDiagnostics& diagnostics, std::vector<bool>* free) {
    const int n = static_cast<int>(part.variables.size());
    const int m = part.rows;
    const bool sparse = n > 48;
    // For wide systems (notably a single driving perimeter), forming J'J
    // would turn one long row into a dense n-by-n clique. Solve the equivalent
    // damped system in residual space: dx = -D^-1 J' (I + J D^-1 J')^-1 r.
    const bool dual = sparse && m < n && (m < n / 2 ||
        std::any_of(part.blocks.begin(), part.blocks.end(), [](const auto& b) { return !b.perimeterTerms.empty(); }));
    auto var = [&](int j) -> const SolverVariable& { return variables[part.variables[j]]; };
    Eigen::VectorXd x(n), r(m);
    for (int j = 0; j < n; ++j) x(j) = initial[part.variables[j]];
    auto unpack = [&](const Eigen::VectorXd& v) {
        for (int j = 0; j < n; ++j) var(j).set(v(j));
    };
    std::vector<double> plus, minus;
    auto evaluate = [&](const Eigen::VectorXd& v, Eigen::VectorXd& result) {
        if (!v.allFinite()) return false;
        unpack(v);
        for (const auto& block : part.blocks) {
            evaluateBlock(st, block, plus);
            if (static_cast<int>(plus.size()) != block.rows) return false;
            std::copy(plus.begin(), plus.end(), result.data() + block.offset);
        }
        return result.allFinite() && std::isfinite(result.squaredNorm());
    };
    if (!evaluate(x, r)) return false;

    Eigen::MatrixXd denseJ;
    SparseJacobian sparseJ;
    std::vector<Eigen::Triplet<double>> entries;
    if (sparse) sparseJ.resize(m, n);
    else denseJ.setZero(m, n);
    auto jacobian = [&]() {
        entries.clear();
        for (const auto& block : part.blocks) {
            for (size_t index = 0; index < block.columns.size(); ++index) {
                const int j = block.columns[index];
                if (auto value = linearDerivative(st, block, part.variables[j])) {
                    if (sparse) entries.emplace_back(block.offset, j, *value);
                    else denseJ(block.offset, j) = *value;
                    continue;
                }
                const auto& v = var(j);
                // Avoid perturbations of many millimetres far from the origin.
                const double h = std::max(1e-6, 32 * std::numeric_limits<double>::epsilon() * std::abs(x(j)));
                const double hi = x(j) + h, lo = v.radius ? std::max(x(j) * 0.5, x(j) - h) : x(j) - h;
                auto sample = [&](double value, std::vector<double>& result) {
                    v.set(value);
                    if (block.perimeterTerms.empty()) {
                        evaluateBlock(st, block, result);
                    } else {
                        double length = 0;
                        for (const auto* cv : block.perimeterTerms[index])
                            length += computeCurveLengthInState(*cv, st);
                        result.assign(1, length);
                    }
                };
                sample(hi, plus);
                sample(lo, minus);
                v.set(x(j));
                if (static_cast<int>(plus.size()) != block.rows || minus.size() != plus.size()) return false;
                for (int k = 0; k < block.rows; ++k) {
                    const int row = block.offset + k;
                    double derivative = (plus[k] - minus[k]) / (hi - lo);
                    // At a distance cusp (e.g. coincident points with nonzero
                    // target length), a symmetric difference can be exactly zero.
                    if (block.perimeterTerms.empty() && derivative == 0 && std::abs(r(row)) > 1e-7 &&
                        std::abs(plus[k] - r(row)) > 0.1 * h)
                        derivative = (plus[k] - r(row)) / (hi - x(j));
                    if (!std::isfinite(derivative)) return false;
                    // A contact may slide into the allowed sweep from its
                    // endpoint. An inactive inequality does not consume a DOF.
                    if (k >= block.rows - block.spanChecks && r(row) <= 1e-7) derivative = 0;
                    if (sparse) {
                        // Preserve one structural entry on flat rows for SparseQR.
                        if (derivative != 0.0 || j == block.columns.front())
                            entries.emplace_back(row, j, derivative);
                    } else denseJ(row, j) = derivative;
                }
            }
        }
        if (sparse) sparseJ.setFromTriplets(entries.begin(), entries.end());
        return true;
    };

    double lambda = 1e-6;
    bool currentJacobian = false;
    for (int iter = 0; n && iter < 80 && r.lpNorm<Eigen::Infinity>() >= 1e-7; ++iter) {
        if (!jacobian()) return false;
        currentJacobian = true;
        Eigen::VectorXd rhs;
        Eigen::MatrixXd denseNormal;
        SparseJacobian sparseNormal;
        if (sparse) {
            if (!dual) {
                sparseNormal = sparseJ.transpose() * sparseJ;
                if (!sparseNormal.coeffs().allFinite()) return false;
            }
            rhs = -(sparseJ.transpose() * r);
        } else {
            denseNormal = denseJ.transpose() * denseJ;
            rhs = -(denseJ.transpose() * r);
            if (!denseNormal.allFinite()) return false;
        }
        if (!rhs.allFinite()) return false;
        if (rhs.lpNorm<Eigen::Infinity>() < 1e-13) break;
        report.iterations = std::max(report.iterations, iter + 1);
        Eigen::SimplicialLDLT<SparseJacobian> ldlt;
        bool accepted = false;
        for (int retry = 0; retry < 10; ++retry) {
            Eigen::VectorXd step;
            if (sparse) {
                SparseJacobian lhs;
                Eigen::VectorXd inverseD;
                if (dual) {
                    inverseD.resize(n);
                    for (int j = 0; j < n; ++j)
                        inverseD(j) = 1.0 / (lambda * std::max(1.0, sparseJ.col(j).squaredNorm()) + 1e-12);
                    lhs = (sparseJ * inverseD.asDiagonal()) * sparseJ.transpose();
                    for (int i = 0; i < m; ++i) lhs.coeffRef(i, i) += 1.0;
                } else {
                    lhs = sparseNormal;
                    for (int j = 0; j < n; ++j)
                        lhs.coeffRef(j, j) += lambda * std::max(1.0, sparseNormal.coeff(j, j)) + 1e-12;
                }
                lhs.makeCompressed();
                if (!lhs.coeffs().allFinite()) return false;
                if (retry == 0) ldlt.analyzePattern(lhs);
                ldlt.factorize(lhs);
                if (ldlt.info() != Eigen::Success) {
                    lambda = std::min(1e9, lambda * 8);
                    continue;
                }
                if (dual) {
                    const Eigen::VectorXd y = ldlt.solve(r);
                    step = -(inverseD.asDiagonal() * (sparseJ.transpose() * y));
                } else step = ldlt.solve(rhs);
            } else {
                Eigen::MatrixXd lhs = denseNormal;
                lhs.diagonal().array() += lambda * denseNormal.diagonal().array().max(1.0) + 1e-12;
                if (!lhs.allFinite()) return false;
                step = lhs.colPivHouseholderQr().solve(rhs);
            }
            const double length = step.norm();
            if (!std::isfinite(length)) return false;
            if (length > 250.0) step *= 250.0 / length;
            Eigen::VectorXd trial = x + step, residual(m);
            for (int j = 0; j < n; ++j)
                if (var(j).radius) trial(j) = std::max(1e-7, trial(j));
            // Project onto the admissible semi-axis order without swapping
            // the meaning of a driving major-radius dimension or rotating it.
            for (const auto& [a, b] : part.ellipseAxes) {
                if (trial(b) > trial(a)) trial(a) = trial(b) = 0.5 * trial(a) + 0.5 * trial(b);
            }
            if (!evaluate(trial, residual)) return false;
            if (residual.squaredNorm() < r.squaredNorm()) {
                x.swap(trial);
                r.swap(residual);
                lambda = std::max(1e-11, lambda * 0.3);
                currentJacobian = false;
                accepted = true;
                break;
            }
            lambda = std::min(1e9, lambda * 8.0);
        }
        if (!accepted) {
            unpack(x);
            break;
        }
    }

    int rank = 0;
    if (n) {
        if (!currentJacobian && !jacobian()) return false;
        if (sparse) {
            rank = sparseRank(sparseJ, part.variables, free);
            if (rank < 0) return false;
        } else {
            Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(denseJ);
            qr.setThreshold(1e-6);
            if (qr.maxPivot() > 1e-9) rank = static_cast<int>(qr.rank());
            if (free && rank > 0) {
                Eigen::FullPivLU<Eigen::MatrixXd> lu(denseJ);
                lu.setThreshold(1e-6);
                Eigen::MatrixXd kernel = lu.kernel();
                if (lu.dimensionOfKernel()) kernel.colwise().normalize();
                for (int j = 0; j < n; ++j)
                    (*free)[part.variables[j]] = kernel.row(j).norm() > 1e-7;
            }
        }
    }
    diagnostics.rank += rank;
    const double worst = r.lpNorm<Eigen::Infinity>();
    report.maxResidual = std::max(report.maxResidual, worst);
    for (const auto& block : part.blocks) {
        diagnostics.equations += block.rows - block.spanChecks;
        if (worst <= 1e-4 || r.segment(block.offset, block.rows).lpNorm<Eigen::Infinity>() <
                             std::max(1e-4, worst * 0.1)) continue;
        if (block.constraint) diagnostics.constraints.insert(block.constraint->id);
        if (block.dimension) diagnostics.dimensions.insert(block.dimension->id);
    }
    return true;
}

double measureDimensionValue(const SketchDimension& d, const SolverState& st) {
    auto resolvePoint = [&](int id, bool hintIsPoint) -> const Vec2* {
        if (id <= 0) return nullptr;
        if (hintIsPoint || st.findCurve(id) == nullptr) {
            auto it = st.pointPos.find(id);
            if (it != st.pointPos.end()) return &it->second;
        }
        return nullptr;
    };
    auto resolveCurve = [&](int id, bool hintIsPoint) -> const SketchCurveEntity* {
        if (id <= 0) return nullptr;
        if (!hintIsPoint || !st.pointPos.count(id)) {
            return st.findCurve(id);
        }
        return nullptr;
    };
    const Vec2* ptA = resolvePoint(d.entityA, d.entityAIsPoint);
    const Vec2* ptB = resolvePoint(d.entityB, d.entityBIsPoint);
    const SketchCurveEntity* cvA = resolveCurve(d.entityA, d.entityAIsPoint);
    const SketchCurveEntity* cvB = resolveCurve(d.entityB, d.entityBIsPoint);

    auto anchor = [&](const Vec2* p, const SketchCurveEntity* cv) -> std::optional<Vec2> {
        if (p) return *p;
        if (!cv || !st.pointPos.count(cv->p1)) return std::nullopt;
        if (cv->type == SketchCurveType::LineSegment)
            return (st.pointPos.at(cv->p1) + st.pointPos.at(cv->p2)) * 0.5;
        return st.pointPos.at(cv->p1);
    };
    switch (d.kind) {
        case SketchDimensionKind::HorizontalDistance:
        case SketchDimensionKind::VerticalDistance: {
            Vec2 delta;
            if (cvA && d.entityB == 0 && cvA->type == SketchCurveType::LineSegment) {
                delta = st.pointPos.at(cvA->p2) - st.pointPos.at(cvA->p1);
            } else {
                const auto a = anchor(ptA, cvA), b = anchor(ptB, cvB);
                if (!a || !b) break;
                delta = *b - *a;
            }
            return std::abs(d.kind == SketchDimensionKind::HorizontalDistance ? delta.x : delta.y);
        }
        case SketchDimensionKind::LinearParallel:
            if (cvA && d.entityB == 0) return computeCurveLengthInState(*cvA, st);
            if (ptA && ptB) return (*ptB - *ptA).length();
            if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                const Vec2 a1 = st.pointPos.at(cvA->p1);
                const Vec2 uA = (st.pointPos.at(cvA->p2) - a1).normalized();
                const Vec2 nA{-uA.y, uA.x};
                const Vec2 midB = (st.pointPos.at(cvB->p1) + st.pointPos.at(cvB->p2)) * 0.5;
                return std::abs((midB - a1).dot(nA));
            }
            [[fallthrough]];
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
            if (cvA && !d.entityB && cvA->type == SketchCurveType::Arc) {
                const Vec2 center = st.pointPos.at(cvA->p1);
                const Vec2 a = st.pointPos.at(cvA->p2) - center, b = st.pointPos.at(cvA->p3) - center;
                return ccwSweepRad(std::atan2(a.y, a.x), std::atan2(b.y, b.x)) * kRadToDeg;
            }
            if (cvA && !d.entityB && cvA->type == SketchCurveType::LineSegment) {
                const Vec2 v = st.pointPos.at(cvA->p2) - st.pointPos.at(cvA->p1);
                return std::atan2(v.y, v.x) * kRadToDeg;
            }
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
                    if (const SketchCurveEntity* pcv = st.findCurve(cid)) {
                        perim += computeCurveLengthInState(*pcv, st);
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
    auto invalidSolution = [&]() {
        report.state = SketchDofState::OverConstrained;
        report.converged = false;
        report.maxResidual = std::numeric_limits<double>::infinity();
        report.redundantOrConflictingCount = 1;
        report.statusTextZh = "草图求解遇到无效几何、引用或数值，已保留原几何";
        return report;
    };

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

    if (sketch.points().empty() && sketch.curves().empty() && sketch.constraints().empty() && sketch.dimensions().empty()) {
        report.state = SketchDofState::FullyConstrained;
        report.remainingDof = 0;
        report.converged = true;
        report.statusTextZh = "草图完全约束";
        return report;
    }

    // 2. Snapshot the geometry in SolverState. All trial values stay here until
    // the residuals, Jacobian and final rank diagnosis have been validated.
    SolverState st;
    std::vector<double> xInit;

    DisjointSets coincidences(static_cast<int>(sketch.points().size()));
    for (const SketchPointEntity& pt : sketch.points()) {
        const int index = static_cast<int>(st.pointClass.size());
        if (pt.id <= 0 || !st.pointClass.emplace(pt.id, index).second) return invalidSolution();
        if (!std::isfinite(pt.pos.x) || !std::isfinite(pt.pos.y)) return invalidSolution();
        st.pointPos[pt.id] = pt.pos;
        st.initPointPos[pt.id] = pt.pos;
        if (!pt.fixed) {
            st.varPointX[pt.id] = static_cast<int>(xInit.size());
            xInit.push_back(pt.pos.x);
            st.varPointY[pt.id] = static_cast<int>(xInit.size());
            xInit.push_back(pt.pos.y);
        }
    }

    for (const auto& c : sketch.constraints()) {
        if (c.kind == SketchConstraintKind::Coincident &&
            st.pointClass.count(c.entityA) && st.pointClass.count(c.entityB))
            coincidences.join(st.pointClass.at(c.entityA), st.pointClass.at(c.entityB));
    }
    for (auto& [id, index] : st.pointClass) index = coincidences.root(index);

    for (const SketchCurveEntity& cv : sketch.curves()) {
        if (cv.id <= 0 || st.pointPos.count(cv.id) || !st.curves.emplace(cv.id, &cv).second)
            return invalidSolution();
        if (cv.type == SketchCurveType::Spline) {
            if (cv.splinePoints.size() < 2) return invalidSolution();
            for (int id : cv.splinePoints) if (!st.pointPos.count(id)) return invalidSolution();
        } else {
            if (!st.pointPos.count(cv.p1)) return invalidSolution();
            if ((cv.type == SketchCurveType::LineSegment || cv.type == SketchCurveType::Arc) &&
                !st.pointPos.count(cv.p2)) return invalidSolution();
            if (cv.type == SketchCurveType::Arc && !st.pointPos.count(cv.p3)) return invalidSolution();
        }
        if (!std::isfinite(cv.radius) || !std::isfinite(cv.minorRadius) || !std::isfinite(cv.rotationRad)) {
            return invalidSolution();
        }
        if (cv.type == SketchCurveType::Circle || cv.type == SketchCurveType::Arc || cv.type == SketchCurveType::Ellipse) {
            if (cv.radius <= 0.0) return invalidSolution();
            const double r0 = cv.radius;
            st.curveRadius[cv.id] = r0;
            st.initCurveRadius[cv.id] = r0;
            st.varRadius[cv.id] = static_cast<int>(xInit.size());
            xInit.push_back(r0);
        }
        if (cv.type == SketchCurveType::Ellipse) {
            if (cv.minorRadius <= 0.0) return invalidSolution();
            const double b0 = cv.minorRadius;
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

    auto missing = [&](int id) { return !st.pointPos.count(id) && !st.curves.count(id); };

    // Lock initial orientation signs & branches for smooth differentiable residuals
    auto anchorInit = [&](int id, bool isPt) -> std::optional<Vec2> {
        if (id <= 0) return std::nullopt;
        if (isPt || st.findCurve(id) == nullptr) {
            auto it = st.initPointPos.find(id);
            if (it != st.initPointPos.end()) return it->second;
        }
        if (const SketchCurveEntity* cv = st.findCurve(id)) {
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
        if (!std::isfinite(c.auxValue) || missing(c.entityA) || (c.entityB && missing(c.entityB)) ||
            (c.kind == SketchConstraintKind::Symmetric && missing(c.entityC))) return invalidSolution();
        if (c.kind == SketchConstraintKind::Tangent &&
            st.curveRadius.count(c.entityA) && st.curveRadius.count(c.entityB)) {
            const auto& a = *st.findCurve(c.entityA);
            const auto& b = *st.findCurve(c.entityB);
            int branch = 0;
            double best = std::abs(tangentContact(st, a, b, 0).gap);
            // Equal concentric circles have infinitely many common points,
            // never an isolated internal tangency.
            const bool coincidentCircles = a.type != SketchCurveType::Ellipse &&
                b.type != SketchCurveType::Ellipse && std::abs(a.radius - b.radius) < 1e-9 &&
                (st.pointPos.at(a.p1) - st.pointPos.at(b.p1)).length() < 1e-9;
            for (int candidate : {-1, 1}) {
                if (coincidentCircles) break;
                const double error = std::abs(tangentContact(st, a, b, candidate).gap);
                if (error < best) { best = error; branch = candidate; }
            }
            st.tangentBranch[c.id] = branch;
        }
        if (c.kind == SketchConstraintKind::ConstantAngle) {
            const double targetRad = c.auxValue * kDegToRad;
            const SketchCurveEntity* cvA = st.findCurve(c.entityA);
            const SketchCurveEntity* cvB = st.findCurve(c.entityB);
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
        if (!d.referenceOnly && (!std::isfinite(d.value) || (d.entityB && missing(d.entityB)) ||
            (missing(d.entityA) && !(d.entityA == 0 && d.kind == SketchDimensionKind::Perimeter))))
            return invalidSolution();
        if (d.kind == SketchDimensionKind::Perimeter) {
            if (d.entityA == 0) {
                std::vector<int> allProfileIds;
                for (const SketchCurveEntity& cv : sketch.curves()) {
                    if (!cv.construction) allProfileIds.push_back(cv.id);
                }
                st.perimeterCurveIds[d.id] = std::move(allProfileIds);
            } else {
                st.perimeterCurveIds[d.id] = findConnectedNonConstructionChain(st, d.entityA);
            }
        }

        if (d.kind == SketchDimensionKind::HorizontalDistance) {
            const SketchCurveEntity* cvA = st.findCurve(d.entityA);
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
            const SketchCurveEntity* cvA = st.findCurve(d.entityA);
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
            const SketchCurveEntity* cvA = st.findCurve(d.entityA);
            const SketchCurveEntity* cvB = st.findCurve(d.entityB);
            if (cvA && cvB && cvA->type == SketchCurveType::LineSegment && cvB->type == SketchCurveType::LineSegment) {
                const Vec2 a1 = st.initPointPos.at(cvA->p1);
                const Vec2 uA = (st.initPointPos.at(cvA->p2) - a1).normalized();
                const Vec2 nA{-uA.y, uA.x};
                const Vec2 midB = (st.initPointPos.at(cvB->p1) + st.initPointPos.at(cvB->p2)) * 0.5;
                st.dimSign[d.id] = ((midB - a1).dot(nA) >= 0.0 || d.value == 0.0) ? 1.0 : -1.0;
            } else {
                const auto pPt = anchorInit(cvA ? d.entityB : d.entityA, true);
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
            const SketchCurveEntity* cvA = st.findCurve(d.entityA);
            const SketchCurveEntity* cvB = st.findCurve(d.entityB);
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

    const int numVars = static_cast<int>(xInit.size());
    std::vector<SolverVariable> variables(numVars);
    for (const auto& [id, j] : st.varPointX) {
        variables[j].value = &st.pointPos.at(id).x;
        variables[st.varPointY.at(id)].value = &st.pointPos.at(id).y;
    }
    for (const auto& [id, j] : st.varRadius) variables[j] = {&st.curveRadius.at(id), 1, true};
    for (const auto& [id, j] : st.varMinorRadius) variables[j] = {&st.curveMinorRadius.at(id), 1, true};
    for (const auto& [id, j] : st.varRotation) variables[j] = {&st.curveRotationRad.at(id), SolverState::kRotScaleMm};
    if (!std::all_of(xInit.begin(), xInit.end(), [](double v) { return std::isfinite(v); }))
        return invalidSolution();

    // No geometry or measured dimension is published until all components pass.
    SolverDiagnostics diagnostics;
    std::vector<bool> free(movable ? numVars : 0, true);
    for (const auto& part : buildComponents(sketch, st, numVars)) {
        if (!solveComponent(part, st, variables, xInit, report, diagnostics, movable ? &free : nullptr))
            return invalidSolution();
    }
    if (movable) {
        auto freeVariable = [&](const auto& indices, int id) {
            const auto it = indices.find(id);
            return it != indices.end() && free[it->second];
        };
        auto freePoint = [&](int id) { return freeVariable(st.varPointX, id) || freeVariable(st.varPointY, id); };
        for (const auto& c : sketch.curves()) {
            if (freePoint(c.p1) || freePoint(c.p2) || freePoint(c.p3) ||
                std::any_of(c.splinePoints.begin(), c.splinePoints.end(), freePoint) ||
                freeVariable(st.varRadius, c.id) || freeVariable(st.varMinorRadius, c.id) ||
                freeVariable(st.varRotation, c.id)) movable->push_back(c.id);
        }
    }
    const int rank = diagnostics.rank;
    const int numRows = diagnostics.equations;
    const int remainingDof = numVars - rank;
    report.remainingDof = remainingDof;
    if (report.maxResidual > 1e-4) {
        report.state = SketchDofState::OverConstrained;
        report.converged = false;
        const auto& conflictConstraints = diagnostics.constraints;
        const auto& conflictDimensions = diagnostics.dimensions;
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
        return report;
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

    for (auto& d : sketch.dimensionsMut()) {
        if (!d.referenceOnly) continue;
        d.value = measureDimensionValue(d, st);
        if (!std::isfinite(d.value)) return invalidSolution();
    }
    for (auto& pt : sketch.pointsMut()) {
        if (!pt.fixed) pt.pos = st.pointPos.at(pt.id);
    }
    for (auto& cv : sketch.curvesMut()) {
        if (st.curveRadius.count(cv.id)) cv.radius = st.curveRadius.at(cv.id);
        if (st.curveMinorRadius.count(cv.id)) cv.minorRadius = st.curveMinorRadius.at(cv.id);
        if (st.curveRotationRad.count(cv.id)) cv.rotationRad = st.curveRotationRad.at(cv.id);
    }
    return report;
}

// ============================================================================
// 2D Curve Projection, Evaluation & Intersection Primitives for Sketch Tools
// ============================================================================

SketchSolveReport SketchSolverAndTools::solve(Sketch& sketch, const ExpressionTable* expressions) {
    // Formula evaluation can update dimensions before the solve. Restore those
    // values on failure while retaining conflict flags for the diagnostic UI.
    std::vector<double> values;
    values.reserve(sketch.dimensions().size());
    for (const auto& d : sketch.dimensions()) values.push_back(d.value);
    auto report = solveSketch(sketch, expressions, nullptr);
    if (report.state == SketchDofState::OverConstrained || !report.converged) {
        for (std::size_t i = 0; i < values.size(); ++i) sketch.dimensionsMut()[i].value = values[i];
    }
    return report;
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
            // In the query's quadrant the stationarity condition divided by
            // sin(t)*cos(t) is monotone. Bisection also covers axis queries,
            // where an unrestricted Newton step can jump to the far side.
            const Vec2 d = queryUV - ctr->pos;
            const double x = d.x * cs + d.y * sn, y = d.y * cs - d.x * sn;
            const double a = cv.radius, b = cv.minorRadius;
            if (!(a > 0 && b > 0)) return hit;
            double lo = 0, hi = 0.5 * kPi;
            for (int i = 0; i < 48; ++i) {
                const double angle = 0.5 * (lo + hi);
                const double c = std::cos(angle), s = std::sin(angle);
                const double derivative = (b - a) * (b + a) * s * c + a * std::abs(x) * s - b * std::abs(y) * c;
                if (derivative < 0) lo = angle;
                else hi = angle;
            }
            const double angle = 0.5 * (lo + hi);
            const double c = std::copysign(std::cos(angle), x), s = std::copysign(std::sin(angle), y);
            hit.param = wrapTwoPi(std::atan2(s, c));
            hit.pointUV = ctr->pos + Vec2{a * c * cs - b * s * sn, a * c * sn + b * s * cs};
            hit.distance = (queryUV - hit.pointUV).length();
            return hit;
        }
        case SketchCurveType::Spline: {
            std::vector<Vec2> pts;
            for (int pid : cv.splinePoints) {
                const auto* pt = sketch.findPoint(pid);
                if (!pt || !finiteUV(pt->pos)) return hit;
                pts.push_back(pt->pos);
            }
            if (pts.size() < 2) return hit;
            auto improve = [&](double u) {
                const Vec2 p = evalCatmullRomSpline(pts, u);
                const double dist = (queryUV - p).length();
                if (dist >= hit.distance) return false;
                hit = {p, u, dist};
                return true;
            };
            const size_t count = std::max<size_t>(64, 8 * (pts.size() - 1));
            for (size_t i = 0; i <= count; ++i) improve(double(i) / count);
            for (int i = 0; i < 8; ++i) {
                Vec2 tangent;
                evalCatmullRomSpline(pts, hit.param, &tangent);
                if (tangent.lengthSq() < 1e-16) break;
                const double du = (queryUV - hit.pointUV).dot(tangent) / tangent.lengthSq();
                if (!std::isfinite(du) || !improve(std::clamp(hit.param + du, 0.0, 1.0))) break;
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
    if (!std::isfinite(denom) || std::abs(denom) <= 1e-11 * dA.length() * dB.length()) {
        return false;
    }
    const Vec2 ab = b1 - a1;
    const double tA = ab.cross(dB) / denom;
    const double tB = ab.cross(dA) / denom;
    const Vec2 hit = a1 + dA * tA;
    if (!finiteUV(hit) || !std::isfinite(tB)) return false;
    ptOut = hit;
    if (tAOut) *tAOut = tA;
    if (tBOut) *tBOut = tB;
    return true;
}

std::vector<Vec2> intersectLineWithCircle(const Vec2& l1, const Vec2& l2, bool finiteSegment,
                                          const Vec2& center, double radius) {
    std::vector<Vec2> out;
    const Vec2 d = l2 - l1;
    const double len = d.length();
    if (!(len >= 1e-7) || !std::isfinite(len) || !(radius > 0)) return out;
    const Vec2 u = d / len;
    // Work in the local frame of the line. The quadratic discriminant loses
    // small radii on long lines, particularly at a tangent cap.
    const double normal = (l1 - center).cross(u);
    const double gap = radius - std::abs(normal);
    // Include roundoff in the world coordinates. Otherwise a translated
    // tangent can acquire two fictitious roots separated by several microns.
    const double scale = std::max({radius, l1.length(), l2.length(), center.length(), (l1 - center).length()});
    const double eps = 32 * std::numeric_limits<double>::epsilon() * scale;
    if (gap < -eps) return out;
    const double halfChord = gap <= eps ? 0.0 : std::sqrt(gap * (radius + std::abs(normal)));
    const Vec2 foot = center + Vec2{u.y, -u.x} * normal;
    for (double shift : {-halfChord, halfChord}) {
        const Vec2 p = foot + u * shift;
        const double along = (p - l1).dot(u);
        if (finiteSegment && (along < -1e-7 || along > len + 1e-7)) continue;
        if (finiteUV(p) && (out.empty() || (out.back() - p).length() > 1e-7)) out.push_back(p);
    }
    return out;
}

std::vector<Vec2> intersectCircleWithCircle(const Vec2& c1, double r1, const Vec2& c2, double r2) {
    std::vector<Vec2> out;
    const Vec2 delta = c2 - c1;
    const double d = delta.length();
    const double sum = r1 + r2, diff = r1 - r2;
    const double eps = 32 * std::numeric_limits<double>::epsilon() *
                       std::max({d, sum, c1.length(), c2.length()});
    if (!(d > eps) || !(r1 > 0 && r2 > 0) || d > sum + eps || d < std::abs(diff) - eps) {
        return out;
    }
    const double a = 0.5 * (sum * (diff / d) + d);
    const double h = std::min(sum - d, d - std::abs(diff)) <= eps ? 0.0 :
        0.5 * std::sqrt((sum - d) * (sum + d) * ((d - diff) / d) * ((d + diff) / d));
    const Vec2 u = delta / d;
    const Vec2 perp{-u.y, u.x};
    const Vec2 mid = c1 + u * a;
    out.push_back(mid + perp * h);
    if (h > 1e-7) {
        out.push_back(mid - perp * h);
    }
    return out;
}

bool pointOnArcFilter(const Sketch& sketch, const SketchCurveEntity& arcCv, const Vec2& pt, double tolRad) {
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

bool hasCurvePoints(const Sketch& sketch, const SketchCurveEntity& c) {
    auto exists = [&](int id) {
        const auto* p = sketch.findPoint(id);
        return p && finiteUV(p->pos);
    };
    if (!exists(c.p1)) return false;
    switch (c.type) {
    case SketchCurveType::LineSegment: return exists(c.p2);
    case SketchCurveType::Arc: return exists(c.p2) && exists(c.p3);
    case SketchCurveType::Circle:
    case SketchCurveType::Ellipse: return true;
    case SketchCurveType::Spline:
        return c.splinePoints.size() >= 2 && c.p1 == c.splinePoints.front() && c.p2 == c.splinePoints.back() &&
               std::all_of(c.splinePoints.begin(), c.splinePoints.end(), exists);
    }
    return false;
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
    explicit EndpointIndex(double weldTolerance = 1e-4) : tolerance(weldTolerance) {}
    int findOrInsert(const Vec2& uv, int id) {
        // Out-of-range floating-to-integer conversion is undefined. Skip
        // spatial welding at coordinates beyond the representable grid.
        constexpr double limit = static_cast<double>(std::numeric_limits<long long>::max()) * 0.5;
        if (!finiteUV(uv) || std::max(std::abs(uv.x), std::abs(uv.y)) > tolerance * limit) return id;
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
    double tolerance;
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
        if (!source || !hasCurvePoints(sketch, *source)) continue;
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
    if (a == b || !supported(a) || !supported(b) || !hasCurvePoints(sketch, *a) || !hasCurvePoints(sketch, *b))
        return false;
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
    const int keepA = joint == a0 ? a1 : a0, keepB = other == b0 ? b1 : b0;
    if (keepA == other || keepB == joint || (pos(keepA) - corner).length() < 1e-7 ||
        (pos(keepB) - corner).length() < 1e-7) return false;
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
    if (!finiteUV(dir1UV) || !finiteUV(dir2UV) || !std::isfinite(pitch1Mm) || !std::isfinite(pitch2Mm) ||
        count1 < 1 || count2 < 1 || (count1 > 1 && dir1UV.length() < 1e-9) ||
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
    if (totalCount < 2 || !std::isfinite(spanAngleDeg) || !finiteUV(centerUV)) return result;
    const Vec2 pivot = centerUV;
    const bool full = std::abs(std::abs(spanAngleDeg) - 360.0) < 1e-8;
    const double step = spanAngleDeg * kDegToRad / (full ? totalCount : totalCount - 1);
    const std::set<int> ids(curveIds.begin(), curveIds.end());
    for (int i = 1; i < totalCount; ++i) appendPatternInstance(sketch, ids, {}, pivot, step * i, result);
    return result;
}

void SketchSolverAndTools::transformCurves(Sketch& sketch, const std::vector<int>& curveIds,
        const Vec2& translationUV, const Vec2& pivotUV, double rotateAngleRad, double scaleFactor) {
    if (!finiteUV(translationUV) || !finiteUV(pivotUV) || !std::isfinite(scaleFactor) ||
        std::abs(scaleFactor) < 1e-12 || !std::isfinite(rotateAngleRad)) return;
    const Vec2 pivot = pivotUV, translation = translationUV;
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
        pt->pos = pivot + rotatedUV(pt->pos - pivot, rotateAngleRad) * scaleFactor + translation;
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
                        if (startRadialErr <= tol && pointOnArcFilter(sketch, cv, start)) {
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
                                    const Vec2 contact = start + tanDir * toCtr.dot(tanDir);
                                    if (!pointOnArcFilter(sketch, cv, contact)) continue;
                                    const double proj = delta.dot(tanDir);
                                    if (proj > 0.0) {
                                        const Vec2 foot = start + tanDir * proj;
                                        if ((res.snappedUV - foot).length() <= tol) {
                                            if (canAdjustPos) {
                                                res.snappedUV = foot;
                                            } else if (res.kind == SketchSnapKind::PointOnCurve && res.targetCurveId == cv.id) {
                                                if ((res.snappedUV - contact).length() > tol) continue;
                                                res.snappedUV = contact;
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

    // Reuse the center and every retained endpoint. Recreating coincident
    // points here would break connectivity with neighboring walls and caps.
    auto retainedArc = [&](int start, int end) {
        SketchCurveEntity arc = target;
        arc.id = sketch.allocateEntityId();
        arc.type = SketchCurveType::Arc;
        arc.p2 = start;
        arc.p3 = end;
        sketch.curvesMut().push_back(std::move(arc));
    };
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

        if (angles.size() < 2) {
            cleanupOrphanPoints(sketch, {oldCenterId});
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
        const int start = sketch.addPoint(keepStart, isConstr);
        retainedArc(start, sketch.addPoint(keepEnd, isConstr));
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

        if (spanIdx > 0) retainedArc(oldS, sketch.addPoint(ptAtT(knots[spanIdx]), isConstr));
        if (spanIdx + 2 < knots.size()) retainedArc(sketch.addPoint(ptAtT(knots[spanIdx + 1]), isConstr), oldE);
        cleanupOrphanPoints(sketch, {oldC, oldS, oldE});
        return true;
    }

    // A partial trim of a spline or ellipse cannot be represented by these
    // primitives. Leave it intact instead of deleting unselected spans.
    if (!rawIntersections.empty()) return false;
    sketch.removeCurve(target.id);
    cleanupOrphanPoints(sketch, target.splinePoints);
    cleanupOrphanPoints(sketch, {target.p1, target.p2});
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
            if ((extendEndP2 ? p2 : p1)->fixed || (p2->pos - p1->pos).length() < 1e-7) return false;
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
            if ((extendEndP3 ? ePt : sPt)->fixed) return false;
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
    if (!std::isfinite(radiusMm) || radiusMm <= 1e-6 || lineCurveA == lineCurveB) {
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
    if (!finiteUV(tanA) || !finiteUV(tanB) || !finiteUV(arcCenter)) {
        return Result<int>::failure(ErrorCode::DegenerateGeometry, "Invalid fillet geometry");
    }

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

    const int arcId = filletArc.id = sketch.allocateEntityId();
    sketch.curvesMut().push_back(filletArc);
    cleanupOrphanPoints(sketch, {oldNearA, oldNearB});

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
    if (!std::isfinite(dist1Mm) || !std::isfinite(dist2Mm) ||
        dist1Mm <= 1e-6 || dist2Mm <= 1e-6 || lineCurveA == lineCurveB) {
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

namespace {

// During traversal an arc can run either way. Only convert back to the
// sketch's CCW storage convention after computing and joining all offsets.
struct OffsetSpan {
    SketchCurveType type = SketchCurveType::LineSegment;
    bool construction = false;
    int first = 0, last = 0;
    std::vector<Vec2> pts;
    Vec2 center;
    double radius = 0.0;
    double sweep = 0.0;

    void reverse() {
        std::swap(first, last);
        std::reverse(pts.begin(), pts.end());
        sweep = -sweep;
    }

    Vec2 tangent(bool end) const {
        if (type == SketchCurveType::Arc) {
            const Vec2 v = (end ? pts.back() : pts.front()) - center;
            return Vec2{-v.y, v.x}.normalized() * (sweep > 0 ? 1.0 : -1.0);
        }
        return (end ? pts.back() - pts[pts.size() - 2] : pts[1] - pts.front()).normalized();
    }
};

struct OffsetPath {
    std::deque<OffsetSpan> spans;
    bool closed = false;
};

double offsetArea2(const OffsetPath& path) {
    // Translate to a local origin before summation. Chord areas alone miss
    // semicircles and even give zero for a two-arc lens.
    const Vec2 origin = path.spans.front().pts.front();
    double sum = 0.0;
    for (const auto& span : path.spans) {
        Vec2 prev = span.pts.front() - origin;
        auto add = [&](Vec2 next) {
            sum += prev.cross(next - origin);
            prev = next - origin;
        };
        if (span.type == SketchCurveType::Spline) {
            const size_t n = (span.pts.size() - 1) * 8;
            for (size_t i = 1; i <= n; ++i) add(evalCatmullRomSpline(span.pts, double(i) / n));
        } else {
            add(span.pts.back());
            sum += span.radius * span.radius * (span.sweep - std::sin(span.sweep));
        }
    }
    return sum;
}

bool shiftOffsetSpan(OffsetSpan& span, double right) {
    if (span.type == SketchCurveType::Arc) {
        span.radius += span.sweep > 0 ? right : -right;
        if (!(span.radius > 1e-7) || !std::isfinite(span.radius)) return false;
        for (Vec2& p : span.pts) p = span.center + (p - span.center).normalized() * span.radius;
    } else if (span.type == SketchCurveType::LineSegment) {
        const Vec2 u = span.tangent(false);
        for (Vec2& p : span.pts) p = p + Vec2{u.y, -u.x} * right;
    } else {
        // A spline parallel is generally not another cubic. Interpolate
        // samples on the true normal, preserving the original knot locations.
        const auto source = std::move(span.pts);
        const size_t count = (source.size() - 1) * (source.size() == 2 ? 1 : 8);
        span.pts.clear();
        span.pts.reserve(count + 1);
        for (size_t i = 0; i <= count; ++i) {
            Vec2 t;
            const Vec2 p = evalCatmullRomSpline(source, double(i) / count, &t);
            if (t.lengthSq() < 1e-20) return false;
            const Vec2 shifted = p + Vec2{t.y, -t.x}.normalized() * right;
            if (i && (shifted - span.pts.back()).dot(t) <= 0.0) return false;
            span.pts.push_back(shifted);
        }
    }
    return std::all_of(span.pts.begin(), span.pts.end(), finiteUV);
}

// Intersections of the two supporting lines/circles. For splines the
// terminal secant is used to trim or extend the end of the interpolant.
std::vector<Vec2> offsetIntersections(const OffsetSpan& a, const OffsetSpan& b) {
    if (a.sweep && b.sweep)
        return intersectCircleWithCircle(a.center, a.radius, b.center, b.radius);
    const Vec2 p = a.pts[a.pts.size() - 2], q = a.pts.back();
    const Vec2 r = b.pts.front(), s = b.pts[1];
    if (a.sweep) return intersectLineWithCircle(r, s, false, a.center, a.radius);
    if (b.sweep) return intersectLineWithCircle(p, q, false, b.center, b.radius);
    Vec2 hit;
    if (intersectInfiniteLines(p, q, r, s, hit)) return {hit};
    return {};
}

bool trimOffsetSpan(OffsetSpan& span, Vec2 start, Vec2 end) {
    if (!finiteUV(start) || !finiteUV(end)) return false;
    if (span.sweep) {
        // Track signed angular changes at both ends. Recomputing a wrapped
        // sweep directly could turn a consumed fillet into a nearly full arc.
        auto delta = [&](Vec2 from, Vec2 to) {
            const Vec2 a = from - span.center, b = to - span.center;
            return std::atan2(a.cross(b), a.dot(b));
        };
        const double sweep = span.sweep + delta(span.pts.back(), end) - delta(span.pts.front(), start);
        if (sweep * span.sweep <= 0 || std::abs(sweep) > kTwoPi + 1e-9 ||
            std::abs(sweep) < 1e-9 || std::abs(sweep) * span.radius < 1e-7 ||
            std::abs((start - span.center).length() - span.radius) > 1e-7 ||
            std::abs((end - span.center).length() - span.radius) > 1e-7) return false;
        span.sweep = sweep;
    } else {
        const Vec2 head = span.tangent(false), tail = span.tangent(true);
        // Trim away crossed end samples, keeping the interior samples in order.
        if (span.pts.size() > 2) {
            auto first = span.pts.begin() + 1;
            while (first != span.pts.end() - 1 && (*first - start).dot(head) <= 1e-7) ++first;
            span.pts.erase(span.pts.begin() + 1, first);
            while (span.pts.size() > 2 && (end - span.pts[span.pts.size() - 2]).dot(tail) <= 1e-7)
                span.pts.erase(span.pts.end() - 2);
        }
        if (span.pts.size() == 2 && (end - start).dot(head) < 1e-7) return false;
    }
    span.pts.front() = start;
    span.pts.back() = end;
    return true;
}

// Test finite spans, including both contacts between adjacent arcs. Only a
// joint shared by immediate neighbors is allowed. Spline checks use the
// sampled parallel, while line and circular intersections remain analytic.
bool simpleOffsetPath(const OffsetPath& path) {
    std::vector<OffsetSpan> pieces;
    for (const auto& span : path.spans) {
        if (span.type != SketchCurveType::Spline) {
            pieces.push_back(span);
        } else {
            for (size_t i = 1; i < span.pts.size(); ++i) {
                auto& line = pieces.emplace_back();
                line.pts = {span.pts[i - 1], span.pts[i]};
            }
        }
    }
    struct Bounds { double xmin, xmax, ymin, ymax; };
    std::vector<Bounds> bounds;
    bounds.reserve(pieces.size());
    for (const auto& span : pieces) {
        const auto& a = span.pts.front();
        const auto& b = span.pts.back();
        const auto& c = span.center;
        const double r = span.radius;
        bounds.push_back(span.sweep ? Bounds{c.x - r, c.x + r, c.y - r, c.y + r} :
            Bounds{std::min(a.x,b.x), std::max(a.x,b.x), std::min(a.y,b.y), std::max(a.y,b.y)});
    }
    auto contains = [](const OffsetSpan& s, Vec2 p) {
        if (!s.sweep) {
            const Vec2 d = s.pts.back() - s.pts.front();
            const double t = (p - s.pts.front()).dot(d.normalized());
            return t >= -1e-7 && t <= d.length() + 1e-7;
        }
        const Vec2 a = (s.sweep > 0 ? s.pts.front() : s.pts.back()) - s.center;
        return angleInCcwSweep(std::atan2(p.y - s.center.y, p.x - s.center.x),
                               std::atan2(a.y, a.x), std::abs(s.sweep), 1e-7 / s.radius);
    };
    for (size_t i = 0; i < pieces.size(); ++i) {
        const auto& a = pieces[i];
        for (size_t j = i + 1; j < pieces.size(); ++j) {
            const auto& x = bounds[i];
            const auto& y = bounds[j];
            if (x.xmax + 1e-7 < y.xmin || y.xmax + 1e-7 < x.xmin ||
                x.ymax + 1e-7 < y.ymin || y.ymax + 1e-7 < x.ymin) continue;
            const auto& b = pieces[j];
            const bool next = j == i + 1;
            const bool wrap = path.closed && !i && j + 1 == pieces.size();
            auto allowed = [&](Vec2 p) {
                return (next && (p - a.pts.back()).length() < 1e-6) ||
                       (wrap && (p - a.pts.front()).length() < 1e-6);
            };
            const auto hits = offsetIntersections(a, b);
            for (Vec2 p : hits) if (contains(a, p) && contains(b, p) && !allowed(p)) return false;
            if (!hits.empty() || bool(a.sweep) != bool(b.sweep)) continue;
            // Coincident supports have no discrete intersections.
            if (a.sweep) {
                if ((a.center - b.center).length() > 1e-7 || std::abs(a.radius - b.radius) > 1e-7) continue;
            } else if (std::abs((b.pts.front() - a.pts.front()).cross(a.tangent(false))) > 1e-7) continue;
            if ((next && a.tangent(true).dot(b.tangent(false)) < 0) ||
                (wrap && a.tangent(false).dot(b.tangent(true)) < 0)) return false;
            for (Vec2 p : a.pts) if (contains(b, p) && !allowed(p)) return false;
            for (Vec2 p : b.pts) if (contains(a, p) && !allowed(p)) return false;
        }
    }
    return true;
}

bool offsetPath(OffsetPath& path, double distance) {
    auto& spans = path.spans;
    const size_t n = spans.size();
    // Retain left-positive open lines and radius-positive individual arcs.
    const double area = path.closed ? offsetArea2(path) : 0.0;
    if (path.closed && (!std::isfinite(area) || std::abs(area) < 1e-14)) return false;
    const bool rightPositive = path.closed ? area > 0 : n == 1 && spans.front().sweep;
    const double right = rightPositive ? distance : -distance;
    std::vector<Vec2> vertices;
    for (auto& span : spans) {
        vertices.push_back(span.pts.front());
        if (!shiftOffsetSpan(span, right)) return false;
    }

    std::vector<Vec2> starts(n), ends(n);
    std::map<size_t, OffsetSpan> bridges;
    starts.front() = spans.front().pts.front();
    ends.back() = spans.back().pts.back();
    for (size_t i = path.closed ? 0 : 1; i < n; ++i) {
        const size_t prev = (i + n - 1) % n;
        const auto& a = spans[prev];
        const auto& b = spans[i];
        const Vec2 p = a.pts.back(), q = b.pts.front();
        if ((p - q).length() <= 1e-7) {
            // At C1 joints, including both ends of a stadium, avoid taking
            // the square root of a near-zero intersection discriminant.
            ends[prev] = starts[i] = a.sweep ? p : q;
            continue;
        }
        const auto hits = offsetIntersections(a, b);
        if (!hits.empty()) {
            auto score = [&](Vec2 v) { return (v - p).lengthSq() + (v - q).lengthSq(); };
            ends[prev] = starts[i] = *std::min_element(hits.begin(), hits.end(),
                [&](Vec2 v, Vec2 w) { return score(v) < score(w); });
            continue;
        }
        // Diverging normals can leave disjoint supports. The rolling circle
        // centered on the original corner is tangent to both shifted spans.
        if (right * a.tangent(true).cross(b.tangent(false)) <= 0) return false;
        auto& arc = bridges[prev];
        arc.type = SketchCurveType::Arc;
        arc.construction = a.construction && b.construction;
        arc.pts = {p, q};
        arc.center = vertices[i];
        arc.radius = std::abs(right);
        const Vec2 u = p - arc.center, v = q - arc.center;
        arc.sweep = std::atan2(u.cross(v), u.dot(v));
        if (arc.sweep * right <= 0 || !trimOffsetSpan(arc, p, q)) return false;
        ends[prev] = p;
        starts[i] = q;
    }
    for (size_t i = 0; i < n; ++i)
        if (!trimOffsetSpan(spans[i], starts[i], ends[i])) return false;
    for (auto it = bridges.rbegin(); it != bridges.rend(); ++it)
        spans.insert(spans.begin() + it->first + 1, std::move(it->second));
    return (!path.closed || area * offsetArea2(path) > 0) && simpleOffsetPath(path);
}

} // namespace

std::vector<int> SketchSolverAndTools::offsetChain(Sketch& sketch, const std::vector<int>& curveIds, double offsetMm) {
    if (curveIds.empty() || !std::isfinite(offsetMm) || std::abs(offsetMm) < 1e-9) return {};

    // Stage all components before writing any points. Invalid radii, branches
    // or collapsed spans must not leave a partial profile in the sketch.
    std::vector<OffsetSpan> edges;
    std::map<int, std::vector<size_t>> incident;
    EndpointIndex nodes(1e-5);
    std::vector<SketchCurveEntity> closedConics;
    std::set<int> seen;
    for (int id : curveIds) {
        const auto* cv = sketch.findCurve(id);
        if (!cv || !seen.insert(id).second) continue;
        const auto* p = sketch.findPoint(cv->p1);
        if (!p || !finiteUV(p->pos)) return {};
        if (cv->type == SketchCurveType::Circle || cv->type == SketchCurveType::Ellipse) {
            auto& copy = closedConics.emplace_back(*cv);
            copy.radius += offsetMm;
            copy.minorRadius += offsetMm;
            if (!std::isfinite(copy.radius) || copy.radius <= 1e-7 ||
                (cv->type == SketchCurveType::Ellipse &&
                 (!std::isfinite(copy.rotationRad) || !std::isfinite(copy.minorRadius) || copy.minorRadius <= 1e-7))) return {};
            continue;
        }

        const auto [first, last] = curveEndpoints(*cv);
        const auto* start = sketch.findPoint(first);
        const auto* end = sketch.findPoint(last);
        if (!start || !end || !finiteUV(start->pos) || !finiteUV(end->pos)) return {};
        const size_t index = edges.size();
        auto& span = edges.emplace_back();
        span.type = cv->type;
        span.construction = cv->construction;
        span.first = nodes.findOrInsert(start->pos, first);
        span.last = nodes.findOrInsert(end->pos, last);
        incident[span.first].push_back(index);
        incident[span.last].push_back(index);
        if (incident[span.first].size() > 2 || incident[span.last].size() > 2) return {};
        if (span.type == SketchCurveType::Spline) {
            if (cv->splinePoints.size() < 2 || first != cv->splinePoints.front() || last != cv->splinePoints.back()) return {};
            for (int pid : cv->splinePoints) {
                const auto* knot = sketch.findPoint(pid);
                if (!knot || !finiteUV(knot->pos)) return {};
                span.pts.push_back(knot->pos);
            }
        } else {
            span.pts = {start->pos, end->pos};
            if (span.type == SketchCurveType::Arc) {
                span.center = p->pos;
                span.radius = cv->radius;
                const Vec2 u = start->pos - p->pos, v = end->pos - p->pos;
                if (!(span.radius > 0) || !std::isfinite(span.radius) ||
                    std::abs(u.length() - span.radius) > 1e-4 || std::abs(v.length() - span.radius) > 1e-4) return {};
                span.sweep = ccwSweepRad(std::atan2(u.y, u.x), std::atan2(v.y, v.x));
            } else if (span.first == span.last) return {};
        }
    }

    std::vector<OffsetPath> paths;
    std::vector<bool> used(edges.size());
    for (size_t i = 0; i < edges.size(); ++i) {
        if (used[i]) continue;
        auto& path = paths.emplace_back();
        auto& spans = path.spans;
        spans.push_back(std::move(edges[i]));
        used[i] = true;
        for (bool append : {true, false}) {
            while (spans.front().first != spans.back().last) {
                const int joint = append ? spans.back().last : spans.front().first;
                const auto& neighbors = incident.at(joint);
                auto it = std::find_if(neighbors.begin(), neighbors.end(), [&](size_t j) { return !used[j]; });
                if (it == neighbors.end()) break;
                auto& next = edges[*it];
                used[*it] = true;
                if ((append ? next.first : next.last) != joint) next.reverse();
                if (append) spans.push_back(std::move(next));
                else spans.push_front(std::move(next));
            }
        }
        path.closed = spans.front().first == spans.back().last;
        if (!offsetPath(path, offsetMm)) return {};
    }

    // Share the actual point IDs at all joints, including the closing seam.
    std::vector<int> created;
    for (const auto& path : paths) {
        const auto& spans = path.spans;
        const int first = sketch.addPoint(spans.front().pts.front(), spans.front().construction);
        int start = first;
        for (const auto& span : spans) {
            const int end = path.closed && &span == &spans.back() ? first :
                sketch.addPoint(span.pts.back(), span.construction);
            SketchCurveEntity result;
            result.type = span.type;
            result.construction = span.construction;
            if (span.type == SketchCurveType::Arc) {
                result.p1 = sketch.addPoint(span.center, true);
                result.p2 = span.sweep > 0 ? start : end;
                result.p3 = span.sweep > 0 ? end : start;
                result.radius = span.radius;
            } else {
                result.p1 = start;
                result.p2 = end;
                if (span.type == SketchCurveType::Spline) {
                    result.splinePoints.push_back(start);
                    for (size_t i = 1; i + 1 < span.pts.size(); ++i)
                        result.splinePoints.push_back(sketch.addPoint(span.pts[i], span.construction));
                    result.splinePoints.push_back(end);
                }
            }
            result.id = sketch.allocateEntityId();
            created.push_back(result.id);
            sketch.curvesMut().push_back(std::move(result));
            start = end;
        }
    }
    for (const auto& c : closedConics) {
        const Vec2 center = sketch.findPoint(c.p1)->pos;
        created.push_back(c.type == SketchCurveType::Circle ? sketch.addCircle(center, c.radius, c.construction) :
            sketch.addEllipse(center, c.radius, c.minorRadius, c.rotationRad, c.construction));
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
    std::set<int> seen;
    for (int cid : curveIds) {
        if (cid == mirrorLineCurveId || !seen.insert(cid).second) continue;
        const auto* source = sketch.findCurve(cid);
        if (!source || !hasCurvePoints(sketch, *source)) continue;
        SketchCurveEntity copy = *source;
        bool valid = copy.p1 > 0;
        visitCurvePointIds(copy, [&](int pid) {
            const auto* p = sketch.findPoint(pid);
            if (!p || !finiteUV(reflectUV(p->pos))) valid = false;
        });
        if (!valid) continue;
        const bool ellipse = copy.type == SketchCurveType::Ellipse;
        visitCurvePointIds(copy, [&](int& pid) {
            auto [it, isNew] = mirroredPoints.try_emplace(pid, 0);
            if (isNew) {
                const auto* p = sketch.findPoint(pid);
                it->second = sketch.addPoint(reflectUV(p->pos), p->construction);
                if (!ellipse)
                    sketch.addConstraint({0, SketchConstraintKind::Symmetric, pid, it->second,
                                          mirrorLineCurveId, true, true});
            }
            pid = it->second;
        });
        // Reflection flips orientation. Store the same finite span CCW.
        if (copy.type == SketchCurveType::Arc) std::swap(copy.p2, copy.p3);
        if (ellipse) copy.rotationRad = 2.0 * axisAngle - copy.rotationRad;
        copy.id = sketch.allocateEntityId();
        if (ellipse) {
            // The curve-level constraint also reflects the center and angle.
            sketch.addConstraint({0, SketchConstraintKind::Symmetric, cid, copy.id, mirrorLineCurveId, false, false});
        } else if (copy.type == SketchCurveType::Circle || copy.type == SketchCurveType::Arc) {
            sketch.addConstraint({0, SketchConstraintKind::EqualRadius, cid, copy.id, 0, false, false});
        }
        created.push_back(copy.id);
        sketch.curvesMut().push_back(std::move(copy));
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
            const auto* cv = sketch.findCurve(id);
            if (!cv || !hasCurvePoints(sketch, *cv)) {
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
                return Result<int>::failure(ErrorCode::InvalidInput, "相切约束需要选择 2 条曲线（直线、圆、圆弧或椭圆）");
            }
            const int idA = picks[0].first;
            const int idB = picks[1].first;
            const bool valid =
                (isLineCurve(idA) && hasCenterCurve(idB)) ||
                (hasCenterCurve(idA) && isLineCurve(idB)) ||
                (hasCenterCurve(idA) && hasCenterCurve(idB));
            if (!valid) {
                return Result<int>::failure(ErrorCode::InvalidInput, "相切约束需要选择 1 条直线与 1 个圆/圆弧/椭圆，或 2 个圆/圆弧/椭圆");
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
                return Result<int>::failure(ErrorCode::InvalidInput, "等半径约束需要选择 2 个圆、圆弧或椭圆");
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
                    "对称约束需要依次选择 3 个对象：2 个对称对象（点/直线/圆/圆弧/椭圆）与 1 条对称中心线（或中心点）");
            }
            std::vector<int> ptIds;
            std::vector<int> lineIds;
            std::vector<int> circIds;
            for (const auto& [id, isPt] : picks) {
                if (isPt) {
                    ptIds.push_back(id);
                } else if (isLineCurve(id)) {
                    lineIds.push_back(id);
                } else if (hasCenterCurve(id)) {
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
            } else if (circIds.size() == 2 && lineIds.size() == 1 &&
                       isCircOrArcCurve(circIds[0]) == isCircOrArcCurve(circIds[1])) {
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
                    "对称约束支持 3 个点，或 2 个点、2 条直线、2 个圆/圆弧、2 个椭圆与 1 条对称轴直线");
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
    auto point = [&](int id) -> const SketchPointEntity* {
        const auto* p = sketch.findPoint(id);
        return p && std::isfinite(p->pos.x) && std::isfinite(p->pos.y) ? p : nullptr;
    };
    switch (cv.type) {
        case SketchCurveType::LineSegment: {
            const auto* p1 = point(cv.p1);
            const auto* p2 = point(cv.p2);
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
            const auto* ctr = point(cv.p1);
            if (!ctr || !std::isfinite(cv.radius) || cv.radius <= 1e-6) break;
            const gp_Pnt gpC = toGpPnt(frame.toWorld(ctr->pos));
            const gp_Circ circ(gp_Ax2(gpC, zDir, xDir), cv.radius);
            BRepBuilderAPI_MakeEdge me(circ);
            if (me.IsDone()) {
                return me.Edge();
            }
            break;
        }

        case SketchCurveType::Arc: {
            const auto* ctr = point(cv.p1);
            const auto* sPt = point(cv.p2);
            const auto* ePt = point(cv.p3);
            if (!ctr || !sPt || !ePt || !std::isfinite(cv.radius) || cv.radius <= 1e-6 ||
                (sPt->pos - ctr->pos).length() <= Precision::Confusion() ||
                (ePt->pos - ctr->pos).length() <= Precision::Confusion()) break;
            const double aS = std::atan2(sPt->pos.y - ctr->pos.y, sPt->pos.x - ctr->pos.x);
            const double aE = std::atan2(ePt->pos.y - ctr->pos.y, ePt->pos.x - ctr->pos.x);
            const double sweep = wrapTwoPi(aE - aS);

            // An angular tolerance alone can close a sizeable gap on a large arc.
            if ((sPt->pos - ePt->pos).length() <= Precision::Confusion()) {
                const gp_Pnt gpC = toGpPnt(frame.toWorld(ctr->pos));
                const gp_Circ circ(gp_Ax2(gpC, zDir, xDir), cv.radius);
                BRepBuilderAPI_MakeEdge me(circ);
                if (me.IsDone()) {
                    return me.Edge();
                }
            } else {
                if (sweep == 0.0) break;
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
            const auto* ctr = point(cv.p1);
            if (!ctr || !std::isfinite(cv.radius) || !std::isfinite(cv.minorRadius) ||
                !std::isfinite(cv.rotationRad) || cv.radius <= 1e-6 || cv.minorRadius <= 1e-6) break;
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
                const auto* pt = point(pid);
                if (!pt) return {};
                const gp_Pnt wp = toGpPnt(frame.toWorld(pt->pos));
                if (worldPts.empty() || wp.Distance(worldPts.back()) > 1e-6) worldPts.push_back(wp);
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

struct ProfileInput {
    std::vector<std::pair<int, TopoDS_Edge>> edges;
    std::string warning;
};

ProfileInput profileEdges(const Sketch& sketch, bool skipInvalid = false) {
    ProfileInput input;
    const gp_Ax3 axes = sketchPlane(sketch.plane()).Position();
    int invalid = 0, firstInvalid = 0;
    for (const auto& cv : sketch.curves()) {
        if (cv.construction) continue;
        try {
            const auto edge = profileEdge(sketch, cv, axes);
            if (!edge.IsNull()) {
                input.edges.emplace_back(cv.id, edge);
                continue;
            }
        } catch (const Standard_Failure&) {
            if (!skipInvalid) throw;
        }
        if (++invalid == 1) firstInvalid = cv.id;
    }
    if (invalid) input.warning = "Warning: skipped " + std::to_string(invalid) +
        " invalid non-construction curve(s), first curve ID " + std::to_string(firstInvalid) + ". ";
    return input;
}

Result<BrepBody> buildProfile(const Sketch& sketch, bool requireClosedFace, const ProfileInput* existing = nullptr) {
    try {
        // The splitter fallback reuses the original edges to retain source identities.
        const auto generated = existing ? ProfileInput{} : profileEdges(sketch);
        const auto& input = existing ? *existing : generated;
        const gp_Pln sketchPln = sketchPlane(sketch.plane());
        const gp_Pnt origin = sketchPln.Location();
        std::string warning = input.warning;
        if (input.edges.empty()) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, warning + "Sketch has no non-construction profile curves");
        }
        occ::handle<NCollection_HSequence<TopoDS_Shape>> edgeSeq = new NCollection_HSequence<TopoDS_Shape>();
        for (const auto& [id, edge] : input.edges) edgeSeq->Append(edge);

        occ::handle<NCollection_HSequence<TopoDS_Shape>> wireSeq =
            ShapeAnalysis_FreeBounds::ConnectEdgesToWires(edgeSeq, 1e-3, false);
        if (wireSeq.IsNull() || wireSeq->IsEmpty()) {
            return Result<BrepBody>::failure(ErrorCode::InvalidOutput, "Failed to connect sketch curves into wires");
        }

        std::vector<TopoDS_Wire> closedWires;
        std::vector<TopoDS_Wire> allWires;
        std::size_t connectedEdges = 0;
        for (int i = 1; i <= wireSeq->Length(); ++i) {
            const TopoDS_Wire w = TopoDS::Wire(wireSeq->Value(i));
            if (w.IsNull()) continue;
            allWires.push_back(w);
            for (TopExp_Explorer e(w, TopAbs_EDGE); e.More(); e.Next()) ++connectedEdges;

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

        if (connectedEdges < input.edges.size())
            warning += "Warning: some non-construction edges could not be connected into wires. ";
        if (!requireClosedFace) {
            if (allWires.empty()) {
                return Result<BrepBody>::failure(ErrorCode::InvalidOutput, "No valid wires constructed");
            }
            if (allWires.size() == 1) {
                return Result<BrepBody>::success(BrepBody(allWires.front()), warning);
            }
            TopoDS_Compound comp;
            BRep_Builder builder;
            builder.MakeCompound(comp);
            for (const TopoDS_Wire& w : allWires) {
                builder.Add(comp, w);
            }
            return Result<BrepBody>::success(BrepBody(comp), warning);
        }

        if (closedWires.empty()) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, warning + "Sketch contains no closed profile loop");
        }
        if (closedWires.size() != allWires.size())
            warning += "Warning: omitted " + std::to_string(allWires.size() - closedWires.size()) +
                       " open non-construction contour(s) from the face. Check for missing inner cutouts. ";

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
            if (!std::isfinite(area) || area <= 1e-7) continue;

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
        if (loops.size() != closedWires.size())
            warning += "Warning: omitted degenerate or invalid closed sketch contour(s). ";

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
        std::size_t builtWires = 0;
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
                for (TopExp_Explorer wire(fixedShape, TopAbs_WIRE); wire.More(); wire.Next()) ++builtWires;
                for (TopExp_Explorer expF(fixedShape, TopAbs_FACE); expF.More(); expF.Next()) {
                    builtFaces.push_back(TopoDS::Face(expF.Current()));
                }
            }
        }

        if (builtFaces.empty()) {
            return Result<BrepBody>::failure(ErrorCode::InvalidOutput, "Failed to build planar profile face");
        }
        if (builtWires < loops.size())
            warning += "Warning: face construction dropped sketch contours. Check for missing inner cutouts. ";
        if (builtFaces.size() == 1) {
            return Result<BrepBody>::success(BrepBody(builtFaces.front()), warning);
        }

        TopoDS_Compound comp;
        BRep_Builder builder;
        builder.MakeCompound(comp);
        for (const TopoDS_Face& f : builtFaces) {
            builder.Add(comp, f);
        }
        return Result<BrepBody>::success(BrepBody(comp), warning);
    } catch (const Standard_Failure& ex) {
        return Result<BrepBody>::failure(
            ErrorCode::InvalidOutput,
            std::string("OCCT profile construction exception: ") + (ex.GetMessageString() ? ex.GetMessageString() : ""));
    }
}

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
            if (!std::isfinite(uv.x) || !std::isfinite(uv.y)) return {};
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
    if (!std::isfinite(region.areaMm2) || region.areaMm2 <= Precision::SquareConfusion()) return {};
    const auto interior = regionInterior(face, props.CentreOfMass(), plane, region.areaMm2);
    if (!interior) return {};
    region.interiorPointUV = plane.projectToUV(fromGpPnt(*interior));
    if (!std::isfinite(region.interiorPointUV.x) || !std::isfinite(region.interiorPointUV.y)) return {};
    const TopoDS_Wire outer = BRepTools::OuterWire(face);
    if (outer.IsNull()) return {};
    region.outerPolygonUV = sampleWireUV(plane, face, outer);
    if (region.outerPolygonUV.size() < 3) return {};
    for (TopExp_Explorer it(face, TopAbs_WIRE); it.More(); it.Next()) {
        const auto hole = TopoDS::Wire(it.Current());
        if (hole.IsSame(outer) || hole.Orientation() == TopAbs_INTERNAL) continue;
        auto polygon = sampleWireUV(plane, face, hole);
        if (polygon.size() < 3) return {};
        region.holePolygonsUV.push_back(std::move(polygon));
    }
    region.planarFace = BrepBody(face);
    return region;
}

// A sketch edge can be split between several bounded regions. Track the pieces,
// ignoring edge traversal for lookup but retaining it in the region key (e.g.
// two half-discs use the same circle and diameter in different directions).
class RegionSources {
    struct Fragment {
        int curveId;
        bool used = false;
    };
    std::unordered_map<TopoDS_Shape, Fragment> fragments;
    std::unordered_map<const Geom_Curve*, int> curveIds;
    std::set<int> usedByGeometry;
    bool unidentified = false;

    static const Geom_Curve* geometry(const TopoDS_Edge& edge) {
        TopLoc_Location location;
        double first, last;
        return BRep_Tool::Curve(edge, location, first, last).get();
    }

    SketchRegionDetails::Boundary boundary(const TopoDS_Wire& wire) {
        SketchRegionDetails::Boundary result;
        for (TopExp_Explorer it(wire, TopAbs_EDGE); it.More(); it.Next()) {
            const auto edge = TopoDS::Edge(it.Current());
            if (edge.Orientation() == TopAbs_INTERNAL || edge.Orientation() == TopAbs_EXTERNAL) continue;
            int id = 0;
            if (auto f = fragments.find(edge.Oriented(TopAbs_FORWARD)); f != fragments.end()) {
                f->second.used = true;
                id = f->second.curveId;
            } else if (auto c = curveIds.find(geometry(edge)); c != curveIds.end()) {
                // FreeBounds can rebuild vertices and copy the edge while
                // preserving the original supporting curve.
                id = c->second;
                usedByGeometry.insert(id);
            } else {
                unidentified = true;
            }
            result.emplace_back(id, edge.Orientation() == TopAbs_REVERSED);
        }
        std::sort(result.begin(), result.end());
        // Moving a circular seam across a split point can change how many
        // fragments represent the same directed source arc.
        result.erase(std::unique(result.begin(), result.end()), result.end());
        return result;
    }

public:
    RegionSources(const ProfileInput& input, BRepAlgoAPI_Splitter* splitter) {
        for (const auto& [id, edge] : input.edges) {
            if (const auto* curve = geometry(edge)) curveIds.emplace(curve, id);
            bool split = false;
            if (splitter) {
                for (const auto& piece : splitter->Modified(edge)) {
                    if (piece.ShapeType() != TopAbs_EDGE) continue;
                    fragments.emplace(piece.Oriented(TopAbs_FORWARD), Fragment{id});
                    split = true;
                }
            }
            if (!split) fragments.emplace(edge.Oriented(TopAbs_FORWARD), Fragment{id});
        }
    }

    void identify(SketchRegionDetails& details) {
        const auto face = TopoDS::Face(details.region.planarFace.shape());
        const auto outer = BRepTools::OuterWire(face);
        auto& key = details.topologyKey;
        key.push_back(boundary(outer));
        for (TopExp_Explorer it(face, TopAbs_WIRE); it.More(); it.Next()) {
            const auto hole = TopoDS::Wire(it.Current());
            if (!hole.IsSame(outer) && hole.Orientation() != TopAbs_INTERNAL) key.push_back(boundary(hole));
        }
        std::sort(key.begin() + 1, key.end());
    }

    std::string warning(bool checkUnused) const {
        int firstUnused = 0;
        if (checkUnused) {
            for (const auto& [piece, fragment] : fragments)
                if (!fragment.used && !usedByGeometry.contains(fragment.curveId) &&
                    (!firstUnused || fragment.curveId < firstUnused)) firstUnused = fragment.curveId;
        }
        std::string message;
        if (firstUnused) message = "Warning: open or unused non-construction geometry (curve ID " +
            std::to_string(firstUnused) + ") excluded from closed regions. Check for missing inner cutouts. ";
        if (unidentified) message += "Warning: some region edges have no source curve ID. ";
        return message;
    }
};

} // namespace

Result<BrepBody> SketchSolverAndTools::buildProfileFaceOrWire(const Sketch& sketch, bool requireClosedFace) {
    return buildProfile(sketch, requireClosedFace);
}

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

Result<std::vector<SketchRegionDetails>> SketchSolverAndTools::analyzeClosedRegions(const Sketch& sketch) {
    using Analysis = Result<std::vector<SketchRegionDetails>>;
    std::vector<SketchRegionDetails> regions;
    ProfileInput input;
    std::string warning;
    auto collect = [&](const TopoDS_Shape& shape, const std::vector<gp_Pnt>& corners,
                       BRepAlgoAPI_Splitter* splitter) {
        RegionSources sources(input, splitter);
        bool invalid = false;
        for (TopExp_Explorer it(shape, TopAbs_FACE); it.More(); it.Next()) {
            const auto face = TopoDS::Face(it.Current());
            const bool exterior = std::any_of(corners.begin(), corners.end(), [&](const gp_Pnt& p) {
                const auto state = BRepClass_FaceClassifier(face, p, 1e-6).State();
                return state == TopAbs_IN || state == TopAbs_ON;
            });
            if (exterior) continue;
            if (auto region = describeRegion(sketch.plane(), face)) {
                regions.push_back({std::move(*region), {}});
                sources.identify(regions.back());
            } else {
                invalid = true;
            }
        }
        if (invalid) warning += "Warning: some bounded faces could not be represented as sketch regions. ";
        warning += sources.warning(splitter != nullptr);
    };
    try {
        input = profileEdges(sketch, true);
        if (input.edges.empty())
            return Analysis::failure(ErrorCode::InvalidInput, input.warning + "No valid non-construction profile curves");
        warning = input.warning;
        const gp_Pln plane = sketchPlane(sketch.plane());
        gp_Trsf toUV;
        toUV.SetTransformation(plane.Position());
        Bnd_Box bounds;
        NCollection_List<TopoDS_Shape> tools;
        for (const auto& [id, edge] : input.edges) {
            tools.Append(edge);
            BRepBndLib::AddOptimal(edge.Moved(TopLoc_Location(toUV)), bounds, false, false);
        }
        if (bounds.IsVoid()) return Analysis::failure(ErrorCode::InvalidInput, "Empty profile bounds");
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
        splitter.SetNonDestructive(true);
        splitter.SetToFillHistory(true);
        splitter.SetFuzzyValue(1e-4);
        splitter.Build();
        if (splitter.IsDone() && !splitter.Shape().IsNull()) {
            std::vector<gp_Pnt> corners;
            for (double u : {u0 + 1e-3, u1 - 1e-3})
                for (double v : {v0 + 1e-3, v1 - 1e-3})
                    corners.push_back(toGpPnt(sketch.plane().toWorld({u, v})));
            collect(splitter.Shape(), corners, &splitter);
        }
    } catch (const Standard_Failure&) { regions.clear(); }
    if (regions.empty()) {
        try {
            const auto profile = buildProfile(sketch, true, &input);
            if (!profile.ok()) return Analysis::failure(profile.code, profile.message);
            warning = profile.message;
            collect(profile.value->shape(), {}, nullptr);
        } catch (const Standard_Failure& ex) {
            return Analysis::failure(ErrorCode::InvalidOutput,
                ex.GetMessageString() ? ex.GetMessageString() : "Failed to extract closed sketch regions");
        }
    }
    if (regions.empty()) return Analysis::failure(ErrorCode::InvalidOutput, warning + "No usable closed sketch region");
    // Keep dense one-based ordinals for existing feature and viewport callers.
    // New independent contours have higher source IDs regardless of position.
    auto tieBreak = [](const SketchClosedRegion& r) {
        return std::tuple(std::round(r.interiorPointUV.x * 1e7), std::round(r.interiorPointUV.y * 1e7),
                          r.areaMm2, r.interiorPointUV.x, r.interiorPointUV.y);
    };
    std::sort(regions.begin(), regions.end(), [&](const auto& a, const auto& b) {
        if (a.topologyKey != b.topologyKey) return a.topologyKey < b.topologyKey;
        return tieBreak(a.region) < tieBreak(b.region);
    });
    for (size_t i = 0; i < regions.size(); ++i) regions[i].region.regionId = static_cast<int>(i + 1);
    return Analysis::success(std::move(regions), warning);
}

std::vector<SketchClosedRegion> SketchSolverAndTools::extractClosedRegions(const Sketch& sketch) {
    auto analysis = analyzeClosedRegions(sketch);
    if (!analysis.ok()) return {};
    // This legacy vector-only API has no Result.message channel. Preserve
    // the warning even for callers that only request the selectable regions.
    if (!analysis.message.empty()) Message::SendWarning(analysis.message.c_str());
    std::vector<SketchClosedRegion> regions;
    regions.reserve(analysis.value->size());
    for (auto& details : *analysis.value) regions.push_back(std::move(details.region));
    return regions;
}

Result<BrepBody> SketchSolverAndTools::buildRegionProfileFace(const Sketch& sketch,
                                                             const std::vector<int>& oneBasedRegionIds) {
    if (oneBasedRegionIds.empty()) return buildProfileFaceOrWire(sketch, true);
    const auto analysis = analyzeClosedRegions(sketch);
    if (!analysis.ok()) return Result<BrepBody>::failure(analysis.code, analysis.message);
    const auto& regions = *analysis.value;
    const std::set<int> ids(oneBasedRegionIds.begin(), oneBasedRegionIds.end());
    if (*ids.begin() < 1 || *ids.rbegin() > static_cast<int>(regions.size()))
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Selected sketch region no longer exists");
    if (ids.size() == 1)
        return Result<BrepBody>::success(regions[*ids.begin() - 1].region.planarFace, analysis.message);
    try {
        NCollection_List<TopoDS_Shape> arguments, tools;
        for (int id : ids)
            (arguments.IsEmpty() ? arguments : tools).Append(regions[id - 1].region.planarFace.shape());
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
        return Result<BrepBody>::success(BrepBody(faces.More() ? shape : first), analysis.message);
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
