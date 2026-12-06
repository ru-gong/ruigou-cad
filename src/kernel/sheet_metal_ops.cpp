#include "ugnx/kernel/sheet_metal_ops.h"
#include "ugnx/kernel/modeling_ops.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepBndLib.hxx>
#include <BRepClass_FaceClassifier.hxx>
#include <Bnd_Box.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_GTransform.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepLib.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRepTools.hxx>
#include <BRepTools_WireExplorer.hxx>
#include <BRep_Tool.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GC_MakeArcOfCircle.hxx>
#include <GProp_GProps.hxx>
#include <GeomAbs_CurveType.hxx>
#include <Geom_Curve.hxx>
#include <Geom_Plane.hxx>
#include <Geom_Surface.hxx>
#include <Geom_TrimmedCurve.hxx>
#include <Geom_CylindricalSurface.hxx>
#include <GeomConvert.hxx>
#include <Geom_BSplineCurve.hxx>
#include <Geom2d_BSplineCurve.hxx>
#include <NCollection_IndexedMap.hxx>
#include <NCollection_IndexedDataMap.hxx>
#include <NCollection_List.hxx>
#include <Precision.hxx>
#include <ShapeUpgrade_UnifySameDomain.hxx>
#include <Standard_Failure.hxx>
#include <TopAbs_Orientation.hxx>
#include <TopAbs_ShapeEnum.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <TopoDS_Wire.hxx>
#include <gp_Ax2.hxx>
#include <gp_Ax3.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Vec.hxx>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <numbers>
#include <sstream>
#include <stdexcept>

namespace ugnx {

namespace {

using ShapeList = NCollection_List<TopoDS_Shape>;

constexpr double kPi = std::numbers::pi;

inline gp_Pnt toGpPnt(const Vec3& v) noexcept {
    return gp_Pnt(v.x, v.y, v.z);
}

inline gp_Vec toGpVec(const Vec3& v) noexcept {
    return gp_Vec(v.x, v.y, v.z);
}

inline gp_Dir toGpDir(const Vec3& v) {
    const Vec3 n = v.normalized();
    return gp_Dir(n.x, n.y, n.z);
}

inline Vec3 toVec3(const gp_Pnt& p) noexcept {
    return {p.X(), p.Y(), p.Z()};
}

inline gp_Ax2 toGpAx2(const CoordinateSystem& cs) {
    return gp_Ax2(toGpPnt(cs.origin), toGpDir(cs.zAxis), toGpDir(cs.xAxis));
}

TopoDS_Shape unifySheetMetal(const TopoDS_Shape& s) {
    if (s.IsNull()) {
        return s;
    }
    try {
        ShapeUpgrade_UnifySameDomain unifier(s, true, true, false);
        unifier.SetLinearTolerance(1e-4);
        unifier.SetAngularTolerance(1e-3);
        unifier.Build();
        if (!unifier.Shape().IsNull()) {
            return unifier.Shape();
        }
    } catch (const Standard_Failure&) {
    }
    return s;
}

double signedArea2D(const std::vector<Vec2>& pts) noexcept {
    if (pts.size() < 3) {
        return 0.0;
    }
    double a = 0.0;
    for (std::size_t i = 0; i < pts.size(); ++i) {
        const Vec2& p0 = pts[i];
        const Vec2& p1 = pts[(i + 1) % pts.size()];
        a += (p0.x * p1.y - p1.x * p0.y);
    }
    return 0.5 * a;
}

std::vector<Vec2> ensureCCWPolygon(const std::vector<Vec2>& raw) {
    std::vector<Vec2> clean;
    clean.reserve(raw.size());
    for (const Vec2& p : raw) {
        if (clean.empty() || (p - clean.back()).length() > 1e-6) {
            clean.push_back(p);
        }
    }
    if (clean.size() >= 2 && (clean.front() - clean.back()).length() <= 1e-6) {
        clean.pop_back();
    }
    if (signedArea2D(clean) < 0.0) {
        std::reverse(clean.begin(), clean.end());
    }
    return clean;
}

Vec2 polygonCentroid2D(const std::vector<Vec2>& pts) noexcept {
    if (pts.empty()) {
        return {};
    }
    Vec2 sum{0.0, 0.0};
    for (const Vec2& p : pts) {
        sum = sum + p;
    }
    return sum / static_cast<double>(pts.size());
}

struct ResolvedFlangeEdge {
    Vec2 p0;
    Vec2 p1;
    Vec2 edgeDir;    // Unit vector p0 -> p1
    Vec2 outwardDir; // Unit vector in UV pointing away from base tab
};

bool resolveFlangeEdgeUV(
    const std::vector<Vec2>& ccwTab,
    const FlangeSpec& flange,
    ResolvedFlangeEdge& out) {
    if (ccwTab.size() < 3) {
        return false;
    }

    const Vec2 tabCenter = polygonCentroid2D(ccwTab);
    Vec2 a = flange.edgeStartUV;
    Vec2 b = flange.edgeEndUV;

    if ((b - a).length() <= 1e-4) {
        // Resolve by edgeSideIndex (0=+X, 1=+Y, 2=-X, 3=-Y for axis-aligned 4-sided tab, or segment index)
        const std::size_t n = ccwTab.size();
        int chosenSeg = -1;

        if (n == 4 && flange.edgeSideIndex >= 0 && flange.edgeSideIndex < 4) {
            const Vec2 targetNormals[4] = {
                {1.0, 0.0},  // 0 = +X
                {0.0, 1.0},  // 1 = +Y
                {-1.0, 0.0}, // 2 = -X
                {0.0, -1.0}, // 3 = -Y
            };
            const Vec2 wantN = targetNormals[flange.edgeSideIndex];
            double bestDot = -2.0;
            for (std::size_t i = 0; i < n; ++i) {
                const Vec2 seg = (ccwTab[(i + 1) % n] - ccwTab[i]).normalized();
                const Vec2 outN{seg.y, -seg.x};
                const double d = outN.dot(wantN);
                if (d > bestDot) {
                    bestDot = d;
                    chosenSeg = static_cast<int>(i);
                }
            }
        }

        if (chosenSeg < 0) {
            const int idx = ((flange.edgeSideIndex % static_cast<int>(n)) + static_cast<int>(n)) % static_cast<int>(n);
            chosenSeg = idx;
        }

        a = ccwTab[static_cast<std::size_t>(chosenSeg)];
        b = ccwTab[static_cast<std::size_t>((chosenSeg + 1) % n)];
    }

    const double len = (b - a).length();
    if (len <= 1e-4) {
        return false;
    }

    Vec2 dir = (b - a) / len;
    Vec2 outN{dir.y, -dir.x};
    const Vec2 mid = (a + b) * 0.5;
    bool reverse = (mid - tabCenter).dot(outN) < 0.0;
    // A concave perimeter can have its centroid on the exterior side of
    // a reentrant edge. Use the actual polygon winding at a boundary hinge.
    for (size_t i = 0; i < ccwTab.size(); ++i) {
        const Vec2 side = ccwTab[(i + 1) % ccwTab.size()] - ccwTab[i];
        const double u = (mid - ccwTab[i]).dot(side) / side.lengthSq();
        if (u >= 0 && u <= 1 && (mid - ccwTab[i] - side*u).length() < 1e-4 &&
            std::abs(side.normalized().dot(dir)) > 0.99999) {
            reverse = side.dot(dir) < 0;
            break;
        }
    }
    if (reverse) {
        std::swap(a, b);
        dir = -dir;
        outN = -outN;
    }

    out.p0 = a;
    out.p1 = b;
    out.edgeDir = dir;
    out.outwardDir = outN;
    return true;
}

void computeFlangeSetbackAndLeg(
    const FlangeSpec& flange,
    double R,
    double T,
    double& outSTan1,
    double& outStraightLeg) {
    const double alpha = std::min(std::abs(flange.bendAngleDeg) * kPi / 180.0, 0.98 * kPi);
    const double halfTan = std::tan(0.5 * alpha);

    switch (flange.inset) {
        case FlangeInsetMode::BendOutside:
            outSTan1 = 0.0;
            outStraightLeg = std::max(0.5, flange.lengthMm);
            break;
        case FlangeInsetMode::MaterialOutside:
            outSTan1 = -R * halfTan;
            outStraightLeg = std::max(0.5, flange.lengthMm - (R + T) * halfTan);
            break;
        case FlangeInsetMode::MaterialInside:
            outSTan1 = -(R + T) * halfTan;
            outStraightLeg = std::max(0.5, flange.lengthMm - (R + T) * halfTan);
            break;
    }
}

// 2D Constant-Thickness Sheet-Metal Cross-Section Ribbon Builder in (s, z) plane, mapped onto sectionCsys
class SheetRibbonBuilder2D {
public:
    SheetRibbonBuilder2D(const CoordinateSystem& sectionCsys, double thickness, Vec2 startCenter, Vec2 startTangent)
        : csys_(sectionCsys),
          halfT_(0.5 * thickness),
          pos_(startCenter),
          tan_(startTangent.normalized()) {
        const Vec2 leftN = leftNormal(tan_);
        startLeft_ = pos_ + leftN * halfT_;
        startRight_ = pos_ - leftN * halfT_;
        curLeft_ = startLeft_;
        curRight_ = startRight_;
    }

    void addStraight(double length) {
        if (length <= 1e-6) {
            return;
        }
        const Vec2 nextPos = pos_ + tan_ * length;
        const Vec2 leftN = leftNormal(tan_);
        const Vec2 nextLeft = nextPos + leftN * halfT_;
        const Vec2 nextRight = nextPos - leftN * halfT_;

        leftEdges_.push_back(BRepBuilderAPI_MakeEdge(to3D(curLeft_), to3D(nextLeft)).Edge());
        rightEdgesForward_.push_back(BRepBuilderAPI_MakeEdge(to3D(nextRight), to3D(curRight_)).Edge());

        pos_ = nextPos;
        curLeft_ = nextLeft;
        curRight_ = nextRight;
    }

    // signedAngleRad > 0 turns LEFT (+Z when moving +s), signedAngleRad < 0 turns RIGHT (-Z when moving +s)
    void addArc(double signedAngleRad, double innerRadius) {
        if (std::abs(signedAngleRad) <= 1e-5) {
            return;
        }
        const double rIn = std::max(0.05, innerRadius);
        const double rMid = rIn + halfT_;
        const Vec2 leftN = leftNormal(tan_);

        const bool turnLeft = (signedAngleRad > 0.0);
        const Vec2 center = turnLeft ? (pos_ + leftN * rMid) : (pos_ - leftN * rMid);
        const double rLeft = turnLeft ? rIn : (rIn + 2.0 * halfT_);
        const double rRight = turnLeft ? (rIn + 2.0 * halfT_) : rIn;

        const Vec2 radialFromCenter0 = turnLeft ? (-leftN) : leftN;
        auto rotate2D = [](const Vec2& v, double ang) noexcept -> Vec2 {
            const double c = std::cos(ang);
            const double s = std::sin(ang);
            return {v.x * c - v.y * s, v.x * s + v.y * c};
        };

        const Vec2 radialMid = rotate2D(radialFromCenter0, 0.5 * signedAngleRad);
        const Vec2 radialEnd = rotate2D(radialFromCenter0, signedAngleRad);
        const Vec2 nextTan = rotate2D(tan_, signedAngleRad).normalized();
        const Vec2 nextLeftN = leftNormal(nextTan);

        const Vec2 nextPos = center + radialEnd * rMid;
        const Vec2 midPos = center + radialMid * rMid;
        const Vec2 midLeftN = leftNormal(rotate2D(tan_, 0.5 * signedAngleRad).normalized());

        const Vec2 midLeft = midPos + midLeftN * halfT_;
        const Vec2 nextLeft = nextPos + nextLeftN * halfT_;

        const Vec2 midRight = midPos - midLeftN * halfT_;
        const Vec2 nextRight = nextPos - nextLeftN * halfT_;
        (void)rLeft;
        (void)rRight;

        GC_MakeArcOfCircle arcLeft(to3D(curLeft_), to3D(midLeft), to3D(nextLeft));
        GC_MakeArcOfCircle arcRight(to3D(nextRight), to3D(midRight), to3D(curRight_));

        if (arcLeft.IsDone() && arcRight.IsDone()) {
            leftEdges_.push_back(BRepBuilderAPI_MakeEdge(arcLeft.Value()).Edge());
            rightEdgesForward_.push_back(BRepBuilderAPI_MakeEdge(arcRight.Value()).Edge());
        } else {
            leftEdges_.push_back(BRepBuilderAPI_MakeEdge(to3D(curLeft_), to3D(nextLeft)).Edge());
            rightEdgesForward_.push_back(BRepBuilderAPI_MakeEdge(to3D(nextRight), to3D(curRight_)).Edge());
        }

        pos_ = nextPos;
        tan_ = nextTan;
        curLeft_ = nextLeft;
        curRight_ = nextRight;
    }

    TopoDS_Face buildClosedFace() const {
        if (leftEdges_.empty()) {
            return {};
        }
        BRepBuilderAPI_MakeWire mw;
        for (const TopoDS_Edge& e : leftEdges_) {
            mw.Add(e);
        }
        // End cap: curLeft_ -> curRight_
        mw.Add(BRepBuilderAPI_MakeEdge(to3D(curLeft_), to3D(curRight_)).Edge());
        // Right boundary backward: curRight_ -> startRight_
        for (auto it = rightEdgesForward_.rbegin(); it != rightEdgesForward_.rend(); ++it) {
            mw.Add(*it);
        }
        // Start cap: startRight_ -> startLeft_
        mw.Add(BRepBuilderAPI_MakeEdge(to3D(startRight_), to3D(startLeft_)).Edge());

        if (!mw.IsDone()) {
            return {};
        }
        BRepBuilderAPI_MakeFace mf(gp_Pln(gp_Ax3(toGpPnt(csys_.origin), toGpDir(csys_.zAxis), toGpDir(csys_.xAxis))), mw.Wire(), true);
        return mf.IsDone() ? mf.Face() : TopoDS_Face();
    }

private:
    static Vec2 leftNormal(const Vec2& t) noexcept {
        return {-t.y, t.x};
    }

    gp_Pnt to3D(const Vec2& uv) const noexcept {
        return toGpPnt(csys_.toWorld(uv, 0.0));
    }

    CoordinateSystem csys_;
    double halfT_ = 0.75;
    Vec2 pos_;
    Vec2 tan_;
    Vec2 startLeft_, startRight_;
    Vec2 curLeft_, curRight_;
    std::vector<TopoDS_Edge> leftEdges_;
    std::vector<TopoDS_Edge> rightEdgesForward_;
};

TopoDS_Shape makeBoxFromUVRect(
    const CoordinateSystem& basePlane,
    const Vec2& originUV,
    const Vec2& uAxis2D,
    const Vec2& vAxis2D,
    double uMin,
    double uMax,
    double vMin,
    double vMax,
    double zMin,
    double zMax) {
    const std::vector<Vec2> loop = {
        originUV + uAxis2D * uMin + vAxis2D * vMin,
        originUV + uAxis2D * uMax + vAxis2D * vMin,
        originUV + uAxis2D * uMax + vAxis2D * vMax,
        originUV + uAxis2D * uMin + vAxis2D * vMax,
    };
    CoordinateSystem shiftedPlane = basePlane;
    shiftedPlane.origin = basePlane.origin + basePlane.zAxis * zMin;
    auto fRes = ModelingOps::makePlanarProfileFace(shiftedPlane, {loop});
    if (!fRes.ok()) {
        return {};
    }
    BRepPrimAPI_MakePrism prism(fRes.value->shape(), toGpVec(basePlane.zAxis * (zMax - zMin)), true);
    return prism.IsDone() ? prism.Shape() : TopoDS_Shape();
}

std::vector<Vec2> discretizeWireToUV(const TopoDS_Wire& wire, const CoordinateSystem& plane) {
    std::vector<Vec2> pts;
    for (BRepTools_WireExplorer wexp(wire); wexp.More(); wexp.Next()) {
        const TopoDS_Edge& edge = wexp.Current();
        if (BRep_Tool::Degenerated(edge)) {
            continue;
        }
        const bool rev = (wexp.Orientation() == TopAbs_REVERSED);
        BRepAdaptor_Curve c(edge);
        std::vector<Vec3> edgePts;

        if (c.GetType() == GeomAbs_Line) {
            edgePts.push_back(toVec3(c.Value(c.FirstParameter())));
            edgePts.push_back(toVec3(c.Value(c.LastParameter())));
        } else {
            GCPnts_QuasiUniformDeflection disc(c, 0.02);
            if (disc.IsDone() && disc.NbPoints() >= 2) {
                for (int i = 1; i <= disc.NbPoints(); ++i) {
                    edgePts.push_back(toVec3(disc.Value(i)));
                }
            } else {
                const double u0 = c.FirstParameter();
                const double u1 = c.LastParameter();
                for (int i = 0; i <= 24; ++i) {
                    edgePts.push_back(toVec3(c.Value(u0 + (u1 - u0) * (i / 24.0))));
                }
            }
        }

        if (rev) {
            std::reverse(edgePts.begin(), edgePts.end());
        }
        for (const Vec3& wp : edgePts) {
            const Vec2 uv = plane.projectToUV(wp);
            if (pts.empty() || (uv - pts.back()).length() > 1e-4) {
                pts.push_back(uv);
            }
        }
    }
    if (pts.size() >= 2 && (pts.front() - pts.back()).length() > 1e-4) {
        pts.push_back(pts.front());
    }
    return pts;
}


// Material geometry is measured at the mid-thickness surface. Only development
// uses the neutral radius, so a replayed straight bend consumes exactly its BA.
constexpr double geomTol = 1e-6;

Vec3 planeVector(const CoordinateSystem& cs, Vec2 v) {
    return cs.xAxis * v.x + cs.yAxis * v.y;
}

template<class BooleanOp>
TopoDS_Shape combine(const TopoDS_Shape& a, const TopoDS_Shape& b) {
    ShapeList arguments, tools;
    arguments.Append(a);
    tools.Append(b);
    BooleanOp op;
    op.SetArguments(arguments);
    op.SetTools(tools);
    op.SetNonDestructive(true);
    op.SetFuzzyValue(geomTol);
    op.Build();
    if (!op.IsDone() || op.HasErrors() || op.Shape().IsNull())
        throw std::runtime_error("Sheet-metal Boolean operation failed");
    return op.Shape();
}

TopoDS_Face sectionAt(Vec3 a, Vec3 b, Vec3 normal, double thickness) {
    const Vec3 h = normal * (0.5 * thickness);
    BRepBuilderAPI_MakePolygon polygon;
    for (Vec3 p : {a - h, b - h, b + h, a + h}) polygon.Add(toGpPnt(p));
    polygon.Close();
    return BRepBuilderAPI_MakeFace(polygon.Wire()).Face();
}

TopoDS_Shape placed(const TopoDS_Shape& shape, const RigidTransform& xf) {
    gp_Trsf t;
    const auto& r = xf.rot;
    t.SetValues(r[0], r[1], r[2], xf.trans.x, r[3], r[4], r[5], xf.trans.y,
                r[6], r[7], r[8], xf.trans.z);
    return BRepBuilderAPI_Transform(shape, t, false).Shape();
}

struct SketchFold {
    Vec2 line, along, across;
    double setback, allowance, angle;
    std::vector<std::pair<Vec2, Vec2>> spans;
    RigidTransform support, move;
    Vec2 flatShift;
    bool folded;

    double distance(Vec2 p) const { return (p - line).dot(across); }
};

// Intersections are paired by the even/odd rule, including separate chords of
// concave tabs. Half-open edge intervals count a shared vertex exactly once.
std::vector<std::pair<Vec2, Vec2>> lineSpans(const std::vector<Vec2>& tab, Vec2 origin, Vec2 along) {
    std::vector<double> hits;
    for (size_t i = 0; i < tab.size(); ++i) {
        Vec2 a = tab[i] - origin, b = tab[(i + 1) % tab.size()] - origin;
        const double da = along.cross(a), db = along.cross(b);
        if ((da > 0) != (db > 0))
            hits.push_back((a + (b - a) * (da / (da - db))).dot(along));
    }
    std::sort(hits.begin(), hits.end());
    std::vector<std::pair<Vec2, Vec2>> spans;
    for (size_t i = 1; i < hits.size(); i += 2)
        if (hits[i] - hits[i-1] > geomTol)
            spans.emplace_back(origin + along * hits[i-1], origin + along * hits[i]);
    return spans;
}

std::vector<std::pair<Vec2,Vec2>> materialSpans(const SheetMetalPartModel& m,
        const std::vector<Vec2>& tab, Vec2 origin, Vec2 along) {
    auto spans = lineSpans(tab,origin,along);
    for (const auto& hole : m.cutouts) {
        if (hole.diameterOrWidthMm <= 1e-4) continue;
        double first, last;
        const double halfWidth = hole.diameterOrWidthMm/2;
        if (hole.circular) {
            Vec2 center = hole.centerUV-origin;
            double perpendicular = along.cross(center);
            if (std::abs(perpendicular) >= halfWidth) continue;
            double halfChord = std::sqrt(halfWidth*halfWidth-perpendicular*perpendicular);
            first = center.dot(along)-halfChord;
            last = center.dot(along)+halfChord;
        } else {
            const double halfHeight = std::max(1e-3,hole.heightMm)/2;
            const auto c = hole.centerUV;
            auto chord = lineSpans({c+Vec2{-halfWidth,-halfHeight},c+Vec2{halfWidth,-halfHeight},
                                    c+Vec2{halfWidth,halfHeight},c+Vec2{-halfWidth,halfHeight}},origin,along);
            if (chord.empty()) continue;
            first = (chord.front().first-origin).dot(along);
            last = (chord.front().second-origin).dot(along);
        }
        std::vector<std::pair<Vec2,Vec2>> remaining;
        for (const auto& [a,b] : spans) {
            double low = (a-origin).dot(along), high = (b-origin).dot(along);
            if (low < std::min(first,high)-geomTol)
                remaining.emplace_back(a,origin+along*std::min(first,high));
            if (std::max(last,low) < high-geomTol)
                remaining.emplace_back(origin+along*std::max(last,low),b);
        }
        spans = std::move(remaining);
    }
    return spans;
}

struct Placement {
    RigidTransform world;
    Vec2 flatShift;
};

Placement placementAt(const std::vector<SketchFold>& folds, Vec2 p, size_t first = 0) {
    Placement pose;
    for (size_t i = first; i < folds.size(); ++i) {
        const auto& fold = folds[i];
        if (fold.distance(p) > fold.setback - geomTol) {
            pose.world = fold.move.compose(pose.world);
            pose.flatShift = pose.flatShift + fold.flatShift;
        }
    }
    return pose;
}

enum BendKind { MainBend, JogIn, JogOut, HemBend, SketchBend };
struct Operation {
    int owner;
    BendKind kind;
    BendSequenceStep step;
};

struct BendPlan {
    std::vector<Operation> operations;
    std::vector<std::array<int, 4>> flangeSteps;
    std::vector<int> sketchSteps;
    std::vector<SketchFold> sketches;
};

double jogAngle(const FlangeSpec& f, double midRadius) {
    // Very shallow steps use two tangent arcs without a negative web length.
    const double a = std::acos(std::clamp(1.0 - std::abs(f.jogOffsetMm) / (2 * midRadius), -1.0, 1.0));
    return std::copysign(std::min(kPi / 4, a) * 180.0 / kPi, f.jogOffsetMm);
}

BendPlan planBends(const SheetMetalPartModel& m, const std::vector<Vec2>& tab) {
    const double t = m.prefs.thicknessMm, r = std::max(0.1, m.prefs.innerBendRadiusMm);
    const double k = std::clamp(m.prefs.neutralKFactor, 0.0, 1.0);
    if (!(t > 1e-4) || !std::isfinite(t) || !std::isfinite(m.prefs.neutralKFactor) ||
        !std::isfinite(m.prefs.innerBendRadiusMm) || tab.size() < 3)
        throw std::invalid_argument("Invalid bend preferences or base tab");
    BendPlan plan;
    plan.flangeSteps.resize(m.flanges.size());
    plan.sketchSteps.resize(m.sketchedBends.size());
    std::vector<int> depth(m.flanges.size(), 1);
    auto add = [&](int i, BendKind kind, std::string id, int generation, double angle, double radius) {
        BendSequenceStep s;
        s.bendId = std::move(id);
        s.generationDepth = generation;
        s.bendAngleDeg = angle;
        s.innerRadiusMm = radius;
        s.kFactor = k;
        s.bendAllowanceMm = SheetMetalOps::computeBendAllowance(angle, radius, t, k);
        s.bendDeductionMm = SheetMetalOps::computeBendDeduction(angle, radius, t, k);
        s.directionLabel = angle > 0 ? "UP (上折)" : "DOWN (下折)";
        plan.operations.push_back({i, kind, std::move(s)});
    };
    for (int i = 0; i < static_cast<int>(m.flanges.size()); ++i) {
        const auto& f = m.flanges[i];
        if (f.parentFlangeIndex < -1 || f.parentFlangeIndex >= i ||
            (f.parentFlangeIndex >= 0 && (f.parentEdgeSlot < 0 || f.parentEdgeSlot > 2)))
            throw std::invalid_argument("A child flange requires a tip or side edge on an earlier flange");
        if (!std::isfinite(f.bendAngleDeg) || std::abs(f.bendAngleDeg) > 180 ||
            !std::isfinite(f.lengthMm) || !std::isfinite(f.widthRatio) ||
            !std::isfinite(f.jogOffsetMm) || !std::isfinite(f.hemLengthMm))
            throw std::invalid_argument("Invalid flange dimensions");
        if (f.parentFlangeIndex >= 0) depth[i] = depth[f.parentFlangeIndex] + 1;
        std::string id = f.id.empty() ? "flange_" + std::to_string(i+1) : f.id;
        if (f.hasHem && f.hemLengthMm > geomTol)
            add(i, HemBend, id + ".hem", depth[i], std::copysign(180., f.bendAngleDeg), std::max(0.3, 0.35*t));
        if (f.hasJog && std::abs(f.jogOffsetMm) > geomTol) {
            const double angle = jogAngle(f, r + t/2);
            add(i, JogOut, id + ".jog2", depth[i], -angle, r);
            add(i, JogIn, id + ".jog1", depth[i], angle, r);
        }
        if (std::abs(f.bendAngleDeg) > geomTol) add(i, MainBend, id, depth[i], f.bendAngleDeg, r);
    }
    for (int i = 0; i < static_cast<int>(m.sketchedBends.size()); ++i) {
        double angle = m.sketchedBends[i].bendAngleDeg;
        if (!std::isfinite(angle) || std::abs(angle) <= geomTol || std::abs(angle) >= 180)
            throw std::invalid_argument("Sketched bend angle must be between zero and 180 degrees in magnitude");
        add(i, SketchBend, "sketch_" + std::to_string(i+1), 1, angle, r);
    }
    std::stable_sort(plan.operations.begin(), plan.operations.end(), [](const Operation& a, const Operation& b) {
        return a.step.generationDepth > b.step.generationDepth;
    });
    int number = 0;
    for (auto& op : plan.operations) {
        op.step.stepNumber = ++number;
        if (op.kind == SketchBend) plan.sketchSteps[op.owner] = number;
        else plan.flangeSteps[op.owner][op.kind] = number;
    }
    for (int i = 0; i < static_cast<int>(m.sketchedBends.size()); ++i) {
        const auto& s = m.sketchedBends[i];
        if (!((s.lineEndUV - s.lineStartUV).length() > geomTol))
            throw std::invalid_argument("Sketched bend needs two distinct points");
        SketchFold fold{};
        fold.line = s.lineStartUV;
        fold.along = (s.lineEndUV - fold.line).normalized();
        fold.across = Vec2{-fold.along.y, fold.along.x} * (s.bendPositiveSide ? 1. : -1.);
        fold.spans = materialSpans(m, tab, fold.line, fold.along);
        fold.angle = s.bendAngleDeg * kPi / 180;
        const double midR = r + t/2;
        fold.setback = midR * std::tan(std::abs(fold.angle)/2);
        if (fold.spans.empty() || lineSpans(tab, fold.line + fold.across*fold.setback, fold.along).empty() ||
            lineSpans(tab, fold.line - fold.across*fold.setback, fold.along).empty())
            throw std::invalid_argument("Sketched bend must cross material on both sides of its tangent zone");
        double length = 0;
        for (const auto& [a,b] : fold.spans) {
            length += (b-a).length();
            for (const auto& prior : plan.sketches) {
                double da = prior.distance(a), db = prior.distance(b);
                const double clearance = prior.setback + fold.setback * std::abs(fold.across.dot(prior.across));
                if (std::min(da,db) < clearance && std::max(da,db) > -clearance)
                    throw std::invalid_argument("Sketched bend zones intersect on the base tab");
            }
        }
        auto& step = plan.operations[plan.sketchSteps[i]-1].step;
        step.bendLengthMm = length;
        fold.allowance = step.bendAllowanceMm;
        fold.flatShift = fold.across * (fold.allowance - 2*fold.setback);
        fold.folded = !m.currentlyUnbent && (m.activeBendReplayStep < 0 || step.stepNumber <= m.activeBendReplayStep);
        fold.support = placementAt(plan.sketches, fold.spans.front().first).world;
        const Vec3 out = planeVector(m.basePlane, fold.across), n = m.basePlane.zAxis;
        RigidTransform local = RigidTransform::translation(planeVector(m.basePlane, fold.flatShift));
        if (fold.folded) {
            const Vec3 axis = out.cross(n);
            const Vec3 start = m.basePlane.toWorld(fold.line-fold.across*fold.setback,t/2);
            const Vec3 center = start + n * std::copysign(midR, fold.angle);
            local = RigidTransform::axisAngle(center,axis,fold.angle)
                .compose(RigidTransform::translation(out * (-2*fold.setback)));
        }
        fold.move = fold.support.compose(local).compose(fold.support.inverse());
        plan.sketches.push_back(std::move(fold));
    }
    return plan;
}

struct Attachment {
    Vec3 a, b, outward, normal;
    Vec2 flatA, flatB, flatOut;
};

struct BuiltFlangePose {
    Attachment tip;
    Vec3 legStart;
    Vec2 flatLegStart;

    Attachment edge(int slot) const {
        if (slot == 0) return tip;
        Vec3 width = tip.b-tip.a;
        Vec2 flatWidth = tip.flatB-tip.flatA;
        if (slot == 1)
            return {legStart, tip.a, -width.normalized(), tip.normal,
                    flatLegStart, tip.flatA, -flatWidth.normalized()};
        return {tip.b, legStart+width, width.normalized(), tip.normal,
                tip.flatB, flatLegStart+flatWidth, flatWidth.normalized()};
    }
};

Attachment attachment(const SheetMetalPartModel& m, const std::vector<Vec2>& tab, const BendPlan& plan,
                      const std::vector<BuiltFlangePose>& poses, const FlangeSpec& f) {
    if (f.parentFlangeIndex >= 0) return poses.at(f.parentFlangeIndex).edge(f.parentEdgeSlot);
    ResolvedFlangeEdge e;
    if (!resolveFlangeEdgeUV(tab, f, e)) throw std::invalid_argument("Degenerate flange hinge");
    const Vec2 mid = (e.p0 + e.p1) / 2;
    const Vec2 halfWidth = (e.p1 - e.p0) * (0.5 * std::clamp(f.widthRatio, 0.05, 1.0));
    for (const auto& fold : plan.sketches) {
        double a = fold.distance(mid-halfWidth), b = fold.distance(mid+halfWidth);
        if (std::min(a,b) < fold.setback-geomTol && std::max(a,b) > -fold.setback+geomTol)
            throw std::invalid_argument("Flange hinge crosses a sketched bend zone");
    }
    auto p = placementAt(plan.sketches, mid);
    const double halfT = m.prefs.thicknessMm/2;
    return {p.world.applyPoint(m.basePlane.toWorld(e.p0,halfT)), p.world.applyPoint(m.basePlane.toWorld(e.p1,halfT)),
            p.world.applyVector(planeVector(m.basePlane,e.outwardDir)), p.world.applyVector(m.basePlane.zAxis),
            e.p0+p.flatShift, e.p1+p.flatShift, e.outwardDir};
}

FlatPatternBendLine bendLine(Vec2 a, Vec2 b, Vec2 offset, const BendSequenceStep& step) {
    FlatPatternBendLine line;
    line.tan1StartMm = a;
    line.tan1EndMm = b;
    line.startMm = a + offset/2;
    line.endMm = b + offset/2;
    line.tan2StartMm = a + offset;
    line.tan2EndMm = b + offset;
    line.bendAngleDeg = step.bendAngleDeg;
    line.innerRadiusMm = step.innerRadiusMm;
    std::ostringstream label;
    label << (step.bendAngleDeg > 0 ? "UP " : "DOWN ") << std::fixed << std::setprecision(1)
          << std::abs(step.bendAngleDeg) << "° R" << step.innerRadiusMm;
    line.callout = label.str();
    return line;
}


struct WidthInterval { double first, last; };

WidthInterval flangeWidth(const SheetMetalPartModel& m, const std::vector<Vec2>& tab, const BendPlan& plan,
                          const std::vector<BuiltFlangePose>& poses, int i, const Attachment& edge) {
    const auto& f = m.flanges[i];
    const double t = m.prefs.thicknessMm, r = std::max(0.1, m.prefs.innerBendRadiusMm);
    double length = (edge.b-edge.a).length();
    double margin = length * (1 - std::clamp(f.widthRatio, 0.05, 1.0))/2;
    WidthInterval width{margin, length-margin};
    for (const auto& c : m.closedCorners) {
        if (c.flangeIndexA != i && c.flangeIndexB != i) continue;
        const int j = c.flangeIndexA == i ? c.flangeIndexB : c.flangeIndexA;
        const auto& other = m.flanges.at(j);
        if (i == j || f.parentFlangeIndex != other.parentFlangeIndex || !(c.gapMm >= 0) ||
            std::abs(std::abs(f.bendAngleDeg)-90) > 1e-4 || std::abs(f.bendAngleDeg-other.bendAngleDeg) > 1e-4)
            throw std::invalid_argument("Closed corners require adjacent right-angle flanges on the same panel");
        Attachment adjacent = attachment(m,tab,plan,poses,other);
        if (std::abs(edge.outward.dot(adjacent.outward)) > 1e-4)
            throw std::invalid_argument("Closed corner flanges must meet at right angles");
        const bool atStart = std::min((edge.a-adjacent.a).length(), (edge.a-adjacent.b).length()) < 1e-4;
        const bool atEnd = std::min((edge.b-adjacent.a).length(), (edge.b-adjacent.b).length()) < 1e-4;
        if (atStart == atEnd) throw std::invalid_argument("Closed corner hinges must share a vertex");
        double tangent, leg;
        computeFlangeSetbackAndLeg(other,r,t,tangent,leg);
        const double inner = tangent + r;
        // Butt ends clear the inner corner equally. In a lap seam A reaches
        // B's outer skin and B stops one requested gap from A's inner skin.
        double extension = inner - c.gapMm/std::sqrt(2.);
        if (c.overlapType) extension = (i == c.flangeIndexA) ? inner+t : inner-c.gapMm;
        if (atStart) width.first = -extension;
        else width.last = length+extension;
    }
    if (!(width.last-width.first > geomTol)) throw std::invalid_argument("Corner gap consumes the flange width");
    return width;
}

struct FlangeLayout {
    std::vector<BuiltFlangePose> poses;
    std::vector<FlatPatternBendLine> lines;
    std::vector<TopoDS_Shape> solids;
    std::vector<std::vector<TopoDS_Shape>> trims; // base at 0, flange i at i+1
};

FlangeLayout layoutFlanges(const SheetMetalPartModel& m, const std::vector<Vec2>& tab,
                           BendPlan& plan, bool makeSolids) {
    const double t = m.prefs.thicknessMm, r = std::max(0.1, m.prefs.innerBendRadiusMm);
    FlangeLayout layout;
    layout.trims.resize(m.flanges.size()+1);
    for (int i = 0; i < static_cast<int>(m.flanges.size()); ++i) {
        const auto& f = m.flanges[i];
        Attachment e = attachment(m,tab,plan,layout.poses,f);
        WidthInterval w = flangeWidth(m,tab,plan,layout.poses,i,e);
        Vec3 along = (e.b-e.a).normalized();
        Vec2 flatAlong = (e.flatB-e.flatA).normalized();
        double tangent, leg;
        computeFlangeSetbackAndLeg(f,r,t,tangent,leg);
        const double width = w.last-w.first;
        if (makeSolids) {
            CoordinateSystem plane{e.a-e.normal*(t/2),along,e.outward,e.normal};
            // The contour loop is built in a right-handed plane.
            plane.yAxis = e.normal.cross(along);
            const Vec2 across{0, plane.yAxis.dot(e.outward)};
            auto trim = [&](double a, double b, double depth) {
                if (b-a <= geomTol || depth <= geomTol) return;
                auto box = makeBoxFromUVRect(plane,{}, {1,0},across,a,b,-depth,0.001,-0.001,t+0.001);
                if (box.IsNull()) throw std::runtime_error("Failed to build flange trim");
                layout.trims[f.parentFlangeIndex+1].push_back(box);
            };
            trim(w.first,w.last,-tangent);
            for (const auto& corner : m.closedCorners) {
                if (corner.flangeIndexA != i || tangent >= -geomTol) continue;
                const auto& other = m.flanges.at(corner.flangeIndexB);
                const auto adjacent = attachment(m,tab,plan,layout.poses,other);
                double otherTangent, otherLeg;
                computeFlangeSetbackAndLeg(other,r,t,otherTangent,otherLeg);
                if (otherTangent >= -geomTol) continue;
                // Both bend strips displace the original corner stock. Remove
                // the shared setback rectangle, including any island left by
                // the shortened flange ends or their asymmetric lap clearance.
                const bool atStart = std::min((e.a-adjacent.a).length(),(e.a-adjacent.b).length()) < 1e-4;
                const double edgeLength = (e.b-e.a).length();
                trim(atStart ? 0 : edgeLength+otherTangent,atStart ? -otherTangent : edgeLength,-tangent);
            }
            if (f.widthRatio < 0.999 && m.prefs.reliefWidthMm > geomTol) {
                const double depth = std::max(m.prefs.reliefDepthMm,-tangent+r+t/2);
                trim(std::max(0.,w.first-m.prefs.reliefWidthMm),w.first,depth);
                trim(w.last,std::min((e.b-e.a).length(),w.last+m.prefs.reliefWidthMm),depth);
            }
        }
        Vec3 point = e.a + along*w.first + e.outward*tangent;
        Vec2 flat = e.flatA + flatAlong*w.first + e.flatOut*tangent;
        Vec3 out = e.outward, normal = e.normal;
        BuiltFlangePose pose;
        TopoDS_Shape wall;
        auto append = [&](const TopoDS_Shape& piece) {
            wall = wall.IsNull() ? piece : combine<BRepAlgoAPI_Fuse>(wall,piece);
        };
        auto straight = [&](double distance) {
            if (distance <= geomTol) return;
            pose.legStart = point;
            pose.flatLegStart = flat;
            if (makeSolids) append(BRepPrimAPI_MakePrism(sectionAt(point,point+along*width,normal,t),
                                                        toGpVec(out*distance)).Shape());
            point = point + out*distance;
            flat = flat + e.flatOut*distance;
        };
        auto bend = [&](BendKind kind) {
            int index = plan.flangeSteps[i][kind];
            if (!index) return;
            auto& step = plan.operations[index-1].step;
            step.bendLengthMm = width;
            const Vec2 advance = e.flatOut * step.bendAllowanceMm;
            layout.lines.push_back(bendLine(flat,flat+flatAlong*width,advance,step));
            if (m.currentlyUnbent || (m.activeBendReplayStep >= 0 && index > m.activeBendReplayStep)) {
                straight(step.bendAllowanceMm);
                return;
            }
            const double angle = step.bendAngleDeg*kPi/180;
            const Vec3 axis = out.cross(normal);
            const Vec3 center = point + normal * std::copysign(step.innerRadiusMm+t/2, angle);
            const auto rotate = RigidTransform::axisAngle(center,axis,angle);
            if (makeSolids) {
                gp_Ax1 revolAxis(toGpPnt(center),toGpDir(angle > 0 ? axis : -axis));
                append(BRepPrimAPI_MakeRevol(sectionAt(point,point+along*width,normal,t),
                                             revolAxis,std::abs(angle)).Shape());
            }
            point = rotate.applyPoint(point);
            out = rotate.applyVector(out);
            normal = rotate.applyVector(normal);
            flat = flat + advance;
        };
        bend(MainBend);
        if (plan.flangeSteps[i][JogIn]) {
            const double a = std::abs(jogAngle(f,r+t/2))*kPi/180;
            const double web = (std::abs(f.jogOffsetMm)-2*(r+t/2)*(1-std::cos(a))) / std::sin(a);
            const double lead = plan.flangeSteps[i][MainBend] ? 0.4*leg : 0.0;
            if (!plan.flangeSteps[i][MainBend]) leg = f.lengthMm;
            straight(lead);
            bend(JogIn);
            straight(web);
            bend(JogOut);
            straight(leg-lead);
        } else straight(leg);
        if (plan.flangeSteps[i][HemBend]) {
            bend(HemBend);
            straight(f.hemLengthMm);
        }
        pose.tip = {point,point+along*width,out,normal,flat,flat+flatAlong*width,e.flatOut};
        layout.poses.push_back(pose);
        if (makeSolids) layout.solids.push_back(wall);
    }
    for (size_t i = 0; i < plan.sketches.size(); ++i) {
        const auto& fold = plan.sketches[i];
        const Vec2 tan1 = fold.line - fold.across*fold.setback;
        const Vec2 tan2 = fold.line + fold.across*fold.setback;
        const auto first = materialSpans(m,tab,tan1,fold.along);
        const auto second = materialSpans(m,tab,tan2,fold.along);
        for (size_t chord = 0; chord < fold.spans.size(); ++chord) {
            const auto& [a,b] = fold.spans[chord];
            const Vec2 shift = placementAt(plan.sketches,(a+b)/2).flatShift - fold.across*fold.setback;
            auto line = bendLine(a+shift,b+shift,fold.across*fold.allowance,plan.operations[plan.sketchSteps[i]-1].step);
            if (first.size() == fold.spans.size()) {
                line.tan1StartMm = first[chord].first + shift + fold.across*fold.setback;
                line.tan1EndMm = first[chord].second + shift + fold.across*fold.setback;
            }
            if (second.size() == fold.spans.size()) {
                line.tan2StartMm = second[chord].first + shift + fold.across*(fold.allowance-fold.setback);
                line.tan2EndMm = second[chord].second + shift + fold.across*(fold.allowance-fold.setback);
            }
            layout.lines.push_back(std::move(line));
        }
    }
    return layout;
}

// Wrap the trimmed base footprint in the tangent strip onto a cylinder. The
// affine map of each source curve to cylinder (angle, axial distance) preserves
// rational weights, including oblique boundaries and holes crossing the bend.
TopoDS_Shape wrapSketchZone(const TopoDS_Shape& strip, const CoordinateSystem& plane,
                            const SketchFold& fold, double t, double r) {
    const double sense = std::copysign(1.,fold.angle);
    const Vec3 normal = plane.zAxis, across = planeVector(plane,fold.across);
    const Vec3 axis = across.cross(normal)*sense;
    const Vec3 start = plane.toWorld(fold.line-fold.across*fold.setback,t/2);
    const Vec3 center = start + normal*(sense*(r+t/2));
    occ::handle<Geom_CylindricalSurface> cylinder = new Geom_CylindricalSurface(
        gp_Ax3(toGpPnt(center),toGpDir(axis),toGpDir(normal*(-sense))),r);
    auto cylinderUV = [&](Vec3 p) -> gp_Pnt2d {
        return {std::abs(fold.angle)*(p-start).dot(across)/(2*fold.setback),(p-start).dot(axis)};
    };
    auto wrapWire = [&](const TopoDS_Wire& source, bool outer) {
        BRepBuilderAPI_MakeWire wire;
        for (BRepTools_WireExplorer it(source); it.More(); it.Next()) {
            const TopoDS_Edge& e = it.Current();
            double first, last;
            auto curve = BRep_Tool::Curve(e,first,last);
            auto bs = GeomConvert::CurveToBSplineCurve(new Geom_TrimmedCurve(curve,first,last));
            NCollection_Array1<gp_Pnt2d> poles(1,bs->NbPoles());
            NCollection_Array1<double> weights(1,bs->NbPoles());
            for (int j = 1; j <= bs->NbPoles(); ++j) {
                poles(j) = cylinderUV(toVec3(bs->Pole(j)));
                weights(j) = bs->Weight(j);
            }
            occ::handle<Geom2d_BSplineCurve> pc = new Geom2d_BSplineCurve(
                poles,weights,bs->Knots(),bs->Multiplicities(),bs->Degree(),bs->IsPeriodic());
            auto mapped = BRepBuilderAPI_MakeEdge(pc,cylinder).Edge();
            BRepLib::BuildCurve3d(mapped);
            if (it.Orientation() == TopAbs_REVERSED) mapped.Reverse();
            wire.Add(mapped);
        }
        auto result = wire.Wire();
        auto polygon = discretizeWireToUV(source,plane);
        for (auto& uv : polygon) {
            const auto p = cylinderUV(plane.toWorld(uv));
            uv = {p.X(),p.Y()};
        }
        if ((signedArea2D(polygon) > 0) != outer) result.Reverse();
        return result;
    };
    TopoDS_Shape patch;
    BrepBody region(strip);
    for (int i = 1; i <= region.faceCount(); ++i) {
        const auto info = region.inspectFace(i);
        if (info.kind != AnalyticSurfaceKind::Plane || info.outwardNormal.dot(normal) > -0.99999 ||
            std::abs((info.centroid-plane.origin).dot(normal)) > geomTol) continue;
        const auto& face = region.faceAt(i);
        const auto outer = BRepTools::OuterWire(face);
        // Straight transverse ends give an exact annular sector. Use a
        // trimmed cylindrical surface for oblique ends and interrupted cuts.
        auto loop = ensureCCWPolygon(discretizeWireToUV(outer,plane));
        int wireCount = 0;
        for (TopExp_Explorer it(face,TopAbs_WIRE); it.More(); it.Next()) ++wireCount;
        if (wireCount == 1 && loop.size() == 4) {
            double minU = std::numeric_limits<double>::infinity(), maxU = -minU;
            for (Vec2 p : loop) {
                const double u = (p-fold.line).dot(fold.along);
                minU = std::min(minU,u);
                maxU = std::max(maxU,u);
            }
            if (std::abs(signedArea2D(loop)-(maxU-minU)*2*fold.setback) < geomTol) {
                Vec3 along = planeVector(plane,fold.along);
                auto section = sectionAt(start+along*minU,start+along*maxU,normal,t);
                auto sector = BRepPrimAPI_MakeRevol(section,gp_Ax1(toGpPnt(center),toGpDir(axis)),
                                                    std::abs(fold.angle)).Shape();
                patch = patch.IsNull() ? sector : combine<BRepAlgoAPI_Fuse>(patch,sector);
                continue;
            }
        }
        BRepBuilderAPI_MakeFace builder(cylinder,wrapWire(outer,true),true);
        for (TopExp_Explorer it(face,TopAbs_WIRE); it.More(); it.Next())
            if (!outer.IsSame(it.Current())) builder.Add(wrapWire(TopoDS::Wire(it.Current()),false));
        BRepOffsetAPI_MakeThickSolid wall;
        wall.MakeThickSolidBySimple(builder.Face(),t);
        if (!wall.IsDone()) throw std::runtime_error("Failed to thicken sketched bend cylinder");
        patch = patch.IsNull() ? wall.Shape() : combine<BRepAlgoAPI_Fuse>(patch,wall.Shape());
    }
    if (patch.IsNull()) throw std::invalid_argument("No sheet material at sketched bend");
    return patch;
}

TopoDS_Shape developSketchZone(const TopoDS_Shape& strip, const CoordinateSystem& cs, const SketchFold& fold) {
    const Vec3 d = planeVector(cs,fold.across);
    const double scale = fold.allowance/(2*fold.setback)-1;
    const Vec3 start = cs.toWorld(fold.line-fold.across*fold.setback);
    gp_GTrsf transform;
    const double v[] = {d.x,d.y,d.z};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) transform.SetValue(i+1,j+1,(i == j ? 1.:0.)+scale*v[i]*v[j]);
        transform.SetValue(i+1,4,-scale*v[i]*d.dot(start));
    }
    return BRepBuilderAPI_GTransform(strip,transform,true).Shape();
}

TopoDS_Shape foldBase(const SheetMetalPartModel& m, const std::vector<SketchFold>& folds, TopoDS_Shape stock) {
    if (folds.empty()) return stock;
    struct Piece { TopoDS_Shape stock; int zone; };
    std::vector<Piece> pieces{{stock,-1}};
    const auto box = BrepBody(stock).boundingBox();
    const double pad = box.diagonal()+m.prefs.thicknessMm+1;
    for (int i = 0; i < static_cast<int>(folds.size()); ++i) {
        const auto& fold = folds[i];
        const Vec2 center = (fold.spans.front().first+fold.spans.front().second)/2;
        std::vector<Piece> next;
        const double bounds[] = {-pad,-fold.setback,fold.setback,pad};
        for (int j = 0; j < 3; ++j) {
            auto cutter = makeBoxFromUVRect(m.basePlane,center,fold.along,fold.across,-pad,pad,
                                            bounds[j],bounds[j+1],-pad,pad);
            for (const auto& piece : pieces) {
                auto intersection = combine<BRepAlgoAPI_Common>(piece.stock,cutter);
                for (TopExp_Explorer it(intersection,TopAbs_SOLID); it.More(); it.Next()) {
                    if (j == 1 && piece.zone >= 0) throw std::invalid_argument("Overlapping sketched bends");
                    next.push_back({it.Current(),j == 1 ? i : piece.zone});
                }
            }
        }
        pieces = std::move(next);
    }
    TopoDS_Shape result;
    for (const auto& piece : pieces) {
        GProp_GProps props;
        BRepGProp::VolumeProperties(piece.stock,props);
        Vec2 sample = m.basePlane.projectToUV(toVec3(props.CentreOfMass()));
        auto patch = piece.stock;
        RigidTransform xf;
        if (piece.zone >= 0) {
            const auto& fold = folds[piece.zone];
            patch = fold.folded ? wrapSketchZone(patch,m.basePlane,fold,m.prefs.thicknessMm,
                                                 std::max(0.1,m.prefs.innerBendRadiusMm))
                                : developSketchZone(patch,m.basePlane,fold);
            xf = placementAt(folds,sample,piece.zone+1).world.compose(fold.support);
        } else xf = placementAt(folds,sample).world;
        patch = placed(patch,xf);
        result = result.IsNull() ? patch : combine<BRepAlgoAPI_Fuse>(result,patch);
    }
    return result;
}

TopoDS_Shape breakCorners(const TopoDS_Shape& stock, double radius, double thickness,
                          const std::vector<Vec3>& normals) {
    BrepBody body(stock);
    BRepFilletAPI_MakeFillet fillet(stock);
    using AdjacentFaces = NCollection_IndexedDataMap<TopoDS_Shape, ShapeList, TopTools_ShapeMapHasher>;
    AdjacentFaces adjacency;
    TopExp::MapShapesAndAncestors(stock, TopAbs_EDGE, TopAbs_FACE, adjacency);
    NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> faceMap;
    TopExp::MapShapes(stock, TopAbs_FACE, faceMap);
    int count = 0;
    for (int e = 1; e <= body.edgeCount(); ++e) {
        const auto info = body.inspectEdge(e);
        if (info.kind != AnalyticCurveKind::Line || std::abs(info.lengthMm-thickness) > 1e-4) continue;
        if (std::none_of(normals.begin(),normals.end(),[&](Vec3 n) {
                return std::abs(n.dot(info.midTangent)) > 0.99999;
            })) continue;
        const auto& edge = body.edgeAt(e);
        const auto& faces = adjacency.FindFromKey(edge);
        if (faces.Size() != 2 || faces.First().IsSame(faces.Last())) continue;
        const auto first = body.inspectFace(faceMap.FindIndex(faces.First()));
        const auto second = body.inspectFace(faceMap.FindIndex(faces.Last()));
        if (first.kind != AnalyticSurfaceKind::Plane || second.kind != AnalyticSurfaceKind::Plane) continue;
        // For an oriented boundary the interior of the first face is to its
        // left. At a convex edge that vector points into the second half-space.
        bool convex = false;
        for (TopExp_Explorer it(faces.First(),TopAbs_EDGE); it.More(); it.Next()) {
            if (!edge.IsSame(it.Current())) continue;
            const Vec3 tangent = it.Current().Orientation() == edge.Orientation() ? info.midTangent : -info.midTangent;
            convex = first.outwardNormal.cross(tangent).dot(second.outwardNormal) < -geomTol;
            break;
        }
        if (!convex) continue;
        fillet.Add(radius,body.edgeAt(e));
        ++count;
    }
    if (!count) return stock;
    fillet.Build();
    if (!fillet.IsDone()) throw std::runtime_error("Break corner radius does not fit the sheet edges");
    return fillet.Shape();
}

} // namespace

// ============================================================================
// SheetMetalOps
// ============================================================================

double SheetMetalOps::computeBendAllowance(
    double bendAngleDeg,
    double innerRadiusMm,
    double thicknessMm,
    double kFactor) {
    const double angleRad = (std::abs(bendAngleDeg) * kPi) / 180.0;
    return angleRad * (std::max(0.0, innerRadiusMm) + kFactor * std::max(0.0, thicknessMm));
}

double SheetMetalOps::computeBendDeduction(
    double bendAngleDeg,
    double innerRadiusMm,
    double thicknessMm,
    double kFactor) {
    const double angleRad = (std::abs(bendAngleDeg) * kPi) / 180.0;
    // Parallel hem legs are dimensioned to the outer crown of the return.
    const double outerRadius = std::max(0.0, innerRadiusMm) + std::max(0.0, thicknessMm);
    const double ossb = std::abs(bendAngleDeg) == 180.0 ? outerRadius : outerRadius * std::tan(0.5 * angleRad);
    const double ba = computeBendAllowance(bendAngleDeg, innerRadiusMm, thicknessMm, kFactor);
    return 2.0 * ossb - ba;
}

Result<BrepBody> SheetMetalOps::buildSheetMetalBody(const SheetMetalPartModel& model) {
    const double T = model.prefs.thicknessMm;

    if (T <= 1e-4) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Sheet thickness must be positive");
    }

    const std::vector<Vec2> ccwTab = ensureCCWPolygon(model.baseTabPolygonUV);
    if (ccwTab.size() < 3) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Base Tab requires at least 3 distinct polygon vertices");
    }

    try {
        // 1. Build 3D Base Tab Solid on basePlane spanning Z in [0, T]
        auto baseFaceRes = ModelingOps::makePlanarProfileFace(model.basePlane, {ccwTab});
        if (!baseFaceRes.ok()) {
            return baseFaceRes;
        }

        const Vec3 zNormal = model.basePlane.zAxis.normalized();
        BRepPrimAPI_MakePrism tabPrism(baseFaceRes.value->shape(), toGpVec(zNormal * T), true);
        if (!tabPrism.IsDone()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to extrude Sheet Metal Base Tab");
        }
        TopoDS_Shape currentSolid = tabPrism.Shape();

        auto plan = planBends(model,ccwTab);
        auto layout = layoutFlanges(model,ccwTab,plan,true);
        auto attachFlanges = [&](TopoDS_Shape base) {
            auto trimPanel = [&](TopoDS_Shape panel, size_t index) {
                for (const auto& trim : layout.trims[index]) panel = combine<BRepAlgoAPI_Cut>(panel,trim);
                return panel;
            };
            base = trimPanel(base,0);
            for (size_t i = 0; i < layout.solids.size(); ++i)
                base = combine<BRepAlgoAPI_Fuse>(base,trimPanel(layout.solids[i],i+1));
            return base;
        };
        if (plan.sketches.empty()) currentSolid = attachFlanges(currentSolid);

        // 4. Cutouts (Circular & Rectangular laser/punch cutouts on Base Tab)
        if (!model.cutouts.empty()) {
            ShapeList cutTools;
            for (const SheetCutoutSpec& cut : model.cutouts) {
                if (cut.diameterOrWidthMm <= 1e-4) {
                    continue;
                }
                if (cut.circular) {
                    CoordinateSystem cylCs = model.basePlane;
                    cylCs.origin = model.basePlane.toWorld(cut.centerUV, -T);
                    BRepPrimAPI_MakeCylinder cyl(toGpAx2(cylCs), cut.diameterOrWidthMm * 0.5, 3.0 * T);
                    cutTools.Append(cyl.Shape());
                } else {
                    const double hw = 0.5 * cut.diameterOrWidthMm;
                    const double hh = 0.5 * std::max(1e-3, cut.heightMm);
                    const TopoDS_Shape rectCut = makeBoxFromUVRect(
                        model.basePlane,
                        cut.centerUV,
                        {1.0, 0.0},
                        {0.0, 1.0},
                        -hw,
                        hw,
                        -hh,
                        hh,
                        -T,
                        2.0 * T);
                    if (!rectCut.IsNull()) {
                        cutTools.Append(rectCut);
                    }
                }
            }
            if (!cutTools.IsEmpty()) {
                ShapeList args;
                args.Append(currentSolid);
                BRepAlgoAPI_Cut cutOp;
                cutOp.SetArguments(args);
                cutOp.SetTools(cutTools);
                cutOp.SetRunParallel(true);
                cutOp.Build();
                if (cutOp.IsDone()) {
                    currentSolid = cutOp.Shape();
                }
            }
        }

        // 5. Stamped Formed Features (Dimple, Bead, Louver) when formed
        if (!model.currentlyUnbent && !model.formedFeatures.empty()) {
            for (const SheetBeadOrDimpleSpec& feat : model.formedFeatures) {
                const double depth = std::max(0.2, feat.depthMm);
                const double w = std::max(2.0 * T + 0.5, feat.widthOrDiaMm);

                if (feat.kind == SheetBeadOrDimpleSpec::Kind::Dimple) {
                    CoordinateSystem bossCs = model.basePlane;
                    bossCs.origin = model.basePlane.toWorld(feat.startUV, 0.5 * T);
                    const double rOuterBase = 0.5 * w + T;
                    const double rOuterTop = std::max(0.5, rOuterBase - 0.25 * depth);
                    TopoDS_Shape outerDome =
                        BRepPrimAPI_MakeCone(toGpAx2(bossCs), rOuterBase, rOuterTop, depth + 0.5 * T).Shape();

                    BRepAlgoAPI_Fuse fuseBoss(currentSolid, outerDome);
                    if (fuseBoss.IsDone()) {
                        currentSolid = fuseBoss.Shape();
                    }

                    CoordinateSystem cavCs = model.basePlane;
                    cavCs.origin = model.basePlane.toWorld(feat.startUV, -0.5 * T);
                    const double rInnerBase = std::max(0.3, 0.5 * w);
                    const double rInnerTop = std::max(0.2, rInnerBase - 0.25 * depth);
                    TopoDS_Shape innerCav =
                        BRepPrimAPI_MakeCone(toGpAx2(cavCs), rInnerBase, rInnerTop, depth + 0.5 * T).Shape();

                    BRepAlgoAPI_Cut cutCav(currentSolid, innerCav);
                    if (cutCav.IsDone()) {
                        currentSolid = cutCav.Shape();
                    }
                } else {
                    // Bead or Louver along startUV -> endUV
                    Vec2 segVec = feat.endUV - feat.startUV;
                    double segLen = segVec.length();
                    Vec2 uDir = (segLen > 1e-4) ? (segVec / segLen) : Vec2{1.0, 0.0};
                    if (segLen <= 1e-4) {
                        segLen = w * 2.0;
                    }
                    const Vec2 vDir{-uDir.y, uDir.x};

                    const TopoDS_Shape outerBead = makeBoxFromUVRect(
                        model.basePlane,
                        feat.startUV,
                        uDir,
                        vDir,
                        0.0,
                        segLen,
                        -0.5 * w,
                        0.5 * w,
                        0.5 * T,
                        T + depth);
                    if (!outerBead.IsNull()) {
                        BRepAlgoAPI_Fuse fuseBead(currentSolid, outerBead);
                        if (fuseBead.IsDone()) {
                            currentSolid = fuseBead.Shape();
                        }
                    }

                    const double innerHalfW = std::max(0.2, 0.5 * w - T);
                    const double uOpenPad = (feat.kind == SheetBeadOrDimpleSpec::Kind::Louver) ? T : T;
                    const double vOpenMax = (feat.kind == SheetBeadOrDimpleSpec::Kind::Louver) ? (0.5 * w + T) : innerHalfW;
                    const TopoDS_Shape innerChannel = makeBoxFromUVRect(
                        model.basePlane,
                        feat.startUV,
                        uDir,
                        vDir,
                        uOpenPad,
                        std::max(uOpenPad + 0.2, segLen - uOpenPad),
                        -innerHalfW,
                        vOpenMax,
                        -0.5 * T,
                        depth);
                    if (!innerChannel.IsNull()) {
                        BRepAlgoAPI_Cut cutBead(currentSolid, innerChannel);
                        if (cutBead.IsDone()) {
                            currentSolid = cutBead.Shape();
                        }
                    }
                }
            }
        }

        if (!plan.sketches.empty()) currentSolid = attachFlanges(foldBase(model,plan.sketches,currentSolid));
        currentSolid = unifySheetMetal(currentSolid);
        if (model.breakCornerRadiusMm > 1e-3) {
            std::vector<Vec3> normals{zNormal};
            for (const auto& pose : layout.poses) normals.push_back(pose.tip.normal);
            for (const auto& p : ccwTab) normals.push_back(placementAt(plan.sketches,p).world.applyVector(zNormal));
            currentSolid = breakCorners(currentSolid,model.breakCornerRadiusMm,T,normals);
        }
        BrepBody sheet(currentSolid);
        if (sheet.solidCount() != 1 || !sheet.isValidSolid())
            return Result<BrepBody>::failure(ErrorCode::BooleanFailed,"Bend geometry did not form a valid connected sheet");
        return Result<BrepBody>::success(std::move(sheet));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::BooleanFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT buildSheetMetalBody failure");
    } catch (const std::invalid_argument& e) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, e.what());
    } catch (const std::out_of_range& e) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, e.what());
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::BooleanFailed, e.what());
    }
}

Result<BrepBody> SheetMetalOps::makeContourFlange(
    const CoordinateSystem& sketchPlane,
    const std::vector<Vec2>& openChainUV,
    double widthMm,
    const SheetMetalPreferences& prefs) {
    if (openChainUV.size() < 2 || std::abs(widthMm) <= 1e-4 || prefs.thicknessMm <= 1e-4) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Invalid Contour Flange chain, width, or thickness");
    }

    try {
        std::vector<Vec2> pts;
        pts.reserve(openChainUV.size());
        for (const Vec2& p : openChainUV) {
            if (pts.empty() || (p - pts.back()).length() > 1e-5) {
                pts.push_back(p);
            }
        }
        if (pts.size() < 2) {
            return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Contour Flange chain has fewer than 2 distinct points");
        }

        const double T = prefs.thicknessMm;
        const double R = std::max(0.1, prefs.innerBendRadiusMm);
        const double rMid = R + 0.5 * T;
        const std::size_t n = pts.size();

        // Compute corner trim setback distances at each interior vertex so circular bend arcs fit tangentially
        std::vector<double> cornerTrim(n, 0.0);
        std::vector<double> cornerTurnAngle(n, 0.0);

        for (std::size_t i = 1; i + 1 < n; ++i) {
            const Vec2 dIn = (pts[i] - pts[i - 1]).normalized();
            const Vec2 dOut = (pts[i + 1] - pts[i]).normalized();
            const double cosAng = std::clamp(dIn.dot(dOut), -1.0, 1.0);
            const double crossZ = dIn.cross(dOut);
            const double signedTurn = std::atan2(crossZ, cosAng);
            cornerTurnAngle[i] = signedTurn;

            if (std::abs(signedTurn) > 1e-4 && std::abs(signedTurn) < kPi - 1e-3) {
                const double maxTrimIn = 0.45 * (pts[i] - pts[i - 1]).length();
                const double maxTrimOut = 0.45 * (pts[i + 1] - pts[i]).length();
                const double idealTrim = rMid * std::tan(0.5 * std::abs(signedTurn));
                cornerTrim[i] = std::min({idealTrim, maxTrimIn, maxTrimOut});
            }
        }

        const Vec2 firstDir = (pts[1] - pts[0]).normalized();
        SheetRibbonBuilder2D ribbon(sketchPlane, T, pts[0], firstDir);

        for (std::size_t i = 0; i + 1 < n; ++i) {
            const double segLen = (pts[i + 1] - pts[i]).length();
            const double straightLen = std::max(1e-3, segLen - cornerTrim[i] - cornerTrim[i + 1]);
            ribbon.addStraight(straightLen);

            if (i + 1 < n - 1 && std::abs(cornerTurnAngle[i + 1]) > 1e-4) {
                const double actualMidR = cornerTrim[i + 1] / std::tan(0.5 * std::abs(cornerTurnAngle[i + 1]));
                const double actualInnerR = std::max(0.05, actualMidR - 0.5 * T);
                ribbon.addArc(cornerTurnAngle[i + 1], actualInnerR);
            }
        }

        const TopoDS_Face sectionFace = ribbon.buildClosedFace();
        if (sectionFace.IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to build Contour Flange cross-section");
        }

        BRepPrimAPI_MakePrism prism(sectionFace, toGpVec(sketchPlane.zAxis.normalized() * widthMm), true);
        prism.Build();
        if (!prism.IsDone() || prism.Shape().IsNull()) {
            return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, "Failed to extrude Contour Flange");
        }

        return Result<BrepBody>::success(BrepBody(prism.Shape()));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeContourFlange failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<FlatPatternResult> SheetMetalOps::generateFlatPattern(const SheetMetalPartModel& model) {
    try {
        SheetMetalPartModel unbentModel = model;
        unbentModel.currentlyUnbent = true;

        auto unfoldedRes = buildSheetMetalBody(unbentModel);
        if (!unfoldedRes.ok()) {
            return Result<FlatPatternResult>::failure(unfoldedRes.code, unfoldedRes.message);
        }

        FlatPatternResult result;
        result.unfoldedSolid3D = std::move(*unfoldedRes.value);

        const auto ccwTab = ensureCCWPolygon(model.baseTabPolygonUV);
        // Intersect in the middle of the sheet. This also removes coplanar
        // construction seams between developed panels with different supports.
        const auto& plane = model.basePlane;
        const auto blankBox = result.unfoldedSolid3D.boundingBox();
        const Vec2 center = plane.projectToUV(blankBox.center());
        const double extent = blankBox.diagonal()+1;
        gp_Pln cuttingPlane(toGpPnt(plane.toWorld(center,model.prefs.thicknessMm/2)),toGpDir(plane.zAxis));
        const auto section = unifySheetMetal(combine<BRepAlgoAPI_Common>(
            result.unfoldedSolid3D.shape(),BRepBuilderAPI_MakeFace(cuttingPlane,-extent,extent,-extent,extent).Face()));
        for (TopExp_Explorer it(section,TopAbs_FACE); it.More(); it.Next()) {
            const auto face = TopoDS::Face(it.Current());
            const auto outer = BRepTools::OuterWire(face);
            if (outer.IsNull()) continue;
            result.outerAndCutoutPolylinesMm.push_back(discretizeWireToUV(outer,plane));
            for (TopExp_Explorer wire(face,TopAbs_WIRE); wire.More(); wire.Next()) {
                if (!wire.Current().IsSame(outer))
                    result.outerAndCutoutPolylinesMm.push_back(discretizeWireToUV(TopoDS::Wire(wire.Current()),plane));
            }
            GProp_GProps perimeter;
            BRepGProp::LinearProperties(face,perimeter,true,false);
            result.totalCutPerimeterMm += perimeter.Mass();
        }
        if (result.outerAndCutoutPolylinesMm.empty())
            return Result<FlatPatternResult>::failure(ErrorCode::DegenerateGeometry,"Flat blank has no cut contour");
        RigidTransform toLocal;
        const auto x = plane.xAxis, y = plane.yAxis, z = plane.zAxis;
        toLocal.rot = {x.x,x.y,x.z,y.x,y.y,y.z,z.x,z.y,z.z};
        toLocal.trans = -toLocal.applyVector(plane.origin);
        Bnd_Box bounds;
        BRepBndLib::AddOptimal(placed(section,toLocal),bounds,false,false);
        double xMin,yMin,zMin,xMax,yMax,zMax;
        bounds.Get(xMin,yMin,zMin,xMax,yMax,zMax);
        result.blankWidthMm = xMax-xMin;
        result.blankHeightMm = yMax-yMin;
        auto plan = planBends(unbentModel,ccwTab);
        result.bendLines = layoutFlanges(unbentModel,ccwTab,plan,false).lines;

        return Result<FlatPatternResult>::success(std::move(result));
    } catch (const Standard_Failure& e) {
        return Result<FlatPatternResult>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT generateFlatPattern failure");
    } catch (const std::exception& e) {
        return Result<FlatPatternResult>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Vec2 SheetMetalOps::projectWorldPickToSheetUV(const SheetMetalPartModel& model, const Vec3& worldPt) {
    const Vec3 d = worldPt - model.basePlane.origin;
    const Vec3 ux = model.basePlane.xAxis.normalized();
    const Vec3 uy = model.basePlane.yAxis.normalized();
    return {d.dot(ux), d.dot(uy)};
}

Result<int> SheetMetalOps::addFlangeOnPickedEdge(
    SheetMetalPartModel& model,
    const BrepBody& currentBody,
    int pickedEdgeIndex,
    double lengthMm,
    double bendAngleDeg,
    double widthRatio,
    FlangeInsetMode inset,
    bool addHem,
    double hemLengthMm) {
    const std::vector<Vec2> ccwTab = ensureCCWPolygon(model.baseTabPolygonUV);
    if (ccwTab.size() < 3) {
        return Result<int>::failure(
            ErrorCode::InvalidInput,
            "Sheet metal base tab polygon requires at least 3 distinct vertices");
    }
    if (currentBody.isNull() || pickedEdgeIndex < 1 || pickedEdgeIndex > currentBody.edgeCount()) {
        return Result<int>::failure(ErrorCode::InvalidInput, "Picked 3D edge index is out of range");
    }

    const EdgeInspectionInfo ei = currentBody.inspectEdge(pickedEdgeIndex);
    if (ei.closed || ei.kind != AnalyticCurveKind::Line || (ei.endPt - ei.startPt).length() < 1e-4) {
        return Result<int>::failure(
            ErrorCode::InvalidInput,
            "Sheet metal flange requires a straight linear 3D edge");
    }

    if (!std::isfinite(bendAngleDeg) || std::abs(bendAngleDeg) > 180 || !std::isfinite(lengthMm) ||
        !std::isfinite(widthRatio) || !std::isfinite(hemLengthMm))
        return Result<int>::failure(ErrorCode::InvalidInput,"Invalid flange dimensions");
    FlangeSpec spec;
    spec.id = "flange_" + std::to_string(model.flanges.size() + 1);
    spec.lengthMm = std::max(0.5, lengthMm);
    spec.bendAngleDeg = bendAngleDeg;
    spec.widthRatio = std::clamp(widthRatio, 0.05, 1.0);
    spec.inset = inset;
    spec.hasHem = addHem;
    spec.hemLengthMm = std::max(0.5, hemLengthMm);

    const double thickness = model.prefs.thicknessMm;
    if (std::abs(model.basePlane.toLocal3(ei.midPt).z) > 1.5*thickness || !model.sketchedBends.empty()) {
        try {
            auto plan = planBends(model,ccwTab);
            auto layout = layoutFlanges(model,ccwTab,plan,false);
            double best = thickness/2 + 1e-4;
            auto match = [&](Vec3 a, Vec3 b) {
                const Vec3 chord = b-a;
                if (std::abs(chord.normalized().dot(ei.midTangent)) < 0.9999) return false;
                auto distance = [&](Vec3 pt) {
                    double u = std::clamp((pt-a).dot(chord)/chord.lengthSq(),0.,1.);
                    return (pt-a-chord*u).length();
                };
                double d = std::max({distance(ei.startPt),distance(ei.midPt),distance(ei.endPt)});
                if (d > best) return false;
                best = d;
                return true;
            };
            for (int i = 0; i < static_cast<int>(layout.poses.size()); ++i) {
                for (int slot = 0; slot < 3; ++slot) {
                    auto edge = layout.poses[i].edge(slot);
                    if (match(edge.a,edge.b)) {
                        spec.parentFlangeIndex = i;
                        spec.parentEdgeSlot = slot;
                    }
                }
            }
            // A sketch can lift a base edge above the base-plane pick threshold.
            for (size_t i = 0; !plan.sketches.empty() && i < ccwTab.size(); ++i) {
                const Vec2 a = ccwTab[i], b = ccwTab[(i+1)%ccwTab.size()];
                std::vector<double> splits{0,1};
                for (const auto& fold : plan.sketches) {
                    const double da = fold.distance(a), db = fold.distance(b);
                    if (std::abs(db-da) < geomTol) continue;
                    for (double d : {-fold.setback,fold.setback}) {
                        double u = (d-da)/(db-da);
                        if (u > 0 && u < 1) splits.push_back(u);
                    }
                }
                std::sort(splits.begin(),splits.end());
                for (size_t j = 1; j < splits.size(); ++j) {
                    Vec2 p = a+(b-a)*splits[j-1], q = a+(b-a)*splits[j], mid = (p+q)/2;
                    if ((q-p).length() < geomTol || std::any_of(plan.sketches.begin(),plan.sketches.end(),
                        [&](const SketchFold& fold){ return std::abs(fold.distance(mid)) < fold.setback; })) continue;
                    auto xf = placementAt(plan.sketches,mid).world;
                    if (match(xf.applyPoint(model.basePlane.toWorld(p,thickness/2)),
                              xf.applyPoint(model.basePlane.toWorld(q,thickness/2)))) {
                        spec.parentFlangeIndex = -1;
                        spec.edgeSideIndex = static_cast<int>(i);
                        spec.edgeStartUV = p;
                        spec.edgeEndUV = q;
                    }
                }
            }
            if (spec.parentFlangeIndex >= 0 || (spec.edgeEndUV-spec.edgeStartUV).length() > geomTol) {
                model.flanges.push_back(std::move(spec));
                return Result<int>::success(static_cast<int>(model.flanges.size()-1));
            }
            if (std::abs(model.basePlane.toLocal3(ei.midPt).z) > 1.5*thickness)
                return Result<int>::failure(ErrorCode::InvalidInput,"Picked edge is outside the flange tip and side edges");
        } catch (const std::exception& ex) {
            return Result<int>::failure(ErrorCode::InvalidInput,ex.what());
        }
    }
    const Vec2 uvStart = projectWorldPickToSheetUV(model, ei.startPt);
    const Vec2 uvEnd = projectWorldPickToSheetUV(model, ei.endPt);
    const Vec2 uvMid = projectWorldPickToSheetUV(model, ei.midPt);
    const double projLen = (uvEnd - uvStart).length();
    const Vec2 tabCenter = polygonCentroid2D(ccwTab);
    const double T = std::max(0.1, model.prefs.thicknessMm);
    const std::size_t n = ccwTab.size();

    auto pointToSegDist2D = [](const Vec2& p, const Vec2& a, const Vec2& b) noexcept -> double {
        const Vec2 ab = b - a;
        const double lenSq = ab.lengthSq();
        if (lenSq <= 1e-12) {
            return (p - a).length();
        }
        const double t = std::clamp((p - a).dot(ab) / lenSq, 0.0, 1.0);
        return (p - (a + ab * t)).length();
    };

    auto segAlreadyHasFlange = [&](const Vec2& segA, const Vec2& segB) noexcept -> bool {
        const Vec2 segMid = (segA + segB) * 0.5;
        for (const auto& existing : model.flanges) {
            if (existing.parentFlangeIndex >= 0) continue;
            ResolvedFlangeEdge edge;
            if (!resolveFlangeEdgeUV(ccwTab, existing, edge)) continue;
            const Vec2 exMid = (edge.p0 + edge.p1) * 0.5;
            if ((exMid - segMid).length() < std::max(1.0, T)) {
                return true;
            }
        }
        return false;
    };

    Vec2 chosenA = uvStart;
    Vec2 chosenB = uvEnd;
    int matchedSegIndex = -1;

    if (projLen <= 1e-2) {
        // Picked a vertical thickness edge along Z: map to nearest base-tab outer edge
        double bestScore = 1e30;
        for (std::size_t i = 0; i < n; ++i) {
            const Vec2& segA = ccwTab[i];
            const Vec2& segB = ccwTab[(i + 1) % n];
            const double dist = pointToSegDist2D(uvMid, segA, segB);
            const double occupiedPenalty = segAlreadyHasFlange(segA, segB) ? 5.0 : 0.0;
            const double score = dist + occupiedPenalty;
            if (score < bestScore) {
                bestScore = score;
                matchedSegIndex = static_cast<int>(i);
            }
        }
        if (matchedSegIndex < 0) {
            return Result<int>::failure(ErrorCode::InvalidInput, "Could not resolve picked thickness edge to base tab");
        }
        chosenA = ccwTab[static_cast<std::size_t>(matchedSegIndex)];
        chosenB = ccwTab[(static_cast<std::size_t>(matchedSegIndex) + 1) % n];
    } else {
        // Horizontal or sloped straight edge projected into basePlane UV
        const Vec2 projDir = (uvEnd - uvStart) / projLen;
        double bestDist = std::max(1.5 * T, 1.5);
        double bestSegLen = 0.0;

        for (std::size_t i = 0; i < n; ++i) {
            const Vec2& segA = ccwTab[i];
            const Vec2& segB = ccwTab[(i + 1) % n];
            const double segLen = (segB - segA).length();
            if (segLen <= 1e-4) {
                continue;
            }
            const Vec2 segDir = (segB - segA) / segLen;
            if (std::abs(segDir.dot(projDir)) < 0.985) {
                continue;
            }
            const double dMid = pointToSegDist2D(uvMid, segA, segB);
            if (dMid <= bestDist) {
                bestDist = dMid;
                matchedSegIndex = static_cast<int>(i);
                bestSegLen = segLen;
            }
        }

        if (matchedSegIndex >= 0 && projLen >= 0.80 * bestSegLen) {
            chosenA = ccwTab[static_cast<std::size_t>(matchedSegIndex)];
            chosenB = ccwTab[(static_cast<std::size_t>(matchedSegIndex) + 1) % n];
        } else {
            // Directly use projected 3D edge segment UV oriented outward from polygon centroid
            chosenA = uvStart;
            chosenB = uvEnd;
        }
    }

    // Ensure (chosenA -> chosenB) has right-hand normal {dir.y, -dir.x} pointing outward from tabCenter
    const double finalLen = (chosenB - chosenA).length();
    if (finalLen <= 1e-4) {
        return Result<int>::failure(ErrorCode::DegenerateGeometry, "Projected flange edge has near-zero length");
    }
    const Vec2 dir = (chosenB - chosenA) / finalLen;
    const Vec2 outN{dir.y, -dir.x};
    const Vec2 mid = (chosenA + chosenB) * 0.5;
    if ((mid - tabCenter).dot(outN) < 0.0) {
        std::swap(chosenA, chosenB);
    }

    spec.edgeSideIndex = (matchedSegIndex >= 0) ? matchedSegIndex : static_cast<int>(model.flanges.size());
    spec.edgeStartUV = chosenA;
    spec.edgeEndUV = chosenB;

    model.flanges.push_back(std::move(spec));
    return Result<int>::success(static_cast<int>(model.flanges.size() - 1));
}


Result<int> SheetMetalOps::addJogOnPickedEdge(
    SheetMetalPartModel& model, const BrepBody& body, int edgeIndex, double offset, double runout) {
    if (!std::isfinite(offset) || std::abs(offset) <= geomTol || !(runout > 0) || !std::isfinite(runout))
        return Result<int>::failure(ErrorCode::InvalidInput,"Jog requires a nonzero offset and positive runout");
    auto added = addFlangeOnPickedEdge(model,body,edgeIndex,runout,0.0);
    if (added.ok()) {
        auto& f = model.flanges[*added.value];
        f.hasJog = true;
        f.lengthMm = runout;
        f.jogOffsetMm = offset;
    }
    return added;
}

Result<int> SheetMetalOps::addSketchedBend(
    SheetMetalPartModel& model, const Vec2& start, const Vec2& end, double angle, bool positiveSide) {
    SheetMetalPartModel candidate = model;
    candidate.sketchedBends.push_back({start,end,angle,positiveSide});
    try {
        const auto tab = ensureCCWPolygon(model.baseTabPolygonUV);
        auto plan = planBends(candidate,tab);
        layoutFlanges(candidate,tab,plan,false);
    } catch (const std::exception& ex) {
        return Result<int>::failure(ErrorCode::InvalidInput,ex.what());
    }
    model.sketchedBends.swap(candidate.sketchedBends);
    return Result<int>::success(static_cast<int>(model.sketchedBends.size()-1));
}

Result<int> SheetMetalOps::applyClosedCorner(
    SheetMetalPartModel& model, int a, int b, double gap, bool overlap) {
    const int n = static_cast<int>(model.flanges.size());
    if (a < 0 || a >= n || b < 0 || b >= n || a == b || !std::isfinite(gap) || gap < 0)
        return Result<int>::failure(ErrorCode::InvalidInput,"Invalid closed corner indices or gap");
    SheetMetalPartModel candidate = model;
    candidate.closedCorners.push_back({a,b,gap,overlap});
    try {
        const auto tab = ensureCCWPolygon(model.baseTabPolygonUV);
        auto plan = planBends(candidate,tab);
        layoutFlanges(candidate,tab,plan,false);
    } catch (const std::exception& ex) {
        return Result<int>::failure(ErrorCode::InvalidInput,ex.what());
    }
    model.closedCorners.swap(candidate.closedCorners);
    return Result<int>::success(static_cast<int>(model.closedCorners.size()-1));
}

std::vector<BendSequenceStep> SheetMetalOps::computeBendSequenceTable(const SheetMetalPartModel& model) {
    try {
        auto tab = ensureCCWPolygon(model.baseTabPolygonUV);
        auto plan = planBends(model,tab);
        layoutFlanges(model,tab,plan,false);
        std::vector<BendSequenceStep> steps;
        steps.reserve(plan.operations.size());
        for (auto& op : plan.operations) steps.push_back(std::move(op.step));
        return steps;
    } catch (const std::exception&) {
        return {};
    }
}

namespace {

struct ImportFace {
    FaceInspectionInfo info;
    std::vector<int> outerEdges;
};

struct ImportTopology {
    std::vector<ImportFace> faces;
    std::vector<EdgeInspectionInfo> edges;
    std::vector<std::vector<int>> neighbors;
    std::vector<bool> ripped;

    ImportTopology(const BrepBody& body, const std::vector<int>& rips)
        : faces(body.faceCount()+1), edges(body.edgeCount()+1),
          neighbors(edges.size()), ripped(edges.size()) {
        NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> edgeMap;
        for (int e = 1; e <= body.edgeCount(); ++e) {
            edgeMap.Add(body.edgeAt(e));
            edges[e] = body.inspectEdge(e);
        }
        for (int e : rips) {
            if (e < 1 || e >= static_cast<int>(edges.size())) throw std::invalid_argument("Rip edge index out of range");
            ripped[e] = true;
        }
        for (int f = 1; f <= body.faceCount(); ++f) {
            faces[f].info = body.inspectFace(f);
            const auto outer = BRepTools::OuterWire(body.faceAt(f));
            for (BRepTools_WireExplorer it(outer); it.More(); it.Next()) {
                const int e = edgeMap.FindIndex(it.Current());
                if (!e) continue;
                faces[f].outerEdges.push_back(e);
                neighbors[e].push_back(f);
            }
        }
    }

    // For a planar skin use the nearest facing parallel plane whose projected
    // footprint contains a sample from this face. Rim faces have no such mate.
    double skinDistance(const BrepBody& body, int index) const {
        const auto& face = faces[index];
        const auto normal = face.info.outwardNormal;
        double nearest = std::numeric_limits<double>::infinity();
        for (size_t j = 1; j < faces.size(); ++j) {
            const auto& other = faces[j].info;
            if (other.kind != AnalyticSurfaceKind::Plane || normal.dot(other.outwardNormal) > -0.99999) continue;
            const double d = (face.info.centroid-other.centroid).dot(normal);
            if (d <= geomTol || d >= nearest) continue;
            auto overlaps = [&](Vec3 sample) {
                BRepClass_FaceClassifier test(body.faceAt(static_cast<int>(j)),toGpPnt(sample-normal*d),1e-5);
                return test.State() == TopAbs_IN || test.State() == TopAbs_ON;
            };
            if (overlaps(face.info.centroid) || std::any_of(face.outerEdges.begin(),face.outerEdges.end(),
                [&](int e){return overlaps((edges[e].midPt+face.info.centroid)/2);})) nearest = d;
        }
        return nearest;
    }

    void ripOppositeSkin(const std::vector<int>& rips, double gauge) {
        auto paired = [&](int a, int b) {
            const auto& first = faces[a].info;
            const auto& second = faces[b].info;
            return first.kind == AnalyticSurfaceKind::Plane && second.kind == AnalyticSurfaceKind::Plane &&
                first.outwardNormal.dot(second.outwardNormal) < -0.99999 &&
                std::abs((first.centroid-second.centroid).dot(first.outwardNormal)-gauge) < 1e-4;
        };
        for (int rip : rips) {
            const auto& a = neighbors[rip];
            if (a.size() != 2 || edges[rip].kind != AnalyticCurveKind::Line) continue;
            for (size_t e = 1; e < edges.size(); ++e) {
                const auto& b = neighbors[e];
                if (b.size() != 2 || edges[e].kind != AnalyticCurveKind::Line ||
                    std::abs(edges[e].midTangent.dot(edges[rip].midTangent)) < 0.99999) continue;
                double offset = std::abs((edges[e].midPt-edges[rip].midPt).dot(edges[rip].midTangent));
                if (offset >= (edges[e].lengthMm+edges[rip].lengthMm)/2) continue;
                if ((paired(a[0],b[0]) && paired(a[1],b[1])) || (paired(a[0],b[1]) && paired(a[1],b[0])))
                    ripped[e] = true;
            }
        }
    }
};

struct ImportedPanel {
    int face, flange;
    Vec3 hingeA, hingeB, wallDir;
    double leg;
};

struct WallLink {
    int face, hinge, tangent, cylinder;
};

std::vector<WallLink> wallLinks(const ImportTopology& mesh, int parent) {
    std::vector<WallLink> links;
    for (int e : mesh.faces[parent].outerEdges) {
        if (mesh.ripped[e] || mesh.edges[e].kind != AnalyticCurveKind::Line) continue;
        for (int face : mesh.neighbors[e]) {
            if (face == parent) continue;
            const auto& adjacent = mesh.faces[face];
            if (adjacent.info.kind == AnalyticSurfaceKind::Plane) links.push_back({face,e,e,0});
            if (adjacent.info.kind != AnalyticSurfaceKind::Cylinder) continue;
            // A rounded bend joins its skins along the cylinder generators.
            for (int far : adjacent.outerEdges) {
                if (far == e || mesh.ripped[far] || mesh.edges[far].kind != AnalyticCurveKind::Line ||
                    std::abs(mesh.edges[e].midTangent.dot(mesh.edges[far].midTangent)) < 0.99999) continue;
                for (int next : mesh.neighbors[far])
                    if (next != parent && mesh.faces[next].info.kind == AnalyticSurfaceKind::Plane)
                        links.push_back({next,e,far,face});
            }
        }
    }
    return links;
}

int importedEdgeSlot(const ImportedPanel& p, const EdgeInspectionInfo& hinge) {
    const Vec3 tipA = p.hingeA+p.wallDir*p.leg, tipB = p.hingeB+p.wallDir*p.leg;
    const std::pair<Vec3,Vec3> slots[] = {{tipA,tipB},{p.hingeA,tipA},{tipB,p.hingeB}};
    for (int slot = 0; slot < 3; ++slot) {
        auto [a,b] = slots[slot];
        const Vec3 chord = b-a;
        if (std::abs(chord.normalized().dot(hinge.midTangent)) < 0.9999) continue;
        if ((hinge.midPt-a-chord*std::clamp((hinge.midPt-a).dot(chord)/chord.lengthSq(),0.,1.)).length() < 1e-4)
            return slot;
    }
    return -1;
}

} // namespace

Result<SheetMetalPartModel> SheetMetalOps::convertSolidToSheetMetal(
    const BrepBody& body, int baseIndex, const std::vector<int>& rips, double overrideT, double kFactor) {
    if (body.isNull() || body.solidCount() != 1 || baseIndex < 1 || baseIndex > body.faceCount() ||
        !std::isfinite(overrideT) || !std::isfinite(kFactor) || kFactor < 0 || kFactor > 1)
        return Result<SheetMetalPartModel>::failure(ErrorCode::InvalidInput,"Invalid sheet conversion input");
    try {
        ImportTopology mesh(body,rips);
        const auto& base = mesh.faces[baseIndex].info;
        if (base.kind != AnalyticSurfaceKind::Plane) throw std::invalid_argument("Select a planar base face");
        SheetMetalPartModel m;
        m.basePlane = base.localFrame;
        m.basePlane.zAxis = -base.outwardNormal;
        m.basePlane.yAxis = m.basePlane.zAxis.cross(m.basePlane.xAxis);
        const auto outer = BRepTools::OuterWire(body.faceAt(baseIndex));
        m.baseTabPolygonUV = ensureCCWPolygon(discretizeWireToUV(outer,m.basePlane));
        if (m.baseTabPolygonUV.size() < 3) throw std::invalid_argument("Base face has no usable outer profile");

        double detected = mesh.skinDistance(body,baseIndex);
        // A closed six-face block has no wall gauge. Distinguish a thin plate
        // from a box by its selected face dimensions. Box stock uses the
        // requested gauge, or the model preference when no gauge was supplied.
        bool block = mesh.faces.size() == 7 && std::all_of(mesh.faces.begin()+1,mesh.faces.end(),
            [](const ImportFace& face){return face.info.kind == AnalyticSurfaceKind::Plane && face.outerEdges.size()==4;});
        if (block) {
            double span = std::numeric_limits<double>::infinity();
            for (int e : mesh.faces[baseIndex].outerEdges) span = std::min(span,mesh.edges[e].lengthMm);
            bool cornerRip = std::any_of(rips.begin(),rips.end(),[&](int e) {
                return std::abs(mesh.edges[e].midTangent.dot(base.outwardNormal)) > 0.99999;
            });
            block = cornerRip || detected > 0.25*span || (overrideT > 0 && overrideT < detected-1e-4);
        }
        if (overrideT > 0) m.prefs.thicknessMm = overrideT;
        else if (!block && std::isfinite(detected)) m.prefs.thicknessMm = detected;
        else if (!block) throw std::invalid_argument("Could not measure sheet thickness. Supply a wall gauge");
        const double t = m.prefs.thicknessMm;
        if (!(t > 1e-4)) throw std::invalid_argument("Sheet thickness is too small");
        if (!block && std::isfinite(detected)) mesh.ripOppositeSkin(rips,detected);
        m.prefs.neutralKFactor = kFactor;
        m.prefs.innerBendRadiusMm = t;

        // Reconstruct supported through-holes of the selected skin.
        for (TopExp_Explorer it(body.faceAt(baseIndex),TopAbs_WIRE); it.More(); it.Next()) {
            if (outer.IsSame(it.Current())) continue;
            auto wire = TopoDS::Wire(it.Current());
            BRepTools_WireExplorer edges(wire);
            if (!edges.More()) continue;
            BRepAdaptor_Curve curve(edges.Current());
            edges.Next();
            if (curve.GetType()==GeomAbs_Circle && !edges.More()) {
                const auto circle = curve.Circle();
                m.cutouts.push_back({m.basePlane.projectToUV(toVec3(circle.Location())),true,2*circle.Radius(),0});
                continue;
            }
            const auto loop = ensureCCWPolygon(discretizeWireToUV(wire,m.basePlane));
            if (loop.size() != 4) throw std::invalid_argument("Base cutout cannot be represented by a sheet cutout");
            double x0=loop[0].x, x1=x0, y0=loop[0].y, y1=y0;
            for (size_t j=0;j<4;++j) {
                Vec2 edge = loop[(j+1)%4]-loop[j];
                if (std::min(std::abs(edge.x),std::abs(edge.y)) > 1e-4)
                    throw std::invalid_argument("Rectangular base cutout is rotated relative to the base frame");
                x0=std::min(x0,loop[j].x); x1=std::max(x1,loop[j].x);
                y0=std::min(y0,loop[j].y); y1=std::max(y1,loop[j].y);
            }
            m.cutouts.push_back({{(x0+x1)/2,(y0+y1)/2},false,x1-x0,y1-y0});
        }

        std::vector<bool> visited(mesh.faces.size());
        visited[baseIndex] = true;
        std::vector<int> flangeOfFace(mesh.faces.size(),-1);
        std::vector<ImportedPanel> queue{{baseIndex,-1,{},{},{},0}};
        bool importedRadius = false;
        for (size_t k=0; k<queue.size(); ++k) {
            const auto p = queue[k]; // Enqueuing children may reallocate the vector
            const auto& parent = mesh.faces[p.face].info;
            Vec3 parentN = -parent.outwardNormal;
            for (const auto& link : wallLinks(mesh,p.face)) {
                if (visited[link.face]) continue;
                const auto& wall = mesh.faces[link.face];
                if (block && std::abs(wall.info.outwardNormal.dot(base.outwardNormal)) > 0.99999) continue;
                if (!block && std::isfinite(detected) &&
                    std::abs(mesh.skinDistance(body,link.face)-detected) > std::max(1e-4,detected*0.02)) continue;
                const auto& hinge = mesh.edges[link.hinge];
                const auto& far = mesh.edges[link.tangent];
                Vec3 along = hinge.midTangent, out;
                FlangeSpec f;
                if (p.flange < 0) {
                    f.edgeStartUV = m.basePlane.projectToUV(hinge.startPt);
                    f.edgeEndUV = m.basePlane.projectToUV(hinge.endPt);
                    ResolvedFlangeEdge e;
                    if (!resolveFlangeEdgeUV(m.baseTabPolygonUV,f,e)) continue;
                    out = planeVector(m.basePlane,e.outwardDir);
                    along = planeVector(m.basePlane,e.edgeDir);
                } else {
                    f.parentFlangeIndex = p.flange;
                    f.parentEdgeSlot = importedEdgeSlot(p,hinge);
                    if (f.parentEdgeSlot < 0) continue;
                    const Vec3 width = (p.hingeB-p.hingeA).normalized();
                    out = f.parentEdgeSlot == 0 ? p.wallDir : f.parentEdgeSlot == 1 ? -width : width;
                    along = parentN.cross(out);
                    const double full = f.parentEdgeSlot == 0 ? (p.hingeB-p.hingeA).length() : p.leg;
                    f.widthRatio = std::min(1.,hinge.lengthMm/full);
                }
                Vec3 wallDir = wall.info.outwardNormal.cross(along).normalized();
                if ((wall.info.centroid-far.midPt).dot(wallDir) < 0) wallDir = -wallDir;
                f.bendAngleDeg = std::atan2(wallDir.dot(parentN),wallDir.dot(out))*180/kPi;
                if (std::abs(f.bendAngleDeg) < 1e-4 || std::abs(f.bendAngleDeg) >= 179.999) continue;
                double leg = 0;
                for (int edge : wall.outerEdges) {
                    const auto& ei = mesh.edges[edge];
                    leg = std::max({leg,(ei.startPt-far.midPt).dot(wallDir),(ei.endPt-far.midPt).dot(wallDir)});
                }
                if (leg <= geomTol || (!link.cylinder && leg <= t+1e-4 && !block)) continue;
                f.lengthMm = leg;
                f.inset = f.bendAngleDeg > 0 ? FlangeInsetMode::MaterialInside : FlangeInsetMode::MaterialOutside;
                if (link.cylinder) {
                    const auto& cyl = mesh.faces[link.cylinder].info;
                    const double inner = cyl.radius-(f.bendAngleDeg > 0 ? t : 0.0);
                    if (inner <= geomTol) throw std::invalid_argument("Cylinder radius is smaller than the sheet gauge");
                    if (importedRadius && std::abs(inner-m.prefs.innerBendRadiusMm)>1e-4)
                        throw std::invalid_argument("Imported bends have different inner radii");
                    m.prefs.innerBendRadiusMm = inner;
                    importedRadius = true;
                    f.inset = FlangeInsetMode::BendOutside;
                } else if (f.bendAngleDeg < 0) {
                    f.lengthMm += t*std::tan(std::abs(f.bendAngleDeg)*kPi/360);
                }
                Vec3 a = far.startPt, b = far.endPt;
                if ((b-a).dot(along) < 0) std::swap(a,b);
                int index = static_cast<int>(m.flanges.size());
                f.id = "flange_" + std::to_string(index+1);
                m.flanges.push_back(std::move(f));
                visited[link.face] = true;
                flangeOfFace[link.face] = index;
                queue.push_back({link.face,index,a,b,wallDir,leg});
            }
        }
        // A ripped side edge between two independently unfolded walls also
        // needs a physical slit in the formed part. Trim their meeting ends
        // using the standard closed-corner seam clearance.
        for (size_t e = 1; e < mesh.ripped.size(); ++e) {
            if (!mesh.ripped[e] || mesh.neighbors[e].size() != 2) continue;
            int a = flangeOfFace[mesh.neighbors[e][0]], b = flangeOfFace[mesh.neighbors[e][1]];
            if (a < 0 || b < 0 || a == b) continue;
            const auto& first = m.flanges[a];
            const auto& second = m.flanges[b];
            if (first.parentFlangeIndex == second.parentFlangeIndex &&
                std::abs(std::abs(first.bendAngleDeg)-90) < 1e-4 &&
                std::abs(first.bendAngleDeg-second.bendAngleDeg) < 1e-4) {
                auto seam = applyClosedCorner(m,a,b);
                if (!seam.ok()) return Result<SheetMetalPartModel>::failure(seam.code,seam.message);
            }
        }
        return Result<SheetMetalPartModel>::success(std::move(m));
    } catch (const Standard_Failure& ex) {
        return Result<SheetMetalPartModel>::failure(ErrorCode::DegenerateGeometry,
            ex.GetMessageString() ? ex.GetMessageString() : "OCCT sheet conversion failed");
    } catch (const std::exception& ex) {
        return Result<SheetMetalPartModel>::failure(ErrorCode::InvalidInput,ex.what());
    }
}
} // namespace ugnx
