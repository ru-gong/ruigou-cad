#include "ugnx/kernel/sheet_metal_ops.h"
#include "ugnx/kernel/modeling_ops.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepBndLib.hxx>
#include <BRepCheck_Analyzer.hxx>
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
        a += (pts[i] - pts.front()).cross(pts[(i + 1) % pts.size()] - pts.front());
    }
    return 0.5 * a;
}

bool finiteUV(Vec2 p) noexcept {
    return std::isfinite(p.x) && std::isfinite(p.y);
}

std::vector<Vec2> ensureCCWPolygon(const std::vector<Vec2>& raw) {
    std::vector<Vec2> clean;
    clean.reserve(raw.size());
    for (const Vec2& p : raw) {
        if (!finiteUV(p)) return {};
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
    // A hem is a separate return operation. A normal flange uses the very
    // same angle for its tangent positions, allowance and formed rotation.
    const double alpha = std::abs(flange.bendAngleDeg) * kPi / 180.0;
    if (!std::isfinite(alpha) || alpha >= kPi)
        throw std::invalid_argument("Flange angle must be less than 180 degrees in magnitude. Use a hem for a return");
    const double halfTan = std::tan(0.5 * alpha);

    switch (flange.inset) {
        case FlangeInsetMode::BendOutside:
            outSTan1 = 0.0;
            outStraightLeg = flange.lengthMm;
            break;
        case FlangeInsetMode::MaterialOutside:
            outSTan1 = -R * halfTan;
            outStraightLeg = flange.lengthMm - (R + T) * halfTan;
            break;
        case FlangeInsetMode::MaterialInside:
            outSTan1 = -(R + T) * halfTan;
            outStraightLeg = flange.lengthMm - (R + T) * halfTan;
            break;
        default:
            throw std::invalid_argument("Unknown flange inset mode");
    }
    if (!std::isfinite(outStraightLeg) || outStraightLeg <= 1e-6)
        throw std::invalid_argument("Bend setback leaves no straight flange leg");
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

        GC_MakeArcOfCircle arcLeft(to3D(curLeft_), to3D(midLeft), to3D(nextLeft));
        GC_MakeArcOfCircle arcRight(to3D(nextRight), to3D(midRight), to3D(curRight_));

        if (arcLeft.IsDone() && arcRight.IsDone()) {
            leftEdges_.push_back(BRepBuilderAPI_MakeEdge(arcLeft.Value()).Edge());
            rightEdgesForward_.push_back(BRepBuilderAPI_MakeEdge(arcRight.Value()).Edge());
        } else {
            throw std::runtime_error("Could not construct a constant-thickness bend");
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

std::vector<Vec2> sampledEdgeUV(const BRepAdaptor_Curve& c, const CoordinateSystem& plane,
                                bool reversed, bool forLaser) {
    std::vector<Vec2> points;
    const double first = c.FirstParameter(), last = c.LastParameter();
    if (c.GetType() == GeomAbs_Line) {
        points = {plane.projectToUV(toVec3(c.Value(first))),plane.projectToUV(toVec3(c.Value(last)))};
    } else {
        GCPnts_QuasiUniformDeflection disc(c, forLaser ? 0.005 : 0.02);
        if (disc.IsDone() && disc.NbPoints() >= 2) {
            for (int i = 1; i <= disc.NbPoints(); ++i)
                points.push_back(plane.projectToUV(toVec3(disc.Value(i))));
        } else if (forLaser && c.GetType() != GeomAbs_Circle) {
            throw std::runtime_error("Could not discretize flat cut contour");
        }
    }
    if (points.empty()) {
        constexpr int segments = 24; // Legacy preview only. Circular laser entities stay analytic.
        for (int i = 0; i <= segments; ++i)
            points.push_back(plane.projectToUV(toVec3(c.Value(first+(last-first)*i/segments))));
    }
    if (reversed) std::reverse(points.begin(),points.end());
    return points;
}

std::vector<Vec2> discretizeWireToUV(const TopoDS_Wire& wire, const CoordinateSystem& plane,
                                     bool forImport = false) {
    std::vector<Vec2> pts;
    int remaining = 0;
    if (forImport) {
        if (wire.IsNull()) throw std::invalid_argument("Missing sheet perimeter");
        for (TopExp_Explorer e(wire,TopAbs_EDGE); e.More(); e.Next()) ++remaining;
    }
    for (BRepTools_WireExplorer it(wire); it.More(); it.Next()) {
        if (BRep_Tool::Degenerated(it.Current())) continue;
        --remaining;
        const bool rev = it.Current().Orientation() == TopAbs_REVERSED;
        const auto edge = sampledEdgeUV(BRepAdaptor_Curve(it.Current()),plane,rev,forImport);
        if (forImport && !pts.empty() && (edge.front()-pts.back()).length() > 1e-4)
            throw std::invalid_argument("Discontinuous imported sheet perimeter");
        for (Vec2 uv : edge) {
            if (pts.empty() || (uv-pts.back()).length() > 1e-4) pts.push_back(uv);
        }
    }
    if (forImport && (remaining != 0 || pts.empty() || (pts.front()-pts.back()).length() > 1e-4))
        throw std::invalid_argument("Incomplete imported sheet perimeter");
    if (pts.size() >= 2 && (pts.front()-pts.back()).length() > 1e-4) pts.push_back(pts.front());
    return pts;
}

void appendFlatLoop(FlatPatternResult& result, const TopoDS_Wire& wire,
                    const CoordinateSystem& plane, bool outer) {
    FlatContourLoop2D loop;
    loop.isOuterBoundary = outer;
    bool approximated = false;
    int remaining = 0;
    for (TopExp_Explorer e(wire,TopAbs_EDGE); e.More(); e.Next()) ++remaining;
    auto& samples = loop.sampledLoopMm;
    for (BRepTools_WireExplorer it(wire); it.More(); it.Next()) {
        --remaining;
        const auto& edge = it.Current();
        if (BRep_Tool::Degenerated(edge)) continue;
        const bool rev = edge.Orientation() == TopAbs_REVERSED;
        BRepAdaptor_Curve curve(edge);
        const auto points = sampledEdgeUV(curve,plane,rev,true);
        if (!samples.empty() && (samples.back()-points.front()).length() > 1e-4)
            throw std::runtime_error("Discontinuous flat cut contour");
        samples.insert(samples.end(),points.begin()+(samples.empty() ? 0 : 1),points.end());

        if (curve.GetType() == GeomAbs_Circle) {
            FlatCurve2D arc;
            const auto circle = curve.Circle();
            arc.center = plane.projectToUV(toVec3(circle.Location()));
            arc.radiusMm = circle.Radius();
            arc.ccw = (circle.Axis().Direction().Dot(toGpDir(plane.zAxis)) > 0) != rev;
            arc.p1 = points.front();
            arc.p2 = points.back();
            if (std::abs(curve.LastParameter()-curve.FirstParameter()-2*kPi) < 1e-8) {
                arc.kind = FlatCurveKind::Circle;
            } else {
                const auto angle = [](Vec2 v) {
                    const double deg = std::atan2(v.y,v.x)*180/kPi;
                    return std::fmod(deg+360.,360.);
                };
                arc.kind = FlatCurveKind::Arc;
                arc.startAngleDeg = angle(arc.p1-arc.center);
                arc.endAngleDeg = angle(arc.p2-arc.center);
            }
            loop.curves.push_back(arc);
        } else {
            // The analytic contract has no spline primitive. Preserve the exact
            // edge on the solid and approximate just this edge for laser output.
            if (curve.GetType() != GeomAbs_Line) approximated = true;
            for (size_t i = 1; i < points.size(); ++i)
                loop.curves.push_back({FlatCurveKind::Line,points[i-1],points[i]});
        }
    }
    if (remaining != 0 || loop.curves.empty() || samples.empty() || (samples.front()-samples.back()).length() > 1e-4)
        throw std::runtime_error("Open flat cut contour");
    samples.back() = samples.front();
    // A seam on a cylindrical wall can split one circular hole into multiple arcs.
    auto& first = loop.curves.front();
    if (first.kind == FlatCurveKind::Arc && loop.curves.size() > 1 &&
        std::all_of(loop.curves.begin(),loop.curves.end(),[&](const FlatCurve2D& c) {
            return c.kind == FlatCurveKind::Arc && c.ccw == first.ccw &&
                   (c.center-first.center).length() < 1e-6 && std::abs(c.radiusMm-first.radiusMm) < 1e-6;
        })) {
        first.kind = FlatCurveKind::Circle;
        first.p2 = first.p1;
        first.startAngleDeg = 0;
        first.endAngleDeg = 360;
        loop.curves.resize(1);
    }
    if (approximated)
        result.warnings.emplace_back("Non-circular curved cut approximated by lines at 0.005 mm deflection");
    result.outerAndCutoutPolylinesMm.push_back(samples);
    result.analyticLoops.push_back(std::move(loop));
}

// Material geometry is measured at the mid-thickness surface. Only development
// uses the neutral radius, so a replayed straight bend consumes exactly its BA.
constexpr double geomTol = 1e-6;

Vec3 planeVector(const CoordinateSystem& cs, Vec2 v) {
    return cs.xAxis * v.x + cs.yAxis * v.y;
}

Vec3 sheetSkinNormal(const TopoDS_Face& face, const gp_Pln& plane) {
    // An indirect plane's U x V is opposite its placement axis. Treat that
    // independently of the topological reversal of a face in the solid.
    const auto dir = plane.Axis().Direction();
    Vec3 n{dir.X(),dir.Y(),dir.Z()};
    if (!plane.Direct()) n = -n;
    return face.Orientation() == TopAbs_REVERSED ? -n : n;
}

template<class BooleanOp>
TopoDS_Shape combine(const TopoDS_Shape& a, const TopoDS_Shape& b, bool rejectWarnings = false) {
    if (a.IsNull() || b.IsNull()) throw std::runtime_error("Missing sheet-metal Boolean operand");
    ShapeList arguments, tools;
    arguments.Append(a);
    tools.Append(b);
    BooleanOp op;
    op.SetArguments(arguments);
    op.SetTools(tools);
    op.SetNonDestructive(true);
    op.SetFuzzyValue(geomTol);
    op.Build();
    if (!op.IsDone() || op.HasErrors() || op.Shape().IsNull() || (rejectWarnings && op.HasWarnings()))
        throw std::runtime_error("Sheet-metal Boolean operation failed");
    return op.Shape();
}

double solidVolume(const TopoDS_Shape& shape) {
    GProp_GProps volume;
    BRepGProp::VolumeProperties(shape,volume,1e-8);
    const double v = std::abs(volume.Mass());
    if (!(v > 0) || !std::isfinite(v)) throw std::runtime_error("Invalid sheet-metal volume");
    return v;
}

// A successful Boolean can still be a no-op (e.g. a misplaced punch). Do not
// allow one effective tool to mask another failed tool in a multi-cut operation.
TopoDS_Shape removeStock(const TopoDS_Shape& stock, const TopoDS_Shape& tool, double expected = 0) {
    const double before = solidVolume(stock);
    auto cut = combine<BRepAlgoAPI_Cut>(stock,tool);
    const double removed = before-solidVolume(cut);
    if (removed <= 16*std::numeric_limits<double>::epsilon()*before)
        throw std::runtime_error("Sheet cutout did not remove material");
    if (expected > 0 && std::abs(removed-expected) > std::max(1e-7,expected*1e-5))
        throw std::runtime_error("Imported sheet opening did not cut its full panel thickness");
    return cut;
}

TopoDS_Shape flatCutFace(const BrepBody& blank, const CoordinateSystem& plane, double thickness) {
    // Read the skin directly so trimmed analytic edges survive without fitting
    // a new intersection curve. Split skins need a section to remove seams.
    const gp_Dir normal = toGpDir(plane.zAxis);
    const gp_Pnt top = toGpPnt(plane.toWorld({},thickness));
    TopoDS_Shape skin;
    for (TopExp_Explorer it(blank.shape(),TopAbs_FACE); it.More(); it.Next()) {
        const BRepAdaptor_Surface surface(TopoDS::Face(it.Current()),false);
        if (surface.GetType() != GeomAbs_Plane) continue;
        const auto support = surface.Plane();
        if (!support.Axis().Direction().IsParallel(normal,geomTol) || support.Distance(top) > geomTol) continue;
        if (!skin.IsNull()) {
            skin.Nullify();
            break;
        }
        skin = it.Current();
    }
    if (!skin.IsNull()) {
        // An affine development of a sketch bend can leave part of the
        // otherwise planar top skin represented by a spline surface.
        GProp_GProps area, volume;
        BRepGProp::SurfaceProperties(skin,area);
        BRepGProp::VolumeProperties(blank.shape(),volume);
        const double v = std::abs(volume.Mass());
        if (std::abs(area.Mass()*thickness-v) <= geomTol*std::max(1.,v)) return skin;
    }
    const auto box = blank.boundingBox();
    const Vec2 center = plane.projectToUV(box.center());
    const double extent = box.diagonal()+1;
    const gp_Pln middle(toGpPnt(plane.toWorld(center,thickness/2)),normal);
    return unifySheetMetal(combine<BRepAlgoAPI_Common>(
        blank.shape(),BRepBuilderAPI_MakeFace(middle,-extent,extent,-extent,extent).Face()));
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

// The public cutout type and its persisted JSON have only four fields. Keep
// native circles and rectangles unchanged. A wire block starts with a reserved
// negative width ('WIRE'), version -1, {panel, edge count}, and an approximation
// flag (header.circular). Panel zero is the base. Panel i+1 is measured from
// flange i's tip towards its hinge. Following
// zero-width records store each vertex and the signed bulge of its outgoing
// edge (tan(sweep/4)). A lone, truncated or malformed record is never a cut.
constexpr double wireTag = -static_cast<double>(0x57495245);
struct CutVertex {
    Vec2 start;
    double bulge;
};
struct PanelCut {
    size_t panel = 0;
    SheetCutoutSpec simple;
    std::vector<CutVertex> edges;
    bool approximated = false;
};

std::vector<PanelCut> readPanelCuts(const SheetMetalPartModel& m) {
    std::vector<PanelCut> result;
    for (size_t i = 0; i < m.cutouts.size();) {
        const auto& c = m.cutouts[i++];
        if (!finiteUV(c.centerUV) || !std::isfinite(c.diameterOrWidthMm) || !std::isfinite(c.heightMm))
            throw std::invalid_argument("Non-finite sheet cutout");
        if (c.diameterOrWidthMm != wireTag) {
            if (c.diameterOrWidthMm <= 1e-4 || (!c.circular && c.heightMm <= 1e-4))
                throw std::invalid_argument("Sheet cutout dimensions must be positive");
            result.push_back({0,c});
            continue;
        }
        const double panel = c.centerUV.x, count = c.centerUV.y;
        if (c.heightMm != -1 || panel < 0 || panel > m.flanges.size() || panel != std::floor(panel) ||
            count < 2 || count > m.cutouts.size()-i || count != std::floor(count))
            throw std::invalid_argument("Malformed imported sheet contour header");
        PanelCut cut;
        cut.panel = static_cast<size_t>(panel);
        cut.approximated = c.circular;
        for (size_t j = 0; j < static_cast<size_t>(count); ++j) {
            const auto& e = m.cutouts[i++];
            if (e.diameterOrWidthMm != 0 || e.circular || !finiteUV(e.centerUV) ||
                !std::isfinite(e.heightMm) || std::abs(e.heightMm) > 1+geomTol)
                throw std::invalid_argument("Malformed imported sheet contour edge");
            cut.edges.push_back({e.centerUV,e.heightMm});
        }
        result.push_back(std::move(cut));
    }
    return result;
}

TopoDS_Face contourFace(const std::vector<CutVertex>& vertices, const CoordinateSystem& cs) {
    BRepBuilderAPI_MakeWire wire;
    for (size_t i = 0; i < vertices.size(); ++i) {
        const auto& [a,bulge] = vertices[i];
        const Vec2 b = vertices[(i+1)%vertices.size()].start;
        const Vec2 chord = b-a;
        if (chord.length() <= geomTol) throw std::invalid_argument("Degenerate panel cutout edge");
        const auto p = toGpPnt(cs.toWorld(a)), q = toGpPnt(cs.toWorld(b));
        if (bulge == 0) {
            wire.Add(BRepBuilderAPI_MakeEdge(p,q).Edge());
        } else {
            const Vec2 mid = a + chord/2 + Vec2{chord.y,-chord.x}*(bulge/2);
            GC_MakeArcOfCircle arc(p,toGpPnt(cs.toWorld(mid)),q);
            if (!arc.IsDone()) throw std::invalid_argument("Invalid panel cutout arc");
            wire.Add(BRepBuilderAPI_MakeEdge(arc.Value()).Edge());
        }
        if (!wire.IsDone()) throw std::invalid_argument("Disconnected panel cutout");
    }
    const gp_Pln plane(toGpPnt(cs.origin),toGpDir(cs.zAxis));
    BRepBuilderAPI_MakeFace face(plane,wire.Wire(),true);
    if (!face.IsDone() || !BRepCheck_Analyzer(face.Face()).IsValid())
        throw std::invalid_argument("Invalid closed panel cutout");
    return face.Face();
}

std::vector<std::pair<Vec2,Vec2>> materialSpans(const SheetMetalPartModel& m,
        const std::vector<Vec2>& tab, Vec2 origin, Vec2 along) {
    auto spans = lineSpans(tab,origin,along);
    auto subtract = [&](double first, double last) {
        std::vector<std::pair<Vec2,Vec2>> remaining;
        for (const auto& [a,b] : spans) {
            double low = (a-origin).dot(along), high = (b-origin).dot(along);
            if (low < std::min(first,high)-geomTol)
                remaining.emplace_back(a,origin+along*std::min(first,high));
            if (std::max(last,low) < high-geomTol)
                remaining.emplace_back(origin+along*std::max(last,low),b);
        }
        spans = std::move(remaining);
    };
    for (const auto& cut : readPanelCuts(m)) {
        if (cut.panel || spans.empty()) continue;
        if (!cut.edges.empty()) {
            // One concave wire can interrupt a bend at several separate chords.
            const auto face = contourFace(cut.edges,m.basePlane);
            const auto line = BRepBuilderAPI_MakeEdge(toGpPnt(m.basePlane.toWorld(spans.front().first)),
                                                       toGpPnt(m.basePlane.toWorld(spans.back().second))).Edge();
            auto overlap = combine<BRepAlgoAPI_Common>(face,line);
            for (TopExp_Explorer it(overlap,TopAbs_EDGE); it.More(); it.Next()) {
                BRepAdaptor_Curve edge(TopoDS::Edge(it.Current()));
                auto at = [&](double u) {
                    return (m.basePlane.projectToUV(toVec3(edge.Value(u)))-origin).dot(along);
                };
                const double a = at(edge.FirstParameter()), b = at(edge.LastParameter());
                subtract(std::min(a,b),std::max(a,b));
            }
            continue;
        }
        const auto& hole = cut.simple;
        const double halfWidth = hole.diameterOrWidthMm/2;
        if (hole.circular) {
            Vec2 center = hole.centerUV-origin;
            double perpendicular = along.cross(center);
            if (std::abs(perpendicular) >= halfWidth) continue;
            double halfChord = std::sqrt(halfWidth*halfWidth-perpendicular*perpendicular);
            subtract(center.dot(along)-halfChord,center.dot(along)+halfChord);
        } else {
            const double halfHeight = hole.heightMm/2;
            const auto c = hole.centerUV;
            auto chord = lineSpans({c+Vec2{-halfWidth,-halfHeight},c+Vec2{halfWidth,-halfHeight},
                                    c+Vec2{halfWidth,halfHeight},c+Vec2{-halfWidth,halfHeight}},origin,along);
            if (!chord.empty())
                subtract((chord.front().first-origin).dot(along),(chord.front().second-origin).dot(along));
        }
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
    const double a = 2*std::asin(std::sqrt(std::min(1.,std::abs(f.jogOffsetMm)/(4*midRadius))));
    return std::copysign(std::min(kPi / 4, a) * 180.0 / kPi, f.jogOffsetMm);
}

BendPlan planBends(const SheetMetalPartModel& m, const std::vector<Vec2>& tab) {
    const double t = m.prefs.thicknessMm, r = std::max(0.1, m.prefs.innerBendRadiusMm);
    const double k = m.prefs.neutralKFactor;
    if (!(t > 1e-4) || !std::isfinite(t) || !(k >= 0 && k <= 1) ||
        !std::isfinite(m.prefs.innerBendRadiusMm) || m.prefs.innerBendRadiusMm < 0 || tab.size() < 3)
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
        if (!std::isfinite(f.bendAngleDeg) || std::abs(f.bendAngleDeg) >= 180)
            throw std::invalid_argument("Flange angle must be less than 180 degrees in magnitude. Use a hem for a return");
        if (!std::isfinite(f.lengthMm) || !std::isfinite(f.widthRatio) ||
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

CoordinateSystem flangeCutFrame(const BuiltFlangePose& pose) {
    // Derive a right-handed frame from the actual tip and hinge direction.
    // The signed bend angle must not mirror the stored arc bulges on replay.
    const Vec3 x = (pose.tip.b-pose.tip.a).normalized();
    const Vec3 y = -pose.tip.outward.normalized();
    const Vec3 z = x.cross(y);
    if (std::abs(z.dot(pose.tip.normal)) < 1-geomTol)
        throw std::invalid_argument("Inconsistent flange cutout frame");
    return {pose.tip.a,x,y,z.normalized()};
}

TopoDS_Shape punchContour(const TopoDS_Shape& stock, const PanelCut& cut,
                        const CoordinateSystem& frame, double thickness) {
    const auto face = contourFace(cut.edges,frame);
    GProp_GProps props;
    BRepGProp::SurfaceProperties(face,props,1e-8);
    if (!(props.Mass() > 0)) throw std::invalid_argument("Empty sheet cutout");
    const Vec3 extent = frame.zAxis*(thickness/2+std::min(0.001,thickness/10));
    const auto start = placed(face,RigidTransform::translation(-extent));
    const auto tool = BRepPrimAPI_MakePrism(start,toGpVec(extent*2),true).Shape();
    return removeStock(stock,tool,props.Mass()*thickness);
}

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

// A straight portion of stock has a rigid map from its mid-surface to the
// developed sheet. Keep each straight run, including jog webs and hem returns.
struct PanelMap {
    Vec3 origin, normal, along, out;
    Vec2 flatOrigin, flatAlong;
    double width = 0, length = 0; // Base panels use the tab polygon instead.
};

struct FlangeLayout {
    std::vector<BuiltFlangePose> poses;
    std::vector<FlatPatternBendLine> lines;
    std::vector<TopoDS_Shape> solids;
    std::vector<std::vector<TopoDS_Shape>> trims; // base at 0, flange i at i+1
    std::vector<PanelMap> panels;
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
            if (!makeSolids)
                layout.panels.push_back({point,normal,along,out,flat,flatAlong,width,distance});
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

void addBasePanels(const SheetMetalModel& model, const BendPlan& plan, std::vector<PanelMap>& panels) {
    const auto& cs = model.basePlane;
    auto add = [&](Vec2 sample) {
        const Placement pose = placementAt(plan.sketches,sample);
        panels.push_back({pose.world.applyPoint(cs.toWorld({},model.prefs.thicknessMm/2)),
                          pose.world.applyVector(cs.zAxis),pose.world.applyVector(cs.xAxis),
                          pose.world.applyVector(cs.yAxis),pose.flatShift,{1,0}});
    };
    if (plan.sketches.empty()) add({});
    // Each rigid patch of a bent web meets at least one tangent line.
    for (const auto& fold : plan.sketches) {
        for (const auto& [a,b] : fold.spans) {
            const Vec2 offset = fold.across*(fold.setback+2*geomTol);
            add((a+b)/2-offset);
            add((a+b)/2+offset);
        }
    }
}

bool onPanel(const PanelMap& panel, Vec3 point, Vec3 faceNormal, const SheetMetalModel& model,
             const std::vector<Vec2>& tab, const BendPlan& plan) {
    constexpr double tol = 1e-5;
    const Vec3 delta = point-panel.origin;
    const double half = model.prefs.thicknessMm/2;
    if (panel.normal.cross(faceNormal).length() > geomTol ||
        std::abs(std::abs(delta.dot(panel.normal))-half) > tol) return false;
    const Vec2 local{delta.dot(panel.along),delta.dot(panel.out)};
    if (panel.width > 0)
        return local.x >= -tol && local.x <= panel.width+tol &&
               local.y >= -tol && local.y <= panel.length+tol;

    // Different web segments may share a plane after multiple sketched bends.
    // Check both the original footprint and its actual placement.
    const auto spans = lineSpans(tab,local,{1,0});
    if (std::none_of(spans.begin(),spans.end(),[&](const auto& s) {
            return local.x >= s.first.x-tol && local.x <= s.second.x+tol;
        })) return false;
    for (const auto& fold : plan.sketches)
        if (std::abs(fold.distance(local)) < fold.setback-tol) return false;
    const auto pose = placementAt(plan.sketches,local);
    const Vec3 expected = pose.world.applyPoint(model.basePlane.toWorld(local,half));
    return (expected-(point-panel.normal*delta.dot(panel.normal))).length() < tol &&
           (pose.flatShift-panel.flatOrigin).length() < tol;
}

struct Opening {
    int face;
    Vec3 normal, center;
    double area;
    TopoDS_Face profile;
    int mate = -1;
};

// A mouth by itself proves neither hole depth nor exit shape. Pair the two
// opposed skins at the measured gauge, check coincident projected areas, then
// probe the entire intervening prism (two matching blind pockets can coexist).
std::vector<Opening> sheetOpenings(const BrepBody& body, double gauge) {
    std::vector<Opening> mouths;
    for (int i = 1; i <= body.faceCount(); ++i) {
        const auto& face = body.faceAt(i);
        const BRepAdaptor_Surface surface(face,false);
        if (surface.GetType() != GeomAbs_Plane) continue;
        const auto plane = surface.Plane();
        const Vec3 normal = sheetSkinNormal(face,plane);
        const auto outer = BRepTools::OuterWire(face);
        if (outer.IsNull()) throw std::invalid_argument("Missing planar sheet boundary");
        for (TopExp_Explorer wi(face,TopAbs_WIRE); wi.More(); wi.Next()) {
            if (wi.Current().IsSame(outer)) continue;
            // Adding plane curves to the new face must not modify the imported solid.
            const auto wire = TopoDS::Wire(BRepBuilderAPI_Transform(wi.Current(),gp_Trsf(),true).Shape());
            BRepBuilderAPI_MakeFace make(plane,wire,true);
            if (!make.IsDone() || !BRepCheck_Analyzer(make.Face()).IsValid())
                throw std::invalid_argument("Invalid inner wire on sheet face " + std::to_string(i));
            GProp_GProps props;
            BRepGProp::SurfaceProperties(make.Face(),props,1e-8);
            if (!(props.Mass() > geomTol*geomTol) || !std::isfinite(props.Mass()))
                throw std::invalid_argument("Degenerate sheet opening");
            mouths.push_back({i,normal,toVec3(props.CentreOfMass()),props.Mass(),make.Face()});
        }
    }
    for (size_t i = 0; i < mouths.size(); ++i) {
        auto& a = mouths[i];
        if (a.mate >= 0) continue;
        const Vec3 inward = -a.normal*gauge;
        const double areaTol = std::max(1e-10,1e-6*a.area);
        for (size_t j = i+1; j < mouths.size(); ++j) {
            auto& b = mouths[j];
            if (b.mate >= 0 || (a.normal+b.normal).length() > geomTol ||
                (a.center+inward-b.center).length() > 1e-5 || std::abs(a.area-b.area) > areaTol) continue;
            auto projected = placed(b.profile,RigidTransform::translation(-inward));
            // An empty intersection is evidence only for a clean Boolean.
            const auto shared = combine<BRepAlgoAPI_Common>(a.profile,projected,true);
            GProp_GProps overlap;
            BRepGProp::SurfaceProperties(shared,overlap,1e-8);
            if (!(std::abs(overlap.Mass()-a.area) <= areaTol)) continue;
            const auto probe = BRepPrimAPI_MakePrism(a.profile,toGpVec(inward),true).Shape();
            const auto obstruction = combine<BRepAlgoAPI_Common>(body.shape(),probe,true);
            if (TopExp_Explorer(obstruction,TopAbs_SOLID).More()) continue;
            a.mate = static_cast<int>(j);
            b.mate = static_cast<int>(i);
            break;
        }
    }
    return mouths;
}

void transferPanelCuts(const SheetMetalModel& model, const std::vector<Vec2>& tab,
                       const BendPlan& plan, std::vector<PanelMap>& panels,
                       const BrepBody& formed, FlatPatternResult& result) {
    const double t = model.prefs.thicknessMm;
    const auto& plane = model.basePlane;
    const Vec3 z = plane.zAxis;
    addBasePanels(model,plan,panels);
    TopoDS_Shape blank = result.unfoldedSolid3D.shape();
    bool changed = false;
    const auto holes = sheetOpenings(formed,t);
    for (size_t i = 0; i < holes.size(); ++i) {
        const auto& hole = holes[i];
        if (hole.mate < 0) {
            result.warnings.emplace_back("Skipped blind, stepped or unpaired opening on face " +
                                         std::to_string(hole.face));
            continue;
        }
        if (static_cast<size_t>(hole.mate) < i) continue;
        // Map the entire trimmed face, including spline edges, in one isometry.
        const auto wire = BRepTools::OuterWire(hole.profile);
        BRepTools_WireExplorer edges(wire);
        if (!edges.More()) throw std::runtime_error("Empty through-cut wire");
        BRepAdaptor_Curve first(edges.Current());
        const Vec3 p = toVec3(first.Value(first.FirstParameter()));
        const auto panel = std::find_if(panels.begin(),panels.end(),[&](const PanelMap& candidate) {
            return onPanel(candidate,p,hole.normal,model,tab,plan);
        });
        if (panel == panels.end()) {
            result.warnings.emplace_back("Skipped opening outside a matching planar sheet panel");
            continue;
        }
        const double offset = (p-panel->origin).dot(panel->normal);
        gp_Trsf unfold;
        unfold.SetDisplacement(
            gp_Ax3(toGpPnt(panel->origin+panel->normal*offset),toGpDir(panel->normal),toGpDir(panel->along)),
            gp_Ax3(toGpPnt(plane.toWorld(panel->flatOrigin,t/2)),toGpDir(z),
                   toGpDir(planeVector(plane,panel->flatAlong))));
        const auto profile = BRepBuilderAPI_Transform(hole.profile,unfold,true).Shape();
        // A downstream cut can enlarge one already represented by the model.
        const auto stock = combine<BRepAlgoAPI_Common>(blank,profile,true);
        if (!TopExp_Explorer(stock,TopAbs_FACE).More()) continue;
        const auto below = placed(profile,RigidTransform::translation(-z*t));
        const auto tool = BRepPrimAPI_MakePrism(below,toGpVec(z*(2*t)),true).Shape();
        blank = removeStock(blank,tool);
        changed = true;
    }
    if (changed) {
        BrepBody cutBlank(unifySheetMetal(blank));
        if (cutBlank.solidCount() != 1 || !cutBlank.isValidSolid())
            throw std::runtime_error("Transferred cutouts left an invalid or disconnected blank");
        result.unfoldedSolid3D = std::move(cutBlank);
    }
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

    if (!std::isfinite(T) || T <= 1e-4) {
        return Result<BrepBody>::failure(ErrorCode::InvalidInput, "Sheet thickness must be positive");
    }

    const std::vector<Vec2> ccwTab = ensureCCWPolygon(model.baseTabPolygonUV);
    if (ccwTab.size() < 3 || !(signedArea2D(ccwTab) > geomTol*geomTol)) {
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
        const auto cuts = readPanelCuts(model);
        // Punch flange-local wires before the union, so a nearby parallel return
        // is not pierced by the same tool. The pose follows unbend/replay.
        for (const auto& cut : cuts) {
            if (cut.panel == 0) continue;
            const auto index = cut.panel-1;
            auto& wall = layout.solids.at(index);
            wall = punchContour(wall,cut,flangeCutFrame(layout.poses.at(index)),T);
        }
        if (plan.sketches.empty()) currentSolid = attachFlanges(currentSolid);

        // Native cutouts are editable base-plane punches. Preserve the ability
        // to notch an edge, but reject failed, empty or invalid Boolean results.
        for (const auto& cut : cuts) {
            if (cut.panel) continue;
            if (!cut.edges.empty()) {
                auto mid = model.basePlane;
                mid.origin = mid.toWorld({},T/2);
                currentSolid = punchContour(currentSolid,cut,mid,T);
                continue;
            }
            const auto& s = cut.simple;
            const double pad = std::min(0.001,T/10);
            TopoDS_Shape tool;
            if (s.circular) {
                CoordinateSystem cs = model.basePlane;
                cs.origin = model.basePlane.toWorld(s.centerUV,-pad);
                tool = BRepPrimAPI_MakeCylinder(toGpAx2(cs),s.diameterOrWidthMm/2,T+2*pad).Shape();
            } else {
                const double hw = s.diameterOrWidthMm/2, hh = s.heightMm/2;
                tool = makeBoxFromUVRect(model.basePlane,s.centerUV,{1,0},{0,1},-hw,hw,-hh,hh,-pad,T+pad);
            }
            currentSolid = removeStock(currentSolid,tool);
        }

        // 5. Stamped Formed Features (Dimple, Bead, Louver) when formed
        if (!model.currentlyUnbent && !model.formedFeatures.empty()) {
            for (const SheetBeadOrDimpleSpec& feat : model.formedFeatures) {
                if (!finiteUV(feat.startUV) || !finiteUV(feat.endUV) ||
                    !std::isfinite(feat.depthMm) || !std::isfinite(feat.widthOrDiaMm) ||
                    feat.depthMm <= 0 || feat.widthOrDiaMm <= 0)
                    throw std::invalid_argument("Invalid stamped feature dimensions");
                const double depth = std::max(0.2, feat.depthMm);
                const double w = std::max(2.0 * T + 0.5, feat.widthOrDiaMm);

                if (feat.kind == SheetBeadOrDimpleSpec::Kind::Dimple) {
                    CoordinateSystem bossCs = model.basePlane;
                    bossCs.origin = model.basePlane.toWorld(feat.startUV, 0.5 * T);
                    const double rOuterBase = 0.5 * w + T;
                    const double rOuterTop = std::max(0.5, rOuterBase - 0.25 * depth);
                    TopoDS_Shape outerDome =
                        BRepPrimAPI_MakeCone(toGpAx2(bossCs), rOuterBase, rOuterTop, depth + 0.5 * T).Shape();

                    currentSolid = combine<BRepAlgoAPI_Fuse>(currentSolid,outerDome);

                    CoordinateSystem cavCs = model.basePlane;
                    cavCs.origin = model.basePlane.toWorld(feat.startUV, -0.5 * T);
                    const double rInnerBase = std::max(0.3, 0.5 * w);
                    const double rInnerTop = std::max(0.2, rInnerBase - 0.25 * depth);
                    TopoDS_Shape innerCav =
                        BRepPrimAPI_MakeCone(toGpAx2(cavCs), rInnerBase, rInnerTop, depth + 0.5 * T).Shape();

                    currentSolid = removeStock(currentSolid,innerCav);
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
                    currentSolid = combine<BRepAlgoAPI_Fuse>(currentSolid,outerBead);

                    const double innerHalfW = std::max(0.2, 0.5 * w - T);
                    const double uOpenPad = T;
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
                    currentSolid = removeStock(currentSolid,innerChannel);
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
    if (openChainUV.size() < 2 || !std::isfinite(widthMm) || std::abs(widthMm) <= 1e-4 ||
        !std::isfinite(prefs.thicknessMm) || prefs.thicknessMm <= 1e-4 ||
        !std::isfinite(prefs.innerBendRadiusMm) || prefs.innerBendRadiusMm < 0 ||
        !std::all_of(openChainUV.begin(),openChainUV.end(),finiteUV)) {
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

            if (std::abs(signedTurn) >= kPi - 1e-3)
                throw std::invalid_argument("Contour flange reverses direction at a vertex");
            if (std::abs(signedTurn) > 1e-4) {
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
            const double straightLen = segLen - cornerTrim[i] - cornerTrim[i + 1];
            ribbon.addStraight(straightLen);

            if (i + 1 < n - 1 && std::abs(cornerTurnAngle[i + 1]) > 1e-4) {
                const double actualMidR = cornerTrim[i + 1] / std::tan(0.5 * std::abs(cornerTurnAngle[i + 1]));
                const double actualInnerR = actualMidR - 0.5 * T;
                if (actualInnerR < 0.05)
                    throw std::invalid_argument("Contour corner is too short for the material thickness");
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

        BrepBody flange(prism.Shape());
        if (flange.solidCount() != 1 || !flange.isValidSolid())
            throw std::invalid_argument("Contour flange did not form a valid solid");
        return Result<BrepBody>::success(std::move(flange));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::DegenerateGeometry,
            e.GetMessageString() ? e.GetMessageString() : "OCCT makeContourFlange failure");
    } catch (const std::exception& e) {
        return Result<BrepBody>::failure(ErrorCode::DegenerateGeometry, e.what());
    }
}

Result<FlatPatternResult> SheetMetalOps::generateFlatPattern(const SheetMetalPartModel& model) {
    return generateFlatPatternFromCurrentBody(model,nullptr);
}

Result<FlatPatternResult> SheetMetalOps::generateFlatPatternFromCurrentBody(
        const SheetMetalModel& model, const BrepBody* currentFormedBody) {
    try {
        if (currentFormedBody && (currentFormedBody->isNull() || currentFormedBody->solidCount() != 1 ||
                                  !currentFormedBody->isValidSolid()))
            return Result<FlatPatternResult>::failure(ErrorCode::InvalidInput,"Invalid current sheet-metal solid");
        SheetMetalPartModel unbentModel = model;
        unbentModel.currentlyUnbent = true;

        auto unfoldedRes = buildSheetMetalBody(unbentModel);
        if (!unfoldedRes.ok()) {
            return Result<FlatPatternResult>::failure(unfoldedRes.code, unfoldedRes.message);
        }

        FlatPatternResult result;
        for (const auto& cut : readPanelCuts(model)) {
            if (cut.approximated)
                result.warnings.emplace_back("Imported non-circular curve approximated at 0.005 mm deflection");
        }
        result.unfoldedSolid3D = std::move(*unfoldedRes.value);

        const auto ccwTab = ensureCCWPolygon(model.baseTabPolygonUV);
        auto plan = planBends(model,ccwTab);
        auto layout = layoutFlanges(model,ccwTab,plan,false);
        result.bendLines = std::move(layout.lines);
        if (currentFormedBody)
            transferPanelCuts(model,ccwTab,plan,layout.panels,*currentFormedBody,result);
        result.flatBody = result.unfoldedSolid3D;

        const auto& plane = model.basePlane;
        const auto section = flatCutFace(result.flatBody,plane,model.prefs.thicknessMm);
        for (TopExp_Explorer it(section,TopAbs_FACE); it.More(); it.Next()) {
            const auto face = TopoDS::Face(it.Current());
            const auto outer = BRepTools::OuterWire(face);
            if (outer.IsNull()) continue;
            appendFlatLoop(result,outer,plane,true);
            for (TopExp_Explorer wire(face,TopAbs_WIRE); wire.More(); wire.Next()) {
                if (!wire.Current().IsSame(outer))
                    appendFlatLoop(result,TopoDS::Wire(wire.Current()),plane,false);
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

    if (!std::isfinite(bendAngleDeg) || std::abs(bendAngleDeg) >= 180 || !std::isfinite(lengthMm) ||
        !std::isfinite(widthRatio) || !std::isfinite(hemLengthMm))
        return Result<int>::failure(ErrorCode::InvalidInput,"Invalid flange dimensions");
    FlangeSpec spec;
    spec.id = "flange_" + std::to_string(model.flanges.size() + 1);
    spec.lengthMm = lengthMm;
    spec.bendAngleDeg = bendAngleDeg;
    spec.widthRatio = std::clamp(widthRatio, 0.05, 1.0);
    spec.inset = inset;
    spec.hasHem = addHem;
    spec.hemLengthMm = std::max(0.5, hemLengthMm);

    const double thickness = model.prefs.thicknessMm;
    try {
        double setback, leg;
        computeFlangeSetbackAndLeg(spec,std::max(0.1,model.prefs.innerBendRadiusMm),thickness,setback,leg);
    } catch (const std::invalid_argument& ex) {
        return Result<int>::failure(ErrorCode::InvalidInput,ex.what());
    }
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
            if (faces[f].info.kind == AnalyticSurfaceKind::Plane) {
                const auto& face = body.faceAt(f);
                faces[f].info.outwardNormal = sheetSkinNormal(face,BRepAdaptor_Surface(face,false).Plane());
            }
            const auto outer = BRepTools::OuterWire(body.faceAt(f));
            for (BRepTools_WireExplorer it(outer); it.More(); it.Next()) {
                const int e = edgeMap.FindIndex(it.Current());
                if (!e) continue;
                faces[f].outerEdges.push_back(e);
                neighbors[e].push_back(f);
            }
        }
    }

    // A centroid can fall inside a cutout, or project onto a blind pocket's
    // floor. Prefer an opposed plane backing more of the actual perimeter.
    double skinDistance(const BrepBody& body, int index) const {
        const auto& face = faces[index];
        const auto normal = face.info.outwardNormal;
        double nearest = std::numeric_limits<double>::infinity();
        double best = 0;
        for (size_t j = 1; j < faces.size(); ++j) {
            const auto& other = faces[j].info;
            if (other.kind != AnalyticSurfaceKind::Plane || (normal+other.outwardNormal).length() > geomTol) continue;
            const double d = (face.info.centroid-other.centroid).dot(normal);
            if (d <= geomTol) continue;
            auto overlaps = [&](Vec3 sample) {
                BRepClass_FaceClassifier test(body.faceAt(static_cast<int>(j)),toGpPnt(sample-normal*d),1e-5);
                return test.State() == TopAbs_IN || test.State() == TopAbs_ON;
            };
            double score = 0;
            for (int e : face.outerEdges) {
                if (overlaps(edges[e].midPt)) score += edges[e].lengthMm;
                else if (overlaps((edges[e].midPt+face.info.centroid)/2)) score += 0.25*edges[e].lengthMm;
            }
            if (score == 0 && overlaps(face.info.centroid)) score = geomTol;
            if (score > best || (score == best && score > 0 && d < nearest)) {
                best = score;
                nearest = d;
            }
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

void storeOpening(SheetMetalPartModel& m, size_t panel, const CoordinateSystem& frame,
                  const Opening& opening) {
    if (std::abs(std::abs((opening.center-frame.origin).dot(frame.zAxis))-m.prefs.thicknessMm/2) > 1e-5 ||
        opening.normal.cross(frame.zAxis).length() > geomTol)
        throw std::invalid_argument("Opening is off the reconstructed panel skin");
    const auto wire = BRepTools::OuterWire(opening.profile);
    std::vector<CutVertex> vertices;
    bool approximated = false;
    bool circle = true;
    Vec2 center, previous;
    double radius = 0, sweep = 0;
    int edgeCount = 0;
    for (TopExp_Explorer it(wire,TopAbs_EDGE); it.More(); it.Next()) ++edgeCount;
    for (BRepTools_WireExplorer it(wire); it.More(); it.Next()) {
        --edgeCount;
        const auto& edge = it.Current();
        const bool rev = edge.Orientation() == TopAbs_REVERSED;
        BRepAdaptor_Curve curve(edge);
        auto at = [&](double u) { return frame.projectToUV(toVec3(curve.Value(u))); };
        double start = curve.FirstParameter(), end = curve.LastParameter();
        if (rev) std::swap(start,end);
        if (!vertices.empty() && (previous-at(start)).length() > 1e-5)
            throw std::invalid_argument("Discontinuous imported sheet opening");
        previous = at(end);
        if (curve.GetType() == GeomAbs_Circle) {
            const auto c = curve.Circle();
            Vec2 origin = frame.projectToUV(toVec3(c.Location()));
            if (vertices.empty()) {
                center = origin;
                radius = c.Radius();
            }
            if ((origin-center).length() > geomTol || std::abs(c.Radius()-radius) > geomTol) circle = false;
            const double sign = c.Axis().Direction().Dot(toGpDir(frame.zAxis)) > 0 ? 1 : -1;
            const double angle = (end-start)*sign;
            sweep += angle;
            // Keep each bulge bounded, including a periodic full circle on a wall.
            const int pieces = std::abs(angle) > kPi+1e-8 ? 2 : 1;
            for (int i = 0; i < pieces; ++i)
                vertices.push_back({at(start+(end-start)*i/pieces),std::tan(angle/(4*pieces))});
        } else {
            circle = false;
            if (curve.GetType() != GeomAbs_Line) approximated = true;
            const auto samples = sampledEdgeUV(curve,frame,rev,true);
            for (size_t j = 1; j < samples.size(); ++j)
                vertices.push_back({samples[j-1],0});
        }
    }
    if (edgeCount != 0 || vertices.empty() || (previous-vertices.front().start).length() > 1e-5)
        throw std::invalid_argument("Incomplete imported sheet opening");

    if (!panel && circle && std::abs(std::abs(sweep)-2*kPi) < 1e-7) {
        m.cutouts.push_back({center,true,2*radius,0});
        return;
    }
    if (!panel && !approximated && vertices.size() == 4) {
        Vec2 low = vertices.front().start, high = low;
        bool rectangle = true;
        for (size_t i = 0; i < vertices.size(); ++i) {
            const auto& [a,bulge] = vertices[i];
            const Vec2 d = vertices[(i+1)%vertices.size()].start-a;
            if (bulge != 0 || std::min(std::abs(d.x),std::abs(d.y)) > geomTol) rectangle = false;
            low = {std::min(low.x,a.x),std::min(low.y,a.y)};
            high = {std::max(high.x,a.x),std::max(high.y,a.y)};
        }
        if (rectangle) {
            m.cutouts.push_back({(low+high)/2,false,high.x-low.x,high.y-low.y});
            return;
        }
    }
    m.cutouts.push_back({{static_cast<double>(panel),static_cast<double>(vertices.size())},
                         approximated,wireTag,-1});
    for (const auto& v : vertices) m.cutouts.push_back({v.start,false,0,v.bulge});
}

// An unmatched mouth can also be a stepped through-hole. Isolate the void
// connected to this skin and verify that it stops within the measured gauge.
double blindPocketVolume(const BrepBody& body, const Opening& mouth, double gauge) {
    const Vec3 inward = -mouth.normal;
    const auto probe = BRepPrimAPI_MakePrism(mouth.profile,toGpVec(inward*gauge),true).Shape();
    const auto voids = combine<BRepAlgoAPI_Cut>(probe,body.shape(),true);
    gp_Trsf toLocal;
    toLocal.SetTransformation(gp_Ax3(toGpPnt(mouth.center),toGpDir(inward)));
    constexpr double depthTol = 1e-5;
    double volume = 0;
    for (TopExp_Explorer it(voids,TopAbs_SOLID); it.More(); it.Next()) {
        const auto& cavity = it.Current();
        Bnd_Box bounds;
        BRepBndLib::AddOptimal(BRepBuilderAPI_Transform(cavity,toLocal,false).Shape(),bounds,false,false);
        if (bounds.IsVoid() || bounds.IsOpen())
            throw std::invalid_argument("Invalid sheet pocket bounds");
        // A second blind pocket on the far skin is measured from its own mouth.
        if (bounds.CornerMin().Z() > depthTol) continue;
        if (!(bounds.CornerMax().Z() < gauge-depthTol) || !BRepCheck_Analyzer(cavity).IsValid())
            throw std::invalid_argument("Stepped or unverified sheet opening on face " +
                                        std::to_string(mouth.face));
        volume += solidVolume(cavity);
    }
    if (!(volume > 0 && volume < mouth.area*gauge))
        throw std::invalid_argument("Could not verify blind pocket on face " + std::to_string(mouth.face));
    return volume;
}

double importOpenings(SheetMetalPartModel& m, const BrepBody& body, const std::vector<ImportedPanel>& panels,
                      double gauge) {
    const auto openings = sheetOpenings(body,gauge);
    if (openings.empty()) return 0;
    auto plan = planBends(m,m.baseTabPolygonUV);
    auto layout = layoutFlanges(m,m.baseTabPolygonUV,plan,false);
    addBasePanels(m,plan,layout.panels);
    std::vector<int> panelOfFace(body.faceCount()+1,-1);
    for (const auto& p : panels) panelOfFace[p.face] = p.flange+1;
    double omittedVolume = 0;
    for (size_t i = 0; i < openings.size(); ++i) {
        const auto& a = openings[i];
        if (a.mate < 0) {
            // The selected panel face can be opposite the machined skin.
            if (panelOfFace[a.face] < 0 && std::none_of(layout.panels.begin(),layout.panels.end(),
                [&](const PanelMap& panel) { return onPanel(panel,a.center,a.normal,m,m.baseTabPolygonUV,plan); }))
                throw std::invalid_argument("Unpaired opening outside a recognized sheet panel");
            omittedVolume += blindPocketVolume(body,a,gauge);
            continue;
        }
        if (static_cast<size_t>(a.mate) < i) continue;
        const auto& b = openings[a.mate];
        const auto& mouth = panelOfFace[a.face] >= 0 ? a : b;
        const int panel = panelOfFace[mouth.face];
        if (panel < 0)
            throw std::invalid_argument("Through-cut outside a recognized sheet panel");
        CoordinateSystem frame = m.basePlane;
        frame.origin = frame.toWorld({},m.prefs.thicknessMm/2);
        if (panel > 0) frame = flangeCutFrame(layout.poses.at(panel-1));
        storeOpening(m,static_cast<size_t>(panel),frame,mouth);
    }
    return omittedVolume;
}

void validateSheetConversion(const SheetMetalPartModel& m, const BrepBody& source, double omittedVolume) {
    if (m.flanges.empty()) {
        // A thick block can reproduce its own volume exactly as one extrusion.
        // Test the transverse span as well, independently of edge subdivision.
        const auto& tab = m.baseTabPolygonUV;
        Vec2 longest;
        for (size_t i = 0; i < tab.size(); ++i) {
            const auto d = tab[(i+1)%tab.size()]-tab[i];
            if (d.lengthSq() > longest.lengthSq()) longest = d;
        }
        const auto axis = longest.normalized();
        for (const Vec2 dir : {axis,Vec2{-axis.y,axis.x}}) {
            double lo = 0, hi = 0;
            for (const auto& p : tab) {
                const double s = (p-tab.front()).dot(dir);
                lo = std::min(lo,s);
                hi = std::max(hi,s);
            }
            if (m.prefs.thicknessMm > (hi-lo)/4+geomTol)
                throw std::invalid_argument("Selected gauge exceeds a quarter of the plate span");
        }
    }
    // Compare formed volume. The flat allowance depends on K and does not in
    // general preserve volume. Allow for outer-curve sampling and bend relief.
    auto rebuilt = SheetMetalOps::buildSheetMetalBody(m);
    if (!rebuilt.ok()) throw std::invalid_argument("Sheet reconstruction failed: " + rebuilt.message);
    const double before = solidVolume(source.shape());
    const double after = solidVolume(rebuilt.value->shape());
    // Laser stock retains the material removed in later blind machining.
    const double expected = before + omittedVolume;
    const double tolerance = m.flanges.empty() ? 0.005 : 0.03;
    if (!std::isfinite(expected) || std::abs(expected-after) > before*tolerance)
        throw std::invalid_argument("Reconstructed sheet volume disagrees with source (" +
                                    std::to_string(after) + " vs " + std::to_string(expected) + " mm^3)");
}

} // namespace

Result<SheetMetalPartModel> SheetMetalOps::convertSolidToSheetMetal(
    const BrepBody& body, int baseIndex, const std::vector<int>& rips, double overrideT, double kFactor) {
    if (body.isNull() || body.solidCount() != 1 || baseIndex < 1 || baseIndex > body.faceCount() ||
        !std::isfinite(overrideT) || overrideT < 0 || !std::isfinite(kFactor) || kFactor < 0 || kFactor > 1)
        return Result<SheetMetalPartModel>::failure(ErrorCode::InvalidInput,"Invalid sheet conversion input");
    try {
        if (!body.isValidSolid()) throw std::invalid_argument("Invalid source sheet solid");
        ImportTopology mesh(body,rips);
        const auto& base = mesh.faces[baseIndex].info;
        if (base.kind != AnalyticSurfaceKind::Plane) throw std::invalid_argument("Select a planar base face");
        SheetMetalPartModel m;
        m.basePlane = base.localFrame;
        m.basePlane.zAxis = -base.outwardNormal;
        m.basePlane.yAxis = m.basePlane.zAxis.cross(m.basePlane.xAxis);
        const auto outer = BRepTools::OuterWire(body.faceAt(baseIndex));
        m.baseTabPolygonUV = ensureCCWPolygon(discretizeWireToUV(outer,m.basePlane,true));
        if (m.baseTabPolygonUV.size() < 3) throw std::invalid_argument("Base face has no usable outer profile");

        const double detected = mesh.skinDistance(body,baseIndex);
        if (!std::isfinite(detected) || detected <= 1e-4)
            throw std::invalid_argument("Could not verify an opposite planar sheet skin");
        const double t = overrideT > 0 ? overrideT : detected;
        if (t <= 1e-4 || std::abs(t-detected) > std::max(1e-5,0.005*detected))
            throw std::invalid_argument("Requested sheet gauge disagrees with the measured skin separation");
        m.prefs.thicknessMm = t;
        mesh.ripOppositeSkin(rips,detected);
        m.prefs.neutralKFactor = kFactor;
        m.prefs.innerBendRadiusMm = t;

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
                if (std::abs(mesh.skinDistance(body,link.face)-detected) > std::max(1e-5,detected*0.005)) continue;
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
                if (leg <= geomTol || (!link.cylinder && leg <= t+1e-4)) continue;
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
        const double omittedVolume = importOpenings(m,body,queue,detected);
        validateSheetConversion(m,body,omittedVolume);
        return Result<SheetMetalPartModel>::success(std::move(m),
            omittedVolume > 0 ? "Blind machining omitted from sheet cutouts" : "");
    } catch (const Standard_Failure& ex) {
        return Result<SheetMetalPartModel>::failure(ErrorCode::DegenerateGeometry,
            ex.GetMessageString() ? ex.GetMessageString() : "OCCT sheet conversion failed");
    } catch (const std::exception& ex) {
        return Result<SheetMetalPartModel>::failure(ErrorCode::InvalidInput,ex.what());
    }
}
} // namespace ugnx
