#include "ugnx/kernel/sheet_metal_ops.h"
#include "ugnx/kernel/modeling_ops.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeCone.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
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
#include <NCollection_IndexedMap.hxx>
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
#include <numbers>
#include <sstream>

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
    double fullEdgeLen = 0.0;
    double uStart = 0.0;
    double uEnd = 0.0;
    double flangeWidth = 0.0;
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
    if ((mid - tabCenter).dot(outN) < 0.0) {
        std::swap(a, b);
        dir = -dir;
        outN = -outN;
    }

    const double ratio = std::clamp(flange.widthRatio, 0.05, 1.0);
    const double w = len * ratio;

    out.p0 = a;
    out.p1 = b;
    out.edgeDir = dir;
    out.outwardDir = outN;
    out.fullEdgeLen = len;
    out.flangeWidth = w;
    out.uStart = 0.5 * (len - w);
    out.uEnd = 0.5 * (len + w);
    return true;
}

void computeFlangeSetbackAndLeg(
    const FlangeSpec& flange,
    double R,
    double T,
    double& outSTan1,
    double& outStraightLeg) {
    const double alpha = std::clamp(std::abs(flange.bendAngleDeg) * kPi / 180.0, 1e-3, 0.98 * kPi);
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
    const double ossb = (std::max(0.0, innerRadiusMm) + std::max(0.0, thicknessMm)) * std::tan(0.5 * angleRad);
    const double ba = computeBendAllowance(bendAngleDeg, innerRadiusMm, thicknessMm, kFactor);
    return 2.0 * ossb - ba;
}

Result<BrepBody> SheetMetalOps::buildSheetMetalBody(const SheetMetalPartModel& model) {
    const double T = model.prefs.thicknessMm;
    const double R = std::max(0.1, model.prefs.innerBendRadiusMm);
    const double K = std::clamp(model.prefs.neutralKFactor, 0.0, 1.0);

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

        // 2. Break vertical sharp corners of Base Tab if requested
        if (model.breakCornerRadiusMm > 1e-4) {
            BrepBody tempTab(currentSolid);
            std::vector<EdgeBlendItem> cornerBlends;
            for (int e = 1; e <= tempTab.edgeCount(); ++e) {
                const EdgeInspectionInfo einfo = tempTab.inspectEdge(e);
                if (einfo.kind == AnalyticCurveKind::Line &&
                    std::abs(std::abs(einfo.midTangent.dot(zNormal)) - 1.0) < 1e-3) {
                    cornerBlends.push_back({e, model.breakCornerRadiusMm, model.breakCornerRadiusMm});
                }
            }
            if (!cornerBlends.empty()) {
                auto blendRes = ModelingOps::edgeBlend(tempTab, cornerBlends);
                if (blendRes.ok()) {
                    currentSolid = blendRes.value->shape();
                }
            }
        }

        // 3. Process Flanges (Setbacks + Relief Cuts + Either 3D Formed Bends or Unfolded Flat Extensions)
        for (const FlangeSpec& flange : model.flanges) {
            ResolvedFlangeEdge edgeInfo;
            if (!resolveFlangeEdgeUV(ccwTab, flange, edgeInfo)) {
                continue;
            }

            double sTan1 = 0.0;
            double straightLeg = flange.lengthMm;
            computeFlangeSetbackAndLeg(flange, R, T, sTan1, straightLeg);

            // Cut setback zone over [uStart, uEnd] where sTan1 < 0
            if (sTan1 < -1e-5) {
                const TopoDS_Shape setbackCutBox = makeBoxFromUVRect(
                    model.basePlane,
                    edgeInfo.p0,
                    edgeInfo.edgeDir,
                    edgeInfo.outwardDir,
                    edgeInfo.uStart - 1e-4,
                    edgeInfo.uEnd + 1e-4,
                    sTan1,
                    0.5,
                    -0.5 * T,
                    1.5 * T);
                if (!setbackCutBox.IsNull()) {
                    BRepAlgoAPI_Cut cutSetback(currentSolid, setbackCutBox);
                    if (cutSetback.IsDone()) {
                        currentSolid = cutSetback.Shape();
                    }
                }
            }

            // Cut automatic tear-relief slots on both sides of partial-width tab flanges
            if (flange.widthRatio < 0.999 && model.prefs.reliefWidthMm > 1e-4) {
                const double relW = model.prefs.reliefWidthMm;
                const double relDepth = std::max(model.prefs.reliefDepthMm, std::abs(sTan1) + R + 0.5 * T);

                for (const bool leftSide : {true, false}) {
                    const double u0 = leftSide ? (edgeInfo.uStart - relW) : edgeInfo.uEnd;
                    const double u1 = leftSide ? edgeInfo.uStart : (edgeInfo.uEnd + relW);
                    if (u1 <= 0.0 || u0 >= edgeInfo.fullEdgeLen) {
                        continue;
                    }
                    const TopoDS_Shape reliefSlot = makeBoxFromUVRect(
                        model.basePlane,
                        edgeInfo.p0,
                        edgeInfo.edgeDir,
                        edgeInfo.outwardDir,
                        std::max(-0.1, u0),
                        std::min(edgeInfo.fullEdgeLen + 0.1, u1),
                        -relDepth,
                        0.5,
                        -0.5 * T,
                        1.5 * T);
                    if (!reliefSlot.IsNull()) {
                        BRepAlgoAPI_Cut cutRel(currentSolid, reliefSlot);
                        if (cutRel.IsDone()) {
                            currentSolid = cutRel.Shape();
                        }
                    }
                }
            }

            const double overlapTail = std::min(1.0, 0.5 * T);

            if (model.currentlyUnbent || std::abs(flange.bendAngleDeg) <= 1e-3) {
                // Unbent state: flat extension of exact Bend Allowance + unfolded leg + jog + hem!
                const double ba = computeBendAllowance(flange.bendAngleDeg, R, T, K);
                double flatExtension = ba + straightLeg;

                if (flange.hasJog && std::abs(flange.jogOffsetMm) > 1e-4) {
                    constexpr double kJogDeg = 45.0;
                    const double jogRad = kJogDeg * kPi / 180.0;
                    const double jogDiag = std::max(0.2, std::abs(flange.jogOffsetMm) / std::sin(jogRad));
                    flatExtension += 2.0 * computeBendAllowance(kJogDeg, R, T, K) + jogDiag;
                }
                if (flange.hasHem && flange.hemLengthMm > 1e-4) {
                    const double rHem = std::max(0.3, 0.35 * T);
                    flatExtension += computeBendAllowance(180.0, rHem, T, K) + flange.hemLengthMm;
                }

                const TopoDS_Shape flatFlangePlate = makeBoxFromUVRect(
                    model.basePlane,
                    edgeInfo.p0,
                    edgeInfo.edgeDir,
                    edgeInfo.outwardDir,
                    edgeInfo.uStart,
                    edgeInfo.uEnd,
                    sTan1 - overlapTail,
                    sTan1 + flatExtension,
                    0.0,
                    T);
                if (!flatFlangePlate.IsNull()) {
                    BRepAlgoAPI_Fuse fuseFlat(currentSolid, flatFlangePlate);
                    if (fuseFlat.IsDone()) {
                        currentSolid = fuseFlat.Shape();
                    }
                }
            } else {
                // Formed 3D state: build exact constant-thickness cross-section in meridian plane (s, z)
                // Section CSYS:
                //   origin = world point at (p0 + edgeDir * uStart) on basePlane (Z = 0)
                //   xAxis  = world outward horizontal direction (s)
                //   yAxis  = basePlane.zAxis (+z)
                //   zAxis  = xAxis x yAxis (extrusion axis along flange edge!)
                const Vec3 worldX = (model.basePlane.xAxis * edgeInfo.outwardDir.x +
                                     model.basePlane.yAxis * edgeInfo.outwardDir.y)
                                        .normalized();
                const Vec3 worldY = zNormal;
                const Vec3 worldZ = worldX.cross(worldY).normalized(); //Note: points along -edgeDir or +edgeDir
                const Vec3 worldEdgeDir = (model.basePlane.xAxis * edgeInfo.edgeDir.x +
                                           model.basePlane.yAxis * edgeInfo.edgeDir.y)
                                              .normalized();

                CoordinateSystem secCsys;
                secCsys.origin = model.basePlane.toWorld(edgeInfo.p0 + edgeInfo.edgeDir * edgeInfo.uStart, 0.0);
                secCsys.xAxis = worldX;
                secCsys.yAxis = worldY;
                secCsys.zAxis = worldZ;

                SheetRibbonBuilder2D ribbon(secCsys, T, Vec2{sTan1 - overlapTail, 0.5 * T}, Vec2{1.0, 0.0});
                ribbon.addStraight(overlapTail);

                const double bendRad = flange.bendAngleDeg * kPi / 180.0;
                ribbon.addArc(bendRad, R);

                if (flange.hasJog && std::abs(flange.jogOffsetMm) > 1e-4) {
                    const double leg1 = std::max(0.5, straightLeg * 0.4);
                    const double leg2 = std::max(0.5, straightLeg * 0.6);
                    constexpr double kJogAngleRad = 45.0 * kPi / 180.0;
                    const double signJog = (flange.jogOffsetMm >= 0.0) ? 1.0 : -1.0;
                    const double rMid = R + 0.5 * T;
                    const double arcDeltaNormal = 2.0 * rMid * (1.0 - std::cos(kJogAngleRad));
                    const double remOffset = std::max(0.1, std::abs(flange.jogOffsetMm) - arcDeltaNormal);
                    const double jogWeb = remOffset / std::sin(kJogAngleRad);

                    ribbon.addStraight(leg1);
                    ribbon.addArc(-signJog * kJogAngleRad, R);
                    ribbon.addStraight(jogWeb);
                    ribbon.addArc(signJog * kJogAngleRad, R);
                    ribbon.addStraight(leg2);
                } else {
                    ribbon.addStraight(straightLeg);
                }

                if (flange.hasHem && flange.hemLengthMm > 1e-4) {
                    const double rHem = std::max(0.3, 0.35 * T);
                    const double hemCurlSign = (flange.bendAngleDeg >= 0.0) ? 1.0 : -1.0;
                    ribbon.addArc(hemCurlSign * kPi, rHem);
                    ribbon.addStraight(flange.hemLengthMm);
                }

                const TopoDS_Face crossSecFace = ribbon.buildClosedFace();
                if (!crossSecFace.IsNull()) {
                    BRepPrimAPI_MakePrism flangePrism(
                        crossSecFace,
                        toGpVec(worldEdgeDir * edgeInfo.flangeWidth),
                        true);
                    if (flangePrism.IsDone()) {
                        ShapeList args, tools;
                        args.Append(currentSolid);
                        tools.Append(flangePrism.Shape());
                        BRepAlgoAPI_Fuse fuseFlange;
                        fuseFlange.SetArguments(args);
                        fuseFlange.SetTools(tools);
                        fuseFlange.SetRunParallel(true);
                        fuseFlange.SetFuzzyValue(1e-5);
                        fuseFlange.Build();
                        if (fuseFlange.IsDone()) {
                            currentSolid = fuseFlange.Shape();
                        }
                    }
                }
            }
        }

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

        currentSolid = unifySheetMetal(currentSolid);
        return Result<BrepBody>::success(BrepBody(currentSolid));
    } catch (const Standard_Failure& e) {
        return Result<BrepBody>::failure(
            ErrorCode::BooleanFailed,
            e.GetMessageString() ? e.GetMessageString() : "OCCT buildSheetMetalBody failure");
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

        const double T = model.prefs.thicknessMm;
        const double R = std::max(0.1, model.prefs.innerBendRadiusMm);
        const double K = std::clamp(model.prefs.neutralKFactor, 0.0, 1.0);
        const std::vector<Vec2> ccwTab = ensureCCWPolygon(model.baseTabPolygonUV);

        // 1. Extract exact 2D Outer Contour + Cutout Polylines & Total Laser-Cut Perimeter from bottom Z=0 face
        const Vec3 bottomNormal = -model.basePlane.zAxis.normalized();
        int bottomFaceIdx = 0;
        double bestArea = -1.0;

        for (int f = 1; f <= result.unfoldedSolid3D.faceCount(); ++f) {
            const FaceInspectionInfo finfo = result.unfoldedSolid3D.inspectFace(f);
            if (finfo.kind == AnalyticSurfaceKind::Plane &&
                finfo.outwardNormal.dot(bottomNormal) > 0.99 &&
                finfo.areaMm2 > bestArea) {
                bestArea = finfo.areaMm2;
                bottomFaceIdx = f;
            }
        }

        double minU = 1e30, maxU = -1e30;
        double minV = 1e30, maxV = -1e30;

        if (bottomFaceIdx >= 1) {
            const TopoDS_Face& botFace = result.unfoldedSolid3D.faceAt(bottomFaceIdx);
            GProp_GProps lprops;
            BRepGProp::LinearProperties(botFace, lprops, true, false);
            result.totalCutPerimeterMm = std::max(0.0, lprops.Mass());

            const TopoDS_Wire outerW = BRepTools::OuterWire(botFace);
            if (!outerW.IsNull()) {
                result.outerAndCutoutPolylinesMm.push_back(discretizeWireToUV(outerW, model.basePlane));
            }
            for (TopExp_Explorer wExp(botFace, TopAbs_WIRE); wExp.More(); wExp.Next()) {
                const TopoDS_Wire& w = TopoDS::Wire(wExp.Current());
                if (!outerW.IsNull() && w.IsSame(outerW)) {
                    continue;
                }
                result.outerAndCutoutPolylinesMm.push_back(discretizeWireToUV(w, model.basePlane));
            }

            for (const auto& loop : result.outerAndCutoutPolylinesMm) {
                for (const Vec2& uv : loop) {
                    minU = std::min(minU, uv.x);
                    maxU = std::max(maxU, uv.x);
                    minV = std::min(minV, uv.y);
                    maxV = std::max(maxV, uv.y);
                }
            }
        }

        if (minU <= maxU && minV <= maxV) {
            result.blankWidthMm = maxU - minU;
            result.blankHeightMm = maxV - minV;
        }

        // 2. Populate exact Bend Centerlines, Tangent Lines & Manufacturing Callouts
        auto formatOneDecimal = [](double val) -> std::string {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(1) << val;
            return oss.str();
        };

        for (const FlangeSpec& flange : model.flanges) {
            if (std::abs(flange.bendAngleDeg) <= 1e-3) {
                continue;
            }
            ResolvedFlangeEdge edgeInfo;
            if (!resolveFlangeEdgeUV(ccwTab, flange, edgeInfo)) {
                continue;
            }

            double sTan1 = 0.0;
            double straightLeg = flange.lengthMm;
            computeFlangeSetbackAndLeg(flange, R, T, sTan1, straightLeg);

            const double ba = computeBendAllowance(flange.bendAngleDeg, R, T, K);
            const double sCenter = sTan1 + 0.5 * ba;
            const double sTan2 = sTan1 + ba;

            const Vec2 baseA = edgeInfo.p0 + edgeInfo.edgeDir * edgeInfo.uStart;
            const Vec2 baseB = edgeInfo.p0 + edgeInfo.edgeDir * edgeInfo.uEnd;

            FlatPatternBendLine bl;
            bl.tan1StartMm = baseA + edgeInfo.outwardDir * sTan1;
            bl.tan1EndMm = baseB + edgeInfo.outwardDir * sTan1;
            bl.startMm = baseA + edgeInfo.outwardDir * sCenter;
            bl.endMm = baseB + edgeInfo.outwardDir * sCenter;
            bl.tan2StartMm = baseA + edgeInfo.outwardDir * sTan2;
            bl.tan2EndMm = baseB + edgeInfo.outwardDir * sTan2;
            bl.bendAngleDeg = flange.bendAngleDeg;
            bl.innerRadiusMm = R;
            bl.callout = std::string(flange.bendAngleDeg >= 0.0 ? "UP " : "DOWN ") +
                         formatOneDecimal(std::abs(flange.bendAngleDeg)) + "° R" +
                         formatOneDecimal(R);
            result.bendLines.push_back(std::move(bl));

            if (flange.hasHem && flange.hemLengthMm > 1e-4) {
                const double rHem = std::max(0.3, 0.35 * T);
                const double baHem = computeBendAllowance(180.0, rHem, T, K);
                double legSpan = straightLeg;
                if (flange.hasJog && std::abs(flange.jogOffsetMm) > 1e-4) {
                    constexpr double kJogDeg = 45.0;
                    const double jogDiag =
                        std::max(0.2, std::abs(flange.jogOffsetMm) / std::sin(kJogDeg * kPi / 180.0));
                    legSpan += 2.0 * computeBendAllowance(kJogDeg, R, T, K) + jogDiag;
                }
                const double sHemTan1 = sTan2 + legSpan;
                const double sHemCenter = sHemTan1 + 0.5 * baHem;
                const double sHemTan2 = sHemTan1 + baHem;

                FlatPatternBendLine hemLine;
                hemLine.tan1StartMm = baseA + edgeInfo.outwardDir * sHemTan1;
                hemLine.tan1EndMm = baseB + edgeInfo.outwardDir * sHemTan1;
                hemLine.startMm = baseA + edgeInfo.outwardDir * sHemCenter;
                hemLine.endMm = baseB + edgeInfo.outwardDir * sHemCenter;
                hemLine.tan2StartMm = baseA + edgeInfo.outwardDir * sHemTan2;
                hemLine.tan2EndMm = baseB + edgeInfo.outwardDir * sHemTan2;
                hemLine.bendAngleDeg = (flange.bendAngleDeg >= 0.0) ? 180.0 : -180.0;
                hemLine.innerRadiusMm = rHem;
                hemLine.callout = std::string(flange.bendAngleDeg >= 0.0 ? "UP " : "DOWN ") +
                                  "180.0° R" + formatOneDecimal(rHem);
                result.bendLines.push_back(std::move(hemLine));
            }
        }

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
    if (ei.closed || (ei.kind != AnalyticCurveKind::Line && (ei.endPt - ei.startPt).length() < 1e-3)) {
        return Result<int>::failure(
            ErrorCode::InvalidInput,
            "Sheet metal flange requires a straight linear 3D edge");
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
            const Vec2 exMid = (existing.edgeStartUV + existing.edgeEndUV) * 0.5;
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

    FlangeSpec spec;
    spec.id = "flange_" + std::to_string(model.flanges.size() + 1);
    spec.edgeSideIndex = (matchedSegIndex >= 0) ? matchedSegIndex : static_cast<int>(model.flanges.size());
    spec.edgeStartUV = chosenA;
    spec.edgeEndUV = chosenB;
    spec.lengthMm = std::max(0.5, lengthMm);
    spec.bendAngleDeg = bendAngleDeg;
    spec.widthRatio = std::clamp(widthRatio, 0.05, 1.0);
    spec.inset = inset;
    spec.hasHem = addHem;
    spec.hemLengthMm = std::max(0.5, hemLengthMm);

    model.flanges.push_back(std::move(spec));
    return Result<int>::success(static_cast<int>(model.flanges.size() - 1));
}

} // namespace ugnx
