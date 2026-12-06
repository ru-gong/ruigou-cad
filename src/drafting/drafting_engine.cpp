#include "ugnx/drafting/drawing_sheet.h"
#include "ugnx/drafting/pmi_gdt.h"

#include "ugnx/kernel/analysis_ops.h"

#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <GCPnts_UniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <GeomAbs_CurveType.hxx>
#include <HLRAlgo_Projector.hxx>
#include <HLRBRep_Algo.hxx>
#include <HLRBRep_HLRToShape.hxx>
#include <NCollection_List.hxx>
#include <Precision.hxx>
#include <TopExp_Explorer.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Pnt2d.hxx>

#include <QColor>
#include <QFileInfo>
#include <QFont>
#include <QFontMetricsF>
#include <QMarginsF>
#include <QPageLayout>
#include <QPageSize>
#include <QPainter>
#include <QPainterPath>
#include <QPdfWriter>
#include <QPen>
#include <QPolygonF>
#include <QRectF>
#include <QString>

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <optional>
#include <sstream>
#include <unordered_map>

namespace ugnx {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::string formatCleanNum(double v, int maxDecimals = 3) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(maxDecimals) << v;
    std::string s = oss.str();
    if (s.find('.') != std::string::npos) {
        while (!s.empty() && s.back() == '0') {
            s.pop_back();
        }
        if (!s.empty() && s.back() == '.') {
            s.pop_back();
        }
    }
    return (s == "-0" || s.empty()) ? "0" : s;
}

std::string formatDimVal(double v) {
    std::ostringstream oss;
    if (std::abs(v - std::round(v)) < 1e-3) {
        oss << static_cast<long long>(std::llround(v));
    } else {
        oss << std::fixed << std::setprecision(2) << v;
        std::string s = oss.str();
        while (!s.empty() && s.back() == '0') s.pop_back();
        if (!s.empty() && s.back() == '.') s.pop_back();
        return s;
    }
    return oss.str();
}

std::string formatScaleRatio(double scale) {
    if (std::abs(scale - 1.0) < 1e-3) return "1:1";
    if (scale > 1.0) {
        return formatCleanNum(scale, 1) + ":1";
    }
    if (scale > 1e-6) {
        return "1:" + formatCleanNum(1.0 / scale, 1);
    }
    return "1:1";
}

std::string xmlEscape(const std::string& in) {
    std::string out;
    out.reserve(in.size() + 8);
    for (char c : in) {
        switch (c) {
        case '&': out += "&amp;"; break;
        case '<': out += "&lt;"; break;
        case '>': out += "&gt;"; break;
        case '"': out += "&quot;"; break;
        case '\'': out += "&apos;"; break;
        default: out.push_back(c); break;
        }
    }
    return out;
}

std::string sanitizeDxfText(const std::string& in) {
    std::string out;
    out.reserve(in.size());
    for (char c : in) {
        if (c == '\r' || c == '\n') {
            out.push_back(' ');
        } else {
            out.push_back(c);
        }
    }
    return out;
}

// Viewing CSYS for GB/T 14689 & ISO First-Angle Projection
// Note: In HLRAlgo_Projector(gp_Ax2(Origin, N, Vx)):
//   X_proj = (P - Origin) . Vx  (screen right)
//   Y_proj = (P - Origin) . (N x Vx) (screen up)
//   Z_proj = (P - Origin) . N   (toward observer eye; higher Z hides lower Z)
gp_Ax2 buildViewProjectorAx2(
    StandardViewOrientation orient,
    const Vec3& center,
    const CoordinateSystem& sectionPlane) {
    const gp_Pnt loc(center.x, center.y, center.z);
    switch (orient) {
    case StandardViewOrientation::Front:
    case StandardViewOrientation::SheetMetalFlatPattern:
        // Observer at -Y looking toward +Y; +X right, +Z up
        return gp_Ax2(loc, gp_Dir(0.0, -1.0, 0.0), gp_Dir(1.0, 0.0, 0.0));
    case StandardViewOrientation::Back:
        // Observer at +Y looking toward -Y; -X right, +Z up
        return gp_Ax2(loc, gp_Dir(0.0, 1.0, 0.0), gp_Dir(-1.0, 0.0, 0.0));
    case StandardViewOrientation::Top:
        // Observer at +Z looking down toward -Z; +X right, +Y up (GB First-Angle placed below Front)
        return gp_Ax2(loc, gp_Dir(0.0, 0.0, 1.0), gp_Dir(1.0, 0.0, 0.0));
    case StandardViewOrientation::Bottom:
        // Observer at -Z looking up toward +Z; +X right, -Y up (GB First-Angle placed above Front)
        return gp_Ax2(loc, gp_Dir(0.0, 0.0, -1.0), gp_Dir(1.0, 0.0, 0.0));
    case StandardViewOrientation::Left:
        // Observer from Left (-X) looking toward +X; -Y right, +Z up (GB First-Angle placed right of Front)
        return gp_Ax2(loc, gp_Dir(-1.0, 0.0, 0.0), gp_Dir(0.0, -1.0, 0.0));
    case StandardViewOrientation::Right:
        // Observer from Right (+X) looking toward -X; +Y right, +Z up (GB First-Angle placed left of Front)
        return gp_Ax2(loc, gp_Dir(1.0, 0.0, 0.0), gp_Dir(0.0, 1.0, 0.0));
    case StandardViewOrientation::Isometric:
        // Standard Front-Right-Top isometric with +Z vertical
        return gp_Ax2(loc, gp_Dir(1.0, -1.0, 1.0), gp_Dir(1.0, 1.0, 0.0));
    case StandardViewOrientation::Trimetric:
        return gp_Ax2(loc, gp_Dir(1.25, -1.65, 0.95), gp_Dir(1.65, 1.25, 0.0));
    case StandardViewOrientation::SectionAA: {
        const Vec3 n = sectionPlane.zAxis.normalized();
        Vec3 vx = sectionPlane.xAxis.normalized();
        if (std::abs(n.dot(vx)) > 0.98) {
            vx = (std::abs(n.x) < 0.8) ? Vec3{1.0, 0.0, 0.0} : Vec3{0.0, 1.0, 0.0};
        }
        return gp_Ax2(loc, gp_Dir(n.x, n.y, n.z), gp_Dir(vx.x, vx.y, vx.z));
    }
    case StandardViewOrientation::DetailMagnified:
        return gp_Ax2(loc, gp_Dir(0.0, -1.0, 0.0), gp_Dir(1.0, 0.0, 0.0));
    }
    return gp_Ax2(loc, gp_Dir(0.0, -1.0, 0.0), gp_Dir(1.0, 0.0, 0.0));
}

Vec2 projectPointWithProjector(const HLRAlgo_Projector& proj, const Vec3& pt3) {
    gp_Pnt2d p2;
    proj.Project(gp_Pnt(pt3.x, pt3.y, pt3.z), p2);
    return {p2.X(), p2.Y()};
}

void updateViewLocalBounds(DraftingView& view) {
    BoundingBox3D b;
    for (const auto& line : view.lines) {
        for (const Vec2& p : line.polylinePaperMm) {
            b.expand(Vec3{p.x, p.y, 0.0});
        }
    }
    if (!b.valid()) {
        b.expand(Vec3{-10.0, -10.0, 0.0});
        b.expand(Vec3{10.0, 10.0, 0.0});
    }
    view.localBounds2D = b;
}

// Clip a single line segment [a, b] against disk |p - c| <= R
std::optional<std::pair<Vec2, Vec2>> clipSegmentToCircle(
    const Vec2& a,
    const Vec2& b,
    const Vec2& c,
    double R) {
    const Vec2 d = b - a;
    const Vec2 f = a - c;
    const double A = d.dot(d);
    if (A < 1e-12) {
        if (f.lengthSq() <= R * R) {
            return std::make_pair(a, b);
        }
        return std::nullopt;
    }
    const double B = 2.0 * f.dot(d);
    const double C = f.dot(f) - R * R;
    double disc = B * B - 4.0 * A * C;
    if (disc < 0.0) {
        return std::nullopt;
    }
    disc = std::sqrt(std::max(0.0, disc));
    const double t1 = (-B - disc) / (2.0 * A);
    const double t2 = (-B + disc) / (2.0 * A);
    const double tLo = std::max(0.0, std::min(t1, t2));
    const double tHi = std::min(1.0, std::max(t1, t2));
    if (tHi <= tLo + 1e-7) {
        return std::nullopt;
    }
    return std::make_pair(a + d * tLo, a + d * tHi);
}

// Generate GB/T 4457.4 multi-material hatch segments clipped inside 2D closed section boundary edges
void generateMaterialSectionHatch(
    const TopoDS_Shape& sectionShape,
    const HLRAlgo_Projector& projector,
    double viewScale,
    HatchPatternKind pattern,
    double configuredPitchMm,
    int bodyIndex,
    std::vector<ProjectedLine2D>& outHatchLines) {
    if (sectionShape.IsNull() || pattern == HatchPatternKind::None) {
        return;
    }

    const double safeScale = std::max(0.02, viewScale);

    struct Seg2D {
        Vec2 a;
        Vec2 b;
    };
    std::vector<Seg2D> boundarySegs;

    for (TopExp_Explorer exp(sectionShape, TopAbs_EDGE); exp.More(); exp.Next()) {
        const TopoDS_Edge& edge = TopoDS::Edge(exp.Current());
        BRepAdaptor_Curve curve(edge);
        const double u1 = curve.FirstParameter();
        const double u2 = curve.LastParameter();
        if (Precision::IsInfinite(u1) || Precision::IsInfinite(u2) || std::abs(u2 - u1) < 1e-7) {
            continue;
        }
        const int steps = (curve.GetType() == GeomAbs_Line) ? 1 : 48;
        Vec2 prevPt;
        for (int i = 0; i <= steps; ++i) {
            const double u = u1 + (u2 - u1) * (static_cast<double>(i) / static_cast<double>(steps));
            const gp_Pnt p3 = curve.Value(u);
            const Vec2 p2 = projectPointWithProjector(projector, Vec3{p3.X(), p3.Y(), p3.Z()}) * safeScale;
            if (i > 0 && (p2 - prevPt).lengthSq() > 1e-8) {
                boundarySegs.push_back({prevPt, p2});
            }
            prevPt = p2;
        }
    }

    if (boundarySegs.size() < 3) {
        return;
    }

    auto emitScanlineAtOffset = [&](double sPaperMm, const Vec2& dirAlong, const Vec2& dirPerp, bool dashedSubsegments) {
        std::vector<double> tHits;
        for (const Seg2D& seg : boundarySegs) {
            const double sA = seg.a.dot(dirPerp) - sPaperMm;
            const double sB = seg.b.dot(dirPerp) - sPaperMm;
            if ((sA < 0.0 && sB < 0.0) || (sA > 0.0 && sB > 0.0)) {
                continue;
            }
            const double denom = sB - sA;
            if (std::abs(denom) < 1e-12) {
                continue;
            }
            const double alpha = -sA / denom;
            if (alpha >= 0.0 && alpha < 1.0) {
                const Vec2 hitPt = seg.a + (seg.b - seg.a) * alpha;
                tHits.push_back(hitPt.dot(dirAlong));
            }
        }

        if (tHits.size() < 2) {
            return;
        }
        std::sort(tHits.begin(), tHits.end());

        std::vector<double> cleanHits;
        cleanHits.reserve(tHits.size());
        for (double t : tHits) {
            if (cleanHits.empty() || std::abs(t - cleanHits.back()) > 1e-3) {
                cleanHits.push_back(t);
            }
        }

        for (std::size_t idx = 0; idx + 1 < cleanHits.size(); idx += 2) {
            const double t0 = cleanHits[idx];
            const double t1 = cleanHits[idx + 1];
            const double span = t1 - t0;
            if (span < 0.12) {
                continue;
            }

            if (!dashedSubsegments) {
                ProjectedLine2D hatch;
                hatch.role = ProjectedLine2D::LayerRole::SectionHatch;
                hatch.polylinePaperMm = {
                    dirPerp * sPaperMm + dirAlong * t0,
                    dirPerp * sPaperMm + dirAlong * t1,
                };
                outHatchLines.push_back(std::move(hatch));
            } else {
                // GB/T 4457.4 Copper alloy dashed hatch: short sub-segments along 45-deg scanline
                constexpr double kDashLenMm = 2.6;
                constexpr double kGapLenMm = 1.3;
                if (span <= kDashLenMm) {
                    const double mid = 0.5 * (t0 + t1);
                    const double halfSub = 0.32 * span;
                    if (halfSub >= 0.08) {
                        ProjectedLine2D sub;
                        sub.role = ProjectedLine2D::LayerRole::SectionHatch;
                        sub.polylinePaperMm = {
                            dirPerp * sPaperMm + dirAlong * (mid - halfSub),
                            dirPerp * sPaperMm + dirAlong * (mid + halfSub),
                        };
                        outHatchLines.push_back(std::move(sub));
                    }
                } else {
                    for (double cur = t0; cur < t1 - 0.15; cur += (kDashLenMm + kGapLenMm)) {
                        const double segEnd = std::min(t1, cur + kDashLenMm);
                        if (segEnd - cur >= 0.20) {
                            ProjectedLine2D sub;
                            sub.role = ProjectedLine2D::LayerRole::SectionHatch;
                            sub.polylinePaperMm = {
                                dirPerp * sPaperMm + dirAlong * cur,
                                dirPerp * sPaperMm + dirAlong * segEnd,
                            };
                            outHatchLines.push_back(std::move(sub));
                        }
                    }
                }
            }
        }
    };

    auto sweepFamily = [&](double angleDeg, double pitchMm, bool alternateDashed) {
        const double angRad = angleDeg * (kPi / 180.0);
        const Vec2 dirAlong{std::cos(angRad), std::sin(angRad)};
        const Vec2 dirPerp{-std::sin(angRad), std::cos(angRad)};

        double sMin = 1e30;
        double sMax = -1e30;
        for (const Seg2D& seg : boundarySegs) {
            sMin = std::min({sMin, seg.a.dot(dirPerp), seg.b.dot(dirPerp)});
            sMax = std::max({sMax, seg.a.dot(dirPerp), seg.b.dot(dirPerp)});
        }
        if (sMax <= sMin + 0.05) {
            return;
        }

        const double safePitch = std::max(0.4, pitchMm);
        const int maxLines = std::min(800, static_cast<int>(std::ceil((sMax - sMin) / safePitch)) + 2);
        for (int k = 0; k < maxLines; ++k) {
            const double s = sMin + (static_cast<double>(k) + 0.53125) * safePitch;
            if (s >= sMax) {
                break;
            }
            emitScanlineAtOffset(s, dirAlong, dirPerp, alternateDashed && ((k % 2) == 1));
        }
    };

    const double baseAngle = (bodyIndex % 2 == 0) ? 45.0 : 135.0;
    const double basePitch = std::clamp(configuredPitchMm > 0.1 ? configuredPitchMm : 3.0, 0.6, 25.0);

    switch (pattern) {
    case HatchPatternKind::Metal45:
        sweepFamily(baseAngle, basePitch, false);
        break;
    case HatchPatternKind::CastIron: {
        const double castPitch = (std::abs(configuredPitchMm - 3.0) < 1e-3 || configuredPitchMm <= 0.1)
                                     ? 2.2
                                     : std::min(basePitch, 2.2);
        sweepFamily(baseAngle, castPitch, false);
        break;
    }
    case HatchPatternKind::CopperAlloy: {
        const double copperPitch = (std::abs(configuredPitchMm - 3.0) < 1e-3) ? 2.5 : basePitch;
        sweepFamily(baseAngle, copperPitch, true);
        break;
    }
    case HatchPatternKind::PolymerCross45:
        sweepFamily(45.0, basePitch, false);
        sweepFamily(135.0, basePitch, false);
        break;
    case HatchPatternKind::AluminumLight: {
        const double angRad = baseAngle * (kPi / 180.0);
        const Vec2 dirAlong{std::cos(angRad), std::sin(angRad)};
        const Vec2 dirPerp{-std::sin(angRad), std::cos(angRad)};
        double sMin = 1e30;
        double sMax = -1e30;
        for (const Seg2D& seg : boundarySegs) {
            sMin = std::min({sMin, seg.a.dot(dirPerp), seg.b.dot(dirPerp)});
            sMax = std::max({sMax, seg.a.dot(dirPerp), seg.b.dot(dirPerp)});
        }
        if (sMax > sMin + 0.05) {
            constexpr double kPairGapMm = 0.8;
            constexpr double kPairPeriodMm = 4.2;
            const int maxPeriods = std::min(500, static_cast<int>(std::ceil((sMax - sMin) / kPairPeriodMm)) + 2);
            for (int k = 0; k < maxPeriods; ++k) {
                const double s1 = sMin + (static_cast<double>(k) + 0.35) * kPairPeriodMm;
                if (s1 >= sMax) {
                    break;
                }
                emitScanlineAtOffset(s1, dirAlong, dirPerp, false);
                const double s2 = s1 + kPairGapMm;
                if (s2 < sMax) {
                    emitScanlineAtOffset(s2, dirAlong, dirPerp, false);
                }
            }
        }
        break;
    }
    case HatchPatternKind::None:
        break;
    }
}

void extractHlrCompoundEdges(
    const TopoDS_Shape& compound,
    ProjectedLine2D::LayerRole role,
    double viewScale,
    std::vector<ProjectedLine2D>& outLines) {
    if (compound.IsNull()) {
        return;
    }

    // Build 3D curves on Z=0 plane from 2D HLR edges so BRepAdaptor_Curve works identically on all edges
    BRepLib::BuildCurves3d(compound);

    for (TopExp_Explorer exp(compound, TopAbs_EDGE); exp.More(); exp.Next()) {
        const TopoDS_Edge& edge = TopoDS::Edge(exp.Current());
        if (edge.IsNull()) {
            continue;
        }

        BRepAdaptor_Curve adaptor(edge);
        const double u1 = adaptor.FirstParameter();
        const double u2 = adaptor.LastParameter();
        if (Precision::IsInfinite(u1) || Precision::IsInfinite(u2) || std::abs(u2 - u1) < 1e-7) {
            continue;
        }

        ProjectedLine2D line;
        line.role = role;

        const GeomAbs_CurveType ctype = adaptor.GetType();
        if (ctype == GeomAbs_Line) {
            const gp_Pnt p1 = adaptor.Value(u1);
            const gp_Pnt p2 = adaptor.Value(u2);
            const Vec2 a{p1.X() * viewScale, p1.Y() * viewScale};
            const Vec2 b{p2.X() * viewScale, p2.Y() * viewScale};
            if ((b - a).lengthSq() < 1e-8) {
                continue;
            }
            line.polylinePaperMm = {a, b};
            outLines.push_back(std::move(line));
        } else if (ctype == GeomAbs_Circle) {
            const gp_Circ circ = adaptor.Circle();
            const gp_Pnt center = circ.Location();
            const double rModel = circ.Radius();
            if (rModel * viewScale < 1e-4) {
                continue;
            }

            line.isCircleOrArc = true;
            line.arcCenterLocalMm = {center.X() * viewScale, center.Y() * viewScale};
            line.arcRadiusModelMm = rModel;

            const double span = std::abs(u2 - u1);
            const bool fullCircle = (span >= 2.0 * kPi - 1e-3);
            const int numSegs = std::clamp(static_cast<int>(std::ceil(span / (kPi / 24.0))), 12, 72);
            line.polylinePaperMm.reserve(static_cast<std::size_t>(numSegs + 1));
            for (int i = 0; i <= numSegs; ++i) {
                const double u = u1 + (u2 - u1) * (static_cast<double>(i) / static_cast<double>(numSegs));
                const gp_Pnt pt = adaptor.Value(u);
                line.polylinePaperMm.emplace_back(pt.X() * viewScale, pt.Y() * viewScale);
            }

            if (fullCircle) {
                line.startAngleRad = 0.0;
                line.endAngleRad = 2.0 * kPi;
            } else {
                const gp_Pnt ps = adaptor.Value(u1);
                const gp_Pnt pe = adaptor.Value(u2);
                line.startAngleRad = std::atan2(ps.Y() - center.Y(), ps.X() - center.X());
                line.endAngleRad = std::atan2(pe.Y() - center.Y(), pe.X() - center.X());
            }
            outLines.push_back(std::move(line));
        } else {
            GCPnts_UniformDeflection defl(adaptor, 0.04, u1, u2, true);
            if (defl.IsDone() && defl.NbPoints() >= 2) {
                line.polylinePaperMm.reserve(static_cast<std::size_t>(defl.NbPoints()));
                for (int i = 1; i <= defl.NbPoints(); ++i) {
                    const gp_Pnt pt = defl.Value(i);
                    line.polylinePaperMm.emplace_back(pt.X() * viewScale, pt.Y() * viewScale);
                }
            } else {
                constexpr int kFallbackSamples = 32;
                line.polylinePaperMm.reserve(kFallbackSamples + 1);
                for (int i = 0; i <= kFallbackSamples; ++i) {
                    const double u = u1 + (u2 - u1) * (static_cast<double>(i) / static_cast<double>(kFallbackSamples));
                    const gp_Pnt pt = adaptor.Value(u);
                    line.polylinePaperMm.emplace_back(pt.X() * viewScale, pt.Y() * viewScale);
                }
            }
            if (line.polylinePaperMm.size() >= 2) {
                outLines.push_back(std::move(line));
            }
        }
    }
}

void emitAutoCenterlines(
    const std::vector<BrepBody>& bodies,
    const HLRAlgo_Projector& projector,
    double viewScale,
    std::vector<ProjectedLine2D>& linesInOut) {
    // 1. Circle & large-arc crosshair center marks (+)
    struct CircleCenterEntry {
        Vec2 centerPaper;
        double maxRadiusPaper = 0.0;
    };
    std::vector<CircleCenterEntry> uniqueCenters;

    for (const auto& l : linesInOut) {
        if (!l.isCircleOrArc || l.role == ProjectedLine2D::LayerRole::SectionHatch) {
            continue;
        }
        const double rPaper = l.arcRadiusModelMm * viewScale;
        if (rPaper < 0.75) {
            continue;
        }
        const double span = std::abs(l.endAngleRad - l.startAngleRad);
        if (span < 0.75 * kPi && l.polylinePaperMm.size() >= 2 &&
            (l.polylinePaperMm.front() - l.polylinePaperMm.back()).length() > 0.25) {
            continue; // Small fillet arcs do not receive full center crosshairs
        }

        bool merged = false;
        for (auto& existing : uniqueCenters) {
            if ((existing.centerPaper - l.arcCenterLocalMm).length() < 0.25) {
                existing.maxRadiusPaper = std::max(existing.maxRadiusPaper, rPaper);
                merged = true;
                break;
            }
        }
        if (!merged) {
            uniqueCenters.push_back({l.arcCenterLocalMm, rPaper});
        }
    }

    for (const auto& cc : uniqueCenters) {
        const double ext = std::clamp(cc.maxRadiusPaper * 0.25, 1.8, 4.5);
        const double halfSpan = cc.maxRadiusPaper + ext;

        ProjectedLine2D hLine;
        hLine.role = ProjectedLine2D::LayerRole::Centerline;
        hLine.polylinePaperMm = {
            {cc.centerPaper.x - halfSpan, cc.centerPaper.y},
            {cc.centerPaper.x + halfSpan, cc.centerPaper.y},
        };
        linesInOut.push_back(std::move(hLine));

        ProjectedLine2D vLine;
        vLine.role = ProjectedLine2D::LayerRole::Centerline;
        vLine.polylinePaperMm = {
            {cc.centerPaper.x, cc.centerPaper.y - halfSpan},
            {cc.centerPaper.x, cc.centerPaper.y + halfSpan},
        };
        linesInOut.push_back(std::move(vLine));
    }

    // 2. Projected cylinder longitudinal axes
    struct AxisLineEntry {
        Vec2 p1Paper;
        Vec2 p2Paper;
        Vec2 unitDir;
    };
    std::vector<AxisLineEntry> emittedAxes;

    for (const BrepBody& body : bodies) {
        if (body.isNull()) {
            continue;
        }
        const int nf = body.faceCount();
        for (int f = 1; f <= nf; ++f) {
            const FaceInspectionInfo fi = body.inspectFace(f);
            if (fi.kind != AnalyticSurfaceKind::Cylinder || fi.radius * viewScale < 0.75) {
                continue;
            }

            const Vec3 axisOrigin = fi.localFrame.origin;
            const Vec3 axisDir = fi.localFrame.zAxis.normalized();
            const Vec2 projOrig = projectPointWithProjector(projector, axisOrigin);
            const Vec2 projStep = projectPointWithProjector(projector, axisOrigin + axisDir * 10.0);
            const Vec2 dir2D = (projStep - projOrig) * 0.1;
            if (dir2D.length() < 0.25) {
                continue; // Head-on cylinder already handled by circle crosshair
            }

            // Determine axial [tMin, tMax] span from boundary edges of this cylindrical face
            double tMin = 1e30;
            double tMax = -1e30;
            const std::vector<int> faceEdges = body.faceBoundaryEdges(f);
            for (int eIdx : faceEdges) {
                if (eIdx >= 1 && eIdx <= body.edgeCount()) {
                    const EdgeInspectionInfo ei = body.inspectEdge(eIdx);
                    for (const Vec3& pt : {ei.startPt, ei.midPt, ei.endPt}) {
                        const double t = (pt - axisOrigin).dot(axisDir);
                        tMin = std::min(tMin, t);
                        tMax = std::max(tMax, t);
                    }
                }
            }
            if (tMax <= tMin + 0.5) {
                continue;
            }

            Vec2 aPaper = projectPointWithProjector(projector, axisOrigin + axisDir * tMin) * viewScale;
            Vec2 bPaper = projectPointWithProjector(projector, axisOrigin + axisDir * tMax) * viewScale;
            if ((bPaper - aPaper).length() < 1.5) {
                continue;
            }
            const Vec2 uDir = (bPaper - aPaper).normalized();
            constexpr double kAxisExtMm = 2.5;
            aPaper = aPaper - uDir * kAxisExtMm;
            bPaper = bPaper + uDir * kAxisExtMm;

            // Deduplicate coaxial overlapping cylinder axes (e.g., stepped bore/shaft)
            bool merged = false;
            for (auto& ex : emittedAxes) {
                const double para = std::abs(ex.unitDir.cross(uDir));
                const double perpDist = std::abs((aPaper - ex.p1Paper).cross(ex.unitDir));
                if (para < 0.03 && perpDist < 0.25) {
                    const double tEx1 = 0.0;
                    const double tEx2 = (ex.p2Paper - ex.p1Paper).dot(ex.unitDir);
                    const double tNew1 = (aPaper - ex.p1Paper).dot(ex.unitDir);
                    const double tNew2 = (bPaper - ex.p1Paper).dot(ex.unitDir);
                    const double lo = std::min({tEx1, tEx2, tNew1, tNew2});
                    const double hi = std::max({tEx1, tEx2, tNew1, tNew2});
                    const Vec2 ref = ex.p1Paper;
                    ex.p1Paper = ref + ex.unitDir * lo;
                    ex.p2Paper = ref + ex.unitDir * hi;
                    merged = true;
                    break;
                }
            }
            if (!merged) {
                emittedAxes.push_back({aPaper, bPaper, uDir});
            }
        }
    }

    for (const auto& ax : emittedAxes) {
        ProjectedLine2D cLine;
        cLine.role = ProjectedLine2D::LayerRole::Centerline;
        cLine.polylinePaperMm = {ax.p1Paper, ax.p2Paper};
        linesInOut.push_back(std::move(cLine));
    }
}

std::string formatDimensionLabel(const DraftingDimension2D& dim) {
    if (!dim.overrideText.empty()) {
        return dim.overrideText;
    }
    std::string label = dim.prefix + formatDimVal(dim.modelValue);
    if (!dim.fitCode.empty()) {
        label += " " + dim.fitCode;
    }
    return label;
}

// Shared high-precision QPainter renderer used by exportSheetToPdf
void renderDrawingSheetToQPainter(QPainter& painter, const DrawingSheet& sheet, const QRectF& paperRectPx) {
    const Vec2 paperMm = sheet.paperDimensionsMm();
    const double W = paperMm.x;
    const double H = paperMm.y;
    const double sx = paperRectPx.width() / W;
    const double sy = paperRectPx.height() / H;
    const double pxPerMm = 0.5 * (sx + sy);

    auto toPt = [&](double xMm, double yMm) noexcept -> QPointF {
        return QPointF(
            paperRectPx.left() + xMm * sx,
            paperRectPx.bottom() - yMm * sy);
    };
    auto toRect = [&](double xLeftMm, double yBottomMm, double wMm, double hMm) noexcept -> QRectF {
        const QPointF topLeft = toPt(xLeftMm, yBottomMm + hMm);
        return QRectF(topLeft.x(), topLeft.y(), wMm * sx, hMm * sy);
    };
    auto makeMmPen = [&](const QColor& col, double widthMm, Qt::PenStyle style = Qt::SolidLine) -> QPen {
        QPen p(col);
        p.setWidthF(std::max(0.6, widthMm * pxPerMm));
        p.setStyle(style);
        p.setCapStyle(Qt::FlatCap);
        p.setJoinStyle(Qt::MiterJoin);
        return p;
    };
    auto makeFontMm = [&](double heightMm, bool bold = false) -> QFont {
        QFont f(QStringLiteral("Microsoft YaHei UI"));
        f.setPixelSize(std::max(6, static_cast<int>(std::lround(heightMm * pxPerMm))));
        f.setBold(bold);
        return f;
    };

    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setRenderHint(QPainter::TextAntialiasing, true);

    // 1. White paper background
    painter.fillRect(paperRectPx, Qt::white);

    // 2. GB/T 14689 Sheet Border (25 mm left binding margin, 10/5 mm outer margins + zone grid)
    const double marginLeft = 25.0;
    const double marginOuter = (W > 450.0) ? 10.0 : 5.0;
    const double innerX0 = marginLeft;
    const double innerY0 = marginOuter;
    const double innerW = W - marginLeft - marginOuter;
    const double innerH = H - 2.0 * marginOuter;

    painter.setPen(makeMmPen(QColor(25, 28, 32), 0.18));
    painter.drawRect(toRect(marginOuter * 0.5, marginOuter * 0.5, W - marginOuter, H - marginOuter));

    painter.setPen(makeMmPen(QColor(8, 10, 12), 0.60));
    painter.drawRect(toRect(innerX0, innerY0, innerW, innerH));

    // Zone ticks & alphanumeric indices
    painter.setPen(makeMmPen(QColor(40, 45, 52), 0.18));
    painter.setFont(makeFontMm(2.6, false));
    const int cols = std::max(4, static_cast<int>(std::round(innerW / 65.0)));
    const int rows = std::max(4, static_cast<int>(std::round(innerH / 65.0)));
    for (int c = 0; c < cols; ++c) {
        const double x0 = innerX0 + (innerW * c) / cols;
        const double x1 = innerX0 + (innerW * (c + 1)) / cols;
        if (c > 0) {
            painter.drawLine(toPt(x0, H - marginOuter), toPt(x0, H - marginOuter * 0.5));
            painter.drawLine(toPt(x0, marginOuter * 0.5), toPt(x0, marginOuter));
        }
        const QString numStr = QString::number(c + 1);
        painter.drawText(toRect(x0, H - marginOuter, x1 - x0, marginOuter * 0.5), Qt::AlignCenter, numStr);
        painter.drawText(toRect(x0, marginOuter * 0.5, x1 - x0, marginOuter * 0.5), Qt::AlignCenter, numStr);
    }
    for (int r = 0; r < rows; ++r) {
        const double yTopRow = innerY0 + innerH - (innerH * (r + 1)) / rows;
        const double rowH = innerH / rows;
        if (r > 0) {
            const double yTick = yTopRow + rowH;
            painter.drawLine(toPt(W - marginOuter, yTick), toPt(W - marginOuter * 0.5, yTick));
        }
        const QString letterStr = QString(QChar('A' + r));
        painter.drawText(toRect(W - marginOuter, yTopRow, marginOuter * 0.5, rowH), Qt::AlignCenter, letterStr);
    }

    // 3. GB/T 10609.1 Standard Title Block (180 x 56 mm bottom-right)
    const double tbW = std::min(180.0, innerW - 10.0);
    const double tbH = 56.0;
    const double tbX = innerX0 + innerW - tbW;
    const double tbY = innerY0;

    painter.setPen(makeMmPen(QColor(8, 10, 12), 0.50));
    painter.drawRect(toRect(tbX, tbY, tbW, tbH));

    const double leftSplit = tbX + tbW * 0.48;
    painter.setPen(makeMmPen(QColor(20, 24, 28), 0.25));
    painter.drawLine(toPt(leftSplit, tbY), toPt(leftSplit, tbY + tbH));

    // Left signature & metadata rows (8 rows x 7 mm)
    for (int i = 1; i < 8; ++i) {
        painter.drawLine(toPt(tbX, tbY + i * 7.0), toPt(leftSplit, tbY + i * 7.0));
    }
    const double sigC1 = tbX + (leftSplit - tbX) * 0.22;
    const double sigC2 = tbX + (leftSplit - tbX) * 0.58;
    painter.drawLine(toPt(sigC1, tbY), toPt(sigC1, tbY + 28.0));
    painter.drawLine(toPt(sigC2, tbY), toPt(sigC2, tbY + 28.0));

    // Right area horizontal splits: [0..16]=DrawingNo, [16..34]=Title, [34..45]=Mat/Mass/Scale/Proj, [45..56]=Company
    painter.drawLine(toPt(leftSplit, tbY + 16.0), toPt(tbX + tbW, tbY + 16.0));
    painter.drawLine(toPt(leftSplit, tbY + 34.0), toPt(tbX + tbW, tbY + 34.0));
    painter.drawLine(toPt(leftSplit, tbY + 45.0), toPt(tbX + tbW, tbY + 45.0));

    const double rW = (tbX + tbW) - leftSplit;
    const double mCol1 = leftSplit + rW * 0.34;
    const double mCol2 = leftSplit + rW * 0.62;
    const double mCol3 = leftSplit + rW * 0.80;
    painter.drawLine(toPt(mCol1, tbY + 34.0), toPt(mCol1, tbY + 45.0));
    painter.drawLine(toPt(mCol2, tbY + 34.0), toPt(mCol2, tbY + 45.0));
    painter.drawLine(toPt(mCol3, tbY + 34.0), toPt(mCol3, tbY + 45.0));

    painter.setPen(QColor(15, 18, 22));
    painter.setFont(makeFontMm(2.6, false));
    painter.drawText(toRect(tbX, tbY + 21.0, sigC1 - tbX, 7.0), Qt::AlignCenter, QStringLiteral("设计"));
    painter.drawText(toRect(sigC1, tbY + 21.0, sigC2 - sigC1, 7.0), Qt::AlignCenter, QString::fromUtf8(sheet.titleBlock.designer.c_str()));
    painter.drawText(toRect(sigC2, tbY + 21.0, leftSplit - sigC2, 7.0), Qt::AlignCenter, QString::fromUtf8(sheet.titleBlock.dateText.c_str()));

    painter.drawText(toRect(tbX, tbY + 14.0, sigC1 - tbX, 7.0), Qt::AlignCenter, QStringLiteral("审核"));
    painter.drawText(toRect(sigC1, tbY + 14.0, sigC2 - sigC1, 7.0), Qt::AlignCenter, QString::fromUtf8(sheet.titleBlock.checker.c_str()));
    painter.drawText(toRect(sigC2, tbY + 14.0, leftSplit - sigC2, 7.0), Qt::AlignCenter, QString::fromUtf8(sheet.titleBlock.dateText.c_str()));

    painter.drawText(toRect(tbX, tbY + 7.0, sigC1 - tbX, 7.0), Qt::AlignCenter, QStringLiteral("工艺"));
    painter.drawText(toRect(tbX, tbY, sigC1 - tbX, 7.0), Qt::AlignCenter, QStringLiteral("批准"));
    painter.drawText(toRect(tbX + 2.0, tbY + 49.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignVCenter | Qt::AlignLeft, QStringLiteral("标准: GB/T 14689 (第一角投影)"));
    painter.drawText(toRect(tbX + 2.0, tbY + 42.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignVCenter | Qt::AlignLeft, QStringLiteral("单位: 毫米 (mm)"));
    painter.drawText(toRect(tbX + 2.0, tbY + 35.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignVCenter | Qt::AlignLeft, QStringLiteral("状态: 正式工程图"));
    painter.drawText(toRect(tbX + 2.0, tbY + 28.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignVCenter | Qt::AlignLeft, QStringLiteral("页码: 第 1 页 / 共 1 页"));

    // Material / Mass / Scale cells
    painter.setFont(makeFontMm(2.2, false));
    painter.drawText(toRect(leftSplit + 1.0, tbY + 40.5, mCol1 - leftSplit - 2.0, 4.0), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("材料"));
    painter.drawText(toRect(mCol1 + 1.0, tbY + 40.5, mCol2 - mCol1 - 2.0, 4.0), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("质量"));
    painter.drawText(toRect(mCol2 + 1.0, tbY + 40.5, mCol3 - mCol2 - 2.0, 4.0), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("比例"));

    painter.setFont(makeFontMm(2.8, true));
    painter.drawText(toRect(leftSplit + 1.0, tbY + 34.5, mCol1 - leftSplit - 2.0, 6.2), Qt::AlignCenter, QString::fromUtf8(sheet.titleBlock.materialText.c_str()));
    painter.drawText(toRect(mCol1 + 1.0, tbY + 34.5, mCol2 - mCol1 - 2.0, 6.2), Qt::AlignCenter, QString::fromUtf8(sheet.titleBlock.massText.c_str()));
    painter.drawText(toRect(mCol2 + 1.0, tbY + 34.5, mCol3 - mCol2 - 2.0, 6.2), Qt::AlignCenter, QString::fromUtf8(sheet.titleBlock.scaleText.c_str()));

    // First-Angle Projection Cone/Trapezoid + Concentric Circles Symbol in [mCol3 .. tbX+tbW] x [tbY+34 .. tbY+45]
    {
        const double symY = tbY + 39.5;
        const double trapX0 = mCol3 + 2.2;
        const double trapX1 = mCol3 + 8.5;
        const double circCx = mCol3 + 13.5;
        painter.setPen(makeMmPen(QColor(15, 18, 22), 0.28));
        QPolygonF trap;
        trap << toPt(trapX0, symY - 1.6) << toPt(trapX1, symY - 3.0)
             << toPt(trapX1, symY + 3.0) << toPt(trapX0, symY + 1.6);
        painter.drawPolygon(trap);
        painter.drawEllipse(toPt(circCx, symY), 1.6 * sx, 1.6 * sy);
        painter.drawEllipse(toPt(circCx, symY), 3.0 * sx, 3.0 * sy);
        painter.setPen(makeMmPen(QColor(180, 30, 36), 0.16, Qt::DashDotLine));
        painter.drawLine(toPt(mCol3 + 1.2, symY), toPt(tbX + tbW - 1.2, symY));
        painter.drawLine(toPt(circCx, symY - 3.8), toPt(circCx, symY + 3.8));
    }

    // Company, Drawing Title, Drawing Number
    painter.setPen(QColor(12, 15, 18));
    painter.setFont(makeFontMm(3.6, true));
    painter.drawText(toRect(leftSplit + 2.0, tbY + 45.0, rW - 4.0, 11.0), Qt::AlignCenter, QString::fromUtf8(sheet.titleBlock.companyName.c_str()));
    painter.setFont(makeFontMm(4.8, true));
    painter.drawText(toRect(leftSplit + 2.0, tbY + 16.0, rW - 4.0, 18.0), Qt::AlignCenter, QString::fromUtf8(sheet.titleBlock.drawingTitle.c_str()));
    painter.setFont(makeFontMm(4.0, true));
    painter.drawText(toRect(leftSplit + 2.0, tbY, rW - 4.0, 16.0), Qt::AlignCenter, QString::fromUtf8(sheet.titleBlock.drawingNumber.c_str()));

    // 4. BOM Parts List Table stacked directly above Title Block
    double bomTopY = tbY + tbH;
    if (!sheet.bomRows.empty()) {
        const double rowH = 7.0;
        const double hdrH = 8.0;
        const int nRows = static_cast<int>(sheet.bomRows.size());
        const double totalBomH = hdrH + nRows * rowH;
        bomTopY = tbY + tbH + totalBomH;

        const std::array<double, 7> colFracs = {0.08, 0.24, 0.24, 0.08, 0.16, 0.10, 0.10};
        const std::array<const char*, 7> headers = {"序号", "代号", "名称", "数量", "材料", "单重", "总重"};

        painter.setPen(makeMmPen(QColor(15, 18, 22), 0.35));
        painter.drawRect(toRect(tbX, tbY + tbH, tbW, totalBomH));

        painter.setPen(makeMmPen(QColor(25, 28, 32), 0.22));
        // Header at bottom of BOM (GB convention: BOM grows upward from title block!) or top header:
        const double hdrBottom = bomTopY - hdrH;
        painter.drawLine(toPt(tbX, hdrBottom), toPt(tbX + tbW, hdrBottom));

        double xAcc = tbX;
        std::array<double, 8> colX{};
        colX[0] = tbX;
        for (std::size_t c = 0; c < 7; ++c) {
            xAcc += tbW * colFracs[c];
            colX[c + 1] = xAcc;
            if (c < 6) {
                painter.drawLine(toPt(xAcc, tbY + tbH), toPt(xAcc, bomTopY));
            }
        }

        painter.setFont(makeFontMm(2.6, true));
        for (std::size_t c = 0; c < 7; ++c) {
            painter.drawText(
                toRect(colX[c], hdrBottom, colX[c + 1] - colX[c], hdrH),
                Qt::AlignCenter,
                QString::fromUtf8(headers[c]));
        }

        painter.setFont(makeFontMm(2.5, false));
        for (int r = 0; r < nRows; ++r) {
            const double ry = tbY + tbH + r * rowH;
            if (r > 0) {
                painter.drawLine(toPt(tbX, ry), toPt(tbX + tbW, ry));
            }
            const BomRow& row = sheet.bomRows[static_cast<std::size_t>(r)];
            painter.drawText(toRect(colX[0], ry, colX[1] - colX[0], rowH), Qt::AlignCenter, QString::number(row.itemNumber));
            painter.drawText(toRect(colX[1] + 1.0, ry, colX[2] - colX[1] - 2.0, rowH), Qt::AlignCenter, QString::fromUtf8(row.partNumber.c_str()));
            painter.drawText(toRect(colX[2] + 1.0, ry, colX[3] - colX[2] - 2.0, rowH), Qt::AlignCenter, QString::fromUtf8(row.partName.c_str()));
            painter.drawText(toRect(colX[3], ry, colX[4] - colX[3], rowH), Qt::AlignCenter, QString::number(row.quantity));
            painter.drawText(toRect(colX[4] + 1.0, ry, colX[5] - colX[4] - 2.0, rowH), Qt::AlignCenter, QString::fromUtf8(row.materialName.c_str()));
            painter.drawText(toRect(colX[5], ry, colX[6] - colX[5], rowH), Qt::AlignCenter, QString::number(row.unitMassKg, 'f', 2));
            painter.drawText(toRect(colX[6], ry, colX[7] - colX[6], rowH), Qt::AlignCenter, QString::number(row.totalMassKg, 'f', 2));
        }
    }

    // 5. Technical Requirements above BOM (or left of Title Block if tall)
    if (!sheet.titleBlock.technicalRequirements.empty()) {
        const double reqLineH = 5.5;
        const double totalReqH = (static_cast<double>(sheet.titleBlock.technicalRequirements.size()) + 1.4) * reqLineH;
        const bool placeAboveBom = (bomTopY + totalReqH + 8.0 < innerY0 + innerH * 0.62);
        const double reqX = placeAboveBom ? (tbX + 4.0) : (innerX0 + 10.0);
        const double reqBaseY = placeAboveBom ? (bomTopY + 5.0) : (innerY0 + 6.0);

        painter.setPen(QColor(15, 18, 22));
        painter.setFont(makeFontMm(3.4, true));
        const double titleY = reqBaseY + static_cast<double>(sheet.titleBlock.technicalRequirements.size()) * reqLineH;
        painter.drawText(toRect(reqX, titleY, 80.0, reqLineH + 1.5), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("技术要求"));

        painter.setFont(makeFontMm(2.7, false));
        for (std::size_t i = 0; i < sheet.titleBlock.technicalRequirements.size(); ++i) {
            const double ly = titleY - static_cast<double>(i + 1) * reqLineH;
            painter.drawText(
                toRect(reqX, ly, 168.0, reqLineH),
                Qt::AlignLeft | Qt::AlignVCenter,
                QString::fromUtf8(sheet.titleBlock.technicalRequirements[i].c_str()));
        }
    }

    // 6. Render All Projected Views (ordered back-to-front by LayerRole)
    const std::array<ProjectedLine2D::LayerRole, 6> roleOrder = {
        ProjectedLine2D::LayerRole::SectionHatch,
        ProjectedLine2D::LayerRole::HiddenDashed,
        ProjectedLine2D::LayerRole::Centerline,
        ProjectedLine2D::LayerRole::BendLine,
        ProjectedLine2D::LayerRole::VisibleSmooth,
        ProjectedLine2D::LayerRole::VisibleOuter,
    };

    for (const DraftingView& view : sheet.views) {
        for (ProjectedLine2D::LayerRole role : roleOrder) {
            QPen pen;
            switch (role) {
            case ProjectedLine2D::LayerRole::SectionHatch:
                pen = makeMmPen(QColor(45, 50, 56), 0.18, Qt::SolidLine);
                break;
            case ProjectedLine2D::LayerRole::HiddenDashed:
                pen = makeMmPen(QColor(35, 45, 55), 0.25, Qt::CustomDashLine);
                pen.setDashPattern({12.0, 6.0});
                break;
            case ProjectedLine2D::LayerRole::Centerline:
                pen = makeMmPen(QColor(180, 28, 36), 0.18, Qt::CustomDashLine);
                pen.setDashPattern({24.0, 6.0, 4.0, 6.0});
                break;
            case ProjectedLine2D::LayerRole::BendLine:
                pen = makeMmPen(QColor(120, 40, 175), 0.22, Qt::DashDotDotLine);
                break;
            case ProjectedLine2D::LayerRole::VisibleSmooth:
                pen = makeMmPen(QColor(20, 24, 28), 0.25, Qt::SolidLine);
                break;
            case ProjectedLine2D::LayerRole::VisibleOuter:
                pen = makeMmPen(QColor(6, 8, 10), 0.50, Qt::SolidLine);
                break;
            }
            painter.setPen(pen);

            for (const ProjectedLine2D& line : view.lines) {
                if (line.role != role || line.polylinePaperMm.size() < 2) {
                    continue;
                }
                QPolygonF poly;
                poly.reserve(static_cast<qsizetype>(line.polylinePaperMm.size()));
                for (const Vec2& lp : line.polylinePaperMm) {
                    poly.append(toPt(view.sheetPositionMm.x + lp.x, view.sheetPositionMm.y + lp.y));
                }
                painter.drawPolyline(poly);
            }
        }

        // View notes (bend callouts)
        painter.setPen(QColor(25, 30, 38));
        painter.setFont(makeFontMm(2.5, false));
        for (const auto& [notePos, noteText] : view.viewNotes) {
            const double nx = view.sheetPositionMm.x + notePos.x;
            const double ny = view.sheetPositionMm.y + notePos.y;
            painter.drawText(toRect(nx - 25.0, ny + 1.0, 50.0, 4.5), Qt::AlignCenter, QString::fromUtf8(noteText.c_str()));
        }

        // Section / Detail / Scaled view header & caption
        if (view.orientation == StandardViewOrientation::SectionAA) {
            const std::string lbl = view.sectionLabel.empty() ? "A" : view.sectionLabel;
            std::string cap = lbl + "-" + lbl;
            if (std::abs(view.scale - 1.0) > 1e-3) {
                cap += " (" + formatScaleRatio(view.scale) + ")";
            }
            const double topY = view.sheetPositionMm.y + view.localBounds2D.maxPt.y + 2.5;
            painter.setPen(QColor(10, 14, 18));
            painter.setFont(makeFontMm(3.5, true));
            painter.drawText(toRect(view.sheetPositionMm.x - 36.0, topY, 72.0, 5.5), Qt::AlignCenter, QString::fromUtf8(cap.c_str()));
        } else if (view.orientation == StandardViewOrientation::DetailMagnified) {
            const std::string lbl = view.detailLabel.empty() ? "B" : view.detailLabel;
            const std::string cap = "局部放大 " + lbl + " (" + formatScaleRatio(view.scale) + ")";
            const double topY = view.sheetPositionMm.y + view.localBounds2D.maxPt.y + 2.5;
            painter.setPen(QColor(10, 14, 18));
            painter.setFont(makeFontMm(3.4, true));
            painter.drawText(toRect(view.sheetPositionMm.x - 42.0, topY, 84.0, 5.5), Qt::AlignCenter, QString::fromUtf8(cap.c_str()));
        } else if (view.orientation == StandardViewOrientation::SheetMetalFlatPattern) {
            const std::string cap = view.name + " (" + formatScaleRatio(view.scale) + ")";
            const double bottomY = view.sheetPositionMm.y + view.localBounds2D.minPt.y - 7.5;
            painter.setPen(QColor(10, 14, 18));
            painter.setFont(makeFontMm(3.3, true));
            painter.drawText(toRect(view.sheetPositionMm.x - 35.0, bottomY, 70.0, 5.5), Qt::AlignCenter, QString::fromUtf8(cap.c_str()));
        }

        // Parent-view indicators for Section A-A cutting line & Detail B capture circle
        auto drawIsoCutArrow = [&](const Vec2& tipMm, const Vec2& intoShaftDirMm) {
            const Vec2 u = intoShaftDirMm.normalized();
            const Vec2 n{-u.y, u.x};
            QPolygonF tri;
            tri << toPt(tipMm.x, tipMm.y)
                << toPt(tipMm.x + u.x * 3.2 + n.x * 0.54, tipMm.y + u.y * 3.2 + n.y * 0.54)
                << toPt(tipMm.x + u.x * 3.2 - n.x * 0.54, tipMm.y + u.y * 3.2 - n.y * 0.54);
            painter.save();
            painter.setPen(Qt::NoPen);
            painter.setBrush(QColor(10, 12, 16));
            painter.drawPolygon(tri);
            painter.restore();
        };

        if (view.orientation == StandardViewOrientation::SectionAA) {
            Vec2 cutA{0.0, 0.0};
            Vec2 cutB{0.0, 0.0};
            bool hasCutLine = false;
            if (view.sectionCutLineSheetMm.size() >= 2) {
                cutA = view.sectionCutLineSheetMm.front();
                cutB = view.sectionCutLineSheetMm.back();
                hasCutLine = ((cutB - cutA).lengthSq() > 1e-4);
            } else if (view.parentViewId != kNullTag) {
                for (const DraftingView& pv : sheet.views) {
                    if (pv.viewId == view.parentViewId) {
                        const double halfSpan = std::max(18.0, pv.localBounds2D.size().x * 0.58);
                        cutA = {pv.sheetPositionMm.x + halfSpan, pv.sheetPositionMm.y};
                        cutB = {pv.sheetPositionMm.x - halfSpan, pv.sheetPositionMm.y};
                        hasCutLine = true;
                        break;
                    }
                }
            }
            if (hasCutLine) {
                const Vec2 u = (cutB - cutA).normalized();
                const Vec2 sightDir{-u.y, u.x};
                const QString qSecLbl = QString::fromUtf8((view.sectionLabel.empty() ? "A" : view.sectionLabel).c_str());

                painter.setPen(makeMmPen(QColor(180, 28, 36), 0.18, Qt::DashDotLine));
                painter.drawLine(toPt(cutA.x, cutA.y), toPt(cutB.x, cutB.y));

                // GB/T 4458.1 thick cutting-plane end-bars (0.70 mm)
                painter.setPen(makeMmPen(QColor(8, 10, 12), 0.70, Qt::SolidLine));
                painter.drawLine(toPt(cutA.x - u.x * 1.5, cutA.y - u.y * 1.5), toPt(cutA.x + u.x * 5.5, cutA.y + u.y * 5.5));
                painter.drawLine(toPt(cutB.x - u.x * 5.5, cutB.y - u.y * 5.5), toPt(cutB.x + u.x * 1.5, cutB.y + u.y * 1.5));

                // Perpendicular projection direction arrows + "A" / "A" letters
                const Vec2 tailA = cutA - sightDir * 6.5;
                const Vec2 tailB = cutB - sightDir * 6.5;
                painter.setPen(makeMmPen(QColor(8, 10, 12), 0.25, Qt::SolidLine));
                painter.drawLine(toPt(tailA.x, tailA.y), toPt(cutA.x, cutA.y));
                painter.drawLine(toPt(tailB.x, tailB.y), toPt(cutB.x, cutB.y));
                drawIsoCutArrow(cutA, -sightDir);
                drawIsoCutArrow(cutB, -sightDir);

                painter.setPen(QColor(8, 10, 12));
                painter.setFont(makeFontMm(3.4, true));
                const Vec2 lblPosA = tailA - u * 3.6;
                const Vec2 lblPosB = tailB + u * 3.6;
                painter.drawText(toRect(lblPosA.x - 3.0, lblPosA.y - 2.5, 6.0, 5.0), Qt::AlignCenter, qSecLbl);
                painter.drawText(toRect(lblPosB.x - 3.0, lblPosB.y - 2.5, 6.0, 5.0), Qt::AlignCenter, qSecLbl);
            }
        } else if (view.orientation == StandardViewOrientation::DetailMagnified && view.parentViewId != kNullTag) {
            for (const DraftingView& pv : sheet.views) {
                if (pv.viewId == view.parentViewId) {
                    const Vec2 capCenter = pv.sheetPositionMm + view.detailCenterInParentMm;
                    const double capR = std::max(2.0, view.detailCaptureRadiusMm);
                    painter.setPen(makeMmPen(QColor(15, 20, 26), 0.18, Qt::SolidLine));
                    painter.drawEllipse(toPt(capCenter.x, capCenter.y), capR * sx, capR * sy);
                    const Vec2 rim = capCenter + Vec2{0.70710678 * capR, 0.70710678 * capR};
                    const Vec2 elbow = rim + Vec2{4.2, 4.2};
                    painter.drawLine(toPt(rim.x, rim.y), toPt(elbow.x, elbow.y));
                    painter.drawLine(toPt(elbow.x, elbow.y), toPt(elbow.x + 5.5, elbow.y));
                    painter.setFont(makeFontMm(3.1, true));
                    painter.setPen(QColor(10, 14, 18));
                    painter.drawText(
                        toRect(elbow.x, elbow.y + 0.4, 6.5, 4.5),
                        Qt::AlignCenter,
                        QString::fromUtf8((view.detailLabel.empty() ? "B" : view.detailLabel).c_str()));
                    break;
                }
            }
        }
    }

    // 7. Render Dimensions
    auto drawIsoArrow = [&](const Vec2& tipMm, const Vec2& dirIntoDimMm) {
        const Vec2 u = dirIntoDimMm.normalized();
        const Vec2 n{-u.y, u.x};
        const double len = 3.2;
        const double halfW = 0.52;
        QPolygonF tri;
        tri << toPt(tipMm.x, tipMm.y)
            << toPt(tipMm.x + u.x * len + n.x * halfW, tipMm.y + u.y * len + n.y * halfW)
            << toPt(tipMm.x + u.x * len - n.x * halfW, tipMm.y + u.y * len - n.y * halfW);
        painter.save();
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(10, 14, 18));
        painter.drawPolygon(tri);
        painter.restore();
    };

    for (const DraftingDimension2D& dim : sheet.dimensions) {
        painter.setPen(makeMmPen(QColor(10, 14, 18), 0.25));
        const std::string mainTxt = formatDimensionLabel(dim);
        const QString qMainTxt = QString::fromUtf8(mainTxt.c_str());
        const QString qUpper = QString::fromUtf8(dim.upperTol.c_str());
        const QString qLower = QString::fromUtf8(dim.lowerTol.c_str());
        const bool hasTol = !dim.upperTol.empty() || !dim.lowerTol.empty();

        const QFont mainFont = makeFontMm(3.2, false);
        const QFont tolFont = makeFontMm(2.0, false);
        const QFontMetricsF fmMain(mainFont);
        const QFontMetricsF fmTol(tolFont);
        const double mainWidthPx = fmMain.horizontalAdvance(qMainTxt);
        const double tolWidthPx = hasTol
                                      ? (std::max(fmTol.horizontalAdvance(qUpper), fmTol.horizontalAdvance(qLower)) + 1.4 * pxPerMm)
                                      : 0.0;
        const double totalWidthPx = mainWidthPx + (hasTol ? (1.1 * pxPerMm + tolWidthPx) : 0.0);
        const double totalWidthMm = totalWidthPx / std::max(1e-4, sx);

        if (dim.kind == Dimension2DKind::Diameter || dim.kind == Dimension2DKind::Radius ||
            dim.kind == Dimension2DKind::HoleThreadCallout || dim.kind == Dimension2DKind::ChamferC) {
            painter.drawLine(toPt(dim.p1SheetMm.x, dim.p1SheetMm.y), toPt(dim.textSheetMm.x, dim.textSheetMm.y));
            const double shelfDir = (dim.textSheetMm.x >= dim.p1SheetMm.x) ? 1.0 : -1.0;
            const double shelfLen = std::max(14.0, totalWidthMm + 3.2);
            painter.drawLine(
                toPt(dim.textSheetMm.x, dim.textSheetMm.y),
                toPt(dim.textSheetMm.x + shelfDir * shelfLen, dim.textSheetMm.y));
            drawIsoArrow(dim.p1SheetMm, (dim.textSheetMm - dim.p1SheetMm).normalized());

            const double startXMm = (shelfDir > 0.0) ? (dim.textSheetMm.x + 1.2) : (dim.textSheetMm.x - shelfLen + 1.2);
            const QPointF startPx = toPt(startXMm, dim.textSheetMm.y);
            painter.setFont(mainFont);
            painter.drawText(QPointF(startPx.x(), startPx.y() - 0.9 * pxPerMm), qMainTxt);
            if (hasTol) {
                painter.setFont(tolFont);
                const double tolX = startPx.x() + mainWidthPx + 1.1 * pxPerMm;
                painter.drawText(QPointF(tolX, startPx.y() - 2.6 * pxPerMm), qUpper);
                painter.drawText(QPointF(tolX, startPx.y() - 0.5 * pxPerMm), qLower);
            }
        } else {
            Vec2 measureDir = dim.p2SheetMm - dim.p1SheetMm;
            if (dim.kind == Dimension2DKind::Horizontal) {
                measureDir = {1.0, 0.0};
            } else if (dim.kind == Dimension2DKind::Vertical) {
                measureDir = {0.0, 1.0};
            } else if (measureDir.lengthSq() < 1e-8) {
                measureDir = {1.0, 0.0};
            } else {
                measureDir = measureDir.normalized();
            }
            const Vec2 extDir{-measureDir.y, measureDir.x};
            const double offsetDist = (dim.textSheetMm - dim.p1SheetMm).dot(extDir);
            const Vec2 d1 = dim.p1SheetMm + extDir * offsetDist;
            const Vec2 d2 = d1 + measureDir * (dim.p2SheetMm - dim.p1SheetMm).dot(measureDir);
            const double signExt = (offsetDist >= 0.0) ? 1.0 : -1.0;

            // Extension lines with 1 mm gap and 2 mm overshoot
            painter.drawLine(
                toPt(dim.p1SheetMm.x + extDir.x * signExt * 1.0, dim.p1SheetMm.y + extDir.y * signExt * 1.0),
                toPt(d1.x + extDir.x * signExt * 2.0, d1.y + extDir.y * signExt * 2.0));
            painter.drawLine(
                toPt(dim.p2SheetMm.x + extDir.x * signExt * 1.0, dim.p2SheetMm.y + extDir.y * signExt * 1.0),
                toPt(d2.x + extDir.x * signExt * 2.0, d2.y + extDir.y * signExt * 2.0));

            // Dimension line & arrows
            painter.drawLine(toPt(d1.x, d1.y), toPt(d2.x, d2.y));
            const Vec2 span = d2 - d1;
            if (span.length() > 6.5) {
                drawIsoArrow(d1, span.normalized());
                drawIsoArrow(d2, (d1 - d2).normalized());
            }

            const Vec2 mid = (d1 + d2) * 0.5 + extDir * 2.4;
            const QPointF midPx = toPt(mid.x, mid.y);
            double deg = std::atan2(measureDir.y, measureDir.x) * (180.0 / kPi);
            if (deg > 90.0) deg -= 180.0;
            if (deg <= -90.0) deg += 180.0;

            painter.save();
            painter.translate(midPx);
            painter.rotate(-deg);
            const double startX = -0.5 * totalWidthPx;
            painter.setFont(mainFont);
            painter.drawText(QPointF(startX, fmMain.ascent() * 0.35), qMainTxt);
            if (hasTol) {
                painter.setFont(tolFont);
                const double tolX = startX + mainWidthPx + 1.1 * pxPerMm;
                painter.drawText(QPointF(tolX, -0.35 * pxPerMm), qUpper);
                painter.drawText(QPointF(tolX, 2.15 * pxPerMm), qLower);
            }
            painter.restore();
        }
    }

    // 8. Render GD&T Frames, Surface Roughness, Datum Triangles & Balloons
    for (const DraftingSymbol2D& sym : sheet.symbols) {
        painter.setPen(makeMmPen(QColor(10, 14, 18), 0.25));
        switch (sym.kind) {
        case DraftingSymbolKind::BalloonCallout: {
            const double rBalloon = 3.6;
            const Vec2 dir = (sym.attachSheetMm - sym.elbowSheetMm);
            const Vec2 rim = (dir.length() > rBalloon)
                                 ? (sym.elbowSheetMm + dir.normalized() * rBalloon)
                                 : sym.elbowSheetMm;
            painter.drawLine(toPt(sym.attachSheetMm.x, sym.attachSheetMm.y), toPt(rim.x, rim.y));
            painter.save();
            painter.setBrush(QColor(10, 14, 18));
            painter.drawEllipse(toPt(sym.attachSheetMm.x, sym.attachSheetMm.y), 0.7 * sx, 0.7 * sy);
            painter.setBrush(Qt::white);
            painter.drawEllipse(toPt(sym.elbowSheetMm.x, sym.elbowSheetMm.y), rBalloon * sx, rBalloon * sy);
            painter.restore();
            painter.setFont(makeFontMm(3.2, true));
            painter.drawText(
                toRect(sym.elbowSheetMm.x - rBalloon, sym.elbowSheetMm.y - rBalloon, 2.0 * rBalloon, 2.0 * rBalloon),
                Qt::AlignCenter,
                QString::number(sym.balloonNumber));
            break;
        }
        case DraftingSymbolKind::FeatureControlFrame: {
            painter.drawLine(toPt(sym.attachSheetMm.x, sym.attachSheetMm.y), toPt(sym.elbowSheetMm.x, sym.elbowSheetMm.y));
            drawIsoArrow(sym.attachSheetMm, (sym.elbowSheetMm - sym.attachSheetMm).normalized());

            std::vector<std::string> cells;
            cells.push_back(sym.fcf.symbolGlyph());
            std::string tolStr = (sym.fcf.diameterZone ? "Φ" : "") + formatCleanNum(sym.fcf.toleranceValueMm, 3);
            if (sym.fcf.modifier == MaterialConditionModifier::MaximumMaterialCondition) tolStr += " Ⓜ";
            if (sym.fcf.modifier == MaterialConditionModifier::LeastMaterialCondition) tolStr += " Ⓛ";
            cells.push_back(tolStr);
            if (!sym.fcf.primaryDatum.empty()) cells.push_back(sym.fcf.primaryDatum);
            if (!sym.fcf.secondaryDatum.empty()) cells.push_back(sym.fcf.secondaryDatum);
            if (!sym.fcf.tertiaryDatum.empty()) cells.push_back(sym.fcf.tertiaryDatum);

            double curX = sym.elbowSheetMm.x;
            const double boxH = 6.4;
            const double boxY = sym.elbowSheetMm.y - 0.5 * boxH;
            painter.setFont(makeFontMm(2.9, false));
            for (std::size_t idx = 0; idx < cells.size(); ++idx) {
                const double wCell = (idx == 1) ? 14.5 : 6.8;
                painter.fillRect(toRect(curX, boxY, wCell, boxH), Qt::white);
                painter.drawRect(toRect(curX, boxY, wCell, boxH));
                painter.drawText(toRect(curX, boxY, wCell, boxH), Qt::AlignCenter, QString::fromUtf8(cells[idx].c_str()));
                curX += wCell;
            }
            break;
        }
        case DraftingSymbolKind::SurfaceRoughness: {
            const Vec2 tip = sym.attachSheetMm;
            const double h1 = 3.6;
            const double h2 = 7.4;
            const double tan30 = 0.57735026919;
            QPolygonF check;
            check << toPt(tip.x - h1 * tan30, tip.y + h1)
                  << toPt(tip.x, tip.y)
                  << toPt(tip.x + h2 * tan30, tip.y + h2)
                  << toPt(tip.x + h2 * tan30 + 10.5, tip.y + h2);
            painter.drawPolyline(check);
            if (sym.balloonNumber == 2) {
                // GB/T 131 Material removal prohibited: inscribed circle inside 60-deg V
                const double rIn = h1 / 3.0;
                const double cy = tip.y + 2.0 * rIn;
                painter.drawEllipse(toPt(tip.x, cy), rIn * sx, rIn * sy);
            } else if (sym.balloonNumber != 0) {
                // GB/T 131 Material removal required: closed horizontal top bar
                painter.drawLine(toPt(tip.x - h1 * tan30, tip.y + h1), toPt(tip.x + h1 * tan30, tip.y + h1));
            }
            painter.setFont(makeFontMm(2.7, false));
            painter.drawText(
                toRect(tip.x + h1 * tan30 + 0.5, tip.y + h2 + 0.3, 16.0, 3.8),
                Qt::AlignLeft | Qt::AlignVCenter,
                QString::fromUtf8(sym.text.c_str()));
            break;
        }
        case DraftingSymbolKind::DatumTriangle: {
            const Vec2 base = sym.attachSheetMm;
            QPolygonF tri;
            tri << toPt(base.x - 2.2, base.y) << toPt(base.x + 2.2, base.y) << toPt(base.x, base.y + 3.6);
            painter.save();
            painter.setBrush(QColor(10, 14, 18));
            painter.drawPolygon(tri);
            painter.restore();
            painter.drawLine(toPt(base.x, base.y + 3.6), toPt(base.x, base.y + 8.0));
            painter.fillRect(toRect(base.x - 3.2, base.y + 8.0, 6.4, 6.4), Qt::white);
            painter.drawRect(toRect(base.x - 3.2, base.y + 8.0, 6.4, 6.4));
            painter.setFont(makeFontMm(3.1, true));
            painter.drawText(
                toRect(base.x - 3.2, base.y + 8.0, 6.4, 6.4),
                Qt::AlignCenter,
                QString::fromUtf8(sym.text.empty() ? "A" : sym.text.c_str()));
            break;
        }
        case DraftingSymbolKind::LeaderNote:
        case DraftingSymbolKind::WeldSymbol: {
            painter.drawLine(toPt(sym.attachSheetMm.x, sym.attachSheetMm.y), toPt(sym.elbowSheetMm.x, sym.elbowSheetMm.y));
            painter.drawLine(toPt(sym.elbowSheetMm.x, sym.elbowSheetMm.y), toPt(sym.elbowSheetMm.x + 16.0, sym.elbowSheetMm.y));
            drawIsoArrow(sym.attachSheetMm, (sym.elbowSheetMm - sym.attachSheetMm).normalized());
            painter.setFont(makeFontMm(2.8, false));
            painter.drawText(
                toRect(sym.elbowSheetMm.x + 1.0, sym.elbowSheetMm.y + 0.6, 30.0, 4.5),
                Qt::AlignLeft | Qt::AlignVCenter,
                QString::fromUtf8(sym.text.c_str()));
            break;
        }
        }
    }

    painter.restore();
}

} // namespace

// ============================================================================
// FeatureControlFrame & DrawingSheet Methods
// ============================================================================

std::string FeatureControlFrame::symbolGlyph() const {
    switch (characteristic) {
    case GdtCharacteristic::Straightness: return "⏤";
    case GdtCharacteristic::Flatness: return "⏥";
    case GdtCharacteristic::Circularity: return "○";
    case GdtCharacteristic::Cylindricity: return "⌭";
    case GdtCharacteristic::ProfileOfLine: return "⌒";
    case GdtCharacteristic::ProfileOfSurface: return "⌓";
    case GdtCharacteristic::Parallelism: return "∥";
    case GdtCharacteristic::Perpendicularity: return "⊥";
    case GdtCharacteristic::Angularity: return "∠";
    case GdtCharacteristic::Position: return "⌖";
    case GdtCharacteristic::Concentricity: return "◎";
    case GdtCharacteristic::Symmetry: return "⌯";
    case GdtCharacteristic::CircularRunout: return "↗";
    case GdtCharacteristic::TotalRunout: return "⇗";
    }
    return "⌖";
}

std::string FeatureControlFrame::formattedSummary() const {
    std::ostringstream oss;
    oss << "[" << symbolGlyph() << " | ";
    if (diameterZone) {
        oss << "Φ";
    }
    oss << formatCleanNum(toleranceValueMm, 3);
    if (modifier == MaterialConditionModifier::MaximumMaterialCondition) {
        oss << " Ⓜ";
    } else if (modifier == MaterialConditionModifier::LeastMaterialCondition) {
        oss << " Ⓛ";
    }
    if (!primaryDatum.empty()) {
        oss << " | " << primaryDatum;
    }
    if (!secondaryDatum.empty()) {
        oss << " | " << secondaryDatum;
    }
    if (!tertiaryDatum.empty()) {
        oss << " | " << tertiaryDatum;
    }
    oss << "]";
    return oss.str();
}

Vec2 DrawingSheet::paperDimensionsMm() const noexcept {
    switch (size) {
    case DrawingSheetSize::A4_Landscape: return {297.0, 210.0};
    case DrawingSheetSize::A4_Portrait: return {210.0, 297.0};
    case DrawingSheetSize::A3_Landscape: return {420.0, 297.0};
    case DrawingSheetSize::A2_Landscape: return {594.0, 420.0};
    case DrawingSheetSize::A1_Landscape: return {841.0, 594.0};
    case DrawingSheetSize::A0_Landscape: return {1189.0, 841.0};
    }
    return {420.0, 297.0};
}

// ============================================================================
// DraftingEngine Implementation
// ============================================================================

ErrorCode DraftingEngine::computeViewProjection(
    DraftingView& viewInOut,
    const std::vector<BrepBody>& modelBodies,
    const DraftingView* parentView) {
    viewInOut.lines.clear();
    viewInOut.viewNotes.clear();
    const double viewScale = std::max(0.02, viewInOut.scale);

    // DetailMagnified: clip projected lines of parentView against circular capture region
    if (viewInOut.orientation == StandardViewOrientation::DetailMagnified) {
        if (!parentView) {
            return ErrorCode::InvalidInput;
        }
        const double parentScale = std::max(0.02, parentView->scale);
        const double magRatio = viewScale / parentScale;
        const Vec2 capCenter = viewInOut.detailCenterInParentMm;
        const double capRadius = std::max(1.0, viewInOut.detailCaptureRadiusMm);

        for (const ProjectedLine2D& srcLine : parentView->lines) {
            if (srcLine.polylinePaperMm.size() < 2) {
                continue;
            }

            std::vector<Vec2> curStrip;
            for (std::size_t i = 0; i + 1 < srcLine.polylinePaperMm.size(); ++i) {
                const auto clipped = clipSegmentToCircle(
                    srcLine.polylinePaperMm[i],
                    srcLine.polylinePaperMm[i + 1],
                    capCenter,
                    capRadius);
                if (!clipped.has_value()) {
                    if (curStrip.size() >= 2) {
                        ProjectedLine2D piece;
                        piece.role = srcLine.role;
                        piece.isCircleOrArc = srcLine.isCircleOrArc;
                        piece.arcCenterLocalMm = (srcLine.arcCenterLocalMm - capCenter) * magRatio;
                        piece.arcRadiusModelMm = srcLine.arcRadiusModelMm;
                        piece.polylinePaperMm = std::move(curStrip);
                        viewInOut.lines.push_back(std::move(piece));
                    }
                    curStrip.clear();
                    continue;
                }

                const Vec2 mA = (clipped->first - capCenter) * magRatio;
                const Vec2 mB = (clipped->second - capCenter) * magRatio;
                if (curStrip.empty()) {
                    curStrip.push_back(mA);
                    curStrip.push_back(mB);
                } else if ((curStrip.back() - mA).lengthSq() < 1e-6) {
                    curStrip.push_back(mB);
                } else {
                    if (curStrip.size() >= 2) {
                        ProjectedLine2D piece;
                        piece.role = srcLine.role;
                        piece.isCircleOrArc = srcLine.isCircleOrArc;
                        piece.arcCenterLocalMm = (srcLine.arcCenterLocalMm - capCenter) * magRatio;
                        piece.arcRadiusModelMm = srcLine.arcRadiusModelMm;
                        piece.polylinePaperMm = std::move(curStrip);
                        viewInOut.lines.push_back(std::move(piece));
                    }
                    curStrip = {mA, mB};
                }
            }
            if (curStrip.size() >= 2) {
                ProjectedLine2D piece;
                piece.role = srcLine.role;
                piece.isCircleOrArc = srcLine.isCircleOrArc;
                piece.arcCenterLocalMm = (srcLine.arcCenterLocalMm - capCenter) * magRatio;
                piece.arcRadiusModelMm = srcLine.arcRadiusModelMm;
                piece.polylinePaperMm = std::move(curStrip);
                viewInOut.lines.push_back(std::move(piece));
            }
        }

        // Add circular detail boundary
        const double outR = capRadius * magRatio;
        ProjectedLine2D borderCircle;
        borderCircle.role = ProjectedLine2D::LayerRole::VisibleSmooth;
        borderCircle.isCircleOrArc = true;
        borderCircle.arcCenterLocalMm = {0.0, 0.0};
        borderCircle.arcRadiusModelMm = capRadius / parentScale;
        borderCircle.startAngleRad = 0.0;
        borderCircle.endAngleRad = 2.0 * kPi;
        constexpr int kCircleSegs = 64;
        for (int i = 0; i <= kCircleSegs; ++i) {
            const double ang = (2.0 * kPi * static_cast<double>(i)) / static_cast<double>(kCircleSegs);
            borderCircle.polylinePaperMm.emplace_back(outR * std::cos(ang), outR * std::sin(ang));
        }
        viewInOut.lines.push_back(std::move(borderCircle));
        updateViewLocalBounds(viewInOut);
        return ErrorCode::Ok;
    }

    // Gather non-null model bodies & compute unified 3D bounding-box center for orthographic alignment
    std::vector<BrepBody> validBodies;
    BoundingBox3D modelBox;
    for (const BrepBody& b : modelBodies) {
        if (!b.isNull()) {
            validBodies.push_back(b);
            modelBox.expand(b.boundingBox());
        }
    }
    if (validBodies.empty()) {
        updateViewLocalBounds(viewInOut);
        return ErrorCode::InvalidInput;
    }

    const Vec3 modelCenter = modelBox.valid() ? modelBox.center() : Vec3{0.0, 0.0, 0.0};
    const gp_Ax2 ax2 = buildViewProjectorAx2(viewInOut.orientation, modelCenter, viewInOut.sectionPlane);
    HLRAlgo_Projector projector(ax2);
    projector.Scaled(true);

    occ::handle<HLRBRep_Algo> hlr = new HLRBRep_Algo();
    std::vector<BrepBody> bodiesForCenterlines;

    if (viewInOut.orientation == StandardViewOrientation::SectionAA) {
        const Vec3 secOrig = viewInOut.sectionPlane.origin;
        const Vec3 secNorm = viewInOut.sectionPlane.zAxis.normalized();
        const gp_Pln cutPln(
            gp_Pnt(secOrig.x, secOrig.y, secOrig.z),
            gp_Dir(secNorm.x, secNorm.y, secNorm.z));
        const double planeSpan = std::max(5000.0, modelBox.diagonal() * 8.0);
        const TopoDS_Face splitToolFace =
            BRepBuilderAPI_MakeFace(cutPln, -planeSpan, planeSpan, -planeSpan, planeSpan).Face();

        int bodyHatchIdx = 0;
        for (const BrepBody& srcBody : validBodies) {
            // 1. Exact cut loops via BRepAlgoAPI_Section + 45-degree hatch generation
            NCollection_List<TopoDS_Shape> secArgs;
            NCollection_List<TopoDS_Shape> secTools;
            secArgs.Append(srcBody.shape());
            secTools.Append(splitToolFace);

            BRepAlgoAPI_Section secAlgo;
            secAlgo.SetArguments(secArgs);
            secAlgo.SetTools(secTools);
            secAlgo.SetNonDestructive(true);
            secAlgo.Build();
            if (secAlgo.IsDone() && !secAlgo.Shape().IsNull()) {
                generateMaterialSectionHatch(
                    secAlgo.Shape(),
                    projector,
                    viewScale,
                    viewInOut.hatchPattern,
                    viewInOut.hatchPitchMm,
                    bodyHatchIdx,
                    viewInOut.lines);
            }
            ++bodyHatchIdx;

            // 2. Cut body via BRepAlgoAPI_Splitter keeping half-space behind sectionPlane
            BRepAlgoAPI_Splitter splitter;
            splitter.SetArguments(secArgs);
            splitter.SetTools(secTools);
            splitter.SetNonDestructive(true);
            splitter.Build();

            bool addedHalfSolid = false;
            if (splitter.IsDone() && !splitter.Shape().IsNull()) {
                for (TopExp_Explorer exp(splitter.Shape(), TopAbs_SOLID); exp.More(); exp.Next()) {
                    const TopoDS_Shape& subSolid = exp.Current();
                    GProp_GProps vProps;
                    BRepGProp::VolumeProperties(subSolid, vProps);
                    const gp_Pnt cog = vProps.CentreOfMass();
                    const Vec3 cogVec{cog.X(), cog.Y(), cog.Z()};
                    if ((cogVec - secOrig).dot(secNorm) <= 1e-3) {
                        hlr->Add(subSolid);
                        bodiesForCenterlines.emplace_back(subSolid);
                        addedHalfSolid = true;
                    }
                }
            }
            if (!addedHalfSolid) {
                hlr->Add(srcBody.shape());
                bodiesForCenterlines.push_back(srcBody);
            }
        }
    } else {
        for (const BrepBody& srcBody : validBodies) {
            hlr->Add(srcBody.shape());
            bodiesForCenterlines.push_back(srcBody);
        }
    }

    hlr->Projector(projector);
    hlr->Update();
    hlr->Hide();

    HLRBRep_HLRToShape hlrShapes(hlr);

    extractHlrCompoundEdges(
        hlrShapes.VCompound(),
        ProjectedLine2D::LayerRole::VisibleOuter,
        viewScale,
        viewInOut.lines);
    extractHlrCompoundEdges(
        hlrShapes.OutLineVCompound(),
        ProjectedLine2D::LayerRole::VisibleOuter,
        viewScale,
        viewInOut.lines);

    if (viewInOut.showSmoothEdges) {
        extractHlrCompoundEdges(
            hlrShapes.Rg1LineVCompound(),
            ProjectedLine2D::LayerRole::VisibleSmooth,
            viewScale,
            viewInOut.lines);
    }

    if (viewInOut.showHiddenLines) {
        extractHlrCompoundEdges(
            hlrShapes.HCompound(),
            ProjectedLine2D::LayerRole::HiddenDashed,
            viewScale,
            viewInOut.lines);
        extractHlrCompoundEdges(
            hlrShapes.OutLineHCompound(),
            ProjectedLine2D::LayerRole::HiddenDashed,
            viewScale,
            viewInOut.lines);
    }

    if (viewInOut.showAutoCenterlines) {
        emitAutoCenterlines(bodiesForCenterlines, hlr->Projector(), viewScale, viewInOut.lines);
    }

    updateViewLocalBounds(viewInOut);
    return ErrorCode::Ok;
}

ErrorCode DraftingEngine::populateFlatPatternView(
    DraftingView& viewInOut,
    const FlatPatternResult& flatPattern) {
    viewInOut.orientation = StandardViewOrientation::SheetMetalFlatPattern;
    viewInOut.lines.clear();
    viewInOut.viewNotes.clear();
    if (viewInOut.name.empty() || viewInOut.name == "主视图") {
        viewInOut.name = "钣金展开图";
    }

    const double scale = std::max(0.02, viewInOut.scale);
    BoundingBox3D rawBox;
    for (const auto& loop : flatPattern.outerAndCutoutPolylinesMm) {
        for (const Vec2& p : loop) {
            rawBox.expand(Vec3{p.x, p.y, 0.0});
        }
    }
    const Vec2 center2D = rawBox.valid()
                              ? Vec2{rawBox.center().x, rawBox.center().y}
                              : Vec2{0.0, 0.0};

    for (const auto& loop : flatPattern.outerAndCutoutPolylinesMm) {
        if (loop.size() < 2) {
            continue;
        }
        ProjectedLine2D cutLine;
        cutLine.role = ProjectedLine2D::LayerRole::VisibleOuter;
        cutLine.polylinePaperMm.reserve(loop.size() + 1);
        for (const Vec2& p : loop) {
            cutLine.polylinePaperMm.push_back((p - center2D) * scale);
        }
        if ((loop.front() - loop.back()).lengthSq() > 1e-6) {
            cutLine.polylinePaperMm.push_back((loop.front() - center2D) * scale);
        }
        viewInOut.lines.push_back(std::move(cutLine));
    }

    for (const FlatPatternBendLine& bend : flatPattern.bendLines) {
        ProjectedLine2D bLine;
        bLine.role = ProjectedLine2D::LayerRole::BendLine;
        bLine.polylinePaperMm = {
            (bend.startMm - center2D) * scale,
            (bend.endMm - center2D) * scale,
        };
        viewInOut.lines.push_back(std::move(bLine));

        if ((bend.tan1EndMm - bend.tan1StartMm).lengthSq() > 1e-4) {
            ProjectedLine2D t1;
            t1.role = ProjectedLine2D::LayerRole::VisibleSmooth;
            t1.polylinePaperMm = {
                (bend.tan1StartMm - center2D) * scale,
                (bend.tan1EndMm - center2D) * scale,
            };
            viewInOut.lines.push_back(std::move(t1));
        }
        if ((bend.tan2EndMm - bend.tan2StartMm).lengthSq() > 1e-4) {
            ProjectedLine2D t2;
            t2.role = ProjectedLine2D::LayerRole::VisibleSmooth;
            t2.polylinePaperMm = {
                (bend.tan2StartMm - center2D) * scale,
                (bend.tan2EndMm - center2D) * scale,
            };
            viewInOut.lines.push_back(std::move(t2));
        }

        if (!bend.callout.empty()) {
            const Vec2 mid = ((bend.startMm + bend.endMm) * 0.5 - center2D) * scale;
            viewInOut.viewNotes.emplace_back(mid, bend.callout);
        }
    }

    if (flatPattern.blankWidthMm > 0.0 && flatPattern.blankHeightMm > 0.0) {
        std::ostringstream blankNote;
        blankNote << "展开毛坯: " << std::fixed << std::setprecision(1)
                  << flatPattern.blankWidthMm << " × " << flatPattern.blankHeightMm << " mm";
        const double noteY = rawBox.valid() ? ((rawBox.minPt.y - center2D.y) * scale - 13.0) : -20.0;
        viewInOut.viewNotes.emplace_back(Vec2{0.0, noteY}, blankNote.str());
    }

    updateViewLocalBounds(viewInOut);
    return ErrorCode::Ok;
}

void DraftingEngine::updateSheetFromPart(DrawingSheet& sheet, const PartDocument& part) {
    std::vector<BrepBody> bodies;
    double totalMassKg = 0.0;
    const EngineeringMaterial& mat = part.material();

    for (const SceneBodyObject& sb : part.activeBodies()) {
        if (!sb.isCurve && !sb.brep.isNull()) {
            bodies.push_back(sb.brep);
            if (!sb.isSheet) {
                totalMassKg += AnalysisOps::computeMassProperties(sb.brep, mat).massKg;
            }
        }
    }

    const SheetMetalPartModel* smModel = nullptr;
    for (const FeatureRecord& feat : part.features()) {
        if (!feat.suppressed && feat.ownedSheetMetal) {
            smModel = feat.ownedSheetMetal.get();
        }
    }

    if (!part.partName().empty() &&
        (sheet.titleBlock.drawingTitle.empty() || sheet.titleBlock.drawingTitle == "机械零件工程图")) {
        sheet.titleBlock.drawingTitle = part.partName();
    }
    sheet.titleBlock.materialText = mat.nameZh;
    {
        std::ostringstream mOss;
        mOss << std::fixed << std::setprecision(3) << totalMassKg << " kg";
        sheet.titleBlock.massText = mOss.str();
    }
    if (!sheet.views.empty()) {
        sheet.titleBlock.scaleText = formatScaleRatio(sheet.views.front().scale);
    }

    const HatchPatternKind matHatch = hatchPatternForMaterial(mat);

    // Pass 1: Non-detail views
    for (DraftingView& view : sheet.views) {
        if (view.hatchPattern != HatchPatternKind::None) {
            view.hatchPattern = matHatch;
        }
        if (view.orientation == StandardViewOrientation::DetailMagnified) {
            continue;
        }
        if (view.orientation == StandardViewOrientation::SheetMetalFlatPattern && smModel) {
            const Result<FlatPatternResult> fpRes = SheetMetalOps::generateFlatPattern(*smModel);
            if (fpRes.ok()) {
                populateFlatPatternView(view, *fpRes.value);
                continue;
            }
        }
        computeViewProjection(view, bodies, nullptr);
    }

    // Pass 2: Detail views referencing parent view
    for (DraftingView& view : sheet.views) {
        if (view.orientation != StandardViewOrientation::DetailMagnified) {
            continue;
        }
        const DraftingView* parent = nullptr;
        for (const DraftingView& cand : sheet.views) {
            if (cand.viewId == view.parentViewId && &cand != &view) {
                parent = &cand;
                break;
            }
        }
        if (!parent && !sheet.views.empty() && &sheet.views.front() != &view) {
            parent = &sheet.views.front();
        }
        computeViewProjection(view, bodies, parent);
    }

    // Single-part summary BOM row
    sheet.bomRows.clear();
    BomRow row;
    row.itemNumber = 1;
    row.partNumber = sheet.titleBlock.drawingNumber;
    row.partName = part.partName().empty() ? sheet.titleBlock.drawingTitle : part.partName();
    row.materialName = mat.nameZh;
    row.quantity = 1;
    row.unitMassKg = totalMassKg;
    row.totalMassKg = totalMassKg;
    sheet.bomRows.push_back(std::move(row));
}

void DraftingEngine::updateSheetFromAssembly(
    DrawingSheet& sheet,
    const AssemblyDocument& assy,
    bool generateAutoBalloons) {
    std::vector<BrepBody> worldBodies;
    BoundingBox3D assyWorldBox;

    struct BomAccumulator {
        int itemNumber = 0;
        std::string partName;
        std::string materialZh;
        int qty = 0;
        double unitMassKg = 0.0;
        Vec3 sampleWorldCentroid{0.0, 0.0, 0.0};
    };

    std::vector<std::string> orderKeys;
    std::unordered_map<std::string, BomAccumulator> bomMap;
    double sumAssemblyMassKg = 0.0;

    for (const AssemblyComponent& comp : assy.components()) {
        if (!comp.visible || !comp.part) {
            continue;
        }
        const RigidTransform xf = assy.effectiveTransform(comp);
        const EngineeringMaterial& mat = comp.part->material();
        const std::string key = comp.part->partName().empty() ? comp.instanceName : comp.part->partName();

        double compMassKg = 0.0;
        Vec3 compWorldCentroid = xf.trans;
        bool hasSolid = false;

        for (const SceneBodyObject& sb : comp.part->activeBodies()) {
            if (!sb.isCurve && !sb.brep.isNull()) {
                BrepBody wb = sb.brep.transformed(xf);
                const BoundingBox3D wbox = wb.boundingBox();
                if (wbox.valid()) {
                    assyWorldBox.expand(wbox);
                    if (!hasSolid) {
                        compWorldCentroid = wbox.center();
                    }
                }
                if (!sb.isSheet) {
                    compMassKg += AnalysisOps::computeMassProperties(sb.brep, mat).massKg;
                    hasSolid = true;
                }
                worldBodies.push_back(std::move(wb));
            }
        }

        auto it = bomMap.find(key);
        if (it == bomMap.end()) {
            BomAccumulator acc;
            acc.itemNumber = static_cast<int>(orderKeys.size()) + 1;
            acc.partName = key;
            acc.materialZh = mat.nameZh;
            acc.qty = 1;
            acc.unitMassKg = compMassKg;
            acc.sampleWorldCentroid = compWorldCentroid;
            orderKeys.push_back(key);
            bomMap.emplace(key, std::move(acc));
        } else {
            it->second.qty += 1;
        }
        sumAssemblyMassKg += compMassKg;
    }

    sheet.bomRows.clear();
    for (const std::string& k : orderKeys) {
        const BomAccumulator& acc = bomMap[k];
        BomRow row;
        row.itemNumber = acc.itemNumber;
        row.partNumber = "UG-" + std::to_string(100 + acc.itemNumber);
        row.partName = acc.partName;
        row.materialName = acc.materialZh;
        row.quantity = acc.qty;
        row.unitMassKg = acc.unitMassKg;
        row.totalMassKg = acc.unitMassKg * static_cast<double>(acc.qty);
        sheet.bomRows.push_back(std::move(row));
    }

    if (!assy.name().empty() &&
        (sheet.titleBlock.drawingTitle.empty() || sheet.titleBlock.drawingTitle == "机械零件工程图")) {
        sheet.titleBlock.drawingTitle = assy.name() + " 装配图";
    }
    sheet.titleBlock.materialText = (sheet.bomRows.size() == 1)
                                        ? sheet.bomRows.front().materialName
                                        : std::string("组合件");
    {
        std::ostringstream mOss;
        mOss << std::fixed << std::setprecision(3) << sumAssemblyMassKg << " kg";
        sheet.titleBlock.massText = mOss.str();
    }

    if (sheet.views.empty() && !worldBodies.empty()) {
        const Vec2 paper = sheet.paperDimensionsMm();
        DraftingView baseView;
        baseView.viewId = 1;
        baseView.name = "装配主视图";
        baseView.orientation = StandardViewOrientation::Isometric;
        baseView.sheetPositionMm = {paper.x * 0.36, paper.y * 0.56};
        baseView.scale = 1.0;
        sheet.views.push_back(std::move(baseView));
    }

    for (DraftingView& view : sheet.views) {
        if (view.orientation != StandardViewOrientation::DetailMagnified) {
            computeViewProjection(view, worldBodies, nullptr);
        }
    }
    for (DraftingView& view : sheet.views) {
        if (view.orientation == StandardViewOrientation::DetailMagnified) {
            const DraftingView* parent = !sheet.views.empty() ? &sheet.views.front() : nullptr;
            computeViewProjection(view, worldBodies, parent);
        }
    }

    if (generateAutoBalloons && !sheet.views.empty() && !orderKeys.empty()) {
        const DraftingView& primaryView = sheet.views.front();
        sheet.symbols.erase(
            std::remove_if(
                sheet.symbols.begin(),
                sheet.symbols.end(),
                [&](const DraftingSymbol2D& s) {
                    return s.kind == DraftingSymbolKind::BalloonCallout &&
                           s.ownerViewId == primaryView.viewId;
                }),
            sheet.symbols.end());

        const Vec3 modelCenter = assyWorldBox.valid() ? assyWorldBox.center() : Vec3{0.0, 0.0, 0.0};
        const gp_Ax2 ax2 = buildViewProjectorAx2(primaryView.orientation, modelCenter, primaryView.sectionPlane);
        HLRAlgo_Projector proj(ax2);
        proj.Scaled(true);

        const Vec3 viewSize = primaryView.localBounds2D.size();
        const double orbitRx = std::max(28.0, 0.5 * viewSize.x + 18.0);
        const double orbitRy = std::max(24.0, 0.5 * viewSize.y + 18.0);

        SafeTag nextSymId = 5000;
        for (const auto& s : sheet.symbols) {
            nextSymId = std::max(nextSymId, s.id + 1);
        }

        for (std::size_t idx = 0; idx < orderKeys.size(); ++idx) {
            const BomAccumulator& acc = bomMap[orderKeys[idx]];
            const Vec2 localAttach =
                projectPointWithProjector(proj, acc.sampleWorldCentroid) * std::max(0.02, primaryView.scale);
            const Vec2 attachSheet = primaryView.sheetPositionMm + localAttach;

            double ang = std::atan2(localAttach.y, localAttach.x);
            if (localAttach.lengthSq() < 4.0) {
                ang = (2.0 * kPi * static_cast<double>(idx)) / static_cast<double>(orderKeys.size()) + 0.4;
            } else {
                ang += 0.12 * static_cast<double>(idx);
            }

            DraftingSymbol2D balloon;
            balloon.id = nextSymId++;
            balloon.ownerViewId = primaryView.viewId;
            balloon.kind = DraftingSymbolKind::BalloonCallout;
            balloon.attachSheetMm = attachSheet;
            balloon.elbowSheetMm = primaryView.sheetPositionMm +
                                   Vec2{orbitRx * std::cos(ang), orbitRy * std::sin(ang)};
            balloon.balloonNumber = acc.itemNumber;
            balloon.text = std::to_string(acc.itemNumber);
            sheet.symbols.push_back(std::move(balloon));
        }
    }
}

void DraftingEngine::createStandardThreeViewsAndIso(
    DrawingSheet& sheet,
    const PartDocument& part,
    double scale,
    bool includeSectionAA) {
    sheet.views.clear();
    const Vec2 paper = sheet.paperDimensionsMm();
    const double W = paper.x;
    const double H = paper.y;

    double effectiveScale = scale;
    if (effectiveScale <= 0.0) {
        if (const SceneBodyObject* primary = part.primarySolidBody()) {
            const double diag = std::max(10.0, primary->brep.boundingBox().diagonal());
            effectiveScale = std::clamp((std::min(W, H) * 0.28) / diag, 0.1, 5.0);
        } else {
            effectiveScale = 1.0;
        }
    }

    // GB/T First-Angle Layout:
    // Front (upper-left), Top (directly below Front, aligned X), Left (right of Front, aligned Y), Isometric (upper-right)
    const double frontX = W * 0.27;
    const double frontY = H * 0.67;
    const double topY = H * 0.27;
    const double leftX = includeSectionAA ? (W * 0.52) : (W * 0.56);
    const double isoX = W * 0.78;
    const double isoY = H * 0.72;

    const HatchPatternKind matHatch = hatchPatternForMaterial(part.material());

    DraftingView vFront;
    vFront.viewId = 1;
    vFront.name = "主视图";
    vFront.orientation = StandardViewOrientation::Front;
    vFront.sheetPositionMm = {frontX, frontY};
    vFront.scale = effectiveScale;
    vFront.hatchPattern = matHatch;
    sheet.views.push_back(vFront);

    DraftingView vTop;
    vTop.viewId = 2;
    vTop.name = "俯视图";
    vTop.orientation = StandardViewOrientation::Top;
    vTop.parentViewId = 1;
    vTop.sheetPositionMm = {frontX, topY};
    vTop.scale = effectiveScale;
    vTop.hatchPattern = matHatch;
    sheet.views.push_back(vTop);

    DraftingView vLeft;
    vLeft.viewId = 3;
    vLeft.name = "左视图";
    vLeft.orientation = StandardViewOrientation::Left;
    vLeft.parentViewId = 1;
    vLeft.sheetPositionMm = {leftX, frontY};
    vLeft.scale = effectiveScale;
    vLeft.hatchPattern = matHatch;
    sheet.views.push_back(vLeft);

    DraftingView vIso;
    vIso.viewId = 4;
    vIso.name = "正等轴测图";
    vIso.orientation = StandardViewOrientation::Isometric;
    vIso.sheetPositionMm = {isoX, isoY};
    vIso.scale = effectiveScale;
    vIso.showHiddenLines = false;
    vIso.showAutoCenterlines = false;
    vIso.hatchPattern = matHatch;
    sheet.views.push_back(vIso);

    if (includeSectionAA) {
        BoundingBox3D pbox;
        for (const SceneBodyObject& sb : part.activeBodies()) {
            if (!sb.isCurve && !sb.brep.isNull()) {
                pbox.expand(sb.brep.boundingBox());
            }
        }
        DraftingView vSec;
        vSec.viewId = 5;
        vSec.name = "全剖视图 A-A";
        vSec.orientation = StandardViewOrientation::SectionAA;
        vSec.parentViewId = 2;
        vSec.sectionLabel = "A";
        vSec.hatchPattern = matHatch;
        if (matHatch == HatchPatternKind::CastIron) {
            vSec.hatchPitchMm = 2.2;
        }
        vSec.sectionPlane = CoordinateSystem::worldZX();
        if (pbox.valid()) {
            vSec.sectionPlane.origin = pbox.center();
        }
        // Observer stands at -Y looking toward +Y into back half of cut solid:
        vSec.sectionPlane.xAxis = {1.0, 0.0, 0.0};
        vSec.sectionPlane.yAxis = {0.0, 0.0, 1.0};
        vSec.sectionPlane.zAxis = {0.0, -1.0, 0.0};
        vSec.sheetPositionMm = {leftX, topY};
        vSec.scale = effectiveScale;
        sheet.views.push_back(vSec);
    }

    updateSheetFromPart(sheet, part);

    if (includeSectionAA) {
        const DraftingView* topRef = nullptr;
        for (const DraftingView& v : sheet.views) {
            if (v.viewId == 2) {
                topRef = &v;
                break;
            }
        }
        for (DraftingView& v : sheet.views) {
            if (v.viewId == 5 && topRef && v.sectionCutLineSheetMm.empty()) {
                const double halfSpan = std::max(18.0, topRef->localBounds2D.size().x * 0.58);
                // On Top view (+X right, +Y up), sight direction +Y (up) requires cutA -> cutB going left -> right
                v.sectionCutLineSheetMm = {
                    {topRef->sheetPositionMm.x - halfSpan, topRef->sheetPositionMm.y},
                    {topRef->sheetPositionMm.x + halfSpan, topRef->sheetPositionMm.y},
                };
            }
        }
    }
}

HatchPatternKind DraftingEngine::hatchPatternForMaterial(const EngineeringMaterial& mat) {
    auto toLowerAscii = [](const std::string& s) {
        std::string out = s;
        for (char& c : out) {
            if (c >= 'A' && c <= 'Z') {
                c = static_cast<char>(c - 'A' + 'a');
            }
        }
        return out;
    };

    const std::string& cat = mat.category;
    const std::string& zh = mat.nameZh;
    const std::string idLow = toLowerAscii(mat.id + " " + mat.nameEn);

    if (cat.find("铸铁") != std::string::npos || zh.find("铸铁") != std::string::npos ||
        zh.find("HT") != std::string::npos || zh.find("QT") != std::string::npos ||
        idLow.find("cast_iron") != std::string::npos || idLow.find("cast iron") != std::string::npos ||
        idLow.find("ductile") != std::string::npos || idLow.find("ht250") != std::string::npos ||
        idLow.find("qt450") != std::string::npos) {
        return HatchPatternKind::CastIron;
    }
    if (cat.find("铜合金") != std::string::npos || cat.find("铜") != std::string::npos ||
        zh.find("铜") != std::string::npos ||
        idLow.find("copper") != std::string::npos || idLow.find("brass") != std::string::npos ||
        idLow.find("bronze") != std::string::npos || idLow.find("h62") != std::string::npos) {
        return HatchPatternKind::CopperAlloy;
    }
    if (cat.find("工程塑料") != std::string::npos || cat.find("塑料") != std::string::npos ||
        cat.find("非金属") != std::string::npos || cat.find("橡胶") != std::string::npos ||
        zh.find("塑料") != std::string::npos || zh.find("尼龙") != std::string::npos ||
        zh.find("聚") != std::string::npos ||
        idLow.find("polymer") != std::string::npos || idLow.find("plastic") != std::string::npos ||
        idLow.find("abs") != std::string::npos || idLow.find("nylon") != std::string::npos ||
        idLow.find("pa6") != std::string::npos || idLow.find("peek") != std::string::npos ||
        idLow.find("pom") != std::string::npos || idLow.find("ptfe") != std::string::npos) {
        return HatchPatternKind::PolymerCross45;
    }
    if (cat.find("铝合金") != std::string::npos || cat.find("钛合金") != std::string::npos ||
        cat.find("轻合金") != std::string::npos ||
        zh.find("铝") != std::string::npos || zh.find("钛") != std::string::npos ||
        idLow.find("aluminum") != std::string::npos || idLow.find("aluminium") != std::string::npos ||
        idLow.find("titanium") != std::string::npos || idLow.find("6061") != std::string::npos ||
        idLow.find("7075") != std::string::npos || idLow.find("tc4") != std::string::npos ||
        idLow.find("ti6al4v") != std::string::npos || idLow.find("al_") != std::string::npos ||
        idLow.find("ti_") != std::string::npos) {
        return HatchPatternKind::AluminumLight;
    }
    return HatchPatternKind::Metal45;
}

void DraftingEngine::addSymmetryCenterlineBetweenParallelLines(
    DrawingSheet& sheet,
    SafeTag viewId,
    const Vec2& a1LocalMm,
    const Vec2& a2LocalMm,
    const Vec2& b1LocalMm,
    const Vec2& b2LocalMm) {
    DraftingView* targetView = nullptr;
    for (DraftingView& v : sheet.views) {
        if (v.viewId == viewId) {
            targetView = &v;
            break;
        }
    }
    if (!targetView) {
        return;
    }

    const Vec2 dirA = a2LocalMm - a1LocalMm;
    const Vec2 dirB = b2LocalMm - b1LocalMm;
    if (dirA.lengthSq() < 1e-10 && dirB.lengthSq() < 1e-10) {
        return;
    }

    const Vec2 refDir = (dirA.lengthSq() >= dirB.lengthSq()) ? dirA.normalized() : dirB.normalized();
    Vec2 aStart = a1LocalMm;
    Vec2 aEnd = a2LocalMm;
    if ((aEnd - aStart).dot(refDir) < 0.0) {
        std::swap(aStart, aEnd);
    }

    Vec2 bStart = b1LocalMm;
    Vec2 bEnd = b2LocalMm;
    if ((bEnd - bStart).dot(refDir) < 0.0) {
        std::swap(bStart, bEnd);
    }

    const Vec2 uA = (aEnd - aStart).lengthSq() > 1e-10 ? (aEnd - aStart).normalized() : refDir;
    const Vec2 uB = (bEnd - bStart).lengthSq() > 1e-10 ? (bEnd - bStart).normalized() : refDir;
    Vec2 axisDir = uA + uB;
    axisDir = (axisDir.lengthSq() > 1e-10) ? axisDir.normalized() : refDir;

    const Vec2 midA = (aStart + aEnd) * 0.5;
    const Vec2 midB = (bStart + bEnd) * 0.5;
    const Vec2 midOrigin = (midA + midB) * 0.5;

    const double t1 = (aStart - midOrigin).dot(axisDir);
    const double t2 = (aEnd - midOrigin).dot(axisDir);
    const double t3 = (bStart - midOrigin).dot(axisDir);
    const double t4 = (bEnd - midOrigin).dot(axisDir);
    const double tMin = std::min({t1, t2, t3, t4});
    const double tMax = std::max({t1, t2, t3, t4});

    constexpr double kOvershootMm = 3.0;
    ProjectedLine2D centerline;
    centerline.role = ProjectedLine2D::LayerRole::Centerline;
    centerline.polylinePaperMm = {
        midOrigin + axisDir * (tMin - kOvershootMm),
        midOrigin + axisDir * (tMax + kOvershootMm),
    };
    targetView->lines.push_back(std::move(centerline));
    updateViewLocalBounds(*targetView);
}

void DraftingEngine::addBoltCircleCenterline(
    DrawingSheet& sheet,
    SafeTag viewId,
    const std::vector<Vec2>& holeCentersLocalMm) {
    DraftingView* targetView = nullptr;
    for (DraftingView& v : sheet.views) {
        if (v.viewId == viewId) {
            targetView = &v;
            break;
        }
    }
    if (!targetView || holeCentersLocalMm.size() < 2) {
        return;
    }

    std::vector<Vec2> pts;
    pts.reserve(holeCentersLocalMm.size());
    for (const Vec2& p : holeCentersLocalMm) {
        bool dup = false;
        for (const Vec2& ex : pts) {
            if ((ex - p).lengthSq() < 1e-2) {
                dup = true;
                break;
            }
        }
        if (!dup) {
            pts.push_back(p);
        }
    }
    if (pts.size() < 2) {
        return;
    }

    Vec2 center{0.0, 0.0};
    double radiusPaperMm = 0.0;
    bool fitted = false;

    if (pts.size() >= 3) {
        Vec2 mean{0.0, 0.0};
        for (const Vec2& p : pts) {
            mean = mean + p;
        }
        mean = mean / static_cast<double>(pts.size());

        double sxx = 0.0;
        double syy = 0.0;
        double sxy = 0.0;
        double suuu = 0.0;
        double svvv = 0.0;
        for (const Vec2& p : pts) {
            const double u = p.x - mean.x;
            const double v = p.y - mean.y;
            const double r2 = u * u + v * v;
            sxx += u * u;
            syy += v * v;
            sxy += u * v;
            suuu += 0.5 * u * r2;
            svvv += 0.5 * v * r2;
        }
        const double det = sxx * syy - sxy * sxy;
        if (std::abs(det) > 1e-8) {
            const double dx = (suuu * syy - svvv * sxy) / det;
            const double dy = (sxx * svvv - sxy * suuu) / det;
            center = mean + Vec2{dx, dy};
            double rSum = 0.0;
            for (const Vec2& p : pts) {
                rSum += (p - center).length();
            }
            radiusPaperMm = rSum / static_cast<double>(pts.size());
            fitted = (radiusPaperMm > 0.5 && radiusPaperMm < 5000.0);
        }
    }

    if (!fitted) {
        // 2 diametrically opposite hole centers or 2 holes equidistant from view origin
        const Vec2& p0 = pts[0];
        const Vec2& p1 = pts[1];
        if (std::abs(p0.length() - p1.length()) < 0.35 && p0.length() > 1.0 &&
            (p0 + p1).length() > 0.5) {
            center = {0.0, 0.0};
            radiusPaperMm = 0.5 * (p0.length() + p1.length());
        } else {
            center = (p0 + p1) * 0.5;
            radiusPaperMm = 0.5 * (p1 - p0).length();
        }
    }

    if (radiusPaperMm < 0.5) {
        return;
    }

    const double safeScale = std::max(0.02, targetView->scale);

    // Discover any coaxial peer holes on the same bolt circle in this view for radial cross ticks
    std::vector<Vec2> allTickCenters = pts;
    for (const ProjectedLine2D& line : targetView->lines) {
        if (!line.isCircleOrArc || line.role == ProjectedLine2D::LayerRole::Centerline ||
            line.role == ProjectedLine2D::LayerRole::SectionHatch) {
            continue;
        }
        const double distToPitch = std::abs((line.arcCenterLocalMm - center).length() - radiusPaperMm);
        if (distToPitch < 0.35 && line.arcRadiusModelMm * safeScale < radiusPaperMm * 0.75) {
            bool exists = false;
            for (const Vec2& ex : allTickCenters) {
                if ((ex - line.arcCenterLocalMm).lengthSq() < 0.09) {
                    exists = true;
                    break;
                }
            }
            if (!exists) {
                allTickCenters.push_back(line.arcCenterLocalMm);
            }
        }
    }

    // 1. Circular Bolt-Circle Centerline (LayerRole::Centerline, isCircleOrArc = true)
    ProjectedLine2D pitchCircle;
    pitchCircle.role = ProjectedLine2D::LayerRole::Centerline;
    pitchCircle.isCircleOrArc = true;
    pitchCircle.arcCenterLocalMm = center;
    pitchCircle.arcRadiusModelMm = radiusPaperMm / safeScale;
    pitchCircle.startAngleRad = 0.0;
    pitchCircle.endAngleRad = 2.0 * kPi;
    constexpr int kBoltCircleSegs = 72;
    pitchCircle.polylinePaperMm.reserve(kBoltCircleSegs + 1);
    for (int i = 0; i <= kBoltCircleSegs; ++i) {
        const double ang = (2.0 * kPi * static_cast<double>(i)) / static_cast<double>(kBoltCircleSegs);
        pitchCircle.polylinePaperMm.emplace_back(
            center.x + radiusPaperMm * std::cos(ang),
            center.y + radiusPaperMm * std::sin(ang));
    }
    targetView->lines.push_back(std::move(pitchCircle));

    // 2. Radial Cross Ticks at each hole center
    const double tickHalf = std::clamp(radiusPaperMm * 0.15, 2.5, 6.0);
    for (const Vec2& hc : allTickCenters) {
        const Vec2 rVec = hc - center;
        if (rVec.lengthSq() < 1e-6) {
            continue;
        }
        const Vec2 rDir = rVec.normalized();
        ProjectedLine2D radialTick;
        radialTick.role = ProjectedLine2D::LayerRole::Centerline;
        radialTick.polylinePaperMm = {hc - rDir * tickHalf, hc + rDir * tickHalf};
        targetView->lines.push_back(std::move(radialTick));
    }

    // 3. Center Crosshair at Bolt-Circle Origin
    const double originCrossHalf = std::clamp(radiusPaperMm * 0.12, 2.2, 4.5);
    ProjectedLine2D cxH;
    cxH.role = ProjectedLine2D::LayerRole::Centerline;
    cxH.polylinePaperMm = {{center.x - originCrossHalf, center.y}, {center.x + originCrossHalf, center.y}};
    targetView->lines.push_back(std::move(cxH));

    ProjectedLine2D cxV;
    cxV.role = ProjectedLine2D::LayerRole::Centerline;
    cxV.polylinePaperMm = {{center.x, center.y - originCrossHalf}, {center.x, center.y + originCrossHalf}};
    targetView->lines.push_back(std::move(cxV));

    updateViewLocalBounds(*targetView);
}

// ============================================================================
// Vector Exporters: DXF, Laser-DXF, SVG, PDF
// ============================================================================

ErrorCode DraftingEngine::exportSheetToDxf(
    const DrawingSheet& sheet,
    const std::string& filePath,
    std::string* errorOut) {
    std::ofstream out(filePath, std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        if (errorOut) *errorOut = "Cannot open DXF output file: " + filePath;
        return ErrorCode::IoError;
    }

    out << std::fixed << std::setprecision(4);
    const Vec2 paper = sheet.paperDimensionsMm();
    const double W = paper.x;
    const double H = paper.y;

    auto writeLine = [&](const char* layer, double x1, double y1, double x2, double y2) {
        out << "0\nLINE\n8\n" << layer
            << "\n10\n" << x1 << "\n20\n" << y1 << "\n30\n0.0"
            << "\n11\n" << x2 << "\n21\n" << y2 << "\n31\n0.0\n";
    };
    auto writeRect = [&](const char* layer, double x, double y, double w, double h) {
        writeLine(layer, x, y, x + w, y);
        writeLine(layer, x + w, y, x + w, y + h);
        writeLine(layer, x + w, y + h, x, y + h);
        writeLine(layer, x, y + h, x, y);
    };
    auto writeCircle = [&](const char* layer, double cx, double cy, double r) {
        out << "0\nCIRCLE\n8\n" << layer
            << "\n10\n" << cx << "\n20\n" << cy << "\n30\n0.0\n40\n" << r << "\n";
    };
    auto writeText = [&](const char* layer, double x, double y, double height, const std::string& txt) {
        if (txt.empty()) return;
        out << "0\nTEXT\n8\n" << layer
            << "\n10\n" << x << "\n20\n" << y << "\n30\n0.0"
            << "\n40\n" << height << "\n1\n" << sanitizeDxfText(txt) << "\n";
    };
    auto writePolyline = [&](const char* layer, const std::vector<Vec2>& pts, const Vec2& offset) {
        if (pts.size() < 2) return;
        if (pts.size() == 2) {
            writeLine(layer, offset.x + pts[0].x, offset.y + pts[0].y, offset.x + pts[1].x, offset.y + pts[1].y);
            return;
        }
        out << "0\nLWPOLYLINE\n8\n" << layer
            << "\n90\n" << pts.size() << "\n70\n0\n";
        for (const Vec2& p : pts) {
            out << "10\n" << (offset.x + p.x) << "\n20\n" << (offset.y + p.y) << "\n";
        }
    };

    // HEADER
    out << "0\nSECTION\n2\nHEADER\n"
        << "9\n$ACADVER\n1\nAC1015\n"
        << "9\n$INSUNITS\n70\n4\n"
        << "9\n$MEASUREMENT\n70\n1\n"
        << "9\n$EXTMIN\n10\n0.0\n20\n0.0\n30\n0.0\n"
        << "9\n$EXTMAX\n10\n" << W << "\n20\n" << H << "\n30\n0.0\n"
        << "0\nENDSEC\n";

    // TABLES (LTYPE + LAYER)
    out << "0\nSECTION\n2\nTABLES\n"
        << "0\nTABLE\n2\nLTYPE\n70\n3\n"
        << "0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\n"
        << "0\nLTYPE\n2\nDASHED\n70\n0\n3\nDashed __ __ __\n72\n65\n73\n2\n40\n4.5\n49\n3.0\n49\n-1.5\n"
        << "0\nLTYPE\n2\nCENTER\n70\n0\n3\nCenter ____ _ ____\n72\n65\n73\n4\n40\n10.0\n49\n6.0\n49\n-1.5\n49\n1.0\n49\n-1.5\n"
        << "0\nENDTAB\n";

    struct LayerDef {
        const char* name;
        int color;
        const char* ltype;
        int lineweight; // 100ths of mm (50 = 0.50 mm)
    };
    const std::array<LayerDef, 8> layers = {{
        {"BORDER", 7, "CONTINUOUS", 50},
        {"VISIBLE", 7, "CONTINUOUS", 50},
        {"HIDDEN", 3, "DASHED", 25},
        {"CENTERLINE", 1, "CENTER", 18},
        {"HATCH", 8, "CONTINUOUS", 18},
        {"DIMENSIONS", 4, "CONTINUOUS", 25},
        {"TEXT", 7, "CONTINUOUS", 25},
        {"BEND", 6, "CENTER", 25},
    }};

    out << "0\nTABLE\n2\nLAYER\n70\n" << layers.size() << "\n";
    for (const auto& ly : layers) {
        out << "0\nLAYER\n2\n" << ly.name
            << "\n70\n0\n62\n" << ly.color
            << "\n6\n" << ly.ltype
            << "\n370\n" << ly.lineweight << "\n";
    }
    out << "0\nENDTAB\n0\nENDSEC\n";

    // ENTITIES
    out << "0\nSECTION\n2\nENTITIES\n";

    // Sheet border & GB Title Block
    const double marginLeft = 25.0;
    const double marginOuter = (W > 450.0) ? 10.0 : 5.0;
    const double innerX0 = marginLeft;
    const double innerY0 = marginOuter;
    const double innerW = W - marginLeft - marginOuter;
    const double innerH = H - 2.0 * marginOuter;

    writeRect("BORDER", 0.0, 0.0, W, H);
    writeRect("BORDER", innerX0, innerY0, innerW, innerH);

    const double tbW = std::min(180.0, innerW - 10.0);
    const double tbH = 56.0;
    const double tbX = innerX0 + innerW - tbW;
    const double tbY = innerY0;
    const double leftSplit = tbX + tbW * 0.48;
    writeRect("BORDER", tbX, tbY, tbW, tbH);
    writeLine("BORDER", leftSplit, tbY, leftSplit, tbY + tbH);
    writeLine("BORDER", leftSplit, tbY + 16.0, tbX + tbW, tbY + 16.0);
    writeLine("BORDER", leftSplit, tbY + 34.0, tbX + tbW, tbY + 34.0);
    writeLine("BORDER", leftSplit, tbY + 45.0, tbX + tbW, tbY + 45.0);

    writeText("TEXT", leftSplit + 4.0, tbY + 48.5, 3.5, sheet.titleBlock.companyName);
    writeText("TEXT", leftSplit + 4.0, tbY + 23.0, 4.5, sheet.titleBlock.drawingTitle);
    writeText("TEXT", leftSplit + 4.0, tbY + 6.0, 3.8, sheet.titleBlock.drawingNumber);
    writeText("TEXT", leftSplit + 3.0, tbY + 36.0, 2.8, sheet.titleBlock.materialText + " | " + sheet.titleBlock.massText + " | " + sheet.titleBlock.scaleText);
    writeText("TEXT", tbX + 3.0, tbY + 22.5, 2.6, "设计: " + sheet.titleBlock.designer + "  " + sheet.titleBlock.dateText);
    writeText("TEXT", tbX + 3.0, tbY + 15.5, 2.6, "审核: " + sheet.titleBlock.checker);

    // BOM Table
    double bomTopY = tbY + tbH;
    if (!sheet.bomRows.empty()) {
        const double rowH = 7.0;
        const double hdrH = 8.0;
        const int nRows = static_cast<int>(sheet.bomRows.size());
        const double totalBomH = hdrH + nRows * rowH;
        bomTopY = tbY + tbH + totalBomH;
        writeRect("BORDER", tbX, tbY + tbH, tbW, totalBomH);
        writeLine("BORDER", tbX, bomTopY - hdrH, tbX + tbW, bomTopY - hdrH);
        writeText("TEXT", tbX + 3.0, bomTopY - hdrH + 2.5, 2.6, "序号 | 代号 | 名称 | 数量 | 材料 | 单重 | 总重");
        for (int r = 0; r < nRows; ++r) {
            const double ry = tbY + tbH + r * rowH;
            if (r > 0) writeLine("BORDER", tbX, ry, tbX + tbW, ry);
            const BomRow& row = sheet.bomRows[static_cast<std::size_t>(r)];
            std::ostringstream bTxt;
            bTxt << row.itemNumber << " | " << row.partNumber << " | " << row.partName << " | "
                 << row.quantity << " | " << row.materialName << " | "
                 << std::fixed << std::setprecision(2) << row.unitMassKg << " | " << row.totalMassKg;
            writeText("TEXT", tbX + 3.0, ry + 2.0, 2.5, bTxt.str());
        }
    }

    // Technical Requirements
    for (std::size_t i = 0; i < sheet.titleBlock.technicalRequirements.size(); ++i) {
        writeText(
            "TEXT",
            tbX + 4.0,
            bomTopY + 8.0 + static_cast<double>(sheet.titleBlock.technicalRequirements.size() - i) * 5.5,
            2.6,
            sheet.titleBlock.technicalRequirements[i]);
    }

    // Views
    for (const DraftingView& view : sheet.views) {
        for (const ProjectedLine2D& line : view.lines) {
            const char* layer = "VISIBLE";
            switch (line.role) {
            case ProjectedLine2D::LayerRole::VisibleOuter:
            case ProjectedLine2D::LayerRole::VisibleSmooth: layer = "VISIBLE"; break;
            case ProjectedLine2D::LayerRole::HiddenDashed: layer = "HIDDEN"; break;
            case ProjectedLine2D::LayerRole::Centerline: layer = "CENTERLINE"; break;
            case ProjectedLine2D::LayerRole::SectionHatch: layer = "HATCH"; break;
            case ProjectedLine2D::LayerRole::BendLine: layer = "BEND"; break;
            }
            if (line.isCircleOrArc &&
                std::abs(line.endAngleRad - line.startAngleRad) >= 2.0 * kPi - 1e-2 &&
                line.arcRadiusModelMm * view.scale > 1e-4) {
                writeCircle(
                    layer,
                    view.sheetPositionMm.x + line.arcCenterLocalMm.x,
                    view.sheetPositionMm.y + line.arcCenterLocalMm.y,
                    line.arcRadiusModelMm * view.scale);
            } else {
                writePolyline(layer, line.polylinePaperMm, view.sheetPositionMm);
            }
        }
        for (const auto& [np, ntxt] : view.viewNotes) {
            writeText("TEXT", view.sheetPositionMm.x + np.x, view.sheetPositionMm.y + np.y, 2.5, ntxt);
        }
    }

    // Dimensions
    for (const DraftingDimension2D& dim : sheet.dimensions) {
        const std::string lbl = formatDimensionLabel(dim);
        if (dim.kind == Dimension2DKind::Diameter || dim.kind == Dimension2DKind::Radius ||
            dim.kind == Dimension2DKind::HoleThreadCallout) {
            writeLine("DIMENSIONS", dim.p1SheetMm.x, dim.p1SheetMm.y, dim.textSheetMm.x, dim.textSheetMm.y);
            writeLine("DIMENSIONS", dim.textSheetMm.x, dim.textSheetMm.y, dim.textSheetMm.x + 12.0, dim.textSheetMm.y);
            writeText("TEXT", dim.textSheetMm.x + 1.0, dim.textSheetMm.y + 1.0, 3.0, lbl);
        } else {
            Vec2 mDir = dim.p2SheetMm - dim.p1SheetMm;
            if (dim.kind == Dimension2DKind::Horizontal) mDir = {1.0, 0.0};
            else if (dim.kind == Dimension2DKind::Vertical) mDir = {0.0, 1.0};
            else mDir = mDir.normalized();
            const Vec2 eDir{-mDir.y, mDir.x};
            const double off = (dim.textSheetMm - dim.p1SheetMm).dot(eDir);
            const Vec2 d1 = dim.p1SheetMm + eDir * off;
            const Vec2 d2 = d1 + mDir * (dim.p2SheetMm - dim.p1SheetMm).dot(mDir);
            writeLine("DIMENSIONS", dim.p1SheetMm.x, dim.p1SheetMm.y, d1.x, d1.y);
            writeLine("DIMENSIONS", dim.p2SheetMm.x, dim.p2SheetMm.y, d2.x, d2.y);
            writeLine("DIMENSIONS", d1.x, d1.y, d2.x, d2.y);
            const Vec2 mid = (d1 + d2) * 0.5 + eDir * 1.2;
            std::string fullLbl = lbl;
            if (!dim.upperTol.empty() || !dim.lowerTol.empty()) {
                fullLbl += " (" + dim.upperTol + "/" + dim.lowerTol + ")";
            }
            writeText("TEXT", mid.x - 4.0, mid.y, 3.0, fullLbl);
        }
    }

    // Symbols (GD&T, Roughness, Balloons, Datums)
    for (const DraftingSymbol2D& sym : sheet.symbols) {
        switch (sym.kind) {
        case DraftingSymbolKind::BalloonCallout:
            writeLine("DIMENSIONS", sym.attachSheetMm.x, sym.attachSheetMm.y, sym.elbowSheetMm.x, sym.elbowSheetMm.y);
            writeCircle("DIMENSIONS", sym.elbowSheetMm.x, sym.elbowSheetMm.y, 3.6);
            writeText("TEXT", sym.elbowSheetMm.x - 1.2, sym.elbowSheetMm.y - 1.4, 3.0, std::to_string(sym.balloonNumber));
            break;
        case DraftingSymbolKind::FeatureControlFrame:
            writeLine("DIMENSIONS", sym.attachSheetMm.x, sym.attachSheetMm.y, sym.elbowSheetMm.x, sym.elbowSheetMm.y);
            writeRect("DIMENSIONS", sym.elbowSheetMm.x, sym.elbowSheetMm.y - 3.2, 32.0, 6.4);
            writeText("TEXT", sym.elbowSheetMm.x + 1.2, sym.elbowSheetMm.y - 1.4, 2.8, sym.fcf.formattedSummary());
            break;
        case DraftingSymbolKind::SurfaceRoughness: {
            const Vec2 p = sym.attachSheetMm;
            writeLine("DIMENSIONS", p.x - 2.08, p.y + 3.6, p.x, p.y);
            writeLine("DIMENSIONS", p.x, p.y, p.x + 4.27, p.y + 7.4);
            writeLine("DIMENSIONS", p.x + 4.27, p.y + 7.4, p.x + 13.5, p.y + 7.4);
            if (sym.balloonNumber == 2) {
                writeCircle("DIMENSIONS", p.x, p.y + 2.4, 1.2);
            } else if (sym.balloonNumber != 0) {
                writeLine("DIMENSIONS", p.x - 2.08, p.y + 3.6, p.x + 2.08, p.y + 3.6);
            }
            writeText("TEXT", p.x + 2.5, p.y + 8.0, 2.6, sym.text);
            break;
        }
        case DraftingSymbolKind::DatumTriangle:
        case DraftingSymbolKind::LeaderNote:
        case DraftingSymbolKind::WeldSymbol:
            writeLine("DIMENSIONS", sym.attachSheetMm.x, sym.attachSheetMm.y, sym.elbowSheetMm.x, sym.elbowSheetMm.y);
            writeText("TEXT", sym.elbowSheetMm.x + 1.0, sym.elbowSheetMm.y + 1.0, 2.8, sym.text);
            break;
        }
    }

    out << "0\nENDSEC\n0\nEOF\n";
    out.flush();
    return out.good() ? ErrorCode::Ok : ErrorCode::IoError;
}

ErrorCode DraftingEngine::exportFlatPatternLaserDxf(
    const FlatPatternResult& flat,
    const std::string& filePath,
    std::string* errorOut) {
    std::ofstream out(filePath, std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        if (errorOut) *errorOut = "Cannot open laser DXF file: " + filePath;
        return ErrorCode::IoError;
    }

    out << std::fixed << std::setprecision(5);

    out << "0\nSECTION\n2\nHEADER\n"
        << "9\n$ACADVER\n1\nAC1015\n"
        << "9\n$INSUNITS\n70\n4\n"
        << "9\n$MEASUREMENT\n70\n1\n"
        << "0\nENDSEC\n";

    out << "0\nSECTION\n2\nTABLES\n"
        << "0\nTABLE\n2\nLTYPE\n70\n2\n"
        << "0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid\n72\n65\n73\n0\n40\n0.0\n"
        << "0\nLTYPE\n2\nCENTER\n70\n0\n3\nCenter\n72\n65\n73\n4\n40\n10.0\n49\n6.0\n49\n-1.5\n49\n1.0\n49\n-1.5\n"
        << "0\nENDTAB\n"
        << "0\nTABLE\n2\nLAYER\n70\n3\n"
        << "0\nLAYER\n2\nOUTER_CUT\n70\n0\n62\n7\n6\nCONTINUOUS\n370\n35\n"
        << "0\nLAYER\n2\nBEND_LINES\n70\n0\n62\n1\n6\nCENTER\n370\n18\n"
        << "0\nLAYER\n2\nBEND_NOTES\n70\n0\n62\n5\n6\nCONTINUOUS\n370\n18\n"
        << "0\nENDTAB\n0\nENDSEC\n";

    out << "0\nSECTION\n2\nENTITIES\n";

    // Exact 1:1 unscaled model-millimeter cut contours
    for (const auto& loop : flat.outerAndCutoutPolylinesMm) {
        if (loop.size() < 2) {
            continue;
        }
        const bool alreadyClosed = (loop.front() - loop.back()).lengthSq() < 1e-8;
        const std::size_t vCount = alreadyClosed ? (loop.size() - 1) : loop.size();
        if (vCount < 2) {
            continue;
        }
        out << "0\nLWPOLYLINE\n8\nOUTER_CUT\n90\n" << vCount << "\n70\n1\n";
        for (std::size_t i = 0; i < vCount; ++i) {
            out << "10\n" << loop[i].x << "\n20\n" << loop[i].y << "\n";
        }
    }

    for (const FlatPatternBendLine& bend : flat.bendLines) {
        out << "0\nLINE\n8\nBEND_LINES"
            << "\n10\n" << bend.startMm.x << "\n20\n" << bend.startMm.y << "\n30\n0.0"
            << "\n11\n" << bend.endMm.x << "\n21\n" << bend.endMm.y << "\n31\n0.0\n";
        if (!bend.callout.empty()) {
            const Vec2 mid = (bend.startMm + bend.endMm) * 0.5;
            out << "0\nTEXT\n8\nBEND_NOTES"
                << "\n10\n" << mid.x << "\n20\n" << (mid.y + 1.5) << "\n30\n0.0"
                << "\n40\n2.5\n1\n" << sanitizeDxfText(bend.callout) << "\n";
        }
    }

    out << "0\nENDSEC\n0\nEOF\n";
    out.flush();
    return out.good() ? ErrorCode::Ok : ErrorCode::IoError;
}

ErrorCode DraftingEngine::exportSheetToSvg(
    const DrawingSheet& sheet,
    const std::string& filePath,
    std::string* errorOut) {
    std::ofstream out(filePath, std::ios::out | std::ios::trunc);
    if (!out.is_open()) {
        if (errorOut) *errorOut = "Cannot open SVG output file: " + filePath;
        return ErrorCode::IoError;
    }

    out << std::fixed << std::setprecision(3);
    const Vec2 paper = sheet.paperDimensionsMm();
    const double W = paper.x;
    const double H = paper.y;
    auto sy = [H](double yPaperMm) noexcept { return H - yPaperMm; };

    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << W << "mm\" height=\"" << H
        << "mm\" viewBox=\"0 0 " << W << " " << H << "\">\n"
        << "  <rect x=\"0\" y=\"0\" width=\"" << W << "\" height=\"" << H << "\" fill=\"#FFFFFF\" stroke=\"#CCCCCC\" stroke-width=\"0.2\"/>\n";

    // GB/T 14689 Border
    const double marginLeft = 25.0;
    const double marginOuter = (W > 450.0) ? 10.0 : 5.0;
    const double innerX0 = marginLeft;
    const double innerY0 = marginOuter;
    const double innerW = W - marginLeft - marginOuter;
    const double innerH = H - 2.0 * marginOuter;

    out << "  <rect x=\"" << innerX0 << "\" y=\"" << sy(innerY0 + innerH)
        << "\" width=\"" << innerW << "\" height=\"" << innerH
        << "\" fill=\"none\" stroke=\"#0A0C0E\" stroke-width=\"0.60\"/>\n";

    // GB Title Block
    const double tbW = std::min(180.0, innerW - 10.0);
    const double tbH = 56.0;
    const double tbX = innerX0 + innerW - tbW;
    const double tbY = innerY0;
    const double leftSplit = tbX + tbW * 0.48;

    out << "  <g id=\"title-block\" font-family=\"Microsoft YaHei, sans-serif\" fill=\"#11151A\">\n"
        << "    <rect x=\"" << tbX << "\" y=\"" << sy(tbY + tbH) << "\" width=\"" << tbW << "\" height=\"" << tbH
        << "\" fill=\"#FFFFFF\" stroke=\"#0A0C0E\" stroke-width=\"0.50\"/>\n"
        << "    <line x1=\"" << leftSplit << "\" y1=\"" << sy(tbY) << "\" x2=\"" << leftSplit << "\" y2=\"" << sy(tbY + tbH)
        << "\" stroke=\"#1A1E24\" stroke-width=\"0.25\"/>\n"
        << "    <line x1=\"" << leftSplit << "\" y1=\"" << sy(tbY + 16.0) << "\" x2=\"" << (tbX + tbW) << "\" y2=\"" << sy(tbY + 16.0)
        << "\" stroke=\"#1A1E24\" stroke-width=\"0.25\"/>\n"
        << "    <line x1=\"" << leftSplit << "\" y1=\"" << sy(tbY + 34.0) << "\" x2=\"" << (tbX + tbW) << "\" y2=\"" << sy(tbY + 34.0)
        << "\" stroke=\"#1A1E24\" stroke-width=\"0.25\"/>\n"
        << "    <line x1=\"" << leftSplit << "\" y1=\"" << sy(tbY + 45.0) << "\" x2=\"" << (tbX + tbW) << "\" y2=\"" << sy(tbY + 45.0)
        << "\" stroke=\"#1A1E24\" stroke-width=\"0.25\"/>\n"
        << "    <text x=\"" << (leftSplit + 0.5 * (tbX + tbW - leftSplit)) << "\" y=\"" << sy(tbY + 49.0)
        << "\" font-size=\"3.6\" font-weight=\"bold\" text-anchor=\"middle\">" << xmlEscape(sheet.titleBlock.companyName) << "</text>\n"
        << "    <text x=\"" << (leftSplit + 0.5 * (tbX + tbW - leftSplit)) << "\" y=\"" << sy(tbY + 23.0)
        << "\" font-size=\"4.8\" font-weight=\"bold\" text-anchor=\"middle\">" << xmlEscape(sheet.titleBlock.drawingTitle) << "</text>\n"
        << "    <text x=\"" << (leftSplit + 0.5 * (tbX + tbW - leftSplit)) << "\" y=\"" << sy(tbY + 6.5)
        << "\" font-size=\"4.0\" font-weight=\"bold\" text-anchor=\"middle\">" << xmlEscape(sheet.titleBlock.drawingNumber) << "</text>\n"
        << "    <text x=\"" << (leftSplit + 4.0) << "\" y=\"" << sy(tbY + 38.0) << "\" font-size=\"2.8\">"
        << xmlEscape(sheet.titleBlock.materialText + "  |  " + sheet.titleBlock.massText + "  |  比例 " + sheet.titleBlock.scaleText) << "</text>\n"
        << "    <text x=\"" << (tbX + 4.0) << "\" y=\"" << sy(tbY + 23.0) << "\" font-size=\"2.7\">"
        << xmlEscape("设计: " + sheet.titleBlock.designer + "   日期: " + sheet.titleBlock.dateText) << "</text>\n"
        << "    <text x=\"" << (tbX + 4.0) << "\" y=\"" << sy(tbY + 15.0) << "\" font-size=\"2.7\">"
        << xmlEscape("审核: " + sheet.titleBlock.checker) << "</text>\n"
        << "  </g>\n";

    // BOM Table
    if (!sheet.bomRows.empty()) {
        const double rowH = 7.0;
        const double hdrH = 8.0;
        const int nRows = static_cast<int>(sheet.bomRows.size());
        const double totalBomH = hdrH + nRows * rowH;
        const double bomTopY = tbY + tbH + totalBomH;
        out << "  <g id=\"bom-table\" font-family=\"Microsoft YaHei, sans-serif\" font-size=\"2.6\" fill=\"#11151A\">\n"
            << "    <rect x=\"" << tbX << "\" y=\"" << sy(bomTopY) << "\" width=\"" << tbW << "\" height=\"" << totalBomH
            << "\" fill=\"#FFFFFF\" stroke=\"#0A0C0E\" stroke-width=\"0.35\"/>\n"
            << "    <line x1=\"" << tbX << "\" y1=\"" << sy(bomTopY - hdrH) << "\" x2=\"" << (tbX + tbW) << "\" y2=\"" << sy(bomTopY - hdrH)
            << "\" stroke=\"#1A1E24\" stroke-width=\"0.25\"/>\n"
            << "    <text x=\"" << (tbX + 4.0) << "\" y=\"" << sy(bomTopY - hdrH + 2.5) << "\" font-weight=\"bold\">序号 | 代号 | 名称 | 数量 | 材料 | 单重(kg) | 总重(kg)</text>\n";
        for (int r = 0; r < nRows; ++r) {
            const double ry = tbY + tbH + r * rowH;
            if (r > 0) {
                out << "    <line x1=\"" << tbX << "\" y1=\"" << sy(ry) << "\" x2=\"" << (tbX + tbW) << "\" y2=\"" << sy(ry)
                    << "\" stroke=\"#1A1E24\" stroke-width=\"0.20\"/>\n";
            }
            const BomRow& row = sheet.bomRows[static_cast<std::size_t>(r)];
            std::ostringstream rs;
            rs << row.itemNumber << "  |  " << row.partNumber << "  |  " << row.partName << "  |  "
               << row.quantity << "  |  " << row.materialName << "  |  "
               << std::fixed << std::setprecision(2) << row.unitMassKg << "  |  " << row.totalMassKg;
            out << "    <text x=\"" << (tbX + 4.0) << "\" y=\"" << sy(ry + 2.2) << "\">" << xmlEscape(rs.str()) << "</text>\n";
        }
        out << "  </g>\n";
    }

    // Views
    out << "  <g id=\"views\" fill=\"none\" stroke-linecap=\"round\" stroke-linejoin=\"round\">\n";
    for (const DraftingView& view : sheet.views) {
        for (const ProjectedLine2D& line : view.lines) {
            if (line.polylinePaperMm.size() < 2) continue;
            const char* stroke = "#080A0C";
            double sw = 0.50;
            const char* dash = "";
            switch (line.role) {
            case ProjectedLine2D::LayerRole::VisibleOuter:
                stroke = "#080A0C"; sw = 0.50; break;
            case ProjectedLine2D::LayerRole::VisibleSmooth:
                stroke = "#1E2226"; sw = 0.25; break;
            case ProjectedLine2D::LayerRole::HiddenDashed:
                stroke = "#324452"; sw = 0.25; dash = " stroke-dasharray=\"3.0,1.5\""; break;
            case ProjectedLine2D::LayerRole::Centerline:
                stroke = "#B81D24"; sw = 0.18; dash = " stroke-dasharray=\"6.0,1.4,1.0,1.4\""; break;
            case ProjectedLine2D::LayerRole::SectionHatch:
                stroke = "#2B3036"; sw = 0.18; break;
            case ProjectedLine2D::LayerRole::BendLine:
                stroke = "#7B2CBF"; sw = 0.22; dash = " stroke-dasharray=\"4.0,1.2,1.0,1.2,1.0,1.2\""; break;
            }
            if (line.isCircleOrArc &&
                std::abs(line.endAngleRad - line.startAngleRad) >= 2.0 * kPi - 1e-2 &&
                line.arcRadiusModelMm * view.scale > 1e-4) {
                out << "    <circle cx=\"" << (view.sheetPositionMm.x + line.arcCenterLocalMm.x)
                    << "\" cy=\"" << sy(view.sheetPositionMm.y + line.arcCenterLocalMm.y)
                    << "\" r=\"" << (line.arcRadiusModelMm * view.scale)
                    << "\" stroke=\"" << stroke << "\" stroke-width=\"" << sw << "\"" << dash << "/>\n";
            } else if (line.polylinePaperMm.size() == 2) {
                out << "    <line x1=\"" << (view.sheetPositionMm.x + line.polylinePaperMm[0].x)
                    << "\" y1=\"" << sy(view.sheetPositionMm.y + line.polylinePaperMm[0].y)
                    << "\" x2=\"" << (view.sheetPositionMm.x + line.polylinePaperMm[1].x)
                    << "\" y2=\"" << sy(view.sheetPositionMm.y + line.polylinePaperMm[1].y)
                    << "\" stroke=\"" << stroke << "\" stroke-width=\"" << sw << "\"" << dash << "/>\n";
            } else {
                out << "    <polyline points=\"";
                for (std::size_t i = 0; i < line.polylinePaperMm.size(); ++i) {
                    if (i > 0) out << ' ';
                    out << (view.sheetPositionMm.x + line.polylinePaperMm[i].x) << ','
                        << sy(view.sheetPositionMm.y + line.polylinePaperMm[i].y);
                }
                out << "\" stroke=\"" << stroke << "\" stroke-width=\"" << sw << "\"" << dash << "/>\n";
            }
        }
        for (const auto& [np, ntxt] : view.viewNotes) {
            out << "    <text x=\"" << (view.sheetPositionMm.x + np.x)
                << "\" y=\"" << sy(view.sheetPositionMm.y + np.y)
                << "\" font-family=\"Microsoft YaHei, sans-serif\" font-size=\"2.6\" fill=\"#151A20\" stroke=\"none\" text-anchor=\"middle\">"
                << xmlEscape(ntxt) << "</text>\n";
        }
    }
    out << "  </g>\n";

    // Dimensions & Symbols
    out << "  <g id=\"annotations\" font-family=\"Microsoft YaHei, sans-serif\" fill=\"#0D1117\">\n";
    for (const DraftingDimension2D& dim : sheet.dimensions) {
        const std::string lbl = formatDimensionLabel(dim);
        if (dim.kind == Dimension2DKind::Diameter || dim.kind == Dimension2DKind::Radius ||
            dim.kind == Dimension2DKind::HoleThreadCallout) {
            out << "    <line x1=\"" << dim.p1SheetMm.x << "\" y1=\"" << sy(dim.p1SheetMm.y)
                << "\" x2=\"" << dim.textSheetMm.x << "\" y2=\"" << sy(dim.textSheetMm.y)
                << "\" stroke=\"#0D1117\" stroke-width=\"0.25\"/>\n"
                << "    <text x=\"" << (dim.textSheetMm.x + 2.0) << "\" y=\"" << sy(dim.textSheetMm.y + 1.0)
                << "\" font-size=\"3.2\">" << xmlEscape(lbl) << "</text>\n";
        } else {
            Vec2 mDir = dim.p2SheetMm - dim.p1SheetMm;
            if (dim.kind == Dimension2DKind::Horizontal) mDir = {1.0, 0.0};
            else if (dim.kind == Dimension2DKind::Vertical) mDir = {0.0, 1.0};
            else mDir = mDir.normalized();
            const Vec2 eDir{-mDir.y, mDir.x};
            const double off = (dim.textSheetMm - dim.p1SheetMm).dot(eDir);
            const Vec2 d1 = dim.p1SheetMm + eDir * off;
            const Vec2 d2 = d1 + mDir * (dim.p2SheetMm - dim.p1SheetMm).dot(mDir);
            const Vec2 mid = (d1 + d2) * 0.5 + eDir * 1.5;
            out << "    <line x1=\"" << dim.p1SheetMm.x << "\" y1=\"" << sy(dim.p1SheetMm.y)
                << "\" x2=\"" << d1.x << "\" y2=\"" << sy(d1.y) << "\" stroke=\"#0D1117\" stroke-width=\"0.22\"/>\n"
                << "    <line x1=\"" << dim.p2SheetMm.x << "\" y1=\"" << sy(dim.p2SheetMm.y)
                << "\" x2=\"" << d2.x << "\" y2=\"" << sy(d2.y) << "\" stroke=\"#0D1117\" stroke-width=\"0.22\"/>\n"
                << "    <line x1=\"" << d1.x << "\" y1=\"" << sy(d1.y)
                << "\" x2=\"" << d2.x << "\" y2=\"" << sy(d2.y) << "\" stroke=\"#0D1117\" stroke-width=\"0.25\"/>\n"
                << "    <text x=\"" << mid.x << "\" y=\"" << sy(mid.y)
                << "\" font-size=\"3.2\" text-anchor=\"middle\">" << xmlEscape(lbl) << "</text>\n";
        }
    }

    for (const DraftingSymbol2D& sym : sheet.symbols) {
        if (sym.kind == DraftingSymbolKind::BalloonCallout) {
            out << "    <line x1=\"" << sym.attachSheetMm.x << "\" y1=\"" << sy(sym.attachSheetMm.y)
                << "\" x2=\"" << sym.elbowSheetMm.x << "\" y2=\"" << sy(sym.elbowSheetMm.y)
                << "\" stroke=\"#0D1117\" stroke-width=\"0.25\"/>\n"
                << "    <circle cx=\"" << sym.elbowSheetMm.x << "\" cy=\"" << sy(sym.elbowSheetMm.y)
                << "\" r=\"3.6\" fill=\"#FFFFFF\" stroke=\"#0D1117\" stroke-width=\"0.30\"/>\n"
                << "    <text x=\"" << sym.elbowSheetMm.x << "\" y=\"" << (sy(sym.elbowSheetMm.y) + 1.1)
                << "\" font-size=\"3.1\" font-weight=\"bold\" text-anchor=\"middle\">" << sym.balloonNumber << "</text>\n";
        } else if (sym.kind == DraftingSymbolKind::FeatureControlFrame) {
            out << "    <line x1=\"" << sym.attachSheetMm.x << "\" y1=\"" << sy(sym.attachSheetMm.y)
                << "\" x2=\"" << sym.elbowSheetMm.x << "\" y2=\"" << sy(sym.elbowSheetMm.y)
                << "\" stroke=\"#0D1117\" stroke-width=\"0.25\"/>\n"
                << "    <rect x=\"" << sym.elbowSheetMm.x << "\" y=\"" << sy(sym.elbowSheetMm.y + 3.2)
                << "\" width=\"34\" height=\"6.4\" fill=\"#FFFFFF\" stroke=\"#0D1117\" stroke-width=\"0.28\"/>\n"
                << "    <text x=\"" << (sym.elbowSheetMm.x + 17.0) << "\" y=\"" << (sy(sym.elbowSheetMm.y) + 1.0)
                << "\" font-size=\"2.9\" text-anchor=\"middle\">" << xmlEscape(sym.fcf.formattedSummary()) << "</text>\n";
        } else {
            out << "    <line x1=\"" << sym.attachSheetMm.x << "\" y1=\"" << sy(sym.attachSheetMm.y)
                << "\" x2=\"" << sym.elbowSheetMm.x << "\" y2=\"" << sy(sym.elbowSheetMm.y)
                << "\" stroke=\"#0D1117\" stroke-width=\"0.25\"/>\n"
                << "    <text x=\"" << (sym.elbowSheetMm.x + 1.5) << "\" y=\"" << sy(sym.elbowSheetMm.y)
                << "\" font-size=\"2.8\">" << xmlEscape(sym.text) << "</text>\n";
        }
    }
    out << "  </g>\n</svg>\n";
    out.flush();
    return out.good() ? ErrorCode::Ok : ErrorCode::IoError;
}

ErrorCode DraftingEngine::exportSheetToPdf(
    const DrawingSheet& sheet,
    const std::string& filePath,
    std::string* errorOut) {
    QPdfWriter pdfWriter(QString::fromUtf8(filePath.c_str()));
    pdfWriter.setResolution(600);
    pdfWriter.setTitle(QString::fromUtf8(sheet.titleBlock.drawingTitle.c_str()));
    pdfWriter.setCreator(QStringLiteral("UG NX Studio Engineering Drafting Engine"));

    QPageSize::PageSizeId pageId = QPageSize::A3;
    QPageLayout::Orientation orient = QPageLayout::Landscape;
    switch (sheet.size) {
    case DrawingSheetSize::A4_Landscape:
        pageId = QPageSize::A4; orient = QPageLayout::Landscape; break;
    case DrawingSheetSize::A4_Portrait:
        pageId = QPageSize::A4; orient = QPageLayout::Portrait; break;
    case DrawingSheetSize::A3_Landscape:
        pageId = QPageSize::A3; orient = QPageLayout::Landscape; break;
    case DrawingSheetSize::A2_Landscape:
        pageId = QPageSize::A2; orient = QPageLayout::Landscape; break;
    case DrawingSheetSize::A1_Landscape:
        pageId = QPageSize::A1; orient = QPageLayout::Landscape; break;
    case DrawingSheetSize::A0_Landscape:
        pageId = QPageSize::A0; orient = QPageLayout::Landscape; break;
    }

    QPageLayout layout(QPageSize(pageId), orient, QMarginsF(0.0, 0.0, 0.0, 0.0), QPageLayout::Millimeter);
    layout.setMode(QPageLayout::FullPageMode);
    pdfWriter.setPageLayout(layout);

    QPainter painter;
    if (!painter.begin(&pdfWriter)) {
        if (errorOut) *errorOut = "Failed to initialize QPdfWriter for: " + filePath;
        return ErrorCode::IoError;
    }

    const QRectF pageRectPx(0.0, 0.0, static_cast<double>(pdfWriter.width()), static_cast<double>(pdfWriter.height()));
    renderDrawingSheetToQPainter(painter, sheet, pageRectPx);
    painter.end();

    const QFileInfo fi(QString::fromUtf8(filePath.c_str()));
    if (!fi.exists() || fi.size() <= 0) {
        if (errorOut) *errorOut = "PDF output file was empty: " + filePath;
        return ErrorCode::IoError;
    }
    return ErrorCode::Ok;
}

} // namespace ugnx
