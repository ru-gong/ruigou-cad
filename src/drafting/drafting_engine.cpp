#include "ugnx/core/brand_identity.h"
#include "ugnx/drafting/drawing_sheet.h"
#include "ugnx/drafting/pmi_gdt.h"

#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/core/standards_db.h"

#include <nlohmann/json.hpp>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAlgoAPI_Section.hxx>
#include <BRepAlgoAPI_Splitter.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <BRepGProp.hxx>
#include <BRepLib.hxx>
#include <GCPnts_QuasiUniformDeflection.hxx>
#include <GCPnts_UniformDeflection.hxx>
#include <GProp_GProps.hxx>
#include <GeomAbs_CurveType.hxx>
#include <HLRAlgo_Projector.hxx>
#include <HLRBRep_Algo.hxx>
#include <HLRBRep_Data.hxx>
#include <HLRAlgo_EdgeIterator.hxx>
#include <BRepBndLib.hxx>
#include <Bnd_Box.hxx>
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
#include <QDate>
#include <QUuid>
#include <QFont>
#include <QFontMetricsF>
#include <QMarginsF>
#include <QPageLayout>
#include <QPageSize>
#include <QPainter>
#include <QPainterPath>
#include <QPdfWriter>
#include <QSaveFile>
#include <QPen>
#include <QPolygonF>
#include <QRectF>
#include <QString>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <locale>
#include <unordered_set>
#include <iomanip>
#include <map>
#include <optional>
#include <sstream>
#include <span>
#include <tuple>
#include <utility>
#include <unordered_map>

namespace ugnx {

static void to_json(nlohmann::json& j, const Vec2& p) { j = {p.x, p.y}; }
static void from_json(const nlohmann::json& j, Vec2& p) {
    p = {j.at(0).get<double>(), j.at(1).get<double>()};
}
static void to_json(nlohmann::json& j, const Vec3& p) { j = {p.x, p.y, p.z}; }
static void from_json(const nlohmann::json& j, Vec3& p) {
    p = {j.at(0).get<double>(), j.at(1).get<double>(), j.at(2).get<double>()};
}

NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(CoordinateSystem, origin, xAxis, yAxis, zAxis)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(BoundingBox3D, minPt, maxPt)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(TitleBlockInfo, companyName, drawingTitle, drawingNumber,
    materialText, massText, scaleText, designer, checker, dateText, technicalRequirements)
static void to_json(nlohmann::json& j, const ProjectedLine2D& p) {
    j = {{"role",p.role}, {"polylinePaperMm",p.polylinePaperMm}, {"isCircleOrArc",p.isCircleOrArc},
         {"arcCenterLocalMm",p.arcCenterLocalMm}, {"arcRadiusModelMm",p.arcRadiusModelMm},
         {"startAngleRad",p.startAngleRad}, {"endAngleRad",p.endAngleRad},
         {"sourceBodyTag",p.sourceBodyTag}, {"sourceCompTag",p.sourceCompTag},
         {"sourceEdgeIndex",p.sourceEdgeIndex}, {"trueEdgeLengthMm",p.trueEdgeLengthMm}};
    if (p.unbrokenModelEndpoints) j["unbrokenModelEndpoints"] = *p.unbrokenModelEndpoints;
}
static void from_json(const nlohmann::json& j, ProjectedLine2D& p) {
    j.at("role").get_to(p.role);
    j.at("polylinePaperMm").get_to(p.polylinePaperMm);
    j.at("isCircleOrArc").get_to(p.isCircleOrArc);
    j.at("arcCenterLocalMm").get_to(p.arcCenterLocalMm);
    j.at("arcRadiusModelMm").get_to(p.arcRadiusModelMm);
    j.at("startAngleRad").get_to(p.startAngleRad);
    j.at("endAngleRad").get_to(p.endAngleRad);
    if (j.contains("unbrokenModelEndpoints")) p.unbrokenModelEndpoints = j.at("unbrokenModelEndpoints").get<std::pair<Vec2,Vec2>>();
    else p.unbrokenModelEndpoints.reset();
    p.sourceBodyTag = j.value("sourceBodyTag", kNullTag);
    p.sourceCompTag = j.value("sourceCompTag", kNullTag);
    p.sourceEdgeIndex = j.value("sourceEdgeIndex", 0);
    p.trueEdgeLengthMm = j.value("trueEdgeLengthMm", 0.0);
}
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(DraftingView, viewId, name, orientation, parentViewId,
    sheetPositionMm, scale, showHiddenLines, showSmoothEdges, showAutoCenterlines, sectionLabel,
    sectionPlane, hatchPattern, hatchPitchMm, sectionCutLineSheetMm, detailLabel,
    detailCenterInParentMm, detailCaptureRadiusMm, localBounds2D, lines, viewNotes,
    lockOrthographicAlignment, breakOutCenterLocalMm, breakOutRadiusMm, breakOutDepthMm,
    hasAxisBreak, breakGapStartModelMm, breakGapEndModelMm, breakVisualGapPaperMm, breakAlongY, useMaterialHatch)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(DraftingDimension2D, id, ownerViewId, kind, p1SheetMm,
    p2SheetMm, textSheetMm, modelValue, prefix, fitCode, upperTol, lowerTol, overrideText, angularVertexSheetMm,
    anchorBodyTag, anchorComponentTag, anchorEdgeIndex, anchorFaceIndexA, anchorFaceIndexB,
    trueModelValueMm, hasTrueModelAnchor, isOrphaned)

static void to_json(nlohmann::json& j, const FeatureControlFrame& f) {
    j = {{"characteristic", f.characteristic}, {"diameterZone", f.diameterZone},
         {"toleranceValueMm", f.toleranceValueMm}, {"materialCondition", f.modifier},
         {"primaryDatum", f.primaryDatum}, {"secondaryDatum", f.secondaryDatum},
         {"tertiaryDatum", f.tertiaryDatum}};
}
static void from_json(const nlohmann::json& j, FeatureControlFrame& f) {
    j.at("characteristic").get_to(f.characteristic);
    j.at("diameterZone").get_to(f.diameterZone);
    j.at("toleranceValueMm").get_to(f.toleranceValueMm);
    j.at("materialCondition").get_to(f.modifier);
    j.at("primaryDatum").get_to(f.primaryDatum);
    j.at("secondaryDatum").get_to(f.secondaryDatum);
    j.at("tertiaryDatum").get_to(f.tertiaryDatum);
}

NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(DraftingSymbol2D, id, ownerViewId, kind, attachSheetMm,
    elbowSheetMm, text, balloonNumber, fcf, weldVGroove, balloonPrototypeKey, autoBalloon)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(BomRow, itemNumber, partNumber, partName, materialName,
    quantity, unitMassKg, totalMassKg, prototypeKey, blankSizeMm, unitVolumeMm3, unitAreaMm2, componentTags)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(DrawingSheet, sheetId, sheetName, size, standard,
    titleBlock, views, dimensions, symbols, bomRows, sourceDocumentUuid, sourceDocumentName,
    isAssemblySheet, stageCode, issueDateIso, thirdAngleProjection)

// JSON numbers cannot represent infinity or NaN. Keep their binary64 bits
// (including NaN payloads) when an unevaluated drawing contains such a value.
static void encodeNonFiniteNumbers(nlohmann::json& value) {
    if (value.is_structured()) {
        for (auto& child : value) encodeNonFiniteNumbers(child);
    } else if (value.is_number_float()) {
        const double number = value.get<double>();
        if (!std::isfinite(number)) value = {{"ieee754", std::bit_cast<std::uint64_t>(number)}};
    }
}

std::string DrawingSheet::serializeToJsonString(bool legacy) const {
    nlohmann::json root = *this;
    encodeNonFiniteNumbers(root);
    root["format"] = brand::writeTag(brand::Fmt::DrawingSheet, legacy);
    return root.dump();
}

bool DrawingSheet::deserializeFromJsonString(const std::string& jsonText, std::string* errorOut) {
    try {
        auto root = nlohmann::json::parse(jsonText, [](int, nlohmann::json::parse_event_t event,
                                                             nlohmann::json& value) {
            if (event == nlohmann::json::parse_event_t::object_end && value.size() == 1 && value.contains("ieee754")) {
                value = std::bit_cast<double>(value.at("ieee754").get<std::uint64_t>());
            }
            return true;
        });
        if (!brand::acceptsTag(brand::Fmt::DrawingSheet, root.at("format").get_ref<const std::string&>())) {
            throw std::runtime_error("Unsupported drawing sheet format");
        }
        const nlohmann::json viewDefaults = DraftingView{};
        for (auto& view : root.at("views")) {
            for (const char* key : {"lockOrthographicAlignment", "breakOutCenterLocalMm", "breakOutRadiusMm",
                                    "breakOutDepthMm", "hasAxisBreak", "breakGapStartModelMm", "breakGapEndModelMm",
                                    "breakVisualGapPaperMm", "breakAlongY", "useMaterialHatch"}) {
                if (!view.contains(key)) view[key] = viewDefaults.at(key);
            }
        }
        // Fill only the newly added keys so malformed legacy fields still fail validation.
        auto supplement = [](auto& object, const nlohmann::json& defaults,
                             std::initializer_list<const char*> keys) {
            for (auto key : keys) if (!object.contains(key)) object[key] = defaults.at(key);
        };
        supplement(root, DrawingSheet{}, {"sourceDocumentUuid", "sourceDocumentName", "isAssemblySheet",
                                         "stageCode", "issueDateIso", "thirdAngleProjection"});
        const nlohmann::json dimDefaults = DraftingDimension2D{}, symDefaults = DraftingSymbol2D{}, rowDefaults = BomRow{};
        for (auto& dim : root.at("dimensions"))
            supplement(dim, dimDefaults, {"angularVertexSheetMm", "anchorBodyTag", "anchorComponentTag",
                "anchorEdgeIndex", "anchorFaceIndexA", "anchorFaceIndexB", "trueModelValueMm",
                "hasTrueModelAnchor", "isOrphaned"});
        for (auto& sym : root.at("symbols"))
            supplement(sym, symDefaults, {"weldVGroove", "balloonPrototypeKey", "autoBalloon"});
        for (auto& row : root.at("bomRows"))
            supplement(row, rowDefaults, {"prototypeKey", "blankSizeMm", "unitVolumeMm3", "unitAreaMm2", "componentTags"});
        *this = root.get<DrawingSheet>();
        if (errorOut) errorOut->clear();
        return true;
    } catch (const std::exception& ex) {
        if (errorOut) *errorOut = ex.what();
        return false;
    }
}

namespace {

constexpr double kPi = 3.14159265358979323846;

std::string formatCleanNum(double v, int maxDecimals = 3) {
    std::ostringstream oss;
    oss.imbue(std::locale::classic());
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

} // namespace

namespace drafting_detail {
std::string formatScaleRatio(double scale) {
    if (!std::isfinite(scale) || scale <= 0.0) return "1:1";
    // Prefer the smallest exact denominator, including nonstandard scales like 3:4.
    for (int denominator = 1; denominator <= 1000; ++denominator) {
        const double numerator = std::round(scale * denominator);
        if (numerator >= 1 && std::abs(numerator / denominator - scale) < 1e-9)
            return formatCleanNum(numerator, 0) + ":" + std::to_string(denominator);
    }
    return scale < 1.0 ? "1:" + formatCleanNum(1.0 / scale, 6) : formatCleanNum(scale, 6) + ":1";
}

std::string formatDimensionLabel(const DraftingDimension2D& dim) {
    if (dim.isOrphaned) return "[引用丢失]";
    std::string label = dim.overrideText;
    if (label.empty()) {
        label = dim.prefix;
        if (label.empty() && dim.kind == Dimension2DKind::Diameter) label = "Φ";
        if (label.empty() && dim.kind == Dimension2DKind::Radius) label = "R";
        label += formatDimVal(dim.modelValue);
        if (dim.kind == Dimension2DKind::Angular) label += "°";
    }
    if (!dim.fitCode.empty() && label.find(dim.fitCode) == std::string::npos) label += " " + dim.fitCode;
    const auto& upper = dim.upperTol;
    const auto& lower = dim.lowerTol;
    if (upper.empty() || lower.empty()) {
        if (!upper.empty() || !lower.empty()) label += " " + upper + lower;
    } else {
        bool okU = false, okL = false;
        const double u = QString::fromStdString(upper).toDouble(&okU);
        const double l = QString::fromStdString(lower).toDouble(&okL);
        if (okU && okL && u > 0 && u == -l)
            label += " ±" + (upper.front() == '+' ? upper.substr(1) : upper);
        else
            label += " " + upper + " / " + lower;
    }
    return label;
}

std::string stageText(const DrawingSheet& sheet) {
    if (sheet.stageCode == "S") return "S（样机生产）";
    if (sheet.stageCode == "A") return "A（小批生产）";
    if (sheet.stageCode == "B") return "B（批量生产）";
    return sheet.stageCode;
}

std::string issueDate(const DrawingSheet& sheet) {
    if (!sheet.issueDateIso.empty()) return sheet.issueDateIso;
    if (!sheet.titleBlock.dateText.empty()) return sheet.titleBlock.dateText;
    return QDate::currentDate().toString(Qt::ISODate).toStdString();
}

static void bindDocument(DrawingSheet& sheet, const std::string& name, const std::string& path, bool assembly) {
    // These document types do not expose a persistent UUID. Keep an explicit
    // caller ID, and derive a reproducible fallback for an unbound sheet.
    if (sheet.sourceDocumentUuid.empty() || (!sheet.sourceDocumentName.empty() &&
            (sheet.sourceDocumentName != name || sheet.isAssemblySheet != assembly))) {
        const std::string identity = (assembly ? "assembly:" : "part:") + (path.empty() ? name : path);
        sheet.sourceDocumentUuid = QUuid::createUuidV5(QUuid(), QByteArray::fromStdString(identity))
            .toString(QUuid::WithoutBraces).toStdString();
    }
    sheet.sourceDocumentName = name;
    sheet.isAssemblySheet = assembly;
}

void bindSource(DrawingSheet& sheet, const PartDocument& part) {
    bindDocument(sheet, part.partName(), part.filePath(), false);
}
void bindSource(DrawingSheet& sheet, const AssemblyDocument& assembly) {
    bindDocument(sheet, assembly.name(), {}, true);
}
} // namespace drafting_detail

using drafting_detail::formatDimensionLabel;
using drafting_detail::formatScaleRatio;
namespace {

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
    case StandardViewOrientation::BrokenShaftView:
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
    case StandardViewOrientation::SectionAA:
    case StandardViewOrientation::BreakOutSection:
    case StandardViewOrientation::HalfSectionAA: {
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

    const double safeScale = std::max(1e-9, viewScale);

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

// Store an unwrapped, signed sweep. OCCT can reverse the in-plane circle
// axes, and a detail or break can clip a complete parent circle to an arc.
std::pair<double, double> sampledArcAngles(const ProjectedLine2D& line) {
    const auto& pts = line.polylinePaperMm;
    if (pts.size() < 2) return {line.startAngleRad, line.endAngleRad};
    const Vec2 first = pts.front() - line.arcCenterLocalMm;
    const Vec2 last = pts.back() - line.arcCenterLocalMm;
    const double start = std::atan2(first.y, first.x);
    double sweep = std::atan2(first.cross(last), first.dot(last));
    if (pts.size() > 2) {
        const Vec2 mid = pts[pts.size()/2] - line.arcCenterLocalMm;
        if ((first-last).lengthSq() <= 1e-18 * first.lengthSq())
            sweep = 2 * kPi;
        else if ((mid-first).cross(last-first) > 0 && sweep < 0)
            sweep += 2 * kPi;
        else if ((mid-first).cross(last-first) < 0 && sweep > 0)
            sweep -= 2 * kPi;
    }
    return {start, start + sweep};
}

void setSampledArcAngles(ProjectedLine2D& line) {
    if (line.isCircleOrArc)
        std::tie(line.startAngleRad, line.endAngleRad) = sampledArcAngles(line);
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
            // Bound the paper sagitta for picking and clipping. DXF uses the exact curve.
            const double step = 2 * std::acos(std::clamp(1 - 0.01 / (rModel * viewScale), 0.0, 1.0));
            const int numSegs = int(std::clamp(std::ceil(span / std::clamp(step, 1e-6, kPi / 24.0)), 12.0, 1024.0));
            line.polylinePaperMm.reserve(static_cast<std::size_t>(numSegs + 1));
            for (int i = 0; i <= numSegs; ++i) {
                const double u = u1 + (u2 - u1) * (static_cast<double>(i) / static_cast<double>(numSegs));
                const gp_Pnt pt = adaptor.Value(u);
                line.polylinePaperMm.emplace_back(pt.X() * viewScale, pt.Y() * viewScale);
            }

            setSampledArcAngles(line);
            outLines.push_back(std::move(line));
        } else {
            // OCCT takes model units. Keep the paper error at or below 0.01 mm
            // on enlarged views without coarsening the old model-space limit.
            const double tolerance = std::clamp(0.01 / viewScale, Precision::Confusion(), 0.04);
            auto sample = [&](const auto& defl) {
                if (!defl.IsDone() || defl.NbPoints() < 2) return;
                line.polylinePaperMm.reserve(static_cast<std::size_t>(defl.NbPoints()));
                for (int i = 1; i <= defl.NbPoints(); ++i) {
                    const gp_Pnt pt = defl.Value(i);
                    line.polylinePaperMm.emplace_back(pt.X() * viewScale, pt.Y() * viewScale);
                }
            };
            try {
                if (adaptor.Continuity() >= GeomAbs_C2)
                    sample(GCPnts_UniformDeflection(adaptor, tolerance, u1, u2, true));
            } catch (const Standard_Failure&) {
                line.polylinePaperMm.clear();
            }
            if (line.polylinePaperMm.empty()) {
                try {
                    sample(GCPnts_QuasiUniformDeflection(adaptor, tolerance, u1, u2, GeomAbs_C0));
                } catch (const Standard_Failure&) {
                    line.polylinePaperMm.clear();
                }
            }
            if (line.polylinePaperMm.empty()) {
                constexpr int kFallbackSamples = 96;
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

// Shared high-precision QPainter renderer used by exportSheetToPdf
void renderDrawingSheetToQPainter(QPainter& painter, const DrawingSheet& sheet, const QRectF& paperRectPx,
                                  size_t pageNumber, size_t pageCount) {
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
#ifdef Q_OS_MACOS
        QFont f(QStringLiteral("PingFang SC"));
#else
        QFont f(QStringLiteral("Microsoft YaHei UI"));
#endif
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
    painter.drawText(toRect(sigC2, tbY + 21.0, leftSplit - sigC2, 7.0), Qt::AlignCenter, QString::fromStdString(drafting_detail::issueDate(sheet)));

    painter.drawText(toRect(tbX, tbY + 14.0, sigC1 - tbX, 7.0), Qt::AlignCenter, QStringLiteral("审核"));
    painter.drawText(toRect(sigC1, tbY + 14.0, sigC2 - sigC1, 7.0), Qt::AlignCenter, QString::fromUtf8(sheet.titleBlock.checker.c_str()));
    painter.drawText(toRect(sigC2, tbY + 14.0, leftSplit - sigC2, 7.0), Qt::AlignCenter, QString::fromStdString(drafting_detail::issueDate(sheet)));

    painter.drawText(toRect(tbX, tbY + 7.0, sigC1 - tbX, 7.0), Qt::AlignCenter, QStringLiteral("工艺"));
    painter.drawText(toRect(tbX, tbY, sigC1 - tbX, 7.0), Qt::AlignCenter, QStringLiteral("批准"));
    painter.drawText(toRect(tbX + 2.0, tbY + 49.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignVCenter | Qt::AlignLeft, (sheet.thirdAngleProjection || sheet.standard == DrawingStandard::ASME) ? QStringLiteral("第三角投影") : QStringLiteral("标准: GB/T 14689 (第一角投影)"));
    painter.drawText(toRect(tbX + 2.0, tbY + 42.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignVCenter | Qt::AlignLeft, QStringLiteral("单位: 毫米 (mm)"));
    painter.drawText(toRect(tbX + 2.0, tbY + 35.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignVCenter | Qt::AlignLeft, QString::fromStdString("阶段  " + drafting_detail::stageText(sheet)));
    painter.drawText(toRect(tbX + 2.0, tbY + 28.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignVCenter | Qt::AlignLeft,
                     QStringLiteral("第 %1 页 / 共 %2 页").arg(pageNumber).arg(pageCount));

    // Material / Mass / Scale cells
    painter.setFont(makeFontMm(2.2, false));
    painter.drawText(toRect(leftSplit + 1.0, tbY + 40.5, mCol1 - leftSplit - 2.0, 4.0), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("材料"));
    painter.drawText(toRect(mCol1 + 1.0, tbY + 40.5, mCol2 - mCol1 - 2.0, 4.0), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("质量"));
    painter.drawText(toRect(mCol2 + 1.0, tbY + 40.5, mCol3 - mCol2 - 2.0, 4.0), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("比例"));

    painter.setFont(makeFontMm(2.8, true));
    painter.drawText(toRect(leftSplit + 1.0, tbY + 34.5, mCol1 - leftSplit - 2.0, 6.2), Qt::AlignCenter, QString::fromUtf8(sheet.titleBlock.materialText.c_str()));
    painter.drawText(toRect(mCol1 + 1.0, tbY + 34.5, mCol2 - mCol1 - 2.0, 6.2), Qt::AlignCenter, QString::fromUtf8(sheet.titleBlock.massText.c_str()));
    painter.drawText(toRect(mCol2 + 1.0, tbY + 34.5, mCol3 - mCol2 - 2.0, 6.2), Qt::AlignCenter, QString::fromUtf8(sheet.titleBlock.scaleText.c_str()));

    // Projection cone and concentric circles in [mCol3 .. tbX+tbW] x [tbY+34 .. tbY+45]
    {
        const double symY = tbY + 39.5;
        const double trapX0 = mCol3 + ((sheet.thirdAngleProjection || sheet.standard == DrawingStandard::ASME) ? 8.5 : 2.2);
        const double trapX1 = mCol3 + ((sheet.thirdAngleProjection || sheet.standard == DrawingStandard::ASME) ? 2.2 : 8.5);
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
            painter.drawText(toRect(colX[5], ry, colX[6] - colX[5], rowH), Qt::AlignCenter, QString::number(row.unitMassKg, 'g', 6));
            painter.drawText(toRect(colX[6], ry, colX[7] - colX[6], rowH), Qt::AlignCenter, QString::number(row.totalMassKg, 'g', 6));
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
        if (view.orientation == StandardViewOrientation::SectionAA || view.orientation == StandardViewOrientation::HalfSectionAA) {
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

        if (view.orientation == StandardViewOrientation::SectionAA || view.orientation == StandardViewOrientation::HalfSectionAA) {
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
        if (auto g = drafting_detail::annotationGeometry(dim)) {
            painter.setFont(makeFontMm(3.2));
            g->paint(painter,QTransform(sx,0,0,-sy,paperRectPx.left(),paperRectPx.bottom()));
            continue;
        }
        const std::string mainTxt = formatDimensionLabel(dim);
        const QString qMainTxt = QString::fromUtf8(mainTxt.c_str());
        const QFont mainFont = makeFontMm(3.2, false);
        const QFontMetricsF fmMain(mainFont);
        const double totalWidthPx = fmMain.horizontalAdvance(qMainTxt);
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

            const Vec2 mid = dim.textSheetMm + extDir * 2.4;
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
            painter.restore();
        }
    }

    // 8. Render GD&T Frames, Surface Roughness, Datum Triangles & Balloons
    for (const DraftingSymbol2D& sym : sheet.symbols) {
        painter.setPen(makeMmPen(QColor(10, 14, 18), 0.25));
        if (auto g = drafting_detail::annotationGeometry(sym)) {
            painter.setFont(makeFontMm(3.2));
            g->paint(painter,QTransform(sx,0,0,-sy,paperRectPx.left(),paperRectPx.bottom()));
            continue;
        }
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
                sym.balloonNumber > 0 ? QString::number(sym.balloonNumber) : QStringLiteral("?"));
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
            const Vec2 tip = sym.elbowSheetMm;
            painter.drawLine(toPt(sym.attachSheetMm.x,sym.attachSheetMm.y),toPt(tip.x,tip.y));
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
        case DraftingSymbolKind::DatumTriangle:
        case DraftingSymbolKind::WeldSymbol:
            break; // Painted above using annotationGeometry.
        case DraftingSymbolKind::LeaderNote: {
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

Vec2 DraftingView::sheetToModelPoint(Vec2 sheetPoint) const {
    const double factor = std::max(1e-9, scale);
    Vec2 local = (sheetPoint - sheetPositionMm) / factor;
    if (hasAxisBreak) {
        double& coord = breakAlongY ? local.y : local.x;
        const double midpoint = (breakGapStartModelMm + breakGapEndModelMm) * 0.5;
        const double shift = (breakGapEndModelMm - breakGapStartModelMm - breakVisualGapPaperMm / factor) * 0.5;
        coord += (coord < midpoint ? -shift : shift);
    }
    return local;
}

Vec2 DraftingView::modelToSheetPoint(Vec2 modelPoint) const {
    const double factor = std::max(1e-9,scale);
    Vec2 local = modelPoint * factor;
    if (hasAxisBreak) {
        double& coord = breakAlongY ? local.y : local.x;
        const double midpoint = (breakGapStartModelMm + breakGapEndModelMm)*factor*0.5;
        const double shift = ((breakGapEndModelMm-breakGapStartModelMm)*factor-breakVisualGapPaperMm)*0.5;
        coord += coord < midpoint ? shift : -shift;
    }
    return sheetPositionMm + local;
}

namespace drafting_detail {
static void addArrow(AnnotationGeometry& g, Vec2 tip, Vec2 towardsTail) {
    const Vec2 u = towardsTail.normalized(), n{-u.y, u.x};
    g.strokes.push_back({tip + u*2.5 + n*0.5, tip, tip + u*2.5 - n*0.5});
}

std::optional<AnnotationGeometry> annotationGeometry(const DraftingDimension2D& dim) {
    AnnotationGeometry g;
    const Vec2 text = dim.textSheetMm;
    std::string label = formatDimensionLabel(dim);
    switch (dim.kind) {
    case Dimension2DKind::Angular: {
        const Vec2 vertex = dim.angularVertexSheetMm;
        Vec2 u = (dim.p1SheetMm-vertex).normalized(), v = (dim.p2SheetMm-vertex).normalized();
        if (u.cross(v) < 0) std::swap(u,v);
        const double radius = std::max(2.0, (text-vertex).length());
        g.arc = AnnotationGeometry::Arc{vertex, radius, std::atan2(u.y,u.x), std::atan2(u.cross(v),u.dot(v))};
        for (Vec2 dir : {u,v}) g.strokes.push_back({vertex, vertex + dir*(radius+1.2)});
        addArrow(g, vertex+u*radius, {-u.y,u.x});
        addArrow(g, vertex+v*radius, {v.y,-v.x});
        g.labels.emplace_back(text + Vec2{0,1}, label);
        break;
    }
    case Dimension2DKind::OrdinateX:
    case Dimension2DKind::OrdinateY: {
        const Vec2 p = dim.p2SheetMm;
        const Vec2 corner = dim.kind == Dimension2DKind::OrdinateX ? Vec2{p.x,text.y} : Vec2{text.x,p.y};
        g.strokes.push_back({p, corner, text});
        g.strokes.push_back({p - Vec2{1,1}, p + Vec2{1,1}});
        const Vec2 origin = dim.p1SheetMm;
        g.strokes.push_back({origin-Vec2{1.4,0}, origin+Vec2{1.4,0}});
        g.strokes.push_back({origin-Vec2{0,1.4}, origin+Vec2{0,1.4}});
        g.labels.emplace_back(text+Vec2{0,0.8}, label);
        break;
    }
    case Dimension2DKind::ChamferC:
    case Dimension2DKind::HoleThreadCallout: {
        const auto split = label.find(" / ");
        const std::string first = label.substr(0,split);
        const std::string second = split == std::string::npos ? "" : label.substr(split+3);
        const auto width = [](const std::string& s) { return QString::fromStdString(s).size()*2.7; };
        const double shelf = std::max({12.0, width(first)+2.0, width(second)+2.0});
        const double sign = text.x < dim.p1SheetMm.x ? -1 : 1;
        g.strokes.push_back({dim.p1SheetMm, text, text+Vec2{sign*shelf,0}});
        addArrow(g, dim.p1SheetMm, text-dim.p1SheetMm);
        const Vec2 left{text.x + (sign < 0 ? -shelf : 0) + 0.8, text.y};
        g.labels.emplace_back(left+Vec2{0,0.8},first);
        if (!second.empty()) g.labels.emplace_back(left-Vec2{0,3.8},second);
        break;
    }
    default: return std::nullopt;
    }
    return g;
}

std::optional<AnnotationGeometry> annotationGeometry(const DraftingSymbol2D& sym) {
    AnnotationGeometry g;
    const Vec2 a = sym.attachSheetMm, e = sym.elbowSheetMm;
    if (sym.kind == DraftingSymbolKind::DatumTriangle) {
        const Vec2 u = (e-a).normalized(), n{-u.y,u.x};
        const Vec2 tip = a + u*3.8;
        g.strokes.push_back({a-n*2.2, a+n*2.2, tip, a-n*2.2});
        g.strokes.push_back({tip,e});
        const double w = std::max(6.5, 2.6 * QString::fromStdString(sym.text).size()+2);
        g.strokes.push_back({e+Vec2{0,-3}, e+Vec2{w,-3}, e+Vec2{w,3}, e+Vec2{0,3}, e+Vec2{0,-3}});
        g.labels.emplace_back(e+Vec2{1.4,-1.1}, sym.text.empty() ? "A" : sym.text);
    } else if (sym.kind == DraftingSymbolKind::WeldSymbol) {
        g.strokes.push_back({a,e,e+Vec2{20,0}});
        addArrow(g,a,e-a);
        for (int x=0; x<20; x+=4) g.strokes.push_back({e+Vec2{double(x),-1.5}, e+Vec2{double(x+2),-1.5}});
        if (sym.weldVGroove) g.strokes.push_back({e+Vec2{8,3.6},e+Vec2{10,0},e+Vec2{12,3.6}});
        else g.strokes.push_back({e+Vec2{9,0},e+Vec2{9,3.6},e+Vec2{12.6,0}});
        g.labels.emplace_back(e+Vec2{0.8,0.8},sym.text);
    } else {
        return std::nullopt;
    }
    return g;
}

void AnnotationGeometry::paint(QPainter& painter, const QTransform& paperToDevice) const {
    auto point = [&](Vec2 p){ return paperToDevice.map(QPointF(p.x,p.y)); };
    for (const auto& stroke : strokes) {
        QPolygonF polygon;
        for (Vec2 p : stroke) polygon << point(p);
        painter.drawPolyline(polygon);
    }
    if (arc) {
        const Vec2 r{arc->radius,arc->radius};
        const QRectF rect(point(arc->center-r),point(arc->center+r));
        QPainterPath path;
        const double start = arc->startRad*180/kPi, sweep = arc->sweepRad*180/kPi;
        path.arcMoveTo(rect.normalized(),start);
        path.arcTo(rect.normalized(),start,sweep);
        painter.strokePath(path,painter.pen());
    }
    for (const auto& [p,label] : labels) painter.drawText(point(p),QString::fromStdString(label));
}
// Exclude paper placement, translated parent cut-line graphics, labels and annotations.
static auto projectionSettings(const DraftingView& v) {
    const auto& plane = v.sectionPlane;
    auto xyz = [](Vec3 p) { return std::array{p.x, p.y, p.z}; };
    return std::tuple{v.orientation, v.scale, v.showHiddenLines, v.showSmoothEdges, v.showAutoCenterlines,
                      xyz(plane.origin), xyz(plane.xAxis), xyz(plane.yAxis), xyz(plane.zAxis),
                      v.hatchPattern, v.hatchPitchMm, v.breakOutCenterLocalMm.x, v.breakOutCenterLocalMm.y,
                      v.breakOutRadiusMm, v.breakOutDepthMm, v.hasAxisBreak, v.breakAlongY,
                      v.breakGapStartModelMm, v.breakGapEndModelMm, v.breakVisualGapPaperMm};
}

// Body revisions belong to the original parts. A transformed assembly copy
// receives a new OCCT shape on every refresh, even for an unchanged pose.
struct ProjectionKey {
    struct Source {
        SafeTag body = kNullTag;
        SafeTag component = kNullTag;
        std::uint64_t revision = 0;
        RigidTransform pose;
        bool keepWhole = false;

        bool operator==(const Source& other) const {
            return body == other.body && component == other.component && revision == other.revision &&
                   keepWhole == other.keepWhole && pose.rot == other.pose.rot &&
                   pose.trans.x == other.pose.trans.x && pose.trans.y == other.pose.trans.y &&
                   pose.trans.z == other.pose.trans.z;
        }
    };

    std::vector<Source> sources;
    decltype(projectionSettings(std::declval<const DraftingView&>())) parameters;
    size_t lineCount;
};
} // namespace drafting_detail

namespace {
using Layer = ProjectedLine2D::LayerRole;
using ProjectionKey = drafting_detail::ProjectionKey;
using BodyIdentity = ProjectionKey::Source;

// Split segments at every boundary crossing before classifying the open intervals.
// Joining adjacent intervals preserves the polylines and uncut analytic circles.
template<class Crossings, class Contains>
void appendClippedLines(const std::vector<ProjectedLine2D>& lines, Crossings crossings, Contains contains,
                        Vec2 shift, std::vector<ProjectedLine2D>& output) {
    for (const auto& src : lines) {
        std::vector<Vec2> strip;
        auto flush = [&] {
            if (strip.size() < 2) return;
            ProjectedLine2D piece;
            piece.role = src.role;
            piece.sourceBodyTag = src.sourceBodyTag;
            piece.sourceCompTag = src.sourceCompTag;
            piece.sourceEdgeIndex = src.sourceEdgeIndex;
            piece.trueEdgeLengthMm = src.trueEdgeLengthMm;
            piece.unbrokenModelEndpoints = src.unbrokenModelEndpoints;
            piece.isCircleOrArc = src.isCircleOrArc;
            piece.arcRadiusModelMm = src.arcRadiusModelMm;
            piece.arcCenterLocalMm = src.arcCenterLocalMm + shift;
            piece.polylinePaperMm.swap(strip);
            setSampledArcAngles(piece);
            output.push_back(std::move(piece));
        };
        for (size_t i = 1; i < src.polylinePaperMm.size(); ++i) {
            const Vec2 a = src.polylinePaperMm[i-1], delta = src.polylinePaperMm[i] - a;
            if (delta.lengthSq() < 1e-14) continue;
            std::vector<double> cuts{0, 1};
            crossings(a, delta, cuts);
            std::sort(cuts.begin(), cuts.end());
            for (size_t j = 1; j < cuts.size(); ++j) {
                const double lo = cuts[j-1], hi = cuts[j];
                if (hi - lo < 1e-9) continue;
                if (!contains(a + delta * ((lo + hi) * 0.5))) { flush(); continue; }
                if (strip.empty()) strip.push_back(a + delta * lo + shift);
                strip.push_back(a + delta * hi + shift);
            }
        }
        flush();
    }
}

void appendHalfPlane(const std::vector<ProjectedLine2D>& lines, Vec2 normal, double limit, Vec2 shift,
                     std::vector<ProjectedLine2D>& output) {
    appendClippedLines(lines, [&](Vec2 a, Vec2 delta, auto& cuts) {
        if (std::abs(delta.dot(normal)) < 1e-12) return;
        const double t = (limit - a.dot(normal)) / delta.dot(normal);
        if (t > 0 && t < 1) cuts.push_back(t);
    }, [&](Vec2 point) { return point.dot(normal) <= limit; }, shift, output);
}

bool shortenProjection(DraftingView& view) {
    updateViewLocalBounds(view);
    BoundingBox3D box;
    for (const auto& line : view.lines) {
        if (line.role != Layer::VisibleOuter) continue;
        for (Vec2 p : line.polylinePaperMm) box.expand(Vec3{p.x,p.y,0.0});
    }
    if (!box.valid()) return false;
    view.breakAlongY = box.size().y > box.size().x;
    const Vec2 axis = view.breakAlongY ? Vec2{0,1} : Vec2{1,0};
    const Vec2 across{axis.y, axis.x};
    const double scale = std::max(1e-9, view.scale);
    const double start = view.breakGapStartModelMm * scale, end = view.breakGapEndModelMm * scale;
    const double shift = (end - start - view.breakVisualGapPaperMm) * 0.5;
    if (start <= (view.breakAlongY ? box.minPt.y : box.minPt.x) ||
        end >= (view.breakAlongY ? box.maxPt.y : box.maxPt.x) || shift <= 0 || view.breakVisualGapPaperMm <= 0)
        return false;
    auto original = std::move(view.lines);
    view.lines.clear();
    for (auto& line : original) {
        if (line.isCircleOrArc || line.polylinePaperMm.size()!=2) continue;
        const Vec2 a=line.polylinePaperMm.front(), b=line.polylinePaperMm.back();
        if (std::min(a.dot(axis),b.dot(axis))<start && std::max(a.dot(axis),b.dot(axis))>end)
            line.unbrokenModelEndpoints = std::make_pair(a/scale,b/scale);
    }
    for (int side : {1, -1}) {
        const double cut = side == 1 ? start : end;
        const Vec2 offset = axis * (side * shift);
        appendHalfPlane(original, axis * side, cut * side, offset, view.lines);
        double low = std::numeric_limits<double>::infinity(), high = -low;
        for (const auto& line : original) {
            if (line.role != Layer::VisibleOuter) continue;
            for (size_t i = 1; i < line.polylinePaperMm.size(); ++i) {
                const Vec2 a = line.polylinePaperMm[i-1], d = line.polylinePaperMm[i] - a;
                if (std::abs(d.dot(axis)) < 1e-10) continue;
                const double t = (cut - a.dot(axis)) / d.dot(axis);
                if (t < 0 || t > 1) continue;
                const double v = (a + d*t).dot(across);
                low = std::min(low, v); high = std::max(high, v);
            }
        }
        if (low < high) {
            ProjectedLine2D wave;
            wave.role = Layer::VisibleSmooth;
            const double amplitude = std::min({2.5, (high-low)*0.16, view.breakVisualGapPaperMm*0.3});
            for (int i = 0; i <= 40; ++i) {
                const double t = i / 40.0;
                wave.polylinePaperMm.push_back(axis*(cut + amplitude*std::sin(2*kPi*t)) + offset +
                                               across*(low + (high-low)*t));
            }
            view.lines.push_back(std::move(wave));
        }
    }
    view.hasAxisBreak = true;
    return true;
}

void combineLocalSection(DraftingView& view, const std::vector<ProjectedLine2D>& outside,
                         const std::vector<ProjectedLine2D>& inside) {
    if (view.orientation == StandardViewOrientation::HalfSectionAA) {
        appendHalfPlane(outside, {1,0}, 0, {}, view.lines);
        appendHalfPlane(inside, {-1,0}, 0, {}, view.lines);
        updateViewLocalBounds(view);
        view.lines.push_back({Layer::Centerline, {{0, view.localBounds2D.minPt.y-2}, {0, view.localBounds2D.maxPt.y+2}}});
        return;
    }
    ProjectedLine2D wave;
    wave.role = Layer::VisibleSmooth;
    QPolygonF polygon;
    for (int i = 0; i <= 144; ++i) {
        const double a = i * (2*kPi/144);
        const double r = view.breakOutRadiusMm * (1 + 0.035*std::sin(9*a) + 0.018*std::sin(13*a));
        const Vec2 p = view.breakOutCenterLocalMm + Vec2{std::cos(a),std::sin(a)}*r;
        wave.polylinePaperMm.push_back(p);
        polygon << QPointF(p.x,p.y);
    }
    auto crossings = [&](Vec2 p, Vec2 delta, std::vector<double>& cuts) {
        for (size_t i = 1; i < wave.polylinePaperMm.size(); ++i) {
            const Vec2 a = wave.polylinePaperMm[i-1], edge = wave.polylinePaperMm[i] - a;
            const double det = delta.cross(edge);
            if (std::abs(det) < 1e-12) continue;
            const double t = (a-p).cross(edge)/det, u = (a-p).cross(delta)/det;
            if (t>0 && t<1 && u>=0 && u<=1) cuts.push_back(t);
        }
    };
    auto within = [&](Vec2 p) { return polygon.containsPoint({p.x,p.y}, Qt::OddEvenFill); };
    appendClippedLines(outside, crossings, [&](Vec2 p){ return !within(p); }, {}, view.lines);
    appendClippedLines(inside, crossings, within, {}, view.lines);
    view.lines.push_back(std::move(wave));
}

bool isNonSectionedComponent(const AssemblyComponent& component) {
    if (component.isStandardFastenerOrShaft) return true;
    QString name = QString::fromStdString(component.instanceName + " " + component.part->partName()).toUpper();
    name.remove(' ').replace("GB/T", "GB");
    for (const char* key : {"GB5783","GB70","GB6170","GB97","GB93","GB119","GB1096","GB894",
                            "螺栓","螺钉","螺母","垫圈","销","键","挡圈"}) {
        if (name.contains(QString::fromUtf8(key))) return true;
    }
    return false;
}

struct ProjectionInput {
    std::vector<BrepBody> bodies, nonSectioned;
    std::vector<BodyIdentity> ids;
    BoundingBox3D bounds;

    void add(const SceneBodyObject& sb, const AssemblyComponent* comp = nullptr,
             const RigidTransform& pose = {}, bool keepWhole = false) {
        if (sb.isCurve || sb.brep.isNull()) return;
        bodies.push_back(comp ? sb.brep.transformed(pose) : sb.brep);
        ids.push_back({sb.bodyTag, comp ? comp->instanceTag : kNullTag, sb.brep.shapeRevisionId(), pose, keepWhole});
        bounds.expand(bodies.back().boundingBox());
        if (keepWhole) nonSectioned.push_back(bodies.back());
    }
};

ProjectionInput partInput(const PartDocument& part) {
    ProjectionInput input;
    for (const auto& sb : part.activeBodies()) input.add(sb);
    return input;
}

// Traverse only design placements. An invalid parent or a cycle cannot produce
// a trustworthy design pose. Visibility controls drawing geometry, never BOM.
struct Occurrence {
    const AssemblyComponent& comp;
    RigidTransform pose;
    bool visible;
};

std::vector<Occurrence> designOccurrences(const AssemblyDocument& assy) {
    std::unordered_map<SafeTag, const AssemblyComponent*> byTag;
    for (const auto& comp : assy.components()) byTag.emplace(comp.instanceTag, &comp);
    std::vector<Occurrence> result;
    for (const auto& comp : assy.components()) {
        if (!comp.part || comp.suppressed) continue;
        Occurrence item{comp, comp.transform, comp.visible};
        SafeTag parent = comp.parentComponentTag;
        for (size_t depth = 0; parent != kNullTag && depth < byTag.size(); ++depth) {
            auto it = byTag.find(parent);
            if (it == byTag.end() || it->second->suppressed) break;
            item.pose = it->second->transform.compose(item.pose);
            item.visible &= it->second->visible;
            parent = it->second->parentComponentTag;
        }
        if (parent == kNullTag) result.push_back(item);
    }
    return result;
}

ProjectionInput assemblyInput(const std::vector<Occurrence>& instances) {
    ProjectionInput input;
    for (const auto& item : instances) {
        if (!item.visible) continue;
        const bool keepWhole = isNonSectionedComponent(item.comp);
        for (const auto& sb : item.comp.part->activeBodies())
            input.add(sb, &item.comp, item.pose, keepWhole);
    }
    return input;
}

// HLR reconstructs fresh 2D edges. Match the endpoints of its visible/hidden
// intervals back to the original indexed edge, retaining the full 3D length
// even where the edge is partially obscured. Synthetic silhouettes have no ID.
void bindProjectedEdges(std::vector<ProjectedLine2D>& lines, const std::vector<BrepBody>& bodies,
                        std::span<const BodyIdentity> ids, const occ::handle<HLRBRep_Data>& data,
                        const HLRAlgo_Projector& projector, double scale) {
    if (data.IsNull()) return;
    std::multimap<double, ProjectedLine2D*> byMinX;
    std::multimap<double, ProjectedLine2D*> closedCircles;
    for (auto& line : lines) {
        const auto& pts = line.polylinePaperMm;
        if (line.role == Layer::SectionHatch || pts.size() < 2) continue;
        byMinX.emplace(std::min(pts.front().x, pts.back().x), &line);
        if (line.isCircleOrArc && std::abs(line.endAngleRad - line.startAngleRad) >= 2*kPi - 1e-9)
            closedCircles.emplace(line.arcCenterLocalMm.x, &line);
    }
    const double eps = 1e-5 * std::max(1.0, scale);
    auto match = [&](const BodyIdentity& id, int e, const EdgeInspectionInfo& edge,
                     Vec3 first, Vec3 last, Vec3 mid, bool hidden) {
        const Vec2 a = projectPointWithProjector(projector, first) * scale;
        const Vec2 b = projectPointWithProjector(projector, last) * scale;
        auto bind = [&](ProjectedLine2D& line) {
            line.sourceBodyTag = id.body;
            line.sourceCompTag = id.component;
            line.sourceEdgeIndex = e;
            line.trueEdgeLengthMm = edge.lengthMm;
            return true;
        };
        const double x = std::min(a.x, b.x);
        for (auto it = byMinX.lower_bound(x-eps); it != byMinX.end() && it->first <= x+eps; ++it) {
            auto& line = *it->second;
            if (line.sourceEdgeIndex || (line.role == Layer::HiddenDashed) != hidden) continue;
            const auto& pts = line.polylinePaperMm;
            auto close = [&](Vec2 p, Vec2 q) { return (p-q).lengthSq() <= eps*eps; };
            if (!(close(a,pts.front()) && close(b,pts.back())) &&
                !(close(a,pts.back()) && close(b,pts.front()))) continue;
            // A circle seen edge-on must not turn into a linear circumference dimension.
            if ((edge.kind == AnalyticCurveKind::Line) != (pts.size() == 2)) continue;
            if (line.isCircleOrArc) {
                if (edge.kind != AnalyticCurveKind::Circle ||
                    !close(line.arcCenterLocalMm, projectPointWithProjector(projector,edge.centerPt)*scale) ||
                    std::abs(line.arcRadiusModelMm - edge.radius) > 1e-5) continue;
                // Separate complementary arcs with identical endpoints.
                const Vec2 m = projectPointWithProjector(projector,mid)*scale;
                if ((m - pts[pts.size()/2]).length() > eps + (pts[1]-pts[0]).length()) continue;
            } else if (edge.kind == AnalyticCurveKind::Circle && edge.radius > 0) {
                // Some HLR paths rebuild a circular source as a spline. Only
                // recover it face-on, never from an oblique ellipse or polygon.
                const Vec2 center = projectPointWithProjector(projector, edge.centerPt) * scale;
                const Vec2 axis = projectPointWithProjector(projector, edge.centerPt + edge.axisDir) * scale - center;
                if (axis.length() <= 1e-7 * scale) {
                    const Vec2 m = projectPointWithProjector(projector, mid) * scale;
                    if ((b-a).cross(m-a) * (b-a).cross(pts[pts.size()/2]-a) < 0) continue;
                    if (!std::ranges::all_of(pts, [&](Vec2 p) {
                            return std::abs((p-center).length() - edge.radius * scale) <= eps;
                        })) continue;
                    line.isCircleOrArc = true;
                    line.arcCenterLocalMm = center;
                    line.arcRadiusModelMm = edge.radius;
                    setSampledArcAngles(line);
                }
            }
            return bind(line);
        }
        // HLR may move the parameter seam of a full circle. Its center,
        // radius and visibility survive even when neither endpoint agrees.
        if (edge.kind == AnalyticCurveKind::Circle && edge.closed && (first-last).lengthSq() < 1e-12 &&
            (first-mid).length() > edge.radius) {
            const Vec2 center = projectPointWithProjector(projector, edge.centerPt) * scale;
            const Vec2 axis = projectPointWithProjector(projector, edge.centerPt + edge.axisDir) * scale - center;
            if (axis.length() > 1e-7 * scale) return false;
            for (auto it = closedCircles.lower_bound(center.x - eps);
                 it != closedCircles.end() && it->first <= center.x + eps; ++it) {
                auto& line = *it->second;
                if (line.sourceEdgeIndex || (line.role == Layer::HiddenDashed) != hidden) continue;
                if ((line.arcCenterLocalMm - center).lengthSq() <= eps*eps &&
                    std::abs(line.arcRadiusModelMm - edge.radius) <= 1e-5) return bind(line);
            }
        }
        return false;
    };
    struct UnmatchedEdge { size_t body; int edge; };
    std::vector<UnmatchedEdge> unmatched;
    for (size_t i = 0; i < bodies.size(); ++i) {
        const auto& body = bodies[i];
        const auto& id = ids[i];
        for (int e = 1; e <= body.edgeCount(); ++e) {
            const auto edge = body.inspectEdge(e);
            if (!(edge.lengthMm > 0)) continue;
            const int index = data->EdgeMap().FindIndex(body.edgeAt(e));
            if (index == 0) {
                unmatched.push_back({i,e});
                continue;
            }
            auto& entry = data->EDataArray()(index);
            if (entry.Vertical()) continue;
            HLRAlgo_EdgeIterator iter;
            bool matched = false;
            auto interval = [&](bool hidden) {
                double u, v;
                float tu, tv;
                if (hidden) iter.Hidden(u,tu,v,tv);
                else iter.Visible(u,tu,v,tv);
                auto point = [&](double t) {
                    const gp_Pnt p = entry.Geometry().Value3D(t);
                    return Vec3{p.X(),p.Y(),p.Z()};
                };
                matched |= match(id, e, edge, point(u), point(v), point((u+v)*0.5), hidden);
            };
            for (iter.InitVisible(entry.Status()); iter.MoreVisible(); iter.NextVisible()) interval(false);
            for (iter.InitHidden(entry.Status()); iter.MoreHidden(); iter.NextHidden()) interval(true);
            if (!matched && edge.kind == AnalyticCurveKind::Line) unmatched.push_back({i,e});
        }
    }
    // Splitter can replace edges. Use full endpoint matches only after giving
    // all original HLR intervals priority, even on coincident occurrences.
    for (auto [i,e] : unmatched) {
        const auto edge = bodies[i].inspectEdge(e);
        const auto& id = ids[i];
        if (!match(id, e, edge, edge.startPt, edge.endPt, edge.midPt, false))
            match(id, e, edge, edge.startPt, edge.endPt, edge.midPt, true);
    }
}

ErrorCode projectBodies(
    DraftingView& viewInOut,
    const std::vector<BrepBody>& modelBodies,
    const DraftingView* parentView,
    const std::vector<BrepBody>& nonSectioned,
    std::span<const BodyIdentity> ids = {}, bool exteriorOnly = false) {
    // Detail views depend on their parent's actual strokes, including manual
    // centerlines. The recursive exterior pass is only half a section result.
    const bool cacheable = !exteriorOnly && viewInOut.orientation != StandardViewOrientation::DetailMagnified;
    std::vector<BodyIdentity> rawIds;
    if (ids.empty() && viewInOut.orientation != StandardViewOrientation::DetailMagnified) {
        rawIds.reserve(modelBodies.size());
        for (const auto& body : modelBodies)
            rawIds.push_back({kNullTag, kNullTag, body.shapeRevisionId()});
        ids = rawIds;
    }
    if (const auto& key = viewInOut.projectionKey; cacheable && key &&
        viewInOut.lines.size() >= key->lineCount && viewInOut.localBounds2D.valid() &&
        key->parameters == drafting_detail::projectionSettings(viewInOut) && std::ranges::equal(key->sources, ids))
        return ErrorCode::Ok;
    viewInOut.projectionKey.reset();
    viewInOut.lines.clear();
    viewInOut.viewNotes.clear();
    const double viewScale = std::max(1e-9, viewInOut.scale);

    // DetailMagnified: clip projected lines of parentView against circular capture region
    if (viewInOut.orientation == StandardViewOrientation::DetailMagnified) {
        if (!parentView) {
            return ErrorCode::InvalidInput;
        }
        const double parentScale = std::max(1e-9, parentView->scale);
        const double magRatio = viewScale / parentScale;
        const Vec2 capCenter = viewInOut.detailCenterInParentMm;
        const double capRadius = std::max(1.0, viewInOut.detailCaptureRadiusMm);

        for (const ProjectedLine2D& srcLine : parentView->lines) {
            if (srcLine.polylinePaperMm.size() < 2) {
                continue;
            }

            std::vector<Vec2> curStrip;
            auto flush = [&] {
                if (curStrip.size() >= 2) {
                    ProjectedLine2D piece = srcLine;
                    piece.arcCenterLocalMm = (srcLine.arcCenterLocalMm - capCenter) * magRatio;
                    piece.polylinePaperMm = std::move(curStrip);
                    setSampledArcAngles(piece);
                    viewInOut.lines.push_back(std::move(piece));
                }
                curStrip.clear();
            };
            for (std::size_t i = 0; i + 1 < srcLine.polylinePaperMm.size(); ++i) {
                const auto clipped = clipSegmentToCircle(
                    srcLine.polylinePaperMm[i],
                    srcLine.polylinePaperMm[i + 1],
                    capCenter,
                    capRadius);
                if (!clipped.has_value()) {
                    flush();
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
                    flush();
                    curStrip = {mA, mB};
                }
            }
            flush();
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

    const bool half = viewInOut.orientation == StandardViewOrientation::HalfSectionAA;
    const bool breakout = viewInOut.orientation == StandardViewOrientation::BreakOutSection;
    if (breakout && !(viewInOut.breakOutRadiusMm > 0)) return ErrorCode::InvalidInput;
    const bool section = !exteriorOnly && (half || breakout || viewInOut.orientation == StandardViewOrientation::SectionAA);
    const bool hideEdges = viewInOut.showHiddenLines && !half;
    if (section) {
        const Vec3 secNorm = viewInOut.sectionPlane.zAxis.normalized();
        const Vec3 secOrig = viewInOut.sectionPlane.origin - secNorm * (breakout ? viewInOut.breakOutDepthMm : 0.0);
        const gp_Pln cutPln(
            gp_Pnt(secOrig.x, secOrig.y, secOrig.z),
            gp_Dir(secNorm.x, secNorm.y, secNorm.z));
        const double planeSpan = std::max(5000.0, modelBox.diagonal() * 8.0);
        const TopoDS_Face splitToolFace =
            BRepBuilderAPI_MakeFace(cutPln, -planeSpan, planeSpan, -planeSpan, planeSpan).Face();

        int bodyHatchIdx = 0;
        for (const BrepBody& srcBody : validBodies) {
            if (std::any_of(nonSectioned.begin(), nonSectioned.end(), [&](const BrepBody& other) {
                    return other.shape().IsSame(srcBody.shape());
                })) {
                hlr->Add(srcBody.shape());
                bodiesForCenterlines.push_back(srcBody);
                continue;
            }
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
            if (!addedHalfSolid && (srcBody.boundingBox().center() - secOrig).dot(secNorm) <= 1e-3) {
                hlr->Add(srcBody.shape());
                bodiesForCenterlines.push_back(srcBody);
            }
        }
        // Put the hatch strokes back on their exact cutting plane for OCCT visibility
        // testing. Through holes and gaps between fasteners consequently retain hatch.
        if (!nonSectioned.empty() && !viewInOut.lines.empty()) {
            TopoDS_Compound hatchEdges;
            BRep_Builder builder;
            builder.MakeCompound(hatchEdges);
            const gp_Pnt planeCenter = ax2.Location().Translated(
                gp_Vec(ax2.Direction()) * (secOrig - modelCenter).dot(secNorm));
            auto toWorld = [&](Vec2 p) {
                return planeCenter.Translated(gp_Vec(ax2.XDirection()) * (p.x/viewScale) +
                                              gp_Vec(ax2.YDirection()) * (p.y/viewScale));
            };
            for (const auto& hatch : viewInOut.lines) {
                builder.Add(hatchEdges, BRepBuilderAPI_MakeEdge(toWorld(hatch.polylinePaperMm.front()),
                                                                toWorld(hatch.polylinePaperMm.back())).Edge());
            }
            occ::handle<HLRBRep_Algo> mask = new HLRBRep_Algo;
            for (const auto& body : nonSectioned) mask->Add(body.shape());
            mask->Add(hatchEdges);
            mask->Projector(projector);
            mask->Update();
            mask->Hide();
            viewInOut.lines.clear();
            extractHlrCompoundEdges(HLRBRep_HLRToShape(mask).VCompound(hatchEdges), Layer::SectionHatch,
                                    viewScale, viewInOut.lines);
        }
    } else {
        for (const BrepBody& srcBody : validBodies) {
            hlr->Add(srcBody.shape());
            bodiesForCenterlines.push_back(srcBody);
        }
    }

    if (!bodiesForCenterlines.empty()) {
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

        if (hideEdges && section && !nonSectioned.empty()) {
            for (const auto& solid : bodiesForCenterlines) {
                if (std::any_of(nonSectioned.begin(),nonSectioned.end(),[&](const auto& body){
                    return body.shape().IsSame(solid.shape());
                })) continue;
                extractHlrCompoundEdges(hlrShapes.HCompound(solid.shape()),Layer::HiddenDashed,viewScale,viewInOut.lines);
                extractHlrCompoundEdges(hlrShapes.OutLineHCompound(solid.shape()),Layer::HiddenDashed,viewScale,viewInOut.lines);
            }
        } else if (hideEdges) {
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

        bindProjectedEdges(viewInOut.lines, modelBodies, ids, hlr->DataStructure(), projector, viewScale);
        if (viewInOut.showAutoCenterlines) {
            emitAutoCenterlines(bodiesForCenterlines, hlr->Projector(), viewScale, viewInOut.lines);
        }
    }

    if (section && (half || breakout)) {
        auto cut = std::move(viewInOut.lines);
        const auto result = projectBodies(viewInOut, modelBodies, parentView, nonSectioned, ids, true);
        if (result != ErrorCode::Ok) return result;
        auto exterior = std::move(viewInOut.lines);
        viewInOut.lines.clear();
        combineLocalSection(viewInOut, exterior, cut);
    }
    if (!exteriorOnly && (viewInOut.orientation == StandardViewOrientation::BrokenShaftView || viewInOut.hasAxisBreak)) {
        if (!shortenProjection(viewInOut)) {
            viewInOut.hasAxisBreak = false;
            return ErrorCode::InvalidInput;
        }
    }

    updateViewLocalBounds(viewInOut);
    if (cacheable) {
        viewInOut.projectionKey = std::make_shared<const ProjectionKey>(ProjectionKey{
            {ids.begin(), ids.end()}, drafting_detail::projectionSettings(viewInOut), viewInOut.lines.size()});
    }
    return ErrorCode::Ok;
}
} // namespace

ErrorCode DraftingEngine::computeViewProjection(DraftingView& view, const std::vector<BrepBody>& bodies,
                                               const DraftingView* parentView) {
    return projectBodies(view, bodies, parentView, {});
}

ErrorCode DraftingEngine::computeAssemblyViewProjection(DraftingView& view, const AssemblyDocument& assy,
                                                       const DraftingView* parentView) {
    const auto input = assemblyInput(designOccurrences(assy));
    return projectBodies(view, input.bodies, parentView, input.nonSectioned, input.ids);
}

std::vector<BrepBody> drafting_detail::assemblyBodies(const AssemblyDocument& assembly) {
    return assemblyInput(designOccurrences(assembly)).bodies;
}

ErrorCode DraftingEngine::computePartViewProjection(DraftingView& view, const PartDocument& part,
                                                    const DraftingView* parentView) {
    if (view.orientation == StandardViewOrientation::SheetMetalFlatPattern) {
        view.projectionKey.reset();
        view.lines.clear();
        view.viewNotes.clear();
        view.localBounds2D = {};
        for (auto it = part.features().rbegin(); it != part.features().rend(); ++it) {
            if (!it->ownedSheetMetal || it->suppressed || it->failed) continue;
            const auto* current = part.findBody(it->tag);
            for (SafeTag tag : it->producedBodyTags) {
                if (current) break;
                current = part.findBody(tag);
            }
            const auto& model = *it->ownedSheetMetal;
            auto result = SheetMetalOps::generateFlatPatternFromCurrentBody(
                model, current ? &current->brep : nullptr);
            if (!result.ok()) return result.code;
            return populateFlatPatternView(view, *result.value);
        }
        return ErrorCode::InvalidInput;
    }
    const auto input = partInput(part);
    return projectBodies(view, input.bodies, parentView, {}, input.ids);
}

ErrorCode DraftingEngine::populateFlatPatternView(
    DraftingView& viewInOut,
    const FlatPatternResult& flatPattern) {
    viewInOut.orientation = StandardViewOrientation::SheetMetalFlatPattern;
    viewInOut.projectionKey.reset();
    viewInOut.lines.clear();
    viewInOut.viewNotes.clear();
    if (viewInOut.name.empty() || viewInOut.name == "主视图") {
        viewInOut.name = "钣金展开图";
    }

    const double scale = std::max(1e-9, viewInOut.scale);
    auto addPath = [&](const std::vector<Vec2>& loop) {
        if (loop.size() < 2) return;
        auto& line = viewInOut.lines.emplace_back();
        line.polylinePaperMm = loop;
        if ((loop.front() - loop.back()).lengthSq() > 1e-12)
            line.polylinePaperMm.push_back(loop.front());
    };
    // Keep arcs pickable as arcs. Only the on-screen stroke needs tessellation.
    if (flatPattern.analyticLoops.empty()) {
        for (const auto& loop : flatPattern.outerAndCutoutPolylinesMm) addPath(loop);
    } else {
        for (const auto& loop : flatPattern.analyticLoops) {
            if (loop.curves.empty()) addPath(loop.sampledLoopMm);
            for (const auto& curve : loop.curves) {
                auto& line = viewInOut.lines.emplace_back();
                if (curve.kind == FlatCurveKind::Line) {
                    line.polylinePaperMm = {curve.p1, curve.p2};
                    continue;
                }
                line.isCircleOrArc = true;
                line.arcRadiusModelMm = curve.radiusMm;
                line.arcCenterLocalMm = curve.center;
                double start = 0, sweep = 2*kPi;
                if (curve.kind == FlatCurveKind::Arc) {
                    start = (curve.ccw ? curve.startAngleDeg : curve.endAngleDeg)*kPi/180;
                    const double end = (curve.ccw ? curve.endAngleDeg : curve.startAngleDeg)*kPi/180;
                    sweep = std::fmod(end-start+2*kPi, 2*kPi);
                }
                line.startAngleRad = start;
                line.endAngleRad = start+sweep;
                const int count = std::max(4, static_cast<int>(std::ceil(sweep*36/kPi)));
                for (int i = 0; i <= count; ++i) {
                    const double a = start + sweep*i/count;
                    line.polylinePaperMm.push_back(curve.center + Vec2{std::cos(a),std::sin(a)}*curve.radiusMm);
                }
            }
        }
    }
    BoundingBox3D rawBox;
    for (const auto& line : viewInOut.lines)
        for (const Vec2 p : line.polylinePaperMm) rawBox.expand(Vec3{p.x,p.y,0});
    const Vec2 center2D{rawBox.center().x,rawBox.center().y};
    for (auto& line : viewInOut.lines) {
        for (auto& p : line.polylinePaperMm) p = (p-center2D)*scale;
        if (line.isCircleOrArc) line.arcCenterLocalMm = (line.arcCenterLocalMm-center2D)*scale;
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

bool drafting_detail::anchorDimension(DraftingDimension2D& dim, const DraftingView& view,
                                       const ProjectedLine2D& line) {
    double value = 0;
    switch (dim.kind) {
    case Dimension2DKind::Diameter:
    case Dimension2DKind::Radius:
        if (!line.isCircleOrArc) return false;
        value = line.arcRadiusModelMm * (dim.kind == Dimension2DKind::Diameter ? 2 : 1);
        break;
    case Dimension2DKind::Horizontal:
    case Dimension2DKind::Vertical:
    case Dimension2DKind::ParallelAligned:
        if (line.isCircleOrArc || line.polylinePaperMm.size() > 2) return false;
        value = line.trueEdgeLengthMm;
        break;
    default: return false;
    }
    if (!(value > 0) || !std::isfinite(value)) return false;
    dim.modelValue = value;
    if (line.sourceEdgeIndex <= 0 && !(line.trueEdgeLengthMm > 0)) return false;
    dim.ownerViewId = view.viewId;
    dim.anchorBodyTag = line.sourceBodyTag;
    dim.anchorComponentTag = line.sourceCompTag;
    dim.anchorEdgeIndex = line.sourceEdgeIndex;
    dim.anchorFaceIndexA = dim.anchorFaceIndexB = 0;
    dim.trueModelValueMm = value;
    dim.hasTrueModelAnchor = true;
    dim.isOrphaned = false;
    return true;
}

namespace {
struct PaperFrame {
    BoundingBox3D box;
    Vec2 origin;
};
using ViewFrames = std::unordered_map<SafeTag, PaperFrame>;

ViewFrames viewFrames(const DrawingSheet& sheet) {
    ViewFrames frames;
    for (const auto& view : sheet.views) frames[view.viewId] = {view.localBounds2D, view.sheetPositionMm};
    return frames;
}

void refreshDimensions(DrawingSheet& sheet, const ProjectionInput& input, const ViewFrames& before) {
    for (auto& dim : sheet.dimensions) {
        if (!dim.hasTrueModelAnchor) continue;
        dim.isOrphaned = true;
        const auto found = std::find_if(sheet.views.begin(), sheet.views.end(),
            [&](const auto& v) { return v.viewId == dim.ownerViewId; });
        if (found == sheet.views.end() || found->lines.empty()) continue;
        const auto& view = *found;
        const BrepBody* body = nullptr;
        SafeTag tag = dim.anchorBodyTag;
        for (size_t i = 0; i < input.ids.size(); ++i) {
            if (input.ids[i].component != dim.anchorComponentTag ||
                (dim.anchorBodyTag && input.ids[i].body != dim.anchorBodyTag)) continue;
            if (body) { body = nullptr; break; } // An untagged multi-body anchor is ambiguous.
            body = &input.bodies[i];
            tag = input.ids[i].body;
        }
        if (!body || dim.anchorEdgeIndex < 0 || dim.anchorEdgeIndex > body->edgeCount() ||
            dim.anchorFaceIndexA < 0 || dim.anchorFaceIndexA > body->faceCount() ||
            dim.anchorFaceIndexB < 0 || dim.anchorFaceIndexB > body->faceCount()) continue;
        auto remap = [&](Vec2 p) {
            const auto it = before.find(view.viewId);
            if (it == before.end() || !it->second.box.valid() || !view.localBounds2D.valid()) return p;
            const auto& old = it->second;
            const auto& now = view.localBounds2D;
            auto coord = [](double x, double lo, double size, double newLo, double newSize) {
                return size > 1e-9 ? newLo + (x-lo)*newSize/size : x;
            };
            p = p - old.origin;
            return view.sheetPositionMm + Vec2{
                coord(p.x, old.box.minPt.x, old.box.size().x, now.minPt.x, now.size().x),
                coord(p.y, old.box.minPt.y, old.box.size().y, now.minPt.y, now.size().y)};
        };
        Vec2 a = remap(dim.p1SheetMm), b = remap(dim.p2SheetMm);
        double value = 0;
        const bool radial = dim.kind == Dimension2DKind::Diameter || dim.kind == Dimension2DKind::Radius;
        const bool detail = view.orientation == StandardViewOrientation::DetailMagnified;
        const gp_Ax2 ax = buildViewProjectorAx2(view.orientation, input.bounds.center(), view.sectionPlane);
        HLRAlgo_Projector projector(ax);
        projector.Scaled(true);
        auto project = [&](Vec3 point) { return view.modelToSheetPoint(projectPointWithProjector(projector, point)); };
        if (dim.anchorEdgeIndex > 0) {
            const auto edge = body->inspectEdge(dim.anchorEdgeIndex);
            if (!(edge.lengthMm > 0)) continue;
            if (radial) {
                if (edge.kind != AnalyticCurveKind::Circle) continue;
                value = edge.radius * (dim.kind == Dimension2DKind::Diameter ? 2 : 1);
                const Vec2 radialDir = (dim.p1SheetMm - dim.p2SheetMm).normalized();
                b = project(edge.centerPt);
                if (detail) {
                    auto line = std::find_if(view.lines.begin(), view.lines.end(), [&](const auto& l) {
                        return l.sourceBodyTag == tag && l.sourceCompTag == dim.anchorComponentTag &&
                               l.sourceEdgeIndex == dim.anchorEdgeIndex && l.isCircleOrArc;
                    });
                    if (line == view.lines.end()) continue;
                    b = view.sheetPositionMm + line->arcCenterLocalMm;
                }
                a = b + radialDir * (edge.radius * view.scale);
            } else {
                // A reused topology index can now describe a circle or a
                // spline instead of the straight edge the user dimensioned.
                if (edge.kind != AnalyticCurveKind::Line) continue;
                value = edge.lengthMm;
                if (!detail) {
                    Vec2 start = project(edge.startPt), end = project(edge.endPt);
                    if ((end-a).lengthSq() + (start-b).lengthSq() < (start-a).lengthSq() + (end-b).lengthSq())
                        std::swap(start,end);
                    a = start;
                    b = end;
                }
            }
        } else if (dim.anchorFaceIndexA && dim.anchorFaceIndexB) {
            const auto distance = AnalysisOps::measureDistance(*body, SubshapeKind::Face, dim.anchorFaceIndexA,
                                                              *body, SubshapeKind::Face, dim.anchorFaceIndexB);
            if (!distance.ok()) continue;
            value = distance.value->minDistanceMm;
            if (!detail) {
                a = project(distance.value->pointOnA);
                b = project(distance.value->pointOnB);
            }
        } else if (dim.anchorFaceIndexA && radial) {
            const auto face = body->inspectFace(dim.anchorFaceIndexA);
            if (face.kind != AnalyticSurfaceKind::Cylinder) continue;
            value = face.radius * (dim.kind == Dimension2DKind::Diameter ? 2 : 1);
        } else continue;
        if (!std::isfinite(value) || value < 0) continue;
        // Retain the user-set text offset while the underlying geometry moves.
        dim.textSheetMm = dim.textSheetMm + (a+b-dim.p1SheetMm-dim.p2SheetMm)*0.5;
        dim.p1SheetMm = a;
        dim.p2SheetMm = b;
        dim.anchorBodyTag = tag;
        dim.trueModelValueMm = dim.modelValue = value;
        dim.isOrphaned = false;
    }
}

struct Prototype {
    BomRow row;
    BoundingBox3D bounds;
};

Prototype measurePrototype(const PartDocument& part) {
    Prototype prototype;
    auto& row = prototype.row;
    row.partName = part.partName();
    row.materialName = part.material().nameZh;
    BoundingBox3D all;
    for (const auto& sb : part.activeBodies()) {
        if (sb.isCurve || sb.brep.isNull()) continue;
        all.expand(sb.brep.boundingBox());
        if (sb.isSheet) continue;
        const auto mass = AnalysisOps::computeMassProperties(sb.brep, part.material());
        row.unitMassKg += mass.massKg;
        row.unitVolumeMm3 += mass.volumeMm3;
        row.unitAreaMm2 += mass.surfaceAreaMm2;
        // Keep dimensions independent of both the occurrence pose and display mesh.
        Bnd_Box box;
        try {
            BRepBndLib::AddOptimal(sb.brep.shape(), box, false, false);
        } catch (const Standard_Failure&) {
            box.SetVoid();
        }
        if (!box.IsVoid() && !box.IsOpen()) {
            double x1,y1,z1,x2,y2,z2;
            box.Get(x1,y1,z1,x2,y2,z2);
            prototype.bounds.expand(Vec3{x1,y1,z1});
            prototype.bounds.expand(Vec3{x2,y2,z2});
        } else prototype.bounds.expand(sb.brep.boundingBox());
    }
    if (!prototype.bounds.valid()) prototype.bounds = all;
    const Vec3 size = prototype.bounds.size();
    if (prototype.bounds.valid())
        row.blankSizeMm = formatCleanNum(size.x) + " × " + formatCleanNum(size.y) + " × " + formatCleanNum(size.z);
    row.totalMassKg = row.unitMassKg;
    const auto key = nlohmann::json::array({part.partName(), part.material().id, part.filePath(),
        formatCleanNum(row.unitVolumeMm3, 6), formatCleanNum(size.x, 6), formatCleanNum(size.y, 6),
        formatCleanNum(size.z, 6)}).dump();
    row.prototypeKey = QUuid::createUuidV5(QUuid(), QByteArray::fromStdString(key)).toString(QUuid::WithoutBraces).toStdString();
    return prototype;
}

std::string massLabel(double kg) {
    std::string text = formatCleanNum(kg, 9);
    const auto point = text.find('.');
    if (point == std::string::npos) text += ".000";
    else if (text.size() < point+4) text.resize(point+4, '0');
    return text + " kg";
}

void regenerateViews(DrawingSheet& sheet, const ProjectionInput& input, const PartDocument* part) {
    const auto before = viewFrames(sheet);
    for (auto& view : sheet.views) {
        if (part && view.useMaterialHatch && view.hatchPattern != HatchPatternKind::None)
            view.hatchPattern = DraftingEngine::hatchPatternForMaterial(part->material());
        if (view.orientation == StandardViewOrientation::DetailMagnified) continue;
        if (part && view.orientation == StandardViewOrientation::SheetMetalFlatPattern)
            DraftingEngine::computePartViewProjection(view,*part);
        else
            projectBodies(view, input.bodies, nullptr, input.nonSectioned, input.ids);
    }
    for (auto& view : sheet.views) {
        if (view.orientation != StandardViewOrientation::DetailMagnified) continue;
        const auto parent = std::find_if(sheet.views.begin(),sheet.views.end(),
            [&](const auto& v) { return v.viewId == view.parentViewId && &v != &view; });
        projectBodies(view, input.bodies, parent == sheet.views.end() ? nullptr : &*parent,
                      input.nonSectioned, input.ids);
    }
    if (!sheet.views.empty()) sheet.titleBlock.scaleText = formatScaleRatio(sheet.views.front().scale);
    refreshDimensions(sheet, input, before);
}
} // namespace

void DraftingEngine::updateSheetFromPart(DrawingSheet& sheet, const PartDocument& part) {
    drafting_detail::bindSource(sheet, part);
    if (!part.partName().empty() &&
        (sheet.titleBlock.drawingTitle.empty() || sheet.titleBlock.drawingTitle == "机械零件工程图"))
        sheet.titleBlock.drawingTitle = part.partName();
    auto row = measurePrototype(part).row;
    if (row.partName.empty()) row.partName = sheet.titleBlock.drawingTitle;
    row.partNumber = sheet.titleBlock.drawingNumber;
    sheet.titleBlock.materialText = row.materialName;
    sheet.titleBlock.massText = massLabel(row.totalMassKg);
    sheet.bomRows = {std::move(row)};
    regenerateViews(sheet, partInput(part), &part);
}

namespace {
struct DrillAxis {
    Vec3 center;
    Vec3 direction;
};

struct HoleSpec {
    std::string label;
    SafeTag body;
    bool helical = false;
    bool external = false;
    std::vector<DrillAxis> axes;
    size_t seedCount = 1;
    size_t count = 1;
};

// Resolve expressions once per click, including the seed placements of feature
// patterns. The radius-only API has no projected location and retains its counts.
std::map<SafeTag, HoleSpec> matchingHoleSpecs(const PartDocument& part, double pickedDia, bool locate) {
    auto matches = [&](double diameter){ return std::abs(diameter-pickedDia) <= 0.015; };
    std::map<SafeTag, HoleSpec> seeds;
    for (size_t i = 0; i < part.features().size(); ++i) {
        if (part.rollbackIndex() >= 0 && i > size_t(part.rollbackIndex())) break;
        const auto& feature = part.features()[i];
        if (feature.suppressed || feature.failed ||
            (feature.kind != FeatureKind::Hole && feature.kind != FeatureKind::HelicalThread &&
             feature.kind != FeatureKind::Pattern)) continue;
        if (!feature.suppressExpression.empty()) {
            const auto value = part.expressions().evaluateFormula(feature.suppressExpression);
            if (!value.ok() || *value.value>0.5) continue;
        }
        const auto params = nlohmann::json::parse(feature.paramsJson, nullptr, false);
        if (!params.is_object()) continue;
        auto number = [&](const char* key, double fallback) {
            const auto it = params.find(key);
            if (it == params.end()) return fallback;
            if (it->is_number()) return it->get<double>();
            if (it->is_string()) {
                const auto r = part.expressions().evaluateFormula(it->get<std::string>());
                if (r.ok()) return *r.value;
            }
            return fallback;
        };
        try {
            const SafeTag body = feature.producedBodyTags.empty() ? params.value("targetBodyTag", kNullTag)
                                                                  : feature.producedBodyTags.front();
            if (feature.kind == FeatureKind::Pattern) {
                std::vector<SafeTag> sources = params.value("featureTags",std::vector<SafeTag>{});
                const SafeTag source = params.value("sourceFeatureTag",kNullTag);
                if (source != kNullTag) sources.push_back(source);
                if (params.value("patternScope",sources.empty() ? std::string("body") : std::string("feature")) != "feature") continue;
                if (sources.empty() && feature.topoRefs.empty() && !params.contains("faceIndices")) {
                    for (SafeTag tag : feature.parentTags) if (tag!=params.value("targetBodyTag",kNullTag)) sources.push_back(tag);
                }
                std::sort(sources.begin(),sources.end());
                sources.erase(std::unique(sources.begin(),sources.end()),sources.end());
                if (std::ranges::none_of(sources, [&](SafeTag tag) { return seeds.contains(tag); })) continue;
                PatternParams pattern;
                pattern.type = static_cast<PatternParams::Type>(params.value("patternType",0));
                auto count = [&](const char* key, int fallback) {
                    const double n = number(key, fallback);
                    return n >= 1 && n <= std::numeric_limits<int>::max() ? int(n) : 1;
                };
                size_t instances = 1;
                switch (pattern.type) {
                case PatternParams::Type::Linear:
                    pattern.count1 = count("count1", 3);
                    pattern.count2 = count("count2", 1);
                    pattern.dir1 = params.value("dir1", pattern.dir1);
                    pattern.dir2 = params.value("dir2", pattern.dir2);
                    pattern.pitch1Mm = number("pitch1Mm", 30);
                    pattern.pitch2Mm = number("pitch2Mm", 30);
                    instances = size_t(pattern.count1) * pattern.count2;
                    break;
                case PatternParams::Type::Circular:
                    pattern.circularCount = count("circularCount", 6);
                    pattern.axisOrigin = params.value("axisOrigin", pattern.axisOrigin);
                    pattern.axisDir = params.value("axisDir", pattern.axisDir);
                    pattern.spanAngleDeg = number("spanAngleDeg", 360);
                    instances = pattern.circularCount;
                    break;
                case PatternParams::Type::AlongCurve:
                    pattern.pathCount = count("pathCount", 5);
                    pattern.alignToCurveTangent = params.value("alignToCurveTangent", true);
                    if (const auto* path = part.findBody(params.value("pathTag", kNullTag)))
                        pattern.pathWireOrEdge = path->brep;
                    instances = pattern.pathCount;
                    break;
                }
                // Bound expansion by the actual result topology, not unchecked document counts.
                const auto* host = part.findBody(body);
                std::vector<RigidTransform> placements;
                const size_t edgeCount = host ? size_t(host->brep.edgeCount()) : 0;
                if (locate && instances <= edgeCount)
                    placements = ModelingOps::computePatternTransforms(pattern);
                for (SafeTag tag : sources) {
                    const auto it=seeds.find(tag);
                    if (it==seeds.end()) continue;
                    auto& seed = it->second;
                    // Independent patterns reference the original drill, not
                    // the accumulated copies of preceding patterns.
                    const auto original = seed.seedCount;
                    if ((instances - 1) > (std::numeric_limits<size_t>::max() - seed.count) / original) continue;
                    seed.count += (instances - 1) * original;
                    if (seed.count > edgeCount) continue;
                    for (size_t j = 1; j < placements.size(); ++j) {
                        for (size_t k = 0; k < original; ++k) {
                            const auto axis = seed.axes[k];
                            seed.axes.push_back({placements[j].applyPoint(axis.center),
                                                 placements[j].applyVector(axis.direction)});
                        }
                    }
                }
                continue;
            }
            if (feature.kind == FeatureKind::HelicalThread) {
                double defaultDiameter = 12.0;
                if (!params.contains("csys") && !feature.topoRefs.empty()) {
                    const auto& ref = feature.topoRefs.front();
                    if (ref.surfKind == AnalyticSurfaceKind::Cylinder && ref.radius>0) defaultDiameter = 2*ref.radius;
                }
                const double nominal = number("nominalDiaMm",defaultDiameter), pitch = number("pitchMm",1.75);
                const auto spec = StandardsDb::findClosestMetricCoarse(nominal);
                if (!matches(nominal) && !matches(nominal-1.08253175*pitch) &&
                    !matches(nominal-pitch) && !(std::abs(spec.nominalDiaMm-nominal)<0.01 && matches(spec.tapDrillDiaMm))) continue;
                std::string designation = "M" + formatCleanNum(nominal);
                if (std::abs(pitch-spec.pitchMm)>0.001) designation += "×" + formatCleanNum(pitch);
                const bool cylinderRef = !params.contains("csys") && !feature.topoRefs.empty() &&
                                         feature.topoRefs.front().surfKind == AnalyticSurfaceKind::Cylinder;
                const bool internal = params.value("internalThread", locate && cylinderRef);
                const std::string fit = params.value("threadToleranceClass",std::string(internal ? "6H" : "6g"));
                const std::string label = designation + "-" + fit + (internal ? " ↧" : " 长") + formatCleanNum(number("lengthMm",20));
                DrillAxis axis{{}, {0,0,1}};
                if (cylinderRef) {
                    const auto& ref = feature.topoRefs.front();
                    axis = {ref.centroid, ref.direction};
                } else if (params.contains("csys")) {
                    const auto& frame = params.at("csys");
                    axis = {frame.value("origin", Vec3{}), frame.value("zAxis", Vec3{0,0,1})};
                }
                seeds[feature.tag] = {label,body,true,!internal,{axis}};
                continue;
            }
            const auto type = static_cast<HoleType>(params.value("holeType",0));
            const double dia = number("diameterMm",10);
            std::string label;
            bool match = matches(dia);
            if (type == HoleType::TappedMetric) {
                const std::string designation = params.value("threadDesignation",std::string("M8"));
                double nominal = dia, pitch = 0;
                if (!designation.empty() && !StandardsDb::parseMetricThread(designation, nominal, pitch)) continue;
                if (designation.empty()) {
                    pitch = number("threadPitchMm", 1.25);
                } else if (pitch == 0) {
                    // Match ModelingOps' legacy rounded and miniature hole records.
                    const bool roundedCustom = dia != std::trunc(dia) && nominal == std::trunc(nominal) &&
                                               std::abs(dia - nominal) <= 0.5;
                    if (roundedCustom || (dia < 3 && designation == "M8")) nominal = dia;
                    pitch = number("threadPitchMm", 1.25);
                    const auto coarse = StandardsDb::findClosestMetricCoarse(nominal);
                    if (nominal < 3 && pitch == 1.25 && std::abs(coarse.nominalDiaMm - nominal) < 1e-9)
                        pitch = coarse.pitchMm;
                }
                const auto spec = StandardsDb::findThread("M"+formatCleanNum(nominal)+"x"+formatCleanNum(pitch));
                match = (match && params.contains("diameterMm")) || matches(nominal) || matches(nominal-1.08253175*pitch) ||
                        (std::abs(nominal-spec.nominalDiaMm)<0.01 && std::abs(pitch-spec.pitchMm)<0.001 &&
                         (matches(spec.tapDrillDiaMm) || matches(spec.minorDiaMm)));
                label = "M"+formatCleanNum(nominal);
                if (std::abs(StandardsDb::findClosestMetricCoarse(nominal).pitchMm-pitch)>0.001)
                    label += "×"+formatCleanNum(pitch);
                label += "-" + params.value("threadToleranceClass",std::string("6H")) +
                         " ↧" + formatCleanNum(number("threadDepthMm",16));
            } else {
                label = "Φ" + formatCleanNum(dia) +
                        (params.value("throughAll",false) ? " 贯通" : " ↧" + formatCleanNum(number("depthMm",20)));
                if (type == HoleType::Counterbore) {
                    const double head = number("cboreDiameterMm",16);
                    match = match || matches(head);
                    label += " / ⌴Φ" + formatCleanNum(head) + " ↧" + formatCleanNum(number("cboreDepthMm",6));
                } else if (type == HoleType::Countersink) {
                    const double head = number("csinkDiameterMm",18);
                    match = match || matches(head);
                    label += " / ⌵Φ" + formatCleanNum(head) + "×" + formatCleanNum(number("csinkAngleDeg",90)) + "°";
                }
            }
            if (match) {
                Vec3 direction{0,0,-1}, origin{};
                if (!feature.topoRefs.empty()) {
                    const auto& ref = feature.topoRefs.front();
                    direction = -ref.direction;
                    origin = ref.hasExactPickPoint ? ref.exactPickPoint : ref.centroid;
                }
                const auto host = params.find(params.contains("targetFaceRef") ? "targetFaceRef" : "hostFace");
                if (host != params.end() && host->is_object()) {
                    direction = -host->value("direction", -direction);
                    origin = host->value(host->value("hasExactPickPoint",false) ? "exactPickPoint" : "centroid", origin);
                }
                direction = params.value("axisDirection", direction);
                HoleSpec drill{label, body};
                for (Vec3 center : params.value("centers", std::vector<Vec3>{}))
                    drill.axes.push_back({center, direction});
                if (drill.axes.empty()) drill.axes.push_back({origin, direction});
                drill.seedCount = drill.count = drill.axes.size();
                seeds[feature.tag] = std::move(drill);
            }
        } catch (const nlohmann::json::exception&) {
            continue;
        }
    }
    return seeds;
}
} // namespace

std::string DraftingEngine::buildHoleAndThreadCalloutText(const PartDocument* part, double radius) {
    if (!std::isfinite(radius) || radius <= 0) return {};
    const std::string diameterOnly = "Φ" + formatCleanNum(2 * radius);
    if (!part) return diameterOnly;
    std::map<std::string, size_t> holes, threads;
    for (const auto& [tag, spec] : matchingHoleSpecs(*part, 2 * radius, false)) {
        if (spec.external) continue;
        (spec.helical ? threads : holes)[spec.label] += spec.count;
    }
    // A radius shared by unlike features cannot identify a manufacturing specification.
    if (holes.size() + threads.size() != 1) return diameterOnly;
    const auto& candidates = threads.empty() ? holes : threads;
    const auto& [label,count] = *candidates.begin();
    return (count > 1 ? std::to_string(count) + "×" : "") + label;
}

std::string DraftingEngine::buildHoleAndThreadCalloutText(const PartDocument* part, const DraftingView& view,
                                                          const ProjectedLine2D& picked) {
    const double diameter = 2 * picked.arcRadiusModelMm;
    if (!picked.isCircleOrArc || !(diameter > 0) || !std::isfinite(diameter)) return {};
    const std::string plain = "Φ" + formatCleanNum(diameter);
    if (!part || view.orientation == StandardViewOrientation::SheetMetalFlatPattern) return plain;
    constexpr double tol = 0.01; // model mm, independent of sheet zoom and view scale
    const double paperTol = tol * std::max(view.scale, 1e-9);
    const auto* source = picked.sourceBodyTag ? part->findBody(picked.sourceBodyTag) : nullptr;
    if (!picked.sourceBodyTag) {
        for (const auto& candidate : part->activeBodies()) {
            if (candidate.isCurve || candidate.isSheet || candidate.brep.isNull()) continue;
            if (source) return plain;
            source = &candidate;
        }
    }
    if (!source || source->isSheet || source->isCurve) return plain;
    const auto specs = matchingHoleSpecs(*part, diameter, true);

    // A full cylinder's centroid lies on its axis. Use a surface sample for
    // the radial normal test, and keep the classification tied to each rim.
    enum class Wall { Unknown, Bore, Boss };
    std::unordered_map<int, Wall> walls;
    {
        const auto& body = source->brep;
        for (int f = 1; f <= body.faceCount(); ++f) {
            const auto face = body.inspectFaceFast(f);
            if (face.kind != AnalyticSurfaceKind::Cylinder && face.kind != AnalyticSurfaceKind::Cone) continue;
            const double inward = (face.localFrame.origin - face.samplePoint).dot(face.outwardNormal);
            if (std::abs(inward) < 1e-8) continue;
            for (int edge : body.faceBoundaryEdges(f)) {
                auto& wall = walls[edge];
                if (wall == Wall::Unknown || inward < 0) wall = inward > 0 ? Wall::Bore : Wall::Boss;
            }
        }
    }

    // Source edge indices refer to the original part, including when a rigid
    // assembly occurrence is rotated or a detail view has clipped the rim.
    // For unbound part edges use the same projection origin as HLR.
    std::optional<HLRAlgo_Projector> projector;
    auto wallAt = [&](const ProjectedLine2D& line) {
        const auto it = walls.find(line.sourceEdgeIndex);
        return it == walls.end() ? Wall::Unknown : it->second;
    };
    auto specAt = [&](const ProjectedLine2D& line, bool external) -> std::string {
        std::optional<EdgeInspectionInfo> rim;
        Wall wall = Wall::Unknown;
        if (line.sourceEdgeIndex > 0 && line.sourceEdgeIndex <= source->brep.edgeCount()) {
            const auto edge = source->brep.inspectEdge(line.sourceEdgeIndex);
            if (edge.kind != AnalyticCurveKind::Circle || std::abs(edge.radius - line.arcRadiusModelMm) > 1e-5)
                return {};
            rim = edge;
            wall = wallAt(line);
            if ((wall == Wall::Boss) != external) return {};
        }
        auto onAxis = [&](const DrillAxis& axis) {
            const Vec3 dir = axis.direction.normalized();
            if (rim) {
                return dir.cross(rim->axisDir).lengthSq() < 1e-10 &&
                       (axis.center - rim->centerPt).cross(dir).lengthSq() <= tol*tol;
            }
            if (line.sourceCompTag || view.orientation == StandardViewOrientation::DetailMagnified) return false;
            if (!projector) {
                const auto bounds = partInput(*part).bounds;
                if (!bounds.valid()) return false;
                projector.emplace(buildViewProjectorAx2(view.orientation, bounds.center(), view.sectionPlane));
                projector->Scaled(true);
            }
            const Vec2 p = projectPointWithProjector(*projector, axis.center);
            if ((projectPointWithProjector(*projector, axis.center + dir) - p).lengthSq() > 1e-10) return false;
            const Vec2 target = view.modelToSheetPoint(p) - view.sheetPositionMm;
            return (target - line.arcCenterLocalMm).lengthSq() <= paperTol*paperTol;
        };
        const HoleSpec* best = nullptr;
        bool ambiguous = false;
        for (const auto& [tag, spec] : specs) {
            if (spec.external != external || (spec.body && spec.body != source->bodyTag) ||
                !std::ranges::any_of(spec.axes, onAxis)) continue;
            // A separate internal thread supersedes its pilot drill at this axis only.
            if (!best || (spec.helical && !best->helical)) {
                best = &spec;
                ambiguous = false;
            } else if (spec.helical == best->helical && spec.label != best->label) {
                ambiguous = true;
            }
        }
        if (ambiguous) return {};
        if (best) return best->label;
        // Imported bores have no feature history. Exclude open fillet arcs.
        return wall == Wall::Bore && rim && rim->closed ? plain : std::string{};
    };

    // An actual external thread may be labeled individually, but a pin
    // must never contribute to the hole population.
    if (wallAt(picked) == Wall::Boss) return specAt(picked, true);
    const std::string label = specAt(picked, false);
    if (label.empty()) return plain;
    std::vector<Vec2> centers{picked.arcCenterLocalMm};
    for (const auto& line : view.lines) {
        if (!line.isCircleOrArc || line.role != Layer::VisibleOuter ||
            line.sourceCompTag != picked.sourceCompTag || line.sourceBodyTag != picked.sourceBodyTag ||
            std::abs(2 * line.arcRadiusModelMm - diameter) > 0.015) continue;
        if (std::ranges::any_of(centers, [&](Vec2 c) {
                return (c - line.arcCenterLocalMm).lengthSq() <= paperTol*paperTol;
            })) continue;
        if (specAt(line, false) == label) centers.push_back(line.arcCenterLocalMm);
    }
    return (centers.size() > 1 ? std::to_string(centers.size()) + "×" : "") + label;
}

namespace {
struct ViewArea {
    double x0, y0, x1, y1;
};

ViewArea availableViewArea(const DrawingSheet& sheet, size_t rowCount) {
    const auto paper = sheet.paperDimensionsMm();
    const double margin = paper.x > 450 ? 10 : 5;
    const double bom = rowCount == 0 ? 0 : 8.0 + 7.0 * rowCount;
    const double requirements = sheet.titleBlock.technicalRequirements.empty() ? 0 :
        14.0 + 5.5 * sheet.titleBlock.technicalRequirements.size();
    const double bottom = margin + 56 + bom + requirements;
    if (bottom + 45 < paper.y-margin)
        return {30, bottom+5, paper.x-margin-5, paper.y-margin-5};
    // Long assembly parts lists can occupy the right side all the way up.
    const double titleWidth = std::min(180.0, paper.x-35-margin);
    const double right = paper.x-margin-titleWidth;
    return {27, margin+requirements+5, right-2, paper.y-margin-5};
}

// Scale using measured extents on both sides of the common projection origin.
// Looking at just width and height underestimates asymmetric parts.
double fitFactor(const DraftingView& view, double width, double height) {
    const auto& box = view.localBounds2D;
    if (!box.valid()) return 1.0;
    const double w = std::max({0.01, std::abs(box.minPt.x), std::abs(box.maxPt.x)}) * 2;
    const double h = std::max({0.01, std::abs(box.minPt.y), std::abs(box.maxPt.y)}) * 2;
    return std::min({1.0, std::max(1.0,width)/w, std::max(1.0,height)/h});
}

double fittingScale(double requested, double limit) {
    if (requested > 0 && requested <= limit) return requested;
    for (double scale : {5.,4.,3.,2.,1.5,1.,0.75,2./3,0.5,0.4,1./3,0.25,0.2,1./6,0.125,0.1})
        if (scale <= limit) return scale;
    return 1.0 / std::ceil(1.0 / std::max(1e-9,limit));
}

void scaleView(DraftingView& view, double factor) {
    if (factor >= 1.0) return;
    view.projectionKey.reset();
    view.scale *= factor;
    for (auto& line : view.lines) {
        for (auto& p : line.polylinePaperMm) p = p*factor;
        line.arcCenterLocalMm = line.arcCenterLocalMm*factor;
    }
    for (auto& note : view.viewNotes) note.first = note.first*factor;
    updateViewLocalBounds(view);
}

void rebindBalloons(DrawingSheet& sheet, const std::vector<BomRow>& oldRows, bool regenerate) {
    for (auto& symbol : sheet.symbols) {
        if (symbol.kind != DraftingSymbolKind::BalloonCallout || (symbol.autoBalloon && regenerate)) continue;
        const auto old = std::find_if(oldRows.begin(), oldRows.end(), [&](const auto& row) {
            return symbol.balloonPrototypeKey.empty() ? row.itemNumber == symbol.balloonNumber
                                                      : row.prototypeKey == symbol.balloonPrototypeKey;
        });
        if (old != oldRows.end()) symbol.balloonPrototypeKey = old->prototypeKey;
        const auto match = std::find_if(sheet.bomRows.begin(),sheet.bomRows.end(),[&](const auto& row) {
            if (symbol.balloonPrototypeKey.empty()) return row.itemNumber == symbol.balloonNumber;
            if (row.prototypeKey == symbol.balloonPrototypeKey) return true;
            // A change in stock size changes the signature, but occurrences
            // keep their tags. An unrelated row must not inherit the balloon.
            if (old == oldRows.end()) return false;
            return std::any_of(old->componentTags.begin(),old->componentTags.end(),[&](SafeTag tag) {
                return std::find(row.componentTags.begin(),row.componentTags.end(),tag) != row.componentTags.end();
            });
        });
        if (match == sheet.bomRows.end()) {
            if (symbol.autoBalloon || !symbol.balloonPrototypeKey.empty()) {
                symbol.balloonNumber = 0;
                symbol.text = "?";
            }
            continue;
        }
        symbol.balloonPrototypeKey = match->prototypeKey;
        symbol.balloonNumber = match->itemNumber;
        symbol.text = std::to_string(match->itemNumber);
    }
    std::erase_if(sheet.symbols, [&](const auto& symbol) {
        return symbol.kind == DraftingSymbolKind::BalloonCallout && symbol.autoBalloon &&
               (regenerate || symbol.balloonNumber <= 0);
    });
}
} // namespace

void DraftingEngine::updateSheetFromAssembly(
    DrawingSheet& sheet, const AssemblyDocument& assy, bool generateAutoBalloons) {
    drafting_detail::bindSource(sheet, assy);
    const auto instances = designOccurrences(assy);
    const auto input = assemblyInput(instances);
    std::vector<BomRow> previous;
    previous.swap(sheet.bomRows);

    // Cache local measurements once per prototype. The lowest occurrence tag
    // disambiguates distinct in-memory prototypes with identical names and
    // stock signatures without storing a process address in a drawing or CSV.
    std::unordered_map<const PartDocument*, SafeTag> firstTag;
    for (const auto& c : assy.components()) {
        if (!c.part) continue;
        auto [it, inserted] = firstTag.try_emplace(c.part.get(), c.instanceTag);
        if (!inserted) it->second = std::min(it->second, c.instanceTag);
    }
    std::unordered_map<const PartDocument*, Prototype> prototypes;
    std::unordered_map<std::string, size_t> rowIndex;
    std::unordered_map<std::string, Vec3> visibleCenters;
    for (const auto& item : instances) {
        const auto& comp = item.comp;
        auto [it, inserted] = prototypes.try_emplace(comp.part.get());
        auto& prototype = it->second;
        if (inserted) {
            prototype = measurePrototype(*comp.part);
            prototype.row.prototypeKey += "-" + std::to_string(firstTag.at(comp.part.get()));
        }
        if (comp.isSubAssemblyNode && !prototype.bounds.valid()) continue;
        const auto& key = prototype.row.prototypeKey;
        auto [index, added] = rowIndex.try_emplace(key, sheet.bomRows.size());
        if (added) {
            auto row = prototype.row;
            row.itemNumber = static_cast<int>(sheet.bomRows.size()) + 1;
            row.partNumber = "RG-" + std::to_string(100 + row.itemNumber);
            if (row.partName.empty()) row.partName = comp.instanceName;
            sheet.bomRows.push_back(std::move(row));
        }
        auto& row = sheet.bomRows[index->second];
        row.componentTags.push_back(comp.instanceTag);
        row.quantity = static_cast<int>(row.componentTags.size());
        row.totalMassKg = row.quantity * row.unitMassKg;
        if (item.visible && prototype.bounds.valid())
            visibleCenters.try_emplace(key, item.pose.applyPoint(prototype.bounds.center()));
    }
    double total = 0;
    for (const auto& row : sheet.bomRows) total += row.totalMassKg;
    if (!assy.name().empty() &&
        (sheet.titleBlock.drawingTitle.empty() || sheet.titleBlock.drawingTitle == "机械零件工程图"))
        sheet.titleBlock.drawingTitle = assy.name() + " 装配图";
    sheet.titleBlock.materialText = sheet.bomRows.size() == 1 ? sheet.bomRows.front().materialName : "组合件";
    sheet.titleBlock.massText = massLabel(total);

    const bool createView = sheet.views.empty() && !input.bodies.empty();
    const auto area = availableViewArea(sheet, sheet.bomRows.size());
    if (createView) {
        DraftingView view;
        view.viewId = 1;
        view.name = "装配主视图";
        view.orientation = StandardViewOrientation::Isometric;
        view.sheetPositionMm = {(area.x0+area.x1)*0.5, (area.y0+area.y1)*0.5};
        sheet.views.push_back(std::move(view));
    }
    regenerateViews(sheet, input, nullptr);
    rebindBalloons(sheet, previous, generateAutoBalloons);
    if (sheet.views.empty()) return;
    auto& view = sheet.views.front();
    if (createView) {
        scaleView(view, fittingScale(1.0,fitFactor(view,area.x1-area.x0-44,area.y1-area.y0-44)));
        sheet.titleBlock.scaleText = formatScaleRatio(view.scale);
    }
    if (!generateAutoBalloons || view.lines.empty()) return;
    std::unordered_set<std::string> ballooned;
    SafeTag nextId = 5000;
    for (const auto& symbol : sheet.symbols) {
        nextId = std::max(nextId, symbol.id+1);
        if (symbol.kind == DraftingSymbolKind::BalloonCallout && symbol.ownerViewId == view.viewId)
            ballooned.insert(symbol.balloonPrototypeKey);
    }
    const gp_Ax2 ax = buildViewProjectorAx2(view.orientation, input.bounds.center(), view.sectionPlane);
    HLRAlgo_Projector projector(ax);
    projector.Scaled(true);
    const Vec3 size = view.localBounds2D.size();
    const double rx = std::max(28.0, size.x*0.5 + 18);
    const double ry = std::max(24.0, size.y*0.5 + 18);
    for (const auto& row : sheet.bomRows) {
        if (ballooned.contains(row.prototypeKey)) continue;
        const auto center = visibleCenters.find(row.prototypeKey);
        if (center == visibleCenters.end()) continue;
        const auto attach = view.modelToSheetPoint(projectPointWithProjector(projector,center->second));
        const Vec2 local = attach - view.sheetPositionMm;
        const double angle = local.lengthSq() < 4.0 ? 2*kPi*(row.itemNumber-1)/sheet.bomRows.size()+0.4
                                                   : std::atan2(local.y,local.x)+0.12*(row.itemNumber-1);
        DraftingSymbol2D balloon;
        balloon.id = nextId++;
        balloon.ownerViewId = view.viewId;
        balloon.kind = DraftingSymbolKind::BalloonCallout;
        balloon.attachSheetMm = attach;
        balloon.elbowSheetMm = view.sheetPositionMm + Vec2{rx*std::cos(angle),ry*std::sin(angle)};
        balloon.balloonNumber = row.itemNumber;
        balloon.text = std::to_string(row.itemNumber);
        balloon.balloonPrototypeKey = row.prototypeKey;
        balloon.autoBalloon = true;
        sheet.symbols.push_back(std::move(balloon));
    }
}

void DraftingEngine::createStandardThreeViewsAndIso(
    DrawingSheet& sheet,
    const PartDocument& part,
    double scale,
    bool includeSectionAA) {
    sheet.views.clear();
    const bool third = sheet.thirdAngleProjection || sheet.standard == DrawingStandard::ASME;
    const auto input = partInput(part);
    const auto hatch = hatchPatternForMaterial(part.material());
    const Vec3 size = input.bounds.size();
    // One BOM row is generated by updateSheetFromPart. Reserve its actual
    // height before laying out views, including the notes above the table.
    const auto area = availableViewArea(sheet, 1);
    const double col = (area.x1-area.x0)/3;
    const double row = (area.y1-area.y0)/2;
    const double x = area.x0 + col*0.5;
    const double frontY = area.y0 + row*(third ? 0.5 : 1.5);
    const double topY = area.y0 + row*(third ? 1.5 : 0.5);
    const double width = col - (includeSectionAA ? 20 : 10);
    const double height = row - 14;
    // Pre-fit the orthographic extents before generating paper-pitch hatches.
    const double maxScale = std::min(width/std::max({0.01,size.x,size.y}),
                                     height/std::max({0.01,size.z,size.y}));
    const double initial = fittingScale(scale, maxScale);
    auto addView = [&](const char* name, StandardViewOrientation orientation, SafeTag parent,
                       Vec2 position) -> DraftingView& {
        auto& view = sheet.views.emplace_back();
        view.viewId = sheet.views.size();
        view.name = name;
        view.orientation = orientation;
        view.parentViewId = parent;
        view.sheetPositionMm = position;
        view.scale = initial;
        view.hatchPattern = hatch;
        return view;
    };
    using View = StandardViewOrientation;
    addView("主视图", View::Front, 0, {x,frontY});
    addView("俯视图", View::Top, 1, {x,topY});
    addView(third ? "右视图" : "左视图", third ? View::Right : View::Left, 1, {x+col,frontY});
    auto& iso = addView("正等轴测图", View::Isometric, 0, {x+2*col,area.y0+row});
    iso.showHiddenLines = false;
    iso.showAutoCenterlines = false;
    if (includeSectionAA) {
        auto& section = addView("全剖视图 A-A", View::SectionAA, 2, {x+col,topY});
        if (hatch == HatchPatternKind::CastIron) section.hatchPitchMm = 2.2;
        section.sectionPlane.origin = input.bounds.center();
        section.sectionPlane.xAxis = {1,0,0};
        section.sectionPlane.yAxis = {0,0,1};
        section.sectionPlane.zAxis = {0,-1,0};
    }
    updateSheetFromPart(sheet,part);
    // Check the actual HLR extents, including centerline overruns. Retain
    // one scale across views and regenerate hatches at their paper pitch.
    auto fit = [&] {
        double factor = 1;
        for (const auto& view : sheet.views) {
            const bool isoView = view.orientation == View::Isometric;
            factor = std::min(factor, fitFactor(view, isoView ? col-10 : width,
                                                isoView ? 2*row-14 : height));
        }
        return factor;
    };
    const double factor = fit();
    if (factor < 1) {
        for (auto& view : sheet.views) view.scale = fittingScale(initial, initial*factor);
        regenerateViews(sheet,input,&part);
        const double remaining = fit();
        if (remaining < 1) {
            const auto before = viewFrames(sheet);
            for (auto& view : sheet.views) scaleView(view,remaining);
            sheet.titleBlock.scaleText = formatScaleRatio(sheet.views.front().scale);
            refreshDimensions(sheet,input,before);
        }
    }
    if (includeSectionAA) {
        const auto& top = sheet.views[1];
        const double half = std::min(col/2-6, std::max(18.0, top.localBounds2D.size().x*0.5+4));
        sheet.views.back().sectionCutLineSheetMm = {{x-half,topY},{x+half,topY}};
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

    const double safeScale = std::max(1e-9, targetView->scale);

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

namespace {
// A buffered output stream lets the exporters keep numeric formatting and
// stream large drawings without duplicating the entire file in memory.
class AtomicOutput final : private std::streambuf {
    QSaveFile file;
    char buffer[16384];
    int sync() override {
        const auto size = pptr() - pbase();
        if (size && file.write(pbase(), size) != size) return -1;
        setp(buffer, buffer + sizeof(buffer));
        return 0;
    }
    int_type overflow(int_type c) override {
        if (sync() != 0) return traits_type::eof();
        if (!traits_type::eq_int_type(c, traits_type::eof())) sputc(traits_type::to_char_type(c));
        return traits_type::not_eof(c);
    }
public:
    std::ostream out{this};
    explicit AtomicOutput(const std::string& path) : file(QString::fromStdString(path)) {
        setp(buffer, buffer + sizeof(buffer));
        out.imbue(std::locale::classic());
    }
    bool open(std::string* error) {
        if (file.open(QIODevice::WriteOnly)) return true;
        if (error) *error = file.errorString().toStdString();
        return false;
    }
    ErrorCode commit(std::string* error) {
        if (!out.flush() || !file.commit()) {
            if (error) *error = file.errorString().toStdString();
            return ErrorCode::IoError;
        }
        if (error) error->clear();
        return ErrorCode::Ok;
    }
};
} // namespace

ErrorCode DraftingEngine::exportSheetToDxf(
    const DrawingSheet& sheet,
    const std::string& filePath,
    std::string* errorOut) {
    AtomicOutput file(filePath);
    if (!file.open(errorOut)) return ErrorCode::IoError;
    auto& out = file.out;
    out << std::fixed << std::setprecision(8);
    const Vec2 paper = sheet.paperDimensionsMm();
    const double W = paper.x;
    const double H = paper.y;

    auto writeLine = [&](const char* layer, double x1, double y1, double x2, double y2) {
        out << "0\nLINE\n100\nAcDbEntity\n8\n" << layer << "\n100\nAcDbLine"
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
        out << "0\nCIRCLE\n100\nAcDbEntity\n8\n" << layer << "\n100\nAcDbCircle"
            << "\n10\n" << cx << "\n20\n" << cy << "\n30\n0.0\n40\n" << r << "\n";
    };
    auto writeArc = [&](const char* layer, Vec2 center, double radius, double start, double end) {
        // DXF ARC always travels counterclockwise in the sheet's XY plane.
        if (end < start) std::swap(start, end);
        auto degrees = [](double radians) {
            double a = std::fmod(radians * 180 / kPi, 360.0);
            if (a < 0) a += 360;
            return a >= 360.0 - 5e-9 || a < 5e-9 ? 0.0 : a;
        };
        out << "0\nARC\n100\nAcDbEntity\n8\n" << layer << "\n100\nAcDbCircle\n10\n" << center.x
            << "\n20\n" << center.y << "\n30\n0\n40\n" << radius
            << "\n100\nAcDbArc\n50\n" << degrees(start) << "\n51\n" << degrees(end) << "\n";
    };
    auto writeProjectedArc = [&](const char* layer, const DraftingView& view, const ProjectedLine2D& line) {
        const Vec2 center = view.sheetPositionMm + line.arcCenterLocalMm;
        const double radius = line.arcRadiusModelMm * view.scale;
        if (!(radius > 1e-8) || !std::isfinite(radius) ||
            !std::isfinite(center.x) || !std::isfinite(center.y)) return false;
        const auto& pts = line.polylinePaperMm;
        if (!line.isCircleOrArc && pts.size() < 3) return false;
        // Unmarked strokes require exact radius agreement. A clipped analytic
        // stroke may have endpoints on chords, but its interior is still exact.
        for (size_t i = 0; i < pts.size(); ++i) {
            const bool clippedEnd = line.isCircleOrArc && (i == 0 || i + 1 == pts.size());
            const double tolerance = clippedEnd ? std::max(0.011, radius * 0.0022) : 1e-6 * std::max(1.0, radius);
            if (!(std::abs((pts[i] - line.arcCenterLocalMm).length() - radius) <= tolerance)) return false;
        }
        auto [start, end] = sampledArcAngles(line);
        // With only endpoints, the chord alone cannot distinguish the major
        // from the minor arc. Trust metadata only when both ends still agree.
        if (pts.size() == 2 && line.startAngleRad != line.endAngleRad &&
            std::abs(line.endAngleRad - line.startAngleRad) <= 2*kPi + 1e-9 &&
            std::abs(std::remainder(line.startAngleRad - start, 2*kPi)) < 1e-9 &&
            std::abs(std::remainder(line.endAngleRad - end, 2*kPi)) < 1e-9) {
            start = line.startAngleRad;
            end = line.endAngleRad;
        }
        if (!std::isfinite(start) || !std::isfinite(end)) return false;
        const double span = std::abs(end - start);
        if (std::abs(span - 2*kPi) < 1e-9 || (pts.empty() && span == 0)) {
            writeCircle(layer, center.x, center.y, radius);
        } else {
            if (!(span > 1e-10 && span < 2*kPi)) return false;
            // Unsampled legacy arcs store CCW endpoint angles, possibly across zero.
            if ((pts.empty() || (pts.size() == 2 && end - start < -kPi)) && end < start) end += 2*kPi;
            writeArc(layer, center, radius, start, end);
        }
        return true;
    };
    auto writeText = [&](const char* layer, double x, double y, double height, const std::string& txt) {
        if (txt.empty()) return;
        out << "0\nTEXT\n100\nAcDbEntity\n8\n" << layer << "\n100\nAcDbText"
            << "\n10\n" << x << "\n20\n" << y << "\n30\n0.0"
            << "\n40\n" << height << "\n1\n" << sanitizeDxfText(txt) << "\n";
    };
    auto writePolyline = [&](const char* layer, const std::vector<Vec2>& pts, const Vec2& offset) {
        if (pts.size() < 2) return;
        if (pts.size() == 2) {
            writeLine(layer, offset.x + pts[0].x, offset.y + pts[0].y, offset.x + pts[1].x, offset.y + pts[1].y);
            return;
        }
        out << "0\nLWPOLYLINE\n100\nAcDbEntity\n8\n" << layer << "\n100\nAcDbPolyline"
            << "\n90\n" << pts.size() << "\n70\n0\n";
        for (const Vec2& p : pts) {
            out << "10\n" << (offset.x + p.x) << "\n20\n" << (offset.y + p.y) << "\n";
        }
    };

    // HEADER
    out << "0\nSECTION\n2\nHEADER\n"
        << "9\n$ACADVER\n1\nAC1021\n"
        << "9\n$LASTSAVEDBY\n1\nRuGong\n9\n$PROJECTNAME\n1\n" << brand::kProductEn << " " << brand::version()
        << " (C) 2026 " << brand::kStudioEn << "\n"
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
    writeText("TEXT", tbX + 3.0, tbY + 36.0, 2.6, drafting_detail::stageText(sheet) +
              ((sheet.thirdAngleProjection || sheet.standard == DrawingStandard::ASME) ? "  第三角投影" : "  第一角投影"));
    writeText("TEXT", tbX + 3.0, tbY + 22.5, 2.6, "设计: " + sheet.titleBlock.designer + "  " + drafting_detail::issueDate(sheet));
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
                 << std::setprecision(8) << row.unitMassKg << " | " << row.totalMassKg;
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
            if (!writeProjectedArc(layer, view, line)) {
                writePolyline(layer, line.polylinePaperMm, view.sheetPositionMm);
            }
        }
        for (const auto& [np, ntxt] : view.viewNotes) {
            writeText("TEXT", view.sheetPositionMm.x + np.x, view.sheetPositionMm.y + np.y, 2.5, ntxt);
        }
    }

    auto writeAnnotation = [&](const drafting_detail::AnnotationGeometry& g) {
        for (const auto& stroke : g.strokes) writePolyline("DIMENSIONS", stroke, {});
        if (g.arc) {
            const auto& arc = *g.arc;
            writeArc("DIMENSIONS", arc.center, arc.radius, arc.startRad, arc.startRad + arc.sweepRad);
        }
        for (const auto& [p,label] : g.labels) writeText("TEXT",p.x,p.y,3.2,label);
    };
    // Dimensions
    for (const DraftingDimension2D& dim : sheet.dimensions) {
        if (auto g = drafting_detail::annotationGeometry(dim)) { writeAnnotation(*g); continue; }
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
            const Vec2 mid = dim.textSheetMm + eDir * 1.2;
            writeText("TEXT", mid.x - 4.0, mid.y, 3.0, lbl);
        }
    }

    // Symbols (GD&T, Roughness, Balloons, Datums)
    for (const DraftingSymbol2D& sym : sheet.symbols) {
        if (auto g = drafting_detail::annotationGeometry(sym)) { writeAnnotation(*g); continue; }
        switch (sym.kind) {
        case DraftingSymbolKind::BalloonCallout:
            writeLine("DIMENSIONS", sym.attachSheetMm.x, sym.attachSheetMm.y, sym.elbowSheetMm.x, sym.elbowSheetMm.y);
            writeCircle("DIMENSIONS", sym.elbowSheetMm.x, sym.elbowSheetMm.y, 3.6);
            writeText("TEXT", sym.elbowSheetMm.x - 1.2, sym.elbowSheetMm.y - 1.4, 3.0, sym.balloonNumber > 0 ? std::to_string(sym.balloonNumber) : "?");
            break;
        case DraftingSymbolKind::FeatureControlFrame:
            writeLine("DIMENSIONS", sym.attachSheetMm.x, sym.attachSheetMm.y, sym.elbowSheetMm.x, sym.elbowSheetMm.y);
            writeRect("DIMENSIONS", sym.elbowSheetMm.x, sym.elbowSheetMm.y - 3.2, 32.0, 6.4);
            writeText("TEXT", sym.elbowSheetMm.x + 1.2, sym.elbowSheetMm.y - 1.4, 2.8, sym.fcf.formattedSummary());
            break;
        case DraftingSymbolKind::SurfaceRoughness: {
            const Vec2 p = sym.elbowSheetMm;
            writeLine("DIMENSIONS",sym.attachSheetMm.x,sym.attachSheetMm.y,p.x,p.y);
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
    return file.commit(errorOut);
}

ErrorCode DraftingEngine::exportFlatPatternLaserDxf(
    const FlatPatternResult& flat,
    const std::string& filePath,
    std::string* errorOut) {
    return exportFlatPatternToLaserDxf(flat, filePath, errorOut);
}

ErrorCode DraftingEngine::exportFlatPatternToLaserDxf(
    const FlatPatternResult& flat, const std::string& filePath, std::string* errorOut, bool pureCuttingOnly) {
    AtomicOutput file(filePath);
    if (!file.open(errorOut)) return ErrorCode::IoError;
    auto& out = file.out;
    out << std::fixed << std::setprecision(9)
        << "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1021\n"
        << "9\n$LASTSAVEDBY\n1\nRuGong\n9\n$PROJECTNAME\n1\n" << brand::kProductEn << " " << brand::version()
        << " (C) 2026 " << brand::kStudioEn << "\n"
        << "9\n$INSUNITS\n70\n4\n9\n$MEASUREMENT\n70\n1\n0\nENDSEC\n"
        << "0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLTYPE\n100\nAcDbSymbolTable\n70\n1\n"
        << "0\nLTYPE\n100\nAcDbSymbolTableRecord\n100\nAcDbLinetypeTableRecord\n"
        << "2\nCONTINUOUS\n70\n0\n3\nSolid\n72\n65\n73\n0\n40\n0.0\n0\nENDTAB\n"
        << "0\nTABLE\n2\nLAYER\n100\nAcDbSymbolTable\n70\n" << (pureCuttingOnly ? 3 : 6) << "\n";
    auto layer = [&](const char* name, int color) {
        out << "0\nLAYER\n100\nAcDbSymbolTableRecord\n100\nAcDbLayerTableRecord\n2\n" << name
            << "\n70\n0\n62\n" << color << "\n6\nCONTINUOUS\n";
    };
    layer("0", 7);
    layer("OUTER_CUT", 7);
    layer("INNER_CUT", 3);
    if (!pureCuttingOnly) {
        layer("BEND_UP", 1);
        layer("BEND_DOWN", 5);
        layer("BEND_NOTE", 6);
    }
    out << "0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n";

    const auto finite = [](Vec2 p) { return std::isfinite(p.x) && std::isfinite(p.y); };
    bool invalid = false;
    size_t cutEntities = 0;
    auto line = [&](const char* name, Vec2 a, Vec2 b) {
        if (!finite(a) || !finite(b) || (b-a).lengthSq() <= 1e-18) {
            invalid = true;
            return;
        }
        out << "0\nLINE\n100\nAcDbEntity\n8\n" << name << "\n100\nAcDbLine"
            << "\n10\n" << a.x << "\n20\n" << a.y << "\n30\n0\n11\n" << b.x << "\n21\n" << b.y << "\n31\n0\n";
    };
    auto polyline = [&](const char* name, const std::vector<Vec2>& points) {
        if (points.size() < 3 || !std::all_of(points.begin(),points.end(),finite)) {
            invalid = true;
            return;
        }
        const size_t count = points.size() - ((points.front() - points.back()).lengthSq() < 1e-14);
        if (count < 3) { invalid = true; return; }
        ++cutEntities;
        out << "0\nLWPOLYLINE\n100\nAcDbEntity\n8\n" << name << "\n100\nAcDbPolyline\n90\n" << count << "\n70\n1\n";
        for (size_t i = 0; i < count; ++i) out << "10\n" << points[i].x << "\n20\n" << points[i].y << "\n";
    };
    for (const auto& loop : flat.analyticLoops) {
        const char* name = loop.isOuterBoundary ? "OUTER_CUT" : "INNER_CUT";
        if (loop.curves.empty()) polyline(name, loop.sampledLoopMm);
        for (const auto& c : loop.curves) {
            ++cutEntities;
            if (c.kind == FlatCurveKind::Line) {
                line(name, c.p1, c.p2);
                continue;
            }
            const bool arc = c.kind == FlatCurveKind::Arc;
            if (!(c.radiusMm > 0) || !std::isfinite(c.radiusMm) || !finite(c.center) ||
                (arc && (!std::isfinite(c.startAngleDeg) || !std::isfinite(c.endAngleDeg) ||
                         std::fmod(c.endAngleDeg - c.startAngleDeg,360.0) == 0))) {
                if (errorOut) *errorOut = "Invalid circular cut geometry";
                return ErrorCode::InvalidInput;
            }
            out << "0\n" << (arc ? "ARC" : "CIRCLE") << "\n100\nAcDbEntity\n8\n" << name
                << "\n100\nAcDbCircle\n10\n" << c.center.x << "\n20\n" << c.center.y << "\n30\n0\n40\n" << c.radiusMm << "\n";
            if (arc) {
                const auto angle = [](double a) { return std::fmod(std::fmod(a, 360.0) + 360.0, 360.0); };
                out << "100\nAcDbArc\n50\n" << angle(c.ccw ? c.startAngleDeg : c.endAngleDeg)
                    << "\n51\n" << angle(c.ccw ? c.endAngleDeg : c.startAngleDeg) << "\n";
            }
        }
    }
    if (flat.analyticLoops.empty()) {
        // Legacy contours may be emitted in arbitrary order, with multiple blanks.
        for (const auto& loop : flat.outerAndCutoutPolylinesMm) {
            if (loop.empty()) { invalid = true; continue; }
            const Vec2 p = loop.front();
            bool outer = true;
            for (const auto& other : flat.outerAndCutoutPolylinesMm) {
                if (&loop == &other || other.size() < 3) continue;
                Vec2 a = other.back();
                for (Vec2 b : other) {
                    if ((a.y > p.y) != (b.y > p.y) && p.x < a.x + (p.y-a.y)*(b.x-a.x)/(b.y-a.y))
                        outer = !outer;
                    a = b;
                }
            }
            polyline(outer ? "OUTER_CUT" : "INNER_CUT", loop);
        }
    }
    if (!pureCuttingOnly) {
        for (const auto& bend : flat.bendLines) {
            line(bend.bendAngleDeg < 0 ? "BEND_DOWN" : "BEND_UP", bend.startMm, bend.endMm);
            if (bend.callout.empty()) continue;
            const Vec2 mid = (bend.startMm + bend.endMm) * 0.5;
            out << "0\nTEXT\n100\nAcDbEntity\n8\nBEND_NOTE\n100\nAcDbText\n10\n" << mid.x
                << "\n20\n" << mid.y + 1.5 << "\n30\n0\n40\n2.5\n1\n" << sanitizeDxfText(bend.callout)
                << "\n100\nAcDbText\n";
        }
    }
    if (invalid || cutEntities == 0) {
        if (errorOut) *errorOut = "Empty or invalid laser geometry";
        return ErrorCode::InvalidInput;
    }
    out << "0\nENDSEC\n0\nEOF\n";
    return file.commit(errorOut);
}

ErrorCode DraftingEngine::exportSheetToSvg(
    const DrawingSheet& sheet,
    const std::string& filePath,
    std::string* errorOut) {
    AtomicOutput file(filePath);
    if (!file.open(errorOut)) return ErrorCode::IoError;
    auto& out = file.out;
    out << std::fixed << std::setprecision(3);
    const Vec2 paper = sheet.paperDimensionsMm();
    const double W = paper.x;
    const double H = paper.y;
    auto sy = [H](double yPaperMm) noexcept { return H - yPaperMm; };

    out << "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n"
        << "<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"" << W << "mm\" height=\"" << H
        << "mm\" viewBox=\"0 0 " << W << " " << H << "\">\n"
        << "<!-- Generated by " << brand::kProductEn << " " << brand::version() << " · " << brand::kCopyrightLine << " -->\n"
        << "<title>" << xmlEscape(sheet.titleBlock.drawingTitle) << "</title>\n"
        << "<desc>" << brand::kProductZh << " " << brand::version() << " · " << brand::kCopyrightLine << "</desc>\n"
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

    out << "  <g id=\"title-block\" font-family=\"PingFang SC, Microsoft YaHei, sans-serif\" fill=\"#11151A\">\n"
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
        << "    <text x=\"" << (tbX + 4.0) << "\" y=\"" << sy(tbY + 36.0) << "\" font-size=\"2.7\">"
        << xmlEscape(drafting_detail::stageText(sheet) + ((sheet.thirdAngleProjection || sheet.standard == DrawingStandard::ASME) ? "  第三角投影" : "  第一角投影")) << "</text>\n"
        << "    <text x=\"" << (tbX + 4.0) << "\" y=\"" << sy(tbY + 23.0) << "\" font-size=\"2.7\">"
        << xmlEscape("设计: " + sheet.titleBlock.designer + "   日期: " + drafting_detail::issueDate(sheet)) << "</text>\n"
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
        out << "  <g id=\"bom-table\" font-family=\"PingFang SC, Microsoft YaHei, sans-serif\" font-size=\"2.6\" fill=\"#11151A\">\n"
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
               << std::setprecision(8) << row.unitMassKg << "  |  " << row.totalMassKg;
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
                stroke = "#4A4740"; sw = 0.25; dash = " stroke-dasharray=\"3.0,1.5\""; break;
            case ProjectedLine2D::LayerRole::Centerline:
                stroke = "#B81D24"; sw = 0.18; dash = " stroke-dasharray=\"6.0,1.4,1.0,1.4\""; break;
            case ProjectedLine2D::LayerRole::SectionHatch:
                stroke = "#2B3036"; sw = 0.18; break;
            case ProjectedLine2D::LayerRole::BendLine:
                stroke = "#7B2CBF"; sw = 0.22; dash = " stroke-dasharray=\"4.0,1.2,1.0,1.2,1.0,1.2\""; break;
            }
            if (line.isCircleOrArc && line.polylinePaperMm.size()>2 &&
                (line.polylinePaperMm.front()-line.polylinePaperMm.back()).lengthSq()<1e-8 &&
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
                << "\" font-family=\"PingFang SC, Microsoft YaHei, sans-serif\" font-size=\"2.6\" fill=\"#151A20\" stroke=\"none\" text-anchor=\"middle\">"
                << xmlEscape(ntxt) << "</text>\n";
        }
    }
    out << "  </g>\n";

    auto writeAnnotation = [&](const drafting_detail::AnnotationGeometry& g) {
        for (const auto& stroke : g.strokes) {
            out << "    <polyline fill=\"none\" stroke=\"#0D1117\" stroke-width=\"0.25\" points=\"";
            for (Vec2 p : stroke) out << p.x << ',' << sy(p.y) << ' ';
            out << "\"/>\n";
        }
        if (g.arc) {
            const auto& arc = *g.arc;
            auto point = [&](double angle) { return arc.center + Vec2{std::cos(angle),std::sin(angle)}*arc.radius; };
            const Vec2 a = point(arc.startRad), b = point(arc.startRad+arc.sweepRad);
            out << "    <path fill=\"none\" stroke=\"#0D1117\" stroke-width=\"0.25\" d=\"M "
                << a.x << ' ' << sy(a.y) << " A " << arc.radius << ' ' << arc.radius
                << " 0 0 0 " << b.x << ' ' << sy(b.y) << "\"/>\n";
        }
        for (const auto& [p,label] : g.labels)
            out << "    <text x=\"" << p.x << "\" y=\"" << sy(p.y) << "\" font-size=\"3.2\">" << xmlEscape(label) << "</text>\n";
    };
    // Dimensions & Symbols
    out << "  <g id=\"annotations\" font-family=\"PingFang SC, Microsoft YaHei, sans-serif\" fill=\"#0D1117\">\n";
    for (const DraftingDimension2D& dim : sheet.dimensions) {
        if (auto g = drafting_detail::annotationGeometry(dim)) { writeAnnotation(*g); continue; }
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
            const Vec2 mid = dim.textSheetMm + eDir * 1.5;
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
        if (auto g = drafting_detail::annotationGeometry(sym)) { writeAnnotation(*g); continue; }
        if (sym.kind == DraftingSymbolKind::BalloonCallout) {
            out << "    <line x1=\"" << sym.attachSheetMm.x << "\" y1=\"" << sy(sym.attachSheetMm.y)
                << "\" x2=\"" << sym.elbowSheetMm.x << "\" y2=\"" << sy(sym.elbowSheetMm.y)
                << "\" stroke=\"#0D1117\" stroke-width=\"0.25\"/>\n"
                << "    <circle cx=\"" << sym.elbowSheetMm.x << "\" cy=\"" << sy(sym.elbowSheetMm.y)
                << "\" r=\"3.6\" fill=\"#FFFFFF\" stroke=\"#0D1117\" stroke-width=\"0.30\"/>\n"
                << "    <text x=\"" << sym.elbowSheetMm.x << "\" y=\"" << (sy(sym.elbowSheetMm.y) + 1.1)
                << "\" font-size=\"3.1\" font-weight=\"bold\" text-anchor=\"middle\">" << (sym.balloonNumber > 0 ? std::to_string(sym.balloonNumber) : "?") << "</text>\n";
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
    return file.commit(errorOut);
}

ErrorCode DraftingEngine::exportBomToCsv(const DrawingSheet& sheet, const std::string& filePath, std::string* errorOut) {
    QSaveFile file(QString::fromStdString(filePath));
    auto fail = [&] {
        if (errorOut) *errorOut = file.errorString().toStdString();
        return ErrorCode::IoError;
    };
    if (!file.open(QIODevice::WriteOnly)) return fail();
    auto quote = [](const std::string& value) {
        QByteArray bytes = QByteArray::fromStdString(value);
        if (bytes.contains(',') || bytes.contains('"') || bytes.contains('\r') || bytes.contains('\n')) {
            bytes.replace("\"", "\"\"");
            return '"' + bytes + '"';
        }
        return bytes;
    };
    const QByteArray header = "\xEF\xBB\xBF序号,代号/标准号,名称,材料,数量,单件质量(kg),总质量(kg),原型标识,毛坯尺寸(mm),单件体积(mm³),单件表面积(mm²)\r\n";
    if (file.write(header) != header.size()) return fail();
    for (const auto& row : sheet.bomRows) {
        const QByteArray record = QByteArray::number(row.itemNumber) + ',' + quote(row.partNumber) + ',' +
            quote(row.partName) + ',' + quote(row.materialName) + ',' + QByteArray::number(row.quantity) + ',' +
            QByteArray::number(row.unitMassKg,'g',15) + ',' + QByteArray::number(row.totalMassKg,'g',15) + ',' +
            quote(row.prototypeKey) + ',' + quote(row.blankSizeMm) + ',' +
            QByteArray::number(row.unitVolumeMm3,'g',15) + ',' + QByteArray::number(row.unitAreaMm2,'g',15) + "\r\n";
        if (file.write(record) != record.size()) return fail();
    }
    if (!file.commit()) return fail();
    if (errorOut) errorOut->clear();
    return ErrorCode::Ok;
}

namespace {
ErrorCode writePdfPages(std::span<const DrawingSheet> sheets, const std::string& path, std::string* errorOut) {
    if (sheets.empty()) {
        if (errorOut) *errorOut = "A PDF needs at least one drawing sheet";
        return ErrorCode::InvalidInput;
    }
    QSaveFile file(QString::fromStdString(path));
    auto fail = [&](const QString& reason) {
        if (errorOut) *errorOut = reason.toStdString();
        return ErrorCode::IoError;
    };
    if (!file.open(QIODevice::WriteOnly)) return fail(file.errorString());
    {
        QPdfWriter writer(&file);
        writer.setResolution(600);
        writer.setTitle(QString::fromStdString(sheets.front().titleBlock.drawingTitle));
        writer.setCreator(QStringLiteral("%1 %2 工程制图引擎 (%3) · %4")
            .arg(brand::kProductZh, brand::version(), brand::kProductEn, brand::kCopyrightLine));
        writer.setAuthor(QString::fromUtf8(brand::kAuthorZh));
        QPainter painter;
        for (const DrawingSheet& sheet : sheets) {
            const Vec2 paper = sheet.paperDimensionsMm();
            const QPageSize size(QSizeF(std::min(paper.x,paper.y),std::max(paper.x,paper.y)), QPageSize::Millimeter);
            QPageLayout layout(size, paper.x>paper.y ? QPageLayout::Landscape : QPageLayout::Portrait,
                               QMarginsF(), QPageLayout::Millimeter);
            layout.setMode(QPageLayout::FullPageMode);
            if (!writer.setPageLayout(layout)) return fail(QStringLiteral("Invalid PDF sheet layout"));
            if (painter.isActive()) {
                if (!writer.newPage()) return fail(QStringLiteral("Cannot add PDF page"));
            } else if (!painter.begin(&writer)) {
                return fail(QStringLiteral("Cannot start PDF writer"));
            }
            renderDrawingSheetToQPainter(painter, sheet, QRectF(0,0,writer.width(),writer.height()),
                                         size_t(&sheet-sheets.data())+1,sheets.size());
        }
        if (!painter.end()) return fail(QStringLiteral("Cannot finish PDF document"));
    }
    if (file.error() != QFileDevice::NoError || !file.commit()) return fail(file.errorString());
    if (errorOut) errorOut->clear();
    return ErrorCode::Ok;
}
} // namespace

ErrorCode DraftingEngine::exportSheetToPdf(const DrawingSheet& sheet, const std::string& path, std::string* errorOut) {
    return writePdfPages({&sheet,1},path,errorOut);
}

ErrorCode DraftingEngine::exportMultiSheetToPdf(const std::vector<DrawingSheet>& sheets, const std::string& path,
                                               std::string* errorOut) {
    return writePdfPages(sheets,path,errorOut);
}

} // namespace ugnx
