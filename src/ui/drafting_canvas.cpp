#include "ugnx/ui/drafting_canvas.h"

#include "ugnx/core/standards_db.h"
#include "ugnx/ui/ui_design_tokens.h"
#include "ugnx/ui/vector_icons.h"

#include <QCheckBox>
#include <QComboBox>
#include <QDate>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDoubleSpinBox>
#include <QFont>
#include <QFontMetricsF>
#include <QFormLayout>
#include <QFrame>
#include <QHBoxLayout>
#include <QInputDevice>
#include <QLabel>
#include <QKeyEvent>
#include <QMenu>
#include <QInputDialog>
#include <QLineEdit>
#include <QLinearGradient>
#include <QMouseEvent>
#include <QNativeGestureEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPlainTextEdit>
#include <QPolygonF>
#include <QSettings>
#include <QSpinBox>
#include <QStringList>
#include <QTimer>
#include <QToolButton>
#include <QVBoxLayout>
#include <QWheelEvent>

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ugnx::ui {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kActualSizePxPerMm = 3.78;
constexpr double kZoomStep = 1.25;

QString toolName(DraftingInteractiveMode mode) {
    using Mode = DraftingInteractiveMode;
    switch (mode) {
    case Mode::SelectAndMoveView: return QStringLiteral("选择");
    case Mode::PlaceBaseView: return QStringLiteral("基本视图");
    case Mode::PlaceProjectedView: return QStringLiteral("投影视图");
    case Mode::PlaceSectionViewAA: return QStringLiteral("全剖视图 A-A");
    case Mode::PlaceHalfSectionView: return QStringLiteral("半剖视图");
    case Mode::PlaceBreakOutSectionView: return QStringLiteral("局部剖视图");
    case Mode::PlaceBrokenView: return QStringLiteral("断开视图");
    case Mode::PlaceDetailView: return QStringLiteral("局部放大图");
    case Mode::AddSmartDimension: return QStringLiteral("智能尺寸");
    case Mode::AddDiameterDimension: return QStringLiteral("直径尺寸");
    case Mode::AddRadiusDimension: return QStringLiteral("半径尺寸");
    case Mode::AddAngularDimension: return QStringLiteral("角度尺寸");
    case Mode::AddChamferDimension: return QStringLiteral("倒角尺寸");
    case Mode::AddOrdinateDimension: return QStringLiteral("坐标尺寸");
    case Mode::AddHoleThreadCallout: return QStringLiteral("孔与螺纹标注");
    case Mode::AddGdtFrame: return QStringLiteral("形位公差");
    case Mode::AddDatumTriangle: return QStringLiteral("基准符号");
    case Mode::AddSurfaceRoughness: return QStringLiteral("表面粗糙度");
    case Mode::AddWeldSymbol: return QStringLiteral("焊接符号");
    case Mode::AddLeaderNote: return QStringLiteral("引线注释");
    case Mode::AddBalloon: return QStringLiteral("零件序号");
    case Mode::AddSymmetryCenterline: return QStringLiteral("对称中心线");
    case Mode::AddBoltCircleCenterline: return QStringLiteral("螺栓圆中心线");
    }
    return {};
}

QString paperFormat(const DrawingSheet& sheet) {
    QString standard;
    switch (sheet.standard) {
    case DrawingStandard::GB_T: standard = QStringLiteral("GB/T 14689"); break;
    case DrawingStandard::ISO: standard = QStringLiteral("ISO"); break;
    case DrawingStandard::ASME: standard = QStringLiteral("ASME"); break;
    }
    QString size;
    switch (sheet.size) {
    case DrawingSheetSize::A4_Landscape:
    case DrawingSheetSize::A4_Portrait: size = QStringLiteral("A4"); break;
    case DrawingSheetSize::A3_Landscape: size = QStringLiteral("A3"); break;
    case DrawingSheetSize::A2_Landscape: size = QStringLiteral("A2"); break;
    case DrawingSheetSize::A1_Landscape: size = QStringLiteral("A1"); break;
    case DrawingSheetSize::A0_Landscape: size = QStringLiteral("A0"); break;
    }
    const Vec2 mm = sheet.paperDimensionsMm();
    return QStringLiteral("%1 %2 %3×%4").arg(standard, size).arg(mm.x).arg(mm.y);
}

QRectF viewBoundsMm(const DraftingView& view, double pad) {
    const auto& bounds = view.localBounds2D;
    const Vec2 pos = view.sheetPositionMm;
    const QRectF local = bounds.valid()
        ? QRectF(QPointF(bounds.minPt.x, bounds.minPt.y), QPointF(bounds.maxPt.x, bounds.maxPt.y))
        : QRectF(-18, -18, 36, 36);
    return local.translated(pos.x, pos.y).adjusted(-pad, -pad, pad, pad);
}

bool canvasShortcut(const QKeyEvent& event) {
    const auto modifiers = event.modifiers() & ~Qt::KeypadModifier;
    if (modifiers != Qt::NoModifier && !(event.key() == Qt::Key_Plus && modifiers == Qt::ShiftModifier))
        return false;
    switch (event.key()) {
    case Qt::Key_F: case Qt::Key_1: case Qt::Key_Plus: case Qt::Key_Equal:
    case Qt::Key_Minus: case Qt::Key_Escape: return true;
    default: return false;
    }
}

std::string formatDimNumber(double val) {
    if (std::abs(val - std::round(val)) < 1e-3) {
        return std::to_string(static_cast<long long>(std::llround(val)));
    }
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2) << val;
    std::string s = oss.str();
    while (!s.empty() && s.back() == '0') {
        s.pop_back();
    }
    if (!s.empty() && s.back() == '.') {
        s.pop_back();
    }
    return s.empty() ? "0" : s;
}

std::string formatCleanTol(double val) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3) << val;
    std::string s = oss.str();
    while (!s.empty() && s.back() == '0') {
        s.pop_back();
    }
    if (!s.empty() && s.back() == '.') {
        s.pop_back();
    }
    return s.empty() ? "0" : s;
}

bool thirdAngle(const DrawingSheet& sheet) {
    return sheet.thirdAngleProjection || sheet.standard == DrawingStandard::ASME;
}

QString orientationDisplayNameZh(StandardViewOrientation orient) {
    switch (orient) {
    case StandardViewOrientation::HalfSectionAA: return QStringLiteral("半剖视图");
    case StandardViewOrientation::BreakOutSection: return QStringLiteral("局部剖视图");
    case StandardViewOrientation::BrokenShaftView: return QStringLiteral("断裂视图");
    case StandardViewOrientation::Front: return QStringLiteral("主视图");
    case StandardViewOrientation::Top: return QStringLiteral("俯视图");
    case StandardViewOrientation::Right: return QStringLiteral("右视图");
    case StandardViewOrientation::Left: return QStringLiteral("左视图");
    case StandardViewOrientation::Bottom: return QStringLiteral("仰视图");
    case StandardViewOrientation::Back: return QStringLiteral("后视图");
    case StandardViewOrientation::Isometric: return QStringLiteral("正等轴测图");
    case StandardViewOrientation::Trimetric: return QStringLiteral("斜二测轴测图");
    case StandardViewOrientation::SectionAA: return QStringLiteral("全剖视图 A-A");
    case StandardViewOrientation::DetailMagnified: return QStringLiteral("局部放大视图");
    case StandardViewOrientation::SheetMetalFlatPattern: return QStringLiteral("钣金展开图");
    }
    return QStringLiteral("工程视图");
}

double pointToSegmentDistance(const Vec2& p, const Vec2& a, const Vec2& b, Vec2* closestOut = nullptr) noexcept {
    const Vec2 ab = b - a;
    const double lenSq = ab.lengthSq();
    double t = 0.0;
    if (lenSq > 1e-12) {
        t = std::clamp((p - a).dot(ab) / lenSq, 0.0, 1.0);
    }
    const Vec2 proj = a + ab * t;
    if (closestOut) {
        *closestOut = proj;
    }
    return (p - proj).length();
}

QRectF technicalRequirementsRect(const DrawingSheet& sheet) {
    const auto paper = sheet.paperDimensionsMm();
    const double margin = paper.x > 450 ? 10.0 : 5.0;
    const double titleWidth = std::min(180.0, paper.x - 25.0 - margin - 10.0);
    const double bomHeight = sheet.bomRows.empty() ? 0.0 : 7.8 + 7.0 * sheet.bomRows.size();
    const double bomTop = margin + 56.0 + bomHeight;
    const double height = (sheet.titleBlock.technicalRequirements.size() + 1.5) * 5.4;
    const bool above = bomTop + height + 8 < margin + (paper.y - 2*margin)*0.62;
    return {above ? paper.x-margin-titleWidth+3 : 35.0, above ? bomTop+5 : margin+6, 172.0, height};
}

// A work part and its assembly can both be open while editing a bound sheet.
bool usesAssembly(const DrawingSheet* sheet, const AssemblyDocument* assembly) {
    if (sheet && (!sheet->sourceDocumentUuid.empty() || !sheet->sourceDocumentName.empty() || sheet->isAssemblySheet))
        return sheet->isAssemblySheet;
    return assembly && !assembly->components().empty();
}

std::vector<BrepBody> collectActiveModelBodies(const DrawingSheet& sheet, const PartDocument* partDoc,
                                               const AssemblyDocument* assyDoc) {
    if (usesAssembly(&sheet, assyDoc))
        return assyDoc ? drafting_detail::assemblyBodies(*assyDoc) : std::vector<BrepBody>{};
    std::vector<BrepBody> out;
    if (partDoc) {
        for (const SceneBodyObject& sb : partDoc->activeBodies()) {
            if (!sb.isCurve && !sb.brep.isNull()) {
                out.push_back(sb.brep);
            }
        }
    }
    return out;
}

void setBalloonItem(DraftingSymbol2D& sym, const DrawingSheet& sheet, int number) {
    sym.autoBalloon = false;
    sym.balloonNumber = number;
    sym.text = std::to_string(number);
    const auto row = std::find_if(sheet.bomRows.begin(), sheet.bomRows.end(),
        [number](const BomRow& b) { return b.itemNumber == number; });
    sym.balloonPrototypeKey = row == sheet.bomRows.end() ? std::string{} : row->prototypeKey;
}

void translateViewOwnedAnnotations(DrawingSheet& sheet, SafeTag viewId, const Vec2& deltaMm) {
    if (deltaMm.lengthSq() < 1e-12) {
        return;
    }
    for (DraftingDimension2D& dim : sheet.dimensions) {
        if (dim.ownerViewId == viewId) {
            dim.p1SheetMm = dim.p1SheetMm + deltaMm;
            dim.p2SheetMm = dim.p2SheetMm + deltaMm;
            dim.textSheetMm = dim.textSheetMm + deltaMm;
            if (dim.kind == Dimension2DKind::Angular) dim.angularVertexSheetMm = dim.angularVertexSheetMm + deltaMm;
        }
    }
    for (DraftingSymbol2D& sym : sheet.symbols) {
        if (sym.ownerViewId == viewId) {
            sym.attachSheetMm = sym.attachSheetMm + deltaMm;
            sym.elbowSheetMm = sym.elbowSheetMm + deltaMm;
        }
    }
}

SafeTag nextAvailableViewId(const DrawingSheet& sheet) {
    SafeTag nextId = 1;
    for (const DraftingView& v : sheet.views) {
        nextId = std::max(nextId, v.viewId + 1);
    }
    return nextId;
}

SafeTag nextAvailableDimId(const DrawingSheet& sheet) {
    SafeTag nextId = 100;
    for (const DraftingDimension2D& d : sheet.dimensions) {
        nextId = std::max(nextId, d.id + 1);
    }
    return nextId;
}

SafeTag nextAvailableSymId(const DrawingSheet& sheet) {
    SafeTag nextId = 1000;
    for (const DraftingSymbol2D& s : sheet.symbols) {
        nextId = std::max(nextId, s.id + 1);
    }
    return nextId;
}

std::string formatSignedDevMm(double devMm) {
    if (std::abs(devMm) < 1e-6) {
        return "0";
    }
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4) << std::abs(devMm);
    std::string s = oss.str();
    while (s.size() > 4 && s.back() == '0') {
        s.pop_back();
    }
    while (!s.empty() && s.back() == '0') {
        s.pop_back();
    }
    if (!s.empty() && s.back() == '.') {
        s.pop_back();
    }
    return (devMm > 0.0 ? "+" : "-") + s;
}

// ISO 286-1 / GB/T 1800.2 fallback calculator used only when StandardsDb returns !valid
IsoFitResult evaluateIsoFitWithFallback(double nominalMm, const std::string& fitCode) {
    IsoFitResult dbRes = StandardsDb::computeIsoFit(nominalMm, fitCode);
    if (dbRes.valid) {
        return dbRes;
    }
    IsoFitResult out;
    if (nominalMm <= 0.0 || nominalMm > 500.0 || fitCode.empty()) {
        return out;
    }

    static constexpr std::array<double, 13> kUpperBoundsMm = {
        3.0, 6.0, 10.0, 18.0, 30.0, 50.0, 80.0, 120.0, 180.0, 250.0, 315.0, 400.0, 500.0};
    static constexpr std::array<double, 13> kIt6Um = {6, 8, 9, 11, 13, 16, 19, 22, 25, 29, 32, 36, 40};
    static constexpr std::array<double, 13> kIt7Um = {10, 12, 15, 18, 21, 25, 30, 35, 40, 46, 52, 57, 63};
    static constexpr std::array<double, 13> kIt8Um = {14, 18, 22, 27, 33, 39, 46, 54, 63, 72, 81, 89, 97};
    static constexpr std::array<double, 13> kIt9Um = {25, 30, 36, 43, 52, 62, 74, 87, 100, 115, 130, 140, 155};

    std::size_t band = 0;
    while (band + 1 < kUpperBoundsMm.size() && nominalMm > kUpperBoundsMm[band]) {
        ++band;
    }

    auto itUm = [&](int grade) -> double {
        switch (grade) {
        case 6: return kIt6Um[band];
        case 7: return kIt7Um[band];
        case 8: return kIt8Um[band];
        case 9: return kIt9Um[band];
        default: return kIt7Um[band];
        }
    };

    double esUm = 0.0;
    double eiUm = 0.0;
    bool isHole = true;
    int grade = 7;

    if (fitCode == "H7" || fitCode == "H8" || fitCode == "H9" || fitCode == "H6") {
        grade = fitCode.back() - '0';
        eiUm = 0.0;
        esUm = itUm(grade);
    } else if (fitCode == "G7") {
        static constexpr std::array<double, 13> kG = {2, 4, 5, 6, 7, 9, 10, 12, 14, 15, 17, 18, 20};
        eiUm = kG[band];
        esUm = eiUm + kIt7Um[band];
    } else if (fitCode == "F7") {
        static constexpr std::array<double, 13> kF = {6, 10, 13, 16, 20, 25, 30, 36, 43, 50, 56, 62, 68};
        eiUm = kF[band];
        esUm = eiUm + kIt7Um[band];
    } else if (fitCode == "K7") {
        static constexpr std::array<double, 13> kK7 = {0, 3, 5, 6, 6, 7, 9, 10, 12, 13, 16, 17, 18};
        esUm = kK7[band];
        eiUm = esUm - kIt7Um[band];
    } else if (fitCode == "M7") {
        static constexpr std::array<double, 13> kM7 = {-2, -1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
        esUm = kM7[band];
        eiUm = esUm - kIt7Um[band];
    } else if (fitCode == "N7") {
        static constexpr std::array<double, 13> kN7 = {-4, -4, -4, -5, -7, -8, -9, -10, -12, -14, -14, -16, -17};
        esUm = kN7[band];
        eiUm = esUm - kIt7Um[band];
    } else if (fitCode == "P7") {
        static constexpr std::array<double, 13> kP7 = {-6, -9, -11, -14, -18, -21, -26, -30, -36, -41, -47, -51, -55};
        esUm = kP7[band];
        eiUm = esUm - kIt7Um[band];
    } else if (fitCode == "h6") {
        isHole = false;
        grade = 6;
        esUm = 0.0;
        eiUm = -kIt6Um[band];
    } else if (fitCode == "g6") {
        static constexpr std::array<double, 13> kg = {-2, -4, -5, -6, -7, -9, -10, -12, -14, -15, -17, -18, -20};
        isHole = false;
        grade = 6;
        esUm = kg[band];
        eiUm = esUm - kIt6Um[band];
    } else if (fitCode == "f7") {
        static constexpr std::array<double, 13> kf = {-6, -10, -13, -16, -20, -25, -30, -36, -43, -50, -56, -62, -68};
        isHole = false;
        grade = 7;
        esUm = kf[band];
        eiUm = esUm - kIt7Um[band];
    } else if (fitCode == "js6") {
        isHole = false;
        grade = 6;
        esUm = 0.5 * kIt6Um[band];
        eiUm = -0.5 * kIt6Um[band];
    } else if (fitCode == "k6") {
        static constexpr std::array<double, 13> kk = {0, 1, 1, 1, 2, 2, 2, 3, 3, 4, 4, 4, 5};
        isHole = false;
        grade = 6;
        eiUm = kk[band];
        esUm = eiUm + kIt6Um[band];
    } else if (fitCode == "m6") {
        static constexpr std::array<double, 13> km = {2, 4, 6, 7, 8, 9, 11, 13, 15, 17, 20, 21, 23};
        isHole = false;
        grade = 6;
        eiUm = km[band];
        esUm = eiUm + kIt6Um[band];
    } else if (fitCode == "n6") {
        static constexpr std::array<double, 13> kn = {4, 8, 10, 12, 15, 17, 20, 23, 27, 31, 34, 37, 40};
        isHole = false;
        grade = 6;
        eiUm = kn[band];
        esUm = eiUm + kIt6Um[band];
    } else if (fitCode == "p6") {
        static constexpr std::array<double, 13> kp = {6, 12, 15, 18, 22, 26, 32, 37, 43, 50, 56, 62, 68};
        isHole = false;
        grade = 6;
        eiUm = kp[band];
        esUm = eiUm + kIt6Um[band];
    } else {
        return out;
    }

    out.valid = true;
    out.nominalMm = nominalMm;
    out.symbol = fitCode;
    out.isHole = isHole;
    out.itGrade = grade;
    out.toleranceZoneUm = esUm - eiUm;
    out.upperDeviationMm = esUm * 1e-3;
    out.lowerDeviationMm = eiUm * 1e-3;
    out.upperStr = formatSignedDevMm(out.upperDeviationMm);
    out.lowerStr = formatSignedDevMm(out.lowerDeviationMm);
    return out;
}

PairedFitResult evaluatePairedFitWithFallback(
    double nominalMm,
    const std::string& holeCode,
    const std::string& shaftCode) {
    PairedFitResult dbPaired = StandardsDb::computePairedFit(nominalMm, holeCode, shaftCode);
    if (dbPaired.valid) {
        return dbPaired;
    }
    PairedFitResult out;
    out.hole = evaluateIsoFitWithFallback(nominalMm, holeCode);
    out.shaft = evaluateIsoFitWithFallback(nominalMm, shaftCode);
    if (!out.hole.valid || !out.shaft.valid) {
        return out;
    }
    out.valid = true;
    out.maxClearanceMm = out.hole.upperDeviationMm - out.shaft.lowerDeviationMm;
    out.minClearanceMm = out.hole.lowerDeviationMm - out.shaft.upperDeviationMm;
    if (out.minClearanceMm >= -1e-7) {
        out.fitCategoryZh = "间隙配合";
    } else if (out.maxClearanceMm <= 1e-7) {
        out.fitCategoryZh = "过盈配合";
    } else {
        out.fitCategoryZh = "过渡配合";
    }
    std::ostringstream oss;
    oss << out.fitCategoryZh << " | 孔 " << holeCode << "(" << out.hole.upperStr << "/" << out.hole.lowerStr
        << ") · 轴 " << shaftCode << "(" << out.shaft.upperStr << "/" << out.shaft.lowerStr << ") | "
        << "极限间隙/过盈: " << formatSignedDevMm(out.minClearanceMm) << " ~ " << formatSignedDevMm(out.maxClearanceMm) << " mm";
    out.summaryTextZh = oss.str();
    return out;
}

void parentViewBasis3D(
    const DraftingView& parent,
    Vec3& outRight3D,
    Vec3& outUp3D,
    Vec3& outEyeNormal3D) noexcept {
    switch (parent.orientation) {
    case StandardViewOrientation::BrokenShaftView:
    case StandardViewOrientation::Front:
    case StandardViewOrientation::SheetMetalFlatPattern:
    case StandardViewOrientation::DetailMagnified:
        outEyeNormal3D = {0.0, -1.0, 0.0};
        outRight3D = {1.0, 0.0, 0.0};
        break;
    case StandardViewOrientation::Back:
        outEyeNormal3D = {0.0, 1.0, 0.0};
        outRight3D = {-1.0, 0.0, 0.0};
        break;
    case StandardViewOrientation::Top:
        outEyeNormal3D = {0.0, 0.0, 1.0};
        outRight3D = {1.0, 0.0, 0.0};
        break;
    case StandardViewOrientation::Bottom:
        outEyeNormal3D = {0.0, 0.0, -1.0};
        outRight3D = {1.0, 0.0, 0.0};
        break;
    case StandardViewOrientation::Left:
        outEyeNormal3D = {-1.0, 0.0, 0.0};
        outRight3D = {0.0, -1.0, 0.0};
        break;
    case StandardViewOrientation::Right:
        outEyeNormal3D = {1.0, 0.0, 0.0};
        outRight3D = {0.0, 1.0, 0.0};
        break;
    case StandardViewOrientation::HalfSectionAA:
    case StandardViewOrientation::BreakOutSection:
    case StandardViewOrientation::SectionAA:
        outEyeNormal3D = parent.sectionPlane.zAxis.normalized();
        outRight3D = parent.sectionPlane.xAxis.normalized();
        break;
    case StandardViewOrientation::Isometric:
        outEyeNormal3D = Vec3{1.0, -1.0, 1.0}.normalized();
        outRight3D = Vec3{1.0, 1.0, 0.0}.normalized();
        break;
    case StandardViewOrientation::Trimetric:
        outEyeNormal3D = Vec3{1.25, -1.65, 0.95}.normalized();
        outRight3D = Vec3{1.65, 1.25, 0.0}.normalized();
        break;
    }
    outUp3D = outEyeNormal3D.cross(outRight3D).normalized();
}

using Orientation = StandardViewOrientation;

Vec3 projectionNormal(Orientation orientation) {
    switch (orientation) {
    case Orientation::Front: return {0, -1, 0};
    case Orientation::Back: return {0, 1, 0};
    case Orientation::Left: return {-1, 0, 0};
    case Orientation::Right: return {1, 0, 0};
    case Orientation::Top: return {0, 0, 1};
    case Orientation::Bottom: return {0, 0, -1};
    default: return {};
    }
}

enum class ProjectionAxis { None, Horizontal, Vertical };

ProjectionAxis projectionAxis(const DraftingView& parent, const DraftingView& child) {
    Vec3 right, up, normal;
    parentViewBasis3D(parent, right, up, normal);
    const Vec3 eye = projectionNormal(child.orientation);
    if (std::abs(eye.dot(right)) > 0.999) return ProjectionAxis::Horizontal;
    if (std::abs(eye.dot(up)) > 0.999) return ProjectionAxis::Vertical;
    return ProjectionAxis::None;
}

Orientation projectedOrientation(const DraftingView& parent, Vec2 offset) {
    Vec3 right, up, normal;
    parentViewBasis3D(parent, right, up, normal);
    const bool horizontal = std::abs(offset.x) > std::abs(offset.y);
    Vec3 direction = horizontal ? right : up;
    if ((horizontal ? offset.x : offset.y) >= 0.0) direction = -direction; // First-angle projection
    Orientation best = Orientation::Front;
    for (auto orientation : {Orientation::Front, Orientation::Back, Orientation::Top,
                             Orientation::Bottom, Orientation::Left, Orientation::Right}) {
        if (direction.dot(projectionNormal(orientation)) > direction.dot(projectionNormal(best)))
            best = orientation;
    }
    return best;
}

const DraftingView* viewById(const DrawingSheet& sheet, SafeTag id) {
    const auto found = std::find_if(sheet.views.begin(), sheet.views.end(), [id](const auto& v) { return v.viewId == id; });
    return found == sheet.views.end() ? nullptr : &*found;
}

// A snap may span two clicks. Resolve the copied hit against the current view
// without retaining a pointer into its replaceable HLR line array.
const ProjectedLine2D* sourceOfSnap(const DraftingView& view, const auto& hit, bool rimOnly = false) {
    const ProjectedLine2D* best = nullptr;
    double distance = std::numeric_limits<double>::infinity();
    for (const auto& line : view.lines) {
        if (rimOnly && line.role != ProjectedLine2D::LayerRole::VisibleOuter &&
            line.role != ProjectedLine2D::LayerRole::HiddenDashed) continue;
        const auto& points = line.polylinePaperMm;
        if (line.isCircleOrArc != hit.isArcOrCircle || points.size() < 2 ||
            line.role == ProjectedLine2D::LayerRole::SectionHatch) continue;
        if (!line.isCircleOrArc) {
            if (hit.straightEdge != (points.size() == 2)) continue;
            for (size_t i = 1; i < points.size(); ++i) {
                if ((view.sheetPositionMm + points[i-1] - hit.p1SheetMm).lengthSq() < 1e-16 &&
                    (view.sheetPositionMm + points[i] - hit.p2SheetMm).lengthSq() < 1e-16)
                    return &line;
            }
            continue;
        }
        if ((view.sheetPositionMm + line.arcCenterLocalMm - hit.centerSheetMm).lengthSq() > 1e-16 ||
            std::abs(2 * line.arcRadiusModelMm - hit.trueModelLengthOrDia) > 1e-8) continue;
        // Split arcs of the same circle have the same radius and center.
        for (size_t i = 1; i < points.size(); ++i) {
            const double d = pointToSegmentDistance(hit.p1SheetMm - view.sheetPositionMm, points[i-1], points[i]);
            if (d < distance) { distance = d; best = &line; }
        }
    }
    return best;
}

const DraftingView* projectionParent(const DrawingSheet& sheet, SafeTag selectedParent) {
    if (selectedParent != kNullTag) return viewById(sheet, selectedParent);
    return sheet.views.empty() ? nullptr : &sheet.views.front();
}

// The ghost and the committed projection use the same paper-space constraints.
Orientation positionProjection(const DrawingSheet& sheet, const DraftingView& parent,
                               Vec2 cursor, bool lock, Vec2& position) {
    const Vec2 delta = cursor - parent.sheetPositionMm;
    const double dx = std::abs(delta.x), dy = std::abs(delta.y);
    if (dx > 35 && dy > 35 && std::abs(dx - dy) < 0.45 * std::max(dx, dy)) return Orientation::Isometric;
    if (dy >= dx && (lock || dx <= 1.5)) position.x = parent.sheetPositionMm.x;
    if (dx > dy && (lock || dy <= 1.5)) position.y = parent.sheetPositionMm.y;
    return projectedOrientation(parent, thirdAngle(sheet) ? -delta : delta);
}

Vec2 orthoSnapCutEndpoint(const Vec2& startMm, const Vec2& rawEndMm, bool disableOrtho) noexcept {
    if (disableOrtho) {
        return rawEndMm;
    }
    const Vec2 d = rawEndMm - startMm;
    if (std::abs(d.x) > 4.0 && std::abs(d.y) < 3.5) {
        return {rawEndMm.x, startMm.y};
    }
    if (std::abs(d.y) > 4.0 && std::abs(d.x) < 3.5) {
        return {startMm.x, rawEndMm.y};
    }
    return rawEndMm;
}

bool openIsoDimensionEditorDialog(QWidget* parent, ThemeMode mode, DraftingDimension2D& dimInOut) {
    QDialog dlg(parent);
    dlg.setWindowTitle(QStringLiteral("国标尺寸与极限配合编辑器 — ISO 286 / GB/T 1800"));
    dlg.setMinimumWidth(500);

    auto* rootLayout = new QVBoxLayout(&dlg);
    auto* form = new QFormLayout();
    form->setSpacing(10);

    const bool angular = dimInOut.kind == Dimension2DKind::Angular;
    const QString units = angular ? QStringLiteral("°") : QStringLiteral("mm");
    auto* nominalLabel = new QLabel(QStringLiteral("<b>%1 %2</b>").arg(QString::number(dimInOut.modelValue,'f',3),units),&dlg);

    auto* comboPrefix = new QComboBox(&dlg);
    comboPrefix->setEditable(true);
    const QStringList kPrefixes = {
        QStringLiteral("无"),
        QStringLiteral("Φ"),
        QStringLiteral("R"),
        QStringLiteral("M"),
        QStringLiteral("4×Φ"),
        QStringLiteral("C"),
        QStringLiteral("□"),
    };
    comboPrefix->addItems(kPrefixes);
    if (dimInOut.prefix.empty()) {
        comboPrefix->setCurrentIndex(0);
    } else {
        comboPrefix->setCurrentText(QString::fromUtf8(dimInOut.prefix.c_str()));
    }

    auto* comboFit = new QComboBox(&dlg);
    comboFit->setEditable(true);
    const QStringList kFitCodes = {
        QStringLiteral("无"),
        QStringLiteral("H7"),
        QStringLiteral("H8"),
        QStringLiteral("H9"),
        QStringLiteral("G7"),
        QStringLiteral("F7"),
        QStringLiteral("K7"),
        QStringLiteral("M7"),
        QStringLiteral("N7"),
        QStringLiteral("P7"),
        QStringLiteral("g6"),
        QStringLiteral("f7"),
        QStringLiteral("h6"),
        QStringLiteral("js6"),
        QStringLiteral("k6"),
        QStringLiteral("m6"),
        QStringLiteral("n6"),
        QStringLiteral("p6"),
        QStringLiteral("H7/g6"),
        QStringLiteral("H7/k6"),
        QStringLiteral("H7/p6"),
        QStringLiteral("±0.05"),
        QStringLiteral("±0.10"),
    };
    comboFit->addItems(kFitCodes);
    comboFit->setEnabled(!angular);

    auto* editUpper = new QLineEdit(QString::fromUtf8(dimInOut.upperTol.c_str()), &dlg);
    auto* editLower = new QLineEdit(QString::fromUtf8(dimInOut.lowerTol.c_str()), &dlg);
    auto* editOverride = new QLineEdit(QString::fromUtf8(dimInOut.overrideText.c_str()), &dlg);
    editUpper->setPlaceholderText(QStringLiteral("例如 +0.025"));
    editLower->setPlaceholderText(QStringLiteral("例如 0 或 -0.009"));
    editOverride->setPlaceholderText(QStringLiteral("留空则自动按「前缀 + 公称值 + 配合代号 + 上下偏差」渲染"));

    auto* summaryBox = new QLabel(&dlg);
    summaryBox->setWordWrap(true);
    summaryBox->setFrameShape(QFrame::StyledPanel);
    const auto pal = ds::palette(mode);
    summaryBox->setStyleSheet(
        QStringLiteral("QLabel { background: %1; border: 1px solid %2; border-radius: 5px; padding: 8px; color: %3; }")
            .arg(pal.chrome.name(), pal.borderSubtle.name(), pal.textPrimary.name()));

    if (dimInOut.fitCode.empty()) {
        if (dimInOut.upperTol == "+0.05" && dimInOut.lowerTol == "-0.05") {
            comboFit->setCurrentText(QStringLiteral("±0.05"));
        } else if (dimInOut.upperTol == "+0.10" && dimInOut.lowerTol == "-0.10") {
            comboFit->setCurrentText(QStringLiteral("±0.10"));
        } else {
            comboFit->setCurrentIndex(0);
        }
    } else {
        comboFit->setCurrentText(QString::fromUtf8(dimInOut.fitCode.c_str()));
    }

    auto refreshFitLookup = [&](const QString& rawFitText, bool overwriteDeviations) {
        const QString code = rawFitText.trimmed();
        const double nom = dimInOut.modelValue;

        if (code.isEmpty() || code == QStringLiteral("无")) {
            if (overwriteDeviations) {
                editUpper->clear();
                editLower->clear();
            }
            summaryBox->setText(QStringLiteral("当前状态：未注极限偏差（按标题栏 GB/T 1804-m 一般公差执行）。选择上方公差带代号可自动查表计算上下偏差。"));
            return;
        }

        if (code.startsWith(QStringLiteral("±"))) {
            const QString valPart = code.mid(1).trimmed();
            if (overwriteDeviations && !valPart.isEmpty()) {
                editUpper->setText(QStringLiteral("+") + valPart);
                editLower->setText(QStringLiteral("-") + valPart);
            }
            summaryBox->setText(QStringLiteral("对称双边公差：上偏差 +%1 mm，下偏差 -%1 mm（极限尺寸 %2 ~ %3 mm）")
                                    .arg(valPart)
                                    .arg(nom - valPart.toDouble(), 0, 'f', 3)
                                    .arg(nom + valPart.toDouble(), 0, 'f', 3));
            return;
        }

        if (code.contains('/')) {
            const QStringList parts = code.split('/');
            if (parts.size() == 2) {
                const std::string hCode = parts[0].trimmed().toUtf8().toStdString();
                const std::string sCode = parts[1].trimmed().toUtf8().toStdString();
                const PairedFitResult pf = evaluatePairedFitWithFallback(nom, hCode, sCode);
                if (pf.valid) {
                    if (overwriteDeviations) {
                        editUpper->setText(QString::fromUtf8(pf.hole.upperStr.c_str()));
                        editLower->setText(QString::fromUtf8(pf.hole.lowerStr.c_str()));
                    }
                    const QString nature = QString::fromUtf8(pf.fitCategoryZh.c_str());
                    const QString detail = !pf.summaryTextZh.empty()
                                               ? QString::fromUtf8(pf.summaryTextZh.c_str())
                                               : QStringLiteral("%1 | 最大间隙/过盈 %2 mm，最小间隙/过盈 %3 mm")
                                                     .arg(nature)
                                                     .arg(QString::fromUtf8(formatSignedDevMm(pf.maxClearanceMm).c_str()))
                                                     .arg(QString::fromUtf8(formatSignedDevMm(pf.minClearanceMm).c_str()));
                    summaryBox->setText(
                        QStringLiteral("<b>装配配合性质：%1</b><br/>孔 %2：%3 / %4 mm  |  轴 %5：%6 / %7 mm<br/>%8")
                            .arg(nature,
                                 parts[0].trimmed(),
                                 QString::fromUtf8(pf.hole.upperStr.c_str()),
                                 QString::fromUtf8(pf.hole.lowerStr.c_str()),
                                 parts[1].trimmed(),
                                 QString::fromUtf8(pf.shaft.upperStr.c_str()),
                                 QString::fromUtf8(pf.shaft.lowerStr.c_str()),
                                 detail));
                    return;
                }
            }
        }

        const std::string stdCode = code.toUtf8().toStdString();
        const IsoFitResult iso = evaluateIsoFitWithFallback(nom, stdCode);
        if (iso.valid) {
            if (overwriteDeviations) {
                editUpper->setText(QString::fromUtf8(iso.upperStr.c_str()));
                editLower->setText(QString::fromUtf8(iso.lowerStr.c_str()));
            }
            const PairedFitResult refPair = iso.isHole
                                                ? evaluatePairedFitWithFallback(nom, stdCode, "h6")
                                                : evaluatePairedFitWithFallback(nom, "H7", stdCode);
            QString mateLine;
            if (refPair.valid) {
                mateLine = QStringLiteral("<br/>配对参考 (%1)：<b>%2</b>（极限间隙/过盈 %3 ~ %4 mm）")
                               .arg(iso.isHole ? (code + QStringLiteral("/h6")) : (QStringLiteral("H7/") + code),
                                    QString::fromUtf8(refPair.fitCategoryZh.c_str()),
                                    QString::fromUtf8(formatSignedDevMm(refPair.minClearanceMm).c_str()),
                                    QString::fromUtf8(formatSignedDevMm(refPair.maxClearanceMm).c_str()));
            }
            summaryBox->setText(
                QStringLiteral("<b>ISO 286 / GB/T 1800 查表结果 (%1，IT%2 = %3 μm)</b><br/>"
                               "上偏差 = <b>%4 mm</b>，下偏差 = <b>%5 mm</b>  |  极限尺寸：%6 ~ %7 mm%8")
                    .arg(iso.isHole ? QStringLiteral("孔公差带") : QStringLiteral("轴公差带"))
                    .arg(iso.itGrade)
                    .arg(iso.toleranceZoneUm, 0, 'f', 1)
                    .arg(QString::fromUtf8(iso.upperStr.c_str()))
                    .arg(QString::fromUtf8(iso.lowerStr.c_str()))
                    .arg(nom + iso.lowerDeviationMm, 0, 'f', 3)
                    .arg(nom + iso.upperDeviationMm, 0, 'f', 3)
                    .arg(mateLine));
        } else {
            summaryBox->setText(QStringLiteral("自定义配合代号「%1」：可手动填写上偏差与下偏差。").arg(code));
        }
    };

    if (angular) summaryBox->setText(QStringLiteral("角度的上下偏差以度为单位。"));
    else refreshFitLookup(comboFit->currentText(), dimInOut.upperTol.empty() && dimInOut.lowerTol.empty());
    QObject::connect(comboFit, &QComboBox::currentTextChanged, &dlg, [&](const QString& newCode) {
        refreshFitLookup(newCode, true);
    });

    form->addRow(QStringLiteral("公称尺寸值:"), nominalLabel);
    form->addRow(QStringLiteral("尺寸前缀符号:"), comboPrefix);
    form->addRow(QStringLiteral("ISO 286 配合代号:"), comboFit);
    form->addRow(QStringLiteral("上偏差 (%1)").arg(units), editUpper);
    form->addRow(QStringLiteral("下偏差 (%1)").arg(units), editLower);
    form->addRow(QStringLiteral("覆盖文本 (可选):"), editOverride);

    rootLayout->addLayout(form);
    rootLayout->addWidget(summaryBox);

    auto* btns = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
    QObject::connect(btns, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(btns, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    rootLayout->addWidget(btns);

    if (dlg.exec() != QDialog::Accepted) {
        return false;
    }

    const QString chosenPrefix = comboPrefix->currentText().trimmed();
    dimInOut.prefix = (chosenPrefix == QStringLiteral("无")) ? std::string{} : chosenPrefix.toUtf8().toStdString();

    const QString chosenFit = comboFit->currentText().trimmed();
    if (chosenFit == QStringLiteral("无") || chosenFit.startsWith(QStringLiteral("±"))) {
        dimInOut.fitCode.clear();
    } else {
        dimInOut.fitCode = chosenFit.toUtf8().toStdString();
    }
    dimInOut.upperTol = editUpper->text().trimmed().toUtf8().toStdString();
    dimInOut.lowerTol = editLower->text().trimmed().toUtf8().toStdString();
    dimInOut.overrideText = editOverride->text().trimmed().toUtf8().toStdString();
    return true;
}

bool openGdtFrameDialog(QWidget* parent, ThemeMode mode, FeatureControlFrame& fcfInOut) {
    QDialog dlg(parent);
    dlg.setWindowTitle(QStringLiteral("国标形位公差框格编辑器 — GB/T 1182 / ISO 1101"));
    dlg.setMinimumWidth(460);

    auto* rootLayout = new QVBoxLayout(&dlg);
    auto* form = new QFormLayout();
    form->setSpacing(9);

    struct GdtOption {
        GdtCharacteristic kind;
        const char* labelZh;
    };
    static constexpr std::array<GdtOption, 14> kGdtOptions = {{
        {GdtCharacteristic::Straightness, "⏤   直线度 (Straightness)"},
        {GdtCharacteristic::Flatness, "⏥   平面度 (Flatness)"},
        {GdtCharacteristic::Circularity, "○   圆度 (Circularity)"},
        {GdtCharacteristic::Cylindricity, "⌭   圆柱度 (Cylindricity)"},
        {GdtCharacteristic::ProfileOfLine, "⌒   线轮廓度 (Profile of a Line)"},
        {GdtCharacteristic::ProfileOfSurface, "⌓   面轮廓度 (Profile of a Surface)"},
        {GdtCharacteristic::Parallelism, "∥   平行度 (Parallelism)"},
        {GdtCharacteristic::Perpendicularity, "⊥   垂直度 (Perpendicularity)"},
        {GdtCharacteristic::Angularity, "∠   倾斜度 (Angularity)"},
        {GdtCharacteristic::Position, "⌖   位置度 (Position)"},
        {GdtCharacteristic::Concentricity, "◎   同轴度 (Concentricity)"},
        {GdtCharacteristic::Symmetry, "⌯   对称度 (Symmetry)"},
        {GdtCharacteristic::CircularRunout, "↗   圆跳动 (Circular Runout)"},
        {GdtCharacteristic::TotalRunout, "⇗   全跳动 (Total Runout)"},
    }};

    auto* comboChar = new QComboBox(&dlg);
    int initialIdx = 9;
    for (std::size_t i = 0; i < kGdtOptions.size(); ++i) {
        comboChar->addItem(QString::fromUtf8(kGdtOptions[i].labelZh));
        if (kGdtOptions[i].kind == fcfInOut.characteristic) {
            initialIdx = static_cast<int>(i);
        }
    }
    comboChar->setCurrentIndex(initialIdx);

    auto* chkDiaZone = new QCheckBox(QStringLiteral("Φ 圆形/圆柱形公差带"), &dlg);
    chkDiaZone->setChecked(fcfInOut.diameterZone);

    auto* tolRowWidget = new QWidget(&dlg);
    auto* tolRow = new QHBoxLayout(tolRowWidget);
    tolRow->setContentsMargins(0, 0, 0, 0);
    auto* spinTol = new QDoubleSpinBox(&dlg);
    spinTol->setRange(0.001, 5.0);
    spinTol->setDecimals(3);
    spinTol->setSingleStep(0.005);
    spinTol->setValue(std::clamp(fcfInOut.toleranceValueMm, 0.001, 5.0));
    spinTol->setSuffix(QStringLiteral(" mm"));

    auto* comboTolPreset = new QComboBox(&dlg);
    comboTolPreset->addItems({
        QStringLiteral("常用公差预设..."),
        QStringLiteral("0.005"),
        QStringLiteral("0.01"),
        QStringLiteral("0.02"),
        QStringLiteral("0.03"),
        QStringLiteral("0.05"),
        QStringLiteral("0.08"),
        QStringLiteral("0.10"),
        QStringLiteral("0.20"),
        QStringLiteral("0.50"),
    });
    tolRow->addWidget(spinTol, 1);
    tolRow->addWidget(comboTolPreset);

    auto* comboMod = new QComboBox(&dlg);
    comboMod->addItems({
        QStringLiteral("无 (独立原则 RFS)"),
        QStringLiteral("Ⓜ 最大实体要求 (MMC)"),
        QStringLiteral("Ⓛ 最小实体要求 (LMC)"),
    });
    if (fcfInOut.modifier == MaterialConditionModifier::MaximumMaterialCondition) {
        comboMod->setCurrentIndex(1);
    } else if (fcfInOut.modifier == MaterialConditionModifier::LeastMaterialCondition) {
        comboMod->setCurrentIndex(2);
    }

    auto makeDatumCombo = [&](const std::string& cur) -> QComboBox* {
        auto* cb = new QComboBox(&dlg);
        cb->setEditable(true);
        cb->addItems({QStringLiteral("无"), QStringLiteral("A"), QStringLiteral("B"), QStringLiteral("C"), QStringLiteral("D"), QStringLiteral("A-B")});
        cb->setCurrentText(cur.empty() ? QStringLiteral("无") : QString::fromUtf8(cur.c_str()));
        return cb;
    };

    auto* datumRowWidget = new QWidget(&dlg);
    auto* datumRow = new QHBoxLayout(datumRowWidget);
    datumRow->setContentsMargins(0, 0, 0, 0);
    auto* comboD1 = makeDatumCombo(fcfInOut.primaryDatum);
    auto* comboD2 = makeDatumCombo(fcfInOut.secondaryDatum);
    auto* comboD3 = makeDatumCombo(fcfInOut.tertiaryDatum);
    datumRow->addWidget(comboD1);
    datumRow->addWidget(comboD2);
    datumRow->addWidget(comboD3);

    auto* previewLabel = new QLabel(&dlg);
    previewLabel->setAlignment(Qt::AlignCenter);
    const auto pal = ds::palette(mode);
    previewLabel->setStyleSheet(
        QStringLiteral("QLabel { background: %1; border: 1px solid %2; border-radius: 4px; padding: 7px; font-size: 14px; font-weight: bold; color: %3; }")
            .arg(pal.chrome.name(), pal.borderSubtle.name(), pal.textPrimary.name()));

    auto buildDraftFcf = [&]() -> FeatureControlFrame {
        FeatureControlFrame f;
        const int cIdx = std::clamp(comboChar->currentIndex(), 0, static_cast<int>(kGdtOptions.size()) - 1);
        f.characteristic = kGdtOptions[static_cast<std::size_t>(cIdx)].kind;
        f.diameterZone = chkDiaZone->isChecked();
        f.toleranceValueMm = spinTol->value();
        if (comboMod->currentIndex() == 1) {
            f.modifier = MaterialConditionModifier::MaximumMaterialCondition;
        } else if (comboMod->currentIndex() == 2) {
            f.modifier = MaterialConditionModifier::LeastMaterialCondition;
        } else {
            f.modifier = MaterialConditionModifier::None;
        }
        auto cleanDatum = [](QComboBox* cb) -> std::string {
            const QString t = cb->currentText().trimmed();
            return (t.isEmpty() || t == QStringLiteral("无")) ? std::string{} : t.toUtf8().toStdString();
        };
        f.primaryDatum = cleanDatum(comboD1);
        f.secondaryDatum = cleanDatum(comboD2);
        f.tertiaryDatum = cleanDatum(comboD3);
        return f;
    };

    auto updatePreview = [&]() {
        const FeatureControlFrame previewFcf = buildDraftFcf();
        previewLabel->setText(QStringLiteral("框格预览：  %1").arg(QString::fromUtf8(previewFcf.formattedSummary().c_str())));
    };

    QObject::connect(comboTolPreset, &QComboBox::currentIndexChanged, &dlg, [&](int idx) {
        if (idx > 0) {
            spinTol->setValue(comboTolPreset->currentText().toDouble());
        }
    });
    QObject::connect(comboChar, &QComboBox::currentIndexChanged, &dlg, [&](int) { updatePreview(); });
    QObject::connect(chkDiaZone, &QCheckBox::toggled, &dlg, [&](bool) { updatePreview(); });
    QObject::connect(spinTol, &QDoubleSpinBox::valueChanged, &dlg, [&](double) { updatePreview(); });
    QObject::connect(comboMod, &QComboBox::currentIndexChanged, &dlg, [&](int) { updatePreview(); });
    QObject::connect(comboD1, &QComboBox::currentTextChanged, &dlg, [&](const QString&) { updatePreview(); });
    QObject::connect(comboD2, &QComboBox::currentTextChanged, &dlg, [&](const QString&) { updatePreview(); });
    QObject::connect(comboD3, &QComboBox::currentTextChanged, &dlg, [&](const QString&) { updatePreview(); });
    updatePreview();

    form->addRow(QStringLiteral("几何特征项目 (14项):"), comboChar);
    form->addRow(QStringLiteral("公差带形状:"), chkDiaZone);
    form->addRow(QStringLiteral("公差数值 (0.005..0.5):"), tolRowWidget);
    form->addRow(QStringLiteral("实体状态修饰符:"), comboMod);
    form->addRow(QStringLiteral("基准体系 (一/二/三):"), datumRowWidget);

    rootLayout->addLayout(form);
    rootLayout->addWidget(previewLabel);

    auto* btns = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
    QObject::connect(btns, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(btns, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    rootLayout->addWidget(btns);

    if (dlg.exec() != QDialog::Accepted) {
        return false;
    }
    fcfInOut = buildDraftFcf();
    return true;
}

// SurfaceRoughness machining method encoded in DraftingSymbol2D::balloonNumber:
//   1 = 去除材料 (closed horizontal bar)
//   2 = 不去除材料 (inscribed circle)
//   0 = 任意方法 (open check tick)
bool openSurfaceRoughnessDialog(QWidget* parent, DraftingSymbol2D& symInOut) {
    QDialog dlg(parent);
    dlg.setWindowTitle(QStringLiteral("国标表面粗糙度符号编辑器 — GB/T 131 / ISO 1302"));
    dlg.setMinimumWidth(420);

    auto* rootLayout = new QVBoxLayout(&dlg);
    auto* form = new QFormLayout();
    form->setSpacing(9);

    auto* comboVal = new QComboBox(&dlg);
    comboVal->setEditable(true);
    comboVal->addItems({
        QStringLiteral("Ra 0.4"),
        QStringLiteral("Ra 0.8"),
        QStringLiteral("Ra 1.6"),
        QStringLiteral("Ra 3.2"),
        QStringLiteral("Ra 6.3"),
        QStringLiteral("Ra 12.5"),
        QStringLiteral("Rz 6.3"),
        QStringLiteral("Rz 12.5"),
    });
    comboVal->setCurrentText(symInOut.text.empty() ? QStringLiteral("Ra 1.6") : QString::fromUtf8(symInOut.text.c_str()));

    auto* comboMethod = new QComboBox(&dlg);
    comboMethod->addItems({
        QStringLiteral("去除材料 (车/铣/磨削加工 — 封闭横线三角形)"),
        QStringLiteral("不去除材料 (铸/锻/保持原表面 — 内切圆符号)"),
        QStringLiteral("任意方法 (不限工艺方法 — 开放 60° 符号)"),
    });
    if (symInOut.balloonNumber == 2) {
        comboMethod->setCurrentIndex(1);
    } else if (symInOut.balloonNumber == 0) {
        comboMethod->setCurrentIndex(2);
    } else {
        comboMethod->setCurrentIndex(0);
    }

    form->addRow(QStringLiteral("粗糙度评定参数:"), comboVal);
    form->addRow(QStringLiteral("表面加工方法 (GB/T 131):"), comboMethod);
    rootLayout->addLayout(form);

    auto* btns = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
    QObject::connect(btns, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(btns, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    rootLayout->addWidget(btns);

    if (dlg.exec() != QDialog::Accepted) {
        return false;
    }

    const QString txt = comboVal->currentText().trimmed();
    symInOut.text = txt.isEmpty() ? std::string("Ra 1.6") : txt.toUtf8().toStdString();
    const int mIdx = comboMethod->currentIndex();
    symInOut.balloonNumber = (mIdx == 1) ? 2 : (mIdx == 2 ? 0 : 1);
    return true;
}

class DraftingToolbar : public QFrame {
public:
    explicit DraftingToolbar(DraftingCanvas* canvas) : QFrame(canvas), row_(new QHBoxLayout(this)) {
        setAttribute(Qt::WA_NoMousePropagation);
        setCursor(Qt::ArrowCursor);
        row_->setSpacing(ds::space::xxs);
        row_->setContentsMargins(ds::space::xs, ds::space::xs, ds::space::xs, ds::space::xs);
        row_->setSizeConstraint(QLayout::SetFixedSize);
    }

    void setThemeMode(ThemeMode mode) {
        pal_ = ds::palette(mode);
        setStyleSheet(QStringLiteral(
            "QToolButton { background: transparent; color: %1; border: 1px solid transparent;"
            " border-radius: 3px; padding: 0 3px; }"
            "QToolButton:hover { background: %2; } QToolButton:pressed { background: %3; }"
            "QToolButton:checked { background: %4; color: %5; border-color: %6; }"
            "QToolButton:disabled { color: %7; } QFrame#DraftingDivider { background: %6; }"
            "QMenu { background: %8; color: %1; border: 1px solid %6; }"
            "QMenu::item:selected { background: %2; color: %5; }")
            .arg(ds::css(pal_.hudText), ds::css(pal_.hover), ds::css(pal_.pressed), ds::css(pal_.checked),
                 ds::css(pal_.accentText), ds::css(pal_.borderStrong), ds::css(pal_.textDisabled), ds::css(pal_.card)));
        for (const auto& [button, id] : icons_) button->setIcon(VectorIcons::icon(id, pal_.dark));
        update();
    }

protected:
    QToolButton* addButton(const QString& label, const QString& tip, std::optional<CadIconId> icon = {}) {
        auto* button = new QToolButton(this);
        button->setText(label);
        button->setToolTip(tip);
        button->setAccessibleName(label.isEmpty() ? tip : label);
        button->setFont(ds::uiFont(ds::type::caption, QFont::DemiBold));
        button->setFocusPolicy(Qt::NoFocus);
        connect(button, &QToolButton::pressed, parentWidget(), [canvas = parentWidget()] { canvas->setFocus(Qt::MouseFocusReason); });
        button->setFixedHeight(ds::size::controlH);
        if (icon) {
            icons_.emplace_back(button, *icon);
            button->setIconSize(QSize(ds::size::hudIcon, ds::size::hudIcon));
            button->setToolButtonStyle(label.isEmpty() ? Qt::ToolButtonIconOnly : Qt::ToolButtonTextBesideIcon);
            if (label.isEmpty()) button->setFixedWidth(ds::size::controlH);
        }
        row_->addWidget(button);
        return button;
    }

    void addDivider() {
        auto* divider = new QFrame(this);
        divider->setObjectName(QStringLiteral("DraftingDivider"));
        divider->setFixedSize(1, ds::size::hudIcon);
        row_->addWidget(divider);
    }

    void paintEvent(QPaintEvent*) override {
        QPainter painter(this);
        ds::drawHudPanel(painter, QRectF(rect()).adjusted(0, 0, 0, -2), pal_);
    }

private:
    QHBoxLayout* row_;
    ds::UiPalette pal_;
    std::vector<std::pair<QToolButton*, CadIconId>> icons_;
};

} // namespace

class DraftingCanvas::DraftingNavPanel final : public DraftingToolbar {
public:
    explicit DraftingNavPanel(DraftingCanvas* canvas) : DraftingToolbar(canvas) {
        setObjectName(QStringLiteral("DraftingNavPanel"));
        auto* out = addButton({}, QStringLiteral("缩小 (-)"), CadIconId::UiZoomOut);
        percent_ = addButton({}, QStringLiteral("缩放预设"));
        percent_->setFont(ds::numericFont(ds::type::caption, QFont::DemiBold));
        auto* in = addButton({}, QStringLiteral("放大 (+)"), CadIconId::UiZoomIn);
        addDivider();
        auto* actual = addButton({}, QStringLiteral("实际大小 1:1 (1)"), CadIconId::UiActualSize);
        actual->setObjectName(QStringLiteral("DraftingActualSizeButton"));
        auto* fit = addButton(QStringLiteral("适合图幅"), QStringLiteral("适合图幅 (F)"), CadIconId::UiFitSheet);
        addDivider();
        ortho_ = addButton(QStringLiteral("正交对齐"), QStringLiteral("沿父视图的投影轴移动"), CadIconId::UiOrthoLock);
        grid_ = addButton(QStringLiteral("网格吸附"), QStringLiteral("吸附到 5 mm 图纸网格"), CadIconId::UiGridSnap);
        ortho_->setCheckable(true);
        grid_->setCheckable(true);
        connect(out, &QToolButton::clicked, canvas, [canvas] { canvas->zoomBy(1 / kZoomStep, canvas->rect().center()); });
        connect(in, &QToolButton::clicked, canvas, [canvas] { canvas->zoomBy(kZoomStep, canvas->rect().center()); });
        connect(actual, &QToolButton::clicked, canvas, &DraftingCanvas::zoomToActualSize);
        connect(fit, &QToolButton::clicked, canvas, &DraftingCanvas::zoomToFitSheet);
        connect(ortho_, &QToolButton::clicked, canvas, &DraftingCanvas::setOrthoAlignLock);
        connect(grid_, &QToolButton::clicked, canvas, &DraftingCanvas::setGridSnap);

        auto* menu = new QMenu(this);
        for (int percent : {25, 50, 75, 100, 150, 200, 400}) {
            auto* action = menu->addAction(QStringLiteral("%1%").arg(percent));
            action->setData(percent);
            connect(action, &QAction::triggered, canvas, [canvas, percent] {
                canvas->zoomBy(percent * kActualSizePxPerMm / (100 * canvas->pxPerMm_), canvas->rect().center());
            });
        }
        menu->addSeparator();
        menu->addAction(QStringLiteral("适合图幅"), canvas, &DraftingCanvas::zoomToFitSheet);
        connect(percent_, &QToolButton::clicked, menu, [this, menu] {
            menu->popup(percent_->mapToGlobal(QPoint(0, -menu->sizeHint().height())));
        });
    }

    void sync(const DraftingCanvas& canvas) {
        percent_->setText(QStringLiteral("%1% ▾").arg(canvas.zoomPercent()));
        ortho_->setChecked(canvas.orthoAlignLock());
        ortho_->setText(canvas.orthoAlignLock() ? QStringLiteral("正交对齐 ✓") : QStringLiteral("正交对齐"));
        grid_->setChecked(canvas.gridSnap());
        layout()->activate();
    }

private:
    QToolButton *percent_, *ortho_, *grid_;
};

class DraftingCanvas::DraftingActionBar final : public DraftingToolbar {
public:
    explicit DraftingActionBar(DraftingCanvas* canvas) : DraftingToolbar(canvas) {
        setObjectName(QStringLiteral("DraftingActionBar"));
        const auto addViewAction = [&](QString label, DraftingInteractiveMode mode) {
            auto* button = addButton(label, toolName(mode));
            viewActions_.push_back(button);
            connect(button, &QToolButton::clicked, canvas, [canvas, mode] {
                const int index = canvas->selectedViewIndex_;
                if (!canvas->sheet_ || index < 0 || index >= int(canvas->sheet_->views.size())) return;
                const SafeTag parent = canvas->sheet_->views[index].viewId;
                canvas->setInteractiveMode(mode);
                canvas->pendingParentViewId_ = parent;
            });
        };
        addViewAction(QStringLiteral("投影视图"), DraftingInteractiveMode::PlaceProjectedView);
        addViewAction(QStringLiteral("剖视 A-A"), DraftingInteractiveMode::PlaceSectionViewAA);
        addViewAction(QStringLiteral("局部放大"), DraftingInteractiveMode::PlaceDetailView);
        edit_ = addButton(QStringLiteral("编辑…"), QStringLiteral("编辑所选标注"));
        remove_ = addButton(QStringLiteral("删除"), QStringLiteral("删除所选项目 (Delete)"));
        connect(edit_, &QToolButton::clicked, canvas, &DraftingCanvas::editSelectedAnnotation);
        connect(remove_, &QToolButton::clicked, canvas, &DraftingCanvas::deleteSelectedAnnotationOrView);
        hide();
    }

    void setItem(bool view, bool canDelete) {
        for (auto* button : viewActions_) button->setVisible(view);
        edit_->setVisible(!view);
        remove_->setEnabled(canDelete);
        layout()->activate();
    }

private:
    std::vector<QToolButton*> viewActions_;
    QToolButton *edit_, *remove_;
};

DraftingCanvas::DraftingCanvas(QWidget* parent)
    : QWidget(parent) {
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
    setMinimumSize(480, 320);
    navPanel_ = new DraftingNavPanel(this);
    actionBar_ = new DraftingActionBar(this);
    navPanel_->installEventFilter(this);
    actionBar_->installEventFilter(this);
    wheelIdleTimer_ = new QTimer(this);
    wheelIdleTimer_->setSingleShot(true);
    connect(wheelIdleTimer_, &QTimer::timeout, this, &DraftingCanvas::positionActionBar);
    setThemeMode(themeMode_);
}

void DraftingCanvas::setSheet(DrawingSheet* sheet) {
    sheet_ = sheet;
    if (mode_ == DraftingInteractiveMode::SelectAndMoveView) resetInteraction();
    else setInteractiveMode(mode_);
    zoomToFitSheet();
    update();
}

void DraftingCanvas::setSourceDocuments(PartDocument* part, AssemblyDocument* assy) {
    partDoc_ = part;
    assyDoc_ = assy;
    update();
}

void DraftingCanvas::setThemeMode(ThemeMode mode) {
    themeMode_ = mode;
    navPanel_->setThemeMode(mode);
    actionBar_->setThemeMode(mode);
    refreshNavigation();
    update();
}

void DraftingCanvas::resetInteraction() {
    cueExitRect_ = {};
    panningPaper_ = false;
    hoverGeometry_.reset();
    updateViewHover(-1);
    actionBar_->hide();
    draggingViewIndex_ = -1;
    selectedDimensionIndex_ = selectedSymbolIndex_ = selectedViewIndex_ = -1;
    draggingDim_ = draggingSym_ = false;
    ordinateOriginSheetMm_.reset();
    firstDimAnchor_.reset();
    pendingCutLinePtsSheetMm_.clear();
    pendingParentViewId_ = kNullTag;
    pendingBoltHoleCentersLocalMm_.clear();

    if (mode_ == DraftingInteractiveMode::SelectAndMoveView) {
        setCursor(Qt::ArrowCursor);
    } else {
        setCursor(Qt::CrossCursor);
    }
}

void DraftingCanvas::setInteractiveMode(DraftingInteractiveMode mode) {
    mode_ = mode;
    resetInteraction();
    if (mode_ != DraftingInteractiveMode::SelectAndMoveView && isVisible()) setFocus();
    postPrompt(initialToolPrompt());
}

QString DraftingCanvas::initialToolPrompt() const {
    QString prompt;
    switch (mode_) {
    case DraftingInteractiveMode::PlaceHalfSectionView: prompt = tr("在父视图上选取剖切线两端，再单击放置半剖视图"); break;
    case DraftingInteractiveMode::PlaceBreakOutSectionView: prompt = tr("在父视图中选择局部剖切中心，再单击放置视图"); break;
    case DraftingInteractiveMode::PlaceBrokenView: prompt = tr("单击放置长轴断裂视图"); break;
    case DraftingInteractiveMode::AddAngularDimension: prompt = tr("依次选择同一视图中两条直边，靠近所需角的两侧单击"); break;
    case DraftingInteractiveMode::AddChamferDimension: prompt = tr("选择 45° 倒角直边"); break;
    case DraftingInteractiveMode::AddOrdinateDimension: prompt = tr("选择坐标原点，再选测量点。单击标注 X，Shift+单击标注 Y"); break;
    case DraftingInteractiveMode::AddHoleThreadCallout: prompt = tr("选择孔的圆边以标注孔径、螺纹与深度"); break;
    case DraftingInteractiveMode::AddDatumTriangle: prompt = tr("选择基准特征的附着点"); break;
    case DraftingInteractiveMode::AddWeldSymbol: prompt = tr("选择焊缝引线的附着点"); break;
    case DraftingInteractiveMode::SelectAndMoveView:
        prompt = QStringLiteral("视图选择与排版：拖拽视图移动位置（正交投影视图自动对齐主视图），双击尺寸/公差框/粗糙度/标题栏可编辑");
        break;
    case DraftingInteractiveMode::PlaceBaseView:
        prompt = QStringLiteral("放置基本视图：在图纸空白处单击放置 %1").arg(orientationDisplayNameZh(pendingOrient_));
        break;
    case DraftingInteractiveMode::PlaceProjectedView:
        prompt = sheet_ && thirdAngle(*sheet_)
            ? QStringLiteral("第三角投影：在主视图上方、右侧、下方或斜角单击，生成俯视图、右视图、仰视图或轴测图")
            : QStringLiteral("第一角投影：在主视图下方、右侧、上方或斜角单击，生成俯视图、左视图、仰视图或轴测图");
        break;
    case DraftingInteractiveMode::PlaceSectionViewAA:
        prompt = QStringLiteral("放置全剖视图 A-A：第 1 步 — 在父视图上单击剖切线起点 A");
        break;
    case DraftingInteractiveMode::PlaceDetailView:
        prompt = QStringLiteral("放置局部放大视图 B：第 1 步 — 在父视图上单击拾取放大圆心");
        break;
    case DraftingInteractiveMode::AddSmartDimension:
        prompt = QStringLiteral("智能尺寸标注：捕捉圆或直线边单击标注（Shift+单击 或 右键放置直接打开 ISO 286 极限配合编辑器）");
        break;
    case DraftingInteractiveMode::AddDiameterDimension:
        prompt = QStringLiteral("直径尺寸标注 (Φ)：单击投影圆/圆弧标注直径（Shift+单击 或 右键打开 ISO 286 孔轴配合查表）");
        break;
    case DraftingInteractiveMode::AddRadiusDimension:
        prompt = QStringLiteral("半径尺寸标注 (R)：单击任意投影圆或圆弧生成真实模型半径标注");
        break;
    case DraftingInteractiveMode::AddGdtFrame:
        prompt = QStringLiteral("形位公差标注 (GD&T)：捕捉特征边单击打开 14 项国标形位公差框格编辑器");
        break;
    case DraftingInteractiveMode::AddSurfaceRoughness:
        prompt = QStringLiteral("表面粗糙度标注 (GB/T 131)：捕捉轮廓边单击选择 Ra/Rz 参数与加工方法");
        break;
    case DraftingInteractiveMode::AddLeaderNote:
        prompt = QStringLiteral("引线注释标注：捕捉特征位置单击放置技术引线说明");
        break;
    case DraftingInteractiveMode::AddBalloon:
        prompt = QStringLiteral("零件序号球标：捕捉装配零件位置单击放置递增序号球标");
        break;
    case DraftingInteractiveMode::AddSymmetryCenterline:
        prompt = QStringLiteral("添加对称中心线：依次点选同一视图中的两条平行/对称直线边自动生成点画中心线");
        break;
    case DraftingInteractiveMode::AddBoltCircleCenterline:
        prompt = QStringLiteral("添加孔阵分度圆中心线：点选 3 个圆孔（或点选 ≥3 孔后右键/双击）自动拟合分度圆与径向十字线");
        break;
    }
    return prompt;
}

void DraftingCanvas::setPendingBaseOrientation(StandardViewOrientation orient, double scale) {
    pendingOrient_ = orient;
    pendingScale_ = std::max(1e-9, scale);
    if (mode_ == DraftingInteractiveMode::PlaceBaseView) postPrompt(initialToolPrompt());
    else update();
}

void DraftingCanvas::zoomToFitSheet() {
    const Vec2 paperMm = sheet_ ? sheet_->paperDimensionsMm() : Vec2{420.0, 297.0};
    const double wPx = std::max(320.0, static_cast<double>(width() > 64 ? width() : 1024));
    const double hPx = std::max(240.0, static_cast<double>(height() > 64 ? height() : 720));
    const double padPx = 56.0;

    const double scaleX = (wPx - padPx * 2.0) / std::max(1.0, paperMm.x);
    const double scaleY = (hPx - padPx * 2.0) / std::max(1.0, paperMm.y);
    const double paddedScale = std::clamp(std::min(scaleX, scaleY), 0.1 * kActualSizePxPerMm, 8.0 * kActualSizePxPerMm);
    pxPerMm_ = std::min({paddedScale, wPx / paperMm.x, hPx / paperMm.y});

    paperOriginPx_ = QPointF(
        (wPx - paperMm.x * pxPerMm_) * 0.5,
        (hPx - paperMm.y * pxPerMm_) * 0.5);
    updateViewHover(-1);
    hoverGeometry_.reset();
    refreshNavigation();
    update();
}

Vec2 DraftingCanvas::widgetToPaperMm(const QPointF& widgetPt) const {
    const double H = sheet_ ? sheet_->paperDimensionsMm().y : 297.0;
    const double safeScale = std::max(1e-4, pxPerMm_);
    return {
        (widgetPt.x() - paperOriginPx_.x()) / safeScale,
        H - (widgetPt.y() - paperOriginPx_.y()) / safeScale,
    };
}

QPointF DraftingCanvas::paperMmToWidget(const Vec2& paperMm) const {
    const double H = sheet_ ? sheet_->paperDimensionsMm().y : 297.0;
    return QPointF(
        paperOriginPx_.x() + paperMm.x * pxPerMm_,
        paperOriginPx_.y() + (H - paperMm.y) * pxPerMm_);
}

int DraftingCanvas::hitTestView(const Vec2& paperMm) const {
    if (!sheet_) {
        return -1;
    }
    for (int i = static_cast<int>(sheet_->views.size()) - 1; i >= 0; --i) {
        const DraftingView& v = sheet_->views[static_cast<std::size_t>(i)];
        if (viewBoundsMm(v, 8).contains(paperMm.x, paperMm.y)) {
            return i;
        }
    }
    return -1;
}

void DraftingCanvas::selectAt(Vec2 p) {
    selectedDimensionIndex_ = selectedSymbolIndex_ = selectedViewIndex_ = -1;
    if (!sheet_) return;
    const auto near = [&](Vec2 q, double h){ return std::abs(p.x-q.x)<=8 && std::abs(p.y-q.y)<=h; };
    const auto overLabel = [&](const auto& item) {
        if (auto g = drafting_detail::annotationGeometry(item)) {
            for (const auto& [pos,text] : g->labels) {
                if (p.x >= pos.x-1 && p.x <= pos.x+QString::fromStdString(text).size()*2.7 &&
                    p.y >= pos.y-1 && p.y <= pos.y+3.8) return true;
            }
        }
        return false;
    };
    for (int i=int(sheet_->dimensions.size())-1; i>=0; --i) {
        const auto& dim = sheet_->dimensions[i];
        if (near(dim.textSheetMm,4) || overLabel(dim)) { selectedDimensionIndex_=i; break; }
    }
    if (selectedDimensionIndex_ < 0) {
        for (int i=int(sheet_->symbols.size())-1; i>=0; --i) {
            const auto& sym = sheet_->symbols[i];
            const Vec2 offset = p-sym.elbowSheetMm;
            const bool frame = sym.kind == DraftingSymbolKind::FeatureControlFrame &&
                               offset.x>=0 && offset.x<=46 && std::abs(offset.y)<=4;
            const bool roughness = sym.kind == DraftingSymbolKind::SurfaceRoughness &&
                                   offset.x>=-3 && offset.x<=20 && offset.y>=0 && offset.y<=12;
            if (near(sym.elbowSheetMm,5) || near(sym.attachSheetMm,5) || overLabel(sym) || frame || roughness) {
                selectedSymbolIndex_=i;
                break;
            }
        }
    }
    if (selectedDimensionIndex_<0 && selectedSymbolIndex_<0) selectedViewIndex_=hitTestView(p);
    positionActionBar();
    update();
}

bool DraftingCanvas::deleteSelectedAnnotationOrView() {
    if (!sheet_) return false;
    if (selectedDimensionIndex_>=0 && selectedDimensionIndex_<int(sheet_->dimensions.size())) {
        sheet_->dimensions.erase(sheet_->dimensions.begin()+selectedDimensionIndex_);
    } else if (selectedSymbolIndex_>=0 && selectedSymbolIndex_<int(sheet_->symbols.size())) {
        sheet_->symbols.erase(sheet_->symbols.begin()+selectedSymbolIndex_);
    } else if (sheet_->views.size()>1 && selectedViewIndex_>=0 && selectedViewIndex_<int(sheet_->views.size())) {
        const SafeTag id = sheet_->views[selectedViewIndex_].viewId;
        std::erase_if(sheet_->dimensions,[&](const auto& item){ return item.ownerViewId==id; });
        std::erase_if(sheet_->symbols,[&](const auto& item){ return item.ownerViewId==id; });
        for (auto& child : sheet_->views) {
            if (child.parentViewId == id) {
                child.parentViewId = kNullTag;
                child.sectionCutLineSheetMm.clear();
            }
        }
        sheet_->views.erase(sheet_->views.begin()+selectedViewIndex_);
    } else return false;
    draggingViewIndex_ = -1;
    setInteractiveMode(DraftingInteractiveMode::SelectAndMoveView);
    emit sheetModified();
    return true;
}

void DraftingCanvas::keyPressEvent(QKeyEvent* event) {
    if (canvasShortcut(*event)) {
        switch (event->key()) {
        case Qt::Key_F: zoomToFitSheet(); break;
        case Qt::Key_1: zoomToActualSize(); break;
        case Qt::Key_Minus: zoomBy(1 / kZoomStep, rect().center()); break;
        case Qt::Key_Plus: case Qt::Key_Equal: zoomBy(kZoomStep, rect().center()); break;
        case Qt::Key_Escape: exitTool(); break;
        }
        event->accept();
        return;
    }
    if ((event->key()==Qt::Key_Delete || event->key()==Qt::Key_Backspace) && deleteSelectedAnnotationOrView()) {
        event->accept();
        return;
    }
    QWidget::keyPressEvent(event);
}

bool DraftingCanvas::editSelectedAnnotation() {
    if (!sheet_) return false;
    bool accepted = false;
    if (selectedDimensionIndex_>=0 && selectedDimensionIndex_<int(sheet_->dimensions.size())) {
        accepted = openIsoDimensionEditorDialog(this, themeMode_, sheet_->dimensions[selectedDimensionIndex_]);
    } else if (selectedSymbolIndex_>=0 && selectedSymbolIndex_<int(sheet_->symbols.size())) {
        auto& sym = sheet_->symbols[selectedSymbolIndex_];
        switch (sym.kind) {
        case DraftingSymbolKind::FeatureControlFrame: accepted = openGdtFrameDialog(this, themeMode_, sym.fcf); break;
        case DraftingSymbolKind::SurfaceRoughness: accepted = openSurfaceRoughnessDialog(this,sym); break;
        case DraftingSymbolKind::BalloonCallout: {
            const int number = QInputDialog::getInt(this,tr("编辑球标"),tr("序号"),sym.balloonNumber,1,999,1,&accepted);
            if (accepted) setBalloonItem(sym, *sheet_, number);
            break;
        }
        default: {
            const QString text = QInputDialog::getText(this,tr("编辑标注"),tr("文字"),QLineEdit::Normal,
                                                       QString::fromStdString(sym.text),&accepted);
            if (accepted) sym.text=text.trimmed().toStdString();
        }
        }
    }
    if (accepted) { emit sheetModified(); update(); }
    return accepted;
}

ErrorCode DraftingCanvas::projectView(DraftingView& view, const DraftingView* parent) {
    if (usesAssembly(sheet_, assyDoc_))
        return assyDoc_ ? DraftingEngine::computeAssemblyViewProjection(view, *assyDoc_, parent) : ErrorCode::InvalidInput;
    if (partDoc_) return DraftingEngine::computePartViewProjection(view, *partDoc_, parent);
    return DraftingEngine::computeViewProjection(view, {}, parent);
}

bool DraftingCanvas::showSelectionMenu(Vec2 p, const QPoint& screenPoint) {
    selectAt(p);
    QMenu menu(this);
    if (selectedDimensionIndex_>=0 || selectedSymbolIndex_>=0) {
        auto* edit = menu.addAction(tr("编辑公差/文字..."));
        auto* remove = menu.addAction(tr("删除此标注 (Delete)"));
        const auto chosen = menu.exec(screenPoint);
        if (chosen == edit) editSelectedAnnotation();
        if (chosen == remove) deleteSelectedAnnotationOrView();
        return true;
    }
    if (selectedViewIndex_ < 0 && !sheet_->views.empty()) return false;
    if (mode_ != DraftingInteractiveMode::SelectAndMoveView) return false;
    DraftingView* view = selectedViewIndex_>=0 ? &sheet_->views[selectedViewIndex_] : nullptr;
    QAction *hidden=nullptr, *smooth=nullptr, *lock=nullptr, *remove=nullptr;
    QMenu *scale=nullptr, *hatch=nullptr;
    if (view) {
        scale = menu.addMenu(tr("修改视图比例"));
        for (const double value : {2.0,1.0,0.75,0.5,0.2}) {
            auto* a = scale->addAction(QString::fromStdString(drafting_detail::formatScaleRatio(value)));
            a->setData(value); a->setCheckable(true); a->setChecked(std::abs(view->scale-value)<1e-6);
        }
        hidden=menu.addAction(tr("切换隐藏虚线显示"));
        hidden->setCheckable(true); hidden->setChecked(view->showHiddenLines);
        smooth=menu.addAction(tr("切换光顺相切边"));
        smooth->setCheckable(true); smooth->setChecked(view->showSmoothEdges);
        lock=menu.addAction(tr("切换正交投影对齐锁"));
        lock->setCheckable(true); lock->setChecked(view->lockOrthographicAlignment);
        hatch=menu.addMenu(tr("修改剖面线材料样式"));
        const QStringList names{tr("金属"),tr("铸铁"),tr("铜合金"),tr("非金属"),tr("铝合金"),tr("无剖面线")};
        for (int i=0;i<names.size();++i) {
            auto* a=hatch->addAction(names[i]);
            a->setData(i); a->setCheckable(true); a->setChecked(i==int(view->hatchPattern));
        }
        remove=menu.addAction(tr("删除此视图"));
        remove->setEnabled(sheet_->views.size()>1);
        menu.addSeparator();
    }
    auto* toolsMenu=menu.addMenu(tr("视图与标注"));
    using Mode=DraftingInteractiveMode;
    const std::pair<QString,Mode> tools[] = {
        {tr("半剖视图"),Mode::PlaceHalfSectionView},{tr("局部剖视图"),Mode::PlaceBreakOutSectionView},
        {tr("断裂视图"),Mode::PlaceBrokenView},{tr("角度尺寸"),Mode::AddAngularDimension},
        {tr("倒角尺寸"),Mode::AddChamferDimension},{tr("坐标尺寸"),Mode::AddOrdinateDimension},
        {tr("孔与螺纹标注"),Mode::AddHoleThreadCallout},{tr("基准符号"),Mode::AddDatumTriangle},
        {tr("焊接符号"),Mode::AddWeldSymbol}
    };
    for (const auto& [label,mode] : tools) toolsMenu->addAction(label)->setData(int(mode));
    const auto* chosen=menu.exec(screenPoint);
    if (!chosen) return true;
    if (chosen->parent()==toolsMenu) { setInteractiveMode(Mode(chosen->data().toInt())); return true; }
    if (!view) return true;
    if (chosen==remove) { deleteSelectedAnnotationOrView(); return true; }
    if (chosen==lock) {
        view->lockOrthographicAlignment = !view->lockOrthographicAlignment;
    } else {
        DraftingView next=*view;
        if (chosen==hidden) next.showHiddenLines=!next.showHiddenLines;
        else if (chosen==smooth) next.showSmoothEdges=!next.showSmoothEdges;
        else if (chosen->parent()==scale) next.scale=chosen->data().toDouble();
        else if (chosen->parent()==hatch) {
            next.hatchPattern=HatchPatternKind(chosen->data().toInt());
            next.useMaterialHatch=false;
        }
        else return true;
        const auto it = std::find_if(sheet_->views.begin(),sheet_->views.end(),[&](const auto& v){return v.viewId==next.parentViewId;});
        const double ratio=next.scale/std::max(1e-9,view->scale);
        next.breakOutCenterLocalMm=next.breakOutCenterLocalMm*ratio;
        next.breakOutRadiusMm*=ratio;
        if (projectView(next,it==sheet_->views.end() ? nullptr : &*it)!=ErrorCode::Ok) {
            postPrompt(tr("无法从当前模型重新计算此视图"));
            return true;
        }
        auto rescale=[&](Vec2 p){ return view->sheetPositionMm+(p-view->sheetPositionMm)*ratio; };
        auto rescaleAnchor = [&](Vec2 point) {
            if (!view->hasAxisBreak || ratio == 1.0) return rescale(point);
            return next.modelToSheetPoint(view->sheetToModelPoint(point));
        };
        for (auto& dim : sheet_->dimensions) {
            if (dim.ownerViewId!=view->viewId) continue;
            dim.p1SheetMm=rescaleAnchor(dim.p1SheetMm); dim.p2SheetMm=rescaleAnchor(dim.p2SheetMm);
            dim.textSheetMm=rescale(dim.textSheetMm);
            if (dim.kind==Dimension2DKind::Angular) dim.angularVertexSheetMm=rescale(dim.angularVertexSheetMm);
        }
        for (auto& sym : sheet_->symbols) if (sym.ownerViewId==view->viewId) {
            sym.attachSheetMm=rescaleAnchor(sym.attachSheetMm); sym.elbowSheetMm=rescale(sym.elbowSheetMm);
        }
        *view=std::move(next);
        if (view == &sheet_->views.front() && chosen->parent() == scale)
            sheet_->titleBlock.scaleText = drafting_detail::formatScaleRatio(view->scale);
        for (auto& child : sheet_->views) if (child.parentViewId==view->viewId && &child!=view) {
            for (auto& pt : child.sectionCutLineSheetMm) pt=rescale(pt);
            if (child.orientation==StandardViewOrientation::DetailMagnified) {
                child.detailCenterInParentMm=child.detailCenterInParentMm*ratio;
                child.detailCaptureRadiusMm*=ratio;
                DraftingEngine::computeViewProjection(child,{},view);
            }
        }
    }
    emit sheetModified();
    positionActionBar();
    update();
    return true;
}

std::optional<DraftingCanvas::SnapLineHit> DraftingCanvas::snapViewGeometry(
    const Vec2& paperMm,
    double snapTolPaperMm) const {
    if (!sheet_) {
        return std::nullopt;
    }

    double bestScore = snapTolPaperMm;
    std::optional<SnapLineHit> bestHit;

    for (const DraftingView& view : sheet_->views) {
        const double safeScale = std::max(1e-9, view.scale);

        for (const ProjectedLine2D& line : view.lines) {
            if (line.role == ProjectedLine2D::LayerRole::SectionHatch || line.polylinePaperMm.size() < 2) {
                continue;
            }

            const bool needStraight = mode_ == DraftingInteractiveMode::AddAngularDimension ||
                                      mode_ == DraftingInteractiveMode::AddChamferDimension;
            const bool needCircle = mode_ == DraftingInteractiveMode::AddHoleThreadCallout ||
                                    mode_ == DraftingInteractiveMode::AddDiameterDimension ||
                                    mode_ == DraftingInteractiveMode::AddRadiusDimension;
            if ((needCircle || needStraight) && line.role != ProjectedLine2D::LayerRole::VisibleOuter &&
                line.role != ProjectedLine2D::LayerRole::HiddenDashed) continue;
            if (needStraight && (line.isCircleOrArc || line.polylinePaperMm.size()!=2)) continue;
            if (needCircle && !line.isCircleOrArc) continue;
            // A closed, noncircular projection has no pair of linear witness points.
            if (mode_ == DraftingInteractiveMode::AddSmartDimension && !line.isCircleOrArc &&
                line.trueEdgeLengthMm > 0 && (line.polylinePaperMm.back()-line.polylinePaperMm.front()).lengthSq() < 1e-12)
                continue;

            Vec2 closest, first, second;
            double distance = std::numeric_limits<double>::infinity();
            for (size_t i=1; i<line.polylinePaperMm.size(); ++i) {
                const Vec2 a = view.sheetPositionMm + line.polylinePaperMm[i-1];
                const Vec2 b = view.sheetPositionMm + line.polylinePaperMm[i];
                Vec2 candidate;
                const double d = pointToSegmentDistance(paperMm,a,b,&candidate);
                if (d < distance) {
                    distance = d;
                    closest = candidate;
                    first = a;
                    second = b;
                }
            }
            SnapLineHit hit;
            hit.viewId = view.viewId;
            if (line.isCircleOrArc && line.arcRadiusModelMm > 0) {
                const Vec2 center = view.sheetPositionMm + line.arcCenterLocalMm;
                const bool full = (line.polylinePaperMm.back()-line.polylinePaperMm.front()).lengthSq()<1e-8;
                if (full && (paperMm-center).length() < distance) {
                    distance = (paperMm-center).length();
                    closest = center + Vec2{1,0}*line.arcRadiusModelMm*safeScale;
                }
                hit.isArcOrCircle = true;
                hit.centerSheetMm = center;
                hit.p1SheetMm = center + (closest-center).normalized()*line.arcRadiusModelMm*safeScale;
                hit.p2SheetMm = center - (hit.p1SheetMm-center);
                hit.pickedSheetMm = hit.p1SheetMm;
                hit.trueModelLengthOrDia = 2*line.arcRadiusModelMm;
                distance -= 0.05;
            } else {
                hit.p1SheetMm = first;
                hit.p2SheetMm = second;
                hit.centerSheetMm = (first+second)*0.5;
                hit.pickedSheetMm = closest;
                hit.straightEdge = line.polylinePaperMm.size()==2;
                hit.trueModelLengthOrDia = (view.sheetToModelPoint(second)-view.sheetToModelPoint(first)).length();
                if (line.unbrokenModelEndpoints) {
                    const auto& [a,b] = *line.unbrokenModelEndpoints;
                    hit.fullEdgeSheetMm = std::make_pair(view.modelToSheetPoint(a),view.modelToSheetPoint(b));
                    hit.trueModelLengthOrDia = (b-a).length();
                }
                if (line.trueEdgeLengthMm > 0.0) {
                    hit.trueModelLengthOrDia = line.trueEdgeLengthMm;
                    if (!hit.straightEdge && mode_ == DraftingInteractiveMode::AddSmartDimension) {
                        hit.fullEdgeSheetMm = std::make_pair(view.sheetPositionMm + line.polylinePaperMm.front(),
                                                             view.sheetPositionMm + line.polylinePaperMm.back());
                        hit.centerSheetMm = (hit.fullEdgeSheetMm->first + hit.fullEdgeSheetMm->second) * 0.5;
                    }
                }
            }
            if (distance < bestScore) {
                bestScore = distance;
                bestHit = hit;
            }
        }
    }

    return bestHit;
}

void DraftingCanvas::renderSheetToPainter(
    QPainter& painter,
    const QRectF& targetPaperRectPx,
    bool forExport) const {
    if (!sheet_ || targetPaperRectPx.width() <= 1.0 || targetPaperRectPx.height() <= 1.0) {
        return;
    }

    const Vec2 paperMm = sheet_->paperDimensionsMm();
    const double W = paperMm.x;
    const double H = paperMm.y;
    const double sx = targetPaperRectPx.width() / W;
    const double sy = targetPaperRectPx.height() / H;
    const double scalePxPerMm = 0.5 * (sx + sy);

    auto toPt = [&](double xMm, double yMm) noexcept -> QPointF {
        return QPointF(
            targetPaperRectPx.left() + xMm * sx,
            targetPaperRectPx.bottom() - yMm * sy);
    };
    auto toRect = [&](double xLeftMm, double yBottomMm, double wMm, double hMm) noexcept -> QRectF {
        const QPointF tl = toPt(xLeftMm, yBottomMm + hMm);
        return QRectF(tl.x(), tl.y(), wMm * sx, hMm * sy);
    };
    auto makePenMm = [&](const QColor& color, double widthMm, Qt::PenStyle style = Qt::SolidLine) -> QPen {
        QPen p(color);
        p.setWidthF(std::max(forExport ? 0.5 : 0.9, widthMm * scalePxPerMm));
        p.setStyle(style);
        p.setCapStyle(Qt::FlatCap);
        p.setJoinStyle(Qt::MiterJoin);
        return p;
    };
    auto makeFontMm = [&](double heightMm, bool bold = false) -> QFont {
        QFont f = ds::uiFont();
        f.setPixelSize(std::max(6, static_cast<int>(std::lround(heightMm * scalePxPerMm))));
        f.setBold(bold);
        return f;
    };

    painter.save();
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setRenderHint(QPainter::TextAntialiasing, true);

    // 1. Engineering Paper Sheet Fill
    painter.fillRect(targetPaperRectPx, QColor(255, 255, 255));
    painter.setBrush(Qt::NoBrush);
    if (!forExport) {
        painter.setPen(QPen(QColor(120, 117, 110), 1.0));
        painter.drawRect(targetPaperRectPx);
        if (gridSnap_ && zoomPercent() >= 80) {
            QColor dot = ds::palette(themeMode_).borderSubtle;
            dot.setAlpha(60);
            painter.setPen(QPen(dot, 1.5, Qt::SolidLine, Qt::RoundCap));
            for (int y = 10; y < H; y += 10)
                for (int x = 10; x < W; x += 10) painter.drawPoint(toPt(x, y));
        }
    }

    // 2. Authentic GB/T 14689 Sheet Border (25 mm left binding margin, 10/5 mm outer margins + zone grid)
    const double marginLeft = 25.0;
    const double marginOuter = (W > 450.0) ? 10.0 : 5.0;
    const double innerX0 = marginLeft;
    const double innerY0 = marginOuter;
    const double innerW = W - marginLeft - marginOuter;
    const double innerH = H - 2.0 * marginOuter;

    // Outer zone reference frame
    painter.setPen(makePenMm(QColor(78, 76, 72), 0.18));
    painter.drawRect(toRect(marginOuter * 0.45, marginOuter * 0.45, W - marginOuter * 0.9, H - marginOuter * 0.9));

    // Thick inner drawing frame (0.60 mm)
    painter.setPen(makePenMm(QColor(14, 13, 12), 0.60));
    painter.drawRect(toRect(innerX0, innerY0, innerW, innerH));

    // Centering marks on 4 sides (GB/T 14689)
    painter.setPen(makePenMm(QColor(14, 13, 12), 0.45));
    const double midX = innerX0 + innerW * 0.5;
    const double midY = innerY0 + innerH * 0.5;
    painter.drawLine(toPt(midX, H - marginOuter * 0.45), toPt(midX, H - marginOuter - 3.5));
    painter.drawLine(toPt(midX, marginOuter * 0.45), toPt(midX, marginOuter + 3.5));
    painter.drawLine(toPt(marginLeft - 4.0, midY), toPt(marginLeft + 3.5, midY));
    painter.drawLine(toPt(W - marginOuter * 0.45, midY), toPt(W - marginOuter - 3.5, midY));

    // Zone grid letters (A..F) & numbers (1..8)
    painter.setPen(makePenMm(QColor(62, 60, 56), 0.18));
    painter.setFont(makeFontMm(2.4, false));
    const int nZoneCols = std::max(4, static_cast<int>(std::round(innerW / 62.0)));
    const int nZoneRows = std::max(4, static_cast<int>(std::round(innerH / 62.0)));
    for (int c = 0; c < nZoneCols; ++c) {
        const double zx0 = innerX0 + (innerW * c) / nZoneCols;
        const double zx1 = innerX0 + (innerW * (c + 1)) / nZoneCols;
        if (c > 0) {
            painter.drawLine(toPt(zx0, H - marginOuter), toPt(zx0, H - marginOuter * 0.45));
            painter.drawLine(toPt(zx0, marginOuter * 0.45), toPt(zx0, marginOuter));
        }
        const QString label = QString::number(c + 1);
        painter.drawText(toRect(zx0, H - marginOuter, zx1 - zx0, marginOuter * 0.55), Qt::AlignCenter, label);
        painter.drawText(toRect(zx0, marginOuter * 0.45, zx1 - zx0, marginOuter * 0.55), Qt::AlignCenter, label);
    }
    for (int r = 0; r < nZoneRows; ++r) {
        const double zyBottom = innerY0 + innerH - (innerH * (r + 1)) / nZoneRows;
        const double zH = innerH / nZoneRows;
        if (r > 0) {
            painter.drawLine(toPt(W - marginOuter, zyBottom + zH), toPt(W - marginOuter * 0.45, zyBottom + zH));
        }
        const QString rowLabel(QChar('A' + r));
        painter.drawText(toRect(W - marginOuter, zyBottom, marginOuter * 0.55, zH), Qt::AlignCenter, rowLabel);
    }

    // 3. Standard Chinese GB/T 10609.1 Title Block (180 mm wide bottom-right)
    const double tbW = std::min(180.0, innerW - 10.0);
    const double tbH = 56.0;
    const double tbX = innerX0 + innerW - tbW;
    const double tbY = innerY0;

    painter.fillRect(toRect(tbX, tbY, tbW, tbH), QColor(255, 255, 255));
    painter.setPen(makePenMm(QColor(14, 13, 12), 0.50));
    painter.drawRect(toRect(tbX, tbY, tbW, tbH));

    const double leftSplit = tbX + tbW * 0.46;
    painter.setPen(makePenMm(QColor(30, 29, 27), 0.25));
    painter.drawLine(toPt(leftSplit, tbY), toPt(leftSplit, tbY + tbH));

    // Left signature & spec grid (8 rows x 7 mm)
    for (int i = 1; i < 8; ++i) {
        painter.drawLine(toPt(tbX, tbY + i * 7.0), toPt(leftSplit, tbY + i * 7.0));
    }
    const double sigColRole = tbX + (leftSplit - tbX) * 0.22;
    const double sigColName = tbX + (leftSplit - tbX) * 0.56;
    painter.drawLine(toPt(sigColRole, tbY), toPt(sigColRole, tbY + 28.0));
    painter.drawLine(toPt(sigColName, tbY), toPt(sigColName, tbY + 28.0));

    // Right cells: [0..16]=DrawingNo, [16..34]=Title, [34..45]=Mat/Mass/Scale/Projection, [45..56]=Company
    painter.drawLine(toPt(leftSplit, tbY + 16.0), toPt(tbX + tbW, tbY + 16.0));
    painter.drawLine(toPt(leftSplit, tbY + 34.0), toPt(tbX + tbW, tbY + 34.0));
    painter.drawLine(toPt(leftSplit, tbY + 45.0), toPt(tbX + tbW, tbY + 45.0));

    const double rightW = (tbX + tbW) - leftSplit;
    const double mc1 = leftSplit + rightW * 0.34;
    const double mc2 = leftSplit + rightW * 0.62;
    const double mc3 = leftSplit + rightW * 0.80;
    painter.drawLine(toPt(mc1, tbY + 34.0), toPt(mc1, tbY + 45.0));
    painter.drawLine(toPt(mc2, tbY + 34.0), toPt(mc2, tbY + 45.0));
    painter.drawLine(toPt(mc3, tbY + 34.0), toPt(mc3, tbY + 45.0));

    painter.setPen(QColor(22, 21, 19));
    painter.setFont(makeFontMm(2.5, false));
    const auto date = QString::fromStdString(drafting_detail::issueDate(*sheet_));
    painter.drawText(toRect(tbX, tbY + 21.0, sigColRole - tbX, 7.0), Qt::AlignCenter, QStringLiteral("设计"));
    painter.drawText(toRect(sigColRole, tbY + 21.0, sigColName - sigColRole, 7.0), Qt::AlignCenter, QString::fromUtf8(sheet_->titleBlock.designer.c_str()));
    painter.drawText(toRect(sigColName, tbY + 21.0, leftSplit - sigColName, 7.0), Qt::AlignCenter, date);

    painter.drawText(toRect(tbX, tbY + 14.0, sigColRole - tbX, 7.0), Qt::AlignCenter, QStringLiteral("审核"));
    painter.drawText(toRect(sigColRole, tbY + 14.0, sigColName - sigColRole, 7.0), Qt::AlignCenter, QString::fromUtf8(sheet_->titleBlock.checker.c_str()));
    painter.drawText(toRect(sigColName, tbY + 14.0, leftSplit - sigColName, 7.0), Qt::AlignCenter, date);

    painter.drawText(toRect(tbX, tbY + 7.0, sigColRole - tbX, 7.0), Qt::AlignCenter, QStringLiteral("工艺"));
    painter.drawText(toRect(tbX, tbY, sigColRole - tbX, 7.0), Qt::AlignCenter, QStringLiteral("批准"));

    painter.drawText(toRect(tbX + 2.0, tbY + 49.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignLeft | Qt::AlignVCenter, thirdAngle(*sheet_)
                     ? QStringLiteral("第三角投影") : QStringLiteral("标准: GB/T 14689 (第一角投影)"));
    painter.drawText(toRect(tbX + 2.0, tbY + 42.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("尺寸单位: mm (毫米)"));
    painter.drawText(toRect(tbX + 2.0, tbY + 35.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignLeft | Qt::AlignVCenter, QString::fromStdString("阶段  " + drafting_detail::stageText(*sheet_)));
    painter.drawText(toRect(tbX + 2.0, tbY + 28.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("共 1 张    第 1 张"));

    painter.setPen(QColor(90, 87, 82));
    painter.setFont(makeFontMm(2.0, false));
    painter.drawText(toRect(leftSplit + 1.2, tbY + 41.0, mc1 - leftSplit - 2.0, 3.6), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("材料"));
    painter.drawText(toRect(mc1 + 1.2, tbY + 41.0, mc2 - mc1 - 2.0, 3.6), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("质量"));
    painter.drawText(toRect(mc2 + 1.2, tbY + 41.0, mc3 - mc2 - 2.0, 3.6), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("比例"));
    painter.drawText(toRect(leftSplit + 1.5, tbY + 30.0, rightW - 3.0, 3.6), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("图样名称"));
    painter.drawText(toRect(leftSplit + 1.5, tbY + 12.0, rightW - 3.0, 3.6), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("图样代号"));

    painter.setPen(QColor(17, 16, 14));
    painter.setFont(makeFontMm(2.8, true));
    painter.drawText(toRect(leftSplit + 1.0, tbY + 34.2, mc1 - leftSplit - 2.0, 6.8), Qt::AlignCenter, QString::fromUtf8(sheet_->titleBlock.materialText.c_str()));
    painter.drawText(toRect(mc1 + 1.0, tbY + 34.2, mc2 - mc1 - 2.0, 6.8), Qt::AlignCenter, QString::fromUtf8(sheet_->titleBlock.massText.c_str()));
    painter.drawText(toRect(mc2 + 1.0, tbY + 34.2, mc3 - mc2 - 2.0, 6.8), Qt::AlignCenter, QString::fromUtf8(sheet_->titleBlock.scaleText.c_str()));

    // Projection cone trapezoid + Twin Concentric Circles Symbol
    {
        const double symMidY = tbY + 39.5;
        const double circCx = mc3 + 13.5;
        const double trapXNear = mc3 + (thirdAngle(*sheet_) ? 8.5 : 2.2);
        const double trapXFar = mc3 + (thirdAngle(*sheet_) ? 2.2 : 8.5);

        painter.setPen(makePenMm(QColor(17, 16, 14), 0.28));
        QPolygonF frustum;
        frustum << toPt(trapXNear, symMidY - 1.5)
                << toPt(trapXFar, symMidY - 3.0)
                << toPt(trapXFar, symMidY + 3.0)
                << toPt(trapXNear, symMidY + 1.5);
        painter.drawPolygon(frustum);
        painter.drawEllipse(toPt(circCx, symMidY), 1.5 * sx, 1.5 * sy);
        painter.drawEllipse(toPt(circCx, symMidY), 3.0 * sx, 3.0 * sy);

        painter.setPen(makePenMm(QColor(184, 29, 36), 0.16, Qt::DashDotLine));
        painter.drawLine(toPt(mc3 + 1.0, symMidY), toPt(tbX + tbW - 1.0, symMidY));
        painter.drawLine(toPt(circCx, symMidY - 3.8), toPt(circCx, symMidY + 3.8));
    }

    painter.setPen(QColor(17, 16, 14));
    painter.setFont(makeFontMm(3.6, true));
    painter.drawText(toRect(leftSplit + 2.0, tbY + 45.0, rightW - 4.0, 11.0), Qt::AlignCenter, QString::fromUtf8(sheet_->titleBlock.companyName.c_str()));
    painter.setFont(makeFontMm(4.6, true));
    painter.drawText(toRect(leftSplit + 2.0, tbY + 16.0, rightW - 4.0, 14.5), Qt::AlignCenter, QString::fromUtf8(sheet_->titleBlock.drawingTitle.c_str()));
    painter.setFont(makeFontMm(3.9, true));
    painter.drawText(toRect(leftSplit + 2.0, tbY, rightW - 4.0, 12.5), Qt::AlignCenter, QString::fromUtf8(sheet_->titleBlock.drawingNumber.c_str()));

    // 4. BOM Parts List Table stacked directly above Title Block
    double bomTopY = tbY + tbH;
    if (!sheet_->bomRows.empty()) {
        const double rowH = 7.0;
        const double hdrH = 7.8;
        const int nRows = static_cast<int>(sheet_->bomRows.size());
        const double totalBomH = hdrH + nRows * rowH;
        bomTopY = tbY + tbH + totalBomH;

        painter.fillRect(toRect(tbX, tbY + tbH, tbW, totalBomH), QColor(255, 255, 255));
        painter.setPen(makePenMm(QColor(14, 13, 12), 0.40));
        painter.drawRect(toRect(tbX, tbY + tbH, tbW, totalBomH));

        const std::array<double, 7> colFracs = {0.08, 0.23, 0.25, 0.08, 0.16, 0.10, 0.10};
        const std::array<const char*, 7> colTitles = {"序号", "代号", "名称", "数量", "材料", "单重(kg)", "总重(kg)"};
        std::array<double, 8> colX{};
        colX[0] = tbX;

        painter.setPen(makePenMm(QColor(30, 29, 27), 0.22));
        for (std::size_t c = 0; c < 7; ++c) {
            colX[c + 1] = colX[c] + tbW * colFracs[c];
            if (c < 6) {
                painter.drawLine(toPt(colX[c + 1], tbY + tbH), toPt(colX[c + 1], bomTopY));
            }
        }

        const double hdrBottom = bomTopY - hdrH;
        painter.fillRect(toRect(tbX + 0.2, hdrBottom, tbW - 0.4, hdrH - 0.2), QColor(246, 244, 238));
        painter.drawLine(toPt(tbX, hdrBottom), toPt(tbX + tbW, hdrBottom));

        painter.setPen(QColor(17, 16, 14));
        painter.setFont(makeFontMm(2.4, true));
        for (std::size_t c = 0; c < 7; ++c) {
            painter.drawText(
                toRect(colX[c], hdrBottom, colX[c + 1] - colX[c], hdrH),
                Qt::AlignCenter,
                QString::fromUtf8(colTitles[c]));
        }

        painter.setFont(makeFontMm(2.4, false));
        for (int r = 0; r < nRows; ++r) {
            const double ry = tbY + tbH + r * rowH;
            if (r > 0) {
                painter.drawLine(toPt(tbX, ry), toPt(tbX + tbW, ry));
            }
            const BomRow& row = sheet_->bomRows[static_cast<std::size_t>(r)];
            painter.drawText(toRect(colX[0], ry, colX[1] - colX[0], rowH), Qt::AlignCenter, QString::number(row.itemNumber));
            painter.drawText(toRect(colX[1] + 0.8, ry, colX[2] - colX[1] - 1.6, rowH), Qt::AlignCenter, QString::fromUtf8(row.partNumber.c_str()));
            painter.drawText(toRect(colX[2] + 0.8, ry, colX[3] - colX[2] - 1.6, rowH), Qt::AlignCenter, QString::fromUtf8(row.partName.c_str()));
            painter.drawText(toRect(colX[3], ry, colX[4] - colX[3], rowH), Qt::AlignCenter, QString::number(row.quantity));
            painter.drawText(toRect(colX[4] + 0.8, ry, colX[5] - colX[4] - 1.6, rowH), Qt::AlignCenter, QString::fromUtf8(row.materialName.c_str()));
            painter.drawText(toRect(colX[5], ry, colX[6] - colX[5], rowH), Qt::AlignCenter, QString::number(row.unitMassKg, 'g', 6));
            painter.drawText(toRect(colX[6], ry, colX[7] - colX[6], rowH), Qt::AlignCenter, QString::number(row.totalMassKg, 'g', 6));
        }
    }

    // 5. Technical Requirements above BOM (or left of Title Block if tall)
    if (!sheet_->titleBlock.technicalRequirements.empty()) {
        const double lineStep = 5.4;
        const auto reqRect = technicalRequirementsRect(*sheet_);
        const double reqX = reqRect.x();
        const double reqBottomY = reqRect.y();
        const double headerY = reqBottomY + static_cast<double>(sheet_->titleBlock.technicalRequirements.size()) * lineStep;

        painter.setPen(QColor(17, 16, 14));
        painter.setFont(makeFontMm(3.3, true));
        painter.drawText(toRect(reqX, headerY, 90.0, lineStep + 1.2), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("技术要求"));

        painter.setFont(makeFontMm(2.6, false));
        for (std::size_t i = 0; i < sheet_->titleBlock.technicalRequirements.size(); ++i) {
            const double iy = headerY - static_cast<double>(i + 1) * lineStep;
            painter.drawText(
                toRect(reqX, iy, 172.0, lineStep),
                Qt::AlignLeft | Qt::AlignVCenter,
                QString::fromUtf8(sheet_->titleBlock.technicalRequirements[i].c_str()));
        }
    }

    // Helper for filled 15-deg ISO arrowheads
    auto drawIsoArrowhead = [&](const Vec2& tipMm, const Vec2& intoShaftDirMm, const QColor& col = QColor(17, 16, 14)) {
        const Vec2 u = intoShaftDirMm.normalized();
        const Vec2 perp{-u.y, u.x};
        constexpr double kArrowLen = 3.2;
        constexpr double kArrowHalfW = 0.52;
        QPolygonF poly;
        poly << toPt(tipMm.x, tipMm.y)
             << toPt(tipMm.x + u.x * kArrowLen + perp.x * kArrowHalfW, tipMm.y + u.y * kArrowLen + perp.y * kArrowHalfW)
             << toPt(tipMm.x + u.x * kArrowLen - perp.x * kArrowHalfW, tipMm.y + u.y * kArrowLen - perp.y * kArrowHalfW);
        painter.save();
        painter.setPen(Qt::NoPen);
        painter.setBrush(col);
        painter.drawPolygon(poly);
        painter.restore();
    };

    // 6. Render All Drafting Views
    const std::array<ProjectedLine2D::LayerRole, 6> kLayerOrder = {
        ProjectedLine2D::LayerRole::SectionHatch,
        ProjectedLine2D::LayerRole::HiddenDashed,
        ProjectedLine2D::LayerRole::Centerline,
        ProjectedLine2D::LayerRole::BendLine,
        ProjectedLine2D::LayerRole::VisibleSmooth,
        ProjectedLine2D::LayerRole::VisibleOuter,
    };

    for (std::size_t vIdx = 0; vIdx < sheet_->views.size(); ++vIdx) {
        const DraftingView& view = sheet_->views[vIdx];

        for (ProjectedLine2D::LayerRole role : kLayerOrder) {
            QPen pen;
            switch (role) {
            case ProjectedLine2D::LayerRole::SectionHatch:
                pen = makePenMm(QColor(49, 47, 44), 0.18, Qt::SolidLine);
                break;
            case ProjectedLine2D::LayerRole::HiddenDashed:
                pen = makePenMm(forExport ? QColor(36, 35, 32) : QColor(122, 116, 104), 0.25, Qt::CustomDashLine);
                pen.setDashPattern({12.0, 6.0});
                break;
            case ProjectedLine2D::LayerRole::Centerline:
                pen = makePenMm(QColor(184, 29, 36), 0.18, Qt::CustomDashLine);
                pen.setDashPattern({24.0, 6.0, 4.0, 6.0});
                break;
            case ProjectedLine2D::LayerRole::BendLine:
                pen = makePenMm(QColor(123, 44, 191), 0.22, Qt::DashDotDotLine);
                break;
            case ProjectedLine2D::LayerRole::VisibleSmooth:
                pen = makePenMm(QColor(32, 31, 28), 0.25, Qt::SolidLine);
                break;
            case ProjectedLine2D::LayerRole::VisibleOuter:
                pen = makePenMm(QColor(12, 11, 10), 0.50, Qt::SolidLine);
                break;
            }
            painter.setPen(pen);

            for (const ProjectedLine2D& line : view.lines) {
                if (line.role != role || line.polylinePaperMm.size() < 2) {
                    continue;
                }
                QPolygonF qpoly;
                qpoly.reserve(static_cast<qsizetype>(line.polylinePaperMm.size()));
                for (const Vec2& p : line.polylinePaperMm) {
                    qpoly.append(toPt(view.sheetPositionMm.x + p.x, view.sheetPositionMm.y + p.y));
                }
                painter.drawPolyline(qpoly);
            }
        }

        // View callout notes (e.g., sheet metal bend notes)
        painter.setPen(QColor(30, 29, 26));
        painter.setFont(makeFontMm(2.5, false));
        for (const auto& [localPos, noteStr] : view.viewNotes) {
            const double nx = view.sheetPositionMm.x + localPos.x;
            const double ny = view.sheetPositionMm.y + localPos.y;
            painter.drawText(
                toRect(nx - 28.0, ny + 0.8, 56.0, 4.5),
                Qt::AlignCenter,
                QString::fromUtf8(noteStr.c_str()));
        }

        // View title / section header ("A-A") / detail header ("局部放大 B (2:1)") / scale label
        {
            if (view.orientation == StandardViewOrientation::SectionAA || view.orientation == StandardViewOrientation::HalfSectionAA) {
                const std::string lbl = view.sectionLabel.empty() ? "A" : view.sectionLabel;
                std::string header = lbl + "-" + lbl;
                if (std::abs(view.scale - 1.0) > 1e-3) {
                    header += " (" + drafting_detail::formatScaleRatio(view.scale) + ")";
                }
                const double headerY = view.sheetPositionMm.y + view.localBounds2D.maxPt.y + 2.8;
                painter.setPen(forExport ? QColor(17, 16, 14) : QColor(28, 27, 24));
                painter.setFont(makeFontMm(3.6, true));
                painter.drawText(
                    toRect(view.sheetPositionMm.x - 40.0, headerY, 80.0, 5.6),
                    Qt::AlignCenter,
                    QString::fromUtf8(header.c_str()));
            } else if (view.orientation == StandardViewOrientation::DetailMagnified) {
                const std::string lbl = view.detailLabel.empty() ? "B" : view.detailLabel;
                const std::string header = "局部放大 " + lbl + " (" + drafting_detail::formatScaleRatio(view.scale) + ")";
                const double headerY = view.sheetPositionMm.y + view.localBounds2D.maxPt.y + 2.8;
                painter.setPen(forExport ? QColor(17, 16, 14) : QColor(28, 27, 24));
                painter.setFont(makeFontMm(3.4, true));
                painter.drawText(
                    toRect(view.sheetPositionMm.x - 44.0, headerY, 88.0, 5.6),
                    Qt::AlignCenter,
                    QString::fromUtf8(header.c_str()));
            } else if (view.orientation == StandardViewOrientation::SheetMetalFlatPattern ||
                       std::abs(view.scale - 1.0) > 1e-3 || !forExport) {
                const std::string caption = view.name + " (" + drafting_detail::formatScaleRatio(view.scale) + ")";
                const double labelY = view.sheetPositionMm.y + view.localBounds2D.minPt.y - 8.0;
                painter.setPen(forExport ? QColor(17, 16, 14) : QColor(78, 74, 66));
                painter.setFont(makeFontMm(2.6, false));
                painter.drawText(
                    toRect(view.sheetPositionMm.x - 36.0, labelY, 72.0, 5.2),
                    Qt::AlignCenter,
                    QString::fromUtf8(caption.c_str()));
            }
        }

        // Draw parent-view indicators for Section A-A cutting line (GB/T 4458.1) & Detail B capture circle
        if (view.orientation == StandardViewOrientation::SectionAA || view.orientation == StandardViewOrientation::HalfSectionAA) {
            Vec2 cutA{0.0, 0.0};
            Vec2 cutB{0.0, 0.0};
            bool hasCutLine = false;
            if (view.sectionCutLineSheetMm.size() >= 2) {
                cutA = view.sectionCutLineSheetMm.front();
                cutB = view.sectionCutLineSheetMm.back();
                hasCutLine = ((cutB - cutA).lengthSq() > 1e-4);
            } else if (view.parentViewId != kNullTag) {
                for (const DraftingView& pv : sheet_->views) {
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
                const QColor cutInk = forExport ? QColor(12, 11, 10) : QColor(22, 21, 19);
                const QString qSecLbl = QString::fromUtf8((view.sectionLabel.empty() ? "A" : view.sectionLabel).c_str());

                // Thin dash-dot connecting line
                QPen connectPen = makePenMm(QColor(184, 29, 36), 0.18, Qt::CustomDashLine);
                connectPen.setDashPattern({22.0, 5.0, 4.0, 5.0});
                painter.setPen(connectPen);
                if (view.sectionCutLineSheetMm.size() > 2) {
                    QPolygonF cutPoly;
                    for (const Vec2& cp : view.sectionCutLineSheetMm) {
                        cutPoly.append(toPt(cp.x, cp.y));
                    }
                    painter.drawPolyline(cutPoly);
                } else {
                    painter.drawLine(toPt(cutA.x, cutA.y), toPt(cutB.x, cutB.y));
                }

                // GB/T 4458.1 thick cutting-plane end-bars (0.70 mm)
                painter.setPen(makePenMm(cutInk, 0.70, Qt::SolidLine));
                painter.drawLine(toPt(cutA.x - u.x * 1.5, cutA.y - u.y * 1.5), toPt(cutA.x + u.x * 5.5, cutA.y + u.y * 5.5));
                painter.drawLine(toPt(cutB.x - u.x * 5.5, cutB.y - u.y * 5.5), toPt(cutB.x + u.x * 1.5, cutB.y + u.y * 1.5));

                // Perpendicular projection direction arrows + "A" / "A" letters
                const Vec2 tailA = cutA - sightDir * 6.8;
                const Vec2 tailB = cutB - sightDir * 6.8;
                painter.setPen(makePenMm(cutInk, 0.25, Qt::SolidLine));
                painter.drawLine(toPt(tailA.x, tailA.y), toPt(cutA.x, cutA.y));
                painter.drawLine(toPt(tailB.x, tailB.y), toPt(cutB.x, cutB.y));
                drawIsoArrowhead(cutA, -sightDir, cutInk);
                drawIsoArrowhead(cutB, -sightDir, cutInk);

                painter.setPen(cutInk);
                painter.setFont(makeFontMm(3.4, true));
                const Vec2 lblA = tailA - u * 3.8;
                const Vec2 lblB = tailB + u * 3.8;
                painter.drawText(toRect(lblA.x - 3.2, lblA.y - 2.6, 6.4, 5.2), Qt::AlignCenter, qSecLbl);
                painter.drawText(toRect(lblB.x - 3.2, lblB.y - 2.6, 6.4, 5.2), Qt::AlignCenter, qSecLbl);
            }
        } else if (view.orientation == StandardViewOrientation::DetailMagnified && view.parentViewId != kNullTag) {
            for (const DraftingView& pv : sheet_->views) {
                if (pv.viewId != view.parentViewId) {
                    continue;
                }
                const Vec2 capCenter = pv.sheetPositionMm + view.detailCenterInParentMm;
                const double capR = std::max(2.0, view.detailCaptureRadiusMm);
                const QColor capCol = forExport ? QColor(17, 16, 14) : QColor(140, 106, 14);
                painter.setPen(makePenMm(capCol, 0.18, Qt::SolidLine));
                painter.setBrush(Qt::NoBrush);
                painter.drawEllipse(toPt(capCenter.x, capCenter.y), capR * sx, capR * sy);

                // Thin radial leader + shelf with label "B"
                const Vec2 rim = capCenter + Vec2{0.70710678 * capR, 0.70710678 * capR};
                const Vec2 elbow = rim + Vec2{4.5, 4.5};
                painter.drawLine(toPt(rim.x, rim.y), toPt(elbow.x, elbow.y));
                painter.drawLine(toPt(elbow.x, elbow.y), toPt(elbow.x + 6.0, elbow.y));
                painter.setFont(makeFontMm(3.2, true));
                painter.setPen(capCol);
                painter.drawText(
                    toRect(elbow.x, elbow.y + 0.4, 6.8, 4.6),
                    Qt::AlignCenter,
                    QString::fromUtf8((view.detailLabel.empty() ? "B" : view.detailLabel).c_str()));
                break;
            }
        }
    }

    // 7. Render All 2D Engineering Dimensions (shared with PDF and vector export)
    for (const DraftingDimension2D& dim : sheet_->dimensions) {
        const bool selected = !forExport && &dim - sheet_->dimensions.data() == selectedDimensionIndex_;
        const QColor dimCol = selected ? QColor("#D97706") : forExport ? QColor(17, 16, 14)
                              : dim.isOrphaned ? QColor(184, 29, 36) : QColor(122, 92, 10);
        painter.setPen(makePenMm(dimCol, 0.25));
        if (auto g = drafting_detail::annotationGeometry(dim)) {
            painter.setFont(makeFontMm(3.2));
            g->paint(painter,QTransform(sx,0,0,-sy,targetPaperRectPx.left(),targetPaperRectPx.bottom()));
            continue;
        }

        const QString qBaseTxt = QString::fromStdString(drafting_detail::formatDimensionLabel(dim));
        const QFont mainFont = makeFontMm(3.2, false);
        const QFontMetricsF fmMain(mainFont);
        const double totalWidthPx = fmMain.horizontalAdvance(qBaseTxt);
        const double totalWidthMm = totalWidthPx / std::max(1e-4, sx);

        if (dim.kind == Dimension2DKind::Diameter || dim.kind == Dimension2DKind::Radius ||
            dim.kind == Dimension2DKind::HoleThreadCallout || dim.kind == Dimension2DKind::ChamferC) {
            painter.drawLine(toPt(dim.p1SheetMm.x, dim.p1SheetMm.y), toPt(dim.textSheetMm.x, dim.textSheetMm.y));
            const double shelfSign = (dim.textSheetMm.x >= dim.p1SheetMm.x) ? 1.0 : -1.0;
            const double shelfLen = std::max(14.0, totalWidthMm + 3.2);
            painter.drawLine(
                toPt(dim.textSheetMm.x, dim.textSheetMm.y),
                toPt(dim.textSheetMm.x + shelfSign * shelfLen, dim.textSheetMm.y));
            drawIsoArrowhead(dim.p1SheetMm, (dim.textSheetMm - dim.p1SheetMm).normalized(), dimCol);

            const double startXMm = (shelfSign > 0.0) ? (dim.textSheetMm.x + 1.2) : (dim.textSheetMm.x - shelfLen + 1.2);
            const QPointF startPx = toPt(startXMm, dim.textSheetMm.y);
            painter.setPen(dimCol);
            painter.setFont(mainFont);
            painter.drawText(QPointF(startPx.x(), startPx.y() - 0.9 * scalePxPerMm), qBaseTxt);
        } else {
            Vec2 axis = dim.p2SheetMm - dim.p1SheetMm;
            if (dim.kind == Dimension2DKind::Horizontal) {
                axis = {1.0, 0.0};
            } else if (dim.kind == Dimension2DKind::Vertical) {
                axis = {0.0, 1.0};
            } else if (axis.lengthSq() < 1e-8) {
                axis = {1.0, 0.0};
            } else {
                axis = axis.normalized();
            }
            const Vec2 perp{-axis.y, axis.x};
            const double offsetMm = (dim.textSheetMm - dim.p1SheetMm).dot(perp);
            const Vec2 d1 = dim.p1SheetMm + perp * offsetMm;
            const Vec2 d2 = d1 + axis * (dim.p2SheetMm - dim.p1SheetMm).dot(axis);
            const double extSign = (offsetMm >= 0.0) ? 1.0 : -1.0;

            // Extension lines (1 mm gap from geometry, 2 mm overshoot past dimension line)
            painter.drawLine(
                toPt(dim.p1SheetMm.x + perp.x * extSign * 1.0, dim.p1SheetMm.y + perp.y * extSign * 1.0),
                toPt(d1.x + perp.x * extSign * 2.0, d1.y + perp.y * extSign * 2.0));
            painter.drawLine(
                toPt(dim.p2SheetMm.x + perp.x * extSign * 1.0, dim.p2SheetMm.y + perp.y * extSign * 1.0),
                toPt(d2.x + perp.x * extSign * 2.0, d2.y + perp.y * extSign * 2.0));

            // Dimension line + opposing arrowheads
            painter.drawLine(toPt(d1.x, d1.y), toPt(d2.x, d2.y));
            const Vec2 dSpan = d2 - d1;
            if (dSpan.length() > 6.8) {
                drawIsoArrowhead(d1, dSpan.normalized(), dimCol);
                drawIsoArrowhead(d2, (d1 - d2).normalized(), dimCol);
            } else if (dSpan.length() > 1e-3) {
                const Vec2 u = dSpan.normalized();
                painter.drawLine(toPt(d1.x - u.x * 5.0, d1.y - u.y * 5.0), toPt(d1.x, d1.y));
                painter.drawLine(toPt(d2.x, d2.y), toPt(d2.x + u.x * 5.0, d2.y + u.y * 5.0));
                drawIsoArrowhead(d1, Vec2{-u.x, -u.y}, dimCol);
                drawIsoArrowhead(d2, u, dimCol);
            }

            // Keep the full dimension label readable along its axis
            const Vec2 midMm = dim.textSheetMm + perp * 2.5;
            const QPointF midPx = toPt(midMm.x, midMm.y);
            double deg = std::atan2(axis.y, axis.x) * (180.0 / kPi);
            if (deg > 90.0) deg -= 180.0;
            if (deg <= -90.0) deg += 180.0;

            painter.save();
            painter.translate(midPx);
            painter.rotate(-deg);
            painter.setPen(dimCol);
            const double startX = -0.5 * totalWidthPx;
            painter.setFont(mainFont);
            painter.drawText(QPointF(startX, fmMain.ascent() * 0.35), qBaseTxt);
            painter.restore();
        }
    }

    // 8. Render All Drafting Symbols (GD&T FCF, 60-deg Roughness, Datum Triangle, Balloons)
    for (const DraftingSymbol2D& sym : sheet_->symbols) {
        const bool selected = !forExport && &sym - sheet_->symbols.data() == selectedSymbolIndex_;
        const QColor symCol = selected ? QColor("#D97706") : forExport ? QColor(17, 16, 14) : QColor(24, 23, 21);
        painter.setPen(makePenMm(symCol, 0.25));
        if (auto g = drafting_detail::annotationGeometry(sym)) {
            painter.setFont(makeFontMm(3.2));
            g->paint(painter,QTransform(sx,0,0,-sy,targetPaperRectPx.left(),targetPaperRectPx.bottom()));
            continue;
        }

        switch (sym.kind) {
        case DraftingSymbolKind::DatumTriangle:
        case DraftingSymbolKind::WeldSymbol:
            break; // Painted by annotationGeometry above.
        case DraftingSymbolKind::BalloonCallout: {
            constexpr double kBalloonR = 3.8;
            const Vec2 toAttach = sym.attachSheetMm - sym.elbowSheetMm;
            const Vec2 startRim = (toAttach.length() > kBalloonR)
                                      ? (sym.elbowSheetMm + toAttach.normalized() * kBalloonR)
                                      : sym.elbowSheetMm;
            painter.drawLine(toPt(startRim.x, startRim.y), toPt(sym.attachSheetMm.x, sym.attachSheetMm.y));

            // Leader solid dot at attachment point (GB/T 4458.2)
            painter.save();
            painter.setPen(Qt::NoPen);
            painter.setBrush(symCol);
            painter.drawEllipse(toPt(sym.attachSheetMm.x, sym.attachSheetMm.y), 0.75 * sx, 0.75 * sy);
            painter.restore();

            // Circled balloon number
            painter.save();
            painter.setBrush(QColor(255, 255, 255));
            painter.setPen(makePenMm(symCol, 0.32));
            painter.drawEllipse(toPt(sym.elbowSheetMm.x, sym.elbowSheetMm.y), kBalloonR * sx, kBalloonR * sy);
            painter.restore();

            painter.setPen(symCol);
            painter.setFont(makeFontMm(3.3, true));
            painter.drawText(
                toRect(sym.elbowSheetMm.x - kBalloonR, sym.elbowSheetMm.y - kBalloonR, 2.0 * kBalloonR, 2.0 * kBalloonR),
                Qt::AlignCenter,
                sym.balloonNumber > 0 ? QString::number(sym.balloonNumber) : QStringLiteral("?"));
            break;
        }

        case DraftingSymbolKind::FeatureControlFrame: {
            painter.drawLine(toPt(sym.attachSheetMm.x, sym.attachSheetMm.y), toPt(sym.elbowSheetMm.x, sym.elbowSheetMm.y));
            drawIsoArrowhead(sym.attachSheetMm, (sym.elbowSheetMm - sym.attachSheetMm).normalized(), symCol);

            std::vector<std::string> boxes;
            boxes.push_back(sym.fcf.symbolGlyph());
            std::string tolTxt = (sym.fcf.diameterZone ? "Φ" : "") + formatCleanTol(sym.fcf.toleranceValueMm);
            if (sym.fcf.modifier == MaterialConditionModifier::MaximumMaterialCondition) tolTxt += " Ⓜ";
            if (sym.fcf.modifier == MaterialConditionModifier::LeastMaterialCondition) tolTxt += " Ⓛ";
            boxes.push_back(tolTxt);
            if (!sym.fcf.primaryDatum.empty()) boxes.push_back(sym.fcf.primaryDatum);
            if (!sym.fcf.secondaryDatum.empty()) boxes.push_back(sym.fcf.secondaryDatum);
            if (!sym.fcf.tertiaryDatum.empty()) boxes.push_back(sym.fcf.tertiaryDatum);

            double curX = sym.elbowSheetMm.x;
            constexpr double kBoxH = 6.4;
            const double boxBottomY = sym.elbowSheetMm.y - 0.5 * kBoxH;
            const QFont fcfFont = makeFontMm(2.9, false);
            const QFontMetricsF fmFcf(fcfFont);
            painter.setFont(fcfFont);
            for (std::size_t bIdx = 0; bIdx < boxes.size(); ++bIdx) {
                const QString qCell = QString::fromUtf8(boxes[bIdx].c_str());
                const double minW = (bIdx == 1) ? 14.5 : 6.8;
                const double boxW = std::max(minW, fmFcf.horizontalAdvance(qCell) / std::max(1e-4, sx) + 2.8);
                painter.fillRect(toRect(curX, boxBottomY, boxW, kBoxH), QColor(255, 255, 255));
                painter.setPen(makePenMm(symCol, 0.28));
                painter.drawRect(toRect(curX, boxBottomY, boxW, kBoxH));
                painter.setPen(symCol);
                painter.drawText(toRect(curX, boxBottomY, boxW, kBoxH), Qt::AlignCenter, qCell);
                curX += boxW;
            }
            break;
        }

        case DraftingSymbolKind::SurfaceRoughness: {
            // GB/T 131 60-degree surface finish symbol:
            //   balloonNumber == 1 (default): closed bar (去除材料)
            //   balloonNumber == 2: inscribed circle (不去除材料)
            //   balloonNumber == 0: open check-mark tick (任意方法)
            const Vec2 tip = sym.elbowSheetMm;
            painter.drawLine(toPt(sym.attachSheetMm.x,sym.attachSheetMm.y),toPt(tip.x,tip.y));
            constexpr double kShortH = 3.6;
            constexpr double kLongH = 7.4;
            constexpr double kTan30 = 0.57735026919;
            const QString qRoughTxt = QString::fromUtf8((sym.text.empty() ? "Ra 1.6" : sym.text).c_str());
            const QFont rFont = makeFontMm(2.7, false);
            const QFontMetricsF fmRough(rFont);
            const double shelfW = std::max(10.0, fmRough.horizontalAdvance(qRoughTxt) / std::max(1e-4, sx) + 2.5);

            QPolygonF check;
            check << toPt(tip.x - kShortH * kTan30, tip.y + kShortH)
                  << toPt(tip.x, tip.y)
                  << toPt(tip.x + kLongH * kTan30, tip.y + kLongH)
                  << toPt(tip.x + kLongH * kTan30 + shelfW, tip.y + kLongH);
            painter.setBrush(Qt::NoBrush);
            painter.drawPolyline(check);

            if (sym.balloonNumber == 2) {
                const double rIn = kShortH / 3.0;
                const double cy = tip.y + 2.0 * rIn;
                painter.drawEllipse(toPt(tip.x, cy), rIn * sx, rIn * sy);
            } else if (sym.balloonNumber != 0) {
                painter.drawLine(
                    toPt(tip.x - kShortH * kTan30, tip.y + kShortH),
                    toPt(tip.x + kShortH * kTan30, tip.y + kShortH));
            }

            painter.setPen(symCol);
            painter.setFont(rFont);
            painter.drawText(
                toRect(tip.x + kShortH * kTan30 + 0.6, tip.y + kLongH + 0.3, shelfW + 4.0, 4.0),
                Qt::AlignLeft | Qt::AlignVCenter,
                qRoughTxt);
            break;
        }

        case DraftingSymbolKind::LeaderNote: {
            painter.drawLine(toPt(sym.attachSheetMm.x, sym.attachSheetMm.y), toPt(sym.elbowSheetMm.x, sym.elbowSheetMm.y));
            const double shelfSign = (sym.elbowSheetMm.x >= sym.attachSheetMm.x) ? 1.0 : -1.0;
            painter.drawLine(
                toPt(sym.elbowSheetMm.x, sym.elbowSheetMm.y),
                toPt(sym.elbowSheetMm.x + shelfSign * 18.0, sym.elbowSheetMm.y));
            drawIsoArrowhead(sym.attachSheetMm, (sym.elbowSheetMm - sym.attachSheetMm).normalized(), symCol);

            painter.setFont(makeFontMm(2.7, false));
            const double tx = (shelfSign > 0.0) ? (sym.elbowSheetMm.x + 1.5) : (sym.elbowSheetMm.x - 24.0);
            painter.drawText(
                toRect(tx, sym.elbowSheetMm.y + 0.6, 28.0, 4.5),
                Qt::AlignLeft | Qt::AlignVCenter,
                QString::fromUtf8(sym.text.c_str()));
            break;
        }
        }
    }

    painter.restore();
}

void DraftingCanvas::paintEvent(QPaintEvent* /*event*/) {
    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing, true);

    const auto pal = ds::palette(themeMode_);
    QLinearGradient deskGrad(0.0, 0.0, 0.0, static_cast<double>(height()));
    deskGrad.setColorAt(0.0, pal.deskTop);
    deskGrad.setColorAt(1.0, pal.deskBottom);
    painter.fillRect(rect(), deskGrad);

    if (!sheet_) {
        painter.setPen(pal.textSecondary);
        painter.drawText(rect(), Qt::AlignCenter, QStringLiteral("尚未加载工程图纸页 (点击「新建图纸」或「标准三视图」开始制图)"));
        drawStepCue(painter);
        return;
    }

    const Vec2 paperMm = sheet_->paperDimensionsMm();
    const QRectF paperRectPx(
        paperOriginPx_.x(),
        paperOriginPx_.y(),
        paperMm.x * pxPerMm_,
        paperMm.y * pxPerMm_);

    // 2. Multi-layered soft drop shadow behind white engineering paper
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(0, 0, 0, 45));
    painter.drawRoundedRect(paperRectPx.translated(8.0, 10.0).adjusted(-2.0, -2.0, 2.0, 2.0), 3.0, 3.0);
    painter.setBrush(QColor(0, 0, 0, 75));
    painter.drawRoundedRect(paperRectPx.translated(4.0, 5.0), 2.0, 2.0);

    // 3. Render Complete Engineering Sheet
    renderSheetToPainter(painter, paperRectPx, false);

    // 4. Interactive Orthogonal Alignment Guides while dragging views
    if (draggingViewIndex_ >= 0 && draggingViewIndex_ < static_cast<int>(sheet_->views.size())) {
        const DraftingView& dragged = sheet_->views[static_cast<std::size_t>(draggingViewIndex_)];
        painter.setPen(QPen(pal.focusRing, 1.0, Qt::DashLine));
        for (const DraftingView& other : sheet_->views) {
            if (other.viewId == dragged.viewId) continue;
            const bool isParent = other.viewId == dragged.parentViewId;
            if (!isParent && other.parentViewId != dragged.viewId) continue;
            const auto axis = isParent ? projectionAxis(other, dragged) : projectionAxis(dragged, other);
            const Vec2 delta = other.sheetPositionMm - dragged.sheetPositionMm;
            if ((axis == ProjectionAxis::Horizontal && std::abs(delta.y) < 1e-6) ||
                (axis == ProjectionAxis::Vertical && std::abs(delta.x) < 1e-6)) {
                const QPointF a = paperMmToWidget(other.sheetPositionMm);
                const QPointF b = paperMmToWidget(dragged.sheetPositionMm);
                painter.drawLine(a, b);
                if (isParent) ds::drawHudPill(painter, (a + b) / 2 - QPointF(0, 4), Qt::AlignHCenter | Qt::AlignBottom,
                    QStringLiteral("与 %1 对齐").arg(QString::fromStdString(other.name)), pal, ds::Tone::Accent);
            }
        }
    }

    if (hoveredViewIndex_ >= 0 && hoveredViewIndex_ < int(sheet_->views.size())) {
        const auto& view = sheet_->views[hoveredViewIndex_];
        const QRectF box = viewRectPx(view);
        if (selectedViewIndex_ != hoveredViewIndex_) {
            painter.setPen(QPen(pal.focusRing, 1, Qt::DashLine));
            painter.setBrush(Qt::NoBrush);
            painter.drawRect(box);
        }
        const QString tag = QStringLiteral("%1 · %2").arg(QString::fromStdString(view.name),
                                                          QString::fromStdString(drafting_detail::formatScaleRatio(view.scale)));
        const QFontMetricsF tagMetrics(ds::uiFont(ds::type::caption + 0.5, QFont::DemiBold));
        const qreal tagWidth = std::min<qreal>(width() - 8, tagMetrics.horizontalAdvance(tag) + 24);
        QRectF tagRect(std::clamp(box.left(), 4.0, width() - tagWidth - 4),
                       std::clamp(box.top() - 26, 4.0, height() - 28.0), tagWidth, 24);
        if (actionBar_->isVisible() && tagRect.intersects(actionBar_->geometry()))
            tagRect.moveTop(std::clamp(box.top() + 2, 4.0, height() - 28.0));
        ds::drawHudPill(painter, tagRect.topLeft(), Qt::AlignLeft | Qt::AlignTop, tag, pal, ds::Tone::Neutral, tagWidth);
        if (showHoverHint_) {
            const QString hint = QStringLiteral("拖动移动 · 双击编辑 · 右键更多");
            const QPointF mouse = paperMmToWidget(currentCursorPaperMm_);
            const qreal w = QFontMetricsF(ds::uiFont(ds::type::caption + 0.5, QFont::DemiBold)).horizontalAdvance(hint) + 24;
            const QPointF anchor(std::clamp(mouse.x() + 14, 4.0, std::max(4.0, width() - w - 4)),
                                 std::clamp(mouse.y() + 16, 4.0, height() - 28.0));
            ds::drawHudPill(painter, anchor, Qt::AlignLeft | Qt::AlignTop, hint, pal);
        }
    }
    if (selectedViewIndex_ >= 0 && selectedViewIndex_ < int(sheet_->views.size())) {
        const QRectF box = viewRectPx(sheet_->views[selectedViewIndex_]);
        painter.setPen(QPen(pal.focusRing, 1));
        painter.setBrush(Qt::NoBrush);
        painter.drawRect(box);
        for (const auto corner : {box.topLeft(), box.topRight(), box.bottomLeft(), box.bottomRight()})
            painter.fillRect(QRectF(corner - QPointF(2.5, 2.5), QSizeF(5, 5)), pal.focusRing);
    }

    // 5. Interactive Placement & Multi-Step Previews (Base / Projected / Section A-A / Detail B / Centerlines)
    if (mode_ == DraftingInteractiveMode::PlaceBaseView ||
        mode_ == DraftingInteractiveMode::PlaceProjectedView) {
        Vec2 placement = snapToGrid(currentCursorPaperMm_);
        if (mode_ == DraftingInteractiveMode::PlaceProjectedView) {
            if (const auto* parent = projectionParent(*sheet_, pendingParentViewId_))
                positionProjection(*sheet_, *parent, currentCursorPaperMm_, orthoAlignLock_, placement);
        }
        const QPointF curPx = paperMmToWidget(placement);
        const double previewW = 54.0 * pxPerMm_;
        const double previewH = 38.0 * pxPerMm_;
        const QRectF ghostRect(curPx.x() - previewW * 0.5, curPx.y() - previewH * 0.5, previewW, previewH);
        painter.setPen(QPen(QColor(212, 160, 36, 220), 1.6, Qt::DashLine));
        painter.setBrush(QColor(212, 160, 36, 22));
        painter.drawRect(ghostRect);
    } else if (mode_ == DraftingInteractiveMode::PlaceSectionViewAA || mode_ == DraftingInteractiveMode::PlaceHalfSectionView) {
        auto drawPreviewCutLine = [&](Vec2 cA, Vec2 cB, bool withSightArrows, const Vec2& sightTargetMm) {
            if ((cB - cA).lengthSq() < 1e-3) {
                return;
            }
            if (withSightArrows) {
                const Vec2 mid = (cA + cB) * 0.5;
                const Vec2 perp{-((cB - cA).normalized().y), (cB - cA).normalized().x};
                if (((sightTargetMm - mid).dot(perp) < 0.0) != thirdAngle(*sheet_)) {
                    std::swap(cA, cB);
                }
            }
            const Vec2 u = (cB - cA).normalized();
            const Vec2 sight{-u.y, u.x};

            QPen dashDot(QColor(184, 29, 36, 220), std::max(1.2, 0.18 * pxPerMm_), Qt::DashDotLine);
            painter.setPen(dashDot);
            painter.drawLine(paperMmToWidget(cA), paperMmToWidget(cB));

            QPen barPen(QColor(22, 21, 19), std::max(2.4, 0.70 * pxPerMm_), Qt::SolidLine, Qt::FlatCap);
            painter.setPen(barPen);
            painter.drawLine(paperMmToWidget(cA - u * 1.5), paperMmToWidget(cA + u * 5.5));
            painter.drawLine(paperMmToWidget(cB - u * 5.5), paperMmToWidget(cB + u * 1.5));

            if (withSightArrows) {
                const Vec2 tailA = cA - sight * 6.8;
                const Vec2 tailB = cB - sight * 6.8;
                painter.setPen(QPen(QColor(22, 21, 19), std::max(1.2, 0.25 * pxPerMm_)));
                painter.drawLine(paperMmToWidget(tailA), paperMmToWidget(cA));
                painter.drawLine(paperMmToWidget(tailB), paperMmToWidget(cB));
            }
            painter.setPen(QColor(184, 29, 36));
            painter.setFont(ds::uiFont(10, QFont::Bold));
            painter.drawText(paperMmToWidget(cA - u * 4.0) + QPointF(-4.0, 4.0), QStringLiteral("A"));
            painter.drawText(paperMmToWidget(cB + u * 4.0) + QPointF(-4.0, 4.0), QStringLiteral("A"));
        };

        if (pendingCutLinePtsSheetMm_.size() == 1) {
            const Vec2 p0 = pendingCutLinePtsSheetMm_[0];
            const Vec2 p1 = orthoSnapCutEndpoint(p0, currentCursorPaperMm_, false);
            drawPreviewCutLine(p0, p1, false, currentCursorPaperMm_);
        } else if (pendingCutLinePtsSheetMm_.size() >= 2) {
            drawPreviewCutLine(
                pendingCutLinePtsSheetMm_[0],
                pendingCutLinePtsSheetMm_[1],
                true,
                currentCursorPaperMm_);
            const QPointF curPx = paperMmToWidget(snapToGrid(currentCursorPaperMm_));
            const double previewW = 56.0 * pxPerMm_;
            const double previewH = 40.0 * pxPerMm_;
            const QRectF ghostRect(curPx.x() - previewW * 0.5, curPx.y() - previewH * 0.5, previewW, previewH);
            painter.setPen(QPen(QColor(212, 160, 36, 225), 1.7, Qt::DashLine));
            painter.setBrush(QColor(212, 160, 36, 26));
            painter.drawRect(ghostRect);
            painter.setPen(QColor(140, 106, 14));
            painter.setFont(ds::uiFont(10, QFont::Bold));
            painter.drawText(ghostRect, Qt::AlignCenter, QStringLiteral("A-A 剖视图预览"));
        }
    } else if (mode_ == DraftingInteractiveMode::PlaceDetailView) {
        if (pendingCutLinePtsSheetMm_.size() == 1) {
            const Vec2 capCenter = pendingCutLinePtsSheetMm_[0];
            const double d = (currentCursorPaperMm_ - capCenter).length();
            const bool farPlace = (d > 42.0 && hitTestView(currentCursorPaperMm_) < 0);
            const double capRMm = farPlace ? 15.0 : std::clamp(d < 1.5 ? 14.0 : d, 5.0, 35.0);
            const QPointF cPx = paperMmToWidget(capCenter);
            const double rPx = capRMm * pxPerMm_;
            painter.setPen(QPen(QColor(212, 160, 36, 230), 1.6, Qt::SolidLine));
            painter.setBrush(QColor(212, 160, 36, 20));
            painter.drawEllipse(cPx, rPx, rPx);
            painter.setPen(QColor(140, 106, 14));
            painter.setFont(ds::uiFont(9, QFont::Bold));
            painter.drawText(
                cPx + QPointF(rPx * 0.72 + 4.0, -rPx * 0.72 - 4.0),
                QStringLiteral("B (R=%1 mm)").arg(capRMm, 0, 'f', 1));

            if (farPlace) {
                const QPointF curPx = paperMmToWidget(snapToGrid(currentCursorPaperMm_));
                const double magRPx = capRMm * 2.0 * pxPerMm_;
                painter.setPen(QPen(QColor(212, 160, 36, 210), 1.5, Qt::DashLine));
                painter.drawEllipse(curPx, magRPx, magRPx);
            }
        }
    } else if (mode_ == DraftingInteractiveMode::AddBoltCircleCenterline &&
               pendingParentViewId_ != kNullTag && !pendingBoltHoleCentersLocalMm_.empty()) {
        const DraftingView* pv = nullptr;
        for (const DraftingView& v : sheet_->views) {
            if (v.viewId == pendingParentViewId_) {
                pv = &v;
                break;
            }
        }
        if (pv) {
            painter.setPen(QPen(QColor(47, 133, 90), 2.2));
            painter.setBrush(QColor(47, 133, 90, 50));
            for (std::size_t i = 0; i < pendingBoltHoleCentersLocalMm_.size(); ++i) {
                const QPointF hp = paperMmToWidget(pv->sheetPositionMm + pendingBoltHoleCentersLocalMm_[i]);
                painter.drawEllipse(hp, 5.5, 5.5);
                painter.drawLine(hp + QPointF(-7.0, 0.0), hp + QPointF(7.0, 0.0));
                painter.drawLine(hp + QPointF(0.0, -7.0), hp + QPointF(0.0, 7.0));
            }
        }
    }

    // 6. Geometry Snap Highlight & Live Smart Dimension Rubber-Band Preview
    if (hoverGeometry_.has_value() && mode_ != DraftingInteractiveMode::SelectAndMoveView) {
        const SnapLineHit& hit = *hoverGeometry_;
        painter.setPen(QPen(QColor(232, 116, 0), 2.6));
        painter.setBrush(Qt::NoBrush);

        if (hit.isArcOrCircle) {
            const QPointF cPx = paperMmToWidget(hit.centerSheetMm);
            const double rPx = (hit.p1SheetMm - hit.centerSheetMm).length() * pxPerMm_;
            painter.drawEllipse(cPx, rPx, rPx);
            painter.setBrush(QColor(232, 116, 0));
            painter.drawEllipse(cPx, 3.5, 3.5);
        } else {
            const QPointF aPx = paperMmToWidget(hit.p1SheetMm);
            const QPointF bPx = paperMmToWidget(hit.p2SheetMm);
            painter.drawLine(aPx, bPx);
            painter.setBrush(QColor(232, 116, 0));
            painter.drawEllipse(aPx, 3.5, 3.5);
            painter.drawEllipse(bPx, 3.5, 3.5);
        }

        // Floating measurement badge near cursor
        const QString snapBadge = hit.isArcOrCircle
                                      ? QStringLiteral("Φ%1 mm").arg(QString::fromUtf8(formatDimNumber(hit.trueModelLengthOrDia).c_str()))
                                      : QStringLiteral("L = %1 mm").arg(QString::fromUtf8(formatDimNumber(hit.trueModelLengthOrDia).c_str()));
        const QPointF badgeOrigin = paperMmToWidget(currentCursorPaperMm_) + QPointF(14.0, -24.0);
        const QFont badgeFont = ds::uiFont(9, QFont::DemiBold);
        painter.setFont(badgeFont);
        const QRectF badgeRect(badgeOrigin.x(), badgeOrigin.y(), 98.0, 22.0);
        painter.setPen(QPen(QColor(232, 116, 0), 1.0));
        painter.setBrush(QColor(30, 29, 26, 225));
        painter.drawRoundedRect(badgeRect, 4.0, 4.0);
        painter.setPen(QColor(255, 200, 140));
        painter.drawText(badgeRect, Qt::AlignCenter, snapBadge);
    }

    if (firstDimAnchor_.has_value()) {
        const QPointF p1Px = paperMmToWidget(firstDimAnchor_->p1SheetMm);
        const QPointF p2Px = paperMmToWidget(firstDimAnchor_->p2SheetMm);
        if (mode_ == DraftingInteractiveMode::AddSymmetryCenterline) {
            painter.setPen(QPen(QColor(47, 133, 90), 2.8));
            painter.drawLine(p1Px, p2Px);
            if (hoverGeometry_.has_value() && !hoverGeometry_->isArcOrCircle &&
                hoverGeometry_->viewId == firstDimAnchor_->viewId) {
                const Vec2 midA = (firstDimAnchor_->p1SheetMm + firstDimAnchor_->p2SheetMm) * 0.5;
                const Vec2 midB = (hoverGeometry_->p1SheetMm + hoverGeometry_->p2SheetMm) * 0.5;
                const Vec2 dA = (firstDimAnchor_->p2SheetMm - firstDimAnchor_->p1SheetMm).normalized();
                Vec2 dB = (hoverGeometry_->p2SheetMm - hoverGeometry_->p1SheetMm).normalized();
                if (dB.dot(dA) < 0.0) dB = -dB;
                const Vec2 axis = (dA + dB).normalized();
                const Vec2 midO = (midA + midB) * 0.5;
                const double halfLen = 0.5 * std::max(
                    (firstDimAnchor_->p2SheetMm - firstDimAnchor_->p1SheetMm).length(),
                    (hoverGeometry_->p2SheetMm - hoverGeometry_->p1SheetMm).length()) + 3.0;
                painter.setPen(QPen(QColor(184, 29, 36, 210), 1.6, Qt::DashDotLine));
                painter.drawLine(paperMmToWidget(midO - axis * halfLen), paperMmToWidget(midO + axis * halfLen));
            }
        } else {
            const QPointF curPx = paperMmToWidget(snapToGrid(currentCursorPaperMm_));
            painter.setPen(QPen(QColor(212, 160, 36, 210), 1.5, Qt::DashLine));
            painter.drawLine(p1Px, curPx);
            painter.drawLine(p2Px, curPx);
        }
    }

    // 7. Bottom-left HUD Status Bar Pill
    {
        const QString hud = QStringLiteral("%1 │ 缩放 %2% │ X %3  Y %4 mm │ 工具：%5")
                                .arg(paperFormat(*sheet_)).arg(zoomPercent())
                                .arg(currentCursorPaperMm_.x, 0, 'f', 1)
                                .arg(currentCursorPaperMm_.y, 0, 'f', 1).arg(toolName(mode_));
        painter.setFont(ds::numericFont(ds::type::caption));
        const auto metrics = QFontMetricsF(painter.font());
        const QString shown = metrics.elidedText(hud, Qt::ElideRight, width() - 44);
        const qreal hudWidth = metrics.horizontalAdvance(shown) + 20;
        const int bottom = 12 + hudWidth + 8 > navPanel_->x() ? navPanel_->y() - 6 : height() - 12;
        const QRectF hudRect(12, bottom - 24, hudWidth, 24);
        ds::drawHudPanel(painter, hudRect, pal);
        painter.setPen(pal.hudText);
        painter.drawText(hudRect.adjusted(10, 0, -10, 0), Qt::AlignVCenter | Qt::AlignLeft, shown);
    }
    drawStepCue(painter);
}

void DraftingCanvas::mousePressEvent(QMouseEvent* event) {
    lastMousePos_ = event->position().toPoint();
    currentCursorPaperMm_ = widgetToPaperMm(event->position());
    updateViewHover(-1);
    if (event->button() == Qt::MiddleButton ||
        (event->button() == Qt::LeftButton && (event->modifiers() & Qt::AltModifier))) {
        panningPaper_ = true;
        setCursor(Qt::ClosedHandCursor);
        positionActionBar();
        return;
    }
    if (event->button() == Qt::LeftButton && mode_ != DraftingInteractiveMode::SelectAndMoveView &&
        cueExitRect_.contains(event->position())) {
        exitTool();
        return;
    }

    const Vec2 clickMm = currentCursorPaperMm_;
    const double snapTolMm = std::clamp(10.0 / std::max(0.4, pxPerMm_), 2.5, 8.0);
    const auto snapped = sheet_ ? snapViewGeometry(clickMm, snapTolMm) : std::nullopt;
    const bool shiftHeld = (event->modifiers() & Qt::ShiftModifier) != 0;

    auto bindSnap = [&](DraftingDimension2D& dim, const SnapLineHit& hit) {
        const auto* owner = viewById(*sheet_, hit.viewId);
        if (!owner) return;
        const auto* line = sourceOfSnap(*owner, hit);
        if (!line || !drafting_detail::anchorDimension(dim, *owner, *line)) return;
        if (!hit.isArcOrCircle) {
            const Vec2 delta = dim.p2SheetMm - dim.p1SheetMm;
            if (std::abs(delta.x) > 1e-8 && std::abs(delta.y) > 1e-8)
                dim.kind = Dimension2DKind::ParallelAligned;
        }
    };

    auto placeDimension = [&](DraftingDimension2D& dim) {
        dim.textSheetMm = snapToGrid(dim.textSheetMm);
        sheet_->dimensions.push_back(std::move(dim));
        if (mode_ != DraftingInteractiveMode::AddOrdinateDimension)
            postPrompt(initialToolPrompt());
        else
            postPrompt(QStringLiteral("已设置原点。单击标注 X，Shift+单击标注 Y"));
    };

    auto buildLinearDimFromAnchor = [&](const SnapLineHit& a1, const std::optional<SnapLineHit>& secondSnap) -> DraftingDimension2D {
        DraftingDimension2D dim;
        dim.id = nextAvailableDimId(*sheet_);
        dim.ownerViewId = a1.viewId;
        dim.textSheetMm = clickMm;

        const DraftingView* owner = viewById(*sheet_, a1.viewId);

        auto modelDelta = [&](Vec2 a, Vec2 b) {
            return owner ? owner->sheetToModelPoint(b) - owner->sheetToModelPoint(a) : b-a;
        };
        if (secondSnap.has_value() && secondSnap->viewId == a1.viewId &&
            (secondSnap->centerSheetMm - a1.centerSheetMm).length() > 0.5) {
            dim.p1SheetMm = a1.centerSheetMm;
            dim.p2SheetMm = secondSnap->centerSheetMm;
            const Vec2 d = modelDelta(dim.p1SheetMm,dim.p2SheetMm);
            if (std::abs(d.y) < 0.15 * std::abs(d.x)) {
                dim.kind = Dimension2DKind::Horizontal;
                dim.modelValue = std::abs(d.x);
            } else if (std::abs(d.x) < 0.15 * std::abs(d.y)) {
                dim.kind = Dimension2DKind::Vertical;
                dim.modelValue = std::abs(d.y);
            } else {
                dim.kind = Dimension2DKind::ParallelAligned;
                dim.modelValue = d.length();
            }
            dim.textSheetMm = (dim.p1SheetMm + dim.p2SheetMm) * 0.5 + Vec2{0.0, 12.0};
        } else {
            dim.p1SheetMm = a1.fullEdgeSheetMm ? a1.fullEdgeSheetMm->first : a1.p1SheetMm;
            dim.p2SheetMm = a1.fullEdgeSheetMm ? a1.fullEdgeSheetMm->second : a1.p2SheetMm;
            const Vec2 edgeVec = modelDelta(dim.p1SheetMm,dim.p2SheetMm);
            const Vec2 mid = (a1.p1SheetMm + a1.p2SheetMm) * 0.5;
            const Vec2 cursorOff = clickMm - mid;

            if (std::abs(edgeVec.y) < 1e-3) {
                dim.kind = Dimension2DKind::Horizontal;
                dim.modelValue = std::abs(edgeVec.x);
            } else if (std::abs(edgeVec.x) < 1e-3) {
                dim.kind = Dimension2DKind::Vertical;
                dim.modelValue = std::abs(edgeVec.y);
            } else if (std::abs(cursorOff.y) > 1.6 * std::abs(cursorOff.x)) {
                dim.kind = Dimension2DKind::Horizontal;
                dim.modelValue = std::abs(edgeVec.x);
            } else if (std::abs(cursorOff.x) > 1.6 * std::abs(cursorOff.y)) {
                dim.kind = Dimension2DKind::Vertical;
                dim.modelValue = std::abs(edgeVec.y);
            } else {
                dim.kind = Dimension2DKind::ParallelAligned;
                dim.modelValue = a1.trueModelLengthOrDia;
            }
            bindSnap(dim, a1);
        }
        return dim;
    };

    // Right-button handling:
    //  1) Finish Bolt-Circle Centerline when >= 2 holes collected
    //  2) Open ISO 286 Fit & Tolerance Editor when placing or clicking a dimension
    //  3) Cancel active multi-click state or return to SelectAndMoveView, else pan paper
    if (event->button() == Qt::RightButton) {
        if (sheet_ && mode_ == DraftingInteractiveMode::AddBoltCircleCenterline &&
            pendingParentViewId_ != kNullTag && pendingBoltHoleCentersLocalMm_.size() >= 2) {
            DraftingEngine::addBoltCircleCenterline(*sheet_, pendingParentViewId_, pendingBoltHoleCentersLocalMm_);
            pendingBoltHoleCentersLocalMm_.clear();
            pendingParentViewId_ = kNullTag;
            emit sheetModified();
            postPrompt(QStringLiteral("已生成孔阵分度圆中心线与径向十字线"));
            update();
            return;
        }

        if (sheet_ && showSelectionMenu(clickMm,event->globalPosition().toPoint())) return;
        if (sheet_ &&
            (mode_ == DraftingInteractiveMode::AddSmartDimension ||
             mode_ == DraftingInteractiveMode::AddDiameterDimension ||
             mode_ == DraftingInteractiveMode::AddRadiusDimension)) {
            if (firstDimAnchor_.has_value()) {
                const SnapLineHit a1 = *firstDimAnchor_;
                firstDimAnchor_.reset();
                DraftingDimension2D dim = buildLinearDimFromAnchor(a1, snapped);
                if (openIsoDimensionEditorDialog(this, themeMode_, dim)) {
                    placeDimension(dim);
                    emit sheetModified();
                } else postPrompt(initialToolPrompt());
                update();
                return;
            }
            if (snapped.has_value()) {
                DraftingDimension2D dim;
                dim.id = nextAvailableDimId(*sheet_);
                dim.ownerViewId = snapped->viewId;
                if (snapped->isArcOrCircle) {
                    const bool isRad = (mode_ == DraftingInteractiveMode::AddRadiusDimension);
                    dim.kind = isRad ? Dimension2DKind::Radius : Dimension2DKind::Diameter;
                    dim.p1SheetMm = snapped->p1SheetMm;
                    dim.p2SheetMm = snapped->centerSheetMm;
                    const Vec2 outDir = (snapped->p1SheetMm - snapped->centerSheetMm).normalized();
                    dim.textSheetMm = snapped->p1SheetMm + Vec2{outDir.x >= 0.0 ? 11.0 : -11.0, outDir.y >= 0.0 ? 9.5 : -9.5};
                    dim.modelValue = isRad ? (0.5 * snapped->trueModelLengthOrDia) : snapped->trueModelLengthOrDia;
                    dim.prefix = isRad ? "R" : "Φ";
                    bindSnap(dim, *snapped);
                } else {
                    dim = buildLinearDimFromAnchor(*snapped, std::nullopt);
                    dim.textSheetMm = snapped->centerSheetMm + Vec2{0.0, 10.0};
                }
                if (openIsoDimensionEditorDialog(this, themeMode_, dim)) {
                    placeDimension(dim);
                    emit sheetModified();
                }
                update();
                return;
            }
        }

        if (firstDimAnchor_.has_value() || !pendingCutLinePtsSheetMm_.empty() || !pendingBoltHoleCentersLocalMm_.empty()) {
            setInteractiveMode(mode_);
            return;
        }

        if (mode_ != DraftingInteractiveMode::SelectAndMoveView) {
            setInteractiveMode(DraftingInteractiveMode::SelectAndMoveView);
            return;
        }

        panningPaper_ = true;
        actionBar_->hide();
        setCursor(Qt::ClosedHandCursor);
        return;
    }

    if (event->button() != Qt::LeftButton || !sheet_) {
        return;
    }

    auto appendView = [&](DraftingView&& view) {
        if (sheet_->sourceDocumentUuid.empty() || sheet_->sourceDocumentName.empty()) {
            if (usesAssembly(sheet_, assyDoc_)) {
                if (assyDoc_) drafting_detail::bindSource(*sheet_, *assyDoc_);
            } else if (partDoc_) {
                drafting_detail::bindSource(*sheet_, *partDoc_);
            }
        }
        if (sheet_->views.empty())
            sheet_->titleBlock.scaleText = drafting_detail::formatScaleRatio(view.scale);
        sheet_->views.push_back(std::move(view));
    };

    auto findParentViewNearClick = [&](const Vec2& ptMm) -> int {
        if (pendingParentViewId_ != kNullTag) {
            for (int i = 0; i < int(sheet_->views.size()); ++i) {
                const auto& view = sheet_->views[i];
                if (view.viewId == pendingParentViewId_ && viewBoundsMm(view, 32).contains(ptMm.x, ptMm.y)) return i;
            }
            return -1;
        }
        const int direct = hitTestView(ptMm);
        if (direct >= 0) {
            return direct;
        }
        int bestIdx = -1;
        double bestDistSq = 1e30;
        for (int i = 0; i < static_cast<int>(sheet_->views.size()); ++i) {
            const DraftingView& v = sheet_->views[static_cast<std::size_t>(i)];
            const double d2 = (ptMm - v.sheetPositionMm).lengthSq();
            if (viewBoundsMm(v, 32).contains(ptMm.x, ptMm.y) && d2 < bestDistSq) {
                bestDistSq = d2;
                bestIdx = i;
            }
        }
        if (bestIdx < 0 && !sheet_->views.empty()) {
            bestIdx = 0;
        }
        return bestIdx;
    };

    switch (mode_) {
    case DraftingInteractiveMode::SelectAndMoveView: {
        selectAt(clickMm);
        actionBar_->hide();
        draggingDim_ = selectedDimensionIndex_ >= 0;
        draggingSym_ = selectedSymbolIndex_ >= 0;
        if (draggingDim_ || draggingSym_) {
            const Vec2 origin = draggingDim_ ? sheet_->dimensions[selectedDimensionIndex_].textSheetMm
                                             : sheet_->symbols[selectedSymbolIndex_].elbowSheetMm;
            dragOffsetMm_ = origin - clickMm;
            setCursor(Qt::SizeAllCursor);
            break;
        }
        const int hitIdx = selectedViewIndex_;
        if (hitIdx >= 0) {
            draggingViewIndex_ = hitIdx;
            dragOffsetMm_ = sheet_->views[static_cast<std::size_t>(hitIdx)].sheetPositionMm - clickMm;
            setCursor(Qt::SizeAllCursor);
        }
        break;
    }

    case DraftingInteractiveMode::PlaceBaseView: {
        DraftingView view;
        view.viewId = nextAvailableViewId(*sheet_);
        view.orientation = pendingOrient_;
        view.name = orientationDisplayNameZh(pendingOrient_).toUtf8().toStdString();
        view.sheetPositionMm = snapToGrid(clickMm);
        view.scale = pendingScale_;
        if (partDoc_ && !usesAssembly(sheet_, assyDoc_)) {
            view.hatchPattern = DraftingEngine::hatchPatternForMaterial(partDoc_->material());
        }

        if (projectView(view) != ErrorCode::Ok && (partDoc_ || usesAssembly(sheet_, assyDoc_))) {
            postPrompt(tr("无法从当前模型生成基本视图"));
            break;
        }

        appendView(std::move(view));
        emit sheetModified();
        postPrompt(QStringLiteral("已放置基本视图：%1").arg(orientationDisplayNameZh(pendingOrient_)));
        setInteractiveMode(DraftingInteractiveMode::SelectAndMoveView);
        break;
    }

    case DraftingInteractiveMode::PlaceProjectedView: {
        const DraftingView* baseView = projectionParent(*sheet_, pendingParentViewId_);
        if (!baseView) {
            postPrompt(QStringLiteral("请先放置一个主视图后再创建正交投影视图"));
            break;
        }
        DraftingView projView;
        projView.viewId = nextAvailableViewId(*sheet_);
        projView.parentViewId = baseView->viewId;
        projView.scale = baseView->scale;
        projView.hatchPattern = baseView->hatchPattern;
        projView.sheetPositionMm = snapToGrid(clickMm);
        projView.orientation = positionProjection(*sheet_, *baseView, clickMm, orthoAlignLock_, projView.sheetPositionMm);
        if (projView.orientation == Orientation::Isometric) {
            projView.parentViewId = pendingParentViewId_;
            projView.showHiddenLines = false;
            projView.showAutoCenterlines = false;
        }
        projView.name = orientationDisplayNameZh(projView.orientation).toUtf8().toStdString();

        if (projectView(projView, baseView) != ErrorCode::Ok && (partDoc_ || usesAssembly(sheet_, assyDoc_))) {
            postPrompt(tr("无法从当前模型生成投影视图"));
            break;
        }
        appendView(std::move(projView));
        emit sheetModified();
        setInteractiveMode(DraftingInteractiveMode::SelectAndMoveView);
        break;
    }

    case DraftingInteractiveMode::PlaceHalfSectionView:
    case DraftingInteractiveMode::PlaceSectionViewAA: {
        if (sheet_->views.empty()) {
            postPrompt(QStringLiteral("请先放置主/父视图，再绘制剖切线 A-A"));
            break;
        }

        if (pendingCutLinePtsSheetMm_.empty()) {
            const int pIdx = findParentViewNearClick(clickMm);
            if (pIdx < 0) {
                postPrompt(QStringLiteral("请在父视图上单击剖切线起点 A"));
                break;
            }
            const DraftingView& pv = sheet_->views[static_cast<std::size_t>(pIdx)];
            pendingParentViewId_ = pv.viewId;
            const Vec2 startPt = (snapped.has_value() && snapped->viewId == pv.viewId && snapped->isArcOrCircle)
                                     ? snapped->centerSheetMm
                                     : clickMm;
            pendingCutLinePtsSheetMm_.push_back(startPt);
            postPrompt(QStringLiteral("全剖视图 A-A：第 2 步 — 在父视图另一侧单击剖切线终点（自动水平/垂直正交吸附）"));
            update();
            break;
        }

        if (pendingCutLinePtsSheetMm_.size() == 1) {
            const Vec2 p0 = pendingCutLinePtsSheetMm_[0];
            Vec2 p1 = orthoSnapCutEndpoint(p0, clickMm, shiftHeld);
            if ((p1 - p0).length() < 4.0) {
                for (const DraftingView& pv : sheet_->views) {
                    if (pv.viewId == pendingParentViewId_) {
                        const double halfSpan = std::max(18.0, pv.localBounds2D.size().x * 0.58);
                        pendingCutLinePtsSheetMm_[0] = {pv.sheetPositionMm.x - halfSpan, p0.y};
                        p1 = {pv.sheetPositionMm.x + halfSpan, p0.y};
                        break;
                    }
                }
            }
            pendingCutLinePtsSheetMm_.push_back(p1);
            postPrompt(QStringLiteral("全剖视图 A-A：第 3 步 — 移动鼠标选择投影方向并在空白处单击放置剖视图"));
            update();
            break;
        }

        // Click 3: Compute exact 3D sectionPlane from cutting line on parent view & place SectionAA view
        const DraftingView* parent = viewById(*sheet_, pendingParentViewId_);
        if (!parent) { setInteractiveMode(mode_); break; }
        const DraftingView& parentCopy = *parent;

        const std::vector<BrepBody> bodies = collectActiveModelBodies(*sheet_, partDoc_, assyDoc_);
        BoundingBox3D bbox;
        for (const BrepBody& b : bodies) {
            if (!b.isNull()) {
                bbox.expand(b.boundingBox());
            }
        }
        const Vec3 modelCenter = bbox.valid() ? bbox.center() : Vec3{0.0, 0.0, 0.0};

        Vec2 cutA = pendingCutLinePtsSheetMm_[0];
        Vec2 cutB = pendingCutLinePtsSheetMm_[1];
        if ((cutB - cutA).lengthSq() < 1e-4) {
            const double halfSpan = std::max(18.0, parentCopy.localBounds2D.size().x * 0.58);
            cutA = {parentCopy.sheetPositionMm.x + halfSpan, parentCopy.sheetPositionMm.y};
            cutB = {parentCopy.sheetPositionMm.x - halfSpan, parentCopy.sheetPositionMm.y};
        }

        const Vec2 midSheet = (cutA + cutB) * 0.5;
        Vec2 u2D = (cutB - cutA).normalized();
        Vec2 perp2D{-u2D.y, u2D.x};
        if (((clickMm - midSheet).dot(perp2D) < 0.0) != thirdAngle(*sheet_)) {
            std::swap(cutA, cutB);
            u2D = (cutB - cutA).normalized();
            perp2D = Vec2{-u2D.y, u2D.x};
        }
        const Vec2 sightDir2D = perp2D;

        Vec3 right3D, up3D, eyeNorm3D;
        parentViewBasis3D(parentCopy, right3D, up3D, eyeNorm3D);
        const Vec2 localMidModel = parentCopy.sheetToModelPoint(midSheet);
        const Vec3 secOrigin = modelCenter + right3D * localMidModel.x + up3D * localMidModel.y;
        const Vec3 sightDir3D = (right3D * sightDir2D.x + up3D * sightDir2D.y).normalized();
        const Vec3 secNorm = -sightDir3D;

        Vec3 secVx, secVy;
        if (std::abs(u2D.x) >= std::abs(u2D.y)) {
            const Vec2 cutRight2D = (u2D.x >= 0.0) ? u2D : -u2D;
            secVx = (right3D * cutRight2D.x + up3D * cutRight2D.y).normalized();
            secVy = secNorm.cross(secVx).normalized();
        } else {
            const Vec2 cutUp2D = (u2D.y >= 0.0) ? u2D : -u2D;
            secVy = (right3D * cutUp2D.x + up3D * cutUp2D.y).normalized();
            secVx = secVy.cross(secNorm).normalized();
        }

        Vec2 placePos = snapToGrid(clickMm);
        if (std::abs(u2D.y) < 0.08 && std::abs(placePos.x - parentCopy.sheetPositionMm.x) < 12.0) {
            placePos.x = parentCopy.sheetPositionMm.x;
        } else if (std::abs(u2D.x) < 0.08 && std::abs(placePos.y - parentCopy.sheetPositionMm.y) < 12.0) {
            placePos.y = parentCopy.sheetPositionMm.y;
        }

        std::string secLabel = "A";
        for (char c = 'A'; c <= 'Z'; ++c) {
            if (c == 'B') continue; // Reserve B for default Detail View
            const std::string cand(1, c);
            bool used = false;
            for (const DraftingView& v : sheet_->views) {
                if (v.orientation == StandardViewOrientation::SectionAA && v.sectionLabel == cand) {
                    used = true;
                    break;
                }
            }
            if (!used) {
                secLabel = cand;
                break;
            }
        }

        DraftingView secView;
        secView.viewId = nextAvailableViewId(*sheet_);
        secView.name = "全剖视图 " + secLabel + "-" + secLabel;
        const bool half = mode_ == DraftingInteractiveMode::PlaceHalfSectionView;
        secView.orientation = half ? StandardViewOrientation::HalfSectionAA : StandardViewOrientation::SectionAA;
        if (half) secView.name = "半剖视图 " + secLabel + "-" + secLabel;
        secView.sectionLabel = secLabel;
        secView.parentViewId = parentCopy.viewId;
        secView.scale = parentCopy.scale;
        secView.sheetPositionMm = snapToGrid(placePos);
        secView.sectionCutLineSheetMm = {cutA, cutB};
        secView.sectionPlane.origin = secOrigin;
        secView.sectionPlane.xAxis = secVx;
        secView.sectionPlane.yAxis = secVy;
        secView.sectionPlane.zAxis = secNorm;
        secView.hatchPattern = partDoc_ && !usesAssembly(sheet_, assyDoc_)
                                   ? DraftingEngine::hatchPatternForMaterial(partDoc_->material())
                                   : parentCopy.hatchPattern;
        if (secView.hatchPattern == HatchPatternKind::CastIron) {
            secView.hatchPitchMm = 2.2;
        }

        if (projectView(secView,&parentCopy) != ErrorCode::Ok) { postPrompt(tr("无法计算剖视图")); break; }
        appendView(std::move(secView));
        pendingCutLinePtsSheetMm_.clear();
        pendingParentViewId_ = kNullTag;
        emit sheetModified();
        postPrompt(QStringLiteral("已生成精确剖视图 %1-%1（GB/T 4457.4 材料剖面线）")
                               .arg(QString::fromUtf8(secLabel.c_str())));
        setInteractiveMode(DraftingInteractiveMode::SelectAndMoveView);
        break;
    }

    case DraftingInteractiveMode::PlaceBrokenView:
    case DraftingInteractiveMode::PlaceBreakOutSectionView: {
        const bool broken = mode_ == DraftingInteractiveMode::PlaceBrokenView;
        if (!broken && pendingCutLinePtsSheetMm_.empty()) {
            const int index = hitTestView(clickMm);
            if (index < 0) { postPrompt(tr("请在父视图中选择剖切区域的中心")); break; }
            pendingParentViewId_ = sheet_->views[index].viewId;
            pendingCutLinePtsSheetMm_.push_back(clickMm);
            postPrompt(tr("单击图纸放置局部剖视图"));
            break;
        }
        BoundingBox3D box;
        for (const auto& body : collectActiveModelBodies(*sheet_, partDoc_, assyDoc_)) box.expand(body.boundingBox());
        if (!box.valid()) { postPrompt(tr("当前模型没有可投影的实体")); break; }
        DraftingView view;
        view.viewId = nextAvailableViewId(*sheet_);
        view.sheetPositionMm = snapToGrid(clickMm);
        view.scale = pendingScale_;
        view.orientation = broken ? StandardViewOrientation::BrokenShaftView : StandardViewOrientation::BreakOutSection;
        view.name = orientationDisplayNameZh(view.orientation).toStdString();
        if (partDoc_ && !usesAssembly(sheet_, assyDoc_))
            view.hatchPattern = DraftingEngine::hatchPatternForMaterial(partDoc_->material());
        QDialog dialog(this);
        dialog.setWindowTitle(QString::fromStdString(view.name));
        QFormLayout form(&dialog);
        auto input = [&](QString label, double min, double max, double value) {
            auto* spin = new QDoubleSpinBox(&dialog);
            spin->setDecimals(3); spin->setRange(min,max); spin->setValue(value);
            form.addRow(label,spin);
            return spin;
        };
        QDoubleSpinBox *first, *second, *gap=nullptr;
        if (broken) {
            const double halfLength = std::max(box.size().x,box.size().z)/2;
            const double cut = std::min(20.0,0.65*halfLength);
            first=input(tr("断裂起点（模型 mm）"),-halfLength,halfLength,-cut);
            second=input(tr("断裂终点（模型 mm）"),-halfLength,halfLength,cut);
            gap=input(tr("图上间隙（mm）"),0.001,1000,std::min(6.0,cut*view.scale));
        } else {
            const auto it = std::find_if(sheet_->views.begin(),sheet_->views.end(),[&](const auto& v){
                return v.viewId==pendingParentViewId_;
            });
            if (it==sheet_->views.end()) break;
            view.parentViewId=it->viewId;
            view.scale=it->scale;
            view.breakOutCenterLocalMm=pendingCutLinePtsSheetMm_.front()-it->sheetPositionMm;
            auto& plane=view.sectionPlane;
            parentViewBasis3D(*it,plane.xAxis,plane.yAxis,plane.zAxis);
            const Vec3 extent=box.size();
            const double halfDepth=(std::abs(plane.zAxis.x)*extent.x + std::abs(plane.zAxis.y)*extent.y +
                                    std::abs(plane.zAxis.z)*extent.z)/2;
            plane.origin=box.center()+plane.zAxis*halfDepth;
            first=input(tr("局部半径（图上 mm）"),0.1,10000,std::min(22.0,0.25*std::min(it->localBounds2D.size().x,it->localBounds2D.size().y)));
            second=input(tr("距前表面的深度（模型 mm）"),0,2*halfDepth,halfDepth);
        }
        QDialogButtonBox buttons(QDialogButtonBox::Ok|QDialogButtonBox::Cancel,&dialog);
        connect(&buttons,&QDialogButtonBox::accepted,&dialog,&QDialog::accept);
        connect(&buttons,&QDialogButtonBox::rejected,&dialog,&QDialog::reject);
        form.addRow(&buttons);
        if (dialog.exec()!=QDialog::Accepted) break;
        if (broken) {
            view.hasAxisBreak=true;
            view.breakGapStartModelMm=first->value();
            view.breakGapEndModelMm=second->value();
            view.breakVisualGapPaperMm=gap->value();
        } else {
            view.breakOutRadiusMm=first->value();
            view.breakOutDepthMm=second->value();
        }
        if (projectView(view)!=ErrorCode::Ok) { postPrompt(tr("无法生成视图，请检查断裂范围与图上间隙")); break; }
        appendView(std::move(view));
        setInteractiveMode(DraftingInteractiveMode::SelectAndMoveView);
        emit sheetModified();
        break;
    }
    case DraftingInteractiveMode::PlaceDetailView: {
        if (sheet_->views.empty()) {
            postPrompt(QStringLiteral("请先创建父视图后再添加局部放大图"));
            break;
        }

        if (pendingCutLinePtsSheetMm_.empty()) {
            const int pIdx = findParentViewNearClick(clickMm);
            if (pIdx < 0) {
                postPrompt(QStringLiteral("请在父视图上单击拾取局部放大区域圆心"));
                break;
            }
            const DraftingView& pv = sheet_->views[static_cast<std::size_t>(pIdx)];
            pendingParentViewId_ = pv.viewId;
            const Vec2 capCenter = (snapped.has_value() && snapped->viewId == pv.viewId && snapped->isArcOrCircle)
                                       ? snapped->centerSheetMm
                                       : clickMm;
            pendingCutLinePtsSheetMm_.push_back(capCenter);
            postPrompt(QStringLiteral("局部放大视图 B：第 2 步 — 移动鼠标预览截取圆半径，单击确定并生成 2:1 局部放大图"));
            update();
            break;
        }

        const DraftingView* parent = viewById(*sheet_, pendingParentViewId_);
        if (!parent) { setInteractiveMode(mode_); break; }
        const DraftingView& parentCopy = *parent;
        const Vec2 capCenterSheet = pendingCutLinePtsSheetMm_[0];
        const double d = (clickMm - capCenterSheet).length();
        const bool clickedFarToPlace = (d > 42.0 && hitTestView(clickMm) < 0);
        const double capRadiusMm = clickedFarToPlace ? 15.0 : std::clamp(d < 2.0 ? 14.0 : d, 5.0, 35.0);

        const Vec2 paper = sheet_->paperDimensionsMm();
        Vec2 placePos = clickedFarToPlace
                            ? clickMm
                            : (parentCopy.sheetPositionMm +
                               Vec2{parentCopy.localBounds2D.size().x * 0.65 + capRadiusMm * 2.0 + 30.0, 18.0});
        placePos.x = std::clamp(placePos.x, 55.0, paper.x - 45.0);
        placePos.y = std::clamp(placePos.y, 85.0, paper.y - 35.0);

        std::string detLabel = "B";
        for (char c = 'B'; c <= 'Z'; ++c) {
            const std::string cand(1, c);
            bool used = false;
            for (const DraftingView& v : sheet_->views) {
                if (v.orientation == StandardViewOrientation::DetailMagnified && v.detailLabel == cand) {
                    used = true;
                    break;
                }
            }
            if (!used) {
                detLabel = cand;
                break;
            }
        }

        DraftingView detView;
        detView.viewId = nextAvailableViewId(*sheet_);
        detView.name = "局部放大 " + detLabel;
        detView.orientation = StandardViewOrientation::DetailMagnified;
        detView.parentViewId = parentCopy.viewId;
        detView.detailLabel = detLabel;
        detView.scale = parentCopy.scale * 2.0;
        detView.detailCenterInParentMm = capCenterSheet - parentCopy.sheetPositionMm;
        detView.detailCaptureRadiusMm = capRadiusMm;
        detView.sheetPositionMm = snapToGrid(placePos);

        const double detScale = detView.scale;
        DraftingEngine::computeViewProjection(detView, {}, &parentCopy);
        appendView(std::move(detView));
        pendingCutLinePtsSheetMm_.clear();
        pendingParentViewId_ = kNullTag;
        emit sheetModified();
        postPrompt(QStringLiteral("已生成局部放大 %1 (%2)")
                               .arg(QString::fromUtf8(detLabel.c_str()),
                                    QString::fromUtf8(drafting_detail::formatScaleRatio(detScale).c_str())));
        setInteractiveMode(DraftingInteractiveMode::SelectAndMoveView);
        break;
    }

    case DraftingInteractiveMode::AddSymmetryCenterline: {
        if (!snapped.has_value() || snapped->isArcOrCircle) {
            postPrompt(QStringLiteral("请点选视图中的直线轮廓边（橙色高亮线段）"));
            break;
        }
        if (!firstDimAnchor_.has_value()) {
            firstDimAnchor_ = snapped;
            postPrompt(QStringLiteral("已选第一条直线边：请点选同一视图中的第二条平行/对称直线边"));
            update();
        } else {
            if (snapped->viewId != firstDimAnchor_->viewId ||
                (snapped->centerSheetMm - firstDimAnchor_->centerSheetMm).length() < 0.2) {
                postPrompt(QStringLiteral("请点选同一视图中的另一条直线边（右键取消重选）"));
                break;
            }
            for (const DraftingView& v : sheet_->views) {
                if (v.viewId == snapped->viewId) {
                    DraftingEngine::addSymmetryCenterlineBetweenParallelLines(
                        *sheet_,
                        v.viewId,
                        firstDimAnchor_->p1SheetMm - v.sheetPositionMm,
                        firstDimAnchor_->p2SheetMm - v.sheetPositionMm,
                        snapped->p1SheetMm - v.sheetPositionMm,
                        snapped->p2SheetMm - v.sheetPositionMm);
                    break;
                }
            }
            firstDimAnchor_.reset();
            emit sheetModified();
            postPrompt(QStringLiteral("已生成国标点画对称中心线（双端超出轮廓 3 mm）"));
            update();
        }
        break;
    }

    case DraftingInteractiveMode::AddBoltCircleCenterline: {
        if (!snapped.has_value() || !snapped->isArcOrCircle) {
            postPrompt(QStringLiteral("请点选视图中的圆孔轮廓（橙色高亮圆）以提取孔心"));
            break;
        }
        const DraftingView* ownerView = nullptr;
        for (const DraftingView& v : sheet_->views) {
            if (v.viewId == snapped->viewId) {
                ownerView = &v;
                break;
            }
        }
        if (!ownerView) {
            break;
        }
        if (pendingParentViewId_ != kNullTag && pendingParentViewId_ != ownerView->viewId) {
            pendingBoltHoleCentersLocalMm_.clear();
        }
        pendingParentViewId_ = ownerView->viewId;
        const Vec2 holeLocal = snapped->centerSheetMm - ownerView->sheetPositionMm;
        for (const Vec2& ex : pendingBoltHoleCentersLocalMm_) {
            if ((ex - holeLocal).length() < 0.2) {
                postPrompt(QStringLiteral("该圆孔已选取，请点选分度圆上的其余圆孔"));
                return;
            }
        }
        pendingBoltHoleCentersLocalMm_.push_back(holeLocal);

        if (pendingBoltHoleCentersLocalMm_.size() >= 3 && !shiftHeld) {
            DraftingEngine::addBoltCircleCenterline(*sheet_, pendingParentViewId_, pendingBoltHoleCentersLocalMm_);
            pendingBoltHoleCentersLocalMm_.clear();
            pendingParentViewId_ = kNullTag;
            emit sheetModified();
            postPrompt(QStringLiteral("已自动拟合孔阵分度圆中心线与径向十字线"));
        } else {
            postPrompt(QStringLiteral("已拾取 %1 个圆孔：点满 3 孔自动生成（或按住 Shift 选更多孔后右键/双击完成）")
                                   .arg(pendingBoltHoleCentersLocalMm_.size()));
        }
        update();
        break;
    }

    case DraftingInteractiveMode::AddDiameterDimension:
    case DraftingInteractiveMode::AddRadiusDimension: {
        if (!snapped.has_value() || !snapped->isArcOrCircle) {
            postPrompt(QStringLiteral("请将鼠标移至投影圆或圆弧上（高亮橙色时）单击"));
            break;
        }
        const bool isDia = (mode_ == DraftingInteractiveMode::AddDiameterDimension);
        DraftingDimension2D dim;
        dim.id = nextAvailableDimId(*sheet_);
        dim.ownerViewId = snapped->viewId;
        dim.kind = isDia ? Dimension2DKind::Diameter : Dimension2DKind::Radius;
        dim.p1SheetMm = snapped->p1SheetMm;
        dim.p2SheetMm = snapped->centerSheetMm;
        const Vec2 outDir = (snapped->p1SheetMm - snapped->centerSheetMm).normalized();
        dim.textSheetMm = snapped->p1SheetMm + Vec2{outDir.x >= 0.0 ? 10.0 : -10.0, outDir.y >= 0.0 ? 9.0 : -9.0};
        dim.modelValue = isDia ? snapped->trueModelLengthOrDia : (0.5 * snapped->trueModelLengthOrDia);
        dim.prefix = isDia ? "Φ" : "R";
        bindSnap(dim, *snapped);
        if (shiftHeld && !openIsoDimensionEditorDialog(this, themeMode_, dim)) {
            break;
        }
        placeDimension(dim);
        emit sheetModified();
        update();
        break;
    }

    case DraftingInteractiveMode::AddSmartDimension: {
        if (!firstDimAnchor_.has_value()) {
            if (!snapped.has_value()) {
                postPrompt(QStringLiteral("未捕捉到视图几何边，请靠近投影轮廓线或圆单击"));
                break;
            }
            if (snapped->isArcOrCircle) {
                DraftingDimension2D dim;
                dim.id = nextAvailableDimId(*sheet_);
                dim.ownerViewId = snapped->viewId;
                dim.kind = Dimension2DKind::Diameter;
                dim.p1SheetMm = snapped->p1SheetMm;
                dim.p2SheetMm = snapped->centerSheetMm;
                dim.textSheetMm = snapped->p1SheetMm + Vec2{11.0, 9.5};
                dim.modelValue = snapped->trueModelLengthOrDia;
                dim.prefix = "Φ";
                bindSnap(dim, *snapped);
                if (shiftHeld && !openIsoDimensionEditorDialog(this, themeMode_, dim)) {
                    break;
                }
                placeDimension(dim);
                emit sheetModified();
                postPrompt(QStringLiteral("已添加直径尺寸标注 Φ%1（双击可配置 ISO 286 极限配合）")
                                       .arg(QString::fromUtf8(formatDimNumber(snapped->trueModelLengthOrDia).c_str())));
                update();
                break;
            }
            firstDimAnchor_ = snapped;
            postPrompt(QStringLiteral("已选中第一条边：单击放置尺寸（Shift+单击 或 右键放置打开 ISO 286 极限配合编辑器）"));
            update();
        } else {
            const SnapLineHit a1 = *firstDimAnchor_;
            firstDimAnchor_.reset();
            DraftingDimension2D dim = buildLinearDimFromAnchor(a1, snapped);
            if (shiftHeld && !openIsoDimensionEditorDialog(this, themeMode_, dim)) {
                postPrompt(initialToolPrompt());
                break;
            }
            placeDimension(dim);
            emit sheetModified();
            update();
        }
        break;
    }

    case DraftingInteractiveMode::AddAngularDimension:
    case DraftingInteractiveMode::AddChamferDimension:
    case DraftingInteractiveMode::AddOrdinateDimension:
    case DraftingInteractiveMode::AddHoleThreadCallout: {
        const int index=hitTestView(clickMm);
        const SafeTag id = snapped ? snapped->viewId : index>=0 ? sheet_->views[index].viewId : kNullTag;
        const auto it=std::find_if(sheet_->views.begin(),sheet_->views.end(),[&](const auto& v){return v.viewId==id;});
        if (it==sheet_->views.end()) { postPrompt(tr("请选择视图中的几何元素")); break; }
        DraftingDimension2D dim;
        dim.id=nextAvailableDimId(*sheet_);
        dim.ownerViewId=id;
        if (mode_==DraftingInteractiveMode::AddOrdinateDimension) {
            Vec2 point=clickMm;
            if (snapped) {
                point=snapped->pickedSheetMm;
                if (snapped->isArcOrCircle) point=snapped->centerSheetMm;
                else if ((point-snapped->p1SheetMm).length()<snapTolMm) point=snapped->p1SheetMm;
                else if ((point-snapped->p2SheetMm).length()<snapTolMm) point=snapped->p2SheetMm;
            }
            if (!ordinateOriginSheetMm_ || pendingParentViewId_!=id) {
                ordinateOriginSheetMm_=point; pendingParentViewId_=id;
                postPrompt(tr("已设置原点。单击标注 X，Shift+单击标注 Y"));
                break;
            }
            dim.kind=shiftHeld ? Dimension2DKind::OrdinateY : Dimension2DKind::OrdinateX;
            dim.p1SheetMm=*ordinateOriginSheetMm_;
            dim.p2SheetMm=point;
            const Vec2 model=it->sheetToModelPoint(point)-it->sheetToModelPoint(dim.p1SheetMm);
            dim.modelValue=shiftHeld ? model.y : model.x;
            dim.prefix=shiftHeld ? "Y " : "X ";
            dim.textSheetMm=point+(shiftHeld ? Vec2{11,3} : Vec2{3,11});
        } else if (mode_==DraftingInteractiveMode::AddHoleThreadCallout) {
            if (!snapped || !snapped->isArcOrCircle) { postPrompt(tr("请选择投影孔的圆边")); break; }
            dim.kind=Dimension2DKind::HoleThreadCallout;
            dim.p1SheetMm=snapped->p1SheetMm; dim.p2SheetMm=snapped->centerSheetMm;
            dim.modelValue=snapped->trueModelLengthOrDia;
            const auto* source = sourceOfSnap(*it, *snapped, true);
            if (!source) { postPrompt(tr("请选择投影孔的圆边")); break; }
            const PartDocument* holePart = partDoc_;
            if (usesAssembly(sheet_, assyDoc_)) {
                const auto* occurrence = assyDoc_ && source->sourceCompTag
                    ? assyDoc_->findComponent(source->sourceCompTag) : nullptr;
                holePart = occurrence ? occurrence->part.get() : nullptr;
            }
            dim.overrideText = DraftingEngine::buildHoleAndThreadCalloutText(holePart, *it, *source);
            if (dim.overrideText.empty()) {
                postPrompt(tr("外圆请使用直径标注，或选择孔的圆边"));
                break;
            }
            dim.textSheetMm=dim.p1SheetMm+Vec2{12,9};
        } else {
            if (!snapped || !snapped->straightEdge) { postPrompt(tr("请选择投影直边")); break; }
            const Vec2 edge=snapped->p2SheetMm-snapped->p1SheetMm;
            if (mode_==DraftingInteractiveMode::AddChamferDimension) {
                if (std::abs(std::abs(edge.x)-std::abs(edge.y))>edge.length()*1e-5) {
                    postPrompt(tr("C 倒角尺寸需要 45° 倒角边")); break;
                }
                dim.kind=Dimension2DKind::ChamferC;
                dim.modelValue=snapped->trueModelLengthOrDia/std::sqrt(2.0);
                dim.p1SheetMm=snapped->centerSheetMm; dim.p2SheetMm=snapped->p2SheetMm;
                dim.textSheetMm=dim.p1SheetMm+Vec2{10,8}; dim.prefix="C";
            } else {
                if (!firstDimAnchor_) { firstDimAnchor_=snapped; postPrompt(tr("请选择同一视图中的第二条直边")); break; }
                const auto& first=*firstDimAnchor_;
                const Vec2 u=(first.p2SheetMm-first.p1SheetMm).normalized(), v=edge.normalized();
                if (first.viewId!=id || std::abs(u.cross(v))<1e-8) { postPrompt(tr("两条边必须位于同一视图且不平行")); break; }
                const Vec2 vertex=first.p1SheetMm+u*((snapped->p1SheetMm-first.p1SheetMm).cross(v)/u.cross(v));
                auto ray=[&](const SnapLineHit& hit) {
                    Vec2 d=hit.pickedSheetMm-vertex;
                    if (d.lengthSq()<1e-8) d=(hit.p1SheetMm-vertex).lengthSq()>(hit.p2SheetMm-vertex).lengthSq()
                                                ? hit.p1SheetMm-vertex : hit.p2SheetMm-vertex;
                    return d.normalized();
                };
                const Vec2 r1=ray(first), r2=ray(*snapped);
                dim.kind=Dimension2DKind::Angular; dim.angularVertexSheetMm=vertex;
                dim.p1SheetMm=vertex+r1; dim.p2SheetMm=vertex+r2;
                dim.modelValue=std::atan2(std::abs(r1.cross(r2)),r1.dot(r2))*180/kPi;
                dim.textSheetMm=vertex+(r1+r2).normalized()*std::clamp((clickMm-vertex).length(),6.0,25.0);
                firstDimAnchor_.reset();
            }
        }
        placeDimension(dim);
        emit sheetModified();
        update();
        break;
    }
    case DraftingInteractiveMode::AddDatumTriangle:
    case DraftingInteractiveMode::AddWeldSymbol:
    case DraftingInteractiveMode::AddGdtFrame:
    case DraftingInteractiveMode::AddSurfaceRoughness:
    case DraftingInteractiveMode::AddLeaderNote:
    case DraftingInteractiveMode::AddBalloon: {
        DraftingSymbol2D sym;
        sym.id = nextAvailableSymId(*sheet_);
        if (snapped.has_value()) {
            sym.ownerViewId = snapped->viewId;
            sym.attachSheetMm = snapped->isArcOrCircle ? snapped->p1SheetMm : snapped->centerSheetMm;
        } else {
            const int vIdx = hitTestView(clickMm);
            if (vIdx >= 0) {
                sym.ownerViewId = sheet_->views[static_cast<std::size_t>(vIdx)].viewId;
            }
            sym.attachSheetMm = snapToGrid(clickMm);
        }
        sym.elbowSheetMm = sym.attachSheetMm + Vec2{14.0, 12.0};

        if (mode_ == DraftingInteractiveMode::AddDatumTriangle || mode_ == DraftingInteractiveMode::AddWeldSymbol) {
            if (snapped) sym.attachSheetMm=snapped->pickedSheetMm;
            const bool datum=mode_==DraftingInteractiveMode::AddDatumTriangle;
            sym.kind=datum ? DraftingSymbolKind::DatumTriangle : DraftingSymbolKind::WeldSymbol;
            sym.elbowSheetMm=sym.attachSheetMm+(datum ? Vec2{0,9} : Vec2{12,10});
            bool ok=false;
            if (!datum) {
                const QStringList types{tr("角焊缝"),tr("V 形坡口")};
                const QString type=QInputDialog::getItem(this,tr("焊接符号"),tr("焊缝形式"),types,0,false,&ok);
                if (!ok) break;
                sym.weldVGroove=type==types[1];
            }
            const QString value=QInputDialog::getText(this,datum ? tr("基准符号") : tr("焊接符号"),
                datum ? tr("基准字母") : tr("焊缝尺寸"),QLineEdit::Normal,datum ? "A" : "6",&ok);
            if (!ok || value.trimmed().isEmpty()) break;
            sym.text=value.trimmed().toStdString();
        } else if (mode_ == DraftingInteractiveMode::AddGdtFrame) {
            sym.kind = DraftingSymbolKind::FeatureControlFrame;
            sym.fcf.characteristic = GdtCharacteristic::Position;
            sym.fcf.diameterZone = true;
            sym.fcf.toleranceValueMm = 0.02;
            sym.fcf.primaryDatum = "A";
            sym.fcf.secondaryDatum = "B";
            if (!openGdtFrameDialog(this, themeMode_, sym.fcf)) {
                break;
            }
        } else if (mode_ == DraftingInteractiveMode::AddSurfaceRoughness) {
            sym.kind = DraftingSymbolKind::SurfaceRoughness;
            sym.text = "Ra 1.6";
            sym.balloonNumber = 1; // 去除材料
            sym.elbowSheetMm = sym.attachSheetMm;
            if (!openSurfaceRoughnessDialog(this, sym)) {
                break;
            }
        } else if (mode_ == DraftingInteractiveMode::AddLeaderNote) {
            sym.kind = DraftingSymbolKind::LeaderNote;
            sym.text = "高频淬火 HRC48-52";
            QDialog noteDlg(this);
            noteDlg.setWindowTitle(QStringLiteral("编辑技术引线标注"));
            auto* nf = new QFormLayout(&noteDlg);
            auto* editTxt = new QLineEdit(QString::fromUtf8(sym.text.c_str()), &noteDlg);
            nf->addRow(QStringLiteral("引线文字:"), editTxt);
            auto* nb = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &noteDlg);
            QObject::connect(nb, &QDialogButtonBox::accepted, &noteDlg, &QDialog::accept);
            QObject::connect(nb, &QDialogButtonBox::rejected, &noteDlg, &QDialog::reject);
            nf->addRow(nb);
            if (noteDlg.exec() != QDialog::Accepted) {
                break;
            }
            sym.text = editTxt->text().trimmed().toUtf8().toStdString();
        } else {
            sym.kind = DraftingSymbolKind::BalloonCallout;
            int maxNum = 0;
            for (const DraftingSymbol2D& existing : sheet_->symbols) {
                if (existing.kind == DraftingSymbolKind::BalloonCallout) {
                    maxNum = std::max(maxNum, existing.balloonNumber);
                }
            }
            const auto* owner = snapped ? viewById(*sheet_, snapped->viewId) : nullptr;
            const auto* line = owner ? sourceOfSnap(*owner, *snapped) : nullptr;
            const auto component = line ? line->sourceCompTag : kNullTag;
            const BomRow* candidate = nullptr;
            for (const auto& row : sheet_->bomRows) {
                const auto& tags = row.componentTags;
                if (component && std::find(tags.begin(), tags.end(), component) != tags.end()) {
                    candidate = &row;
                    break;
                }
                if (!candidate && std::none_of(sheet_->symbols.begin(), sheet_->symbols.end(), [&](const auto& s) {
                    return s.kind == DraftingSymbolKind::BalloonCallout && s.balloonNumber == row.itemNumber;
                })) candidate = &row;
            }
            setBalloonItem(sym, *sheet_, candidate ? candidate->itemNumber : maxNum + 1);
            sym.elbowSheetMm = sym.attachSheetMm + Vec2{16.0, 14.0};
        }

        if (sym.kind != DraftingSymbolKind::SurfaceRoughness)
            sym.elbowSheetMm = snapToGrid(sym.elbowSheetMm);
        sheet_->symbols.push_back(std::move(sym));
        emit sheetModified();
        update();
        break;
    }
    }
}

void DraftingCanvas::mouseMoveEvent(QMouseEvent* event) {
    const QPoint curPt = event->position().toPoint();
    const QPoint deltaPx = curPt - lastMousePos_.value_or(curPt);
    lastMousePos_ = curPt;
    currentCursorPaperMm_ = widgetToPaperMm(event->position());

    if (sheet_ && (draggingDim_ || draggingSym_)) {
        const Vec2 target = snapToGrid(currentCursorPaperMm_ + dragOffsetMm_);
        if (draggingDim_ && selectedDimensionIndex_ >= 0 && selectedDimensionIndex_ < int(sheet_->dimensions.size())) {
            auto& dim = sheet_->dimensions[selectedDimensionIndex_];
            dim.textSheetMm = target;
        }
        if (draggingSym_ && selectedSymbolIndex_ >= 0 && selectedSymbolIndex_ < int(sheet_->symbols.size())) {
            auto& sym = sheet_->symbols[selectedSymbolIndex_];
            const Vec2 step = target - sym.elbowSheetMm;
            if (sym.kind == DraftingSymbolKind::BalloonCallout && step.lengthSq() > 1e-12)
                sym.autoBalloon = false;
            sym.elbowSheetMm = target;
            if (event->modifiers() & Qt::ShiftModifier) sym.attachSheetMm = sym.attachSheetMm + step;
        }
        emit sheetModified();
        update();
        return;
    }
    if (panningPaper_) {
        paperOriginPx_ += QPointF(deltaPx.x(), deltaPx.y());
        currentCursorPaperMm_ = widgetToPaperMm(event->position());
        update();
        return;
    }

    if (draggingViewIndex_ >= 0 && sheet_ &&
        draggingViewIndex_ < static_cast<int>(sheet_->views.size())) {
        DraftingView& movedView = sheet_->views[static_cast<std::size_t>(draggingViewIndex_)];
        const Vec2 oldPos = movedView.sheetPositionMm;
        const Vec2 rawTarget = currentCursorPaperMm_ + dragOffsetMm_;
        Vec2 targetPos = snapToGrid(rawTarget);

        // Orthogonal locking when dragging a projected child view relative to its parent Base View
        const bool bypass = event->modifiers().testFlag(Qt::ShiftModifier);
        const bool align = orthoAlignLock_ && movedView.lockOrthographicAlignment && !bypass;
        if (!bypass && movedView.parentViewId != kNullTag) {
            for (const DraftingView& pv : sheet_->views) {
                if (pv.viewId == movedView.parentViewId) {
                    const auto axis = projectionAxis(pv, movedView);
                    if (axis == ProjectionAxis::Vertical && (align || std::abs(rawTarget.x - pv.sheetPositionMm.x) <= 1.5)) {
                        targetPos.x = pv.sheetPositionMm.x;
                    } else if (axis == ProjectionAxis::Horizontal && (align || std::abs(rawTarget.y - pv.sheetPositionMm.y) <= 1.5)) {
                        targetPos.y = pv.sheetPositionMm.y;
                    }
                    break;
                }
            }
        }

        const Vec2 stepDelta = targetPos - oldPos;
        movedView.sheetPositionMm = targetPos;
        translateViewOwnedAnnotations(*sheet_, movedView.viewId, stepDelta);

        // Propagate orthogonal lock & cutting-plane lines when dragging a parent Base View
        for (DraftingView& child : sheet_->views) {
            if (child.parentViewId == movedView.viewId && child.viewId != movedView.viewId) {
                if (child.orientation == StandardViewOrientation::SectionAA || child.orientation == StandardViewOrientation::HalfSectionAA) {
                    for (Vec2& cp : child.sectionCutLineSheetMm) {
                        cp = cp + stepDelta;
                    }
                }
                if (!align || !child.lockOrthographicAlignment) continue;
                const Vec2 childOld = child.sheetPositionMm;
                const auto axis = projectionAxis(movedView, child);
                if (axis == ProjectionAxis::Vertical) {
                    child.sheetPositionMm.x += stepDelta.x;
                } else if (axis == ProjectionAxis::Horizontal) {
                    child.sheetPositionMm.y += stepDelta.y;
                }
                translateViewOwnedAnnotations(*sheet_, child.viewId, child.sheetPositionMm - childOld);
            }
        }

        emit sheetModified();
        update();
        return;
    }

    if (mode_ != DraftingInteractiveMode::SelectAndMoveView) {
        const double snapTolMm = std::clamp(10.0 / std::max(0.4, pxPerMm_), 2.5, 8.0);
        hoverGeometry_ = snapViewGeometry(currentCursorPaperMm_, snapTolMm);
    } else {
        hoverGeometry_.reset();
        updateViewHover(hitTestView(currentCursorPaperMm_));
    }
    update();
}

void DraftingCanvas::mouseReleaseEvent(QMouseEvent* event) {
    if (panningPaper_ && (event->button() == Qt::MiddleButton || event->button() == Qt::RightButton ||
                          event->button() == Qt::LeftButton)) {
        panningPaper_ = false;
        setCursor(mode_ == DraftingInteractiveMode::SelectAndMoveView ? Qt::ArrowCursor : Qt::CrossCursor);
    }
    if ((draggingDim_ || draggingSym_ || draggingViewIndex_ >= 0) && event->button() == Qt::LeftButton) {
        draggingDim_ = draggingSym_ = false;
        draggingViewIndex_ = -1;
        setCursor(Qt::ArrowCursor);
    }
    positionActionBar();
    update();
}

void DraftingCanvas::mouseDoubleClickEvent(QMouseEvent* event) {
    if (!sheet_ || event->button() != Qt::LeftButton) {
        return;
    }

    if (mode_ == DraftingInteractiveMode::AddBoltCircleCenterline &&
        pendingParentViewId_ != kNullTag && pendingBoltHoleCentersLocalMm_.size() >= 2) {
        DraftingEngine::addBoltCircleCenterline(*sheet_, pendingParentViewId_, pendingBoltHoleCentersLocalMm_);
        pendingBoltHoleCentersLocalMm_.clear();
        pendingParentViewId_ = kNullTag;
        emit sheetModified();
        postPrompt(QStringLiteral("已生成孔阵分度圆中心线与径向十字线"));
        update();
        return;
    }

    const Vec2 clickMm = widgetToPaperMm(event->position());
    const Vec2 paper = sheet_->paperDimensionsMm();
    const bool overRequirements = !sheet_->titleBlock.technicalRequirements.empty() &&
                                  technicalRequirementsRect(*sheet_).contains(clickMm.x,clickMm.y);
    if (overRequirements || (clickMm.x >= paper.x-185 && clickMm.x <= paper.x && clickMm.y >= 0 && clickMm.y <= 95)) {
        openTitleBlockEditorDialog();
        return;
    }
    selectAt(clickMm);
    if (selectedViewIndex_ >= 0 && mode_ == DraftingInteractiveMode::SelectAndMoveView)
        showSelectionMenu(clickMm, event->globalPosition().toPoint());
    else
        editSelectedAnnotation();
}

void DraftingCanvas::openTitleBlockEditorDialog() {
    if (!sheet_) return;
    QDialog dlg(this);
    dlg.setWindowTitle(QStringLiteral("编辑国标工程图标题栏与技术要求 (GB/T 10609.1)"));
    dlg.setMinimumWidth(460);

    auto* form = new QFormLayout(&dlg);
    auto* editCompany = new QLineEdit(QString::fromUtf8(sheet_->titleBlock.companyName.c_str()), &dlg);
    auto* editTitle = new QLineEdit(QString::fromUtf8(sheet_->titleBlock.drawingTitle.c_str()), &dlg);
    auto* editNumber = new QLineEdit(QString::fromUtf8(sheet_->titleBlock.drawingNumber.c_str()), &dlg);
    auto* editMaterial = new QLineEdit(QString::fromUtf8(sheet_->titleBlock.materialText.c_str()), &dlg);
    auto* editScale = new QLineEdit(QString::fromUtf8(sheet_->titleBlock.scaleText.c_str()), &dlg);
    auto* editDesigner = new QLineEdit(QString::fromUtf8(sheet_->titleBlock.designer.c_str()), &dlg);
    auto* editChecker = new QLineEdit(QString::fromUtf8(sheet_->titleBlock.checker.c_str()), &dlg);
    auto* editStage = new QComboBox(&dlg);
    editStage->setEditable(true);
    editStage->addItems({QStringLiteral("S"), QStringLiteral("A"), QStringLiteral("B")});
    editStage->setCurrentText(QString::fromStdString(sheet_->stageCode));
    const auto& date = sheet_->issueDateIso.empty() ? sheet_->titleBlock.dateText : sheet_->issueDateIso;
    auto* editDate = new QLineEdit(QString::fromStdString(date), &dlg);
    editDate->setPlaceholderText(tr("留空使用当天日期（%1）").arg(QDate::currentDate().toString(Qt::ISODate)));

    QStringList reqLines;
    for (const std::string& r : sheet_->titleBlock.technicalRequirements) {
        reqLines.append(QString::fromUtf8(r.c_str()));
    }
    auto* editReqs = new QPlainTextEdit(reqLines.join('\n'), &dlg);
    editReqs->setMaximumHeight(96);

    form->addRow(QStringLiteral("单位名称:"), editCompany);
    form->addRow(QStringLiteral("图样名称:"), editTitle);
    form->addRow(QStringLiteral("图样代号:"), editNumber);
    form->addRow(QStringLiteral("材料牌号:"), editMaterial);
    form->addRow(QStringLiteral("图样比例:"), editScale);
    form->addRow(QStringLiteral("设计签名:"), editDesigner);
    form->addRow(QStringLiteral("审核签名:"), editChecker);
    form->addRow(tr("阶段（S 样机 / A 小批 / B 量产）"), editStage);
    form->addRow(QStringLiteral("制图日期:"), editDate);
    form->addRow(QStringLiteral("技术要求:"), editReqs);

    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
    QObject::connect(buttons, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    form->addRow(buttons);

    if (dlg.exec() == QDialog::Accepted) {
        sheet_->titleBlock.companyName = editCompany->text().trimmed().toUtf8().toStdString();
        sheet_->titleBlock.drawingTitle = editTitle->text().trimmed().toUtf8().toStdString();
        sheet_->titleBlock.drawingNumber = editNumber->text().trimmed().toUtf8().toStdString();
        sheet_->titleBlock.materialText = editMaterial->text().trimmed().toUtf8().toStdString();
        sheet_->titleBlock.scaleText = editScale->text().trimmed().toUtf8().toStdString();
        sheet_->titleBlock.designer = editDesigner->text().trimmed().toUtf8().toStdString();
        sheet_->titleBlock.checker = editChecker->text().trimmed().toUtf8().toStdString();
        sheet_->stageCode = editStage->currentText().trimmed().toStdString();
        sheet_->issueDateIso = editDate->text().trimmed().toStdString();
        sheet_->titleBlock.dateText = sheet_->issueDateIso;

        sheet_->titleBlock.technicalRequirements.clear();
        for (const QString& line : editReqs->toPlainText().split('\n', Qt::SkipEmptyParts)) {
            sheet_->titleBlock.technicalRequirements.push_back(line.trimmed().toUtf8().toStdString());
        }
        emit sheetModified();
        postPrompt(QStringLiteral("已更新工程图标题栏与技术要求"));
        update();
    }
}

void DraftingCanvas::wheelEvent(QWheelEvent* event) {
    const bool isTrackpad = (event->device() && event->device()->type() == QInputDevice::DeviceType::TouchPad) ||
                            event->phase() != Qt::NoScrollPhase || !event->pixelDelta().isNull();
    if (isTrackpad) {
        const QPointF px = !event->pixelDelta().isNull() ? QPointF(event->pixelDelta())
                                                         : QPointF(event->angleDelta()) / 2.0;
        wheelIdleTimer_->start(ds::motion::popupMs);
        lastMousePos_ = event->position().toPoint();
        if (event->modifiers() & Qt::ControlModifier) {
            if (std::abs(px.y()) > 1e-6) zoomBy(std::pow(1.0035, px.y()), event->position());
        } else if (!px.isNull()) {
            paperOriginPx_ += px;
            updateViewHover(-1);
            hoverGeometry_.reset();
            refreshNavigation();
            update();
        }
        if (event->phase() == Qt::ScrollEnd) {
            wheelIdleTimer_->stop();
            positionActionBar();
        }
        event->accept();
        return;
    }

    const int delta = event->angleDelta().y() ? event->angleDelta().y() : event->pixelDelta().y();
    if (delta != 0) {
        wheelIdleTimer_->start(ds::motion::popupMs);
        lastMousePos_ = event->position().toPoint();
        zoomBy(std::pow(1.0014, delta), event->position());
    }
    if (event->phase() == Qt::ScrollEnd) {
        wheelIdleTimer_->stop();
        positionActionBar();
    }
    event->accept();
}

void DraftingCanvas::zoomToActualSize() {
    zoomBy(kActualSizePxPerMm / pxPerMm_, rect().center());
}

void DraftingCanvas::zoomBy(double factor, const QPointF& anchorWidgetPx) {
    if (!std::isfinite(factor) || factor <= 0.0) return;
    const double scale = std::clamp(pxPerMm_ * factor, 0.1 * kActualSizePxPerMm, 8.0 * kActualSizePxPerMm);
    paperOriginPx_ = anchorWidgetPx + (paperOriginPx_ - anchorWidgetPx) * (scale / pxPerMm_);
    pxPerMm_ = scale;
    updateViewHover(-1);
    hoverGeometry_.reset();
    refreshNavigation();
    update();
}

int DraftingCanvas::zoomPercent() const {
    return qRound(pxPerMm_ / kActualSizePxPerMm * 100.0);
}

void DraftingCanvas::setOrthoAlignLock(bool on) {
    orthoAlignLock_ = on;
    refreshNavigation();
    update();
}

bool DraftingCanvas::orthoAlignLock() const noexcept {
    return orthoAlignLock_;
}

void DraftingCanvas::setGridSnap(bool on) {
    gridSnap_ = on;
    refreshNavigation();
    update();
}

bool DraftingCanvas::gridSnap() const noexcept {
    return gridSnap_;
}

QString DraftingCanvas::currentPrompt() const {
    return lastPrompt_;
}

void DraftingCanvas::postPrompt(const QString& msg) {
    lastPrompt_ = mode_ == DraftingInteractiveMode::SelectAndMoveView ? QString() : msg;
    update();
    emit statusMessage(msg);
}

void DraftingCanvas::exitTool() {
    const auto previous = mode_;
    mode_ = DraftingInteractiveMode::SelectAndMoveView;
    resetInteraction();
    if (previous != mode_) postPrompt(QStringLiteral("已退出 %1").arg(toolName(previous)));
    else update();
}

bool DraftingCanvas::event(QEvent* event) {
    if (event->type() == QEvent::NativeGesture) {
        const auto* gesture = static_cast<QNativeGestureEvent*>(event);
        if (gesture->gestureType() == Qt::ZoomNativeGesture) {
            zoomBy(std::max(0.1, 1.0 + gesture->value()), gesture->position());
            event->accept();
            return true;
        }
        if (gesture->gestureType() == Qt::SmartZoomNativeGesture) {
            zoomToFitSheet();
            event->accept();
            return true;
        }
    }
    if (event->type() == QEvent::ShortcutOverride && canvasShortcut(*static_cast<QKeyEvent*>(event))) {
        event->accept();
        return true;
    }
    return QWidget::event(event);
}

bool DraftingCanvas::eventFilter(QObject* watched, QEvent* event) {
    if ((watched == navPanel_ || watched == actionBar_) && event->type() == QEvent::Enter) {
        updateViewHover(-1);
        hoverGeometry_.reset();
        update();
    }
    return QWidget::eventFilter(watched, event);
}

Vec2 DraftingCanvas::snapToGrid(Vec2 point) const {
    if (!gridSnap_) return point;
    return {5 * std::round(point.x / 5), 5 * std::round(point.y / 5)};
}

QRectF DraftingCanvas::viewRectPx(const DraftingView& view) const {
    const QRectF mm = viewBoundsMm(view, 5);
    return QRectF(paperMmToWidget({mm.left(), mm.bottom()}), paperMmToWidget({mm.right(), mm.top()}));
}

void DraftingCanvas::updateViewHover(int index) {
    if (hoveredViewIndex_ == index) return;
    hoveredViewIndex_ = index;
    showHoverHint_ = false;
    if (index < 0) return;
    QSettings settings(QSettings::defaultFormat(), QSettings::UserScope,
                       QStringLiteral("UGNXStudio"), QStringLiteral("Studio4"));
    const QString key = QStringLiteral("drafting/hoverHintCount");
    const int count = settings.value(key, 0).toInt();
    if (count < 3) {
        showHoverHint_ = true;
        settings.setValue(key, count + 1);
    }
}

void DraftingCanvas::refreshNavigation() {
    if (lastMousePos_) currentCursorPaperMm_ = widgetToPaperMm(*lastMousePos_);
    navPanel_->sync(*this);
    navPanel_->move(width() - navPanel_->width() - ds::space::lg, height() - navPanel_->height() - ds::space::lg);
    positionActionBar();
}

void DraftingCanvas::positionActionBar() {
    if (!sheet_ || mode_ != DraftingInteractiveMode::SelectAndMoveView || panningPaper_ ||
        draggingViewIndex_ >= 0 || draggingDim_ || draggingSym_ || wheelIdleTimer_->isActive()) {
        actionBar_->hide();
        return;
    }
    const bool view = selectedViewIndex_ >= 0 && selectedViewIndex_ < int(sheet_->views.size());
    QRectF box;
    if (view) {
        box = viewRectPx(sheet_->views[selectedViewIndex_]);
    } else {
        Vec2 anchor;
        if (selectedDimensionIndex_ >= 0 && selectedDimensionIndex_ < int(sheet_->dimensions.size()))
            anchor = sheet_->dimensions[selectedDimensionIndex_].textSheetMm;
        else if (selectedSymbolIndex_ >= 0 && selectedSymbolIndex_ < int(sheet_->symbols.size()))
            anchor = sheet_->symbols[selectedSymbolIndex_].elbowSheetMm;
        else {
            actionBar_->hide();
            return;
        }
        box = QRectF(paperMmToWidget(anchor), QSizeF(0, 0)).adjusted(-8 * pxPerMm_, -5 * pxPerMm_, 8 * pxPerMm_, 5 * pxPerMm_);
    }
    if (!box.intersects(rect())) {
        actionBar_->hide();
        return;
    }
    actionBar_->setItem(view, !view || sheet_->views.size() > 1);
    const int w = actionBar_->width(), h = actionBar_->height(), gap = ds::space::xs;
    int y = qFloor(box.top()) - h - gap;
    if (y < gap) y = qCeil(box.bottom()) + gap;
    const int x = std::clamp(qRound(box.center().x() - w / 2.0), gap, std::max(gap, width() - w - gap));
    actionBar_->move(x, std::clamp(y, gap, std::max(gap, navPanel_->y() - h - gap)));
    actionBar_->show();
}

void DraftingCanvas::drawStepCue(QPainter& painter) {
    if (mode_ == DraftingInteractiveMode::SelectAndMoveView || lastPrompt_.isEmpty()) return;
    const auto pal = ds::palette(themeMode_);
    const QString text = QStringLiteral("%1 · %2").arg(toolName(mode_), lastPrompt_);
    const QString key = QStringLiteral("Esc"), exit = QStringLiteral("退出");
    const QFont keyFont = ds::uiFont(ds::type::caption, QFont::DemiBold);
    const QFontMetricsF keys(keyFont);
    const QFontMetricsF pill(ds::uiFont(ds::type::caption + 0.5, QFont::DemiBold));
    const qreal exitWidth = keys.horizontalAdvance(key) + 10 + keys.horizontalAdvance(exit) + 3 * ds::space::xs;
    const qreal maxWidth = width() - exitWidth - 2 * ds::space::lg - ds::space::xs;
    const qreal pillWidth = pill.horizontalAdvance(pill.elidedText(text, Qt::ElideRight, maxWidth - 36)) + 36;
    const qreal x = (width() - pillWidth - ds::space::xs - exitWidth) / 2;
    const QRectF cue = ds::drawHudPill(painter, QPointF(x, ds::space::lg), Qt::AlignLeft | Qt::AlignTop,
                                       text, pal, ds::Tone::Accent, maxWidth);
    cueExitRect_ = QRectF(cue.right() + ds::space::xs, cue.top(), exitWidth, cue.height());
    ds::drawHudPanel(painter, cueExitRect_, pal);
    const QPointF keyPos = cueExitRect_.topLeft() + QPointF(ds::space::xs, (cue.height() - ds::size::keycapH) / 2);
    const qreal keyWidth = ds::drawKeycap(painter, keyPos, key, pal);
    painter.setFont(keyFont);
    painter.setPen(pal.hudText);
    painter.drawText(cueExitRect_.adjusted(keyWidth + 2 * ds::space::xs, 0, 0, 0), Qt::AlignLeft | Qt::AlignVCenter, exit);
}

void DraftingCanvas::resizeEvent(QResizeEvent* event) {
    QWidget::resizeEvent(event);
    refreshNavigation();
}

void DraftingCanvas::leaveEvent(QEvent* event) {
    updateViewHover(-1);
    hoverGeometry_.reset();
    if (!panningPaper_ && draggingViewIndex_ < 0 && !draggingDim_ && !draggingSym_) lastMousePos_.reset();
    update();
    QWidget::leaveEvent(event);
}

} // namespace ugnx::ui
