#include "ugnx/ui/drafting_canvas.h"

#include <QDialog>
#include <QDialogButtonBox>
#include <QFont>
#include <QFontMetricsF>
#include <QFormLayout>
#include <QLinearGradient>
#include <QLineEdit>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPlainTextEdit>
#include <QPolygonF>
#include <QStringList>
#include <QWheelEvent>

#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace ugnx::ui {

namespace {

constexpr double kPi = 3.14159265358979323846;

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

std::string formatScaleText(double scale) {
    if (std::abs(scale - 1.0) < 1e-3) return "1:1";
    if (scale > 1.0) return formatCleanTol(scale) + ":1";
    if (scale > 1e-6) return "1:" + formatCleanTol(1.0 / scale);
    return "1:1";
}

QString orientationDisplayNameZh(StandardViewOrientation orient) {
    switch (orient) {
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

std::vector<BrepBody> collectActiveModelBodies(const PartDocument* partDoc, const AssemblyDocument* assyDoc) {
    std::vector<BrepBody> out;
    if (assyDoc && !assyDoc->components().empty()) {
        for (const AssemblyComponent& comp : assyDoc->components()) {
            if (!comp.visible || !comp.part) {
                continue;
            }
            const RigidTransform xf = assyDoc->effectiveTransform(comp);
            for (const SceneBodyObject& sb : comp.part->activeBodies()) {
                if (!sb.isCurve && !sb.brep.isNull()) {
                    out.push_back(sb.brep.transformed(xf));
                }
            }
        }
        if (!out.empty()) {
            return out;
        }
    }
    if (partDoc) {
        for (const SceneBodyObject& sb : partDoc->activeBodies()) {
            if (!sb.isCurve && !sb.brep.isNull()) {
                out.push_back(sb.brep);
            }
        }
    }
    return out;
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

} // namespace

// ============================================================================
// DraftingCanvas Implementation
// ============================================================================

DraftingCanvas::DraftingCanvas(QWidget* parent)
    : QWidget(parent) {
    setMouseTracking(true);
    setFocusPolicy(Qt::StrongFocus);
    setMinimumSize(480, 320);
}

void DraftingCanvas::setSheet(DrawingSheet* sheet) {
    sheet_ = sheet;
    draggingViewIndex_ = -1;
    hoverGeometry_.reset();
    firstDimAnchor_.reset();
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
    update();
}

void DraftingCanvas::setInteractiveMode(DraftingInteractiveMode mode) {
    mode_ = mode;
    firstDimAnchor_.reset();

    if (mode_ == DraftingInteractiveMode::SelectAndMoveView) {
        setCursor(Qt::ArrowCursor);
    } else {
        setCursor(Qt::CrossCursor);
    }

    QString prompt;
    switch (mode_) {
    case DraftingInteractiveMode::SelectAndMoveView:
        prompt = QStringLiteral("视图选择与排版：拖拽视图移动位置（正交投影视图自动对齐主视图），双击标题栏可编辑图签");
        break;
    case DraftingInteractiveMode::PlaceBaseView:
        prompt = QStringLiteral("放置基本视图：在图纸空白处单击放置 %1").arg(orientationDisplayNameZh(pendingOrient_));
        break;
    case DraftingInteractiveMode::PlaceProjectedView:
        prompt = QStringLiteral("放置正交投影视图：移动鼠标至主视图下/右/上/斜角方向单击自动生成俯/左/仰/轴测图");
        break;
    case DraftingInteractiveMode::PlaceSectionViewAA:
        prompt = QStringLiteral("放置全剖视图 A-A：单击图纸位置生成带 45° 剖面线的精确剖视图");
        break;
    case DraftingInteractiveMode::PlaceDetailView:
        prompt = QStringLiteral("放置局部放大视图：在目标视图特征处单击（自动在旁生成 2:1 局部放大图）");
        break;
    case DraftingInteractiveMode::AddSmartDimension:
        prompt = QStringLiteral("智能尺寸标注：捕捉圆/圆弧一键标注直径，或捕捉直线边后单击放置水平/垂直/对齐尺寸");
        break;
    case DraftingInteractiveMode::AddDiameterDimension:
        prompt = QStringLiteral("直径尺寸标注 (Φ)：单击任意投影圆或圆弧生成真实模型直径标注");
        break;
    case DraftingInteractiveMode::AddRadiusDimension:
        prompt = QStringLiteral("半径尺寸标注 (R)：单击任意投影圆或圆弧生成真实模型半径标注");
        break;
    case DraftingInteractiveMode::AddGdtFrame:
        prompt = QStringLiteral("形位公差标注 (GD&T)：捕捉特征边单击放置国标形位公差框格");
        break;
    case DraftingInteractiveMode::AddSurfaceRoughness:
        prompt = QStringLiteral("表面粗糙度标注：捕捉加工表面轮廓边单击放置 Ra 1.6 粗糙度符号");
        break;
    case DraftingInteractiveMode::AddLeaderNote:
        prompt = QStringLiteral("引线注释标注：捕捉特征位置单击放置技术引线说明");
        break;
    case DraftingInteractiveMode::AddBalloon:
        prompt = QStringLiteral("零件序号球标：捕捉装配零件位置单击放置递增序号球标");
        break;
    }
    emit statusMessage(prompt);
    update();
}

void DraftingCanvas::setPendingBaseOrientation(StandardViewOrientation orient, double scale) {
    pendingOrient_ = orient;
    pendingScale_ = std::max(0.05, scale);
    update();
}

void DraftingCanvas::zoomToFitSheet() {
    const Vec2 paperMm = sheet_ ? sheet_->paperDimensionsMm() : Vec2{420.0, 297.0};
    const double wPx = std::max(320.0, static_cast<double>(width() > 64 ? width() : 1024));
    const double hPx = std::max(240.0, static_cast<double>(height() > 64 ? height() : 720));
    const double padPx = 56.0;

    const double scaleX = (wPx - padPx * 2.0) / std::max(1.0, paperMm.x);
    const double scaleY = (hPx - padPx * 2.0) / std::max(1.0, paperMm.y);
    pxPerMm_ = std::clamp(std::min(scaleX, scaleY), 0.35, 45.0);

    paperOriginPx_ = QPointF(
        (wPx - paperMm.x * pxPerMm_) * 0.5,
        (hPx - paperMm.y * pxPerMm_) * 0.5);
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
        const double pad = 8.0;
        const double x0 = v.sheetPositionMm.x + (v.localBounds2D.valid() ? v.localBounds2D.minPt.x : -18.0) - pad;
        const double x1 = v.sheetPositionMm.x + (v.localBounds2D.valid() ? v.localBounds2D.maxPt.x : 18.0) + pad;
        const double y0 = v.sheetPositionMm.y + (v.localBounds2D.valid() ? v.localBounds2D.minPt.y : -18.0) - pad;
        const double y1 = v.sheetPositionMm.y + (v.localBounds2D.valid() ? v.localBounds2D.maxPt.y : 18.0) + pad;
        if (paperMm.x >= x0 && paperMm.x <= x1 && paperMm.y >= y0 && paperMm.y <= y1) {
            return i;
        }
    }
    return -1;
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
        const double safeScale = std::max(1e-4, view.scale);

        for (const ProjectedLine2D& line : view.lines) {
            if (line.role == ProjectedLine2D::LayerRole::SectionHatch || line.polylinePaperMm.size() < 2) {
                continue;
            }

            if (line.isCircleOrArc && line.arcRadiusModelMm > 1e-5) {
                const Vec2 centerSheet = view.sheetPositionMm + line.arcCenterLocalMm;
                const double rPaper = line.arcRadiusModelMm * safeScale;
                const double dToRim = std::abs((paperMm - centerSheet).length() - rPaper);
                const double dToCenter = (paperMm - centerSheet).length();
                const double dist = std::min(dToRim, dToCenter);

                // Slightly prioritize circles over tessellated chord segments when equally close
                if (dist <= bestScore + 0.15) {
                    bestScore = std::min(bestScore, dist);
                    Vec2 radialDir = (paperMm - centerSheet);
                    if (radialDir.lengthSq() < 1e-6) {
                        radialDir = Vec2{std::cos(kPi / 4.0), std::sin(kPi / 4.0)};
                    } else {
                        radialDir = radialDir.normalized();
                    }
                    SnapLineHit hit;
                    hit.viewId = view.viewId;
                    hit.isArcOrCircle = true;
                    hit.centerSheetMm = centerSheet;
                    hit.p1SheetMm = centerSheet + radialDir * rPaper;
                    hit.p2SheetMm = centerSheet - radialDir * rPaper;
                    hit.trueModelLengthOrDia = 2.0 * line.arcRadiusModelMm;
                    bestHit = hit;
                }
                continue;
            }

            // Straight or polyline segments
            if (line.polylinePaperMm.size() == 2) {
                const Vec2 a = view.sheetPositionMm + line.polylinePaperMm[0];
                const Vec2 b = view.sheetPositionMm + line.polylinePaperMm[1];
                const double d = pointToSegmentDistance(paperMm, a, b);
                if (d < bestScore) {
                    bestScore = d;
                    SnapLineHit hit;
                    hit.viewId = view.viewId;
                    hit.isArcOrCircle = false;
                    hit.p1SheetMm = a;
                    hit.p2SheetMm = b;
                    hit.centerSheetMm = (a + b) * 0.5;
                    hit.trueModelLengthOrDia = (b - a).length() / safeScale;
                    bestHit = hit;
                }
            } else {
                for (std::size_t k = 0; k + 1 < line.polylinePaperMm.size(); ++k) {
                    const Vec2 a = view.sheetPositionMm + line.polylinePaperMm[k];
                    const Vec2 b = view.sheetPositionMm + line.polylinePaperMm[k + 1];
                    const double d = pointToSegmentDistance(paperMm, a, b);
                    if (d < bestScore) {
                        bestScore = d;
                        SnapLineHit hit;
                        hit.viewId = view.viewId;
                        hit.isArcOrCircle = false;
                        hit.p1SheetMm = a;
                        hit.p2SheetMm = b;
                        hit.centerSheetMm = (a + b) * 0.5;
                        hit.trueModelLengthOrDia = (b - a).length() / safeScale;
                        bestHit = hit;
                    }
                }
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
        QFont f(QStringLiteral("Microsoft YaHei UI"));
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
        painter.setPen(QPen(QColor(110, 118, 128), 1.0));
        painter.drawRect(targetPaperRectPx);
    }

    // 2. Authentic GB/T 14689 Sheet Border (25 mm left binding margin, 10/5 mm outer margins + zone grid)
    const double marginLeft = 25.0;
    const double marginOuter = (W > 450.0) ? 10.0 : 5.0;
    const double innerX0 = marginLeft;
    const double innerY0 = marginOuter;
    const double innerW = W - marginLeft - marginOuter;
    const double innerH = H - 2.0 * marginOuter;

    // Outer zone reference frame
    painter.setPen(makePenMm(QColor(70, 78, 88), 0.18));
    painter.drawRect(toRect(marginOuter * 0.45, marginOuter * 0.45, W - marginOuter * 0.9, H - marginOuter * 0.9));

    // Thick inner drawing frame (0.60 mm)
    painter.setPen(makePenMm(QColor(10, 12, 16), 0.60));
    painter.drawRect(toRect(innerX0, innerY0, innerW, innerH));

    // Centering marks on 4 sides (GB/T 14689)
    painter.setPen(makePenMm(QColor(10, 12, 16), 0.45));
    const double midX = innerX0 + innerW * 0.5;
    const double midY = innerY0 + innerH * 0.5;
    painter.drawLine(toPt(midX, H - marginOuter * 0.45), toPt(midX, H - marginOuter - 3.5));
    painter.drawLine(toPt(midX, marginOuter * 0.45), toPt(midX, marginOuter + 3.5));
    painter.drawLine(toPt(marginLeft - 4.0, midY), toPt(marginLeft + 3.5, midY));
    painter.drawLine(toPt(W - marginOuter * 0.45, midY), toPt(W - marginOuter - 3.5, midY));

    // Zone grid letters (A..F) & numbers (1..8)
    painter.setPen(makePenMm(QColor(55, 62, 70), 0.18));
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
    painter.setPen(makePenMm(QColor(10, 12, 16), 0.50));
    painter.drawRect(toRect(tbX, tbY, tbW, tbH));

    const double leftSplit = tbX + tbW * 0.46;
    painter.setPen(makePenMm(QColor(25, 30, 36), 0.25));
    painter.drawLine(toPt(leftSplit, tbY), toPt(leftSplit, tbY + tbH));

    // Left signature & spec grid (8 rows x 7 mm)
    for (int i = 1; i < 8; ++i) {
        painter.drawLine(toPt(tbX, tbY + i * 7.0), toPt(leftSplit, tbY + i * 7.0));
    }
    const double sigColRole = tbX + (leftSplit - tbX) * 0.22;
    const double sigColName = tbX + (leftSplit - tbX) * 0.56;
    painter.drawLine(toPt(sigColRole, tbY), toPt(sigColRole, tbY + 28.0));
    painter.drawLine(toPt(sigColName, tbY), toPt(sigColName, tbY + 28.0));

    // Right cells: [0..16]=DrawingNo, [16..34]=Title, [34..45]=Mat/Mass/Scale/FirstAngle, [45..56]=Company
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

    painter.setPen(QColor(18, 22, 28));
    painter.setFont(makeFontMm(2.5, false));
    painter.drawText(toRect(tbX, tbY + 21.0, sigColRole - tbX, 7.0), Qt::AlignCenter, QStringLiteral("设计"));
    painter.drawText(toRect(sigColRole, tbY + 21.0, sigColName - sigColRole, 7.0), Qt::AlignCenter, QString::fromUtf8(sheet_->titleBlock.designer.c_str()));
    painter.drawText(toRect(sigColName, tbY + 21.0, leftSplit - sigColName, 7.0), Qt::AlignCenter, QString::fromUtf8(sheet_->titleBlock.dateText.c_str()));

    painter.drawText(toRect(tbX, tbY + 14.0, sigColRole - tbX, 7.0), Qt::AlignCenter, QStringLiteral("审核"));
    painter.drawText(toRect(sigColRole, tbY + 14.0, sigColName - sigColRole, 7.0), Qt::AlignCenter, QString::fromUtf8(sheet_->titleBlock.checker.c_str()));
    painter.drawText(toRect(sigColName, tbY + 14.0, leftSplit - sigColName, 7.0), Qt::AlignCenter, QString::fromUtf8(sheet_->titleBlock.dateText.c_str()));

    painter.drawText(toRect(tbX, tbY + 7.0, sigColRole - tbX, 7.0), Qt::AlignCenter, QStringLiteral("工艺"));
    painter.drawText(toRect(tbX, tbY, sigColRole - tbX, 7.0), Qt::AlignCenter, QStringLiteral("批准"));

    painter.drawText(toRect(tbX + 2.0, tbY + 49.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("制图标准: GB/T 14689-2008"));
    painter.drawText(toRect(tbX + 2.0, tbY + 42.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("尺寸单位: mm (毫米)"));
    painter.drawText(toRect(tbX + 2.0, tbY + 35.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("阶段标记: S (样机生产)"));
    painter.drawText(toRect(tbX + 2.0, tbY + 28.0, leftSplit - tbX - 4.0, 7.0), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("共 1 张    第 1 张"));

    painter.setPen(QColor(80, 90, 102));
    painter.setFont(makeFontMm(2.0, false));
    painter.drawText(toRect(leftSplit + 1.2, tbY + 41.0, mc1 - leftSplit - 2.0, 3.6), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("材料"));
    painter.drawText(toRect(mc1 + 1.2, tbY + 41.0, mc2 - mc1 - 2.0, 3.6), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("质量"));
    painter.drawText(toRect(mc2 + 1.2, tbY + 41.0, mc3 - mc2 - 2.0, 3.6), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("比例"));
    painter.drawText(toRect(leftSplit + 1.5, tbY + 30.0, rightW - 3.0, 3.6), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("图样名称"));
    painter.drawText(toRect(leftSplit + 1.5, tbY + 12.0, rightW - 3.0, 3.6), Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("图样代号"));

    painter.setPen(QColor(10, 14, 18));
    painter.setFont(makeFontMm(2.8, true));
    painter.drawText(toRect(leftSplit + 1.0, tbY + 34.2, mc1 - leftSplit - 2.0, 6.8), Qt::AlignCenter, QString::fromUtf8(sheet_->titleBlock.materialText.c_str()));
    painter.drawText(toRect(mc1 + 1.0, tbY + 34.2, mc2 - mc1 - 2.0, 6.8), Qt::AlignCenter, QString::fromUtf8(sheet_->titleBlock.massText.c_str()));
    painter.drawText(toRect(mc2 + 1.0, tbY + 34.2, mc3 - mc2 - 2.0, 6.8), Qt::AlignCenter, QString::fromUtf8(sheet_->titleBlock.scaleText.c_str()));

    // First-Angle (GB/ISO) Cone Trapezoid + Twin Concentric Circles Symbol
    {
        const double symMidY = tbY + 39.5;
        const bool thirdAngle = (sheet_->standard == DrawingStandard::ASME);
        const double circCx = thirdAngle ? (mc3 + 5.2) : (mc3 + 13.8);
        const double trapXNear = thirdAngle ? (mc3 + 10.0) : (mc3 + 2.2);
        const double trapXFar = thirdAngle ? (mc3 + 16.5) : (mc3 + 8.8);

        painter.setPen(makePenMm(QColor(12, 16, 20), 0.28));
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

    painter.setPen(QColor(10, 14, 18));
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
        painter.setPen(makePenMm(QColor(10, 12, 16), 0.40));
        painter.drawRect(toRect(tbX, tbY + tbH, tbW, totalBomH));

        const std::array<double, 7> colFracs = {0.08, 0.23, 0.25, 0.08, 0.16, 0.10, 0.10};
        const std::array<const char*, 7> colTitles = {"序号", "代号", "名称", "数量", "材料", "单重(kg)", "总重(kg)"};
        std::array<double, 8> colX{};
        colX[0] = tbX;

        painter.setPen(makePenMm(QColor(25, 30, 36), 0.22));
        for (std::size_t c = 0; c < 7; ++c) {
            colX[c + 1] = colX[c] + tbW * colFracs[c];
            if (c < 6) {
                painter.drawLine(toPt(colX[c + 1], tbY + tbH), toPt(colX[c + 1], bomTopY));
            }
        }

        const double hdrBottom = bomTopY - hdrH;
        painter.fillRect(toRect(tbX + 0.2, hdrBottom, tbW - 0.4, hdrH - 0.2), QColor(242, 245, 249));
        painter.drawLine(toPt(tbX, hdrBottom), toPt(tbX + tbW, hdrBottom));

        painter.setPen(QColor(12, 16, 22));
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
            painter.drawText(toRect(colX[5], ry, colX[6] - colX[5], rowH), Qt::AlignCenter, QString::number(row.unitMassKg, 'f', 2));
            painter.drawText(toRect(colX[6], ry, colX[7] - colX[6], rowH), Qt::AlignCenter, QString::number(row.totalMassKg, 'f', 2));
        }
    }

    // 5. Technical Requirements above BOM (or left of Title Block if tall)
    if (!sheet_->titleBlock.technicalRequirements.empty()) {
        const double lineStep = 5.4;
        const double blockH = (static_cast<double>(sheet_->titleBlock.technicalRequirements.size()) + 1.5) * lineStep;
        const bool fitsAboveBom = (bomTopY + blockH + 8.0 < innerY0 + innerH * 0.62);
        const double reqX = fitsAboveBom ? (tbX + 3.0) : (innerX0 + 10.0);
        const double reqBottomY = fitsAboveBom ? (bomTopY + 5.0) : (innerY0 + 6.0);
        const double headerY = reqBottomY + static_cast<double>(sheet_->titleBlock.technicalRequirements.size()) * lineStep;

        painter.setPen(QColor(12, 16, 22));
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
    auto drawIsoArrowhead = [&](const Vec2& tipMm, const Vec2& intoShaftDirMm, const QColor& col = QColor(10, 14, 18)) {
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

        // Subtle interactive view frame when hovered or dragged on screen
        if (!forExport && (static_cast<int>(vIdx) == draggingViewIndex_ ||
                           (mode_ == DraftingInteractiveMode::SelectAndMoveView &&
                            hitTestView(currentCursorPaperMm_) == static_cast<int>(vIdx)))) {
            const double pad = 5.0;
            const double bx = view.sheetPositionMm.x + view.localBounds2D.minPt.x - pad;
            const double by = view.sheetPositionMm.y + view.localBounds2D.minPt.y - pad;
            const double bw = view.localBounds2D.size().x + 2.0 * pad;
            const double bh = view.localBounds2D.size().y + 2.0 * pad;
            QPen boxPen(QColor(0, 100, 135, 160), 1.2, Qt::DashLine);
            painter.setPen(boxPen);
            painter.setBrush(Qt::NoBrush);
            painter.drawRect(toRect(bx, by, bw, bh));
        }

        for (ProjectedLine2D::LayerRole role : kLayerOrder) {
            QPen pen;
            switch (role) {
            case ProjectedLine2D::LayerRole::SectionHatch:
                pen = makePenMm(QColor(42, 48, 56), 0.18, Qt::SolidLine);
                break;
            case ProjectedLine2D::LayerRole::HiddenDashed:
                pen = makePenMm(forExport ? QColor(30, 35, 40) : QColor(45, 92, 112), 0.25, Qt::CustomDashLine);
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
                pen = makePenMm(QColor(28, 32, 38), 0.25, Qt::SolidLine);
                break;
            case ProjectedLine2D::LayerRole::VisibleOuter:
                pen = makePenMm(QColor(8, 10, 12), 0.50, Qt::SolidLine);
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
        painter.setPen(QColor(22, 28, 36));
        painter.setFont(makeFontMm(2.5, false));
        for (const auto& [localPos, noteStr] : view.viewNotes) {
            const double nx = view.sheetPositionMm.x + localPos.x;
            const double ny = view.sheetPositionMm.y + localPos.y;
            painter.drawText(
                toRect(nx - 28.0, ny + 0.8, 56.0, 4.5),
                Qt::AlignCenter,
                QString::fromUtf8(noteStr.c_str()));
        }

        // View title / section / detail / scale label
        {
            std::string caption;
            if (view.orientation == StandardViewOrientation::SectionAA) {
                caption = view.sectionLabel + "-" + view.sectionLabel + " (" + formatScaleText(view.scale) + ")";
            } else if (view.orientation == StandardViewOrientation::DetailMagnified) {
                caption = "局部视图 " + view.detailLabel + " (" + formatScaleText(view.scale) + ")";
            } else if (view.orientation == StandardViewOrientation::SheetMetalFlatPattern ||
                       std::abs(view.scale - 1.0) > 1e-3 || !forExport) {
                caption = view.name + " (" + formatScaleText(view.scale) + ")";
            }

            if (!caption.empty()) {
                const double labelY = view.sheetPositionMm.y + view.localBounds2D.minPt.y - 8.0;
                painter.setPen(forExport ? QColor(12, 16, 20) : QColor(45, 58, 72));
                painter.setFont(makeFontMm(
                    (view.orientation == StandardViewOrientation::SectionAA ||
                     view.orientation == StandardViewOrientation::DetailMagnified)
                        ? 3.3
                        : 2.6,
                    view.orientation == StandardViewOrientation::SectionAA ||
                        view.orientation == StandardViewOrientation::DetailMagnified));
                painter.drawText(
                    toRect(view.sheetPositionMm.x - 36.0, labelY, 72.0, 5.2),
                    Qt::AlignCenter,
                    QString::fromUtf8(caption.c_str()));
            }
        }

        // Draw parent-view indicators for Section A-A cutting line & Detail B capture circle
        if (view.parentViewId != kNullTag) {
            for (const DraftingView& pv : sheet_->views) {
                if (pv.viewId != view.parentViewId) {
                    continue;
                }
                if (view.orientation == StandardViewOrientation::DetailMagnified) {
                    const Vec2 capCenter = pv.sheetPositionMm + view.detailCenterInParentMm;
                    const double capR = view.detailCaptureRadiusMm;
                    painter.setPen(makePenMm(QColor(0, 100, 135), 0.22, Qt::DashLine));
                    painter.drawEllipse(toPt(capCenter.x, capCenter.y), capR * sx, capR * sy);
                    painter.setFont(makeFontMm(3.0, true));
                    painter.setPen(QColor(0, 88, 120));
                    painter.drawText(
                        toRect(capCenter.x + capR * 0.7, capCenter.y + capR * 0.7, 8.0, 5.0),
                        Qt::AlignCenter,
                        QString::fromUtf8(view.detailLabel.c_str()));
                } else if (view.orientation == StandardViewOrientation::SectionAA) {
                    const double halfSpan = std::max(18.0, pv.localBounds2D.size().x * 0.58);
                    const double yCut = pv.sheetPositionMm.y;
                    const double xL = pv.sheetPositionMm.x - halfSpan;
                    const double xR = pv.sheetPositionMm.x + halfSpan;

                    painter.setPen(makePenMm(QColor(184, 29, 36), 0.18, Qt::DashDotLine));
                    painter.drawLine(toPt(xL, yCut), toPt(xR, yCut));
                    // Thick GB section end ticks + projection direction arrows
                    painter.setPen(makePenMm(QColor(10, 12, 16), 0.65));
                    painter.drawLine(toPt(xL - 2.0, yCut), toPt(xL + 5.0, yCut));
                    painter.drawLine(toPt(xR - 5.0, yCut), toPt(xR + 2.0, yCut));
                    painter.setPen(makePenMm(QColor(10, 12, 16), 0.25));
                    painter.drawLine(toPt(xL, yCut - 6.0), toPt(xL, yCut));
                    painter.drawLine(toPt(xR, yCut - 6.0), toPt(xR, yCut));
                    drawIsoArrowhead(Vec2{xL, yCut}, Vec2{0.0, -1.0});
                    drawIsoArrowhead(Vec2{xR, yCut}, Vec2{0.0, -1.0});
                    painter.setFont(makeFontMm(3.2, true));
                    painter.drawText(toRect(xL - 5.5, yCut - 7.5, 6.0, 5.0), Qt::AlignCenter, QString::fromUtf8(view.sectionLabel.c_str()));
                    painter.drawText(toRect(xR + 0.5, yCut - 7.5, 6.0, 5.0), Qt::AlignCenter, QString::fromUtf8(view.sectionLabel.c_str()));
                }
                break;
            }
        }
    }

    // 7. Render All 2D Engineering Dimensions (with stacked upper/lower tolerances!)
    for (const DraftingDimension2D& dim : sheet_->dimensions) {
        const QColor dimCol = forExport ? QColor(10, 14, 18) : QColor(0, 74, 108);
        painter.setPen(makePenMm(dimCol, 0.25));

        std::string baseTxt = dim.overrideText;
        if (baseTxt.empty()) {
            baseTxt = dim.prefix + formatDimNumber(dim.modelValue);
            if (!dim.fitCode.empty()) {
                baseTxt += " " + dim.fitCode;
            }
        }
        const QString qBaseTxt = QString::fromUtf8(baseTxt.c_str());

        if (dim.kind == Dimension2DKind::Diameter || dim.kind == Dimension2DKind::Radius ||
            dim.kind == Dimension2DKind::HoleThreadCallout || dim.kind == Dimension2DKind::ChamferC) {
            painter.drawLine(toPt(dim.p1SheetMm.x, dim.p1SheetMm.y), toPt(dim.textSheetMm.x, dim.textSheetMm.y));
            const double shelfSign = (dim.textSheetMm.x >= dim.p1SheetMm.x) ? 1.0 : -1.0;
            const double shelfLen = 15.0 + (dim.upperTol.empty() && dim.lowerTol.empty() ? 0.0 : 8.0);
            painter.drawLine(
                toPt(dim.textSheetMm.x, dim.textSheetMm.y),
                toPt(dim.textSheetMm.x + shelfSign * shelfLen, dim.textSheetMm.y));
            drawIsoArrowhead(dim.p1SheetMm, (dim.textSheetMm - dim.p1SheetMm).normalized(), dimCol);

            painter.setPen(dimCol);
            painter.setFont(makeFontMm(3.2, false));
            const double textX = (shelfSign > 0.0) ? (dim.textSheetMm.x + 1.2) : (dim.textSheetMm.x - shelfLen + 1.0);
            painter.drawText(toRect(textX, dim.textSheetMm.y + 0.5, 16.0, 4.6), Qt::AlignLeft | Qt::AlignVCenter, qBaseTxt);

            if (!dim.upperTol.empty() || !dim.lowerTol.empty()) {
                painter.setFont(makeFontMm(2.0, false));
                painter.drawText(toRect(textX + 11.5, dim.textSheetMm.y + 2.6, 12.0, 2.4), Qt::AlignLeft | Qt::AlignVCenter, QString::fromUtf8(dim.upperTol.c_str()));
                painter.drawText(toRect(textX + 11.5, dim.textSheetMm.y + 0.3, 12.0, 2.4), Qt::AlignLeft | Qt::AlignVCenter, QString::fromUtf8(dim.lowerTol.c_str()));
            }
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
                // External arrows for narrow dimensions
                const Vec2 u = dSpan.normalized();
                painter.drawLine(toPt(d1.x - u.x * 5.0, d1.y - u.y * 5.0), toPt(d1.x, d1.y));
                painter.drawLine(toPt(d2.x, d2.y), toPt(d2.x + u.x * 5.0, d2.y + u.y * 5.0));
                drawIsoArrowhead(d1, Vec2{-u.x, -u.y}, dimCol);
                drawIsoArrowhead(d2, u, dimCol);
            }

            // Dimension text + superscript/subscript upper/lower tolerances
            const Vec2 midMm = (d1 + d2) * 0.5 + perp * 2.5;
            const QPointF midPx = toPt(midMm.x, midMm.y);
            double deg = std::atan2(axis.y, axis.x) * (180.0 / kPi);
            if (deg > 90.0) deg -= 180.0;
            if (deg <= -90.0) deg += 180.0;

            painter.save();
            painter.translate(midPx);
            painter.rotate(-deg); // Screen Y is inverted relative to paper Y
            painter.setPen(dimCol);
            const QFont mainFont = makeFontMm(3.2, false);
            painter.setFont(mainFont);
            const QFontMetricsF fmMain(mainFont);
            const double mainW = fmMain.horizontalAdvance(qBaseTxt);

            const bool hasTol = !dim.upperTol.empty() || !dim.lowerTol.empty();
            const double groupOffsetX = hasTol ? (-mainW * 0.5 - 3.0 * scalePxPerMm) : (-mainW * 0.5);
            painter.drawText(QPointF(groupOffsetX, fmMain.ascent() * 0.35), qBaseTxt);

            if (hasTol) {
                const QFont tolFont = makeFontMm(2.0, false);
                painter.setFont(tolFont);
                const double tolX = groupOffsetX + mainW + 1.2 * scalePxPerMm;
                painter.drawText(QPointF(tolX, -0.3 * scalePxPerMm), QString::fromUtf8(dim.upperTol.c_str()));
                painter.drawText(QPointF(tolX, 2.2 * scalePxPerMm), QString::fromUtf8(dim.lowerTol.c_str()));
            }
            painter.restore();
        }
    }

    // 8. Render All Drafting Symbols (GD&T FCF, 60-deg Roughness, Datum Triangle, Balloons)
    for (const DraftingSymbol2D& sym : sheet_->symbols) {
        const QColor symCol = forExport ? QColor(10, 14, 18) : QColor(16, 24, 34);
        painter.setPen(makePenMm(symCol, 0.25));

        switch (sym.kind) {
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
                QString::number(sym.balloonNumber));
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
            painter.setFont(makeFontMm(2.9, false));
            for (std::size_t bIdx = 0; bIdx < boxes.size(); ++bIdx) {
                const double boxW = (bIdx == 1) ? 15.0 : 6.8;
                painter.fillRect(toRect(curX, boxBottomY, boxW, kBoxH), QColor(255, 255, 255));
                painter.setPen(makePenMm(symCol, 0.28));
                painter.drawRect(toRect(curX, boxBottomY, boxW, kBoxH));
                painter.setPen(symCol);
                painter.drawText(
                    toRect(curX, boxBottomY, boxW, kBoxH),
                    Qt::AlignCenter,
                    QString::fromUtf8(boxes[bIdx].c_str()));
                curX += boxW;
            }
            break;
        }

        case DraftingSymbolKind::SurfaceRoughness: {
            // GB/T 131 60-degree surface roughness check-mark with material-removal bar + Ra 1.6
            const Vec2 tip = sym.attachSheetMm;
            constexpr double kShortH = 3.6;
            constexpr double kLongH = 7.4;
            constexpr double kTan30 = 0.57735026919;

            QPolygonF check;
            check << toPt(tip.x - kShortH * kTan30, tip.y + kShortH)
                  << toPt(tip.x, tip.y)
                  << toPt(tip.x + kLongH * kTan30, tip.y + kLongH)
                  << toPt(tip.x + kLongH * kTan30 + 9.5, tip.y + kLongH);
            painter.drawPolyline(check);
            // Closed top bar on 60-deg triangle indicating material removal by machining
            painter.drawLine(
                toPt(tip.x - kShortH * kTan30, tip.y + kShortH),
                toPt(tip.x + kShortH * kTan30, tip.y + kShortH));

            painter.setPen(symCol);
            painter.setFont(makeFontMm(2.7, false));
            painter.drawText(
                toRect(tip.x + kShortH * kTan30 + 0.6, tip.y + kLongH + 0.3, 15.0, 4.0),
                Qt::AlignLeft | Qt::AlignVCenter,
                QString::fromUtf8(sym.text.empty() ? "Ra 1.6" : sym.text.c_str()));
            break;
        }

        case DraftingSymbolKind::DatumTriangle: {
            const Vec2 base = sym.attachSheetMm;
            QPolygonF datumTri;
            datumTri << toPt(base.x - 2.3, base.y)
                     << toPt(base.x + 2.3, base.y)
                     << toPt(base.x, base.y + 3.8);
            painter.save();
            painter.setBrush(symCol);
            painter.drawPolygon(datumTri);
            painter.restore();

            painter.drawLine(toPt(base.x, base.y + 3.8), toPt(base.x, base.y + 8.2));
            painter.fillRect(toRect(base.x - 3.3, base.y + 8.2, 6.6, 6.6), QColor(255, 255, 255));
            painter.drawRect(toRect(base.x - 3.3, base.y + 8.2, 6.6, 6.6));
            painter.setFont(makeFontMm(3.2, true));
            painter.drawText(
                toRect(base.x - 3.3, base.y + 8.2, 6.6, 6.6),
                Qt::AlignCenter,
                QString::fromUtf8(sym.text.empty() ? "A" : sym.text.c_str()));
            break;
        }

        case DraftingSymbolKind::WeldSymbol:
        case DraftingSymbolKind::LeaderNote: {
            painter.drawLine(toPt(sym.attachSheetMm.x, sym.attachSheetMm.y), toPt(sym.elbowSheetMm.x, sym.elbowSheetMm.y));
            const double shelfSign = (sym.elbowSheetMm.x >= sym.attachSheetMm.x) ? 1.0 : -1.0;
            painter.drawLine(
                toPt(sym.elbowSheetMm.x, sym.elbowSheetMm.y),
                toPt(sym.elbowSheetMm.x + shelfSign * 18.0, sym.elbowSheetMm.y));
            drawIsoArrowhead(sym.attachSheetMm, (sym.elbowSheetMm - sym.attachSheetMm).normalized(), symCol);

            if (sym.kind == DraftingSymbolKind::WeldSymbol) {
                const double wx = sym.elbowSheetMm.x + shelfSign * 4.5;
                QPolygonF weldTri;
                weldTri << toPt(wx, sym.elbowSheetMm.y)
                        << toPt(wx, sym.elbowSheetMm.y + 3.5)
                        << toPt(wx + 3.5, sym.elbowSheetMm.y);
                painter.drawPolygon(weldTri);
            }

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

    // 1. Dark Studio Desk Backdrop
    QLinearGradient deskGrad(0.0, 0.0, 0.0, static_cast<double>(height()));
    if (themeMode_ == ThemeMode::HorizonDark) {
        deskGrad.setColorAt(0.0, QColor(28, 32, 38));
        deskGrad.setColorAt(1.0, QColor(19, 22, 27));
    } else {
        deskGrad.setColorAt(0.0, QColor(74, 82, 92));
        deskGrad.setColorAt(1.0, QColor(56, 63, 72));
    }
    painter.fillRect(rect(), deskGrad);

    if (!sheet_) {
        painter.setPen(QColor(210, 218, 226));
        painter.drawText(rect(), Qt::AlignCenter, QStringLiteral("尚未加载工程图纸页 (点击「新建图纸」或「标准三视图」开始制图)"));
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
        QPen guidePen(QColor(232, 116, 0, 190), 1.3, Qt::DashDotLine);
        painter.setPen(guidePen);
        for (const DraftingView& other : sheet_->views) {
            if (other.viewId == dragged.viewId) continue;
            if (other.viewId == dragged.parentViewId || other.parentViewId == dragged.viewId) {
                if (std::abs(other.sheetPositionMm.x - dragged.sheetPositionMm.x) < 0.25) {
                    painter.drawLine(paperMmToWidget(other.sheetPositionMm), paperMmToWidget(dragged.sheetPositionMm));
                }
                if (std::abs(other.sheetPositionMm.y - dragged.sheetPositionMm.y) < 0.25) {
                    painter.drawLine(paperMmToWidget(other.sheetPositionMm), paperMmToWidget(dragged.sheetPositionMm));
                }
            }
        }
    }

    // 5. Interactive Placement Preview Box (Base / Projected / Section / Detail)
    if (mode_ == DraftingInteractiveMode::PlaceBaseView ||
        mode_ == DraftingInteractiveMode::PlaceProjectedView ||
        mode_ == DraftingInteractiveMode::PlaceSectionViewAA ||
        mode_ == DraftingInteractiveMode::PlaceDetailView) {
        const QPointF curPx = paperMmToWidget(currentCursorPaperMm_);
        const double previewW = 54.0 * pxPerMm_;
        const double previewH = 38.0 * pxPerMm_;
        const QRectF ghostRect(curPx.x() - previewW * 0.5, curPx.y() - previewH * 0.5, previewW, previewH);

        painter.setPen(QPen(QColor(0, 120, 165, 220), 1.6, Qt::DashLine));
        painter.setBrush(QColor(0, 120, 165, 22));
        if (mode_ == DraftingInteractiveMode::PlaceDetailView) {
            const double rPx = 18.0 * pxPerMm_;
            painter.drawEllipse(curPx, rPx, rPx);
        } else {
            painter.drawRect(ghostRect);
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
        QFont badgeFont(QStringLiteral("Microsoft YaHei UI"), 9, QFont::DemiBold);
        painter.setFont(badgeFont);
        const QRectF badgeRect(badgeOrigin.x(), badgeOrigin.y(), 98.0, 22.0);
        painter.setPen(QPen(QColor(232, 116, 0), 1.0));
        painter.setBrush(QColor(24, 28, 34, 225));
        painter.drawRoundedRect(badgeRect, 4.0, 4.0);
        painter.setPen(QColor(255, 200, 140));
        painter.drawText(badgeRect, Qt::AlignCenter, snapBadge);
    }

    if (firstDimAnchor_.has_value()) {
        const QPointF p1Px = paperMmToWidget(firstDimAnchor_->p1SheetMm);
        const QPointF p2Px = paperMmToWidget(firstDimAnchor_->p2SheetMm);
        const QPointF curPx = paperMmToWidget(currentCursorPaperMm_);
        painter.setPen(QPen(QColor(0, 120, 165, 210), 1.5, Qt::DashLine));
        painter.drawLine(p1Px, curPx);
        painter.drawLine(p2Px, curPx);
    }

    // 7. Bottom-left HUD Status Bar Pill
    {
        const QString hud = QStringLiteral("GB/T 14689  %1×%2 mm   |   缩放: %3%   |   图纸坐标 X: %4  Y: %5 mm")
                                .arg(static_cast<int>(paperMm.x))
                                .arg(static_cast<int>(paperMm.y))
                                .arg(static_cast<int>(std::round((pxPerMm_ / 3.78) * 100.0)))
                                .arg(currentCursorPaperMm_.x, 0, 'f', 1)
                                .arg(currentCursorPaperMm_.y, 0, 'f', 1);
        const QRectF hudRect(12.0, static_cast<double>(height()) - 32.0, 460.0, 22.0);
        painter.setPen(QPen(QColor(255, 255, 255, 40), 1.0));
        painter.setBrush(QColor(18, 22, 28, 195));
        painter.drawRoundedRect(hudRect, 4.0, 4.0);
        painter.setPen(QColor(225, 232, 240));
        painter.setFont(QFont(QStringLiteral("Microsoft YaHei UI"), 8));
        painter.drawText(hudRect.adjusted(10.0, 0.0, -8.0, 0.0), Qt::AlignVCenter | Qt::AlignLeft, hud);
    }
}

void DraftingCanvas::mousePressEvent(QMouseEvent* event) {
    lastMousePos_ = event->position().toPoint();
    currentCursorPaperMm_ = widgetToPaperMm(event->position());

    // Middle-button (or Right-button when no active anchor) pans paper
    if (event->button() == Qt::MiddleButton ||
        (event->button() == Qt::RightButton && !firstDimAnchor_.has_value())) {
        if (event->button() == Qt::RightButton && mode_ != DraftingInteractiveMode::SelectAndMoveView) {
            setInteractiveMode(DraftingInteractiveMode::SelectAndMoveView);
            return;
        }
        panningPaper_ = true;
        setCursor(Qt::ClosedHandCursor);
        return;
    }

    if (event->button() == Qt::RightButton && firstDimAnchor_.has_value()) {
        firstDimAnchor_.reset();
        update();
        return;
    }

    if (event->button() != Qt::LeftButton || !sheet_) {
        return;
    }

    const Vec2 clickMm = currentCursorPaperMm_;
    const double snapTolMm = std::clamp(10.0 / std::max(0.4, pxPerMm_), 2.5, 8.0);
    const auto snapped = snapViewGeometry(clickMm, snapTolMm);

    switch (mode_) {
    case DraftingInteractiveMode::SelectAndMoveView: {
        const int hitIdx = hitTestView(clickMm);
        if (hitIdx >= 0) {
            draggingViewIndex_ = hitIdx;
            dragViewOffsetMm_ = sheet_->views[static_cast<std::size_t>(hitIdx)].sheetPositionMm - clickMm;
            setCursor(Qt::SizeAllCursor);
        }
        break;
    }

    case DraftingInteractiveMode::PlaceBaseView: {
        const std::vector<BrepBody> bodies = collectActiveModelBodies(partDoc_, assyDoc_);
        DraftingView view;
        view.viewId = nextAvailableViewId(*sheet_);
        view.orientation = pendingOrient_;
        view.name = orientationDisplayNameZh(pendingOrient_).toUtf8().toStdString();
        view.sheetPositionMm = clickMm;
        view.scale = pendingScale_;

        bool populatedFlat = false;
        if (pendingOrient_ == StandardViewOrientation::SheetMetalFlatPattern && partDoc_) {
            for (const FeatureRecord& f : partDoc_->features()) {
                if (!f.suppressed && f.ownedSheetMetal) {
                    const auto fp = SheetMetalOps::generateFlatPattern(*f.ownedSheetMetal);
                    if (fp.ok()) {
                        DraftingEngine::populateFlatPatternView(view, *fp.value);
                        populatedFlat = true;
                        break;
                    }
                }
            }
        }
        if (!populatedFlat) {
            DraftingEngine::computeViewProjection(view, bodies, nullptr);
        }

        sheet_->views.push_back(std::move(view));
        emit sheetModified();
        emit statusMessage(QStringLiteral("已放置基本视图：%1").arg(orientationDisplayNameZh(pendingOrient_)));
        setInteractiveMode(DraftingInteractiveMode::SelectAndMoveView);
        break;
    }

    case DraftingInteractiveMode::PlaceProjectedView: {
        if (sheet_->views.empty()) {
            emit statusMessage(QStringLiteral("请先放置一个主视图后再创建正交投影视图"));
            break;
        }
        const DraftingView& baseView = sheet_->views.front();
        const Vec2 delta = clickMm - baseView.sheetPositionMm;

        DraftingView projView;
        projView.viewId = nextAvailableViewId(*sheet_);
        projView.parentViewId = baseView.viewId;
        projView.scale = baseView.scale;
        projView.sheetPositionMm = clickMm;

        // Determine GB First-Angle orientation & lock orthogonal alignment
        if (std::abs(delta.x) > 35.0 && std::abs(delta.y) > 35.0 &&
            std::abs(std::abs(delta.x) - std::abs(delta.y)) < 0.45 * std::max(std::abs(delta.x), std::abs(delta.y))) {
            projView.orientation = StandardViewOrientation::Isometric;
            projView.parentViewId = kNullTag;
            projView.showHiddenLines = false;
            projView.showAutoCenterlines = false;
        } else if (std::abs(delta.y) >= std::abs(delta.x)) {
            projView.orientation = (delta.y < 0.0) ? StandardViewOrientation::Top : StandardViewOrientation::Bottom;
            projView.sheetPositionMm.x = baseView.sheetPositionMm.x;
        } else {
            projView.orientation = (delta.x > 0.0) ? StandardViewOrientation::Left : StandardViewOrientation::Right;
            projView.sheetPositionMm.y = baseView.sheetPositionMm.y;
        }
        projView.name = orientationDisplayNameZh(projView.orientation).toUtf8().toStdString();

        const std::vector<BrepBody> bodies = collectActiveModelBodies(partDoc_, assyDoc_);
        DraftingEngine::computeViewProjection(projView, bodies, &baseView);
        sheet_->views.push_back(std::move(projView));
        emit sheetModified();
        setInteractiveMode(DraftingInteractiveMode::SelectAndMoveView);
        break;
    }

    case DraftingInteractiveMode::PlaceSectionViewAA: {
        const std::vector<BrepBody> bodies = collectActiveModelBodies(partDoc_, assyDoc_);
        BoundingBox3D bbox;
        for (const BrepBody& b : bodies) {
            if (!b.isNull()) bbox.expand(b.boundingBox());
        }

        DraftingView secView;
        secView.viewId = nextAvailableViewId(*sheet_);
        secView.name = "全剖视图 A-A";
        secView.orientation = StandardViewOrientation::SectionAA;
        secView.sectionLabel = "A";
        secView.parentViewId = sheet_->views.empty() ? kNullTag : sheet_->views.front().viewId;
        secView.scale = sheet_->views.empty() ? pendingScale_ : sheet_->views.front().scale;
        secView.sheetPositionMm = clickMm;
        secView.sectionPlane = CoordinateSystem::worldZX();
        if (bbox.valid()) {
            secView.sectionPlane.origin = bbox.center();
        }
        secView.sectionPlane.xAxis = {1.0, 0.0, 0.0};
        secView.sectionPlane.yAxis = {0.0, 0.0, 1.0};
        secView.sectionPlane.zAxis = {0.0, -1.0, 0.0};

        DraftingEngine::computeViewProjection(secView, bodies, nullptr);
        sheet_->views.push_back(std::move(secView));
        emit sheetModified();
        emit statusMessage(QStringLiteral("已生成全剖视图 A-A（含 45° 金属剖面线）"));
        setInteractiveMode(DraftingInteractiveMode::SelectAndMoveView);
        break;
    }

    case DraftingInteractiveMode::PlaceDetailView: {
        int pIdx = hitTestView(clickMm);
        if (pIdx < 0 && !sheet_->views.empty()) {
            pIdx = 0;
        }
        if (pIdx < 0) {
            emit statusMessage(QStringLiteral("请先创建基础视图后再添加局部放大图"));
            break;
        }

        const DraftingView parentCopy = sheet_->views[static_cast<std::size_t>(pIdx)];
        DraftingView detView;
        detView.viewId = nextAvailableViewId(*sheet_);
        detView.name = "局部放大视图 B";
        detView.orientation = StandardViewOrientation::DetailMagnified;
        detView.parentViewId = parentCopy.viewId;
        detView.detailLabel = "B";
        detView.scale = parentCopy.scale * 2.0;
        detView.detailCenterInParentMm = (hitTestView(clickMm) == pIdx)
                                             ? (clickMm - parentCopy.sheetPositionMm)
                                             : Vec2{0.0, 0.0};
        detView.detailCaptureRadiusMm = 14.0;
        detView.sheetPositionMm = (hitTestView(clickMm) == pIdx)
                                      ? (parentCopy.sheetPositionMm + Vec2{parentCopy.localBounds2D.size().x * 0.8 + 42.0, 18.0})
                                      : clickMm;

        const std::vector<BrepBody> bodies = collectActiveModelBodies(partDoc_, assyDoc_);
        DraftingEngine::computeViewProjection(detView, bodies, &parentCopy);
        sheet_->views.push_back(std::move(detView));
        emit sheetModified();
        emit statusMessage(QStringLiteral("已生成局部放大视图 B (2:1)"));
        setInteractiveMode(DraftingInteractiveMode::SelectAndMoveView);
        break;
    }

    case DraftingInteractiveMode::AddDiameterDimension:
    case DraftingInteractiveMode::AddRadiusDimension: {
        if (!snapped.has_value() || !snapped->isArcOrCircle) {
            emit statusMessage(QStringLiteral("请将鼠标移至投影圆或圆弧上（高亮橙色时）单击"));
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
        sheet_->dimensions.push_back(std::move(dim));
        emit sheetModified();
        update();
        break;
    }

    case DraftingInteractiveMode::AddSmartDimension: {
        if (!firstDimAnchor_.has_value()) {
            if (!snapped.has_value()) {
                emit statusMessage(QStringLiteral("未捕捉到视图几何边，请靠近投影轮廓线或圆单击"));
                break;
            }
            if (snapped->isArcOrCircle) {
                // 1-click diameter dimension on circle/arc
                DraftingDimension2D dim;
                dim.id = nextAvailableDimId(*sheet_);
                dim.ownerViewId = snapped->viewId;
                dim.kind = Dimension2DKind::Diameter;
                dim.p1SheetMm = snapped->p1SheetMm;
                dim.p2SheetMm = snapped->centerSheetMm;
                dim.textSheetMm = snapped->p1SheetMm + Vec2{11.0, 9.5};
                dim.modelValue = snapped->trueModelLengthOrDia;
                dim.prefix = "Φ";
                sheet_->dimensions.push_back(std::move(dim));
                emit sheetModified();
                emit statusMessage(QStringLiteral("已添加直径尺寸标注 Φ%1")
                                       .arg(QString::fromUtf8(formatDimNumber(snapped->trueModelLengthOrDia).c_str())));
                update();
                break;
            }
            firstDimAnchor_ = snapped;
            emit statusMessage(QStringLiteral("已选中第一条边：在空白处单击放置该边长度尺寸，或点击第二条边标注间距"));
            update();
        } else {
            const SnapLineHit a1 = *firstDimAnchor_;
            firstDimAnchor_.reset();

            DraftingDimension2D dim;
            dim.id = nextAvailableDimId(*sheet_);
            dim.ownerViewId = a1.viewId;
            dim.textSheetMm = clickMm;

            double viewScale = 1.0;
            for (const DraftingView& v : sheet_->views) {
                if (v.viewId == a1.viewId) {
                    viewScale = std::max(1e-4, v.scale);
                    break;
                }
            }

            if (snapped.has_value() && snapped->viewId == a1.viewId &&
                (snapped->centerSheetMm - a1.centerSheetMm).length() > 0.5) {
                // Two-entity distance dimension
                dim.p1SheetMm = a1.centerSheetMm;
                dim.p2SheetMm = snapped->centerSheetMm;
                const Vec2 d = dim.p2SheetMm - dim.p1SheetMm;
                if (std::abs(d.y) < 0.15 * std::abs(d.x)) {
                    dim.kind = Dimension2DKind::Horizontal;
                    dim.modelValue = std::abs(d.x) / viewScale;
                } else if (std::abs(d.x) < 0.15 * std::abs(d.y)) {
                    dim.kind = Dimension2DKind::Vertical;
                    dim.modelValue = std::abs(d.y) / viewScale;
                } else {
                    dim.kind = Dimension2DKind::ParallelAligned;
                    dim.modelValue = d.length() / viewScale;
                }
                dim.textSheetMm = (dim.p1SheetMm + dim.p2SheetMm) * 0.5 + Vec2{0.0, 12.0};
            } else {
                // Single-edge smart dimension oriented by cursor offset quadrant
                dim.p1SheetMm = a1.p1SheetMm;
                dim.p2SheetMm = a1.p2SheetMm;
                const Vec2 edgeVec = a1.p2SheetMm - a1.p1SheetMm;
                const Vec2 mid = (a1.p1SheetMm + a1.p2SheetMm) * 0.5;
                const Vec2 cursorOff = clickMm - mid;

                if (std::abs(edgeVec.y) < 1e-3) {
                    dim.kind = Dimension2DKind::Horizontal;
                    dim.modelValue = std::abs(edgeVec.x) / viewScale;
                } else if (std::abs(edgeVec.x) < 1e-3) {
                    dim.kind = Dimension2DKind::Vertical;
                    dim.modelValue = std::abs(edgeVec.y) / viewScale;
                } else if (std::abs(cursorOff.y) > 1.6 * std::abs(cursorOff.x)) {
                    dim.kind = Dimension2DKind::Horizontal;
                    dim.modelValue = std::abs(edgeVec.x) / viewScale;
                } else if (std::abs(cursorOff.x) > 1.6 * std::abs(cursorOff.y)) {
                    dim.kind = Dimension2DKind::Vertical;
                    dim.modelValue = std::abs(edgeVec.y) / viewScale;
                } else {
                    dim.kind = Dimension2DKind::ParallelAligned;
                    dim.modelValue = a1.trueModelLengthOrDia;
                }
            }

            sheet_->dimensions.push_back(std::move(dim));
            emit sheetModified();
            update();
        }
        break;
    }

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
            sym.attachSheetMm = clickMm;
        }
        sym.elbowSheetMm = sym.attachSheetMm + Vec2{14.0, 12.0};

        if (mode_ == DraftingInteractiveMode::AddGdtFrame) {
            sym.kind = DraftingSymbolKind::FeatureControlFrame;
            sym.fcf.characteristic = GdtCharacteristic::Position;
            sym.fcf.diameterZone = true;
            sym.fcf.toleranceValueMm = 0.02;
            sym.fcf.primaryDatum = "A";
            sym.fcf.secondaryDatum = "B";
        } else if (mode_ == DraftingInteractiveMode::AddSurfaceRoughness) {
            sym.kind = DraftingSymbolKind::SurfaceRoughness;
            sym.text = "Ra 1.6";
            sym.elbowSheetMm = sym.attachSheetMm;
        } else if (mode_ == DraftingInteractiveMode::AddLeaderNote) {
            sym.kind = DraftingSymbolKind::LeaderNote;
            sym.text = "高频淬火 HRC48-52";
        } else {
            sym.kind = DraftingSymbolKind::BalloonCallout;
            int maxNum = 0;
            for (const DraftingSymbol2D& existing : sheet_->symbols) {
                if (existing.kind == DraftingSymbolKind::BalloonCallout) {
                    maxNum = std::max(maxNum, existing.balloonNumber);
                }
            }
            sym.balloonNumber = maxNum + 1;
            sym.text = std::to_string(sym.balloonNumber);
            sym.elbowSheetMm = sym.attachSheetMm + Vec2{16.0, 14.0};
        }

        sheet_->symbols.push_back(std::move(sym));
        emit sheetModified();
        update();
        break;
    }
    }
}

void DraftingCanvas::mouseMoveEvent(QMouseEvent* event) {
    const QPoint curPt = event->position().toPoint();
    const QPoint deltaPx = curPt - lastMousePos_;
    lastMousePos_ = curPt;
    currentCursorPaperMm_ = widgetToPaperMm(event->position());

    if (panningPaper_) {
        paperOriginPx_ += QPointF(deltaPx.x(), deltaPx.y());
        update();
        return;
    }

    if (draggingViewIndex_ >= 0 && sheet_ &&
        draggingViewIndex_ < static_cast<int>(sheet_->views.size())) {
        DraftingView& movedView = sheet_->views[static_cast<std::size_t>(draggingViewIndex_)];
        const Vec2 oldPos = movedView.sheetPositionMm;
        Vec2 targetPos = currentCursorPaperMm_ + dragViewOffsetMm_;

        // Orthogonal locking when dragging a projected child view relative to its parent Base View
        if (movedView.parentViewId != kNullTag) {
            for (const DraftingView& pv : sheet_->views) {
                if (pv.viewId == movedView.parentViewId) {
                    if (movedView.orientation == StandardViewOrientation::Top ||
                        movedView.orientation == StandardViewOrientation::Bottom) {
                        targetPos.x = pv.sheetPositionMm.x;
                    } else if (movedView.orientation == StandardViewOrientation::Left ||
                               movedView.orientation == StandardViewOrientation::Right ||
                               movedView.orientation == StandardViewOrientation::Back) {
                        targetPos.y = pv.sheetPositionMm.y;
                    }
                    break;
                }
            }
        }

        const Vec2 stepDelta = targetPos - oldPos;
        movedView.sheetPositionMm = targetPos;
        translateViewOwnedAnnotations(*sheet_, movedView.viewId, stepDelta);

        // Propagate orthogonal lock when dragging a parent Base View
        for (DraftingView& child : sheet_->views) {
            if (child.parentViewId == movedView.viewId && child.viewId != movedView.viewId) {
                const Vec2 childOld = child.sheetPositionMm;
                if (child.orientation == StandardViewOrientation::Top ||
                    child.orientation == StandardViewOrientation::Bottom) {
                    child.sheetPositionMm.x += stepDelta.x;
                } else if (child.orientation == StandardViewOrientation::Left ||
                           child.orientation == StandardViewOrientation::Right ||
                           child.orientation == StandardViewOrientation::Back) {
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
    }
    update();
}

void DraftingCanvas::mouseReleaseEvent(QMouseEvent* event) {
    if (panningPaper_ &&
        (event->button() == Qt::MiddleButton || event->button() == Qt::RightButton)) {
        panningPaper_ = false;
        setCursor(mode_ == DraftingInteractiveMode::SelectAndMoveView ? Qt::ArrowCursor : Qt::CrossCursor);
    }
    if (draggingViewIndex_ >= 0 && event->button() == Qt::LeftButton) {
        draggingViewIndex_ = -1;
        setCursor(Qt::ArrowCursor);
        update();
    }
}

void DraftingCanvas::mouseDoubleClickEvent(QMouseEvent* event) {
    if (!sheet_ || event->button() != Qt::LeftButton) {
        return;
    }

    const Vec2 clickMm = widgetToPaperMm(event->position());
    const Vec2 paperMm = sheet_->paperDimensionsMm();
    const double marginOuter = (paperMm.x > 450.0) ? 10.0 : 5.0;
    const double innerW = paperMm.x - 25.0 - marginOuter;
    const double tbW = std::min(180.0, innerW - 10.0);
    const double tbX = 25.0 + innerW - tbW;
    const double tbY = marginOuter;

    // Double-click inside Title Block (or Technical Requirements area) opens GB Title Block Editor
    if (clickMm.x >= tbX - 5.0 && clickMm.x <= tbX + tbW + 5.0 &&
        clickMm.y >= tbY - 2.0 && clickMm.y <= tbY + 115.0) {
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
        auto* editDate = new QLineEdit(QString::fromUtf8(sheet_->titleBlock.dateText.c_str()), &dlg);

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
            sheet_->titleBlock.dateText = editDate->text().trimmed().toUtf8().toStdString();

            sheet_->titleBlock.technicalRequirements.clear();
            for (const QString& line : editReqs->toPlainText().split('\n', Qt::SkipEmptyParts)) {
                sheet_->titleBlock.technicalRequirements.push_back(line.trimmed().toUtf8().toStdString());
            }
            emit sheetModified();
            emit statusMessage(QStringLiteral("已更新工程图标题栏与技术要求"));
            update();
        }
        return;
    }

    // Double-click near an existing dimension opens fit/tolerance editor (e.g. H7, +0.021 / 0)
    for (DraftingDimension2D& dim : sheet_->dimensions) {
        const Vec2 refPt = (dim.kind == Dimension2DKind::Diameter || dim.kind == Dimension2DKind::Radius)
                               ? dim.textSheetMm
                               : ((dim.p1SheetMm + dim.p2SheetMm) * 0.5);
        if ((clickMm - refPt).length() < 12.0 || (clickMm - dim.textSheetMm).length() < 12.0) {
            QDialog dlg(this);
            dlg.setWindowTitle(QStringLiteral("编辑尺寸公差与配合代号"));
            auto* form = new QFormLayout(&dlg);
            auto* editPrefix = new QLineEdit(QString::fromUtf8(dim.prefix.c_str()), &dlg);
            auto* editFit = new QLineEdit(QString::fromUtf8(dim.fitCode.c_str()), &dlg);
            auto* editUpper = new QLineEdit(QString::fromUtf8(dim.upperTol.c_str()), &dlg);
            auto* editLower = new QLineEdit(QString::fromUtf8(dim.lowerTol.c_str()), &dlg);
            auto* editOverride = new QLineEdit(QString::fromUtf8(dim.overrideText.c_str()), &dlg);

            form->addRow(QStringLiteral("前缀 (如 Φ, R, 4×Φ):"), editPrefix);
            form->addRow(QStringLiteral("公差配合代号 (如 H7, g6):"), editFit);
            form->addRow(QStringLiteral("上偏差 (如 +0.021):"), editUpper);
            form->addRow(QStringLiteral("下偏差 (如 0 或 -0.021):"), editLower);
            form->addRow(QStringLiteral("自定义覆盖文本 (可选):"), editOverride);

            auto* btns = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
            QObject::connect(btns, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
            QObject::connect(btns, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
            form->addRow(btns);

            if (dlg.exec() == QDialog::Accepted) {
                dim.prefix = editPrefix->text().trimmed().toUtf8().toStdString();
                dim.fitCode = editFit->text().trimmed().toUtf8().toStdString();
                dim.upperTol = editUpper->text().trimmed().toUtf8().toStdString();
                dim.lowerTol = editLower->text().trimmed().toUtf8().toStdString();
                dim.overrideText = editOverride->text().trimmed().toUtf8().toStdString();
                emit sheetModified();
                update();
            }
            return;
        }
    }
}

void DraftingCanvas::wheelEvent(QWheelEvent* event) {
    const double angleY = static_cast<double>(event->angleDelta().y());
    if (std::abs(angleY) < 1e-3) {
        return;
    }

    const QPointF cursorPx = event->position();
    const Vec2 anchorPaperMm = widgetToPaperMm(cursorPx);

    const double zoomFactor = std::pow(1.0014, angleY);
    pxPerMm_ = std::clamp(pxPerMm_ * zoomFactor, 0.25, 65.0);

    const double H = sheet_ ? sheet_->paperDimensionsMm().y : 297.0;
    paperOriginPx_ = QPointF(
        cursorPx.x() - anchorPaperMm.x * pxPerMm_,
        cursorPx.y() - (H - anchorPaperMm.y) * pxPerMm_);

    currentCursorPaperMm_ = widgetToPaperMm(cursorPx);
    event->accept();
    update();
}

} // namespace ugnx::ui
