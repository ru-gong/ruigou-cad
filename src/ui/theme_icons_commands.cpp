#include "ugnx/ui/brand_art.h"
#include "ugnx/ui/horizon_theme.h"
#include "ugnx/ui/vector_icons.h"
#include "ugnx/ui/command_registry.h"

#include <QApplication>
#include <QConicalGradient>
#include <QDir>
#include <QFont>
#include <QImage>
#include <QLinearGradient>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QPolygonF>
#include <QRadialGradient>
#include <QPixmapCache>
#include <QProxyStyle>
#include <QSaveFile>
#include <QStandardPaths>
#include <QStyleOption>
#include "ugnx/ui/ui_design_tokens.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <mutex>
#include <utility>

namespace ugnx::ui {

// ============================================================================
// HorizonTheme Implementation
// ============================================================================

namespace {

QFont iconFont(int points) {
#ifdef Q_OS_MACOS
    return ds::uiFont(points);
#else
    return QFont(QStringLiteral("Segoe UI"), points);
#endif
}

QString cacheStyleSheetPng(const QString& fileName, const QImage& image) {
    const QDir cache(QStandardPaths::writableLocation(QStandardPaths::CacheLocation));
    const QString path = QDir::fromNativeSeparators(cache.filePath(fileName));
    QSaveFile file(path);
    if (!cache.mkpath(QStringLiteral(".")) || !file.open(QIODevice::WriteOnly)
        || !image.save(&file, "PNG") || !file.commit()) {
        qWarning("Could not cache the stylesheet image at %s", qPrintable(path));
    }
    return path;
}

QString cacheCheckmark(bool dark) {
    const QColor ink(dark ? "#1B1C1A" : "#2D302C");
    QImage image(28, 28, QImage::Format_ARGB32_Premultiplied);
    image.setDevicePixelRatio(2);
    image.fill(Qt::transparent);
    QPainter painter(&image);
    painter.setRenderHint(QPainter::Antialiasing);
    painter.setPen(QPen(ink, 1.8, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    painter.drawPolyline(QPolygonF{{2.5, 7.0}, {5.6, 10.0}, {11.5, 3.8}});
    painter.end();
    return cacheStyleSheetPng(dark ? QStringLiteral("rg_check_dark.png") : QStringLiteral("rg_check_light.png"), image);
}

QString cacheChevron(CadIconId icon, bool dark) {
    const auto fileName = QStringLiteral("ugnx_chevron_%1_%2.png").arg(
        icon == CadIconId::UiChevronLeft ? QStringLiteral("left") : QStringLiteral("right"),
        dark ? QStringLiteral("dark") : QStringLiteral("light"));
    return cacheStyleSheetPng(fileName, VectorIcons::pixmap(icon, 12, 2.0, dark).toImage());
}

} // namespace

ThemeTokens HorizonTheme::tokens(ThemeMode mode) {
    const auto p = ds::palette(mode);
    return {p.window, p.ribbon, p.divider, p.panel, p.card, p.input, p.borderSubtle,
            p.textPrimary, p.textSecondary, p.accent, p.accentHover, p.slot1Bg, p.slot1,
            p.viewportTop, p.viewportBottom, p.success, p.warning, p.error};
}

QString HorizonTheme::buildStyleSheet(ThemeMode mode) {
    const auto p = ds::palette(mode);
#ifdef Q_OS_MACOS
    const auto families = QStringLiteral(R"(".AppleSystemUIFont", "PingFang SC", "Helvetica Neue", sans-serif)");
#else
    const auto families = QStringLiteral(R"("Segoe UI", "Microsoft YaHei UI", ".AppleSystemUIFont", "PingFang SC", sans-serif)");
#endif
    QString qss = QStringLiteral(R"(
        QWidget {
            font-family: %17;
            font-size: 9pt;
            color: %1;
        }
        QMainWindow {
            background-color: %2;
        }
        QSplitter::handle {
            background-color: %3;
        }
        QSplitter::handle:horizontal {
            width: 1px;
        }
        QSplitter::handle:vertical {
            height: 1px;
        }

        /* Horizon Flat Ribbon & Tab Bars */
        QTabWidget::pane {
            background-color: %4;
            border-top: 1px solid %3;
            border-bottom: 1px solid %3;
            border-left: none;
            border-right: none;
        }
        QTabBar {
            background-color: transparent;
        }
        QTabBar::tab {
            background-color: transparent;
            color: %5;
            padding: 6px 14px 5px 14px;
            margin-right: 2px;
            border: none;
            border-bottom: 3px solid transparent;
            font-weight: 600;
        }
        QTabBar::tab:hover {
            color: %1;
            background-color: %10;
        }
        QTabBar::tab:selected {
            color: %1;
            background-color: %6;
            border-bottom: 3px solid %7;
        }

        /* Ribbon & Toolbar Buttons */
        QToolButton {
            background-color: transparent;
            color: %1;
            border: 1px solid transparent;
            border-radius: 3px;
            padding: 3px 6px;
        }
        QToolButton:hover {
            background-color: %10;
            border: 1px solid %3;
        }
        QToolButton:pressed {
            background-color: %12;
            border: 1px solid %15;
        }
        QToolButton:checked {
            background-color: %11;
            border: 1px solid %7;
            font-weight: 600;
        }
        QToolButton::menu-indicator {
            subcontrol-origin: padding;
            subcontrol-position: bottom right;
        }

        /* Standard Action Buttons */
        QPushButton {
            background-color: %6;
            color: %1;
            border: 1px solid %3;
            border-radius: 3px;
            padding: 5px 12px;
            min-height: 20px;
        }
        QPushButton:hover {
            background-color: %10;
            border-color: %15;
        }
        QPushButton:pressed {
            background-color: %12;
        }
        QPushButton:disabled {
            color: %5;
            background-color: %4;
        }

        /* Navigators: Part Tree, Assembly Tree, Tables & Lists */
        QTreeWidget, QListWidget, QTableWidget {
            background-color: %6;
            alternate-background-color: %2;
            color: %1;
            border: 1px solid %3;
            outline: none;
            gridline-color: %3;
            selection-background-color: %11;
            selection-color: %1;
        }
        QTreeWidget::item, QListWidget::item {
            padding: 3px 4px;
            min-height: 21px;
            border-radius: 2px;
        }
        QTreeWidget::item:hover, QListWidget::item:hover {
            background-color: %10;
        }
        QTreeWidget::item:selected, QListWidget::item:selected, QTableWidget::item:selected {
            background-color: %11;
            color: %1;
        }
        QHeaderView::section {
            background-color: %13;
            color: %5;
            font-weight: 600;
            padding: 4px 6px;
            border: none;
            border-right: 1px solid %3;
            border-bottom: 1px solid %3;
        }

        /* Inputs: Expressions, Command Finder, Combos */
        QLineEdit {
            background-color: %9;
            color: %1;
            border: 1px solid %3;
            border-radius: 3px;
            padding: 2px 7px;
            min-height: 20px;
            selection-background-color: %11;
            selection-color: %1;
        }
        QLineEdit:focus {
            border: 1px solid %7;
        }
        QComboBox {
            background-color: %9;
            color: %1;
            border: 1px solid %3;
            border-radius: 3px;
            padding: 2px 8px;
            min-height: 20px;
        }
        QComboBox:hover {
            border-color: %15;
        }
        QComboBox:focus {
            border-color: %7;
        }
        QComboBox::drop-down {
            border: none;
            width: 20px;
        }
        QComboBox QAbstractItemView {
            background-color: %6;
            color: %1;
            border: 1px solid %15;
            selection-background-color: %11;
            selection-color: %1;
        }
        QCheckBox {
            spacing: 6px;
            color: %1;
        }
        QSlider::groove:horizontal {
            height: 4px;
            background: %3;
            border-radius: 2px;
        }
        QSlider::sub-page:horizontal {
            background: %7;
            border-radius: 2px;
        }
        QSlider::handle:horizontal {
            background: %7;
            border: 1px solid %6;
            width: 12px;
            margin: -5px 0;
            border-radius: 6px;
        }
        QSlider::handle:horizontal:hover {
            background: %8;
        }

        /* Slim Industrial ScrollBars */
        QScrollBar:vertical {
            background: %14;
            width: 9px;
            margin: 0px;
        }
        QScrollBar::handle:vertical {
            background: %15;
            min-height: 24px;
            border-radius: 4px;
            margin: 1px;
        }
        QScrollBar::handle:vertical:hover {
            background: %16;
        }
        QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
            height: 0px;
        }
        QScrollBar:horizontal {
            background: %14;
            height: 9px;
            margin: 0px;
        }
        QScrollBar::handle:horizontal {
            background: %15;
            min-width: 24px;
            border-radius: 4px;
            margin: 1px;
        }
        QScrollBar::handle:horizontal:hover {
            background: %16;
        }
        QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal {
            width: 0px;
        }

        /* Context & Quick Pick Menus */
        QMenu {
            background-color: %6;
            color: %1;
            border: 1px solid %3;
            padding: 4px;
        }
        QMenu::item {
            padding: 5px 24px 5px 12px;
            border-radius: 2px;
        }
        QMenu::item:selected {
            background-color: %11;
            color: %1;
        }
        QMenu::separator {
            height: 1px;
            background: %3;
            margin: 3px 6px;
        }

        QToolTip {
            background-color: %6;
            color: %1;
            border: 1px solid %15;
            padding: 4px 6px;
        }

        /* Bottom Prompt & Coordinate Status Bar */
        QStatusBar {
            background-color: %13;
            color: %1;
            border-top: 1px solid %3;
            min-height: 24px;
        }
        QStatusBar::item {
            border: none;
        }
    )")
        .arg(p.textPrimary.name(), p.window.name(), p.borderSubtle.name(), p.ribbon.name(), p.textSecondary.name(),
             p.card.name(), p.focusRing.name(), p.accentText.name(), p.input.name(), p.hover.name(), p.checked.name(),
             p.pressed.name(), p.chrome.name(), p.ribbonTabBar.name(), p.borderStrong.name(), p.textTertiary.name(), families);

    qss += QStringLiteral(R"(
        QMenuBar { background: %1; }
        QMenuBar::item { background: transparent; padding: 4px 10px; }
        QMenuBar[compact="true"]::item { padding: 4px 5px; }
        QMenuBar::item:selected { background: %2; }
        QTabWidget#UgRibbonTabs::pane {
            background: %3; border: none; border-top: 1px solid %4; border-bottom: 1px solid %4;
        }
        QTabWidget#UgRibbonTabs::tab-bar { alignment: left; }
        QTabWidget#UgRibbonTabs > QTabBar { background: %5; }
        QTabWidget#UgRibbonTabs > QTabBar::tab {
            height: 25px; padding: 0 14px; border-bottom: 3px solid transparent; font-weight: 600;
        }
        QTabWidget#UgRibbonTabs > QTabBar::tab:selected { background: %3; border-bottom: 3px solid %6; }
        QFrame#RibbonGroupFrame { background: transparent; border: none; }
        QLabel#RibbonGroupTitle { color: %7; font-size: 8pt; }
        QFrame#RibbonGroupDivider, QFrame#StatusDivider { background: %8; max-width: 1px; border: none; }
        QToolButton[ribbonLarge="true"], QToolButton[ribbonSmall="true"] {
            padding: 0; border: 1px solid transparent; border-radius: 3px;
        }
        QToolButton[ribbonLarge="true"]:hover, QToolButton[ribbonSmall="true"]:hover {
            background: %2; border-color: %4;
        }
        QToolButton[ribbonLarge="true"]:checked { background: %10; border-color: %6; }
        QToolButton[ribbonLarge="true"]:pressed, QToolButton[ribbonSmall="true"]:pressed { background: %9; }
        QScrollArea#RibbonScroller QScrollBar:horizontal { height: 0px; }
        QStatusBar QLabel { padding: 0 8px; }
    )").arg(p.ribbon.name(), p.hover.name(), p.ribbon.name(), p.borderSubtle.name(), p.ribbonTabBar.name(),
            p.focusRing.name(), p.textTertiary.name(), p.divider.name(), p.pressed.name(), p.checked.name());
    qss += QStringLiteral(R"(
        QTabBar#UgDocTabs::scroller { width: 40px; }
        QTabBar#UgDocTabs QToolButton { background: %1; border: none; border-left: 1px solid %2; width: 20px; padding: 0; }
        QTabBar#UgDocTabs QToolButton:hover { background: %3; }
        QTabBar#UgDocTabs QToolButton::left-arrow { image: url("%4"); width: 12px; height: 12px; }
        QTabBar#UgDocTabs QToolButton::right-arrow { image: url("%5"); width: 12px; height: 12px; }
    )").arg(p.chrome.name(), p.divider.name(), p.hover.name(),
            cacheChevron(CadIconId::UiChevronLeft, p.dark), cacheChevron(CadIconId::UiChevronRight, p.dark));
    qss += QStringLiteral(R"(
        QTabBar#UgDocTabs::tab {
            height: 28px; max-width: 240px; padding: 0 10px; color: %1; border: none; border-top: 2px solid transparent;
            border-bottom: none;
        }
        QTabBar#UgDocTabs::tab:selected { background: %2; border-top: 2px solid %19; color: %4; font-weight: 600; }
        QTabBar#UgDocTabs::close-button { width: 16px; height: 16px; }
        QPushButton[primary="true"] { background: %3; border-color: %3; color: %5; font-weight: 600; }
        QPushButton[primary="true"]:hover { background: %6; }
        QPushButton[primary="true"]:pressed { background: %7; }
        QPushButton[chip="true"] { background: %2; border: 1px solid %8; border-radius: 12px; min-height: 22px; padding: 0 8px; }
        QPushButton[chip="true"]:hover { background: %9; color: %10; }
        QLineEdit:focus, QComboBox:focus { border: 1px solid %11; }
        QLineEdit[invalid="true"] { border: 1px solid %12; background: %13; }
        QComboBox QAbstractItemView::item { padding: 4px 8px; }
        QToolTip { background: %2; color: %4; border: 1px solid %14; padding: 6px 8px; }
        QLineEdit:disabled, QComboBox:disabled { background: %15; color: %16; }
        QCheckBox::indicator {
            width: 14px; height: 14px; border: 1px solid %14; border-radius: 3px; background: %17;
        }
        QCheckBox::indicator:hover { border-color: %11; }
        QCheckBox::indicator:checked { background: %11; border-color: %11; image: url("%18"); }
        QCheckBox::indicator:disabled { background: %15; border-color: %8; }
    )").arg(p.textSecondary.name(), p.card.name(), p.accent.name(), p.textPrimary.name(),
            p.textOnAccent.name(), p.accentHover.name(), p.accentPressed.name(), p.borderSubtle.name(),
            p.accentSubtle.name(), p.accentText.name(), p.focusRing.name(), p.error.name(),
            p.errorBg.name(), p.borderStrong.name(), p.inputDisabled.name(), p.textDisabled.name(),
            p.input.name(), cacheCheckmark(p.dark), p.focusRing.name());
    return qss;
}

namespace {

// Qt's tab close button paints this primitive. Keep its native hit target and tabCloseRequested signal.
class HorizonStyle final : public QProxyStyle {
public:
    explicit HorizonStyle(ThemeMode mode) : QProxyStyle(QStringLiteral("Fusion")), mode_(mode) {}

    void drawPrimitive(PrimitiveElement element, const QStyleOption* option, QPainter* painter,
                       const QWidget* widget = nullptr) const override {
        // The stylesheet proxy forwards the tab bar itself when resolving ::close-button.
        if (element == PE_IndicatorTabClose && widget
            && (widget->objectName() == QStringLiteral("UgDocTabs") ||
                (widget->parentWidget() && widget->parentWidget()->objectName() == QStringLiteral("UgDocTabs")))) {
            const auto p = ds::palette(mode_);
            QPixmap glyph = VectorIcons::pixmap(CadIconId::UiClose, 16, widget->devicePixelRatioF(), p.dark);
            if (option->state & State_MouseOver) {
                QPainter tint(&glyph);
                tint.setCompositionMode(QPainter::CompositionMode_SourceIn);
                tint.fillRect(glyph.rect(), p.error);
            }
            drawItemPixmap(painter, option->rect, Qt::AlignCenter, glyph);
            return;
        }
        QProxyStyle::drawPrimitive(element, option, painter, widget);
    }
private:
    ThemeMode mode_;
};

} // namespace

void HorizonTheme::applyToApplication(QApplication& app, ThemeMode mode) {
    app.setStyle(new HorizonStyle(mode));
    app.setFont(ds::uiFont());

    const auto p = ds::palette(mode);
    QPalette pal;
    pal.setColor(QPalette::Window, p.window);
    pal.setColor(QPalette::WindowText, p.textPrimary);
    pal.setColor(QPalette::Base, p.input);
    pal.setColor(QPalette::AlternateBase, p.panel);
    pal.setColor(QPalette::ToolTipBase, p.card);
    pal.setColor(QPalette::ToolTipText, p.textPrimary);
    pal.setColor(QPalette::Text, p.textPrimary);
    pal.setColor(QPalette::PlaceholderText, p.textTertiary);
    pal.setColor(QPalette::Button, p.card);
    pal.setColor(QPalette::ButtonText, p.textPrimary);
    pal.setColor(QPalette::BrightText, p.textOnAccent);
    pal.setColor(QPalette::Highlight, p.checked);
    pal.setColor(QPalette::HighlightedText, p.textPrimary);
    pal.setColor(QPalette::Accent, p.focusRing);
    pal.setColor(QPalette::Link, p.accentText);
    pal.setColor(QPalette::Disabled, QPalette::Base, p.inputDisabled);
    for (auto role : {QPalette::Text, QPalette::WindowText, QPalette::ButtonText})
        pal.setColor(QPalette::Disabled, role, p.textDisabled);
    app.setPalette(pal);
    app.setStyleSheet(buildStyleSheet(mode));
}

// ============================================================================
// VectorIcons Implementation (HiDPI Multi-Tone Isometric CAD Icon Engine)
// ============================================================================

namespace {

struct IconPalette {
    QColor outline;
    QColor steelTop;
    QColor steelLeft;
    QColor steelRight;
    QColor orangeActive;
    QColor orangeLight;
    QColor tealCurve;
    QColor greenOk;
    QColor redAlert;
    QColor paperBg;
    QColor subtleGrid;
};

IconPalette makeIconPalette(bool darkTheme) {
    IconPalette p;
    p.outline      = darkTheme ? QColor("#E6E3DA") : QColor("#2D302C");
    p.steelTop     = darkTheme ? QColor("#CFCBC0") : QColor("#E6E2D8");
    p.steelLeft    = darkTheme ? QColor("#A29E92") : QColor("#C4BFB2");
    p.steelRight   = darkTheme ? QColor("#737067") : QColor("#969184");
    p.orangeActive = darkTheme ? QColor("#F59E0B") : QColor("#D97706");
    p.orangeLight  = darkTheme ? QColor("#E9C46A") : QColor("#F2CF66");
    p.tealCurve    = darkTheme ? QColor("#6CCB98") : QColor("#2F855A");
    p.greenOk      = darkTheme ? QColor("#4ADE80") : QColor("#1F9D55");
    p.redAlert     = darkTheme ? QColor("#F87171") : QColor("#DC2626");
    p.paperBg      = darkTheme ? QColor("#2A2C29") : QColor("#FFFDF8");
    p.subtleGrid   = darkTheme ? QColor("#5E615B") : QColor("#B5B1A6");
    return p;
}

void drawIsoBox(
    QPainter& p,
    double cx, double cy,
    double rx, double ry, double h,
    const QColor& topCol,
    const QColor& leftCol,
    const QColor& rightCol,
    const QPen& pen) {
    const QPointF topCenter(cx, cy - h * 0.5);
    const QPointF pTop(cx, topCenter.y() - ry);
    const QPointF pRight(cx + rx, topCenter.y());
    const QPointF pMid(cx, topCenter.y() + ry);
    const QPointF pLeft(cx - rx, topCenter.y());

    const QPointF bRight(cx + rx, topCenter.y() + h);
    const QPointF bMid(cx, topCenter.y() + ry + h);
    const QPointF bLeft(cx - rx, topCenter.y() + h);

    p.setPen(pen);
    p.setBrush(leftCol);
    p.drawPolygon(QPolygonF{pLeft, pMid, bMid, bLeft});
    p.setBrush(rightCol);
    p.drawPolygon(QPolygonF{pMid, pRight, bRight, bMid});
    p.setBrush(topCol);
    p.drawPolygon(QPolygonF{pTop, pRight, pMid, pLeft});
}

void drawIsoCylinder(
    QPainter& p,
    double cx, double topY,
    double rx, double ry, double h,
    const QColor& topCol,
    const QColor& bodyLight,
    const QColor& bodyDark,
    const QPen& pen) {
    QPainterPath body;
    body.moveTo(cx - rx, topY);
    body.lineTo(cx - rx, topY + h);
    body.arcTo(QRectF(cx - rx, topY + h - ry, 2.0 * rx, 2.0 * ry), 180.0, 180.0);
    body.lineTo(cx + rx, topY);
    body.closeSubpath();

    QLinearGradient grad(cx - rx, topY, cx + rx, topY);
    grad.setColorAt(0.0, bodyLight);
    grad.setColorAt(0.45, topCol);
    grad.setColorAt(1.0, bodyDark);

    p.setPen(pen);
    p.setBrush(grad);
    p.drawPath(body);

    p.setBrush(topCol);
    p.drawEllipse(QPointF(cx, topY), rx, ry);
}

void drawArrow(
    QPainter& p,
    const QPointF& a,
    const QPointF& b,
    const QColor& col,
    double width = 2.2,
    double headLen = 5.2) {
    QPen pen(col, width, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    p.setPen(pen);
    p.drawLine(a, b);

    const double dx = b.x() - a.x();
    const double dy = b.y() - a.y();
    const double len = std::hypot(dx, dy);
    if (len < 1e-3) return;
    const double ux = dx / len;
    const double uy = dy / len;
    const double nx = -uy;
    const double ny = ux;

    QPolygonF head;
    head << b
         << QPointF(b.x() - ux * headLen + nx * headLen * 0.58,
                    b.y() - uy * headLen + ny * headLen * 0.58)
         << QPointF(b.x() - ux * headLen - nx * headLen * 0.58,
                    b.y() - uy * headLen - ny * headLen * 0.58);
    p.setPen(Qt::NoPen);
    p.setBrush(col);
    p.drawPolygon(head);
}

void drawVertexDot(QPainter& p, const QPointF& pt, const QColor& fill, const QColor& border) {
    p.setPen(QPen(border, 1.0));
    p.setBrush(fill);
    p.drawEllipse(pt, 2.3, 2.3);
}

void drawIconLabel(QPainter& p, const QRectF& area, const QString& text, const QFont& font, const QColor& ink) {
    // Rasterize icon lettering as geometry so LCD subpixel fringes do not enter the cached pixmap.
    QPainterPath letters;
    letters.addText(QPointF(), font, text);
    const QRectF bounds = letters.boundingRect();
    if (bounds.isEmpty()) return;
    const qreal scale = std::min({qreal(1), area.width() / bounds.width(), area.height() / bounds.height()});
    p.save();
    p.translate(area.center());
    p.scale(scale, scale);
    p.translate(-bounds.center());
    p.fillPath(letters, ink);
    p.restore();
}

void drawDocumentSheet(QPainter& p, const IconPalette& pal, const QString& badge, const QColor& badgeCol) {
    QPainterPath page;
    page.moveTo(6, 3);
    page.lineTo(20, 3);
    page.lineTo(26, 9);
    page.lineTo(26, 29);
    page.lineTo(6, 29);
    page.closeSubpath();

    p.setPen(QPen(pal.outline, 1.4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.setBrush(pal.paperBg);
    p.drawPath(page);

    QPainterPath fold;
    fold.moveTo(20, 3);
    fold.lineTo(20, 9);
    fold.lineTo(26, 9);
    p.drawPath(fold);

    if (!badge.isEmpty()) {
        QRectF pill(4, 17, 24, 9.5);
        p.setPen(Qt::NoPen);
        p.setBrush(badgeCol);
        p.drawRoundedRect(pill, 2.2, 2.2);

        QFont f = iconFont(6);
        f.setBold(true);
        drawIconLabel(p, pill, badge, f, Qt::white);
    }
}

void drawDrawingSheetFrame(QPainter& p, const IconPalette& pal) {
    p.setPen(QPen(pal.outline, 1.3));
    p.setBrush(pal.paperBg);
    p.drawRect(QRectF(3.5, 5.0, 25.0, 22.0));
    p.setPen(QPen(pal.subtleGrid, 0.9));
    p.drawRect(QRectF(18.5, 21.5, 10.0, 5.5));
}


void drawUiGlyph(QPainter& p, CadIconId id, bool dark) {
    using I = CadIconId;
    const auto pal = ds::palette(dark ? ThemeMode::HorizonDark : ThemeMode::HorizonLight);
    const QColor ink = dark ? QColor("#E2E0D8") : pal.textSecondary;
    const QPen stroke(ink, 1.6, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    p.save();
    p.scale(32.0 / 20, 32.0 / 20);
    p.setPen(stroke);
    p.setBrush(Qt::NoBrush);
    const auto line = [&p](QPolygonF points) { p.drawPolyline(points); };
    const auto path = [&p](QPolygonF points) {
        QPainterPath shape(points.first());
        for (int i = 1; i < points.size(); ++i) shape.lineTo(points[i]);
        p.drawPath(shape);
    };
    switch (id) {
    case I::VcInferred:
        p.setBrush(ink);
        path({{7,1.5},{8.5,6},{13,7.5},{8.5,9},{7,14},{5.5,9},{1,7.5},{5.5,6},{7,1.5}});
        p.setBrush(Qt::NoBrush);
        path({{10,17},{17,10},{13,10}});
        path({{17,10},{17,14}});
        break;
    case I::VcTwoPoints:
        path({{3,16},{16,3}});
        path({{9,6},{13.5,5.5},{13,10}});
        p.setBrush(ink);
        p.drawEllipse(QPointF(3,16),1.8,1.8);
        p.drawEllipse(QPointF(16.5,2.5),1.5,1.5);
        break;
    case I::VcPointFace:
    case I::VcFaceNormal:
        p.setBrush(pal.accentSubtle);
        path({{2,15},{7,10.5},{18,12.5},{13,17.5},{2,15}});
        p.setBrush(Qt::NoBrush);
        path({{10,13.5},{10,3}});
        path({{7,6},{10,3},{13,6}});
        if (id == I::VcPointFace) {
            p.setBrush(ink);
            p.drawEllipse(QPointF(4,5),1.7,1.7);
        } else {
            path({{5,13},{15,15}});
        }
        break;
    case I::VcEdgeAxis: {
        QPainterPath edge({2,16});
        edge.cubicTo(4,5,10,15,17,7);
        p.drawPath(edge);
        p.setPen(QPen(pal.accentText,1.5,Qt::DashLine));
        path({{8,18},{8,2}});
        p.setPen(stroke);
        path({{5,5},{8,2},{11,5}});
        break;
    }
    case I::VcCoordAxis:
        p.setPen(QPen(pal.axisX,1.6));
        path({{8,12},{17,15},{15,12}});
        p.setPen(QPen(pal.axisY,1.6));
        path({{8,12},{2,17},{5,17}});
        p.setPen(QPen(pal.axisZ,1.6));
        path({{8,12},{8,2},{10,5}});
        p.setPen(Qt::NoPen);
        p.setBrush(ink);
        p.drawEllipse(QPointF(8,12),1.8,1.8);
        break;
    case I::VcComponents:
        path({{4,3},{2,3},{2,17},{4,17}});
        path({{16,3},{18,3},{18,17},{16,17}});
        path({{6,13},{6,9}});
        path({{10,13},{10,6}});
        path({{14,13},{14,8}});
        break;
    case I::VcReverse:
        path({{2,6},{17,6},{13,2.5}});
        path({{18,14},{3,14},{7,17.5}});
        break;
    case I::UiPin:
        p.setBrush(pal.accentSubtle);
        path({{12,2},{18,8},{16,9},{14,8},{11,12},{11,15},{5,9},{8,9},{12,5},{11,4},{12,2}});
        path({{8,12},{2,18}});
        break;
    case I::UiCopy: {
        QPainterPath sheets;
        sheets.moveTo(5,13); sheets.lineTo(2,13); sheets.lineTo(2,2); sheets.lineTo(12,2); sheets.lineTo(12,4);
        sheets.addRoundedRect(QRectF(6,6,11,12),1,1);
        p.drawPath(sheets);
        break;
    }
    case I::UiHome:
        line({{2,9}, {10,2}, {18,9}});
        line({{4,8}, {4,17}, {8,17}, {8,12}, {12,12}, {12,17}, {16,17}, {16,8}});
        break;
    case I::UiRotateCcw:
    case I::UiRotateCw:
        if (id == I::UiRotateCcw) { p.translate(20, 0); p.scale(-1, 1); }
        p.drawArc(QRectF(3,3,14,14), 52*16, 287*16);
        line({{12,7}, {17,7}, {17,2}});
        break;
    case I::UiEye:
    case I::UiEyeOff: {
        QPainterPath eye({2,10});
        eye.cubicTo(6,2,14,2,18,10);
        eye.cubicTo(14,18,6,18,2,10);
        p.drawPath(eye);
        p.drawEllipse(QPointF(10,10), 2.4, 2.4);
        if (id == I::UiEyeOff) line({{3,3}, {17,17}});
        break;
    }
    case I::UiChevronLeft:  line({{13,4}, {7,10}, {13,16}}); break;
    case I::UiChevronRight: line({{7,4}, {13,10}, {7,16}}); break;
    case I::UiChevronDown:  line({{4,7}, {10,13}, {16,7}}); break;
    case I::UiKeyboard:
        p.drawRoundedRect(QRectF(1.5,4,17,12), 2,2);
        for (int y : {7,10})
            for (int x : {5,8,11,14}) p.drawPoint(QPointF(x,y));
        line({{6,13}, {14,13}});
        break;
    case I::UiSearch:
    case I::UiZoomIn:
    case I::UiZoomOut:
        p.drawEllipse(QPointF(8,8), 5.6, 5.6);
        line({{12.2,12.2}, {17.5,17.5}});
        if (id != I::UiSearch) line({{5.6,8}, {10.4,8}});
        if (id == I::UiZoomIn) line({{8,5.6}, {8,10.4}});
        break;
    case I::UiClose:
        line({{4.5,4.5}, {15.5,15.5}});
        line({{4.5,15.5}, {15.5,4.5}});
        break;
    case I::UiMouseLeft:
    case I::UiMouseMiddle:
    case I::UiMouseRight: {
        QPainterPath shell;
        shell.addRoundedRect(QRectF(4,1.5,12,17), 5.5,5.5);
        p.save();
        p.setClipPath(shell);
        if (id == I::UiMouseLeft) p.fillRect(QRectF(4,1.5,6,7.5), pal.accentText);
        if (id == I::UiMouseRight) p.fillRect(QRectF(10,1.5,6,7.5), pal.accentText);
        p.restore();
        p.drawPath(shell);
        line({{4,9}, {16,9}});
        line({{10,2}, {10,8}});
        if (id == I::UiMouseMiddle) {
            p.setBrush(pal.accentText);
            p.drawRoundedRect(QRectF(8,3,4,7), 2,2);
        }
        break;
    }
    case I::UiStatusOk:
    case I::UiStepDone:
    case I::UiStatusWarning:
    case I::UiStatusError:
    case I::UiStatusRollback:
    case I::UiStatusSuppressed: {
        QColor fill = pal.textTertiary;
        if (id == I::UiStatusOk || id == I::UiStepDone) fill = pal.success;
        if (id == I::UiStatusWarning) fill = pal.warning;
        if (id == I::UiStatusError) fill = pal.error;
        p.setPen(Qt::NoPen);
        p.setBrush(fill);
        p.drawEllipse(QRectF(0.75,0.75,18.5,18.5));
        p.setPen(QPen(pal.textOnAccent, 2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.setBrush(Qt::NoBrush);
        if (id == I::UiStatusWarning) { line({{10,5}, {10,10.5}}); p.drawPoint(QPointF(10,14)); }
        else if (id == I::UiStatusError) { line({{6.5,6.5},{13.5,13.5}}); line({{6.5,13.5},{13.5,6.5}}); }
        else if (id == I::UiStatusRollback) { line({{9,5.5},{5,9},{9,12.5}}); line({{5,9},{14,9},{14,14}}); }
        else if (id == I::UiStatusSuppressed) line({{5.5,10},{14.5,10}});
        else line({{5,10},{8.5,13.5},{15,6.5}});
        break;
    }
    case I::UiActualSize:
        line({{2,7},{5,4},{5,16}});
        line({{13,7},{16,4},{16,16}});
        p.drawPoint(QPointF(10,8));
        p.drawPoint(QPointF(10,13));
        break;
    case I::UiFitSheet:
        line({{2,7},{2,3},{7,3}}); line({{13,3},{18,3},{18,7}});
        line({{18,13},{18,17},{13,17}}); line({{7,17},{2,17},{2,13}});
        p.drawRect(QRectF(6,7,8,6));
        break;
    case I::UiOrthoLock:
        line({{3,3},{3,17},{17,17}}); line({{3,12},{8,12},{8,17}});
        p.drawRoundedRect(QRectF(10,7,7,6),1,1);
        p.drawArc(QRectF(11.5,3,4,8),0,180*16);
        break;
    case I::UiGridSnap:
        for (int pos : {5,10,15}) {
            line({{double(pos),2},{double(pos),18}});
            line({{2,double(pos)},{18,double(pos)}});
        }
        p.setBrush(pal.accentText);
        p.drawEllipse(QPointF(10,10),2.2,2.2);
        break;
    case I::UiDocPart:
    case I::UiDocAssembly: {
        const auto cad = makeIconPalette(dark);
        if (id == I::UiDocPart)
            drawIsoBox(p,10,10,7.5,3.6,8,cad.steelTop,cad.steelLeft,cad.steelRight,stroke);
        else {
            drawIsoBox(p,7,7.5,5.5,2.8,6,cad.steelTop,cad.steelLeft,cad.steelRight,stroke);
            drawIsoBox(p,12.5,13,5.5,2.8,6,cad.steelTop,cad.steelLeft,cad.steelRight,stroke);
        }
        break;
    }
    case I::UiDocDrawing:
        p.drawRect(QRectF(2,4,16,12));
        line({{9,16},{9,12},{18,12}});
        line({{13,12},{13,16}});
        p.drawEllipse(QPointF(6.5,8.5),2,2);
        break;
    case I::UiDatums:
        line({{4,2},{4,15},{18,15}}); line({{4,15},{11,8}});
        line({{2,5},{4,2},{6,5}}); line({{15,13},{18,15},{15,17}});
        break;
    case I::UiSketchCurves: {
        QPainterPath curve({2,15});
        curve.cubicTo(7,-4,12,24,18,5);
        p.drawPath(curve);
        p.drawRect(QRectF(1,14,2,2));
        p.drawRect(QRectF(17,4,2,2));
        break;
    }
    case I::UiInfo:
        p.drawEllipse(QRectF(2,2,16,16));
        p.drawPoint(QPointF(10,6));
        line({{9,10},{10,10},{10,14}});
        break;
    default: break;
    }
    p.restore();
}

} // namespace

QPixmap VectorIcons::pixmap(CadIconId id, int logicalSizePx, qreal dpr, bool darkTheme) {
    const int safeLogical = std::max(12, logicalSizePx);
    const qreal safeDpr = std::max<qreal>(1.0, dpr);
    const int pxSize = std::max(12, qRound(safeLogical * safeDpr));

    const QString key = QStringLiteral("ugnx/icon/%1|%2|%3|%4").arg(static_cast<int>(id))
        .arg(safeLogical).arg(safeDpr, 0, 'g', 17).arg(darkTheme);
    QPixmap pm;
    if (QPixmapCache::find(key, &pm)) return pm;
    pm = QPixmap(pxSize, pxSize);
    pm.setDevicePixelRatio(safeDpr);
    pm.fill(Qt::transparent);

    QPainter p(&pm);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setRenderHint(QPainter::TextAntialiasing, true);
    const qreal scale = safeLogical / 32.0;
    p.scale(scale, scale);

    const IconPalette pal = makeIconPalette(darkTheme);
    const QPen edgePen(pal.outline, 1.35, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    const QPen thinPen(pal.outline, 1.05, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    const QPen curvePen(pal.tealCurve, 2.1, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    const QPen orangePen(pal.orangeActive, 2.1, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);

    switch (id) {
    case CadIconId::AssyWorkPart: {
        drawIsoBox(p, 12, 14, 8, 4, 9, pal.steelTop, pal.steelLeft, pal.steelRight, edgePen);
        drawIsoBox(p, 22, 17, 6, 3, 7, pal.orangeActive, pal.steelLeft, pal.steelRight, edgePen);
        break;
    }
    case CadIconId::AssySubAssembly: {
        p.setPen(thinPen);
        p.drawLine(16, 10, 16, 16);
        p.drawLine(8, 16, 24, 16);
        for (int x : {8, 24}) {
            p.drawLine(x, 16, x, 21);
            drawIsoBox(p, x, 21, 5, 3, 5, pal.steelTop, pal.steelLeft, pal.steelRight, edgePen);
        }
        drawIsoBox(p, 16, 5, 6, 3, 6, pal.orangeActive, pal.steelLeft, pal.steelRight, edgePen);
        break;
    }
    case CadIconId::AnalyzeSection: {
        p.setBrush(pal.steelTop);
        p.setPen(edgePen);
        p.drawRect(7, 5, 18, 5);
        p.drawRect(14, 10, 4, 12);
        p.drawRect(7, 22, 18, 5);
        p.setPen(orangePen);
        p.drawLine(3, 16, 29, 16);
        break;
    }
    case CadIconId::AppLogo:
        BrandArt::paintEmblem(p, QRectF(0, 0, 32, 32), BrandArt::Style::Full, darkTheme);
        break;
    case CadIconId::FileNew: {
        drawDocumentSheet(p, pal, QString(), QColor());
        p.setPen(QPen(pal.greenOk, 2.4, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(QPointF(16, 13), QPointF(16, 23));
        p.drawLine(QPointF(11, 18), QPointF(21, 18));
        break;
    }
    case CadIconId::FileOpen: {
        QPainterPath back;
        back.moveTo(4, 9);
        back.lineTo(12, 9);
        back.lineTo(14.5, 11.5);
        back.lineTo(26, 11.5);
        back.lineTo(26, 26);
        back.lineTo(4, 26);
        back.closeSubpath();
        p.setPen(edgePen);
        p.setBrush(pal.orangeLight);
        p.drawPath(back);

        QPolygonF flap{QPointF(4, 26), QPointF(8, 15), QPointF(29, 15), QPointF(25.5, 26)};
        p.setBrush(pal.orangeActive);
        p.drawPolygon(flap);
        break;
    }
    case CadIconId::FileSave: {
        p.setPen(edgePen);
        p.setBrush(pal.steelLeft);
        p.drawRoundedRect(QRectF(5, 4, 22, 24), 2.5, 2.5);
        p.setBrush(pal.paperBg);
        p.drawRect(QRectF(9, 4, 13, 8));
        p.drawRect(QRectF(8, 16, 16, 12));
        p.setBrush(pal.orangeActive);
        p.drawRect(QRectF(17, 5.5, 3, 5));
        break;
    }
    case CadIconId::ImportMesh:
    case CadIconId::ExportStep:
        drawDocumentSheet(p, pal, QStringLiteral("STEP"), QColor("#4A4E48"));
        break;
    case CadIconId::SmdLaserDxf:
    case CadIconId::ExportDxf:
        drawDocumentSheet(p, pal, QStringLiteral("DXF"), QColor("#D97706"));
        break;
    case CadIconId::ExportPdf:
        drawDocumentSheet(p, pal, QStringLiteral("PDF"), QColor("#DC2626"));
        break;
    case CadIconId::Undo: {
        QPainterPath arc;
        arc.moveTo(11, 11);
        arc.cubicTo(24, 9, 27, 23, 14, 25);
        p.setPen(QPen(pal.tealCurve, 2.6, Qt::SolidLine, Qt::RoundCap));
        p.setBrush(Qt::NoBrush);
        p.drawPath(arc);
        drawArrow(p, QPointF(14, 11), QPointF(6.5, 11), pal.tealCurve, 2.4, 6.0);
        break;
    }
    case CadIconId::Redo: {
        QPainterPath arc;
        arc.moveTo(21, 11);
        arc.cubicTo(8, 9, 5, 23, 18, 25);
        p.setPen(QPen(pal.tealCurve, 2.6, Qt::SolidLine, Qt::RoundCap));
        p.setBrush(Qt::NoBrush);
        p.drawPath(arc);
        drawArrow(p, QPointF(18, 11), QPointF(25.5, 11), pal.tealCurve, 2.4, 6.0);
        break;
    }
    case CadIconId::CommandFinder: {
        p.setPen(QPen(pal.tealCurve, 2.5));
        p.setBrush(pal.paperBg);
        p.drawEllipse(QPointF(13.5, 13.5), 7.5, 7.5);
        p.setPen(QPen(pal.orangeActive, 3.2, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(QPointF(19.2, 19.2), QPointF(27.0, 27.0));
        break;
    }
    case CadIconId::SmdPreferences:
    case CadIconId::Preferences:
    case CadIconId::ThemeSwitch: {
        p.setPen(edgePen);
        p.setBrush(pal.orangeLight);
        p.drawEllipse(QPointF(16, 16), 10, 10);
        QPainterPath half;
        half.moveTo(16, 6);
        half.arcTo(QRectF(6, 6, 20, 20), 90, -180);
        half.closeSubpath();
        p.setBrush(pal.steelRight);
        p.drawPath(half);
        break;
    }
    case CadIconId::JournalMacro: {
        drawDocumentSheet(p, pal, QString(), QColor());
        QPolygonF play{QPointF(12, 12), QPointF(22, 17.5), QPointF(12, 23)};
        p.setPen(Qt::NoPen);
        p.setBrush(pal.orangeActive);
        p.drawPolygon(play);
        break;
    }

    // --- Workbenches ---
    case CadIconId::AppGateway: {
        p.setPen(edgePen);
        p.setBrush(pal.steelTop);
        p.drawRect(QRectF(4, 4, 10, 10));
        p.setBrush(pal.orangeLight);
        p.drawRect(QRectF(18, 4, 10, 10));
        p.setBrush(pal.steelLeft);
        p.drawRect(QRectF(4, 18, 10, 10));
        p.setBrush(pal.tealCurve);
        p.drawRect(QRectF(18, 18, 10, 10));
        break;
    }
    case CadIconId::AppModeling:
    case CadIconId::Block: {
        drawIsoBox(p, 16, 16.5, 10.5, 6.0, 11.5, pal.steelTop, pal.steelLeft, pal.steelRight, edgePen);
        if (id == CadIconId::AppModeling) {
            drawIsoCylinder(p, 16, 8.2, 4.6, 2.5, 4.2, pal.orangeLight, pal.orangeActive, pal.orangeActive, thinPen);
        }
        break;
    }
    case CadIconId::AppSketch:
    case CadIconId::SketchCreate: {
        p.setPen(QPen(pal.subtleGrid, 0.9, Qt::DotLine));
        for (int g = 7; g <= 25; g += 6) {
            p.drawLine(QPointF(5, g), QPointF(27, g));
            p.drawLine(QPointF(g, 5), QPointF(g, 27));
        }
        p.setPen(curvePen);
        p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(7, 10, 14, 13));
        p.setPen(orangePen);
        p.drawEllipse(QPointF(21, 12), 5.5, 5.5);
        drawVertexDot(p, QPointF(7, 10), pal.orangeLight, pal.outline);
        drawVertexDot(p, QPointF(21, 23), pal.orangeLight, pal.outline);
        break;
    }
    case CadIconId::AppSurface:
    case CadIconId::SurfCurveMesh:
    case CadIconId::SurfPoleEdit:
    case CadIconId::SurfThroughCurves: {
        QPainterPath srf;
        srf.moveTo(4, 21);
        srf.cubicTo(10, 9, 18, 11, 28, 7);
        srf.lineTo(27, 22);
        srf.cubicTo(19, 27, 12, 23, 4, 21);
        QLinearGradient g(4, 7, 28, 25);
        g.setColorAt(0.0, pal.steelTop);
        g.setColorAt(0.6, pal.tealCurve);
        g.setColorAt(1.0, pal.orangeLight);
        p.setPen(edgePen);
        p.setBrush(g);
        p.drawPath(srf);
        break;
    }
    case CadIconId::AppSheetMetal:
    case CadIconId::SmdSketchBend:
    case CadIconId::SmdFlange: {
        QPolygonF base{QPointF(5, 22), QPointF(18, 27), QPointF(28, 21), QPointF(15, 16)};
        QPolygonF wall{QPointF(18, 27), QPointF(28, 21), QPointF(28, 8), QPointF(18, 14)};
        p.setPen(edgePen);
        p.setBrush(pal.steelLeft);
        p.drawPolygon(base);
        p.setBrush(pal.orangeLight);
        p.drawPolygon(wall);
        drawArrow(p, QPointF(14, 14), QPointF(19, 7), pal.orangeActive, 2.0, 4.8);
        break;
    }
    case CadIconId::AppAssembly: {
        drawIsoBox(p, 11.5, 19.0, 6.5, 3.8, 7.0, pal.steelTop, pal.steelLeft, pal.steelRight, thinPen);
        drawIsoBox(p, 20.5, 13.5, 6.5, 3.8, 7.0, pal.orangeLight, pal.orangeActive, QColor("#B45309"), thinPen);
        break;
    }
    case CadIconId::AppPmi:
    case CadIconId::PmiDimension: {
        drawIsoBox(p, 14, 19, 8.0, 4.5, 8.0, pal.steelTop, pal.steelLeft, pal.steelRight, thinPen);
        p.setPen(QPen(pal.orangeActive, 1.6));
        p.drawLine(QPointF(6, 11), QPointF(6, 5));
        p.drawLine(QPointF(22, 11), QPointF(22, 5));
        drawArrow(p, QPointF(14, 7), QPointF(6.5, 7), pal.orangeActive, 1.5, 3.8);
        drawArrow(p, QPointF(14, 7), QPointF(21.5, 7), pal.orangeActive, 1.5, 3.8);
        break;
    }
    case CadIconId::AppDrafting:
    case CadIconId::DraftThreeViewAuto: {
        drawDrawingSheetFrame(p, pal);
        p.setPen(QPen(pal.tealCurve, 1.4));
        p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(6.5, 15.5, 8.0, 7.5)); // Front
        p.drawRect(QRectF(6.5, 8.0, 8.0, 5.0));  // Top
        p.drawRect(QRectF(17.0, 15.5, 5.5, 7.5)); // Right
        break;
    }

    // --- Sketch Tools ---
    case CadIconId::SketchFinish: {
        p.setPen(Qt::NoPen);
        p.setBrush(pal.greenOk);
        p.drawEllipse(QPointF(16, 16), 12, 12);
        QPainterPath chk;
        chk.moveTo(9.5, 16.5);
        chk.lineTo(14.2, 21.2);
        chk.lineTo(23.0, 11.2);
        p.setPen(QPen(Qt::white, 3.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.setBrush(Qt::NoBrush);
        p.drawPath(chk);
        break;
    }
    case CadIconId::SketchProfile: {
        QPainterPath prof;
        prof.moveTo(5, 24);
        prof.lineTo(13, 8);
        prof.lineTo(21, 14);
        prof.arcTo(QRectF(18, 12, 9, 11), 90, -180);
        p.setPen(curvePen);
        p.setBrush(Qt::NoBrush);
        p.drawPath(prof);
        drawVertexDot(p, QPointF(5, 24), pal.orangeActive, pal.outline);
        drawVertexDot(p, QPointF(13, 8), pal.orangeLight, pal.outline);
        drawVertexDot(p, QPointF(21, 14), pal.orangeLight, pal.outline);
        break;
    }
    case CadIconId::SketchLine: {
        p.setPen(curvePen);
        p.drawLine(QPointF(6, 25), QPointF(26, 7));
        drawVertexDot(p, QPointF(6, 25), pal.orangeActive, pal.outline);
        drawVertexDot(p, QPointF(26, 7), pal.orangeActive, pal.outline);
        break;
    }
    case CadIconId::SketchCircle: {
        p.setPen(curvePen);
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPointF(16, 16), 10.5, 10.5);
        drawVertexDot(p, QPointF(16, 16), pal.orangeActive, pal.outline);
        break;
    }
    case CadIconId::SketchEllipse:
        p.setPen(QPen(pal.tealCurve, 2.5));
        p.save();
        p.translate(16, 16);
        p.rotate(-28);
        p.drawEllipse(QRectF(-12, -7, 24, 14));
        p.restore();
        break;
    case CadIconId::SketchPoint:
        drawVertexDot(p, QPointF(16, 16), pal.orangeLight, pal.outline);
        break;
    case CadIconId::SketchReference:
        p.setPen(QPen(pal.tealCurve, 2.4, Qt::DashLine));
        p.drawLine(QPointF(4, 25), QPointF(28, 7));
        break;
    case CadIconId::TextEmboss:
        p.setPen(QPen(pal.tealCurve, 3.0));
        p.drawLine(QPointF(6, 8), QPointF(26, 8));
        p.drawLine(QPointF(16, 8), QPointF(16, 26));
        break;
    case CadIconId::SyncAngularDim:
    case CadIconId::CurveLineArc:
    case CadIconId::SketchArc: {
        QPainterPath arc;
        arc.moveTo(6, 23);
        arc.arcTo(QRectF(5, 6, 22, 22), 200, -145);
        p.setPen(curvePen);
        p.setBrush(Qt::NoBrush);
        p.drawPath(arc);
        drawVertexDot(p, QPointF(6, 23), pal.orangeActive, pal.outline);
        drawVertexDot(p, QPointF(16, 6), pal.orangeLight, pal.outline);
        drawVertexDot(p, QPointF(26, 18), pal.orangeActive, pal.outline);
        break;
    }
    case CadIconId::SketchRect: {
        p.setPen(curvePen);
        p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(6, 8, 20, 16));
        drawVertexDot(p, QPointF(6, 8), pal.orangeActive, pal.outline);
        drawVertexDot(p, QPointF(26, 24), pal.orangeActive, pal.outline);
        break;
    }
    case CadIconId::SketchSlot: {
        p.setPen(curvePen);
        p.setBrush(Qt::NoBrush);
        p.drawRoundedRect(QRectF(4.5, 10.5, 23.0, 11.0), 5.5, 5.5);
        p.setPen(QPen(pal.orangeActive, 1.2, Qt::DashLine));
        p.drawLine(QPointF(10, 16), QPointF(22, 16));
        drawVertexDot(p, QPointF(10, 16), pal.orangeActive, pal.outline);
        drawVertexDot(p, QPointF(22, 16), pal.orangeActive, pal.outline);
        break;
    }
    case CadIconId::SketchPolygon: {
        QPolygonF hex;
        for (int i = 0; i < 6; ++i) {
            const double a = i * 3.141592653589793 / 3.0;
            hex << QPointF(16.0 + 10.5 * std::cos(a), 16.0 + 10.5 * std::sin(a));
        }
        p.setPen(curvePen);
        p.setBrush(Qt::NoBrush);
        p.drawPolygon(hex);
        drawVertexDot(p, QPointF(16, 16), pal.orangeActive, pal.outline);
        break;
    }
    case CadIconId::SketchSpline:
    case CadIconId::CurveLaw:
    case CadIconId::Curve3DSpline: {
        QPainterPath sp;
        sp.moveTo(4, 24);
        sp.cubicTo(10, 4, 21, 28, 28, 8);
        p.setPen(curvePen);
        p.setBrush(Qt::NoBrush);
        p.drawPath(sp);
        drawVertexDot(p, QPointF(4, 24), pal.orangeActive, pal.outline);
        drawVertexDot(p, QPointF(12, 12), pal.orangeLight, pal.outline);
        drawVertexDot(p, QPointF(20, 20), pal.orangeLight, pal.outline);
        drawVertexDot(p, QPointF(28, 8), pal.orangeActive, pal.outline);
        break;
    }
    case CadIconId::SketchQuickTrim: {
        p.setPen(curvePen);
        p.drawLine(QPointF(5, 23), QPointF(16, 15));
        p.drawLine(QPointF(9, 7), QPointF(23, 27));
        p.setPen(QPen(pal.redAlert, 2.2, Qt::DashLine));
        p.drawLine(QPointF(16, 15), QPointF(27, 7));
        p.setPen(QPen(pal.orangeActive, 2.4, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(QPointF(20, 7), QPointF(26, 13));
        p.drawLine(QPointF(26, 7), QPointF(20, 13));
        break;
    }
    case CadIconId::SketchFillet: {
        p.setPen(QPen(pal.subtleGrid, 1.3, Qt::DashLine));
        p.drawLine(QPointF(7, 7), QPointF(7, 17));
        p.drawLine(QPointF(7, 7), QPointF(17, 7));
        p.setPen(curvePen);
        p.drawLine(QPointF(7, 17), QPointF(7, 27));
        p.drawLine(QPointF(17, 7), QPointF(27, 7));
        QPainterPath fArc;
        fArc.moveTo(7, 17);
        fArc.arcTo(QRectF(7, 7, 20, 20), 180, -90);
        p.setPen(orangePen);
        p.setBrush(Qt::NoBrush);
        p.drawPath(fArc);
        break;
    }
    case CadIconId::SketchOffset: {
        QPainterPath c1;
        c1.moveTo(6, 25);
        c1.lineTo(15, 11);
        c1.lineTo(27, 11);
        QPainterPath c2;
        c2.moveTo(11, 27);
        c2.lineTo(18, 16);
        c2.lineTo(27, 16);
        p.setPen(curvePen);
        p.setBrush(Qt::NoBrush);
        p.drawPath(c1);
        p.setPen(orangePen);
        p.drawPath(c2);
        break;
    }
    case CadIconId::SketchMirror: {
        p.setPen(QPen(pal.orangeActive, 1.6, Qt::DashDotLine));
        p.drawLine(QPointF(16, 4), QPointF(16, 28));
        QPolygonF leftTri{QPointF(5, 23), QPointF(13, 9), QPointF(13, 23)};
        QPolygonF rightTri{QPointF(27, 23), QPointF(19, 9), QPointF(19, 23)};
        p.setPen(curvePen);
        p.setBrush(Qt::NoBrush);
        p.drawPolygon(leftTri);
        p.setPen(orangePen);
        p.drawPolygon(rightTri);
        break;
    }
    case CadIconId::CurveProject:
    case CadIconId::SketchProject: {
        drawIsoBox(p, 16, 12, 8.0, 4.2, 6.0, pal.steelTop, pal.steelLeft, pal.steelRight, thinPen);
        p.setPen(orangePen);
        p.setBrush(Qt::NoBrush);
        p.drawPolygon(QPolygonF{QPointF(8, 25), QPointF(16, 29), QPointF(24, 25), QPointF(16, 21)});
        drawArrow(p, QPointF(16, 16), QPointF(16, 23), pal.orangeActive, 1.8, 4.2);
        break;
    }
    case CadIconId::SyncRelation:
    case CadIconId::SketchConstraint: {
        p.setPen(curvePen);
        p.drawLine(QPointF(6, 24), QPointF(26, 24));
        p.setPen(orangePen);
        p.drawLine(QPointF(16, 24), QPointF(16, 7));
        p.setPen(QPen(pal.orangeActive, 1.4));
        p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(16, 19, 5, 5));
        break;
    }
    case CadIconId::SketchDimension:
    case CadIconId::SyncLinearDim:
    case CadIconId::DraftSmartDim: {
        p.setPen(curvePen);
        p.drawLine(QPointF(6, 24), QPointF(26, 24));
        p.setPen(QPen(pal.orangeActive, 1.4));
        p.drawLine(QPointF(6, 24), QPointF(6, 9));
        p.drawLine(QPointF(26, 24), QPointF(26, 9));
        drawArrow(p, QPointF(16, 12), QPointF(6.5, 12), pal.orangeActive, 1.6, 4.2);
        drawArrow(p, QPointF(16, 12), QPointF(25.5, 12), pal.orangeActive, 1.6, 4.2);
        break;
    }

    // --- Solid Modeling & Datums ---
    case CadIconId::Extrude: {
        drawIsoBox(p, 16, 18.5, 9.5, 5.2, 8.5, pal.orangeLight, pal.steelLeft, pal.steelRight, edgePen);
        p.setPen(QPen(pal.tealCurve, 2.0));
        p.setBrush(Qt::NoBrush);
        p.drawPolygon(QPolygonF{QPointF(6.5, 22.8), QPointF(16, 28.0), QPointF(25.5, 22.8)});
        drawArrow(p, QPointF(16, 15.5), QPointF(16, 3.5), pal.orangeActive, 2.5, 5.8);
        break;
    }
    case CadIconId::Revolve: {
        p.setPen(QPen(pal.tealCurve, 1.5, Qt::DashDotLine));
        p.drawLine(QPointF(16, 3), QPointF(16, 29));
        drawIsoCylinder(p, 16, 11.5, 8.5, 4.2, 11.5, pal.steelTop, pal.steelLeft, pal.steelRight, edgePen);
        QPainterPath revArc;
        revArc.moveTo(8, 8);
        revArc.arcTo(QRectF(6, 4, 20, 9), 165, -210);
        p.setPen(orangePen);
        p.setBrush(Qt::NoBrush);
        p.drawPath(revArc);
        drawArrow(p, QPointF(9, 10), QPointF(6.5, 7.0), pal.orangeActive, 2.0, 4.8);
        break;
    }
    case CadIconId::SurfSweptGuides:
    case CadIconId::Sweep: {
        QPainterPath spine;
        spine.moveTo(6, 25);
        spine.cubicTo(8, 12, 18, 18, 26, 7);
        p.setPen(QPen(pal.steelLeft, 6.5, Qt::SolidLine, Qt::RoundCap));
        p.setBrush(Qt::NoBrush);
        p.drawPath(spine);
        p.setPen(orangePen);
        p.drawPath(spine);
        p.setBrush(pal.orangeLight);
        p.drawEllipse(QPointF(6, 25), 3.6, 2.4);
        break;
    }
    case CadIconId::Tube: {
        QPainterPath tubePath;
        tubePath.moveTo(6, 24);
        tubePath.cubicTo(6, 10, 20, 10, 26, 10);
        p.setPen(QPen(pal.steelRight, 8.0, Qt::SolidLine, Qt::RoundCap));
        p.setBrush(Qt::NoBrush);
        p.drawPath(tubePath);
        p.setPen(QPen(pal.steelTop, 4.5, Qt::SolidLine, Qt::RoundCap));
        p.drawPath(tubePath);
        p.setPen(edgePen);
        p.setBrush(pal.orangeActive);
        p.drawEllipse(QPointF(6, 24), 4.0, 2.3);
        break;
    }
    case CadIconId::Loft: {
        QPolygonF bot{QPointF(5, 25), QPointF(16, 29), QPointF(27, 25), QPointF(16, 21)};
        QLinearGradient g(8, 7, 24, 26);
        g.setColorAt(0.0, pal.orangeLight);
        g.setColorAt(1.0, pal.steelLeft);
        QPainterPath body;
        body.moveTo(5, 25);
        body.lineTo(10, 9);
        body.lineTo(22, 9);
        body.lineTo(27, 25);
        body.closeSubpath();
        p.setPen(edgePen);
        p.setBrush(g);
        p.drawPath(body);
        p.setBrush(pal.steelRight);
        p.drawPolygon(bot);
        p.setPen(orangePen);
        p.setBrush(pal.orangeLight);
        p.drawEllipse(QPointF(16, 9), 6.0, 3.0);
        break;
    }
    case CadIconId::Hole: {
        drawIsoBox(p, 16, 17, 10.5, 5.8, 10.5, pal.steelTop, pal.steelLeft, pal.steelRight, edgePen);
        p.setPen(QPen(pal.orangeActive, 1.6));
        p.setBrush(pal.orangeActive);
        p.drawEllipse(QPointF(16, 11.5), 4.4, 2.4);
        p.setPen(QPen(pal.orangeLight, 1.3, Qt::DashLine));
        p.drawLine(QPointF(11.6, 11.5), QPointF(11.6, 22.0));
        p.drawLine(QPointF(20.4, 11.5), QPointF(20.4, 22.0));
        break;
    }
    case CadIconId::Thread: {
        drawIsoCylinder(p, 16, 7.5, 7.5, 3.5, 17.5, pal.steelTop, pal.steelLeft, pal.steelRight, edgePen);
        p.setPen(QPen(pal.orangeActive, 1.8));
        for (int y = 12; y <= 22; y += 3) {
            p.drawArc(QRectF(8.5, y - 2.0, 15.0, 5.0), 190 * 16, 160 * 16);
        }
        break;
    }
    case CadIconId::EdgeBlend: {
        drawIsoBox(p, 16, 17, 10.0, 5.6, 10.5, pal.steelTop, pal.steelLeft, pal.steelRight, edgePen);
        QPainterPath blendStrip;
        blendStrip.moveTo(16, 17.4);
        blendStrip.quadTo(21.5, 15.5, 26, 11.8);
        blendStrip.lineTo(26, 14.5);
        blendStrip.quadTo(21.5, 18.2, 16, 20.2);
        blendStrip.closeSubpath();
        p.setPen(QPen(pal.orangeActive, 1.2));
        p.setBrush(pal.orangeActive);
        p.drawPath(blendStrip);
        break;
    }
    case CadIconId::SyncResizeChamfer:
    case CadIconId::SmdClosedCorner:
    case CadIconId::Chamfer: {
        drawIsoBox(p, 16, 17, 10.0, 5.6, 10.5, pal.steelTop, pal.steelLeft, pal.steelRight, edgePen);
        QPolygonF bevel{QPointF(6, 11.8), QPointF(16, 17.4), QPointF(16, 20.4), QPointF(6, 14.8)};
        p.setPen(QPen(pal.orangeActive, 1.2));
        p.setBrush(pal.orangeActive);
        p.drawPolygon(bevel);
        break;
    }
    case CadIconId::Shell: {
        drawIsoBox(p, 16, 17, 10.5, 5.8, 10.5, pal.orangeLight, pal.steelLeft, pal.steelRight, edgePen);
        QPolygonF cavity{QPointF(16, 8.2), QPointF(23.0, 11.8), QPointF(16, 15.4), QPointF(9.0, 11.8)};
        p.setPen(edgePen);
        p.setBrush(pal.steelRight.darker(130));
        p.drawPolygon(cavity);
        break;
    }
    case CadIconId::SyncRadiateFace:
    case CadIconId::Draft: {
        QPolygonF front{QPointF(6, 25), QPointF(16, 29), QPointF(16, 14), QPointF(9, 10)};
        QPolygonF right{QPointF(16, 29), QPointF(26, 25), QPointF(23, 10), QPointF(16, 14)};
        QPolygonF top{QPointF(9, 10), QPointF(16, 6.5), QPointF(23, 10), QPointF(16, 14)};
        p.setPen(edgePen);
        p.setBrush(pal.steelLeft);
        p.drawPolygon(front);
        p.setBrush(pal.orangeActive);
        p.drawPolygon(right);
        p.setBrush(pal.steelTop);
        p.drawPolygon(top);
        break;
    }
    case CadIconId::Rib: {
        QPolygonF lWall{QPointF(6, 7), QPointF(11, 7), QPointF(11, 22), QPointF(26, 22), QPointF(26, 27), QPointF(6, 27)};
        QPolygonF gusset{QPointF(11, 9), QPointF(24, 22), QPointF(11, 22)};
        p.setPen(edgePen);
        p.setBrush(pal.steelLeft);
        p.drawPolygon(lWall);
        p.setBrush(pal.orangeActive);
        p.drawPolygon(gusset);
        break;
    }
    case CadIconId::Cylinder: {
        drawIsoCylinder(p, 16, 8.0, 8.5, 4.2, 16.0, pal.steelTop, pal.steelLeft, pal.steelRight, edgePen);
        break;
    }
    case CadIconId::Cone: {
        QPainterPath cone;
        cone.moveTo(16, 5);
        cone.lineTo(7, 23);
        cone.arcTo(QRectF(7, 19, 18, 8), 180, 180);
        cone.closeSubpath();
        QLinearGradient g(7, 15, 25, 15);
        g.setColorAt(0.0, pal.steelTop);
        g.setColorAt(1.0, pal.steelRight);
        p.setPen(edgePen);
        p.setBrush(g);
        p.drawPath(cone);
        break;
    }
    case CadIconId::Sphere: {
        QRadialGradient rg(QPointF(12.5, 11.5), 13.0);
        rg.setColorAt(0.0, Qt::white);
        rg.setColorAt(0.35, pal.steelTop);
        rg.setColorAt(1.0, pal.steelRight);
        p.setPen(edgePen);
        p.setBrush(rg);
        p.drawEllipse(QPointF(16, 16), 11.0, 11.0);
        break;
    }
    case CadIconId::BoolUnite: {
        p.setPen(edgePen);
        p.setBrush(pal.orangeLight);
        p.drawEllipse(QPointF(12.5, 16), 8.0, 8.0);
        p.drawEllipse(QPointF(19.5, 16), 8.0, 8.0);
        break;
    }
    case CadIconId::BoolSubtract: {
        p.setPen(edgePen);
        p.setBrush(pal.steelLeft);
        p.drawEllipse(QPointF(12.5, 16), 8.2, 8.2);
        p.setPen(QPen(pal.orangeActive, 1.8, Qt::DashLine));
        p.setBrush(pal.paperBg);
        p.drawEllipse(QPointF(20.0, 14.5), 7.2, 7.2);
        break;
    }
    case CadIconId::BoolIntersect: {
        p.setPen(QPen(pal.subtleGrid, 1.2, Qt::DashLine));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPointF(12.5, 16), 8.2, 8.2);
        p.drawEllipse(QPointF(19.5, 16), 8.2, 8.2);
        QPainterPath a, b;
        a.addEllipse(QPointF(12.5, 16), 8.2, 8.2);
        b.addEllipse(QPointF(19.5, 16), 8.2, 8.2);
        p.setPen(edgePen);
        p.setBrush(pal.orangeActive);
        p.drawPath(a.intersected(b));
        break;
    }
    case CadIconId::SplitBody: {
        drawIsoBox(p, 16, 17, 9.5, 5.2, 9.5, pal.steelTop, pal.steelLeft, pal.steelRight, thinPen);
        p.setPen(QPen(pal.orangeActive, 2.4));
        p.drawLine(QPointF(5, 8), QPointF(27, 25));
        break;
    }
    case CadIconId::PatternLinear: {
        for (int r = 0; r < 2; ++r) {
            for (int c = 0; c < 3; ++c) {
                p.setPen(thinPen);
                p.setBrush((r == 0 && c == 0) ? pal.orangeActive : pal.steelLeft);
                p.drawRect(QRectF(5 + c * 8, 7 + r * 10, 6, 6));
            }
        }
        break;
    }
    case CadIconId::SyncPatternFace:
    case CadIconId::PatternCircular: {
        p.setPen(QPen(pal.subtleGrid, 1.0, Qt::DashLine));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPointF(16, 16), 9.5, 9.5);
        for (int i = 0; i < 6; ++i) {
            const double a = i * 3.141592653589793 / 3.0 - 1.5708;
            const QPointF pt(16.0 + 9.5 * std::cos(a), 16.0 + 9.5 * std::sin(a));
            p.setPen(thinPen);
            p.setBrush(i == 0 ? pal.orangeActive : pal.steelLeft);
            p.drawEllipse(pt, 2.8, 2.8);
        }
        break;
    }
    case CadIconId::SyncMirrorFace:
    case CadIconId::MirrorBody: {
        p.setPen(QPen(pal.orangeActive, 1.6, Qt::DashDotLine));
        p.drawLine(QPointF(16, 3), QPointF(16, 29));
        drawIsoBox(p, 9.2, 17.5, 5.2, 3.0, 7.5, pal.steelTop, pal.steelLeft, pal.steelRight, thinPen);
        drawIsoBox(p, 22.8, 17.5, 5.2, 3.0, 7.5, pal.orangeLight, pal.orangeActive, QColor("#B45309"), thinPen);
        break;
    }
    case CadIconId::WcsTriad:
    case CadIconId::DatumCsys: {
        const auto axes = ds::palette(darkTheme ? ThemeMode::HorizonDark : ThemeMode::HorizonLight);
        const QPointF o(13, 19);
        drawArrow(p, o, QPointF(27, 23), axes.axisX, 2.2, 5.0);
        drawArrow(p, o, QPointF(5, 25), axes.axisY, 2.2, 5.0);
        drawArrow(p, o, QPointF(13, 5), axes.axisZ, 2.2, 5.0);
        drawVertexDot(p, o, pal.orangeLight, pal.outline);
        break;
    }
    case CadIconId::SurfBoundedPlane:
    case CadIconId::DatumPlane: {
        QPolygonF pl{QPointF(5, 19), QPointF(17, 26), QPointF(27, 13), QPointF(15, 6)};
        QColor fill = pal.tealCurve;
        fill.setAlpha(95);
        p.setPen(QPen(pal.tealCurve, 1.7));
        p.setBrush(fill);
        p.drawPolygon(pl);
        break;
    }
    case CadIconId::DatumAxis: {
        p.setPen(QPen(pal.tealCurve, 2.2, Qt::DashDotLine));
        p.drawLine(QPointF(6, 26), QPointF(26, 6));
        drawArrow(p, QPointF(21, 11), QPointF(26.5, 5.5), pal.orangeActive, 2.0, 5.0);
        break;
    }

    // --- Synchronous Modeling (ADM) ---
    case CadIconId::SyncMoveFace: {
        drawIsoBox(p, 14, 17.5, 8.5, 4.8, 9.0, pal.steelTop, pal.steelLeft, pal.orangeActive, edgePen);
        drawArrow(p, QPointF(19, 17), QPointF(29, 13), pal.orangeActive, 2.3, 5.2);
        break;
    }
    case CadIconId::SyncReplaceFace:
    case CadIconId::SyncPullFace: {
        drawIsoBox(p, 16, 19, 9.0, 5.0, 8.5, pal.orangeActive, pal.steelLeft, pal.steelRight, edgePen);
        drawArrow(p, QPointF(16, 13), QPointF(16, 4), pal.orangeActive, 2.4, 5.4);
        break;
    }
    case CadIconId::SyncOptimizeBody:
    case CadIconId::SyncDeleteFace: {
        drawIsoBox(p, 16, 17, 9.5, 5.2, 9.5, pal.steelTop, pal.steelLeft, pal.steelRight, edgePen);
        p.setPen(QPen(pal.redAlert, 2.6, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(QPointF(18, 15), QPointF(25, 22));
        p.drawLine(QPointF(25, 15), QPointF(18, 22));
        break;
    }
    case CadIconId::SyncResizeBlend: {
        drawIsoBox(p, 16, 17.5, 9.5, 5.2, 9.5, pal.steelTop, pal.steelLeft, pal.steelRight, thinPen);
        p.setPen(QPen(pal.orangeActive, 2.8));
        p.drawArc(QRectF(13, 9, 12, 12), 0, 120 * 16);
        drawArrow(p, QPointF(21, 12), QPointF(27, 6), pal.orangeActive, 1.8, 4.5);
        break;
    }
    case CadIconId::SyncRadialDim:
    case CadIconId::SyncResizeFace: {
        drawIsoCylinder(p, 16, 9, 7.0, 3.5, 14.0, pal.orangeLight, pal.orangeActive, QColor("#B45309"), edgePen);
        drawArrow(p, QPointF(9, 16), QPointF(3, 16), pal.tealCurve, 1.8, 4.2);
        drawArrow(p, QPointF(23, 16), QPointF(29, 16), pal.tealCurve, 1.8, 4.2);
        break;
    }

    // --- Curves & Surfaces ---
    case CadIconId::CurveWrap:
    case CadIconId::CurveHelix: {
        QPainterPath hx;
        hx.moveTo(9, 26);
        for (int i = 1; i <= 40; ++i) {
            const double t = i / 40.0;
            const double ang = t * 3.0 * 2.0 * 3.141592653589793;
            hx.lineTo(16.0 + 8.5 * std::cos(ang), 26.0 - t * 21.0 + 2.2 * std::sin(ang));
        }
        p.setPen(curvePen);
        p.setBrush(Qt::NoBrush);
        p.drawPath(hx);
        break;
    }
    case CadIconId::CurveComposite:
    case CadIconId::CurveBridge: {
        p.setPen(curvePen);
        p.drawLine(QPointF(4, 25), QPointF(10, 13));
        p.drawLine(QPointF(22, 13), QPointF(28, 25));
        QPainterPath br;
        br.moveTo(10, 13);
        br.cubicTo(13, 6, 19, 6, 22, 13);
        p.setPen(orangePen);
        p.setBrush(Qt::NoBrush);
        p.drawPath(br);
        break;
    }
    case CadIconId::CurveCombinedProj:
    case CadIconId::CurveIntersect: {
        p.setPen(thinPen);
        p.setBrush(pal.steelLeft);
        p.drawPolygon(QPolygonF{QPointF(4, 20), QPointF(18, 27), QPointF(28, 15), QPointF(14, 8)});
        p.setBrush(pal.steelTop);
        p.drawPolygon(QPolygonF{QPointF(9, 6), QPointF(23, 6), QPointF(23, 25), QPointF(9, 25)});
        p.setPen(QPen(pal.orangeActive, 2.8));
        p.drawLine(QPointF(9, 13), QPointF(23, 20));
        break;
    }
    case CadIconId::SurfBridge:
    case CadIconId::SurfRuled: {
        p.setPen(edgePen);
        p.setBrush(pal.steelTop);
        p.drawPolygon(QPolygonF{QPointF(5, 24), QPointF(9, 8), QPointF(25, 10), QPointF(27, 25)});
        p.setPen(orangePen);
        p.drawLine(QPointF(9, 8), QPointF(25, 10));
        p.drawLine(QPointF(5, 24), QPointF(27, 25));
        break;
    }
    case CadIconId::SurfFillNSided: {
        QPolygonF poly;
        for (int i = 0; i < 5; ++i) {
            const double a = i * 2.0 * 3.141592653589793 / 5.0 - 1.5708;
            poly << QPointF(16.0 + 11.0 * std::cos(a), 16.5 + 11.0 * std::sin(a));
        }
        p.setPen(orangePen);
        p.setBrush(pal.steelTop);
        p.drawPolygon(poly);
        break;
    }
    case CadIconId::SurfExtend:
    case CadIconId::SurfOffset: {
        QPainterPath s1;
        s1.moveTo(5, 23);
        s1.quadTo(16, 15, 27, 23);
        QPainterPath s2;
        s2.moveTo(5, 13);
        s2.quadTo(16, 5, 27, 13);
        p.setPen(curvePen);
        p.setBrush(Qt::NoBrush);
        p.drawPath(s1);
        p.setPen(orangePen);
        p.drawPath(s2);
        drawArrow(p, QPointF(16, 18), QPointF(16, 10), pal.orangeActive, 1.8, 4.2);
        break;
    }
    case CadIconId::SurfUntrim:
    case CadIconId::SurfTrim: {
        p.setPen(edgePen);
        p.setBrush(pal.steelTop);
        p.drawRect(QRectF(5, 7, 22, 18));
        p.setBrush(pal.paperBg);
        p.setPen(orangePen);
        p.drawEllipse(QPointF(19, 16), 5.5, 5.5);
        break;
    }
    case CadIconId::SurfUnsew:
    case CadIconId::SurfSew: {
        p.setPen(edgePen);
        p.setBrush(pal.steelTop);
        p.drawRect(QRectF(4, 7, 12, 18));
        p.setBrush(pal.steelLeft);
        p.drawRect(QRectF(16, 7, 12, 18));
        p.setPen(QPen(pal.orangeActive, 2.0));
        for (int y = 10; y <= 22; y += 4) {
            p.drawLine(QPointF(13, y), QPointF(19, y));
        }
        break;
    }
    case CadIconId::SurfThicken: {
        drawIsoBox(p, 16, 17, 10.5, 5.5, 4.5, pal.orangeLight, pal.orangeActive, pal.steelRight, edgePen);
        drawArrow(p, QPointF(16, 11), QPointF(16, 4), pal.tealCurve, 2.0, 4.5);
        break;
    }

    // --- Sheet Metal ---
    case CadIconId::SmdConvertSolid:
    case CadIconId::SmdTab: {
        drawIsoBox(p, 16, 18, 11.0, 6.0, 3.2, pal.steelTop, pal.orangeActive, pal.steelRight, edgePen);
        break;
    }
    case CadIconId::SmdJog:
    case CadIconId::SmdContourFlange: {
        QPainterPath cf;
        cf.moveTo(5, 23);
        cf.lineTo(5, 11);
        cf.lineTo(17, 11);
        cf.lineTo(22, 23);
        cf.lineTo(28, 23);
        p.setPen(QPen(pal.orangeActive, 3.4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.setBrush(Qt::NoBrush);
        p.drawPath(cf);
        break;
    }
    case CadIconId::SmdHem: {
        QPainterPath hem;
        hem.moveTo(5, 23);
        hem.lineTo(24, 23);
        hem.arcTo(QRectF(20, 13, 8, 10), -90, 180);
        hem.lineTo(13, 13);
        p.setPen(QPen(pal.orangeActive, 3.2, Qt::SolidLine, Qt::RoundCap));
        p.setBrush(Qt::NoBrush);
        p.drawPath(hem);
        break;
    }
    case CadIconId::SmdUnbend: {
        p.setPen(QPen(pal.subtleGrid, 2.2, Qt::DashLine));
        p.drawLine(QPointF(15, 23), QPointF(15, 9));
        p.setPen(QPen(pal.steelLeft, 3.2, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(QPointF(5, 23), QPointF(15, 23));
        p.setPen(QPen(pal.orangeActive, 3.2, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(QPointF(15, 23), QPointF(27, 23));
        drawArrow(p, QPointF(17, 11), QPointF(25, 19), pal.orangeActive, 1.8, 4.5);
        break;
    }
    case CadIconId::SmdCutout: {
        p.setPen(edgePen);
        p.setBrush(pal.steelTop);
        p.drawPolygon(QPolygonF{QPointF(4, 18), QPointF(16, 25), QPointF(28, 18), QPointF(16, 11)});
        p.setPen(orangePen);
        p.setBrush(pal.paperBg);
        p.drawPolygon(QPolygonF{QPointF(12, 18), QPointF(16, 20.5), QPointF(20, 18), QPointF(16, 15.5)});
        break;
    }
    case CadIconId::SmdDimple: {
        p.setPen(QPen(pal.steelLeft, 3.0));
        p.drawLine(QPointF(4, 14), QPointF(10, 14));
        p.drawLine(QPointF(22, 14), QPointF(28, 14));
        p.setPen(QPen(pal.orangeActive, 3.0));
        p.drawLine(QPointF(10, 14), QPointF(12, 22));
        p.drawLine(QPointF(12, 22), QPointF(20, 22));
        p.drawLine(QPointF(20, 22), QPointF(22, 14));
        break;
    }
    case CadIconId::SmdFlatPattern: {
        QPolygonF cross{
            QPointF(11, 4), QPointF(21, 4), QPointF(21, 11), QPointF(28, 11),
            QPointF(28, 21), QPointF(21, 21), QPointF(21, 28), QPointF(11, 28),
            QPointF(11, 21), QPointF(4, 21), QPointF(4, 11), QPointF(11, 11)};
        p.setPen(edgePen);
        p.setBrush(pal.steelTop);
        p.drawPolygon(cross);
        p.setPen(QPen(pal.orangeActive, 1.2, Qt::DashLine));
        p.drawRect(QRectF(11, 11, 10, 10));
        break;
    }

    // --- Assembly & Reuse ---
    case CadIconId::AssyAddComp: {
        drawIsoBox(p, 13, 18, 8.0, 4.5, 8.5, pal.steelTop, pal.steelLeft, pal.steelRight, edgePen);
        p.setPen(Qt::NoPen);
        p.setBrush(pal.greenOk);
        p.drawEllipse(QPointF(23.5, 9.5), 5.5, 5.5);
        p.setPen(QPen(Qt::white, 2.0, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(QPointF(23.5, 6.8), QPointF(23.5, 12.2));
        p.drawLine(QPointF(20.8, 9.5), QPointF(26.2, 9.5));
        break;
    }
    case CadIconId::SyncCopyPasteFace:
    case CadIconId::MoveObject:
    case CadIconId::AssyMoveComp: {
        drawIsoBox(p, 13, 18, 7.0, 4.0, 7.5, pal.steelTop, pal.steelLeft, pal.steelRight, thinPen);
        drawArrow(p, QPointF(16, 12), QPointF(16, 3.5), pal.tealCurve, 2.0, 4.5);
        drawArrow(p, QPointF(19, 17), QPointF(28.5, 17), pal.orangeActive, 2.0, 4.5);
        break;
    }
    case CadIconId::SyncCoplanar:
    case CadIconId::AssyMateTouch: {
        p.setPen(edgePen);
        p.setBrush(pal.steelLeft);
        p.drawRect(QRectF(5, 7, 9, 18));
        p.setBrush(pal.orangeLight);
        p.drawRect(QRectF(18, 7, 9, 18));
        p.setPen(QPen(pal.orangeActive, 2.4));
        p.drawLine(QPointF(14, 7), QPointF(14, 25));
        p.drawLine(QPointF(18, 7), QPointF(18, 25));
        break;
    }
    case CadIconId::SyncCoaxial:
    case CadIconId::AssyMateConcentric: {
        p.setPen(QPen(pal.tealCurve, 2.2));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPointF(16, 16), 10.5, 10.5);
        p.setPen(QPen(pal.orangeActive, 2.2));
        p.drawEllipse(QPointF(16, 16), 5.2, 5.2);
        drawVertexDot(p, QPointF(16, 16), pal.orangeActive, pal.outline);
        break;
    }
    case CadIconId::AssyMateDistance: {
        p.setPen(edgePen);
        p.setBrush(pal.steelLeft);
        p.drawRect(QRectF(4, 8, 6, 16));
        p.setBrush(pal.steelTop);
        p.drawRect(QRectF(22, 8, 6, 16));
        drawArrow(p, QPointF(16, 16), QPointF(10.5, 16), pal.orangeActive, 1.8, 4.0);
        drawArrow(p, QPointF(16, 16), QPointF(21.5, 16), pal.orangeActive, 1.8, 4.0);
        break;
    }
    case CadIconId::AssyExplode: {
        drawIsoBox(p, 16, 16, 5.0, 3.0, 5.0, pal.steelTop, pal.steelLeft, pal.steelRight, thinPen);
        drawArrow(p, QPointF(16, 10), QPointF(16, 3), pal.orangeActive, 1.8, 4.2);
        drawArrow(p, QPointF(10, 20), QPointF(3.5, 25), pal.orangeActive, 1.8, 4.2);
        drawArrow(p, QPointF(22, 20), QPointF(28.5, 25), pal.orangeActive, 1.8, 4.2);
        break;
    }
    case CadIconId::AssyInterference: {
        p.setPen(edgePen);
        p.setBrush(pal.steelLeft);
        p.drawRect(QRectF(5, 8, 13, 13));
        p.setBrush(pal.steelTop);
        p.drawRect(QRectF(14, 12, 13, 13));
        p.setBrush(pal.redAlert);
        p.drawRect(QRectF(14, 12, 4, 9));
        break;
    }
    case CadIconId::ReuseBolt: {
        p.setPen(edgePen);
        p.setBrush(pal.steelTop);
        p.drawPolygon(QPolygonF{QPointF(7, 8), QPointF(11, 5), QPointF(21, 5), QPointF(25, 8), QPointF(25, 12), QPointF(7, 12)});
        p.setBrush(pal.steelLeft);
        p.drawRect(QRectF(12, 12, 8, 16));
        p.setPen(QPen(pal.orangeActive, 1.4));
        for (int y = 16; y <= 25; y += 3) {
            p.drawLine(QPointF(12, y), QPointF(20, y - 1.2));
        }
        break;
    }
    case CadIconId::ReuseNut: {
        QPolygonF hex;
        for (int i = 0; i < 6; ++i) {
            const double a = i * 3.141592653589793 / 3.0;
            hex << QPointF(16.0 + 11.0 * std::cos(a), 16.0 + 11.0 * std::sin(a));
        }
        p.setPen(edgePen);
        p.setBrush(pal.steelTop);
        p.drawPolygon(hex);
        p.setBrush(pal.paperBg);
        p.setPen(orangePen);
        p.drawEllipse(QPointF(16, 16), 5.0, 5.0);
        break;
    }
    case CadIconId::ReuseBearing: {
        p.setPen(edgePen);
        p.setBrush(pal.steelLeft);
        p.drawEllipse(QPointF(16, 16), 11.5, 11.5);
        p.setBrush(pal.paperBg);
        p.drawEllipse(QPointF(16, 16), 8.2, 8.2);
        p.setBrush(pal.steelTop);
        p.drawEllipse(QPointF(16, 16), 5.0, 5.0);
        p.setBrush(pal.paperBg);
        p.drawEllipse(QPointF(16, 16), 2.8, 2.8);
        for (int i = 0; i < 8; ++i) {
            const double a = i * 2.0 * 3.141592653589793 / 8.0;
            p.setPen(Qt::NoPen);
            p.setBrush(pal.orangeActive);
            p.drawEllipse(QPointF(16.0 + 6.6 * std::cos(a), 16.0 + 6.6 * std::sin(a)), 1.45, 1.45);
        }
        break;
    }
    case CadIconId::ReuseGear: {
        QPainterPath gear;
        const int teeth = 8;
        for (int i = 0; i < teeth * 2; ++i) {
            const double r = (i % 2 == 0) ? 12.0 : 9.0;
            const double a1 = (i * 3.141592653589793) / teeth - 0.14;
            const double a2 = (i * 3.141592653589793) / teeth + 0.14;
            const QPointF p1(16.0 + r * std::cos(a1), 16.0 + r * std::sin(a1));
            const QPointF p2(16.0 + r * std::cos(a2), 16.0 + r * std::sin(a2));
            if (i == 0) gear.moveTo(p1);
            else gear.lineTo(p1);
            gear.lineTo(p2);
        }
        gear.closeSubpath();
        p.setPen(edgePen);
        p.setBrush(pal.steelTop);
        p.drawPath(gear);
        p.setBrush(pal.paperBg);
        p.setPen(orangePen);
        p.drawEllipse(QPointF(16, 16), 4.2, 4.2);
        break;
    }

    // --- View, PMI & Analysis ---
    case CadIconId::ViewFit: {
        drawIsoBox(p, 16, 16.5, 6.5, 3.8, 6.5, pal.steelTop, pal.steelLeft, pal.steelRight, thinPen);
        p.setPen(QPen(pal.orangeActive, 2.0));
        p.drawLine(QPointF(4, 10), QPointF(4, 4));  p.drawLine(QPointF(4, 4), QPointF(10, 4));
        p.drawLine(QPointF(28, 10), QPointF(28, 4)); p.drawLine(QPointF(28, 4), QPointF(22, 4));
        p.drawLine(QPointF(4, 22), QPointF(4, 28)); p.drawLine(QPointF(4, 28), QPointF(10, 28));
        p.drawLine(QPointF(28, 22), QPointF(28, 28)); p.drawLine(QPointF(28, 28), QPointF(22, 28));
        break;
    }
    case CadIconId::ViewSection: {
        drawIsoBox(p, 15, 17, 9.5, 5.2, 9.5, pal.steelTop, pal.steelLeft, pal.orangeLight, edgePen);
        p.setPen(QPen(pal.orangeActive, 1.3));
        for (int s = 0; s < 4; ++s) {
            p.drawLine(QPointF(16 + s * 2.2, 22 - s * 1.1), QPointF(19 + s * 2.0, 14 - s * 0.8));
        }
        break;
    }
    case CadIconId::ColorFace:
    case CadIconId::ViewShadedEdges: {
        drawIsoBox(p, 16, 16.5, 10.0, 5.6, 10.5, pal.steelTop, pal.steelLeft, pal.steelRight,
                   QPen(pal.outline, 1.8));
        break;
    }
    case CadIconId::WireframeDimmed:
    case CadIconId::ViewWireframe: {
        p.setPen(QPen(pal.tealCurve, 1.5));
        p.setBrush(Qt::NoBrush);
        p.drawPolygon(QPolygonF{QPointF(16, 5), QPointF(26, 10.5), QPointF(16, 16), QPointF(6, 10.5)});
        p.drawPolygon(QPolygonF{QPointF(16, 17), QPointF(26, 22.5), QPointF(16, 28), QPointF(6, 22.5)});
        p.drawLine(QPointF(6, 10.5), QPointF(6, 22.5));
        p.drawLine(QPointF(16, 16), QPointF(16, 28));
        p.drawLine(QPointF(26, 10.5), QPointF(26, 22.5));
        break;
    }
    case CadIconId::ViewZebra: {
        QPainterPath clipCircle;
        clipCircle.addEllipse(QPointF(16, 16), 11.0, 11.0);
        p.save();
        p.setClipPath(clipCircle);
        p.fillRect(QRectF(4, 4, 24, 24), Qt::white);
        p.setPen(Qt::NoPen);
        p.setBrush(QColor("#1E201D"));
        for (int i = -2; i < 6; ++i) {
            QPolygonF stripe{
                QPointF(2 + i * 6, 4), QPointF(5.2 + i * 6, 4),
                QPointF(11.2 + i * 6, 28), QPointF(8 + i * 6, 28)};
            p.drawPolygon(stripe);
        }
        p.restore();
        p.setPen(edgePen);
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPointF(16, 16), 11.0, 11.0);
        break;
    }
    case CadIconId::Measure: {
        p.save();
        p.translate(16, 16);
        p.rotate(-35);
        p.setPen(edgePen);
        p.setBrush(pal.orangeLight);
        p.drawRect(QRectF(-13, -4.5, 26, 9));
        p.setPen(thinPen);
        for (int x = -10; x <= 10; x += 4) {
            p.drawLine(QPointF(x, -4.5), QPointF(x, (x % 8 == 0) ? 0.5 : -1.5));
        }
        p.restore();
        break;
    }
    case CadIconId::InfoWindow:
    case CadIconId::Expressions: {
        p.setPen(Qt::NoPen);
        p.setBrush(darkTheme ? QColor("#4A4D47") : QColor("#2D302C"));
        p.drawRoundedRect(QRectF(4, 6, 24, 20), 4, 4);
        QFont f(QStringLiteral("Georgia"), 11);
        f.setItalic(true);
        f.setBold(true);
        drawIconLabel(p, QRectF(4, 5, 24, 21), QStringLiteral("fx"), f, Qt::white);
        break;
    }
    case CadIconId::MaterialAssign: {
        QConicalGradient cg(QPointF(16, 16), 45.0);
        cg.setColorAt(0.0, QColor("#EEECE6"));
        cg.setColorAt(0.25, QColor("#6F6B61"));
        cg.setColorAt(0.5, QColor("#F59E0B"));
        cg.setColorAt(0.75, QColor("#A9A598"));
        cg.setColorAt(1.0, QColor("#EEECE6"));
        p.setPen(edgePen);
        p.setBrush(cg);
        p.drawEllipse(QPointF(16, 16), 11.0, 11.0);
        break;
    }
    case CadIconId::ShowHide:
    case CadIconId::Layers: {
        const std::array<QColor, 3> cols{pal.steelRight, pal.steelLeft, pal.orangeLight};
        for (int i = 0; i < 3; ++i) {
            const double y = 21.0 - i * 5.0;
            p.setPen(thinPen);
            p.setBrush(cols[static_cast<std::size_t>(i)]);
            p.drawPolygon(QPolygonF{QPointF(5, y), QPointF(16, y + 5), QPointF(27, y), QPointF(16, y - 5)});
        }
        break;
    }
    case CadIconId::AnalyzeDraft:
    case CadIconId::AnalyzeThickness:
    case CadIconId::AnalyzeCurvature:
    case CadIconId::AnalyzeDeviation: {
        QLinearGradient rainbow(5, 6, 27, 26);
        const auto theme = ds::palette(darkTheme ? ThemeMode::HorizonDark : ThemeMode::HorizonLight);
        rainbow.setColorAt(0.0, darkTheme ? theme.warningBg : theme.accent);
        rainbow.setColorAt(0.125, pal.steelLeft);
        rainbow.setColorAt(0.25, QColor("#2F855A"));
        rainbow.setColorAt(0.5, QColor("#A3C93A"));
        rainbow.setColorAt(0.75, QColor("#EAB308"));
        rainbow.setColorAt(1.0, QColor("#EF4444"));
        p.setPen(edgePen);
        p.setBrush(rainbow);
        if (id == CadIconId::AnalyzeCurvature) {
            p.drawEllipse(QPointF(16, 18), 10.5, 7.5);
            p.setPen(QPen(pal.orangeActive, 1.4));
            for (int x = 8; x <= 24; x += 4) {
                p.drawLine(QPointF(x, 12), QPointF(x, 4));
            }
        } else if (id == CadIconId::AnalyzeThickness) {
            p.drawRoundedRect(QRectF(5, 8, 22, 16), 3, 3);
            drawArrow(p, QPointF(16, 8), QPointF(16, 14), Qt::white, 1.6, 3.6);
            drawArrow(p, QPointF(16, 24), QPointF(16, 18), Qt::white, 1.6, 3.6);
        } else {
            p.drawPolygon(QPolygonF{QPointF(16, 5), QPointF(27, 11), QPointF(24, 26), QPointF(8, 26), QPointF(5, 11)});
        }
        break;
    }
    case CadIconId::PmiGdt:
    case CadIconId::DraftGdt: {
        p.setPen(edgePen);
        p.setBrush(pal.paperBg);
        p.drawRect(QRectF(3.5, 10.0, 25.0, 12.0));
        p.drawLine(QPointF(11.5, 10.0), QPointF(11.5, 22.0));
        p.drawLine(QPointF(21.5, 10.0), QPointF(21.5, 22.0));
        p.setPen(QPen(pal.orangeActive, 1.5));
        p.drawEllipse(QPointF(7.5, 16.0), 2.3, 2.3);
        p.drawLine(QPointF(4.8, 16.0), QPointF(10.2, 16.0));
        p.drawLine(QPointF(7.5, 13.3), QPointF(7.5, 18.7));
        QFont f = iconFont(6);
        f.setBold(true);
        drawIconLabel(p, QRectF(11.5, 10, 10, 12), QStringLiteral("0.02"), f, pal.outline);
        drawIconLabel(p, QRectF(21.5, 10, 7, 12), QStringLiteral("A"), f, pal.outline);
        break;
    }

    // --- 2D Drafting ---
    case CadIconId::DraftNewSheet: {
        drawDrawingSheetFrame(p, pal);
        p.setPen(QPen(pal.greenOk, 2.2, Qt::SolidLine, Qt::RoundCap));
        p.drawLine(QPointF(12, 11), QPointF(12, 19));
        p.drawLine(QPointF(8, 15), QPointF(16, 15));
        break;
    }
    case CadIconId::DraftBaseView: {
        drawDrawingSheetFrame(p, pal);
        p.setPen(QPen(pal.tealCurve, 1.8));
        p.setBrush(pal.steelTop);
        p.drawRect(QRectF(7.5, 9.5, 11.0, 9.5));
        break;
    }
    case CadIconId::DraftProjView: {
        drawDrawingSheetFrame(p, pal);
        p.setPen(thinPen);
        p.setBrush(pal.steelLeft);
        p.drawRect(QRectF(6, 10, 8, 8));
        drawArrow(p, QPointF(15, 14), QPointF(20, 14), pal.orangeActive, 1.6, 3.8);
        p.setPen(QPen(pal.orangeActive, 1.6));
        p.setBrush(pal.orangeLight);
        p.drawRect(QRectF(20.5, 10, 5.5, 8));
        break;
    }
    case CadIconId::DraftSectionView: {
        drawDrawingSheetFrame(p, pal);
        p.setPen(QPen(pal.tealCurve, 1.5));
        p.setBrush(Qt::NoBrush);
        p.drawRect(QRectF(7, 9, 13, 10));
        p.setPen(QPen(pal.orangeActive, 1.2));
        for (int s = 0; s < 4; ++s) {
            p.drawLine(QPointF(8 + s * 3, 18), QPointF(11 + s * 3, 10));
        }
        break;
    }
    case CadIconId::DraftDetailView: {
        drawDrawingSheetFrame(p, pal);
        p.setPen(QPen(pal.orangeActive, 1.8));
        p.setBrush(Qt::NoBrush);
        p.drawEllipse(QPointF(14, 15), 5.5, 5.5);
        p.setPen(thinPen);
        p.drawLine(QPointF(9, 15), QPointF(19, 15));
        p.drawLine(QPointF(14, 10), QPointF(14, 20));
        break;
    }
    case CadIconId::DraftRoughness: {
        QPainterPath ra;
        ra.moveTo(7, 17);
        ra.lineTo(12, 25);
        ra.lineTo(20, 9);
        ra.lineTo(27, 9);
        p.setPen(QPen(pal.orangeActive, 2.1, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        p.setBrush(Qt::NoBrush);
        p.drawPath(ra);
        p.drawLine(QPointF(9.5, 17), QPointF(17.0, 17));
        break;
    }
    case CadIconId::DraftBalloon: {
        p.setPen(QPen(pal.orangeActive, 1.8));
        p.drawLine(QPointF(6, 26), QPointF(14, 17));
        p.setBrush(pal.paperBg);
        p.drawEllipse(QPointF(19, 12), 7.5, 7.5);
        QFont f = iconFont(8);
        f.setBold(true);
        drawIconLabel(p, QRectF(11.5, 4.5, 15, 15), QStringLiteral("1"), f, pal.outline);
        break;
    }
    case CadIconId::SmdBendTable:
    case CadIconId::DraftBomTable: {
        p.setPen(edgePen);
        p.setBrush(pal.paperBg);
        p.drawRect(QRectF(4, 6, 24, 20));
        p.setBrush(pal.tealCurve);
        p.drawRect(QRectF(4, 6, 24, 6));
        p.setPen(thinPen);
        p.drawLine(QPointF(4, 16), QPointF(28, 16));
        p.drawLine(QPointF(4, 21), QPointF(28, 21));
        p.drawLine(QPointF(11, 6), QPointF(11, 26));
        p.drawLine(QPointF(21, 6), QPointF(21, 26));
        break;
    }
    default:
        if (id >= CadIconId::UiHome && id <= CadIconId::UiCopy) {
            drawUiGlyph(p, id, darkTheme);
            break;
        }
        p.setPen(edgePen);
        p.setBrush(pal.steelTop);
        p.drawRoundedRect(QRectF(6, 6, 20, 20), 4, 4);
        break;
    }

    p.end();
    QPixmapCache::insert(key, pm);
    return pm;
}

QIcon VectorIcons::icon(CadIconId id, bool darkTheme) {
    static std::mutex cacheMutex;
    static std::map<std::pair<int, bool>, QIcon> iconCache;

    const auto key = std::make_pair(static_cast<int>(id), darkTheme);
    {
        std::lock_guard<std::mutex> lock(cacheMutex);
        auto it = iconCache.find(key);
        if (it != iconCache.end()) {
            return it->second;
        }
    }

    QIcon ico;
    for (int sz : {16, 18, 20, 24, 32, 48}) {
        ico.addPixmap(pixmap(id, sz, 1.0, darkTheme), QIcon::Normal, QIcon::Off);
        ico.addPixmap(pixmap(id, sz, 2.0, darkTheme), QIcon::Normal, QIcon::Off);
    }

    {
        std::lock_guard<std::mutex> lock(cacheMutex);
        iconCache.emplace(key, ico);
    }
    return ico;
}

// ============================================================================
// CommandRegistry Implementation (CAD commands)
// ============================================================================

namespace {

CommandDef makeCmd(
    const char* id,
    const char* zh,
    const char* en,
    const char* tipZh,
    const char* shortcut,
    CadIconId icon,
    bool largeBtn,
    const char* tabZh,
    const char* tabEn,
    const char* grpZh,
    const char* grpEn,
    QStringList keywords,
    std::vector<AppWorkbench> wbs) {
    CommandDef c;
    c.id = QString::fromUtf8(id);
    c.titleZh = QString::fromUtf8(zh);
    c.titleEn = QString::fromUtf8(en);
    c.tooltipZh = QString::fromUtf8(tipZh);
    c.shortcut = QString::fromUtf8(shortcut);
    c.icon = icon;
    c.largeRibbonButton = largeBtn;
    c.ribbonTabZh = QString::fromUtf8(tabZh);
    c.ribbonTabEn = QString::fromUtf8(tabEn);
    c.ribbonGroupZh = QString::fromUtf8(grpZh);
    c.ribbonGroupEn = QString::fromUtf8(grpEn);
    c.searchKeywords = std::move(keywords);
    c.workbenches = std::move(wbs);
    return c;
}

} // namespace

const std::vector<CommandDef>& CommandRegistry::allCommands() {
    static const std::vector<CommandDef> kCommands = [] {
        using W = AppWorkbench;
        const std::vector<W> allWbs{
            W::Gateway, W::Modeling, W::SketchTask, W::ShapeStudio,
            W::SheetMetal, W::Assemblies, W::PmiAnalysis, W::Drafting};
        const std::vector<W> all3D{
            W::Modeling, W::ShapeStudio, W::SheetMetal, W::Assemblies, W::PmiAnalysis};

        const std::vector<W> viewWbs{
            W::Modeling, W::SketchTask, W::ShapeStudio, W::SheetMetal,
            W::Assemblies, W::PmiAnalysis, W::Drafting};
        const std::vector<W> modelAndSketchWbs{
            W::Modeling, W::SketchTask, W::ShapeStudio, W::SheetMetal, W::Assemblies, W::PmiAnalysis};
        const std::vector<W> synchronousWbs{W::Modeling, W::SheetMetal, W::ShapeStudio};
        // The finder uses the first working environment as its default destination.
        const std::vector<W> assemblyWbs{
            W::Assemblies, W::Modeling, W::SheetMetal, W::ShapeStudio, W::PmiAnalysis};
        const std::vector<W> applicationWbs{
            W::Gateway, W::Modeling, W::ShapeStudio, W::SheetMetal,
            W::Assemblies, W::PmiAnalysis, W::Drafting};

        std::vector<CommandDef> v;
        v.reserve(280);

        // --- 1. File, Exchange & Edit (Gateway ribbon, global actions) ---
        v.push_back(makeCmd("UG_FILE_NEW", "新建部件", "New Part", "创建新的参数化 .rgcad 部件文档 (Ctrl+N)", "Ctrl+N",
            CadIconId::FileNew, true, "文件", "File", "文档", "Document",
            {"new", "新建", "part", "部件", "xj"}, {W::Gateway}));
        v.push_back(makeCmd("UG_FILE_OPEN", "打开", "Open Document", "打开本地 .rgcad / .ugnx 参数化工程存档 (Ctrl+O)", "Ctrl+O",
            CadIconId::FileOpen, true, "文件", "File", "文档", "Document",
            {"open", "打开", "load", "rgcad", "dk"}, {W::Gateway}));
        v.push_back(makeCmd("UG_FILE_SAVE", "保存工程", "Save Workspace", "保存完整特征历史、表达式、草图与 PMI 到 .rgcad (Ctrl+S)", "Ctrl+S",
            CadIconId::FileSave, true, "文件", "File", "文档", "Document",
            {"save", "保存", "rgcad", "bc"}, {W::Gateway}));
        v.push_back(makeCmd("UG_FILE_IMPORT_STEP", "导入 STEP", "Import STEP", "通过 OpenCASCADE STEP 转换器导入工业 B-Rep 实体 (.step/.stp/.iges)", "",
            CadIconId::ExportStep, true, "文件", "File", "数据交换", "Exchange",
            {"import", "step", "stp", "iges", "igs", "导入"}, {W::Gateway}));
        v.push_back(makeCmd("UG_FILE_OPEN_CREO_FOLDER", "打开 Creo 文件夹", "Open Creo Folder",
            "扫描 Creo 工程文件夹 (.asm.* / .prt.* / .pvz)，自动选取最高版本，默认在本机离线打开", "",
            CadIconId::UiDocAssembly, false, "文件", "File", "数据交换", "Exchange",
            {"creo", "folder", "asm", "prt", "pvz", "ptc"}, {W::Gateway}));
        v.push_back(makeCmd("UG_FILE_CREO_BRIDGE_SETTINGS", "Creo 导入设置", "Creo Import Settings",
            "配置本机离线 Creo 直读引擎 (默认) 或远程 Windows Creo 桥接", "",
            CadIconId::Preferences, false, "文件", "File", "数据交换", "Exchange",
            {"creo", "cadmpeg", "bridge", "settings", "ptc", "桥接"}, {W::Gateway}));
        v.push_back(makeCmd("UG_FILE_EXPORT_STEP", "导出 STEP", "Export STEP", "导出精确 AP214/AP242 STEP 实体交换文件 (.step)", "",
            CadIconId::ExportStep, true, "文件", "File", "数据交换", "Exchange",
            {"export", "step", "stp", "导出"}, {W::Gateway}));
        v.push_back(makeCmd("UG_FILE_EXPORT_DXF", "导出 DXF", "Export DXF", "导出工程图或钣金展开轮廓为 AutoCAD R14/2018 DXF (.dxf)", "",
            CadIconId::ExportDxf, false, "文件", "File", "数据交换", "Exchange",
            {"export", "dxf", "dwg", "flat", "展开", "导出"}, {W::Gateway}));
        v.push_back(makeCmd("UG_FILE_EXPORT_PDF", "导出 PDF", "Export PDF", "导出国标矢量工程图 PDF 图档 (.pdf)", "",
            CadIconId::ExportPdf, false, "文件", "File", "数据交换", "Exchange",
            {"export", "pdf", "print", "打印", "工程图"}, {W::Gateway}));
        v.push_back(makeCmd("UG_FILE_EXPORT_STL", "导出 STL", "Export STL", "导出高精度三角网格供 3D 打印 (.stl)", "",
            CadIconId::ExportStep, false, "文件", "File", "数据交换", "Exchange",
            {"export", "stl", "mesh", "3d打印"}, {W::Gateway}));
        v.push_back(makeCmd("UG_EDIT_UNDO", "撤销", "Undo", "回退上一步参数化建模操作 (Ctrl+Z)", "Ctrl+Z",
            CadIconId::Undo, false, "文件", "File", "编辑", "Edit",
            {"undo", "撤销", "回退"}, {W::Gateway}));
        v.push_back(makeCmd("UG_EDIT_REDO", "重做", "Redo", "恢复已撤销的建模操作 (Ctrl+Y)", "Ctrl+Y",
            CadIconId::Redo, false, "文件", "File", "编辑", "Edit",
            {"redo", "重做", "恢复"}, {W::Gateway}));
        v.push_back(makeCmd("UG_UI_THEME_TOGGLE", "切换主题", "Toggle Theme", "在 Horizon 浅色工业银蓝与深色工作室主题间切换", "",
            CadIconId::ThemeSwitch, false, "视图", "View", "界面", "Interface",
            {"theme", "dark", "light", "主题", "深色", "浅色"}, viewWbs));

        // --- 2. Showcase Builders (Gateway ribbon, global actions) ---
        v.push_back(makeCmd("UG_DEMO_GEARBOX", "减速箱体样板", "Gearbox Housing Demo", "一键生成全参数化减速器轴承座箱体（草图+拉伸+凸台+沉头孔群+筋板+抽壳+圆角+倒角）", "",
            CadIconId::AppModeling, true, "样板工程", "Showcases", "工业样板", "Industrial Demos",
            {"demo", "gearbox", "减速器", "箱体", "样板", "示例"}, {W::Gateway}));
        v.push_back(makeCmd("UG_DEMO_SHEETMETAL", "电控机箱钣金样板", "Sheet Metal Enclosure Demo", "一键生成钣金电控盒（基体突出块+四边折弯边+卷边+百叶冲孔+折弯展开图）", "",
            CadIconId::AppSheetMetal, true, "样板工程", "Showcases", "工业样板", "Industrial Demos",
            {"demo", "sheetmetal", "钣金", "机箱", "展开"}, {W::Gateway}));
        v.push_back(makeCmd("UG_DEMO_ASSEMBLY", "齿轮传动装配样板", "Gear Assembly Demo", "一键构建渐开线齿轮副+深沟球轴承+GB5783六角螺栓装配体及约束求解/爆炸视图", "",
            CadIconId::ReuseGear, true, "样板工程", "Showcases", "工业样板", "Industrial Demos",
            {"demo", "assembly", "gear", "装配", "齿轮", "螺栓", "爆炸图"}, {W::Gateway}));
        v.push_back(makeCmd("UG_DEMO_DRAWING", "国标工程图样板", "GB Standard Drawing Demo", "一键生成 A3 国标三视图+全剖视图+智能尺寸+形位公差+表面粗糙度+BOM明细表", "",
            CadIconId::AppDrafting, true, "样板工程", "Showcases", "工业样板", "Industrial Demos",
            {"demo", "drawing", "gb", "工程图", "三视图", "剖视图", "bom"}, {W::Gateway}));

        // --- 3. Sketch Task Environment (UG_SKETCH_*) ---
        v.push_back(makeCmd("UG_SKETCH_CREATE", "草图", "Sketch", "在基准平面或实体平面上新建/进入任务环境草图", "S",
            CadIconId::SketchCreate, true, "主页", "Home", "基本体与草图", "Base & Sketch",
            {"sketch", "草图", "ct", "2d"}, {W::Modeling, W::ShapeStudio, W::SheetMetal, W::PmiAnalysis}));
        v.push_back(makeCmd("UG_SKETCH_FINISH", "完成草图", "Finish Sketch", "求解草图约束并退出草图任务环境返回三维建模 (Ctrl+Q)", "Ctrl+Q",
            CadIconId::SketchFinish, true, "草图", "Sketch", "任务", "Task",
            {"finish", "exit", "完成草图", "退出草图"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_PROFILE", "轮廓", "Profile", "连续绘制相连直线与相切圆弧轮廓链 (Z)", "Z",
            CadIconId::SketchProfile, true, "草图", "Sketch", "草图曲线", "Sketch Curves",
            {"profile", "轮廓", "连续线", "lk"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_LINE", "直线", "Line", "绘制两点草图直线段并自动推理水平/竖直约束 (L)", "L",
            CadIconId::SketchLine, true, "草图", "Sketch", "草图曲线", "Sketch Curves",
            {"line", "直线", "线段", "zx"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_CIRCLE", "圆", "Circle", "以圆心与半径/直径绘制草图圆 (O)", "O",
            CadIconId::SketchCircle, true, "草图", "Sketch", "草图曲线", "Sketch Curves",
            {"circle", "圆", "yuan"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_ARC", "圆弧", "Arc", "通过三点（起点、弧上点、终点）绘制草图圆弧 (A)", "A",
            CadIconId::SketchArc, true, "草图", "Sketch", "草图曲线", "Sketch Curves",
            {"arc", "圆弧", "yh"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_RECTANGLE", "矩形", "Rectangle", "通过两个对角顶点绘制带水平/竖直约束的矩形 (R)", "",
            CadIconId::SketchRect, true, "草图", "Sketch", "草图曲线", "Sketch Curves",
            {"rectangle", "rect", "矩形", "jx"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_CENTER_RECT", "中心矩形", "Center Rectangle", "以中心点与宽高对称绘制中心矩形", "",
            CadIconId::SketchRect, false, "草图", "Sketch", "草图曲线", "Sketch Curves",
            {"center rectangle", "中心矩形"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_SLOT", "长圆槽", "Obround Slot", "绘制带相切半圆端头的标准键槽/腰形孔轮廓", "",
            CadIconId::SketchSlot, false, "草图", "Sketch", "草图曲线", "Sketch Curves",
            {"slot", "obround", "键槽", "腰形孔", "长圆槽"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_POLYGON", "多边形", "Polygon", "绘制内接或外切正六边形/正多边形", "",
            CadIconId::SketchPolygon, false, "草图", "Sketch", "草图曲线", "Sketch Curves",
            {"polygon", "hexagon", "多边形", "六边形"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_SPLINE", "艺术样条", "Studio Spline", "通过插值型值点创建光滑 C2 样条曲线", "",
            CadIconId::SketchSpline, false, "草图", "Sketch", "草图曲线", "Sketch Curves",
            {"spline", "样条", "艺术样条"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_QUICK_TRIM", "快速修剪", "Quick Trim", "点击或划过曲线段在交点处精确打断修剪 (T)", "T",
            CadIconId::SketchQuickTrim, true, "草图", "Sketch", "编辑曲线", "Edit Curves",
            {"trim", "quick trim", "修剪", "快速修剪", "剪刀"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_FILLET", "草图圆角", "Sketch Fillet", "在两条相交草图直线拐角处创建相切圆弧过渡", "",
            CadIconId::SketchFillet, true, "草图", "Sketch", "编辑曲线", "Edit Curves",
            {"fillet", "corner", "草图圆角", "倒圆"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_OFFSET", "偏置曲线", "Offset Curve", "将选定草图曲线链按指定距离等距偏置", "",
            CadIconId::SketchOffset, false, "草图", "Sketch", "编辑曲线", "Edit Curves",
            {"offset", "偏置", "等距"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_MIRROR", "镜像曲线", "Mirror Curve", "绕中心线对称镜像复制草图实体并添加对称约束", "",
            CadIconId::SketchMirror, false, "草图", "Sketch", "编辑曲线", "Edit Curves",
            {"mirror", "镜像曲线", "对称"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_PROJECT", "投影曲线", "Project Curve", "将三维实体边或面边界正交投影到当前草图平面", "",
            CadIconId::SketchProject, false, "草图", "Sketch", "编辑曲线", "Edit Curves",
            {"project", "投影", "引用边"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_CONSTRAINT", "几何约束", "Geometric Constraints", "添加重合、相切、垂直、平行、同心、等长等 19 类草图几何约束 (C)", "C",
            CadIconId::SketchConstraint, true, "草图", "Sketch", "约束与尺寸", "Constraints",
            {"constraint", "几何约束", "相切", "同心", "垂直", "平行"}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_DIMENSION", "快速尺寸", "Rapid Dimension", "标注驱动尺寸（支持表达式公式联动与双击在线修改）(D)", "D",
            CadIconId::SketchDimension, true, "草图", "Sketch", "约束与尺寸", "Constraints",
            {"dimension", "rapid", "快速尺寸", "标注", "cc"}, {W::SketchTask}));

        v.push_back(makeCmd("UG_SKETCH_ELLIPSE", "椭圆", "Ellipse", "依次指定圆心、长轴端点和短轴", "",
            CadIconId::SketchEllipse, false, "草图工具", "Sketch Tools", "绘制", "Draw",
            {}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_ARC_CENTER", "圆心圆弧", "Center-Ends Arc", "指定圆心、起点和终点", "",
            CadIconId::SketchArc, false, "草图工具", "Sketch Tools", "绘制", "Draw",
            {}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_CIRCLE_3PT", "三点圆", "3-Point Circle", "通过三个点绘制圆", "",
            CadIconId::SketchCircle, false, "草图工具", "Sketch Tools", "绘制", "Draw",
            {}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_RECT_3PT", "三点斜矩形", "3-Point Rotated Rectangle", "以三点指定底边方向与矩形高度", "",
            CadIconId::SketchRect, false, "草图工具", "Sketch Tools", "绘制", "Draw",
            {}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_POINT", "草图点", "Sketch Point", "在草图平面放置一个点", "",
            CadIconId::SketchPoint, false, "草图工具", "Sketch Tools", "绘制", "Draw",
            {}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_TOGGLE_REFERENCE", "切换参考构造线", "Convert to/from Reference", "切换所选曲线的实线与参考构造线状态", "J",
            CadIconId::SketchReference, false, "草图工具", "Sketch Tools", "绘制", "Draw",
            {}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_QUICK_EXTEND", "快速延伸", "Quick Extend", "延伸点击的曲线至相邻交点", "",
            CadIconId::SketchLine, false, "草图工具", "Sketch Tools", "编辑曲线", "Edit Curves",
            {}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_MAKE_CORNER", "制作拐角", "Make Corner", "指定两条曲线的保留侧以构造拐角", "",
            CadIconId::SketchQuickTrim, false, "草图工具", "Sketch Tools", "编辑曲线", "Edit Curves",
            {}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_CHAMFER", "草图倒斜角", "Sketch Chamfer", "在两条草图直线之间创建倒角", "",
            CadIconId::Chamfer, false, "草图工具", "Sketch Tools", "编辑曲线", "Edit Curves",
            {}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_PATTERN", "草图阵列", "Pattern Curve", "在线性网格或圆周上复制草图曲线", "",
            CadIconId::PatternLinear, false, "草图工具", "Sketch Tools", "编辑曲线", "Edit Curves",
            {}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_MOVE_CURVE", "移动/旋转草图曲线", "Move/Rotate Curve", "平移或绕指定中心旋转选定曲线", "",
            CadIconId::MoveObject, false, "草图工具", "Sketch Tools", "编辑曲线", "Edit Curves",
            {}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_SLICE", "切面观察 Slice", "Slice Sketch Plane", "沿当前草图平面剖切前景模型", "",
            CadIconId::ViewSection, false, "草图工具", "Sketch Tools", "草图管理", "Manage Sketch",
            {}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_INTERSECTION_CURVE", "相交曲线", "Sketch Intersection Curve", "提取选定或可见实体与草图平面的交线", "",
            CadIconId::CurveIntersect, false, "草图工具", "Sketch Tools", "草图管理", "Manage Sketch",
            {}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_IMPORT_DXF", "导入 DXF 到草图", "Import 2D DXF", "将二维 DXF 图元导入当前草图", "",
            CadIconId::ExportDxf, false, "草图工具", "Sketch Tools", "草图管理", "Manage Sketch",
            {}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_DIAGNOSE_OPEN_ENDS", "开放端点与欠约束诊断", "Find Open Ends & Movable", "显示开放端点并统计可移动曲线", "",
            CadIconId::SketchConstraint, false, "草图工具", "Sketch Tools", "草图管理", "Manage Sketch",
            {}, {W::SketchTask}));
        v.push_back(makeCmd("UG_SKETCH_REATTACH", "重附着草图", "Reattach Sketch", "更换草图支承平面并更新模型历史", "",
            CadIconId::DatumPlane, false, "草图工具", "Sketch Tools", "草图管理", "Manage Sketch",
            {}, {W::SketchTask}));

        // --- 4. Datums & Parametric Solid Modeling (UG_MODELING_* / UG_DATUM_*) ---
        v.push_back(makeCmd("UG_DATUM_PLANE", "基准平面", "Datum Plane", "按偏置距离、角度或两面中分面创建参数化基准平面", "",
            CadIconId::DatumPlane, false, "主页", "Home", "基本体与草图", "Base & Sketch",
            {"datum plane", "基准平面", "参考面"}, {W::Modeling, W::ShapeStudio, W::SheetMetal, W::PmiAnalysis}));
        v.push_back(makeCmd("UG_DATUM_AXIS", "基准轴", "Datum Axis", "通过圆柱轴心、两平面交线或两点创建基准轴", "",
            CadIconId::DatumAxis, false, "主页", "Home", "基本体与草图", "Base & Sketch",
            {"datum axis", "基准轴", "中心轴"}, {W::Modeling, W::ShapeStudio, W::PmiAnalysis}));
        v.push_back(makeCmd("UG_DATUM_CSYS", "基准坐标系", "Datum CSYS", "创建右手正交 XC-YC-ZC 参数化基准坐标系", "",
            CadIconId::DatumCsys, false, "主页", "Home", "基本体与草图", "Base & Sketch",
            {"datum csys", "基准坐标系", "wcs"}, {W::Modeling, W::ShapeStudio, W::PmiAnalysis}));

        v.push_back(makeCmd("UG_MODELING_EXTRUDED_FEATURE", "拉伸", "Extrude", "将草图截面沿方向拉伸（支持对称、拔模、薄壁及布尔求并/求差/求交）(X)", "X",
            CadIconId::Extrude, true, "主页", "Home", "设计特征", "Design Features",
            {"extrude", "拉伸", "凸台", "挖槽", "ls"}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_MODELING_REVOLVED_FEATURE", "旋转", "Revolve", "将草图截面绕回转轴旋转生成轴盘类实体或回转切除", "",
            CadIconId::Revolve, true, "主页", "Home", "设计特征", "Design Features",
            {"revolve", "旋转", "回转", "xz"}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_MODELING_HOLE_FEATURE", "孔", "Hole", "创建直孔、沉头孔 (Counterbore)、埋头孔 (Countersink) 及标准钻尖角孔特征 (H)", "H",
            CadIconId::Hole, true, "主页", "Home", "设计特征", "Design Features",
            {"hole", "counterbore", "countersink", "孔", "沉头孔", "钻孔"}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_THREAD_FEATURE", "螺纹", "Thread", "在圆柱外表面或内孔生成真实三维螺旋牙型螺纹特征", "",
            CadIconId::Thread, false, "主页", "Home", "设计特征", "Design Features",
            {"thread", "helix", "螺纹", "丝扣"}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_SWEEP_FEATURE", "扫掠", "Sweep", "将截面轮廓沿三维引导线路径扫掠成形", "",
            CadIconId::Sweep, false, "主页", "Home", "扫掠与放样", "Sweep & Loft",
            {"sweep", "扫掠", "沿引导线扫掠"}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_MODELING_TUBE_FEATURE", "管", "Tube", "沿三维空间曲线直接生成指定外径与内径的圆管/线缆实体", "",
            CadIconId::Tube, false, "主页", "Home", "扫掠与放样", "Sweep & Loft",
            {"tube", "pipe", "管", "管道"}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_MODELING_LOFT_FEATURE", "通过曲线组", "Through Curves (Loft)", "在多个截面轮廓间光顺放样生成实体或片体", "",
            CadIconId::Loft, false, "主页", "Home", "扫掠与放样", "Sweep & Loft",
            {"loft", "through curves", "放样", "通过曲线组"}, {W::Modeling, W::ShapeStudio}));

        v.push_back(makeCmd("UG_MODELING_BLOCK_FEATURE", "长方体", "Block", "按原点与长宽高快速创建参数化长方体基本体", "",
            CadIconId::Block, false, "主页", "Home", "基本体与草图", "Base & Sketch",
            {"block", "box", "cube", "长方体", "方块"}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_CYLINDER_FEATURE", "圆柱", "Cylinder", "按轴向、直径与高度创建参数化圆柱体", "",
            CadIconId::Cylinder, false, "主页", "Home", "基本体与草图", "Base & Sketch",
            {"cylinder", "圆柱", "圆棒"}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_CONE_FEATURE", "圆锥", "Cone", "按底部直径、顶部直径与高度创建圆锥/圆台体", "",
            CadIconId::Cone, false, "主页", "Home", "基本体与草图", "Base & Sketch",
            {"cone", "圆锥", "圆台"}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_SPHERE_FEATURE", "球", "Sphere", "按球心与直径创建参数化球体", "",
            CadIconId::Sphere, false, "主页", "Home", "基本体与草图", "Base & Sketch",
            {"sphere", "ball", "球", "球体"}, {W::Modeling}));

        v.push_back(makeCmd("UG_MODELING_BLENDS_EDGE", "边倒圆", "Edge Blend", "对选定边或相切边链执行等半径/变半径 G1 圆角过渡", "",
            CadIconId::EdgeBlend, true, "主页", "Home", "细节特征", "Detail Features",
            {"blend", "fillet", "边倒圆", "圆角", "倒圆"}, {W::Modeling, W::SheetMetal}));
        v.push_back(makeCmd("UG_MODELING_CHAMFER_FEATURE", "倒斜角", "Chamfer", "对选定边执行对称距离、非对称距离或距离-角度倒斜角", "",
            CadIconId::Chamfer, true, "主页", "Home", "细节特征", "Detail Features",
            {"chamfer", "bevel", "倒斜角", "倒角"}, {W::Modeling, W::SheetMetal}));
        v.push_back(makeCmd("UG_MODELING_HOLLOW_FEATURE", "抽壳", "Shell", "移除选定穿透面并将实体按指定壁厚掏空成薄壳腔体", "",
            CadIconId::Shell, true, "主页", "Home", "细节特征", "Detail Features",
            {"shell", "hollow", "抽壳", "薄壳"}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_DRAFT_FEATURE", "拔模", "Draft", "相对于脱模方向与中性面为模具侧壁赋予拔模斜度", "",
            CadIconId::Draft, false, "主页", "Home", "细节特征", "Detail Features",
            {"draft", "拔模", "脱模斜度"}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_RIB_FEATURE", "筋", "Rib", "由开敞草图轮廓向相邻腔壁自动延伸生成加强筋板", "",
            CadIconId::Rib, false, "主页", "Home", "细节特征", "Detail Features",
            {"rib", "web", "筋", "加强筋"}, {W::Modeling}));

        v.push_back(makeCmd("UG_MODELING_UNITE", "合并", "Unite", "将目标体与工具体执行精确布尔求并运算", "",
            CadIconId::BoolUnite, true, "主页", "Home", "组合", "Combine",
            {"unite", "union", "boolean", "合并", "求并"}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_SUBTRACT", "减去", "Subtract", "从目标体中布尔切除工具体体积", "",
            CadIconId::BoolSubtract, true, "主页", "Home", "组合", "Combine",
            {"subtract", "cut", "boolean", "减去", "求差", "切除"}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_INTERSECT", "相交", "Intersect", "保留目标体与工具体的公共布尔交集体积", "",
            CadIconId::BoolIntersect, false, "主页", "Home", "组合", "Combine",
            {"intersect", "boolean", "相交", "求交"}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_SPLIT_FEATURE", "拆分体", "Split Body", "使用基准平面或曲面将实体分割为多个独立实体", "",
            CadIconId::SplitBody, false, "主页", "Home", "组合", "Combine",
            {"split", "拆分体", "分割"}, {W::Modeling}));

        v.push_back(makeCmd("UG_MODELING_PATTERN_LINEAR", "线性阵列", "Linear Pattern", "沿一个或两个方向等距阵列复制特征或实体", "",
            CadIconId::PatternLinear, false, "主页", "Home", "关联复制", "Associative Copy",
            {"pattern", "linear", "线性阵列", "矩形阵列"}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_PATTERN_CIRCULAR", "圆形阵列", "Circular Pattern", "绕基准轴或圆柱轴线圆周均布阵列特征或实体", "",
            CadIconId::PatternCircular, false, "主页", "Home", "关联复制", "Associative Copy",
            {"pattern", "circular", "圆形阵列", "圆周阵列"}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_MIRROR_FEATURE", "镜像几何体", "Mirror Geometry", "关于基准平面对称镜像实体或特征", "",
            CadIconId::MirrorBody, false, "主页", "Home", "关联复制", "Associative Copy",
            {"mirror", "镜像", "镜像几何体"}, {W::Modeling}));

        v.push_back(makeCmd("UG_MODELING_PATTERN_ALONG_CURVE", "沿曲线阵列", "Pattern Along Curve", "沿空间曲线等距复制特征或实体", "",
            CadIconId::PatternLinear, false, "高级特征", "Advanced Features", "设计特征", "Design Features",
            {}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_TEXT_EMBOSS", "三维文字与刻字", "3D Text & Emboss", "建立立体字、平面浮雕或圆柱面刻字", "",
            CadIconId::TextEmboss, false, "高级特征", "Advanced Features", "设计特征", "Design Features",
            {}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_GROOVE", "轴类退刀槽/卡簧槽", "Shaft Groove", "在轴或孔上切出环形槽", "",
            CadIconId::ReuseBearing, false, "高级特征", "Advanced Features", "设计特征", "Design Features",
            {}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_SLOT", "键槽与T型槽", "Slot / Keyway", "切削平键槽、矩形槽、T 型槽或燕尾槽", "",
            CadIconId::SketchSlot, false, "高级特征", "Advanced Features", "设计特征", "Design Features",
            {}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_TRIM_BODY", "修剪体", "Trim Body", "用片体或平面修剪目标实体", "",
            CadIconId::SurfTrim, false, "高级特征", "Advanced Features", "几何操作", "Geometry",
            {}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_DIVIDE_FACE", "分割面", "Divide Face", "用曲线、草图或基准面分割模型表面", "",
            CadIconId::SplitBody, false, "高级特征", "Advanced Features", "几何操作", "Geometry",
            {}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_FACE_BLEND", "面倒圆", "Face Blend", "在两组面之间生成滚珠圆角", "",
            CadIconId::EdgeBlend, false, "高级特征", "Advanced Features", "几何操作", "Geometry",
            {}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_SCALE_BODY", "缩放体/缩水率", "Scale Body", "按统一比例或三个轴向系数缩放实体", "",
            CadIconId::MoveObject, false, "高级特征", "Advanced Features", "几何操作", "Geometry",
            {}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_EXTRACT_GEOMETRY", "抽取几何特征", "Extract Geometry", "关联复制面、相切面链或整个实体", "",
            CadIconId::SurfOffset, false, "高级特征", "Advanced Features", "几何操作", "Geometry",
            {}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_REMOVE_PARAMETERS", "移除参数", "Remove Parameters", "将当前实体固化为无参数导入体", "",
            CadIconId::Block, false, "高级特征", "Advanced Features", "模型历史", "History",
            {}, {W::Modeling}));
        v.push_back(makeCmd("UG_MODELING_FEATURE_REPLAY", "特征逐步回放", "Feature Replay", "逐步显示建模历史", "",
            CadIconId::JournalMacro, false, "高级特征", "Advanced Features", "模型历史", "History",
            {}, {W::Modeling}));

        // --- 5. Synchronous Modeling (ADM: UG_ADM_*) ---
        v.push_back(makeCmd("UG_ADM_MOVE_FACE", "移动面", "Move Face", "同步建模：无需历史树直接平移/旋转选定面并自动延伸邻接拓扑", "",
            CadIconId::SyncMoveFace, true, "同步建模", "Synchronous", "直接编辑", "Direct Edit",
            {"move face", "adm", "同步建模", "移动面"}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_PULL_FACE", "拉出面", "Pull Face", "同步建模：沿面法向直接偏置推拉平面或曲面（支持外部 STEP 模型！）", "",
            CadIconId::SyncPullFace, true, "同步建模", "Synchronous", "直接编辑", "Direct Edit",
            {"pull face", "offset region", "拉出面", "偏置区域"}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_DELETE_FACE", "删除面", "Delete Face", "同步建模：移除圆角、孔或凹槽面并自动愈合延伸相邻面 (Defeaturing)", "",
            CadIconId::SyncDeleteFace, true, "同步建模", "Synchronous", "直接编辑", "Direct Edit",
            {"delete face", "heal", "删除面", "去特征"}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_RESIZE_BLEND", "调整圆角大小", "Resize Blend", "同步建模：直接修改已有圆角面（含无历史导入 STEP 圆角）的半径", "",
            CadIconId::SyncResizeBlend, true, "同步建模", "Synchronous", "细节重设", "Resize",
            {"resize blend", "调整圆角", "改圆角半径"}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_RESIZE_FACE", "调整面大小", "Resize Face", "同步建模：直接修改圆柱孔或轴外圆面的直径尺寸", "",
            CadIconId::SyncResizeFace, true, "同步建模", "Synchronous", "细节重设", "Resize",
            {"resize face", "diameter", "调整面大小", "改孔径"}, synchronousWbs));

        // --- 6. 3D Curves & Shape Studio Surfaces (UG_CURVE_* / UG_SURF_*) ---
        v.push_back(makeCmd("UG_CURVE_HELIX", "螺旋线", "Helix", "按螺距、圈数、直径与锥度生成精确三维螺旋曲线", "",
            CadIconId::CurveHelix, true, "曲线与曲面", "Curves & Surfaces", "三维曲线", "3D Curves",
            {"helix", "spiral", "螺旋线", "弹簧线"}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_CURVE_STUDIO_SPLINE", "三维艺术样条", "3D Studio Spline", "通过空间三维型值点构造高阶 NURBS 自由曲线", "",
            CadIconId::Curve3DSpline, true, "曲线与曲面", "Curves & Surfaces", "三维曲线", "3D Curves",
            {"3d spline", "nurbs", "三维样条", "空间曲线"}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_CURVE_BRIDGE", "桥接曲线", "Bridge Curve", "在两条空间边或曲线之间创建 G1/G2 连续桥接过渡曲线", "",
            CadIconId::CurveBridge, false, "曲线与曲面", "Curves & Surfaces", "三维曲线", "3D Curves",
            {"bridge", "桥接曲线", "混接曲线"}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_CURVE_INTERSECT", "相交曲线", "Intersection Curve", "求取两组曲面或实体面之间的精确三维交线", "",
            CadIconId::CurveIntersect, false, "曲线与曲面", "Curves & Surfaces", "三维曲线", "3D Curves",
            {"intersection curve", "相交曲线", "面交线"}, {W::Modeling, W::ShapeStudio}));

        v.push_back(makeCmd("UG_SURF_RULED", "直纹面", "Ruled Surface", "在两条截面曲线之间线性扫掠生成直纹片体", "",
            CadIconId::SurfRuled, true, "曲线与曲面", "Curves & Surfaces", "曲面造型", "Surfaces",
            {"ruled", "直纹面", "曲面"}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_SURF_THROUGH_CURVES", "通过曲线组曲面", "Through Curves Surface", "通过多条空间截面曲线蒙皮生成自由造型 NURBS 片体", "",
            CadIconId::SurfThroughCurves, true, "曲线与曲面", "Curves & Surfaces", "曲面造型", "Surfaces",
            {"through curves", "loft surface", "通过曲线组曲面", "蒙皮"}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_SURF_FILL_NSIDED", "N边曲面", "N-Sided Surface", "用 G1 连续能量极小曲面补片封闭任意多边形边界孔洞", "",
            CadIconId::SurfFillNSided, true, "曲线与曲面", "Curves & Surfaces", "曲面造型", "Surfaces",
            {"n-sided", "fill", "patch", "n边曲面", "填充曲面"}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_SURF_OFFSET", "偏置曲面", "Offset Surface", "将选定面沿法向等距偏置生成新片体", "",
            CadIconId::SurfOffset, false, "曲线与曲面", "Curves & Surfaces", "曲面编辑", "Surface Edit",
            {"offset surface", "偏置曲面"}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_SURF_TRIM", "修剪片体", "Trim Sheet", "使用曲线或平面裁剪片体边界", "",
            CadIconId::SurfTrim, false, "曲线与曲面", "Curves & Surfaces", "曲面编辑", "Surface Edit",
            {"trim sheet", "修剪片体", "裁剪曲面"}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_SURF_SEW", "缝合", "Sew", "将相邻片体沿公差边界缝合为壳体或封闭水密实体", "",
            CadIconId::SurfSew, true, "曲线与曲面", "Curves & Surfaces", "曲面编辑", "Surface Edit",
            {"sew", "stitch", "缝合", "片体转实体"}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_SURF_THICKEN", "加厚", "Thicken", "将曲面片体按指定正负厚度加厚为三维实体", "",
            CadIconId::SurfThicken, true, "曲线与曲面", "Curves & Surfaces", "曲面编辑", "Surface Edit",
            {"thicken", "加厚", "曲面加厚"}, {W::Modeling, W::ShapeStudio}));

        // --- 7. Sheet Metal (UG_SMD_*) ---
        v.push_back(makeCmd("UG_SMD_TAB", "突出块", "Tab", "由闭合轮廓按板厚 t 创建钣金基础平板特征", "",
            CadIconId::SmdTab, true, "钣金", "Sheet Metal", "基体与折弯", "Base & Bend",
            {"tab", "base", "突出块", "钣金基体"}, {W::SheetMetal}));
        v.push_back(makeCmd("UG_SMD_FLANGE", "弯边", "Flange", "选择基板或一级、二级立壁的直边创建多级 C 形槽或 U 形回边", "",
            CadIconId::SmdFlange, true, "钣金", "Sheet Metal", "基体与折弯", "Base & Bend",
            {"flange", "bend", "弯边", "折弯"}, {W::SheetMetal}));
        v.push_back(makeCmd("UG_SMD_CONTOUR_FLANGE", "轮廓弯边", "Contour Flange", "沿开敞多段折线草图按板厚与内折弯半径挤压连续钣金件", "",
            CadIconId::SmdContourFlange, true, "钣金", "Sheet Metal", "基体与折弯", "Base & Bend",
            {"contour flange", "轮廓弯边"}, {W::SheetMetal}));
        v.push_back(makeCmd("UG_SMD_HEM", "卷边", "Hem Flange", "在钣金边缘制作 180° 安全压死边或水滴卷边", "",
            CadIconId::SmdHem, false, "钣金", "Sheet Metal", "基体与折弯", "Base & Bend",
            {"hem", "卷边", "压死边"}, {W::SheetMetal}));
        v.push_back(makeCmd("UG_SMD_UNBEND_TOGGLE", "伸直 / 重新折弯", "Unbend / Rebend", "按中性层 K 因子展开计算 BA = α·(R + K·t) 在三维折叠态与伸直态切换", "",
            CadIconId::SmdUnbend, true, "钣金", "Sheet Metal", "展开与冲压", "Unbend & Punch",
            {"unbend", "rebend", "伸直", "重新折弯", "k因子"}, {W::SheetMetal}));
        v.push_back(makeCmd("UG_SMD_CUTOUT", "法向除料", "Normal Cutout", "垂直于钣金表面冲裁穿透切口", "",
            CadIconId::SmdCutout, false, "钣金", "Sheet Metal", "展开与冲压", "Unbend & Punch",
            {"cutout", "punch", "法向除料", "冲孔"}, {W::SheetMetal}));
        v.push_back(makeCmd("UG_SMD_DIMPLE", "凹坑", "Dimple", "在钣金平板上冲压成形沉凹坑或百叶特征", "",
            CadIconId::SmdDimple, false, "钣金", "Sheet Metal", "展开与冲压", "Unbend & Punch",
            {"dimple", "louver", "凹坑", "冲压"}, {W::SheetMetal}));
        v.push_back(makeCmd("UG_SMD_FLAT_PATTERN", "展平图样", "Flat Pattern", "生成带折弯中心线、折弯上下行标注与下料外框的激光切割展开图（可导出 DXF）", "",
            CadIconId::SmdFlatPattern, true, "钣金", "Sheet Metal", "展开与冲压", "Unbend & Punch",
            {"flat pattern", "dxf", "展平图样", "钣金展开", "激光下料"}, {W::SheetMetal}));

        // --- 8. Assemblies & GB/ISO Standard Reuse Library (UG_ASSY_* / UG_REUSE_*) ---
        v.push_back(makeCmd("UG_ASSY_ADD_COMPONENT", "添加组件", "Add Component", "将当前部件或外部 .rgcad/.ugnx/.step 零件实例化装入装配体", "",
            CadIconId::AssyAddComp, true, "装配", "Assemblies", "组件", "Components",
            {"add component", "添加组件", "装入零件"}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_MOVE_COMPONENT", "移动组件", "Move Component", "调整选定装配组件的六自由度空间位姿", "",
            CadIconId::AssyMoveComp, true, "装配", "Assemblies", "组件", "Components",
            {"move component", "移动组件"}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_MATE_TOUCH", "接触对齐", "Touch / Align", "添加两平面贴合接触或共面法向对齐装配约束", "",
            CadIconId::AssyMateTouch, true, "装配", "Assemblies", "装配约束", "Assembly Constraints",
            {"touch", "align", "mate", "接触对齐", "贴合"}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_MATE_CONCENTRIC", "同心约束", "Concentric", "使两个圆柱孔/轴或圆边同轴共心配合", "",
            CadIconId::AssyMateConcentric, true, "装配", "Assemblies", "装配约束", "Assembly Constraints",
            {"concentric", "coaxial", "同心", "同轴"}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_MATE_DISTANCE", "距离约束", "Distance Mate", "控制两个组件基准面或平面之间的精确偏置间距", "",
            CadIconId::AssyMateDistance, false, "装配", "Assemblies", "装配约束", "Assembly Constraints",
            {"distance mate", "距离约束", "间隙配合"}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_EXPLODE_TOGGLE", "爆炸图切换", "Exploded View", "自动计算轴向/径向拆装矢量并切换三维爆炸视图显示", "",
            CadIconId::AssyExplode, true, "装配", "Assemblies", "爆炸与检验", "Explode & Check",
            {"explode", "爆炸图", "分解视图"}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_INTERFERENCE", "间隙与干涉检查", "Clearance & Interference", "对所有可见组件执行精确布尔求交干涉检查并用亮红色高亮干涉体积", "",
            CadIconId::AssyInterference, true, "装配", "Assemblies", "爆炸与检验", "Explode & Check",
            {"interference", "clearance", "clash", "干涉检查", "碰撞检查"}, assemblyWbs));

        v.push_back(makeCmd("UG_REUSE_HEX_BOLT", "外六角螺栓 GB5783", "Hex Bolt GB/T 5783", "重用库：参数化生成国标 GB/T 5783 外六角全螺纹螺栓 (M4~M24)", "",
            CadIconId::ReuseBolt, true, "装配", "Assemblies", "国标标准件重用库", "GB/ISO Reuse Library",
            {"bolt", "gb5783", "六角螺栓", "标准件", "紧固件"}, assemblyWbs));
        v.push_back(makeCmd("UG_REUSE_SOCKET_SCREW", "内六角螺钉 GB70", "Socket Cap Screw GB/T 70.1", "重用库：参数化生成国标 GB/T 70.1 圆柱头内六角螺钉 (M3~M20)", "",
            CadIconId::ReuseBolt, false, "装配", "Assemblies", "国标标准件重用库", "GB/ISO Reuse Library",
            {"socket screw", "gb70", "内六角螺钉", "标准件"}, assemblyWbs));
        v.push_back(makeCmd("UG_REUSE_HEX_NUT", "六角螺母 GB6170", "Hex Nut GB/T 6170", "重用库：参数化生成国标 GB/T 6170 I型六角螺母 (M4~M24)", "",
            CadIconId::ReuseNut, false, "装配", "Assemblies", "国标标准件重用库", "GB/ISO Reuse Library",
            {"nut", "gb6170", "六角螺母", "螺母"}, assemblyWbs));
        v.push_back(makeCmd("UG_REUSE_BEARING", "深沟球轴承 GB276", "Deep Groove Bearing GB/T 276", "重用库：参数化生成内外圈滚道+球组深沟球轴承 (6000~6308)", "",
            CadIconId::ReuseBearing, true, "装配", "Assemblies", "国标标准件重用库", "GB/ISO Reuse Library",
            {"bearing", "gb276", "轴承", "深沟球轴承"}, assemblyWbs));
        v.push_back(makeCmd("UG_REUSE_SPUR_GEAR", "渐开线直齿轮", "Involute Spur Gear", "重用库：按模数 m、齿数 z、压力角 α=20° 精确生成渐开线齿廓直齿圆柱齿轮", "",
            CadIconId::ReuseGear, true, "装配", "Assemblies", "国标标准件重用库", "GB/ISO Reuse Library",
            {"gear", "involute", "spur gear", "齿轮", "渐开线齿轮"}, assemblyWbs));

        // --- 9. Tools, Engineering Analysis & 3D PMI (UG_TOOLS_* / UG_ANALYZE_* / UG_PMI_*) ---
        v.push_back(makeCmd("UG_TOOLS_EXPRESSIONS", "表达式", "Expressions", "打开参数化公式编辑器（支持变量依赖拓扑重算、单位换算与条件函数）(Ctrl+E)", "Ctrl+E",
            CadIconId::Expressions, true, "工具与分析", "Tools & Analysis", "工程参数", "Parameters",
            {"expressions", "formula", "表达式", "参数", "公式"}, modelAndSketchWbs));
        v.push_back(makeCmd("UG_TOOLS_MATERIAL", "指派材料", "Assign Material", "从内置金属/工程塑料材料库指派密度、弹性模量与屈服强度并计算质量属性", "",
            CadIconId::MaterialAssign, true, "工具与分析", "Tools & Analysis", "工程参数", "Parameters",
            {"material", "density", "mass", "指派材料", "材质", "密度"}, all3D));
        v.push_back(makeCmd("UG_TOOLS_LAYERS", "图层设置", "Layer Settings", "管理 1~256 图层可见性、可选性与分类分配 (Ctrl+L)", "Ctrl+L",
            CadIconId::Layers, false, "工具与分析", "Tools & Analysis", "工程参数", "Parameters",
            {"layer", "图层", "图层设置", "隐藏"}, modelAndSketchWbs));
        v.push_back(makeCmd("UG_TOOLS_JOURNAL_RECORD", "录制/回放日志", "Journal Macro", "导出或回放 JSON 自动化建模事务脚本 (Journal)", "Alt+F8",
            CadIconId::JournalMacro, false, "工具与分析", "Tools & Analysis", "工程参数", "Parameters",
            {"journal", "macro", "script", "日志", "宏"}, all3D));

        v.push_back(makeCmd("UG_ANALYZE_MEASURE", "测量", "Measure", "精确测量点/边/面/体最小距离、法向夹角、直径、面积、体积与重心坐标 (M)", "M",
            CadIconId::Measure, true, "工具与分析", "Tools & Analysis", "检验与云图", "Inspect & Cloud",
            {"measure", "distance", "mass", "测量", "距离", "体积", "重量"}, modelAndSketchWbs));
        v.push_back(makeCmd("UG_ANALYZE_MASS_PROPS", "质量属性", "Mass Properties", "计算当前实体的精确体积、表面积、质量、重心 (COG) 与惯性张量", "",
            CadIconId::MaterialAssign, false, "工具与分析", "Tools & Analysis", "检验与云图", "Inspect & Cloud",
            {"mass", "volume", "inertia", "cog", "质量属性", "重心", "转动惯量"}, all3D));
        v.push_back(makeCmd("UG_ANALYZE_DRAFT", "拔模分析", "Draft Analysis", "计算相对于脱模方向的拔模角分布并渲染三维彩虹云图", "",
            CadIconId::AnalyzeDraft, true, "工具与分析", "Tools & Analysis", "检验与云图", "Inspect & Cloud",
            {"draft analysis", "拔模分析", "模具检测"}, {W::Modeling, W::ShapeStudio, W::PmiAnalysis}));
        v.push_back(makeCmd("UG_ANALYZE_THICKNESS", "壁厚分析", "Wall Thickness", "射线投射计算全模型局部壁厚分布并渲染三维彩虹云图", "",
            CadIconId::AnalyzeThickness, true, "工具与分析", "Tools & Analysis", "检验与云图", "Inspect & Cloud",
            {"thickness", "wall", "壁厚分析", "肉厚"}, {W::Modeling, W::PmiAnalysis}));
        v.push_back(makeCmd("UG_ANALYZE_CURVATURE", "曲率与梳分析", "Curvature & Comb", "渲染曲面平均/高斯曲率云图或选定边的三维曲率梳刺线", "",
            CadIconId::AnalyzeCurvature, true, "工具与分析", "Tools & Analysis", "检验与云图", "Inspect & Cloud",
            {"curvature", "comb", "曲率分析", "曲率梳"}, {W::Modeling, W::ShapeStudio, W::PmiAnalysis}));
        v.push_back(makeCmd("UG_ANALYZE_DEVIATION", "偏差分析", "Deviation Gauge", "对比两个实体表面之间的三维法向偏差云图", "",
            CadIconId::AnalyzeDeviation, false, "工具与分析", "Tools & Analysis", "检验与云图", "Inspect & Cloud",
            {"deviation", "偏差分析", "比对"}, {W::Modeling, W::ShapeStudio, W::PmiAnalysis}));
        v.push_back(makeCmd("UG_ANALYZE_ZEBRA", "反射斑马纹", "Zebra Stripes", "开启实时视线反射斑马条纹评估曲面 G1/G2 连续性", "",
            CadIconId::ViewZebra, true, "工具与分析", "Tools & Analysis", "检验与云图", "Inspect & Cloud",
            {"zebra", "reflection", "斑马纹", "反射条纹"}, {W::Modeling, W::ShapeStudio, W::PmiAnalysis}));

        v.push_back(makeCmd("UG_PMI_LINEAR_DIM", "PMI 三维尺寸", "PMI Linear Dimension", "在三维模型空间直接创建带引线的 MBD 三维产品制造尺寸标注", "",
            CadIconId::PmiDimension, true, "三维标注 PMI", "3D PMI", "MBD 标注", "MBD Annotations",
            {"pmi", "mbd", "3d dimension", "三维尺寸", "三维标注"}, {W::PmiAnalysis, W::Modeling, W::Assemblies}));
        v.push_back(makeCmd("UG_PMI_GDT_FCF", "PMI 形位公差", "PMI GD&T Frame", "在三维实体上附加 ISO/GB 14类几何特征公差控制框 (FCF) 与基准符号", "",
            CadIconId::PmiGdt, true, "三维标注 PMI", "3D PMI", "MBD 标注", "MBD Annotations",
            {"pmi", "gdt", "fcf", "形位公差", "几何公差", "位置度", "平面度"}, {W::PmiAnalysis, W::Modeling, W::Assemblies}));

        // --- 10. View & Section Controls (UG_VIEW_*) ---
        v.push_back(makeCmd("UG_VIEW_FIT", "适合窗口", "Fit View", "自动缩放并居中相机以完整显示全部三维几何体或图纸 (Ctrl+F)", "Ctrl+F",
            CadIconId::ViewFit, true, "视图", "View", "视图导航", "Navigation",
            {"fit", "zoom", "适合窗口", "全屏居中"}, viewWbs));
        v.push_back(makeCmd("UG_VIEW_SNAP_ORTHO", "捕捉正交视图", "Snap Orthographic", "将当前相机姿态自动对齐至最近的标准正交平面视图 (F8)", "F8",
            CadIconId::ViewFit, false, "视图", "View", "视图导航", "Navigation",
            {"f8", "ortho", "正交", "摆正视图"}, viewWbs));
        v.push_back(makeCmd("UG_VIEW_SECTION_TOGGLE", "动态截面", "Dynamic Section", "开启或关闭 GLSL 实时剖切平面裁剪透视腔体内部结构 (Ctrl+H)", "Ctrl+H",
            CadIconId::ViewSection, true, "视图", "View", "显示样式", "Display Style",
            {"section", "clip", "动态截面", "剖切"}, viewWbs));
        v.push_back(makeCmd("UG_VIEW_SHADED_EDGES", "带边着色", "Shaded with Edges", "切换为标准工作室金属光照带锐边着色显示模式", "",
            CadIconId::ViewShadedEdges, false, "视图", "View", "显示样式", "Display Style",
            {"shaded", "edges", "带边着色"}, viewWbs));
        v.push_back(makeCmd("UG_VIEW_WIREFRAME", "静态线框", "Static Wireframe", "切换为纯 B-Rep 拓扑边界线框透视显示模式", "",
            CadIconId::ViewWireframe, false, "视图", "View", "显示样式", "Display Style",
            {"wireframe", "线框", "静态线框"}, viewWbs));
        v.push_back(makeCmd("UG_VIEW_XRAY", "半透明透视", "Translucent X-Ray", "切换为半透明透视 X-Ray 模式以观察内部孔道与装配配合", "",
            CadIconId::ViewShadedEdges, false, "视图", "View", "显示样式", "Display Style",
            {"xray", "translucent", "半透明", "透视"}, viewWbs));

        // --- 11. 2D Engineering Drafting (UG_DRAFT_*) ---
        v.push_back(makeCmd("UG_DRAFT_NEW_SHEET", "新建图纸页", "New Sheet", "创建符合 GB/T 14689 标准图框与标题栏的 A4~A0 图纸页", "",
            CadIconId::DraftNewSheet, true, "制图", "Drafting", "图纸与视图", "Sheet & Views",
            {"new sheet", "a3", "a4", "新建图纸", "图框"}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_AUTO_3VIEW", "标准三视图", "Standard 3-View", "通过 OCCT HLRBRep_Algo 精确消隐一键生成主视图、俯视图、左视图与等轴测图", "",
            CadIconId::DraftThreeViewAuto, true, "制图", "Drafting", "图纸与视图", "Sheet & Views",
            {"3view", "three view", "hlr", "标准三视图", "一键三视图"}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_BASE_VIEW", "基本视图", "Base View", "在图纸上放置指定投影方向与比例的精确消隐基本视图", "",
            CadIconId::DraftBaseView, true, "制图", "Drafting", "图纸与视图", "Sheet & Views",
            {"base view", "基本视图", "主视图"}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_PROJ_VIEW", "投影视图", "Projected View", "由父视图正交投影派俯视、左视、右视或仰视图", "",
            CadIconId::DraftProjView, true, "制图", "Drafting", "图纸与视图", "Sheet & Views",
            {"projected view", "投影视图"}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_SECTION_VIEW", "剖视图", "Section View", "沿剖切平面布尔切割实体并自动填充 45° ANSI31 金属剖面线生成 A-A 剖视图", "",
            CadIconId::DraftSectionView, true, "制图", "Drafting", "图纸与视图", "Sheet & Views",
            {"section view", "hatch", "剖视图", "全剖", "剖面线"}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_DETAIL_VIEW", "局部放大图", "Detail View", "以圆形边界局部放大显示细小槽、倒角或螺纹退刀槽结构", "",
            CadIconId::DraftDetailView, false, "制图", "Drafting", "图纸与视图", "Sheet & Views",
            {"detail view", "局部放大图", "放大视图"}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_SMART_DIM", "线性尺寸", "Smart Linear Dimension", "在工程图视图上标注带公差代号（如 ±0.05、H7/g6）的线性尺寸", "",
            CadIconId::DraftSmartDim, true, "制图", "Drafting", "尺寸与公差", "Dimensions & GD&T",
            {"dimension", "linear", "线性尺寸", "工程图标注"}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_DIAMETER_DIM", "直径/半径标注", "Diameter / Radius", "在工程图圆孔或圆弧上添加 Φ 直径或 R 半径标注", "",
            CadIconId::DraftSmartDim, true, "制图", "Drafting", "尺寸与公差", "Dimensions & GD&T",
            {"diameter", "radius", "phi", "直径标注", "半径标注"}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_GDT", "形位公差框", "Feature Control Frame", "放置国标 GB/T 1182 形位公差特征控制框（平面度、位置度、同轴度、跳动等）", "",
            CadIconId::DraftGdt, true, "制图", "Drafting", "尺寸与公差", "Dimensions & GD&T",
            {"gdt", "tolerance", "形位公差", "几何公差"}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_ROUGHNESS", "表面粗糙度", "Surface Finish", "放置国标表面粗糙度符号（Ra 0.8 / Ra 1.6 / Ra 3.2 / Ra 6.3）", "",
            CadIconId::DraftRoughness, true, "制图", "Drafting", "尺寸与公差", "Dimensions & GD&T",
            {"roughness", "ra", "表面粗糙度", "光洁度"}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_BALLOON", "零件序号球标", "Item Balloon", "添加关联装配组件序号的圆形引线球标", "",
            CadIconId::DraftBalloon, true, "制图", "Drafting", "表格与注释", "Tables & Notes",
            {"balloon", "球标", "零件序号", "引线"}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_BOM_UPDATE", "BOM 明细表", "Parts List (BOM)", "从装配体自动汇总件号、名称、材料、数量与单重生成标题栏上方明细栏", "",
            CadIconId::DraftBomTable, true, "制图", "Drafting", "表格与注释", "Tables & Notes",
            {"bom", "parts list", "明细表", "明细栏", "物料清单"}, {W::Drafting}));

        v.push_back(makeCmd("UG_ADM_REPLACE_FACE", "替换面", "Replace Face", "用参考平面或自由曲面替换选定面", "",
            CadIconId::SyncReplaceFace, false, "同步建模", "Synchronous", "直接编辑", "Direct Edit",
            {}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_MAKE_COPLANAR", "设为共面", "Make Coplanar", "移动面至固定目标平面", "",
            CadIconId::SyncCoplanar, false, "同步建模", "Synchronous", "直接编辑", "Direct Edit",
            {}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_MAKE_COAXIAL", "设为同轴", "Make Coaxial", "对齐孔或轴的中心线", "",
            CadIconId::SyncCoaxial, false, "同步建模", "Synchronous", "直接编辑", "Direct Edit",
            {}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_RELATION_OTHER", "平行/垂直/相切/对称", "Geometric Face Relations", "在两个面之间建立几何关系", "",
            CadIconId::SyncRelation, false, "同步建模", "Synchronous", "直接编辑", "Direct Edit",
            {}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_LINEAR_DIM", "同步线性尺寸", "Synchronous Linear Dimension", "测量固定面与移动面的距离并驱动移动面", "",
            CadIconId::SyncLinearDim, false, "同步建模", "Synchronous", "驱动尺寸", "Driving Dimensions",
            {}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_ANGULAR_DIM", "同步角度尺寸", "Synchronous Angular Dimension", "通过目标夹角驱动移动面", "",
            CadIconId::SyncAngularDim, false, "同步建模", "Synchronous", "驱动尺寸", "Driving Dimensions",
            {}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_RADIAL_DIM", "同步径向/直径尺寸", "Synchronous Radial Dimension", "通过目标半径或直径驱动圆柱面", "",
            CadIconId::SyncRadialDim, false, "同步建模", "Synchronous", "驱动尺寸", "Driving Dimensions",
            {}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_COPY_PASTE_FACE", "复制粘贴面", "Copy & Paste Face", "平移或旋转复制孔、凹槽或凸台", "",
            CadIconId::SyncCopyPasteFace, false, "同步建模", "Synchronous", "直接编辑", "Direct Edit",
            {}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_MIRROR_FACE", "镜像面", "Mirror Face", "跨平面镜像选定特征面", "",
            CadIconId::SyncMirrorFace, false, "同步建模", "Synchronous", "直接编辑", "Direct Edit",
            {}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_PATTERN_FACE", "阵列面", "Pattern Face", "线性或圆周阵列选定特征面", "",
            CadIconId::SyncPatternFace, false, "同步建模", "Synchronous", "直接编辑", "Direct Edit",
            {}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_RESIZE_CHAMFER", "调整倒斜角大小", "Resize Chamfer", "输入新的倒斜角距离", "",
            CadIconId::SyncResizeChamfer, false, "同步建模", "Synchronous", "直接编辑", "Direct Edit",
            {}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_RADIATE_FACE", "辐射面", "Radiate Face", "相对指定轴径向移动选定面", "",
            CadIconId::SyncRadiateFace, false, "同步建模", "Synchronous", "直接编辑", "Direct Edit",
            {}, synchronousWbs));
        v.push_back(makeCmd("UG_ADM_OPTIMIZE_FACE", "优化与简化面", "Optimize Face", "合并冗余拓扑并简化实体", "",
            CadIconId::SyncOptimizeBody, false, "同步建模", "Synchronous", "直接编辑", "Direct Edit",
            {}, synchronousWbs));
        v.push_back(makeCmd("UG_CURVE_LINE_ARC", "空间直线与圆弧", "3D Line / Arc / Circle / Point Set", "指定空间点构造直线、圆弧、圆或等弧长点集", "",
            CadIconId::CurveLineArc, false, "曲线与曲面", "Curves & Surfaces", "三维曲线", "3D Curves",
            {}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_CURVE_PROJECT", "投影曲线", "Project 3D Curve", "沿指定方向将曲线投影到曲面", "",
            CadIconId::CurveProject, false, "曲线与曲面", "Curves & Surfaces", "三维曲线", "3D Curves",
            {}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_CURVE_COMBINED_PROJ", "组合投影曲线", "Combined Projection", "求两条曲线沿各自方向投影后的交线", "",
            CadIconId::CurveCombinedProj, false, "曲线与曲面", "Curves & Surfaces", "三维曲线", "3D Curves",
            {}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_CURVE_WRAP_UNWRAP", "缠绕/展开曲线", "Wrap / Unwrap Curve", "在平面与圆柱面之间映射曲线", "",
            CadIconId::CurveWrap, false, "曲线与曲面", "Curves & Surfaces", "三维曲线", "3D Curves",
            {}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_CURVE_LAW", "规律方程曲线", "Law Curve x(t),y(t),z(t)", "按参数方程或预设生成规律曲线", "",
            CadIconId::CurveLaw, false, "曲线与曲面", "Curves & Surfaces", "三维曲线", "3D Curves",
            {}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_CURVE_COMPOSITE", "复合连接曲线", "Composite / Isoparametric Curve", "连接曲线或提取曲面的等参数曲线", "",
            CadIconId::CurveComposite, false, "曲线与曲面", "Curves & Surfaces", "三维曲线", "3D Curves",
            {}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_SURF_BOUNDED_PLANE", "有界平面", "Bounded Plane", "从闭合平面轮廓生成片体", "",
            CadIconId::SurfBoundedPlane, false, "曲线与曲面", "Curves & Surfaces", "曲面编辑", "Surface Edit",
            {}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_SURF_THROUGH_CURVE_MESH", "通过曲线网格", "Through Curve Mesh", "从主曲线串 U 和交叉曲线串 V 构建曲面", "",
            CadIconId::SurfCurveMesh, false, "曲线与曲面", "Curves & Surfaces", "曲面编辑", "Surface Edit",
            {}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_SURF_EXTEND", "延伸片体", "Extend Sheet", "延伸所选片体边界", "",
            CadIconId::SurfExtend, false, "曲线与曲面", "Curves & Surfaces", "曲面编辑", "Surface Edit",
            {}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_SURF_UNTRIM", "取消修剪", "Untrim Sheet", "恢复底层曲面的自然边界", "",
            CadIconId::SurfUntrim, false, "曲线与曲面", "Curves & Surfaces", "曲面编辑", "Surface Edit",
            {}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_SURF_UNSEW", "取消缝合", "Unsew", "将选定面分离成片体", "",
            CadIconId::SurfUnsew, false, "曲线与曲面", "Curves & Surfaces", "曲面编辑", "Surface Edit",
            {}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_SURF_BRIDGE", "桥接曲面", "Bridge Surface", "在两片体边界间建立相切过渡", "",
            CadIconId::SurfBridge, false, "曲线与曲面", "Curves & Surfaces", "曲面编辑", "Surface Edit",
            {}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_SURF_SWEPT_GUIDES", "双轨扫掠曲面", "Multi-Guide Swept", "沿导轨扫掠截面曲线", "",
            CadIconId::SurfSweptGuides, false, "曲线与曲面", "Curves & Surfaces", "曲面编辑", "Surface Edit",
            {}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_SURF_POLE_EDIT", "X-Form 极点塑形", "NURBS Pole Editing", "拖动三维控制笼的极点以调整曲面", "",
            CadIconId::SurfPoleEdit, false, "曲线与曲面", "Curves & Surfaces", "曲面编辑", "Surface Edit",
            {}, {W::Modeling, W::ShapeStudio}));
        v.push_back(makeCmd("UG_SMD_PREFERENCES", "钣金首选项", "Sheet Metal Preferences", "调整厚度、折弯半径、K 因子与止裂槽", "",
            CadIconId::SmdPreferences, false, "钣金", "Sheet Metal", "基体与折弯", "Base & Bend",
            {}, {W::SheetMetal}));
        v.push_back(makeCmd("UG_SMD_JOG", "二次折弯台阶", "Jog", "在选定棱边上创建两个反向折弯", "",
            CadIconId::SmdJog, false, "钣金", "Sheet Metal", "基体与折弯", "Base & Bend",
            {}, {W::SheetMetal}));
        v.push_back(makeCmd("UG_SMD_SKETCH_BEND", "草图折弯线", "Sketched Bend", "沿指定的 UV 直线折弯", "",
            CadIconId::SmdSketchBend, false, "钣金", "Sheet Metal", "基体与折弯", "Base & Bend",
            {}, {W::SheetMetal}));
        v.push_back(makeCmd("UG_SMD_CLOSED_CORNER", "闭合与断裂拐角", "Closed & Break Corner", "闭合相邻弯边或设置拐角半径", "",
            CadIconId::SmdClosedCorner, false, "钣金", "Sheet Metal", "基体与折弯", "Base & Bend",
            {}, {W::SheetMetal}));
        v.push_back(makeCmd("UG_SMD_CONVERT_SOLID", "实体转钣金+撕边", "Convert to Sheet Metal", "指定基准面与撕边生成可展开钣金", "",
            CadIconId::SmdConvertSolid, false, "钣金", "Sheet Metal", "基体与折弯", "Base & Bend",
            {}, {W::SheetMetal}));
        v.push_back(makeCmd("UG_SMD_BEND_TABLE", "折弯工序表与回放", "Bend Sequence Table", "查看各道折弯参数并逐步回放", "",
            CadIconId::SmdBendTable, false, "钣金", "Sheet Metal", "展开与冲压", "Unbend & Punch",
            {}, {W::SheetMetal}));
        v.push_back(makeCmd("UG_SMD_EXPORT_LASER_DXF", "导出 1:1 激光展开 DXF", "Export Laser Flat DXF", "直接导出毫米原尺寸激光下料展开图", "",
            CadIconId::SmdLaserDxf, true, "钣金", "Sheet Metal", "展开与冲压", "Unbend & Punch",
            {}, {W::SheetMetal}));

        v.push_back(makeCmd("UG_ASSY_MAKE_WORK_PART", "设为工作部件 / 返回总成", "Make Work Part / Return", "原位编辑所选零件，再次执行返回总成", "",
            CadIconId::AssyWorkPart, false, "装配", "Assemblies", "组件设计", "Component Design",
            {}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_RETURN_PARENT", "返回总成装配", "Return to Assembly", "结束原位编辑并更新关联几何链接", "",
            CadIconId::AppAssembly, false, "装配", "Assemblies", "组件设计", "Component Design",
            {}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_NEW_SUBASSEMBLY", "新建子装配", "Create Sub-Assembly", "在装配层级中新建组件分组", "",
            CadIconId::AssySubAssembly, false, "装配", "Assemblies", "组件设计", "Component Design",
            {}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_PATTERN_COMPONENT", "组件阵列", "Pattern Component", "沿直线、圆周或宿主孔位复制组件", "",
            CadIconId::PatternLinear, false, "装配", "Assemblies", "组件设计", "Component Design",
            {}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_MIRROR_COMPONENT", "镜像装配组件", "Mirror Component", "关于指定平面镜像组件实例", "",
            CadIconId::MirrorBody, false, "装配", "Assemblies", "组件设计", "Component Design",
            {}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_REPLACE_COMPONENT", "替换组件", "Replace Component", "替换实例的零件并保留现有装配配合", "",
            CadIconId::AssyAddComp, false, "装配", "Assemblies", "组件设计", "Component Design",
            {}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_WAVE_LINKER", "关联几何链接器", "Inter-part Geometry Linker", "关联源组件几何到目标零件", "",
            CadIconId::CurveComposite, false, "装配", "Assemblies", "组件设计", "Component Design",
            {}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_CUT", "装配切除", "Assembly Cut", "用同一孔或型腔切除所选组件", "",
            CadIconId::BoolSubtract, false, "装配", "Assemblies", "组件设计", "Component Design",
            {}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_EDIT_EXPLOSION", "手动编辑爆炸步", "Edit Explosion Step", "设置组件的 X、Y、Z 爆炸位移", "",
            CadIconId::AssyExplode, false, "装配", "Assemblies", "装配状态与运动", "State & Motion",
            {}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_SHOW_DOF", "显示自由度", "Show Degrees of Freedom", "分析剩余平移和转动自由度", "",
            CadIconId::AssyMoveComp, false, "装配", "Assemblies", "装配状态与运动", "State & Motion",
            {}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_ARRANGEMENTS", "装配布置方案", "Arrangements", "保存或恢复具有名称的装配位置与状态", "",
            CadIconId::Layers, false, "装配", "Assemblies", "装配状态与运动", "State & Motion",
            {}, assemblyWbs));
        v.push_back(makeCmd("UG_ASSY_MOTION_PREVIEW", "机构运动与齿轮啮合预览", "Kinematic Motion / Gear Coupler", "按角度步进驱动组件并实时检查干涉", "",
            CadIconId::ReuseGear, false, "装配", "Assemblies", "装配状态与运动", "State & Motion",
            {}, assemblyWbs));
        v.push_back(makeCmd("UG_DRAFT_HALF_SECTION", "半剖视图", "Half Section View", "放置半剖投影视图", "",
            CadIconId::DraftSectionView, false, "制图", "Drafting", "图纸与视图", "Sheet & Views",
            {}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_BREAKOUT_SECTION", "局部剖视图", "Break-Out Section", "放置局部剖切视图", "",
            CadIconId::DraftDetailView, false, "制图", "Drafting", "图纸与视图", "Sheet & Views",
            {}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_BROKEN_VIEW", "长轴断裂视图", "Broken View", "缩短长轴视图并显示断裂线", "",
            CadIconId::DraftBaseView, false, "制图", "Drafting", "图纸与视图", "Sheet & Views",
            {}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_ANGULAR_DIM", "角度尺寸", "Angular Dimension", "标注两方向之间的夹角", "",
            CadIconId::SyncAngularDim, false, "制图", "Drafting", "尺寸与公差", "Dimensions & GD&T",
            {}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_CHAMFER_DIM", "倒角 C 标注", "Chamfer Dimension", "标注倒角尺寸", "",
            CadIconId::Chamfer, false, "制图", "Drafting", "尺寸与公差", "Dimensions & GD&T",
            {}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_ORDINATE_DIM", "坐标尺寸", "Ordinate Dimension", "自基准标注坐标尺寸", "",
            CadIconId::DraftSmartDim, false, "制图", "Drafting", "尺寸与公差", "Dimensions & GD&T",
            {}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_HOLE_CALLOUT", "孔与螺纹标注", "Hole & Thread Callout", "关联孔特征生成孔或螺纹引出标注", "",
            CadIconId::Thread, false, "制图", "Drafting", "尺寸与公差", "Dimensions & GD&T",
            {}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_DATUM_SYMBOL", "基准符号 [A]", "Datum Feature Symbol", "放置带字母框的基准三角符号", "",
            CadIconId::DraftGdt, false, "制图", "Drafting", "尺寸与公差", "Dimensions & GD&T",
            {}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_WELD_SYMBOL", "国标焊接符号", "Weld Symbol GB/T 324", "放置 GB/T 324 焊接引出符号", "",
            CadIconId::DraftRoughness, false, "制图", "Drafting", "尺寸与公差", "Dimensions & GD&T",
            {}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_EDIT_TITLEBLOCK", "编辑标题栏与技术要求", "Edit Title Block", "编辑当前图纸页标题栏和技术要求", "",
            CadIconId::DraftNewSheet, false, "制图", "Drafting", "表格与注释", "Tables & Notes",
            {}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_EXPORT_BOM_CSV", "导出 BOM 清单 CSV", "Export BOM CSV", "将当前图纸的明细栏导出为 CSV", "",
            CadIconId::DraftBomTable, false, "制图", "Drafting", "表格与注释", "Tables & Notes",
            {}, {W::Drafting}));
        v.push_back(makeCmd("UG_DRAFT_EXPORT_MULTIPDF", "批量导出多页 PDF", "Export Multi-Sheet PDF", "按图纸页顺序输出一份多页 PDF", "",
            CadIconId::ExportPdf, false, "制图", "Drafting", "表格与注释", "Tables & Notes",
            {}, {W::Drafting}));
        v.push_back(makeCmd("UG_ANALYZE_SECTION_INERTIA", "截面惯性特性", "Section Inertia", "计算截面形心、主惯性矩、截面模量与回转半径", "",
            CadIconId::AnalyzeSection, false, "工具与分析", "Tools & Analysis", "检验与云图", "Inspect & Cloud",
            {}, all3D));
        v.push_back(makeCmd("UG_ANALYZE_EXAMINE_GEOMETRY", "检查几何体", "Examine Geometry", "定位自由边、细小面和无效拓扑", "",
            CadIconId::AssyInterference, false, "工具与分析", "Tools & Analysis", "检验与云图", "Inspect & Cloud",
            {}, all3D));
        v.push_back(makeCmd("UG_ANALYZE_MIN_RADIUS", "最小曲率半径检测", "Minimum Radius CNC Check", "测量最小凹面半径及最大安全刀具直径", "",
            CadIconId::AnalyzeCurvature, false, "工具与分析", "Tools & Analysis", "检验与云图", "Inspect & Cloud",
            {}, all3D));

        // Sketch is a modal task. Its Finish command returns to the application.
        auto application = [&](W target, const char* id, const char* zh, const char* en, const char* tip,
                               const char* shortcut, CadIconId icon, const char* groupZh, const char* groupEn) {
            auto cmd = makeCmd(id, zh, en, tip, shortcut, icon, true, "应用模块", "Application",
                               groupZh, groupEn, {"应用模块", "application"}, applicationWbs);
            cmd.applicationTarget = target;
            v.push_back(std::move(cmd));
        };
        application(W::Modeling, "UG_APP_MODELING", "建模", "Modeling",
                    "切换到三维参数化实体与特征建模环境 (Ctrl+Alt+M)", "Ctrl+Alt+M", CadIconId::AppModeling, "设计", "Design");
        application(W::Assemblies, "UG_APP_ASSEMBLIES", "装配", "Assemblies",
                    "切换到装配总成结构、配合约束与爆炸图环境", "", CadIconId::AppAssembly, "设计", "Design");
        application(W::SheetMetal, "UG_APP_SBSM", "钣金", "Sheet Metal",
                    "切换到钣金折弯特征与激光展开环境 (Ctrl+Alt+N)", "Ctrl+Alt+N", CadIconId::AppSheetMetal, "设计", "Design");
        application(W::ShapeStudio, "UG_APP_STUDIO", "外观造型", "Shape Studio",
                    "切换到自由曲线曲面造型与连续性分析环境", "", CadIconId::AppSurface, "设计", "Design");
        application(W::Drafting, "UG_APP_DRAFTING", "制图", "Drafting",
                    "切换到国标二维工程图投影、标注与明细表环境 (Ctrl+Shift+D)", "Ctrl+Shift+D", CadIconId::AppDrafting,
                    "制图与标注", "Drafting & PMI");
        application(W::PmiAnalysis, "UG_APP_PMI", "三维标注", "3D PMI",
                    "切换到三维产品制造信息标注与工程检验环境", "", CadIconId::AppPmi, "制图与标注", "Drafting & PMI");
        application(W::Gateway, "UG_APP_GATEWAY", "基本环境", "Gateway",
                    "返回开始门户与最近打开工程页", "", CadIconId::AppGateway, "门户", "Gateway");

        auto classic = [&](const char* id, const char* zh, const char* en, const char* shortcut, CadIconId icon) {
            auto cmd = makeCmd(id, zh, en, zh, shortcut, icon, false, "", "", "", "", {}, allWbs);
            cmd.showInRibbon = false;
            v.push_back(std::move(cmd));
        };
        classic("UG_FILE_SAVE_AS", "另存为", "Save Workspace As", "Ctrl+Shift+A", CadIconId::FileSave);
        classic("UG_FILE_IMPORT_STL", "导入 STL/OBJ", "Import STL or OBJ", "", CadIconId::ImportMesh);
        classic("UG_EDIT_DELETE", "删除对象", "Delete Object", "Ctrl+D", CadIconId::SyncDeleteFace);
        classic("UG_EDIT_MOVE_OBJECT", "移动对象", "Move Object", "Ctrl+T", CadIconId::MoveObject);
        classic("UG_EDIT_OBJECT_DISPLAY", "编辑对象显示", "Edit Object Display", "Ctrl+J", CadIconId::ColorFace);
        classic("UG_EDIT_MD_SHOWHIDE_ALL", "显示和隐藏", "Show and Hide by Type", "Ctrl+W", CadIconId::ShowHide);
        classic("UG_EDIT_BLANK_SELECTED", "隐藏所选", "Hide Selected", "Ctrl+B", CadIconId::ShowHide);
        classic("UG_EDIT_UNBLANK_SELECTED", "显示所选", "Show Selected", "Ctrl+Shift+K", CadIconId::ShowHide);
        classic("UG_EDIT_REVERSE_BLANK_ALL", "反转显隐", "Invert Visibility", "Ctrl+Shift+B", CadIconId::ShowHide);
        classic("UG_EDIT_UNBLANK_ALL_OF_PART", "显示全部", "Show All", "Ctrl+Shift+U", CadIconId::ShowHide);
        classic("UG_SEL_SELECT_ALL", "全选实体", "Select All Bodies", "Ctrl+A", CadIconId::Block);
        classic("UG_SEL_FACE_PRIORITY", "面选择优先", "Face Priority", "Shift+G", CadIconId::ColorFace);
        classic("UG_SEL_EDGE_PRIORITY", "边选择优先", "Edge Priority", "Shift+E", CadIconId::ViewWireframe);
        classic("UG_SEL_BODY_PRIORITY", "体选择优先", "Body Priority", "Shift+B", CadIconId::Block);
        classic("UG_SEL_FEATURE_PRIORITY", "特征选择优先", "Feature Priority", "Shift+F", CadIconId::Extrude);
        classic("UG_SEL_COMPONENT_PRIORITY", "组件选择优先", "Component Priority", "Shift+C", CadIconId::AssyAddComp);
        classic("UG_TOOLS_REPEAT_LAST_COMMAND", "重复上一命令", "Repeat Last Command", "F4", CadIconId::Redo);
        classic("UG_WCS_DISPLAY", "显示/隐藏 WCS", "Display WCS", "W", CadIconId::WcsTriad);
        classic("UG_WCS_DYNAMICS", "动态手柄操作 WCS", "WCS Dynamics", "", CadIconId::WcsTriad);
        classic("UG_WCS_ORIENT", "对齐 WCS 到所选面/点", "Orient WCS to Geometry", "", CadIconId::WcsTriad);
        classic("UG_WCS_SAVE_CSYS", "将当前 WCS 保存为基准坐标系", "Save WCS as Datum CSYS", "", CadIconId::DatumCsys);
        classic("UG_INFO_OBJECT", "对象信息", "Object Information", "Ctrl+I", CadIconId::InfoWindow);
        classic("UG_INFO_HISTORY", "特征树与表达式完整报表", "Feature and Expression Report", "Ctrl+Shift+S", CadIconId::InfoWindow);
        classic("UG_PREFERENCES_USER_INTERFACE", "首选项设置", "User Interface Preferences", "Ctrl+2", CadIconId::Preferences);
        classic("UG_PREFERENCES_VISUALIZATION", "背景与可视化首选项", "Visualization Preferences", "Ctrl+Shift+V", CadIconId::Preferences);
        classic("UG_VIEW_TRIMETRIC", "正三轴测", "Trimetric View", "Home", CadIconId::ViewFit);
        classic("UG_VIEW_ISOMETRIC", "等轴测", "Isometric View", "End", CadIconId::ViewFit);
        classic("UG_VIEW_TOP", "俯视图", "Top View", "Ctrl+Alt+T", CadIconId::ViewFit);
        classic("UG_VIEW_FRONT", "前视图", "Front View", "Ctrl+Alt+F", CadIconId::ViewFit);
        classic("UG_VIEW_RIGHT", "右视图", "Right View", "Ctrl+Alt+R", CadIconId::ViewFit);
        classic("UG_VIEW_LEFT", "左视图", "Left View", "Ctrl+Alt+L", CadIconId::ViewFit);
        classic("UG_VIEW_BOTTOM", "仰视图", "Bottom View", "", CadIconId::ViewFit);
        classic("UG_VIEW_BACK", "后视图", "Back View", "", CadIconId::ViewFit);
        classic("UG_VIEW_SET_TO_WCS", "对齐视图到 WCS", "Orient View to WCS", "Alt+Home", CadIconId::WcsTriad);
        classic("UG_VIEW_WIREFRAME_DIMMED", "淡化隐藏线框", "Dimmed Hidden Wireframe", "", CadIconId::WireframeDimmed);
        classic("UG_VIEW_SHADED_ONLY", "艺术外观", "Shaded Only", "", CadIconId::ViewShadedEdges);
        classic("UG_VIEW_PROJECTION", "透视/平行正交投影切换", "Toggle Projection", "", CadIconId::ViewFit);
        classic("UG_VIEW_HIGH_QUALITY_IMAGE", "导出高清渲染图", "Export High Resolution Image", "Ctrl+Shift+H", CadIconId::ExportPdf);
        classic("UG_WINDOW_NEXT_TAB", "下一个文档标签页", "Next Document", "Ctrl+Tab", CadIconId::AppGateway);
        classic("UG_HELP_SHORTCUTS", "鼠标手势与快捷键速查", "Mouse and Keyboard Reference", "F1", CadIconId::InfoWindow);
        classic("UG_REUSE_CSINK_SCREW", "沉头螺钉", "Countersunk Screw", "", CadIconId::ReuseBolt);
        classic("UG_REUSE_FLAT_WASHER", "平垫圈", "Flat Washer", "", CadIconId::ReuseNut);
        classic("UG_REUSE_SPRING_WASHER", "弹簧垫圈", "Spring Washer", "", CadIconId::ReuseNut);
        classic("UG_REUSE_CYL_PIN", "圆柱销", "Dowel Pin", "", CadIconId::ReuseBolt);
        classic("UG_REUSE_FLAT_KEY", "平键", "Parallel Key", "", CadIconId::Block);
        classic("UG_REUSE_RETAINING_RING", "卡簧", "Retaining Ring", "", CadIconId::ReuseBearing);
        classic("UG_REUSE_STRUCTURAL_BEAM", "型材", "Structural Beam", "", CadIconId::Extrude);

        return v;
    }();
    return kCommands;
}

const CommandDef* CommandRegistry::findById(const QString& id) {
    const auto& cmds = allCommands();
    for (const auto& cmd : cmds) {
        if (cmd.id.compare(id, Qt::CaseInsensitive) == 0) {
            return &cmd;
        }
    }
    return nullptr;
}

std::vector<const CommandDef*> CommandRegistry::commandsWithPrefix(const QString& prefix) {
    std::vector<const CommandDef*> result;
    for (const auto& cmd : allCommands())
        if (cmd.id.startsWith(prefix)) result.push_back(&cmd);
    return result;
}

std::vector<const CommandDef*> CommandRegistry::commandsForWorkbench(AppWorkbench wb) {
    std::vector<const CommandDef*> out;
    const auto& cmds = allCommands();
    out.reserve(cmds.size());

    for (const auto& cmd : cmds) {
        if (!cmd.showInRibbon) continue;
        if (cmd.workbenches.empty()) {
            if (wb != AppWorkbench::Gateway && wb != AppWorkbench::Drafting) {
                out.push_back(&cmd);
            }
            continue;
        }
        if (std::find(cmd.workbenches.begin(), cmd.workbenches.end(), wb) != cmd.workbenches.end()) {
            out.push_back(&cmd);
        }
    }
    return out;
}

std::vector<const CommandDef*> CommandRegistry::search(const QString& query) {
    const QString q = query.trimmed();
    const auto& cmds = allCommands();

    if (q.isEmpty()) {
        std::vector<const CommandDef*> all;
        all.reserve(cmds.size());
        for (const auto& c : cmds) {
            all.push_back(&c);
        }
        return all;
    }

    struct ScoredCmd {
        int score = 0;
        const CommandDef* cmd = nullptr;
    };
    std::vector<ScoredCmd> hits;

    for (const auto& c : cmds) {
        int s = 0;
        if (c.id.compare(q, Qt::CaseInsensitive) == 0 ||
            c.titleZh.compare(q, Qt::CaseInsensitive) == 0 ||
            c.titleEn.compare(q, Qt::CaseInsensitive) == 0 ||
            (!c.shortcut.isEmpty() && c.shortcut.compare(q, Qt::CaseInsensitive) == 0)) {
            s += 100;
        }
        if (c.titleZh.startsWith(q, Qt::CaseInsensitive) ||
            c.titleEn.startsWith(q, Qt::CaseInsensitive)) {
            s += 60;
        } else if (c.titleZh.contains(q, Qt::CaseInsensitive) ||
                   c.titleEn.contains(q, Qt::CaseInsensitive)) {
            s += 40;
        }
        if (c.id.contains(q, Qt::CaseInsensitive)) {
            s += 30;
        }
        for (const QString& kw : c.searchKeywords) {
            if (kw.compare(q, Qt::CaseInsensitive) == 0) {
                s += 50;
            } else if (kw.contains(q, Qt::CaseInsensitive)) {
                s += 25;
            }
        }
        if (c.tooltipZh.contains(q, Qt::CaseInsensitive) ||
            c.ribbonGroupZh.contains(q, Qt::CaseInsensitive)) {
            s += 10;
        }
        if (s > 0) {
            hits.push_back({s, &c});
        }
    }

    std::stable_sort(hits.begin(), hits.end(), [](const ScoredCmd& a, const ScoredCmd& b) {
        return a.score > b.score;
    });

    std::vector<const CommandDef*> result;
    result.reserve(hits.size());
    for (const auto& h : hits) {
        result.push_back(h.cmd);
    }
    return result;
}

} // namespace ugnx::ui
