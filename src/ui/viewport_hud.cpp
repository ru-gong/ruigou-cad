#include "ugnx/ui/viewport_hud.h"

#include "ugnx/ui/command_registry.h"
#include "ugnx/ui/ui_design_tokens.h"
#include "ugnx/ui/viewport_3d.h"
#include <QActionGroup>
#include <QHBoxLayout>
#include <QMenu>
#include <QPushButton>
#include <QSignalBlocker>
#include <QStyle>
#include <QToolButton>

namespace ugnx::ui {

namespace {
QString buttonStyle(const ds::UiPalette& p) {
    return QStringLiteral(
        "QToolButton { background: transparent; border: 0; border-radius: 5px; padding: 0; }"
        "QToolButton:hover { background: %1; } QToolButton:checked { background: %2; }"
        "QToolButton:pressed { background: %3; } QToolButton#UG_SKETCH_FINISH { background: %4; }"
        "QToolButton[compact=\"true\"]::menu-indicator { image: none; width: 0; height: 0; }")
        .arg(ds::css(p.hover), ds::css(p.checked), ds::css(p.pressed), ds::css(p.accent));
}

QFont chipFont() { return ds::uiFont(ds::type::caption + 0.5, QFont::DemiBold); }

int keycapWidth(const QString& key) {
    return std::max(ds::size::keycapH,
                    qCeil(QFontMetricsF(ds::uiFont(ds::type::caption, QFont::DemiBold)).horizontalAdvance(key)) + 10);
}
} // namespace

QToolButton* HeadsUpViewToolbar::addButton(const QString& id, CadIconId icon, const QString& tooltip) {
    auto* b = new QToolButton(this);
    b->setObjectName(id);
    b->setProperty("cadIcon", int(icon));
    b->setToolTip(tooltip);
    b->setAccessibleName(tooltip);
    b->setFocusPolicy(Qt::NoFocus);
    b->setFixedSize(ds::size::hudBtn, ds::size::hudBtn);
    b->setIconSize(QSize(ds::size::hudIcon, ds::size::hudIcon));
    row_->addWidget(b);
    if (id.startsWith(QStringLiteral("UG_"))) {
        connect(b, &QToolButton::clicked, this, [this, id] {
            emit commandRequested(id);
            syncState();
        });
    }
    return b;
}

QAction* HeadsUpViewToolbar::addCommand(QMenu* menu, const QString& id) {
    const auto* cmd = CommandRegistry::findById(id);
    auto* action = menu->addAction(cmd ? cmd->titleZh : id);
    action->setObjectName(id);
    action->setData(id);
    action->setProperty("cadIcon", int(cmd ? cmd->icon : CadIconId::ViewFit));
    connect(action, &QAction::triggered, this, [this, id] {
        emit commandRequested(id);
        syncState();
    });
    return action;
}

void HeadsUpViewToolbar::addSeparator() {
    auto* line = new QFrame(this);
    // Transparent parents would also disable the clickable buttons.
    line->setAttribute(Qt::WA_TransparentForMouseEvents);
    line->setFixedSize(1, 18);
    separators_.push_back(line);
    row_->addWidget(line);
}

HeadsUpViewToolbar::HeadsUpViewToolbar(Viewport3D* host)
    : QFrame(host), host_(host), row_(new QHBoxLayout(this)) {
    setObjectName(QStringLiteral("HeadsUpViewToolbar"));
    setFixedHeight(ds::size::hudBarH);
    row_->setContentsMargins(6, 3, 6, 3);
    finish_ = addButton(QStringLiteral("UG_SKETCH_FINISH"), CadIconId::SketchFinish, QStringLiteral("完成草图 (Ctrl+Q)"));
    addButton(QStringLiteral("UG_VIEW_FIT"), CadIconId::ViewFit, QStringLiteral("适合窗口 (F / Ctrl+F)"));
    ortho_ = addButton(QStringLiteral("UG_VIEW_SNAP_ORTHO"), CadIconId::UiOrthoLock, QStringLiteral("正视于最近正交面 (F8)"));
    auto menuButton = [this](const QString& id, CadIconId icon, const QString& tip) {
        auto* b = addButton(id, icon, tip);
        b->setMenu(new QMenu(b));
        b->setPopupMode(QToolButton::InstantPopup);
        return b;
    };
    auto* orientation = menuButton(QStringLiteral("ViewOrientation"), CadIconId::Block, QStringLiteral("视图方位"));
    for (const char* id : {"UG_VIEW_FRONT", "UG_VIEW_BACK", "UG_VIEW_LEFT", "UG_VIEW_RIGHT",
                           "UG_VIEW_TOP", "UG_VIEW_BOTTOM", "UG_VIEW_TRIMETRIC", "UG_VIEW_ISOMETRIC",
                           "UG_VIEW_SET_TO_WCS", "UG_DATUM_CSYS", "UG_VIEW_PROJECTION"}) {
        addCommand(orientation->menu(), QString::fromLatin1(id));
    }
    addSeparator();
    style_ = menuButton(QStringLiteral("RenderStyle"), CadIconId::ViewShadedEdges, QStringLiteral("渲染样式"));
    auto* group = new QActionGroup(style_->menu());
    auto addStyle = [&](RenderStyleMode mode, const QString& id) {
        auto* a = addCommand(style_->menu(), id);
        a->setCheckable(true);
        group->addAction(a);
        styles_.emplace_back(mode, a);
    };
    addStyle(RenderStyleMode::ShadedWithEdges, QStringLiteral("UG_VIEW_SHADED_EDGES"));
    addStyle(RenderStyleMode::ShadedOnly, QStringLiteral("UG_VIEW_SHADED_ONLY"));
    addStyle(RenderStyleMode::Wireframe, QStringLiteral("UG_VIEW_WIREFRAME"));
    addStyle(RenderStyleMode::WireframeDimmedHidden, QStringLiteral("UG_VIEW_WIREFRAME_DIMMED"));
    addStyle(RenderStyleMode::TranslucentXRay, QStringLiteral("UG_VIEW_XRAY"));
    addStyle(RenderStyleMode::ZebraAnalysis, QStringLiteral("UG_ANALYZE_ZEBRA"));
    section_ = addButton(QStringLiteral("UG_VIEW_SECTION_TOGGLE"), CadIconId::ViewSection, QStringLiteral("动态截面 (Ctrl+H)"));
    addSeparator();
    datums_ = addButton(QStringLiteral("DatumVisibility"), CadIconId::UiDatums, QStringLiteral("显示/隐藏基准"));
    sketches_ = addButton(QStringLiteral("SketchVisibility"), CadIconId::UiSketchCurves, QStringLiteral("显示/隐藏草图曲线"));
    wcs_ = addButton(QStringLiteral("UG_WCS_DISPLAY"), CadIconId::WcsTriad, QStringLiteral("显示 WCS (W)"));
    for (auto* b : {section_, datums_, sketches_, wcs_}) b->setCheckable(true);
    connect(datums_, &QToolButton::clicked, host, &Viewport3D::setDatumDisplayVisible);
    connect(sketches_, &QToolButton::clicked, host, &Viewport3D::setSketchDisplayVisible);
    addSeparator();
    auto* measure = addButton(QStringLiteral("UG_ANALYZE_MEASURE"), CadIconId::Measure, QStringLiteral("测量 (M)"));
    overflow_ = menuButton(QStringLiteral("MoreViewControls"), CadIconId::UiChevronDown, QStringLiteral("更多视图工具"));
    for (auto* b : {ortho_, section_, datums_, sketches_, wcs_, measure}) {
        auto* a = overflow_->menu()->addAction(b->toolTip());
        a->setCheckable(b->isCheckable());
        connect(a, &QAction::triggered, b, &QToolButton::click);
        overflowActions_.emplace_back(b, a);
    }
    setThemeMode(themeMode_);
}

void HeadsUpViewToolbar::setThemeMode(ThemeMode mode) {
    themeMode_ = mode;
    const auto p = ds::palette(mode);
    setStyleSheet(buttonStyle(p));
    for (auto* b : findChildren<QToolButton*>())
        b->setIcon(VectorIcons::icon(CadIconId(b->property("cadIcon").toInt()), p.dark));
    for (auto* a : findChildren<QAction*>())
        if (a->property("cadIcon").isValid())
            a->setIcon(VectorIcons::icon(CadIconId(a->property("cadIcon").toInt()), p.dark));
    for (auto* line : separators_) line->setStyleSheet(QStringLiteral("background: %1;").arg(ds::css(p.hudBorder)));
    syncState();
    update();
}

void HeadsUpViewToolbar::syncState() {
    finish_->setVisible(host_->isInSketchTask());
    section_->setChecked(host_->isDynamicSectionEnabled());
    datums_->setChecked(host_->isDatumDisplayVisible());
    sketches_->setChecked(host_->isSketchDisplayVisible());
    wcs_->setChecked(host_->isWcsVisible());
    CadIconId icon = CadIconId::AnalyzeDraft;
    for (auto [mode, action] : styles_) {
        const bool active = mode == host_->renderStyle();
        action->setChecked(active);
        if (active) icon = CadIconId(action->property("cadIcon").toInt());
    }
    style_->setIcon(VectorIcons::icon(icon, themeMode_ == ThemeMode::HorizonDark));
    for (auto [button, action] : overflowActions_) {
        action->setChecked(button->isChecked());
        action->setIcon(button->icon());
    }
    reposition(narrowY_);
}

void HeadsUpViewToolbar::reposition(int narrowY) {
    narrowY_ = narrowY;
    const int w = host_->width();
    const bool compact = w - 420 < (host_->isInSketchTask() ? 330 : 300);
    const int fullWidth = (host_->isInSketchTask() ? 10 : 9) * ds::size::hudBtn + 12;
    const bool atModelCenter = narrowY <= host_->height() / 2 &&
        narrowY + ds::size::hudBarH > host_->height() / 2;
    const bool overflow = w < 460 || (w < 640 && atModelCenter && 12 + fullWidth >= w / 2);
    row_->setContentsMargins(compact ? 3 : 6, 3, compact ? 3 : 6, 3);
    row_->setSpacing(compact ? 0 : 3);
    for (auto* line : separators_) line->setVisible(!overflow);
    for (auto [button, action] : overflowActions_) {
        const bool hide = overflow && (button != ortho_ || w < 392);
        button->setVisible(!hide);
        action->setVisible(hide);
    }
    overflow_->setVisible(overflow);
    for (auto* b : findChildren<QToolButton*>()) {
        if (b->menu() && b->property("compact").toBool() != compact) {
            b->setProperty("compact", compact);
            b->style()->unpolish(b);
            b->style()->polish(b);
        }
    }
    setFixedWidth(row_->sizeHint().width());
    move(w < 640 ? std::clamp(w - width(), 0, 12) : (w - width()) / 2,
         std::clamp(w < 640 ? narrowY : 8, 0, std::max(0, host_->height() - height())));
}

void HeadsUpViewToolbar::paintEvent(QPaintEvent*) {
    QPainter painter(this);
    ds::drawHudPanel(painter, rect(), ds::palette(themeMode_), 17);
}

SelectionChip::SelectionChip(Viewport3D* host) : QFrame(host), clear_(new QToolButton(this)) {
    setObjectName(QStringLiteral("SelectionChip"));
    clear_->setObjectName(QStringLiteral("ClearSelection"));
    clear_->setToolTip(QStringLiteral("清除选择"));
    clear_->setAccessibleName(clear_->toolTip());
    clear_->setFocusPolicy(Qt::NoFocus);
    clear_->setFixedSize(22, 22);
    clear_->setIconSize(QSize(14, 14));
    connect(clear_, &QToolButton::clicked, this, &SelectionChip::clearClicked);
    setThemeMode(themeMode_);
    hide();
}

void SelectionChip::setSummary(const QString& text, int slot1Count, int slot2Count) {
    summary_ = text;
    slot1_ = slot1Count;
    slot2_ = slot2Count;
    const auto description = slot1_ || slot2_ ? QStringLiteral("选择槽 1：%1 · 选择槽 2：%2").arg(slot1_).arg(slot2_) : text;
    setAccessibleName(description);
    setToolTip(description);
    reposition();
    setVisible(!text.isEmpty() || slot1_ || slot2_);
    update();
}

void SelectionChip::reposition() {
    const QFontMetrics fm(chipFont());
    int content = fm.horizontalAdvance(summary_);
    if (slot1_ || slot2_)
        content = fm.horizontalAdvance(QString::number(slot1_)) + fm.horizontalAdvance(QString::number(slot2_)) + 22;
    const int available = std::max(0, parentWidget()->width() - 24);
    const int w = std::min(available, 64 + content + keycapWidth(QStringLiteral("Esc")));
    setGeometry(std::max(0, parentWidget()->width() - 12 - w), std::max(0, parentWidget()->height() - 42), w, 30);
    clear_->move(std::max(0, w - 28), 4);
}

void SelectionChip::setThemeMode(ThemeMode mode) {
    themeMode_ = mode;
    clear_->setStyleSheet(buttonStyle(ds::palette(mode)));
    clear_->setIcon(VectorIcons::icon(CadIconId::UiClose, mode == ThemeMode::HorizonDark));
    update();
}

void SelectionChip::paintEvent(QPaintEvent*) {
    QPainter p(this);
    const auto pal = ds::palette(themeMode_);
    ds::drawHudPanel(p, rect(), pal, height() / 2.0);
    p.setRenderHint(QPainter::Antialiasing);
    p.setFont(chipFont());
    const QString esc = QStringLiteral("Esc");
    const int keyX = clear_->x() - keycapWidth(esc) - 4;
    // On narrow viewports keep the clear button and counts ahead of the shortcut.
    const int minimum = slot1_ || slot2_ ? 50 + p.fontMetrics().horizontalAdvance(QString::number(slot1_) + QString::number(slot2_))
                                        : 28 + p.fontMetrics().horizontalAdvance(QChar(0x2026));
    const bool showKey = keyX >= minimum;
    if (showKey) ds::drawKeycap(p, QPointF(keyX, (height() - ds::size::keycapH) / 2.0), esc, pal);
    const int right = (showKey ? keyX : clear_->x()) - 4;
    int x = 12;
    auto segment = [&](const QColor& color, const QString& text) {
        if (right <= x + 12) return;
        p.setPen(Qt::NoPen);
        p.setBrush(color);
        p.drawEllipse(QPointF(x + 4, 15), 3.5, 3.5);
        x += 12;
        p.setPen(pal.hudText);
        p.drawText(QRect(x, 0, right - x, height()), Qt::AlignLeft | Qt::AlignVCenter,
                   p.fontMetrics().elidedText(text, Qt::ElideRight, right - x));
        x += p.fontMetrics().horizontalAdvance(text) + 10;
    };
    if (slot1_ || slot2_) {
        segment(pal.slot1, QString::number(slot1_));
        segment(pal.slot2, QString::number(slot2_));
    } else segment(pal.slot1, summary_);
}

InContextBanner::InContextBanner(Viewport3D* host)
    : QFrame(host), return_(new QPushButton(QStringLiteral("返回总成"), this)),
      seeThru_(new QPushButton(QStringLiteral("背景透视"), this)) {
    setObjectName(QStringLiteral("InContextBanner"));
    return_->setObjectName(QStringLiteral("UG_ASSY_RETURN_PARENT"));
    seeThru_->setObjectName(QStringLiteral("InContextSeeThruToggle"));
    seeThru_->setCheckable(true);
    seeThru_->setToolTip(QStringLiteral("切换非工作部件半透明背景透视（关闭时保持实体不透明着色）"));
    for (auto* button : {return_, seeThru_}) {
        button->setFocusPolicy(Qt::NoFocus);
        button->setFont(chipFont());
        button->setFixedSize(button->fontMetrics().horizontalAdvance(button->text()) + 16, 22);
    }
    connect(return_, &QPushButton::clicked, this, &InContextBanner::returnClicked);
    connect(seeThru_, &QPushButton::toggled, this, &InContextBanner::seeThruToggled);
    setThemeMode(themeMode_);
    hide();
}

void InContextBanner::setComponentName(const QString& name) {
    text_ = name.isEmpty() ? QString() : QStringLiteral("原位编辑：%1  ·  双击空白处返回总成").arg(name.simplified());
    setToolTip(text_);
    setAccessibleName(text_);
    reposition(y(), parentWidget()->width() - 152);
    setVisible(!text_.isEmpty());
    update();
}

void InContextBanner::setSeeThruChecked(bool checked) {
    const QSignalBlocker blocker(seeThru_);
    seeThru_->setChecked(checked);
    update();
}

bool InContextBanner::isSeeThruChecked() const noexcept {
    return seeThru_->isChecked();
}

void InContextBanner::reposition(int y, int availableWidth) {
    const int extraBtn = seeThru_->width() + 6;
    const int room = std::max(0, parentWidget()->width() - 24);
    const int limit = std::min(room, std::max(availableWidth, return_->width() + 10));
    const int targetW = 44 + QFontMetrics(chipFont()).horizontalAdvance(text_) + extraBtn + return_->width();
    const int w = std::min(limit, targetW);
    setGeometry(12, std::clamp(y, 0, std::max(0, parentWidget()->height() - 28)), w, 28);
    return_->move(std::max(0, w - return_->width() - 5), 3);
    // The toolbar can move to a separate row, giving a narrow banner extra apparent room.
    const bool showSeeThru = parentWidget()->width() > 640 && w >= return_->width() + seeThru_->width() + 92;
    seeThru_->setVisible(showSeeThru);
    if (showSeeThru) seeThru_->move(std::max(0, return_->x() - seeThru_->width() - 6), 3);
}

void InContextBanner::setThemeMode(ThemeMode mode) {
    themeMode_ = mode;
    const auto p = ds::palette(mode);
    return_->setStyleSheet(QStringLiteral("QPushButton { background: %1; color: %2; border: 0; border-radius: 5px; padding: 0; }"
                                         "QPushButton:hover { background: %3; }")
                           .arg(ds::css(p.accent), ds::css(p.textOnAccent), ds::css(p.accentHover)));
    seeThru_->setStyleSheet(QStringLiteral(
        "QPushButton { background: %1; color: %2; border: 1px solid %3; border-radius: 5px; padding: 0; }"
        "QPushButton:hover { background: %4; }"
        "QPushButton:checked { background: %5; color: %6; border-color: %7; }")
        .arg(ds::css(p.hudBg), ds::css(p.hudText), ds::css(p.hudBorder), ds::css(p.hover),
             ds::css(p.checked), ds::css(p.accentText), ds::css(p.accent)));
    update();
}

void InContextBanner::paintEvent(QPaintEvent*) {
    QPainter p(this);
    const auto pal = ds::palette(themeMode_);
    ds::drawHudPanel(p, rect(), pal, 14);
    const int rightEdge = seeThru_->isVisible() ? seeThru_->x() : return_->x();
    if (rightEdge < 32) return;
    VectorIcons::icon(CadIconId::UiDocAssembly, pal.dark).paint(&p, QRect(9, 5, 18, 18));
    p.setFont(chipFont());
    p.setPen(pal.hudText);
    const QRect label(33, 0, rightEdge - 38, height());
    if (label.isEmpty()) return;
    p.drawText(label, Qt::AlignLeft | Qt::AlignVCenter, p.fontMetrics().elidedText(text_, Qt::ElideRight, label.width()));
}

} // namespace ugnx::ui
