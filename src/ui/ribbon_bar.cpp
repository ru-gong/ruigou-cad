#include "ugnx/ui/ribbon_bar.h"
#include "ugnx/ui/main_window.h"
#include "ugnx/ui/ui_design_tokens.h"

#include <QApplication>
#include <QBitArray>
#include <QGraphicsOpacityEffect>
#include <QGridLayout>
#include <QHash>
#include <QHBoxLayout>
#include <QLabel>
#include <QMenu>
#include <QPropertyAnimation>
#include <QScrollArea>
#include <QScrollBar>
#include <QStyleOptionTab>
#include <QStylePainter>
#include <QTabBar>
#include <QTimer>
#include <QWheelEvent>
#include <algorithm>
#include <climits>
#include <string_view>

namespace ugnx::ui {
namespace {

bool animate(const QWidget* widget) {
    const auto* main = qobject_cast<const MainWindow*>(widget->window());
    return QGuiApplication::platformName() != QStringLiteral("offscreen")
        && !qEnvironmentVariableIntValue("UGNX_NO_ANIM")
        && !(main && main->interactivePromptsSuppressed());
}

// These are display labels only. Menus, tooltips and accessibility retain the registry title.
const QHash<QString, QString> kShortLabels{
    {QStringLiteral("导出 1:1 激光展开 DXF"), QStringLiteral("激光展开\nDXF")},
    {QStringLiteral("编辑标题栏与技术要求"), QStringLiteral("标题栏与技术要求")},
    {QStringLiteral("设为工作部件 / 返回总成"), QStringLiteral("设为工作部件")},
    {QStringLiteral("机构运动与齿轮啮合预览"), QStringLiteral("运动与啮合预览")},
    {QStringLiteral("手动编辑爆炸步"), QStringLiteral("编辑爆炸步")},
    {QStringLiteral("开放端点与欠约束诊断"), QStringLiteral("端点与欠约束诊断")},
    {QStringLiteral("平行/垂直/相切/对称"), QStringLiteral("几何关系")},
    {QStringLiteral("导出 BOM 清单 CSV"), QStringLiteral("导出 BOM CSV")},
    {QStringLiteral("伸直 / 重新折弯"), QStringLiteral("伸直 /\n重新折弯")},
    {QStringLiteral("外六角螺栓 GB5783"), QStringLiteral("六角螺栓\nGB5783")},
    {QStringLiteral("深沟球轴承 GB276"), QStringLiteral("深沟轴承\nGB276")},
    {QStringLiteral("通过曲线组曲面"), QStringLiteral("通过曲线\n组曲面")},
    {QStringLiteral("曲率与梳分析"), QStringLiteral("曲率梳\n分析")},
    {"Sheet Metal", "Sheet\nMetal"}, {"Shape Studio", "Shape\nStudio"},
    {"Gearbox Housing Demo", "Gearbox\nDemo"}, {"Sheet Metal Enclosure Demo", "Enclosure\nDemo"},
    {"Gear Assembly Demo", "Gear Assy\nDemo"}, {"GB Standard Drawing Demo", "GB Drawing\nDemo"},
    {"Geometric Constraints", "Geometry\nConstraint"}, {"3D Studio Spline", "3D Studio\nSpline"},
    {"Through Curves Surface", "Through\nCurves"}, {"Clearance & Interference", "Clearance\nCheck"},
    {"Hex Bolt GB/T 5783", "Hex Bolt\nGB5783"}, {"Deep Groove Bearing GB/T 276", "Bearing\nGB276"},
    {"Involute Spur Gear", "Involute\nSpur Gear"}, {"Curvature & Comb", "Curvature\nComb"},
    {"PMI Linear Dimension", "PMI Linear\nDim."}, {"PMI GD&T Frame", "PMI GD&T\nFrame"},
    {"Smart Linear Dimension", "Linear\nDim."}, {"Feature Control Frame", "Feature\nControl"},
    {"Export Laser Flat DXF", "Laser Flat\nDXF"}, {"Unbend / Rebend", "Unbend /\nRebend"},
    {"Diameter / Radius", "Diameter /\nRadius"}, {"Expressions", "Expr."},
    {"3-Point Rotated Rectangle", "3-Point Rectangle"}, {"Convert to/from Reference", "Toggle Reference"},
    {"Sketch Intersection Curve", "Intersection Curve"}, {"Find Open Ends & Movable", "Sketch Diagnostics"},
    {"Through Curves (Loft)", "Through Curves"}, {"Socket Cap Screw GB/T 70.1", "GB/T 70.1 Cap Screw"},
    {"Geometric Face Relations", "Face Relations"}, {"Synchronous Linear Dimension", "Sync Linear Dim."},
    {"Synchronous Angular Dimension", "Sync Angular Dim."}, {"Synchronous Radial Dimension", "Sync Radial Dim."},
    {"3D Line / Arc / Circle / Point Set", "3D Curves & Points"}, {"Law Curve x(t),y(t),z(t)", "Law Curve"},
    {"Wrap / Unwrap Curve", "Wrap / Unwrap"}, {"Composite / Isoparametric Curve", "Composite/Isocurve"},
    {"Create Sub-Assembly", "New Subassembly"}, {"Bend Sequence Table", "Bend Sequence"},
    {"Sheet Metal Preferences", "Sheet Metal Prefs."},
    {"Closed & Break Corner", "Close / Break Corner"}, {"Convert to Sheet Metal", "To Sheet Metal"},
    {"Make Work Part / Return", "Make Work Part"}, {"Inter-part Geometry Linker", "Geometry Linker"},
    {"Show Degrees of Freedom", "Show DOF"}, {"Kinematic Motion / Gear Coupler", "Motion & Gear Mesh"},
    {"Hole & Thread Callout", "Hole/Thread Callout"}, {"Datum Feature Symbol", "Datum Symbol"},
    {"Weld Symbol GB/T 324", "GB/T 324 Weld"}, {"Export Multi-Sheet PDF", "Multi-Sheet PDF"},
    {"Minimum Radius CNC Check", "Min. Radius Check"}
};

constexpr std::u32string_view kProtectedWords[] = {
    U"视图", U"三视图", U"图纸", U"图纸页", U"粗糙度", U"表面", U"干涉", U"检查", U"齿轮",
    U"直齿轮", U"渐开线", U"形位", U"公差", U"公差框", U"尺寸", U"标注", U"组件", U"约束",
    U"曲线", U"曲面", U"特征", U"实体", U"片体", U"草图", U"基准", U"坐标系", U"平面",
    U"圆角", U"倒角", U"斜角", U"阵列", U"镜像", U"装配", U"爆炸", U"序号", U"明细表",
    U"部件", U"总成", U"轴承", U"螺栓", U"螺母", U"折弯", U"展开", U"钣金", U"拉伸",
    U"旋转", U"偏置", U"修剪", U"延伸", U"分析", U"测量", U"剖视", U"局部", U"放大",
    U"断裂", U"标题栏", U"技术要求", U"大小", U"网格", U"样条", U"加厚", U"缝合", U"啮合", U"运动",
    U"爆炸图", U"状态", U"样板", U"箱体", U"机箱", U"传动", U"工程图", U"国标", U"切换"
};

bool isCjk(char32_t c) { return QChar::script(c) == QChar::Script_Han; }

} // namespace

namespace ribbon_detail {

QString wrapLabel(const QString& title, const QFontMetrics& fm) {
    const auto chars = title.toStdU32String();
    const int n = int(chars.size());
    const int han = int(std::count_if(chars.begin(), chars.end(), isCjk));
    const bool pureCjk = han == n;
    if (han <= 4 && (pureCjk || fm.horizontalAdvance(title) <= ds::size::ribbonLargeMaxW - 12))
        return title;

    QBitArray protectedSplits(n);
    if (han >= 2) {
        for (const auto word : kProtectedWords) {
            for (auto start = chars.find(word); start != chars.npos; start = chars.find(word, start + 1))
                protectedSplits.fill(true, start + 1, start + word.size());
        }
    }
    const int target = pureCjk ? n / 2 : (n + 1) / 2;
    int best = -1, bestCost = INT_MAX, depth = 0;
    for (int i = 1; i < n; ++i) {
        const auto before = chars[i - 1], after = chars[i];
        if (before == U'(' || before == U'（' || before == U'[') ++depth;
        if (before == U')' || before == U'）' || before == U']') --depth;
        if (depth > 0) continue;
        const bool separator = QChar::isSpace(before) || before == U'/' || before == U'·';
        if (!separator && !isCjk(before) && !isCjk(after)) continue;
        const int cost = std::abs(target - i) + (separator ? 0 : n) + (protectedSplits.testBit(i) ? 4 * n : 0);
        if (cost < bestCost || (pureCjk && cost == bestCost)) { bestCost = cost; best = i; }
    }
    if (best < 0) return title;
    return QString::fromUcs4(chars.data(), best).trimmed() + QLatin1Char('\n')
        + QString::fromUcs4(chars.data() + best, n - best).trimmed();
}

} // namespace ribbon_detail

namespace {

QString largeRibbonLabel(const QString& title, const QFontMetrics& fm) {
    const auto it = kShortLabels.constFind(title);
    return it == kShortLabels.cend() ? ribbon_detail::wrapLabel(title, fm) : it.value();
}

QString commandToolTip(const CommandDef& cmd, UiLanguage lang, const ds::UiPalette& p) {
    // Application switches are immediate and already include their shortcut in the description.
    if (cmd.applicationTarget) return cmd.tooltipZh;
    const QString keycap = cmd.shortcut.isEmpty() ? QString{} :
        QStringLiteral("<span style='border:1px solid %1;background:%2;color:%3;padding:0 5px'>%4</span>")
            .arg(ds::css(p.keycapBorder), ds::css(p.keycapBg), ds::css(p.keycapText), cmd.shortcut.toHtmlEscaped());
    const QString hint = lang == UiLanguage::ZhCN
        ? QStringLiteral("单击启动 → 视口中选择对象 → MB2 / Enter 确定")
        : QStringLiteral("Click to start → Select in the viewport → MB2 / Enter to confirm");
    return QStringLiteral("<table cellspacing='0' cellpadding='0' style='min-width:240px'>"
        "<tr><td><b style='font-size:10pt'>%1</b></td><td align='right'>%2</td></tr>"
        "<tr><td colspan='2' style='color:%3;padding-top:3px'>%4</td></tr>"
        "<tr><td colspan='2' style='color:%5;font-size:8pt;padding-top:4px'>%6 › %7 · %8</td></tr>"
        "<tr><td colspan='2' style='color:%5;font-size:8pt'>%9</td></tr></table>")
        .arg(cmd.title(lang).toHtmlEscaped(), keycap, ds::css(p.textSecondary), cmd.tooltipZh.toHtmlEscaped(),
             ds::css(p.textTertiary), cmd.tab(lang).toHtmlEscaped(), cmd.group(lang).toHtmlEscaped(),
             cmd.id.toHtmlEscaped(), hint);
}

// Native tool-button labels elide in the middle, including explicit multiline labels.
// Use the native tool-button panel and lay out the same measured icon and lines we paint.
class RibbonButton final : public QToolButton {
public:
    enum Kind { Large, Small, Folded, Chevron };
    RibbonButton(Kind kind, QWidget* parent) : QToolButton(parent), kind_(kind) {
        setAutoRaise(true);
        setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
        setFont(ds::uiFont());
        const bool large = kind == Large || kind == Folded;
        setToolButtonStyle(large ? Qt::ToolButtonTextUnderIcon :
                           kind == Small ? Qt::ToolButtonTextBesideIcon : Qt::ToolButtonIconOnly);
        const int side = large ? ds::size::ribbonLargeIcon : ds::size::ribbonSmallIcon;
        setIconSize(QSize(side, side));
        if (kind == Large) setProperty("ribbonLarge", true);
        if (kind == Small) setProperty("ribbonSmall", true);
        ensurePolished();
    }

    QSize sizeHint() const override {
        if (kind_ == Chevron) return {18, 64};
        const auto fm = fontMetrics();
        if (kind_ == Small) return {fm.horizontalAdvance(text()) + smallChrome(), ds::size::ribbonSmallH};
        int w = 0;
        for (const auto& line : text().split(QLatin1Char('\n'))) w = std::max(w, fm.horizontalAdvance(line));
        w += 12;
        return {kind_ == Folded ? std::max(w, ds::size::ribbonLargeMinW)
                                : std::clamp(w, ds::size::ribbonLargeMinW, ds::size::ribbonLargeMaxW), 64};
    }

    void fitLabel(QString label) {
        // Keep a single, indivisible name such as "Assemblies" inside the large button's padding.
        if (kind_ == Large && !label.contains(QLatin1Char('\n')) &&
            fontMetrics().horizontalAdvance(label) + 12 > ds::size::ribbonLargeMaxW)
            setStyleSheet(QStringLiteral("font-size:%1pt;").arg(ds::type::caption));
        setText(label);
        const auto natural = sizeHint();
        if (kind_ == Small && natural.width() > ds::size::ribbonSmallMaxW) {
            setText(fontMetrics().elidedText(label, Qt::ElideRight, ds::size::ribbonSmallMaxW - smallChrome()));
            setFixedSize(ds::size::ribbonSmallMaxW, natural.height());
        } else {
            setFixedSize(natural);
        }
    }
    void setColors(const ds::UiPalette& p) { colors_ = p; update(); }

private:
    int smallChrome() const { return iconSize().width() + 12; }
    void paintEvent(QPaintEvent*) override {
        QStylePainter painter(this);
        QStyleOptionToolButton opt;
        initStyleOption(&opt);
        opt.icon = {};
        opt.text.clear();
        opt.features = QStyleOptionToolButton::None;
        opt.subControls = QStyle::SC_ToolButton;
        painter.drawComplexControl(QStyle::CC_ToolButton, opt);

        if (kind_ == Chevron) {
            const bool left = property("scrollLeft").toBool();
            QLinearGradient gradient(left ? rect().topLeft() : rect().topRight(),
                                     left ? rect().topRight() : rect().topLeft());
            QColor fade = colors_.ribbon;
            fade.setAlpha(80);
            gradient.setColorAt(0, colors_.ribbon);
            gradient.setColorAt(1, fade);
            painter.fillRect(rect(), gradient);
        }
        const int side = iconSize().width();
        const bool large = kind_ == Large || kind_ == Folded;
        const int x = kind_ == Small ? 4 : (width() - side) / 2;
        const int y = large ? 2 : (height() - side) / 2;
        icon().paint(&painter, QRect(x, y, side, side));
        if (kind_ == Chevron) return;

        painter.setPen(isEnabled() ? colors_.textPrimary : colors_.textDisabled);
        if (kind_ == Small) {
            painter.drawText(rect().adjusted(8 + side, 0, -4, 0), Qt::AlignLeft | Qt::AlignVCenter, text());
            return;
        }
        const auto lines = text().split(QLatin1Char('\n'));
        const int top = y + side;
        const int lineH = (height() - top) / int(lines.size());
        for (int i = 0; i < lines.size(); ++i) {
            // Keep an indivisible word intact even under enlarged system font metrics.
            const int advance = fontMetrics().horizontalAdvance(lines[i]);
            const qreal scale = std::min(1.0, (width() - 4.0) / std::max(1, advance));
            painter.save();
            painter.translate(width() / 2.0, top + i * lineH);
            painter.scale(scale, 1);
            painter.drawText(QRectF(-width() / (2 * scale), 0, width() / scale, lineH), Qt::AlignCenter, lines[i]);
            painter.restore();
        }
    }
    Kind kind_;
    ds::UiPalette colors_;
};

void flashButton(QWidget* target, ThemeMode mode) {
    if (auto* old = target->findChild<QFrame*>(QStringLiteral("RibbonFlash"))) delete old;
    auto* frame = new QFrame(target);
    frame->setObjectName(QStringLiteral("RibbonFlash"));
    frame->setAttribute(Qt::WA_TransparentForMouseEvents);
    frame->setStyleSheet(QStringLiteral("QFrame#RibbonFlash {background:transparent;border:2px solid %1;border-radius:4px;}")
                             .arg(ds::css(ds::palette(mode).focusRing)));
    frame->setGeometry(target->rect());
    frame->show();
    if (!animate(target)) {
        QTimer::singleShot(ds::motion::flashMs, frame, &QObject::deleteLater);
        return;
    }
    auto* opacity = new QGraphicsOpacityEffect(frame);
    frame->setGraphicsEffect(opacity);
    auto* pulse = new QPropertyAnimation(opacity, "opacity", frame);
    pulse->setDuration(ds::motion::flashMs / 2);
    pulse->setLoopCount(2);
    pulse->setStartValue(1.0);
    pulse->setKeyValueAt(.5, .2);
    pulse->setEndValue(1.0);
    QObject::connect(pulse, &QPropertyAnimation::finished, frame, &QObject::deleteLater);
    pulse->start();
}

class RibbonGroup final : public QFrame {
public:
    RibbonGroup(const QList<const CommandDef*>& commands, AppWorkbench wb, UiLanguage lang,
                RibbonBar* ribbon, QWidget* parent)
        : QFrame(parent), commands_(commands), lang_(lang) {
        setObjectName(QStringLiteral("RibbonGroupFrame"));
        auto* layout = new QVBoxLayout(this);
        layout->setContentsMargins(4, 0, 4, 0);
        layout->setSpacing(0);
        expanded_ = new QWidget(this);
        auto* grid = new QGridLayout(expanded_);
        grid->setContentsMargins(0, 0, 0, 0);
        grid->setHorizontalSpacing(2);
        grid->setVerticalSpacing(0);
        for (int r = 0; r < 3; ++r) grid->setRowMinimumHeight(r, ds::size::ribbonSmallH);

        const QString group = commands.first()->group(lang);
        folded_ = new RibbonButton(RibbonButton::Folded, this);
        folded_->setAccessibleName(group);
        folded_->fitLabel(largeRibbonLabel(group, folded_->fontMetrics()) + QStringLiteral(" ▾"));
        folded_->setPopupMode(QToolButton::InstantPopup);
        auto* menu = new QMenu(folded_);
        folded_->setMenu(menu);
        int column = 0, row = 0;
        for (const auto* cmd : commands) {
            const bool large = cmd->largeRibbonButton;
            const QString title = cmd->title(lang);
            auto* button = new RibbonButton(large ? RibbonButton::Large : RibbonButton::Small, expanded_);
            button->setObjectName(cmd->id);
            button->setAccessibleName(title);
            button->fitLabel(large ? largeRibbonLabel(title, button->fontMetrics())
                                   : kShortLabels.value(title, title).simplified());
            if (large && row != 0) { ++column; row = 0; }
            grid->addWidget(button, row, column, large ? 3 : 1, 1, Qt::AlignLeft | Qt::AlignVCenter);
            if (large || ++row == 3) { ++column; row = 0; }
            QString entry = title;
            entry.replace(QLatin1Char('&'), QStringLiteral("&&"));
            if (!cmd->shortcut.isEmpty()) entry += QLatin1Char('\t') + cmd->shortcut;
            auto* action = menu->addAction(entry);
            action->setObjectName(cmd->id);
            action->setData(cmd->id);
            if (cmd->applicationTarget == wb) {
                // The workbench owns this state, including a second click on the active module.
                button->setCheckable(true);
                button->setChecked(true);
                action->setCheckable(true);
                action->setChecked(true);
                connect(button, &QToolButton::clicked, button, [button] { button->setChecked(true); });
                connect(action, &QAction::triggered, action, [action] { action->setChecked(true); });
            }
            auto trigger = [ribbon, cmd] { emit ribbon->commandTriggered(cmd->id); };
            connect(action, &QAction::triggered, ribbon, trigger);
            connect(button, &QToolButton::clicked, ribbon, trigger);
            buttons_.push_back(button);
            actions_.push_back(action);
        }
        title_ = new QLabel(group, expanded_);
        title_->setObjectName(QStringLiteral("RibbonGroupTitle"));
        title_->setFont(ds::uiFont(ds::type::caption));
        title_->setFixedHeight(14);
        title_->setAlignment(Qt::AlignCenter);
        title_->ensurePolished();
        grid->addWidget(title_, 3, 0, 1, std::max(1, column + (row != 0)));
        expanded_->setFixedSize(grid->sizeHint().width(), 78);
        layout->addWidget(expanded_, 0, Qt::AlignCenter);
        layout->addWidget(folded_, 0, Qt::AlignCenter);
        folded_->hide();
        setFixedWidth(expandedWidth());
    }

    int expandedWidth() const { return expanded_->width() + 8; }
    int foldedWidth() const { return folded_->width() + 8; }
    bool isFolded() const { return !folded_->isHidden(); }
    void setFolded(bool folded) {
        if (isFolded() == folded) return;
        expanded_->setVisible(!folded);
        folded_->setVisible(folded);
        setFixedWidth(folded ? foldedWidth() : expandedWidth());
    }
    void setThemeMode(ThemeMode mode) {
        const auto p = ds::palette(mode);
        title_->setStyleSheet(QStringLiteral("color:%1;font-size:8pt;").arg(ds::css(p.textTertiary)));
        for (int i = 0; i < commands_.size(); ++i) {
            const auto* cmd = commands_[i];
            const auto icon = VectorIcons::icon(cmd->icon, p.dark);
            buttons_[i]->setIcon(icon);
            buttons_[i]->setColors(p);
            buttons_[i]->setToolTip(commandToolTip(*cmd, lang_, p));
            actions_[i]->setIcon(icon);
        }
        folded_->setIcon(actions_.first()->icon());
        folded_->setColors(p);
    }
    void reveal(QToolButton* button, QScrollArea* area, bool flash, ThemeMode mode) {
        QToolButton* target = isFolded() ? folded_ : button;
        area->ensureWidgetVisible(target, 20, 0);
        if (flash) flashButton(target, mode);
        if (!isFolded()) return;
        auto* menu = folded_->menu();
        menu->popup(folded_->mapToGlobal(QPoint(0, folded_->height())));
        for (auto* action : actions_) {
            if (action->data().toString() == button->objectName()) {
                menu->setActiveAction(action);
                break;
            }
        }
    }

private:
    QList<const CommandDef*> commands_;
    UiLanguage lang_;
    QWidget* expanded_;
    QLabel* title_;
    RibbonButton* folded_;
    QList<RibbonButton*> buttons_;
    QList<QAction*> actions_;
};

class RibbonScroller final : public QWidget {
public:
    explicit RibbonScroller(RibbonBar* ribbon) : QWidget(ribbon), area_(new QScrollArea(this)),
            page_(new QWidget), layout_(new QHBoxLayout(page_)),
            scroll_(new QPropertyAnimation(area_->horizontalScrollBar(), "value", this)) {
        setObjectName(QStringLiteral("RibbonScroller"));
        page_->setObjectName(QStringLiteral("RibbonPage"));
        area_->setFrameShape(QFrame::NoFrame);
        area_->setFocusPolicy(Qt::NoFocus);
        area_->setWidgetResizable(false);
        area_->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        area_->setVerticalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        area_->setWidget(page_);
        area_->viewport()->installEventFilter(this);
        layout_->setContentsMargins(6, 2, 6, 2);
        layout_->setSpacing(0);
        layout_->setSizeConstraint(QLayout::SetNoConstraint);
        layout_->addStretch();
        auto makeChevron = [this](bool left) {
            auto* b = new RibbonButton(RibbonButton::Chevron, this);
            b->setObjectName(left ? QStringLiteral("RibbonScrollLeft") : QStringLiteral("RibbonScrollRight"));
            b->setProperty("scrollLeft", left);
            b->setAccessibleName(left ? QStringLiteral("向左滚动") : QStringLiteral("向右滚动"));
            b->setFocusPolicy(Qt::NoFocus);
            b->setFixedSize(b->sizeHint());
            b->hide();
            connect(b, &QToolButton::clicked, this, [this, left] { scrollBy(left ? -240 : 240); });
            return b;
        };
        left_ = makeChevron(true);
        right_ = makeChevron(false);
        auto* bar = area_->horizontalScrollBar();
        connect(bar, &QScrollBar::valueChanged, this, [this] { updateChevrons(); });
        connect(bar, &QScrollBar::rangeChanged, this, [this] { updateChevrons(); });
        scroll_->setDuration(ds::motion::popupMs);
        scroll_->setEasingCurve(QEasingCurve::OutCubic);
    }

    void addGroup(const QList<const CommandDef*>& cmds, AppWorkbench wb, UiLanguage lang, RibbonBar* ribbon) {
        if (!groups_.empty()) {
            auto* line = new QFrame(page_);
            line->setFixedWidth(1);
            line->setObjectName(QStringLiteral("RibbonGroupDivider"));
            layout_->insertWidget(layout_->count() - 1, line);
            dividers_.push_back(line);
        }
        auto* group = new RibbonGroup(cmds, wb, lang, ribbon, page_);
        groups_.push_back(group);
        layout_->insertWidget(layout_->count() - 1, group);
    }

    void setThemeMode(ThemeMode mode) {
        const auto p = ds::palette(mode);
        page_->setStyleSheet(QStringLiteral("QWidget#RibbonPage {background:%1;}").arg(ds::css(p.ribbon)));
        for (auto* group : groups_) group->setThemeMode(mode);
        for (auto* line : dividers_)
            line->setStyleSheet(QStringLiteral("border:none;background:%1;").arg(ds::css(p.divider)));
        left_->setIcon(VectorIcons::icon(CadIconId::UiChevronLeft, p.dark));
        right_->setIcon(VectorIcons::icon(CadIconId::UiChevronRight, p.dark));
        left_->setColors(p);
        right_->setColors(p);
    }

    void applyFit(int avail) {
        int natural = 12 + int(dividers_.size());
        for (auto* group : groups_) natural += group->expandedWidth();
        int firstFolded = int(groups_.size());
        while (natural > avail && firstFolded > 1) {
            auto* group = groups_[--firstFolded];
            natural += group->foldedWidth() - group->expandedWidth();
        }
        for (int i = 0; i < groups_.size(); ++i) groups_[i]->setFolded(i >= firstFolded);
        page_->resize(std::max(avail, natural), area_->viewport()->height());
        layout_->activate();
        updateChevrons();
    }

    int collapsedGroupCount() const {
        return int(std::count_if(groups_.begin(), groups_.end(), [](auto* g) { return g->isFolded(); }));
    }

    void reveal(QToolButton* button, bool flash, ThemeMode mode) {
        applyFit(width());
        scroll_->stop();
        for (auto* group : groups_) {
            if (group->isAncestorOf(button)) {
                group->reveal(button, area_, flash, mode);
                break;
            }
        }
    }

protected:
    void resizeEvent(QResizeEvent* event) override {
        QWidget::resizeEvent(event);
        area_->setGeometry(rect());
        applyFit(width());
    }
    void showEvent(QShowEvent* event) override {
        QWidget::showEvent(event);
        area_->setGeometry(rect());
        applyFit(width());
    }
    bool eventFilter(QObject* watched, QEvent* event) override {
        if (watched == area_->viewport() && event->type() == QEvent::Wheel) {
            wheelEvent(static_cast<QWheelEvent*>(event));
            return event->isAccepted();
        }
        return QWidget::eventFilter(watched, event);
    }
    void wheelEvent(QWheelEvent* event) override {
        auto delta = event->pixelDelta();
        const bool pixels = !delta.isNull();
        if (!pixels) delta = event->angleDelta();
        const int amount = delta.x() ? delta.x() : delta.y();
        if (amount == 0 || area_->horizontalScrollBar()->maximum() == 0) {
            event->ignore();
            return;
        }
        scrollBy(pixels ? -amount : -amount * 240 / 120);
        event->accept();
    }

private:
    void scrollBy(int dx) {
        auto* bar = area_->horizontalScrollBar();
        const int from = scroll_->state() == QAbstractAnimation::Running ? scroll_->endValue().toInt() : bar->value();
        const int to = std::clamp(from + dx, 0, bar->maximum());
        scroll_->stop();
        if (!animate(this)) { bar->setValue(to); return; }
        scroll_->setStartValue(bar->value());
        scroll_->setEndValue(to);
        scroll_->start();
    }
    void updateChevrons() {
        auto* bar = area_->horizontalScrollBar();
        left_->move(0, (height() - left_->height()) / 2);
        right_->move(width() - right_->width(), left_->y());
        left_->setVisible(bar->value() > 0);
        right_->setVisible(bar->value() < bar->maximum());
        left_->raise();
        right_->raise();
    }

    QScrollArea* area_;
    QWidget* page_;
    QHBoxLayout* layout_;
    QPropertyAnimation* scroll_;
    RibbonButton* left_;
    RibbonButton* right_;
    QList<RibbonGroup*> groups_;
    QList<QFrame*> dividers_;
};

class RibbonTabBar final : public QTabBar {
public:
    using QTabBar::QTabBar;
protected:
    QSize tabSizeHint(int index) const override {
        auto size = QTabBar::tabSizeHint(index);
        const auto ampersands = tabText(index).count(QLatin1Char('&'));
        if (ampersands) size.rwidth() += ampersands * fontMetrics().horizontalAdvance(QLatin1Char('&'));
        return size;
    }

    void initStyleOption(QStyleOptionTab* option, int index) const override {
        QTabBar::initStyleOption(option, index);
        // Tab titles use literal ampersands, not menu mnemonics. Keep tabText() unchanged.
        option->text.replace(QLatin1Char('&'), QStringLiteral("&&"));
    }
};

// Registry keys are language-independent here. View and Application follow all working tabs.
QStringList workingTabOrder(AppWorkbench wb) {
    switch (wb) {
    case AppWorkbench::Gateway:
        return {"文件", "样板工程"};
    case AppWorkbench::Modeling:
        return {"主页", "同步建模", "高级特征", "曲线与曲面", "装配", "工具与分析", "三维标注 PMI"};
    case AppWorkbench::SketchTask:
        return {"草图", "草图工具", "工具与分析"};
    case AppWorkbench::ShapeStudio:
        return {"曲线与曲面", "主页", "同步建模", "装配", "工具与分析"};
    case AppWorkbench::SheetMetal:
        return {"钣金", "主页", "同步建模", "装配", "工具与分析"};
    case AppWorkbench::Assemblies:
        return {"装配", "工具与分析", "三维标注 PMI"};
    case AppWorkbench::PmiAnalysis:
        return {"三维标注 PMI", "工具与分析", "主页", "装配"};
    case AppWorkbench::Drafting:
        return {"制图"};
    }
    return {};
}

} // namespace

RibbonBar::RibbonBar(QWidget* parent) : QTabWidget(parent) {
    setObjectName(QStringLiteral("UgRibbonTabs"));
    setFixedHeight(ds::size::ribbonH);
    setTabBar(new RibbonTabBar(this));
    tabBar()->setDrawBase(false);
    tabBar()->setExpanding(false);
    setElideMode(Qt::ElideNone);
}

void RibbonBar::rebuild(AppWorkbench wb, UiLanguage lang, ThemeMode mode) {
    themeMode_ = mode;
    while (count()) {
        auto* page = widget(0);
        removeTab(0);
        page->deleteLater();
    }

    QList<const CommandDef*> tabs;
    QHash<QString, QStringList> groups;
    QHash<QString, QHash<QString, QList<const CommandDef*>>> commands;
    for (const auto* cmd : CommandRegistry::commandsForWorkbench(wb)) {
        const auto& tab = cmd->ribbonTabZh;
        const auto& group = cmd->ribbonGroupZh;
        if (!commands.contains(tab)) tabs.append(cmd);
        if (!commands[tab].contains(group)) groups[tab].append(group);
        commands[tab][group].append(cmd);
    }
    const auto order = workingTabOrder(wb);
    const auto rank = [&order](const CommandDef* cmd) {
        const auto& tab = cmd->ribbonTabZh;
        if (tab == QStringLiteral("视图")) return order.size() + 1;
        if (tab == QStringLiteral("应用模块")) return order.size() + 2;
        const auto index = order.indexOf(tab);
        return index >= 0 ? index : order.size();
    };
    std::stable_sort(tabs.begin(), tabs.end(), [&rank](auto* a, auto* b) { return rank(a) < rank(b); });
    for (const auto* first : tabs) {
        const auto& tab = first->ribbonTabZh;
        auto* page = new RibbonScroller(this);
        for (const auto& group : groups[tab]) page->addGroup(commands[tab][group], wb, lang, this);
        page->setThemeMode(mode);
        addTab(page, first->tab(lang));
        if (wb == AppWorkbench::Gateway && tab == QStringLiteral("样板工程")) setCurrentWidget(page);
        page->applyFit(width());
    }
}

QToolButton* RibbonBar::buttonForCommand(const QString& id) const {
    if (id.isEmpty()) return nullptr;
    for (int i = 0; i < count(); ++i)
        if (auto* button = widget(i)->findChild<QToolButton*>(id)) return button;
    return nullptr;
}

bool RibbonBar::revealCommand(const QString& id, bool flash) {
    auto* button = buttonForCommand(id);
    if (!button) return false;
    for (int i = 0; i < count(); ++i) {
        auto* page = dynamic_cast<RibbonScroller*>(widget(i));
        if (page && page->isAncestorOf(button)) {
            setCurrentIndex(i);
            page->reveal(button, flash, themeMode_);
            return true;
        }
    }
    return false;
}

int RibbonBar::elidedButtonCount() const {
    if (!currentWidget()) return 0;
    const auto buttons = currentWidget()->findChildren<QToolButton*>();
    return int(std::count_if(buttons.begin(), buttons.end(), [this](const auto* b) {
        return b->isVisibleTo(currentWidget())
            && (b->width() < b->sizeHint().width() || b->text().contains(QChar(0x2026)));
    }));
}

int RibbonBar::collapsedGroupCount() const {
    auto* page = dynamic_cast<RibbonScroller*>(currentWidget());
    return page ? page->collapsedGroupCount() : 0;
}

void RibbonBar::setThemeMode(ThemeMode mode) {
    themeMode_ = mode;
    for (int i = 0; i < count(); ++i)
        if (auto* page = dynamic_cast<RibbonScroller*>(widget(i))) page->setThemeMode(mode);
}

void RibbonBar::resizeEvent(QResizeEvent* event) {
    QTabWidget::resizeEvent(event);
    if (auto* page = dynamic_cast<RibbonScroller*>(currentWidget())) page->applyFit(page->width());
}

} // namespace ugnx::ui
