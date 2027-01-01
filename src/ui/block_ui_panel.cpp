#include "ugnx/ui/block_ui_panel.h"
#include "ugnx/ui/command_registry.h"
#include "ugnx/ui/measure_widgets.h"
#include "ugnx/ui/ui_design_tokens.h"

#include <QAction>
#include <QApplication>
#include <QClipboard>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QMenu>
#include <QPlainTextEdit>
#include <QRegularExpression>
#include <QScrollArea>
#include <QScrollBar>
#include <QScopedValueRollback>
#include <QSignalBlocker>
#include <QStylePainter>
#include <QTextEdit>
#include <QToolButton>
#include <QVariant>

#include <algorithm>
#include <utility>

namespace ugnx::ui {

namespace {

constexpr int kLabelColW = 92;
constexpr int kFxColW = 20;
constexpr int kUnitColW = 28;

bool activeForValidation(const QWidget* input, const QWidget* panel) {
    if (!input->isEnabledTo(panel)) return false;
    for (auto* w = input; w && w != panel; w = w->parentWidget()) {
        // Validate collapsed accordions and newly created rows awaiting their first show.
        // Skip explicitly hidden inputs belonging to another command mode.
        if (w->isHidden() && w->testAttribute(Qt::WA_WState_ExplicitShowHide)
            && !w->property("blockGroupContent").toBool()) return false;
    }
    return true;
}

void layoutFieldRow(QLabel* label, QWidget* fx, QWidget* field, const QString& unit) {
    auto* holder = field->parentWidget();
    auto* row = new QHBoxLayout(holder);
    row->setContentsMargins(0, 1, 0, 1);
    row->setSpacing(ds::space::xs);
    label->setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Preferred);
    label->setFixedWidth(kLabelColW);
    label->setBuddy(field);
    row->addWidget(label);

    // A widget slot receives the same layout spacing even when there is no fx button.
    if (!fx) fx = new QWidget(holder);
    fx->setFixedWidth(kFxColW);
    auto policy = fx->sizePolicy();
    policy.setRetainSizeWhenHidden(true);
    fx->setSizePolicy(policy);
    row->addWidget(fx);

    field->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    row->addWidget(field, 1);
    auto* unitLabel = new ElidedLabel(unit, holder);
    unitLabel->setObjectName(QStringLiteral("NxUnitLabel"));
    unitLabel->setFixedWidth(kUnitColW);
    unitLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    row->addWidget(unitLabel);
}

class FieldScrollArea final : public QScrollArea {
public:
    using QScrollArea::QScrollArea;
protected:
    void resizeEvent(QResizeEvent* event) override {
        // The viewport also resizes when the vertical scrollbar appears or disappears.
        if (widget()) widget()->setMaximumWidth(viewport()->width());
        QScrollArea::resizeEvent(event);
    }
};

class FieldComboBox final : public QComboBox {
public:
    using QComboBox::QComboBox;
    void showPopup() override {
        // Some dialogs populate the model after building the row.
        view()->setMinimumWidth(view()->sizeHintForColumn(0) + 24);
        QComboBox::showPopup();
    }
};

bool sameTopoRef(const TopoRef& a, const TopoRef& b) {
    if (a.bodyFeatureTag != b.bodyFeatureTag ||
        a.sceneBodyTag != b.sceneBodyTag ||
        a.componentInstanceTag != b.componentInstanceTag ||
        a.kind != b.kind ||
        a.transientIndex != b.transientIndex) {
        return false;
    }
    if (a.transientIndex <= 0 && a.hasExactPickPoint && b.hasExactPickPoint) {
        return (a.exactPickPoint - b.exactPickPoint).lengthSq() < 1e-6;
    }
    return true;
}

CadIconId subshapeIcon(SubshapeKind kind) {
    switch (kind) {
    case SubshapeKind::Face: return CadIconId::ViewShadedEdges;
    case SubshapeKind::Edge: return CadIconId::SketchLine;
    case SubshapeKind::Vertex: return CadIconId::SketchPoint;
    default: return CadIconId::Block;
    }
}

QPixmap headerGlyph(CadIconId id, const QWidget* widget, const ds::UiPalette& pal) {
    QPixmap glyph = VectorIcons::pixmap(id, 16, widget->devicePixelRatioF(), pal.dark);
    QPainter tint(&glyph);
    tint.setCompositionMode(QPainter::CompositionMode_SourceIn);
    tint.fillRect(glyph.rect(), pal.textOnAccent);
    tint.end();
    return glyph;
}

class ScrollFades final : public QWidget {
public:
    explicit ScrollFades(QScrollArea* area) : QWidget(area->viewport()), bar_(area->verticalScrollBar()) {
        setAttribute(Qt::WA_TransparentForMouseEvents);
        setAttribute(Qt::WA_NoSystemBackground);
        setFocusPolicy(Qt::NoFocus);
        parentWidget()->installEventFilter(this);
        setGeometry(parentWidget()->rect());
        connect(bar_, &QScrollBar::rangeChanged, this, [this] { raise(); update(); });
        connect(bar_, &QScrollBar::valueChanged, this, [this] { update(); });
        show();
        raise();
    }
    void setThemeMode(ThemeMode mode) { mode_ = mode; update(); }
protected:
    bool eventFilter(QObject* watched, QEvent* event) override {
        if (event->type() == QEvent::Resize) setGeometry(parentWidget()->rect());
        return QWidget::eventFilter(watched,event);
    }
    void paintEvent(QPaintEvent*) override {
        const QColor panel = ds::palette(mode_).panel;
        QColor clear = panel;
        clear.setAlpha(0);
        QPainter p(this);
        const auto fade = [&](int y, const QColor& top, const QColor& bottom) {
            QLinearGradient gradient(0,y,0,y+12);
            gradient.setColorAt(0,top);
            gradient.setColorAt(1,bottom);
            p.fillRect(0,y,width(),12,gradient);
        };
        if (bar_->value() > bar_->minimum()) fade(0,panel,clear);
        if (bar_->value() < bar_->maximum()) fade(height()-12,clear,panel);
    }
private:
    QScrollBar* bar_;
    ThemeMode mode_ = ThemeMode::HorizonLight;
};

class ActionChip final : public QPushButton {
public:
    ActionChip(const QString& label, QWidget* parent) : QPushButton(label,parent) {
        setProperty("chip", true);
        setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
        setFixedHeight(24);
        setToolTip(label);
    }
protected:
    void paintEvent(QPaintEvent*) override {
        QStyleOptionButton opt;
        initStyleOption(&opt);
        const QRect r = style()->subElementRect(QStyle::SE_PushButtonContents,&opt,this);
        opt.text = fontMetrics().elidedText(text(),Qt::ElideRight,std::max(0,r.width()-4));
        QStylePainter p(this);
        p.drawControl(QStyle::CE_PushButton,opt);
    }
};

} // namespace

// ============================================================================
// SelectionCollectorWidget Implementation
// ============================================================================

SelectionCollectorWidget::SelectionCollectorWidget(
    const QString& slotKey,
    const QString& promptLabel,
    SubshapeKind expectedKind,
    bool allowMultiple,
    QWidget* parent)
    : QFrame(parent),
      slotKey_(slotKey),
      promptLabel_(promptLabel),
      expectedKind_(expectedKind),
      allowMultiple_(allowMultiple) {
    setObjectName(QStringLiteral("NxSelectionCollector"));
    setCursor(Qt::PointingHandCursor);
    setFixedHeight(32);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    optional_ = promptLabel.contains(QStringLiteral("可选")) || promptLabel.contains(QStringLiteral("optional"), Qt::CaseInsensitive);

    auto* row = new QHBoxLayout(this);
    row->setContentsMargins(6,2,8,2);
    row->setSpacing(ds::space::xs);
    stripe_ = new QFrame(this);
    stripe_->setFixedSize(3,16);
    row->addWidget(stripe_);
    glyph_ = new QLabel(this);
    glyph_->setFixedSize(16,16);
    row->addWidget(glyph_);
    titleLbl_ = new ElidedLabel(promptLabel,this);
    row->addWidget(titleLbl_,1);
    countBadge_ = new QLabel(this);
    countBadge_->setAlignment(Qt::AlignCenter);
    countBadge_->setFixedHeight(18);
    row->addWidget(countBadge_);
    for (auto* child : {static_cast<QWidget*>(stripe_), static_cast<QWidget*>(glyph_),
                        static_cast<QWidget*>(titleLbl_), static_cast<QWidget*>(countBadge_)})
        child->setAttribute(Qt::WA_TransparentForMouseEvents);

    clearBtn_ = new QPushButton(this);
    clearBtn_->setObjectName(QStringLiteral("NxClearCollector"));
    clearBtn_->setFixedSize(20,20);
    clearBtn_->setIconSize(QSize(12,12));
    clearBtn_->setToolTip(QStringLiteral("清空此选择器已选图元"));
    clearBtn_->setAccessibleName(clearBtn_->toolTip());
    connect(clearBtn_, &QPushButton::clicked, this, &SelectionCollectorWidget::clearRefs);
    row->addWidget(clearBtn_);
    updateVisuals();
}

void SelectionCollectorWidget::setActiveSlot(bool active) {
    if (active_ == active) {
        return;
    }
    active_ = active;
    updateVisuals();
}

void SelectionCollectorWidget::setSlotColorIndex(int index) {
    const int normalized = std::max(0, index);
    if (slotColorIndex_ == normalized) {
        return;
    }
    slotColorIndex_ = normalized;
    updateVisuals();
}

void SelectionCollectorWidget::setAdaptiveDirection(bool enabled) {
    adaptiveDirection_ = enabled;
    updateVisuals();
}

void SelectionCollectorWidget::setSelectedRefs(const std::vector<TopoRef>& refs) {
    std::vector<TopoRef> next = refs;
    if (adaptiveDirection_ && next.size() > 1) {
        const auto& a = next[next.size() - 2];
        const auto& b = next.back();
        if (a.isDirectionPoint() && b.isDirectionPoint()) next = {a, b};
        else next = {b};
    } else if (!allowMultiple_ && next.size() > 1) {
        next = {next.back()};
    }

    bool same = (next.size() == refs_.size());
    if (same) {
        for (std::size_t i = 0; i < next.size(); ++i) {
            if (next[i].pointSnap != refs_[i].pointSnap || !sameTopoRef(next[i], refs_[i])) {
                same = false;
                break;
            }
            if (next[i].hasExactPickPoint != refs_[i].hasExactPickPoint ||
                (next[i].hasExactPickPoint &&
                 (next[i].exactPickPoint - refs_[i].exactPickPoint).lengthSq() > 1e-12)) {
                same = false;
                break;
            }
        }
    }
    if (same) {
        return;
    }

    refs_ = std::move(next);
    updateVisuals();
    emit selectionModified();
}

void SelectionCollectorWidget::addOrToggleRef(const TopoRef& ref) {
    if (adaptiveDirection_) {
        // Only a pending point can extend the current direction. Every other
        // pick starts a replacement, including the next point after a pair.
        if (pendingSecondPoint() && ref.isDirectionPoint()) {
            const auto& start = refs_.front();
            // Geometric snaps are resolved by the owner in design space. A
            // stale display coordinate cannot identify two different snaps.
            const bool samePick = sameTopoRef(start, ref) && start.pointSnap == ref.pointSnap;
            const bool coincident = samePick && (!start.hasExactPickPoint || !ref.hasExactPickPoint ||
                (start.exactPickPoint - ref.exactPickPoint).lengthSq() <= 1e-12);
            if (coincident) {
                emit pickRejected(QStringLiteral("两点重合，请选择另一个不同的点作为终点"));
                return;
            }
            refs_.push_back(ref);
        } else {
            refs_ = {ref};
        }
        updateVisuals();
        if (!pendingSecondPoint()) emit singlePickSatisfied(slotKey_);
        emit selectionModified();
        return;
    }
    if (!allowMultiple_) {
        if (refs_.size() == 1 && sameTopoRef(refs_.front(), ref)) {
            if (ref.hasExactPickPoint &&
                (!refs_.front().hasExactPickPoint ||
                 (ref.exactPickPoint - refs_.front().exactPickPoint).lengthSq() > 1e-4)) {
                refs_ = {ref};
            } else {
                refs_.clear();
            }
        } else {
            refs_ = {ref};
        }

        updateVisuals();
        if (!refs_.empty()) {
            emit singlePickSatisfied(slotKey_);
        }
        emit selectionModified();
        return;
    }

    auto it = std::find_if(refs_.begin(), refs_.end(), [&](const TopoRef& r) {
        return sameTopoRef(r, ref);
    });
    if (it != refs_.end()) {
        refs_.erase(it);
    } else {
        refs_.push_back(ref);
    }

    updateVisuals();
    emit selectionModified();
}

void SelectionCollectorWidget::clearRefs() {
    if (refs_.empty()) {
        return;
    }
    refs_.clear();
    updateVisuals();
    emit selectionModified();
}

void SelectionCollectorWidget::mousePressEvent(QMouseEvent* event) {
    QFrame::mousePressEvent(event);
    if (!active_) {
        setActiveSlot(true);
    }
    emit activated(slotKey_);
}

void SelectionCollectorWidget::updateVisuals() {
    const bool filled = !refs_.empty();
    const VisualState state{mode_, active_, slotColorIndex_, ownerColorIndex_, filled};
    const bool themeChanged = !lastStyle_ || lastStyle_->theme != mode_;
    if (!lastStyle_ || *lastStyle_ != state) {
        const auto p = ds::palette(mode_);
        const auto slotColor = [&](int index) { return index == 0 ? p.slot1 : index == 1 ? p.slot2 : p.warning; };
        const QColor slot = slotColor(slotColorIndex_);
        const QColor tint = slotColorIndex_ == 0 ? p.slot1Bg : slotColorIndex_ == 1 ? p.slot2Bg : p.warningBg;
        const QColor border = slot;
        const bool paletteChanged = themeChanged || lastStyle_->slotColor != slotColorIndex_;
        const bool activeChanged = !lastStyle_ || lastStyle_->active != active_;
        if (activeChanged) setProperty("activeSlot",active_);
        if (paletteChanged) {
            setStyleSheet(QStringLiteral(
                "QFrame#NxSelectionCollector { background: %1; border: 1px %2 %3; border-radius: 16px; }"
                "QFrame#NxSelectionCollector[activeSlot=\"true\"] { border-width: 2px; }"
                "QLabel { background: transparent; border: none; color: %4; }"
                "QPushButton#NxClearCollector { background: transparent; border: none; border-radius: 10px; padding: 0; min-height: 0; }"
                "QPushButton#NxClearCollector:hover { background: %5; }")
                .arg(tint.name(),slotColorIndex_ >= 2 ? QStringLiteral("dashed") : QStringLiteral("solid"),
                     border.name(),p.textPrimary.name(),p.errorBg.name()));
        } else if (activeChanged) {
            // Re-evaluate just this frame's border without cascading a new sheet to its children.
            style()->unpolish(this);
            style()->polish(this);
            update();
        }
        if (paletteChanged || lastStyle_->ownerColor != ownerColorIndex_ || (activeChanged && ownerColorIndex_ < 0)) {
            stripe_->setStyleSheet(QStringLiteral("background: %1; border: none; border-radius: 1px;")
                                       .arg(ownerColorIndex_ >= 0 ? slotColor(ownerColorIndex_).name() :
                                            active_ ? slot.name() : QStringLiteral("transparent")));
        }
        if (activeChanged) titleLbl_->setFont(ds::uiFont(ds::type::body, active_ ? QFont::DemiBold : QFont::Normal));
        if (paletteChanged || lastStyle_->filled != filled || (activeChanged && !filled)) {
            countBadge_->setStyleSheet(QStringLiteral(
                "background: %1; color: %2; border: 1px solid %3; border-radius: 9px; padding: 0 6px; font-weight: 600; font-size: 8pt;")
                .arg((filled ? slot : active_ ? tint : p.inputDisabled).name(),
                     (filled ? p.textOnAccent : p.textSecondary).name(),border.name()));
        }
        clearBtn_->setVisible(filled);
        lastStyle_ = state;
    }
    const qreal dpr = devicePixelRatioF();
    if (themeChanged || lastGlyphKind_ != expectedKind_ || lastGlyphDpr_ != dpr) {
        glyph_->setPixmap(VectorIcons::pixmap(subshapeIcon(expectedKind_), 16, dpr, mode_ == ThemeMode::HorizonDark));
        lastGlyphKind_ = expectedKind_;
        lastGlyphDpr_ = dpr;
    }
    if (themeChanged) clearBtn_->setIcon(VectorIcons::icon(CadIconId::UiClose, mode_ == ThemeMode::HorizonDark));
    const QString count = pendingSecondPoint() ? QStringLiteral("P1 / 2") :
        adaptiveDirection_ && refs_.size() == 2 ? QStringLiteral("P1 → P2") : filled ? QStringLiteral("已选 %1").arg(refs_.size())
        : !active_ ? QStringLiteral("未选") : optional_ ? QStringLiteral("可选") : QStringLiteral("待选择");
    countBadge_->setText(count);
    setAccessibleName(promptLabel_ + QLatin1Char(' ') + count);
}

// ============================================================================
// BlockUiDialogPanel Implementation
// ============================================================================

BlockUiDialogPanel::BlockUiDialogPanel(QWidget* parent)
    : QFrame(parent) {
    setObjectName(QStringLiteral("NxBlockUiPanel"));
    setMinimumWidth(285);

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(0, 0, 0, 0);
    rootLayout->setSpacing(0);

    auto* headerBar = new QFrame(this);
    headerBar->setObjectName(QStringLiteral("NxDialogHeaderBar"));
    headerBar->setFixedHeight(ds::size::dialogHeaderH);
    auto* headerLayout = new QHBoxLayout(headerBar);
    headerLayout->setContentsMargins(12,2,8,2);
    headerLayout->setSpacing(ds::space::sm);
    headerIcon_ = new QLabel(headerBar);
    headerIcon_->setFixedSize(16,16);
    headerLayout->addWidget(headerIcon_);
    headerTitle_ = new ElidedLabel(QStringLiteral("特征操作对话框"),headerBar);
    headerTitle_->setObjectName(QStringLiteral("NxHeaderTitle"));
    headerTitle_->setFont(ds::uiFont(ds::type::subtitle,QFont::DemiBold));
    headerLayout->addWidget(headerTitle_,1);
    editBadge_ = new QLabel(headerBar);
    editBadge_->setObjectName(QStringLiteral("NxEditBadge"));
    editBadge_->hide();
    headerLayout->addWidget(editBadge_);
    auto headerButton = [&](const QString& name, const QString& tip) {
        auto* button = new QToolButton(headerBar);
        button->setObjectName(name);
        button->setFixedSize(24,24);
        button->setToolTip(tip);
        button->setAccessibleName(tip);
        headerLayout->addWidget(button);
        return button;
    };
    auto* resetHeaderBtn = headerButton(QStringLiteral("NxHeaderReset"), QStringLiteral("重置参数到默认值"));
    auto* closeBtn = headerButton(QStringLiteral("NxHeaderClose"), QStringLiteral("关闭 (Esc)"));
    connect(closeBtn,&QToolButton::clicked,this,&BlockUiDialogPanel::cancelRequested);
    rootLayout->addWidget(headerBar);
    stepBanner_ = new StepCueBanner(this);
    rootLayout->addWidget(stepBanner_);
    modeStripHost_ = new QFrame(this);
    modeStripHost_->setObjectName(QStringLiteral("NxCommandModeStripHost"));
    auto* stripLayout = new QVBoxLayout(modeStripHost_);
    stripLayout->setContentsMargins(8,6,8,6);
    stripLayout->setSpacing(0);
    modeStripHost_->hide();
    rootLayout->addWidget(modeStripHost_);
    statusBanner_ = new QLabel(this);
    statusBanner_->setObjectName(QStringLiteral("NxStatusBanner"));
    statusBanner_->setWordWrap(true);
    statusBanner_->setTextFormat(Qt::PlainText);
    statusBanner_->setContentsMargins(10,4,10,4);
    statusBanner_->hide();
    rootLayout->addWidget(statusBanner_);

    auto* scrollArea = new FieldScrollArea(this);
    scrollArea->setWidgetResizable(true);
    scrollArea->setFrameShape(QFrame::NoFrame);
    scrollArea->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);

    auto* scrollContent = new QWidget(scrollArea);
    scrollContent->setMinimumWidth(0);
    scrollContent->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
    auto* scrollOuterLayout = new QVBoxLayout(scrollContent);
    scrollOuterLayout->setSizeConstraints(QLayout::SetNoConstraint, QLayout::SetMinimumSize);
    scrollOuterLayout->setContentsMargins(8, 8, 8, 8);
    scrollOuterLayout->setSpacing(8);

    groupsContainerLayout_ = new QVBoxLayout();
    groupsContainerLayout_->setContentsMargins(0, 0, 0, 0);
    groupsContainerLayout_->setSpacing(8);
    scrollOuterLayout->addLayout(groupsContainerLayout_);
    scrollOuterLayout->addStretch(1);

    scrollContent->setObjectName(QStringLiteral("NxScrollContent"));
    scrollArea->setWidget(scrollContent);
    auto* fades = new ScrollFades(scrollArea);
    fades->setObjectName(QStringLiteral("NxScrollFades"));
    rootLayout->addWidget(scrollArea, 1);

    auto* footerFrame = new QFrame(this);
    footerFrame->setObjectName(QStringLiteral("NxDialogFooter"));
    auto* footerLayout = new QHBoxLayout(footerFrame);
    footerLayout->setContentsMargins(8,8,8,8);
    footerLayout->setSpacing(ds::space::sm);
    auto footerButton = [&](const QString& label, int stretch) {
        auto* button = new QPushButton(label,footerFrame);
        button->setFixedHeight(28);
        button->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
        button->setCursor(Qt::PointingHandCursor);
        footerLayout->addWidget(button,stretch);
        return button;
    };
    auto* okBtn = footerButton(QStringLiteral("确定"),2);
    okBtn->setProperty("primary",true);
    okBtn->setToolTip(QStringLiteral("MB2 / Enter"));
    connect(okBtn,&QPushButton::clicked,this,&BlockUiDialogPanel::okRequested);
    auto* applyBtn = footerButton(QStringLiteral("应用"),1);
    applyBtn->setToolTip(QStringLiteral("提交特征并保持对话框开启以继续创建"));
    connect(applyBtn,&QPushButton::clicked,this,&BlockUiDialogPanel::applyRequested);
    auto* cancelBtn = footerButton(QStringLiteral("取消"),1);
    connect(cancelBtn,&QPushButton::clicked,this,&BlockUiDialogPanel::cancelRequested);
    auto* resetBtn = footerButton(QStringLiteral("重置"),1);
    footerButtons_ = {{FooterButton::Ok, okBtn}, {FooterButton::Apply, applyBtn},
                      {FooterButton::Cancel, cancelBtn}, {FooterButton::Reset, resetBtn}};
    for (auto* button : footerButtons_) {
        button->setProperty("defaultText", button->text());
        button->setProperty("defaultTip", button->toolTip());
    }
    rootLayout->addWidget(footerFrame);

    auto* escape = new QAction(this);
    escape->setShortcut(QKeySequence(Qt::Key_Escape));
    escape->setShortcutContext(Qt::WidgetWithChildrenShortcut);
    addAction(escape);
    connect(escape,&QAction::triggered,this,[this] {
        if (isCommandActive() && !QApplication::activePopupWidget()) emit cancelRequested();
    });
    setFocusPolicy(Qt::StrongFocus);

    auto performReset = [this]() {
        // The measurement controller owns the per-mode reset, including its vector inputs.
        if (activeCommandId_ == QStringLiteral("UG_ANALYZE_MEASURE") && modeStrip_) {
            emit resetRequested();
            return;
        }
        for (auto* col : collectorOrder_) {
            if (!col) continue;
            if (col->isAdaptiveDirection() && !col->selectedRefs().empty()) emit directionSelectionChanged({});
            QSignalBlocker blk(col);
            col->clearRefs();
        }
        for (auto& [k, ed] : lineEdits_) {
            if (!ed) continue;
            QSignalBlocker blk(ed);
            ed->setText(ed->property("ugnx_default").toString());
            ed->refreshEvaluation();
        }
        for (auto& [k, cb] : combos_) {
            if (!cb) continue;
            QSignalBlocker blk(cb);
            cb->setCurrentIndex(cb->property("ugnx_default").toInt());
            cb->setToolTip(cb->currentText());
        }
        for (auto& [k, ck] : checks_) {
            if (!ck) continue;
            QSignalBlocker blk(ck);
            ck->setChecked(ck->property("ugnx_default").toBool());
        }
        if (!collectorOrder_.empty() && collectorOrder_.front()) {
            activateCollector(collectorOrder_.front()->slotKey());
        }
        setStatusBanner({});
        updateVisibleCollector();
        emitDualSlotState();
        emit parametersChanged();
        emit resetRequested();
    };
    connect(resetBtn, &QPushButton::clicked, this, performReset);
    connect(resetHeaderBtn, &QToolButton::clicked, this, performReset);
    setThemeMode(palette().window().color().lightness() < 120 ? ThemeMode::HorizonDark : ThemeMode::HorizonLight);
}

BlockUiDialogPanel::~BlockUiDialogPanel() {
    for (auto* vc : constructorOrder_) vc->host_ = nullptr;
    qApp->removeEventFilter(this);
}

void BlockUiDialogPanel::beginCommand(
    const QString& commandId,
    const QString& titleText,
    SafeTag editingFeatureTag) {
    clearPanel();
    activeCommandId_ = commandId;
    stepBanner_->setProperty("measureCue",commandId == QStringLiteral("UG_ANALYZE_MEASURE"));
    editingFeatureTag_ = editingFeatureTag;
    qApp->installEventFilter(this);

    static const QRegularExpression suffix(QStringLiteral(R"(\s*(?:\[[^\[\]]*\]\s*)+$)"));
    QString title = titleText;
    headerTitle_->setFullText(title.remove(suffix).trimmed());
    editBadge_->setText(QStringLiteral("编辑 #%1").arg(editingFeatureTag));
    editBadge_->setVisible(editingFeatureTag != kNullTag);
    refreshHeaderIcon();
    show();
    refreshCue();
}

void BlockUiDialogPanel::clearPanel() {
    qApp->removeEventFilter(this);
    activeCommandId_.clear();
    editingFeatureTag_ = kNullTag;
    activeCollector_ = nullptr;

    collectorOrder_.clear();
    collectors_.clear();
    expressionOrder_.clear();
    lineEdits_.clear();
    combos_.clear();
    checks_.clear();
    infoBoxes_.clear();
    tables_.clear();
    fieldRows_.clear();
    groups_.clear();
    const auto editors = std::exchange(constructorOrder_, {});
    constructors_.clear();
    readoutCards_.clear();
    readyInstruction_.clear();
    readyHint_.clear();
    extraReadyGate_ = {};
    for (auto* vc : editors) {
        vc->blockSignals(true);
        vc->host_ = nullptr;
        delete vc;
    }
    setCommandModeStrip(nullptr);
    for (auto* button : footerButtons_) {
        button->setText(button->property("defaultText").toString());
        button->setToolTip(button->property("defaultTip").toString());
        button->show();
    }
    exprs_ = nullptr;
    hint_.clear();

    if (groupsContainerLayout_) {
        while (QLayoutItem* item = groupsContainerLayout_->takeAt(0)) {
            if (QWidget* w = item->widget()) {
                delete w;
            }
            delete item;
        }
    }

    headerTitle_->setFullText(QStringLiteral("特征操作对话框"));
    editBadge_->hide();
    statusBanner_->clear();
    statusBanner_->hide();
    refreshHeaderIcon();
    refreshCue();
    emitDualSlotState();
}

QVBoxLayout* BlockUiDialogPanel::addBlockGroup(const QString& groupTitle) {
    return addBlockGroup(groupTitle, {});
}

QVBoxLayout* BlockUiDialogPanel::addBlockGroup(const QString& groupTitle, const QString& groupKey) {
    auto* card = new QFrame(this);
    card->setObjectName(QStringLiteral("NxBlockGroupCard"));
    auto* cardLayout = new QVBoxLayout(card);
    cardLayout->setContentsMargins(0,0,0,0);
    cardLayout->setSpacing(0);
    auto* toggle = new QPushButton(groupTitle,card);
    toggle->setObjectName(QStringLiteral("NxBlockGroupToggle"));
    toggle->setCheckable(true);
    toggle->setChecked(true);
    toggle->setCursor(Qt::PointingHandCursor);
    toggle->setIconSize(QSize(16,16));
    toggle->setIcon(VectorIcons::icon(CadIconId::UiChevronDown,mode_ == ThemeMode::HorizonDark));
    cardLayout->addWidget(toggle);

    auto* content = new QWidget(card);
    content->setProperty("blockGroupContent", true);
    auto* layout = new QVBoxLayout(content);
    layout->setContentsMargins(10,8,10,10);
    layout->setSpacing(ds::space::sm);
    cardLayout->addWidget(content);
    connect(toggle,&QPushButton::toggled,card,[this,toggle,content](bool expanded) {
        {
            QScopedValueRollback change(changingVisibility_,true);
            content->setVisible(expanded);
        }
        toggle->setIcon(VectorIcons::icon(expanded ? CadIconId::UiChevronDown : CadIconId::UiChevronRight,
                                          mode_ == ThemeMode::HorizonDark));
        updateVisibleCollector();
        emitDualSlotState();
    });
    if (!groupKey.isEmpty()) groups_.insert(groupKey, {card, toggle});
    groupsContainerLayout_->addWidget(card);
    card->show();
    return layout;
}

void BlockUiDialogPanel::beginBatchUpdate() {
    // Showing a group normally forces a layout of the entire scroll area.
    // Let Qt lay out the final set of groups once, after the outermost batch.
    if (batchUpdateDepth_++ == 0)
        groupsContainerLayout_->parentWidget()->layout()->setEnabled(false);
}

void BlockUiDialogPanel::endBatchUpdate() {
    Q_ASSERT(batchUpdateDepth_ > 0);
    if (--batchUpdateDepth_ == 0) {
        auto* layout = groupsContainerLayout_->parentWidget()->layout();
        layout->setEnabled(true);
        layout->invalidate();
        updateVisibleCollector();
        emitDualSlotState();
    }
}

void BlockUiDialogPanel::setGroupVisible(const QString& key, bool visible) {
    const auto it = groups_.constFind(key);
    if (it == groups_.cend() || it->card->isHidden() == !visible) return;
    {
        QScopedValueRollback change(changingVisibility_,true);
        it->card->setVisible(visible);
    }
    updateVisibleCollector();
    emitDualSlotState();
    emit groupVisibilityChanged(key, visible);
}

bool BlockUiDialogPanel::isGroupVisible(const QString& key) const {
    const auto it = groups_.constFind(key);
    return it != groups_.cend() && !it->card->isHidden();
}

void BlockUiDialogPanel::setGroupTitle(const QString& key, const QString& title) {
    if (auto it = groups_.constFind(key); it != groups_.cend()) it->toggle->setText(title);
}

void BlockUiDialogPanel::setGroupExpanded(const QString& key, bool expanded) {
    if (auto it = groups_.constFind(key); it != groups_.cend()) it->toggle->setChecked(expanded);
}

void BlockUiDialogPanel::setFieldRowVisible(const QString& key, bool visible) {
    if (auto* row = fieldRows_.value(key)) {
        {
            QScopedValueRollback change(changingVisibility_,true);
            row->setVisible(visible);
        }
        updateVisibleCollector();
        emitDualSlotState();
    }
}

SelectionCollectorWidget* BlockUiDialogPanel::addCollector(
    QVBoxLayout* group,
    const QString& key,
    const QString& label,
    SubshapeKind kind,
    bool allowMultiple) {
    const int index = static_cast<int>(collectorOrder_.size());
    const SlotRole role = index == 0 ? SlotRole::Primary : index == 1 ? SlotRole::Secondary : SlotRole::Auxiliary;
    return addCollector(group, key, label, kind, allowMultiple, role, index);
}

SelectionCollectorWidget* BlockUiDialogPanel::addCollector(QVBoxLayout* group, const QString& key,
    const QString& label, SubshapeKind kind, bool allowMultiple, SlotRole role, int slotColorIndex) {
    auto* col = new SelectionCollectorWidget(key, label, kind, allowMultiple, group ? group->parentWidget() : this);
    col->mode_ = mode_;
    col->role_ = role;
    col->slotColorIndex_ = std::max(0, slotColorIndex);
    col->updateVisuals();

    if (group) {
        group->addWidget(col);
    } else {
        groupsContainerLayout_->addWidget(col);
    }

    col->show();
    collectorOrder_.push_back(col);
    collectors_[key] = col;
    fieldRows_[key] = col;

    connect(col, &SelectionCollectorWidget::activated, this, &BlockUiDialogPanel::activateCollector);
    connect(col, &SelectionCollectorWidget::pickRejected, this, [this](const QString& reason) {
        setStatusBanner(reason, true);
    });
    connect(col, &SelectionCollectorWidget::singlePickSatisfied, this, [this,col](const QString&) {
        if (!isCollectorLogicallyVisible(col)) return;
        // Complete the current vector's inputs before its solver can advance to another owner.
        for (auto* vc : constructorOrder_) {
            if (!vc->isAncestorOf(col)) continue;
            for (const auto& key : vc->subCollectorKeys()) {
                if (collectors_.value(key)->selectedRefs().empty()) {
                    activateCollector(key);
                    break;
                }
            }
            return;
        }
        if (col->isAdaptiveDirection()) {
            // An optional slot must not steal subsequent direction corrections.
            for (auto* next : collectorOrder_) {
                if (!next->optional_ && next->selectedRefs().empty() && isCollectorLogicallyVisible(next)) {
                    activateCollector(next->slotKey());
                    break;
                }
            }
            return;
        }
        advanceToNextUnfilledCollector();
    });
    connect(col, &SelectionCollectorWidget::selectionModified, this, [this, col]() {
        if (col->isAdaptiveDirection()) emit directionSelectionChanged(col->selectedRefs());
        hint_.clear();
        refreshCue();
        emitDualSlotState();
        emit parametersChanged();
    });

    if (!activeCollector_ && isCollectorLogicallyVisible(col)) {
        activateCollector(key);
    } else {
        refreshCue();
    }
    return col;
}

void BlockUiDialogPanel::setCollectorPrompt(const QString& key, const QString& prompt) {
    if (auto* col = collectors_.value(key)) {
        col->promptLabel_ = prompt;
        col->titleLbl_->setFullText(prompt);
        col->updateVisuals();
        refreshCue();
    }
}

void BlockUiDialogPanel::setCollectorExpectedKind(const QString& key, SubshapeKind kind) {
    if (auto* col = collectors_.value(key)) {
        col->expectedKind_ = kind;
        col->updateVisuals();
        if (col == activeCollector_) emit collectorActivatedEx(key, kind, col->filter_);
    }
}

void BlockUiDialogPanel::setCollectorAllowMultiple(const QString& key, bool multi) {
    if (auto* col = collectors_.value(key)) {
        col->allowMultiple_ = multi;
        if (!multi && !col->isAdaptiveDirection() && col->refs_.size() > 1) col->setSelectedRefs({col->refs_.back()});
        refreshCue();
    }
}

void BlockUiDialogPanel::setCollectorSlotColor(const QString& key, int index) {
    if (auto* col = collectors_.value(key)) col->setSlotColorIndex(index);
}

void BlockUiDialogPanel::setCollectorRole(const QString& key, SlotRole role) {
    if (auto* col = collectors_.value(key)) {
        col->role_ = role;
        emitDualSlotState();
    }
}

void BlockUiDialogPanel::setCollectorSelectionFilter(const QString& key, SelectionFilterKind filter) {
    if (auto* col = collectors_.value(key)) {
        col->filter_ = filter;
        if (col == activeCollector_) emit collectorActivatedEx(key, col->expectedKind_, filter);
    }
}

void BlockUiDialogPanel::setCollectorOwnerStripe(const QString& key, int index) {
    if (auto* col = collectors_.value(key)) {
        col->ownerColorIndex_ = index;
        col->updateVisuals();
    }
}

void BlockUiDialogPanel::setCuePrefixForCollector(const QString& key, const QString& prefix) {
    if (auto* col = collectors_.value(key)) {
        col->cuePrefix_ = prefix;
        refreshCue();
    }
}

void BlockUiDialogPanel::setCommandModeStrip(QWidget* strip) {
    if (strip == modeStrip_) return;
    delete modeStrip_;
    modeStrip_ = strip;
    if (strip) {
        modeStripHost_->layout()->addWidget(strip);
        if (auto* selector = qobject_cast<MeasureModeSelector*>(strip)) selector->setThemeMode(mode_);
        strip->show();
    }
    modeStripHost_->setVisible(strip != nullptr);
}

MeasureReadoutCard* BlockUiDialogPanel::addReadoutCard(QVBoxLayout* group, const QString& key) {
    auto* card = new MeasureReadoutCard(this);
    card->setThemeMode(mode_);
    (group ? group : groupsContainerLayout_)->addWidget(card);
    readoutCards_[key] = card;
    fieldRows_[key] = card;
    return card;
}

MeasureReadoutCard* BlockUiDialogPanel::readoutCard(const QString& key) const { return readoutCards_.value(key); }

VectorConstructorWidget* BlockUiDialogPanel::addVectorConstructor(QVBoxLayout* group, const QString& key,
                                                                   const QString& title, int ownerColorIndex) {
    auto* vc = new VectorConstructorWidget(this, key, title, ownerColorIndex);
    (group ? group : groupsContainerLayout_)->addWidget(vc);
    fieldRows_[key] = vc;
    vc->show();
    return vc;
}

VectorConstructorWidget* BlockUiDialogPanel::vectorConstructor(const QString& key) const { return constructors_.value(key); }

void BlockUiDialogPanel::setReadyCue(const QString& instruction, const QString& nextHint) {
    if (readyInstruction_ == instruction && readyHint_ == nextHint) return;
    readyInstruction_ = instruction;
    readyHint_ = nextHint;
    refreshCue();
}

void BlockUiDialogPanel::setExtraReadyGate(std::function<std::optional<QString>()> gate) {
    extraReadyGate_ = std::move(gate);
    refreshCue();
}

void BlockUiDialogPanel::setFooterButton(FooterButton b, const QString& text, const QString& tooltip, bool visible) {
    if (auto* button = footerButtons_.value(b)) {
        button->setText(text);
        button->setToolTip(tooltip);
        button->setVisible(visible);
    }
}

QLineEdit* BlockUiDialogPanel::addExpressionField(
    QVBoxLayout* group,
    const QString& key,
    const QString& label,
    const QString& defaultFormula,
    const QString& unitSuffix) {
    return addField(group,key,label,defaultFormula,unitSuffix,false);
}

QLineEdit* BlockUiDialogPanel::addTextField(QVBoxLayout* group, const QString& key, const QString& label,
                                            const QString& defaultText, const QString& placeholder) {
    auto* edit = addField(group,key,label,defaultText,{},true);
    edit->setPlaceholderText(placeholder);
    return edit;
}

QLineEdit* BlockUiDialogPanel::addField(QVBoxLayout* group, const QString& key, const QString& label,
                                         const QString& initial, const QString& unit, bool textOnly) {
    auto* rowWidget = new QWidget(this);
    auto* edit = new ExpressionSpinEdit(rowWidget);
    edit->setProperty("ugnx_default",initial);
    edit->setUnitSuffix(unit);
    edit->setExpressionContext(exprs_);
    static const QRegularExpression countLabel(QStringLiteral("数量|个数|次数|齿数|阶数"));
    static const QRegularExpression range(QStringLiteral(R"(\((-?\d+(?:\.\d+)?)\s*[–\-~]\s*(-?\d+(?:\.\d+)?)\))"));
    if (textOnly) edit->setMode(ExpressionSpinEdit::Mode::Text);
    else if (countLabel.match(label).hasMatch()) edit->setMode(ExpressionSpinEdit::Mode::Integer);
    const auto match = range.match(label);
    if (match.hasMatch()) edit->setRange(match.captured(1).toDouble(),match.captured(2).toDouble());
    edit->setText(initial);
    edit->setAccessibleName(label);

    QLabel* fieldLabel;
    if (textOnly) fieldLabel = new ElidedLabel(label,rowWidget);
    else fieldLabel = new ScrubLabel(label,edit,rowWidget);
    QToolButton* fx = nullptr;
    if (!textOnly) {
        fx = new QToolButton(rowWidget);
        fx->setObjectName(QStringLiteral("NxExpressionMenu"));
        fx->setText(QStringLiteral("fx"));
        fx->setFixedHeight(20);
        fx->setPopupMode(QToolButton::InstantPopup);
        fx->setToolTip(QStringLiteral("表达式变量与常用数值"));
        auto* menu = new QMenu(fx);
        fx->setMenu(menu);
        auto* variables = menu->addMenu(QStringLiteral("插入表达式变量"));
        auto* values = menu->addMenu(QStringLiteral("常用值"));
        menu->addSeparator();
        auto* copy = menu->addAction(QStringLiteral("复制数值"));
        connect(copy,&QAction::triggered,edit,[edit] {
            if (const auto value = edit->evaluatedValue())
                QApplication::clipboard()->setText(QString::number(*value,'g',15));
        });
        menu->addAction(QStringLiteral("恢复默认值"), edit, [edit] {
            edit->setText(edit->property("ugnx_default").toString());
        });
        connect(menu,&QMenu::aboutToShow,edit,[this,edit,variables,values,copy] {
            variables->clear();
            if (exprs_) {
                for (const auto& entry : exprs_->allEntries()) {
                    const QString name = QString::fromStdString(entry.name);
                    variables->addAction(name,edit,[edit,name] { edit->insert(name); });
                }
            }
            variables->setEnabled(!variables->isEmpty());
            values->clear();
            for (const auto value : edit->quickValues()) {
                const QString number = QString::number(value,'g',15);
                values->addAction(number,edit,[edit,number] { edit->setText(number); });
            }
            values->setEnabled(!values->isEmpty());
            copy->setEnabled(edit->evaluatedValue().has_value());
        });
        const auto updateMode = [edit,fx,fieldLabel] {
            const bool numeric = edit->effectiveMode() != ExpressionSpinEdit::Mode::Text;
            fx->setVisible(numeric);
            fieldLabel->setCursor(numeric ? Qt::SizeHorCursor : Qt::ArrowCursor);
        };
        connect(edit,&ExpressionSpinEdit::evaluationChanged,fx,updateMode);
        updateMode();
    }
    layoutFieldRow(fieldLabel, fx, edit, unit);
    (group ? group : groupsContainerLayout_)->addWidget(rowWidget);
    if (!textOnly) expressionOrder_.append(key);
    lineEdits_[key] = edit;
    fieldRows_[key] = rowWidget;
    connect(edit,&QLineEdit::textChanged,this,&BlockUiDialogPanel::parametersChanged);
    return edit;
}

QComboBox* BlockUiDialogPanel::addEnumCombo(
    QVBoxLayout* group,
    const QString& key,
    const QString& label,
    const QStringList& items,
    int defaultIndex) {
    auto* rowWidget = new QWidget(this);
    auto* lbl = new ElidedLabel(label, rowWidget);
    auto* combo = new FieldComboBox(rowWidget);
    combo->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    combo->setMinimumContentsLength(6);
    combo->addItems(items);
    const int safeIdx = items.isEmpty() ? 0 : std::clamp(defaultIndex, 0, static_cast<int>(items.size()) - 1);
    combo->setCurrentIndex(safeIdx);
    combo->setProperty("ugnx_default", safeIdx);
    combo->setAccessibleName(label);
    combo->setToolTip(combo->currentText());
    connect(combo, &QComboBox::currentTextChanged, combo, &QWidget::setToolTip);
    combo->view()->setMinimumWidth(combo->view()->sizeHintForColumn(0) + 24);
    layoutFieldRow(lbl, nullptr, combo, {});
    (group ? group : groupsContainerLayout_)->addWidget(rowWidget);

    combos_[key] = combo;
    fieldRows_[key] = rowWidget;
    connect(combo, &QComboBox::currentIndexChanged, this, [this](int) {
        emit parametersChanged();
    });
    return combo;
}

QCheckBox* BlockUiDialogPanel::addToggle(
    QVBoxLayout* group,
    const QString& key,
    const QString& label,
    bool defaultChecked) {
    auto* chk = new QCheckBox(label, this);
    // Standalone toggles start at the label column so long captions can use the full row.
    chk->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
    chk->setToolTip(label);
    chk->setChecked(defaultChecked);
    chk->setProperty("ugnx_default", defaultChecked);

    if (group) {
        group->addWidget(chk);
    } else {
        groupsContainerLayout_->addWidget(chk);
    }

    checks_[key] = chk;
    fieldRows_[key] = chk;
    connect(chk, &QCheckBox::toggled, this, [this](bool) {
        emit parametersChanged();
    });
    return chk;
}

QLabel* BlockUiDialogPanel::addReadOnlyInfoBox(
    QVBoxLayout* group,
    const QString& key,
    const QString& initialHtmlOrText) {
    auto* lbl = new QLabel(initialHtmlOrText, this);
    lbl->setObjectName(QStringLiteral("NxInfoBox"));
    lbl->setWordWrap(true);
    lbl->setTextFormat(Qt::RichText);
    lbl->setTextInteractionFlags(Qt::TextSelectableByMouse);
    lbl->setContentsMargins(8,6,8,6);
    (group ? group : groupsContainerLayout_)->addWidget(lbl);
    infoBoxes_[key] = lbl;
    fieldRows_[key] = lbl;
    return lbl;
}

void BlockUiDialogPanel::setInfoBoxHtml(const QString& key, const QString& html) {
    auto it = infoBoxes_.find(key);
    if (it != infoBoxes_.end() && it->second) {
        it->second->setText(html);
    }
}

QPushButton* BlockUiDialogPanel::addActionButton(
    QVBoxLayout* group,
    const QString& label,
    std::function<void()> onClick) {
    auto* btn = new QPushButton(label, this);
    btn->setCursor(Qt::PointingHandCursor);
    btn->setMinimumHeight(28);
    if (group) {
        group->addWidget(btn);
    } else {
        groupsContainerLayout_->addWidget(btn);
    }

    connect(btn, &QPushButton::clicked, this, [fn = std::move(onClick)]() {
        if (fn) {
            fn();
        }
    });
    return btn;
}

QString BlockUiDialogPanel::textValue(const QString& key) const {
    auto it = lineEdits_.find(key);
    return (it != lineEdits_.end() && it->second) ? it->second->text().trimmed() : QString();
}

void BlockUiDialogPanel::setTextValue(const QString& key, const QString& val) {
    auto it = lineEdits_.find(key);
    if (it != lineEdits_.end() && it->second && it->second->text() != val) {
        it->second->setText(val);
    }
}

bool BlockUiDialogPanel::hasInvalidExpressions(QString* firstInvalidKeyOut) const {
    if (firstInvalidKeyOut) firstInvalidKeyOut->clear();
    const auto invalid = [this](const ExpressionSpinEdit* edit) {
        // Re-evaluate against the live table, even when textChanged was blocked.
        return activeForValidation(edit, this) && edit->effectiveMode() != ExpressionSpinEdit::Mode::Text
            && !edit->evaluatedValue().has_value();
    };
    for (const auto& key : expressionOrder_) {
        if (!invalid(lineEdits_.at(key))) continue;
        if (firstInvalidKeyOut) *firstInvalidKeyOut = key;
        return true;
    }
    for (const auto* vc : constructorOrder_) {
        if (!std::any_of(vc->components_.begin(), vc->components_.end(), invalid)) continue;
        if (firstInvalidKeyOut) *firstInvalidKeyOut = vc->key_;
        return true;
    }
    return false;
}

bool BlockUiDialogPanel::hasUnfilledRequiredCollectors(QString* firstMissingSlotOut) const {
    if (firstMissingSlotOut) firstMissingSlotOut->clear();
    for (const auto* col : collectorOrder_) {
        if (!activeForValidation(col, this)) continue;
        if (!col->pendingSecondPoint() && (col->optional_ || !col->selectedRefs().empty())) continue;
        if (firstMissingSlotOut) *firstMissingSlotOut = col->slotKey();
        return true;
    }
    return false;
}

double BlockUiDialogPanel::evalDouble(
    const QString& key,
    const ExpressionTable& exprs,
    double fallback) const {
    const QString raw = textValue(key);
    if (raw.isEmpty()) {
        return fallback;
    }

    const Result<double> evalRes = exprs.evaluateFormula(raw.toStdString());
    if (evalRes.ok()) {
        return *evalRes.value;
    }

    bool ok = false;
    const double v = raw.toDouble(&ok);
    return ok ? v : fallback;
}

int BlockUiDialogPanel::enumIndex(const QString& key) const {
    auto it = combos_.find(key);
    return (it != combos_.end() && it->second) ? it->second->currentIndex() : 0;
}

void BlockUiDialogPanel::setEnumIndex(const QString& key, int index) {
    auto it = combos_.find(key);
    if (it != combos_.end() && it->second && it->second->count() > 0) {
        const int clamped = std::clamp(index, 0, it->second->count() - 1);
        if (it->second->currentIndex() != clamped) {
            it->second->setCurrentIndex(clamped);
        }
    }
}

bool BlockUiDialogPanel::boolValue(const QString& key) const {
    auto it = checks_.find(key);
    return (it != checks_.end() && it->second) ? it->second->isChecked() : false;
}

std::vector<TopoRef> BlockUiDialogPanel::collectorRefs(const QString& key) const {
    const auto* col = collectors_.value(key);
    return col ? col->selectedRefs() : std::vector<TopoRef>{};
}

std::vector<TopoRef> BlockUiDialogPanel::slotRefsByIndex(int zeroBasedCollectorIndex) const {
    if (zeroBasedCollectorIndex < 0 ||
        zeroBasedCollectorIndex >= static_cast<int>(collectorOrder_.size())) {
        return {};
    }
    const auto* col = collectorOrder_[static_cast<std::size_t>(zeroBasedCollectorIndex)];
    return col ? col->selectedRefs() : std::vector<TopoRef>{};
}

void BlockUiDialogPanel::activateCollector(const QString& key) {
    auto* target = collectors_.value(key);
    if (target && !isCollectorLogicallyVisible(target)) return;
    bool collapsed = false;
    for (auto* vc : constructorOrder_) {
        if (target && vc->isExpanded() && !vc->isAncestorOf(target)) {
            vc->showEditor(false);
            collapsed = true;
        }
    }
    selectCollector(target);
    if (collapsed) emitDualSlotState();
}

void BlockUiDialogPanel::selectCollector(SelectionCollectorWidget* target) {
    if (activeCollector_ && activeCollector_ != target) activeCollector_->setActiveSlot(false);
    activeCollector_ = target;
    if (target) target->setActiveSlot(true);
    hint_.clear();
    refreshCue();
    if (activeCollector_)
        emit collectorActivatedEx(activeCollector_->slotKey(), activeCollector_->expectedKind_, activeCollector_->filter_);
}

void BlockUiDialogPanel::advanceFromVector(VectorConstructorWidget* completed) {
    bool pastCompleted = false;
    for (auto* col : collectorOrder_) {
        if (completed->isAncestorOf(col)) {
            pastCompleted = true;
            continue;
        }
        if (!pastCompleted) continue;
        if (isCollectorLogicallyVisible(col) && col->selectedRefs().empty()) {
            activateCollector(col->slotKey());
            return;
        }
        for (auto* vc : constructorOrder_) {
            if (vc->isAncestorOf(col) && vc->isVisibleTo(this) && !vc->result().valid) {
                vc->setExpanded(true);
                emit vc->expandRequested(vc->key_);
                return;
            }
        }
    }
}

void BlockUiDialogPanel::advanceToNextUnfilledCollector() {
    const int count = static_cast<int>(collectorOrder_.size());
    const auto current = std::find(collectorOrder_.begin(), collectorOrder_.end(), activeCollector_);
    const int index = current == collectorOrder_.end() ? -1 : static_cast<int>(current - collectorOrder_.begin());

    // Follow the visible collector order, wrapping once when an earlier slot was cleared.
    for (int offset = 1; offset <= count; ++offset) {
        const int next = (index + offset) % count;
        auto* col = collectorOrder_[next];
        if (next == index || !isCollectorLogicallyVisible(col) || !col->selectedRefs().empty()) continue;
        activateCollector(col->slotKey());
        return;
    }
    // Preserve automatic forward selection when replacing a pick in an already-filled single-pick sequence.
    if (index >= 0 && index + 1 < count) {
        auto* next = collectorOrder_[index + 1];
        if (isCollectorLogicallyVisible(next) && !next->allowMultiple()) activateCollector(next->slotKey());
    }
}

bool BlockUiDialogPanel::isCollectorLogicallyVisible(const SelectionCollectorWidget* col) const {
    for (const QWidget* w = col; w && w != this; w = w->parentWidget())
        if (w->isHidden()) return false;
    return col != nullptr;
}

std::vector<TopoRef> BlockUiDialogPanel::refsByRole(SlotRole role) const {
    std::vector<TopoRef> refs;
    for (const auto* col : collectorOrder_) {
        if (col->role_ == role && isCollectorLogicallyVisible(col))
            refs.insert(refs.end(), col->refs_.begin(), col->refs_.end());
    }
    return refs;
}

void BlockUiDialogPanel::emitDualSlotState() {
    if (batchUpdateDepth_ > 0) return;
    emit collectorSlotsUpdated(refsByRole(SlotRole::Primary), refsByRole(SlotRole::Secondary));
    emit constructSlotsUpdated(refsByRole(SlotRole::Construct));
}

void BlockUiDialogPanel::refreshHeaderIcon() {
    const auto p = ds::palette(mode_);
    const auto* command = CommandRegistry::findById(activeCommandId_);
    headerIcon_->setPixmap(headerGlyph(command ? command->icon : CadIconId::UiInfo, this, p));
}

void BlockUiDialogPanel::setStatusBanner(const QString& message, bool isError) {
    QString text = message.trimmed();
    const bool warning = text.startsWith(QChar(0x26A0));
    if (warning) {
        text.remove(0,1);
        if (text.startsWith(QChar(0xFE0F))) text.remove(0,1);
        text = text.trimmed();
    }
    const bool alert = !text.isEmpty() && (isError || warning);
    if (alert == !statusBanner_->isHidden() && statusBanner_->text() == (alert ? text : QString()) &&
        statusBanner_->property("warning").toBool() == (warning && !isError) && hint_ == (alert ? QString() : text))
        return;
    hint_ = alert ? QString() : text;
    statusBanner_->setText(alert ? text : QString());
    statusBanner_->setProperty("warning",warning && !isError);
    statusBanner_->style()->unpolish(statusBanner_);
    statusBanner_->style()->polish(statusBanner_);
    statusBanner_->setVisible(alert);
    refreshCue();
}

void BlockUiDialogPanel::setExpressionContext(const ExpressionTable* exprs) {
    exprs_ = exprs;
    for (const auto& [key,field] : lineEdits_) {
        field->setExpressionContext(exprs);
    }
    for (auto* vc : constructors_)
        for (auto* edit : vc->findChildren<ExpressionSpinEdit*>()) edit->setExpressionContext(exprs);
}

DataTableBox* BlockUiDialogPanel::addDataTable(QVBoxLayout* group, const QString& key, const QStringList& headers,
                                              const QList<QStringList>& rows, const QList<Qt::Alignment>& alignments,
                                              const QString& footnote) {
    auto* layout = group ? group : groupsContainerLayout_;
    auto* table = new DataTableBox(this);
    table->setThemeMode(mode_);
    table->setColumns(headers,alignments);
    table->setRows(rows);
    tables_[key] = table;
    if (footnote.isEmpty()) {
        layout->addWidget(table);
        fieldRows_[key] = table;
    } else {
        auto* holder = new QWidget(this);
        auto* stack = new QVBoxLayout(holder);
        stack->setContentsMargins(0,0,0,0);
        stack->setSpacing(ds::space::sm);
        stack->addWidget(table);
        auto* note = new QLabel(footnote,holder);
        note->setObjectName(QStringLiteral("NxTableFootnote"));
        note->setWordWrap(true);
        stack->addWidget(note);
        layout->addWidget(holder);
        fieldRows_[key] = holder;
    }
    return table;
}

void BlockUiDialogPanel::setDataTableRows(const QString& key, const QList<QStringList>& rows) {
    const auto it = tables_.find(key);
    if (it != tables_.end()) it->second->setRows(rows);
}

QList<QPushButton*> BlockUiDialogPanel::addActionChips(QVBoxLayout* group,
                                                       const QList<QPair<QString,std::function<void()>>>& chips, int columns) {
    QList<QPushButton*> buttons;
    if (chips.isEmpty()) return buttons;
    columns = std::max(1, columns);
    auto* holder = new QWidget(this);
    auto* grid = new QGridLayout(holder);
    grid->setContentsMargins(0,0,0,0);
    grid->setSpacing(ds::space::sm);
    for (int col = 0; col < columns; ++col) grid->setColumnStretch(col, 1);
    for (int i = 0; i < chips.size(); ++i) {
        auto* chip = new ActionChip(chips[i].first,holder);
        connect(chip,&QPushButton::clicked,this,[fn = chips[i].second] { if (fn) fn(); });
        grid->addWidget(chip,i/columns,i%columns);
        buttons.append(chip);
    }
    (group ? group : groupsContainerLayout_)->addWidget(holder);
    return buttons;
}

void BlockUiDialogPanel::setCollectorOptional(const QString& key, bool optional) {
    const auto it = collectors_.find(key);
    if (it == collectors_.end()) return;
    auto* col = it.value();
    col->optional_ = optional || col->promptLabel_.contains(QStringLiteral("可选"))
        || col->promptLabel_.contains(QStringLiteral("optional"), Qt::CaseInsensitive);
    col->updateVisuals();
    refreshCue();
}

SelectionCollectorWidget* BlockUiDialogPanel::pendingDirection() const {
    for (auto* col : collectorOrder_)
        if (col->pendingSecondPoint() && activeForValidation(col, this)) return col;
    return nullptr;
}

StepCueState BlockUiDialogPanel::currentStepCue() const {
    StepCueState cue;
    if (!isCommandActive()) return cue;
    const SelectionCollectorWidget* firstMissing = nullptr;
    int firstIndex = 0, activeIndex = 0;
    for (const auto* col : collectorOrder_) {
        if (!isCollectorLogicallyVisible(col)) continue;
        ++cue.stepCount;
        if (col == activeCollector_) activeIndex = cue.stepCount;
        if (!firstMissing && !col->optional_ && col->selectedRefs().empty()) {
            firstMissing = col;
            firstIndex = cue.stepCount;
        }
    }
    ++cue.stepCount;
    if (pendingDirection()) {
        cue.ready = false;
        cue.stepIndex = activeIndex ? activeIndex : cue.stepCount;
        cue.instruction = activeCommandId_ == "UG_ANALYZE_MEASURE"
            ? QStringLiteral("已选起点，请继续选择第 2 个点建立矢量")
            : QStringLiteral("已选参考起点，请继续选择第 2 个点以建立方向向量");
        cue.nextHint = QStringLiteral("选择面或边可直接替换方向，清除可重新选择");
        return cue;
    }
    cue.ready = !firstMissing;
    if (cue.ready) {
        cue.stepIndex = cue.stepCount;
        cue.instruction = readyInstruction_.isEmpty() ? QStringLiteral("确认参数") : readyInstruction_;
        cue.nextHint = readyHint_.isEmpty() ? QStringLiteral("应用 = 保留对话框 · [MB2] [Enter] 确定 · [Esc] 取消") : readyHint_;
        if (extraReadyGate_) {
            if (auto reason = extraReadyGate_()) {
                cue.ready = false;
                cue.instruction = *reason;
                cue.nextHint = QStringLiteral("完成输入后继续");
            }
        }
    } else {
        const auto* current = activeIndex ? activeCollector_ : firstMissing;
        cue.stepIndex = activeIndex ? activeIndex : firstIndex;
        cue.optional = current->optional_;
        cue.instruction = QStringLiteral("选择 ") + current->cuePrefix_ + current->promptLabel_;
        if (cue.optional && !cue.instruction.contains(QStringLiteral("可选")))
            cue.instruction += QStringLiteral("（可选）");
        cue.nextHint = current->allowMultiple() ? QStringLiteral("可多选，Ctrl+单击 取消")
            : QStringLiteral("单选后自动进入下一步");
        if (!hint_.isEmpty()) cue.nextHint += QStringLiteral(" · ") + hint_;
        cue.nextHint += QStringLiteral(" · [MB2] [Enter] 下一步 · [Esc] 取消");
    }
    return cue;
}

void BlockUiDialogPanel::refreshCue() {
    if (batchUpdateDepth_ > 0) return;
    const auto cue = currentStepCue();
    stepBanner_->setState(cue);
    emit stepCueChanged(cue);
}

void BlockUiDialogPanel::updateVisibleCollector() {
    if (batchUpdateDepth_ > 0) return;
    if (!isCollectorLogicallyVisible(activeCollector_)) {
        SelectionCollectorWidget* firstVisible = nullptr;
        for (auto* col : collectorOrder_) {
            if (!isCollectorLogicallyVisible(col)) continue;
            if (!firstVisible) firstVisible = col;
            if (col->selectedRefs().empty()) {
                selectCollector(col);
                return;
            }
        }
        selectCollector(firstVisible);
        return;
    }
    refreshCue();
}

bool BlockUiDialogPanel::advanceOrConfirm() {
    if (!isCommandActive()) return false;
    if (auto* pending = pendingDirection()) {
        activateCollector(pending->slotKey());
        setStatusBanner("已选第 1 个参考点，请继续选择第 2 个点建立方向向量（或清除参考方向）", true);
        return true;
    }
    if (activeCollector_ && (activeCollector_->isAdaptiveDirection() || activeCommandId_ == "UG_DATUM_AXIS") && extraReadyGate_) {
        if (const auto reason = extraReadyGate_()) {
            setStatusBanner(*reason, true);
            return true;
        }
    }
    if (!currentStepCue().ready && (!activeCollector_ || !activeCollector_->selectedRefs().empty() || activeCollector_->optional_)) {
        const auto* previous = activeCollector_;
        advanceToNextUnfilledCollector();
        if (activeCollector_ != previous) return true;
    }
    if (extraReadyGate_ && extraReadyGate_().has_value()) return true;
    emit okRequested();
    return false;
}

bool BlockUiDialogPanel::handleEnter(QKeyEvent* event) {
    if (!isCommandActive() || (event->modifiers() & ~Qt::KeyboardModifiers(Qt::KeypadModifier))
        || (event->key() != Qt::Key_Return && event->key() != Qt::Key_Enter)
        || QApplication::activePopupWidget()) return false;
    QWidget* focus = QApplication::focusWidget();
    if (qobject_cast<QTextEdit*>(focus) || qobject_cast<QPlainTextEdit*>(focus)) return false;
    if (auto* combo = qobject_cast<QComboBox*>(focus); combo && combo->view()->isVisible()) return false;
    if (focus && focus->property("vectorComponent").toBool()) return false;
    if (auto* edit = qobject_cast<ExpressionSpinEdit*>(focus)) edit->normalizeNumber();
    event->accept();
    advanceOrConfirm();
    return true;
}

void BlockUiDialogPanel::keyPressEvent(QKeyEvent* event) {
    if (!handleEnter(event)) QFrame::keyPressEvent(event);
}

bool BlockUiDialogPanel::eventFilter(QObject* watched, QEvent* event) {
    // Line edits and buttons can accept Return before it bubbles up to the panel.
    if (event->type() == QEvent::KeyPress && watched != this && watched == QApplication::focusWidget()) {
        auto* widget = qobject_cast<QWidget*>(watched);
        if (widget && isAncestorOf(widget) && handleEnter(static_cast<QKeyEvent*>(event))) return true;
    }
    if (!changingVisibility_ && (event->type() == QEvent::ShowToParent || event->type() == QEvent::HideToParent)) {
        auto* widget = qobject_cast<QWidget*>(watched);
        if (widget && isAncestorOf(widget) && std::any_of(collectorOrder_.begin(), collectorOrder_.end(),
                [widget](const auto* col) { return col == widget || widget->isAncestorOf(col); })) {
            updateVisibleCollector();
            emitDualSlotState();
        }
    }
    return QFrame::eventFilter(watched,event);
}

void BlockUiDialogPanel::setThemeMode(ThemeMode mode) {
    mode_ = mode;
    const auto p = ds::palette(mode);
    QColor overlay = p.textOnAccent;
    overlay.setAlphaF(0.18f);
    QString style = QStringLiteral(R"(
        QLabel, QCheckBox { color: %8; }
        QFrame#NxBlockUiPanel, QWidget#NxScrollContent { background: %1; }
        QFrame#NxCommandModeStripHost { background: %1; border: none; border-bottom: 1px solid %7; }
        QFrame#NxDialogHeaderBar { background: %2; border: none; }
        QLabel#NxHeaderTitle { color: %3; font-size: 10pt; font-weight: 600; background: transparent; }
        QLabel#NxEditBadge { background: %4; color: %3; font-size: 8pt; padding: 2px 7px; border-radius: 9px; }
        QFrame#NxDialogHeaderBar QToolButton { background: transparent; border: none; padding: 0; border-radius: 3px; }
        QFrame#NxDialogHeaderBar QToolButton:hover { background: %4; }
        QToolButton#NxHeaderClose:hover { background: %5; }
        QFrame#NxBlockGroupCard { background: %6; border: 1px solid %7; border-radius: 6px; }
        QPushButton#NxBlockGroupToggle { text-align: left; color: %8; background: %1; border: none;
            border-bottom: 1px solid %7; padding: 3px 8px; font-size: 9pt; font-weight: 600; }
        QPushButton#NxBlockGroupToggle:hover { background: %9; }
        QLabel#NxInfoBox { background: %6; color: %8; border: 1px solid %7; border-radius: 3px; font-size: 9pt; }
        QFrame#NxDialogFooter { background: %1; border-top: 1px solid %7; }
        QFrame#NxDialogFooter QPushButton { padding: 0 4px; min-height: 0; }
    )").arg(p.panel.name(),(p.dark ? p.accentPressed : p.accent).name(),p.textOnAccent.name(),ds::css(overlay),
            p.error.name(),p.card.name(),p.borderSubtle.name(),p.textPrimary.name(),p.hover.name());
    style += QStringLiteral(R"(
        QToolButton#NxExpressionMenu { background: %1; color: %2; border: 1px solid %3;
            border-radius: 3px; padding: 0; font-size: 8pt; font-style: italic; font-weight: 600; }
        QToolButton#NxExpressionMenu::menu-indicator { image: none; }
        QLabel#NxUnitLabel, QLabel#NxTableFootnote { color: %4; font-size: 8pt; }
        QLabel#NxStatusBanner { color: %5; background: %6; border-bottom: 1px solid %5; }
        QLabel#NxStatusBanner[warning="true"] { color: %7; background: %8; border-bottom-color: %7; }
        QPushButton { color: %9; background: %10; border: 1px solid %3; border-radius: 3px; padding: 2px 6px; }
        QPushButton:hover { background: %11; border-color: %2; }
        QPushButton:pressed { background: %12; }
        QPushButton[primary="true"] { background: %13; color: %14; border-color: %13; font-weight: 600; }
        QPushButton[primary="true"]:hover { background: %15; }
        QPushButton[primary="true"]:pressed { background: %16; }
        QPushButton[chip="true"] { border-radius: 12px; padding: 0 6px; }
        QPushButton[chip="true"]:hover { background: %1; color: %2; }
        QLineEdit, QComboBox { color: %9; background: %17; border: 1px solid %3; border-radius: 3px; }
        QLineEdit:focus, QComboBox:focus { border: 1px solid %18; }
        QLineEdit[invalid="true"] { border-color: %5; background: %6; }
    )").arg(p.accentSubtle.name(),p.accentText.name(),p.borderSubtle.name(),p.textTertiary.name(),p.error.name(),
            p.errorBg.name(),p.warning.name(),p.warningBg.name(),p.textPrimary.name(),p.card.name(),p.hover.name(),
            p.pressed.name(),p.accent.name(),p.textOnAccent.name(),p.accentHover.name(),p.accentPressed.name(),
            p.input.name(),p.focusRing.name());
    QPalette colors = palette();
    colors.setColor(QPalette::Window, p.panel);
    colors.setColor(QPalette::Text, p.textPrimary);
    colors.setColor(QPalette::PlaceholderText, p.textTertiary);
    setPalette(colors);
    setStyleSheet(style);
    stepBanner_->setThemeMode(mode);
    refreshHeaderIcon();
    findChild<QToolButton*>(QStringLiteral("NxHeaderReset"))->setIcon(QIcon(headerGlyph(CadIconId::UiRotateCcw,this,p)));
    findChild<QToolButton*>(QStringLiteral("NxHeaderClose"))->setIcon(QIcon(headerGlyph(CadIconId::UiClose,this,p)));
    auto* fades = findChild<QWidget*>(QStringLiteral("NxScrollFades"));
    static_cast<ScrollFades*>(fades)->setThemeMode(mode);
    for (auto* button : findChildren<QPushButton*>(QStringLiteral("NxBlockGroupToggle")))
        button->setIcon(VectorIcons::icon(button->isChecked() ? CadIconId::UiChevronDown : CadIconId::UiChevronRight,p.dark));
    for (auto* col : collectorOrder_) { col->mode_ = mode; col->updateVisuals(); }
    for (const auto& [key,table] : tables_) table->setThemeMode(mode);
    for (auto* card : readoutCards_) card->setThemeMode(mode);
    for (auto* vc : constructors_) vc->setThemeMode(mode);
    if (auto* selector = qobject_cast<MeasureModeSelector*>(modeStrip_)) selector->setThemeMode(mode);
}

} // namespace ugnx::ui
