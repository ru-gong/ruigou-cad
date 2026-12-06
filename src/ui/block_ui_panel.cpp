#include "ugnx/ui/block_ui_panel.h"

#include <QHBoxLayout>
#include <QMouseEvent>
#include <QPalette>
#include <QScrollArea>
#include <QSignalBlocker>
#include <QToolButton>
#include <QVariant>

#include <algorithm>
#include <utility>

namespace ugnx::ui {

namespace {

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

QString subshapeGlyph(SubshapeKind kind) {
    switch (kind) {
    case SubshapeKind::Solid:
    case SubshapeKind::Shell:
        return QStringLiteral("⬡ ");
    case SubshapeKind::Face:
        return QStringLiteral("▣ ");
    case SubshapeKind::Edge:
        return QStringLiteral("╱ ");
    case SubshapeKind::Vertex:
        return QStringLiteral("• ");
    }
    return QStringLiteral("▣ ");
}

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
    setMinimumHeight(36);

    auto* row = new QHBoxLayout(this);
    row->setContentsMargins(10, 5, 8, 5);
    row->setSpacing(6);

    titleLbl_ = new QLabel(this);
    titleLbl_->setWordWrap(true);
    titleLbl_->setAttribute(Qt::WA_TransparentForMouseEvents, true);
    row->addWidget(titleLbl_, 1);

    countBadge_ = new QLabel(this);
    countBadge_->setAlignment(Qt::AlignCenter);
    countBadge_->setAttribute(Qt::WA_TransparentForMouseEvents, true);
    row->addWidget(countBadge_);

    clearBtn_ = new QPushButton(QStringLiteral("×"), this);
    clearBtn_->setFixedSize(20, 20);
    clearBtn_->setToolTip(QStringLiteral("清空此选择器已选图元"));
    clearBtn_->setCursor(Qt::ArrowCursor);
    clearBtn_->setStyleSheet(QStringLiteral(
        "QPushButton { border: none; border-radius: 10px; padding: 0px; min-height: 18px; "
        "font-weight: bold; font-size: 10pt; background: transparent; color: #64748B; }"
        "QPushButton:hover { background: rgba(220, 38, 38, 0.16); color: #DC2626; }"));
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

void SelectionCollectorWidget::setSelectedRefs(const std::vector<TopoRef>& refs) {
    std::vector<TopoRef> next = refs;
    if (!allowMultiple_ && next.size() > 1) {
        next = {next.back()};
    }

    bool same = (next.size() == refs_.size());
    if (same) {
        for (std::size_t i = 0; i < next.size(); ++i) {
            if (!sameTopoRef(next[i], refs_[i])) {
                same = false;
                break;
            }
            if (next[i].hasExactPickPoint != refs_[i].hasExactPickPoint ||
                (next[i].hasExactPickPoint &&
                 (next[i].exactPickPoint - refs_[i].exactPickPoint).lengthSq() > 1e-6)) {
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
    const bool dark = palette().window().color().lightness() < 120;
    const std::size_t count = refs_.size();
    const bool isPrimaryOrangeSlot = (slotColorIndex_ == 0);

    const QString accentColor = isPrimaryOrangeSlot
        ? QStringLiteral("#E87400")
        : QStringLiteral("#0284C7");

    titleLbl_->setText(subshapeGlyph(expectedKind_) + promptLabel_);
    countBadge_->setText(QStringLiteral("已选 (%1)").arg(count));
    clearBtn_->setVisible(count > 0);

    if (active_) {
        const QString bg = isPrimaryOrangeSlot
            ? (dark ? QStringLiteral("#3B2816") : QStringLiteral("#FFF4E8"))
            : (dark ? QStringLiteral("#132E3E") : QStringLiteral("#E0F2FE"));
        const QString fg = isPrimaryOrangeSlot
            ? (dark ? QStringLiteral("#FFEAD5") : QStringLiteral("#7C2D12"))
            : (dark ? QStringLiteral("#E0F2FE") : QStringLiteral("#0C4A6E"));

        setStyleSheet(QStringLiteral(
            "QFrame#NxSelectionCollector { background-color: %1; border: 2px solid %2; border-radius: 16px; }")
            .arg(bg, accentColor));
        titleLbl_->setStyleSheet(QStringLiteral(
            "QLabel { color: %1; font-weight: 600; background: transparent; border: none; }").arg(fg));
        countBadge_->setStyleSheet(QStringLiteral(
            "QLabel { background-color: %1; color: #FFFFFF; font-weight: 700; font-size: 8.5pt; "
            "border-radius: 9px; padding: 2px 8px; border: none; }").arg(accentColor));
    } else {
        const QString bg = dark ? QStringLiteral("#1F262E") : QStringLiteral("#F8FAFC");
        const QString bd = count > 0
            ? accentColor
            : (dark ? QStringLiteral("#3F4C5C") : QStringLiteral("#CBD5E1"));
        const QString fg = dark ? QStringLiteral("#DCE6F2") : QStringLiteral("#1E293B");
        const QString badgeBg = count > 0
            ? accentColor
            : (dark ? QStringLiteral("#334155") : QStringLiteral("#E2E8F0"));
        const QString badgeFg = count > 0
            ? QStringLiteral("#FFFFFF")
            : (dark ? QStringLiteral("#94A3B8") : QStringLiteral("#475569"));

        setStyleSheet(QStringLiteral(
            "QFrame#NxSelectionCollector { background-color: %1; border: 1px solid %2; border-radius: 16px; }")
            .arg(bg, bd));
        titleLbl_->setStyleSheet(QStringLiteral(
            "QLabel { color: %1; font-weight: 500; background: transparent; border: none; }").arg(fg));
        countBadge_->setStyleSheet(QStringLiteral(
            "QLabel { background-color: %1; color: %2; font-weight: 600; font-size: 8.5pt; "
            "border-radius: 9px; padding: 2px 8px; border: none; }").arg(badgeBg, badgeFg));
    }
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

    // 1. Siemens NX Petrol-Blue Top Command Header Bar (#006487)
    auto* headerBar = new QFrame(this);
    headerBar->setObjectName(QStringLiteral("NxDialogHeaderBar"));
    headerBar->setStyleSheet(QStringLiteral(
        "QFrame#NxDialogHeaderBar { background-color: #006487; border-bottom: 1px solid #004B66; }"));
    auto* headerLayout = new QHBoxLayout(headerBar);
    headerLayout->setContentsMargins(12, 7, 8, 7);
    headerLayout->setSpacing(6);

    auto* nxBadge = new QLabel(QStringLiteral("◆"), headerBar);
    nxBadge->setStyleSheet(QStringLiteral("color: #FFB04A; font-size: 10pt; background: transparent;"));
    headerLayout->addWidget(nxBadge);

    headerTitle_ = new QLabel(QStringLiteral("NX 特征操作对话框"), headerBar);
    headerTitle_->setStyleSheet(QStringLiteral(
        "color: #FFFFFF; font-weight: 700; font-size: 9.5pt; background: transparent;"));
    headerLayout->addWidget(headerTitle_, 1);

    auto* resetHeaderBtn = new QPushButton(QStringLiteral("↻"), headerBar);
    resetHeaderBtn->setFixedSize(24, 24);
    resetHeaderBtn->setToolTip(QStringLiteral("重置参数到默认值 (Reset)"));
    resetHeaderBtn->setStyleSheet(QStringLiteral(
        "QPushButton { background: transparent; color: #D8EEF7; border: none; border-radius: 3px; "
        "font-size: 11pt; font-weight: bold; padding: 0px; min-height: 20px; }"
        "QPushButton:hover { background: rgba(255,255,255,0.18); color: #FFFFFF; }"));
    headerLayout->addWidget(resetHeaderBtn);

    auto* closeBtn = new QPushButton(QStringLiteral("×"), headerBar);
    closeBtn->setFixedSize(24, 24);
    closeBtn->setToolTip(QStringLiteral("关闭特征对话框 (Esc)"));
    closeBtn->setStyleSheet(QStringLiteral(
        "QPushButton { background: transparent; color: #FFFFFF; border: none; border-radius: 3px; "
        "font-size: 12pt; font-weight: bold; padding: 0px; min-height: 20px; }"
        "QPushButton:hover { background: #DC2626; color: #FFFFFF; }"));
    connect(closeBtn, &QPushButton::clicked, this, &BlockUiDialogPanel::cancelRequested);
    headerLayout->addWidget(closeBtn);

    rootLayout->addWidget(headerBar);

    // 2. Validation / Prompt Banner
    statusBanner_ = new QLabel(this);
    statusBanner_->setWordWrap(true);
    statusBanner_->setContentsMargins(10, 5, 10, 5);
    statusBanner_->hide();
    rootLayout->addWidget(statusBanner_);

    // 3. Scrollable Collapsible Accordion Groups Area
    auto* scrollArea = new QScrollArea(this);
    scrollArea->setWidgetResizable(true);
    scrollArea->setFrameShape(QFrame::NoFrame);
    scrollArea->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);

    auto* scrollContent = new QWidget(scrollArea);
    auto* scrollOuterLayout = new QVBoxLayout(scrollContent);
    scrollOuterLayout->setContentsMargins(8, 8, 8, 8);
    scrollOuterLayout->setSpacing(8);

    groupsContainerLayout_ = new QVBoxLayout();
    groupsContainerLayout_->setContentsMargins(0, 0, 0, 0);
    groupsContainerLayout_->setSpacing(8);
    scrollOuterLayout->addLayout(groupsContainerLayout_);
    scrollOuterLayout->addStretch(1);

    scrollArea->setWidget(scrollContent);
    rootLayout->addWidget(scrollArea, 1);

    // 4. Bottom NX Dialog Action Footer (确定 OK / 应用 Apply / 取消 Cancel / 重置 Reset)
    auto* footerFrame = new QFrame(this);
    footerFrame->setObjectName(QStringLiteral("NxDialogFooter"));
    footerFrame->setStyleSheet(QStringLiteral(
        "QFrame#NxDialogFooter { border-top: 1px solid rgba(148, 163, 184, 0.45); }"));
    auto* footerLayout = new QHBoxLayout(footerFrame);
    footerLayout->setContentsMargins(8, 8, 8, 8);
    footerLayout->setSpacing(6);

    auto* okBtn = new QPushButton(QStringLiteral("确定 (OK)"), footerFrame);
    okBtn->setCursor(Qt::PointingHandCursor);
    okBtn->setStyleSheet(QStringLiteral(
        "QPushButton { background-color: #006487; color: #FFFFFF; font-weight: 700; "
        "border: 1px solid #004E6B; border-radius: 3px; padding: 5px 10px; }"
        "QPushButton:hover { background-color: #007EA8; }"
        "QPushButton:pressed { background-color: #004E6B; }"));
    connect(okBtn, &QPushButton::clicked, this, &BlockUiDialogPanel::okRequested);

    auto* applyBtn = new QPushButton(QStringLiteral("应用"), footerFrame);
    applyBtn->setToolTip(QStringLiteral("提交特征并保持对话框开启以继续创建 (Apply)"));
    connect(applyBtn, &QPushButton::clicked, this, &BlockUiDialogPanel::applyRequested);

    auto* cancelBtn = new QPushButton(QStringLiteral("取消"), footerFrame);
    connect(cancelBtn, &QPushButton::clicked, this, &BlockUiDialogPanel::cancelRequested);

    auto* resetBtn = new QPushButton(QStringLiteral("重置"), footerFrame);

    footerLayout->addWidget(okBtn, 2);
    footerLayout->addWidget(applyBtn, 1);
    footerLayout->addWidget(cancelBtn, 1);
    footerLayout->addWidget(resetBtn, 1);
    rootLayout->addWidget(footerFrame);

    auto performReset = [this]() {
        for (auto* col : collectorOrder_) {
            if (!col) continue;
            QSignalBlocker blk(col);
            col->clearRefs();
        }
        for (auto& [k, ed] : lineEdits_) {
            if (!ed) continue;
            QSignalBlocker blk(ed);
            ed->setText(ed->property("ugnx_default").toString());
        }
        for (auto& [k, cb] : combos_) {
            if (!cb) continue;
            QSignalBlocker blk(cb);
            cb->setCurrentIndex(cb->property("ugnx_default").toInt());
        }
        for (auto& [k, ck] : checks_) {
            if (!ck) continue;
            QSignalBlocker blk(ck);
            ck->setChecked(ck->property("ugnx_default").toBool());
        }
        if (!collectorOrder_.empty() && collectorOrder_.front()) {
            activateCollector(collectorOrder_.front()->slotKey());
        }
        emitDualSlotState();
        emit parametersChanged();
    };
    connect(resetBtn, &QPushButton::clicked, this, performReset);
    connect(resetHeaderBtn, &QPushButton::clicked, this, performReset);
}

void BlockUiDialogPanel::beginCommand(
    const QString& commandId,
    const QString& titleText,
    SafeTag editingFeatureTag) {
    clearPanel();
    activeCommandId_ = commandId;
    editingFeatureTag_ = editingFeatureTag;

    if (editingFeatureTag != kNullTag) {
        headerTitle_->setText(QStringLiteral("%1  [编辑特征 #%2]").arg(titleText).arg(editingFeatureTag));
    } else {
        headerTitle_->setText(titleText);
    }

    setStatusBanner(QStringLiteral("实时预览已就绪：选择几何对象或输入公式即可更新三维预览"), false);
    show();
}

void BlockUiDialogPanel::clearPanel() {
    activeCommandId_.clear();
    editingFeatureTag_ = kNullTag;
    activeCollector_ = nullptr;

    collectorOrder_.clear();
    collectors_.clear();
    lineEdits_.clear();
    combos_.clear();
    checks_.clear();
    infoBoxes_.clear();

    if (groupsContainerLayout_) {
        while (QLayoutItem* item = groupsContainerLayout_->takeAt(0)) {
            if (QWidget* w = item->widget()) {
                delete w;
            }
            delete item;
        }
    }

    if (headerTitle_) {
        headerTitle_->setText(QStringLiteral("NX 特征操作对话框"));
    }
    if (statusBanner_) {
        statusBanner_->clear();
        statusBanner_->hide();
    }

    emitDualSlotState();
}

QVBoxLayout* BlockUiDialogPanel::addBlockGroup(const QString& groupTitle) {
    const bool dark = palette().window().color().lightness() < 120;
    const QString cardBg = dark ? QStringLiteral("#2A323C") : QStringLiteral("#FFFFFF");
    const QString cardBd = dark ? QStringLiteral("#3B4756") : QStringLiteral("#CFD8E3");
    const QString hdrBg  = dark ? QStringLiteral("#222932") : QStringLiteral("#F1F5F9");
    const QString hdrFg  = dark ? QStringLiteral("#E2E8F0") : QStringLiteral("#1E293B");

    auto* card = new QFrame(this);
    card->setObjectName(QStringLiteral("NxBlockGroupCard"));
    card->setStyleSheet(QStringLiteral(
        "QFrame#NxBlockGroupCard { background-color: %1; border: 1px solid %2; border-radius: 4px; }")
        .arg(cardBg, cardBd));

    auto* cardLayout = new QVBoxLayout(card);
    cardLayout->setContentsMargins(0, 0, 0, 0);
    cardLayout->setSpacing(0);

    auto* toggleBtn = new QPushButton(QStringLiteral("▾  ") + groupTitle, card);
    toggleBtn->setCheckable(true);
    toggleBtn->setChecked(true);
    toggleBtn->setCursor(Qt::PointingHandCursor);
    toggleBtn->setStyleSheet(QStringLiteral(
        "QPushButton { text-align: left; font-weight: 700; font-size: 9pt; color: %1; "
        "background-color: %2; border: none; border-bottom: 1px solid %3; "
        "border-top-left-radius: 3px; border-top-right-radius: 3px; padding: 6px 10px; }"
        "QPushButton:hover { color: #006487; }")
        .arg(hdrFg, hdrBg, cardBd));
    cardLayout->addWidget(toggleBtn);

    auto* contentWidget = new QWidget(card);
    auto* contentLayout = new QVBoxLayout(contentWidget);
    contentLayout->setContentsMargins(10, 8, 10, 10);
    contentLayout->setSpacing(7);
    cardLayout->addWidget(contentWidget);

    connect(toggleBtn, &QPushButton::toggled, card, [toggleBtn, contentWidget, groupTitle](bool expanded) {
        contentWidget->setVisible(expanded);
        toggleBtn->setText((expanded ? QStringLiteral("▾  ") : QStringLiteral("▸  ")) + groupTitle);
    });

    groupsContainerLayout_->addWidget(card);
    return contentLayout;
}

SelectionCollectorWidget* BlockUiDialogPanel::addCollector(
    QVBoxLayout* group,
    const QString& key,
    const QString& label,
    SubshapeKind kind,
    bool allowMultiple) {
    auto* col = new SelectionCollectorWidget(key, label, kind, allowMultiple, this);
    col->setSlotColorIndex(static_cast<int>(collectorOrder_.size()));

    if (group) {
        group->addWidget(col);
    } else {
        groupsContainerLayout_->addWidget(col);
    }

    collectorOrder_.push_back(col);
    collectors_[key] = col;

    connect(col, &SelectionCollectorWidget::activated, this, &BlockUiDialogPanel::activateCollector);
    connect(col, &SelectionCollectorWidget::singlePickSatisfied, this, [this](const QString&) {
        advanceToNextUnfilledCollector();
    });
    connect(col, &SelectionCollectorWidget::selectionModified, this, [this]() {
        emitDualSlotState();
        emit parametersChanged();
    });

    if (activeCollector_ == nullptr) {
        activateCollector(key);
    }
    return col;
}

QLineEdit* BlockUiDialogPanel::addExpressionField(
    QVBoxLayout* group,
    const QString& key,
    const QString& label,
    const QString& defaultFormula,
    const QString& unitSuffix) {
    auto* rowWidget = new QWidget(this);
    auto* row = new QHBoxLayout(rowWidget);
    row->setContentsMargins(0, 1, 0, 1);
    row->setSpacing(5);

    auto* lbl = new QLabel(label, rowWidget);
    lbl->setMinimumWidth(84);
    row->addWidget(lbl);

    auto* fxBadge = new QLabel(QStringLiteral("fx"), rowWidget);
    fxBadge->setAlignment(Qt::AlignCenter);
    fxBadge->setFixedSize(20, 18);
    fxBadge->setToolTip(QStringLiteral("支持输入数值或关联表达式变量公式 (如 length / 2 + 5)"));
    fxBadge->setStyleSheet(QStringLiteral(
        "QLabel { background-color: #E0F2FE; color: #006487; border: 1px solid #7DD3FC; "
        "border-radius: 3px; font-family: Georgia, serif; font-style: italic; font-weight: bold; font-size: 8pt; }"));
    row->addWidget(fxBadge);

    auto* edit = new QLineEdit(defaultFormula, rowWidget);
    edit->setProperty("ugnx_default", defaultFormula);
    edit->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    row->addWidget(edit, 1);

    if (!unitSuffix.isEmpty()) {
        auto* unitLbl = new QLabel(unitSuffix, rowWidget);
        unitLbl->setMinimumWidth(26);
        unitLbl->setStyleSheet(QStringLiteral("color: #64748B; font-size: 8.5pt;"));
        row->addWidget(unitLbl);
    }

    if (group) {
        group->addWidget(rowWidget);
    } else {
        groupsContainerLayout_->addWidget(rowWidget);
    }

    lineEdits_[key] = edit;
    connect(edit, &QLineEdit::textChanged, this, [this](const QString&) {
        emit parametersChanged();
    });
    return edit;
}

QComboBox* BlockUiDialogPanel::addEnumCombo(
    QVBoxLayout* group,
    const QString& key,
    const QString& label,
    const QStringList& items,
    int defaultIndex) {
    auto* rowWidget = new QWidget(this);
    auto* row = new QHBoxLayout(rowWidget);
    row->setContentsMargins(0, 1, 0, 1);
    row->setSpacing(6);

    auto* lbl = new QLabel(label, rowWidget);
    lbl->setMinimumWidth(84);
    row->addWidget(lbl);

    auto* combo = new QComboBox(rowWidget);
    combo->addItems(items);
    const int safeIdx = items.isEmpty() ? 0 : std::clamp(defaultIndex, 0, static_cast<int>(items.size()) - 1);
    combo->setCurrentIndex(safeIdx);
    combo->setProperty("ugnx_default", safeIdx);
    row->addWidget(combo, 1);

    if (group) {
        group->addWidget(rowWidget);
    } else {
        groupsContainerLayout_->addWidget(rowWidget);
    }

    combos_[key] = combo;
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
    chk->setChecked(defaultChecked);
    chk->setProperty("ugnx_default", defaultChecked);

    if (group) {
        group->addWidget(chk);
    } else {
        groupsContainerLayout_->addWidget(chk);
    }

    checks_[key] = chk;
    connect(chk, &QCheckBox::toggled, this, [this](bool) {
        emit parametersChanged();
    });
    return chk;
}

QLabel* BlockUiDialogPanel::addReadOnlyInfoBox(
    QVBoxLayout* group,
    const QString& key,
    const QString& initialHtmlOrText) {
    const bool dark = palette().window().color().lightness() < 120;
    const QString boxBg = dark ? QStringLiteral("#1E252D") : QStringLiteral("#F8FAFC");
    const QString boxBd = dark ? QStringLiteral("#3B4756") : QStringLiteral("#CBD5E1");
    const QString boxFg = dark ? QStringLiteral("#E2E8F0") : QStringLiteral("#1E293B");

    auto* lbl = new QLabel(initialHtmlOrText, this);
    lbl->setWordWrap(true);
    lbl->setTextFormat(Qt::RichText);
    lbl->setTextInteractionFlags(Qt::TextSelectableByMouse);
    lbl->setContentsMargins(8, 6, 8, 6);
    lbl->setStyleSheet(QStringLiteral(
        "QLabel { background-color: %1; color: %2; border: 1px solid %3; border-radius: 4px; font-size: 8.8pt; }")
        .arg(boxBg, boxFg, boxBd));

    if (group) {
        group->addWidget(lbl);
    } else {
        groupsContainerLayout_->addWidget(lbl);
    }

    infoBoxes_[key] = lbl;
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
    btn->setStyleSheet(QStringLiteral(
        "QPushButton { background-color: #F1F5F9; color: #0F172A; border: 1px solid #94A3B8; "
        "border-radius: 3px; padding: 4px 10px; font-weight: 600; font-size: 8.8pt; }"
        "QPushButton:hover { background-color: #E0F2FE; border-color: #0284C7; color: #006487; }"
        "QPushButton:pressed { background-color: #BAE6FD; }"));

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
    auto it = collectors_.find(key);
    return (it != collectors_.end() && it->second) ? it->second->selectedRefs() : std::vector<TopoRef>{};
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
    activeCollector_ = nullptr;
    for (auto* col : collectorOrder_) {
        if (!col) continue;
        const bool match = (col->slotKey() == key);
        col->setActiveSlot(match);
        if (match) {
            activeCollector_ = col;
        }
    }
}

void BlockUiDialogPanel::advanceToNextUnfilledCollector() {
    if (collectorOrder_.size() < 2) {
        return;
    }

    int curIdx = -1;
    for (int i = 0; i < static_cast<int>(collectorOrder_.size()); ++i) {
        if (collectorOrder_[static_cast<std::size_t>(i)] == activeCollector_) {
            curIdx = i;
            break;
        }
    }

    const int n = static_cast<int>(collectorOrder_.size());
    const int start = (curIdx >= 0) ? (curIdx + 1) : 0;

    // 1. Prefer the next collector that is currently empty (wrapping once)
    for (int offset = 0; offset < n; ++offset) {
        const int idx = (start + offset) % n;
        if (idx == curIdx) {
            continue;
        }
        auto* candidate = collectorOrder_[static_cast<std::size_t>(idx)];
        if (candidate && candidate->selectedRefs().empty()) {
            activateCollector(candidate->slotKey());
            return;
        }
    }

    // 2. If all slots already have entities and user re-picked an earlier slot, step forward without wrapping
    if (curIdx >= 0 && curIdx + 1 < n) {
        auto* nextSlot = collectorOrder_[static_cast<std::size_t>(curIdx + 1)];
        if (nextSlot && !nextSlot->allowMultiple()) {
            activateCollector(nextSlot->slotKey());
        }
    }
}

void BlockUiDialogPanel::emitDualSlotState() {
    emit collectorSlotsUpdated(slotRefsByIndex(0), slotRefsByIndex(1));
}

void BlockUiDialogPanel::setStatusBanner(const QString& message, bool isError) {
    if (!statusBanner_) {
        return;
    }
    if (message.trimmed().isEmpty()) {
        statusBanner_->clear();
        statusBanner_->hide();
        return;
    }

    if (isError) {
        statusBanner_->setStyleSheet(QStringLiteral(
            "QLabel { background-color: #FEF2F2; color: #B91C1C; "
            "border-bottom: 1px solid #FCA5A5; font-size: 8.5pt; font-weight: 600; }"));
        statusBanner_->setText(QStringLiteral("⚠ ") + message);
    } else {
        statusBanner_->setStyleSheet(QStringLiteral(
            "QLabel { background-color: #EFF6FA; color: #005878; "
            "border-bottom: 1px solid #BAE6FD; font-size: 8.5pt; }"));
        statusBanner_->setText(QStringLiteral("ℹ ") + message);
    }
    statusBanner_->show();
}

} // namespace ugnx::ui
