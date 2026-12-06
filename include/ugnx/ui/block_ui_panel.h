#pragma once

#include "ugnx/core/expression.h"
#include "ugnx/core/types.h"
#include "ugnx/kernel/brep_body.h"
#include "ugnx/ui/ui_widgets.h"
#include <QComboBox>
#include <QCheckBox>
#include <QFrame>
#include <QLabel>
#include <QLineEdit>
#include <QMouseEvent>
#include <QPair>
#include <QPushButton>
#include <QVBoxLayout>
#include <QWidget>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace ugnx::ui {

// NX Selection Intent Collector Pill (Orange active border + selected entity count badge)
class SelectionCollectorWidget : public QFrame {
    Q_OBJECT
public:
    explicit SelectionCollectorWidget(
        const QString& slotKey,
        const QString& promptLabel,
        SubshapeKind expectedKind,
        bool allowMultiple = true,
        QWidget* parent = nullptr);

    [[nodiscard]] const QString& slotKey() const noexcept { return slotKey_; }
    [[nodiscard]] SubshapeKind expectedKind() const noexcept { return expectedKind_; }
    [[nodiscard]] bool allowMultiple() const noexcept { return allowMultiple_; }
    [[nodiscard]] bool isActiveSlot() const noexcept { return active_; }

    void setActiveSlot(bool active);
    void setSlotColorIndex(int index); // 0 = NX Orange (#E87400), 1 = NX Cyan-Teal (#0284C7)
    [[nodiscard]] int slotColorIndex() const noexcept { return slotColorIndex_; }
    void setSelectedRefs(const std::vector<TopoRef>& refs);
    void addOrToggleRef(const TopoRef& ref);
    void clearRefs();
    [[nodiscard]] const std::vector<TopoRef>& selectedRefs() const noexcept { return refs_; }

signals:
    void activated(const QString& slotKey);
    void selectionModified();
    void singlePickSatisfied(const QString& slotKey);

protected:
    void mousePressEvent(QMouseEvent* event) override;

private:
    friend class BlockUiDialogPanel;
    void updateVisuals();
    ThemeMode mode_ = ThemeMode::HorizonLight;
    bool optional_ = false;
    QLabel* glyph_ = nullptr;
    QFrame* stripe_ = nullptr;
    QString slotKey_;
    QString promptLabel_;
    SubshapeKind expectedKind_;
    bool allowMultiple_ = true;
    bool active_ = false;
    int slotColorIndex_ = 0;
    std::vector<TopoRef> refs_;
    ElidedLabel* titleLbl_ = nullptr;
    QLabel* countBadge_ = nullptr;
    QPushButton* clearBtn_ = nullptr;
};

// Authentic Non-Modal Left-Docked NX Block UI Styler Feature Dialog
class BlockUiDialogPanel : public QFrame {
    Q_OBJECT
public:
    explicit BlockUiDialogPanel(QWidget* parent = nullptr);

    void beginCommand(const QString& commandId, const QString& titleText, SafeTag editingFeatureTag = kNullTag);
    void clearPanel();

    [[nodiscard]] bool isCommandActive() const noexcept { return !activeCommandId_.isEmpty(); }
    [[nodiscard]] const QString& activeCommandId() const noexcept { return activeCommandId_; }
    [[nodiscard]] SafeTag editingFeatureTag() const noexcept { return editingFeatureTag_; }

    // Collapsible Accordion Group Builder
    QVBoxLayout* addBlockGroup(const QString& groupTitle);

    // Block UI Controls (61 NX widget semantics distilled into composable industrial builders)
    SelectionCollectorWidget* addCollector(
        QVBoxLayout* group,
        const QString& key,
        const QString& label,
        SubshapeKind kind,
        bool allowMultiple = true);

    QLineEdit* addExpressionField(
        QVBoxLayout* group,
        const QString& key,
        const QString& label,
        const QString& defaultFormula,
        const QString& unitSuffix = "mm");

    QComboBox* addEnumCombo(
        QVBoxLayout* group,
        const QString& key,
        const QString& label,
        const QStringList& items,
        int defaultIndex = 0);

    QCheckBox* addToggle(
        QVBoxLayout* group,
        const QString& key,
        const QString& label,
        bool defaultChecked = false);

    QLabel* addReadOnlyInfoBox(
        QVBoxLayout* group,
        const QString& key,
        const QString& initialHtmlOrText);
    void setInfoBoxHtml(const QString& key, const QString& html);

    QPushButton* addActionButton(
        QVBoxLayout* group,
        const QString& label,
        std::function<void()> onClick);

    // Parameter value accessors
    [[nodiscard]] QString textValue(const QString& key) const;
    void setTextValue(const QString& key, const QString& val);
    [[nodiscard]] double evalDouble(const QString& key, const ExpressionTable& exprs, double fallback = 0.0) const;
    [[nodiscard]] int enumIndex(const QString& key) const;
    void setEnumIndex(const QString& key, int index);
    [[nodiscard]] bool boolValue(const QString& key) const;
    [[nodiscard]] std::vector<TopoRef> collectorRefs(const QString& key) const;
    [[nodiscard]] std::vector<TopoRef> slotRefsByIndex(int zeroBasedCollectorIndex) const;
    [[nodiscard]] SelectionCollectorWidget* activeCollector() const noexcept { return activeCollector_; }
    void activateCollector(const QString& key);
    void advanceToNextUnfilledCollector();

    void setStatusBanner(const QString& message, bool isError = false);

    // ---- V4.1 UX contract (implemented by WP1) ----
    void setExpressionContext(const ExpressionTable* exprs);
    QLineEdit* addTextField(QVBoxLayout* group, const QString& key, const QString& label,
                            const QString& defaultText, const QString& placeholder = {});
    DataTableBox* addDataTable(QVBoxLayout* group, const QString& key, const QStringList& headers,
                               const QList<QStringList>& rows, const QList<Qt::Alignment>& alignments = {},
                               const QString& footnote = {});
    void setDataTableRows(const QString& key, const QList<QStringList>& rows);
    QList<QPushButton*> addActionChips(QVBoxLayout* group,
                                       const QList<QPair<QString, std::function<void()>>>& chips,
                                       int columns = 2);
    void setCollectorOptional(const QString& key, bool optional);
    [[nodiscard]] StepCueState currentStepCue() const;
    bool advanceOrConfirm();               // MB2/Enter semantics: true = advanced to next slot, false = emitted okRequested
    void setThemeMode(ThemeMode mode);

signals:
    void parametersChanged(); // Fires live for SIMPL 3D translucent preview + 3D Manipulator sync!
    void collectorSlotsUpdated(const std::vector<TopoRef>& slot1OrangeRefs, const std::vector<TopoRef>& slot2CyanRefs);
    void okRequested();
    void applyRequested();
    void cancelRequested();
    void stepCueChanged(const StepCueState& cue);

private:
    void keyPressEvent(QKeyEvent* event) override;
    bool eventFilter(QObject* watched, QEvent* event) override;
    bool handleEnter(QKeyEvent* event);
    void refreshCue();
    void refreshHeaderIcon();
    void updateVisibleCollector();
    QLineEdit* addField(QVBoxLayout* group, const QString& key, const QString& label,
                        const QString& initial, const QString& unit, bool textOnly);
    ThemeMode mode_ = ThemeMode::HorizonLight;
    const ExpressionTable* exprs_ = nullptr;
    QString hint_;
    StepCueBanner* stepBanner_ = nullptr;
    QLabel* headerIcon_ = nullptr;
    QLabel* editBadge_ = nullptr;
    std::map<QString, DataTableBox*> tables_;
    void emitDualSlotState();
    QString activeCommandId_;
    SafeTag editingFeatureTag_ = kNullTag;
    ElidedLabel* headerTitle_ = nullptr;
    QLabel* statusBanner_ = nullptr;
    QVBoxLayout* groupsContainerLayout_ = nullptr;
    SelectionCollectorWidget* activeCollector_ = nullptr;

    std::vector<SelectionCollectorWidget*> collectorOrder_;
    std::map<QString, SelectionCollectorWidget*> collectors_;
    std::map<QString, QLineEdit*> lineEdits_;
    std::map<QString, QComboBox*> combos_;
    std::map<QString, QCheckBox*> checks_;
    std::map<QString, QLabel*> infoBoxes_;
};

} // namespace ugnx::ui
