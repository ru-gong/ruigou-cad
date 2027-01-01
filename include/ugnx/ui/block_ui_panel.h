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
#include <QMap>
#include <QMouseEvent>
#include <QPair>
#include <QPushButton>
#include <QVBoxLayout>
#include <QWidget>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace ugnx::ui {

enum class SelectionFilterKind;
enum class SlotRole { Primary, Secondary, Construct, Auxiliary };
class MeasureReadoutCard;
class VectorConstructorWidget;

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
    void setAdaptiveDirection(bool enabled);
    [[nodiscard]] bool isAdaptiveDirection() const noexcept { return adaptiveDirection_; }
    [[nodiscard]] bool pendingSecondPoint() const noexcept {
        return adaptiveDirection_ && refs_.size() == 1 && refs_.front().isDirectionPoint();
    }
    void setSlotColorIndex(int index); // Orange, cyan, then dashed amber.
    [[nodiscard]] int slotColorIndex() const noexcept { return slotColorIndex_; }
    void setSelectedRefs(const std::vector<TopoRef>& refs);
    void addOrToggleRef(const TopoRef& ref);
    void clearRefs();
    [[nodiscard]] const std::vector<TopoRef>& selectedRefs() const noexcept { return refs_; }

signals:
    void activated(const QString& slotKey);
    void selectionModified();
    void pickRejected(const QString& reason);
    void singlePickSatisfied(const QString& slotKey);

protected:
    void mousePressEvent(QMouseEvent* event) override;

private:
    friend class BlockUiDialogPanel;
    void updateVisuals();
    struct VisualState {
        ThemeMode theme;
        bool active;
        int slotColor, ownerColor;
        bool filled;
        bool operator==(const VisualState&) const = default;
    };
    std::optional<VisualState> lastStyle_;
    SubshapeKind lastGlyphKind_{};
    qreal lastGlyphDpr_ = 0;
    ThemeMode mode_ = ThemeMode::HorizonLight;
    bool optional_ = false;
    QLabel* glyph_ = nullptr;
    QFrame* stripe_ = nullptr;
    QString slotKey_;
    QString promptLabel_;
    SubshapeKind expectedKind_;
    bool allowMultiple_ = true;
    bool adaptiveDirection_ = false;
    bool active_ = false;
    int slotColorIndex_ = 0;
    int ownerColorIndex_ = -1;
    SlotRole role_ = SlotRole::Auxiliary;
    SelectionFilterKind filter_{};
    QString cuePrefix_;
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
    ~BlockUiDialogPanel() override;

    void beginCommand(const QString& commandId, const QString& titleText, SafeTag editingFeatureTag = kNullTag);
    void clearPanel();

    [[nodiscard]] bool isCommandActive() const noexcept { return !activeCommandId_.isEmpty(); }
    [[nodiscard]] const QString& activeCommandId() const noexcept { return activeCommandId_; }
    [[nodiscard]] SafeTag editingFeatureTag() const noexcept { return editingFeatureTag_; }

    // Collapsible Accordion Group Builder
    QVBoxLayout* addBlockGroup(const QString& groupTitle);
    QVBoxLayout* addBlockGroup(const QString& groupTitle, const QString& groupKey);
    void beginBatchUpdate();
    void endBatchUpdate();
    void setGroupVisible(const QString& groupKey, bool visible);
    void setGroupExpanded(const QString& groupKey, bool expanded);
    void setGroupTitle(const QString& groupKey, const QString& title);
    [[nodiscard]] bool isGroupVisible(const QString& groupKey) const;
    void setFieldRowVisible(const QString& fieldKey, bool visible);

    // Block UI Controls (61 NX widget semantics distilled into composable industrial builders)
    SelectionCollectorWidget* addCollector(
        QVBoxLayout* group,
        const QString& key,
        const QString& label,
        SubshapeKind kind,
        bool allowMultiple = true);
    SelectionCollectorWidget* addCollector(QVBoxLayout* group, const QString& key, const QString& label,
                                           SubshapeKind kind, bool allowMultiple, SlotRole role, int slotColorIndex);
    void setCollectorPrompt(const QString& key, const QString& prompt);
    void setCollectorExpectedKind(const QString& key, SubshapeKind kind);
    void setCollectorAllowMultiple(const QString& key, bool multi);
    void setCollectorSlotColor(const QString& key, int slotColorIndex);
    void setCollectorRole(const QString& key, SlotRole role);
    void setCollectorSelectionFilter(const QString& key, SelectionFilterKind filter);
    void setCollectorOwnerStripe(const QString& key, int ownerColorIndex);
    [[nodiscard]] std::vector<TopoRef> refsByRole(SlotRole role) const;

    void setCommandModeStrip(QWidget* strip);
    MeasureReadoutCard* addReadoutCard(QVBoxLayout* group, const QString& key);
    [[nodiscard]] MeasureReadoutCard* readoutCard(const QString& key) const;
    VectorConstructorWidget* addVectorConstructor(QVBoxLayout* group, const QString& key,
                                                  const QString& title, int ownerColorIndex);
    [[nodiscard]] VectorConstructorWidget* vectorConstructor(const QString& key) const;

    void setReadyCue(const QString& instruction, const QString& nextHint);
    void setExtraReadyGate(std::function<std::optional<QString>()> gate);
    void setCuePrefixForCollector(const QString& key, const QString& prefix);
    enum class FooterButton { Ok, Apply, Cancel, Reset };
    void setFooterButton(FooterButton b, const QString& text, const QString& tooltip, bool visible = true);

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
    [[nodiscard]] bool hasInvalidExpressions(QString* firstInvalidKeyOut = nullptr) const;
    [[nodiscard]] bool hasUnfilledRequiredCollectors(QString* firstMissingSlotOut = nullptr) const;
    [[nodiscard]] int enumIndex(const QString& key) const;
    void setEnumIndex(const QString& key, int index);
    [[nodiscard]] bool boolValue(const QString& key) const;
    [[nodiscard]] std::vector<TopoRef> collectorRefs(const QString& key) const;
    [[nodiscard]] std::vector<TopoRef> slotRefsByIndex(int zeroBasedCollectorIndex) const;
    [[nodiscard]] SelectionCollectorWidget* activeCollector() const noexcept { return activeCollector_; }
    void activateCollector(const QString& key);
    void advanceToNextUnfilledCollector();
    [[nodiscard]] SelectionCollectorWidget* pendingDirection() const;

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
    void resetRequested();
    void collectorActivatedEx(const QString& key, SubshapeKind kind, SelectionFilterKind filter);
    void constructSlotsUpdated(const std::vector<TopoRef>& amberRefs);
    void directionSelectionChanged(const std::vector<TopoRef>& refs);
    void groupVisibilityChanged(const QString& groupKey, bool visible);
    void cancelRequested();
    void stepCueChanged(const StepCueState& cue);

private:
    friend class VectorConstructorWidget;
    bool isCollectorLogicallyVisible(const SelectionCollectorWidget* col) const;
    void selectCollector(SelectionCollectorWidget* target);
    void advanceFromVector(VectorConstructorWidget* completed);
    int batchUpdateDepth_ = 0;
    bool changingVisibility_ = false;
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
    QString readyInstruction_, readyHint_;
    std::function<std::optional<QString>()> extraReadyGate_;
    QFrame* modeStripHost_ = nullptr;
    QWidget* modeStrip_ = nullptr;
    struct Group { QFrame* card; QPushButton* toggle; };
    QMap<QString, Group> groups_;
    QMap<QString, QWidget*> fieldRows_;
    QMap<QString, MeasureReadoutCard*> readoutCards_;
    QMap<QString, VectorConstructorWidget*> constructors_;
    QList<VectorConstructorWidget*> constructorOrder_;
    QMap<FooterButton, QPushButton*> footerButtons_;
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
    QMap<QString, SelectionCollectorWidget*> collectors_;
    QStringList expressionOrder_;
    std::map<QString, ExpressionSpinEdit*> lineEdits_;
    std::map<QString, QComboBox*> combos_;
    std::map<QString, QCheckBox*> checks_;
    std::map<QString, QLabel*> infoBoxes_;
};

} // namespace ugnx::ui
