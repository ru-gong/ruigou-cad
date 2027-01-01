#pragma once

#include "ugnx/core/workspace_archive.h"
#include "ugnx/drafting/drawing_sheet.h"
#include "ugnx/feature/part_document.h"
#include "ugnx/ui/block_ui_panel.h"
#include "ugnx/ui/command_registry.h"
#include "ugnx/ui/drafting_canvas.h"
#include "ugnx/ui/horizon_theme.h"
#include "ugnx/ui/viewport_3d.h"
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QMainWindow>
#include <QMenuBar>
#include <QTabBar>
#include <QSlider>
#include <QStackedWidget>
#include <QTabWidget>
#include <QTableWidget>
#include <QTreeWidget>
#include <QThreadPool>
#include <map>
#include <memory>
#include <set>

class QScrollArea;
class QProgressBar;
class QDragEnterEvent;
class QDropEvent;

namespace ugnx { struct CreoFolderScanResult; }

namespace ugnx::ui {

class MeasureController;
struct CadImportJob;
class RibbonBar;
class CommandFinderPopup;
class ShortcutCheatSheet;

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr, std::string recentRegistryPath = {});
    ~MainWindow() override;

    // Document & Demo Accessors (also used by automated end-to-end visual & functional test suites!)
    [[nodiscard]] PartDocument& partDoc() noexcept { return *partDoc_; }
    [[nodiscard]] AssemblyDocument& assyDoc() noexcept { return *assyDoc_; }
    [[nodiscard]] bool isInContextWorkPart() const noexcept { return parentPartDoc_ != nullptr; }
    [[nodiscard]] SafeTag resolveEditableLeafComponent(SafeTag tagOrSubAssy) const;
    [[nodiscard]] DrawingSheet& activeSheet() noexcept;
    [[nodiscard]] Viewport3D* viewport3D() const noexcept { return viewport3D_; }
    [[nodiscard]] DraftingCanvas* draftingCanvas() const noexcept { return draftingCanvas_; }
    [[nodiscard]] BlockUiDialogPanel* blockUiPanel() const noexcept { return blockUiPanel_; }

    [[nodiscard]] static bool canOpenDocumentPath(const QString& path);
    void openDocumentPath(const QString& path, bool importIntoPart = false);
    void openDocumentPathAsync(const QString& path, bool importIntoPart = false);
    void cancelPendingImport();
    bool waitForPendingImport(int timeoutMs = 60000);
    [[nodiscard]] bool isImportInProgress() const noexcept;
    [[nodiscard]] MeasureController* measureController() const noexcept { return measureController_.get(); }
    void setThemeMode(ThemeMode mode);

    int documentTabCount() const noexcept;
    int activeDocumentTabIndex() const noexcept { return activeDocTabIndex_; }
    void activateDocumentTab(int tabIndex);
    int createNewPartTab(const std::string& partName = "");
    int createNewAssemblyTab(const std::string& assyName = "");
    int createNewDrawingTab(const std::string& sheetName = "");
    void closeDocumentTab(int tabIndex);
    bool saveWorkspaceToFile(const std::string& filePath, std::string* errorOut = nullptr);
    bool loadWorkspaceFromFile(const std::string& filePath, std::string* errorOut = nullptr);
    [[nodiscard]] QMenuBar* classicMenuBar() const noexcept;

    void switchWorkbench(AppWorkbench wb);
    [[nodiscard]] AppWorkbench currentWorkbench() const noexcept { return currentWorkbench_; }

    void executeCommand(const QString& commandId);
    [[nodiscard]] bool executeCommandHandled(const QString& commandId);
    void setInteractivePromptsSuppressed(bool suppress) noexcept { suppressPromptsForTests_ = suppress; }
    [[nodiscard]] bool interactivePromptsSuppressed() const noexcept { return suppressPromptsForTests_; }
    void refreshAllNavigatorsAndViewport(bool fitCamera = false);

    // Rich Showcase Builders for instant verification & user exploration
    void buildParametricGearboxHousingShowcase();
    void buildSheetMetalEnclosureShowcase();
    void buildAssemblyWithStandardFastenersShowcase();
    void buildNationalStandardDrawingShowcase();

private slots:
    void onPartTreeItemDoubleClicked(QTreeWidgetItem* item, int column);
    void onPartTreeContextMenu(const QPoint& pos);
    void onRollbackSliderChanged(int value);
    void onBlockUiPreviewChanged();
    void onBlockUiCommit(bool keepDialogOpen);
    void onBlockUiCancel();
    void onCommandFinderReturnPressed();

private:
    friend class MeasureController;
    std::shared_ptr<CadImportJob> createImportJob(const QString& path, bool importIntoPart);
    void removeImportPlaceholder();
    void syncImportCommandAvailability();
    void finishImport(const std::shared_ptr<CadImportJob>& job, bool showProgress);
    void requestExactMass(const BrepBody& body, SafeTag tag, const EngineeringMaterial& material);
    void updateMassRows(const MassProperties& mp, bool approximate);
    void updateBodyMassTooltip(QTreeWidgetItem* item);
    void syncPinnedRevision();
    ErrorCode regeneratePart(std::string* error = nullptr);
    void setupTopChromeAndRibbon();
    void setupClassicMenuBar();
    void updateMenuBarForWidth();
    void closeEvent(QCloseEvent* event) override;
    void dragEnterEvent(QDragEnterEvent* event) override;
    void dropEvent(QDropEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void showEvent(QShowEvent* event) override;
    bool eventFilter(QObject* watched, QEvent* event) override;
    void setupDocumentTabBar();
    void updateWindowTitleForContext();
    void refreshDocTabDecorations();
    QString documentPath(int index) const;
    void renameDocumentTab(int index);
    void markTabDirty(int index);
    bool hasDirtyTabs() const;
    bool confirmWorkspaceReplacement();
    bool collectCommittedWorkspace(WorkspaceBundle& bundle, std::string* error);
    void clearOwnedRecovery();
    bool dispatchCommand(const QString& commandId);
    void applyShellTheme();
    void toggleBodyVisibility(SafeTag tag);
    void setStatusPrompt(const QString& text);
    void acceptCollectorPick(const TopoRef& ref, bool multi = false);
    void updateSketchConstraintPanel(const std::vector<std::pair<int, bool>>& picked);
    int appendTab(WorkspaceDocumentTab tab);
    int appendDrawingSheet(DrawingSheet sheet);
    void leaveDocument();
    void activateWorkPart(SafeTag tag);
    void finishWorkPart();
    void openComponentOrSubAssemblyInNewPartTab(SafeTag instTag);
    SafeTag selectedComponentTag() const;
    bool syncAssemblyNavigatorToComponent(SafeTag componentInstanceTag, bool revealNavigatorTab = true);
    void syncMoveComponentFields(SafeTag instanceTag);
    void scheduleMoveInterferenceCheck();
    void commitAssemblyTransforms(const std::string& label);
    void discardPreviewMark();
    void configureAssemblyPanel(const QString& command, const std::vector<TopoRef>& selection);
    bool applyAssemblyPanel(const QString& command);
    std::shared_ptr<PartDocument> chooseComponentFile();
    void updateEngineeringDiagnostic(const QString& command);
    bool restoreWorkspace(WorkspaceBundle bundle, std::string* errorOut);
    void refreshGatewayFiles();
    void setDisplayStyle(RenderStyleMode mode);
    void editObjectDisplay();
    void showHideByType();
    void deleteSelection();
    void showObjectReport(bool historyOnly);
    void editPreferences(bool visualization);
    void openCreoBridgeSettingsDialog();
    bool chooseCreoRoot(CreoFolderScanResult& scan);
    void showTextReport(const QString& title, const QString& text);
    void updateDrawingSheetsForPart();
    [[nodiscard]] bool drawingUsesAssembly() const;
    void createStandardDrawingViews(DrawingSheet& sheet, double scale);
    bool verifyDrawingExport(const std::string& tabId, bool allSheets = false);
    void populateGearboxHousing();
    void setupSelectionBar();
    void setupCentralWorkspace();
    void setupGatewayWelcomePage();
    void setupLeftResourceBar();
    void setupStatusBar();
    void rebuildRibbonForWorkbench(AppWorkbench wb);

    void openBlockUiForCommand(const QString& commandId, SafeTag editFeatureTag = kNullTag);
    Result<BrepBody> evaluateCurrentBlockUiPreview(FeatureRecord* outRecord = nullptr);
    void configureShapePanel(FeatureKind kind, const nlohmann::json& params, const std::vector<TopoRef>& refs);
    QString readShapePanel(const PartDocument& inputs, FeatureRecord& feature, nlohmann::json& params);
    void configureSheetMetalPanel(const QString& command, const SheetMetalPartModel& model,
                                 const std::vector<TopoRef>& preSelection);
    Result<BrepBody> evaluateSheetMetalPanel(const QString& command, FeatureRecord* outRecord);
    void refreshSheetMetalFlatPattern(const FlatPatternResult& flat);
    void configureModelingPanel(FeatureKind kind, const nlohmann::json& params,
                                const std::vector<TopoRef>& existingRefs, const std::vector<TopoRef>& preSelection);
    Result<BrepBody> evaluateModelingPanel(FeatureKind kind, FeatureRecord* outRecord,
                                           std::optional<FeatureRecord>* inputFeature = nullptr);
    bool applySketchPanel(const QString& command);
    void endSketchPlacement();
    void updateMeasurePanelAndOverlay();
    void openLayerManagerDialog();
    void openJournalMacroDialog();
    void openStandardPartConfiguratorDialog(const QString& initialCmdId);

    ThemeMode themeMode_ = ThemeMode::HorizonLight;
    UiLanguage language_ = UiLanguage::ZhCN;
    AppWorkbench currentWorkbench_ = AppWorkbench::Modeling;
    AppWorkbench previous3DWorkbench_ = AppWorkbench::Modeling;
    bool suppressPromptsForTests_ = false;
    QTimer* recoveryTimer_ = nullptr;
    bool ownsRecoverySnapshot_ = false;
    Vec3 baseSectionOrigin_{};
    QTimer* moveClashTimer_ = nullptr;
    Vec3 activeVectorDir_{0.0, 0.0, 1.0};

    std::shared_ptr<PartDocument> partDoc_;
    std::shared_ptr<PartDocument> parentPartDoc_;
    std::shared_ptr<AssemblyDocument> assyDoc_;
    std::vector<std::shared_ptr<PartDocument>> openParts_;
    std::vector<std::shared_ptr<AssemblyDocument>> openAssemblies_;
    std::vector<WorkspaceDocumentTab> docTabs_;
    std::vector<bool> tabDirty_;
    int activeDocTabIndex_ = 0;
    std::string currentWorkspacePath_;
    QString lastRepeatableCommandId_;
    UnitSystem defaultUnits_ = UnitSystem::MillimeterGramSecond;
    bool defaultSection_ = false;
    double gridSpacingMm_ = 0.0;
    std::vector<DrawingSheet> drawingSheets_;
    DrawingSheet fallbackSheet_;
    int activeSheetIndex_ = 0;
    std::optional<FlatPatternResult> latestFlatPattern_;

    // UI Chrome
    QAction* trackpadModeAction_ = nullptr;
    std::map<AppWorkbench, QAction*> applicationActions_;
    RibbonBar* ribbonTabs_ = nullptr;
    QLineEdit* commandFinderEdit_ = nullptr;
    QList<QToolButton*> secondaryQuickButtons_;
    CommandFinderPopup* finder_ = nullptr;
    ShortcutCheatSheet* cheatSheet_ = nullptr;
    QWidget* mdiBarWidget_ = nullptr;
    QTabBar* docTabBar_ = nullptr;
    QScrollArea* gatewayScroll_ = nullptr;
    QToolButton* allRecentFilesButton_ = nullptr;
    QListWidget* recentFiles_ = nullptr;
    QWidget* recentEmpty_ = nullptr;
    QWidget* recoveryBanner_ = nullptr;
    QComboBox* filterCombo_ = nullptr;
    QComboBox* faceRuleCombo_ = nullptr;
    QComboBox* chainCombo_ = nullptr;
    QComboBox* styleCombo_ = nullptr;
    QCheckBox* sectionCheck_ = nullptr;
    QList<QWidget*> modelSelectionControls_;
    QList<QWidget*> sketchSelectionControls_;
    QWidget* selectionBar_ = nullptr;
    QStackedWidget* centralStack_ = nullptr; // 0 = Gateway Welcome, 1 = 3D Workspace, 2 = 2D Drafting Canvas

    // Left Resource Bar
    NavigatorItemDelegate* navDelegate_ = nullptr;
    ResourceTabWidget* resourceTabs_ = nullptr;
    QTreeWidget* partNavTree_ = nullptr;
    QSlider* rollbackSlider_ = nullptr;
    QLabel* rollbackLabel_ = nullptr;
    QTableWidget* detailsPropTable_ = nullptr;
    QTreeWidget* assyNavTree_ = nullptr;
    QTreeWidget* mateNavTree_ = nullptr;
    QListWidget* reuseLibraryList_ = nullptr;
    QTableWidget* expressionsTable_ = nullptr;
    QListWidget* sheetNavList_ = nullptr;

    // Task Dialog + Viewports
    BlockUiDialogPanel* blockUiPanel_ = nullptr;
    BlockUiDialogPanel* featurePanel_ = nullptr;
    BlockUiDialogPanel* measurePanel_ = nullptr;
    bool measurePanelWarmed_ = false;
    std::unique_ptr<MeasureController> measureController_;
    std::shared_ptr<CadImportJob> pendingImport_;
    std::set<std::string> unsavedCreoTabs_;
    std::vector<std::shared_ptr<CadImportJob>> retiredImports_;
    QWidget* importPage_ = nullptr;
    QLabel* importTitle_ = nullptr;
    QLabel* importStage_ = nullptr;
    QProgressBar* importProgress_ = nullptr;
    QProgressBar* importStatus_ = nullptr;
    std::string recentRegistryPath_;
    QThreadPool recentFileWrites_;
    QTimer* importTimer_ = nullptr;
    std::set<std::pair<SafeTag, std::uint64_t>> massJobs_;
    std::uint64_t primaryRevision_ = 0;
    Viewport3D* viewport3D_ = nullptr;
    DraftingCanvas* draftingCanvas_ = nullptr;

    // Status Bar
    QLabel* promptStatusIcon_ = nullptr;
    ElidedLabel* promptStatusLabel_ = nullptr;
    QLabel* dofOrInfoStatusLabel_ = nullptr;
    QLabel* coordsStatusLabel_ = nullptr;

    std::unique_ptr<PartDocument> modelingEditInputs_;
    SafeTag poleBodyTag_ = kNullTag;
    int poleFaceIndex_ = 0;
    SafeTag sheetPanelFeatureTag_ = kNullTag;
    std::optional<SheetMetalPartModel> sheetPanelBaseline_;
    int previewUndoMark_ = 0;
    bool previewFailed_ = false;
};

} // namespace ugnx::ui
