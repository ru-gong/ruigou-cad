#pragma once

#include "ugnx/assembly/assembly_doc.h"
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
#include <QSlider>
#include <QStackedWidget>
#include <QTabWidget>
#include <QTableWidget>
#include <QTreeWidget>
#include <memory>

namespace ugnx::ui {

class MainWindow : public QMainWindow {
    Q_OBJECT
public:
    explicit MainWindow(QWidget* parent = nullptr);
    ~MainWindow() override;

    // Document & Demo Accessors (also used by automated end-to-end visual & functional test suites!)
    [[nodiscard]] PartDocument& partDoc() noexcept { return *partDoc_; }
    [[nodiscard]] AssemblyDocument& assyDoc() noexcept { return *assyDoc_; }
    [[nodiscard]] DrawingSheet& activeSheet() noexcept;
    [[nodiscard]] Viewport3D* viewport3D() const noexcept { return viewport3D_; }
    [[nodiscard]] DraftingCanvas* draftingCanvas() const noexcept { return draftingCanvas_; }
    [[nodiscard]] BlockUiDialogPanel* blockUiPanel() const noexcept { return blockUiPanel_; }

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
    void setupTopChromeAndRibbon();
    void setupSelectionBar();
    void setupCentralWorkspace();
    void setupGatewayWelcomePage();
    void setupLeftResourceBar();
    void setupStatusBar();
    void rebuildRibbonForWorkbench(AppWorkbench wb);

    void openBlockUiForCommand(const QString& commandId, SafeTag editFeatureTag = kNullTag);
    Result<BrepBody> evaluateCurrentBlockUiPreview(FeatureRecord* outRecord = nullptr);
    void updateMeasurePanelAndOverlay();
    void openLayerManagerDialog();
    void openJournalMacroDialog();
    void openStandardPartConfiguratorDialog(const QString& initialCmdId);

    ThemeMode themeMode_ = ThemeMode::HorizonLight;
    UiLanguage language_ = UiLanguage::ZhCN;
    AppWorkbench currentWorkbench_ = AppWorkbench::Modeling;
    AppWorkbench previous3DWorkbench_ = AppWorkbench::Modeling;
    bool suppressPromptsForTests_ = false;
    Vec3 activeVectorDir_{0.0, 0.0, 1.0};

    std::shared_ptr<PartDocument> partDoc_;
    std::unique_ptr<AssemblyDocument> assyDoc_;
    std::vector<DrawingSheet> drawingSheets_;
    int activeSheetIndex_ = 0;
    std::optional<FlatPatternResult> latestFlatPattern_;

    // UI Chrome
    QWidget* topChromeWidget_ = nullptr;
    QTabWidget* ribbonTabs_ = nullptr;
    QLineEdit* commandFinderEdit_ = nullptr;
    QWidget* selectionBar_ = nullptr;
    QStackedWidget* centralStack_ = nullptr; // 0 = Gateway Welcome, 1 = 3D Workspace, 2 = 2D Drafting Canvas

    // Left Resource Bar
    QTabWidget* resourceTabs_ = nullptr;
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
    Viewport3D* viewport3D_ = nullptr;
    DraftingCanvas* draftingCanvas_ = nullptr;

    // Status Bar
    QLabel* promptStatusLabel_ = nullptr;
    QLabel* dofOrInfoStatusLabel_ = nullptr;
    QLabel* coordsStatusLabel_ = nullptr;

    int previewUndoMark_ = 0;
};

} // namespace ugnx::ui
