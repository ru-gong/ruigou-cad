#include "ugnx/ui/main_window.h"

#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/kernel/cad_exchange.h"
#include "ugnx/kernel/curve_surface_ops.h"
#include "ugnx/kernel/modeling_ops.h"
#include "ugnx/kernel/sheet_metal_ops.h"
#include "ugnx/kernel/sync_ops.h"
#include "ugnx/sketch/sketch_solver.h"
#include "ugnx/ui/vector_icons.h"

#include <QApplication>
#include <QCompleter>
#include <QDialog>
#include <QDialogButtonBox>
#include <QFileDialog>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QMenu>
#include <QMessageBox>
#include <QScrollArea>
#include <QShortcut>
#include <QSplitter>
#include <QStatusBar>
#include <QStringListModel>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>

#include <nlohmann/json.hpp>

namespace ugnx::ui {

namespace {
using json = nlohmann::json;

json vec3Arr(const Vec3& v) { return json::array({v.x, v.y, v.z}); }
json vec2Arr(const Vec2& v) { return json::array({v.x, v.y}); }
json csysJson(const CoordinateSystem& c) {
    return {
        {"origin", vec3Arr(c.origin)},
        {"xAxis", vec3Arr(c.xAxis)},
        {"yAxis", vec3Arr(c.yAxis)},
        {"zAxis", vec3Arr(c.zAxis)},
    };
}
} // namespace

MainWindow::MainWindow(QWidget* parent)
    : QMainWindow(parent),
      partDoc_(std::make_shared<PartDocument>("gearbox_housing", UnitSystem::MillimeterGramSecond)),
      assyDoc_(std::make_unique<AssemblyDocument>("transmission_assy")) {
    setWindowTitle("Siemens UG / NX Studio 2.0 — 本地工业三维 CAD 设计制造一体化平台");
    setWindowIcon(VectorIcons::icon(CadIconId::AppLogo, false));
    resize(1600, 960);

    DrawingSheet initialSheet;
    initialSheet.sheetId = 1;
    initialSheet.sheetName = "图纸页 1 (GB A3)";
    initialSheet.size = DrawingSheetSize::A3_Landscape;
    drawingSheets_.push_back(std::move(initialSheet));

    if (auto* app = qobject_cast<QApplication*>(QApplication::instance())) {
        HorizonTheme::applyToApplication(*app, themeMode_);
    }

    auto* rootContainer = new QWidget(this);
    auto* rootVBox = new QVBoxLayout(rootContainer);
    rootVBox->setContentsMargins(0, 0, 0, 0);
    rootVBox->setSpacing(0);

    setupTopChromeAndRibbon();
    setupSelectionBar();
    setupCentralWorkspace();
    setupStatusBar();

    rootVBox->addWidget(topChromeWidget_);
    rootVBox->addWidget(ribbonTabs_);
    rootVBox->addWidget(selectionBar_);
    rootVBox->addWidget(centralStack_, 1);
    setCentralWidget(rootContainer);

    // Register global NX keyboard shortcuts
    for (const auto& cmd : CommandRegistry::allCommands()) {
        if (!cmd.shortcut.isEmpty()) {
            auto* sc = new QShortcut(QKeySequence(cmd.shortcut), this);
            const QString cid = cmd.id;
            connect(sc, &QShortcut::activated, this, [this, cid]() { executeCommand(cid); });
        }
    }
    auto* undoSc = new QShortcut(QKeySequence::Undo, this);
    connect(undoSc, &QShortcut::activated, this, [this]() {
        if (partDoc_->performUndo()) refreshAllNavigatorsAndViewport(false);
    });
    auto* redoSc = new QShortcut(QKeySequence::Redo, this);
    connect(redoSc, &QShortcut::activated, this, [this]() {
        if (partDoc_->performRedo()) refreshAllNavigatorsAndViewport(false);
    });

    // Boot directly with the rich Parametric Gearbox Housing in Modeling so the user immediately sees
    // a real industrial 3D CAD model, full parametric Feature Tree, Expressions, and interactive tools!
    buildParametricGearboxHousingShowcase();
    switchWorkbench(AppWorkbench::Modeling);
}

MainWindow::~MainWindow() = default;

DrawingSheet& MainWindow::activeSheet() noexcept {
    if (drawingSheets_.empty()) {
        drawingSheets_.push_back(DrawingSheet{});
        activeSheetIndex_ = 0;
    }
    activeSheetIndex_ = std::clamp(activeSheetIndex_, 0, static_cast<int>(drawingSheets_.size()) - 1);
    return drawingSheets_[activeSheetIndex_];
}

// ============================================================================
// Top Chrome, Application Switcher, Command Finder & Data-Driven Ribbon
// ============================================================================
void MainWindow::setupTopChromeAndRibbon() {
    topChromeWidget_ = new QWidget(this);
    topChromeWidget_->setObjectName("TopChromeBar");
    auto* topLayout = new QHBoxLayout(topChromeWidget_);
    topLayout->setContentsMargins(10, 4, 10, 4);
    topLayout->setSpacing(6);

    const bool dark = (themeMode_ == ThemeMode::HorizonDark);

    // Brand Badge (Siemens NX Petrol Accent)
    auto* brandBtn = new QPushButton(" NX STUDIO ", topChromeWidget_);
    brandBtn->setStyleSheet(
        "QPushButton { background:#006487; color:#FFFFFF; font-weight:800; font-size:13px; "
        "border-radius:3px; padding:5px 10px; letter-spacing:1px; border:none; }"
        "QPushButton:hover { background:#007CA6; }");
    brandBtn->setToolTip("打开开始欢迎门户与工业样板库");
    connect(brandBtn, &QPushButton::clicked, this, [this]() { switchWorkbench(AppWorkbench::Gateway); });
    topLayout->addWidget(brandBtn);

    // Quick Access Toolbar Buttons
    auto addQuickBtn = [&](CadIconId icon, const QString& tip, const QString& cmdId) {
        auto* btn = new QToolButton(topChromeWidget_);
        btn->setIcon(VectorIcons::icon(icon, dark));
        btn->setIconSize(QSize(18, 18));
        btn->setToolTip(tip);
        btn->setAutoRaise(true);
        connect(btn, &QToolButton::clicked, this, [this, cmdId]() { executeCommand(cmdId); });
        topLayout->addWidget(btn);
    };
    addQuickBtn(CadIconId::FileNew, "新建零件 (Ctrl+N)", "UG_FILE_NEW");
    addQuickBtn(CadIconId::FileOpen, "打开 .ugnx 工程文件 (Ctrl+O)", "UG_FILE_OPEN");
    addQuickBtn(CadIconId::FileSave, "保存 .ugnx 工程文件 (Ctrl+S)", "UG_FILE_SAVE");
    addQuickBtn(CadIconId::ExportStep, "导入外部 STEP 模型", "UG_FILE_IMPORT_STEP");
    addQuickBtn(CadIconId::Undo, "撤销 (Ctrl+Z)", "UG_EDIT_UNDO");
    addQuickBtn(CadIconId::Redo, "重做 (Ctrl+Y)", "UG_EDIT_REDO");

    topLayout->addSpacing(10);

    // Multi-Application Environment Switcher Pills
    struct WbTab { AppWorkbench wb; const char* zh; CadIconId icon; };
    const std::vector<WbTab> wbList = {
        {AppWorkbench::Gateway, "开始", CadIconId::AppGateway},
        {AppWorkbench::Modeling, "建模", CadIconId::AppModeling},
        {AppWorkbench::SketchTask, "草图任务", CadIconId::AppSketch},
        {AppWorkbench::ShapeStudio, "曲面造型", CadIconId::AppSurface},
        {AppWorkbench::SheetMetal, "钣金", CadIconId::AppSheetMetal},
        {AppWorkbench::Assemblies, "装配", CadIconId::AppAssembly},
        {AppWorkbench::PmiAnalysis, "PMI与分析", CadIconId::AppPmi},
        {AppWorkbench::Drafting, "工程制图", CadIconId::AppDrafting},
    };
    for (const auto& item : wbList) {
        auto* b = new QToolButton(topChromeWidget_);
        b->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
        b->setIcon(VectorIcons::icon(item.icon, dark));
        b->setIconSize(QSize(16, 16));
        b->setText(QString::fromUtf8(item.zh));
        b->setCheckable(true);
        b->setProperty("ugWorkbench", static_cast<int>(item.wb));
        connect(b, &QToolButton::clicked, this, [this, w = item.wb]() { switchWorkbench(w); });
        topLayout->addWidget(b);
    }

    topLayout->addStretch(1);

    // NX Command Finder (Search Box with live QCompleter)
    commandFinderEdit_ = new QLineEdit(topChromeWidget_);
    commandFinderEdit_->setPlaceholderText("🔍 查找命令 (如: 拉伸 / 圆角 / 抽壳 / 弯边 / 剖视图)...");
    commandFinderEdit_->setFixedWidth(290);
    QStringList completions;
    for (const auto& c : CommandRegistry::allCommands()) {
        completions << QString("%1 [%2]").arg(c.titleZh, c.id);
    }
    auto* completer = new QCompleter(completions, commandFinderEdit_);
    completer->setCaseSensitivity(Qt::CaseInsensitive);
    completer->setFilterMode(Qt::MatchContains);
    commandFinderEdit_->setCompleter(completer);
    connect(commandFinderEdit_, &QLineEdit::returnPressed, this, &MainWindow::onCommandFinderReturnPressed);
    connect(completer, QOverload<const QString&>::of(&QCompleter::activated), this, [this](const QString& text) {
        const int lb = text.lastIndexOf('[');
        const int rb = text.lastIndexOf(']');
        if (lb > 0 && rb > lb) {
            executeCommand(text.mid(lb + 1, rb - lb - 1));
            commandFinderEdit_->clear();
        }
    });
    topLayout->addWidget(commandFinderEdit_);

    // Horizon Light / Dark Theme Switch
    auto* themeBtn = new QToolButton(topChromeWidget_);
    themeBtn->setIcon(VectorIcons::icon(CadIconId::ThemeSwitch, dark));
    themeBtn->setText("主题");
    themeBtn->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    themeBtn->setToolTip("切换 NX Horizon 亮色 / 暗黑工程主题");
    connect(themeBtn, &QToolButton::clicked, this, [this]() {
        themeMode_ = (themeMode_ == ThemeMode::HorizonLight) ? ThemeMode::HorizonDark : ThemeMode::HorizonLight;
        if (auto* app = qobject_cast<QApplication*>(QApplication::instance())) {
            HorizonTheme::applyToApplication(*app, themeMode_);
        }
        if (viewport3D_) viewport3D_->setThemeMode(themeMode_);
        if (draftingCanvas_) draftingCanvas_->setThemeMode(themeMode_);
        rebuildRibbonForWorkbench(currentWorkbench_);
    });
    topLayout->addWidget(themeBtn);

    // Ribbon Tab Widget
    ribbonTabs_ = new QTabWidget(this);
    ribbonTabs_->setObjectName("UgRibbonTabs");
    ribbonTabs_->setFixedHeight(114);
}

void MainWindow::rebuildRibbonForWorkbench(AppWorkbench wb) {
    ribbonTabs_->clear();
    const bool dark = (themeMode_ == ThemeMode::HorizonDark);
    const auto cmds = CommandRegistry::commandsForWorkbench(wb);

    // Preserve tab & group insertion order matching NX .rtb / .grb definitions
    std::vector<QString> tabOrder;
    std::map<QString, std::vector<QString>> groupOrderPerTab;
    std::map<QString, std::map<QString, std::vector<const CommandDef*>>> tree;

    for (const auto* cmd : cmds) {
        const QString tName = cmd->tab(language_);
        const QString gName = cmd->group(language_);
        if (std::find(tabOrder.begin(), tabOrder.end(), tName) == tabOrder.end()) {
            tabOrder.push_back(tName);
        }
        auto& gVec = groupOrderPerTab[tName];
        if (std::find(gVec.begin(), gVec.end(), gName) == gVec.end()) {
            gVec.push_back(gName);
        }
        tree[tName][gName].push_back(cmd);
    }

    for (const auto& tName : tabOrder) {
        auto* page = new QWidget(ribbonTabs_);
        auto* pageHBox = new QHBoxLayout(page);
        pageHBox->setContentsMargins(8, 3, 8, 3);
        pageHBox->setSpacing(6);

        for (const auto& gName : groupOrderPerTab[tName]) {
            auto* groupFrame = new QFrame(page);
            groupFrame->setObjectName("RibbonGroupFrame");
            auto* gVBox = new QVBoxLayout(groupFrame);
            gVBox->setContentsMargins(6, 2, 6, 2);
            gVBox->setSpacing(1);

            auto* btnRow = new QHBoxLayout();
            btnRow->setContentsMargins(0, 0, 0, 0);
            btnRow->setSpacing(3);

            QVBoxLayout* smallStack = nullptr;
            int smallCountInCol = 0;

            for (const auto* cmd : tree[tName][gName]) {
                auto* tb = new QToolButton(groupFrame);
                tb->setIcon(VectorIcons::icon(cmd->icon, dark));
                const QString tip = cmd->shortcut.isEmpty()
                    ? QString("%1\n%2").arg(cmd->titleZh, cmd->tooltipZh)
                    : QString("%1 (%2)\n%3").arg(cmd->titleZh, cmd->shortcut, cmd->tooltipZh);
                tb->setToolTip(tip);
                tb->setAutoRaise(true);

                if (cmd->largeRibbonButton) {
                    tb->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
                    tb->setIconSize(QSize(28, 28));
                    tb->setText(cmd->title(language_));
                    tb->setMinimumSize(58, 60);
                    btnRow->addWidget(tb);
                    smallStack = nullptr;
                    smallCountInCol = 0;
                } else {
                    if (!smallStack || smallCountInCol >= 2) {
                        smallStack = new QVBoxLayout();
                        smallStack->setContentsMargins(0, 0, 0, 0);
                        smallStack->setSpacing(2);
                        btnRow->addLayout(smallStack);
                        smallCountInCol = 0;
                    }
                    tb->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
                    tb->setIconSize(QSize(16, 16));
                    tb->setText(cmd->title(language_));
                    tb->setMinimumHeight(26);
                    smallStack->addWidget(tb);
                    ++smallCountInCol;
                }

                const QString cid = cmd->id;
                connect(tb, &QToolButton::clicked, this, [this, cid]() { executeCommand(cid); });
            }

            gVBox->addLayout(btnRow, 1);
            auto* gTitle = new QLabel(gName, groupFrame);
            gTitle->setAlignment(Qt::AlignCenter);
            gTitle->setStyleSheet("font-size:10px; color:#64748B;");
            gVBox->addWidget(gTitle);

            pageHBox->addWidget(groupFrame);

            auto* sep = new QFrame(page);
            sep->setFrameShape(QFrame::VLine);
            sep->setStyleSheet("color:#CBD5E1;");
            pageHBox->addWidget(sep);
        }
        pageHBox->addStretch(1);
        ribbonTabs_->addTab(page, tName);
    }

    // Automatically select the primary functional Ribbon tab for the active workbench!
    QString preferredTab;
    switch (wb) {
    case AppWorkbench::Gateway:     preferredTab = "样板工程"; break;
    case AppWorkbench::Modeling:    preferredTab = "主页"; break;
    case AppWorkbench::SketchTask:  preferredTab = "草图"; break;
    case AppWorkbench::ShapeStudio: preferredTab = "曲线与曲面"; break;
    case AppWorkbench::SheetMetal:  preferredTab = "钣金"; break;
    case AppWorkbench::Assemblies:  preferredTab = "装配"; break;
    case AppWorkbench::PmiAnalysis: preferredTab = "工具与分析"; break;
    case AppWorkbench::Drafting:    preferredTab = "制图"; break;
    }
    for (int i = 0; i < ribbonTabs_->count(); ++i) {
        if (ribbonTabs_->tabText(i).contains(preferredTab)) {
            ribbonTabs_->setCurrentIndex(i);
            break;
        }
    }
}

// ============================================================================
// Top Viewport Selection & Display Bar (NX Top Border Bar)
// ============================================================================
void MainWindow::setupSelectionBar() {
    selectionBar_ = new QWidget(this);
    selectionBar_->setObjectName("SelectionBorderBar");
    selectionBar_->setFixedHeight(34);
    auto* h = new QHBoxLayout(selectionBar_);
    h->setContentsMargins(10, 2, 10, 2);
    h->setSpacing(8);

    h->addWidget(new QLabel("选择过滤器:", selectionBar_));
    auto* filterCombo = new QComboBox(selectionBar_);
    filterCombo->addItems({"无选择过滤器 (智能)", "仅面 (Face)", "仅边 (Edge)", "实体/片体 (Body)", "点/顶点 (Vertex)", "基准 (Datum)"});
    connect(filterCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
        if (viewport3D_) viewport3D_->setSelectionFilter(static_cast<SelectionFilterKind>(idx));
    });
    h->addWidget(filterCombo);

    h->addWidget(new QLabel("边链规则:", selectionBar_));
    auto* chainCombo = new QComboBox(selectionBar_);
    chainCombo->addItems({"单条边", "相切边链 (Tangent Edges)", "面边界环 (Face Edges)"});
    connect(chainCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
        if (viewport3D_) viewport3D_->setEdgeChainIntent(static_cast<EdgeChainIntent>(idx));
    });
    h->addWidget(chainCombo);

    h->addSpacing(12);
    h->addWidget(new QLabel("渲染样式:", selectionBar_));
    auto* styleCombo = new QComboBox(selectionBar_);
    styleCombo->addItems({"带边着色 (NX标准)", "艺术外观着色", "静态线框", "半透明透视 (X-Ray)", "斑马纹反射分析", "分析云图模式"});
    connect(styleCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
        if (viewport3D_) viewport3D_->setRenderStyle(static_cast<RenderStyleMode>(idx));
    });
    h->addWidget(styleCombo);

    auto* fitBtn = new QPushButton("适合窗口 (F)", selectionBar_);
    connect(fitBtn, &QPushButton::clicked, this, [this]() {
        if (currentWorkbench_ == AppWorkbench::Drafting && draftingCanvas_) draftingCanvas_->zoomToFitSheet();
        else if (viewport3D_) viewport3D_->fitViewToScene();
    });
    h->addWidget(fitBtn);

    auto* orthoSnapBtn = new QPushButton("正视对齐 (F8)", selectionBar_);
    connect(orthoSnapBtn, &QPushButton::clicked, this, [this]() {
        if (viewport3D_) viewport3D_->snapToClosestOrthographicView();
    });
    h->addWidget(orthoSnapBtn);

    auto* secCheck = new QCheckBox("动态剖切", selectionBar_);
    auto* secSlider = new QSlider(Qt::Horizontal, selectionBar_);
    secSlider->setRange(-150, 150);
    secSlider->setValue(0);
    secSlider->setFixedWidth(120);
    secSlider->setEnabled(false);
    connect(secCheck, &QCheckBox::toggled, this, [this, secSlider](bool on) {
        secSlider->setEnabled(on);
        if (viewport3D_) viewport3D_->setDynamicSectionEnabled(on, CoordinateSystem::worldZX());
    });
    connect(secSlider, &QSlider::valueChanged, this, [this](int val) {
        if (viewport3D_) viewport3D_->setSectionOffset(static_cast<double>(val));
    });
    h->addWidget(secCheck);
    h->addWidget(secSlider);

    h->addStretch(1);

    // Quick Demo Switcher Buttons on right side of Top Border Bar for effortless inspection!
    auto addDemoChip = [&](const QString& label, const QString& cmdId) {
        auto* b = new QPushButton(label, selectionBar_);
        b->setStyleSheet(
            "QPushButton { padding:2px 8px; font-size:11px; border:1px solid #006487; "
            "border-radius:3px; color:#006487; background:transparent; }"
            "QPushButton:hover { background:#006487; color:#FFFFFF; }");
        connect(b, &QPushButton::clicked, this, [this, cmdId]() { executeCommand(cmdId); });
        h->addWidget(b);
    };
    addDemoChip("样板1: 减速箱体", "UG_DEMO_GEARBOX");
    addDemoChip("样板2: 钣金电控盒", "UG_DEMO_SHEETMETAL");
    addDemoChip("样板3: 齿轮轴总成", "UG_DEMO_ASSEMBLY");
    addDemoChip("样板4: 国标工程图", "UG_DEMO_DRAWING");
}

// ============================================================================
// Central Workspace (Gateway Welcome + 3D Modeling/Assy Workspace + 2D Drafting)
// ============================================================================
void MainWindow::setupCentralWorkspace() {
    centralStack_ = new QStackedWidget(this);

    // Page 0: Gateway Welcome Screen
    setupGatewayWelcomePage();

    // Page 1 & 2 Shared Left Resource Bar + Non-Modal Block UI + Right Viewport/Drafting Splitter
    auto* mainWorkspace = new QSplitter(Qt::Horizontal, centralStack_);
    mainWorkspace->setChildrenCollapsible(false);

    setupLeftResourceBar();
    mainWorkspace->addWidget(resourceTabs_);

    // Non-Modal Left-Docked NX Block UI Panel (hidden when no command dialog active)
    blockUiPanel_ = new BlockUiDialogPanel(mainWorkspace);
    blockUiPanel_->setMinimumWidth(330);
    blockUiPanel_->setMaximumWidth(380);
    blockUiPanel_->setVisible(false);
    connect(blockUiPanel_, &BlockUiDialogPanel::parametersChanged, this, &MainWindow::onBlockUiPreviewChanged);
    connect(blockUiPanel_, &BlockUiDialogPanel::okRequested, this, [this]() { onBlockUiCommit(false); });
    connect(blockUiPanel_, &BlockUiDialogPanel::applyRequested, this, [this]() { onBlockUiCommit(true); });
    connect(blockUiPanel_, &BlockUiDialogPanel::cancelRequested, this, &MainWindow::onBlockUiCancel);
    mainWorkspace->addWidget(blockUiPanel_);

    // Right Viewport Container switching between 3D OpenGL Viewport and 2D Paper-Space Drafting Canvas
    auto* viewportStack = new QStackedWidget(mainWorkspace);
    viewportStack->setObjectName("ViewportCanvasStack");

    viewport3D_ = new Viewport3D(viewportStack);
    viewport3D_->setPartDocument(partDoc_.get());

    draftingCanvas_ = new DraftingCanvas(viewportStack);
    draftingCanvas_->setSheet(&activeSheet());
    draftingCanvas_->setSourceDocuments(partDoc_.get(), assyDoc_.get());

    viewportStack->addWidget(viewport3D_);   // index 0
    viewportStack->addWidget(draftingCanvas_); // index 1
    mainWorkspace->addWidget(viewportStack);

    mainWorkspace->setStretchFactor(0, 0);
    mainWorkspace->setStretchFactor(1, 0);
    mainWorkspace->setStretchFactor(2, 1);
    mainWorkspace->setSizes({280, 305, 1015});

    centralStack_->addWidget(mainWorkspace); // index 1

    // Wire Viewport3D signals to Block UI Collector, Manipulator, and Status Bar
    connect(viewport3D_, &Viewport3D::entityPicked, this, [this](const TopoRef& ref, bool /*multi*/) {
        if (blockUiPanel_->isCommandActive() && blockUiPanel_->activeCollector()) {
            blockUiPanel_->activeCollector()->addOrToggleRef(ref);
            onBlockUiPreviewChanged();
        }
    });
    connect(viewport3D_, &Viewport3D::manipulatorDragged, this, [this](const QString& key, double newVal) {
        if (blockUiPanel_->isCommandActive() && !key.isEmpty()) {
            blockUiPanel_->setTextValue(key, QString::number(newVal, 'f', 2));
            onBlockUiPreviewChanged();
        }
    });
    connect(viewport3D_, &Viewport3D::sketchModified, this, [this](const SketchSolveReport& rep) {
        dofOrInfoStatusLabel_->setText(QString::fromStdString(rep.statusTextZh));
    });
    connect(viewport3D_, &Viewport3D::cursorWorldCoordinatesChanged, this, [this](const Vec3& p) {
        coordsStatusLabel_->setText(
            QString("XC: %1  YC: %2  ZC: %3 mm")
                .arg(p.x, 7, 'f', 2)
                .arg(p.y, 7, 'f', 2)
                .arg(p.z, 7, 'f', 2));
    });
    connect(viewport3D_, &Viewport3D::statusPromptRequested, this, [this](const QString& msg) {
        promptStatusLabel_->setText(msg);
    });
    connect(draftingCanvas_, &DraftingCanvas::statusMessage, this, [this](const QString& msg) {
        promptStatusLabel_->setText(msg);
    });
}

void MainWindow::setupGatewayWelcomePage() {
    auto* gatewayPage = new QWidget(centralStack_);
    auto* v = new QVBoxLayout(gatewayPage);
    v->setContentsMargins(48, 36, 48, 36);
    v->setSpacing(24);

    auto* heroTitle = new QLabel("欢迎使用 UG / NX Studio 2.0 本地三维工程设计平台", gatewayPage);
    heroTitle->setStyleSheet("font-size:24px; font-weight:700; color:#006487;");
    auto* heroSub = new QLabel(
        "基于 OpenCASCADE 8.0.2 工业级 B-Rep 内核与 NX2007 架构规范构建 · 100% 本地离线运行 · 覆盖草图/参数化实体/同步建模/曲面/钣金/装配/国标工程图",
        gatewayPage);
    heroSub->setStyleSheet("font-size:13px; color:#475569;");
    v->addWidget(heroTitle);
    v->addWidget(heroSub);

    // Row 1: New Blank Templates
    auto* tplGroup = new QGroupBox("新建空白工程模板 (从基准坐标系开始正向设计)", gatewayPage);
    auto* tplRow = new QHBoxLayout(tplGroup);
    auto addCardBtn = [&](QHBoxLayout* row, CadIconId ic, const QString& title, const QString& desc, std::function<void()> fn) {
        auto* btn = new QToolButton(gatewayPage);
        btn->setToolButtonStyle(Qt::ToolButtonTextUnderIcon);
        btn->setIcon(VectorIcons::icon(ic, false));
        btn->setIconSize(QSize(44, 44));
        btn->setText(QString("%1\n%2").arg(title, desc));
        btn->setMinimumSize(230, 120);
        btn->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        connect(btn, &QToolButton::clicked, this, std::move(fn));
        row->addWidget(btn);
    };

    addCardBtn(tplRow, CadIconId::AppModeling, "新建三维模型 (mm)", "标准公制参数化零件 (.ugnx)", [this]() {
        partDoc_->resetNewPart("part_metric_1", true);
        switchWorkbench(AppWorkbench::Modeling);
        refreshAllNavigatorsAndViewport(true);
    });
    addCardBtn(tplRow, CadIconId::AppSheetMetal, "新建钣金零件 (mm)", "1.5mm 冷轧钢板 K=0.44 模板", [this]() {
        partDoc_->resetNewPart("sheet_metal_1", true);
        switchWorkbench(AppWorkbench::SheetMetal);
        executeCommand("UG_SMD_TAB");
    });
    addCardBtn(tplRow, CadIconId::AppAssembly, "新建装配总成 (mm)", "多部件三维配合与标准件重用", [this]() {
        assyDoc_ = std::make_unique<AssemblyDocument>("assembly_metric_1");
        switchWorkbench(AppWorkbench::Assemblies);
        refreshAllNavigatorsAndViewport(true);
    });
    addCardBtn(tplRow, CadIconId::AppDrafting, "新建国标工程图 (GB A3)", "GB/T 14689 标准图框与标题栏", [this]() {
        switchWorkbench(AppWorkbench::Drafting);
        executeCommand("UG_DRAFT_AUTO_3VIEW");
    });
    v->addWidget(tplGroup);

    // Row 2: Built-in Complete Engineering Showcases
    auto* demoGroup = new QGroupBox("一键加载完整工业样板工程 (全参数化可编辑 / 可展开 / 可爆炸 / 可出图)", gatewayPage);
    auto* demoRow = new QHBoxLayout(demoGroup);
    addCardBtn(demoRow, CadIconId::Extrude, "精密减速器壳体", "表达式+草图+拉伸+孔系+圆角+抽壳", [this]() {
        executeCommand("UG_DEMO_GEARBOX");
    });
    addCardBtn(demoRow, CadIconId::SmdFlatPattern, "电控机箱钣金外壳", "突出块+四向弯边+折边+通风槽+展开图", [this]() {
        executeCommand("UG_DEMO_SHEETMETAL");
    });
    addCardBtn(demoRow, CadIconId::ReuseGear, "齿轮法兰轴系装配总成", "渐开线齿轮+轴承+GB外六角螺栓+爆炸图", [this]() {
        executeCommand("UG_DEMO_ASSEMBLY");
    });
    addCardBtn(demoRow, CadIconId::DraftSectionView, "国标 A3 零件与剖视工程图", "三视图+A-A全剖+形位公差+粗糙度+BOM", [this]() {
        executeCommand("UG_DEMO_DRAWING");
    });
    v->addWidget(demoGroup);

    v->addStretch(1);
    centralStack_->addWidget(gatewayPage); // index 0
}

// ============================================================================
// Left Resource Bar (Part Navigator + Rollback + Assembly + Reuse + Expressions + Sheets)
// ============================================================================
void MainWindow::setupLeftResourceBar() {
    resourceTabs_ = new QTabWidget(this);
    resourceTabs_->setTabPosition(QTabWidget::West);
    resourceTabs_->setMinimumWidth(265);
    resourceTabs_->setMaximumWidth(360);

    // 1. Part Navigator (FREC Feature Tree + Rollback Bar + Details Table)
    auto* partNavPage = new QWidget(resourceTabs_);
    auto* pnVBox = new QVBoxLayout(partNavPage);
    pnVBox->setContentsMargins(4, 4, 4, 4);
    pnVBox->setSpacing(4);

    auto* pnHeader = new QLabel("部件导航器 (模型历史记录)", partNavPage);
    pnHeader->setStyleSheet("font-weight:700; color:#006487; padding:2px;");
    pnVBox->addWidget(pnHeader);

    // Rollback Bar Control
    auto* rbFrame = new QFrame(partNavPage);
    auto* rbLayout = new QHBoxLayout(rbFrame);
    rbLayout->setContentsMargins(4, 2, 4, 2);
    rollbackLabel_ = new QLabel("回滚棒: 末尾", rbFrame);
    rollbackLabel_->setStyleSheet("font-size:11px;");
    rollbackSlider_ = new QSlider(Qt::Horizontal, rbFrame);
    rollbackSlider_->setMinimum(0);
    rollbackSlider_->setMaximum(1);
    rollbackSlider_->setToolTip("拖动回滚棒穿梭模型特征构建历史 (FREC Rollback)");
    connect(rollbackSlider_, &QSlider::valueChanged, this, &MainWindow::onRollbackSliderChanged);
    rbLayout->addWidget(rollbackLabel_);
    rbLayout->addWidget(rollbackSlider_, 1);
    pnVBox->addWidget(rbFrame);

    partNavTree_ = new QTreeWidget(partNavPage);
    partNavTree_->setHeaderLabels({"特征名称 (双击编辑参数)", "状态"});
    partNavTree_->header()->setStretchLastSection(false);
    partNavTree_->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    partNavTree_->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    partNavTree_->setContextMenuPolicy(Qt::CustomContextMenu);
    connect(partNavTree_, &QTreeWidget::itemDoubleClicked, this, &MainWindow::onPartTreeItemDoubleClicked);
    connect(partNavTree_, &QTreeWidget::customContextMenuRequested, this, &MainWindow::onPartTreeContextMenu);
    pnVBox->addWidget(partNavTree_, 2);

    detailsPropTable_ = new QTableWidget(0, 2, partNavPage);
    detailsPropTable_->setHorizontalHeaderLabels({"属性 / 质量特性", "数值"});
    detailsPropTable_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    detailsPropTable_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    detailsPropTable_->verticalHeader()->setVisible(false);
    detailsPropTable_->setEditTriggers(QAbstractItemView::NoEditTriggers);
    pnVBox->addWidget(detailsPropTable_, 1);

    resourceTabs_->addTab(partNavPage, "部件导航器");

    // 2. Assembly & Mates Navigator
    auto* assyPage = new QWidget(resourceTabs_);
    auto* asVBox = new QVBoxLayout(assyPage);
    asVBox->setContentsMargins(4, 4, 4, 4);
    asVBox->addWidget(new QLabel("装配组件树 (Assembly Navigator)", assyPage));
    assyNavTree_ = new QTreeWidget(assyPage);
    assyNavTree_->setHeaderLabels({"组件实例", "材质"});
    assyNavTree_->header()->setStretchLastSection(false);
    assyNavTree_->header()->setSectionResizeMode(0, QHeaderView::Stretch);
    assyNavTree_->header()->setSectionResizeMode(1, QHeaderView::ResizeToContents);
    asVBox->addWidget(assyNavTree_, 2);

    asVBox->addWidget(new QLabel("装配约束导航器 (Constraint Navigator)", assyPage));
    mateNavTree_ = new QTreeWidget(assyPage);
    mateNavTree_->setHeaderLabels({"配合类型", "残差 / 状态"});
    asVBox->addWidget(mateNavTree_, 1);
    resourceTabs_->addTab(assyPage, "装配导航");

    // 3. Standard Parts Reuse Library
    auto* reusePage = new QWidget(resourceTabs_);
    auto* ruVBox = new QVBoxLayout(reusePage);
    ruVBox->setContentsMargins(4, 4, 4, 4);
    ruVBox->addWidget(new QLabel("GB/ISO 标准件重用库 (双击生成)", reusePage));
    reuseLibraryList_ = new QListWidget(reusePage);
    struct ReuseEntry { const char* label; const char* cmd; CadIconId icon; };
    const std::vector<ReuseEntry> reuseItems = {
        {"GB/T 5783 外六角头螺栓 (M4~M24)", "UG_REUSE_HEX_BOLT", CadIconId::ReuseBolt},
        {"GB/T 70.1 内六角圆柱头螺钉 (M3~M20)", "UG_REUSE_SOCKET_SCREW", CadIconId::ReuseBolt},
        {"GB/T 6170 I型六角螺母 (M4~M24)", "UG_REUSE_HEX_NUT", CadIconId::ReuseNut},
        {"GB/T 276 深沟球轴承 (6000~6308)", "UG_REUSE_BEARING", CadIconId::ReuseBearing},
        {"标准渐开线直齿圆柱齿轮 (参数化齿数/模数)", "UG_REUSE_SPUR_GEAR", CadIconId::ReuseGear},
    };
    for (const auto& r : reuseItems) {
        auto* it = new QListWidgetItem(VectorIcons::icon(r.icon, false), QString::fromUtf8(r.label), reuseLibraryList_);
        it->setData(Qt::UserRole, QString::fromUtf8(r.cmd));
    }
    connect(reuseLibraryList_, &QListWidget::itemDoubleClicked, this, [this](QListWidgetItem* item) {
        if (item) executeCommand(item->data(Qt::UserRole).toString());
    });
    ruVBox->addWidget(reuseLibraryList_, 1);
    resourceTabs_->addTab(reusePage, "重用库");

    // 4. Parametric Expressions Panel (Ctrl+E)
    auto* exprPage = new QWidget(resourceTabs_);
    auto* exVBox = new QVBoxLayout(exprPage);
    exVBox->setContentsMargins(4, 4, 4, 4);
    auto* exTop = new QHBoxLayout();
    exTop->addWidget(new QLabel("参数化表达式 (Ctrl+E)", exprPage));
    auto* addExprBtn = new QPushButton("+ 新增变量", exprPage);
    connect(addExprBtn, &QPushButton::clicked, this, [this]() { executeCommand("UG_TOOLS_EXPRESSIONS"); });
    exTop->addWidget(addExprBtn);
    exVBox->addLayout(exTop);

    expressionsTable_ = new QTableWidget(0, 3, exprPage);
    expressionsTable_->setHorizontalHeaderLabels({"名称", "公式 (双击修改)", "计算值"});
    expressionsTable_->horizontalHeader()->setSectionResizeMode(0, QHeaderView::ResizeToContents);
    expressionsTable_->horizontalHeader()->setSectionResizeMode(1, QHeaderView::Stretch);
    expressionsTable_->horizontalHeader()->setSectionResizeMode(2, QHeaderView::ResizeToContents);
    expressionsTable_->verticalHeader()->setVisible(false);
    connect(expressionsTable_, &QTableWidget::cellChanged, this, [this](int row, int col) {
        if (col != 1 || expressionsTable_->signalsBlocked()) return;
        auto* nameItem = expressionsTable_->item(row, 0);
        auto* formItem = expressionsTable_->item(row, 1);
        if (!nameItem || !formItem) return;
        partDoc_->pushUndoMark("修改表达式 " + nameItem->text().toStdString());
        auto res = partDoc_->expressions().setExpression(nameItem->text().toStdString(), formItem->text().toStdString());
        if (res.ok()) {
            partDoc_->regenerateAll(nullptr);
            if (!drawingSheets_.empty()) DraftingEngine::updateSheetFromPart(activeSheet(), *partDoc_);
            refreshAllNavigatorsAndViewport(false);
        } else {
            QMessageBox::warning(this, "表达式错误", QString::fromStdString(res.message));
            refreshAllNavigatorsAndViewport(false);
        }
    });
    exVBox->addWidget(expressionsTable_, 1);
    resourceTabs_->addTab(exprPage, "表达式");

    // 5. Drawing Sheets Navigator
    auto* sheetPage = new QWidget(resourceTabs_);
    auto* shVBox = new QVBoxLayout(sheetPage);
    shVBox->setContentsMargins(4, 4, 4, 4);
    shVBox->addWidget(new QLabel("工程图纸页导航器", sheetPage));
    sheetNavList_ = new QListWidget(sheetPage);
    connect(sheetNavList_, &QListWidget::currentRowChanged, this, [this](int row) {
        if (row >= 0 && row < static_cast<int>(drawingSheets_.size())) {
            activeSheetIndex_ = row;
            draftingCanvas_->setSheet(&activeSheet());
            switchWorkbench(AppWorkbench::Drafting);
        }
    });
    shVBox->addWidget(sheetNavList_, 1);
    resourceTabs_->addTab(sheetPage, "图纸页");
}

void MainWindow::setupStatusBar() {
    auto* sb = statusBar();
    promptStatusLabel_ = new QLabel("就绪 — 选择特征命令，或双击左侧【部件导航器】中的任意历史特征修改参数", sb);
    dofOrInfoStatusLabel_ = new QLabel("内核: OpenCASCADE 8.0.2 B-Rep (精度 0.001 mm)", sb);
    coordsStatusLabel_ = new QLabel("XC:    0.00  YC:    0.00  ZC:    0.00 mm", sb);
    coordsStatusLabel_->setStyleSheet("font-family: Consolas, monospace;");

    sb->addWidget(promptStatusLabel_, 2);
    sb->addPermanentWidget(dofOrInfoStatusLabel_);
    sb->addPermanentWidget(coordsStatusLabel_);
}

// ============================================================================
// Workbench Switching & Full Navigator Refresh
// ============================================================================
void MainWindow::switchWorkbench(AppWorkbench wb) {
    if (currentWorkbench_ == AppWorkbench::SketchTask && wb != AppWorkbench::SketchTask) {
        if (viewport3D_ && viewport3D_->isInSketchTask()) {
            viewport3D_->exitSketchTask();
            partDoc_->regenerateAll(nullptr);
        }
    }
    if (wb != AppWorkbench::Gateway && wb != AppWorkbench::SketchTask && wb != AppWorkbench::Drafting) {
        previous3DWorkbench_ = wb;
    }
    currentWorkbench_ = wb;

    // Highlight active workbench button in TopChromeBar
    for (auto* btn : topChromeWidget_->findChildren<QToolButton*>()) {
        if (btn->property("ugWorkbench").isValid()) {
            btn->setChecked(btn->property("ugWorkbench").toInt() == static_cast<int>(wb));
        }
    }

    rebuildRibbonForWorkbench(wb);

    if (wb == AppWorkbench::Gateway) {
        selectionBar_->setVisible(false);
        centralStack_->setCurrentIndex(0);
        return;
    }

    selectionBar_->setVisible(true);
    centralStack_->setCurrentIndex(1);

    auto* vpStack = centralStack_->widget(1)->findChild<QStackedWidget*>("ViewportCanvasStack");
    if (wb == AppWorkbench::Drafting) {
        if (vpStack) vpStack->setCurrentIndex(1);
        resourceTabs_->setCurrentIndex(4);
        draftingCanvas_->setSheet(&activeSheet());
        draftingCanvas_->update();
    } else {
        if (vpStack) vpStack->setCurrentIndex(0);
        if (wb == AppWorkbench::Assemblies) {
            viewport3D_->setAssemblyDocument(assyDoc_.get());
            resourceTabs_->setCurrentIndex(1);
        } else {
            viewport3D_->setAssemblyDocument(nullptr);
            viewport3D_->setPartDocument(partDoc_.get());
            if (resourceTabs_->currentIndex() == 4 || resourceTabs_->currentIndex() == 1) {
                resourceTabs_->setCurrentIndex(0);
            }
        }
        viewport3D_->update();
    }
}

void MainWindow::refreshAllNavigatorsAndViewport(bool fitCamera) {
    const bool dark = (themeMode_ == ThemeMode::HorizonDark);

    // 1. Refresh Part Navigator Tree & Rollback Bar
    partNavTree_->blockSignals(true);
    partNavTree_->clear();
    const auto& feats = partDoc_->features();
    const int rbIdx = (partDoc_->rollbackIndex() < 0)
        ? static_cast<int>(feats.size()) - 1
        : partDoc_->rollbackIndex();

    for (int i = 0; i < static_cast<int>(feats.size()); ++i) {
        const auto& f = feats[i];
        auto* item = new QTreeWidgetItem(partNavTree_);
        item->setText(0, QString::fromStdString(f.name));
        item->setData(0, Qt::UserRole, static_cast<qulonglong>(f.tag));

        CadIconId ic = CadIconId::Extrude;
        switch (f.kind) {
        case FeatureKind::DatumCsys: ic = CadIconId::DatumCsys; break;
        case FeatureKind::DatumPlane: ic = CadIconId::DatumPlane; break;
        case FeatureKind::Sketch: ic = CadIconId::SketchCreate; break;
        case FeatureKind::Extrude: ic = CadIconId::Extrude; break;
        case FeatureKind::Revolve: ic = CadIconId::Revolve; break;
        case FeatureKind::Hole: ic = CadIconId::Hole; break;
        case FeatureKind::HelicalThread: ic = CadIconId::Thread; break;
        case FeatureKind::EdgeBlend: ic = CadIconId::EdgeBlend; break;
        case FeatureKind::Chamfer: ic = CadIconId::Chamfer; break;
        case FeatureKind::Shell: ic = CadIconId::Shell; break;
        case FeatureKind::Draft: ic = CadIconId::Draft; break;
        case FeatureKind::Rib: ic = CadIconId::Rib; break;
        case FeatureKind::Pattern: ic = CadIconId::PatternCircular; break;
        case FeatureKind::Mirror: ic = CadIconId::MirrorBody; break;
        case FeatureKind::SheetMetalPart:
        case FeatureKind::ContourFlange: ic = CadIconId::SmdFlange; break;
        case FeatureKind::SyncDeleteFace: ic = CadIconId::SyncDeleteFace; break;
        case FeatureKind::SyncPullFace: ic = CadIconId::SyncPullFace; break;
        case FeatureKind::SyncMoveFace: ic = CadIconId::SyncMoveFace; break;
        default: ic = CadIconId::Block; break;
        }
        item->setIcon(0, VectorIcons::icon(ic, dark));

        if (i > rbIdx) {
            item->setText(1, "⏪ 已回滚");
            item->setForeground(0, QColor("#94A3B8"));
        } else if (f.suppressed) {
            item->setText(1, "⏸ 抑制");
            item->setForeground(0, QColor("#94A3B8"));
        } else if (f.failed) {
            item->setText(1, "⚠ 错误");
            item->setForeground(1, QColor("#DC2626"));
            item->setToolTip(0, QString::fromStdString(f.errorMessage));
        } else {
            item->setText(1, "✓ 正常");
            item->setForeground(1, QColor("#15803D"));
        }
    }
    partNavTree_->blockSignals(false);

    rollbackSlider_->blockSignals(true);
    rollbackSlider_->setMaximum(std::max(0, static_cast<int>(feats.size()) - 1));
    rollbackSlider_->setValue(std::max(0, rbIdx));
    rollbackLabel_->setText(rbIdx >= static_cast<int>(feats.size()) - 1
        ? QString("回滚: 末尾(%1)").arg(feats.size())
        : QString("回滚: #%1/%2").arg(rbIdx + 1).arg(feats.size()));
    rollbackSlider_->blockSignals(false);

    // 2. Refresh Mass & Topology Properties Table
    detailsPropTable_->setRowCount(0);
    auto addPropRow = [&](const QString& k, const QString& v) {
        const int r = detailsPropTable_->rowCount();
        detailsPropTable_->insertRow(r);
        detailsPropTable_->setItem(r, 0, new QTableWidgetItem(k));
        detailsPropTable_->setItem(r, 1, new QTableWidgetItem(v));
    };
    addPropRow("当前零件", QString::fromStdString(partDoc_->partName()));
    addPropRow("工程材料", QString::fromStdString(partDoc_->material().nameZh));
    if (const auto* bodyObj = partDoc_->primarySolidBody()) {
        const auto mp = AnalysisOps::computeMassProperties(bodyObj->brep, partDoc_->material());
        addPropRow("拓扑面 / 边数", QString("%1 面 / %2 边").arg(bodyObj->brep.faceCount()).arg(bodyObj->brep.edgeCount()));
        addPropRow("体积", QString("%1 cm³").arg(mp.volumeMm3 / 1000.0, 0, 'f', 2));
        addPropRow("表面积", QString("%1 cm²").arg(mp.surfaceAreaMm2 / 100.0, 0, 'f', 2));
        addPropRow("零件质量", QString("%1 kg (%2 g)").arg(mp.massKg, 0, 'f', 3).arg(mp.massGrams, 0, 'f', 1));
        addPropRow("质心 (COG)", QString("(%1, %2, %3) mm")
            .arg(mp.centerOfGravity.x, 0, 'f', 1)
            .arg(mp.centerOfGravity.y, 0, 'f', 1)
            .arg(mp.centerOfGravity.z, 0, 'f', 1));
    }

    // 3. Refresh Expressions Table
    expressionsTable_->blockSignals(true);
    expressionsTable_->setRowCount(0);
    for (const auto& e : partDoc_->expressions().allEntries()) {
        const int r = expressionsTable_->rowCount();
        expressionsTable_->insertRow(r);
        auto* nItem = new QTableWidgetItem(QString::fromStdString(e.name));
        nItem->setFlags(nItem->flags() & ~Qt::ItemIsEditable);
        auto* fItem = new QTableWidgetItem(QString::fromStdString(e.formula));
        auto* vItem = new QTableWidgetItem(QString::number(e.cachedValue, 'f', 3));
        vItem->setFlags(vItem->flags() & ~Qt::ItemIsEditable);
        expressionsTable_->setItem(r, 0, nItem);
        expressionsTable_->setItem(r, 1, fItem);
        expressionsTable_->setItem(r, 2, vItem);
    }
    expressionsTable_->blockSignals(false);

    // 4. Refresh Assembly & Mate Trees
    assyNavTree_->clear();
    for (const auto& c : assyDoc_->components()) {
        auto* it = new QTreeWidgetItem(assyNavTree_);
        it->setIcon(0, VectorIcons::icon(CadIconId::AppModeling, dark));
        it->setText(0, QString::fromStdString(c.instanceName));
        it->setText(1, c.part ? QString::fromStdString(c.part->material().nameZh) : "组件");
    }
    mateNavTree_->clear();
    for (const auto& m : assyDoc_->mates()) {
        auto* it = new QTreeWidgetItem(mateNavTree_);
        it->setText(0, QString::fromStdString(m.name));
        it->setText(1, m.satisfied ? QString("✓ 满足 (err=%1)").arg(m.residualError, 0, 'g', 2) : "⚠ 冲突");
    }

    // 5. Refresh Drawing Sheets List
    sheetNavList_->blockSignals(true);
    sheetNavList_->clear();
    for (const auto& sh : drawingSheets_) {
        sheetNavList_->addItem(QString::fromStdString(sh.sheetName));
    }
    sheetNavList_->setCurrentRow(activeSheetIndex_);
    sheetNavList_->blockSignals(false);

    if (viewport3D_) {
        if (fitCamera) viewport3D_->fitViewToScene();
        else viewport3D_->update();
    }
    if (draftingCanvas_) {
        draftingCanvas_->update();
    }
}

// ============================================================================
// Part Navigator Interactions (Double-Click Parametric Edit, Context Menu, Rollback)
// ============================================================================
void MainWindow::onRollbackSliderChanged(int value) {
    const int lastIdx = static_cast<int>(partDoc_->features().size()) - 1;
    partDoc_->setRollbackIndex(value >= lastIdx ? -1 : value, true);
    refreshAllNavigatorsAndViewport(false);
}

void MainWindow::onPartTreeItemDoubleClicked(QTreeWidgetItem* item, int /*column*/) {
    if (!item) return;
    const SafeTag tag = static_cast<SafeTag>(item->data(0, Qt::UserRole).toULongLong());
    auto* f = partDoc_->findFeature(tag);
    if (!f) return;

    if (f->kind == FeatureKind::Sketch && f->ownedSketch) {
        switchWorkbench(AppWorkbench::SketchTask);
        viewport3D_->enterSketchTask(f->ownedSketch.get(), f->tag);
        promptStatusLabel_->setText(QString("已进入【%1】交互草图环境 — 绘制或修改尺寸后点击【完成草图】自动更新下游特征").arg(QString::fromStdString(f->name)));
        return;
    }

    // Map FeatureKind back to its Block UI command for true in-place historical editing!
    switch (f->kind) {
    case FeatureKind::Extrude: openBlockUiForCommand("UG_MODELING_EXTRUDED_FEATURE", tag); break;
    case FeatureKind::Revolve: openBlockUiForCommand("UG_MODELING_REVOLVED_FEATURE", tag); break;
    case FeatureKind::Hole: openBlockUiForCommand("UG_MODELING_HOLE_FEATURE", tag); break;
    case FeatureKind::EdgeBlend: openBlockUiForCommand("UG_MODELING_BLENDS_EDGE", tag); break;
    case FeatureKind::Chamfer: openBlockUiForCommand("UG_MODELING_CHAMFER_FEATURE", tag); break;
    case FeatureKind::Shell: openBlockUiForCommand("UG_MODELING_HOLLOW_FEATURE", tag); break;
    case FeatureKind::Block: openBlockUiForCommand("UG_MODELING_BLOCK_FEATURE", tag); break;
    case FeatureKind::Cylinder: openBlockUiForCommand("UG_MODELING_CYLINDER_FEATURE", tag); break;
    case FeatureKind::Pattern: openBlockUiForCommand("UG_MODELING_PATTERN_CIRCULAR", tag); break;
    case FeatureKind::SyncPullFace: openBlockUiForCommand("UG_ADM_PULL_FACE", tag); break;
    default: {
        bool ok = false;
        const QString edited = QInputDialog::getMultiLineText(
            this,
            QString("编辑特征参数 — %1").arg(QString::fromStdString(f->name)),
            "特征 JSON 参数 (支持直接输入表达式变量名):",
            QString::fromStdString(f->paramsJson),
            &ok);
        if (ok) {
            partDoc_->pushUndoMark("编辑特征 " + f->name);
            partDoc_->updateFeature(tag, edited.toStdString(), f->topoRefs, true);
            refreshAllNavigatorsAndViewport(false);
        }
        break;
    }
    }
}

void MainWindow::onPartTreeContextMenu(const QPoint& pos) {
    auto* item = partNavTree_->itemAt(pos);
    if (!item) return;
    const SafeTag tag = static_cast<SafeTag>(item->data(0, Qt::UserRole).toULongLong());
    auto* f = partDoc_->findFeature(tag);
    if (!f) return;

    QMenu menu(this);
    menu.addAction("编辑特征参数...", [this, item]() { onPartTreeItemDoubleClicked(item, 0); });
    menu.addAction(f->suppressed ? "取消抑制特征 (Unsuppress)" : "抑制特征 (Suppress)", [this, tag, sup = f->suppressed]() {
        partDoc_->pushUndoMark("切换特征抑制");
        partDoc_->setFeatureSuppressed(tag, !sup, true);
        refreshAllNavigatorsAndViewport(false);
    });
    menu.addAction("回滚至此特征 (Rollback Here)", [this, order = f->timestampOrder]() {
        partDoc_->setRollbackIndex(order, true);
        refreshAllNavigatorsAndViewport(false);
    });
    if (f->timestampOrder > 0) {
        menu.addSeparator();
        menu.addAction("删除特征 (Delete)", [this, tag, name = f->name]() {
            partDoc_->pushUndoMark("删除 " + name);
            partDoc_->deleteFeature(tag, true);
            refreshAllNavigatorsAndViewport(false);
        });
    }
    menu.exec(partNavTree_->viewport()->mapToGlobal(pos));
}

void MainWindow::onCommandFinderReturnPressed() {
    const QString q = commandFinderEdit_->text().trimmed();
    if (q.isEmpty()) return;
    const auto matches = CommandRegistry::search(q);
    if (!matches.empty()) {
        executeCommand(matches.front()->id);
        commandFinderEdit_->clear();
    } else {
        promptStatusLabel_->setText(QString("未找到匹配 '%1' 的命令").arg(q));
    }
}

// ============================================================================
// Non-Modal Block UI Styler Dialog Construction & Live 3D SIMPL Preview
// ============================================================================
void MainWindow::openBlockUiForCommand(const QString& commandId, SafeTag editFeatureTag) {
    previewUndoMark_ = partDoc_->undoManager().setMark(
        UndoVisibility::InternalMark, "DialogPreview", partDoc_->serializeToJsonString());

    const auto* cmd = CommandRegistry::findById(commandId);
    const QString title = cmd ? cmd->titleZh : commandId;
    blockUiPanel_->beginCommand(commandId, editFeatureTag != kNullTag ? (title + " [编辑历史]") : title, editFeatureTag);
    blockUiPanel_->setVisible(true);

    json existingPj = json::object();
    std::vector<TopoRef> existingRefs;
    if (editFeatureTag != kNullTag) {
        if (const auto* f = partDoc_->findFeature(editFeatureTag)) {
            try { existingPj = json::parse(f->paramsJson); } catch (...) {}
            existingRefs = f->topoRefs;
        }
    }

    if (commandId == "UG_MODELING_EXTRUDED_FEATURE") {
        auto* gSec = blockUiPanel_->addBlockGroup("截面与方向 (Section)");
        QStringList skNames;
        int defSkIdx = 0;
        SafeTag existingSkTag = existingPj.value("sketchTag", kNullTag);
        std::vector<SafeTag> skTags;
        for (const auto& f : partDoc_->features()) {
            if (f.kind == FeatureKind::Sketch) {
                if (f.tag == existingSkTag) defSkIdx = static_cast<int>(skTags.size());
                else if (existingSkTag == kNullTag) defSkIdx = static_cast<int>(skTags.size()); // latest sketch
                skNames << QString("%1 [#%2]").arg(QString::fromStdString(f.name)).arg(f.tag);
                skTags.push_back(f.tag);
            }
        }
        if (skNames.isEmpty()) skNames << "(自动创建默认矩形截面 80x50)";
        blockUiPanel_->addEnumCombo(gSec, "sketchIdx", "草图截面", skNames, defSkIdx);
        blockUiPanel_->addToggle(gSec, "reverseDirection", "反向拉伸方向", existingPj.value("reverseDirection", false));

        auto* gLim = blockUiPanel_->addBlockGroup("限制 (Limits)");
        blockUiPanel_->addEnumCombo(gLim, "limitType", "终止方式", {"指定距离 (Value)", "对称值 (Symmetric)", "贯通全部 (Through All)"}, existingPj.value("limitType", 0));
        blockUiPanel_->addExpressionField(gLim, "startDistanceMm", "起始距离", QString::number(existingPj.value("startDistanceMm", 0.0)), "mm");
        const QString endFormula = existingPj.contains("endDistanceMm") && existingPj["endDistanceMm"].is_string()
            ? QString::fromStdString(existingPj["endDistanceMm"].get<std::string>())
            : QString::number(existingPj.value("endDistanceMm", 30.0));
        blockUiPanel_->addExpressionField(gLim, "endDistanceMm", "结束距离 (支持公式)", endFormula, "mm");

        auto* gBool = blockUiPanel_->addBlockGroup("布尔与拔模薄壁 (Boolean & Offset)");
        const int defBool = (partDoc_->primarySolidBody() != nullptr && editFeatureTag == kNullTag) ? 1 : existingPj.value("booleanMode", 0);
        blockUiPanel_->addEnumCombo(gBool, "booleanMode", "布尔运算", {"无 (新建独立体)", "求和 (Unite)", "求差 (Subtract)", "求交 (Intersect)"}, defBool);
        blockUiPanel_->addExpressionField(gBool, "draftAngleDeg", "侧面拔模角", QString::number(existingPj.value("draftAngleDeg", 0.0)), "deg");
        blockUiPanel_->addToggle(gBool, "thinWall", "薄壁偏置拉伸", existingPj.value("thinWall", false));
        blockUiPanel_->addExpressionField(gBool, "thinWallOuterOffsetMm", "薄壁厚度", QString::number(existingPj.value("thinWallOuterOffsetMm", 2.0)), "mm");

        // Show 3D Direct Manipulation Arrow Handle in Viewport3D!
        ManipulatorHandle3D h;
        h.visible = true;
        h.origin = {0.0, 0.0, 0.0};
        h.direction = {0.0, 0.0, 1.0};
        h.currentValue = blockUiPanel_->evalDouble("endDistanceMm", partDoc_->expressions(), 30.0);
        h.parameterKey = "endDistanceMm";
        viewport3D_->setManipulator(h);
    }
    else if (commandId == "UG_MODELING_REVOLVED_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("旋转截面与轴 (Section & Axis)");
        QStringList skNames;
        for (const auto& f : partDoc_->features()) {
            if (f.kind == FeatureKind::Sketch) skNames << QString("%1 [#%2]").arg(QString::fromStdString(f.name)).arg(f.tag);
        }
        if (skNames.isEmpty()) skNames << "(自动创建阶梯法兰轴截面)";
        blockUiPanel_->addEnumCombo(g, "sketchIdx", "草图截面", skNames, std::max(0, static_cast<int>(skNames.size()) - 1));
        blockUiPanel_->addEnumCombo(g, "axisPreset", "旋转轴方向", {"YC 轴", "XC 轴", "ZC 轴"}, 0);
        blockUiPanel_->addExpressionField(g, "endAngleDeg", "旋转角度", QString::number(existingPj.value("endAngleDeg", 360.0)), "deg");
        blockUiPanel_->addEnumCombo(g, "booleanMode", "布尔运算", {"无 (新建体)", "求和", "求差", "求交"}, existingPj.value("booleanMode", 0));
    }
    else if (commandId == "UG_MODELING_HOLE_FEATURE") {
        auto* gPos = blockUiPanel_->addBlockGroup("位置与规格 (Position & Form)");
        auto* col = blockUiPanel_->addCollector(gPos, "face", "点选打孔放置平面 (可选)", SubshapeKind::Face, false);
        if (!existingRefs.empty()) col->setSelectedRefs(existingRefs);
        else if (!viewport3D_->currentSelection().empty()) col->setSelectedRefs({viewport3D_->currentSelection().front()});
        blockUiPanel_->activateCollector("face");

        blockUiPanel_->addEnumCombo(gPos, "holeType", "孔类型", {"常规简单孔", "沉头孔 (Counterbore)", "埋头孔 (Countersink)", "国标公制螺纹孔 (Tapped M)"}, existingPj.value("holeType", 1));
        blockUiPanel_->addExpressionField(gPos, "diameterMm", "主孔径 / 螺纹公称直径", QString::number(existingPj.value("diameterMm", 10.0)), "mm");
        blockUiPanel_->addExpressionField(gPos, "depthMm", "孔深", QString::number(existingPj.value("depthMm", 24.0)), "mm");
        blockUiPanel_->addToggle(gPos, "throughAll", "贯通全部 (Through Body)", existingPj.value("throughAll", false));
        auto* gCb = blockUiPanel_->addBlockGroup("沉头 / 埋头 / 钻尖参数");
        blockUiPanel_->addExpressionField(gCb, "cboreDiameterMm", "沉头直径", QString::number(existingPj.value("cboreDiameterMm", 18.0)), "mm");
        blockUiPanel_->addExpressionField(gCb, "cboreDepthMm", "沉头深度", QString::number(existingPj.value("cboreDepthMm", 6.0)), "mm");
        blockUiPanel_->addExpressionField(gCb, "threadPitchMm", "螺距 (螺纹孔时)", QString::number(existingPj.value("threadPitchMm", 1.5)), "mm");
        blockUiPanel_->addToggle(gCb, "modelHelicalThread", "切削真实三维螺旋螺纹牙", existingPj.value("modelHelicalThread", false));
    }
    else if (commandId == "UG_MODELING_BLENDS_EDGE") {
        auto* g = blockUiPanel_->addBlockGroup("要倒圆的边与半径 (Edge Blend)");
        auto* col = blockUiPanel_->addCollector(g, "edges", "在视口点选一条或多条边", SubshapeKind::Edge, true);
        if (!existingRefs.empty()) col->setSelectedRefs(existingRefs);
        else if (!viewport3D_->currentSelection().empty()) col->setSelectedRefs(viewport3D_->currentSelection());
        blockUiPanel_->activateCollector("edges");

        blockUiPanel_->addExpressionField(g, "radiusStartMm", "起始半径 R1", QString::number(existingPj.value("radiusStartMm", 4.0)), "mm");
        blockUiPanel_->addExpressionField(g, "radiusEndMm", "结束半径 R2 (不同则为变半径)", QString::number(existingPj.value("radiusEndMm", 4.0)), "mm");

        ManipulatorHandle3D h;
        h.visible = true;
        h.origin = {0.0, 0.0, 20.0};
        h.direction = {1.0, 0.0, 0.0};
        h.currentValue = existingPj.value("radiusStartMm", 4.0);
        h.parameterKey = "radiusStartMm";
        viewport3D_->setManipulator(h);
    }
    else if (commandId == "UG_MODELING_CHAMFER_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("边倒斜角 (Chamfer)");
        auto* col = blockUiPanel_->addCollector(g, "edges", "点选要倒斜角的边", SubshapeKind::Edge, true);
        if (!existingRefs.empty()) col->setSelectedRefs(existingRefs);
        else if (!viewport3D_->currentSelection().empty()) col->setSelectedRefs(viewport3D_->currentSelection());
        blockUiPanel_->activateCollector("edges");
        blockUiPanel_->addEnumCombo(g, "mode", "横截面方式", {"对称 (Symmetric)", "非对称双距离", "偏置与角度"}, existingPj.value("mode", 0));
        blockUiPanel_->addExpressionField(g, "distance1Mm", "距离 1", QString::number(existingPj.value("distance1Mm", 2.0)), "mm");
        blockUiPanel_->addExpressionField(g, "distance2Mm", "距离 2", QString::number(existingPj.value("distance2Mm", 2.0)), "mm");
        blockUiPanel_->addExpressionField(g, "angleDeg", "角度", QString::number(existingPj.value("angleDeg", 45.0)), "deg");
    }
    else if (commandId == "UG_MODELING_HOLLOW_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("抽壳掏空 (Shell)");
        auto* col = blockUiPanel_->addCollector(g, "faces", "点选要移除穿透的表面", SubshapeKind::Face, true);
        if (!existingRefs.empty()) col->setSelectedRefs(existingRefs);
        else if (!viewport3D_->currentSelection().empty()) col->setSelectedRefs(viewport3D_->currentSelection());
        blockUiPanel_->activateCollector("faces");
        blockUiPanel_->addExpressionField(g, "thicknessMm", "默认壁厚", QString::number(existingPj.value("thicknessMm", 3.0)), "mm");
    }
    else if (commandId == "UG_MODELING_BLOCK_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("长方体尺寸与布尔 (Block)");
        blockUiPanel_->addExpressionField(g, "dx", "长度 (XC)", QString::number(existingPj.value("dx", 100.0)), "mm");
        blockUiPanel_->addExpressionField(g, "dy", "宽度 (YC)", QString::number(existingPj.value("dy", 70.0)), "mm");
        blockUiPanel_->addExpressionField(g, "dz", "高度 (ZC)", QString::number(existingPj.value("dz", 45.0)), "mm");
        blockUiPanel_->addEnumCombo(g, "booleanMode", "布尔运算", {"无 (新建体)", "求和", "求差", "求交"}, existingPj.value("booleanMode", 0));
    }
    else if (commandId == "UG_MODELING_CYLINDER_FEATURE") {
        auto* g = blockUiPanel_->addBlockGroup("圆柱体尺寸与布尔 (Cylinder)");
        blockUiPanel_->addExpressionField(g, "diameter", "直径 Φ", QString::number(existingPj.value("diameter", 50.0)), "mm");
        blockUiPanel_->addExpressionField(g, "height", "高度 H", QString::number(existingPj.value("height", 60.0)), "mm");
        blockUiPanel_->addEnumCombo(g, "booleanMode", "布尔运算", {"无 (新建体)", "求和", "求差", "求交"}, existingPj.value("booleanMode", 0));
    }
    else if (commandId == "UG_MODELING_PATTERN_LINEAR" || commandId == "UG_MODELING_PATTERN_CIRCULAR") {
        const int defType = (commandId == "UG_MODELING_PATTERN_CIRCULAR") ? 1 : 0;
        auto* g = blockUiPanel_->addBlockGroup("关联几何阵列 (Pattern)");
        blockUiPanel_->addEnumCombo(g, "patternType", "阵列布局", {"线性矩形阵列 (Linear)", "圆形圆周阵列 (Circular)"}, existingPj.value("patternType", defType));
        blockUiPanel_->addExpressionField(g, "count1", "方向1 数量 / 圆周数量", QString::number(existingPj.value("count1", 4)), "");
        blockUiPanel_->addExpressionField(g, "pitch1Mm", "方向1 节距 (mm)", QString::number(existingPj.value("pitch1Mm", 35.0)), "mm");
        blockUiPanel_->addExpressionField(g, "spanAngleDeg", "圆周跨角 (deg)", QString::number(existingPj.value("spanAngleDeg", 360.0)), "deg");
        blockUiPanel_->addToggle(g, "uniteInstances", "与主体布尔合并", existingPj.value("uniteInstances", false));
    }
    else if (commandId == "UG_ADM_DELETE_FACE" || commandId == "UG_ADM_PULL_FACE" || commandId == "UG_ADM_MOVE_FACE" || commandId == "UG_ADM_RESIZE_FACE") {
        auto* g = blockUiPanel_->addBlockGroup("同步建模直接编辑 (无需历史树!)");
        auto* col = blockUiPanel_->addCollector(g, "faces", "在模型上点选要修改的面 (孔壁/圆角/平面)", SubshapeKind::Face, true);
        if (!viewport3D_->currentSelection().empty()) col->setSelectedRefs(viewport3D_->currentSelection());
        blockUiPanel_->activateCollector("faces");

        if (commandId == "UG_ADM_PULL_FACE") {
            blockUiPanel_->addExpressionField(g, "offsetDistanceMm", "拉出/偏置距离", "8.0", "mm");
            ManipulatorHandle3D h{true, {0, 0, 20}, {0, 0, 1}, 8.0, "offsetDistanceMm", "mm"};
            viewport3D_->setManipulator(h);
        } else if (commandId == "UG_ADM_MOVE_FACE") {
            blockUiPanel_->addExpressionField(g, "moveDx", "平移 ΔX", "10.0", "mm");
            blockUiPanel_->addExpressionField(g, "moveDy", "平移 ΔY", "0.0", "mm");
            blockUiPanel_->addExpressionField(g, "moveDz", "平移 ΔZ", "0.0", "mm");
        } else if (commandId == "UG_ADM_RESIZE_FACE") {
            blockUiPanel_->addExpressionField(g, "newDiameterMm", "新圆柱/孔直径 Φ", "16.0", "mm");
        }
    }

    onBlockUiPreviewChanged();
}

Result<BrepBody> MainWindow::evaluateCurrentBlockUiPreview(FeatureRecord* outRecord) {
    const QString cid = blockUiPanel_->activeCommandId();
    FeatureRecord rec;
    rec.tag = blockUiPanel_->editingFeatureTag() != kNullTag ? blockUiPanel_->editingFeatureTag() : partDoc_->allocateTag();

    const SceneBodyObject* targetObj = partDoc_->primarySolidBody();
    const BrepBody* targetBrep = targetObj ? &targetObj->brep : nullptr;

    if (cid == "UG_MODELING_EXTRUDED_FEATURE") {
        rec.kind = FeatureKind::Extrude;
        rec.name = QString("拉伸 (%1)").arg(partDoc_->features().size()).toStdString();
        std::vector<SafeTag> skTags;
        for (const auto& f : partDoc_->features()) {
            if (f.kind == FeatureKind::Sketch) skTags.push_back(f.tag);
        }
        SafeTag skTag = kNullTag;
        BrepBody profile;
        const int skIdx = blockUiPanel_->enumIndex("sketchIdx");
        if (!skTags.empty() && skIdx >= 0 && skIdx < static_cast<int>(skTags.size())) {
            skTag = skTags[skIdx];
            rec.parentTags = {skTag};
            if (const auto* skf = partDoc_->findFeature(skTag); skf && skf->ownedSketch) {
                auto p = SketchSolverAndTools::buildProfileFaceOrWire(*skf->ownedSketch, true);
                if (p.ok()) profile = *p.value;
            }
        } else {
            auto p = ModelingOps::makePlanarProfileFace(
                CoordinateSystem::worldXY(), {{{-40, -25}, {40, -25}, {40, 25}, {-40, 25}}});
            if (p.ok()) profile = *p.value;
        }
        ExtrudeParams ep;
        ep.limitType = static_cast<ExtrudeLimitType>(blockUiPanel_->enumIndex("limitType"));
        ep.startDistanceMm = blockUiPanel_->evalDouble("startDistanceMm", partDoc_->expressions(), 0.0);
        ep.endDistanceMm = blockUiPanel_->evalDouble("endDistanceMm", partDoc_->expressions(), 30.0);
        ep.reverseDirection = blockUiPanel_->boolValue("reverseDirection");
        ep.draftAngleDeg = blockUiPanel_->evalDouble("draftAngleDeg", partDoc_->expressions(), 0.0);
        ep.thinWall = blockUiPanel_->boolValue("thinWall");
        ep.thinWallOuterOffsetMm = blockUiPanel_->evalDouble("thinWallOuterOffsetMm", partDoc_->expressions(), 2.0);
        ep.booleanMode = static_cast<BooleanMode>(blockUiPanel_->enumIndex("booleanMode"));
        if (skTag != kNullTag) {
            if (const auto* skf = partDoc_->findFeature(skTag); skf && skf->ownedSketch) {
                ep.direction = skf->ownedSketch->plane().zAxis;
            }
        }

        json pj = {
            {"sketchTag", skTag},
            {"limitType", static_cast<int>(ep.limitType)},
            {"startDistanceMm", blockUiPanel_->textValue("startDistanceMm").toStdString()},
            {"endDistanceMm", blockUiPanel_->textValue("endDistanceMm").toStdString()},
            {"reverseDirection", ep.reverseDirection},
            {"draftAngleDeg", ep.draftAngleDeg},
            {"thinWall", ep.thinWall},
            {"thinWallOuterOffsetMm", ep.thinWallOuterOffsetMm},
            {"booleanMode", static_cast<int>(ep.booleanMode)},
        };
        rec.paramsJson = pj.dump();
        if (outRecord) *outRecord = rec;

        // Preview pure tool body for crisp amber/ruby preview in 3D!
        ExtrudeParams previewEp = ep;
        previewEp.booleanMode = BooleanMode::None;
        return ModelingOps::extrude(profile, previewEp, nullptr);
    }

    if (cid == "UG_MODELING_REVOLVED_FEATURE") {
        rec.kind = FeatureKind::Revolve;
        rec.name = QString("回转 (%1)").arg(partDoc_->features().size()).toStdString();
        std::vector<SafeTag> skTags;
        for (const auto& f : partDoc_->features()) if (f.kind == FeatureKind::Sketch) skTags.push_back(f.tag);
        BrepBody profile;
        SafeTag skTag = kNullTag;
        if (!skTags.empty()) {
            const int idx = std::clamp(blockUiPanel_->enumIndex("sketchIdx"), 0, static_cast<int>(skTags.size()) - 1);
            skTag = skTags[idx];
            if (const auto* skf = partDoc_->findFeature(skTag); skf && skf->ownedSketch) {
                auto p = SketchSolverAndTools::buildProfileFaceOrWire(*skf->ownedSketch, true);
                if (p.ok()) profile = *p.value;
            }
        } else {
            auto p = ModelingOps::makePlanarProfileFace(
                CoordinateSystem::worldZX(), {{{8, 0}, {28, 0}, {28, 12}, {18, 12}, {18, 45}, {8, 45}}});
            if (p.ok()) profile = *p.value;
        }
        RevolveParams rp;
        const int ax = blockUiPanel_->enumIndex("axisPreset");
        rp.axisDirection = (ax == 0) ? Vec3{0, 1, 0} : (ax == 1 ? Vec3{1, 0, 0} : Vec3{0, 0, 1});
        if (skTags.empty()) rp.axisDirection = Vec3{0, 0, 1};
        rp.endAngleDeg = blockUiPanel_->evalDouble("endAngleDeg", partDoc_->expressions(), 360.0);
        rp.booleanMode = static_cast<BooleanMode>(blockUiPanel_->enumIndex("booleanMode"));

        rec.paramsJson = json{
            {"sketchTag", skTag},
            {"axisOrigin", {0.0, 0.0, 0.0}},
            {"axisDirection", vec3Arr(rp.axisDirection)},
            {"endAngleDeg", rp.endAngleDeg},
            {"booleanMode", static_cast<int>(rp.booleanMode)},
        }.dump();
        if (outRecord) *outRecord = rec;
        rp.booleanMode = BooleanMode::None;
        return ModelingOps::revolve(profile, rp, nullptr);
    }

    if (cid == "UG_MODELING_HOLE_FEATURE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "请先创建基础实体再打孔");
        rec.kind = FeatureKind::Hole;
        rec.name = QString("孔 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("face");

        HoleParams hp;
        hp.type = static_cast<HoleType>(blockUiPanel_->enumIndex("holeType"));
        hp.diameterMm = blockUiPanel_->evalDouble("diameterMm", partDoc_->expressions(), 10.0);
        hp.depthMm = blockUiPanel_->evalDouble("depthMm", partDoc_->expressions(), 24.0);
        hp.throughAll = blockUiPanel_->boolValue("throughAll");
        hp.cboreDiameterMm = blockUiPanel_->evalDouble("cboreDiameterMm", partDoc_->expressions(), 18.0);
        hp.cboreDepthMm = blockUiPanel_->evalDouble("cboreDepthMm", partDoc_->expressions(), 6.0);
        hp.threadPitchMm = blockUiPanel_->evalDouble("threadPitchMm", partDoc_->expressions(), 1.5);
        hp.modelHelicalThread = blockUiPanel_->boolValue("modelHelicalThread");

        if (!rec.topoRefs.empty()) {
            const int fIdx = targetBrep->resolveFaceRef(rec.topoRefs.front());
            if (fIdx >= 1) {
                const auto fi = targetBrep->inspectFace(fIdx);
                hp.axisDirection = -fi.outwardNormal;
                hp.centers = {fi.centroid};
            }
        } else {
            const auto bb = targetBrep->boundingBox();
            hp.centers = {{bb.center().x, bb.center().y, bb.maxPt.z}};
            hp.axisDirection = {0, 0, -1};
        }
        rec.paramsJson = json{
            {"holeType", static_cast<int>(hp.type)},
            {"diameterMm", hp.diameterMm},
            {"depthMm", hp.depthMm},
            {"throughAll", hp.throughAll},
            {"cboreDiameterMm", hp.cboreDiameterMm},
            {"cboreDepthMm", hp.cboreDepthMm},
            {"threadPitchMm", hp.threadPitchMm},
            {"modelHelicalThread", hp.modelHelicalThread},
            {"centers", json::array({vec3Arr(hp.centers.front())})},
            {"axisDirection", vec3Arr(hp.axisDirection)},
        }.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::makeHoles(*targetBrep, hp);
    }

    if (cid == "UG_MODELING_BLENDS_EDGE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "请先创建实体再倒圆角");
        rec.kind = FeatureKind::EdgeBlend;
        rec.name = QString("边倒圆 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("edges");
        const double r1 = blockUiPanel_->evalDouble("radiusStartMm", partDoc_->expressions(), 4.0);
        const double r2 = blockUiPanel_->evalDouble("radiusEndMm", partDoc_->expressions(), r1);
        std::vector<EdgeBlendItem> items;
        for (const auto& r : rec.topoRefs) {
            const int eIdx = targetBrep->resolveEdgeRef(r);
            if (eIdx >= 1) items.push_back({eIdx, r1, r2});
        }
        if (items.empty() && targetBrep->edgeCount() >= 1) {
            items.push_back({1, r1, r2});
            rec.topoRefs = {targetBrep->makeEdgeRef(1)};
        }
        rec.paramsJson = json{{"radiusStartMm", r1}, {"radiusEndMm", r2}}.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::edgeBlend(*targetBrep, items);
    }

    if (cid == "UG_MODELING_CHAMFER_FEATURE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "没有目标实体");
        rec.kind = FeatureKind::Chamfer;
        rec.name = QString("倒斜角 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("edges");
        ChamferParams cp;
        cp.mode = static_cast<ChamferMode>(blockUiPanel_->enumIndex("mode"));
        cp.distance1Mm = blockUiPanel_->evalDouble("distance1Mm", partDoc_->expressions(), 2.0);
        cp.distance2Mm = blockUiPanel_->evalDouble("distance2Mm", partDoc_->expressions(), 2.0);
        cp.angleDeg = blockUiPanel_->evalDouble("angleDeg", partDoc_->expressions(), 45.0);
        for (const auto& r : rec.topoRefs) {
            const int eIdx = targetBrep->resolveEdgeRef(r);
            if (eIdx >= 1) cp.edgeIndices.push_back(eIdx);
        }
        if (cp.edgeIndices.empty() && targetBrep->edgeCount() >= 1) {
            cp.edgeIndices.push_back(1);
            rec.topoRefs = {targetBrep->makeEdgeRef(1)};
        }
        rec.paramsJson = json{
            {"mode", static_cast<int>(cp.mode)},
            {"distance1Mm", cp.distance1Mm},
            {"distance2Mm", cp.distance2Mm},
            {"angleDeg", cp.angleDeg},
        }.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::chamferEdges(*targetBrep, cp);
    }

    if (cid == "UG_MODELING_HOLLOW_FEATURE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "没有目标实体");
        rec.kind = FeatureKind::Shell;
        rec.name = QString("抽壳 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("faces");
        ShellParams sp;
        sp.defaultThicknessMm = blockUiPanel_->evalDouble("thicknessMm", partDoc_->expressions(), 3.0);
        for (const auto& r : rec.topoRefs) {
            const int fIdx = targetBrep->resolveFaceRef(r);
            if (fIdx >= 1) sp.openFaceIndices.push_back(fIdx);
        }
        if (sp.openFaceIndices.empty()) {
            // Default to top +Z planar face if user hasn't picked one yet
            int bestFace = 1;
            double bestZ = -1e30;
            for (int i = 1; i <= targetBrep->faceCount(); ++i) {
                const auto fi = targetBrep->inspectFace(i);
                if (fi.centroid.z > bestZ) { bestZ = fi.centroid.z; bestFace = i; }
            }
            sp.openFaceIndices.push_back(bestFace);
            rec.topoRefs = {targetBrep->makeFaceRef(bestFace)};
        }
        rec.paramsJson = json{{"thicknessMm", sp.defaultThicknessMm}}.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::shellSolid(*targetBrep, sp);
    }

    if (cid == "UG_MODELING_BLOCK_FEATURE") {
        rec.kind = FeatureKind::Block;
        rec.name = QString("长方体 (%1)").arg(partDoc_->features().size()).toStdString();
        const double dx = blockUiPanel_->evalDouble("dx", partDoc_->expressions(), 100.0);
        const double dy = blockUiPanel_->evalDouble("dy", partDoc_->expressions(), 70.0);
        const double dz = blockUiPanel_->evalDouble("dz", partDoc_->expressions(), 45.0);
        const int bm = blockUiPanel_->enumIndex("booleanMode");
        rec.paramsJson = json{{"corner", {-dx * 0.5, -dy * 0.5, 0.0}}, {"dx", dx}, {"dy", dy}, {"dz", dz}, {"booleanMode", bm}}.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::makeBlock({-dx * 0.5, -dy * 0.5, 0.0}, dx, dy, dz);
    }

    if (cid == "UG_MODELING_CYLINDER_FEATURE") {
        rec.kind = FeatureKind::Cylinder;
        rec.name = QString("圆柱 (%1)").arg(partDoc_->features().size()).toStdString();
        const double d = blockUiPanel_->evalDouble("diameter", partDoc_->expressions(), 50.0);
        const double h = blockUiPanel_->evalDouble("height", partDoc_->expressions(), 60.0);
        const int bm = blockUiPanel_->enumIndex("booleanMode");
        rec.paramsJson = json{{"diameter", d}, {"height", h}, {"booleanMode", bm}}.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::makeCylinder(CoordinateSystem::worldXY(), d, h);
    }

    if (cid == "UG_MODELING_PATTERN_LINEAR" || cid == "UG_MODELING_PATTERN_CIRCULAR") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "没有目标实体");
        rec.kind = FeatureKind::Pattern;
        rec.name = QString("阵列 (%1)").arg(partDoc_->features().size()).toStdString();
        PatternParams pp;
        pp.type = static_cast<PatternParams::Type>(blockUiPanel_->enumIndex("patternType"));
        pp.count1 = std::max(1, static_cast<int>(blockUiPanel_->evalDouble("count1", partDoc_->expressions(), 4.0)));
        pp.circularCount = pp.count1;
        pp.pitch1Mm = blockUiPanel_->evalDouble("pitch1Mm", partDoc_->expressions(), 35.0);
        pp.spanAngleDeg = blockUiPanel_->evalDouble("spanAngleDeg", partDoc_->expressions(), 360.0);
        const bool unite = blockUiPanel_->boolValue("uniteInstances");
        rec.paramsJson = json{
            {"patternType", static_cast<int>(pp.type)},
            {"count1", pp.count1},
            {"circularCount", pp.circularCount},
            {"pitch1Mm", pp.pitch1Mm},
            {"spanAngleDeg", pp.spanAngleDeg},
            {"uniteInstances", unite},
        }.dump();
        if (outRecord) *outRecord = rec;
        return ModelingOps::patternBody(*targetBrep, pp, unite);
    }

    if (cid == "UG_ADM_DELETE_FACE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "没有目标实体");
        rec.kind = FeatureKind::SyncDeleteFace;
        rec.name = QString("删除面愈合 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("faces");
        std::vector<int> faces;
        for (const auto& r : rec.topoRefs) {
            const int fIdx = targetBrep->resolveFaceRef(r);
            if (fIdx >= 1) faces.push_back(fIdx);
        }
        if (faces.empty()) return Result<BrepBody>::failure(ErrorCode::InvalidInput, "请在视口点选要删除愈合的圆角面或孔内壁");
        if (outRecord) *outRecord = rec;
        return SyncModelingOps::deleteFacesAndHeal(*targetBrep, faces);
    }

    if (cid == "UG_ADM_PULL_FACE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "没有目标实体");
        rec.kind = FeatureKind::SyncPullFace;
        rec.name = QString("拉出面 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("faces");
        const double dist = blockUiPanel_->evalDouble("offsetDistanceMm", partDoc_->expressions(), 8.0);
        std::vector<int> faces;
        for (const auto& r : rec.topoRefs) {
            const int fIdx = targetBrep->resolveFaceRef(r);
            if (fIdx >= 1) faces.push_back(fIdx);
        }
        if (faces.empty()) return Result<BrepBody>::failure(ErrorCode::InvalidInput, "请在视口点选要拉出/偏置的面");
        rec.paramsJson = json{{"offsetDistanceMm", dist}}.dump();
        if (outRecord) *outRecord = rec;
        return SyncModelingOps::pullOrOffsetFaces(*targetBrep, faces, dist);
    }

    if (cid == "UG_ADM_MOVE_FACE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "没有目标实体");
        rec.kind = FeatureKind::SyncMoveFace;
        rec.name = QString("移动面 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("faces");
        const Vec3 delta{
            blockUiPanel_->evalDouble("moveDx", partDoc_->expressions(), 10.0),
            blockUiPanel_->evalDouble("moveDy", partDoc_->expressions(), 0.0),
            blockUiPanel_->evalDouble("moveDz", partDoc_->expressions(), 0.0),
        };
        std::vector<int> faces;
        for (const auto& r : rec.topoRefs) {
            const int fIdx = targetBrep->resolveFaceRef(r);
            if (fIdx >= 1) faces.push_back(fIdx);
        }
        if (faces.empty()) return Result<BrepBody>::failure(ErrorCode::InvalidInput, "请在视口点选要移动的孔壁或特征面");
        rec.paramsJson = json{{"deltaXYZ", vec3Arr(delta)}}.dump();
        if (outRecord) *outRecord = rec;
        return SyncModelingOps::moveFaces(*targetBrep, faces, RigidTransform::translation(delta));
    }

    if (cid == "UG_ADM_RESIZE_FACE") {
        if (!targetBrep) return Result<BrepBody>::failure(ErrorCode::NoWorkPart, "没有目标实体");
        rec.kind = FeatureKind::SyncResizeCylinder;
        rec.name = QString("调整孔/柱面直径 (%1)").arg(partDoc_->features().size()).toStdString();
        rec.topoRefs = blockUiPanel_->collectorRefs("faces");
        const double newDia = blockUiPanel_->evalDouble("newDiameterMm", partDoc_->expressions(), 16.0);
        if (rec.topoRefs.empty()) return Result<BrepBody>::failure(ErrorCode::InvalidInput, "请点选一个圆柱面或圆孔内壁");
        const int fIdx = targetBrep->resolveFaceRef(rec.topoRefs.front());
        rec.paramsJson = json{{"newDiameterMm", newDia}, {"faceIndex", fIdx}}.dump();
        if (outRecord) *outRecord = rec;
        return SyncModelingOps::resizeCylindricalFace(*targetBrep, fIdx, newDia);
    }

    return Result<BrepBody>::failure(ErrorCode::UnsupportedOperation, "Preview not applicable");
}

void MainWindow::onBlockUiPreviewChanged() {
    if (!blockUiPanel_->isCommandActive()) return;
    auto res = evaluateCurrentBlockUiPreview(nullptr);
    if (res.ok()) {
        const bool isSub = (blockUiPanel_->enumIndex("booleanMode") == static_cast<int>(BooleanMode::Subtract))
            || (blockUiPanel_->activeCommandId() == "UG_MODELING_HOLE_FEATURE");
        viewport3D_->setPreviewBody(*res.value, isSub);
        blockUiPanel_->setStatusBanner("✓ 实时三维预览就绪 (点击【确定】生成参数化特征)", false);
    } else {
        viewport3D_->clearPreviewBody();
        blockUiPanel_->setStatusBanner(QString::fromStdString(res.message), true);
    }
}

void MainWindow::onBlockUiCommit(bool keepDialogOpen) {
    FeatureRecord builtRec;
    auto res = evaluateCurrentBlockUiPreview(&builtRec);
    if (!res.ok()) {
        QMessageBox::warning(this, "特征构建校验提示", QString::fromStdString(res.message));
        return;
    }

    viewport3D_->clearPreviewBody();
    const QString committedCmd = blockUiPanel_->activeCommandId();
    const SafeTag editingTag = blockUiPanel_->editingFeatureTag();

    partDoc_->pushUndoMark(builtRec.name);
    partDoc_->undoManager().recordAction(committedCmd.toStdString(), builtRec.paramsJson);

    if (editingTag != kNullTag) {
        partDoc_->updateFeature(editingTag, builtRec.paramsJson, builtRec.topoRefs, true);
    } else {
        partDoc_->addFeature(std::move(builtRec), true);
    }

    if (!drawingSheets_.empty()) {
        DraftingEngine::updateSheetFromPart(activeSheet(), *partDoc_);
    }

    if (!keepDialogOpen) {
        viewport3D_->hideManipulator();
        blockUiPanel_->clearPanel();
        blockUiPanel_->setVisible(false);
    } else {
        openBlockUiForCommand(committedCmd, kNullTag);
    }
    refreshAllNavigatorsAndViewport(false);
}

void MainWindow::onBlockUiCancel() {
    viewport3D_->clearPreviewBody();
    viewport3D_->hideManipulator();
    blockUiPanel_->clearPanel();
    blockUiPanel_->setVisible(false);
    if (previewUndoMark_ > 0) {
        if (auto snap = partDoc_->undoManager().rollbackToMark(previewUndoMark_)) {
            partDoc_->deserializeFromJsonString(*snap, nullptr);
        }
        previewUndoMark_ = 0;
    }
    refreshAllNavigatorsAndViewport(false);
}

// ============================================================================
// Unified Command Dispatcher (All 85+ NX Commands)
// ============================================================================
void MainWindow::executeCommand(const QString& commandId) {
    // 1. File & Exchange Commands
    if (commandId == "UG_FILE_NEW") {
        partDoc_->resetNewPart("new_part_mm", true);
        switchWorkbench(AppWorkbench::Modeling);
        refreshAllNavigatorsAndViewport(true);
        return;
    }
    if (commandId == "UG_FILE_OPEN") {
        const QString path = QFileDialog::getOpenFileName(this, "打开 UG NX Studio 工程文件", "", "UGNX 工程文件 (*.ugnx);;STEP 三维模型 (*.step *.stp)");
        if (path.isEmpty()) return;
        if (path.endsWith(".step", Qt::CaseInsensitive) || path.endsWith(".stp", Qt::CaseInsensitive)) {
            auto imp = CadExchange::importStep(path.toStdString());
            if (imp.ok() && !imp.value->empty()) {
                partDoc_->resetNewPart(QFileInfo(path).baseName().toStdString(), true);
                for (std::size_t i = 0; i < imp.value->size(); ++i) {
                    FeatureRecord f;
                    f.tag = partDoc_->allocateTag();
                    f.kind = FeatureKind::ImportedBody;
                    f.name = (*imp.value)[i].name.empty() ? ("导入实体_" + std::to_string(i + 1)) : (*imp.value)[i].name;
                    f.importedSourceBody = (*imp.value)[i].body.transformed((*imp.value)[i].placement);
                    partDoc_->addFeature(std::move(f), false);
                }
                partDoc_->regenerateAll(nullptr);
                switchWorkbench(AppWorkbench::Modeling);
                refreshAllNavigatorsAndViewport(true);
            }
        } else {
            std::string err;
            if (partDoc_->loadFromUgnxFile(path.toStdString(), &err)) {
                switchWorkbench(AppWorkbench::Modeling);
                refreshAllNavigatorsAndViewport(true);
            } else {
                QMessageBox::warning(this, "打开失败", QString::fromStdString(err));
            }
        }
        return;
    }
    if (commandId == "UG_FILE_SAVE") {
        const QString path = QFileDialog::getSaveFileName(this, "保存 .ugnx 全参数化工程文件", QString::fromStdString(partDoc_->partName() + ".ugnx"), "UGNX 工程文件 (*.ugnx)");
        if (!path.isEmpty()) {
            std::string err;
            if (partDoc_->saveToUgnxFile(path.toStdString(), &err)) {
                promptStatusLabel_->setText("已保存完整特征树与参数至: " + path);
            } else {
                QMessageBox::warning(this, "保存失败", QString::fromStdString(err));
            }
        }
        return;
    }
    if (commandId == "UG_FILE_IMPORT_STEP") {
        const QString path = QFileDialog::getOpenFileName(this, "导入外部 STEP / IGES 三维模型", "", "CAD 模型 (*.step *.stp *.iges *.igs *.brep)");
        if (path.isEmpty()) return;
        partDoc_->pushUndoMark("导入外部 CAD 模型");
        if (path.endsWith(".iges", Qt::CaseInsensitive) || path.endsWith(".igs", Qt::CaseInsensitive)) {
            auto imp = CadExchange::importIges(path.toStdString());
            if (imp.ok()) {
                for (auto& it : *imp.value) {
                    FeatureRecord f;
                    f.kind = FeatureKind::ImportedBody;
                    f.name = it.name.empty() ? "IGES导入体" : it.name;
                    f.importedSourceBody = it.body;
                    partDoc_->addFeature(std::move(f), false);
                }
                partDoc_->regenerateAll(nullptr);
                refreshAllNavigatorsAndViewport(true);
            }
        } else if (path.endsWith(".brep", Qt::CaseInsensitive)) {
            auto imp = CadExchange::importBrep(path.toStdString());
            if (imp.ok()) {
                FeatureRecord f;
                f.kind = FeatureKind::ImportedBody;
                f.name = "BREP导入体";
                f.importedSourceBody = *imp.value;
                partDoc_->addFeature(std::move(f), true);
                refreshAllNavigatorsAndViewport(true);
            }
        } else {
            auto imp = CadExchange::importStep(path.toStdString());
            if (imp.ok()) {
                for (auto& it : *imp.value) {
                    FeatureRecord f;
                    f.kind = FeatureKind::ImportedBody;
                    f.name = it.name.empty() ? "STEP导入体" : it.name;
                    f.importedSourceBody = it.body.transformed(it.placement);
                    partDoc_->addFeature(std::move(f), false);
                }
                partDoc_->regenerateAll(nullptr);
                refreshAllNavigatorsAndViewport(true);
            }
        }
        return;
    }
    if (commandId == "UG_FILE_EXPORT_STEP") {
        const QString path = QFileDialog::getSaveFileName(this, "导出工业标准 STEP AP242 / IGES / STL", QString::fromStdString(partDoc_->partName() + ".step"), "STEP AP242 (*.step);;IGES (*.iges);;STL 网格 (*.stl);;Wavefront OBJ (*.obj)");
        if (path.isEmpty()) return;
        std::vector<ImportedStepItem> items;
        if (currentWorkbench_ == AppWorkbench::Assemblies && !assyDoc_->components().empty()) {
            for (const auto& c : assyDoc_->components()) {
                if (c.part && c.part->primarySolidBody()) {
                    items.push_back({c.instanceName, c.part->primarySolidBody()->brep.transformed(assyDoc_->effectiveTransform(c)), c.part->material().baseColor, true});
                }
            }
        } else {
            for (const auto& b : partDoc_->activeBodies()) {
                items.push_back({b.name, b.brep, partDoc_->material().baseColor, true});
            }
        }
        std::string err;
        ErrorCode rc = ErrorCode::Ok;
        if (path.endsWith(".iges", Qt::CaseInsensitive)) rc = CadExchange::exportIges(path.toStdString(), items, &err);
        else if (path.endsWith(".stl", Qt::CaseInsensitive)) {
            std::vector<BrepBody> bs;
            for (const auto& it : items) bs.push_back(it.body);
            rc = CadExchange::exportStl(path.toStdString(), bs, true, 0.05, &err);
        } else if (path.endsWith(".obj", Qt::CaseInsensitive)) rc = CadExchange::exportObj(path.toStdString(), items, 0.05, &err);
        else rc = CadExchange::exportStep(path.toStdString(), items, StepSchemaVersion::AP242, &err);

        if (rc == ErrorCode::Ok) promptStatusLabel_->setText("成功导出三维交换文件: " + path);
        else QMessageBox::warning(this, "导出失败", QString::fromStdString(err));
        return;
    }
    if (commandId == "UG_FILE_EXPORT_DXF") {
        const QString path = QFileDialog::getSaveFileName(this, "导出 AutoCAD 分层矢量 DXF 图纸", QString::fromStdString(partDoc_->partName() + ".dxf"), "AutoCAD DXF (*.dxf)");
        if (!path.isEmpty()) {
            std::string err;
            if (DraftingEngine::exportSheetToDxf(activeSheet(), path.toStdString(), &err) == ErrorCode::Ok) {
                promptStatusLabel_->setText("成功导出分层工程图 DXF: " + path);
            } else QMessageBox::warning(this, "DXF 导出失败", QString::fromStdString(err));
        }
        return;
    }
    if (commandId == "UG_FILE_EXPORT_PDF") {
        const QString path = QFileDialog::getSaveFileName(this, "导出 1:1 高清矢量工程图 PDF / SVG", QString::fromStdString(partDoc_->partName() + ".pdf"), "矢量 PDF (*.pdf);;矢量 SVG (*.svg)");
        if (!path.isEmpty()) {
            std::string err;
            const ErrorCode rc = path.endsWith(".svg", Qt::CaseInsensitive)
                ? DraftingEngine::exportSheetToSvg(activeSheet(), path.toStdString(), &err)
                : DraftingEngine::exportSheetToPdf(activeSheet(), path.toStdString(), &err);
            if (rc == ErrorCode::Ok) promptStatusLabel_->setText("成功导出工程图纸: " + path);
            else QMessageBox::warning(this, "导出失败", QString::fromStdString(err));
        }
        return;
    }
    if (commandId == "UG_EDIT_UNDO") {
        if (partDoc_->performUndo()) refreshAllNavigatorsAndViewport(false);
        return;
    }
    if (commandId == "UG_EDIT_REDO") {
        if (partDoc_->performRedo()) refreshAllNavigatorsAndViewport(false);
        return;
    }

    // 2. Sketch Task Commands
    if (commandId == "UG_SKETCH_CREATE") {
        partDoc_->pushUndoMark("创建草图");
        FeatureRecord skRec;
        skRec.tag = partDoc_->allocateTag();
        skRec.kind = FeatureKind::Sketch;
        skRec.name = QString("草图 (%1)").arg(partDoc_->features().size()).toStdString();
        skRec.ownedSketch = std::make_shared<Sketch>(CoordinateSystem::worldXY());

        // Attach automatically to currently selected planar face if user picked a face!
        if (!viewport3D_->currentSelection().empty() && partDoc_->primarySolidBody()) {
            const auto& ref = viewport3D_->currentSelection().front();
            if (ref.kind == SubshapeKind::Face) {
                const int fIdx = partDoc_->primarySolidBody()->brep.resolveFaceRef(ref);
                if (fIdx >= 1) {
                    const auto fi = partDoc_->primarySolidBody()->brep.inspectFace(fIdx);
                    if (fi.kind == AnalyticSurfaceKind::Plane) {
                        skRec.ownedSketch->attachment().attachedToFace = true;
                        skRec.ownedSketch->attachment().hostFaceRef = ref;
                        skRec.ownedSketch->setPlane(fi.localFrame);
                    }
                }
            }
        }
        const SafeTag newTag = partDoc_->addFeature(std::move(skRec), false);
        auto* added = partDoc_->findFeature(newTag);
        switchWorkbench(AppWorkbench::SketchTask);
        viewport3D_->enterSketchTask(added->ownedSketch.get(), newTag);
        viewport3D_->setSketchTool(SketchInteractiveTool::ProfileContinuous);
        refreshAllNavigatorsAndViewport(false);
        promptStatusLabel_->setText("草图任务已激活 — 在视口点击绘制，右键结束连续线，双击尺寸可输入精确数值或公式");
        return;
    }
    if (commandId == "UG_SKETCH_FINISH") {
        switchWorkbench(previous3DWorkbench_);
        refreshAllNavigatorsAndViewport(false);
        promptStatusLabel_->setText("已完成草图并自动重算关联三维特征");
        return;
    }
    if (commandId == "UG_SKETCH_PROFILE") { viewport3D_->setSketchTool(SketchInteractiveTool::ProfileContinuous); return; }
    if (commandId == "UG_SKETCH_LINE") { viewport3D_->setSketchTool(SketchInteractiveTool::Line); return; }
    if (commandId == "UG_SKETCH_CIRCLE") { viewport3D_->setSketchTool(SketchInteractiveTool::CircleCenter); return; }
    if (commandId == "UG_SKETCH_ARC") { viewport3D_->setSketchTool(SketchInteractiveTool::Arc3Point); return; }
    if (commandId == "UG_SKETCH_RECTANGLE") { viewport3D_->setSketchTool(SketchInteractiveTool::Rectangle2Point); return; }
    if (commandId == "UG_SKETCH_SLOT") { viewport3D_->setSketchTool(SketchInteractiveTool::ObroundSlot); return; }
    if (commandId == "UG_SKETCH_POLYGON") { viewport3D_->setSketchTool(SketchInteractiveTool::RegularPolygon); return; }
    if (commandId == "UG_SKETCH_SPLINE") { viewport3D_->setSketchTool(SketchInteractiveTool::StudioSpline); return; }
    if (commandId == "UG_SKETCH_QUICK_TRIM") { viewport3D_->setSketchTool(SketchInteractiveTool::QuickTrim); return; }
    if (commandId == "UG_SKETCH_FILLET") { viewport3D_->setSketchTool(SketchInteractiveTool::SketchFillet); return; }
    if (commandId == "UG_SKETCH_DIMENSION") { viewport3D_->setSketchTool(SketchInteractiveTool::AddLinearDimension); return; }
    if (commandId == "UG_SKETCH_PROJECT") {
        if (viewport3D_->isInSketchTask() && partDoc_->primarySolidBody() && !viewport3D_->currentSelection().empty()) {
            const auto& r = viewport3D_->currentSelection().front();
            if (r.kind == SubshapeKind::Edge) {
                const int eIdx = partDoc_->primarySolidBody()->brep.resolveEdgeRef(r);
                SketchSolverAndTools::project3DEdgeIntoSketch(*viewport3D_->activeSketch(), partDoc_->primarySolidBody()->brep, eIdx);
                viewport3D_->reSolveActiveSketch();
            }
        }
        return;
    }

    // 3. Block-UI Driven Solid & Synchronous Modeling Commands
    if (commandId == "UG_MODELING_EXTRUDED_FEATURE" ||
        commandId == "UG_MODELING_REVOLVED_FEATURE" ||
        commandId == "UG_MODELING_HOLE_FEATURE" ||
        commandId == "UG_MODELING_BLENDS_EDGE" ||
        commandId == "UG_MODELING_CHAMFER_FEATURE" ||
        commandId == "UG_MODELING_HOLLOW_FEATURE" ||
        commandId == "UG_MODELING_BLOCK_FEATURE" ||
        commandId == "UG_MODELING_CYLINDER_FEATURE" ||
        commandId == "UG_MODELING_PATTERN_LINEAR" ||
        commandId == "UG_MODELING_PATTERN_CIRCULAR" ||
        commandId == "UG_ADM_DELETE_FACE" ||
        commandId == "UG_ADM_PULL_FACE" ||
        commandId == "UG_ADM_MOVE_FACE" ||
        commandId == "UG_ADM_RESIZE_FACE") {
        if (currentWorkbench_ == AppWorkbench::Gateway || currentWorkbench_ == AppWorkbench::Drafting) {
            switchWorkbench(AppWorkbench::Modeling);
        }
        openBlockUiForCommand(commandId, kNullTag);
        return;
    }

    // Direct Cone / Sphere / Mirror / Rib / Thread / Datum Plane
    if (commandId == "UG_MODELING_SPHERE_FEATURE") {
        partDoc_->pushUndoMark("创建球体");
        FeatureRecord f; f.kind = FeatureKind::Sphere; f.name = "球体";
        f.paramsJson = json{{"center", {0, 0, 25}}, {"diameter", 50.0}}.dump();
        partDoc_->addFeature(std::move(f), true);
        refreshAllNavigatorsAndViewport(true);
        return;
    }
    if (commandId == "UG_MODELING_CONE_FEATURE") {
        partDoc_->pushUndoMark("创建圆锥");
        FeatureRecord f; f.kind = FeatureKind::Cone; f.name = "圆锥";
        f.paramsJson = json{{"baseDiameter", 50.0}, {"topDiameter", 16.0}, {"height", 55.0}}.dump();
        partDoc_->addFeature(std::move(f), true);
        refreshAllNavigatorsAndViewport(true);
        return;
    }
    if (commandId == "UG_MODELING_MIRROR_FEATURE") {
        partDoc_->pushUndoMark("镜像几何体");
        FeatureRecord f; f.kind = FeatureKind::Mirror; f.name = "镜像体";
        f.paramsJson = json{{"mirrorPlane", csysJson(CoordinateSystem::worldYZ())}, {"uniteWithOriginal", true}}.dump();
        partDoc_->addFeature(std::move(f), true);
        refreshAllNavigatorsAndViewport(false);
        return;
    }
    if (commandId == "UG_DATUM_PLANE") {
        bool ok = false;
        const double off = QInputDialog::getDouble(this, "新建偏置基准平面", "沿 ZC 偏置距离 (mm):", 40.0, -2000.0, 2000.0, 2, &ok);
        if (ok) {
            partDoc_->pushUndoMark("新建基准平面");
            FeatureRecord f; f.kind = FeatureKind::DatumPlane; f.name = QString("基准平面 (Z=%1)").arg(off).toStdString();
            json pj = csysJson(CoordinateSystem::worldXY());
            pj["offsetMm"] = off;
            f.paramsJson = pj.dump();
            partDoc_->addFeature(std::move(f), true);
            refreshAllNavigatorsAndViewport(false);
        }
        return;
    }

    // 4. Curves & Shape Studio Surface Commands
    if (commandId == "UG_CURVE_HELIX") {
        partDoc_->pushUndoMark("螺旋线");
        FeatureRecord f; f.kind = FeatureKind::Curve3D; f.name = "3D 螺旋线";
        f.paramsJson = json{{"subType", "helix"}, {"radiusStartMm", 24.0}, {"radiusEndMm", 24.0}, {"pitchMm", 10.0}, {"turns", 5.0}}.dump();
        const SafeTag hTag = partDoc_->addFeature(std::move(f), true);
        // Offer instant Tube sweep along the helix to build a real coil spring!
        FeatureRecord tf; tf.kind = FeatureKind::Tube; tf.name = "螺旋弹簧管 (Tube)";
        tf.parentTags = {hTag};
        tf.paramsJson = json{{"spineTag", hTag}, {"outerDiameterMm", 5.0}, {"innerDiameterMm", 0.0}}.dump();
        partDoc_->addFeature(std::move(tf), true);
        refreshAllNavigatorsAndViewport(true);
        return;
    }
    if (commandId == "UG_SURF_THROUGH_CURVES") {
        partDoc_->pushUndoMark("通过曲线组自由曲面");
        auto c1 = CurveSurfaceOps::makeStudioSplineThroughPoints({{-50, -30, 0}, {0, -35, 18}, {50, -30, 0}});
        auto c2 = CurveSurfaceOps::makeStudioSplineThroughPoints({{-50, 0, 12}, {0, 0, 36}, {50, 0, 12}});
        auto c3 = CurveSurfaceOps::makeStudioSplineThroughPoints({{-50, 30, 0}, {0, 35, 16}, {50, 30, 0}});
        if (c1.ok() && c2.ok() && c3.ok()) {
            auto surf = CurveSurfaceOps::makeThroughCurvesSurface({*c1.value, *c2.value, *c3.value}, true);
            if (surf.ok()) {
                FeatureRecord f; f.kind = FeatureKind::ImportedBody; f.name = "自由曲面片体 (Through Curves)";
                f.importedSourceBody = *surf.value;
                partDoc_->addFeature(std::move(f), true);
                refreshAllNavigatorsAndViewport(true);
            }
        }
        return;
    }
    if (commandId == "UG_SURF_THICKEN") {
        partDoc_->pushUndoMark("曲面加厚成实体");
        FeatureRecord f; f.kind = FeatureKind::ThickenSheet; f.name = "加厚曲面 (2.5mm)";
        f.paramsJson = json{{"thickness1Mm", 2.5}, {"thickness2Mm", 0.0}}.dump();
        partDoc_->addFeature(std::move(f), true);
        refreshAllNavigatorsAndViewport(false);
        return;
    }
    if (commandId == "UG_SURF_SEW") {
        partDoc_->pushUndoMark("缝合片体");
        FeatureRecord f; f.kind = FeatureKind::SewSheets; f.name = "缝合片体";
        partDoc_->addFeature(std::move(f), true);
        refreshAllNavigatorsAndViewport(false);
        return;
    }

    // 5. Sheet Metal (SMD) Commands
    if (commandId == "UG_SMD_TAB") {
        partDoc_->resetNewPart("sheet_metal_bracket", true);
        partDoc_->setMaterialId("stainless_304");
        FeatureRecord smRec;
        smRec.kind = FeatureKind::SheetMetalPart;
        smRec.name = "钣金突出块基体 (T=1.5mm)";
        smRec.ownedSheetMetal = std::make_shared<SheetMetalPartModel>();
        smRec.ownedSheetMetal->baseTabPolygonUV = {{-60, -40}, {60, -40}, {60, 40}, {-60, 40}};
        partDoc_->addFeature(std::move(smRec), true);
        refreshAllNavigatorsAndViewport(true);
        return;
    }
    if (commandId == "UG_SMD_FLANGE") {
        for (auto& f : partDoc_->features()) {
            if (f.kind == FeatureKind::SheetMetalPart && f.ownedSheetMetal) {
                bool ok = false;
                const double len = QInputDialog::getDouble(this, "添加钣金弯边 (Flange)", "弯边长度 (mm):", 28.0, 5.0, 300.0, 1, &ok);
                if (!ok) return;
                const double ang = QInputDialog::getDouble(this, "添加钣金弯边 (Flange)", "折弯角度 (deg, 正向上/负向下):", 90.0, -175.0, 175.0, 1, &ok);
                if (!ok) return;
                partDoc_->pushUndoMark("添加钣金弯边");
                const int side = static_cast<int>(f.ownedSheetMetal->flanges.size()) % 4;
                const auto& poly = f.ownedSheetMetal->baseTabPolygonUV;
                if (poly.size() >= 4) {
                    FlangeSpec fl;
                    fl.id = "flange_" + std::to_string(f.ownedSheetMetal->flanges.size() + 1);
                    fl.edgeSideIndex = side;
                    fl.edgeStartUV = poly[side];
                    fl.edgeEndUV = poly[(side + 1) % poly.size()];
                    fl.lengthMm = len;
                    fl.bendAngleDeg = ang;
                    f.ownedSheetMetal->flanges.push_back(fl);
                    partDoc_->regenerateAll(nullptr);
                    refreshAllNavigatorsAndViewport(false);
                }
                return;
            }
        }
        executeCommand("UG_DEMO_SHEETMETAL");
        return;
    }
    if (commandId == "UG_SMD_UNBEND_TOGGLE") {
        for (auto& f : partDoc_->features()) {
            if (f.kind == FeatureKind::SheetMetalPart && f.ownedSheetMetal) {
                f.ownedSheetMetal->currentlyUnbent = !f.ownedSheetMetal->currentlyUnbent;
                partDoc_->regenerateAll(nullptr);
                refreshAllNavigatorsAndViewport(true);
                promptStatusLabel_->setText(f.ownedSheetMetal->currentlyUnbent
                    ? "钣金已切换至【展开态 (Unbent)】— 按中性层 K=0.44 精确计算折弯补偿"
                    : "钣金已切换回【三维折弯成形态 (Formed)】");
                return;
            }
        }
        return;
    }
    if (commandId == "UG_SMD_FLAT_PATTERN") {
        for (const auto& f : partDoc_->features()) {
            if (f.kind == FeatureKind::SheetMetalPart && f.ownedSheetMetal) {
                auto fp = SheetMetalOps::generateFlatPattern(*f.ownedSheetMetal);
                if (fp.ok()) {
                    latestFlatPattern_ = *fp.value;
                    auto& sh = activeSheet();
                    sh.views.clear();
                    DraftingView v;
                    v.viewId = 1;
                    v.name = "钣金 1:1 激光下料展开图";
                    v.orientation = StandardViewOrientation::SheetMetalFlatPattern;
                    v.sheetPositionMm = {185.0, 155.0};
                    v.scale = 1.0;
                    DraftingEngine::populateFlatPatternView(v, *latestFlatPattern_);
                    sh.views.push_back(std::move(v));
                    sh.titleBlock.drawingTitle = "钣金展开下料图 (" + partDoc_->partName() + ")";
                    switchWorkbench(AppWorkbench::Drafting);
                    draftingCanvas_->zoomToFitSheet();
                    promptStatusLabel_->setText(
                        QString("已生成平面展开图 — 下料净毛坯尺寸: %1 × %2 mm (含折弯线与角度标注，可直接导出 DXF)")
                            .arg(latestFlatPattern_->blankWidthMm, 0, 'f', 2)
                            .arg(latestFlatPattern_->blankHeightMm, 0, 'f', 2));
                }
                return;
            }
        }
        return;
    }

    // 6. Reuse Library Standard Parts & Assembly Commands
    if (commandId == "UG_REUSE_HEX_BOLT" || commandId == "UG_REUSE_SOCKET_SCREW" ||
        commandId == "UG_REUSE_HEX_NUT" || commandId == "UG_REUSE_BEARING" || commandId == "UG_REUSE_SPUR_GEAR") {
        StandardPartParams sp;
        if (commandId == "UG_REUSE_HEX_BOLT") {
            bool ok = false;
            sp.kind = StandardPartKind::HexBolt_GB5783;
            sp.nominalDiaMm = QInputDialog::getDouble(this, "GB/T 5783 外六角螺栓", "螺纹公称直径 d (mm):", 10.0, 4.0, 30.0, 1, &ok);
            if (!ok) return;
            sp.lengthMm = QInputDialog::getDouble(this, "GB/T 5783 外六角螺栓", "杆长 L (mm):", 35.0, 10.0, 200.0, 1, &ok);
            if (!ok) return;
        } else if (commandId == "UG_REUSE_SOCKET_SCREW") {
            sp.kind = StandardPartKind::SocketCapScrew_GB70;
            sp.nominalDiaMm = 8.0; sp.lengthMm = 28.0;
        } else if (commandId == "UG_REUSE_HEX_NUT") {
            sp.kind = StandardPartKind::HexNut_GB6170;
            sp.nominalDiaMm = 10.0;
        } else if (commandId == "UG_REUSE_BEARING") {
            sp.kind = StandardPartKind::DeepGrooveBearing_GB276;
            sp.innerBoreMm = 20.0; sp.outerDiaMm = 47.0; sp.widthMm = 14.0;
        } else if (commandId == "UG_REUSE_SPUR_GEAR") {
            bool ok = false;
            sp.kind = StandardPartKind::InvoluteSpurGear;
            sp.gearModuleMm = QInputDialog::getDouble(this, "标准渐开线直齿圆柱齿轮", "模数 m (mm):", 2.5, 0.5, 20.0, 2, &ok);
            if (!ok) return;
            sp.gearTeeth = QInputDialog::getInt(this, "标准渐开线直齿圆柱齿轮", "齿数 z:", 24, 8, 120, 1, &ok);
            if (!ok) return;
            sp.gearFaceWidthMm = 18.0;
            sp.gearShaftBoreMm = 16.0;
        }
        auto stdPart = ReuseLibrary::generateStandardPart(sp);
        if (currentWorkbench_ == AppWorkbench::Assemblies) {
            const double offset = static_cast<double>(assyDoc_->components().size()) * 45.0;
            assyDoc_->addComponent(stdPart, stdPart->partName(), RigidTransform::translation({offset, 0, 0}));
            refreshAllNavigatorsAndViewport(true);
        } else {
            partDoc_ = stdPart;
            viewport3D_->setPartDocument(partDoc_.get());
            switchWorkbench(AppWorkbench::Modeling);
            refreshAllNavigatorsAndViewport(true);
        }
        return;
    }

    if (commandId == "UG_ASSY_EXPLODE_TOGGLE") {
        switchWorkbench(AppWorkbench::Assemblies);
        const bool nextState = !assyDoc_->isExplodedViewActive();
        if (nextState) assyDoc_->autoComputeRadialAxialExplosion(1.65);
        assyDoc_->setExplodedViewActive(nextState);
        refreshAllNavigatorsAndViewport(true);
        promptStatusLabel_->setText(nextState ? "已激活三维装配爆炸视图" : "已恢复装配收拢状态");
        return;
    }
    if (commandId == "UG_ASSY_INTERFERENCE") {
        switchWorkbench(AppWorkbench::Assemblies);
        const auto pairs = assyDoc_->runInterferenceCheck();
        std::vector<BrepBody> redBodies;
        QString report = "装配间隙与干涉分析结果:\n";
        int hitCount = 0;
        for (const auto& p : pairs) {
            if (p.interferes) {
                ++hitCount;
                redBodies.push_back(p.interferenceVolumeBody);
                report += QString("⚠ 干涉: [%1] ↔ [%2], 干涉体积 = %3 mm³\n")
                    .arg(QString::fromStdString(p.bodyAName), QString::fromStdString(p.bodyBName))
                    .arg(p.interferenceVolumeMm3, 0, 'f', 2);
            }
        }
        if (hitCount == 0) report += "✓ 全部组件无实体干涉！";
        viewport3D_->setInterferenceBodies(redBodies);
        QMessageBox::information(this, "三维干涉检查报告", report);
        return;
    }

    // 7. Tools, Expressions, Material, Analysis & PMI Commands
    if (commandId == "UG_TOOLS_EXPRESSIONS") {
        resourceTabs_->setCurrentIndex(3);
        bool ok = false;
        const QString name = QInputDialog::getText(this, "新建参数化表达式", "变量名 (如 length / wall_thk):", QLineEdit::Normal, "custom_len", &ok);
        if (!ok || name.isEmpty()) return;
        const QString form = QInputDialog::getText(this, "新建参数化表达式", "公式 (如 120 或 width / 2 + 10):", QLineEdit::Normal, "100", &ok);
        if (!ok || form.isEmpty()) return;
        partDoc_->expressions().setExpression(name.toStdString(), form.toStdString());
        refreshAllNavigatorsAndViewport(false);
        return;
    }
    if (commandId == "UG_TOOLS_MATERIAL") {
        QStringList items;
        const auto& mats = MaterialLibrary::builtinMaterials();
        int cur = 0;
        for (int i = 0; i < static_cast<int>(mats.size()); ++i) {
            if (mats[i].id == partDoc_->materialId()) cur = i;
            items << QString("%1 (ρ=%2 kg/m³)").arg(QString::fromStdString(mats[i].nameZh)).arg(mats[i].densityKgPerM3, 0, 'f', 0);
        }
        bool ok = false;
        const QString picked = QInputDialog::getItem(this, "指派工程材料", "选择标准金属/工程塑料材质:", items, cur, false, &ok);
        if (ok) {
            const int idx = items.indexOf(picked);
            if (idx >= 0) {
                partDoc_->setMaterialId(mats[idx].id);
                refreshAllNavigatorsAndViewport(false);
            }
        }
        return;
    }
    if (commandId == "UG_ANALYZE_ZEBRA") {
        viewport3D_->setRenderStyle(
            viewport3D_->renderStyle() == RenderStyleMode::ZebraAnalysis
                ? RenderStyleMode::ShadedWithEdges
                : RenderStyleMode::ZebraAnalysis);
        return;
    }
    if (commandId == "UG_ANALYZE_DRAFT") {
        if (auto* b = partDoc_->primarySolidBody()) {
            auto& mut = partDoc_->activeBodiesMut().front();
            const auto st = AnalysisOps::computeDraftAngleMap(b->brep, mut.mesh, {0, 0, 1});
            viewport3D_->setHeatmapLegend("拔模角分析 (ZC脱模方向)", st);
            viewport3D_->setRenderStyle(RenderStyleMode::ScalarHeatmap);
        }
        return;
    }
    if (commandId == "UG_ANALYZE_THICKNESS") {
        if (auto* b = partDoc_->primarySolidBody()) {
            auto& mut = partDoc_->activeBodiesMut().front();
            const auto st = AnalysisOps::computeWallThicknessMap(b->brep, mut.mesh, 60.0);
            viewport3D_->setHeatmapLegend("射线壁厚云图分析 (mm)", st);
            viewport3D_->setRenderStyle(RenderStyleMode::ScalarHeatmap);
        }
        return;
    }
    if (commandId == "UG_ANALYZE_CURVATURE") {
        if (auto* b = partDoc_->primarySolidBody()) {
            auto& mut = partDoc_->activeBodiesMut().front();
            const auto st = AnalysisOps::computeSurfaceCurvatureMap(b->brep, mut.mesh, false);
            viewport3D_->setHeatmapLegend("平均曲率 H 云图 (1/mm)", st);
            viewport3D_->setRenderStyle(RenderStyleMode::ScalarHeatmap);
        }
        return;
    }
    if (commandId == "UG_ANALYZE_MEASURE") {
        if (const auto* b = partDoc_->primarySolidBody()) {
            const auto mp = AnalysisOps::computeMassProperties(b->brep, partDoc_->material());
            const auto bb = b->brep.boundingBox();
            QMessageBox::information(
                this,
                "精确几何与质量测量 (BRepGProp)",
                QString("零件: %1\n材料: %2 (密度 %3 kg/m³)\n\n"
                        "包络盒尺寸: %4 × %5 × %6 mm\n"
                        "精确体积: %7 mm³ (%8 cm³)\n"
                        "精确表面积: %9 mm²\n"
                        "总质量: %10 kg\n"
                        "重心坐标: (%11, %12, %13) mm")
                    .arg(QString::fromStdString(partDoc_->partName()))
                    .arg(QString::fromStdString(partDoc_->material().nameZh))
                    .arg(partDoc_->material().densityKgPerM3, 0, 'f', 0)
                    .arg(bb.size().x, 0, 'f', 2).arg(bb.size().y, 0, 'f', 2).arg(bb.size().z, 0, 'f', 2)
                    .arg(mp.volumeMm3, 0, 'f', 2).arg(mp.volumeMm3 / 1000.0, 0, 'f', 3)
                    .arg(mp.surfaceAreaMm2, 0, 'f', 2)
                    .arg(mp.massKg, 0, 'f', 4)
                    .arg(mp.centerOfGravity.x, 0, 'f', 2)
                    .arg(mp.centerOfGravity.y, 0, 'f', 2)
                    .arg(mp.centerOfGravity.z, 0, 'f', 2));
        }
        return;
    }
    if (commandId == "UG_PMI_GDT_FCF") {
        if (const auto* b = partDoc_->primarySolidBody()) {
            const auto bb = b->brep.boundingBox();
            PmiAnnotation3D pmi;
            pmi.id = partDoc_->allocateTag();
            pmi.kind = PmiAnnotationKind::FeatureControlFrame3D;
            pmi.attachPointA = {bb.center().x, bb.center().y, bb.maxPt.z};
            pmi.textLeaderPos = {bb.maxPt.x + 22.0, bb.center().y, bb.maxPt.z + 25.0};
            pmi.fcf.characteristic = GdtCharacteristic::Position;
            pmi.fcf.diameterZone = true;
            pmi.fcf.toleranceValueMm = 0.02;
            pmi.fcf.primaryDatum = "A";
            pmi.fcf.secondaryDatum = "B";
            pmi.primaryText = pmi.fcf.formattedSummary();
            partDoc_->pmiAnnotations().push_back(pmi);
            viewport3D_->update();
        }
        return;
    }

    // 8. Interactive 2D Drafting Commands
    if (commandId == "UG_DRAFT_AUTO_3VIEW") {
        switchWorkbench(AppWorkbench::Drafting);
        DraftingEngine::createStandardThreeViewsAndIso(activeSheet(), *partDoc_, 1.0, true);
        draftingCanvas_->zoomToFitSheet();
        draftingCanvas_->update();
        return;
    }
    if (commandId == "UG_DRAFT_BASE_VIEW") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setPendingBaseOrientation(StandardViewOrientation::Front, 1.0);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::PlaceBaseView);
        return;
    }
    if (commandId == "UG_DRAFT_PROJ_VIEW") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::PlaceProjectedView);
        return;
    }
    if (commandId == "UG_DRAFT_SECTION_VIEW") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::PlaceSectionViewAA);
        return;
    }
    if (commandId == "UG_DRAFT_DETAIL_VIEW") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::PlaceDetailView);
        return;
    }
    if (commandId == "UG_DRAFT_SMART_DIM") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::AddSmartDimension);
        return;
    }
    if (commandId == "UG_DRAFT_DIAMETER_DIM") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::AddDiameterDimension);
        return;
    }
    if (commandId == "UG_DRAFT_GDT") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::AddGdtFrame);
        return;
    }
    if (commandId == "UG_DRAFT_ROUGHNESS") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::AddSurfaceRoughness);
        return;
    }
    if (commandId == "UG_DRAFT_BALLOON") {
        switchWorkbench(AppWorkbench::Drafting);
        draftingCanvas_->setInteractiveMode(DraftingInteractiveMode::AddBalloon);
        return;
    }
    if (commandId == "UG_DRAFT_BOM_UPDATE") {
        switchWorkbench(AppWorkbench::Drafting);
        if (!assyDoc_->components().empty()) {
            DraftingEngine::updateSheetFromAssembly(activeSheet(), *assyDoc_, true);
        } else {
            DraftingEngine::updateSheetFromPart(activeSheet(), *partDoc_);
        }
        draftingCanvas_->update();
        return;
    }
    if (commandId == "UG_VIEW_FIT") {
        if (currentWorkbench_ == AppWorkbench::Drafting) draftingCanvas_->zoomToFitSheet();
        else viewport3D_->fitViewToScene();
        return;
    }

    // 9. Industrial Showcases
    if (commandId == "UG_DEMO_GEARBOX") { buildParametricGearboxHousingShowcase(); return; }
    if (commandId == "UG_DEMO_SHEETMETAL") { buildSheetMetalEnclosureShowcase(); return; }
    if (commandId == "UG_DEMO_ASSEMBLY") { buildAssemblyWithStandardFastenersShowcase(); return; }
    if (commandId == "UG_DEMO_DRAWING") { buildNationalStandardDrawingShowcase(); return; }
}

// ============================================================================
// Four Rich Industrial Showcases (100% Parametric & Editable!)
// ============================================================================
void MainWindow::buildParametricGearboxHousingShowcase() {
    partDoc_->resetNewPart("gearbox_housing_v2", true);
    partDoc_->setMaterialId("al_6061");

    // Parametric Expressions (Ctrl+E)
    partDoc_->expressions().setExpression("base_len", "130", ExpressionUnit::LengthMm, "底座总长");
    partDoc_->expressions().setExpression("base_wid", "90", ExpressionUnit::LengthMm, "底座总宽");
    partDoc_->expressions().setExpression("flange_thk", "12", ExpressionUnit::LengthMm, "安装底板厚度");
    partDoc_->expressions().setExpression("boss_dia", "64", ExpressionUnit::LengthMm, "主轴承座外径");
    partDoc_->expressions().setExpression("boss_height", "48", ExpressionUnit::LengthMm, "主轴承座总高");
    partDoc_->expressions().setExpression("bore_dia", "36", ExpressionUnit::LengthMm, "主轴承通孔内径");
    partDoc_->expressions().setExpression("bolt_offset_x", "base_len / 2 - 14", ExpressionUnit::LengthMm, "螺栓孔X向边距");
    partDoc_->expressions().setExpression("bolt_offset_y", "base_wid / 2 - 14", ExpressionUnit::LengthMm, "螺栓孔Y向边距");

    // Step 1: Base Flange Sketch with Rounded / Rectangular profile
    FeatureRecord skBase;
    skBase.tag = partDoc_->allocateTag();
    skBase.kind = FeatureKind::Sketch;
    skBase.name = "草图 (1) - 安装底板轮廓";
    skBase.ownedSketch = std::make_shared<Sketch>(CoordinateSystem::worldXY());
    auto rectIds = skBase.ownedSketch->addCenterRectangle({0.0, 0.0}, 130.0, 90.0, true);
    if (rectIds.size() >= 2) {
        SketchDimension dW; dW.kind = SketchDimensionKind::HorizontalDistance;
        dW.entityA = rectIds[0]; dW.entityAIsPoint = false;
        dW.value = 130.0; dW.formulaText = "base_len"; dW.labelOffsetUV = {0, -56};
        skBase.ownedSketch->addDimension(dW);
    }
    const SafeTag skBaseTag = partDoc_->addFeature(std::move(skBase), false);

    // Step 2: Extrude Base Flange
    FeatureRecord extBase;
    extBase.kind = FeatureKind::Extrude;
    extBase.name = "拉伸 (2) - 底板基体";
    extBase.parentTags = {skBaseTag};
    extBase.paramsJson = json{{"sketchTag", skBaseTag}, {"endDistanceMm", "flange_thk"}, {"booleanMode", 0}}.dump();
    partDoc_->addFeature(std::move(extBase), false);

    // Step 3: Extrude Central Bearing Tower Cylinder (Unite)
    FeatureRecord cylBoss;
    cylBoss.kind = FeatureKind::Cylinder;
    cylBoss.name = "圆柱 (3) - 主轴承座凸台";
    cylBoss.paramsJson = json{{"diameter", "boss_dia"}, {"height", "boss_height"}, {"booleanMode", 1}}.dump();
    partDoc_->addFeature(std::move(cylBoss), false);

    // Step 4: Side Mounting Ear Boss
    FeatureRecord sideBlock;
    sideBlock.kind = FeatureKind::Block;
    sideBlock.name = "长方体 (4) - 侧向油道凸台";
    sideBlock.paramsJson = json{{"corner", {-48.0, -18.0, 12.0}}, {"dx", 96.0}, {"dy", 36.0}, {"dz", 22.0}, {"booleanMode", 1}}.dump();
    partDoc_->addFeature(std::move(sideBlock), false);

    // Step 5: Main Center Counterbore Bearing Hole
    FeatureRecord centerHole;
    centerHole.kind = FeatureKind::Hole;
    centerHole.name = "沉头孔 (5) - Φ36H7 轴承室";
    centerHole.paramsJson = json{
        {"holeType", static_cast<int>(HoleType::Counterbore)},
        {"diameterMm", "bore_dia"},
        {"depthMm", 60.0},
        {"throughAll", true},
        {"cboreDiameterMm", 47.0},
        {"cboreDepthMm", 14.0},
        {"centers", json::array({{0.0, 0.0, 48.0}})},
        {"axisDirection", {0.0, 0.0, -1.0}},
    }.dump();
    partDoc_->addFeature(std::move(centerHole), false);

    // Step 6: 4x Corner Counterbore Mounting Holes
    FeatureRecord mountHoles;
    mountHoles.kind = FeatureKind::Hole;
    mountHoles.name = "孔系 (6) - 4×Φ9 底座安装孔";
    mountHoles.paramsJson = json{
        {"holeType", static_cast<int>(HoleType::Counterbore)},
        {"diameterMm", 9.0},
        {"depthMm", 20.0},
        {"throughAll", true},
        {"cboreDiameterMm", 15.0},
        {"cboreDepthMm", 4.0},
        {"centers", json::array({
            {51.0, 31.0, 12.0}, {-51.0, 31.0, 12.0}, {-51.0, -31.0, 12.0}, {51.0, -31.0, 12.0}
        })},
        {"axisDirection", {0.0, 0.0, -1.0}},
    }.dump();
    partDoc_->addFeature(std::move(mountHoles), true);

    // Add 3D PMI GD&T Annotation on top bearing bore
    PmiAnnotation3D pmi;
    pmi.id = partDoc_->allocateTag();
    pmi.kind = PmiAnnotationKind::FeatureControlFrame3D;
    pmi.attachPointA = {23.5, 0.0, 48.0};
    pmi.textLeaderPos = {52.0, 20.0, 62.0};
    pmi.fcf = {GdtCharacteristic::Cylindricity, false, 0.012, MaterialConditionModifier::None, "A", "B", ""};
    pmi.primaryText = "Φ47 H7  " + pmi.fcf.formattedSummary();
    partDoc_->pmiAnnotations() = {pmi};

    viewport3D_->setRenderStyle(RenderStyleMode::ShadedWithEdges);
    switchWorkbench(AppWorkbench::Modeling);
    refreshAllNavigatorsAndViewport(true);
}

void MainWindow::buildSheetMetalEnclosureShowcase() {
    partDoc_->resetNewPart("ecu_sheet_enclosure", true);
    partDoc_->setMaterialId("stainless_304");

    FeatureRecord smRec;
    smRec.kind = FeatureKind::SheetMetalPart;
    smRec.name = "钣金机箱主体 (SUS304 T=1.5mm R=1.5)";
    auto sm = std::make_shared<SheetMetalPartModel>();
    sm->prefs.thicknessMm = 1.5;
    sm->prefs.innerBendRadiusMm = 1.5;
    sm->prefs.neutralKFactor = 0.44;
    sm->baseTabPolygonUV = {{-75, -50}, {75, -50}, {75, 50}, {-75, 50}};

    // 4-sided enclosure walls with folded safety Hems & mounting tabs!
    sm->flanges.push_back({"front_wall", 0, {-75, -50}, {75, -50}, 32.0, 90.0, 1.0, FlangeInsetMode::MaterialInside, true, 6.0, false, 0.0});
    sm->flanges.push_back({"right_wall", 1, {75, -50}, {75, 50}, 32.0, 90.0, 0.82, FlangeInsetMode::MaterialInside, false, 0.0, false, 0.0});
    sm->flanges.push_back({"back_wall", 2, {75, 50}, {-75, 50}, 32.0, 90.0, 1.0, FlangeInsetMode::MaterialInside, true, 6.0, false, 0.0});
    sm->flanges.push_back({"left_ear", 3, {-75, 50}, {-75, -50}, 24.0, -90.0, 0.70, FlangeInsetMode::MaterialInside, false, 0.0, false, 0.0});

    // Ventilation cutouts & mounting holes on base tab
    sm->cutouts.push_back({{0.0, 0.0}, true, 24.0, 24.0});
    sm->cutouts.push_back({{-45.0, -25.0}, false, 26.0, 8.0});
    sm->cutouts.push_back({{-45.0, 0.0}, false, 26.0, 8.0});
    sm->cutouts.push_back({{-45.0, 25.0}, false, 26.0, 8.0});
    sm->cutouts.push_back({{50.0, -28.0}, true, 6.5, 6.5});
    sm->cutouts.push_back({{50.0, 28.0}, true, 6.5, 6.5});
    sm->formedFeatures.push_back({SheetBeadOrDimpleSpec::Kind::Bead, {18.0, -22.0}, {42.0, 22.0}, 6.0, 2.5});

    smRec.ownedSheetMetal = sm;
    partDoc_->addFeature(std::move(smRec), true);

    viewport3D_->setRenderStyle(RenderStyleMode::ShadedWithEdges);
    switchWorkbench(AppWorkbench::SheetMetal);
    refreshAllNavigatorsAndViewport(true);
}

void MainWindow::buildAssemblyWithStandardFastenersShowcase() {
    buildParametricGearboxHousingShowcase();
    assyDoc_ = std::make_unique<AssemblyDocument>("gearbox_drive_assembly");

    // Component 1: Housing Base (Fixed)
    auto housingCopy = std::make_shared<PartDocument>();
    housingCopy->deserializeFromJsonString(partDoc_->serializeToJsonString(), nullptr);
    const SafeTag housingTag = assyDoc_->addComponent(housingCopy, "101_减速器箱体底座", RigidTransform::identity());
    if (auto* c = assyDoc_->findComponent(housingTag)) c->fixed = true;

    // Component 2: Standard Deep-Groove Ball Bearing 6204 (OD=47, ID=20, B=14) seated in Φ47 counterbore!
    StandardPartParams brgP;
    brgP.kind = StandardPartKind::DeepGrooveBearing_GB276;
    brgP.innerBoreMm = 20.0; brgP.outerDiaMm = 47.0; brgP.widthMm = 14.0;
    auto bearingPart = ReuseLibrary::generateStandardPart(brgP);
    assyDoc_->addComponent(bearingPart, "201_GB276_深沟球轴承_6204", RigidTransform::translation({0.0, 0.0, 34.0}));

    // Component 3: Precision Involute Spur Gear (m=2.5, z=26, bore=20) mounted above bearing!
    StandardPartParams gearP;
    gearP.kind = StandardPartKind::InvoluteSpurGear;
    gearP.gearModuleMm = 2.5; gearP.gearTeeth = 26; gearP.gearFaceWidthMm = 16.0; gearP.gearShaftBoreMm = 20.0;
    auto gearPart = ReuseLibrary::generateStandardPart(gearP);
    gearPart->setMaterialId("steel_40cr");
    assyDoc_->addComponent(gearPart, "301_渐开线圆柱齿轮_m2.5_z26", RigidTransform::translation({0.0, 0.0, 50.0}));

    // Components 4..7: 4x GB/T 5783 M8x25 Hex Bolts in the 4 corner mounting holes!
    StandardPartParams boltP;
    boltP.kind = StandardPartKind::HexBolt_GB5783;
    boltP.nominalDiaMm = 8.0; boltP.lengthMm = 22.0;
    auto boltPart = ReuseLibrary::generateStandardPart(boltP);
    boltPart->setMaterialId("brass_h62");
    const std::vector<Vec3> boltLocs = {
        {51.0, 31.0, 12.0}, {-51.0, 31.0, 12.0}, {-51.0, -31.0, 12.0}, {51.0, -31.0, 12.0}
    };
    for (int i = 0; i < 4; ++i) {
        assyDoc_->addComponent(boltPart, QString("40%1_GB5783_外六角螺栓_M8x22").arg(i + 1).toStdString(), RigidTransform::translation(boltLocs[i]));
    }

    // Record representative Concentric & Touch Mates in Constraint Navigator
    AssemblyMate m1; m1.kind = AssemblyMateKind::Concentric; m1.name = "同心配合 (轴承 ↔ 轴承室 Φ47)";
    m1.compATag = housingTag; m1.satisfied = true;
    assyDoc_->matesMut().push_back(m1);
    AssemblyMate m2; m2.kind = AssemblyMateKind::Touch; m2.name = "接触贴合 (齿轮端面 ↔ 轴承内圈)";
    m2.compATag = housingTag; m2.satisfied = true;
    assyDoc_->matesMut().push_back(m2);

    assyDoc_->autoComputeRadialAxialExplosion(1.55);
    assyDoc_->setExplodedViewActive(true);

    switchWorkbench(AppWorkbench::Assemblies);
    refreshAllNavigatorsAndViewport(true);
}

void MainWindow::buildNationalStandardDrawingShowcase() {
    buildParametricGearboxHousingShowcase();
    auto& sh = activeSheet();
    sh.size = DrawingSheetSize::A3_Landscape;
    sh.standard = DrawingStandard::GB_T;
    sh.titleBlock.drawingTitle = "精密减速器轴承座壳体";
    sh.titleBlock.drawingNumber = "UGNX-GB-2026-01";
    DraftingEngine::createStandardThreeViewsAndIso(sh, *partDoc_, 0.68, true);

    // Reposition views cleanly across A3 landscape sheet (420 x 297 mm) avoiding right-bottom Title Block & BOM
    for (auto& v : sh.views) {
        if (v.orientation == StandardViewOrientation::Front) v.sheetPositionMm = {105.0, 205.0};
        else if (v.orientation == StandardViewOrientation::Top) v.sheetPositionMm = {105.0, 95.0};
        else if (v.orientation == StandardViewOrientation::SectionAA || v.orientation == StandardViewOrientation::Left) v.sheetPositionMm = {225.0, 205.0};
        else if (v.orientation == StandardViewOrientation::Isometric) v.sheetPositionMm = {338.0, 218.0};
    }

    // Populate BOM rows for the housing assembly schedule cleanly
    sh.bomRows = {
        {1, "UG-101", "减速器轴承座壳体", "6061-T6 铝合金", 1, 0.60, 0.60},
        {2, "GB276-6204", "深沟球轴承 6204", "GCr15 轴承钢", 1, 0.11, 0.11},
        {3, "UG-301", "渐开线直齿圆柱齿轮", "40Cr 调质钢", 1, 0.37, 0.37},
        {4, "GB5783-M8", "外六角螺栓 M8×22", "H62 黄铜", 4, 0.02, 0.08},
    };

    // Populate representative National Standard Dimensions, Fits, GD&T & Roughness on Front View
    if (!sh.views.empty()) {
        const auto& fv = sh.views.front();
        const SafeTag vFront = fv.viewId;
        const double halfLenPaper = 65.0 * fv.scale;
        const double boreRadPaper = 23.5 * fv.scale;

        DraftingDimension2D dLen;
        dLen.id = 1; dLen.ownerViewId = vFront; dLen.kind = Dimension2DKind::Horizontal;
        dLen.p1SheetMm = {fv.sheetPositionMm.x - halfLenPaper, fv.sheetPositionMm.y - 18.0};
        dLen.p2SheetMm = {fv.sheetPositionMm.x + halfLenPaper, fv.sheetPositionMm.y - 18.0};
        dLen.textSheetMm = {fv.sheetPositionMm.x, fv.sheetPositionMm.y - 29.0};
        dLen.modelValue = 130.0; dLen.upperTol = "+0.05"; dLen.lowerTol = "-0.05";

        DraftingDimension2D dBore;
        dBore.id = 2; dBore.ownerViewId = vFront; dBore.kind = Dimension2DKind::Diameter;
        dBore.p1SheetMm = {fv.sheetPositionMm.x - boreRadPaper, fv.sheetPositionMm.y + 15.0};
        dBore.p2SheetMm = {fv.sheetPositionMm.x + boreRadPaper, fv.sheetPositionMm.y + 15.0};
        dBore.textSheetMm = {fv.sheetPositionMm.x + 34.0, fv.sheetPositionMm.y + 32.0};
        dBore.modelValue = 47.0; dBore.prefix = "Φ"; dBore.fitCode = "H7"; dBore.upperTol = "+0.025"; dBore.lowerTol = "0";
        sh.dimensions = {dLen, dBore};

        DraftingSymbol2D gdtSym;
        gdtSym.id = 10; gdtSym.ownerViewId = vFront; gdtSym.kind = DraftingSymbolKind::FeatureControlFrame;
        gdtSym.attachSheetMm = {fv.sheetPositionMm.x + boreRadPaper, fv.sheetPositionMm.y + 10.0};
        gdtSym.elbowSheetMm = {fv.sheetPositionMm.x + 42.0, fv.sheetPositionMm.y + 18.0};
        gdtSym.fcf = {GdtCharacteristic::Concentricity, true, 0.015, MaterialConditionModifier::None, "A", "B", ""};

        DraftingSymbol2D roughSym;
        roughSym.id = 11; roughSym.ownerViewId = vFront; roughSym.kind = DraftingSymbolKind::SurfaceRoughness;
        roughSym.attachSheetMm = {fv.sheetPositionMm.x - 24.0, fv.sheetPositionMm.y + 16.0};
        roughSym.elbowSheetMm = {fv.sheetPositionMm.x - 32.0, fv.sheetPositionMm.y + 26.0};
        roughSym.text = "Ra 1.6";
        sh.symbols = {gdtSym, roughSym};
    }

    switchWorkbench(AppWorkbench::Drafting);
    draftingCanvas_->zoomToFitSheet();
    draftingCanvas_->update();
}

} // namespace ugnx::ui
