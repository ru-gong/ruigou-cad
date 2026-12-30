#include "ugnx/ui/about_dialog.h"
#include "ugnx/ui/brand_art.h"
#include "ugnx/core/brand_identity.h"
#include "ugnx/kernel/cad_exchange.h"
#ifdef _WIN32
#include <windows.h>
#endif
#include "ugnx/ui/main_window.h"
#include "ugnx/ui/command_finder.h"
#include "ugnx/ui/ribbon_bar.h"
#include "ugnx/ui/measure_controller.h"
#include "ugnx/ui/ui_design_tokens.h"

#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <Standard_Failure.hxx>
#include <QTemporaryDir>
#include <QStandardPaths>
#include <filesystem>
#include <numbers>

#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <QApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFileInfo>
#include <QFileOpenEvent>
#include <QPointer>
#include <QSaveFile>
#include <QScopeGuard>
#include <QScrollArea>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTimer>
#include <QUrl>
#include <algorithm>
#include <iostream>
#include <nlohmann/json.hpp>
#include <optional>
#include <sstream>
#include <stdexcept>

namespace {
using namespace ugnx;
using namespace ugnx::ui;
using Json = nlohmann::json;

#ifdef Q_OS_MACOS
// macOS may deliver open requests during startup, before MainWindow is ready.
// Dispatch them one at a time because starting an import cancels the previous one.
class FinderOpenFilter final : public QObject {
public:
    explicit FinderOpenFilter(QApplication& app) {
        timer_.setSingleShot(true);
        connect(&timer_, &QTimer::timeout, this, [this] {
            if (!window_ || pending_.isEmpty()) return;
            if (!window_->isImportInProgress() && !QApplication::activeModalWidget()) {
                if (window_->isMinimized()) window_->showNormal();
                window_->raise();
                window_->activateWindow();
                window_->openDocumentPath(pending_.takeFirst());
            }
            if (!pending_.isEmpty()) timer_.start(50);
        });
        app.installEventFilter(this);
    }

    void setWindow(MainWindow& window) {
        window_ = &window;
        if (!pending_.isEmpty()) timer_.start(0);
    }

private:
    bool eventFilter(QObject* watched, QEvent* event) override {
        if (watched != qApp || event->type() != QEvent::FileOpen) return false;
        const auto* request = static_cast<QFileOpenEvent*>(event);
        const auto url = request->url();
        if (!url.isEmpty() && !url.isLocalFile()) return false;
        const auto path = url.isLocalFile() ? url.toLocalFile() : request->file();
        static const QStringList formats{"step", "stp", "iges", "igs", "stl", "obj", "brep"};
        if (!brand::isNativeProjectPath(path.toStdString()) &&
            !formats.contains(QFileInfo(path).suffix(), Qt::CaseInsensitive)) return false;
        pending_.append(path);
        if (window_ && !timer_.isActive()) timer_.start(0);
        event->accept();
        return true;
    }

    QPointer<MainWindow> window_;
    QStringList pending_;
    QTimer timer_;
};
#endif

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

void savePng(const QImage& image, const QString& path) {
    require(!image.isNull(), "Empty capture: " + path.toStdString());
    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly) || !image.save(&file, "PNG") || !file.commit())
        throw std::runtime_error("Cannot save " + path.toStdString() + ": " + file.errorString().toStdString());
}

void trigger(MainWindow& win, const QString& command) {
    require(win.executeCommandHandled(command), "Unhandled capture command: " + command.toStdString());
}

void settleCapture(int ms) {
    QEventLoop loop;
    QTimer::singleShot(ms, &loop, &QEventLoop::quit);
    require(loop.exec(QEventLoop::ExcludeUserInputEvents) == 0, "Capture event loop interrupted");
}

void saveWindow(MainWindow& win, const QDir& dir, const QString& filename, const QString& panel = {}, int settleMs = 150) {
    // Let deferred panel previews, splitter layout and the GL backing store settle.
    if (settleMs > 0) settleCapture(settleMs);
    if (!panel.isEmpty()) {
        require(win.blockUiPanel()->isVisible() && win.blockUiPanel()->activeCommandId() == panel,
                "Expected visible " + panel.toStdString() + " for " + filename.toStdString());
    }
    if (win.viewport3D()->isVisible()) {
        require(win.viewport3D()->isValid(), "OpenGL viewport unavailable for " + filename.toStdString());
        if (panel != "UG_VIEW_SECTION_TOGGLE" && win.viewport3D()->isDynamicSectionEnabled())
            win.viewport3D()->setDynamicSectionEnabled(false);
        // Draw the actual colored faces, embossed solid or zebra stripes underneath the edit handles.
        win.viewport3D()->clearPreviewBody();
        win.viewport3D()->repaint();
    } else {
        win.draftingCanvas()->repaint();
    }
    QImage image = win.grab().toImage();
    require(!image.isNull(), "Empty window capture: " + filename.toStdString());
    const QSize pixels(1600, 960);
    if (image.size() != pixels) image = image.scaled(pixels, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
    savePng(image, dir.filePath(filename));
}

SafeTag feature(PartDocument& part, FeatureKind kind, const std::string& name, const Json& params,
                std::vector<SafeTag> parents = {}, std::vector<TopoRef> faces = {}) {
    FeatureRecord record;
    record.kind = kind;
    record.name = name;
    record.paramsJson = params.dump();
    record.parentTags = std::move(parents);
    record.topoRefs = std::move(faces);
    const auto tag = part.addFeature(std::move(record), false);
    require(tag != kNullTag, "Cannot create " + name);
    return tag;
}

void regenerate(PartDocument& part) {
    std::string error;
    if (part.regenerateAll(&error) != ErrorCode::Ok) throw std::runtime_error(part.partName() + ": " + error);
}

void createCapturePart(MainWindow& win, const std::string& name) {
    const int tab = win.createNewPartTab(name);
    require(tab >= 0 && win.activeDocumentTabIndex() == tab, "Cannot create capture tab: " + name);
}

const SceneBodyObject& solid(const PartDocument& part) {
    const auto* body = part.primarySolidBody();
    require(body && !body->brep.isNull(), "Missing solid in " + part.partName());
    return *body;
}

TopoRef faceRef(const SceneBodyObject& body, int index) {
    auto ref = body.brep.makeFaceRef(index, body.ownerFeatureTag);
    ref.sceneBodyTag = body.bodyTag;
    return ref;
}

// Choose the large exposed faces by geometry, independent of kernel face enumeration.
TopoRef topFaceAt(const SceneBodyObject& body, double height) {
    int index = 0;
    double area = 0;
    for (int i = 1; i <= body.brep.faceCount(); ++i) {
        const auto face = body.brep.inspectFace(i);
        if (face.kind == AnalyticSurfaceKind::Plane && face.outwardNormal.z > 0.99 &&
            std::abs(face.centroid.z - height) < 0.01 && face.areaMm2 > area) {
            index = i;
            area = face.areaMm2;
        }
    }
    require(index > 0, "Missing top face at Z=" + std::to_string(height) + " in " + body.name);
    return faceRef(body, index);
}

SafeTag addGroove(PartDocument& part, SafeTag shaft, double outer, double bottom, double width, double z) {
    return feature(part, FeatureKind::ShaftGroove, "轴用环槽", {
        {"targetBodyTag", shaft}, {"cylinderAxisFrame", {{"origin", {0, 0, z}}}},
        {"outerShaftDiaMm", outer}, {"grooveBottomDiaMm", bottom}, {"grooveWidthMm", width}
    }, {shaft});
}

BrepBody captureGearbox(MainWindow& win, const QDir& dir) {
    trigger(win, "UG_DEMO_GEARBOX");
    // The demo appends a part after the startup documents. Keep the housing as tab zero.
    while (win.activeDocumentTabIndex() > 0) {
        const int count = win.documentTabCount();
        win.closeDocumentTab(0);
        require(win.documentTabCount() < count, "Could not close startup tab");
    }
    createCapturePart(win, "shaft_flange_2");
    auto& shaftPart = win.partDoc();
    const auto shaft = feature(shaftPart, FeatureKind::Cylinder, "传动轴", {{"diameter", 32}, {"height", 55}});
    addGroove(shaftPart, shaft, 32, 27, 4, 40);
    regenerate(shaftPart);
    win.activateDocumentTab(0);

    auto* view = win.viewport3D();
    auto& part = win.partDoc();
    const auto& housing = solid(part);
    const auto flange = topFaceAt(housing, 12);
    const auto boss = topFaceAt(housing, 48);
    part.layers().setFaceColor(housing.bodyTag, flange.transientIndex, ColorRgba::fromRgb8(30, 160, 113));
    part.layers().setFaceColor(housing.bodyTag, boss.transientIndex, ColorRgba::fromRgb8(222, 164, 48));
    BrepBody source = housing.brep;
    view->setDynamicSectionEnabled(false);
    view->setIsometricView();
    auto wcs = CoordinateSystem::worldXY();
    wcs.origin = {-58, -35, 12};
    view->setWcsFrame(wcs);
    view->setWcsVisible(true);
    view->setWcsDynamicsActive(true);
    win.refreshAllNavigatorsAndViewport(true);
    trigger(win, "UG_EDIT_MOVE_OBJECT");
    view->setDualSlotHighlights({}, {}); // Keep the move target armed while showing its custom face colors.
    require(win.classicMenuBar()->isVisible() && win.classicMenuBar()->actions().size() == 14,
            "Expected the fourteen top-level menus");
    require(view->partMoveBodyTag() != kNullTag && view->isWcsDynamicsActive(), "Move or WCS triad missing");
    saveWindow(win, dir, "v4_01_mdi_menus_wcs_colorface.png", "UG_EDIT_MOVE_OBJECT");
    win.blockUiPanel()->cancelRequested();
    view->setWcsDynamicsActive(false);
    return source;
}

void captureMasterSketch(MainWindow& win, const QDir& dir) {
    createCapturePart(win, "master_sketch");
    trigger(win, "UG_SKETCH_CREATE");
    auto* view = win.viewport3D();
    auto* sketch = view->activeSketch();
    require(sketch != nullptr, "Sketch task did not start");
    const auto rectangle = sketch->addCenterRectangle({0, 0}, 120, 80, true);
    require(rectangle.size() == 4 && sketch->addLineSegment({0, -40}, {0, 40}) > 0 &&
            sketch->addEllipse({-31, 14}, 19, 10) > 0 && !sketch->addObroundSlot({17, -8}, {41, -8}, 13).empty(),
            "Could not create master sketch geometry");
    const int circle = sketch->addCircle({-30, -16}, 12);
    require(circle > 0 && sketch->setCurveConstruction(circle, true), "Cannot create construction circle");
    auto dimension = [&](SketchDimensionKind kind, int curve, double value, Vec2 offset, bool reference = false) {
        SketchDimension dim;
        dim.kind = kind;
        dim.entityA = curve;
        dim.entityAIsPoint = false;
        dim.value = value;
        dim.labelOffsetUV = offset;
        dim.referenceOnly = reference;
        require(sketch->addDimension(dim) > 0, "Cannot add sketch dimension");
    };
    dimension(SketchDimensionKind::HorizontalDistance, rectangle.at(0), 120, {0, -9});
    dimension(SketchDimensionKind::VerticalDistance, rectangle.at(1), 80, {10, 0});
    dimension(SketchDimensionKind::Diameter, circle, 24, {14, 8}, true);
    view->reSolveActiveSketch();
    trigger(win, "UG_SKETCH_CONSTRAINT");
    view->fitViewToScene();
    saveWindow(win, dir, "v4_02_master_sketch_shaded_regions.png", "UG_SKETCH_CONSTRAINT");
    win.blockUiPanel()->cancelRequested();
    trigger(win, "UG_SKETCH_FINISH");
}

void captureEmboss(MainWindow& win, const QDir& dir,
                   const QString& filename = "v4_03_solid_text_emboss_groove_pattern.png") {
    createCapturePart(win, "embossed_flange");
    auto& part = win.partDoc();
    part.setMaterialId("al_6061");
    const auto flange = feature(part, FeatureKind::Cylinder, "安装法兰", {{"diameter", 116}, {"height", 12}});
    feature(part, FeatureKind::Cylinder, "轴肩", {{"diameter", 78}, {"height", 32}, {"booleanMode", 1},
                                                  {"targetBodyTag", flange}}, {flange});
    addGroove(part, flange, 78, 70, 4, 21);
    const auto hole = feature(part, FeatureKind::Hole, "法兰安装孔 Ø8", {
        {"targetBodyTag", flange}, {"diameterMm", 8}, {"throughAll", true},
        {"centers", Json::array({{48, 0, 12}})}, {"axisDirection", {0, 0, -1}}
    }, {flange});
    const auto pattern = feature(part, FeatureKind::Pattern, "安装孔圆周阵列 ×8", {
        {"patternScope", "feature"}, {"sourceFeatureTag", hole}, {"targetBodyTag", flange},
        {"patternType", static_cast<int>(PatternParams::Type::Circular)}, {"circularCount", 8}, {"spanAngleDeg", 360}
    }, {hole});
    regenerate(part);
    auto top = topFaceAt(solid(part), 32);
    top.hasExactPickPoint = true;
    top.exactPickPoint = {0, -4, 32};
    std::string name = "阳刻文字 · 睿构智造";
    const auto emboss = feature(part, FeatureKind::TextEmboss, name, {
        {"uiCommandId", "UG_MODELING_TEXT_EMBOSS"}, {"targetBodyTag", flange}, {"booleanMode", 1},
        {"text", "睿构智造"}, {"fontHeightMm", 8}, {"bold", true}, {"thicknessOrDepthMm", 1.8},
        {"placementFrame", {{"origin", {0, -4, 32}}}}
    }, {pattern}, {top});
    std::string error;
    const auto result = part.regenerateAll(&error);
    auto* record = part.findFeature(emboss);
    require(record != nullptr, "Cannot find emboss feature");
    if (result != ErrorCode::Ok || record->failed) {
        auto params = Json::parse(record->paramsJson);
        params["text"] = "RUIGOU";
        name = "阳刻文字 · RUIGOU";
        record->name = name;
        require(part.updateFeature(emboss, params.dump(), record->topoRefs, false), "Cannot update emboss text");
        regenerate(part);
    }
    const auto& body = solid(part);
    for (int i = 1; i <= body.brep.faceCount(); ++i) {
        const auto face = body.brep.inspectFace(i);
        if (face.outwardNormal.z > 0.99 && std::abs(face.centroid.z - 33.8) < 0.01)
            part.layers().setFaceColor(body.bodyTag, i, ColorRgba::fromRgb8(192, 144, 26));
    }
    win.refreshAllNavigatorsAndViewport(true);
    win.viewport3D()->setStandardView({-0.12, 0.65, -0.85}, {0, 0, 1});
    // Reopen the committed feature from its history node so the panel shows its real parameter values.
    for (auto* tree : win.findChildren<QTreeWidget*>()) {
        if (!tree->isVisible()) continue;
        for (auto* item : tree->findItems(QString::fromStdString(name), Qt::MatchExactly | Qt::MatchRecursive)) {
            if (item->data(0, Qt::UserRole).toULongLong() == emboss) {
                tree->setCurrentItem(item);
                tree->itemDoubleClicked(item, 0);
                break;
            }
        }
    }
    win.viewport3D()->setDualSlotHighlights({}, {});
    saveWindow(win, dir, filename, "UG_MODELING_TEXT_EMBOSS");
    win.blockUiPanel()->cancelRequested();
}

void captureDirectEdit(MainWindow& win, const QDir& dir, const BrepBody& housing) {
    std::stringstream step;
    STEPControl_Writer writer;
    require(writer.Transfer(housing.shape(), STEPControl_AsIs) == IFSelect_RetDone &&
            writer.WriteStream(step) == IFSelect_RetDone, "Could not create housing STEP input");
    STEPControl_Reader reader;
    require(reader.ReadStream("housing.step", step) == IFSelect_RetDone && reader.TransferRoots() > 0,
            "Could not read housing STEP input");
    createCapturePart(win, "housing_step");
    FeatureRecord imported;
    imported.kind = FeatureKind::ImportedBody;
    imported.name = "STEP · 轴承座";
    imported.importedSourceBody = BrepBody(reader.OneShape());
    require(win.partDoc().addFeature(std::move(imported), false) != kNullTag, "Cannot add housing STEP");
    regenerate(win.partDoc());
    win.refreshAllNavigatorsAndViewport(true);
    const auto& body = solid(win.partDoc());
    const auto fixed = topFaceAt(body, 12);
    const auto moving = topFaceAt(body, 48);
    auto* view = win.viewport3D();
    view->setIsometricView();
    view->setCurrentSelection({fixed, moving});
    trigger(win, "UG_ADM_LINEAR_DIM");
    auto* ribbon = win.findChild<QTabWidget*>("UgRibbonTabs");
    require(ribbon != nullptr, "Missing modeling ribbon");
    int tab = 0;
    while (tab < ribbon->count() && ribbon->tabText(tab) != "同步建模" && ribbon->tabText(tab) != "Synchronous") ++tab;
    require(tab < ribbon->count(), "Missing synchronous modeling tab");
    ribbon->setCurrentIndex(tab);
    view->setDualSlotHighlights({fixed}, {moving});
    saveWindow(win, dir, "v4_04_sync_adm_step_direct_edit.png", "UG_ADM_LINEAR_DIM");
    win.blockUiPanel()->cancelRequested();
}

void captureSurface(MainWindow& win, const QDir& dir) {
    createCapturePart(win, "through_curve_mesh");
    win.switchWorkbench(AppWorkbench::ShapeStudio);
    // The SurfaceBuilder evaluates two intersecting families of three rails on a saddle.
    const auto tag = feature(win.partDoc(), FeatureKind::SurfaceBuilder, "通过曲线网格", {
        {"uiCommandId", "UG_SURF_THROUGH_CURVE_MESH"}, {"subType", "through_curve_mesh"},
        {"widthMm", 120}, {"depthMm", 85}, {"heightMm", 24}
    });
    regenerate(win.partDoc());
    win.refreshAllNavigatorsAndViewport(true);
    const auto* body = win.partDoc().findBody(tag);
    require(body && body->brep.faceCount() > 0, "Through Curve Mesh produced no surface");
    auto* view = win.viewport3D();
    view->setIsometricView();
    trigger(win, "UG_ANALYZE_ZEBRA");
    view->setCurrentSelection({faceRef(*body, 1)});
    trigger(win, "UG_SURF_POLE_EDIT");
    require(view->hasNurbsPoleCage() && view->renderStyle() == RenderStyleMode::ZebraAnalysis,
            "Zebra surface or interactive pole cage missing");
    view->clearSelection();
    view->setDualSlotHighlights({}, {});
    saveWindow(win, dir, "v4_05_curve_mesh_poles_zebra.png", "UG_SURF_POLE_EDIT");
    win.blockUiPanel()->cancelRequested();
}

void captureAssembly(MainWindow& win, const QDir& dir) {
    trigger(win, "UG_DEMO_ASSEMBLY");
    auto& assembly = win.assyDoc();
    assembly.setExplodedViewActive(false);
    auto shaft = std::make_shared<PartDocument>("input_shaft");
    feature(*shaft, FeatureKind::Cylinder, "输入轴 Ø20", {{"diameter", 20}, {"height", 78}});
    regenerate(*shaft);
    const auto shaftTag = assembly.addComponent(shaft, "输入轴", RigidTransform::identity());
    require(shaftTag != kNullTag && !assembly.components().empty(), "Cannot add assembly shaft");
    // Color by component family. The section renderer uses each occurrence's override for its cap.
    for (auto& component : assembly.componentsMut()) {
        const auto& name = component.instanceName;
        if (component.instanceTag == shaftTag) component.overrideColor = ColorRgba::fromRgb8(146, 102, 199);
        else if (name.starts_with("101")) component.overrideColor = ColorRgba::fromRgb8(68, 138, 102);
        else if (name.starts_with("201")) component.overrideColor = ColorRgba::fromRgb8(225, 173, 64);
        else if (name.starts_with("301")) component.overrideColor = ColorRgba::fromRgb8(205, 106, 86);
        else component.overrideColor = ColorRgba::fromRgb8(115, 157, 92);
        component.useOverrideColor = true;
    }
    win.refreshAllNavigatorsAndViewport(true);
    auto* view = win.viewport3D();
    view->setIsometricView();
    trigger(win, "UG_VIEW_SECTION_TOGGLE");
    // Cut the concentric bore and the diagonal pair of mounting bolts in one vertical plane.
    CoordinateSystem section;
    section.xAxis = Vec3{51, 31, 0}.normalized();
    section.yAxis = {0, 0, 1};
    section.zAxis = section.xAxis.cross(section.yAxis);
    view->setDynamicSectionEnabled(true, section);
    saveWindow(win, dir, "v4_07_assembly_colored_section.png", "UG_VIEW_SECTION_TOGGLE");
    win.blockUiPanel()->cancelRequested();
    view->setDynamicSectionEnabled(false);
    TopoRef occurrence;
    occurrence.kind = SubshapeKind::Solid;
    occurrence.componentInstanceTag = assembly.components().front().instanceTag;
    view->setCurrentSelection({occurrence});
    trigger(win, "UG_ASSY_MAKE_WORK_PART");
    require(assembly.activeWorkComponentTag() == occurrence.componentInstanceTag &&
            view->contextWorkComponentTag() == occurrence.componentInstanceTag, "In-context work part did not activate");
    view->setTrimetricView();
    view->fitViewToScene();
    saveWindow(win, dir, "v4_07b_assembly_incontext_workpart.png");
    trigger(win, "UG_ASSY_RETURN_PARENT");
}

void captureV4Suite(MainWindow& win, const QDir& dir) {
    require(QDir().mkpath(dir.absolutePath()), "Cannot create capture directory: " + dir.absolutePath().toStdString());
    const auto housing = captureGearbox(win, dir);
    captureMasterSketch(win, dir);
    captureEmboss(win, dir);
    captureDirectEdit(win, dir, housing);
    captureSurface(win, dir);
    trigger(win, "UG_DEMO_SHEETMETAL");
    win.viewport3D()->setIsometricView();
    trigger(win, "UG_SMD_BEND_TABLE");
    saveWindow(win, dir, "v4_06_sheet_metal_multilevel_bend_table.png", "UG_SMD_BEND_TABLE");
    win.blockUiPanel()->cancelRequested();
    captureAssembly(win, dir);
    trigger(win, "UG_DEMO_DRAWING");
    auto& sheet = win.activeSheet();
    const auto front = std::find_if(sheet.views.begin(), sheet.views.end(),
        [](const auto& view) { return view.orientation == StandardViewOrientation::Front; });
    require(front != sheet.views.end(), "Drawing is missing its front view");
    for (auto& view : sheet.views) {
        if (view.orientation == StandardViewOrientation::Left) view.sheetPositionMm.y = front->sheetPositionMm.y;
        if (view.orientation == StandardViewOrientation::Top) view.sheetPositionMm.x = front->sheetPositionMm.x;
        if (view.orientation == StandardViewOrientation::SectionAA) view.sheetPositionMm = {255, 157};
    }
    const auto weld = std::find_if(sheet.symbols.begin(), sheet.symbols.end(),
        [](const auto& symbol) { return symbol.kind == DraftingSymbolKind::WeldSymbol; });
    if (weld == sheet.symbols.end()) {
        const auto iso = std::find_if(sheet.views.begin(), sheet.views.end(),
            [](const auto& v) { return v.orientation == StandardViewOrientation::Isometric; });
        require(iso != sheet.views.end(), "Drawing is missing its isometric view");
        DraftingSymbol2D symbol;
        symbol.id = 1;
        for (const auto& existing : sheet.symbols) symbol.id = std::max(symbol.id, existing.id + 1);
        symbol.kind = DraftingSymbolKind::WeldSymbol;
        symbol.ownerViewId = iso->viewId;
        symbol.attachSheetMm = iso->sheetPositionMm + Vec2{12, -5};
        symbol.elbowSheetMm = iso->sheetPositionMm + Vec2{25, 18};
        symbol.text = "a3";
        sheet.symbols.push_back(symbol);
    }
    win.draftingCanvas()->zoomToFitSheet();
    saveWindow(win, dir, "v4_08_gbt_drafting_hole_callout_weld.png");
}

constexpr auto measureCommand = "UG_ANALYZE_MEASURE";

void openCaptureDocument(MainWindow& win, const QString& path, AppWorkbench workbench) {
    const int tabs = win.documentTabCount();
    win.openDocumentPath(path, false);
    require(win.waitForPendingImport(120000) && win.documentTabCount() == tabs + 1 &&
            win.currentWorkbench() == workbench, "Could not open " + path.toStdString());
    win.viewport3D()->clearImportProgressState();
}

void setCaptureRefs(BlockUiDialogPanel* panel, const QString& key, const std::vector<TopoRef>& refs) {
    for (auto* collector : panel->findChildren<SelectionCollectorWidget*>()) {
        if (collector->slotKey() == key) {
            collector->setSelectedRefs(refs);
            return;
        }
    }
    throw std::runtime_error("Missing measurement collector " + key.toStdString());
}

TopoRef captureBodyRef(const SceneBodyObject& body) {
    TopoRef ref;
    ref.kind = SubshapeKind::Solid;
    ref.sceneBodyTag = body.bodyTag;
    ref.bodyFeatureTag = body.ownerFeatureTag;
    ref.sourceShapeRevision = body.brep.shapeRevisionId();
    return ref;
}

TopoRef capturePoint(Vec3 p) {
    TopoRef ref;
    ref.kind = SubshapeKind::Vertex;
    ref.hasExactPickPoint = true;
    ref.exactPickPoint = p;
    return ref;
}

BrepBody checkedBody(Result<BrepBody> result) {
    require(result.ok(), result.message);
    return std::move(*result.value);
}

void addCaptureBody(PartDocument& part, const std::string& name, BrepBody shape) {
    FeatureRecord record;
    record.kind = FeatureKind::ImportedBody;
    record.name = name;
    record.importedSourceBody = std::move(shape);
    require(part.addFeature(std::move(record), false) != kNullTag, "Cannot add body: " + name);
}

BrepBody mountingPlate() {
    auto block = checkedBody(ModelingOps::makeBlock({-48,-30,0},96,60,12));
    HoleParams holes;
    holes.centers = {{-38,-20,12},{38,-20,12},{-38,20,12},{38,20,12}};
    holes.type = HoleType::Counterbore;
    holes.diameterMm = 7;
    holes.cboreDiameterMm = 12;
    holes.cboreDepthMm = 4;
    holes.throughAll = true;
    return checkedBody(ModelingOps::makeHoles(block, holes));
}

void createBearingFixture(MainWindow& win) {
    createCapturePart(win, "Bearing_Support");
    auto& part = win.partDoc();
    addCaptureBody(part, "安装底板", mountingPlate());
    CoordinateSystem axis = CoordinateSystem::worldXY();
    axis.origin = {14,3,12};
    auto flange = checkedBody(ModelingOps::makeCylinder(axis,40,6));
    axis.origin.z += 6;
    auto boss = checkedBody(ModelingOps::makeCylinder(axis,30,22));
    auto collar = checkedBody(ModelingOps::booleanOp(flange,boss,BooleanMode::Unite));
    axis.origin.z = 11;
    auto bore = checkedBody(ModelingOps::makeCylinder(axis,16,31));
    addCaptureBody(part, "轴承座", checkedBody(ModelingOps::booleanOp(collar,bore,BooleanMode::Subtract)));
    regenerate(part);
    require(part.activeBodies().size() == 2, "Bearing support requires two solids");
    for (const auto& body : part.activeBodies()) {
        auto props = part.layers().objectProps(body.bodyTag);
        props.hasCustomColor = true;
        props.color = body.name == "安装底板" ? ColorRgba::fromRgb8(184, 181, 173) : ColorRgba::fromRgb8(150, 128, 98);
        part.layers().setObjectProps(body.bodyTag,props);
    }
    win.refreshAllNavigatorsAndViewport(true);
}

void fitCaptureView(MainWindow& win) {
    auto* view = win.viewport3D();
    view->setIsometricView();
    view->setWcsVisible(false);
    view->setDatumDisplayVisible(false);
    view->fitViewToScene();
}

TopoRef pickCurvedFace(const PartDocument& part, Vec3 towardsEye) {
    // Aim through a front-facing triangle in the isometric view. Test every body for occlusion.
    struct Candidate { Vec3 center; double area; };
    std::vector<Candidate> candidates;
    double reach = 1;
    for (const auto& body : part.activeBodies()) {
        if (!part.layers().isObjectVisible(body.bodyTag)) continue;
        const auto& mesh = body.mesh;
        reach = std::max(reach, mesh.bounds.diagonal()*2);
        for (int i=1; i<=body.brep.faceCount(); ++i) {
            const auto kind = body.brep.inspectFaceFast(i).kind;
            if (kind != AnalyticSurfaceKind::Revolution && kind != AnalyticSurfaceKind::BSpline) continue;
            const auto& range = mesh.faceRanges.at(i);
            Candidate best{};
            for (unsigned j=0; j+2<range.indexCount; j+=3) {
                auto vertex = [&](unsigned k) {
                    const auto& v = mesh.vertices.at(mesh.indices.at(range.firstIndex+j+k));
                    return Vec3{v.px,v.py,v.pz};
                };
                const auto a=vertex(0), b=vertex(1), c=vertex(2);
                const double area=(b-a).cross(c-a).dot(towardsEye);
                if (area > best.area) best={(a+b+c)/3, area};
            }
            if (best.area > 1e-10) candidates.push_back(best);
        }
    }
    std::stable_sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) { return a.area>b.area; });
    for (const auto& candidate : candidates) {
        const Ray3D ray{candidate.center+towardsEye*reach,-towardsEye};
        PickHit closest;
        const SceneBodyObject* body=nullptr;
        for (const auto& b : part.activeBodies()) {
            if (!part.layers().isObjectVisible(b.bodyTag)) continue;
            for (const auto& hit : Tessellator::pickBody(b.bodyTag,b.name,b.brep,b.mesh,ray,.001,true,false,false)) {
                if (hit.kind==SubshapeKind::Face && hit.distanceAlongRay<closest.distanceAlongRay) {
                    closest=hit;
                    body=&b;
                }
            }
        }
        if (!body || !closest.hasHitUV) continue;
        const auto kind=body->brep.inspectFaceFast(closest.subshapeIndex).kind;
        if (kind!=AnalyticSurfaceKind::Revolution && kind!=AnalyticSurfaceKind::BSpline) continue;
        const auto sample=body->brep.sampleFaceAtPoint(closest.subshapeIndex,closest.hitPoint,closest.hitUV);
        if (!sample.valid || !sample.hasCurvature || std::abs(sample.minCurvatureRadiusMm)<1e-9 ||
            std::abs(sample.minCurvatureRadiusMm)>reach) continue;
        auto ref=captureBodyRef(*body);
        ref.kind=SubshapeKind::Face;
        ref.surfKind=kind;
        ref.transientIndex=closest.subshapeIndex;
        ref.hasExactPickPoint=ref.hasPickUV=true;
        ref.exactPickPoint=closest.hitPoint;
        ref.pickUV=closest.hitUV;
        ref.direction=closest.hitNormal;
        return ref;
    }
    throw std::runtime_error("No visible curved face with a UV-resolved pick");
}

void captureCurvature(MainWindow& win, const QDir& dir, const QString& housingPath) {
    if (QFileInfo::exists(housingPath)) {
        openCaptureDocument(win, housingPath, AppWorkbench::Modeling);
    } else {
        createCapturePart(win, "NURBS_Housing");
        auto cone = checkedBody(ModelingOps::makeCone(CoordinateSystem::worldXY(),64,42,28));
        BRepBuilderAPI_NurbsConvert nurbs(cone.shape(),true);
        require(nurbs.IsDone() && !nurbs.Shape().IsNull(), "Could not convert capture cone to NURBS");
        addCaptureBody(win.partDoc(), "NURBS 壳体", BrepBody(nurbs.Shape()));
        regenerate(win.partDoc());
        win.refreshAllNavigatorsAndViewport(true);
    }
    // Look into the housing from beneath. Hide its construction quilt in this view.
    for (const auto& body : win.partDoc().activeBodies()) {
        if (!body.isSheet) continue;
        auto props = win.partDoc().layers().objectProps(body.bodyTag);
        props.hidden = true;
        win.partDoc().layers().setObjectProps(body.bodyTag,props);
    }
    win.refreshAllNavigatorsAndViewport(true);
    trigger(win, measureCommand);
    win.measureController()->switchMode(MeasureMode::Face);
    const auto towardsEye=Vec3{1,-1,-1}.normalized();
    win.viewport3D()->setStandardView(-towardsEye,{0,0,1});
    win.viewport3D()->fitViewToScene();
    auto* panel=win.blockUiPanel();
    panel->setFixedWidth(390);
    panel->activateCollector("face.faces");
    win.viewport3D()->entityPicked(pickCurvedFace(win.partDoc(),towardsEye), false);
    // The navigator upgrades its estimates asynchronously. Capture its settled values too.
    auto* details=win.findChild<QTableWidget*>("UgMassDetails");
    require(details && details->item(4,1),"Missing housing mass details");
    QElapsedTimer massWait;
    massWait.start();
    while (details->item(4,1)->text().startsWith("≈") && massWait.elapsed()<120000) settleCapture(50);
    require(!details->item(4,1)->text().startsWith("≈"),"Housing mass integration did not finish");
    settleCapture(ds::motion::flashMs);
    const auto& overlay=win.measureController()->currentOverlay();
    for (const auto* name : {"Rmin","Rmax"})
        require(std::any_of(overlay.labels.begin(),overlay.labels.end(),[&](const auto& l){return l.main.startsWith(name);}),
                "Missing housing curvature readout");
    require(overlay.active && !overlay.arrows.empty() && !overlay.markers.empty(), "Missing face normal or pick marker");
    saveWindow(win,dir,"v42_01_housing_step_face_curvature.png",measureCommand);
    panel->cancelRequested();
}

void captureDistanceAndAngle(MainWindow& win, const QDir& dir) {
    createBearingFixture(win);
    trigger(win,measureCommand);
    auto* controller=win.measureController();
    auto* panel=win.blockUiPanel();
    controller->switchMode(MeasureMode::Distance);
    panel->setEnumIndex("dist.method",2);
    auto* projection=panel->vectorConstructor("dist.projVec");
    require(projection, "Missing distance projection vector");
    projection->setMethod(VectorMethod::CoordAxis);
    setCaptureRefs(panel,"dist.obj1",{capturePoint({-48,-30,12})});
    setCaptureRefs(panel,"dist.obj2",{capturePoint({22,-6,40})});
    settleCapture(250);
    projection->setExpanded(true);
    panel->setGroupExpanded("g.dist.type",false);
    panel->setGroupExpanded("g.dist.opts",false);
    fitCaptureView(win);
    const auto& distance=controller->currentOverlay();
    require(projection->result().valid && std::abs(distance.primaryValueMm-28)<1e-5 &&
            !distance.arrows.empty() && !distance.markers.empty() && distance.markers.back().shape==MarkerShape::RightAngle,
            "Projected distance construction is incomplete");
    saveWindow(win,dir,"v42_02_measure_projected_distance_vc.png",measureCommand);
    panel->setGroupExpanded("g.dist.type",true);
    panel->cancelRequested();

    trigger(win,"UG_UI_THEME_TOGGLE");
    trigger(win,measureCommand);
    controller->switchMode(MeasureMode::Angle);
    panel->setEnumIndex("ang.method",0);
    auto* first=panel->vectorConstructor("ang.v1");
    auto* second=panel->vectorConstructor("ang.v2");
    require(first && second, "Missing angle vectors");
    first->setMethod(VectorMethod::TwoPoints);
    const Vec3 origin{38,-6,12};
    setCaptureRefs(panel,"ang.v1.p1",{capturePoint({38,-6,0})});
    setCaptureRefs(panel,"ang.v1.p2",{capturePoint(origin)});
    second->setMethod(VectorMethod::TwoPoints);
    second->setExpanded(true);
    setCaptureRefs(panel,"ang.v2.p1",{capturePoint(origin)});
    setCaptureRefs(panel,"ang.v2.p2",{capturePoint({10,-6,40})});
    settleCapture(250);
    second->setExpanded(true);
    panel->setGroupExpanded("g.ang.opts",false);
    // Look nearly normal to the vectors' XZ plane so the sector retains its opening.
    win.viewport3D()->setStandardView(Vec3{-.18,1,-.28}.normalized(),{0,0,1});
    win.viewport3D()->fitViewToScene();
    const auto& angle=controller->currentOverlay();
    require(!first->isExpanded() && first->result().valid && second->result().valid &&
            std::abs(angle.primaryValueMm-45)<1e-5 && angle.arrows.size()>=2 && !angle.arcs.empty(),
            "Angle fixture did not resolve two vectors at 45 degrees");
    saveWindow(win,dir,"v42_03_measure_angle_two_vectors_vc.png",measureCommand);
    panel->cancelRequested();
    trigger(win,"UG_UI_THEME_TOGGLE");
    fitCaptureView(win);
}

void capturePinnedBody(MainWindow& win, const QDir& dir) {
    trigger(win,measureCommand);
    auto* controller=win.measureController();
    auto* panel=win.blockUiPanel();
    controller->switchMode(MeasureMode::Distance);
    panel->setEnumIndex("dist.method",0);
    auto* delta = panel->findChild<QCheckBox*>("dist.showDelta");
    require(delta, "Missing distance delta setting");
    delta->setChecked(false);
    auto pinSpan=[&](Vec3 a, Vec3 b) {
        setCaptureRefs(panel,"dist.obj1",{capturePoint(a)});
        setCaptureRefs(panel,"dist.obj2",{capturePoint(b)});
        require(std::abs(controller->currentOverlay().primaryValueMm-(b-a).length())<1e-5,
                "Pinned span is missing its distance");
        controller->pinCurrentMeasurement();
    };
    pinSpan({-48,-30,0},{-48,-30,12});
    pinSpan({14,-12,40},{14,18,40});
    controller->switchMode(MeasureMode::Body);
    std::vector<TopoRef> refs;
    for (const auto& body : win.partDoc().activeBodies()) refs.push_back(captureBodyRef(body));
    setCaptureRefs(panel,"body.bodies",refs);
    panel->setEnumIndex("body.densitySrc",1);
    panel->setEnumIndex("body.densityPreset",3);
    panel->setGroupExpanded("g.body.acc",false);
    panel->setGroupExpanded("g.body.disp",false);
    settleCapture(300);
    const auto& pins=win.viewport3D()->pinnedMeasurements();
    const auto& body=controller->currentOverlay();
    require(pins.size()==2 && pins[0].pinTag=="M1" && pins[1].pinTag=="M2","Missing M1/M2 callouts");
    require(body.active && !body.badgeText.startsWith("≈") && body.boxes.size()==1 &&
            std::any_of(body.markers.begin(),body.markers.end(),[](const auto& m){return m.shape==MarkerShape::Cog;}),
            "Body measurement is missing exact mass properties, COG or bounds");
    saveWindow(win,dir,"v42_04_measure_body_cog_bbox_pinned.png",measureCommand);
    panel->cancelRequested();
    win.viewport3D()->clearPinnedMeasurements();
}

void writeTransmissionFixture(const QString& path) {
    auto plate=mountingPlate();
    auto shank=checkedBody(ModelingOps::makeCylinder(CoordinateSystem::worldXY(),7,16));
    CoordinateSystem top=CoordinateSystem::worldXY();
    top.origin.z=16;
    std::vector<Vec2> hexagon;
    for (int i=0;i<6;++i) {
        const double theta=i*std::numbers::pi/3;
        hexagon.push_back({7*std::cos(theta),7*std::sin(theta)});
    }
    auto profile=checkedBody(ModelingOps::makePlanarProfileFace(top,{hexagon}));
    ExtrudeParams extrude;
    extrude.endDistanceMm=5;
    auto head=checkedBody(ModelingOps::extrude(profile,extrude));
    auto bolt=checkedBody(ModelingOps::booleanOp(shank,head,BooleanMode::Unite));

    // Use the same atomic XCAF writer as normal assembly exports.
    const std::vector<StepExportPrototype> prototypes{
        {"base", "BasePlate", {plate}, {0.72f, 0.71f, 0.68f}, true},
        {"bolt", "HexBolt", {bolt}, {0.78f, 0.62f, 0.30f}, true}
    };
    std::vector<StepExportOccurrence> occurrences{
        {"BasePlate", -1, false, "base"}, {"Fastener_Group", -1, true, {}}
    };
    for (int i = 0; i < 4; ++i) {
        const auto xf = RigidTransform::translation({i & 1 ? 38.0 : -38.0, i & 2 ? 20.0 : -20.0, 0});
        occurrences.push_back({"HexBolt_" + std::to_string(i+1), 1, false, "bolt", xf});
    }
    std::string error;
    const auto status = CadExchange::exportStepHierarchy(path.toStdString(), "Transmission_Fixture",
        prototypes, occurrences, StepSchemaVersion::AP242, &error);
    require(status == ErrorCode::Ok, "Could not write the temporary STEP assembly: " + error);
}

void captureAssemblyDistance(MainWindow& win, const QDir& dir) {
    QTemporaryDir fixture;
    require(fixture.isValid(),"Could not create temporary fixture directory");
    const auto path=fixture.filePath("Transmission_Fixture.step");
    writeTransmissionFixture(path);
    openCaptureDocument(win,path,AppWorkbench::Assemblies);
    auto* tree=win.findChild<QTreeWidget*>("UgAssemblyNavigator");
    require(tree && tree->isVisible(),"Assembly navigator is hidden");
    tree->expandAll();
    tree->setColumnWidth(0,165);
    std::vector<const AssemblyComponent*> bolts;
    for (const auto& component : win.assyDoc().components())
        if (component.part && component.part->partName()=="HexBolt") bolts.push_back(&component);
    require(bolts.size()==4 && std::all_of(bolts.begin(),bolts.end(),[&](const auto* c) {
        return c->part==bolts.front()->part && c->parentComponentTag==bolts.front()->parentComponentTag &&
               c->parentComponentTag!=kNullTag;
    }),"Assembly hierarchy did not preserve four shared bolt instances");
    const auto& bolt=solid(*bolts.front()->part);
    int face=1;
    while (face<=bolt.brep.faceCount() && bolt.brep.inspectFaceFast(face).kind!=AnalyticSurfaceKind::Cylinder) ++face;
    require(face<=bolt.brep.faceCount(),"Bolt shank is missing its cylindrical face");
    auto a=faceRef(bolt,face), b=a;
    a.componentInstanceTag=bolts[0]->instanceTag;
    b.componentInstanceTag=bolts[1]->instanceTag;
    trigger(win,measureCommand);
    win.measureController()->switchMode(MeasureMode::Distance);
    auto* panel=win.blockUiPanel();
    panel->setEnumIndex("dist.method",3);
    setCaptureRefs(panel,"dist.obj1",{a});
    setCaptureRefs(panel,"dist.obj2",{b});
    fitCaptureView(win);
    require(std::abs(win.measureController()->currentOverlay().primaryValueMm-76)<1e-5,
            "Distance did not resolve the bolt occurrences in assembly coordinates");
    saveWindow(win,dir,"v42_05_step_assembly_open_tree.png",measureCommand);
    panel->cancelRequested();
}

void captureImportProgress(MainWindow& win, const QDir& dir, const QString& housingPath) {
    require(QFileInfo(housingPath).isFile(), "Set RGCAD_CAPTURE_HOUSING_STEP to the 6,020-face housing fixture for the live import capture");
    auto* view=win.viewport3D();
    auto* card=view->findChild<QWidget*>("NxImportProgressCard");
    require(card!=nullptr, "Missing viewport import progress card");
    win.openDocumentPathAsync(housingPath,true);
    auto cleanup=qScopeGuard([&] { win.cancelPendingImport(); });
    QElapsedTimer elapsed;
    elapsed.start();
    while (win.isImportInProgress() && elapsed.elapsed()<120000) {
        const auto& state=view->importProgressState();
        if (card->isVisible() && state.visible && !state.finished && !state.failed && !state.canceling &&
            state.stageText.startsWith("网格细化 · ") && state.stageText.endsWith(" / 6,020 面") && state.percent>20) {
            // Grab this GUI frame synchronously before the progress timer advances.
            saveWindow(win,dir,"v42_06_async_step_import_progress.png",{},0);
            return;
        }
        settleCapture(16);
    }
    throw std::runtime_error("Housing import did not expose the live mesh-refinement card");
}

void captureV42Suite(MainWindow& win, const QDir& dir) {
    const auto housingPath = qEnvironmentVariable("RGCAD_CAPTURE_HOUSING_STEP",
        QDir(QStandardPaths::writableLocation(QStandardPaths::DesktopLocation)).filePath("外壳图纸/外壳评估.stp"));
    // Resolve existing ancestors (including junctions) before creating the output directory.
    const auto canonical=[](const QString& path) {
        return QFileInfo(std::filesystem::weakly_canonical(QFileInfo(path).filesystemAbsoluteFilePath())).absoluteFilePath();
    };
    const auto output=canonical(dir.absolutePath());
    const auto customer=canonical(QFileInfo(housingPath).absolutePath());
    require(output.compare(customer,Qt::CaseInsensitive)!=0 && !output.startsWith(customer+"/",Qt::CaseInsensitive),
            "Choose a capture directory outside the read-only customer drawing folder");
    require(QDir().mkpath(dir.absolutePath()),"Could not create the capture directory");
    HorizonTheme::applyToApplication(*qApp,ThemeMode::HorizonLight);
    win.setThemeMode(ThemeMode::HorizonLight);
    win.viewport3D()->setOrthographicProjection(false);
    win.viewport3D()->setDynamicSectionEnabled(false);
    win.viewport3D()->setWcsFrame(CoordinateSystem::worldXY());
    captureCurvature(win,dir,housingPath);
    captureDistanceAndAngle(win,dir);
    capturePinnedBody(win,dir);
    const int bearingTab=win.activeDocumentTabIndex();
    captureAssemblyDistance(win,dir);
    win.activateDocumentTab(bearingTab);
    fitCaptureView(win);
    captureImportProgress(win,dir,housingPath);
}

void captureBrandSuite(MainWindow& win, const QDir& dir) {
    require(QDir().mkpath(dir.absolutePath()), "Cannot create brand capture directory");
    auto theme = [&](ThemeMode mode) {
        HorizonTheme::applyToApplication(*qApp, mode);
        win.setThemeMode(mode);
    };
    theme(ThemeMode::HorizonLight);
    win.switchWorkbench(AppWorkbench::Gateway);
    saveWindow(win, dir, "rg_01_gateway_light.png");
    {
        AboutDialog about(ThemeMode::HorizonLight, &win);
        about.show();
        settleCapture(150);
        auto frame = win.grab();
        const auto dialog = about.grab();
        require(!frame.isNull() && !dialog.isNull(), "Empty About dialog capture");
        QPainter compose(&frame);
        require(compose.isActive(), "Could not start About dialog composition");
        compose.drawPixmap((win.width() - about.width()) / 2, (win.height() - about.height()) / 2, dialog);
        require(compose.end(), "Cannot compose About dialog capture");
        savePng(frame.toImage().scaled(1600, 960, Qt::IgnoreAspectRatio, Qt::SmoothTransformation),
                dir.filePath("rg_03_about_ip_dialog.png"));
    }
    theme(ThemeMode::HorizonDark);
    saveWindow(win, dir, "rg_01b_gateway_dark.png");
    win.switchWorkbench(AppWorkbench::Modeling);
    captureEmboss(win, dir, "rg_02_modeling_dark_watermark_emboss.png");

    theme(ThemeMode::HorizonLight);
    trigger(win, "UG_DEMO_DRAWING");
    saveWindow(win, dir, "rg_04_gbt_drawing_rugong_titleblock.png");

    trigger(win, "UG_DEMO_ASSEMBLY");
    win.viewport3D()->setIsometricView();
    win.viewport3D()->fitViewToScene();
    settleCapture(250);
    require(win.viewport3D()->isValid(), "OpenGL viewport unavailable for stamped export");
    auto image = win.viewport3D()->captureHighResImage(1920, 1080);
    require(!image.isNull(), "Empty stamped export");
    BrandArt::stampRenderSignature(image, ThemeMode::HorizonLight);
    savePng(image, dir.filePath("rg_05_highres_stamped_export.png"));
}

void captureV41UxSuite(MainWindow& win, const QDir& dir) {
    require(QDir().mkpath(dir.absolutePath()), "Cannot create capture directory: " + dir.absolutePath().toStdString());
    const auto grab = [&](const QString& filename, QSize pixels = QSize(1600, 960)) {
        require(win.size() == pixels, "Unexpected window size for " + filename.toStdString());
        if (win.viewport3D()->isVisible()) {
            require(win.viewport3D()->isValid(), "OpenGL viewport unavailable for " + filename.toStdString());
            win.viewport3D()->repaint();
        }
        QImage image = win.grab().toImage();
        require(!image.isNull(), "Empty window capture: " + filename.toStdString());
        // A high-DPI grab has more device pixels than the verified window layout.
        if (image.size() != pixels) image = image.scaled(pixels, Qt::IgnoreAspectRatio, Qt::SmoothTransformation);
        savePng(image, dir.filePath(filename));
    };

    // Show both overlays at full opacity while still exercising the finder's normal debounce.
    if (QSettings(QSettings::defaultFormat(), QSettings::UserScope, "UGNXStudio", "Studio4").value("ui/darkTheme", false).toBool())
        trigger(win, "UG_UI_THEME_TOGGLE");
    win.switchWorkbench(AppWorkbench::Gateway);
    settleCapture(150);
    auto* gateway = win.findChild<QScrollArea*>("GatewayScroll");
    auto* guide = win.findChild<QFrame*>("GatewayGuide");
    require(gateway && guide && guide->isVisible(), "Missing Gateway gesture guide");
    gateway->ensureWidgetVisible(guide, 0, 0);
    grab("v41_09_gateway.png");

    win.switchWorkbench(AppWorkbench::Modeling);
    trigger(win, "UG_DEMO_GEARBOX");
    const auto edits = win.findChildren<QLineEdit*>();
    const auto finder = std::find_if(edits.begin(), edits.end(), [](const QLineEdit* edit) {
        const auto hint = edit->placeholderText();
        return edit->isVisible() && (hint.contains(QStringLiteral("查找命令")) || hint.contains("Ctrl+K"));
    });
    require(finder != edits.end(), "Missing command finder input");
    auto* edit = *finder;
    win.activateWindow();
    edit->setFocus(Qt::ShortcutFocusReason);
    edit->setText("ls");
    settleCapture(150);
    auto* popup = win.findChild<CommandFinderPopup*>();
    require(popup && popup->isVisible() && popup->resultCount() > 0, "No visible command finder results for ls");
    grab("v41_10_command_finder.png");
    popup->hide();
    edit->clear();
    win.viewport3D()->setFocus();

    auto* sheet = win.findChild<ShortcutCheatSheet*>();
    require(sheet != nullptr, "Missing shortcut cheat sheet");
    sheet->showOverlay(AppWorkbench::Modeling);
    settleCapture(100);
    require(sheet->isVisible(), "Shortcut cheat sheet did not open");
    grab("v41_11_cheatsheet.png");
    sheet->hideOverlay();

    trigger(win, "UG_UI_THEME_TOGGLE");
    trigger(win, "UG_MODELING_EXTRUDED_FEATURE");
    auto* panel = win.blockUiPanel();
    require(panel->isVisible() && panel->activeCommandId() == "UG_MODELING_EXTRUDED_FEATURE", "Missing extrude panel");
    panel->setTextValue("endDistanceMm", "120/4");
    settleCapture(150);
    const auto fields = panel->findChildren<QLineEdit*>();
    const auto distance = std::find_if(fields.begin(), fields.end(), [](const QLineEdit* field) {
        return field->isVisible() && field->text() == "120/4" && field->toolTip().startsWith("= 30");
    });
    require(distance != fields.end(), "Missing end distance formula preview for 120/4");
    if (auto* scroll = panel->findChild<QScrollArea*>()) scroll->ensureWidgetVisible(*distance);
    auto* cue = panel->findChild<StepCueBanner*>();
    auto* toolbar = win.viewport3D()->findChild<QFrame*>("HeadsUpViewToolbar");
    require(cue && cue->isVisible(), "Missing extrude step cue");
    require(toolbar && toolbar->isVisible(), "Missing heads-up view toolbar");
    grab("v41_12_dark_modeling_dialog.png");
    panel->cancelRequested();
    trigger(win, "UG_UI_THEME_TOGGLE");

    win.setMinimumSize(800, 600);
    win.setMaximumSize(QWIDGETSIZE_MAX, QWIDGETSIZE_MAX);
    win.resize(1280, 800);
    trigger(win, "UG_DEMO_ASSEMBLY");
    settleCapture(150);
    auto* ribbon = win.findChild<RibbonBar*>("UgRibbonTabs");
    require(win.currentWorkbench() == AppWorkbench::Assemblies && ribbon && ribbon->isVisible(), "Missing assembly ribbon");
    require(ribbon->elidedButtonCount() == 0, "Ribbon elision at 1280px");
    grab("v41_13_ribbon_assembly_1280.png", QSize(1280, 800));
}

void captureV3Suite(MainWindow& win, const QDir& dir) {
    require(QDir().mkpath(dir.absolutePath()), "Cannot create capture directory: " + dir.absolutePath().toStdString());
    auto grab = [&](const QString& filename) {
        settleCapture(150);
        if (win.viewport3D()->isVisible()) {
            require(win.viewport3D()->isValid(), "OpenGL viewport unavailable for " + filename.toStdString());
            win.viewport3D()->repaint();
        } else {
            win.draftingCanvas()->repaint();
        }
        savePng(win.grab().toImage(), dir.filePath(filename));
    };

    trigger(win, "UG_DEMO_GEARBOX");
    trigger(win, measureCommand);
    win.measureController()->switchMode(MeasureMode::Distance);
    win.blockUiPanel()->setEnumIndex("dist.method", 3);
    const auto& housing = solid(win.partDoc());
    std::vector<int> holes;
    for (int i = 1; i <= housing.brep.faceCount(); ++i) {
        const auto face = housing.brep.inspectFace(i);
        if (face.kind == AnalyticSurfaceKind::Cylinder && std::abs(face.radius - 4.5) < 1e-5)
            holes.push_back(i);
    }
    require(holes.size() >= 2, "Missing gearbox mounting holes");
    setCaptureRefs(win.blockUiPanel(), "dist.obj1", {faceRef(housing, holes.front())});
    setCaptureRefs(win.blockUiPanel(), "dist.obj2", {faceRef(housing, holes.back())});
    grab("v3_01_dual_measure_3d.png");
    win.blockUiPanel()->cancelRequested();

    trigger(win, "UG_VIEW_SECTION_TOGGLE");
    grab("v3_02_solid_section_cap.png");
    win.blockUiPanel()->cancelRequested();
    win.viewport3D()->setDynamicSectionEnabled(false);

    trigger(win, "UG_MODELING_HOLE_FEATURE");
    win.blockUiPanel()->setEnumIndex("stdSpecIdx", 5); // M8 GB/T 70 counterbore
    require(win.blockUiPanel()->textValue("diameterMm").toDouble() == 9.0, "Missing M8 clearance lookup");
    grab("v3_03_gb_hole_standards_panel.png");
    win.blockUiPanel()->cancelRequested();

    trigger(win, "UG_SKETCH_CREATE");
    auto* sk = win.viewport3D()->activeSketch();
    require(sk, "Sketch task did not start");
    const auto rect = sk->addCenterRectangle({0, 0}, 110, 74, true);
    require(rect.size() == 4 && !sk->pointsMut().empty(), "Cannot create sketch rectangle");
    sk->pointsMut().front().fixed = true;
    require(!sk->addObroundSlot({-20, 0}, {20, 0}, 14).empty(), "Cannot create sketch slot");
    const int circle = sk->addCircle({-38, 24}, 5.5);
    require(circle > 0 && sk->addCircle({38, 24}, 5.5) > 0 && sk->addCircle({-38, -24}, 5.5) > 0 &&
            sk->addCircle({38, -24}, 5.5) > 0, "Cannot create sketch circles");
    auto dimension = [&](SketchDimensionKind kind, int curve, double value, Vec2 offset) {
        SketchDimension dim;
        dim.kind = kind;
        dim.entityA = curve;
        dim.entityAIsPoint = false;
        dim.value = value;
        dim.labelOffsetUV = offset;
        require(sk->addDimension(dim) > 0, "Cannot add sketch dimension");
    };
    dimension(SketchDimensionKind::HorizontalDistance, rect[0], 110, {0, -48});
    dimension(SketchDimensionKind::VerticalDistance, rect[1], 74, {68, 0});
    dimension(SketchDimensionKind::Diameter, circle, 11, {-38, 38});
    win.viewport3D()->reSolveActiveSketch();
    trigger(win, "UG_SKETCH_CONSTRAINT");
    grab("v3_04_sketch_constraints_panel.png");
    win.blockUiPanel()->cancelRequested();
    trigger(win, "UG_SKETCH_FINISH");

    trigger(win, "UG_DEMO_ASSEMBLY");
    trigger(win, "UG_ASSY_MATE_CONCENTRIC");
    grab("v3_05_assembly_explosion_traces_mate.png");
    win.blockUiPanel()->cancelRequested();

    trigger(win, "UG_DEMO_DRAWING");
    grab("v3_06_gbt_drafting_iso286_section.png");
}

} // namespace

int main(int argc, char* argv[]) {
    // Request industrial CAD OpenGL 3.3 Core Profile with 4x MSAA + 24-bit Depth
    QSurfaceFormat glFmt;
    glFmt.setVersion(3, 3);
    glFmt.setProfile(QSurfaceFormat::CoreProfile);
    glFmt.setDepthBufferSize(24);
    glFmt.setStencilBufferSize(8);
    glFmt.setSamples(4);
    QSurfaceFormat::setDefaultFormat(glFmt);

#ifdef _WIN32
    // Windows argv may be relative, PATH-resolved, or lossy for Unicode installation paths.
    std::wstring modulePath(32768, L'\0');
    const DWORD length = GetModuleFileNameW(nullptr, modulePath.data(), DWORD(modulePath.size()));
    const auto executable = length && length < modulePath.size()
        ? std::filesystem::path(modulePath.substr(0, length)) : std::filesystem::path(argv[0]);
    std::error_code error;
    if (std::filesystem::is_regular_file(executable.parent_path() / "platforms" / "qwindows.dll", error)) {
        for (const char* key : {"QT_PLUGIN_PATH", "QT_QPA_PLATFORM_PLUGIN_PATH", "QML2_IMPORT_PATH"}) {
            if (qEnvironmentVariableIsSet(key) && !qunsetenv(key)) {
                std::cerr << "Cannot clear plugin path override: " << key << '\n';
                return 1;
            }
        }
    }
#endif
    QCoreApplication::setAttribute(Qt::AA_DontUseNativeMenuBar);
    QApplication app(argc, argv);
    app.setApplicationName("RuGongCAD"); // Keep the existing QStandardPaths and settings locations.
    app.setApplicationDisplayName(QString::fromUtf8(ugnx::brand::kProductZh));
    app.setApplicationVersion(ugnx::brand::version());
    app.setOrganizationName("RuGong");

    using CaptureSuite = void (*)(MainWindow&, const QDir&);
    static constexpr std::pair<const char*, CaptureSuite> suites[] = {
        {"--capture-suite", captureV3Suite},
        {"--capture-v4-suite", captureV4Suite},
        {"--capture-v41-ux-suite", captureV41UxSuite},
        {"--capture-v42-suite", captureV42Suite},
        {"--capture-brand-suite", captureBrandSuite},
    };
    CaptureSuite capture = nullptr;
    QString captureDir;
    const QStringList args = app.arguments();
    for (int i = 1; i < args.size(); ++i) {
        for (const auto& [option, run] : suites) {
            if (args[i] != option) continue;
            if (capture || i + 1 >= args.size() || args[i+1].trimmed().isEmpty() || args[i+1].startsWith("--")) {
                std::cerr << "Specify one capture suite. Usage: " << option << " <dir>\n";
                return 1;
            }
            capture = run;
            captureDir = args[++i];
            break;
        }
    }

#ifdef Q_OS_MACOS
    std::optional<FinderOpenFilter> finder;
    if (!capture) finder.emplace(app);
#endif
    std::optional<QTemporaryDir> captureSettings;
    std::string recentRegistry;
    if (capture) {
        QStandardPaths::setTestModeEnabled(true);
        captureSettings.emplace();
        if (!captureSettings->isValid()) {
            std::cerr << "Could not create temporary capture settings directory\n";
            return 1;
        }
        QSettings::setDefaultFormat(QSettings::IniFormat);
        QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, captureSettings->path());
        recentRegistry = captureSettings->filePath("recent.json").toStdString();
    }
    MainWindow win(nullptr, recentRegistry);
    app.setWindowIcon(win.windowIcon());
    win.resize(1600, 960);
    if (capture) {
        win.setInteractivePromptsSuppressed(true);
        if (capture != captureV3Suite) win.setFixedSize(1600, 960);
    }
    win.show();
#ifdef Q_OS_MACOS
    if (finder) finder->setWindow(win);
#endif

    if (capture) {
        QTimer::singleShot(450, &win, [&win, &app, capture, captureDir] {
            try {
                capture(win, QDir(captureDir));
                app.exit(0);
                return;
            } catch (const Standard_Failure& error) {
                std::cerr << "Capture failed: " << (error.GetMessageString() ? error.GetMessageString() : "OCCT failure") << '\n';
            } catch (const std::exception& error) {
                std::cerr << "Capture failed: " << error.what() << '\n';
            } catch (...) {
                std::cerr << "Capture failed: unknown error\n";
            }
            app.exit(1);
        });
    }
    return app.exec();
}
