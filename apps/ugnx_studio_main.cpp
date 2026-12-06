#include "ugnx/ui/main_window.h"
#include "ugnx/ui/command_finder.h"
#include "ugnx/ui/ribbon_bar.h"

#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <QApplication>
#include <QDir>
#include <QEventLoop>
#include <QSaveFile>
#include <QScopeGuard>
#include <QScrollArea>
#include <QSettings>
#include <QSurfaceFormat>
#include <QTimer>
#include <algorithm>
#include <iostream>
#include <nlohmann/json.hpp>
#include <sstream>
#include <stdexcept>

namespace {
using namespace ugnx;
using namespace ugnx::ui;
using Json = nlohmann::json;

void require(bool condition, const std::string& message) {
    if (!condition) throw std::runtime_error(message);
}

void trigger(MainWindow& win, const QString& command) {
    const bool previous = win.interactivePromptsSuppressed();
    win.setInteractivePromptsSuppressed(true);
    auto restore = qScopeGuard([&] { win.setInteractivePromptsSuppressed(previous); });
    require(win.executeCommandHandled(command), "Unhandled capture command: " + command.toStdString());
}

void saveWindow(MainWindow& win, const QDir& dir, const QString& filename, const QString& panel = {}) {
    // Let deferred panel previews, splitter layout and the GL backing store settle.
    QEventLoop loop;
    QTimer::singleShot(150, &loop, &QEventLoop::quit);
    loop.exec(QEventLoop::ExcludeUserInputEvents);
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
    QSaveFile file(dir.filePath(filename));
    require(file.open(QIODevice::WriteOnly) && image.save(&file, "PNG") && file.commit(),
            "Cannot save " + file.fileName().toStdString());
}

SafeTag feature(PartDocument& part, FeatureKind kind, const std::string& name, const Json& params,
                std::vector<SafeTag> parents = {}, std::vector<TopoRef> faces = {}) {
    FeatureRecord record;
    record.kind = kind;
    record.name = name;
    record.paramsJson = params.dump();
    record.parentTags = std::move(parents);
    record.topoRefs = std::move(faces);
    return part.addFeature(std::move(record), false);
}

void regenerate(PartDocument& part) {
    std::string error;
    if (part.regenerateAll(&error) != ErrorCode::Ok) throw std::runtime_error(part.partName() + ": " + error);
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
    while (win.activeDocumentTabIndex() > 0) win.closeDocumentTab(0);
    win.createNewPartTab("shaft_flange_2");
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
    win.createNewPartTab("master_sketch");
    trigger(win, "UG_SKETCH_CREATE");
    auto* view = win.viewport3D();
    auto* sketch = view->activeSketch();
    require(sketch != nullptr, "Sketch task did not start");
    const auto rectangle = sketch->addCenterRectangle({0, 0}, 120, 80, true);
    sketch->addLineSegment({0, -40}, {0, 40});
    sketch->addEllipse({-31, 14}, 19, 10);
    sketch->addObroundSlot({17, -8}, {41, -8}, 13);
    const int circle = sketch->addCircle({-30, -16}, 12);
    sketch->setCurveConstruction(circle, true);
    auto dimension = [&](SketchDimensionKind kind, int curve, double value, Vec2 offset, bool reference = false) {
        SketchDimension dim;
        dim.kind = kind;
        dim.entityA = curve;
        dim.entityAIsPoint = false;
        dim.value = value;
        dim.labelOffsetUV = offset;
        dim.referenceOnly = reference;
        sketch->addDimension(dim);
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

void captureEmboss(MainWindow& win, const QDir& dir) {
    win.createNewPartTab("embossed_flange");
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
    const std::string name = "阳刻文字 · UG NX 4.0";
    const auto emboss = feature(part, FeatureKind::TextEmboss, name, {
        {"uiCommandId", "UG_MODELING_TEXT_EMBOSS"}, {"targetBodyTag", flange}, {"booleanMode", 1},
        {"text", "UG NX 4.0"}, {"fontHeightMm", 8}, {"bold", true}, {"thicknessOrDepthMm", 1.8},
        {"placementFrame", {{"origin", {0, -4, 32}}}}
    }, {pattern}, {top});
    regenerate(part);
    const auto& body = solid(part);
    for (int i = 1; i <= body.brep.faceCount(); ++i) {
        const auto face = body.brep.inspectFace(i);
        if (face.outwardNormal.z > 0.99 && std::abs(face.centroid.z - 33.8) < 0.01)
            part.layers().setFaceColor(body.bodyTag, i, ColorRgba::fromRgb8(34, 95, 130));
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
    saveWindow(win, dir, "v4_03_solid_text_emboss_groove_pattern.png", "UG_MODELING_TEXT_EMBOSS");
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
    win.createNewPartTab("housing_step");
    FeatureRecord imported;
    imported.kind = FeatureKind::ImportedBody;
    imported.name = "STEP · 轴承座";
    imported.importedSourceBody = BrepBody(reader.OneShape());
    win.partDoc().addFeature(std::move(imported), false);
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
    win.createNewPartTab("through_curve_mesh");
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
    // Color by component family. The section renderer uses each occurrence's override for its cap.
    for (auto& component : assembly.componentsMut()) {
        const auto& name = component.instanceName;
        if (component.instanceTag == shaftTag) component.overrideColor = ColorRgba::fromRgb8(146, 102, 199);
        else if (name.starts_with("101")) component.overrideColor = ColorRgba::fromRgb8(84, 160, 173);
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

void captureV41UxSuite(MainWindow& win, const QDir& dir) {
    require(QDir().mkpath(dir.absolutePath()), "Cannot create capture directory: " + dir.absolutePath().toStdString());
    const auto settle = [](int ms) {
        QEventLoop loop;
        QTimer::singleShot(ms, &loop, &QEventLoop::quit);
        loop.exec(QEventLoop::ExcludeUserInputEvents);
    };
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
        QSaveFile file(dir.filePath(filename));
        require(file.open(QIODevice::WriteOnly) && image.save(&file, "PNG") && file.commit(),
                "Cannot save " + file.fileName().toStdString());
    };

    // Show both overlays at full opacity while still exercising the finder's normal debounce.
    const bool previous = win.interactivePromptsSuppressed();
    win.setInteractivePromptsSuppressed(true);
    auto restore = qScopeGuard([&] { win.setInteractivePromptsSuppressed(previous); });

    if (QSettings("UGNXStudio", "Studio4").value("ui/darkTheme", false).toBool())
        trigger(win, "UG_UI_THEME_TOGGLE");
    win.switchWorkbench(AppWorkbench::Gateway);
    settle(150);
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
    settle(150);
    auto* popup = win.findChild<CommandFinderPopup*>();
    require(popup && popup->isVisible() && popup->resultCount() > 0, "No visible command finder results for ls");
    grab("v41_10_command_finder.png");
    popup->hide();
    edit->clear();
    win.viewport3D()->setFocus();

    auto* sheet = win.findChild<ShortcutCheatSheet*>();
    require(sheet != nullptr, "Missing shortcut cheat sheet");
    sheet->showOverlay(AppWorkbench::Modeling);
    settle(100);
    require(sheet->isVisible(), "Shortcut cheat sheet did not open");
    grab("v41_11_cheatsheet.png");
    sheet->hideOverlay();

    trigger(win, "UG_UI_THEME_TOGGLE");
    trigger(win, "UG_MODELING_EXTRUDED_FEATURE");
    auto* panel = win.blockUiPanel();
    require(panel->isVisible() && panel->activeCommandId() == "UG_MODELING_EXTRUDED_FEATURE", "Missing extrude panel");
    panel->setTextValue("endDistanceMm", "120/4");
    settle(150);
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
    settle(150);
    auto* ribbon = win.findChild<RibbonBar*>("UgRibbonTabs");
    require(win.currentWorkbench() == AppWorkbench::Assemblies && ribbon && ribbon->isVisible(), "Missing assembly ribbon");
    require(ribbon->elidedButtonCount() == 0, "Ribbon elision at 1280px");
    grab("v41_13_ribbon_assembly_1280.png", QSize(1280, 800));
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

    QApplication app(argc, argv);
    app.setApplicationName("UG NX Studio");
    app.setApplicationVersion("4.0.0");
    app.setOrganizationName("IndustrialCAD");

    QString captureDir;
    QString v4Dir;
    QString v41Dir;
    const QStringList args = app.arguments();
    for (int i = 1; i < args.size(); ++i) {
        if (args[i] == "--capture-suite" && i + 1 < args.size()) {
            captureDir = args[i + 1];
        } else if (args[i] == "--capture-v4-suite") {
            if (i + 1 == args.size() || args[i + 1].isEmpty() || args[i + 1].startsWith("--")) {
                std::cerr << "Usage: --capture-v4-suite <dir>\n";
                return 1;
            }
            v4Dir = args[++i];
        } else if (args[i] == "--capture-v41-ux-suite") {
            if (i + 1 == args.size() || args[i + 1].isEmpty() || args[i + 1].startsWith("--")) {
                std::cerr << "Usage: --capture-v41-ux-suite <dir>\n";
                return 1;
            }
            v41Dir = args[++i];
        }
    }

    ugnx::ui::MainWindow win;
    win.resize(1600, 960);
    if (!v4Dir.isEmpty()) win.setFixedSize(1600, 960);
    win.show();

    if (!v4Dir.isEmpty()) {
        QTimer::singleShot(450, &win, [&win, &app, v4Dir] {
            try {
                captureV4Suite(win, QDir(v4Dir));
                app.exit(0);
            } catch (const std::exception& error) {
                std::cerr << "v4 capture failed: " << error.what() << '\n';
                app.exit(1);
            }
        });
    } else if (!captureDir.isEmpty()) {
        QDir().mkpath(captureDir);
        QTimer::singleShot(450, &win, [&win, &app, captureDir]() {
            auto pumpAndGrab = [&](const QString& filename) {
                for (int k = 0; k < 8; ++k) {
                    app.processEvents();
                }
                if (win.viewport3D() && win.viewport3D()->isVisible()) {
                    win.viewport3D()->repaint();
                }
                if (win.draftingCanvas() && win.draftingCanvas()->isVisible()) {
                    win.draftingCanvas()->repaint();
                }
                app.processEvents();
                const QPixmap shot = win.grab();
                shot.save(QDir(captureDir).filePath(filename), "PNG");
            };

            // 1. Batch 1: Dual-Slot 3D Measurement (Slot 1 Orange + Slot 2 Cyan Hole-to-Hole Center Distance + 3D Callout + Multi-Body Tree)
            win.executeCommand("UG_DEMO_GEARBOX");
            win.executeCommand("UG_ANALYZE_MEASURE");
            if (const auto* bodyObj = win.partDoc().primarySolidBody()) {
                std::vector<int> mountHoleCylFaces;
                for (int i = 1; i <= bodyObj->brep.faceCount(); ++i) {
                    const auto fi = bodyObj->brep.inspectFace(i);
                    if (fi.kind == ugnx::AnalyticSurfaceKind::Cylinder && fi.radius < 6.0) {
                        mountHoleCylFaces.push_back(i);
                    }
                }
                if (mountHoleCylFaces.size() >= 2) {
                    ugnx::TopoRef r1 = bodyObj->brep.makeFaceRef(mountHoleCylFaces[0]);
                    r1.sceneBodyTag = bodyObj->bodyTag;
                    ugnx::TopoRef r2 = bodyObj->brep.makeFaceRef(mountHoleCylFaces.back());
                    r2.sceneBodyTag = bodyObj->bodyTag;
                    if (auto* c1 = win.blockUiPanel()->activeCollector()) {
                        c1->addOrToggleRef(r1); // Auto-advances active collector to Slot 2!
                    }
                    if (auto* c2 = win.blockUiPanel()->activeCollector()) {
                        c2->addOrToggleRef(r2);
                    }
                }
            }
            pumpAndGrab("v3_01_dual_measure_3d.png");
            win.blockUiPanel()->cancelRequested();

            // 2. Batch 1: True Solid Dynamic Section Cap + 45° Hatch + Non-Modal Section Panel
            win.executeCommand("UG_VIEW_SECTION_TOGGLE");
            pumpAndGrab("v3_02_solid_section_cap.png");
            win.blockUiPanel()->cancelRequested();
            win.viewport3D()->setDynamicSectionEnabled(false);

            // 3. Batch 2 & 3: GB/ISO Thread & Counterbore Hole Standards Lookup + Dynamic 3D Face Manipulator
            win.executeCommand("UG_MODELING_HOLE_FEATURE");
            win.blockUiPanel()->setEnumIndex("stdSpecIdx", 8); // M8 GB/T 70 Counterbore auto-lookup
            pumpAndGrab("v3_03_gb_hole_standards_panel.png");
            win.blockUiPanel()->cancelRequested();

            // 4. Batch 2: Interactive 2D Sketch Task + Non-Modal Geometric Constraints Panel
            win.executeCommand("UG_SKETCH_CREATE");
            if (auto* sk = win.viewport3D()->activeSketch()) {
                const auto rectLines = sk->addCenterRectangle({0.0, 0.0}, 110.0, 74.0, true);
                if (!sk->pointsMut().empty()) sk->pointsMut().front().fixed = true;
                sk->addObroundSlot({-20.0, 0.0}, {20.0, 0.0}, 14.0);
                const int c1 = sk->addCircle({-38.0, 24.0}, 5.5);
                sk->addCircle({38.0, 24.0}, 5.5);
                sk->addCircle({-38.0, -24.0}, 5.5);
                sk->addCircle({38.0, -24.0}, 5.5);
                if (rectLines.size() >= 2) {
                    ugnx::SketchDimension dimW;
                    dimW.kind = ugnx::SketchDimensionKind::HorizontalDistance;
                    dimW.entityA = rectLines[0]; dimW.entityAIsPoint = false;
                    dimW.value = 110.0; dimW.labelOffsetUV = {0.0, -48.0};
                    sk->addDimension(dimW);

                    ugnx::SketchDimension dimH;
                    dimH.kind = ugnx::SketchDimensionKind::VerticalDistance;
                    dimH.entityA = rectLines[1]; dimH.entityAIsPoint = false;
                    dimH.value = 74.0; dimH.labelOffsetUV = {68.0, 0.0};
                    sk->addDimension(dimH);
                }
                ugnx::SketchDimension dimD;
                dimD.kind = ugnx::SketchDimensionKind::Diameter;
                dimD.entityA = c1; dimD.entityAIsPoint = false;
                dimD.value = 11.0; dimD.labelOffsetUV = {-38.0, 38.0};
                sk->addDimension(dimD);
                win.viewport3D()->reSolveActiveSketch();
            }
            win.executeCommand("UG_SKETCH_CONSTRAINT");
            pumpAndGrab("v3_04_sketch_constraints_panel.png");
            win.blockUiPanel()->cancelRequested();
            win.executeCommand("UG_SKETCH_FINISH");

            // 5. Batch 3: Interactive 3D Assembly + Explosion Trace Lines + 2-Slot Concentric Mate Panel
            win.executeCommand("UG_DEMO_ASSEMBLY");
            win.executeCommand("UG_ASSY_MATE_CONCENTRIC");
            pumpAndGrab("v3_05_assembly_explosion_traces_mate.png");
            win.blockUiPanel()->cancelRequested();

            // 6. Batch 4: Construction-Grade GB/T A3 Drawing (Cutting Line A-A + Aluminum Hatch + ISO 286 H7 + GB131 Roughness + BOM)
            win.executeCommand("UG_DEMO_DRAWING");
            pumpAndGrab("v3_06_gbt_drafting_iso286_section.png");

            app.quit();
        });
    } else if (!v41Dir.isEmpty()) {
        win.setFixedSize(1600, 960);
        QTimer::singleShot(450, &win, [&win, &app, v41Dir] {
            try {
                captureV41UxSuite(win, QDir(v41Dir));
                app.exit(0);
            } catch (const std::exception& error) {
                std::cerr << "v4.1 UX capture failed: " << error.what() << '\n';
                app.exit(1);
            }
        });
    }

    return app.exec();
}
