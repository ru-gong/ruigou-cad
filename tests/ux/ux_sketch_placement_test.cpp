#include "ugnx/ui/main_window.h"
#include "ugnx/ui/ribbon_bar.h"

#include <QApplication>
#include <QPainter>
#include <QSignalSpy>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QTest>
#include <QToolButton>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>

namespace ugnx::ui {
namespace {

void expectVector(Vec3 actual, Vec3 expected) {
    EXPECT_NEAR((actual - expected).length(), 0.0, 1e-7);
}

void expectFrame(const CoordinateSystem& actual, const CoordinateSystem& expected) {
    expectVector(actual.origin, expected.origin);
    expectVector(actual.xAxis, expected.xAxis);
    expectVector(actual.yAxis, expected.yAxis);
    expectVector(actual.zAxis, expected.zAxis);
    expectVector(actual.xAxis.cross(actual.yAxis), actual.zAxis);
}

void expectNoBlue(const QImage& image) {
    ASSERT_FALSE(image.isNull());
    const auto rgb = image.convertToFormat(QImage::Format_RGB32);
    int blue = 0;
    for (int y = 0; y < rgb.height(); ++y) {
        const auto* row = reinterpret_cast<const QRgb*>(rgb.constScanLine(y));
        for (int x = 0; x < rgb.width(); ++x) {
            const auto p = row[x];
            if (qBlue(p) > qRed(p) + 10 && qBlue(p) > qGreen(p) + 10) ++blue;
        }
    }
    EXPECT_EQ(blue, 0);
}
} // namespace

class SketchPlacement : public ::testing::Test {
protected:
    void SetUp() override {
        QStandardPaths::setTestModeEnabled(true);
        ASSERT_TRUE(registry.isValid());
        window = std::make_unique<MainWindow>(nullptr, registry.filePath("recent.json").toStdString());
        window->setInteractivePromptsSuppressed(true);
        window->createNewPartTab("placement");
        window->resize(1600, 960);
        window->show();
        QApplication::processEvents();
        panel = window->blockUiPanel();
        view = window->viewport3D();
    }
    void TearDown() override {
        window.reset();
        QStandardPaths::setTestModeEnabled(previousTestMode);
    }

    SafeTag addFeature(FeatureKind kind, std::string params) {
        FeatureRecord record;
        record.kind = kind;
        record.paramsJson = std::move(params);
        const auto tag = window->partDoc().addFeature(std::move(record), true);
        window->refreshAllNavigatorsAndViewport(true);
        return tag;
    }
    SafeTag addProfile(Vec2 a, Vec2 b) {
        FeatureRecord profile;
        profile.kind = FeatureKind::Sketch;
        profile.ownedSketch = std::make_shared<Sketch>();
        profile.ownedSketch->addRectangle2Point(a, b, false);
        return window->partDoc().addFeature(std::move(profile), true);
    }
    void pick(const QString& slot, const TopoRef& ref) {
        panel->activateCollector(slot);
        ASSERT_NE(panel->activeCollector(), nullptr);
        ASSERT_EQ(panel->activeCollector()->slotKey(), slot);
        emit view->entityPicked(ref, false);
    }
    void toggle(const QString& name) {
        QApplication::processEvents(); // Let Qt show controls added to an already visible layout.
        auto* box = panel->findChild<QCheckBox*>(name);
        ASSERT_NE(box, nullptr) << name.toStdString();
        ASSERT_TRUE(box->isVisible());
        box->click();
    }
    void expectPreview(const CoordinateSystem& expected) {
        const auto frame = view->sketchPlacementPreview();
        ASSERT_TRUE(frame);
        expectFrame(*frame, expected);
    }
    void clickWorld(Vec3 point) {
        const QPoint pos = view->worldToScreen(point).toPoint();
        ASSERT_TRUE(view->rect().contains(pos));
        QTest::mouseClick(view, Qt::LeftButton, Qt::NoModifier, pos);
    }
    void expectDirectionSlot(size_t count, bool ready) {
        ASSERT_NE(panel->activeCollector(), nullptr);
        ASSERT_EQ(panel->activeCollector()->slotKey(), "refDirection");
        EXPECT_EQ(view->effectiveSelectionFilter(), SelectionFilterKind::NoFilter);
        EXPECT_EQ(panel->activeCollector()->selectedRefs().size(), count);
        EXPECT_EQ(panel->currentStepCue().ready, ready);
        EXPECT_TRUE(view->selectedSketchRegions().empty());
    }
    void expectDirection(Vec3 expected) {
        expectDirectionSlot(1, true);
        ASSERT_TRUE(view->sketchPlacementPreview());
        expectVector(view->sketchPlacementPreview()->xAxis, expected);
    }
    bool hasHighlightedPoint() const { return view->hasVertexHighlights(); }
    void expectPickerColors() {
        ASSERT_NE(panel->activeCollector(), nullptr);
        for (auto theme : {ThemeMode::HorizonDark, ThemeMode::HorizonLight}) {
            panel->setThemeMode(theme);
            view->setThemeMode(theme);
            expectNoBlue(panel->activeCollector()->grab().toImage());
            QImage overlay(view->size(), QImage::Format_RGB32);
            overlay.fill(view->hudPalette_.viewportTop);
            QPainter painter(&overlay);
            painter.setRenderHint(QPainter::Antialiasing);
            view->drawOverlayHudAndSketch(painter);
            painter.end();
            expectNoBlue(overlay);
        }
    }

    const bool previousTestMode = QStandardPaths::isTestModeEnabled();
    QTemporaryDir registry;
    std::unique_ptr<MainWindow> window;
    BlockUiDialogPanel* panel = nullptr;
    Viewport3D* view = nullptr;
};

TEST_F(SketchPlacement, RibbonOpensIn3DAndEscapeLeavesNoDocumentChanges) {
    view->setDatumDisplayVisible(false);
    const auto before = window->partDoc().serializeForUndoMark();
    auto* ribbon = window->findChild<RibbonBar*>();
    ASSERT_NE(ribbon, nullptr);
    auto* create = ribbon->buttonForCommand("UG_SKETCH_CREATE");
    ASSERT_NE(create, nullptr);
    create->click();
    EXPECT_EQ(window->currentWorkbench(), AppWorkbench::Modeling);
    EXPECT_FALSE(view->isInSketchTask());
    ASSERT_EQ(panel->activeCommandId(), "UG_SKETCH_CREATE");
    EXPECT_TRUE(panel->isVisible());
    EXPECT_TRUE(view->isDatumDisplayVisible());
    ASSERT_NE(panel->activeCollector(), nullptr);
    EXPECT_EQ(panel->activeCollector()->slotKey(), "hostPlane");
    EXPECT_FALSE(panel->activeCollector()->allowMultiple());
    EXPECT_FALSE(panel->hasUnfilledRequiredCollectors());
    expectPreview(CoordinateSystem::worldXY());
    EXPECT_EQ(window->partDoc().serializeForUndoMark(), before);

    QTest::keyClick(view, Qt::Key_Escape);
    EXPECT_FALSE(panel->isCommandActive());
    EXPECT_FALSE(panel->isVisible());
    EXPECT_FALSE(view->sketchPlacementPreview());
    EXPECT_FALSE(view->isDatumDisplayVisible());
    EXPECT_FALSE(window->partDoc().undoManager().canUndo());
    EXPECT_EQ(window->partDoc().serializeForUndoMark(), before);
    auto* tabs = window->findChild<QTabBar*>("UgDocTabs");
    ASSERT_NE(tabs, nullptr);
    EXPECT_EQ(tabs->tabText(tabs->currentIndex()), QStringLiteral("placement"));
}

TEST_F(SketchPlacement, ExplicitDatumTogglesSurviveCancelAndSwitchClearsPreview) {
    view->setDatumDisplayVisible(false);
    window->executeCommand("UG_SKETCH_CREATE");
    ASSERT_TRUE(view->isDatumDisplayVisible());
    view->setDatumDisplayVisible(false);
    view->setDatumDisplayVisible(true);
    emit panel->cancelRequested();
    EXPECT_TRUE(view->isDatumDisplayVisible());

    view->setDatumDisplayVisible(false);
    window->switchWorkbench(AppWorkbench::Drafting);
    window->executeCommand("UG_SKETCH_CREATE");
    ASSERT_EQ(window->currentWorkbench(), AppWorkbench::Modeling);
    ASSERT_TRUE(view->sketchPlacementPreview());
    window->switchWorkbench(AppWorkbench::Gateway);
    EXPECT_FALSE(view->sketchPlacementPreview());
    EXPECT_FALSE(view->isDatumDisplayVisible());
    EXPECT_FALSE(panel->isCommandActive());
}

TEST_F(SketchPlacement, PlanePresetsAndFirstViewportPickReplaceEachOther) {
    window->executeCommand("UG_SKETCH_CREATE");
    panel->setEnumIndex("planeMethod", 2);
    expectPreview(CoordinateSystem::worldYZ());
    toggle("flipNormal");
    ASSERT_TRUE(view->sketchPlacementPreview());
    expectVector(view->sketchPlacementPreview()->zAxis, {-1, 0, 0});
    toggle("flipNormal");
    panel->setEnumIndex("planeMethod", 3);
    ASSERT_TRUE(view->sketchPlacementPreview());
    EXPECT_NEAR(std::abs(view->sketchPlacementPreview()->zAxis.y), 1.0, 1e-7);

    // Looking along -X, the positive Y/Z quadrant of the datum fills the
    // rectangle above and to the right of the viewport center.
    QApplication::processEvents();
    view->fitViewToScene();
    view->setStandardView({-1, 0, 0}, {0, 0, 1});
    QTest::mouseClick(view, Qt::LeftButton, Qt::NoModifier, view->rect().center() + QPoint(15, -15));
    ASSERT_EQ(panel->collectorRefs("hostPlane").size(), 1u);
    EXPECT_EQ(panel->enumIndex("planeMethod"), 0);
    expectPreview(CoordinateSystem::worldYZ());
    panel->setEnumIndex("planeMethod", 1);
    EXPECT_TRUE(panel->collectorRefs("hostPlane").empty());
    expectPreview(CoordinateSystem::worldXY());
}

TEST_F(SketchPlacement, WorldPreselectionAndThreePrincipalPlanesPreserveTheClickedFrame) {
    const CoordinateSystem base{{7, 12, 23}, {0.6, 0.8, 0}, {-0.8, 0.6, 0}, {0, 0, 1}};
    ASSERT_TRUE(window->partDoc().setPrimaryDatumCsysFrame(base));
    const auto tag = window->partDoc().activeDatums().front().featureTag;
    emit view->datumPlanePicked(kNullTag, CoordinateSystem::worldZX());
    window->executeCommand("UG_SKETCH_CREATE");
    ASSERT_EQ(panel->collectorRefs("hostPlane").size(), 1u);
    expectPreview(CoordinateSystem::worldZX());

    CoordinateSystem clicked = base;
    for (int i = 0; i < 3; ++i) {
        panel->activateCollector("hostPlane");
        emit view->datumPlanePicked(tag, clicked);
        expectPreview(clicked);
        clicked = {base.origin, clicked.yAxis, clicked.zAxis, clicked.xAxis};
    }
    const auto frame = view->sketchPlacementPreview();
    ASSERT_TRUE(frame);
    emit panel->okRequested();
    ASSERT_TRUE(view->isInSketchTask());
    expectFrame(view->activeSketch()->plane(), *frame);
    const auto& feature = window->partDoc().features().back();
    ASSERT_EQ(feature.parentTags, std::vector<SafeTag>{tag});
    ASSERT_FALSE(feature.topoRefs.empty());
    EXPECT_EQ(feature.topoRefs.front().bodyFeatureTag, tag);
    window->executeCommand("UG_SKETCH_FINISH");
    const CoordinateSystem moved{{-3, 4, 18}, {0, 1, 0}, {0, 0, 1}, {1, 0, 0}};
    ASSERT_TRUE(window->partDoc().setPrimaryDatumCsysFrame(moved));
    ASSERT_EQ(window->partDoc().regenerateAll(), ErrorCode::Ok);
    expectFrame(window->partDoc().features().back().ownedSketch->plane(),
                {moved.origin, moved.zAxis, moved.xAxis, moved.yAxis});
}

TEST_F(SketchPlacement, SolidFaceEdgeAndPointSnapDefinePlaneAxesAndOrigin) {
    const auto tag = addFeature(FeatureKind::Block, R"({"dx":40,"dy":20,"dz":8})");
    const auto* body = window->partDoc().primarySolidBody();
    ASSERT_NE(body, nullptr);
    int edge = 0;
    for (int i = 1; i <= body->brep.edgeCount(); ++i) {
        const auto info = body->brep.inspectEdge(i);
        if (std::abs(info.midTangent.y) > 0.99 && info.midPt.z > 7.99) edge = i;
    }
    ASSERT_GT(edge, 0);
    auto direction = body->brep.makeEdgeRef(edge, tag);
    direction.sceneBodyTag = body->bodyTag;
    window->executeCommand("UG_SKETCH_CREATE");
    QApplication::processEvents();
    view->setStandardView({0, 0, -1}, {0, 1, 0});
    view->fitViewToScene();
    QTest::mouseClick(view, Qt::LeftButton, Qt::NoModifier, view->rect().center());
    ASSERT_EQ(panel->collectorRefs("hostPlane").size(), 1u);
    ASSERT_TRUE(view->sketchPlacementPreview());
    expectVector(view->sketchPlacementPreview()->origin, {20, 10, 8});
    expectVector(view->sketchPlacementPreview()->zAxis, {0, 0, 1});

    pick("refDirection", direction);
    ASSERT_TRUE(view->sketchPlacementPreview());
    const Vec3 horizontal = view->sketchPlacementPreview()->xAxis;
    EXPECT_NEAR(std::abs(horizontal.y), 1.0, 1e-7);
    panel->setEnumIndex("refAxisMode", 1);
    ASSERT_TRUE(view->sketchPlacementPreview());
    expectVector(view->sketchPlacementPreview()->yAxis, horizontal);
    toggle("flipRefAxis");
    panel->setEnumIndex("originMode", 1);
    TopoRef point;
    point.kind = SubshapeKind::Vertex;
    point.hasExactPickPoint = true;
    point.exactPickPoint = {40, 20, 8};
    pick("originRef", point);
    panel->setTextValue("originOffsetU", "6/2");
    panel->setTextValue("originOffsetV", "-2");
    const auto frame = view->sketchPlacementPreview();
    ASSERT_TRUE(frame);
    expectVector(frame->yAxis, -horizontal);
    expectVector(frame->origin, point.exactPickPoint + frame->xAxis * 3 - frame->yAxis * 2);
    expectVector(frame->xAxis.cross(frame->yAxis), frame->zAxis);
    emit panel->okRequested();
    ASSERT_TRUE(view->isInSketchTask());
    EXPECT_EQ(window->currentWorkbench(), AppWorkbench::SketchTask);
    EXPECT_EQ(view->sketchTool(), SketchInteractiveTool::ProfileContinuous);
    EXPECT_FALSE(view->sketchPlacementPreview());
    EXPECT_FALSE(panel->isCommandActive());
    EXPECT_TRUE(view->activeSketch()->attachment().attachedToFace);
    EXPECT_EQ(view->activeSketch()->attachment().hostFaceRef.bodyFeatureTag, tag);
    expectFrame(view->activeSketch()->plane(), *frame);
}

TEST_F(SketchPlacement, TiltedDatumAxisPickProjectsOntoPlaneBeforeRotation) {
    const auto axis = addFeature(FeatureKind::DatumAxis, R"({"direction":[1,1,2]})");
    window->executeCommand("UG_SKETCH_CREATE");
    panel->activateCollector("refDirection");
    QApplication::processEvents();
    view->setStandardView({0, 0, -1}, {0, 1, 0});
    view->fitViewToScene();
    QTest::mouseClick(view, Qt::LeftButton, Qt::NoModifier, view->rect().center() + QPoint(15, -15));
    const auto refs = panel->collectorRefs("refDirection");
    ASSERT_EQ(refs.size(), 1u);
    EXPECT_EQ(refs.front().bodyFeatureTag, axis);
    ASSERT_TRUE(view->sketchPlacementPreview());
    expectVector(view->sketchPlacementPreview()->xAxis, Vec3{1, 1, 0}.normalized());
    panel->setTextValue("inPlaneAngleDeg", "45");
    ASSERT_TRUE(view->sketchPlacementPreview());
    expectVector(view->sketchPlacementPreview()->xAxis, {0, 1, 0});
}

TEST_F(SketchPlacement, EnterConfirmsSnappedOriginAndUndoRedoKeepItsDependency) {
    auto& doc = window->partDoc();
    const auto tag = addFeature(FeatureKind::Block, R"({"dx":40,"dy":20,"dz":8})");
    const auto* body = doc.primarySolidBody();
    ASSERT_NE(body, nullptr);
    int index = 0;
    for (int i = 1; i <= body->brep.edgeCount(); ++i) {
        if ((body->brep.inspectEdge(i).midPt - Vec3{20, 0, 8}).lengthSq() < 1e-8) index = i;
    }
    ASSERT_GT(index, 0);
    auto origin = body->brep.makeEdgeRef(index, tag);
    origin.sceneBodyTag = body->bodyTag;
    origin.exactPickPoint = origin.centroid;
    origin.hasExactPickPoint = true;
    window->executeCommand("UG_SKETCH_CREATE");
    panel->setEnumIndex("originMode", 1);
    pick("originRef", origin);
    panel->setTextValue("originOffsetU", "2+1");
    ASSERT_TRUE(view->sketchPlacementPreview());
    expectVector(view->sketchPlacementPreview()->origin, {23, 0, 0});
    QTest::keyClick(view, Qt::Key_Return);
    ASSERT_TRUE(view->isInSketchTask());
    const auto sketch = doc.features().back().tag;
    window->executeCommand("UG_SKETCH_FINISH");
    ASSERT_TRUE(doc.performUndo());
    EXPECT_EQ(doc.findFeature(sketch), nullptr);
    ASSERT_TRUE(doc.performRedo());
    ASSERT_EQ(doc.updateFeatureAtomic(tag, R"({"dx":60,"dy":20,"dz":8})"), ErrorCode::Ok);
    ASSERT_NE(doc.findFeature(sketch), nullptr);
    expectVector(doc.findFeature(sketch)->ownedSketch->plane().origin, {33, 0, 0});
}

TEST_F(SketchPlacement, InvalidFaceAndMissingPathKeepDialogOpenUntilCorrected) {
    addFeature(FeatureKind::Cylinder, R"({"diameter":20,"height":8})");
    const auto* body = window->partDoc().primarySolidBody();
    ASSERT_NE(body, nullptr);
    int side = 0;
    for (int i = 1; i <= body->brep.faceCount(); ++i)
        if (body->brep.inspectFace(i).kind == AnalyticSurfaceKind::Cylinder) side = i;
    ASSERT_GT(side, 0);
    auto face = body->brep.makeFaceRef(side, body->ownerFeatureTag);
    face.sceneBodyTag = body->bodyTag;
    const auto before = window->partDoc().features().size();
    window->executeCommand("UG_SKETCH_CREATE");
    auto* alert = panel->findChild<QLabel*>("NxStatusBanner");
    ASSERT_NE(alert, nullptr);
    pick("hostPlane", face);
    emit panel->okRequested();
    EXPECT_FALSE(view->sketchPlacementPreview());
    EXPECT_TRUE(alert->isVisible());
    EXPECT_TRUE(alert->text().contains("所选表面不是平面"));
    EXPECT_TRUE(panel->isCommandActive());
    panel->setEnumIndex("sketchType", 1);
    emit panel->applyRequested();
    EXPECT_FALSE(view->sketchPlacementPreview());
    EXPECT_TRUE(alert->text().contains("请选择一条三维边或空间曲线作为草图路径"));
    EXPECT_EQ(window->partDoc().features().size(), before);
    EXPECT_FALSE(view->isInSketchTask());
    ASSERT_TRUE(panel->isCommandActive());
    panel->setEnumIndex("sketchType", 0);
    panel->setEnumIndex("planeMethod", 1);
    EXPECT_FALSE(alert->isVisible());
    expectPreview(CoordinateSystem::worldXY());
}

TEST_F(SketchPlacement, PathMidpointAndTangentEnterSketchOnApply) {
    const auto tag = addFeature(FeatureKind::Block, R"({"dx":35,"dy":26,"dz":8})");
    const auto* body = window->partDoc().primarySolidBody();
    ASSERT_NE(body, nullptr);
    auto edge = body->brep.makeEdgeRef(1, tag);
    edge.sceneBodyTag = body->bodyTag;
    const auto info = body->brep.inspectEdge(1);
    view->setDatumDisplayVisible(false);
    window->executeCommand("UG_SKETCH_CREATE");
    panel->setEnumIndex("sketchType", 1);
    ASSERT_NE(panel->activeCollector(), nullptr);
    ASSERT_EQ(panel->activeCollector()->slotKey(), "pathEdge");
    EXPECT_TRUE(panel->hasUnfilledRequiredCollectors());
    auto invalid = edge;
    invalid.transientIndex = body->brep.edgeCount() + 1;
    emit view->entityPicked(invalid, false);
    emit panel->okRequested();
    ASSERT_TRUE(panel->isCommandActive());
    EXPECT_FALSE(view->sketchPlacementPreview());
    emit view->entityPicked(edge, false);
    expectDirectionSlot(0, true);
    const auto start = view->sketchPlacementPreview();
    ASSERT_TRUE(start);
    panel->setTextValue("pathPercent", "100");
    ASSERT_TRUE(view->sketchPlacementPreview());
    expectVector(view->sketchPlacementPreview()->origin - start->origin, start->zAxis * info.lengthMm);
    panel->setTextValue("pathPercent", "101");
    EXPECT_FALSE(view->sketchPlacementPreview());
    panel->setTextValue("pathPercent", "50");
    const auto frame = view->sketchPlacementPreview();
    ASSERT_TRUE(frame);
    expectVector(frame->origin, (info.startPt + info.endPt) * 0.5);
    EXPECT_NEAR(std::abs(frame->zAxis.dot(info.midTangent)), 1.0, 1e-7);
    toggle("pathFlipNormal");
    ASSERT_TRUE(view->sketchPlacementPreview());
    expectVector(view->sketchPlacementPreview()->zAxis, -frame->zAxis);
    emit panel->applyRequested();
    ASSERT_TRUE(view->isInSketchTask());
    EXPECT_FALSE(view->isDatumDisplayVisible());
    EXPECT_FALSE(view->sketchPlacementPreview());
    EXPECT_FALSE(panel->isCommandActive());
    expectVector(view->activeSketch()->plane().origin, frame->origin);
    expectVector(view->activeSketch()->plane().zAxis, -frame->zAxis);
    const auto& feature = window->partDoc().features().back();
    EXPECT_EQ(feature.parentTags, std::vector<SafeTag>{tag});
    ASSERT_FALSE(feature.topoRefs.empty());
    EXPECT_EQ(feature.topoRefs.front().kind, SubshapeKind::Edge);
}

TEST_F(SketchPlacement, ReattachPreviewsCustomDatumAndCreateFinishesCurrentTask) {
    const auto tag = addFeature(FeatureKind::DatumPlane, R"({"offsetMm":18,"angleDeg":30})");
    const auto plane = window->partDoc().activeDatums().back().csys;
    view->setDatumDisplayVisible(false);
    window->executeCommand("UG_SKETCH_CREATE");
    emit panel->okRequested();
    ASSERT_TRUE(view->isInSketchTask());
    const auto count = window->partDoc().features().size();
    window->executeCommand("UG_SKETCH_REATTACH");
    ASSERT_TRUE(view->isDatumDisplayVisible());
    panel->setEnumIndex("planePreset", 1);
    expectPreview(CoordinateSystem::worldYZ());
    panel->activateCollector("hostFace");
    emit view->datumPlanePicked(tag, plane);
    expectPreview(plane);
    emit panel->okRequested();
    EXPECT_FALSE(view->sketchPlacementPreview());
    EXPECT_FALSE(view->isDatumDisplayVisible());
    ASSERT_FALSE(panel->isCommandActive());
    const auto& rec = window->partDoc().features().back();
    ASSERT_TRUE(rec.ownedSketch);
    expectFrame(rec.ownedSketch->plane(), plane);
    EXPECT_EQ(rec.parentTags, std::vector<SafeTag>{tag});
    EXPECT_EQ(window->partDoc().features().size(), count);

    window->executeCommand("UG_SKETCH_CREATE");
    emit panel->okRequested();
    ASSERT_TRUE(view->isInSketchTask());
    window->executeCommand("UG_SKETCH_CREATE");
    EXPECT_FALSE(view->isInSketchTask());
    EXPECT_EQ(window->currentWorkbench(), AppWorkbench::Modeling);
    EXPECT_TRUE(view->sketchPlacementPreview());
    emit panel->cancelRequested();
    EXPECT_EQ(window->partDoc().features().size(), count + 1);
}

TEST_F(SketchPlacement, PicksThroughVisibleSketchAndRegeneratesTwoPointDirection) {
    auto& doc = window->partDoc();
    const auto region = addProfile({0, 0}, {150, 150});
    const auto block = addFeature(FeatureKind::Block, R"({"corner":[80,90,5],"dx":40,"dy":30,"dz":24})");
    const auto cylinder = addFeature(FeatureKind::Cylinder, R"({"diameter":20,"height":36,
        "csys":{"origin":[82,50,17],"xAxis":[0,1,0],"yAxis":[0,0,1],"zAxis":[1,0,0]}})");
    ASSERT_EQ(doc.activeBodies().size(), 2u);
    view->setSketchDisplayVisible(true);
    view->setOrthographicProjection(true);
    view->setStandardView({-1,-1,-1}, {0,0,1});
    view->fitViewToScene();
    // X-ray removes solid occlusion. The same ray selects the Z=0 profile outside BlockUI.
    view->setRenderStyle(RenderStyleMode::TranslucentXRay);
    const Vec3 top{100,105,29}, side{100,120,17};
    clickWorld(side);
    ASSERT_EQ(view->selectedSketchRegions().size(), 1u);
    EXPECT_EQ(view->selectedSketchRegions().front().first, region);
    view->clearSelection();

    window->executeCommand("UG_SKETCH_CREATE");
    QApplication::processEvents();
    clickWorld(top);
    const auto host = panel->collectorRefs("hostPlane");
    ASSERT_EQ(host.size(), 1u);
    ASSERT_EQ(host.front().bodyFeatureTag, block);
    ASSERT_TRUE(view->sketchPlacementPreview());
    expectVector(view->sketchPlacementPreview()->origin, top);
    expectDirectionSlot(0, true);

    // No collector activation, modifiers or selection-filter changes between clicks.
    clickWorld(side);
    expectDirection({0,1,0});
    auto refs = panel->collectorRefs("refDirection");
    ASSERT_EQ(refs.size(), 1u);
    EXPECT_EQ(refs.front().surfKind, AnalyticSurfaceKind::Plane);
    clickWorld({100,56,25});
    expectDirection({1,0,0});
    refs = panel->collectorRefs("refDirection");
    ASSERT_EQ(refs.size(), 1u);
    EXPECT_EQ(refs.front().surfKind, AnalyticSurfaceKind::Cylinder);
    EXPECT_EQ(refs.front().bodyFeatureTag, cylinder);
    clickWorld({118,56,25});
    expectDirection({1,0,0});
    refs = panel->collectorRefs("refDirection");
    ASSERT_EQ(refs.size(), 1u);
    EXPECT_EQ(refs.front().curveKind, AnalyticCurveKind::Circle);
    clickWorld({120,100,29});
    refs = panel->collectorRefs("refDirection");
    ASSERT_EQ(refs.size(), 1u);
    ASSERT_EQ(refs.front().kind, SubshapeKind::Edge);
    ASSERT_EQ(refs.front().curveKind, AnalyticCurveKind::Line);
    const auto* body = doc.findBody(refs.front().sceneBodyTag);
    ASSERT_NE(body, nullptr);
    const auto edge = body->brep.inspectEdge(refs.front().transientIndex);
    expectDirection((edge.endPt - edge.startPt).normalized());

    const Vec3 p1{120,90,29}, p2{80,120,29};
    clickWorld(p1);
    expectDirectionSlot(1, false);
    ASSERT_TRUE(hasHighlightedPoint());
    panel->activeCollector()->clearRefs();
    expectDirectionSlot(0, true);
    EXPECT_FALSE(hasHighlightedPoint());
    clickWorld(p1);
    expectDirectionSlot(1, false);
    expectPickerColors();
    auto* alert = panel->findChild<QLabel*>("NxStatusBanner");
    ASSERT_NE(alert, nullptr);
    EXPECT_TRUE(alert->text().contains("第 2 个点"));
    QTest::keyClick(view, Qt::Key_Return);
    ASSERT_TRUE(panel->isCommandActive());
    EXPECT_FALSE(view->isInSketchTask());
    clickWorld(p1);
    expectDirectionSlot(1, false);
    EXPECT_TRUE(alert->text().contains("两点重合"));
    clickWorld(p2);
    expectDirectionSlot(2, true);
    EXPECT_TRUE(panel->currentStepCue().instruction.contains("两点向量"));
    ASSERT_TRUE(view->sketchPlacementPreview());
    expectVector(view->sketchPlacementPreview()->xAxis, (p2 - p1).normalized());
    expectPickerColors();

    clickWorld(p2); // A third point starts over. A face replaces a pending point.
    expectDirectionSlot(1, false);
    clickWorld(side);
    expectDirection({0,1,0});
    clickWorld(p1);
    clickWorld(p2);
    expectDirectionSlot(2, true);
    ASSERT_EQ(panel->collectorRefs("hostPlane").size(), 1u);
    EXPECT_EQ(panel->collectorRefs("hostPlane").front().transientIndex, host.front().transientIndex);
    emit panel->okRequested();
    ASSERT_TRUE(view->isInSketchTask());
    EXPECT_EQ(window->currentWorkbench(), AppWorkbench::SketchTask);
    expectVector(view->activeSketch()->plane().xAxis, (p2 - p1).normalized());
    const auto tag = doc.features().back().tag;
    window->executeCommand("UG_SKETCH_FINISH");
    ASSERT_TRUE(doc.performUndo());
    ASSERT_EQ(doc.findFeature(tag), nullptr);
    ASSERT_TRUE(doc.performRedo());
    ASSERT_EQ(doc.regenerateAll(), ErrorCode::Ok);
    const auto path = registry.filePath("adaptive.rgcad").toStdString();
    ASSERT_TRUE(doc.saveToUgnxFile(path));
    PartDocument loaded("Reload");
    ASSERT_TRUE(loaded.loadFromUgnxFile(path));
    const auto* saved = loaded.findFeature(tag);
    ASSERT_NE(saved, nullptr);
    ASSERT_EQ(saved->topoRefs.size(), 3u);
    EXPECT_EQ(saved->topoRefs[1].kind, SubshapeKind::Vertex);
    EXPECT_EQ(saved->topoRefs[2].kind, SubshapeKind::Vertex);
    expectVector(saved->ownedSketch->plane().xAxis, (p2 - p1).normalized());
    ASSERT_EQ(loaded.updateFeatureAtomic(block, R"({"corner":[80,90,5],"dx":60,"dy":30,"dz":28})"), ErrorCode::Ok);
    const auto& moved = loaded.findFeature(tag)->ownedSketch->plane();
    expectVector(moved.origin, {110,105,33});
    expectVector(moved.xAxis, Vec3{-60,30,0}.normalized());
}

TEST_F(SketchPlacement, OptionalDirectionAllowsMiddleClickAndReattachFollowsSnappedMidpoints) {
    auto& doc = window->partDoc();
    const auto block = addFeature(FeatureKind::Block, R"({"dx":40,"dy":20,"dz":8})");
    auto pickTop = [&] {
        QApplication::processEvents();
        view->setOrthographicProjection(true);
        view->setStandardView({0,0,-1}, {0,1,0});
        view->fitViewToScene();
        clickWorld({20,10,8});
        expectDirectionSlot(0, true);
    };
    window->executeCommand("UG_SKETCH_CREATE");
    pickTop();
    QTest::mouseClick(view, Qt::MiddleButton, Qt::NoModifier, view->rect().center());
    ASSERT_TRUE(view->isInSketchTask());
    const auto tag = doc.features().back().tag;
    window->executeCommand("UG_SKETCH_REATTACH");
    pickTop();
    ASSERT_EQ(panel->collectorRefs("hostFace").size(), 1u);
    view->setPointSnapMode(PointSnapMode::Midpoint);
    clickWorld({29,0,8});
    expectDirectionSlot(1, false);
    clickWorld({40,7,8});
    expectDirectionSlot(2, true);
    panel->setEnumIndex("refAxisMode", 1);
    toggle("flipNormal");
    toggle("flipRefAxis");
    ASSERT_TRUE(view->sketchPlacementPreview());
    expectVector(view->sketchPlacementPreview()->zAxis, {0,0,-1});
    expectVector(view->sketchPlacementPreview()->yAxis, Vec3{-20,-10,0}.normalized());
    emit panel->okRequested();
    ASSERT_FALSE(panel->isCommandActive());
    const auto placement = nlohmann::json::parse(doc.findFeature(tag)->paramsJson).at("sketchPlacement");
    EXPECT_EQ(placement.at("directionStartSnap"), "mid");
    EXPECT_EQ(placement.at("directionEndSnap"), "mid");
    ASSERT_EQ(doc.updateFeatureAtomic(block, R"({"dx":60,"dy":20,"dz":8})"), ErrorCode::Ok);
    expectVector(doc.findFeature(tag)->ownedSketch->plane().yAxis, Vec3{-30,-10,0}.normalized());
}

TEST_F(SketchPlacement, PrincipalAxesAndPlaneNormalsReplaceParallelDirectionsInPlace) {
    const auto plane = addFeature(FeatureKind::DatumPlane, R"({"origin":[-20,-20,23],"displayHalfSizeMm":10})");
    const auto csys = window->partDoc().activeDatums().front().featureTag;
    window->executeCommand("UG_SKETCH_CREATE");
    QApplication::processEvents();
    view->setOrthographicProjection(true);
    view->setStandardView({-1,-1,-1}, {0,0,1});
    view->fitViewToScene();
    clickWorld({-20,-20,23});
    ASSERT_EQ(panel->collectorRefs("hostPlane").size(), 1u);
    ASSERT_EQ(panel->collectorRefs("hostPlane").front().bodyFeatureTag, plane);
    expectDirectionSlot(0, true);
    const double s = std::clamp(view->cameraDistance() * 0.14, 18.0, 65.0);
    const Vec3 x{1,0,0}, y{0,1,0}, z{0,0,1};
    for (const auto axis : {z, y, x}) {
        clickWorld(axis * (s * 0.8));
        const auto refs = panel->collectorRefs("refDirection");
        ASSERT_EQ(refs.size(), 1u);
        EXPECT_EQ(refs.front().bodyFeatureTag, csys);
        EXPECT_EQ(refs.front().kind, SubshapeKind::Edge);
        expectVector(refs.front().direction, axis);
        if (axis.z == 0) {
            expectDirection(axis);
        } else {
            auto* alert = panel->findChild<QLabel*>("NxStatusBanner");
            ASSERT_NE(alert, nullptr);
            EXPECT_TRUE(alert->text().contains("所选参考方向与草图平面法向平行"));
            EXPECT_FALSE(view->sketchPlacementPreview());
            emit panel->okRequested();
            ASSERT_TRUE(panel->isCommandActive());
            expectDirectionSlot(1, false);
        }
    }
    clickWorld((y + z) * (s * 0.31));
    expectDirection(x);
    ASSERT_EQ(panel->collectorRefs("refDirection").size(), 1u);
    EXPECT_EQ(panel->collectorRefs("refDirection").front().kind, SubshapeKind::Face);
    clickWorld((z + x) * (s * 0.31));
    expectDirection(y);
    clickWorld({-20,-20,23});
    expectDirectionSlot(1, false);
    ASSERT_EQ(panel->collectorRefs("refDirection").size(), 1u);
    EXPECT_EQ(panel->collectorRefs("refDirection").front().bodyFeatureTag, plane);
    panel->activeCollector()->clearRefs();
    expectDirectionSlot(0, true);
    panel->activateCollector("hostPlane");
    clickWorld((x + y) * (s * 0.31));
    expectDirectionSlot(0, true);
    expectPreview(CoordinateSystem::worldXY());
}

TEST_F(SketchPlacement, ExtrudeAndRevolveOnlyAcceptSketchRegionsWhilePickingProfiles) {
    addProfile({5,2}, {35,18});
    const auto block = addFeature(FeatureKind::Block, R"({"dx":40,"dy":20,"dz":8})");
    view->setOrthographicProjection(true);
    view->setStandardView({0,0,-1}, {0,1,0});
    view->fitViewToScene();
    view->setRenderStyle(RenderStyleMode::TranslucentXRay);
    view->setSketchDisplayVisible(true);
    const Vec3 point{29,14,8};
    for (bool extrude : {true, false}) {
        SCOPED_TRACE(extrude ? "untilFace" : "axisRef");
        QSignalSpy regionPicks(view, &Viewport3D::sketchRegionPicked);
        window->executeCommand(extrude ? "UG_MODELING_EXTRUDED_FEATURE" : "UG_MODELING_REVOLVED_FEATURE");
        QApplication::processEvents();
        panel->activateCollector("profile3DRefs");
        clickWorld(point);
        ASSERT_EQ(regionPicks.count(), 1);
        const auto ids = panel->textValue("sketchRegionIds");
        ASSERT_FALSE(ids.isEmpty());
        const QString slot = extrude ? "untilFace" : "axisRef";
        if (extrude) panel->setEnumIndex("limitType", 4);
        else panel->activateCollector(slot);
        ASSERT_NE(panel->activeCollector(), nullptr);
        ASSERT_EQ(panel->activeCollector()->slotKey(), slot);
        clickWorld(point);
        EXPECT_EQ(regionPicks.count(), 1);
        const auto refs = panel->collectorRefs(slot);
        ASSERT_EQ(refs.size(), 1u);
        EXPECT_EQ(refs.front().kind, SubshapeKind::Face);
        EXPECT_EQ(refs.front().bodyFeatureTag, block);
        EXPECT_EQ(panel->textValue("sketchRegionIds"), ids);
        if (!extrude) EXPECT_EQ(panel->enumIndex("axisPreset"), 3);
        emit panel->cancelRequested();
        view->clearSelection();
        clickWorld(point);
        EXPECT_EQ(regionPicks.count(), 2);
        view->clearSelection();
    }
}
} // namespace ugnx::ui
