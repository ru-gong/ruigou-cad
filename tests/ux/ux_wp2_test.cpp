#include "ugnx/ui/main_window.h"
#include "ugnx/ui/viewport_3d.h"
#include "ugnx/ui/viewport_hud.h"
#include "ugnx/ui/ui_design_tokens.h"

#include <QActionGroup>
#include <QApplication>
#include <QCheckBox>
#include <QDialog>
#include <QMenu>
#include <QPointingDevice>
#include <QPushButton>
#include <QScopeGuard>
#include <QSettings>
#include <QSignalSpy>
#include <QTest>
#include <QToolButton>
#include <QWindow>
#include <QtTest/qtestspontaneevent.h>
#include <gtest/gtest.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <set>

namespace ugnx::ui {

class UX_WP2 : public ::testing::Test {
protected:
    std::shared_ptr<PartDocument> part = std::make_shared<PartDocument>("WP2");
    AssemblyDocument assembly;
    Sketch sketch;
    Viewport3D viewport;

    void SetUp() override {
        viewport.setPartDocument(part.get());
        viewport.resize(900, 580);
        viewport.show();
        QApplication::processEvents();
    }

    QToolButton* button(const QString& id) { return viewport.findChild<QToolButton*>(id); }
    Vec3 cameraUp() const { return viewport.camUp_; }
    Vec3 cameraForward() const { return viewport.camForward_; }
    bool badgeReady() const { return viewport.cursorBadgeReady_; }
    bool waitForBadge() {
        // Keep Cocoa's physical pointer from interrupting the synthetic dwell.
        struct DwellFilter final : QObject {
            bool eventFilter(QObject* target, QEvent* event) override {
                const auto type = event->type();
                if (!event->spontaneous() || (type != QEvent::Leave && type != QEvent::Enter &&
                    type != QEvent::HoverMove && type != QEvent::HoverLeave &&
                    type != QEvent::HoverEnter && type != QEvent::MouseMove)) return false;
                if (auto* widget = qobject_cast<QWidget*>(target))
                    widget->setAttribute(Qt::WA_UnderMouse, true);
                return true;
            }
        } filter;
        if (auto* window = viewport.windowHandle()) window->installEventFilter(&filter);
        viewport.installEventFilter(&filter);
        return QTest::qWaitFor([&] { return badgeReady(); }, 1500);
    }
    int badgeTimerId() const { return viewport.cursorBadgeTimer_.timerId(); }
    int badgeDelay() const { return viewport.cursorBadgeTimer_.interval(); }
    bool badgeAllowed() const { return viewport.canShowCursorBadge(); }
    void setHover(const PickHit& hit) { viewport.hoverHit_ = hit; }
    void moveMouse(QPoint pos) {
        QMouseEvent move(QEvent::MouseMove, pos, viewport.mapToGlobal(pos), Qt::NoButton, Qt::NoButton, Qt::NoModifier);
        QApplication::sendEvent(&viewport, &move);
    }
    void rightMouse(QEvent::Type type, QPoint offset = {}, Qt::KeyboardModifiers mods = Qt::NoModifier,
                    const QPointingDevice* device = QPointingDevice::primaryPointingDevice()) {
        const QPoint pos = viewport.rect().center() + offset;
        QMouseEvent event(type, pos, viewport.mapToGlobal(pos),
                          type == QEvent::MouseMove ? Qt::NoButton : Qt::RightButton,
                          type == QEvent::MouseButtonRelease ? Qt::NoButton : Qt::RightButton, mods, device);
        QApplication::sendEvent(&viewport, &event);
    }
    QPointF projected(Vec3 point) const { return viewport.worldToScreen(point); }
    bool radialVisible() const { return viewport.radialMenuActive_; }
    bool strokePending() const { return !viewport.strokePointsUV_.empty(); }

    void renderSketch() {
        QImage image(viewport.size(), QImage::Format_ARGB32_Premultiplied);
        image.fill(Qt::transparent);
        QPainter painter(&image);
        viewport.drawSketchCanvasOverlay(painter);
    }
    QImage renderPlacement() {
        QImage image(viewport.size(), QImage::Format_ARGB32);
        image.fill(Qt::transparent);
        QPainter painter(&image);
        painter.setRenderHint(QPainter::Antialiasing);
        viewport.drawSketchPlacementPreview(painter);
        painter.end();
        return image;
    }
    QRectF dimensionRect(int id) const { return viewport.sketchDimensionRects_.at(id); }
    int dimensionAt(QPoint p) const { return viewport.sketchDimensionAt(p); }
};

TEST_F(UX_WP2, ToolbarDispatchesCommandsAndMirrorsHostState) {
    auto* toolbar = viewport.findChild<HeadsUpViewToolbar*>();
    ASSERT_NE(toolbar, nullptr);
    EXPECT_TRUE(toolbar->isVisible());
    EXPECT_EQ(toolbar->height(), ds::size::hudBarH);
    EXPECT_EQ(toolbar->y(), 8);
    EXPECT_LE(std::abs(toolbar->geometry().center().x() - viewport.rect().center().x()), 1);
    QSignalSpy commands(&viewport, &Viewport3D::radialCommandTriggered);
    for (const char* id : {"UG_VIEW_FIT", "UG_VIEW_SNAP_ORTHO", "UG_VIEW_SECTION_TOGGLE",
                           "UG_WCS_DISPLAY", "UG_ANALYZE_MEASURE"}) {
        auto* b = button(QString::fromLatin1(id));
        ASSERT_NE(b, nullptr);
        QTest::mouseClick(b, Qt::LeftButton);
        ASSERT_EQ(commands.size(), 1);
        EXPECT_EQ(commands.takeFirst().front().toString(), QString::fromLatin1(id));
    }
    for (auto [id, mode] : std::array{
             std::pair{"UG_VIEW_SHADED_EDGES", RenderStyleMode::ShadedWithEdges},
             std::pair{"UG_VIEW_SHADED_ONLY", RenderStyleMode::ShadedOnly},
             std::pair{"UG_VIEW_WIREFRAME", RenderStyleMode::Wireframe},
             std::pair{"UG_VIEW_WIREFRAME_DIMMED", RenderStyleMode::WireframeDimmedHidden},
             std::pair{"UG_VIEW_XRAY", RenderStyleMode::TranslucentXRay},
             std::pair{"UG_ANALYZE_ZEBRA", RenderStyleMode::ZebraAnalysis}}) {
        viewport.setRenderStyle(mode);
        auto* action = toolbar->findChild<QAction*>(QString::fromLatin1(id));
        ASSERT_NE(action, nullptr);
        EXPECT_TRUE(action->isChecked());
        ASSERT_NE(action->actionGroup(), nullptr);
        EXPECT_EQ(action->actionGroup()->checkedAction(), action);
        action->trigger();
        ASSERT_EQ(commands.size(), 1);
        EXPECT_EQ(commands.takeFirst().front().toString(), action->objectName());
    }
    auto* orientation = button(QStringLiteral("ViewOrientation"));
    ASSERT_NE(orientation, nullptr);
    ASSERT_NE(orientation->menu(), nullptr);
    EXPECT_EQ(orientation->menu()->actions().size(), 11);
    for (auto* action : orientation->menu()->actions()) {
        action->trigger();
        ASSERT_EQ(commands.size(), 1);
        EXPECT_EQ(commands.takeFirst().front().toString(), action->data().toString());
    }
    viewport.setDynamicSectionEnabled(true);
    viewport.setWcsVisible(true);
    EXPECT_TRUE(button(QStringLiteral("UG_VIEW_SECTION_TOGGLE"))->isChecked());
    EXPECT_TRUE(button(QStringLiteral("UG_WCS_DISPLAY"))->isChecked());
    for (const auto& id : {QStringLiteral("DatumVisibility"), QStringLiteral("SketchVisibility")}) {
        ASSERT_NE(button(id), nullptr);
        EXPECT_TRUE(button(id)->isChecked());
        QTest::mouseClick(button(id), Qt::LeftButton);
        EXPECT_FALSE(button(id)->isChecked());
    }
    EXPECT_FALSE(viewport.isDatumDisplayVisible());
    EXPECT_FALSE(viewport.isSketchDisplayVisible());
    EXPECT_TRUE(commands.isEmpty());
    auto* finish = button(QStringLiteral("UG_SKETCH_FINISH"));
    ASSERT_NE(finish, nullptr);
    EXPECT_FALSE(finish->isVisible());
    viewport.enterSketchTask(&sketch, 1);
    EXPECT_TRUE(finish->isVisible());
    QTest::mouseClick(finish, Qt::LeftButton);
    ASSERT_EQ(commands.size(), 1);
    EXPECT_EQ(commands.front().front().toString(), QStringLiteral("UG_SKETCH_FINISH"));
    viewport.exitSketchTask();
    EXPECT_FALSE(finish->isVisible());
    viewport.setHudToolbarVisible(false);
    EXPECT_FALSE(toolbar->isVisible());
    viewport.setHudToolbarVisible(true);
    EXPECT_TRUE(toolbar->isVisible());
}

TEST_F(UX_WP2, SelectionChipCountsClearsAndLeavesSlotsWithTheirOwner) {
    auto* chip = viewport.findChild<SelectionChip*>();
    ASSERT_NE(chip, nullptr);
    EXPECT_FALSE(chip->isVisible());
    TopoRef face, face2, edge, vertex, solid, component;
    face2.transientIndex = 2;
    edge.kind = SubshapeKind::Edge;
    vertex.kind = SubshapeKind::Vertex;
    solid.kind = component.kind = SubshapeKind::Solid;
    component.componentInstanceTag = 12;
    viewport.setCurrentSelection({face, face2});
    EXPECT_EQ(viewport.selectionSummaryText(), QStringLiteral("2 个面"));
    EXPECT_TRUE(chip->isVisible());
    viewport.setCurrentSelection({edge, solid, component, face2, vertex, face});
    EXPECT_EQ(viewport.selectionSummaryText(), QStringLiteral("2 个面 · 1 条边 · 1 个点 · 1 个实体 · 1 个组件"));
    viewport.resize(750, 430);
    EXPECT_EQ(chip->geometry().right(), viewport.width() - 13);
    EXPECT_EQ(chip->geometry().bottom(), viewport.height() - 13);
    QSignalSpy clear(&viewport, &Viewport3D::selectionClearRequested);
    auto* close = chip->findChild<QToolButton*>(QStringLiteral("ClearSelection"));
    ASSERT_NE(close, nullptr);
    QTest::mouseClick(close, Qt::LeftButton);
    EXPECT_TRUE(viewport.currentSelection().empty());
    EXPECT_TRUE(viewport.selectionSummaryText().isEmpty());
    EXPECT_FALSE(chip->isVisible());
    EXPECT_EQ(clear.size(), 1);
    viewport.setDualSlotHighlights({face, face2}, {edge});
    EXPECT_TRUE(chip->isVisible());
    EXPECT_EQ(chip->accessibleName(), QStringLiteral("选择槽 1：2 · 选择槽 2：1"));
    QTest::mouseClick(close, Qt::LeftButton);
    EXPECT_TRUE(chip->isVisible());
    EXPECT_EQ(clear.size(), 2);
    viewport.setDualSlotHighlights({}, {});
    EXPECT_FALSE(chip->isVisible());
}

TEST_F(UX_WP2, EscapeConsumesTransientBeforeEmittingIdle) {
    viewport.setPartMoveBodyTag(17);
    viewport.setCurrentSelection({TopoRef{}});
    QSignalSpy idle(&viewport, &Viewport3D::escapeIdle);
    QTest::keyClick(&viewport, Qt::Key_Escape);
    EXPECT_EQ(viewport.partMoveBodyTag(), kNullTag);
    EXPECT_EQ(idle.size(), 0);
    EXPECT_FALSE(viewport.currentSelection().empty());
    QTest::keyClick(&viewport, Qt::Key_Escape);
    EXPECT_EQ(idle.size(), 1);
    EXPECT_TRUE(viewport.currentSelection().empty());
}

TEST_F(UX_WP2, RightDragPansFromPressAndKeepsShortClicksAndEscapeDistinct) {
#ifdef Q_OS_MACOS
    EXPECT_TRUE(viewport.isTrackpadNavigationMode());
#else
    EXPECT_FALSE(viewport.isTrackpadNavigationMode());
#endif
    viewport.setTrackpadNavigationMode(true);
    QSignalSpy commands(&viewport, &Viewport3D::radialCommandTriggered);
    QSignalSpy menus(&viewport, &Viewport3D::contextMenuRequestedAt);
    QSignalSpy idle(&viewport, &Viewport3D::escapeIdle);
    const auto target = viewport.cameraTarget();
    const QPointF start = projected(target);
    rightMouse(QEvent::MouseButtonPress);
    rightMouse(QEvent::MouseMove, {2, 2});
    EXPECT_LT((target - viewport.cameraTarget()).length(), 1e-9);
    rightMouse(QEvent::MouseMove, {3, 2}, Qt::ControlModifier);
    EXPECT_EQ(viewport.cursor().shape(), Qt::SizeAllCursor);
    EXPECT_EQ((projected(target) - start).toPoint(), QPoint(3, 2));
    rightMouse(QEvent::MouseMove, {36, -8});
    rightMouse(QEvent::MouseButtonRelease, {36, -8});
    EXPECT_EQ((projected(target) - start).toPoint(), QPoint(36, -8));
    EXPECT_NE(viewport.cursor().shape(), Qt::SizeAllCursor);
    EXPECT_TRUE(menus.isEmpty());
    rightMouse(QEvent::MouseButtonPress);
    rightMouse(QEvent::MouseMove, {2, 2});
    rightMouse(QEvent::MouseButtonRelease, {2, 2});
    EXPECT_EQ(menus.size(), 1);
    rightMouse(QEvent::MouseButtonPress);
    rightMouse(QEvent::MouseMove, {13, 0});
    QTest::keyClick(&viewport, Qt::Key_Escape);
    rightMouse(QEvent::MouseMove, {44, 0});
    rightMouse(QEvent::MouseButtonRelease, {44, 0});
    EXPECT_EQ((projected(target) - start).toPoint(), QPoint(49, -8));
    EXPECT_NE(viewport.cursor().shape(), Qt::SizeAllCursor);
    EXPECT_TRUE(idle.isEmpty());
    EXPECT_TRUE(commands.isEmpty());
    EXPECT_EQ(menus.size(), 1);
}

TEST_F(UX_WP2, RightDragLatchesDeviceAndRadialModifiersAtPress) {
    QPointingDevice mouse("mouse", 501, QInputDevice::DeviceType::Mouse, QPointingDevice::PointerType::Generic,
                          QInputDevice::Capability::Position, 1, 3);
    QPointingDevice pad("touchpad", 502, QInputDevice::DeviceType::TouchPad, QPointingDevice::PointerType::Finger,
                        QInputDevice::Capability::Position, 5, 1);
    QSignalSpy commands(&viewport, &Viewport3D::radialCommandTriggered);
    const auto target = viewport.cameraTarget();
    for (auto mods : {Qt::NoModifier, Qt::ControlModifier, Qt::MetaModifier}) {
        viewport.setTrackpadNavigationMode(mods != Qt::NoModifier);
        rightMouse(QEvent::MouseButtonPress, {}, mods, mods == Qt::NoModifier ? &mouse : &pad);
        rightMouse(QEvent::MouseMove, {0, -13});
        EXPECT_FALSE(radialVisible());
        rightMouse(QEvent::MouseMove, {0, -14});
        EXPECT_TRUE(radialVisible());
        rightMouse(QEvent::MouseMove, {0, -40});
        rightMouse(QEvent::MouseButtonRelease, {0, -40});
        ASSERT_EQ(commands.size(), 1);
        EXPECT_EQ(commands.takeFirst().front().toString(), "UG_VIEW_FIT");
        EXPECT_LT((target - viewport.cameraTarget()).length(), 1e-9);
    }
    viewport.setTrackpadNavigationMode(false);
    rightMouse(QEvent::MouseButtonPress, {}, Qt::NoModifier, &pad);
    rightMouse(QEvent::MouseMove, {0, -40});
    rightMouse(QEvent::MouseButtonRelease, {0, -40});
    EXPECT_GT((target - viewport.cameraTarget()).length(), 1e-6);
    EXPECT_TRUE(commands.isEmpty());
}

TEST_F(UX_WP2, RightPanPreservesUnfinishedSketchUntilClick) {
    viewport.setTrackpadNavigationMode(true);
    viewport.setOrthographicProjection(true);
    viewport.enterSketchTask(&sketch, 1);
    viewport.setSketchTool(SketchInteractiveTool::StudioSpline);
    QTest::mouseClick(&viewport, Qt::LeftButton, {}, viewport.rect().center());
    ASSERT_TRUE(strokePending());
    const auto target = viewport.cameraTarget();
    const auto start = projected(target);
    rightMouse(QEvent::MouseButtonPress);
    rightMouse(QEvent::MouseMove, {-35, 24});
    rightMouse(QEvent::MouseButtonRelease, {-35, 24});
    EXPECT_TRUE(strokePending());
    EXPECT_EQ((projected(target) - start).toPoint(), QPoint(-35, 24));
    rightMouse(QEvent::MouseButtonPress);
    rightMouse(QEvent::MouseButtonRelease);
    EXPECT_FALSE(strokePending());
}

TEST_F(UX_WP2, TrackpadPreferenceAndViewActionStayInSync) {
    QSettings settings(QSettings::defaultFormat(), QSettings::UserScope, "UGNXStudio", "Studio4");
    const auto key = QStringLiteral("mouse/trackpadMode");
    QVariantMap saved;
    for (const auto& name : settings.allKeys()) saved.insert(name, settings.value(name));
    const auto restore = qScopeGuard([&] {
        for (const auto& name : settings.allKeys()) {
            if (saved.contains(name)) settings.setValue(name, saved.value(name));
            else settings.remove(name);
        }
    });
    const bool initial = !viewport.isTrackpadNavigationMode();
    settings.setValue(key, initial);
    MainWindow window;
    auto* action = window.findChild<QAction*>("TrackpadNavigationMode");
    ASSERT_TRUE(action && action->isCheckable());
    EXPECT_EQ(action->isChecked(), initial);
    EXPECT_EQ(window.viewport3D()->isTrackpadNavigationMode(), initial);
    window.setInteractivePromptsSuppressed(true);
    action->trigger();
    EXPECT_EQ(window.viewport3D()->isTrackpadNavigationMode(), !initial);
    EXPECT_EQ(settings.value(key).toBool(), initial);
    window.viewport3D()->setTrackpadNavigationMode(initial);
    EXPECT_EQ(action->isChecked(), initial);
    window.setInteractivePromptsSuppressed(false);
    action->trigger();
    EXPECT_EQ(settings.value(key).toBool(), !initial);

    QTimer timer;
    QObject::connect(&timer, &QTimer::timeout, [&] {
        auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget());
        if (!dialog) return;
        timer.stop();
        for (auto* box : dialog->findChildren<QCheckBox*>()) {
            if (!box->text().startsWith("触摸板模式")) continue;
            EXPECT_EQ(box->isChecked(), !initial);
            box->click();
            dialog->accept();
            return;
        }
        ADD_FAILURE() << "Missing trackpad preference";
        dialog->reject();
    });
    timer.start(10);
    window.executeCommand("UG_PREFERENCES_USER_INTERFACE");
    EXPECT_EQ(action->isChecked(), initial);
    EXPECT_EQ(window.viewport3D()->isTrackpadNavigationMode(), initial);
    EXPECT_EQ(settings.value(key).toBool(), initial);
}

TEST_F(UX_WP2, ContextBannerKeepsReturnAccessibleAtNarrowWidths) {
    auto* banner = viewport.findChild<InContextBanner*>();
    auto* toolbar = viewport.findChild<HeadsUpViewToolbar*>();
    ASSERT_NE(banner, nullptr);
    ASSERT_NE(toolbar, nullptr);
    EXPECT_FALSE(banner->isVisible());
    const auto name = QStringLiteral("101_箱体底座");
    const auto tag = assembly.addComponent(part, name.toStdString());
    viewport.setContextAssemblyForWorkPart(&assembly, tag);
    EXPECT_TRUE(banner->isVisible());
    EXPECT_TRUE(banner->accessibleName().contains(name));
    EXPECT_EQ(banner->y(), 40);
    viewport.setDisplayedComponentDof(ComponentDofInfo{});
    EXPECT_EQ(banner->y(), 70);
    viewport.setThemeMode(ThemeMode::HorizonDark);
    for (int width : {900, 640, 639, 460, 320}) {
        viewport.resize(width, 240);
        QApplication::processEvents();
        EXPECT_FALSE(banner->geometry().intersects(toolbar->geometry()));
        EXPECT_FALSE(toolbar->geometry().contains(viewport.rect().center()));
        EXPECT_TRUE(viewport.rect().contains(toolbar->geometry()));
        EXPECT_TRUE(viewport.rect().contains(banner->geometry()));
    }
    auto* back = banner->findChild<QPushButton*>(QStringLiteral("UG_ASSY_RETURN_PARENT"));
    ASSERT_NE(back, nullptr);
    EXPECT_TRUE(banner->rect().contains(back->geometry()));
    QSignalSpy commands(&viewport, &Viewport3D::radialCommandTriggered);
    QTest::mouseClick(back, Qt::LeftButton);
    ASSERT_EQ(commands.size(), 1);
    EXPECT_EQ(commands.front().front().toString(), QStringLiteral("UG_ASSY_RETURN_PARENT"));
    viewport.clearContextAssemblyForWorkPart();
    EXPECT_FALSE(banner->isVisible());
}

TEST_F(UX_WP2, CubePicksAll26DirectionsUsingTheDisplayedFaceCoordinates) {
    struct Face { QString name; Vec3 normal, u, v; };
    const std::array<Face, 6> faces{{
        {QStringLiteral("前"), {0,-1,0}, {1,0,0}, {0,0,1}},
        {QStringLiteral("后"), {0,1,0}, {-1,0,0}, {0,0,1}},
        {QStringLiteral("右"), {1,0,0}, {0,1,0}, {0,0,1}},
        {QStringLiteral("左"), {-1,0,0}, {0,-1,0}, {0,0,1}},
        {QStringLiteral("顶"), {0,0,1}, {1,0,0}, {0,1,0}},
        {QStringLiteral("底"), {0,0,-1}, {1,0,0}, {0,-1,0}}
    }};
    const QPoint center(viewport.width() - 76, 76);
    std::set<std::array<int, 3>> directions;
    for (const auto& face : faces) {
        for (int du : {-1,0,1}) for (int dv : {-1,0,1}) {
            const auto vector = face.normal + face.u * du + face.v * dv;
            directions.insert({qRound(vector.x), qRound(vector.y), qRound(vector.z)});
            const auto expected = vector.normalized();
            const auto actual = Viewport3D::viewCubeRegionDirection(face.name, 0.5 + du * 0.4, 0.5 + dv * 0.4);
            EXPECT_LT((expected - actual).length(), 1e-6);
            viewport.setStandardView(-face.normal, face.v);
            QTest::mouseClick(&viewport, Qt::LeftButton, Qt::NoModifier, center + QPoint(du*22, -dv*22));
            EXPECT_LT((cameraForward() + expected).length(), 1e-6);
        }
    }
    EXPECT_EQ(directions.size(), 26u);
    EXPECT_FALSE(Viewport3D::viewCubeLabelVisible(0.20));
    EXPECT_TRUE(Viewport3D::viewCubeLabelVisible(0.30));
    EXPECT_TRUE(Viewport3D::viewCubeLabelVisible(0.45));
}

TEST_F(UX_WP2, CubeHomePresetsAndRollButtonsUseCameraOperations) {
    const QPoint center(viewport.width() - 76, 76);
    auto click = [&](QPoint offset) { QTest::mouseClick(&viewport, Qt::LeftButton, Qt::NoModifier, center + offset); };
    viewport.setStandardView({0,1,0}, {0,0,1});
    const Vec3 initial = cameraUp();
    click({63,-44});
    EXPECT_NEAR(cameraUp().dot(initial), 0, 1e-6);
    click({44,-44});
    EXPECT_LT((cameraUp() - initial).length(), 1e-6);
    viewport.setTrimetricView();
    const Vec3 tri = cameraForward(), up = cameraUp();
    for (int i = 0; i < 4; ++i) viewport.rollView90(true);
    EXPECT_LT((cameraUp() - up).length(), 1e-6);
    EXPECT_LT((cameraForward() - tri).length(), 1e-6);
    click({-20,58});
    EXPECT_LT((cameraForward() - Vec3{-1,1,-1}.normalized()).length(), 1e-6);
    click({20,58});
    EXPECT_LT((cameraForward() - tri).length(), 1e-6);
    viewport.setStandardView({0,0,-1}, {0,1,0});
    click({-42,-44});
    EXPECT_LT((cameraForward() - tri).length(), 1e-6);
}

TEST_F(UX_WP2, HoverInspectsAnalyticTopologyAndAddsInstanceName) {
    FeatureRecord feature;
    feature.kind = FeatureKind::Cylinder;
    feature.name = "Boss";
    feature.paramsJson = R"({"diameter":47,"height":20,"booleanMode":0})";
    part->addFeature(std::move(feature), true);
    const auto* body = part->primarySolidBody();
    ASSERT_NE(body, nullptr);
    PickHit hit;
    hit.objectTag = body->bodyTag;
    hit.displayLabel = "Boss - Surface";
    hit.kind = SubshapeKind::Face;
    bool sawCylinder = false, sawPlane = false, sawCircle = false;
    for (int i = 1; i <= body->brep.faceCount(); ++i) {
        hit.subshapeIndex = i;
        setHover(hit);
        if (body->brep.inspectFace(i).kind == AnalyticSurfaceKind::Cylinder) {
            EXPECT_EQ(viewport.hoverSummaryText(), QStringLiteral("圆柱面 Ø47.00 mm · Boss"));
            sawCylinder = true;
        } else if (body->brep.inspectFace(i).kind == AnalyticSurfaceKind::Plane) {
            EXPECT_TRUE(viewport.hoverSummaryText().startsWith(QStringLiteral("平面 · 面积 ")));
            EXPECT_TRUE(viewport.hoverSummaryText().endsWith(QStringLiteral(" mm² · Boss")));
            sawPlane = true;
        }
    }
    hit.kind = SubshapeKind::Edge;
    for (int i = 1; i <= body->brep.edgeCount(); ++i) {
        hit.subshapeIndex = i;
        setHover(hit);
        if (body->brep.inspectEdge(i).kind == AnalyticCurveKind::Circle) {
            EXPECT_EQ(viewport.hoverSummaryText(), QStringLiteral("圆 Ø47.00 · Boss"));
            sawCircle = true;
        }
    }
    EXPECT_TRUE(sawCylinder && sawPlane && sawCircle);
    hit.componentInstanceTag = assembly.addComponent(part, "A-01");
    viewport.setAssemblyDocument(&assembly);
    hit.kind = SubshapeKind::Vertex;
    hit.hitPoint = {1,2,3};
    setHover(hit);
    EXPECT_EQ(viewport.hoverSummaryText(), QStringLiteral("顶点 (1.0, 2.0, 3.0) · Boss · A-01"));
    QEvent leave(QEvent::Leave);
    QApplication::sendEvent(&viewport, &leave);
    EXPECT_TRUE(viewport.hoverSummaryText().isEmpty());
}

TEST_F(UX_WP2, CursorPromptWaitsForDwellAndSuppressesTransientStates) {
    viewport.setAttribute(Qt::WA_UnderMouse, true);
    moveMouse({410, 260});
    viewport.setCursorPrompt(QStringLiteral("选择目标平面 (1/2)"));
    EXPECT_EQ(badgeDelay(), 300);
    EXPECT_FALSE(badgeReady());
    ASSERT_TRUE(waitForBadge());
    EXPECT_TRUE(badgeAllowed());
    moveMouse({viewport.width() - 76, 76});
    EXPECT_FALSE(badgeReady());
    EXPECT_FALSE(badgeAllowed());
    moveMouse({410, 260});
    QTest::mousePress(&viewport, Qt::MiddleButton, Qt::NoModifier, {410,260});
    EXPECT_FALSE(badgeAllowed());
    QTest::mouseRelease(&viewport, Qt::MiddleButton, Qt::NoModifier, {410,260});
    viewport.setCursorBadgeEnabled(false);
    EXPECT_FALSE(badgeAllowed());
    viewport.setCursorBadgeEnabled(true);
    viewport.enterSketchTask(&sketch, 1);
    EXPECT_FALSE(badgeAllowed());
    viewport.exitSketchTask();
    viewport.setAttribute(Qt::WA_UnderMouse, false);
    EXPECT_FALSE(badgeAllowed());
}

TEST_F(UX_WP2, MovingWithinOneFaceKeepsTheOriginalDwellTimer) {
    FeatureRecord feature;
    feature.kind = FeatureKind::Block;
    feature.name = "Base";
    feature.paramsJson = R"({"corner":[-30,-30,0],"dx":60,"dy":60,"dz":10,"booleanMode":0})";
    part->addFeature(std::move(feature), true);
    viewport.setStandardView({0,0,-1}, {0,1,0});
    viewport.fitViewToScene();
    viewport.setSelectionFilter(SelectionFilterKind::FaceOnly);
    viewport.setAttribute(Qt::WA_UnderMouse, true);
    const QPoint center = viewport.rect().center();
    moveMouse(center);
    ASSERT_TRUE(viewport.hoverSummaryText().startsWith(QStringLiteral("平面")));
    const int timer = badgeTimerId();
    ASSERT_NE(timer, -1);
    moveMouse(center + QPoint(8,4));
    EXPECT_EQ(timer, badgeTimerId());
    // Reproduce a tracking-area exit even on hosts with a stationary pointer.
    QTimer::singleShot(0, &viewport, [this, timer] {
        QEvent leave(QEvent::Leave);
        QSpontaneKeyEvent::setSpontaneous(&leave);
        qApp->notify(&viewport, &leave);
        EXPECT_TRUE(viewport.underMouse());
        EXPECT_EQ(badgeTimerId(), timer);
    });
    ASSERT_TRUE(waitForBadge());
    moveMouse({viewport.width() - 10, viewport.height() - 10});
    EXPECT_TRUE(viewport.hoverSummaryText().isEmpty());
    EXPECT_FALSE(badgeReady());
}

TEST_F(UX_WP2, HiddenModelSketchRegionsStopPickingAndDocumentGeometrySurvives) {
    FeatureRecord feature;
    feature.kind = FeatureKind::Sketch;
    feature.name = "Profile";
    feature.ownedSketch = std::make_shared<Sketch>();
    feature.ownedSketch->addRectangle2Point({-20,-20}, {20,20}, false);
    const auto tag = part->addFeature(std::move(feature), true);
    viewport.setDatumDisplayVisible(false);
    viewport.setStandardView({0,0,-1}, {0,1,0});
    const auto center = viewport.rect().center();
    QTest::mouseClick(&viewport, Qt::LeftButton, Qt::NoModifier, center);
    ASSERT_EQ(viewport.selectedSketchRegions().size(), 1u);
    EXPECT_EQ(viewport.selectedSketchRegions().front().first, tag);
    viewport.clearSelection();
    viewport.setSketchDisplayVisible(false);
    QTest::mouseClick(&viewport, Qt::LeftButton, Qt::NoModifier, center);
    EXPECT_TRUE(viewport.selectedSketchRegions().empty());
    const auto* record = part->findFeature(tag);
    ASSERT_NE(record, nullptr);
    EXPECT_FALSE(record->suppressed);
    EXPECT_EQ(record->ownedSketch->curves().size(), 4u);
    viewport.setSketchDisplayVisible(true);
    QTest::mouseClick(&viewport, Qt::LeftButton, Qt::NoModifier, center);
    EXPECT_EQ(viewport.selectedSketchRegions().size(), 1u);
}

TEST_F(UX_WP2, CollidingSketchDimensionsRemainIndividuallyPickable) {
    const int a = sketch.addPoint({-10, 0}), b = sketch.addPoint({10, 0});
    sketch.addLine(a, b);
    viewport.setSketchDisplayVisible(false);
    viewport.enterSketchTask(&sketch, 1);
    SketchDimension dim;
    dim.entityA = a;
    dim.entityB = b;
    dim.value = 20;
    const int first = sketch.addDimension(dim), second = sketch.addDimension(dim);
    renderSketch();
    const auto r1 = dimensionRect(first), r2 = dimensionRect(second);
    EXPECT_FALSE(r1.intersects(r2));
    EXPECT_EQ(dimensionAt(r1.center().toPoint()), first);
    EXPECT_EQ(dimensionAt(r2.center().toPoint()), second);
}

TEST_F(UX_WP2, SketchPlacementCanPickOverlappingPrincipalPlanesInIsometricView) {
    viewport.fitViewToScene();
    viewport.setIsometricView();
    viewport.setDatumDisplayVisible(true);
    viewport.setSketchPlacementCollector("hostPlane");
    ASSERT_FALSE(part->activeDatums().empty());
    const auto owner = part->activeDatums().front().featureTag;
    std::optional<CoordinateSystem> picked;
    QObject receiver;
    QObject::connect(&viewport, &Viewport3D::datumPlanePicked, &receiver,
                     [&](SafeTag tag, const CoordinateSystem& frame) {
                         EXPECT_EQ(tag, owner);
                         picked = frame;
                     });
    const double mid = std::clamp(viewport.cameraDistance() * 0.14, 18.0, 65.0) * 0.31;
    for (const auto& frame : {CoordinateSystem::worldXY(), CoordinateSystem::worldYZ(), CoordinateSystem::worldZX()}) {
        picked.reset();
        const QPoint center = projected(frame.toWorld({mid, mid})).toPoint();
        QTest::mouseClick(&viewport, Qt::LeftButton, Qt::NoModifier, center);
        ASSERT_TRUE(picked);
        EXPECT_NEAR((picked->xAxis - frame.xAxis).length(), 0, 1e-7);
        EXPECT_NEAR((picked->zAxis - frame.zAxis).length(), 0, 1e-7);
    }
}

TEST_F(UX_WP2, SketchPlacementUsesWarmColorsInBothThemes) {
    viewport.fitViewToScene();
    viewport.setIsometricView();
    for (auto mode : {ThemeMode::HorizonLight, ThemeMode::HorizonDark}) {
        viewport.setThemeMode(mode);
        viewport.setSketchPlacementPreview(CoordinateSystem::worldXY());
        const auto image = renderPlacement();
        int filled = 0, blue = 0;
        for (int y = 0; y < image.height(); ++y) {
            const auto* row = reinterpret_cast<const QRgb*>(image.constScanLine(y));
            for (int x = 0; x < image.width(); ++x) {
                const QRgb p = row[x];
                if (!qAlpha(p)) continue;
                ++filled;
                if (qBlue(p) > qRed(p) + 10 && qBlue(p) > qGreen(p) + 10) ++blue;
            }
        }
        EXPECT_GT(filled, 1000);
        EXPECT_EQ(blue, 0);
        viewport.clearSketchPlacementPreview();
    }
}

TEST_F(UX_WP2, HighResolutionCaptureExcludesHudChildrenAndCursorPrompt) {
    if (!viewport.isValid()) GTEST_SKIP() << "A valid OpenGL widget is required for framebuffer capture";
    const int w = 1024, h = 640;
    viewport.setHudToolbarVisible(false);
    const auto clean = viewport.captureHighResImage(w, h);
    ASSERT_EQ(clean.size(), QSize(w, h));
    viewport.setHudToolbarVisible(true);
    viewport.setDualSlotHighlights({TopoRef{}}, {});
    const auto tag = assembly.addComponent(part, "Work");
    viewport.setContextAssemblyForWorkPart(&assembly, tag);
    viewport.setAttribute(Qt::WA_UnderMouse, true);
    moveMouse({400,240});
    viewport.setCursorPrompt(QStringLiteral("选择目标"));
    ASSERT_TRUE(waitForBadge());
    ASSERT_TRUE(viewport.findChild<HeadsUpViewToolbar*>()->isVisible());
    ASSERT_TRUE(viewport.findChild<SelectionChip*>()->isVisible());
    ASSERT_TRUE(viewport.findChild<InContextBanner*>()->isVisible());
    EXPECT_TRUE(clean == viewport.captureHighResImage(w, h));
}

} // namespace ugnx::ui
