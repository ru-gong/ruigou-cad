#include "ugnx/ui/drafting_canvas.h"
#include "ugnx/ui/ui_design_tokens.h"

#include <gtest/gtest.h>
#include <QApplication>
#include <QFrame>
#include <QImage>
#include <QMenu>
#include <QSettings>
#include <QSignalSpy>
#include <QTest>
#include <QToolButton>

namespace {
using namespace ugnx;
using namespace ugnx::ui;
using Mode = DraftingInteractiveMode;
using Orientation = StandardViewOrientation;

class UX_WP3 : public ::testing::Test {
protected:
    DrawingSheet sheet;
    DraftingCanvas canvas;
    QSettings settings{QSettings::defaultFormat(), QSettings::UserScope,
                       QStringLiteral("UGNXStudio"), QStringLiteral("Studio4")};
    const QString hintKey = QStringLiteral("drafting/hoverHintCount");
    QVariant savedHintCount;

    void SetUp() override {
        savedHintCount = settings.value(hintKey);
        // An A3 sheet with a 56 px margin at exactly two logical pixels per mm.
        canvas.resize(952, 706);
        canvas.setSheet(&sheet);
        canvas.show();
        canvas.setFocus();
        QApplication::processEvents();
    }
    void TearDown() override {
        if (savedHintCount.isValid()) settings.setValue(hintKey, savedHintCount);
        else settings.remove(hintKey);
    }
    QPoint paper(double x, double y) const { return QPoint(qRound(56 + 2*x), qRound(56 + 2*(297-y))); }

    void addView(SafeTag id, Orientation orientation, Vec2 position, SafeTag parent = kNullTag) {
        DraftingView view;
        view.viewId = id;
        view.orientation = orientation;
        view.sheetPositionMm = position;
        view.parentViewId = parent;
        view.localBounds2D.expand(Vec3{-12, -10, 0});
        view.localBounds2D.expand(Vec3{12, 10, 0});
        sheet.views.push_back(view);
    }

    void click(Vec2 point) { QTest::mouseClick(&canvas, Qt::LeftButton, {}, paper(point.x, point.y)); }
    void drag(Vec2 from, Vec2 to) {
        QTest::mousePress(&canvas, Qt::LeftButton, {}, paper(from.x, from.y));
        QTest::mouseMove(&canvas, paper(to.x, to.y));
        QTest::mouseRelease(&canvas, Qt::LeftButton, {}, paper(to.x, to.y));
    }
    QImage canvasImage() {
        QImage image(canvas.size(), QImage::Format_ARGB32_Premultiplied);
        image.fill(Qt::transparent);
        canvas.render(&image);
        return image;
    }
    QImage sheetImage(bool forExport) {
        QImage image(840, 594, QImage::Format_ARGB32_Premultiplied);
        image.fill(Qt::transparent);
        QPainter painter(&image);
        canvas.renderSheetToPainter(painter, QRectF(image.rect()), forExport);
        painter.end();
        return image;
    }
    QToolButton* button(QWidget* panel, const QString& text) const {
        for (auto* item : panel->findChildren<QToolButton*>()) {
            if (item->text() == text) return item;
        }
        return nullptr;
    }
};

TEST_F(UX_WP3, ActualSizeAnchoredZoomLimitsAndSheetFit) {
    canvas.zoomToActualSize();
    EXPECT_EQ(canvas.zoomPercent(), 100);
    canvas.zoomBy(2, canvas.rect().center());
    EXPECT_EQ(canvas.zoomPercent(), 200);
    canvas.zoomBy(100, canvas.rect().center());
    EXPECT_EQ(canvas.zoomPercent(), 800);
    canvas.zoomBy(0.001, canvas.rect().center());
    EXPECT_EQ(canvas.zoomPercent(), 10);
    canvas.zoomToFitSheet();
    EXPECT_EQ(canvas.zoomPercent(), 53);
    const auto image = canvasImage();
    for (int x : {59, 893}) for (int y : {59, 647})
        EXPECT_EQ(image.pixelColor(x, y), QColor(Qt::white));
    for (int x : {50, 906}) for (int y : {50, 664})
        EXPECT_NE(image.pixelColor(x, y), QColor(Qt::white));

    const QPoint anchor = paper(105, 170);
    canvas.zoomBy(2, anchor);
    canvas.setInteractiveMode(Mode::PlaceBaseView);
    QTest::mouseClick(&canvas, Qt::LeftButton, {}, anchor);
    ASSERT_EQ(sheet.views.size(), 1u);
    EXPECT_DOUBLE_EQ(sheet.views[0].sheetPositionMm.x, 105);
    EXPECT_DOUBLE_EQ(sheet.views[0].sheetPositionMm.y, 170);
}

TEST_F(UX_WP3, FloatingNavigationPresetsTogglesAndFocusShortcuts) {
    auto* nav = canvas.findChild<QFrame*>(QStringLiteral("DraftingNavPanel"));
    ASSERT_NE(nav, nullptr);
    ASSERT_TRUE(nav->isVisible());
    EXPECT_TRUE(canvas.rect().contains(nav->geometry()));
    auto* actual = nav->findChild<QToolButton*>(QStringLiteral("DraftingActualSizeButton"));
    ASSERT_NE(actual, nullptr);
    EXPECT_FALSE(actual->icon().isNull());
    EXPECT_TRUE(actual->text().isEmpty());
    EXPECT_EQ(actual->toolButtonStyle(), Qt::ToolButtonIconOnly);
    EXPECT_EQ(actual->width(), ds::size::controlH);
    EXPECT_EQ(actual->toolTip(), QStringLiteral("实际大小 1:1 (1)"));
    QTest::mouseClick(actual, Qt::LeftButton);
    EXPECT_EQ(canvas.zoomPercent(), 100);
    auto* presets = button(nav, QStringLiteral("100% ▾"));
    ASSERT_NE(presets, nullptr);
    QTest::mouseClick(presets, Qt::LeftButton);
    auto* menu = nav->findChild<QMenu*>();
    ASSERT_NE(menu, nullptr);
    ASSERT_TRUE(menu->isVisible());
    QList<int> values;
    QAction* zoom = nullptr;
    for (auto* action : menu->actions()) {
        if (action->data().isValid()) values << action->data().toInt();
        if (action->data().toInt() == 150) zoom = action;
    }
    EXPECT_EQ(values, (QList<int>{25, 50, 75, 100, 150, 200, 400}));
    EXPECT_EQ(menu->actions().last()->text(), QStringLiteral("适合图幅"));
    ASSERT_NE(zoom, nullptr);
    menu->setActiveAction(zoom);
    QTest::keyClick(menu, Qt::Key_Return);
    EXPECT_EQ(canvas.zoomPercent(), 150);
    QTest::keyClick(&canvas, Qt::Key_F);
    EXPECT_EQ(canvas.zoomPercent(), 53);
    QTest::keyClick(&canvas, Qt::Key_1);
    QTest::keyClick(&canvas, Qt::Key_Equal);
    EXPECT_EQ(canvas.zoomPercent(), 125);
    QTest::keyClick(&canvas, Qt::Key_Minus);
    EXPECT_EQ(canvas.zoomPercent(), 100);
    QTest::keyClick(&canvas, Qt::Key_Plus, Qt::ShiftModifier);
    EXPECT_EQ(canvas.zoomPercent(), 125);

    auto* ortho = button(nav, QStringLiteral("正交对齐 ✓"));
    auto* grid = button(nav, QStringLiteral("网格吸附"));
    ASSERT_NE(ortho, nullptr);
    ASSERT_NE(grid, nullptr);
    EXPECT_TRUE(canvas.orthoAlignLock());
    EXPECT_FALSE(canvas.gridSnap());
    QTest::mouseClick(ortho, Qt::LeftButton);
    QTest::mouseClick(grid, Qt::LeftButton);
    EXPECT_FALSE(canvas.orthoAlignLock());
    EXPECT_TRUE(canvas.gridSnap());
    canvas.setGridSnap(false);
    EXPECT_FALSE(grid->isChecked());
    canvas.resize(480, 320);
    EXPECT_TRUE(canvas.rect().contains(nav->geometry()));
}

TEST_F(UX_WP3, StepCueTracksGeometryPicksAndEscapeCancelsPendingDimension) {
    addView(1, Orientation::Front, {110, 180});
    ProjectedLine2D edge;
    edge.polylinePaperMm = {{-12, 0}, {12, 0}};
    sheet.views[0].lines.push_back(edge);
    QSignalSpy status(&canvas, &DraftingCanvas::statusMessage);
    canvas.setInteractiveMode(Mode::AddSmartDimension);
    const QString first = canvas.currentPrompt();
    EXPECT_FALSE(first.isEmpty());
    click({110, 180});
    EXPECT_NE(canvas.currentPrompt(), first);
    EXPECT_EQ(canvas.currentPrompt(), status.last().first().toString());
    QTest::keyClick(&canvas, Qt::Key_Escape);
    EXPECT_EQ(canvas.interactiveMode(), Mode::SelectAndMoveView);
    EXPECT_TRUE(canvas.currentPrompt().isEmpty());
    EXPECT_EQ(status.last().first().toString(), QStringLiteral("已退出 智能尺寸"));
    canvas.setInteractiveMode(Mode::AddSmartDimension);
    click({80, 220});
    EXPECT_TRUE(sheet.dimensions.empty());
    EXPECT_TRUE(canvas.currentPrompt().contains(QStringLiteral("未捕捉")));
    QTest::keyClick(&canvas, Qt::Key_Escape);
    click({110, 180});
    auto* bar = canvas.findChild<QFrame*>(QStringLiteral("DraftingActionBar"));
    ASSERT_NE(bar, nullptr);
    ASSERT_TRUE(bar->isVisible());
    QTest::keyClick(&canvas, Qt::Key_Escape);
    EXPECT_FALSE(bar->isVisible());
    EXPECT_EQ(sheet.views.size(), 1u);
}

TEST_F(UX_WP3, ProjectedViewsConstrainOnParentAxisAndSnapWithinToleranceWhenUnlocked) {
    addView(1, Orientation::Front, {125, 180});
    addView(2, Orientation::Left, {235, 180}, 1);
    addView(3, Orientation::Bottom, {125, 85}, 1);
    drag({235, 180}, {235, 210});
    EXPECT_DOUBLE_EQ(sheet.views[1].sheetPositionMm.y, 180);
    drag({235, 180}, {248, 204});
    EXPECT_DOUBLE_EQ(sheet.views[1].sheetPositionMm.x, 248);
    EXPECT_DOUBLE_EQ(sheet.views[1].sheetPositionMm.y, 180);
    drag({125, 85}, {155, 93});
    EXPECT_DOUBLE_EQ(sheet.views[2].sheetPositionMm.x, 125);
    EXPECT_DOUBLE_EQ(sheet.views[2].sheetPositionMm.y, 93);
    canvas.setOrthoAlignLock(false);
    drag({248, 180}, {248, 210});
    EXPECT_DOUBLE_EQ(sheet.views[1].sheetPositionMm.y, 210);
    drag({248, 210}, {248, 182});
    EXPECT_DOUBLE_EQ(sheet.views[1].sheetPositionMm.y, 182);
    drag({248, 182}, {248, 181.5});
    EXPECT_DOUBLE_EQ(sheet.views[1].sheetPositionMm.y, 180);
}

TEST_F(UX_WP3, FiveMillimeterGridPlacesViewsSymbolsAndDimensionText) {
    canvas.setGridSnap(true);
    canvas.setInteractiveMode(Mode::PlaceBaseView);
    click({112, 138});
    ASSERT_EQ(sheet.views.size(), 1u);
    EXPECT_DOUBLE_EQ(sheet.views[0].sheetPositionMm.x, 110);
    EXPECT_DOUBLE_EQ(sheet.views[0].sheetPositionMm.y, 140);
    canvas.setInteractiveMode(Mode::AddBalloon);
    click({162, 173});
    ASSERT_EQ(sheet.symbols.size(), 1u);
    EXPECT_DOUBLE_EQ(sheet.symbols[0].attachSheetMm.x, 160);
    EXPECT_DOUBLE_EQ(sheet.symbols[0].attachSheetMm.y, 175);
    EXPECT_DOUBLE_EQ(sheet.symbols[0].elbowSheetMm.x, 175);
    EXPECT_DOUBLE_EQ(sheet.symbols[0].elbowSheetMm.y, 190);

    DraftingDimension2D dim;
    dim.textSheetMm = {82, 204};
    dim.p1SheetMm = {73, 188};
    sheet.dimensions.push_back(dim);
    canvas.setInteractiveMode(Mode::SelectAndMoveView);
    drag({84, 205}, {93, 214});
    EXPECT_DOUBLE_EQ(sheet.dimensions[0].textSheetMm.x, 90);
    EXPECT_DOUBLE_EQ(sheet.dimensions[0].textSheetMm.y, 215);
    EXPECT_DOUBLE_EQ(sheet.dimensions[0].p1SheetMm.x, 73);
    EXPECT_DOUBLE_EQ(sheet.dimensions[0].p1SheetMm.y, 188);
}

TEST_F(UX_WP3, ViewActionsRetainSelectedParentAndAnnotationActionsDeleteSelection) {
    addView(1, Orientation::Front, {90, 180});
    addView(2, Orientation::Left, {215, 180}, 1);
    click({215, 180});
    auto* bar = canvas.findChild<QFrame*>(QStringLiteral("DraftingActionBar"));
    ASSERT_NE(bar, nullptr);
    ASSERT_TRUE(bar->isVisible());
    EXPECT_LT(bar->geometry().bottom(), paper(215, 195).y());
    auto* project = button(bar, QStringLiteral("投影视图"));
    ASSERT_NE(project, nullptr);
    QTest::mouseClick(project, Qt::LeftButton);
    ASSERT_EQ(canvas.interactiveMode(), Mode::PlaceProjectedView);
    EXPECT_FALSE(bar->isVisible());
    click({295, 187});
    ASSERT_EQ(sheet.views.size(), 3u);
    EXPECT_EQ(sheet.views.back().parentViewId, 2u);
    EXPECT_EQ(sheet.views.back().orientation, Orientation::Back);
    EXPECT_DOUBLE_EQ(sheet.views.back().sheetPositionMm.y, 180);

    DraftingDimension2D dim;
    dim.textSheetMm = {145, 223};
    sheet.dimensions.push_back(dim);
    click(dim.textSheetMm);
    ASSERT_TRUE(bar->isVisible());
    EXPECT_FALSE(project->isVisible());
    auto* edit = button(bar, QStringLiteral("编辑…"));
    auto* remove = button(bar, QStringLiteral("删除"));
    ASSERT_NE(edit, nullptr);
    ASSERT_NE(remove, nullptr);
    EXPECT_TRUE(edit->isVisible());
    QTest::mouseClick(remove, Qt::LeftButton);
    EXPECT_TRUE(sheet.dimensions.empty());
    EXPECT_FALSE(bar->isVisible());
}

TEST_F(UX_WP3, SectionAndDetailStartOnTheSelectedView) {
    addView(1, Orientation::Front, {95, 190});
    addView(2, Orientation::Right, {228, 185});
    auto* bar = canvas.findChild<QFrame*>(QStringLiteral("DraftingActionBar"));
    ASSERT_NE(bar, nullptr);
    click({228, 185});
    auto* section = button(bar, QStringLiteral("剖视 A-A"));
    ASSERT_NE(section, nullptr);
    QTest::mouseClick(section, Qt::LeftButton);
    EXPECT_EQ(canvas.interactiveMode(), Mode::PlaceSectionViewAA);
    click({95, 190});
    EXPECT_FALSE(canvas.currentPrompt().contains(QStringLiteral("第 2 步")));
    click({220, 185});
    EXPECT_TRUE(canvas.currentPrompt().contains(QStringLiteral("第 2 步")));
    QTest::keyClick(&canvas, Qt::Key_Escape);
    EXPECT_EQ(sheet.views.size(), 2u);

    click({228, 185});
    auto* detail = button(bar, QStringLiteral("局部放大"));
    ASSERT_NE(detail, nullptr);
    QTest::mouseClick(detail, Qt::LeftButton);
    EXPECT_EQ(canvas.interactiveMode(), Mode::PlaceDetailView);
    click({95, 190});
    EXPECT_FALSE(canvas.currentPrompt().contains(QStringLiteral("第 2 步")));
    click({228, 185});
    click({300, 125});
    ASSERT_EQ(sheet.views.size(), 3u);
    EXPECT_EQ(sheet.views.back().orientation, Orientation::DetailMagnified);
    EXPECT_EQ(sheet.views.back().parentViewId, 2u);
}

TEST_F(UX_WP3, HoverHintsStopAfterThreeEntriesAndPanningRepositionsTheActionBar) {
    addView(1, Orientation::Front, {160, 185});
    settings.setValue(hintKey, 0);
    settings.sync();
    auto move = [&](Vec2 mm) {
        const QPoint pos = paper(mm.x, mm.y);
        QMouseEvent event(QEvent::MouseMove, pos, canvas.mapToGlobal(pos), Qt::NoButton, Qt::NoButton, Qt::NoModifier);
        QApplication::sendEvent(&canvas, &event);
    };
    for (int i = 0; i < 4; ++i) {
        move({60, 220});
        move({160, 185});
        move({161, 185});
        settings.sync();
        EXPECT_EQ(settings.value(hintKey).toInt(), std::min(i + 1, 3));
    }
    click({160, 185});
    auto* bar = canvas.findChild<QFrame*>(QStringLiteral("DraftingActionBar"));
    ASSERT_NE(bar, nullptr);
    ASSERT_TRUE(bar->isVisible());
    const QPoint before = bar->pos();
    const QPoint from = paper(60, 220), delta(20, 10);
    QTest::mousePress(&canvas, Qt::MiddleButton, {}, from);
    EXPECT_FALSE(bar->isVisible());
    QTest::mouseMove(&canvas, from + delta);
    QTest::mouseRelease(&canvas, Qt::MiddleButton, {}, from + delta);
    EXPECT_TRUE(bar->isVisible());
    EXPECT_EQ(bar->pos(), before + delta);
}

TEST_F(UX_WP3, DeskFollowsThemeAndPaperGridStaysOutOfExports) {
    for (auto mode : {ThemeMode::HorizonLight, ThemeMode::HorizonDark}) {
        canvas.setThemeMode(mode);
        const auto pal = ds::palette(mode);
        const auto image = canvasImage();
        EXPECT_EQ(image.pixelColor(12, 0), pal.deskTop);
        EXPECT_EQ(image.pixelColor(2, image.height() - 1), pal.deskBottom);
        EXPECT_EQ(image.pixelColor(59, 59), QColor(Qt::white));
    }
    const QImage plain = sheetImage(false);
    const QImage exported = sheetImage(true);
    canvas.setGridSnap(true);
    EXPECT_TRUE(sheetImage(false) == plain);
    canvas.zoomBy(0.80 * 3.78 / 2, canvas.rect().center());
    ASSERT_EQ(canvas.zoomPercent(), 80);
    EXPECT_FALSE(sheetImage(false) == plain);
    EXPECT_TRUE(sheetImage(true) == exported);
}
} // namespace
