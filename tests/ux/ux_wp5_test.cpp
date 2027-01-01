#include "ugnx/core/brand_identity.h"
#include "ugnx/ui/command_finder.h"
#include "ugnx/ui/horizon_theme.h"
#include "ugnx/ui/main_window.h"
#include "ugnx/ui/ribbon_bar.h"
#include "ugnx/ui/ui_design_tokens.h"

#include <gtest/gtest.h>
#include <algorithm>
#include <QApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QHeaderView>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLayout>
#include <QMenu>
#include <QPushButton>
#include <QScopeGuard>
#include <QScrollArea>
#include <QScrollBar>
#include <QStandardPaths>
#include <QStyle>
#include <QTemporaryDir>
#include <QTest>
#include <QTreeWidgetItemIterator>

namespace {
using namespace ugnx;
using namespace ugnx::ui;

class UX_WP5 : public ::testing::Test {
protected:
    void SetUp() override {
        previousTestMode_ = QStandardPaths::isTestModeEnabled();
        QStandardPaths::setTestModeEnabled(true);
        window = std::make_unique<MainWindow>();
        window->setInteractivePromptsSuppressed(true);
        window->resize(1600, 960);
        window->show();
        QApplication::processEvents();
    }
    void TearDown() override {
        window.reset();
        QStandardPaths::setTestModeEnabled(previousTestMode_);
    }
    std::unique_ptr<MainWindow> window;
private:
    bool previousTestMode_ = false;
};

TEST_F(UX_WP5, MenuCornersKeepAllFourteenActionsReachableAndChromeCompact) {
    HorizonTheme::applyToApplication(*qApp, ThemeMode::HorizonLight);
    auto* menu = window->classicMenuBar();
    ASSERT_TRUE(menu->isVisible());
    ASSERT_EQ(menu->actions().size(), 14);
    EXPECT_EQ(menu->height(), 24);
    auto* left = menu->cornerWidget(Qt::TopLeftCorner);
    auto* right = menu->cornerWidget(Qt::TopRightCorner);
    ASSERT_NE(left, nullptr);
    ASSERT_NE(right, nullptr);
    EXPECT_TRUE(left->isVisible());
    EXPECT_TRUE(right->isVisible());
    EXPECT_EQ(left->findChildren<QToolButton*>().size(), 6);
    auto* brand = left->findChild<QPushButton*>("NxBrand");
    ASSERT_NE(brand, nullptr);
    auto* edit = right->findChild<QLineEdit*>();
    ASSERT_NE(edit, nullptr);
    auto* themeBtn = right->findChild<QToolButton*>(QString(), Qt::FindDirectChildrenOnly);
    ASSERT_NE(themeBtn, nullptr);
    ASSERT_NE(themeBtn->defaultAction(), nullptr);
    ASSERT_EQ(themeBtn->defaultAction()->objectName(), QStringLiteral("UG_UI_THEME_TOGGLE"));
    for (const int width : {1600, 1280, 1360, 1499, 1500, 1600}) {
        SCOPED_TRACE(width);
        const QSize size(width, width == 1280 ? 800 : 960);
        window->setFixedSize(size);
        QApplication::processEvents();
        ASSERT_EQ(window->size(), size);
        const bool compact = width < 1360;
        EXPECT_EQ(menu->property("compact").toBool(), compact);
        EXPECT_EQ(brand->width(), std::max(78, brand->sizeHint().width()));
        EXPECT_EQ(edit->width(), width >= 1500 ? 280 : (width >= 1360 ? 220 : 148));
        EXPECT_EQ(edit->placeholderText(), compact ? QStringLiteral("查找命令 Ctrl+K")
                                                   : QStringLiteral("查找命令（拼音/中文/英文）  Ctrl+K"));
        for (auto* button : left->findChildren<QToolButton*>()) {
            const auto id = button->defaultAction()->objectName();
            EXPECT_EQ(button->isVisible(), !compact || (id != "UG_FILE_IMPORT_STEP" && id != "UG_EDIT_REDO"));
        }
        for (auto wb : {AppWorkbench::Gateway, AppWorkbench::Assemblies, AppWorkbench::Modeling}) {
            SCOPED_TRACE(static_cast<int>(wb));
            window->switchWorkbench(wb);
            QApplication::processEvents();
            EXPECT_EQ(left->size(), left->sizeHint());
            EXPECT_EQ(right->size(), right->layout()->sizeHint());
            EXPECT_TRUE(menu->rect().contains(right->geometry()));
            EXPECT_EQ(themeBtn->size(), QSize(24, 24));
            EXPECT_TRUE(right->rect().contains(edit->geometry()));
            EXPECT_TRUE(right->rect().contains(themeBtn->geometry()));
            EXPECT_LE(edit->geometry().right() + 6, themeBtn->geometry().left());
            EXPECT_LT(menu->actionGeometry(menu->actions().back()).right(), right->geometry().left())
                << "first menu x " << menu->actionGeometry(menu->actions().front()).left()
                << ", item spacing " << menu->style()->pixelMetric(QStyle::PM_MenuBarItemSpacing, nullptr, menu);
            for (auto* action : menu->actions()) {
                SCOPED_TRACE(action->text().toStdString());
                const auto rect = menu->actionGeometry(action);
                EXPECT_FALSE(rect.isEmpty());
                EXPECT_TRUE(menu->rect().contains(rect));
                EXPECT_FALSE(left->geometry().intersects(rect));
                EXPECT_FALSE(right->geometry().intersects(rect));
                EXPECT_EQ(menu->actionAt(rect.center()), action);
            }
        }
    }

    auto* tabs = window->findChild<QTabWidget*>("UgRibbonTabs");
    ASSERT_NE(qobject_cast<RibbonBar*>(tabs), nullptr);
    EXPECT_EQ(tabs->height(), ds::size::ribbonH);
    EXPECT_EQ(tabs->cornerWidget(Qt::TopRightCorner), nullptr);
    EXPECT_EQ(tabs->cornerWidget(Qt::TopLeftCorner), nullptr);
    const auto* viewport = window->viewport3D();
    ASSERT_TRUE(viewport->isVisible());
    EXPECT_LE(viewport->mapTo(window.get(), QPoint(0, 0)).y(), 205);
    auto* faceRule = window->findChild<QComboBox*>("UgFaceRule");
    ASSERT_NE(faceRule, nullptr);
    EXPECT_EQ(faceRule->parentWidget()->height(), ds::size::selectionBarH);
    for (auto wb : {AppWorkbench::Drafting, AppWorkbench::SketchTask, AppWorkbench::Modeling}) {
        window->switchWorkbench(wb);
        EXPECT_EQ(faceRule->isVisible(), wb == AppWorkbench::Modeling);
    }

    auto* cheatSheet = window->findChild<ShortcutCheatSheet*>();
    ASSERT_NE(cheatSheet, nullptr);
    EXPECT_TRUE(window->executeCommandHandled("UG_HELP_SHORTCUTS"));
    EXPECT_FALSE(cheatSheet->isVisible());
}

TEST_F(UX_WP5, ApplicationButtonsSwitchModuleAndSyncMenuAndWindowTitle) {
    auto* ribbon = window->findChild<RibbonBar*>("UgRibbonTabs");
    ASSERT_NE(ribbon, nullptr);
    QMenu* modules = nullptr;
    for (auto* action : window->classicMenuBar()->actions()) {
        if (action->text() == QStringLiteral("应用模块(&M)")) modules = action->menu();
    }
    ASSERT_NE(modules, nullptr);
    using W = AppWorkbench;
    const struct { QString id; W wb; QString name; } apps[] = {
        {"UG_APP_SBSM", W::SheetMetal, "钣金"},
        {"UG_APP_ASSEMBLIES", W::Assemblies, "装配"},
        {"UG_APP_DRAFTING", W::Drafting, "制图"},
        {"UG_APP_MODELING", W::Modeling, "建模"},
        {"UG_APP_STUDIO", W::ShapeStudio, "外观造型"},
        {"UG_APP_PMI", W::PmiAnalysis, "三维标注"},
        {"UG_APP_GATEWAY", W::Gateway, "基本环境"}
    };
    const QString prefix = QStringLiteral("睿构三维 CAD %1 — ").arg(brand::version());
    for (const auto& target : apps) {
        SCOPED_TRACE(target.id.toStdString());
        ribbon->setCurrentIndex(ribbon->count() - 1);
        QApplication::processEvents();
        ASSERT_EQ(ribbon->tabText(ribbon->currentIndex()), QStringLiteral("应用模块"));
        auto* button = ribbon->buttonForCommand(target.id);
        ASSERT_NE(button, nullptr);
        ASSERT_TRUE(button->isVisible());
        EXPECT_TRUE(button->property("ribbonLarge").toBool());
        button->click();
        QApplication::processEvents();
        ASSERT_EQ(window->currentWorkbench(), target.wb);
        if (target.wb == W::Gateway) {
            EXPECT_EQ(window->windowTitle(), prefix + QStringLiteral("本地三维设计制造一体化平台"));
        } else {
            EXPECT_EQ(ribbon->currentIndex(), 0);
            const auto& title = target.wb == W::Assemblies ? window->assyDoc().name() :
                                target.wb == W::Drafting ? window->activeSheet().sheetName : window->partDoc().partName();
            EXPECT_EQ(window->windowTitle(),
                      prefix + QStringLiteral("%1 - [%2]").arg(target.name, QString::fromStdString(title)));
        }
        // Switching rebuilds the ribbon, so inspect the newly created buttons.
        for (const auto& app : apps) {
            SCOPED_TRACE(app.id.toStdString());
            const auto* rebuilt = ribbon->buttonForCommand(app.id);
            ASSERT_NE(rebuilt, nullptr);
            EXPECT_EQ(rebuilt->isChecked(), app.wb == target.wb);
            auto* action = window->findChild<QAction*>(app.id, Qt::FindDirectChildrenOnly);
            ASSERT_NE(action, nullptr);
            EXPECT_TRUE(modules->actions().contains(action));
            EXPECT_EQ(action->isChecked(), app.wb == target.wb);
        }
    }
    auto* docTabs = window->findChild<QTabBar*>("UgDocTabs");
    ASSERT_NE(docTabs, nullptr);
    for (int i = 0; i < docTabs->count(); ++i)
        EXPECT_FALSE(docTabs->tabText(i).startsWith(QStringLiteral("● ")));

    auto* finder = window->findChild<CommandFinderPopup*>();
    ASSERT_NE(finder, nullptr);
    emit finder->commandChosen("UG_APP_SBSM");
    ASSERT_EQ(window->currentWorkbench(), W::SheetMetal);
    EXPECT_EQ(ribbon->currentIndex(), 0);

    QAction* sketch = nullptr;
    for (auto* action : modules->actions())
        if (action->text() == QStringLiteral("草图任务")) sketch = action;
    ASSERT_NE(sketch, nullptr);
    sketch->trigger();
    ASSERT_EQ(window->currentWorkbench(), W::SheetMetal);
    EXPECT_FALSE(sketch->isChecked());
    ASSERT_EQ(window->blockUiPanel()->activeCommandId(), QStringLiteral("UG_SKETCH_CREATE"));
    emit window->blockUiPanel()->okRequested();
    ASSERT_EQ(window->currentWorkbench(), W::SketchTask);
    EXPECT_TRUE(sketch->isChecked());
    EXPECT_TRUE(window->windowTitle().startsWith(prefix + QStringLiteral("草图 - [")));
    EXPECT_EQ(ribbon->buttonForCommand("UG_APP_MODELING"), nullptr);
    EXPECT_FALSE(window->executeCommandHandled("UG_APP_MODELING"));
    EXPECT_EQ(window->currentWorkbench(), W::SketchTask);
    ASSERT_TRUE(window->executeCommandHandled("UG_SKETCH_FINISH"));
    EXPECT_EQ(window->currentWorkbench(), W::SheetMetal);
    EXPECT_FALSE(sketch->isChecked());
}

TEST_F(UX_WP5, FinderShortcutAndQuestionMarkRespectTextFocus) {
    window->activateWindow();
    if (!window->isActiveWindow()) QApplication::setActiveWindow(window.get());
    window->viewport3D()->setFocus();
    QApplication::processEvents();
    auto* edit = window->classicMenuBar()->cornerWidget(Qt::TopRightCorner)->findChild<QLineEdit*>();
    auto* finder = window->findChild<CommandFinderPopup*>();
    auto* help = window->findChild<ShortcutCheatSheet*>();
    ASSERT_NE(edit, nullptr);
    ASSERT_NE(finder, nullptr);
    ASSERT_NE(help, nullptr);
    QTest::keyClick(window->viewport3D(), Qt::Key_K, Qt::ControlModifier);
    EXPECT_TRUE(edit->hasFocus());
    EXPECT_TRUE(finder->isVisible());
    QTest::keyClicks(edit, "?");
    EXPECT_EQ(edit->text(), QStringLiteral("?"));
    EXPECT_FALSE(help->isVisible());
    QTest::keyClick(edit, Qt::Key_Escape);
    window->viewport3D()->setFocus();
    QTest::keyClick(window->viewport3D(), Qt::Key_Question);
    EXPECT_TRUE(help->isVisible());
    help->hideOverlay();
}

TEST_F(UX_WP5, AssemblyNamesRetainUsableWidthAndFullTooltips) {
    ASSERT_TRUE(window->executeCommandHandled("UG_DEMO_ASSEMBLY"));
    QApplication::processEvents();
    auto* tree = window->findChild<QTreeWidget*>("UgAssemblyNavigator");
    auto* mates = window->findChild<QTreeWidget*>("UgMateNavigator");
    ASSERT_NE(tree, nullptr);
    ASSERT_NE(mates, nullptr);
    ASSERT_TRUE(tree->isVisible());
    ASSERT_GE(tree->columnWidth(0), 140);
    EXPECT_EQ(tree->columnWidth(1), 106);
    EXPECT_EQ(mates->columnWidth(1), 96);
    for (auto* nav : {tree, mates}) {
        EXPECT_FALSE(nav->header()->stretchLastSection());
        EXPECT_EQ(nav->textElideMode(), Qt::ElideMiddle);
        EXPECT_EQ(nav->header()->sectionResizeMode(0), QHeaderView::Stretch);
        EXPECT_EQ(nav->header()->sectionResizeMode(1), QHeaderView::Interactive);
        EXPECT_NE(qobject_cast<NavigatorItemDelegate*>(nav->itemDelegate()), nullptr);
    }
    auto* root = tree->topLevelItem(0);
    ASSERT_NE(root, nullptr);
    ASSERT_GT(root->childCount(), 0);
    EXPECT_EQ(root->text(0), QString::fromStdString(window->assyDoc().name()));
    auto* resourcePane = window->findChild<ResourceTabWidget*>();
    ASSERT_NE(resourcePane, nullptr);
    EXPECT_EQ(resourcePane->width(), 316);
    const auto housing = tree->findItems(QStringLiteral("101_减速器箱体底座"), Qt::MatchExactly | Qt::MatchRecursive);
    ASSERT_EQ(housing.size(), 1);
    EXPECT_EQ(housing.front()->text(1), QStringLiteral("6061-T6 铝合金"));
    EXPECT_EQ(housing.front()->data(1, NavigatorItemDelegate::StatusRole).toInt(),
              static_cast<int>(NavigatorItemDelegate::Status::Fixed));
    for (int column : {0, 1}) {
        const auto index = tree->indexFromItem(housing.front(), column);
        EXPECT_LE(tree->sizeHintForIndex(index).width(), tree->visualRect(index).width()) << "housing column " << column;
    }
    for (QTreeWidgetItemIterator it(tree); *it; ++it) {
        const auto rect = tree->visualItemRect(*it);
        ASSERT_FALSE(rect.isEmpty());
        const int width = tree->columnWidth(0) - rect.left() - 24;
        const QString name = (*it)->text(0);
        const QString shown = tree->fontMetrics().elidedText(name, Qt::ElideMiddle, width);
        EXPECT_FALSE(shown.isEmpty());
        EXPECT_NE(shown, QStringLiteral("…"));
        EXPECT_NE(shown, QStringLiteral("..."));
        EXPECT_TRUE((*it)->toolTip(0).contains(name));
    }
    tree->setColumnWidth(1, 60);
    EXPECT_EQ(tree->columnWidth(1), 72);
    tree->setColumnWidth(1, 180);
    EXPECT_EQ(tree->columnWidth(1), 112);

    const auto assemblyTitle = window->windowTitle();
    emit tree->itemDoubleClicked(housing.front(), 0);
    ASSERT_TRUE(window->isInContextWorkPart());
    EXPECT_TRUE(window->windowTitle().endsWith(QStringLiteral("建模 (原位工作部件) - [%1]")
                                             .arg(QString::fromStdString(window->partDoc().partName()))));
    ASSERT_TRUE(window->executeCommandHandled("UG_ASSY_RETURN_PARENT"));
    EXPECT_EQ(window->windowTitle(), assemblyTitle);
}

TEST_F(UX_WP5, BendStepsUseSevenNumericCellsAndIdleEscapeClosesThePanel) {
    ASSERT_TRUE(window->executeCommandHandled("UG_DEMO_SHEETMETAL"));
    ASSERT_TRUE(window->executeCommandHandled("UG_SMD_BEND_TABLE"));
    auto* panel = window->blockUiPanel();
    ASSERT_TRUE(panel->isVisible());
    ASSERT_EQ(panel->activeCommandId(), QStringLiteral("UG_SMD_BEND_TABLE"));
    auto* table = panel->findChild<DataTableBox*>();
    ASSERT_NE(table, nullptr);
    ASSERT_EQ(table->columnCount(), 7);
    ASSERT_GT(table->rowCount(), 0);
    for (int col = 0; col < 7; ++col) {
        ASSERT_NE(table->item(0, col), nullptr);
        bool isNumber = false;
        table->item(0, col)->text().toDouble(&isNumber);
        EXPECT_TRUE(isNumber) << col;
    }
    emit window->viewport3D()->escapeIdle();
    EXPECT_FALSE(panel->isCommandActive());
    EXPECT_FALSE(panel->isVisible());
}

TEST_F(UX_WP5, HistoryRowsPreserveFeatureNamesAndTags) {
    auto* tree = window->findChild<QTreeWidget*>("UgPartNavigator");
    ASSERT_NE(tree, nullptr);
    for (const auto& feature : window->partDoc().features()) {
        const auto matches = tree->findItems(QString::fromStdString(feature.name), Qt::MatchExactly | Qt::MatchRecursive);
        EXPECT_TRUE(std::any_of(matches.begin(), matches.end(), [&](const QTreeWidgetItem* item) {
            return item->data(0, Qt::UserRole).toULongLong() == feature.tag;
        })) << feature.name;
    }
    const auto folders = tree->findItems(QStringLiteral("片体与曲线"), Qt::MatchExactly);
    ASSERT_EQ(folders.size(), 1);
    EXPECT_EQ(folders.front()->data(0, NavigatorItemDelegate::CountBadgeRole).toInt(), 0);
    EXPECT_FALSE(folders.front()->isExpanded());
}

TEST_F(UX_WP5, CorrectingABlockPreviewClearsItsErrorAndRestoresTheStepCue) {
    ASSERT_TRUE(window->executeCommandHandled("UG_MODELING_BLOCK_FEATURE"));
    auto* panel = window->blockUiPanel();
    auto* alert = panel->findChild<QLabel*>("NxStatusBanner");
    ASSERT_NE(alert, nullptr);
    panel->setTextValue("dx", "0");
    EXPECT_TRUE(alert->isVisible());
    panel->setTextValue("dx", "20");
    EXPECT_FALSE(alert->isVisible());
    EXPECT_TRUE(panel->currentStepCue().ready);
    EXPECT_FALSE(panel->currentStepCue().nextHint.contains(QStringLiteral("实时三维预览就绪")));
}

TEST_F(UX_WP5, DuplicateNamesSurviveSaveAndDirtyStateFollowsEdits) {
    auto* tabs = window->findChild<QTabBar*>("UgDocTabs");
    ASSERT_NE(tabs, nullptr);
    EXPECT_EQ(tabs->elideMode(), Qt::ElideNone);
    EXPECT_TRUE(tabs->usesScrollButtons());
    const int first = window->createNewPartTab("dup");
    const int second = window->createNewPartTab("dup");
    EXPECT_EQ(tabs->tabText(first), QStringLiteral("dup"));
    EXPECT_EQ(tabs->tabText(second), QStringLiteral("dup · 2"));
    EXPECT_EQ(window->partDoc().partName(), "dup");
    ASSERT_TRUE(window->executeCommandHandled("UG_MODELING_EXTRUDED_FEATURE"));
    ASSERT_TRUE(window->blockUiPanel()->isCommandActive());
    emit window->blockUiPanel()->cancelRequested();
    EXPECT_EQ(tabs->tabText(second), QStringLiteral("dup · 2"));

    FeatureRecord feature;
    feature.kind = FeatureKind::Block;
    feature.name = "test block";
    feature.paramsJson = R"({"dx":20,"dy":12,"dz":8})";
    const auto tag = window->partDoc().addFeature(std::move(feature), true);
    ASSERT_NE(window->partDoc().findFeature(tag), nullptr);
    TopoRef ref;
    ref.bodyFeatureTag = tag;
    ref.kind = SubshapeKind::Solid;
    window->viewport3D()->setCurrentSelection({ref});
    ASSERT_TRUE(window->executeCommandHandled("UG_EDIT_DELETE"));
    EXPECT_EQ(window->partDoc().findFeature(tag), nullptr);
    EXPECT_EQ(tabs->tabText(first), QStringLiteral("dup"));
    EXPECT_EQ(tabs->tabText(second), QStringLiteral("● dup · 2"));

    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto path = dir.filePath("tabs.ugnx");
    std::string error;
    ASSERT_TRUE(window->saveWorkspaceToFile(path.toStdString(), &error)) << error;
    EXPECT_EQ(tabs->tabText(second), QStringLiteral("dup · 2"));
    EXPECT_TRUE(tabs->tabToolTip(second).contains(path));
    WorkspaceBundle archive;
    ASSERT_TRUE(WorkspaceArchive::loadBundleFromFile(path.toStdString(), archive, &error)) << error;
    ASSERT_EQ(archive.tabs.size(), static_cast<std::size_t>(tabs->count()));
    EXPECT_EQ(archive.tabs[first].title, "dup");
    EXPECT_EQ(archive.tabs[second].title, "dup");
    ASSERT_TRUE(window->loadWorkspaceFromFile(path.toStdString(), &error)) << error;
    EXPECT_EQ(tabs->tabText(first), QStringLiteral("dup"));
    EXPECT_EQ(tabs->tabText(second), QStringLiteral("dup · 2"));
    EXPECT_EQ(window->partDoc().partName(), "dup");

    // Closing the first duplicate also renumbers the survivor.
    tabs->setCurrentIndex(first);
    QTest::mouseClick(tabs, Qt::MiddleButton, Qt::NoModifier, tabs->tabRect(first).center());
    EXPECT_EQ(tabs->tabText(first), QStringLiteral("dup"));
    EXPECT_EQ(window->documentTabCount(), second);
}

TEST_F(UX_WP5, ElevenDocumentTabsShowReadableTitlesAndScrollToTheSelectedTab) {
    auto* tabs = window->findChild<QTabBar*>("UgDocTabs");
    ASSERT_NE(tabs, nullptr);
    const auto drawing = QStringLiteral("图纸页 1 (GB A3)");
    ASSERT_EQ(tabs->tabText(2), drawing);
    window->closeDocumentTab(2);
    QStringList titles;
    for (int i = 0; i < tabs->count(); ++i) titles << tabs->tabToolTip(i);
    while (titles.size() < 10) {
        titles << QStringLiteral("gearbox_housing_revision_%1").arg(titles.size());
        window->createNewPartTab(titles.back().toStdString());
    }
    window->createNewDrawingTab(drawing.toStdString());
    titles << drawing;
    ASSERT_EQ(tabs->count(), 11);

    for (int active : {10, 0, 9, 10}) {
        tabs->setCurrentIndex(active);
        QApplication::processEvents();
        ASSERT_EQ(window->activeDocumentTabIndex(), active);
        EXPECT_TRUE(window->windowTitle().endsWith(QStringLiteral(" - [%1]").arg(titles[active])));
        const auto rect = tabs->tabRect(active);
        EXPECT_TRUE(tabs->rect().contains(rect));
        bool hasScrollButton = false;
        for (auto* button : tabs->findChildren<QToolButton*>(QString(), Qt::FindDirectChildrenOnly)) {
            if (!button->isVisible()) continue;
            hasScrollButton = true;
            EXPECT_FALSE(rect.intersects(button->geometry()));
        }
        EXPECT_TRUE(hasScrollButton);
        for (int i = 0; i < tabs->count(); ++i) {
            SCOPED_TRACE(i);
            const auto shown = tabs->tabText(i);
            EXPECT_EQ(shown, tabs->fontMetrics().elidedText(titles[i], Qt::ElideMiddle, i == active ? 220 : 168));
            EXPECT_EQ(tabs->tabToolTip(i), titles[i]);
            EXPECT_TRUE(shown == titles[i] || shown.size() >= 12);
        }
        if (active == 10) EXPECT_EQ(tabs->tabText(active), drawing);
    }
}

TEST_F(UX_WP5, GatewayFitsAt1600AndShowsTheNewestCardsForDistinctPaths) {
    QTemporaryDir files;
    ASSERT_TRUE(files.isValid());
    const auto existing = files.filePath("Housing.ugnx");
    QFile part(existing);
    ASSERT_TRUE(part.open(QIODevice::WriteOnly));
    part.close();
    const auto missing = files.filePath("Missing.ugnx");

    QJsonArray entries;
    auto add = [&](const QString& path, const QString& title, int day) {
        entries.append(QJsonObject{{"filePath", path}, {"displayName", title}, {"kindLabel", "UGNX"},
                                   {"lastOpenedUtc", QStringLiteral("2026-01-%1 00:00:00").arg(day, 2, 10, QChar('0'))}});
    };
    add(files.filePath("./Housing.ugnx"), "Old housing", 2);
    add(missing.toUpper(), "Old missing", 1);
    add(existing, "Newest housing", 31);
    add(missing, "Newest missing", 30);
    for (int day = 29; day >= 23; --day)
        add(files.filePath(QStringLiteral("%1.ugnx").arg(day)), QString::number(day), day);

    // Preserve the registry in Qt's test data directory, including legacy entries.
    const QString registry = QString::fromStdString(WorkspaceArchive::defaultRecentFilesPath());
    const QString parent = QFileInfo(registry).absolutePath();
    ASSERT_TRUE(QDir().mkpath(parent));
    QTemporaryDir backup(parent + "/wp5-XXXXXX");
    ASSERT_TRUE(backup.isValid());
    const bool hadRegistry = QFile::exists(registry);
    if (hadRegistry) ASSERT_TRUE(QFile::rename(registry, backup.filePath("original.json")));
    auto restore = qScopeGuard([&] {
        if (QFile::exists(registry)) EXPECT_TRUE(QFile::remove(registry));
        if (hadRegistry) EXPECT_TRUE(QFile::rename(backup.filePath("original.json"), registry));
    });
    QFile fixture(registry);
    ASSERT_TRUE(fixture.open(QIODevice::WriteOnly));
    const auto data = QJsonDocument(entries).toJson();
    ASSERT_EQ(fixture.write(data), data.size());
    fixture.close();

    window->setFixedSize(1600, 960);
    window->switchWorkbench(AppWorkbench::Gateway);
    QApplication::processEvents();
    ASSERT_EQ(window->size(), QSize(1600, 960));
    auto* scroll = window->findChild<QScrollArea*>("GatewayScroll");
    ASSERT_NE(scroll, nullptr);
    auto* hero = scroll->findChild<QLabel*>("GatewayHero");
    auto* guide = scroll->findChild<QFrame*>("GatewayGuide");
    auto* list = scroll->findChild<QListWidget*>();
    auto* all = scroll->findChild<QToolButton*>("GatewayAllRecentFiles");
    ASSERT_NE(hero, nullptr);
    ASSERT_NE(guide, nullptr);
    ASSERT_NE(list, nullptr);
    ASSERT_NE(all, nullptr);
    ASSERT_EQ(list->count(), 4);
    EXPECT_EQ(list->focusPolicy(), Qt::NoFocus);
    EXPECT_EQ(list->height(), 76);
    EXPECT_EQ(list->item(0)->data(Qt::UserRole).toString(), existing);
    EXPECT_EQ(list->item(1)->data(Qt::UserRole).toString(), missing);
    for (int i = 0; i < list->count(); ++i) {
        const auto rect = list->visualItemRect(list->item(i));
        EXPECT_EQ(rect.top(), list->visualItemRect(list->item(0)).top());
        EXPECT_TRUE(list->viewport()->rect().contains(rect));
    }
    ASSERT_EQ(all->menu()->actions().size(), 8);
    EXPECT_EQ(all->menu()->actions()[0]->text(), "Newest housing");
    EXPECT_EQ(all->menu()->actions()[1]->text(), "Newest missing");
    EXPECT_EQ(all->menu()->actions().back()->text(), "24");

    auto* recovery = scroll->findChild<QFrame*>("GatewayRecovery");
    ASSERT_NE(recovery, nullptr);
    recovery->show();
    QApplication::processEvents();
    scroll->ensureWidgetVisible(guide, 0, 0); // Same scroll request as the screenshot capture.
    EXPECT_EQ(scroll->verticalScrollBar()->maximum(), 0)
        << "page height " << scroll->widget()->height() << ", viewport height " << scroll->viewport()->height();
    EXPECT_EQ(scroll->verticalScrollBar()->value(), 0);
    EXPECT_GE(hero->mapTo(scroll->viewport(), QPoint()).y(), 12);
    EXPECT_LT(guide->mapTo(scroll->viewport(), guide->rect().bottomLeft()).y(), scroll->viewport()->height());

    window->setFixedSize(1280, 600);
    QApplication::processEvents();
    auto* bar = scroll->verticalScrollBar();
    ASSERT_GT(bar->maximum(), 0);
    bar->setValue(bar->maximum());
    window->switchWorkbench(AppWorkbench::Modeling);
    window->switchWorkbench(AppWorkbench::Gateway);
    EXPECT_EQ(bar->value(), 0);
    bar->setValue(bar->maximum());
    QApplication::processEvents();
    EXPECT_EQ(bar->value(), 0);
}
} // namespace
