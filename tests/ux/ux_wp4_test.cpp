#include "ugnx/ui/command_finder.h"
#include "ugnx/ui/ribbon_bar.h"
#include "ugnx/ui/ui_design_tokens.h"

#include <QApplication>
#include <QLabel>
#include <QMenu>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSet>
#include <QSignalSpy>
#include <QTabBar>
#include <QTest>
#include <gtest/gtest.h>
#include <algorithm>

namespace ugnx::ui {
namespace ribbon_detail {
QString wrapLabel(const QString& title, const QFontMetrics& fm);
}
namespace {

constexpr AppWorkbench workbenches[] = {
    AppWorkbench::Modeling, AppWorkbench::SketchTask, AppWorkbench::ShapeStudio,
    AppWorkbench::SheetMetal, AppWorkbench::Assemblies, AppWorkbench::PmiAnalysis, AppWorkbench::Drafting
};
const QString extrudeId = QStringLiteral("UG_MODELING_EXTRUDED_FEATURE");

TEST(UX_WP4_Ribbon, ChineseLabelsWrapAtWordBoundaries) {
    const struct { QStringView title, expected; } cases[] = {
        {u"间隙与干涉检查", u"间隙与\n干涉检查"}, {u"渐开线直齿轮", u"渐开线\n直齿轮"},
        {u"新建图纸页", u"新建\n图纸页"}, {u"标准三视图", u"标准\n三视图"},
        {u"表面粗糙度", u"表面\n粗糙度"}, {u"形位公差框", u"形位\n公差框"},
        {u"形位公差", u"形位公差"}, {u"调整圆角大小", u"调整圆角\n大小"},
        {u"爆炸图切换", u"爆炸图\n切换"}, {u"装配状态与运动", u"装配状态\n与运动"},
        {u"减速箱体样板", u"减速箱体\n样板"}, {u"国标工程图样板", u"国标\n工程图样板"},
        {u"零一二三四五六七八", u"零一二三\n四五六七八"}, {u"𠀀形位差", u"𠀀形位差"}
    };
    const QFontMetrics wide(ds::uiFont(30));
    ASSERT_GT(wide.horizontalAdvance(QStringLiteral("形位公差")), ds::size::ribbonLargeMaxW - 12);
    for (const auto& label : cases)
        EXPECT_EQ(ribbon_detail::wrapLabel(label.title.toString(), wide), label.expected.toString())
            << label.title.toString().toStdString();
}

TEST(UX_WP4_Ribbon, GatewayTemplateLabelsFitBothLines) {
    RibbonBar ribbon;
    ribbon.setStyleSheet(HorizonTheme::buildStyleSheet(ThemeMode::HorizonLight));
    ribbon.rebuild(AppWorkbench::Gateway, UiLanguage::ZhCN, ThemeMode::HorizonLight);
    const struct { QString id, expected; } cases[] = {
        {"UG_DEMO_GEARBOX", QStringLiteral("减速箱体\n样板")},
        {"UG_DEMO_SHEETMETAL", QStringLiteral("电控机箱\n钣金样板")},
        {"UG_DEMO_ASSEMBLY", QStringLiteral("齿轮传动\n装配样板")},
        {"UG_DEMO_DRAWING", QStringLiteral("国标\n工程图样板")}
    };
    for (const auto& c : cases) {
        SCOPED_TRACE(c.id.toStdString());
        const auto* button = ribbon.buttonForCommand(c.id);
        ASSERT_NE(button, nullptr);
        EXPECT_EQ(button->text(), c.expected);
        EXPECT_LE(button->width(), ds::size::ribbonLargeMaxW);
        for (const auto& line : c.expected.split(QLatin1Char('\n')))
            EXPECT_LE(button->fontMetrics().horizontalAdvance(line) + 12, button->width());
    }
}

TEST(UX_WP4_Ribbon, UnifiedApplicationTabAndCanonicalTabOrder) {
    using W = AppWorkbench;
    const struct { W wb; QStringList zh, en; } cases[] = {
        {W::Modeling,
         {"主页", "同步建模", "高级特征", "曲线与曲面", "装配", "工具与分析", "三维标注 PMI", "视图", "应用模块"},
         {"Home", "Synchronous", "Advanced Features", "Curves & Surfaces", "Assemblies", "Tools & Analysis",
          "3D PMI", "View", "Application"}},
        {W::Assemblies,
         {"装配", "工具与分析", "三维标注 PMI", "视图", "应用模块"},
         {"Assemblies", "Tools & Analysis", "3D PMI", "View", "Application"}},
        {W::SheetMetal,
         {"钣金", "主页", "同步建模", "装配", "工具与分析", "视图", "应用模块"},
         {"Sheet Metal", "Home", "Synchronous", "Assemblies", "Tools & Analysis", "View", "Application"}},
        {W::ShapeStudio,
         {"曲线与曲面", "主页", "同步建模", "装配", "工具与分析", "视图", "应用模块"},
         {"Curves & Surfaces", "Home", "Synchronous", "Assemblies", "Tools & Analysis", "View", "Application"}},
        {W::PmiAnalysis,
         {"三维标注 PMI", "工具与分析", "主页", "装配", "视图", "应用模块"},
         {"3D PMI", "Tools & Analysis", "Home", "Assemblies", "View", "Application"}},
        {W::Drafting, {"制图", "视图", "应用模块"}, {"Drafting", "View", "Application"}},
        {W::SketchTask,
         {"草图", "草图工具", "工具与分析", "视图"},
         {"Sketch", "Sketch Tools", "Tools & Analysis", "View"}},
        {W::Gateway, {"文件", "样板工程", "应用模块"}, {"File", "Showcases", "Application"}}
    };
    RibbonBar ribbon;
    for (const auto& c : cases) {
        for (auto language : {UiLanguage::ZhCN, UiLanguage::EnUS}) {
            const auto& expected = language == UiLanguage::ZhCN ? c.zh : c.en;
            SCOPED_TRACE(expected.join(" | ").toStdString());
            ribbon.rebuild(c.wb, language, ThemeMode::HorizonLight);
            QStringList actual;
            for (int i = 0; i < ribbon.count(); ++i) actual << ribbon.tabText(i);
            EXPECT_EQ(actual, expected) << actual.join(" | ").toStdString();
            if (c.wb == W::Gateway) {
                EXPECT_TRUE(ribbon.currentIndex() == 0 || ribbon.currentIndex() == 1);
            } else {
                EXPECT_EQ(ribbon.currentIndex(), 0);
            }
        }
    }
}

TEST(UX_WP4_Ribbon, FoldedAssemblyGroupKeepsArrowOnSecondLine) {
    RibbonBar ribbon;
    ribbon.resize(260, ds::size::ribbonH);
    ribbon.rebuild(AppWorkbench::Assemblies, UiLanguage::ZhCN, ThemeMode::HorizonLight);
    ribbon.show();
    QApplication::processEvents();
    const auto buttons = ribbon.currentWidget()->findChildren<QToolButton*>();
    const auto folded = std::find_if(buttons.begin(), buttons.end(), [](auto* button) {
        return button->accessibleName() == QStringLiteral("装配状态与运动");
    });
    ASSERT_NE(folded, buttons.end());
    EXPECT_TRUE((*folded)->isVisible());
    EXPECT_EQ((*folded)->text(), QStringLiteral("装配状态\n与运动 ▾"));
}

TEST(UX_WP4_Ribbon, AssemblySmallLabelsKeepFullCommandTitlesAccessible) {
    RibbonBar ribbon;
    ribbon.rebuild(AppWorkbench::Assemblies, UiLanguage::ZhCN, ThemeMode::HorizonLight);
    const struct { QString id, title, label; } cases[] = {
        {"UG_ASSY_MAKE_WORK_PART", QStringLiteral("设为工作部件 / 返回总成"), QStringLiteral("设为工作部件")},
        {"UG_ASSY_MOTION_PREVIEW", QStringLiteral("机构运动与齿轮啮合预览"), QStringLiteral("运动与啮合预览")}
    };
    for (const auto& c : cases) {
        const auto* button = ribbon.buttonForCommand(c.id);
        ASSERT_NE(button, nullptr);
        EXPECT_TRUE(button->property("ribbonSmall").toBool());
        EXPECT_EQ(button->text(), c.label);
        EXPECT_EQ(button->accessibleName(), c.title);
        EXPECT_TRUE(button->toolTip().contains(c.title));
    }
}

void checkRibbonTabs(UiLanguage language) {
    RibbonBar ribbon;
    ribbon.setStyleSheet(HorizonTheme::buildStyleSheet(ThemeMode::HorizonLight));
    ribbon.show();
    for (int width : {1600, 1280}) {
        ribbon.setFixedSize(width, ds::size::ribbonH);
        for (auto wb : workbenches) {
            ribbon.rebuild(wb, language, ThemeMode::HorizonLight);
            ASSERT_GT(ribbon.count(), 0);
            for (int i = 0; i < ribbon.count(); ++i) {
                ribbon.setCurrentIndex(i);
                QApplication::processEvents();
                SCOPED_TRACE(::testing::Message() << width << "px, workbench " << int(wb)
                                                  << ", tab " << ribbon.tabText(i).toStdString());
                ASSERT_TRUE(ribbon.currentWidget()->isVisible());
                EXPECT_EQ(ribbon.width(), width);
                EXPECT_EQ(ribbon.height(), ds::size::ribbonH);
                EXPECT_EQ(ribbon.elidedButtonCount(), 0);
                auto* area = ribbon.currentWidget()->findChild<QScrollArea*>();
                ASSERT_NE(area, nullptr);
                EXPECT_FALSE(area->widgetResizable());
                EXPECT_EQ(area->horizontalScrollBarPolicy(), Qt::ScrollBarAlwaysOff);
                EXPECT_EQ(area->verticalScrollBarPolicy(), Qt::ScrollBarAlwaysOff);
                int visibleCommands = 0;
                for (auto* button : area->findChildren<QToolButton*>()) {
                    SCOPED_TRACE(button->accessibleName().toStdString());
                    if (button->property("ribbonSmall").toBool()) {
                        EXPECT_FALSE(button->text().contains(QChar(0x2026)));
                        EXPECT_FALSE(button->text().contains(QLatin1Char('\n')));
                    }
                    if (!button->isVisible()) continue;
                    EXPECT_EQ(button->sizePolicy().horizontalPolicy(), QSizePolicy::Fixed);
                    EXPECT_EQ(button->sizePolicy().verticalPolicy(), QSizePolicy::Fixed);
                    if (button->property("ribbonLarge").toBool()) {
                        ++visibleCommands;
                        EXPECT_EQ(button->height(), 64);
                        EXPECT_GE(button->width(), ds::size::ribbonLargeMinW);
                        EXPECT_LE(button->width(), ds::size::ribbonLargeMaxW);
                        EXPECT_LE(button->text().count(QLatin1Char('\n')), 1);
                        EXPECT_FALSE(button->text().contains(QChar(0x2026)));
                        int longest = 0;
                        for (const auto& line : button->text().split(QLatin1Char('\n')))
                            longest = std::max(longest, button->fontMetrics().horizontalAdvance(line));
                        EXPECT_EQ(button->width(), std::clamp(longest + 12, 52, 78));
                        if (button->objectName().startsWith("UG_APP_")) {
                            EXPECT_LE(longest + 12, button->width());
                        }
                    } else if (button->property("ribbonSmall").toBool()) {
                        ++visibleCommands;
                        EXPECT_EQ(button->height(), ds::size::ribbonSmallH);
                        EXPECT_LE(button->width(), ds::size::ribbonSmallMaxW);
                    }
                }
                EXPECT_GT(visibleCommands, 0);
                for (auto* title : area->findChildren<QLabel*>(QStringLiteral("RibbonGroupTitle"))) {
                    if (!title->isVisible()) continue;
                    EXPECT_EQ(title->height(), 14);
                    EXPECT_GE(title->mapTo(area->viewport(), QPoint()).y(), 0);
                    EXPECT_LE(title->mapTo(area->viewport(), QPoint(0, title->height())).y(),
                              area->viewport()->height());
                }
            }
        }
    }
}

TEST(UX_WP4_Ribbon, EveryTabFitsWithoutMiddleElision) {
    checkRibbonTabs(UiLanguage::ZhCN);
}

TEST(UX_WP4_Ribbon, EnglishTabsFitWithoutElision) {
    checkRibbonTabs(UiLanguage::EnUS);
}

TEST(UX_WP4_Ribbon, ScreenshotLookupAndCommandRevealPreserveRegistryTabs) {
    QWidget host;
    RibbonBar ribbon(&host);
    host.resize(1600, 200);
    ribbon.resize(1600, ds::size::ribbonH);
    host.show();
    ribbon.rebuild(AppWorkbench::Modeling, UiLanguage::ZhCN, ThemeMode::HorizonLight);
    EXPECT_EQ(host.findChild<QTabWidget*>(QStringLiteral("UgRibbonTabs")), &ribbon);
    int synchronous = -1;
    for (int i = 0; i < ribbon.count(); ++i)
        if (ribbon.tabText(i) == QStringLiteral("同步建模")) synchronous = i;
    ASSERT_GE(synchronous, 0);
    ribbon.setCurrentIndex(synchronous);
    ASSERT_TRUE(ribbon.revealCommand(extrudeId));
    EXPECT_EQ(ribbon.tabText(ribbon.currentIndex()), QStringLiteral("主页"));
    const auto* button = ribbon.buttonForCommand(extrudeId);
    ASSERT_NE(button, nullptr);
    EXPECT_TRUE(button->toolTip().contains(extrudeId));
    EXPECT_TRUE(button->toolTip().contains(QStringLiteral("设计特征")));
    EXPECT_FALSE(ribbon.revealCommand(QStringLiteral("missing")));
    ribbon.rebuild(AppWorkbench::Modeling, UiLanguage::EnUS, ThemeMode::HorizonDark);
    EXPECT_EQ(ribbon.tabText(ribbon.currentIndex()), QStringLiteral("Home"));
    for (const auto* cmd : CommandRegistry::commandsForWorkbench(AppWorkbench::Modeling)) {
        const auto* b = ribbon.buttonForCommand(cmd->id);
        ASSERT_NE(b, nullptr);
        bool found = false;
        for (int i = 0; i < ribbon.count(); ++i)
            found |= ribbon.tabText(i) == cmd->ribbonTabEn && ribbon.widget(i)->isAncestorOf(b);
        EXPECT_TRUE(found) << cmd->id.toStdString();
    }
}

TEST(UX_WP4_Ribbon, FoldedCommandRemainsReachableAndExpandsOnResize) {
    RibbonBar ribbon;
    ribbon.resize(260, ds::size::ribbonH);
    ribbon.rebuild(AppWorkbench::Modeling, UiLanguage::ZhCN, ThemeMode::HorizonLight);
    ribbon.show();
    QApplication::processEvents();
    ASSERT_GT(ribbon.collapsedGroupCount(), 0);
    auto* first = ribbon.buttonForCommand(QStringLiteral("UG_SKETCH_CREATE"));
    ASSERT_NE(first, nullptr);
    EXPECT_TRUE(first->isVisible());
    auto* page = ribbon.currentWidget();
    auto* area = page->findChild<QScrollArea*>();
    auto* left = page->findChild<QToolButton*>(QStringLiteral("RibbonScrollLeft"));
    auto* right = page->findChild<QToolButton*>(QStringLiteral("RibbonScrollRight"));
    ASSERT_NE(area, nullptr);
    ASSERT_NE(left, nullptr);
    ASSERT_NE(right, nullptr);
    ASSERT_GT(area->horizontalScrollBar()->maximum(), 0);
    EXPECT_FALSE(left->isVisible());
    ASSERT_TRUE(right->isVisible());
    right->click();
    ASSERT_TRUE(QTest::qWaitFor([&] {
        return area->horizontalScrollBar()->value() == std::min(240, area->horizontalScrollBar()->maximum());
    }, 1000));
    EXPECT_TRUE(left->isVisible());
    auto* extrude = ribbon.buttonForCommand(extrudeId);
    ASSERT_NE(extrude, nullptr);
    EXPECT_FALSE(extrude->isVisible());
    ASSERT_TRUE(ribbon.revealCommand(extrudeId, false));
    auto* menu = qobject_cast<QMenu*>(QApplication::activePopupWidget());
    ASSERT_NE(menu, nullptr);
    auto* action = menu->activeAction();
    ASSERT_NE(action, nullptr);
    EXPECT_EQ(action->data().toString(), extrudeId);
    EXPECT_TRUE(action->text().contains(QStringLiteral("拉伸\tX")));
    QSignalSpy chosen(&ribbon, &RibbonBar::commandTriggered);
    menu->close();
    action->trigger();
    ASSERT_EQ(chosen.count(), 1);
    EXPECT_EQ(chosen.first().first().toString(), extrudeId);
    ribbon.resize(1600, ds::size::ribbonH);
    QApplication::processEvents();
    EXPECT_EQ(ribbon.collapsedGroupCount(), 0);
    EXPECT_TRUE(extrude->isVisible());
}

TEST(UX_WP4_Finder, InitialsCoverEverySearchableRegistryField) {
    EXPECT_EQ(CommandSearchEngine::pinyinInitials(QStringLiteral("拉伸")), QStringLiteral("ls"));
    EXPECT_EQ(CommandSearchEngine::pinyinInitials(QStringLiteral("基准平面")), QStringLiteral("jzpm"));
    EXPECT_EQ(CommandSearchEngine::pinyinInitials(QStringLiteral("长重调曲行 DXF")), QStringLiteral("cctqx dxf"));
    EXPECT_EQ(CommandSearchEngine::pinyinInitials(QStringLiteral("龘")), QStringLiteral("?"));
    for (const auto& cmd : CommandRegistry::allCommands()) {
        auto fields = cmd.searchKeywords;
        fields << cmd.titleZh << cmd.ribbonTabZh << cmd.ribbonGroupZh;
        for (const auto& field : fields) {
            for (const QChar c : field) {
                if (c.unicode() < 0x4e00 || c.unicode() > 0x9fff) continue;
                const QString initial = CommandSearchEngine::pinyinInitials(QString(c));
                EXPECT_TRUE(initial.size() == 1 && initial.front() >= u'a' && initial.front() <= u'z')
                    << cmd.id.toStdString() << ", " << field.toStdString() << ", U+" << std::hex << int(c.unicode());
            }
        }
        EXPECT_FALSE(CommandSearchEngine::pinyinInitials(cmd.titleZh).contains(QLatin1Char('?')));
    }
}

TEST(UX_WP4_Finder, ScoresNamesPinyinEnglishIdsShortcutsAndWorkbench) {
    const auto query = [](const QString& text) { return CommandSearchEngine::query(text, AppWorkbench::Modeling); };
    auto hits = query(QStringLiteral("ls"));
    ASSERT_FALSE(hits.empty());
    EXPECT_EQ(hits.front().cmd->titleZh, QStringLiteral("拉伸"));
    EXPECT_EQ(hits.front().cmd->id, extrudeId);
    EXPECT_EQ(hits.front().titleHighlights, (QList<QPair<int, int>>{{0, 1}, {1, 1}}));
    hits = query(QStringLiteral("jzpm"));
    ASSERT_FALSE(hits.empty());
    EXPECT_EQ(hits.front().cmd->titleZh, QStringLiteral("基准平面"));
    hits = query(QStringLiteral(" extrude "));
    EXPECT_TRUE(std::any_of(hits.begin(), hits.begin() + std::min<size_t>(3, hits.size()),
                            [](const auto& m) { return m.cmd->id == extrudeId; }));
    hits = query(QStringLiteral("UG_SMD_FLANGE"));
    ASSERT_FALSE(hits.empty());
    EXPECT_EQ(hits.front().cmd->id, QStringLiteral("UG_SMD_FLANGE"));
    hits = query(QStringLiteral("ctrl+e"));
    ASSERT_FALSE(hits.empty());
    EXPECT_EQ(hits.front().cmd->shortcut, QStringLiteral("Ctrl+E"));
    hits = query(QStringLiteral("弯边"));
    const auto flange = std::find_if(hits.begin(), hits.end(), [](const auto& m) {
        return m.cmd->id == QStringLiteral("UG_SMD_FLANGE");
    });
    ASSERT_NE(flange, hits.end());
    EXPECT_FALSE(flange->availableInWorkbench);
    EXPECT_EQ(CommandSearchEngine::preferredWorkbench(*flange->cmd, AppWorkbench::Modeling), AppWorkbench::SheetMetal);
    EXPECT_EQ(flange->titleHighlights, (QList<QPair<int, int>>{{0, 2}}));
    EXPECT_TRUE(CommandSearchEngine::modulePath(*flange->cmd, UiLanguage::ZhCN).startsWith(QStringLiteral("钣金 › ")));
    EXPECT_TRUE(CommandSearchEngine::query(QStringLiteral("ls"), AppWorkbench::Modeling, 0).empty());
}

TEST(UX_WP4_Finder, ShortAsciiQueriesSuppressIncidentalMatches) {
    const auto includes = [](const QString& query, const QString& title) {
        const auto hits = CommandSearchEngine::query(query, AppWorkbench::Modeling,
                                                     int(CommandRegistry::allCommands().size()));
        return std::any_of(hits.begin(), hits.end(), [&](const auto& hit) { return hit.cmd->titleZh == title; });
    };
    const QString repeat = QStringLiteral("重复上一命令");
    const QString section = QStringLiteral("动态截面");
    EXPECT_TRUE(includes("ls", QStringLiteral("拉伸")));
    EXPECT_FALSE(includes("ls", repeat));
    EXPECT_FALSE(includes("ls", section));
    EXPECT_TRUE(includes("ols", repeat));
    EXPECT_TRUE(includes("s_", repeat));
    EXPECT_FALSE(includes("gls", section));
    EXPECT_TRUE(includes("glsl", section));
    EXPECT_TRUE(includes(QStringLiteral("腔"), section));
}

TEST(UX_WP4_Finder, PopupKeyboardAndOutsideClick) {
    QWidget host;
    host.resize(900, 700);
    QLineEdit edit(&host);
    edit.setGeometry(550, 10, 280, 26);
    CommandFinderPopup popup(&edit, &host);
    host.show();
    host.activateWindow();
    edit.setFocus();
    edit.setText(QStringLiteral("UG_"));
    popup.refreshResults();
    EXPECT_TRUE(popup.isVisible());
    EXPECT_EQ(popup.x() + popup.width(), edit.x() + edit.width());
    EXPECT_EQ(popup.y(), edit.y() + edit.height() + 4);
    ASSERT_GT(popup.resultCount(), 10);
    EXPECT_EQ(host.focusWidget(), &edit);
    const QString first = popup.currentCommandId();
    QTest::keyClick(&edit, Qt::Key_PageDown);
    EXPECT_NE(popup.currentCommandId(), first);
    QTest::keyClick(&edit, Qt::Key_PageUp);
    EXPECT_EQ(popup.currentCommandId(), first);
    QTest::keyClick(&edit, Qt::Key_Down);
    EXPECT_NE(popup.currentCommandId(), first);
    QTest::keyClick(&edit, Qt::Key_Up);
    EXPECT_EQ(popup.currentCommandId(), first);
    edit.setText(QStringLiteral("ls"));
    popup.refreshResults();
    QTest::keyClick(&edit, Qt::Key_Tab);
    EXPECT_EQ(edit.text(), QStringLiteral("拉伸"));
    QSignalSpy reveal(&popup, &CommandFinderPopup::revealRequested);
    QTest::keyClick(&edit, Qt::Key_Return, Qt::ShiftModifier);
    ASSERT_EQ(reveal.count(), 1);
    EXPECT_EQ(reveal.first().first().toString(), extrudeId);
    EXPECT_FALSE(popup.isVisible());
    popup.refreshResults();
    QSignalSpy execute(&popup, &CommandFinderPopup::commandChosen);
    QTest::keyClick(&edit, Qt::Key_Return);
    ASSERT_EQ(execute.count(), 1);
    EXPECT_EQ(execute.first().first().toString(), extrudeId);
    popup.refreshResults();
    QTest::mouseClick(&popup, Qt::LeftButton, {}, QPoint(52, 54));
    EXPECT_EQ(execute.count(), 2);
    popup.refreshResults();
    QTest::keyClick(&edit, Qt::Key_Escape);
    EXPECT_FALSE(edit.text().isEmpty());
    QTest::keyClick(&edit, Qt::Key_Escape);
    EXPECT_TRUE(edit.text().isEmpty());
    popup.refreshResults();
    QTest::mouseClick(&host, Qt::LeftButton, {}, QPoint(20, 650));
    EXPECT_FALSE(popup.isVisible());
}

TEST(UX_WP4_Shortcuts, FilterExecutesCurrentWorkbenchCommandAndDismissesOverlay) {
    QWidget host;
    host.resize(1100, 740);
    ShortcutCheatSheet sheet(&host);
    host.show();
    sheet.showOverlay(AppWorkbench::Modeling);
    EXPECT_EQ(sheet.geometry(), host.rect());
    auto* card = sheet.findChild<QFrame*>(QStringLiteral("ShortcutCard"));
    ASSERT_NE(card, nullptr);
    EXPECT_EQ(card->size(), QSize(880, 580));
    auto* filter = sheet.findChild<QLineEdit*>(QStringLiteral("ShortcutFilter"));
    ASSERT_NE(filter, nullptr);
    filter->setText(QStringLiteral("拉伸"));
    const auto buttons = sheet.findChildren<QPushButton*>(QStringLiteral("ShortcutCommand"));
    const auto found = std::find_if(buttons.begin(), buttons.end(), [](auto* b) {
        return b->isVisible() && b->property("commandId").toString() == extrudeId;
    });
    ASSERT_NE(found, buttons.end());
    QSignalSpy chosen(&sheet, &ShortcutCheatSheet::commandChosen);
    (*found)->click();
    ASSERT_EQ(chosen.count(), 1);
    EXPECT_EQ(chosen.first().first().toString(), extrudeId);
    EXPECT_FALSE(sheet.isVisible());
    for (auto key : {Qt::Key_F1, Qt::Key_Question, Qt::Key_Escape}) {
        sheet.showOverlay(AppWorkbench::Drafting);
        QTest::keyClick(filter, key);
        EXPECT_FALSE(sheet.isVisible());
    }
    sheet.showOverlay(AppWorkbench::SheetMetal);
    QTest::mouseClick(&sheet, Qt::LeftButton, {}, QPoint(4, 4));
    EXPECT_FALSE(sheet.isVisible());
}

TEST(UX_WP4_Shortcuts, WorkbenchCommandsExcludeFixedShortcutsAndTheirAliases) {
    QWidget host;
    ShortcutCheatSheet sheet(&host);
    host.show();
    QSet<QString> fixedKeys;
    for (const auto* cap : sheet.findChildren<QLabel*>(QStringLiteral("ShortcutKeycap"))) {
        for (const auto& key : cap->text().split(QStringLiteral(" / "))) fixedKeys.insert(key.toLower());
    }
    for (const QString key : {"ctrl+n", "ctrl+o", "ctrl+s", "ctrl+z", "ctrl+y", "ctrl+k", "ctrl+tab",
                              "f", "ctrl+f", "f8", "home", "end", "w", "?", "f1"})
        EXPECT_TRUE(fixedKeys.contains(key)) << key.toStdString();

    const struct { QString id, key; } applications[] = {
        {"UG_APP_MODELING", "Ctrl+Alt+M"}, {"UG_APP_SBSM", "Ctrl+Alt+N"}, {"UG_APP_DRAFTING", "Ctrl+Shift+D"}
    };
    const auto& registry = CommandRegistry::allCommands();
    for (const auto& app : applications) {
        SCOPED_TRACE(app.id.toStdString());
        const auto* command = CommandRegistry::findById(app.id);
        ASSERT_NE(command, nullptr);
        EXPECT_EQ(command->shortcut, app.key);
        EXPECT_FALSE(fixedKeys.contains(app.key.toLower()));
        const QKeySequence sequence(app.key);
        EXPECT_EQ(std::count_if(registry.begin(), registry.end(), [&](const auto& cmd) {
            return QKeySequence(cmd.shortcut) == sequence;
        }), 1);
    }

    for (auto wb : workbenches) {
        SCOPED_TRACE(::testing::Message() << "workbench " << int(wb));
        sheet.showOverlay(wb);
        int visibleCommands = 0;
        for (const auto* command : sheet.findChildren<QPushButton*>(QStringLiteral("ShortcutCommand"))) {
            if (!command->isVisible()) continue;
            ++visibleCommands;
            const auto* cap = command->findChild<QLabel*>(QStringLiteral("ShortcutKeycap"));
            ASSERT_NE(cap, nullptr);
            EXPECT_FALSE(fixedKeys.contains(cap->text().toLower())) << command->accessibleName().toStdString();
        }
        EXPECT_GT(visibleCommands, 0);
    }
}

} // namespace
} // namespace ugnx::ui
