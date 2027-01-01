#include "ugnx/ui/block_ui_panel.h"
#include "ugnx/ui/ui_design_tokens.h"
#include "ugnx/ui/vector_icons.h"

#include <QApplication>
#include <QDir>
#include <QFileInfo>
#include <QHeaderView>
#include <QMenu>
#include <QScrollArea>
#include <QScrollBar>
#include <QSignalSpy>
#include <QStandardItemModel>
#include <QStandardPaths>
#include <QTabBar>
#include <QTest>
#include <QToolButton>
#include <algorithm>
#include <gtest/gtest.h>

namespace {
using namespace ugnx;
using namespace ugnx::ui;

TEST(UX_WP1, ExpressionStepsRespectModifiersBoundsAndFormulaText) {
    ExpressionSpinEdit edit;
    edit.setUnitSuffix(QStringLiteral("mm"));
    for (const auto& [mod,expected] : QList<QPair<Qt::KeyboardModifier,QString>>{
             {Qt::NoModifier,QStringLiteral("26")}, {Qt::ShiftModifier,QStringLiteral("35")},
             {Qt::ControlModifier,QStringLiteral("25.1")}}) {
        edit.setText(QStringLiteral("25"));
        EXPECT_TRUE(edit.stepBy(1,mod));
        EXPECT_EQ(edit.text(),expected);
    }
    edit.setText(QStringLiteral("120/2"));
    EXPECT_EQ(edit.evaluatedValue(),std::optional<double>(60));
    EXPECT_GT(edit.textMargins().left(),0);
    EXPECT_FALSE(edit.stepBy(1));
    EXPECT_EQ(edit.text(),QStringLiteral("120/2"));

    edit.setMode(ExpressionSpinEdit::Mode::Integer);
    edit.setRange(1,20);
    edit.setText(QStringLiteral("20"));
    EXPECT_TRUE(edit.stepBy(1));
    EXPECT_EQ(edit.text(),QStringLiteral("20"));
    EXPECT_TRUE(edit.stepBy(-1,Qt::ShiftModifier));
    EXPECT_EQ(edit.text(),QStringLiteral("15"));

    ExpressionSpinEdit text;
    text.setText(QStringLiteral("RuiGou CAD 4.2"));
    EXPECT_EQ(text.effectiveMode(),ExpressionSpinEdit::Mode::Text);
    EXPECT_FALSE(text.property("invalid").toBool());
    EXPECT_FALSE(text.stepBy(1));
}

TEST(UX_WP1, CollectorProgressionAndSingleLineHeader) {
    BlockUiDialogPanel panel;
    panel.resize(300,450);
    panel.beginCommand(QStringLiteral("WP1"),QStringLiteral("编辑对象 [编辑历史]"),12);
    auto* group = panel.addBlockGroup(QStringLiteral("对象"));
    auto* first = panel.addCollector(group,QStringLiteral("face"),QStringLiteral("目标平面或圆柱面").repeated(15),
                                     SubshapeKind::Face,false);
    auto* second = panel.addCollector(group,QStringLiteral("edge"),QStringLiteral("边"),SubshapeKind::Edge,false);
    QApplication::processEvents();
    EXPECT_EQ(panel.currentStepCue().stepIndex,1);
    EXPECT_EQ(panel.currentStepCue().stepCount,3);
    EXPECT_LE(first->height(),36);
    auto* label = first->findChild<ElidedLabel*>();
    ASSERT_NE(label,nullptr);
    EXPECT_NE(label->fullText(),label->text());
    EXPECT_EQ(label->toolTip(),label->fullText());
    auto* title = panel.findChild<ElidedLabel*>(QStringLiteral("NxHeaderTitle"));
    ASSERT_NE(title,nullptr);
    EXPECT_EQ(title->fullText(),QStringLiteral("编辑对象"));
    auto* editBadge = panel.findChild<QLabel*>(QStringLiteral("NxEditBadge"));
    ASSERT_NE(editBadge,nullptr);
    EXPECT_EQ(editBadge->text(),QStringLiteral("编辑 #12"));
    QSignalSpy cues(&panel,&BlockUiDialogPanel::stepCueChanged);
    QSignalSpy ok(&panel,&BlockUiDialogPanel::okRequested);
    const QString customHint = QStringLiteral("预览 [工具] ").repeated(25);
    panel.setStatusBanner(customHint);
    EXPECT_EQ(panel.currentStepCue().nextHint, QStringLiteral("单选后自动进入下一步 · ") + customHint.trimmed()
              + QStringLiteral(" · [MB2] [Enter] 下一步 · [Esc] 取消"));
    TopoRef ref;
    first->addOrToggleRef(ref);
    EXPECT_EQ(panel.activeCollector(),second);
    EXPECT_EQ(panel.currentStepCue().stepIndex,2);
    EXPECT_FALSE(panel.currentStepCue().ready);
    ref.kind = SubshapeKind::Edge;
    second->addOrToggleRef(ref);
    EXPECT_TRUE(panel.currentStepCue().ready);
    panel.setStatusBanner(customHint);
    EXPECT_EQ(panel.currentStepCue().nextHint, QStringLiteral("应用 = 保留对话框 · [MB2] [Enter] 确定 · [Esc] 取消"));
    panel.setStatusBanner(QStringLiteral("表达式无效"), true);
    EXPECT_TRUE(panel.findChild<QLabel*>(QStringLiteral("NxStatusBanner"))->isVisible());
    EXPECT_EQ(panel.currentStepCue().stepIndex,3);
    EXPECT_FALSE(panel.advanceOrConfirm());
    EXPECT_EQ(ok.count(),1);
    panel.clearPanel();
    EXPECT_FALSE(panel.isCommandActive());
    EXPECT_EQ(panel.currentStepCue().stepIndex,0);
    EXPECT_GT(cues.count(),0);
    EXPECT_TRUE(panel.findChild<StepCueBanner*>()->isHidden());
}

TEST(UX_WP1, FieldGridFitsTheViewportWithLongComboItems) {
    BlockUiDialogPanel panel;
    panel.resize(330, 230);
    panel.beginCommand(QStringLiteral("WP1"), QStringLiteral("移动对象"));
    auto* group = panel.addBlockGroup(QStringLiteral("参数"));
    const QString longLabel = QStringLiteral("运动方式").repeated(8);
    const QString longItem = QStringLiteral("动态三轴手柄 / ΔXYZ 平移+绕轴旋转");
    auto* combo = panel.addEnumCombo(group, "mode", longLabel, {longItem, QStringLiteral("平移")});
    auto* length = panel.addExpressionField(group, "length", longLabel, "25", "mm");
    auto* text = panel.addTextField(group, "name", longLabel, {});
    auto* count = panel.addExpressionField(group, "count", QStringLiteral("数量"), "2", {});
    auto* autoText = panel.addExpressionField(group, "auto", QStringLiteral("文字"), "RuiGou CAD", {});
    auto* toggle = panel.addToggle(group, "preview", QStringLiteral("显示预览"));
    auto* collector = panel.addCollector(group, "target", longLabel, SubshapeKind::Face);
    auto* area = panel.findChild<QScrollArea*>();
    ASSERT_NE(area, nullptr);
    auto* viewport = area->viewport();
    const auto bounds = [viewport](QWidget* widget) {
        return QRect(widget->mapTo(viewport, QPoint(0, 0)), widget->size());
    };

    const QList<QWidget*> fields{combo, length, text, count, autoText};
    for (const QSize size : {QSize(330,230), QSize(410,600), QSize(330,600)}) {
        panel.resize(size);
        QApplication::processEvents();
        SCOPED_TRACE(::testing::Message() << "panel " << size.width() << "x" << size.height());
        EXPECT_EQ(panel.width(), size.width());
        EXPECT_TRUE(QTest::qWaitFor([&] { return area->verticalScrollBar()->isVisible() == (size.height() == 230); }));
        EXPECT_EQ(area->widget()->width(), viewport->width());
        EXPECT_EQ(area->horizontalScrollBar()->maximum(), 0);
        const QRect expected = bounds(length);
        EXPECT_GT(expected.width(), 0);
        for (auto* field : fields) {
            const QRect actual = bounds(field);
            EXPECT_NEAR(actual.left(), expected.left(), 1);
            EXPECT_NEAR(actual.right(), expected.right(), 1);
            auto* unit = field->parentWidget()->findChild<QLabel*>(QStringLiteral("NxUnitLabel"));
            ASSERT_NE(unit, nullptr);
            EXPECT_EQ(unit->width(), 28);
            EXPECT_TRUE(unit->alignment().testFlag(Qt::AlignRight));
            EXPECT_EQ(unit->text(), field == length ? QStringLiteral("mm") : QString());
            EXPECT_EQ(bounds(unit).left(), actual.right() + 1 + ds::space::xs);
            EXPECT_LT(bounds(unit).right(), viewport->width());
            EXPECT_EQ(actual.left(), bounds(field->parentWidget()).left() + 92 + 20 + 2 * ds::space::xs);
        }
        EXPECT_LT(bounds(collector).right(), viewport->width());
        EXPECT_EQ(bounds(toggle).left(), bounds(text->parentWidget()).left());
    }
    for (const auto* field : QList<QWidget*>{combo, length, text}) {
        const auto labels = field->parentWidget()->findChildren<QLabel*>();
        const auto it = std::find_if(labels.cbegin(), labels.cend(), [field](const QLabel* l) { return l->buddy() == field; });
        ASSERT_NE(it, labels.cend());
        EXPECT_EQ((*it)->width(), 92);
        EXPECT_NE((*it)->text(), longLabel);
        EXPECT_EQ((*it)->toolTip(), longLabel);
    }
    EXPECT_EQ(combo->toolTip(), longItem);
    EXPECT_GE(combo->view()->minimumWidth(), combo->view()->sizeHintForColumn(0) + 24);
    panel.setEnumIndex("mode", 1);
    EXPECT_EQ(combo->toolTip(), combo->currentText());
    panel.findChild<QToolButton*>(QStringLiteral("NxHeaderReset"))->click();
    EXPECT_EQ(combo->toolTip(), longItem);
}

TEST(UX_WP1, OptionalAndHiddenCollectorsFollowVisibleOrder) {
    BlockUiDialogPanel panel;
    panel.beginCommand(QStringLiteral("WP1"),QStringLiteral("对象"));
    auto* group = panel.addBlockGroup(QStringLiteral("对象"));
    auto* optional = panel.addCollector(group,QStringLiteral("hint"),QStringLiteral("方向 (Optional)"),SubshapeKind::Edge);
    auto* hidden = panel.addCollector(group,QStringLiteral("hidden"),QStringLiteral("备用"),SubshapeKind::Face);
    auto* required = panel.addCollector(group,QStringLiteral("face"),QStringLiteral("面"),SubshapeKind::Face);
    hidden->hide();
    EXPECT_EQ(panel.activeCollector(),optional);
    EXPECT_TRUE(panel.currentStepCue().optional);
    EXPECT_EQ(panel.currentStepCue().stepCount,3);
    EXPECT_TRUE(panel.advanceOrConfirm());
    EXPECT_EQ(panel.activeCollector(),required);
    panel.setCollectorOptional(QStringLiteral("face"),true);
    EXPECT_TRUE(panel.currentStepCue().ready);
    optional->hide();
    hidden->show();
    EXPECT_FALSE(panel.currentStepCue().ready);
    EXPECT_TRUE(panel.advanceOrConfirm());
    EXPECT_EQ(panel.activeCollector(),hidden);
}

TEST(UX_WP1, KeyboardAndExpressionMenuUseCurrentContext) {
    ExpressionTable table;
    ASSERT_TRUE(table.setExpression("length","120").ok());
    BlockUiDialogPanel panel;
    panel.resize(420,440);
    panel.beginCommand(QStringLiteral("WP1"),QStringLiteral("参数"));
    auto* group = panel.addBlockGroup(QStringLiteral("参数"));
    auto* edit = qobject_cast<ExpressionSpinEdit*>(panel.addExpressionField(
        group,QStringLiteral("length"),QStringLiteral("长度"),QStringLiteral("length/2")));
    ASSERT_NE(edit,nullptr);
    EXPECT_TRUE(edit->property("invalid").toBool());
    panel.setExpressionContext(&table);
    EXPECT_EQ(edit->evaluatedValue(),std::optional<double>(60));
    EXPECT_FALSE(edit->property("invalid").toBool());
    auto* fx = edit->parentWidget()->findChild<QToolButton*>();
    ASSERT_NE(fx,nullptr);
    ASSERT_NE(fx->menu(),nullptr);
    fx->menu()->aboutToShow();
    auto* variables = fx->menu()->actions().front()->menu();
    ASSERT_NE(variables,nullptr);
    ASSERT_EQ(variables->actions().size(),1);
    edit->setText(QStringLiteral("1+"));
    edit->setCursorPosition(2);
    variables->actions().front()->trigger();
    EXPECT_EQ(edit->text(),QStringLiteral("1+length"));
    EXPECT_EQ(edit->evaluatedValue(),std::optional<double>(121));
    fx->menu()->actions().back()->trigger();
    EXPECT_EQ(edit->text(),QStringLiteral("length/2"));

    auto* text = panel.addTextField(group,QStringLiteral("name"),QStringLiteral("名称"),{},QStringLiteral("输入名称"));
    EXPECT_TRUE(text->alignment().testFlag(Qt::AlignLeft));
    EXPECT_EQ(text->placeholderText(),QStringLiteral("输入名称"));
    EXPECT_EQ(text->parentWidget()->findChild<QToolButton*>(),nullptr);
    auto* count = qobject_cast<ExpressionSpinEdit*>(panel.addExpressionField(
        group,QStringLiteral("count"),QStringLiteral("复制数量 (1–20)"),QStringLiteral("19"),{}));
    ASSERT_NE(count,nullptr);
    panel.activateWindow();
    if (!panel.isActiveWindow()) QApplication::setActiveWindow(&panel);
    QApplication::processEvents();
    count->setFocus();
    QTest::keyClick(count,Qt::Key_Up,Qt::ShiftModifier);
    EXPECT_EQ(count->text(),QStringLiteral("20"));
    QSignalSpy ok(&panel,&BlockUiDialogPanel::okRequested);
    QSignalSpy cancel(&panel,&BlockUiDialogPanel::cancelRequested);
    count->setText(QStringLiteral("022"));
    QTest::keyClick(count,Qt::Key_Return);
    EXPECT_EQ(count->text(),QStringLiteral("20"));
    EXPECT_EQ(ok.count(),1);
    QTest::keyClick(count,Qt::Key_Escape);
    EXPECT_EQ(cancel.count(),1);

    panel.clearPanel();
    panel.beginCommand(QStringLiteral("WP1"),QStringLiteral("新参数"));
    auto* next = panel.addExpressionField(nullptr,QStringLiteral("length"),QStringLiteral("长度"),QStringLiteral("length/2"));
    EXPECT_TRUE(next->property("invalid").toBool());
}

TEST(UX_WP1, WheelRequiresFocusAndScrubbingKeepsSubstepMotion) {
    BlockUiDialogPanel panel;
    panel.resize(360,340);
    panel.beginCommand(QStringLiteral("WP1"),QStringLiteral("参数"));
    auto* group = panel.addBlockGroup(QStringLiteral("参数"));
    auto* edit = qobject_cast<ExpressionSpinEdit*>(panel.addExpressionField(
        group,QStringLiteral("angle"),QStringLiteral("角度"),QStringLiteral("30"),QStringLiteral("deg")));
    ASSERT_NE(edit,nullptr);
    auto* label = edit->parentWidget()->findChild<ScrubLabel*>();
    ASSERT_NE(label,nullptr);
    panel.activateWindow();
    if (!panel.isActiveWindow()) QApplication::setActiveWindow(&panel);
    QApplication::processEvents();
    panel.setFocus();
    auto wheel = [&](int delta) {
        const QPoint local = edit->rect().center();
        QWheelEvent event(local,edit->mapToGlobal(local),{},QPoint(0,delta),Qt::NoButton,Qt::ShiftModifier,
                          Qt::NoScrollPhase,false);
        QApplication::sendEvent(edit,&event);
    };
    wheel(120);
    EXPECT_EQ(edit->text(),QStringLiteral("30"));
    edit->setFocus();
    wheel(60);
    EXPECT_EQ(edit->text(),QStringLiteral("30"));
    wheel(60);
    EXPECT_EQ(edit->text(),QStringLiteral("45"));
    QTest::keyClick(edit,Qt::Key_PageDown);
    EXPECT_EQ(edit->text(),QStringLiteral("35"));

    QSignalSpy changed(&panel,&BlockUiDialogPanel::parametersChanged);
    auto drag = [&](QEvent::Type type, int x) {
        const QPoint at(x,8);
        const Qt::MouseButton button = type == QEvent::MouseMove ? Qt::NoButton : Qt::LeftButton;
        const Qt::MouseButtons held = type == QEvent::MouseButtonRelease ? Qt::NoButton : Qt::LeftButton;
        QMouseEvent event(type,at,label->mapToGlobal(at),button,held,Qt::ControlModifier);
        QApplication::sendEvent(label,&event);
    };
    drag(QEvent::MouseButtonPress,8);
    drag(QEvent::MouseMove,11);
    EXPECT_EQ(edit->text(),QStringLiteral("35"));
    drag(QEvent::MouseMove,16);
    drag(QEvent::MouseButtonRelease,16);
    EXPECT_EQ(edit->text(),QStringLiteral("35.2"));
    EXPECT_EQ(changed.count(),1);
    EXPECT_EQ(label->cursor().shape(),Qt::SizeHorCursor);
    QTest::mouseClick(label,Qt::LeftButton);
    EXPECT_EQ(edit->selectedText(),edit->text());
}

TEST(UX_WP1, TypedTableReinfersAlignmentAndLimitsVisibleRows) {
    BlockUiDialogPanel panel;
    panel.beginCommand(QStringLiteral("WP1"),QStringLiteral("折弯表"));
    QStringList headers;
    for (int col = 0; col < 7; ++col) headers << QString::number(col);
    QList<QStringList> rows;
    for (int row = 0; row < 7; ++row)
        rows << QStringList{QStringLiteral("折弯"),QString::number(row),QString::number(-0.5*row),
                            QStringLiteral("1"),QStringLiteral("2"),QStringLiteral("3"),QStringLiteral("4")};
    auto* table = panel.addDataTable(nullptr,QStringLiteral("steps"),headers,rows);
    EXPECT_EQ(table->objectName(), QStringLiteral("NxDataTable"));
    ASSERT_EQ(table->rowCount(),7);
    ASSERT_EQ(table->columnCount(),7);
    EXPECT_FALSE(table->item(0,0)->textAlignment() & Qt::AlignRight);
    EXPECT_TRUE(table->item(0,1)->textAlignment() & Qt::AlignRight);
    panel.resize(450, 500);
    QApplication::processEvents();
    EXPECT_FALSE(table->horizontalHeader()->stretchLastSection());
    for (int col = 0; col < table->columnCount(); ++col) {
        EXPECT_EQ(table->horizontalHeader()->sectionResizeMode(col), col < 2 ? QHeaderView::ResizeToContents : QHeaderView::Stretch);
        EXPECT_EQ(table->horizontalHeaderItem(col)->textAlignment(), table->item(0,col)->textAlignment());
        if (col >= 2) {
            EXPECT_TRUE(table->item(0,col)->textAlignment() & Qt::AlignRight);
            EXPECT_NEAR(table->columnWidth(col), table->columnWidth(2), 1);
        }
    }
    rows[0][1] = QStringLiteral("无");
    rows[0][3].clear();
    const auto more = rows;
    rows.append(more);
    panel.setDataTableRows(QStringLiteral("steps"),rows);
    EXPECT_EQ(table->rowCount(),14);
    EXPECT_FALSE(table->item(1,1)->textAlignment() & Qt::AlignRight);
    EXPECT_FALSE(table->horizontalHeaderItem(3)->textAlignment() & Qt::AlignRight);
    EXPECT_EQ(table->horizontalHeader()->sectionResizeMode(3), QHeaderView::ResizeToContents);
    EXPECT_EQ(table->sizeHint().height(),table->horizontalHeader()->sizeHint().height()+10*22+2);
    int clicked = 0;
    const auto chips = panel.addActionChips(nullptr,{{QStringLiteral("水平"),[&clicked] { ++clicked; }}});
    ASSERT_EQ(chips.size(),1);
    EXPECT_TRUE(chips.front()->property("chip").toBool());
    chips.front()->click();
    EXPECT_EQ(clicked,1);
}

TEST(UX_WP1, DarkStylesAndLegacyTokensFollowThePalette) {
    const auto mode = ThemeMode::HorizonDark;
    const auto p = ds::palette(mode);
    const auto t = HorizonTheme::tokens(mode);
    EXPECT_EQ(t.accentPrimary,p.accent);
    EXPECT_EQ(t.ribbonGroupBorder,p.divider);
    EXPECT_EQ(t.viewportBottomGrad,p.viewportBottom);
    const auto qss = HorizonTheme::buildStyleSheet(mode);
    for (const auto* light : {"#EFF6FA","#F1F5F9","#E0F2FE"}) EXPECT_FALSE(qss.contains(QLatin1String(light),Qt::CaseInsensitive));
    EXPECT_TRUE(qss.contains(p.focusRing.name()));
}

TEST(UX_WP1, CompactMenusAndDocumentTabArrowsUseThemedStyles) {
    const QDir cache(QStandardPaths::writableLocation(QStandardPaths::CacheLocation));
    for (const auto mode : {ThemeMode::HorizonLight, ThemeMode::HorizonDark}) {
        const auto qss = HorizonTheme::buildStyleSheet(mode);
        EXPECT_TRUE(qss.contains(QStringLiteral("QMenuBar[compact=\"true\"]::item")));
        EXPECT_TRUE(qss.contains(QStringLiteral("QTabBar#UgDocTabs::scroller")));
        const auto theme = mode == ThemeMode::HorizonDark ? QStringLiteral("dark") : QStringLiteral("light");
        for (const auto& direction : {QStringLiteral("left"), QStringLiteral("right")}) {
            const auto name = QStringLiteral("ugnx_chevron_%1_%2.png").arg(direction, theme);
            SCOPED_TRACE(name.toStdString());
            const auto path = QDir::fromNativeSeparators(cache.filePath(name));
            EXPECT_TRUE(qss.contains(QStringLiteral("QTabBar#UgDocTabs QToolButton::%1-arrow { image: url(\"%2\")")
                                         .arg(direction, path)));
            const QFileInfo png(path);
            EXPECT_TRUE(png.isFile());
            EXPECT_GT(png.size(), 0);
        }
    }
}

TEST(UX_WP1, EveryIconHasInkAndCacheSeparatesDpiAndTheme) {
    for (int i = int(CadIconId::AppLogo); i <= int(CadIconId::UiStepDone); ++i) {
        for (const bool dark : {false,true}) {
            for (const qreal dpr : {1.,2.}) {
                SCOPED_TRACE(::testing::Message() << "id=" << i << " dark=" << dark << " dpr=" << dpr);
                const auto id = static_cast<CadIconId>(i);
                const auto pix = VectorIcons::pixmap(id,18,dpr,dark);
                ASSERT_FALSE(pix.isNull());
                EXPECT_EQ(pix.width(),qRound(18*dpr));
                EXPECT_EQ(pix.devicePixelRatio(),dpr);
                const auto image = pix.toImage();
                bool ink = false;
                for (int y = 0; y < image.height() && !ink; ++y)
                    for (int x = 0; x < image.width() && !ink; ++x) ink = qAlpha(image.pixel(x,y)) != 0;
                EXPECT_TRUE(ink);
                EXPECT_EQ(VectorIcons::pixmap(id,18,dpr,dark).cacheKey(),pix.cacheKey());
            }
        }
    }
}

TEST(UX_WP1, ResourceTabsStayUprightAndEyeHitTargetIsLocal) {
    ResourceTabWidget tabs;
    tabs.addTab(new QWidget,QStringLiteral("部件CAD"));
    tabs.resize(320,400);
    tabs.show();
    QApplication::processEvents();
    EXPECT_EQ(tabs.tabPosition(),QTabWidget::West);
    EXPECT_EQ(tabs.tabBar()->tabRect(0).width(),36);
    NavigatorItemDelegate delegate;
    QStandardItemModel model(1,1);
    const auto index = model.index(0,0);
    model.setData(index,true,NavigatorItemDelegate::VisibilityToggleRole);
    QStyleOptionViewItem option;
    option.rect = QRect(0,0,80,24);
    QSignalSpy toggle(&delegate,&NavigatorItemDelegate::visibilityToggleClicked);
    auto click = [&](QPointF pos) {
        QMouseEvent event(QEvent::MouseButtonRelease,pos,pos,Qt::LeftButton,Qt::NoButton,Qt::NoModifier);
        delegate.editorEvent(&event,&model,option,index);
    };
    click(QPointF(60,12));
    EXPECT_TRUE(toggle.isEmpty());
    click(QPointF(12,12));
    ASSERT_EQ(toggle.size(),1);
    EXPECT_EQ(toggle.first().first().toModelIndex(),index);
}

TEST(UX_WP1, MaterialTextKeepsItsPrefixAndStatusUsesOnlyTheTrailingIcon) {
    NavigatorItemDelegate delegate;
    QStandardItemModel model(1,2);
    const auto material = model.index(0,1);
    model.setData(material, QStringLiteral("6061-T6 铝合金 / 长材料说明"), Qt::DisplayRole);
    QStyleOptionViewItem option;
    option.rect = QRect(0,0,124,24);
    const auto render = [&](NavigatorItemDelegate::Status status, Qt::TextElideMode elide) {
        model.setData(material, int(status), NavigatorItemDelegate::StatusRole);
        option.textElideMode = elide;
        QImage cell(option.rect.size(), QImage::Format_ARGB32_Premultiplied);
        cell.fill(Qt::transparent);
        QPainter painter(&cell);
        delegate.paint(&painter, option, material);
        painter.end();
        return cell;
    };
    using Status = NavigatorItemDelegate::Status;
    const auto fixed = render(Status::Fixed, Qt::ElideMiddle);
    EXPECT_EQ(fixed, render(Status::Fixed, Qt::ElideRight));
    const auto work = render(Status::WorkPart, Qt::ElideMiddle);
    const int iconLeft = option.rect.width() - ds::space::xs - 12;
    EXPECT_EQ(fixed.copy(0,0,iconLeft,24), work.copy(0,0,iconLeft,24));
    EXPECT_NE(fixed.copy(iconLeft,0,12,24), work.copy(iconLeft,0,12,24));
}

} // namespace
