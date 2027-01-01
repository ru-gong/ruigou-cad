#include "ugnx/core/brand_identity.h"
#include "ugnx/core/workspace_archive.h"
#include "ugnx/ui/about_dialog.h"
#include "ugnx/ui/main_window.h"
#include "ugnx/ui/ui_widgets.h"
#include "ugnx/ui/ui_design_tokens.h"
#include "ugnx/ui/vector_icons.h"

#include <gtest/gtest.h>
#include "ugnx/kernel/cad_exchange.h"
#include <QApplication>
#include <QComboBox>
#include <QDir>
#include <QFile>
#include <QJsonArray>
#include <QLineEdit>
#include <QListWidget>
#include <QMenu>
#include <QScopeGuard>
#include <QToolButton>
#include <QClipboard>
#include <QJsonDocument>
#include <QJsonObject>
#include <QMenuBar>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QScrollBar>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QTest>

namespace {
using namespace ugnx;
using namespace ugnx::ui;

TEST(BRAND_About, LegalNoticeFingerprintAndCopy) {
    AboutDialog dialog(ThemeMode::HorizonLight);
    dialog.show();
    auto* legal = dialog.findChild<QLabel*>("RgLegalText");
    auto* copy = dialog.findChild<QPushButton*>("RgCopyVersion");
    ASSERT_TRUE(legal && copy);
    EXPECT_EQ(dialog.size(), QSize(600, 560));
    EXPECT_TRUE(legal->text().contains("著作权人：汝工"));
    EXPECT_TRUE(legal->text().contains("RuGong Studio"));
    EXPECT_TRUE(legal->text().contains("第三方开源组件"));
    EXPECT_TRUE(brand::signatureIntact());
    EXPECT_STREQ(brand::version(), "4.2.1");
    EXPECT_TRUE(QString(brand::buildId()).startsWith(QStringLiteral("RG-%1-").arg(brand::version())));
    copy->click();
    const QString copied = qApp->clipboard()->text();
    EXPECT_TRUE(copied.contains(brand::buildId()));
    EXPECT_TRUE(copied.contains("睿构三维 CAD"));
    EXPECT_TRUE(copied.contains("RuGong Studio"));
    EXPECT_TRUE(copied.contains("汝工"));
}

class BrandWindow : public ::testing::Test {
protected:
    void SetUp() override {
        testMode = QStandardPaths::isTestModeEnabled();
        QStandardPaths::setTestModeEnabled(true);
        ASSERT_TRUE(registry.isValid());
        window = std::make_unique<MainWindow>(nullptr, registry.filePath("recent.json").toStdString());
        window->setInteractivePromptsSuppressed(true);
        window->setFixedSize(1600, 960);
        window->show();
        QApplication::processEvents();
    }
    void TearDown() override {
        window.reset();
        QStandardPaths::setTestModeEnabled(testMode);
    }
    QTemporaryDir registry;
    bool testMode = false;
    std::unique_ptr<MainWindow> window;
};
using BRAND_Shell = BrandWindow;
using BRAND_Gateway = BrandWindow;
using BRAND_Files = BrandWindow;
using BRAND_Export = BrandWindow;

QByteArray contents(const QString& path) {
    QFile file(path);
    EXPECT_TRUE(file.open(QIODevice::ReadOnly)) << path.toStdString();
    return file.readAll();
}

void checkText(QString text) {
    static const QRegularExpression command("UG_[A-Z0-9_]+");
    static const QRegularExpression legacy("(?<![A-Za-z0-9_])(UG|NX)(?![A-Za-z0-9_])|UGNX|NX ?STUDIO|NX Studio|"
                                           "(?i:Siemens|Unigraphics|Teamcenter|西门子)|WAVE");
    text.remove(command);
    EXPECT_FALSE(legacy.match(text).hasMatch()) << text.toStdString();
}

TEST_F(BRAND_Shell, NoLegacyMarksInVisibleText) {
    for (auto workbench : {AppWorkbench::Gateway, AppWorkbench::Modeling, AppWorkbench::SketchTask,
                           AppWorkbench::ShapeStudio, AppWorkbench::SheetMetal, AppWorkbench::Assemblies,
                           AppWorkbench::PmiAnalysis, AppWorkbench::Drafting}) {
        window->switchWorkbench(workbench);
        QApplication::processEvents();
        checkText(window->windowTitle());
        for (auto* menu : window->findChildren<QMenu*>()) checkText(menu->title());
        for (auto* action : window->findChildren<QAction*>()) {
            checkText(action->text());
            checkText(action->toolTip());
            checkText(action->statusTip());
        }
        for (auto* button : window->findChildren<QAbstractButton*>()) {
            checkText(button->text());
            checkText(button->toolTip());
        }
        for (auto* label : window->findChildren<QLabel*>()) {
            checkText(label->text());
            checkText(label->toolTip());
            if (auto* elided = dynamic_cast<ElidedLabel*>(label)) checkText(elided->fullText());
        }
        for (auto* edit : window->findChildren<QLineEdit*>()) checkText(edit->placeholderText());
        for (auto* combo : window->findChildren<QComboBox*>()) {
            checkText(combo->toolTip());
            for (int i = 0; i < combo->count(); ++i) checkText(combo->itemText(i));
        }
        for (auto* bar : window->findChildren<QTabBar*>()) {
            for (int i = 0; i < bar->count(); ++i) {
                checkText(bar->tabText(i));
                checkText(bar->tabToolTip(i));
            }
        }
        for (auto* table : window->findChildren<QTableWidget*>()) {
            for (int i = 0; i < table->columnCount(); ++i)
                if (auto* header = table->horizontalHeaderItem(i)) checkText(header->text());
            for (int i = 0; i < table->rowCount(); ++i)
                if (auto* header = table->verticalHeaderItem(i)) checkText(header->text());
        }
    }
    for (const auto& cmd : CommandRegistry::allCommands()) {
        for (const auto& field : {cmd.titleZh, cmd.titleEn, cmd.tooltipZh, cmd.ribbonTabZh, cmd.ribbonTabEn,
                                  cmd.ribbonGroupZh, cmd.ribbonGroupEn, cmd.searchKeywords.join(" ")}) checkText(field);
    }
}

TEST_F(BRAND_Shell, CapsuleFitsLegacyBudgetAndCarriesCopyright) {
    auto* corner = window->classicMenuBar()->cornerWidget(Qt::TopLeftCorner);
    ASSERT_NE(corner, nullptr);
    auto* capsule = corner->findChild<QPushButton*>("NxBrand");
    ASSERT_NE(capsule, nullptr);
    EXPECT_EQ(capsule->text(), QStringLiteral("睿构"));
    EXPECT_EQ(corner->findChildren<QToolButton*>().size(), 6);
    EXPECT_TRUE(capsule->toolTip().contains("RuGong Studio"));
    EXPECT_TRUE(window->windowTitle().contains(QStringLiteral("睿构三维 CAD %1").arg(brand::version())));
    for (const auto mode : {ThemeMode::HorizonLight, ThemeMode::HorizonDark}) {
        window->setThemeMode(mode);
        for (int width : {1280, 1360, 1499, 1500, 1600}) {
            window->setFixedSize(width, width == 1280 ? 800 : 960);
            QApplication::processEvents();
            EXPECT_LE(capsule->sizeHint().width(), 78) << width;
            EXPECT_EQ(capsule->width(), 78) << width;
        }
    }
}

TEST_F(BRAND_Gateway, HeroCardAndCopyrightFitWithRecovery) {
    WorkspaceArchive::recordRecentFile(registry.filePath("housing.rgcad").toStdString(), "RGCAD",
                                       registry.filePath("recent.json").toStdString());
    window->setThemeMode(ThemeMode::HorizonLight);
    window->switchWorkbench(AppWorkbench::Gateway);
    auto* scroll = window->findChild<QScrollArea*>("GatewayScroll");
    auto* banner = window->findChild<QFrame*>("GatewayRecovery");
    ASSERT_TRUE(scroll && banner);
    banner->show();
    QApplication::processEvents();
    for (auto name : {"GatewayEmblem", "GatewayHeroCard", "GatewayCopyright"}) {
        auto* widget = scroll->findChild<QWidget*>(name);
        ASSERT_NE(widget, nullptr);
        EXPECT_TRUE(widget->isVisible());
    }
    EXPECT_EQ(scroll->findChild<QWidget*>("GatewayIpBadge"), nullptr);
    auto* heroCard = scroll->findChild<QFrame*>("GatewayHeroCard");
    ASSERT_NE(heroCard, nullptr);
    EXPECT_EQ(heroCard->height(), 84);
    auto* hero = heroCard->findChild<QLabel*>("GatewayHero");
    ASSERT_NE(hero, nullptr);
    EXPECT_EQ(hero->text(), QStringLiteral("欢迎使用 睿构三维 CAD %1").arg(brand::version()));
    auto* copyright = scroll->findChild<QLabel*>("GatewayCopyright");
    ASSERT_NE(copyright, nullptr);
    EXPECT_TRUE(copyright->text().contains("汝工数字工程工作室 (RuGong Studio)"));
    auto* recent = scroll->findChild<QListWidget*>();
    ASSERT_NE(recent, nullptr);
    ASSERT_TRUE(recent->isVisible() && banner->isVisible());
    EXPECT_EQ(recent->height(), 76);
    EXPECT_EQ(scroll->verticalScrollBar()->maximum(), 0);
    auto* emblem = scroll->findChild<QLabel*>("GatewayEmblem");
    ASSERT_NE(emblem, nullptr);
    const auto key = emblem->pixmap().cacheKey();
    window->setThemeMode(ThemeMode::HorizonDark);
    banner->show();
    QApplication::processEvents();
    EXPECT_NE(key, emblem->pixmap().cacheKey());
    ASSERT_TRUE(recent->isVisible() && banner->isVisible());
    EXPECT_EQ(scroll->verticalScrollBar()->maximum(), 0);
}

SafeTag addBlock(PartDocument& part) {
    FeatureRecord record;
    record.kind = FeatureKind::Block;
    record.name = "检验块";
    record.paramsJson = R"({"dx":20,"dy":18,"dz":12})";
    return part.addFeature(std::move(record), true);
}

TEST_F(BRAND_Files, RgcadPrimaryAndLegacyUgnxRoundTrip) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    EXPECT_TRUE(brand::isNativeProjectPath("A.RGCAD"));
    EXPECT_TRUE(brand::isLegacyProjectPath("A.UGNX"));
    window->createNewPartTab("Round trip");
    addBlock(window->partDoc());
    const int index = window->activeDocumentTabIndex();
    window->createNewDrawingTab("A3");
    window->activateDocumentTab(index);
    for (auto name : {"source.ugnx", "x.rgcad", "y.ugnx"}) {
        const QString path = dir.filePath(name);
        const bool legacy = path.endsWith(".ugnx");
        const auto count = window->partDoc().features().size();
        ASSERT_GT(count, 0u);
        std::string error;
        ASSERT_TRUE(window->saveWorkspaceToFile(path.toStdString(), &error)) << error;
        const auto root = QJsonDocument::fromJson(contents(path)).object();
        EXPECT_EQ(root["format"].toString(), legacy ? "UGNX_STUDIO_WORKSPACE_V4" : "RGCAD_WORKSPACE_V4");
        EXPECT_TRUE(root["generator"].toString().contains(QStringLiteral("睿构三维 CAD %1").arg(brand::version())));
        for (auto part : root["parts"].toArray())
            if (!part.isNull()) EXPECT_EQ(part.toObject()["format"].toString(), legacy ? "UGNX_STUDIO_PART_V2" : "RGCAD_PART_V2");
        for (auto sheet : root["sheets"].toArray())
            EXPECT_EQ(sheet.toObject()["format"].toString(), legacy ? "UGNX_DRAWING_SHEET_V4" : "RGCAD_DRAWING_SHEET_V4");
        window->createNewPartTab("Blank");
        window->openDocumentPath(path);
        ASSERT_EQ(window->partDoc().partName(), "Round trip");
        EXPECT_EQ(window->partDoc().features().size(), count);
        if (QString(name) == "source.ugnx") addBlock(window->partDoc());
    }
}

TEST_F(BRAND_Export, DrawingAndExchangeMetadata) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    DrawingSheet sheet;
    EXPECT_EQ(sheet.titleBlock.designer, "汝工");
    EXPECT_TRUE(sheet.titleBlock.drawingNumber.starts_with("RG-"));
    auto part = std::make_shared<PartDocument>();
    addBlock(*part);
    ASSERT_TRUE(part->primarySolidBody());
    AssemblyDocument assy;
    assy.addComponent(part, "Block");
    DraftingEngine::updateSheetFromAssembly(sheet, assy);
    ASSERT_FALSE(sheet.bomRows.empty());
    EXPECT_TRUE(sheet.bomRows.front().partNumber.starts_with("RG-"));
    const auto svg = dir.filePath("drawing.svg"), dxf = dir.filePath("drawing.dxf");
    ASSERT_EQ(DraftingEngine::exportSheetToSvg(sheet, svg.toStdString()), ErrorCode::Ok);
    ASSERT_EQ(DraftingEngine::exportSheetToDxf(sheet, dxf.toStdString()), ErrorCode::Ok);
    EXPECT_TRUE(contents(svg).contains(QStringLiteral("睿构三维 CAD %1").arg(brand::version()).toUtf8()));
    EXPECT_TRUE(contents(dxf).replace("\r","").contains("$LASTSAVEDBY\n1\nRuGong"));
    const std::vector<ImportedStepItem> items{{"Block", part->primarySolidBody()->brep}};
    const auto obj = dir.filePath("sample.obj"), step = dir.filePath("sample.step"), iges = dir.filePath("sample.igs");
    ASSERT_EQ(CadExchange::exportObj(obj.toStdString(), items), ErrorCode::Ok);
    const auto objHeader = contents(obj).split('\n').first();
    EXPECT_TRUE(objHeader.contains("RuiGou CAD") || objHeader.contains("RuGong"));
    ASSERT_EQ(CadExchange::exportStep(step.toStdString(), items), ErrorCode::Ok);
    EXPECT_TRUE(contents(step).contains("'RuGong'"));
    EXPECT_TRUE(contents(step).contains(QStringLiteral("RuiGou CAD %1").arg(brand::version()).toUtf8()));
    ASSERT_EQ(CadExchange::exportIges(iges.toStdString(), items), ErrorCode::Ok);
    EXPECT_TRUE(contents(iges).contains(QStringLiteral("RuiGou CAD %1").arg(brand::version()).toUtf8()));
}

TEST_F(BRAND_Export, RenderStampAndPngMetadata) {
    window->switchWorkbench(AppWorkbench::Modeling);
    addBlock(window->partDoc());
    window->refreshAllNavigatorsAndViewport(true);
    auto* view = window->viewport3D();
    QApplication::processEvents();
    if (!view->isValid()) GTEST_SKIP() << "OpenGL context unavailable";
    const auto clean = view->captureHighResImage();
    ASSERT_FALSE(clean.isNull());
    const QString path = QDir::temp().filePath("ugnx_autotest_render.png");
    // Preserve earlier test output and require that the command creates a fresh image.
    QTemporaryDir backup(QDir::temp().filePath("rg-export-XXXXXX"));
    ASSERT_TRUE(backup.isValid());
    const bool existed = QFile::exists(path);
    if (existed) ASSERT_TRUE(QFile::rename(path, backup.filePath("original.png")));
    auto restore = qScopeGuard([&] {
        QFile::remove(path);
        if (existed) EXPECT_TRUE(QFile::rename(backup.filePath("original.png"), path));
    });
    ASSERT_TRUE(window->executeCommandHandled("UG_VIEW_HIGH_QUALITY_IMAGE"));
    QImage stamped(path);
    ASSERT_EQ(stamped.size(), clean.size());
    EXPECT_TRUE(stamped.text("Copyright").contains("汝工"));
    EXPECT_TRUE(stamped.text("Copyright").contains("RuGong Studio"));
    EXPECT_TRUE(stamped.text("Description").contains(brand::buildId()));
    EXPECT_TRUE(clean.text("Copyright").isEmpty());
    const int w = clean.width(), h = clean.height();
    const QRect plaque(w - 420, h - 70, 395, 44);
    EXPECT_NE(clean.copy(plaque).convertToFormat(QImage::Format_RGB32), stamped.copy(plaque).convertToFormat(QImage::Format_RGB32));
    EXPECT_EQ(clean.copy(0, 0, w, h - 90).convertToFormat(QImage::Format_RGB32),
              stamped.copy(0, 0, w, h - 90).convertToFormat(QImage::Format_RGB32));
}

bool isBlue(const QColor& color) {
    if (color.blue() > color.red() + 10 && color.blue() > color.green() + 10) return true;
    if (color.alpha() < 24) return false;
    const QColor hsv = color.toHsv();
    const double hue = hsv.hsvHueF() * 360.0;
    return hsv.hsvSaturationF() >= 0.12 && hue >= 180.0 && hue <= 260.0;
}

TEST(BRAND_Palette, ZeroBlueTokens) {
    for (auto mode : {ThemeMode::HorizonLight, ThemeMode::HorizonDark}) {
        const auto p = ds::palette(mode);
        for (const QColor* color : {
                 &p.window, &p.chrome, &p.ribbon, &p.ribbonTabBar, &p.panel, &p.card, &p.input, &p.inputDisabled,
                 &p.borderSubtle, &p.borderStrong, &p.divider, &p.textPrimary, &p.textSecondary, &p.textTertiary,
                 &p.textDisabled, &p.textOnAccent, &p.accent, &p.accentHover, &p.accentPressed, &p.accentSubtle,
                 &p.accentText, &p.focusRing, &p.hover, &p.pressed, &p.checked, &p.slot1, &p.slot1Bg, &p.slot2,
                 &p.slot2Bg, &p.preselect, &p.success, &p.successBg, &p.warning, &p.warningBg, &p.error, &p.errorBg,
                 &p.info, &p.infoBg, &p.hudBg, &p.hudBorder, &p.hudText, &p.hudTextDim, &p.hudShadow, &p.keycapBg,
                 &p.keycapBorder, &p.keycapText, &p.viewportTop, &p.viewportBottom, &p.deskTop, &p.deskBottom,
                 &p.axisX, &p.axisY, &p.axisZ}) {
            EXPECT_FALSE(isBlue(*color)) << color->name().toStdString() << (p.dark ? " dark" : " light");
        }
    }
}

TEST(BRAND_Icons, ZeroBluePixels) {
    for (bool dark : {false, true}) {
        for (int i = int(CadIconId::AppLogo); i <= int(CadIconId::UiCopy); ++i) {
            const QImage img = VectorIcons::pixmap(static_cast<CadIconId>(i), 32, 1.0, dark).toImage();
            ASSERT_FALSE(img.isNull()) << "icon " << i;
            int blue = 0;
            for (int y = 0; y < img.height(); ++y) {
                for (int x = 0; x < img.width(); ++x) {
                    if (isBlue(img.pixelColor(x, y))) ++blue;
                }
            }
            EXPECT_EQ(blue, 0) << "icon " << i << (dark ? " dark" : " light");
        }
    }
}

TEST(BRAND_Viewport, WatermarkNeverBlocksInput) {
    Viewport3D view;
    view.setHudToolbarVisible(false);
    view.show();
    for (const QSize size : {QSize(460, 310), QSize(800, 500)}) {
        view.resize(size);
        QApplication::processEvents();
        const QPoint target(view.width() - 65, view.height() - 17);
        EXPECT_EQ(view.childAt(target), nullptr);
        view.setCurrentSelection({TopoRef{}});
        ASSERT_FALSE(view.currentSelection().empty());
        QTest::mousePress(&view, Qt::LeftButton, Qt::NoModifier, target);
        QTest::mouseRelease(&view, Qt::LeftButton, Qt::NoModifier, target);
        EXPECT_TRUE(view.currentSelection().empty());
    }
}
}
