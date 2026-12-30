#include "ugnx/ui/about_dialog.h"
#include "ugnx/ui/ui_design_tokens.h"
#include "ugnx/ui/vector_icons.h"
#include "ugnx/core/brand_identity.h"
#include <QClipboard>
#include <QDialogButtonBox>
#include <QFileDialog>
#include <QGuiApplication>
#include <QLabel>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QSaveFile>
#include <QSysInfo>
#include <QTimer>
#include <QVBoxLayout>
#include <Standard_Version.hxx>

namespace ugnx::ui {
void showTextReportDialog(QWidget* parent, const QString& title, const QString& text) {
    QDialog dlg(parent);
    dlg.setWindowTitle(title);
    dlg.resize(720, 510);
    QVBoxLayout layout(&dlg);
    QPlainTextEdit output(text);
    output.setReadOnly(true);
    layout.addWidget(&output);
    QDialogButtonBox buttons(QDialogButtonBox::Close);
    auto* save = buttons.addButton("导出文本…", QDialogButtonBox::ActionRole);
    QObject::connect(save, &QPushButton::clicked, &dlg, [&] {
        const auto path = QFileDialog::getSaveFileName(&dlg, "导出报告", title + ".txt", "文本 (*.txt)");
        if (path.isEmpty()) return;
        QSaveFile file(path);
        const auto bytes = text.toUtf8();
        if (!file.open(QIODevice::WriteOnly) || file.write(bytes) != bytes.size() || !file.commit())
            QMessageBox::warning(&dlg, "导出失败", file.errorString());
    });
    QObject::connect(&buttons, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    layout.addWidget(&buttons);
    dlg.exec();
}

AboutDialog::AboutDialog(ThemeMode mode, QWidget* parent) : QDialog(parent) {
    const auto p = ds::palette(mode);
    const bool intact = brand::signatureIntact();
    const auto arch = QSysInfo::buildCpuArchitecture();
#if defined(Q_OS_MACOS)
    const QString platform = QStringLiteral("macOS ") + arch;
#elif defined(Q_OS_WIN)
    const QString platform = QStringLiteral("Windows ") + arch;
#else
    const QString platform = QSysInfo::kernelType() + QLatin1Char(' ') + arch;
#endif
    setObjectName("RgAboutDialog");
    setFixedSize(600, 560);
    setWindowTitle(QStringLiteral("关于 睿构三维 CAD"));
    setWindowIcon(VectorIcons::icon(CadIconId::AppLogo, p.dark));
    setModal(true);
    setStyleSheet(QStringLiteral("QDialog#RgAboutDialog {background:%1;color:%2;} "
        "QLabel {background:transparent;color:%2;}").arg(p.window.name(), p.textPrimary.name()));

    auto* layout = new QVBoxLayout(this);
    layout->setContentsMargins(0, 0, 0, 0);
    layout->setSpacing(0);
    auto* header = new QFrame(this);
    header->setObjectName("RgAboutHeader");
    header->setFixedHeight(132);
    header->setStyleSheet(QStringLiteral("#RgAboutHeader {background:qlineargradient("
        "x1:0,y1:0,x2:1,y2:1,stop:0 %1,stop:1 %2);}").arg(p.chrome.name(), p.accentSubtle.name()));
    auto* top = new QHBoxLayout(header);
    top->setContentsMargins(32, 16, 24, 16);
    top->setSpacing(20);
    auto* emblem = new QLabel(header);
    emblem->setPixmap(VectorIcons::pixmap(CadIconId::AppLogo, 72, devicePixelRatioF(), p.dark));
    top->addWidget(emblem);
    auto* titles = new QVBoxLayout;
    titles->setAlignment(Qt::AlignVCenter);
    auto label = [](const QString& text, qreal size, QFont::Weight weight = QFont::Normal) {
        auto* item = new QLabel(text);
        item->setFont(ds::uiFont(size, weight));
        return item;
    };
    auto* productTitle = label(brand::kProductZh, 18, QFont::Bold);
    productTitle->setStyleSheet("font-size:18pt;font-weight:700;");
    titles->addWidget(productTitle);
    titles->addWidget(label(QStringLiteral("RuiGou CAD · 版本 %1 (%2)").arg(brand::version(), arch), 9.5));
    auto* slogan = label(QStringLiteral("精于毫厘，成于匠心"), 9);
    slogan->setStyleSheet("color:" + p.accentText.name());
    titles->addWidget(slogan);
    top->addLayout(titles, 1);
    layout->addWidget(header);

    auto* body = new QVBoxLayout;
    body->setContentsMargins(24, 14, 24, 16);
    body->setSpacing(7);
    layout->addLayout(body, 1);
    body->addWidget(label("产品与架构", 10, QFont::DemiBold));
    auto* architecture = label("睿构三维 CAD · 本地离线参数化三维设计平台。"
        "参数化特征建模、同步直接编辑、曲面造型、钣金、装配与 GB/T 国标工程制图。\n"
        "几何内核 OpenCASCADE Technology " OCC_VERSION_COMPLETE "（LGPL-2.1）· 界面框架 Qt 6（LGPL-3.0）", 9);
    architecture->setWordWrap(true);
    body->addWidget(architecture);
    auto* box = new QFrame(this);
    box->setObjectName("RgLegalBox");
    box->setStyleSheet(QStringLiteral("#RgLegalBox {background:%1;border:1px solid %2;"
        "border-left:4px solid %3;border-radius:8px;}").arg(p.accentSubtle.name(), p.borderStrong.name(), p.focusRing.name()));
    auto* inset = new QVBoxLayout(box);
    inset->setContentsMargins(14, 9, 12, 9);
    auto* legal = label(QStringLiteral(
        "<b style='font-size:10pt'>知识产权与著作权声明</b><br><b style='font-size:10pt;color:%1'>%3</b>"
        "<p>本软件（含源代码、目标代码、界面与交互设计、品牌名称、徽标与图标、文档及工程样板）的著作权及相关知识产权均归汝工数字工程工作室 (RuGong Studio)（著作权人：汝工）所有，受《中华人民共和国著作权法》《计算机软件保护条例》及相关国际条约保护。</p>"
        "<p>未经著作权人书面许可，任何单位或个人不得对本软件进行反编译、反汇编或逆向工程，不得删除、遮盖或篡改作者署名与版权标识，不得二次封装、出租、出售或以任何形式进行商业分发。</p>"
        "<span style='font-size:8pt;color:%2'>本软件包含的第三方开源组件（OpenCASCADE Technology、Qt 等）依其各自许可证授权；上述限制不影响相关开源许可证赋予您的法定权利。</span>"
        ).arg(p.accentText.name(), p.textSecondary.name(), QString::fromUtf8(brand::kOwnerLine)), 9);
    legal->setObjectName("RgLegalText");
    legal->setWordWrap(true);
    legal->setTextInteractionFlags(Qt::TextSelectableByMouse | Qt::TextSelectableByKeyboard);
    inset->addWidget(legal);
    body->addWidget(box);
    auto* build = new QHBoxLayout;
    auto* fingerprint = label(QStringLiteral("构建指纹  %1 · %2 · Qt %3 · OCCT " OCC_VERSION_COMPLETE)
        .arg(brand::buildId(), platform, qVersion()), 8);
    fingerprint->setTextInteractionFlags(Qt::TextSelectableByMouse);
    build->addWidget(fingerprint, 1);
    auto* badge = label(intact ? "署名完整 ✓" : "⚠ 署名异常", 8, QFont::DemiBold);
    badge->setStyleSheet(QStringLiteral("background:%1;color:%2;border-radius:8px;padding:2px 8px;")
        .arg((intact ? p.successBg : p.errorBg).name(), (intact ? p.success : p.error).name()));
    build->addWidget(badge);
    body->addLayout(build);
    body->addStretch();
    auto* rule = new QFrame(this);
    rule->setFixedHeight(1);
    rule->setStyleSheet(QStringLiteral("background:%1;border:none;").arg(p.borderSubtle.name()));
    body->addWidget(rule);
    auto* footer = new QHBoxLayout;
    auto* copyLbl = label("© 2026 RuGong Studio · 保留所有权利。", 8);
    copyLbl->setMinimumWidth(copyLbl->fontMetrics().horizontalAdvance(copyLbl->text()) + 4);
    footer->addWidget(copyLbl, 1);
    auto* third = new QPushButton("第三方组件…");
    third->setObjectName("RgThirdParty");
    connect(third, &QPushButton::clicked, this, [this] {
        showTextReportDialog(this, "第三方组件与开源许可",
            "OpenCASCADE Technology " OCC_VERSION_COMPLETE " — LGPL-2.1 with OCCT exception\nQt 6 — LGPL-3.0\n"
            "nlohmann/json — MIT\nFreeType、TBB 等依赖按各自许可证授权。\n"
            "发行目录的 THIRD-PARTY-NOTICES.txt 收录许可证全文。\nGoogleTest 仅用于开发测试，不随产品分发。");
    });
    auto* copy = new QPushButton("复制版本信息");
    copy->setObjectName("RgCopyVersion");
    connect(copy, &QPushButton::clicked, this, [copy, intact, platform] {
        QGuiApplication::clipboard()->setText(QStringLiteral("睿构三维 CAD (RuiGou CAD) %1\n构建指纹：%2\n"
            "%3\n%4\n平台：%5 · Qt %6 · OpenCASCADE " OCC_VERSION_COMPLETE "\n署名完整性：%7")
            .arg(brand::version(), brand::buildId(), QString::fromUtf8(brand::kOwnerLine),
                 QString::fromUtf8(brand::kCopyrightLine), platform, qVersion(), intact ? "通过" : "失败"));
        copy->setText("已复制 ✓");
        QTimer::singleShot(1500, copy, [copy] { copy->setText("复制版本信息"); });
    });
    auto* ok = new QPushButton("确定");
    ok->setDefault(true);
    ok->setProperty("primary", true);
    connect(ok, &QPushButton::clicked, this, &QDialog::accept);
    for (auto* button : {third, copy, ok}) footer->addWidget(button);
    body->addLayout(footer);
}
}
