#include "ugnx/ui/main_window.h"

#include "ugnx/kernel/creo_bridge.h"
#include "ugnx/ui/ui_design_tokens.h"

#include <QCheckBox>
#include <QComboBox>
#include <QCoreApplication>
#include <QDesktopServices>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QFileInfo>
#include <QFormLayout>
#include <QFutureWatcher>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLineEdit>
#include <QListWidget>
#include <QPushButton>
#include <QSpinBox>
#include <QTimer>
#include <QUrl>
#include <QVBoxLayout>
#include <QtConcurrent/QtConcurrentRun>

#include <algorithm>
#include <unordered_map>

namespace ugnx::ui {
namespace {

void styleDialog(QDialog& dialog, const ds::UiPalette& p) {
    // Qt inverts the pixels beneath the caret, including antialiased text.
    // Keep blue between red and green in both the input and its inverse.
    const auto input = p.dark ? ds::mix(p.input, p.successBg, 0.1) : p.input;
    const auto inputText = ds::mix(p.textPrimary, p.success, 0.1);
    const auto placeholder = ds::mix(p.textTertiary, p.success, 0.1);
    dialog.setStyleSheet(QStringLiteral(
        "QDialog {background:%1; color:%2;}"
        "QLabel[secondary=true] {color:%3;}"
        "QLineEdit:enabled {background:%4; color:%8; placeholder-text-color:%9;}"
        "QSpinBox {background:%4; color:%8; border:1px solid %5; border-radius:3px; padding:4px;}"
        "QSpinBox:focus {border-color:%6;}"
        "QGroupBox {border:1px solid %5; border-radius:5px; margin-top:8px; padding-top:8px;}"
        "QGroupBox::title {subcontrol-origin:margin; left:10px; padding:0 4px; color:%3;}"
        "QListWidget::item:selected {background:%7; color:%2;}")
        .arg(p.window.name(), p.textPrimary.name(), p.textSecondary.name(), input.name(),
             p.borderStrong.name(), p.focusRing.name(), p.checked.name(), inputText.name(), placeholder.name()));
}

QDialogButtonBox* dialogButtons(QDialog& dialog, const QString& label) {
    auto* buttons = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dialog);
    auto* accept = buttons->button(QDialogButtonBox::Ok);
    accept->setText(label);
    accept->setProperty("primary", true);
    accept->setDefault(true);
    buttons->button(QDialogButtonBox::Cancel)->setText(QStringLiteral("取消"));
    QObject::connect(buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
    return buttons;
}

bool passiveFilterOverridden() {
    const auto value = qEnvironmentVariable("RUIGOU_CREO_SKIP_ECAD_PASSIVES").trimmed();
    return value == "0" || value == "1";
}

QString bridgeScriptDirectory() {
    const QDir app(QCoreApplication::applicationDirPath());
    for (const auto* relative : {"../Resources/tools/creo-bridge", "tools/creo-bridge", "../tools/creo-bridge"}) {
        const QDir folder(app.filePath(relative));
        if (QFileInfo(folder.filePath("ruigou_creo_bridge.py")).isFile()) return folder.canonicalPath();
    }
    return {};
}

struct LocalEngineProbe {
    bool ready = false;
    std::string version;
    std::string executable;
};

QLabel* engineBanner(QLineEdit* path, const ds::UiPalette& p, QWidget* parent) {
    auto* banner = new QLabel(parent);
    banner->setAccessibleName(QStringLiteral("本机引擎状态"));
    banner->setTextFormat(Qt::PlainText);
    banner->setTextInteractionFlags(Qt::TextSelectableByMouse);
    banner->setWordWrap(true);
    const auto show = [banner, p](ds::Tone tone, const QString& message) {
        banner->setStyleSheet(QStringLiteral("color:%1; background:%2; padding:8px; border-radius:4px;")
            .arg(p.tone(tone).name(), p.toneBg(tone).name()));
        banner->setText(message);
    };
    auto* delay = new QTimer(banner);
    delay->setSingleShot(true);
    QObject::connect(delay, &QTimer::timeout, banner, [=] {
        const auto requested = path->text().trimmed();
        auto* watcher = new QFutureWatcher<LocalEngineProbe>(banner);
        QObject::connect(watcher, &QFutureWatcherBase::finished, banner, [=] {
            watcher->deleteLater();
            if (requested != path->text().trimmed()) return;
            const auto probe = watcher->result();
            if (probe.ready) {
                show(ds::Tone::Success, QStringLiteral("✓ 本机离线直读引擎已就绪：%1 (%2) · 可直接打开 Creo 文件夹")
                    .arg(QString::fromStdString(probe.version), QString::fromStdString(probe.executable)));
            } else {
                show(ds::Tone::Warning, QStringLiteral("未检测到可用的本机引擎。macOS 安装命令\nbrew install cadmpeg/tap/cadmpeg"));
            }
        });
        watcher->setFuture(QtConcurrent::run([requested] {
            LocalEngineProbe result;
            result.ready = probeLocalCadmpeg(&result.version, &result.executable, requested.toStdString());
            return result;
        }));
    });
    const auto checking = [=](int ms) {
        show(ds::Tone::Info, QStringLiteral("正在检测本机离线直读引擎…"));
        delay->start(ms);
    };
    QObject::connect(path, &QLineEdit::textChanged, banner, [checking] { checking(400); });
    checking(0);
    return banner;
}

} // namespace

bool MainWindow::chooseCreoRoot(CreoFolderScanResult& scan) {
    if (suppressPromptsForTests_ || !scan.pinnedLogicalName.empty()) return true;

    const bool anyNonEmptyAssy = std::any_of(scan.latestModels.begin(), scan.latestModels.end(), [](const auto& model) {
        return model.kind == CreoFileKind::Assembly && model.transitiveRefCount > 0;
    });
    std::unordered_map<std::string, const CreoModelEntry*> byName;
    int validIndependent = 0;
    bool hasMajorModules = false;
    for (const auto& model : scan.latestModels) {
        if (model.kind != CreoFileKind::Assembly || (anyNonEmptyAssy && !model.transitiveRefCount)) continue;
        if (model.inDegree == 0) {
            ++validIndependent;
        } else {
            if (model.isSkeletonModel || model.transitiveRefCount < 5 || isCreoEcadPassiveStem(model.displayStem))
                continue;
            if (scan.latestModels.size() >= 80 && model.transitiveRefCount >= 8) hasMajorModules = true;
        }
        byName.emplace(model.logicalName, &model);
    }
    if (validIndependent < 2 && !hasMajorModules) return true;

    QDialog dialog(this);
    dialog.setWindowTitle(QStringLiteral("选择 Creo 总成或子模块"));
    styleDialog(dialog, ds::palette(themeMode_));
    auto* layout = new QVBoxLayout(&dialog);
    layout->addWidget(new QLabel(QStringLiteral("检测到 %1 个独立总成，请选择要打开的模型。").arg(validIndependent), &dialog));
    auto* search = new QLineEdit(&dialog);
    search->setPlaceholderText(QStringLiteral("搜索总成或子模块名称（如 total / robot / dp / lz / xsp）…"));
    layout->addWidget(search);
    auto* list = new QListWidget(&dialog);
    list->setUniformItemSizes(true);
    int moduleCount = 0;
    // rankRoots already puts independent roots first, then modules by decreasing reach.
    for (const auto& logicalName : scan.rankedRootLogicalNames) {
        const auto found = byName.find(logicalName);
        if (found == byName.end()) continue;
        const auto& model = *found->second;
        if (model.inDegree > 0 && ++moduleCount > 80) continue;
        const auto version = model.latestVersion ? QStringLiteral("v%1").arg(model.latestVersion) : QStringLiteral("无版本号");
        const auto label = list->count() == 0 ? QStringLiteral("[推荐顶层总成] ")
            : model.inDegree == 0 ? QStringLiteral("[独立总成] ") : QStringLiteral("[子总成模块] ");
        const auto name = QString::fromStdString(logicalName);
        auto* item = new QListWidgetItem(label + name
            + QStringLiteral("  (%1 · 关联 %2 个组件)").arg(version).arg(model.transitiveRefCount), list);
        item->setToolTip(QString::fromStdString(model.relativePath));
        item->setData(Qt::UserRole, name);
    }
    list->setCurrentRow(0);
    layout->addWidget(list);
    auto* skip = new QCheckBox(QStringLiteral("自动跳过骨架模型与 PCBA 微小贴片阻容元件（R/C/L/D 0201~1210、LED0603 等，大幅加快打开速度）"), &dialog);
    skip->setChecked(scan.skipEcadPassives);
    skip->setToolTip(QStringLiteral("本机直读始终跳过子级骨架模型。取消勾选可保留微小贴片元件。"));
    skip->setEnabled(!passiveFilterOverridden() &&
        loadCreoBridgeConfigFromSettings().mode != CreoTranslateMode::RemoteBridgeOnly);
    layout->addWidget(skip);
    auto* buttons = dialogButtons(dialog, QStringLiteral("打开"));
    layout->addWidget(buttons);
    connect(search, &QLineEdit::textChanged, &dialog, [list, buttons](const QString& text) {
        const auto query = text.trimmed();
        int firstVisible = -1;
        for (int i = 0; i < list->count(); ++i) {
            auto* item = list->item(i);
            const bool visible = item->data(Qt::UserRole).toString().contains(query, Qt::CaseInsensitive);
            item->setHidden(!visible);
            if (visible && firstVisible == -1) firstVisible = i;
        }
        if (!list->currentItem() || list->currentItem()->isHidden()) list->setCurrentRow(firstVisible);
        buttons->button(QDialogButtonBox::Ok)->setEnabled(firstVisible >= 0);
    });
    connect(buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
    connect(list, &QListWidget::itemDoubleClicked, &dialog, &QDialog::accept);
    dialog.resize(740, 480);
    if (dialog.exec() != QDialog::Accepted || !list->currentItem() || list->currentItem()->isHidden()) return false;
    scan.pinnedLogicalName = list->currentItem()->data(Qt::UserRole).toString().toStdString();
    if (skip->isEnabled()) {
        scan.skipEcadPassives = skip->isChecked();
        auto stored = loadStoredCreoBridgeConfig();
        stored.skipEcadPassives = scan.skipEcadPassives;
        saveCreoBridgeConfigToSettings(stored);
    }
    return true;
}

void MainWindow::openCreoBridgeSettingsDialog() {
    QDialog dialog(this);
    dialog.setWindowTitle(QStringLiteral("Creo 本地直读与桥接设置"));
    const auto p = ds::palette(themeMode_);
    styleDialog(dialog, p);
    auto* layout = new QVBoxLayout(&dialog);
    layout->setSpacing(12);
    const auto stored = loadStoredCreoBridgeConfig();
    const auto effective = loadCreoBridgeConfigFromSettings();
    const auto envMode = qEnvironmentVariable("RUIGOU_CREO_MODE").trimmed().toLower();
    const bool modeOverride = envMode == "local" || envMode == "local_only" || envMode == "remote";
    const bool exeOverride = !qEnvironmentVariable("RUIGOU_CADMPEG_EXE").trimmed().isEmpty();
    const bool urlOverride = !qEnvironmentVariable("RUIGOU_CREO_BRIDGE_URL").trimmed().isEmpty();
    const bool tokenOverride = !qEnvironmentVariableIsEmpty("RUIGOU_CREO_BRIDGE_TOKEN");
    const bool skipOverride = passiveFilterOverridden();
    using Mode = CreoTranslateMode;
    auto* local = new QFormLayout;
    local->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    auto* mode = new QComboBox(&dialog);
    mode->addItem(QStringLiteral("本机离线直读（默认推荐，无需 Windows 桥接）"), static_cast<int>(Mode::LocalPreferred));
    mode->addItem(QStringLiteral("仅本机离线直读"), static_cast<int>(Mode::LocalOnly));
    mode->addItem(QStringLiteral("远程 Windows Creo 原厂无头桥接"), static_cast<int>(Mode::RemoteBridgeOnly));
    mode->setCurrentIndex(mode->findData(static_cast<int>(effective.mode)));
    mode->setEnabled(!modeOverride);
    local->addRow(QStringLiteral("解析模式"), mode);
    const auto selectedMode = [mode] { return static_cast<Mode>(mode->currentData().toInt()); };
    auto* localPath = new QLineEdit(QString::fromStdString(effective.localCadmpegPath), &dialog);
    localPath->setPlaceholderText(QStringLiteral("自动探测 (/opt/homebrew/bin/cadmpeg)"));
    localPath->setReadOnly(exeOverride);
    local->addRow(QStringLiteral("cadmpeg 路径"), localPath);
    auto* skip = new QCheckBox(QStringLiteral("跳过 PCBA 微小贴片阻容元件"), &dialog);
    skip->setChecked(effective.skipEcadPassives);
    local->addRow(skip);
    layout->addLayout(local);
    layout->addWidget(engineBanner(localPath, p, &dialog));
    QStringList overrides;
    if (modeOverride) overrides << "RUIGOU_CREO_MODE";
    if (exeOverride) overrides << "RUIGOU_CADMPEG_EXE";
    if (urlOverride) overrides << "RUIGOU_CREO_BRIDGE_URL";
    if (tokenOverride) overrides << "RUIGOU_CREO_BRIDGE_TOKEN";
    if (skipOverride) overrides << "RUIGOU_CREO_SKIP_ECAD_PASSIVES";
    if (!overrides.isEmpty()) {
        auto* note = new QLabel(QStringLiteral("只读配置来自 %1").arg(overrides.join(" · ")), &dialog);
        note->setProperty("secondary", true);
        note->setWordWrap(true);
        layout->addWidget(note);
    }

    auto* hint = new QLabel(&dialog);
    hint->setWordWrap(true);
    hint->setProperty("secondary", true);
    layout->addWidget(hint);
    auto* remote = new QGroupBox(QStringLiteral("Windows Creo 远程服务（可选）"), &dialog);
    auto* remoteLayout = new QVBoxLayout(remote);
    layout->addWidget(remote);
    const auto updateMode = [=] {
        const bool useRemote = selectedMode() == Mode::RemoteBridgeOnly;
        remote->setEnabled(useRemote);
        skip->setEnabled(!useRemote && !skipOverride);
        hint->setText(useRemote
            ? QStringLiteral("远程模式会将工程内所有最新版本的零件和总成发送到下方服务。请使用可信主机。")
            : QStringLiteral("本机离线处理零件、装配和 Creo View 文件，解析失败时也不会自动上传。"));
    };
    connect(mode, &QComboBox::currentIndexChanged, &dialog, updateMode);
    updateMode();
    auto* form = new QFormLayout;
    form->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    auto* endpoint = new QLineEdit(QString::fromStdString(effective.endpointUrl), remote);
    endpoint->setReadOnly(urlOverride);
    form->addRow(QStringLiteral("服务地址 (URL)"), endpoint);
    auto* token = new QLineEdit(remote);
    token->setEchoMode(QLineEdit::Password);
    token->setReadOnly(tokenOverride);
    if (!tokenOverride) token->setText(QString::fromStdString(stored.authToken));
    token->setPlaceholderText(tokenOverride ? QStringLiteral("由环境变量提供") : QStringLiteral("可选，与服务端令牌一致"));
    form->addRow(QStringLiteral("认证令牌 (Token)"), token);
    remoteLayout->addLayout(form);

    auto* connection = new QHBoxLayout;
    auto* test = new QPushButton(QStringLiteral("测试连接"), remote);
    test->setAutoDefault(false);
    connection->addWidget(test);
    auto* status = new QLabel(remote);
    status->setTextFormat(Qt::PlainText);
    status->setWordWrap(true);
    status->setTextInteractionFlags(Qt::TextSelectableByMouse);
    connect(endpoint, &QLineEdit::textEdited, status, &QLabel::clear);
    connect(token, &QLineEdit::textEdited, status, &QLabel::clear);
    connect(mode, &QComboBox::currentIndexChanged, status, &QLabel::clear);
    connection->addWidget(status, 1);
    remoteLayout->addLayout(connection);
    const auto showStatus = [status](const QString& text, const QColor& color) {
        status->setStyleSheet(QStringLiteral("color:%1;").arg(color.name()));
        status->setText(text);
    };

    auto* cacheRow = new QHBoxLayout;
    auto* timeout = new QSpinBox(&dialog);
    timeout->setRange(1, 86400);
    timeout->setValue(stored.timeoutSec);
    timeout->setSuffix(QStringLiteral(" 秒"));
    cacheRow->addWidget(new QLabel(QStringLiteral("超时"), &dialog));
    cacheRow->addWidget(timeout);
    cacheRow->addSpacing(12);
    auto* cache = new QCheckBox(QStringLiteral("启用本地模型缓存"), &dialog);
    cache->setChecked(stored.useLocalCache);
    cacheRow->addWidget(cache);
    auto* stats = new QLabel(&dialog);
    stats->setProperty("secondary", true);
    cacheRow->addWidget(stats, 1);
    auto* clear = new QPushButton(QStringLiteral("清空本地缓存"), &dialog);
    clear->setAutoDefault(false);
    cacheRow->addWidget(clear);
    layout->addLayout(cacheRow);
    const auto updateCache = [&] {
        const auto [count, bytes] = inspectCreoStepCache(stored.cacheDirectory);
        stats->setText(QStringLiteral("%1 个项目 · %2 MB").arg(count).arg(bytes / 1048576.0, 0, 'f', 2));
        clear->setEnabled(count > 0 || bytes > 0);
    };
    updateCache();
    connect(clear, &QPushButton::clicked, &dialog, [&] {
        clearCreoStepCache(stored.cacheDirectory);
        updateCache();
    });

    const auto folder = bridgeScriptDirectory();
    auto* scripts = new QHBoxLayout;
    auto* path = new QLineEdit(QDir::toNativeSeparators(folder), remote);
    path->setReadOnly(true);
    path->setToolTip(path->text());
    path->setPlaceholderText(QStringLiteral("未找到 tools/creo-bridge，请检查安装目录。"));
    scripts->addWidget(path, 1);
    auto* open = new QPushButton(QStringLiteral("打开服务端脚本目录"), remote);
    open->setAutoDefault(false);
    open->setEnabled(!folder.isEmpty());
    scripts->addWidget(open);
    remoteLayout->addLayout(scripts);
    connect(open, &QPushButton::clicked, &dialog, [&] {
        if (!QDesktopServices::openUrl(QUrl::fromLocalFile(folder)))
            showStatus(QStringLiteral("无法打开服务端脚本目录。"), p.error);
    });

    auto* buttons = dialogButtons(dialog, QStringLiteral("保存"));
    layout->addWidget(buttons);
    const auto readConfig = [&](bool forTest) {
        // Environment overrides are process-local, including the engine path.
        auto cfg = forTest ? effective : stored;
        if (!modeOverride) cfg.mode = selectedMode();
        if (!exeOverride) cfg.localCadmpegPath = localPath->text().trimmed().toStdString();
        if (!urlOverride) cfg.endpointUrl = endpoint->text().trimmed().toStdString();
        if (!tokenOverride) cfg.authToken = token->text().toStdString();
        if (!skipOverride) cfg.skipEcadPassives = skip->isChecked();
        cfg.timeoutSec = timeout->value();
        cfg.useLocalCache = cache->isChecked();
        return cfg;
    };
    const auto validUrl = [&] {
        const QUrl url(endpoint->text().trimmed(), QUrl::StrictMode);
        if (url.isValid() && (url.scheme() == "http" || url.scheme() == "https") &&
            !url.host().isEmpty() && url.userInfo().isEmpty() && !url.hasQuery() && !url.hasFragment()) return true;
        showStatus(QStringLiteral("请填写完整的 HTTP 或 HTTPS 地址，例如 http://127.0.0.1:18765"), p.error);
        return false;
    };
    connect(test, &QPushButton::clicked, &dialog, [&] {
        if (!validUrl()) return;
        test->setEnabled(false);
        endpoint->setEnabled(false);
        token->setEnabled(false);
        showStatus(QStringLiteral("正在连接…"), p.textSecondary);
        auto* watcher = new QFutureWatcher<CreoBridgeHealth>(&dialog);
        connect(watcher, &QFutureWatcherBase::finished, &dialog, [=] {
            const auto health = watcher->result();
            watcher->deleteLater();
            test->setEnabled(true);
            endpoint->setEnabled(true);
            token->setEnabled(true);
            if (selectedMode() != Mode::RemoteBridgeOnly) return;
            if (!health.ok) {
                showStatus(QStringLiteral("连接失败 · ") + QString::fromStdString(health.message), p.error);
                return;
            }
            QString text = QStringLiteral("已连接 · %1").arg(QString::fromStdString(health.backend));
            text += health.creoDetected ? QStringLiteral("\n服务端已检测到 Creo ") + QString::fromStdString(health.creoExecutable)
                                        : QStringLiteral("\n服务端未检测到 Creo，请确认转换后端可用。");
            showStatus(text, health.creoDetected ? p.success : p.warning);
        });
        watcher->setFuture(QtConcurrent::run([cfg = readConfig(true)] { return checkCreoBridgeHealth(cfg); }));
    });
    connect(buttons, &QDialogButtonBox::accepted, &dialog, [&] {
        if (selectedMode() == Mode::RemoteBridgeOnly && !validUrl()) return;
        saveCreoBridgeConfigToSettings(readConfig(false));
        dialog.accept();
    });
    dialog.resize(610, dialog.sizeHint().height());
    dialog.exec();
}

} // namespace ugnx::ui
