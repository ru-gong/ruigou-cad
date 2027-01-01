#include "ugnx/ui/command_finder.h"
#include "ugnx/ui/main_window.h"
#include "ugnx/ui/ui_design_tokens.h"

#include <QAction>
#include <QApplication>
#include <QGraphicsOpacityEffect>
#include <QHash>
#include <QLabel>
#include <QPainter>
#include <QPropertyAnimation>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QScrollBar>
#include <QSet>
#include <QSettings>
#include <QTextLayout>
#include <QToolTip>
#include <QWheelEvent>
#include <algorithm>
#include <string_view>

namespace ugnx::ui {
namespace {

// All characters in titleZh, ribbonTabZh, ribbonGroupZh and searchKeywords.
// Grouping by initial keeps the mapping reviewable. Use CAD readings for polyphones.
const QHash<char16_t, char> kPinyinInitial = [] {
    const struct { char initial; std::u16string_view chars; } groups[] = {
        {'a', u"凹案"},
        {'b', u"保半壁布并报拔捕摆斑本板柄标棒步比爆编背薄表边部钣闭"},
        {'c', u"传充冲出参垂存察寸尺层差成承抽拆撤操材查槽次沉测称程窗粗糙缠草藏裁触除齿重长"},
        {'d', u"倒刀到动单垫多大对导带度当打断档段淡点电端等达道钉"},
        {'e', u"二"},
        {'f', u"俯分反复放方法符缝辐返附"},
        {'g', u"个光公共关割固国工干惯拐改构格沟管观规轨过高"},
        {'h', u"何化厚号合后和回宏弧恢户换环混焊簧绘航"},
        {'j', u"交件具减几剪加卷基夹将局居建径截技据捷接景境机极检洁渐激界矩积筋简紧级节角解计距辑金键镜间阶静"},
        {'k', u"刻卡口可坑块壳孔库廓开快扣控框空考"},
        {'l', u"令例六列历另录律拉掠料栏率理离类联螺裂览轮连量链零"},
        {'m', u"命密明模母蒙门面马"},
        {'n', u"内啮"},
        {'p', u"偏剖屏平批派片皮碰配"},
        {'q', u"全切前区去取器圈强曲桥欠求浅清球签驱齐"},
        {'r', u"任入日染绕肉汝"},
        {'s', u"三上丝伸删势双史塑实射属式所手扫撕数术束树栓梳死水涉深示缩色视设适速释首鼠"},
        {'t', u"体凸台同图填头态投替条椭添特突脱贴退透通题弹调"},
        {'w', u"为位务外完弯挖文物纹维网"},
        {'x', u"下信修像先向型小序形心性息斜新旋显析消渲相箱系线细续行象选销隙项"},
        {'y', u"一与于业云仰优印压右因圆域延引应影有样沿用由移约腰艺要运隐页预验"},
        {'z', u"中主作做准制周坐子字展左征志总折择指捉撞整最柱正注炸状直着粘纸组置自装诊质转轴逐造钻锥阵"}
    };
    QHash<char16_t, char> table;
    for (const auto& group : groups)
        for (char16_t c : group.chars) table.insert(c, group.initial);
    return table;
}();

QString normalized(QString text) {
    text.removeIf([](QChar c) { return c.isSpace(); });
    return text.toLower();
}

QStringList recentCommands() {
    return QSettings(QSettings::defaultFormat(), QSettings::UserScope, QStringLiteral("UGNXStudio"), QStringLiteral("Studio4"))
        .value(QStringLiteral("finder/recent")).toStringList();
}

bool available(const CommandDef& cmd, AppWorkbench wb) {
    if (cmd.workbenches.empty()) return wb != AppWorkbench::Gateway && wb != AppWorkbench::Drafting;
    return std::find(cmd.workbenches.begin(), cmd.workbenches.end(), wb) != cmd.workbenches.end();
}

AppWorkbench firstWorkbench(const CommandDef& cmd) {
    const auto it = std::find_if(cmd.workbenches.begin(), cmd.workbenches.end(),
                                 [](AppWorkbench w) { return w != AppWorkbench::Gateway; });
    if (it != cmd.workbenches.end()) return *it;
    return cmd.workbenches.empty() ? AppWorkbench::Modeling : AppWorkbench::Gateway;
}

QString workbenchName(AppWorkbench wb, UiLanguage lang) {
    static const QStringList zh{QStringLiteral("开始"), QStringLiteral("建模"), QStringLiteral("草图任务"),
        QStringLiteral("曲面造型"), QStringLiteral("钣金"), QStringLiteral("装配"), QStringLiteral("PMI与分析"),
        QStringLiteral("工程制图")};
    static const QStringList en{"Gateway", "Modeling", "Sketch", "Shape Studio", "Sheet Metal", "Assemblies",
                                "PMI & Analysis", "Drafting"};
    return (lang == UiLanguage::ZhCN ? zh : en).value(int(wb));
}

QString pathInWorkbench(const CommandDef& cmd, UiLanguage lang, AppWorkbench wb) {
    if (cmd.tab(lang).isEmpty()) return lang == UiLanguage::ZhCN ? QStringLiteral("菜单命令") : QStringLiteral("Menu command");
    return QStringLiteral("%1 › %2 › %3").arg(workbenchName(wb, lang), cmd.tab(lang), cmd.group(lang));
}

struct SearchEntry {
    const CommandDef* cmd;
    QString zh, initials, en, id, shortcut, acronym, description, groups;
    QStringList words, keywords;
    QList<int> originalOffsets;
};

const std::vector<SearchEntry>& searchIndex() {
    static const auto index = [] {
        std::vector<SearchEntry> entries;
        const QRegularExpression wordSeparators(QStringLiteral("[^a-z0-9]+"));
        for (const auto& cmd : CommandRegistry::allCommands()) {
            SearchEntry e{};
            e.cmd = &cmd;
            for (int i = 0; i < cmd.titleZh.size(); ++i) {
                if (!cmd.titleZh[i].isSpace()) e.originalOffsets.append(i);
            }
            e.zh = normalized(cmd.titleZh);
            e.initials = CommandSearchEngine::pinyinInitials(e.zh);
            e.en = normalized(cmd.titleEn);
            e.words = cmd.titleEn.toLower().split(wordSeparators, Qt::SkipEmptyParts);
            for (const auto& word : e.words) e.acronym += word.front();
            e.id = normalized(cmd.id);
            e.shortcut = normalized(cmd.shortcut);
            e.description = normalized(cmd.tooltipZh);
            e.groups = normalized(cmd.ribbonGroupZh + QLatin1Char('|') + cmd.ribbonGroupEn);
            for (const auto& keyword : cmd.searchKeywords) e.keywords.append(normalized(keyword));
            entries.push_back(std::move(e));
        }
        return entries;
    }();
    return index;
}

CommandMatch rank(const SearchEntry& e, const QString& q, bool letters, bool single, bool searchDetails) {
    CommandMatch m;
    m.cmd = e.cmd;
    auto offer = [&](int score, const QString& reason) {
        if (score > m.score) { m.score = score; m.matchedOn = reason; }
    };
    const int zhPos = int(e.zh.indexOf(q));
    const int pyPos = letters ? int(e.initials.indexOf(q)) : -1;
    if (q == e.shortcut) offer(single ? 900 : 1000, QStringLiteral("快捷键"));
    if (pyPos >= 0 && (!single || pyPos == 0))
        offer(single ? 300 : pyPos == 0 ? 650 : 420, QStringLiteral("拼音"));
    if (e.id == q) offer(1000, QStringLiteral("ID"));
    else if ((q.size() >= 3 || q.contains(u'_')) && e.id.contains(q)) offer(300, QStringLiteral("ID"));
    if (!single) {
        if (zhPos >= 0) {
            const int shortTitleBonus = (10 - std::min(10, int(e.zh.size()))) * 5;
            offer(e.zh == q ? 1000 : (zhPos == 0 ? 700 : 500) + shortTitleBonus, QStringLiteral("名称"));
        }
        if (e.en == q) offer(1000, QStringLiteral("英文"));
        else if (e.en.startsWith(q) || std::any_of(e.words.begin(), e.words.end(),
                [&](const QString& word) { return word.startsWith(q); })) offer(600, QStringLiteral("英文"));
        else if (e.en.contains(q)) offer(400, QStringLiteral("英文"));
        if (e.acronym == q) offer(450, QStringLiteral("英文缩写"));
        for (const auto& key : e.keywords) {
            if (key == q) offer(550, QStringLiteral("关键词"));
            else if (key.startsWith(q)) offer(380, QStringLiteral("关键词"));
            else if (key.contains(q)) offer(250, QStringLiteral("关键词"));
        }
        if (searchDetails && e.groups.contains(q)) offer(80, QStringLiteral("分组"));
        if (searchDetails && e.description.contains(q)) offer(80, QStringLiteral("说明"));
    }
    if (zhPos >= 0 && !single) {
        const int start = e.originalOffsets[zhPos];
        m.titleHighlights.append({start, e.originalOffsets[zhPos + q.size() - 1] - start + 1});
    } else if (pyPos >= 0 && (!single || pyPos == 0)) {
        for (int i = pyPos; i < pyPos + q.size(); ++i) m.titleHighlights.append({e.originalOffsets[i], 1});
    }
    return m;
}

constexpr int rowHeight = 44;
constexpr int headerHeight = 32;
constexpr int panelMargin = 2;
constexpr int maxVisibleRows = 10;

qreal keycapWidth(const QString& key) {
    return std::max<qreal>(ds::size::keycapH, QFontMetricsF(ds::uiFont(ds::type::caption, QFont::DemiBold))
                                                     .horizontalAdvance(key) + 10);
}

void fadeIn(QWidget* panel) {
    const auto* main = qobject_cast<const MainWindow*>(panel->window());
    if (QGuiApplication::platformName() == QStringLiteral("offscreen") || qEnvironmentVariableIntValue("UGNX_NO_ANIM")
        || (main && main->interactivePromptsSuppressed())) return;
    auto* effect = new QGraphicsOpacityEffect(panel);
    panel->setGraphicsEffect(effect);
    auto* fade = new QPropertyAnimation(effect, "opacity", effect);
    fade->setDuration(ds::motion::popupMs);
    fade->setStartValue(0.0);
    fade->setEndValue(1.0);
    QObject::connect(fade, &QPropertyAnimation::finished, effect, [panel, effect] {
        QTimer::singleShot(0, effect, [panel] { panel->setGraphicsEffect(nullptr); });
    });
    fade->start();
}

} // namespace

QString CommandSearchEngine::pinyinInitials(const QString& text) {
    QString initials;
    initials.reserve(text.size());
    for (QChar c : text) {
        if (c.unicode() >= 0x4e00 && c.unicode() <= 0x9fff)
            initials += QLatin1Char(kPinyinInitial.value(c.unicode(), '?'));
        else initials += c.toLower();
    }
    return initials;
}

std::vector<CommandMatch> CommandSearchEngine::query(const QString& text, AppWorkbench current, int limit) {
    std::vector<CommandMatch> matches;
    if (limit <= 0) return matches;
    const QString q = normalized(text);
    const QStringList recent = recentCommands();
    if (q.isEmpty()) {
        for (const auto& id : recent) {
            if (const auto* cmd = CommandRegistry::findById(id))
                matches.push_back({cmd, 200, QStringLiteral("最近使用"), {}, available(*cmd, current)});
            if (int(matches.size()) == std::min(8, limit)) break;
        }
        return matches;
    }
    const bool letters = std::all_of(q.begin(), q.end(), [](QChar c) { return c >= u'a' && c <= u'z'; });
    const bool single = q.size() == 1 && q.front().unicode() < 128;
    static const QRegularExpression han(QStringLiteral("\\p{Han}"));
    const bool searchDetails = q.size() >= 4 || q.contains(han);
    for (const auto& e : searchIndex()) {
        auto match = rank(e, q, letters, single, searchDetails);
        if (!match.score) continue;
        match.availableInWorkbench = available(*e.cmd, current);
        if (match.availableInWorkbench) match.score += 120;
        if (e.cmd->showInRibbon) match.score += 60;
        if (recent.contains(e.cmd->id)) match.score += 200;
        matches.push_back(std::move(match));
    }
    std::stable_sort(matches.begin(), matches.end(), [](const CommandMatch& a, const CommandMatch& b) {
        if (a.score != b.score) return a.score > b.score;
        return a.cmd->titleZh.size() < b.cmd->titleZh.size();
    });
    if (matches.size() > size_t(limit)) matches.resize(limit);
    return matches;
}

QString CommandSearchEngine::modulePath(const CommandDef& cmd, UiLanguage lang) {
    return pathInWorkbench(cmd, lang, firstWorkbench(cmd));
}

AppWorkbench CommandSearchEngine::preferredWorkbench(const CommandDef& cmd, AppWorkbench current) {
    return available(cmd, current) ? current : firstWorkbench(cmd);
}

CommandFinderPopup::CommandFinderPopup(QLineEdit* anchorEdit, QWidget* overlayParent)
    : QFrame(overlayParent), anchor_(anchorEdit) {
    setObjectName(QStringLiteral("CommandFinderPopup"));
    setAccessibleName(QStringLiteral("命令查找结果"));
    setFocusPolicy(Qt::NoFocus);
    setMouseTracking(true);
    hide();
    debounce_.setSingleShot(true);
    connect(&debounce_, &QTimer::timeout, this, &CommandFinderPopup::refreshResults);
    if (anchor_) {
        anchor_->installEventFilter(this);
        connect(anchor_, &QLineEdit::textChanged, this, [this](const QString& text) {
            if (isVisible() || (anchor_->hasFocus() && !text.isEmpty())) debounce_.start(60);
        });
        connect(anchor_, &QLineEdit::textEdited, this, [this](const QString& text) {
            if (text.isEmpty()) debounce_.start(60);
        });
        connect(anchor_, &QObject::destroyed, this, [this] { dismiss(); });
    }
    qApp->installEventFilter(this);
}

void CommandFinderPopup::setWorkbench(AppWorkbench wb) {
    workbench_ = wb;
    if (isVisible()) refreshResults();
}
void CommandFinderPopup::setThemeMode(ThemeMode mode) { themeMode_ = mode; update(); }

void CommandFinderPopup::noteCommandUsed(const QString& id) {
    const auto* cmd = CommandRegistry::findById(id);
    if (!cmd) return;
    auto recent = recentCommands();
    recent.removeAll(cmd->id);
    recent.prepend(cmd->id);
    QSettings(QSettings::defaultFormat(), QSettings::UserScope, QStringLiteral("UGNXStudio"), QStringLiteral("Studio4"))
        .setValue(QStringLiteral("finder/recent"), recent.mid(0, 8));
    if (isVisible()) refreshResults();
}

int CommandFinderPopup::resultCount() const { return int(matches_.size()); }
QString CommandFinderPopup::currentCommandId() const {
    return selected_ >= 0 && selected_ < resultCount() ? matches_[selected_].cmd->id : QString{};
}

void CommandFinderPopup::positionAtAnchor() {
    if (!anchor_ || !parentWidget()) return;
    const auto parentSize = parentWidget()->size();
    const auto right = parentWidget()->mapFromGlobal(anchor_->mapToGlobal(QPoint(anchor_->width(), anchor_->height())));
    const int w = std::min(parentSize.width(), std::max(520, anchor_->width()));
    const int y = right.y() + 4;
    const int availableH = std::max(0, parentSize.height() - y);
    const int rows = std::clamp((availableH - headerHeight - 2 * panelMargin) / rowHeight, 1, maxVisibleRows);
    const int h = headerHeight + 2 * panelMargin + rowHeight * std::clamp(resultCount(), 1, rows);
    setGeometry(std::clamp(right.x() - w, 0, parentSize.width() - w), y, w, std::min(h, availableH));
    selectRow(selected_);
}

int CommandFinderPopup::visibleRows() const {
    return std::clamp((height() - headerHeight - 2 * panelMargin) / rowHeight, 1, maxVisibleRows);
}

void CommandFinderPopup::refreshResults() {
    debounce_.stop();
    if (!anchor_ || !parentWidget() || !anchor_->isVisible()) { hide(); return; }
    resultText_ = anchor_->text().trimmed();
    matches_ = CommandSearchEngine::query(resultText_, workbench_, int(CommandRegistry::allCommands().size()));
    selected_ = matches_.empty() ? -1 : 0;
    firstRow_ = 0;
    positionAtAnchor();
    const bool opening = isHidden();
    show();
    raise();
    if (opening) fadeIn(this);
    update();
}

void CommandFinderPopup::selectRow(int row) {
    selected_ = matches_.empty() ? -1 : std::clamp(row, 0, resultCount() - 1);
    const int rows = visibleRows();
    firstRow_ = std::clamp(firstRow_, 0, std::max(0, resultCount() - rows));
    if (selected_ >= 0) {
        if (selected_ < firstRow_) firstRow_ = selected_;
        if (selected_ >= firstRow_ + rows) firstRow_ = selected_ - rows + 1;
    }
    update();
}

int CommandFinderPopup::rowAt(QPoint pos) const {
    const int y = pos.y() - panelMargin - headerHeight;
    if (y < 0 || !rect().contains(pos) || y >= visibleRows() * rowHeight) return -1;
    const int index = firstRow_ + y / rowHeight;
    return index < resultCount() ? index : -1;
}

void CommandFinderPopup::dismiss() { debounce_.stop(); hide(); }

void CommandFinderPopup::activateSelection(bool reveal) {
    const auto id = currentCommandId();
    if (id.isEmpty()) return;
    const auto& match = matches_[selected_];
    const auto* action = window()->findChild<QAction*>(id, Qt::FindDirectChildrenOnly);
    QString hint;
    if (action && !action->isEnabled()) {
        hint = action->toolTip();
        if (hint.isEmpty()) hint = QStringLiteral("命令当前不可用");
    } else if (reveal && (!match.availableInWorkbench || !match.cmd->showInRibbon)) {
        // Switching workbenches to reveal a button can end an active sketch or create a document.
        hint = CommandSearchEngine::modulePath(*match.cmd, UiLanguage::ZhCN);
    }
    dismiss();
    if (!hint.isEmpty()) {
        if (anchor_) QToolTip::showText(anchor_->mapToGlobal(QPoint(0, anchor_->height())), hint, anchor_);
    } else if (reveal) emit revealRequested(id);
    else emit commandChosen(id);
}

bool CommandFinderPopup::eventFilter(QObject* watched, QEvent* event) {
    if (event->type() == QEvent::MouseButtonPress && (isVisible() || debounce_.isActive()) && anchor_) {
        const auto pos = static_cast<QMouseEvent*>(event)->globalPosition().toPoint();
        if (!rect().contains(mapFromGlobal(pos)) && !anchor_->rect().contains(anchor_->mapFromGlobal(pos))) dismiss();
    }
    if (isVisible() && (event->type() == QEvent::Resize || event->type() == QEvent::Move)
        && (watched == anchor_ || watched == parentWidget())) positionAtAnchor();
    if (!anchor_ || watched != anchor_) return QFrame::eventFilter(watched, event);
    if (event->type() == QEvent::FocusIn) { debounce_.start(0); return false; }
    if (event->type() == QEvent::FocusOut || event->type() == QEvent::Hide) { dismiss(); return false; }
    if (event->type() != QEvent::KeyPress && event->type() != QEvent::ShortcutOverride) return false;

    auto* keyEvent = static_cast<QKeyEvent*>(event);
    const int key = keyEvent->key();
    const auto mods = keyEvent->modifiers() & ~Qt::KeypadModifier;
    const bool reveal = mods == Qt::ShiftModifier && (key == Qt::Key_Return || key == Qt::Key_Enter);
    if (mods != Qt::NoModifier && !reveal) return false;
    const bool active = isVisible() || debounce_.isActive();
    const bool escape = key == Qt::Key_Escape && (active || !anchor_->text().isEmpty());
    const bool navigation = key == Qt::Key_Up || key == Qt::Key_Down || key == Qt::Key_PageUp ||
        key == Qt::Key_PageDown || key == Qt::Key_Return || key == Qt::Key_Enter || key == Qt::Key_Tab;
    // Shift+Enter must never fall through to the line edit's returnPressed executor.
    if (!reveal && !escape && !(active && navigation)) return false;
    if (event->type() == QEvent::ShortcutOverride) { event->accept(); return true; }
    if (escape) {
        if (!active) anchor_->clear();
        dismiss();
        return true;
    }
    if (reveal && !active && anchor_->text().trimmed().isEmpty()) {
        event->accept();
        return true;
    }
    if (debounce_.isActive() || (reveal && !active)) refreshResults();
    switch (key) {
    case Qt::Key_Up: selectRow(selected_ - 1); break;
    case Qt::Key_Down: selectRow(selected_ + 1); break;
    case Qt::Key_PageUp: selectRow(selected_ - visibleRows()); break;
    case Qt::Key_PageDown: selectRow(selected_ + visibleRows()); break;
    case Qt::Key_Tab:
        if (selected_ >= 0) {
            anchor_->setText(matches_[selected_].cmd->titleZh);
            refreshResults();
        }
        break;
    case Qt::Key_Return:
    case Qt::Key_Enter: activateSelection(reveal); break;
    }
    event->accept();
    return true;
}

void CommandFinderPopup::paintEvent(QPaintEvent*) {
    QPainter painter(this);
    auto pal = ds::palette(themeMode_);
    pal.hudBg = pal.card;
    pal.hudBorder = pal.borderSubtle;
    ds::drawHudPanel(painter, QRectF(rect()).adjusted(1, 0, -1, -2), pal);
    const QFont caption = ds::uiFont(ds::type::caption);
    const QFontMetrics captionFm(caption);
    painter.setFont(ds::uiFont(ds::type::caption, QFont::DemiBold));
    painter.setPen(pal.textSecondary);
    painter.drawText(QRect(12, panelMargin, width() - 24, headerHeight), Qt::AlignVCenter,
        resultText_.isEmpty() ? QStringLiteral("最近使用") : QStringLiteral("命令 · %1 项").arg(resultCount()));
    qreal right = width() - 12.0;
    const auto hint = [&](const QString& key, const QString& verb) {
        const qreal w = captionFm.horizontalAdvance(verb);
        if (right - w - keycapWidth(key) < 95) return;
        right -= w;
        painter.setFont(caption);
        painter.setPen(pal.textTertiary);
        painter.drawText(QRectF(right, panelMargin, w + 1, headerHeight), Qt::AlignVCenter, verb);
        right -= keycapWidth(key) + 3;
        ds::drawKeycap(painter, {right, panelMargin + (headerHeight - ds::size::keycapH) / 2.0}, key, pal);
        right -= 8;
    };
    hint(QStringLiteral("Esc"), QStringLiteral("关闭"));
    hint(QStringLiteral("Shift+Enter"), QStringLiteral("定位"));
    hint(QStringLiteral("Enter"), QStringLiteral("执行"));
    hint(QStringLiteral("↑↓"), QStringLiteral("选择"));
    painter.setPen(pal.divider);
    painter.drawLine(3, headerHeight + 1, width() - 4, headerHeight + 1);

    if (matches_.empty()) {
        painter.setFont(ds::uiFont());
        painter.setPen(pal.textSecondary);
        const QString msg = resultText_.isEmpty() ? QStringLiteral("暂无最近使用的命令")
            : QStringLiteral("未找到 “%1” · 试试拼音首字母（ls = 拉伸）或英文（extrude）").arg(resultText_);
        painter.drawText(rect().adjusted(12, headerHeight, -12, -2), Qt::AlignVCenter | Qt::TextWordWrap, msg);
        return;
    }
    const QFont body = ds::uiFont(ds::type::bodyLarge);
    for (int row = 0; row < visibleRows() && firstRow_ + row < resultCount(); ++row) {
        const auto& match = matches_[firstRow_ + row];
        const auto& cmd = *match.cmd;
        const int y = headerHeight + panelMargin + row * rowHeight;
        painter.save();
        if (firstRow_ + row == selected_) painter.fillRect(QRect(3, y, width() - 6, rowHeight), pal.accentSubtle);
        if (!match.availableInWorkbench) painter.setOpacity(.7);
        painter.drawPixmap(QRect(12, y + 12, 20, 20), VectorIcons::pixmap(cmd.icon, 20, devicePixelRatioF(), pal.dark));
        qreal end = width() - 12;
        if (!cmd.shortcut.isEmpty()) {
            end -= keycapWidth(cmd.shortcut);
            ds::drawKeycap(painter, {end, y + 13.0}, cmd.shortcut, pal);
            end -= 8;
        }
        const auto wb = CommandSearchEngine::preferredWorkbench(cmd, workbench_);
        if (!match.availableInWorkbench) {
            const auto badge = QStringLiteral("需切换至「%1」").arg(workbenchName(wb, UiLanguage::ZhCN));
            const int w = captionFm.horizontalAdvance(badge) + 12;
            end -= w;
            const QRectF r(end, y + 12, w, 20);
            painter.setFont(caption);
            painter.setBrush(pal.infoBg);
            painter.setPen(Qt::NoPen);
            painter.drawRoundedRect(r, 10, 10);
            painter.setPen(pal.info);
            painter.drawText(r, Qt::AlignCenter, badge);
            end -= 8;
        }
        const int textWidth = std::max(0, int(end) - 42);
        painter.setClipRect(QRect(42, y, textWidth, rowHeight));
        QTextLayout title(cmd.titleZh, body, painter.device());
        QTextOption option;
        option.setWrapMode(QTextOption::NoWrap);
        title.setTextOption(option);
        QList<QTextLayout::FormatRange> formats;
        for (const auto& [start, length] : match.titleHighlights) {
            QTextCharFormat format;
            format.setForeground(pal.accentText);
            format.setFontWeight(QFont::DemiBold);
            formats.append({start, length, format});
        }
        title.setFormats(formats);
        title.beginLayout();
        auto line = title.createLine();
        if (line.isValid()) line.setLineWidth(textWidth);
        title.endLayout();
        painter.setPen(pal.textPrimary);
        if (line.isValid()) title.draw(&painter, QPointF(42, y + 3));
        QString path = pathInWorkbench(cmd, UiLanguage::ZhCN, wb);
        if (!resultText_.isEmpty()) {
            path += QStringLiteral(" · ") + match.matchedOn;
            if (match.matchedOn == QStringLiteral("拼音")) path += QLatin1Char(' ') + normalized(resultText_);
        }
        painter.setPen(pal.textTertiary);
        painter.setFont(caption);
        painter.drawText(QRect(42, y + 22, textWidth, 19), Qt::AlignVCenter,
                         captionFm.elidedText(path, Qt::ElideRight, textWidth));
        painter.restore();
    }
    if (resultCount() > visibleRows()) {
        const int track = visibleRows() * rowHeight;
        painter.fillRect(width() - 5, headerHeight + panelMargin + firstRow_ * track / resultCount(),
                         2, visibleRows() * track / resultCount(), pal.borderStrong);
    }
}

void CommandFinderPopup::mousePressEvent(QMouseEvent* event) {
    if (debounce_.isActive()) refreshResults();
    const int row = rowAt(event->position().toPoint());
    if (event->button() == Qt::LeftButton && row >= 0) { selectRow(row); activateSelection(false); }
    event->accept();
}
void CommandFinderPopup::mouseMoveEvent(QMouseEvent* event) {
    const int row = rowAt(event->position().toPoint());
    if (row >= 0 && selected_ != row) selectRow(row);
}
void CommandFinderPopup::wheelEvent(QWheelEvent* event) {
    const int dy = event->angleDelta().y();
    const int pixels = event->pixelDelta().y();
    if (dy || pixels) {
        const int delta = dy ? (dy > 0 ? -1 : 1) * std::max(1, std::abs(dy) / 120)
                             : (pixels > 0 ? -1 : 1);
        firstRow_ = std::clamp(firstRow_ + delta, 0, std::max(0, resultCount() - visibleRows()));
        if (selected_ >= 0) selectRow(std::clamp(selected_, firstRow_, firstRow_ + visibleRows() - 1));
    }
    event->accept();
}

namespace {
struct FixedShortcut {
    int column;
    QStringList keys;
    QString description;
};

const FixedShortcut kFixedShortcuts[] = {
    {1, {"F", "Ctrl+F"}, QStringLiteral("适合窗口")},
    {1, {"F8"}, QStringLiteral("正视最近正交面")},
    {1, {"Home"}, QStringLiteral("正三轴测")},
    {1, {"End"}, QStringLiteral("等轴测")},
    {1, {"Ctrl+Alt+T"}, QStringLiteral("俯视图")},
    {1, {"Ctrl+Alt+F"}, QStringLiteral("前视图")},
    {1, {"Ctrl+Alt+R"}, QStringLiteral("右视图")},
    {1, {"Ctrl+Alt+L"}, QStringLiteral("左视图")},
    {1, {"W"}, QStringLiteral("显示 / 隐藏工作坐标系")},
    {2, {"Ctrl+K"}, QStringLiteral("聚焦命令查找")},
    {2, {"?", "F1"}, QStringLiteral("快捷键速查")},
    {2, {"Enter"}, QStringLiteral("下一选择槽或确定")},
    {2, {"Esc"}, QStringLiteral("取消当前操作或关闭浮层")},
    {2, {"Ctrl+Z"}, QStringLiteral("撤销")},
    {2, {"Ctrl+Y"}, QStringLiteral("重做")},
    {2, {"Ctrl+N"}, QStringLiteral("新建部件")},
    {2, {"Ctrl+O"}, QStringLiteral("打开")},
    {2, {"Ctrl+S"}, QStringLiteral("保存工程")},
    {2, {"Ctrl+Tab"}, QStringLiteral("下一个文档标签页")}
};

const QSet<QString> kFixedShortcutKeys = [] {
    QSet<QString> keys;
    for (const auto& row : kFixedShortcuts)
        for (const auto& key : row.keys) keys.insert(normalized(key));
    return keys;
}();

// A command row contains a keycap and a wrapping label. QPushButton's native
// hint only measures its own (empty) text, so use the child layout's metrics.
class ShortcutRowButton final : public QPushButton {
public:
    using QPushButton::QPushButton;
    QSize sizeHint() const override { return layout() ? layout()->sizeHint() : QPushButton::sizeHint(); }
    QSize minimumSizeHint() const override {
        return layout() ? layout()->minimumSize() : QPushButton::minimumSizeHint();
    }
};
}

ShortcutCheatSheet::ShortcutCheatSheet(QWidget* overlayParent)
    : QWidget(overlayParent), card_(new QFrame(this)), filter_(new QLineEdit(card_)) {
    setObjectName(QStringLiteral("ShortcutCheatSheet"));
    setFocusPolicy(Qt::StrongFocus);
    card_->setObjectName(QStringLiteral("ShortcutCard"));
    auto* layout = new QVBoxLayout(card_);
    layout->setContentsMargins(20, 16, 20, 20);
    layout->setSpacing(12);
    auto* header = new QHBoxLayout;
    auto* title = new QLabel(QStringLiteral("快捷键速查"), card_);
    title->setObjectName(QStringLiteral("ShortcutTitle"));
    title->setFont(ds::uiFont(ds::type::title, QFont::DemiBold));
    header->addWidget(title);
    header->addStretch();
    auto* close = new QPushButton(QStringLiteral("关闭  Esc"), card_);
    close->setAccessibleName(QStringLiteral("关闭快捷键速查"));
    connect(close, &QPushButton::clicked, this, &ShortcutCheatSheet::hideOverlay);
    header->addWidget(close);
    layout->addLayout(header);
    filter_->setObjectName(QStringLiteral("ShortcutFilter"));
    filter_->setPlaceholderText(QStringLiteral("筛选手势、快捷键或命令"));
    filter_->setClearButtonEnabled(true);
    layout->addWidget(filter_);

    const QStringList headings{QStringLiteral("鼠标手势"), QStringLiteral("视图导航"),
        QStringLiteral("通用快捷键"), QStringLiteral("当前工作台快捷键命令")};
    auto* columns = new QHBoxLayout;
    columns->setSpacing(10);
    layout->addLayout(columns, 1);
    for (int i = 0; i < headings.size(); ++i) {
        auto* column = new QVBoxLayout;
        constexpr int columnStretch[] = {6, 4, 4, 5};
        columns->addLayout(column, columnStretch[i]);
        auto* heading = new QLabel(headings[i], card_);
        heading->setObjectName(QStringLiteral("ShortcutHeading"));
        heading->setFont(ds::uiFont(ds::type::subtitle, QFont::DemiBold));
        heading->setWordWrap(true);
        column->addWidget(heading);
        auto* area = new QScrollArea(card_);
        area->setFrameShape(QFrame::NoFrame);
        area->setWidgetResizable(true);
        area->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
        area->setFocusPolicy(Qt::NoFocus);
        auto* content = new QWidget;
        columns_[i] = new QVBoxLayout(content);
        columns_[i]->setContentsMargins(0, 0, 3, 0);
        columns_[i]->setSpacing(4);
        columns_[i]->addStretch();
        area->setWidget(content);
        column->addWidget(area, 1);
    }

    addRow(0, QStringLiteral("MB1 单击"), QStringLiteral("选择对象"));
    addRow(0, QStringLiteral("MB1 拖动"), QStringLiteral("在空白处框选"));
    addRow(0, QStringLiteral("MB1 长按"), QStringLiteral("在重叠对象中快速拾取"));
    addRow(0, QStringLiteral("MB2 单击"), QStringLiteral("下一选择槽或确定"));
    addRow(0, QStringLiteral("MB2 拖动"), QStringLiteral("旋转视图"));
    addRow(0, QStringLiteral("Shift+MB2 拖动"), QStringLiteral("平移视图"));
    addRow(0, QStringLiteral("Ctrl+MB2 拖动"), QStringLiteral("缩放视图"));
    addRow(0, QStringLiteral("滚轮"), QStringLiteral("以光标位置为中心缩放"));
    addRow(0, QStringLiteral("MB3 单击"), QStringLiteral("上下文菜单（绘制中结束笔画）"));
    addRow(0, QStringLiteral("MB3 按住并拖动"), QStringLiteral("径向菜单，松开执行"));

    for (const auto& row : kFixedShortcuts)
        addRow(row.column, row.keys.join(QStringLiteral(" / ")), row.description);

    connect(filter_, &QLineEdit::textChanged, this, &ShortcutCheatSheet::filterRows);
    qApp->installEventFilter(this);
    setThemeMode(themeMode_);
    hide();
}

void ShortcutCheatSheet::addRow(int column, const QString& key, const QString& description, const QString& id) {
    auto* list = columns_[column];
    QWidget* row;
    if (id.isEmpty()) {
        row = new QWidget(list->parentWidget());
    } else {
        auto* button = new ShortcutRowButton(list->parentWidget());
        button->setObjectName(QStringLiteral("ShortcutCommand"));
        button->setProperty("commandId", id);
        button->setAccessibleName(description + QLatin1Char(' ') + key);
        connect(button, &QPushButton::clicked, this, [this, id] { hideOverlay(); emit commandChosen(id); });
        row = button;
    }
    row->setProperty("searchText", normalized(key + QLatin1Char(' ') + description + QLatin1Char(' ') + id));
    auto* line = new QHBoxLayout(row);
    line->setContentsMargins(4, 4, 4, 4);
    line->setSpacing(6);
    auto* keycap = new QLabel(key, row);
    keycap->setObjectName(QStringLiteral("ShortcutKeycap"));
    keycap->setFont(ds::uiFont(ds::type::caption, QFont::DemiBold));
    keycap->setAlignment(Qt::AlignCenter);
    keycap->setAttribute(Qt::WA_TransparentForMouseEvents);
    line->addWidget(keycap, 0, Qt::AlignVCenter);
    auto* name = new QLabel(description, row);
    name->setFont(ds::uiFont());
    name->setWordWrap(true);
    name->setAttribute(Qt::WA_TransparentForMouseEvents);
    line->addWidget(name, 1);
    QSizePolicy policy(QSizePolicy::Expanding, QSizePolicy::Minimum);
    policy.setHeightForWidth(true);
    row->setSizePolicy(policy);
    list->insertWidget(list->count() - 1, row);
}

void ShortcutCheatSheet::populateCommands(AppWorkbench wb) {
    auto* list = columns_[3];
    while (list->count() > 1) {
        auto* item = list->takeAt(0);
        item->widget()->hide();
        item->widget()->deleteLater();
        delete item;
    }
    for (const auto& cmd : CommandRegistry::allCommands()) {
        if (!cmd.shortcut.isEmpty() && available(cmd, wb) && !kFixedShortcutKeys.contains(normalized(cmd.shortcut)))
            addRow(3, cmd.shortcut, cmd.titleZh, cmd.id);
    }
}

void ShortcutCheatSheet::filterRows(const QString& text) {
    const auto q = normalized(text);
    for (auto* column : columns_) {
        for (int i = 0; i < column->count() - 1; ++i) {
            auto* row = column->itemAt(i)->widget();
            row->setVisible(row->property("searchText").toString().contains(q));
        }
    }
}

void ShortcutCheatSheet::setThemeMode(ThemeMode mode) {
    themeMode_ = mode;
    const auto p = ds::palette(mode);
    card_->setStyleSheet(QStringLiteral(
        "QFrame#ShortcutCard {background:%1;border:1px solid %2;border-radius:10px;color:%3;}"
        "QScrollArea, QScrollArea > QWidget, QScrollArea > QWidget > QWidget {background:%1;border:none;}"
        "QLabel {color:%3;background:transparent;}"
        "QLabel#ShortcutTitle {font-size:12pt;font-weight:600;}"
        "QLabel#ShortcutHeading {font-size:10pt;font-weight:600;}"
        "QLabel#ShortcutKeycap {font-size:8pt;font-weight:600;background:%4;color:%5;border:1px solid %6;border-radius:3px;padding:1px 4px;}"
        "QPushButton#ShortcutCommand {background:transparent;border:1px solid transparent;border-radius:3px;padding:0;}"
        "QPushButton#ShortcutCommand:hover, QPushButton#ShortcutCommand:focus {background:%7;border-color:%6;}"
        "QLineEdit {background:%8;color:%3;border:1px solid %2;border-radius:3px;padding:3px 6px;}"
        "QLineEdit:focus {border-color:%9;}")
        .arg(ds::css(p.card), ds::css(p.borderSubtle), ds::css(p.textPrimary), ds::css(p.keycapBg),
             ds::css(p.keycapText), ds::css(p.keycapBorder), ds::css(p.hover), ds::css(p.input), ds::css(p.focusRing)));
    update();
}

void ShortcutCheatSheet::positionCard() {
    if (!parentWidget()) return;
    setGeometry(parentWidget()->rect());
    const QSize cardSize(std::min(880, width()), std::min(580, height()));
    card_->setGeometry((width() - cardSize.width()) / 2, (height() - cardSize.height()) / 2,
                       cardSize.width(), cardSize.height());
}

void ShortcutCheatSheet::showOverlay(AppWorkbench wb) {
    const bool opening = isHidden();
    if (opening) previousFocus_ = QApplication::focusWidget();
    positionCard();
    populateCommands(wb);
    filter_->clear();
    filterRows({});
    show();
    raise();
    filter_->setFocus(Qt::ShortcutFocusReason);
    if (opening) fadeIn(this);
}

void ShortcutCheatSheet::hideOverlay() {
    hide();
    if (previousFocus_ && previousFocus_->isVisible() && previousFocus_->isEnabled())
        previousFocus_->setFocus(Qt::OtherFocusReason);
    previousFocus_.clear();
}

void ShortcutCheatSheet::paintEvent(QPaintEvent*) {
    QPainter painter(this);
    painter.fillRect(rect(), QColor(0, 0, 0, 89));
}

namespace {
bool dismissKey(QKeyEvent* event) {
    return event->key() == Qt::Key_Escape || event->key() == Qt::Key_F1 || event->key() == Qt::Key_Question
        || (event->key() == Qt::Key_Slash && event->modifiers().testFlag(Qt::ShiftModifier));
}
}

void ShortcutCheatSheet::keyPressEvent(QKeyEvent* event) {
    if (dismissKey(event)) { hideOverlay(); event->accept(); }
    else QWidget::keyPressEvent(event);
}

void ShortcutCheatSheet::mousePressEvent(QMouseEvent* event) {
    if (!card_->geometry().contains(event->position().toPoint())) hideOverlay();
    event->accept();
}

bool ShortcutCheatSheet::eventFilter(QObject* watched, QEvent* event) {
    if (isVisible()) {
        if (watched == parentWidget() && event->type() == QEvent::Resize) positionCard();
        if (event->type() == QEvent::ShortcutOverride || event->type() == QEvent::KeyPress) {
            auto* w = qobject_cast<QWidget*>(watched);
            if (w && w->window() == window() && dismissKey(static_cast<QKeyEvent*>(event))) {
                event->accept();
                if (event->type() == QEvent::KeyPress) hideOverlay();
                return true;
            }
        }
    }
    return QWidget::eventFilter(watched, event);
}

} // namespace ugnx::ui
