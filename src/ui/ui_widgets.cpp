#include "ugnx/ui/ui_widgets.h"
#include "ugnx/ui/ui_design_tokens.h"
#include "ugnx/ui/vector_icons.h"

#include <QApplication>
#include <QClipboard>
#include <QCursor>
#include <QHeaderView>
#include <QLocale>
#include <QMenu>
#include <QRegularExpression>
#include <QStyle>
#include <QTabBar>
#include <QToolTip>
#include <algorithm>
#include <cmath>
#include <memory>
#include <numeric>

namespace ugnx::ui {

namespace {

const ExpressionTable& expressionTable(const ExpressionTable* context) {
    static const ExpressionTable arithmetic;
    return context ? *context : arithmetic;
}

std::optional<double> plainNumber(const QString& text) {
    // A comma is never a thousands separator in CAD input (e.g. "1,250").
    static const QLocale numericLocale = [] {
        auto locale = QLocale::c();
        locale.setNumberOptions(locale.numberOptions() | QLocale::RejectGroupSeparator);
        return locale;
    }();
    bool ok = false;
    const double number = numericLocale.toDouble(text, &ok);
    if (ok && std::isfinite(number)) return number;
    return std::nullopt;
}

QString formatNumber(double value, int precision) {
    QString text = QString::number(value, 'f', precision);
    if (text.contains(QLatin1Char('.'))) {
        while (text.endsWith(QLatin1Char('0'))) text.chop(1);
        if (text.endsWith(QLatin1Char('.'))) text.chop(1);
    }
    return text == QStringLiteral("-0") ? QStringLiteral("0") : text;
}

int decimalPlaces(QStringView text) {
    text = text.trimmed();
    const auto e = text.indexOf(QLatin1Char('e'), 0, Qt::CaseInsensitive);
    const auto mantissa = e < 0 ? text : text.first(e);
    const auto point = mantissa.indexOf(QLatin1Char('.'));
    const qint64 fraction = point < 0 ? 0 : mantissa.size() - point - 1;
    const int exponent = e < 0 ? 0 : text.sliced(e + 1).toInt();
    return int(std::clamp<qint64>(fraction - exponent, 0, 4));
}

std::optional<CadIconId> mouseGlyph(const QString& key) {
    if (key == QStringLiteral("MB1")) return CadIconId::UiMouseLeft;
    if (key == QStringLiteral("MB2")) return CadIconId::UiMouseMiddle;
    if (key == QStringLiteral("MB3")) return CadIconId::UiMouseRight;
    return std::nullopt;
}

qreal keyWidth(const QString& key) {
    if (mouseGlyph(key)) return ds::size::keycapH;
    return std::max<qreal>(ds::size::keycapH,
        QFontMetricsF(ds::uiFont(ds::type::caption, QFont::DemiBold)).horizontalAdvance(key) + 10);
}

qreal paintKey(QPainter& p, QPointF at, const QString& key, const ds::UiPalette& pal) {
    if (const auto id = mouseGlyph(key)) {
        ds::drawKeycap(p, at, {}, pal);
        const auto icon = VectorIcons::pixmap(*id, 14, p.device()->devicePixelRatioF(), pal.dark);
        p.drawPixmap(at + QPointF(2,2), icon);
        return ds::size::keycapH;
    }
    return ds::drawKeycap(p, at, key, pal);
}

} // namespace

ElidedLabel::ElidedLabel(const QString& text, QWidget* parent, Qt::TextElideMode mode)
    : QLabel(parent), full_(text), mode_(mode) {
    setTextFormat(Qt::PlainText);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    refresh();
}

void ElidedLabel::setFullText(const QString& text) {
    full_ = text;
    refresh();
    updateGeometry();
}

QSize ElidedLabel::minimumSizeHint() const {
    return {fontMetrics().horizontalAdvance(QChar(0x2026)) + 16, sizeHint().height()};
}

QSize ElidedLabel::sizeHint() const {
    return {fontMetrics().horizontalAdvance(full_) + contentsMargins().left() + contentsMargins().right(),
            fontMetrics().height() + contentsMargins().top() + contentsMargins().bottom()};
}

void ElidedLabel::resizeEvent(QResizeEvent* event) {
    QLabel::resizeEvent(event);
    refresh();
}

void ElidedLabel::changeEvent(QEvent* event) {
    QLabel::changeEvent(event);
    if (event->type() == QEvent::FontChange || event->type() == QEvent::StyleChange) refresh();
}

void ElidedLabel::refresh() {
    const QString shown = fontMetrics().elidedText(full_, mode_, contentsRect().width());
    setText(shown);
    setToolTip(shown == full_ ? QString() : full_);
    setAccessibleName(full_);
}

KeycapLabel::KeycapLabel(const QString& keys, QWidget* parent) : QWidget(parent) {
    setSizePolicy(QSizePolicy::Fixed, QSizePolicy::Fixed);
    setKeys(keys);
}

void KeycapLabel::setKeys(const QString& keys) {
    parts_ = keys.split(QLatin1Char('+'), Qt::SkipEmptyParts);
    for (auto& part : parts_) part = part.trimmed();
    setAccessibleName(keys);
    updateGeometry();
    update();
}

QString KeycapLabel::keys() const { return parts_.join(QLatin1Char('+')); }
void KeycapLabel::setThemeMode(ThemeMode mode) { mode_ = mode; update(); }

QSize KeycapLabel::sizeHint() const {
    qreal w = std::max(0, int(parts_.size()) - 1) * 3;
    for (const auto& part : parts_) w += keyWidth(part);
    return {qCeil(w), ds::size::keycapH};
}

void KeycapLabel::paintEvent(QPaintEvent*) {
    QPainter p(this);
    const auto pal = ds::palette(mode_);
    qreal x = 0;
    for (const auto& part : parts_)
        x += paintKey(p, {x, (height() - ds::size::keycapH) / 2.0}, part, pal) + 3;
}

StepCueBanner::StepCueBanner(QWidget* parent) : QFrame(parent) {
    setFixedHeight(44);
    hide();
}

void StepCueBanner::setState(const StepCueState& state) {
    state_ = state;
    setVisible(state.stepIndex > 0);
    setAccessibleName(state.instruction);
    setAccessibleDescription(state.nextHint);
    setToolTip(state.instruction + QLatin1Char('\n') + state.nextHint);
    update();
}

void StepCueBanner::setThemeMode(ThemeMode mode) { mode_ = mode; update(); }

void StepCueBanner::paintEvent(QPaintEvent*) {
    const auto pal = ds::palette(mode_);
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.fillRect(rect(), state_.ready ? pal.successBg : pal.infoBg);
    if (state_.ready) p.fillRect(0,0,3,height(),pal.success);
    int x = ds::space::md;
    p.setFont(ds::numericFont(ds::type::caption, QFont::DemiBold));
    if (state_.stepCount > 6) {
        const QString count = QStringLiteral("%1/%2").arg(state_.stepIndex).arg(state_.stepCount);
        const int w = p.fontMetrics().horizontalAdvance(count);
        p.setPen(pal.accentText);
        p.drawText(QRect(x, 1, w, 21), Qt::AlignCenter, count);
        x += w + ds::space::md;
    } else {
        for (int i = 1; i <= state_.stepCount; ++i) {
            const QRectF dot(x,4,15,15);
            const bool done = i < state_.stepIndex;
            const bool active = i == state_.stepIndex;
            p.setPen(QPen(done ? pal.success : active ? pal.accent : pal.borderStrong, 1));
            p.setBrush(done ? pal.success : active ? pal.accent : Qt::transparent);
            p.drawEllipse(dot);
            p.setPen(done || active ? pal.textOnAccent : pal.textSecondary);
            if (done) {
                p.setPen(QPen(pal.textOnAccent, 1.5, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
                p.drawPolyline(QPolygonF{{x+3.5,11.5},{x+6.5,14.5},{x+11.5,8.5}});
            } else {
                p.drawText(dot, Qt::AlignCenter, QString::number(i));
            }
            x += 19;
        }
    }
    const QString title = QStringLiteral("第 %1/%2 步 · %3").arg(state_.stepIndex).arg(state_.stepCount).arg(state_.instruction);
    p.setFont(ds::uiFont(ds::type::body, QFont::DemiBold));
    p.setPen(pal.textPrimary);
    const QRect titleRect(x,0,width()-x-ds::space::xs,22);
    const auto fitLine = [&p](const QRect& box, const QString& text) {
        if (box.width() <= 0) return;
        const int naturalWidth = std::max(box.width(),p.fontMetrics().horizontalAdvance(text));
        p.save();
        p.translate(box.topLeft());
        p.scale(qreal(box.width()) / naturalWidth,1);
        p.drawText(QRect(0,0,naturalWidth,box.height()),Qt::AlignVCenter,text);
        p.restore();
    };
    if (property("measureCue").toBool()) fitLine(titleRect,title);
    else p.drawText(titleRect, Qt::AlignVCenter, p.fontMetrics().elidedText(title, Qt::ElideRight, titleRect.width()));

    // Keep each shortcut beside its action when the dock narrows. The complete hint is also accessible.
    const QString mb2 = QStringLiteral("MB2"), enter = QStringLiteral("Enter"), esc = QStringLiteral("Esc");
    const QString separator = QStringLiteral(" · ");
    const auto shortcutsAt = state_.nextHint.lastIndexOf(QStringLiteral(" · [MB2]"));
    const QString detail = state_.nextHint.left(shortcutsAt);
    const QString advance = state_.ready ? QStringLiteral("确定") : QStringLiteral("下一步");
    const QString cancel = QStringLiteral("取消");
    p.setFont(ds::uiFont(ds::type::caption));
    p.setPen(pal.textSecondary);
    const QFontMetrics fm = p.fontMetrics();
    if (shortcutsAt < 0) {
        // A controller-supplied hint carries its own keycaps and actions.
        static const QRegularExpression token(QStringLiteral(R"(\[([^\]]+)\]|([^\[]+)|\[)"));
        qreal naturalWidth = 0;
        const auto tokens = token.globalMatch(state_.nextHint);
        for (const auto& match : tokens)
            naturalWidth += match.hasCaptured(1) ? keyWidth(match.captured(1)) : fm.horizontalAdvance(match.captured());
        p.save();
        p.translate(ds::space::md,0);
        p.scale(std::min<qreal>(1,std::max(1,width()-2*ds::space::md)/std::max<qreal>(1,naturalWidth)),1);
        qreal left = 0;
        for (const auto& match : tokens) {
            if (match.hasCaptured(1)) left += paintKey(p,{left,23},match.captured(1),pal);
            else {
                const auto text = match.captured();
                const int span = fm.horizontalAdvance(text);
                p.drawText(QRectF(left,22,span,20),Qt::AlignVCenter,text);
                left += span;
            }
        }
        p.restore();
        return;
    }
    const QString advanceLabel = advance + separator;
    const int actionsWidth = qCeil(keyWidth(mb2)) + ds::space::xxs + qCeil(keyWidth(enter)) + ds::space::xs
        + fm.horizontalAdvance(advanceLabel) + qCeil(keyWidth(esc)) + ds::space::xs + fm.horizontalAdvance(cancel);
    const int detailWidth = std::max(0, width() - 2 * ds::space::md - ds::space::xs - actionsWidth);
    const auto customAt = detail.indexOf(separator);
    QString shown = detail.left(customAt);
    if (property("measureCue").toBool()) shown = detail;
    else if (customAt >= 0) {
        const QString custom = fm.elidedText(detail.sliced(customAt + separator.size()), Qt::ElideRight,
            std::max(0, detailWidth - fm.horizontalAdvance(shown + separator)));
        if (!custom.isEmpty()) shown += separator + custom;
    }
    int hintX = ds::space::md;
    fitLine(QRect(hintX,22,detailWidth,20),shown);
    hintX += std::min(detailWidth, fm.horizontalAdvance(shown)) + ds::space::xs;
    hintX += qCeil(paintKey(p, {qreal(hintX),23}, mb2, pal)) + ds::space::xxs;
    hintX += qCeil(paintKey(p, {qreal(hintX),23}, enter, pal)) + ds::space::xs;
    p.drawText(QRect(hintX,22,fm.horizontalAdvance(advanceLabel),20), Qt::AlignVCenter, advanceLabel);
    hintX += fm.horizontalAdvance(advanceLabel);
    hintX += qCeil(paintKey(p, {qreal(hintX),23}, esc, pal)) + ds::space::xs;
    p.drawText(QRect(hintX,22,fm.horizontalAdvance(cancel),20), Qt::AlignVCenter, cancel);
}

ExpressionSpinEdit::ExpressionSpinEdit(QWidget* parent) : QLineEdit(parent) {
    setFocusPolicy(Qt::StrongFocus);
    connect(this, &QLineEdit::textChanged, this, [this](const QString& text) {
        if (!isModified()) autoDefault_ = text;
        refreshEvaluation();
    });
}

void ExpressionSpinEdit::setMode(Mode mode) {
    mode_ = mode;
    if (mode == Mode::Integer) {
        setStepSizes(1, 5, 1);
        quickValues_ = {2,3,4,6,8,12};
    }
    refreshEvaluation();
}

ExpressionSpinEdit::Mode ExpressionSpinEdit::effectiveMode() const {
    if (mode_ != Mode::Auto) return mode_;
    if (!unit_.isEmpty()) return Mode::Numeric;
    const QVariant initial = property("ugnx_default");
    const QString value = initial.isValid() ? initial.toString() : autoDefault_;
    if (plainNumber(value) || expressionTable(exprs_).evaluateFormula(value.toStdString()).ok()) return Mode::Numeric;
    return Mode::Text;
}

void ExpressionSpinEdit::setUnitSuffix(const QString& unit) {
    unit_ = unit;
    const bool degrees = unit.compare(QStringLiteral("deg"), Qt::CaseInsensitive) == 0 || unit == QStringLiteral("°");
    const bool integer = mode_ == Mode::Integer;
    setStepSizes(1, integer ? 5 : degrees ? 15 : 10, integer ? 1 : 0.1);
    if (integer) quickValues_ = {2,3,4,6,8,12};
    else if (degrees) quickValues_ = {15,30,45,60,90,180};
    else if (unit.compare(QStringLiteral("mm"), Qt::CaseInsensitive) == 0) quickValues_ = {1,2,5,10,20,25,50,100};
    else quickValues_.clear();
    refreshEvaluation();
}

void ExpressionSpinEdit::setStepSizes(double base, double coarseMultiplier, double fineMultiplier) {
    baseStep_ = base;
    coarse_ = coarseMultiplier;
    fine_ = fineMultiplier;
}

void ExpressionSpinEdit::setRange(double minimum, double maximum) {
    min_ = std::min(minimum, maximum);
    max_ = std::max(minimum, maximum);
}

void ExpressionSpinEdit::setExpressionContext(const ExpressionTable* exprs) {
    exprs_ = exprs;
    refreshEvaluation();
}

std::optional<double> ExpressionSpinEdit::evaluatedValue() const {
    if (auto number = plainNumber(text())) return number;
    const auto result = expressionTable(exprs_).evaluateFormula(text().toStdString());
    if (result.ok() && std::isfinite(*result.value)) return result.value;
    return std::nullopt;
}

bool ExpressionSpinEdit::isPlainNumber() const { return plainNumber(text()).has_value(); }

void ExpressionSpinEdit::refreshEvaluation() {
    const bool numeric = effectiveMode() != Mode::Text;
    setAlignment((numeric ? Qt::AlignRight : Qt::AlignLeft) | Qt::AlignVCenter);
    setFont(numeric ? ds::numericFont() : ds::uiFont());
    preview_.clear();
    QString error;
    std::optional<double> value;
    if (numeric) {
        value = plainNumber(text());
        if (!value) {
            const auto result = expressionTable(exprs_).evaluateFormula(text().toStdString());
            if (result.ok() && std::isfinite(*result.value)) {
                value = result.value;
                preview_ = QStringLiteral("= %1").arg(*value, 0, 'f', 3);
                if (!unit_.isEmpty()) preview_ += QLatin1Char(' ') + unit_;
            } else {
                preview_ = QStringLiteral("公式无效");
                error = result.message.empty() ? preview_ : QString::fromStdString(result.message);
            }
        }
    }
    const bool invalid = numeric && !value;
    if (property("invalid").toBool() != invalid) {
        setProperty("invalid", invalid);
        style()->unpolish(this);
        style()->polish(this);
    }
    setToolTip(error.isEmpty() ? preview_ : error);
    updatePreviewMargin();
    update();
    emit evaluationChanged(value.has_value(), value.value_or(0), preview_);
}

void ExpressionSpinEdit::updatePreviewMargin() {
    const int desired = preview_.isEmpty() ? 0 : QFontMetrics(ds::numericFont(ds::type::caption)).horizontalAdvance(preview_) + 6;
    const int margin = std::min(desired, std::max(0, width() / 2));
    if (textMargins().left() != margin) setTextMargins(margin, 0, 0, 0);
}

void ExpressionSpinEdit::resizeEvent(QResizeEvent* event) {
    QLineEdit::resizeEvent(event);
    updatePreviewMargin();
}

void ExpressionSpinEdit::normalizeNumber() {
    if (effectiveMode() == Mode::Text) return;
    const auto value = plainNumber(text());
    if (!value) return;
    const bool integer = effectiveMode() == Mode::Integer;
    const double bounded = std::clamp(integer ? std::round(*value) : *value, min_, max_);
    const auto normalized = formatNumber(bounded, integer ? 0 : decimalPlaces(text()));
    if (text() != normalized) setText(normalized);
}

bool ExpressionSpinEdit::stepBy(int steps, Qt::KeyboardModifiers modifiers) {
    const auto mode = effectiveMode();
    if (mode == Mode::Text || isReadOnly()) return false;
    const auto number = plainNumber(text());
    if (!number) {
        QToolTip::showText(mapToGlobal(rect().bottomLeft()), QStringLiteral("公式字段不可步进：可在 fx 菜单中替换为数值"), this);
        return false;
    }
    double step = baseStep_;
    if (modifiers & Qt::ShiftModifier) step *= coarse_;
    else if (modifiers & Qt::ControlModifier) step *= fine_;
    if (mode == Mode::Integer) step = std::max(1.0, std::round(step));
    double value = *number + steps * step;
    if (mode == Mode::Integer) value = std::round(value);
    value = std::clamp(value, min_, max_);
    // formatNumber trims insignificant zeroes. Signal the actual rounded field value.
    setText(formatNumber(value, mode == Mode::Integer ? 0 : 4));
    if (const auto displayed = plainNumber(text())) emit valueStepped(*displayed);
    return true;
}

void ExpressionSpinEdit::setQuickValues(const QList<double>& values) { quickValues_ = values; }

void ExpressionSpinEdit::keyPressEvent(QKeyEvent* event) {
    int steps = 0;
    switch (event->key()) {
    case Qt::Key_Up: steps = 1; break;
    case Qt::Key_Down: steps = -1; break;
    case Qt::Key_PageUp: steps = 10; break;
    case Qt::Key_PageDown: steps = -10; break;
    case Qt::Key_Return:
    case Qt::Key_Enter: normalizeNumber(); break;
    }
    if (steps && effectiveMode() != Mode::Text) {
        stepBy(steps, std::abs(steps) == 10 ? Qt::NoModifier : event->modifiers());
        event->accept();
        return;
    }
    QLineEdit::keyPressEvent(event);
}

void ExpressionSpinEdit::wheelEvent(QWheelEvent* event) {
    if (!hasFocus() || effectiveMode() == Mode::Text || !event->angleDelta().y()) {
        event->ignore();
        return;
    }
    wheelDelta_ += event->angleDelta().y();
    const int steps = wheelDelta_ / 120;
    wheelDelta_ %= 120;
    if (steps) stepBy(steps, event->modifiers());
    event->accept();
}

void ExpressionSpinEdit::paintEvent(QPaintEvent* event) {
    QLineEdit::paintEvent(event);
    if (preview_.isEmpty()) return;
    QPainter p(this);
    p.setFont(ds::numericFont(ds::type::caption));
    p.setPen(palette().color(QPalette::PlaceholderText));
    QStyleOptionFrame frame;
    initStyleOption(&frame);
    auto r = style()->subElementRect(QStyle::SE_LineEditContents, &frame, this);
    r.setLeft(r.left() + 2);
    r.setWidth(std::max(0, textMargins().left() - 4));
    p.drawText(r, Qt::AlignVCenter | Qt::AlignLeft, p.fontMetrics().elidedText(preview_, Qt::ElideRight, r.width()));
}

void ExpressionSpinEdit::contextMenuEvent(QContextMenuEvent* event) {
    std::unique_ptr<QMenu> menu(createStandardContextMenu());
    if (effectiveMode() != Mode::Text) {
        menu->addSeparator();
        const auto value = evaluatedValue();
        auto* copy = menu->addAction(QStringLiteral("复制数值"));
        copy->setEnabled(value.has_value());
        connect(copy, &QAction::triggered, this, [value] {
            if (value) QApplication::clipboard()->setText(QString::number(*value, 'g', 15));
        });
    }
    menu->exec(event->globalPos());
}

ScrubLabel::ScrubLabel(const QString& text, ExpressionSpinEdit* buddy, QWidget* parent)
    : QLabel(text, parent), fullText_(text), buddy_(buddy) {
    setTextFormat(Qt::PlainText);
    setBuddy(buddy);
    if (buddy) connect(buddy, &QObject::destroyed, this, &ScrubLabel::cancelScrub);
    setCursor(Qt::SizeHorCursor);
    setAccessibleName(text);
    setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Preferred);
}

void ScrubLabel::cancelScrub() {
    if (!scrubbing_) return;
    scrubbing_ = dragged_ = false;
    accumulated_ = 0;
    setCursor(Qt::SizeHorCursor);
}

bool ScrubLabel::event(QEvent* event) {
    if (event->type() == QEvent::UngrabMouse || event->type() == QEvent::WindowDeactivate)
        cancelScrub();
    return QLabel::event(event);
}

void ScrubLabel::hideEvent(QHideEvent* event) {
    cancelScrub();
    QLabel::hideEvent(event);
}

void ScrubLabel::changeEvent(QEvent* event) {
    if (event->type() == QEvent::EnabledChange && !isEnabled()) cancelScrub();
    QLabel::changeEvent(event);
}

void ScrubLabel::resizeEvent(QResizeEvent* event) {
    QLabel::resizeEvent(event);
    const auto shown = fontMetrics().elidedText(fullText_, Qt::ElideRight, contentsRect().width());
    setText(shown);
    setToolTip(shown == fullText_ ? QString() : fullText_);
}

void ScrubLabel::mousePressEvent(QMouseEvent* event) {
    if (event->button() != Qt::LeftButton || !buddy_) { QLabel::mousePressEvent(event); return; }
    pressX_ = qRound(event->globalPosition().x());
    accumulated_ = 0;
    scrubbing_ = true;
    dragged_ = false;
    event->accept();
}

void ScrubLabel::mouseMoveEvent(QMouseEvent* event) {
    if (event->type() == QEvent::MouseMove && !(event->buttons() & Qt::LeftButton)) cancelScrub();
    if (!scrubbing_) { QLabel::mouseMoveEvent(event); return; }
    const int pixels = qRound(event->globalPosition().x()) - pressX_;
    if (buddy_->effectiveMode() == ExpressionSpinEdit::Mode::Text) return;
    if (!dragged_ && std::abs(pixels) >= 3) {
        dragged_ = true;
        setCursor(Qt::BlankCursor);
    }
    const int steps = pixels / 4;
    event->accept();
    const int delta = steps - accumulated_;
    accumulated_ = steps;
    if (delta) buddy_->stepBy(delta, event->modifiers());
}

void ScrubLabel::mouseReleaseEvent(QMouseEvent* event) {
    if (!scrubbing_ || event->button() != Qt::LeftButton) { QLabel::mouseReleaseEvent(event); return; }
    mouseMoveEvent(event);
    const bool click = scrubbing_ && !dragged_;
    cancelScrub();
    if (click && buddy_) {
        buddy_->setFocus(Qt::MouseFocusReason);
        if (buddy_) buddy_->selectAll();
    }
    event->accept();
}

DataTableBox::DataTableBox(QWidget* parent) : QTableWidget(parent) {
    setObjectName(QStringLiteral("NxDataTable"));
    verticalHeader()->hide();
    verticalHeader()->setMinimumSectionSize(1);
    verticalHeader()->setDefaultSectionSize(ds::size::compactH);
    verticalHeader()->setSectionResizeMode(QHeaderView::Fixed);
    horizontalHeader()->setSectionResizeMode(QHeaderView::ResizeToContents);
    horizontalHeader()->setStretchLastSection(false);
    horizontalHeader()->setMinimumSectionSize(0);
    horizontalHeader()->setFont(ds::uiFont(ds::type::caption, QFont::DemiBold));
    setAlternatingRowColors(true);
    setSelectionMode(QAbstractItemView::NoSelection);
    setEditTriggers(QAbstractItemView::NoEditTriggers);
    setShowGrid(false);
    setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    setThemeMode(ThemeMode::HorizonLight);
}

void DataTableBox::setColumns(const QStringList& headers, const QList<Qt::Alignment>& alignments) {
    alignments_ = alignments;
    setColumnCount(int(headers.size()));
    setHorizontalHeaderLabels(headers);
    updateColumnLayout();
}

void DataTableBox::setRows(const QList<QStringList>& rows) {
    clearContents();
    setRowCount(int(rows.size()));
    for (int row = 0; row < rowCount(); ++row) {
        for (int col = 0; col < columnCount(); ++col) {
            const QString value = rows[row].value(col);
            auto* item = new QTableWidgetItem(value);
            item->setToolTip(value);
            setItem(row, col, item);
        }
    }
    updateColumnLayout();
}

void DataTableBox::updateColumnLayout() {
    const bool proportional = !columnRatios_.isEmpty() && columnRatios_.size() == columnCount();
    setHorizontalScrollBarPolicy(proportional ? Qt::ScrollBarAlwaysOff : Qt::ScrollBarAsNeeded);
    for (int col = 0; col < columnCount(); ++col) {
        bool numeric = rowCount() > 0;
        for (int row = 0; numeric && row < rowCount(); ++row) {
            const auto* cell = item(row, col);
            numeric = cell && plainNumber(cell->text()).has_value();
        }
        const auto alignment = (col < alignments_.size() && alignments_[col] != Qt::Alignment{}
            ? alignments_[col] : numeric ? Qt::AlignRight : Qt::AlignLeft) | Qt::AlignVCenter;
        horizontalHeader()->setSectionResizeMode(col, proportional ? QHeaderView::Fixed : col >= 2 && numeric
            ? QHeaderView::Stretch : QHeaderView::ResizeToContents);
        if (auto* header = horizontalHeaderItem(col)) header->setTextAlignment(alignment);
        for (int row = 0; row < rowCount(); ++row) {
            if (auto* cell = item(row, col)) {
                cell->setTextAlignment(alignment);
                const auto weight = emphasisRows_.contains(row) ? QFont::DemiBold : QFont::Normal;
                cell->setFont(alignment.testFlag(Qt::AlignRight) ? ds::numericFont(8.5, weight)
                                                               : ds::uiFont(ds::type::body, weight));
            }
        }
    }
    resizeRatioColumns();
    updateGeometry();
}

void DataTableBox::setColumnRatios(const QList<int>& ratios) {
    columnRatios_ = ratios;
    if (std::any_of(ratios.begin(), ratios.end(), [](int ratio) { return ratio < 0; }) ||
        std::none_of(ratios.begin(), ratios.end(), [](int ratio) { return ratio > 0; }))
        columnRatios_.clear();
    updateColumnLayout();
}

void DataTableBox::resizeRatioColumns() {
    if (columnRatios_.isEmpty() || columnRatios_.size() != columnCount()) return;
    const qint64 total = std::accumulate(columnRatios_.begin(), columnRatios_.end(), qint64{0});
    const int width = viewport()->width();
    int remaining = width;
    for (int col = 0; col < columnCount(); ++col) {
        const int pixels = col + 1 == columnCount() ? remaining : int(qint64(width) * columnRatios_[col] / total);
        setColumnWidth(col, pixels);
        remaining -= pixels;
    }
}

void DataTableBox::resizeEvent(QResizeEvent* event) {
    QTableWidget::resizeEvent(event);
    resizeRatioColumns();
}

void DataTableBox::setEmphasisRow(int row, bool on) {
    if (row < 0 || emphasisRows_.contains(row) == on) return;
    if (on) emphasisRows_.insert(row);
    else emphasisRows_.remove(row);
    for (int col = 0; col < columnCount(); ++col) {
        if (auto* cell = item(row, col)) {
            auto font = cell->font();
            font.setWeight(on ? QFont::DemiBold : QFont::Normal);
            cell->setFont(font);
        }
    }
    viewport()->update();
}

void DataTableBox::paintEvent(QPaintEvent* event) {
    QTableWidget::paintEvent(event);
    QPainter painter(viewport());
    for (int row : emphasisRows_) {
        const QRect cell = visualRect(model()->index(row, 0));
        if (cell.intersects(event->rect()))
            painter.fillRect(cell.left(), cell.top(), 2, cell.height(), accentColor_);
    }
}

void DataTableBox::setThemeMode(ThemeMode mode) {
    const auto p = ds::palette(mode);
    accentColor_ = p.slot1;
    setStyleSheet(QStringLiteral(
        "QTableWidget { background: %1; alternate-background-color: %2; color: %3; border: 1px solid %4; }"
        "QTableWidget#NxDataTable::item { padding: 0 6px; }"
        "QHeaderView::section { background: %2; color: %5; padding: 2px 6px; font-size: 8pt; font-weight: 600; }")
        .arg(p.card.name(), p.panel.name(), p.textPrimary.name(), p.borderSubtle.name(), p.textSecondary.name()));
    updateGeometry();
}

QSize DataTableBox::sizeHint() const {
    return {QTableWidget::sizeHint().width(), horizontalHeader()->sizeHint().height()
            + std::min(rowCount(),10) * verticalHeader()->defaultSectionSize() + 2};
}

QSize DataTableBox::minimumSizeHint() const { return {0, sizeHint().height()}; }

namespace {

// Contiguous ASCII runs have a single baseline. Each non-ASCII code point has its own upright cell.
QStringList verticalRuns(const QString& label) {
    QStringList runs;
    QString ascii;
    for (char32_t ch : label.toStdU32String()) {
        if (ch < 128) { ascii += QChar(static_cast<ushort>(ch)); continue; }
        if (!ascii.isEmpty()) { runs.append(ascii); ascii.clear(); }
        runs.append(QString::fromUcs4(&ch, 1));
    }
    if (!ascii.isEmpty()) runs.append(ascii);
    return runs;
}

int runHeight(const QString& run, const QFontMetrics& metrics) {
    return (run.front().unicode() < 128 ? metrics.horizontalAdvance(run) : metrics.height()) + 1;
}

class VerticalResourceTabBar final : public QTabBar {
public:
    explicit VerticalResourceTabBar(QWidget* parent) : QTabBar(parent) {
        setExpanding(false);
        setMouseTracking(true);
        setFont(ds::uiFont());
    }
    void setThemeMode(ThemeMode mode) { mode_ = mode; update(); }
protected:
    QSize tabSizeHint(int index) const override {
        int h = ds::space::xl + (tabIcon(index).isNull() ? 0 : 20);
        for (const auto& run : verticalRuns(tabText(index))) h += runHeight(run,fontMetrics());
        return {36, h};
    }
    QSize minimumTabSizeHint(int index) const override { return tabSizeHint(index); }

    void paintEvent(QPaintEvent*) override {
        const auto pal = ds::palette(mode_);
        QPainter p(this);
        p.fillRect(rect(), pal.chrome);
        for (int i = 0; i < count(); ++i) {
            const QRect r = tabRect(i);
            p.save();
            p.setClipRect(r);
            const bool selected = currentIndex() == i;
            if (selected) {
                p.fillRect(r, pal.accentSubtle);
                p.fillRect(r.left(), r.top(), 3, r.height(), pal.focusRing);
            } else if (underMouse() && r.contains(mapFromGlobal(QCursor::pos()))) {
                p.fillRect(r, pal.hover);
            }
            int y = r.top() + ds::space::md;
            if (!tabIcon(i).isNull()) {
                tabIcon(i).paint(&p, QRect(r.center().x()-9,y,20,20), Qt::AlignCenter,
                                 isTabEnabled(i) ? QIcon::Normal : QIcon::Disabled);
                y += 20;
            }
            p.setPen(!isTabEnabled(i) ? pal.textDisabled : selected ? pal.accentText : pal.textSecondary);
            for (const auto& run : verticalRuns(tabText(i))) {
                const int h = runHeight(run, fontMetrics());
                if (run.front().unicode() < 128) {
                    p.save();
                    p.translate(r.center().x(), y + h / 2.0);
                    p.rotate(90);
                    p.drawText(QRectF(-h/2.0, -r.width()/2.0, h, r.width()), Qt::AlignCenter, run);
                    p.restore();
                } else {
                    p.drawText(QRect(r.left(),y,r.width(),h), Qt::AlignCenter, run);
                }
                y += h;
            }
            p.restore();
        }
    }
private:
    ThemeMode mode_ = ThemeMode::HorizonLight;
};

struct StatusBadge {
    CadIconId icon;
    QString label;
};

StatusBadge statusBadge(NavigatorItemDelegate::Status status) {
    using S = NavigatorItemDelegate::Status;
    using I = CadIconId;
    switch (status) {
    case S::Ok:         return {I::UiStatusOk, QStringLiteral("正常")};
    case S::RolledBack: return {I::UiStatusRollback, QStringLiteral("回滚")};
    case S::Suppressed: return {I::UiStatusSuppressed, QStringLiteral("抑制")};
    case S::Error:      return {I::UiStatusError, QStringLiteral("错误")};
    case S::Visible:    return {I::UiEye, QStringLiteral("显示")};
    case S::Hidden:     return {I::UiEyeOff, QStringLiteral("隐藏")};
    case S::Sheet:      return {I::UiDocDrawing, QStringLiteral("片体")};
    case S::Curve:      return {I::UiSketchCurves, QStringLiteral("曲线")};
    case S::Warning:    return {I::UiStatusWarning, QStringLiteral("警告")};
    case S::WorkPart:   return {I::UiDocPart, QStringLiteral("工作")};
    case S::Fixed:      return {I::UiOrthoLock, QStringLiteral("固定")};
    default:            return {I::UiInfo, {}};
    }
}

QRect eyeRect(const QRect& cell) {
    return {cell.left() + ds::space::xs, cell.center().y() - 7, 16, 16};
}

bool compactStatus(const QModelIndex& index) {
    return index.column() == 1 && index.data(NavigatorItemDelegate::StatusRole).toInt() != int(NavigatorItemDelegate::Status::None)
        && !index.data(Qt::DisplayRole).toString().isEmpty();
}

QRect compactStatusRect(const QRect& cell) {
    constexpr int size = 12;
    return {cell.right() - ds::space::xs - size + 1, cell.center().y() - size / 2 + 1, size, size};
}

} // namespace

ResourceTabWidget::ResourceTabWidget(QWidget* parent) : QTabWidget(parent) {
    setTabBar(new VerticalResourceTabBar(this));
    setTabPosition(West);
}

void ResourceTabWidget::setThemeMode(ThemeMode mode) {
    static_cast<VerticalResourceTabBar*>(tabBar())->setThemeMode(mode);
    const auto p = ds::palette(mode);
    setStyleSheet(QStringLiteral("QTabWidget::pane { background: %1; border: 1px solid %2; }")
                     .arg(p.panel.name(), p.borderSubtle.name()));
}

NavigatorItemDelegate::NavigatorItemDelegate(QObject* parent) : QStyledItemDelegate(parent) {}
void NavigatorItemDelegate::setThemeMode(ThemeMode mode) {
    mode_ = mode;
    if (auto* view = qobject_cast<QAbstractItemView*>(parent())) view->viewport()->update();
}

void NavigatorItemDelegate::paint(QPainter* painter, const QStyleOptionViewItem& option,
                                  const QModelIndex& index) const {
    QStyleOptionViewItem opt(option);
    initStyleOption(&opt,index);
    const auto pal = ds::palette(mode_);
    const auto status = static_cast<Status>(index.data(StatusRole).toInt());
    const auto badge = statusBadge(status);
    const bool eye = index.data(VisibilityToggleRole).toBool();
    const QVariant count = index.data(CountBadgeRole);
    const bool hasCount = count.isValid() && count.toInt() >= 0;
    const QString countText = QString::number(count.toInt());
    QStyle* style = opt.widget ? opt.widget->style() : QApplication::style();
    const QRect textRect = style->subElementRect(QStyle::SE_ItemViewItemText, &opt, opt.widget).adjusted(2,0,-2,0);
    const QString text = opt.text;
    const bool compact = compactStatus(index);
    const bool custom = eye || !badge.label.isEmpty() || hasCount;
    if (custom) opt.text.clear();
    style->drawControl(QStyle::CE_ItemViewItem, &opt, painter, opt.widget);
    painter->save();
    painter->setClipRect(option.rect, Qt::IntersectClip);
    painter->setRenderHint(QPainter::Antialiasing);
    const QFont caption = ds::numericFont(ds::type::caption, QFont::DemiBold);
    const QFontMetrics fm(caption);
    int x = textRect.left();
    int right = textRect.right();
    if (eye || !badge.label.isEmpty()) {
        const int glyphSize = eye && !compact ? 16 : 12;
        const int labelWidth = fm.horizontalAdvance(badge.label);
        const int badgeWidth = compact ? glyphSize : glyphSize + 3 + labelWidth;
        const bool leading = !compact && (text.isEmpty() || eye);
        const int left = compact ? compactStatusRect(option.rect).left()
            : leading ? option.rect.left() + ds::space::xs : right - badgeWidth + 1;
        const QRect glyphRect(left, option.rect.center().y() - glyphSize/2 + 1, glyphSize,glyphSize);
        const auto id = eye && !compact ? (status == Status::Hidden ? CadIconId::UiEyeOff : CadIconId::UiEye) : badge.icon;
        QPixmap icon = VectorIcons::pixmap(id, glyphSize, painter->device()->devicePixelRatioF(), pal.dark);
        if (eye && (opt.state & QStyle::State_MouseOver)) {
            QPainter tint(&icon);
            tint.setCompositionMode(QPainter::CompositionMode_SourceIn);
            tint.fillRect(icon.rect(),pal.accent);
        }
        painter->drawPixmap(glyphRect.topLeft(), icon);
        if (!compact) {
            painter->setFont(caption);
            painter->setPen(pal.textSecondary);
            painter->drawText(QRect(left+glyphSize+3, option.rect.top(), labelWidth, option.rect.height()),
                              Qt::AlignVCenter, badge.label);
        }
        if (leading) x = left + badgeWidth + ds::space::xs;
        else right = left - ds::space::xs;
    }
    if (custom) {
        const int countWidth = hasCount ? fm.horizontalAdvance(countText) + 10 : 0;
        const int room = std::max(0, right - x + 1 - (hasCount ? countWidth + 4 : 0));
        const QString shown = opt.fontMetrics.elidedText(text, compact ? Qt::ElideRight : opt.textElideMode, room);
        painter->setFont(opt.font);
        painter->setPen((opt.state & QStyle::State_Selected) ? pal.textPrimary : opt.palette.color(QPalette::Text));
        painter->drawText(QRect(x,option.rect.top(),room,option.rect.height()),Qt::AlignVCenter,shown);
        if (hasCount) {
            const QRectF pill(x + opt.fontMetrics.horizontalAdvance(shown) + 4, option.rect.center().y()-8,
                              countWidth, 17);
            painter->setBrush(pal.hover);
            painter->setPen(Qt::NoPen);
            painter->drawRoundedRect(pill,8,8);
            painter->setPen(pal.textSecondary);
            painter->setFont(caption);
            painter->drawText(pill,Qt::AlignCenter,countText);
        }
    }
    if (index.data(RollbackMarkerRole).toBool()) {
        const int bottom = opt.rect.bottom();
        const int rightEdge = opt.rect.right();
        painter->fillRect(opt.rect.left(), bottom-1, opt.rect.width(), 2, pal.focusRing);
        painter->setPen(Qt::NoPen);
        painter->setBrush(pal.focusRing);
        painter->drawPolygon(QPolygon{{rightEdge-6,bottom},{rightEdge,bottom-6},{rightEdge,bottom}});
    }
    painter->restore();
}

QSize NavigatorItemDelegate::sizeHint(const QStyleOptionViewItem& option, const QModelIndex& index) const {
    QSize hint = QStyledItemDelegate::sizeHint(option,index);
    const auto badge = statusBadge(static_cast<Status>(index.data(StatusRole).toInt()));
    const QFontMetrics fm(ds::uiFont(ds::type::caption,QFont::DemiBold));
    if (!badge.label.isEmpty()) hint.rwidth() += compactStatus(index) ? 12 + 2 * ds::space::xs
                                                                     : 20 + fm.horizontalAdvance(badge.label);
    const auto count = index.data(CountBadgeRole);
    if (count.isValid() && count.toInt() >= 0) hint.rwidth() += 14 + fm.horizontalAdvance(QString::number(count.toInt()));
    hint.setHeight(std::max(hint.height(),ds::size::compactH));
    return hint;
}

bool NavigatorItemDelegate::editorEvent(QEvent* event, QAbstractItemModel* model,
                                       const QStyleOptionViewItem& option, const QModelIndex& index) {
    if (event->type() == QEvent::MouseButtonRelease && index.data(VisibilityToggleRole).toBool()) {
        const auto* mouse = static_cast<QMouseEvent*>(event);
        const QRect target = compactStatus(index) ? compactStatusRect(option.rect) : eyeRect(option.rect);
        if (mouse->button() == Qt::LeftButton && target.contains(mouse->position().toPoint())) {
            emit visibilityToggleClicked(index);
            return true;
        }
    }
    return QStyledItemDelegate::editorEvent(event, model, option, index);
}

} // namespace ugnx::ui
