#include "ugnx/ui/measure_widgets.h"

#include "ugnx/ui/block_ui_panel.h"
#include "ugnx/ui/ui_design_tokens.h"
#include "ugnx/ui/vector_icons.h"
#include "ugnx/ui/viewport_3d.h"
#include <QApplication>
#include <QButtonGroup>
#include <QClipboard>
#include <QDateTime>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QPainter>
#include <QRegularExpression>
#include <QScreen>
#include <QScopedValueRollback>
#include <QSettings>
#include <QSignalBlocker>
#include <QStyle>
#include <QTimer>
#include <QToolButton>
#include <QVariantAnimation>
#include <algorithm>
#include <cmath>
#include <limits>

namespace ugnx::ui {
namespace {

struct Segment {
    const char* key;
    CadIconId icon;
    const char* caption;
    const char* tip;
};

constexpr Segment modes[] = {
    {"distance", CadIconId::SketchDimension, "距离", "测量距离"},
    {"angle", CadIconId::SyncAngularDim, "角度", "测量角度"},
    {"body", CadIconId::Block, "体积", "测量体 / 体积质量"},
    {"face", CadIconId::AnalyzeCurvature, "曲面", "测量面 / 曲面"},
    {"curve", CadIconId::CurveLineArc, "曲线", "测量曲线 / 边"},
    {"point", CadIconId::SketchPoint, "点位", "测量点 / 极值"}
};
constexpr Segment methods[] = {
    {"inferred", CadIconId::VcInferred, "智能推理", "智能推理：单击面取法向、单击边取方向、单击圆柱取轴线"},
    {"twoPoints", CadIconId::VcTwoPoints, "两点（起点 → 终点）", "两点：起点 → 终点"},
    {"pointFace", CadIconId::VcPointFace, "通过点与参考面", "点和面：过点取面法向 / 点到面垂向"},
    {"faceNormal", CadIconId::VcFaceNormal, "拾取点 UV 局部法向", "面法向：拾取点处局部法向（支持自由曲面）"},
    {"edgeAxis", CadIconId::VcEdgeAxis, "边切向 / 回转轴", "边切向 / 回转轴"},
    {"coordAxis", CadIconId::VcCoordAxis, "选择坐标轴", "坐标轴：±XC ±YC ±ZC"},
    {"components", CadIconId::VcComponents, "输入分量 I, J, K", "输入分量 I, J, K"}
};

QPixmap tintedGlyph(CadIconId id, int size, const QWidget* widget, bool dark, const QColor& color) {
    auto glyph = VectorIcons::pixmap(id, size, widget->devicePixelRatioF(), dark);
    QPainter tint(&glyph);
    tint.setCompositionMode(QPainter::CompositionMode_SourceIn);
    tint.fillRect(QRect(0,0,size,size), color);
    return glyph;
}

QHBoxLayout* compactRow(QWidget* holder, int spacing) {
    auto* row = new QHBoxLayout(holder);
    row->setContentsMargins(0,0,0,0);
    row->setSpacing(spacing);
    return row;
}

QVBoxLayout* compactStack(QWidget* holder, int spacing) {
    auto* stack = new QVBoxLayout(holder);
    stack->setContentsMargins(0,0,0,0);
    stack->setSpacing(spacing);
    return stack;
}

QToolButton* tool(QWidget* parent, const QString& tip, int width, int height) {
    auto* button = new QToolButton(parent);
    button->setFixedSize(width,height);
    button->setToolTip(tip);
    button->setAccessibleName(tip);
    button->setFocusPolicy(Qt::StrongFocus);
    button->setCursor(Qt::PointingHandCursor);
    button->setIconSize(QSize(16,16));
    return button;
}

QToolButton* segmentButton(QButtonGroup* group, QHBoxLayout* layout, int id, const QString& label, int w, int h) {
    auto* button = tool(layout->parentWidget(), label, w, h);
    button->setText(label);
    button->setCheckable(true);
    group->addButton(button, id);
    layout->addWidget(button);
    return button;
}

class FittedLabel final : public QLabel {
public:
    explicit FittedLabel(QWidget* parent) : QLabel(parent) {
        setTextFormat(Qt::PlainText);
        setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
    }
protected:
    void paintEvent(QPaintEvent* event) override {
        const auto box = contentsRect();
        const int naturalWidth = fontMetrics().horizontalAdvance(text());
        if (naturalWidth <= box.width()) {
            QLabel::paintEvent(event);
            return;
        }
        QFrame::paintEvent(event);
        QPainter p(this);
        p.setPen(palette().color(foregroundRole()));
        p.translate(box.topLeft());
        p.scale(qreal(box.width())/naturalWidth,1);
        p.drawText(QRect(0,0,naturalWidth,box.height()),Qt::AlignVCenter,text());
    }
};

class ModeButton final : public QToolButton {
public:
    ModeButton(int index, const qreal& position, QWidget* parent)
        : QToolButton(parent), iconId_(modes[index].icon), index_(index), position_(position) {
        const auto& segment = modes[index];
        setObjectName(QStringLiteral("NxMeasureModeBtn_") + QLatin1String(segment.key));
        setText(QString::fromUtf8(segment.caption));
        setAccessibleName(text());
        setCheckable(true);
        setFocusPolicy(Qt::StrongFocus);
        setCursor(Qt::PointingHandCursor);
        setFixedHeight(48);
        setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Fixed);
        setAttribute(Qt::WA_Hover);
        setStyleSheet(QStringLiteral("QToolButton { background:transparent; border:none; padding:0; }"));
    }
    void setThemeMode(ThemeMode theme) {
        palette_ = ds::palette(theme);
        update();
    }
protected:
    void paintEvent(QPaintEvent*) override {
        QPainter p(this);
        p.setRenderHint(QPainter::Antialiasing);
        p.setPen(Qt::NoPen);
        const bool overPill = std::abs(position_-index_) <= .5;
        if (underMouse() && !overPill && !isChecked() && isEnabled()) {
            p.setBrush(palette_.hover);
            p.drawRoundedRect(rect(),6,6);
        }
        const QColor ink = !isEnabled() ? palette_.textDisabled : overPill ? palette_.textOnAccent : palette_.textSecondary;
        p.setFont(ds::uiFont(8.5));
        const bool captionFits = p.fontMetrics().horizontalAdvance(text()) <= width();
        p.drawPixmap((width()-18)/2, captionFits ? 6 : 15, tintedGlyph(iconId_,18,this,palette_.dark,ink));
        if (captionFits) {
            p.setPen(ink);
            p.drawText(QRect(0,27,width(),15), Qt::AlignCenter, text());
        }
        if (hasFocus()) {
            p.setPen(QPen(palette_.focusRing,2));
            p.setBrush(Qt::NoBrush);
            p.drawRoundedRect(rect().adjusted(1,1,-1,-1),5,5);
        }
    }
private:
    CadIconId iconId_;
    int index_;
    const qreal& position_;
    ds::UiPalette palette_ = ds::palette(ThemeMode::HorizonLight);
};

int arrowDirection(QEvent* event) {
    if (event->type() != QEvent::KeyPress) return 0;
    const auto* key = static_cast<QKeyEvent*>(event);
    if (key->modifiers() != Qt::NoModifier) return 0;
    return key->key() == Qt::Key_Left ? -1 : key->key() == Qt::Key_Right ? 1 : 0;
}

QString vectorText(const Vec3& v, int precision) {
    const auto part = [precision](double value) {
        const auto text = QString::number(value,'f',precision);
        return text.startsWith(QLatin1Char('-')) && text.toDouble() == 0 ? text.mid(1) : text;
    };
    return QStringLiteral("( %1 , %2 , %3 )").arg(part(v.x),part(v.y),part(v.z));
}

} // namespace

MeasureModeSelector::MeasureModeSelector(QWidget* parent) : QWidget(parent),
    buttons_(new QButtonGroup(this)), slide_(new QVariantAnimation(this)) {
    setObjectName(QStringLiteral("NxMeasureModeSelector"));
    setFixedHeight(48);
    auto* row = compactRow(this,2);
    for (int i = 0; i < int(std::size(modes)); ++i) {
        auto* button = new ModeButton(i,position_,this);
        const auto sequence = QStringLiteral("Alt+%1").arg(i+1);
        button->setToolTip(QStringLiteral("%1 (%2)").arg(QString::fromUtf8(modes[i].tip),sequence));
        buttons_->addButton(button,i);
        row->addWidget(button,1);
        button->installEventFilter(this);
    }
    buttons_->button(0)->setChecked(true);
    setFocusProxy(buttons_->button(0));
    connect(buttons_,&QButtonGroup::idClicked,this,[this](int id) { setMode(static_cast<MeasureMode>(id)); });
    slide_->setDuration(ds::motion::hoverMs);
    slide_->setEasingCurve(QEasingCurve::InOutCubic);
    connect(slide_,&QVariantAnimation::valueChanged,this,[this](const QVariant& value) {
        position_ = value.toReal();
        update();
    });
}

void MeasureModeSelector::setMode(MeasureMode mode) {
    auto* button = buttons_->button(static_cast<int>(mode));
    if (!button || mode == mode_) return;
    mode_ = mode;
    button->setChecked(true);
    setFocusProxy(button);
    slide_->stop();
    slide_->setStartValue(position_);
    slide_->setEndValue(qreal(static_cast<int>(mode)));
    slide_->start();
    emit modeChanged(mode);
}

void MeasureModeSelector::setThemeMode(ThemeMode theme) {
    theme_ = theme;
    for (auto* button : buttons_->buttons()) static_cast<ModeButton*>(button)->setThemeMode(theme);
    update();
}

void MeasureModeSelector::paintEvent(QPaintEvent*) {
    const int i = int(position_);
    const QRect a = buttons_->button(i)->geometry();
    const QRect b = buttons_->button(std::min(i+1,5))->geometry();
    const qreal t = position_-i;
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    p.setPen(Qt::NoPen);
    p.setBrush(ds::palette(theme_).accent);
    p.drawRoundedRect(QRectF(a.x()+(b.x()-a.x())*t,0,a.width()+(b.width()-a.width())*t,48),6,6);
}

bool MeasureModeSelector::eventFilter(QObject* watched, QEvent* event) {
    if (const int direction = arrowDirection(event)) {
        const int next = (buttons_->id(qobject_cast<QAbstractButton*>(watched)) + direction + 6) % 6;
        buttons_->button(next)->setFocus(Qt::TabFocusReason);
        setMode(static_cast<MeasureMode>(next));
        return true;
    }
    return QWidget::eventFilter(watched,event);
}

VectorConstructorWidget::VectorConstructorWidget(BlockUiDialogPanel* host, const QString& key,
    const QString& title, int ownerColorIndex) : QFrame(host), host_(host), key_(key), title_(title),
    ownerColorIndex_(ownerColorIndex), methods_(new QButtonGroup(this)), axes_(new QButtonGroup(this)),
    systems_(new QButtonGroup(this)), subModes_(new QButtonGroup(this)),
    advanceTimer_(new QTimer(this)), flashTimer_(new QTimer(this)) {
    setObjectName(QStringLiteral("NxVectorConstructor_") + key);
    setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Fixed);
    auto* stack = compactStack(this,0);
    summary_ = new QWidget(this);
    summary_->setFixedHeight(28);
    summary_->setCursor(Qt::PointingHandCursor);
    summary_->installEventFilter(this);
    stack->addWidget(summary_);
    auto* summaryRow = compactRow(summary_,4);
    summaryStripe_ = new QFrame(summary_);
    summaryStripe_->setFixedSize(3,16);
    summaryRow->addWidget(summaryStripe_);
    methodIcon_ = new QLabel(summary_);
    methodIcon_->setFixedSize(16,16);
    summaryRow->addWidget(methodIcon_);
    summaryText_ = new ElidedLabel({},summary_);
    summaryRow->addWidget(summaryText_,1);
    const QString reverseTip = QStringLiteral("反向 (Alt+R / 视口双击矢量箭头)");
    summaryReverse_ = tool(summary_,reverseTip,28,26);
    summaryRow->addWidget(summaryReverse_);
    edit_ = tool(summary_,QStringLiteral("编辑矢量"),28,26);
    edit_->setText(QStringLiteral("✎"));
    summaryRow->addWidget(edit_);
    connect(edit_,&QToolButton::clicked,this,[this] {
        setExpanded(true);
        emit expandRequested(key_);
    });

    editor_ = new QWidget(this);
    editor_->hide();
    stack->addWidget(editor_);
    auto* editorStack = compactStack(editor_,3);
    auto* methodStrip = new QWidget(editor_);
    methodStrip->setFixedHeight(28);
    editorStack->addWidget(methodStrip);
    auto* strip = compactRow(methodStrip,0);
    strip->setContentsMargins(0,0,3,0);
    for (int i = 0; i < int(std::size(methods)); ++i) {
        auto* button = tool(methodStrip,QString::fromUtf8(methods[i].tip),32,28);
        button->setMinimumWidth(30);
        button->setMaximumWidth(QWIDGETSIZE_MAX);
        button->setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Fixed);
        button->setObjectName(QStringLiteral("NxVcMethodBtn_") + QLatin1String(methods[i].key));
        button->setCheckable(true);
        methods_->addButton(button,i);
        button->installEventFilter(this);
        if (i) strip->addSpacing(2);
        strip->addWidget(button,1);
    }
    strip->addSpacing(3);
    auto* separator = new QFrame(methodStrip);
    separator->setObjectName(QStringLiteral("NxVcSeparator"));
    separator->setFixedSize(1,18);
    strip->addWidget(separator);
    strip->addSpacing(4);
    reverse_ = tool(methodStrip,reverseTip,36,28);
    reverse_->setObjectName(QStringLiteral("NxVcReverse"));
    strip->addWidget(reverse_);
    for (auto* reverse : {reverse_,summaryReverse_}) {
        reverse->setCheckable(true);
        reverse->setProperty("reverse",true);
        connect(reverse,&QToolButton::clicked,this,&VectorConstructorWidget::toggleReversed);
    }
    connect(methods_,&QButtonGroup::idClicked,this,[this](int id) { setMethod(static_cast<VectorMethod>(id)); });

    auto* descriptionRow = new QWidget(editor_);
    descriptionRow->setFixedHeight(18);
    editorStack->addWidget(descriptionRow);
    auto* desc = compactRow(descriptionRow,4);
    description_ = new FittedLabel(descriptionRow);
    description_->setFont(ds::uiFont(8.5));
    desc->addWidget(description_,1);
    csysStrip_ = new QWidget(descriptionRow);
    desc->addWidget(csysStrip_);
    auto* csysRow = compactRow(csysStrip_,0);
    segmentButton(systems_,csysRow,0,QStringLiteral("WCS"),38,18)->setChecked(true);
    segmentButton(systems_,csysRow,1,QStringLiteral("ABS"),38,18);
    connect(systems_,&QButtonGroup::idClicked,this,[this](int id) { setCsys(static_cast<VcCsys>(id)); });

    for (auto*& page : pages_) {
        page = new QWidget(editor_);
        page->hide();
        compactStack(page,2);
        editorStack->addWidget(page);
    }
    using M = VectorMethod;
    using F = SelectionFilterKind;
    using K = SubshapeKind;
    auto addPick = [&](M method, const char* suffix, const QString& prompt, K kind, F filter) {
        const auto index = static_cast<int>(method);
        const QString subKey = key + QLatin1Char('.') + QLatin1String(suffix);
        auto* col = host->addCollector(static_cast<QVBoxLayout*>(pages_[index]->layout()), subKey,
                                       prompt, kind, false, SlotRole::Construct, 2);
        host->setCollectorOwnerStripe(subKey, ownerColorIndex);
        host->setCuePrefixForCollector(subKey, title + QStringLiteral(" · "));
        host->setCollectorSelectionFilter(subKey, filter);
        collectors_[index].append(col);
        connect(col,&SelectionCollectorWidget::selectionModified,this,[this] { emit inputsChanged(key_); });
    };
    addPick(M::Inferred,"ref",QStringLiteral("矢量参考对象"),K::Face,F::NoFilter);
    addPick(M::TwoPoints,"p1",QStringLiteral("起点"),K::Vertex,F::VertexPoint);
    addPick(M::TwoPoints,"p2",QStringLiteral("终点"),K::Vertex,F::VertexPoint);
    addPick(M::PointAndFace,"pt",QStringLiteral("通过点"),K::Vertex,F::VertexPoint);
    addPick(M::PointAndFace,"face",QStringLiteral("参考面"),K::Face,F::FaceOnly);
    addPick(M::FaceNormal,"normFace",QStringLiteral("平面或曲面"),K::Face,F::FaceOnly);
    addPick(M::EdgeOrAxis,"edgeAxis",QStringLiteral("边或回转面"),K::Edge,F::NoFilter);

    auto inputRow = [&](M method, int spacing) {
        auto* page = pages_[static_cast<int>(method)];
        auto* holder = new QWidget(page);
        page->layout()->addWidget(holder);
        return compactRow(holder,spacing);
    };
    auto* pointFace = inputRow(M::PointAndFace,2);
    segmentButton(subModes_,pointFace,0,QStringLiteral("面法向"),70,22)->setChecked(true);
    segmentButton(subModes_,pointFace,1,QStringLiteral("点到面垂向"),70,22);
    pointFace->addStretch();
    connect(subModes_,&QButtonGroup::idClicked,this,[this] { emit inputsChanged(key_); });

    auto* axisRow = inputRow(M::CoordAxis,2);
    for (int i = 0; i < 6; ++i) segmentButton(axes_,axisRow,i,{},44,24);
    axisRow->addStretch();
    axes_->button(4)->setChecked(true);
    updateAxisLabels();
    connect(axes_,&QButtonGroup::idClicked,this,[this] { emit inputsChanged(key_); });
    auto* ijk = inputRow(M::Components,4);
    for (int i = 0; i < 3; ++i) {
        const QString name(QChar(u'I'+i));
        auto* label = new QLabel(name,ijk->parentWidget());
        label->setFixedWidth(10);
        ijk->addWidget(label);
        auto* field = new ExpressionSpinEdit(ijk->parentWidget());
        components_[i] = field;
        field->setProperty("vectorComponent",true);
        field->setAccessibleName(name);
        field->setMode(ExpressionSpinEdit::Mode::Numeric);
        field->setExpressionContext(host_->exprs_);
        field->setMinimumWidth(60);
        field->setSizePolicy(QSizePolicy::Ignored,QSizePolicy::Fixed);
        field->setText(i == 2 ? QStringLiteral("1") : QStringLiteral("0"));
        label->setBuddy(field);
        ijk->addWidget(field,1);
        connect(field,&QLineEdit::editingFinished,this,[this] {
            emit inputsChanged(key_);
            if (method() != VectorMethod::Components || !result_.valid) return;
            // Write back the controller's normalized input direction, before reversal.
            const Vec3 dir = result_.reversed ? -result_.dir : result_.dir;
            const double parts[] = {dir.x,dir.y,dir.z};
            for (int j = 0; j < 3; ++j) components_[j]->setText(QString::number(parts[j],'f',4));
        });
    }

    auto* resultRow = new QWidget(editor_);
    resultRow->setFixedHeight(20);
    editorStack->addWidget(resultRow);
    auto* resultLayout = compactRow(resultRow,3);
    readout_ = new FittedLabel(resultRow);
    readout_->setFont(ds::numericFont(8.5));
    resultLayout->addWidget(readout_,1);
    reversedBadge_ = new QLabel(QStringLiteral("已反向"),resultRow);
    resultLayout->addWidget(reversedBadge_);
    status_ = new QLabel(resultRow);
    status_->setFixedSize(16,16);
    resultLayout->addWidget(status_);

    advanceTimer_->setSingleShot(true);
    connect(advanceTimer_,&QTimer::timeout,this,[this] {
        if (expanded_ && result_.valid && isVisibleTo(host_)) host_->advanceFromVector(this);
    });
    flashTimer_->setSingleShot(true);
    connect(flashTimer_,&QTimer::timeout,this,&VectorConstructorWidget::updateResultDisplay);
    if (key == QStringLiteral("face.draftVec") || key == QStringLiteral("point.dirVec"))
        result_.method = M::CoordAxis;
    settingsKey_ = QStringLiteral("measure/vc/%1/method").arg(key);
    const int saved = QSettings().value(settingsKey_,static_cast<int>(method())).toInt();
    if (methods_->button(saved)) result_.method = static_cast<VectorMethod>(saved);
    methods_->button(static_cast<int>(method()))->setChecked(true);
    updateVisibility();
    setThemeMode(host_->mode_);
    host_->constructors_[key] = this;
    host_->constructorOrder_.append(this);
}

VectorConstructorWidget::~VectorConstructorWidget() {
    // Directly constructed editors can be destroyed while their panel is still in use.
    if (!host_) return;
    host_->constructorOrder_.removeOne(this);
    host_->constructors_.remove(key_);
    host_->fieldRows_.remove(key_);
    for (const auto& group : collectors_) {
        for (auto* col : group) {
            if (host_->activeCollector_ == col) host_->activeCollector_ = nullptr;
            std::erase(host_->collectorOrder_,col);
            host_->collectors_.remove(col->slotKey());
            host_->fieldRows_.remove(col->slotKey());
        }
    }
    host_->updateVisibleCollector();
    host_->emitDualSlotState();
}

void VectorConstructorWidget::setDefaultMethodSettingsKey(const QString& key) {
    settingsKey_ = key;
    if (key.isEmpty()) return;
    const int saved = QSettings().value(key,static_cast<int>(method())).toInt();
    if (methods_->button(saved)) setMethod(static_cast<VectorMethod>(saved));
}

void VectorConstructorWidget::updateVisibility() {
    QScopedValueRollback change(host_->changingVisibility_,true);
    const int current = static_cast<int>(method());
    // Change the entire subtree before exposing its new active slot to the controller.
    for (int i = 0; i < int(pages_.size()); ++i) {
        const bool visible = expanded_ && i == current;
        pages_[i]->setVisible(visible);
        for (auto* col : collectors_[i]) col->setVisible(visible);
    }
    csysStrip_->setVisible(method() == VectorMethod::CoordAxis);
    editor_->setVisible(expanded_);
    summary_->setVisible(!expanded_);
    updateGeometry();
}

void VectorConstructorWidget::activateInput() {
    const auto& slotsForMethod = collectors_[static_cast<int>(method())];
    if (expanded_ && !slotsForMethod.isEmpty()) {
        for (auto* col : slotsForMethod) {
            if (col->selectedRefs().empty()) {
                host_->activateCollector(col->slotKey());
                return;
            }
        }
        host_->activateCollector(slotsForMethod.first()->slotKey());
    } else {
        host_->updateVisibleCollector();
    }
}

void VectorConstructorWidget::showEditor(bool expanded) {
    advanceTimer_->stop();
    expanded_ = expanded;
    updateVisibility();
}

void VectorConstructorWidget::setExpanded(bool on) {
    if (expanded_ == on) return;
    if (on) {
        for (auto* other : host_->constructorOrder_) {
            if (other != this && other->expanded_) other->showEditor(false);
        }
    }
    showEditor(on);
    activateInput();
    host_->emitDualSlotState();
    if (on && (method() == VectorMethod::CoordAxis || method() == VectorMethod::Components))
        emit inputsChanged(key_);
}

void VectorConstructorWidget::setMethod(VectorMethod method) {
    const int index = static_cast<int>(method);
    if (!methods_->button(index) || method == this->method()) return;
    advanceTimer_->stop();
    flashTimer_->stop();
    const bool wasReversed = result_.reversed;
    for (const auto& group : collectors_) {
        for (auto* col : group) {
            const QSignalBlocker blocker(col);
            col->clearRefs();
        }
    }
    result_ = {};
    result_.method = method;
    methods_->button(index)->setChecked(true);
    if (!settingsKey_.isEmpty()) QSettings().setValue(settingsKey_,index);
    updateVisibility();
    updateResultDisplay();
    activateInput();
    host_->emitDualSlotState();
    if (wasReversed) emit reversedChanged(key_,false);
    emit methodChanged(key_,method);
    emit inputsChanged(key_);
}

void VectorConstructorWidget::setResult(const VectorResult& result) {
    const bool newlyDefined = !result_.valid && result.valid;
    const auto selectedMethod = method();
    result_ = result;
    result_.method = selectedMethod;
    if (!result_.valid) {
        advanceTimer_->stop();
        flashTimer_->stop();
    } else if (newlyDefined && expanded_) {
        advanceTimer_->start(150);
        flashTimer_->start(400);
    }
    updateResultDisplay();
    host_->refreshCue();
}

void VectorConstructorWidget::toggleReversed() { setReversed(!result_.reversed); }

void VectorConstructorWidget::setReversed(bool on) {
    if (!result_.valid || result_.reversed == on) return;
    result_.reversed = on;
    result_.dir = -result_.dir;
    updateResultDisplay();
    emit reversedChanged(key_,on);
}

void VectorConstructorWidget::setCsys(VcCsys csys) {
    if (csys_ == csys || !systems_->button(static_cast<int>(csys))) return;
    csys_ = csys;
    systems_->button(static_cast<int>(csys))->setChecked(true);
    updateAxisLabels();
    emit inputsChanged(key_);
}

void VectorConstructorWidget::updateAxisLabels() {
    for (int i = 0; i < 6; ++i) {
        QString axis = i%2 ? QStringLiteral("-") : QStringLiteral("+");
        axis += QChar(u'X' + i/2);
        if (csys_ == VcCsys::WCS) axis += QLatin1Char('C');
        axes_->button(i)->setText(axis);
        axes_->button(i)->setAccessibleName(axis);
        axes_->button(i)->setToolTip(axis);
    }
}

int VectorConstructorWidget::coordAxisIndex() const { return axes_->checkedId(); }
PointFaceSubMode VectorConstructorWidget::pointFaceSubMode() const {
    return static_cast<PointFaceSubMode>(subModes_->checkedId());
}

QStringList VectorConstructorWidget::subCollectorKeys() const {
    QStringList keys;
    for (auto* col : collectors_[static_cast<int>(method())])
        if (host_->isCollectorLogicallyVisible(col)) keys.append(col->slotKey());
    return keys;
}

Vec3 VectorConstructorWidget::componentsIJK() const {
    const auto invalid = std::numeric_limits<double>::quiet_NaN();
    return {components_[0]->evaluatedValue().value_or(invalid), components_[1]->evaluatedValue().value_or(invalid),
            components_[2]->evaluatedValue().value_or(invalid)};
}

bool VectorConstructorWidget::eventFilter(QObject* watched, QEvent* event) {
    if (watched == summary_ && event->type() == QEvent::MouseButtonRelease &&
        static_cast<QMouseEvent*>(event)->button() == Qt::LeftButton) {
        setExpanded(true);
        emit expandRequested(key_);
        return true;
    }
    if (const int direction = arrowDirection(event)) {
        const int id = methods_->id(qobject_cast<QAbstractButton*>(watched));
        if (id >= 0) {
            const int next = (id+direction+7)%7;
            methods_->button(next)->setFocus(Qt::TabFocusReason);
            setMethod(static_cast<VectorMethod>(next));
            return true;
        }
    }
    return QFrame::eventFilter(watched,event);
}

void VectorConstructorWidget::setThemeMode(ThemeMode theme) {
    theme_ = theme;
    const auto p = ds::palette(theme);
    setStyleSheet(QStringLiteral(
        "QToolButton { padding:0; margin:0; min-height:0; background:transparent; color:%1; border:1px solid %2;"
        " border-radius:3px; font-size:8pt; } QToolButton:hover { background:%3; }"
        "QToolButton:checked { color:%4; border-color:%4; background:%5; } QToolButton:focus { border-color:%6; }"
        "QToolButton[reverse=true]:checked { color:%7; background:%8; border-color:%7; }"
        "QFrame#NxVcSeparator { background:%2; border:none; }")
        .arg(p.textSecondary.name(),p.borderSubtle.name(),p.hover.name(),p.accentText.name(),p.accentSubtle.name(),
             p.focusRing.name(),p.warning.name(),p.warningBg.name()));
    const auto owner = ownerColorIndex_ == 0 ? p.slot1 : ownerColorIndex_ == 1 ? p.slot2 : p.warning;
    summaryStripe_->setStyleSheet(QStringLiteral("background:%1; border:none").arg(owner.name()));
    description_->setStyleSheet(QStringLiteral("color:%1").arg(p.textSecondary.name()));
    reversedBadge_->setStyleSheet(QStringLiteral("color:%1; background:%2; border-radius:9px; padding:0 4px; font-size:8pt")
                                 .arg(p.warning.name(),p.warningBg.name()));
    for (int i = 0; i < int(std::size(methods)); ++i) {
        QIcon icon(VectorIcons::pixmap(methods[i].icon,16,devicePixelRatioF(),p.dark));
        icon.addPixmap(tintedGlyph(methods[i].icon,16,this,p.dark,p.accentText),QIcon::Normal,QIcon::On);
        methods_->button(i)->setIcon(icon);
    }
    for (auto* button : {reverse_,summaryReverse_}) button->setIcon(VectorIcons::icon(CadIconId::VcReverse,p.dark));
    updateResultDisplay();
}

void VectorConstructorWidget::updateResultDisplay() {
    const auto p = ds::palette(theme_);
    const auto& segment = methods[static_cast<int>(method())];
    QString description = QString::fromUtf8(segment.caption);
    if (method() == VectorMethod::Inferred && !result_.inferredAsZh.isEmpty())
        description = QStringLiteral("推断为：") + result_.inferredAsZh;
    description_->setText(description);
    const QString value = result_.valid ? QStringLiteral("v = ") + vectorText(result_.dir,4) :
        result_.errorZh.isEmpty() ? QStringLiteral("v = ( — , — , — )") : result_.errorZh;
    readout_->setText(value);
    readout_->setToolTip(value);
    const auto color = result_.valid ? p.textPrimary : p.error;
    readout_->setStyleSheet(QStringLiteral("color:%1; background:%2").arg(color.name(),
                            flashTimer_->isActive() ? p.successBg.name() : QStringLiteral("transparent")));
    reversedBadge_->setVisible(result_.reversed);
    for (auto* button : {reverse_,summaryReverse_}) {
        button->setEnabled(result_.valid);
        button->setChecked(result_.reversed);
    }
    status_->setPixmap(VectorIcons::pixmap(result_.valid ? CadIconId::UiStatusOk : CadIconId::UiStatusWarning,
                                           16,devicePixelRatioF(),p.dark));
    methodIcon_->setPixmap(VectorIcons::pixmap(segment.icon,16,devicePixelRatioF(),p.dark));
    const QString summary = title_ + QStringLiteral(" · ") + (result_.valid ?
        QString::fromUtf8(segment.caption).section(QStringLiteral("（"),0,0) + QStringLiteral(" · ") + vectorText(result_.dir,3)
        : QStringLiteral("未定义"));
    summaryText_->setFullText(summary);
    summary_->setToolTip(summary);
    summaryText_->setStyleSheet(QStringLiteral("color:%1").arg((result_.valid ? p.textPrimary : p.textTertiary).name()));
    const bool invalidComponents = method() == VectorMethod::Components && !result_.valid && !result_.errorZh.isEmpty();
    for (auto* field : components_) field->setStyleSheet(invalidComponents ?
        QStringLiteral("QLineEdit { border:1px solid %1 }").arg(p.error.name()) : QString{});
}

MeasureReadoutCard::MeasureReadoutCard(QWidget* parent) : QFrame(parent), flash_(new QVariantAnimation(this)) {
    setObjectName(QStringLiteral("NxMeasureReadoutCard"));
    setSizePolicy(QSizePolicy::Expanding,QSizePolicy::Fixed);
    setFixedHeight(52);
    flash_->setDuration(ds::motion::flashMs);
    flash_->setStartValue(1.0);
    flash_->setEndValue(0.0);
    connect(flash_,&QVariantAnimation::valueChanged,this,[this] { update(); });
    connect(flash_,&QVariantAnimation::finished,this,[this] {
        fadingApproximate_ = false;
        fadingBadge_.clear();
    });
}

void MeasureReadoutCard::setThemeMode(ThemeMode theme) { theme_ = theme; update(); }
void MeasureReadoutCard::setTitle(const QString& title) { title_ = title; updateLayout(); }
void MeasureReadoutCard::setSlotAccentIndex(int index) { slotIndex_ = index; update(); }
void MeasureReadoutCard::setStatusBadge(const QString& text) { badge_ = text; updateLayout(); }

void MeasureReadoutCard::setValueText(const QString& numberPart, const QString& unitPart, bool approximate) {
    const bool becameExact = approximate_ && !approximate && !numberPart.isEmpty();
    emptyHint_.clear();
    number_ = numberPart;
    unit_ = unitPart;
    approximate_ = approximate;
    if (becameExact) {
        fadingApproximate_ = true;
        fadingBadge_ = badge_;
        badge_.clear();
        flashExactTransition();
    } else if (approximate_) {
        fadingApproximate_ = false;
        fadingBadge_.clear();
        flash_->stop();
    }
    updateLayout();
}

void MeasureReadoutCard::setEmptyState(const QString& hintText) {
    number_.clear();
    unit_.clear();
    badge_.clear();
    emptyHint_ = hintText;
    secondary_.clear();
    fadingBadge_.clear();
    fadingApproximate_ = false;
    approximate_ = warning_ = false;
    flash_->stop();
    updateLayout();
}

void MeasureReadoutCard::setSecondaryText(const QString& text, bool warning) {
    emptyHint_.clear();
    secondary_ = text;
    warning_ = warning;
    updateLayout();
}

void MeasureReadoutCard::flashExactTransition() {
    flash_->stop();
    flash_->start();
}

void MeasureReadoutCard::updateLayout() {
    const QString prefix = approximate_ ? QStringLiteral("≈ ") : QString{};
    const int budget = std::max(0,width()-20);
    const qreal unitWidth = unit_.isEmpty() ? 0 : 5 + QFontMetricsF(ds::uiFont(10),this).horizontalAdvance(unit_);
    wrapUnit_ = false;
    for (int size : {18,16,14,12}) {
        valueSize_ = size;
        const auto fm = QFontMetricsF(ds::numericFont(size,QFont::DemiBold),this);
        if (fm.horizontalAdvance(prefix+number_) + unitWidth <= budget) break;
        if (size == 12) wrapUnit_ = !unit_.isEmpty();
    }
    setFixedHeight(secondary_.isEmpty() && emptyHint_.isEmpty() && !wrapUnit_ ? 52 : 68);
    setAccessibleName(title_);
    setAccessibleDescription(QStringList{prefix+number_,unit_,secondary_,emptyHint_,badge_}.join(QLatin1Char(' ')).simplified());
    update();
}

void MeasureReadoutCard::resizeEvent(QResizeEvent* event) {
    QFrame::resizeEvent(event);
    if (event->size().width() != event->oldSize().width()) updateLayout();
}

void MeasureReadoutCard::paintEvent(QPaintEvent*) {
    const auto pal = ds::palette(theme_);
    QPainter p(this);
    p.setRenderHint(QPainter::Antialiasing);
    const QRectF card = QRectF(rect()).adjusted(.5,.5,-.5,-.5);
    p.setBrush(pal.card);
    p.setPen(QPen(pal.borderSubtle,1));
    p.drawRoundedRect(card,6,6);
    if (flash_->state() == QAbstractAnimation::Running) {
        QColor tint = pal.accentSubtle;
        tint.setAlphaF(flash_->currentValue().toDouble());
        p.setPen(Qt::NoPen);
        p.setBrush(tint);
        p.drawRoundedRect(card.adjusted(1,1,-1,-1),5,5);
    }
    const auto accent = slotIndex_ == 0 ? pal.slot1 : slotIndex_ == 1 ? pal.slot2 : pal.warning;
    p.fillRect(3,6,3,height()-12,accent);
    const qreal width = std::max(1,this->width()-20);
    // Fit a complete line even for pasted high-precision values or high-DPI font fallback.
    const auto textLine = [&](const QRectF& box, const QString& text, const QColor& ink, const QFont& font) {
        if (text.isEmpty() || box.width() <= 0) return;
        p.save();
        p.setFont(font);
        const QFontMetricsF fm(font,this);
        p.translate(box.left(), box.center().y());
        p.scale(std::min<qreal>(1,box.width()/std::max<qreal>(1,fm.horizontalAdvance(text))),
                std::min<qreal>(1,box.height()/fm.height()));
        p.setPen(ink);
        p.drawText(QPointF(0,(fm.ascent()-fm.descent())/2),text);
        p.restore();
    };
    const QFont caption = ds::uiFont(8.5);
    qreal titleWidth = width;
    const qreal fade = flash_->state() == QAbstractAnimation::Running ?
        std::max<qreal>(0,1-qreal(flash_->currentTime())/ds::motion::popupMs) : 0;
    const QString badge = badge_.isEmpty() && fade > 0 ? fadingBadge_ : badge_;
    if (!badge.isEmpty()) {
        const qreal badgeW = std::min(width*.60,QFontMetricsF(caption,this).horizontalAdvance(badge)+12);
        const QRectF chip(this->width()-10-badgeW,4,badgeW,16);
        p.save();
        if (badge_.isEmpty()) p.setOpacity(fade);
        p.setPen(Qt::NoPen);
        p.setBrush(pal.infoBg);
        p.drawRoundedRect(chip,8,8);
        textLine(chip.adjusted(6,0,-6,0),badge,pal.info,caption);
        p.restore();
        titleWidth -= badgeW+4;
    }
    textLine(QRectF(10,4,titleWidth,16),title_,pal.textSecondary,caption);
    const QFont mainFont = ds::numericFont(valueSize_,QFont::DemiBold);
    const QFont unitFont = ds::uiFont(10);
    const QFontMetricsF fm(mainFont,this);
    const qreal prefixOpacity = approximate_ ? 1 : fadingApproximate_ ? fade : 0;
    const QString prefix = prefixOpacity > 0 ? QStringLiteral("≈ ") : QString{};
    const QString number = number_.isEmpty() ? QStringLiteral("—") : number_;
    const qreal prefixWidth = fm.horizontalAdvance(prefix)*prefixOpacity;
    const qreal numberWidth = fm.horizontalAdvance(number);
    const qreal unitWidth = unit_.isEmpty() || wrapUnit_ ? 0 : 5+QFontMetricsF(unitFont,this).horizontalAdvance(unit_);
    p.save();
    p.translate(10,35);
    p.scale(std::min<qreal>(1,width/std::max<qreal>(1,prefixWidth+numberWidth+unitWidth)),
            std::min<qreal>(1,30/fm.height()));
    const qreal baseline = (fm.ascent()-fm.descent())/2;
    p.setFont(mainFont);
    p.setPen(pal.textTertiary);
    p.setOpacity(prefixOpacity);
    p.drawText(QPointF(0,baseline),prefix);
    p.setOpacity(1);
    p.setPen(number_.isEmpty() ? pal.textDisabled : approximate_ ? pal.textSecondary : pal.textPrimary);
    p.drawText(QPointF(prefixWidth,baseline),number);
    if (unitWidth > 0) {
        p.setFont(unitFont);
        p.setPen(pal.textSecondary);
        p.drawText(QPointF(prefixWidth+numberWidth+5,baseline),unit_);
    }
    p.restore();
    QString secondary = emptyHint_.isEmpty() ? secondary_ : emptyHint_;
    if (wrapUnit_) secondary = secondary.isEmpty() ? unit_ : unit_ + QStringLiteral(" · ") + secondary;
    textLine(QRectF(10,49,width,16),secondary,warning_ ? pal.warning : pal.info,ds::uiFont(8));
}

void MeasureReadoutCard::mouseDoubleClickEvent(QMouseEvent* event) {
    if (event->button() == Qt::LeftButton && !number_.isEmpty()) {
        const QString text = unit_.isEmpty() ? number_ : number_ + QLatin1Char(' ') + unit_;
        QApplication::clipboard()->setText(text);
        event->accept();
        emit copiedToClipboard(text);
    } else QFrame::mouseDoubleClickEvent(event);
}

SaveExpressionPopup::SaveExpressionPopup(QWidget* parent) : QFrame(parent,Qt::Popup) {
    setObjectName(QStringLiteral("NxSaveExpressionPopup"));
    setFixedWidth(268);
    auto* stack = new QVBoxLayout(this);
    stack->setContentsMargins(10,10,10,10);
    stack->setSpacing(4);
    auto* heading = new QLabel(QStringLiteral("保存为表达式"),this);
    heading->setFont(ds::uiFont(9,QFont::DemiBold));
    stack->addWidget(heading);
    for (int i = 0; i < 3; ++i) {
        auto* holder = new QWidget(this);
        auto* row = compactRow(holder,6);
        auto* label = new QLabel(QStringLiteral("名称"),holder);
        label->setFixedWidth(32);
        row->addWidget(label);
        names_[i] = new ExpressionSpinEdit(holder);
        names_[i]->setMode(ExpressionSpinEdit::Mode::Text);
        names_[i]->setAccessibleName(label->text());
        label->setBuddy(names_[i]);
        names_[i]->installEventFilter(this);
        row->addWidget(names_[i],1);
        stack->addWidget(holder);
        values_[i] = new FittedLabel(this);
        values_[i]->setObjectName(QStringLiteral("NxSaveValue"));
        values_[i]->setFont(ds::uiFont(8.5));
        stack->addWidget(values_[i]);
        connect(names_[i],&QLineEdit::textChanged,this,[this] { validate(); });
        holder->setVisible(i == 0);
        values_[i]->setVisible(i == 0);
    }
    quantityRow_ = new QWidget(this);
    auto* options = compactRow(quantityRow_,6);
    auto* quantityLabel = new QLabel(QStringLiteral("量"),quantityRow_);
    quantityLabel->setFixedWidth(32);
    options->addWidget(quantityLabel);
    quantity_ = new QComboBox(quantityRow_);
    quantityLabel->setBuddy(quantity_);
    quantity_->installEventFilter(this);
    options->addWidget(quantity_,1);
    stack->addWidget(quantityRow_);
    quantityRow_->hide();
    connect(quantity_,&QComboBox::currentIndexChanged,this,&SaveExpressionPopup::chooseQuantity);
    error_ = new QLabel(this);
    error_->setObjectName(QStringLiteral("NxSaveNameError"));
    error_->hide();
    stack->addWidget(error_);
    auto* buttons = new QWidget(this);
    auto* row = compactRow(buttons,6);
    row->addStretch();
    save_ = new QPushButton(QStringLiteral("保存"),buttons);
    save_->setEnabled(false);
    save_->installEventFilter(this);
    row->addWidget(save_);
    auto* cancel = new QPushButton(QStringLiteral("取消"),buttons);
    cancel->installEventFilter(this);
    row->addWidget(cancel);
    stack->addWidget(buttons);
    connect(save_,&QPushButton::clicked,this,&SaveExpressionPopup::commit);
    connect(cancel,&QPushButton::clicked,this,&QWidget::close);
    setThemeMode(ThemeMode::HorizonLight);
}

void SaveExpressionPopup::setQuantities(const ExpressionTable& exprs, const QList<MeasureQuantity>& quantities) {
    configure(exprs,quantities,false);
}

void SaveExpressionPopup::setPoint(const ExpressionTable& exprs, const Vec3& point, const QString& namePrefix) {
    const double coords[] = {point.x,point.y,point.z};
    QList<MeasureQuantity> quantities;
    for (int i = 0; i < 3; ++i) {
        const QString axis(QChar(u'X'+i));
        quantities.append({axis,namePrefix,QStringLiteral("%1 mm").arg(coords[i],0,'f',4),
                           coords[i],ExpressionUnit::LengthMm});
    }
    configure(exprs,quantities,true);
}

void SaveExpressionPopup::configure(const ExpressionTable& exprs, const QList<MeasureQuantity>& quantities, bool pointMode) {
    exprs_ = &exprs;
    quantities_ = quantities;
    pointMode_ = pointMode;
    {
        const QSignalBlocker blocker(quantity_);
        quantity_->clear();
        for (const auto& q : quantities_) quantity_->addItem(q.label);
    }
    quantityRow_->setVisible(!pointMode && quantities_.size() > 1);
    for (int i = 0; i < 3; ++i) {
        names_[i]->parentWidget()->setVisible(i == 0 || pointMode);
        values_[i]->setVisible(i == 0 || pointMode);
    }
    chooseQuantity();
}

void SaveExpressionPopup::chooseQuantity() {
    const int selection = quantity_->currentIndex();
    if (!exprs_ || selection < 0 || selection >= quantities_.size()) {
        names_[0]->clear();
        values_[0]->clear();
        validate();
        return;
    }
    const auto& quantity = quantities_[selection];
    const int count = pointMode_ ? 3 : 1;
    QStringList defaults;
    for (int serial = 1; ; ++serial) {
        const QString base = quantity.namePrefix + QLatin1Char('_') + QString::number(serial);
        defaults.clear();
        for (int i = 0; i < count; ++i)
            defaults.append(pointMode_ ? base + QLatin1Char('_') + QChar(u'x'+i) : base);
        if (std::none_of(defaults.begin(),defaults.end(),[this](const QString& name) {
            return exprs_->has(name.toStdString());
        })) break;
    }
    for (int i = 0; i < count; ++i) {
        const QSignalBlocker blocker(names_[i]);
        names_[i]->setText(defaults[i]);
        const auto& q = pointMode_ ? quantities_[i] : quantity;
        values_[i]->setText(QStringLiteral("%1 = %2  （常量，非关联）").arg(pointMode_ ? q.label : QStringLiteral("数值"),
                                                                        q.displayValue));
    }
    validate();
    adjustSize();
}

bool SaveExpressionPopup::validate() {
    static const QRegularExpression identifier(QStringLiteral(R"(\A[A-Za-z_][A-Za-z0-9_]*\z)"));
    const int count = pointMode_ ? 3 : 1;
    QString message;
    for (int i = 0; i < count; ++i) {
        const auto name = names_[i]->text();
        QString issue;
        if (!identifier.match(name).hasMatch()) issue = QStringLiteral("名称不合法");
        else if (exprs_ && exprs_->has(name.toStdString())) issue = QStringLiteral("名称已存在");
        else if (pointMode_) {
            for (int j = 0; j < count; ++j)
                if (i != j && name == names_[j]->text()) issue = QStringLiteral("名称已存在");
        }
        if (message.isEmpty()) message = issue;
        if (names_[i]->property("nameError").toBool() != !issue.isEmpty()) {
            names_[i]->setProperty("nameError",!issue.isEmpty());
            names_[i]->style()->unpolish(names_[i]);
            names_[i]->style()->polish(names_[i]);
            names_[i]->update();
        }
    }
    error_->setText(message);
    error_->setVisible(!message.isEmpty());
    const bool valid = exprs_ && !quantities_.isEmpty() && message.isEmpty();
    save_->setEnabled(valid);
    return valid;
}

void SaveExpressionPopup::commit() {
    if (!validate()) return;
    std::vector<ExpressionEntry> constants;
    const auto now = QDateTime::currentDateTime().toString(QStringLiteral("yyyy-MM-dd HH:mm"));
    for (int i = 0; i < (pointMode_ ? 3 : 1); ++i) {
        const auto& q = quantities_[pointMode_ ? i : quantity_->currentIndex()];
        ExpressionEntry entry;
        entry.name = names_[i]->text().toStdString();
        entry.formula = QString::number(q.canonicalValue,'g',17).toStdString();
        entry.cachedValue = q.canonicalValue;
        entry.unit = q.unit;
        entry.comment = QStringLiteral("测量: %1 %2").arg(q.label,now).toStdString();
        constants.push_back(std::move(entry));
    }
    close();
    emit saveRequested(constants);
}

void SaveExpressionPopup::showBelow(QWidget* anchor) {
    if (!anchor) return;
    chooseQuantity();
    adjustSize();
    QPoint origin = anchor->mapToGlobal(QPoint(0,anchor->height()));
    const QRect available = anchor->screen()->availableGeometry();
    origin.setX(std::clamp(origin.x(),available.left(),std::max(available.left(),available.right()-width()+1)));
    if (origin.y()+height() > available.bottom()+1)
        origin.setY(std::max(available.top(),anchor->mapToGlobal(QPoint()).y()-height()));
    move(origin);
    show();
    names_[0]->setFocus(Qt::PopupFocusReason);
    names_[0]->selectAll();
}

bool SaveExpressionPopup::eventFilter(QObject* watched, QEvent* event) {
    if (event->type() == QEvent::KeyPress || event->type() == QEvent::ShortcutOverride) {
        auto* key = static_cast<QKeyEvent*>(event);
        if (key->key() == Qt::Key_Escape || key->key() == Qt::Key_Return || key->key() == Qt::Key_Enter) {
            key->accept();
            if (event->type() == QEvent::KeyPress) keyPressEvent(key);
            return true;
        }
    }
    return QFrame::eventFilter(watched,event);
}

void SaveExpressionPopup::keyPressEvent(QKeyEvent* event) {
    switch (event->key()) {
    case Qt::Key_Escape: event->accept(); close(); break;
    case Qt::Key_Enter:
    case Qt::Key_Return: event->accept(); commit(); break;
    default: QFrame::keyPressEvent(event);
    }
}

void SaveExpressionPopup::setThemeMode(ThemeMode theme) {
    const auto p = ds::palette(theme);
    setStyleSheet(QStringLiteral(
        "QFrame#NxSaveExpressionPopup { background:%1; border:1px solid %2; border-radius:6px; }"
        "QLabel { color:%3; } QLabel#NxSaveValue { color:%4; } QLabel#NxSaveNameError { color:%5; }"
        "QLineEdit, QComboBox { color:%3; background:%6; border:1px solid %2; border-radius:3px; }"
        "QLineEdit[nameError=true] { border-color:%5; background:%7; }"
        "QPushButton { color:%3; background:%1; border:1px solid %2; border-radius:3px; padding:3px 10px; }"
        "QPushButton:hover { background:%8; } QPushButton:disabled { color:%9; }")
        .arg(p.card.name(),p.borderSubtle.name(),p.textPrimary.name(),p.textSecondary.name(),p.error.name(),
             p.input.name(),p.errorBg.name(),p.hover.name(),p.textDisabled.name()));
}

} // namespace ugnx::ui
