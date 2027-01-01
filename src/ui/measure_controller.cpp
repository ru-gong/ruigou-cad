#include "ugnx/ui/measure_controller.h"
#include "ugnx/feature/sketch_placement.h"
#include "ugnx/ui/main_window.h"
#include "ugnx/ui/vector_icons.h"
#include <BRepAdaptor_Surface.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <GCPnts_AbscissaPoint.hxx>
#include <BRepGProp.hxx>
#include <GProp_GProps.hxx>
#include <GProp_PrincipalProps.hxx>
#include <QToolButton>
#include <BRepLProp_SLProps.hxx>
#include <QApplication>
#include <QClipboard>
#include <QDateTime>
#include <QLocale>
#include <QScopedValueRollback>
#include <QSettings>
#include <QKeyEvent>
#include <QSignalBlocker>
#include <QTextEdit>
#include <QPlainTextEdit>
#include <algorithm>
#include <cmath>
#include <numbers>

namespace ugnx::ui {
namespace {
using C = OverlayColor;
using K = SubshapeKind;
using F = SelectionFilterKind;
using R = SlotRole;
using M = MeasureMode;
constexpr double kDegToRad=std::numbers::pi/180., kRadToDeg=180./std::numbers::pi;
constexpr auto command = "UG_ANALYZE_MEASURE";
const QStringList prefixes{"dist","ang","body","face","curve","point"};
const QStringList snaps{"自动推断","面上精确点","圆心","端点","中点","象限点"};
QString number(double v, int precision = 4) {
    return QString::number(std::abs(v) < 0.5 * std::pow(10., -precision) ? 0. : v, 'f', precision);
}
QStringList xyz(const QString& name, Vec3 v) { return {name,number(v.x),number(v.y),number(v.z)}; }
QString coords(Vec3 v,int places=4) { return QStringList{number(v.x,places),number(v.y,places),number(v.z,places)}.join(", "); }
Vec3 perpendicular(Vec3 d) { return d.cross(std::abs(d.z)<.9 ? Vec3{0,0,1} : Vec3{1,0,0}).normalized(); }
Vec3 arcY(Vec3 x, Vec3 v) {
    const auto y = v-x*v.dot(x);
    return y.lengthSq() > 1e-16 ? y.normalized() : perpendicular(x);
}
}

MeasureController::MeasureController(MainWindow* window, BlockUiDialogPanel* panel, Viewport3D* view)
    : QObject(window), window_(window), panel_(panel), viewport_(view) {
    connect(panel_, &BlockUiDialogPanel::resetRequested, this, &MeasureController::resetMode);
    connect(panel_, &BlockUiDialogPanel::collectorActivatedEx, this,
            [this](const QString&, K, F) { if (active_) syncPicking(); });
    connect(view, &Viewport3D::vectorArrowDoubleClicked, this, [this](const QString& key) {
        if (active_) if (auto* vc = panel_->vectorConstructor(key)) vc->toggleReversed();
    });
    connect(view, &Viewport3D::pinnedMeasurementsChanged, this, &MeasureController::updatePinLinks);
    connect(view, &Viewport3D::wcsFrameChanged, this, [this] { updateMeasure(); });
}

void MeasureController::prepare() {
    if (selector_) return;
    const QSignalBlocker quiet(panel_);
    panel_->beginCommand(command, QStringLiteral("测量"));
    panel_->hide();
    qApp->removeEventFilter(panel_);
    selector_ = new MeasureModeSelector(panel_);
    panel_->setCommandModeStrip(selector_);
    connect(selector_, &MeasureModeSelector::modeChanged, this, &MeasureController::switchMode);
    using Button = BlockUiDialogPanel::FooterButton;
    panel_->setFooterButton(Button::Ok,"确定","关闭测量");
    panel_->setFooterButton(Button::Apply,"应用","固定当前标注到视口并开始新测量 (Alt+P)");
    panel_->setFooterButton(Button::Cancel,"取消","关闭测量");
    panel_->setFooterButton(Button::Reset,"重置","重置当前模式");
    buildPanel();
    panel_->setExtraReadyGate([this]() -> std::optional<QString> {
        for (const QString& key : requiredVectors()) {
            if (!panel_->vectorConstructor(key)->result().valid) {
                static const QMap<QString,QString> cues{{"ang.v1","定义 矢量 1"},{"ang.v2","定义 矢量 2"},
                    {"ang.planeVec","定义 平面法向 n"},{"dist.projVec","定义 投影矢量 d"},
                    {"point.dirVec","定义 极值方向 d"},{"face.draftVec","定义 拔模方向"}};
                return cues.value(key);
            }
        }
        return {};
    });
    configureInputs();
    setThemeMode(theme_);
    for (auto* widget : panel_->findChildren<QWidget*>()) widget->ensurePolished();
    panel_->ensurePolished();
}

void MeasureController::buildPanel() {
    auto group = [this](QString key, QString title) {
        groups_[key.section('.',1,1)].append(key);
        return panel_->addBlockGroup(title,key);
    };
    auto combo = [this](QVBoxLayout* g, QString key, QString title, QStringList items, int initial=0) {
        auto* c = panel_->addEnumCombo(g,key,title,items,initial);
        c->setObjectName(key);
        return c;
    };
    auto check = [this](QVBoxLayout* g, QString key, QString title, bool initial=false) {
        panel_->addToggle(g,key,title,initial)->setObjectName(key);
    };
    auto collector = [this](QVBoxLayout* g, QString key, QString title, K kind, F filter, R role, bool multi=false) {
        collectors_[key]=panel_->addCollector(g,key,title,kind,multi,role,int(role));
        filters_[key]=filter;
        panel_->setCollectorSelectionFilter(key,filter);
    };
    auto vc = [this](QVBoxLayout* g, QString key, QString title, int owner, bool z=false) {
        auto* w=panel_->addVectorConstructor(g,key,title,owner);
        if (z) w->setMethod(VectorMethod::CoordAxis);
        w->setDefaultMethodSettingsKey("measure/vc/"+key+"/method");
        for (auto* col : w->findChildren<SelectionCollectorWidget*>()) {
            const auto k=col->slotKey();
            collectors_[k]=col;
            filters_[k]=col->expectedKind()==K::Vertex ? F::VertexPoint :
                        k.endsWith(".face") || k.endsWith(".normFace") ? F::FaceOnly : F::NoFilter;
        }
        connect(w,&VectorConstructorWidget::inputsChanged,this,[this,key] {
            const auto* editor = panel_->vectorConstructor(key);
            // Picks notify the panel directly. Explicit axes, coefficients and submodes
            // have no top-level field signal and must refresh from the editor.
            if (editor->subCollectorKeys().isEmpty() || editor->method()==VectorMethod::PointAndFace
                || !editor->result().valid) updateMeasure();
        });
        connect(w,&VectorConstructorWidget::methodChanged,this,[this] { updateMeasure(); });
        connect(w,&VectorConstructorWidget::reversedChanged,this,[this] { updateMeasure(); });
    };
    auto data = [this](QVBoxLayout* g, QString key, QStringList headers, QList<int> ratios) {
        auto* t = panel_->addDataTable(g,key,headers,{});
        t->setColumnRatios(ratios);
        t->setObjectName(key);
        tables_[key]=t;
    };
    auto result = [&](const QString& prefix, const QString& detail, const QStringList& headers) {
        auto* g=group("g."+prefix+".result","测量结果");
        auto* card=panel_->addReadoutCard(g,prefix+".card");
        connect(card,&MeasureReadoutCard::copiedToClipboard,this,[this](const QString& s) {
            window_->setStatusPrompt("已复制 "+s);
        });
        if (prefix=="point") panel_->addReadOnlyInfoBox(g,"point.origins",{});
        actions_[prefix]=panel_->addActionChips(g,{{"固定标注",[this]{pinCurrentMeasurement();}},
            {"存为表达式",[this]{openSaveExpressionPopup();}},{"复制",[this]{copyResults();}}},3);
        auto* link=panel_->addActionButton(g,"",[this]{viewport_->clearPinnedMeasurements();});
        link->setFlat(true);
        links_[prefix]=link;
        link->hide();
        if (prefix!="point") data(g,prefix+".table",{"项目","数值"},{40,60});
        data(g,prefix+"."+detail,headers, headers.size()==3 ? QList<int>{22,39,39} : QList<int>{22,26,26,26});
    };
    auto* g=group("g.dist.type","距离类型");
    combo(g,"dist.method","距离方式",{"最小距离","最大距离","投影距离","圆心轴心距","正交垂距"});
    g=group("g.dist.objs","测量对象");
    collector(g,"dist.obj1","起点对象 · 面/边/点",K::Face,F::NoFilter,R::Primary);
    collector(g,"dist.obj2","终点对象 · 面/边/点",K::Face,F::NoFilter,R::Secondary);
    combo(g,"dist.snap","点捕捉",snaps);
    vc(group("g.dist.proj","投影方向"),"dist.projVec","投影矢量 d",2);
    g=group("g.dist.opts","距离选项");
    combo(g,"dist.csys","参考坐标系",{"绝对 ABS","工作 WCS"});
    check(g,"dist.showDelta","显示 ΔX/ΔY/ΔZ 分量线",true);
    result("dist","pts",{"点","X","Y","Z"});

    combo(group("g.ang.type","角度方式"),"ang.method","角度方式",{"两个矢量","三个点","两个对象"});
    vc(group("g.ang.v1","起始矢量 1"),"ang.v1","矢量 1",0);
    vc(group("g.ang.v2","终止矢量 2"),"ang.v2","矢量 2",1);
    g=group("g.ang.pts","角度三点");
    collector(g,"ang.vertex","角顶点",K::Vertex,F::VertexPoint,R::Construct);
    collector(g,"ang.ray1","第一边上的点",K::Vertex,F::VertexPoint,R::Primary);
    collector(g,"ang.ray2","第二边上的点",K::Vertex,F::VertexPoint,R::Secondary);
    g=group("g.ang.objs","角度对象");
    collector(g,"ang.obj1","第一对象 · 面/边",K::Face,F::NoFilter,R::Primary);
    collector(g,"ang.obj2","第二对象 · 面/边",K::Face,F::NoFilter,R::Secondary);
    g=group("g.ang.opts","角度选项");
    combo(g,"ang.display","主显示角",{"内角 θ","补角 180°−θ","外角 360°−θ"});
    check(g,"ang.projected","投影到平面后测量");
    vc(group("g.ang.plane","投影平面"),"ang.planeVec","平面法向 n",2,true);
    result("ang","vecs",{"矢量","I","J","K"});

    g=group("g.body.sel","选择实体");
    collector(g,"body.bodies","实体（可多选）",K::Solid,F::SolidBody,R::Primary,true);
    panel_->addActionChips(g,{{"全选可见实体",[this]{selectVisibleBodies();}},
        {"清空",[this]{collectors_["body.bodies"]->clearRefs();}}},2);
    g=group("g.body.mat","材料密度");
    combo(g,"body.densitySrc","密度来源",{"部件材料","临时指定"});
    panel_->addReadOnlyInfoBox(g,"body.matInfo",{});
    auto* preset=combo(g,"body.densityPreset","预设材料",{"ABS 1.05","PC 1.20","PA66 1.14","铝合金 2.70","钢 7.85","自定义"});
    auto* density=panel_->addExpressionField(g,"body.density","密度 g/cm³","1.05","");
    density->setObjectName("body.density");
    connect(preset,&QComboBox::currentIndexChanged,this,[density](int i) {
        static const QStringList values{"1.05","1.20","1.14","2.70","7.85"};
        if (i>=0 && i<values.size()) density->setText(values[i]);
    });
    connect(density,&QLineEdit::textEdited,this,[preset] { preset->setCurrentIndex(5); });
    combo(group("g.body.acc","计算精度"),"body.accuracy","计算精度",{"自动先快后精","仅快速网格","仅精确积分"});
    g=group("g.body.disp","显示");
    check(g,"body.showCog","显示质心 COG 球标",true);
    check(g,"body.showBox","显示包络盒及尺寸",true);
    combo(g,"body.boxFrame","包络盒方向",{"ABS 轴向","WCS 轴向"});
    result("body","cog",{"质心","X","Y","Z"});
    g=group("g.body.inertia","惯性");
    data(g,"body.inertia",{"kg·mm²","X","Y","Z"},{22,26,26,26});
    panel_->setGroupExpanded("g.body.inertia",false);
    if (auto* toggle=g->parentWidget()->parentWidget()->findChild<QPushButton*>("NxBlockGroupToggle"))
        connect(toggle,&QPushButton::toggled,this,[this] {updateMeasure();});

    g=group("g.face.sel","选择面");
    collector(g,"face.faces","面（可多选）",K::Face,F::FaceOnly,R::Primary,true);
    combo(g,"face.rule","面规则",{"单个面","相切面","相邻面"});
    g=group("g.face.draft","参考拔模");
    check(g,"face.useDraft","参考拔模方向");
    vc(g,"face.draftVec","拔模方向",2,true);
    result("face","pick",{"拾取","X/I","Y/J","Z/K"});
    g=group("g.curve.sel","选择曲线或边");
    collector(g,"curve.edges","边或曲线（可多选）",K::Edge,F::EdgeOnly,R::Primary,true);
    combo(g,"curve.chain","边链规则",{"单条边","相切边链","相连边链","面边界"},1);
    result("curve","pts",{"点","X","Y","Z"});

    combo(group("g.point.type","点测量方式"),"point.method","测量方式",{"点坐标","方向极值"});
    g=group("g.point.pt","选择点");
    collector(g,"point.pt","点 · 顶点/面上点",K::Vertex,F::VertexPoint,R::Primary);
    combo(g,"point.snap","点捕捉",snaps);
    g=group("g.point.ext","极值对象");
    collector(g,"point.body","实体或面",K::Solid,F::SolidBody,R::Primary);
    combo(g,"point.extKind","极值类型",{"最远点（最大）","最近点（最小）"});
    vc(group("g.point.dir","极值方向"),"point.dirVec","极值方向 d",2,true);
    result("point","coords",{"分量","ABS","WCS"});
}

void MeasureController::begin(const std::vector<TopoRef>& selection) {
    prepare();
    savedFilter_=viewport_->selectionFilter();
    savedFaceRule_=viewport_->faceSelectionRule();
    savedChain_=viewport_->edgeChainIntent();
    savedSnap_=viewport_->pointSnapMode();
    ++generation_;
    active_=true;
    panel_->beginBatchUpdate();
    mode_=M(std::clamp(QSettings().value("measure/lastMode",0).toInt(),0,5));
    {
        QScopedValueRollback busy(updating_,true);
        QSignalBlocker block(panel_);
        panel_->setExpressionContext(&window_->partDoc().expressions());
        selector_->setMode(mode_);
        configureInputs();
        if (mode_==M::Angle && panel_->enumIndex("ang.method")==0) panel_->vectorConstructor("ang.v1")->setExpanded(true);
        auto* col=collectors_.value(primaryKey());
        if (col) {
            std::vector<TopoRef> compatible;
            for (const auto& ref : selection) {
                if (filters_.value(col->slotKey())==F::NoFilter || ref.kind==col->expectedKind())
                    compatible.push_back(ref);
            }
            if (!compatible.empty()) {
                if (!col->allowMultiple()) col->setSelectedRefs({compatible.front()});
                else col->setSelectedRefs(compatible);
                if (mode_==M::Distance && compatible.size()>1) collectors_["dist.obj2"]->setSelectedRefs({compatible[1]});
            }
            panel_->activateCollector(col->slotKey());
            if (!col->selectedRefs().empty()) panel_->advanceToNextUnfilledCollector();
        }
    }
    panel_->show();
    qApp->installEventFilter(panel_);
    qApp->installEventFilter(this);
    updatePinLinks(int(viewport_->pinnedMeasurements().size()));
    updateMeasure(false);
    panel_->endBatchUpdate();
}

bool MeasureController::eventFilter(QObject* watched, QEvent* e) {
    if (active_ && (e->type()==QEvent::ShortcutOverride || e->type()==QEvent::KeyPress)) {
        auto* w=qobject_cast<QWidget*>(watched);
        if (!w) return QObject::eventFilter(watched,e);
        auto* k=static_cast<QKeyEvent*>(e);
        if (panel_ && panel_->activeCommandId()==QLatin1String(command) && !QApplication::activePopupWidget() &&
            (w==window_ || window_->isAncestorOf(w) || w==panel_ || panel_->isAncestorOf(w)) &&
            (k->modifiers() & (Qt::ControlModifier | Qt::AltModifier | Qt::MetaModifier))==Qt::AltModifier) {
            const int key=k->key();
            VectorConstructorWidget* editor=nullptr;
            if (key==Qt::Key_R) {
                for (auto* vc:panel_->findChildren<VectorConstructorWidget*>())
                    if (vc->isVisible() && vc->isExpanded()) { editor=vc; break; }
            }
            if ((key>=Qt::Key_1 && key<=Qt::Key_6) || key==Qt::Key_P || editor) {
                k->accept();
                if (e->type()==QEvent::KeyPress && !k->isAutoRepeat()) {
                    if (editor) editor->toggleReversed();
                    else if (key==Qt::Key_P) pinCurrentMeasurement();
                    else switchMode(static_cast<M>(key-Qt::Key_1));
                }
                return true;
            }
        }
        auto* focus=QApplication::focusWidget();
        if (watched==focus && focus && (focus==panel_ || panel_->isAncestorOf(focus)) && k->matches(QKeySequence::Copy)) {
            auto* line=qobject_cast<QLineEdit*>(focus);
            auto* rich=qobject_cast<QTextEdit*>(focus);
            auto* plain=qobject_cast<QPlainTextEdit*>(focus);
            if ((!line || !line->hasSelectedText()) && (!rich || !rich->textCursor().hasSelection()) &&
                (!plain || !plain->textCursor().hasSelection()) && !tsv_.isEmpty()) {
                k->accept();
                if (e->type()==QEvent::KeyPress) copyResults();
                return true;
            }
        }
    }
    return QObject::eventFilter(watched,e);
}

void MeasureController::end() {
    if (!active_) return;
    ++generation_;
    active_=false;
    QSettings settings;
    if (settings.value("measure/lastMode",0).toInt()!=int(mode_))
        settings.setValue("measure/lastMode",int(mode_));
    if (popup_) popup_->close();
    qApp->removeEventFilter(this);
    qApp->removeEventFilter(panel_);
    {
        QSignalBlocker quiet(panel_);
        panel_->hide();
        clearInputs(true);
        panel_->setExpressionContext(nullptr);
    }
    viewport_->setSelectionFilter(savedFilter_);
    viewport_->setAdaptiveDirectionPicking(false);
    viewport_->setModelSketchRegionPickingAllowed(true);
    viewport_->setFaceSelectionRule(savedFaceRule_);
    viewport_->setEdgeChainIntent(savedChain_);
    viewport_->setPointSnapMode(savedSnap_);
    viewport_->setDualSlotHighlights({},{});
    viewport_->setConstructionHighlights({});
    viewport_->clearMeasurementOverlay();
    viewport_->setCursorPrompt({});
    overlay_={};
    window_->blockUiPanel_=window_->featurePanel_;
    window_->setStatusPrompt("就绪");
}

QString MeasureController::primaryKey() const {
    switch (mode_) {
    case M::Distance: return "dist.obj1";
    case M::Angle: return panel_->enumIndex("ang.method")==2 ? "ang.obj1" :
                          panel_->enumIndex("ang.method")==1 ? "ang.ray1" : QString{};
    case M::Body: return "body.bodies";
    case M::Face: return "face.faces";
    case M::Curve: return "curve.edges";
    case M::Point: return panel_->enumIndex("point.method")==0 ? "point.pt" : "point.body";
    }
    return {};
}

QStringList MeasureController::requiredVectors() const {
    QStringList keys;
    if (mode_==M::Distance && panel_->enumIndex("dist.method")==2) keys<<"dist.projVec";
    if (mode_==M::Angle) {
        if (panel_->enumIndex("ang.method")==0) keys<<"ang.v1"<<"ang.v2";
        if (panel_->boolValue("ang.projected")) keys<<"ang.planeVec";
    }
    if (mode_==M::Face && panel_->boolValue("face.useDraft")) keys<<"face.draftVec";
    if (mode_==M::Point && panel_->enumIndex("point.method")==1) keys<<"point.dirVec";
    return keys;
}

void MeasureController::switchMode(M next) {
    if (!active_ || updating_ || next==mode_ || int(next)<0 || int(next)>=6) return;
    ++generation_;
    const auto old=panel_->collectorRefs(primaryKey());
    panel_->beginBatchUpdate();
    {
        QSignalBlocker block(panel_);
        QScopedValueRollback busy(updating_,true);
        mode_=next;
        selector_->setMode(next);
        configureInputs();
        auto* col=collectors_.value(primaryKey());
        if (col) {
            if (col->selectedRefs().empty()) {
                std::vector<TopoRef> compatible;
                for (const auto& ref:old) {
                    if (filters_.value(col->slotKey())==F::NoFilter || col->expectedKind()==ref.kind)
                        compatible.push_back(ref);
                }
                col->setSelectedRefs(compatible);
            }
            if (mode_==M::Angle && panel_->enumIndex("ang.method")==1) panel_->activateCollector("ang.vertex");
            else {
                panel_->activateCollector(col->slotKey());
                if (!col->allowMultiple() && !col->selectedRefs().empty()) panel_->advanceToNextUnfilledCollector();
            }
        }
    }
    updateMeasure(false);
    panel_->endBatchUpdate();
}

void MeasureController::configureInputs() {
    const int dist=panel_->enumIndex("dist.method"), ang=panel_->enumIndex("ang.method");
    const bool extreme=panel_->enumIndex("point.method")==1;
    const QString prefix=prefixes[int(mode_)];
    bool newVectorGroup=false;
    for (auto it=groups_.cbegin();it!=groups_.cend();++it) {
        for (const auto& key:it.value()) {
            bool show=it.key()==prefix;
            if (key=="g.dist.proj") show &= dist==2;
            if (key=="g.ang.v1" || key=="g.ang.v2") show &= ang==0;
            if (key=="g.ang.pts") show &= ang==1;
            if (key=="g.ang.objs") show &= ang==2;
            if (key=="g.ang.plane") show &= panel_->boolValue("ang.projected");
            if (key=="g.point.pt") show &= !extreme;
            if (key=="g.point.ext" || key=="g.point.dir") show &= extreme;
            if (panel_->isGroupVisible(key)!=show) {
                panel_->setGroupVisible(key,show);
                if (show && (key=="g.ang.v1" || key=="g.dist.proj" || key=="g.point.dir")) newVectorGroup=true;
            }
        }
    }
    auto row=[this](const QString& key,bool show) {
        if (!rowVisibility_.contains(key) || rowVisibility_[key]!=show) {
            panel_->setFieldRowVisible(key,show);
            rowVisibility_[key]=show;
        }
    };
    if (mode_==M::Distance) {
        row("dist.snap",dist!=3);
        row("dist.showDelta",dist<2);
        auto* c=collectors_["dist.obj1"];
        if (c->property("distanceMethod").toInt()!=dist || !c->property("distanceMethod").isValid()) {
            c->setProperty("distanceMethod",dist);
            panel_->setCollectorPrompt("dist.obj1",dist==3?"第一圆弧 / 孔":dist==4?"点或顶点":"起点对象 · 面/边/点");
            panel_->setCollectorPrompt("dist.obj2",dist==3?"第二圆弧 / 孔":dist==4?"目标面或轴线":"终点对象 · 面/边/点");
            panel_->setCollectorExpectedKind("dist.obj1",dist==4?K::Vertex:K::Face);
            filters_["dist.obj1"]=dist==4?F::VertexPoint:F::NoFilter;
            panel_->setCollectorSelectionFilter("dist.obj1",filters_["dist.obj1"]);
        }
    }
    if (mode_==M::Body) {
        const bool temp=panel_->enumIndex("body.densitySrc")==1;
        row("body.matInfo",!temp);
        row("body.densityPreset",temp);
        row("body.density",temp);
        row("body.boxFrame",panel_->boolValue("body.showBox"));
    }
    if (mode_==M::Face) row("face.draftVec",panel_->boolValue("face.useDraft"));
    if (mode_==M::Point) row("point.card",extreme);
    const auto keys=requiredVectors();
    if (newVectorGroup && !keys.isEmpty()) {
        auto* first=panel_->vectorConstructor(keys.first());
        first->setExpanded(true);
        if (mode_!=M::Angle && collectors_.value(primaryKey()) && panel_->collectorRefs(primaryKey()).empty())
            panel_->activateCollector(primaryKey());
    }
}

void MeasureController::syncPicking() {
    const auto* col=panel_->activeCollector();
    viewport_->setAdaptiveDirectionPicking(col && col->isAdaptiveDirection());
    viewport_->setModelSketchRegionPickingAllowed(false);
    viewport_->setSelectionFilter(col?filters_.value(col->slotKey(),F::NoFilter):F::NoFilter);
    viewport_->setFaceSelectionRule(mode_==M::Face && col && col->slotKey()=="face.faces"
        ? FaceSelectionRule(panel_->enumIndex("face.rule")) : FaceSelectionRule::SingleFace);
    static constexpr EdgeChainIntent chains[]{EdgeChainIntent::SingleEdge,EdgeChainIntent::TangentChain,
        EdgeChainIntent::ConnectedChain,EdgeChainIntent::FaceBoundary};
    viewport_->setEdgeChainIntent(mode_==M::Curve ? chains[panel_->enumIndex("curve.chain")] : chains[0]);
    static constexpr PointSnapMode modes[]{PointSnapMode::AutoInfer,PointSnapMode::FacePoint,PointSnapMode::ArcCenter,
        PointSnapMode::Endpoint,PointSnapMode::Midpoint,PointSnapMode::Quadrant};
    // A toolbar snap selected for P1 must still be active for P2.
    if (!col || !col->isAdaptiveDirection())
        viewport_->setPointSnapMode(modes[mode_==M::Point ? panel_->enumIndex("point.snap") :
                                         mode_==M::Distance ? panel_->enumIndex("dist.snap") : 0]);
}

std::optional<ResolvedEntityInput> MeasureController::resolve(const TopoRef& ref) const {
    const PartDocument* part=&window_->partDoc();
    ResolvedEntityInput e;
    e.ref=ref;
    if (window_->currentWorkbench()==AppWorkbench::Assemblies && ref.componentInstanceTag) {
        const auto& assembly=window_->assyDoc();
        const auto* c=assembly.findComponent(ref.componentInstanceTag);
        if (!c || !c->part || c->isSubAssemblyNode || assembly.isEffectivelySuppressed(*c)) return {};
        part=c->part.get();
        const auto designXf=assembly.designWorldTransform(*c);
        e.worldXf=designXf;
        if (assembly.isExplodedViewActive() && ref.hasExactPickPoint) {
            const auto displayXf=assembly.displayWorldTransform(*c);
            e.ref.exactPickPoint=designXf.applyPoint(displayXf.inverse().applyPoint(ref.exactPickPoint));
        }
    }
    if (!ref.sceneBodyTag && (ref.transientIndex<=0 ||
        (!ref.bodyFeatureTag && ref.isDirectionPoint() && ref.hasExactPickPoint)))
        return resolveDirectionEntity(*part,e.ref,e.worldXf);
    const auto* b=part->findBody(ref.sceneBodyTag);
    if (!b && ref.bodyFeatureTag) {
        for (const auto& candidate:part->activeBodies())
            if (candidate.ownerFeatureTag==ref.bodyFeatureTag) { b=&candidate; break; }
    }
    if (!b && !ref.sceneBodyTag && !ref.bodyFeatureTag) b=part->primarySolidBody();
    if (!b) {
        if (ref.hasExactPickPoint && ref.kind==K::Vertex) return e;
        return {};
    }
    e.body=&b->brep;
    e.mesh=&b->mesh;
    e.displayName=b->name;
    return e;
}

std::vector<ResolvedEntityInput> MeasureController::entities(const QString& key) const {
    std::vector<ResolvedEntityInput> result;
    for (const auto& ref:collectors_.value(key)->selectedRefs())
        if (auto e=resolve(ref)) result.push_back(*e);
    return result;
}

ResolvedVector3D MeasureController::evaluateVector(const QString& key) {
    auto* w=panel_->vectorConstructor(key);
    UgVectorSpec spec;
    spec.method=UgVectorMethod(w->method());
    spec.reversed=w->result().reversed;
    spec.principalAxisIndex=w->coordAxisIndex();
    spec.useWcsAxes=w->csys()==VcCsys::WCS;
    spec.customIJK=w->componentsIJK();
    auto pick=[&](const char* suffix)->std::optional<ResolvedEntityInput> {
        const auto& refs=collectors_[key+"."+suffix]->selectedRefs();
        return refs.empty()?std::nullopt:resolve(refs.back());
    };
    std::optional<Vec3> base;
    QString warning;
    switch (w->method()) {
    case VectorMethod::Inferred: {
        const auto& refs=collectors_[key+".ref"]->selectedRefs();
        if (!refs.empty()) spec.primaryRef=resolve(refs.front());
        if (refs.size()==2) spec.secondaryRef=resolve(refs.back());
        break;
    }
    case VectorMethod::FaceNormal: spec.primaryRef=pick("normFace"); break;
    case VectorMethod::EdgeOrAxis: spec.primaryRef=pick("edgeAxis"); break;
    case VectorMethod::TwoPoints: spec.primaryRef=pick("p1"); spec.secondaryRef=pick("p2"); break;
    case VectorMethod::PointAndFace: {
        auto point=pick("pt"),face=pick("face");
        if (point && face) {
            auto p=AnalysisOps::measurePointOrExtremes(false,{*point},{},viewport_->wcsFrame());
            if (p.ok()) {
                base=p.value->pointAbs;
                // The through point supersedes the UV recorded when the face itself was picked.
                face->ref.hasPickUV=false;
                face->ref.exactPickPoint=*base;
                face->ref.hasExactPickPoint=true;
                spec.method=UgVectorMethod::FaceNormal;
                spec.primaryRef=face;
                if (w->pointFaceSubMode()==PointFaceSubMode::PointToFacePerp) {
                    auto normal=AnalysisOps::resolveVector(spec,viewport_->wcsFrame());
                    if (normal.valid) {
                        const Vec3 foot=face->isDatumPlane ? *base-normal.unitDir*((*base-face->datumFrame.origin).dot(normal.unitDir))
                                                           : normal.anchorWorld;
                        const auto delta=foot-*base;
                        if (delta.length()>1e-6) {
                            spec.method=UgVectorMethod::ByCoefficients;
                            spec.customIJK=delta;
                        } else warning="通过点在面上，采用面法向";
                    }
                }
            }
        }
        break;
    }
    default: break;
    }
    if (w->method()==VectorMethod::EdgeOrAxis && spec.primaryRef && spec.primaryRef->ref.kind==K::Edge)
        spec.method=UgVectorMethod::Inferred;
    auto v=AnalysisOps::resolveVector(spec,viewport_->wcsFrame());
    if (base) v.anchorWorld=*base;
    VectorResult ui;
    ui.valid=v.valid; ui.dir=v.unitDir; ui.base=v.anchorWorld;
    ui.method=w->method(); ui.reversed=spec.reversed;
    ui.inferredAsZh=QString::fromStdString(v.summaryZh);
    if (w->method()==VectorMethod::Inferred && collectors_[key+".ref"]->pendingSecondPoint())
        ui.inferredAsZh="已选起点，请继续选择第 2 个点建立矢量";
    if (!v.valid && spec.primaryRef && spec.secondaryRef) ui.errorZh="无法建立矢量";
    const auto& previous=w->result();
    const bool picked=!previous.valid && ui.valid && w->isExpanded() &&
        w->method()!=VectorMethod::CoordAxis && w->method()!=VectorMethod::Components;
    if (previous.valid!=ui.valid || previous.errorZh!=ui.errorZh || previous.inferredAsZh!=ui.inferredAsZh ||
        (ui.valid && ((previous.dir-ui.dir).lengthSq()>1e-20 || (previous.base-ui.base).lengthSq()>1e-20)))
        w->setResult(ui);
    if (picked) {
        const auto ticket=w->property("advanceTicket").toULongLong()+1;
        w->setProperty("advanceTicket",ticket);
        QTimer::singleShot(150,this,[this,w,key,ticket,generation=generation_,method=w->method()] {
            // The widget can already have advanced, or the user may have edited another slot.
            if (!active_ || generation!=generation_ || !w->isExpanded() || !w->result().valid ||
                w->method()!=method || ticket!=w->property("advanceTicket").toULongLong()) return;
            w->setExpanded(false);
            for (const auto& next:requiredVectors()) {
                auto* editor=panel_->vectorConstructor(next);
                if (next!=key && !editor->result().valid) { editor->setExpanded(true); return; }
            }
            panel_->advanceToNextUnfilledCollector();
        });
    }
    if (!warning.isEmpty()) panel_->setStatusBanner(warning);
    return v;
}

void MeasureController::updateMeasure(bool configure) {
    if (!active_ || updating_) return;
    QScopedValueRollback busy(updating_,true);
    if (configure) configureInputs();
    syncPicking();
    const auto primary=panel_->refsByRole(R::Primary), secondary=panel_->refsByRole(R::Secondary);
    const auto construction=panel_->refsByRole(R::Construct);
    viewport_->setDualSlotHighlights(primary,secondary);
    viewport_->setConstructionHighlights(construction);
    overlay_={};
    overlay_.schema=2;
    if (window_->currentWorkbench()==AppWorkbench::Assemblies) {
        for (const auto* refs:{&primary,&secondary,&construction}) {
            if (refs->empty()) continue;
            const auto entity=resolve(refs->front());
            if (entity && entity->body) { overlay_.shapeRevision=entity->body->shapeRevisionId(); break; }
        }
    } else if (const auto* body=window_->partDoc().primarySolidBody()) overlay_.shapeRevision=body->brep.shapeRevisionId();
    quantities_.clear();
    tsv_.clear();
    panel_->setStatusBanner({});
    const auto required=requiredVectors();
    for (const auto& key:required) vectors_[key]=evaluateVector(key);
    const bool objectsFilled=mode_==M::Distance ? !panel_->collectorRefs("dist.obj1").empty() && !panel_->collectorRefs("dist.obj2").empty() :
        !primaryKey().isEmpty() && !panel_->collectorRefs(primaryKey()).empty();
    if (objectsFilled && std::none_of(required.begin(),required.end(),[this](const auto& key) {
        return panel_->vectorConstructor(key)->isExpanded();
    })) {
        for (const auto& key:required) if (!vectors_[key].valid) {
            panel_->vectorConstructor(key)->setExpanded(true);
            break;
        }
    }
    const QString prefix=prefixes[int(mode_)];
    switch (mode_) {
    case M::Distance: measureDistance(); break;
    case M::Angle: measureAngle(); break;
    case M::Body: measureBody(); break;
    case M::Face: measureFace(); break;
    case M::Curve: measureCurve(); break;
    case M::Point: measurePoint(); break;
    }
    if (!overlay_.active) {
        auto* card=panel_->readoutCard(prefix+".card");
        card->setEmptyState("请选择测量对象");
        if (mode_==M::Body && panel_->enumIndex("body.accuracy")==2 && !panel_->collectorRefs("body.bodies").empty())
            card->setStatusBadge("精确计算中");
        for (auto it=tables_.cbegin();it!=tables_.cend();++it)
            if (it.key().startsWith(prefix+".") && it.value()->rowCount()) it.value()->setRows({});
        for (const auto& key:requiredVectors()) {
            const auto& v=vectors_[key];
            if (v.valid) overlay_.arrows.push_back({v.anchorWorld,v.unitDir,56,key=="ang.v1"?C::Slot1:key=="ang.v2"?C::Slot2:C::Amber,key.section('.',-1),key});
        }
        overlay_.active=!overlay_.arrows.empty();
    }
    viewport_->setMeasurementOverlay(overlay_);
    for (auto* chip:actions_[prefix]) chip->setEnabled(!quantities_.isEmpty());
    panel_->setReadyCue("测量完成",mode_==M::Face?"继续单击可累加面积 · 应用 = 固定并继续":"应用 = 固定并继续 · [Esc] 关闭");
}

void MeasureController::table(const QString& key,const QList<QStringList>& rows) {
    auto* t=tables_[key];
    t->setRows(rows);
    QStringList header;
    for (int i=0;i<t->columnCount();++i) header<<t->horizontalHeaderItem(i)->text();
    tsv_<<header.join('\t');
    for (const auto& row:rows) tsv_<<row.join('\t');
}

void MeasureController::readout(const QString& title,double value,const QString& unit,int digits,
        const QString& secondary,Vec3 anchor,const QString& prefix,ExpressionUnit exprUnit,double canonical,bool approximate) {
    const QString display=QLocale(QLocale::English).toString(number(value,digits).toDouble(),'f',digits);
    auto* card=panel_->readoutCard(prefixes[int(mode_)]+".card");
    card->setTitle(title);
    card->setValueText(display,unit,approximate);
    card->setSecondaryText(secondary);
    card->setStatusBadge(approximate ? "快速估算" : QString{});
    overlay_.active=true;
    overlay_.primaryValueMm=value;
    const QString suffix=unit=="°" ? unit : " "+unit;
    overlay_.badgeText=(approximate?"≈ ":"")+number(value,unit=="°" || unit=="mm²"?2:3)+suffix;
    overlay_.subBadgeText=secondary;
    overlay_.labels.push_back({anchor,overlay_.badgeText,title,C::Slot1,true});
    quantities_<<MeasureQuantity{title,prefix,display+suffix,canonical,exprUnit};
}


void MeasureController::measureDistance() {
    const auto first=entities("dist.obj1"), second=entities("dist.obj2");
    if (first.empty() || second.empty()) return;
    const int method=panel_->enumIndex("dist.method");
    static constexpr DistanceMeasureSubtype types[]{DistanceMeasureSubtype::Minimum,DistanceMeasureSubtype::Maximum,
        DistanceMeasureSubtype::Projected,DistanceMeasureSubtype::CenterAxis,DistanceMeasureSubtype::Perpendicular};
    const auto frame=panel_->enumIndex("dist.csys") ? viewport_->wcsFrame() : CoordinateSystem::worldXY();
    const auto report=AnalysisOps::measureDistanceExtended(first[0],second[0],types[method],vectors_.value("dist.projVec"),frame);
    if (!report.ok()) { panel_->setStatusBanner(QString::fromStdString(report.message),true); return; }
    const auto& r=*report.value;
    const auto a=r.pointA,b=r.pointB,d=r.projectionDir,f=r.projectedFootB;
    overlay_.pointA=a; overlay_.pointB=b; overlay_.isDualEntity=true;
    overlay_.hasCenterAxis=r.hasAxisOrCenterDistance;
    overlay_.centerA=r.centerA; overlay_.centerB=r.centerB; overlay_.secondaryAngleDeg=r.angleDeg;
    QString title=QString::fromStdString(r.primaryLabelZh), sub=QString::fromStdString(r.relationSummaryZh);
    QList<QStringList> rows{{title,number(r.primaryValueMm)+" mm"}};
    QList<QStringList> points{xyz("A",frame.toLocal3(a)),xyz("B",frame.toLocal3(b))};
    Vec3 anchor=(a+b)*.5;
    overlay_.markers={{a,MarkerShape::Dot,C::Slot1},{b,MarkerShape::Dot,C::Slot2}};
    if (method==2) {
        const auto trueDist=(b-a).length();
        const auto extra=d*(std::max(1.,trueDist*.12)*(r.signedProjectedMm<0?-1:1));
        overlay_.segs={{a-extra,f+extra,C::Amber,1.4f,Qt::DashDotLine},{a,f,C::Slot1,2.4f,Qt::SolidLine,true,true},
            {a,b,C::Dim,1.2f,Qt::DashLine},{b,f,C::Slot2,1.2f,Qt::DashLine}};
        overlay_.markers.push_back({f,MarkerShape::RightAngle,C::Slot2,8,-d,arcY(d,b-f)});
        overlay_.arrows.push_back({a,d,56,C::Amber,"d","dist.projVec"});
        sub="实距 "+number(trueDist)+" mm";
        overlay_.labels.push_back({anchor,"实距 "+number(trueDist,3)+" mm",{},C::Dim});
        anchor=(a+f)*.5;
        rows.append({"实际距离",number(trueDist)+" mm"});
        rows.append({"投影矢量 d",coords(d)});
        if (trueDist>1e-12) rows.append({"偏离角",number(std::acos(std::clamp((b-a).dot(d)/trueDist,-1.,1.))*kRadToDeg)+"°"});
        points.append(xyz("F",frame.toLocal3(f)));
    } else if (method==3) {
        overlay_.markers={{a,MarkerShape::CenterCross,C::Slot2},{b,MarkerShape::CenterCross,C::Slot2}};
        overlay_.segs={{a,b,C::Slot2,2,Qt::SolidLine,true,true}};
        auto axis=[&](const ResolvedEntityInput& e,Vec3 c) {
            UgVectorSpec spec;
            spec.method=UgVectorMethod::Inferred;
            spec.primaryRef=e;
            const auto v=AnalysisOps::resolveVector(spec);
            const double radius=e.body && e.ref.kind==K::Face ? e.body->inspectFaceFast(e.body->resolveFaceRef(e.ref)).radius :
                e.body && e.ref.kind==K::Edge ? e.body->inspectEdge(e.body->resolveEdgeRef(e.ref)).radius : 0;
            if (v.valid) overlay_.segs.push_back({c-v.unitDir*std::max(1.,radius),c+v.unitDir*std::max(1.,radius),C::Slot2,1.3f,Qt::DashDotLine});
            return std::pair{radius,v.unitDir};
        };
        const auto [ra,axisA]=axis(first[0],a);
        const auto rb=axis(second[0],b).first;
        rows.append({"孔径 Φ1 / Φ2",number(2*ra)+" / "+number(2*rb)+" mm"});
        rows.append({"轴线夹角",number(r.angleDeg)+"°"});
        auto isCylinder = [](const ResolvedEntityInput& entity) {
            return entity.body && entity.ref.kind==K::Face &&
                   entity.body->inspectFaceFast(entity.body->resolveFaceRef(entity.ref)).kind==AnalyticSurfaceKind::Cylinder;
        };
        if (std::min(std::abs(r.angleDeg),std::abs(180.-r.angleDeg))<1e-5 &&
            isCylinder(first[0]) && isCylinder(second[0]) && ra>0 && rb>0) {
            const auto& eA=first[0];
            const auto& eB=second[0];
            const bool sameSolid=eA.ref.componentInstanceTag==eB.ref.componentInstanceTag &&
                eA.ref.sceneBodyTag!=kNullTag && eA.ref.sceneBodyTag==eB.ref.sceneBodyTag &&
                eA.body==eB.body && eA.body->solidCount()>0;
            const bool coaxial=r.primaryValueMm<1e-6;
            const bool nested=coaxial || r.primaryValueMm<std::abs(ra-rb);
            const double gap=r.primaryValueMm-ra-rb;
            // Intersecting holes in a single body have no intervening wall.
            if (!sameSolid || nested || gap>0) {
                const QString label=sameSolid?"最小壁厚":"最小间隙";
                const double value=sameSolid && nested ? std::abs(ra-rb) : std::max(0.,gap);
                rows.append({label,number(value)+" mm"});
                Vec3 labelPoint=(a+b)*.5;
                if (value>0 && (coaxial || gap>0)) {
                    const Vec3 u=coaxial?perpendicular(axisA):(b-a).normalized();
                    const Vec3 offset=axisA.cross(u).normalized()*(1.15*std::max(ra,rb));
                    const Vec3 start=a+u*ra, end=b+u*(coaxial?rb:-rb);
                    overlay_.segs.push_back({start,start+offset,C::Slot1,1,Qt::DashLine,false,false,false});
                    overlay_.segs.push_back({end,end+offset,C::Slot1,1,Qt::DashLine,false,false,false});
                    overlay_.segs.push_back({start+offset,end+offset,C::Slot1,1.6f});
                    labelPoint=(start+end)*.5+offset;
                }
                overlay_.labels.push_back({labelPoint,label+" "+number(value,2),{},C::Slot1});
            }
        }
    } else {
        overlay_.segs={{a,b,C::Slot1,2.3f,Qt::SolidLine,true,true}};
        if (method==4) {
            const auto n=(a-b).normalized();
            overlay_.markers.push_back({b,MarkerShape::RightAngle,C::Slot2,10,n,perpendicular(n)});
            if (second[0].ref.kind==K::Face) overlay_.markers.push_back({b,MarkerShape::PlaneGlyph,C::Amber,24,n});
            points.append(xyz("F",frame.toLocal3(b)));
        } else {
            auto v1=AnalysisOps::resolveVector({UgVectorMethod::Inferred,4,true,{},false,first[0]});
            auto v2=AnalysisOps::resolveVector({UgVectorMethod::Inferred,4,true,{},false,second[0]});
            if (v1.valid && v2.valid) {
                const double angle=std::acos(std::clamp(v1.unitDir.dot(v2.unitDir),-1.,1.))*kRadToDeg;
                overlay_.secondaryAngleDeg=angle;
                if (sub.isEmpty()) sub=std::min(angle,180-angle)<1e-5?"平行":std::abs(angle-90)<1e-5?"垂直":r.primaryValueMm<1e-6?"相交":"一般";
                rows.append({"关系",sub});
                rows.append({"法向夹角",number(angle)+"°"});
            }
            overlay_.showDeltaXYZ=panel_->boolValue("dist.showDelta");
            const auto delta=r.deltaWcs;
            Vec3 corners[]{a,a+frame.xAxis*delta.x,b-frame.zAxis*delta.z,b};
            double values[]{delta.x,delta.y,delta.z};
            for (int i=0;i<3;++i) {
                const QString label=QString("Δ%1%2").arg(QChar("XYZ"[i])).arg(panel_->enumIndex("dist.csys")?"C":"");
                rows.append({label,number(values[i])+" mm"});
                if (overlay_.showDeltaXYZ && std::abs(values[i])>1e-8) {
                    const C color=C(int(C::AxisX)+i);
                    overlay_.segs.push_back({corners[i],corners[i+1],color,1.7f,Qt::DashLine});
                    overlay_.labels.push_back({(corners[i]+corners[i+1])*.5,label+" "+number(values[i],2),{},color});
                }
            }
        }
    }
    table("dist.table",rows);
    table("dist.pts",points);
    tables_["dist.table"]->setEmphasisRow(0,true);
    readout(title,r.primaryValueMm,"mm",4,sub,anchor,"m_dist",ExpressionUnit::LengthMm,r.primaryValueMm);
}

void MeasureController::measureAngle() {
    const int method=panel_->enumIndex("ang.method"), display=panel_->enumIndex("ang.display");
    std::vector<ResolvedEntityInput> picks;
    const QStringList keys=method==1 ? QStringList{"ang.vertex","ang.ray1","ang.ray2"} :
                           method==2 ? QStringList{"ang.obj1","ang.obj2"} : QStringList{};
    for (const auto& key:keys) {
        auto selection=entities(key);
        if (selection.empty()) return;
        picks.push_back(selection.front());
    }
    const bool projected=panel_->boolValue("ang.projected");
    const auto normal=vectors_.value("ang.planeVec");
    if (projected && !normal.valid) return;
    auto v1=vectors_.value("ang.v1"),v2=vectors_.value("ang.v2");
    auto calculation=AngleMeasureMethod(method);
    if (method==2) {
        auto direction=[](const ResolvedEntityInput& e) {
            UgVectorSpec spec;
            spec.primaryRef=e;
            // Inferred uses the axis for cylinders/cones. Explicit FaceNormal
            // in the two-vector editor is handled by evaluateVector().
            spec.method=e.ref.kind==K::Edge?UgVectorMethod::CurveOrAxis:UgVectorMethod::Inferred;
            return AnalysisOps::resolveVector(spec);
        };
        v1=direction(picks[0]); v2=direction(picks[1]);
        calculation=AngleMeasureMethod::TwoVectors;
    }
    const auto report=AnalysisOps::measureAngleExtended(calculation,v1,v2,picks,display,
        projected?std::optional(normal.unitDir):std::nullopt);
    if (!report.ok()) return;
    const auto& r=*report.value;
    Vec3 o=r.vertexWorld,x=r.dir1Unit,y=r.dir2Unit;
    const auto n=normal.unitDir;
    if (method!=1) {
        const Vec3 cross=x.cross(y),gap=r.anchor2World-r.anchor1World;
        if (cross.lengthSq()>1e-12 && std::abs(gap.dot(cross.normalized()))<1e-6*std::max(1.,gap.length()))
            o=r.anchor1World+x*(gap.cross(y).dot(cross)/cross.lengthSq());
        else if (gap.length()>1e-6) {
            overlay_.arrows.push_back({r.anchor2World,y,56,C::Dim,"",{}});
            overlay_.segs.push_back({r.anchor2World,o,C::Dim,1,Qt::DashLine});
        }
        overlay_.arrows.push_back({o,x,72,C::Slot1,"v1",method==0?"ang.v1":""});
        overlay_.arrows.push_back({o,y,72,C::Slot2,"v2",method==0?"ang.v2":""});
        if (method==2) {
            overlay_.arrows.push_back({r.anchor1World,x,56,C::Slot1,"",{}});
            overlay_.arrows.push_back({r.anchor2World,y,56,C::Slot2,"",{}});
        }
    } else {
        overlay_.markers.push_back({o,MarkerShape::Ring,C::Amber,9});
        overlay_.segs={{o,r.anchor1World,C::Slot1},{o,r.anchor2World,C::Slot2}};
    }
    auto isPlane=[](const ResolvedEntityInput& e) {
        return e.isDatumPlane || (e.body && e.ref.kind==K::Face &&
            e.body->inspectFaceFast(e.body->resolveFaceRef(e.ref)).kind==AnalyticSurfaceKind::Plane);
    };
    const bool linePlane=method==2 && ((picks[0].ref.kind==K::Edge && isPlane(picks[1])) ||
                                      (picks[1].ref.kind==K::Edge && isPlane(picks[0])));
    if (linePlane) {
        const Vec3 edge=picks[0].ref.kind==K::Edge ? x:y,faceNormal=picks[0].ref.kind==K::Edge ? y:x;
        const Vec3 inPlane=edge-faceNormal*edge.dot(faceNormal);
        x=inPlane.lengthSq()>1e-12?inPlane.normalized():perpendicular(faceNormal);
        y=edge;
    }
    double inner=linePlane?std::acos(std::clamp(x.dot(y),-1.,1.))*kRadToDeg:r.innerAngleDeg;
    QList<QStringList> vecRows{xyz("v1",r.dir1Unit),xyz("v2",r.dir2Unit)};
    QString title=display==1?"补角":display==2?"外角":"夹角 θ";
    QString sub=linePlane?"线面角":QString("补角 %1° · 外角 %2°").arg(number(180-inner),number(360-inner));
    if (projected) {
        x=x-n*x.dot(n); y=y-n*y.dot(n);
        if (std::min(x.lengthSq(),y.lengthSq())<1e-12) {panel_->setStatusBanner("矢量垂直于投影面",true);return;}
        x=x.normalized(); y=y.normalized();
        overlay_.quads.push_back({o,x,n.cross(x),64,C::Amber,.14f});
        overlay_.arrows.push_back({o,n,40,C::Amber,"n","ang.planeVec"});
        overlay_.segs.push_back({o,o+x*10,C::Slot1,1.6f,Qt::DashLine});
        overlay_.segs.push_back({o,o+y*10,C::Slot2,1.6f,Qt::DashLine});
        sub="空间角 "+number(inner)+"°";
        title="投影角 θp";
        inner=std::acos(std::clamp(x.dot(y),-1.,1.))*kRadToDeg;
        vecRows.append(xyz("n",n));
    }
    const auto basis=arcY(x,y);
    overlay_.arcs.push_back({o,x,basis,inner*kDegToRad,40,C::Slot1,true});
    const double value=display==1?180-inner:display==2?360-inner:inner;
    if (display) overlay_.arcs.push_back({o,y,basis*std::cos(inner*kDegToRad)-x*std::sin(inner*kDegToRad),
                                          value*kDegToRad,48,C::Dim,false,Qt::DotLine});
    overlay_.pointA=o; overlay_.pointB=r.anchor2World; overlay_.isDualEntity=true;
    overlay_.secondaryAngleDeg=value;
    QList<QStringList> rows{{"内角 θ",number(inner)+"°"},{"补角",number(180-inner)+"°"},{"外角",number(360-inner)+"°"},
        {"关系",std::min(inner,180-inner)<1e-6?"平行":std::abs(inner-90)<1e-6?"垂直":"一般"}};
    if (projected) rows.append({"投影角 θp",number(inner)+"°"});
    table("ang.table",rows);
    table("ang.vecs",vecRows);
    readout(title,value,"°",4,sub,o,"m_ang",ExpressionUnit::AngleDeg,value);
    const auto& arc=overlay_.arcs.back();
    const double halfSpan=arc.sweepRad*.5;
    overlay_.labels.back().radialDirection=(arc.e1*std::cos(halfSpan)+arc.e2*std::sin(halfSpan)).normalized();
    overlay_.labels.back().radialAnchorPx=arc.radiusPx;
}

void MeasureController::selectVisibleBodies() {
    std::vector<TopoRef> selected;
    auto append=[&](const PartDocument& part,SafeTag component) {
        for (const auto& body:part.activeBodies()) {
            const auto tag=part.layers().allObjectProps().contains(body.bodyTag)?body.bodyTag:body.ownerFeatureTag;
            if (body.isSheet || body.isCurve || !part.layers().isObjectVisible(tag)) continue;
            TopoRef ref;
            ref.kind=K::Solid; ref.sceneBodyTag=body.bodyTag; ref.bodyFeatureTag=body.ownerFeatureTag;
            ref.componentInstanceTag=component; ref.sourceShapeRevision=body.brep.shapeRevisionId();
            selected.push_back(ref);
        }
    };
    if (window_->currentWorkbench()==AppWorkbench::Assemblies) {
        for (const auto& c:window_->assyDoc().components())
            if (c.part && !c.isSubAssemblyNode && window_->assyDoc().isEffectivelyVisible(c)) append(*c.part,c.instanceTag);
    } else append(window_->partDoc(),kNullTag);
    collectors_["body.bodies"]->setSelectedRefs(selected);
}


namespace {
// Use OCCT's triangulation integrator explicitly for the mesh-only option. The
// automatic kernel path intentionally prefers an existing exact cache entry.
Result<MultiBodyMeasureResult> measureMeshBodies(const std::vector<ResolvedEntityInput>& bodies,
        const std::vector<WeightedBodyMassInput>& items, std::vector<Vec3>& centers) {
    using Report=Result<MultiBodyMeasureResult>;
    MultiBodyMeasureResult r;
    r.isApproximateMesh=true;
    GProp_GProps combined;
    try {
        for (size_t i=0;i<bodies.size();++i) {
            const auto& e=bodies[i];
            const auto density=items[i].material.densityKgPerM3;
            if (!std::isfinite(density) || density<=0) return Report::failure(ErrorCode::InvalidInput,"密度须为正值");
            if (!e.mesh || e.mesh->indices.empty()) return Report::failure(ErrorCode::InvalidInput,"实体缺少三角网格");
            const auto& t=e.worldXf;
            gp_Trsf xf;
            xf.SetValues(t.rot[0],t.rot[1],t.rot[2],t.trans.x,t.rot[3],t.rot[4],t.rot[5],t.trans.y,
                         t.rot[6],t.rot[7],t.rot[8],t.trans.z);
            const auto shape=e.body->shape().Moved(TopLoc_Location(xf));
            GProp_GProps volume,area;
            BRepGProp::VolumeProperties(shape,volume,false,true,true);
            BRepGProp::SurfaceProperties(shape,area,true,true);
            // Weight the moments before combining; geometric volume stays unweighted.
            combined.Add(volume,density);
            r.volumeMm3+=std::abs(volume.Mass());
            const auto center=volume.CentreOfMass();
            centers.push_back({center.X(),center.Y(),center.Z()});
            r.surfaceAreaMm2+=area.Mass();
            ++r.solidCount;
            const auto& bb=e.mesh->bounds;
            for (int i=0;i<8;++i)
                r.worldBounds.expand(t.applyPoint({i&1?bb.maxPt.x:bb.minPt.x,i&2?bb.maxPt.y:bb.minPt.y,
                                                   i&4?bb.maxPt.z:bb.minPt.z}));
        }
        const auto center=combined.CentreOfMass();
        r.centerOfGravityWorld={center.X(),center.Y(),center.Z()};
        r.massKg=std::abs(combined.Mass())*1e-9;
        r.massGrams=1000*r.massKg;
        r.densityKgPerM3=r.volumeMm3>0?r.massKg*1e9/r.volumeMm3:0;
        const auto mat=combined.MatrixOfInertia();
        for (int i=0;i<3;++i) for (int j=0;j<3;++j)
            r.inertiaTensorKgMm2[i*3+j]=mat.Value(i+1,j+1)*1e-9;
        auto& m=r.principalMomentsKgMm2;
        combined.PrincipalProperties().Moments(m[0],m[1],m[2]);
        for (auto& v:m) v*=1e-9;
        return Report::success(r);
    } catch (const Standard_Failure&) { return Report::failure(ErrorCode::InvalidOutput,"网格积分失败"); }
}
}

void MeasureController::measureBody() {
    const bool assembly=window_->currentWorkbench()==AppWorkbench::Assemblies;
    const bool useMaterial=panel_->enumIndex("body.densitySrc")==0;
    const double temporaryDensity=useMaterial?0:1000*panel_->evalDouble("body.density",window_->partDoc().expressions(),-1);
    if (!useMaterial && (!std::isfinite(temporaryDensity) || temporaryDensity<=0)) {
        panel_->setStatusBanner("密度须为正值",true);
        return;
    }
    std::vector<ResolvedEntityInput> bodies;
    std::vector<WeightedBodyMassInput> items;
    std::vector<TopoRef> kept;
    QStringList materials;
    auto describe=[](const EngineeringMaterial& mat) {
        return QString("%1 · %2 g/cm³").arg(QString::fromStdString(mat.nameZh).toHtmlEscaped(),number(mat.densityKgPerM3/1000,3));
    };
    if (!assembly && useMaterial) materials.append(describe(window_->partDoc().material()));
    int skipped=0;
    for (const auto& ref:collectors_["body.bodies"]->selectedRefs()) {
        const auto e=resolve(ref);
        if (!e) continue;
        if (!e->body || !e->body->solidCount()) { ++skipped; continue; }
        const auto* comp=assembly && ref.componentInstanceTag ? window_->assyDoc().findComponent(ref.componentInstanceTag) : nullptr;
        auto mat=comp ? comp->part->material() : window_->partDoc().material();
        if (!useMaterial) mat.densityKgPerM3=temporaryDensity;
        else if (assembly) {
            const auto desc=describe(mat);
            if (!materials.contains(desc)) materials.append(desc);
        }
        kept.push_back(ref); // Keep display picks in the collector; resolve converts them once.
        bodies.push_back(*e);
        items.push_back({*e->body,std::move(mat),e->worldXf});
    }
    if (useMaterial) panel_->setInfoBoxHtml("body.matInfo",materials.isEmpty()?"请选择实体":"当前材料："+materials.join("<br>"));
    if (skipped) {
        collectors_["body.bodies"]->setSelectedRefs(kept);
        panel_->setStatusBanner(QString("片体无体积，已忽略 %1 个").arg(skipped));
    }
    if (bodies.empty()) return;
    const double density=items.front().material.densityKgPerM3;
    const int accuracy=panel_->enumIndex("body.accuracy");
    const bool weighted=assembly && useMaterial && bodies.size()>1 && accuracy!=1;
    std::vector<Vec3> centers;
    // The exact geometry pass supplies placed bounds and caches each prototype's
    // integrals. Only the per-occurrence pass assigns mass in a mixed assembly.
    auto report=accuracy==1 ? measureMeshBodies(bodies,items,centers) :
        AnalysisOps::measureBodies(bodies,weighted?0:density,!weighted);
    if (!report.ok()) {panel_->setStatusBanner(QString::fromStdString(report.message),true);return;}
    auto& r=*report.value;
    if (weighted) {
        const auto sum=AnalysisOps::computeHeterogeneousMassProperties(items);
        r.massKg=sum.massKg;
        r.massGrams=sum.massGrams;
        r.centerOfGravityWorld=sum.centerOfGravity;
        r.inertiaTensorKgMm2=sum.inertiaTensorKgMm2;
        const auto& m=sum.principalMomentsKgMm2;
        r.principalMomentsKgMm2={m.x,m.y,m.z};
        r.densityKgPerM3=sum.volumeMm3>0?sum.massKg*1e9/sum.volumeMm3:0;
    }
    if (r.isApproximateMesh && accuracy!=1) {
        for (size_t i=0;i<bodies.size();++i) {
            const auto& e=bodies[i];
            if (!AnalysisOps::hasCachedMassProperties(*e.body)) window_->requestExactMass(*e.body,e.ref.sceneBodyTag,items[i].material);
        }
        if (accuracy==2) { panel_->setStatusBanner("精确计算中"); return; }
    }
    const auto frame=panel_->enumIndex("body.boxFrame") ? viewport_->wcsFrame() : CoordinateSystem::worldXY();
    BoundingBox3D bb=r.worldBounds;
    if (panel_->enumIndex("body.boxFrame") && panel_->boolValue("body.showBox")) {
        bb={};
        for (const auto& e:bodies) for (const auto& v:e.mesh->vertices)
            bb.expand(frame.toLocal3(e.worldXf.applyPoint({v.px,v.py,v.pz})));
    }
    const Vec3 cog=r.centerOfGravityWorld,size=bb.size();
    if (panel_->boolValue("body.showCog")) {
        overlay_.markers.push_back({cog,MarkerShape::Cog,C::Neutral,14,frame.xAxis,frame.yAxis});
        overlay_.labels.push_back({cog,"COG",coords(cog,3),C::Neutral});
        if (bodies.size()>1 && centers.empty()) for (size_t i=0;i<bodies.size();++i) {
            const auto& e=bodies[i];
            const auto mp=AnalysisOps::computeFastMassProperties(*e.body,*e.mesh,items[i].material);
            centers.push_back(e.worldXf.applyPoint(mp.centerOfGravity));
        }
        if (centers.size()>1) for (auto center:centers) overlay_.markers.push_back({center,MarkerShape::Dot,C::Dim,5});
    }
    if (panel_->boolValue("body.showBox") && bb.valid()) {
        OverlayBox box{};
        box.axis[0]=frame.xAxis; box.axis[1]=frame.yAxis; box.axis[2]=frame.zAxis;
        box.len[0]=size.x; box.len[1]=size.y; box.len[2]=size.z;
        for (int i=0;i<8;++i)
            box.corner[i]=frame.toWorld3({i&1?bb.maxPt.x:bb.minPt.x,i&2?bb.maxPt.y:bb.minPt.y,i&4?bb.maxPt.z:bb.minPt.z});
        overlay_.boxes.push_back(box); // Viewport draws the twelve edges, dimension lines and L/W/H pills.
    }
    const QString mass=r.massKg>=1?number(r.massKg)+" kg":number(r.massGrams,3)+" g";
    table("body.table",{{"实体数",QString::number(r.solidCount)},{"体积",number(r.volumeMm3,0)+" mm³"},
        {"体积",number(r.volumeMm3/1000,3)+" cm³"},{"表面积",number(r.surfaceAreaMm2,2)+" mm²"},
        {"质量",mass},{materials.size()>1?"平均密度":"密度",number(r.densityKgPerM3/1000,3)+" g/cm³"},
        {"包络盒",number(size.x,2)+" × "+number(size.y,2)+" × "+number(size.z,2)+" mm"},
        {"计算方式",r.isApproximateMesh?"网格估算":"精确积分"}});
    table("body.cog",{xyz("ABS",cog),xyz("WCS",viewport_->wcsFrame().toLocal3(cog))});
    if (tables_["body.inertia"]->isVisibleTo(panel_)) {
        QList<QStringList> rows;
        for (int i=0;i<3;++i) rows.append(xyz(QString(QChar("XYZ"[i])),
            {r.inertiaTensorKgMm2[3*i],r.inertiaTensorKgMm2[3*i+1],r.inertiaTensorKgMm2[3*i+2]}));
        rows.append(xyz("I1/I2/I3",{r.principalMomentsKgMm2[0],r.principalMomentsKgMm2[1],r.principalMomentsKgMm2[2]}));
        table("body.inertia",rows);
    }
    overlay_.pointA=cog;
    const QString massSummary="质量 %1 · %2 个实体";
    const QString panelMass=r.massKg>=1?number(r.massKg)+" kg":number(r.massGrams)+" g";
    readout("体积 V",r.volumeMm3/1000,"cm³",3,massSummary.arg(panelMass).arg(r.solidCount),
            cog,"m_vol",ExpressionUnit::VolumeMm3,r.volumeMm3,r.isApproximateMesh);
    overlay_.subBadgeText=massSummary.arg(mass).arg(r.solidCount);
    quantities_<<MeasureQuantity{"质量 kg","m_mass",mass,r.massKg,ExpressionUnit::MassKg}
               <<MeasureQuantity{"表面积 mm²","m_area",number(r.surfaceAreaMm2,2)+" mm²",r.surfaceAreaMm2,ExpressionUnit::AreaMm2};
}


void MeasureController::measureFace() {
    auto faces=entities("face.faces");
    if (faces.empty()) return;
    std::reverse(faces.begin(),faces.end()); // The kernel samples the first face in an aggregate.
    const bool draft=panel_->boolValue("face.useDraft");
    const auto pull=vectors_.value("face.draftVec");
    if (draft && !pull.valid) return;
    const auto report=AnalysisOps::measureFaces(faces,draft?pull.unitDir:Vec3{0,0,1});
    if (!report.ok()) {panel_->setStatusBanner(QString::fromStdString(report.message),true);return;}
    const auto& r=*report.value;
    const auto p=r.samplePointWorld,n=r.normalWorld;
    overlay_.pointA=p;
    overlay_.markers.push_back({p,MarkerShape::Target,C::Slot1,9});
    overlay_.arrows.push_back({p,n,64,C::Slot1,"n",{}});
    auto radius=[](double v,int places) {return v==0 || !std::isfinite(v) ? QStringLiteral("∞") : number(v,places)+" mm";};
    const auto& e=faces.front();
    const int index=e.body->resolveFaceRef(e.ref);
    const auto fi=e.body->inspectFaceFast(index);
    const Vec3 local=e.worldXf.inverse().applyPoint(p);
    const auto sample=e.body->sampleFaceAtPoint(index,local,e.ref.hasPickUV?std::optional(e.ref.pickUV):std::nullopt);
    Vec3 dmin{},dmax{};
    if (sample.valid && sample.hasCurvature && fi.kind!=AnalyticSurfaceKind::Plane) {
        BRepAdaptor_Surface surface(e.body->faceAt(index));
        BRepLProp_SLProps props(surface,sample.uv.x,sample.uv.y,2,1e-6);
        if (props.IsCurvatureDefined() && !props.IsUmbilic()) {
            gp_Dir maxK,minK;
            props.CurvatureDirections(maxK,minK);
            if (std::abs(props.MaxCurvature())<std::abs(props.MinCurvature())) std::swap(maxK,minK);
            dmin=e.worldXf.applyVector({maxK.X(),maxK.Y(),maxK.Z()}).normalized();
            dmax=e.worldXf.applyVector({minK.X(),minK.Y(),minK.Z()}).normalized();
            overlay_.segs.push_back({p,p+dmin,C::Slot2,1.4f,Qt::SolidLine,false,false,false,24});
            overlay_.segs.push_back({p,p+dmax,C::Slot1,1.4f,Qt::SolidLine,false,false,false,24});
        }
    }
    const QString concavity=r.gaussianCurvature<0?"鞍形":r.meanCurvature<0?"外凸":r.meanCurvature>0?"内凹":"平面";
    overlay_.labels.push_back({p,"Rmin "+radius(r.minCurvatureRadiusMm,3),r.minCurvatureRadiusMm<0?"凹":"",C::Slot2,false,{},dmin,24});
    overlay_.labels.push_back({p,"Rmax "+radius(r.maxCurvatureRadiusMm,3),r.maxCurvatureRadiusMm<0?"凹":"",C::Slot1,false,{},dmax,24});
    QList<QStringList> rows{{"面数",QString::number(r.faceCount)},{"总面积",number(r.totalAreaMm2,2)+" mm²"},
        {"外周长",number(r.totalPerimeterMm)+" mm"},{"曲面类型",QString::fromStdString(r.surfaceTypeZh)},
        {"Rmin",radius(r.minCurvatureRadiusMm,4)},{"Rmax",radius(r.maxCurvatureRadiusMm,4)},{"凹凸",concavity}};
    if (faces.size()>1) {
        std::set<AnalyticSurfaceKind> kinds;
        for (const auto& face:faces) kinds.insert(face.body->inspectFaceFast(face.body->resolveFaceRef(face.ref)).kind);
        if (kinds.size()>1) rows[3][1]=QString("混合（%1 种）").arg(kinds.size());
    }
    if (!e.ref.hasExactPickPoint) rows.append(QStringList{"拾取点","UV 中点（非点击处）"});
    if (r.totalAreaMm2>=1e4) rows.append({"总面积",number(r.totalAreaMm2/100,2)+" cm²"});
    if (draft) {
        overlay_.arrows.push_back({p,pull.unitDir,56,C::Amber,"拔模","face.draftVec"});
        Vec3 inPlane=n-pull.unitDir*n.dot(pull.unitDir);
        if (inPlane.lengthSq()<1e-12) inPlane=perpendicular(pull.unitDir);
        overlay_.arcs.push_back({p,inPlane.normalized(),pull.unitDir,r.draftAngleDeg*kDegToRad,26,C::Amber,false});
        const QString angle=number(r.draftAngleDeg,2)+"°"+(r.draftAngleDeg<0?" 倒扣":"");
        rows.append({"拔模角",angle});
        overlay_.labels.push_back({p,angle,{},C::Amber});
    }
    table("face.table",rows);
    tables_["face.table"]->setEmphasisRow(4,true);
    tables_["face.table"]->setEmphasisRow(5,true);
    table("face.pick",{xyz("P",p),xyz("n",n)});
    const QString sub=QString("%1 个面 · 外周长 %2 mm").arg(r.faceCount).arg(number(r.totalPerimeterMm));
    readout("总面积 ΣA",r.totalAreaMm2,"mm²",2,sub,e.worldXf.applyPoint(e.body->inspectFaceExact(index).centroid),
            "m_area",ExpressionUnit::AreaMm2,r.totalAreaMm2);
}

void MeasureController::measureCurve() {
    const auto edges=entities("curve.edges");
    if (edges.empty()) return;
    const auto report=AnalysisOps::measureCurves(edges);
    if (!report.ok()) return;
    const auto& r=*report.value;
    const auto s=r.startWorld,e=r.endWorld;
    overlay_.pointA=s; overlay_.pointB=e;
    overlay_.markers={{s,MarkerShape::Dot,C::Slot1,5},{e,MarkerShape::Ring,C::Slot1,6}};
    overlay_.labels={{s,"S",{},C::Slot1},{e,"E",{},C::Slot1}};
    double left=r.totalLengthMm/2;
    Vec3 mid=s;
    bool sameRadius=r.hasRadius;
    Vec3 endTangent=(e-s).normalized();
    for (const auto& edge:edges) {
        const auto info=edge.body->inspectEdge(edge.body->resolveEdgeRef(edge.ref));
        sameRadius &= info.kind==AnalyticCurveKind::Circle && std::abs(info.radius-r.radiusMm)<1e-6;
        if (left>=0 && left<=info.lengthMm) {
            const auto& shape=edge.body->edgeAt(edge.body->resolveEdgeRef(edge.ref));
            BRepAdaptor_Curve curve(shape);
            const bool reversed=shape.Orientation()==TopAbs_REVERSED;
            const double from=reversed ? curve.LastParameter() : curve.FirstParameter();
            GCPnts_AbscissaPoint sample(curve,reversed ? -left : left,from);
            if (sample.IsDone()) {
                const auto p=curve.Value(sample.Parameter());
                mid=edge.worldXf.applyPoint({p.X(),p.Y(),p.Z()});
            } else mid=edge.worldXf.applyPoint(info.midPt);
        }
        left-=info.lengthMm;
        endTangent=edge.worldXf.applyVector(edge.body->curveTangentAtPoint(edge.body->resolveEdgeRef(edge.ref),info.endPt));
    }
    overlay_.arrows.push_back({e,endTangent,10,C::Slot1,{},{}});
    const bool closed=r.chordLengthMm<1e-6;
    if (!closed) {
        overlay_.segs.push_back({s,e,C::Dim,1.2f,Qt::DashLine});
        overlay_.labels.push_back({(s+e)*.5,"弦 "+number(r.chordLengthMm,2),{},C::Dim});
    }
    QList<QStringList> pts{xyz("S",s),xyz("E",e)};
    if (sameRadius) {
        pts.append(xyz("C",r.centerWorld));
        const auto& edge=edges.front();
        const Vec3 m=edge.worldXf.applyPoint(edge.body->inspectEdge(edge.body->resolveEdgeRef(edge.ref)).midPt);
        overlay_.markers.push_back({r.centerWorld,MarkerShape::CenterCross,C::Slot2,10});
        overlay_.segs.push_back({r.centerWorld,m,C::Slot2,1.4f,Qt::SolidLine,false,true});
        overlay_.labels.push_back({m,"R "+number(r.radiusMm,3)+" / Φ"+number(r.diameterMm,3),{},C::Slot2});
    }
    table("curve.table",{{"边数",QString::number(r.edgeCount)},{"总长度",number(r.totalLengthMm)+" mm"},
        {"半径 / 直径",sameRadius?number(r.radiusMm)+" / "+number(r.diameterMm):"—"},
        {"弦长",number(r.chordLengthMm)+" mm"},{"最小曲率半径",r.minCurvatureRadiusMm?number(r.minCurvatureRadiusMm):"∞"},
        {"闭合",closed?"是":"否"}});
    table("curve.pts",pts);
    readout("总长度 ΣL",r.totalLengthMm,"mm",4,QString("%1 条边 · %2").arg(r.edgeCount).arg(closed?"闭合环":"开放链"),
            mid,"m_len",ExpressionUnit::LengthMm,r.totalLengthMm);
}

void MeasureController::measurePoint() {
    const bool extreme=panel_->enumIndex("point.method")!=0;
    const auto frame=viewport_->wcsFrame();
    panel_->setInfoBoxHtml("point.origins",QString("<small>ABS 原点 (0, 0, 0) · WCS 原点 (%1)</small>").arg(coords(frame.origin)));
    const auto targets=entities(primaryKey());
    if (targets.empty()) return;
    const auto dir=vectors_.value("point.dirVec");
    const auto report=AnalysisOps::measurePointOrExtremes(extreme,targets,dir,frame);
    if (!report.ok()) return;
    const auto& r=*report.value;
    const bool maximum=panel_->enumIndex("point.extKind")==0;
    const Vec3 p=extreme ? maximum?r.maxExtremeWorld:r.minExtremeWorld : r.pointAbs;
    const auto wcs=frame.toLocal3(p);
    overlay_.active=true; overlay_.pointA=p;
    overlay_.markers.push_back({p,MarkerShape::Target,C::Slot1,10});
    table("point.coords",{{"X / XC",number(p.x),number(wcs.x)},{"Y / YC",number(p.y),number(wcs.y)},
                          {"Z / ZC",number(p.z),number(wcs.z)}});
    auto* coordTable=tables_["point.coords"];
    for (int row=0;row<coordTable->rowCount();++row) {
        coordTable->setEmphasisRow(row,true);
        coordTable->setRowHeight(row,26);
    }
    if (extreme) {
        const auto& e=targets[0];
        if (!e.body) return;
        const auto center=e.worldXf.applyPoint(e.mesh?e.mesh->bounds.center():e.body->boundingBox().center());
        const auto d=dir.unitDir;
        overlay_.pointB=center;
        overlay_.arrows.push_back({center,d,72,C::Amber,"d","point.dirVec"});
        overlay_.markers.push_back({p,MarkerShape::PlaneGlyph,C::Amber,28,d});
        overlay_.segs.push_back({center,center+d*(p-center).dot(d),C::Dim,1.2f,Qt::DashLine});
        const QString summary=QString("%1 · 距包络中心 %2 mm").arg(maximum?"最远点":"最近点",number((p-center).length()));
        readout("沿 d 极值 h",p.dot(d),"mm",4,summary,p,"m_ext",ExpressionUnit::LengthMm,p.dot(d));
    } else {
        overlay_.badgeText=QString("X %1  Y %2  Z %3").arg(number(p.x,3),number(p.y,3),number(p.z,3));
        overlay_.subBadgeText="WCS "+coords(wcs,3);
        overlay_.labels.push_back({p,overlay_.badgeText,overlay_.subBadgeText,C::Slot1,true});
        quantities_<<MeasureQuantity{"X","m_px",number(p.x),p.x,ExpressionUnit::LengthMm};
    }
}

void MeasureController::clearInputs(bool allModes) {
    const auto prefix=prefixes[int(mode_)]+".";
    for (auto* c:collectors_) if (allModes || c->slotKey().startsWith(prefix)) {
        if (!c->selectedRefs().empty()) c->clearRefs();
    }
    for (auto* w:panel_->findChildren<VectorConstructorWidget*>()) {
        if (!allModes && !w->objectName().contains(prefix)) continue;
        w->setExpanded(false);
        if (w->result().valid || w->result().reversed || !w->result().errorZh.isEmpty()) w->setResult({});
    }
}

void MeasureController::resetMode() {
    if (!active_) return;
    ++generation_;
    const QString prefix=prefixes[int(mode_)]+".";
    {
        QScopedValueRollback busy(updating_,true);
        QSignalBlocker block(panel_);
        clearInputs(false);
        for (auto* combo:panel_->findChildren<QComboBox*>()) if (combo->objectName().startsWith(prefix))
            combo->setCurrentIndex(combo->property("ugnx_default").toInt());
        for (auto* check:panel_->findChildren<QCheckBox*>()) if (check->objectName().startsWith(prefix))
            check->setChecked(check->property("ugnx_default").toBool());
        for (auto* vc:panel_->findChildren<VectorConstructorWidget*>()) if (vc->objectName().contains(prefix)) {
            const auto name=vc->objectName();
            const bool axis=name.endsWith("planeVec") || name.endsWith("draftVec") || name.endsWith("dirVec");
            vc->setCsys(VcCsys::WCS);
            vc->setMethod(axis?VectorMethod::CoordAxis:VectorMethod::Inferred);
            for (auto* button:vc->findChildren<QToolButton*>())
                if (button->text()=="+ZC" || button->text()=="面法向") button->click();
            for (auto* field:vc->findChildren<ExpressionSpinEdit*>()) if (field->property("vectorComponent").toBool())
                field->setText(field->accessibleName()=="K"?"1":"0");
        }
        if (mode_==M::Body) panel_->setTextValue("body.density","1.05");
        configureInputs();
        if (mode_==M::Angle) panel_->vectorConstructor("ang.v1")->setExpanded(true);
        else panel_->activateCollector(primaryKey());
    }
    updateMeasure();
}

void MeasureController::pinCurrentMeasurement() {
    if (!active_ || quantities_.isEmpty()) return;
    viewport_->pinMeasurement(overlay_);
}
void MeasureController::apply() {
    if (quantities_.isEmpty() || viewport_->pinMeasurement(overlay_)<=0) return;
    {
        QSignalBlocker block(panel_);
        QScopedValueRollback busy(updating_,true);
        for (auto* col:collectors_) if (col->isVisibleTo(panel_) && !col->selectedRefs().empty() &&
            col->slotKey().count('.')==1) col->clearRefs();
        if (mode_==M::Angle && panel_->enumIndex("ang.method")==0) {
            for (const auto key:{"ang.v1","ang.v2"}) {
                for (auto* c:panel_->vectorConstructor(key)->findChildren<SelectionCollectorWidget*>()) c->clearRefs();
                auto* vc=panel_->vectorConstructor(key);
                vc->setResult({});
                if (vc->subCollectorKeys().isEmpty() && (vc->method()==VectorMethod::CoordAxis || vc->method()==VectorMethod::Components))
                    vc->setMethod(VectorMethod::Inferred);
            }
            panel_->vectorConstructor("ang.v1")->setExpanded(true);
        } else panel_->activateCollector(mode_==M::Angle && panel_->enumIndex("ang.method")==1?"ang.vertex":primaryKey());
    }
    updateMeasure();
}

void MeasureController::updatePinLinks(int count) {
    for (auto* link:links_) {
        link->setText(QString("已固定 %1 组标注 · 清除全部").arg(count));
        link->setVisible(count>0);
    }
}
void MeasureController::copyResults() {
    if (!tsv_.isEmpty()) {
        QApplication::clipboard()->setText(tsv_.join('\n'));
        window_->setStatusPrompt("已复制测量结果");
    }
}
void MeasureController::openSaveExpressionPopup() {
    if (!active_ || quantities_.isEmpty()) return;
    if (popup_) popup_->close();
    popup_=new SaveExpressionPopup(panel_);
    popup_->setAttribute(Qt::WA_DeleteOnClose);
    popup_->setThemeMode(theme_);
    auto& part=window_->partDoc();
    if (mode_==M::Point && panel_->enumIndex("point.method")==0) popup_->setPoint(part.expressions(),overlay_.pointA);
    else popup_->setQuantities(part.expressions(),quantities_);
    connect(popup_,&SaveExpressionPopup::saveRequested,this,[this](const std::vector<ExpressionEntry>& constants) {
        auto& part=window_->partDoc();
        ExpressionTable scratch=part.expressions();
        QStringList names;
        for (const auto& e:constants) {
            if (scratch.has(e.name) || !scratch.setExpression(e.name,e.formula,e.unit,e.comment).ok()) return;
            names<<QString::fromStdString(e.name);
        }
        if (names.isEmpty()) return;
        part.pushUndoMark("保存测量表达式");
        part.expressions()=std::move(scratch);
        window_->markTabDirty(window_->activeDocumentTabIndex());
        window_->refreshAllNavigatorsAndViewport();
        window_->setStatusPrompt("已保存 "+names.join(", "));
    });
    popup_->showBelow(actions_[prefixes[int(mode_)]][1]);
}

void MeasureController::setThemeMode(ThemeMode mode) {
    theme_=mode;
    if (!selector_) return;
    panel_->setThemeMode(mode);
    for (const auto& chips:actions_) {
        const CadIconId ids[]{CadIconId::UiPin,CadIconId::Expressions,CadIconId::UiCopy};
        for (int i=0;i<3;++i) {
            chips[i]->setIcon(VectorIcons::icon(ids[i],mode==ThemeMode::HorizonDark));
            chips[i]->setIconSize({14,14});
        }
    }
}
} // namespace ugnx::ui
