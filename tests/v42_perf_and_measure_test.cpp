#include "ugnx/ui/main_window.h"
#include "ugnx/ui/measure_controller.h"
#include "ugnx/kernel/cad_exchange.h"
#include "ugnx/kernel/curve_surface_ops.h"
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_NurbsConvert.hxx>
#include <gp_Elips.hxx>
#include <BRep_Builder.hxx>
#include <TopoDS_Compound.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <TDataStd_Name.hxx>
#include <XCAFApp_Application.hxx>
#include <XCAFDoc_ColorTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <Quantity_Color.hxx>
#include <QToolButton>
#include <QApplication>
#include <QPainter>
#include <QSurfaceFormat>
#include <QFileInfo>
#include <QSettings>
#include <QSignalSpy>
#include <QStandardPaths>
#include <QStyleOptionComboBox>
#include <QTemporaryDir>
#include <QTest>
#include <gtest/gtest.h>
#include <iomanip>
#include <iostream>
#include <numbers>

namespace ugnx::ui {
// Reuse the viewport's UX inspection hook to check the rectangles actually painted.
class UX_WP2 {
public:
    static void paintHudOffscreen(Viewport3D* v) {
        // Qt's offscreen plugin cannot run the OpenGL compositor on macOS.
        // Paint the same HUD layer to exercise the real label layout and hit tests.
        const auto dpr = v->devicePixelRatioF();
        QImage image(v->size() * dpr, QImage::Format_RGBA8888_Premultiplied);
        image.setDevicePixelRatio(dpr);
        image.fill(Qt::transparent);
        QPainter painter(&image);
        painter.setRenderHints(QPainter::Antialiasing | QPainter::TextAntialiasing);
        v->drawOverlayHudAndSketch(painter);
    }

    static QList<QRectF> pinRects(Viewport3D* v) {
        QList<QRectF> rects;
        for (const auto& hit:v->pinLabelHits_) rects<<hit.rect;
        return rects;
    }
};
}
namespace {
using namespace ugnx;
using namespace ugnx::ui;
using M=MeasureMode;
constexpr double pi=std::numbers::pi;
const QString housing=QStringLiteral("C:/Users/rea/Desktop/外壳图纸/外壳评估.stp");

TopoRef point(Vec3 p) {
    TopoRef r;
    r.kind=SubshapeKind::Vertex;
    r.hasExactPickPoint=true;
    r.exactPickPoint=p;
    return r;
}
TopoRef bodyRef(const SceneBodyObject& b) {
    TopoRef r;
    r.kind=SubshapeKind::Solid;
    r.sceneBodyTag=b.bodyTag;
    r.bodyFeatureTag=b.ownerFeatureTag;
    r.sourceShapeRevision=b.brep.shapeRevisionId();
    return r;
}
TopoRef faceRef(const SceneBodyObject& b,int index) {
    const auto f=b.brep.inspectFaceFast(index);
    auto r=bodyRef(b);
    r.kind=SubshapeKind::Face;
    r.transientIndex=index;
    r.surfKind=f.kind;
    r.exactPickPoint=f.samplePoint;
    r.hasExactPickPoint=true;
    r.pickUV={f.uMid,f.vMid};
    r.hasPickUV=true;
    r.direction=f.outwardNormal;
    return r;
}
TopoRef edgeRef(const SceneBodyObject& b,int index) {
    auto r=b.brep.makeEdgeRef(index,b.ownerFeatureTag);
    r.sceneBodyTag=b.bodyTag;
    return r;
}
double elapsedMs(const QElapsedTimer& t) {return t.nsecsElapsed()*1e-6;}
bool hasMarker(const MeasurementOverlay3D& ov,MarkerShape shape) {
    return std::any_of(ov.markers.begin(),ov.markers.end(),[shape](const auto& m){return m.shape==shape;});
}
int faceOfKind(const SceneBodyObject& b,AnalyticSurfaceKind kind) {
    for (int i=1;i<=b.brep.faceCount();++i) if (b.brep.inspectFaceFast(i).kind==kind) return i;
    return 0;
}
bool writeAssembly(const QString& path,int fasteners=2) {
    auto bolt=ModelingOps::makeCylinder(CoordinateSystem::worldXY(),4,10);
    auto block=ModelingOps::makeBlock({0,0,-5},20,20,5);
    if (!bolt.ok() || !block.ok()) return false;
    auto app=XCAFApp_Application::GetApplication();
    occ::handle<TDocStd_Document> doc;
    app->NewDocument("MDTV-XCAF",doc);
    auto shapes=XCAFDoc_DocumentTool::ShapeTool(doc->Main());
    auto colors=XCAFDoc_DocumentTool::ColorTool(doc->Main());
    const auto root=shapes->NewShape(),sub=shapes->NewShape();
    const auto pin=shapes->AddShape(bolt.value->shape(),false),plate=shapes->AddShape(block.value->shape(),false);
    TDataStd_Name::Set(root,"Fixture");
    TDataStd_Name::Set(sub,"Fasteners");
    TDataStd_Name::Set(pin,"Bolt");
    TDataStd_Name::Set(plate,"Plate");
    colors->SetColor(plate,Quantity_Color(.2,.6,.8,Quantity_TOC_RGB),XCAFDoc_ColorSurf);
    auto face=shapes->AddSubShape(plate,block.value->faceAt(1));
    colors->SetColor(face,Quantity_Color(.9,.1,.1,Quantity_TOC_RGB),XCAFDoc_ColorSurf);
    shapes->AddComponent(root,plate,TopLoc_Location());
    shapes->AddComponent(root,sub,TopLoc_Location());
    for (int i=0;i<fasteners;++i) {
        gp_Trsf xf;
        xf.SetTranslation(gp_Vec(5*i,0,0));
        shapes->AddComponent(sub,pin,TopLoc_Location(xf));
    }
    shapes->UpdateAssemblies();
    STEPCAFControl_Writer writer;
    writer.SetColorMode(true);
    writer.SetNameMode(true);
    const bool ok=writer.Transfer(doc,STEPControl_AsIs) && writer.Write(path.toStdString().c_str())==IFSelect_RetDone;
    app->Close(doc);
    return ok;
}

class V42 : public ::testing::Test {
protected:
    MainWindow window;
    BlockUiDialogPanel* panel=nullptr;
    MeasureController* controller=nullptr;
    void SetUp() override {
        window.setInteractivePromptsSuppressed(true);
        window.createNewPartTab("MeasureFixture");
        window.resize(1400,950);
        window.show();
        window.activateWindow();
        if (!window.isActiveWindow()) QApplication::setActiveWindow(&window);
        QApplication::processEvents();
        QSettings().setValue("measure/lastMode",0);
        controller=window.measureController();
    }
    void TearDown() override { QSettings().remove("measure"); }
    void open() {
        window.executeCommand("UG_ANALYZE_MEASURE");
        panel=window.blockUiPanel();
        ASSERT_EQ(panel->activeCommandId(),"UG_ANALYZE_MEASURE");
    }
    SafeTag add(const BrepBody& b) {
        FeatureRecord f;
        f.kind=FeatureKind::ImportedBody;
        f.importedSourceBody=b;
        return window.partDoc().addFeature(std::move(f),true);
    }
    SelectionCollectorWidget* collector(const QString& key) const {
        for (auto* c:panel->findChildren<SelectionCollectorWidget*>()) if (c->slotKey()==key) return c;
        return nullptr;
    }
    void set(const QString& key,const std::vector<TopoRef>& refs) {
        auto* c=collector(key);
        ASSERT_NE(c,nullptr);
        c->setSelectedRefs(refs);
    }
    void pick(const QString& key,TopoRef r) {
        panel->activateCollector(key);
        ASSERT_NE(panel->activeCollector(),nullptr);
        ASSERT_EQ(panel->activeCollector()->slotKey(),key);
        emit window.viewport3D()->entityPicked(r,false);
    }
    const MeasurementOverlay3D& ov() const { return controller->currentOverlay(); }
    void expectValue(double expected,double tolerance=1e-5) const {
        EXPECT_TRUE(ov().active);
        EXPECT_EQ(ov().schema,2);
        EXPECT_FALSE(ov().labels.empty());
        EXPECT_NEAR(ov().primaryValueMm,expected,tolerance);
    }
    void checkWidth() {
        QApplication::sendPostedEvents(nullptr,QEvent::LayoutRequest);
        for (auto* label:panel->findChildren<ElidedLabel*>()) {
            if (!label->isVisible()) continue;
            bool summary=false;
            for (auto* parent=label->parentWidget();parent && parent!=panel;parent=parent->parentWidget()) {
                auto* vc=qobject_cast<VectorConstructorWidget*>(parent);
                if (vc && !vc->isExpanded()) summary=true;
            }
            if (summary) continue;
            EXPECT_EQ(label->text(),label->fullText())<<label->fullText().toStdString();
            EXPECT_LE(label->fontMetrics().horizontalAdvance(label->fullText()),label->contentsRect().width());
        }
        for (auto* c:panel->findChildren<QComboBox*>()) if (c->isVisible()) {
            QStyleOptionComboBox opt;
            opt.initFrom(c);
            auto rect=c->style()->subControlRect(QStyle::CC_ComboBox,&opt,QStyle::SC_ComboBoxEditField,c);
            EXPECT_LE(c->fontMetrics().horizontalAdvance(c->currentText()),rect.width())<<c->currentText().toStdString();
        }
        for (auto* c:panel->findChildren<QCheckBox*>()) if (c->isVisible()) {
            QStyleOptionButton opt;
            opt.initFrom(c);
            auto rect=c->style()->subElementRect(QStyle::SE_CheckBoxContents,&opt,c);
            EXPECT_LE(c->fontMetrics().horizontalAdvance(c->text()),rect.width())<<c->text().toStdString();
        }
        for (auto* b:panel->findChild<MeasureModeSelector*>()->findChildren<QToolButton*>())
            EXPECT_LE(b->fontMetrics().horizontalAdvance(b->text()),b->contentsRect().width());
    }
};

TEST_F(V42, MeasurePanel_ZeroElisionAt330PxAcrossAll6ModesAnd7VectorMethods) {
    open();
    panel->setFixedWidth(330);
    for (int i=0;i<6;++i) {
        controller->switchMode(M(i));
        const QStringList methods{"dist.method","ang.method","body.accuracy","face.rule","curve.chain","point.method"};
        auto* method=panel->findChild<QComboBox*>(methods[i]);
        ASSERT_NE(method,nullptr);
        for (int m=0;m<method->count();++m) {
            method->setCurrentIndex(m);
            if (i==1 || i==3) panel->findChild<QCheckBox*>(i==1?"ang.projected":"face.useDraft")->setChecked(true);
            if (i==2) panel->setEnumIndex("body.densitySrc",1);
            checkWidth();
            for (auto* combo:panel->findChildren<QComboBox*>()) {
                if (combo==method || !combo->isVisible()) continue;
                const int original=combo->currentIndex();
                for (int item=0;item<combo->count();++item) { combo->setCurrentIndex(item);checkWidth(); }
                combo->setCurrentIndex(original);
            }
            for (auto* vc:panel->findChildren<VectorConstructorWidget*>()) if (vc->isVisible()) {
                vc->setExpanded(true);
                for (int v=0;v<7;++v) { vc->setMethod(VectorMethod(v));checkWidth(); }
            }
        }
    }
    EXPECT_EQ(panel->width(),330);
}

TEST_F(V42, MeasureModeSelector_GeometryShortcutsAndSub5msSwitch) {
    open();
    panel->setFixedWidth(330);
    panel->setFocus();
    QApplication::processEvents();
    auto* strip=panel->findChild<MeasureModeSelector*>();
    ASSERT_NE(strip,nullptr);
    const auto buttons=strip->findChildren<QToolButton*>();
    ASSERT_EQ(buttons.size(),6);
    const auto [small,large]=std::minmax_element(buttons.begin(),buttons.end(),[](auto* a,auto* b){return a->width()<b->width();});
    EXPECT_LE((*large)->width()-(*small)->width(),1);
    const auto count=panel->findChildren<QWidget*>().size();
    for (int i=1;i<=6;++i) {
        const int target=i%6;
        QTest::keyClick(panel,Qt::Key(Qt::Key_1+target),Qt::AltModifier);
        EXPECT_EQ(strip->mode(),M(target));
        QElapsedTimer timer;
        timer.start();
        controller->switchMode(M((target+2)%6));
        EXPECT_LT(elapsedMs(timer),5.)<<target;
        EXPECT_EQ(panel->findChildren<QWidget*>().size(),count);
    }
}

TEST_F(V42, CollectorSlotRoles_AmberDashedAndOwnerStripes) {
    open();
    for (auto theme:{ThemeMode::HorizonLight,ThemeMode::HorizonDark}) {
        window.setThemeMode(theme);
        const auto p=ds::palette(theme);
        EXPECT_TRUE(collector("dist.obj1")->styleSheet().contains("solid "+p.slot1.name()));
        EXPECT_TRUE(collector("dist.obj2")->styleSheet().contains("solid "+p.slot2.name()));
        controller->switchMode(M::Angle);
        auto* a=panel->vectorConstructor("ang.v1");
        a->setExpanded(true);
        a->setMethod(VectorMethod::TwoPoints);
        for (auto pair:{std::pair{"ang.v1.p1",p.slot1},std::pair{"ang.v2.p1",p.slot2}}) {
            auto* c=collector(pair.first);
            ASSERT_NE(c,nullptr);
            EXPECT_EQ(c->slotColorIndex(),2);
            EXPECT_TRUE(c->styleSheet().contains("dashed "+p.warning.name()));
            bool stripe=false;
            for (auto* frame:c->findChildren<QFrame*>()) if (frame->width()==3 && frame->styleSheet().contains(pair.second.name())) stripe=true;
            EXPECT_TRUE(stripe);
        }
        QSignalSpy signal(panel,&BlockUiDialogPanel::constructSlotsUpdated);
        pick("ang.v1.p1",point({1,2,3}));
        EXPECT_GT(signal.count(),0);
        EXPECT_EQ(panel->refsByRole(SlotRole::Construct).size(),1u);
        controller->resetMode();
        controller->switchMode(M::Distance);
    }
}

TEST_F(V42, VectorConstructor_All7MethodsReverseAndAutoAdvance) {
    auto box=ModelingOps::makeBlock({0,0,0},10,10,10);
    auto sphere=ModelingOps::makeSphere({30,0,0},10);
    ASSERT_TRUE(box.ok() && sphere.ok());
    const auto tag=add(*box.value);
    BRepBuilderAPI_NurbsConvert nurbs(sphere.value->shape(),true);
    const auto curved=add(BrepBody(nurbs.Shape()));
    const auto* b=window.partDoc().findBody(tag);
    const auto* s=window.partDoc().findBody(curved);
    ASSERT_TRUE(b && s);
    const auto plane=faceRef(*b,1);
    const int spline=faceOfKind(*s,AnalyticSurfaceKind::BSpline);
    ASSERT_GT(spline,0);
    const auto freeform=faceRef(*s,spline);
    open();
    controller->switchMode(M::Angle);
    auto* a=panel->vectorConstructor("ang.v1");
    auto* second=panel->vectorConstructor("ang.v2");
    a->setExpanded(true);
    a->setMethod(VectorMethod::Inferred);
    pick("ang.v1.ref",plane);
    EXPECT_TRUE(a->result().valid);
    a->setMethod(VectorMethod::TwoPoints);
    pick("ang.v1.p1",point({0,0,0}));
    EXPECT_FALSE(a->result().valid);
    pick("ang.v1.p2",point({1,2,0}));
    EXPECT_NEAR(a->result().dir.y,2/std::sqrt(5.),1e-8);
    QTest::qWait(180);
    EXPECT_FALSE(a->isExpanded());
    EXPECT_TRUE(second->isExpanded());
    second->setMethod(VectorMethod::Components);
    auto components=second->findChildren<ExpressionSpinEdit*>();
    ExpressionSpinEdit* iField=nullptr;
    for (auto* field:components) if (field->property("vectorComponent").toBool()) {
        if (field->accessibleName()=="I") iField=field;
        field->setText(field->accessibleName()=="I"?"2 * 3":"0");
    }
    ASSERT_NE(iField,nullptr);
    emit iField->editingFinished();
    EXPECT_EQ(iField->text(),"2 * 3");
    EXPECT_DOUBLE_EQ(second->componentsIJK().x,6);
    EXPECT_NEAR(second->result().dir.x,1,1e-8);
    const double before=ov().primaryValueMm;
    EXPECT_NEAR(before,63.4349488,1e-5);
    emit window.viewport3D()->vectorArrowDoubleClicked("ang.v1");
    expectValue(180-before);
    EXPECT_TRUE(a->result().reversed);

    a->setExpanded(true);
    a->setMethod(VectorMethod::PointAndFace);
    pick("ang.v1.pt",point(plane.exactPickPoint+plane.direction*5));
    pick("ang.v1.face",plane);
    ASSERT_TRUE(a->result().valid);
    EXPECT_GT(a->result().dir.dot(plane.direction),.999);
    for (auto* button:a->findChildren<QToolButton*>()) if (button->text()=="点到面垂向") button->click();
    EXPECT_LT(a->result().dir.dot(plane.direction),-.999);
    a->setMethod(VectorMethod::FaceNormal);
    pick("ang.v1.normFace",freeform);
    EXPECT_TRUE(a->result().valid);
    EXPECT_GT(a->result().dir.dot(freeform.direction),.999);
    a->setMethod(VectorMethod::EdgeOrAxis);
    pick("ang.v1.edgeAxis",edgeRef(*b,1));
    EXPECT_TRUE(a->result().valid);
    auto frame=CoordinateSystem::worldYZ();
    window.viewport3D()->setWcsFrame(frame);
    a->setMethod(VectorMethod::CoordAxis);
    a->setCsys(VcCsys::WCS);
    EXPECT_GT(a->result().dir.dot(frame.zAxis),.999);
    a->setCsys(VcCsys::ABS);
    EXPECT_GT(a->result().dir.z,.999);
}


TEST_F(V42, InferredVector_ReplacesGeometryAndWaitsForDistinctSecondPoint) {
    const auto cylinder=ModelingOps::makeCylinder(CoordinateSystem::worldYZ(),10,16);
    ASSERT_TRUE(cylinder.ok());
    const auto tag=add(*cylinder.value);
    const auto* body=window.partDoc().findBody(tag);
    ASSERT_NE(body,nullptr);
    const int plane=faceOfKind(*body,AnalyticSurfaceKind::Plane);
    const int side=faceOfKind(*body,AnalyticSurfaceKind::Cylinder);
    int rim=0,line=0;
    for (int i=1;i<=body->brep.edgeCount();++i) {
        const auto kind=body->brep.inspectEdge(i).kind;
        if (kind==AnalyticCurveKind::Circle) rim=i;
        if (kind==AnalyticCurveKind::Line) line=i;
    }
    ASSERT_TRUE(plane && side && rim && line);
    ASSERT_GE(body->brep.vertexCount(),2);
    const auto circle=body->brep.inspectEdge(rim), straight=body->brep.inspectEdge(line);
    auto vertex=[&](int index) {
        auto ref=body->brep.makeVertexRef(index,tag);
        ref.sceneBodyTag=body->bodyTag;
        return ref;
    };
    const auto p1=vertex(1),p2=vertex(2);
    open();
    controller->switchMode(M::Angle);
    auto* editor=panel->vectorConstructor("ang.v1");
    editor->setExpanded(true);
    editor->setMethod(VectorMethod::Inferred);
    auto* ref=collector("ang.v1.ref");
    ASSERT_NE(ref,nullptr);
    panel->activateCollector(ref->slotKey());
    auto sendPick=[&](const TopoRef& r) {
        ASSERT_EQ(panel->activeCollector(),ref);
        emit window.viewport3D()->entityPicked(r,false);
        EXPECT_EQ(editor->method(),VectorMethod::Inferred);
    };
    auto expectSingle=[&](const TopoRef& r,Vec3 direction) {
        sendPick(r);
        ASSERT_TRUE(editor->result().valid);
        EXPECT_EQ(ref->selectedRefs().size(),1u);
        EXPECT_NEAR(editor->result().dir.dot(direction.normalized()),1.,1e-8);
    };
    expectSingle(faceRef(*body,plane),body->brep.inspectFaceFast(plane).outwardNormal);
    expectSingle(faceRef(*body,side),body->brep.inspectFaceFast(side).localFrame.zAxis);
    expectSingle(edgeRef(*body,rim),circle.axisDir);
    EXPECT_NEAR((editor->result().base-circle.centerPt).length(),0.,1e-8);
    expectSingle(edgeRef(*body,line),straight.endPt-straight.startPt);
    sendPick(p1);
    QTest::qWait(180); // A previous successful inference must not close this pending editor.
    EXPECT_TRUE(editor->isExpanded());
    EXPECT_FALSE(editor->result().valid);
    EXPECT_FALSE(panel->currentStepCue().ready);
    EXPECT_TRUE(panel->currentStepCue().instruction.contains("第 2 个点"));
    sendPick(p1);
    EXPECT_TRUE(ref->pendingSecondPoint());
    auto* banner=panel->findChild<QLabel*>("NxStatusBanner");
    ASSERT_NE(banner,nullptr);
    EXPECT_TRUE(banner->text().contains("两点重合"));
    sendPick(p2);
    ASSERT_EQ(ref->selectedRefs().size(),2u);
    ASSERT_TRUE(editor->result().valid);
    EXPECT_NEAR((editor->result().base-p1.centroid).length(),0.,1e-8);
    EXPECT_NEAR(editor->result().dir.dot((p2.centroid-p1.centroid).normalized()),1.,1e-8);
    sendPick(point({3,4,5}));
    EXPECT_TRUE(ref->pendingSecondPoint());
    expectSingle(edgeRef(*body,rim),circle.axisDir);
    sendPick(point({3,4,5}));
    sendPick(point({6,8,5}));
    ASSERT_TRUE(editor->result().valid);
    EXPECT_NEAR(editor->result().dir.y,.8,1e-8);
    QTest::qWait(180);
    EXPECT_FALSE(editor->isExpanded());
    EXPECT_TRUE(panel->vectorConstructor("ang.v2")->isExpanded());
}

TEST(AdaptiveVector, EllipseSnapsAndTangentInAssemblyCoordinates) {
    const gp_Elips ellipse(gp_Ax2(gp_Pnt(1,2,3),gp_Dir(0,0,1)),6,3);
    const BrepBody arc(BRepBuilderAPI_MakeEdge(ellipse,0.,pi*.5).Shape());
    const auto edge=arc.inspectEdge(1);
    ASSERT_EQ(edge.kind,AnalyticCurveKind::Ellipse);
    auto xf=RigidTransform::axisAngle({}, {0,1,0},pi/2);
    xf.trans={19,-3,5};
    ResolvedEntityInput input;
    input.body=&arc;
    input.worldXf=xf;
    input.ref=arc.makeEdgeRef(1);
    input.ref.hasExactPickPoint=true;
    input.ref.exactPickPoint=xf.applyPoint(edge.startPt);
    UgVectorSpec spec;
    spec.primaryRef=input;
    auto dir=AnalysisOps::resolveVector(spec);
    ASSERT_TRUE(dir.valid);
    EXPECT_NE(dir.summaryZh.find("椭圆平面法向"),std::string::npos);
    EXPECT_NEAR(dir.unitDir.x,1.,1e-8);
    EXPECT_NEAR((dir.anchorWorld-xf.applyPoint(edge.centerPt)).length(),0.,1e-8);
    // Both picks deliberately retain the same obsolete exact point.
    spec.primaryRef->ref.pointSnap="center";
    EXPECT_FALSE(AnalysisOps::resolveVector(spec).valid);
    spec.secondaryRef=input;
    spec.secondaryRef->ref.pointSnap="mid";
    dir=AnalysisOps::resolveVector(spec);
    ASSERT_TRUE(dir.valid);
    EXPECT_NEAR((dir.anchorWorld-xf.applyPoint(edge.centerPt)).length(),0.,1e-8);
    EXPECT_NEAR(dir.unitDir.dot(xf.applyVector(edge.midPt-edge.centerPt).normalized()),1.,1e-8);
    spec.secondaryRef->ref.pointSnap="center";
    EXPECT_FALSE(AnalysisOps::resolveVector(spec).valid);
    spec.secondaryRef->ref.pointSnap="exact";
    spec.secondaryRef->ref.exactPickPoint=dir.anchorWorld+Vec3{0.,0.,5e-7};
    EXPECT_FALSE(AnalysisOps::resolveVector(spec).valid);
    spec.secondaryRef->ref.exactPickPoint=dir.anchorWorld+Vec3{0.,0.,2e-6};
    EXPECT_TRUE(AnalysisOps::resolveVector(spec).valid);
    const auto spline=CurveSurfaceOps::makeStudioSplineThroughPoints({{0,0,0},{3,6,0},{9,7,1},{12,4,2}});
    ASSERT_TRUE(spline.ok());
    input.body=&*spline.value;
    input.ref=input.body->makeEdgeRef(1);
    const auto curve=input.body->inspectEdge(1);
    input.ref.hasExactPickPoint=true;
    input.ref.exactPickPoint=xf.applyPoint(curve.startPt);
    spec.primaryRef=input;
    spec.secondaryRef.reset();
    dir=AnalysisOps::resolveVector(spec);
    ASSERT_TRUE(dir.valid);
    EXPECT_NEAR(dir.unitDir.dot(xf.applyVector(input.body->curveTangentAtPoint(1,curve.startPt))),1.,1e-8);
    EXPECT_LT(std::abs(dir.unitDir.dot(xf.applyVector(curve.midTangent))),.99);
}

TEST(AdaptiveVector, TorusUsesAxisAndSphereUsesPickedNormal) {
    const auto torus=ModelingOps::makeTorus(CoordinateSystem::worldZX(),15,2);
    const auto sphere=ModelingOps::makeSphere({1,2,3},10);
    ASSERT_TRUE(torus.ok() && sphere.ok());
    ResolvedEntityInput input;
    input.body=&*torus.value;
    input.ref=input.body->makeFaceRef(1);
    UgVectorSpec spec;
    spec.primaryRef=input;
    auto dir=AnalysisOps::resolveVector(spec);
    ASSERT_TRUE(dir.valid);
    EXPECT_NEAR(dir.unitDir.y,1.,1e-8);
    EXPECT_NEAR(dir.anchorWorld.length(),0.,1e-8);
    input.body=&*sphere.value;
    input.ref=input.body->makeFaceRef(1);
    input.ref.hasExactPickPoint=true;
    input.ref.exactPickPoint={1,2,3+input.body->inspectFaceFast(1).radius};
    spec.primaryRef=input;
    dir=AnalysisOps::resolveVector(spec);
    ASSERT_TRUE(dir.valid);
    EXPECT_NEAR(dir.unitDir.z,1.,1e-8);
    EXPECT_NEAR((dir.anchorWorld-input.ref.exactPickPoint).length(),0.,1e-8);
}

TEST_F(V42, CylindricalFaces_SameSolidWallAndPerpendicularAxes) {
    const auto cylinder=ModelingOps::makeCylinder({},10,20);
    ASSERT_TRUE(cylinder.ok());
    HoleParams bore;
    bore.diameterMm=6;
    bore.centers={{0,0,20}};
    bore.throughAll=true;
    const auto tube=ModelingOps::makeHoles(*cylinder.value,bore);
    ASSERT_TRUE(tube.ok()) << tube.message;
    const auto tubeTag=add(*tube.value);
    // Rotate around X so the two outer faces have parallel normals at
    // their mid-UV samples, while their axes are perpendicular.
    auto rotation=RigidTransform::axisAngle({}, {1,0,0},pi/2);
    rotation.trans={30,0,0};
    const auto crossTag=add(cylinder.value->transformed(rotation));
    const auto* sleeve=window.partDoc().findBody(tubeTag);
    const auto* cross=window.partDoc().findBody(crossTag);
    ASSERT_NE(sleeve,nullptr);
    ASSERT_NE(cross,nullptr);
    int inner=0,outer=0;
    for (int i=1;i<=sleeve->brep.faceCount();++i) {
        const auto info=sleeve->brep.inspectFaceFast(i);
        if (info.kind!=AnalyticSurfaceKind::Cylinder) continue;
        if (std::abs(info.radius-3)<1e-6) inner=i;
        if (std::abs(info.radius-5)<1e-6) outer=i;
    }
    const int side=faceOfKind(*cross,AnalyticSurfaceKind::Cylinder);
    ASSERT_GT(inner,0);
    ASSERT_GT(outer,0);
    ASSERT_GT(side,0);
    const auto outside=faceRef(*sleeve,outer);
    const auto inside=faceRef(*sleeve,inner);
    const auto transverse=faceRef(*cross,side);
    open();
    panel->setEnumIndex("dist.method",3);
    set("dist.obj1",{outside});
    set("dist.obj2",{inside});
    expectValue(0);
    EXPECT_TRUE(std::any_of(ov().labels.begin(),ov().labels.end(),[](const auto& l){
        return l.main.contains("最小壁厚 2.00");
    }));
    controller->switchMode(M::Angle);
    panel->setEnumIndex("ang.method",2);
    set("ang.obj1",{outside});
    set("ang.obj2",{transverse});
    expectValue(90);
}

TEST_F(V42, SixMeasureModes_AccuracyAndViewportOverlayV2Primitives) {
    auto box=ModelingOps::makeBlock({0,0,0},10,20,30);
    auto cyl=ModelingOps::makeCylinder(CoordinateSystem::worldXY(),10,10);
    ASSERT_TRUE(box.ok() && cyl.ok());
    const auto blockTag=add(*box.value),c1=add(*cyl.value),c2=add(cyl.value->transformed(RigidTransform::translation({20,0,0})));
    const auto& block=*window.partDoc().findBody(blockTag);
    const auto& cylinder=*window.partDoc().findBody(c1);
    const auto& other=*window.partDoc().findBody(c2);
    auto round=faceRef(cylinder,faceOfKind(cylinder,AnalyticSurfaceKind::Cylinder));
    auto round2=faceRef(other,faceOfKind(other,AnalyticSurfaceKind::Cylinder));
    open();
    auto A=point({0,0,0}),B=point({3,4,12});
    set("dist.obj1",{A});
    set("dist.obj2",{B});
    expectValue(13);
    EXPECT_TRUE(ov().isDualEntity);
    ASSERT_GE(ov().segs.size(),4u);
    panel->setEnumIndex("dist.method",1);
    expectValue(13);
    panel->setEnumIndex("dist.method",2);
    panel->vectorConstructor("dist.projVec")->setMethod(VectorMethod::CoordAxis);
    expectValue(12);
    ASSERT_EQ(ov().segs.size(),4u);
    EXPECT_EQ(ov().segs[0].style,Qt::DashDotLine);
    EXPECT_EQ(ov().segs[0].color,OverlayColor::Amber);
    EXPECT_TRUE(ov().segs[1].arrowA && ov().segs[1].arrowB);
    EXPECT_EQ(ov().segs[2].style,Qt::DashLine);
    EXPECT_EQ(ov().segs[3].color,OverlayColor::Slot2);
    EXPECT_TRUE(hasMarker(ov(),MarkerShape::RightAngle));
    ASSERT_EQ(ov().arrows.size(),1u);
    EXPECT_EQ(ov().arrows[0].vcKey,"dist.projVec");
    panel->setEnumIndex("dist.method",3);
    set("dist.obj1",{round}); set("dist.obj2",{round2});
    expectValue(20);
    EXPECT_TRUE(ov().hasCenterAxis);
    EXPECT_NEAR((ov().centerA-ov().centerB).length(),20,1e-6);
    ASSERT_FALSE(ov().labels.empty());
    EXPECT_TRUE(std::any_of(ov().labels.begin(),ov().labels.end(),[](const auto& l){return l.main.contains("最小间隙 10.00");}));
    const auto plane=faceRef(block,1);
    panel->setEnumIndex("dist.method",4);
    set("dist.obj1",{point(plane.exactPickPoint+plane.direction*7)});set("dist.obj2",{plane});
    expectValue(7);
    EXPECT_TRUE(hasMarker(ov(),MarkerShape::PlaneGlyph));

    controller->switchMode(M::Angle);
    for (const auto key:{"ang.v1","ang.v2"}) panel->vectorConstructor(key)->setMethod(VectorMethod::TwoPoints);
    set("ang.v1.p1",{A});set("ang.v1.p2",{point({1,0,1})});
    set("ang.v2.p1",{A});set("ang.v2.p2",{point({0,1,1})});
    expectValue(60);
    ASSERT_GE(ov().arrows.size(),2u);
    ASSERT_EQ(ov().arcs.size(),1u);
    EXPECT_TRUE(ov().arcs[0].fillSector);
    panel->findChild<QCheckBox*>("ang.projected")->setChecked(true);
    expectValue(90);
    EXPECT_EQ(ov().quads.size(),1u);
    EXPECT_NEAR(ov().arcs.front().e1.z,0,1e-8);
    panel->findChild<QCheckBox*>("ang.projected")->setChecked(false);
    panel->setEnumIndex("ang.display",2);
    expectValue(300);
    EXPECT_EQ(ov().arcs.size(),2u);
    panel->setEnumIndex("ang.display",0);
    panel->setEnumIndex("ang.method",1);
    set("ang.vertex",{A});set("ang.ray1",{point({1,0,0})});set("ang.ray2",{point({0,1,0})});
    expectValue(90);
    EXPECT_TRUE(hasMarker(ov(),MarkerShape::Ring));
    panel->setEnumIndex("ang.method",2);
    int edge=1;
    while (edge<=block.brep.edgeCount() && std::abs(block.brep.inspectEdge(edge).midTangent.dot(plane.direction))>.001) ++edge;
    ASSERT_LE(edge,block.brep.edgeCount());
    set("ang.obj1",{plane});set("ang.obj2",{edgeRef(block,edge)});
    expectValue(0);

    controller->switchMode(M::Body);
    panel->setEnumIndex("body.densitySrc",1);
    panel->setEnumIndex("body.densityPreset",3);
    set("body.bodies",{bodyRef(cylinder),bodyRef(other)});
    const double volume=500*pi;
    expectValue(volume/1000);
    EXPECT_NEAR(ov().pointA.x,10,1e-6);
    EXPECT_NEAR(ov().pointA.z,5,1e-6);
    EXPECT_TRUE(hasMarker(ov(),MarkerShape::Cog));
    ASSERT_EQ(ov().boxes.size(),1u);
    EXPECT_NEAR(ov().boxes[0].len[0],30,1e-4);
    EXPECT_NEAR(ov().boxes[0].len[2],10,1e-4);
    EXPECT_TRUE(ov().boxes[0].dims);
    EXPECT_TRUE(ov().subBadgeText.contains(QString::number(volume*.0027,'f',3)+" g"));

    controller->switchMode(M::Face);
    set("face.faces",{round,round2});
    expectValue(200*pi,.001);
    EXPECT_TRUE(hasMarker(ov(),MarkerShape::Target));
    ASSERT_GE(ov().arrows.size(),1u);
    EXPECT_TRUE(std::any_of(ov().labels.begin(),ov().labels.end(),[](const auto& l){return l.main.startsWith("Rmin 5.");}));
    EXPECT_TRUE(std::any_of(ov().labels.begin(),ov().labels.end(),[](const auto& l){return l.main=="Rmax ∞";}));
    panel->findChild<QCheckBox*>("face.useDraft")->setChecked(true);
    EXPECT_FALSE(ov().arcs.empty());

    controller->switchMode(M::Curve);
    int circle=1;
    while (circle<=cylinder.brep.edgeCount() && cylinder.brep.inspectEdge(circle).kind!=AnalyticCurveKind::Circle) ++circle;
    ASSERT_LE(circle,cylinder.brep.edgeCount());
    set("curve.edges",{edgeRef(cylinder,circle)});
    expectValue(10*pi);
    EXPECT_TRUE(hasMarker(ov(),MarkerShape::CenterCross));
    const auto boundary=block.brep.faceBoundaryEdges(1);
    ASSERT_GE(boundary.size(),2u);
    set("curve.edges",{edgeRef(block,boundary[0]),edgeRef(block,boundary[1])});
    expectValue(block.brep.inspectEdge(boundary[0]).lengthMm+block.brep.inspectEdge(boundary[1]).lengthMm);
    EXPECT_TRUE(std::any_of(ov().segs.begin(),ov().segs.end(),[](const auto& s){return s.style==Qt::DashLine;}));

    controller->switchMode(M::Point);
    auto wcs=CoordinateSystem::worldXY();wcs.origin={100,200,300};
    window.viewport3D()->setWcsFrame(wcs);
    set("point.pt",{point({103,204,312})});
    EXPECT_TRUE(hasMarker(ov(),MarkerShape::Target));
    EXPECT_FALSE(panel->readoutCard("point.card")->isVisible());
    auto* coord=panel->findChild<DataTableBox*>("point.coords");
    ASSERT_EQ(coord->columnCount(),3);
    ASSERT_EQ(coord->rowCount(),3);
    EXPECT_EQ(coord->item(2,1)->text(),"312.0000");
    EXPECT_EQ(coord->item(2,2)->text(),"12.0000");
    panel->setEnumIndex("point.method",1);
    set("point.body",{bodyRef(block)});
    expectValue(30);
    EXPECT_TRUE(hasMarker(ov(),MarkerShape::PlaneGlyph));
    EXPECT_EQ(ov().arrows.front().vcKey,"point.dirVec");
    panel->setEnumIndex("point.extKind",1);
    expectValue(0);

    emit panel->okRequested();
    window.createNewPartTab("ColdMass");
    TopoDS_Compound compound;
    BRep_Builder builder;
    builder.MakeCompound(compound);
    for (int i=0;i<40;++i) {
        auto cube=ModelingOps::makeBlock({i*2.,0,0},1,1,1);
        ASSERT_TRUE(cube.ok());
        builder.Add(compound,cube.value->shape());
    }
    auto coldTag=add(BrepBody(compound));
    const auto& cold=*window.partDoc().findBody(coldTag);
    ASSERT_GT(cold.brep.faceCount(),200);
    ASSERT_FALSE(AnalysisOps::hasCachedMassProperties(cold.brep));
    open();
    EXPECT_FALSE(AnalysisOps::hasCachedMassProperties(cold.brep));
    emit panel->cancelRequested();
    EXPECT_FALSE(AnalysisOps::hasCachedMassProperties(cold.brep));
    window.refreshAllNavigatorsAndViewport();
    auto* details=window.findChild<QTableWidget*>("UgMassDetails");
    ASSERT_NE(details,nullptr);
    ASSERT_TRUE(details->item(4,1));
    EXPECT_TRUE(details->item(4,1)->text().startsWith("≈ "));
    const int width=details->columnWidth(1);
    ASSERT_TRUE(QTest::qWaitFor([&]{return !details->item(4,1)->text().startsWith("≈ ");},10000));
    EXPECT_TRUE(AnalysisOps::hasCachedMassProperties(cold.brep));
    EXPECT_EQ(details->columnWidth(1),width);

}

TEST_F(V42, PinnedCallouts_NonOverlappingPersistAndStaleOnRegen) {
    FeatureRecord block;
    block.kind=FeatureKind::Block; block.paramsJson=R"({"dx":30,"dy":20,"dz":10})";
    auto tag=window.partDoc().addFeature(block);
    window.refreshAllNavigatorsAndViewport(true);
    open();
    controller->switchMode(M::Point);
    set("point.pt",{point({15,10,5})});
    for (int i=0;i<3;++i) QTest::keyClick(panel,Qt::Key_P,Qt::AltModifier);
    auto* view=window.viewport3D();
    ASSERT_EQ(view->pinnedMeasurements().size(),3u);
    for (int i=0;i<3;++i) EXPECT_EQ(view->pinnedMeasurements()[i].pinTag,QString("M%1").arg(i+1));
    emit panel->cancelRequested();
    ASSERT_EQ(view->pinnedMeasurements().size(),3u);
    view->repaint();
    if (!view->isValid() && QGuiApplication::platformName() == "offscreen")
        UX_WP2::paintHudOffscreen(view);
    ASSERT_TRUE(QTest::qWaitFor([&]{return UX_WP2::pinRects(view).size()==3;},1500));
    const auto rects=UX_WP2::pinRects(view);
    for (int i=0;i<3;++i) for (int j=i+1;j<3;++j) EXPECT_FALSE(rects[i].intersects(rects[j]));
    ASSERT_TRUE(window.partDoc().updateFeature(tag,R"({"dx":35,"dy":20,"dz":10})",{}));
    window.refreshAllNavigatorsAndViewport();
    for (const auto& pin:view->pinnedMeasurements()) EXPECT_TRUE(pin.stale);
    view->unpinMeasurement(view->pinnedMeasurements()[1].pinId);
    EXPECT_EQ(view->pinnedMeasurements().size(),2u);
    view->clearPinnedMeasurements();
    EXPECT_TRUE(view->pinnedMeasurements().empty());
}

TEST_F(V42, SaveMeasurementExpression_ValidationAutoIncrementAndUndo) {
    open();
    set("dist.obj1",{point({0,0,0})});set("dist.obj2",{point({3,4,0})});
    expectValue(5);
    controller->openSaveExpressionPopup();
    auto* popup=qobject_cast<SaveExpressionPopup*>(QApplication::activePopupWidget());
    ASSERT_NE(popup,nullptr);
    auto* name=qobject_cast<QLineEdit*>(QApplication::focusWidget());
    ASSERT_NE(name,nullptr);
    EXPECT_EQ(name->text(),"m_dist_1");
    name->setText("1bad");
    QTest::keyClick(name,Qt::Key_Return);
    EXPECT_FALSE(window.partDoc().expressions().has("1bad"));
    EXPECT_TRUE(popup->isVisible());
    name->setText("m_dist_1");
    QTest::keyClick(name,Qt::Key_Return);
    EXPECT_DOUBLE_EQ(window.partDoc().expressions().valueOr("m_dist_1",-1),5.);
    EXPECT_EQ(window.partDoc().undoManager().nextUndoName(),"保存测量表达式");
    controller->openSaveExpressionPopup();
    name=qobject_cast<QLineEdit*>(QApplication::focusWidget());
    ASSERT_NE(name,nullptr);
    EXPECT_EQ(name->text(),"m_dist_2");
    name->setText("m_dist_1");
    QTest::keyClick(name,Qt::Key_Return);
    ASSERT_TRUE(QApplication::activePopupWidget());
    QTest::keyClick(name,Qt::Key_Escape);
    ASSERT_TRUE(window.partDoc().performUndo());
    EXPECT_FALSE(window.partDoc().expressions().has("m_dist_1"));
    EXPECT_EQ(panel->activeCommandId(),"UG_ANALYZE_MEASURE");
    emit panel->applyRequested();
    EXPECT_TRUE(panel->collectorRefs("dist.obj1").empty());
    EXPECT_TRUE(panel->collectorRefs("dist.obj2").empty());
    EXPECT_EQ(window.viewport3D()->pinnedMeasurements().size(),1u);
}

TEST_F(V42, StepOpenVsImport_AssemblyHierarchyAndPrototypeSharing) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto path=dir.filePath("fixture.step");
    ASSERT_TRUE(writeAssembly(path));
    const int target=window.activeDocumentTabIndex(), tabs=window.documentTabCount();
    window.openDocumentPath(path,false);
    ASSERT_EQ(window.documentTabCount(),tabs+1);
    ASSERT_EQ(window.currentWorkbench(),AppWorkbench::Assemblies);
    auto components=window.assyDoc().components();
    EXPECT_EQ(components.size(),4u);
    SafeTag sub=kNullTag;
    for (const auto& c:components) if (c.isSubAssemblyNode) sub=c.instanceTag;
    ASSERT_NE(sub,kNullTag);
    std::vector<const AssemblyComponent*> bolts;
    for (const auto& c:components) if (c.parentComponentTag==sub && c.part) bolts.push_back(&c);
    ASSERT_EQ(bolts.size(),2u);
    ASSERT_EQ(bolts[0]->part,bolts[1]->part);
    const auto* b=bolts[0]->part->primarySolidBody();
    ASSERT_NE(b,nullptr);
    ASSERT_FALSE(b->mesh.empty());
    EXPECT_EQ(b->mesh.meshRevisionId,bolts[1]->part->primarySolidBody()->mesh.meshRevisionId);
    open();
    controller->switchMode(M::Distance);
    auto ref=faceRef(*b,faceOfKind(*b,AnalyticSurfaceKind::Cylinder));
    auto r1=ref,r2=ref;
    r1.componentInstanceTag=bolts[0]->instanceTag;
    r2.componentInstanceTag=bolts[1]->instanceTag;
    panel->setEnumIndex("dist.method",3);
    set("dist.obj1",{r1});set("dist.obj2",{r2});
    expectValue(5);
    emit panel->cancelRequested();
    window.activateDocumentTab(target);
    auto& part=window.partDoc();
    const auto marks=part.undoManager().undoHistoryNames().size();
    window.openDocumentPath(path,true);
    ASSERT_EQ(&window.partDoc(),&part);
    EXPECT_EQ(window.documentTabCount(),tabs+1);
    EXPECT_EQ(part.activeBodies().size(),3u);
    EXPECT_EQ(std::count_if(part.features().begin(),part.features().end(),[](const auto& f){return f.kind==FeatureKind::ImportedBody;}),3);
    EXPECT_EQ(part.undoManager().undoHistoryNames().size(),marks+1);
    EXPECT_EQ(part.undoManager().nextUndoName(),"导入 STEP（3 个实体）");
    bool bodyColor=false,faceColor=false;
    for (const auto& body:part.activeBodies()) {
        const auto props=part.layers().objectProps(body.bodyTag);
        bodyColor|=props.hasCustomColor;
        faceColor|=!props.faceColors.empty();
    }
    EXPECT_TRUE(bodyColor && faceColor);
    EXPECT_TRUE(part.performUndo());
    EXPECT_TRUE(part.activeBodies().empty());
    window.activateDocumentTab(tabs);
    ASSERT_EQ(window.currentWorkbench(),AppWorkbench::Assemblies);
    window.openDocumentPath(path,true);
    EXPECT_EQ(window.documentTabCount(),tabs+2);
    EXPECT_EQ(window.currentWorkbench(),AppWorkbench::Modeling);
    EXPECT_EQ(window.partDoc().activeBodies().size(),3u);
}

TEST_F(V42, AsyncImportProgressAndCancellation) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    auto path=dir.filePath("fasteners.stp");
    ASSERT_TRUE(writeAssembly(path,60));
    const int tabs=window.documentTabCount();
    const auto marks=window.partDoc().undoManager().undoHistoryNames();
    window.openDocumentPathAsync(QFileInfo::exists(housing)?housing:path,true);
    ASSERT_TRUE(window.isImportInProgress());
    const auto* v=window.viewport3D();
    EXPECT_TRUE(v->importProgressState().titleText.startsWith("正在导入"));
    if (QFileInfo::exists(housing)) {
        auto* card=v->findChild<QWidget*>("NxImportProgressCard");
        ASSERT_NE(card,nullptr);
        EXPECT_FALSE(card->isVisible());
        EXPECT_TRUE(QTest::qWaitFor([&]{return card->isVisible() && v->importProgressState().percent>0;},2500));
        ASSERT_TRUE(window.isImportInProgress());
    }
    QElapsedTimer timer;
    timer.start();
    emit window.viewport3D()->importCancelRequested();
    EXPECT_LT(elapsedMs(timer),300.);
    EXPECT_TRUE(window.waitForPendingImport(300));
    EXPECT_EQ(window.documentTabCount(),tabs);
    EXPECT_EQ(window.partDoc().undoManager().undoHistoryNames(),marks);
    EXPECT_TRUE(window.partDoc().activeBodies().empty());
    EXPECT_FALSE(v->importProgressState().visible);
    window.openDocumentPathAsync(path,false);
    ASSERT_TRUE(window.waitForPendingImport(60000));
    EXPECT_EQ(window.documentTabCount(),tabs+1);
    EXPECT_EQ(window.currentWorkbench(),AppWorkbench::Assemblies);
    EXPECT_TRUE(v->importProgressState().finished || !v->importProgressState().visible);
}


TEST_F(V42, RealCustomerHousingStep_EndToEndPerformanceAndZeroFreezeGate) {
    if (!QFileInfo::exists(housing)) GTEST_SKIP()<<"Read-only customer fixture is unavailable";
    std::vector<std::pair<std::string,double>> timings;
    struct PrintTimes {
        const std::vector<std::pair<std::string,double>>& times;
        ~PrintTimes() {
            std::cout<<"\n外壳评估.stp\n"<<std::left<<std::setw(35)<<"Operation"<<"Time (ms)\n";
            for (const auto& [label,ms]:times)
                std::cout<<std::left<<std::setw(35)<<label<<std::right<<std::fixed<<std::setprecision(3)<<ms<<'\n';
        }
    } print{timings};
    QElapsedTimer timer;
    timer.start();
    QElapsedTimer heartbeat;
    heartbeat.start();
    double longestGap=0.;
    QTimer sample;
    sample.setTimerType(Qt::PreciseTimer);
    sample.setInterval(5);
    QObject::connect(&sample,&QTimer::timeout,&window,[&] {
        longestGap=std::max(longestGap,elapsedMs(heartbeat));
        heartbeat.restart();
    });
    sample.start();
    window.openDocumentPathAsync(housing,false);
    ASSERT_TRUE(window.waitForPendingImport(120000));
    sample.stop();
    longestGap=std::max(longestGap,elapsedMs(heartbeat));
    timings.emplace_back("STEP open, tessellation and commit",elapsedMs(timer));
    timings.emplace_back("Maximum UI heartbeat interval",longestGap);
    EXPECT_LT(longestGap,50.);

    ASSERT_EQ(window.currentWorkbench(),AppWorkbench::Modeling);
    const auto& bodies=window.partDoc().activeBodies();
    ASSERT_EQ(bodies.size(),2u);
    int faces=0,edges=0;
    struct Surface { const SceneBodyObject* body=nullptr; int index=0; Ray3D ray; };
    std::array<Surface,2> samples{};
    for (const auto& b:bodies) {
        faces+=b.brep.faceCount(); edges+=b.brep.edgeCount();
        for (int i=1;i<=b.brep.faceCount();++i) {
            if (samples[0].body && samples[1].body) break;
            const auto kind=b.brep.inspectFaceFast(i).kind;
            const int s=kind==AnalyticSurfaceKind::BSpline?0:kind==AnalyticSurfaceKind::Revolution?1:-1;
            if (s<0 || samples[s].body) continue;
            const auto& range=b.mesh.faceRanges.at(i);
            for (unsigned j=0;j+2<range.indexCount;j+=3) {
                auto vertex=[&](unsigned k) {
                    const auto& v=b.mesh.vertices.at(b.mesh.indices.at(range.firstIndex+j+k));
                    return Vec3{v.px,v.py,v.pz};
                };
                auto a=vertex(0),c=vertex(1),d=vertex(2);
                const auto normal=(c-a).cross(d-a);
                if (normal.lengthSq()<1e-12) continue;
                const auto n=normal.normalized();
                samples[s]={&b,i,{(a+c+d)/3+n*.02,-n}};
                break;
            }
        }
    }
    EXPECT_EQ(faces,6020);EXPECT_EQ(edges,12795);
    ASSERT_TRUE(samples[0].body && samples[1].body);
    window.viewport3D()->clearSelection();
    QApplication::processEvents();
    timer.restart();
    open();
    emit panel->cancelRequested();
    timings.emplace_back("Measure open and cancel",elapsedMs(timer));
    EXPECT_LT(timings.back().second,15.);
    timer.restart();
    window.executeCommand("UG_MODELING_EXTRUDED_FEATURE");
    ASSERT_EQ(window.blockUiPanel()->activeCommandId(),"UG_MODELING_EXTRUDED_FEATURE");
    emit window.blockUiPanel()->cancelRequested();
    timings.emplace_back("Extrude open and cancel",elapsedMs(timer));
    EXPECT_LT(timings.back().second,25.);

    auto rayPick=[&](const Surface& s)->std::optional<TopoRef> {
        const auto& b=*s.body;
        const auto hits=Tessellator::pickBody(b.bodyTag,b.name,b.brep,b.mesh,s.ray,.001,true,false,false);
        for (const auto& hit:hits) if (hit.kind==SubshapeKind::Face && hit.subshapeIndex==s.index) {
            auto ref=faceRef(b,s.index);
            ref.hasExactPickPoint=true;
            ref.exactPickPoint=hit.hitPoint;
            ref.hasPickUV=hit.hasHitUV;
            ref.pickUV=hit.hitUV;
            return ref;
        }
        return {};
    };
    timer.restart();
    auto firstHit=rayPick(samples[0]);
    timings.emplace_back("BSpline BVH ray cast",elapsedMs(timer));
    ASSERT_TRUE(firstHit.has_value());
    EXPECT_LT(timings.back().second,2.);
    open();
    auto measuredPick=[&](const QString& key,const Surface& surface,const std::string& label) {
        panel->activateCollector(key);
        timer.restart();
        auto ref=rayPick(surface);
        ASSERT_TRUE(ref.has_value());
        emit window.viewport3D()->entityPicked(*ref,false);
        timings.emplace_back(label,elapsedMs(timer));
        EXPECT_LT(timings.back().second,20.);
        EXPECT_TRUE(ov().active);
        EXPECT_EQ(ov().schema,2);
        EXPECT_TRUE(std::isfinite(ov().primaryValueMm));
    };
    controller->switchMode(M::Face);
    for (int i=0;i<2;++i) {
        measuredPick("face.faces",samples[i],i?"Revolution area and curvature":"BSpline area and curvature");
        EXPECT_GT(ov().primaryValueMm,0.);
        for (QString key:{"Rmin","Rmax"})
            EXPECT_TRUE(std::any_of(ov().labels.begin(),ov().labels.end(),[&](const auto& l){return l.main.startsWith(key);}));
    }
    controller->switchMode(M::Distance);
    panel->setEnumIndex("dist.method",2);
    panel->vectorConstructor("dist.projVec")->setMethod(VectorMethod::CoordAxis);
    set("dist.obj1",{point(firstHit->exactPickPoint+Vec3{0,0,10})});
    measuredPick("dist.obj2",samples[0],"BSpline projected distance");
    expectValue(10,1e-4);
    measuredPick("dist.obj2",samples[1],"Revolution projected distance");
    EXPECT_TRUE(hasMarker(ov(),MarkerShape::RightAngle));
    controller->switchMode(M::Angle);
    auto* a=panel->vectorConstructor("ang.v1");
    panel->vectorConstructor("ang.v2")->setMethod(VectorMethod::CoordAxis);
    a->setExpanded(true);a->setMethod(VectorMethod::FaceNormal);
    measuredPick("ang.v1.normFace",samples[0],"BSpline local-normal angle");
    ASSERT_TRUE(a->result().valid);
    measuredPick("ang.v1.normFace",samples[1],"Revolution local-normal angle");
    ASSERT_TRUE(a->result().valid);
    EXPECT_GE(ov().arrows.size(),2u);
    EXPECT_FALSE(ov().arcs.empty());
}

bool writeOffOriginCreoStyleStepAssembly(const QString& path) {
    // Off-origin product around (7000, 400, 100) + a Creo-style suppressed empty prototype!
    auto baseBlock = ModelingOps::makeBlock({7000.0, 400.0, 100.0}, 80.0, 60.0, 20.0);
    auto pinCyl = ModelingOps::makeCylinder(
        CoordinateSystem{{7040.0, 430.0, 120.0}, {1, 0, 0}, {0, 1, 0}, {0, 0, 1}}, 12.0, 10.0);
    if (!baseBlock.ok() || !pinCyl.ok()) return false;

    auto app = XCAFApp_Application::GetApplication();
    occ::handle<TDocStd_Document> doc;
    app->NewDocument("MDTV-XCAF", doc);
    auto shapes = XCAFDoc_DocumentTool::ShapeTool(doc->Main());

    const auto root = shapes->NewShape();
    const auto subModule = shapes->NewShape();
    const auto emptySubAssy = shapes->NewShape();
    const auto baseLbl = shapes->AddShape(baseBlock.value->shape(), false);
    const auto pinLbl = shapes->AddShape(pinCyl.value->shape(), false);

    // Geometryless empty compound prototype (simulates Creo's AXIS2_PLACEMENT_3D-only suppressed part)
    TopoDS_Compound emptyComp;
    BRep_Builder builder;
    builder.MakeCompound(emptyComp);
    const auto suppressedProto = shapes->NewShape();
    shapes->SetShape(suppressedProto, emptyComp);

    TDataStd_Name::Set(root, "LCD_ROOT_ASSY");
    TDataStd_Name::Set(subModule, "MIN_LEAF_SUBASSY");
    TDataStd_Name::Set(emptySubAssy, "EMPTY_SUPPRESSED_SUBASSY");
    TDataStd_Name::Set(baseLbl, "LCD_FRAME");
    TDataStd_Name::Set(pinLbl, "LCD_PIN");
    TDataStd_Name::Set(suppressedProto, "COF_ZHEWAN_SUPPRESSED");

    shapes->AddComponent(root, baseLbl, TopLoc_Location());
    shapes->AddComponent(root, subModule, TopLoc_Location());
    shapes->AddComponent(subModule, pinLbl, TopLoc_Location());
    shapes->AddComponent(root, suppressedProto, TopLoc_Location());
    shapes->AddComponent(root, emptySubAssy, TopLoc_Location());
    shapes->AddComponent(emptySubAssy, suppressedProto, TopLoc_Location());
    shapes->UpdateAssemblies();

    STEPCAFControl_Writer writer;
    writer.SetNameMode(true);
    const bool ok = writer.Transfer(doc, STEPControl_AsIs) &&
                    writer.Write(path.toStdString().c_str()) == IFSelect_RetDone;
    app->Close(doc);
    return ok;
}

TEST_F(V42, StepOpenAndImport_CreoEmptyPrototypesSkippedAndDatumCsysAutoCentered) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString stepPath = dir.filePath("off_origin_creo_assy.stp");
    ASSERT_TRUE(writeOffOriginCreoStyleStepAssembly(stepPath));

    // 1. Open STEP as Assembly: skips empty prototypes & centers assembly reference CSYS on [7000..7080, 400..460, 100..130]
    window.openDocumentPath(stepPath, false);
    ASSERT_EQ(window.currentWorkbench(), AppWorkbench::Assemblies);
    const Vec3 expectedCenter{7040.0, 430.0, 115.0};
    const Vec3 assyCsysOrigin = window.assyDoc().referenceCsys().origin;
    EXPECT_NEAR(assyCsysOrigin.x, expectedCenter.x, 1.0);
    EXPECT_NEAR(assyCsysOrigin.y, expectedCenter.y, 1.0);
    EXPECT_NEAR(assyCsysOrigin.z, expectedCenter.z, 1.0);
    EXPECT_NEAR((window.viewport3D()->wcsFrame().origin - assyCsysOrigin).length(), 0.0, 1e-6);

    // 2. Import STEP into empty Part tab: merges bodies and centers primary Datum CSYS (0) & WCS!
    const int partTab = window.createNewPartTab("OffOriginImportPart");
    ASSERT_EQ(window.activeDocumentTabIndex(), partTab);
    ASSERT_TRUE(window.partDoc().activeBodies().empty());
    window.openDocumentPath(stepPath, true);
    ASSERT_EQ(window.partDoc().activeBodies().size(), 2u);
    ASSERT_FALSE(window.partDoc().activeDatums().empty());
    const Vec3 datumOrigin = window.partDoc().activeDatums().front().csys.origin;
    EXPECT_NEAR(datumOrigin.x, expectedCenter.x, 1.0);
    EXPECT_NEAR(datumOrigin.y, expectedCenter.y, 1.0);
    EXPECT_NEAR(datumOrigin.z, expectedCenter.z, 1.0);
    EXPECT_NEAR((window.viewport3D()->wcsFrame().origin - datumOrigin).length(), 0.0, 1e-6);

    // Undo cleanly restores empty part & original origin CSYS
    ASSERT_TRUE(window.partDoc().performUndo());
    EXPECT_TRUE(window.partDoc().activeBodies().empty());
    EXPECT_NEAR(window.partDoc().activeDatums().front().csys.origin.length(), 0.0, 1e-6);
}

TEST_F(V42, DatumCsys_MultiMethodResetPointNormalTwoLinesThreePlanesAndDynamicSync) {
    // Build an off-origin block [500..600] x [200..260] x [40..70]
    auto blk = ModelingOps::makeBlock({500.0, 200.0, 40.0}, 100.0, 60.0, 30.0);
    ASSERT_TRUE(blk.ok());
    add(*blk.value);
    ASSERT_EQ(window.partDoc().activeBodies().size(), 1u);
    const SceneBodyObject& b = window.partDoc().activeBodies().front();
    const std::size_t initialFeatureCount = window.partDoc().features().size();

    // Open UG_DATUM_CSYS and check zero elision at 330 px across all 6 methods
    window.executeCommand("UG_DATUM_CSYS");
    auto* p = window.blockUiPanel();
    ASSERT_EQ(p->activeCommandId(), "UG_DATUM_CSYS");
    p->setFixedWidth(330);
    for (int m = 0; m < 6; ++m) {
        p->setEnumIndex("csysMethod", m);
        QApplication::sendPostedEvents(nullptr, QEvent::LayoutRequest);
        for (auto* c : p->findChildren<QComboBox*>()) {
            if (!c->isVisible()) continue;
            QStyleOptionComboBox opt;
            opt.initFrom(c);
            auto rect = c->style()->subControlRect(QStyle::CC_ComboBox, &opt, QStyle::SC_ComboBoxEditField, c);
            EXPECT_LE(c->fontMetrics().horizontalAdvance(c->currentText()), rect.width()) << c->currentText().toStdString();
        }
    }

    // Mode 0: Dynamic 3D WCS triad drag syncs live to ox/oy/oz and resets primary Datum CSYS in-place
    p->setEnumIndex("csysTarget", 0); // Reset primary Datum CSYS
    p->setEnumIndex("csysMethod", 0);
    CoordinateSystem dragged = CoordinateSystem::worldXY();
    dragged.origin = {550.0, 230.0, 55.0};
    emit window.viewport3D()->wcsFrameChanged(dragged);
    EXPECT_NEAR(p->evalDouble("ox", window.partDoc().expressions()), 550.0, 1e-3);
    EXPECT_NEAR(p->evalDouble("oy", window.partDoc().expressions()), 230.0, 1e-3);
    EXPECT_NEAR(p->evalDouble("oz", window.partDoc().expressions()), 55.0, 1e-3);
    emit p->okRequested();
    EXPECT_EQ(window.partDoc().features().size(), initialFeatureCount);
    EXPECT_NEAR((window.partDoc().activeDatums().front().csys.origin - Vec3{550.0, 230.0, 55.0}).length(), 0.0, 1e-4);

    // Find top (+Z), +X, and +Y planar faces, and two perpendicular top edges meeting at (600, 260, 70)
    int topFace = 0, posXFace = 0, posYFace = 0;
    for (int fi = 1; fi <= b.brep.faceCount(); ++fi) {
        const auto info = b.brep.inspectFace(fi);
        if (info.outwardNormal.z > 0.95) topFace = fi;
        else if (info.outwardNormal.x > 0.95) posXFace = fi;
        else if (info.outwardNormal.y > 0.95) posYFace = fi;
    }
    ASSERT_GT(topFace, 0);
    ASSERT_GT(posXFace, 0);
    ASSERT_GT(posYFace, 0);

    int topEdgeAlongX = 0, topEdgeAlongY = 0;
    for (int ei = 1; ei <= b.brep.edgeCount(); ++ei) {
        const auto info = b.brep.inspectEdge(ei);
        if (std::abs(info.midPt.z - 70.0) < 1e-3) {
            if (std::abs(info.midPt.y - 200.0) < 1e-3 && std::abs(info.midTangent.x) > 0.95) topEdgeAlongX = ei;
            if (std::abs(info.midPt.x - 500.0) < 1e-3 && std::abs(info.midTangent.y) > 0.95) topEdgeAlongY = ei;
        }
    }
    ASSERT_GT(topEdgeAlongX, 0);
    ASSERT_GT(topEdgeAlongY, 0);

    // Mode 1: Point + Normal (top face normal +Z, custom point (512, 218, 70))
    window.executeCommand("UG_DATUM_CSYS");
    p->setEnumIndex("csysTarget", 0);
    p->setEnumIndex("csysMethod", 1);
    for (auto* c : p->findChildren<SelectionCollectorWidget*>()) {
        if (c->slotKey() == "csysZRef") c->setSelectedRefs({faceRef(b, topFace)});
        if (c->slotKey() == "csysOriginRef") c->setSelectedRefs({point({512.0, 218.0, 70.0})});
    }
    emit p->okRequested();
    const auto d1 = window.partDoc().activeDatums().front().csys;
    EXPECT_NEAR((d1.origin - Vec3{512.0, 218.0, 70.0}).length(), 0.0, 1e-4);
    EXPECT_NEAR(d1.zAxis.z, 1.0, 1e-6);

    // Mode 2: Two Lines (topEdgeAlongX & topEdgeAlongY meeting at corner (500, 200, 70))
    window.executeCommand("UG_DATUM_CSYS");
    p->setEnumIndex("csysTarget", 0);
    p->setEnumIndex("csysMethod", 2);
    for (auto* c : p->findChildren<SelectionCollectorWidget*>()) {
        if (c->slotKey() == "csysLine1Ref") c->setSelectedRefs({edgeRef(b, topEdgeAlongX)});
        if (c->slotKey() == "csysLine2Ref") c->setSelectedRefs({edgeRef(b, topEdgeAlongY)});
    }
    emit p->okRequested();
    const auto d2 = window.partDoc().activeDatums().front().csys;
    EXPECT_NEAR((d2.origin - Vec3{500.0, 200.0, 70.0}).length(), 0.0, 1e-4);
    EXPECT_NEAR(d2.xAxis.x, 1.0, 1e-5);
    EXPECT_NEAR(d2.yAxis.y, 1.0, 1e-5);
    EXPECT_NEAR(d2.zAxis.z, 1.0, 1e-5);

    // Mode 3: Three Planes Corner Intersection (+Z=70, +X=600, +Y=260 -> corner (600, 260, 70))
    window.executeCommand("UG_DATUM_CSYS");
    p->setEnumIndex("csysTarget", 0);
    p->setEnumIndex("csysMethod", 3);
    for (auto* c : p->findChildren<SelectionCollectorWidget*>()) {
        if (c->slotKey() == "csysTriRefs") {
            c->setSelectedRefs({faceRef(b, topFace), faceRef(b, posXFace), faceRef(b, posYFace)});
        }
    }
    emit p->okRequested();
    const auto d3 = window.partDoc().activeDatums().front().csys;
    EXPECT_NEAR((d3.origin - Vec3{600.0, 260.0, 70.0}).length(), 0.0, 1e-4);
    EXPECT_NEAR(d3.xAxis.cross(d3.yAxis).dot(d3.zAxis), 1.0, 1e-6);
}

TEST_F(V42, AssemblyToModeling_DoubleClickSubAssemblyAndWorkbenchSwitchEnterInContextWorkPart) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QString stepPath = dir.filePath("subassy_switch.stp");
    ASSERT_TRUE(writeOffOriginCreoStyleStepAssembly(stepPath));

    window.openDocumentPath(stepPath, false);
    const int assyTabIdx = window.activeDocumentTabIndex();
    ASSERT_EQ(window.currentWorkbench(), AppWorkbench::Assemblies);
    ASSERT_FALSE(window.isInContextWorkPart());

    auto* assyTree = window.findChild<QTreeWidget*>("UgAssemblyNavigator");
    ASSERT_NE(assyTree, nullptr);
    QTreeWidgetItem* subAssyItem = nullptr;
    for (QTreeWidgetItemIterator it(assyTree); *it; ++it) {
        const SafeTag tag = (*it)->data(0, Qt::UserRole).toULongLong();
        if (const auto* comp = window.assyDoc().findComponent(tag); comp && comp->isSubAssemblyNode) {
            subAssyItem = *it;
            break;
        }
    }
    ASSERT_NE(subAssyItem, nullptr);

    // 1. Double-clicking a minimal sub-assembly activates its leaf component into In-Context Modeling!
    emit assyTree->itemDoubleClicked(subAssyItem, 0);
    EXPECT_EQ(window.currentWorkbench(), AppWorkbench::Modeling);
    EXPECT_TRUE(window.isInContextWorkPart());
    EXPECT_EQ(window.activeDocumentTabIndex(), assyTabIdx);
    EXPECT_FALSE(window.partDoc().activeBodies().empty());
    auto* retBtn = window.findChild<QPushButton*>("ReturnToAssemblyNavBtn");
    ASSERT_NE(retBtn, nullptr);
    EXPECT_FALSE(retBtn->isHidden());

    // 2. Return to parent assembly cleanly
    window.executeCommand("UG_ASSY_RETURN_PARENT");
    EXPECT_EQ(window.currentWorkbench(), AppWorkbench::Assemblies);
    EXPECT_FALSE(window.isInContextWorkPart());
    EXPECT_TRUE(retBtn->isHidden());

    // 3. Clicking Modeling workbench button directly while viewing a loaded Assembly tab stays on that tab in-context!
    window.switchWorkbench(AppWorkbench::Modeling);
    EXPECT_EQ(window.currentWorkbench(), AppWorkbench::Modeling);
    EXPECT_TRUE(window.isInContextWorkPart());
    EXPECT_EQ(window.activeDocumentTabIndex(), assyTabIdx);

    window.executeCommand("UG_ASSY_RETURN_PARENT");
    EXPECT_EQ(window.currentWorkbench(), AppWorkbench::Assemblies);
    EXPECT_FALSE(window.isInContextWorkPart());
}

TEST_F(V42, RealCustomerLcdAssemblyStep_OpensCleanlyCentersCsysAndEntersWorkPartModeling) {
    QString lcdStep = QStringLiteral("C:/Users/rea/Documents/rea/new-ug/test-fixtures/yg2601_lcd_assy_261111.stp");
    if (!QFileInfo::exists(lcdStep)) {
        const QString relCandidate = QDir(QCoreApplication::applicationDirPath())
            .filePath(QStringLiteral("../../../test-fixtures/yg2601_lcd_assy_261111.stp"));
        if (QFileInfo::exists(relCandidate)) lcdStep = QFileInfo(relCandidate).absoluteFilePath();
    }
    if (!QFileInfo::exists(lcdStep)) GTEST_SKIP() << "Read-only customer LCD assembly fixture is unavailable";

    window.openDocumentPathAsync(lcdStep, false);
    ASSERT_TRUE(window.waitForPendingImport(180000));
    EXPECT_FALSE(window.viewport3D()->importProgressState().failed)
        << window.viewport3D()->importProgressState().detailError.toStdString();
    ASSERT_EQ(window.currentWorkbench(), AppWorkbench::Assemblies);
    EXPECT_GE(window.assyDoc().components().size(), 25u);

    const BoundingBox3D worldBb = window.assyDoc().computeWorldBoundingBox();
    ASSERT_TRUE(worldBb.valid());
    EXPECT_NEAR((window.assyDoc().referenceCsys().origin - worldBb.center()).length(), 0.0, 1e-3);

    // Find a minimal sub-assembly node (e.g. BC_ASM_6_ASM / TP_PCBA_ASSY_ASM) and activate in-context modeling
    SafeTag subAssyTag = kNullTag;
    for (const auto& c : window.assyDoc().components()) {
        if (c.isSubAssemblyNode && window.resolveEditableLeafComponent(c.instanceTag) != kNullTag) {
            subAssyTag = c.instanceTag;
            break;
        }
    }
    ASSERT_NE(subAssyTag, kNullTag);
    auto* assyTree = window.findChild<QTreeWidget*>("UgAssemblyNavigator");
    ASSERT_NE(assyTree, nullptr);
    QTreeWidgetItem* subItem = nullptr;
    for (QTreeWidgetItemIterator it(assyTree); *it; ++it) {
        if ((*it)->data(0, Qt::UserRole).toULongLong() == subAssyTag) {
            subItem = *it;
            break;
        }
    }
    ASSERT_NE(subItem, nullptr);
    const int assyTabIdx = window.activeDocumentTabIndex();
    emit assyTree->itemDoubleClicked(subItem, 0);
    EXPECT_EQ(window.currentWorkbench(), AppWorkbench::Modeling);
    EXPECT_TRUE(window.isInContextWorkPart());
    EXPECT_EQ(window.activeDocumentTabIndex(), assyTabIdx);
    EXPECT_FALSE(window.partDoc().activeBodies().empty());

    window.executeCommand("UG_ASSY_RETURN_PARENT");
    EXPECT_EQ(window.currentWorkbench(), AppWorkbench::Assemblies);
    EXPECT_FALSE(window.isInContextWorkPart());
}
} // namespace

int main(int argc,char** argv) {
    QSurfaceFormat glFmt;
    glFmt.setRenderableType(QSurfaceFormat::OpenGL);
    glFmt.setVersion(3, 3);
    glFmt.setProfile(QSurfaceFormat::CoreProfile);
    glFmt.setDepthBufferSize(24);
    glFmt.setStencilBufferSize(8);
    glFmt.setSamples(4);
    QSurfaceFormat::setDefaultFormat(glFmt);
    QApplication app(argc,argv);
    QTemporaryDir settings;
    if (!settings.isValid()) return 2;
    QCoreApplication::setOrganizationName("UGNX-V42-Tests");
    QCoreApplication::setApplicationName("MeasureAcceptance");
    QStandardPaths::setTestModeEnabled(true);
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat,QSettings::UserScope,settings.path());
    ::testing::InitGoogleTest(&argc,argv);
    return RUN_ALL_TESTS();
}

