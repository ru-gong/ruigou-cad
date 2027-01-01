#include "ugnx/assembly/assembly_doc.h"
#include "ugnx/core/layer_manager.h"
#include "ugnx/core/material.h"
#include "ugnx/core/standards_db.h"
#include "ugnx/core/workspace_archive.h"
#include "ugnx/drafting/drawing_sheet.h"
#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/kernel/cad_exchange.h"
#include "ugnx/kernel/creo_bridge.h"
#include "ugnx/kernel/curve_surface_ops.h"
#include "ugnx/kernel/modeling_ops.h"
#include "ugnx/kernel/sheet_metal_ops.h"
#include "ugnx/kernel/sync_ops.h"
#include "ugnx/kernel/tessellator.h"
#include "ugnx/sketch/sketch_solver.h"
#include "ugnx/ui/main_window.h"
#include "ugnx/ui/measure_controller.h"
#include "ugnx/ui/viewport_hud.h"
#include "../src/kernel/creo_cache.h"
#include "../src/kernel/creo_cgf.h"
#include "../src/kernel/creo_local.h"
#include "../src/kernel/creo_psb.h"

#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepGProp.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <GProp_GProps.hxx>
#include <Poly_Triangulation.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Pln.hxx>
#include <QApplication>
#include <QCheckBox>
#include <QCryptographicHash>
#include <QDialog>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QFrame>
#include <QHostAddress>
#include <QImage>
#include <QInputDevice>
#include <QKeyEvent>
#include <QLabel>
#include <QMouseEvent>
#include <QNativeGestureEvent>
#include <QPointingDevice>
#include <QProcess>
#include <QPushButton>
#include <QRectF>
#include <QSettings>
#include <QStackedWidget>
#include <QStandardPaths>
#include <QSurfaceFormat>
#include <QTabBar>
#include <QTcpServer>
#include <QTcpSocket>
#include <QTemporaryDir>
#include <QThread>
#include <QTimer>
#include <QVariant>
#include <QWheelEvent>
#include <QtEndian>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <future>
#include <initializer_list>
#include <map>
#include <memory>
#include <numbers>
#include <set>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace {
using namespace ugnx;
using namespace ugnx::ui;
using nlohmann::json;

SafeTag commit(PartDocument& part, FeatureRecord feature) {
    const auto result = part.addFeatureAtomic(std::move(feature));
    EXPECT_TRUE(result.ok()) << result.message;
    return result.value.value_or(kNullTag);
}

SafeTag addFeature(PartDocument& part, FeatureKind kind, const char* name, const json& params) {
    FeatureRecord f;
    f.kind = kind;
    f.name = name;
    f.paramsJson = params.dump();
    return commit(part, std::move(f));
}

SafeTag addBox(PartDocument& part, const char* name, Vec3 p, Vec3 size) {
    return addFeature(part, FeatureKind::Block, name,
                      {{"corner", {p.x,p.y,p.z}}, {"dx",size.x}, {"dy",size.y}, {"dz",size.z}});
}

auto boxPart(const char* name, Vec3 p, Vec3 size) {
    auto part = std::make_shared<PartDocument>(name);
    addBox(*part, name, p, size);
    return part;
}

SafeTag extrudeRectangle(PartDocument& part, double length, double width, const char* height) {
    FeatureRecord profile;
    profile.kind = FeatureKind::Sketch;
    profile.ownedSketch = std::make_shared<Sketch>();
    profile.ownedSketch->addCenterRectangle({0,0}, length, width);
    const auto sketch = part.addFeature(std::move(profile), false);
    FeatureRecord extrusion;
    extrusion.kind = FeatureKind::Extrude;
    extrusion.parentTags = {sketch};
    extrusion.paramsJson = json{{"sketchTag",sketch}, {"endDistanceMm",height}, {"booleanMode",0}}.dump();
    return commit(part, std::move(extrusion));
}

template<class Predicate>
int findFace(const BrepBody& body, Predicate matches) {
    for (int i = 1; i <= body.faceCount(); ++i)
        if (matches(body.inspectFace(i))) return i;
    return 0;
}

TopoRef solidRef(const SceneBodyObject& body, SafeTag instance = kNullTag) {
    TopoRef ref;
    ref.kind = SubshapeKind::Solid;
    ref.sceneBodyTag = body.bodyTag;
    ref.bodyFeatureTag = body.ownerFeatureTag;
    ref.componentInstanceTag = instance;
    ref.sourceShapeRevision = body.brep.shapeRevisionId();
    return ref;
}

void selectObjects(MainWindow& window, const QString& key, const std::vector<TopoRef>& refs) {
    for (auto* c : window.blockUiPanel()->findChildren<SelectionCollectorWidget*>()) {
        if (c->slotKey() != key) continue;
        c->setSelectedRefs(refs);
        return;
    }
    FAIL() << "Missing collector " << key.toStdString();
}

void showForCommands(MainWindow& window) {
    window.setInteractivePromptsSuppressed(true);
    window.resize(1400, 950);
    window.show();
    window.activateWindow();
    if (!window.isActiveWindow()) QApplication::setActiveWindow(&window);
    QApplication::processEvents();
}

TEST(BusinessScenarios, PoseIsolation_ExplodedViewNeverPollutesExportMeasureInterferenceOrWave) {
    MainWindow window;
    showForCommands(window);
    window.createNewAssemblyTab("Nested assembly");
    window.switchWorkbench(AppWorkbench::Assemblies);
    auto& doc = window.assyDoc();
    const auto parent = doc.createSubAssemblyNode("P");
    ASSERT_NE(doc.findComponent(parent), nullptr);
    doc.findComponent(parent)->transform = RigidTransform::axisAngle({}, {0,0,1}, std::numbers::pi/2);
    const auto a = boxPart("A", {-3,-5,0}, {6,10,4});
    const auto b = boxPart("B", {-3,-5,0}, {6,10,4});
    a->setMaterialId("al_6061");
    b->setMaterialId("steel_45");
    ASSERT_NE(a->primarySolidBody(), nullptr);
    ASSERT_NE(b->primarySolidBody(), nullptr);
    const auto ta = doc.addComponentUnder(parent, a, "A", RigidTransform::translation({0,-10,0}));
    const auto tb = doc.addComponentUnder(parent, b, "B", RigidTransform::translation({0,-25,0}));
    ASSERT_NE(doc.findComponent(ta), nullptr);
    ASSERT_NE(doc.findComponent(tb), nullptr);
    ASSERT_TRUE(doc.setComponentExplosionOffset(parent, {30,0,0}));
    ASSERT_TRUE(doc.setComponentExplosionOffset(tb, {15,0,0}));
    const auto ra = solidRef(*a->primarySolidBody(), ta);
    const auto rb = solidRef(*b->primarySolidBody(), tb);
    window.refreshAllNavigatorsAndViewport(true);
    window.executeCommand("UG_ANALYZE_MEASURE");
    auto* measure = window.measureController();
    ASSERT_NE(measure, nullptr);
    measure->switchMode(MeasureMode::Distance);
    window.blockUiPanel()->setEnumIndex("dist.method", 0);
    ASSERT_NO_FATAL_FAILURE(selectObjects(window, "dist.obj1", {ra}));
    ASSERT_NO_FATAL_FAILURE(selectObjects(window, "dist.obj2", {rb}));
    for (bool exploded : {false, true}) {
        SCOPED_TRACE(exploded);
        doc.setExplodedViewActive(exploded);
        const auto& ca = *doc.findComponent(ta);
        const auto& cb = *doc.findComponent(tb);
        EXPECT_NEAR(doc.designWorldTransform(ca).trans.x, 10, 1e-9);
        EXPECT_NEAR(doc.designWorldTransform(cb).trans.x, 25, 1e-9);
        EXPECT_NEAR(doc.displayWorldTransform(ca).trans.x, exploded ? 40 : 10, 1e-9);
        EXPECT_NEAR(doc.displayWorldTransform(cb).trans.x, exploded ? 70 : 25, 1e-9);
        measure->updateMeasure();
        ASSERT_TRUE(measure->currentOverlay().active);
        EXPECT_NEAR(measure->currentOverlay().primaryValueMm, 5, 1e-6);
        const auto gaps = doc.runInterferenceCheckWithClearance(6);
        ASSERT_EQ(gaps.size(), 1u);
        EXPECT_FALSE(gaps.front().interferes);
        EXPECT_NEAR(gaps.front().minClearanceMm, 5, 1e-6);
    }

    measure->switchMode(MeasureMode::Body);
    window.blockUiPanel()->setEnumIndex("body.densitySrc", 0);
    window.blockUiPanel()->setEnumIndex("body.accuracy", 2);
    ASSERT_NO_FATAL_FAILURE(selectObjects(window, "body.bodies", {ra, rb}));
    measure->updateMeasure();
    const auto mass = AnalysisOps::computeHeterogeneousMassProperties({
        {a->primarySolidBody()->brep, a->material(), doc.designWorldTransform(*doc.findComponent(ta))},
        {b->primarySolidBody()->brep, b->material(), doc.designWorldTransform(*doc.findComponent(tb))}
    });
    ASSERT_TRUE(measure->currentOverlay().active);
    EXPECT_NEAR(measure->currentOverlay().pointA.x, mass.centerOfGravity.x, 1e-5);
    EXPECT_TRUE(measure->currentOverlay().subBadgeText.contains(QString::number(mass.massKg*1000, 'f', 3)));
    window.blockUiPanel()->cancelRequested();

    // Use the actual suppressed-dialog export path, isolated by main's temp directory.
    const auto path = QDir::temp().filePath("ugnx_autotest_export.step");
    ASSERT_FALSE(QFileInfo::exists(path));
    ASSERT_TRUE(doc.isExplodedViewActive());
    ASSERT_TRUE(window.executeCommandHandled("UG_FILE_EXPORT_STEP"));
    auto step = CadExchange::importStep(path.toStdString());
    ASSERT_TRUE(step.ok()) << step.message;
    ASSERT_EQ(step.value->size(), 2u);
    std::vector<double> centers;
    for (const auto& item : *step.value) {
        const auto bounds = item.body.boundingBox();
        centers.push_back(bounds.center().x);
        EXPECT_NEAR(bounds.center().y, 0, 1e-5);
        EXPECT_NEAR(bounds.center().z, 2, 1e-5);
        EXPECT_NEAR(bounds.size().x, 10, 1e-5);
        EXPECT_NEAR(bounds.size().y, 6, 1e-5);
    }
    std::sort(centers.begin(), centers.end());
    EXPECT_NEAR(centers[0], 10, 1e-5);
    EXPECT_NEAR(centers[1], 25, 1e-5);
    ASSERT_TRUE(QFile::remove(path));

    // The whole-body copy in B coincides with A in design space, even during explosion.
    auto link = doc.createWaveLink(ta, ra, tb, true);
    ASSERT_TRUE(link.ok()) << link.message;
    ASSERT_EQ(doc.waveLinks().size(), 1u);
    for (bool exploded : {true, false, true}) {
        doc.setExplodedViewActive(exploded);
        ASSERT_EQ(doc.updateAllWaveLinks(), ErrorCode::Ok);
        const auto* feature = b->findFeature(doc.waveLinks().front().createdFeatureTagInTarget);
        ASSERT_NE(feature, nullptr);
        const auto local = feature->importedSourceBody.boundingBox().center();
        EXPECT_NEAR((local - Vec3{0,15,2}).length(), 0, 1e-5);
        const auto pairs = doc.runInterferenceCheck();
        ASSERT_EQ(pairs.size(), 1u);
        EXPECT_TRUE(pairs.front().interferes);
        EXPECT_NEAR(pairs.front().interferenceVolumeMm3, 240, 1e-5);
    }
}

TEST(BusinessScenarios, NestedAssembly_RotatedParentMoveAndTransactionalConflictMateRollback) {
    const auto plate = boxPart("Plate", {}, {30,30,10});
    ASSERT_NE(plate->primarySolidBody(), nullptr);
    const auto& body = plate->primarySolidBody()->brep;
    const int top = findFace(body, [](const auto& f) { return f.outwardNormal.z > 0.99; });
    const int bottom = findFace(body, [](const auto& f) { return f.outwardNormal.z < -0.99; });
    ASSERT_GT(top, 0);
    ASSERT_GT(bottom, 0);

    AssemblyDocument doc;
    const auto p = doc.createSubAssemblyNode("P");
    ASSERT_NE(doc.findComponent(p), nullptr);
    doc.findComponent(p)->transform = RigidTransform::axisAngle({}, {0,0,1}, std::numbers::pi/2);
    const auto a = doc.addComponentUnder(p, plate, "A", {});
    const auto b = doc.addComponentUnder(p, plate, "B", RigidTransform::translation({0,-10,22}));
    ASSERT_NE(doc.findComponent(a), nullptr);
    ASSERT_NE(doc.findComponent(b), nullptr);
    auto& child = *doc.findComponent(b);
    const auto before = doc.designWorldTransform(child);
    const auto parent = doc.parentDesignWorldTransform(child);
    child.transform = parent.inverse().compose(RigidTransform::translation({1,0,0}).compose(before));
    const auto delta = doc.designWorldTransform(child).trans - before.trans;
    EXPECT_NEAR(child.transform.trans.y, -11, 1e-10);
    EXPECT_NEAR(delta.x, 1, 1e-10);
    EXPECT_NEAR(delta.y, 0, 1e-10);

    // Fix both occurrences so solving cannot rotate away the error under test.
    doc.findComponent(a)->fixed = child.fixed = true;
    AssemblyMate angle;
    angle.kind = AssemblyMateKind::Angle;
    angle.compATag = a;
    angle.compBTag = b;
    angle.refA = angle.refB = body.makeFaceRef(top);
    const auto angleTag = doc.addMate(angle, false);
    const auto upright = child.transform;
    auto tilt = [&](double degrees) {
        child.transform = upright.compose(
            RigidTransform::axisAngle({}, {1,0,0}, degrees * std::numbers::pi / 180));
        return doc.solveMates();
    };
    EXPECT_FALSE(tilt(1.0).converged);
    ASSERT_EQ(doc.mates().size(), 1u);
    EXPECT_FALSE(doc.mates().front().satisfied);
    EXPECT_TRUE(tilt(0.004).converged);
    EXPECT_TRUE(doc.mates().front().satisfied);
    ASSERT_TRUE(doc.removeMate(angleTag, false));
    child.transform = upright;
    child.fixed = false;

    AssemblyMate distance = angle;
    distance.kind = AssemblyMateKind::Distance;
    distance.refB = body.makeFaceRef(bottom);
    distance.valueMmOrDeg = 10;
    doc.pushUndoMark("10 mm spacing");
    const auto added = doc.tryAddMate(distance);
    ASSERT_TRUE(added.ok()) << added.message;
    EXPECT_NEAR(doc.designWorldTransform(child).trans.z, 20, 1e-3);
    const auto committed = doc.components();
    auto checkCommitted = [&] {
        ASSERT_EQ(doc.mates().size(), 1u);
        EXPECT_EQ(doc.mates().front().mateTag, *added.value);
        EXPECT_DOUBLE_EQ(doc.mates().front().valueMmOrDeg, 10);
        ASSERT_EQ(doc.components().size(), committed.size());
        for (const auto& original : committed) {
            const auto* current = doc.findComponent(original.instanceTag);
            ASSERT_NE(current, nullptr);
            EXPECT_EQ(current->transform.rot, original.transform.rot);
            EXPECT_EQ(current->transform.trans.x, original.transform.trans.x);
            EXPECT_EQ(current->transform.trans.y, original.transform.trans.y);
            EXPECT_EQ(current->transform.trans.z, original.transform.trans.z);
        }
    };
    distance.valueMmOrDeg = 15;
    const auto preview = doc.evaluateMateCandidate(distance);
    EXPECT_FALSE(preview.converged);
    EXPECT_GT(preview.unsatisfiedCount, 0);
    checkCommitted();
    const auto rejected = doc.tryAddMate(distance);
    EXPECT_FALSE(rejected.ok());
    EXPECT_EQ(rejected.code, ErrorCode::AssemblyConflict);
    checkCommitted();
    ASSERT_TRUE(doc.performUndo());
    EXPECT_TRUE(doc.mates().empty());
    ASSERT_NE(doc.findComponent(b), nullptr);
    EXPECT_NEAR(doc.designWorldTransform(*doc.findComponent(b)).trans.z, 22, 1e-10);
    ASSERT_TRUE(doc.performRedo());
    checkCommitted();

    // Model the micro screw explicitly so the standard fastener table cannot round up its diameter.
    const auto host = boxPart("Micro plate", {}, {16,8,2});
    ASSERT_NE(addFeature(*host, FeatureKind::Hole, "3x Ø1.2",
                         {{"diameterMm",1.2}, {"throughAll",true},
                          {"centers",{{3,4,2},{8,4,2},{13,4,2}}}}), kNullTag);
    const auto screw = std::make_shared<PartDocument>("M1.2");
    ASSERT_NE(addFeature(*screw, FeatureKind::Cylinder, "Shank",
                         {{"diameter",1.2},{"height",4},{"csys",{{"origin",{0,0,-4}}}}}), kNullTag);
    ASSERT_NE(addFeature(*screw, FeatureKind::Cylinder, "Head",
                         {{"diameter",2.4},{"height",1},{"booleanMode","unite"}}), kNullTag);
    AssemblyDocument fasteners;
    const auto panel = fasteners.addComponent(host);
    const auto seed = fasteners.addComponent(screw, "Seed", RigidTransform::translation({3,4,2}));
    fasteners.addComponent(screw, "Occupied", RigidTransform::translation({8,4,2}));
    const auto copies = fasteners.patternComponentOnHostHoles(seed, panel);
    ASSERT_EQ(copies.size(), 1u);
    const auto* copy = fasteners.findComponent(copies.front());
    ASSERT_NE(copy, nullptr);
    EXPECT_EQ(copy->part, screw);
    EXPECT_NEAR((fasteners.designWorldTransform(*copy).trans - Vec3{13,4,2}).length(), 0, 1e-6);
    EXPECT_TRUE(fasteners.patternComponentOnHostHoles(seed, panel).empty());
    EXPECT_EQ(fasteners.components().size(), 4u);
}

TEST(BusinessScenarios, MultiBodyAndHiddenClearance_DetectsSecondSolidAndSubClearanceGap) {
    const auto pcba = boxPart("PCBA", {}, {30,20,1});
    ASSERT_NE(addBox(*pcba, "USB", {3,3,1}, {2,2,10}), kNullTag);
    ASSERT_EQ(pcba->activeBodies().size(), 2u);
    const auto housing = boxPart("Housing", {0,0,10}, {30,20,2});
    const auto fpc = boxPart("FPC", {13,3,8.9}, {4,4,1});
    const auto spare = boxPart("Suppressed insert", {22,3,9}, {2,2,2});
    AssemblyDocument doc;
    const auto boardTag = doc.addComponent(pcba);
    const auto coverTag = doc.addComponent(housing);
    const auto fpcTag = doc.addComponent(fpc);
    const auto group = doc.createSubAssemblyNode("Disabled option");
    ASSERT_NE(doc.findComponent(group), nullptr);
    const auto spareTag = doc.addComponentUnder(group, spare, "Insert", {});
    ASSERT_NE(spareTag, kNullTag);
    ASSERT_NE(doc.findComponent(coverTag), nullptr);
    doc.findComponent(coverTag)->visible = false;
    doc.findComponent(group)->suppressed = true;
    const auto pairs = doc.runInterferenceCheckWithClearance(0.20);
    ASSERT_EQ(pairs.size(), 2u);
    bool sawUsb = false, sawFpc = false;
    for (const auto& pair : pairs) {
        ASSERT_FALSE(pair.checkFailed) << pair.diagnostic;
        ASSERT_TRUE(pair.bodyATag == coverTag || pair.bodyBTag == coverTag);
        const auto other = pair.bodyATag == coverTag ? pair.bodyBTag : pair.bodyATag;
        EXPECT_NE(other, spareTag);
        if (other == boardTag) {
            sawUsb = true;
            EXPECT_TRUE(pair.interferes);
            EXPECT_NEAR(pair.interferenceVolumeMm3, 4, 1e-6);
            EXPECT_NEAR(pair.interferenceVolumeBody.boundingBox().center().x, 4, 1e-5);
        } else if (other == fpcTag) {
            sawFpc = true;
            EXPECT_FALSE(pair.interferes);
            EXPECT_NEAR(pair.minClearanceMm, 0.10, 1e-6);
        }
    }
    EXPECT_TRUE(sawUsb);
    EXPECT_TRUE(sawFpc);
    EXPECT_EQ(doc.runInterferenceCheckWithClearance(0.05).size(), 1u);
    doc.findComponent(group)->suppressed = false;
    EXPECT_EQ(doc.runInterferenceCheckWithClearance(0.20).size(), 3u);
}

TEST(BusinessScenarios, ExactBranchAndBoundDistance_BeyondTop8OverlappingBoundingBoxes) {
    const auto cylinder = ModelingOps::makeCylinder({}, 20, 125);
    ASSERT_TRUE(cylinder.ok());
    TopoDS_Compound compound;
    BRep_Builder builder;
    builder.MakeCompound(compound);
    // Fourteen decoys overlap the cylinder AABB, yet their nearest corners
    // are at radius 12. Only box 15 approaches the radius-10 surface.
    const double d = 12 / std::sqrt(2.0);
    for (int i = 0; i < 40; ++i) {
        const double z = 2 + 3.0 * i;
        const Vec3 p = i < 14 ? Vec3{d,d,z} : Vec3{i == 14 ? 10.06 : 20.0,-0.5,z};
        const auto box = ModelingOps::makeBlock(p, 1, 1, 1);
        ASSERT_TRUE(box.ok());
        builder.Add(compound, box.value->shape());
    }
    const BrepBody boxes(compound);
    ASSERT_EQ(boxes.faceCount(), 240);
    const auto exact = AnalysisOps::measureDistance(
        boxes, SubshapeKind::Solid, 0, *cylinder.value, SubshapeKind::Solid, 0);
    ASSERT_TRUE(exact.ok()) << exact.message;
    EXPECT_NEAR(exact.value->minDistanceMm, 0.06, 1e-5);

    // Also exercise the accelerated whole-body query used by interactive measurement.
    ResolvedEntityInput a, b;
    a.body = &boxes;
    b.body = &*cylinder.value;
    a.ref.kind = b.ref.kind = SubshapeKind::Solid;
    a.ref.transientIndex = b.ref.transientIndex = 0;
    const auto result = AnalysisOps::measureDistanceExtended(a, b, DistanceMeasureSubtype::Minimum);
    ASSERT_TRUE(result.ok()) << result.message;
    EXPECT_NEAR(result.value->minDistanceMm, 0.06, 1e-5);
    EXPECT_NEAR(result.value->pointA.x, 10.06, 1e-5);
}

Result<BrepBody> squareSheet(double side, double z = 0) {
    auto plane = CoordinateSystem::worldXY();
    plane.origin.z = z;
    return ModelingOps::makePlanarProfileFace(plane, {{{0,0},{side,0},{side,side},{0,side}}});
}

TEST(BusinessScenarios, BidirectionalDeviation_ParallelPlatesMissingBossAndNoFake025Shift) {
    const auto low = squareSheet(40), high = squareSheet(40, 0.20);
    ASSERT_TRUE(low.ok() && high.ok());
    const auto parallel = AnalysisOps::computeBidirectionalDeviation(*low.value, *high.value);
    ASSERT_TRUE(parallel.valid) << parallel.message;
    for (const auto& stats : {parallel.aToB, parallel.bToA}) {
        EXPECT_NEAR(stats.rmsValue, 0.20, 1e-5);
        EXPECT_GT(stats.coverageRatio, 0.95);
        EXPECT_NEAR(stats.validAreaMm2, 1600, 1e-3);
    }

    const auto plate = ModelingOps::makeBlock({}, 40, 40, 2);
    const auto boss = ModelingOps::makeBlock({15,15,2}, 10, 10, 15);
    ASSERT_TRUE(plate.ok() && boss.ok());
    const auto withBoss = ModelingOps::booleanOp(*plate.value, *boss.value, BooleanMode::Unite);
    ASSERT_TRUE(withBoss.ok()) << withBoss.message;
    // Retain coplanar seams on the plain plate. Their common vertex samples
    // the center of the deleted boss even on a coarse planar tessellation.
    TopoDS_Shape plain;
    for (const auto& origin : std::vector<Vec3>{{0,0,0},{20,0,0},{0,20,0},{20,20,0}}) {
        const auto tile = ModelingOps::makeBlock(origin, 20, 20, 2);
        ASSERT_TRUE(tile.ok());
        if (plain.IsNull()) {
            plain = tile.value->shape();
        } else {
            BRepAlgoAPI_Fuse join(plain, tile.value->shape());
            ASSERT_TRUE(join.IsDone());
            plain = join.Shape();
        }
    }
    const auto deleted = AnalysisOps::computeBidirectionalDeviation(*withBoss.value, BrepBody(plain), nullptr, 5);
    ASSERT_TRUE(deleted.valid) << deleted.message;
    EXPECT_LT(deleted.aToB.coverageRatio, 1);
    EXPECT_GT(deleted.aToB.unknownAreaMm2, 0);
    EXPECT_GT(deleted.bToA.maxValue, 0.1);
    EXPECT_GT(deleted.bToA.rmsValue, 0);

    MainWindow window;
    showForCommands(window);
    window.createNewPartTab("One plate");
    ASSERT_NE(addBox(window.partDoc(), "plate", {}, {40,40,2}), kNullTag);
    window.refreshAllNavigatorsAndViewport(true);
    ASSERT_EQ(window.partDoc().activeBodies().size(), 1u);
    const auto& only = window.partDoc().activeBodies().front();
    const auto revision = only.mesh.scalarRevisionId;
    const auto ref = solidRef(only);
    ASSERT_TRUE(window.executeCommandHandled("UG_ANALYZE_DEVIATION"));
    auto* panel = window.blockUiPanel();
    ASSERT_EQ(panel->activeCommandId(), "UG_ANALYZE_DEVIATION");
    auto checkRejection = [&] {
        auto* banner = panel->findChild<QLabel*>("NxStatusBanner");
        ASSERT_NE(banner, nullptr);
        EXPECT_FALSE(banner->isHidden());
        EXPECT_TRUE(banner->text().contains("不同实体")) << banner->text().toStdString();
        EXPECT_NE(window.viewport3D()->renderStyle(), RenderStyleMode::ScalarHeatmap);
        ASSERT_NE(window.partDoc().findBody(ref.sceneBodyTag), nullptr);
        EXPECT_EQ(window.partDoc().findBody(ref.sceneBodyTag)->mesh.scalarRevisionId, revision);
    };
    checkRejection();
    ASSERT_NO_FATAL_FAILURE(selectObjects(window, "refBody", {ref}));
    ASSERT_NO_FATAL_FAILURE(selectObjects(window, "cmpBody", {ref}));
    checkRejection();
}

TEST(BusinessScenarios, ArchiveIntegrity_SameNameDifferentRevisionNoCrossBindAndCorruptBrepRejected) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    auto revision = [](double thickness, const char* material) {
        auto part = std::make_shared<PartDocument>();
        part->resetNewPart("LCD_BRACKET", false);
        part->setMaterialId(material);
        part->setMaterialSource(MaterialSource::SupplierDeclared);
        const auto shape = ModelingOps::makeBlock({}, 40, 20, thickness);
        EXPECT_TRUE(shape.ok()) << shape.message;
        if (shape.ok()) {
            FeatureRecord f;
            f.kind = FeatureKind::ImportedBody;
            f.name = "Supplier STEP";
            f.importedSourceBody = *shape.value;
            commit(*part, std::move(f));
        }
        return part;
    };
    auto a = revision(0.8, "al_6061"), b = revision(1.5, "stainless_304");
    ASSERT_EQ(a->features().size(), 1u);
    ASSERT_EQ(b->features().size(), 1u);
    ASSERT_NE(a->prototypeUuid(), b->prototypeUuid());
    WorkspaceBundle original;
    original.parts.push_back(a);
    auto assembly = std::make_shared<AssemblyDocument>("Display");
    const auto tag = assembly->addComponent(b, "Rev-B");
    original.assemblies.push_back(assembly);
    const auto path = dir.filePath("supplier.rgcad");
    std::string error;
    ASSERT_TRUE(WorkspaceArchive::saveBundleToFile(path.toStdString(), original, &error)) << error;
    WorkspaceBundle restored;
    ASSERT_TRUE(WorkspaceArchive::loadBundleFromFile(path.toStdString(), restored, &error)) << error;
    ASSERT_FALSE(restored.parts.empty());
    ASSERT_NE(restored.parts.front(), nullptr);
    ASSERT_EQ(restored.assemblies.size(), 1u);
    ASSERT_NE(restored.assemblies.front(), nullptr);
    const auto* occurrence = restored.assemblies.front()->findComponent(tag);
    ASSERT_NE(occurrence, nullptr);
    ASSERT_NE(occurrence->part, nullptr);
    const auto& revA = *restored.parts.front();
    const auto& revB = *occurrence->part;
    EXPECT_NE(&revA, &revB);
    EXPECT_EQ(revA.prototypeUuid(), a->prototypeUuid());
    EXPECT_EQ(revB.prototypeUuid(), b->prototypeUuid());
    EXPECT_EQ(revA.materialId(), "al_6061");
    EXPECT_EQ(revB.materialId(), "stainless_304");
    EXPECT_EQ(revB.materialSource(), MaterialSource::SupplierDeclared);
    ASSERT_NE(revA.primarySolidBody(), nullptr);
    ASSERT_NE(revB.primarySolidBody(), nullptr);
    EXPECT_NEAR(AnalysisOps::computeMassProperties(revA.primarySolidBody()->brep).volumeMm3, 40*20*0.8, 1e-5);
    EXPECT_NEAR(AnalysisOps::computeMassProperties(revB.primarySolidBody()->brep).volumeMm3, 40*20*1.5, 1e-5);
    EXPECT_NEAR(revB.primarySolidBody()->brep.boundingBox().size().z, 1.5, 1e-5);

    // Damage only the assembly prototype's BREP. Keep JSON and references valid.
    QFile file(path);
    ASSERT_TRUE(file.open(QIODevice::ReadOnly));
    auto payload = json::parse(file.readAll().toStdString());
    file.close();
    auto& brep = payload.at("prototypeTable").at(b->prototypeUuid()).at("features").at(0).at("importedBrep");
    ASSERT_TRUE(brep.is_string() && !brep.get_ref<const std::string&>().empty());
    brep = "invalid BREP payload";
    const auto damaged = QByteArray::fromStdString(payload.dump());
    ASSERT_TRUE(file.open(QIODevice::WriteOnly | QIODevice::Truncate));
    ASSERT_EQ(file.write(damaged), damaged.size());
    file.close();
    WorkspaceBundle rejected;
    EXPECT_FALSE(WorkspaceArchive::loadBundleFromFile(path.toStdString(), rejected, &error));
    EXPECT_FALSE(error.empty());
}

TEST(BusinessScenarios, TriangulationOnlyLargeStl_ExamineGeometryZeroCrash) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto torus = ModelingOps::makeTorus({}, 20, 5);
    ASSERT_TRUE(torus.ok());
    const auto file = dir.filePath("closed.stl");
    ASSERT_EQ(CadExchange::exportStl(file.toStdString(), {*torus.value}, true, 0.01), ErrorCode::Ok);
    auto check = [](const QString& path, int openEdges) {
        SCOPED_TRACE(path.toStdString());
        const auto imported = CadExchange::importStl(path.toStdString());
        ASSERT_TRUE(imported.ok()) << imported.message;
        ASSERT_EQ(imported.value->size(), 1u);
        const auto& mesh = imported.value->front().body;
        ASSERT_TRUE(mesh.isTriangulationOnlyMesh());
        const auto report = AnalysisOps::examineGeometry(mesh);
        EXPECT_TRUE(report.bRepCheckValid) << report.summaryReportZh;
        EXPECT_EQ(report.openFreeEdgeCount, openEdges);
        EXPECT_EQ(report.isClosedWatertightSolid, openEdges == 0);
        EXPECT_GT(Tessellator::tessellate(mesh).triangleCount(), 3000u);
    };
    check(file, 0);
    const auto sample = QStringLiteral(
        "/Users/ruzhehao/Documents/ruigou/new-ug/ug-nx-studio/deps/occt/"
        "opencascade-8.0.2-vc14-64/data/stl/TR12J_OCC64K.stl");
    // The bundled sample has two triangular openings.
    if (QFileInfo::exists(sample)) check(sample, 6);
}

Result<BrepBody> hollowTube(double height = 30) {
    const auto outer = ModelingOps::makeCylinder({}, 10, height);
    if (!outer.ok()) return outer;
    CoordinateSystem base;
    base.origin.z = -1;
    const auto bore = ModelingOps::makeCylinder(base, 6, height + 2);
    if (!bore.ok()) return bore;
    return ModelingOps::booleanOp(*outer.value, *bore.value, BooleanMode::Subtract);
}

TEST(BusinessScenarios, DfmWallThickness_OpenSheetRejectedAreaWeightedAndZeroBvhRebuild) {
    const auto sheet = squareSheet(60);
    ASSERT_TRUE(sheet.ok());
    auto openMesh = Tessellator::tessellate(*sheet.value);
    ASSERT_GT(openMesh.triangleCount(), 0u);
    const auto open = AnalysisOps::computeWallThicknessMap(*sheet.value, openMesh, 60);
    EXPECT_EQ(open.validSampleCount, 0);
    EXPECT_DOUBLE_EQ(open.coverageRatio, 0);
    EXPECT_GT(open.unknownAreaMm2, 0);

    const auto plate = ModelingOps::makeBlock({}, 60, 40, 2);
    ASSERT_TRUE(plate.ok());
    auto plateMesh = Tessellator::tessellate(*plate.value);
    const auto limited = AnalysisOps::computeWallThicknessMap(*plate.value, plateMesh, 1);
    EXPECT_EQ(limited.validSampleCount, 0);
    EXPECT_DOUBLE_EQ(limited.coverageRatio, 0);
    const auto full = AnalysisOps::computeWallThicknessMap(*plate.value, plateMesh, 20);
    ASSERT_GT(full.validSampleCount, 0);
    EXPECT_NEAR(full.areaWeightedMean, 2.0, 0.05);
    EXPECT_GT(full.validAreaMm2, 0);
    EXPECT_NEAR(full.coverageRatio, full.validAreaMm2 / full.totalAreaMm2, 1e-8);
    EXPECT_NEAR(full.totalAreaMm2, 2.0 * (60 * 40 + 2 * (60 + 40)), 0.1);

    const auto tube = hollowTube();
    ASSERT_TRUE(tube.ok()) << tube.message;
    auto mesh = Tessellator::tessellate(*tube.value);
    auto pick = [&] {
        return Tessellator::pickBody(1, "tube", *tube.value, mesh,
            {{0,-20,5}, {0,1,0}}, 0.01, true, false, false);
    };
    RenderMesh::resetAccelBuildCount();
    ASSERT_FALSE(pick().empty());
    const auto revision = mesh.meshRevisionId;
    const auto stats = AnalysisOps::computeWallThicknessMap(*tube.value, mesh, 20);
    EXPECT_GT(stats.validSampleCount, 0);
    EXPECT_NEAR(stats.areaWeightedMean, 2.0, 0.05);
    EXPECT_EQ(mesh.meshRevisionId, revision);
    for (int i = 0; i < 200; ++i) ASSERT_FALSE(pick().empty()) << i;
    EXPECT_EQ(RenderMesh::accelBuildCount(), 0u);
}

TEST(BusinessScenarios, SectionClippedPicking_HitsInteriorBackWallOfSlicedTube) {
    const auto tube = hollowTube();
    ASSERT_TRUE(tube.ok()) << tube.message;
    const auto mesh = Tessellator::tessellate(*tube.value, {0.005, 0.05});
    const Ray3D ray{{0,-20,5}, {0,1,0}};
    const auto front = Tessellator::pickBody(1, "tube", *tube.value, mesh, ray,
                                              0.01, true, false, false);
    ASSERT_FALSE(front.empty());
    EXPECT_NEAR(front.front().hitPoint.y, -5.0, 0.01);
    const PickClipPlane clip{{0,0,0}, {0,-1,0}, 1e-4};
    const auto hits = Tessellator::pickBody(1, "tube", *tube.value, mesh, ray,
                                             0.01, true, false, false, {clip});
    ASSERT_FALSE(hits.empty());
    EXPECT_NEAR(hits.front().hitPoint.y, 3.0, 0.01);
    for (const auto& hit : hits) EXPECT_GE(hit.hitPoint.y, -1e-4);
}

TEST(BusinessScenarios, SyncModeling_LocalReplaceFaceCylinderInteriorUvBlindFloorAndTwoSidedThicken) {
    const auto base = ModelingOps::makeBlock({}, 60, 30, 5);
    const auto a = ModelingOps::makeBlock({5,5,5}, 15, 15, 10);
    const auto b = ModelingOps::makeBlock({40,5,5}, 15, 15, 20);
    ASSERT_TRUE(base.ok() && a.ok() && b.ok());
    const auto first = ModelingOps::booleanOp(*base.value, *a.value, BooleanMode::Unite);
    ASSERT_TRUE(first.ok()) << first.message;
    const auto bosses = ModelingOps::booleanOp(*first.value, *b.value, BooleanMode::Unite);
    ASSERT_TRUE(bosses.ok()) << bosses.message;
    auto topAt = [](const BrepBody& body, double x, double z) {
        return findFace(body, [&](const auto& f) {
            return f.kind == AnalyticSurfaceKind::Plane && f.outwardNormal.z > 0.999 &&
                   std::abs(f.centroid.x - x) < 1e-5 && std::abs(f.centroid.z - z) < 1e-5;
        });
    };
    const int topA = topAt(*bosses.value, 12.5, 15);
    ASSERT_GT(topA, 0);
    auto plane = CoordinateSystem::worldXY();
    plane.origin.z = 10;
    const auto lowered = SyncModelingOps::replaceFaceWithPlane(*bosses.value, topA, plane);
    ASSERT_TRUE(lowered.ok()) << lowered.message;
    EXPECT_GT(topAt(*lowered.value, 12.5, 10), 0);
    EXPECT_GT(topAt(*lowered.value, 47.5, 25), 0);
    EXPECT_NEAR(lowered.value->boundingBox().maxPt.z, 25, 1e-5);
    EXPECT_NEAR(AnalysisOps::computeMassProperties(*lowered.value).volumeMm3,
                60*30*5 + 15*15*(5+20), 1e-4);

    const auto stock = ModelingOps::makeBlock({-10,-10,0}, 20, 20, 10);
    ASSERT_TRUE(stock.ok());
    HoleParams hole;
    hole.centers = {{0,0,10}};
    hole.diameterMm = 6;
    hole.depthMm = 9.7;
    hole.tipAngleDeg = 180; // Flat drill tip, 0.3 mm of material beneath it.
    const auto blind = ModelingOps::makeHoles(*stock.value, hole);
    ASSERT_TRUE(blind.ok()) << blind.message;
    const int wall = findFace(*blind.value, [](const auto& f) {
        return f.kind == AnalyticSurfaceKind::Cylinder && std::abs(f.radius - 3) < 1e-6;
    });
    ASSERT_GT(wall, 0);
    const auto resized = SyncModelingOps::resizeCylinderFaces(*blind.value, {wall}, 8);
    ASSERT_TRUE(resized.ok()) << resized.message;
    EXPECT_TRUE(resized.value->isValidSolid());
    EXPECT_NEAR(AnalysisOps::computeMassProperties(*resized.value).volumeMm3,
                4000 - std::numbers::pi*16*9.7, 1e-4);
    const int bottom = findFace(*resized.value, [](const auto& f) {
        return f.outwardNormal.z < -0.999 && std::abs(f.centroid.z) < 1e-6;
    });
    ASSERT_GT(bottom, 0);
    EXPECT_NEAR(resized.value->inspectFace(bottom).areaMm2, 400, 1e-5);
    EXPECT_GT(topAt(*resized.value, 0, 0.3), 0);
    const auto moved = SyncModelingOps::moveFaces(*blind.value, {wall}, RigidTransform::translation({50,0,0}));
    EXPECT_FALSE(moved.ok());

    const auto sheet = squareSheet(20);
    ASSERT_TRUE(sheet.ok());
    const auto thick = CurveSurfaceOps::thickenSheet(*sheet.value, 2, 1);
    ASSERT_TRUE(thick.ok()) << thick.message;
    EXPECT_TRUE(thick.value->isValidSolid());
    EXPECT_NEAR(thick.value->boundingBox().minPt.z, -1, 1e-5);
    EXPECT_NEAR(thick.value->boundingBox().maxPt.z, 2, 1e-5);
    EXPECT_NEAR(AnalysisOps::computeMassProperties(*thick.value).volumeMm3, 1200, 1);
}

TEST(BusinessScenarios, ParametricTransactions_ForwardExpressionsNoBooleanHijackThroughHoleAndPmiModifier) {
    PartDocument part("Height driver");
    ASSERT_TRUE(part.expressions().setExpression("z", "20").ok());
    ASSERT_TRUE(part.expressions().setExpression("a", "z * 2").ok());
    ASSERT_NE(extrudeRectangle(part, 30, 20, "a"), kNullTag);
    ASSERT_NE(part.primarySolidBody(), nullptr);
    const auto& stock = *part.primarySolidBody();
    const int top = findFace(stock.brep, [](const auto& f) { return f.outwardNormal.z > 0.99; });
    ASSERT_GT(top, 0);
    FeatureRecord hole;
    hole.kind = FeatureKind::Hole;
    hole.topoRefs = {stock.brep.makeFaceRef(top, stock.ownerFeatureTag)};
    hole.paramsJson = R"({"diameterMm":6,"throughAll":true,"centers":[[0,0,40]],"axisDirection":[0,0,-1]})";
    ASSERT_NE(commit(part, std::move(hole)), kNullTag);

    PmiAnnotation3D annotation;
    annotation.id = part.allocateTag();
    annotation.kind = PmiAnnotationKind::FeatureControlFrame3D;
    annotation.fcf.modifier = MaterialConditionModifier::MaximumMaterialCondition;
    part.pmiAnnotations().push_back(annotation);
    PartDocument reopened;
    std::string error;
    ASSERT_TRUE(reopened.deserializeFromJsonString(part.serializeToJsonString(), &error)) << error;
    EXPECT_DOUBLE_EQ(reopened.expressions().valueOr("a"), 40);
    ASSERT_EQ(reopened.pmiAnnotations().size(), 1u);
    EXPECT_EQ(reopened.pmiAnnotations().front().fcf.modifier, MaterialConditionModifier::MaximumMaterialCondition);
    auto checkHeight = [&](double height) {
        ASSERT_NE(reopened.primarySolidBody(), nullptr);
        const auto& solid = reopened.primarySolidBody()->brep;
        EXPECT_NEAR(solid.boundingBox().size().z, height, 1e-5);
        EXPECT_NEAR(AnalysisOps::computeMassProperties(solid).volumeMm3,
                    (30*20 - std::numbers::pi*9)*height, 1e-4);
    };
    checkHeight(40);
    ASSERT_TRUE(reopened.expressions().setExpression("z", "30").ok());
    ASSERT_EQ(reopened.regenerateAll(&error), ErrorCode::Ok) << error;
    checkHeight(60);

    PartDocument bodies("Tool suppression");
    const auto a = addBox(bodies, "A", {}, {20,20,10});
    const auto b = addBox(bodies, "B", {5,5,-1}, {5,5,12});
    const auto c = addBox(bodies, "C", {40,0,0}, {5,6,7});
    ASSERT_EQ(bodies.activeBodies().size(), 3u);
    const auto cut = addFeature(bodies, FeatureKind::Boolean, "A minus B",
                                {{"booleanMode","subtract"}, {"targetBodyTag",a}, {"toolBodyTag",b}});
    ASSERT_NE(cut, kNullTag);
    ASSERT_EQ(bodies.activeBodies().size(), 2u);
    ASSERT_NE(bodies.findBody(a), nullptr);
    EXPECT_NEAR(AnalysisOps::computeMassProperties(bodies.findBody(a)->brep).volumeMm3, 3750, 1e-5);
    ASSERT_TRUE(bodies.setFeatureSuppressed(b, true, false));
    EXPECT_NE(bodies.regenerateAll(&error), ErrorCode::Ok);
    ASSERT_NE(bodies.findFeature(cut), nullptr);
    EXPECT_TRUE(bodies.findFeature(cut)->failed);
    EXPECT_FALSE(bodies.findFeature(cut)->errorMessage.empty());
    ASSERT_EQ(bodies.activeBodies().size(), 2u);
    ASSERT_NE(bodies.findBody(a), nullptr);
    ASSERT_NE(bodies.findBody(c), nullptr);
    EXPECT_NEAR(AnalysisOps::computeMassProperties(bodies.findBody(a)->brep).volumeMm3, 4000, 1e-5);
    EXPECT_NEAR(AnalysisOps::computeMassProperties(bodies.findBody(c)->brep).volumeMm3, 210, 1e-5);
    EXPECT_NEAR(bodies.findBody(c)->brep.boundingBox().minPt.x, 40, 1e-5);
}

TEST(BusinessScenarios, AdaptiveDirection_DatumCsysAndRevolveUseTheSameAnchoredAxis) {
    MainWindow window;
    showForCommands(window);
    window.createNewPartTab("Axis references");
    auto& part = window.partDoc();
    const auto cylinder = addFeature(part, FeatureKind::Cylinder, "Pilot", {
        {"csys", {{"origin", {-10,0,0}}}}, {"diameter", 4}, {"height", 15}});
    const auto block = addBox(part, "Reference", {-20,0,0}, {5,10,12});
    FeatureRecord profile;
    profile.kind = FeatureKind::Sketch;
    profile.ownedSketch = std::make_shared<Sketch>(CoordinateSystem::worldZX());
    profile.ownedSketch->addRectangle2Point({3,4}, {8,7});
    const auto sketch = commit(part, std::move(profile));
    window.refreshAllNavigatorsAndViewport(true);
    auto* view = window.viewport3D();
    auto* panel = window.blockUiPanel();
    const auto* pilot = part.findBody(cylinder);
    const auto* box = part.findBody(block);
    ASSERT_TRUE(pilot && box);
    TopoRef circle;
    for (int i = 1; i <= pilot->brep.edgeCount(); ++i) {
        const auto info = pilot->brep.inspectEdge(i);
        if (info.kind == AnalyticCurveKind::Circle && std::abs(info.centerPt.z) < 1e-7) {
            circle = pilot->brep.makeEdgeRef(i, cylinder);
            circle.sceneBodyTag = pilot->bodyTag;
        }
    }
    ASSERT_EQ(circle.curveKind, AnalyticCurveKind::Circle);
    auto vertex = [&](Vec3 point) {
        TopoRef r;
        for (int i = 1; i <= box->brep.vertexCount(); ++i) {
            if ((box->brep.vertexPoint(i) - point).lengthSq() > 1e-12) continue;
            r = box->brep.makeVertexRef(i, block);
            r.sceneBodyTag = box->bodyTag;
        }
        return r;
    };
    const auto start = vertex({-20,0,0}), endZ = vertex({-20,0,12}), endY = vertex({-20,10,0});
    ASSERT_TRUE(start.isDirectionPoint() && endZ.isDirectionPoint() && endY.isDirectionPoint());
    const Vec3 y{0,1,0}, z{0,0,1};
    auto pick = [&](const TopoRef& r) { emit view->entityPicked(r, false); };
    window.executeCommand("UG_DATUM_CSYS");
    panel->setEnumIndex("csysTarget", 1);
    panel->setEnumIndex("csysMethod", 1);
    panel->activateCollector("csysZRef");
    emit panel->okRequested();
    ASSERT_TRUE(panel->isCommandActive());
    pick(circle);
    ASSERT_TRUE(view->previewCsys());
    EXPECT_NEAR((view->previewCsys()->origin - Vec3{-10,0,0}).length(), 0, 1e-7);
    EXPECT_NEAR((view->previewCsys()->zAxis - z).length(), 0, 1e-7);
    pick(start);
    EXPECT_FALSE(panel->currentStepCue().ready);
    emit panel->okRequested();
    ASSERT_TRUE(panel->isCommandActive());
    ASSERT_EQ(panel->activeCollector()->slotKey(), "csysZRef");
    pick(endY);
    ASSERT_EQ(panel->collectorRefs("csysZRef").size(), 2u);
    panel->activateCollector("csysXHintRef");
    pick(start);
    pick(endY);
    EXPECT_FALSE(panel->currentStepCue().ready);
    emit panel->okRequested();
    ASSERT_TRUE(panel->isCommandActive());
    pick(circle);
    ASSERT_TRUE(view->previewCsys());
    EXPECT_NEAR((view->previewCsys()->zAxis - y).length(), 0, 1e-7);
    EXPECT_NEAR((view->previewCsys()->xAxis - z).length(), 0, 1e-7);
    pick(start);
    EXPECT_FALSE(panel->currentStepCue().ready);
    pick(endZ);
    ASSERT_TRUE(panel->currentStepCue().ready);
    ASSERT_EQ(panel->collectorRefs("csysXHintRef").size(), 2u);
    emit panel->okRequested();
    ASSERT_FALSE(panel->isCommandActive());
    const auto frame = part.activeDatums().back().csys;
    EXPECT_NEAR((frame.origin - start.centroid).length(), 0, 1e-7);
    EXPECT_NEAR((frame.xAxis - z).length(), 0, 1e-7);
    EXPECT_NEAR((frame.zAxis - y).length(), 0, 1e-7);

    for (bool usePair : {false, true}) {
        SCOPED_TRACE(usePair);
        view->clearSelection();
        window.executeCommand("UG_MODELING_REVOLVED_FEATURE");
        panel->activateCollector("axisRef");
        ASSERT_NE(panel->activeCollector(), nullptr);
        pick(circle);
        ASSERT_EQ(panel->enumIndex("axisPreset"), 3);
        if (usePair) {
            pick(start);
            EXPECT_FALSE(panel->currentStepCue().ready);
            emit panel->applyRequested();
            ASSERT_TRUE(panel->isCommandActive());
            pick(start);
            ASSERT_EQ(panel->collectorRefs("axisRef").size(), 1u);
            pick(endZ);
        }
        ASSERT_TRUE(panel->currentStepCue().ready);
        emit panel->okRequested();
        ASSERT_FALSE(panel->isCommandActive()) << panel->findChild<QLabel*>("NxStatusBanner")->text().toStdString();
        const auto& feature = part.features().back();
        ASSERT_EQ(feature.kind, FeatureKind::Revolve);
        ASSERT_EQ(feature.topoRefs.size(), usePair ? 2u : 1u);
        const auto params = json::parse(feature.paramsJson);
        EXPECT_EQ(params.at("sketchTag"), sketch);
        const double x = usePair ? -20.0 : -10.0;
        EXPECT_EQ(params.at("axisOrigin"), json::array({x,0,0}));
        EXPECT_EQ(params.at("axisDirection"), json::array({0,0,1}));
        ASSERT_FALSE(feature.producedBodyTags.empty());
        const auto* result = part.findBody(feature.producedBodyTags.front());
        ASSERT_NE(result, nullptr);
        const double volume = 5 * std::numbers::pi * ((7-x)*(7-x) - (4-x)*(4-x));
        EXPECT_NEAR(AnalysisOps::computeMassProperties(result->brep).volumeMm3, volume, 1e-5);
    }
    ASSERT_EQ(part.regenerateAll(), ErrorCode::Ok);
    ASSERT_EQ(part.updateFeatureAtomic(block, R"({"corner":[-30,0,0],"dx":5,"dy":10,"dz":15})"), ErrorCode::Ok);
    const auto* moved = part.findBody(part.features().back().producedBodyTags.front());
    ASSERT_NE(moved, nullptr);
    EXPECT_NEAR(moved->brep.boundingBox().minPt.x, -67, 1e-5);
}

TEST(BusinessScenarios, AdaptiveDirection_DatumAxisSinglePlaneIntersectionAndDistinctPoints) {
    MainWindow window;
    showForCommands(window);
    window.createNewPartTab("Datum axes");
    auto& part = window.partDoc();
    const auto block = addBox(part, "Block", {1,2,3}, {10,20,30});
    window.refreshAllNavigatorsAndViewport(true);
    const auto* box = part.findBody(block);
    ASSERT_NE(box, nullptr);
    auto face = [&](Vec3 normal) {
        const auto i = findFace(box->brep, [&](const auto& f) { return f.outwardNormal.dot(normal) > 0.99; });
        auto ref = box->brep.makeFaceRef(i, block);
        ref.sceneBodyTag = box->bodyTag;
        return ref;
    };
    const auto top = face({0,0,1}), side = face({1,0,0});
    auto a = box->brep.makeVertexRef(1, block), b = box->brep.makeVertexRef(2, block);
    a.sceneBodyTag = b.sceneBodyTag = box->bodyTag;
    auto* panel = window.blockUiPanel();
    auto* view = window.viewport3D();
    for (int mode : {0, 1, 2}) {
        view->clearSelection();
        window.executeCommand("UG_DATUM_AXIS");
        emit view->entityPicked(mode == 2 ? a : top, false);
        ASSERT_EQ(panel->activeCollector()->slotKey(), "ref2");
        EXPECT_EQ(panel->currentStepCue().ready, mode != 2);
        if (mode == 1) emit view->entityPicked(side, false);
        if (mode == 2) {
            emit view->entityPicked(a, false);
            EXPECT_TRUE(panel->collectorRefs("ref2").empty());
            EXPECT_FALSE(panel->currentStepCue().ready);
            emit view->entityPicked(b, false);
        }
        emit panel->okRequested();
        ASSERT_FALSE(panel->isCommandActive());
        const auto& datum = part.activeDatums().back();
        ASSERT_EQ(datum.kind, FeatureKind::DatumAxis);
        const auto& axis = datum.csys;
        if (mode == 0) {
            EXPECT_NEAR((axis.origin - top.centroid).length(), 0, 1e-7);
            EXPECT_NEAR(axis.zAxis.z, 1, 1e-7);
        } else if (mode == 1) {
            EXPECT_NEAR(axis.origin.x, 11, 1e-7);
            EXPECT_NEAR(axis.origin.z, 33, 1e-7);
            EXPECT_NEAR(axis.zAxis.y, 1, 1e-7);
        } else {
            EXPECT_NEAR((axis.origin - a.centroid).length(), 0, 1e-7);
            EXPECT_NEAR((axis.zAxis - (b.centroid - a.centroid).normalized()).length(), 0, 1e-7);
        }
    }
}

TEST(BusinessScenarios, AdaptiveDirection_ToolbarCanReuseCircleAndPointPairSelections) {
    MainWindow window;
    showForCommands(window);
    window.createNewPartTab("Toolbar vectors");
    auto& part = window.partDoc();
    const auto tag = addFeature(part, FeatureKind::Cylinder, "Side bore", {
        {"csys", {{"xAxis",{0,1,0}}, {"yAxis",{0,0,1}}, {"zAxis",{1,0,0}}}}, {"diameter", 8}, {"height", 12}});
    window.refreshAllNavigatorsAndViewport(true);
    auto* view = window.viewport3D();
    const auto* body = part.findBody(tag);
    ASSERT_NE(body, nullptr);
    TopoRef rim;
    for (int i = 1; i <= body->brep.edgeCount(); ++i)
        if (body->brep.inspectEdge(i).kind == AnalyticCurveKind::Circle) rim = body->brep.makeEdgeRef(i, tag);
    ASSERT_EQ(rim.kind, SubshapeKind::Edge);
    rim.sceneBodyTag = body->bodyTag;
    QComboBox* vectors = nullptr;
    for (auto* combo : window.findChildren<QComboBox*>())
        if (combo->findText("所选面法向/边方向") == 6) vectors = combo;
    ASSERT_NE(vectors, nullptr);
    auto useToolbar = [&](Vec3 expected) {
        view->clearSelection();
        window.executeCommand("UG_DATUM_AXIS");
        window.blockUiPanel()->setEnumIndex("axisPreset", 3);
        emit window.blockUiPanel()->okRequested();
        ASSERT_FALSE(window.blockUiPanel()->isCommandActive());
        ASSERT_EQ(part.activeDatums().back().kind, FeatureKind::DatumAxis);
        EXPECT_NEAR((part.activeDatums().back().csys.zAxis - expected).length(), 0, 1e-7);
    };
    view->setCurrentSelection({rim});
    vectors->setCurrentIndex(6);
    useToolbar({1,0,0});
    TopoRef a, b;
    a.kind = b.kind = SubshapeKind::Vertex;
    a.hasExactPickPoint = b.hasExactPickPoint = true;
    a.exactPickPoint = {1,1,2};
    b.exactPickPoint = {1,4,6};
    view->setCurrentSelection({a,b});
    emit vectors->activated(6);
    useToolbar({0,0.6,0.8});
}

TEST(BusinessScenarios, SketchPlacement_FaceOffsetsSurviveFinishNavigatorEditAndHostResize) {
    MainWindow window;
    showForCommands(window);
    window.createNewPartTab("Mounting plate");
    auto& part = window.partDoc();
    const auto plate = addBox(part, "Plate", {-20,-12,0}, {40,24,6});
    ASSERT_NE(plate, kNullTag);
    window.refreshAllNavigatorsAndViewport(true);
    const auto* body = part.primarySolidBody();
    ASSERT_NE(body, nullptr);
    const int top = findFace(body->brep, [](const auto& f) { return f.outwardNormal.z > 0.999; });
    ASSERT_GT(top, 0);
    auto face = body->brep.makeFaceRef(top, plate);
    face.sceneBodyTag = body->bodyTag;
    auto* view = window.viewport3D();
    view->setCurrentSelection({face});
    const auto count = part.features().size();
    const auto undo = part.undoManager().undoHistoryNames();
    ASSERT_TRUE(window.executeCommandHandled("UG_SKETCH_CREATE"));
    auto* panel = window.blockUiPanel();
    ASSERT_EQ(panel->collectorRefs("hostPlane").size(), 1u);
    EXPECT_EQ(panel->collectorRefs("hostPlane").front().transientIndex, top);
    for (auto* toggle : panel->findChildren<QCheckBox*>())
        if (toggle->text() == "反向平面法向") toggle->setChecked(true);
    ASSERT_TRUE(panel->boolValue("flipNormal"));
    ASSERT_TRUE(view->sketchPlacementPreview());
    const auto beforeRotation = *view->sketchPlacementPreview();
    panel->setTextValue("inPlaneAngleDeg", "30");
    panel->setTextValue("originOffsetU", "4");
    panel->setTextValue("originOffsetV", "-2");
    ASSERT_TRUE(view->sketchPlacementPreview());
    const auto expected = *view->sketchPlacementPreview();
    EXPECT_NEAR(expected.zAxis.z, -1, 1e-9);
    EXPECT_NEAR(expected.xAxis.dot(beforeRotation.xAxis), std::cos(std::numbers::pi / 6), 1e-9);
    EXPECT_NEAR(expected.xAxis.dot(beforeRotation.yAxis), 0.5, 1e-9);
    EXPECT_NEAR((expected.origin - face.centroid - expected.xAxis * 4 + expected.yAxis * 2).length(), 0, 1e-7);
    EXPECT_EQ(part.features().size(), count);
    EXPECT_EQ(part.undoManager().undoHistoryNames(), undo);
    panel->applyRequested();
    ASSERT_EQ(window.currentWorkbench(), AppWorkbench::SketchTask);
    ASSERT_TRUE(view->isInSketchTask());
    ASSERT_FALSE(panel->isCommandActive());
    EXPECT_FALSE(view->sketchPlacementPreview());
    ASSERT_EQ(part.features().size(), count + 1);
    const auto tag = part.features().back().tag;
    ASSERT_EQ(part.features().back().ownedSketch.get(), view->activeSketch());
    EXPECT_EQ(part.undoManager().nextUndoName(), "创建草图");
    view->activeSketch()->addCircle({0,0}, 2);
    window.executeCommand("UG_SKETCH_FINISH");
    ASSERT_EQ(window.currentWorkbench(), AppWorkbench::Modeling);

    auto checkPlacement = [&](const PartDocument& doc, double height) {
        const auto* feature = doc.findFeature(tag);
        ASSERT_NE(feature, nullptr);
        ASSERT_EQ(feature->kind, FeatureKind::Sketch);
        ASSERT_NE(feature->ownedSketch, nullptr);
        EXPECT_EQ(feature->parentTags, std::vector<SafeTag>{plate});
        ASSERT_EQ(feature->topoRefs.size(), 1u);
        EXPECT_EQ(feature->topoRefs.front().bodyFeatureTag, plate);
        const auto& attachment = feature->ownedSketch->attachment();
        EXPECT_TRUE(attachment.attachedToFace);
        EXPECT_EQ(attachment.hostFaceRef.bodyFeatureTag, plate);
        EXPECT_NEAR(attachment.frame.origin.x, expected.origin.x, 1e-7);
        EXPECT_NEAR(attachment.frame.origin.y, expected.origin.y, 1e-7);
        EXPECT_NEAR(attachment.frame.origin.z, height, 1e-7);
        EXPECT_NEAR((attachment.frame.xAxis - expected.xAxis).length(), 0, 1e-7);
        EXPECT_NEAR((attachment.frame.yAxis - expected.yAxis).length(), 0, 1e-7);
        EXPECT_NEAR((attachment.frame.zAxis - expected.zAxis).length(), 0, 1e-7);
    };
    ASSERT_NO_FATAL_FAILURE(checkPlacement(part, 6));
    auto* tree = window.findChild<QTreeWidget*>("UgPartNavigator");
    ASSERT_NE(tree, nullptr);
    const auto rows = tree->findItems(QString::fromStdString(part.findFeature(tag)->name),
                                      Qt::MatchExactly | Qt::MatchRecursive);
    ASSERT_EQ(rows.size(), 1);
    tree->itemDoubleClicked(rows.front(), 0);
    ASSERT_EQ(window.currentWorkbench(), AppWorkbench::SketchTask);
    ASSERT_FALSE(panel->isCommandActive());
    ASSERT_EQ(view->activeSketch(), part.findFeature(tag)->ownedSketch.get());
    ASSERT_EQ(view->activeSketch()->curves().size(), 1u);
    EXPECT_DOUBLE_EQ(view->activeSketch()->curves().front().radius, 2);
    window.executeCommand("UG_SKETCH_FINISH");
    ASSERT_EQ(part.features().size(), count + 1);

    PartDocument reopened;
    std::string error;
    ASSERT_TRUE(reopened.deserializeFromJsonString(part.serializeToJsonString(), &error)) << error;
    ASSERT_NO_FATAL_FAILURE(checkPlacement(reopened, 6));
    ASSERT_NE(reopened.findFeature(plate), nullptr);
    auto params = json::parse(reopened.findFeature(plate)->paramsJson);
    params["dz"] = 10;
    ASSERT_EQ(reopened.updateFeatureAtomic(plate, params.dump(), &error), ErrorCode::Ok) << error;
    ASSERT_NO_FATAL_FAILURE(checkPlacement(reopened, 10));
}

TEST(BusinessScenarios, SketchPlacement_AssemblyPreselectionOpensCorrectWorkPartAndCancelKeepsHistory) {
    MainWindow window;
    showForCommands(window);
    const int tab = window.createNewAssemblyTab("Housing");
    auto base = boxPart("Base", {}, {40,30,5});
    auto lid = boxPart("Lid", {}, {40,30,2});
    auto& assembly = window.assyDoc();
    ASSERT_NE(assembly.addComponent(base, "Base"), kNullTag);
    const auto occurrence = assembly.addComponent(lid, "Lid", RigidTransform::translation({0,0,12}));
    ASSERT_NE(occurrence, kNullTag);
    window.refreshAllNavigatorsAndViewport(true);
    const auto* solid = lid->primarySolidBody();
    ASSERT_NE(solid, nullptr);
    const int top = findFace(solid->brep, [](const auto& f) { return f.outwardNormal.z > 0.999; });
    ASSERT_GT(top, 0);
    auto ref = solid->brep.makeFaceRef(top, solid->ownerFeatureTag);
    ref.sceneBodyTag = solid->bodyTag;
    ref.componentInstanceTag = occurrence;
    window.viewport3D()->setCurrentSelection({ref});
    const auto baseCount = base->features().size(), lidCount = lid->features().size();
    const auto undo = lid->undoManager().undoHistoryNames();
    ASSERT_TRUE(window.executeCommandHandled("UG_SKETCH_CREATE"));
    ASSERT_EQ(window.currentWorkbench(), AppWorkbench::Modeling);
    ASSERT_EQ(window.activeDocumentTabIndex(), tab);
    ASSERT_TRUE(window.isInContextWorkPart());
    ASSERT_EQ(&window.partDoc(), lid.get());
    ASSERT_EQ(window.blockUiPanel()->collectorRefs("hostPlane").size(), 1u);
    ASSERT_TRUE(window.viewport3D()->sketchPlacementPreview());
    EXPECT_NEAR(window.viewport3D()->sketchPlacementPreview()->origin.z, 2, 1e-7);
    EXPECT_FALSE(window.viewport3D()->isInSketchTask());
    window.blockUiPanel()->cancelRequested();
    EXPECT_FALSE(window.blockUiPanel()->isCommandActive());
    EXPECT_FALSE(window.viewport3D()->sketchPlacementPreview());
    EXPECT_EQ(base->features().size(), baseCount);
    EXPECT_EQ(lid->features().size(), lidCount);
    EXPECT_EQ(lid->undoManager().undoHistoryNames(), undo);
}

TEST(BusinessScenarios, SketchPlacement_SectionNormalFollowsSpatialArcWhenGuideChanges) {
    MainWindow window;
    showForCommands(window);
    window.createNewPartTab("Bent tube");
    auto& part = window.partDoc();
    auto guide = [](double radius) {
        return json{{"subType","arc"}, {"p1",{radius,1,0}}, {"pMid",{0,1,radius}}, {"p2",{-radius,1,0}}};
    };
    const auto path = addFeature(part, FeatureKind::Curve3D, "Bend", guide(6));
    ASSERT_NE(path, kNullTag);
    window.refreshAllNavigatorsAndViewport(true);
    ASSERT_EQ(part.activeBodies().size(), 1u);
    const auto& curve = part.activeBodies().front();
    ASSERT_TRUE(curve.isCurve);
    auto edge = curve.brep.makeEdgeRef(1, path);
    edge.sceneBodyTag = curve.bodyTag;
    window.executeCommand("UG_SKETCH_CREATE");
    auto* panel = window.blockUiPanel();
    panel->setEnumIndex("sketchType", 1);
    ASSERT_NO_FATAL_FAILURE(selectObjects(window, "pathEdge", {edge}));
    panel->setTextValue("pathPercent", "25");
    const auto preview = window.viewport3D()->sketchPlacementPreview();
    ASSERT_TRUE(preview);
    const double s = std::sqrt(0.5);
    EXPECT_NEAR((preview->origin - Vec3{6*s,1,6*s}).length(), 0, 1e-6);
    EXPECT_NEAR((preview->zAxis - Vec3{-s,0,s}).length(), 0, 1e-6);
    panel->okRequested();
    ASSERT_TRUE(window.viewport3D()->isInSketchTask());
    window.viewport3D()->activeSketch()->addCircle({0,0}, 1);
    window.executeCommand("UG_SKETCH_FINISH");
    const auto tag = part.features().back().tag;
    EXPECT_EQ(part.features().back().parentTags, std::vector<SafeTag>{path});
    ASSERT_EQ(part.features().back().topoRefs.size(), 1u);
    EXPECT_EQ(part.features().back().topoRefs.front().kind, SubshapeKind::Edge);
    std::string error;
    ASSERT_EQ(part.updateFeatureAtomic(path, guide(8).dump(), &error), ErrorCode::Ok) << error;
    const auto* section = part.findFeature(tag);
    ASSERT_NE(section, nullptr);
    ASSERT_NE(section->ownedSketch, nullptr);
    EXPECT_FALSE(section->ownedSketch->attachment().attachedToFace);
    EXPECT_NEAR((section->ownedSketch->plane().origin - Vec3{8*s,1,8*s}).length(), 0, 1e-6);
    EXPECT_NEAR((section->ownedSketch->plane().zAxis - preview->zAxis).length(), 0, 1e-6);
}

TEST(BusinessScenarios, SketchSolver_ConflictingRadiusZeroWriteback) {
    // 4 and 7 also catch a least-squares writeback that happens to be 5 for 4 and 6.
    for (double second : {6.0, 7.0}) {
        SCOPED_TRACE(second);
        Sketch sketch;
        const int circle = sketch.addCircle({0,0}, 5);
        for (double radius : {4.0, second}) {
            SketchDimension dim;
            dim.kind = SketchDimensionKind::Radius;
            dim.entityA = circle;
            dim.entityAIsPoint = false;
            dim.value = radius;
            sketch.addDimension(dim);
        }
        ASSERT_EQ(sketch.dimensions().size(), 2u);
        const auto report = SketchSolverAndTools::solve(sketch);
        EXPECT_FALSE(report.converged);
        EXPECT_EQ(report.state, SketchDofState::OverConstrained);
        ASSERT_NE(sketch.findCurve(circle), nullptr);
        EXPECT_DOUBLE_EQ(sketch.findCurve(circle)->radius, 5);
    }
}

void checkLaserDxf(const QString& path) {
    SCOPED_TRACE(path.toStdString());
    QFile file(path);
    ASSERT_TRUE(file.open(QIODevice::ReadOnly | QIODevice::Text));
    const auto dxf = file.readAll();
    ASSERT_TRUE(dxf.contains("\nCIRCLE\n"));
    // Match DXF group codes within a single entity. Layer table entries alone
    // cannot establish that the tool path contains a circular cut.
    const auto lines = dxf.split('\n');
    QByteArray entity, layer;
    int innerCircles = 0, outerCuts = 0;
    for (qsizetype i = 0; i + 1 < lines.size(); i += 2) {
        const auto code = lines[i].trimmed();
        const auto value = lines[i+1].trimmed();
        if (code == "0") {
            entity = value;
            layer.clear();
        } else if (code == "8") {
            layer = value;
            if (layer == "OUTER_CUT" && (entity == "LINE" || entity == "LWPOLYLINE")) ++outerCuts;
        } else if (code == "40" && entity == "CIRCLE" && layer == "INNER_CUT") {
            EXPECT_NEAR(value.toDouble(), 4.0, 0.01);
            ++innerCircles;
        }
    }
    EXPECT_EQ(innerCircles, 1);
    EXPECT_GT(outerCuts, 0);
}

TEST(BusinessScenarios, SheetMetalAndLaserDxf_PostBendHoleMappedAsAnalyticCircle) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    MainWindow window;
    showForCommands(window);
    window.createNewPartTab("Folded panel");
    auto& part = window.partDoc();
    auto sm = std::make_shared<SheetMetalPartModel>();
    sm->prefs.thicknessMm = sm->prefs.innerBendRadiusMm = 2;
    sm->baseTabPolygonUV = {{-40,-25},{40,-25},{40,25},{-40,25}};
    sm->flanges.push_back({"bend", 0, {-40,-25}, {40,-25}, 20, 90});

    FeatureRecord panel;
    panel.kind = FeatureKind::SheetMetalPart;
    panel.ownedSheetMetal = sm;
    const auto base = commit(part, std::move(panel));
    ASSERT_NE(base, kNullTag);
    FeatureRecord hole;
    hole.kind = FeatureKind::Hole;
    hole.parentTags = {base};
    hole.paramsJson = R"({"diameterMm":8,"throughAll":true,"centers":[[7,4,2]],"axisDirection":[0,0,-1]})";
    ASSERT_NE(commit(part, std::move(hole)), kNullTag);
    ASSERT_NE(part.primarySolidBody(), nullptr);
    ASSERT_TRUE(sm->cutouts.empty());
    auto flat = SheetMetalOps::generateFlatPatternFromCurrentBody(*sm, &part.primarySolidBody()->brep);
    ASSERT_TRUE(flat.ok()) << flat.message;
    ASSERT_EQ(flat.value->bendLines.size(), 1u);
    const auto dxf = dir.filePath("panel.dxf");
    ASSERT_EQ(DraftingEngine::exportFlatPatternToLaserDxf(*flat.value, dxf.toStdString()), ErrorCode::Ok);
    checkLaserDxf(dxf);

    window.refreshAllNavigatorsAndViewport(true);
    const auto guiPath = QDir::temp().filePath("ugnx_laser_flat.dxf");
    ASSERT_FALSE(QFileInfo::exists(guiPath));
    ASSERT_TRUE(window.executeCommandHandled("UG_SMD_EXPORT_LASER_DXF"));
    checkLaserDxf(guiPath);
    EXPECT_TRUE(QFile::remove(guiPath));
}

TEST(BusinessScenarios, StandardPart_ModelingTabSurvivesArchiveAndRefusesUnfold) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    MainWindow window(nullptr, dir.filePath("recent.json").toStdString());
    showForCommands(window);
    window.createNewPartTab("Original");
    const int count = window.documentTabCount();
    ASSERT_TRUE(window.executeCommandHandled("UG_REUSE_FLAT_WASHER"));
    ASSERT_EQ(window.documentTabCount(), count + 1);
    ASSERT_EQ(window.currentWorkbench(), AppWorkbench::Modeling);
    const auto uuid = window.partDoc().prototypeUuid();
    const auto name = window.partDoc().partName();
    EXPECT_EQ(name, "GB97_M8");
    ASSERT_NE(window.partDoc().primarySolidBody(), nullptr);
    const auto volume = AnalysisOps::computeMassProperties(window.partDoc().primarySolidBody()->brep).volumeMm3;
    ASSERT_GT(volume, 0);
    const auto file = dir.filePath("washer.rgcad").toStdString();
    std::string error;
    ASSERT_TRUE(window.saveWorkspaceToFile(file, &error)) << error;
    window.activateDocumentTab(0);
    ASSERT_TRUE(window.loadWorkspaceFromFile(file, &error)) << error;
    EXPECT_EQ(window.documentTabCount(), count + 1);
    EXPECT_EQ(window.partDoc().prototypeUuid(), uuid);
    EXPECT_EQ(window.partDoc().partName(), name);
    ASSERT_NE(window.partDoc().primarySolidBody(), nullptr);
    EXPECT_NEAR(AnalysisOps::computeMassProperties(window.partDoc().primarySolidBody()->brep).volumeMm3,
                volume, 1e-4);
    const auto before = window.partDoc().serializeToJsonString();
    const auto laserFile = QDir::temp().filePath("ugnx_laser_flat.dxf");
    ASSERT_FALSE(QFileInfo::exists(laserFile));
    for (const auto* command : {"UG_SMD_UNBEND_TOGGLE", "UG_SMD_FLAT_PATTERN", "UG_SMD_EXPORT_LASER_DXF"}) {
        SCOPED_TRACE(command);
        ASSERT_TRUE(window.executeCommandHandled(command));
        EXPECT_EQ(window.partDoc().serializeToJsonString(), before);
        EXPECT_EQ(window.currentWorkbench(), AppWorkbench::Modeling);
        EXPECT_FALSE(QFileInfo::exists(laserFile));
    }
}

TEST(BusinessScenarios, DraftingAndBom_IsoTrueLengthAssociativeUpdateToleranceDxfAndBomReconciliation) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    auto aluminum = std::make_shared<PartDocument>("BRACKET");
    auto& part = *aluminum;
    part.setMaterialId("al_6061");
    ASSERT_TRUE(part.expressions().setExpression("bracket_h", "12").ok());
    ASSERT_NE(extrudeRectangle(part, 100, 40, "bracket_h"), kNullTag);
    ASSERT_NE(part.primarySolidBody(), nullptr);

    DrawingSheet sheet;
    sheet.size = DrawingSheetSize::A4_Landscape;
    DraftingEngine::createStandardThreeViewsAndIso(sheet, part);
    ASSERT_EQ(sheet.views.size(), 4u);
    auto anchor = [&](StandardViewOrientation orientation, Dimension2DKind kind, double length) {
        for (const auto& view : sheet.views) {
            if (view.orientation != orientation) continue;
            for (const auto& line : view.lines) {
                if (line.sourceEdgeIndex <= 0 || line.polylinePaperMm.size() != 2 ||
                    std::abs(line.trueEdgeLengthMm - length) > 1e-5) continue;
                DraftingDimension2D dim;
                dim.id = sheet.dimensions.size() + 1;
                dim.kind = kind;
                dim.p1SheetMm = view.sheetPositionMm + line.polylinePaperMm.front();
                dim.p2SheetMm = view.sheetPositionMm + line.polylinePaperMm.back();
                dim.textSheetMm = (dim.p1SheetMm + dim.p2SheetMm) * 0.5 + Vec2{6,6};
                if (!drafting_detail::anchorDimension(dim, view, line)) continue;
                if (orientation == StandardViewOrientation::Isometric) {
                    EXPECT_NEAR((dim.p2SheetMm-dim.p1SheetMm).length()/view.scale,
                                100*std::sqrt(2.0/3.0), 1e-4);
                }
                EXPECT_TRUE(dim.hasTrueModelAnchor);
                EXPECT_NEAR(dim.modelValue, length, 1e-5);
                sheet.dimensions.push_back(dim);
                return true;
            }
        }
        return false;
    };
    ASSERT_TRUE(anchor(StandardViewOrientation::Isometric, Dimension2DKind::ParallelAligned, 100));
    ASSERT_TRUE(anchor(StandardViewOrientation::Front, Dimension2DKind::Vertical, 12));
    DraftingDimension2D diameter;
    diameter.id = 3;
    diameter.kind = Dimension2DKind::Diameter;
    diameter.prefix = "Φ";
    diameter.modelValue = 20;
    diameter.upperTol = "+0.05";
    diameter.lowerTol = "-0.05";
    diameter.ownerViewId = sheet.views[1].viewId;
    diameter.p2SheetMm = sheet.views[1].sheetPositionMm;
    diameter.p1SheetMm = diameter.p2SheetMm + Vec2{10*sheet.views[1].scale,0};
    diameter.textSheetMm = diameter.p1SheetMm + Vec2{8,8};
    sheet.dimensions.push_back(diameter);

    ASSERT_TRUE(part.expressions().setExpression("bracket_h", "16").ok());
    ASSERT_EQ(part.regenerateAll(), ErrorCode::Ok);
    DraftingEngine::updateSheetFromPart(sheet, part);
    ASSERT_EQ(sheet.dimensions.size(), 3u);
    EXPECT_FALSE(sheet.dimensions[0].isOrphaned);
    EXPECT_NEAR(sheet.dimensions[0].modelValue, 100, 1e-5);
    EXPECT_FALSE(sheet.dimensions[1].isOrphaned);
    EXPECT_NEAR(sheet.dimensions[1].modelValue, 16, 1e-5);
    const QRectF titleBlock(sheet.paperDimensionsMm().x - 5 - 180, 5, 180, 56);
    for (const auto& v : sheet.views) {
        const auto& box = v.localBounds2D;
        ASSERT_TRUE(box.valid());
        const QRectF viewRect(v.sheetPositionMm.x + box.minPt.x, v.sheetPositionMm.y + box.minPt.y,
                              box.size().x, box.size().y);
        EXPECT_FALSE(viewRect.intersects(titleBlock)) << v.name;
    }
    const auto dxf = dir.filePath("bracket.dxf"), svg = dir.filePath("bracket.svg");
    ASSERT_EQ(DraftingEngine::exportSheetToDxf(sheet, dxf.toStdString()), ErrorCode::Ok);
    ASSERT_EQ(DraftingEngine::exportSheetToSvg(sheet, svg.toStdString()), ErrorCode::Ok);
    for (const auto& path : {dxf, svg}) {
        QFile file(path);
        ASSERT_TRUE(file.open(QIODevice::ReadOnly));
        // Symmetric tolerances are combined into one ±0.05 label.
        EXPECT_TRUE(file.readAll().contains("0.05")) << path.toStdString();
    }

    auto steel = part.cloneIndependentVariant();
    steel->setMaterialId("steel_45");
    ASSERT_NE(steel->primarySolidBody(), nullptr);
    ASSERT_NE(part.primarySolidBody(), nullptr);
    AssemblyDocument assy("Brackets");
    const auto a = assy.addComponent(aluminum, "A");
    const auto b = assy.addComponent(steel, "B", RigidTransform::translation({120,0,0}));
    const auto group = assy.createSubAssemblyNode("Suppressed");
    ASSERT_NE(assy.findComponent(group), nullptr);
    ASSERT_NE(assy.addComponentUnder(group, aluminum, "Excluded", {}), kNullTag);
    ASSERT_NE(assy.findComponent(a), nullptr);
    ASSERT_NE(assy.findComponent(b), nullptr);
    assy.findComponent(b)->visible = false;
    assy.findComponent(group)->suppressed = true;
    DrawingSheet bom;
    DraftingEngine::updateSheetFromAssembly(bom, assy, false);
    ASSERT_EQ(bom.bomRows.size(), 2u);
    EXPECT_NE(bom.bomRows[0].prototypeKey, bom.bomRows[1].prototypeKey);
    EXPECT_NE(bom.bomRows[0].materialName, bom.bomRows[1].materialName);
    std::set<SafeTag> occurrences;
    double sum = 0;
    for (const auto& row : bom.bomRows) {
        EXPECT_EQ(row.partName, "BRACKET");
        EXPECT_EQ(row.quantity, 1);
        ASSERT_EQ(row.componentTags.size(), 1u);
        occurrences.insert(row.componentTags.front());
        EXPECT_FALSE(row.blankSizeMm.empty());
        EXPECT_GT(row.totalMassKg, 0);
        sum += row.totalMassKg;
    }
    EXPECT_EQ(occurrences, (std::set<SafeTag>{a,b}));
    const auto mass = AnalysisOps::computeHeterogeneousMassProperties({
        {part.primarySolidBody()->brep, part.material(), assy.designWorldTransform(*assy.findComponent(a))},
        {steel->primarySolidBody()->brep, steel->material(), assy.designWorldTransform(*assy.findComponent(b))}
    });
    EXPECT_LT(std::abs(sum - mass.massKg), 1e-4);
}

TEST(BusinessScenarios, CliBatchSafety_HelpUnknownInspectBomAndCompare) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto cli = QDir(QCoreApplication::applicationDirPath()).filePath("rgcad-cli");
    QByteArray output;
    auto run = [&](const QStringList& args, bool success, json* report = nullptr) {
        SCOPED_TRACE(args.join(' ').toStdString());
        QProcess process;
        process.setWorkingDirectory(dir.path());
        process.start(cli, args);
        ASSERT_TRUE(process.waitForStarted()) << process.errorString().toStdString();
        ASSERT_TRUE(process.waitForFinished(30000)) << process.errorString().toStdString();
        const auto errors = process.readAllStandardError().toStdString();
        output = process.readAllStandardOutput();
        ASSERT_EQ(process.exitStatus(), QProcess::NormalExit) << errors;
        ASSERT_EQ(process.exitCode() == 0, success) << process.exitCode() << " " << errors << output.toStdString();
        if (report) {
            *report = json::parse(output.toStdString(), nullptr, false);
            ASSERT_TRUE(report->is_object()) << output.toStdString() << errors;
        }
    };
    auto entries = [&] {
        return QDir(dir.path()).entryList(QDir::AllEntries | QDir::Hidden | QDir::System | QDir::NoDotAndDotDot);
    };
    ASSERT_TRUE(entries().isEmpty());
    ASSERT_NO_FATAL_FAILURE(run({"--help"}, true));
    EXPECT_TRUE(output.contains("--inspect"));
    ASSERT_TRUE(entries().isEmpty()) << entries().join(',').toStdString();
    ASSERT_NO_FATAL_FAILURE(run({"--bogus-flag"}, false));
    ASSERT_TRUE(entries().isEmpty()) << entries().join(',').toStdString();

    const auto block = ModelingOps::makeBlock({}, 40, 40, 2);
    const auto plateA = squareSheet(40), plateB = squareSheet(40, 0.20);
    ASSERT_TRUE(block.ok() && plateA.ok() && plateB.ok());
    const auto solid = dir.filePath("solid.step");
    const auto sheet = dir.filePath("open.step");
    const auto offset = dir.filePath("offset.step");
    ASSERT_EQ(CadExchange::exportStep(solid.toStdString(), {{"Block", *block.value}}), ErrorCode::Ok);
    ASSERT_EQ(CadExchange::exportStep(sheet.toStdString(), {{"Plate", *plateA.value}}), ErrorCode::Ok);
    ASSERT_EQ(CadExchange::exportStep(offset.toStdString(), {{"Offset", *plateB.value}}), ErrorCode::Ok);

    json closed, open;
    ASSERT_NO_FATAL_FAILURE(run({"--inspect", solid, "--require-solid"}, true, &closed));
    EXPECT_EQ(closed.at("quotationReady"), true);
    EXPECT_EQ(closed.at("geometryKind"), "closed_solid");
    EXPECT_EQ(closed.at("detectedUnit"), "mm");
    ASSERT_EQ(closed.at("bodies").size(), 1u);
    const auto& blank = closed.at("bodies").at(0).at("blankSizeMm");
    ASSERT_EQ(blank.size(), 3u);
    EXPECT_NEAR(blank.at(0).get<double>(), 40, 1e-5);
    EXPECT_NEAR(blank.at(1).get<double>(), 40, 1e-5);
    EXPECT_NEAR(blank.at(2).get<double>(), 2, 1e-5);
    ASSERT_NO_FATAL_FAILURE(run({"--inspect", sheet, "--require-solid"}, false, &open));
    EXPECT_EQ(open.at("quotationReady"), false);
    EXPECT_EQ(open.at("geometryKind"), "open_sheet");
    ASSERT_NO_FATAL_FAILURE(run({"--inspect", sheet, "--strict"}, false, &open));
    EXPECT_EQ(open.at("quotationReady"), false);

    // Two uses of one prototype and a hidden, distinct prototype with the same name.
    auto one = boxPart("BRACKET", {}, {40,20,2});
    auto two = boxPart("BRACKET", {}, {40,20,3});
    one->setMaterialId("al_6061");
    two->setMaterialId("steel_45");
    auto assembly = std::make_shared<AssemblyDocument>("Batch");
    assembly->addComponent(one, "Left");
    assembly->addComponent(one, "Right", RigidTransform::translation({50,0,0}));
    const auto hidden = assembly->addComponent(two, "Rear", RigidTransform::translation({0,30,0}));
    ASSERT_NE(assembly->findComponent(hidden), nullptr);
    assembly->findComponent(hidden)->visible = false;
    const auto suppressed = assembly->createSubAssemblyNode("Optional");
    ASSERT_NE(assembly->findComponent(suppressed), nullptr);
    ASSERT_NE(assembly->addComponentUnder(suppressed, two, "Spare", {}), kNullTag);
    assembly->findComponent(suppressed)->suppressed = true;
    WorkspaceBundle bundle;
    bundle.assemblies.push_back(assembly);
    const auto model = dir.filePath("batch.rgcad"), csv = dir.filePath("bom.csv");
    ASSERT_TRUE(WorkspaceArchive::saveBundleToFile(model.toStdString(), bundle));
    const auto before = entries();
    json bom, exported;
    ASSERT_NO_FATAL_FAILURE(run({"--bom", model}, true, &bom));
    EXPECT_EQ(entries(), before);
    ASSERT_NO_FATAL_FAILURE(run({"--bom", model, csv}, true, &exported));
    ASSERT_EQ(bom.at("rows"), exported.at("rows"));
    ASSERT_EQ(bom.at("rows").size(), 2u);
    EXPECT_EQ(bom.at("totalQuantity"), 3);
    std::set<std::string> prototypes;
    for (const auto& row : bom.at("rows")) {
        const auto key = row.at("prototypeKey").get<std::string>();
        prototypes.insert(key);
        EXPECT_EQ(row.at("quantity"), key == one->prototypeUuid() ? 2 : 1);
        EXPECT_EQ(row.at("material"), key == one->prototypeUuid() ? "al_6061" : "steel_45");
        EXPECT_EQ(row.at("blankSizeMm").size(), 3u);
    }
    EXPECT_EQ(prototypes, (std::set<std::string>{one->prototypeUuid(),two->prototypeUuid()}));
    QFile file(csv);
    ASSERT_TRUE(file.open(QIODevice::ReadOnly));
    const auto records = file.readAll();
    EXPECT_EQ(records.count("BRACKET"), 2);
    for (const auto& key : prototypes) EXPECT_TRUE(records.contains(QByteArray::fromStdString(key)));

    json comparison;
    ASSERT_NO_FATAL_FAILURE(run({"--compare", sheet, offset}, true, &comparison));
    EXPECT_EQ(comparison.at("valid"), true);
    EXPECT_NEAR(comparison.at("symmetricRmsMm").get<double>(), 0.20, 1e-5);
    for (const auto* key : {"aToB","bToA"}) {
        EXPECT_NEAR(comparison.at(key).at("rmsMm").get<double>(), 0.20, 1e-5);
        EXPECT_GT(comparison.at(key).at("coverageRatio").get<double>(), 0.95);
    }
}

void expectRgb(const ColorRgba& actual, const ColorRgba& expected, double tolerance = 0.0) {
    EXPECT_NEAR(actual.r, expected.r, tolerance);
    EXPECT_NEAR(actual.g, expected.g, tolerance);
    EXPECT_NEAR(actual.b, expected.b, tolerance);
}

TEST(BusinessScenarios, MicroFastenersElectronicsMaterialsAndSingleFaceColorClear) {
    constexpr struct { const char* name; double diameter, pitch; } threads[] = {
        {"M1", 1.0, 0.25}, {"M1.2", 1.2, 0.25}, {"M1.4", 1.4, 0.30},
        {"M1.6", 1.6, 0.35}, {"M2", 2.0, 0.40}, {"M2.5", 2.5, 0.45}
    };
    for (const auto& [name, diameter, pitch] : threads) {
        SCOPED_TRACE(name);
        const auto spec = StandardsDb::lookupThreadSpec(name);
        EXPECT_EQ(spec.designation, name);
        EXPECT_TRUE(spec.isCoarse);
        EXPECT_DOUBLE_EQ(spec.nominalDiaMm, diameter);
        EXPECT_DOUBLE_EQ(spec.pitchMm, pitch);
    }
    EXPECT_NEAR(StandardsDb::lookupThreadSpec("M2.5").minorDiaMm, 2.01286, 1e-5);

    StandardPartParams screw;
    screw.kind = StandardPartKind::SocketCapScrew_GB70;
    screw.nominalDiaMm = 1.2;
    screw.lengthMm = 4.0;
    const auto part = ReuseLibrary::generateStandardPart(screw);
    ASSERT_NE(part, nullptr);
    const auto* body = part->primarySolidBody();
    ASSERT_NE(body, nullptr);
    ASSERT_TRUE(body->brep.isValidSolid());
    // A valid larger catalog screw would still be the wrong fit.
    EXPECT_GT(findFace(body->brep, [](const auto& f) {
        return f.kind == AnalyticSurfaceKind::Cylinder && std::abs(f.radius - 0.6) < 1e-5;
    }), 0);

    constexpr std::pair<const char*, double> materials[] = {
        {"pc_optical", 1200}, {"fr4_pcb", 1850}, {"adc12_diecast", 2740},
        {"sus301_shield", 7930}, {"cover_glass", 2480}
    };
    for (const auto& [id, density] : materials) {
        SCOPED_TRACE(id);
        const auto& material = MaterialLibrary::findById(id);
        EXPECT_EQ(material.id, id);
        EXPECT_DOUBLE_EQ(material.densityKgPerM3, density);
    }

    auto& layers = part->layers();
    const auto tag = body->ownerFeatureTag;
    const auto blue = ColorRgba::fromRgb8(15, 60, 240);
    layers.setFaceColor(tag, 1, ColorRgba::fromRgb8(230, 30, 10));
    layers.setFaceColor(tag, 2, blue);
    ASSERT_TRUE(layers.objectProps(tag).faceColors.contains(1));
    EXPECT_TRUE(layers.clearSingleFaceColor(tag, 1));
    const auto colors = layers.objectProps(tag).faceColors;
    EXPECT_FALSE(colors.contains(1));
    ASSERT_TRUE(colors.contains(2));
    expectRgb(colors.at(2), blue);
    EXPECT_FALSE(layers.clearSingleFaceColor(tag, 1));
}

TEST(BusinessScenarios, ModelingOps_AnnularHollowSweepCavityLoftAndThinWallDraft) {
    using std::numbers::pi;
    auto annulus = [](double z, double outer, double inner) {
        Sketch section;
        section.attachment().frame.origin.z = z;
        section.addCircle({}, outer);
        section.addCircle({}, inner);
        return SketchSolverAndTools::buildProfileFaceOrWire(section);
    };
    const auto base = annulus(0, 5, 3);
    ASSERT_TRUE(base.ok()) << base.message;
    const auto path = CurveSurfaceOps::makeLine3D({}, {0,0,20});
    ASSERT_TRUE(path.ok()) << path.message;
    const auto tube = ModelingOps::sweepAlongPath(*base.value, *path.value);
    ASSERT_TRUE(tube.ok()) << tube.message;
    ASSERT_TRUE(tube.value->isValidSolid());
    EXPECT_NEAR(AnalysisOps::computeMassProperties(*tube.value).volumeMm3, 320 * pi, 2.0);

    // The bore and outer radius each grow by 1 mm. Area varies linearly from 16π to 20π.
    const auto top = annulus(20, 6, 4);
    ASSERT_TRUE(top.ok()) << top.message;
    const auto loft = ModelingOps::loftSections({*base.value, *top.value}, true, true);
    ASSERT_TRUE(loft.ok()) << loft.message;
    ASSERT_TRUE(loft.value->isValidSolid());
    EXPECT_NEAR(AnalysisOps::computeMassProperties(*loft.value).volumeMm3, 360 * pi, 2.0);

    Sketch circle;
    circle.addCircle({}, 5);
    const auto disk = SketchSolverAndTools::buildProfileFaceOrWire(circle);
    ASSERT_TRUE(disk.ok()) << disk.message;
    ExtrudeParams wall;
    wall.endDistanceMm = 10;
    wall.thinWall = true;
    wall.thinWallInnerOffsetMm = wall.thinWallOuterOffsetMm = 1;
    wall.draftAngleDeg = 3;
    const auto drafted = ModelingOps::extrude(*disk.value, wall);
    ASSERT_TRUE(drafted.ok()) << drafted.message;
    ASSERT_TRUE(drafted.value->isValidSolid());
    // Both radii shrink by the same amount, preserving the 2 mm radial wall.
    const double shrink = wall.endDistanceMm * std::tan(wall.draftAngleDeg * pi / 180);
    const double volume = pi * wall.endDistanceMm * (6 - 4) * (6 + 4 - shrink);
    EXPECT_NEAR(AnalysisOps::computeMassProperties(*drafted.value).volumeMm3, volume, 1.0);
}

TEST(BusinessScenarios, SketchSolver_DisconnectedComponentsAndStadiumSlotEquidistantOffset) {
    using std::numbers::pi;
    Sketch sketch;
    std::vector<std::pair<int, Vec2>> expectedPoints;
    for (int i = 0; i < 3; ++i) {
        const double y = 20.0 * i;
        const int anchor = sketch.addPoint({0,y}, false, true);
        const int end = sketch.addPoint({8,y + 1});
        const int line = sketch.addLine(anchor, end);
        SketchConstraint horizontal;
        horizontal.kind = SketchConstraintKind::Horizontal;
        horizontal.entityA = line;
        horizontal.entityAIsPoint = false;
        sketch.addConstraint(horizontal);
        SketchDimension length;
        length.kind = SketchDimensionKind::LinearParallel;
        length.entityA = line;
        length.entityAIsPoint = false;
        length.value = 10 + i;
        sketch.addDimension(length);
        expectedPoints.push_back({end, {length.value, y}});
    }
    const int freeA = sketch.addPoint({30,4}), freeB = sketch.addPoint({38,9});
    sketch.addLine(freeA, freeB);
    expectedPoints.push_back({freeA, {30,4}});
    expectedPoints.push_back({freeB, {38,9}});
    const auto report = SketchSolverAndTools::solve(sketch);
    ASSERT_TRUE(report.converged) << report.statusTextZh;
    EXPECT_EQ(report.state, SketchDofState::UnderConstrained);
    EXPECT_EQ(report.remainingDof, 4);
    EXPECT_EQ(report.redundantOrConflictingCount, 0);
    EXPECT_LT(report.maxResidual, 1e-5);
    EXPECT_LE(report.iterations, 8); // Maximum per component, independent of machine load.
    for (const auto& [id, expected] : expectedPoints) {
        ASSERT_NE(sketch.findPoint(id), nullptr);
        EXPECT_NEAR((sketch.findPoint(id)->pos - expected).length(), 0, 1e-5) << id;
    }

    Sketch slot;
    const auto original = slot.addObroundSlot({0,0}, {10,0}, 4);
    ASSERT_EQ(original.size(), 4u);
    auto checkSlot = [&](double perimeter, double area) {
        const auto profile = SketchSolverAndTools::buildProfileFaceOrWire(slot, true);
        ASSERT_TRUE(profile.ok()) << profile.message;
        ASSERT_EQ(profile.value->faceCount(), 1);
        GProp_GProps boundary, surface;
        BRepGProp::LinearProperties(profile.value->shape(), boundary);
        BRepGProp::SurfaceProperties(profile.value->shape(), surface);
        EXPECT_NEAR(boundary.Mass(), perimeter, 0.05);
        EXPECT_NEAR(surface.Mass(), area, 0.2);
    };
    ASSERT_NO_FATAL_FAILURE(checkSlot(20 + 4 * pi, 40 + 4 * pi));
    const auto offset = SketchSolverAndTools::offsetChain(slot, original, 1.0);
    ASSERT_EQ(offset.size(), 4u);
    // Measure the new contour alone, without counting the original as a hole.
    for (int id : original) ASSERT_TRUE(slot.setCurveConstruction(id, true));
    checkSlot(20 + 6 * pi, 60 + 9 * pi);
}

TEST(BusinessScenarios, SheetMetalConversion_BlindPocketNotTurnedIntoLaserThroughHole) {
    using std::numbers::pi;
    const auto stock = ModelingOps::makeBlock({}, 60, 40, 2);
    ASSERT_TRUE(stock.ok()) << stock.message;
    HoleParams hole;
    hole.centers = {{15,20,2}};
    hole.diameterMm = 6;
    hole.throughAll = true;
    const auto drilled = ModelingOps::makeHoles(*stock.value, hole);
    ASSERT_TRUE(drilled.ok()) << drilled.message;
    hole.centers = {{45,20,2}};
    hole.diameterMm = 8;
    hole.throughAll = false;
    hole.depthMm = 1;
    hole.tipAngleDeg = 180; // Flat bottom at Z=1, no conical point breaking through.
    const auto plate = ModelingOps::makeHoles(*drilled.value, hole);
    ASSERT_TRUE(plate.ok()) << plate.message;
    ASSERT_NEAR(AnalysisOps::computeMassProperties(*plate.value).volumeMm3,
                4800 - 18 * pi - 16 * pi, 1e-4);

    auto convert = [](const BrepBody& body) {
        const int top = findFace(body, [](const auto& f) {
            return f.kind == AnalyticSurfaceKind::Plane && std::abs(f.centroid.z - 2) < 1e-6;
        });
        return SheetMetalOps::convertSolidToSheetMetal(body, top);
    };
    auto checkBlank = [](const SheetMetalPartModel& model, const BrepBody* current) {
        const auto flat = SheetMetalOps::generateFlatPatternFromCurrentBody(model, current);
        ASSERT_TRUE(flat.ok()) << flat.message;
        int cutouts = 0;
        for (const auto& loop : flat.value->analyticLoops) {
            if (loop.isOuterBoundary) continue;
            ++cutouts;
            ASSERT_EQ(loop.curves.size(), 1u);
            const auto& circle = loop.curves.front();
            EXPECT_EQ(circle.kind, FlatCurveKind::Circle);
            EXPECT_NEAR(circle.radiusMm, 3, 1e-5);
            const auto expected = model.basePlane.projectToUV({15,20,2});
            EXPECT_NEAR((circle.center - expected).length(), 0, 1e-5);
        }
        EXPECT_EQ(cutouts, 1);
        EXPECT_NEAR(flat.value->totalCutPerimeterMm, 200 + 6 * pi, 1e-4);
        EXPECT_NEAR(AnalysisOps::computeMassProperties(flat.value->flatBody).volumeMm3,
                    4800 - 18 * pi, 1e-4);
    };

    // Exercise downstream machining independently of direct conversion. Both
    // paths must yield the same laser contour, even when the pocket is present.
    const auto uncut = convert(*stock.value);
    ASSERT_TRUE(uncut.ok()) << uncut.message;
    checkBlank(*uncut.value, &*plate.value);

    const auto model = convert(*plate.value);
    ASSERT_TRUE(model.ok()) << model.message;
    EXPECT_NEAR(model.value->prefs.thicknessMm, 2, 1e-6);
    ASSERT_EQ(model.value->cutouts.size(), 1u);
    EXPECT_TRUE(model.value->cutouts.front().circular);
    EXPECT_NEAR(model.value->cutouts.front().diameterOrWidthMm, 6, 1e-5);

    checkBlank(*model.value, nullptr);
}

TEST(BusinessScenarios, HierarchicalXcafStepExport_PreservesSharedPrototypesSubAssemblyAndColors) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto path = dir.filePath("brackets.step").toStdString();
    const auto block = ModelingOps::makeBlock({}, 12, 8, 3);
    ASSERT_TRUE(block.ok()) << block.message;
    const auto faceColor = ColorRgba::fromRgb8(32, 92, 216);
    const auto overrideColor = ColorRgba::fromRgb8(232, 72, 24);
    StepExportPrototype bracket;
    bracket.prototypeId = "BRK";
    bracket.partName = "Bracket";
    bracket.bodies = {*block.value};
    bracket.bodyFaceColors = {{{1, faceColor}}};
    std::vector<StepExportOccurrence> occurrences(1);
    occurrences.front().instanceName = "Carrier";
    occurrences.front().isSubAssembly = true;
    for (int i = 0; i < 3; ++i) {
        auto& child = occurrences.emplace_back();
        child.instanceName = "Bracket_" + std::to_string(i + 1);
        child.parentOccurrenceIndex = 0;
        child.prototypeId = bracket.prototypeId;
        child.localTransform = RigidTransform::translation({20.0 * i, 0, 0});
        if (i == 1) {
            child.hasOverrideColor = true;
            child.overrideColor = overrideColor;
        }
    }
    std::string error;
    ASSERT_EQ(CadExchange::exportStepHierarchy(path, "Frame", {bracket}, occurrences,
                                               StepSchemaVersion::AP242, &error), ErrorCode::Ok) << error;
    const auto imported = CadExchange::importStepToAssembly(path);
    ASSERT_TRUE(imported.ok()) << imported.message;
    ASSERT_TRUE(imported.value->isAssemblyStructure);
    ASSERT_NE(imported.value->assembly, nullptr);
    ASSERT_EQ(imported.value->uniqueParts.size(), 1u);
    const auto& shared = imported.value->uniqueParts.front();
    ASSERT_NE(shared, nullptr);
    const auto& components = imported.value->assembly->components();
    ASSERT_EQ(components.size(), 4u);
    const auto parent = std::find_if(components.begin(), components.end(),
                                     [](const auto& c) { return c.isSubAssemblyNode; });
    ASSERT_NE(parent, components.end());
    EXPECT_EQ(parent->parentComponentTag, kNullTag);
    ASSERT_NE(parent->instanceTag, kNullTag);

    // Identify the second bracket by placement even if STEP reorders the labels.
    std::vector<const AssemblyComponent*> leaves;
    for (const auto& c : components) {
        if (c.isSubAssemblyNode) continue;
        EXPECT_EQ(c.parentComponentTag, parent->instanceTag);
        EXPECT_EQ(c.part, shared);
        leaves.push_back(&c);
    }
    ASSERT_EQ(leaves.size(), 3u);
    std::sort(leaves.begin(), leaves.end(), [](auto* a, auto* b) {
        return a->transform.trans.x < b->transform.trans.x;
    });
    for (std::size_t i = 0; i < leaves.size(); ++i) {
        EXPECT_NEAR(leaves[i]->transform.trans.x, 20.0 * i, 1e-5);
        EXPECT_EQ(leaves[i]->useOverrideColor, i == 1) << leaves[i]->instanceName;
    }
    expectRgb(leaves[1]->overrideColor, overrideColor, 0.01);

    const auto* body = shared->primarySolidBody();
    ASSERT_NE(body, nullptr);
    const auto faceColors = shared->layers().objectProps(body->ownerFeatureTag).faceColors;
    // STEP may renumber faces, so locate the colored face by its original centroid.
    const auto center = block.value->inspectFace(1).centroid;
    const int face = findFace(body->brep, [&](const auto& f) { return (f.centroid - center).length() < 1e-5; });
    ASSERT_GT(face, 0);
    ASSERT_TRUE(faceColors.contains(face));
    expectRgb(faceColors.at(face), faceColor, 0.01);
}

using CreoFiles = std::map<std::string, QByteArray>;

// main() already redirects QSettings into the process's temporary directory.
// Do not let a developer's bridge URL, token or mode influence either engine.
class ScopedCreoSettings {
public:
    ScopedCreoSettings() {
        settings_.beginGroup("creoBridge");
        for (const auto& key : settings_.allKeys()) original_[key] = settings_.value(key);
        settings_.remove("");
        for (const auto* key : {"RUIGOU_CREO_BRIDGE_URL", "RUIGOU_CREO_BRIDGE_TOKEN", "RUIGOU_CREO_MODE",
                                "RUIGOU_CADMPEG_EXE", "RUIGOU_CREO_SKIP_ECAD_PASSIVES", "RGCAD_TEST_CADMPEG_ROOT"}) {
            environment_[key] = qgetenv(key);
            qunsetenv(key);
        }
    }
    ~ScopedCreoSettings() {
        settings_.remove("");
        for (const auto& [key, value] : original_) settings_.setValue(key, value);
        for (const auto& [key, value] : environment_) {
            if (value.isNull()) qunsetenv(key.constData());
            else qputenv(key.constData(), value);
        }
    }
private:
    QSettings settings_{QSettings::defaultFormat(), QSettings::UserScope, "UGNXStudio", "Studio4"};
    std::map<QString, QVariant> original_;
    std::map<QByteArray, QByteArray> environment_;
};

void writeCreoFiles(const QDir& project, const CreoFiles& files) {
    for (const auto& [relative, bytes] : files) {
        SCOPED_TRACE(relative);
        QFile file(project.filePath(QString::fromStdString(relative)));
        ASSERT_TRUE(QDir().mkpath(QFileInfo(file).absolutePath()));
        ASSERT_TRUE(file.open(QIODevice::WriteOnly)) << file.errorString().toStdString();
        ASSERT_EQ(file.write(bytes), bytes.size());
    }
}

// Read exact entry names, not substrings: ".asm.1" is also a prefix of ".asm.12".
void expectCreoZip(const QByteArray& zip, const CreoFiles& expected) {
    auto u16 = [&](qsizetype i) { return qFromLittleEndian<quint16>(zip.constData() + i); };
    auto u32 = [&](qsizetype i) { return qFromLittleEndian<quint32>(zip.constData() + i); };
    ASSERT_GE(zip.size(), 22);
    const auto end = zip.size() - 22;
    ASSERT_EQ(u32(end), 0x06054b50u);
    ASSERT_EQ(u16(end + 8), expected.size());
    ASSERT_EQ(u16(end + 10), expected.size());
    qsizetype central = u32(end + 16);
    ASSERT_EQ(central + u32(end + 12), end);
    const auto dataEnd = central;
    std::set<std::string> seen;
    for (std::size_t i = 0; i < expected.size(); ++i) {
        ASSERT_LE(central + 46, end);
        ASSERT_EQ(u32(central), 0x02014b50u);
        const auto nameSize = u16(central + 28);
        ASSERT_LE(central + 46 + nameSize, end);
        const auto name = zip.mid(central + 46, nameSize).toStdString();
        SCOPED_TRACE(name);
        ASSERT_TRUE(seen.insert(name).second);
        ASSERT_TRUE(expected.contains(name));
        const auto& bytes = expected.at(name);
        const qsizetype local = u32(central + 42);
        ASSERT_LE(local + 30, dataEnd);
        ASSERT_EQ(u32(local), 0x04034b50u);
        EXPECT_EQ(u16(local + 6), u16(central + 8));
        EXPECT_NE(u16(local + 6) & (1 << 11), 0);
        EXPECT_EQ(u16(local + 8), 0);
        EXPECT_EQ(u16(central + 10), 0);
        EXPECT_EQ(u32(local + 18), bytes.size());
        EXPECT_EQ(u32(local + 22), bytes.size());
        EXPECT_EQ(u32(central + 20), bytes.size());
        EXPECT_EQ(u32(central + 24), bytes.size());
        ASSERT_EQ(u16(local + 26), nameSize);
        const auto payload = local + 30 + nameSize + u16(local + 28);
        ASSERT_LE(payload + bytes.size(), dataEnd);
        EXPECT_EQ(zip.mid(local + 30, nameSize).toStdString(), name);
        EXPECT_EQ(zip.mid(payload, bytes.size()), bytes);
        quint32 crc = 0xffffffffu;
        for (unsigned char ch : bytes) {
            crc ^= ch;
            for (int bit = 0; bit < 8; ++bit)
                crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0u);
        }
        EXPECT_EQ(u32(local + 14), ~crc);
        EXPECT_EQ(u32(central + 16), ~crc);
        central += 46 + nameSize + u16(central + 30) + u16(central + 32);
    }
    EXPECT_EQ(central, end);
}

TEST(BusinessScenarios, CreoFolderScannerResolvesHighestVersionsRootAssemblyAndVersionedStep) {
    const auto parsed = parseCreoFilename("02_YG2601_DOCK_ASSY.ASM.12");
    EXPECT_EQ(parsed.kind, CreoFileKind::Assembly);
    EXPECT_EQ(parsed.displayStem, "02_YG2601_DOCK_ASSY");
    EXPECT_EQ(parsed.canonicalStem, "02_yg2601_dock_assy");
    EXPECT_EQ(parsed.logicalName, "02_yg2601_dock_assy.asm");
    EXPECT_EQ(parsed.version, 12);
    EXPECT_TRUE(parsed.hasVersionSuffix);
    EXPECT_EQ(parseCreoFilename("case.prt.0").kind, CreoFileKind::Other);
    EXPECT_EQ(parseCreoFilename("case.prt.1000000").kind, CreoFileKind::Other);
    EXPECT_EQ(parseCreoFilename("case.drw.999999").kind, CreoFileKind::Drawing);
    EXPECT_EQ(effectiveCadExtensionLower("bracket.STP.4"), "step");
    EXPECT_EQ(effectiveCadExtensionLower("sheet.igs.2"), "iges");
    EXPECT_EQ(effectiveCadExtensionLower("mesh.StL.3"), "stl");
    EXPECT_EQ(effectiveCadExtensionLower("mesh.OBJ.2"), "obj");
    EXPECT_EQ(effectiveCadExtensionLower("block.BREP.1"), "brep");

    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QDir project(dir.path());
    QByteArray sub("#UGC:2 ASSEMBLY\npcb.prt\n");
    for (char ch : std::string(" CONNECTOR.PRT ")) {
        sub.append(ch);
        sub.append('\0');
    }
    const CreoFiles latest{
        {"02_yg2601_dock_assy.asm.12", "#UGC:2 ASSEMBLY\nSUB_PCB_MODULE.asm YG2601_DOCK_MAIN_HOUSING.prt pcb_extra xconnector\n"},
        {"sub_pcb_module.asm.3", sub},
        {"yg2601_dock_main_housing.prt.27", "#UGC:2 PART\n"},
        {"board/pcb.prt.4", "#UGC:2 PART\n"},
        {"board/connector.prt.9", "no header"}
    };
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, latest));
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {
        {"02_yg2601_dock_assy.asm.1", "old"}, {"02_yg2601_dock_assy.asm.5", "old"},
        {"sub_pcb_module.asm.1", "old"}, {"yg2601_dock_main_housing.prt.1", "old"},
        {"trail.txt.1", "noise"}, {"model.log.2", "noise"}, {"part.crc", "noise"},
        {"out/old.asm.2", "ignored"}, {".git/ignored.prt", "ignored"},
        {"neutral/bracket.stp.1", "obsolete"}
    }));
    const auto bracket = ModelingOps::makeBlock({}, 12, 8, 3);
    ASSERT_TRUE(bracket.ok()) << bracket.message;
    const auto step = dir.filePath("neutral/bracket.stp.4");
    ASSERT_EQ(CadExchange::exportStep(step.toStdString(), {{"Body", *bracket.value}}), ErrorCode::Ok);
    EXPECT_TRUE(isCreoNativeModelPath(dir.path().toStdString()));
    EXPECT_TRUE(isCreoNativeModelPath(dir.filePath("sub_pcb_module.asm.1").toStdString()));
    EXPECT_FALSE(isCreoNativeModelPath(step.toStdString()));
    const auto scanned = scanCreoPath(dir.path().toStdString());
    ASSERT_TRUE(scanned.ok()) << scanned.message;
    const auto& scan = *scanned.value;
    EXPECT_EQ(scan.totalCreoFilesScanned, 9);
    ASSERT_EQ(scan.latestModels.size(), 5u);
    ASSERT_EQ(scan.rankedRootLogicalNames.size(), 5u);
    EXPECT_EQ(scan.rankedRootLogicalNames[0], "02_yg2601_dock_assy.asm");
    EXPECT_EQ(scan.rankedRootLogicalNames[1], "sub_pcb_module.asm");
    ASSERT_EQ(scan.neutralStepCandidates.size(), 1u);
    EXPECT_EQ(QFileInfo(QString::fromStdString(scan.neutralStepCandidates.front())), QFileInfo(step));
    std::map<std::string, CreoModelEntry> models;
    for (const auto& entry : scan.latestModels) models.emplace(entry.logicalName, entry);
    const auto& root = models.at("02_yg2601_dock_assy.asm");
    EXPECT_EQ(root.latestVersion, 12);
    EXPECT_EQ(root.totalVersionsFound, 3);
    EXPECT_TRUE(root.hasUgcHeader);
    EXPECT_EQ(root.inDegree, 0);
    EXPECT_EQ(root.transitiveRefCount, 4);
    EXPECT_EQ(root.referencedLogicalNames.size(), 2u);
    const auto& module = models.at("sub_pcb_module.asm");
    EXPECT_EQ(module.latestVersion, 3);
    EXPECT_EQ(module.totalVersionsFound, 2);
    EXPECT_EQ(module.inDegree, 1);
    EXPECT_EQ(module.transitiveRefCount, 2);
    EXPECT_EQ(models.at("yg2601_dock_main_housing.prt").latestVersion, 27);
    EXPECT_EQ(models.at("connector.prt").inDegree, 1);
    EXPECT_FALSE(models.at("connector.prt").hasUgcHeader);
    EXPECT_EQ(models.at("pcb.prt").inDegree, 1);
    const auto pinned = scanCreoPath(dir.filePath("sub_pcb_module.asm.1").toStdString());
    ASSERT_TRUE(pinned.ok()) << pinned.message;
    ASSERT_FALSE(pinned.value->rankedRootLogicalNames.empty());
    EXPECT_EQ(pinned.value->pinnedLogicalName, "sub_pcb_module.asm");
    EXPECT_EQ(pinned.value->rankedRootLogicalNames.front(), "sub_pcb_module.asm");
    const auto zip = buildCreoPayloadZip(scan);
    ASSERT_TRUE(zip.ok()) << zip.message;
    ASSERT_NO_FATAL_FAILURE(expectCreoZip(QByteArray(reinterpret_cast<const char*>(zip.value->data()),
                                                    qsizetype(zip.value->size())), latest));

    MainWindow window(nullptr, dir.filePath("recent.json").toStdString());
    window.setInteractivePromptsSuppressed(true);
    const int before = window.documentTabCount();
    window.openDocumentPath(step);
    ASSERT_EQ(window.documentTabCount(), before + 1);
    EXPECT_EQ(window.currentWorkbench(), AppWorkbench::Modeling);
    EXPECT_EQ(window.partDoc().partName(), "bracket");
    const auto* tabs = window.findChild<QTabBar*>("UgDocTabs");
    ASSERT_NE(tabs, nullptr);
    EXPECT_EQ(tabs->tabText(window.activeDocumentTabIndex()), QStringLiteral("bracket"));
    const auto* solid = window.partDoc().primarySolidBody();
    ASSERT_NE(solid, nullptr);
    EXPECT_TRUE(solid->brep.isValidSolid());
    EXPECT_NEAR(AnalysisOps::computeMassProperties(solid->brep).volumeMm3, 12 * 8 * 3, 1e-5);
    window.closeDocumentTab(window.activeDocumentTabIndex());
    window.openDocumentPath(dir.filePath("neutral"));
    ASSERT_EQ(window.documentTabCount(), before + 1);
    EXPECT_EQ(window.partDoc().partName(), "bracket");
    EXPECT_EQ(QFileInfo(QString::fromStdString(window.partDoc().filePath())), QFileInfo(step));
}

TEST(BusinessScenarios, CreoFolderEndToEndHttpBridgeTranslationLocalCacheAndTabNaming) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QDir project(dir.filePath("project"));
    CreoFiles latest{
        {"02_yg2601_dock_assy.asm.12", "#UGC:2 ASSEMBLY\nyg2601_dock_main_housing.prt pcb.prt\n"},
        {"yg2601_dock_main_housing.prt.27", "#UGC:2 PART\nhousing"},
        {"pcb.prt.4", "#UGC:2 PART\nboard"}
    };
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, latest));
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {
        {"02_yg2601_dock_assy.asm.1", "old"}, {"yg2601_dock_main_housing.prt.1", "old"}
    }));

    const auto housing = ModelingOps::makeBlock({}, 50, 20, 3);
    const auto board = ModelingOps::makeBlock({}, 20, 10, 2);
    ASSERT_TRUE(housing.ok() && board.ok());
    const std::vector<StepExportPrototype> parts{
        {"body", "Housing", {*housing.value}}, {"pcb", "Board", {*board.value}}
    };
    const std::vector<StepExportOccurrence> placements{
        {"Housing_1", -1, false, "body"},
        {"Board_1", -1, false, "pcb", RigidTransform::translation({5, 5, 4})}
    };
    QFile exported(dir.filePath("reply.step"));
    std::string error;
    ASSERT_EQ(CadExchange::exportStepHierarchy(exported.fileName().toStdString(), "ExportRoot",
                                               parts, placements, StepSchemaVersion::AP242, &error),
              ErrorCode::Ok) << error;
    ASSERT_TRUE(exported.open(QIODevice::ReadOnly));
    const QByteArray step = exported.readAll();
    ASSERT_TRUE(step.contains("ISO-10303-21"));
    exported.close();

    int postCount = 0;
    bool stallResponse = false;
    std::atomic<bool> cancel{false};
    QTcpServer server;
    ASSERT_TRUE(server.listen(QHostAddress::LocalHost, 0)) << server.errorString().toStdString();
    QObject::connect(&server, &QTcpServer::newConnection, &server, [&] {
        while (auto* socket = server.nextPendingConnection()) {
            QObject::connect(socket, &QTcpSocket::disconnected, socket, &QObject::deleteLater);
            QObject::connect(socket, &QTcpSocket::readyRead, socket, [&, socket, request = QByteArray{}]() mutable {
                request += socket->readAll();
                const auto split = request.indexOf("\r\n\r\n");
                if (split < 0) return;
                const auto lines = request.left(split).split('\n');
                std::map<QByteArray, QByteArray> headers;
                for (const auto& line : lines) {
                    const auto colon = line.indexOf(':');
                    if (colon > 0) headers[line.left(colon).toLower()] = line.mid(colon + 1).trimmed();
                }
                const auto length = headers["content-length"].toLongLong();
                if (request.size() - split - 4 < length) return;
                QByteArray payload;
                QByteArray mime;
                if (lines.first().startsWith("GET /api/v1/health ")) {
                    mime = "application/json";
                    payload = R"({"ok":true,"creoDetected":true,"creoExecutable":"C:\\Program Files\\PTC\\Creo 10.0\\Parametric\\bin\\parametric.exe","backend":"vb_api_headless"})";
                } else {
                    EXPECT_TRUE(lines.first().startsWith("POST /api/v1/convert-creo ")) << lines.first().toStdString();
                    ++postCount;
                    EXPECT_EQ(headers["content-type"], "application/zip");
                    EXPECT_EQ(headers["x-root-model"], "02_yg2601_dock_assy.asm.12");
                    EXPECT_EQ(headers["x-logical-name"], "02_yg2601_dock_assy.asm");
                    EXPECT_EQ(headers["x-ruigou-token"], "test-token");
                    expectCreoZip(request.mid(split + 4), latest);
                    if (stallResponse) {
                        // Cancel after the server has received the full request.
                        // The client must abort without waiting for a response.
                        cancel = true;
                        return;
                    }
                    mime = "model/step";
                    payload = step;
                }
                socket->write("HTTP/1.1 200 OK\r\nConnection: close\r\nContent-Type: " + mime +
                              "\r\nContent-Length: " + QByteArray::number(qint64(payload.size())) + "\r\n\r\n");
                socket->write(payload);
                socket->disconnectFromHost();
            });
        }
    });

    ScopedCreoSettings restore;
    CreoBridgeConfig cfg;
    cfg.mode = CreoTranslateMode::RemoteBridgeOnly;
    cfg.endpointUrl = "http://127.0.0.1:" + std::to_string(server.serverPort()) + "/";
    cfg.authToken = "test-token";
    cfg.timeoutSec = 5;
    cfg.cacheDirectory = dir.filePath("cache").toStdString();
    saveCreoBridgeConfigToSettings(cfg);
    const auto loaded = loadCreoBridgeConfigFromSettings();
    ASSERT_EQ(loaded.mode, CreoTranslateMode::RemoteBridgeOnly);
    ASSERT_EQ(loaded.cacheDirectory, cfg.cacheDirectory);
    ASSERT_EQ(loaded.timeoutSec, cfg.timeoutSec);
    ASSERT_TRUE(loaded.useLocalCache);
    const auto health = checkCreoBridgeHealth(loaded);
    ASSERT_TRUE(health.ok) << health.message;
    EXPECT_TRUE(health.creoDetected);
    EXPECT_EQ(health.backend, "vb_api_headless");
    EXPECT_EQ(health.creoExecutable, R"(C:\Program Files\PTC\Creo 10.0\Parametric\bin\parametric.exe)");

    const auto registry = dir.filePath("recent.json").toStdString();
    MainWindow window(nullptr, registry);
    window.setInteractivePromptsSuppressed(true);
    const auto* tabs = window.findChild<QTabBar*>("UgDocTabs");
    ASSERT_NE(tabs, nullptr);
    const int before = window.documentTabCount();
    auto openAndCheck = [&](int expectedPosts, bool async = false) {
        if (async) window.openDocumentPathAsync(project.path());
        else window.openDocumentPath(project.path());
        ASSERT_TRUE(window.waitForPendingImport(10000));
        ASSERT_EQ(postCount, expectedPosts);
        ASSERT_EQ(window.documentTabCount(), before + 1);
        ASSERT_EQ(window.currentWorkbench(), AppWorkbench::Assemblies);
        EXPECT_EQ(window.assyDoc().name(), "02_yg2601_dock_assy");
        // The tab tooltip retains its full title when the visible text is elided.
        auto title = tabs->tabToolTip(window.activeDocumentTabIndex());
        if (title.startsWith(QStringLiteral("● "))) title.remove(0, 2);
        EXPECT_EQ(title, QStringLiteral("02_yg2601_dock_assy"));
        const auto& components = window.assyDoc().components();
        ASSERT_EQ(components.size(), 2u);
        std::vector<double> volumes;
        for (const auto& component : components) {
            ASSERT_NE(component.part, nullptr);
            const auto* solid = component.part->primarySolidBody();
            ASSERT_NE(solid, nullptr);
            EXPECT_TRUE(solid->brep.isValidSolid());
            volumes.push_back(AnalysisOps::computeMassProperties(solid->brep).volumeMm3);
        }
        std::sort(volumes.begin(), volumes.end());
        EXPECT_NEAR(volumes[0], 20 * 10 * 2, 1e-5);
        EXPECT_NEAR(volumes[1], 50 * 20 * 3, 1e-5);
        const auto [count, bytes] = inspectCreoStepCache(cfg.cacheDirectory);
        EXPECT_EQ(count, expectedPosts);
        EXPECT_EQ(bytes, std::uint64_t(step.size()) * expectedPosts);
        window.closeDocumentTab(window.activeDocumentTabIndex());
        ASSERT_EQ(window.documentTabCount(), before);
    };
    ASSERT_NO_FATAL_FAILURE(openAndCheck(1));
    ASSERT_NO_FATAL_FAILURE(openAndCheck(1));
    latest.erase("yg2601_dock_main_housing.prt.27");
    const CreoFiles revision{{"yg2601_dock_main_housing.prt.28", "#UGC:2 PART\nnew housing"}};
    latest.insert(revision.begin(), revision.end());
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, revision));
    ASSERT_NO_FATAL_FAILURE(openAndCheck(2, true));
    const auto recent = WorkspaceArchive::loadRecentFiles(registry);
    ASSERT_EQ(recent.size(), 1u);
    EXPECT_EQ(recent.front().kindLabel, "CREO");
    EXPECT_EQ(QFileInfo(QString::fromStdString(recent.front().filePath)), QFileInfo(project.path()));
    EXPECT_EQ(clearCreoStepCache(cfg.cacheDirectory), 2);
    EXPECT_EQ(inspectCreoStepCache(cfg.cacheDirectory).first, 0);

    const auto rescan = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(rescan.ok()) << rescan.message;
    stallResponse = true;
    const auto cancelled = translateCreoToCachedStep(*rescan.value, "02_yg2601_dock_assy.asm", cfg, &cancel);
    EXPECT_TRUE(cancel.load());
    EXPECT_FALSE(cancelled.ok());
    EXPECT_NE(cancelled.message.find("取消"), std::string::npos);
    EXPECT_EQ(inspectCreoStepCache(cfg.cacheDirectory).first, 0);
}

// The binary section below is the verified NeuAsmSld members table. Keep
// the embedded NULs in the BasBasData for native parsing.
QByteArray creoHeader(const QByteArray& version, const QByteArray& name) {
    return "#UGC:2 " + version + "\n#-END_OF_UGC_HEADER\n#UGC_TOC\ntoc entry line\n"
           "#END_OF_TOC_HEADER\n#\n#BasBasData\n\xe0\nmodel_name" + '\0' + name + '\0';
}

QByteArray creoAssemblyFixture() {
    return creoHeader("ASSEMBLY 2562 2120", "TOP_ASSY") + "#\n#NeuAsmSld\n" + QByteArray::fromHex(
        "e000536c645f4e657574417373656d00e3e0006d656d6265727300f1f803f744"
        "fbe3e0016964002ae001747970650001e00a6e616d650053554241534d00e00a"
        "66616d696c795f6e616d650053554241534d00e0007468615f72656600e1e002"
        "653100f8030f18e4e002653200f803180f18e002653300f80318e40fe0026f72"
        "6967696e00f80318e5f1f744e38a0f02425241434b455400425241434b455400"
        "e10f18e418e40f1810182d754000000000002f798018e38a1002425241434b45"
        "5400425241434b455400e1180f181018e418e40f4876308f0000000000002f83"
        "58f404");
}

struct NativeCreoRow {
    const char* name;
    int type = 2;
    const char* familyName = "";
};

// A classless table with 3-byte IDs, explicit cm overriding a document unit of
// inches, and both UTF-8 string prefixes. The first frame's columns are
// (0.6,0.8,0), (-0.8,0.6,0), (0,0,1) followed by (12.5,-3.25,2.5) in cm.
QByteArray nativeCreoTable(std::initializer_list<NativeCreoRow> rows) {
    auto bytes = creoHeader("ASSEMBLY", "TEST") + "_principal_sys_units_id" + '\0' + char(54)
        + "\n#NeuAsmSld\r\nPTC_UNITS_LENGTH" + QByteArray::fromHex("00e233f744e8") + "cm" + '\0'
        + QByteArray::fromHex("e000") + "members" + '\0' + '\xf8' + char(rows.size());
    int index = 0;
    for (const auto& row : rows) {
        bytes += '\xe3';
        if (!index) bytes += QByteArray::fromHex("e001") + "id" + '\0';
        bytes += QByteArray::fromHex(index ? "dfa1" : "c040") + char(index);
        if (!index) bytes += QByteArray::fromHex("e001") + "type" + '\0';
        bytes += char(row.type);
        if (!index) bytes += QByteArray::fromHex("e00a") + "name" + '\0';
        bytes += index ? '\xf1' : '\xe8';
        bytes += QByteArray(row.name) + '\0';
        if (!index) bytes += QByteArray::fromHex("e00a") + "family_name" + '\0';
        bytes += QByteArray(row.familyName) + '\0';
        if (!index) {
            bytes += QByteArray::fromHex(
                "e002653100f803 6e333333333333 7499999999999a 18"
                "e002653200f803 bc99999999999a 6e333333333333 18"
                "e002653300f803 18e40f"
                "e0026f726967696e00f803 2f2900 480a00 2f0400");
        } else {
            bytes += QByteArray::fromHex("0f18e5 0f18e5 0f18e5");
        }
        ++index;
    }
    // Neither explicit filenames nor bare stems outside the table are links.
    return bytes + "\n#Other_2\r\n99.prt robot.asm MAIN_PCB\n";
}

// Use this test executable as a portable subprocess fixture. The parent supplies
// CADIR dumps and actual AP242 geometry. Absence of a fixture simulates a failed
// conversion so the engine has to use its dump or skip a datum-only component.
int cadmpegFixtureProcess(const QStringList& args, const QDir& fixtures) {
    if (args.value(1) == "--version") {
        std::puts("cadmpeg fixture");
        return 0;
    }
    const auto input = args.indexOf("--from");
    const auto output = args.indexOf("-o");
    if (input < 0 || output < 0 || !args.contains("--force")) return 2;
    const auto name = QFileInfo(args.value(input + 2)).fileName();
    if (args.value(input + 1) != (name.contains(".pvz") ? "pvz" : "creo")) return 3;
    const bool dump = args.value(1) == "dump";
    if (!dump && (args.value(1) != "convert" || args.indexOf("--to") < 0 ||
                  args.value(args.indexOf("--to") + 1) != "step:ap242-e3")) return 4;
    QFile log(fixtures.filePath("calls.txt"));
    if (!log.open(QIODevice::Append)) return 5;
    log.write((args[1] + ' ' + name + '\n').toUtf8());
    log.close();
    if (name == "waiting.pvz.1") QThread::sleep(15);
    const auto response = fixtures.filePath(name + (dump ? ".cadir.json" : ".step"));
    return QFile::copy(response, args.value(output + 1)) ? 0 : 6;
}

QByteArray creoFixtureCalls(const QTemporaryDir& dir) {
    QFile log(dir.filePath("calls.txt"));
    return log.open(QIODevice::ReadOnly) ? log.readAll() : QByteArray{};
}

CreoBridgeConfig localCreoFixtureConfig(const QTemporaryDir& dir) {
    EXPECT_TRUE(qputenv("RGCAD_TEST_CADMPEG_ROOT", dir.path().toUtf8().toBase64()));
    CreoBridgeConfig cfg;
    cfg.mode = CreoTranslateMode::LocalOnly;
    cfg.endpointUrl.clear();
    cfg.localCadmpegPath = QCoreApplication::applicationFilePath().toStdString();
    cfg.cacheDirectory = dir.filePath("cache").toStdString();
    return cfg;
}

TEST(BusinessScenarios, CliCreoBomSharesDirectAssemblyCache) {
#ifdef Q_OS_WIN
    GTEST_SKIP() << "A child process's native registry settings cannot be isolated with HOME.";
#endif
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QDir project(dir.filePath("Creo project"));
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {
        {"robot.asm.1", nativeCreoTable({{"BRACKET"}, {"BRACKET"}, {"MISSING"}})},
        {"bracket.prt.1", "#UGC:2 PART\n"}
    }));
    const auto block = ModelingOps::makeBlock({}, 12, 8, 3);
    ASSERT_TRUE(block.ok());
    ASSERT_EQ(CadExchange::exportStep(dir.filePath("bracket.prt.1.step").toStdString(),
                                      {{"Bracket", *block.value}}), ErrorCode::Ok);
    auto cfg = localCreoFixtureConfig(dir);
    auto env = QProcessEnvironment::systemEnvironment();
    for (const auto* key : {"HOME", "CFFIXED_USER_HOME", "XDG_CONFIG_HOME"}) env.insert(key, dir.path());
    env.insert("XDG_CACHE_HOME", dir.filePath("Library/Caches"));
    env.insert("RUIGOU_CREO_MODE", "local_only");
    env.insert("RUIGOU_CADMPEG_EXE", QCoreApplication::applicationFilePath());
    QProcess cli;
    cli.setProcessEnvironment(env);
    cli.setWorkingDirectory(dir.path());
    cli.start(QDir(QCoreApplication::applicationDirPath()).filePath("rgcad-cli"), {"--bom", project.path()});
    ASSERT_TRUE(cli.waitForFinished(30000)) << cli.errorString().toStdString();
    const auto output = cli.readAllStandardOutput().toStdString();
    ASSERT_EQ(cli.exitStatus(), QProcess::NormalExit);
    ASSERT_EQ(cli.exitCode(), 0) << output << cli.readAllStandardError().toStdString();
    const auto report = json::parse(output);
    EXPECT_EQ(report.at("detectedUnit"), "mm");
    EXPECT_EQ(report.at("importStatus"), "partial_with_warnings");
    EXPECT_FALSE(report.at("warnings").empty());
    ASSERT_EQ(report.at("rows").size(), 1u);
    EXPECT_EQ(report.at("rows").front().at("quantity"), 2);

    const QDir cache(dir.filePath("Library/Caches/RuGong/RuGongCAD/creo_step_cache"));
    ASSERT_EQ(cache.entryList({"*.manifest.json"}, QDir::Files).size(), 1);
    EXPECT_TRUE(cache.entryList({"*.step"}, QDir::Files).isEmpty());
    cfg.cacheDirectory = cache.path().toStdString();
    const auto scan = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    const auto direct = importCreoDirectly(*scan.value, "robot.asm", cfg);
    ASSERT_TRUE(direct.ok()) << direct.message;
    EXPECT_TRUE(direct.value->fromCache);
    EXPECT_EQ(creoFixtureCalls(dir), "convert bracket.prt.1\n");
}

TEST(BusinessScenarios, CreoWidePanelKeepsConnectedFacesAndStripsIsolatedCarrier) {
    BRepPrimAPI_MakeBox box(700, 300, 5);
    BRep_Builder builder;
    TopoDS_Shell tray;
    builder.MakeShell(tray);
    for (const auto& face : {box.BottomFace(), box.BackFace(), box.FrontFace(), box.LeftFace(), box.RightFace()})
        builder.Add(tray, face);
    TopoDS_Compound panel;
    builder.MakeCompound(panel);
    builder.Add(panel, tray);
    // Small details keep P90 low. Both the base and the disconnected 600 mm
    // sheet exceed the span limit, but neither protrudes beyond the tray.
    const gp_Pln plane(gp_Pnt(0, 0, 2), gp_Dir(0, 0, 1));
    for (int x = 60; x <= 620; x += 80)
        for (int y = 20; y <= 265; y += 35)
            builder.Add(panel, BRepBuilderAPI_MakeFace(plane, x, x + 12, y, y + 12).Face());
    const auto carrier = BRepBuilderAPI_MakeFace(plane, 50, 650, 148, 152).Face();
    builder.Add(panel, carrier);
    // A large imported edge tolerance must not turn a small detail into a spike.
    BrepBody detail(BRepBuilderAPI_MakeFace(plane, 20, 32, 20, 32).Face());
    builder.UpdateEdge(detail.edgeAt(1), 427.0);
    // The flange is remote in local coordinates, but lies inside the tray
    // after the quarter turn and translation in the STEP occurrence.
    const gp_Pln remote(gp_Pnt(0, 0, 1000), gp_Dir(0, 0, 1));
    BrepBody flange(BRepBuilderAPI_MakeFace(remote, 100, 500, 0, 5).Face());
    const RigidTransform pose{{1, 0, 0, 0, 0, -1, 0, 1, 0}, {0, 1150, 0}};
    std::vector<ImportedStepItem> items{{"Tray", BrepBody(panel)}, {"Detail", detail},
                                        {"Flange", flange, {}, false, pose}};
    std::vector<std::string> warnings;
    creo_detail::sanitizeDecodedCreoItems(items, "tray.prt", warnings);
    ASSERT_EQ(items.size(), 3u);
    const auto& kept = items.front().body;
    EXPECT_EQ(kept.faceCount(), 5 + 64);
    bool hasPlate = false;
    for (int i = 1; i <= kept.faceCount(); ++i) {
        hasPlate |= kept.faceAt(i).IsSame(box.BottomFace());
        EXPECT_FALSE(kept.faceAt(i).IsSame(carrier));
    }
    EXPECT_TRUE(hasPlate);
    ASSERT_EQ(warnings.size(), 1u);
    EXPECT_EQ(warnings.front(), "tray.prt 已自动剔除 1 个越界未裁剪构造面。");
}

TEST(BusinessScenarios, CreoRunawayUntrimmedSurfaceFacesStrippedAndViewportFitsCoreAssembly) {
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QDir project(dir.filePath("project"));
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {
        {"robot.asm.1", nativeCreoTable({{"CONNECTOR"}})}, {"connector.prt.1", "#UGC:2 PART\n"}
    }));
    const auto cfg = localCreoFixtureConfig(dir);
    saveCreoBridgeConfigToSettings(cfg);
    const auto block = ModelingOps::makeBlock({}, 25, 12, 4);
    ASSERT_TRUE(block.ok());

    // The marked face comes after the bad faces in the same open shell. Dropping
    // the whole shell or copying unchanged face indices would lose the marking.
    auto patch = [](double x, double y, double width) {
        const gp_Pln plane(gp_Pnt(x, y, 4), gp_Dir(0, 0, 1));
        return BRepBuilderAPI_MakeFace(plane, 0, width, 0, 1).Face();
    };
    BRep_Builder builder;
    TopoDS_Shell sheet;
    builder.MakeShell(sheet);
    builder.Add(sheet, patch(0, 0, 1e8));      // Absolute span limit
    builder.Add(sheet, patch(0, 2, 16000));    // Large relative to the connector
    builder.Add(sheet, patch(90000, 4, 2));    // Small but detached far from the core
    builder.Add(sheet, patch(1, 6, 5));
    builder.Add(sheet, patch(3, 8, 7));
    const auto marking = ColorRgba::fromRgb8(210, 95, 35);
    ImportedStepItem contacts{"Contacts", BrepBody(sheet), ColorRgba::fromRgb8(130, 120, 98), true};
    contacts.faceColors.emplace(5, marking);
    const auto markedCenter = contacts.body.inspectFace(5).centroid;
    const auto path = dir.filePath("connector.prt.1.step").toStdString();
    ASSERT_EQ(CadExchange::exportStep(path, {{"Block", *block.value}, contacts,
                                            {"Stray", BrepBody(patch(2e6, 10, 2))}}), ErrorCode::Ok);

    MainWindow window(nullptr, dir.filePath("recent.json").toStdString());
    window.setInteractivePromptsSuppressed(true);
    window.switchWorkbench(AppWorkbench::Gateway);
    auto* stack = window.centralWidget()->findChild<QStackedWidget*>(QString(), Qt::FindDirectChildrenOnly);
    ASSERT_NE(stack, nullptr);
    ASSERT_EQ(stack->currentIndex(), 0);
    window.openDocumentPathAsync(project.path());
    ASSERT_TRUE(window.waitForPendingImport(30000));
    QApplication::processEvents(); // Run the deferred viewport update after the page switch.
    ASSERT_EQ(window.currentWorkbench(), AppWorkbench::Assemblies);
    ASSERT_EQ(stack->currentIndex(), 1);
    auto* view = window.viewport3D();
    EXPECT_TRUE(view->updatesEnabled());
    EXPECT_TRUE(view->isVisibleTo(&window));
    const auto& doc = window.assyDoc();
    ASSERT_EQ(doc.components().size(), 1u);
    const auto bounds = doc.computeWorldBoundingBox();
    ASSERT_TRUE(bounds.valid());
    EXPECT_LT(bounds.diagonal(), 200.0);
    EXPECT_LT((view->cameraTarget() - bounds.center()).length(), 1e-4);
    EXPECT_LT(view->cameraDistance(), 200.0);

    auto checkPart = [&](const PartDocument& part) {
        const auto* solid = part.primarySolidBody();
        ASSERT_NE(solid, nullptr);
        EXPECT_LT((solid->brep.boundingBox().size() - Vec3{25, 12, 4}).length(), 1e-4);
        int faces = 0;
        bool foundMark = false;
        for (const auto& body : part.activeBodies()) {
            EXPECT_FALSE(body.mesh.empty());
            EXPECT_LT(body.brep.boundingBox().diagonal(), 30.0);
            faces += body.brep.faceCount();
            if (!body.brep.isSheetBody()) continue;
            const int index = findFace(body.brep, [&](const auto& face) {
                return (face.centroid - markedCenter).length() < 1e-5;
            });
            if (!index) continue;
            const auto props = part.layers().objectProps(body.bodyTag);
            ASSERT_TRUE(props.faceColors.contains(index));
            expectRgb(props.faceColors.at(index), marking, 0.01);
            foundMark = true;
        }
        EXPECT_EQ(faces, 8);
        EXPECT_TRUE(foundMark);
    };
    const auto connector = doc.components().front().part;
    ASSERT_NE(connector, nullptr);
    ASSERT_NO_FATAL_FAILURE(checkPart(*connector));
    const auto scan = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    const auto warm = importCreoDirectly(*scan.value, "robot.asm", cfg);
    ASSERT_TRUE(warm.ok()) << warm.message;
    EXPECT_TRUE(warm.value->fromCache);
    EXPECT_EQ(creoFixtureCalls(dir), "convert connector.prt.1\n");
    const auto& warnings = warm.value->warnings;
    EXPECT_EQ(std::count(warnings.begin(), warnings.end(), "connector.prt 已自动剔除 4 个越界未裁剪构造面。"), 1);
    ASSERT_EQ(warm.value->hierarchy.uniqueParts.size(), 1u);
    ASSERT_NO_FATAL_FAILURE(checkPart(*warm.value->hierarchy.uniqueParts.front()));

    // An old manifest must never restore unfiltered geometry, even if copied
    // under the current key. The independently versioned part remains usable.
    const QDir cache(QString::fromStdString(cfg.cacheDirectory));
    const auto manifests = cache.entryList({"*.manifest.json"}, QDir::Files);
    ASSERT_EQ(manifests.size(), 1);
    QFile manifest(cache.filePath(manifests.front()));
    ASSERT_TRUE(manifest.open(QIODevice::ReadOnly));
    auto data = json::parse(manifest.readAll().toStdString());
    manifest.close();
    ASSERT_EQ(data.at("version"), 8);
    data["version"] = 7;
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(cache, {{manifests.front().toStdString(), QByteArray::fromStdString(data.dump())}}));

    // Seed the v3 part cache with an unfiltered 24-face sheet. Check it both
    // while rebuilding the old manifest and on a subsequent v8 manifest hit.
    const auto brep = data.at("parts").at("connector.prt").at("brep").get<std::string>();
    creo_detail::LocalPart legacy;
    legacy.cacheBase = cache.filePath(QString::fromStdString(brep)).chopped(5);
    legacy.warnings = warnings;
    const gp_Ax3 axis(gp_Pnt(0, 0, 0), gp_Dir(0, -1, 0), gp_Dir(1, 0, 0));
    // The half-cylinder spans (2r, 550, r), with its entire length outside the panel.
    const gp_Cylinder carrier(axis, std::sqrt((900.0 * 900.0 - 550.0 * 550.0) / 5.0));
    for (const bool warmManifest : {false, true}) {
        SCOPED_TRACE(warmManifest);
        TopoDS_Shell panel;
        builder.MakeShell(panel);
        builder.Add(panel, BRepBuilderAPI_MakeFace(carrier, 0, std::numbers::pi, 0, 550).Face());
        for (int i = 0; i < 23; ++i) {
            // Tilt each 30 mm patch to span 20 mm in Y and 5 mm in Z. Widen
            // three on the second pass so only the Y protrusion can reject the carrier.
            const double width = warmManifest && i < 3 ? 120.0 : 30.0;
            const gp_Ax3 frame(gp_Pnt(30 * i - 330, 0, 14 * i), gp_Dir(0, -5, 20), gp_Dir(1, 0, 0));
            builder.Add(panel, BRepBuilderAPI_MakeFace(gp_Pln(frame), 0, width, 0, std::hypot(20, 5)).Face());
        }
        legacy.items = {{"Panel", BrepBody(panel)}};
        ASSERT_EQ(legacy.items.front().body.faceCount(), 24);
        ASSERT_TRUE(creo_detail::writePartCache(legacy));
        const auto opened = importCreoDirectly(*scan.value, "robot.asm", cfg);
        ASSERT_TRUE(opened.ok()) << opened.message;
        EXPECT_EQ(opened.value->fromCache, warmManifest);
        EXPECT_EQ(opened.value->warnings, warnings);
        ASSERT_EQ(opened.value->hierarchy.uniqueParts.size(), 1u);
        const auto& bodies = opened.value->hierarchy.uniqueParts.front()->activeBodies();
        ASSERT_EQ(bodies.size(), 1u);
        EXPECT_EQ(bodies.front().brep.faceCount(), 23);
        EXPECT_NEAR(bodies.front().brep.boundingBox().minPt.y, 0, 1e-4);
        EXPECT_FALSE(bodies.front().mesh.empty());
    }
    EXPECT_EQ(creoFixtureCalls(dir), "convert connector.prt.1\n");

    // A distant but valid occurrence must stay measurable without affecting framing.
    AssemblyDocument scene("Line");
    const auto part = boxPart("Part", {-5, -2, -1}, {10, 4, 2});
    for (int i = 0; i < 10; ++i)
        scene.addComponent(part, "P" + std::to_string(i), RigidTransform::translation({20.0 * i, 0, 0}));
    Viewport3D viewport;
    viewport.setAssemblyDocument(&scene);
    viewport.fitViewToScene();
    const auto distance = viewport.cameraDistance();
    EXPECT_NEAR(viewport.cameraTarget().x, 90, 1e-5);
    auto stray = std::make_shared<PartDocument>("Rogue");
    FeatureRecord imported;
    imported.kind = FeatureKind::ImportedBody;
    imported.importedSourceBody = *block.value;
    ASSERT_NE(commit(*stray, std::move(imported)), kNullTag);
    const auto rogue = scene.addComponent(stray, "Rogue", RigidTransform::translation({5e7, 0, 0}));
    EXPECT_GT(scene.computeWorldBoundingBox().diagonal(), 4.9e7);
    ASSERT_TRUE(scene.recenterReferenceCsysToGeometry());
    EXPECT_NEAR(scene.referenceCsys().origin.x, 90, 1e-5);
    viewport.fitViewToScene();
    EXPECT_NEAR(viewport.cameraTarget().x, 90, 1e-5);
    EXPECT_NEAR(viewport.cameraDistance(), distance, 1e-5);

    ASSERT_TRUE(scene.removeComponent(rogue));
    for (const auto& c : scene.components())
        ASSERT_TRUE(scene.setComponentExplosionOffset(c.instanceTag, {999 * c.transform.trans.x, 0, 0}));
    scene.setExplodedViewActive(true);
    viewport.fitViewToScene();
    EXPECT_NEAR(viewport.cameraTarget().x, 90000, 1e-4);
    EXPECT_GT(viewport.cameraDistance(), 1e5);
    EXPECT_NEAR(scene.computeWorldBoundingBox().center().x, 90, 1e-5);
}

QByteArray boxStripDump() {
    // Each 4-point strip encodes a face. A lone distant PMI arrow would spoil
    // the bounds if it were included in the cm-to-mm conversion.
    json strips = json::array();
    for (const auto& face : {"0213", "4567", "0145", "2637", "0426", "1357"}) {
        json strip = json::array();
        for (int i = 0; i < 4; ++i) {
            const int id = face[i] - '0';
            strip.push_back({{"x", id & 1}, {"y", id & 2}, {"z", (id & 4) ? 3 : 0}});
        }
        strips.push_back(std::move(strip));
    }
    auto doc = json::parse(R"({
        "units":{"length":"cm"},
        "model":{"appearances":[{"color":{"r":0.2,"g":0.5,"b":0.7}}],
                 "tessellations":[
                     {"mesh":{"kind":"strips","strips":[[{"x":100,"y":0,"z":0},{"x":100,"y":0.01,"z":0},{"x":100,"y":0,"z":0.01}]]}},
                     {"mesh":{"kind":"strips"}}]}})");
    doc["model"]["tessellations"][1]["mesh"]["strips"] = std::move(strips);
    return QByteArray::fromStdString(doc.dump());
}

TEST(BusinessScenarios, LocalOfflineCreoFolderDirectOpenViaCadmpegWithoutAnyServer) {
    ScopedCreoSettings restore;
    EXPECT_EQ(loadCreoBridgeConfigFromSettings().mode, CreoTranslateMode::LocalPreferred);
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QDir fixtures(dir.path());
    const QDir project(dir.filePath("Creo project"));
    const auto assembly = creoAssemblyFixture();
    ASSERT_EQ(assembly.size(), 365);
    const auto bracket = creoHeader("P test", "BRACKET");
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {
        {"02_yg2601_dock_assy.asm.1", assembly}, {"02_yg2601_dock_assy.asm.3", assembly},
        {"bracket.prt.1", bracket}, {"bracket.prt.5", bracket},
        {"dock_skel.prt.2", creoHeader("P test", "DOCK_SKEL")},
        {"subasm.asm.1", creoHeader("ASSEMBLY 2562 2120", "SUBASM")}
    }));

    // Root units must take precedence over document units. Use an asymmetric
    // placement about the YZ plane to verify the geometry itself was reflected.
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(fixtures, {
        {"subasm.asm.1.cadir.json", R"({
            "units":{"length":"inch"},
            "model":{"product_definitions":[
                {"id":"b","kind":"part","storage":{"object":"BRACKET.PRT"}},
                {"id":"sk","kind":"part","source_name":"DOCK_SKEL"},
                {"id":"missing","kind":"part","source_name":"LOST_FASTENER"},
                {"id":"creo:model:product_definition#root","kind":"assembly","units":{"length":"cm"},
                 "occurrences":["skel","omitted","mirror","absent"]}],
            "occurrences":[
                {"id":"skel","prototype":"sk","name":"DATUM","transform":[[1,0,0,0],[0,1,0,0],[0,0,1,0]]},
                {"id":"omitted","prototype":"b","suppressed":true,"transform":[[1,0,0,7],[0,1,0,0],[0,0,1,0]]},
                {"id":"mirror","prototype":"b","name":"LEFT","transform":[[-1.0000001,0,0,1],[0,1,0,2],[0,0,1,3]]},
                {"id":"absent","prototype":"missing","name":"MISSING","transform":[[1,0,0,0],[0,1,0,0],[0,0,1,0]]}
            ]}})"},
        {"dock_skel.prt.2.cadir.json", R"({"model":{"tessellations":[],"appearances":[]}})"},
        {"box.prt.7.cadir.json", boxStripDump()}
    }));
    const auto solid = ModelingOps::makeBlock({2, 0, 0}, 12, 8, 3);
    ASSERT_TRUE(solid.ok());
    const auto step = dir.filePath("bracket.prt.5.step");
    const auto finish = ColorRgba::fromRgb8(162, 119, 76);
    const auto marking = ColorRgba::fromRgb8(204, 80, 24);
    ImportedStepItem bracketItem{"Bracket", *solid.value, finish, true};
    bracketItem.faceColors.emplace(1, marking);
    ASSERT_EQ(CadExchange::exportStep(step.toStdString(), {bracketItem}), ErrorCode::Ok);
    ASSERT_TRUE(QFile::copy(step, dir.filePath("bracket.prt.6.step")));
    ASSERT_TRUE(QFile::copy(step, dir.filePath("package.pvz.2.step")));

    const auto cfg = localCreoFixtureConfig(dir);
    saveCreoBridgeConfigToSettings(cfg);
    const auto loaded = loadCreoBridgeConfigFromSettings();
    ASSERT_EQ(loaded.mode, CreoTranslateMode::LocalOnly);
    EXPECT_EQ(loaded.localCadmpegPath, cfg.localCadmpegPath);
    EXPECT_TRUE(loaded.endpointUrl.empty());
    ASSERT_TRUE(qputenv("RUIGOU_CREO_MODE", "remote"));
    ASSERT_TRUE(qputenv("RUIGOU_CADMPEG_EXE", "custom-cadmpeg"));
    EXPECT_EQ(loadCreoBridgeConfigFromSettings().mode, CreoTranslateMode::RemoteBridgeOnly);
    EXPECT_EQ(loadCreoBridgeConfigFromSettings().localCadmpegPath, "custom-cadmpeg");
    ASSERT_TRUE(qunsetenv("RUIGOU_CREO_MODE"));
    ASSERT_TRUE(qunsetenv("RUIGOU_CADMPEG_EXE"));

    MainWindow window(nullptr, dir.filePath("recent.json").toStdString());
    window.setInteractivePromptsSuppressed(true);
    const int before = window.documentTabCount();
    const auto calls = [&] { return creoFixtureCalls(dir); };
    const auto openAndCheck = [&](int cachedModels, bool async = false) {
        if (async) {
            window.openDocumentPathAsync(project.path());
            ASSERT_TRUE(window.waitForPendingImport(30000));
        } else {
            window.openDocumentPath(project.path());
        }
        ASSERT_EQ(window.documentTabCount(), before + 1) << calls().toStdString();
        ASSERT_EQ(window.currentWorkbench(), AppWorkbench::Assemblies);
        const auto& doc = window.assyDoc();
        EXPECT_EQ(doc.name(), "02_yg2601_dock_assy");
        const auto* tabs = window.findChild<QTabBar*>("UgDocTabs");
        ASSERT_NE(tabs, nullptr);
        EXPECT_EQ(tabs->tabToolTip(window.activeDocumentTabIndex()), QStringLiteral("02_yg2601_dock_assy"));
        ASSERT_EQ(doc.components().size(), 4u);
        const AssemblyComponent* group = nullptr;
        const AssemblyComponent* mirror = nullptr;
        std::vector<const AssemblyComponent*> direct;
        for (const auto& c : doc.components()) {
            if (c.isSubAssemblyNode) { group = &c; continue; }
            ASSERT_NE(c.part, nullptr);
            const auto* body = c.part->primarySolidBody();
            ASSERT_NE(body, nullptr);
            EXPECT_TRUE(body->brep.isValidSolid());
            EXPECT_NEAR(AnalysisOps::computeMassProperties(body->brep).volumeMm3, 12 * 8 * 3, 1e-5);
            if (c.parentComponentTag != kNullTag) mirror = &c;
            else direct.push_back(&c);
        }
        ASSERT_NE(group, nullptr);
        ASSERT_NE(mirror, nullptr);
        EXPECT_EQ(mirror->parentComponentTag, group->instanceTag);
        EXPECT_NEAR((mirror->transform.trans - Vec3{10,20,30}).length(), 0, 1e-5);
        EXPECT_NEAR(mirror->part->primarySolidBody()->brep.boundingBox().center().x, -8, 1e-5);
        ASSERT_EQ(direct.size(), 2u);
        if (direct[0]->transform.trans.x < direct[1]->transform.trans.x) std::swap(direct[0], direct[1]);
        EXPECT_EQ(direct[0]->part, direct[1]->part);
        EXPECT_NE(direct[0]->part, mirror->part);
        const auto* body = direct[0]->part->primarySolidBody();
        const auto props = direct[0]->part->layers().objectProps(body->bodyTag);
        EXPECT_TRUE(props.hasCustomColor);
        expectRgb(props.color, finish, 0.01);
        const auto center = solid.value->inspectFace(1).centroid;
        const int face = findFace(body->brep, [&](const auto& f) { return (f.centroid - center).length() < 1e-5; });
        ASSERT_TRUE(props.faceColors.contains(face));
        expectRgb(props.faceColors.at(face), marking, 0.01);
        EXPECT_NEAR((direct[0]->transform.trans - Vec3{340,408,0}).length(), 0, 1e-5);
        EXPECT_NEAR((direct[1]->transform.trans - Vec3{-355,2.5,619}).length(), 0, 1e-5);
        EXPECT_NEAR((direct[0]->transform.applyVector({1,2,3}) - Vec3{1,-3,2}).length(), 0, 1e-5);
        EXPECT_NEAR((direct[1]->transform.applyVector({1,2,3}) - Vec3{-2,1,3}).length(), 0, 1e-5);
        EXPECT_EQ(inspectCreoStepCache(cfg.cacheDirectory).first, cachedModels);
        window.closeDocumentTab(window.activeDocumentTabIndex());
    };
    ASSERT_NO_FATAL_FAILURE(openAndCheck(1));
    const auto first = calls();
    EXPECT_EQ(first.count("dump 02_yg2601_dock_assy.asm.3\n"), 0);
    EXPECT_EQ(first.count("dump subasm.asm.1\n"), 1);
    const QDir cache(QString::fromStdString(cfg.cacheDirectory));
    EXPECT_EQ(cache.entryList({"*.manifest.json"}, QDir::Files).size(), 1);
    EXPECT_TRUE(cache.entryList({"*.step"}, QDir::Files).isEmpty());
    EXPECT_EQ(first.count("convert bracket.prt.5\n"), 1);
    EXPECT_EQ(first.count("dump dock_skel.prt.2\n"), 1);
    const auto scan = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    auto preferred = cfg;
    preferred.mode = CreoTranslateMode::LocalPreferred;
    const auto cached = translateCreoToCachedStep(*scan.value, "02_yg2601_dock_assy.asm", preferred);
    ASSERT_TRUE(cached.ok()) << cached.message;
    EXPECT_TRUE(cached.value->fromCache);
    EXPECT_EQ(calls(), first);
    const auto hierarchy = CadExchange::importStepHierarchy(cached.value->stepFilePath);
    ASSERT_TRUE(hierarchy.ok()) << hierarchy.message;
    ASSERT_NE(hierarchy.value->assembly, nullptr);
    EXPECT_EQ(hierarchy.value->assembly->components().size(), 4u);
    EXPECT_FALSE(cached.value->warnings.empty()); // Missing component diagnostics survive a cache hit.
    auto remote = cfg;
    remote.mode = CreoTranslateMode::RemoteBridgeOnly;
    // Empty endpoint fails before any connection. A shared cache key would
    // incorrectly return the previously decoded local STEP here.
    EXPECT_FALSE(translateCreoToCachedStep(*scan.value, "02_yg2601_dock_assy.asm", remote).ok());
    ASSERT_NO_FATAL_FAILURE(openAndCheck(1));
    EXPECT_EQ(calls(), first);
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {{"bracket.prt.6", bracket}}));
    ASSERT_NO_FATAL_FAILURE(openAndCheck(2, true));
    EXPECT_EQ(calls().count("convert bracket.prt.6\n"), 1);
    EXPECT_EQ(calls().count("dump dock_skel.prt.2\n"), 1); // Empty prototypes are cached too.

    window.openDocumentPath(project.filePath("bracket.prt.1"));
    ASSERT_EQ(window.documentTabCount(), before + 1);
    EXPECT_EQ(window.partDoc().partName(), "bracket");
    ASSERT_NE(window.partDoc().primarySolidBody(), nullptr);
    EXPECT_TRUE(window.partDoc().primarySolidBody()->brep.isValidSolid());
    EXPECT_EQ(calls().count("convert bracket.prt.6\n"), 2);
    EXPECT_FALSE(calls().contains("convert bracket.prt.1\n"));
    window.closeDocumentTab(window.activeDocumentTabIndex());

    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {
        {"package.pvz.1", "old"}, {"package.pvz.2", "new"},
        {"box.prt.7", creoHeader("P test", "BOX")}
    }));
    EXPECT_EQ(parseCreoFilename("PACKAGE.PVZ.2").kind, CreoFileKind::CreoViewPvz);
    const auto pvz = project.filePath("package.pvz.1");
    EXPECT_TRUE(isCreoNativeModelPath(pvz.toStdString()));
    window.openDocumentPath(pvz);
    ASSERT_EQ(window.documentTabCount(), before + 1);
    EXPECT_EQ(window.partDoc().partName(), "package");
    EXPECT_TRUE(window.partDoc().filePath().empty());
    EXPECT_EQ(calls().count("convert package.pvz.2\n"), 1);

    const auto mesh = scanCreoPath(project.filePath("box.prt.7").toStdString());
    ASSERT_TRUE(mesh.ok()) << mesh.message;
    const auto translated = translateCreoToCachedStep(*mesh.value, "box.prt", cfg);
    ASSERT_TRUE(translated.ok()) << translated.message;
    EXPECT_FALSE(translated.value->warnings.empty());
    EXPECT_EQ(calls().count("dump box.prt.7\n"), 1);
    const auto bodies = CadExchange::importStep(translated.value->stepFilePath);
    ASSERT_TRUE(bodies.ok()) << bodies.message;
    BoundingBox3D bounds;
    bool colored = false;
    for (const auto& item : *bodies.value) {
        bounds.expand(item.body.boundingBox());
        if (item.hasColor) {
            expectRgb(item.color, {0.2f, 0.5f, 0.7f}, 0.01);
            colored = true;
        }
    }
    EXPECT_TRUE(colored);
    EXPECT_NEAR((bounds.size() - Vec3{10, 20, 30}).length(), 0, 1e-4);
}

TEST(BusinessScenarios, CreoNativeNeuAsmSld3ByteIdsChineseNamesSkeletonAndEcadPassiveFilter) {
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QDir project(dir.filePath("project"));
    auto cfg = localCreoFixtureConfig(dir);
    EXPECT_TRUE(loadCreoBridgeConfigFromSettings().skipEcadPassives);
    saveCreoBridgeConfigToSettings(cfg);
    for (const auto* name : {"R31_R0603_4K7", "c12_c1206_100n", "d30_d0201_x", "FB4_L0805",
                             "led0603-rd_x", "22_passive_components", "R0603_R0603_rfjz_k_"})
        EXPECT_TRUE(isCreoEcadPassiveStem(name)) << name;
    for (const auto* name : {"tp_spk_mesh", "99", "bracket", "dock_skel", "main_pcb", "前pcb", "3d_pcb1_mb",
                             "主板", "conn-smd_20455", "fpc-smd_12", "xt30", "usb-c", "09_btb", "qfn32",
                             "bga64", "tssop8"})
        EXPECT_FALSE(isCreoEcadPassiveStem(name)) << name;

    auto robot = nativeCreoTable({
        {"前盖"}, {"前盖"}, {"MAIN_PCB"}, {"CONN-SMD_20455"}, {"TP_SPK_MESH"},
        {"DOCK_SKEL"}, {"MFG_REF", 1}, {"R31_R0603_4K7", 1}, {"C12_C1206_100N", 1}, {"EMPTY", 1}
    });
    robot.insert(robot.indexOf("\n#NeuAsmSld"), QByteArray(16 * 1024 * 1024, '\0'));
    CreoFiles files{
        {"robot.asm.1", std::move(robot)},
        {"dock_skel.prt.1", "#UGC:2 PART/SKEL_MODEL\n"},
        {"mfg_ref.asm.1", "#UGC:2 mfg_assem\n"},
        {"r31_r0603_4k7.asm.1", nativeCreoTable({{"variant", 2, "R_CHIP"}})},
        {"c12_c1206_100n.asm.1", nativeCreoTable({{"C_CHIP"}})},
        {"empty.asm.1", nativeCreoTable({})},
        {"r0603_r0603_rfjz_k_.asm.1", nativeCreoTable({{"LOST_PIN"}})},
        {"99.prt.1", "#UGC:2 PART\n"}
    };
    const auto solid = ModelingOps::makeBlock({}, 6, 3, 1);
    ASSERT_TRUE(solid.ok());
    const auto step = dir.filePath("fixture.step");
    ASSERT_EQ(CadExchange::exportStep(step.toStdString(), {{"Chip", *solid.value}}), ErrorCode::Ok);
    for (const auto* name : {"前盖", "main_pcb", "conn-smd_20455", "tp_spk_mesh", "r_chip", "c_chip"}) {
        const auto file = std::string(name) + ".prt.1";
        files.emplace(file, "#UGC:2 PART\n");
        ASSERT_TRUE(QFile::copy(step, dir.filePath(QString::fromStdString(file) + ".step")));
    }
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, files));
    const auto scanned = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(scanned.ok()) << scanned.message;
    const auto& scan = *scanned.value;
    EXPECT_TRUE(scan.skipEcadPassives);
    ASSERT_EQ(scan.rankedRootLogicalNames.size(), files.size());
    EXPECT_EQ(scan.rankedRootLogicalNames.front(), "robot.asm");
    std::map<std::string, const CreoModelEntry*> models;
    for (const auto& model : scan.latestModels) models.emplace(model.logicalName, &model);
    EXPECT_EQ(models.at("robot.asm")->inDegree, 0);
    EXPECT_EQ(models.at("robot.asm")->transitiveRefCount, 11);
    EXPECT_EQ(models.at("99.prt")->inDegree, 0);
    EXPECT_EQ(models.at("前盖.prt")->inDegree, 1);
    EXPECT_TRUE(models.at("dock_skel.prt")->isSkeletonModel);
    EXPECT_TRUE(models.at("mfg_ref.asm")->isSkeletonModel);
    const auto& orphan = *models.at("r0603_r0603_rfjz_k_.asm");
    EXPECT_EQ(orphan.inDegree, 0);
    EXPECT_EQ(orphan.transitiveRefCount, 0);
    EXPECT_EQ(models.at("empty.asm")->transitiveRefCount, 0);
    const auto rank = [&](const std::string& name) {
        const auto& order = scan.rankedRootLogicalNames;
        return std::find(order.begin(), order.end(), name) - order.begin();
    };
    EXPECT_LT(rank("r31_r0603_4k7.asm"), rank("main_pcb.prt"));
    EXPECT_LT(rank("main_pcb.prt"), rank(orphan.logicalName));
    EXPECT_LT(rank(orphan.logicalName), rank("dock_skel.prt"));

    // Cold and warm paths must preserve orientation, scale, duplicate instances
    // and shared prototypes. The empty subassembly has no place in either tree.
    std::vector<std::string> warnings;
    for (const bool warm : {false, true}) {
        std::vector<std::string> progress;
        const auto imported = importCreoDirectly(scan, "robot.asm", cfg, nullptr, [&](const std::string& stage) {
            if (stage.starts_with("并行解码 Creo 零件")) progress.push_back(stage);
        });
        ASSERT_TRUE(imported.ok()) << imported.message;
        ASSERT_EQ(progress.size(), 4u);
        for (std::size_t i = 0; i < progress.size(); ++i)
            EXPECT_TRUE(progress[i].starts_with("并行解码 Creo 零件 (" + std::to_string(i + 1) + "/4): "));
        EXPECT_EQ(imported.value->fromCache, warm);
        ASSERT_FALSE(imported.value->warnings.empty());
        if (warm) EXPECT_EQ(imported.value->warnings, warnings);
        else warnings = imported.value->warnings;
        const auto& hierarchy = imported.value->hierarchy;
        ASSERT_TRUE(hierarchy.isAssemblyStructure);
        ASSERT_NE(hierarchy.assembly, nullptr);
        EXPECT_EQ(hierarchy.uniqueParts.size(), 4u);
        const auto& components = hierarchy.assembly->components();
        ASSERT_EQ(components.size(), 5u);
        ASSERT_NE(components.front().part, nullptr);
        EXPECT_EQ(components[0].part, components[1].part);
        const auto& pose = components.front().transform;
        EXPECT_NEAR((pose.trans - Vec3{125,-32.5,25}).length(), 0, 1e-7);
        EXPECT_NEAR((pose.applyVector({1,2,3}) - Vec3{-1,2,3}).length(), 0, 1e-7);
    }
    const auto calls = creoFixtureCalls(dir);
    EXPECT_EQ(calls.count('\n'), 4) << calls.toStdString();
    for (const auto* name : {"前盖", "main_pcb", "conn-smd_20455", "tp_spk_mesh"})
        EXPECT_EQ(calls.count(QByteArray("convert ") + name + ".prt.1\n"), 1);
    const QDir cache(QString::fromStdString(cfg.cacheDirectory));
    const QDir parts(cache.filePath("parts"));
    EXPECT_EQ(parts.entryList({"*.brep"}, QDir::Files).size(), 4);
    EXPECT_EQ(parts.entryList({"*.meta.json"}, QDir::Files).size(), 4);
    EXPECT_TRUE(cache.entryList({"*.step"}, QDir::Files).isEmpty());
    std::uint64_t expectedBytes = 0;
    for (const auto& info : cache.entryInfoList({"*.manifest.json"}, QDir::Files)) expectedBytes += info.size();
    for (const auto& info : parts.entryInfoList({"*.brep", "*.meta.json"}, QDir::Files)) expectedBytes += info.size();
    EXPECT_EQ(inspectCreoStepCache(cfg.cacheDirectory), std::make_pair(1, expectedBytes));

    // Run the actual unsuppressed async selector. Reject any unexpected modal
    // dialog immediately so adding a broken orphan cannot hang headless CI.
    MainWindow window(nullptr, dir.filePath("recent.json").toStdString());
    ASSERT_FALSE(window.interactivePromptsSuppressed());
    QTimer guard;
    QObject::connect(&guard, &QTimer::timeout, [&] {
        if (auto* dialog = qobject_cast<QDialog*>(QApplication::activeModalWidget())) {
            ADD_FAILURE() << "Unexpected prompt: " << dialog->windowTitle().toStdString();
            dialog->reject();
        }
    });
    guard.start(10);
    window.openDocumentPath(project.path());
    ASSERT_TRUE(window.waitForPendingImport(30000));
    guard.stop();
    window.setInteractivePromptsSuppressed(true);
    ASSERT_EQ(window.currentWorkbench(), AppWorkbench::Assemblies);
    EXPECT_EQ(window.assyDoc().name(), "robot");
    EXPECT_EQ(window.assyDoc().components().size(), 5u);
    EXPECT_EQ(creoFixtureCalls(dir), calls);

    // Either switch can enable the passives. Both full opens share a distinct
    // manifest and reuse all the structural part binaries from the first open.
    cfg.skipEcadPassives = false;
    saveCreoBridgeConfigToSettings(cfg);
    EXPECT_FALSE(loadCreoBridgeConfigFromSettings().skipEcadPassives);
    const auto complete = importCreoDirectly(scan, "robot.asm", cfg);
    ASSERT_TRUE(complete.ok()) << complete.message;
    EXPECT_FALSE(complete.value->fromCache);
    ASSERT_NE(complete.value->hierarchy.assembly, nullptr);
    EXPECT_EQ(complete.value->hierarchy.assembly->components().size(), 9u);
    EXPECT_EQ(complete.value->hierarchy.uniqueParts.size(), 6u);
    ASSERT_TRUE(qputenv("RUIGOU_CREO_SKIP_ECAD_PASSIVES", "1"));
    EXPECT_TRUE(loadCreoBridgeConfigFromSettings().skipEcadPassives);
    ASSERT_TRUE(qputenv("RUIGOU_CREO_SKIP_ECAD_PASSIVES", "0"));
    const auto unfiltered = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(unfiltered.ok());
    EXPECT_FALSE(unfiltered.value->skipEcadPassives);
    cfg.skipEcadPassives = true;
    const auto fullHit = importCreoDirectly(*unfiltered.value, "robot.asm", cfg);
    ASSERT_TRUE(fullHit.ok()) << fullHit.message;
    EXPECT_TRUE(fullHit.value->fromCache);
    EXPECT_EQ(fullHit.value->hierarchy.uniqueParts.size(), 6u);
    const auto allCalls = creoFixtureCalls(dir);
    EXPECT_EQ(allCalls.count('\n'), 6) << allCalls.toStdString();
    EXPECT_EQ(allCalls.count("convert r_chip.prt.1\n"), 1);
    EXPECT_EQ(allCalls.count("convert c_chip.prt.1\n"), 1);
    EXPECT_EQ(allCalls.count("dump "), 0);
    EXPECT_FALSE(allCalls.contains("dock_skel"));
    EXPECT_FALSE(allCalls.contains("mfg_ref"));

    // A torn cache pair must recover only the affected prototype.
    const auto binaries = parts.entryList({"*.brep"}, QDir::Files);
    ASSERT_EQ(binaries.size(), 6);
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(parts, {{binaries.front().toStdString(), "truncated"}}));
    const auto repaired = importCreoDirectly(*unfiltered.value, "robot.asm", cfg);
    ASSERT_TRUE(repaired.ok()) << repaired.message;
    EXPECT_FALSE(repaired.value->fromCache);
    EXPECT_EQ(repaired.value->hierarchy.uniqueParts.size(), 6u);
    EXPECT_EQ(creoFixtureCalls(dir).count("convert "), 7);
    EXPECT_EQ(clearCreoStepCache(cfg.cacheDirectory), 2);
    EXPECT_EQ(inspectCreoStepCache(cfg.cacheDirectory).first, 0);
    EXPECT_TRUE(cache.entryList({"*.manifest.json", "*.warnings.json"}, QDir::Files).isEmpty());
    EXPECT_TRUE(parts.entryList(QDir::Files).isEmpty());
}

TEST(BusinessScenarios, CreoFeatDefsCmpUsesSolvedRotationRowsAndAssemblyUnits) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto neutral = nativeCreoTable({{"FIXED"}, {"GROUPED"}, {"FREE"}, {"TRUNCATED"}});
    const auto solved = QByteArrayLiteral(
        "\n#FeatDefsCmp\n\xe0\0feat_defs_1000\0\xf1\xf8\x04\xf7\x02\xfb"
        // Null first placement. The first local_sys tag belongs to the next row.
        "\xe3\xe0\x01id\0\xc0\x40\x00\xe0\x01symbol_key\0\xf6\xe0\x01model_type\0\x01"
        "\xe0\0group_info_ptr\0\xe1\xe0\0place_rec_ptr\0\xe1"
        "\xf1\xf7\x02\xe3\xf7\x03\xf1\xdf\xa1\x01\xf2\xf6\xf3\x01\xf1\xf7\x04\xe3"
        "\xe0\x01id\0\0\xe0\x01type\0I\xe0\x01head_feat_id\0\x83\x0b\xe0\0more_info\0\xe1"
        "\xf1\xf7\x0b\xe3\xe0\x02local_sys\0\xf9\x04\x03")
        // Row-major rotation scaled by 25.4, origin (1, -1, 0) cm.
        + QByteArray::fromHex("18 edc039666666666666 18 18e4 ed4039666666666666 edc039666666666666 18e4 0f1018")
        + QByteArrayLiteral(
            "\xe0\x01own_ref_id\0\x03\xe0\x01orient\0\0\xe0\0place_instruction_ptrs\0"
            "\xf8\x01\xf7\x0b\xfb\xe3\xe0\x01type\0\x31\xe0\x01dim_id\0\xf6"
            "\xe3\xdf\xa1\x02\xf5\x83\xe8\x02\xe1\xe3\x0f\x18\xe5\x0f\x18\xe5\x0f\x18\x0f\x10"
            "\xe3\xdf\xa1\x03\xf6\x01\xe1\xe3\x0f\x18\xe5");
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(QDir(dir.path()), {{"top.asm.1", neutral + solved}}));
    const auto native = creo_detail::readCreoAssembly(dir.filePath("top.asm.1").toStdString());
    ASSERT_TRUE(native.hasNeuAsmMembers);
    ASSERT_EQ(native.members.size(), 4u);
    EXPECT_DOUBLE_EQ(native.members[0].transform[3], 125.0);
    EXPECT_EQ(native.members[1].transform, (std::array<double, 12>{0,-1,0,10, 0,0,1,-10, -1,0,0,0}));
    EXPECT_EQ(native.members[2].transform, (std::array<double, 12>{1,0,0,0, 0,1,0,10, 0,0,1,-10}));
    EXPECT_EQ(native.members[3].transform, (std::array<double, 12>{1,0,0,0, 0,1,0,0, 0,0,1,0}));
}

TEST(BusinessScenarios, CreoFeatDefsCmpRejectsInvalidFramesAndRecoversNextRow) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    auto bytes = nativeCreoTable({{"MIRROR"}, {"SKEW"}, {"SCALE"}, {"REMOTE"}, {"GOOD"}});
    bytes += QByteArrayLiteral("\n#FeatDefsCmp\nfeat_defs_1000\0\xf8\x05\xe3\xe0\x01id\0");
    bytes += QByteArray::fromHex(
        "c04000 f601e1e3 1018e5 0f18e5 0f18e5"                 // left-handed
        "e3dfa101 f601e1e3 0f18e4 0f18e4 18e40f 0f18e4"        // coincident axes
        "e3dfa102 f601e1e3 0f18e5 0f18e5 2f0000 0f18e4"        // nonuniform scale
        "e3dfa103 f601e1e3 0f18e5 0f18e5 0f ed4130000000000000 18e4" // > 10^7 mm
        "e3dfa104 f601e1e3 0f18e5 0f18e5 0f0f18e4");
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(QDir(dir.path()), {{"top.asm.1", bytes}}));
    const auto native = creo_detail::readCreoAssembly(dir.filePath("top.asm.1").toStdString());
    ASSERT_EQ(native.members.size(), 5u);
    EXPECT_DOUBLE_EQ(native.members[0].transform[3], 125.0);
    for (int i = 1; i < 4; ++i) EXPECT_DOUBLE_EQ(native.members[i].transform[3], 0.0);
    EXPECT_DOUBLE_EQ(native.members[4].transform[3], 10.0);
}

TEST(BusinessScenarios, CreoFeatDefsCmpKeepsCasterTiresConcentricWithTheirRims) {
    const auto file = QStringLiteral("/Users/ruzhehao/Documents/YG2601项目图纸/2026-12-30/"
                                     "01_3D_Creo整机最新模型_20261229/yg2601_dp_85wheel.asm.3");
    if (!QFileInfo::exists(file)) GTEST_SKIP() << "Optional caster assembly unavailable";
    const auto native = creo_detail::readCreoAssembly(file.toStdString());
    ASSERT_TRUE(native.hasNeuAsmMembers);
    const auto member = [&](int id) {
        return std::find_if(native.members.begin(), native.members.end(), [id](const auto& m) { return m.id == id; });
    };
    const auto bracket = member(2615);
    ASSERT_NE(bracket, native.members.end());
    EXPECT_NEAR(bracket->transform[2], 0.998351105115, 1e-9);
    EXPECT_NEAR(bracket->transform[8], -0.998351105115, 1e-9);
    for (auto [tireId, rimId] : {std::pair{5563, 40}, std::pair{5564, 42}}) {
        const auto tire = member(tireId), rim = member(rimId);
        ASSERT_NE(tire, native.members.end());
        ASSERT_NE(rim, native.members.end());
        EXPECT_EQ(tire->name, "0008");
        EXPECT_EQ(rim->name, "YG2601_DP_RIM");
        const auto& a = tire->transform;
        const auto& b = rim->transform;
        EXPECT_LT(std::hypot(a[3] - b[3], a[7] - b[7], a[11] - b[11]), 1.0);
    }
}

QByteArray blackHoleLayers() {
    // nativeCreoTable assigns c04000 to row 0, then dfa101, dfa102, ...
    // The first five are component features. The sixth ID belongs to a datum.
    return QByteArrayLiteral(
        "\xe0\0layers\0\xf2\xf8\x01\xf7\x18\xfb\xe3\xe0\x01id\0r"
        "\xe0\x0aname\0.BLACK_HOLE\0\xe0\x01user_id\0\0"
        "\xe0\x01ids\0\xf8\x06\xc0\x40\x00\xdf\xa1\x01\xdf\xa1\x02\xdf\xa1\x03\xdf\xa1\x04\xdf\xa1\x05"
        "\xe0\x01types\0\xf8\x06\x22\xe7\x04\x03\xe0\x01operation\0\x03");
}

QByteArray blackHoleDisplay() {
    // A non-component group includes both a negative ID and a collision
    // with the visible first member. The second group hides rows 1 and 2.
    return QByteArrayLiteral(
        "\n#DispCntrl\n\xe0\x0aweird_wline\0.BLACK_HOLE\0\xe0\0layer_contents\0\xf1\xe1"
        "\xe0\0layer_compiled\0\xe3\xe0\0item_data\0\xf8\x01\xf7\x0b\xfb\xe3"
        "\xe0\0item_data\0\xf8\x02\xf7\x0c\xfb"
        "\xe2\xe0\x01type\0\x03\xe0\0id_data\0\xf8\x02\xf7\x0e\xfb"
        "\xe2\xe0\x01id\0\xf5\x83\xe8\xf1\xf7\x0e\xe2\xc0\x40\x00"
        "\xf3\xf7\x0c\xe2\x22\xf8\x02\xf7\x0e\xfb\xe2\xf7\x0f\xdf\xa1\x01"
        "\xe0\0data\0\xe3\xe0\x01status\0\x21\xf2\xf7\x0e\xe2\xdf\xa1\x02"
        "\xe0\x01path_map_id\0\xf4\x05\xf6\xe0\x01revnum\0\xf2\x03"
        "\xe0\0layer_rbd\0\xf1\xe3\xe0\0cond_block\0\xe1\xe0\x01saved_operation\0\xf1\x03"
        "\xe0\x01" "attributes\0\xf8\x01\xc2\x40\x0e");
}

TEST(BusinessScenarios, CreoBlackHoleSkipsHiddenOccurrencesAndOpensChildAsRoot) {
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const QDir project(dir.filePath("project"));
    const auto cfg = localCreoFixtureConfig(dir);
    auto top = nativeCreoTable({{"YG2601_ID", 1}, {"FRAME"}, {"FRAME"}, {"FRAME"}, {"FRAME"}, {"FRAME"}});
    top.insert(top.indexOf(QByteArrayLiteral("\xe0\0members\0")), blackHoleLayers());
    const auto child = nativeCreoTable({{"PANEL"}, {"LUNZI2"}, {"WOOD"}}) + blackHoleDisplay();
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {
        {"total.asm.1", top}, {"yg2601_id.asm.1", child},
        {"frame.prt.1", "#UGC:2 PART\n"}, {"panel.prt.1", "#UGC:2 PART\n"},
        {"lunzi2.prt.1", "#UGC:2 PART\n"}, {"wood.prt.1", "#UGC:2 PART\n"}
    }));
    const auto solid = ModelingOps::makeBlock({}, 6, 3, 1);
    ASSERT_TRUE(solid.ok());
    ASSERT_EQ(CadExchange::exportStep(dir.filePath("frame.prt.1.step").toStdString(),
                                      {{"Frame", *solid.value}}), ErrorCode::Ok);
    ASSERT_TRUE(QFile::copy(dir.filePath("frame.prt.1.step"), dir.filePath("panel.prt.1.step")));
    const auto scan = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    const creo_detail::CreoModelIndex index(*scan.value);
    ASSERT_NE(index.find("yg2601_id.asm"), nullptr);
    EXPECT_EQ(index.find("yg2601_id.asm")->inDegree, 0);
    const auto checkRoot = [&](const std::string& name, const std::string& part, int hidden) {
        const auto* model = index.find(name);
        ASSERT_NE(model, nullptr);
        EXPECT_EQ(model->referencedLogicalNames, std::vector<std::string>{part});
        for (const bool warm : {false, true}) {
            const auto opened = importCreoDirectly(*scan.value, name, cfg);
            ASSERT_TRUE(opened.ok()) << opened.message;
            EXPECT_EQ(opened.value->fromCache, warm);
            const auto& hierarchy = opened.value->hierarchy;
            ASSERT_NE(hierarchy.assembly, nullptr);
            EXPECT_EQ(hierarchy.assembly->components().size(), 1u);
            const auto& warnings = opened.value->warnings;
            const auto summary = "已按 Creo 图层状态跳过 " + std::to_string(hidden) + " 个隐藏组件。";
            EXPECT_EQ(std::count(warnings.begin(), warnings.end(), summary), 1);
        }
    };
    checkRoot("total.asm", "frame.prt", 5);
    EXPECT_EQ(creoFixtureCalls(dir), "convert frame.prt.1\n");
    checkRoot("yg2601_id.asm", "panel.prt", 2);
    EXPECT_EQ(creoFixtureCalls(dir), "convert frame.prt.1\nconvert panel.prt.1\n");
}

TEST(BusinessScenarios, CreoBlackHoleIgnoresShownExternalAndMalformedLayerData) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    auto assembly = nativeCreoTable({{"PANEL"}, {"WHEEL"}, {"COVER"}});
    auto shown = blackHoleLayers();
    shown.back() = '\x01';
    assembly.insert(assembly.indexOf(QByteArrayLiteral("\xe0\0members\0")), shown);
    auto displayed = blackHoleDisplay();
    displayed.replace(QByteArrayLiteral("saved_operation\0\xf1\x03"), QByteArrayLiteral("saved_operation\0\x01"));
    auto external = blackHoleDisplay();
    external.insert(external.lastIndexOf(QByteArrayLiteral("\xe0\0item_data\0")), QByteArrayLiteral("\xe0\x01path\0\xf8\x02\x05\x06"));
    auto malformed = blackHoleDisplay();
    malformed.replace(QByteArrayLiteral("id_data\0\xf8"), QByteArrayLiteral("id_data\0\xff"));
    for (const auto& display : {displayed, external, malformed}) {
        ASSERT_NO_FATAL_FAILURE(writeCreoFiles(QDir(dir.path()), {{"top.asm.1", assembly + display}}));
        const auto native = creo_detail::readCreoAssembly(dir.filePath("top.asm.1").toStdString());
        ASSERT_TRUE(native.hasNeuAsmMembers);
        ASSERT_EQ(native.members.size(), 3u);
        for (const auto& member : native.members) EXPECT_FALSE(member.hidden) << member.name;
    }
}

TEST(BusinessScenarios, CreoEmptyOrMalformedNativeMembersNeverResurrectBinaryReferences) {
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto cfg = localCreoFixtureConfig(dir);
    const QDir project(dir.filePath("project"));
    auto malformed = nativeCreoTable({{"PANEL"}, {"AB"}});
    const auto last = malformed.indexOf("\n#Other_2") - 1;
    ASSERT_GT(last, 0);
    malformed[last] = '\xe6'; // The final repeat would overflow the 12-slot run.
    auto nullMembers = nativeCreoTable({});
    nullMembers.replace(QByteArray::fromHex("f800"), QByteArray::fromHex("f1e1"));
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {
        {"legacy.asm.1", "#UGC:2 ASSEMBLY\n99 AB.prt PANEL\n"},
        {"bad.asm.1", malformed}, {"null.asm.1", nullMembers},
        {"99.prt.1", "part"}, {"ab.prt.1", "part"}, {"panel.prt.1", "part"}
    }));
    const auto scan = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    for (const auto& model : scan.value->latestModels) {
        if (model.kind != CreoFileKind::Assembly) continue;
        if (model.logicalName == "legacy.asm") {
            const auto& refs = model.referencedLogicalNames;
            EXPECT_EQ(std::set<std::string>(refs.begin(), refs.end()), (std::set<std::string>{"ab.prt", "panel.prt"}));
        } else {
            EXPECT_TRUE(model.referencedLogicalNames.empty());
            EXPECT_FALSE(importCreoDirectly(*scan.value, model.logicalName, cfg).ok());
        }
    }
    EXPECT_TRUE(creoFixtureCalls(dir).isEmpty());
    EXPECT_EQ(inspectCreoStepCache(cfg.cacheDirectory).first, 0);
}

TEST(BusinessScenarios, CreoDiskStemFallbackRequiresAUniqueMatchAndPreservesExactPriority) {
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto cfg = localCreoFixtureConfig(dir);
    const QDir project(dir.filePath("project"));
    const QByteArray part = "#UGC:2 PART\n";
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {
        {"robot.asm.1", nativeCreoTable({{"SG__1__1"}, {"POST___1"}})},
        {"sg_1_1.prt.1", part}, {"sg_1_1.prt.2", part},
        {"ps4-157_woofer_1118.asm.2", nativeCreoTable({})},
        {"_\u0328-_4.prt.1", part}, {"_7-220896.prt.1", part},
        {"post_1.prt.1", part}, {"post__1.prt.2", part},
        {"generic.prt.1", part}, {"dual__1.prt.1", part}, {"dual_1.asm.1", nativeCreoTable({})}
    }));
    const auto scan = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    const creo_detail::CreoModelIndex index(*scan.value);
    const auto* sg = index.lookup("SG__1__1", false);
    ASSERT_NE(sg, nullptr);
    EXPECT_EQ(sg->relativePath, "sg_1_1.prt.2");
    EXPECT_EQ(sg->inDegree, 1);
    const auto* woofer = index.resolve({1, 1, "PS4-157_WOOFER__1118"});
    ASSERT_NE(woofer, nullptr);
    EXPECT_EQ(woofer->relativePath, "ps4-157_woofer_1118.asm.2");
    ASSERT_NE(index.find("_\u0328-_4.prt"), nullptr);
    ASSERT_NE(index.find("_7-220896.prt"), nullptr);
    EXPECT_EQ(index.lookup("\u0379\u0328-\uFFFD4", false), index.find("_\u0328-_4.prt"));
    EXPECT_EQ(index.lookup("\uFFFD7-220896", false), index.find("_7-220896.prt"));
    EXPECT_EQ(creo_detail::normalizeCreoDiskStem("A__\x01\u200D\uE000\U000F0000_\U0001F680B"), "a_\U0001F680b");
    EXPECT_EQ(index.lookup("DUAL__1", true), index.find("dual__1.prt"));
    EXPECT_EQ(index.resolve({2, 2, "SG__1__1", "GENERIC"}), index.find("generic.prt"));
    EXPECT_EQ(index.resolve({3, 2, "VARIANT", "SG__1__1"}), sg);
    EXPECT_EQ(index.lookup("POST__1", false), index.find("post__1.prt"));
    EXPECT_EQ(index.lookup("POST___1", false), nullptr);
    EXPECT_EQ(index.resolve({4, 2, "POST___1", "POST____1"}), nullptr);

    const auto block = ModelingOps::makeBlock({}, 6, 3, 1);
    ASSERT_TRUE(block.ok());
    ASSERT_EQ(CadExchange::exportStep(dir.filePath("sg_1_1.prt.2.step").toStdString(),
                                      {{"SG", *block.value}}), ErrorCode::Ok);
    const auto opened = importCreoDirectly(*scan.value, "robot.asm", cfg);
    ASSERT_TRUE(opened.ok()) << opened.message;
    EXPECT_EQ(opened.value->hierarchy.uniqueParts.size(), 1u);
    const auto& warnings = opened.value->warnings;
    EXPECT_EQ(std::count(warnings.begin(), warnings.end(), "robot.asm 缺少组件 POST___1"), 1);
    EXPECT_EQ(creoFixtureCalls(dir), "convert sg_1_1.prt.2\n");
}

// Write independent, little-endian test records in SI units.
template<class T>
QByteArray cgfNumber(T value) {
    char bytes[sizeof(T)];
    qToLittleEndian(value, bytes);
    return QByteArray(bytes, sizeof(bytes));
}

template<class T = double>
QByteArray cgfScalars(std::initializer_list<double> values) {
    QByteArray bytes;
    for (const auto v : values) bytes += cgfNumber(static_cast<T>(v));
    return bytes;
}

QByteArray cgfCurve(char type, const QByteArray& body, char flags = 0) {
    return cgfNumber(0x14u) + cgfNumber(quint32(body.size() + 3)) + type + flags + body + '\0';
}

// One uncompressed block with all four optional header fields.
QByteArray storedGzip(const QByteArray& payload) {
    auto crc = [](const QByteArray& bytes) {
        quint32 value = 0xffffffffu;
        for (const unsigned char byte : bytes) {
            value ^= byte;
            for (int bit = 0; bit < 8; ++bit)
                value = (value >> 1) ^ ((value & 1) ? 0xedb88320u : 0);
        }
        return ~value;
    };
    EXPECT_LE(payload.size(), 65535);
    auto header = QByteArray::fromHex("1f8b081e0000000000ff 0400 41420000") + "edges" + '\0' + "test" + '\0';
    header += cgfNumber(quint16(crc(header)));
    return header + char(1) + cgfNumber(quint16(payload.size())) + cgfNumber(quint16(~payload.size()))
         + payload + cgfNumber(crc(payload)) + cgfNumber(quint32(payload.size()));
}

QByteArray cgfContainer(std::initializer_list<std::pair<quint32, QByteArray>> streams) {
    const auto count = quint32(streams.size() + 1);
    quint32 offset = 22 + count * 8;
    auto directory = QByteArray("#UGC:2 PART\n#DispDataTable\n#\n#CGFPersistTable\r\n") + '\0' + "DIV-OL07BL"
        + cgfNumber(1u) + cgfNumber(4 + count * 8) + cgfNumber(count);
    QByteArray data;
    for (const auto& [id, gzip] : streams) {
        directory += cgfNumber(id) + cgfNumber(offset);
        data += gzip;
        offset += quint32(gzip.size());
    }
    return directory + cgfNumber(0x00ffffffu) + cgfNumber(offset) + data + "#\n#Next_Section\n";
}

QByteArray cgfPart(const QByteArray& geometryGzip, quint32 streamId = 0x01000004) {
    const auto appearance = storedGzip(cgfNumber(5u) + cgfNumber(56u)
        + cgfScalars<float>({1, 0, 0, 0.2, 0.6, 0.8, 0, 0, 0, 0, 0, 0, 0, 0.7}));
    return cgfContainer({{0x01000000, appearance}, {streamId, geometryGzip}});
}

TEST(BusinessScenarios, CreoCgfValidatesCompressedStreamsAndTrimmedCurveBounds) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    // Pre-encoded f32 lines of length 1/1024 metre, one fixed-Huffman line
    // and 36 consecutive dynamic-Huffman lines starting at the origin.
    const auto fixed = QByteArray::fromHex("1f8b080000000000021313616060900662560654d060056702005fe50c4323000000");
    const auto dynamic = QByteArray::fromHex(
        "1f8b080000000000021385ca210ac2701c05e05f50583018d62c3b82591dec083b8247d811fed168342e1a8dc645a3d1"
        "b868341a35c9068eefc183c7e3cb2362f5ed3cc6499bdfcc0764704f91d8925426c9a435e94c7a93d8912c4d0a93b549"
        "65529bec4d1a93647230399a9c4c5a93b3c9c5e46ad299dc4cee260f93dee469f232799b44493233c94c16ffc907011d52"
        "c5ec040000");
    const auto read = [&](const QByteArray& file) {
        writeCreoFiles(QDir(dir.path()), {{"sample.prt.1", file}});
        return creo_detail::inspectCreoCgfSummary(dir.filePath("sample.prt.1").toStdString());
    };
    const auto first = read(cgfPart(fixed, 0x01000003));
    ASSERT_TRUE(first.hasCgf);
    EXPECT_EQ(first.topLevelCurveCount, 1u);
    EXPECT_NEAR(first.boundsMm.maxPt.x, 1000.0 / 1024, 1e-6);
    const auto lines = read(cgfPart(dynamic, 0x01000003));
    EXPECT_EQ(lines.topLevelCurveCount, 36u);
    EXPECT_NEAR(lines.boundsMm.maxPt.x, 36000.0 / 1024, 1e-6);
    for (const int offset : {8, 4}) {
        auto invalid = dynamic;
        invalid[invalid.size() - offset] ^= 1; // CRC32 and ISIZE
        EXPECT_EQ(read(cgfPart(invalid, 0x01000003)).topLevelCurveCount, 0u);
    }
    EXPECT_EQ(read(cgfPart(dynamic.left(20), 0x01000003)).topLevelCurveCount, 0u);
    auto outside = cgfPart(fixed, 0x01000003);
    outside.replace("#CGFPersistTable", "#CGFPersistTable\n#Different_Section");
    EXPECT_EQ(read(outside).topLevelCurveCount, 0u);

    // A quarter ellipse must not contribute the opposite side to the bounds.
    const auto arc = cgfCurve(4, cgfScalars({0, 0, 0, .02, 0, 0, 0, .01, 0, 0, std::numbers::pi / 2}), 8);
    const auto polyline = cgfCurve(7, cgfNumber(2u) + cgfScalars({0, .01, .005, 0, .01, 0}));
    const auto composite = cgfCurve(2, cgfNumber(2u) + cgfNumber(0u) + cgfNumber(1u));
    const auto spline = cgfCurve(6, QByteArray(1, char(1)) + cgfNumber(2u) + cgfNumber(4u)
        + cgfScalars({0, 0, 1, 1}) + cgfNumber(2u) + cgfScalars({0, .01, .005, 1, 0, .02, .02, 2}));
    const auto geometry = storedGzip(arc + polyline + composite + spline);
    const auto summary = read(cgfPart(geometry));
    EXPECT_EQ(summary.topLevelCurveCount, 2u);
    EXPECT_NEAR(summary.boundsMm.minPt.length(), 0, 1e-6);
    EXPECT_NEAR((summary.boundsMm.maxPt - Vec3{20, 10, 10}).length(), 0, 1e-6);
    auto corrupt = geometry;
    corrupt[10] ^= 1; // FEXTRA length now consumes the first FNAME byte, breaking FHCRC.
    EXPECT_EQ(read(cgfPart(corrupt)).topLevelCurveCount, 0u);
}

TEST(BusinessScenarios, CreoCgfFiltersConstructionGroupsAndExpandsVisibleComposites) {
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto path = dir.filePath("mesh.prt.1").toStdString();
    // A 20 mm square with its first side stored as a composite. One hidden
    // curve extends to 600 mm, the other lies entirely inside the square.
    const auto curves = storedGzip(
        cgfCurve(5, cgfScalars({0, 0, 0, .01, 0, 0}))
        + cgfCurve(5, cgfScalars({.01, 0, 0, .01, 0, 0}))
        + cgfCurve(2, cgfNumber(2u) + cgfNumber(0u) + cgfNumber(1u))
        + cgfCurve(5, cgfScalars({.02, 0, 0, 0, .02, 0}))
        + cgfCurve(5, cgfScalars({.02, .02, 0, -.02, 0, 0}))
        + cgfCurve(5, cgfScalars({0, .02, 0, 0, -.02, 0}))
        + cgfCurve(5, cgfScalars({.5, 0, 0, .1, 0, 0}))
        + cgfCurve(5, cgfScalars({.005, .005, 0, .01, .01, 0})));
    const auto begin = cgfNumber(0x01000008u) + cgfNumber(0u);
    const auto end = cgfNumber(0u) + cgfNumber(0u);
    const auto plain = begin + end;
    const auto visible = begin + cgfNumber(0x0au) + cgfNumber(4u) + cgfNumber(1u) + end;
    const auto groups = storedGzip(
        cgfNumber(0x0100000fu) + cgfNumber(12u) + cgfNumber(2u) + cgfNumber(6u) + cgfNumber(7u)
        + cgfNumber(0x0100000fu) + cgfNumber(20u) + cgfNumber(4u)
        + cgfNumber(2u) + cgfNumber(3u) + cgfNumber(4u) + cgfNumber(5u));
    const auto read = [&](const QByteArray& groupProperties) {
        const auto file = cgfContainer({{0x01000000, storedGzip(groupProperties)},
                                        {0x01000002, groups}, {0x01000004, curves}});
        writeCreoFiles(QDir(dir.path()), {{"mesh.prt.1", file}});
        return creo_detail::inspectCreoCgfSummary(path);
    };
    // An unmatched or uniform property table does not establish visibility.
    for (const auto& props : {plain + visible + plain, plain + plain, visible + visible}) {
        const auto summary = read(props);
        EXPECT_EQ(summary.topLevelCurveCount, 6u);
        EXPECT_NEAR(summary.boundsMm.maxPt.x, 600, 1e-6);
    }
    const auto unfiltered = creo_detail::reconstructCreoCgfPart(path, "mesh");
    ASSERT_TRUE(unfiltered.ok()) << unfiltered.message;
    ASSERT_EQ(unfiltered.value->size(), 1u);
    ASSERT_EQ(unfiltered.value->front().body.edgeCount(), 5);
    const auto summary = read(plain + visible);
    EXPECT_EQ(summary.topLevelCurveCount, 4u);
    EXPECT_NEAR((summary.boundsMm.size() - Vec3{20, 20, 0}).length(), 0, 1e-6);
    const auto rebuilt = creo_detail::reconstructCreoCgfPart(path, "mesh");
    ASSERT_TRUE(rebuilt.ok()) << rebuilt.message;
    ASSERT_EQ(rebuilt.value->size(), 1u);
    EXPECT_EQ(rebuilt.value->front().body.edgeCount(), 4);

    // Phase 12 can already have replaced the empty B-Rep with a mesh. The
    // old interior wire is inside the new box, so bounds clipping cannot help.
    const auto cfg = localCreoFixtureConfig(dir);
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(QDir(dir.path()), {{"top.asm.1", nativeCreoTable({{"MESH"}})}}));
    const auto scan = scanCreoPath(dir.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    const creo_detail::CreoModelIndex index(*scan.value);
    const auto* model = index.find("mesh.prt");
    ASSERT_NE(model, nullptr);
    const auto parts = dir.filePath("cache/parts");
    ASSERT_TRUE(QDir().mkpath(parts));
    creo_detail::LocalPart cached;
    cached.cacheBase = creo_detail::partCacheBase(parts, findLocalCadmpegExecutable(cfg.localCadmpegPath),
                                                  *model, nullptr);
    cached.items = *unfiltered.value;
    cached.warnings = {"mesh.prt 已由 Creo 内嵌三维边网重建曲面。"};
    ASSERT_TRUE(creo_detail::writePartCache(cached));
    const auto opened = importCreoDirectly(*scan.value, "top.asm", cfg);
    ASSERT_TRUE(opened.ok()) << opened.message;
    EXPECT_EQ(opened.value->warnings, cached.warnings);
    ASSERT_TRUE(creo_detail::readPartCache(cached));
    EXPECT_EQ(cached.cgfRevision, creo_detail::currentCgfRevision);
    ASSERT_EQ(cached.items.size(), 1u);
    EXPECT_EQ(cached.items.front().body.edgeCount(), 4);
    EXPECT_TRUE(creoFixtureCalls(dir).isEmpty());
}

TEST(BusinessScenarios, CreoCgfPlateReconstructsOpenBoreColorAndEdgesAcrossCacheAndStepExport) {
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto cfg = localCreoFixtureConfig(dir);
    const QDir project(dir.filePath("project"));
    QByteArray curves;
    auto line = [&](Vec3 origin, Vec3 direction) {
        curves += cgfCurve(5, cgfScalars({origin.x, origin.y, origin.z, direction.x, direction.y, direction.z}));
    };
    for (const double z : {0., .002}) {
        line({0, 0, z}, {.1, 0, 0});
        line({.1, 0, z}, {0, .06, 0});
        line({.1, .06, z}, {-.1, 0, 0});
        line({0, .06, z}, {0, -.06, 0});
        for (const double r : {.008, -.008})
            curves += cgfCurve(1, cgfScalars({.05, .03, z, r, 0, 0, 0, r, 0, 0, std::numbers::pi}), 8);
    }
    for (const double x : {0., .1})
        for (const double y : {0., .06}) line({x, y, 0}, {0, 0, .002});
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {{"plate.prt.1", cgfPart(storedGzip(curves))}}));
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(QDir(dir.path()), {
        {"plate.prt.1.step", "ISO-10303-21;\nDATA;\n#1=PLANE('carrier',#2);\nENDSEC;\nEND-ISO-10303-21;"}
    }));
    const auto scan = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    for (const bool warm : {false, true}) {
        SCOPED_TRACE(warm);
        const auto opened = importCreoDirectly(*scan.value, "plate.prt", cfg);
        ASSERT_TRUE(opened.ok()) << opened.message;
        EXPECT_EQ(opened.value->fromCache, warm);
        const auto& warnings = opened.value->warnings;
        EXPECT_EQ(std::count(warnings.begin(), warnings.end(), "plate.prt 已由 Creo 内嵌三维边网重建曲面。"), 1);
        const auto& items = opened.value->hierarchy.flatItems;
        ASSERT_EQ(items.size(), 1u);
        const auto& item = items.front();
        EXPECT_EQ(item.name, "plate");
        ASSERT_TRUE(item.hasColor);
        expectRgb(item.color, {.2f, .6f, .8f}, 1e-5);
        EXPECT_NEAR(item.color.a, .7, 1e-5);
        ASSERT_TRUE(item.body.isTriangulationOnlyMesh());
        EXPECT_EQ(item.body.faceCount(), 1);
        EXPECT_NEAR((item.body.boundingBox().size() - Vec3{100, 60, 2}).length(), 0, 1e-4);
        const auto mesh = Tessellator::tessellate(item.body);
        EXPECT_EQ(mesh.edges.size(), 16u);
        ASSERT_GT(mesh.triangleCount(), 0u);
        // Face-only rays exercise the actual triangle BVH. Check both skins
        // and the barrel as well, so a missing plate cannot pass the bore test.
        auto hit = [&](Vec3 origin, Vec3 direction) {
            return Tessellator::pickBody(1, "plate", item.body, mesh, {origin, direction}, .01, true, false, false);
        };
        EXPECT_TRUE(hit({50, 30, 10}, {0, 0, -1}).empty());
        EXPECT_TRUE(hit({55, 33, 10}, {0, 0, -1}).empty());
        const auto top = hit({22, 17, 10}, {0, 0, -1});
        const auto bottom = hit({22, 17, -10}, {0, 0, 1});
        const auto bore = hit({50, 30, 1}, {1, 0, 0});
        ASSERT_FALSE(top.empty());
        ASSERT_FALSE(bottom.empty());
        ASSERT_FALSE(bore.empty());
        EXPECT_NEAR(top.front().hitPoint.z, 2, 1e-4);
        EXPECT_NEAR(bottom.front().hitPoint.z, 0, 1e-4);
        EXPECT_NEAR(bore.front().hitPoint.x, 58, .05);
    }
    const auto exported = translateCreoToCachedStep(*scan.value, "plate.prt", cfg);
    ASSERT_TRUE(exported.ok()) << exported.message;
    EXPECT_TRUE(exported.value->fromCache);
    QFile step(QString::fromStdString(exported.value->stepFilePath));
    ASSERT_TRUE(step.open(QIODevice::ReadOnly));
    EXPECT_GT(step.readAll().count("ADVANCED_FACE"), 0);
    step.close();
    const auto imported = CadExchange::importStep(exported.value->stepFilePath);
    ASSERT_TRUE(imported.ok()) << imported.message;
    EXPECT_FALSE(imported.value->empty());
    EXPECT_EQ(creoFixtureCalls(dir), "convert plate.prt.1\n");
}

TEST(BusinessScenarios, CreoCgfBlendsCurvedFourEdgeCycleInBranchingNetwork) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    // The side at y=0 rises 4 mm. Its opposite remains flat. A fifth,
    // dangling edge makes the boundary part of a branching component.
    const auto curves = cgfCurve(7, cgfNumber(4u) + cgfScalars({
        0, 0, 0, .005, 0, .004, .015, 0, .004, .020, 0, 0
    })) + cgfCurve(5, cgfScalars({.02, 0, 0, 0, .02, 0}))
        + cgfCurve(5, cgfScalars({0, .02, 0, .02, 0, 0}))
        + cgfCurve(5, cgfScalars({0, .02, 0, 0, -.02, 0}))
        + cgfCurve(5, cgfScalars({0, 0, 0, -.01, -.01, .005}));
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(QDir(dir.path()), {{"panel.prt.1", cgfPart(storedGzip(curves))}}));
    const auto result = creo_detail::reconstructCreoCgfPart(dir.filePath("panel.prt.1").toStdString(), "panel");
    ASSERT_TRUE(result.ok()) << result.message;
    ASSERT_EQ(result.value->size(), 1u);
    const auto& body = result.value->front().body;
    // The dangling edge lives outside the mesh and must not inflate the body.
    EXPECT_EQ(body.edgeCount(), 4);
    const auto mesh = Tessellator::tessellate(body);
    EXPECT_NEAR(body.boundingBox().minPt.x, mesh.bounds.minPt.x, 1e-4);
    EXPECT_NEAR(body.boundingBox().minPt.y, mesh.bounds.minPt.y, 1e-4);
    EXPECT_TRUE(Tessellator::nearestMeshPoint(mesh, {10, 10, 2}, .01).has_value());
    EXPECT_TRUE(Tessellator::nearestMeshPoint(mesh, {10, 15, 1}, .01).has_value());
}

TEST(BusinessScenarios, CreoCgfRejectsLongUnguidedLoftsBetweenSmallCoaxialRings) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto check = [&](double radiusMm, double gapMm, bool expectWall) {
        SCOPED_TRACE(gapMm);
        const double r = radiusMm / 1000;
        QByteArray curves;
        for (const double z : {0., gapMm / 1000})
            curves += cgfCurve(1, cgfScalars({0, 0, z, r, 0, 0, 0, r, 0}));
        ASSERT_NO_FATAL_FAILURE(writeCreoFiles(QDir(dir.path()), {{"rings.prt.1", cgfPart(storedGzip(curves))}}));
        const auto result = creo_detail::reconstructCreoCgfPart(dir.filePath("rings.prt.1").toStdString(), "rings");
        ASSERT_TRUE(result.ok()) << result.message;
        ASSERT_EQ(result.value->size(), 1u);
        const auto mesh = Tessellator::tessellate(result.value->front().body);
        ASSERT_GT(mesh.triangleCount(), 0u);
        ASSERT_NEAR(mesh.bounds.size().z, gapMm, 1e-4);
        // Both end caps may survive. A spurious wall has triangles spanning
        // the gap, which the overall mesh bounds cannot distinguish.
        bool hasWall = false;
        for (std::size_t i = 0; i < mesh.indices.size(); i += 3) {
            const auto z = mesh.vertices[mesh.indices[i]].pz;
            if (std::abs(z - mesh.vertices[mesh.indices[i + 1]].pz) > gapMm / 2 ||
                std::abs(z - mesh.vertices[mesh.indices[i + 2]].pz) > gapMm / 2)
                hasWall = true;
        }
        EXPECT_EQ(hasWall, expectWall);
    };
    check(1, 58, false); // isolated pair
    check(1, 20, false); // within the old twin-ring limit
    check(1, 11, true);  // ordinary bore
    check(5, 18, true);  // larger radius permits a longer barrel
}

TEST(BusinessScenarios, CreoCgfPrunesOnlySmallRemoteCurveIslandsBeforeCapping) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto path = dir.filePath("sensor.prt.1").toStdString();
    const auto ring = [](int segments, double radiusMm, double zMm, double xMm = 0) {
        QByteArray curves;
        const double r = radiusMm / 1000;
        const double step = 2 * std::numbers::pi / segments;
        for (int i = 0; i < segments; ++i)
            curves += cgfCurve(1, cgfScalars({xMm / 1000, 0, zMm / 1000, r, 0, 0, 0, r, 0,
                                            i * step, (i + 1) * step}), 8);
        return curves;
    };
    const auto read = [&](const QByteArray& curves) {
        writeCreoFiles(QDir(dir.path()), {{"sensor.prt.1", cgfPart(storedGzip(curves))}});
        return creo_detail::inspectCreoCgfSummary(path);
    };

    // Exactly 20 curves and 90% in the main ring. Both remote semicircles
    // must disappear before the planar loop stage can cap the datum disk.
    const auto housing = ring(18, 15, 0);
    const auto summary = read(ring(2, 1, -57.8) + housing);
    ASSERT_EQ(summary.topLevelCurveCount, 18u);
    EXPECT_NEAR(summary.boundsMm.minPt.z, 0, 1e-6);
    EXPECT_NEAR(summary.boundsMm.size().x, 30, 1e-6);
    const auto result = creo_detail::reconstructCreoCgfPart(path, "sensor");
    ASSERT_TRUE(result.ok()) << result.message;
    ASSERT_EQ(result.value->size(), 1u);
    const auto mesh = Tessellator::tessellate(result.value->front().body);
    ASSERT_GT(mesh.triangleCount(), 0u);
    EXPECT_NEAR(mesh.bounds.minPt.z, 0, 1e-5);
    EXPECT_NEAR(mesh.bounds.size().x, 30, 1e-4);

    // For a 42.4 mm main diagonal the cutoff is 21.2 mm. Two 16 mm
    // axis gaps together exceed it, while one 20 mm gap does not.
    EXPECT_EQ(read(housing + ring(2, 1, -16, 32)).topLevelCurveCount, 18u);
    EXPECT_EQ(read(housing + ring(2, 1, -20)).topLevelCurveCount, 20u);
    EXPECT_EQ(read(housing + ring(2, 3, -57.8)).topLevelCurveCount, 20u); // large island
    EXPECT_EQ(read(housing + ring(1, 1, -57.8)).topLevelCurveCount, 19u); // sparse part
    EXPECT_EQ(read(housing + ring(3, 1, -57.8)).topLevelCurveCount, 21u); // below 90%
    EXPECT_EQ(read(ring(45, 15, 0) + ring(4, 1, -57.8)).topLevelCurveCount, 45u);
    EXPECT_EQ(read(ring(45, 15, 0) + ring(5, 1, -57.8)).topLevelCurveCount, 50u);
    EXPECT_EQ(read(ring(18, 5, 0) + ring(2, .5, -12)).topLevelCurveCount, 20u);
    EXPECT_EQ(read(ring(18, 1.5, 0) + ring(2, .1, -57.8)).topLevelCurveCount, 20u);
}

TEST(BusinessScenarios, CreoCgfCliffSensorHousingExcludesRemoteDatumDisk) {
    const auto file = QStringLiteral("/Users/ruzhehao/Documents/YG2601项目图纸/2026-12-30/"
                                     "01_3D_Creo整机最新模型_20261229/05_c013_housing_with_four_snap_.prt.2");
    if (!QFileInfo::exists(file)) GTEST_SKIP() << "Optional cliff sensor housing unavailable";
    const auto summary = creo_detail::inspectCreoCgfSummary(file.toStdString());
    ASSERT_GT(summary.topLevelCurveCount, 100u);
    EXPECT_GT(summary.boundsMm.minPt.z, -20);
    EXPECT_LT(summary.boundsMm.diagonal(), 55);
    const auto result = creo_detail::reconstructCreoCgfPart(file.toStdString(), "sensor");
    ASSERT_TRUE(result.ok()) << result.message;
    ASSERT_EQ(result.value->size(), 1u);
    const auto mesh = Tessellator::tessellate(result.value->front().body);
    ASSERT_GT(mesh.triangleCount(), 100u);
    EXPECT_GT(mesh.bounds.minPt.z, -20);
    EXPECT_GT(mesh.bounds.diagonal(), 10);
    EXPECT_LT(mesh.bounds.diagonal(), 55);
}

TEST(BusinessScenarios, CreoCgfDomeLeavesBothOffsetBoreRimsOpen) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    QByteArray curves;
    auto ring = [&](double x, double z, double radius) {
        curves += cgfCurve(1, cgfScalars({x, 0, z, radius, 0, 0, 0, radius, 0}));
    };
    // No common plane between the outer rim and the two ends of the bore.
    for (double z : {0., -.002}) {
        ring(0, z, .100);
        ring(.04, z + .006, .012);
    }
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(QDir(dir.path()), {{"cover.prt.1", cgfPart(storedGzip(curves))}}));
    auto result = creo_detail::reconstructCreoCgfPart(dir.filePath("cover.prt.1").toStdString(), "cover");
    ASSERT_TRUE(result.ok()) << result.message;
    ASSERT_EQ(result.value->size(), 1u);
    const auto& body = result.value->front().body;
    const auto mesh = Tessellator::tessellate(body);
    auto ray = [&](double x, double z, double dz) {
        return Tessellator::pickBody(1, "cover", body, mesh, {{x, 0, z}, {0, 0, dz}}, .01, true, false, false);
    };
    EXPECT_TRUE(ray(40, 12, -1).empty());
    const auto top = ray(20, 12, -1), bottom = ray(20, -12, 1);
    ASSERT_FALSE(top.empty());
    ASSERT_FALSE(bottom.empty());
    EXPECT_GT(top.front().hitPoint.z, 0);
    EXPECT_LT(top.front().hitPoint.z, 6);
    EXPECT_NEAR(top.front().hitPoint.z - bottom.front().hitPoint.z, 2, .05);
}

QByteArray cgfBoxPart(Vec3 originMm, Vec3 sizeMm) {
    const Vec3 size = sizeMm / 1000;
    const std::array<double Vec3::*, 3> axes{&Vec3::x, &Vec3::y, &Vec3::z};
    QByteArray curves;
    for (int axis = 0; axis < 3; ++axis) {
        for (int corner = 0; corner < 4; ++corner) {
            Vec3 p = originMm / 1000, d;
            const auto u = axes[(axis + 1) % 3], v = axes[(axis + 2) % 3];
            d.*axes[axis] = size.*axes[axis];
            if (corner & 1) p.*u += size.*u;
            if (corner & 2) p.*v += size.*v;
            curves += cgfCurve(5, cgfScalars({p.x, p.y, p.z, d.x, d.y, d.z}));
        }
    }
    return cgfPart(storedGzip(curves));
}

TEST(BusinessScenarios, CreoCgfKeepsSubMillimeterWallsInTheOriginalFrame) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto mark = cgfBoxPart({-1, 2, 3}, {.01, .01, .01});
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(QDir(dir.path()), {{"mark.prt.1", mark}}));
    auto result = creo_detail::reconstructCreoCgfPart(dir.filePath("mark.prt.1").toStdString(), "mark");
    ASSERT_TRUE(result.ok()) << result.message;
    ASSERT_EQ(result.value->size(), 1u);
    const auto& body = result.value->front().body;
    EXPECT_NEAR((body.boundingBox().minPt - Vec3{-1, 2, 3}).length(), 0, 1e-5);
    EXPECT_EQ(Tessellator::tessellate(body).triangleCount(), 12u);
}

TEST(BusinessScenarios, CreoCgfReplacesValidSolidWithSignFlippedExtrusionCap) {
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto cfg = localCreoFixtureConfig(dir);
    const QDir project(dir.filePath("project"));
    const Vec3 corner{0, -15.96, 0}, size{12, .10, 8};
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {{"label.prt.1", cgfBoxPart(corner, size)}}));
    const auto scan = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    ASSERT_EQ(scan.value->latestModels.size(), 1u);
    const auto& model = scan.value->latestModels.front();
    auto cgf = creo_detail::inspectCreoCgfSummary(model.absolutePath);
    ASSERT_EQ(cgf.topLevelCurveCount, 12u);
    ASSERT_NEAR((cgf.boundsMm.size() - size).length(), 0, 1e-6);

    // Inverting the second Y cap from -15.86 to +15.86 gives a valid
    // 31.82 mm brick. The correct mesh cannot cover 80% of that diagonal.
    const auto brick = ModelingOps::makeBlock(corner, size.x, 31.82, size.z);
    ASSERT_TRUE(brick.ok());
    ASSERT_TRUE(brick.value->isValidSolid());
    ASSERT_LT(cgf.boundsMm.diagonal(), .80 * brick.value->boundingBox().diagonal());
    const std::vector<ImportedStepItem> items{{"Label", *brick.value}};
    EXPECT_TRUE(creo_detail::needsCreoCgfUpgrade(model, items, cgf));
    cgf.topLevelCurveCount = 11;
    EXPECT_FALSE(creo_detail::needsCreoCgfUpgrade(model, items, cgf));

    ASSERT_EQ(CadExchange::exportStep(dir.filePath("label.prt.1.step").toStdString(), items), ErrorCode::Ok);
    for (const bool warm : {false, true}) {
        const auto opened = importCreoDirectly(*scan.value, "label.prt", cfg);
        ASSERT_TRUE(opened.ok()) << opened.message;
        EXPECT_EQ(opened.value->fromCache, warm);
        const auto& result = opened.value->hierarchy.flatItems;
        ASSERT_EQ(result.size(), 1u);
        ASSERT_TRUE(result.front().body.isTriangulationOnlyMesh());
        const auto mesh = Tessellator::tessellate(result.front().body);
        ASSERT_GT(mesh.triangleCount(), 0u);
        EXPECT_NEAR((mesh.bounds.size() - size).length(), 0, 1e-4);
        EXPECT_NEAR(mesh.bounds.minPt.y, -15.96, 1e-4);
        EXPECT_NEAR(mesh.bounds.maxPt.y, -15.86, 1e-4);
    }
    EXPECT_EQ(creoFixtureCalls(dir), "convert label.prt.1\n");
}

TEST(BusinessScenarios, CreoCgfSharedExtrusionRepairUpdatesBothAssemblyManifests) {
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto cfg = localCreoFixtureConfig(dir);
    const QDir project(dir.filePath("project"));
    const Vec3 corner{0, -15.96, 0};
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {
        {"label.prt.1", cgfBoxPart(corner, {12, .10, 8})},
        {"total.asm.1", nativeCreoTable({{"LABEL"}})},
        {"display.asm.1", nativeCreoTable({{"LABEL"}, {"MISSING"}})}
    }));
    const auto scan = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    const creo_detail::CreoModelIndex index(*scan.value);
    const auto* model = index.find("label.prt");
    ASSERT_NE(model, nullptr);
    const auto parts = dir.filePath("cache/parts");
    ASSERT_TRUE(QDir().mkpath(parts));
    const auto brick = ModelingOps::makeBlock(corner, 12, 31.82, 8);
    ASSERT_TRUE(brick.ok());
    creo_detail::LocalPart cached;
    cached.cacheBase = creo_detail::partCacheBase(parts, findLocalCadmpegExecutable(cfg.localCadmpegPath),
                                                  *model, nullptr);
    cached.items = {{"Label", *brick.value}};
    const std::string retained = "label.prt 未能补全曲面，已保留原始 B-Rep。";
    cached.warnings = {retained};
    // Create two manifests pointing to the same pre-repair geometry, then
    // exercise a single revision change shared by both roots.
    cached.cgfRevision = creo_detail::currentCgfRevision;
    ASSERT_TRUE(creo_detail::writePartCache(cached));
    for (const auto root : {"total.asm", "display.asm"}) {
        const auto initial = importCreoDirectly(*scan.value, root, cfg);
        ASSERT_TRUE(initial.ok()) << initial.message;
        EXPECT_FALSE(initial.value->fromCache);
    }
    cached.cgfRevision = 2;
    ASSERT_TRUE(creo_detail::writePartCache(cached));
    for (const auto root : {"total.asm", "display.asm"}) {
        const auto opened = importCreoDirectly(*scan.value, root, cfg);
        ASSERT_TRUE(opened.ok()) << opened.message;
        EXPECT_TRUE(opened.value->fromCache);
        const auto& warnings = opened.value->warnings;
        EXPECT_EQ(std::count(warnings.begin(), warnings.end(), retained), 0);
        EXPECT_EQ(std::count_if(warnings.begin(), warnings.end(), [](const auto& warning) {
            return warning.starts_with("label.prt 原始 B-Rep 超出 Creo 几何范围");
        }), 1);
        if (std::string_view(root) == "display.asm")
            EXPECT_EQ(std::count(warnings.begin(), warnings.end(), "display.asm 缺少组件 MISSING"), 1);
        const auto& partsNow = opened.value->hierarchy.uniqueParts;
        ASSERT_EQ(partsNow.size(), 1u);
        ASSERT_EQ(partsNow.front()->activeBodies().size(), 1u);
        EXPECT_NEAR(partsNow.front()->activeBodies().front().mesh.bounds.size().y, .10, 1e-4);
    }
    EXPECT_TRUE(creoFixtureCalls(dir).isEmpty());
}

TEST(BusinessScenarios, CreoCgfUpgradeUsesPlacedBoundsAndCountsMissingFaces) {
    using creo_detail::needsCreoCgfUpgrade;
    CreoModelEntry model;
    model.kind = CreoFileKind::Part;
    creo_detail::CreoCgfSummary summary{true, 20, {{0, 0, 0}, {100, 10, 2}}};
    const auto block = ModelingOps::makeBlock({}, 10, 10, 2);
    ASSERT_TRUE(block.ok());
    const ImportedStepItem left{"Left", *block.value};
    auto right = left;
    right.placement = RigidTransform::translation({90, 0, 0});
    EXPECT_TRUE(needsCreoCgfUpgrade(model, {}, summary));
    EXPECT_TRUE(needsCreoCgfUpgrade(model, {left}, summary));
    EXPECT_FALSE(needsCreoCgfUpgrade(model, {left, right}, summary));
    summary.topLevelCurveCount = 19;
    EXPECT_FALSE(needsCreoCgfUpgrade(model, {left}, summary));

    const gp_Pln plane(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
    const ImportedStepItem skin{"Skin", BrepBody(BRepBuilderAPI_MakeFace(plane, 0, 100, 0, 10).Face())};
    summary.topLevelCurveCount = 99;
    EXPECT_TRUE(needsCreoCgfUpgrade(model, {skin}, summary));
    summary.topLevelCurveCount = 100;
    EXPECT_TRUE(needsCreoCgfUpgrade(model, {skin}, summary));
    EXPECT_FALSE(needsCreoCgfUpgrade(model, {skin, left}, summary));
    summary.topLevelCurveCount = 200;
    EXPECT_TRUE(needsCreoCgfUpgrade(model, {skin}, summary));
    EXPECT_FALSE(needsCreoCgfUpgrade(model, {skin, left}, summary));
    model.kind = CreoFileKind::Assembly;
    EXPECT_FALSE(needsCreoCgfUpgrade(model, {}, summary));
}

TEST(BusinessScenarios, CreoCgfClipsPlacedCarrierFacesWithAbsoluteAndRelativePadding) {
    const gp_Pln plane(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
    BRep_Builder builder;
    TopoDS_Compound sheet;
    builder.MakeCompound(sheet);
    builder.Add(sheet, BRepBuilderAPI_MakeFace(plane, 0, 40, 0, 20).Face());
    builder.Add(sheet, BRepBuilderAPI_MakeFace(plane, 0, 265, 0, 5).Face());
    const auto block = ModelingOps::makeBlock({}, 265, 5, 1);
    ASSERT_TRUE(block.ok());
    const ImportedStepItem panel{"Panel", BrepBody(sheet), {}, false, RigidTransform::translation({0, 0, 11.9})};
    auto below = panel;
    below.placement = RigidTransform::translation({0, 0, 7.9});
    std::vector<ImportedStepItem> items{panel, below, {"Solid", *block.value}};
    std::vector<std::string> warnings;
    creo_detail::CreoCgfSummary cgf{true, 4, {{0, 0, 10}, {40, 20, 10}}};
    creo_detail::sanitizeDecodedCreoItems(items, "panel.prt", warnings, &cgf);
    ASSERT_EQ(items.size(), 2u);
    EXPECT_EQ(items[0].body.faceCount(), 1);
    EXPECT_NEAR(items[0].body.boundingBox().size().x, 40, 1e-4);
    EXPECT_TRUE(items[1].body.isValidSolid());
    EXPECT_EQ(warnings, (std::vector<std::string>{"panel.prt 已自动剔除 3 个越界未裁剪构造面。"}));

    // On the 200 mm axis, a 5 mm return lip fits the 6 mm allowance.
    // The same protrusion in the thin direction exceeds its 2 mm margin.
    cgf.boundsMm.maxPt.x = 200;
    items = {panel, panel, panel};
    items[0].placement = RigidTransform::translation({165, 0, 10});
    items[1].placement = RigidTransform::translation({167, 0, 10});
    items[2].placement = RigidTransform::translation({0, 0, 15});
    warnings.clear();
    creo_detail::sanitizeDecodedCreoItems(items, "panel.prt", warnings, &cgf);
    ASSERT_EQ(items.size(), 1u);
    EXPECT_EQ(items[0].body.faceCount(), 1);
    EXPECT_EQ(items[0].placement.trans.x, 165);
    EXPECT_EQ(warnings, (std::vector<std::string>{"panel.prt 已自动剔除 5 个越界未裁剪构造面。"}));
}

TEST(BusinessScenarios, CreoCgfUpgradesShellsWithFourCurvesRegardlessOfFreeEdges) {
    using creo_detail::needsCreoCgfUpgrade;
    CreoModelEntry model;
    model.kind = CreoFileKind::Part;
    creo_detail::CreoCgfSummary cgf{true, 4, {{0, 0, 0}, {100, 10, 2}}};
    const ImportedStepItem shell{"Shell", BrepBody(BRepPrimAPI_MakeBox(100, 10, 2).Shell())};
    ASSERT_EQ(shell.body.solidCount(), 0);
    ASSERT_GT(shell.body.edgeCount(), 0);
    for (int i = 1; i <= shell.body.edgeCount(); ++i)
        ASSERT_EQ(shell.body.adjacentFaceCountForEdge(i), 2);
    EXPECT_TRUE(needsCreoCgfUpgrade(model, {shell}, cgf));
    const ImportedStepItem solid{"Solid", BrepBody(BRepPrimAPI_MakeBox(100, 10, 2).Shape())};
    ASSERT_EQ(solid.body.solidCount(), 1);
    EXPECT_FALSE(needsCreoCgfUpgrade(model, {shell, solid}, cgf));
    cgf.topLevelCurveCount = 3;
    EXPECT_FALSE(needsCreoCgfUpgrade(model, {shell}, cgf));

    // Retain coverage for fragmented shells with both dense and sparse
    // boundaries. Neither their ratio nor their placement limits repair.
    cgf.topLevelCurveCount = 100;
    std::vector<ImportedStepItem> items(6, shell);
    const gp_Pln plane(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
    const ImportedStepItem patch{"Patch", BrepBody(BRepBuilderAPI_MakeFace(plane, 0, 10, 0, 10).Face())};
    items.insert(items.end(), 7, patch);
    EXPECT_TRUE(needsCreoCgfUpgrade(model, items, cgf));
    items.push_back(patch);
    EXPECT_TRUE(needsCreoCgfUpgrade(model, items, cgf));
    items.insert(items.begin(), 20, shell);
    EXPECT_TRUE(needsCreoCgfUpgrade(model, items, cgf));
    items.back().placement = RigidTransform::translation({45, 0, 0});
    EXPECT_TRUE(needsCreoCgfUpgrade(model, items, cgf));
}

TEST(BusinessScenarios, CreoCgfMigratesRevisionThreeShellOnceWithoutConversion) {
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto cfg = localCreoFixtureConfig(dir);
    const QDir project(dir.filePath("project"));
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {
        {"housing.prt.1", cgfBoxPart({}, {100, 10, 2})},
        {"top.asm.1", nativeCreoTable({{"HOUSING"}})}
    }));
    const auto scan = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    const creo_detail::CreoModelIndex index(*scan.value);
    const auto* model = index.find("housing.prt");
    ASSERT_NE(model, nullptr);
    const auto parts = dir.filePath("cache/parts");
    ASSERT_TRUE(QDir().mkpath(parts));
    creo_detail::LocalPart cached;
    cached.cacheBase = creo_detail::partCacheBase(parts, findLocalCadmpegExecutable(cfg.localCadmpegPath),
                                                  *model, nullptr);
    BRepPrimAPI_MakeBox box(100, 10, 2);
    cached.items = {{"Housing", BrepBody(box.Shell())}};
    cached.cgfRevision = 3;
    ASSERT_TRUE(creo_detail::writePartCache(cached));
    for (const bool warm : {false, true}) {
        const auto opened = importCreoDirectly(*scan.value, "top.asm", cfg);
        ASSERT_TRUE(opened.ok()) << opened.message;
        EXPECT_EQ(opened.value->fromCache, warm);
        ASSERT_TRUE(creo_detail::readPartCache(cached));
        ASSERT_EQ(cached.cgfRevision, creo_detail::currentCgfRevision);
        ASSERT_EQ(cached.items.size(), 1u);
        EXPECT_TRUE(cached.items.front().body.isTriangulationOnlyMesh());
        const auto cgf = creo_detail::inspectCreoCgfSummary(model->absolutePath);
        EXPECT_FALSE(creo_detail::needsCreoCgfUpgrade(*model, cached.items, cgf));
        EXPECT_NEAR((cached.items.front().body.boundingBox().size() - Vec3{100, 10, 2}).length(), 0, 1e-4);
    }
    EXPECT_TRUE(creoFixtureCalls(dir).isEmpty());
}

TEST(BusinessScenarios, CreoCgfKeepsPartialBrepWhenOnlySmallLoopCanBeMeshed) {
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto cfg = localCreoFixtureConfig(dir);
    const QDir project(dir.filePath("project"));
    // Only a 20 mm square closes. Disconnected segments extend the CGF
    // envelope beyond 170 mm and make a 100 mm sheet look incomplete.
    auto curves = cgfCurve(5, cgfScalars({0, 0, 0, .02, 0, 0}))
        + cgfCurve(5, cgfScalars({.02, 0, 0, 0, .02, 0}))
        + cgfCurve(5, cgfScalars({.02, .02, 0, -.02, 0, 0}))
        + cgfCurve(5, cgfScalars({0, .02, 0, 0, -.02, 0}));
    for (int i = 0; i < 16; ++i)
        curves += cgfCurve(5, cgfScalars({.03 + .01 * i, 0, 0, .001, 0, 0}));
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {{"sweep.prt.1", cgfPart(storedGzip(curves))}}));
    const auto rebuilt = creo_detail::reconstructCreoCgfPart(project.filePath("sweep.prt.1").toStdString(), "sweep");
    ASSERT_TRUE(rebuilt.ok()) << rebuilt.message;
    ASSERT_EQ(rebuilt.value->size(), 1u);
    EXPECT_LT(rebuilt.value->front().body.boundingBox().diagonal(), 30);

    const gp_Pln plane(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
    const ImportedStepItem skin{"Skin", BrepBody(BRepBuilderAPI_MakeFace(plane, 0, 100, 0, 20).Face())};
    const ImportedStepItem carrier{"Carrier", BrepBody(BRepBuilderAPI_MakeFace(plane, 0, 265, 0, 5).Face())};
    ASSERT_EQ(CadExchange::exportStep(dir.filePath("sweep.prt.1.step").toStdString(),
                                      {skin, carrier}), ErrorCode::Ok);
    const auto scan = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    for (const bool warm : {false, true}) {
        const auto opened = importCreoDirectly(*scan.value, "sweep.prt", cfg);
        ASSERT_TRUE(opened.ok()) << opened.message;
        EXPECT_EQ(opened.value->fromCache, warm);
        const auto& items = opened.value->hierarchy.flatItems;
        ASSERT_EQ(items.size(), 1u);
        EXPECT_FALSE(items.front().body.isTriangulationOnlyMesh());
        EXPECT_NEAR(items.front().body.boundingBox().size().x, 100, 1e-4);
        const auto& warnings = opened.value->warnings;
        EXPECT_EQ(std::count(warnings.begin(), warnings.end(), "sweep.prt 已自动剔除 1 个越界未裁剪构造面。"), 1);
        EXPECT_EQ(std::count(warnings.begin(), warnings.end(), "sweep.prt 未能补全曲面，已保留原始 B-Rep。"), 1);
    }
    EXPECT_EQ(creoFixtureCalls(dir), "convert sweep.prt.1\n");
    const QDir cache(QString::fromStdString(cfg.cacheDirectory));
    const auto metas = cache.entryList({"*.meta.json"}, QDir::Files);
    ASSERT_EQ(metas.size(), 1);
    QFile meta(cache.filePath(metas.front()));
    ASSERT_TRUE(meta.open(QIODevice::ReadOnly));
    EXPECT_EQ(json::parse(meta.readAll().toStdString()).at("cgfRev").get<int>(), 5);
}

TEST(BusinessScenarios, CreoCgfRevolvesConicalShellAndUpgradesV3PartWithoutConversion) {
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    auto cfg = localCreoFixtureConfig(dir);
    const QDir project(dir.filePath("project"));
    // Four concentric rings in two end planes, no longitudinal seam. Splitting
    // each into six arcs exercises the >=20 curve partial-geometry threshold.
    QByteArray curves;
    constexpr double span = std::numbers::pi / 3;
    for (const double z : {0., .05}) {
        for (const double r : {.120 - .4 * z, .116 - .4 * z}) {
            for (int i = 0; i < 6; ++i)
                curves += cgfCurve(1, cgfScalars({0, 0, z, r, 0, 0, 0, r, 0, i * span, (i + 1) * span}), 8);
        }
    }
    const auto bytes = cgfPart(storedGzip(curves));
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {
        {"shell.prt.2", bytes}, {"robot.asm.1", nativeCreoTable({{"SHELL"}})}
    }));
    const auto scan = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    const auto block = ModelingOps::makeBlock({}, 10, 10, 2);
    ASSERT_TRUE(block.ok());
    ASSERT_EQ(CadExchange::exportStep(dir.filePath("shell.prt.2.step").toStdString(),
                                      {{"Stub", *block.value}}), ErrorCode::Ok);
    const std::string warning = "shell.prt 原始 B-Rep 面片残缺，已由 Creo 内嵌三维边网补全完整曲面。";
    auto checkShell = [](const BrepBody& body) {
        ASSERT_TRUE(body.isTriangulationOnlyMesh());
        EXPECT_NEAR((body.boundingBox().size() - Vec3{240, 240, 50}).length(), 0, 1e-4);
        const auto mesh = Tessellator::tessellate(body);
        // Disconnected end annuli have the right bounds but no sloping walls.
        EXPECT_TRUE(Tessellator::nearestMeshPoint(mesh, {110, 0, 25}, .6).has_value());
        EXPECT_TRUE(Tessellator::nearestMeshPoint(mesh, {106, 0, 25}, .6).has_value());
        EXPECT_TRUE(Tessellator::pickBody(1, "shell", body, mesh, {{0, 0, 60}, {0, 0, -1}},
                                          .01, true, false, false).empty());
    };
    cfg.useLocalCache = false;
    const auto fresh = importCreoDirectly(*scan.value, "shell.prt", cfg);
    ASSERT_TRUE(fresh.ok()) << fresh.message;
    const auto& items = fresh.value->hierarchy.flatItems;
    ASSERT_EQ(items.size(), 1u);
    ASSERT_NO_FATAL_FAILURE(checkShell(items.front().body));
    EXPECT_EQ(std::count(fresh.value->warnings.begin(), fresh.value->warnings.end(), warning), 1);
    EXPECT_EQ(creoFixtureCalls(dir), "convert shell.prt.2\n");

    // Seed the old key independently so a cache-version change cannot silently
    // turn the upgrade into another conversion.
    cfg.useLocalCache = true;
    auto sha = [](const QByteArray& data) {
        return QCryptographicHash::hash(data, QCryptographicHash::Sha256).toHex().toStdString();
    };
    const QDir parts(dir.filePath("cache/parts"));
    ASSERT_TRUE(QDir().mkpath(parts.path()));
    const json fields = {"ruigou-creo-part-v3", findLocalCadmpegExecutable(cfg.localCadmpegPath),
                         "shell.prt", 2, bytes.size(), sha(bytes)};
    creo_detail::LocalPart legacy;
    legacy.cacheBase = parts.filePath(QString::fromStdString(sha(QByteArray::fromStdString(fields.dump()))));
    legacy.cgfRevision = 2;
    legacy.items = {{"Stub", *block.value}};
    legacy.warnings = {"已跳过 shell.prt，未解出实体或曲面。", "keep"};
    ASSERT_TRUE(creo_detail::writePartCache(legacy));
    for (const bool warm : {false, true}) {
        SCOPED_TRACE(warm);
        const auto opened = importCreoDirectly(*scan.value, "robot.asm", cfg);
        ASSERT_TRUE(opened.ok()) << opened.message;
        EXPECT_EQ(opened.value->fromCache, warm);
        const auto& prototypes = opened.value->hierarchy.uniqueParts;
        ASSERT_EQ(prototypes.size(), 1u);
        ASSERT_EQ(prototypes.front()->activeBodies().size(), 1u);
        ASSERT_NO_FATAL_FAILURE(checkShell(prototypes.front()->activeBodies().front().brep));
        const auto& warnings = opened.value->warnings;
        EXPECT_EQ(std::count(warnings.begin(), warnings.end(), warning), 1);
        EXPECT_EQ(std::count(warnings.begin(), warnings.end(), "keep"), 1);
        EXPECT_EQ(std::count(warnings.begin(), warnings.end(), legacy.warnings.front()), 0);
        EXPECT_EQ(creoFixtureCalls(dir), "convert shell.prt.2\n");
    }
    creo_detail::LocalPart saved;
    saved.cacheBase = legacy.cacheBase;
    ASSERT_TRUE(creo_detail::readPartCache(saved));
    EXPECT_EQ(saved.cgfRevision, creo_detail::currentCgfRevision);
    ASSERT_EQ(saved.items.size(), 1u);
    ASSERT_NO_FATAL_FAILURE(checkShell(saved.items.front().body));
    EXPECT_EQ(saved.warnings, (std::vector<std::string>{"keep", warning}));

    // A current revision must not retry CGF on a retained partial prototype.
    // Removing the field simulates pre-revision metadata on a manifest hit.
    legacy.cgfRevision = creo_detail::currentCgfRevision;
    legacy.warnings.clear();
    ASSERT_TRUE(creo_detail::writePartCache(legacy));
    const auto retained = importCreoDirectly(*scan.value, "robot.asm", cfg);
    ASSERT_TRUE(retained.ok()) << retained.message;
    ASSERT_TRUE(retained.value->fromCache);
    const auto& partsNow = retained.value->hierarchy.uniqueParts;
    ASSERT_EQ(partsNow.size(), 1u);
    ASSERT_EQ(partsNow.front()->activeBodies().size(), 1u);
    EXPECT_TRUE(partsNow.front()->activeBodies().front().brep.isValidSolid());

    QFile meta(legacy.cacheBase + ".meta.json");
    ASSERT_TRUE(meta.open(QIODevice::ReadOnly));
    auto old = json::parse(meta.readAll().toStdString());
    meta.close();
    ASSERT_EQ(old.erase("cgfRev"), 1u);
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(parts, {{QFileInfo(meta).fileName().toStdString(),
                                                    QByteArray::fromStdString(old.dump())}}));
    ASSERT_TRUE(creo_detail::readPartCache(saved));
    EXPECT_EQ(saved.cgfRevision, 0);
    const auto migrated = importCreoDirectly(*scan.value, "robot.asm", cfg);
    ASSERT_TRUE(migrated.ok()) << migrated.message;
    EXPECT_TRUE(migrated.value->fromCache);
    ASSERT_TRUE(creo_detail::readPartCache(saved));
    EXPECT_EQ(saved.cgfRevision, creo_detail::currentCgfRevision);
    ASSERT_EQ(saved.items.size(), 1u);
    ASSERT_NO_FATAL_FAILURE(checkShell(saved.items.front().body));
    EXPECT_EQ(creoFixtureCalls(dir), "convert shell.prt.2\n");
}

TEST(BusinessScenarios, CreoCgfMigrationCachesLargeSheetTrianglesAlongsideExactFaces) {
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto cfg = localCreoFixtureConfig(dir);
    const QDir project(dir.filePath("project"));
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {
        {"top.asm.1", nativeCreoTable({{"GRILLE"}, {"GRILLE"}})}, {"grille.prt.1", "#UGC:2 PART\n"}
    }));
    const auto scan = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    const creo_detail::CreoModelIndex index(*scan.value);
    const auto* model = index.find("grille.prt");
    ASSERT_NE(model, nullptr);
    const auto parts = dir.filePath("cache/parts");
    ASSERT_TRUE(QDir().mkpath(parts));
    creo_detail::LocalPart part;
    part.cacheBase = creo_detail::partCacheBase(parts, findLocalCadmpegExecutable(cfg.localCadmpegPath),
                                                *model, nullptr);
    const gp_Pln plane(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1));
    BRep_Builder builder;
    TopoDS_Compound sheet;
    builder.MakeCompound(sheet);
    for (int x = 0; x < 16; ++x)
        for (int y = 0; y < 16; ++y)
            builder.Add(sheet, BRepBuilderAPI_MakeFace(plane, x, x + .8, y, y + .8).Face());
    part.items = {{"Grille", BrepBody(sheet)}};
    ASSERT_TRUE(creo_detail::writePartCache(part));
    for (const bool warm : {false, true}) {
        const auto opened = importCreoDirectly(*scan.value, "top.asm", cfg);
        ASSERT_TRUE(opened.ok()) << opened.message;
        EXPECT_EQ(opened.value->fromCache, warm);
        EXPECT_TRUE(opened.value->warnings.empty());
        const auto& prototypes = opened.value->hierarchy.uniqueParts;
        ASSERT_EQ(prototypes.size(), 1u);
        ASSERT_EQ(prototypes.front()->activeBodies().size(), 1u);
        EXPECT_EQ(prototypes.front()->activeBodies().front().mesh.triangleCount(), 512u);
        ASSERT_TRUE(creo_detail::readPartCache(part));
        EXPECT_EQ(part.cgfRevision, creo_detail::currentCgfRevision);
        ASSERT_EQ(part.items.size(), 1u);
        const auto& body = part.items.front().body;
        ASSERT_EQ(body.faceCount(), 256);
        EXPECT_FALSE(body.isTriangulationOnlyMesh());
        TopLoc_Location loc;
        EXPECT_FALSE(BRep_Tool::Triangulation(body.faceAt(1), loc).IsNull());
    }
    EXPECT_TRUE(creoFixtureCalls(dir).isEmpty());
}

TEST(BusinessScenarios, CreoDenseDisplayMeshStaysTriangulatedAcrossDirectCacheHits) {
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto cfg = localCreoFixtureConfig(dir);
    const QDir project(dir.filePath("project"));
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(project, {{"surface.prt.1", "#UGC:2 PART\n#DispDataTable\n"}}));
    // 2,048 triangles lie above the direct import threshold but below the
    // ordinary STL importer's sewing threshold. Keep all triangles on one face.
    json mesh = {{"kind", "strips"}, {"strips", json::array()}};
    for (int y = 0; y < 32; ++y) {
        auto strip = json::array();
        for (int x = 0; x <= 32; ++x) {
            strip.push_back({x, y + 1, x % 2});
            strip.push_back({x, y, x % 2});
        }
        mesh["strips"].push_back(std::move(strip));
    }
    json dump;
    dump["model"]["tessellations"][0]["mesh"] = std::move(mesh);
    dump["model"]["appearances"][0]["color"] = {0.8, 0.6, 0.2};
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(QDir(dir.path()), {
        {"surface.prt.1.step", "ISO-10303-21;\nDATA;\n#1=PLANE('carrier',#2);\nENDSEC;\nEND-ISO-10303-21;"},
        {"surface.prt.1.cadir.json", QByteArray::fromStdString(dump.dump())}
    }));
    const auto scan = scanCreoPath(project.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    for (const bool warm : {false, true}) {
        const auto opened = importCreoDirectly(*scan.value, "surface.prt", cfg);
        ASSERT_TRUE(opened.ok()) << opened.message;
        EXPECT_EQ(opened.value->fromCache, warm);
        EXPECT_FALSE(opened.value->warnings.empty());
        const auto& items = opened.value->hierarchy.flatItems;
        ASSERT_EQ(items.size(), 1u);
        EXPECT_TRUE(items.front().hasColor);
        expectRgb(items.front().color, {0.8f, 0.6f, 0.2f}, 1e-5);
        const auto& body = items.front().body;
        ASSERT_TRUE(body.isTriangulationOnlyMesh());
        EXPECT_EQ(body.faceCount(), 1);
        EXPECT_EQ(Tessellator::tessellate(body).triangleCount(), 2048u);
    }
    EXPECT_EQ(creoFixtureCalls(dir), "convert surface.prt.1\ndump surface.prt.1\n");
    const QDir cache(QString::fromStdString(cfg.cacheDirectory));
    EXPECT_EQ(cache.entryList({"*.brep"}, QDir::Files).size(), 1);
    EXPECT_TRUE(cache.entryList({"*.step"}, QDir::Files).isEmpty());
    const auto exported = translateCreoToCachedStep(*scan.value, "surface.prt", cfg);
    ASSERT_TRUE(exported.ok()) << exported.message;
    EXPECT_TRUE(exported.value->fromCache);
    QFile step(QString::fromStdString(exported.value->stepFilePath));
    ASSERT_TRUE(step.open(QIODevice::ReadOnly));
    EXPECT_EQ(step.readAll().count("ADVANCED_FACE"), 2048);
    step.close();
    EXPECT_EQ(creoFixtureCalls(dir), "convert surface.prt.1\ndump surface.prt.1\n");
    EXPECT_EQ(inspectCreoStepCache(cfg.cacheDirectory).first, 1);
    EXPECT_EQ(clearCreoStepCache(cfg.cacheDirectory), 1);
    EXPECT_TRUE(cache.entryList({"*.brep", "*.meta.json", "*.warnings.json"}, QDir::Files).isEmpty());
}

TEST(BusinessScenarios, CreoStepCacheCountsProjectsOnceAndPreservesUnrelatedFiles) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    const auto path = dir.path().toStdString();
    const QDir cache(dir.path());
    const std::string a(64, 'a'), b(64, 'b');
    const QByteArray step = "ISO-10303-21;\nEND-ISO-10303-21;";
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(cache, {
        {a + ".step", step}, {b + ".step", step}, {b + ".step.warnings.json", "[]"},
        {"personal.step", step}, {"parts/fixture.brep", "source"}
    }));
    EXPECT_EQ(inspectCreoStepCache(path), std::make_pair(2, std::uint64_t(step.size()) * 2));
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(cache, {
        {a + ".manifest.json", "{}"}, {a + ".warnings.json", "[]"},
        {"parts/" + b + ".brep", "binary"}, {"parts/" + b + ".meta.json", "{}"}
    }));
    EXPECT_EQ(inspectCreoStepCache(path), std::make_pair(2, std::uint64_t(step.size()) * 2 + 10));
    EXPECT_EQ(clearCreoStepCache(path), 2);
    EXPECT_EQ(inspectCreoStepCache(path), std::make_pair(0, std::uint64_t{0}));
    EXPECT_EQ(cache.entryList(QDir::Files), QStringList{"personal.step"});
    EXPECT_EQ(QDir(cache.filePath("parts")).entryList(QDir::Files), QStringList{"fixture.brep"});
}

TEST(BusinessScenarios, LocalCreoCancellationStopsRunningDecoderWithoutCaching) {
    using namespace std::chrono_literals;
    ScopedCreoSettings restore;
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    ASSERT_NO_FATAL_FAILURE(writeCreoFiles(QDir(dir.path()), {{"waiting.pvz.1", "package"}}));
    ASSERT_TRUE(qputenv("RGCAD_TEST_CADMPEG_ROOT", dir.path().toUtf8().toBase64()));
    CreoBridgeConfig cfg;
    cfg.endpointUrl.clear();
    cfg.timeoutSec = 10;
    cfg.localCadmpegPath = QCoreApplication::applicationFilePath().toStdString();
    cfg.cacheDirectory = dir.filePath("cache").toStdString();
    const auto scan = scanCreoPath(dir.path().toStdString());
    ASSERT_TRUE(scan.ok()) << scan.message;
    std::atomic<bool> cancel{false};
    auto result = std::async(std::launch::async, [&] {
        return translateCreoToCachedStep(*scan.value, "waiting.pvz", cfg, &cancel);
    });
    // Wait for the child process itself to announce the conversion, so the
    // cancellation cannot merely short-circuit discovery or cache lookup.
    const auto log = dir.filePath("calls.txt");
    while (!QFileInfo::exists(log) && result.wait_for(10ms) != std::future_status::ready) {}
    cancel.store(true);
    ASSERT_TRUE(QFileInfo::exists(log));
    ASSERT_EQ(result.wait_for(2s), std::future_status::ready);
    const auto response = result.get();
    EXPECT_FALSE(response.ok());
    EXPECT_NE(response.message.find("取消"), std::string::npos);
    EXPECT_EQ(inspectCreoStepCache(cfg.cacheDirectory).first, 0);
}

TEST(BusinessScenarios, ConcaveObjEarClippingAndIgesCafMetadataRoundTrip) {
    QTemporaryDir dir;
    ASSERT_TRUE(dir.isValid());
    QFile obj(dir.filePath("notch.obj"));
    ASSERT_TRUE(obj.open(QIODevice::WriteOnly));
    // Start at (10,0). A fan from (0,0) happens to stay entirely inside this L.
    const QByteArray polygon =
        "v 0 0 0\nv 10 0 0\nv 10 4 0\nv 4 4 0\nv 4 10 0\nv 0 10 0\n"
        "f 2 3 4 5 6 1\n";
    ASSERT_EQ(obj.write(polygon), polygon.size());
    obj.close();
    const auto mesh = CadExchange::importObj(obj.fileName().toStdString());
    ASSERT_TRUE(mesh.ok()) << mesh.message;
    ASSERT_EQ(mesh.value->size(), 1u);
    // Count the two orientations separately so a double-sided import must
    // have 64 mm² on each side and folded triangles cannot cancel out.
    const auto& notch = mesh.value->front().body;
    double front = 0, back = 0;
    for (int i = 1; i <= notch.faceCount(); ++i) {
        GProp_GProps surface;
        BRepGProp::SurfaceProperties(notch.faceAt(i), surface);
        if (notch.inspectFace(i).outwardNormal.z > 0) front += surface.Mass();
        else back += surface.Mass();
    }
    EXPECT_NEAR(std::max(front, back), 64.0, 0.1);
    if (std::min(front, back) > 0) {
        EXPECT_NEAR(std::min(front, back), 64.0, 0.1);
    }

    const auto block = ModelingOps::makeBlock({}, 12, 8, 3);
    ASSERT_TRUE(block.ok()) << block.message;
    ImportedStepItem source;
    source.name = "BRK42";
    source.body = *block.value;
    source.hasColor = true;
    source.color = ColorRgba::fromRgb8(0, 255, 0);
    const auto path = dir.filePath("colored.iges").toStdString();
    std::string error;
    ASSERT_EQ(CadExchange::exportIges(path, {source}, &error), ErrorCode::Ok) << error;
    const auto iges = CadExchange::importIges(path);
    ASSERT_TRUE(iges.ok()) << iges.message;
    ASSERT_EQ(iges.value->size(), 1u);
    const auto& restored = iges.value->front();
    EXPECT_NEAR(AnalysisOps::computeMassProperties(restored.body).volumeMm3, 12 * 8 * 3, 0.01);
    EXPECT_EQ(restored.name, source.name);
    ASSERT_TRUE(restored.hasColor) << iges.message;
    expectRgb(restored.color, source.color, 0.01);
}

TEST(BusinessScenarios, EngineeringSection_OpenCylinderSheetZeroAreaVsHollowPipe16Pi) {
    using std::numbers::pi;
    const auto pipe = hollowTube(20);
    ASSERT_TRUE(pipe.ok()) << pipe.message;
    ASSERT_TRUE(pipe.value->isValidSolid());
    const int outer = findFace(*pipe.value, [](const auto& f) {
        return f.kind == AnalyticSurfaceKind::Cylinder && std::abs(f.radius - 5) < 1e-6;
    });
    ASSERT_GT(outer, 0);
    const BrepBody sheet(pipe.value->faceAt(outer));
    ASSERT_TRUE(sheet.isSheetBody());
    auto plane = CoordinateSystem::worldXY();
    plane.origin.z = 10;
    const auto open = AnalysisOps::computeSectionInertia(sheet, 0, plane);
    ASSERT_TRUE(open.ok()) << open.message;
    EXPECT_GT(open.value->sectionFaceBody.edgeCount(), 0); // A real contour, but no material.
    EXPECT_FALSE(open.value->valid);
    EXPECT_DOUBLE_EQ(open.value->areaMm2, 0.0);

    const auto section = AnalysisOps::computeSectionInertia(*pipe.value, 0, plane);
    ASSERT_TRUE(section.ok()) << section.message;
    ASSERT_TRUE(section.value->valid);
    EXPECT_NEAR(section.value->areaMm2, 16 * pi, 0.02);
    EXPECT_NEAR(section.value->IxxMm4, 136 * pi, 0.5);
    const auto pair = AnalysisOps::computeMultiBodySectionInertia({
        {*pipe.value, RigidTransform::identity()},
        {*pipe.value, RigidTransform::translation({30,0,0})}
    }, plane);
    ASSERT_TRUE(pair.valid);
    EXPECT_NEAR(pair.areaMm2, 32 * pi, 0.02);
    EXPECT_NEAR(pair.centroidWorld.x, 15, 1e-5);
    EXPECT_NEAR(pair.IyyMm4, 2 * (136 + 16 * 15 * 15) * pi, 1.0);
}

TEST(BusinessScenarios, RollingBallThicknessAndGlobalMoldUndercutOcclusion) {
    auto rollingBall = [](const BrepBody& body) {
        auto mesh = Tessellator::tessellate(body);
        return AnalysisOps::computeWallThicknessMap(
            body, mesh, 20, WallThicknessMethod::InscribedRollingBall);
    };
    const auto plate = ModelingOps::makeBlock({}, 100, 80, 2);
    ASSERT_TRUE(plate.ok()) << plate.message;
    ASSERT_TRUE(plate.value->isValidSolid());
    const auto thickness = rollingBall(*plate.value);
    ASSERT_GT(thickness.validSampleCount, 0);
    EXPECT_GT(thickness.coverageRatio, 0.9);
    EXPECT_NEAR(thickness.areaWeightedMean, 2.0, 0.05);

    const auto block = ModelingOps::makeBlock({}, 20, 20, 20);
    ASSERT_TRUE(block.ok()) << block.message;
    const auto corner = ModelingOps::makeBlock({2,-1,2}, 19, 22, 19);
    ASSERT_TRUE(corner.ok()) << corner.message;
    const auto angle = ModelingOps::booleanOp(*block.value, *corner.value, BooleanMode::Subtract);
    ASSERT_TRUE(angle.ok()) << angle.message;
    ASSERT_TRUE(angle.value->isValidSolid());
    const auto junction = rollingBall(*angle.value);
    ASSERT_GT(junction.validSampleCount, 0);
    EXPECT_GT(junction.validAreaMm2, 0);
    EXPECT_TRUE(std::isfinite(junction.areaWeightedMean));
    EXPECT_GT(junction.minValue, 0);
    // The largest ball touches both outside walls and the inside corner.
    // r = sqrt(2) * (2 - r). A normal ray along a leg could instead report 20 mm.
    const double maxDiameter = 4 * std::sqrt(2.0) / (1 + std::sqrt(2.0));
    EXPECT_LE(junction.maxValue, maxDiameter + 0.05);

    auto pullZ = [](const BrepBody& body) {
        auto mesh = Tessellator::tessellate(body);
        return AnalysisOps::analyzeMoldUndercuts(body, mesh, {0,0,1});
    };
    const auto box = pullZ(*block.value);
    EXPECT_NEAR(box.totalEvaluatedAreaMm2, 6 * 20 * 20, 1e-4);
    EXPECT_EQ(box.occludedSampleCount, 0);
    EXPECT_DOUBLE_EQ(box.occludedAreaMm2, 0);
    EXPECT_TRUE(box.undercutFaceIndices.empty());

    const auto blank = ModelingOps::makeBlock({}, 30, 20, 30);
    const auto groove = ModelingOps::makeBlock({-1,-1,10}, 16, 22, 10);
    ASSERT_TRUE(blank.ok() && groove.ok());
    const auto channel = ModelingOps::booleanOp(*blank.value, *groove.value, BooleanMode::Subtract);
    ASSERT_TRUE(channel.ok()) << channel.message;
    ASSERT_TRUE(channel.value->isValidSolid());
    const auto blocked = pullZ(*channel.value);
    EXPECT_GT(blocked.occludedSampleCount, 0);
    EXPECT_GT(blocked.occludedAreaMm2, 50.0);
    EXPECT_FALSE(blocked.undercutFaceIndices.empty());
}

void sendPointer(QWidget& widget, QEvent::Type type, QPoint pos, Qt::MouseButton button,
                 Qt::MouseButtons held, Qt::KeyboardModifiers mods = Qt::NoModifier) {
    QMouseEvent event(type, pos, widget.mapToGlobal(pos), button, held, mods);
    QApplication::sendEvent(&widget, &event);
}

void dragPointer(QWidget& widget, Qt::MouseButton button, Qt::KeyboardModifiers mods, QPoint from, QPoint to) {
    sendPointer(widget, QEvent::MouseButtonPress, from, button, button, mods);
    if (from != to) sendPointer(widget, QEvent::MouseMove, to, Qt::NoButton, button, mods);
    sendPointer(widget, QEvent::MouseButtonRelease, to, button, Qt::NoButton, mods);
}

TEST(BusinessScenarios, AssemblyViewportPicksRevealNestedOccurrenceAndPreserveSubshape) {
    MainWindow window;
    showForCommands(window);
    window.createNewAssemblyTab("Navigation");
    window.switchWorkbench(AppWorkbench::Assemblies);
    auto& doc = window.assyDoc();
    const auto part = boxPart("Bracket", {-12,-8,-2}, {24,16,4});
    const auto other = doc.addComponent(part, "Bracket");
    ASSERT_NE(doc.findComponent(other), nullptr);
    doc.findComponent(other)->visible = false;
    // Enough siblings on each side to exercise centering rather than just selection.
    for (int i = 0; i < 40; ++i) doc.createSubAssemblyNode("Before");
    const auto parent = doc.createSubAssemblyNode("Frame");
    const auto group = doc.createSubAssemblyNode("Mount", parent);
    const auto target = doc.addComponentUnder(group, part, "Bracket", {});
    for (int i = 0; i < 40; ++i) doc.createSubAssemblyNode("After");
    window.refreshAllNavigatorsAndViewport(true);
    QApplication::processEvents();

    auto* tree = window.findChild<QTreeWidget*>("UgAssemblyNavigator");
    auto* tabs = window.findChild<ResourceTabWidget*>();
    auto* viewport = window.viewport3D();
    ASSERT_NE(tree, nullptr);
    ASSERT_NE(tabs, nullptr);
    ASSERT_EQ(viewport->selectionFilter(), SelectionFilterKind::NoFilter);
    viewport->setStandardView({0,0,-1}, {0,1,0});
    viewport->fitViewToScene();
    const auto resetTree = [&] {
        tree->setCurrentItem(tree->topLevelItem(0)->child(0));
        tree->collapseAll();
        tabs->setCurrentIndex(0);
        ASSERT_NE(tabs->currentWidget(), tree->parentWidget());
    };
    const auto expectLocated = [&] {
        QApplication::processEvents();
        ASSERT_EQ(tabs->currentWidget(), tree->parentWidget());
        auto* item = tree->currentItem();
        ASSERT_NE(item, nullptr);
        EXPECT_EQ(item->data(0, Qt::UserRole).toULongLong(), target);
        ASSERT_EQ(tree->selectedItems().size(), 1);
        EXPECT_TRUE(item->isSelected());
        ASSERT_NE(item->parent(), nullptr);
        EXPECT_EQ(item->parent()->data(0, Qt::UserRole).toULongLong(), group);
        for (auto* p = item->parent(); p; p = p->parent()) EXPECT_TRUE(p->isExpanded());
        const auto row = tree->visualItemRect(item);
        EXPECT_TRUE(row.intersects(tree->viewport()->rect()));
        EXPECT_LE(std::abs(row.center().y() - tree->viewport()->rect().center().y()), row.height());
    };

    resetTree();
    const auto center = viewport->rect().center();
    dragPointer(*viewport, Qt::LeftButton, Qt::NoModifier, center, center);
    ASSERT_NO_FATAL_FAILURE(expectLocated());
    ASSERT_EQ(viewport->currentSelection().size(), 1u);
    const auto face = viewport->currentSelection().front();
    EXPECT_EQ(face.componentInstanceTag, target);
    EXPECT_EQ(face.kind, SubshapeKind::Face);
    EXPECT_GT(face.transientIndex, 0);
    EXPECT_TRUE(face.hasExactPickPoint);

    // Repeating the same window emits the batch signal without individual picks.
    for (int repeat = 0; repeat < 2; ++repeat) {
        resetTree();
        dragPointer(*viewport, Qt::LeftButton, Qt::NoModifier,
                    {8, 8}, {viewport->width() - 8, viewport->height() - 8});
        ASSERT_NO_FATAL_FAILURE(expectLocated());
        EXPECT_GT(viewport->currentSelection().size(), 1u);
    }

    window.executeCommand("UG_ANALYZE_MEASURE");
    ASSERT_TRUE(window.blockUiPanel()->isCommandActive());
    resetTree();
    viewport->entityPicked(face, false);
    ASSERT_NO_FATAL_FAILURE(expectLocated());
    window.blockUiPanel()->cancelRequested();

    window.executeCommand("UG_ASSY_MOVE_COMPONENT");
    auto* combo = window.blockUiPanel()->findChild<QComboBox*>("compIdx");
    ASSERT_NE(combo, nullptr);
    combo->setCurrentIndex(0);
    ASSERT_EQ(combo->currentData().toULongLong(), other);
    auto sibling = face;
    sibling.componentInstanceTag = other;
    viewport->boxSelectionCompleted({sibling, face, TopoRef{}}, false);
    EXPECT_EQ(combo->currentData().toULongLong(), target);
    window.blockUiPanel()->cancelRequested();
}

TEST(BusinessScenarios, ModelingPickLocatesFeatureWithoutSwitchingResourceTabs) {
    MainWindow window;
    showForCommands(window);
    window.createNewPartTab("Component");
    const auto feature = addBox(window.partDoc(), "Base", {-12,-8,-2}, {24,16,4});
    window.refreshAllNavigatorsAndViewport(true);
    auto* tree = window.findChild<QTreeWidget*>("UgPartNavigator");
    auto* tabs = window.findChild<ResourceTabWidget*>();
    ASSERT_NE(tree, nullptr);
    ASSERT_NE(tabs, nullptr);
    tree->collapseAll();
    tabs->setCurrentIndex(2);
    TopoRef ref;
    ref.bodyFeatureTag = feature;
    ref.kind = SubshapeKind::Face;
    window.viewport3D()->entityPicked(ref, false);
    EXPECT_EQ(tabs->currentIndex(), 2);
    auto* item = tree->currentItem();
    ASSERT_NE(item, nullptr);
    ASSERT_NE(item->parent(), nullptr);
    EXPECT_TRUE(item->parent()->isExpanded());
    EXPECT_TRUE(item->isSelected());
    EXPECT_EQ(item->data(0, Qt::UserRole).toULongLong(), feature);
}

struct TestTrackpad {
    QPointingDevice device{QStringLiteral("Test trackpad"), 7001, QInputDevice::DeviceType::TouchPad,
                           QPointingDevice::PointerType::Finger,
                           QInputDevice::Capability::Position | QInputDevice::Capability::PixelScroll |
                               QInputDevice::Capability::Rotation, 5, 1};
    const QPoint center{400, 300};

    void gesture(QWidget& widget, Qt::NativeGestureType type, double value) const {
        QNativeGestureEvent event(type, &device, 2, center, center, widget.mapToGlobal(center), value, {});
        QApplication::sendEvent(&widget, &event);
        EXPECT_TRUE(event.isAccepted());
    }

    void scroll(QWidget& widget, Qt::ScrollPhase phase, Qt::KeyboardModifiers mods, QPoint pixels = {}) const {
        QWheelEvent event(center, widget.mapToGlobal(center), pixels, {}, Qt::NoButton, mods, phase,
                          false, Qt::MouseEventNotSynthesized, &device);
        QApplication::sendEvent(&widget, &event);
        EXPECT_TRUE(event.isAccepted());
    }

    void slide(QWidget& widget, Qt::KeyboardModifiers mods, QPoint pixels) const {
        scroll(widget, Qt::ScrollBegin, mods);
        scroll(widget, Qt::ScrollUpdate, mods, pixels);
        scroll(widget, Qt::ScrollEnd, mods);
    }
};

void expectNoBlueDominance(const QImage& frame) {
    ASSERT_FALSE(frame.isNull());
    const auto image = frame.convertToFormat(QImage::Format_RGB32);
    for (int y = 0; y < image.height(); ++y) {
        const auto* row = reinterpret_cast<const QRgb*>(image.constScanLine(y));
        for (int x = 0; x < image.width(); ++x) {
            const auto pixel = row[x];
            if (qBlue(pixel) > std::max(qRed(pixel), qGreen(pixel))) {
                FAIL() << "Blue-dominant pixel at (" << x << ", " << y << ") in "
                       << image.width() << "x" << image.height() << " frame";
            }
        }
    }
}

TEST(BusinessScenarios, CameraFrameTrackballEliminatesTopViewPoleLock) {
    Viewport3D viewport;
    viewport.resize(800, 600);
    viewport.setStandardView({0, 0, -1}, {0, 1, 0});
    dragPointer(viewport, Qt::MiddleButton, Qt::NoModifier, {400, 300}, {480, 300});
    EXPECT_GT(std::abs(viewport.cameraForward().x), 0.25);
    EXPECT_LT(std::abs(viewport.cameraForward().dot(viewport.cameraUp())), 1e-6);
    EXPECT_GT(viewport.cameraUp().y, 0.99);

    const auto forward = viewport.cameraForward();
    const auto target = viewport.cameraTarget();
    viewport.setCurrentSelection({TopoRef{}});
    dragPointer(viewport, Qt::LeftButton, Qt::AltModifier | Qt::ShiftModifier, {400, 300}, {480, 330});
    EXPECT_GT((viewport.cameraTarget() - target).length(), 1e-6);
    EXPECT_EQ((viewport.cameraForward() - forward).lengthSq(), 0.0);
    EXPECT_EQ(viewport.currentSelection().size(), 1u);
    dragPointer(viewport, Qt::LeftButton, Qt::AltModifier, {400, 300}, {320, 300});
    EXPECT_LT((viewport.cameraForward() - Vec3{0, 0, -1}).length(), 1e-6);
    EXPECT_EQ(viewport.currentSelection().size(), 1u);

    const auto beforeZoom = viewport.cameraDistance();
    const auto both = Qt::MiddleButton | Qt::LeftButton;
    sendPointer(viewport, QEvent::MouseButtonPress, {400, 300}, Qt::MiddleButton, Qt::MiddleButton);
    sendPointer(viewport, QEvent::MouseButtonPress, {400, 300}, Qt::LeftButton, both);
    sendPointer(viewport, QEvent::MouseMove, {400, 320}, Qt::NoButton, both);
    const auto afterZoom = viewport.cameraDistance();
    EXPECT_GT(afterZoom, beforeZoom);
    sendPointer(viewport, QEvent::MouseButtonRelease, {400, 320}, Qt::LeftButton, Qt::MiddleButton);
    sendPointer(viewport, QEvent::MouseMove, {400, 350}, Qt::NoButton, Qt::MiddleButton);
    sendPointer(viewport, QEvent::MouseButtonRelease, {400, 350}, Qt::MiddleButton, Qt::NoButton);
    EXPECT_EQ(viewport.cameraDistance(), afterZoom);
    EXPECT_EQ(viewport.currentSelection().size(), 1u);
}

TEST(BusinessScenarios, ScreenNormalRollWorksViaOuterRingModifiersKeyboardAndNativeRotateGesture) {
    TestTrackpad pad;
    Viewport3D viewport;
    viewport.resize(800, 600);
    viewport.show();
    QApplication::processEvents();
    const Vec3 front{0, 1, 0}, up{0, 0, 1};
    viewport.setStandardView(front, up);
    EXPECT_DOUBLE_EQ(viewport.virtualTrackballRadiusPx(), 228.0);
    dragPointer(viewport, Qt::MiddleButton, Qt::NoModifier, {400, 36}, {490, 56});
    EXPECT_LT((viewport.cameraForward() - front).length(), 1e-5);
    EXPECT_LT(viewport.cameraUp().x, -0.15);
    EXPECT_NEAR(viewport.cameraUp().x, -std::sin(std::atan2(90.0, 244.0)), 1e-6);

    viewport.setStandardView(front, up);
    dragPointer(viewport, Qt::MiddleButton, Qt::AltModifier, pad.center, {475, 300});
    EXPECT_LT((viewport.cameraForward() - front).length(), 1e-5);
    EXPECT_LT(viewport.cameraUp().x, -0.3);
    dragPointer(viewport, Qt::LeftButton, Qt::ControlModifier | Qt::AltModifier, pad.center, {325, 300});
    EXPECT_LT((viewport.cameraForward() - front).length(), 1e-5);
    EXPECT_LT((viewport.cameraUp() - up).length(), 1e-6);
    dragPointer(viewport, Qt::MiddleButton, Qt::ControlModifier | Qt::ShiftModifier, pad.center, {475, 300});
    EXPECT_LT((viewport.cameraForward() - front).length(), 1e-5);
    EXPECT_NEAR(viewport.cameraUp().x, -std::sin(75 * 0.008), 1e-6);

    viewport.setStandardView(front, up);
    QKeyEvent right(QEvent::KeyPress, Qt::Key_Right, Qt::AltModifier);
    QApplication::sendEvent(&viewport, &right);
    EXPECT_NEAR(viewport.cameraUp().x, -std::sin(15 * std::numbers::pi / 180), 1e-4);
    QKeyEvent left(QEvent::KeyPress, Qt::Key_Left, Qt::AltModifier | Qt::ShiftModifier);
    QApplication::sendEvent(&viewport, &left);
    EXPECT_LT((viewport.cameraForward() - front).length(), 1e-5);
    EXPECT_NEAR(viewport.cameraUp().x, -std::sin(10 * std::numbers::pi / 180), 1e-4);

    for (const auto theme : {ThemeMode::HorizonLight, ThemeMode::HorizonDark}) {
        SCOPED_TRACE(static_cast<int>(theme));
        viewport.setThemeMode(theme);
        viewport.setStandardView(front, up);
        pad.gesture(viewport, Qt::RotateNativeGesture, 30.0);
        EXPECT_LT((viewport.cameraForward() - front).length(), 1e-5);
        EXPECT_NEAR(viewport.cameraUp().x, 0.5, 1e-6);
        EXPECT_NEAR(viewport.cameraUp().z, 0.866025, 1e-6);
        if (viewport.isValid()) {
            // Sample the bottom of the ring, away from the cube and coordinate axes.
            const auto live = viewport.grabFramebuffer();
            ASSERT_FALSE(live.isNull());
            expectNoBlueDominance(live);
            const int ringY = qRound(live.height() * 0.88);
            int contrast = 0;
            for (int y = ringY - 2; y <= ringY + 2; ++y) {
                const auto guide = live.pixelColor(live.width() / 2, y);
                contrast = std::max(contrast, guide.red() - guide.blue());
            }
            EXPECT_GT(contrast, 40);
            const auto capture = viewport.captureHighResImage(320, 200);
            ASSERT_EQ(capture.size(), QSize(320, 200));
            expectNoBlueDominance(capture);
            const auto background = capture.pixelColor(160, 176);
            EXPECT_LT(background.red() - background.blue(), 20);
        }
    }
}

TEST(BusinessScenarios, MacTrackpadMultiTouchOrbitPanRollZoomMomentumGuardAndDraftingPan) {
    TestTrackpad pad;
    Sketch sketch;
    Viewport3D viewport;
    viewport.resize(800, 600);
    viewport.fitViewToScene();
    viewport.setStandardView({0, 1, 0}, {0, 0, 1});
    const auto initialForward = viewport.cameraForward();
    const auto distance = viewport.cameraDistance();
    pad.scroll(viewport, Qt::ScrollBegin, Qt::NoModifier);
    pad.scroll(viewport, Qt::ScrollUpdate, Qt::NoModifier, {60, -30});
    const auto forward = viewport.cameraForward();
    const auto up = viewport.cameraUp();
    EXPECT_GT((forward - initialForward).length(), 0.1);
    EXPECT_NEAR(forward.dot(up), 0.0, 1e-6);
    pad.scroll(viewport, Qt::ScrollMomentum, Qt::ControlModifier, {0, 80});
    EXPECT_EQ(viewport.cameraDistance(), distance);
    pad.scroll(viewport, Qt::ScrollMomentum, Qt::NoModifier, {0, 80});
    EXPECT_EQ((viewport.cameraForward() - forward).lengthSq(), 0.0);
    pad.scroll(viewport, Qt::ScrollEnd, Qt::NoModifier);

    for (bool ortho : {false, true}) {
        SCOPED_TRACE(ortho);
        viewport.setOrthographicProjection(ortho);
        const auto target = viewport.cameraTarget();
        pad.slide(viewport, Qt::ShiftModifier, {50, 25});
        const auto shift = viewport.cameraTarget() - target;
        EXPECT_LT(shift.dot(forward.cross(up)), 0.0);
        EXPECT_GT(shift.dot(up), 0.0);
        EXPECT_NEAR(shift.dot(forward), 0.0, 1e-6);
        EXPECT_EQ((viewport.cameraForward() - forward).lengthSq(), 0.0);
        EXPECT_EQ((viewport.cameraUp() - up).lengthSq(), 0.0);
    }

    pad.slide(viewport, Qt::AltModifier, {80, 0});
    EXPECT_LT((viewport.cameraForward() - forward).length(), 1e-6);
    EXPECT_NEAR(viewport.cameraUp().dot(forward), 0.0, 1e-6);
    EXPECT_NEAR(viewport.cameraUp().dot(forward.cross(up)), -std::sin(80 * 0.0065), 1e-6);
    EXPECT_EQ(viewport.cameraDistance(), distance);
    pad.slide(viewport, Qt::ControlModifier, {0, 60});
    EXPECT_NEAR(viewport.cameraDistance(), distance * 0.86, 1e-6);
    pad.gesture(viewport, Qt::ZoomNativeGesture, 0.25);
    EXPECT_NEAR(viewport.cameraDistance(), distance * 0.86 / 1.25, 1e-6);
    pad.gesture(viewport, Qt::SmartZoomNativeGesture, 1.0);
    EXPECT_EQ(viewport.cameraDistance(), distance);

    const QPointingDevice mouse(QStringLiteral("Test wheel"), 7002, QInputDevice::DeviceType::Mouse,
                                QPointingDevice::PointerType::Generic, QInputDevice::Capability::Scroll, 1, 3);
    QWheelEvent notch(pad.center, viewport.mapToGlobal(pad.center), {}, {0, 120}, Qt::NoButton,
                      Qt::NoModifier, Qt::NoScrollPhase, false, Qt::MouseEventNotSynthesized, &mouse);
    QApplication::sendEvent(&viewport, &notch);
    EXPECT_NEAR(viewport.cameraDistance(), distance * 0.86, 1e-6);
    EXPECT_LT((viewport.cameraForward() - forward).length(), 1e-6);

    viewport.enterSketchTask(&sketch, 1);
    const auto sketchForward = viewport.cameraForward();
    const auto sketchTarget = viewport.cameraTarget();
    pad.slide(viewport, Qt::NoModifier, {50, 25});
    EXPECT_GT((viewport.cameraTarget() - sketchTarget).length(), 1e-6);
    EXPECT_EQ((viewport.cameraForward() - sketchForward).lengthSq(), 0.0);
    pad.slide(viewport, Qt::AltModifier, {60, -30});
    EXPECT_GT((viewport.cameraForward() - sketchForward).length(), 0.1);
    viewport.exitSketchTask();

    DrawingSheet sheet;
    auto& base = sheet.views.emplace_back();
    base.viewId = 1;
    base.sheetPositionMm = sheet.paperDimensionsMm() * 0.5;
    base.localBounds2D.expand(Vec3{-12, -10, 0});
    base.localBounds2D.expand(Vec3{12, 10, 0});
    DraftingCanvas canvas;
    canvas.resize(800, 600);
    canvas.setSheet(&sheet);
    canvas.show();
    QApplication::processEvents();
    dragPointer(canvas, Qt::LeftButton, Qt::NoModifier, pad.center, pad.center);
    auto* bar = canvas.findChild<QFrame*>(QStringLiteral("DraftingActionBar"));
    ASSERT_NE(bar, nullptr);
    ASSERT_TRUE(bar->isVisible());
    const auto before = bar->pos();
    const int fitPercent = canvas.zoomPercent();
    pad.scroll(canvas, Qt::ScrollBegin, Qt::NoModifier);
    pad.scroll(canvas, Qt::ScrollUpdate, Qt::NoModifier, {40, 20});
    EXPECT_FALSE(bar->isVisible());
    pad.scroll(canvas, Qt::ScrollEnd, Qt::NoModifier);
    EXPECT_TRUE(bar->isVisible());
    EXPECT_EQ(bar->pos(), before + QPoint(40, 20));
    EXPECT_EQ(canvas.zoomPercent(), fitPercent);
    dragPointer(canvas, Qt::LeftButton, Qt::AltModifier, {200, 200}, {160, 180});
    EXPECT_TRUE(bar->isVisible());
    EXPECT_EQ(bar->pos(), before);
    pad.gesture(canvas, Qt::ZoomNativeGesture, 0.25);
    EXPECT_GT(canvas.zoomPercent(), fitPercent);
    pad.gesture(canvas, Qt::SmartZoomNativeGesture, 1.0);
    EXPECT_EQ(canvas.zoomPercent(), fitPercent);
    pad.slide(canvas, Qt::ControlModifier, {0, 60});
    EXPECT_GT(canvas.zoomPercent(), fitPercent);
    const auto afterSlide = canvas.zoomPercent();
    QWheelEvent paperNotch(pad.center, canvas.mapToGlobal(pad.center), {}, {0, 120}, Qt::NoButton,
                           Qt::NoModifier, Qt::NoScrollPhase, false, Qt::MouseEventNotSynthesized, &mouse);
    QApplication::sendEvent(&canvas, &paperNotch);
    EXPECT_GT(canvas.zoomPercent(), afterSlide);
}

TEST(BusinessScenarios, InContextModelingRendersOpaquePeersByDefaultSupportsSeeThruToggleAnd3DPeerSwitch) {
    constexpr auto workName = "YG2601_DOCK_MAIN_HOUSING";
    constexpr auto innerName = "YG2601_DOCK_INNER_INSERT";
    const auto workPart = boxPart(workName, {-40, 15, -30}, {80, 12, 60});
    const auto innerPeer = boxPart(innerName, {-25, -10, -20}, {50, 12, 40});
    ASSERT_NE(workPart->primarySolidBody(), nullptr);
    ASSERT_NE(innerPeer->primarySolidBody(), nullptr);
    const auto workBodyTag = workPart->primarySolidBody()->bodyTag;
    auto props = workPart->layers().objectProps(workBodyTag);
    props.hasCustomColor = true;
    props.color = {0.16f, 0.16f, 0.15f, 1.0f};
    workPart->layers().setObjectProps(workBodyTag, props);

    AssemblyDocument assy;
    const auto workTag = assy.addComponent(workPart, workName);
    const auto innerTag = assy.addComponent(innerPeer, innerName);
    auto* inner = assy.findComponent(innerTag);
    ASSERT_NE(inner, nullptr);
    inner->useOverrideColor = true;
    inner->overrideColor = {0.92f, 0.84f, 0.62f, 1.0f};

    QString prompt;
    std::vector<SafeTag> activations;
    Viewport3D viewport;
    viewport.resize(960, 600);
    viewport.setPartDocument(workPart.get());
    viewport.setContextAssemblyForWorkPart(&assy, workTag);
    viewport.setDatumDisplayVisible(false); // The origin triad projects onto both sample pixels.
    viewport.show();
    QApplication::processEvents();
    viewport.setStandardView({0, 1, 0}, {0, 0, 1});
    viewport.fitViewToScene();
    EXPECT_FALSE(viewport.isContextPeersSeeThru());
    auto* banner = viewport.findChild<InContextBanner*>();
    ASSERT_NE(banner, nullptr);
    ASSERT_TRUE(banner->isVisible());
    auto* toggle = banner->findChild<QPushButton*>(QStringLiteral("InContextSeeThruToggle"));
    ASSERT_NE(toggle, nullptr);
    ASSERT_TRUE(toggle->isVisible());
    EXPECT_FALSE(toggle->isChecked());

    const bool canRender = viewport.isValid();
    int opaqueRed = 0, liveOpaqueRed = 0;
    if (canRender) {
        const auto opaque = viewport.captureHighResImage(320, 240);
        ASSERT_EQ(opaque.size(), QSize(320, 240));
        opaqueRed = qRed(opaque.pixel(160, 120));
        EXPECT_GT(opaqueRed, 150);
        const auto live = viewport.grabFramebuffer();
        ASSERT_FALSE(live.isNull());
        liveOpaqueRed = qRed(live.pixel(live.width() / 2, live.height() / 2));
        EXPECT_GT(liveOpaqueRed, 150);
        expectNoBlueDominance(live);
    }

    const auto click = [](QWidget& widget, QPoint pos) {
        dragPointer(widget, Qt::LeftButton, Qt::NoModifier, pos, pos);
    };
    click(*toggle, toggle->rect().center());
    ASSERT_TRUE(viewport.isContextPeersSeeThru());
    EXPECT_TRUE(banner->isSeeThruChecked());
    if (canRender) {
        const auto seeThru = viewport.captureHighResImage(320, 240);
        ASSERT_EQ(seeThru.size(), QSize(320, 240));
        EXPECT_LT(qRed(seeThru.pixel(160, 120)) + 35, opaqueRed);
        const auto live = viewport.grabFramebuffer();
        ASSERT_FALSE(live.isNull());
        EXPECT_LT(qRed(live.pixel(live.width() / 2, live.height() / 2)) + 35, liveOpaqueRed);
        expectNoBlueDominance(live);
    }

    viewport.setDatumDisplayVisible(true);
    const QPoint center{480, 300};
    click(viewport, center);
    ASSERT_EQ(viewport.currentSelection().size(), 1u);
    EXPECT_EQ(viewport.currentSelection().front().componentInstanceTag, kNullTag);
    EXPECT_EQ(viewport.currentSelection().front().sceneBodyTag, workBodyTag);
    click(*toggle, toggle->rect().center());
    ASSERT_FALSE(viewport.isContextPeersSeeThru());
    EXPECT_FALSE(toggle->isChecked());

    QObject::connect(&viewport, &Viewport3D::statusPromptRequested, &viewport,
                     [&](const QString& text) { prompt = text; });
    QObject::connect(&viewport, &Viewport3D::assemblyComponentDoubleClicked, &viewport,
                     [&](SafeTag tag) { activations.push_back(tag); });
    for (const auto filter : {SelectionFilterKind::NoFilter, SelectionFilterKind::FaceOnly,
                              SelectionFilterKind::SolidBody}) {
        SCOPED_TRACE(static_cast<int>(filter));
        viewport.setSelectionFilter(filter);
        prompt.clear();
        click(viewport, center);
        EXPECT_TRUE(viewport.currentSelection().empty());
        EXPECT_TRUE(prompt.contains(QString::fromLatin1(innerName)));
    }
    EXPECT_TRUE(activations.empty());
    const auto doubleClick = [&](QPoint pos) {
        sendPointer(viewport, QEvent::MouseButtonDblClick, pos, Qt::LeftButton, Qt::LeftButton);
        sendPointer(viewport, QEvent::MouseButtonRelease, pos, Qt::LeftButton, Qt::NoButton);
    };
    doubleClick(center);
    ASSERT_EQ(activations.size(), 1u);
    EXPECT_EQ(activations.front(), innerTag);
    doubleClick({24, 520});
    ASSERT_EQ(activations.size(), 2u);
    EXPECT_EQ(activations.back(), kNullTag);

    viewport.resize(460, 240);
    QApplication::processEvents();
    EXPECT_FALSE(toggle->isVisible());
    viewport.setContextPeersSeeThru(true);
    viewport.resize(960, 600);
    QApplication::processEvents();
    EXPECT_TRUE(toggle->isVisible());
    EXPECT_TRUE(toggle->isChecked());
}

TEST(BusinessScenarios, InContextOrbitAndSectionCapsFollowPeerPlacement) {
    const auto part = boxPart("Plate", {-20, -5, -15}, {40, 10, 30});
    ASSERT_NE(part->primarySolidBody(), nullptr);
    AssemblyDocument assy;
    const auto workPose = RigidTransform::translation({80, 100, 35});
    const auto peerPose = workPose.compose(RigidTransform::translation({0, -25, 0}));
    const auto workTag = assy.addComponent(part, "Rear", workPose);
    const auto peerTag = assy.addComponent(part, "Front", peerPose);
    auto* peer = assy.findComponent(peerTag);
    ASSERT_NE(peer, nullptr);

    Viewport3D viewport;
    viewport.resize(800, 600);
    viewport.setPartDocument(part.get());
    viewport.setContextAssemblyForWorkPart(&assy, workTag);
    viewport.setDatumDisplayVisible(false);
    viewport.show();
    QApplication::processEvents();
    viewport.setStandardView({0, 1, 0}, {0, 0, 1});
    viewport.fitViewToScene();

    // Orbiting about the center ray should leave the front face on that ray.
    const Vec3 pivot{0, -30, 0};
    const auto offset = (viewport.cameraTarget() - pivot).dot(viewport.cameraForward());
    dragPointer(viewport, Qt::MiddleButton, Qt::NoModifier, {400, 300}, {460, 300});
    EXPECT_GT(std::abs(viewport.cameraForward().x), 0.1);
    EXPECT_LT((viewport.cameraTarget() - viewport.cameraForward() * offset - pivot).length(), 1e-4);

    if (!viewport.isValid()) return;
    viewport.setStandardView({0, 1, 0}, {0, 0, 1});
    viewport.fitViewToScene();
    viewport.setOrthographicProjection(true);
    viewport.setRenderStyle(RenderStyleMode::Wireframe);
    viewport.setDynamicSectionEnabled(true);
    viewport.setSectionOffset(25);
    // Only the peer is cut. The central patch excludes all projected box edges.
    const auto patch = [&] { return viewport.captureHighResImage(320, 240).copy(130, 105, 60, 30); };
    const auto hatched = patch();
    ASSERT_FALSE(hatched.isNull());
    peer->transform.trans.x += 100;
    const auto clear = patch();
    ASSERT_FALSE(clear.isNull());
    EXPECT_FALSE(hatched == clear);
    peer->transform = peerPose;
    EXPECT_TRUE(hatched == patch());
}
} // namespace

int main(int argc, char** argv) {
    const auto fixtureRoot = qgetenv("RGCAD_TEST_CADMPEG_ROOT");
    const auto command = argc > 1 ? std::string_view(argv[1]) : std::string_view{};
    if (!fixtureRoot.isEmpty() && (command == "--version" || command == "dump" || command == "convert")) {
        QCoreApplication app(argc, argv);
        return cadmpegFixtureProcess(app.arguments(), QDir(QString::fromUtf8(QByteArray::fromBase64(fixtureRoot))));
    }
    // Suppressed file dialogs write fixed names under QDir::temp(). Give
    // this process a private directory before Qt initializes any widgets.
    QTemporaryDir scratch;
    if (!scratch.isValid()) return 2;
    const auto path = QFile::encodeName(scratch.path());
    qputenv("TMPDIR", path);
    qputenv("TEMP", path);
    qputenv("TMP", path);
    QSurfaceFormat glFmt;
    glFmt.setRenderableType(QSurfaceFormat::OpenGL);
    glFmt.setVersion(3, 3);
    glFmt.setProfile(QSurfaceFormat::CoreProfile);
    glFmt.setDepthBufferSize(24);
    glFmt.setStencilBufferSize(8);
    glFmt.setSamples(4);
    QSurfaceFormat::setDefaultFormat(glFmt);
    QApplication app(argc, argv);
    QCoreApplication::setOrganizationName("RuiGou");
    QCoreApplication::setApplicationName("BusinessAcceptance");
    QStandardPaths::setTestModeEnabled(true);
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, scratch.path());
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
