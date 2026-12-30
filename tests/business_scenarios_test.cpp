#include "ugnx/assembly/assembly_doc.h"
#include "ugnx/core/layer_manager.h"
#include "ugnx/core/material.h"
#include "ugnx/core/standards_db.h"
#include "ugnx/core/workspace_archive.h"
#include "ugnx/drafting/drawing_sheet.h"
#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/kernel/cad_exchange.h"
#include "ugnx/kernel/curve_surface_ops.h"
#include "ugnx/kernel/modeling_ops.h"
#include "ugnx/kernel/sheet_metal_ops.h"
#include "ugnx/kernel/sync_ops.h"
#include "ugnx/kernel/tessellator.h"
#include "ugnx/sketch/sketch_solver.h"
#include "ugnx/ui/main_window.h"
#include "ugnx/ui/measure_controller.h"
#include "ugnx/ui/viewport_hud.h"

#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepGProp.hxx>
#include <BRep_Builder.hxx>
#include <GProp_GProps.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <QApplication>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QFrame>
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
#include <QStandardPaths>
#include <QSurfaceFormat>
#include <QTemporaryDir>
#include <QWheelEvent>
#include <gtest/gtest.h>
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <memory>
#include <numbers>
#include <set>
#include <string>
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
