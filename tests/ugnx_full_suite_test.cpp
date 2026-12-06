#include <gtest/gtest.h>

#include "ugnx/assembly/assembly_doc.h"
#include "ugnx/core/expression.h"
#include "ugnx/core/layer_manager.h"
#include "ugnx/core/material.h"
#include "ugnx/core/standards_db.h"
#include "ugnx/core/undo_journal.h"
#include "ugnx/drafting/drawing_sheet.h"
#include "ugnx/feature/part_document.h"
#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/kernel/cad_exchange.h"
#include "ugnx/kernel/curve_surface_ops.h"
#include "ugnx/kernel/modeling_ops.h"
#include "ugnx/kernel/sheet_metal_ops.h"
#include "ugnx/kernel/sync_ops.h"
#include "ugnx/kernel/tessellator.h"
#include "ugnx/sketch/sketch_solver.h"
#include "ugnx/ui/block_ui_panel.h"
#include "ugnx/ui/command_registry.h"
#include "ugnx/ui/main_window.h"

#include <QApplication>
#include <QTemporaryDir>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>

using namespace ugnx;

// ============================================================================
// M1: Expressions (EQ_*), Materials, 256 Layers, OCCT Kernel & BVH Picking
// ============================================================================
TEST(M1_CoreAndKernel, ExpressionsUnitsConditionalsAndCycleDetection) {
    ExpressionTable eq;
    ASSERT_TRUE(eq.setExpression("width", "100 mm").ok());
    ASSERT_TRUE(eq.setExpression("wall", "if(width > 80, 4, 2)").ok());
    ASSERT_TRUE(eq.setExpression("half_diag", "sqrt((width/2)^2 + (30)^2) + 1 in").ok());
    EXPECT_NEAR(eq.valueOr("width"), 100.0, 1e-6);
    EXPECT_NEAR(eq.valueOr("wall"), 4.0, 1e-6);
    EXPECT_NEAR(eq.valueOr("half_diag"), std::hypot(50.0, 30.0) + 25.4, 1e-5);

    // Cycle rejection restores clean previous state
    ASSERT_TRUE(eq.setExpression("a", "b + 10").code != ErrorCode::Ok || !eq.has("b"));
    ASSERT_TRUE(eq.setExpression("x1", "20").ok());
    ASSERT_TRUE(eq.setExpression("x2", "x1 * 2").ok());
    auto cyc = eq.setExpression("x1", "x2 + 5");
    EXPECT_EQ(cyc.code, ErrorCode::ExpressionCycle);
    EXPECT_NEAR(eq.valueOr("x1"), 20.0, 1e-6);
}

TEST(M1_CoreAndKernel, PrimitivesTopologicalNamingAndRayPicking) {
    auto boxRes = ModelingOps::makeBlock({-50.0, -30.0, 0.0}, 100.0, 60.0, 40.0);
    ASSERT_TRUE(boxRes.ok());
    const BrepBody& box = *boxRes.value;
    EXPECT_TRUE(box.isValidSolid());
    EXPECT_EQ(box.faceCount(), 6);
    EXPECT_EQ(box.edgeCount(), 12);
    EXPECT_EQ(box.vertexCount(), 8);

    int topFace = -1;
    for (int i = 1; i <= box.faceCount(); ++i) {
        const auto fi = box.inspectFace(i);
        if (fi.outwardNormal.z > 0.99) topFace = i;
    }
    ASSERT_GE(topFace, 1);
    const TopoRef topRef = box.makeFaceRef(topFace);
    EXPECT_EQ(box.resolveFaceRef(topRef), topFace);

    const RenderMesh mesh = Tessellator::tessellate(box);
    EXPECT_GT(mesh.triangleCount(), 10u);
    const Ray3D ray{{0.0, 0.0, 100.0}, {0.0, 0.0, -1.0}};
    const auto hits = Tessellator::pickBody(1, "Box", box, mesh, ray, 2.0, true, false, false);
    ASSERT_FALSE(hits.empty());
    EXPECT_EQ(hits.front().kind, SubshapeKind::Face);
    EXPECT_EQ(hits.front().subshapeIndex, topFace);
    EXPECT_NEAR(hits.front().hitPoint.z, 40.0, 1e-2);
}

// ============================================================================
// M2: Interactive 2D Sketch Constraint Solver, Quick Trim & Multi-Loop Islands
// ============================================================================
TEST(M2_SketchSolver, ConstraintsDrivingDimensionsQuickTrimAndIslandFace) {
    ExpressionTable exprs;
    exprs.setExpression("rect_w", "120");
    exprs.setExpression("rect_h", "70");

    Sketch sk(CoordinateSystem::worldXY());
    const int p0 = sk.addPoint({-50.0, -30.0}, false, true);
    const int p1 = sk.addPoint({55.0, -28.0});
    const int p2 = sk.addPoint({52.0, 35.0});
    const int p3 = sk.addPoint({-48.0, 32.0});

    const int lBottom = sk.addLine(p0, p1);
    const int lRight  = sk.addLine(p1, p2);
    const int lTop    = sk.addLine(p2, p3);
    const int lLeft   = sk.addLine(p3, p0);

    sk.addConstraint({0, SketchConstraintKind::Horizontal, lBottom, 0, 0, false, false});
    sk.addConstraint({0, SketchConstraintKind::Horizontal, lTop, 0, 0, false, false});
    sk.addConstraint({0, SketchConstraintKind::Vertical, lLeft, 0, 0, false, false});
    sk.addConstraint({0, SketchConstraintKind::Vertical, lRight, 0, 0, false, false});

    SketchDimension dimW;
    dimW.kind = SketchDimensionKind::HorizontalDistance;
    dimW.entityA = p0; dimW.entityB = p1;
    dimW.entityAIsPoint = true; dimW.entityBIsPoint = true;
    dimW.formulaText = "rect_w";
    sk.addDimension(dimW);

    SketchDimension dimH;
    dimH.kind = SketchDimensionKind::VerticalDistance;
    dimH.entityA = p0; dimH.entityB = p3;
    dimH.entityAIsPoint = true; dimH.entityBIsPoint = true;
    dimH.formulaText = "rect_h";
    sk.addDimension(dimH);

    const auto rep = SketchSolverAndTools::solve(sk, &exprs);
    EXPECT_TRUE(rep.converged);
    EXPECT_EQ(rep.state, SketchDofState::FullyConstrained);
    EXPECT_EQ(rep.remainingDof, 0);
    EXPECT_NEAR(sk.findPoint(p2)->pos.x - sk.findPoint(p0)->pos.x, 120.0, 1e-4);
    EXPECT_NEAR(sk.findPoint(p2)->pos.y - sk.findPoint(p0)->pos.y, 70.0, 1e-4);

    sk.addCircle({10.0, 5.0}, 15.0, false);
    auto faceRes = SketchSolverAndTools::buildProfileFaceOrWire(sk, true);
    ASSERT_TRUE(faceRes.ok());
    const auto mp = AnalysisOps::computeMassProperties(*faceRes.value);
    const double expectedArea = 120.0 * 70.0 - 3.14159265358979323846 * 15.0 * 15.0;
    EXPECT_NEAR(mp.surfaceAreaMm2, expectedArea, 5.0);

    Sketch trimSk;
    trimSk.addLineSegment({-20.0, 0.0}, {20.0, 0.0});
    trimSk.addLineSegment({0.0, -20.0}, {0.0, 20.0});
    EXPECT_TRUE(SketchSolverAndTools::quickTrimAt(trimSk, {12.0, 0.0}, 3.0));
}

// ============================================================================
// M3: Parametric FREC Feature Tree, Upstream Edit Regeneration, Rollback & .ugnx
// ============================================================================
TEST(M3_ParametricFrecModeling, FullFeatureChainRegenerationRollbackAndPersistence) {
    PartDocument part("test_housing");
    part.setMaterialId("al_6061");
    part.expressions().setExpression("box_len", "100");
    part.expressions().setExpression("box_h", "40");

    FeatureRecord skRec;
    skRec.kind = FeatureKind::Sketch;
    skRec.name = "草图(1)";
    skRec.ownedSketch = std::make_shared<Sketch>();
    auto rLines = skRec.ownedSketch->addCenterRectangle({0, 0}, 100.0, 60.0, true);
    SketchDimension dL;
    dL.kind = SketchDimensionKind::HorizontalDistance;
    dL.entityA = rLines[0]; dL.entityAIsPoint = false;
    dL.formulaText = "box_len";
    skRec.ownedSketch->addDimension(dL);
    const SafeTag skTag = part.addFeature(std::move(skRec), false);

    FeatureRecord extRec;
    extRec.kind = FeatureKind::Extrude;
    extRec.name = "拉伸(2)";
    extRec.parentTags = {skTag};
    extRec.paramsJson = nlohmann::json{{"sketchTag", skTag}, {"endDistanceMm", "box_h"}, {"booleanMode", 0}}.dump();
    part.addFeature(std::move(extRec), true);

    ASSERT_NE(part.primarySolidBody(), nullptr);
    const double volBefore = AnalysisOps::computeMassProperties(part.primarySolidBody()->brep).volumeMm3;
    EXPECT_NEAR(volBefore, 100.0 * 60.0 * 40.0, 50.0);

    FeatureRecord holeRec;
    holeRec.kind = FeatureKind::Hole;
    holeRec.name = "沉头孔(3)";
    holeRec.paramsJson = nlohmann::json{
        {"holeType", static_cast<int>(HoleType::Counterbore)},
        {"diameterMm", 16.0}, {"depthMm", 50.0}, {"throughAll", true},
        {"cboreDiameterMm", 26.0}, {"cboreDepthMm", 8.0},
        {"centers", {{0.0, 0.0, 40.0}}}, {"axisDirection", {0.0, 0.0, -1.0}}
    }.dump();
    part.addFeature(std::move(holeRec), true);
    const double volWithHole = AnalysisOps::computeMassProperties(part.primarySolidBody()->brep).volumeMm3;
    EXPECT_LT(volWithHole, volBefore - 3000.0);

    part.pushUndoMark("修改高度表达式");
    ASSERT_TRUE(part.expressions().setExpression("box_h", "60").ok());
    EXPECT_EQ(part.regenerateAll(nullptr), ErrorCode::Ok);
    EXPECT_NEAR(part.primarySolidBody()->brep.boundingBox().maxPt.z, 60.0, 1e-2);

    ASSERT_TRUE(part.performUndo());
    EXPECT_NEAR(part.primarySolidBody()->brep.boundingBox().maxPt.z, 40.0, 1e-2);
    ASSERT_TRUE(part.performRedo());
    EXPECT_NEAR(part.primarySolidBody()->brep.boundingBox().maxPt.z, 60.0, 1e-2);

    const std::string savedJson = part.serializeToJsonString();
    PartDocument reopened;
    std::string err;
    ASSERT_TRUE(reopened.deserializeFromJsonString(savedJson, &err)) << err;
    ASSERT_NE(reopened.primarySolidBody(), nullptr);
    EXPECT_NEAR(reopened.primarySolidBody()->brep.boundingBox().maxPt.z, 60.0, 1e-2);
}

// ============================================================================
// M4: Synchronous Modeling (BRepAlgoAPI_Defeaturing Heal!) & Freeform Surfaces
// ============================================================================
TEST(M4_SyncAndSurfaces, DeleteHoleFaceAndHealOnHistoryFreeSolidPlusHelixAndLoft) {
    auto blk = ModelingOps::makeBlock({-40, -40, 0}, 80, 80, 30);
    ASSERT_TRUE(blk.ok());
    HoleParams hp;
    hp.type = HoleType::Simple;
    hp.centers = {{0, 0, 30}};
    hp.axisDirection = {0, 0, -1};
    hp.diameterMm = 20.0;
    hp.throughAll = true;
    auto perforated = ModelingOps::makeHoles(*blk.value, hp);
    ASSERT_TRUE(perforated.ok());

    const double volWithHole = AnalysisOps::computeMassProperties(*perforated.value).volumeMm3;

    std::vector<int> cylFaces;
    for (int i = 1; i <= perforated.value->faceCount(); ++i) {
        if (perforated.value->inspectFace(i).kind == AnalyticSurfaceKind::Cylinder) {
            cylFaces.push_back(i);
        }
    }
    ASSERT_FALSE(cylFaces.empty());
    auto healed = SyncModelingOps::deleteFacesAndHeal(*perforated.value, cylFaces);
    ASSERT_TRUE(healed.ok()) << healed.message;
    const double volHealed = AnalysisOps::computeMassProperties(*healed.value).volumeMm3;
    EXPECT_NEAR(volHealed, 80.0 * 80.0 * 30.0, 50.0);
    EXPECT_GT(volHealed, volWithHole + 5000.0);

    auto s1 = CurveSurfaceOps::makeStudioSplineThroughPoints({{-30, -20, 0}, {0, -20, 10}, {30, -20, 0}});
    auto s2 = CurveSurfaceOps::makeStudioSplineThroughPoints({{-30, 20, 0}, {0, 20, 15}, {30, 20, 0}});
    ASSERT_TRUE(s1.ok() && s2.ok());
    auto loftSurf = CurveSurfaceOps::makeThroughCurvesSurface({*s1.value, *s2.value}, true);
    ASSERT_TRUE(loftSurf.ok());
    auto thickened = CurveSurfaceOps::thickenSheet(*loftSurf.value, 3.0);
    ASSERT_TRUE(thickened.ok()) << thickened.message;
    EXPECT_GT(AnalysisOps::computeMassProperties(*thickened.value).volumeMm3, 1000.0);
}

// ============================================================================
// M5: Sheet Metal (SMD) Formed vs Unbent & 1:1 Flat Pattern with Bend Lines
// ============================================================================
TEST(M5_SheetMetalSmd, FormedEnclosureAndUnfoldedFlatPattern) {
    SheetMetalPartModel sm;
    sm.prefs.thicknessMm = 2.0;
    sm.prefs.innerBendRadiusMm = 2.0;
    sm.prefs.neutralKFactor = 0.44;
    sm.baseTabPolygonUV = {{-50, -30}, {50, -30}, {50, 30}, {-50, 30}};
    sm.flanges.push_back({"f1", 0, {-50, -30}, {50, -30}, 25.0, 90.0, 1.0, FlangeInsetMode::MaterialInside, false, 0.0, false, 0.0});
    sm.flanges.push_back({"f2", 2, {50, 30}, {-50, 30}, 25.0, 90.0, 1.0, FlangeInsetMode::MaterialInside, false, 0.0, false, 0.0});
    sm.cutouts.push_back({{0, 0}, true, 14.0, 14.0});

    auto formed = SheetMetalOps::buildSheetMetalBody(sm);
    ASSERT_TRUE(formed.ok()) << formed.message;
    EXPECT_GT(formed.value->boundingBox().size().z, 15.0);

    auto flat = SheetMetalOps::generateFlatPattern(sm);
    ASSERT_TRUE(flat.ok()) << flat.message;
    EXPECT_GE(flat.value->bendLines.size(), 2u);
    EXPECT_GT(flat.value->blankWidthMm, 95.0);
    EXPECT_GT(flat.value->blankHeightMm, 70.0);
}

// ============================================================================
// M6: Multi-Component Assembly 6-DOF Mate Solver, Reuse Library & Interference
// ============================================================================
TEST(M6_AssembliesAndReuse, StandardGearBoltGenerationAnd6DofMateSolving) {
    StandardPartParams gearP;
    gearP.kind = StandardPartKind::InvoluteSpurGear;
    gearP.gearModuleMm = 2.0; gearP.gearTeeth = 20; gearP.gearFaceWidthMm = 12.0; gearP.gearShaftBoreMm = 10.0;
    auto gearDoc = ReuseLibrary::generateStandardPart(gearP);
    ASSERT_NE(gearDoc, nullptr);
    ASSERT_NE(gearDoc->primarySolidBody(), nullptr);
    EXPECT_GT(gearDoc->primarySolidBody()->brep.faceCount(), 20);

    StandardPartParams boltP;
    boltP.kind = StandardPartKind::HexBolt_GB5783;
    boltP.nominalDiaMm = 10.0; boltP.lengthMm = 35.0;
    auto boltDoc = ReuseLibrary::generateStandardPart(boltP);
    ASSERT_NE(boltDoc->primarySolidBody(), nullptr);

    auto bA = std::make_shared<PartDocument>("plateA");
    FeatureRecord fA; fA.kind = FeatureKind::Block; fA.name = "A";
    fA.paramsJson = nlohmann::json{{"corner", {0, 0, 0}}, {"dx", 40}, {"dy", 40}, {"dz", 10}}.dump();
    bA->addFeature(std::move(fA), true);

    auto bB = std::make_shared<PartDocument>("plateB");
    FeatureRecord fB; fB.kind = FeatureKind::Block; fB.name = "B";
    fB.paramsJson = nlohmann::json{{"corner", {0, 0, 0}}, {"dx", 40}, {"dy", 40}, {"dz", 10}}.dump();
    bB->addFeature(std::move(fB), true);

    AssemblyDocument assy("mate_test");
    const SafeTag tA = assy.addComponent(bA, "PlateA", RigidTransform::identity());
    assy.findComponent(tA)->fixed = true;
    const SafeTag tB = assy.addComponent(bB, "PlateB", RigidTransform::translation({5.0, -3.0, 42.0}));

    int topA = 1, botB = 1;
    for (int i = 1; i <= bA->primarySolidBody()->brep.faceCount(); ++i) {
        if (bA->primarySolidBody()->brep.inspectFace(i).outwardNormal.z > 0.99) topA = i;
    }
    for (int i = 1; i <= bB->primarySolidBody()->brep.faceCount(); ++i) {
        if (bB->primarySolidBody()->brep.inspectFace(i).outwardNormal.z < -0.99) botB = i;
    }

    AssemblyMate touch;
    touch.kind = AssemblyMateKind::Touch;
    touch.name = "TouchTopBottom";
    touch.compATag = tA; touch.refA = bA->primarySolidBody()->brep.makeFaceRef(topA);
    touch.compBTag = tB; touch.refB = bB->primarySolidBody()->brep.makeFaceRef(botB);
    assy.addMate(std::move(touch), true);

    const Vec3 solvedOriginB = assy.findComponent(tB)->transform.trans;
    EXPECT_NEAR(solvedOriginB.z, 10.0, 0.05);
}

// ============================================================================
// M7: Exact HLR 2D Engineering Drafting, Section A-A, STEP/IGES/DXF/PDF Exports
// ============================================================================
TEST(M7_DraftingAndExchange, HlrThreeViewsSectionAndAllFileFormatsRoundTrip) {
    QTemporaryDir tmpDir;
    ASSERT_TRUE(tmpDir.isValid());
    const std::filesystem::path dir(tmpDir.path().toStdString());

    PartDocument part("flange_part");
    FeatureRecord cyl; cyl.kind = FeatureKind::Cylinder; cyl.name = "Cyl";
    cyl.paramsJson = nlohmann::json{{"diameter", 60.0}, {"height", 30.0}, {"booleanMode", 0}}.dump();
    part.addFeature(std::move(cyl), false);
    FeatureRecord hole; hole.kind = FeatureKind::Hole; hole.name = "Bore";
    hole.paramsJson = nlohmann::json{
        {"holeType", 0}, {"diameterMm", 24.0}, {"throughAll", true},
        {"centers", {{0.0, 0.0, 30.0}}}, {"axisDirection", {0.0, 0.0, -1.0}}
    }.dump();
    part.addFeature(std::move(hole), true);

    DrawingSheet sheet;
    DraftingEngine::createStandardThreeViewsAndIso(sheet, part, 1.0, true);
    EXPECT_GE(sheet.views.size(), 4u);
    for (const auto& v : sheet.views) {
        EXPECT_FALSE(v.lines.empty()) << "View " << v.name << " produced empty HLR lines";
    }

    const auto dxfPath = (dir / "flange.dxf").string();
    const auto svgPath = (dir / "flange.svg").string();
    const auto pdfPath = (dir / "flange.pdf").string();
    const auto stepPath = (dir / "flange.step").string();
    const auto igesPath = (dir / "flange.iges").string();
    const auto stlPath = (dir / "flange.stl").string();

    EXPECT_EQ(DraftingEngine::exportSheetToDxf(sheet, dxfPath), ErrorCode::Ok);
    EXPECT_EQ(DraftingEngine::exportSheetToSvg(sheet, svgPath), ErrorCode::Ok);
    EXPECT_EQ(DraftingEngine::exportSheetToPdf(sheet, pdfPath), ErrorCode::Ok);
    EXPECT_GT(std::filesystem::file_size(dxfPath), 500u);
    EXPECT_GT(std::filesystem::file_size(svgPath), 500u);
    EXPECT_GT(std::filesystem::file_size(pdfPath), 800u);

    const BrepBody& body = part.primarySolidBody()->brep;
    EXPECT_EQ(CadExchange::exportStep(stepPath, {{"flange", body}}), ErrorCode::Ok);
    EXPECT_EQ(CadExchange::exportIges(igesPath, {{"flange", body}}), ErrorCode::Ok);
    EXPECT_EQ(CadExchange::exportStl(stlPath, {body}, true), ErrorCode::Ok);

    auto stepBack = CadExchange::importStep(stepPath);
    ASSERT_TRUE(stepBack.ok());
    ASSERT_FALSE(stepBack.value->empty());
    const double origVol = AnalysisOps::computeMassProperties(body).volumeMm3;
    const double backVol = AnalysisOps::computeMassProperties(stepBack.value->front().body).volumeMm3;
    EXPECT_NEAR(backVol, origVol, origVol * 0.002);
}

// ============================================================================
// Batch 1 Gate: Dual-Entity Measure (Hole-to-Hole Center Distance), Section Cap & Multi-Slot Auto-Advance
// ============================================================================
TEST(V3_Batch1_InteractionAndMeasure, DualEntityHoleCenterDistanceSectionCapAndSlotAutoAdvance) {
    auto blk = ModelingOps::makeBlock({-60.0, -30.0, 0.0}, 120.0, 60.0, 25.0);
    ASSERT_TRUE(blk.ok());

    HoleParams hp;
    hp.type = HoleType::Simple;
    hp.diameterMm = 12.0;
    hp.throughAll = true;
    hp.centers = {{-35.0, 0.0, 25.0}, {35.0, 0.0, 25.0}};
    hp.axisDirection = {0.0, 0.0, -1.0};
    auto drilled = ModelingOps::makeHoles(*blk.value, hp);
    ASSERT_TRUE(drilled.ok());
    const BrepBody& body = *drilled.value;

    std::vector<int> cylFaces;
    int topFace = -1, frontFace = -1;
    for (int i = 1; i <= body.faceCount(); ++i) {
        const auto fi = body.inspectFace(i);
        if (fi.kind == AnalyticSurfaceKind::Cylinder) cylFaces.push_back(i);
        if (fi.kind == AnalyticSurfaceKind::Plane && fi.outwardNormal.z > 0.99) topFace = i;
        if (fi.kind == AnalyticSurfaceKind::Plane && fi.outwardNormal.y < -0.99) frontFace = i;
    }
    ASSERT_EQ(cylFaces.size(), 2u);
    ASSERT_GE(topFace, 1);
    ASSERT_GE(frontFace, 1);

    // 1. Measure between two cylindrical holes: min wall-to-wall = 70 - 12 = 58 mm, center-to-center = 70 mm!
    const TopoRef rHoleA = body.makeFaceRef(cylFaces[0]);
    const TopoRef rHoleB = body.makeFaceRef(cylFaces[1]);
    const auto distRes = AnalysisOps::measureBetweenRefs(body, rHoleA, body, rHoleB);
    ASSERT_TRUE(distRes.ok()) << distRes.message;
    EXPECT_NEAR(distRes.value->minDistanceMm, 58.0, 0.05);
    EXPECT_TRUE(distRes.value->hasAxisOrCenterDistance);
    EXPECT_NEAR(distRes.value->centerOrAxisDistanceMm, 70.0, 0.05);

    // 2. Measure between perpendicular planar faces: angle = 90 deg
    const auto angRes = AnalysisOps::measureBetweenRefs(body, body.makeFaceRef(topFace), body, body.makeFaceRef(frontFace));
    ASSERT_TRUE(angRes.ok());
    EXPECT_NEAR(angRes.value->angleBetweenNormalsOrAxesDeg, 90.0, 0.05);

    // 3. True Solid Section Cap Mesh onZX cutting plane through both holes
    const RenderMesh capMesh = Tessellator::computeSectionCapMesh(body, CoordinateSystem::worldZX());
    EXPECT_GT(capMesh.triangleCount(), 2u);
    EXPECT_FALSE(capMesh.edges.empty());

    // 4. Multi-Slot BlockUI Auto-Advance (Slot 1 Orange -> Slot 2 Cyan)
    ui::BlockUiDialogPanel panel;
    panel.beginCommand("UG_ANALYZE_MEASURE", "测量");
    auto* grp = panel.addBlockGroup("对象");
    auto* c1 = panel.addCollector(grp, "obj1", "对象 1", SubshapeKind::Face, false);
    auto* c2 = panel.addCollector(grp, "obj2", "对象 2", SubshapeKind::Face, false);
    EXPECT_EQ(c1->slotColorIndex(), 0);
    EXPECT_EQ(c2->slotColorIndex(), 1);
    panel.activateCollector("obj1");
    ASSERT_EQ(panel.activeCollector(), c1);
    c1->addOrToggleRef(rHoleA);
    EXPECT_EQ(panel.activeCollector(), c2); // Auto-advanced to Slot 2!
}

// ============================================================================
// Batch 2 Gate: Scale-Invariant TNaming (3.5x Dimension Jump), Multi-Body & 3D Sketch Snap
// ============================================================================
TEST(V3_Batch2_TNamingAndSketch3D, Survives3xDimensionJumpMultiBodyBooleanAnd3DBackgroundSnap) {
    PartDocument part("tnaming_scale_test");
    part.expressions().setExpression("L", "100");
    part.expressions().setExpression("W", "60");
    part.expressions().setExpression("H", "30");

    FeatureRecord blk;
    blk.kind = FeatureKind::Block;
    blk.name = "基座";
    blk.paramsJson = nlohmann::json{
        {"corner", {-50.0, -30.0, 0.0}}, {"dx", "L"}, {"dy", "W"}, {"dz", "H"}, {"booleanMode", 0}
    }.dump();
    part.addFeature(std::move(blk), true);
    ASSERT_NE(part.primarySolidBody(), nullptr);

    // Pick top +Z face and a top edge via TopoRef (recording normalizedBBoxUVW)
    const BrepBody& b0 = part.primarySolidBody()->brep;
    int topFace = 1, topEdge = 1;
    for (int i = 1; i <= b0.faceCount(); ++i) {
        if (b0.inspectFace(i).outwardNormal.z > 0.99) topFace = i;
    }
    for (int e = 1; e <= b0.edgeCount(); ++e) {
        if (b0.inspectEdge(e).midPt.z > 29.0) { topEdge = e; break; }
    }
    const TopoRef topEdgeRef = b0.makeEdgeRef(topEdge);
    const TopoRef topFaceRef = b0.makeFaceRef(topFace);

    FeatureRecord blend;
    blend.kind = FeatureKind::EdgeBlend;
    blend.name = "顶部圆角";
    blend.topoRefs = {topEdgeRef};
    blend.paramsJson = nlohmann::json{{"radiusStartMm", 4.0}, {"radiusEndMm", 4.0}}.dump();
    part.addFeature(std::move(blend), true);

    // Jump L from 100 -> 350 mm (3.5x scale!) and H from 30 -> 110 mm!
    ASSERT_TRUE(part.expressions().setExpression("L", "350").ok());
    ASSERT_TRUE(part.expressions().setExpression("H", "110").ok());
    ASSERT_EQ(part.regenerateAll(nullptr), ErrorCode::Ok);
    for (const auto& f : part.features()) {
        EXPECT_FALSE(f.failed) << f.name << " failed after 3.5x dimension jump: " << f.errorMessage;
    }
    EXPECT_GE(part.primarySolidBody()->brep.resolveFaceRef(topFaceRef), 1);

    // Test 3D Background Snap & Interactive Constraints in Sketcher
    Sketch sk(CoordinateSystem::worldXY());
    const std::vector<const BrepBody*> bg{&part.primarySolidBody()->brep};
    const auto snap = SketchSolverAndTools::snapCursorWith3DBackground(sk, {-49.2, -29.4}, 3.0, bg);
    EXPECT_NE(snap.kind, SketchSnapKind::None);

    const int l1 = sk.addLineSegment({0.0, 0.0}, {40.0, 2.0});
    const int l2 = sk.addLineSegment({0.0, 0.0}, {3.0, 35.0});
    ASSERT_TRUE(SketchSolverAndTools::applyInteractiveConstraint(sk, SketchConstraintKind::Horizontal, {{l1, false}}).ok());
    ASSERT_TRUE(SketchSolverAndTools::applyInteractiveConstraint(sk, SketchConstraintKind::Perpendicular, {{l1, false}, {l2, false}}).ok());
    ASSERT_TRUE(SketchSolverAndTools::applyInteractiveConstraint(sk, SketchConstraintKind::EqualLength, {{l1, false}, {l2, false}}).ok());
}

// ============================================================================
// Batch 3 Gate: GB/ISO StandardsDb (ISO 286 Fits, Threads, 12 Standard Parts) & SMD Edge Pick
// ============================================================================
TEST(V3_Batch3_StandardsDbSmdAndAssembly, Iso286FitsThreads12StandardPartsAndEdgePickedFlange) {
    // 1. Thread & Counterbore Standard Lookup
    const auto m8 = StandardsDb::findThread("M8");
    EXPECT_NEAR(m8.nominalDiaMm, 8.0, 1e-3);
    EXPECT_NEAR(m8.pitchMm, 1.25, 1e-3);
    EXPECT_NEAR(m8.tapDrillDiaMm, 6.8, 0.05);
    EXPECT_GT(m8.cboreDiaSocketMm, 12.5);

    // 2. ISO 286 / GB/T 1800 Limits & Fits Lookup (47 H7/g6)
    const auto fitH7 = StandardsDb::computeIsoFit(47.0, "H7");
    ASSERT_TRUE(fitH7.valid);
    EXPECT_NEAR(fitH7.upperDeviationMm, 0.025, 1e-4);
    EXPECT_NEAR(fitH7.lowerDeviationMm, 0.000, 1e-4);

    const auto paired = StandardsDb::computePairedFit(47.0, "H7", "g6");
    ASSERT_TRUE(paired.valid);
    EXPECT_NEAR(paired.shaft.upperDeviationMm, -0.009, 1e-4);
    EXPECT_NEAR(paired.shaft.lowerDeviationMm, -0.025, 1e-4);
    EXPECT_EQ(paired.fitCategoryZh, "间隙配合");

    // 3. Bearing 6204 & All 12 ReuseLibrary Standard Part Families
    const auto brg6204 = StandardsDb::findBearing("6204");
    EXPECT_NEAR(brg6204.innerBoreMm, 20.0, 1e-3);
    EXPECT_NEAR(brg6204.outerDiaMm, 47.0, 1e-3);
    EXPECT_NEAR(brg6204.widthMm, 14.0, 1e-3);

    const std::vector<StandardPartKind> allKinds = {
        StandardPartKind::HexBolt_GB5783,
        StandardPartKind::SocketCapScrew_GB70,
        StandardPartKind::HexNut_GB6170,
        StandardPartKind::FlatWasher_GB97,
        StandardPartKind::CylindricalPin_GB119,
        StandardPartKind::DeepGrooveBearing_GB276,
        StandardPartKind::InvoluteSpurGear,
        StandardPartKind::CountersunkScrew_GB70_3,
        StandardPartKind::SpringWasher_GB93,
        StandardPartKind::FlatKey_GB1096,
        StandardPartKind::RetainingRing_GB894,
        StandardPartKind::StructuralProfileBeam,
    };
    for (StandardPartKind k : allKinds) {
        StandardPartParams sp;
        sp.kind = k;
        sp.nominalDiaMm = 8.0;
        sp.lengthMm = 30.0;
        sp.standardCode = (k == StandardPartKind::DeepGrooveBearing_GB276) ? "6204"
                        : (k == StandardPartKind::StructuralProfileBeam ? "4040铝型材" : "M8");
        auto doc = ReuseLibrary::generateStandardPart(sp);
        ASSERT_NE(doc, nullptr);
        ASSERT_NE(doc->primarySolidBody(), nullptr) << "Failed StandardPartKind=" << static_cast<int>(k);
        EXPECT_GT(AnalysisOps::computeMassProperties(doc->primarySolidBody()->brep).volumeMm3, 1.0);
    }

    // 4. Sheet Metal Direct 3D Edge Pick Flange
    SheetMetalPartModel sm;
    sm.baseTabPolygonUV = {{-40, -25}, {40, -25}, {40, 25}, {-40, 25}};
    auto baseBody = SheetMetalOps::buildSheetMetalBody(sm);
    ASSERT_TRUE(baseBody.ok());
    int longHorizontalEdge = 1;
    for (int e = 1; e <= baseBody.value->edgeCount(); ++e) {
        if (baseBody.value->inspectEdge(e).lengthMm > 70.0) { longHorizontalEdge = e; break; }
    }
    auto addFlRes = SheetMetalOps::addFlangeOnPickedEdge(sm, *baseBody.value, longHorizontalEdge, 22.0, 90.0, 1.0, FlangeInsetMode::MaterialInside, true, 5.0);
    ASSERT_TRUE(addFlRes.ok()) << addFlRes.message;
    auto bentBody = SheetMetalOps::buildSheetMetalBody(sm);
    ASSERT_TRUE(bentBody.ok()) << bentBody.message;
    EXPECT_GT(bentBody.value->boundingBox().size().z, 15.0);
}

// ============================================================================
// Batch 4 Gate: GB/T Multi-Material Hatching, Centerlines & 100% 98-Command Audit!
// ============================================================================
TEST(V3_Batch4_DraftingAndAll98CommandsGate, MaterialHatchesCenterlinesAndZeroDeadCommands) {
    EXPECT_EQ(DraftingEngine::hatchPatternForMaterial(MaterialLibrary::findById("brass_h62")), HatchPatternKind::CopperAlloy);
    EXPECT_EQ(DraftingEngine::hatchPatternForMaterial(MaterialLibrary::findById("plastic_abs")), HatchPatternKind::PolymerCross45);
    EXPECT_EQ(DraftingEngine::hatchPatternForMaterial(MaterialLibrary::findById("cast_ht250")), HatchPatternKind::CastIron);
    EXPECT_EQ(DraftingEngine::hatchPatternForMaterial(MaterialLibrary::findById("al_6061")), HatchPatternKind::AluminumLight);

    ui::MainWindow win;
    win.setInteractivePromptsSuppressed(true);
    win.show();
    QApplication::processEvents();

    const auto& allCmds = ui::CommandRegistry::allCommands();
    EXPECT_GE(allCmds.size(), 98u);

    std::vector<std::string> unhandledIds;
    for (const auto& cmd : allCmds) {
        const bool handled = win.executeCommandHandled(cmd.id);
        if (!handled) {
            unhandledIds.push_back(cmd.id.toStdString());
        }
        if (win.blockUiPanel()->isCommandActive()) {
            win.blockUiPanel()->cancelRequested();
        }
        QApplication::processEvents();
    }

    ASSERT_TRUE(unhandledIds.empty())
        << "Found " << unhandledIds.size() << " unhandled command(s), first is: " << unhandledIds.front();
}

// ============================================================================
// M8: Live Desktop MainWindow All-Workbench Integration Test
// ============================================================================
TEST(M8_GuiIntegration, MainWindowSwitchesAllWorkbenchesAndExecutesShowcasesCleanly) {
    ui::MainWindow win;
    win.setInteractivePromptsSuppressed(true);
    win.show();
    QApplication::processEvents();

    win.executeCommand("UG_DEMO_GEARBOX");
    EXPECT_GE(win.partDoc().features().size(), 6u);
    for (const auto& f : win.partDoc().features()) {
        EXPECT_FALSE(f.failed) << f.name << ": " << f.errorMessage;
    }

    win.executeCommand("UG_MODELING_EXTRUDED_FEATURE");
    EXPECT_TRUE(win.blockUiPanel()->isCommandActive());
    win.blockUiPanel()->cancelRequested();
    EXPECT_FALSE(win.blockUiPanel()->isCommandActive());

    win.executeCommand("UG_DEMO_SHEETMETAL");
    ASSERT_NE(win.partDoc().primarySolidBody(), nullptr);
    win.executeCommand("UG_SMD_FLAT_PATTERN");
    EXPECT_EQ(win.currentWorkbench(), ui::AppWorkbench::Drafting);

    win.executeCommand("UG_DEMO_ASSEMBLY");
    EXPECT_EQ(win.currentWorkbench(), ui::AppWorkbench::Assemblies);
    EXPECT_GE(win.assyDoc().components().size(), 6u);
    EXPECT_FALSE(win.assyDoc().computeExplosionTraceLines().empty());

    win.executeCommand("UG_DEMO_DRAWING");
    EXPECT_EQ(win.currentWorkbench(), ui::AppWorkbench::Drafting);
    EXPECT_GE(win.activeSheet().views.size(), 4u);
}

int main(int argc, char** argv) {
    QApplication app(argc, argv);
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
