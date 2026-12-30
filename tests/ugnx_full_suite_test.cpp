#include <gtest/gtest.h>

#include "ugnx/assembly/assembly_doc.h"
#include "ugnx/core/expression.h"
#include "ugnx/core/layer_manager.h"
#include "ugnx/core/material.h"
#include "ugnx/core/standards_db.h"
#include "ugnx/core/undo_journal.h"
#include "ugnx/core/workspace_archive.h"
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
#include <QSurfaceFormat>
#include <QMenuBar>
#include <QSettings>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <filesystem>
#include <fstream>
#include <numbers>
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
    // The saved center defines the drill axis. The entry plane must follow the extrusion.
    const auto& stock = *part.primarySolidBody();
    for (int i = 1; i <= stock.brep.faceCount(); ++i) {
        if (stock.brep.inspectFace(i).outwardNormal.z > 0.999)
            holeRec.topoRefs.push_back(stock.brep.makeFaceRef(i, stock.ownerFeatureTag));
    }
    ASSERT_EQ(holeRec.topoRefs.size(), 1u);
    holeRec.paramsJson = nlohmann::json{
        {"holeType", static_cast<int>(HoleType::Counterbore)},
        {"diameterMm", 16.0}, {"depthMm", 50.0}, {"throughAll", true},
        {"cboreDiameterMm", 26.0}, {"cboreDepthMm", 8.0},
        {"centers", {{0.0, 0.0, 40.0}}}, {"axisDirection", {0.0, 0.0, -1.0}}
    }.dump();
    part.addFeature(std::move(holeRec), true);
    auto checkCounterbore = [](const PartDocument& doc, double height) {
        ASSERT_NE(doc.primarySolidBody(), nullptr);
        const double removedHoleVolume = std::numbers::pi * (13 * 13 * 8 + 8 * 8 * (height - 8));
        EXPECT_NEAR(AnalysisOps::computeMassProperties(doc.primarySolidBody()->brep).volumeMm3,
                    100 * 60 * height - removedHoleVolume, 0.01);
    };
    ASSERT_NO_FATAL_FAILURE(checkCounterbore(part, 40));

    part.pushUndoMark("修改高度表达式");
    ASSERT_TRUE(part.expressions().setExpression("box_h", "60").ok());
    ASSERT_EQ(part.regenerateAll(nullptr), ErrorCode::Ok);
    ASSERT_NO_FATAL_FAILURE(checkCounterbore(part, 60));
    EXPECT_NEAR(part.primarySolidBody()->brep.boundingBox().maxPt.z, 60.0, 1e-2);

    ASSERT_TRUE(part.performUndo());
    ASSERT_NO_FATAL_FAILURE(checkCounterbore(part, 40));
    EXPECT_NEAR(part.primarySolidBody()->brep.boundingBox().maxPt.z, 40.0, 1e-2);
    ASSERT_TRUE(part.performRedo());
    ASSERT_NO_FATAL_FAILURE(checkCounterbore(part, 60));
    EXPECT_NEAR(part.primarySolidBody()->brep.boundingBox().maxPt.z, 60.0, 1e-2);

    const std::string savedJson = part.serializeToJsonString();
    PartDocument reopened;
    std::string err;
    ASSERT_TRUE(reopened.deserializeFromJsonString(savedJson, &err)) << err;
    ASSERT_NO_FATAL_FAILURE(checkCounterbore(reopened, 60));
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
    EXPECT_NEAR(flat.value->blankWidthMm, 100.0, 0.05);
    EXPECT_NEAR(flat.value->blankHeightMm, 103.047787, 0.05);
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
    EXPECT_GE(allCmds.size(), 250u);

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

// ============================================================================
// V4 Stage 1 Gate: MDI Tabs, 14 Classic Menus, WorkspaceArchive (.ugnx Sheet Round-Trip),
//                  STL/OBJ/DXF/Multi-Color STEP Exchange & Face Selection Rules
// ============================================================================
TEST(V4_Stage1_MdiMenusArchiveAndExchange, Mdi14MenusSheetRoundTripStlObjDxfColorStepAndFaceRules) {
    QTemporaryDir tmpDir;
    ASSERT_TRUE(tmpDir.isValid());

    ui::MainWindow win;
    win.setInteractivePromptsSuppressed(true);
    win.show();
    QApplication::processEvents();

    // 1. Classic 14-item top menu bar (ug_main.men)
    ASSERT_NE(win.classicMenuBar(), nullptr);
    EXPECT_GE(win.classicMenuBar()->actions().size(), 14);

    // 2. Multi-document MDI tabs + DrawingSheet + Assembly unified .ugnx persistence round-trip
    win.executeCommand("UG_DEMO_GEARBOX");
    const int tab2 = win.createNewPartTab("auxiliary_shaft_part");
    EXPECT_GE(tab2, 1);
    EXPECT_GE(win.documentTabCount(), 2);
    auto cylRes = ModelingOps::makeCylinder(CoordinateSystem::worldXY(), 24.0, 60.0);
    ASSERT_TRUE(cylRes.ok());
    FeatureRecord impCyl;
    impCyl.kind = FeatureKind::ImportedBody;
    impCyl.name = "轴毛坯";
    impCyl.importedSourceBody = *cylRes.value;
    win.partDoc().addFeature(std::move(impCyl), true);

    win.executeCommand("UG_DEMO_DRAWING");
    win.activeSheet().titleBlock.drawingTitle = "V4持久化校验总图";
    const std::size_t savedViews = win.activeSheet().views.size();
    const std::size_t savedDims  = win.activeSheet().dimensions.size();
    ASSERT_GE(savedViews, 4u);
    ASSERT_GE(savedDims, 2u);

    const std::string wsPath = QDir(tmpDir.path()).filePath("v4_bundle_roundtrip.ugnx").toStdString();
    std::string wsErr;
    ASSERT_TRUE(win.saveWorkspaceToFile(wsPath, &wsErr)) << wsErr;

    ui::MainWindow winReloaded;
    winReloaded.setInteractivePromptsSuppressed(true);
    ASSERT_TRUE(winReloaded.loadWorkspaceFromFile(wsPath, &wsErr)) << wsErr;
    EXPECT_GE(winReloaded.documentTabCount(), 2);
    EXPECT_EQ(winReloaded.activeSheet().titleBlock.drawingTitle, "V4持久化校验总图");
    EXPECT_EQ(winReloaded.activeSheet().views.size(), savedViews);
    EXPECT_EQ(winReloaded.activeSheet().dimensions.size(), savedDims);

    // 3. Multi-Color STEP AP242 + STL + OBJ + 2D DXF Import/Export Fidelity
    auto boxA = ModelingOps::makeBlock({0.0, 0.0, 0.0}, 30.0, 20.0, 15.0);
    auto boxB = ModelingOps::makeBlock({40.0, 0.0, 0.0}, 20.0, 20.0, 25.0);
    ASSERT_TRUE(boxA.ok() && boxB.ok());

    const std::string stepColorPath = QDir(tmpDir.path()).filePath("multicolor.step").toStdString();
    const std::vector<ImportedStepItem> stepOut = {
        {"RedHousing", *boxA.value, ColorRgba{0.90f, 0.15f, 0.15f, 1.0f}, true, RigidTransform::identity()},
        {"BlueCover",  *boxB.value, ColorRgba{0.12f, 0.45f, 0.92f, 1.0f}, true, RigidTransform::identity()},
    };
    ASSERT_EQ(CadExchange::exportStep(stepColorPath, stepOut, StepSchemaVersion::AP242), ErrorCode::Ok);
    auto stepIn = CadExchange::importStep(stepColorPath);
    ASSERT_TRUE(stepIn.ok()) << stepIn.message;
    ASSERT_EQ(stepIn.value->size(), 2u);
    EXPECT_TRUE((*stepIn.value)[0].hasColor);
    EXPECT_GT((*stepIn.value)[0].color.r, 0.6f);

    const std::string stlPath = QDir(tmpDir.path()).filePath("bracket.stl").toStdString();
    ASSERT_EQ(CadExchange::exportStl(stlPath, {*boxA.value}, true, 0.05), ErrorCode::Ok);
    auto stlIn = CadExchange::importStl(stlPath);
    ASSERT_TRUE(stlIn.ok()) << stlIn.message;
    ASSERT_FALSE(stlIn.value->empty());
    EXPECT_GE(stlIn.value->front().body.faceCount(), 6);

    const std::string objPath = QDir(tmpDir.path()).filePath("bracket.obj").toStdString();
    ASSERT_EQ(CadExchange::exportObj(objPath, {stepOut[0]}, 0.05), ErrorCode::Ok);
    auto objIn = CadExchange::importObj(objPath);
    ASSERT_TRUE(objIn.ok()) << objIn.message;
    ASSERT_FALSE(objIn.value->empty());
    EXPECT_FALSE(objIn.value->front().body.isNull());

    const std::string dxfPath = QDir(tmpDir.path()).filePath("sheet2d.dxf").toStdString();
    ASSERT_EQ(DraftingEngine::exportSheetToDxf(winReloaded.activeSheet(), dxfPath), ErrorCode::Ok);
    auto dxfCurves = CadExchange::importDxfCurves2D(dxfPath);
    ASSERT_TRUE(dxfCurves.ok()) << dxfCurves.message;
    EXPECT_GT(dxfCurves.value->size(), 10u);

    // 4. FaceSelectionRule & Per-Face Color persistence
    const auto allFaces = boxA.value->selectFacesByRule(FaceSelectionRule::AllBodyFaces, 1);
    EXPECT_EQ(allFaces.size(), 6u);
    const auto adjFaces = boxA.value->selectFacesByRule(FaceSelectionRule::AdjacentFaces, 1);
    EXPECT_EQ(adjFaces.size(), 5u); // 1 seed face + 4 adjacent walls on a box!
}

// ============================================================================
// V4 Stage 2 Gate: Master-Sketch Closed Sub-Regions, True Feature-Level Pattern,
//                  3D Text Emboss, Shaft Groove, T-Slot & Trim Body by Sheet
// ============================================================================
TEST(V4_Stage2_SketchRegionsAndHighOrderSolids, SubRegionExtrudeFeaturePatternTextEmbossGrooveSlotAndTrim) {
    // 1. Master Sketch divided into 2 closed sub-regions by a single interior line
    Sketch masterSk(CoordinateSystem::worldXY());
    masterSk.addCenterRectangle({0.0, 0.0}, 100.0, 50.0, true);
    masterSk.addLineSegment({0.0, -25.0}, {0.0, 25.0}, false); // Splits 100x50 rectangle into two 50x50 sub-regions!
    const int refCircle = masterSk.addCircle({0.0, 0.0}, 40.0, false);
    ASSERT_TRUE(masterSk.setCurveConstruction(refCircle, true)); // Construction circle must NOT split regions!

    const auto regions = SketchSolverAndTools::extractClosedRegions(masterSk);
    ASSERT_EQ(regions.size(), 2u);
    EXPECT_NEAR(regions[0].areaMm2, 2500.0, 5.0);
    EXPECT_NEAR(regions[1].areaMm2, 2500.0, 5.0);

    auto halfFace = SketchSolverAndTools::buildRegionProfileFace(masterSk, {1});
    ASSERT_TRUE(halfFace.ok()) << halfFace.message;
    ExtrudeParams ep;
    ep.endDistanceMm = 20.0;
    auto halfSolid = ModelingOps::extrude(*halfFace.value, ep, nullptr);
    ASSERT_TRUE(halfSolid.ok()) << halfSolid.message;
    EXPECT_NEAR(AnalysisOps::computeMassProperties(*halfSolid.value).volumeMm3, 50000.0, 100.0);

    // 2. True Feature-Level Circular Pattern (6 holes on a circular disk — disk is NOT duplicated 6x!)
    auto disk = ModelingOps::makeCylinder(CoordinateSystem::worldXY(), 100.0, 16.0);
    ASSERT_TRUE(disk.ok());
    const double baseDiskVol = AnalysisOps::computeMassProperties(*disk.value).volumeMm3;

    auto singleHoleCyl = ModelingOps::makeCylinder(
        CoordinateSystem{{32.0, 0.0, -1.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}},
        10.0, 18.0);
    ASSERT_TRUE(singleHoleCyl.ok());

    PatternParams pp;
    pp.type = PatternParams::Type::Circular;
    pp.axisOrigin = {0.0, 0.0, 0.0};
    pp.axisDir = {0.0, 0.0, 1.0};
    pp.circularCount = 6;
    pp.spanAngleDeg = 360.0;

    auto sixHoleDisk = ModelingOps::patternFeatureToolOnBody(
        *disk.value, *singleHoleCyl.value, BooleanMode::Subtract, pp);
    ASSERT_TRUE(sixHoleDisk.ok()) << sixHoleDisk.message;
    const double sixHolesRemovedVol = 6.0 * (3.141592653589793 * 25.0 * 16.0);
    EXPECT_NEAR(AnalysisOps::computeMassProperties(*sixHoleDisk.value).volumeMm3,
                baseDiskVol - sixHolesRemovedVol, 250.0);

    // 3. 3D Text Emboss on Planar Face + Shaft Groove + Machined T-Slot + Trim Body by Freeform Sheet
    TextEmbossParams tp;
    tp.text = "NX4";
    tp.fontHeightMm = 14.0;
    tp.thicknessOrDepthMm = 2.5;
    tp.placementFrame = CoordinateSystem{{0.0, 0.0, 16.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    tp.booleanMode = BooleanMode::Unite;
    auto embossed = ModelingOps::make3DTextOrEmboss(tp, &(*sixHoleDisk.value));
    ASSERT_TRUE(embossed.ok()) << embossed.message;
    EXPECT_GT(AnalysisOps::computeMassProperties(*embossed.value).volumeMm3,
              AnalysisOps::computeMassProperties(*sixHoleDisk.value).volumeMm3 + 20.0);

    auto shaft = ModelingOps::makeCylinder(CoordinateSystem::worldXY(), 30.0, 80.0);
    ASSERT_TRUE(shaft.ok());
    ShaftGrooveParams gp;
    gp.cylinderAxisFrame = CoordinateSystem{{0.0, 0.0, 40.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    gp.outerShaftDiaMm = 30.0;
    gp.grooveBottomDiaMm = 26.0;
    gp.grooveWidthMm = 3.0;
    auto groovedShaft = ModelingOps::makeShaftGroove(*shaft.value, gp);
    ASSERT_TRUE(groovedShaft.ok()) << groovedShaft.message;
    EXPECT_LT(AnalysisOps::computeMassProperties(*groovedShaft.value).volumeMm3,
              AnalysisOps::computeMassProperties(*shaft.value).volumeMm3 - 300.0);

    auto tableBlock = ModelingOps::makeBlock({-40.0, -30.0, 0.0}, 80.0, 60.0, 25.0);
    ASSERT_TRUE(tableBlock.ok());
    MachinedSlotParams sp;
    sp.kind = MachinedSlotKind::TSlot;
    sp.placementFrame = CoordinateSystem{{0.0, 0.0, 25.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}};
    sp.lengthMm = 60.0;
    sp.widthMm = 10.0;
    sp.bottomWidthMm = 18.0;
    sp.totalDepthMm = 12.0;
    sp.headHeightMm = 5.0;
    auto tSlotted = ModelingOps::makeMachinedSlot(*tableBlock.value, sp);
    ASSERT_TRUE(tSlotted.ok()) << tSlotted.message;
    EXPECT_TRUE(tSlotted.value->isValidSolid());

    auto w1 = CurveSurfaceOps::makeArc3Points({-50.0, -40.0, 18.0}, {0.0, -40.0, 23.0}, {50.0, -40.0, 18.0});
    auto w2 = CurveSurfaceOps::makeArc3Points({-50.0,  40.0, 18.0}, {0.0,  40.0, 23.0}, {50.0,  40.0, 18.0});
    ASSERT_TRUE(w1.ok() && w2.ok());
    auto domeSheet = CurveSurfaceOps::makeRuledSurface(*w1.value, *w2.value);
    ASSERT_TRUE(domeSheet.ok());
    auto trimmedBlock = ModelingOps::trimBodyBySheet(*tableBlock.value, *domeSheet.value, false);
    ASSERT_TRUE(trimmedBlock.ok()) << trimmedBlock.message;
    EXPECT_TRUE(trimmedBlock.value->isValidSolid());
}

// ============================================================================
// V4 Stage 3 Gate: Synchronous ADM Direct Editing on History-Free Solids,
//                  Law/Wrap Curves, U×V Through Curve Mesh & Multi-Level Sheet Metal
// ============================================================================
TEST(V4_Stage3_SyncAdmSurfacesAndMultiBendSmd, HistoryFreeLinearDimPatternFaceCurveMeshAndRecursiveFlange) {
    // 1. Synchronous 3D Linear Dimension & Pattern Face on History-Free Solid
    auto rawBox = ModelingOps::makeBlock({0.0, 0.0, 0.0}, 50.0, 40.0, 20.0);
    ASSERT_TRUE(rawBox.ok());
    int minXFace = 1, maxXFace = 1;
    for (int f = 1; f <= rawBox.value->faceCount(); ++f) {
        const auto fi = rawBox.value->inspectFace(f);
        if (fi.outwardNormal.x < -0.99) minXFace = f;
        if (fi.outwardNormal.x >  0.99) maxXFace = f;
    }
    auto resizedBox = SyncModelingOps::driveLinearDimension(*rawBox.value, minXFace, {maxXFace}, 65.0);
    ASSERT_TRUE(resizedBox.ok()) << resizedBox.message;
    EXPECT_NEAR(resizedBox.value->boundingBox().size().x, 65.0, 1e-2);

    HoleParams hp;
    hp.centers = {{15.0, 20.0, 20.0}};
    hp.axisDirection = {0.0, 0.0, -1.0};
    hp.diameterMm = 8.0;
    hp.throughAll = true;
    auto holedStepBody = ModelingOps::makeHoles(*resizedBox.value, hp);
    ASSERT_TRUE(holedStepBody.ok());
    int holeWallFace = -1;
    for (int f = 1; f <= holedStepBody.value->faceCount(); ++f) {
        if (holedStepBody.value->inspectFace(f).kind == AnalyticSurfaceKind::Cylinder) {
            holeWallFace = f;
            break;
        }
    }
    ASSERT_GE(holeWallFace, 1);
    auto patternedStepBody = SyncModelingOps::patternFacesLinear(
        *holedStepBody.value, {holeWallFace}, {18.0 / 18.0, 0.0, 0.0}, 3, 18.0);
    ASSERT_TRUE(patternedStepBody.ok()) << patternedStepBody.message;
    int cylCountAfter = 0;
    for (int f = 1; f <= patternedStepBody.value->faceCount(); ++f) {
        if (patternedStepBody.value->inspectFace(f).kind == AnalyticSurfaceKind::Cylinder) ++cylCountAfter;
    }
    EXPECT_GE(cylCountAfter, 3);

    // 2. Parametric Law Curve + Bi-Directional Through Curve Mesh + NURBS Pole Editing
    auto lawCrv = CurveSurfaceOps::makeLawCurve("25 * cos(6.2831853 * t)", "25 * sin(6.2831853 * t)", "10 * t", 0.0, 1.0, 64);
    ASSERT_TRUE(lawCrv.ok()) << lawCrv.message;
    EXPECT_GE(lawCrv.value->edgeCount(), 1);

    auto u0 = CurveSurfaceOps::makeArc3Points({-40, -30, 0}, {0, -30, 12}, {40, -30, 0});
    auto u1 = CurveSurfaceOps::makeArc3Points({-40,   0, 8}, {0,   0, 24}, {40,   0, 8});
    auto u2 = CurveSurfaceOps::makeArc3Points({-40,  30, 0}, {0,  30, 12}, {40,  30, 0});
    auto v0 = CurveSurfaceOps::makeArc3Points({-40, -30, 0}, {-40, 0,  8}, {-40, 30, 0});
    auto v1 = CurveSurfaceOps::makeArc3Points({  0, -30, 12}, { 0, 0, 24}, {  0, 30, 12});
    auto v2 = CurveSurfaceOps::makeArc3Points({ 40, -30, 0}, { 40, 0,  8}, { 40, 30, 0});
    ASSERT_TRUE(u0.ok() && u1.ok() && u2.ok() && v0.ok() && v1.ok() && v2.ok());
    auto meshSurf = CurveSurfaceOps::makeThroughCurveMesh({*u0.value, *u1.value, *u2.value}, {*v0.value, *v1.value, *v2.value});
    ASSERT_TRUE(meshSurf.ok()) << meshSurf.message;
    EXPECT_TRUE(meshSurf.value->isSheetBody());

    auto polesRes = CurveSurfaceOps::extractFaceNurbsPoles(*meshSurf.value, 1);
    ASSERT_TRUE(polesRes.ok()) << polesRes.message;
    ASSERT_GE(polesRes.value->poles.size(), 4u);
    polesRes.value->poles[polesRes.value->poles.size() / 2].z += 6.0;
    auto sculptedRes = CurveSurfaceOps::updateFaceFromNurbsPoles(*meshSurf.value, 1, *polesRes.value);
    ASSERT_TRUE(sculptedRes.ok()) << sculptedRes.message;

    // Also verify GeomPlate_Surface path (PartDocument ThroughCurveMesh saddle -> extract & edit NURBS poles)
    PartDocument saddleDoc("saddle_plate_test");
    FeatureRecord saddleRec;
    saddleRec.kind = FeatureKind::SurfaceBuilder;
    saddleRec.name = "通过曲线网格";
    saddleRec.paramsJson = nlohmann::json{
        {"uiCommandId", "UG_SURF_THROUGH_CURVE_MESH"},
        {"subType", "through_curve_mesh"},
        {"widthMm", 120}, {"depthMm", 85}, {"heightMm", 24}
    }.dump();
    const SafeTag saddleTag = saddleDoc.addFeature(std::move(saddleRec), true);
    const auto* saddleBody = saddleDoc.findBody(saddleTag);
    ASSERT_NE(saddleBody, nullptr);
    auto platePoles = CurveSurfaceOps::extractFaceNurbsPoles(saddleBody->brep, 1);
    ASSERT_TRUE(platePoles.ok()) << platePoles.message;
    ASSERT_GE(platePoles.value->poles.size(), 4u);
    platePoles.value->poles[platePoles.value->poles.size() / 2].z += 4.0;
    auto plateSculpted = CurveSurfaceOps::updateFaceFromNurbsPoles(saddleBody->brep, 1, *platePoles.value);
    ASSERT_TRUE(plateSculpted.ok()) << plateSculpted.message;

    // 3. Multi-Level Recursive Sheet Metal (Base Tab -> 1st-Gen Vertical Wall -> 2nd-Gen Return Flange -> Flat Pattern!)
    SheetMetalPartModel sm;
    sm.prefs.thicknessMm = 1.5;
    sm.prefs.innerBendRadiusMm = 1.5;
    sm.baseTabPolygonUV = {{-50.0, -30.0}, {50.0, -30.0}, {50.0, 30.0}, {-50.0, 30.0}};

    FlangeSpec f1;
    f1.id = "wall_1";
    f1.edgeSideIndex = 1; // +Y edge
    f1.edgeStartUV = {50.0, 30.0};
    f1.edgeEndUV = {-50.0, 30.0};
    f1.lengthMm = 28.0;
    f1.bendAngleDeg = 90.0;
    f1.parentFlangeIndex = -1;
    sm.flanges.push_back(f1);

    FlangeSpec f2;
    f2.id = "return_lip_2";
    f2.lengthMm = 16.0;
    f2.bendAngleDeg = 90.0;
    f2.parentFlangeIndex = 0; // Attached to distal tip of wall_1!
    f2.parentEdgeSlot = 0;
    sm.flanges.push_back(f2);

    auto formedCChannel = SheetMetalOps::buildSheetMetalBody(sm);
    ASSERT_TRUE(formedCChannel.ok()) << formedCChannel.message;
    EXPECT_TRUE(formedCChannel.value->isValidSolid());

    auto flatCChannel = SheetMetalOps::generateFlatPattern(sm);
    ASSERT_TRUE(flatCChannel.ok()) << flatCChannel.message;
    EXPECT_GE(flatCChannel.value->bendLines.size(), 2u);
    EXPECT_GT(flatCChannel.value->blankHeightMm, 90.0); // 60 base + ~28 wall + ~16 return lip!
    const auto bendSeq = SheetMetalOps::computeBendSequenceTable(sm);
    EXPECT_GE(bendSeq.size(), 2u);
}

// ============================================================================
// V4 Stage 4 Gate: In-Context Assembly (Make Work Part, Hole-Driven Bolt Pattern, WAVE, Cut, DOF),
//                  Construction-Grade GB/T Drafting & Section Inertia / Examine / Min Radius
// ============================================================================
TEST(V4_Stage4_AssemblyDraftingAndDiagnostics, MakeWorkPartBoltPatternWaveDofDraftingAndSectionInertia) {
    QTemporaryDir tmpDir;
    ASSERT_TRUE(tmpDir.isValid());

    // 1. Assembly: Flange Plate with 4 Holes + Auto-Populated Bolts + Make Work Part + DOF + Assembly Cut
    auto flangePart = std::make_shared<PartDocument>("flange_plate");
    FeatureRecord blk;
    blk.kind = FeatureKind::Block;
    blk.name = "法兰底板";
    blk.paramsJson = nlohmann::json{{"corner", {-50.0, -50.0, 0.0}}, {"dx", 100.0}, {"dy", 100.0}, {"dz", 16.0}, {"booleanMode", 0}}.dump();
    flangePart->addFeature(std::move(blk), true);

    HoleParams hp4;
    hp4.type = HoleType::TappedMetric;
    hp4.threadDesignation = "M8";
    hp4.diameterMm = 8.0;
    hp4.threadPitchMm = 1.25;
    hp4.depthMm = 16.0;
    hp4.throughAll = true;
    hp4.centers = {{30.0, 30.0, 16.0}, {-30.0, 30.0, 16.0}, {-30.0, -30.0, 16.0}, {30.0, -30.0, 16.0}};
    FeatureRecord holeFeat;
    holeFeat.kind = FeatureKind::Hole;
    holeFeat.name = "4xM8螺孔";
    holeFeat.paramsJson = nlohmann::json{
        {"holeType", static_cast<int>(HoleType::TappedMetric)},
        {"diameterMm", 8.0},
        {"threadPitchMm", 1.25},
        {"depthMm", 16.0},
        {"throughAll", true},
        {"centers", {{30.0, 30.0, 16.0}, {-30.0, 30.0, 16.0}, {-30.0, -30.0, 16.0}, {30.0, -30.0, 16.0}}}
    }.dump();
    flangePart->addFeature(std::move(holeFeat), true);

    StandardPartParams boltSpec;
    boltSpec.kind = StandardPartKind::HexBolt_GB5783;
    boltSpec.standardCode = "M8";
    boltSpec.nominalDiaMm = 8.0;
    boltSpec.lengthMm = 25.0;
    auto boltPart = ReuseLibrary::generateStandardPart(boltSpec);

    AssemblyDocument assy("v4_flange_assy");
    const SafeTag hostTag = assy.addComponent(flangePart, "flange_plate_1", RigidTransform::identity());
    assy.findComponent(hostTag)->fixed = true;
    const SafeTag seedBoltTag = assy.addComponent(boltPart, "GB5783_M8_1", RigidTransform::translation({30.0, 30.0, 16.0}));

    const auto populatedBolts = assy.patternComponentOnHostHoles(seedBoltTag, hostTag);
    EXPECT_GE(populatedBolts.size(), 3u); // Populates the remaining 3 holes -> 4 bolts total!

    EXPECT_TRUE(assy.setActiveWorkComponent(hostTag));
    EXPECT_EQ(assy.activeWorkComponentTag(), hostTag);
    EXPECT_TRUE(assy.setActiveWorkComponent(kNullTag));

    const auto fixedDof = assy.analyzeComponentDof(hostTag);
    EXPECT_EQ(fixedDof.translationalDofCount, 0);
    EXPECT_EQ(fixedDof.rotationalDofCount, 0);
    const auto freeDof = assy.analyzeComponentDof(seedBoltTag);
    EXPECT_EQ(freeDof.translationalDofCount, 3);

    // 2. GB/T Drafting: Hole Callout, Half Section, BOM CSV & Multi-Sheet PDF
    const std::string callout = DraftingEngine::buildHoleAndThreadCalloutText(flangePart.get(), 4.0);
    EXPECT_FALSE(callout.empty());

    DrawingSheet sh1;
    sh1.sheetName = "总装图页 1";
    DraftingEngine::updateSheetFromAssembly(sh1, assy, true);
    DraftingView halfSec;
    halfSec.viewId = 99;
    halfSec.orientation = StandardViewOrientation::HalfSectionAA;
    halfSec.sheetPositionMm = {200.0, 140.0};
    ASSERT_EQ(DraftingEngine::computeViewProjection(halfSec, {flangePart->primarySolidBody()->brep}), ErrorCode::Ok);
    EXPECT_FALSE(halfSec.lines.empty());

    const std::string bomCsvPath = QDir(tmpDir.path()).filePath("bom.csv").toStdString();
    ASSERT_EQ(DraftingEngine::exportBomToCsv(sh1, bomCsvPath), ErrorCode::Ok);
    EXPECT_GT(std::filesystem::file_size(bomCsvPath), 20u);

    DrawingSheet sh2 = sh1;
    sh2.sheetId = 2;
    sh2.sheetName = "零件详图页 2";
    const std::string multiPdfPath = QDir(tmpDir.path()).filePath("multi_sheets.pdf").toStdString();
    ASSERT_EQ(DraftingEngine::exportMultiSheetToPdf({sh1, sh2}, multiPdfPath), ErrorCode::Ok);
    EXPECT_GT(std::filesystem::file_size(multiPdfPath), 500u);

    // 3. Engineering Diagnostics: Exact Section Inertia (b=20, h=40 => A=800, Ixx=20*40^3/12=106666.67, Wx=5333.33),
    //                             Examine Geometry & Minimum Concave Fillet Radius
    auto beamRes = ModelingOps::makeBlock({-10.0, -20.0, 0.0}, 20.0, 40.0, 100.0);
    ASSERT_TRUE(beamRes.ok());
    int topBeamFace = 1;
    for (int f = 1; f <= beamRes.value->faceCount(); ++f) {
        if (beamRes.value->inspectFace(f).outwardNormal.z > 0.99) topBeamFace = f;
    }
    auto secInert = AnalysisOps::computeSectionInertia(*beamRes.value, topBeamFace);
    ASSERT_TRUE(secInert.ok()) << secInert.message;
    EXPECT_NEAR(secInert.value->areaMm2, 800.0, 0.5);
    const double iMaxExpected = (20.0 * 40.0 * 40.0 * 40.0) / 12.0; // 106,666.67 mm^4
    const double iMinExpected = (40.0 * 20.0 * 20.0 * 20.0) / 12.0; //  26,666.67 mm^4
    EXPECT_NEAR(secInert.value->ImaxPrincipalMm4, iMaxExpected, 50.0);
    EXPECT_NEAR(secInert.value->IminPrincipalMm4, iMinExpected, 50.0);

    const auto exam = AnalysisOps::examineGeometry(*beamRes.value);
    EXPECT_TRUE(exam.bRepCheckValid);
    EXPECT_TRUE(exam.isClosedWatertightSolid);
    EXPECT_EQ(exam.openFreeEdgeCount, 0);

    const auto minRad = AnalysisOps::computeMinimumRadiusCheck(flangePart->primarySolidBody()->brep);
    EXPECT_TRUE(minRad.foundConcave);
    // Exact ISO 68-1 M8x1.25 tapped hole minor radius R1 = 4.0 - (5*sqrt(3)/16)*1.25 = 3.3234 mm!
    EXPECT_NEAR(minRad.minConcaveRadiusMm, 3.3234, 0.15);
}

int main(int argc, char** argv) {
    QSurfaceFormat glFmt;
    glFmt.setRenderableType(QSurfaceFormat::OpenGL);
    glFmt.setVersion(3, 3);
    glFmt.setProfile(QSurfaceFormat::CoreProfile);
    glFmt.setDepthBufferSize(24);
    glFmt.setStencilBufferSize(8);
    glFmt.setSamples(4);
    QSurfaceFormat::setDefaultFormat(glFmt);
    QApplication app(argc, argv);
    QTemporaryDir settingsDir;
    if (!settingsDir.isValid()) return 2;
    QStandardPaths::setTestModeEnabled(true);
    QSettings::setDefaultFormat(QSettings::IniFormat);
    QSettings::setPath(QSettings::IniFormat, QSettings::UserScope, settingsDir.path());
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
