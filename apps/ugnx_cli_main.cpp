#include "ugnx/assembly/assembly_doc.h"
#include "ugnx/drafting/drawing_sheet.h"
#include "ugnx/feature/part_document.h"
#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/kernel/cad_exchange.h"
#include "ugnx/kernel/modeling_ops.h"
#include "ugnx/kernel/sheet_metal_ops.h"
#include "ugnx/sketch/sketch_solver.h"

#include <QGuiApplication>
#include <filesystem>
#include <iostream>
#include <nlohmann/json.hpp>

int main(int argc, char* argv[]) {
    QGuiApplication app(argc, argv); // Enables QPdfWriter font & page layout engine in CLI mode

    std::string outDir = ".";
    if (argc >= 3 && std::string(argv[1]) == "--export-all") {
        outDir = argv[2];
    }
    std::filesystem::create_directories(outDir);

    ugnx::PartDocument doc("cli_precision_bracket");
    doc.setMaterialId("steel_45");
    doc.expressions().setExpression("L", "120");
    doc.expressions().setExpression("W", "80");
    doc.expressions().setExpression("H", "20");

    ugnx::FeatureRecord sk;
    sk.kind = ugnx::FeatureKind::Sketch;
    sk.name = "BaseSketch";
    sk.ownedSketch = std::make_shared<ugnx::Sketch>();
    sk.ownedSketch->addCenterRectangle({0, 0}, 120, 80, true);
    const auto skTag = doc.addFeature(std::move(sk), false);

    ugnx::FeatureRecord ext;
    ext.kind = ugnx::FeatureKind::Extrude;
    ext.name = "BaseExtrude";
    ext.parentTags = {skTag};
    ext.paramsJson = nlohmann::json{{"sketchTag", skTag}, {"endDistanceMm", "H"}, {"booleanMode", 0}}.dump();
    doc.addFeature(std::move(ext), true);

    const auto* body = doc.primarySolidBody();
    if (!body) {
        std::cerr << "Failed to build CLI part\n";
        return 1;
    }

    const std::filesystem::path root(outDir);
    doc.saveToUgnxFile((root / "bracket.ugnx").string());
    ugnx::CadExchange::exportStep(
        (root / "bracket.step").string(),
        {{doc.partName(), body->brep, doc.material().baseColor, true}});
    ugnx::CadExchange::exportStl((root / "bracket.stl").string(), {body->brep}, true);

    ugnx::DrawingSheet sheet;
    ugnx::DraftingEngine::createStandardThreeViewsAndIso(sheet, doc, 1.0, true);
    ugnx::DraftingEngine::exportSheetToDxf(sheet, (root / "bracket.dxf").string());
    ugnx::DraftingEngine::exportSheetToPdf(sheet, (root / "bracket.pdf").string());

    const auto mp = ugnx::AnalysisOps::computeMassProperties(body->brep, doc.material());
    nlohmann::json summary = {
        {"part", doc.partName()},
        {"faces", body->brep.faceCount()},
        {"edges", body->brep.edgeCount()},
        {"volumeMm3", mp.volumeMm3},
        {"massKg", mp.massKg},
    };
    std::cout << summary.dump(2) << "\n";
    return 0;
}
