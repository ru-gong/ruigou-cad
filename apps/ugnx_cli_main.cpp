#include "ugnx/core/brand_identity.h"
#include "ugnx/assembly/assembly_doc.h"
#include "ugnx/core/workspace_archive.h"
#include "ugnx/drafting/drawing_sheet.h"
#include "ugnx/feature/part_document.h"
#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/kernel/cad_exchange.h"
#include "ugnx/kernel/modeling_ops.h"
#include "ugnx/kernel/sheet_metal_ops.h"
#include "ugnx/sketch/sketch_solver.h"

#include <BRep_Builder.hxx>
#include <Message.hxx>
#include <Message_PrinterOStream.hxx>
#include <TopoDS_Compound.hxx>
#include <QFileInfo>
#include <QGuiApplication>
#include <QScopeGuard>
#include <algorithm>
#include <filesystem>
#include <iostream>
#include <nlohmann/json.hpp>
#include <set>
#include <stdexcept>

namespace {
using namespace ugnx;
using Json = nlohmann::json;
using Items = std::vector<ImportedStepItem>;

struct BatchModel {
    WorkspaceBundle workspace;
    Items items;  // All shapes are in model coordinates, including assembly occurrences.
    std::vector<const EngineeringMaterial*> materials;
};

QString suffix(const std::string& path) {
    return QFileInfo(QString::fromStdString(path)).suffix().toLower();
}

template<typename T>
T checked(Result<T> result) {
    if (!result.ok()) throw std::runtime_error(result.message);
    return std::move(*result.value);
}

Items readExchange(const std::string& path) {
    const auto ext = suffix(path);
    if (ext == "step" || ext == "stp") return checked(CadExchange::importStep(path));
    if (ext == "iges" || ext == "igs") return checked(CadExchange::importIges(path));
    if (ext == "stl") return checked(CadExchange::importStl(path));
    if (ext == "obj") return checked(CadExchange::importObj(path));
    if (ext == "brep") {
        return {{QFileInfo(QString::fromStdString(path)).completeBaseName().toStdString(),
                 checked(CadExchange::importBrep(path))}};
    }
    throw std::runtime_error("Unsupported input format: " + ext.toStdString());
}

BatchModel loadModel(const std::string& path) {
    BatchModel model;
    if (brand::isNativeProjectPath(path)) {
        std::string error;
        if (!WorkspaceArchive::loadBundleFromFile(path, model.workspace, &error)) throw std::runtime_error(error);
        auto appendPart = [&](const PartDocument& part, const AssemblyComponent* component,
                              const RigidTransform& placement) {
            for (const auto& body : part.activeBodies()) {
                const auto displayTag = part.layers().allObjectProps().contains(body.bodyTag)
                    ? body.bodyTag : body.ownerFeatureTag;
                const auto props = part.layers().objectProps(displayTag);
                auto name = body.name.empty() ? part.partName() : body.name;
                auto color = props.hasCustomColor ? props.color : part.material().baseColor;
                if (component) {
                    name = component->instanceName + "/" + name;
                    if (component->useOverrideColor) color = component->overrideColor;
                }
                model.items.push_back({name, body.brep, color, true, placement});
                model.materials.push_back(&part.material());
            }
        };
        std::set<const PartDocument*> instanced;
        for (const auto& assembly : model.workspace.assemblies) {
            if (!assembly) continue;
            const bool exploded = assembly->isExplodedViewActive();
            auto restore = qScopeGuard([&] { assembly->setExplodedViewActive(exploded); });
            assembly->setExplodedViewActive(false);
            for (const auto& component : assembly->components()) {
                if (!component.part) continue;
                instanced.insert(component.part.get());
                const auto* ancestor = &component;
                while (ancestor && !ancestor->suppressed) ancestor = assembly->findComponent(ancestor->parentComponentTag);
                if (!ancestor && !component.isSubAssemblyNode)
                    appendPart(*component.part, &component, assembly->effectiveTransform(component));
            }
        }
        for (const auto& part : model.workspace.parts) {
            if (part && !instanced.contains(part.get())) appendPart(*part, nullptr, RigidTransform::identity());
        }
    } else {
        model.items = readExchange(path);
        model.materials.assign(model.items.size(), &MaterialLibrary::defaultMaterial());
    }
    if (model.items.empty()) throw std::runtime_error("Input contains no bodies");
    for (auto& item : model.items) {
        const auto& xf = item.placement;
        if (xf.rot != RigidTransform::identity().rot || xf.trans.x != 0 || xf.trans.y != 0 || xf.trans.z != 0) {
            item.body = item.body.transformed(xf);
            item.placement = RigidTransform::identity();
        }
        if (item.body.isNull()) throw std::runtime_error("Input contains a null body: " + item.name);
    }
    return model;
}

std::shared_ptr<PartDocument> makeImportedPart(const Items& items, const std::string& name) {
    auto part = std::make_shared<PartDocument>(name);
    std::vector<SafeTag> tags;
    for (const auto& item : items) {
        FeatureRecord feature;
        feature.kind = FeatureKind::ImportedBody;
        feature.name = item.name;
        feature.importedSourceBody = item.body;
        tags.push_back(part->addFeature(std::move(feature), false));
    }
    std::string error;
    if (part->regenerateAll(&error) != ErrorCode::Ok) throw std::runtime_error(error);
    for (size_t i = 0; i < items.size(); ++i) {
        if (!items[i].hasColor) continue;
        auto props = part->layers().objectProps(tags[i]);
        props.hasCustomColor = true;
        props.color = items[i].color;
        part->layers().setObjectProps(tags[i], props);
    }
    return part;
}

void writeModel(const BatchModel& model, const std::string& path, const std::string& partName) {
    const auto ext = suffix(path);
    const auto& items = model.items;
    std::string error;
    ErrorCode result;
    if (ext == "step" || ext == "stp") {
        result = CadExchange::exportStep(path, items, StepSchemaVersion::AP242, &error);
    } else if (ext == "iges" || ext == "igs") {
        result = CadExchange::exportIges(path, items, &error);
    } else if (ext == "obj") {
        result = CadExchange::exportObj(path, items, 0.05, &error);
    } else if (ext == "stl") {
        std::vector<BrepBody> bodies;
        for (const auto& item : items) bodies.push_back(item.body);
        result = CadExchange::exportStl(path, bodies, true, 0.05, &error);
    } else if (ext == "brep") {
        BrepBody body = items.front().body;
        if (items.size() > 1) {
            BRep_Builder builder;
            TopoDS_Compound compound;
            builder.MakeCompound(compound);
            for (const auto& item : items) builder.Add(compound, item.body.shape());
            body = BrepBody(compound);
        }
        result = CadExchange::exportBrep(path, body, &error);
    } else if (brand::isNativeProjectPath(path)) {
        WorkspaceBundle bundle = model.workspace;
        if (bundle.parts.empty() && bundle.assemblies.empty()) {
            bundle.parts.push_back(makeImportedPart(items, partName));
            bundle.tabs.push_back({"part_0", partName, WorkspaceTabKind::Part, 0, -1, -1});
        }
        if (!WorkspaceArchive::saveBundleToFile(path, bundle, &error)) throw std::runtime_error(error);
        return;
    } else if (ext == "dxf" || ext == "pdf") {
        const auto part = makeImportedPart(items, partName);
        DrawingSheet sheet;
        sheet.sheetName = partName;
        BoundingBox3D bounds;
        for (const auto& item : items) bounds.expand(item.body.boundingBox());
        const Vec2 paper = sheet.paperDimensionsMm();
        const double scale = std::min(paper.x, paper.y) * 0.28 / std::max(1.0, bounds.diagonal());
        DraftingEngine::createStandardThreeViewsAndIso(sheet, *part, scale, true);
        result = ext == "dxf" ? DraftingEngine::exportSheetToDxf(sheet, path, &error)
                              : DraftingEngine::exportSheetToPdf(sheet, path, &error);
    } else {
        throw std::runtime_error("Unsupported output format: " + ext.toStdString());
    }
    if (result != ErrorCode::Ok) throw std::runtime_error(error.empty() ? "Export failed" : error);
}

Json inspectBody(const ImportedStepItem& item, const MassProperties& mass, const EngineeringMaterial& material) {
    const auto geometry = AnalysisOps::examineGeometry(item.body);
    const auto radius = AnalysisOps::computeMinimumRadiusCheck(item.body);
    const auto& cog = mass.centerOfGravity;
    Json defects = Json::array();
    for (const auto& defect : geometry.defects) {
        const auto& point = defect.locationWorld;
        defects.push_back({{"subshapeIndex", defect.subshapeIndex}, {"locationMm", {point.x, point.y, point.z}},
                           {"metricValue", defect.metricValue},
                           {"description", defect.descriptionZh}});
    }
    return {{"name", item.name}, {"faces", item.body.faceCount()}, {"edges", item.body.edgeCount()},
            {"massProperties", {{"material", material.id}, {"volumeMm3", mass.volumeMm3}, {"massKg", mass.massKg},
                                {"surfaceAreaMm2", mass.surfaceAreaMm2}, {"centerOfGravityMm", {cog.x, cog.y, cog.z}},
                                {"inertiaTensorKgMm2", mass.inertiaTensorKgMm2}}},
            {"geometry", {{"passedClean", geometry.passedClean}, {"bRepCheckValid", geometry.bRepCheckValid},
                          {"isClosedWatertightSolid", geometry.isClosedWatertightSolid},
                          {"openFreeEdgeCount", geometry.openFreeEdgeCount}, {"tinyEdgeCount", geometry.tinyEdgeCount},
                          {"tinyFaceCount", geometry.tinyFaceCount}, {"invalidShapeCount", geometry.invalidShapeCount},
                          {"defects", std::move(defects)}}},
            {"minimumRadius", {{"foundConcave", radius.foundConcave}, {"minConcaveRadiusMm", radius.minConcaveRadiusMm},
                               {"minConcaveFaceIndex", radius.minConcaveFaceIndex}, {"minOverallRadiusMm", radius.minOverallRadiusMm},
                               {"minOverallFaceIndex", radius.minOverallFaceIndex},
                               {"maxRecommendedEndmillDiaMm", radius.maxRecommendedEndmillDiaMm}}}};
}

int runBatch(const QStringList& args) {
    const bool inspect = args[1] == "--inspect";
    Json report = {{"status", "error"}, {"input", args.value(2).toStdString()}};
    if (!inspect) report["output"] = args.value(3).toStdString();
    try {
        if (args.size() != (inspect ? 3 : 4)) {
            throw std::runtime_error(inspect ? "Usage: --inspect <inputPath>" : "Usage: --convert <inputPath> <outputPath>");
        }
        // OCCT's STEP/IGES writers normally print transfer statistics to stdout.
        auto* stdoutBuffer = std::cout.rdbuf(std::cerr.rdbuf());
        auto restoreStdout = qScopeGuard([&] { std::cout.rdbuf(stdoutBuffer); });
        auto messenger = Message::DefaultMessenger();
        messenger->ChangePrinters().Clear();
        messenger->AddPrinter(new Message_PrinterOStream("cerr", false, Message_Warning));
        const auto model = loadModel(args[2].toStdString());
        double volume = 0.0;
        if (inspect) report["bodies"] = Json::array();
        for (size_t i = 0; i < model.items.size(); ++i) {
            const auto& item = model.items[i];
            const auto& material = *model.materials[i];
            const auto mass = AnalysisOps::computeMassProperties(item.body, material);
            volume += mass.volumeMm3;
            if (inspect) report["bodies"].push_back(inspectBody(item, mass, material));
        }
        if (!inspect) writeModel(model, args[3].toStdString(), QFileInfo(args[2]).completeBaseName().toStdString());
        report["status"] = "ok";
        report["bodyCount"] = model.items.size();
        report["volumeMm3"] = volume;
    } catch (const std::exception& ex) {
        report["error"] = ex.what();
    }
    std::cout << report.dump(2, ' ', false, Json::error_handler_t::replace) << '\n';
    return report["status"] == "ok" ? 0 : 1;
}
} // namespace

int main(int argc, char* argv[]) {
    QGuiApplication app(argc, argv); // Enables QPdfWriter font & page layout engine in CLI mode
    app.setApplicationDisplayName(QString::fromUtf8(ugnx::brand::kProductEn));
    app.setApplicationVersion(ugnx::brand::version());
    const auto args = app.arguments();
    if (args.value(1) == "--convert" || args.value(1) == "--inspect") return runBatch(args);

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
    doc.saveToUgnxFile((root / "bracket.rgcad").string());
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
