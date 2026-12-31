#include "ugnx/core/brand_identity.h"
#include "ugnx/assembly/assembly_doc.h"
#include "ugnx/core/workspace_archive.h"
#include "ugnx/drafting/drawing_sheet.h"
#include "ugnx/feature/part_document.h"
#include "ugnx/kernel/analysis_ops.h"
#include "ugnx/kernel/cad_exchange.h"
#include "ugnx/kernel/creo_bridge.h"
#include "ugnx/sketch/sketch_solver.h"

#include <BRepBndLib.hxx>
#include <BRep_Builder.hxx>
#include <Bnd_Box.hxx>
#include <Message.hxx>
#include <Message_PrinterOStream.hxx>
#include <TopoDS_Compound.hxx>
#include <QFile>
#include <QFileInfo>
#include <QGuiApplication>
#include <QScopeGuard>
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <set>
#include <stdexcept>
#include <string_view>

namespace ugnx {
std::pair<std::vector<StepExportPrototype>, std::vector<StepExportOccurrence>> buildStepHierarchy(
    const std::vector<std::shared_ptr<AssemblyDocument>>& assemblies,
    const std::vector<std::shared_ptr<PartDocument>>& parts, std::string& rootName);
}

namespace {
using namespace ugnx;
using Json = nlohmann::json;
using Items = std::vector<ImportedStepItem>;

constexpr auto usage = R"(Usage:
  rgcad-cli --help | -h
  rgcad-cli --inspect <input> [--creo-bridge <url>] [--part <nameOrIdx>] [--assembly <nameOrIdx>] [--strict] [--require-solid]
  rgcad-cli --bom <input> [output.csv] [--creo-bridge <url>] [--overwrite]
  rgcad-cli --compare <revA> <revB> [--creo-bridge <url>] [--max-dist <mm>] [--tol <mm>]
  rgcad-cli --convert <input> <output> [--creo-bridge <url>] [--overwrite]
  rgcad-cli --demo [outDir]

Inputs: .rgcad, STEP, IGES, BREP, STL, OBJ. Conversion also supports DXF and PDF output.
Inspect, BOM, compare and convert open Creo folders, .asm, .prt and Creo View .pvz
directly using the shared local cache. Numeric revisions select the latest version.
RUIGOU_CADMPEG_EXE overrides the local executable. RUIGOU_CREO_MODE accepts
local (default), local_only or remote. To send .asm/.prt models to Windows,
use --creo-bridge <url> for one command or set remote mode and
RUIGOU_CREO_BRIDGE_URL. The bridge applies to both Creo inputs in a comparison.
RUIGOU_CREO_BRIDGE_TOKEN supplies the optional token. Creo View .pvz is local only.
Inspect selects by exact name or zero-based index. With both selectors, inspect only
occurrences of the part in the named assembly. Dimensions are in millimetres.
Strict inspection exits 2 when any body fails the solid or import checks.
BOM groups unsuppressed occurrences by prototype, with local blank dimensions.
Compare uses design coordinates, a 50 mm search limit and 0.10 mm tolerance by default.
Batch results go to stdout as JSON. Usage and processing errors exit 1.
Conversion and CSV export protect nonempty files. Demo writes bracket files to
outDir (default: current directory).
)";

struct Options {
    QString command;
    QStringList paths;
    QString part, assembly, creoBridge;
    bool strict = false, overwrite = false;
    double maxDistanceMm = 50.0, toleranceMm = 0.10;
};

Options parseOptions(int argc, char* argv[]) {
    Options options;
    if (argc < 2) throw std::invalid_argument("Missing command");
    int first = 1;
    std::set<QString> seen;
    if (std::string_view(argv[first]) == "--creo-bridge") {
        if (argc < 4 || !argv[2][0] || argv[2][0] == '-')
            throw std::invalid_argument("Expected --creo-bridge <url> followed by a command");
        options.creoBridge = QString::fromLocal8Bit(argv[2]);
        seen.insert("--creo-bridge");
        first += 2;
    }
    const auto command = QString::fromLocal8Bit(argv[first]);
    options.command = command;
    const bool inspect = command == "--inspect", compare = command == "--compare";
    const bool convert = command == "--convert", bom = command == "--bom", demo = command == "--demo";
    const bool batch = inspect || compare || convert || bom;
    if (!batch && !demo)
        throw std::invalid_argument("Unknown command: " + command.toStdString());
    if (!options.creoBridge.isEmpty() && !batch)
        throw std::invalid_argument("--creo-bridge requires --inspect, --bom, --compare or --convert");
    for (int i = first + 1; i < argc; ++i) {
        const QString arg = QString::fromLocal8Bit(argv[i]);
        if (arg.isEmpty()) throw std::invalid_argument("Empty argument");
        if (!arg.startsWith('-')) {
            options.paths.push_back(arg);
            continue;
        }
        if (!seen.insert(arg).second) throw std::invalid_argument("Duplicate option: " + arg.toStdString());
        auto value = [&]() {
            if (++i == argc || argv[i][0] == '-' || !argv[i][0])
                throw std::invalid_argument("Missing value for " + arg.toStdString());
            return QString::fromLocal8Bit(argv[i]);
        };
        if (batch && arg == "--creo-bridge") options.creoBridge = value();
        else if (inspect && arg == "--part") options.part = value();
        else if (inspect && arg == "--assembly") options.assembly = value();
        else if (inspect && (arg == "--strict" || arg == "--require-solid")) options.strict = true;
        else if ((convert || bom) && arg == "--overwrite") options.overwrite = true;
        else if (compare && (arg == "--max-dist" || arg == "--tol")) {
            bool ok = false;
            const double mm = value().toDouble(&ok);
            if (!ok || !std::isfinite(mm) || mm < 0 || (arg == "--max-dist" && mm == 0))
                throw std::invalid_argument("Invalid distance for " + arg.toStdString());
            (arg == "--tol" ? options.toleranceMm : options.maxDistanceMm) = mm;
        } else throw std::invalid_argument("Unknown option: " + arg.toStdString());
    }
    const int required = demo ? 0 : (convert || compare ? 2 : 1);
    if (options.paths.size() < required || options.paths.size() > required + (demo || bom ? 1 : 0))
        throw std::invalid_argument("Incorrect number of paths for " + command.toStdString());
    return options;
}

void checkDestination(const QString& input, const QString& output, bool overwrite) {
    namespace fs = std::filesystem;
    const auto source = QFileInfo(input).filesystemFilePath();
    const auto target = QFileInfo(output).filesystemFilePath();
    if (fs::weakly_canonical(source) == fs::weakly_canonical(target) ||
        (fs::exists(target) && fs::equivalent(source, target)))
        throw std::runtime_error("Input and output must be different files");
    if (fs::exists(target)) {
        if (!fs::is_regular_file(target)) throw std::runtime_error("Output must be a regular file");
        if (!overwrite && fs::file_size(target) != 0)
            throw std::runtime_error("Output already exists, use --overwrite: " + output.toStdString());
    }
}

// Keep prototype-local geometry until the consumer needs placed geometry.
// One occurrence can contain several bodies but counts once on the BOM.
struct Occurrence {
    std::string prototypeKey;
    std::string partName;
    const EngineeringMaterial* material = &MaterialLibrary::defaultMaterial();
    MaterialSource materialSource = MaterialSource::DefaultAssumed;
    Items items;
};

struct BatchModel {
    std::string displayName;
    WorkspaceBundle workspace;
    std::vector<Occurrence> occurrences;
    StepImportReport importReport;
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
    const auto ext = effectiveCadExtensionLower(path);
    if (ext == "iges") return checked(CadExchange::importIges(path));
    if (ext == "stl") return checked(CadExchange::importStl(path));
    if (ext == "obj") return checked(CadExchange::importObj(path));
    if (ext == "brep") {
        return {{parseCreoFilename(path).displayStem, checked(CadExchange::importBrep(path))}};
    }
    throw std::runtime_error("Unsupported input format: " + ext);
}

template<typename Container, typename Name>
size_t selectIndex(const Container& values, const QString& selector, Name name) {
    bool numeric = false;
    const auto index = selector.toULongLong(&numeric);
    if (numeric && index < values.size() && name(values[index]).has_value()) return index;
    std::optional<size_t> found;
    for (size_t i = 0; i < values.size(); ++i) {
        if (name(values[i]) != selector.toStdString()) continue;
        if (found) throw std::runtime_error("Ambiguous selection, use a zero-based index: " + selector.toStdString());
        found = i;
    }
    if (!found) throw std::runtime_error("No matching document: " + selector.toStdString());
    return *found;
}

void collectWorkspace(BatchModel& model, const Options& options) {
    const auto& workspace = model.workspace;
    auto appendPart = [&](const PartDocument& part, const AssemblyComponent* component,
                          const RigidTransform& placement) {
        Occurrence occurrence{part.prototypeUuid(), part.partName(), &part.material(), part.materialSource()};
        for (const auto& body : part.activeBodies()) {
            if (body.isCurve && options.command == "--bom") continue;
            const auto displayTag = part.layers().allObjectProps().contains(body.bodyTag)
                ? body.bodyTag : body.ownerFeatureTag;
            const auto props = part.layers().objectProps(displayTag);
            auto name = body.name.empty() ? part.partName() : body.name;
            auto color = props.hasCustomColor ? props.color : part.material().baseColor;
            if (component) {
                name = component->instanceName + "/" + name;
                if (component->useOverrideColor) color = component->overrideColor;
            }
            occurrence.items.push_back({name, body.brep, color, true, placement, props.faceColors});
        }
        if (!occurrence.items.empty()) model.occurrences.push_back(std::move(occurrence));
    };
    const AssemblyDocument* selectedAssembly = nullptr;
    if (!options.assembly.isEmpty()) {
        const auto index = selectIndex(workspace.assemblies, options.assembly, [](const auto& assembly)
                -> std::optional<std::string> {
            if (!assembly) return {};
            return assembly->name();
        });
        selectedAssembly = workspace.assemblies[index].get();
    }
    const PartDocument* selectedPart = nullptr;
    if (!options.part.isEmpty()) {
        // Embedded assembly prototypes need not have their own open part tab.
        auto prototypes = workspace.parts;
        std::set<const PartDocument*> known;
        for (const auto& part : prototypes) known.insert(part.get());
        for (const auto& assembly : workspace.assemblies) {
            if (!assembly || (selectedAssembly && selectedAssembly != assembly.get())) continue;
            for (const auto& c : assembly->components()) {
                if (c.part && !c.isSubAssemblyNode && known.insert(c.part.get()).second) prototypes.push_back(c.part);
            }
        }
        const auto index = selectIndex(prototypes, options.part, [](const auto& part) -> std::optional<std::string> {
            if (!part) return {};
            return part->partName();
        });
        selectedPart = prototypes[index].get();
        if (!selectedAssembly) {
            appendPart(*selectedPart, nullptr, RigidTransform::identity());
            return;
        }
    }
    std::set<const PartDocument*> instanced;
    for (const auto& assembly : workspace.assemblies) {
        if (!assembly || (selectedAssembly && selectedAssembly != assembly.get())) continue;
        for (const auto& component : assembly->components()) {
            if (!component.part) continue;
            instanced.insert(component.part.get()); // Suppressed prototypes must not reappear as standalone tabs.
            if (component.isSubAssemblyNode || assembly->isEffectivelySuppressed(component) ||
                (selectedPart && component.part.get() != selectedPart)) continue;
            appendPart(*component.part, &component, assembly->designWorldTransform(component));
        }
    }
    if (!selectedAssembly) {
        for (const auto& part : workspace.parts) {
            if (part && instanced.insert(part.get()).second) appendPart(*part, nullptr, RigidTransform::identity());
        }
    }
}

BatchModel loadModel(const QString& input, const Options& options) {
    BatchModel model;
    auto path = input.toStdString();
    std::optional<StepHierarchyImportResult> hierarchy;
    QString temporaryStep;
    std::vector<std::string> creoWarnings;
    auto cleanup = qScopeGuard([&] {
        if (!temporaryStep.isEmpty()) QFile::remove(temporaryStep);
    });
    if (QFileInfo(input).isDir() || isCreoNativeModelPath(path)) {
        const auto scan = checked(scanCreoPath(path));
        if (!scan.rankedRootLogicalNames.empty()) {
            auto cfg = loadCreoBridgeConfigFromSettings();
            if (!options.creoBridge.isEmpty()) {
                cfg.mode = CreoTranslateMode::RemoteBridgeOnly;
                cfg.endpointUrl = options.creoBridge.toStdString();
            }
            const auto& root = scan.rankedRootLogicalNames.front();
            if (cfg.mode == CreoTranslateMode::RemoteBridgeOnly) {
                auto out = checked(translateCreoToCachedStep(scan, root, cfg));
                path = std::move(out.stepFilePath);
                if (!cfg.useLocalCache) temporaryStep = QString::fromStdString(path);
                model.displayName = std::move(out.modelDisplayName);
                creoWarnings = std::move(out.warnings);
            } else {
                auto out = checked(importCreoDirectly(scan, root, cfg));
                model.displayName = std::move(out.modelDisplayName);
                model.importReport.detectedLengthUnit = "mm";
                creoWarnings = std::move(out.warnings);
                hierarchy = std::move(out.hierarchy);
            }
        } else if (!scan.neutralStepCandidates.empty()) {
            path = scan.neutralStepCandidates.front();
        } else {
            throw std::runtime_error("No Creo models or STEP files in this folder");
        }
        if (options.command == "--convert")
            checkDestination(hierarchy ? input : QString::fromStdString(path), options.paths.at(1), options.overwrite);
    }
    const bool fromCreo = !model.displayName.empty();
    if (!fromCreo) {
        const auto parsed = parseCreoFilename(path);
        model.displayName = parsed.displayStem.empty() ? QFileInfo(input).completeBaseName().toStdString() : parsed.displayStem;
    }
    Items flat;
    if (!hierarchy && effectiveCadExtensionLower(path) == "step")
        hierarchy = checked(CadExchange::importStepToAssembly(path, &model.importReport));
    if (hierarchy) {
        if (!creoWarnings.empty()) {
            auto& report = model.importReport;
            report.warnings.insert(report.warnings.begin(), creoWarnings.begin(), creoWarnings.end());
            if (report.status == StepImportStatus::Complete) report.status = StepImportStatus::PartialWithWarnings;
        }
        if (hierarchy->assembly) {
            if (fromCreo) hierarchy->assembly->setName(model.displayName);
            model.workspace.parts = std::move(hierarchy->uniqueParts);
            model.workspace.tabs.push_back({"assembly_0", hierarchy->assembly->name(), WorkspaceTabKind::Assembly, -1, 0, -1});
            model.workspace.assemblies.push_back(std::move(hierarchy->assembly));
        } else {
            flat = std::move(hierarchy->flatItems);
            if (fromCreo && flat.size() == 1) flat.front().name = model.displayName;
        }
    } else if (brand::isNativeProjectPath(path)) {
        std::string error;
        if (!WorkspaceArchive::loadBundleFromFile(path, model.workspace, &error)) throw std::runtime_error(error);
    } else {
        flat = readExchange(path);
        model.importReport.detectedLengthUnit = "unspecified";
    }
    if (!flat.empty()) {
        if (!options.assembly.isEmpty()) throw std::runtime_error("No assembly in this input");
        std::optional<size_t> selected;
        if (!options.part.isEmpty()) {
            selected = selectIndex(flat, options.part, [](const auto& item) -> std::optional<std::string> {
                return item.name;
            });
        }
        for (size_t i = 0; i < flat.size(); ++i) {
            if (selected && i != *selected) continue;
            Occurrence part{"body-" + std::to_string(i), flat[i].name};
            part.items.push_back(std::move(flat[i]));
            model.occurrences.push_back(std::move(part));
        }
    } else collectWorkspace(model, options);
    if (model.occurrences.empty() && options.command != "--bom") throw std::runtime_error("Input contains no bodies");
    return model;
}

Items worldItems(const BatchModel& model) {
    Items items;
    for (const auto& occurrence : model.occurrences) {
        for (auto item : occurrence.items) {
            item.body = checked(item.body.tryTransformed(item.placement));
            item.placement = RigidTransform::identity();
            items.push_back(std::move(item));
        }
    }
    return items;
}

BrepBody combinedBody(const Items& items) {
    if (items.size() == 1) return items.front().body;
    BRep_Builder builder;
    TopoDS_Compound compound;
    builder.MakeCompound(compound);
    for (const auto& item : items) builder.Add(compound, item.body.shape());
    return BrepBody(compound);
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
        if (!items[i].hasColor && items[i].faceColors.empty()) continue;
        auto props = part->layers().objectProps(tags[i]);
        props.hasCustomColor = items[i].hasColor;
        props.faceColors = items[i].faceColors;
        props.color = items[i].color;
        part->layers().setObjectProps(tags[i], props);
    }
    return part;
}

void writeModel(const BatchModel& model, const std::string& path) {
    const auto& partName = model.displayName;
    const auto ext = suffix(path);
    const bool step = ext == "step" || ext == "stp";
    const bool hierarchy = step && !model.workspace.assemblies.empty();
    const auto items = hierarchy ? Items{} : worldItems(model);
    std::string error;
    ErrorCode result;
    if (hierarchy) {
        auto rootName = partName;
        const auto [prototypes, occurrences] =
            buildStepHierarchy(model.workspace.assemblies, model.workspace.parts, rootName);
        result = CadExchange::exportStepHierarchy(path, rootName, prototypes, occurrences,
                                                  StepSchemaVersion::AP242, &error);
    } else if (step) {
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
        result = CadExchange::exportBrep(path, combinedBody(items), &error);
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
        drafting_detail::bindSource(sheet, *part);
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

const char* sourceName(MaterialSource source) {
    switch (source) {
        case MaterialSource::SupplierDeclared: return "supplier_declared";
        case MaterialSource::UserConfirmed: return "user_confirmed";
        default: return "default_assumed";
    }
}

const char* statusName(StepImportStatus status) {
    switch (status) {
        case StepImportStatus::Complete: return "complete";
        case StepImportStatus::PartialWithWarnings: return "partial_with_warnings";
        case StepImportStatus::UnknownUnits: return "unknown_units";
        case StepImportStatus::Cancelled: return "cancelled";
        default: return "failed";
    }
}

BoundingBox3D localBounds(const BrepBody& body) {
    // Large parts may have display-mesh bounds inflated by tessellation tolerance.
    if (!body.isTriangulationOnlyMesh()) {
        try {
            Bnd_Box box;
            BRepBndLib::AddOptimal(body.shape(), box, false, false);
            if (!box.IsVoid() && !box.IsOpen()) {
                BoundingBox3D bounds;
                auto& a = bounds.minPt;
                auto& b = bounds.maxPt;
                box.Get(a.x, a.y, a.z, b.x, b.y, b.z);
                return bounds;
            }
        } catch (const Standard_Failure&) {
            // Retain diagnostics from the geometry check even if exact bounds fail.
        }
    }
    return body.boundingBox();
}

Json inspectBody(const ImportedStepItem& local, const Occurrence& part, bool complete) {
    const auto size = localBounds(local.body).size();
    const auto body = checked(local.body.tryTransformed(local.placement));
    const auto& material = *part.material;
    const auto mass = AnalysisOps::computeMassProperties(body, material);
    const auto geometry = AnalysisOps::examineGeometry(body);
    const bool mesh = body.isTriangulationOnlyMesh();
    const bool openSheet = !geometry.isClosedWatertightSolid && (body.isSheetBody() || geometry.openFreeEdgeCount);
    const bool ready = complete && geometry.passedClean && geometry.isClosedWatertightSolid && !openSheet;
    const auto radius = AnalysisOps::computeMinimumRadiusCheck(body);
    const auto& cog = mass.centerOfGravity;
    Json defects = Json::array();
    for (const auto& defect : geometry.defects) {
        const auto& point = defect.locationWorld;
        defects.push_back({{"subshapeIndex", defect.subshapeIndex}, {"locationMm", {point.x, point.y, point.z}},
                           {"metricValue", defect.metricValue},
                           {"description", defect.descriptionZh}});
    }
    return {{"name", local.name}, {"faces", body.faceCount()}, {"edges", body.edgeCount()},
            {"partName", part.partName}, {"prototypeKey", part.prototypeKey},
            {"blankSizeMm", {size.x, size.y, size.z}}, {"materialSource", sourceName(part.materialSource)},
            {"geometryKind", mesh ? "triangle_mesh" : geometry.isClosedWatertightSolid ? "closed_solid" : "open_sheet"},
            {"quotationReady", ready}, {"openSheet", openSheet},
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

bool inspectModel(Json& report, const BatchModel& model) {
    const bool complete = model.importReport.status == StepImportStatus::Complete;
    bool ready = complete;
    double volume = 0.0;
    auto& bodies = report["bodies"] = Json::array();
    for (const auto& part : model.occurrences) {
        for (const auto& item : part.items) {
            auto body = inspectBody(item, part, complete);
            ready = ready && body.at("quotationReady").get<bool>();
            volume += body.at("massProperties").at("volumeMm3").get<double>();
            for (const auto* key : {"geometryKind", "materialSource"}) {
                if (bodies.empty()) report[key] = body.at(key);
                else if (report[key] != body.at(key)) report[key] = "mixed";
            }
            bodies.push_back(std::move(body));
        }
    }
    report["bodyCount"] = bodies.size();
    report["volumeMm3"] = volume;
    report["quotationReady"] = ready;
    return ready;
}

void buildBom(Json& report, const BatchModel& model, const QString& csv) {
    DrawingSheet sheet;
    std::map<std::string, size_t> indices;
    auto& rows = report["rows"] = Json::array();
    double totalMass = 0.0;
    for (const auto& part : model.occurrences) {
        const auto [idx, first] = indices.try_emplace(part.prototypeKey, sheet.bomRows.size());
        if (first) {
            auto& row = sheet.bomRows.emplace_back();
            row.itemNumber = static_cast<int>(sheet.bomRows.size());
            row.prototypeKey = part.prototypeKey;
            row.partName = part.partName;
            row.partNumber = "RG-" + std::to_string(100 + row.itemNumber);
            row.materialName = part.material->nameZh;
            row.quantity = 0;
            BoundingBox3D bounds;
            for (const auto& item : part.items) {
                bounds.expand(localBounds(item.body));
                const auto mass = AnalysisOps::computeMassProperties(item.body, *part.material);
                row.unitMassKg += mass.massKg;
                row.unitVolumeMm3 += mass.volumeMm3;
                row.unitAreaMm2 += mass.surfaceAreaMm2;
            }
            const auto size = bounds.size();
            row.blankSizeMm = QStringLiteral("%1 × %2 × %3").arg(size.x, 0, 'g', 15)
                .arg(size.y, 0, 'g', 15).arg(size.z, 0, 'g', 15).toStdString();
            rows.push_back({{"itemNumber", row.itemNumber}, {"prototypeKey", row.prototypeKey},
                            {"partName", row.partName}, {"partNumber", row.partNumber},
                            {"material", part.material->id}, {"materialName", row.materialName},
                            {"materialSource", sourceName(part.materialSource)},
                            {"blankSizeMm", {size.x, size.y, size.z}}, {"unitVolumeMm3", row.unitVolumeMm3},
                            {"unitAreaMm2", row.unitAreaMm2}, {"unitMassKg", row.unitMassKg}});
        }
        auto& row = sheet.bomRows[idx->second];
        ++row.quantity;
        row.totalMassKg = row.unitMassKg * row.quantity;
        rows[idx->second]["quantity"] = row.quantity;
        rows[idx->second]["totalMassKg"] = row.totalMassKg;
        totalMass += row.unitMassKg;
    }
    report["rowCount"] = rows.size();
    report["totalQuantity"] = model.occurrences.size();
    report["totalMassKg"] = totalMass;
    if (!csv.isEmpty()) {
        std::string error;
        if (DraftingEngine::exportBomToCsv(sheet, csv.toStdString(), &error) != ErrorCode::Ok)
            throw std::runtime_error(error);
    }
}

Json deviationStats(const ScalarFieldStats& stats) {
    auto measured = [&](double mm) { return stats.validAreaMm2 > 0 ? Json(mm) : Json(nullptr); };
    return {{"rmsMm", measured(stats.rmsValue)}, {"p95Mm", measured(stats.p95Value)},
            {"maxDeviationMm", measured(stats.maxValue)}, {"coverageRatio", stats.coverageRatio},
            {"coveragePercent", stats.coverageRatio * 100.0}, {"unknownAreaMm2", stats.unknownAreaMm2},
            {"aboveToleranceAreaMm2", stats.aboveThresholdAreaMm2}, {"validSampleCount", stats.validSampleCount}};
}

void compareModels(Json& report, const BatchModel& a, const BatchModel& b, const Options& options) {
    const auto delta = AnalysisOps::computeBidirectionalDeviation(
        combinedBody(worldItems(a)), combinedBody(worldItems(b)), nullptr, options.maxDistanceMm, options.toleranceMm);
    report["inputB"] = options.paths.at(1).toStdString();
    report["importStatusB"] = statusName(b.importReport.status);
    report["detectedUnitB"] = b.importReport.detectedLengthUnit;
    report["warningsB"] = b.importReport.warnings;
    report["maxDistanceMm"] = options.maxDistanceMm;
    report["toleranceMm"] = options.toleranceMm;
    report["aToB"] = deviationStats(delta.aToB);
    report["bToA"] = deviationStats(delta.bToA);
    report["valid"] = delta.valid;
    report["message"] = delta.message;
    if (!delta.valid) throw std::runtime_error(delta.message);
    report["symmetricRmsMm"] = delta.symmetricRmsMm;
    report["maxAbsDeviationMm"] = delta.maxAbsDeviationMm;
}

int runBatch(const Options& options) {
    const auto& input = options.paths.front();
    const auto output = options.paths.value(1);
    Json report = {{"status", "error"}, {"input", input.toStdString()}};
    int exitCode = 0;
    try {
        if (!output.isEmpty() && options.command != "--compare") {
            report["output"] = output.toStdString();
            checkDestination(input, output, options.overwrite);
            if (options.command == "--convert" && QFileInfo(output).suffix().toLower() == "obj") {
                // The OBJ writer also publishes a material library next to the model.
                checkDestination(input, output.chopped(3) + "mtl", options.overwrite);
            }
        }
        // OCCT's STEP/IGES writers normally print transfer statistics to stdout.
        auto* stdoutBuffer = std::cout.rdbuf(std::cerr.rdbuf());
        auto restoreStdout = qScopeGuard([&] { std::cout.rdbuf(stdoutBuffer); });
        auto messenger = Message::DefaultMessenger();
        messenger->ChangePrinters().Clear();
        messenger->AddPrinter(new Message_PrinterOStream("cerr", false, Message_Warning));
        const auto model = loadModel(input, options);
        report["importStatus"] = statusName(model.importReport.status);
        report["detectedUnit"] = model.importReport.detectedLengthUnit;
        report["warnings"] = model.importReport.warnings;
        if (options.command == "--inspect") {
            if (!inspectModel(report, model) && options.strict) exitCode = 2;
        } else if (options.command == "--bom") {
            buildBom(report, model, output);
        } else if (options.command == "--compare") {
            compareModels(report, model, loadModel(output, options), options);
        } else {
            double volume = 0;
            size_t count = 0;
            for (const auto& part : model.occurrences) {
                for (const auto& item : part.items) {
                    ++count;
                    volume += AnalysisOps::computeMassProperties(item.body, *part.material).volumeMm3;
                }
            }
            writeModel(model, output.toStdString());
            report["bodyCount"] = count;
            report["volumeMm3"] = volume;
        }
        report["status"] = exitCode == 2 ? "rejected" : "ok";
    } catch (const std::exception& ex) {
        report["error"] = ex.what();
        if (options.command == "--inspect") {
            report["importStatus"] = "failed";
            report["quotationReady"] = false;
        }
        exitCode = 1;
    }
    std::cout << report.dump(2, ' ', false, Json::error_handler_t::replace) << '\n';
    return exitCode;
}

int runDemo(const std::filesystem::path& root) {
    std::filesystem::create_directories(root);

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

    std::string error;
    if (!doc.saveToUgnxFile((root / "bracket.rgcad").string(), &error) ||
        CadExchange::exportStep((root / "bracket.step").string(),
            {{doc.partName(), body->brep, doc.material().baseColor, true}}, StepSchemaVersion::AP242, &error) != ErrorCode::Ok ||
        CadExchange::exportStl((root / "bracket.stl").string(), {body->brep}, true, 0.05, &error) != ErrorCode::Ok)
        throw std::runtime_error(error);

    DrawingSheet sheet;
    drafting_detail::bindSource(sheet, doc);
    DraftingEngine::createStandardThreeViewsAndIso(sheet, doc, 1.0, true);
    if (DraftingEngine::exportSheetToDxf(sheet, (root / "bracket.dxf").string(), &error) != ErrorCode::Ok ||
        DraftingEngine::exportSheetToPdf(sheet, (root / "bracket.pdf").string(), &error) != ErrorCode::Ok)
        throw std::runtime_error(error);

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
} // namespace

int main(int argc, char* argv[]) {
    // Validate all options before Qt can consume flags, load plugins or create any files.
    if (argc == 2 && (std::string_view(argv[1]) == "--help" || std::string_view(argv[1]) == "-h")) {
        std::cout << usage;
        return 0;
    }
    Options options;
    try {
        options = parseOptions(argc, argv);
    } catch (const std::invalid_argument& ex) {
        std::cerr << ex.what() << '\n' << usage;
        return 1;
    }

    try {
        // Native text features and drawing exports both need Qt's font engine.
        if (qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM")) qputenv("QT_QPA_PLATFORM", "offscreen");
        QGuiApplication app(argc, argv);
        // Keep the CLI application identity consistent with the desktop application.
        app.setOrganizationName("RuGong");
        app.setApplicationName("RuGongCAD");
        app.setApplicationDisplayName(QString::fromUtf8(ugnx::brand::kProductEn));
        app.setApplicationVersion(ugnx::brand::version());
        if (options.command == "--demo")
            return runDemo(QFileInfo(options.paths.value(0, ".")).filesystemFilePath());
        return runBatch(options);
    } catch (const std::exception& ex) {
        std::cerr << ex.what() << '\n';
        return 1;
    }
}
