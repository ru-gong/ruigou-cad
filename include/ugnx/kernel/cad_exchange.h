#pragma once

#include "ugnx/core/types.h"
#include "ugnx/kernel/brep_body.h"
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace ugnx {

class AssemblyDocument;
class PartDocument;

struct ImportedStepItem {
    std::string name;
    BrepBody body;
    ColorRgba color = ColorRgba::fromRgb8(176, 186, 198);
    bool hasColor = false;
    RigidTransform placement = RigidTransform::identity();
    std::map<int, ColorRgba> faceColors{};
};

struct StepHierarchyImportResult {
    bool isAssemblyStructure = false;
    std::shared_ptr<AssemblyDocument> assembly;
    std::vector<std::shared_ptr<PartDocument>> uniqueParts;
    std::vector<ImportedStepItem> flatItems;
};

enum class StepImportStatus { Complete, PartialWithWarnings, Failed, UnknownUnits, Cancelled };

struct StepImportReport {
    StepImportStatus status = StepImportStatus::Complete;
    std::string detectedLengthUnit = "mm";
    double unitScaleToMm = 1.0;
    // Count distinct leaf prototypes and their expanded placements separately.
    int sourceDefinitions = 0;
    int importedDefinitions = 0;
    int skippedEmptyPrototypes = 0;
    int failedDefinitions = 0;
    int sourceOccurrences = 0;
    int importedOccurrences = 0;
    std::vector<std::string> warnings{};
};

struct ImportedCurve2D {
    enum class Kind {
        Line,
        Arc,
        Circle,
        Polyline,
    };
    Kind kind = Kind::Line;
    Vec2 p1{0.0, 0.0};
    Vec2 p2{0.0, 0.0};
    Vec2 center{0.0, 0.0};
    double radius = 0.0;
    double startAngleRad = 0.0;
    double endAngleRad = 0.0;
    bool closed = false;
    std::vector<Vec2> points;
    std::string layerName;
};

enum class StepSchemaVersion {
    AP203,
    AP214,
    AP242,
};

struct StepExportPrototype {
    std::string prototypeId;
    std::string partName;
    std::vector<BrepBody> bodies;
    ColorRgba baseColor{0.72f, 0.75f, 0.78f, 1.0f};
    bool hasBaseColor = false;
    // Optional entries parallel to bodies. Face indices are 1-based within each body.
    std::vector<std::vector<std::pair<int, ColorRgba>>> bodyFaceColors{};
};

struct StepExportOccurrence {
    std::string instanceName;
    int parentOccurrenceIndex = -1; // Zero-based occurrence index, or -1 for a child of the root.
    bool isSubAssembly = false;
    std::string prototypeId;        // Required for leaf occurrences.
    RigidTransform localTransform = RigidTransform::identity();
    ColorRgba overrideColor{};
    bool hasOverrideColor = false;
};

class CadExchange {
public:
    // Multi-body / XCAF color+name aware STEP import & export (TKXDESTEP / TKDESTEP)
    static Result<std::vector<ImportedStepItem>> importStep(
        const std::string& filePath, StepImportReport* reportOut = nullptr);
    static Result<StepHierarchyImportResult> importStepToAssembly(
        const std::string& filePath, StepImportReport* reportOut = nullptr);
    static Result<StepHierarchyImportResult> importStepHierarchy(
        const std::string& filePath, StepImportReport* reportOut = nullptr);
    static ErrorCode exportStep(
        const std::string& filePath,
        const std::vector<ImportedStepItem>& items,
        StepSchemaVersion schema = StepSchemaVersion::AP242,
        std::string* errorOut = nullptr);
    static ErrorCode exportStepHierarchy(
        const std::string& filePath,
        const std::string& rootAssemblyName,
        const std::vector<StepExportPrototype>& prototypes,
        const std::vector<StepExportOccurrence>& occurrences,
        StepSchemaVersion schema = StepSchemaVersion::AP242,
        std::string* errorOut = nullptr);

    // IGES 5.3 import & export (TKDEIGES)
    static Result<std::vector<ImportedStepItem>> importIges(const std::string& filePath);
    static ErrorCode exportIges(
        const std::string& filePath,
        const std::vector<ImportedStepItem>& items,
        std::string* errorOut = nullptr);

    // Native OCCT .brep import & export
    static Result<BrepBody> importBrep(const std::string& filePath);
    static ErrorCode exportBrep(const std::string& filePath, const BrepBody& body, std::string* errorOut = nullptr);

    static Result<std::vector<ImportedStepItem>> importStl(const std::string& filePath);
    static Result<std::vector<ImportedStepItem>> importStl(const std::string& filePath, int maxPlanarTriangles);
    static Result<std::vector<ImportedStepItem>> importObj(const std::string& filePath);
    static Result<std::vector<ImportedCurve2D>> importDxfCurves2D(const std::string& filePath);

    // STL & Wavefront OBJ mesh export for 3D printing / visualization
    static ErrorCode exportStl(
        const std::string& filePath,
        const std::vector<BrepBody>& bodies,
        bool binaryMode = true,
        double linearDeflectionMm = 0.05,
        std::string* errorOut = nullptr);

    static ErrorCode exportObj(
        const std::string& filePath,
        const std::vector<ImportedStepItem>& items,
        double linearDeflectionMm = 0.05,
        std::string* errorOut = nullptr);
};

} // namespace ugnx
