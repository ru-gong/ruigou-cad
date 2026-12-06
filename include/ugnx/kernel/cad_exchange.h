#pragma once

#include "ugnx/core/types.h"
#include "ugnx/kernel/brep_body.h"
#include <string>
#include <vector>

namespace ugnx {

struct ImportedStepItem {
    std::string name;
    BrepBody body;
    ColorRgba color = ColorRgba::fromRgb8(176, 186, 198);
    bool hasColor = false;
    RigidTransform placement = RigidTransform::identity();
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

class CadExchange {
public:
    // Multi-body / XCAF color+name aware STEP import & export (TKXDESTEP / TKDESTEP)
    static Result<std::vector<ImportedStepItem>> importStep(const std::string& filePath);
    static ErrorCode exportStep(
        const std::string& filePath,
        const std::vector<ImportedStepItem>& items,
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
