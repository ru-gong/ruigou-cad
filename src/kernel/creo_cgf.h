#pragma once

#include "ugnx/kernel/cad_exchange.h"

#include <atomic>
#include <cstddef>
#include <string>
#include <vector>

class Poly_Triangulation;

namespace ugnx::creo_detail {

struct CreoCgfSummary {
    bool hasCgf = false;
    std::size_t topLevelCurveCount = 0;
    BoundingBox3D boundsMm;
};

CreoCgfSummary inspectCreoCgfSummary(const std::string& absolutePath,
                                     const std::atomic<bool>* cancelFlag = nullptr);

BoundingBox3D creoTriangulationBounds(const Poly_Triangulation& mesh);

Result<std::vector<ImportedStepItem>> reconstructCreoCgfPart(
    const std::string& absolutePath, const std::string& partName,
    const std::atomic<bool>* cancelFlag = nullptr);

} // namespace ugnx::creo_detail
