#pragma once

#include "ugnx/kernel/creo_bridge.h"

#include <QString>
#include <nlohmann/json_fwd.hpp>

namespace ugnx::creo_detail {

struct CreoCgfSummary;

// Jobs are claimed in index order. A false result stops scheduling new work.
bool runParallel(std::size_t count, const std::function<bool(std::size_t)>& job);

// Filter runaway STEP carrier faces from both fresh and cached prototypes.
void sanitizeDecodedCreoItems(std::vector<ImportedStepItem>& items, const std::string& logicalName,
                              std::vector<std::string>& warnings, const CreoCgfSummary* cgf = nullptr);

bool needsCreoCgfUpgrade(const CreoModelEntry& model, const std::vector<ImportedStepItem>& items,
                         const CreoCgfSummary& cgf);

bool makeStepGeometry(BrepBody& body, const std::atomic<bool>* flag);

Result<std::vector<ImportedStepItem>> decodeTessellations(
    const nlohmann::json& doc, double unitScaleToMm, const std::string& stlPath,
    const std::atomic<bool>* cancelFlag, bool makePlanarStepFaces = true);

// A nonempty stepPath requests an explicit STEP export instead of constructing
// application documents. Both paths consume the same part and instance data.
Result<CreoDirectImportOutput> decodeLocalProject(
    const CreoFolderScanResult& scan, const CreoModelEntry& root, const CreoBridgeConfig& cfg,
    const std::string& executable, const QString& cacheBase, const std::atomic<bool>* cancelFlag,
    const std::function<void(const std::string&)>& onStage, const QString& stepPath = {});

} // namespace ugnx::creo_detail
