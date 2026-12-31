#pragma once

#include "ugnx/kernel/cad_exchange.h"

#include <atomic>
#include <cstdint>
#include <functional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace ugnx {

enum class CreoFileKind { Assembly, Part, Drawing, CreoViewPvz, NeutralStep, NeutralIges, MeshStl, MeshObj, Brep, Other };

struct ParsedCreoFilename {
    CreoFileKind kind = CreoFileKind::Other;
    std::string displayStem;
    std::string canonicalStem;
    std::string logicalName;
    int version = 0;
    bool hasVersionSuffix = false;
};

ParsedCreoFilename parseCreoFilename(const std::string& fileName);
bool isCreoNativeModelPath(const std::string& path);
bool isCreoEcadPassiveStem(std::string_view canonicalStem);
std::string effectiveCadExtensionLower(const std::string& filePath);

struct CreoModelEntry {
    std::string logicalName;
    std::string displayStem;
    CreoFileKind kind = CreoFileKind::Other;
    int latestVersion = 0;
    int totalVersionsFound = 1;
    std::string absolutePath;
    std::string relativePath;
    std::uint64_t fileSizeBytes = 0;
    std::int64_t modifiedEpochMs = 0;
    bool hasUgcHeader = false;
    bool isSkeletonModel = false;
    std::vector<std::string> referencedLogicalNames;
    int inDegree = 0;
    int transitiveRefCount = 0;
};

struct CreoFolderScanResult {
    std::string rootDirectory;
    std::string pinnedLogicalName;
    int totalCreoFilesScanned = 0;
    std::vector<CreoModelEntry> latestModels;
    std::vector<std::string> rankedRootLogicalNames;
    std::vector<std::string> neutralStepCandidates;
    bool skipEcadPassives = true;
};

Result<CreoFolderScanResult> scanCreoPath(const std::string& folderOrModelFilePath);
Result<CreoFolderScanResult> scanCreoPath(const std::string& folderOrModelFilePath,
                                         const std::atomic<bool>* cancelFlag);
Result<std::vector<std::uint8_t>> buildCreoPayloadZip(const CreoFolderScanResult& scan);

enum class CreoTranslateMode { LocalPreferred = 0, LocalOnly = 1, RemoteBridgeOnly = 2 };

struct CreoBridgeConfig {
    std::string endpointUrl = "http://127.0.0.1:18765";
    std::string authToken;
    int timeoutSec = 300;
    bool useLocalCache = true;
    std::string cacheDirectory;
    CreoTranslateMode mode = CreoTranslateMode::LocalPreferred;
    std::string localCadmpegPath;
    bool skipEcadPassives = true;
};

std::string findLocalCadmpegExecutable(const std::string& overridePath = {});
bool probeLocalCadmpeg(std::string* versionOut = nullptr, std::string* resolvedPathOut = nullptr,
                       const std::string& overridePath = {});

// The settings editor needs the saved values before process-local overrides.
CreoBridgeConfig loadStoredCreoBridgeConfig();
CreoBridgeConfig loadCreoBridgeConfigFromSettings();
void saveCreoBridgeConfigToSettings(const CreoBridgeConfig& cfg);

struct CreoBridgeHealth {
    bool ok = false;
    bool creoDetected = false;
    std::string creoExecutable;
    std::string backend;
    std::string message;
};

CreoBridgeHealth checkCreoBridgeHealth(const CreoBridgeConfig& cfg, int timeoutMs = 4000);

struct CreoDirectImportOutput {
    StepHierarchyImportResult hierarchy;
    std::string modelDisplayName;
    std::string rootRelativePath;
    bool fromCache = false;
    int packagedModelCount = 0;
    std::vector<std::string> warnings;
};

Result<CreoDirectImportOutput> importCreoDirectly(
    const CreoFolderScanResult& scan, const std::string& rootLogicalName, const CreoBridgeConfig& cfg,
    std::atomic<bool>* cancelFlag = nullptr, const std::function<void(const std::string&)>& onStage = {});

struct CreoTranslationOutput {
    // With useLocalCache disabled, the caller owns and removes this temporary file.
    std::string stepFilePath;
    std::string modelDisplayName;
    std::string rootRelativePath;
    bool fromCache = false;
    int packagedModelCount = 0;
    std::vector<std::string> warnings;
};

Result<CreoTranslationOutput> translateCreoToCachedStep(
    const CreoFolderScanResult& scan, const std::string& rootLogicalName, const CreoBridgeConfig& cfg,
    std::atomic<bool>* cancelFlag = nullptr, const std::function<void(const std::string&)>& onStage = {});

std::pair<int, std::uint64_t> inspectCreoStepCache(const std::string& cacheDir = {});
int clearCreoStepCache(const std::string& cacheDir = {});

} // namespace ugnx
