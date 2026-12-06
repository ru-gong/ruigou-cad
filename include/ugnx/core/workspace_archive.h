#pragma once

#include "ugnx/assembly/assembly_doc.h"
#include "ugnx/core/types.h"
#include "ugnx/drafting/drawing_sheet.h"
#include "ugnx/feature/part_document.h"
#include <memory>
#include <string>
#include <vector>

namespace ugnx {

enum class WorkspaceTabKind {
    Part = 0,
    Assembly = 1,
    Drawing = 2,
};

struct WorkspaceDocumentTab {
    std::string tabId;
    std::string title;
    WorkspaceTabKind kind = WorkspaceTabKind::Part;
    int partIndex = -1;
    int assemblyIndex = -1;
    int sheetIndex = -1;
};

struct WorkspaceBundle {
    std::vector<std::shared_ptr<PartDocument>> parts;
    std::vector<std::shared_ptr<AssemblyDocument>> assemblies;
    std::vector<DrawingSheet> sheets;
    std::vector<WorkspaceDocumentTab> tabs;
    int activeTabIndex = 0;
    int activeWorkbenchInt = 1; // Maps to AppWorkbench
};

struct RecentFileEntry {
    std::string filePath;
    std::string displayName;
    std::string kindLabel;
    std::string lastOpenedUtc;
};

class WorkspaceArchive {
public:
    [[nodiscard]] static std::string serializeBundleToJson(const WorkspaceBundle& bundle, bool legacy = false);
    static bool deserializeBundleFromJson(const std::string& jsonText, WorkspaceBundle& outBundle,
                                          std::string* errorOut = nullptr);
    static bool saveBundleToFile(const std::string& filePath, const WorkspaceBundle& bundle,
                                 std::string* errorOut = nullptr);
    static bool loadBundleFromFile(const std::string& filePath, WorkspaceBundle& outBundle,
                                   std::string* errorOut = nullptr);

    [[nodiscard]] static std::string defaultRecentFilesPath();
    [[nodiscard]] static std::vector<RecentFileEntry> loadRecentFiles(const std::string& registryFilePath = "");
    static void recordRecentFile(const std::string& filePath, const std::string& kindLabel = "RGCAD",
                                 const std::string& registryFilePath = "");
    static void clearRecentFiles(const std::string& registryFilePath = "");

    [[nodiscard]] static std::string defaultRecoverySnapshotPath();
    static bool writeWorkspaceRecoverySnapshot(const WorkspaceBundle& bundle, const std::string& snapshotPath = "");
    [[nodiscard]] static bool hasPendingWorkspaceRecovery(const std::string& snapshotPath = "");
    static bool recoverWorkspaceSnapshot(WorkspaceBundle& outBundle, const std::string& snapshotPath = "",
                                         std::string* errorOut = nullptr);
    static void clearWorkspaceRecoverySnapshot(const std::string& snapshotPath = "");
};

} // namespace ugnx
