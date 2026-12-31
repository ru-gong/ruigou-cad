#pragma once

#include "creo_resolve.h"

#include <QString>
#include <map>

namespace ugnx::creo_detail {

// Keep v3 content keys reusable across changes to CGF filtering and repair.
inline constexpr int currentCgfRevision = 5;

struct LocalPart {
    const CreoModelEntry* model = nullptr;
    QString cacheBase;
    std::vector<ImportedStepItem> items;
    std::vector<std::string> warnings;
    int cgfRevision = 0;
};

// A project stores local placements, with the parent always preceding its
// children. Reflections use the same source B-Rep as ordinary occurrences.
inline constexpr std::string_view mirrorSuffix = "#mirror_x";
inline std::string sourceName(const std::string& prototype) {
    return prototype.ends_with(mirrorSuffix)
        ? prototype.substr(0, prototype.size() - mirrorSuffix.size()) : prototype;
}

struct LocalProject {
    std::map<std::string, LocalPart> parts;
    std::vector<StepExportOccurrence> occurrences;
    std::vector<std::string> warnings;
};

bool isCacheKey(QStringView key);
QString partCacheBase(const QString& directory, const std::string& executable,
                      const CreoModelEntry& part, const std::atomic<bool>* cancelFlag);
bool readPartCache(LocalPart& part);
bool writePartCache(const LocalPart& part);
bool readManifest(const QString& base, const CreoModelEntry& root, const CreoModelIndex& index,
                  LocalProject& project);
bool writeManifest(const QString& base, const CreoModelEntry& root, const LocalProject& project);

} // namespace ugnx::creo_detail
