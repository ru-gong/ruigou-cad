#pragma once

#include "creo_psb.h"
#include "ugnx/kernel/creo_bridge.h"

#include <unordered_map>

namespace ugnx::creo_detail {

std::string normalizeCreoDiskStem(std::string_view stem);

// Both the reference graph and the placement walk must choose the same revision.
// Models are borrowed from scan.latestModels for the lifetime of this index.
class CreoModelIndex {
public:
    explicit CreoModelIndex(const CreoFolderScanResult& scan);
    const CreoModelEntry* find(const std::string& logicalName) const;
    const CreoModelEntry* lookup(const std::string& raw, bool assembly) const;
    const CreoModelEntry* resolve(const CreoMember& member) const;

private:
    const CreoModelEntry* match(const std::string& stem, const std::string& family, bool assembly) const;
    std::unordered_map<std::string, const CreoModelEntry*> byLogical_;
    std::unordered_map<std::string, const CreoModelEntry*> byNormalized_;
};

} // namespace ugnx::creo_detail
