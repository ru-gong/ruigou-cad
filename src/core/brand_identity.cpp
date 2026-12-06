#include "ugnx/core/brand_identity.h"
#include "rg_build_info.h"

#include <algorithm>
#include <cstdint>
#include <string>

namespace ugnx::brand {
namespace {
bool hasExtension(std::string_view path, std::string_view extension) {
    const auto dot = path.rfind('.');
    if (dot == path.npos) return false;
    path.remove_prefix(dot + 1);
    return std::ranges::equal(path, extension, [](char a, char b) {
        return (a >= 'A' && a <= 'Z' ? a + ('a' - 'A') : a) == b;
    });
}

constexpr std::uint64_t digest(std::string_view text) {
    std::uint64_t hash = 14695981039346656037ull;
    for (unsigned char c : text) hash = (hash ^ c) * 1099511628211ull;
    return hash;
}
constexpr auto signature = digest(kAuthorZh) ^ (digest(kCopyrightLine) << 1) ^ (digest(kProductZh) << 2);
std::string readBytes(const volatile char* data) {
    std::string text;
    while (const char byte = *data++) text += byte;
    return text;
}
}

bool isLegacyProjectPath(std::string_view path) { return hasExtension(path, kLegacyExt); }
bool isNativeProjectPath(std::string_view path) { return hasExtension(path, kNativeExt) || isLegacyProjectPath(path); }

const char* writeTag(Fmt format, bool legacy) {
    switch (format) {
    case Fmt::Workspace: return legacy ? "UGNX_STUDIO_WORKSPACE_V4" : "RGCAD_WORKSPACE_V4";
    case Fmt::Part: return legacy ? "UGNX_STUDIO_PART_V2" : "RGCAD_PART_V2";
    case Fmt::DrawingSheet: return legacy ? "UGNX_DRAWING_SHEET_V4" : "RGCAD_DRAWING_SHEET_V4";
    }
    return nullptr;
}
bool acceptsTag(Fmt format, std::string_view tag) {
    return tag == writeTag(format, false) || tag == writeTag(format, true);
}
const char* version() { return RG_VERSION; }
const char* buildId() { return RG_BUILD_ID; }
bool signatureIntact() {
    return (digest(readBytes(kAuthorZh)) ^ (digest(readBytes(kCopyrightLine)) << 1)
            ^ (digest(readBytes(kProductZh)) << 2)) == signature;
}
}
