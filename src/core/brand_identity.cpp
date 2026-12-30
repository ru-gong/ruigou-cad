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
constexpr std::uint64_t signatureFor(std::string_view author, std::string_view studio,
                                     std::string_view copyright, std::string_view product) {
    return digest(author) ^ (digest(studio) << 1) ^ (digest(copyright) << 2) ^ (digest(product) << 3);
}
constexpr auto signature = signatureFor(kAuthorZh, kStudioEn, kCopyrightLine, kProductZh);

template<std::size_t N>
std::string readBytes(const volatile char (&data)[N]) {
    std::string text;
    text.reserve(N);
    // A damaged terminator must fail the signature check without reading past the array.
    for (std::size_t i = 0; i < N; ++i) {
        const char byte = data[i];
        if (!byte) break;
        text += byte;
    }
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
    const char* native = writeTag(format, false);
    return native && (tag == native || tag == writeTag(format, true));
}
const char* version() { return RG_VERSION; }
const char* buildId() { return RG_BUILD_ID; }
bool signatureIntact() {
    return signatureFor(readBytes(kAuthorZh), readBytes(kStudioEn),
                        readBytes(kCopyrightLine), readBytes(kProductZh)) == signature;
}
}
