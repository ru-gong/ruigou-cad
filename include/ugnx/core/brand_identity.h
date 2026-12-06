#pragma once

#include <string_view>

namespace ugnx::brand {
inline constexpr char kProductZh[] = "汝工三维 CAD";
inline constexpr char kCapsuleZh[] = "汝工三维";
inline constexpr char kAuthorZh[] = "汝工";
inline constexpr char kCopyrightLine[] = "© 2026 汝工 保留所有权利";
inline constexpr char kNativeExt[] = "rgcad";
inline constexpr char kLegacyExt[] = "ugnx";

enum class Fmt { Workspace, Part, DrawingSheet };
bool isNativeProjectPath(std::string_view path);
bool isLegacyProjectPath(std::string_view path);
const char* writeTag(Fmt format, bool legacy);
bool acceptsTag(Fmt format, std::string_view tag);
const char* version();
const char* buildId();
bool signatureIntact();
}
