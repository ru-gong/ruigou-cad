#pragma once

#include <string_view>

namespace ugnx::brand {
inline constexpr char kProductZh[] = "睿构三维 CAD";
inline constexpr char kProductEn[] = "RuiGou CAD";
inline constexpr char kCapsuleZh[] = "睿构";
inline constexpr char kAuthorZh[] = "汝工";
inline constexpr char kStudioZh[] = "汝工数字工程工作室";
inline constexpr char kStudioEn[] = "RuGong Studio";
inline constexpr char kOwnerLine[] = "著作权与知识产权归属：汝工数字工程工作室 (RuGong Studio)（著作权人：汝工）";
inline constexpr char kCopyrightLine[] = "© 2026 汝工数字工程工作室 (RuGong Studio)（著作权人：汝工） 保留所有权利";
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
