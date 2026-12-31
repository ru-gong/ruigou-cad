#pragma once

#include <array>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace ugnx::creo_detail {

struct CreoHeader {
    bool hasUgcHeader = false;
    bool isSkeletonModel = false;
    bool readOk = false;
};

struct CreoMember {
    int id = 0;
    int type = 0; // 1 = assembly, 2 = part
    std::string name;
    std::string familyName;
    std::array<double, 12> transform{}; // Row-major 3x4, translation in mm.
    bool hidden = false;
};

struct CreoAssemblyData {
    bool readOk = false;
    CreoHeader header;
    // A malformed table still counts as a native section. In particular it
    // must never be searched for bare model names as if it were text.
    bool hasNeuAsmSld = false;
    bool hasNeuAsmMembers = false;
    double unitScaleToMm = 1.0;
    std::vector<CreoMember> members;
};

std::optional<std::string_view> creoSection(std::string_view data, std::string_view marker,
                                            std::size_t from = 0);
CreoHeader inspectCreoHeader(const std::string& absolutePath);
CreoAssemblyData readCreoAssembly(const std::string& absolutePath);
bool hasCreoDisplayData(const std::string& absolutePath);

} // namespace ugnx::creo_detail
