#include "creo_psb.h"
#include "ugnx/core/types.h"

#include <QByteArrayView>
#include <QFile>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace ugnx::creo_detail {
namespace {

using namespace std::string_view_literals;
using Bytes = std::string_view;
using Bits = std::uint64_t;

CreoHeader headerFrom(const QByteArray& data) {
    const auto prefix = data.left(256);
    auto firstLine = prefix.toUpper();
    if (const auto end = firstLine.indexOf('\n'); end >= 0) firstLine.truncate(end);
    if (const auto end = firstLine.indexOf('\r'); end >= 0) firstLine.truncate(end);
    return {prefix.contains("#UGC:"),
            firstLine.contains("PART/SKEL_MODEL") || firstLine.contains("MFG_ASSEM"), true};
}

} // namespace

// Section names must occupy an entire line. Binary values can contain both
// embedded NULs and newlines, including newline + '#' followed by non-text.
std::optional<Bytes> creoSection(Bytes data, Bytes marker, std::size_t from) {
    if (marker.empty()) return std::nullopt;
    auto start = data.find(marker, from);
    while (start != Bytes::npos) {
        const auto end = start + marker.size();
        if ((start == 0 || data[start - 1] == '\n') &&
            (data.substr(end).starts_with('\n') || data.substr(end).starts_with("\r\n"))) {
            start = end + (data[end] == '\n' ? 1 : 2);
            break;
        }
        start = data.find(marker, end);
    }
    if (start == Bytes::npos) return std::nullopt;
    for (auto pos = data.find("\n#", start - 1); pos != Bytes::npos; pos = data.find("\n#", pos + 2)) {
        auto i = pos + 2;
        while (i < data.size()) {
            const char ch = data[i];
            if (!(('a' <= ch && ch <= 'z') || ('A' <= ch && ch <= 'Z') ||
                  ('0' <= ch && ch <= '9') || ch == '_')) break;
            ++i;
        }
        if (i != pos + 2 && (data.substr(i).starts_with('\n') || data.substr(i).starts_with("\r\n")))
            return data.substr(start, pos < start ? 0 : pos - start);
    }
    return data.substr(start);
}

namespace {

struct InvalidPsb {};

Bits constant(unsigned code) {
    switch (code) {
    case 0x04: return 0x3fefffffffffffffULL;
    case 0x0c: return 0x3fb999999999999aULL;
    case 0x0f: return 0x3ff0000000000000ULL;
    case 0x10: return 0xbff0000000000000ULL;
    default: throw InvalidPsb{};
    }
}

// Signed PSB dictionary tokens encode the high two bytes of a double.
Bits dictionary(unsigned token) {
    if (token == 0x4b) return 0x3fb0;
    if (token == 0x4c) return 0x3fb1;
    if (token == 0x4d) return 0x3fb5;
    if (token <= 0x53) return 0x3f72 + token;
    if (token <= 0x57) return 0x3f73 + token;
    if (token <= 0x59) return 0x3f74 + token;
    if (token <= 0xa3) return 0x3f75 + token;
    if (token == 0xa4) return 0xbfc0;
    if (token <= 0xa6) return 0xbf2b + token;
    if (token <= 0xb2) return 0xbf2c + token;
    if (token <= 0xcf) return 0xbf2d + token;
    if (token <= 0xdc) return 0xbf2e + token;
    if (token == 0xdd) return 0xbf2f + token;
    return 0xbf32 + token;
}

class Reader {
    Bytes rest_;

    Bits bigEndian(unsigned count) {
        Bits value = 0;
        for (unsigned i = 0; i < count; ++i) value = (value << 8) | byte();
        return value;
    }

    Bits frameBits(unsigned token) {
        if (token <= 0x02) {
            const auto count = token + 1;
            const auto base = constant(byte());
            const auto mask = (Bits{1} << (8 * count)) - 1;
            return (base & ~mask) | bigEndian(count);
        }
        if (token == 0x04 || token == 0x0f || token == 0x10) return constant(token);
        if (token == 0x18) return 0;
        if (token >= 0x19 && token <= 0x4a) {
            // Each lattice group has one high byte and five suffix forms.
            const auto offset = token - (token <= 0x31 ? 0x19 : 0x32);
            const Bits lead = token <= 0x31 ? 0x3c : 0xbc;
            const Bits prefix = (lead + offset / 5) << 56;
            switch (offset % 5) {
            case 0: return prefix | bigEndian(7);
            case 1: {
                const Bits x = byte();
                return prefix | (x << 48) | (byte() * 0x010101010101ULL);
            }
            case 2: return prefix | (bigEndian(2) << 40);
            case 3: return prefix | (bigEndian(3) << 32);
            case 4: return prefix | (bigEndian(6) << 8);
            }
        }
        if (token >= 0x4b && token <= 0xdf)
            return (dictionary(token) << 48) | bigEndian(6);
        switch (token) {
        case 0xea: return bigEndian(3) << 40;
        case 0xeb: return bigEndian(4) << 32;
        case 0xec: return bigEndian(7) << 8;
        case 0xed: return bigEndian(8);
        case 0xee: {
            const auto prefix = bigEndian(2);
            expect(0xff);
            return (prefix << 48) | 0xffffffffffffULL;
        }
        default: throw InvalidPsb{};
        }
    }

public:
    explicit Reader(Bytes bytes) : rest_(bytes) {}

    Bytes remaining() const { return rest_; }

    unsigned byte() {
        if (rest_.empty()) throw InvalidPsb{};
        const auto value = static_cast<unsigned char>(rest_.front());
        rest_.remove_prefix(1);
        return value;
    }

    bool accept(unsigned token) {
        if (rest_.empty() || static_cast<unsigned char>(rest_.front()) != token) return false;
        rest_.remove_prefix(1);
        return true;
    }

    void expect(unsigned token) {
        if (!accept(token)) throw InvalidPsb{};
    }

    bool accept(Bytes tag) {
        if (!rest_.starts_with(tag)) return false;
        rest_.remove_prefix(tag.size());
        return true;
    }

    void expect(Bytes tag) {
        if (!accept(tag)) throw InvalidPsb{};
    }

    int compactInt(bool allow3Byte) {
        const int b = byte();
        if (b < 0x80) return b;
        if (b < 0xc0) return ((b - 0x80) << 8) | byte();
        if (allow3Byte && b < 0xe0) return ((b - 0xc0) << 16) | static_cast<int>(bigEndian(2));
        if (b == 0xf6) return byte();
        throw InvalidPsb{};
    }

    int layerInt() {
        // Negative display item types/IDs use a sign prefix. Keep counts
        // and the assembly member table on the unsigned compactInt grammar.
        if (accept(0xf5)) return -static_cast<int>(bigEndian(2) & 0x3fff);
        return compactInt(true);
    }

    int arrayCount() {
        expect(0xf8);
        const int count = compactInt(true);
        if (accept(0xf7)) {
            compactInt(true);
            expect(0xfb);
        }
        return count;
    }

    std::vector<int> intRun() {
        const std::size_t count = arrayCount();
        std::vector<int> values;
        while (values.size() < count) {
            std::size_t repeat = 0;
            if (accept(0xe4)) repeat = 1;
            else if (accept(0xe5)) repeat = 2;
            else if (accept(0xe6)) repeat = 3;
            else if (accept(0xe7)) repeat = compactInt(true);
            else {
                values.push_back(layerInt());
                continue;
            }
            if (values.empty() || !repeat || repeat > count - values.size()) throw InvalidPsb{};
            values.insert(values.end(), repeat, values.back());
        }
        return values;
    }

    void beginDisplayRow() {
        if (!accept(0xf1) && !accept(0xf2)) accept(0xf3);
        if (accept(0xf7)) compactInt(true);
        expect(0xe2);
    }

    void optionalField(Bytes tag) {
        if (!accept(tag) && accept(0xf7)) compactInt(true);
    }

    void featField(Bytes tag) {
        optionalField(tag);
        if (!accept(0xf1) && !accept(0xf2)) accept(0xf3);
    }

    int featInt(Bytes tag) {
        featField(tag);
        // In feature definitions 0xf6 is a complete null integer. In the
        // neutral table it introduces another byte, so keep the two separate.
        if (accept(0xf6)) return -1;
        return layerInt();
    }

    bool featStruct(Bytes tag) {
        featField(tag);
        if (accept(0xe1)) return false;
        if (accept(0xf7)) compactInt(true);
        expect(0xe3);
        return true;
    }

    Bytes cString() {
        // A tag can also be a genuine UTF-8 lead byte, e.g. in 螺钉.
        if (rest_.size() > 1 && (rest_[1] & 0xc0) != 0x80) {
            if (!accept(0xf1)) accept(0xe8);
        }
        const auto end = rest_.find('\0');
        if (end == Bytes::npos) throw InvalidPsb{};
        const auto text = rest_.substr(0, end);
        if (!QByteArrayView(text).isValidUtf8()) throw InvalidPsb{};
        rest_.remove_prefix(end + 1);
        return text;
    }

    void frameRun(std::span<double> values) {
        std::size_t i = 0;
        while (i < values.size()) {
            const auto token = byte();
            if (token >= 0xe4 && token <= 0xe6) {
                const auto count = token - 0xe3;
                if (i == 0 || count > values.size() - i) throw InvalidPsb{};
                std::fill_n(values.data() + i, count, values[i - 1]);
                i += count;
            } else {
                const double value = std::bit_cast<double>(frameBits(token));
                if (!std::isfinite(value)) throw InvalidPsb{};
                values[i++] = value;
            }
        }
    }
};

double unitScale(Bytes data, Bytes assembly) {
    constexpr auto lengthTag = "PTC_UNITS_LENGTH\0\xe2\x33"sv;
    if (const auto pos = assembly.find(lengthTag); pos != Bytes::npos) {
        Reader reader(assembly.substr(pos + lengthTag.size()));
        try {
            if (reader.accept(0xf7)) reader.byte();
            const auto name = reader.cString();
            if (name == "mm" || name == "millimeter") return 1;
            if (name == "cm" || name == "centimeter") return 10;
            if (name == "m" || name == "meter") return 1000;
            if (name == "in" || name == "inch") return 25.4;
            if (name == "ft" || name == "foot") return 304.8;
            if (name == "um" || name == "micrometer") return 0.001;
        } catch (const InvalidPsb&) {
            // The principal system can still supply a valid length unit.
        }
    }
    constexpr auto systemTag = "_principal_sys_units_id\0"sv;
    if (const auto pos = data.find(systemTag); pos != Bytes::npos) {
        Reader reader(data.substr(pos + systemTag.size()));
        try {
            switch (reader.compactInt(true)) {
            case 50: return 10;
            case 51: case 55: return 1;
            case 54: return 25.4;
            }
        } catch (const InvalidPsb&) {
            // Unspecified and malformed units both default to millimetres.
        }
    }
    return 1;
}

constexpr int componentFeature = 0x22;

void readHiddenLayers(Bytes prefix, std::unordered_set<int>& hiddenIds) {
    const auto layers = prefix.find("\xe0\0layers\0"sv);
    if (layers == Bytes::npos) return;
    constexpr auto name = "\xe0\x0aname\0.BLACK_HOLE\0"sv;
    const auto pos = prefix.find(name, layers);
    if (pos == Bytes::npos) return;
    Reader reader(prefix.substr(pos + name.size()));
    if (reader.accept("\xe0\x01user_id\0"sv)) reader.layerInt();
    reader.expect("\xe0\x01ids\0"sv);
    const auto ids = reader.intRun();
    reader.expect("\xe0\x01types\0"sv);
    const auto types = reader.intRun();
    reader.expect("\xe0\x01operation\0"sv);
    reader.accept(0xf1);
    if (reader.layerInt() != 3 || ids.size() != types.size()) return;
    for (std::size_t k = 0; k < ids.size(); ++k)
        if (types[k] == componentFeature) hiddenIds.insert(ids[k]);
}

void readHiddenDisplayItems(Bytes display, std::unordered_set<int>& hiddenIds) {
    constexpr auto name = "weird_wline\0.BLACK_HOLE\0"sv;
    const auto pos = display.find(name);
    if (pos == Bytes::npos) return;
    auto layer = display.substr(pos + name.size());
    layer = layer.substr(0, std::min({layer.find("\xe0\x01" "attributes\0"sv),
                                     layer.find(".SHOWN_ANNOTATIONS\0"sv),
                                     layer.find("01_ALL_DTM_PLN\0"sv)}));
    constexpr auto operation = "\xe0\x01saved_operation\0"sv;
    const auto saved = layer.find(operation);
    if (saved == Bytes::npos || layer.find("\xe0\x01path\0"sv) != Bytes::npos) return;
    Reader state(layer.substr(saved + operation.size()));
    state.accept(0xf1);
    if (!state.accept(3)) return;

    // The outer item_data describes paths. The nested item_data is the
    // array of object types with their per-type ID lists.
    constexpr auto items = "item_data\0"sv;
    const auto compiled = layer.find("layer_compiled\0"sv);
    const auto groups = layer.rfind(items);
    if (compiled == Bytes::npos || groups == Bytes::npos || groups < compiled) return;
    Reader reader(layer.substr(groups + items.size()));
    const int groupCount = reader.arrayCount();
    for (int g = 0; g < groupCount; ++g) {
        reader.beginDisplayRow();
        reader.optionalField("\xe0\x01type\0"sv);
        const int type = reader.layerInt();
        reader.accept("\xe0\0id_data\0"sv);
        const int count = reader.arrayCount();
        for (int i = 0; i < count; ++i) {
            reader.beginDisplayRow();
            reader.optionalField("\xe0\x01id\0"sv);
            const int id = reader.layerInt();
            if (reader.accept("\xe0\0data\0\xe3"sv) || reader.accept(0xe3)) {
                reader.optionalField("\xe0\x01status\0"sv);
                reader.layerInt();
            }
            if (type == componentFeature) hiddenIds.insert(id);
        }
    }
}

std::vector<CreoMember> readMembers(Bytes table, double scale) {
    Reader reader(table);
    reader.accept(0xf1);
    if (reader.accept(0xe1)) return {};
    reader.expect(0xf8);
    const int count = reader.compactInt(true);
    if (count == 0) return {};
    const bool hasClass = reader.accept(0xf7);
    if (hasClass) {
        reader.compactInt(false);
        reader.expect(0xfb);
    }
    bool hasThaRef = false;
    std::vector<CreoMember> members;
    // Avoid a large allocation from an untrusted count before seeing any rows.
    members.reserve(std::min(count, 4096));
    for (int i = 0; i < count; ++i) {
        if (i && hasClass) {
            reader.accept(0xf1);
            if (reader.accept(0xf7)) reader.compactInt(false);
        }
        reader.expect(0xe3);
        CreoMember member;
        if (!i) reader.expect("\xe0\x01id\0"sv);
        member.id = reader.compactInt(true);
        if (!i) reader.expect("\xe0\x01type\0"sv);
        member.type = reader.byte();
        if (member.type != 1 && member.type != 2) throw InvalidPsb{};
        if (!i) reader.expect("\xe0\x0aname\0"sv);
        member.name = reader.cString();
        if (!i) reader.expect("\xe0\x0a" "family_name\0"sv);
        member.familyName = reader.cString();

        std::array<double, 12> frame;
        if (!i) {
            hasThaRef = reader.accept("\xe0\0tha_ref\0\xe1"sv);
            constexpr std::array tags{
                "\xe0\x02" "e1\0\xf8\x03"sv, "\xe0\x02" "e2\0\xf8\x03"sv,
                "\xe0\x02" "e3\0\xf8\x03"sv, "\xe0\x02origin\0\xf8\x03"sv};
            for (std::size_t n = 0; n < tags.size(); ++n) {
                reader.expect(tags[n]);
                reader.frameRun(std::span(frame).subspan(n * 3, 3));
            }
        } else {
            if (hasThaRef) reader.expect(0xe1);
            reader.frameRun(frame);
        }
        // Creo stores e1, e2, e3, origin as columns. Only the last column
        // represents a length; the basis vectors are dimensionless.
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 4; ++col) {
                const auto value = frame[col * 3 + row] * (col == 3 ? scale : 1);
                if (!std::isfinite(value)) throw InvalidPsb{};
                member.transform[row * 4 + col] = value;
            }
        }
        members.push_back(std::move(member));
    }
    return members;
}

bool readFeaturePlacement(Reader& reader, double scale, CreoMember& member) {
    reader.featInt("\xe0\x01symbol_key\0"sv);
    reader.featField("\xe0\x01model_type\0"sv);
    const auto type = reader.byte();
    if (type != 1 && type != 2) return false;
    if (reader.featStruct("\xe0\0group_info_ptr\0"sv)) {
        reader.featInt("\xe0\x01id\0"sv);
        reader.featInt("\xe0\x01type\0"sv);
        reader.featInt("\xe0\x01head_feat_id\0"sv);
        reader.featField("\xe0\0more_info\0"sv);
        reader.expect(0xe1);
    }
    if (!reader.featStruct("\xe0\0place_rec_ptr\0"sv)) return false;
    reader.accept("\xe0\x02local_sys\0\xf9\x04\x03"sv);
    std::array<double, 12> frame;
    reader.frameRun(frame);

    // local_sys stores the rotation rows directly, followed by the origin.
    // Unlike the neutral e1/e2/e3 columns, the rows can include a unit ratio.
    Vec3 x{frame[0], frame[1], frame[2]};
    Vec3 y{frame[3], frame[4], frame[5]};
    Vec3 z{frame[6], frame[7], frame[8]};
    const double lx = x.length(), ly = y.length(), lz = z.length();
    const auto [lo, hi] = std::minmax({lx, ly, lz});
    if (!std::isfinite(hi) || lo <= 1e-4 || hi / lo > 1.001) return false;
    x = x / lx;
    y = y / ly;
    z = z / lz;
    if (std::abs(x.dot(y)) > 1e-3 || std::abs(y.dot(z)) > 1e-3 ||
        std::abs(z.dot(x)) > 1e-3 || x.cross(y).dot(z) < 0.99) return false;
    for (int i = 9; i < 12; ++i) {
        frame[i] *= scale;
        if (!std::isfinite(frame[i]) || std::abs(frame[i]) >= 1e7) return false;
    }
    member.transform = {x.x, x.y, x.z, frame[9],
                        y.x, y.y, y.z, frame[10],
                        z.x, z.y, z.z, frame[11]};
    return true;
}

void applyFeaturePlacements(Bytes section, CreoAssemblyData& assembly) {
    constexpr auto tag = "feat_defs_1000\0"sv;
    const auto start = section.find(tag);
    if (start == Bytes::npos || assembly.members.empty()) return;
    Reader table(section.substr(start + tag.size()));
    table.accept(0xf1);
    if (table.accept(0xe1)) return;
    int count = table.arrayCount();
    std::unordered_map<int, CreoMember*> active;
    for (auto& member : assembly.members) active.emplace(member.id, &member);

    // Variable-length placement instructions separate the row headers. Match
    // only active IDs followed by a complete placement and a proper rotation.
    const auto rows = table.remaining();
    for (auto pos = rows.find('\xe3'); pos != Bytes::npos && count > 0 && !active.empty();
         pos = rows.find('\xe3', pos + 1)) {
        Reader row(rows.substr(pos + 1));
        try {
            const auto it = active.find(row.featInt("\xe0\x01id\0"sv));
            if (it != active.end() && readFeaturePlacement(row, assembly.unitScaleToMm, *it->second)) {
                active.erase(it);
                --count;
            }
        } catch (const InvalidPsb&) {
            // This struct may be an instruction or an unsupported feature.
        }
    }
}

} // namespace

CreoHeader inspectCreoHeader(const std::string& absolutePath) {
    QFile file(QString::fromStdString(absolutePath));
    if (!file.open(QIODevice::ReadOnly)) return {};
    const auto data = file.read(256);
    if (file.error() != QFileDevice::NoError) return {};
    return headerFrom(data);
}

CreoAssemblyData readCreoAssembly(const std::string& absolutePath) {
    QFile file(QString::fromStdString(absolutePath));
    if (!file.open(QIODevice::ReadOnly)) return {};
    const auto size = std::min<qint64>(file.size(), 64 * 1024 * 1024);
    const auto bytes = file.read(size);
    if (file.error() != QFileDevice::NoError || bytes.size() != size) return {};
    CreoAssemblyData result;
    result.readOk = true;
    result.header = headerFrom(bytes);
    const Bytes data(bytes.constData(), bytes.size());
    const auto assembly = creoSection(data, "#NeuAsmSld");
    if (!assembly) return result;
    result.hasNeuAsmSld = true;
    result.unitScaleToMm = unitScale(data, *assembly);
    constexpr auto marker = "\xe0\0members\0"sv;
    const auto pos = assembly->find(marker);
    if (pos == Bytes::npos) return result;
    try {
        result.members = readMembers(assembly->substr(pos + marker.size()), result.unitScaleToMm);
        result.hasNeuAsmMembers = true;
    } catch (const InvalidPsb&) {
        // Never publish partial results, even if only the final row is corrupt.
        return result;
    }
    if (const auto featDefs = creoSection(data, "#FeatDefsCmp")) {
        try {
            applyFeaturePlacements(*featDefs, result);
        } catch (const InvalidPsb&) {
            // A missing or malformed optional table leaves neutral poses intact.
        }
    }
    std::unordered_set<int> hiddenIds;
    try {
        readHiddenLayers(assembly->substr(0, pos), hiddenIds);
    } catch (const InvalidPsb&) {
        // Optional layer metadata can be missing or malformed independently.
    }
    if (const auto display = creoSection(data, "#DispCntrl")) {
        try {
            readHiddenDisplayItems(*display, hiddenIds);
        } catch (const InvalidPsb&) {
            // Stop at an unknown display token without losing valid members.
        }
    }
    for (auto& member : result.members) member.hidden = hiddenIds.contains(member.id);
    return result;
}

bool hasCreoDisplayData(const std::string& absolutePath) {
    QFile file(QString::fromStdString(absolutePath));
    if (!file.open(QIODevice::ReadOnly) || file.size() <= 0) return false;
    // Map instead of copying a large part into each worker's heap. On a
    // filesystem without mapping support, allow the decoder to try the part.
    const auto size = file.size();
    const auto* mapped = file.map(0, size);
    if (!mapped) return true;
    const Bytes data(reinterpret_cast<const char*>(mapped), size);
    if (data.find("#DispDataTable") != Bytes::npos) return true;
    std::size_t from = 0;
    while (const auto solid = creoSection(data, "#SolidPrimdata", from)) {
        if (solid->size() > 32 * 1024) return true;
        from = static_cast<std::size_t>(solid->data() - data.data()) + solid->size();
    }
    return false;
}

} // namespace ugnx::creo_detail
