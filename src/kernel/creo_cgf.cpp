#include "creo_cgf_geometry.h"
#include "creo_psb.h"

#include <QFile>

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <numeric>
#include <span>
#include <string_view>
#include <utility>

namespace ugnx::creo_detail {
namespace cgf {
namespace {

using Bytes = std::string_view;
using U32 = std::uint32_t;
constexpr std::size_t maxStream = 64 * 1024 * 1024;
constexpr std::size_t maxCurves = 1'000'000;

struct InvalidCgf {};
void require(bool valid) {
    if (!valid) throw InvalidCgf{};
}

// Container headers, TLVs and curve scalars use little-endian byte order.
// Every subreader is restricted to its enclosing field.
struct Reader {
    Bytes rest;

    Bytes take(std::size_t n) {
        require(n <= rest.size());
        const auto field = rest.substr(0, n);
        rest.remove_prefix(n);
        return field;
    }
    unsigned byte() { return static_cast<unsigned char>(take(1)[0]); }
    U32 little(unsigned n = 4) {
        U32 value = 0;
        for (unsigned i = 0; i < n; ++i) value |= byte() << (8 * i);
        return value;
    }
    void skipString() {
        const auto end = rest.find('\0');
        require(end != Bytes::npos);
        take(end + 1);
    }
};

U32 crc32(Bytes bytes) {
    static constexpr auto table = [] {
        std::array<U32, 256> t{};
        for (U32 i = 0; i < t.size(); ++i) {
            U32 v = i;
            for (int k = 0; k < 8; ++k) v = (v >> 1) ^ ((v & 1) ? 0xedb88320u : 0u);
            t[i] = v;
        }
        return t;
    }();
    U32 value = 0xffffffffu;
    for (unsigned char ch : bytes) value = (value >> 8) ^ table[(value ^ ch) & 255u];
    return ~value;
}

// A peek may zero-pad the last incomplete code. Consuming it still requires
// that every bit used by that particular code was present in the input.
struct BitReader {
    Bytes data;
    std::size_t bit = 0;

    unsigned peek() const {
        const auto i = bit / 8;
        const auto* p = reinterpret_cast<const unsigned char*>(data.data());
        unsigned bits = i < data.size() ? p[i] : 0;
        if (i + 1 < data.size()) bits |= unsigned(p[i + 1]) << 8;
        if (i + 2 < data.size()) bits |= unsigned(p[i + 2]) << 16;
        return bits >> (bit % 8);
    }
    void advance(unsigned n) {
        bit += n;
        require(bit <= data.size() * 8);
    }
    unsigned get(unsigned n) {
        const auto value = peek() & ((1u << n) - 1);
        advance(n);
        return value;
    }
    void align() { bit = (bit + 7) & ~std::size_t{7}; }
};

// Canonical Huffman codes arrive most significant bit first in an otherwise
// low-bit-first stream. Replicate each reversed prefix over all possible tails.
class Huffman {
    std::vector<std::uint16_t> table_;

public:
    enum class Kind { Lengths, Literals, Distances };
    Huffman(std::span<const unsigned> lengths, Kind kind) {
        std::array<unsigned, 16> counts{}, next{};
        const auto width = *std::max_element(lengths.begin(), lengths.end());
        require(width <= 15 && (width || kind == Kind::Distances));
        for (auto len : lengths)
            if (len != 0) ++counts[len];
        for (unsigned k = 1; k <= width; ++k) {
            next[k] = (next[k - 1] + counts[k - 1]) * 2;
            require(next[k] + counts[k] <= (1u << k));
        }
        require(next[width] + counts[width] == (1u << width) ||
                (width <= 1 && kind != Kind::Lengths));
        table_.resize(1u << width);
        for (unsigned s = 0; s < lengths.size(); ++s) {
            const auto n = lengths[s];
            if (!n) continue;
            unsigned code = next[n]++, reversed = 0;
            for (unsigned j = 0; j < n; ++j) {
                reversed = (reversed << 1) | (code & 1u);
                code >>= 1;
            }
            for (unsigned j = reversed; j < table_.size(); j += 1u << n)
                table_[j] = static_cast<std::uint16_t>((s << 4) | n);
        }
    }
    unsigned decode(BitReader& in) const {
        const unsigned entry = table_[in.peek() & (table_.size() - 1)];
        require(entry != 0);
        in.advance(entry & 15u);
        return entry >> 4;
    }
};

struct Codes {
    Huffman literals, distances;
};

const Codes& fixedCodes() {
    static const auto codes = [] {
        std::array<unsigned, 288> literals{};
        std::fill_n(literals.begin(), 144, 8);
        std::fill_n(literals.begin() + 144, 112, 9);
        std::fill_n(literals.begin() + 256, 24, 7);
        std::fill_n(literals.begin() + 280, 8, 8);
        std::array<unsigned, 32> distances{};
        distances.fill(5);
        return Codes{{literals, Huffman::Kind::Literals}, {distances, Huffman::Kind::Distances}};
    }();
    return codes;
}

Codes dynamicCodes(BitReader& in) {
    const unsigned nl = in.get(5) + 257;
    const unsigned nd = in.get(5) + 1;
    const unsigned nc = in.get(4) + 4;
    require(nl <= 286);
    constexpr unsigned order[] = {16, 17, 18, 0, 8, 7, 9, 6, 10, 5, 11, 4, 12, 3, 13, 2, 14, 1, 15};
    std::array<unsigned, 19> alphabet{};
    for (unsigned i = 0; i < nc; ++i) alphabet[order[i]] = in.get(3);
    const Huffman lengths(alphabet, Huffman::Kind::Lengths);
    std::array<unsigned, 286 + 32> lens{};
    for (unsigned i = 0; i < nl + nd;) {
        const auto symbol = lengths.decode(in);
        if (symbol < 16) {
            lens[i++] = symbol;
            continue;
        }
        require(symbol != 16 || i > 0);
        const unsigned value = symbol == 16 ? lens[i - 1] : 0;
        const unsigned count = symbol == 16 ? 3 + in.get(2) :
                               symbol == 17 ? 3 + in.get(3) : 11 + in.get(7);
        require(count <= nl + nd - i);
        std::fill_n(lens.begin() + i, count, value);
        i += count;
    }
    require(lens[256] != 0);
    return {{std::span(lens).first(nl), Huffman::Kind::Literals},
            {std::span(lens).subspan(nl, nd), Huffman::Kind::Distances}};
}

void compressedBlock(BitReader& in, const Codes& codes, std::string& out, std::size_t limit,
                     const std::atomic<bool>* flag) {
    constexpr unsigned lengthBase[] = {3, 4, 5, 6, 7, 8, 9, 10, 11, 13, 15, 17, 19, 23, 27,
                                       31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
    for (unsigned i = 0;; ++i) {
        if ((i & 4095) == 0) require(!cancelled(flag));
        const auto symbol = codes.literals.decode(in);
        if (symbol == 256) return;
        if (symbol < 256) {
            require(out.size() < limit);
            out.push_back(static_cast<char>(symbol));
            continue;
        }
        require(symbol <= 285);
        const auto l = symbol - 257;
        const unsigned length = lengthBase[l] + (l < 8 || l == 28 ? 0 : in.get(l / 4 - 1));
        const unsigned d = codes.distances.decode(in);
        require(d < 30);
        const unsigned extra = d < 4 ? 0 : d / 2 - 1;
        const unsigned distance = d < 4 ? d + 1 : 1 + ((2 + (d & 1)) << extra) + in.get(extra);
        require(distance <= out.size() && length <= limit - out.size());
        // Back-references may overlap the data being appended.
        for (unsigned k = 0; k < length; ++k) out.push_back(out[out.size() - distance]);
    }
}

std::string gunzip(Bytes stream, const std::atomic<bool>* flag) {
    require(stream.size() >= 18);
    Reader header{stream.substr(0, stream.size() - 8)};
    Reader trailer{stream.substr(stream.size() - 8)};
    const U32 check = trailer.little();
    const U32 size = trailer.little();
    require(size <= maxStream && header.take(3) == "\x1f\x8b\x08");
    const auto flags = header.byte();
    require((flags & 0xe0) == 0);
    header.take(6); // MTIME, XFL, OS.
    if (flags & 4) header.take(header.little(2));
    if (flags & 8) header.skipString();
    if (flags & 16) header.skipString();
    if (flags & 2) {
        const auto n = stream.size() - 8 - header.rest.size();
        require((crc32(stream.substr(0, n)) & 0xffff) == header.little(2));
    }

    BitReader in{header.rest};
    std::string out;
    out.reserve(std::min<U32>(size, 1024 * 1024));
    bool last = false;
    do {
        require(!cancelled(flag));
        last = in.get(1) != 0;
        const auto type = in.get(2);
        if (type == 0) {
            in.align();
            const auto n = in.get(16);
            require((n ^ in.get(16)) == 0xffff && n <= size - out.size());
            const auto start = in.bit / 8;
            in.advance(8 * n);
            out.append(in.data.substr(start, n));
        } else if (type == 1) {
            compressedBlock(in, fixedCodes(), out, size, flag);
        } else if (type == 2) {
            compressedBlock(in, dynamicCodes(in), out, size, flag);
        } else {
            throw InvalidCgf{};
        }
    } while (!last);
    in.align();
    require(in.bit / 8 == in.data.size() && out.size() == size && crc32(out) == check);
    return out;
}

void appearance(Bytes payload, Data& result) {
    if (result.hasColor || payload.size() < 56) return;
    Reader in{payload};
    float f[14];
    for (auto& x : f) x = std::bit_cast<float>(in.little());
    const auto valid = [](const float* rgb) {
        return std::all_of(rgb, rgb + 3, [](float x) { return x >= 0 && x <= 1; });
    };
    const auto* rgb = valid(f + 3) && std::max({f[3], f[4], f[5]}) > 0 ? f + 3 : f;
    if (!valid(rgb)) return;
    const auto alpha = f[13] > 0 && f[13] <= 1 ? std::clamp(f[13], 0.1f, 1.0f) : 1.0f;
    result.color = {rgb[0], rgb[1], rgb[2], alpha};
    result.hasColor = true;
}

struct Scalars : Reader {
    unsigned width;

    double scalar() {
        const U32 lo = little();
        const double result = width == 4 ? static_cast<double>(std::bit_cast<float>(lo))
            : std::bit_cast<double>(lo | (std::uint64_t{little()} << 32));
        require(std::isfinite(result));
        return result;
    }
    Vec3 point() { return {scalar(), scalar(), scalar()}; }
};

Curve conic(Scalars& in, unsigned flags) {
    const auto center = in.point();
    const auto x = in.point();
    const auto y = in.point();
    constexpr auto pi = std::numbers::pi;
    const double t0 = flags & 8 ? in.scalar() : 0;
    const double t1 = flags & 8 ? in.scalar() : 2 * pi;
    const double angle = std::abs(t1 - t0);
    require(std::isfinite(angle));
    const int n = static_cast<int>(std::clamp(std::ceil(angle / (7.5 * pi / 180)), 6.0, 48.0));
    Curve curve;
    curve.reserve(n + 1);
    for (int i = 0; i <= n; ++i) {
        const auto t = std::lerp(t0, t1, double(i) / n);
        curve.push_back((center + x * std::cos(t) + y * std::sin(t)) * 1000);
    }
    return curve;
}

// Use the de Boor form of the Cox-de Boor recursion. Interpolate homogeneous
// coordinates, then divide by the interpolated weight for each sample.
Curve spline(Scalars& in) {
    const bool rational = in.byte() != 0;
    const auto order = in.little();
    const auto knotCount = in.little();
    require(order > 0 && order <= 64 && knotCount <= in.rest.size() / in.width);
    std::vector<double> knots(knotCount);
    for (auto& value : knots) value = in.scalar();
    const auto count = in.little();
    require(count >= order && count <= in.rest.size() / (4 * in.width) &&
            knotCount >= count + order && std::is_sorted(knots.begin(), knots.end()));
    const auto first = knots[order - 1], last = knots[count];
    require(first < last);
    struct Pole { Vec3 weighted; double w; };
    std::vector<Pole> poles(count);
    for (auto& pole : poles) {
        pole.weighted = in.point();
        const auto w = in.scalar();
        pole.w = rational && std::abs(w) > 1e-12 ? w : 1;
    }

    const auto samples = std::clamp(count * 4u, 8u, 64u);
    Curve curve;
    curve.reserve(samples);
    std::vector<Pole> work(order);
    for (unsigned i = 0; i < samples; ++i) {
        const double t = std::lerp(first, last, double(i) / (samples - 1));
        const auto end = std::upper_bound(knots.begin(), knots.begin() + count, t);
        const auto base = static_cast<std::size_t>(end - knots.begin()) - order;
        std::copy_n(poles.begin() + base, order, work.begin());
        for (unsigned r = 1; r < order; ++r) {
            for (unsigned j = order - 1; j >= r; --j) {
                const auto a = knots[base + j], b = knots[base + j + order - r];
                const double f = b > a ? (t - a) / (b - a) : 0;
                auto& p = work[j];
                const auto& prev = work[j - 1];
                p.weighted = prev.weighted * (1 - f) + p.weighted * f;
                p.w = std::lerp(prev.w, p.w, f);
            }
        }
        require(std::abs(work.back().w) > 1e-12);
        curve.push_back(work.back().weighted * (1000 / work.back().w));
    }
    return curve;
}

bool usable(const Curve& curve) {
    double length = 0;
    for (std::size_t i = 0; i < curve.size(); ++i) {
        const auto& p = curve[i];
        if (!(std::abs(p.x) <= 1e6 && std::abs(p.y) <= 1e6 && std::abs(p.z) <= 1e6))
            return false;
        if (i) length += (p - curve[i - 1]).length();
    }
    return length >= 1e-5;
}

struct Record {
    Curve points;
    std::vector<U32> children;
    bool owned = false;
    bool visited = false;
};

Record decodeCurve(Bytes payload, unsigned width) {
    require(payload.size() >= 3);
    Reader field{payload};
    const unsigned type = field.byte();
    const unsigned flags = field.byte();
    Scalars in{{field.rest.substr(0, field.rest.size() - 1)}, width};
    Record rec;
    switch (type) {
    case 1:
    case 4:
        rec.points = conic(in, flags);
        break;
    case 2: {
        const auto n = in.little();
        require(n > 0 && n <= in.rest.size() / 4);
        rec.children.resize(n);
        for (auto& index : rec.children) index = in.little();
        break;
    }
    case 5: {
        const auto origin = in.point();
        rec.points = {origin * 1000, (origin + in.point()) * 1000};
        break;
    }
    case 6:
        rec.points = spline(in);
        break;
    case 7: {
        const auto n = in.little();
        require(n >= 2 && n <= in.rest.size() / (3 * width));
        rec.points.reserve(n);
        for (U32 i = 0; i < n; ++i) rec.points.push_back(in.point() * 1000);
        break;
    }
    default:
        break;
    }
    if (!usable(rec.points)) rec.points.clear();
    return rec;
}

void readTlvs(Bytes stream, const std::atomic<bool>* flag, auto visit) {
    const auto bytes = gunzip(stream, flag);
    Reader tlvs{bytes};
    while (!tlvs.rest.empty()) {
        require(!cancelled(flag));
        const auto tag = tlvs.little();
        const auto payload = tlvs.take(tlvs.little());
        visit(tag, payload);
    }
}

// Group declarations in stream 0 and curve memberships in stream 2 correspond
// by position. Only a mixed table distinguishes body geometry from references.
struct CurveGroups {
    std::vector<bool> groupHasProp;
    std::vector<std::vector<U32>> groups;

    void read(Bytes properties, Bytes memberships, Data& result, const std::atomic<bool>* flag) {
        if (properties.empty()) return;
        bool inGroup = false;
        readTlvs(properties, flag, [&](U32 tag, Bytes payload) {
            if (tag == 5) appearance(payload, result);
            if (tag == 0x01000008) {
                require(!inGroup && groupHasProp.size() < maxCurves);
                groupHasProp.push_back(false);
                inGroup = true;
            } else if (tag == 0x0a && inGroup) {
                groupHasProp.back() = true;
            } else if (tag == 0) {
                inGroup = false;
            }
        });
        if (inGroup || memberships.empty() ||
            std::find(groupHasProp.begin(), groupHasProp.end(), true) == groupHasProp.end() ||
            std::find(groupHasProp.begin(), groupHasProp.end(), false) == groupHasProp.end()) return;
        readTlvs(memberships, flag, [&](U32 tag, Bytes payload) {
            if (tag != 0x0100000f) return;
            Reader field{payload};
            const auto count = field.little();
            require(groups.size() < groupHasProp.size() && count <= field.rest.size() / 4);
            auto& indices = groups.emplace_back(count);
            for (auto& index : indices) index = field.little();
        });
    }

    std::vector<bool> allowList(std::size_t count) const {
        if (groups.empty() || groups.size() != groupHasProp.size()) return std::vector<bool>(count, true);
        std::vector<bool> allowed(count, false);
        for (std::size_t g = 0; g < groups.size(); ++g) {
            if (!groupHasProp[g]) continue;
            for (auto index : groups[g])
                if (index < count) allowed[index] = true;
        }
        return allowed;
    }
};

// Preserve the index of every tag 0x14, even when a curve is unsupported.
// Limit total sampled points as well as decompressed output, since a composite
// may refer to another composite multiple times.
struct CurveTable {
    std::size_t& remaining;
    std::vector<Record> records;

    void add(Bytes field, unsigned width) {
        require(records.size() < maxCurves);
        auto& rec = records.emplace_back();
        if (field.size() < 3) return;
        try {
            rec = decodeCurve(field, width);
        } catch (const InvalidCgf&) {
            return;
        }
        require(rec.points.size() <= remaining);
        remaining -= rec.points.size();
    }

    bool resolve(Record& rec, unsigned depth) {
        if (!rec.points.empty()) return true;
        if (rec.visited || rec.children.empty() || depth > 64) return false;
        rec.visited = true;
        std::size_t n = 0;
        for (auto child : rec.children) {
            if (child >= records.size() || !resolve(records[child], depth + 1)) return false;
            n += records[child].points.size();
            require(n <= remaining);
        }
        remaining -= n;
        auto& chain = rec.points;
        chain.reserve(n);
        for (std::size_t i = 0; i < rec.children.size(); ++i) {
            auto& record = records[rec.children[i]];
            record.owned = true;
            const auto& p = record.points;
            if (chain.empty()) {
                chain.insert(chain.end(), p.begin(), p.end());
                continue;
            }
            const auto gap = [&](Vec3 q) {
                return std::min((q - p.front()).lengthSq(), (q - p.back()).lengthSq());
            };
            if (i == 1 && gap(chain.front()) < gap(chain.back())) std::reverse(chain.begin(), chain.end());
            const bool flip = (chain.back() - p.back()).lengthSq() < (chain.back() - p.front()).lengthSq();
            const bool joined = gap(chain.back()) < 1e-12;
            if (flip) chain.insert(chain.end(), p.rbegin() + joined, p.rend());
            else chain.insert(chain.end(), p.begin() + joined, p.end());
        }
        return true;
    }

    void collect(Data& result, const CurveGroups& groups, const std::atomic<bool>* flag) {
        const auto allowed = groups.allowList(records.size());
        // Only visible roots claim children. A visible composite can still
        // reference any segment, even if the segment is not listed separately.
        for (std::size_t i = 0; i < records.size(); ++i) {
            require(!cancelled(flag));
            if (allowed[i]) resolve(records[i], 0);
        }
        for (std::size_t i = 0; i < records.size(); ++i) {
            require(!cancelled(flag));
            auto& rec = records[i];
            if (!allowed[i] || rec.owned || rec.points.empty()) continue;
            result.curves.push_back(std::move(rec.points));
        }
    }
};

struct CurveClusters {
    struct Cluster {
        std::size_t parent, count;
        BoundingBox3D bounds;
    };
    std::vector<Cluster> sets;

    explicit CurveClusters(const std::vector<BoundingBox3D>& boxes) {
        sets.reserve(boxes.size());
        for (const auto& b : boxes) sets.push_back({sets.size(), 1, b});
    }

    std::size_t root(std::size_t i) {
        while (sets[i].parent != i) {
            sets[i].parent = sets[sets[i].parent].parent;
            i = sets[i].parent;
        }
        return i;
    }

    std::size_t joinRoots(std::size_t a, std::size_t b) {
        if (a == b) return sets[a].count;
        if (sets[a].count < sets[b].count) std::swap(a, b);
        sets[b].parent = a;
        sets[a].count += sets[b].count;
        sets[a].bounds.expand(sets[b].bounds);
        sets[b].count = 0;
        return sets[a].count;
    }
};

double boxGap(const BoundingBox3D& a, const BoundingBox3D& b) {
    Vec3 gap;
    for (auto axis : {&Vec3::x, &Vec3::y, &Vec3::z})
        gap.*axis = std::max({0.0, a.minPt.*axis - b.maxPt.*axis, b.minPt.*axis - a.maxPt.*axis});
    return gap.length();
}

// Any 90% component must span the inner 80% of extrema on every axis.
// If even this lower bound leaves no room for a remote island, avoid the
// overlap sweep on dense models with thousands of coincident profiles.
bool canHaveRemoteIsland(const std::vector<BoundingBox3D>& boxes) {
    std::vector<double> extrema(boxes.size());
    const auto rank = extrema.begin() + boxes.size() / 10;
    BoundingBox3D core;
    for (auto axis : {&Vec3::x, &Vec3::y, &Vec3::z}) {
        std::transform(boxes.begin(), boxes.end(), extrema.begin(), [axis](const auto& b) { return b.minPt.*axis; });
        std::nth_element(extrema.begin(), rank, extrema.end());
        core.minPt.*axis = *rank;
        std::transform(boxes.begin(), boxes.end(), extrema.begin(), [axis](const auto& b) { return -b.maxPt.*axis; });
        std::nth_element(extrema.begin(), rank, extrema.end());
        core.maxPt.*axis = -*rank;
    }
    const double gap = std::max(12.0, 0.50 * core.diagonal());
    return std::any_of(boxes.begin(), boxes.end(), [&](const auto& b) { return boxGap(b, core) > gap; });
}

// Separate disjoint Z and Y bands before the X sweep. Otherwise parallel
// profiles with the same X extent produce a large number of false candidates.
void clusterBoxes(std::span<std::size_t> order, const std::vector<BoundingBox3D>& boxes,
                  CurveClusters& clusters, double pad, const std::atomic<bool>* flag, int depth = 0) {
    if (order.size() < 2) return;
    require(!cancelled(flag));
    constexpr std::array axes{&Vec3::z, &Vec3::y, &Vec3::x};
    const auto axis = axes[depth];
    std::sort(order.begin(), order.end(), [&](auto i, auto j) {
        return boxes[i].minPt.*axis < boxes[j].minPt.*axis;
    });
    if (axis != &Vec3::x) {
        while (!order.empty()) {
            double high = boxes[order.front()].maxPt.*axis;
            std::size_t count = 1;
            while (count < order.size() && boxes[order[count]].minPt.*axis <= high + pad) {
                high = std::max(high, boxes[order[count]].maxPt.*axis);
                ++count;
            }
            clusterBoxes(order.first(count), boxes, clusters, pad, flag, depth + 1);
            order = order.subspan(count);
        }
        return;
    }

    // Sweep from right to left. Once a curve joins a consecutive run, skip
    // the whole run instead of visiting every pair of overlapping boxes.
    std::vector<std::size_t> end(order.size());
    for (auto i = order.size(); i-- > 0;) {
        require(!cancelled(flag));
        const auto& a = boxes[order[i]];
        end[i] = i + 1;
        for (auto j = i + 1; j < order.size();) {
            const auto& b = boxes[order[j]];
            if (b.minPt.x > a.maxPt.x + pad) break;
            const auto u = clusters.root(order[i]), v = clusters.root(order[j]);
            if (u == v || (a.minPt.y <= b.maxPt.y + pad && b.minPt.y <= a.maxPt.y + pad &&
                           a.minPt.z <= b.maxPt.z + pad && b.minPt.z <= a.maxPt.z + pad)) {
                // Every remaining curve in this band is now connected.
                if (clusters.joinRoots(u, v) == order.size() - i) {
                    end[i] = order.size();
                    break;
                }
                if (end[i] == j) end[i] = end[j];
                j = end[j];
            } else {
                ++j;
            }
        }
    }
}

// A remote datum loop would otherwise be capped as a small disconnected face.
// Run after both precision streams so the decision and bounds cover the whole part.
void summarizeCurves(Data& data, const std::atomic<bool>* flag) {
    const auto n = data.curves.size();
    data.summary.topLevelCurveCount = n;
    std::vector<BoundingBox3D> boxes(n);
    for (std::size_t i = 0; i < n; ++i) {
        require(!cancelled(flag));
        for (const auto& p : data.curves[i]) boxes[i].expand(p);
        data.summary.boundsMm.expand(boxes[i]);
    }
    if (n < 20 || data.summary.boundsMm.diagonal() <= 12.0 || !canHaveRemoteIsland(boxes)) return;

    const double pad = std::max(1.0, 0.02 * data.summary.boundsMm.diagonal());
    CurveClusters clusters(boxes);
    std::vector<std::size_t> order(n);
    std::iota(order.begin(), order.end(), 0);
    clusterBoxes(order, boxes, clusters, pad, flag);
    const auto& sets = clusters.sets;
    const auto dom = std::max_element(sets.begin(), sets.end(), [](const auto& a, const auto& b) {
        return a.count < b.count;
    });
    const double diagonal = dom->bounds.diagonal();
    if (dom->count * 10 < n * 9 || diagonal <= 5.0 || dom->count == n) return;

    const double minGap = std::max(12.0, 0.50 * diagonal);
    std::size_t kept = 0;
    data.summary.boundsMm = {};
    for (std::size_t i = 0; i < n; ++i) {
        const auto& c = sets[clusters.root(i)];
        if (c.count <= 4 && c.bounds.diagonal() <= 0.15 * diagonal &&
            boxGap(c.bounds, dom->bounds) > minGap) continue;
        if (kept != i) data.curves[kept] = std::move(data.curves[i]);
        data.summary.boundsMm.expand(boxes[i]);
        ++kept;
    }
    data.curves.resize(kept);
    data.summary.topLevelCurveCount = kept;
}

Data parse(Bytes file, const std::atomic<bool>* flag) {
    const auto section = creoSection(file, "#CGFPersistTable");
    if (!section || cancelled(flag)) return {};
    std::size_t start = 0;
    for (;; ++start) {
        if (start >= 64 || start + 10 > section->size()) return {};
        const auto magic = section->substr(start, 10);
        if (magic.starts_with("DIV-OL0") && magic[7] >= '6' && magic[7] <= '9' && magic.ends_with("BL"))
            break;
    }
    const auto container = section->substr(start);
    Reader directory{container};
    directory.take(10);
    directory.little(); // Format version.
    const auto length = directory.little();
    const auto count = directory.little();
    require(count >= 2 && count <= 64 && length == 4 + count * 8);
    struct Entry { U32 id, offset; };
    std::array<Entry, 64> entries{};
    for (U32 i = 0; i < count; ++i) {
        const Entry e{directory.little(), directory.little()};
        require((e.id == 0x00ffffff) == (i == count - 1));
        require(e.offset <= container.size() &&
                (i ? e.offset >= entries[i - 1].offset : e.offset >= 22 + count * 8));
        entries[i] = e;
    }
    Data result;
    result.summary.hasCgf = true;
    auto streamAt = [&](U32 i) {
        return container.substr(entries[i].offset, entries[i + 1].offset - entries[i].offset);
    };
    Bytes properties, memberships;
    for (U32 i = 0; i + 1 < count; ++i) {
        if (entries[i].id == 0x01000000) properties = streamAt(i);
        if (entries[i].id == 0x01000002) memberships = streamAt(i);
    }
    CurveGroups groups;
    try {
        groups.read(properties, memberships, result, flag);
    } catch (const InvalidCgf&) {
        // Corrupt optional metadata must not discard valid geometry.
        if (cancelled(flag)) return {};
        groups = {};
    }
    std::size_t remaining = 8 * 1024 * 1024;
    for (U32 i = 0; i + 1 < count; ++i) {
        const auto id = entries[i].id;
        if (id != 0x01000003 && id != 0x01000004) continue;
        const auto stream = streamAt(i);
        if (stream.empty()) continue;
        CurveTable curves{remaining, {}};
        readTlvs(stream, flag, [&](U32 tag, Bytes payload) {
            if (tag == 0x14) curves.add(payload, id == 0x01000003 ? 4 : 8);
        });
        curves.collect(result, groups, flag);
    }
    summarizeCurves(result, flag);
    return result;
}

} // namespace

Data read(const std::string& absolutePath, const std::atomic<bool>* flag) {
    if (cancelled(flag)) return {};
    QFile file(QString::fromStdString(absolutePath));
    if (!file.open(QIODevice::ReadOnly) || file.size() <= 0) return {};
    const auto size = file.size();
    try {
        if (const auto* mapped = file.map(0, size))
            return parse({reinterpret_cast<const char*>(mapped), static_cast<std::size_t>(size)}, flag);
        const auto bytes = file.readAll();
        if (bytes.size() == size) return parse({bytes.constData(), static_cast<std::size_t>(size)}, flag);
    } catch (const InvalidCgf&) {
        return {};
    }
    return {};
}

} // namespace cgf

CreoCgfSummary inspectCreoCgfSummary(const std::string& absolutePath, const std::atomic<bool>* cancelFlag) {
    return cgf::read(absolutePath, cancelFlag).summary;
}

} // namespace ugnx::creo_detail
