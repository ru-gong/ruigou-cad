#include "ugnx/kernel/creo_bridge.h"
#include "creo_local.h"
#include "creo_cache.h"
#include "creo_resolve.h"

#include <QBuffer>
#include <QByteArrayView>
#include <QCryptographicHash>
#include <QDateTime>
#include <QDir>
#include <QEventLoop>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QNetworkAccessManager>
#include <QNetworkReply>
#include <QNetworkRequest>
#include <QRegularExpression>
#include <QSaveFile>
#include <QSettings>
#include <QSet>
#include <QStandardPaths>
#include <QTemporaryDir>
#include <QTemporaryFile>
#include <QTimer>
#include <QUrl>

#include <algorithm>
#include <array>
#include <charconv>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <new>
#include <optional>
#include <string_view>
#include <unordered_map>

namespace ugnx {
namespace {

using Kind = CreoFileKind;
using Model = CreoModelEntry;
using ScanResult = Result<CreoFolderScanResult>;
using ZipBytes = std::vector<std::uint8_t>;
using ZipResult = Result<ZipBytes>;
using Translation = Result<CreoTranslationOutput>;

bool cancelled(const std::atomic<bool>* flag) {
    return flag && flag->load(std::memory_order_relaxed);
}

bool isNative(Kind kind) {
    return kind == Kind::Assembly || kind == Kind::Part || kind == Kind::CreoViewPvz;
}

Kind fileKind(std::string_view ext) {
    if (ext == "asm") return Kind::Assembly;
    if (ext == "prt") return Kind::Part;
    if (ext == "drw") return Kind::Drawing;
    if (ext == "pvz") return Kind::CreoViewPvz;
    if (ext == "step" || ext == "stp") return Kind::NeutralStep;
    if (ext == "iges" || ext == "igs") return Kind::NeutralIges;
    if (ext == "stl") return Kind::MeshStl;
    if (ext == "obj") return Kind::MeshObj;
    if (ext == "brep") return Kind::Brep;
    return Kind::Other;
}

std::string lower(const std::string& text) {
    return QString::fromStdString(text).toLower().toStdString();
}

bool skipProjectEntry(const QString& name) {
    if (name == ".git" || name == "out" || name == "__macosx" || name == ".ds_store"
        || name.startsWith("trail.txt")) return true;
    for (const char* suffix : {".log", ".crc", ".inf", ".ger", ".m_p", ".win"}) {
        if (name.contains(suffix)) return true;
    }
    return false;
}

// The lightweight path predicate can stop at the first native model.
template <class Visitor>
bool visitProjectFiles(const QDir& dir, const Visitor& visitor,
                       const std::atomic<bool>* cancelFlag = nullptr, int levelsRemaining = 4) {
    const auto entries = dir.entryInfoList(QDir::Files | QDir::Dirs | QDir::Hidden
                                          | QDir::NoDotAndDotDot | QDir::NoSymLinks, QDir::Unsorted);
    for (const auto& entry : entries) {
        if (cancelled(cancelFlag)) return true;
        if (skipProjectEntry(entry.fileName().toLower()) || entry.isJunction()) continue;
        if (entry.isDir()) {
            if (levelsRemaining > 0 && visitProjectFiles(QDir(entry.absoluteFilePath()), visitor,
                                                          cancelFlag, levelsRemaining - 1)) return true;
        } else if (visitor(entry, parseCreoFilename(entry.fileName().toStdString()))) {
            return true;
        }
    }
    return false;
}

void keepLatest(std::map<std::string, Model>& models, const ParsedCreoFilename& parsed,
                const QFileInfo& file, const QDir& root) {
    const auto path = root.relativeFilePath(file.absoluteFilePath()).toStdString();
    const auto modified = file.lastModified().toMSecsSinceEpoch();
    auto [it, inserted] = models.try_emplace(parsed.logicalName);
    auto& model = it->second;
    if (!inserted) {
        ++model.totalVersionsFound;
        if (parsed.version < model.latestVersion) return;
        if (parsed.version == model.latestVersion && (modified < model.modifiedEpochMs
            || (modified == model.modifiedEpochMs && path >= model.relativePath))) return;
    }
    model.logicalName = parsed.logicalName;
    model.displayStem = parsed.displayStem;
    model.kind = parsed.kind;
    model.latestVersion = parsed.version;
    model.absolutePath = file.absoluteFilePath().toStdString();
    model.relativePath = path;
    model.fileSizeBytes = static_cast<std::uint64_t>(file.size());
    model.modifiedEpochMs = modified;
}

bool wordByte(unsigned char c) {
    return (c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_';
}

std::string_view canonicalStem(const Model& model) {
    return std::string_view(model.logicalName).substr(0, model.logicalName.rfind('.'));
}

// Index the known names once. A trie avoids a separate 16 MiB search for
// every part in every assembly, and permits punctuation inside a model name.
class StemIndex {
    struct Node {
        std::unordered_map<unsigned char, std::size_t> next;
        std::vector<std::size_t> models;
        bool wide = false;
    };
    std::vector<Node> nodes_;
    std::array<bool, 256> starts_{};

    void add(const QByteArray& stem, std::size_t id, bool wide) {
        if (stem.isEmpty()) return;
        starts_[static_cast<unsigned char>(stem.front())] = true;
        std::size_t node = 0;
        for (unsigned char c : stem) {
            const auto [it, inserted] = nodes_[node].next.try_emplace(c, nodes_.size());
            node = it->second;
            if (inserted) nodes_.emplace_back();
        }
        nodes_[node].models.push_back(id);
        nodes_[node].wide = wide;
    }

public:
    explicit StemIndex(const std::vector<Model>& models) : nodes_(1) {
        for (std::size_t i = 0; i < models.size(); ++i) {
            if (models[i].kind == Kind::CreoViewPvz) continue;
            const auto stem = QString::fromStdString(models[i].displayStem).toLower();
            add(stem.toUtf8(), i, false);
            QByteArray wide;
            for (QChar c : stem) {
                wide.append(static_cast<char>(c.unicode() & 0xff));
                wide.append(static_cast<char>(c.unicode() >> 8));
            }
            add(wide.toLower(), i, true);
        }
    }

    std::vector<std::size_t> references(const QByteArray& data, std::size_t source,
                                        const std::vector<Model>& models,
                                        const std::atomic<bool>* cancelFlag) const {
        const QByteArray bytes = data.toLower();
        const auto* p = reinterpret_cast<const unsigned char*>(bytes.constData());
        const auto n = bytes.size();
        std::vector<bool> seen(models.size());
        seen[source] = true;
        std::vector<std::size_t> found;
        for (qsizetype i = 0; i < n; ++i) {
            if ((i & 0xffff) == 0 && cancelled(cancelFlag)) return {};
            if (!starts_[p[i]]) continue;
            const bool asciiStart = i == 0 || !wordByte(p[i - 1]);
            const bool wideStart = i < 2 || p[i - 1] != 0 || !wordByte(p[i - 2]);
            if (!asciiStart && (!wideStart || i + 1 == n || p[i + 1] != 0)) continue;
            std::size_t node = 0;
            for (qsizetype j = i; j < n; ++j) {
                const auto it = nodes_[node].next.find(p[j]);
                if (it == nodes_[node].next.end()) break;
                node = it->second;
                if (nodes_[node].models.empty()) continue;
                const bool wide = nodes_[node].wide;
                if (wide) {
                    if (!wideStart || (j + 2 < n && p[j + 2] == 0 && wordByte(p[j + 1]))) continue;
                    if (j == i + 1 && !asciiStart) continue;
                } else if (!asciiStart || (j + 1 < n && wordByte(p[j + 1]))) {
                    continue;
                } else if (i == j && j + 1 < n && p[j + 1] == 0) {
                    // Do not count each low byte of a wide word as an isolated ASCII model.
                    // The wide terminal at j+1 also checks any explicit .asm or .prt.
                    continue;
                }
                const auto suffix = QByteArrayView(bytes).sliced(j + 1);
                const bool part = wide ? suffix.startsWith(QByteArrayView(".\0p\0r\0t\0", 8)) : suffix.startsWith(".prt");
                const bool assembly = wide ? suffix.startsWith(QByteArrayView(".\0a\0s\0m\0", 8)) : suffix.startsWith(".asm");
                for (auto id : nodes_[node].models) {
                    if (!part && !assembly && canonicalStem(models[id]).size() < 3) continue;
                    if (seen[id] || (part && models[id].kind != Kind::Part)
                                 || (assembly && models[id].kind != Kind::Assembly)) continue;
                    seen[id] = true;
                    found.push_back(id);
                }
            }
        }
        std::sort(found.begin(), found.end());
        return found;
    }
};

std::string resolveReferences(CreoFolderScanResult& scan, const std::atomic<bool>* cancelFlag) {
    const creo_detail::CreoModelIndex index(scan);
    auto& models = scan.latestModels;
    std::optional<StemIndex> stems;
    std::vector<std::vector<std::size_t>> graph(models.size());
    for (std::size_t i = 0; i < models.size(); ++i) {
        if (cancelled(cancelFlag)) return "已取消 Creo 扫描。";
        auto& model = models[i];
        if (model.kind == Kind::CreoViewPvz) continue;
        const bool assembly = model.kind == Kind::Assembly;
        const auto data = assembly ? creo_detail::readCreoAssembly(model.absolutePath) : creo_detail::CreoAssemblyData{};
        const auto header = assembly ? data.header : creo_detail::inspectCreoHeader(model.absolutePath);
        if (!header.readOk || (assembly && !data.readOk)) return "无法读取 Creo 文件：" + model.absolutePath;
        model.hasUgcHeader = header.hasUgcHeader;
        model.isSkeletonModel = header.isSkeletonModel;
        if (!assembly) continue;
        if (data.hasNeuAsmSld) {
            // A malformed or empty members table must never turn binary bytes
            // into references. Count repeated occurrences as one graph edge.
            auto& targets = graph[i];
            for (const auto& member : data.members) {
                if (cancelled(cancelFlag)) return "已取消 Creo 扫描。";
                if (member.hidden) continue;
                const auto* child = index.resolve(member);
                if (child && child != &model) targets.push_back(static_cast<std::size_t>(child - models.data()));
            }
            std::sort(targets.begin(), targets.end());
            targets.erase(std::unique(targets.begin(), targets.end()), targets.end());
        } else {
            QFile file(QString::fromStdString(model.absolutePath));
            if (!file.open(QIODevice::ReadOnly)) return "无法读取 Creo 文件：" + model.absolutePath;
            const auto legacy = file.read(16 * 1024 * 1024);
            if (file.error() != QFileDevice::NoError) return "无法读取 Creo 文件：" + model.absolutePath;
            if (!stems) stems.emplace(models);
            graph[i] = stems->references(legacy, i, models, cancelFlag);
        }
        for (auto target : graph[i]) {
            model.referencedLogicalNames.push_back(models[target].logicalName);
            ++models[target].inDegree;
        }
    }

    // Count unique descendants, including shared subassemblies only once.
    // Mark the starting node visited so cycles cannot add their own root.
    std::vector<std::size_t> visited(models.size(), models.size());
    std::vector<std::size_t> stack;
    for (std::size_t i = 0; i < models.size(); ++i) {
        if (cancelled(cancelFlag)) return "已取消 Creo 扫描。";
        if (graph[i].empty()) continue;
        visited[i] = i;
        stack.push_back(i);
        while (!stack.empty()) {
            const auto node = stack.back();
            stack.pop_back();
            for (auto target : graph[node]) {
                if (visited[target] == i) continue;
                visited[target] = i;
                ++models[i].transitiveRefCount;
                if (!graph[target].empty()) stack.push_back(target);
            }
        }
    }
    return {};
}

void rankRoots(CreoFolderScanResult& scan, const std::string& folderStem) {
    const bool anyNonEmptyAssy = std::any_of(scan.latestModels.begin(), scan.latestModels.end(), [](const Model& model) {
        return model.kind == Kind::Assembly && model.transitiveRefCount > 0;
    });
    const auto priority = [&scan, anyNonEmptyAssy](const Model& model) {
        if (model.logicalName == scan.pinnedLogicalName) return 0;
        if (model.isSkeletonModel) return 6;
        if (model.kind == Kind::CreoViewPvz) return 3;
        if (model.kind == Kind::Part) return 4;
        if (anyNonEmptyAssy && model.transitiveRefCount == 0) return 5;
        return model.inDegree == 0 ? 1 : 2;
    };
    std::vector<const Model*> roots;
    for (const auto& model : scan.latestModels) roots.push_back(&model);
    std::sort(roots.begin(), roots.end(), [&](const Model* a, const Model* b) {
        if (priority(*a) != priority(*b)) return priority(*a) < priority(*b);
        if (a->transitiveRefCount != b->transitiveRefCount) return a->transitiveRefCount > b->transitiveRefCount;
        const bool aMatch = canonicalStem(*a) == folderStem;
        const bool bMatch = canonicalStem(*b) == folderStem;
        if (aMatch != bMatch) return aMatch;
        if (a->fileSizeBytes != b->fileSizeBytes) return a->fileSizeBytes > b->fileSizeBytes;
        return a->logicalName < b->logicalName;
    });
    for (const auto* root : roots) scan.rankedRootLogicalNames.push_back(root->logicalName);
}

} // namespace

ParsedCreoFilename parseCreoFilename(const std::string& fileName) {
    const auto separator = fileName.find_last_of("/\\");
    const auto name = fileName.substr(separator == std::string::npos ? 0 : separator + 1);
    auto dot = name.rfind('.');
    if (dot == std::string::npos || dot == 0 || dot + 1 == name.size()) return {};

    ParsedCreoFilename parsed;
    auto end = name.size();
    if (name[dot + 1] >= '0' && name[dot + 1] <= '9') {
        const auto number = std::from_chars(name.data() + dot + 1, name.data() + end, parsed.version);
        if (number.ec != std::errc() || number.ptr != name.data() + end
            || parsed.version < 1 || parsed.version > 999999) return {};
        parsed.hasVersionSuffix = true;
        end = dot;
        dot = name.rfind('.', end - 1);
        if (dot == std::string::npos || dot == 0) return {};
    }
    const auto ext = lower(name.substr(dot + 1, end - dot - 1));
    parsed.kind = fileKind(ext);
    if (parsed.kind == Kind::Other) return {};
    parsed.displayStem = name.substr(0, dot);
    parsed.canonicalStem = lower(parsed.displayStem);
    parsed.logicalName = parsed.canonicalStem + "." + ext;
    return parsed;
}

bool isCreoNativeModelPath(const std::string& path) {
    const QFileInfo entry(QString::fromStdString(path));
    if (!entry.isDir()) return isNative(parseCreoFilename(path).kind);
    return visitProjectFiles(QDir(entry.absoluteFilePath()), [](const QFileInfo&, const ParsedCreoFilename& parsed) {
        return isNative(parsed.kind);
    });
}

bool isCreoEcadPassiveStem(std::string_view canonicalStem) {
    // Match only known passive footprints. In particular, a generic SMD
    // suffix alone cannot distinguish a passive from a connector or IC.
    static const QRegularExpression passive(QStringLiteral(
        "^(?:"
        "(?:[rcdl]|fb|esd|tvs|led|ntc|ptc|zd)[0-9]{1,4}_"
        "(?:[rcdl](?:01005|0201|0402|0603|0805|1206|1210|1812|2010|2512)|(?:cap|res|ind|led|diode)-smd|led0|sod-)"
        "|(?:[rcdl](?:01005|0201|0402|0603|0805|1206|1210)|led0(?:201|402|603|805)|(?:cap|res|ind|led|diode)-smd)[-_]"
        "|22_passive_components)"), QRegularExpression::CaseInsensitiveOption);
    return passive.match(QString::fromUtf8(canonicalStem.data(), static_cast<qsizetype>(canonicalStem.size()))).hasMatch();
}

namespace creo_detail {

std::string normalizeCreoDiskStem(std::string_view stem) {
    const auto lowerStem = QString::fromUtf8(stem.data(), static_cast<qsizetype>(stem.size())).toLower();
    QString result;
    result.reserve(lowerStem.size());
    for (char32_t c : lowerStem.toUcs4()) {
        const auto category = QChar::category(c);
        if (c == 0xfffd || category == QChar::Other_Control || category == QChar::Other_Format ||
            category == QChar::Other_Surrogate || category == QChar::Other_PrivateUse ||
            category == QChar::Other_NotAssigned || !QChar::isPrint(c)) c = U'_';
        if (c == U'_' && result.endsWith(u'_')) continue;
        result.append(QChar::fromUcs4(c));
    }
    return result.toStdString();
}

CreoModelIndex::CreoModelIndex(const CreoFolderScanResult& scan) {
    byLogical_.reserve(scan.latestModels.size());
    byNormalized_.reserve(scan.latestModels.size());
    for (const auto& model : scan.latestModels) {
        if (model.kind != Kind::Assembly && model.kind != Kind::Part) continue;
        byLogical_.emplace(model.logicalName, &model);
        const auto key = normalizeCreoDiskStem(canonicalStem(model)) + (model.kind == Kind::Assembly ? ".asm" : ".prt");
        const auto [it, inserted] = byNormalized_.emplace(key, &model);
        if (!inserted) it->second = nullptr; // Ambiguous even if a third name maps here.
    }
}

const Model* CreoModelIndex::find(const std::string& logicalName) const {
    const auto it = byLogical_.find(logicalName);
    return it == byLogical_.end() ? nullptr : it->second;
}

static std::string memberStem(const std::string& raw) {
    if (raw.empty()) return {};
    const auto parsed = parseCreoFilename(raw);
    if (parsed.kind == Kind::Assembly || parsed.kind == Kind::Part) return parsed.canonicalStem;
    const auto sep = raw.find_last_of("/\\");
    return lower(sep == std::string::npos ? raw : raw.substr(sep + 1));
}

const Model* CreoModelIndex::lookup(const std::string& raw, bool assembly) const {
    return match(memberStem(raw), {}, assembly);
}

const Model* CreoModelIndex::resolve(const CreoMember& member) const {
    return match(memberStem(member.name), memberStem(member.familyName), member.type == 1);
}

const Model* CreoModelIndex::match(const std::string& stem, const std::string& family, bool assembly) const {
    const std::array extensions{assembly ? ".asm" : ".prt", assembly ? ".prt" : ".asm"};
    // Exact names (including a generic model or the other file kind) always win.
    for (const auto* ext : extensions) {
        for (const auto* name : {&stem, &family}) {
            if (name->empty()) continue;
            if (const auto* model = find(*name + ext)) return model;
        }
    }
    const auto disk = normalizeCreoDiskStem(stem);
    const auto generic = normalizeCreoDiskStem(family);
    for (const auto* ext : extensions) {
        for (const auto* name : {&disk, &generic}) {
            if (name->empty()) continue;
            const auto it = byNormalized_.find(*name + ext);
            if (it != byNormalized_.end() && it->second) return it->second;
        }
    }
    return nullptr;
}

} // namespace creo_detail

std::string effectiveCadExtensionLower(const std::string& filePath) {
    const auto parsed = parseCreoFilename(filePath);
    if (parsed.kind == Kind::NeutralStep) return "step";
    if (parsed.kind == Kind::NeutralIges) return "iges";
    if (parsed.kind == Kind::Other) return QFileInfo(QString::fromStdString(filePath)).suffix().toLower().toStdString();
    return parsed.logicalName.substr(parsed.logicalName.rfind('.') + 1);
}

Result<CreoFolderScanResult> scanCreoPath(const std::string& folderOrModelFilePath) {
    return scanCreoPath(folderOrModelFilePath, nullptr);
}

Result<CreoFolderScanResult> scanCreoPath(const std::string& folderOrModelFilePath,
                                         const std::atomic<bool>* cancelFlag) {
    const QFileInfo input(QString::fromStdString(folderOrModelFilePath));
    if (!input.exists() || !input.isReadable())
        return ScanResult::failure(ErrorCode::IoError, "找不到或无法读取 Creo 工程：" + folderOrModelFilePath);

    CreoFolderScanResult scan;
    scan.skipEcadPassives = loadCreoBridgeConfigFromSettings().skipEcadPassives;
    if (!input.isDir()) {
        const auto parsed = parseCreoFilename(input.fileName().toStdString());
        if (!input.isFile() || !isNative(parsed.kind))
            return ScanResult::failure(ErrorCode::InvalidInput, "请选择 Creo 工程文件夹、装配、零件或 Creo View 包。");
        scan.pinnedLogicalName = parsed.logicalName;
    }
    const QDir root(input.isDir() ? input.absoluteFilePath() : input.absolutePath());
    scan.rootDirectory = root.absolutePath().toStdString();
    const bool package = scan.pinnedLogicalName.ends_with(".pvz");
    std::map<std::string, Model> native, neutral;
    visitProjectFiles(root, [&](const QFileInfo& file, const ParsedCreoFilename& parsed) {
        // A directly opened View package is self-contained. Resolve sibling
        // revisions without touching any unrelated native models.
        if (package && parsed.logicalName != scan.pinnedLogicalName) return false;
        if (isNative(parsed.kind)) {
            ++scan.totalCreoFilesScanned;
            keepLatest(native, parsed, file, root);
        } else if (parsed.kind == Kind::NeutralStep) {
            keepLatest(neutral, parsed, file, root);
        }
        return false;
    }, cancelFlag, package ? 0 : 4);
    if (cancelled(cancelFlag)) return ScanResult::failure(ErrorCode::IoError, "已取消 Creo 扫描。");
    if (!scan.pinnedLogicalName.empty() && !native.contains(scan.pinnedLogicalName))
        return ScanResult::failure(ErrorCode::InvalidInput, "所选 Creo 文件不在工程扫描范围内。");
    for (auto& item : native) scan.latestModels.push_back(std::move(item.second));
    if (auto error = resolveReferences(scan, cancelFlag); !error.empty())
        return ScanResult::failure(ErrorCode::IoError, std::move(error));
    const auto folderStem = root.dirName().toLower().toStdString();
    rankRoots(scan, folderStem);

    std::vector<const Model*> steps;
    for (const auto& item : neutral) steps.push_back(&item.second);
    std::sort(steps.begin(), steps.end(), [&](const Model* a, const Model* b) {
        const bool aMatch = canonicalStem(*a) == folderStem;
        const bool bMatch = canonicalStem(*b) == folderStem;
        if (aMatch != bMatch) return aMatch;
        if (a->fileSizeBytes != b->fileSizeBytes) return a->fileSizeBytes > b->fileSizeBytes;
        if (a->modifiedEpochMs != b->modifiedEpochMs) return a->modifiedEpochMs > b->modifiedEpochMs;
        return a->relativePath < b->relativePath;
    });
    for (const auto* step : steps) scan.neutralStepCandidates.push_back(step->absolutePath);
    return ScanResult::success(std::move(scan));
}

namespace {

constexpr auto kCrcTable = [] {
    std::array<std::uint32_t, 256> table{};
    for (std::uint32_t i = 0; i < table.size(); ++i) {
        auto crc = i;
        for (int bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1u) ? 0xedb88320u : 0u);
        table[i] = crc;
    }
    return table;
}();

void append16(ZipBytes& bytes, std::uint16_t n) {
    bytes.push_back(static_cast<std::uint8_t>(n));
    bytes.push_back(static_cast<std::uint8_t>(n >> 8));
}

void append32(ZipBytes& bytes, std::uint32_t n) {
    append16(bytes, static_cast<std::uint16_t>(n));
    append16(bytes, static_cast<std::uint16_t>(n >> 16));
}

struct ZipEntry {
    const Model* model;
    std::uint32_t offset = 0;
    std::uint32_t crc = 0;
};

void appendZipHeader(ZipBytes& bytes, const ZipEntry& entry, bool central) {
    const auto& name = entry.model->relativePath;
    const auto size = static_cast<std::uint32_t>(entry.model->fileSizeBytes);
    append32(bytes, central ? 0x02014b50 : 0x04034b50);
    if (central) append16(bytes, 20); // made by
    append16(bytes, 20);             // required version
    append16(bytes, 1 << 11);        // UTF-8
    append16(bytes, 0);              // store
    append16(bytes, 0);
    append16(bytes, 0x21);           // fixed DOS date 1980-01-01
    append32(bytes, entry.crc);
    append32(bytes, size);
    append32(bytes, size);
    append16(bytes, static_cast<std::uint16_t>(name.size()));
    append16(bytes, 0);              // extra length
    if (central) {
        append16(bytes, 0);          // comment length
        append16(bytes, 0);          // disk
        append16(bytes, 0);          // internal attributes
        append32(bytes, 0);          // external attributes
        append32(bytes, entry.offset);
    }
    bytes.insert(bytes.end(), name.begin(), name.end());
}

bool validZipName(const std::string& name) {
    if (name.empty() || name.size() > 65535 || name.find_first_of("\\:") != std::string::npos
        || name.find('\0') != std::string::npos) return false;
    const std::string path = "/" + name + "/";
    return path.find("//") == std::string::npos && path.find("/../") == std::string::npos
        && path.find("/./") == std::string::npos;
}

// Store-only ZIP32. Bound the total before allocating or narrowing offsets,
// and compute each CRC as the input file is read into the payload.
ZipResult packModels(const CreoFolderScanResult& scan, const std::atomic<bool>* cancelFlag) {
    if (scan.latestModels.empty() || scan.latestModels.size() >= 65535)
        return ZipResult::failure(ErrorCode::InvalidInput, "Creo 工程文件数超出 ZIP32 范围。");
    constexpr auto limit = std::numeric_limits<std::uint32_t>::max();
    std::uint64_t total = 22; // end of central directory
    std::vector<ZipEntry> entries;
    for (const auto& model : scan.latestModels) {
        if (model.kind == Kind::CreoViewPvz) continue; // Windows service accepts only native parts/assemblies.
        if (cancelled(cancelFlag)) return ZipResult::failure(ErrorCode::IoError, "已取消 Creo 打包。");
        if (!validZipName(model.relativePath))
            return ZipResult::failure(ErrorCode::InvalidInput, "无效的 Creo 文件相对路径：" + model.relativePath);
        const auto overhead = 30 + 46 + 2 * model.relativePath.size();
        if (model.fileSizeBytes >= limit || total + overhead + model.fileSizeBytes >= limit)
            return ZipResult::failure(ErrorCode::InvalidInput, "Creo 工程超出 ZIP32 大小限制（4 GB）。");
        total += overhead + model.fileSizeBytes;
        entries.push_back({&model});
    }
    if (entries.empty()) return ZipResult::failure(ErrorCode::InvalidInput, "请使用本机直读打开 Creo View 包。");
    ZipBytes bytes;
    try {
        bytes.reserve(static_cast<std::size_t>(total));
    } catch (const std::bad_alloc&) {
        return ZipResult::failure(ErrorCode::IoError, "内存不足，无法打包 Creo 工程。");
    }
    for (auto& entry : entries) {
        if (cancelled(cancelFlag)) return ZipResult::failure(ErrorCode::IoError, "已取消 Creo 打包。");
        const auto& model = *entry.model;
        const auto* first = reinterpret_cast<const char8_t*>(model.absolutePath.data());
        std::ifstream source(std::filesystem::path(first, first + model.absolutePath.size()), std::ios::binary);
        if (!source) return ZipResult::failure(ErrorCode::IoError, "无法打开 Creo 文件：" + model.absolutePath);

        entry.offset = static_cast<std::uint32_t>(bytes.size());
        appendZipHeader(bytes, entry, false);
        auto crc = 0xffffffffu;
        for (auto left = model.fileSizeBytes; left > 0;) {
            if (cancelled(cancelFlag)) return ZipResult::failure(ErrorCode::IoError, "已取消 Creo 打包。");
            const auto count = static_cast<std::size_t>(std::min<std::uint64_t>(left, 256 * 1024));
            const auto start = bytes.size();
            bytes.resize(start + count);
            if (!source.read(reinterpret_cast<char*>(bytes.data() + start), static_cast<std::streamsize>(count)))
                return ZipResult::failure(ErrorCode::IoError, "读取 Creo 文件失败或文件已变更：" + model.absolutePath);
            for (std::size_t i = start; i < bytes.size(); ++i)
                crc = kCrcTable[(crc ^ bytes[i]) & 0xffu] ^ (crc >> 8);
            left -= count;
        }
        if (source.peek() != std::char_traits<char>::eof() || source.bad())
            return ZipResult::failure(ErrorCode::IoError, "打包期间 Creo 文件已变更：" + model.absolutePath);
        entry.crc = crc ^ 0xffffffffu;
        for (unsigned i = 0; i < 4; ++i)
            bytes[entry.offset + 14 + i] = static_cast<std::uint8_t>(entry.crc >> (8 * i));
    }
    const auto centralOffset = static_cast<std::uint32_t>(bytes.size());
    for (const auto& entry : entries) appendZipHeader(bytes, entry, true);
    const auto centralSize = static_cast<std::uint32_t>(bytes.size()) - centralOffset;
    append32(bytes, 0x06054b50);
    append16(bytes, 0);
    append16(bytes, 0);
    append16(bytes, static_cast<std::uint16_t>(entries.size()));
    append16(bytes, static_cast<std::uint16_t>(entries.size()));
    append32(bytes, centralSize);
    append32(bytes, centralOffset);
    append16(bytes, 0);
    return ZipResult::success(std::move(bytes));
}

} // namespace

Result<std::vector<std::uint8_t>> buildCreoPayloadZip(const CreoFolderScanResult& scan) {
    return packModels(scan, nullptr);
}

CreoBridgeConfig loadStoredCreoBridgeConfig() {
    QSettings settings(QSettings::defaultFormat(), QSettings::UserScope, "UGNXStudio", "Studio4");
    CreoBridgeConfig cfg;
    settings.beginGroup("creoBridge");
    const int mode = settings.value("mode", 0).toInt();
    if (mode >= 0 && mode <= static_cast<int>(CreoTranslateMode::RemoteBridgeOnly))
        cfg.mode = static_cast<CreoTranslateMode>(mode);
    cfg.localCadmpegPath = settings.value("localCadmpegPath").toString().toStdString();
    cfg.endpointUrl = settings.value("endpointUrl", QString::fromStdString(cfg.endpointUrl)).toString().toStdString();
    cfg.authToken = settings.value("authToken").toString().toStdString();
    cfg.timeoutSec = settings.value("timeoutSec", cfg.timeoutSec).toInt();
    cfg.useLocalCache = settings.value("useLocalCache", cfg.useLocalCache).toBool();
    cfg.skipEcadPassives = settings.value("skipEcadPassives", cfg.skipEcadPassives).toBool();
    cfg.cacheDirectory = settings.value("cacheDirectory").toString().toStdString();
    return cfg;
}

CreoBridgeConfig loadCreoBridgeConfigFromSettings() {
    auto cfg = loadStoredCreoBridgeConfig();
    const auto mode = qEnvironmentVariable("RUIGOU_CREO_MODE").trimmed().toLower();
    if (mode == "local") cfg.mode = CreoTranslateMode::LocalPreferred;
    else if (mode == "local_only") cfg.mode = CreoTranslateMode::LocalOnly;
    else if (mode == "remote") cfg.mode = CreoTranslateMode::RemoteBridgeOnly;
    const auto skip = qEnvironmentVariable("RUIGOU_CREO_SKIP_ECAD_PASSIVES").trimmed();
    if (skip == "0" || skip == "1") cfg.skipEcadPassives = skip == "1";
    const auto exe = qEnvironmentVariable("RUIGOU_CADMPEG_EXE").trimmed();
    if (!exe.isEmpty()) cfg.localCadmpegPath = exe.toStdString();
    const auto endpoint = qEnvironmentVariable("RUIGOU_CREO_BRIDGE_URL").trimmed();
    const auto token = qEnvironmentVariable("RUIGOU_CREO_BRIDGE_TOKEN");
    if (!endpoint.isEmpty()) cfg.endpointUrl = endpoint.toStdString();
    if (!token.isEmpty()) cfg.authToken = token.toStdString();
    return cfg;
}

void saveCreoBridgeConfigToSettings(const CreoBridgeConfig& cfg) {
    QSettings settings(QSettings::defaultFormat(), QSettings::UserScope, "UGNXStudio", "Studio4");
    settings.beginGroup("creoBridge");
    settings.setValue("mode", static_cast<int>(cfg.mode));
    settings.setValue("localCadmpegPath", QString::fromStdString(cfg.localCadmpegPath));
    settings.setValue("endpointUrl", QString::fromStdString(cfg.endpointUrl));
    settings.setValue("authToken", QString::fromStdString(cfg.authToken));
    settings.setValue("timeoutSec", cfg.timeoutSec);
    settings.setValue("useLocalCache", cfg.useLocalCache);
    settings.setValue("skipEcadPassives", cfg.skipEcadPassives);
    settings.setValue("cacheDirectory", QString::fromStdString(cfg.cacheDirectory));
    settings.sync();
}

namespace {

using Response = Result<QByteArray>;

Response requestBridge(const CreoBridgeConfig& cfg, int timeoutMs, const std::atomic<bool>* cancelFlag,
                       const Model* root = nullptr, const QByteArray& payload = {}) {
    if (cancelled(cancelFlag)) return Response::failure(ErrorCode::IoError, "已取消 Creo 转换。");
    QString endpoint = QString::fromStdString(cfg.endpointUrl).trimmed();
    while (endpoint.endsWith('/')) endpoint.chop(1);
    QUrl url(endpoint, QUrl::StrictMode);
    if (!url.isValid() || (url.scheme() != "http" && url.scheme() != "https") || url.host().isEmpty()
        || !url.userInfo().isEmpty() || url.hasQuery() || url.hasFragment())
        return Response::failure(ErrorCode::InvalidInput, "请在 Creo 导入设置中输入有效的 HTTP 或 HTTPS 服务地址。");

    url.setPath(url.path() + (root ? "/api/v1/convert-creo" : "/api/v1/health"));
    QNetworkRequest request(url);
    // Never forward the model package or shared secret through a redirect.
    request.setAttribute(QNetworkRequest::RedirectPolicyAttribute, QNetworkRequest::ManualRedirectPolicy);
    if (!cfg.authToken.empty()) {
        if (cfg.authToken.find_first_of("\r\n\0", 0, 3) != std::string::npos)
            return Response::failure(ErrorCode::InvalidInput, "Creo 桥接令牌含有无效字符。");
        request.setRawHeader("X-RuiGou-Token", QByteArray::fromStdString(cfg.authToken));
    }
    if (root) {
        request.setRawHeader("Content-Type", "application/zip");
        request.setRawHeader("X-Root-Model", QUrl::toPercentEncoding(QString::fromStdString(root->relativePath), "/"));
        if (root->logicalName.find_first_of("\r\n\0", 0, 3) != std::string::npos)
            return Response::failure(ErrorCode::InvalidInput, "Creo 模型名含有无效字符。");
        request.setRawHeader("X-Logical-Name", QByteArray::fromStdString(root->logicalName));
    }

    // Construct the manager on the calling thread, including when the caller
    // is a pool worker without a running event loop.
    QEventLoop loop;
    QNetworkAccessManager manager;
    QTimer deadline, poll;
    bool timedOut = false;
    auto* reply = root ? manager.post(request, payload) : manager.get(request);
    QObject::connect(reply, &QNetworkReply::finished, &loop, &QEventLoop::quit);
    deadline.setSingleShot(true);
    QObject::connect(&deadline, &QTimer::timeout, &loop, [&] {
        timedOut = true;
        reply->abort();
    });
    deadline.start(std::max(1, timeoutMs));
    if (cancelFlag) {
        QObject::connect(&poll, &QTimer::timeout, &loop, [&] {
            if (cancelled(cancelFlag)) reply->abort();
        });
        poll.start(40);
    }
    if (!reply->isFinished()) loop.exec(QEventLoop::ExcludeUserInputEvents);
    if (cancelled(cancelFlag)) return Response::failure(ErrorCode::IoError, "已取消 Creo 转换。");
    if (timedOut) return Response::failure(ErrorCode::IoError, "Creo 无头转换桥接服务超时：" + endpoint.toStdString());

    const int status = reply->attribute(QNetworkRequest::HttpStatusCodeAttribute).toInt();
    auto body = reply->readAll();
    if (reply->error() != QNetworkReply::NoError || status < 200 || status >= 300) {
        const auto error = QJsonDocument::fromJson(body).object().value("error").toString().trimmed();
        if (!error.isEmpty()) return Response::failure(ErrorCode::IoError, "Creo 转换服务：" + error.toStdString());
        const auto detail = status ? QString("HTTP %1").arg(status) : reply->errorString();
        return Response::failure(ErrorCode::IoError,
            QStringLiteral("无法连接 Creo 无头转换桥接服务 (%1)：%2。请在【文件 → 导入 → Creo 导入设置】"
                           "配置运行 ruigou_creo_bridge.py 的 Windows 主机地址。").arg(endpoint, detail).toStdString());
    }
    return Response::success(std::move(body));
}

QDir stepCache(const std::string& cacheDir) {
    if (!cacheDir.empty()) return QDir(QString::fromStdString(cacheDir));
    // CacheLocation can include the GUI bundle identifier on macOS.
    const auto base = QStandardPaths::writableLocation(QStandardPaths::GenericCacheLocation);
    if (!base.isEmpty()) return QDir(QDir(base).filePath("RuGong/RuGongCAD/creo_step_cache"));
    return QDir(QDir(QStandardPaths::writableLocation(QStandardPaths::CacheLocation)).filePath("creo_step_cache"));
}

struct CacheFiles {
    QSet<QString> projects;
    QFileInfoList files;
    std::uint64_t bytes = 0;
};

CacheFiles cacheFiles(const std::string& cacheDir) {
    CacheFiles entries;
    const auto dir = stepCache(cacheDir);
    bool hasManifest = false;
    const auto filters = QDir::Files | QDir::NoSymLinks;
    for (const auto& file : dir.entryInfoList(filters, QDir::Unsorted)) {
        // Cache overrides may point to a folder containing unrelated user files.
        const auto name = file.fileName();
        if (!creo_detail::isCacheKey(QStringView(name).left(64))) continue;
        const auto suffix = name.mid(64);
        if (suffix == ".step" || suffix == ".manifest.json") {
            entries.projects.insert(name.left(64));
            entries.bytes += static_cast<std::uint64_t>(file.size());
            hasManifest |= suffix == ".manifest.json";
        } else if (suffix != ".warnings.json" && suffix != ".step.warnings.json"
                   && suffix != ".brep" && suffix != ".meta.json") continue;
        entries.files.push_back(file);
    }
    const QDir parts(dir.filePath("parts"));
    if (!QFileInfo(parts.path()).isSymLink()) {
        for (const auto& file : parts.entryInfoList(filters, QDir::Unsorted)) {
            const auto name = file.fileName();
            if (!creo_detail::isCacheKey(QStringView(name).left(64))) continue;
            if (name.mid(64) != ".brep" && name.mid(64) != ".meta.json") continue;
            entries.files.push_back(file);
            if (hasManifest) entries.bytes += static_cast<std::uint64_t>(file.size());
        }
    }
    return entries;
}

Result<QByteArray> sampleModel(const Model& model) {
    using Sample = Result<QByteArray>;
    QFile file(QString::fromStdString(model.absolutePath));
    const QFileInfo info(file);
    const auto size = static_cast<qint64>(model.fileSizeBytes);
    if (info.isSymLink() || info.size() != size || info.lastModified().toMSecsSinceEpoch() != model.modifiedEpochMs)
        return Sample::failure(ErrorCode::IoError, "扫描后模型已变更，请重新打开工程：" + model.absolutePath);
    if (!file.open(QIODevice::ReadOnly))
        return Sample::failure(ErrorCode::IoError, "无法读取 Creo 文件：" + model.absolutePath);
    const auto block = std::min<qint64>(size, 4096);
    const auto head = file.read(block);
    if (head.size() != block || (size > block && !file.seek(size - block)))
        return Sample::failure(ErrorCode::IoError, "无法读取 Creo 文件头：" + model.absolutePath);
    const auto tail = size == block ? head : file.read(block);
    if (tail.size() != block)
        return Sample::failure(ErrorCode::IoError, "无法读取 Creo 文件尾：" + model.absolutePath);
    return Sample::success(QCryptographicHash::hash(head + tail, QCryptographicHash::Sha256));
}

Result<QString> cacheKey(const CreoFolderScanResult& scan, const Model& root, const CreoBridgeConfig& cfg,
                         const std::atomic<bool>* cancelFlag) {
    const bool local = cfg.mode != CreoTranslateMode::RemoteBridgeOnly;
    std::vector<const Model*> ordered;
    if (local && root.kind != Kind::Assembly) ordered.push_back(&root);
    else {
        for (const auto& model : scan.latestModels)
            if (model.kind != Kind::CreoViewPvz) ordered.push_back(&model);
    }
    std::sort(ordered.begin(), ordered.end(), [](const Model* a, const Model* b) {
        return a->relativePath < b->relativePath;
    });

    QCryptographicHash hash(QCryptographicHash::Sha256);
    const auto field = [&hash](const QByteArray& value) {
        hash.addData(QByteArray::number(static_cast<qlonglong>(value.size())) + ':');
        hash.addData(value);
    };
    field("ruigou-creo-cache-v1");
    field(local ? "local-v8" : "remote-v1");
    if (local) {
        field(QByteArray::fromStdString(cfg.localCadmpegPath));
        if (root.kind == Kind::Assembly)
            field(scan.skipEcadPassives && cfg.skipEcadPassives ? "skip-passives" : "all");
    }
    field(QByteArray::fromStdString(root.relativePath));
    field(QByteArray::number(root.latestVersion));
    // Sampling every file serially dominated warm opens of large folders.
    // Validate in parallel and hash the results in stable project order.
    std::vector<Result<QByteArray>> samples(ordered.size());
    const auto sample = [&](std::size_t i) {
        if (cancelled(cancelFlag)) return false;
        samples[i] = sampleModel(*ordered[i]);
        return samples[i].ok();
    };
    if (ordered.size() >= 64) {
        creo_detail::runParallel(ordered.size(), sample);
    } else {
        for (std::size_t i = 0; i < ordered.size(); ++i) if (!sample(i)) break;
    }
    if (cancelled(cancelFlag)) return Result<QString>::failure(ErrorCode::IoError, "已取消 Creo 转换。");
    for (std::size_t i = 0; i < ordered.size(); ++i) {
        if (!samples[i].ok()) return Result<QString>::failure(samples[i].code, std::move(samples[i].message));
        const auto& entry = *ordered[i];
        field(QByteArray::fromStdString(entry.relativePath));
        field(QByteArray::number(entry.latestVersion));
        field(QByteArray::number(static_cast<qulonglong>(entry.fileSizeBytes)));
        field(QByteArray::number(static_cast<qlonglong>(entry.modifiedEpochMs)));
        field(*samples[i].value);
    }
    return Result<QString>::success(QString::fromLatin1(hash.result().toHex()));
}

struct ProjectInput {
    const Model* root;
    QString cacheBase;
};

Result<ProjectInput> prepareProject(const CreoFolderScanResult& scan, const std::string& rootLogicalName,
                                    const CreoBridgeConfig& cfg, const std::atomic<bool>* cancelFlag) {
    using Input = Result<ProjectInput>;
    if (cancelled(cancelFlag)) return Input::failure(ErrorCode::IoError, "已取消 Creo 转换。");
    const auto name = rootLogicalName.empty() && !scan.rankedRootLogicalNames.empty()
        ? scan.rankedRootLogicalNames.front() : lower(rootLogicalName);
    const auto root = std::find_if(scan.latestModels.begin(), scan.latestModels.end(),
                                  [&](const Model& model) { return model.logicalName == name; });
    if (root == scan.latestModels.end())
        return Input::failure(ErrorCode::InvalidInput, "找不到所选 Creo 顶层模型：" + name);
    if (cfg.mode == CreoTranslateMode::RemoteBridgeOnly && root->kind == Kind::CreoViewPvz)
        return Input::failure(ErrorCode::UnsupportedOperation,
            "Creo View 包需要本机直读，请在【Creo 导入设置】切换解析模式。");
    if (!cfg.useLocalCache) return Input::success({&*root, {}});
    auto key = cacheKey(scan, *root, cfg, cancelFlag);
    if (!key.ok()) return Input::failure(key.code, std::move(key.message));
    auto dir = stepCache(cfg.cacheDirectory);
    if (!dir.mkpath("."))
        return Input::failure(ErrorCode::IoError, "无法创建 Creo 缓存目录：" + dir.absolutePath().toStdString());
    return Input::success({&*root, dir.absoluteFilePath(*key.value)});
}

bool stepHeader(const QByteArray& data) {
    return data.left(4096).contains("ISO-10303-21");
}

bool copyStep(QIODevice& source, QIODevice& destination, const std::atomic<bool>* cancelFlag) {
    QByteArray buffer(1024 * 1024, Qt::Uninitialized);
    while (!cancelled(cancelFlag)) {
        const auto n = source.read(buffer.data(), buffer.size());
        if (n == 0) return source.atEnd();
        if (n < 0 || destination.write(buffer.constData(), n) != n) return false;
    }
    return false;
}

// Retain warnings on cache hits, especially when placements or exact geometry
// were unavailable. This is separate from cadmpeg's temporary dump sidecars.
void readWarnings(const QString& base, CreoTranslationOutput& output) {
    QFile file(base + ".warnings.json");
    if (QFileInfo(file).isSymLink() || !file.open(QIODevice::ReadOnly)) return;
    const auto warnings = QJsonDocument::fromJson(file.readAll()).array();
    for (const auto& warning : warnings)
        if (warning.isString()) output.warnings.push_back(warning.toString().toStdString());
}

} // namespace

CreoBridgeHealth checkCreoBridgeHealth(const CreoBridgeConfig& cfg, int timeoutMs) {
    auto result = requestBridge(cfg, timeoutMs, nullptr);
    CreoBridgeHealth health;
    if (!result.ok()) {
        health.message = std::move(result.message);
        return health;
    }
    const auto status = QJsonDocument::fromJson(*result.value).object();
    health.ok = status.value("ok").toBool();
    health.creoDetected = status.value("creoDetected").toBool();
    health.creoExecutable = status.value("creoExecutable").toString().toStdString();
    health.backend = status.value("backend").toString().toStdString();
    health.message = status.value("message").toString().toStdString();
    if (health.message.empty()) health.message = status.value("error").toString().toStdString();
    if (health.message.empty()) {
        if (health.ok) health.message = health.creoDetected ? "连接成功，已检测到 Creo。" : "连接成功，未检测到 Creo。";
        else health.message = "Creo 桥接服务未就绪或健康检查响应无效。";
    }
    return health;
}

std::pair<int, std::uint64_t> inspectCreoStepCache(const std::string& cacheDir) {
    const auto entries = cacheFiles(cacheDir);
    return {static_cast<int>(entries.projects.size()), entries.bytes};
}

int clearCreoStepCache(const std::string& cacheDir) {
    auto entries = cacheFiles(cacheDir);
    for (const auto& file : entries.files) {
        if (!QFile::remove(file.absoluteFilePath())) entries.projects.remove(file.fileName().left(64));
    }
    return static_cast<int>(entries.projects.size());
}

Result<CreoDirectImportOutput> importCreoDirectly(
    const CreoFolderScanResult& scan, const std::string& rootLogicalName, const CreoBridgeConfig& cfg,
    std::atomic<bool>* cancelFlag, const std::function<void(const std::string&)>& onStage) {
    using Direct = Result<CreoDirectImportOutput>;
    if (cfg.mode == CreoTranslateMode::RemoteBridgeOnly)
        return Direct::failure(ErrorCode::UnsupportedOperation, "远程桥接模式不支持本机直读。");
    auto input = prepareProject(scan, rootLogicalName, cfg, cancelFlag);
    if (!input.ok()) return Direct::failure(input.code, std::move(input.message));
    return creo_detail::decodeLocalProject(scan, *input.value->root, cfg, findLocalCadmpegExecutable(cfg.localCadmpegPath),
                                           input.value->cacheBase, cancelFlag, onStage);
}

Result<CreoTranslationOutput> translateCreoToCachedStep(
    const CreoFolderScanResult& scan, const std::string& rootLogicalName, const CreoBridgeConfig& cfg,
    std::atomic<bool>* cancelFlag, const std::function<void(const std::string&)>& onStage) {
    auto input = prepareProject(scan, rootLogicalName, cfg, cancelFlag);
    if (!input.ok()) return Translation::failure(input.code, std::move(input.message));
    const auto& [root, base] = *input.value;
    // Only the explicit remote mode may transmit a project.
    const bool local = cfg.mode != CreoTranslateMode::RemoteBridgeOnly;
    CreoTranslationOutput output;
    output.modelDisplayName = root->displayStem;
    output.rootRelativePath = root->relativePath;
    if (!local) output.packagedModelCount = static_cast<int>(std::count_if(
        scan.latestModels.begin(), scan.latestModels.end(), [](const Model& model) {
            return model.kind != Kind::CreoViewPvz;
        }));
    QString path;
    if (cfg.useLocalCache) {
        path = base + ".step";
        QFile cache(path);
        if (QFileInfo(path).isSymLink())
            return Translation::failure(ErrorCode::IoError, "Creo 缓存文件不能是符号链接。");
        if (cache.open(QIODevice::ReadOnly) && stepHeader(cache.read(4096))) {
            output.stepFilePath = path.toStdString();
            output.fromCache = true;
            if (local) readWarnings(base, output);
            return Translation::success(std::move(output));
        }
    }

    std::optional<QTemporaryDir> scratch;
    QFile decoded;
    QBuffer remote;
    if (local) {
        scratch.emplace();
        if (!scratch->isValid())
            return Translation::failure(ErrorCode::IoError, "无法创建 Creo 离线解码临时目录。");
        decoded.setFileName(scratch->filePath("project.step"));
        auto result = creo_detail::decodeLocalProject(scan, *root, cfg, findLocalCadmpegExecutable(cfg.localCadmpegPath),
                                                      base, cancelFlag, onStage, decoded.fileName());
        if (!result.ok()) return Translation::failure(result.code, std::move(result.message));
        output.fromCache = result.value->fromCache;
        output.warnings = std::move(result.value->warnings);
        if (!decoded.open(QIODevice::ReadOnly) || !stepHeader(decoded.peek(4096)))
            return Translation::failure(ErrorCode::InvalidOutput, "本机直读未生成有效的 STEP 文件。");
    } else {
        if (onStage) onStage("打包最新版本的 Creo 组件…");
        auto zip = packModels(scan, cancelFlag);
        if (!zip.ok()) return Translation::failure(zip.code, std::move(zip.message));
        if (onStage) onStage("连接 Windows Creo 无头转换服务…");
        const int timeout = std::clamp(cfg.timeoutSec, 1, std::numeric_limits<int>::max() / 1000) * 1000;
        auto response = requestBridge(cfg, timeout, cancelFlag, &*root, QByteArray::fromRawData(
            reinterpret_cast<const char*>(zip.value->data()), static_cast<qsizetype>(zip.value->size())));
        if (!response.ok()) return Translation::failure(response.code, std::move(response.message));
        if (!stepHeader(*response.value)) {
            const auto error = QJsonDocument::fromJson(*response.value).object().value("error").toString().trimmed();
            return Translation::failure(ErrorCode::IoError,
                error.isEmpty() ? "Creo 转换服务未返回有效的 STEP 文件。" : error.toStdString());
        }
        remote.setData(*response.value);
        remote.open(QIODevice::ReadOnly);
    }
    QIODevice& step = local ? static_cast<QIODevice&>(decoded) : static_cast<QIODevice&>(remote);
    if (cancelled(cancelFlag)) return Translation::failure(ErrorCode::IoError, "已取消 Creo 转换。");
    if (cfg.useLocalCache) {
        if (QFileInfo(path).isSymLink())
            return Translation::failure(ErrorCode::IoError, "Creo 缓存文件不能是符号链接。");
        QSaveFile file(path);
        if (!file.open(QIODevice::WriteOnly) || !copyStep(step, file, cancelFlag) || !file.commit())
            return Translation::failure(ErrorCode::IoError, "写入 Creo 缓存失败：" + file.errorString().toStdString());
    } else {
        QTemporaryFile file(QDir::temp().filePath("ruigou-creo-XXXXXX.step"));
        if (!file.open() || !copyStep(step, file, cancelFlag) || !file.flush())
            return Translation::failure(ErrorCode::IoError, "写入临时 STEP 文件失败：" + file.errorString().toStdString());
        path = file.fileName();
        file.setAutoRemove(false);
    }
    output.stepFilePath = path.toStdString();
    return Translation::success(std::move(output));
}

} // namespace ugnx
