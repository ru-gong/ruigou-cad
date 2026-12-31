#include "creo_local.h"
#include "creo_cache.h"
#include "creo_cgf.h"
#include "../scene_bounds.h"
#include "ugnx/assembly/assembly_doc.h"

#include <QCoreApplication>
#include <QDir>
#include <QElapsedTimer>
#include <QFile>
#include <QFileInfo>
#include <QProcess>
#include <QScopeGuard>
#include <QStandardPaths>
#include <QStringList>
#include <QTemporaryDir>

#include <BRepBndLib.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <Bnd_Box.hxx>
#include <NCollection_IndexedMap.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp.hxx>
#include <TopTools_ShapeMapHasher.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <future>
#include <map>
#include <mutex>
#include <thread>
#include <optional>
#include <set>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace ugnx {
namespace {

using Json = nlohmann::json;
using Model = CreoModelEntry;
using Items = std::vector<ImportedStepItem>;
using Progress = std::function<void(const std::string&)>;
using CommandResult = Result<QString>;

bool cancelled(const std::atomic<bool>* flag) {
    return flag && flag->load(std::memory_order_relaxed);
}

// No shell or user-controlled command line. Keep only the diagnostic tail so
// a verbose converter cannot retain an entire assembly's log in the worker.
CommandResult runCadmpeg(const QString& executable, const QStringList& arguments,
                         const QString& workingDirectory, qint64 timeoutMs,
                         const std::atomic<bool>* cancelFlag) {
    if (cancelled(cancelFlag)) return CommandResult::failure(ErrorCode::IoError, "已取消本机直读。");
    QProcess process;
    process.setProcessChannelMode(QProcess::MergedChannels);
    process.setStandardInputFile(QProcess::nullDevice());
    if (!workingDirectory.isEmpty()) process.setWorkingDirectory(workingDirectory);
    QElapsedTimer timer;
    timer.start();
    process.start(executable, arguments);
    QByteArray log;
    while (process.state() != QProcess::NotRunning) {
        const auto remaining = timeoutMs - timer.elapsed();
        if (cancelled(cancelFlag) || remaining <= 0) {
            process.kill();
            process.waitForFinished(1000);
            return CommandResult::failure(ErrorCode::IoError,
                cancelled(cancelFlag) ? "已取消本机直读。" : "cadmpeg 本机解码超时，请检查模型或调整超时设置。");
        }
        const auto wait = static_cast<int>(std::min<qint64>(30, remaining));
        if (process.state() == QProcess::Starting) process.waitForStarted(wait);
        else process.waitForFinished(wait);
        log = (log + process.readAllStandardOutput()).right(4096);
    }
    const auto text = QString::fromUtf8(log + process.readAllStandardOutput()).trimmed();
    if (process.error() == QProcess::FailedToStart)
        return CommandResult::failure(ErrorCode::IoError, "无法启动 cadmpeg：" + process.errorString().toStdString());
    if (process.exitStatus() != QProcess::NormalExit || process.exitCode() != 0)
        return CommandResult::failure(ErrorCode::InvalidOutput,
            "cadmpeg 解码失败：" + (text.isEmpty() ? process.errorString() : text.right(600)).toStdString());
    return CommandResult::success(text);
}

} // namespace

std::string findLocalCadmpegExecutable(const std::string& overridePath) {
#ifdef Q_OS_WIN
    const QString binary = QStringLiteral("cadmpeg.exe");
#else
    const QString binary = QStringLiteral("cadmpeg");
#endif
    QStringList paths{QString::fromStdString(overridePath).trimmed(),
                      qEnvironmentVariable("RUIGOU_CADMPEG_EXE").trimmed()};
    if (QCoreApplication::instance()) {
        const QDir app(QCoreApplication::applicationDirPath());
        paths << app.filePath(binary) << app.filePath("../Resources/bin/" + binary);
    }
    paths << "/opt/homebrew/bin/cadmpeg" << "/usr/local/bin/cadmpeg"
          << QDir::home().filePath(".cargo/bin/" + binary)
          << QDir::home().filePath(".local/bin/" + binary)
          << QStandardPaths::findExecutable("cadmpeg");
    for (const auto& path : paths) {
        if (path.isEmpty()) continue;
        const QFileInfo file(path);
        if (!file.isFile() || !file.isExecutable()) continue;
        const QString canonical = file.canonicalFilePath();
        return (canonical.isEmpty() ? file.absoluteFilePath() : canonical).toStdString();
    }
    return {};
}

bool probeLocalCadmpeg(std::string* versionOut, std::string* resolvedPathOut, const std::string& overridePath) {
    const auto executable = findLocalCadmpegExecutable(overridePath);
    if (resolvedPathOut) *resolvedPathOut = executable;
    if (versionOut) versionOut->clear();
    if (executable.empty()) return false;
    const auto probe = runCadmpeg(QString::fromStdString(executable), {"--version"}, {}, 3000, nullptr);
    if (!probe.ok()) return false;
    if (versionOut) *versionOut = probe.value->toStdString();
    return true;
}

namespace creo_detail {

bool runParallel(std::size_t count, const std::function<bool(std::size_t)>& job) {
    if (count <= 1) return !count || job(0);
    const auto limit = std::clamp(std::thread::hardware_concurrency(), 2u, 8u);
    std::atomic<std::size_t> next{0};
    std::atomic<bool> stop{false};
    const auto worker = [&] {
        try {
            while (!stop.load()) {
                const auto i = next.fetch_add(1);
                if (i >= count) return;
                if (!job(i)) stop.store(true);
            }
        } catch (...) {
            stop.store(true);
            throw;
        }
    };
    std::vector<std::future<void>> workers;
    for (std::size_t i = 0; i < std::min<std::size_t>(count, limit); ++i)
        workers.push_back(std::async(std::launch::async, worker));
    for (auto& task : workers) task.get();
    return !stop.load();
}

namespace {

struct FaceExtent {
    std::size_t item;
    int index;
    BoundingBox3D placedBounds;
    Vec3 center;
    double span = 0;
};

bool measureFace(const ImportedStepItem& item, FaceExtent& face) {
    BoundingBox3D bounds;
    try {
        Bnd_Box box;
        BRepBndLib::Add(item.body.faceAt(face.index), box, item.body.isTriangulationOnlyMesh());
        if (box.IsVoid() || box.IsOpen()) return false;
        auto& lo = bounds.minPt;
        auto& hi = bounds.maxPt;
        box.Get(lo.x, lo.y, lo.z, hi.x, hi.y, hi.z);
        for (const double value : {lo.x, lo.y, lo.z, hi.x, hi.y, hi.z})
            if (!std::isfinite(value) || std::abs(value) > 1'000'000.0) return false;
        if (bounds.diagonal() > 200'000.0) return false;
        // Keep the hard safety checks above, but measure the geometry itself
        // for statistics. Imported edge tolerances can pad a box by metres.
        box.SetGap(0);
        box.Get(lo.x, lo.y, lo.z, hi.x, hi.y, hi.z);
    } catch (const Standard_Failure&) {
        return false;
    }
    face.placedBounds = detail::placedBounds(bounds, item.placement);
    face.span = face.placedBounds.diagonal();
    face.center = face.placedBounds.center();
    return face.placedBounds.valid() && face.span <= 200'000.0 && std::isfinite(face.center.lengthSq());
}

double percentile(std::vector<double>& values, std::size_t percent) {
    // Nearest rank keeps a single outlier out of Q3 even for four faces.
    const auto rank = values.begin() + (percent * values.size() - 1) / 100;
    std::nth_element(values.begin(), rank, values.end());
    return *rank;
}

BoundingBox3D placedEdgeBounds(const ImportedStepItem& item, int index) {
    try {
        Bnd_Box box;
        BRepBndLib::Add(item.body.edgeAt(index), box, false);
        if (box.IsVoid() || box.IsOpen()) return {};
        box.SetGap(0);
        BoundingBox3D bounds;
        auto& lo = bounds.minPt;
        auto& hi = bounds.maxPt;
        box.Get(lo.x, lo.y, lo.z, hi.x, hi.y, hi.z);
        return detail::placedBounds(bounds, item.placement);
    } catch (const Standard_Failure&) {
        return {};
    }
}

// Dense cutouts can make a real panel much larger than the 90th percentile.
// For a span-only candidate, look for shared trim along at least half of its
// boundary edges, or a long shared seam on a narrow return lip.
bool hasSupportedTrim(const ImportedStepItem& item, int index, double maxSpan) {
    try {
        const auto edges = item.body.faceBoundaryEdges(index);
        std::size_t shared = 0;
        int seam = 0;
        for (int edge : edges) {
            if (item.body.adjacentFaceCountForEdge(edge) < 2) continue;
            seam = edge;
            ++shared;
        }
        if (shared >= 2 && shared * 2 >= edges.size()) return true;
        return shared == 1 && placedEdgeBounds(item, seam).diagonal() > maxSpan;
    } catch (const Standard_Failure&) {
        return false;
    }
}

bool protrudes(const BoundingBox3D& bounds, const BoundingBox3D& envelope) {
    for (auto axis : {&Vec3::x, &Vec3::y, &Vec3::z}) {
        if (bounds.minPt.*axis < envelope.minPt.*axis ||
            bounds.maxPt.*axis > envelope.maxPt.*axis) return true;
    }
    return false;
}

// A wide panel must not inherit its width tolerance along its thin axis.
BoundingBox3D paddedCgfBounds(const BoundingBox3D& bounds, double minimum, double fraction) {
    Vec3 margin;
    for (auto axis : {&Vec3::x, &Vec3::y, &Vec3::z}) {
        const double span = std::max(0.0, bounds.maxPt.*axis - bounds.minPt.*axis);
        margin.*axis = std::max(minimum, fraction * span);
    }
    return {bounds.minPt - margin, bounds.maxPt + margin};
}

bool exceedsCgfEnvelope(const BoundingBox3D& brepBox, const BoundingBox3D& cgfBounds) {
    return protrudes(brepBox, paddedCgfBounds(cgfBounds, 2.5, 0.05));
}

// A panel may be wide but only a few millimetres thick. Measure protrusion
// separately on each axis so the panel width cannot hide a carrier in depth.
struct SheetLimits {
    double maxSpan;
    BoundingBox3D envelope;

    bool rejects(const ImportedStepItem& item, const FaceExtent& face) const {
        if (face.span <= 350.0) return false;
        if (protrudes(face.placedBounds, envelope)) return true;
        return face.span > maxSpan && !hasSupportedTrim(item, face.index, maxSpan);
    }
};

SheetLimits sheetLimits(const std::vector<FaceExtent>& faces, std::vector<double>& spans) {
    const double p90Span = std::max(20.0, percentile(spans, 90));
    SheetLimits limits{std::max(450.0, 10.0 * p90Span), {}};
    // Reuse the span buffer as scratch for the six bounds percentiles.
    for (auto axis : {&Vec3::x, &Vec3::y, &Vec3::z}) {
        std::transform(faces.begin(), faces.end(), spans.begin(),
                       [axis](const auto& f) { return f.placedBounds.minPt.*axis; });
        const double lo = percentile(spans, 10);
        std::transform(faces.begin(), faces.end(), spans.begin(),
                       [axis](const auto& f) { return f.placedBounds.maxPt.*axis; });
        const double hi = percentile(spans, 90);
        const double margin = std::max(220.0, 6.0 * std::max(15.0, hi - lo));
        limits.envelope.minPt.*axis = lo - margin;
        limits.envelope.maxPt.*axis = hi + margin;
    }
    return limits;
}

void retainFaces(ImportedStepItem& item, const std::vector<int>& rejected) {
    const int count = item.body.faceCount();
    if (rejected.size() == static_cast<std::size_t>(count)) {
        item.body = {};
        return;
    }
    // A damaged sheet can contain disconnected patches. Keep their original
    // topology and locations, without sewing or inventing a closed shell.
    std::vector<bool> skip(count + 1);
    for (int index : rejected) skip[index] = true;
    BRep_Builder builder;
    TopoDS_Compound kept;
    builder.MakeCompound(kept);
    for (int i = 1; i <= count; ++i)
        if (!skip[i]) builder.Add(kept, item.body.faceAt(i));

    if (!item.faceColors.empty()) {
        // BrepBody::faceAt uses the original 1-based TopExp face map.
        NCollection_IndexedMap<TopoDS_Shape, TopTools_ShapeMapHasher> newFaces;
        TopExp::MapShapes(kept, TopAbs_FACE, newFaces);
        std::map<int, ColorRgba> colors;
        for (const auto& [oldIndex, color] : item.faceColors) {
            if (oldIndex < 1 || oldIndex > count || skip[oldIndex]) continue;
            const int index = newFaces.FindIndex(item.body.faceAt(oldIndex));
            if (index > 0) colors.emplace(index, color);
        }
        item.faceColors = std::move(colors);
    }
    item.body.setShape(kept);
}

BoundingBox3D placedBodyBounds(const Items& items) {
    BoundingBox3D bounds;
    for (const auto& item : items)
        bounds.expand(detail::placedBounds(item.body.boundingBox(), item.placement));
    return bounds;
}

} // namespace

void sanitizeDecodedCreoItems(Items& items, const std::string& logicalName,
                              std::vector<std::string>& warnings, const CreoCgfSummary* cgf) {
    std::optional<BoundingBox3D> allowed;
    if (cgf && cgf->hasCgf && cgf->boundsMm.valid())
        allowed = paddedCgfBounds(cgf->boundsMm, 2.0, 0.03);
    // Validate solids lazily, once per body across both envelope checks.
    std::vector<std::optional<bool>> solid(items.size());
    const auto isSolid = [&](std::size_t i) {
        if (!solid[i].has_value()) solid[i] = items[i].body.isValidSolid();
        return *solid[i];
    };
    std::vector<std::vector<int>> rejected(items.size());
    std::vector<FaceExtent> faces;
    std::size_t total = 0;
    for (const auto& item : items) total += item.body.faceCount();
    faces.reserve(total);
    for (std::size_t i = 0; i < items.size(); ++i) {
        const int count = items[i].body.faceCount();
        for (int index = 1; index <= count; ++index) {
            FaceExtent face{i, index};
            if (!measureFace(items[i], face) ||
                (allowed && protrudes(face.placedBounds, *allowed) && !isSolid(i)))
                rejected[i].push_back(index);
            else
                faces.push_back(face);
        }
    }

    if (total >= 4 && !faces.empty()) {
        const auto center = detail::medianCenter(faces, [](const auto& f) { return f.center; });
        std::vector<double> spans, distances;
        spans.reserve(faces.size());
        distances.reserve(faces.size());
        for (const auto& face : faces) {
            spans.push_back(face.span);
            distances.push_back((face.center - center).length());
        }
        const double radius = std::max(50.0, percentile(distances, 75) + percentile(spans, 75));
        const double maxSpan = std::max(10'000.0, 100.0 * radius);
        const double maxReach = std::max(25'000.0, 150.0 * radius);
        std::optional<SheetLimits> sheet;
        if (faces.size() >= 20) sheet = sheetLimits(faces, spans);
        for (const auto& face : faces) {
            const auto& item = items[face.item];
            const double reach = (face.center - center).length() + 0.5 * face.span;
            if (face.span <= maxSpan && reach <= maxReach && (!sheet || !sheet->rejects(item, face))) continue;
            if (!isSolid(face.item)) rejected[face.item].push_back(face.index);
        }
    }

    std::size_t removed = 0;
    for (std::size_t i = 0; i < items.size(); ++i) {
        if (rejected[i].empty()) continue;
        removed += rejected[i].size();
        retainFaces(items[i], rejected[i]);
    }
    std::erase_if(items, [](const auto& item) { return !item.body.faceCount(); });
    const auto removalWarning = [](const auto& warning) {
        return warning.find("越界未裁剪构造面") != std::string::npos;
    };
    if (removed && std::none_of(warnings.begin(), warnings.end(), removalWarning))
        warnings.push_back(logicalName + " 已自动剔除 " + std::to_string(removed) + " 个越界未裁剪构造面。");
}

bool needsCreoCgfUpgrade(const Model& model, const Items& items, const CreoCgfSummary& cgf) {
    if (model.kind != CreoFileKind::Part || !cgf.hasCgf || !cgf.topLevelCurveCount || !cgf.boundsMm.valid())
        return false;
    if (items.empty()) return true;
    std::size_t totalFaces = 0;
    bool hasSolid = false;
    for (const auto& item : items) {
        if (item.body.isTriangulationOnlyMesh()) return false;
        hasSolid = hasSolid || item.body.solidCount() > 0;
        totalFaces += item.body.faceCount();
    }
    // Even a shell with no free edges can have broken trims. Let the mesh
    // coverage check decide whether the reconstructed surface can replace it.
    if (!hasSolid && cgf.topLevelCurveCount >= 4) return true;

    // An inverted extrusion cap can turn a thin film into a valid solid.
    const auto brepBox = placedBodyBounds(items);
    if (cgf.topLevelCurveCount >= 12 && brepBox.valid() && exceedsCgfEnvelope(brepBox, cgf.boundsMm))
        return true;
    const auto diagonal = cgf.boundsMm.diagonal();
    if (cgf.topLevelCurveCount >= 20 && diagonal > 5.0 &&
        (!brepBox.valid() || brepBox.diagonal() < 0.65 * diagonal)) return true;
    return totalFaces <= 4 && cgf.topLevelCurveCount >= 200;
}

namespace {

// Optional fields are frequently absent or null in CADIR. Never copy a whole
// product definition or tessellation while looking up one of its attributes.
const Json& field(const Json& object, const char* key) {
    static const Json missing;
    const auto it = object.find(key);
    return it == object.end() ? missing : *it;
}

std::string text(const Json& value) {
    return value.is_string() ? value.get<std::string>() : std::string{};
}

std::string lower(const std::string& name) {
    return QString::fromStdString(name).trimmed().toLower().toStdString();
}

const Json& rootDefinition(const Json& doc) {
    const auto& definitions = field(field(doc, "model"), "product_definitions");
    const Json* file = nullptr;
    const Json* owner = nullptr;
    for (const auto& def : definitions) {
        if (field(def, "id") == "creo:model:product_definition#root") return def;
        if (!file && field(field(def, "storage"), "kind") == "file") file = &def;
        if (!owner && !field(def, "occurrences").empty()) owner = &def;
    }
    static const Json empty;
    return file ? *file : owner ? *owner : empty;
}

double unitScaleToMm(const Json& doc) {
    const auto& root = rootDefinition(doc);
    auto unit = text(field(field(root, "units"), "length"));
    if (unit.empty()) unit = text(field(field(doc, "units"), "length"));
    const auto key = lower(unit);
    if (key == "cm" || key == "centimeter") return 10;
    if (key == "m" || key == "meter") return 1000;
    if (key == "in" || key == "inch") return 25.4;
    if (key == "ft" || key == "foot") return 304.8;
    if (key == "um" || key == "micrometer" || key == "µm") return 0.001;
    return 1.0; // millimeter, mm, or no declared length unit
}

struct Placement {
    RigidTransform rigid;
    bool mirroredX = false;
};

std::optional<RigidTransform> readMatrix(const Json& matrix, double scale) {
    RigidTransform raw;
    if (!matrix.is_null()) {
        if (!matrix.is_array() || matrix.size() < 3) return std::nullopt;
        std::array<double, 3> t{};
        for (int i = 0; i < 3; ++i) {
            const auto& row = matrix[i];
            if (!row.is_array() || row.size() != 4) return std::nullopt;
            for (int j = 0; j < 4; ++j) {
                if (!row[j].is_number()) return std::nullopt;
                const double v = row[j].get<double>();
                if (j == 3) t[i] = v * scale;
                else raw.rot[i * 3 + j] = v;
            }
        }
        raw.trans = {t[0], t[1], t[2]};
    }
    return raw;
}

// A reflected parent contributes a left multiplication by diag(-1,1,1)
// to each child, including its translation. Factor any remaining reflection
// onto the right so only the leaf geometry ever needs to be mirrored.
std::optional<Placement> decodePlacement(RigidTransform raw, bool parentMirrored) {
    if (parentMirrored) {
        for (int j = 0; j < 3; ++j) raw.rot[j] = -raw.rot[j];
        raw.trans.x = -raw.trans.x;
    }
    Vec3 x = raw.applyVector({1, 0, 0});
    Vec3 y = raw.applyVector({0, 1, 0});
    Vec3 z = raw.applyVector({0, 0, 1});
    const double det = x.cross(y).dot(z);
    if (!std::isfinite(det) || std::abs(det) < 1e-12 || !std::isfinite(raw.trans.lengthSq()))
        return std::nullopt;
    if (det < 0) x = -x;
    x = x.normalized();
    y = y - x * x.dot(y);
    if (y.lengthSq() < 1e-20) return std::nullopt;
    y = y.normalized();
    z = x.cross(y).normalized();
    raw.rot = {x.x, y.x, z.x, x.y, y.y, z.y, x.z, y.z, z.z};
    return Placement{raw, det < 0};
}

using Index = std::unordered_map<std::string, const Json*>;

Index indexById(const Json& array) {
    Index index;
    for (const auto& item : array) {
        const auto id = text(field(item, "id"));
        if (!id.empty()) index.emplace(id, &item);
    }
    return index;
}

struct Member {
    const Model* model;
    std::string name;
    RigidTransform transform;
};

using AssemblyData = std::vector<Member>;
using Output = Result<CreoDirectImportOutput>;

class Decoder {
public:
    Decoder(const CreoFolderScanResult& scan, const Model& root, const CreoBridgeConfig& cfg,
            const std::string& executable, const QString& cacheBase, const std::atomic<bool>* flag,
            const Progress& progress)
        : root_(root), index_(scan), executable_(QString::fromStdString(executable)),
          cacheBase_(cacheBase), timeoutMs_(std::max(1, cfg.timeoutSec) * qint64{1000}),
          skipPassives_(scan.skipEcadPassives && cfg.skipEcadPassives), flag_(flag), progress_(progress) {}

    Output load(const QString& stepPath);

private:
    const Model& root_;
    const CreoModelIndex index_;
    const QString executable_;
    const QString cacheBase_;
    const qint64 timeoutMs_;
    const bool skipPassives_;
    const std::atomic<bool>* flag_;
    const Progress& progress_;
    QTemporaryDir scratch_;
    LocalProject project_;
    std::vector<LocalPart*> pendingMeshCaches_;
    std::map<std::string, AssemblyData> assemblies_;
    std::atomic<unsigned> serial_{0};
    int skippedSkeletons_ = 0;
    int skippedPassives_ = 0;
    int skippedHidden_ = 0;
    bool manifestChanged_ = false;

    void checkCancel() const {
        if (cancelled(flag_)) throw std::runtime_error("已取消本机直读。");
    }
    void stage(const std::string& message) const {
        checkCancel();
        if (progress_) progress_(message);
    }
    QString scratchFile(const char* suffix) {
        return scratch_.path() + "/" + QString::number(++serial_) + QString::fromLatin1(suffix);
    }
    CommandResult run(const QStringList& args) const {
        auto result = runCadmpeg(executable_, args, scratch_.path(), timeoutMs_, flag_);
        // A failed launch, timeout or cancellation affects the entire job.
        if (result.code == ErrorCode::IoError) throw std::runtime_error(result.message);
        checkCancel();
        return result;
    }
    CommandResult convert(const Model& model);
    Result<Json> dump(const Model& model);
    enum class CgfUpgrade { NotNeeded, Rebuilt, Failed };
    CgfUpgrade upgradeCgf(LocalPart& part, bool forStep) const;
    void refreshCachedPart(LocalPart& part, bool forStep);
    void decodePart(LocalPart& part, bool forStep);
    bool decodeParts(bool fromManifest, bool forStep);
    const Model* resolve(const Json& def, const Json& occ, const Index& definitions);
    AssemblyData readAssembly(const Model& model);
    void walk(const Model& model, int parent, bool mirrored, std::set<std::string>& stack);
    void pruneEmptyOccurrences();
    Items placedBodies(const std::string& id);
    StepHierarchyImportResult buildHierarchy();
    ErrorCode exportStep(const std::string& path, std::string& error);
};

CommandResult Decoder::convert(const Model& model) {
    const QString output = scratchFile(".step");
    auto result = run({"convert", "--from", model.kind == CreoFileKind::CreoViewPvz ? "pvz" : "creo",
                       QString::fromStdString(model.absolutePath), "-o", output, "--to", "step:ap242-e3", "--force"});
    if (!result.ok()) return result;
    QFile step(output);
    if (!step.open(QIODevice::ReadOnly) || !step.read(4096).contains("ISO-10303-21"))
        return CommandResult::failure(ErrorCode::InvalidOutput, "cadmpeg 未生成有效的 STEP 文件。");
    return CommandResult::success(output);
}

Result<Json> Decoder::dump(const Model& model) {
    const QString path = scratchFile(".cadir.json");
    // Assembly projects can have hundreds of large dumps. Reclaim each
    // document and its fidelity report as soon as we have parsed the JSON.
    const auto cleanup = qScopeGuard([&] {
        QFile::remove(path);
        QFile::remove(scratch_.filePath(QFileInfo(path).completeBaseName() + ".fidelity.json"));
    });
    const auto status = run({"dump", "--from", "creo", QString::fromStdString(model.absolutePath),
                             "-o", path, "--force"});
    if (!status.ok()) return Result<Json>::failure(status.code, status.message);
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly))
        return Result<Json>::failure(ErrorCode::IoError, "无法读取 cadmpeg 生成的模型数据。");
    const auto data = file.readAll();
    checkCancel();
    auto doc = Json::parse(data.constData(), data.constData() + data.size(), nullptr, false);
    if (doc.is_discarded() || !field(doc, "model").is_object())
        return Result<Json>::failure(ErrorCode::InvalidOutput, "cadmpeg 未返回有效的 CADIR 模型。");
    return Result<Json>::success(std::move(doc));
}

// Tokens may span input blocks. Avoid loading an entire carrier-surface
// export just to determine that it has no trimmed or tessellated faces.
bool hasStepFaces(const QString& path, const std::atomic<bool>* flag) {
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) return false;
    QByteArray data;
    while (!file.atEnd() && !cancelled(flag)) {
        const auto block = file.read(256 * 1024);
        if (block.isEmpty()) break;
        data.append(block);
        for (const auto* token : {"ADVANCED_FACE", "FACE_SURFACE", "FACETED_BREP", "TESSELLATED_"})
            if (data.contains(token)) return true;
        data = data.right(16);
    }
    return false;
}

// v3 metadata uses these messages to identify the source of cached meshes.
constexpr char cgfReconstructed[] = " 已由 Creo 内嵌三维边网重建曲面。";
constexpr char cgfCompleted[] = " 原始 B-Rep 面片残缺，已由 Creo 内嵌三维边网补全完整曲面。";
constexpr char cgfOversized[] = " 原始 B-Rep 超出 Creo 几何范围，已由内嵌三维边网重建曲面。";
constexpr char cgfRetained[] = " 未能补全曲面，已保留原始 B-Rep。";

Decoder::CgfUpgrade Decoder::upgradeCgf(LocalPart& part, bool forStep) const {
    const auto& model = *part.model;
    const auto cgf = model.kind == CreoFileKind::Part
        ? inspectCreoCgfSummary(model.absolutePath, flag_) : CreoCgfSummary{};
    checkCancel();
    sanitizeDecodedCreoItems(part.items, model.logicalName, part.warnings, &cgf);
    if (!needsCreoCgfUpgrade(model, part.items, cgf)) return CgfUpgrade::NotNeeded;

    auto rebuilt = reconstructCreoCgfPart(model.absolutePath, model.displayStem, flag_);
    checkCancel();
    bool usable = rebuilt.ok() && !rebuilt.value->empty();
    const char* outcome = cgfReconstructed;
    if (usable && !part.items.empty()) {
        // A loose reference edge can span the whole part while the actual
        // triangulation covers only a small section of a sweep.
        TopLoc_Location location;
        const auto& mesh = BRep_Tool::Triangulation(rebuilt.value->front().body.faceAt(1), location);
        const auto triBounds = mesh.IsNull() ? BoundingBox3D{} : creoTriangulationBounds(*mesh);
        const auto brepBox = placedBodyBounds(part.items);
        // An exploded extrusion is not a reliable reference for mesh coverage.
        const bool oversized = exceedsCgfEnvelope(brepBox, cgf.boundsMm);
        const double targetDiagonal = oversized ? cgf.boundsMm.diagonal() : brepBox.diagonal();
        usable = triBounds.valid() && triBounds.diagonal() >= 0.80 * targetDiagonal;
        outcome = oversized ? cgfOversized : cgfCompleted;
    }
    if (!usable) {
        // Preserve any usable original faces if the edge graph cannot be closed.
        const auto warning = part.items.empty()
            ? "已跳过 " + model.logicalName + "，未能由 Creo 内嵌三维边网重建曲面。"
            : model.logicalName + cgfRetained;
        if (std::find(part.warnings.begin(), part.warnings.end(), warning) == part.warnings.end())
            part.warnings.push_back(warning);
        return CgfUpgrade::Failed;
    }
    // A cached prototype stays compact. exportStep expands it on demand.
    if (forStep && cacheBase_.isEmpty()) {
        for (auto& item : *rebuilt.value) {
            if (!makeStepGeometry(item.body, flag_)) {
                checkCancel();
                throw std::runtime_error(model.logicalName + " 无法为重建曲面构建 STEP 面。");
            }
        }
    }
    std::erase_if(part.warnings, [](const auto& warning) {
        return warning.starts_with("已跳过 ") || warning.ends_with(cgfRetained);
    });
    part.warnings.push_back(model.logicalName + outcome);
    part.items = std::move(*rebuilt.value);
    return CgfUpgrade::Rebuilt;
}

void Decoder::decodePart(LocalPart& target, bool forStep) {
    target.cgfRevision = currentCgfRevision;
    const auto& part = *target.model;
    auto& warnings = target.warnings;
    const auto step = convert(part);
    std::string detail = step.message;
    if (step.ok()) {
        const auto cleanup = qScopeGuard([&] { QFile::remove(*step.value); });
        if (hasStepFaces(*step.value, flag_)) {
            StepImportReport report;
            // CadExchange serializes STEP and STL at the exchangeMutex boundary.
            auto decoded = CadExchange::importStep(step.value->toStdString(), &report);
            checkCancel();
            if (decoded.ok()) {
                target.items = std::move(*decoded.value);
                if (!target.items.empty()) {
                    for (const auto& warning : report.warnings)
                        warnings.push_back(part.logicalName + " · " + warning);
                }
            }
            detail = decoded.message;
        }
    }
    checkCancel();
    if (upgradeCgf(target, forStep) != CgfUpgrade::NotNeeded || !target.items.empty()) return;
    if (part.kind == CreoFileKind::CreoViewPvz) {
        warnings.push_back(part.logicalName + " 未解出实体或曲面。" + detail);
        return;
    }
    if (part.fileSizeBytes > 512 * 1024 && qEnvironmentVariableIsEmpty("RGCAD_TEST_CADMPEG_ROOT")
        && !hasCreoDisplayData(part.absolutePath)) {
        warnings.push_back("已跳过 " + part.logicalName + "，未找到可用的曲面或显示网格。");
        return;
    }

    auto doc = dump(part);
    if (doc.ok()) {
        const QString stl = scratchFile(".stl");
        const auto cleanup = qScopeGuard([&] { QFile::remove(stl); });
        auto mesh = decodeTessellations(*doc.value, unitScaleToMm(*doc.value), stl.toStdString(),
                                        flag_, forStep && cacheBase_.isEmpty());
        checkCancel();
        if (mesh.ok() && !mesh.value->empty()) {
            for (auto& item : *mesh.value) item.name = part.displayStem;
            warnings.push_back(part.logicalName + " 使用显示网格重建，几何为近似值。");
            target.items = std::move(*mesh.value);
            return;
        }
        detail = mesh.message;
    } else if (detail.empty()) {
        detail = doc.message;
    }
    warnings.push_back("已跳过 " + part.logicalName + "，未解出实体或曲面。" + detail);
}

const Model* Decoder::resolve(const Json& def, const Json& occ, const Index& definitions) {
    const bool assembly = field(def, "kind") == "assembly";
    auto fromDefinition = [&](const Json& candidate) -> const Model* {
        const auto& storage = field(candidate, "storage");
        for (const auto* name : {&field(candidate, "source_name"), &field(storage, "object"),
                                 &field(field(storage, "document"), "object"), &field(candidate, "part_number")})
            if (const auto* model = index_.lookup(text(*name), assembly)) return model;
        return nullptr;
    };
    if (const auto* model = fromDefinition(def)) return model;
    if (const auto* model = index_.lookup(text(field(occ, "name")), assembly)) return model;

    // Family table instances may be stored only in their generic model.
    const auto& generic = field(def, "generated_from");
    if (generic.is_null()) return nullptr;
    const auto id = generic.is_string() ? text(generic) : text(field(generic, "definition"));
    const auto it = definitions.find(id);
    const auto* model = fromDefinition(it == definitions.end() ? generic : *it->second);
    if (!model) model = index_.lookup(id, assembly);
    if (model) project_.warnings.push_back("族表实例 " + text(field(occ, "name")) + " 使用通用模型 " + model->logicalName);
    return model;
}

AssemblyData Decoder::readAssembly(const Model& model) {
    stage("本机离线解析装配 · " + model.displayStem);
    AssemblyData data;
    const auto native = readCreoAssembly(model.absolutePath);
    if (!native.readOk) throw std::runtime_error("无法读取 Creo 装配：" + model.absolutePath);
    if (native.hasNeuAsmSld) {
        if (!native.hasNeuAsmMembers)
            project_.warnings.push_back(model.logicalName + " 的原生组件表无效。");
        for (const auto& row : native.members) {
            checkCancel();
            if (row.hidden) {
                ++skippedHidden_;
                continue;
            }
            const auto* child = index_.resolve(row);
            if (!child) {
                project_.warnings.push_back(model.logicalName + " 缺少组件 " + row.name);
                continue;
            }
            const auto& m = row.transform;
            RigidTransform pose{{m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]}, {m[3], m[7], m[11]}};
            data.push_back({child, row.name.empty() ? child->displayStem : row.name, pose});
        }
        return data; // Includes explicit null, empty and malformed native tables.
    }
    const auto dumpResult = dump(model);
    if (!dumpResult.ok()) {
        project_.warnings.push_back(model.logicalName + " · " + dumpResult.message);
        return data;
    }
    const auto& doc = *dumpResult.value;
    const auto& body = field(doc, "model");
    const auto definitions = indexById(field(body, "product_definitions"));
    const auto occurrences = indexById(field(body, "occurrences"));
    const auto& ids = field(rootDefinition(doc), "occurrences");
    const double scale = unitScaleToMm(doc);
    if (!ids.is_array() || ids.empty() || occurrences.empty()) {
        project_.warnings.push_back(model.logicalName + " 没有可读的实例表。");
        return data;
    }

    for (const auto& id : ids) {
        checkCancel();
        const auto found = occurrences.find(text(id));
        if (found == occurrences.end()) {
            project_.warnings.push_back(model.logicalName + " 缺少实例记录 " + text(id));
            continue;
        }
        const auto& occ = *found->second;
        if (field(occ, "suppressed") == true) continue;
        const auto proto = definitions.find(text(field(occ, "prototype")));
        static const Json missing;
        const auto& def = proto == definitions.end() ? missing : *proto->second;
        auto name = text(field(occ, "name"));
        const auto* child = resolve(def, occ, definitions);
        if (!child) {
            auto source = text(field(def, "source_name"));
            if (source.empty()) source = name.empty() ? text(id) : name;
            project_.warnings.push_back(model.logicalName + " 缺少组件 " + source);
            continue;
        }
        if (name.empty()) name = child->displayStem;
        const auto pose = readMatrix(field(occ, "transform"), scale);
        if (pose) data.push_back({child, std::move(name), *pose});
        else project_.warnings.push_back("已跳过变换无效的组件 " + name);
    }
    return data;
}

void Decoder::walk(const Model& model, int parent, bool mirrored, std::set<std::string>& stack) {
    checkCancel();
    if (!stack.insert(model.logicalName).second) {
        project_.warnings.push_back("已跳过循环装配引用 " + model.logicalName);
        return;
    }
    const auto pop = qScopeGuard([&] { stack.erase(model.logicalName); });
    auto [it, first] = assemblies_.try_emplace(model.logicalName);
    if (first) it->second = readAssembly(model);
    for (const auto& member : it->second) {
        checkCancel();
        const auto& child = *member.model;
        if (child.isSkeletonModel) {
            ++skippedSkeletons_;
            continue;
        }
        if (skipPassives_ && isCreoEcadPassiveStem(child.displayStem)) {
            ++skippedPassives_;
            continue;
        }
        const auto pose = decodePlacement(member.transform, mirrored);
        if (!pose) {
            project_.warnings.push_back("已跳过变换无效的组件 " + member.name);
            continue;
        }
        if (child.kind == CreoFileKind::Part) {
            project_.parts.try_emplace(child.logicalName, LocalPart{&child});
            auto id = child.logicalName;
            if (pose->mirroredX) id += mirrorSuffix;
            project_.occurrences.push_back({member.name, parent, false, std::move(id), pose->rigid});
        } else if (stack.size() >= 64) {
            // AssemblyDocument supports paths of up to 64 components.
            project_.warnings.push_back("装配层级过深，已跳过 " + member.name);
        } else {
            const auto index = static_cast<int>(project_.occurrences.size());
            project_.occurrences.push_back({member.name, parent, true, {}, pose->rigid});
            walk(child, index, pose->mirroredX, stack);
        }
    }
}

void Decoder::refreshCachedPart(LocalPart& part, bool forStep) {
    // Rebuild previously generated meshes too, or old construction wires
    // and hidden quilts survive the migration.
    const bool mesh = part.items.size() == 1 && part.items.front().body.isTriangulationOnlyMesh();
    const auto hasWarning = [&](const char* suffix) {
        const auto message = part.model->logicalName + suffix;
        return std::find(part.warnings.begin(), part.warnings.end(), message) != part.warnings.end();
    };
    const bool replacedBrep = mesh && (hasWarning(cgfCompleted) || hasWarning(cgfOversized));
    if (replacedBrep && !executable_.isEmpty() && scratch_.isValid()) {
        // The old mesh replaced its source B-Rep. Recover that B-Rep once
        // so the triangle coverage check has the original for comparison.
        LocalPart fresh{part.model, part.cacheBase};
        decodePart(fresh, forStep);
        if (!fresh.items.empty()) part = std::move(fresh);
    } else if (replacedBrep || (mesh && hasWarning(cgfReconstructed))) {
        LocalPart fresh{part.model, part.cacheBase};
        if (upgradeCgf(fresh, forStep) == CgfUpgrade::Rebuilt) part.items = std::move(fresh.items);
    } else {
        upgradeCgf(part, forStep);
    }
    part.cgfRevision = currentCgfRevision;
}

bool Decoder::decodeParts(bool fromManifest, bool forStep) {
    std::vector<LocalPart*> jobs;
    for (auto& [name, part] : project_.parts) jobs.push_back(&part);
    std::stable_sort(jobs.begin(), jobs.end(), [](const LocalPart* a, const LocalPart* b) {
        return a->model->fileSizeBytes > b->model->fileSizeBytes;
    });
    const bool assembly = root_.kind == CreoFileKind::Assembly;
    QString partDirectory;
    if (!cacheBase_.isEmpty() && assembly && !fromManifest) {
        const auto dir = QFileInfo(cacheBase_).absoluteDir();
        const auto path = dir.filePath("parts");
        if (!QFileInfo(path).isSymLink() && dir.mkpath("parts")) partDirectory = path;
    }

    std::mutex progressLock;
    std::size_t done = 0;
    const auto complete = runParallel(jobs.size(), [&](std::size_t i) {
        checkCancel();
        auto& part = *jobs[i];
        const auto& model = *part.model;
        if (!fromManifest) {
            if (!assembly) part.cacheBase = cacheBase_;
            else if (!partDirectory.isEmpty())
                part.cacheBase = partCacheBase(partDirectory, executable_.toStdString(), model, flag_);
            checkCancel();
        }
        bool changed = false;
        std::vector<std::string> previousWarnings;
        if ((fromManifest || assembly) && readPartCache(part)) {
            // A current entry is already sanitized, including unsuccessful
            // repairs and empty parts. No source CGF streams are needed.
            if (part.cgfRevision < currentCgfRevision) {
                if (fromManifest) previousWarnings = part.warnings;
                refreshCachedPart(part, forStep);
                changed = true;
            }
        } else {
            if (fromManifest) return false;
            decodePart(part, forStep);
            changed = true;
        }
        checkCancel();
        // BinTools preserves the triangles attached by document regeneration.
        // For large B-Reps, save them with the exact shape so subsequent opens
        // needn't triangulate thousands of holes again. Keep small parts compact.
        const bool save = changed && !cacheBase_.isEmpty();
        const bool defer = save && assembly && !forStep &&
            std::any_of(part.items.begin(), part.items.end(), [](const auto& item) {
                return item.body.faceCount() > 250 && !item.body.isTriangulationOnlyMesh();
            });
        if (save && !defer && !writePartCache(part)) part.cacheBase.clear();
        std::lock_guard lock(progressLock);
        if (defer) pendingMeshCaches_.push_back(&part);
        if (fromManifest && changed && previousWarnings != part.warnings) {
            for (const auto& warning : previousWarnings) std::erase(project_.warnings, warning);
            manifestChanged_ = true;
        }
        ++done;
        stage("并行解码 Creo 零件 (" + std::to_string(done) + "/" + std::to_string(jobs.size()) + "): "
              + model.displayStem);
        return true;
    });
    checkCancel();
    if (!fromManifest) {
        for (const auto& [name, part] : project_.parts)
            project_.warnings.insert(project_.warnings.end(), part.warnings.begin(), part.warnings.end());
    } else if (complete) {
        // Another assembly may already have upgraded our shared prototypes.
        // Keep assembly diagnostics, but use the current part repair outcomes.
        std::set<std::string_view> missing;
        for (const auto& [name, part] : project_.parts)
            missing.insert(part.warnings.begin(), part.warnings.end());
        const auto removed = std::erase_if(project_.warnings, [&](const std::string& warning) {
            if (missing.erase(warning)) return false;
            return warning.ends_with(cgfRetained) || warning.ends_with(cgfCompleted) ||
                   warning.ends_with(cgfOversized) || warning.ends_with(cgfReconstructed);
        });
        if (removed || !missing.empty()) manifestChanged_ = true;
        for (const auto warning : missing) project_.warnings.emplace_back(warning);
    }
    return complete;
}

// Propagate surviving leaves to their ancestors and remap the compacted
// parent indices in a second, forward pass. Empty parts remain cacheable.
void Decoder::pruneEmptyOccurrences() {
    auto& rows = project_.occurrences;
    std::vector<int> indices(rows.size(), -1);
    for (std::size_t i = rows.size(); i-- > 0;) {
        const auto& row = rows[i];
        if (!row.isSubAssembly && !project_.parts.at(sourceName(row.prototypeId)).items.empty()) indices[i] = 0;
        if (indices[i] >= 0 && row.parentOccurrenceIndex >= 0) indices[row.parentOccurrenceIndex] = 0;
    }
    std::size_t kept = 0;
    for (std::size_t i = 0; i < rows.size(); ++i) {
        if (indices[i] < 0) continue;
        indices[i] = static_cast<int>(kept);
        auto& parent = rows[i].parentOccurrenceIndex;
        if (parent >= 0) parent = indices[parent];
        if (kept != i) rows[kept] = std::move(rows[i]);
        ++kept;
    }
    rows.resize(kept);
}

Items Decoder::placedBodies(const std::string& id) {
    auto items = project_.parts.at(sourceName(id)).items;
    for (auto& item : items) {
        checkCancel();
        auto xf = item.placement;
        if (id.ends_with(mirrorSuffix)) {
            for (int i = 0; i < 3; ++i) xf.rot[i] = -xf.rot[i];
            xf.trans.x = -xf.trans.x;
        }
        auto body = item.body.tryTransformed(xf);
        if (!body.ok()) throw std::runtime_error(id + " 无法放置几何体 · " + body.message);
        item.body = std::move(*body.value);
        item.placement = {};
    }
    return items;
}

StepHierarchyImportResult Decoder::buildHierarchy() {
    StepHierarchyImportResult result;
    if (root_.kind != CreoFileKind::Assembly) {
        result.flatItems = std::move(project_.parts.at(root_.logicalName).items);
        return result;
    }
    result.isAssemblyStructure = true;
    result.assembly = std::make_shared<AssemblyDocument>(root_.displayStem);
    std::map<std::string, std::shared_ptr<PartDocument>> prototypes;
    std::vector<SafeTag> tags;
    tags.reserve(project_.occurrences.size());
    result.assembly->componentsMut().reserve(project_.occurrences.size());
    for (const auto& occ : project_.occurrences) {
        checkCancel();
        const auto parent = occ.parentOccurrenceIndex < 0 ? kNullTag : tags.at(occ.parentOccurrenceIndex);
        SafeTag tag = kNullTag;
        if (occ.isSubAssembly) {
            tag = result.assembly->createSubAssemblyNode(occ.instanceName, parent);
            if (tag) result.assembly->componentsMut().back().transform = occ.localTransform;
        } else {
            auto& part = prototypes[occ.prototypeId];
            if (!part) {
                const auto& model = *project_.parts.at(sourceName(occ.prototypeId)).model;
                part = std::make_shared<PartDocument>(model.displayStem);
                for (auto& item : placedBodies(occ.prototypeId)) {
                    FeatureRecord feature;
                    feature.kind = FeatureKind::ImportedBody;
                    feature.name = item.name.empty() ? model.displayStem : item.name;
                    feature.importedSourceBody = std::move(item.body);
                    const auto body = part->addFeature(std::move(feature), false);
                    if (!body) throw std::runtime_error("无法创建导入实体 " + model.logicalName);
                    auto props = part->layers().objectProps(body);
                    props.hasCustomColor = item.hasColor;
                    props.color = item.color;
                    props.faceColors = std::move(item.faceColors);
                    part->layers().setObjectProps(body, props);
                }
                result.uniqueParts.push_back(part);
            }
            tag = result.assembly->addComponentUnder(parent, part, occ.instanceName, occ.localTransform);
        }
        if (!tag) throw std::runtime_error("无法创建装配实例 " + occ.instanceName);
        tags.push_back(tag);
    }
    // Placement and instance order are fixed. Tessellate each independent
    // prototype once, without serializing the entire assembly on a cache hit.
    runParallel(result.uniqueParts.size(), [&](std::size_t i) {
        checkCancel();
        auto& part = *result.uniqueParts[i];
        std::string error;
        if (part.regenerateAll(&error) != ErrorCode::Ok || part.activeBodies().empty())
            throw std::runtime_error("无法生成零件 " + part.partName() + " · " + error);
        return true;
    });
    return result;
}

ErrorCode Decoder::exportStep(const std::string& path, std::string& error) {
    for (auto& [name, part] : project_.parts) {
        for (auto& item : part.items) {
            checkCancel();
            if (item.body.isTriangulationOnlyMesh() && !makeStepGeometry(item.body, flag_)) {
                error = name + " 无法为显示网格构建 STEP 面。";
                return ErrorCode::InvalidOutput;
            }
        }
    }
    if (root_.kind != CreoFileKind::Assembly)
        return CadExchange::exportStep(path, project_.parts.at(root_.logicalName).items, StepSchemaVersion::AP242, &error);

    std::vector<StepExportPrototype> prototypes;
    std::set<std::string> registered;
    for (const auto& occ : project_.occurrences) {
        if (occ.isSubAssembly || !registered.insert(occ.prototypeId).second) continue;
        auto& proto = prototypes.emplace_back();
        proto.prototypeId = occ.prototypeId;
        proto.partName = project_.parts.at(sourceName(occ.prototypeId)).model->displayStem;
        for (auto& item : placedBodies(occ.prototypeId)) {
            if (item.hasColor && !proto.hasBaseColor) {
                proto.baseColor = item.color;
                proto.hasBaseColor = true;
            }
            auto& colors = proto.bodyFaceColors.emplace_back(item.faceColors.begin(), item.faceColors.end());
            const auto& base = proto.baseColor;
            if (item.hasColor && (base.r != item.color.r || base.g != item.color.g ||
                                  base.b != item.color.b || base.a != item.color.a)) {
                const auto faces = item.body.faceCount();
                for (int face = 1; face <= faces; ++face)
                    if (!item.faceColors.contains(face)) colors.emplace_back(face, item.color);
            }
            proto.bodies.push_back(std::move(item.body));
        }
    }
    return CadExchange::exportStepHierarchy(path, root_.displayStem, prototypes, project_.occurrences,
                                            StepSchemaVersion::AP242, &error);
}

Output Decoder::load(const QString& stepPath) {
    checkCancel();
    const bool assembly = root_.kind == CreoFileKind::Assembly;
    const bool forStep = !stepPath.isEmpty();
    const bool hit = readManifest(cacheBase_, root_, index_, project_) && decodeParts(true, forStep);
    if (!hit) {
        pendingMeshCaches_.clear();
        project_ = {};
        if (executable_.isEmpty()) return Output::failure(ErrorCode::NotInitialized,
            "未找到本机 cadmpeg。请运行 brew install cadmpeg/tap/cadmpeg 或在【Creo 导入设置】指定程序路径。");
        if (!scratch_.isValid()) return Output::failure(ErrorCode::IoError, "无法创建 Creo 离线解码临时目录。");
        if (assembly) {
            std::set<std::string> stack;
            walk(root_, -1, false, stack);
            if (skippedHidden_) project_.warnings.push_back("已按 Creo 图层状态跳过 " + std::to_string(skippedHidden_) + " 个隐藏组件。");
            if (skippedSkeletons_) project_.warnings.push_back("已跳过 " + std::to_string(skippedSkeletons_) + " 个骨架模型实例。");
            if (skippedPassives_) project_.warnings.push_back("已跳过 " + std::to_string(skippedPassives_) + " 个 PCBA 微小贴片元件实例。");
        } else {
            project_.parts.emplace(root_.logicalName, LocalPart{&root_});
        }
        decodeParts(false, forStep);
    }
    pruneEmptyOccurrences();
    if (assembly ? project_.occurrences.empty() : project_.parts.at(root_.logicalName).items.empty())
        return Output::failure(ErrorCode::InvalidOutput,
            "本机直读未能从 " + root_.logicalName + " 解出实体或曲面。请检查组件文件和模型版本。" +
            (project_.warnings.empty() ? std::string{} : project_.warnings.front()));

    CreoDirectImportOutput output;
    output.modelDisplayName = root_.displayStem;
    output.rootRelativePath = root_.relativePath;
    output.fromCache = hit;
    if (forStep) {
        stage("本机离线生成 STEP AP242 · " + root_.displayStem);
        std::string error;
        const auto status = exportStep(stepPath.toStdString(), error);
        checkCancel();
        if (status != ErrorCode::Ok) return Output::failure(status, "本机 STEP 导出失败：" + error);
    } else {
        stage("构建 Creo 模型 · " + root_.displayStem);
        output.hierarchy = buildHierarchy();
        runParallel(pendingMeshCaches_.size(), [&](std::size_t i) {
            checkCancel();
            auto& part = *pendingMeshCaches_[i];
            if (!writePartCache(part)) part.cacheBase.clear();
            return true;
        });
    }
    checkCancel();
    if ((!hit || manifestChanged_) && !cacheBase_.isEmpty() && !writeManifest(cacheBase_, root_, project_))
        project_.warnings.emplace_back("无法缓存直读模型，请检查目录权限。");
    output.warnings = std::move(project_.warnings);
    return Output::success(std::move(output));
}

} // namespace

Result<CreoDirectImportOutput> decodeLocalProject(
    const CreoFolderScanResult& scan, const Model& root, const CreoBridgeConfig& cfg,
    const std::string& executable, const QString& cacheBase, const std::atomic<bool>* cancelFlag,
    const Progress& onStage, const QString& stepPath) {
    try {
        Decoder decoder(scan, root, cfg, executable, cacheBase, cancelFlag, onStage);
        return decoder.load(stepPath);
    } catch (const Standard_Failure& failure) {
        return Output::failure(ErrorCode::InvalidOutput,
            failure.GetMessageString() ? failure.GetMessageString() : "本机几何转换失败。");
    } catch (const std::exception& failure) {
        return Output::failure(ErrorCode::IoError, failure.what());
    }
}

} // namespace creo_detail
} // namespace ugnx
