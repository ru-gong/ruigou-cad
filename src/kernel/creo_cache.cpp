#include "creo_cache.h"

#include <BRep_Builder.hxx>
#include <BinTools.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Iterator.hxx>

#include <QCryptographicHash>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QSaveFile>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <sstream>

namespace ugnx::creo_detail {
namespace {
using Json = nlohmann::json;
constexpr int manifestVersion = 8;

bool save(const QString& path, QByteArrayView data) {
    if (QFileInfo(path).isSymLink()) return false;
    QSaveFile file(path);
    return file.open(QIODevice::WriteOnly) && file.write(data.data(), data.size()) == data.size() && file.commit();
}

bool saveJson(const QString& path, const Json& value) {
    const auto bytes = value.dump();
    return save(path, QByteArrayView(bytes.data(), bytes.size()));
}

Json readJson(const QString& path) {
    QFile file(path);
    if (QFileInfo(file).isSymLink() || !file.open(QIODevice::ReadOnly)) return {};
    const auto data = file.readAll();
    return Json::parse(data.constData(), data.constData() + data.size());
}

Json rgba(const ColorRgba& c) {
    return {c.r, c.g, c.b, c.a};
}

ColorRgba color(const Json& v) {
    return {v.at(0).get<float>(), v.at(1).get<float>(), v.at(2).get<float>(), v.at(3).get<float>()};
}

Json placement(const RigidTransform& t) {
    return {{"rot", t.rot}, {"trans", {t.trans.x, t.trans.y, t.trans.z}}};
}

RigidTransform transform(const Json& j) {
    const auto t = j.at("trans").get<std::array<double, 3>>();
    return {j.at("rot").get<std::array<double, 9>>(), {t[0], t[1], t[2]}};
}

std::string digest(const std::string& data) {
    return QCryptographicHash::hash(QByteArrayView(data.data(), data.size()), QCryptographicHash::Sha256)
        .toHex().toStdString();
}

} // namespace

bool isCacheKey(QStringView key) {
    return key.size() == 64 && std::all_of(key.begin(), key.end(), [](QChar c) {
        return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
    });
}

QString partCacheBase(const QString& directory, const std::string& executable,
                      const CreoModelEntry& part, const std::atomic<bool>* cancelFlag) {
    QFile file(QString::fromStdString(part.absolutePath));
    if (!file.open(QIODevice::ReadOnly)) return {};
    QCryptographicHash hash(QCryptographicHash::Sha256);
    QByteArray buffer(256 * 1024, Qt::Uninitialized);
    while (!file.atEnd()) {
        if (cancelFlag && cancelFlag->load(std::memory_order_relaxed)) return {};
        const auto bytes = file.read(buffer.data(), buffer.size());
        if (bytes <= 0) return {};
        hash.addData(QByteArrayView(buffer.constData(), bytes));
    }
    if (file.error() != QFileDevice::NoError || static_cast<std::uint64_t>(file.pos()) != part.fileSizeBytes)
        return {};
    const Json fields = {"ruigou-creo-part-v3", executable, part.logicalName, part.latestVersion,
                         part.fileSizeBytes, hash.result().toHex().toStdString()};
    return QDir(directory).filePath(QString::fromStdString(digest(fields.dump())));
}

bool writePartCache(const LocalPart& part) {
    if (part.cacheBase.isEmpty()) return false;
    try {
        TopoDS_Compound bodies;
        BRep_Builder builder;
        builder.MakeCompound(bodies);
        Json items = Json::array();
        for (const auto& item : part.items) {
            builder.Add(bodies, item.body.shape());
            Json faces = Json::array();
            for (const auto& [id, c] : item.faceColors) faces.push_back({id, rgba(c)});
            items.push_back({{"name", item.name}, {"hasColor", item.hasColor}, {"color", rgba(item.color)},
                             {"placement", placement(item.placement)}, {"faceColors", std::move(faces)}});
        }
        std::ostringstream stream(std::ios::binary);
        BinTools::Write(bodies, stream);
        if (!stream) return false;
        const auto bytes = std::move(stream).str();
        if (!save(part.cacheBase + ".brep", QByteArrayView(bytes.data(), bytes.size()))) return false;
        // Publish metadata last. A partial or mismatched pair is a cache miss.
        return saveJson(part.cacheBase + ".meta.json", {{"items", std::move(items)}, {"warnings", part.warnings},
                        {"cgfRev", part.cgfRevision}, {"bytes", bytes.size()}, {"sha256", digest(bytes)}});
    } catch (const Standard_Failure&) {
        return false;
    } catch (const std::exception&) {
        return false;
    }
}

bool readPartCache(LocalPart& part) {
    if (part.cacheBase.isEmpty()) return false;
    try {
        const auto meta = readJson(part.cacheBase + ".meta.json");
        QFile file(part.cacheBase + ".brep");
        if (!meta.is_object() || QFileInfo(file).isSymLink() || !file.open(QIODevice::ReadOnly)
            || file.size() <= 0 || meta.at("bytes") != file.size()) return false;
        std::string bytes(static_cast<std::size_t>(file.size()), '\0');
        if (file.read(bytes.data(), file.size()) != file.size() || meta.at("sha256") != digest(bytes)) return false;
        std::istringstream stream(std::move(bytes), std::ios::binary);
        TopoDS_Shape bodies;
        BinTools::Read(bodies, stream);
        if (!stream || bodies.IsNull() || bodies.ShapeType() != TopAbs_COMPOUND) return false;
        const auto& rows = meta.at("items");
        if (!rows.is_array() || rows.size() != static_cast<std::size_t>(bodies.NbChildren())) return false;
        std::vector<ImportedStepItem> items;
        for (TopoDS_Iterator it(bodies); it.More(); it.Next()) {
            const auto& row = rows.at(items.size());
            ImportedStepItem item;
            item.body = BrepBody(it.Value());
            item.name = row.at("name").get<std::string>();
            item.hasColor = row.at("hasColor").get<bool>();
            item.color = color(row.at("color"));
            item.placement = transform(row.at("placement"));
            for (const auto& face : row.at("faceColors"))
                item.faceColors.emplace(face.at(0).get<int>(), color(face.at(1)));
            items.push_back(std::move(item));
        }
        part.cgfRevision = meta.value("cgfRev", 0);
        part.warnings = meta.at("warnings").get<std::vector<std::string>>();
        part.items = std::move(items);
        return true;
    } catch (const Standard_Failure&) {
        return false;
    } catch (const std::exception&) {
        return false;
    }
}

bool writeManifest(const QString& base, const CreoModelEntry& root, const LocalProject& project) {
    if (base.isEmpty()) return false;
    Json parts = Json::object(), occurrences = Json::array();
    const auto dir = QFileInfo(base).absoluteDir();
    for (const auto& [name, part] : project.parts) {
        if (part.cacheBase.isEmpty()) return false;
        auto path = dir.relativeFilePath(part.cacheBase).toStdString();
        parts[name] = {{"brep", path + ".brep"}, {"metadata", path + ".meta.json"}};
    }
    for (const auto& occ : project.occurrences) {
        occurrences.push_back({{"name", occ.instanceName}, {"parent", occ.parentOccurrenceIndex},
                               {"prototype", occ.prototypeId}, {"transform", placement(occ.localTransform)}});
    }
    return saveJson(base + ".warnings.json", project.warnings)
        && saveJson(base + ".manifest.json", {{"version", manifestVersion}, {"root", root.logicalName},
                    {"parts", std::move(parts)}, {"occurrences", std::move(occurrences)}});
}

bool readManifest(const QString& base, const CreoModelEntry& root, const CreoModelIndex& index,
                  LocalProject& project) {
    if (base.isEmpty()) return false;
    try {
        const auto doc = readJson(base + ".manifest.json");
        if (!doc.is_object() || doc.at("version") != manifestVersion || doc.at("root") != root.logicalName
            || !doc.at("parts").is_object() || doc.at("parts").empty() || !doc.at("occurrences").is_array())
            return false;
        const auto dir = QFileInfo(base).absoluteDir();
        const bool assembly = root.kind == CreoFileKind::Assembly;
        if (assembly && QFileInfo(dir.filePath("parts")).isSymLink()) return false;
        LocalProject data;
        for (const auto& [name, ref] : doc.at("parts").items()) {
            const auto* model = assembly ? index.find(name) : &root;
            if (!model || name != model->logicalName || (assembly && model->kind != CreoFileKind::Part)) return false;
            const auto path = QString::fromStdString(ref.at("brep").get<std::string>());
            if (!path.endsWith(".brep")) return false;
            const auto stem = path.chopped(5);
            if (assembly ? (!stem.startsWith("parts/") || !isCacheKey(QStringView(stem).sliced(6)))
                         : stem != QFileInfo(base).fileName()) return false;
            if (ref.at("metadata") != (stem + ".meta.json").toStdString()) return false;
            data.parts.emplace(name, LocalPart{model, dir.absoluteFilePath(stem)});
        }
        if (assembly == doc.at("occurrences").empty()) return false;
        for (const auto& row : doc.at("occurrences")) {
            const auto parent = row.at("parent").get<int>();
            if (parent < -1 || parent >= static_cast<int>(data.occurrences.size())
                || (parent >= 0 && !data.occurrences[parent].isSubAssembly)) return false;
            const auto id = row.at("prototype").get<std::string>();
            if (!id.empty() && !data.parts.contains(sourceName(id))) return false;
            data.occurrences.push_back({row.at("name").get<std::string>(), parent, id.empty(), id,
                                        transform(row.at("transform"))});
        }
        data.warnings = readJson(base + ".warnings.json").get<std::vector<std::string>>();
        project = std::move(data);
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

} // namespace ugnx::creo_detail
