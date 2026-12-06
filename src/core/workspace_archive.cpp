#include "ugnx/core/brand_identity.h"
#include "ugnx/core/workspace_archive.h"

#include <nlohmann/json.hpp>
#include <QDateTime>
#include <QFile>
#include <QLockFile>
#include <QSaveFile>
#include <QStandardPaths>

#include <algorithm>
#include <filesystem>
#include <stdexcept>

namespace ugnx {

NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(WorkspaceDocumentTab, tabId, title, kind, partIndex, assemblyIndex, sheetIndex)
NLOHMANN_DEFINE_TYPE_NON_INTRUSIVE(RecentFileEntry, filePath, displayName, kindLabel, lastOpenedUtc)

namespace {
using Json = nlohmann::json;
namespace fs = std::filesystem;

fs::path fsPath(const std::string& utf8) {
    const auto* start = reinterpret_cast<const char8_t*>(utf8.data());
    return fs::path(start, start + utf8.size());
}

std::string utf8Path(const fs::path& path) {
    const auto bytes = path.generic_u8string();
    return {reinterpret_cast<const char*>(bytes.data()), bytes.size()};
}

std::string localFilePath(const char* name) {
    const QString base = QStandardPaths::writableLocation(QStandardPaths::GenericDataLocation);
    return utf8Path(fsPath(base.toStdString()) / "UGNXStudio" / name);
}

std::string readFile(const fs::path& path) {
    QFile file(path);
    if (!file.open(QIODevice::ReadOnly)) throw std::runtime_error(file.errorString().toStdString());
    const QByteArray bytes = file.readAll();
    if (file.error() != QFileDevice::NoError) throw std::runtime_error(file.errorString().toStdString());
    return bytes.toStdString();
}

void createParentDirectory(const fs::path& path) {
    if (path.has_parent_path()) fs::create_directories(path.parent_path());
}

void writeFileAtomically(const fs::path& path, const std::string& data) {
    createParentDirectory(path);
    QSaveFile file(QFile(path).fileName());
    if (!file.open(QIODevice::WriteOnly)) throw std::runtime_error(file.errorString().toStdString());
    const auto size = static_cast<qint64>(data.size());
    if (file.write(data.data(), size) != size || !file.commit()) {
        throw std::runtime_error(file.errorString().toStdString());
    }
}

const Json::array_t& arrayField(const Json& root, const char* field) {
    static const Json::array_t empty;
    auto it = root.find(field);
    return it == root.end() ? empty : it->get_ref<const Json::array_t&>();
}

template<class Document>
void loadDocument(const Json& entry, Document& document) {
    std::string reason;
    const auto text = entry.is_string() ? entry.get<std::string>() : entry.dump();
    if (!document.deserializeFromJsonString(text, &reason)) throw std::runtime_error(reason);
}

Json serializeAssembly(const AssemblyDocument& assembly, const WorkspaceBundle& bundle) {
    auto root = Json::parse(assembly.serializeToJsonString());
    for (std::size_t i = 0; i < assembly.components().size(); ++i) {
        auto& record = root.at("components").at(i);
        const auto& part = assembly.components()[i].part;
        if (!part) continue;
        record["part"] = Json::parse(record.at("partJson").get_ref<const std::string&>());
        record.erase("partJson");
        const auto it = std::find(bundle.parts.begin(), bundle.parts.end(), part);
        if (it != bundle.parts.end()) record["workspacePartIndex"] = it - bundle.parts.begin();
    }
    return root;
}

void loadAssembly(const Json& root, WorkspaceBundle& bundle) {
    auto assembly = std::make_shared<AssemblyDocument>();
    loadDocument(root, *assembly);
    auto& components = assembly->componentsMut();
    for (std::size_t i = 0; i < components.size(); ++i) {
        auto& component = components[i];
        const auto& record = root.at("components").at(i);
        if (!record.contains("part") && !record.contains("partJson")) {
            component.part.reset();
            continue;
        }
        if (!component.part) continue;
        const auto matches = [&](const std::shared_ptr<PartDocument>& candidate) {
            return candidate && candidate->partName() == component.part->partName() &&
                   candidate->features().size() == component.part->features().size();
        };
        const int index = record.value("workspacePartIndex", -1);
        if (index >= 0 && static_cast<std::size_t>(index) < bundle.parts.size() && matches(bundle.parts[index])) {
            component.part = bundle.parts[index];
        } else {
            auto it = std::find_if(bundle.parts.begin(), bundle.parts.end(), matches);
            if (it != bundle.parts.end()) component.part = *it;
        }
    }
    bundle.assemblies.push_back(std::move(assembly));
}

void createDefaultTabs(WorkspaceBundle& bundle) {
    for (std::size_t i = 0; i < bundle.parts.size(); ++i) {
        if (bundle.parts[i]) bundle.tabs.push_back({"part_" + std::to_string(i), bundle.parts[i]->partName(),
            WorkspaceTabKind::Part, static_cast<int>(i), -1, -1});
    }
    for (std::size_t i = 0; i < bundle.assemblies.size(); ++i) {
        const auto& assembly = bundle.assemblies[i];
        if (assembly && !assembly->components().empty()) {
            bundle.tabs.push_back({"assembly_" + std::to_string(i), assembly->name(),
                WorkspaceTabKind::Assembly, -1, static_cast<int>(i), -1});
        }
    }
    for (std::size_t i = 0; i < bundle.sheets.size(); ++i) {
        bundle.tabs.push_back({"sheet_" + std::to_string(i), bundle.sheets[i].sheetName,
            WorkspaceTabKind::Drawing, -1, -1, static_cast<int>(i)});
    }
}

std::string normalizedRecentPath(const std::string& path) {
    return utf8Path(fs::absolute(fsPath(path)).lexically_normal());
}

bool sameRecentPath(const std::string& a, const std::string& b) {
#ifdef _WIN32
    return QString::compare(QString::fromStdString(a), QString::fromStdString(b), Qt::CaseInsensitive) == 0;
#else
    return a == b;
#endif
}
} // namespace

std::string WorkspaceArchive::serializeBundleToJson(const WorkspaceBundle& bundle, bool legacy) {
    Json root = {{"format", brand::writeTag(brand::Fmt::Workspace, legacy)},
        {"generator", std::string(brand::kProductZh) + " " + brand::version()},
        {"author", brand::kAuthorZh}, {"copyright", brand::kCopyrightLine}, {"buildId", brand::buildId()}, {"parts", Json::array()},
                 {"assemblies", Json::array()}, {"sheets", Json::array()}, {"tabs", bundle.tabs},
                 {"activeTabIndex", bundle.activeTabIndex}, {"activeWorkbenchInt", bundle.activeWorkbenchInt}};
    for (const auto& part : bundle.parts) {
        root["parts"].push_back(part ? Json::parse(part->serializeToJsonString(true, legacy)) : Json(nullptr));
    }
    for (const auto& assembly : bundle.assemblies) {
        root["assemblies"].push_back(assembly ? serializeAssembly(*assembly, bundle) : Json(nullptr));
    }
    for (const auto& sheet : bundle.sheets) {
        root["sheets"].push_back(Json::parse(sheet.serializeToJsonString(legacy)));
    }
    return root.dump(2);
}

bool WorkspaceArchive::deserializeBundleFromJson(const std::string& jsonText, WorkspaceBundle& outBundle,
                                                std::string* errorOut) {
    try {
        const auto root = Json::parse(jsonText);
        WorkspaceBundle bundle;
        const auto& format = root.at("format").get_ref<const std::string&>();
        if (brand::acceptsTag(brand::Fmt::Part, format)) {
            auto part = std::make_shared<PartDocument>();
            loadDocument(root, *part);
            bundle.parts.push_back(std::move(part));
            bundle.assemblies.push_back(std::make_shared<AssemblyDocument>());
        } else if (brand::acceptsTag(brand::Fmt::Workspace, format)) {
            for (const auto& entry : arrayField(root, "parts")) {
                std::shared_ptr<PartDocument> part;
                if (!entry.is_null()) {
                    part = std::make_shared<PartDocument>();
                    loadDocument(entry, *part);
                }
                bundle.parts.push_back(std::move(part));
            }
            for (const auto& entry : arrayField(root, "assemblies")) {
                if (entry.is_null()) bundle.assemblies.push_back(nullptr);
                else if (entry.is_string()) loadAssembly(Json::parse(entry.get_ref<const std::string&>()), bundle);
                else loadAssembly(entry, bundle);
            }
            for (const auto& entry : arrayField(root, "sheets")) {
                loadDocument(entry, bundle.sheets.emplace_back());
            }
            bundle.tabs = root.value("tabs", std::vector<WorkspaceDocumentTab>{});
            bundle.activeTabIndex = root.value("activeTabIndex", bundle.activeTabIndex);
            bundle.activeWorkbenchInt = root.value("activeWorkbenchInt", bundle.activeWorkbenchInt);
        } else {
            throw std::runtime_error("Unsupported workspace archive format");
        }
        if (bundle.tabs.empty()) createDefaultTabs(bundle);
        outBundle = std::move(bundle);
        if (errorOut) errorOut->clear();
        return true;
    } catch (const std::exception& ex) {
        if (errorOut) *errorOut = ex.what();
        return false;
    }
}

bool WorkspaceArchive::saveBundleToFile(const std::string& filePath, const WorkspaceBundle& bundle,
                                        std::string* errorOut) {
    try {
        writeFileAtomically(fsPath(filePath), serializeBundleToJson(bundle, brand::isLegacyProjectPath(filePath)));
        if (errorOut) errorOut->clear();
        return true;
    } catch (const std::exception& ex) {
        if (errorOut) *errorOut = ex.what();
        return false;
    }
}

bool WorkspaceArchive::loadBundleFromFile(const std::string& filePath, WorkspaceBundle& outBundle,
                                          std::string* errorOut) {
    try {
        return deserializeBundleFromJson(readFile(fsPath(filePath)), outBundle, errorOut);
    } catch (const std::exception& ex) {
        if (errorOut) *errorOut = ex.what();
        return false;
    }
}

std::string WorkspaceArchive::defaultRecentFilesPath() {
    return localFilePath("recent-files.json");
}

std::vector<RecentFileEntry> WorkspaceArchive::loadRecentFiles(const std::string& registryFilePath) {
    try {
        const auto path = fsPath(registryFilePath.empty() ? defaultRecentFilesPath() : registryFilePath);
        return Json::parse(readFile(path)).get<std::vector<RecentFileEntry>>();
    } catch (const std::exception&) {
        return {};
    }
}

void WorkspaceArchive::recordRecentFile(const std::string& filePath, const std::string& kindLabel,
                                        const std::string& registryFilePath) {
    if (filePath.empty()) return;
    try {
        const auto registry = registryFilePath.empty() ? defaultRecentFilesPath() : registryFilePath;
        const auto path = fsPath(registry);
        createParentDirectory(path);
        QLockFile lock(QFile(path).fileName() + ".lock");
        if (!lock.tryLock(5000)) return;
        const auto normalized = normalizedRecentPath(filePath);
        auto entries = loadRecentFiles(registry);
        std::erase_if(entries, [&](const RecentFileEntry& e) {
            return sameRecentPath(normalizedRecentPath(e.filePath), normalized);
        });
        entries.insert(entries.begin(), {normalized, utf8Path(fsPath(normalized).filename()), kindLabel,
            QDateTime::currentDateTimeUtc().toString("yyyy-MM-dd HH:mm:ss").toStdString()});
        if (entries.size() > 12) entries.resize(12);
        writeFileAtomically(path, Json(entries).dump(2));
    } catch (const std::exception&) {
        // A read-only registry must not interrupt opening a document.
    }
}

void WorkspaceArchive::clearRecentFiles(const std::string& registryFilePath) {
    const auto path = fsPath(registryFilePath.empty() ? defaultRecentFilesPath() : registryFilePath);
    QLockFile lock(QFile(path).fileName() + ".lock");
    if (lock.tryLock(5000)) QFile::remove(path);
}

std::string WorkspaceArchive::defaultRecoverySnapshotPath() {
    return localFilePath("workspace-recovery.ugnx");
}

bool WorkspaceArchive::writeWorkspaceRecoverySnapshot(const WorkspaceBundle& bundle, const std::string& snapshotPath) {
    return saveBundleToFile(snapshotPath.empty() ? defaultRecoverySnapshotPath() : snapshotPath, bundle);
}

bool WorkspaceArchive::hasPendingWorkspaceRecovery(const std::string& snapshotPath) {
    std::error_code ec;
    const auto path = fsPath(snapshotPath.empty() ? defaultRecoverySnapshotPath() : snapshotPath);
    return fs::is_regular_file(path, ec);
}

bool WorkspaceArchive::recoverWorkspaceSnapshot(WorkspaceBundle& outBundle, const std::string& snapshotPath,
                                                std::string* errorOut) {
    return loadBundleFromFile(snapshotPath.empty() ? defaultRecoverySnapshotPath() : snapshotPath, outBundle, errorOut);
}

void WorkspaceArchive::clearWorkspaceRecoverySnapshot(const std::string& snapshotPath) {
    QFile::remove(fsPath(snapshotPath.empty() ? defaultRecoverySnapshotPath() : snapshotPath));
}

} // namespace ugnx
