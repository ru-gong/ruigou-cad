#include "creo_local.h"

#include <BOPTools_AlgoTools.hxx>
#include <BRepBuilderAPI_MakeShapeOnMesh.hxx>
#include <BRepBuilderAPI_MakeSolid.hxx>
#include <BRepLib.hxx>
#include <BRep_Builder.hxx>
#include <BRep_Tool.hxx>
#include <NCollection_List.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shell.hxx>
#include <TopoDS_Solid.hxx>

#include <QDataStream>
#include <QFile>

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>

namespace ugnx::creo_detail {
namespace {
using Json = nlohmann::json;
using Items = std::vector<ImportedStepItem>;
using Import = Result<Items>;
using Triangle = std::array<Vec3, 3>;

bool cancelled(const std::atomic<bool>* flag) {
    return flag && flag->load(std::memory_order_relaxed);
}

const Json& field(const Json& object, const char* name) {
    static const Json missing = nullptr;
    const auto it = object.find(name);
    return it == object.end() ? missing : *it;
}

std::optional<Vec3> triple(const Json& row, const char* x, const char* y, const char* z) {
    const bool array = row.is_array() && row.size() >= 3;
    const auto& a = array ? row[0] : field(row, x);
    const auto& b = array ? row[1] : field(row, y);
    const auto& c = array ? row[2] : field(row, z);
    if (!a.is_number() || !b.is_number() || !c.is_number()) return {};
    return Vec3{a.get<double>(), b.get<double>(), c.get<double>()};
}

std::optional<ColorRgba> modelColor(const Json& model) {
    for (const auto& appearance : field(model, "appearances")) {
        for (const auto* key : {"base_color", "color", "rgb", "diffuse", ""}) {
            const auto& color = *key ? field(appearance, key) : appearance;
            auto rgb = triple(color, "r", "g", "b");
            if (!rgb) rgb = triple(color, "red", "green", "blue");
            if (!rgb || !std::isfinite(rgb->lengthSq()) || std::min({rgb->x, rgb->y, rgb->z}) < 0) continue;
            const double peak = std::max({rgb->x, rgb->y, rgb->z});
            if (peak > 255) continue;
            if (peak > 1) *rgb = *rgb / 255.0;
            return ColorRgba{float(rgb->x), float(rgb->y), float(rgb->z)};
        }
    }
    return {};
}

struct Facets {
    std::vector<Triangle> triangles;
    BoundingBox3D bounds;

    void append(const Vec3& a, const Vec3& b, const Vec3& c) {
        // Triangle strips often connect runs with repeated vertices.
        if ((b - a).cross(c - a).lengthSq() == 0.0) return;
        triangles.push_back({a, b, c});
        bounds.expand(a);
        bounds.expand(b);
        bounds.expand(c);
    }

    bool spansVolume() const {
        const auto size = bounds.size();
        return triangles.size() >= 4 && size.x > 0 && size.y > 0 && size.z > 0;
    }
};

std::optional<Vec3> vertex(const Json& row, double scale) {
    // A shaded vertex wraps its coordinates with a normal.
    const auto& position = field(row, "position");
    const auto point = triple(position.is_null() ? row : position, "x", "y", "z");
    if (!point) return {};
    const auto mm = *point * scale;
    constexpr double limit = std::numeric_limits<float>::max();
    if (!(std::abs(mm.x) <= limit && std::abs(mm.y) <= limit && std::abs(mm.z) <= limit)) return {};
    return mm;
}

void readStrips(const Json& mesh, double scale, Facets& facets, const std::atomic<bool>* flag) {
    for (const auto& strip : field(mesh, "strips")) {
        if (cancelled(flag)) return;
        if (!strip.is_array() || strip.size() < 3) continue;
        auto a = vertex(strip[0], scale);
        auto b = vertex(strip[1], scale);
        for (std::size_t i = 2; i < strip.size(); ++i) {
            if (cancelled(flag)) return;
            const auto c = vertex(strip[i], scale);
            if (a && b && c) {
                if (i % 2 == 0) facets.append(*a, *b, *c);
                else facets.append(*a, *c, *b);
            }
            a = b;
            b = c;
        }
    }
}

void readTriangles(const Json& mesh, double scale, Facets& facets, const std::atomic<bool>* flag) {
    const auto& points = mesh.contains("vertices") ? mesh["vertices"]
                       : mesh.contains("positions") ? mesh["positions"] : field(mesh, "points");
    const auto& rows = mesh.contains("triangles") ? mesh["triangles"] : field(mesh, "indices");
    if (!rows.is_array() || rows.empty()) return;
    auto resolve = [&](const Json& corner) -> std::optional<Vec3> {
        if (!corner.is_number_integer()) return vertex(corner, scale);
        const auto index = corner.get<std::uint64_t>();
        if (!points.is_array() || index >= points.size()) return {};
        return vertex(points[index], scale);
    };
    auto emitTriangle = [&](const Json& x, const Json& y, const Json& z) {
        const auto a = resolve(x), b = resolve(y), c = resolve(z);
        if (a && b && c) facets.append(*a, *b, *c);
    };

    // CADIR list meshes use triples of zero-based indices. Some interchange
    // dumps store a flat sequence or inline the three positions instead.
    const auto& first = rows.front();
    const bool inlinePositions = !points.is_array() && first.is_array() &&
                                 first.size() == 3 && first.front().is_number();
    if (first.is_number_integer() || first.contains("x") || first.contains("position") || inlinePositions) {
        for (std::size_t i = 0; i + 2 < rows.size() && !cancelled(flag); i += 3)
            emitTriangle(rows[i], rows[i + 1], rows[i + 2]);
    } else {
        for (const auto& row : rows) {
            if (cancelled(flag)) return;
            const auto& corners = row.is_array() ? row : field(row, "corners");
            if (corners.is_array() && corners.size() == 3) emitTriangle(corners[0], corners[1], corners[2]);
            else if (row.contains("a") && row.contains("b") && row.contains("c"))
                emitTriangle(row["a"], row["b"], row["c"]);
        }
    }
}

using Groups = std::vector<Facets>;

bool hasVolume(const Groups& groups) {
    return std::any_of(groups.begin(), groups.end(), [](const auto& group) { return group.spansVolume(); });
}

bool writeStl(const Groups& groups, const std::string& path, const std::atomic<bool>* flag) {
    const bool filterArrows = hasVolume(groups);
    std::uint64_t count = 0;
    for (const auto& group : groups) {
        if (!filterArrows || group.triangles.size() > 1) count += group.triangles.size();
    }
    if (!count || count > std::numeric_limits<int>::max()) return false;

    QFile file(QString::fromStdString(path));
    if (!file.open(QIODevice::WriteOnly)) return false;
    QDataStream out(&file);
    out.setByteOrder(QDataStream::LittleEndian);
    out.setFloatingPointPrecision(QDataStream::SinglePrecision);
    const char header[80] = "RuiGou CAD - Creo display tessellation";
    out.writeRawData(header, sizeof(header));
    out << static_cast<quint32>(count);
    auto writeVector = [&](const Vec3& p) { out << float(p.x) << float(p.y) << float(p.z); };
    for (const auto& group : groups) {
        if (filterArrows && group.triangles.size() == 1) continue;
        for (const auto& [a, b, c] : group.triangles) {
            if (cancelled(flag)) return false;
            writeVector((b - a).cross(c - a).normalized());
            writeVector(a);
            writeVector(b);
            writeVector(c);
            out << quint16(0);
        }
    }
    return out.status() == QDataStream::Ok && file.flush();
}

} // namespace

// importStl already sews small meshes. For dense meshes it deliberately keeps
// a polygon-only face. STEP requires surfaces, so build planar faces sharing
// the welded mesh edges, then separate disconnected shells by edge adjacency.
bool makeStepGeometry(BrepBody& body, const std::atomic<bool>* flag) {
    if (!body.isTriangulationOnlyMesh()) return body.faceCount() > 0;
    if (body.faceCount() != 1) return false;
    TopLoc_Location location;
    const auto& mesh = BRep_Tool::Triangulation(body.faceAt(1), location);
    if (mesh.IsNull()) return false;
    BRepBuilderAPI_MakeShapeOnMesh faceter(mesh);
    faceter.Build();
    if (!faceter.IsDone() || cancelled(flag)) return false;
    NCollection_List<TopoDS_Shape> components;
    BOPTools_AlgoTools::MakeConnexityBlocks(faceter.Shape(), TopAbs_EDGE, TopAbs_FACE, components);
    BRep_Builder builder;
    TopoDS_Compound result;
    builder.MakeCompound(result);
    int faces = 0;
    for (const auto& component : components) {
        if (cancelled(flag)) return false;
        TopoDS_Shell shell;
        builder.MakeShell(shell);
        for (TopExp_Explorer it(component, TopAbs_FACE); it.More(); it.Next()) {
            if (cancelled(flag)) return false;
            builder.Add(shell, it.Current());
            ++faces;
        }
        BOPTools_AlgoTools::OrientFacesOnShell(shell);
        shell.Closed(BRep_Tool::IsClosed(shell));
        if (shell.Closed()) {
            auto solid = BRepBuilderAPI_MakeSolid(shell).Solid();
            if (BRepLib::OrientClosedSolid(solid) && BrepBody(solid).isValidSolid()) {
                builder.Add(result, solid);
                continue;
            }
        }
        builder.Add(result, shell);
    }
    if (faces == 0 || faces * 20 < mesh->NbTriangles() * 19) return false;
    result.Location(location);
    body = BrepBody(result);
    return true;
}
Result<std::vector<ImportedStepItem>> decodeTessellations(
    const nlohmann::json& doc, double unitScaleToMm, const std::string& stlPath,
    const std::atomic<bool>* cancelFlag, bool makePlanarStepFaces) {
    const auto& model = field(doc, "model");
    Groups strips, lists;
    for (const auto& tessellation : field(model, "tessellations")) {
        if (cancelled(cancelFlag)) return Import::failure(ErrorCode::IoError, "已取消 Creo 网格解码。");
        const auto& owner = field(field(tessellation, "of"), "kind");
        if (owner == "presentation" || owner == "pmi" || owner == "annotation") continue;
        const auto& mesh = field(tessellation, "mesh");
        const auto& kind = field(mesh, "kind");
        Facets group;
        if (kind == "strips" || kind == "shaded_strips") {
            readStrips(mesh, unitScaleToMm, group, cancelFlag);
            if (!group.triangles.empty()) strips.push_back(std::move(group));
        } else if (kind == "triangles" || kind == "indexed" || kind == "list" ||
                   kind == "shaded_list" || kind == "corner_shaded_list") {
            readTriangles(mesh, unitScaleToMm, group, cancelFlag);
            if (!group.triangles.empty()) lists.push_back(std::move(group));
        }
    }
    if (cancelled(cancelFlag)) return Import::failure(ErrorCode::IoError, "已取消 Creo 网格解码。");
    if (strips.empty() && lists.empty()) return Import::success({});

    // Prefer SolidPrimdata strips unless they are only planar annotation
    // fragments next to a full 3D indexed mesh.
    const auto& groups = strips.empty() || (!hasVolume(strips) && hasVolume(lists)) ? lists : strips;
    const bool written = writeStl(groups, stlPath, cancelFlag);
    if (cancelled(cancelFlag)) return Import::failure(ErrorCode::IoError, "已取消 Creo 网格解码。");
    if (!written) return Import::failure(ErrorCode::IoError, "无法写入临时 STL。");
    strips.clear();
    lists.clear();
    try {
        auto items = makePlanarStepFaces ? CadExchange::importStl(stlPath) : CadExchange::importStl(stlPath, 2000);
        if (!items.ok()) return items;
        const auto color = modelColor(model);
        for (auto& item : *items.value) {
            const bool ready = !makePlanarStepFaces || makeStepGeometry(item.body, cancelFlag);
            if (cancelled(cancelFlag)) return Import::failure(ErrorCode::IoError, "已取消 Creo 网格解码。");
            if (!ready)
                return Import::failure(ErrorCode::InvalidOutput, "无法为 Creo 显示网格构建 STEP 面。");
            if (color) {
                item.color = *color;
                item.hasColor = true;
            }
        }
        return items;
    } catch (const Standard_Failure& error) {
        return Import::failure(ErrorCode::InvalidOutput,
                               error.GetMessageString() ? error.GetMessageString() : "Creo 显示网格无效。");
    }
}

} // namespace ugnx::creo_detail
