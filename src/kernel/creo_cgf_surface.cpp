#include "creo_cgf_graph.h"

#include <BRep_Builder.hxx>
#include <Poly_Polygon3D.hxx>
#include <Poly_Triangulation.hxx>
#include <Standard_Failure.hxx>
#include <TopoDS_Compound.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Vertex.hxx>

#include <algorithm>
#include <functional>
#include <numeric>
#include <utility>

namespace ugnx::creo_detail {

BoundingBox3D creoTriangulationBounds(const Poly_Triangulation& mesh) {
    BoundingBox3D bounds;
    for (int i = 1; i <= mesh.NbNodes(); ++i) {
        const auto p = mesh.Node(i);
        bounds.expand(Vec3{p.X(), p.Y(), p.Z()});
    }
    return bounds;
}

namespace cgf {
namespace {

Vec3 axisOf(const Loop& a, const Loop& b) {
    return (a.normal + b.normal * (a.normal.dot(b.normal) < 0 ? -1 : 1)).normalized();
}

bool coaxial(const Loop& a, const Loop& b) {
    if (std::abs(a.normal.dot(b.normal)) < 0.95) return false;
    const double tol = std::max(2.5, 0.15 * std::max(a.radius, b.radius));
    return (a.center - b.center).cross(axisOf(a, b)).lengthSq() <= tol * tol;
}

Patch strip(const Loop& a, const Loop& b, int k, bool inward) {
    const auto axis = axisOf(a, b);
    auto ring = [&](const Loop& loop) {
        Curve path = loop.points;
        path.push_back(path.front());
        auto points = resample(path, k);
        points.pop_back();
        Vec3 area;
        for (int i = 0; i < k; ++i)
            area = area + (points[i] - loop.center).cross(points[(i + 1) % k] - loop.center);
        if (area.dot(axis) < 0) std::reverse(points.begin() + 1, points.end());
        return points;
    };
    auto bottom = ring(a), top = ring(b);
    int phase = 0;
    double best = 1e100;
    for (int shift = 0; shift < k; ++shift) {
        double cost = 0;
        for (int j = 0; j < k; ++j)
            cost += ((bottom[j] - a.center) - (top[(j + shift) % k] - b.center)).lengthSq();
        if (cost < best) {
            best = cost;
            phase = shift;
        }
    }
    std::rotate(top.begin(), top.begin() + phase, top.end());
    if (((b.center - a.center).dot(axis) < 0) != inward) std::swap(bottom, top);
    Patch patch;
    patch.oriented = true;
    patch.nodes = std::move(bottom);
    patch.nodes.insert(patch.nodes.end(), top.begin(), top.end());
    for (int i = 0; i < k; ++i) {
        int j = (i + 1) % k;
        patch.triangles.push_back({i, j, k + j});
        patch.triangles.push_back({i, k + j, k + i});
    }
    return patch;
}

} // namespace

void Network::joinFamily(const Indices& family) {
    const auto& first = loops[family.front()];
    const Vec3 axis = first.normal;
    Polygon meridian;
    Indices degrees;
    for (int i : family) {
        meridian.emplace_back((loops[i].center - first.center).dot(axis), loops[i].radius);
        degrees.push_back(degree(loops[i]));
    }
    struct Link { int a, b; double length; };
    std::vector<Link> candidates, links;
    const int count = static_cast<int>(family.size());
    const bool stepped = std::count_if(meridian.begin(), meridian.end(),
                                        [](Vec2 p) { return p.y >= 12; }) >= 4;
    for (int i = 0; i < count; ++i) {
        auto& a = loops[family[i]];
        for (int j = i + 1; j < count; ++j) {
            auto& b = loops[family[j]];
            if (!coaxial(a, b)) continue;
            double length = (meridian[i] - meridian[j]).length();
            if (a.plate >= 0 && a.plate == b.plate) {
                links.push_back({i, j, length});
                continue;
            }
            if (length <= tolerance) continue;
            // Connecting an inner wall to an outer wall between two annular
            // ends would force the second wall to cross it.
            if (a.plate >= 0 && b.plate >= 0 && a.hole != b.hole && stepped) continue;
            candidates.push_back({i, j, length});
        }
    }
    std::sort(candidates.begin(), candidates.end(), [](auto a, auto b) { return a.length < b.length; });
    // A closed sub-cycle would isolate the upper and lower lips of a
    // housing. Reserve both ends of a shallow profile for a cover when
    // another, off-axis profile could be its cutout.
    Indices component(count);
    std::iota(component.begin(), component.end(), 0);
    auto merge = [&](int i, int j) {
        const int from = component[j], to = component[i];
        if (from != to) std::replace(component.begin(), component.end(), from, to);
    };
    for (auto link : links) merge(link.a, link.b);
    const auto [low, high] = std::minmax_element(meridian.begin(), meridian.end(),
                                                 [](Vec2 a, Vec2 b) { return a.x < b.x; });
    const bool cover = first.radius >= 12 && high->x - low->x <= 0.25 * first.radius &&
        std::any_of(loops.begin(), loops.end(), [&](const Loop& other) {
            if (other.family < 0 || other.family == first.family || other.plate >= 0 ||
                std::abs(other.normal.dot(axis)) < 0.95) return false;
            Vec3 d = other.center - first.center;
            return std::abs(d.dot(axis)) <= 0.25 * std::max(first.radius, other.radius) &&
                   d.cross(axis).length() < std::abs(first.radius - other.radius);
        });
    for (int pass = 0; pass < 2; ++pass) {
        for (auto link : candidates) {
            if (cancelled(flag)) return;
            const int i = link.a, j = link.b;
            if (degrees[i] >= 2 || degrees[j] >= 2) continue;
            auto& a = loops[family[i]];
            auto& b = loops[family[j]];
            const double r = std::max(a.radius, b.radius);
            const double h = std::abs(meridian[i].x - meridian[j].x);
            // Two isolated datum circles can share an axis across a large gap.
            const double maxLoftH = std::max(12.0, 4.0 * r);
            const bool twin = std::abs(a.radius - b.radius) <= std::max(1.2, 0.12 * r);
            const bool barrel = !stepped && h >= 0.1 && h <= maxLoftH && (twin || count == 2);
            if ((pass == 0) != barrel || (!barrel && std::min(a.radius, b.radius) < 12)) continue;
            if (component[i] == component[j] && (cover ||
                std::any_of(component.begin(), component.end(), [&](int c) { return c != component[i]; }))) continue;
            // With four free ends the shortest diagonal may force the last
            // pair to cross it. Keep both the inner and outer walls feasible.
            if (stepped && !cover && std::count(degrees.begin(), degrees.end(), 1) == 4 &&
                std::find(degrees.begin(), degrees.end(), 0) == degrees.end()) {
                Indices other;
                for (int k = 0; k < count; ++k)
                    if (k != i && k != j && degrees[k] == 1) other.push_back(k);
                if (crosses(meridian[i], meridian[j], meridian[other[0]], meridian[other[1]])) continue;
            }
            if (std::any_of(links.begin(), links.end(), [&](auto e) {
                return crosses(meridian[i], meridian[j], meridian[e.a], meridian[e.b]);
            })) continue;
            if (barrel && (r < 0.35 * partRadius || (a.hole && b.hole))) a.through = b.through = true;
            const int k = !barrel ? 64 : r < 2 ? 12 : r < 8 ? 36 : 48;
            patches.push_back(strip(a, b, k, a.through || (a.hole && b.hole)));
            consume(a.edges);
            consume(b.edges);
            ++degrees[i];
            ++degrees[j];
            links.push_back(link);
            merge(i, j);
        }
    }
    for (int i = 0; i < count; ++i) {
        if (degrees[i] != 1) continue;
        auto& loop = loops[family[i]];
        if (stepped && meridian[i].y >= 12) loop.skirt = true;
        loop.end = meridian[i].x >= (high->x + low->x) / 2 ? 1 : -1;
        if (loop.normal.dot(axis) < 0) loop.end = -loop.end;
    }
}

void Network::revolve() {
    Indices order;
    for (int i = 0; i < static_cast<int>(loops.size()); ++i) {
        auto& ring = loops[i];
        if (!ring.simple && degree(ring) != 1) continue;
        if (degree(ring) >= 2 || ring.deviation > std::max(0.25, 0.25 * ring.radius)) continue;
        order.push_back(i);
    }
    std::sort(order.begin(), order.end(), [&](int a, int b) { return loops[a].radius > loops[b].radius; });
    std::vector<Indices> families;
    for (int i : order) {
        if (cancelled(flag)) return;
        // Prefer the nearest axis to distinguish adjacent small perforations.
        double best = 1e100;
        Indices* nearest = nullptr;
        for (auto& family : families) {
            const auto& a = loops[family.front()];
            const auto& b = loops[i];
            if ((a.radius < 12) != (b.radius < 12) && std::abs(a.radius - b.radius) > 2) continue;
            if (!coaxial(a, b)) continue;
            auto d = (a.center - b.center).cross(axisOf(a, b)).lengthSq();
            if (d < best) {
                best = d;
                nearest = &family;
            }
        }
        if (!nearest) families.push_back({i});
        else nearest->push_back(i);
    }
    for (auto& family : families)
        for (int id : family) loops[id].family = family.front();
    for (auto& family : families) {
        if (cancelled(flag)) return;
        if (family.size() >= 2) joinFamily(family);
    }
    covers();
}

void Network::covers() {
    Indices order(loops.size());
    std::iota(order.begin(), order.end(), 0);
    std::sort(order.begin(), order.end(), [&](int a, int b) { return loops[a].radius > loops[b].radius; });
    for (int i : order) {
        auto& outer = loops[i];
        if (cancelled(flag)) return;
        if (outer.family < 0 || outer.radius < 20 || degree(outer) != 1 || outer.plate >= 0 || outer.through) continue;
        const Plane plane(outer.center, outer.normal);
        auto polygon = plane.project(outer.points);
        std::vector<Loop*> cutouts;
        std::vector<const Curve*> holes;
        std::set<int> included;
        for (auto& hole : loops) {
            // Pair corresponding ends of twin bores, even when both rims
            // project onto exactly the same two-dimensional polygon.
            if (hole.family < 0 || hole.family == outer.family || included.contains(hole.family) ||
                hole.end * outer.end * hole.normal.dot(outer.normal) < 0 ||
                hole.radius >= outer.radius || degree(hole) >= 2 || hole.plate >= 0 ||
                std::abs(hole.normal.dot(outer.normal)) < 0.95 ||
                std::abs((hole.center - outer.center).dot(outer.normal)) > 0.25 * outer.radius) continue;
            if (!std::all_of(hole.points.begin(), hole.points.end(), [&](Vec3 p) {
                return inside(plane.project(p), polygon);
            })) continue;
            included.insert(hole.family);
            cutouts.push_back(&hole);
            holes.push_back(&hole.points);
        }
        if (holes.empty()) continue;
        auto dome = triangulate(plane, outer.points, holes, true, flag);
        if (dome.triangles.empty()) continue;
        patches.push_back(std::move(dome));
        consume(outer.edges);
        for (auto hole : cutouts) {
            consume(hole->edges);
            hole->hole = true;
        }
    }
    for (auto& ring : loops) {
        if (cancelled(flag)) return;
        if (!ring.simple || ring.plate >= 0 || ring.hole || ring.through || ring.skirt ||
            degree(ring) >= 2 || ring.deviation > std::max(0.1, 0.25 * ring.radius)) continue;
        auto cap = triangulate(Plane(ring.center, ring.normal), ring.points, {},
                               !ring.planar() && ring.bounds.diagonal() > 25, flag);
        if (cap.triangles.empty()) continue;
        consume(ring.edges);
        patches.push_back(std::move(cap));
    }
}

namespace {
gp_Pnt point(Vec3 p) { return {p.x, p.y, p.z}; }

void addEdges(BRep_Builder& builder, TopoDS_Compound& body, const std::vector<Curve>& curves,
              const BoundingBox3D& meshBounds) {
    const auto outside = [&](Vec3 p) {
        return p.x < meshBounds.minPt.x || p.x > meshBounds.maxPt.x ||
               p.y < meshBounds.minPt.y || p.y > meshBounds.maxPt.y ||
               p.z < meshBounds.minPt.z || p.z > meshBounds.maxPt.z;
    };
    std::vector<std::pair<double, int>> byLength;
    for (int i = 0; i < static_cast<int>(curves.size()); ++i) {
        const auto& path = curves[i];
        if (std::any_of(path.begin(), path.end(), outside)) continue;
        double len = 0;
        for (std::size_t j = 1; j < path.size(); ++j) len += (path[j] - path[j - 1]).length();
        if (len > 1e-5) byLength.emplace_back(len, i);
    }
    if (byLength.size() > 1500) {
        std::partial_sort(byLength.begin(), byLength.begin() + 1500, byLength.end(), std::greater<>());
        byLength.resize(1500);
    }
    for (const auto& entry : byLength) {
        const auto& path = curves[entry.second];
        const int size = static_cast<int>(path.size());
        occ::handle<Poly_Polygon3D> poly = new Poly_Polygon3D(size, false);
        for (int j = 0; j < size; ++j) poly->ChangeNodes().SetValue(j + 1, point(path[j]));
        TopoDS_Edge edge;
        builder.MakeEdge(edge, poly);
        TopoDS_Vertex start, end;
        builder.MakeVertex(start, point(path.front()), 1e-7);
        builder.MakeVertex(end, point(path.back()), 1e-7);
        end.Reverse();
        builder.Add(edge, start);
        builder.Add(edge, end);
        builder.Add(body, edge);
    }
}

occ::handle<Poly_Triangulation> meshOf(std::vector<Patch>& patches, Vec3 center,
                                        const std::atomic<bool>* flag) {
    Patch all;
    Curve normals;
    double volume = 0, totalArea = 0;
    Vec3 areaVector;
    for (auto& patch : patches) {
        if (cancelled(flag)) return {};
        Indices index(patch.nodes.size(), -1);
        auto node = [&](int i) {
            if (index[i] < 0) {
                index[i] = static_cast<int>(all.nodes.size());
                all.nodes.push_back(patch.nodes[i]);
                normals.emplace_back();
            }
            return index[i];
        };
        Vec3 sum, offset;
        for (auto [i, j, k] : patch.triangles) {
            Vec3 a = patch.nodes[i], b = patch.nodes[j], c = patch.nodes[k];
            auto n = (b - a).cross(c - a);
            sum = sum + n;
            offset = offset + (a + b + c - center * 3) * n.length();
        }
        // Plane orientations are canonical while tracing. Point the two
        // opposite caps away from the part center, keeping barrel directions.
        const bool flip = !patch.oriented && sum.dot(offset) < 0 && sum.lengthSq() > 1e-10;
        for (auto [i, j, k] : patch.triangles) {
            if (flip) std::swap(j, k);
            Vec3 a = patch.nodes[i], b = patch.nodes[j], c = patch.nodes[k];
            auto n = (b - a).cross(c - a);
            if (!(n.lengthSq() > 1e-12) || std::min({(b-a).lengthSq(), (c-a).lengthSq(), (c-b).lengthSq()}) <= 1e-8)
                continue;
            std::array<int, 3> tri{node(i), node(j), node(k)};
            for (int t : tri) normals[t] = normals[t] + n;
            all.triangles.push_back(tri);
            volume += (a - center).dot(n);
            totalArea += n.length();
            areaVector = areaVector + n;
        }
    }
    if (all.triangles.empty()) return {};
    // The area vectors cancel on a closed shell. Allow small mismatches
    // where the same boundary was sampled at two different resolutions.
    const bool reverse = volume < 0 && areaVector.length() <= 0.01 * totalArea;
    int size = static_cast<int>(all.nodes.size()), count = static_cast<int>(all.triangles.size());
    occ::handle<Poly_Triangulation> mesh = new Poly_Triangulation(size, count, false);
    mesh->AddNormals();
    for (int i = 0; i < size; ++i) {
        mesh->SetNode(i + 1, point(all.nodes[i]));
        Vec3 n = normals[i].normalized() * (reverse ? -1 : 1);
        mesh->SetNormal(i + 1, gp_Dir(n.x, n.y, n.z));
    }
    for (int i = 0; i < count; ++i) {
        auto [a, b, c] = all.triangles[i];
        if (reverse) std::swap(b, c);
        mesh->SetTriangle(i + 1, Poly_Triangle(a + 1, b + 1, c + 1));
    }
    return mesh;
}
} // namespace
} // namespace cgf

Result<std::vector<ImportedStepItem>> reconstructCreoCgfPart(
    const std::string& absolutePath, const std::string& partName, const std::atomic<bool>* flag) {
    using Import = Result<std::vector<ImportedStepItem>>;
    try {
        auto data = cgf::read(absolutePath, flag);
        if (cgf::cancelled(flag)) return Import::failure(ErrorCode::IoError, "已取消 Creo 曲面重建。");
        if (data.curves.empty()) return Import::success({});
        std::vector<cgf::Patch> patches;
        // Sub-millimetre markings sometimes have a wall thinner than the
        // weld floor. Work in micrometres for these tiny parts, then return
        // to the original frame before applying triangle checks in mm.
        const auto& bounds = data.summary.boundsMm;
        const auto size = bounds.size();
        if (bounds.diagonal() < 1 && std::min({size.x, size.y, size.z}) < 0.02 && !cgf::cancelled(flag)) {
            auto micro = data;
            micro.summary.boundsMm = {};
            for (auto& curve : micro.curves)
                for (auto& p : curve) {
                    p = (p - bounds.center()) * 1000;
                    micro.summary.boundsMm.expand(p);
                }
            patches = cgf::Network(micro, flag).build();
            for (auto& patch : patches)
                for (auto& p : patch.nodes) p = p / 1000 + bounds.center();
        } else {
            patches = cgf::Network(data, flag).build();
        }
        auto mesh = cgf::meshOf(patches, data.summary.boundsMm.center(), flag);
        if (cgf::cancelled(flag)) return Import::failure(ErrorCode::IoError, "已取消 Creo 曲面重建。");
        if (mesh.IsNull()) return Import::success({});
        BRep_Builder builder;
        TopoDS_Face face;
        builder.MakeFace(face, mesh);
        TopoDS_Compound body;
        builder.MakeCompound(body);
        builder.Add(body, face);
        auto meshBounds = creoTriangulationBounds(*mesh);
        constexpr Vec3 pad{1, 1, 1};
        meshBounds.minPt = meshBounds.minPt - pad;
        meshBounds.maxPt = meshBounds.maxPt + pad;
        cgf::addEdges(builder, body, data.curves, meshBounds);
        ImportedStepItem item;
        item.body = BrepBody(body);
        item.name = partName;
        if (data.hasColor) {
            item.hasColor = true;
            item.color = data.color;
        }
        return Import::success({std::move(item)});
    } catch (const Standard_Failure& failure) {
        return Import::failure(ErrorCode::InvalidOutput,
                               failure.GetMessageString() ? failure.GetMessageString() : "Creo 曲面重建失败。");
    }
}
} // namespace ugnx::creo_detail
