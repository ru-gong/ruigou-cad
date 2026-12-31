#include "creo_cgf_graph.h"

#include <algorithm>
#include <numeric>
#include <unordered_map>
#include <unordered_set>

namespace ugnx::creo_detail::cgf {
namespace {

struct Cell {
    int x, y, z;
    bool operator==(const Cell&) const = default;
    struct Hash {
        std::size_t operator()(Cell c) const {
            return (c.x * 73856093u) ^ (c.y * 19349663u) ^ (c.z * 83492791u);
        }
    };
};

Vec3 canonical(Vec3 n) {
    const auto a = std::abs(n.x), b = std::abs(n.y), c = std::abs(n.z);
    return (a >= b && a >= c ? n.x : b >= c ? n.y : n.z) < 0 ? -n : n;
}

Indices key(Indices path) {
    std::sort(path.begin(), path.end());
    return path;
}

Curve concatenate(const std::vector<Curve>& sides) {
    Curve path;
    for (const auto& side : sides) path.insert(path.end(), side.begin(), side.end() - 1);
    return path;
}

bool fits(const Plane& plane, const Curve& curve, double tol) {
    return std::all_of(curve.begin(), curve.end(), [&](Vec3 p) {
        return std::abs((p - plane.origin).dot(plane.n)) <= tol;
    });
}

} // namespace

Loop::Loop(Boundary path, bool isolated) : Boundary(std::move(path)), simple(isolated) {
    if (points.size() < 3) return;
    for (Vec3 p : points) {
        center = center + p;
        bounds.expand(p);
    }
    center = center / double(points.size());
    Vec3 last = points.back() - center;
    for (Vec3 p : points) {
        normal = normal + last.cross(p - center);
        last = p - center;
    }
    area = normal.length() * 0.5;
    normal = canonical(normal.normalized());
    for (Vec3 p : points) {
        deviation = std::max(deviation, std::abs((p - center).dot(normal)));
        radius += (p - center).cross(normal).length();
    }
    radius /= double(points.size());
}

Network::Network(const Data& data, const std::atomic<bool>* cancel)
    : flag(cancel), curves(data.curves),
      tolerance(std::clamp(data.summary.boundsMm.diagonal() * 1e-4, 0.02, 0.08)),
      partRadius(data.summary.boundsMm.diagonal() * 0.5) {
    Curve points;
    std::unordered_map<Cell, Indices, Cell::Hash> grid;
    auto weld = [&](Vec3 p) {
        auto cell = [&](double x) { return static_cast<int>(std::floor(x / tolerance)); };
        const Cell c{cell(p.x), cell(p.y), cell(p.z)};
        for (int x = c.x - 1; x <= c.x + 1; ++x)
            for (int y = c.y - 1; y <= c.y + 1; ++y)
                for (int z = c.z - 1; z <= c.z + 1; ++z) {
                    auto it = grid.find({x, y, z});
                    if (it != grid.end())
                        for (int i : it->second)
                            if ((points[i] - p).lengthSq() <= tolerance * tolerance) return i;
                }
        int i = static_cast<int>(points.size());
        points.push_back(p);
        grid[c].push_back(i);
        adjacency.emplace_back();
        return i;
    };
    edges.reserve(curves.size());
    for (auto& path : curves) {
        if (cancelled(flag)) return;
        int u = weld(path.front()), v = weld(path.back());
        int id = static_cast<int>(edges.size());
        edges.push_back({u, v});
        if (u == v) {
            Loop loop({Curve(path.begin(), path.end() - 1), {id}}, true);
            if (loop.area > 1e-8) loops.push_back(std::move(loop));
            continue;
        }
        path.front() = points[u];
        path.back() = points[v];
        adjacency[u].push_back(id);
        adjacency[v].push_back(id);
    }
}

int Network::degree(const Loop& ring) const {
    int n = 0;
    for (int e : ring.edges) n = std::max(n, edges[e].faces);
    return n;
}

void Network::consume(const Indices& path) {
    for (int e : path) ++edges[e].faces;
}

std::vector<Curve> Network::orient(const Indices& path) const {
    const auto first = edges[path[0]], second = edges[path[1]];
    int from = (first.v == second.u || first.v == second.v) ? first.u : first.v;
    std::vector<Curve> sides;
    for (int id : path) {
        sides.push_back(curves[id]);
        if (edges[id].v == from) std::reverse(sides.back().begin(), sides.back().end());
        from = edges[id].other(from);
    }
    return sides;
}

void Network::partition(bool rimsOnly) {
    std::vector<bool> seen(edges.size());
    if (rimsOnly) {
        for (int i = 0; i < static_cast<int>(edges.size()); ++i) seen[i] = edges[i].faces != 1;
        for (auto& loop : loops)
            if (loop.simple || degree(loop) == 1)
                for (int e : loop.edges) seen[e] = true;
    }
    std::vector<bool> expanded(adjacency.size());
    std::vector<Indices> links(adjacency.size());
    for (std::size_t i = 0; i < adjacency.size(); ++i)
        for (int e : adjacency[i])
            if (!seen[e]) links[i].push_back(e);
    for (int i = 0; i < static_cast<int>(edges.size()); ++i) {
        if (seen[i] || edges[i].u == edges[i].v) continue;
        if (cancelled(flag)) return;
        Component group{i};
        seen[i] = true;
        bool closed = true;
        for (std::size_t j = 0; j < group.size(); ++j) {
            Edge edge = edges[group[j]];
            for (int v : {edge.u, edge.v}) {
                if (expanded[v]) continue;
                expanded[v] = true;
                if (links[v].size() != 2) closed = false;
                for (int e : links[v]) {
                    if (seen[e]) continue;
                    seen[e] = true;
                    group.push_back(e);
                }
            }
        }
        if (!closed) {
            if (!rimsOnly) branches.push_back(std::move(group));
            continue;
        }
        int v = edges[i].v;
        for (std::size_t j = 1; j < group.size(); ++j) {
            group[j] = links[v][links[v][0] == group[j - 1] ? 1 : 0];
            v = edges[group[j]].other(v);
        }
        Loop ring({concatenate(orient(group)), group}, true);
        if (ring.area > 1e-8) loops.push_back(std::move(ring));
    }
}

// Seed a plane with two incident curves. A long chord alone cannot resolve
// the normal of twin arcs, so take the largest cross product over both paths.
void Network::planeCycles(const Component& component) {
    BoundingBox3D bounds;
    for (int id : component)
        for (Vec3 p : curves[id]) bounds.expand(p);
    const double tol = std::clamp(0.0015 * bounds.diagonal(), 0.08, 0.35);
    std::unordered_map<int, std::vector<Plane>> assigned;
    for (int id : component) {
        if (cancelled(flag)) return;
        for (int vertex : {edges[id].u, edges[id].v}) {
            if (adjacency[vertex].size() > 64) continue;
            for (int other : adjacency[vertex]) {
                if (other <= id) continue;
                const auto& prior = assigned[id];
                if (std::any_of(prior.begin(), prior.end(), [&](const Plane& p) {
                    return fits(p, curves[other], tol);
                })) continue;
                Vec3 origin = curves[id].front(), axis = curves[id].back() - origin, n;
                for (int e : {id, other})
                    for (auto p : curves[e]) {
                        auto d = axis.cross(p - origin);
                        if (d.lengthSq() > n.lengthSq()) n = d;
                    }
                if (n.lengthSq() < 1e-16) continue;
                Plane plane(origin, canonical(n.normalized()));
                if (!fits(plane, curves[id], tol) || !fits(plane, curves[other], tol)) continue;
                Indices onPlane{id};
                std::unordered_set<int> visited{id};
                for (std::size_t i = 0; i < onPlane.size(); ++i) {
                    int e = onPlane[i];
                    assigned[e].push_back(plane);
                    for (int v : {edges[e].u, edges[e].v})
                        for (int next : adjacency[v])
                            if (visited.insert(next).second && fits(plane, curves[next], tol))
                                onPlane.push_back(next);
                }
                if (onPlane.size() < 3 && curves[id].size() + curves[other].size() <= 4) continue;
                for (auto& face : traceFaces(plane, curves, onPlane, tolerance, flag)) {
                    Loop loop(std::move(face), false);
                    if (loop.area > 1e-8) loops.push_back(std::move(loop));
                }
            }
        }
    }
}

void Network::fillPlanes() {
    struct Group {
        Plane plane;
        Indices rings;
    };
    std::vector<Group> groups;
    for (int i = 0; i < static_cast<int>(loops.size()); ++i) {
        auto& loop = loops[i];
        if (!loop.planar()) continue;
        const auto matches = [&](const Group& group) {
            return std::abs(loop.normal.dot(group.plane.n)) > 0.9999 &&
                   std::abs((loop.center - group.plane.origin).dot(group.plane.n)) <= 0.08 &&
                   fits(group.plane, loop.points, std::clamp(0.0015 * loop.bounds.diagonal(), 0.08, 0.35));
        };
        auto it = std::find_if(groups.begin(), groups.end(), matches);
        if (it == groups.end()) groups.push_back({Plane(loop.center, loop.normal), {i}});
        else it->rings.push_back(i);
    }
    for (auto& [plane, rings] : groups) {
        if (cancelled(flag)) return;
        std::sort(rings.begin(), rings.end(), [&](int a, int b) { return loops[a].area > loops[b].area; });
        struct Outline {
            Polygon xy;
            Vec2 low{1e30, 1e30}, high{-1e30, -1e30};
            int depth = 0;
            Indices children;
        };
        std::vector<Outline> projected(rings.size());
        for (int i = 0; i < static_cast<int>(rings.size()); ++i) {
            auto& p = projected[i];
            p.xy = plane.project(loops[rings[i]].points);
            for (Vec2 q : p.xy) {
                p.low.x = std::min(p.low.x, q.x);
                p.low.y = std::min(p.low.y, q.y);
                p.high.x = std::max(p.high.x, q.x);
                p.high.y = std::max(p.high.y, q.y);
            }
            for (int j = i - 1; j >= 0; --j) {
                auto& outer = projected[j];
                if (p.low.x < outer.low.x || p.low.y < outer.low.y ||
                    p.high.x > outer.high.x || p.high.y > outer.high.y ||
                    loops[rings[i]].area >= loops[rings[j]].area * 0.999999) continue;
                if (!inside(p.xy.front(), outer.xy)) continue;
                p.depth = outer.depth + 1;
                outer.children.push_back(rings[i]);
                break;
            }
        }
        for (std::size_t i = 0; i < rings.size(); ++i) {
            if (projected[i].depth % 2 || cancelled(flag)) continue;
            auto& outer = loops[rings[i]];
            auto& holes = projected[i].children;
            // Lone rings can be the rims of an unseamed barrel or a dome.
            // Defer their caps until the meridian connections are known.
            if (outer.simple && holes.empty() && !projected[i].depth) continue;
            if (degree(outer) >= 2) continue;
            std::vector<const Curve*> cuts;
            // The children are already ordered by area. Match the sampled
            // barrel rings on dense grilles to keep bridge cuts inexpensive.
            std::vector<Curve> reduced;
            reduced.reserve(160);
            int micro = 0;
            for (int j : holes) {
                auto& ring = loops[j];
                if (ring.radius < 3 && ++micro > 160) continue;
                if (holes.size() > 160 && ring.radius < 2 && ring.points.size() > 12) {
                    auto path = ring.points;
                    path.push_back(path.front());
                    auto& points = reduced.emplace_back(resample(path, 12));
                    points.pop_back();
                    cuts.push_back(&points);
                } else {
                    cuts.push_back(&ring.points);
                }
            }
            auto patch = triangulate(plane, outer.points, cuts, false, flag);
            if (patch.triangles.empty()) continue;
            auto record = [&](Loop& loop, bool hole) {
                consume(loop.edges);
                loop.plate = static_cast<int>(patches.size());
                loop.hole = hole;
                planarCycles.insert(key(loop.edges));
            };
            record(outer, false);
            for (int j : holes) record(loops[j], true);
            patches.push_back(std::move(patch));
        }
    }
}

// Search separately through each possible first turn so a shorter planar
// face on one side of the seed does not obscure the curved face on the other.
void Network::patchCycles() {
    struct Visit { int seed = -1, edge = -1, depth = 0; };
    std::vector<Visit> visited(adjacency.size());
    int stamp = 0;
    std::set<Indices> used = planarCycles;
    for (const auto& group : branches) {
        std::vector<Indices> cycles;
        for (int id : group) {
            if (cancelled(flag)) return;
            auto [start, end, faces] = edges[id];
            if (faces >= 2 || adjacency[end].size() > 64) continue;
            for (int first : adjacency[end]) {
                if (first == id || edges[first].faces >= 2) continue;
                ++stamp;
                int from = edges[first].other(end);
                visited[end] = {stamp, -1, 0};
                visited[from] = {stamp, first, 1};
                Indices queue{from};
                for (std::size_t i = 0; i < queue.size() && i < 2048 && visited[start].seed != stamp; ++i) {
                    int u = queue[i];
                    if (visited[u].depth >= 23) break;
                    for (int e : adjacency[u]) {
                        if (e == id || edges[e].faces >= 2) continue;
                        int v = edges[e].other(u);
                        if (visited[v].seed == stamp) continue;
                        visited[v] = {stamp, e, visited[u].depth + 1};
                        queue.push_back(v);
                    }
                }
                if (visited[start].seed != stamp) continue;
                Indices path;
                bool chord = false;
                for (int v = start; v != end;) {
                    int e = visited[v].edge;
                    path.push_back(e);
                    v = edges[e].other(v);
                    if (v != end && v != from)
                        for (int adj : adjacency[v])
                            if (edges[adj].other(v) == end && edges[adj].faces < 2) chord = true;
                }
                path.push_back(id);
                if (chord || !used.insert(key(path)).second) continue;
                cycles.push_back(std::move(path));
            }
        }
        std::stable_sort(cycles.begin(), cycles.end(), [](auto& a, auto& b) { return a.size() < b.size(); });
        for (const auto& path : cycles) {
            if (cancelled(flag)) return;
            if (std::any_of(path.begin(), path.end(), [&](int i) { return edges[i].faces >= 2; })) continue;
            auto patch = cyclePatch(orient(path), flag);
            if (patch.triangles.empty()) continue;
            consume(path);
            patches.push_back(std::move(patch));
        }
    }
}

std::vector<Patch> Network::build() {
    partition(false);
    for (const auto& group : branches) planeCycles(group);
    fillPlanes();
    patchCycles();
    partition(true);
    revolve();
    return std::move(patches);
}

} // namespace ugnx::creo_detail::cgf
