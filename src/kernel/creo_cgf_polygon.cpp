#include "creo_cgf_geometry.h"

#include <algorithm>
#include <limits>
#include <map>
#include <numeric>
#include <set>

namespace ugnx::creo_detail::cgf {

Polygon Plane::project(const Curve& points) const {
    Polygon polygon;
    polygon.reserve(points.size());
    for (auto p : points) polygon.push_back(project(p));
    return polygon;
}

bool inside(Vec2 p, const Polygon& polygon) {
    bool odd = false;
    Vec2 a = polygon.back();
    for (Vec2 b : polygon) {
        if ((a.y > p.y) != (b.y > p.y) &&
            p.x < a.x + (b.x - a.x) * (p.y - a.y) / (b.y - a.y)) odd = !odd;
        a = b;
    }
    return odd;
}

bool crosses(Vec2 a, Vec2 b, Vec2 c, Vec2 d) {
    return (b - a).cross(c - a) * (b - a).cross(d - a) < -1e-16 &&
           (d - c).cross(a - c) * (d - c).cross(b - c) < -1e-16;
}

namespace {
struct Segment {
    Vec2 a, b;
    int edge;
    std::vector<double> cuts{0, 1};
};

// Split at proper intersections, T junctions and overlapping collinear ends.
void split(Segment& s, Segment& t, double tol) {
    const Vec2 u = s.b - s.a, v = t.b - t.a, d = t.a - s.a;
    const double det = u.cross(v);
    if (std::abs(det) > 1e-12) {
        double x = d.cross(v) / det, y = d.cross(u) / det;
        if (x >= 0 && x <= 1 && y >= 0 && y <= 1) {
            s.cuts.push_back(x);
            t.cuts.push_back(y);
            return;
        }
    }
    const auto cut = [tol](Segment& line, Vec2 delta, Vec2 p) {
        const double f = (p - line.a).dot(delta) / delta.lengthSq();
        if (f > 0 && f < 1 && (p - line.a - delta * f).lengthSq() <= tol * tol)
            line.cuts.push_back(f);
    };
    cut(s, u, t.a);
    cut(s, u, t.b);
    cut(t, v, s.a);
    cut(t, v, s.b);
}

struct HalfEdge {
    int start, source;
    double angle;
    int next = -1;
    bool seen = false;
};

double twiceArea(const Polygon& p) {
    double area = 0;
    auto a = p.back();
    for (auto b : p) {
        area += a.cross(b);
        a = b;
    }
    return area;
}

} // namespace

std::vector<Boundary> traceFaces(const Plane& plane, const std::vector<Curve>& curves,
                                 const Indices& edges, double tolerance, const std::atomic<bool>* flag) {
    std::vector<Segment> lines;
    for (int edge : edges) {
        const auto& path = curves[edge];
        for (std::size_t i = 1; i < path.size(); ++i) {
            auto a = plane.project(path[i - 1]), b = plane.project(path[i]);
            if (a.x > b.x) std::swap(a, b);
            if ((a - b).lengthSq() > 1e-14) lines.push_back({a, b, edge});
        }
    }
    std::sort(lines.begin(), lines.end(), [](auto& a, auto& b) { return a.a.x < b.a.x; });
    std::size_t checks = 0;
    for (std::size_t i = 0; i < lines.size(); ++i) {
        auto& a = lines[i];
        if (cancelled(flag)) return {};
        for (std::size_t j = i + 1; j < lines.size() && lines[j].a.x <= a.b.x + tolerance; ++j) {
            if (++checks > 8'000'000) return {}; // Bound work on coincident or corrupt input.
            auto& b = lines[j];
            if (std::min(b.a.y, b.b.y) <= std::max(a.a.y, a.b.y) + tolerance &&
                std::min(a.a.y, a.b.y) <= std::max(b.a.y, b.b.y) + tolerance) split(a, b, tolerance);
        }
    }

    Polygon points;
    std::map<std::pair<int, int>, Indices> grid;
    auto vertex = [&](Vec2 p) {
        int x = static_cast<int>(std::floor(p.x / tolerance));
        int y = static_cast<int>(std::floor(p.y / tolerance));
        for (int i = x - 1; i <= x + 1; ++i)
            for (int j = y - 1; j <= y + 1; ++j) {
                const auto it = grid.find({i, j});
                if (it != grid.end())
                    for (int k : it->second)
                        if ((points[k] - p).lengthSq() <= tolerance * tolerance) return k;
            }
        int k = static_cast<int>(points.size());
        grid[{x, y}].push_back(k);
        points.push_back(p);
        return k;
    };
    std::set<std::pair<int, int>> connected;
    std::vector<HalfEdge> halves;
    for (auto& line : lines) {
        std::sort(line.cuts.begin(), line.cuts.end());
        int a = vertex(line.a);
        for (double f : line.cuts) {
            int b = vertex(line.a + (line.b - line.a) * f);
            if (a == b) continue;
            if (connected.insert(std::minmax(a, b)).second) {
                Vec2 d = points[b] - points[a];
                halves.push_back({a, line.edge, std::atan2(d.y, d.x)});
                halves.push_back({b, line.edge, std::atan2(-d.y, -d.x)});
            }
            a = b;
        }
    }
    std::vector<Indices> outgoing(points.size());
    for (int i = 0; i < static_cast<int>(halves.size()); ++i) outgoing[halves[i].start].push_back(i);
    for (auto& row : outgoing) {
        if (row.empty()) continue;
        std::sort(row.begin(), row.end(), [&](int a, int b) { return halves[a].angle < halves[b].angle; });
        int prev = row.back();
        for (int h : row) {
            halves[h ^ 1].next = prev; // Clockwise from the reversed incoming half-edge.
            prev = h;
        }
    }
    std::vector<Boundary> faces;
    for (int i = 0; i < static_cast<int>(halves.size()); ++i) {
        if (halves[i].seen) continue;
        Indices chain;
        for (int h = i; !halves[h].seen; h = halves[h].next) {
            halves[h].seen = true;
            if (!chain.empty() && chain.back() == (h ^ 1)) chain.pop_back();
            else chain.push_back(h);
        }
        std::size_t start = 0;
        while (chain.size() > start + 2 && chain[start] == (chain.back() ^ 1)) {
            ++start;
            chain.pop_back();
        }
        if (chain.size() < start + 3) continue;
        Boundary face;
        Polygon poly;
        for (; start < chain.size(); ++start) {
            const auto& h = halves[chain[start]];
            poly.push_back(points[h.start]);
            face.edges.push_back(h.source);
        }
        if (twiceArea(poly) <= tolerance * tolerance) continue;
        for (Vec2 p : poly) face.points.push_back(plane.lift(p));
        std::sort(face.edges.begin(), face.edges.end());
        face.edges.erase(std::unique(face.edges.begin(), face.edges.end()), face.edges.end());
        faces.push_back(std::move(face));
    }
    return faces;
}

namespace {

struct Contours {
    Polygon xy;
    Patch patch;
    Indices rim;
    std::vector<Indices> holes;

    void append(const Plane& plane, const Curve& points, bool hole) {
        auto poly = plane.project(points);
        Indices ids(poly.size());
        std::iota(ids.begin(), ids.end(), static_cast<int>(xy.size()));
        xy.insert(xy.end(), poly.begin(), poly.end());
        patch.nodes.insert(patch.nodes.end(), points.begin(), points.end());
        if ((twiceArea(poly) > 0) == hole) std::reverse(ids.begin(), ids.end());
        if (!hole) {
            rim = std::move(ids);
            return;
        }
        auto right = std::max_element(ids.begin(), ids.end(), [&](int a, int b) { return xy[a].x < xy[b].x; });
        std::rotate(ids.begin(), right, ids.end());
        holes.push_back(std::move(ids));
    }

    // The first intersection to the right is visible because the holes to
    // the right have already been incorporated into the rim.
    bool bridge() {
        std::sort(holes.begin(), holes.end(), [&](const auto& a, const auto& b) {
            return xy[a.front()].x > xy[b.front()].x;
        });
        for (auto& hole : holes) {
            Vec2 p = xy[hole.front()];
            double best = std::numeric_limits<double>::infinity();
            std::size_t at = 0;
            double t = 0;
            for (std::size_t i = 0; i < rim.size(); ++i) {
                Vec2 a = xy[rim[i]], b = xy[rim[(i + 1) % rim.size()]];
                if ((a.y > p.y) == (b.y > p.y)) continue;
                double f = (p.y - a.y) / (b.y - a.y), x = a.x + (b.x - a.x) * f;
                if (x >= p.x && x < best) {
                    best = x;
                    t = f;
                    at = i;
                }
            }
            if (!std::isfinite(best)) return false;
            int a = rim[at], b = rim[(at + 1) % rim.size()];
            Vec2 cut{best, p.y};
            if ((cut - xy[b]).lengthSq() < 1e-10) at = (at + 1) % rim.size();
            else if ((cut - xy[a]).lengthSq() >= 1e-10) {
                ++at;
                rim.insert(rim.begin() + at, static_cast<int>(xy.size()));
                xy.push_back(cut);
                patch.nodes.push_back(patch.nodes[a] * (1 - t) + patch.nodes[b] * t);
            }
            hole.push_back(hole.front());
            hole.push_back(rim[at]);
            rim.insert(rim.begin() + at + 1, hole.begin(), hole.end());
        }
        return true;
    }

    bool clip(const std::atomic<bool>* flag) {
        const int count = static_cast<int>(rim.size());
        Indices prev(count), next(count);
        // Sorted lookup limits point-in-ear tests to a narrow coordinate slab.
        Indices byX(count);
        std::iota(byX.begin(), byX.end(), 0);
        auto point = [&](int i) { return xy[rim[i]]; };
        std::sort(byX.begin(), byX.end(), [&](int a, int b) { return point(a).x < point(b).x; });
        for (int i = 0; i < count; ++i) {
            next[i] = (i + 1) % count;
            prev[next[i]] = i;
        }
        constexpr double eps = 1e-10;
        auto occupied = [&](Vec2 a, Vec2 b, Vec2 c) {
            const double xmin = std::min({a.x, b.x, c.x}), xmax = std::max({a.x, b.x, c.x});
            const double ymin = std::min({a.y, b.y, c.y}), ymax = std::max({a.y, b.y, c.y});
            auto it = std::lower_bound(byX.begin(), byX.end(), xmin,
                                       [&](int i, double x) { return point(i).x < x; });
            for (; it != byX.end() && point(*it).x <= xmax; ++it) {
                if (next[*it] < 0) continue;
                Vec2 p = point(*it);
                if (p.y < ymin || p.y > ymax || (a - p).lengthSq() < 1e-16 ||
                    (b - p).lengthSq() < 1e-16 || (c - p).lengthSq() < 1e-16) continue;
                if ((b - a).cross(p - a) >= -eps && (c - b).cross(p - b) >= -eps &&
                    (a - c).cross(p - c) >= -eps) return true;
            }
            return false;
        };
        int remaining = count, stalled = 0, i = 0;
        while (remaining > 2) {
            if (cancelled(flag) || stalled > remaining) return false;
            int l = prev[i], r = next[i];
            Vec2 a = point(l), b = point(i), c = point(r);
            double turn = (b - a).cross(c - b);
            if (turn < -eps || (turn > eps && occupied(a, b, c))) {
                ++stalled;
                i = r;
                continue;
            }
            if (turn > eps) patch.triangles.push_back({rim[l], rim[i], rim[r]});
            next[l] = r;
            prev[r] = l;
            next[i] = -1;
            --remaining;
            stalled = 0;
            i = next[r];
        }
        return !patch.triangles.empty();
    }

    // Share midpoint indices inside a patch. Preserve the exact boundary and
    // interpolate only the heights of Steiner vertices on interior edges.
    void refine(const Plane& plane, const std::atomic<bool>* flag) {
        const int samples = static_cast<int>(xy.size());
        if (samples > 2048) return;
        std::vector<double> heights;
        for (auto p : patch.nodes) heights.push_back((p - plane.origin).dot(plane.n));
        for (int pass = 0; pass < 3 && patch.triangles.size() < 5000; ++pass) {
            std::map<std::pair<int, int>, int> mids;
            for (const auto& tri : patch.triangles)
                for (int i = 0; i < 3; ++i) --mids[std::minmax(tri[i], tri[(i + 1) % 3])];
            auto midpoint = [&](int a, int b) {
                auto& k = mids[std::minmax(a, b)];
                if (k >= 0) return k;
                Vec2 p = (xy[a] + xy[b]) * 0.5;
                Vec3 v = (patch.nodes[a] + patch.nodes[b]) * 0.5;
                if (k < -1) {
                    double sum = 0, weight = 0;
                    for (int j = 0; j < samples; ++j) {
                        double w = 1.0 / ((p - xy[j]).lengthSq() + 1e-6);
                        sum += w * heights[j];
                        weight += w;
                    }
                    v = plane.lift(p) + plane.n * (sum / weight);
                }
                k = static_cast<int>(xy.size());
                xy.push_back(p);
                patch.nodes.push_back(v);
                return k;
            };
            auto previous = std::move(patch.triangles);
            patch.triangles.clear();
            for (auto [a, b, c] : previous) {
                if (cancelled(flag)) return;
                int ab = midpoint(a, b), bc = midpoint(b, c), ca = midpoint(c, a);
                patch.triangles.insert(patch.triangles.end(), {{a, ab, ca}, {ab, b, bc}, {ca, bc, c}, {ab, bc, ca}});
            }
        }
    }
};

} // namespace

Patch triangulate(const Plane& plane, const Curve& outer, const std::vector<const Curve*>& holes,
                  bool curved, const std::atomic<bool>* flag) {
    Contours contour;
    contour.append(plane, outer, false);
    for (auto hole : holes) contour.append(plane, *hole, true);
    if (!contour.bridge() || !contour.clip(flag)) return {};
    if (curved) contour.refine(plane, flag);
    return std::move(contour.patch);
}

} // namespace ugnx::creo_detail::cgf
