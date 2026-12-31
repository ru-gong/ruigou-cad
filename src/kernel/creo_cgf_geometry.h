#pragma once

#include "creo_cgf.h"

#include <array>
#include <vector>

namespace ugnx::creo_detail::cgf {

using Curve = std::vector<Vec3>;
struct Data {
    CreoCgfSummary summary;
    std::vector<Curve> curves;
    ColorRgba color;
    bool hasColor = false;
};

Data read(const std::string& absolutePath, const std::atomic<bool>* flag);

using Indices = std::vector<int>;
using Polygon = std::vector<Vec2>;
struct Patch {
    Curve nodes;
    std::vector<std::array<int, 3>> triangles;
    bool oriented = false;
};

struct Boundary {
    Curve points; // Implicit closing segment.
    Indices edges;
};

struct Plane {
    Vec3 origin, n, u, v;
    Plane(Vec3 center, Vec3 normal) : origin(center), n(normal) {
        u = (std::abs(n.z) < 0.9 ? Vec3{0, 0, 1} : Vec3{1, 0, 0}).cross(n).normalized();
        v = n.cross(u);
    }
    Vec2 project(Vec3 p) const { return {(p - origin).dot(u), (p - origin).dot(v)}; }
    Vec3 lift(Vec2 p) const { return origin + u * p.x + v * p.y; }
    Polygon project(const Curve& points) const;
};

inline bool cancelled(const std::atomic<bool>* flag) {
    return flag && flag->load(std::memory_order_relaxed);
}

Curve resample(const Curve& points, int segments);
Patch cyclePatch(const std::vector<Curve>& sides, const std::atomic<bool>* flag);
bool inside(Vec2 p, const Polygon& polygon);
bool crosses(Vec2 a, Vec2 b, Vec2 c, Vec2 d);
std::vector<Boundary> traceFaces(const Plane& plane, const std::vector<Curve>& curves,
                                 const Indices& edges, double tolerance, const std::atomic<bool>* flag);
Patch triangulate(const Plane& plane, const Curve& outer, const std::vector<const Curve*>& holes,
                  bool curved, const std::atomic<bool>* flag);

} // namespace ugnx::creo_detail::cgf
