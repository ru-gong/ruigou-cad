#pragma once

#include "creo_cgf_geometry.h"

#include <algorithm>
#include <set>

namespace ugnx::creo_detail::cgf {

struct Edge {
    int u, v;
    int faces = 0;
    int other(int i) const { return u == i ? v : u; }
};

struct Loop : Boundary {
    BoundingBox3D bounds;
    Vec3 center, normal;
    double radius = 0, deviation = 0, area = 0;
    bool simple = false, hole = false, through = false, skirt = false;
    int plate = -1, family = -1;
    int end = 0;
    Loop(Boundary path, bool isolated);
    bool planar() const { return deviation <= std::max(0.08, 0.0025 * bounds.diagonal()); }
};

class Network {
public:
    Network(const Data& data, const std::atomic<bool>* cancel);
    std::vector<Patch> build();

private:
    using Component = std::vector<int>;
    const std::atomic<bool>* flag;
    std::vector<Curve> curves; // Snap only working endpoints, preserving the original display edges.
    double tolerance, partRadius;
    std::vector<Edge> edges;
    std::vector<Indices> adjacency;
    std::vector<Component> branches;
    std::vector<Loop> loops;
    std::set<Indices> planarCycles;
    std::vector<Patch> patches;

    void partition(bool rimsOnly);
    std::vector<Curve> orient(const Indices& path) const;
    void planeCycles(const Component& component);
    void fillPlanes();
    void patchCycles();
    void revolve();
    void joinFamily(const Indices& family);
    void covers();

    int degree(const Loop& ring) const;
    void consume(const Indices& path);
};

} // namespace ugnx::creo_detail::cgf
