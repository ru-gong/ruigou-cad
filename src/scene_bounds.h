#pragma once

#include "ugnx/core/types.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <vector>

namespace ugnx::detail {

template<class Range, class Center>
Vec3 medianCenter(const Range& entries, Center center) {
    if (entries.empty()) return {};
    std::vector<double> values(entries.size());
    const auto median = [&](double Vec3::*axis) {
        std::transform(entries.begin(), entries.end(), values.begin(),
                       [&](const auto& entry) { return center(entry).*axis; });
        const auto mid = values.begin() + values.size() / 2;
        std::nth_element(values.begin(), mid, values.end());
        return values.size() % 2 ? *mid : std::midpoint(*std::max_element(values.begin(), mid), *mid);
    };
    return {median(&Vec3::x), median(&Vec3::y), median(&Vec3::z)};
}

inline BoundingBox3D placedBounds(const BoundingBox3D& local, const RigidTransform& pose) {
    BoundingBox3D world;
    if (!local.valid() || !std::isfinite(local.diagonal())) return world;
    for (double x : {local.minPt.x, local.maxPt.x})
        for (double y : {local.minPt.y, local.maxPt.y})
            for (double z : {local.minPt.z, local.maxPt.z}) world.expand(pose.applyPoint({x, y, z}));
    return world;
}

// Keep exact model bounds for measurement. Apply this filter only to display
// framing and the initial reference origin of an imported assembly.
class FramingBounds {
public:
    void reserve(std::size_t count) { boxes_.reserve(count); }

    bool expand(const BoundingBox3D& box) {
        const double diagonal = box.diagonal();
        if (!box.valid() || !std::isfinite(diagonal) || diagonal > 1e7) return false;
        full_.expand(box);
        boxes_.push_back(box);
        return true;
    }

    [[nodiscard]] BoundingBox3D bounds(const BoundingBox3D& preferred = {}) const {
        const auto& ordinary = preferred.valid() ? preferred : full_;
        const auto n = boxes_.size();
        const double diagonal = full_.diagonal();
        if (n < 4 || diagonal <= 50'000.0) return ordinary;

        const Vec3 median = medianCenter(boxes_, [](const auto& b) { return b.center(); });
        const auto reach = [&](const BoundingBox3D& b) {
            return (b.center() - median).length() + 0.5 * b.diagonal();
        };
        std::vector<double> distances(n);
        std::transform(boxes_.begin(), boxes_.end(), distances.begin(), reach);
        // Exclude the largest reach even in small assemblies.
        const auto p90 = distances.begin() + std::min(n * 9 / 10, n - 2);
        std::nth_element(distances.begin(), p90, distances.end());
        const double limit = std::max(*p90 * 4.0, 5000.0);
        BoundingBox3D core;
        for (const auto& box : boxes_)
            if (reach(box) <= limit) core.expand(box);
        return core.valid() && diagonal > std::max(50'000.0, 50.0 * core.diagonal()) ? core : ordinary;
    }

private:
    BoundingBox3D full_;
    std::vector<BoundingBox3D> boxes_;
};

} // namespace ugnx::detail
