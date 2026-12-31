#include "creo_cgf_geometry.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <numeric>
#include <utility>

namespace ugnx::creo_detail::cgf {

Curve resample(const Curve& points, int segments) {
    if (points.size() < 2 || segments < 1) return {};
    double total = 0;
    for (std::size_t i = 1; i < points.size(); ++i) total += (points[i] - points[i - 1]).length();

    Curve samples;
    samples.reserve(segments + 1);
    samples.push_back(points.front());
    double from = 0;
    int next = 1;
    for (std::size_t i = 1; i < points.size() && next < segments; ++i) {
        const auto delta = points[i] - points[i - 1];
        const double length = delta.length();
        if (!length) continue;
        while (next < segments && total * next / segments <= from + length) {
            samples.push_back(points[i - 1] + delta * ((total * next / segments - from) / length));
            ++next;
        }
        from += length;
    }
    samples.resize(segments + 1, points.back());
    return samples;
}

namespace {

int divisions(const Curve& a, const Curve& b, int limit) {
    return std::clamp(static_cast<int>(std::max(a.size(), b.size())) - 1, 4, limit);
}

Patch strip(const Curve& a, const Curve& b) {
    const int n = divisions(a, b, 48);
    auto lower = resample(a, n);
    auto upper = resample(b, n);
    // Both endpoints are shared. The interior rows run in opposite directions.
    Patch result;
    result.nodes = std::move(lower);
    result.nodes.insert(result.nodes.end(), upper.begin() + 1, upper.end() - 1);
    result.triangles.reserve(2 * n - 2);
    for (int i = 0; i < n; ++i) {
        const int j = 2 * n - i;
        if (i < n - 1) result.triangles.push_back({i, i + 1, j - 1});
        if (i > 0) result.triangles.push_back({i, j - 1, j});
    }
    return result;
}

Patch quadrilateral(const std::vector<Curve>& sides) {
    const int nu = divisions(sides[0], sides[2], 18);
    const int nv = divisions(sides[1], sides[3], 18);
    const auto bottom = resample(sides[0], nu), right = resample(sides[1], nv);
    const auto top = resample(sides[2], nu), left = resample(sides[3], nv);
    Patch result;
    result.nodes.reserve((nu + 1) * (nv + 1));
    result.triangles.reserve(2 * nu * nv);
    for (int j = 0; j <= nv; ++j) {
        const double v = double(j) / nv;
        const auto p = bottom.front() * (1 - v) + top.back() * v;
        const auto q = bottom.back() * (1 - v) + top.front() * v;
        for (int i = 0; i <= nu; ++i) {
            const double u = double(i) / nu;
            const auto bilinear = p * (1 - u) + q * u;
            const int a = static_cast<int>(result.nodes.size()), b = a + nu + 1;
            result.nodes.push_back(bottom[i] * (1 - v) + top[nu - i] * v +
                                   left[nv - j] * (1 - u) + right[j] * u - bilinear);
            if (i < nu && j < nv) {
                result.triangles.push_back({a, a + 1, b + 1});
                result.triangles.push_back({a, b + 1, b});
            }
        }
    }
    return result;
}

Patch triangle(const std::vector<Curve>& sides) {
    const int n = std::max(divisions(sides[0], sides[1], 14), divisions(sides[1], sides[2], 14));
    const auto ab = resample(sides[0], n), bc = resample(sides[1], n), ca = resample(sides[2], n);
    // Project barycentric coordinates onto each opposite edge. The three
    // weights sum to two, so subtract one copy of the linear corner blend.
    auto edge = [n](const Curve& samples, int a, int b) {
        if (!a && !b) return Vec3{};
        const double t = double(n * b) / (a + b);
        const auto i = std::min(static_cast<int>(t), n - 1);
        return (samples[i] * (i + 1 - t) + samples[i + 1] * (t - i)) * (a + b);
    };
    Patch result;
    result.nodes.reserve((n + 1) * (n + 2) / 2);
    result.triangles.reserve(n * n);
    for (int c = 0; c <= n; ++c) {
        for (int b = 0; b <= n - c; ++b) {
            const int a = n - b - c;
            const auto linear = ab.front() * a + bc.front() * b + ca.front() * c;
            const int i = static_cast<int>(result.nodes.size()), j = i + n - c + 1;
            result.nodes.push_back((edge(ab, a, b) + edge(bc, b, c) + edge(ca, c, a) - linear) / n);
            if (a > 0) result.triangles.push_back({i, i + 1, j});
            if (a > 1) result.triangles.push_back({i + 1, j + 1, j});
        }
    }
    return result;
}

bool simpleProjection(const Polygon& xy, const std::atomic<bool>* flag) {
    for (std::size_t i = 0; i < xy.size(); ++i) {
        if (cancelled(flag)) return false;
        const auto a = xy[i], b = xy[(i + 1) % xy.size()];
        if ((b - a).lengthSq() < 1e-16) return false;
        for (std::size_t j = i + 2; j < xy.size(); ++j) {
            if (i == 0 && j + 1 == xy.size()) continue;
            if (crosses(a, b, xy[j], xy[(j + 1) % xy.size()])) return false;
        }
    }
    return true;
}

Patch polygon(const std::vector<Curve>& sides, const std::atomic<bool>* flag) {
    // Keep the crossing test and height interpolation bounded on dense polylines.
    std::size_t count = 0;
    for (const auto& side : sides) count += side.size() - 1;
    constexpr std::size_t maxPoints = 2048;
    Curve rim;
    rim.reserve(std::min(maxPoints, count));
    for (const auto& side : sides) {
        if (count <= maxPoints) {
            rim.insert(rim.end(), side.begin(), side.end() - 1);
        } else {
            const auto n = 1 + (side.size() - 1) * (maxPoints - sides.size()) / count;
            const auto samples = resample(side, static_cast<int>(n));
            rim.insert(rim.end(), samples.begin(), samples.end() - 1);
        }
    }
    const Vec3 center = std::accumulate(rim.begin(), rim.end(), Vec3{}) / double(rim.size());
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    BoundingBox3D box;
    Vec3 area, prev = rim.back() - center;
    for (auto p : rim) {
        const Vec3 d = p - center;
        const Eigen::Vector3d v{d.x, d.y, d.z};
        covariance.noalias() += v * v.transpose();
        area = area + prev.cross(d);
        prev = d;
        box.expand(p);
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(covariance);
    if (eig.info() == Eigen::Success) {
        const auto axis = eig.eigenvectors().col(0);
        const Vec3 n{axis.x(), axis.y(), axis.z()};
        const Plane plane(center, n.dot(area) < 0 ? -n : n);
        if (simpleProjection(plane.project(rim), flag)) {
            auto patch = triangulate(plane, rim, {}, box.diagonal() > 25.0, flag);
            if (!patch.triangles.empty()) return patch;
        }
    }
    if (cancelled(flag)) return {};
    Patch fan;
    const int end = static_cast<int>(rim.size());
    fan.nodes = std::move(rim);
    fan.nodes.push_back(center);
    fan.triangles.reserve(end);
    for (int i = 0; i < end; ++i) fan.triangles.push_back({i, (i + 1) % end, end});
    return fan;
}

} // namespace

Patch cyclePatch(const std::vector<Curve>& sides, const std::atomic<bool>* flag) {
    if (cancelled(flag) || sides.size() < 2 || sides.size() > 24) return {};
    for (const auto& side : sides)
        if (side.size() < 2) return {};
    switch (sides.size()) {
    case 2: return strip(sides[0], sides[1]);
    case 3: return triangle(sides);
    case 4: return quadrilateral(sides);
    default: return polygon(sides, flag);
    }
}

} // namespace ugnx::creo_detail::cgf
