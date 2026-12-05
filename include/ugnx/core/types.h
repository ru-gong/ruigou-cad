#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace ugnx {

using SafeTag = std::uint64_t;
constexpr SafeTag kNullTag = 0;

// Mirrors NX UF_0x10dc6x error code taxonomy from nx-research/09-pipelines/uf-modl-baseline.md
enum class ErrorCode : std::uint32_t {
    Ok = 0,
    NotInitialized = 0x10dc68,
    InvalidInput = 0x10dc6c,
    InvalidOutput = 0x10dc6d,
    NoWorkPart = 0x10dc74,
    DegenerateGeometry = 0x10dc80,
    BooleanFailed = 0x10dc81,
    FilletFailed = 0x10dc82,
    ShellFailed = 0x10dc83,
    SketchOverConstrained = 0x10dc90,
    SketchSolverDiverged = 0x10dc91,
    ExpressionCycle = 0x10dca0,
    ExpressionSyntax = 0x10dca1,
    AssemblyConflict = 0x10dcb0,
    IoError = 0x10dcc0,
    UnsupportedOperation = 0x10dcd0,
};

template <typename T>
struct Result {
    ErrorCode code = ErrorCode::Ok;
    std::string message;
    std::optional<T> value;

    [[nodiscard]] bool ok() const noexcept { return code == ErrorCode::Ok && value.has_value(); }

    static Result<T> success(T val, std::string msg = {}) {
        return Result<T>{ErrorCode::Ok, std::move(msg), std::move(val)};
    }
    static Result<T> failure(ErrorCode err, std::string msg) {
        return Result<T>{err, std::move(msg), std::nullopt};
    }
};

enum class UnitSystem {
    MillimeterGramSecond, // mm, kg/g, s, deg (Standard Metric Mechanical)
    InchPoundSecond,      // in, lbm, s, deg
};

struct Vec2 {
    double x = 0.0;
    double y = 0.0;

    constexpr Vec2() = default;
    constexpr Vec2(double x_, double y_) : x(x_), y(y_) {}

    Vec2 operator+(const Vec2& o) const noexcept { return {x + o.x, y + o.y}; }
    Vec2 operator-(const Vec2& o) const noexcept { return {x - o.x, y - o.y}; }
    constexpr Vec2 operator-() const noexcept { return {-x, -y}; }
    Vec2 operator*(double s) const noexcept { return {x * s, y * s}; }
    Vec2 operator/(double s) const noexcept { return {x / s, y / s}; }

    [[nodiscard]] double dot(const Vec2& o) const noexcept { return x * o.x + y * o.y; }
    [[nodiscard]] double cross(const Vec2& o) const noexcept { return x * o.y - y * o.x; }
    [[nodiscard]] double lengthSq() const noexcept { return x * x + y * y; }
    [[nodiscard]] double length() const noexcept { return std::sqrt(lengthSq()); }
    [[nodiscard]] Vec2 normalized() const noexcept {
        const double len = length();
        return len > 1e-15 ? Vec2{x / len, y / len} : Vec2{1.0, 0.0};
    }
};

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Vec3() = default;
    constexpr Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& o) const noexcept { return {x + o.x, y + o.y, z + o.z}; }
    Vec3 operator-(const Vec3& o) const noexcept { return {x - o.x, y - o.y, z - o.z}; }
    Vec3 operator-() const noexcept { return {-x, -y, -z}; }
    Vec3 operator*(double s) const noexcept { return {x * s, y * s, z * s}; }
    Vec3 operator/(double s) const noexcept { return {x / s, y / s, z / s}; }

    [[nodiscard]] double dot(const Vec3& o) const noexcept { return x * o.x + y * o.y + z * o.z; }
    [[nodiscard]] Vec3 cross(const Vec3& o) const noexcept {
        return {
            y * o.z - z * o.y,
            z * o.x - x * o.z,
            x * o.y - y * o.x,
        };
    }
    [[nodiscard]] double lengthSq() const noexcept { return x * x + y * y + z * z; }
    [[nodiscard]] double length() const noexcept { return std::sqrt(lengthSq()); }
    [[nodiscard]] Vec3 normalized() const noexcept {
        const double len = length();
        return len > 1e-15 ? Vec3{x / len, y / len, z / len} : Vec3{0.0, 0.0, 1.0};
    }
};

struct ColorRgba {
    float r = 0.72f;
    float g = 0.76f;
    float b = 0.80f;
    float a = 1.00f;

    constexpr ColorRgba() = default;
    constexpr ColorRgba(float r_, float g_, float b_, float a_ = 1.0f)
        : r(r_), g(g_), b(b_), a(a_) {}

    static constexpr ColorRgba fromRgb8(int r8, int g8, int b8, int a8 = 255) {
        return {r8 / 255.0f, g8 / 255.0f, b8 / 255.0f, a8 / 255.0f};
    }
};

struct BoundingBox3D {
    Vec3 minPt{1e30, 1e30, 1e30};
    Vec3 maxPt{-1e30, -1e30, -1e30};

    [[nodiscard]] bool valid() const noexcept {
        return minPt.x <= maxPt.x && minPt.y <= maxPt.y && minPt.z <= maxPt.z;
    }
    void expand(const Vec3& p) noexcept {
        if (p.x < minPt.x) minPt.x = p.x;
        if (p.y < minPt.y) minPt.y = p.y;
        if (p.z < minPt.z) minPt.z = p.z;
        if (p.x > maxPt.x) maxPt.x = p.x;
        if (p.y > maxPt.y) maxPt.y = p.y;
        if (p.z > maxPt.z) maxPt.z = p.z;
    }
    void expand(const BoundingBox3D& b) noexcept {
        if (!b.valid()) return;
        expand(b.minPt);
        expand(b.maxPt);
    }
    [[nodiscard]] Vec3 center() const noexcept {
        return valid() ? (minPt + maxPt) * 0.5 : Vec3{0.0, 0.0, 0.0};
    }
    [[nodiscard]] Vec3 size() const noexcept {
        return valid() ? (maxPt - minPt) : Vec3{0.0, 0.0, 0.0};
    }
    [[nodiscard]] double diagonal() const noexcept { return size().length(); }
};

// Orthonormal coordinate frame (Right-handed CSYS: origin + X, Y, Z axes)
struct CoordinateSystem {
    Vec3 origin{0.0, 0.0, 0.0};
    Vec3 xAxis{1.0, 0.0, 0.0};
    Vec3 yAxis{0.0, 1.0, 0.0};
    Vec3 zAxis{0.0, 0.0, 1.0};

    static CoordinateSystem worldXY() noexcept { return {}; }
    static CoordinateSystem worldYZ() noexcept {
        return {{0.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}};
    }
    static CoordinateSystem worldZX() noexcept {
        return {{0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}};
    }

    [[nodiscard]] Vec3 toWorld(const Vec2& uv, double w = 0.0) const noexcept {
        return origin + xAxis * uv.x + yAxis * uv.y + zAxis * w;
    }
    [[nodiscard]] Vec3 toWorld3(const Vec3& local) const noexcept {
        return origin + xAxis * local.x + yAxis * local.y + zAxis * local.z;
    }
    [[nodiscard]] Vec2 projectToUV(const Vec3& worldPt) const noexcept {
        const Vec3 d = worldPt - origin;
        return {d.dot(xAxis), d.dot(yAxis)};
    }
    [[nodiscard]] Vec3 toLocal3(const Vec3& worldPt) const noexcept {
        const Vec3 d = worldPt - origin;
        return {d.dot(xAxis), d.dot(yAxis), d.dot(zAxis)};
    }
};

// Rigid 3D transform (3x3 rotation rows + translation)
struct RigidTransform {
    std::array<double, 9> rot{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    Vec3 trans{0.0, 0.0, 0.0};

    static RigidTransform identity() noexcept { return {}; }
    static RigidTransform translation(const Vec3& t) noexcept {
        RigidTransform xf;
        xf.trans = t;
        return xf;
    }
    static RigidTransform axisAngle(const Vec3& origin, const Vec3& axisDir, double angleRad) noexcept;

    [[nodiscard]] Vec3 applyPoint(const Vec3& p) const noexcept {
        return {
            rot[0] * p.x + rot[1] * p.y + rot[2] * p.z + trans.x,
            rot[3] * p.x + rot[4] * p.y + rot[5] * p.z + trans.y,
            rot[6] * p.x + rot[7] * p.y + rot[8] * p.z + trans.z,
        };
    }
    [[nodiscard]] Vec3 applyVector(const Vec3& v) const noexcept {
        return {
            rot[0] * v.x + rot[1] * v.y + rot[2] * v.z,
            rot[3] * v.x + rot[4] * v.y + rot[5] * v.z,
            rot[6] * v.x + rot[7] * v.y + rot[8] * v.z,
        };
    }
    [[nodiscard]] RigidTransform compose(const RigidTransform& rhs) const noexcept;
    [[nodiscard]] RigidTransform inverse() const noexcept;
};

} // namespace ugnx
