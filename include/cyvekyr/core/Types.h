#pragma once

// CyVekyr core types: fixed-width integers, float/double vectors, Large World Coordinates
// (WorldPos = double3 + SectorCoord), identifiers and locomotion domains.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>

namespace cyvekyr {

using u8 = std::uint8_t;
using u16 = std::uint16_t;
using u32 = std::uint32_t;
using u64 = std::uint64_t;
using i8 = std::int8_t;
using i16 = std::int16_t;
using i32 = std::int32_t;
using i64 = std::int64_t;

// ---------------------------------------------------------------------------------------------
// Float vectors (local / relative space, SIMD friendly)
// ---------------------------------------------------------------------------------------------
struct Vec2 {
    float x = 0.0f;
    float y = 0.0f;
    constexpr Vec2() = default;
    constexpr Vec2(float x_, float y_) : x(x_), y(y_) {}
    constexpr Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    constexpr Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    constexpr Vec2 operator*(float s) const { return {x * s, y * s}; }
    constexpr Vec2 operator-() const { return {-x, -y}; }
};

struct Vec3 {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    constexpr Vec3() = default;
    constexpr Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
    constexpr Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    constexpr Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    constexpr Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
    constexpr Vec3 operator/(float s) const { return {x / s, y / s, z / s}; }
    constexpr Vec3 operator-() const { return {-x, -y, -z}; }
    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    Vec3& operator*=(float s) { x *= s; y *= s; z *= s; return *this; }
    constexpr bool operator==(const Vec3& o) const { return x == o.x && y == o.y && z == o.z; }
};

[[nodiscard]] constexpr float dot(const Vec3& a, const Vec3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
[[nodiscard]] constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
[[nodiscard]] constexpr float lengthSq(const Vec3& v) { return dot(v, v); }
[[nodiscard]] inline float length(const Vec3& v) { return std::sqrt(lengthSq(v)); }
[[nodiscard]] inline Vec3 normalizeOr(const Vec3& v, const Vec3& fallback) {
    const float l = length(v);
    return l > 1e-12f ? v / l : fallback;
}

// ---------------------------------------------------------------------------------------------
// Double vectors (Large World Coordinates)
// ---------------------------------------------------------------------------------------------
struct double3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    constexpr double3() = default;
    constexpr double3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
    constexpr double3 operator+(const double3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    constexpr double3 operator-(const double3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    constexpr double3 operator*(double s) const { return {x * s, y * s, z * s}; }
    constexpr double3 operator/(double s) const { return {x / s, y / s, z / s}; }
    constexpr double3 operator-() const { return {-x, -y, -z}; }
    double3& operator+=(const double3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    double3& operator-=(const double3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    double3& operator*=(double s) { x *= s; y *= s; z *= s; return *this; }
    constexpr bool operator==(const double3& o) const { return x == o.x && y == o.y && z == o.z; }
    constexpr bool operator!=(const double3& o) const { return !(*this == o); }
    constexpr double operator[](int i) const { return i == 0 ? x : (i == 1 ? y : z); }
};

using WorldPos = double3; ///< Absolute LWC position (metres, double precision).
using Vec3d = double3;

[[nodiscard]] constexpr double dot(const double3& a, const double3& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
[[nodiscard]] constexpr double3 cross(const double3& a, const double3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
[[nodiscard]] constexpr double lengthSq(const double3& v) { return dot(v, v); }
[[nodiscard]] inline double length(const double3& v) { return std::sqrt(lengthSq(v)); }
[[nodiscard]] inline double distance(const double3& a, const double3& b) { return length(a - b); }
[[nodiscard]] inline double3 normalizeOr(const double3& v, const double3& fallback) {
    const double l = length(v);
    return l > 1e-300 ? v / l : fallback;
}
[[nodiscard]] inline double3 normalize(const double3& v) { return normalizeOr(v, double3{0.0, 1.0, 0.0}); }
[[nodiscard]] constexpr double3 lerp(const double3& a, const double3& b, double t) { return a + (b - a) * t; }
[[nodiscard]] constexpr double3 minPerAxis(const double3& a, const double3& b) {
    return {a.x < b.x ? a.x : b.x, a.y < b.y ? a.y : b.y, a.z < b.z ? a.z : b.z};
}
[[nodiscard]] constexpr double3 maxPerAxis(const double3& a, const double3& b) {
    return {a.x > b.x ? a.x : b.x, a.y > b.y ? a.y : b.y, a.z > b.z ? a.z : b.z};
}
[[nodiscard]] constexpr Vec3 toFloat(const double3& v) {
    return {static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)};
}
[[nodiscard]] constexpr double3 toDouble(const Vec3& v) { return {v.x, v.y, v.z}; }

/// Axis-aligned bounding box in LWC.
struct Aabb3d {
    double3 min{std::numeric_limits<double>::max(), std::numeric_limits<double>::max(),
                std::numeric_limits<double>::max()};
    double3 max{-std::numeric_limits<double>::max(), -std::numeric_limits<double>::max(),
                -std::numeric_limits<double>::max()};

    [[nodiscard]] static constexpr Aabb3d fromMinMax(const double3& mn, const double3& mx) {
        Aabb3d b;
        b.min = mn;
        b.max = mx;
        return b;
    }
    [[nodiscard]] static constexpr Aabb3d fromCenterHalf(const double3& c, const double3& h) {
        return fromMinMax(c - h, c + h);
    }
    [[nodiscard]] constexpr bool valid() const { return min.x <= max.x && min.y <= max.y && min.z <= max.z; }
    constexpr void expand(const double3& p) {
        min = minPerAxis(min, p);
        max = maxPerAxis(max, p);
    }
    constexpr void expand(const Aabb3d& o) {
        min = minPerAxis(min, o.min);
        max = maxPerAxis(max, o.max);
    }
    [[nodiscard]] constexpr Aabb3d inflated(double m) const {
        return fromMinMax(min - double3{m, m, m}, max + double3{m, m, m});
    }
    [[nodiscard]] constexpr bool overlaps(const Aabb3d& o) const {
        return min.x <= o.max.x && max.x >= o.min.x && min.y <= o.max.y && max.y >= o.min.y &&
               min.z <= o.max.z && max.z >= o.min.z;
    }
    [[nodiscard]] constexpr bool contains(const double3& p) const {
        return p.x >= min.x && p.x <= max.x && p.y >= min.y && p.y <= max.y && p.z >= min.z && p.z <= max.z;
    }
    [[nodiscard]] constexpr double3 center() const { return (min + max) * 0.5; }
    [[nodiscard]] constexpr double3 extents() const { return (max - min) * 0.5; }
};

/// Unit quaternion (double precision) used for moving frames.
struct Quatd {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    [[nodiscard]] static Quatd fromAxisAngle(const double3& axis, double radians) {
        const double3 a = normalize(axis);
        const double s = std::sin(radians * 0.5);
        return {std::cos(radians * 0.5), a.x * s, a.y * s, a.z * s};
    }
    [[nodiscard]] constexpr Quatd conjugate() const { return {w, -x, -y, -z}; }
    [[nodiscard]] constexpr Quatd operator*(const Quatd& q) const {
        return {w * q.w - x * q.x - y * q.y - z * q.z, w * q.x + x * q.w + y * q.z - z * q.y,
                w * q.y - x * q.z + y * q.w + z * q.x, w * q.z + x * q.y - y * q.x + z * q.w};
    }
    [[nodiscard]] constexpr double3 rotate(const double3& v) const {
        const double3 u{x, y, z};
        const double3 t = cross(u, v) * 2.0;
        return v + t * w + cross(u, t);
    }
    [[nodiscard]] Quatd normalized() const {
        const double l = std::sqrt(w * w + x * x + y * y + z * z);
        return l > 0.0 ? Quatd{w / l, x / l, y / l, z / l} : Quatd{};
    }
};

// ---------------------------------------------------------------------------------------------
// Sector coordinates: integer sector + float local offset (exact LWC beyond 10^8 km)
// ---------------------------------------------------------------------------------------------
inline constexpr double kSectorSize = 4096.0;

struct SectorCoord {
    i64 sx = 0;
    i64 sy = 0;
    i64 sz = 0;
    Vec3 local{}; ///< Offset inside the sector, in [0, kSectorSize).

    [[nodiscard]] static SectorCoord fromWorld(const WorldPos& p) {
        SectorCoord s;
        const double fx = std::floor(p.x / kSectorSize);
        const double fy = std::floor(p.y / kSectorSize);
        const double fz = std::floor(p.z / kSectorSize);
        s.sx = static_cast<i64>(fx);
        s.sy = static_cast<i64>(fy);
        s.sz = static_cast<i64>(fz);
        s.local = Vec3{static_cast<float>(p.x - fx * kSectorSize), static_cast<float>(p.y - fy * kSectorSize),
                       static_cast<float>(p.z - fz * kSectorSize)};
        return s;
    }
    [[nodiscard]] WorldPos toWorld() const {
        return {static_cast<double>(sx) * kSectorSize + static_cast<double>(local.x),
                static_cast<double>(sy) * kSectorSize + static_cast<double>(local.y),
                static_cast<double>(sz) * kSectorSize + static_cast<double>(local.z)};
    }
    constexpr bool operator==(const SectorCoord& o) const {
        return sx == o.sx && sy == o.sy && sz == o.sz && local == o.local;
    }
};

/// Exact relative offset `to - from` (integer sector delta first, then local delta).
[[nodiscard]] inline double3 sectorDelta(const SectorCoord& from, const SectorCoord& to) {
    return {static_cast<double>(to.sx - from.sx) * kSectorSize + (static_cast<double>(to.local.x) - from.local.x),
            static_cast<double>(to.sy - from.sy) * kSectorSize + (static_cast<double>(to.local.y) - from.local.y),
            static_cast<double>(to.sz - from.sz) * kSectorSize + (static_cast<double>(to.local.z) - from.local.z)};
}

// ---------------------------------------------------------------------------------------------
// Domains & identifiers
// ---------------------------------------------------------------------------------------------
enum class LocomotionDomain : u8 {
    Ground = 0,       ///< Tiled 2.5D NavMesh with uniform or radial (planetary) gravity.
    Surface = 1,      ///< Omni-surface graph: walls, ceilings, hulls, spheres.
    Volumetric3D = 2, ///< Sparse voxel octree for flight / space / underwater.
};
inline constexpr u32 kLocomotionDomainCount = 3;

[[nodiscard]] constexpr const char* toString(LocomotionDomain d) {
    switch (d) {
    case LocomotionDomain::Ground: return "Ground";
    case LocomotionDomain::Surface: return "Surface";
    case LocomotionDomain::Volumetric3D: return "Volumetric3D";
    }
    return "Unknown";
}

struct AgentId {
    u32 value = 0xFFFFFFFFu;
    [[nodiscard]] constexpr bool valid() const { return value != 0xFFFFFFFFu; }
    constexpr bool operator==(const AgentId& o) const { return value == o.value; }
};

using ObstacleId = u32;
inline constexpr ObstacleId kNoObstacle = 0;
using PathRequestId = u32;
inline constexpr PathRequestId kInvalidPathRequest = 0;

/// Identifies a tile / chunk / SVO macro-tile in any domain. `level` = resolution LOD (0 = finest).
struct TileKey {
    i32 x = 0;
    i32 y = 0;
    i32 z = 0;
    u8 face = 0;  ///< Cube-sphere face for planetary ground tiles (0 otherwise).
    u8 level = 0; ///< Resolution level (cell size * 2^level, SVO depth - level).
    u16 reserved = 0;

    [[nodiscard]] constexpr TileKey withLevel(u8 l) const {
        TileKey k = *this;
        k.level = l;
        return k;
    }
    constexpr bool operator==(const TileKey& o) const {
        return x == o.x && y == o.y && z == o.z && face == o.face && level == o.level;
    }
    constexpr bool operator!=(const TileKey& o) const { return !(*this == o); }
    constexpr bool operator<(const TileKey& o) const {
        if (level != o.level) return level < o.level;
        if (face != o.face) return face < o.face;
        if (y != o.y) return y < o.y;
        if (z != o.z) return z < o.z;
        return x < o.x;
    }
    [[nodiscard]] constexpr bool samePlace(const TileKey& o) const {
        return x == o.x && y == o.y && z == o.z && face == o.face;
    }
};

struct TileKeyHash {
    std::size_t operator()(const TileKey& k) const noexcept {
        u64 h = 14695981039346656037ull;
        const u64 parts[4] = {static_cast<u64>(static_cast<u32>(k.x)), static_cast<u64>(static_cast<u32>(k.y)),
                              static_cast<u64>(static_cast<u32>(k.z)),
                              (static_cast<u64>(k.face) << 8) | static_cast<u64>(k.level)};
        for (u64 p : parts) {
            h ^= p;
            h *= 1099511628211ull;
            h ^= h >> 29;
        }
        return static_cast<std::size_t>(h);
    }
};

inline constexpr u32 kUnknownIsland = 0xFFFFFFFFu;

/// Node of the macro (HPA*) graph: a connected island inside a tile, or the optimistic
/// "unknown" node of an unbuilt / unexplored tile (island == kUnknownIsland).
struct MacroNodeId {
    TileKey tile{};
    u32 island = kUnknownIsland;
    constexpr bool operator==(const MacroNodeId& o) const { return tile == o.tile && island == o.island; }
    constexpr bool operator!=(const MacroNodeId& o) const { return !(*this == o); }
    constexpr bool operator<(const MacroNodeId& o) const {
        if (tile != o.tile) return tile < o.tile;
        return island < o.island;
    }
    [[nodiscard]] constexpr bool isUnknown() const { return island == kUnknownIsland; }
};

struct MacroNodeIdHash {
    std::size_t operator()(const MacroNodeId& n) const noexcept {
        return TileKeyHash{}(n.tile) ^ (static_cast<std::size_t>(n.island) * 0x9E3779B97F4A7C15ull);
    }
};

inline constexpr u32 kInvalidFineNode = 0xFFFFFFFFu;

/// Fine graph node: polygon (Ground), face (Surface) or free leaf (Volumetric3D) of a built tile.
struct FineNodeRef {
    TileKey tile{};
    u32 node = kInvalidFineNode;
    [[nodiscard]] constexpr bool valid() const { return node != kInvalidFineNode; }
    constexpr bool operator==(const FineNodeRef& o) const { return node == o.node && tile == o.tile; }
    constexpr bool operator!=(const FineNodeRef& o) const { return !(*this == o); }
    constexpr bool operator<(const FineNodeRef& o) const {
        if (tile != o.tile) return tile < o.tile;
        return node < o.node;
    }
};

struct FineNodeRefHash {
    std::size_t operator()(const FineNodeRef& n) const noexcept {
        return TileKeyHash{}(n.tile) ^ (static_cast<std::size_t>(n.node) * 0x9E3779B97F4A7C15ull);
    }
};

/// Memory / exploration cell: a sub-division of a level-0 tile (4x4 in 2.5D, 4x4x4 in 3D).
struct MemoryCellKey {
    TileKey tile{}; ///< Always level 0.
    u8 sub = 0;
    constexpr bool operator==(const MemoryCellKey& o) const { return tile == o.tile && sub == o.sub; }
    constexpr bool operator<(const MemoryCellKey& o) const {
        if (tile != o.tile) return tile < o.tile;
        return sub < o.sub;
    }
};

struct MemoryCellKeyHash {
    std::size_t operator()(const MemoryCellKey& k) const noexcept {
        return TileKeyHash{}(k.tile) * 31u + k.sub;
    }
};

inline constexpr double kPi = 3.14159265358979323846;
[[nodiscard]] constexpr double degToRad(double d) { return d * (kPi / 180.0); }
[[nodiscard]] constexpr double radToDeg(double r) { return r * (180.0 / kPi); }

} // namespace cyvekyr
