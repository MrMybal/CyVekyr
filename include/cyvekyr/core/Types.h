#pragma once

// CyVekyr core types: identifiers, tiles and locomotion domains. Vectors, boxes and the base
// integers are CySkalyr's and CySokl's (cyskalyr::DVec3 for world positions, cyskalyr::DAabb,
// cyskalyr::DQuat, cyskalyr::Vec3, cysokl::u32...), written in full in the public API.

#include <cysokl/types/Primitives.h>
#include <cyskalyr/geom/Aabb.h>
#include <cyskalyr/linear/Quat.h>
#include <cyskalyr/linear/Vec2.h>
#include <cyskalyr/linear/Vec3.h>

#include <cstddef>
#include <cstdint>
#include <functional>

namespace cyvekyr {

// ---------------------------------------------------------------------------------------------
// Domains & identifiers
// ---------------------------------------------------------------------------------------------
enum class LocomotionDomain : cysokl::u8 {
    Ground = 0,       ///< Tiled 2.5D NavMesh with uniform or radial (planetary) gravity.
    Surface = 1,      ///< Omni-surface graph: walls, ceilings, hulls, spheres.
    Volumetric3D = 2, ///< Sparse voxel octree for flight / space / underwater.
};
inline constexpr cysokl::u32 kLocomotionDomainCount = 3;

[[nodiscard]] constexpr const char* toString(LocomotionDomain d) {
    switch (d) {
    case LocomotionDomain::Ground: return "Ground";
    case LocomotionDomain::Surface: return "Surface";
    case LocomotionDomain::Volumetric3D: return "Volumetric3D";
    }
    return "Unknown";
}

struct AgentId {
    cysokl::u32 value = 0xFFFFFFFFu; ///< Index in AgentStorage, used again once the agent is removed.
    cysokl::u32 generation = 0;      ///< Tells the agents of an index apart. 0: whichever is there.
    [[nodiscard]] constexpr bool valid() const { return value != 0xFFFFFFFFu; }
    constexpr bool operator==(const AgentId& o) const = default;
};

/// Not an index: see DynamicObstacleSet::add().
using ObstacleId = cysokl::u32;
inline constexpr ObstacleId kNoObstacle = 0;
using PathRequestId = cysokl::u32;
inline constexpr PathRequestId kInvalidPathRequest = 0;

/// Identifies a tile / chunk / SVO macro-tile in any domain. `level` = resolution LOD (0 = finest).
struct TileKey {
    cysokl::i32 x = 0;
    cysokl::i32 y = 0;
    cysokl::i32 z = 0;
    cysokl::u8 face = 0;  ///< Cube-sphere face for planetary ground tiles (0 otherwise).
    cysokl::u8 level = 0; ///< Resolution level (cell size * 2^level, SVO depth - level).
    cysokl::u16 reserved = 0;

    [[nodiscard]] constexpr TileKey withLevel(cysokl::u8 l) const {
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
        cysokl::u64 h = 14695981039346656037ull;
        const cysokl::u64 parts[4] = {static_cast<cysokl::u64>(static_cast<cysokl::u32>(k.x)), static_cast<cysokl::u64>(static_cast<cysokl::u32>(k.y)),
                              static_cast<cysokl::u64>(static_cast<cysokl::u32>(k.z)),
                              (static_cast<cysokl::u64>(k.face) << 8) | static_cast<cysokl::u64>(k.level)};
        for (cysokl::u64 p : parts) {
            h ^= p;
            h *= 1099511628211ull;
            h ^= h >> 29;
        }
        return static_cast<std::size_t>(h);
    }
};

inline constexpr cysokl::u32 kUnknownIsland = 0xFFFFFFFFu;

/// Node of the macro (HPA*) graph: a connected island inside a tile, or the optimistic
/// "unknown" node of an unbuilt / unexplored tile (island == kUnknownIsland).
struct MacroNodeId {
    TileKey tile{};
    cysokl::u32 island = kUnknownIsland;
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

inline constexpr cysokl::u32 kInvalidFineNode = 0xFFFFFFFFu;

/// Fine graph node: polygon (Ground), face (Surface) or free leaf (Volumetric3D) of a built tile.
struct FineNodeRef {
    TileKey tile{};
    cysokl::u32 node = kInvalidFineNode;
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
    cysokl::u8 sub = 0;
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

} // namespace cyvekyr
