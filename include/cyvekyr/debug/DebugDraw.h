#pragma once

// Renderer-agnostic debug draw interface. NavWorld::debugDraw() emits tiles, surface faces,
// SVO leaves, flow fields, paths and agent memory through it.

#include "cyvekyr/core/Types.h"

namespace cyvekyr {

enum DebugDrawFlags : u32 {
    DebugDraw_None = 0u,
    DebugDraw_GroundTiles = 1u << 0,
    DebugDraw_GroundPolys = 1u << 1,
    DebugDraw_SurfaceFaces = 1u << 2,
    DebugDraw_SvoLeaves = 1u << 3,
    DebugDraw_Obstacles = 1u << 4,
    DebugDraw_Paths = 1u << 5,
    DebugDraw_FlowFields = 1u << 6,
    DebugDraw_Agents = 1u << 7,
    DebugDraw_Memory = 1u << 8,
    DebugDraw_Lanes = 1u << 9,
    DebugDraw_All = 0xFFFFFFFFu,
};

/// RGBA8 packed colour helpers.
[[nodiscard]] constexpr u32 debugColor(u8 r, u8 g, u8 b, u8 a = 255) {
    return (static_cast<u32>(r) << 24) | (static_cast<u32>(g) << 16) | (static_cast<u32>(b) << 8) | a;
}

class IDebugDraw {
public:
    virtual ~IDebugDraw() = default;
    virtual void line(const WorldPos& a, const WorldPos& b, u32 rgba) = 0;
    virtual void point(const WorldPos& p, float size, u32 rgba) { line(p, p, rgba); (void)size; }
    virtual void triangle(const WorldPos& a, const WorldPos& b, const WorldPos& c, u32 rgba) {
        line(a, b, rgba);
        line(b, c, rgba);
        line(c, a, rgba);
    }
    virtual void box(const Aabb3d& b, u32 rgba);
};

/// Counts primitives (handy for tests and headless tools).
class CountingDebugDraw final : public IDebugDraw {
public:
    void line(const WorldPos&, const WorldPos&, u32) override { ++lines; }
    void point(const WorldPos&, float, u32) override { ++points; }
    void triangle(const WorldPos&, const WorldPos&, const WorldPos&, u32) override { ++triangles; }
    u64 lines = 0;
    u64 points = 0;
    u64 triangles = 0;
};

inline void IDebugDraw::box(const Aabb3d& b, u32 rgba) {
    const double3 c[8] = {{b.min.x, b.min.y, b.min.z}, {b.max.x, b.min.y, b.min.z}, {b.max.x, b.max.y, b.min.z},
                          {b.min.x, b.max.y, b.min.z}, {b.min.x, b.min.y, b.max.z}, {b.max.x, b.min.y, b.max.z},
                          {b.max.x, b.max.y, b.max.z}, {b.min.x, b.max.y, b.max.z}};
    const int e[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (const auto& ed : e) line(c[ed[0]], c[ed[1]], rgba);
}

} // namespace cyvekyr
