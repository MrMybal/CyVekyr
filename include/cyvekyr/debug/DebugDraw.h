#pragma once

// Renderer-agnostic debug draw interface. NavWorld::debugDraw() emits tiles, surface faces,
// SVO leaves, flow fields, paths and agent memory through it.

#include "cyvekyr/core/Types.h"

namespace cyvekyr {

enum DebugDrawFlags : cysokl::u32 {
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
[[nodiscard]] constexpr cysokl::u32 debugColor(cysokl::u8 r, cysokl::u8 g, cysokl::u8 b, cysokl::u8 a = 255) {
    return (static_cast<cysokl::u32>(r) << 24) | (static_cast<cysokl::u32>(g) << 16) | (static_cast<cysokl::u32>(b) << 8) | a;
}

class IDebugDraw {
public:
    virtual ~IDebugDraw() = default;
    virtual void line(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b, cysokl::u32 rgba) = 0;
    virtual void point(const cyskalyr::DVec3& p, float size, cysokl::u32 rgba) { line(p, p, rgba); (void)size; }
    virtual void triangle(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b, const cyskalyr::DVec3& c, cysokl::u32 rgba) {
        line(a, b, rgba);
        line(b, c, rgba);
        line(c, a, rgba);
    }
    virtual void box(const cyskalyr::DAabb& b, cysokl::u32 rgba);
};

/// Counts primitives (handy for tests and headless tools).
class CountingDebugDraw final : public IDebugDraw {
public:
    void line(const cyskalyr::DVec3&, const cyskalyr::DVec3&, cysokl::u32) override { ++lines; }
    void point(const cyskalyr::DVec3&, float, cysokl::u32) override { ++points; }
    void triangle(const cyskalyr::DVec3&, const cyskalyr::DVec3&, const cyskalyr::DVec3&, cysokl::u32) override { ++triangles; }
    cysokl::u64 lines = 0;
    cysokl::u64 points = 0;
    cysokl::u64 triangles = 0;
};

inline void IDebugDraw::box(const cyskalyr::DAabb& b, cysokl::u32 rgba) {
    const cyskalyr::DVec3 c[8] = {{b.lower.x, b.lower.y, b.lower.z}, {b.upper.x, b.lower.y, b.lower.z}, {b.upper.x, b.upper.y, b.lower.z},
                          {b.lower.x, b.upper.y, b.lower.z}, {b.lower.x, b.lower.y, b.upper.z}, {b.upper.x, b.lower.y, b.upper.z},
                          {b.upper.x, b.upper.y, b.upper.z}, {b.lower.x, b.upper.y, b.upper.z}};
    const int e[12][2] = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    for (const auto& ed : e) line(c[ed[0]], c[ed[1]], rgba);
}

} // namespace cyvekyr
