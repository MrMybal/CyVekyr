#pragma once

// Shared helpers for 3D chunk tilings (Surface chunks, SVO macro-tiles) and 4x4x4 memory cells.

#include "cyvekyr/core/Types.h"

#include <cmath>
#include <vector>

namespace cyvekyr::grid3d {

[[nodiscard]] inline TileKey tileAt(const WorldPos& origin, double size, const WorldPos& p, u8 level) {
    TileKey k;
    k.x = static_cast<i32>(std::floor((p.x - origin.x) / size));
    k.y = static_cast<i32>(std::floor((p.y - origin.y) / size));
    k.z = static_cast<i32>(std::floor((p.z - origin.z) / size));
    k.level = level;
    return k;
}

[[nodiscard]] inline Aabb3d tileBounds(const WorldPos& origin, double size, const TileKey& k) {
    const double3 mn{origin.x + k.x * size, origin.y + k.y * size, origin.z + k.z * size};
    return Aabb3d::fromMinMax(mn, mn + double3{size, size, size});
}

inline void neighbors(const TileKey& k, bool full26, std::vector<TileKey>& out) {
    for (int dz = -1; dz <= 1; ++dz) {
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                const int manhattan = std::abs(dx) + std::abs(dy) + std::abs(dz);
                if (manhattan == 0 || (!full26 && manhattan != 1)) continue;
                TileKey n = k;
                n.x += dx;
                n.y += dy;
                n.z += dz;
                out.push_back(n);
            }
        }
    }
}

[[nodiscard]] inline MemoryCellKey memoryCellAt(const WorldPos& origin, double size, const WorldPos& p) {
    MemoryCellKey m;
    m.tile = tileAt(origin, size, p, 0);
    const Aabb3d b = tileBounds(origin, size, m.tile);
    const double q = size / 4.0;
    auto idx = [&](double v, double mn) {
        const int i = static_cast<int>(std::floor((v - mn) / q));
        return i < 0 ? 0 : (i > 3 ? 3 : i);
    };
    m.sub = static_cast<u8>(idx(p.x, b.min.x) + 4 * idx(p.y, b.min.y) + 16 * idx(p.z, b.min.z));
    return m;
}

[[nodiscard]] inline Aabb3d memoryCellBounds(const WorldPos& origin, double size, const MemoryCellKey& c) {
    const Aabb3d b = tileBounds(origin, size, c.tile);
    const double q = size / 4.0;
    const double3 mn{b.min.x + (c.sub % 4) * q, b.min.y + ((c.sub / 4) % 4) * q, b.min.z + (c.sub / 16) * q};
    return Aabb3d::fromMinMax(mn, mn + double3{q, q, q});
}

inline void memoryNeighbors(const WorldPos& origin, double size, const MemoryCellKey& c, std::vector<MemoryCellKey>& out) {
    const Aabb3d b = memoryCellBounds(origin, size, c);
    const double3 ctr = b.center();
    const double q = size / 4.0;
    const double3 off[6] = {{q, 0, 0}, {-q, 0, 0}, {0, q, 0}, {0, -q, 0}, {0, 0, q}, {0, 0, -q}};
    for (const auto& o : off) out.push_back(memoryCellAt(origin, size, ctr + o));
}

} // namespace cyvekyr::grid3d
