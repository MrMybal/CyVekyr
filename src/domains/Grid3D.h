#pragma once

// Shared helpers for 3D chunk tilings (Surface chunks, SVO macro-tiles) and 4x4x4 memory cells.

#include "cyvekyr/core/Types.h"

#include <cyskalyr/core/Math.h>
#include <cstdlib>
#include <vector>

using cysokl::u8;
using cysokl::i32;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

namespace cyvekyr::grid3d {

[[nodiscard]] inline TileKey tileAt(const DVec3& origin, double size, const DVec3& p, u8 level) {
    TileKey k;
    k.x = cyskalyr::floorToInt((p.x - origin.x) / size);
    k.y = cyskalyr::floorToInt((p.y - origin.y) / size);
    k.z = cyskalyr::floorToInt((p.z - origin.z) / size);
    k.level = level;
    return k;
}

[[nodiscard]] inline DAabb tileBounds(const DVec3& origin, double size, const TileKey& k) {
    const DVec3 mn{origin.x + k.x * size, origin.y + k.y * size, origin.z + k.z * size};
    return DAabb(mn, mn + DVec3{size, size, size});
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

[[nodiscard]] inline MemoryCellKey memoryCellAt(const DVec3& origin, double size, const DVec3& p) {
    MemoryCellKey m;
    m.tile = tileAt(origin, size, p, 0);
    const DAabb b = tileBounds(origin, size, m.tile);
    const double q = size / 4.0;
    auto idx = [&](double v, double mn) {
        const int i = cyskalyr::floorToInt((v - mn) / q);
        return i < 0 ? 0 : (i > 3 ? 3 : i);
    };
    m.sub = static_cast<u8>(idx(p.x, b.lower.x) + 4 * idx(p.y, b.lower.y) + 16 * idx(p.z, b.lower.z));
    return m;
}

[[nodiscard]] inline DAabb memoryCellBounds(const DVec3& origin, double size, const MemoryCellKey& c) {
    const DAabb b = tileBounds(origin, size, c.tile);
    const double q = size / 4.0;
    const DVec3 mn{b.lower.x + (c.sub % 4) * q, b.lower.y + ((c.sub / 4) % 4) * q, b.lower.z + (c.sub / 16) * q};
    return DAabb(mn, mn + DVec3{q, q, q});
}

inline void memoryNeighbors(const DVec3& origin, double size, const MemoryCellKey& c, std::vector<MemoryCellKey>& out) {
    const DAabb b = memoryCellBounds(origin, size, c);
    const DVec3 ctr = b.center();
    const double q = size / 4.0;
    const DVec3 off[6] = {{q, 0, 0}, {-q, 0, 0}, {0, q, 0}, {0, -q, 0}, {0, 0, q}, {0, 0, -q}};
    for (const auto& o : off) out.push_back(memoryCellAt(origin, size, ctr + o));
}

} // namespace cyvekyr::grid3d
