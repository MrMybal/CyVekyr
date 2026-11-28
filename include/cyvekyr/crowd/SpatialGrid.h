#pragma once

// Hashed uniform grid (SoA, counting sort) for O(1) neighbourhood queries.
// Build: parallel cell-key computation + stable serial counting sort (agents of a cell stay in
// index order => deterministic neighbour order for any thread count). No allocation after reserve.

#include "cyvekyr/core/FrameAllocator.h"
#include "cyvekyr/core/JobSystem.h"
#include "cyvekyr/core/Types.h"

#include <cmath>

namespace cyvekyr {

class SpatialGrid {
public:
    void reserve(u32 maxAgents) {
        u32 t = 1024;
        while (t < maxAgents * 2u) t <<= 1;
        tableSize_ = t;
        mask_ = t - 1;
        cellStart_.reserve(t + 1);
        (void)cellStart_.resize(t + 1);
        keys_.reserve(maxAgents);
        (void)keys_.resize(maxAgents);
        sorted_.reserve(maxAgents);
        (void)sorted_.resize(maxAgents);
    }

    [[nodiscard]] static i32 cellCoord(float v, float invCell) { return static_cast<i32>(std::floor(v * invCell)); }
    [[nodiscard]] u32 bucket(i32 cx, i32 cy, i32 cz) const {
        const u32 h = (static_cast<u32>(cx) * 73856093u) ^ (static_cast<u32>(cy) * 19349663u) ^ (static_cast<u32>(cz) * 83492791u);
        return h & mask_;
    }

    /// `include(i)` filters agents (inactive agents are skipped).
    template <typename IncludeFn>
    void build(const float* px, const float* py, const float* pz, u32 count, float cellSize, IJobSystem& jobs, IncludeFn&& include) {
        invCell_ = 1.0f / cellSize;
        u32* keys = keys_.data();
        jobs.parallelFor(count, 1024, [&](u32 b, u32 e, u32) {
            for (u32 i = b; i < e; ++i) {
                keys[i] = include(i) ? bucket(cellCoord(px[i], invCell_), cellCoord(py[i], invCell_), cellCoord(pz[i], invCell_))
                                     : 0xFFFFFFFFu;
            }
        });
        u32* start = cellStart_.data();
        for (u32 i = 0; i <= tableSize_; ++i) start[i] = 0;
        for (u32 i = 0; i < count; ++i) {
            if (keys[i] != 0xFFFFFFFFu) ++start[keys[i] + 1];
        }
        for (u32 i = 1; i <= tableSize_; ++i) start[i] += start[i - 1];
        // Stable scatter: reuse sorted_ as cursor-free fill using a second pass over start offsets.
        u32* sorted = sorted_.data();
        for (u32 i = 0; i < count; ++i) {
            const u32 k = keys[i];
            if (k == 0xFFFFFFFFu) continue;
            sorted[start[k]++] = i;
        }
        // Restore cell starts (shifted by the scatter).
        for (u32 i = tableSize_; i > 0; --i) start[i] = start[i - 1];
        start[0] = 0;
    }

    [[nodiscard]] float invCellSize() const noexcept { return invCell_; }
    [[nodiscard]] u32 cellBegin(u32 bucketId) const noexcept { return cellStart_[bucketId]; }
    [[nodiscard]] u32 cellEnd(u32 bucketId) const noexcept { return cellStart_[bucketId + 1]; }
    [[nodiscard]] u32 sortedAgent(u32 slot) const noexcept { return sorted_[slot]; }
    [[nodiscard]] u32 tableSize() const noexcept { return tableSize_; }

private:
    AlignedArray<u32> cellStart_, keys_, sorted_;
    u32 tableSize_ = 0, mask_ = 0;
    float invCell_ = 1.0f;
};

} // namespace cyvekyr
