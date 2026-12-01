#pragma once

// Structure-of-Arrays agent storage, every array 64-byte aligned and padded to 16 floats.
// Positions are float offsets from a double-precision crowd origin (LWC rebasing).
// Capacity is fixed at construction: nothing in the simulation loop ever reallocates.

#include "cyvekyr/core/FrameAllocator.h"
#include "cyvekyr/core/Types.h"

#include <array>

namespace cyvekyr {

enum AgentFlags : cysokl::u8 {
    AgentFlag_Active = 1u << 0,
    AgentFlag_ReachedGoal = 1u << 1,
    AgentFlag_Stuck = 1u << 2,
};

struct AgentStorage {
    explicit AgentStorage(cysokl::u32 capacity = 0) { reserve(capacity); }

    void reserve(cysokl::u32 capacity) {
        cap = capacity;
        for (AlignedArray<float>* a : floatArrays()) {
            a->reserve(capacity);
            (void)a->resize(capacity);
        }
        domain.reserve(capacity);
        (void)domain.resize(capacity);
        lod.reserve(capacity);
        (void)lod.resize(capacity);
        flags.reserve(capacity);
        (void)flags.resize(capacity);
        flowField.reserve(capacity);
        (void)flowField.resize(capacity);
        node.reserve(capacity);
        (void)node.resize(capacity);
        freeList.reserve(capacity);
        (void)freeList.resize(0);
    }

    [[nodiscard]] bool active(cysokl::u32 i) const noexcept { return (flags[i] & AgentFlag_Active) != 0; }

    cysokl::u32 cap = 0;
    cysokl::u32 count = 0; ///< High-water mark of used slots (slots [0, count) may contain inactive agents).

    // Kinematics (float, relative to the crowd origin)
    AlignedArray<float> px, py, pz;    ///< position
    AlignedArray<float> vx, vy, vz;    ///< velocity
    AlignedArray<float> nvx, nvy, nvz; ///< new velocity (double buffer: read old, write new)
    AlignedArray<float> ux, uy, uz;    ///< surface normal / gravity up
    AlignedArray<float> tx, ty, tz;    ///< target (when no flow field)
    AlignedArray<float> radius, maxSpeed;
    // Discrete state
    AlignedArray<cysokl::u8> domain; ///< LocomotionDomain
    AlignedArray<cysokl::u8> lod;    ///< AgentLodLevel
    AlignedArray<cysokl::u8> flags;
    AlignedArray<cysokl::u16> flowField;
    AlignedArray<FineNodeRef> node; ///< current fine node (Ground poly, SVO leaf, Surface face)
    AlignedArray<cysokl::u32> freeList;

private:
    std::array<AlignedArray<float>*, 17> floatArrays() {
        return {&px, &py, &pz, &vx, &vy, &vz, &nvx, &nvy, &nvz, &ux, &uy, &uz, &tx, &ty, &tz, &radius, &maxSpeed};
    }
};

} // namespace cyvekyr
