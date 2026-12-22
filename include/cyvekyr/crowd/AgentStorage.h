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
    AgentFlag_Stuck = 1u << 2,  ///< Held for 2 s by walls, holes or obstacles, or no walkable ground around it.
    AgentFlag_OnLink = 1u << 3, ///< Crossing an off-mesh link (jump, ladder...) in a straight line to (lx, ly, lz).
    AgentFlag_Leaving = 1u << 4, ///< An obstacle came onto the agent: it steps out toward (lx, ly, lz) first.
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
        generation.reserve(capacity);
        (void)generation.resize(capacity);
        generation.fill(0);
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
    AlignedArray<float> lx, ly, lz;    ///< landing point of the link being crossed
    AlignedArray<float> cx, cy, cz;    ///< last position checked on the navmesh (far agents check 1 frame in 16)
    AlignedArray<float> held;          ///< time without progress (s), see AgentFlag_Stuck
    AlignedArray<float> radius, maxSpeed;
    // Discrete state
    AlignedArray<cysokl::u8> domain; ///< LocomotionDomain
    AlignedArray<cysokl::u8> lod;    ///< AgentLodLevel
    AlignedArray<cysokl::u8> flags;
    AlignedArray<cysokl::u16> flowField;
    AlignedArray<FineNodeRef> node; ///< current fine node (Ground poly, SVO leaf, Surface face)
    AlignedArray<cysokl::u32> generation; ///< AgentId::generation of the last agent added here, 0 before the first
    AlignedArray<cysokl::u32> freeList;

private:
    std::array<AlignedArray<float>*, 24> floatArrays() {
        return {&px, &py, &pz, &vx, &vy, &vz, &nvx, &nvy, &nvz, &ux, &uy, &uz, &tx,     &ty,
                &tz, &lx, &ly, &lz, &cx, &cy, &cz,  &held, &radius, &maxSpeed};
    }
};

} // namespace cyvekyr
