#pragma once

// Simulation LOD for mass crowds (4 levels):
//  Lod0_Near       : fine navigation + ORCA every frame + full kinematic constraints.
//  Lod1_Mid        : flow field / corridor + ORCA amortised (1 frame in midPeriod).
//  Lod2_Far        : flow field macro / lanes + simplified separation (1 frame in farPeriod).
//  Lod3_Analytical : analytical advance pos += v * dt along the field, checked on the Ground navmesh
//                    1 frame in 16 (~60 ns / agent).
// Updates are staggered by agent index so the per-frame cost stays flat; levels are reassigned
// every updatePeriod frames from the distance to the closest viewer, with hysteresis.

#include "cyvekyr/core/Types.h"

namespace cyvekyr {

enum class AgentLodLevel : cysokl::u8 { Lod0_Near = 0, Lod1_Mid = 1, Lod2_Far = 2, Lod3_Analytical = 3 };

struct AgentLodConfig {
    float nearDistance = 4000.0f; ///< cm
    float midDistance = 12000.0f; ///< cm
    float farDistance = 30000.0f; ///< cm
    cysokl::u32 midPeriod = 2;   ///< 2..4
    cysokl::u32 farPeriod = 8;   ///< 8..16
    cysokl::u32 updatePeriod = 4;
    float hysteresis = 0.1f;
};

[[nodiscard]] inline AgentLodLevel classifyLod(float distance, AgentLodLevel current, const AgentLodConfig& c) {
    const float th[3] = {c.nearDistance, c.midDistance, c.farDistance};
    cysokl::u32 lvl = 3;
    for (cysokl::u32 i = 0; i < 3; ++i) {
        // Hysteresis: an agent keeps its finer level slightly beyond the threshold.
        const float t = static_cast<cysokl::u32>(current) <= i ? th[i] * (1.0f + c.hysteresis) : th[i];
        if (distance < t) {
            lvl = i;
            break;
        }
    }
    return static_cast<AgentLodLevel>(lvl);
}

/// True if the agent runs its (avoidance) update this frame.
[[nodiscard]] inline bool lodDue(AgentLodLevel l, cysokl::u32 agentIndex, cysokl::u32 frame, const AgentLodConfig& c) {
    switch (l) {
    case AgentLodLevel::Lod0_Near: return true;
    case AgentLodLevel::Lod1_Mid: return ((frame + agentIndex) % (c.midPeriod == 0 ? 1u : c.midPeriod)) == 0;
    case AgentLodLevel::Lod2_Far: return ((frame + agentIndex) % (c.farPeriod == 0 ? 1u : c.farPeriod)) == 0;
    case AgentLodLevel::Lod3_Analytical: return false;
    }
    return true;
}

} // namespace cyvekyr
