#pragma once

// Agent profile: body, kinematics, domain and pathfinding preferences.

#include "cyvekyr/core/Types.h"

namespace cyvekyr {

struct AgentProfile {
    LocomotionDomain domain = LocomotionDomain::Ground;
    float radius = 0.4f;
    float height = 1.8f;
    float maxSpeed = 5.0f;
    float maxAcceleration = 8.0f;
    float minSpeed = 0.0f;           ///< Flyers that cannot hover (stall speed).
    float maxTurnRateDeg = 360.0f;   ///< deg/s
    float minTurnRadius = 0.0f;      ///< > 0 => kinematic corner smoothing of refined paths.
    cysokl::u8 resolutionLevel = 0;          ///< Tile level used for LOD-2 refinement (0 = finest).
    cysokl::u32 refineWindowTiles = 3;       ///< LOD-2 sliding window length, in tiles.
    float locateRadius = 2.0f;       ///< Snap distance for start / goal.
    float unknownAreaCostMultiplier = 1.0f; ///< Used when the request has no KnowledgeView.

    [[nodiscard]] static AgentProfile human() { return {}; }
    [[nodiscard]] static AgentProfile spider() {
        AgentProfile p;
        p.domain = LocomotionDomain::Surface;
        p.radius = 0.25f;
        p.height = 0.4f;
        p.maxSpeed = 3.0f;
        return p;
    }
    [[nodiscard]] static AgentProfile drone() {
        AgentProfile p;
        p.domain = LocomotionDomain::Volumetric3D;
        p.radius = 0.6f;
        p.height = 0.6f;
        p.maxSpeed = 25.0f;
        p.maxAcceleration = 15.0f;
        p.minTurnRadius = 2.0f;
        return p;
    }
    [[nodiscard]] static AgentProfile fighter() {
        AgentProfile p = drone();
        p.radius = 4.0f;
        p.maxSpeed = 300.0f;
        p.minSpeed = 60.0f;
        p.minTurnRadius = 150.0f;
        p.maxTurnRateDeg = 90.0f;
        p.resolutionLevel = 2;
        return p;
    }
};

} // namespace cyvekyr
