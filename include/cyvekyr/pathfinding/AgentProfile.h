#pragma once

// Agent profile: body, kinematics, domain and pathfinding preferences.

#include "cyvekyr/core/Types.h"

namespace cyvekyr {

struct AgentProfile {
    LocomotionDomain domain = LocomotionDomain::Ground;
    float radius = 40.0f;            ///< cm
    float height = 180.0f;           ///< cm
    float maxSpeed = 500.0f;         ///< cm/s
    float maxAcceleration = 800.0f;  ///< cm/s^2
    float minSpeed = 0.0f;           ///< cm/s. Flyers that cannot hover (stall speed).
    float maxTurnRateDeg = 360.0f;   ///< deg/s
    float minTurnRadius = 0.0f;      ///< cm; > 0 => kinematic corner smoothing of refined paths.
    cysokl::u8 resolutionLevel = 0;          ///< Tile level used for LOD-2 refinement (0 = finest).
    cysokl::u32 refineWindowTiles = 3;       ///< LOD-2 sliding window length, in tiles.
    float locateRadius = 200.0f;     ///< Snap distance for start / goal (cm).
    float unknownAreaCostMultiplier = 1.0f; ///< Used when the request has no KnowledgeView.

    [[nodiscard]] static AgentProfile human() { return {}; }
    [[nodiscard]] static AgentProfile spider() {
        AgentProfile p;
        p.domain = LocomotionDomain::Surface;
        p.radius = 25.0f;
        p.height = 40.0f;
        p.maxSpeed = 300.0f;
        return p;
    }
    [[nodiscard]] static AgentProfile drone() {
        AgentProfile p;
        p.domain = LocomotionDomain::Volumetric3D;
        p.radius = 60.0f;
        p.height = 60.0f;
        p.maxSpeed = 2500.0f;
        p.maxAcceleration = 1500.0f;
        p.minTurnRadius = 200.0f;
        return p;
    }
    [[nodiscard]] static AgentProfile fighter() {
        AgentProfile p = drone();
        p.radius = 400.0f;
        p.maxSpeed = 30000.0f;
        p.minSpeed = 6000.0f;
        p.minTurnRadius = 15000.0f;
        p.maxTurnRateDeg = 90.0f;
        p.resolutionLevel = 2;
        return p;
    }
};

} // namespace cyvekyr
