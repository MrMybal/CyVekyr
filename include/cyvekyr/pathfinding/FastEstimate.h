#pragma once

// LOD 0 — instantaneous estimate (< 50 us) available before any detailed computation finishes.
// quickPassabilityProbe() answers with a feasibility state, a confidence, an estimated distance
// and cost, a direction the agent can start moving in immediately, and whether the answer leans
// on territory the agent does not know. It only reads resident data, never builds anything.

#include "cyvekyr/domains/NavDomain.h"
#include "cyvekyr/pathfinding/AgentProfile.h"

namespace cyvekyr {

class HpaGraph;

enum class FeasibilityState : cysokl::u8 {
    DefinitelyBlocked = 0,         ///< Invalid target or provably disconnected (per the agent's knowledge).
    LikelyPassable = 1,            ///< Clear line / known connectivity / macro corridor confirmed.
    Uncertain_NeedsRefinement = 2, ///< Unbuilt tiles or unknown territory: refine asynchronously.
    ExactReady = 3,                ///< Exact path computed and validated.
};

[[nodiscard]] constexpr const char* toString(FeasibilityState s) {
    switch (s) {
    case FeasibilityState::DefinitelyBlocked: return "DefinitelyBlocked";
    case FeasibilityState::LikelyPassable: return "LikelyPassable";
    case FeasibilityState::Uncertain_NeedsRefinement: return "Uncertain_NeedsRefinement";
    case FeasibilityState::ExactReady: return "ExactReady";
    }
    return "?";
}

enum class EstimateReason : cysokl::u8 {
    None = 0,
    GoalOutsideWorld,
    GoalInsideSolid,
    DisconnectedComponents,
    ClearLineOfSight,
    SameIsland,
    SameKnownComponent,
    UnknownTerritory,
    UnbuiltTiles,
    ExactPath,
};

struct FastEstimateResult {
    FeasibilityState state = FeasibilityState::Uncertain_NeedsRefinement;
    float confidence = 0.0f;        ///< [0..1]
    float estimatedDistance = 0.0f; ///< cm (realistic bound)
    float estimatedCost = 0.0f;
    cyskalyr::Vec3 initialDirection{};        ///< usable immediately (unit, or zero if at goal)
    bool usesUnknownTerritory = false;
    EstimateReason reason = EstimateReason::None;
    float elapsedUs = 0.0f;
};

struct ProbeOptions {
    cysokl::u32 maxRaySteps = 160;  ///< Bounds the resident ray test (keeps the probe < 50 us).
    cysokl::u32 maxLineSamples = 48; ///< Unknown-territory samples along the straight line.
    double goalSnapRadius = 200.0; ///< cm
};

/// Instantaneous passability probe. `hpa` (optional) enables the O(1) component test.
[[nodiscard]] FastEstimateResult quickPassabilityProbe(const INavDomain& domain, const HpaGraph* hpa, const cyskalyr::DVec3& from,
                                                       const cyskalyr::DVec3& to, const AgentProfile& profile,
                                                       const INavKnowledgeView* view = nullptr, const ProbeOptions& options = {});

} // namespace cyvekyr
