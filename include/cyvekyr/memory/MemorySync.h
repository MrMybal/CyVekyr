#pragma once

// Perception and sharing of navigation memory.
//  observeArea()     : vision / sensors -> explored cells + true states of obstacles in range.
//  observeObstacle() : direct report (radio, scripted event).
//  mergeMemories()   : a scout reporting back to its squad, a radio updating a whole faction.
//  decayMemory()     : forgetting (confidence half-life, stale obstacle beliefs are dropped).

#include "cyvekyr/domains/NavDomain.h"
#include "cyvekyr/memory/NavMemory.h"

#include <vector>

namespace cyvekyr {

struct MergePolicy {
    bool newerTimestampWins = true; ///< false: source always overrides.
    bool mergeExplored = true;
    bool mergeObstacles = true;
    bool mergeDangers = true;
    float confidenceScale = 1.0f;   ///< e.g. 0.9 for hearsay.
    float minConfidence = 0.0f;     ///< Source entries below are ignored.
    bool copyBaseMapFlag = false;
};

struct MergeStats {
    cysokl::u32 cellsAdded = 0;
    cysokl::u32 obstaclesUpdated = 0;
    cysokl::u32 dangersUpdated = 0;
    [[nodiscard]] cysokl::u32 total() const { return cellsAdded + obstaclesUpdated + dangersUpdated; }
};

MergeStats mergeMemories(NavMemoryLayer& target, const NavMemoryLayer& source, const MergePolicy& policy = {});

struct DecayPolicy {
    double halfLifeSeconds = 120.0;   ///< Obstacle / danger confidence half-life.
    float forgetBelow = 0.1f;         ///< Entries below this confidence are forgotten.
    double forgetExploredAfter = 0.0; ///< > 0: explored tiles unseen for this long are forgotten.
};

struct DecayStats {
    cysokl::u32 obstaclesForgotten = 0;
    cysokl::u32 dangersForgotten = 0;
    cysokl::u32 tilesForgotten = 0;
};

DecayStats decayMemory(NavMemoryLayer& layer, double now, const DecayPolicy& policy = {});

struct ObservationResult {
    cysokl::u32 cellsDiscovered = 0;
    cysokl::u32 obstaclesObserved = 0;
    std::vector<ObstacleId> newlyBlocking; ///< Obstacles now believed blocking that were not before.
};

/// Marks every memory cell whose centre lies within `radius` of `eye` as explored, and records
/// the true state of every obstacle of `truth` within range.
ObservationResult observeArea(NavMemoryLayer& layer, const INavDomain& domain, const cyskalyr::DVec3& eye, double radius, double time,
                              const DynamicObstacleSet* truth);

bool observeObstacle(NavMemoryLayer& layer, ObstacleId id, KnownState state, double time, float confidence = 1.0f);

} // namespace cyvekyr
