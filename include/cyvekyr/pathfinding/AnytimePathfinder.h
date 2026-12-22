#pragma once

// AnytimePathfinder: every request goes through three progressive LODs without ever blocking
// the calling thread.
//   LOD 0 — FastEstimate at submission (< 50 us): feasibility, confidence, initial direction.
//   LOD 1 — Macro HPA* route (islands + optimistic unknown jumps): valid global route over km.
//   LOD 2 — Fine refinement of the next 1..3 tiles only (Funnel for Ground/Surface, Lazy Theta*
//           for Volumetric3D, kinematic corner smoothing for fast agents). The window slides with
//           the agent (updateAgentPosition). Missing tiles are requested from the TileStreamer.
// All computation happens inside step(budgetMs) through the time-sliced PathQueue.

#include "cyvekyr/domains/NavDomain.h"
#include "cyvekyr/pathfinding/AgentProfile.h"
#include "cyvekyr/pathfinding/FastEstimate.h"
#include "cyvekyr/pathfinding/HpaGraph.h"
#include "cyvekyr/pathfinding/PathQueue.h"

#include <memory>
#include <vector>

namespace cyvekyr {

class TileStreamer;

enum class PathStage : cysokl::u8 {
    Estimated = 0, ///< LOD 0 only (macro pending)
    Macro,         ///< LOD 1 route available, refinement pending
    Refining,      ///< LOD 2 search in progress
    Refined,       ///< LOD 2 window ready (goal beyond the window)
    Complete,      ///< exact path to the goal
    Failed,
};

enum PathFlags : cysokl::u32 {
    PathFlag_None = 0u,
    PathFlag_PathInvalidatedByDiscovery = 1u << 0, ///< A discovery broke the active path (replanned).
    PathFlag_UsesUnknownTerritory = 1u << 1,
    PathFlag_WaitingForTiles = 1u << 2,
    PathFlag_Replanned = 1u << 3,
    PathFlag_TightTurns = 1u << 4, ///< The refined path has corners (Waypoint_TightTurn) under the turn radius.
};

struct PathRequestDesc {
    cyskalyr::DVec3 start{};
    cyskalyr::DVec3 goal{};
    AgentProfile profile{};
    const INavKnowledgeView* view = nullptr; ///< nullptr => omniscient
    cysokl::u8 priority = 128;                       ///< lower = sooner
};

struct PathState {
    PathRequestId id = kInvalidPathRequest;
    PathRequestDesc desc{};
    PathStage stage = PathStage::Estimated;
    FeasibilityState feasibility = FeasibilityState::Uncertain_NeedsRefinement;
    FastEstimateResult estimate{};
    MacroPath macro;
    std::vector<NavWaypoint> refined; ///< From the agent position to the window end (or goal).
    bool refinedReachesGoal = false;
    cyskalyr::DVec3 agentPos{};
    cysokl::u32 flags = PathFlag_None;
    cysokl::u32 version = 0;      ///< Bumped whenever macro / refined data change.
    cysokl::u32 replans = 0;
    cysokl::u32 refinements = 0;
    double computeMs = 0.0;
};

struct AnytimeConfig {
    double sliceMs = 0.35;        ///< Max slice per job before yielding to the next one.
    cysokl::u32 maxReplans = 12;
    double reRefineFraction = 0.5; ///< Re-refine when the remaining refined length < fraction * window.
    bool syncBuildWithoutStreamer = true; ///< No streamer: build missing window tiles inline.
    float tileRequestPriority = -100.0f;
};

/// Replaces sharp corners by arcs of radius <= `radius` (quadratic Bezier, 6 samples per corner), without looking
/// at the world. Prefer the overload below.
void applyTurnRadius(std::vector<NavWaypoint>& waypoints, double radius);
/// The same, with arcs that stay in sight: an arc that meets a wall or an obstacle that `filter` blocks is made
/// smaller until it is free, down to the sharp corner. Returns false when some corners, marked
/// Waypoint_TightTurn, have no room for the radius.
bool applyTurnRadius(std::vector<NavWaypoint>& waypoints, double radius, const INavDomain& domain,
                     const INavQueryFilter* filter = nullptr);

class AnytimePathfinder {
public:
    explicit AnytimePathfinder(const AnytimeConfig& config = {});
    ~AnytimePathfinder();
    AnytimePathfinder(const AnytimePathfinder&) = delete;
    AnytimePathfinder& operator=(const AnytimePathfinder&) = delete;

    /// Registers a domain (hpa optional: an internal graph is created otherwise).
    void setDomain(INavDomain* domain, HpaGraph* hpa = nullptr);
    void setStreamer(TileStreamer* streamer);

    /// Submits a request; LOD 0 is computed immediately.
    PathRequestId request(const PathRequestDesc& desc);
    void cancel(PathRequestId id);
    [[nodiscard]] const PathState* get(PathRequestId id) const;
    /// Feeds the agent position: slides the LOD-2 window and replans when needed.
    void updateAgentPosition(PathRequestId id, const cyskalyr::DVec3& position);
    /// Forces a replan (e.g. PathFlag_PathInvalidatedByDiscovery).
    void invalidate(PathRequestId id, cysokl::u32 reasonFlags);
    /// Runs queued work for at most budgetMs.
    void step(double budgetMs);
    /// Current best estimate (ExactReady once complete).
    [[nodiscard]] FastEstimateResult estimate(PathRequestId id) const;

    [[nodiscard]] const PathQueue& queue() const noexcept;
    [[nodiscard]] std::size_t activeCount() const noexcept;
    [[nodiscard]] HpaGraph* hpa(LocomotionDomain d);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace cyvekyr
