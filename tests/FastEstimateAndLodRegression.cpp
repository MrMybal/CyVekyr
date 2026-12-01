// Jalon 2: quickPassabilityProbe latency (< 50 us) and states, HPA* macro over 20 km,
// AnytimePathfinder LOD 0 -> LOD 1 -> LOD 2 sliding refinement under a strict frame budget,
// ExactReady, time-sliced PathQueue.

#include "TestHarness.h"

#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/VolumetricSvo.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/pathfinding/AnytimePathfinder.h"
#include "cyvekyr/pathfinding/FastEstimate.h"
#include "cyvekyr/pathfinding/FineSearch.h"
#include "cyvekyr/pathfinding/HpaGraph.h"
#include "cyvekyr/pathfinding/PathQueue.h"
#include "cyvekyr/streaming/TileStreamer.h"

#include <cyskalyr/core/Math.h>
#include <algorithm>
#include <chrono>
#include <cysokl/types/Random.h>
#include <cyskalyr/random/Distributions.h>
#include <thread>

using cysokl::u32;
using cysokl::u64;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

using namespace cyvekyr;

namespace {

/// Horizontal floor [x0, x1] x [y0, y1] at height z (cm), normal +Z.
void addFloor(TriangleMeshProvider& p, double x0, double y0, double x1, double y1, double z, u32 su = 4, u32 sv = 4) {
    p.addQuad({x0, y0, z}, {x1, y0, z}, {x1, y1, z}, {x0, y1, z}, su, sv);
}

/// Agent that knows nothing (naive explorer stub; the real one is memory/KnowledgeView).
struct NaiveView final : INavKnowledgeView {
    bool obstacleBlocks(ObstacleId) const override { return false; }
    bool isOmniscient() const override { return false; }
    bool knowsStaticMap() const override { return false; }
    bool isCellKnown(LocomotionDomain, const MemoryCellKey&) const override { return false; }
    u32 knownCellCount(LocomotionDomain, const TileKey&) const override { return 0; }
    float unknownCostMultiplier() const override { return 1.0f; }
    float cellCostMultiplier(LocomotionDomain, const MemoryCellKey&) const override { return 1.0f; }
    u64 revision() const override { return 0; }
};

} // namespace

TEST_CASE("FastEstimate.StatesAndLatency") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 51200, 51200, 0.0, 8, 8);
    // Sealed room centred at (20000, 20000).
    geo.addBox({19000, 20000, 150}, {50, 1050, 150});
    geo.addBox({21000, 20000, 150}, {50, 1050, 150});
    geo.addBox({20000, 19000, 150}, {1050, 50, 150});
    geo.addBox({20000, 21000, 150}, {1050, 50, 150});
    geo.addBox({10000, 10000, 200}, {200, 200, 200}); // pillar
    geo.addBox({4000, 6000, 150}, {2000, 50, 150});   // wall to walk around
    geo.build();
    UniformGravity g;
    GroundNavMesh nav(geo, g);
    nav.buildTilesInRegion(DAabb({0, 0, -100}, {25590, 25590, 300}));
    HpaGraph hpa(nav);
    CHECK(hpa.updateComponents());
    CHECK(!hpa.updateComponents()); // cached until the domain changes
    const AgentProfile prof;

    FastEstimateResult r = quickPassabilityProbe(nav, &hpa, {2000, 2000, 0}, {2500, 4000, 0}, prof);
    CHECK(r.state == FeasibilityState::LikelyPassable && r.reason == EstimateReason::ClearLineOfSight);
    CHECK(r.confidence > 0.9f && r.initialDirection.y > 0.9f);
    CHECK_NEAR(r.estimatedDistance, cyskalyr::sqrt(4000000.0 + 250000.0), 0.1);

    r = quickPassabilityProbe(nav, &hpa, {2000, 2000, 0}, {20000, 20000, 0}, prof);
    CHECK_MSG(r.state == FeasibilityState::DefinitelyBlocked, "%s", toString(r.state));
    CHECK(r.reason == EstimateReason::DisconnectedComponents && r.confidence >= 0.99f);

    r = quickPassabilityProbe(nav, &hpa, {2000, 2000, 0}, {10000, 10000, 0}, prof);
    // Hollow pillar: either no walkable span near the goal, or a sealed interior island.
    CHECK(r.state == FeasibilityState::DefinitelyBlocked &&
          (r.reason == EstimateReason::GoalInsideSolid || r.reason == EstimateReason::DisconnectedComponents));

    r = quickPassabilityProbe(nav, &hpa, {2000, 2000, 0}, {900000, 900000, 0}, prof);
    CHECK(r.state == FeasibilityState::DefinitelyBlocked && r.reason == EstimateReason::GoalOutsideWorld);

    r = quickPassabilityProbe(nav, &hpa, {4000, 5000, 0}, {4000, 7500, 0}, prof); // wall in between, same component
    CHECK_MSG(r.state == FeasibilityState::LikelyPassable, "%s", toString(r.state));
    CHECK(r.reason == EstimateReason::SameIsland || r.reason == EstimateReason::SameKnownComponent);

    r = quickPassabilityProbe(nav, &hpa, {2000, 2000, 0}, {45000, 45000, 0}, prof); // unstreamed tiles
    CHECK(r.state == FeasibilityState::Uncertain_NeedsRefinement && r.usesUnknownTerritory);
    CHECK(r.initialDirection.y > 0.6f && r.initialDirection.x > 0.6f);

    NaiveView naive; // a newcomer does not know the room is sealed
    r = quickPassabilityProbe(nav, &hpa, {2000, 2000, 0}, {20000, 20000, 0}, prof, &naive);
    CHECK(r.state == FeasibilityState::Uncertain_NeedsRefinement && r.usesUnknownTerritory);

    // Latency: random tactical probes over resident data.
    cysokl::Pcg32 rng(5);
    const auto U = [](cysokl::Pcg32& g) { return cyskalyr::uniform(g, 500.0, 25000.0); };
    std::vector<double> us;
    us.reserve(4000);
    for (int i = 0; i < 4000; ++i) {
        // Same draw order as before the frame change: lateral (Y) then forward (X), start then goal.
        const double ay = U(rng), ax = U(rng), by = U(rng), bx = U(rng);
        const DVec3 a{ax, ay, 0}, b{bx, by, 0};
        const auto t0 = std::chrono::steady_clock::now();
        const FastEstimateResult e = quickPassabilityProbe(nav, &hpa, a, b, prof);
        us.push_back(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
        CHECK(e.confidence >= 0.0f && e.confidence <= 1.0f);
    }
    std::sort(us.begin(), us.end());
    double mean = 0;
    for (double v : us) mean += v;
    mean /= static_cast<double>(us.size());
    const double p50 = us[us.size() / 2], p90 = us[us.size() * 9 / 10], p99 = us[us.size() * 99 / 100];
    // Percentiles, not max: the host may preempt the thread; the probe itself is bounded work.
    CYV_CHECK_LATENCY(p90 < 50.0, "p90 %.2f us", p90);
    CYV_CHECK_LATENCY(p50 < 50.0, "p50 %.2f us", p50);
    std::printf("  quickPassabilityProbe: mean %.2f us, p50 %.2f us, p90 %.2f us, p99 %.2f us, max %.2f us\n", mean, p50, p90,
                p99, us.back());
}

TEST_CASE("Hpa.MacroRoute20kmUnstreamed") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 6400, 2000000, 0.0, 400, 2);
    geo.build();
    UniformGravity g;
    GroundNavMesh nav(geo, g);
    HpaGraph hpa(nav);
    MacroSearchParams p;
    p.start = {2000, 1000, 0};
    p.goal = {2000, 1999000, 0};
    const auto t0 = std::chrono::steady_clock::now();
    const MacroPath m = hpa.findPath(p);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    REQUIRE(m.found);
    CHECK(m.usesUnknown);
    CHECK_NEAR(m.length(), 1998000.0, 100.0);
    CHECK(m.expanded < 16);
    CYV_CHECK_LATENCY(ms < 0.5, "macro %.3f ms", ms);
    std::printf("  LOD1 macro 20 km: %.3f ms, %u expansions, %zu nodes\n", ms, m.expanded, m.nodes.size());
}

TEST_CASE("Anytime.LodProgression20kmUnderFrameBudget") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 6400, 2000000, 0.0, 400, 2);
    // Walls with a gap at x in [4000, 6400].
    for (int i = 1; i < 10; ++i) geo.addBox({2000.0, i * 200000.0, 150.0}, {2000.0, 50.0, 150.0});
    geo.build();
    UniformGravity g;
    GroundNavMesh nav(geo, g);
    TileStreamerConfig sc;
    sc.workerThreads = 3;
    sc.maxInFlight = 24;
    sc.evictAfterSeconds = 4.0;
    sc.commitBudgetMs = 1.0;
    TileStreamer streamer(sc);
    streamer.addDomain(&nav);
    AnytimePathfinder pf;
    pf.setDomain(&nav);
    pf.setStreamer(&streamer);
    PathRequestDesc rq;
    rq.start = {2000, 1000, 0};
    rq.goal = {2000, 1999000, 0};
    const PathRequestId id = pf.request(rq);
    const PathState* s = pf.get(id);
    REQUIRE(s);
    // LOD 0 answers before anything is computed or streamed.
    CHECK(s->stage == PathStage::Estimated);
    CHECK(s->estimate.state == FeasibilityState::Uncertain_NeedsRefinement);
    CHECK(s->estimate.usesUnknownTerritory);
    CHECK(s->estimate.initialDirection.y > 0.99f);
    CYV_CHECK_LATENCY(s->estimate.elapsedUs < 50.0f, "estimate %.2f us", static_cast<double>(s->estimate.elapsedUs));

    const double budgetMs = 1.0;
    double maxStep = 0.0;
    std::vector<double> stepMs;
    double travelled = 0.0;
    int frames = 0;
    bool sawMacro = false, sawRefined = false;
    u32 lastVersion = 0;
    DVec3 agent = rq.start;
    for (; frames < 60000 && s->stage != PathStage::Complete && s->stage != PathStage::Failed; ++frames) {
        streamer.update(1.0 / 60.0);
        const auto t0 = std::chrono::steady_clock::now();
        pf.step(budgetMs);
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        maxStep = std::max(maxStep, ms);
        stepMs.push_back(ms);
        if (s->stage >= PathStage::Macro) sawMacro = true;
        if (s->stage == PathStage::Refined && s->version != lastVersion) {
            sawRefined = true;
            lastVersion = s->version;
            // The agent "drives" to the end of the refined window (sliding LOD-2 window).
            const DVec3 next = s->refined.back().position;
            travelled += distance(agent, next);
            agent = next;
            pf.updateAgentPosition(id, agent);
        }
        if (s->flags & PathFlag_WaitingForTiles) std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
    CHECK(sawMacro && sawRefined);
    REQUIRE(s->stage == PathStage::Complete);
    CHECK(s->feasibility == FeasibilityState::ExactReady);
    CHECK(pf.estimate(id).state == FeasibilityState::ExactReady);
    CHECK(s->refinedReachesGoal);
    CHECK(distance(s->refined.back().position, rq.goal) < 100.0);
    CHECK(s->refinements > 100);
    std::sort(stepMs.begin(), stepMs.end());
    double meanStep = 0;
    for (double v : stepMs) meanStep += v;
    meanStep /= static_cast<double>(stepMs.size());
    const double p99Step = stepMs[stepMs.size() * 99 / 100];
    std::size_t over = 0;
    for (double v : stepMs) over += v > budgetMs + 0.25 ? 1u : 0u;
    // Strict budget on the 99th percentile; isolated outliers = OS preemption on a loaded host.
    CYV_CHECK_LATENCY(p99Step <= budgetMs + 0.25, "p99 step %.3f ms (budget %.1f)", p99Step, budgetMs);
    CYV_CHECK_LATENCY(meanStep <= budgetMs, "mean step %.3f ms", meanStep);
    CYV_CHECK_LATENCY(over * 100 <= stepMs.size(), "%zu steps over budget", over);
    std::printf("  frame budget %.1f ms: mean %.3f ms, p99 %.3f ms, max %.3f ms, %zu/%zu over budget+0.25\n", budgetMs, meanStep,
                p99Step, maxStep, over, stepMs.size());
    // Walls force the route through the gaps (x > 4000) near every wall.
    std::printf("  20 km: %d frames, %u refinements, %u replans, max step %.3f ms, travelled %.0f cm, resident tiles %zu, "
                "evicted %llu\n",
                frames, s->refinements, s->replans, maxStep, travelled + waypointsLength(s->refined), nav.builtTileCount(),
                static_cast<unsigned long long>(streamer.stats().evicted));
    CHECK(travelled > 1900000.0);
}

TEST_CASE("Anytime.VolumetricTurnRadiusAndQueueFairness") {
    TriangleMeshProvider geo;
    geo.addIcosphere({6400, 6400, 6400}, 2000.0, 3);
    geo.setWorldBounds(DAabb({0, 0, 0}, {12800, 12800, 12800}));
    geo.build();
    SvoConfig cfg;
    cfg.agentRadius = 100.0;
    VolumetricSvo svo(geo, cfg);
    svo.buildTilesInRegion(DAabb({0, 0, 0}, {12790, 12790, 12790}));
    AnytimePathfinder pf;
    pf.setDomain(&svo);
    PathRequestDesc rq;
    rq.profile = AgentProfile::drone();
    rq.profile.refineWindowTiles = 8;
    rq.start = {6400, 800, 6400};
    rq.goal = {6400, 12000, 6400};
    const PathRequestId a = pf.request(rq);
    rq.start = {1000, 800, 1000};
    rq.goal = {12000, 12000, 12000};
    rq.priority = 10;
    const PathRequestId b = pf.request(rq);
    for (int i = 0; i < 400; ++i) {
        pf.step(1.0);
        if (pf.get(a)->stage == PathStage::Complete && pf.get(b)->stage == PathStage::Complete) break;
    }
    REQUIRE(pf.get(a)->stage == PathStage::Complete && pf.get(b)->stage == PathStage::Complete);
    const auto& w = pf.get(a)->refined;
    CHECK(w.size() > 4); // corners replaced by arcs
    double minClear = 1e9;
    for (const auto& p : w) minClear = std::min(minClear, distance(p.position, DVec3{6400, 6400, 6400}) - 2000.0);
    CHECK_MSG(minClear > 0.0, "clearance %.2f", minClear);
    CYV_CHECK_LATENCY(pf.queue().stats().lastStepMs < 1.35, "last step %.3f ms", pf.queue().stats().lastStepMs);
    // PathQueue: priorities first, round-robin, budget respected.
    PathQueue q;
    q.push(1, 50);
    q.push(2, 10);
    q.push(3, 10);
    std::vector<PathRequestId> order;
    int calls = 0;
    q.step(2.0, 0.2, [&](PathRequestId id, PathQueue::Clock::time_point dl) {
        order.push_back(id);
        while (PathQueue::Clock::now() < dl) {
        }
        return ++calls >= 6 ? JobResult::Done : JobResult::Yield;
    });
    REQUIRE(order.size() >= 3);
    CHECK(order[0] == 2 && order[1] == 3 && order[2] == 2);
    CYV_CHECK_LATENCY(q.stats().lastStepMs < 2.3, "last step %.3f ms", q.stats().lastStepMs);
}

CYV_TEST_MAIN()
