// Jalon 3: navigation memory / terrain knowledge.
//  - NaiveExplorer and KnownMap_DynamicFog agents walk into a hidden barricade, discover it,
//    get PathInvalidatedByDiscovery and reach the goal through the alternative corridor.
//  - Shared memory: A sees the destroyed bridge, merges into its squad -> B avoids it before
//    ever seeing it; faction propagation, newer-timestamp-wins, forgetting.

#include "TestHarness.h"

#include <cstdlib>

#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/memory/KnowledgeView.h"
#include "cyvekyr/memory/MemorySync.h"
#include "cyvekyr/memory/NavMemory.h"
#include "cyvekyr/pathfinding/AnytimePathfinder.h"
#include "cyvekyr/pathfinding/FastEstimate.h"
#include "cyvekyr/pathfinding/FineSearch.h"

using cysokl::u8;
using cysokl::u32;
using cysokl::u64;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

using namespace cyvekyr;

namespace {

constexpr bool kTraceDiscovery = false;

/// Horizontal floor [x0, x1] x [y0, y1] at height z (cm), normal +Z.
void addFloor(TriangleMeshProvider& p, double x0, double y0, double x1, double y1, double z, u32 sub = 4) {
    p.addQuad({x0, y0, z}, {x1, y0, z}, {x1, y1, z}, {x0, y1, z}, sub, sub);
}

/// Follows refined waypoints on the TRUE walkable surface (cannot cross walls / blocking obstacles).
struct Follower {
    DVec3 pos;
    FineNodeRef node{};
    double travelled = 0.0;
    void step(const GroundNavMesh& nav, const std::vector<NavWaypoint>& path, double speed, double dt) {
        if (path.size() < 2) return;
        std::size_t seg = 0;
        double best = 1e300;
        for (std::size_t i = 0; i + 1 < path.size(); ++i) {
            const double t = std::clamp(dot(pos - path[i].position, path[i + 1].position - path[i].position) /
                                            std::max(1e-8, lengthSquared(path[i + 1].position - path[i].position)),
                                        0.0, 1.0);
            const double d = distance(pos, lerp(path[i].position, path[i + 1].position, t));
            if (d < best) {
                best = d;
                seg = i;
            }
        }
        DVec3 target = path[seg + 1].position;
        if (distance(pos, target) < 30.0 && seg + 2 < path.size()) target = path[seg + 2].position;
        const double dd = distance(pos, target);
        if (dd < 1e-7) return;
        const DVec3 want = lerp(pos, target, std::min(1.0, speed * dt / dd));
        DVec3 out = pos;
        nav.moveAlongSurface(pos, want, node, out);
        travelled += distance(pos, out);
        pos = out;
    }
};

struct CorridorMap {
    TriangleMeshProvider geo;
    UniformGravity g;
    DynamicObstacleSet obstacles;
    std::unique_ptr<GroundNavMesh> nav;
    ObstacleId barricade = kNoObstacle;
    CorridorMap() {
        addFloor(geo, 0, 0, 6400, 9600, 0.0, 8);
        geo.addBox({2800, 4800, 150}, {1600, 1600, 150}); // central block, corridors at x [600,1200] and [4400,5000]
        geo.addBox({5700, 4800, 150}, {700, 1600, 150});
        geo.addBox({300, 4800, 150}, {300, 1600, 150});
        geo.build();
        nav = std::make_unique<GroundNavMesh>(geo, g, GroundNavConfig{}, &obstacles);
        ObstacleDesc b;
        b.center = {4700, 4800, 100};
        b.halfExtents = {400, 50, 100};
        barricade = obstacles.add(b);
        nav->buildTilesInRegion(DAabb({-400, -400, -100}, {6800, 10000, 300}));
    }
};

struct DiscoveryRun {
    bool reached = false;
    bool invalidated = false;
    bool firstPlanThroughNorth = false;
    double travelled = 0.0;
    u32 replans = 0;
    int ticks = 0;
};

DiscoveryRun runDiscovery(CorridorMap& m, KnowledgeMode mode, NavMemoryLayer* baseMap, u32 window = 4) {
    DiscoveryRun out;
    NavMemoryLayer personal("personal");
    LayeredKnowledgeView view(mode, &m.obstacles);
    view.pushLayer(&personal);
    if (baseMap) view.pushLayer(baseMap);
    AnytimePathfinder pf;
    pf.setDomain(m.nav.get());
    const DVec3 start{4700, 800, 0}, goal{4700, 8800, 0};
    PathRequestDesc rq;
    rq.start = start;
    rq.goal = goal;
    rq.view = &view;
    rq.profile.refineWindowTiles = window;
    Follower f{start};
    double t = 0.0;
    observeArea(personal, *m.nav, f.pos, 1200.0, t, &m.obstacles);
    const PathRequestId id = pf.request(rq);
    bool firstPlan = true;
    for (int tick = 0; tick < 6000; ++tick) {
        t += 0.1;
        observeArea(personal, *m.nav, f.pos, 1200.0, t, &m.obstacles);
        pf.updateAgentPosition(id, f.pos);
        pf.step(4.0);
        const PathState* s = pf.get(id);
        if (!s || s->stage == PathStage::Failed) break;
        if (firstPlan && !s->refined.empty()) {
            firstPlan = false;
            for (std::size_t i = 1; i < s->refined.size(); ++i) {
                const DVec3& a = s->refined[i - 1].position;
                const DVec3& b = s->refined[i].position;
                if ((a.y - 4800) * (b.y - 4800) <= 0 && std::max(a.x, b.x) > 4000.0) out.firstPlanThroughNorth = true;
            }
        }
        out.invalidated = out.invalidated || (s->flags & PathFlag_PathInvalidatedByDiscovery);
        f.step(*m.nav, s->refined, 400.0, 0.1);
        if (kTraceDiscovery && tick % 20 == 0) {
            std::printf("    t%d pos %.1f %.1f stage %d flags %u replans %u refined %zu macro %zu found %d\n", tick, f.pos.x, f.pos.y,
                        static_cast<int>(s->stage), s->flags, s->replans, s->refined.size(), s->macro.nodes.size(), s->macro.found);
            for (const auto& w : s->refined) std::printf("      wp %.1f %.1f fl %u\n", w.position.x, w.position.y, w.flags);
        }
        out.ticks = tick;
        if (distance(f.pos, goal) < 100.0) {
            out.reached = true;
            out.replans = s->replans;
            break;
        }
    }
    out.travelled = f.travelled;
    return out;
}

} // namespace

TEST_CASE("Memory.LayerViewBasics") {
    NavMemoryLayer a("a"), b("b"), c("c"), d("d"), e("e");
    LayeredKnowledgeView v(KnowledgeMode::PartialMemory);
    CHECK(v.pushLayer(&a) && v.pushLayer(&b) && v.pushLayer(&c) && v.pushLayer(&d));
    CHECK(!v.pushLayer(&e)); // at most 4 stacked layers
    MemoryCellKey cell;
    cell.tile.x = 3;
    cell.sub = 5;
    CHECK(!v.isCellKnown(LocomotionDomain::Ground, cell));
    const u64 r0 = v.revision();
    c.markExplored(LocomotionDomain::Ground, cell, 1.0);
    CHECK(v.revision() != r0);
    CHECK(v.isCellKnown(LocomotionDomain::Ground, cell));
    CHECK(v.knownCellCount(LocomotionDomain::Ground, cell.tile) == 1);
    a.setObstacle(7, KnownState::Open, 10.0);
    b.setObstacle(7, KnownState::Blocked, 20.0); // fresher, in a shared layer
    CHECK(v.believedState(7) == KnownState::Blocked && v.obstacleBlocks(7));
    a.setObstacle(7, KnownState::Open, 30.0);
    CHECK(!v.obstacleBlocks(7));
    CHECK(!v.obstacleBlocks(99)); // unknown obstacle: optimistic
    d.setDanger(LocomotionDomain::Ground, cell, 4.0f, 5.0);
    CHECK(v.cellCostMultiplier(LocomotionDomain::Ground, cell) == 4.0f);
    CHECK(!v.knowsStaticMap());
    d.setAllStaticKnown(true);
    CHECK(v.knowsStaticMap());
    // Compactness: a few bytes per explored tile.
    NavMemoryLayer big;
    for (int i = 0; i < 1000; ++i) {
        MemoryCellKey k;
        k.tile.x = i;
        for (u8 s = 0; s < 16; ++s) {
            k.sub = s;
            big.markExplored(LocomotionDomain::Ground, k, 0.0);
        }
    }
    std::printf("  1000 fully explored tiles: %zu bytes (%.1f B/tile, bitset payload 8 B)\n", big.memoryBytes(),
                big.memoryBytes() / 1000.0);
    CHECK(big.memoryBytes() / 1000 < 96);
}

// B18: what came back from an ally, less certain, replaced the observation it came from.
TEST_CASE("Memory.EchoesDoNotWearMemoriesOut") {
    NavMemoryLayer a("a"), b("b");
    MemoryCellKey cell;
    cell.tile.x = 3;
    a.setObstacle(1, KnownState::Blocked, 10.0);
    a.setDanger(LocomotionDomain::Ground, cell, 8.0f, 10.0);
    MergePolicy hearsay;
    hearsay.confidenceScale = 0.9f;
    mergeMemories(b, a, hearsay);
    CHECK_NEAR(b.obstacle(1)->confidence, 0.9f, 1e-6);
    const u64 ra = a.revision(), rb = b.revision(), da = a.dangerRevision();
    for (int i = 0; i < 30; ++i) {
        const MergeStats back = mergeMemories(a, b, hearsay), again = mergeMemories(b, a, hearsay);
        CHECK(back.obstaclesUpdated + back.dangersUpdated + again.obstaclesUpdated + again.dangersUpdated == 0);
    }
    CHECK_MSG(a.obstacle(1)->confidence == 1.0f && a.dangers()[0].confidence == 1.0f, "confidence %.3f and %.3f after 30 exchanges",
              a.obstacle(1)->confidence, a.dangers()[0].confidence);
    CHECK_NEAR(b.obstacle(1)->confidence, 0.9f, 1e-6);
    CHECK(a.revision() == ra && b.revision() == rb && a.dangerRevision() == da); // nobody learned anything
    CHECK(decayMemory(a, 11.0, {}).obstaclesForgotten == 0);
    // At the same time, the more certain of two reports is kept, whichever comes first.
    NavMemoryLayer c;
    c.setObstacle(1, KnownState::Open, 10.0, 0.5f);
    c.setDanger(LocomotionDomain::Ground, cell, 2.0f, 10.0, 0.5f);
    mergeMemories(c, a, {});
    CHECK(c.obstacle(1)->state == KnownState::Blocked && c.obstacle(1)->confidence == 1.0f);
    CHECK(c.danger(LocomotionDomain::Ground, cell) == 8.0f);
    CHECK(!c.setObstacle(1, KnownState::Open, 10.0, 0.5f));
    CHECK(!c.setDanger(LocomotionDomain::Ground, cell, 2.0f, 10.0, 0.5f));
    CHECK(c.obstacle(1)->state == KnownState::Blocked && c.danger(LocomotionDomain::Ground, cell) == 8.0f);
    // As certain, at the same time: the last word counts, as within one frame. Newer: always.
    CHECK(c.setObstacle(1, KnownState::Open, 10.0));
    CHECK(c.setObstacle(1, KnownState::Blocked, 11.0, 0.5f));
    CHECK(c.obstacle(1)->state == KnownState::Blocked && c.obstacle(1)->confidence == 0.5f);
    CHECK(c.setDanger(LocomotionDomain::Ground, cell, 3.0f, 11.0, 0.5f));
    CHECK(c.danger(LocomotionDomain::Ground, cell) == 3.0f);
}

TEST_CASE("Memory.NaiveExplorerDiscoversHiddenBarricade") {
    CorridorMap m;
    // Reference: omniscient agent goes straight to the south corridor.
    const FinePathResult truth = findFinePath(*m.nav, {4700, 800, 0}, {4700, 8800, 0});
    REQUIRE(truth.found);
    CHECK(truth.length > 10000.0);
    // A short window (3 tiles) used to make the window end oscillate across a tile border.
    for (u32 window : {3u, 5u}) {
        CorridorMap mw;
        const DiscoveryRun rw = runDiscovery(mw, KnowledgeMode::NaiveExplorer, nullptr, window);
        CHECK_MSG(rw.reached && rw.invalidated, "window %u: reached %d invalidated %d", window, rw.reached, rw.invalidated);
    }
    const DiscoveryRun r = runDiscovery(m, KnowledgeMode::NaiveExplorer, nullptr);
    CHECK(r.firstPlanThroughNorth); // believed the corridor free
    CHECK(r.invalidated);           // saw the barricade -> PathInvalidatedByDiscovery
    CHECK(r.reached);               // replanned through the south corridor
    CHECK(r.travelled > truth.length);
    std::printf("  naive explorer: reached=%d invalidated=%d travelled %.1f cm (omniscient %.1f cm), %u replans, "
                "%d ticks\n",
                r.reached, r.invalidated, r.travelled, truth.length, r.replans, r.ticks);
}

TEST_CASE("Memory.DynamicFogAgentDiscoversHiddenBarricade") {
    CorridorMap m;
    const DiscoveryRun r = runDiscovery(m, KnowledgeMode::KnownMap_DynamicFog, nullptr);
    CHECK(r.firstPlanThroughNorth);
    CHECK(r.invalidated);
    CHECK(r.reached);
    std::printf("  dynamic-fog agent: reached=%d travelled %.1f cm, %u replans, %d ticks\n", r.reached, r.travelled, r.replans,
                r.ticks);
}

TEST_CASE("Memory.SharedSquadMemoryAvoidsDestroyedBridge") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 10000, 4000, 0.0, 6);
    addFloor(geo, 0, 6000, 10000, 10000, 0.0, 6);
    addFloor(geo, 4500, 4000, 5500, 6000, 0.0, 4);  // main bridge
    addFloor(geo, 9000, 4000, 10000, 6000, 0.0, 4); // far bridge
    geo.build();
    UniformGravity g;
    DynamicObstacleSet truth;
    GroundNavMesh nav(geo, g, {}, &truth);
    nav.buildTilesInRegion(DAabb({-400, -400, -100}, {10400, 10400, 300}));
    ObstacleDesc wreck;
    wreck.center = {5000, 5000, 100};
    wreck.halfExtents = {550, 950, 100};
    wreck.state = ObstacleState::Destroyed;
    const ObstacleId bridge = truth.add(wreck);
    nav.syncObstacles();

    NavMemoryLayer baseMap("base"), squad("squad"), faction("faction"), aMem("A"), bMem("B"), cMem("C"), dMem("D");
    baseMap.setAllStaticKnown(true);
    auto makeView = [&](NavMemoryLayer* personal, NavMemoryLayer* l1, NavMemoryLayer* l2) {
        auto v = std::make_unique<LayeredKnowledgeView>(KnowledgeMode::KnownMap_DynamicFog, &truth);
        v->pushLayer(personal);
        if (l1) v->pushLayer(l1);
        if (l2) v->pushLayer(l2);
        v->pushLayer(&baseMap);
        return v;
    };
    auto crossesMainBridge = [](const std::vector<NavWaypoint>& w) {
        for (std::size_t i = 1; i < w.size(); ++i) {
            const DVec3& a = w[i - 1].position;
            const DVec3& b = w[i].position;
            if ((a.y - 5000) * (b.y - 5000) <= 0) {
                const double t = (5000 - a.y) / (b.y - a.y + 1e-10);
                const double x = a.x + (b.x - a.x) * t;
                if (x > 4400 && x < 5600) return true;
            }
        }
        return false;
    };
    auto plan = [&](const INavKnowledgeView* view) {
        AnytimePathfinder pf;
        pf.setDomain(&nav);
        PathRequestDesc rq;
        rq.start = {4000, 1000, 0};
        rq.goal = {4000, 9000, 0};
        rq.view = view;
        rq.profile.refineWindowTiles = 8;
        const PathRequestId id = pf.request(rq);
        for (int i = 0; i < 200 && pf.get(id)->stage != PathStage::Complete && pf.get(id)->stage != PathStage::Failed; ++i) pf.step(5.0);
        return pf.get(id)->refined;
    };

    // Scout A sees the wreck.
    const ObservationResult seen = observeArea(aMem, nav, {5000, 3500, 0}, 2000.0, 100.0, &truth);
    CHECK(seen.newlyBlocking.size() == 1 && seen.newlyBlocking[0] == bridge);
    auto viewC = makeView(&cMem, nullptr, nullptr);
    auto viewB = makeView(&bMem, &squad, &faction);
    const auto pathC0 = plan(viewC.get());
    const auto pathB0 = plan(viewB.get());
    REQUIRE(!pathC0.empty() && !pathB0.empty());
    CHECK(crossesMainBridge(pathC0)); // nobody told C
    CHECK(crossesMainBridge(pathB0)); // A has not reported yet
    // A reports to the squad: B avoids the bridge without ever seeing it.
    const MergeStats ms = mergeMemories(squad, aMem);
    CHECK(ms.obstaclesUpdated == 1 && ms.cellsAdded > 0);
    const auto pathB1 = plan(viewB.get());
    REQUIRE(!pathB1.empty());
    CHECK(!crossesMainBridge(pathB1));
    CHECK(waypointsLength(pathB1) > waypointsLength(pathB0) + 4000.0);
    CHECK(crossesMainBridge(plan(viewC.get()))); // C (not in the squad) still believes it is intact
    // Squad radio -> faction (hearsay, lower confidence) -> D avoids it too.
    MergePolicy hearsay;
    hearsay.confidenceScale = 0.9f;
    mergeMemories(faction, squad, hearsay);
    auto viewD = makeView(&dMem, &faction, nullptr);
    CHECK(!crossesMainBridge(plan(viewD.get())));
    CHECK(faction.obstacle(bridge)->confidence < 1.0f);
    // Older report (t=50, "bridge open") never overrides the newer one.
    NavMemoryLayer stale("stale");
    stale.setObstacle(bridge, KnownState::Open, 50.0);
    mergeMemories(squad, stale);
    CHECK(squad.obstacle(bridge)->state == KnownState::Destroyed);
    // Engineers repair it (truth) and E sees it at t=200: newer wins, B uses the bridge again.
    truth.setState(bridge, ObstacleState::Open);
    NavMemoryLayer eMem("E");
    observeArea(eMem, nav, {5000, 5000, 0}, 1500.0, 200.0, &truth);
    mergeMemories(squad, eMem);
    CHECK(squad.obstacle(bridge)->state == KnownState::Open);
    CHECK(crossesMainBridge(plan(viewB.get())));
    // Forgetting: the faction belief fades after many half-lives -> D optimistic again.
    DecayPolicy dp;
    dp.halfLifeSeconds = 60.0;
    const DecayStats ds = decayMemory(faction, 100.0 + 60.0 * 10.0, dp);
    CHECK(ds.obstaclesForgotten == 1 && faction.obstacle(bridge) == nullptr);
    CHECK(crossesMainBridge(plan(viewD.get())));
    std::printf("  squad memory: B path %.1f cm before report, %.1f cm after (avoids wreck), C %.1f cm\n",
                waypointsLength(pathB0), waypointsLength(pathB1), waypointsLength(pathC0));
}

TEST_CASE("Memory.FastEstimateRespectsKnowledge") {
    CorridorMap m;
    HpaGraph hpa(*m.nav);
    hpa.updateComponents();
    NavMemoryLayer personal;
    LayeredKnowledgeView naive(KnowledgeMode::NaiveExplorer, &m.obstacles);
    naive.pushLayer(&personal);
    const AgentProfile prof;
    FastEstimateResult r = quickPassabilityProbe(*m.nav, &hpa, {4700, 800, 0}, {4700, 8800, 0}, prof, &naive);
    CHECK(r.state == FeasibilityState::Uncertain_NeedsRefinement && r.usesUnknownTerritory);
    CHECK(r.initialDirection.y > 0.99f);
    CHECK_NEAR(naive.unknownCostMultiplier(), 0.8, 1e-6); // curious newcomer
    // After exploring around the start the immediate area is known.
    observeArea(personal, *m.nav, {4700, 800, 0}, 2000.0, 0.0, &m.obstacles);
    r = quickPassabilityProbe(*m.nav, &hpa, {4700, 800, 0}, {5000, 1400, 0}, prof, &naive);
    CHECK(r.state == FeasibilityState::LikelyPassable && !r.usesUnknownTerritory);
    LayeredKnowledgeView omni(KnowledgeMode::Omniscient, &m.obstacles);
    r = quickPassabilityProbe(*m.nav, &hpa, {4700, 800, 0}, {4700, 8800, 0}, prof, &omni);
    CHECK(r.state == FeasibilityState::LikelyPassable && !r.usesUnknownTerritory);
}

CYV_TEST_MAIN()
