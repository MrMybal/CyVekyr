// Jalon 1: predictive invokers (200 m/s), async + deterministic streaming with eviction,
// fast obstacle cutting / state toggles, moving nested LocalNavGrids and ZoneGraph lanes.

#include "TestHarness.h"

#include "cyvekyr/core/JobSystem.h"
#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/LocalNavGrid.h"
#include "cyvekyr/domains/ZoneGraph.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/pathfinding/FineSearch.h"
#include "cyvekyr/streaming/NavInvoker.h"
#include "cyvekyr/streaming/TileStreamer.h"

#include <cyskalyr/core/Math.h>
#include <cyskalyr/core/Angle.h>
#include <algorithm>
#include <cstring>

using cysokl::u8;
using cysokl::u32;
using cyskalyr::DQuat;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

using namespace cyvekyr;

namespace {

void addFloor(TriangleMeshProvider& p, double x0, double z0, double x1, double z1, double y, u32 sub = 4) {
    p.addQuad({x0, y, z0}, {x0, y, z1}, {x1, y, z1}, {x1, y, z0}, sub, sub);
}

struct NotBlockingFilter final : INavQueryFilter {
    [[nodiscard]] bool obstacleBlocks(ObstacleId) const override { return false; }
};

} // namespace

TEST_CASE("Invoker.PredictiveCone200mps") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 4096, 4096, 0.0, 1);
    geo.build();
    UniformGravity g;
    GroundNavMesh nav(geo, g);
    NavInvokerDesc d;
    d.position = {1000, 0, 2000};
    d.velocity = {200, 0, 0};
    d.radius = 48;
    NavInvoker fast(d);
    CHECK(fast.isPredictive());
    const double look = fast.lookAheadDistance();
    CHECK_NEAR(look, 200.0 * 2.0 + 200.0 * 200.0 / 24.0, 1e-6);
    const u8 level = fast.resolutionLevel(nav.maxLevel());
    CHECK(level == 2);
    std::vector<TileRequest> req;
    fast.collectRequests(nav, req);
    CHECK(!req.empty());
    double maxFwd = -1e9, minFwd = 1e9, maxLat = 0;
    bool sorted = std::is_sorted(req.begin(), req.end());
    for (const auto& r : req) {
        CHECK(r.key.level == level);
        const DAabb b = nav.tileBounds(r.key);
        const DVec3 c = b.center();
        maxFwd = std::max(maxFwd, c.x - d.position.x);
        minFwd = std::min(minFwd, c.x - d.position.x);
        maxLat = std::max(maxLat, cyskalyr::abs(c.z - d.position.z));
    }
    CHECK(sorted);
    CHECK_MSG(maxFwd >= look - 64.0, "forward %.0f look %.0f", maxFwd, look);
    CHECK_MSG(minFwd >= -(d.radius + 48.0), "backward %.0f", minFwd);
    CHECK_MSG(maxLat < look * cyskalyr::tan(fast.coneHalfAngleRad()) + 100.0, "lateral %.0f", maxLat);
    // Earlier tiles first: the first request is near the invoker.
    CHECK(distance(nav.tileBounds(req.front().key).center(), d.position) < 80.0);

    NavInvokerDesc slow = d;
    slow.velocity = {5, 0, 0};
    NavInvoker walker(slow);
    std::vector<TileRequest> req2;
    walker.collectRequests(nav, req2);
    CHECK(!walker.isPredictive());
    for (const auto& r : req2) {
        CHECK(r.key.level == 0);
        CHECK(distance(nav.tileBounds(r.key).center(), d.position) < d.radius + 48.0);
    }
    std::printf("  200 m/s: look-ahead %.0f m, level %u, %zu tiles (forward %.0f m); 5 m/s: %zu tiles\n", look, level,
                req.size(), maxFwd, req2.size());
}

TEST_CASE("Streamer.AsyncBuildCommitEvict") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 512, 512, 0.0);
    geo.build();
    UniformGravity g;
    GroundNavMesh nav(geo, g);
    TileStreamerConfig cfg;
    cfg.workerThreads = 3;
    cfg.evictAfterSeconds = 5.0;
    TileStreamer streamer(cfg);
    streamer.addDomain(&nav);
    NavInvokerDesc d;
    d.position = {100, 0, 100};
    d.radius = 40;
    const u32 inv = streamer.addInvoker(d);
    streamer.flush();
    const std::size_t first = nav.builtTileCount();
    CHECK(first >= 4);
    for (const auto& w : streamer.wanted()) CHECK(nav.isTileBuilt(w.key)); // every wanted tile is resident
    CHECK(nav.isTileBuilt(nav.tileAt({100, 0, 100})));
    CHECK(streamer.stats().pending == 0 && streamer.stats().inFlight == 0);
    CHECK(findFinePath(nav, {90, 0, 90}, {120, 0, 110}).found);
    // Move away: new tiles stream in, old ones are evicted after evictAfterSeconds.
    streamer.updateInvoker(inv, {420, 0, 420}, {});
    for (int i = 0; i < 8; ++i) {
        streamer.update(1.0);
        streamer.flush();
    }
    CHECK(nav.isTileBuilt(nav.tileAt({420, 0, 420})));
    CHECK(!nav.isTileBuilt(nav.tileAt({100, 0, 100})));
    CHECK(streamer.stats().evicted >= first);
    CHECK(streamer.stats().committed >= first * 2);
    std::printf("  committed %llu, evicted %llu, max build %.2f ms, last commit %.2f ms\n",
                static_cast<unsigned long long>(streamer.stats().committed),
                static_cast<unsigned long long>(streamer.stats().evicted), streamer.stats().maxBuildMs,
                streamer.stats().lastCommitMs);
}

TEST_CASE("Streamer.DeterministicModeThreadIndependent") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 256, 256, 0.0);
    for (int i = 0; i < 12; ++i) geo.addBox({20.0 + i * 18.0, 1.0, 60.0 + (i % 3) * 25.0}, {2.0, 1.0, 6.0});
    geo.build();
    UniformGravity g;
    SerialJobSystem serial;
    WorkStealingJobSystem pool(8);
    GroundNavMesh navA(geo, g), navB(geo, g);
    TileStreamerConfig cfg;
    cfg.deterministic = true;
    cfg.maxBuildsPerUpdate = 5;
    TileStreamer sa(cfg, &serial), sb(cfg, &pool);
    sa.addDomain(&navA);
    sb.addDomain(&navB);
    NavInvokerDesc d;
    d.position = {120, 0, 90};
    d.radius = 90;
    sa.addInvoker(d);
    sb.addInvoker(d);
    for (int i = 0; i < 3; ++i) {
        sa.update(0.1);
        sb.update(0.1);
        std::vector<TileKey> ka, kb;
        navA.builtTiles(ka);
        navB.builtTiles(kb);
        CHECK(ka == kb); // same tiles after every update, whatever the thread count
    }
    sa.flush();
    sb.flush();
    std::vector<TileKey> ka, kb;
    navA.builtTiles(ka);
    navB.builtTiles(kb);
    REQUIRE(ka == kb);
    for (const auto& k : ka) CHECK(navA.polyCount(k) == navB.polyCount(k));
    const FinePathResult ra = findFinePath(navA, {50, 0, 60}, {190, 0, 120});
    const FinePathResult rb = findFinePath(navB, {50, 0, 60}, {190, 0, 120});
    REQUIRE(ra.found && rb.found && ra.waypoints.size() == rb.waypoints.size());
    for (std::size_t i = 0; i < ra.waypoints.size(); ++i) CHECK(ra.waypoints[i].position == rb.waypoints[i].position);
}

TEST_CASE("Obstacles.FastCuttingAndStateToggle") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 64, 64, 0.0);
    geo.build();
    UniformGravity g;
    DynamicObstacleSet obstacles;
    GroundNavMesh nav(geo, g, {}, &obstacles);
    nav.buildTilesInRegion(DAabb({0, -1, 0}, {63.9, 2, 63.9}));
    const TileKey k = nav.tileAt({40, 0, 20});
    const u32 polysBefore = nav.polyCount(k);
    const DVec3 s{36, 0, 20}, e{52, 0, 20};
    const FinePathResult open0 = findFinePath(nav, s, e);
    REQUIRE(open0.found);
    // Barricade inside one tile.
    ObstacleDesc bar;
    bar.shape = ObstacleShape::Box;
    bar.center = {44, 1, 20};
    bar.halfExtents = {0.5, 1.0, 5.0};
    const ObstacleId id = obstacles.add(bar);
    const u32 cut = nav.syncObstacles();
    CHECK(cut >= 1);
    const double cutMs = nav.lastCutMs();
    CYV_CHECK_LATENCY(cutMs < 1.0, "cut %.3f ms", cutMs);
    CHECK(nav.polyCount(k) > polysBefore);
    const FinePathResult blocked = findFinePath(nav, s, e);
    REQUIRE(blocked.found);
    CHECK_MSG(blocked.length > open0.length + 2.0, "%.2f vs %.2f", blocked.length, open0.length);
    // An agent that does not know about the barricade still plans straight through it.
    NotBlockingFilter ignorant;
    const FinePathResult belief = findFinePath(nav, s, e, &ignorant);
    REQUIRE(belief.found);
    CHECK_NEAR(belief.length, open0.length, 0.05);
    // Opening (door) only flips the state: no re-cut needed.
    obstacles.setState(id, ObstacleState::Open);
    CHECK(nav.syncObstacles() == 0);
    CHECK_NEAR(findFinePath(nav, s, e).length, open0.length, 0.05);
    obstacles.setState(id, ObstacleState::Blocked);
    CHECK(findFinePath(nav, s, e).length > open0.length + 2.0);
    // Moving / removing re-cuts.
    obstacles.setTransform(id, {44, 1, 50}, {});
    CHECK(nav.syncObstacles() >= 1);
    CHECK_NEAR(findFinePath(nav, s, e).length, open0.length, 0.05);
    obstacles.remove(id);
    nav.syncObstacles();
    CHECK(nav.polyCount(k) == polysBefore);
    std::printf("  obstacle cut %.3f ms (%u tile), polys %u -> cut\n", cutMs, cut, polysBefore);
}

TEST_CASE("LocalNavGrid.MovingTrainWithNestedElevator") {
    TriangleMeshProvider interior;
    addFloor(interior, -20, -2, 20, 2, 0.0, 8);
    interior.addBox({0, 1, 1.2}, {1.0, 1.0, 0.8}); // seats / crates
    interior.addBox({8, 1, -1.2}, {1.0, 1.0, 0.8});
    interior.build();
    LocalNavGridSystem grids;
    LocalNavGridDesc train;
    train.frame.pose.translation = {1000, 50, -300};
    train.frame.pose.rotation = DQuat::fromAxisAngle(DVec3{0, 1, 0}, cyskalyr::radians(30.0));
    train.frame.linearVelocity = {50, 0, 10};
    train.localBounds = DAabb({-20, -1, -2}, {20, 3, 2});
    train.localGeometry = &interior;
    train.ground.tileSize = 16.0;
    train.ground.cellSize = 0.25;
    train.ground.agentRadius = 0.3;
    train.ground.origin = {-24, 0, -8};
    const u32 tid = grids.create(train);
    LocalNavGrid* t = grids.grid(tid);
    REQUIRE(t && t->ground());
    CHECK(t->buildAll() > 0);
    const FinePathResult p0 = findFinePath(*t->ground(), {-18, 0, 0}, {18, 0, 0});
    REQUIRE(p0.found);
    // Obstacle cutting inside the moving frame.
    ObstacleDesc crate;
    crate.center = {-6, 0.5, 0};
    crate.halfExtents = {0.5, 0.5, 2.5};
    crate.shape = ObstacleShape::Box;
    t->obstacles().add(crate);
    CHECK(t->ground()->syncObstacles() >= 1);
    CHECK(!findFinePath(*t->ground(), {-18, 0, 0}, {18, 0, 0}).found); // corridor blocked
    t->obstacles().remove(1);
    t->ground()->syncObstacles();
    // Move the train for 2 s: local paths are unchanged, world positions follow the frame.
    grids.step(2.0);
    const FinePathResult p1 = findFinePath(*t->ground(), {-18, 0, 0}, {18, 0, 0});
    REQUIRE(p1.found && p1.waypoints.size() == p0.waypoints.size());
    for (std::size_t i = 0; i < p0.waypoints.size(); ++i) CHECK(p0.waypoints[i].position == p1.waypoints[i].position);
    std::vector<NavWaypoint> world = p1.waypoints;
    grids.waypointsToWorld(tid, world);
    const DVec3 expectStart = DVec3{1100, 50, -280} + cyskalyr::rotate(train.frame.pose.rotation, p1.waypoints[0].position);
    CHECK(distance(world[0].position, expectStart) < 1e-9);
    // Nested elevator rising inside the train.
    LocalNavGridDesc lift;
    lift.parent = tid;
    lift.frame.pose.translation = {10, 0, 0};
    lift.frame.linearVelocity = {0, 2, 0};
    lift.localBounds = DAabb({-1, 0, -1}, {1, 3, 1});
    const u32 lid = grids.create(lift);
    const DVec3 inLift{0.2, 1.0, 0.1};
    const DVec3 w = grids.localToWorld(lid, inLift);
    CHECK(distance(grids.worldToLocal(lid, w), inLift) < 1e-9);
    CHECK(grids.innermostGridAt(w) == lid);
    CHECK(grids.innermostGridAt(grids.localToWorld(tid, {-15, 1, 0})) == tid);
    CHECK(grids.depth(lid) == 2);
    const DVec3 v = grids.pointVelocityWorld(lid, inLift);
    const DVec3 expectV = DVec3{50, 0, 10} + cyskalyr::rotate(train.frame.pose.rotation, DVec3{0, 2, 0});
    CHECK(distance(v, expectV) < 1e-9);
    grids.step(1.0);
    CHECK_NEAR(grids.localToWorld(lid, inLift).y - w.y, 2.0, 1e-9);
}

TEST_CASE("ZoneGraph.LanesRouting") {
    ZoneGraph zg;
    // Square loop A->B->C->D->A plus a two-way shortcut A<->C.
    const DVec3 A{0, 0, 0}, B{100, 0, 0}, C{100, 0, 100}, D{0, 0, 100};
    const LaneId ab = zg.addLane({{A, B}, 3.5f, false, 13.9f, 1});
    const LaneId bc = zg.addLane({{B, C}, 3.5f, false, 13.9f, 1});
    const LaneId cd = zg.addLane({{C, D}, 3.5f, false, 13.9f, 1});
    const LaneId da = zg.addLane({{D, A}, 3.5f, false, 13.9f, 1});
    const LaneId ac = zg.addLane({{A, {50, 0, 50}, C}, 3.0f, true, 8.0f, 2});
    CHECK(zg.reverseOf(ac) != kInvalidLane);
    CHECK(zg.autoConnect(0.5) >= 6);
    CHECK_NEAR(zg.laneLength(ac), cyskalyr::sqrt(2.0) * 100.0, 1e-9);
    std::vector<LaneId> route;
    double len = 0;
    const LaneLocation from = zg.nearest({50, 0, 1});
    CHECK(from.lane == ab);
    CHECK_NEAR(from.distance, 50.0, 1e-9);
    const LaneLocation to = zg.nearest({50, 0, 99});
    CHECK(to.lane == cd);
    REQUIRE(zg.findRoute(from, to, route, len));
    CHECK(route.front() == ab && route.back() == cd);
    CHECK_NEAR(len, 50.0 + 100.0 + 50.0, 1e-6);
    // From D to B: shortcut D->A then A->C (diagonal) is longer than D->A->B.
    REQUIRE(zg.findRoute(zg.nearest({0, 0, 60}), zg.nearest({100, 0, 40}), route, len));
    CHECK(route.size() >= 2);
    LaneCursor cur;
    int steps = 0;
    while (zg.advance(route, cur, 7.5) && steps < 1000) ++steps;
    CHECK(distance(zg.cursorPosition(route, cur), zg.positionAt(route.back(), zg.laneLength(route.back()))) < 1e-9);
    CHECK(zg.nearest({50, 0, 50}, 2).lane == ac || zg.nearest({50, 0, 50}, 2).lane == zg.reverseOf(ac));
    (void)bc;
    (void)da;
}

CYV_TEST_MAIN()
