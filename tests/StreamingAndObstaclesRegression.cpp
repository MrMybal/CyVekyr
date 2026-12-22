// Jalon 1: predictive invokers (200 m/s), async + deterministic streaming with eviction,
// fast obstacle cutting / state toggles, moving nested LocalNavGrids and ZoneGraph lanes.
// Frame: +X forward, +Y right, +Z up (left-handed), 1 unit = 1 cm.

#include "TestHarness.h"

#include "cyvekyr/core/JobSystem.h"
#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/LocalNavGrid.h"
#include "cyvekyr/domains/SurfaceNavGraph.h"
#include "cyvekyr/domains/VolumetricSvo.h"
#include "cyvekyr/domains/ZoneGraph.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/memory/KnowledgeView.h"
#include "cyvekyr/memory/NavMemory.h"
#include "cyvekyr/pathfinding/FineSearch.h"
#include "cyvekyr/streaming/NavInvoker.h"
#include "cyvekyr/streaming/TileStreamer.h"
#include "cyvekyr/world/NavWorld.h"

#include <cyskalyr/core/Math.h>
#include <cyskalyr/core/Angle.h>
#include <algorithm>
#include <chrono>
#include <cstring>
#include <set>
#include <thread>
#include <utility>

using cysokl::u8;
using cysokl::u32;
using cyskalyr::DQuat;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

using namespace cyvekyr;

namespace {

// Horizontal floor at height z spanning [x0, x1] x [y0, y1] (cm); this corner order gives the normal +Z.
void addFloor(TriangleMeshProvider& p, double x0, double y0, double x1, double y1, double z, u32 sub = 4) {
    p.addQuad({x0, y0, z}, {x1, y0, z}, {x1, y1, z}, {x0, y1, z}, sub, sub);
}

struct NotBlockingFilter final : INavQueryFilter {
    [[nodiscard]] bool obstacleBlocks(ObstacleId) const override { return false; }
};

/// The same numbers on every run.
struct PseudoRandom {
    u32 seed = 12345;
    double operator()(double max) {
        seed = seed * 1664525u + 1013904223u;
        return max * static_cast<double>(seed >> 8) / 16777216.0;
    }
};

/// Number of resident tiles that differ from those that a domain builds from the geometry as it is now.
template <typename Domain, typename... Args>
int tilesUnlike(const Domain& domain, Args&&... args) {
    Domain fresh(std::forward<Args>(args)...);
    std::vector<TileKey> tiles;
    domain.builtTiles(tiles);
    CHECK(!tiles.empty());
    for (const TileKey& k : tiles) CHECK(fresh.buildTileNow(k));
    int unlike = 0;
    for (const TileKey& k : tiles) {
        std::vector<FineNodeRef> a, b;
        domain.fineNodesInBox(domain.tileBounds(k), k.level, a);
        fresh.fineNodesInBox(fresh.tileBounds(k), k.level, b);
        std::sort(a.begin(), a.end());
        std::sort(b.begin(), b.end());
        bool same = a == b && domain.macroIslandCount(k) == fresh.macroIslandCount(k);
        for (std::size_t n = 0; same && n < a.size(); ++n) same = domain.fineNodePosition(a[n]) == fresh.fineNodePosition(b[n]);
        unlike += same ? 0 : 1;
    }
    return unlike;
}

/// A provider whose walls can be taken away. It does not say where, unless asked to.
struct ChangingGeometry final : INavGeometryProvider {
    TriangleMeshProvider with, without;
    bool wall = true;
    bool saysWhere = false;
    DAabb where{};
    cysokl::u64 changes = 1;
    [[nodiscard]] const TriangleMeshProvider& now() const { return wall ? with : without; }
    [[nodiscard]] DAabb worldBounds() const override { return now().worldBounds(); }
    void collectTriangles(const DAabb& region, std::vector<NavTriangle>& out) const override { now().collectTriangles(region, out); }
    [[nodiscard]] cysokl::u64 revision() const override { return changes; }
    [[nodiscard]] bool changedRegionsSince(cysokl::u64, std::vector<DAabb>& out) const override {
        if (saysWhere) out.push_back(where);
        return saysWhere;
    }
};

} // namespace

TEST_CASE("Invoker.PredictiveCone200mps") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 409600, 409600, 0.0, 1);
    geo.build();
    UniformGravity g;
    GroundNavMesh nav(geo, g);
    NavInvokerDesc d;
    d.position = {200000, 100000, 0};
    d.velocity = {0, 20000, 0};
    d.radius = 4800;
    NavInvoker fast(d);
    CHECK(fast.isPredictive());
    const double look = fast.lookAheadDistance();
    // v * lookAheadSeconds + v^2 / (2 * maxDeceleration), v = 20000 cm/s, maxDeceleration = 1200 cm/s^2.
    CHECK_NEAR(look, 20000.0 * 2.0 + 20000.0 * 20000.0 / 2400.0, 1e-4);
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
        maxFwd = std::max(maxFwd, c.y - d.position.y);
        minFwd = std::min(minFwd, c.y - d.position.y);
        maxLat = std::max(maxLat, cyskalyr::abs(c.x - d.position.x));
    }
    CHECK(sorted);
    CHECK_MSG(maxFwd >= look - 6400.0, "forward %.0f look %.0f", maxFwd, look);
    CHECK_MSG(minFwd >= -(d.radius + 4800.0), "backward %.0f", minFwd);
    CHECK_MSG(maxLat < look * cyskalyr::tan(fast.coneHalfAngleRad()) + 10000.0, "lateral %.0f", maxLat);
    // Earlier tiles first: the first request is near the invoker.
    CHECK(distance(nav.tileBounds(req.front().key).center(), d.position) < 8000.0);

    NavInvokerDesc slow = d;
    slow.velocity = {0, 500, 0};
    NavInvoker walker(slow);
    std::vector<TileRequest> req2;
    walker.collectRequests(nav, req2);
    CHECK(!walker.isPredictive());
    for (const auto& r : req2) {
        CHECK(r.key.level == 0);
        CHECK(distance(nav.tileBounds(r.key).center(), d.position) < d.radius + 4800.0);
    }
    std::printf("  200 m/s: look-ahead %.0f cm, level %u, %zu tiles (forward %.0f cm); 5 m/s: %zu tiles\n", look,
                level, req.size(), maxFwd, req2.size());
}

TEST_CASE("Streamer.AsyncBuildCommitEvict") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 51200, 51200, 0.0);
    geo.build();
    UniformGravity g;
    GroundNavMesh nav(geo, g);
    TileStreamerConfig cfg;
    cfg.workerThreads = 3;
    cfg.evictAfterSeconds = 5.0;
    TileStreamer streamer(cfg);
    streamer.addDomain(&nav);
    NavInvokerDesc d;
    d.position = {10000, 10000, 0};
    d.radius = 4000;
    const u32 inv = streamer.addInvoker(d);
    streamer.flush();
    const std::size_t first = nav.builtTileCount();
    CHECK(first >= 4);
    for (const auto& w : streamer.wanted()) CHECK(nav.isTileBuilt(w.key)); // every wanted tile is resident
    CHECK(nav.isTileBuilt(nav.tileAt({10000, 10000, 0})));
    CHECK(streamer.stats().pending == 0 && streamer.stats().inFlight == 0);
    CHECK(findFinePath(nav, {9000, 9000, 0}, {11000, 12000, 0}).found);
    // Move away: new tiles stream in, old ones are evicted after evictAfterSeconds.
    streamer.updateInvoker(inv, {42000, 42000, 0}, {});
    for (int i = 0; i < 8; ++i) {
        streamer.update(1.0);
        streamer.flush();
    }
    CHECK(nav.isTileBuilt(nav.tileAt({42000, 42000, 0})));
    CHECK(!nav.isTileBuilt(nav.tileAt({10000, 10000, 0})));
    CHECK(streamer.stats().evicted >= first);
    CHECK(streamer.stats().committed >= first * 2);
    std::printf("  committed %llu, evicted %llu, max build %.2f ms, last commit %.2f ms\n",
                static_cast<unsigned long long>(streamer.stats().committed),
                static_cast<unsigned long long>(streamer.stats().evicted), streamer.stats().maxBuildMs,
                streamer.stats().lastCommitMs);
}

TEST_CASE("Streamer.DeterministicModeThreadIndependent") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 25600, 25600, 0.0);
    for (int i = 0; i < 12; ++i) {
        geo.addBox({6000.0 + (i % 3) * 2500.0, 2000.0 + i * 1800.0, 100.0}, {600.0, 200.0, 100.0});
    }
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
    d.position = {9000, 12000, 0};
    d.radius = 9000;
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
    const FinePathResult ra = findFinePath(navA, {6000, 5000, 0}, {12000, 19000, 0});
    const FinePathResult rb = findFinePath(navB, {6000, 5000, 0}, {12000, 19000, 0});
    REQUIRE(ra.found && rb.found && ra.waypoints.size() == rb.waypoints.size());
    for (std::size_t i = 0; i < ra.waypoints.size(); ++i) CHECK(ra.waypoints[i].position == rb.waypoints[i].position);
}

// A1: INavGeometryProvider::revision() promised that the domains build again what changes. Nobody read it.
TEST_CASE("Geometry.WallBuiltOnTheWay") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 25590, 25590, 0.0);
    geo.build();
    NavWorldDesc desc;
    desc.geometry = &geo;
    desc.enableSurface = true;
    desc.enableVolumetric = true;
    desc.streaming.deterministic = true;
    NavWorld world(desc);
    INavDomain* domains[] = {world.ground(), world.surface(), world.volumetric()};
    for (INavDomain* d : domains) d->buildTilesInRegion(DAabb({3000, 3000, -100}, {16000, 12000, 1500}));
    world.update(1.0 / 60.0);
    const DVec3 from{5000, 8000, 0}, to{14000, 8000, 0};
    PathRequestDesc request;
    request.start = from;
    request.goal = to;
    const PathRequestId path = world.requestPath(request);
    const auto follow = [&] { // up to the goal, or to the end of the window
        for (int i = 0; i < 200; ++i) {
            world.update(1.0 / 60.0);
            const PathStage stage = world.pathfinder().get(path)->stage;
            if (stage == PathStage::Complete || stage == PathStage::Refined) break;
        }
        return world.pathfinder().get(path);
    };
    const PathState* s = follow();
    REQUIRE(s->stage == PathStage::Complete);
    REQUIRE(s->refined.size() == 2);
    cysokl::u64 before[3], farBefore[3];
    for (int d = 0; d < 3; ++d) {
        before[d] = domains[d]->revision();
        farBefore[d] = domains[d]->tileRevision(domains[d]->tileAt({4000, 4000, 0}));
    }

    geo.addBox({9000, 8000, 300}, {50, 3000, 300}); // 60 m of wall
    geo.build();
    for (int i = 0; i < 20; ++i) world.update(1.0 / 60.0);
    CHECK(world.streamer().stats().pending == 0);
    for (int d = 0; d < 3; ++d) {
        CHECK_MSG(domains[d]->revision() > before[d], "domain %d did not change", d);
        CHECK_MSG(domains[d]->tileRevision(domains[d]->tileAt({4000, 4000, 0})) == farBefore[d], "domain %d: far tile built again", d);
        std::vector<TileKey> outdated;
        domains[d]->outdatedTiles(outdated);
        CHECK(outdated.empty());
    }
    const UniformGravity up;
    CHECK(tilesUnlike(*world.ground(), geo, up) == 0);
    CHECK(tilesUnlike(*world.surface(), geo) == 0);
    CHECK(tilesUnlike(*world.volumetric(), geo) == 0);
    CHECK(!world.ground()->lineOfSight(from, to, nullptr));
    CHECK(!world.volumetric()->lineOfSight(from + DVec3{0, 0, 200}, to + DVec3{0, 0, 200}, nullptr));
    s = follow();
    REQUIRE(s->stage == PathStage::Refined || s->stage == PathStage::Complete);
    REQUIRE(s->refined.size() > 2);
    for (std::size_t i = 1; i < s->refined.size(); ++i) {
        CHECK(world.ground()->lineOfSight(s->refined[i - 1].position, s->refined[i].position, nullptr));
    }
    CHECK((s->flags & PathFlag_PathInvalidatedByDiscovery) != 0);
    // Away from the way: the path stays as it is.
    const u32 version = s->version;
    geo.addBox({5000, 4500, 100}, {100, 100, 100});
    geo.build();
    for (int i = 0; i < 20; ++i) world.update(1.0 / 60.0);
    CHECK(world.pathfinder().get(path)->version == version);
}

TEST_CASE("Geometry.WallTakenAway") {
    for (const bool saysWhere : {false, true}) {
        ChangingGeometry geo;
        for (TriangleMeshProvider* g : {&geo.with, &geo.without}) addFloor(*g, 0, 0, 12790, 12790, 0.0);
        geo.with.addBox({6000, 6400, 300}, {50, 5000, 300});
        geo.with.setWorldBounds(DAabb({0, 0, -400}, {12790, 12790, 1000}));
        geo.without.setWorldBounds(DAabb({0, 0, -400}, {12790, 12790, 1000}));
        geo.with.build();
        geo.without.build();
        geo.saysWhere = saysWhere;
        geo.where = DAabb({5950, 1400, 0}, {6050, 11400, 600});
        const UniformGravity up;
        GroundNavMesh ground(geo, up);
        SurfaceNavGraph surface(geo);
        VolumetricSvo svo(geo);
        for (INavDomain* d : {static_cast<INavDomain*>(&ground), static_cast<INavDomain*>(&surface), static_cast<INavDomain*>(&svo)}) {
            d->buildTilesInRegion(geo.worldBounds());
            CHECK(d->rebuildOutdatedTiles() == 0);
        }
        CHECK(findFinePath(ground, {1000, 6400, 0}, {11000, 6400, 0}).length > 13000.0);
        geo.wall = false;
        ++geo.changes;
        for (INavDomain* d : {static_cast<INavDomain*>(&ground), static_cast<INavDomain*>(&surface), static_cast<INavDomain*>(&svo)}) {
            const std::size_t tiles = d->builtTileCount();
            const u32 rebuilt = d->rebuildOutdatedTiles();
            CHECK_MSG(saysWhere ? rebuilt > 0 && rebuilt < tiles : rebuilt == tiles, "%u of %zu tiles built again", rebuilt, tiles);
            CHECK(d->rebuildOutdatedTiles() == 0);
        }
        CHECK_NEAR(findFinePath(ground, {1000, 6400, 0}, {11000, 6400, 0}).length, 10000.0, 50.0);
        CHECK(tilesUnlike(ground, geo, up) == 0);
        CHECK(tilesUnlike(surface, geo) == 0);
        CHECK(tilesUnlike(svo, geo) == 0);
    }
}

// A destination that the geometry encloses is asked for again when it opens.
TEST_CASE("Geometry.RefusedPathFindsItsWayOnceTheWallIsGone") {
    ChangingGeometry geo;
    for (TriangleMeshProvider* g : {&geo.with, &geo.without}) addFloor(*g, 0, 0, 12790, 12790, 0.0);
    geo.with.addBox({6000, 6400, 300}, {50, 6500, 300});
    geo.with.build();
    geo.without.build();
    NavWorldDesc desc;
    desc.geometry = &geo;
    desc.streaming.deterministic = true;
    NavWorld world(desc);
    world.ground()->buildTilesInRegion(geo.worldBounds());
    world.update(1.0 / 60.0);
    PathRequestDesc request;
    request.start = {1000, 6400, 0};
    request.goal = {11000, 6400, 0};
    const PathRequestId path = world.requestPath(request);
    for (int i = 0; i < 60; ++i) world.update(1.0 / 60.0);
    CHECK(world.pathfinder().get(path)->stage == PathStage::Failed);
    geo.wall = false;
    ++geo.changes;
    for (int i = 0; i < 120; ++i) world.update(1.0 / 60.0);
    CHECK(world.pathfinder().get(path)->stage == PathStage::Complete);
}

// What lands on a path beyond the tiles that are still resident counts too, at once for an obstacle, and for a wall
// once its tile is there again.
TEST_CASE("Geometry.PathsOverEvictedTiles") {
    for (const LocomotionDomain kind : {LocomotionDomain::Ground, LocomotionDomain::Volumetric3D}) {
        const bool air = kind == LocomotionDomain::Volumetric3D;
        const double h = air ? 3000.0 : 0.0;
        for (const bool wall : {false, true}) {
            ChangingGeometry geo;
            for (TriangleMeshProvider* g : {&geo.with, &geo.without}) {
                addFloor(*g, 0, 0, 25590, 6390, 0.0);
                g->setWorldBounds(DAabb({10, 10, -100}, {25590, 6390, 6300}));
            }
            geo.with.addBox({16000, 3000, h}, {200, 1000, 1000});
            geo.with.build();
            geo.without.build();
            geo.wall = false;
            geo.saysWhere = true;
            geo.where = DAabb({15800, 2000, h - 1000}, {16200, 4000, h + 1000});
            NavWorldDesc desc;
            desc.geometry = &geo;
            desc.enableGround = !air;
            desc.enableVolumetric = air;
            desc.streaming.deterministic = true;
            NavWorld world(desc);
            INavDomain& domain = *world.domain(kind);
            (void)domain.buildTilesInRegion(geo.worldBounds());
            PathRequestDesc request;
            request.start = {1000, 3000, h};
            request.goal = {24000, 3000, h};
            request.profile.domain = kind;
            request.profile.refineWindowTiles = 20;
            const PathRequestId path = world.requestPath(request);
            for (int i = 0; i < 60; ++i) world.update(1.0 / 60.0);
            const PathState* s = world.pathfinder().get(path);
            REQUIRE(s->stage == PathStage::Complete && s->refined.size() == 2);
            std::vector<TileKey> tiles;
            domain.builtTiles(tiles);
            for (const TileKey& k : tiles) {
                if (domain.tileBounds(k).lower.x > 12000.0) domain.evictTile(k);
            }
            for (int i = 0; i < 5; ++i) world.update(1.0 / 60.0);
            CHECK(s->stage == PathStage::Complete && s->replans == 0); // nothing has changed there
            if (wall) {
                geo.wall = true;
                ++geo.changes;
                for (int i = 0; i < 5; ++i) world.update(1.0 / 60.0);
                (void)domain.buildTilesInRegion(geo.worldBounds());
            } else {
                ObstacleDesc crate;
                crate.center = {16000, 3000, h + 95.0};
                crate.halfExtents = {200, 1000, 100};
                (void)world.obstacles().add(crate);
            }
            for (int i = 0; i < 120; ++i) world.update(1.0 / 60.0);
            CHECK_MSG((s->flags & PathFlag_PathInvalidatedByDiscovery) != 0, "%s, wall %d: not seen", toString(kind), wall);
            CHECK(s->stage == PathStage::Complete && s->refined.size() > 2);
            for (std::size_t i = 1; i < s->refined.size(); ++i) {
                CHECK(domain.lineOfSight(s->refined[i - 1].position, s->refined[i].position, nullptr));
            }
        }
    }
}

// The world grows, then shrinks: macro graphs and flow fields follow its bounds.
TEST_CASE("Geometry.WorldThatGrows") {
    ChangingGeometry geo;
    addFloor(geo.without, 0, 0, 6390, 6390, 0.0);
    addFloor(geo.with, 0, 0, 25590, 6390, 0.0);
    geo.with.build();
    geo.without.build();
    geo.wall = false;
    const UniformGravity up;
    GroundNavMesh ground(geo, up);
    SurfaceNavGraph surface(geo);
    VolumetricSvo svo(geo);
    for (INavDomain* d : {static_cast<INavDomain*>(&ground), static_cast<INavDomain*>(&surface), static_cast<INavDomain*>(&svo)}) {
        geo.wall = false;
        ++geo.changes;
        (void)d->syncGeometry();
        d->buildTilesInRegion(geo.worldBounds());
        const DVec3 far{24000, 3000, 0};
        const TileKey place = d->tileAt(far);
        CHECK(!d->tileInWorld(place));
        HpaGraph graph(*d);
        (void)graph.updateComponents();
        FlowFieldManager fields;
        const FlowFieldId id = fields.create(*d, {1000, 3000, 0});
        const std::size_t small = fields.get(id)->macroNodeCount();
        for (const bool grown : {true, false, true}) {
            geo.wall = grown;
            ++geo.changes;
            (void)d->rebuildOutdatedTiles();
            (void)graph.updateComponents();
            CHECK(fields.refreshStale() == 1);
            CHECK(d->tileInWorld(place) == grown);
            CHECK_MSG(grown ? fields.get(id)->macroNodeCount() > small : fields.get(id)->macroNodeCount() == small,
                      "domain %d: %zu macro nodes, %zu at first", static_cast<int>(d->kind()), fields.get(id)->macroNodeCount(), small);
            if (!grown) continue;
            CHECK(d->buildTileNow(place));
            NavLocation there;
            CHECK(d->locate(far, 200.0, there));
            (void)graph.updateComponents();
            MacroNodeId a, b;
            CHECK(d->locateMacro({1000, 3000, 0}, a));
            CHECK(d->locateMacro(far, b));
            CHECK(!graph.definitelyDisconnected(a, b, true));
        }
    }
}

// The builders read the geometry on their own threads.
TEST_CASE("Geometry.ChangedWhileTilesAreBuilt") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 51190, 51190, 0.0);
    geo.build();
    const UniformGravity up;
    GroundNavMesh ground(geo, up);
    TileStreamerConfig cfg;
    cfg.workerThreads = 3;
    TileStreamer streamer(cfg);
    streamer.addDomain(&ground);
    NavInvokerDesc d;
    d.position = {25000, 25000, 0};
    d.radius = 12000;
    (void)streamer.addInvoker(d);
    PseudoRandom random;
    for (int i = 0; i < 12; ++i) {
        streamer.update(0.01);
        std::this_thread::sleep_for(std::chrono::milliseconds(i % 4));
        streamer.waitForBuilds();
        geo.addBox({14000 + random(22000), 14000 + random(22000), 100}, {400, 200, 100});
        geo.build();
    }
    streamer.flush();
    CHECK(ground.builtTileCount() > 30);
    CHECK(tilesUnlike(ground, geo, up) == 0);
}

TEST_CASE("Obstacles.FastCuttingAndStateToggle") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 6400, 6400, 0.0);
    geo.build();
    UniformGravity g;
    DynamicObstacleSet obstacles;
    GroundNavMesh nav(geo, g, {}, &obstacles);
    nav.buildTilesInRegion(DAabb({0, 0, -100}, {6390, 6390, 200}));
    const TileKey k = nav.tileAt({2000, 4000, 0});
    const u32 polysBefore = nav.polyCount(k);
    const DVec3 s{2000, 3600, 0}, e{2000, 5200, 0};
    const FinePathResult open0 = findFinePath(nav, s, e);
    REQUIRE(open0.found);
    // Barricade inside one tile.
    ObstacleDesc bar;
    bar.shape = ObstacleShape::Box;
    bar.center = {2000, 4400, 100};
    bar.halfExtents = {500, 50, 100};
    const ObstacleId id = obstacles.add(bar);
    const u32 cut = nav.syncObstacles();
    CHECK(cut >= 1);
    const double cutMs = nav.lastCutMs();
    CYV_CHECK_LATENCY(cutMs < 1.0, "cut %.3f ms", cutMs);
    CHECK(nav.polyCount(k) > polysBefore);
    const FinePathResult blocked = findFinePath(nav, s, e);
    REQUIRE(blocked.found);
    CHECK_MSG(blocked.length > open0.length + 200.0, "%.2f vs %.2f", blocked.length, open0.length);
    // An agent that does not know about the barricade still plans straight through it.
    NotBlockingFilter ignorant;
    const FinePathResult belief = findFinePath(nav, s, e, &ignorant);
    REQUIRE(belief.found);
    CHECK_NEAR(belief.length, open0.length, 5.0);
    // Opening (door) only flips the state: no re-cut needed.
    obstacles.setState(id, ObstacleState::Open);
    CHECK(nav.syncObstacles() == 0);
    CHECK_NEAR(findFinePath(nav, s, e).length, open0.length, 5.0);
    obstacles.setState(id, ObstacleState::Blocked);
    CHECK(findFinePath(nav, s, e).length > open0.length + 200.0);
    // Moving / removing re-cuts.
    obstacles.setTransform(id, {5000, 4400, 100}, {});
    CHECK(nav.syncObstacles() >= 1);
    CHECK_NEAR(findFinePath(nav, s, e).length, open0.length, 5.0);
    obstacles.remove(id);
    nav.syncObstacles();
    CHECK(nav.polyCount(k) == polysBefore);
    std::printf("  obstacle cut %.3f ms (%u tile), polys %u -> cut\n", cutMs, cut, polysBefore);
}

// O2: finding the obstacles near a place read all of them.
TEST_CASE("Obstacles.FindingThemDoesNotReadThemAll") {
    PseudoRandom random;
    double us[2] = {1e300, 1e300};
    u32 found = 0;
    for (int run = 0; run < 2; ++run) {
        DynamicObstacleSet set;
        for (u32 i = 0; i < (run == 0 ? 100u : 10000u); ++i) {
            ObstacleDesc d;
            d.center = {random(20000), random(20000), random(20000)};
            CHECK(set.add(d) == i + 1);
        }
        for (int repeat = 0; repeat < 15; ++repeat) { // the fastest one: other programs only make it slower
            const auto t0 = std::chrono::steady_clock::now();
            for (u32 i = 0; i < 500; ++i) {
                const DVec3 p{random(20000), random(20000), random(20000)};
                found += set.segmentHit(p, p + DVec3{300, 0, 0}, 50.0, [](ObstacleId) { return true; }) != kNoObstacle ? 1u : 0u;
                found += set.firstOverlapping(DAabb(p, p + DVec3{100, 100, 100}), 50.0) != kNoObstacle ? 1u : 0u;
            }
            us[run] = std::min(us[run], std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count() / 1000.0);
        }
    }
    CHECK(found > 0);
    std::printf("  %.2f us with 10 000 obstacles, %.2f us with 100\n", us[1], us[0]);
    CHECK_MSG(us[1] < us[0] * 25.0, "%.2f us with 10 000 obstacles, %.2f us with 100", us[1], us[0]);
}

// B19: the number of a door that is gone was given to the next one, with all that agents remember of it.
TEST_CASE("Obstacles.NumbersAreNotUsedAgain") {
    DynamicObstacleSet set;
    ObstacleDesc d;
    const ObstacleId first = set.add(d);
    CHECK(first == 1);
    NavMemoryLayer memory;
    LayeredKnowledgeView view(KnowledgeMode::KnownMap_DynamicFog, &set);
    REQUIRE(view.pushLayer(&memory));
    (void)memory.setObstacle(first, KnownState::Blocked, 1.0);
    CHECK(set.remove(first));
    d.center = {9000, 0, 0};
    d.state = ObstacleState::Open;
    const ObstacleId second = set.add(d);
    CHECK_MSG(second != first && !view.obstacleBlocks(second), "door %u never seen, believed closed like door %u", second, first);
    // Those who still hold the old number do not reach the new door.
    CHECK(!set.exists(first) && set.get(first) == nullptr && !set.blocks(first));
    CHECK(!set.setState(first, ObstacleState::Blocked) && !set.setTransform(first, {}, {}) && !set.remove(first));
    CHECK(set.exists(second) && set.state(second) == ObstacleState::Open && set.size() == 1);

    // However long the game lasts; what is looked up stays small, whatever was removed.
    std::set<ObstacleId> given{first, second};
    ObstacleId last = second;
    u32 slots = 0;
    for (int i = 0; i < 20000; ++i) {
        REQUIRE(set.remove(last));
        last = set.add(d);
        REQUIRE(last != kNoObstacle && given.insert(last).second);
        slots = std::max(slots, last & ((1u << 22) - 1));
        CHECK(set.firstOverlapping(DAabb({8990, -10, -10}, {9010, 10, 10}), 0.0) == last);
    }
    CHECK_MSG(slots < 40, "%u slots for one obstacle at a time", slots);
}

// O2: the same obstacles as when they were all read, whatever was added, moved and removed before.
TEST_CASE("Obstacles.FindingThemMissesNone") {
    PseudoRandom random;
    DynamicObstacleSet set;
    std::vector<ObstacleId> live, got, expected;
    std::set<ObstacleId> given;
    const auto shape = [&](ObstacleDesc& d) {
        d.shape = static_cast<ObstacleShape>(static_cast<u8>(random(2.999)));
        d.center = {random(20000), random(20000), random(3000)};
        const double size = random(10) < 1.0 ? 4000.0 : 200.0; // a few large ones
        d.halfExtents = {10 + random(size), 10 + random(size), 10 + random(size)};
        d.radius = 10 + random(size);
        d.halfHeight = 10 + random(size);
        d.state = random(3) < 1.0 ? ObstacleState::Open : ObstacleState::Blocked;
    };
    u32 hits = 0;
    for (int step = 0; step < 3000; ++step) {
        const double what = random(10);
        ObstacleDesc d;
        shape(d);
        if (live.size() < 20 || (what < 4.0 && live.size() < 400)) {
            const ObstacleId id = set.add(d);
            CHECK(id != kNoObstacle && given.insert(id).second); // a number that no other obstacle ever had
            live.insert(std::lower_bound(live.begin(), live.end(), id), id);
        } else if (what < 6.0) {
            const std::size_t i = static_cast<std::size_t>(random(static_cast<double>(live.size())));
            CHECK(set.remove(live[i]));
            live.erase(live.begin() + static_cast<std::ptrdiff_t>(i));
        } else {
            CHECK(set.setTransform(live[static_cast<std::size_t>(random(static_cast<double>(live.size())))], d.center, d.rotation));
        }
        const DVec3 p{random(20000), random(20000), random(3000)};
        const DVec3 q = p + DVec3{random(3000) - 1500, random(3000) - 1500, random(300)};
        DAabb box;
        box.expand(p);
        box.expand(q);
        got.clear();
        expected.clear();
        set.query(box, got);
        ObstacleId overlapping = kNoObstacle, blocking = kNoObstacle, onSegment = kNoObstacle;
        for (const ObstacleId id : live) {
            if (cyskalyr::overlaps(set.bounds(id), box)) expected.push_back(id);
            if (!set.touches(id, box, 30.0)) continue;
            if (overlapping == kNoObstacle) overlapping = id;
            if (blocking == kNoObstacle && set.blocks(id)) blocking = id;
        }
        for (const ObstacleId id : live) { // on its own, an obstacle has nothing to hide behind
            if (onSegment == kNoObstacle && set.segmentHit(p, q, 30.0, [&](ObstacleId o) { return o == id; }) == id) onSegment = id;
        }
        hits += onSegment != kNoObstacle ? 1u : 0u;
        CHECK(got == expected);
        CHECK(set.firstOverlapping(box, 30.0) == overlapping);
        CHECK(set.firstOverlapping(box, 30.0, true) == blocking);
        CHECK(set.segmentHit(p, q, 30.0, [](ObstacleId) { return true; }) == onSegment);
    }
    CHECK_MSG(hits > 300 && hits < 2900, "%u segments hit something", hits);
}

TEST_CASE("LocalNavGrid.MovingTrainWithNestedElevator") {
    TriangleMeshProvider interior;
    addFloor(interior, -200, -2000, 200, 2000, 0.0, 8);
    interior.addBox({120, 0, 100}, {80, 100, 100}); // seats / crates
    interior.addBox({-120, 800, 100}, {80, 100, 100});
    interior.build();
    LocalNavGridSystem grids;
    LocalNavGridDesc train;
    train.frame.pose.translation = {-30000, 100000, 5000};
    train.frame.pose.rotation = DQuat::fromAxisAngle(DVec3{0, 0, 1}, cyskalyr::radians(30.0));
    train.frame.linearVelocity = {1000, 5000, 0};
    train.localBounds = DAabb({-200, -2000, -100}, {200, 2000, 300});
    train.localGeometry = &interior;
    train.ground.tileSize = 1600.0;
    train.ground.cellSize = 25.0;
    train.ground.agentRadius = 30.0;
    train.ground.origin = {-800, -2400, 0};
    const u32 tid = grids.create(train);
    LocalNavGrid* t = grids.grid(tid);
    REQUIRE(t && t->ground());
    CHECK(t->buildAll() > 0);
    const FinePathResult p0 = findFinePath(*t->ground(), {0, -1800, 0}, {0, 1800, 0});
    REQUIRE(p0.found);
    // Obstacle cutting inside the moving frame.
    ObstacleDesc crate;
    crate.center = {0, -600, 50};
    crate.halfExtents = {250, 50, 50};
    crate.shape = ObstacleShape::Box;
    t->obstacles().add(crate);
    CHECK(t->ground()->syncObstacles() >= 1);
    CHECK(!findFinePath(*t->ground(), {0, -1800, 0}, {0, 1800, 0}).found); // corridor blocked
    t->obstacles().remove(1);
    t->ground()->syncObstacles();
    // Move the train for 2 s: local paths are unchanged, world positions follow the frame.
    grids.step(2.0);
    const FinePathResult p1 = findFinePath(*t->ground(), {0, -1800, 0}, {0, 1800, 0});
    REQUIRE(p1.found && p1.waypoints.size() == p0.waypoints.size());
    for (std::size_t i = 0; i < p0.waypoints.size(); ++i) CHECK(p0.waypoints[i].position == p1.waypoints[i].position);
    std::vector<NavWaypoint> world = p1.waypoints;
    grids.waypointsToWorld(tid, world);
    const DVec3 expectStart =
        DVec3{-28000, 110000, 5000} + cyskalyr::rotate(train.frame.pose.rotation, p1.waypoints[0].position);
    CHECK(distance(world[0].position, expectStart) < 1e-7);
    // Nested elevator rising inside the train.
    LocalNavGridDesc lift;
    lift.parent = tid;
    lift.frame.pose.translation = {0, 1000, 0};
    lift.frame.linearVelocity = {0, 0, 200};
    lift.localBounds = DAabb({-100, -100, 0}, {100, 100, 300});
    const u32 lid = grids.create(lift);
    const DVec3 inLift{10, 20, 100};
    const DVec3 w = grids.localToWorld(lid, inLift);
    CHECK(distance(grids.worldToLocal(lid, w), inLift) < 1e-7);
    CHECK(grids.innermostGridAt(w) == lid);
    CHECK(grids.innermostGridAt(grids.localToWorld(tid, {0, -1500, 100})) == tid);
    CHECK(grids.depth(lid) == 2);
    const DVec3 v = grids.pointVelocityWorld(lid, inLift);
    const DVec3 expectV = DVec3{1000, 5000, 0} + cyskalyr::rotate(train.frame.pose.rotation, DVec3{0, 0, 200});
    CHECK(distance(v, expectV) < 1e-7);
    grids.step(1.0);
    CHECK_NEAR(grids.localToWorld(lid, inLift).z - w.z, 200.0, 1e-7);
}

TEST_CASE("ZoneGraph.LanesRouting") {
    ZoneGraph zg;
    // Square loop A->B->C->D->A plus a two-way shortcut A<->C.
    const DVec3 A{0, 0, 0}, B{0, 10000, 0}, C{10000, 10000, 0}, D{10000, 0, 0};
    const LaneId ab = zg.addLane({{A, B}, 350.0f, false, 1390.0f, 1});
    const LaneId bc = zg.addLane({{B, C}, 350.0f, false, 1390.0f, 1});
    const LaneId cd = zg.addLane({{C, D}, 350.0f, false, 1390.0f, 1});
    const LaneId da = zg.addLane({{D, A}, 350.0f, false, 1390.0f, 1});
    const LaneId ac = zg.addLane({{A, {5000, 5000, 0}, C}, 300.0f, true, 800.0f, 2});
    CHECK(zg.reverseOf(ac) != kInvalidLane);
    CHECK(zg.autoConnect(50.0) >= 6);
    CHECK_NEAR(zg.laneLength(ac), cyskalyr::sqrt(2.0) * 10000.0, 1e-7);
    std::vector<LaneId> route;
    double len = 0;
    const LaneLocation from = zg.nearest({100, 5000, 0});
    CHECK(from.lane == ab);
    CHECK_NEAR(from.distance, 5000.0, 1e-7);
    const LaneLocation to = zg.nearest({9900, 5000, 0});
    CHECK(to.lane == cd);
    REQUIRE(zg.findRoute(from, to, route, len));
    CHECK(route.front() == ab && route.back() == cd);
    CHECK_NEAR(len, 5000.0 + 10000.0 + 5000.0, 1e-4);
    // From D to B: shortcut D->A then A->C (diagonal) is longer than D->A->B.
    REQUIRE(zg.findRoute(zg.nearest({6000, 0, 0}), zg.nearest({4000, 10000, 0}), route, len));
    CHECK(route.size() >= 2);
    LaneCursor cur;
    int steps = 0;
    while (zg.advance(route, cur, 750.0) && steps < 1000) ++steps;
    CHECK(distance(zg.cursorPosition(route, cur), zg.positionAt(route.back(), zg.laneLength(route.back()))) < 1e-7);
    CHECK(zg.nearest({5000, 5000, 0}, 2).lane == ac || zg.nearest({5000, 5000, 0}, 2).lane == zg.reverseOf(ac));
    (void)bc;
    (void)da;
}

CYV_TEST_MAIN()
