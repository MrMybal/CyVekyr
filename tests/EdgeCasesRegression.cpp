// Shapes and positions that the ordinary scenes do not have: wide turns, huge triangles, goals behind the agent.
// Cyngine frame: +X forward, +Y right, +Z up, left-handed, 1 unit = 1 cm.

#include "TestHarness.h"

#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/SurfaceNavGraph.h"
#include "cyvekyr/domains/VolumetricSvo.h"
#include "cyvekyr/domains/ZoneGraph.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/geometry/NavGeometryProvider.h"
#include "cyvekyr/pathfinding/FineSearch.h"
#include "cyvekyr/world/NavWorld.h"

#include <cyskalyr/core/Math.h>

#include <algorithm>

using cyskalyr::DAabb;
using cyskalyr::DVec3;
using cysokl::u32;

using namespace cyvekyr;

namespace {

void addFloor(TriangleMeshProvider& geo, double size) {
    geo.addQuad({0, 0, 0}, {size, 0, 0}, {size, size, 0}, {0, size, 0}, 4, 4);
}

NavWorldDesc deterministicWorld(const TriangleMeshProvider& geo) {
    NavWorldDesc d;
    d.geometry = &geo;
    d.streaming.deterministic = true;
    return d;
}

int blockedSegments(const INavDomain& domain, const std::vector<NavWaypoint>& w) {
    int n = 0;
    for (std::size_t i = 1; i < w.size(); ++i) n += domain.lineOfSight(w[i - 1].position, w[i].position, nullptr) ? 0 : 1;
    return n;
}

} // namespace

// B13: corners were rounded after the search, straight through the walls.
TEST_CASE("EdgeCases.WideTurnsAvoidWalls") {
    TriangleMeshProvider geo;
    addFloor(geo, 6400);
    geo.addBox({3200, 1500, 3200}, {25, 1500, 3200}); // the way round is at y > 3000
    geo.setWorldBounds(DAabb({0, 0, -100}, {6399, 6399, 6399}));
    geo.build();
    for (const LocomotionDomain kind : {LocomotionDomain::Ground, LocomotionDomain::Volumetric3D}) {
        const bool air = kind == LocomotionDomain::Volumetric3D;
        for (const float radius : {0.0f, 20.0f, 200.0f, 600.0f, 1500.0f, 15000.0f}) {
            NavWorldDesc desc = deterministicWorld(geo);
            desc.enableGround = !air;
            desc.enableVolumetric = air;
            NavWorld world(desc);
            PathRequestDesc rq;
            rq.start = {2200, 300, air ? 1500.0 : 0.0};
            rq.goal = {4200, 300, air ? 1500.0 : 0.0};
            rq.profile.domain = kind;
            rq.profile.minTurnRadius = radius;
            rq.profile.refineWindowTiles = 8;
            const PathState* s = world.pathfinder().get(world.requestPath(rq));
            for (int i = 0; i < 200 && s->stage != PathStage::Complete && s->stage != PathStage::Failed; ++i) world.update(1.0 / 60.0);
            REQUIRE(s->stage == PathStage::Complete);
            CHECK_MSG(blockedSegments(*world.domain(kind), s->refined) == 0, "%s, radius %.0f: %d segment(s) in the wall", toString(kind),
                      radius, blockedSegments(*world.domain(kind), s->refined));
            const bool tight = (s->flags & PathFlag_TightTurns) != 0;
            const auto marked = std::count_if(s->refined.begin(), s->refined.end(),
                                              [](const NavWaypoint& w) { return (w.flags & Waypoint_TightTurn) != 0; });
            CHECK_MSG(tight == (marked > 0), "%s, radius %.0f: flag %d, %d point(s)", toString(kind), radius, tight, static_cast<int>(marked));
            if (radius >= 1500.0f) CHECK_MSG(tight, "%s, radius %.0f: an impossible turn is not reported", toString(kind), radius);
            if (radius <= 20.0f) CHECK_MSG(!tight, "%s, radius %.0f: reported although there is room", toString(kind), radius);
        }
    }
}

// B14: a face belongs to the chunk of its centre, and a search only looks at the chunks around the point.
TEST_CASE("EdgeCases.SurfaceOfHugeTriangles") {
    TriangleMeshProvider geo;
    geo.addQuad({0, 0, 0}, {10000, 0, 0}, {10000, 10000, 0}, {0, 10000, 0}); // two triangles
    geo.addBox({5000, 5000, -20000}, {6000, 6000, 6000});                    // twelve
    geo.build();
    SurfaceNavGraph nav(geo);
    nav.buildTilesInRegion(DAabb({0, 0, -10}, {10000, 10000, 10}));
    int located = 0, sameIsland = 0;
    for (double x = 250; x < 10000; x += 500) {
        for (double y = 250; y < 10000; y += 500) {
            NavLocation l;
            MacroNodeId m;
            if (!nav.locate({x, y, 10}, 200.0, l)) continue;
            located += distance(l.position, DVec3{x, y, 0}) < 1e-6 && l.normal.z > 0.999;
            sameIsland += nav.locateMacro({x, y, 10}, m) && m == nav.macroNodeOf(l.node);
        }
    }
    CHECK_MSG(located == 400, "%d of 400 points found", located);
    CHECK_MSG(sameIsland == 400, "%d of 400 points in the macro node of their face", sameIsland);
    const FinePathResult r = findFinePath(nav, {500, 500, 0}, {9500, 9500, 0});
    CHECK(r.found);
    CHECK_MSG(r.length < 12728.0 * 1.02, "path of %.0f cm for 12728", r.length);

    nav.buildTilesInRegion(DAabb({-1100, -1100, -26100}, {11100, 11100, -13900}));
    const FinePathResult hull = findFinePath(nav, {4000, 5000, -14000}, {6000, 5000, -26000}, nullptr, 100.0);
    CHECK(hull.found);
    CHECK_MSG(hull.length > 23999.0 && hull.length < 24000.0 * 1.02, "path of %.0f cm for 24000 round the hull", hull.length);
}

// The same defect in the macro graph: which chunk lies behind an edge, before that chunk is built.
TEST_CASE("EdgeCases.SurfaceRequestsOverHugeTriangles") {
    TriangleMeshProvider geo;
    geo.addQuad({0, 0, 0}, {10000, 0, 0}, {10000, 10000, 0}, {0, 10000, 0});
    geo.build();
    NavWorldDesc desc = deterministicWorld(geo);
    desc.enableGround = false;
    desc.enableSurface = true;
    NavWorld world(desc);
    PathRequestDesc rq;
    rq.start = {500, 500, 0};
    rq.goal = {9500, 7300, 0};
    rq.profile.domain = LocomotionDomain::Surface;
    const PathRequestId id = world.requestPath(rq);
    const PathState* s = world.pathfinder().get(id);
    for (int i = 0; i < 600 && s->stage != PathStage::Complete && s->stage != PathStage::Failed; ++i) {
        world.update(1.0 / 60.0);
        if (s->stage != PathStage::Refined || s->refined.size() < 2) continue;
        world.pathfinder().updateAgentPosition(id, s->refined.back().position); // jump to the end of the window
    }
    CHECK_MSG(s->stage == PathStage::Complete, "stage %d at x %.0f y %.0f", static_cast<int>(s->stage), s->agentPos.x, s->agentPos.y);
}

// Obstacles were only compared with the centre of the faces.
TEST_CASE("EdgeCases.CrateOnAHugeTriangle") {
    TriangleMeshProvider geo;
    geo.addQuad({0, 0, 0}, {10000, 0, 0}, {10000, 10000, 0}, {0, 10000, 0});
    geo.build();
    DynamicObstacleSet obstacles;
    SurfaceNavGraph nav(geo, {}, &obstacles);
    nav.buildTilesInRegion(geo.worldBounds());
    ObstacleDesc crate;
    crate.shape = ObstacleShape::Box;
    crate.halfExtents = {60, 60, 60};
    for (const DVec3& at : {DVec3{2100, 7050, 60}, DVec3{5333, 1777, 60}, DVec3{8420, 6990, 60}}) {
        crate.center = at;
        const ObstacleId id = obstacles.add(crate);
        (void)nav.syncObstacles();
        const DVec3 from = at - DVec3{1500, 0, 60}, to = at + DVec3{1500, 0, -60};
        CHECK_MSG(nav.raycast(from, to, nullptr, 100000u).blocked, "sight through the crate at x %.0f", at.x);
        const FinePathResult r = findFinePath(nav, from, to);
        CHECK(r.found);
        double closest = 1e9;
        for (std::size_t i = 1; i < r.waypoints.size(); ++i) {
            for (int k = 0; k <= 50; ++k) {
                const DVec3 p = lerp(r.waypoints[i - 1].position, r.waypoints[i].position, k / 50.0);
                closest = std::min(closest, DynamicObstacleSet::signedDistance(crate, p));
            }
        }
        CHECK_MSG(closest > nav.config().agentRadius - 1.0, "path at %.0f cm of the crate at x %.0f", closest, at.x);
        CHECK_MSG(r.length < 3000.0 * 1.3, "detour of %.0f cm for 3000", r.length);
        obstacles.remove(id);
        (void)nav.syncObstacles();
        CHECK(!nav.raycast(from, to, nullptr, 100000u).blocked);
    }
}

// B15: the route stopped at the first lane met on the way back, which is also the last one here.
TEST_CASE("EdgeCases.LaneGoalBehindTheAgent") {
    ZoneGraph lanes;
    const DVec3 corners[4] = {{0, 0, 0}, {1000, 0, 0}, {1000, 1000, 0}, {0, 1000, 0}};
    LaneId id[4];
    for (int i = 0; i < 4; ++i) {
        LaneDesc d;
        d.points = {corners[i], corners[(i + 1) % 4]};
        id[i] = lanes.addLane(d);
    }
    lanes.autoConnect(10.0);
    LaneLocation from, to;
    from.lane = to.lane = id[0];
    from.distance = 800.0;
    to.distance = 200.0;
    std::vector<LaneId> route;
    double length = 0.0;
    REQUIRE(lanes.findRoute(from, to, route, length));
    CHECK_NEAR(length, 3400.0, 1e-9);
    CHECK_MSG(route == std::vector<LaneId>({id[0], id[1], id[2], id[3], id[0]}), "%zu lane(s)", route.size());
    LaneCursor cursor;
    cursor.s = from.distance;
    CHECK(lanes.advance(route, cursor, length));
    CHECK(cursor.routeIndex == 4 && cyskalyr::abs(cursor.s - to.distance) < 1e-9);

    // A lane that leads straight back to itself.
    ZoneGraph ring;
    LaneDesc loop;
    loop.points = {{0, 0, 0}, {1000, 0, 0}, {1000, 1000, 0}, {0, 0, 0}};
    from.lane = to.lane = ring.addLane(loop);
    ring.connect(from.lane, from.lane);
    REQUIRE(ring.findRoute(from, to, route, length));
    CHECK_MSG(route == std::vector<LaneId>({from.lane, from.lane}), "%zu lane(s)", route.size());
    CHECK_NEAR(length, ring.laneLength(from.lane) - 600.0, 1e-9);
}

CYV_TEST_MAIN()
