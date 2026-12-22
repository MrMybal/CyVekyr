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
#include "cyvekyr/memory/KnowledgeView.h"
#include "cyvekyr/memory/NavMemory.h"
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

// B16: an agent on the cells of an obstacle could not move at all, not even away from it.
TEST_CASE("EdgeCases.BackAwayFromAnObstacle") {
    TriangleMeshProvider geo;
    addFloor(geo, 3200);
    geo.build();
    UniformGravity up({0, 0, 1});
    DynamicObstacleSet obstacles;
    GroundNavMesh nav(geo, up, {}, &obstacles);
    nav.buildTilesInRegion(geo.worldBounds());
    const auto covering = [&](const DVec3& p) {
        FineNodeRef node;
        DVec3 q;
        return nav.sampleSurface(p, 50.0, q, &node) ? nav.fineNodeObstacle(node) : kNoObstacle;
    };
    const auto walk = [&](DVec3 p, const DVec3& dir, double step, int steps, const auto& each) {
        FineNodeRef node;
        for (int i = 0; i < steps; ++i) {
            DVec3 next = p;
            (void)nav.moveAlongSurface(p, p + dir * step, node, next);
            each(p, next);
            p = next;
        }
        return p;
    };
    for (const double turn : {0.0, 0.4}) {
        ObstacleDesc crate;
        crate.center = {1500, 1600, 60};
        crate.halfExtents = {50, 90, 60};
        crate.rotation = cyskalyr::DQuat::fromAxisAngle({0, 0, 1}, turn);
        const ObstacleId id = obstacles.add(crate);
        (void)nav.syncObstacles();
        int covered = 0;
        for (int k = 0; k < 32; ++k) {
            const double angle = k * 0.19634954084936207;
            const DVec3 out{cyskalyr::cos(angle), cyskalyr::sin(angle), 0};
            for (const double from : {30.0, 60.0, 80.0, 100.0}) { // from the inside of the crate to its clearance
                const DVec3 p = DVec3{1500, 1600, 0} + out * from;
                if (covering(p) != id) continue;
                ++covered;
                const DVec3 away = walk(p, out, 10.0, 30, [](const DVec3&, const DVec3&) {});
                CHECK_MSG(distance(away, p) > 290.0, "turn %.1f, angle %.2f, %.0f cm: moved away by %.0f cm of 300", turn, angle, from,
                          distance(away, p));
                double closer = 0.0; // on its cells; and never back onto them
                (void)walk(p, out * -1.0, 7.0, 40, [&](const DVec3& a, const DVec3& b) {
                    if (covering(b) != id) return;
                    closer = std::max(closer, covering(a) == id ? obstacles.signedDistance(id, a) - obstacles.signedDistance(id, b) : 1e3);
                });
                CHECK_MSG(closer < 0.01, "turn %.1f, angle %.2f, %.0f cm: %.2f cm closer",
                          turn, angle, from, closer);
                CHECK(!nav.lineOfSight(p, p + out * 300.0, nullptr)); // a query from there still says blocked
            }
        }
        CHECK_MSG(covered > 40, "%d places tested", covered);
        obstacles.remove(id);
    }
    // A closed door thinner than a step, from both sides.
    ObstacleDesc door;
    door.center = {1500, 1600, 100};
    door.halfExtents = {1, 200, 100};
    const ObstacleId id = obstacles.add(door);
    (void)nav.syncObstacles();
    for (const double side : {-1.0, 1.0}) {
        for (const double gap : {2.0, 5.0, 20.0, 40.0}) {
            for (const double step : {2.0, 12.0, 40.0}) {
                for (const double slant : {0.0, 0.5}) {
                    double crossed = 0.0;
                    (void)walk({1500 + side * gap, 1600, 0}, cyskalyr::normalize(DVec3{-side, slant, 0}), step, 10, [&](const DVec3&, const DVec3& b) {
                        if (cyskalyr::abs(b.y - 1600.0) < 200.0) crossed = std::max(crossed, (1500 - b.x) * side);
                    });
                    CHECK_MSG(crossed <= 0.0, "through a closed door from %.0f cm with steps of %.0f cm", gap, step);
                }
            }
        }
    }
    obstacles.setState(id, ObstacleState::Open);
    (void)nav.syncObstacles();
    const DVec3 through = walk({1480, 1600, 0}, {1, 0, 0}, 10.0, 20, [](const DVec3&, const DVec3&) {});
    CHECK_MSG(through.x > 1670.0, "x %.0f through the open door", through.x);
}

// B17: the macro route saw every edge as a plain distance, so it led to a link 100 times dearer than another one.
TEST_CASE("EdgeCases.RoutesAvoidDearLinks") {
    TriangleMeshProvider geo;
    geo.addQuad({0, 0, 0}, {3000, 0, 0}, {3000, 12000, 0}, {0, 12000, 0}, 4, 4);
    geo.addQuad({3400, 0, 0}, {6400, 0, 0}, {6400, 12000, 0}, {3400, 12000, 0}, 4, 4);
    geo.build();
    // The other link is far away, or between the same two tiles as the dear one.
    for (const double y : {10000.0, 2900.0}) {
        for (const bool dearFirst : {true, false}) {
            NavWorld world(deterministicWorld(geo));
            world.ground()->buildTilesInRegion(geo.worldBounds());
            OffMeshLinkDesc dear, plain;
            dear.start = {2900, 1500, 0};
            dear.end = {3500, 1500, 0};
            dear.costMultiplier = 100.0f;
            plain.start = {2900, y, 0};
            plain.end = {3500, y, 0};
            (void)world.ground()->addOffMeshLink(dearFirst ? dear : plain);
            (void)world.ground()->addOffMeshLink(dearFirst ? plain : dear);
            world.update(1.0 / 60.0);
            PathRequestDesc rq;
            rq.start = {1000, 1500, 0};
            rq.goal = {5000, 1500, 0};
            const auto linkOf = [](const std::vector<NavWaypoint>& w) {
                for (const NavWaypoint& p : w) {
                    if (p.flags & Waypoint_OffMeshLink) return p.position.y;
                }
                return -1.0;
            };
            const FinePathResult exact = findFinePath(*world.ground(), rq.start, rq.goal);
            CHECK_NEAR(linkOf(exact.waypoints), y, 1.0);
            const PathRequestId id = world.requestPath(rq);
            const PathState* s = world.pathfinder().get(id);
            bool crossed = false;
            for (int i = 0; i < 600 && s->stage != PathStage::Complete && s->stage != PathStage::Failed; ++i) {
                world.update(1.0 / 60.0);
                if (s->stage != PathStage::Refined) continue;
                crossed = crossed || linkOf(s->refined) > 0.0;
                world.pathfinder().updateAgentPosition(id, s->refined.back().position); // on to the next window
            }
            CHECK_MSG(s->stage == PathStage::Complete, "link at %.0f: stage %d", y, static_cast<int>(s->stage));
            CHECK_MSG(s->macro.cost < 30000.0, "link at %.0f: macro cost %.0f", y, s->macro.cost);
            if (!crossed) CHECK_NEAR(linkOf(s->refined), y, 1.0);

            const FlowFieldId field = world.createFlowField(LocomotionDomain::Ground, rq.goal);
            NavLocation at;
            REQUIRE(world.ground()->locate(rq.start, 100.0, at));
            const float dist = world.flowFields().get(field)->distanceToGoal(at.node);
            CHECK_MSG(dist > 0.0f && dist < 30000.0f, "link at %.0f: %.0f cm to the goal", y, dist);
        }
    }
}

// B17: only the fine search knew the dangers that an agent remembers, inside a corridor chosen without them.
TEST_CASE("EdgeCases.RoutesAvoidDangers") {
    TriangleMeshProvider geo;
    addFloor(geo, 12790);
    geo.addBox({6400, 1000 / 2.0, 150}, {50, 1000 / 2.0, 150}); // openings at y 1000..2600 and 8000..9600
    geo.addBox({6400, 5300, 150}, {50, 2700, 150});
    geo.addBox({6400, 11195, 150}, {50, 1595, 150});
    geo.build();
    const DVec3 start{1500, 1800, 0}, goal{11300, 1800, 0};
    for (const bool wholePassage : {false, true}) {
        NavMemoryLayer memory;
        NavWorldDesc desc = deterministicWorld(geo);
        desc.enableCrowd = true;
        NavWorld world(desc);
        LayeredKnowledgeView view(KnowledgeMode::KnownMap_DynamicFog, &world.obstacles());
        REQUIRE(view.pushLayer(&memory));
        world.ground()->buildTilesInRegion(geo.worldBounds());
        world.update(1.0 / 60.0);
        // Under fire: the whole passage, or a single place that can be walked round.
        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 5; ++j) {
                if (!wholePassage && (i != 0 || j != 0)) continue;
                const DVec3 p = wholePassage ? DVec3{5200.0 + i * 800, 400.0 + j * 800, 0} : DVec3{4400, 400, 0};
                CHECK(memory.setDanger(LocomotionDomain::Ground, world.ground()->memoryCellAt(p), 50.0f, 1.0));
            }
        }
        const auto underFire = [&](const DVec3& p) { return wholePassage && p.x > 4900 && p.x < 7900 && p.y < 3900; };
        PathRequestDesc rq;
        rq.start = start;
        rq.goal = goal;
        rq.view = &view;
        rq.profile.refineWindowTiles = 20;
        const PathRequestId id = world.requestPath(rq);
        const PathState* s = world.pathfinder().get(id);
        for (int i = 0; i < 200 && s->stage != PathStage::Complete && s->stage != PathStage::Failed; ++i) world.update(1.0 / 60.0);
        CHECK(s->stage == PathStage::Complete);
        const double length = waypointsLength(s->refined);
        CHECK_MSG(wholePassage ? length > 15000.0 : length < 10500.0, "whole passage %d: length %.0f cm", wholePassage, length);

        // The same for those who follow a field, and once the danger is over.
        const FlowFieldId field = world.createFlowField(LocomotionDomain::Ground, goal, &view);
        for (const bool over : {false, true}) {
            if (over) {
                for (const DangerMemory& d : std::vector<DangerMemory>(memory.dangers())) CHECK(memory.setDanger(d.domain, d.cell, 1.0f, 2.0));
            }
            CrowdAgentDesc a;
            a.position = start;
            a.flowField = field;
            a.maxSpeed = 400.0f;
            const AgentId agent = world.crowd()->addAgent(a);
            int frames = 0, fire = 0;
            for (; frames < 60 * 90 && distance(world.crowd()->agentPosition(agent), goal) > 200.0; ++frames) {
                world.update(1.0 / 60.0);
                fire += underFire(world.crowd()->agentPosition(agent)) ? 1 : 0;
            }
            CHECK_MSG(frames < 60 * 90, "whole passage %d, over %d: the agent did not arrive", wholePassage, over);
            CHECK_MSG(over || fire == 0, "whole passage %d: %d frames under fire", wholePassage, fire);
            if (over || !wholePassage) CHECK_MSG(frames < 60 * 33, "whole passage %d, over %d: %d frames", wholePassage, over, frames);
            world.crowd()->removeAgent(agent);
        }
    }
}

// B21: in flight, one tile that was not built hid the walls before it.
TEST_CASE("EdgeCases.RaysStopAtTheFirstThing") {
    TriangleMeshProvider geo;
    geo.addQuad({0, 0, 0}, {19190, 0, 0}, {19190, 6390, 0}, {0, 6390, 0}, 12, 4);
    geo.addBox({1500, 4000, 1000}, {50, 2300, 1000});
    geo.setWorldBounds(DAabb({0, 0, -100}, {19190, 6390, 6000}));
    geo.build();
    const UniformGravity gravity;
    for (const LocomotionDomain kind : {LocomotionDomain::Ground, LocomotionDomain::Surface, LocomotionDomain::Volumetric3D}) {
        DynamicObstacleSet obstacles;
        std::unique_ptr<INavDomain> domain;
        if (kind == LocomotionDomain::Ground) domain = std::make_unique<GroundNavMesh>(geo, gravity, GroundNavConfig{}, &obstacles);
        if (kind == LocomotionDomain::Surface) domain = std::make_unique<SurfaceNavGraph>(geo, SurfaceNavConfig{}, &obstacles);
        if (kind == LocomotionDomain::Volumetric3D) domain = std::make_unique<VolumetricSvo>(geo, SvoConfig{}, &obstacles);
        const double z = kind == LocomotionDomain::Volumetric3D ? 500.0 : 0.0;
        // Built up to x = 6400, and again from 12 800 on.
        (void)domain->buildTilesInRegion(DAabb({10, 10, -50}, {6300, 6300, 700}));
        (void)domain->buildTilesInRegion(DAabb({12900, 10, -50}, {19100, 6300, 700}));
        REQUIRE(!domain->isTileBuilt(domain->tileAt({9600, 3000, z}, 0)));
        const auto cast = [&](double x0, double x1, double y) { return domain->raycast({x0, y, z}, {x1, y, z}, nullptr, 1u << 20); };
        const auto check = [&](const char* what, const NavRaycastHit& hit, bool blocked, bool unknown, ObstacleId obstacle, double length, double clear) {
            CHECK_MSG(hit.blocked == blocked && hit.unknown == unknown && hit.obstacle == obstacle, "%s, %s: blocked %d, unknown %d, obstacle %u",
                      toString(kind), what, hit.blocked, hit.unknown, hit.obstacle);
            CHECK_MSG(cyskalyr::abs(hit.fraction * length - clear) < 160.0, "%s, %s: clear for %.0f cm", toString(kind), what, hit.fraction * length);
        };
        const bool walls = kind != LocomotionDomain::Surface; // it follows the floor under a wall that only stands on it
        if (walls) check("wall, then unbuilt", cast(200, 9000, 4000), true, false, kNoObstacle, 8800, 1200);
        check("unbuilt, then wall", cast(9000, 200, 4000), false, true, kNoObstacle, 8800, 0);
        check("unbuilt further on", cast(2000, 9000, 4000), false, true, kNoObstacle, 7000, 4400);
        check("nothing", cast(2000, 6000, 4000), false, false, kNoObstacle, 4000, 4000);
        ObstacleDesc crate;
        crate.halfExtents = {100, 100, 600};
        crate.center = {5000, 4000, 550};
        const ObstacleId far = obstacles.add(crate);
        crate.center = {3500, 4000, 550};
        const ObstacleId near = obstacles.add(crate); // the higher number of the two
        crate.center = {14000, 4000, 550};
        (void)obstacles.add(crate);
        (void)domain->syncObstacles();
        check("two crates", cast(2000, 6000, 4000), true, false, near, 4000, 1350);
        check("two crates, the other way", cast(6000, 2000, 4000), true, false, far, 4000, 850);
        if (walls) check("wall, then crates", cast(200, 6000, 4000), true, false, kNoObstacle, 5800, 1200);
        check("crate, then unbuilt", cast(2000, 9000, 4000), true, false, near, 7000, 1350);
        check("unbuilt, then crate", cast(5500, 15000, 4000), false, true, kNoObstacle, 9500, 900);
    }
}

CYV_TEST_MAIN()
