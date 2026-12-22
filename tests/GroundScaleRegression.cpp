// Ground navmesh away from the comfortable case: coarse levels, tall buildings, planets of real size.
// Cyngine frame: +X forward, +Y right, +Z up, left-handed, 1 unit = 1 cm.

#include "TestHarness.h"

#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/geometry/NavGeometryProvider.h"
#include "cyvekyr/memory/KnowledgeView.h"
#include "cyvekyr/pathfinding/FineSearch.h"
#include "cyvekyr/world/NavWorld.h"

#include <cyskalyr/core/Math.h>

#include <algorithm>

using cyskalyr::DAabb;
using cyskalyr::DVec3;
using cysokl::u8;

using namespace cyvekyr;

namespace {

void addFloor(TriangleMeshProvider& geo, double size, double z = 0.0, cysokl::u32 cells = 4) {
    geo.addQuad({0, 0, z}, {size, 0, z}, {size, size, z}, {0, size, z}, cells, cells);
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

/// Slope of 11 degrees on a patch around +X of a planet of radius R: height R + 0.2 (y + half).
struct PlanetPatch {
    double R;
    double half = 4000.0;
    [[nodiscard]] DVec3 at(double y, double z) const {
        const DVec3 d = cyskalyr::normalize(DVec3{R, y, z});
        return d * (R + (y + half) * 0.2);
    }
    void addTo(TriangleMeshProvider& geo) const {
        constexpr int n = 32;
        const auto p = [&](int i, int j) { return at(-half + 2.0 * half * i / n, -half + 2.0 * half * j / n); };
        for (int j = 0; j < n; ++j) {
            for (int i = 0; i < n; ++i) {
                const DVec3 a = p(i, j), b = p(i + 1, j), c = p(i + 1, j + 1), d = p(i, j + 1);
                geo.addTriangle(a, b, c); // y then z: the normal points to +X
                geo.addTriangle(a, c, d);
            }
        }
    }
};

} // namespace

// B5: locate() only knew level 0, so a request for a coarser level always failed.
TEST_CASE("GroundScale.RequestsAtCoarseLevels") {
    TriangleMeshProvider geo;
    addFloor(geo, 12800);
    geo.addBox({6400, 5000, 150}, {50, 5000, 150}); // the way round is at y > 10 000
    geo.build();
    for (const u8 level : {u8{0}, u8{1}, u8{2}}) {
        for (const bool detailAtStart : {false, true}) { // the start tile is resident at level 0 too
            NavWorld world(deterministicWorld(geo));
            if (detailAtStart) REQUIRE(world.ground()->buildTileNow(world.ground()->tileAt({1000, 1000, 0}, 0)));
            PathRequestDesc rq;
            rq.start = {1000, 1000, 0};
            rq.goal = {11000, 1000, 0};
            rq.profile.resolutionLevel = level;
            rq.profile.refineWindowTiles = 20;
            const PathRequestId id = world.requestPath(rq);
            const PathState* s = world.pathfinder().get(id);
            for (int i = 0; i < 400 && s->stage != PathStage::Complete && s->stage != PathStage::Failed; ++i) world.update(1.0 / 60.0);
            CHECK_MSG(s->stage == PathStage::Complete, "level %d, detail %d: stage %d after %u replans", level, detailAtStart,
                      static_cast<int>(s->stage), s->replans);
            if (s->stage != PathStage::Complete) continue;
            CHECK_MSG(blockedSegments(*world.ground(), s->refined) == 0, "level %d: %d blocked segment(s)", level,
                      blockedSegments(*world.ground(), s->refined));
            const double length = waypointsLength(s->refined);
            CHECK_MSG(length > 20000.0 && length < 24000.0, "level %d: length %.0f cm", level, length);
            for (const NavWaypoint& w : s->refined) CHECK(w.node.valid() && w.node.tile.level == level);
        }
    }
}

// B5: the queries that take no level work wherever something is built, whatever its level.
TEST_CASE("GroundScale.QueriesAcrossLevels") {
    TriangleMeshProvider geo;
    addFloor(geo, 6400);
    geo.addBox({4800, 1600, 100}, {50, 400, 100});
    geo.build();
    const UniformGravity gravity({0, 0, 1});
    GroundNavMesh ground(geo, gravity);
    const auto build = [&](double x, u8 level) {
        for (const double y : {1600.0, 4800.0}) REQUIRE(ground.buildTileNow(ground.tileAt({x, y, 0}, level)));
    };
    build(1600, 2);
    build(4800, 0);
    DVec3 out;
    FineNodeRef node;
    REQUIRE(ground.sampleSurface({1000, 1600, 30}, 100.0, out, &node));
    CHECK(node.tile.level == 2);
    CHECK_NEAR(out.z, 0.0, 0.1);
    REQUIRE(ground.sampleSurface({4000, 1600, 30}, 100.0, out, &node));
    CHECK(node.tile.level == 0);
    const NavRaycastHit clear = ground.raycast({1000, 3000, 0}, {6000, 3000, 0}, nullptr, 1u << 16);
    CHECK(!clear.blocked && !clear.unknown && clear.fraction >= 1.0);
    const NavRaycastHit back = ground.raycast({6000, 3000, 0}, {1000, 3000, 0}, nullptr, 1u << 16);
    CHECK(!back.blocked && !back.unknown && back.fraction >= 1.0);
    const NavRaycastHit wall = ground.raycast({1000, 1600, 0}, {6000, 1600, 0}, nullptr, 1u << 16);
    CHECK(wall.blocked && !wall.unknown);
    CHECK_NEAR(1000.0 + wall.fraction * 5000.0, 4720.0, 60.0); // up to the wall, less the radius
    // A crowd agent walks from the coarse tile into the detailed one.
    DVec3 p{1000, 3000, 0};
    REQUIRE(ground.sampleSurface(p, 100.0, p, &node));
    for (int i = 0; i < 500; ++i) {
        DVec3 q;
        REQUIRE(ground.moveAlongSurface(p, p + DVec3{10, 0, 0}, node, q));
        p = q;
    }
    CHECK_NEAR(p.x, 6000.0, 20.0);
    CHECK(node.tile.level == 0);
}

// B5, same defect in the air: with the start tile resident at level 0 too, both ends of the search were located at
// different levels, and nodes of different levels are never linked.
TEST_CASE("GroundScale.DroneRequestsAcrossLevels") {
    TriangleMeshProvider geo;
    geo.addBox({9600, 2000, 3200}, {100, 2000, 3200});
    geo.setWorldBounds(DAabb({0, 0, 0}, {19199, 6399, 6399}));
    geo.build();
    for (const u8 level : {u8{0}, u8{1}, u8{2}}) {
        NavWorldDesc desc = deterministicWorld(geo);
        desc.enableGround = false;
        desc.enableVolumetric = true;
        NavWorld world(desc);
        REQUIRE(world.volumetric()->buildTileNow(world.volumetric()->tileAt({1000, 1000, 3200}, 0)));
        PathRequestDesc rq;
        rq.start = {1000, 1000, 3200};
        rq.goal = {18000, 1000, 3200};
        rq.profile = AgentProfile::drone();
        rq.profile.minTurnRadius = 0.0f;
        rq.profile.resolutionLevel = level;
        rq.profile.refineWindowTiles = 6;
        const PathRequestId id = world.requestPath(rq);
        const PathState* s = world.pathfinder().get(id);
        for (int i = 0; i < 400 && s->stage != PathStage::Complete && s->stage != PathStage::Failed; ++i) world.update(1.0 / 60.0);
        CHECK_MSG(s->stage == PathStage::Complete, "level %d: stage %d after %u replans", level, static_cast<int>(s->stage), s->replans);
        CHECK(blockedSegments(*world.volumetric(), s->refined) == 0);
    }
}

// B8: only the four lowest floors of a building were kept.
TEST_CASE("GroundScale.TallBuilding") {
    constexpr int kFloors = 12;
    constexpr double kStorey = 300.0;
    // Floors of 3200 cm with a stairwell opening, joined by ramps that go back and forth in y.
    TriangleMeshProvider geo;
    for (int f = 0; f < kFloors; ++f) {
        const double z = f * kStorey;
        const bool even = f % 2 == 0; // the opening of floor f holds the ramp that comes from below
        const double x0 = even ? 2400 : 1600, x1 = even ? 3200 : 2400;
        if (f == 0) {
            addFloor(geo, 3200, 0.0);
        } else {
            geo.addQuad({0, 0, z}, {1600, 0, z}, {1600, 3200, z}, {0, 3200, z});
            geo.addQuad({1600, 0, z}, {3200, 0, z}, {3200, 800, z}, {1600, 800, z});
            geo.addQuad({1600, 2400, z}, {3200, 2400, z}, {3200, 3200, z}, {1600, 3200, z});
            geo.addQuad({even ? 1600.0 : 2400.0, 800, z}, {even ? 2400.0 : 3200.0, 800, z}, {even ? 2400.0 : 3200.0, 2400, z},
                        {even ? 1600.0 : 2400.0, 2400, z});
            // Ramp from floor f - 1 up to floor f through this opening.
            const double yLow = even ? 2400 : 800, yHigh = even ? 800 : 2400, below = z - kStorey;
            if (yLow < yHigh) geo.addQuad({x0, yLow, below}, {x1, yLow, below}, {x1, yHigh, z}, {x0, yHigh, z});
            else geo.addQuad({x0, yHigh, z}, {x1, yHigh, z}, {x1, yLow, below}, {x0, yLow, below});
        }
    }
    geo.build();
    const UniformGravity gravity({0, 0, 1});
    GroundNavMesh ground(geo, gravity);
    ground.buildTilesInRegion(geo.worldBounds());
    for (int f = 0; f < kFloors; ++f) {
        DVec3 out;
        FineNodeRef node;
        CHECK_MSG(ground.sampleSurface({600, 1600, f * kStorey + 20.0}, 100.0, out, &node), "floor %d is not walkable", f);
        CHECK_NEAR(out.z, f * kStorey, 1.0);
        CHECK(node.valid());
        const FinePathResult up = findFinePath(ground, {600, 1600, 0}, {600, 1600, f * kStorey});
        CHECK_MSG(up.found, "no way up to floor %d", f);
        CHECK(blockedSegments(ground, up.waypoints) == 0);
        if (up.found) CHECK_NEAR(up.waypoints.back().position.z, f * kStorey, 5.0);
    }
}

// B9: heights were distances to the centre stored as floats, 64 cm apart at the radius of the Earth.
TEST_CASE("GroundScale.EarthSizedPlanet") {
    for (const double R : {1.0e6, 1.0e8, 6.371e8, 7.0e9}) {
        const PlanetPatch patch{R};
        TriangleMeshProvider geo;
        patch.addTo(geo);
        geo.build();
        const RadialGravity gravity({0, 0, 0}, R);
        GroundNavMesh ground(geo, gravity);
        ground.buildTilesInRegion(DAabb({R - 1500, -3500, -3500}, {R + 4000, 3500, 3500}));
        int found = 0, total = 0;
        double worst = 0.0;
        for (double y = -3000; y <= 3000; y += 61) {
            for (double z = -3000; z <= 3000; z += 173) {
                DVec3 out;
                ++total;
                if (!ground.sampleSurface(patch.at(y, z), 150.0, out)) continue;
                ++found;
                worst = std::max(worst, cyskalyr::abs(length(out) - length(patch.at(y, z))));
            }
        }
        CHECK_MSG(found == total, "R %.3g cm: %d points of %d", R, found, total);
        CHECK_MSG(worst < 15.0, "R %.3g cm: height error %.1f cm", R, worst); // a cell of 50 cm climbs 10 cm
        const DVec3 a = patch.at(-2500, -2000), b = patch.at(2500, 2000);
        const FinePathResult path = findFinePath(ground, a, b);
        CHECK_MSG(path.found, "R %.3g cm: no path", R);
        CHECK(blockedSegments(ground, path.waypoints) == 0);
        CHECK_MSG(path.found && path.length < distance(a, b) * 1.05, "R %.3g cm: length %.0f for %.0f", R, path.length, distance(a, b));
    }
}

// A2: from the request to the crowd on a planet of real size.
TEST_CASE("GroundScale.RequestsOnAnEarthSizedPlanet") {
    for (const double R : {6.371e8, 7.0e9}) {
        const PlanetPatch patch{R};
        TriangleMeshProvider geo;
        patch.addTo(geo);
        geo.build();
        const RadialGravity gravity({0, 0, 0}, R);
        NavWorldDesc desc = deterministicWorld(geo);
        desc.gravity = &gravity;
        desc.enableCrowd = true;
        desc.crowd.origin = patch.at(0, 0); // the crowd keeps its positions as floats around it
        NavWorld world(desc);
        PathRequestDesc rq;
        rq.start = patch.at(-2500, -2000);
        rq.goal = patch.at(2500, 2000);
        rq.profile.refineWindowTiles = 12;
        const PathRequestId id = world.requestPath(rq);
        const PathState* s = world.pathfinder().get(id);
        for (int i = 0; i < 400 && s->stage != PathStage::Complete && s->stage != PathStage::Failed; ++i) world.update(1.0 / 60.0);
        CHECK_MSG(s->stage == PathStage::Complete, "R %.3g cm: stage %d", R, static_cast<int>(s->stage));
        CHECK(blockedSegments(*world.ground(), s->refined) == 0);
        const double direct = distance(rq.start, rq.goal);
        CHECK_MSG(waypointsLength(s->refined) < direct * 1.05, "R %.3g cm: length %.0f for %.0f", R, waypointsLength(s->refined), direct);

        CrowdAgentDesc a;
        a.position = rq.start;
        a.up = cyskalyr::normalize(rq.start);
        a.flowField = world.createFlowField(LocomotionDomain::Ground, rq.goal);
        const AgentId agent = world.crowd()->addAgent(a);
        NavInvokerDesc around; // keeps the tiles around the agent
        around.position = rq.start;
        const cysokl::u32 invoker = world.streamer().addInvoker(around);
        double worst = 0.0, travelled = 0.0;
        DVec3 last = rq.start;
        int frame = 0;
        for (; frame < 60 * 60 && distance(world.crowd()->agentPosition(agent), rq.goal) > 150.0; ++frame) {
            world.update(1.0 / 60.0);
            const DVec3 p = world.crowd()->agentPosition(agent);
            const DVec3 d = cyskalyr::normalize(p);
            worst = std::max(worst, cyskalyr::abs(length(p) - (R + (R * d.y / d.x + patch.half) * 0.2)));
            travelled += distance(p, last);
            last = p;
            world.streamer().updateInvoker(invoker, p, {});
        }
        CHECK_MSG(distance(world.crowd()->agentPosition(agent), rq.goal) <= 150.0, "R %.3g cm: agent %.0f cm away", R,
                  distance(world.crowd()->agentPosition(agent), rq.goal));
        CHECK_MSG(travelled < direct * 1.5, "R %.3g cm: travelled %.0f cm for %.0f", R, travelled, direct);
        CHECK_MSG(worst < 30.0, "R %.3g cm: the agent is %.1f cm off the ground", R, worst);
    }
}

CYV_TEST_MAIN()
