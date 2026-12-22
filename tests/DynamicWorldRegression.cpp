// Doors, crates and tiles that change while paths, requests and flow fields are alive.
// Cyngine frame: +X forward, +Y right, +Z up, left-handed, 1 unit = 1 cm.

#include "TestHarness.h"

#include "cyvekyr/domains/VolumetricSvo.h"
#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/geometry/NavGeometryProvider.h"
#include "cyvekyr/pathfinding/FineSearch.h"

#include <cyskalyr/core/Math.h>

using cyskalyr::DAabb;
using cyskalyr::DVec3;

using namespace cyvekyr;

namespace {

/// 64 m cube cut by a wall at x = 3200 with two 8 m openings: A (y 1000..1800) and B (y 4000..4800).
void addWallWithTwoOpenings(TriangleMeshProvider& geo) {
    const auto wall = [&](double y0, double y1, double z0, double z1) {
        geo.addBox({3200, (y0 + y1) / 2, (z0 + z1) / 2}, {50, (y1 - y0) / 2, (z1 - z0) / 2});
    };
    wall(0, 6400, 0, 1000);
    wall(0, 6400, 1800, 6400);
    wall(0, 1000, 1000, 1800);
    wall(1800, 4000, 1000, 1800);
    wall(4800, 6400, 1000, 1800);
    geo.setWorldBounds(DAabb({0, 0, 0}, {6399, 6399, 6399}));
    geo.build();
}

/// Segments of the path that a swept agent cannot fly (truth).
int blockedSegments(const INavDomain& domain, const std::vector<NavWaypoint>& w, const INavQueryFilter* filter = nullptr) {
    int n = 0;
    for (std::size_t i = 1; i < w.size(); ++i) n += domain.lineOfSight(w[i - 1].position, w[i].position, filter) ? 0 : 1;
    return n;
}

} // namespace

// B1: the smoothing of a drone path only looked at the static octree and cut through closed doors.
TEST_CASE("DynamicWorld.SvoSmoothingRespectsClosedDoor") {
    TriangleMeshProvider geo;
    addWallWithTwoOpenings(geo);
    DynamicObstacleSet obstacles;
    VolumetricSvo svo(geo, {}, &obstacles);
    ObstacleDesc door;
    door.center = {3200, 1400, 1400};
    door.halfExtents = {60, 400, 400};
    door.state = ObstacleState::Open;
    const ObstacleId id = obstacles.add(door);
    svo.syncObstacles();
    svo.buildTilesInRegion(geo.worldBounds());
    const DVec3 start{1000, 1400, 1400}, goal{5400, 1400, 1400};

    const FinePathResult open = findFinePath(svo, start, goal);
    REQUIRE(open.found);
    CHECK_NEAR(open.length, 4400.0, 1.0); // straight through the open door

    obstacles.setState(id, ObstacleState::Blocked);
    const FinePathResult closed = findFinePath(svo, start, goal);
    REQUIRE(closed.found);
    CHECK_MSG(blockedSegments(svo, closed.waypoints) == 0, "%d segment(s) cross the closed door", blockedSegments(svo, closed.waypoints));
    CHECK_MSG(closed.length > 6000.0, "length %.0f cm: the detour goes through the second opening", closed.length);

    // The filter decides: an agent that believes the door open still flies straight.
    struct BelievesOpen final : INavQueryFilter {
        bool obstacleBlocks(ObstacleId) const override { return false; }
    } believesOpen;
    const FinePathResult believed = findFinePath(svo, start, goal, &believesOpen);
    REQUIRE(believed.found);
    CHECK_NEAR(believed.length, 4400.0, 1.0);
}

CYV_TEST_MAIN()
