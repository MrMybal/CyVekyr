// Shapes and positions that the ordinary scenes do not have: wide turns, huge triangles, goals behind the agent.
// Cyngine frame: +X forward, +Y right, +Z up, left-handed, 1 unit = 1 cm.

#include "TestHarness.h"

#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/SurfaceNavGraph.h"
#include "cyvekyr/domains/VolumetricSvo.h"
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

CYV_TEST_MAIN()
