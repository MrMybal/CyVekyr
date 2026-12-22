// Crowd agents against the world: small planets, off-mesh links, holes and walls met far from any viewer.
// Cyngine frame: +X forward, +Y right, +Z up, left-handed, 1 unit = 1 cm.

#include "TestHarness.h"

#include "cyvekyr/crowd/CrowdSimulator.h"
#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/geometry/NavGeometryProvider.h"
#include "cyvekyr/pathfinding/FineSearch.h"
#include "cyvekyr/world/NavWorld.h"

#include <cyskalyr/core/Math.h>

#include <algorithm>

using cyskalyr::DAabb;
using cyskalyr::DVec3;
using cysokl::u8;
using cysokl::u32;

using namespace cyvekyr;

namespace {

constexpr float kDt = 1.0f / 60.0f;

void addFloor(TriangleMeshProvider& geo, double x0, double y0, double x1, double y1, double z = 0.0) {
    geo.addQuad({x0, y0, z}, {x1, y0, z}, {x1, y1, z}, {x0, y1, z});
}

/// A world with a crowd, tiles built once on this thread.
NavWorldDesc crowdWorld(const TriangleMeshProvider& geo) {
    NavWorldDesc d;
    d.geometry = &geo;
    d.streaming.deterministic = true;
    d.enableCrowd = true;
    return d;
}

} // namespace

// B10: the up axis of a ground agent was the one it was created with.
TEST_CASE("CrowdNavigation.RoundASmallPlanet") {
    const double R = 12000.0;
    TriangleMeshProvider geo;
    geo.addIcosphere({0, 0, 0}, R, 5);
    geo.build();
    const RadialGravity gravity({0, 0, 0}, R);
    NavWorldDesc desc = crowdWorld(geo);
    desc.gravity = &gravity;
    NavWorld world(desc);
    world.ground()->buildTilesInRegion(geo.worldBounds());
    const DVec3 start{0, 0, R}, goal = cyskalyr::normalize(DVec3{1, 0.05, -1.2}) * R; // 140 degrees away
    CrowdAgentDesc agent;
    agent.position = start;
    agent.maxSpeed = 600.0f;
    agent.flowField = world.createFlowField(LocomotionDomain::Ground, goal);
    const AgentId follower = world.crowd()->addAgent(agent);
    agent.position = cyskalyr::normalize(DVec3{0, 0.3, 1}) * R;
    agent.flowField = kNoFlowField;
    agent.target = goal;
    const AgentId direct = world.crowd()->addAgent(agent);
    for (int i = 0; i < 60 * 60; ++i) {
        const DVec3 viewer = world.crowd()->agentPosition(follower);
        world.crowd()->setViewers(&viewer, 1);
        world.update(kDt);
    }
    for (const AgentId id : {follower, direct}) {
        const DVec3 p = world.crowd()->agentPosition(id);
        CHECK_MSG(distance(p, goal) < 300.0, "agent %u stopped %.0f cm from the goal", id.value, distance(p, goal));
        const AgentStorage& a = world.crowd()->agents();
        const DVec3 up{a.ux[id.value], a.uy[id.value], a.uz[id.value]};
        CHECK_MSG(dot(up, cyskalyr::normalize(p)) > 0.9999, "agent %u leans: cos %.4f", id.value, dot(up, cyskalyr::normalize(p)));
    }
}

CYV_TEST_MAIN()
