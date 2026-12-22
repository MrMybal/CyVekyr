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

// B11: flow fields took every link both ways, so a one-way jump attracted the agents it cannot carry.
TEST_CASE("CrowdNavigation.OneWayLinks") {
    // A platform at 600 cm one can only jump down from. The gap is inside a tile, then on a tile border.
    for (const double shift : {0.0, 200.0}) {
        TriangleMeshProvider geo;
        addFloor(geo, 0, 0, 3000 + shift, 3000, 600.0);
        addFloor(geo, 3200 + shift, 0, 6200, 3000, 0.0);
        geo.build();
        NavWorld world(crowdWorld(geo));
        GroundNavMesh& ground = *world.ground();
        ground.buildTilesInRegion(geo.worldBounds());
        OffMeshLinkDesc jump;
        jump.start = {2900 + shift, 1500, 600};
        jump.end = {3300 + shift, 1500, 0};
        jump.bidirectional = false;
        (void)ground.addOffMeshLink(jump);
        const DVec3 top{1000, 1500, 600}, bottom{5500, 1500, 0};
        NavLocation atTop, atBottom;
        REQUIRE(ground.locate(top, 200.0, atTop) && ground.locate(bottom, 200.0, atBottom));
        CHECK(findFinePath(ground, top, bottom).found);
        CHECK(!findFinePath(ground, bottom, top).found);
        const FlowFieldId down = world.createFlowField(LocomotionDomain::Ground, bottom);
        const FlowFieldId up = world.createFlowField(LocomotionDomain::Ground, top);
        for (const FlowFieldId id : {down, up}) (void)world.flowFields().get(id)->computeAllBuiltTiles();
        CHECK_MSG(world.flowFields().get(down)->distanceToGoal(atTop.node) > 0.0f, "shift %.0f: no way down", shift);
        CHECK_MSG(world.flowFields().get(up)->distanceToGoal(atBottom.node) < 0.0f, "shift %.0f: sent to the forbidden jump, %.0f cm", shift,
                  world.flowFields().get(up)->distanceToGoal(atBottom.node));
        DVec3 dir;
        bool missing = false;
        CHECK(world.flowFields().get(down)->direction(top, atTop.node, dir, missing) && dir.x > 0.9);
        CHECK(!world.flowFields().get(up)->direction(bottom, atBottom.node, dir, missing));
        // The agents: down in time, never up.
        CrowdAgentDesc agent;
        agent.position = top;
        agent.flowField = down;
        const AgentId jumper = world.crowd()->addAgent(agent);
        agent.position = bottom;
        agent.flowField = up;
        const AgentId climber = world.crowd()->addAgent(agent);
        for (int i = 0; i < 60 * 45; ++i) world.update(kDt);
        CHECK_MSG(distance(world.crowd()->agentPosition(jumper), bottom) < 200.0, "shift %.0f: the jumper is at x %.0f", shift,
                  world.crowd()->agentPosition(jumper).x);
        CHECK(world.crowd()->agentPosition(climber).z < 10.0);
    }
}

// B11: a crowd agent stopped for ever at the edge of the gap that a link crosses.
TEST_CASE("CrowdNavigation.AgentsCrossLinks") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 3000, 3000);
    addFloor(geo, 3400, 0, 6400, 3000);
    geo.build();
    for (const bool far : {false, true}) { // near a viewer, then at the analytical level of detail
        NavWorld world(crowdWorld(geo));
        world.ground()->buildTilesInRegion(geo.worldBounds());
        OffMeshLinkDesc link;
        link.start = {2900, 1500, 0};
        link.end = {3500, 1500, 0};
        (void)world.ground()->addOffMeshLink(link);
        const FlowFieldId there = world.createFlowField(LocomotionDomain::Ground, {5500, 1500, 0});
        const FlowFieldId back = world.createFlowField(LocomotionDomain::Ground, {900, 1500, 0});
        std::vector<AgentId> ids;
        for (int k = 0; k < 12; ++k) {
            CrowdAgentDesc agent;
            agent.position = {1000.0 + 100.0 * (k % 4), 1300.0 + 100.0 * (k / 4), 0};
            agent.flowField = there;
            ids.push_back(world.crowd()->addAgent(agent));
        }
        CrowdAgentDesc other;
        other.position = {5400, 1500, 0};
        other.flowField = back;
        ids.push_back(world.crowd()->addAgent(other));
        const DVec3 viewer = far ? DVec3{500000, 0, 0} : DVec3{3200, 1500, 0};
        world.crowd()->setViewers(&viewer, 1);
        u32 crossing = 0;
        for (int i = 0; i < 60 * 70; ++i) {
            world.update(kDt);
            const AgentStorage& a = world.crowd()->agents();
            for (const AgentId id : ids) crossing = std::max(crossing, u32{a.flags[id.value]} & AgentFlag_OnLink);
        }
        CHECK(crossing != 0);
        for (std::size_t k = 0; k < ids.size(); ++k) {
            const DVec3 p = world.crowd()->agentPosition(ids[k]);
            const bool arrived = k + 1 < ids.size() ? p.x > 5100.0 : p.x < 1300.0;
            CHECK_MSG(arrived && cyskalyr::abs(p.z) < 5.0, "far %d: agent %d is at (%.0f, %.0f, %.0f)", far, static_cast<int>(k), p.x, p.y, p.z);
        }
    }
}

CYV_TEST_MAIN()
