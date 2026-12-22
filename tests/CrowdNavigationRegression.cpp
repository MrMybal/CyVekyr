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

/// Runs `seconds` of the world with one viewer. Returns the largest value of `measure()` over the frames.
template <typename Fn>
double runWatching(NavWorld& world, const DVec3& viewer, double seconds, Fn&& measure) {
    world.crowd()->setViewers(&viewer, 1);
    double worst = -1e300;
    for (int i = 0; i < static_cast<int>(seconds * 60.0); ++i) {
        world.update(kDt);
        worst = std::max(worst, measure());
    }
    return worst;
}

constexpr DVec3 kFarViewer{500000, 0, 0};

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

// B12: far from the viewers, agents went through walls and over holes, then froze there when a viewer came.
TEST_CASE("CrowdNavigation.FarAgentsStayOnTheGround") {
    for (const bool hole : {false, true}) {
        TriangleMeshProvider geo;
        if (hole) { // a chasm from x 2500 to 4500, with a bridge at y > 5400
            addFloor(geo, 0, 0, 2500, 6400);
            addFloor(geo, 4500, 0, 6400, 6400);
            addFloor(geo, 2500, 5400, 4500, 6400);
        } else { // a building of 16 m
            addFloor(geo, 0, 0, 6400, 6400);
            geo.addBox({3200, 3200, 300}, {800, 800, 300});
        }
        geo.build();
        NavWorld world(crowdWorld(geo));
        world.ground()->buildTilesInRegion(geo.worldBounds());
        const DVec3 goal{5500, 3200, 0};
        CrowdAgentDesc agent;
        agent.position = {1500, 3200, 0};
        agent.maxSpeed = 300.0f;
        agent.target = goal; // straight into the obstacle
        const AgentId straight = world.crowd()->addAgent(agent);
        agent.position = {1500, 2800, 0};
        agent.flowField = world.createFlowField(LocomotionDomain::Ground, goal);
        const AgentId guided = world.crowd()->addAgent(agent);
        const auto intrusion = [&] { // how deep the agents are in the building or over the chasm
            double worst = -1e300;
            for (const AgentId id : {straight, guided}) {
                const DVec3 p = world.crowd()->agentPosition(id);
                const double inX = hole ? std::min(p.x - 2500.0, 4500.0 - p.x) : 800.0 - cyskalyr::abs(p.x - 3200.0);
                const double inY = hole ? 5400.0 - p.y : 800.0 - cyskalyr::abs(p.y - 3200.0);
                worst = std::max(worst, std::min(inX, inY));
            }
            return worst;
        };
        const double deepest = runWatching(world, kFarViewer, 12.0, intrusion);
        CHECK(world.crowd()->agentLod(straight) == AgentLodLevel::Lod3_Analytical);
        CHECK_MSG(deepest < 100.0, "hole %d: %.0f cm into the obstacle", hole, deepest); // the steps between two checks
        const u32 stuck = world.crowd()->agents().flags[straight.value] & AgentFlag_Stuck;
        CHECK_MSG(stuck != 0, "hole %d: the agent against the obstacle is not flagged", hole);
        // A viewer arrives: nobody is caught inside, and the agents still move.
        CHECK(runWatching(world, {3200, 3200, 0}, 0.2, [] { return 0.0; }) == 0.0);
        CHECK_MSG(intrusion() < 0.0, "hole %d: %.0f cm into the obstacle near a viewer", hole, intrusion());
        world.crowd()->setAgentTarget(straight, {1000, 1000, 0});
        CHECK((world.crowd()->agents().flags[straight.value] & AgentFlag_Stuck) == 0);
        (void)runWatching(world, {3200, 3200, 0}, 25.0, [] { return 0.0; });
        CHECK_MSG(distance(world.crowd()->agentPosition(straight), DVec3{1000, 1000, 0}) < 200.0, "hole %d: x %.0f y %.0f", hole,
                  world.crowd()->agentPosition(straight).x, world.crowd()->agentPosition(straight).y);
        CHECK_MSG(distance(world.crowd()->agentPosition(guided), goal) < 200.0, "hole %d: the guided agent is at x %.0f y %.0f", hole,
                  world.crowd()->agentPosition(guided).x, world.crowd()->agentPosition(guided).y);
        CHECK((world.crowd()->agents().flags[guided.value] & AgentFlag_Stuck) == 0);
    }
}

// B12: the snap to the ground of a far agent became a vertical speed that threw it off a slope.
TEST_CASE("CrowdNavigation.FarAgentsFollowSlopes") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 1600, 3200);
    geo.addQuad({1600, 0, 0}, {9600, 0, 4000}, {9600, 3200, 4000}, {1600, 3200, 0}, 8, 4); // 27 degrees
    addFloor(geo, 9600, 0, 12800, 3200, 4000.0);
    geo.build();
    NavWorld world(crowdWorld(geo));
    world.ground()->buildTilesInRegion(geo.worldBounds());
    CrowdAgentDesc agent;
    agent.position = {1000, 1600, 0};
    agent.maxSpeed = 600.0f;
    agent.flowField = world.createFlowField(LocomotionDomain::Ground, {12000, 1600, 4000});
    const AgentId id = world.crowd()->addAgent(agent);
    const double worst = runWatching(world, kFarViewer, 30.0, [&] {
        const DVec3 p = world.crowd()->agentPosition(id);
        return cyskalyr::abs(p.z - std::clamp((p.x - 1600.0) * 0.5, 0.0, 4000.0));
    });
    CHECK_MSG(worst < 100.0, "%.0f cm away from the slope", worst);
    CHECK_MSG(distance(world.crowd()->agentPosition(id), DVec3{12000, 1600, 4000}) < 200.0, "stopped at x %.0f z %.0f",
              world.crowd()->agentPosition(id).x, world.crowd()->agentPosition(id).z);
}

// B12: far agents cross tiles that are not resident; they take the macro route and land on the ground again.
TEST_CASE("CrowdNavigation.FarAgentsCrossUnbuiltTiles") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 16000, 3200);
    geo.addBox({14400, 1600, 200}, {300, 600, 200}); // in the way, in a built tile
    geo.build();
    NavWorld world(crowdWorld(geo));
    GroundNavMesh& ground = *world.ground();
    for (const double x : {1600.0, 14400.0}) REQUIRE(ground.buildTileNow(ground.tileAt({x, 1600, 0}, 0)));
    CrowdAgentDesc agent;
    agent.position = {1000, 1600, 0};
    agent.maxSpeed = 600.0f;
    agent.flowField = world.createFlowField(LocomotionDomain::Ground, {15600, 1600, 0});
    const AgentId id = world.crowd()->addAgent(agent);
    const double deepest = runWatching(world, kFarViewer, 40.0, [&] {
        const DVec3 p = world.crowd()->agentPosition(id);
        return std::min(300.0 - cyskalyr::abs(p.x - 14400.0), 600.0 - cyskalyr::abs(p.y - 1600.0));
    });
    CHECK_MSG(deepest < 200.0, "%.0f cm into the box", deepest);
    CHECK_MSG(distance(world.crowd()->agentPosition(id), DVec3{15600, 1600, 0}) < 200.0, "stopped at x %.0f y %.0f",
              world.crowd()->agentPosition(id).x, world.crowd()->agentPosition(id).y);
}

// B12: an agent off the walkable surface comes back to the nearest point, or says that it is stuck.
TEST_CASE("CrowdNavigation.LostAgentsComeBack") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 6400, 6400);
    for (const double z : {75.0, 225.0, 375.0}) geo.addBox({3200, 3200, z}, {200, 200, 75}); // too low to stand inside
    geo.build();
    NavWorld world(crowdWorld(geo));
    world.ground()->buildTilesInRegion(geo.worldBounds());
    CrowdAgentDesc agent;
    agent.target = {5500, 3200, 0};
    agent.position = {3250, 3300, 0}; // inside the block
    const AgentId inside = world.crowd()->addAgent(agent);
    agent.position = {60000, 3200, 0}; // where nothing is built
    const AgentId away = world.crowd()->addAgent(agent);
    (void)runWatching(world, {3200, 3200, 0}, 30.0, [] { return 0.0; });
    CHECK_MSG(distance(world.crowd()->agentPosition(inside), DVec3{5500, 3200, 0}) < 200.0, "still at x %.0f y %.0f",
              world.crowd()->agentPosition(inside).x, world.crowd()->agentPosition(inside).y);
    CHECK((world.crowd()->agents().flags[inside.value] & AgentFlag_Stuck) == 0);
    world.crowd()->setViewers(nullptr, 0); // every agent is near
    for (int i = 0; i < 180; ++i) world.update(kDt);
    CHECK((world.crowd()->agents().flags[away.value] & AgentFlag_Stuck) != 0);
}

// B16: agents under a door that closes, or under a crate that lands on them, stayed there for ever.
TEST_CASE("CrowdNavigation.AgentsLeaveObstacles") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 6400, 6400);
    geo.addBox({3200, 1300, 150}, {30, 1300, 150}); // a wall with a doorway of 6 m
    geo.addBox({3200, 4800, 150}, {30, 1600, 150});
    geo.setWorldBounds(DAabb({0, 0, -100}, {6400, 6400, 3100}));
    geo.build();
    NavWorldDesc desc = crowdWorld(geo);
    desc.enableVolumetric = true;
    NavWorld world(desc);
    ObstacleDesc door;
    door.center = {3200, 2900, 150};
    door.halfExtents = {20, 300, 150};
    door.state = ObstacleState::Open;
    const ObstacleId doorId = world.obstacles().add(door);
    world.ground()->buildTilesInRegion(geo.worldBounds());
    world.volumetric()->buildTilesInRegion(geo.worldBounds());
    world.update(kDt);

    std::vector<AgentId> inDoorway, underCrate, drones;
    CrowdAgentDesc agent;
    agent.flowField = world.createFlowField(LocomotionDomain::Ground, {5800, 2900, 0});
    for (int i = 0; i < 6; ++i) {
        agent.position = {3175.0 + 50.0 * (i % 2), 2750.0 + 60.0 * i, 0};
        inDoorway.push_back(world.crowd()->addAgent(agent));
    }
    agent.flowField = world.createFlowField(LocomotionDomain::Ground, {5800, 5400, 0});
    for (int i = 0; i < 9; ++i) {
        agent.position = {4200.0 + 90.0 * (i % 3), 4200.0 + 90.0 * (i / 3), 0};
        underCrate.push_back(world.crowd()->addAgent(agent));
    }
    agent.flowField = kNoFlowField;
    agent.domain = LocomotionDomain::Volumetric3D;
    for (int i = 0; i < 4; ++i) {
        agent.position = {1400.0 + 120.0 * i, 4500, 1500};
        agent.target = agent.position + DVec3{0, 1500, 0};
        drones.push_back(world.crowd()->addAgent(agent));
    }
    ObstacleDesc crate;
    crate.center = {4290, 4290, 100};
    crate.halfExtents = {150, 150, 100};
    const ObstacleId crateId = world.obstacles().add(crate);
    crate.center = {1580, 4500, 1500};
    crate.halfExtents = {250, 100, 100};
    const ObstacleId airId = world.obstacles().add(crate);
    world.obstacles().setState(doorId, ObstacleState::Blocked);

    const auto clearance = [&](const std::vector<AgentId>& agents, ObstacleId id) {
        double least = 1e300;
        for (const AgentId a : agents) least = std::min(least, world.obstacles().signedDistance(id, world.crowd()->agentPosition(a)));
        return least;
    };
    for (int i = 0; i < 180; ++i) world.update(kDt);
    CHECK_MSG(clearance(inDoorway, doorId) > 30.0, "%.0f cm from the closed door", clearance(inDoorway, doorId));
    CHECK_MSG(clearance(underCrate, crateId) > 30.0, "%.0f cm from the crate", clearance(underCrate, crateId));
    CHECK_MSG(clearance(drones, airId) > 30.0, "%.0f cm from the crate in flight", clearance(drones, airId));
    for (int i = 0; i < 1200; ++i) world.update(kDt);
    for (const AgentId a : underCrate) {
        const DVec3 p = world.crowd()->agentPosition(a);
        CHECK_MSG(distance(p, DVec3{5800, 5400, 0}) < 500.0, "still at x %.0f y %.0f", p.x, p.y);
    }
    // Those that stepped out on the near side wait there; the door lets them through.
    world.obstacles().setState(doorId, ObstacleState::Open);
    for (int i = 0; i < 1500; ++i) world.update(kDt);
    for (const AgentId a : inDoorway) {
        const DVec3 p = world.crowd()->agentPosition(a);
        CHECK_MSG(distance(p, DVec3{5800, 2900, 0}) < 500.0, "still at x %.0f y %.0f", p.x, p.y);
    }
}

CYV_TEST_MAIN()
