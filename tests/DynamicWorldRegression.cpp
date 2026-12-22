// Doors, crates and tiles that change while paths, requests and flow fields are alive.
// Cyngine frame: +X forward, +Y right, +Z up, left-handed, 1 unit = 1 cm.

#include "TestHarness.h"

#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/SurfaceNavGraph.h"
#include "cyvekyr/domains/VolumetricSvo.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/geometry/NavGeometryProvider.h"
#include "cyvekyr/memory/KnowledgeView.h"
#include "cyvekyr/memory/NavMemory.h"
#include "cyvekyr/pathfinding/FineSearch.h"
#include "cyvekyr/world/NavWorld.h"

#include <cyskalyr/core/Math.h>

#include <algorithm>
#include <unordered_map>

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

/// Square floor [0, size]^2 at z = 0.
void addFloor(TriangleMeshProvider& geo, double size) {
    geo.addQuad({0, 0, 0}, {size, 0, 0}, {size, size, 0}, {0, size, 0}, 4, 4);
}

/// Wall at x = 3200 with a 200 cm gap at y 3000..3200, closed by a door; `second` opens another gap at y 5600..6000.
void addWallWithDoor(TriangleMeshProvider& geo, bool second) {
    geo.addBox({3200, 1500, 150}, {50, 1500, 150});
    if (second) {
        geo.addBox({3200, 4400, 150}, {50, 1200, 150});
        geo.addBox({3200, 6200, 150}, {50, 200, 150});
    } else {
        geo.addBox({3200, 4800, 150}, {50, 1600, 150});
    }
}

ObstacleDesc doorInWall(ObstacleState state) {
    ObstacleDesc d;
    d.center = {3200, 3100, 100};
    d.halfExtents = {60, 120, 100};
    d.state = state;
    return d;
}

/// World whose tiles are built in update(), on this thread: the same frames on every run.
NavWorldDesc deterministicWorld(const TriangleMeshProvider& geo) {
    NavWorldDesc d;
    d.geometry = &geo;
    d.streaming.deterministic = true;
    return d;
}

/// Runs a request to its end (Complete / Refined / Failed).
const PathState* runRequest(NavWorld& world, PathRequestId id, int maxFrames = 200) {
    for (int i = 0; i < maxFrames; ++i) {
        world.update(1.0 / 60.0);
        const PathState* s = world.pathfinder().get(id);
        if (s->stage == PathStage::Complete || s->stage == PathStage::Refined || s->stage == PathStage::Failed) break;
    }
    return world.pathfinder().get(id);
}

/// Counts the reads of the macro graph.
class CountingDomain final : public INavDomain {
public:
    explicit CountingDomain(INavDomain& d) : d_(d) {}
    mutable cysokl::u32 reads = 0;

    void macroNeighbors(const MacroNodeId& n, std::vector<MacroEdge>& out) const override { ++reads, d_.macroNeighbors(n, out); }
    void macroIncoming(const MacroNodeId& n, std::vector<MacroEdge>& out) const override { ++reads, d_.macroIncoming(n, out); }
    [[nodiscard]] bool changedPlacesSince(cysokl::u64 r, std::vector<TileKey>& out) const override { return d_.changedPlacesSince(r, out); }

    [[nodiscard]] LocomotionDomain kind() const noexcept override { return d_.kind(); }
    [[nodiscard]] TileKey tileAt(const DVec3& p, cysokl::u8 level) const override { return d_.tileAt(p, level); }
    [[nodiscard]] DAabb tileBounds(const TileKey& k) const override { return d_.tileBounds(k); }
    [[nodiscard]] bool tileInWorld(const TileKey& k) const override { return d_.tileInWorld(k); }
    void neighborTiles(const TileKey& k, std::vector<TileKey>& out) const override { d_.neighborTiles(k, out); }
    [[nodiscard]] double tileSize(cysokl::u8 level) const override { return d_.tileSize(level); }
    [[nodiscard]] cysokl::u8 maxLevel() const override { return d_.maxLevel(); }
    [[nodiscard]] bool isTileBuilt(const TileKey& k) const override { return d_.isTileBuilt(k); }
    [[nodiscard]] cysokl::u8 bestBuiltLevel(const TileKey& k) const override { return d_.bestBuiltLevel(k); }
    [[nodiscard]] std::size_t builtTileCount() const override { return d_.builtTileCount(); }
    void builtTiles(std::vector<TileKey>& out) const override { d_.builtTiles(out); }
    [[nodiscard]] cysokl::u64 revision() const override { return d_.revision(); }
    [[nodiscard]] cysokl::u64 tileRevision(const TileKey& k) const override { return d_.tileRevision(k); }
    [[nodiscard]] std::unique_ptr<TileBuildData> buildTile(const TileKey& k) const override { return d_.buildTile(k); }
    void commitTile(std::unique_ptr<TileBuildData> data) override { d_.commitTile(std::move(data)); }
    void evictTile(const TileKey& k) override { d_.evictTile(k); }
    cysokl::u32 syncObstacles() override { return d_.syncObstacles(); }
    [[nodiscard]] bool locate(const DVec3& p, double maxDistance, NavLocation& out, cysokl::u8 level) const override {
        return d_.locate(p, maxDistance, out, level);
    }
    void fineNeighbors(const FineNodeRef& n, std::vector<FineEdge>& out) const override { d_.fineNeighbors(n, out); }
    void fineIncoming(const FineNodeRef& n, std::vector<FineEdge>& out) const override { d_.fineIncoming(n, out); }
    [[nodiscard]] DVec3 fineNodePosition(const FineNodeRef& n) const override { return d_.fineNodePosition(n); }
    [[nodiscard]] DVec3 fineNodeNormal(const FineNodeRef& n) const override { return d_.fineNodeNormal(n); }
    [[nodiscard]] ObstacleId fineNodeObstacle(const FineNodeRef& n) const override { return d_.fineNodeObstacle(n); }
    void fineNodesInBox(const DAabb& box, cysokl::u8 level, std::vector<FineNodeRef>& out) const override { d_.fineNodesInBox(box, level, out); }
    [[nodiscard]] bool smoothPath(const std::vector<FineNodeRef>& corridor, const DVec3& start, const DVec3& goal, std::vector<NavWaypoint>& out,
                                  const INavQueryFilter* filter) const override {
        return d_.smoothPath(corridor, start, goal, out, filter);
    }
    [[nodiscard]] NavRaycastHit raycast(const DVec3& a, const DVec3& b, const INavQueryFilter* filter, cysokl::u32 maxSteps) const override {
        return d_.raycast(a, b, filter, maxSteps);
    }
    [[nodiscard]] bool locateMacro(const DVec3& p, MacroNodeId& out) const override { return d_.locateMacro(p, out); }
    [[nodiscard]] MacroNodeId macroNodeOf(const FineNodeRef& n) const override { return d_.macroNodeOf(n); }
    [[nodiscard]] MacroNodeInfo macroNodeInfo(const MacroNodeId& n) const override { return d_.macroNodeInfo(n); }
    [[nodiscard]] cysokl::u32 macroIslandCount(const TileKey& k) const override { return d_.macroIslandCount(k); }
    [[nodiscard]] bool islandTouches(const TileKey& k, cysokl::u32 i, const TileKey& n) const override { return d_.islandTouches(k, i, n); }
    [[nodiscard]] cysokl::u32 memoryCellsPerTile() const override { return d_.memoryCellsPerTile(); }
    [[nodiscard]] MemoryCellKey memoryCellAt(const DVec3& p) const override { return d_.memoryCellAt(p); }
    [[nodiscard]] DAabb memoryCellBounds(const MemoryCellKey& c) const override { return d_.memoryCellBounds(c); }
    [[nodiscard]] DVec3 memoryCellCenter(const MemoryCellKey& c, const DVec3& hint) const override { return d_.memoryCellCenter(c, hint); }
    void memoryCellNeighbors(const MemoryCellKey& c, std::vector<MemoryCellKey>& out) const override { d_.memoryCellNeighbors(c, out); }
    [[nodiscard]] const DynamicObstacleSet* obstacles() const override { return d_.obstacles(); }
    void debugDraw(IDebugDraw& draw, cysokl::u32 flags) const override { d_.debugDraw(draw, flags); }

private:
    INavDomain& d_;
};

/// The macro nodes of the finest tile built at each place.
std::vector<MacroNodeId> macroNodes(const INavDomain& domain) {
    std::vector<TileKey> tiles;
    domain.builtTiles(tiles);
    std::vector<MacroNodeId> nodes;
    for (const TileKey& k : tiles) {
        for (cysokl::u32 i = 0; domain.bestBuiltLevel(k) == k.level && i < domain.macroIslandCount(k); ++i) nodes.push_back({k, i});
    }
    return nodes;
}

/// Number of nodes whose components do not match those of a graph that has just been made.
int wrongComponents(const HpaGraph& graph) {
    HpaGraph fresh(graph.domain());
    (void)fresh.updateComponents();
    int wrong = 0;
    const std::vector<MacroNodeId> nodes = macroNodes(graph.domain());
    for (const bool withObstacles : {false, true}) {
        std::unordered_map<cysokl::u32, cysokl::u32> there, back;
        for (const MacroNodeId& n : nodes) {
            const cysokl::u32 a = graph.componentOf(n, withObstacles), b = fresh.componentOf(n, withObstacles);
            wrong += there.emplace(a, b).first->second == b && back.emplace(b, a).first->second == a ? 0 : 1;
            wrong += (a == kUnknownComponent) == (b == kUnknownComponent) && a != kNoComponent ? 0 : 1;
        }
    }
    for (std::size_t i = 1; i < nodes.size(); ++i) {
        wrong += graph.knownConnected(nodes[0], nodes[i]) == fresh.knownConnected(nodes[0], nodes[i]) ? 0 : 1;
    }
    return wrong;
}

/// Largest difference between the distances of a field and of one that has just been made, over all the nodes.
float wrongDistance(const INavDomain& domain, const FlowField& field, bool fine, const INavKnowledgeView* view = nullptr) {
    FlowField fresh(domain, field.goal(), view);
    fresh.computeMacro();
    if (fine) (void)fresh.computeAllBuiltTiles();
    std::vector<TileKey> tiles;
    domain.builtTiles(tiles);
    std::vector<FineNodeRef> nodes;
    for (const TileKey& k : tiles) {
        if (domain.bestBuiltLevel(k) == k.level) domain.fineNodesInBox(domain.tileBounds(k), k.level, nodes);
    }
    float worst = 0.0f;
    std::size_t reached = 0;
    for (const FineNodeRef& n : nodes) {
        reached += fresh.distanceToGoal(n) >= 0.0f ? 1u : 0u;
        worst = std::max(worst, cyskalyr::abs(field.distanceToGoal(n) - fresh.distanceToGoal(n)));
    }
    CHECK_MSG(reached * 2 > nodes.size(), "%zu of %zu nodes reached", reached, nodes.size());
    return worst;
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

// B2: a crate against the agent cut its island off; the estimate said "blocked, certain" and the request failed
// without any search.
TEST_CASE("DynamicWorld.CrateNextToAgentDoesNotRefuseThePath") {
    TriangleMeshProvider geo;
    addFloor(geo, 6400);
    geo.build();
    const NavWorldDesc desc = deterministicWorld(geo);
    NavWorld world(desc);
    world.ground()->buildTilesInRegion(geo.worldBounds());
    ObstacleDesc crate;
    crate.center = {1090, 1000, 60}; // its edge is 40 cm from the agent
    crate.halfExtents = {50, 50, 60};
    world.obstacles().add(crate);
    world.update(1.0 / 60.0);

    const DVec3 start{1000, 1000, 0}, goal{5000, 5000, 0};
    const FastEstimateResult e = world.quickProbe(start, goal, AgentProfile{});
    CHECK_MSG(e.state == FeasibilityState::LikelyPassable, "%s (confidence %.2f)", toString(e.state), static_cast<double>(e.confidence));
    PathRequestDesc rq;
    rq.start = start;
    rq.goal = goal;
    rq.profile.refineWindowTiles = 8;
    const PathState* s = runRequest(world, world.requestPath(rq));
    REQUIRE(s->stage == PathStage::Complete);
    CHECK(distance(s->refined.front().position, start) < 1.0);
    CHECK(distance(s->refined.back().position, goal) < 50.0);
    CHECK_MSG(waypointsLength(s->refined) < 5900.0, "length %.0f cm", waypointsLength(s->refined));
    // Past the step out of the crate's margin, nothing touches it.
    for (std::size_t i = 2; i < s->refined.size(); ++i) {
        CHECK(!world.ground()->raycast(s->refined[i - 1].position, s->refined[i].position, nullptr, 4096).blocked);
    }
    const FinePathResult fine = findFinePath(*world.ground(), start, goal);
    CHECK(fine.found && distance(fine.waypoints.front().position, start) < 1.0);
}

// B2 (counterpart): the margin of a closed door spans both of its sides; an agent standing in it must not walk out
// on the other side.
TEST_CASE("DynamicWorld.AgentAgainstClosedDoorStaysOnItsSide") {
    for (const bool second : {false, true}) {
        TriangleMeshProvider geo;
        addFloor(geo, 6400);
        addWallWithDoor(geo, second);
        geo.build();
        NavWorldDesc desc = deterministicWorld(geo);
        NavWorld world(desc);
        world.ground()->buildTilesInRegion(geo.worldBounds());
        world.obstacles().add(doorInWall(ObstacleState::Blocked));
        world.update(1.0 / 60.0);
        const DVec3 start{3120, 3100, 0}, goal{5400, 3100, 0}; // 20 cm from the door panel

        const FastEstimateResult e = world.quickProbe(start, goal, AgentProfile{});
        PathRequestDesc rq;
        rq.start = start;
        rq.goal = goal;
        rq.profile.refineWindowTiles = 8;
        const PathState* s = runRequest(world, world.requestPath(rq));
        const FinePathResult fine = findFinePath(*world.ground(), start, goal);
        if (!second) {
            CHECK(e.state == FeasibilityState::DefinitelyBlocked);
            CHECK_MSG(e.confidence < 0.99f, "a door may open: confidence %.2f", static_cast<double>(e.confidence));
            CHECK(s->stage == PathStage::Failed);
            CHECK_MSG(!fine.found, "length %.0f cm through the closed door", fine.length);
            continue;
        }
        CHECK(e.state == FeasibilityState::LikelyPassable);
        REQUIRE(s->stage == PathStage::Complete);
        REQUIRE(fine.found);
        CHECK_MSG(waypointsLength(s->refined) > 5000.0, "length %.0f cm", waypointsLength(s->refined));
        CHECK_MSG(fine.length > 5000.0, "length %.0f cm", fine.length);
    }
}

// B3: a path that was complete when a door closed stayed complete, without any flag, through the closed door.
TEST_CASE("DynamicWorld.DoorClosingInvalidatesThePath") {
    for (const bool second : {false, true}) {
        for (const bool withView : {false, true}) {
            TriangleMeshProvider geo;
            addFloor(geo, 6400);
            addWallWithDoor(geo, second);
            geo.build();
            const NavWorldDesc desc = deterministicWorld(geo);
            NavWorld world(desc);
            world.ground()->buildTilesInRegion(geo.worldBounds());
            const ObstacleId door = world.obstacles().add(doorInWall(ObstacleState::Open));
            world.update(1.0 / 60.0);
            const LayeredKnowledgeView omniscient(KnowledgeMode::Omniscient, &world.obstacles());
            PathRequestDesc rq;
            rq.start = {1000, 3100, 0};
            rq.goal = {5400, 3100, 0};
            rq.profile.refineWindowTiles = 8;
            if (withView) rq.view = &omniscient;
            const PathRequestId id = world.requestPath(rq);
            const PathState* s = runRequest(world, id);
            REQUIRE(s->stage == PathStage::Complete);
            CHECK_NEAR(waypointsLength(s->refined), 4400.0, 50.0);

            world.obstacles().setState(door, ObstacleState::Blocked);
            for (int i = 0; i < 30; ++i) world.update(1.0 / 60.0);
            CHECK_MSG(s->flags & PathFlag_PathInvalidatedByDiscovery, "stage %d, view %d", static_cast<int>(s->stage), withView);
            if (second) {
                CHECK(s->stage == PathStage::Complete);
                CHECK(blockedSegments(*world.ground(), s->refined) == 0);
                CHECK_MSG(waypointsLength(s->refined) > 5000.0, "length %.0f cm", waypointsLength(s->refined));
            } else {
                CHECK(s->stage == PathStage::Failed);
                CHECK(s->refined.empty()); // nothing left to follow into the door
            }

            // The door opens again: a refused request is searched again.
            world.obstacles().setState(door, ObstacleState::Open);
            for (int i = 0; i < 30; ++i) world.update(1.0 / 60.0);
            CHECK(s->stage == PathStage::Complete);
            CHECK(blockedSegments(*world.ground(), s->refined) == 0);
        }
    }
}

// B3, same defect: a crate dropped on the path, in every domain that cuts or tests obstacles.
TEST_CASE("DynamicWorld.CrateDroppedOnThePathInvalidatesIt") {
    TriangleMeshProvider geo;
    addFloor(geo, 6400);
    geo.setWorldBounds(DAabb({0, 0, -400}, {6399, 6399, 6000}));
    geo.build();
    for (const LocomotionDomain kind : {LocomotionDomain::Ground, LocomotionDomain::Volumetric3D}) {
        const bool air = kind == LocomotionDomain::Volumetric3D;
        NavWorldDesc desc = deterministicWorld(geo);
        desc.enableGround = !air;
        desc.enableVolumetric = air;
        desc.volumetric.maxDepth = 5;
        NavWorld world(desc);
        const INavDomain& domain = *world.domain(kind);
        world.domain(kind)->buildTilesInRegion(geo.worldBounds());
        world.update(1.0 / 60.0);
        const double h = air ? 3000.0 : 0.0;
        PathRequestDesc rq;
        rq.start = {1000, 3100, h};
        rq.goal = {5400, 3100, h};
        rq.profile.domain = kind;
        rq.profile.refineWindowTiles = 8;
        const PathRequestId id = world.requestPath(rq);
        const PathState* s = runRequest(world, id);
        REQUIRE(s->stage == PathStage::Complete);
        world.pathfinder().updateAgentPosition(id, {3000, 3100, h});

        // Behind the agent: the path is left alone.
        ObstacleDesc crate;
        crate.halfExtents = {100, 100, 100};
        crate.center = {2000, 3100, h + 50.0};
        const ObstacleId behind = world.obstacles().add(crate);
        for (int i = 0; i < 10; ++i) world.update(1.0 / 60.0);
        CHECK_MSG(s->replans == 0 && s->stage == PathStage::Complete, "domain %s: %u replan(s)", toString(kind), s->replans);

        // Ahead of the agent: planned again around it.
        crate.center = {4200, 3100, h + 50.0};
        world.obstacles().add(crate);
        for (int i = 0; i < 30; ++i) world.update(1.0 / 60.0);
        CHECK_MSG(s->replans == 1, "domain %s: %u replan(s)", toString(kind), s->replans);
        CHECK(blockedSegments(domain, s->refined) == 0);
        REQUIRE(s->stage == PathStage::Complete);
        CHECK(distance(s->refined.front().position, DVec3{3000, 3100, h}) < 5.0);
        (void)world.obstacles().remove(behind);
    }
}

// B4: a flow field ignored the doors that opened or closed after its creation.
TEST_CASE("DynamicWorld.FlowFieldFollowsDoors") {
    TriangleMeshProvider geo;
    addFloor(geo, 6400);
    addWallWithDoor(geo, true);
    geo.build();
    const DVec3 start{2000, 3100, 0}, goal{5400, 3100, 0};
    for (const bool closes : {true, false}) {
        for (const bool warm : {false, true}) {
            NavWorldDesc desc = deterministicWorld(geo);
            desc.enableCrowd = true;
            NavWorld world(desc);
            world.ground()->buildTilesInRegion(geo.worldBounds());
            const ObstacleId door = world.obstacles().add(doorInWall(closes ? ObstacleState::Open : ObstacleState::Blocked));
            world.update(1.0 / 60.0);
            const FlowFieldId field = world.createFlowField(LocomotionDomain::Ground, goal);
            if (warm) (void)world.flowFields().get(field)->computeAllBuiltTiles();
            CrowdAgentDesc a;
            a.position = start;
            a.flowField = field;
            const AgentId agent = world.crowd()->addAgent(a);

            world.obstacles().setState(door, closes ? ObstacleState::Blocked : ObstacleState::Open);
            DVec3 last = world.crowd()->agentPosition(agent);
            double travelled = 0.0;
            for (int i = 0; i < 60 * 60 && distance(last, goal) > 150.0; ++i) {
                world.update(1.0 / 60.0);
                const DVec3 p = world.crowd()->agentPosition(agent);
                travelled += distance(p, last);
                last = p;
            }
            CHECK_MSG(distance(last, goal) <= 150.0, "door %s, %s tiles: stopped at (%.0f, %.0f)", closes ? "closed" : "opened",
                      warm ? "warm" : "lazy", last.x, last.y);
            const double best = findFinePath(*world.ground(), start, goal).length;
            CHECK_MSG(travelled < best * 1.35, "door %s, %s tiles: travelled %.0f cm, best path %.0f cm", closes ? "closed" : "opened",
                      warm ? "warm" : "lazy", travelled, best);
        }
    }
}

// A2: a door in the air closes, then opens, under a finished path, a search and a field.
TEST_CASE("DynamicWorld.DoorInTheAir") {
    TriangleMeshProvider geo;
    addWallWithTwoOpenings(geo);
    geo.setWorldBounds(DAabb({1, 1, 1}, {6399, 6399, 6399})); // no tile below or beside the wall
    geo.build();
    NavWorldDesc desc = deterministicWorld(geo);
    desc.enableGround = false;
    desc.enableVolumetric = true;
    desc.enableCrowd = true;
    NavWorld world(desc);
    world.volumetric()->buildTilesInRegion(geo.worldBounds());
    ObstacleDesc shutter;
    shutter.center = {3200, 1400, 1400};
    shutter.halfExtents = {60, 400, 400};
    shutter.state = ObstacleState::Open;
    const ObstacleId door = world.obstacles().add(shutter);
    world.update(1.0 / 60.0);
    const DVec3 start{1000, 1400, 1400}, goal{5400, 1400, 1400};
    PathRequestDesc rq;
    rq.start = start;
    rq.goal = goal;
    rq.profile.domain = LocomotionDomain::Volumetric3D;
    rq.profile.refineWindowTiles = 12;
    const PathRequestId id = world.requestPath(rq);
    const PathState* s = runRequest(world, id);
    REQUIRE(s->stage == PathStage::Complete);
    CHECK_NEAR(waypointsLength(s->refined), 4400.0, 10.0);

    const FlowFieldId field = world.createFlowField(LocomotionDomain::Volumetric3D, goal);
    (void)world.flowFields().get(field)->computeAllBuiltTiles();
    for (const bool closed : {true, false}) {
        world.obstacles().setState(door, closed ? ObstacleState::Blocked : ObstacleState::Open);
        if (!closed) world.pathfinder().invalidate(id, 0); // the long way round is still a valid path
        for (int i = 0; i < 60; ++i) world.update(1.0 / 60.0);
        CHECK_MSG(s->stage == PathStage::Complete, "closed %d: stage %d", closed, static_cast<int>(s->stage));
        CHECK(blockedSegments(*world.volumetric(), s->refined) == 0);
        const double length = waypointsLength(s->refined);
        CHECK_MSG(closed ? length > 6000.0 : length < 4410.0, "closed %d: length %.0f cm", closed, length);

        CrowdAgentDesc a;
        a.position = start;
        a.domain = LocomotionDomain::Volumetric3D;
        a.flowField = field;
        const AgentId agent = world.crowd()->addAgent(a);
        DVec3 last = start;
        double travelled = 0.0;
        int through = 0;
        for (int i = 0; i < 60 * 60 && distance(last, goal) > 200.0; ++i) {
            world.update(1.0 / 60.0);
            const DVec3 p = world.crowd()->agentPosition(agent);
            travelled += distance(p, last);
            const bool inDoor = cyskalyr::abs(p.x - 3200) < 60 && cyskalyr::abs(p.y - 1400) < 400 && cyskalyr::abs(p.z - 1400) < 400;
            through += inDoor ? 1 : 0;
            last = p;
        }
        CHECK_MSG(distance(last, goal) <= 200.0, "closed %d: stopped at (%.0f, %.0f, %.0f)", closed, last.x, last.y, last.z);
        CHECK_MSG(closed ? through == 0 : through > 0, "closed %d: %d frames inside the door", closed, through);
        CHECK_MSG(travelled < length * 1.5, "closed %d: travelled %.0f cm, path %.0f cm", closed, travelled, length);
        world.crowd()->removeAgent(agent);
    }
}

// A2: the same on tiles of a coarser level.
TEST_CASE("DynamicWorld.DoorAtCoarseLevels") {
    TriangleMeshProvider geo;
    addFloor(geo, 12800);
    geo.addBox({6400, 2000, 150}, {50, 2000, 150}); // openings at y 4000..5200 (door) and above 10 000
    geo.addBox({6400, 7600, 150}, {50, 2400, 150});
    geo.build();
    for (const cysokl::u8 level : {cysokl::u8{1}, cysokl::u8{2}}) {
        NavWorld world(deterministicWorld(geo));
        ObstacleDesc d;
        d.center = {6400, 4600, 100};
        d.halfExtents = {60, 700, 100};
        d.state = ObstacleState::Open;
        const ObstacleId door = world.obstacles().add(d);
        PathRequestDesc rq;
        rq.start = {2000, 4600, 0};
        rq.goal = {10800, 4600, 0};
        rq.profile.resolutionLevel = level;
        rq.profile.refineWindowTiles = 20;
        const PathRequestId id = world.requestPath(rq);
        const PathState* s = runRequest(world, id, 400);
        CHECK_MSG(s->stage == PathStage::Complete, "level %d: stage %d", level, static_cast<int>(s->stage));
        CHECK_NEAR(waypointsLength(s->refined), 8800.0, 200.0);
        world.obstacles().setState(door, ObstacleState::Blocked);
        for (int i = 0; i < 60; ++i) world.update(1.0 / 60.0);
        CHECK_MSG(s->stage == PathStage::Complete, "level %d, closed: stage %d", level, static_cast<int>(s->stage));
        CHECK((s->flags & PathFlag_PathInvalidatedByDiscovery) != 0);
        CHECK(blockedSegments(*world.ground(), s->refined) == 0);
        CHECK_MSG(waypointsLength(s->refined) > 13000.0, "level %d, closed: length %.0f cm", level, waypointsLength(s->refined));
    }
}

// B4: what counts for a field with a view is what the view believes.
TEST_CASE("DynamicWorld.FlowFieldFollowsBeliefs") {
    TriangleMeshProvider geo;
    addFloor(geo, 6400);
    addWallWithDoor(geo, true);
    geo.build();
    NavWorldDesc desc = deterministicWorld(geo);
    NavWorld world(desc);
    world.ground()->buildTilesInRegion(geo.worldBounds());
    const ObstacleId door = world.obstacles().add(doorInWall(ObstacleState::Open));
    world.update(1.0 / 60.0);
    NavMemoryLayer memory;
    memory.setObstacle(door, KnownState::Open, 1.0);
    LayeredKnowledgeView view(KnowledgeMode::KnownMap_DynamicFog, &world.obstacles());
    REQUIRE(view.pushLayer(&memory));
    FlowFieldManager& fields = world.flowFields();
    const FlowFieldId id = world.createFlowField(LocomotionDomain::Ground, {5400, 3100, 0}, &view);
    NavLocation from;
    REQUIRE(world.ground()->locate({2000, 3100, 0}, 200.0, from));
    const auto remaining = [&] {
        (void)fields.get(id)->computeAllBuiltTiles();
        return fields.get(id)->distanceToGoal(from.node);
    };
    const float open = remaining();

    world.obstacles().setState(door, ObstacleState::Blocked); // nobody saw it
    CHECK(fields.refreshStale() == 0);
    CHECK_NEAR(remaining(), open, 1.0);
    memory.setObstacle(door, KnownState::Blocked, 2.0); // now somebody did
    CHECK(fields.refreshStale() == 1);
    CHECK_MSG(remaining() > open + 2000.0f, "remaining %.0f cm, %.0f cm with the door open", remaining(), open);
    CHECK(fields.refreshStale() == 0); // up to date
}

namespace {

/// Floor with five walls, each open at the other end than the one before: the route zigzags through all of them.
void addZigzag(TriangleMeshProvider& geo) {
    addFloor(geo, 6400);
    for (int i = 0; i < 5; ++i) geo.addBox({1000.0 + i * 1000.0, (i & 1) ? 2700.0 : 3700.0, 150}, {50, 2700, 150});
    geo.build();
}

/// Segments that cross a wall, whatever the obstacles.
int segmentsThroughWalls(const INavDomain& domain, const std::vector<NavWaypoint>& w) {
    struct NoObstacle final : INavQueryFilter {
        bool obstacleBlocks(ObstacleId) const override { return false; }
    } noObstacle;
    return blockedSegments(domain, w, &noObstacle);
}

} // namespace

// B6: a search spread over several frames kept the node ids it had read before an obstacle re-cut the tiles, and
// the smoothing skipped the links it no longer found: straight segments through the walls.
TEST_CASE("DynamicWorld.SlicedSearchSurvivesObstacleCuts") {
    TriangleMeshProvider geo;
    addZigzag(geo);
    const UniformGravity gravity({0, 0, 1});
    const DVec3 start{400, 400, 0}, goal{6000, 6000, 0};
    int outdated = 0;
    for (const cysokl::u32 slice : {20u, 60u, 120u, 200u}) {
        for (int pos = 0; pos < 6; ++pos) {
            DynamicObstacleSet obstacles;
            GroundNavMesh ground(geo, gravity, {}, &obstacles);
            ground.buildTilesInRegion(geo.worldBounds());
            const DomainSearchGraph graph(ground);
            FineSearch search;
            const auto begin = [&] {
                NavLocation a, b;
                REQUIRE(ground.locate(start, 200.0, a) && ground.locate(goal, 200.0, b));
                FineSearchParams p;
                p.graph = &graph;
                p.startNode = a.node;
                p.startPos = a.position;
                p.goalNode = b.node;
                p.goalPos = b.position;
                search.begin(p);
            };
            begin();
            if (search.step(slice) != SearchStatus::Running) continue;
            ObstacleDesc crate;
            crate.center = {500.0 + pos * 1000.0, 3200.0 + (pos % 3) * 150.0, 60};
            crate.halfExtents = {60, 60, 60};
            obstacles.add(crate);
            REQUIRE(ground.syncObstacles() > 0);
            if (search.run() == SearchStatus::Outdated) {
                ++outdated;
                begin();
                (void)search.run();
            }
            REQUIRE(search.status() == SearchStatus::Found);
            std::vector<NavWaypoint> w;
            REQUIRE(ground.smoothPath(search.corridor(), start, goal, w));
            CHECK_MSG(blockedSegments(ground, w) == 0, "slice %u, crate %d: %d segment(s) through a wall or the crate", slice, pos,
                      blockedSegments(ground, w));

            // The corridor of a finished search ages the same way: refused, never patched up.
            crate.center.y += 300.0;
            obstacles.add(crate);
            REQUIRE(ground.syncObstacles() > 0);
            CHECK(search.checkOutdated());
            CHECK(search.status() == SearchStatus::Outdated);
        }
    }
    CHECK(outdated > 0);
}

// B6: same defect seen from the requests, while a crate moves through the tiles on every frame.
TEST_CASE("DynamicWorld.MovingCrateDuringTheSearch") {
    TriangleMeshProvider geo;
    addZigzag(geo);
    NavWorldDesc desc = deterministicWorld(geo);
    desc.pathBudgetMs = 0.01; // a slice expands only a few nodes per frame
    desc.pathfinding.sliceMs = 0.01;
    NavWorld world(desc);
    world.ground()->buildTilesInRegion(geo.worldBounds());
    ObstacleDesc crate;
    crate.halfExtents = {60, 60, 60};
    crate.center = {1500, 3200, 60};
    const ObstacleId id = world.obstacles().add(crate);
    world.update(1.0 / 60.0);
    int bad = 0, plans = 0;
    for (int k = 0; k < 8; ++k) {
        PathRequestDesc rq;
        rq.start = {400, 400.0 + k * 200.0, 0};
        rq.goal = {6000, 6000, 0};
        rq.profile.refineWindowTiles = 20;
        const PathRequestId path = world.requestPath(rq);
        const PathState* s = world.pathfinder().get(path);
        int frame = 0;
        for (; frame < 400 && s->stage != PathStage::Complete; ++frame) {
            crate.center.x = 1500.0 + ((frame * 90) % 4000);
            crate.center.y = 3200.0 + ((frame * 37) % 900);
            (void)world.obstacles().setTransform(id, crate.center, crate.rotation);
            world.update(1.0 / 60.0);
        }
        CHECK_MSG(s->stage == PathStage::Complete, "request %d: stage %d after %d frames", k, static_cast<int>(s->stage), frame);
        plans += static_cast<int>(s->refinements);
        bad += segmentsThroughWalls(*world.ground(), s->refined);
        world.pathfinder().cancel(path);
    }
    CHECK_MSG(bad == 0, "%d segment(s) through the walls in %d plans", bad, plans);
}

// B6, same defect in the crowd: the polygon an agent stands on is a node id too. After a re-cut it named another
// polygon, whose direction the agent followed for one frame, hence on every frame while a crate moves nearby.
TEST_CASE("DynamicWorld.CrowdAgentKeepsItsWayWhileTilesChange") {
    TriangleMeshProvider geo;
    addZigzag(geo);
    double travelled[2] = {0.0, 0.0};
    for (const bool moving : {false, true}) {
        NavWorldDesc desc = deterministicWorld(geo);
        desc.enableCrowd = true;
        NavWorld world(desc);
        world.ground()->buildTilesInRegion(geo.worldBounds());
        ObstacleDesc crate;
        crate.halfExtents = {60, 60, 60};
        crate.center = {200, 200, 60};
        const ObstacleId id = world.obstacles().add(crate);
        world.update(1.0 / 60.0);
        const DVec3 goal{2500, 1000, 0};
        CrowdAgentDesc a;
        a.position = {700, 1200, 0};
        a.maxSpeed = 300.0f;
        a.flowField = world.createFlowField(LocomotionDomain::Ground, goal);
        const AgentId agent = world.crowd()->addAgent(a);
        DVec3 last = world.crowd()->agentPosition(agent);
        for (int i = 0; i < 60 * 60 && distance(last, goal) > 150.0; ++i) {
            if (moving) { // in the tile of the agent, away from its way
                crate.center = {150.0 + (i * 7) % 200, 150.0 + (i * 13) % 400, 60};
                (void)world.obstacles().setTransform(id, crate.center, crate.rotation);
            }
            world.update(1.0 / 60.0);
            const DVec3 p = world.crowd()->agentPosition(agent);
            travelled[moving] += distance(p, last);
            last = p;
        }
        CHECK_MSG(distance(last, goal) <= 150.0, "crate %s: stopped at (%.0f, %.0f)", moving ? "moving" : "still", last.x, last.y);
    }
    CHECK_MSG(travelled[1] < travelled[0] * 1.05, "travelled %.0f cm, %.0f cm when nothing moves", travelled[1], travelled[0]);
}

// B7: a one-metre crate closed the whole 64 m leaf of an empty sky.
TEST_CASE("DynamicWorld.CrateOnlyClosesTheAirAroundIt") {
    TriangleMeshProvider geo;
    geo.setWorldBounds(DAabb({0, 0, 0}, {19199, 6399, 6399}));
    geo.addBox({100, 100, 5}, {50, 50, 5});
    geo.build();
    DynamicObstacleSet obstacles;
    VolumetricSvo svo(geo, {}, &obstacles);
    svo.buildTilesInRegion(geo.worldBounds());
    const TileKey middle = svo.tileAt({9600, 200, 200});
    const cysokl::u32 emptyNodes = svo.nodeCount(middle);
    const auto fly = [&](const DVec3& a, const DVec3& b, const char* what) {
        const FinePathResult r = findFinePath(svo, a, b);
        CHECK_MSG(r.found, "%s: no path", what);
        CHECK_MSG(blockedSegments(svo, r.waypoints) == 0, "%s: %d blocked segment(s)", what, blockedSegments(svo, r.waypoints));
        CHECK_MSG(r.length < distance(a, b) * 1.10, "%s: length %.0f cm for %.0f", what, r.length, distance(a, b));
    };
    ObstacleDesc crate;
    crate.center = {9600, 200, 200};
    const ObstacleId id = obstacles.add(crate);
    (void)svo.syncObstacles();
    fly({7000, 3200, 3200}, {12000, 3200, 3200}, "crate in the corner, inside the tile");
    fly({3000, 3200, 3200}, {16000, 3200, 3200}, "crate in the corner, across the tile");
    fly({7000, 250, 250}, {12000, 250, 250}, "round the crate");
    // Across a tile border, then away: the tile gets its single empty node back.
    REQUIRE(obstacles.setTransform(id, {6400, 3200, 3200}, {}));
    (void)svo.syncObstacles();
    fly({3000, 3200, 3200}, {16000, 3200, 3200}, "crate on a tile border");
    // Every link has its way back, between split and whole leaves, inside a tile and across the border.
    std::vector<FineNodeRef> nodes;
    svo.fineNodesInBox(geo.worldBounds(), 0, nodes);
    CHECK(nodes.size() > 60);
    std::vector<FineEdge> there, back;
    for (const FineNodeRef& n : nodes) {
        there.clear();
        svo.fineNeighbors(n, there);
        CHECK(there.size() >= 3);
        for (const FineEdge& e : there) {
            back.clear();
            svo.fineNeighbors(e.to, back);
            CHECK(std::count_if(back.begin(), back.end(), [&](const FineEdge& b) { return b.to == n; }) == 1);
        }
    }
    crate.center = {9600, 3200, 3200};
    crate.halfExtents = {50, 1200, 1200};
    const ObstacleId panel = obstacles.add(crate);
    (void)svo.syncObstacles();
    NavLocation inPanel;
    REQUIRE(svo.locate({9600, 3200, 3200}, 50.0, inPanel));
    CHECK(svo.fineNodeObstacle(inPanel.node) == panel);
    fly({3000, 3200, 3200}, {16000, 3200, 3200}, "round a 24 m panel");
    REQUIRE(obstacles.setState(panel, ObstacleState::Open));
    fly({7000, 3200, 3200}, {12000, 3200, 3200}, "through the open panel");
    REQUIRE(obstacles.remove(id) && obstacles.remove(panel));
    (void)svo.syncObstacles();
    CHECK_MSG(svo.nodeCount(middle) == emptyNodes, "%u nodes left, %u at first", svo.nodeCount(middle), emptyNodes);
    // A tile built after the crate knows it too.
    crate.halfExtents = {50, 50, 50};
    (void)obstacles.add(crate);
    (void)svo.syncObstacles();
    REQUIRE(svo.buildTileNow(middle));
    fly({7000, 3200, 3200}, {12000, 3200, 3200}, "tile built after the crate");
}

namespace {

/// Follows a field without fine tiles and one with all of them, plus the components, against new ones.
struct FollowedFields {
    const INavDomain& domain;
    HpaGraph graph;
    FlowFieldManager fields;
    FlowFieldId macro, fine;
    const INavKnowledgeView* view;

    FollowedFields(const INavDomain& d, const DVec3& goal, const INavKnowledgeView* v = nullptr) : domain(d), graph(d), view(v) {
        macro = fields.create(d, goal, view);
        fine = fields.create(d, goal, view);
        (void)fields.get(fine)->computeAllBuiltTiles();
        (void)graph.updateComponents();
    }
    /// `budget`: macro nodes per call of refreshStale(), which is then called until everything is up to date.
    void check(const char* what, int step, cysokl::u32 budget) {
        (void)graph.updateComponents();
        CHECK_MSG(wrongComponents(graph) == 0, "%s, step %d: %d nodes with wrong components", what, step, wrongComponents(graph));
        int calls = 0;
        while ((fields.get(macro)->stale() || fields.get(fine)->stale()) && calls < 10) {
            (void)fields.refreshStale(budget);
            ++calls;
        }
        CHECK_MSG(calls <= 2, "%s, step %d: %d calls to refresh two fields", what, step, calls);
        while (fields.processRequests() > 0) {}
        std::vector<TileKey> tiles;
        domain.builtTiles(tiles);
        for (const TileKey& k : tiles) { // agents ask for those that did not lead anywhere
            if (!fields.get(fine)->hasTile(k)) (void)fields.get(fine)->computeTile(k);
        }
        const float wrongMacro = wrongDistance(domain, *fields.get(macro), false, view);
        const float wrongFine = wrongDistance(domain, *fields.get(fine), true, view);
        CHECK_MSG(wrongMacro == 0.0f, "%s, step %d: macro distances wrong by %.2f cm", what, step, wrongMacro);
        CHECK_MSG(wrongFine < 0.5f, "%s, step %d: fine distances wrong by %.2f cm", what, step, wrongFine);
    }
};

} // namespace

// O1: one crate that moves made every frame read the whole macro graph again, once for the components and once more
// per flow field.
TEST_CASE("DynamicWorld.OneMovingCrateReadsOnlyWhatIsAroundIt") {
    TriangleMeshProvider geo;
    addFloor(geo, 38390);
    geo.build();
    DynamicObstacleSet obstacles;
    const UniformGravity gravity({0, 0, 1});
    GroundNavMesh mesh(geo, gravity, {}, &obstacles);
    mesh.buildTilesInRegion(geo.worldBounds());
    CHECK(mesh.builtTileCount() >= 144);
    ObstacleDesc crate;
    crate.center = {17000, 17000, 60};
    const ObstacleId id = obstacles.add(crate);
    (void)mesh.syncObstacles();
    CountingDomain domain(mesh);
    HpaGraph graph(domain);
    (void)graph.updateComponents();
    FlowFieldManager fields;
    for (int i = 0; i < 4; ++i) CHECK(fields.create(domain, {1000.0 + 9000.0 * i, 3000, 0}) != kNoFlowField);
    cysokl::u32 worst = 0;
    for (int i = 0; i < 20; ++i) {
        REQUIRE(obstacles.setTransform(id, {17000.0 + 50.0 * i, 17000, 60}, {}));
        CHECK(mesh.syncObstacles() > 0);
        domain.reads = 0;
        (void)graph.updateComponents();
        (void)fields.refreshStale();
        worst = std::max(worst, domain.reads);
    }
    CHECK_MSG(worst < 80, "%u reads of the macro graph in one frame, for %zu tiles", worst, mesh.builtTileCount());
}

// O1: what is computed again in part is what a whole computation gives, after any change.
TEST_CASE("DynamicWorld.FieldsAndComponentsFollowTheGround") {
    TriangleMeshProvider geo;
    addFloor(geo, 38390);
    for (int i = 0; i < 240; ++i) geo.addBox({(i * 7919) % 37000 + 600.0, (i * 104729) % 37000 + 600.0, 150}, {300.0 + (i * 37) % 500, 200, 150});
    geo.addBox({19000, 14000, 150}, {50, 14000, 150}); // a wall, open beyond y = 28000
    geo.addBox({43000, 4000, 0}, {2000, 2000, 20}); // an island that only links reach
    geo.build();
    DynamicObstacleSet obstacles;
    const UniformGravity gravity({0, 0, 1});
    GroundNavMesh mesh(geo, gravity, {}, &obstacles);
    mesh.buildTilesInRegion(geo.worldBounds());
    ObstacleDesc desc;
    desc.halfExtents = {150, 150, 60};
    desc.center = {4000, 4000, 60};
    const ObstacleId crate = obstacles.add(desc);
    desc.center = {19000, 30000, 60};
    desc.halfExtents = {150, 1500, 60};
    const ObstacleId second = obstacles.add(desc);
    (void)mesh.syncObstacles();
    for (const cysokl::u32 budget : {8192u, 1u}) {
        FollowedFields followed(mesh, {30000, 3000, 0});
        cysokl::u32 link = 0;
        for (int step = 0; step < 24; ++step) {
            const char* what = "crates";
            REQUIRE(obstacles.setTransform(crate, {3000.0 + (step * 997) % 30000, 3000.0 + (step * 2311) % 30000, 60}, {}));
            if (step % 5 == 1) {
                what = "state of a crate";
                obstacles.setState(second, step % 2 == 0 ? ObstacleState::Blocked : ObstacleState::Open);
            } else if (step % 5 == 2) {
                what = "tile that comes or goes";
                const TileKey k = mesh.tileAt({20000.0, 30000.0 + (step / 10) * 3200.0, 0}, 0);
                if (step % 2 == 0) {
                    mesh.evictTile(k);
                } else {
                    mesh.commitTile(mesh.buildTile(k));
                }
            } else if (step % 5 == 3) {
                what = "link that comes or goes";
                if (link != 0) {
                    CHECK(mesh.removeOffMeshLink(link));
                    link = 0;
                } else {
                    OffMeshLinkDesc l;
                    l.start = step < 10 ? DVec3{1000, 37000, 0} : DVec3{37000, 1000, 0};
                    l.end = {43000, 4000, 20};
                    l.bidirectional = step < 10;
                    link = mesh.addOffMeshLink(l);
                }
            } else if (step % 5 == 4) {
                what = "crate on the start of the link";
                REQUIRE(obstacles.setTransform(crate, step < 10 ? DVec3{1000, 37000, 60} : DVec3{37000, 1000, 60}, {}));
            }
            (void)mesh.syncObstacles();
            followed.check(what, step, budget);
        }
        if (link != 0) CHECK(mesh.removeOffMeshLink(link));
    }
}

TEST_CASE("DynamicWorld.FieldsFollowCratesOnSurfacesAndInTheAir") {
    TriangleMeshProvider geo;
    geo.setWorldBounds(DAabb({0, 0, 0}, {12799, 6399, 6399}));
    geo.addBox({6400, 3200, 1500}, {200, 3199, 1500});
    geo.addBox({3000, 3000, 100}, {1500, 1500, 100});
    geo.build();
    DynamicObstacleSet obstacles;
    VolumetricSvo svo(geo, {}, &obstacles);
    svo.buildTilesInRegion(geo.worldBounds());
    SurfaceNavConfig surfaceConfig;
    SurfaceNavGraph surface(geo, surfaceConfig, &obstacles);
    surface.buildTilesInRegion(geo.worldBounds());
    ObstacleDesc desc;
    desc.center = {5000, 3000, 2500};
    desc.halfExtents = {200, 200, 200};
    const ObstacleId crate = obstacles.add(desc);
    (void)svo.syncObstacles();
    (void)surface.syncObstacles();
    FollowedFields air(svo, {10000, 3000, 1000}), walls(surface, {6600, 500, 1000});
    for (int step = 0; step < 8; ++step) {
        REQUIRE(obstacles.setTransform(crate, {5400.0 + step * 150, 3000, step % 2 == 0 ? 3000.0 : 2500.0}, {}));
        (void)svo.syncObstacles();
        (void)surface.syncObstacles();
        air.check("air", step, 8192);
        walls.check("surface", step, 8192);
    }
}

// O1: a field that waits for its turn still leads over the ground that changed.
TEST_CASE("DynamicWorld.WaitingFieldsKnowTheChangedGround") {
    TriangleMeshProvider geo;
    addFloor(geo, 25590);
    geo.build();
    DynamicObstacleSet obstacles;
    const UniformGravity gravity({0, 0, 1});
    GroundNavMesh mesh(geo, gravity, {}, &obstacles);
    mesh.buildTilesInRegion(geo.worldBounds());
    ObstacleDesc desc;
    desc.center = {11000, 11000, 60};
    const ObstacleId crate = obstacles.add(desc);
    (void)mesh.syncObstacles();
    FlowFieldManager fields;
    for (int i = 0; i < 4; ++i) CHECK(fields.create(mesh, {1000.0 + 7000.0 * i, 1000, 0}) != kNoFlowField);
    obstacles.setState(crate, ObstacleState::Open); // everything has to be computed again
    REQUIRE(obstacles.setTransform(crate, {14000, 11000, 60}, {}));
    (void)mesh.syncObstacles();
    CHECK(fields.refreshStale(1) == 1);
    std::vector<FineNodeRef> nodes;
    mesh.fineNodesInBox(mesh.tileBounds(mesh.tileAt({11000, 11000, 0}, 0)), 0, nodes);
    mesh.fineNodesInBox(mesh.tileBounds(mesh.tileAt({14000, 11000, 0}, 0)), 0, nodes);
    REQUIRE(!nodes.empty());
    for (int i = 1; i <= 4; ++i) {
        FlowField fresh(mesh, fields.get(static_cast<FlowFieldId>(i))->goal());
        fresh.computeMacro();
        for (const FineNodeRef& n : nodes) CHECK_NEAR(fields.get(static_cast<FlowFieldId>(i))->distanceToGoal(n), fresh.distanceToGoal(n), 1.0);
    }
    int calls = 1;
    while (fields.refreshStale(1) != 0) ++calls;
    CHECK(calls == 4);
    for (int i = 1; i <= 4; ++i) CHECK(!fields.get(static_cast<FlowFieldId>(i))->stale());
}

// O1, B11: a one-way link does not make a known route both ways.
TEST_CASE("DynamicWorld.OneWayLinkIsNoKnownWayBack") {
    TriangleMeshProvider geo;
    addFloor(geo, 3000);
    geo.addBox({5000, 1500, 0}, {1000, 1000, 20});
    geo.build();
    const UniformGravity gravity({0, 0, 1});
    GroundNavMesh mesh(geo, gravity, {});
    mesh.buildTilesInRegion(geo.worldBounds());
    HpaGraph graph(mesh);
    (void)graph.updateComponents();
    MacroNodeId a, b;
    REQUIRE(mesh.locateMacro({1500, 1500, 0}, a));
    REQUIRE(mesh.locateMacro({5000, 1500, 20}, b));
    CHECK(!graph.knownConnected(a, b));
    OffMeshLinkDesc link;
    link.start = {2500, 1500, 0};
    link.end = {4500, 1500, 20};
    link.bidirectional = false;
    const cysokl::u32 oneWay = mesh.addOffMeshLink(link);
    (void)graph.updateComponents();
    CHECK(!graph.knownConnected(b, a));
    CHECK(!graph.definitelyDisconnected(a, b, true));
    REQUIRE(mesh.removeOffMeshLink(oneWay));
    link.bidirectional = true;
    CHECK(mesh.addOffMeshLink(link) != 0);
    (void)graph.updateComponents();
    CHECK(graph.knownConnected(a, b));
    CHECK(graph.knownConnected(b, a));
}

// O1: the tiles asked for beyond the budget of a call were forgotten.
TEST_CASE("DynamicWorld.TileRequestsWaitForTheirTurn") {
    TriangleMeshProvider geo;
    addFloor(geo, 12790);
    geo.build();
    const UniformGravity gravity({0, 0, 1});
    GroundNavMesh mesh(geo, gravity, {});
    mesh.buildTilesInRegion(geo.worldBounds());
    FlowFieldManager fields;
    const FlowFieldId id = fields.create(mesh, {1000, 1000, 0});
    for (int i = 0; i < 16; ++i) fields.requestTile(id, mesh.tileAt({1000.0 + 3200.0 * (i % 4), 1000.0 + 3200.0 * (i / 4), 0}, 0));
    CHECK(fields.processRequests(10) == 10);
    CHECK(fields.processRequests(10) == 6);
    CHECK(fields.get(id)->tileCount() == 16);
}

// B17: the same with dangers that are learned and forgotten while the ground changes.
TEST_CASE("DynamicWorld.FieldsFollowDangers") {
    TriangleMeshProvider geo;
    addFloor(geo, 38390);
    for (int i = 0; i < 240; ++i) geo.addBox({(i * 7919) % 37000 + 600.0, (i * 104729) % 37000 + 600.0, 150}, {300.0 + (i * 37) % 500, 200, 150});
    geo.build();
    DynamicObstacleSet obstacles;
    const UniformGravity gravity({0, 0, 1});
    GroundNavMesh mesh(geo, gravity, {}, &obstacles);
    mesh.buildTilesInRegion(geo.worldBounds());
    ObstacleDesc desc;
    desc.halfExtents = {150, 150, 60};
    desc.center = {4000, 4000, 60};
    const ObstacleId crate = obstacles.add(desc);
    (void)mesh.syncObstacles();
    NavMemoryLayer memory;
    LayeredKnowledgeView view(KnowledgeMode::KnownMap_DynamicFog, &obstacles);
    REQUIRE(view.pushLayer(&memory));
    const auto dangerAt = [&](const DVec3& p, float multiplier, double time) {
        for (int i = 0; i < 25; ++i) {
            const DVec3 q = p + DVec3{(i % 5) * 800.0, (i / 5) * 800.0, 0.0};
            (void)memory.setDanger(LocomotionDomain::Ground, mesh.memoryCellAt(q), multiplier * (multiplier > 1.0f ? 1 + i % 3 : 1), time);
        }
    };
    dangerAt({15000, 3000, 0}, 6.0f, 0.0);
    for (const cysokl::u32 budget : {8192u, 1u}) {
        FollowedFields followed(mesh, {30000, 3000, 0}, &view);
        for (int step = 0; step < 16; ++step) {
            const char* what = "crate among dangers";
            // Also in and out of the dangerous cells.
            REQUIRE(obstacles.setTransform(crate, {step % 2 == 0 ? 15500.0 + step * 150 : 3000.0 + step * 1997, 3500.0 + step * 90, 60}, {}));
            if (step % 4 == 1) {
                what = "danger learned";
                dangerAt({3000.0 + step * 2000, 9000, 0}, 2.0f + step, 1.0 + step + budget);
            } else if (step % 4 == 3) {
                what = "danger over";
                dangerAt({3000.0 + (step - 2) * 2000, 9000, 0}, 1.0f, 1.0 + step + budget);
            } else if (step % 4 == 2) {
                what = "danger that moves inside a tile"; // its mean stays the same
                const DVec3 from{29200.0 + (step / 4 % 2) * 800, 13200, 0}, to{29200.0 + (1 - step / 4 % 2) * 800, 13200, 0};
                (void)memory.setDanger(LocomotionDomain::Ground, mesh.memoryCellAt(from), 1.0f, 1.0 + step + budget);
                (void)memory.setDanger(LocomotionDomain::Ground, mesh.memoryCellAt(to), 9.0f, 1.0 + step + budget);
            }
            (void)mesh.syncObstacles();
            followed.check(what, step, budget);
        }
    }
}

CYV_TEST_MAIN()
