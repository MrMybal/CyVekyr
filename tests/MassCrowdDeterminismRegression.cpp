// Jalon 4: mass crowd. 20 000 ground agents (two crossing groups on shared flow fields) + 2 000
// drones (3D ORCA in an SVO), 4 simulation LODs. Cyngine frame: +X forward, +Y right, +Z up, 1 unit = 1 cm.
//  - stateHash64(1 thread) == stateHash64(N threads)
//  - stateHash64(Scalar) == stateHash64(SSE2 / AVX2 / AVX-512)
//  - 0 heap allocation inside updateCrowd()
//  - no excessive inter-penetration

#include "TestHarness.h"

#include "cyvekyr/core/Cpu.h"
#include "cyvekyr/core/JobSystem.h"
#include "cyvekyr/crowd/CrowdSimulator.h"
#include "cyvekyr/crowd/OrcaAvoidance.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/VolumetricSvo.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/pathfinding/FlowField.h"
#include "cyvekyr/world/NavWorld.h"

#include <cyskalyr/core/Math.h>
#include <atomic>
#include <cstdlib>
#include <new>
#include <cysokl/types/Random.h>
#include <cyskalyr/random/Distributions.h>
#include <thread>
#include <unordered_map>

using cysokl::u8;
using cysokl::u32;
using cysokl::u64;
using cyskalyr::Vec3;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

static std::atomic<unsigned long long> g_allocs{0};
static std::atomic<bool> g_counting{false};
void* operator new(std::size_t n) {
    if (g_counting.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
    if (void* p = std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t n) { return operator new(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

using namespace cyvekyr;

namespace {

struct Scene {
    TriangleMeshProvider groundGeo, airGeo;
    UniformGravity g;
    std::unique_ptr<GroundNavMesh> nav;
    std::unique_ptr<VolumetricSvo> svo;
    FlowFieldManager flows;
    FlowFieldId toEast = 0, toWest = 0;
    Scene() {
        groundGeo.addQuad({0, 0, 0}, {40000, 0, 0}, {40000, 40000, 0}, {0, 40000, 0}, 8, 8);
        for (int i = 0; i < 8; ++i) {
            groundGeo.addBox({12000.0 + 2200.0 * i, 17000.0 + 800.0 * i, 150.0}, {150, 150, 150});
        }
        groundGeo.build();
        nav = std::make_unique<GroundNavMesh>(groundGeo, g);
        nav->buildTilesInRegion(DAabb({0, 0, -100}, {39990, 39990, 300}));
        toEast = flows.create(*nav, {20000, 39000, 0});
        toWest = flows.create(*nav, {20000, 1000, 0});
        flows.get(toEast)->computeAllBuiltTiles();
        flows.get(toWest)->computeAllBuiltTiles();
        flows.reserveRequests(65536);
        cysokl::Pcg32 rng(42);
        const auto U = [](cysokl::Pcg32& g) { return cyskalyr::uniform(g, 0.0, 1.0); };
        for (int i = 0; i < 12; ++i) {
            const double right = 6000 + 28000 * U(rng); // drawn in order: right, up, forward
            const double up = 8000 + 3000 * U(rng);
            const double forward = 6000 + 28000 * U(rng);
            const DVec3 c{forward, right, up};
            const double r = 400.0 + 400.0 * U(rng);
            airGeo.addIcosphere(c, r, 2);
        }
        airGeo.setWorldBounds(DAabb({0, 0, 6400}, {44800, 44800, 12800}));
        airGeo.build();
        SvoConfig sc;
        sc.agentRadius = 60.0;
        svo = std::make_unique<VolumetricSvo>(airGeo, sc);
        svo->buildTilesInRegion(DAabb({0, 0, 6450}, {44790, 44790, 12790}));
    }
};

Scene& scene() {
    static Scene s;
    return s;
}

std::unique_ptr<CrowdSimulator> makeCrowd(IJobSystem* jobs, SimdLevel simd, u32 groundAgents, u32 drones) {
    Scene& sc = scene();
    CrowdConfig cfg;
    cfg.capacity = groundAgents + drones;
    cfg.simd = simd;
    cfg.lod.nearDistance = 4000.0f;
    cfg.lod.midDistance = 8000.0f;
    cfg.lod.farDistance = 15000.0f;
    auto c = std::make_unique<CrowdSimulator>(cfg, jobs);
    c->setGround(sc.nav.get());
    c->setVolumetric(sc.svo.get());
    c->setFlowFields(&sc.flows);
    const u32 perGroup = groundAgents / 2;
    const u32 cols = 48, rows = (perGroup + cols - 1) / cols;
    for (u32 grp = 0; grp < 2; ++grp) {
        for (u32 k = 0; k < perGroup; ++k) {
            const u32 cy = k % cols, cx = k / cols;
            CrowdAgentDesc d;
            const double y = grp == 0 ? 19400.0 - cy * 155.0 : 20600.0 + cy * 155.0;
            const double x = 20000.0 + (static_cast<double>(cx) - rows * 0.5) * 155.0 + (cy % 2) * 40.0;
            d.position = {x, y, 0};
            d.radius = 35.0f;
            d.maxSpeed = 130.0f + 20.0f * static_cast<float>((k * 7) % 5) / 4.0f;
            d.flowField = grp == 0 ? sc.toEast : sc.toWest;
            c->addAgent(d);
        }
    }
    for (u32 k = 0; k < drones; ++k) {
        const u32 side = k & 1u, idx = k / 2;
        CrowdAgentDesc d;
        d.domain = LocomotionDomain::Volumetric3D;
        const double z = 8500.0 + (idx % 10) * 250.0, x = 18000.0 + ((idx / 10) % 20) * 250.0;
        const double y = side ? 23000.0 + (idx / 200) * 250.0 : 17000.0 - (idx / 200) * 250.0;
        d.position = {x, y, z};
        d.target = {x, side ? 15000.0 : 25000.0, z + (side ? 400.0 : -400.0)};
        d.radius = 60.0f;
        d.maxSpeed = 600.0f;
        c->addAgent(d);
    }
    const DVec3 viewer{20000, 20000, 0};
    c->setViewers(&viewer, 1);
    return c;
}

struct RunResult {
    std::vector<u64> hashes;
    double msPerFrame = 0.0;
    unsigned long long allocs = 0;
};

RunResult run(IJobSystem* jobs, SimdLevel simd, u32 frames, u32 groundAgents, u32 drones, std::unique_ptr<CrowdSimulator>* keep = nullptr) {
    RunResult r;
    auto c = makeCrowd(jobs, simd, groundAgents, drones);
    const float dt = 1.0f / 30.0f;
    double total = 0.0;
    for (u32 f = 0; f < frames; ++f) {
        c->prepare();
        const bool measure = f >= 5;
        if (measure) {
            g_allocs = 0;
            g_counting = true;
        }
        const double t0 = cyvtest::nowMs();
        c->updateCrowd(dt);
        const double t1 = cyvtest::nowMs();
        if (measure) {
            g_counting = false;
            r.allocs += g_allocs.load();
            total += t1 - t0;
        }
        if (f % 10 == 9) r.hashes.push_back(c->stateHash64());
    }
    r.msPerFrame = total / std::max(1u, frames - 5);
    if (keep) *keep = std::move(c);
    return r;
}

} // namespace

TEST_CASE("Crowd.OrcaKernelsAndTangentPlane") {
    // Two agents head-on on a vertical wall (normal +Y): avoidance happens in the wall plane.
    CrowdConfig cfg;
    cfg.capacity = 2;
    cfg.lod.updatePeriod = 0;
    CrowdSimulator c(cfg);
    CrowdAgentDesc a;
    a.domain = LocomotionDomain::Surface;
    a.up = {0, 1, 0};
    a.position = {0, 0, 500};
    a.target = {1000, 0, 500};
    a.maxSpeed = 150.0f;
    a.radius = 30.0f;
    CrowdAgentDesc b = a;
    b.position = {1000, 0, 505};
    b.target = {0, 0, 500};
    const AgentId ia = c.addAgent(a), ib = c.addAgent(b);
    double minDist = 1e9;
    for (int f = 0; f < 300; ++f) {
        c.updateCrowd(1.0f / 30.0f);
        minDist = std::min(minDist, distance(c.agentPosition(ia), c.agentPosition(ib)));
        CHECK(cyskalyr::abs(c.agentPosition(ia).y) < 1e-4 && cyskalyr::abs(c.agentPosition(ib).y) < 1e-4);
    }
    CHECK_MSG(minDist > 55.0, "min distance %.1f cm", minDist);
    CHECK(distance(c.agentPosition(ia), DVec3{1000, 0, 500}) < 120.0);
    CHECK(distance(c.agentPosition(ib), DVec3{0, 0, 500}) < 120.0);
    // 3D: solver keeps the velocity inside the speed sphere and outside the cone.
    OrcaPlane pl{{50.0f, 0, 0}, {1, 0, 0}};
    OrcaPlane scratch[4];
    const Vec3 v = solveOrca3D(&pl, 1, 200.0f, {-200.0f, 0, 0}, scratch);
    CHECK(v.x >= 50.0f - 1e-2f && length(v) <= 200.0f + 1e-2f);
}

// B20: nothing said which way two agents on the same point should leave each other: they never did.
TEST_CASE("Crowd.AgentsOnTheSamePointSeparate") {
    for (const LocomotionDomain kind : {LocomotionDomain::Ground, LocomotionDomain::Surface, LocomotionDomain::Volumetric3D}) {
        for (const AgentLodLevel lod : {AgentLodLevel::Lod0_Near, AgentLodLevel::Lod1_Mid, AgentLodLevel::Lod2_Far}) {
            for (const u32 count : {2u, 12u}) {
                u64 hash = 0;
                for (const SimdLevel level : {SimdLevel::Scalar, resolveSimdLevel(SimdLevel::Automatic)}) {
                    CrowdConfig cfg;
                    cfg.capacity = count;
                    CrowdSimulator c(cfg);
                    c.setSimdLevel(level);
                    const DVec3 viewer{lod == AgentLodLevel::Lod0_Near ? 1000.0 : lod == AgentLodLevel::Lod1_Mid ? 9000.0 : 20000.0, 0, 0};
                    c.setViewers(&viewer, 1);
                    CrowdAgentDesc d;
                    d.domain = kind;
                    if (kind == LocomotionDomain::Surface) d.up = {0, 1, 0}; // on a wall
                    d.position = {1000, 1000, 1000};
                    d.target = {1000, 1000, 9000};
                    if (kind == LocomotionDomain::Ground) d.target = {1000, 9000, 1000};
                    std::vector<AgentId> ids;
                    for (u32 i = 0; i < count; ++i) ids.push_back(c.addAgent(d));
                    for (int f = 0; f < 60 * 10; ++f) c.updateCrowd(1.0f / 60.0f);
                    CHECK(c.agentLod(ids[0]) == lod);
                    double least = 1e300;
                    for (u32 i = 0; i < count; ++i) {
                        for (u32 j = 0; j < i; ++j) least = std::min(least, distance(c.agentPosition(ids[i]), c.agentPosition(ids[j])));
                        const DVec3 p = c.agentPosition(ids[i]);
                        CHECK(distance(p, d.target) < 7500.0); // and they go on
                        if (kind == LocomotionDomain::Ground) CHECK(cyskalyr::abs(p.z - 1000) < 0.01);
                        if (kind == LocomotionDomain::Surface) CHECK(cyskalyr::abs(p.y - 1000) < 0.01);
                    }
                    CHECK_MSG(least > 60.0, "%s, LOD %d, %u agents: %.1f cm apart after 10 s", toString(kind), static_cast<int>(lod), count, least);
                    if (level == SimdLevel::Scalar) hash = c.stateHash64();
                    CHECK(c.stateHash64() == hash);
                }
            }
        }
    }
}

// B19: whoever kept the number of an agent that is gone drove the next one to be created.
TEST_CASE("Crowd.OldAgentNumbersReachNobody") {
    CrowdConfig cfg;
    cfg.capacity = 4;
    CrowdSimulator c(cfg);
    CrowdAgentDesc d;
    d.position = {100, 200, 0};
    d.target = d.position;
    const AgentId first = c.addAgent(d);
    CHECK(first.valid() && first.value == 0 && c.exists(first));
    CHECK(c.removeAgent(first));
    CHECK(!c.exists(first) && !c.removeAgent(first));
    d.position = d.target = {5000, 6000, 0};
    const AgentId second = c.addAgent(d);
    CHECK(second.value == first.value); // still an index in the storage
    CHECK(!(second == first) && c.exists(second) && !c.exists(first));
    c.setAgentTarget(first, {9000, 9000, 0});
    c.setAgentFlowField(first, 7);
    CHECK(c.agents().tx[second.value] == 5000.0f && c.agents().flowField[second.value] == kNoFlowField);
    CHECK(distance(c.agentPosition(second), d.position) < 1.0);
    CHECK(length(c.agentPosition(first)) == 0.0 && length(c.agentVelocity(first)) == 0.0);
    CHECK(!c.removeAgent(first) && c.exists(second));
    // By index: whoever is there.
    CHECK(c.agentAt(0) == second && !c.agentAt(1).valid() && !c.agentAt(99).valid());
    CHECK(distance(c.agentPosition(AgentId{0}), d.position) < 1.0);
    CHECK(length(c.agentPosition(AgentId{})) == 0.0);
    CHECK(c.removeAgent(AgentId{0}) && !c.agentAt(0).valid());
}

TEST_CASE("Crowd.FlowFieldReachesGoalAroundObstacles") {
    TriangleMeshProvider geo;
    geo.addQuad({0, 0, 0}, {9600, 0, 0}, {9600, 9600, 0}, {0, 9600, 0}, 4, 4);
    geo.addBox({4000, 4800, 150}, {4000, 100, 150}); // wall with a gap at x > 8000
    geo.build();
    UniformGravity g;
    GroundNavMesh nav(geo, g);
    nav.buildTilesInRegion(DAabb({0, 0, -100}, {9590, 9590, 300}));
    FlowFieldManager flows;
    const FlowFieldId id = flows.create(nav, {2000, 8500, 0});
    CrowdConfig cfg;
    cfg.capacity = 200;
    CrowdSimulator c(cfg);
    c.setGround(&nav);
    c.setFlowFields(&flows);
    for (u32 k = 0; k < 200; ++k) {
        CrowdAgentDesc d;
        d.position = {600.0 + (k / 10) * 160.0, 600.0 + (k % 10) * 160.0, 0};
        d.flowField = id;
        d.maxSpeed = 200.0f;
        c.addAgent(d);
    }
    // 200 agents cannot all stand within the 100 cm arrive radius: count those that went around the
    // wall and gathered in the goal area.
    auto arrived = [&] {
        u32 n = 0;
        for (u32 k = 0; k < 200; ++k) {
            n += distance(c.agentPosition(AgentId{k}), DVec3{2000, 8500, 0}) < 1200.0 ? 1u : 0u;
        }
        return n;
    };
    for (int f = 0; f < 3000; ++f) {
        c.prepare(); // computes the fine tiles requested by agents (lazy)
        c.updateCrowd(1.0f / 20.0f);
        if (f % 50 == 0 && arrived() >= 195) break;
    }
    CHECK_MSG(arrived() >= 190, "arrived %u / 200", arrived());
    CHECK(flows.get(id)->tileCount() > 0);
    std::printf("  flow field: %u/200 agents in the goal area around the wall, %zu fine tiles computed lazily\n", arrived(),
                flows.get(id)->tileCount());
}

TEST_CASE("Crowd.Determinism20kThreadsSimdZeroAlloc") {
    const u32 groundAgents = 20000, drones = 2000, frames = 90;
    (void)scene();
    SerialJobSystem serial;
    const u32 hw = std::max(2u, std::thread::hardware_concurrency());
    WorkStealingJobSystem pool(std::min(hw, 16u));
    const RunResult ref = run(&serial, SimdLevel::Scalar, frames, groundAgents, drones);
    const RunResult threaded = run(&pool, SimdLevel::Scalar, frames, groundAgents, drones);
    CHECK_MSG(ref.hashes == threaded.hashes, "1 thread != %u threads", pool.workerCount());
    std::unique_ptr<CrowdSimulator> kept;
    const SimdLevel best = resolveSimdLevel(SimdLevel::Automatic);
    const RunResult simd = run(&pool, best, frames, groundAgents, drones, &kept);
    CHECK_MSG(ref.hashes == simd.hashes, "Scalar != %s", toString(best));
    for (SimdLevel l : {SimdLevel::Sse2, SimdLevel::Avx2}) {
        if (!isSimdLevelSupported(l) || l == best) continue;
        const RunResult other = run(&pool, l, frames, groundAgents, drones);
        CHECK_MSG(ref.hashes == other.hashes, "Scalar != %s", toString(l));
    }
    CHECK_MSG(simd.allocs == 0, "%llu allocations inside updateCrowd()", simd.allocs);
    CHECK_MSG(threaded.allocs == 0 && ref.allocs == 0, "allocations: serial %llu threaded %llu", ref.allocs, threaded.allocs);

    // Inter-penetration among ground agents simulated with avoidance (Near / Mid LODs). Hash cells: 100 cm in the
    // horizontal plane (px forward, py right), 200 cm along the vertical (pz).
    const CrowdSimulator& c = *kept;
    const AgentStorage& a = c.agents();
    std::unordered_map<long long, std::vector<u32>> cells;
    for (u32 i = 0; i < a.count; ++i) {
        if (!a.active(i)) continue;
        const long long key = (static_cast<long long>(cyskalyr::floor(a.px[i] / 100.0f)) << 32) ^
                              static_cast<long long>(cyskalyr::floor(a.py[i] / 100.0f)) ^
                              (static_cast<long long>(a.domain[i]) << 60) ^
                              (static_cast<long long>(cyskalyr::floor(a.pz[i] / 200.0f)) << 48);
        cells[key].push_back(i);
    }
    u32 checked = 0, deep = 0;
    double sumPen = 0.0;
    for (u32 i = 0; i < a.count; ++i) {
        if (!a.active(i) || a.lod[i] > static_cast<u8>(AgentLodLevel::Lod1_Mid)) continue;
        ++checked;
        bool hit = false;
        for (int dx = -1; dx <= 1; ++dx) {
            for (int dy = -1; dy <= 1; ++dy) {
                const long long key = (static_cast<long long>(cyskalyr::floor(a.px[i] / 100.0f) + dx) << 32) ^
                                      static_cast<long long>(cyskalyr::floor(a.py[i] / 100.0f) + dy) ^
                                      (static_cast<long long>(a.domain[i]) << 60) ^
                                      (static_cast<long long>(cyskalyr::floor(a.pz[i] / 200.0f)) << 48);
                auto it = cells.find(key);
                if (it == cells.end()) continue;
                for (u32 j : it->second) {
                    if (j == i) continue;
                    const double d = cyskalyr::sqrt(((a.px[i] - a.px[j]) * (a.px[i] - a.px[j])) + ((a.py[i] - a.py[j]) * (a.py[i] - a.py[j])) + ((a.pz[i] - a.pz[j]) * (a.pz[i] - a.pz[j])));
                    const double pen = (a.radius[i] + a.radius[j]) - d;
                    if (pen > 0.0) sumPen += pen;
                    if (pen > 0.2 * (a.radius[i] + a.radius[j])) hit = true;
                }
            }
        }
        deep += hit ? 1u : 0u;
    }
    const double frac = checked ? static_cast<double>(deep) / checked : 0.0;
    CHECK_MSG(frac < 0.02, "%.2f%% of near/mid agents deeply overlapping", frac * 100.0);
    CHECK(checked > 1000);
    const CrowdStats& st = c.stats();
    CHECK(st.lodCount[0] > 0 && st.lodCount[1] > 0 && st.lodCount[2] > 0 && st.lodCount[3] > 0);
    std::printf("  %u agents (%u ground + %u drones), LOD near/mid/far/analytical = %u/%u/%u/%u\n", st.active, groundAgents, drones,
                st.lodCount[0], st.lodCount[1], st.lodCount[2], st.lodCount[3]);
    std::printf("  ms/frame: serial-scalar %.2f, %u threads scalar %.2f, %u threads %s %.2f; allocations in updateCrowd: %llu\n",
                ref.msPerFrame, pool.workerCount(), threaded.msPerFrame, pool.workerCount(), toString(best), simd.msPerFrame, simd.allocs);
    std::printf("  hashes equal across threads & SIMD: %s; deep overlaps %u/%u (%.3f%%), mean penetration %.2f cm\n",
                (ref.hashes == threaded.hashes && ref.hashes == simd.hashes) ? "yes" : "NO", deep, checked, frac * 100.0,
                checked ? sumPen / checked : 0.0);
}

TEST_CASE("Crowd.NavWorldFacade") {
    TriangleMeshProvider geo;
    geo.addQuad({0, 0, 0}, {12800, 0, 0}, {12800, 12800, 0}, {0, 12800, 0}, 4, 4);
    geo.build();
    WorkStealingJobSystem jobs(4);
    NavWorldDesc d;
    d.geometry = &geo;
    d.enableCrowd = true;
    d.crowd.capacity = 500;
    d.jobs = &jobs;
    d.streaming.deterministic = true;
    d.streaming.maxBuildsPerUpdate = 32;
    NavWorld world(d);
    NavInvokerDesc inv;
    inv.position = {6400, 6400, 0};
    inv.radius = 8000;
    world.streamer().addInvoker(inv);
    for (int i = 0; i < 4; ++i) world.update(1.0 / 30.0);
    CHECK(world.ground()->builtTileCount() > 0);
    const FlowFieldId ff = world.createFlowField(LocomotionDomain::Ground, {6400, 12000, 0});
    for (u32 k = 0; k < 400; ++k) {
        CrowdAgentDesc a;
        a.position = {4000.0 + (k / 20) * 150.0, 1000.0 + (k % 20) * 150.0, 0};
        a.flowField = ff;
        world.crowd()->addAgent(a);
    }
    PathRequestDesc rq;
    rq.start = {500, 500, 0};
    rq.goal = {12000, 12000, 0};
    rq.profile.refineWindowTiles = 8; // the agent does not move: the window must reach the goal
    const PathRequestId id = world.requestPath(rq);
    for (int i = 0; i < 120; ++i) world.update(1.0 / 30.0);
    const PathState* ps = world.pathfinder().get(id);
    CHECK_MSG(ps->stage == PathStage::Complete, "stage %d feas %s flags %u est %s reason %d", static_cast<int>(ps->stage),
              toString(ps->feasibility), ps->flags, toString(ps->estimate.state), static_cast<int>(ps->estimate.reason));
    CHECK(world.quickProbe({500, 500, 0}, {2000, 2000, 0}, AgentProfile{}).state == FeasibilityState::LikelyPassable);
    CHECK(world.crowd()->stats().active == 400);
    CountingDebugDraw dd;
    world.debugDraw(dd, DebugDraw_All);
    CHECK(dd.lines > 0 && dd.points == 400);
    std::printf("  NavWorld frame: streaming %.3f ms, obstacles %.3f ms, paths %.3f ms, crowd %.3f ms\n", world.frameStats().streamingMs,
                world.frameStats().obstacleMs, world.frameStats().pathMs, world.frameStats().crowdMs);
}

CYV_TEST_MAIN()
