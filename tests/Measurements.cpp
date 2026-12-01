// Jalon 5 measurements (CYVEKYR_BUILD_MEASUREMENTS=ON). Prints a table and, with an argument,
// writes the same numbers as JSON. Numbers depend on the host; they are not pass/fail gates
// except for sanity (finite, non-zero work).

#if defined(_MSC_VER)
#define _CRT_SECURE_NO_WARNINGS
#endif
#include "TestHarness.h"

#include "cyvekyr/core/Cpu.h"
#include "cyvekyr/core/JobSystem.h"
#include "cyvekyr/crowd/CrowdSimulator.h"
#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/VolumetricSvo.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/pathfinding/FastEstimate.h"
#include "cyvekyr/pathfinding/FlowField.h"
#include "cyvekyr/pathfinding/HpaGraph.h"

#include <cyskalyr/core/Math.h>
#include <algorithm>
#include <cstdio>
#include <cysokl/types/Random.h>
#include <cyskalyr/random/Distributions.h>
#include <string>
#include <thread>
#include <vector>

using cysokl::u32;
using cysokl::i32;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

using namespace cyvekyr;

namespace {

struct Entry {
    std::string name;
    double value;
    std::string unit;
};
std::vector<Entry>& results() {
    static std::vector<Entry> r;
    return r;
}
void report(const std::string& n, double v, const std::string& u) {
    results().push_back({n, v, u});
    std::printf("  %-58s %12.3f %s\n", n.c_str(), v, u.c_str());
}

double median(std::vector<double> v) {
    std::sort(v.begin(), v.end());
    return v.empty() ? 0.0 : v[v.size() / 2];
}

} // namespace

TEST_CASE("Measure.TileBuildAndObstacleCut") {
    TriangleMeshProvider geo;
    geo.addQuad({0, 0, 0}, {0, 0, 256}, {256, 0, 256}, {256, 0, 0}, 16, 16);
    for (int i = 0; i < 40; ++i) geo.addBox({10.0 + (i % 8) * 30.0, 1.5, 15.0 + (i / 8) * 45.0}, {2.0, 1.5, 4.0});
    geo.build();
    UniformGravity g;
    DynamicObstacleSet obs;
    GroundNavMesh nav(geo, g, {}, &obs);
    std::vector<double> ms;
    for (i32 z = 0; z < 8; ++z) {
        for (i32 x = 0; x < 8; ++x) {
            TileKey k;
            k.x = x;
            k.z = z;
            auto d = nav.buildTile(k);
            ms.push_back(d->buildMs);
            nav.commitTile(std::move(d));
        }
    }
    report("Ground tile build (32 m, 0.5 m cells) median", median(ms), "ms");
    std::vector<double> cut;
    ObstacleDesc b;
    b.halfExtents = {0.6, 1.0, 2.0};
    for (int i = 0; i < 50; ++i) {
        b.center = {40.0 + (i % 10) * 18.0, 1.0, 50.0 + (i / 10) * 30.0};
        const ObstacleId id = obs.add(b);
        nav.syncObstacles();
        cut.push_back(nav.lastCutMs());
        obs.remove(id);
        nav.syncObstacles();
    }
    report("Obstacle cutting (add, 1-2 tiles) median", median(cut), "ms");
    TriangleMeshProvider air;
    cysokl::Pcg32 rng(1);
    const auto U = [](cysokl::Pcg32& g) { return cyskalyr::uniform(g, 8.0, 56.0); };
    for (int i = 0; i < 3; ++i) air.addIcosphere({U(rng), U(rng), U(rng)}, 6.0, 3);
    air.setWorldBounds(DAabb({0, 0, 0}, {64, 64, 64}));
    air.build();
    VolumetricSvo svo(air);
    auto t = svo.buildTile(TileKey{});
    report("SVO macro-tile build (64 m, 1 m leaves, 3 rocks)", t->buildMs, "ms");
    CHECK(!ms.empty());
}

TEST_CASE("Measure.QuickProbeThroughputAndHpa20km") {
    TriangleMeshProvider geo;
    geo.addQuad({0, 0, 0}, {0, 0, 512}, {512, 0, 512}, {512, 0, 0}, 16, 16);
    for (int i = 0; i < 60; ++i) geo.addBox({20.0 + (i % 10) * 48.0, 1.5, 20.0 + (i / 10) * 80.0}, {3.0, 1.5, 3.0});
    geo.build();
    UniformGravity g;
    GroundNavMesh nav(geo, g);
    nav.buildTilesInRegion(DAabb({0, -1, 0}, {511.9, 3, 511.9}));
    HpaGraph hpa(nav);
    hpa.updateComponents();
    cysokl::Pcg32 rng(9);
    const auto U = [](cysokl::Pcg32& g) { return cyskalyr::uniform(g, 2.0, 510.0); };
    const u32 N = 20000;
    std::vector<DVec3> a(N), b(N);
    for (u32 i = 0; i < N; ++i) {
        a[i] = {U(rng), 0, U(rng)};
        b[i] = {U(rng), 0, U(rng)};
    }
    const double t0 = cyvtest::nowMs();
    u32 states[4] = {0, 0, 0, 0};
    for (u32 i = 0; i < N; ++i) ++states[static_cast<u32>(quickPassabilityProbe(nav, &hpa, a[i], b[i], AgentProfile{}).state)];
    const double ms = cyvtest::nowMs() - t0;
    report("quickPassabilityProbe mean latency (resident 512 m map)", ms * 1000.0 / N, "us");
    report("quickPassabilityProbe throughput (1 thread)", N / (ms / 1000.0), "probes/s");
    TriangleMeshProvider strip;
    strip.addQuad({0, 0, 0}, {0, 0, 64}, {20000, 0, 64}, {20000, 0, 0}, 400, 2);
    strip.build();
    GroundNavMesh far(strip, g);
    HpaGraph h2(far);
    MacroSearchParams p;
    p.start = {10, 0, 20};
    p.goal = {19990, 0, 20};
    std::vector<double> mt;
    for (int i = 0; i < 50; ++i) {
        const double s = cyvtest::nowMs();
        const MacroPath m = h2.findPath(p);
        mt.push_back(cyvtest::nowMs() - s);
        CHECK(m.found);
    }
    report("HPA* LOD-1 macro route 20 km (unstreamed, freespace jump)", median(mt), "ms");
    // 20 km macro route over a fully built coarse level-3 corridor.
    far.buildTilesInRegion(DAabb({0, -1, 0}, {19999, 3, 63.9}), 3);
    h2.updateComponents();
    mt.clear();
    for (int i = 0; i < 5; ++i) {
        const double s = cyvtest::nowMs();
        const MacroPath m = h2.findPath(p);
        mt.push_back(cyvtest::nowMs() - s);
        CHECK(m.found);
    }
    report("HPA* macro route 20 km over 1250 built coarse tiles", median(mt), "ms");
    std::printf("  probe states: blocked %u, likely %u, uncertain %u, exact %u\n", states[0], states[1], states[2], states[3]);
}

TEST_CASE("Measure.Crowd50kAnd100k") {
    TriangleMeshProvider geo;
    geo.addQuad({0, 0, 0}, {0, 0, 640}, {640, 0, 640}, {640, 0, 0}, 16, 16);
    geo.build();
    UniformGravity g;
    GroundNavMesh nav(geo, g);
    nav.buildTilesInRegion(DAabb({0, -1, 0}, {639.9, 3, 639.9}));
    FlowFieldManager flows;
    flows.reserveRequests(200000);
    const FlowFieldId fa = flows.create(nav, {620, 0, 320}), fb = flows.create(nav, {20, 0, 320});
    flows.get(fa)->computeAllBuiltTiles();
    flows.get(fb)->computeAllBuiltTiles();
    const u32 hw = std::max(1u, std::thread::hardware_concurrency());
    WorkStealingJobSystem pool(hw);
    for (u32 count : {50000u, 100000u}) {
        for (SimdLevel lvl : {SimdLevel::Scalar, resolveSimdLevel(SimdLevel::Automatic)}) {
            CrowdConfig cfg;
            cfg.capacity = count;
            cfg.simd = lvl;
            cfg.lod.nearDistance = 40.0f;
            cfg.lod.midDistance = 100.0f;
            cfg.lod.farDistance = 200.0f;
            CrowdSimulator c(cfg, &pool);
            c.setGround(&nav);
            c.setFlowFields(&flows);
            const u32 cols = 250;
            for (u32 k = 0; k < count; ++k) {
                CrowdAgentDesc d;
                const u32 grp = k & 1u, idx = k >> 1;
                const double rows = static_cast<double>(count / 2 / cols);
                d.position = {grp ? 324.0 + (idx % cols) * 1.2 : 316.0 - (idx % cols) * 1.2, 0,
                              320.0 + (static_cast<double>(idx / cols) - rows * 0.5) * 1.5};
                if (d.position.x < 1.0 || d.position.x > 639.0 || d.position.z > 639.0) d.position = {320.0 + (k % 7), 0, 320.0};
                d.flowField = grp ? fb : fa;
                c.addAgent(d);
            }
            const DVec3 viewer{320, 0, 320};
            c.setViewers(&viewer, 1);
            std::vector<double> fm;
            for (int f = 0; f < 40; ++f) {
                c.prepare();
                c.updateCrowd(1.0f / 30.0f);
                if (f >= 5) fm.push_back(c.stats().lastUpdateMs);
            }
            const CrowdStats& st = c.stats();
            char name[160];
            std::snprintf(name, sizeof(name), "updateCrowd %u agents, %u threads, %s (near/mid/far/anal %u/%u/%u/%u)", count,
                          pool.workerCount(), toString(lvl), st.lodCount[0], st.lodCount[1], st.lodCount[2], st.lodCount[3]);
            report(name, median(fm), "ms/frame");
        }
    }
    // Pure analytical LOD cost per agent.
    CrowdConfig cfg;
    cfg.capacity = 100000;
    cfg.lod.nearDistance = 0.0f;
    cfg.lod.midDistance = 0.0f;
    cfg.lod.farDistance = 0.0f;
    SerialJobSystem serial;
    CrowdSimulator c(cfg, &serial);
    c.setGround(&nav);
    c.setFlowFields(&flows);
    for (u32 k = 0; k < 100000; ++k) {
        CrowdAgentDesc d;
        d.position = {5.0 + (k % 600), 0, 5.0 + (k / 600) * 3.0};
        d.flowField = fa;
        c.addAgent(d);
    }
    const DVec3 viewer{-10000, 0, -10000};
    c.setViewers(&viewer, 1);
    std::vector<double> fm;
    for (int f = 0; f < 30; ++f) {
        c.updateCrowd(1.0f / 30.0f);
        if (f >= 5) fm.push_back(c.stats().lastUpdateMs);
    }
    report("Analytical LOD: 100000 agents, 1 thread", median(fm), "ms/frame");
    report("Analytical LOD cost per agent (1 thread, incl. bookkeeping)", median(fm) * 1e6 / 100000.0, "ns");
}

int main(int argc, char** argv) {
    const CpuFeatures& f = cpuFeatures();
    std::printf("CyVekyr measurements — %u logical cores, best SIMD %s\n", f.logicalCores, toString(resolveSimdLevel(SimdLevel::Automatic)));
    const int rc = cyvtest::runAll(1, argv);
    if (argc > 1) {
        if (FILE* out = std::fopen(argv[1], "w")) {
            std::fprintf(out, "{\n  \"cores\": %u,\n  \"simd\": \"%s\",\n  \"results\": [\n", f.logicalCores,
                         toString(resolveSimdLevel(SimdLevel::Automatic)));
            for (std::size_t i = 0; i < results().size(); ++i) {
                std::fprintf(out, "    {\"name\": \"%s\", \"value\": %.6f, \"unit\": \"%s\"}%s\n", results()[i].name.c_str(),
                             results()[i].value, results()[i].unit.c_str(), i + 1 < results().size() ? "," : "");
            }
            std::fprintf(out, "  ]\n}\n");
            std::fclose(out);
        }
    }
    return rc;
}
