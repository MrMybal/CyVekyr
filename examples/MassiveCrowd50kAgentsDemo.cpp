// Example: 50 000 agents in two crossing streams on shared flow fields, ORCA SIMD, 4 LODs,
// deterministic multi-threaded update (prints the state hash: identical for any thread count).

#include "cyvekyr/CyVekyr.h"

#include <algorithm>
#include <cstdio>
#include <thread>

using cysokl::u32;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

using namespace cyvekyr;

int main(int argc, char** argv) {
    const u32 count = argc > 1 ? static_cast<u32>(std::atoi(argv[1])) : 50000u;
    TriangleMeshProvider geo;
    geo.addQuad({0, 0, 0}, {0, 0, 640}, {640, 0, 640}, {640, 0, 0}, 16, 16);
    for (int i = 0; i < 20; ++i) geo.addBox({300.0 + (i % 5) * 10.0, 1.5, 250.0 + (i / 5) * 40.0}, {2, 1.5, 2});
    geo.build();
    UniformGravity gravity;
    GroundNavMesh nav(geo, gravity);
    nav.buildTilesInRegion(DAabb({0, -1, 0}, {639.9, 3, 639.9}));
    FlowFieldManager flows;
    flows.reserveRequests(count);
    const FlowFieldId east = flows.create(nav, {620, 0, 320}), west = flows.create(nav, {20, 0, 320});
    flows.get(east)->computeAllBuiltTiles();
    flows.get(west)->computeAllBuiltTiles();

    WorkStealingJobSystem jobs(std::max(1u, std::thread::hardware_concurrency()));
    CrowdConfig cfg;
    cfg.capacity = count;
    CrowdSimulator crowd(cfg, &jobs);
    crowd.setGround(&nav);
    crowd.setFlowFields(&flows);
    const u32 cols = 250, rows = count / 2 / cols + 1;
    for (u32 k = 0; k < count; ++k) {
        const u32 grp = k & 1u, idx = k >> 1;
        CrowdAgentDesc d;
        d.position = {grp ? 330.0 + (idx % cols) * 1.2 : 310.0 - (idx % cols) * 1.2, 0,
                      320.0 + (static_cast<double>(idx / cols) - rows * 0.5) * 1.5};
        d.flowField = grp ? west : east;
        crowd.addAgent(d);
    }
    const DVec3 camera{320, 0, 320};
    crowd.setViewers(&camera, 1);
    std::printf("%u agents, %u threads, SIMD %s\n", count, jobs.workerCount(), toString(crowd.simdLevel()));
    for (int f = 0; f < 300; ++f) {
        crowd.prepare();
        crowd.updateCrowd(1.0f / 30.0f);
        if (f % 30 == 0) {
            const CrowdStats& s = crowd.stats();
            std::printf("frame %3d  %.2f ms  LOD %u/%u/%u/%u  reached %u  hash %016llx\n", f, s.lastUpdateMs, s.lodCount[0],
                        s.lodCount[1], s.lodCount[2], s.lodCount[3], s.reached,
                        static_cast<unsigned long long>(crowd.stateHash64()));
        }
    }
    return 0;
}
