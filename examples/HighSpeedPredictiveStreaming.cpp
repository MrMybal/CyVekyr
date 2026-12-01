// Example: a vehicle driving at 200 m/s over a 20 km strip. The predictive invoker streams a
// forward cone at an elevated resolution level, the AnytimePathfinder answers immediately
// (LOD 0), finds the macro route (LOD 1) and refines the next tiles only (LOD 2) under a 1 ms
// per-frame budget. Cyngine frame: +X forward, +Y right, +Z up, 1 unit = 1 cm; the strip runs along +Y.

#include "cyvekyr/CyVekyr.h"

#include <cstdio>

using cysokl::u32;
using cyskalyr::DVec3;

using namespace cyvekyr;

int main() {
    TriangleMeshProvider geo;
    geo.addQuad({0, 0, 0}, {12800, 0, 0}, {12800, 2000000, 0}, {0, 2000000, 0}, 400, 2);
    geo.build();
    NavWorldDesc desc;
    desc.geometry = &geo;
    desc.streaming.workerThreads = 2;
    desc.pathBudgetMs = 1.0;
    NavWorld world(desc);

    NavInvokerDesc inv;
    inv.position = {6400, 10000, 0};
    inv.velocity = {0, 20000, 0};
    const u32 invoker = world.streamer().addInvoker(inv);
    const NavInvoker* ni = world.streamer().invoker(invoker);
    std::printf("look-ahead %.0f cm, resolution level %u\n", ni->lookAheadDistance(),
                ni->resolutionLevel(world.ground()->maxLevel()));

    PathRequestDesc rq;
    rq.start = inv.position;
    rq.goal = {6400, 1990000, 0};
    const PathRequestId id = world.requestPath(rq);
    const PathState* s = world.pathfinder().get(id);
    std::printf("LOD0: %s confidence %.2f direction (%.2f %.2f %.2f) unknown=%d\n", toString(s->estimate.state),
                s->estimate.confidence, s->estimate.initialDirection.x, s->estimate.initialDirection.y,
                s->estimate.initialDirection.z, s->estimate.usesUnknownTerritory);

    DVec3 car = inv.position;
    const double dt = 1.0 / 60.0;
    for (int frame = 0; frame < 6000 && s->stage != PathStage::Complete; ++frame) {
        car.y = std::min(car.y + 20000.0 * dt, rq.goal.y);
        world.streamer().updateInvoker(invoker, car, {0, 20000, 0});
        world.pathfinder().updateAgentPosition(id, car);
        world.update(dt);
        if (frame % 600 == 0) {
            std::printf("t=%5.1fs y=%9.0f cm stage=%d refinements=%u tiles=%zu path step %.3f ms\n", frame * dt, car.y,
                        static_cast<int>(s->stage), s->refinements, world.ground()->builtTileCount(), world.frameStats().pathMs);
        }
    }
    std::printf("final stage %d (%s), max path step %.3f ms\n", static_cast<int>(s->stage), toString(s->feasibility),
                world.pathfinder().queue().stats().maxStepMs);
    return 0;
}
