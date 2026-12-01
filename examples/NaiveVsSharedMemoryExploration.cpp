// Example: a newcomer (NaiveExplorer) plans through a corridor it believes free, discovers the
// hidden barricade (PathInvalidatedByDiscovery) and replans; its report is merged into the
// squad memory so that a squad mate avoids the corridor immediately.
// Cyngine frame: +X forward, +Y right, +Z up, 1 unit = 1 cm.

#include "cyvekyr/CyVekyr.h"

#include <algorithm>
#include <cstdlib>
#include <cstdio>

using cysokl::u32;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

using namespace cyvekyr;

int main(int argc, char** argv) {
    TriangleMeshProvider geo;
    geo.addQuad({0, 0, 0}, {6400, 0, 0}, {6400, 9600, 0}, {0, 9600, 0}, 8, 8);
    geo.addBox({2800, 4800, 150}, {1600, 1600, 150});
    geo.addBox({5700, 4800, 150}, {700, 1600, 150});
    geo.addBox({300, 4800, 150}, {300, 1600, 150});
    geo.build();
    UniformGravity gravity;
    DynamicObstacleSet truth;
    GroundNavMesh nav(geo, gravity, {}, &truth);
    nav.buildTilesInRegion(DAabb({-400, -400, -100}, {6800, 10000, 300}));
    ObstacleDesc barricade;
    barricade.center = {4700, 4800, 100};
    barricade.halfExtents = {400, 50, 100};
    truth.add(barricade);
    nav.syncObstacles();

    NavMemoryLayer scoutMem("scout"), squad("squad"), mateMem("mate");
    LayeredKnowledgeView scout(KnowledgeMode::NaiveExplorer, &truth);
    scout.pushLayer(&scoutMem);
    AnytimePathfinder pf;
    pf.setDomain(&nav);
    PathRequestDesc rq;
    rq.start = {4700, 800, 0};
    rq.goal = {4700, 8800, 0};
    rq.view = &scout;
    rq.profile.refineWindowTiles = static_cast<u32>(argc > 1 ? std::atoi(argv[1]) : 3);
    const PathRequestId id = pf.request(rq);
    DVec3 pos = rq.start;
    FineNodeRef node;
    for (int tick = 0; tick < 4000; ++tick) {
        observeArea(scoutMem, nav, pos, 1200.0, tick * 0.1, &truth);
        pf.updateAgentPosition(id, pos);
        pf.step(2.0);
        const PathState* s = pf.get(id);
        const auto& path = s->refined;
        if (path.size() >= 2) {
            // Steer to the end of the path segment closest to the agent.
            std::size_t seg = 0;
            double best = 1e300;
            for (std::size_t i = 0; i + 1 < path.size(); ++i) {
                const DVec3 ab = path[i + 1].position - path[i].position;
                const double t =
                    std::clamp(dot(pos - path[i].position, ab) / std::max(1e-8, lengthSquared(ab)), 0.0, 1.0);
                const double d = distance(pos, path[i].position + ab * t);
                if (d < best) {
                    best = d;
                    seg = i;
                }
            }
            DVec3 target = path[seg + 1].position;
            if (distance(pos, target) < 30.0 && seg + 2 < path.size()) target = path[seg + 2].position;
            const double d = distance(pos, target);
            DVec3 next = pos;
            if (d > 1e-7) nav.moveAlongSurface(pos, lerp(pos, target, std::min(1.0, 40.0 / d)), node, next);
            pos = next;
        }
        if (tick % 50 == 0) {
            std::printf("t=%5.1f pos (%7.1f %7.1f) cm invalidated=%d replans=%u\n", tick * 0.1, pos.x, pos.y,
                        (s->flags & PathFlag_PathInvalidatedByDiscovery) != 0, s->replans);
        }
        if (distance(pos, rq.goal) < 100.0) break;
    }
    std::printf("scout arrived at (%.1f %.1f) cm\n", pos.x, pos.y);

    mergeMemories(squad, scoutMem);
    LayeredKnowledgeView mate(KnowledgeMode::KnownMap_DynamicFog, &truth);
    mate.pushLayer(&mateMem);
    mate.pushLayer(&squad);
    const FinePathResult r = findFinePath(nav, rq.start, rq.goal, &mate);
    std::printf("squad mate plans %.1f cm directly through the south corridor (believes barricade: %s)\n", r.length,
                mate.obstacleBlocks(1) ? "blocked" : "open");
    return 0;
}
