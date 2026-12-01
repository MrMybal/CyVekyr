// Example: the three locomotion domains on one scene.
//  - a soldier walks on the ground (Ground NavMesh),
//  - a spider climbs from the floor to the ceiling of a hangar (Surface graph),
//  - a drone flies through the hangar volume (SVO + Lazy Theta*).
// Cyngine frame: +X forward, +Y right, +Z up, 1 unit = 1 cm.

#include "cyvekyr/CyVekyr.h"

#include <cstdio>

using namespace cyvekyr;

static void print(const char* who, const FinePathResult& r) {
    std::printf("%-8s found=%d length=%.1f cm waypoints=%zu\n", who, r.found, r.length, r.waypoints.size());
    for (const NavWaypoint& w : r.waypoints) {
        std::printf("   (%8.1f %8.1f %7.1f) cm  normal (%5.2f %5.2f %5.2f)\n", w.position.x, w.position.y, w.position.z,
                    w.normal.x, w.normal.y, w.normal.z);
    }
}

int main() {
    TriangleMeshProvider geo;
    geo.addBox({0, 0, 600}, {1600, 1600, 600}, {}, 16, /*inward=*/true); // hangar interior: floor, walls, ceiling
    geo.addBox({0, 0, 200}, {300, 300, 200});                            // crates in the middle
    geo.build();

    UniformGravity gravity;
    GroundNavMesh ground(geo, gravity);
    ground.buildTilesInRegion(geo.worldBounds());
    print("soldier", findFinePath(ground, {-1200, -1200, 0}, {1200, 1200, 0}));

    SurfaceNavConfig sc;
    sc.chunkSize = 800.0;
    sc.agentHeight = 30.0;
    SurfaceNavGraph surface(geo, sc);
    surface.buildTilesInRegion(geo.worldBounds());
    print("spider", findFinePath(surface, {-1200, -1200, 0}, {1000, 1000, 1200}, nullptr, 100.0));

    SvoConfig vc;
    vc.tileSize = 3200.0;
    vc.maxDepth = 5;
    vc.agentRadius = 60.0;
    VolumetricSvo svo(geo, vc);
    svo.buildTilesInRegion(geo.worldBounds());
    print("drone", findFinePath(svo, {-1200, -1200, 200}, {1200, 1200, 900}, nullptr, 200.0));
    return 0;
}
