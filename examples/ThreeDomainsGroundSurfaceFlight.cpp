// Example: the three locomotion domains on one scene.
//  - a soldier walks on the ground (Ground NavMesh),
//  - a spider climbs from the floor to the ceiling of a hangar (Surface graph),
//  - a drone flies through the hangar volume (SVO + Lazy Theta*).

#include "cyvekyr/CyVekyr.h"

#include <cstdio>

using namespace cyvekyr;

static void print(const char* who, const FinePathResult& r) {
    std::printf("%-8s found=%d length=%.1f m waypoints=%zu\n", who, r.found, r.length, r.waypoints.size());
    for (const NavWaypoint& w : r.waypoints) {
        std::printf("   (%7.2f %6.2f %7.2f)  normal (%5.2f %5.2f %5.2f)\n", w.position.x, w.position.y, w.position.z, w.normal.x,
                    w.normal.y, w.normal.z);
    }
}

int main() {
    TriangleMeshProvider geo;
    geo.addBox({0, 6, 0}, {16, 6, 16}, {}, 16, /*inward=*/true); // hangar interior: floor, walls, ceiling
    geo.addBox({0, 2, 0}, {3, 2, 3});                            // crates in the middle
    geo.build();

    UniformGravity gravity;
    GroundNavMesh ground(geo, gravity);
    ground.buildTilesInRegion(geo.worldBounds());
    print("soldier", findFinePath(ground, {-12, 0, -12}, {12, 0, 12}));

    SurfaceNavConfig sc;
    sc.chunkSize = 8.0;
    sc.agentHeight = 0.3;
    SurfaceNavGraph surface(geo, sc);
    surface.buildTilesInRegion(geo.worldBounds());
    print("spider", findFinePath(surface, {-12, 0, -12}, {10, 12, 10}, nullptr, 1.0));

    SvoConfig vc;
    vc.tileSize = 32.0;
    vc.maxDepth = 5;
    vc.agentRadius = 0.6;
    VolumetricSvo svo(geo, vc);
    svo.buildTilesInRegion(geo.worldBounds());
    print("drone", findFinePath(svo, {-12, 2, -12}, {12, 9, 12}, nullptr, 2.0));
    return 0;
}
