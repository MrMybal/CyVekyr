// Jalon 1: the three locomotion domains as first-class citizens.
//  Ground  : flat room with a door, slopes / stairs / ledges, off-mesh link, planetary radial gravity.
//  Surface : floor -> 90 deg walls -> 180 deg ceiling inside a room, ship hull, dihedral limit.
//  Volumetric3D : SVO asteroid field, Lazy Theta*, sparse empty space.
// Frame: +X forward, +Y right, +Z up (left-handed), 1 unit = 1 cm.

#include "TestHarness.h"

#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/SurfaceNavGraph.h"
#include "cyvekyr/domains/VolumetricSvo.h"
#include <cyskalyr/core/Math.h>
#include <cyskalyr/core/Angle.h>
#include <cyskalyr/geom/Ray.h>
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/geometry/NavGeometryProvider.h"
#include "cyvekyr/pathfinding/FineSearch.h"

#include <cysokl/types/Random.h>
#include <cyskalyr/random/Distributions.h>

using cysokl::u8;
using cysokl::u32;
using cysokl::i32;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

using namespace cyvekyr;

namespace {

// Horizontal floor at height z spanning [x0, x1] x [y0, y1] (cm); this corner order gives the normal +Z.
void addFloor(TriangleMeshProvider& p, double x0, double y0, double x1, double y1, double z, u32 sub = 8) {
    p.addQuad({x0, y0, z}, {x1, y0, z}, {x1, y1, z}, {x0, y1, z}, sub, sub);
}

bool anyFlag(const std::vector<NavWaypoint>& w, u32 f) {
    for (const auto& x : w) {
        if (x.flags & f) return true;
    }
    return false;
}

} // namespace

TEST_CASE("Ground.FlatRoomDoorFunnel") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 6400, 6400, 0.0);
    geo.addBox({1400, 3200, 150}, {1400, 25, 150}); // wall x in [0, 2800]
    geo.addBox({4800, 3200, 150}, {1600, 25, 150}); // wall x in [3200, 6400] -> 400 cm door at x in [2800, 3200]
    geo.build();
    UniformGravity g;
    GroundNavMesh nav(geo, g);
    const u32 built = nav.buildTilesInRegion(DAabb({0, 0, -100}, {6400, 6400, 300}));
    CHECK(built >= 4);
    const DVec3 s{1000, 1000, 0}, e{1000, 5400, 0};
    const FinePathResult r = findFinePath(nav, s, e);
    REQUIRE(r.found);
    CHECK(r.length > 4400.0 + 1000.0);
    bool throughDoor = false;
    for (std::size_t i = 1; i < r.waypoints.size(); ++i) {
        const DVec3& a = r.waypoints[i - 1].position;
        const DVec3& b = r.waypoints[i].position;
        if ((a.y - 3200) * (b.y - 3200) <= 0.0) {
            const double t = (3200 - a.y) / (b.y - a.y + 1e-10);
            const double x = a.x + (b.x - a.x) * t;
            throughDoor = x > 2800.0 && x < 3200.0;
        }
    }
    CHECK(throughDoor);
    for (const auto& w : r.waypoints) CHECK_NEAR(w.position.z, 0.0, 5.0);
    // Funnel + shortcuts keep the path tight: optimum hugs the eroded door corners.
    const DVec3 c0{2850.0, 3100.0, 0}, c1{2850.0, 3300.0, 0};
    const double ideal = distance(s, c0) + distance(c0, c1) + distance(c1, e);
    CHECK_MSG(r.length < ideal + 100.0, "len %.2f ideal %.2f", r.length, ideal);
    CHECK(r.waypoints.size() <= 6);
    // Navmesh raycasts.
    CHECK(nav.raycast(s, e, nullptr, 100000).blocked);
    CHECK(!nav.raycast(s, DVec3{4000, 2000, 0}, nullptr, 100000).blocked);
    std::printf("  door path %.2f cm, %zu waypoints, %u polys expanded\n", r.length, r.waypoints.size(), r.expanded);
}

TEST_CASE("Ground.SlopesStairsLedgesOffMesh") {
    UniformGravity g;
    // (a) 30 deg ramp is walkable, 60 deg is not.
    for (int variant = 0; variant < 2; ++variant) {
        TriangleMeshProvider geo;
        const double angle = variant == 0 ? 30.0 : 60.0;
        const double rise = 400.0, run = rise / cyskalyr::tan(cyskalyr::radians(angle));
        addFloor(geo, 0, 0, 1000, 2000, 0.0, 4);
        geo.addQuad({0, 2000, 0}, {1000, 2000, 0}, {1000, 2000 + run, rise}, {0, 2000 + run, rise}, 8, 4);
        addFloor(geo, 0, 2000 + run, 1000, 4000 + run, rise, 4);
        geo.build();
        GroundNavMesh nav(geo, g);
        nav.buildTilesInRegion(DAabb({0, 0, -100}, {1000, 4000 + run, 600}));
        const DVec3 s{500, 500, 0}, e{500, 3000 + run, rise};
        FinePathResult r = findFinePath(nav, s, e);
        if (variant == 0) {
            CHECK(r.found);
        } else {
            CHECK(!r.found);
            // Off-mesh link (jump pad / ladder) restores connectivity.
            OffMeshLinkDesc link;
            link.start = {500, 1800, 0};
            link.end = {500, 2400 + run, rise};
            nav.addOffMeshLink(link);
            r = findFinePath(nav, s, e);
            CHECK(r.found);
            CHECK(anyFlag(r.waypoints, Waypoint_OffMeshLink));
        }
    }
    // (b) Stairs (30 cm risers) connect, an 80 cm ledge does not.
    for (int variant = 0; variant < 2; ++variant) {
        TriangleMeshProvider geo;
        addFloor(geo, 0, 0, 600, 1000, 0.0, 4);
        const double riser = variant == 0 ? 30.0 : 80.0;
        double z = 0.0;
        for (int i = 0; i < 5; ++i) {
            z += riser;
            geo.addBox({300, 1050 + i * 100.0, z * 0.5}, {300, 50, z * 0.5});
        }
        addFloor(geo, 0, 1500, 600, 2500, z, 4);
        geo.build();
        GroundNavMesh nav(geo, g);
        nav.buildTilesInRegion(DAabb({0, 0, -100}, {600, 2500, 500}));
        const FinePathResult r = findFinePath(nav, {300, 300, 0}, {300, 2200, z});
        CHECK(r.found == (variant == 0));
    }
}

TEST_CASE("Ground.PlanetaryRadialGravity") {
    const DVec3 center{200000, 500000, -300000};
    const double R = 12000.0;
    TriangleMeshProvider geo;
    geo.addIcosphere(center, R, 5);
    geo.build();
    RadialGravity g(center, R);
    GroundNavConfig cfg;
    GroundNavMesh nav(geo, g, cfg);
    CHECK(nav.isPlanetary());
    // Build the +Y (0) and +X (4) cube faces.
    std::vector<TileKey> faceTiles;
    const TileKey ky = nav.tileAt(center + DVec3{0, R, 0});
    const TileKey kx = nav.tileAt(center + DVec3{R, 0, 0});
    CHECK(ky.face != kx.face);
    u32 built = 0;
    for (u8 face : {ky.face, kx.face}) {
        for (i32 z = 0; z < 16; ++z) {
            for (i32 x = 0; x < 16; ++x) {
                TileKey k;
                k.x = x;
                k.z = z;
                k.face = face;
                if (nav.tileInWorld(k) && nav.buildTileNow(k)) ++built;
            }
        }
    }
    CHECK(built >= 50);
    const DVec3 s = center + DVec3{0, R, 0}, e = center + DVec3{R, 0, 0};
    const FinePathResult r = findFinePath(nav, s, e, nullptr, 300.0);
    REQUIRE(r.found);
    const double arc = cyskalyr::Constants<double>::pi * 0.5 * R;
    CHECK_MSG(r.length > arc - 200.0 && r.length < arc * 1.08, "len %.2f arc %.2f", r.length, arc);
    for (const auto& w : r.waypoints) {
        const double alt = distance(w.position, center);
        CHECK_MSG(alt > R - 200.0 && alt < R + 50.0, "alt %.3f", alt);
        CHECK(dot(w.normal, normalize(w.position - center)) > 0.999);
        CHECK(cyskalyr::abs(dot(w.tangentForward, w.normal)) < 1e-6);
    }
    std::printf("  planet arc %.1f cm -> path %.1f cm, %zu waypoints, %u tiles\n", arc, r.length, r.waypoints.size(),
                built);
}

TEST_CASE("Surface.FloorWallCeilingAndHull") {
    TriangleMeshProvider geo;
    geo.addBox({0, 0, 500}, {600, 600, 500}, {}, 12, /*inward=*/true); // room interior
    geo.addBox({0, 10000, 0}, {500, 500, 500}, {}, 10);               // ship hull (outer)
    geo.build();
    SurfaceNavConfig cfg;
    cfg.chunkSize = 800.0;
    cfg.maxDihedralDeg = 100.0;
    cfg.agentHeight = 30.0;
    SurfaceNavGraph nav(geo, cfg);
    nav.buildTilesInRegion(DAabb({-700, -700, -100}, {700, 700, 1100}));
    nav.buildTilesInRegion(DAabb({-600, 9400, -600}, {600, 10600, 600}));
    // Floor (normal +Z) -> wall -> ceiling (normal -Z, 180 deg).
    const FinePathResult r = findFinePath(nav, {50, 0, 0}, {0, 50, 1000}, nullptr, 100.0);
    REQUIRE(r.found);
    CHECK(r.waypoints.front().normal.z > 0.99);
    CHECK(r.waypoints.back().normal.z < -0.99);
    bool onWall = false;
    for (const auto& w : r.waypoints) {
        onWall = onWall || cyskalyr::abs(w.normal.z) < 0.2;
        CHECK(cyskalyr::abs(dot(w.tangentForward, w.normal)) < 1e-6);
    }
    CHECK(onWall);
    CHECK_MSG(r.length > 2000.0 && r.length < 2700.0, "len %.2f", r.length);
    // Hull: top -> bottom around the ship.
    const FinePathResult h = findFinePath(nav, {0, 10000, 500}, {50, 10000, -500}, nullptr, 100.0);
    REQUIRE(h.found);
    CHECK(h.waypoints.front().normal.z > 0.99 && h.waypoints.back().normal.z < -0.99);
    CHECK_MSG(h.length > 1950.0 && h.length < 2300.0, "hull len %.2f", h.length);
    // Dihedral limit: 60 deg forbids the floor/wall corner.
    SurfaceNavConfig strict = cfg;
    strict.maxDihedralDeg = 60.0;
    SurfaceNavGraph nav2(geo, strict);
    nav2.buildTilesInRegion(DAabb({-700, -700, -100}, {700, 700, 1100}));
    CHECK(!findFinePath(nav2, {50, 0, 0}, {0, 50, 1000}, nullptr, 100.0).found);
    CHECK(findFinePath(nav2, {-300, -300, 0}, {300, 300, 0}, nullptr, 100.0).found); // floor-only still fine
    std::printf("  floor->ceiling %.2f cm (%zu wp), hull %.2f cm\n", r.length, r.waypoints.size(), h.length);
}

TEST_CASE("Volumetric.AsteroidFieldLazyTheta") {
    TriangleMeshProvider geo;
    struct Rock {
        DVec3 c;
        double r;
    };
    std::vector<Rock> rocks;
    cysokl::Pcg32 rng(2026);
    const auto U = [](cysokl::Pcg32& g) { return cyskalyr::uniform(g, 2000.0, 23600.0); };
    const auto RR = [](cysokl::Pcg32& g) { return cyskalyr::uniform(g, 500.0, 1400.0); };
    while (rocks.size() < 28) {
        // Draw order (same as before the frame change): right, up, forward, radius.
        const double right = U(rng);
        const double up = U(rng);
        const double forward = U(rng);
        const double radius = RR(rng);
        const Rock rk{{forward, right, up}, radius};
        if (rk.c.y > 17000 && rk.c.z > 17000 && rk.c.x < 8600) continue; // keep one tile empty
        rocks.push_back(rk);
        geo.addIcosphere(rk.c, rk.r, 2);
    }
    // A rock right on the diagonal forces a detour.
    rocks.push_back({{12800, 12800, 12800}, 1600.0});
    geo.addIcosphere(rocks.back().c, rocks.back().r, 3);
    geo.setWorldBounds(DAabb({0, 0, 0}, {25600, 25600, 25600}));
    geo.build();
    SvoConfig cfg;
    cfg.tileSize = 6400.0;
    cfg.maxDepth = 6;
    cfg.agentRadius = 100.0;
    VolumetricSvo svo(geo, cfg);
    const double t0 = cyvtest::nowMs();
    const u32 built = svo.buildTilesInRegion(DAabb({0, 0, 0}, {25590, 25590, 25590}));
    const double buildMs = cyvtest::nowMs() - t0;
    CHECK(built == 64);
    TileKey empty;
    empty.x = 0;
    empty.y = 3;
    empty.z = 3;
    CHECK_MSG(svo.nodeCount(empty) == 1, "empty tile nodes %u", svo.nodeCount(empty));
    const DVec3 s{400, 400, 400}, e{25000, 25000, 25000};
    const FinePathResult r = findFinePath(svo, s, e, nullptr, 200.0);
    REQUIRE(r.found);
    const double straight = distance(s, e);
    CHECK(r.length > straight);
    CHECK_MSG(r.length < straight * 1.15, "len %.1f straight %.1f", r.length, straight);
    CHECK(r.waypoints.size() < 20);
    double minClear = 1e9;
    for (std::size_t i = 1; i < r.waypoints.size(); ++i) {
        for (const Rock& rk : rocks) {
            minClear = std::min(minClear, cyskalyr::sqrt(cyskalyr::distanceSquared(cyskalyr::DSegment{r.waypoints[i - 1].position, r.waypoints[i].position}, rk.c)) - rk.r);
        }
    }
    CHECK_MSG(minClear > 25.0, "min clearance %.3f", minClear);
    CHECK(!svo.isBlocked(s));
    CHECK(svo.isBlocked(DVec3{12800 + 1550, 12800, 12800}));
    std::printf("  SVO: %u tiles in %.1f ms, path %.1f cm (straight %.1f), %zu wp, clearance %.2f, %u expanded\n",
                built, buildMs, r.length, straight, r.waypoints.size(), minClear, r.expanded);
}

TEST_CASE("Domains.CommonMacroInterface") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 9600, 9600, 0.0);
    geo.build();
    UniformGravity g;
    GroundNavMesh ground(geo, g);
    MacroNodeId n;
    CHECK(ground.locateMacro({1000, 1000, 0}, n));
    CHECK(n.isUnknown()); // nothing built yet -> optimistic unknown node
    std::vector<MacroEdge> edges;
    ground.macroNeighbors(n, edges);
    CHECK(edges.size() >= 2);
    ground.buildTileNow(ground.tileAt({1000, 1000, 0}));
    CHECK(ground.locateMacro({1000, 1000, 0}, n));
    CHECK(!n.isUnknown());
    edges.clear();
    ground.macroNeighbors(n, edges);
    bool estimated = false;
    for (const auto& e : edges) estimated = estimated || (e.flags & MacroEdge_Estimated);
    CHECK(estimated); // neighbours are still unbuilt
    CHECK(ground.macroIslandCount(ground.tileAt({1000, 1000, 0})) == 1);
    const MemoryCellKey m = ground.memoryCellAt({1000, 1000, 0});
    std::vector<MemoryCellKey> mn;
    ground.memoryCellNeighbors(m, mn);
    CHECK(mn.size() == 4);
    CountingDebugDraw dd;
    ground.debugDraw(dd, DebugDraw_All);
    CHECK(dd.lines > 0);
}

CYV_TEST_MAIN()
