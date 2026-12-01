// Jalon 1: the three locomotion domains as first-class citizens.
//  Ground  : flat room with a door, slopes / stairs / ledges, off-mesh link, planetary radial gravity.
//  Surface : floor -> 90 deg walls -> 180 deg ceiling inside a room, ship hull, dihedral limit.
//  Volumetric3D : SVO asteroid field, Lazy Theta*, sparse empty space.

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

void addFloor(TriangleMeshProvider& p, double x0, double z0, double x1, double z1, double y, u32 sub = 8) {
    p.addQuad({x0, y, z0}, {x0, y, z1}, {x1, y, z1}, {x1, y, z0}, sub, sub);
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
    addFloor(geo, 0, 0, 64, 64, 0.0);
    geo.addBox({32, 1.5, 14}, {0.25, 1.5, 14});   // wall z in [0, 28]
    geo.addBox({32, 1.5, 48}, {0.25, 1.5, 16});   // wall z in [32, 64] -> 4 m door at z in [28, 32]
    geo.build();
    UniformGravity g;
    GroundNavMesh nav(geo, g);
    const u32 built = nav.buildTilesInRegion(DAabb({0, -1, 0}, {64, 3, 64}));
    CHECK(built >= 4);
    const DVec3 s{10, 0, 10}, e{54, 0, 10};
    const FinePathResult r = findFinePath(nav, s, e);
    REQUIRE(r.found);
    CHECK(r.length > 44.0 + 10.0);
    bool throughDoor = false;
    for (std::size_t i = 1; i < r.waypoints.size(); ++i) {
        const DVec3& a = r.waypoints[i - 1].position;
        const DVec3& b = r.waypoints[i].position;
        if ((a.x - 32) * (b.x - 32) <= 0.0) {
            const double t = (32 - a.x) / (b.x - a.x + 1e-12);
            const double z = a.z + (b.z - a.z) * t;
            throughDoor = z > 28.0 && z < 32.0;
        }
    }
    CHECK(throughDoor);
    for (const auto& w : r.waypoints) CHECK_NEAR(w.position.y, 0.0, 0.05);
    // Funnel + shortcuts keep the path tight: optimum hugs the eroded door corners.
    const DVec3 c0{31.0, 0, 28.5}, c1{33.0, 0, 28.5};
    const double ideal = distance(s, c0) + distance(c0, c1) + distance(c1, e);
    CHECK_MSG(r.length < ideal + 1.0, "len %.2f ideal %.2f", r.length, ideal);
    CHECK(r.waypoints.size() <= 6);
    // Navmesh raycasts.
    CHECK(nav.raycast(s, e, nullptr, 100000).blocked);
    CHECK(!nav.raycast(s, DVec3{20, 0, 40}, nullptr, 100000).blocked);
    std::printf("  door path %.2f m, %zu waypoints, %u polys expanded\n", r.length, r.waypoints.size(), r.expanded);
}

TEST_CASE("Ground.SlopesStairsLedgesOffMesh") {
    UniformGravity g;
    // (a) 30 deg ramp is walkable, 60 deg is not.
    for (int variant = 0; variant < 2; ++variant) {
        TriangleMeshProvider geo;
        const double angle = variant == 0 ? 30.0 : 60.0;
        const double rise = 4.0, run = rise / cyskalyr::tan(cyskalyr::radians(angle));
        addFloor(geo, 0, 0, 20, 10, 0.0, 4);
        geo.addQuad({20, 0, 0}, {20, 0, 10}, {20 + run, rise, 10}, {20 + run, rise, 0}, 8, 4);
        addFloor(geo, 20 + run, 0, 40 + run, 10, rise, 4);
        geo.build();
        GroundNavMesh nav(geo, g);
        nav.buildTilesInRegion(DAabb({0, -1, 0}, {40 + run, 6, 10}));
        const DVec3 s{5, 0, 5}, e{30 + run, rise, 5};
        FinePathResult r = findFinePath(nav, s, e);
        if (variant == 0) {
            CHECK(r.found);
        } else {
            CHECK(!r.found);
            // Off-mesh link (jump pad / ladder) restores connectivity.
            OffMeshLinkDesc link;
            link.start = {18, 0, 5};
            link.end = {24 + run, rise, 5};
            nav.addOffMeshLink(link);
            r = findFinePath(nav, s, e);
            CHECK(r.found);
            CHECK(anyFlag(r.waypoints, Waypoint_OffMeshLink));
        }
    }
    // (b) Stairs (0.3 m risers) connect, a 0.8 m ledge does not.
    for (int variant = 0; variant < 2; ++variant) {
        TriangleMeshProvider geo;
        addFloor(geo, 0, 0, 10, 6, 0.0, 4);
        const double riser = variant == 0 ? 0.3 : 0.8;
        double y = 0.0;
        for (int i = 0; i < 5; ++i) {
            y += riser;
            geo.addBox({10.5 + i * 1.0, y * 0.5, 3}, {0.5, y * 0.5, 3});
        }
        addFloor(geo, 15, 0, 25, 6, y, 4);
        geo.build();
        GroundNavMesh nav(geo, g);
        nav.buildTilesInRegion(DAabb({0, -1, 0}, {25, 5, 6}));
        const FinePathResult r = findFinePath(nav, {3, 0, 3}, {22, y, 3});
        CHECK(r.found == (variant == 0));
    }
}

TEST_CASE("Ground.PlanetaryRadialGravity") {
    const DVec3 center{5000, -3000, 2000};
    const double R = 120.0;
    TriangleMeshProvider geo;
    geo.addIcosphere(center, R, 5);
    geo.build();
    RadialGravity g(center, R);
    GroundNavConfig cfg;
    GroundNavMesh nav(geo, g, cfg);
    CHECK(nav.isPlanetary());
    // Build the +X (0) and +Z (4) cube faces.
    std::vector<TileKey> faceTiles;
    const TileKey kx = nav.tileAt(center + DVec3{R, 0, 0});
    const TileKey kz = nav.tileAt(center + DVec3{0, 0, R});
    CHECK(kx.face != kz.face);
    u32 built = 0;
    for (u8 face : {kx.face, kz.face}) {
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
    const DVec3 s = center + DVec3{R, 0, 0}, e = center + DVec3{0, 0, R};
    const FinePathResult r = findFinePath(nav, s, e, nullptr, 3.0);
    REQUIRE(r.found);
    const double arc = cyskalyr::Constants<double>::pi * 0.5 * R;
    CHECK_MSG(r.length > arc - 2.0 && r.length < arc * 1.08, "len %.2f arc %.2f", r.length, arc);
    for (const auto& w : r.waypoints) {
        const double alt = distance(w.position, center);
        CHECK_MSG(alt > R - 2.0 && alt < R + 0.5, "alt %.3f", alt);
        CHECK(dot(w.normal, normalize(w.position - center)) > 0.999);
        CHECK(cyskalyr::abs(dot(w.tangentForward, w.normal)) < 1e-6);
    }
    std::printf("  planet arc %.1f m -> path %.1f m, %zu waypoints, %u tiles\n", arc, r.length, r.waypoints.size(), built);
}

TEST_CASE("Surface.FloorWallCeilingAndHull") {
    TriangleMeshProvider geo;
    geo.addBox({0, 5, 0}, {6, 5, 6}, {}, 12, /*inward=*/true); // room interior
    geo.addBox({100, 0, 0}, {5, 5, 5}, {}, 10);                 // ship hull (outer)
    geo.build();
    SurfaceNavConfig cfg;
    cfg.chunkSize = 8.0;
    cfg.maxDihedralDeg = 100.0;
    cfg.agentHeight = 0.3;
    SurfaceNavGraph nav(geo, cfg);
    nav.buildTilesInRegion(DAabb({-7, -1, -7}, {7, 11, 7}));
    nav.buildTilesInRegion(DAabb({94, -6, -6}, {106, 6, 6}));
    // Floor (normal +Y) -> wall -> ceiling (normal -Y, 180 deg).
    const FinePathResult r = findFinePath(nav, {0, 0, 0.5}, {0.5, 10, 0}, nullptr, 1.0);
    REQUIRE(r.found);
    CHECK(r.waypoints.front().normal.y > 0.99);
    CHECK(r.waypoints.back().normal.y < -0.99);
    bool onWall = false;
    for (const auto& w : r.waypoints) {
        onWall = onWall || cyskalyr::abs(w.normal.y) < 0.2;
        CHECK(cyskalyr::abs(dot(w.tangentForward, w.normal)) < 1e-6);
    }
    CHECK(onWall);
    CHECK_MSG(r.length > 20.0 && r.length < 27.0, "len %.2f", r.length);
    // Hull: top -> bottom around the ship.
    const FinePathResult h = findFinePath(nav, {100, 5, 0}, {100, -5, 0.5}, nullptr, 1.0);
    REQUIRE(h.found);
    CHECK(h.waypoints.front().normal.y > 0.99 && h.waypoints.back().normal.y < -0.99);
    CHECK_MSG(h.length > 19.5 && h.length < 23.0, "hull len %.2f", h.length);
    // Dihedral limit: 60 deg forbids the floor/wall corner.
    SurfaceNavConfig strict = cfg;
    strict.maxDihedralDeg = 60.0;
    SurfaceNavGraph nav2(geo, strict);
    nav2.buildTilesInRegion(DAabb({-7, -1, -7}, {7, 11, 7}));
    CHECK(!findFinePath(nav2, {0, 0, 0.5}, {0.5, 10, 0}, nullptr, 1.0).found);
    CHECK(findFinePath(nav2, {-3, 0, -3}, {3, 0, 3}, nullptr, 1.0).found); // floor-only still fine
    std::printf("  floor->ceiling %.2f m (%zu wp), hull %.2f m\n", r.length, r.waypoints.size(), h.length);
}

TEST_CASE("Volumetric.AsteroidFieldLazyTheta") {
    TriangleMeshProvider geo;
    struct Rock {
        DVec3 c;
        double r;
    };
    std::vector<Rock> rocks;
    cysokl::Pcg32 rng(2026);
    const auto U = [](cysokl::Pcg32& g) { return cyskalyr::uniform(g, 20.0, 236.0); };
    const auto RR = [](cysokl::Pcg32& g) { return cyskalyr::uniform(g, 5.0, 14.0); };
    while (rocks.size() < 28) {
        const Rock rk{{U(rng), U(rng), U(rng)}, RR(rng)};
        if (rk.c.x > 170 && rk.c.y > 170 && rk.c.z < 86) continue; // keep one tile empty
        rocks.push_back(rk);
        geo.addIcosphere(rk.c, rk.r, 2);
    }
    // A rock right on the diagonal forces a detour.
    rocks.push_back({{128, 128, 128}, 16.0});
    geo.addIcosphere(rocks.back().c, rocks.back().r, 3);
    geo.setWorldBounds(DAabb({0, 0, 0}, {256, 256, 256}));
    geo.build();
    SvoConfig cfg;
    cfg.tileSize = 64.0;
    cfg.maxDepth = 6;
    cfg.agentRadius = 1.0;
    VolumetricSvo svo(geo, cfg);
    const double t0 = cyvtest::nowMs();
    const u32 built = svo.buildTilesInRegion(DAabb({0, 0, 0}, {255.9, 255.9, 255.9}));
    const double buildMs = cyvtest::nowMs() - t0;
    CHECK(built == 64);
    TileKey empty;
    empty.x = 3;
    empty.y = 3;
    empty.z = 0;
    CHECK_MSG(svo.nodeCount(empty) == 1, "empty tile nodes %u", svo.nodeCount(empty));
    const DVec3 s{4, 4, 4}, e{250, 250, 250};
    const FinePathResult r = findFinePath(svo, s, e, nullptr, 2.0);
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
    CHECK_MSG(minClear > 0.25, "min clearance %.3f", minClear);
    CHECK(!svo.isBlocked(s));
    CHECK(svo.isBlocked(DVec3{128, 128, 128 + 15.5}));
    std::printf("  SVO: %u tiles in %.1f ms, path %.1f m (straight %.1f), %zu wp, clearance %.2f, %u expanded\n", built,
                buildMs, r.length, straight, r.waypoints.size(), minClear, r.expanded);
}

TEST_CASE("Domains.CommonMacroInterface") {
    TriangleMeshProvider geo;
    addFloor(geo, 0, 0, 96, 96, 0.0);
    geo.build();
    UniformGravity g;
    GroundNavMesh ground(geo, g);
    MacroNodeId n;
    CHECK(ground.locateMacro({10, 0, 10}, n));
    CHECK(n.isUnknown()); // nothing built yet -> optimistic unknown node
    std::vector<MacroEdge> edges;
    ground.macroNeighbors(n, edges);
    CHECK(edges.size() >= 2);
    ground.buildTileNow(ground.tileAt({10, 0, 10}));
    CHECK(ground.locateMacro({10, 0, 10}, n));
    CHECK(!n.isUnknown());
    edges.clear();
    ground.macroNeighbors(n, edges);
    bool estimated = false;
    for (const auto& e : edges) estimated = estimated || (e.flags & MacroEdge_Estimated);
    CHECK(estimated); // neighbours are still unbuilt
    CHECK(ground.macroIslandCount(ground.tileAt({10, 0, 10})) == 1);
    const MemoryCellKey m = ground.memoryCellAt({10, 0, 10});
    std::vector<MemoryCellKey> mn;
    ground.memoryCellNeighbors(m, mn);
    CHECK(mn.size() == 4);
    CountingDebugDraw dd;
    ground.debugDraw(dd, DebugDraw_All);
    CHECK(dd.lines > 0);
}

CYV_TEST_MAIN()
