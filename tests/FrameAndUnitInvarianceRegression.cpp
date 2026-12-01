// Invariance of CyVekyr under the port to Cyngine's frame and unit (port phase 2, step 2).
//
// CyVekyr used to work in metres with X right, Y up, Z forward. It now works in Cyngine's frame
// (+X forward, +Y right, +Z up, left-handed) and in centimetres. Both frames are left-handed, so the
// change is a rotation, (x, y, z) -> (z, x, y), and a scale of 100: front faces, cross products and
// turning directions are preserved. The same scenes, described here in the former frame and
// converted by former() / formerDir(), must give the same paths as before the change.
//
// References: the waypoints CyVekyr produced for these scenes before the change (commit a8a14f9,
// identical on MSVC, GCC, Clang and Android arm64), in the former frame and in metres.
//
// Tolerance on positions: 1e-4 cm (1 micrometre). Scaling by 100 is one rounding per coordinate in
// double precision, but the Ground domain stores span heights in f32: one f32 ulp is 3e-5 cm at
// 400 cm, the highest floor of these scenes. 1e-4 cm covers three such ulps; the largest difference
// measured is 2.4e-6 cm. Normals (unit vectors) agree within 1e-9. Waypoint counts and flags must be
// equal: the search makes the same decisions.

#include "TestHarness.h"

#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/LocalNavGrid.h"
#include "cyvekyr/domains/SurfaceNavGraph.h"
#include "cyvekyr/domains/VolumetricSvo.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/pathfinding/AnytimePathfinder.h"
#include "cyvekyr/pathfinding/FineSearch.h"
#include "cyvekyr/pathfinding/HpaGraph.h"

#include <cyskalyr/core/Math.h>

#include <vector>

using cysokl::u32;
using cysokl::u64;
using cysokl::i32;
using cysokl::u8;
using cyskalyr::DAabb;
using cyskalyr::DQuat;
using cyskalyr::DVec3;

using namespace cyvekyr;

namespace {

// ---- The former frame (metres, X right, Y up, Z forward) -------------------------------------
DVec3 former(double x, double y, double z) { return {z * 100.0, x * 100.0, y * 100.0}; }    // point, vector
DVec3 formerDir(double x, double y, double z) { return {z, x, y}; }                         // unit direction
double cm(double metres) { return metres * 100.0; }                                         // length

DAabb formerBox(double x0, double y0, double z0, double x1, double y1, double z1) {
    DAabb b;
    b.expand(former(x0, y0, z0));
    b.expand(former(x1, y1, z1));
    return b;
}

void formerFloor(TriangleMeshProvider& p, double x0, double z0, double x1, double z1, double y, u32 sub) {
    p.addQuad(former(x0, y, z0), former(x0, y, z1), former(x1, y, z1), former(x1, y, z0), sub, sub);
}

/// SplitMix64, the generator the references were produced with.
struct Rng {
    u64 s;
    u64 next() {
        u64 z = (s += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }
    double unit() { return static_cast<double>(next() >> 11) * 0x1.0p-53; }
    double uni(double a, double b) { return a + (b - a) * unit(); }
};

struct FormerWaypoint {
    double p[3]; ///< position, former frame, metres
    double n[3]; ///< normal, former frame
    u32 flags;
};

template <std::size_t N>
void checkPath(const char* name, const std::vector<NavWaypoint>& got, const FormerWaypoint (&ref)[N]) {
    CHECK_MSG(got.size() == N, "%s: %zu waypoints, %zu before the change", name, got.size(), N);
    if (got.size() != N) return;
    double worstPos = 0.0, worstNormal = 0.0;
    for (std::size_t i = 0; i < N; ++i) {
        const DVec3 p = former(ref[i].p[0], ref[i].p[1], ref[i].p[2]);
        const DVec3 n = formerDir(ref[i].n[0], ref[i].n[1], ref[i].n[2]);
        worstPos = std::max(worstPos, cyskalyr::sqrt(cyskalyr::distanceSquared(got[i].position, p)));
        worstNormal = std::max(worstNormal, cyskalyr::sqrt(cyskalyr::distanceSquared(got[i].normal, n)));
        CHECK_MSG(got[i].flags == ref[i].flags, "%s[%zu]: flags %u, %u before", name, i, got[i].flags, ref[i].flags);
    }
    CHECK_MSG(worstPos <= 1e-4, "%s: position differs by %.3g cm", name, worstPos);
    CHECK_MSG(worstNormal <= 1e-9, "%s: normal differs by %.3g", name, worstNormal);
    std::printf("  %-34s %3zu waypoints, max position difference %.2e cm\n", name, N, worstPos);
}

// ground.door.door
const FormerWaypoint kGroundDoorDoor[] = {
    {{10, 0, 10}, {0, 1, 0}, 0u},
    {{31.5, 0, 29.100000000000001}, {0, 1, 0}, 0u},
    {{32.5, 0, 29.100000000000001}, {0, 1, 0}, 0u},
    {{54, 0, 10}, {0, 1, 0}, 8u},
};
// ground.slopes.ramp30
const FormerWaypoint kGroundSlopesRamp30[] = {
    {{5, 0, 5}, {0, 1, 0}, 0u},
    {{12.982050807568877, 0, 5}, {0, 1, 0}, 0u},
    {{16.973076211353316, 0, 5}, {0, 1, 0}, 0u},
    {{18.968588913245533, 0, 5}, {0, 1, 0}, 0u},
    {{19.966345264191645, 0, 5}, {0, 1, 0}, 0u},
    {{20.964101615137753, 0.57735025882720947, 5}, {0, 1, 0}, 0u},
    {{24.955127018922191, 2.8867514133453369, 5}, {0, 1, 0}, 0u},
    {{26.950639720814412, 4, 5}, {0, 1, 0}, 0u},
    {{28.946152422706632, 4, 5}, {0, 1, 0}, 0u},
    {{36.928203230275507, 4, 5}, {0, 1, 0}, 8u},
};
// ground.slopes.stairs
const FormerWaypoint kGroundSlopesStairs[] = {
    {{3, 0, 3}, {0, 1, 0}, 0u},
    {{7.75, 0, 3}, {0, 1, 0}, 0u},
    {{8.9375, 0, 3}, {0, 1, 0}, 0u},
    {{9.53125, 0, 3}, {0, 1, 0}, 0u},
    {{10.125, 0.30000001192092896, 3}, {0, 1, 0}, 0u},
    {{12.5, 0.89999997615814209, 3}, {0, 1, 0}, 0u},
    {{14.875, 1.5, 3}, {0, 1, 0}, 0u},
    {{17.25, 1.5, 3}, {0, 1, 0}, 0u},
    {{22, 1.5, 3}, {0, 1, 0}, 8u},
};
// ground.planet.arc
const FormerWaypoint kGroundPlanetArc[] = {
    {{5120, -3000, 2000}, {1, 0, 0}, 0u},
    {{5119.8554547446211, -3000, 2005.88812091929}, {0.99879545620517241, 0, 0.04906767432741678}, 0u},
    {{5119.4221672006634, -3000, 2011.7620568395471}, {0.99518472667219704, 0, 0.098017140329559285}, 0u},
    {{5118.7011811957736, -3000, 2017.6076569346433}, {0.98917650996478101, 0, 0.14673047445536072}, 0u},
    {{5117.694233648388, -3000, 2023.4108386419352}, {0.98078528040323076, 0, 0.19509032201612644}, 0u},
    {{5116.4037503833451, -3000, 2029.1576215883915}, {0.9700312531945442, 0, 0.24298017990326301}, 0u},
    {{5114.8328402878651, -3000, 2034.8341612705353}, {0.95694033573220927, 0, 0.29028467725446111}, 0u},
    {{5112.9852878219626, -3000, 2040.4267824070662}, {0.94154406518302147, 0, 0.33688985339221805}, 0u},
    {{5110.8655439013546, -3000, 2045.9220118838107}, {0.92387953251128718, 0, 0.38268343236508851}, 0u},
    {{5108.4787151748133, -3000, 2051.3066112116339}, {0.90398929312344323, 0, 0.42755509343028247}, 0u},
    {{5105.8305517218023, -3000, 2056.5676084191196}, {0.88192126434835505, 0, 0.47139673682599764}, 0u},
    {{5102.9274332000323, -3000, 2061.6923293031869}, {0.85772861000027034, 0, 0.51410274419322455}, 0u},
    {{5099.7763534763053, -3000, 2066.6684279623523}, {0.83146961230254468, 0, 0.55557023301960307}, 0u},
    {{5096.3849037776772, -3000, 2071.4839165390922}, {0.80320753148064361, 0, 0.59569930449243524}, 0u},
    {{5092.7612544035283, -3000, 2076.1271940996376}, {0.77301045336273588, 0, 0.63439328416364671}, 0u},
    {{5088.9141350425953, -3000, 2080.5870745816419}, {0.74095112535496099, 0, 0.67155895484701622}, 0u},
    {{5084.8528137423855, -3000, 2084.8528137423855}, {0.70710678118654746, 0, 0.70710678118654746}, 0u},
    {{5080.5870745816419, -3000, 2088.9141350425953}, {0.67155895484701622, 0, 0.74095112535496099}, 0u},
    {{5076.1271940996376, -3000, 2092.7612544035287}, {0.63439328416364493, 0, 0.77301045336273755}, 0u},
    {{5071.4839165390913, -3000, 2096.3849037776777}, {0.59569930449242847, 0, 0.8032075314806485}, 0u},
    {{5066.6684279623523, -3000, 2099.7763534763053}, {0.55557023301960307, 0, 0.83146961230254468}, 0u},
    {{5061.6923293031869, -3000, 2102.9274332000323}, {0.51410274419322455, 0, 0.85772861000027034}, 0u},
    {{5056.56760841912, -3000, 2105.8305517218023}, {0.47139673682600058, 0, 0.8819212643483535}, 0u},
    {{5051.3066112116339, -3000, 2108.4787151748133}, {0.42755509343028247, 0, 0.90398929312344323}, 0u},
    {{5045.9220118838111, -3000, 2110.8655439013546}, {0.38268343236509178, 0, 0.92387953251128596}, 0u},
    {{5040.4267824070666, -3000, 2112.9852878219626}, {0.33688985339222144, 0, 0.94154406518302036}, 0u},
    {{5034.8341612705353, -3000, 2114.8328402878651}, {0.29028467725446111, 0, 0.95694033573220927}, 0u},
    {{5029.1576215883915, -3000, 2116.4037503833451}, {0.24298017990326301, 0, 0.9700312531945442}, 0u},
    {{5023.4108386419357, -3000, 2117.6942336483876}, {0.19509032201613083, 0, 0.98078528040322999}, 0u},
    {{5017.6076569346433, -3000, 2118.7011811957736}, {0.14673047445536072, 0, 0.98917650996478101}, 0u},
    {{5011.7620568395478, -3000, 2119.4221672006638}, {0.098017140329564545, 0, 0.99518472667219648}, 0u},
    {{5005.8881209192896, -3000, 2119.8554547446206}, {0.049067674327413185, 0, 0.99879545620517263}, 0u},
    {{5000, -3000, 2120}, {0, 0, 1}, 8u},
};
// surface.roomHull.floorToCeiling
const FormerWaypoint kSurfaceRoomHullFloorToCeiling[] = {
    {{0, 0, 0.5}, {0, 1, 0}, 0u},
    {{0, 0, 0.5}, {0, 1, 0}, 0u},
    {{6, 0, 0.49999949863232712}, {-0.70710678118654746, 0.70710678118654746, 0}, 0u},
    {{6, 4.5979576483216, 0.4824508220140804}, {-1, 0, 0}, 0u},
    {{6, 6.3093297173016669, 0.42880433923799988}, {-1, 0, 0}, 0u},
    {{6, 9.1666666666666661, 0.25}, {-1, 0, 0}, 0u},
    {{6, 10, -0.25}, {-0.70710678118654746, -0.70710678118654746, 0}, 0u},
    {{4.2884595029949395, 10, -0.28845950299493966}, {0, -1, 0}, 0u},
    {{1, 10, -0.25}, {0, -1, 0}, 0u},
    {{0.5, 10, 0}, {0, -1, 0}, 8u},
};
// surface.roomHull.hull
const FormerWaypoint kSurfaceRoomHullHull[] = {
    {{100, 5, 0}, {0, 1, 0}, 0u},
    {{99, 5, -0.25}, {0, 1, 0}, 0u},
    {{96, 5, -0.39717661904174606}, {0, 1, 0}, 0u},
    {{95, 5, -0.42886367828095651}, {-0.70710678118654746, 0.70710678118654746, 0}, 0u},
    {{95, 2.4705437468233176, -0.47054374682331773}, {-1, 0, 0}, 0u},
    {{95, 0.45374604931158202, -0.45374604931158202}, {-1, 0, 0}, 0u},
    {{95, -1.6191934695660235, -0.38080653043397655}, {-1, 0, 0}, 0u},
    {{95, -4, -0.25}, {-1, 0, 0}, 0u},
    {{95, -5, 0.25}, {-0.70710678118654746, -0.70710678118654746, 0}, 0u},
    {{100, -5, 0.5}, {0, -1, 0}, 8u},
};
// svo.asteroids.cross
const FormerWaypoint kSvoAsteroidsCross[] = {
    {{4, 4, 4}, {0, 1, 0}, 0u},
    {{143, 119, 119}, {0, 1, 0}, 0u},
    {{250, 250, 250}, {0, 1, 0}, 8u},
};
// obstacles.barricade
const FormerWaypoint kObstaclesBarricade[] = {
    {{36, 0, 20}, {0, 1, 0}, 0u},
    {{43, 0, 25.600000000000001}, {0, 1, 0}, 0u},
    {{45, 0, 25.600000000000001}, {0, 1, 0}, 0u},
    {{52, 0, 20}, {0, 1, 0}, 8u},
};
// anytime.refined
const FormerWaypoint kAnytimeRefined[] = {
    {{5, 0, 5}, {0, 1, 0}, 0u},
    {{85.94847135398291, 0, 47.808332703762737}, {0, 1, 0}, 0u},
    {{86.12781381947876, 0, 47.910991414883625}, {0, 1, 0}, 0u},
    {{86.298155451954869, 0, 48.024522684088097}, {0, 1, 0}, 0u},
    {{86.459496251411238, 0, 48.14892651137616}, {0, 1, 0}, 0u},
    {{86.611836217847923, 0, 48.284202896747829}, {0, 1, 0}, 0u},
    {{86.755175351264853, 0, 48.430351840203073}, {0, 1, 0}, 0u},
    {{86.889513651662071, 0, 48.587373341741916}, {0, 1, 0}, 0u},
    {{207.82705239457857, 0, 199.90872536026757}, {0, 1, 0}, 0u},
    {{207.85155932289004, 0, 199.93898495702206}, {0, 1, 0}, 0u},
    {{207.87644837087686, 0, 199.96891398746382}, {0, 1, 0}, 0u},
    {{207.90171953853894, 0, 199.99851245159286}, {0, 1, 0}, 0u},
    {{207.92737282587638, 0, 200.02778034940923}, {0, 1, 0}, 0u},
    {{207.9534082328891, 0, 200.05671768091293}, {0, 1, 0}, 0u},
    {{207.97982575957718, 0, 200.08532444610387}, {0, 1, 0}, 0u},
    {{250, 0, 245}, {0, 1, 0}, 8u},
};
// localGrids.interior
const FormerWaypoint kLocalGridsInterior[] = {
    {{-18, 0, 0}, {0, 1, 0}, 0u},
    {{4, 0, -0.10000000000000001}, {0, 1, 0}, 0u},
    {{9.25, 0, 0.10000000000000001}, {0, 1, 0}, 0u},
    {{18, 0, 0}, {0, 1, 0}, 8u},
};

} // namespace

TEST_CASE("Invariance.GroundDoorSlopesStairs") {
    UniformGravity g;
    {
        TriangleMeshProvider geo;
        formerFloor(geo, 0, 0, 64, 64, 0.0, 8);
        geo.addBox(former(32, 1.5, 14), former(0.25, 1.5, 14));
        geo.addBox(former(32, 1.5, 48), former(0.25, 1.5, 16));
        geo.build();
        GroundNavMesh nav(geo, g);
        nav.buildTilesInRegion(formerBox(0, -1, 0, 64, 3, 64));
        checkPath("ground.door", findFinePath(nav, former(10, 0, 10), former(54, 0, 10)).waypoints, kGroundDoorDoor);
    }
    {
        TriangleMeshProvider geo;
        const double rise = 4.0, run = rise / 0.57735026918962573; // tan(30 deg)
        formerFloor(geo, 0, 0, 20, 10, 0.0, 4);
        geo.addQuad(former(20, 0, 0), former(20, 0, 10), former(20 + run, rise, 10), former(20 + run, rise, 0), 8, 4);
        formerFloor(geo, 20 + run, 0, 40 + run, 10, rise, 4);
        geo.build();
        GroundNavMesh nav(geo, g);
        nav.buildTilesInRegion(formerBox(0, -1, 0, 40 + run, 6, 10));
        checkPath("ground.ramp30", findFinePath(nav, former(5, 0, 5), former(30 + run, rise, 5)).waypoints, kGroundSlopesRamp30);
    }
    {
        TriangleMeshProvider geo;
        formerFloor(geo, 0, 0, 10, 6, 0.0, 4);
        double y = 0.0;
        for (int i = 0; i < 5; ++i) {
            y += 0.3;
            geo.addBox(former(10.5 + i * 1.0, y * 0.5, 3), former(0.5, y * 0.5, 3));
        }
        formerFloor(geo, 15, 0, 25, 6, y, 4);
        geo.build();
        GroundNavMesh nav(geo, g);
        nav.buildTilesInRegion(formerBox(0, -1, 0, 25, 5, 6));
        checkPath("ground.stairs", findFinePath(nav, former(3, 0, 3), former(22, y, 3)).waypoints, kGroundSlopesStairs);
    }
}

TEST_CASE("Invariance.GroundPlanet") {
    const DVec3 center = former(5000, -3000, 2000);
    const double R = 120.0;
    TriangleMeshProvider geo;
    geo.addIcosphere(center, cm(R), 5);
    geo.build();
    RadialGravity g(center, cm(R));
    GroundNavMesh nav(geo, g);
    const TileKey kx = nav.tileAt(center + former(R, 0, 0));
    const TileKey kz = nav.tileAt(center + former(0, 0, R));
    for (u8 face : {kx.face, kz.face}) {
        for (i32 z = 0; z < 16; ++z) {
            for (i32 x = 0; x < 16; ++x) {
                TileKey k;
                k.x = x;
                k.z = z;
                k.face = face;
                if (nav.tileInWorld(k)) (void)nav.buildTileNow(k);
            }
        }
    }
    const FinePathResult r = findFinePath(nav, center + former(R, 0, 0), center + former(0, 0, R), nullptr, cm(3.0));
    checkPath("ground.planet", r.waypoints, kGroundPlanetArc);
}

TEST_CASE("Invariance.SurfaceRoomAndHull") {
    TriangleMeshProvider geo;
    geo.addBox(former(0, 5, 0), former(6, 5, 6), {}, 12, true);
    geo.addBox(former(100, 0, 0), former(5, 5, 5), {}, 10);
    geo.build();
    SurfaceNavConfig cfg;
    cfg.chunkSize = cm(8.0);
    cfg.maxDihedralDeg = 100.0;
    cfg.agentHeight = cm(0.3);
    SurfaceNavGraph nav(geo, cfg);
    nav.buildTilesInRegion(formerBox(-7, -1, -7, 7, 11, 7));
    nav.buildTilesInRegion(formerBox(94, -6, -6, 106, 6, 6));
    checkPath("surface.floorToCeiling", findFinePath(nav, former(0, 0, 0.5), former(0.5, 10, 0), nullptr, cm(1.0)).waypoints,
              kSurfaceRoomHullFloorToCeiling);
    checkPath("surface.hull", findFinePath(nav, former(100, 5, 0), former(100, -5, 0.5), nullptr, cm(1.0)).waypoints,
              kSurfaceRoomHullHull);
}

TEST_CASE("Invariance.VolumetricAsteroids") {
    TriangleMeshProvider geo;
    Rng rng{2026};
    int rocks = 0;
    while (rocks < 28) {
        const double x = rng.uni(20, 236), y = rng.uni(20, 236), z = rng.uni(20, 236), r = rng.uni(5, 14);
        if (x > 170 && y > 170 && z < 86) continue;
        geo.addIcosphere(former(x, y, z), cm(r), 2);
        ++rocks;
    }
    geo.addIcosphere(former(128, 128, 128), cm(16.0), 3);
    geo.setWorldBounds(formerBox(0, 0, 0, 256, 256, 256));
    geo.build();
    SvoConfig cfg;
    cfg.tileSize = cm(64.0);
    cfg.maxDepth = 6;
    cfg.agentRadius = cm(1.0);
    VolumetricSvo svo(geo, cfg);
    svo.buildTilesInRegion(formerBox(0, 0, 0, 255.9, 255.9, 255.9));
    checkPath("svo.asteroids", findFinePath(svo, former(4, 4, 4), former(250, 250, 250), nullptr, cm(2.0)).waypoints,
              kSvoAsteroidsCross);
}

TEST_CASE("Invariance.ObstacleCut") {
    TriangleMeshProvider geo;
    formerFloor(geo, 0, 0, 64, 64, 0.0, 4);
    geo.build();
    UniformGravity g;
    DynamicObstacleSet obs;
    GroundNavMesh nav(geo, g, {}, &obs);
    nav.buildTilesInRegion(formerBox(0, -1, 0, 63.9, 2, 63.9));
    ObstacleDesc bar;
    bar.shape = ObstacleShape::Box;
    bar.center = former(44, 1, 20);
    bar.halfExtents = former(0.5, 1.0, 5.0);
    obs.add(bar);
    (void)nav.syncObstacles();
    checkPath("obstacles.barricade", findFinePath(nav, former(36, 0, 20), former(52, 0, 20)).waypoints, kObstaclesBarricade);
}

TEST_CASE("Invariance.AnytimeTurnRadius") {
    TriangleMeshProvider geo;
    formerFloor(geo, 0, 0, 256, 256, 0.0, 8);
    for (int i = 0; i < 16; ++i) geo.addBox(former(20.0 + (i % 4) * 60.0, 1.5, 30.0 + (i / 4) * 60.0), former(6.0, 1.5, 2.0));
    geo.build();
    UniformGravity g;
    GroundNavMesh nav(geo, g);
    nav.buildTilesInRegion(formerBox(0, -1, 0, 255.9, 3, 255.9));
    HpaGraph hpa(nav);
    hpa.updateComponents();
    AnytimePathfinder apf;
    apf.setDomain(&nav, &hpa);
    PathRequestDesc rq;
    rq.start = former(5, 0, 5);
    rq.goal = former(250, 0, 245);
    rq.profile.minTurnRadius = static_cast<float>(cm(3.0));
    rq.profile.refineWindowTiles = 16;
    const PathRequestId id = apf.request(rq);
    for (int steps = 0; steps < 400; ++steps) {
        apf.step(1000.0);
        const PathState* s = apf.get(id);
        if (s->stage == PathStage::Complete || s->stage == PathStage::Failed) break;
    }
    REQUIRE(apf.get(id)->stage == PathStage::Complete);
    checkPath("anytime.turnRadius", apf.get(id)->refined, kAnytimeRefined);
}

TEST_CASE("Invariance.MovingFrameInterior") {
    TriangleMeshProvider interior;
    formerFloor(interior, -20, -2, 20, 2, 0.0, 8);
    interior.addBox(former(0, 1, 1.2), former(1.0, 1.0, 0.8));
    interior.addBox(former(8, 1, -1.2), former(1.0, 1.0, 0.8));
    interior.build();
    LocalNavGridSystem grids;
    LocalNavGridDesc train;
    train.frame.pose.translation = former(1000, 50, -300);
    train.frame.pose.rotation = DQuat::fromAxisAngle(formerDir(0, 1, 0), 0.52359877559829882);
    train.frame.linearVelocity = former(50, 0, 10);
    train.frame.angularVelocity = formerDir(0, 0.05, 0);
    train.localBounds = formerBox(-20, -1, -2, 20, 3, 2);
    train.localGeometry = &interior;
    train.ground.tileSize = cm(16.0);
    train.ground.cellSize = cm(0.25);
    train.ground.agentRadius = cm(0.3);
    train.ground.origin = former(-24, 0, -8);
    const u32 tid = grids.create(train);
    LocalNavGrid* t = grids.grid(tid);
    REQUIRE(t && t->ground());
    t->buildAll();
    checkPath("localGrids.interior", findFinePath(*t->ground(), former(-18, 0, 0), former(18, 0, 0)).waypoints,
              kLocalGridsInterior);
}

CYV_TEST_MAIN()
