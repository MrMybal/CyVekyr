// Jalon 5: CyVekyr::CyprismeBridge — navigation built directly from cooked .cyprisme assets
// placed with LWC transforms (10 000 km from the origin). Cyprisme and CyVekyr share Cyngine's
// frame (+X forward, +Y right, +Z up), unit (cm) and front faces: nothing is converted.

#include "TestHarness.h"

#include "cyvekyr/bridge/CyprismeBridge.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/VolumetricSvo.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/pathfinding/FineSearch.h"

#include "cyprisme/cook/Cooker.h"

#include <cyskalyr/linear/Mat4.h>

using cysokl::u32;
using cyskalyr::DAabb;
using cyskalyr::DVec3;
using cyskalyr::Vec3;

using namespace cyvekyr;

namespace {

/// Planar quad a-b-c-d subdivided `sub` x `sub`; its front (cross(b - a, c - a)) faces outward.
void addQuad(cyprisme::RawMesh& m, Vec3 a, Vec3 b, Vec3 c, Vec3 d, u32 sub) {
    const u32 base = static_cast<u32>(m.positions.size());
    for (u32 j = 0; j <= sub; ++j) {
        for (u32 i = 0; i <= sub; ++i) {
            const float u = static_cast<float>(i) / sub, v = static_cast<float>(j) / sub;
            const Vec3 ab{a.x + (b.x - a.x) * u, a.y + (b.y - a.y) * u, a.z + (b.z - a.z) * u};
            const Vec3 dc{d.x + (c.x - d.x) * u, d.y + (c.y - d.y) * u, d.z + (c.z - d.z) * u};
            m.positions.push_back({ab.x + (dc.x - ab.x) * v, ab.y + (dc.y - ab.y) * v, ab.z + (dc.z - ab.z) * v});
        }
    }
    for (u32 j = 0; j < sub; ++j) {
        for (u32 i = 0; i < sub; ++i) {
            const u32 p00 = base + j * (sub + 1) + i, p10 = p00 + 1, p01 = p00 + sub + 1, p11 = p01 + 1;
            m.indices.insert(m.indices.end(), {p00, p10, p11, p00, p11, p01});
        }
    }
}

/// Axis-aligned box with outward faces.
void addBox(cyprisme::RawMesh& m, Vec3 c, Vec3 h) {
    auto P = [&](float x, float y, float z) { return Vec3{c.x + x * h.x, c.y + y * h.y, c.z + z * h.z}; };
    addQuad(m, P(-1, 1, -1), P(-1, 1, 1), P(1, 1, 1), P(1, 1, -1), 2);     // +Y
    addQuad(m, P(1, -1, -1), P(1, -1, 1), P(-1, -1, 1), P(-1, -1, -1), 2); // -Y
    addQuad(m, P(-1, -1, 1), P(1, -1, 1), P(1, 1, 1), P(-1, 1, 1), 2);     // +Z
    addQuad(m, P(1, -1, -1), P(-1, -1, -1), P(-1, 1, -1), P(1, 1, -1), 2); // -Z
    addQuad(m, P(1, -1, -1), P(1, 1, -1), P(1, 1, 1), P(1, -1, 1), 2);     // +X
    addQuad(m, P(-1, 1, -1), P(-1, -1, -1), P(-1, -1, 1), P(-1, 1, 1), 2); // -X
}

} // namespace

TEST_CASE("CyprismeBridge.NavigateCookedAssetAtLwcDistance") {
    cyprisme::RawMesh raw;
    addQuad(raw, {0, 0, 0}, {6400, 0, 0}, {6400, 6400, 0}, {0, 6400, 0}, 16); // 64 m floor, normal +Z
    const u32 floorIdx = static_cast<u32>(raw.indices.size());
    addBox(raw, {2400, 3200, 150}, {2400, 50, 150}); // wall at y = 32 m, x in [0, 48] m
    const u32 wallIdx = static_cast<u32>(raw.indices.size()) - floorIdx;
    const u32 decalStart = static_cast<u32>(raw.indices.size());
    addQuad(raw, {5600, 3200, 5}, {6000, 3200, 5}, {6000, 3600, 5}, {5600, 3600, 5}, 1); // render-only decal
    raw.materials.push_back({"ground", cyprisme::SurfaceFlags::DefaultOpaque, 0.5f, 0});
    raw.materials.push_back({"decal", cyprisme::SurfaceFlags::RenderOnly | cyprisme::SurfaceFlags::Translucent, 0.5f, 0});
    raw.submeshes.push_back({0, 0, floorIdx + wallIdx});
    raw.submeshes.push_back({1, decalStart, static_cast<u32>(raw.indices.size()) - decalStart});
    cyprisme::CookSettings cs;
    cs.positionQuantization = cyprisme::PositionQuantizationMode::Float32;
    auto cooked = cyprisme::cookMesh(raw, cs);
    REQUIRE(cooked.isOk());

    const DVec3 offset{-3.0e8, 1.0e9, 25000.0}; // 10 000 km away, 250 m up
    bridge::CyprismeGeometryProvider provider;
    const Status st = provider.addInstance(cooked.value().asset, cyskalyr::DMat4::fromTranslation(offset));
    REQUIRE(st.ok());
    provider.build();
    CHECK(provider.stats().trianglesKept > 0);
    CHECK(provider.stats().trianglesKept == provider.stats().trianglesIn);
    // The render-only decal never reaches navigation (filtered by Cyprisme / the bridge).
    const DVec3 decal = offset + DVec3{5800, 3400, 5};
    CHECK(!provider.hasGeometry(DAabb::fromCenterExtents(decal, {100.0, 100.0, 2.0})));
    UniformGravity g;
    GroundNavConfig cfg;
    cfg.origin = offset;
    GroundNavMesh nav(provider, g, cfg);
    CHECK(nav.buildTilesInRegion(DAabb(cfg.origin + DVec3{0, 0, -100}, cfg.origin + DVec3{6390, 6390, 300})) >= 4);
    const DVec3 s = cfg.origin + DVec3{1000, 1000, 0}, e = cfg.origin + DVec3{1000, 5400, 0};
    const FinePathResult r = findFinePath(nav, s, e);
    REQUIRE(r.found);
    CHECK(r.length > 8000.0); // around the wall's end at x = 48 m
    bool around = false;
    for (const auto& w : r.waypoints) around = around || (w.position.x - cfg.origin.x) > 4800.0;
    CHECK(around);
    for (const auto& w : r.waypoints) CHECK_NEAR(w.position.z, offset.z, 5.0);
    // The waypoints' normals are the floor's front side: up.
    for (const auto& w : r.waypoints) CHECK(w.normal.z > 0.999);
    // Same asset feeds the volumetric domain.
    SvoConfig sv;
    sv.origin = cfg.origin;
    VolumetricSvo svo(provider, sv);
    CHECK(svo.buildTileNow(svo.tileAt(cfg.origin + DVec3{2000, 3000, 200})));
    CHECK(svo.isBlocked(cfg.origin + DVec3{2000, 3200, 150}));
    CHECK(!svo.isBlocked(cfg.origin + DVec3{2000, 2000, 2000}));
    std::printf("  cyprisme asset at 10^4 km: %llu/%llu triangles kept, path %.1f cm (%zu waypoints)\n",
                static_cast<unsigned long long>(provider.stats().trianglesKept),
                static_cast<unsigned long long>(provider.stats().trianglesIn), r.length, r.waypoints.size());
}

CYV_TEST_MAIN()
