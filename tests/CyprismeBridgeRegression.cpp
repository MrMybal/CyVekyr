// Jalon 5: CyVekyr::CyprismeBridge — navigation built directly from cooked .cyprisme assets
// placed with LWC transforms (10 000 km from the origin).

#include "TestHarness.h"

#include "cyvekyr/bridge/CyprismeBridge.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/VolumetricSvo.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/pathfinding/FineSearch.h"

#include "cyprisme/cook/Cooker.h"

using cysokl::u32;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

using namespace cyvekyr;

namespace {

void addQuad(cyprisme::RawMesh& m, cyprisme::Vec3 a, cyprisme::Vec3 b, cyprisme::Vec3 c, cyprisme::Vec3 d, u32 sub) {
    const u32 base = static_cast<u32>(m.positions.size());
    for (u32 j = 0; j <= sub; ++j) {
        for (u32 i = 0; i <= sub; ++i) {
            const float u = static_cast<float>(i) / sub, v = static_cast<float>(j) / sub;
            const cyprisme::Vec3 ab{a.x + (b.x - a.x) * u, a.y + (b.y - a.y) * u, a.z + (b.z - a.z) * u};
            const cyprisme::Vec3 dc{d.x + (c.x - d.x) * u, d.y + (c.y - d.y) * u, d.z + (c.z - d.z) * u};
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

void addBox(cyprisme::RawMesh& m, cyprisme::Vec3 c, cyprisme::Vec3 h) {
    auto P = [&](float x, float y, float z) { return cyprisme::Vec3{c.x + x * h.x, c.y + y * h.y, c.z + z * h.z}; };
    addQuad(m, P(1, -1, -1), P(1, 1, -1), P(1, 1, 1), P(1, -1, 1), 2);
    addQuad(m, P(-1, -1, 1), P(-1, 1, 1), P(-1, 1, -1), P(-1, -1, -1), 2);
    addQuad(m, P(-1, 1, -1), P(-1, 1, 1), P(1, 1, 1), P(1, 1, -1), 2);
    addQuad(m, P(-1, -1, 1), P(-1, -1, -1), P(1, -1, -1), P(1, -1, 1), 2);
    addQuad(m, P(-1, -1, 1), P(1, -1, 1), P(1, 1, 1), P(-1, 1, 1), 2);
    addQuad(m, P(1, -1, -1), P(-1, -1, -1), P(-1, 1, -1), P(1, 1, -1), 2);
}

} // namespace

TEST_CASE("CyprismeBridge.NavigateCookedAssetAtLwcDistance") {
    cyprisme::RawMesh raw;
    addQuad(raw, {0, 0, 0}, {0, 0, 64}, {64, 0, 64}, {64, 0, 0}, 16); // floor (normal +Y)
    const u32 floorIdx = static_cast<u32>(raw.indices.size());
    addBox(raw, {32, 1.5f, 24}, {0.5f, 1.5f, 24}); // wall z in [0, 48]
    const u32 wallIdx = static_cast<u32>(raw.indices.size()) - floorIdx;
    const u32 decalStart = static_cast<u32>(raw.indices.size());
    addQuad(raw, {32, 0.05f, 56}, {32, 0.05f, 60}, {36, 0.05f, 60}, {36, 0.05f, 56}, 1); // render-only decal
    raw.materials.push_back({"ground", cyprisme::SurfaceFlags::DefaultOpaque, 0.5f, 0});
    raw.materials.push_back({"decal", cyprisme::SurfaceFlags::RenderOnly | cyprisme::SurfaceFlags::Translucent, 0.5f, 0});
    raw.submeshes.push_back({0, 0, floorIdx + wallIdx});
    raw.submeshes.push_back({1, decalStart, static_cast<u32>(raw.indices.size()) - decalStart});
    cyprisme::CookSettings cs;
    cs.positionQuantization = cyprisme::PositionQuantizationMode::Float32;
    auto cooked = cyprisme::cookMesh(raw, cs);
    REQUIRE(cooked.isOk());

    const DVec3 offset{1.0e7, 250.0, -3.0e6}; // 10 000 km away
    bridge::CyprismeGeometryProvider provider;
    const Status st = provider.addInstance(cooked.value().asset, cyprisme::Mat4d::translation({offset.x, offset.y, offset.z}));
    REQUIRE(st.ok());
    provider.build();
    CHECK(provider.stats().trianglesKept > 0);
    CHECK(provider.stats().trianglesKept == provider.stats().trianglesIn);
    // The render-only decal never reaches navigation (filtered by Cyprisme / the bridge).
    const DVec3 decal{offset.x + 34.0, offset.y + 0.05, offset.z + 58.0};
    CHECK(!provider.hasGeometry(DAabb::fromCenterExtents(decal, {1.0, 0.02, 1.0})));
    UniformGravity g;
    GroundNavConfig cfg;
    cfg.origin = DVec3{offset.x, offset.y, offset.z};
    GroundNavMesh nav(provider, g, cfg);
    CHECK(nav.buildTilesInRegion(DAabb(cfg.origin + DVec3{0, -1, 0}, cfg.origin + DVec3{63.9, 3, 63.9})) >= 4);
    const DVec3 s = cfg.origin + DVec3{10, 0, 10}, e = cfg.origin + DVec3{54, 0, 10};
    const FinePathResult r = findFinePath(nav, s, e);
    REQUIRE(r.found);
    CHECK(r.length > 80.0); // around the wall's end at z = 48
    bool around = false;
    for (const auto& w : r.waypoints) around = around || (w.position.z - cfg.origin.z) > 48.0;
    CHECK(around);
    for (const auto& w : r.waypoints) CHECK_NEAR(w.position.y, offset.y, 0.05);
    // Same asset feeds the volumetric domain.
    SvoConfig sv;
    sv.origin = cfg.origin;
    VolumetricSvo svo(provider, sv);
    CHECK(svo.buildTileNow(svo.tileAt(cfg.origin + DVec3{30, 2, 20})));
    CHECK(svo.isBlocked(cfg.origin + DVec3{32, 1.5, 20}));
    CHECK(!svo.isBlocked(cfg.origin + DVec3{20, 20, 20}));
    std::printf("  cyprisme asset at 10^4 km: %llu/%llu triangles kept, path %.1f m (%zu waypoints)\n",
                static_cast<unsigned long long>(provider.stats().trianglesKept),
                static_cast<unsigned long long>(provider.stats().trianglesIn), r.length, r.waypoints.size());
}

CYV_TEST_MAIN()
