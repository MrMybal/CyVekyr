// Downstream smoke test built against an installed CyVekyr package.
#include <cyvekyr/CyVekyr.h>

#include <cyskalyr/core/Approx.h>
#include <cyskalyr/core/Version.h>
#include <cysokl/types/Version.h>

#include <cstdio>

int main() {
    using namespace cyvekyr;
    TriangleMeshProvider geo;
    geo.addQuad({0, 0, 0}, {0, 0, 64}, {64, 0, 64}, {64, 0, 0}, 4, 4);
    geo.addBox({32, 1.5, 24}, {0.5, 1.5, 24});
    geo.build();
    NavWorldDesc desc;
    desc.geometry = &geo;
    NavWorld world(desc);
    world.ground()->buildTilesInRegion(geo.worldBounds());
    const FinePathResult r = findFinePath(*world.ground(), {10, 0, 10}, {54, 0, 10});
    const FastEstimateResult e = world.quickProbe({10, 0, 10}, {20, 0, 10}, AgentProfile{});
    std::printf("CyVekyr %s consumer: path found=%d (%.1f m), probe=%s, SIMD=%s\n", kVersionString, r.found, r.length,
                toString(e.state), toString(resolveSimdLevel(SimdLevel::Automatic)));
    const bool linked = cyskalyr::linkedVersion() == cyskalyr::kCySkalyrVersion &&
                        cyskalyr::builtAgainstCySoklVersion() == cysokl::linkedVersion() &&
                        cysokl::linkedVersion() == cysokl::kCySoklVersion;
    const bool strict = cyskalyr::floatEnvironmentIsStrict() && libraryFloatEnvironmentIsStrict() &&
                        cyskalyr::libraryFloatEnvironmentIsStrict();
    std::printf("  CySkalyr %u.%u, CySokl %u.%u, versions match=%d, float environment strict=%d\n",
                unsigned{cyskalyr::kCySkalyrVersion.major}, unsigned{cyskalyr::kCySkalyrVersion.minor},
                unsigned{cysokl::kCySoklVersion.major}, unsigned{cysokl::kCySoklVersion.minor}, linked ? 1 : 0,
                strict ? 1 : 0);
    return r.found && linked && strict ? 0 : 1;
}
