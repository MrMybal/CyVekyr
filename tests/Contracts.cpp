// Jalon 0 contracts: SoA 64B alignment, LWC at 10^8 km, CPU dispatch + SIMD parity, hashing,
// frame allocator, job system (coverage, determinism, zero allocation), gravity, geometry BVH.

#include "TestHarness.h"

#include "cyvekyr/core/Cpu.h"
#include "cyvekyr/core/FrameAllocator.h"
#include "cyvekyr/core/Hash.h"
#include "cyvekyr/core/JobSystem.h"
#include "cyvekyr/core/Status.h"
#include "cyvekyr/core/Types.h"
#include "cyvekyr/core/Version.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/geometry/NavGeometryProvider.h"

#include "simd/SimdKernels.h"

#include <cyskalyr/core/Math.h>
#include <cyskalyr/core/Approx.h>
#include <cyskalyr/core/Version.h>
#include <cyskalyr/geom/Intersections.h>
#include <cyskalyr/geom/Triangle.h>
#include <cyskalyr/lwc/Sectors.h>
#include <cysokl/platform/Cpu.h>
#include <cysokl/types/Version.h>

#include <atomic>
#include <cstring>
#include <new>
#include <cysokl/types/Random.h>
#include <cyskalyr/random/Distributions.h>
#include <vector>

using cysokl::u8;
using cysokl::u32;
using cyskalyr::DQuat;
using cyskalyr::DVec3;
using cyskalyr::DAabb;
using cyskalyr::Vec3;

// ---------------------------------------------------------------------------------------------
// Global allocation counter (proves hot paths do not allocate).
// ---------------------------------------------------------------------------------------------
static std::atomic<unsigned long long> g_allocCount{0};
static std::atomic<bool> g_countAllocs{false};

void* operator new(std::size_t n) {
    if (g_countAllocs.load(std::memory_order_relaxed)) g_allocCount.fetch_add(1, std::memory_order_relaxed);
    if (void* p = std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t n) { return operator new(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

using namespace cyvekyr;

TEST_CASE("Version.and.Status") {
    CHECK(kVersionMajor == 0 && kVersionMinor == 1);
    Result<int> r = 42;
    CHECK(r.ok() && r.value() == 42);
    Result<int> e = Status::Error(StatusCode::NotFound, "missing");
    CHECK(!e.ok() && e.status().code == StatusCode::NotFound);
}

TEST_CASE("Link.CySkalyrAndCySokl") {
    // Headers and linked libraries are the same versions, one CySokl copy in the process.
    CHECK(cyskalyr::linkedVersion() == cyskalyr::kCySkalyrVersion);
    CHECK(cysokl::linkedVersion() == cysokl::kCySoklVersion);
    CHECK(cyskalyr::builtAgainstCySoklVersion() == cysokl::linkedVersion());
    CHECK(cyskalyr::kCySkalyrVersion.major == 0 && cyskalyr::kCySkalyrVersion.minor >= 9);
    CHECK(cysokl::kCySoklVersion.major == 0 && cysokl::kCySoklVersion.minor >= 2);
    // No contraction, no fast-math: in this test, in CyVekyr's library and in CySkalyr's.
    CHECK(cyskalyr::floatEnvironmentIsStrict());
    CHECK(cyvekyr::libraryFloatEnvironmentIsStrict());
    CHECK(cyskalyr::libraryFloatEnvironmentIsStrict());
    std::printf("  CySkalyr %u.%u.%u, CySokl %u.%u.%u, float environment strict\n",
                unsigned{cyskalyr::kCySkalyrVersion.major}, unsigned{cyskalyr::kCySkalyrVersion.minor},
                unsigned{cyskalyr::kCySkalyrVersion.patch}, unsigned{cysokl::kCySoklVersion.major},
                unsigned{cysokl::kCySoklVersion.minor}, unsigned{cysokl::kCySoklVersion.patch});
}

TEST_CASE("Cpu.Dispatch.FollowsCySoklCeiling") {
    const SimdLevel best = resolveSimdLevel(SimdLevel::Automatic);
    cysokl::setMaxCpuBackend(cysokl::CpuBackend::Scalar);
    CHECK(resolveSimdLevel(SimdLevel::Automatic) == SimdLevel::Scalar);
    CHECK(!isSimdLevelSupported(best) || best == SimdLevel::Scalar);
    cysokl::resetMaxCpuBackend();
    CHECK(resolveSimdLevel(SimdLevel::Automatic) == best);
    CHECK(cpuFeatures().logicalCores == cysokl::cpuInfo().logicalCores);
}

TEST_CASE("SoA.AlignedArray.64B") {
    AlignedArray<float> a(1000);
    CHECK(reinterpret_cast<std::uintptr_t>(a.data()) % 64 == 0);
    CHECK(a.capacity() >= 1000);
    CHECK(a.capacity() % 16 == 0); // SIMD tails never read foreign memory
    CHECK(a.resize(1000));
    CHECK(!a.resize(a.capacity() + 1));
    AlignedArray<double> d(3);
    CHECK(reinterpret_cast<std::uintptr_t>(d.data()) % 64 == 0);
    AlignedArray<u8> bytes(1);
    CHECK(bytes.capacity() == 64);
}

TEST_CASE("LWC.SectorCoord.1e8km") {
    const double km = 100000.0; // in cm
    const DVec3 far{3.3e7 * km - 0.1, 1.0e8 * km + 12.3, -2.5e7 * km + 123456.7};
    // CyVekyr names regions with CySkalyr's sectors: i64 coordinates plus an f32 offset inside.
    // CyVekyr works in cm with CySkalyr's default sector size (2^16 cm = 655.36 m).
    constexpr double kSize = cyskalyr::kDefaultSectorSize;
    const cyskalyr::SectorCoord s = cyskalyr::sectorOf(far);
    const Vec3 local = cyskalyr::localInSector(far, s);
    const DVec3 back = cyskalyr::worldFromSector(s, local);
    CHECK_MSG(distance(far, back) < 0.1, "roundtrip error %g cm", distance(far, back));
    CHECK(local.y >= 0.0f && local.y < static_cast<float>(kSize));
    CHECK(local.z >= 0.0f && local.z < static_cast<float>(kSize));

    // Relative offsets between two far points stay exact at the mm level: the integer sector
    // difference first, then the difference of the two local offsets.
    const DVec3 a{-1.0e13, 1.0e13 + 1000.0, 500.0};
    const DVec3 b{-1.0e13 + 300.0, 1.0e13 + 1250.0, 575.0};
    const cyskalyr::SectorCoord sa = cyskalyr::sectorOf(a), sb = cyskalyr::sectorOf(b);
    const DVec3 delta = cyskalyr::sectorOrigin(sb - sa) +
                        (DVec3(cyskalyr::localInSector(b, sb)) - DVec3(cyskalyr::localInSector(a, sa)));
    CHECK_NEAR(delta.x, 300.0, 0.1);
    CHECK_NEAR(delta.y, 250.0, 0.1);
    CHECK_NEAR(delta.z, 75.0, 0.1);

    // Double precision DVec3 at 1e13 cm (1e11 m) still resolves sub-millimetre steps.
    const DVec3 c = a + DVec3{0.0, 0.05, 0.0};
    CHECK(c.y != a.y);
    CHECK(sizeof(DVec3) == 24);
}

TEST_CASE("Cpu.Dispatch.Resolve") {
    const CpuFeatures& f = cpuFeatures();
    CHECK(f.logicalCores >= 1);
    const SimdLevel best = resolveSimdLevel(SimdLevel::Automatic);
    CHECK(best != SimdLevel::Automatic);
    CHECK(isSimdLevelSupported(best));
    CHECK(isSimdLevelCompiled(SimdLevel::Scalar));
    CHECK(resolveSimdLevel(SimdLevel::Scalar) == SimdLevel::Scalar);
    CHECK(!isSimdLevelCompiled(SimdLevel::Sve));
    // Unsupported explicit requests degrade, never crash.
    const SimdLevel n = resolveSimdLevel(SimdLevel::Neon);
    CHECK(isSimdLevelSupported(n));
    std::printf("  CPU: x86=%d avx2=%d avx512f=%d osAvx512=%d neon=%d cores=%u -> %s (%u lanes)\n", f.x86, f.avx2,
                f.avx512f, f.osAvx512, f.neon, f.logicalCores, toString(best), simdLaneCount(best));
}

TEST_CASE("Cpu.Dispatch.SquaredDistancesParity") {
    cysokl::Pcg32 rng(1234);
    const auto U = [](cysokl::Pcg32& g) { return cyskalyr::uniform(g, -10000.0f, 10000.0f); };
    const u32 n = 1037;
    std::vector<float> v[6];
    for (auto& a : v) {
        a.resize(n);
        for (auto& x : a) x = U(rng);
    }
    std::vector<float> ref(n), out(n);
    simd::squaredDistances(SimdLevel::Scalar, v[0].data(), v[1].data(), v[2].data(), v[3].data(), v[4].data(),
                           v[5].data(), ref.data(), n);
    const SimdLevel levels[] = {SimdLevel::Sse2, SimdLevel::Avx2, SimdLevel::Avx512, SimdLevel::Neon};
    for (SimdLevel l : levels) {
        if (!isSimdLevelSupported(l)) continue;
        simd::squaredDistances(l, v[0].data(), v[1].data(), v[2].data(), v[3].data(), v[4].data(), v[5].data(),
                               out.data(), n);
        CHECK_MSG(std::memcmp(ref.data(), out.data(), n * sizeof(float)) == 0, "level %s", toString(l));
    }
}

TEST_CASE("Cpu.Dispatch.OrcaKernelParity") {
    cysokl::Pcg32 rng(99);
    const auto U = [](cysokl::Pcg32& g) { return cyskalyr::uniform(g, -600.0f, 600.0f); };
    const auto R = [](cysokl::Pcg32& g) { return cyskalyr::uniform(g, 30.0f, 120.0f); };
    const u32 n = simd::padCount(203);
    AlignedArray<float> buf[16];
    for (auto& b : buf) {
        b.reserve(n);
        (void)b.resize(n);
    }
    for (u32 i = 0; i < n; ++i) {
        buf[0][i] = U(rng);
        buf[1][i] = U(rng);
        buf[2][i] = U(rng) * 0.5f;
        buf[3][i] = U(rng) * 0.5f;
        buf[4][i] = R(rng);
        buf[5][i] = U(rng);
        buf[6][i] = U(rng) * 0.5f;
        if (i % 7 == 0) { // force collisions
            buf[0][i] *= 0.05f;
            buf[1][i] *= 0.05f;
            buf[5][i] *= 0.05f;
        }
    }
    auto run = [&](const simd::KernelTable& k, AlignedArray<float>* outs) {
        simd::OrcaLineInputs li{buf[0].data(), buf[1].data(), buf[2].data(), buf[3].data(), buf[4].data(),
                                70.0f, -30.0f, 0.5f, 60.0f};
        simd::OrcaLineOutputs lo{outs[0].data(), outs[1].data(), outs[2].data(), outs[3].data()};
        k.orcaLines2D(li, lo, n);
        simd::OrcaPlaneInputs pi{buf[5].data(), buf[0].data(), buf[1].data(), buf[6].data(), buf[2].data(),
                                 buf[3].data(), buf[4].data(), 20.0f, 70.0f, -30.0f, 0.5f, 60.0f};
        simd::OrcaPlaneOutputs po{outs[4].data(), outs[5].data(), outs[6].data(),
                                  outs[7].data(), outs[8].data(), outs[9].data()};
        k.orcaPlanes3D(pi, po, n);
    };
    AlignedArray<float> ref[10], got[10];
    for (int i = 0; i < 10; ++i) {
        ref[i].reserve(n);
        (void)ref[i].resize(n);
        got[i].reserve(n);
        (void)got[i].resize(n);
    }
    run(simd::scalarKernels(), ref);
    for (u32 i = 0; i < n; ++i) CHECK(cyskalyr::isFinite(ref[0][i]) && cyskalyr::isFinite(ref[7][i]));
    const SimdLevel levels[] = {SimdLevel::Sse2, SimdLevel::Avx2, SimdLevel::Avx512, SimdLevel::Neon};
    for (SimdLevel l : levels) {
        if (!isSimdLevelSupported(l)) continue;
        run(simd::kernelTable(l), got);
        for (int k = 0; k < 10; ++k) {
            CHECK_MSG(std::memcmp(ref[k].data(), got[k].data(), n * sizeof(float)) == 0, "orca output %d level %s", k,
                      toString(l));
        }
    }
}

TEST_CASE("Hash.Deterministic") {
    const char data[] = "CyVekyr";
    CHECK(fnv1a64(data, 7) == fnv1a64(data, 7));
    CHECK(fnv1a64(data, 7) != fnv1a64(data, 6));
    StateHasher a, b;
    a.addFloat(1.0f);
    a.addFloat(2.0f);
    b.addFloat(2.0f);
    b.addFloat(1.0f);
    CHECK(a.value() != b.value());
    StateHasher c;
    c.addFloat(1.0f);
    c.addFloat(2.0f);
    CHECK(a.value() == c.value());
    // Pinned value: guards against accidental algorithm changes (stateHash64 contract).
    CHECK(fnv1a64("a", 1) == 0xaf63dc4c8601ec8cull);
}

TEST_CASE("FrameAllocator.Linear") {
    FrameAllocator fa(1024);
    void* p = fa.allocate(10, 64);
    CHECK(p != nullptr && reinterpret_cast<std::uintptr_t>(p) % 64 == 0);
    float* f = fa.allocateArray<float>(16);
    CHECK(f != nullptr);
    CHECK(fa.allocate(4096) == nullptr);
    const auto m = fa.mark();
    (void)fa.allocate(100);
    fa.rewind(m);
    CHECK(fa.used() == m);
    fa.reset();
    CHECK(fa.used() == 0 && fa.highWater() > 0);
    ThreadFrameAllocators tfa(4, 256);
    CHECK(tfa.workerCount() == 4 && tfa.forWorker(3).capacity() == 256);
}

TEST_CASE("JobSystem.CoverageDeterminismZeroAlloc") {
    WorkStealingJobSystem js(8);
    CHECK(js.workerCount() == 8);
    const u32 n = 100003;
    std::vector<u32> hits(n, 0);
    std::vector<double> values(n, 0.0);
    // Warm-up, then count allocations of the hot parallelFor.
    js.parallelFor(n, 64, [&](u32 b, u32 e, u32) {
        for (u32 i = b; i < e; ++i) ++hits[i];
    });
    g_allocCount = 0;
    g_countAllocs = true;
    for (int rep = 0; rep < 20; ++rep) {
        js.parallelFor(n, 97, [&](u32 b, u32 e, u32 w) {
            (void)w;
            for (u32 i = b; i < e; ++i) {
                ++hits[i];
                values[i] = cyskalyr::sqrt(static_cast<double>(i)) * 1.5;
            }
        });
    }
    g_countAllocs = false;
    CHECK_MSG(g_allocCount.load() == 0, "allocations in parallelFor: %llu", g_allocCount.load());
    bool allHit = true;
    for (u32 i = 0; i < n; ++i) allHit = allHit && hits[i] == 21;
    CHECK(allHit);
    SerialJobSystem serial;
    std::vector<double> sv(n, 0.0);
    serial.parallelFor(n, 97, [&](u32 b, u32 e, u32) {
        for (u32 i = b; i < e; ++i) sv[i] = cyskalyr::sqrt(static_cast<double>(i)) * 1.5;
    });
    CHECK(std::memcmp(sv.data(), values.data(), n * sizeof(double)) == 0);
}

TEST_CASE("Gravity.UniformAndRadial") {
    UniformGravity ug({0, 0, 2});
    CHECK_NEAR(ug.up({500, 500, 500}).z, 1.0, 1e-12);
    RadialGravity rg({0, 100000, 0}, 20000.0, 981.0);
    const DVec3 up = rg.up({30000, 100000, 0});
    CHECK_NEAR(up.x, 1.0, 1e-12);
    CHECK_NEAR(rg.magnitude({20000, 100000, 0}), 981.0, 1e-7);
    CHECK(rg.magnitude({40000, 100000, 0}) < 981.0 * 0.26);
    const TangentFrame tf = makeTangentFrame(normalize(DVec3{0, 1, 1}));
    CHECK_NEAR(dot(tf.up, tf.forward), 0.0, 1e-12);
    CHECK_NEAR(dot(tf.up, tf.right), 0.0, 1e-12);
    CHECK_NEAR(length(tf.right), 1.0, 1e-12);
}

TEST_CASE("Geometry.ProviderBvhMatchesBruteForce") {
    TriangleMeshProvider p;
    p.addQuad({-10000, -10000, 0}, {-10000, 10000, 0}, {10000, 10000, 0}, {10000, -10000, 0}, 4, 4);
    p.addBox({1000, 1000, 200}, {200, 200, 200}, DQuat::fromAxisAngle(cyskalyr::normalizeOr(DVec3{0, 0, 1}, cyskalyr::DVec3{0.0, 0.0, 1.0}, 1e-300), 0.3), 2);
    p.addIcosphere({3000, -2000, 500}, 400.0, 2);
    p.build();
    CHECK(p.triangleCount() == 32 + 48 + 320);
    cysokl::Pcg32 rng(7);
    const auto U = [](cysokl::Pcg32& g) { return cyskalyr::uniform(g, -6000.0, 6000.0); };
    for (int i = 0; i < 200; ++i) {
        const DVec3 c{U(rng), U(rng), U(rng) * 0.1};
        const DAabb box = DAabb::fromCenterExtents(c, {300, 300, 300});
        std::vector<NavTriangle> got;
        p.collectTriangles(box, got);
        std::size_t brute = 0;
        for (const auto& t : p.triangles()) {
            if (cyskalyr::overlaps(cyskalyr::DTriangle{t.v[0], t.v[1], t.v[2]}, DAabb::fromCenterExtents(c, {300, 300, 300}))) ++brute;
        }
        CHECK(got.size() == brute);
        CHECK(p.hasGeometry(box) == (brute > 0));
    }
    const cyskalyr::TTriangleHit<double> hit =
        cyskalyr::intersect(cyskalyr::DSegment{{0, 0, 100}, {0, 0, -100}}, cyskalyr::DTriangle{{-100, -100, 0}, {-100, 100, 0}, {200, 0, 0}});
    CHECK(hit.hit);
    CHECK_NEAR(hit.distance, 0.5, 1e-12);
}

CYV_TEST_MAIN()
