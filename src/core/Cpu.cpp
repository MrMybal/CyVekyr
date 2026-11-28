#include "cyvekyr/core/Cpu.h"

#include "simd/SimdKernels.h"

#include <thread>

#if defined(_M_X64) || defined(_M_IX86) || defined(__x86_64__) || defined(__i386__)
#define CYVEKYR_ARCH_X86 1
#if defined(_MSC_VER)
#include <intrin.h>
#include <immintrin.h>
#else
#include <cpuid.h>
#endif
#else
#define CYVEKYR_ARCH_X86 0
#endif

#if defined(_M_ARM64) || defined(__aarch64__) || defined(__arm__) || defined(_M_ARM)
#define CYVEKYR_ARCH_ARM 1
#if defined(__linux__) && (defined(__aarch64__))
#include <sys/auxv.h>
#endif
#else
#define CYVEKYR_ARCH_ARM 0
#endif

namespace cyvekyr {

namespace {

#if CYVEKYR_ARCH_X86
void cpuid(int leaf, int sub, int regs[4]) {
#if defined(_MSC_VER)
    __cpuidex(regs, leaf, sub);
#else
    unsigned a = 0, b = 0, c = 0, d = 0;
    __cpuid_count(static_cast<unsigned>(leaf), static_cast<unsigned>(sub), a, b, c, d);
    regs[0] = static_cast<int>(a);
    regs[1] = static_cast<int>(b);
    regs[2] = static_cast<int>(c);
    regs[3] = static_cast<int>(d);
#endif
}

u64 xgetbv0() {
#if defined(_MSC_VER)
    return static_cast<u64>(_xgetbv(0));
#else
    unsigned lo = 0, hi = 0;
    __asm__ volatile(".byte 0x0f, 0x01, 0xd0" : "=a"(lo), "=d"(hi) : "c"(0));
    return (static_cast<u64>(hi) << 32) | lo;
#endif
}
#endif

CpuFeatures detect() {
    CpuFeatures f{};
    const unsigned hw = std::thread::hardware_concurrency();
    f.logicalCores = hw == 0 ? 1u : hw;
#if CYVEKYR_ARCH_X86
    f.x86 = true;
    int r[4] = {0, 0, 0, 0};
    cpuid(0, 0, r);
    const int maxLeaf = r[0];
    if (maxLeaf >= 1) {
        cpuid(1, 0, r);
        f.sse2 = (r[3] & (1 << 26)) != 0;
        f.sse41 = (r[2] & (1 << 19)) != 0;
        f.fma = (r[2] & (1 << 12)) != 0;
        const bool osxsave = (r[2] & (1 << 27)) != 0;
        f.avx = (r[2] & (1 << 28)) != 0;
        if (osxsave) {
            const u64 xcr0 = xgetbv0();
            f.osAvx = (xcr0 & 0x6) == 0x6;
            f.osAvx512 = (xcr0 & 0xE6) == 0xE6;
        }
    }
    if (maxLeaf >= 7) {
        cpuid(7, 0, r);
        f.avx2 = (r[1] & (1 << 5)) != 0;
        f.avx512f = (r[1] & (1 << 16)) != 0;
        f.avx512dq = (r[1] & (1 << 17)) != 0;
        f.avx512bw = (r[1] & (1 << 30)) != 0;
        f.avx512vl = (r[1] & (1 << 31)) != 0;
    }
#endif
#if CYVEKYR_ARCH_ARM
    f.arm = true;
    f.neon = true;
#if defined(__linux__) && defined(__aarch64__) && defined(HWCAP_SVE)
    f.sve = (getauxval(AT_HWCAP) & HWCAP_SVE) != 0;
#endif
#endif
    return f;
}

bool cpuCanRun(SimdLevel level, const CpuFeatures& f) {
    switch (level) {
    case SimdLevel::Automatic:
    case SimdLevel::Scalar: return true;
    case SimdLevel::Sse2: return f.sse2;
    case SimdLevel::Avx2: return f.avx2 && f.avx && f.osAvx;
    case SimdLevel::Avx512:
        return f.avx512f && f.avx512dq && f.avx512bw && f.avx512vl && f.osAvx && f.osAvx512;
    case SimdLevel::Neon: return f.neon;
    case SimdLevel::Sve: return f.sve;
    }
    return false;
}

} // namespace

const char* toString(SimdLevel level) noexcept {
    switch (level) {
    case SimdLevel::Automatic: return "automatic";
    case SimdLevel::Scalar: return "scalar";
    case SimdLevel::Sse2: return "sse2";
    case SimdLevel::Avx2: return "avx2";
    case SimdLevel::Avx512: return "avx512";
    case SimdLevel::Neon: return "neon";
    case SimdLevel::Sve: return "sve";
    }
    return "unknown";
}

const CpuFeatures& cpuFeatures() noexcept {
    static const CpuFeatures features = detect();
    return features;
}

bool isSimdLevelCompiled(SimdLevel level) noexcept {
    return simd::kernelTableIfCompiled(level) != nullptr;
}

bool isSimdLevelSupported(SimdLevel level) noexcept {
    return isSimdLevelCompiled(level) && cpuCanRun(level, cpuFeatures());
}

SimdLevel resolveSimdLevel(SimdLevel requested) noexcept {
    if (requested != SimdLevel::Automatic && isSimdLevelSupported(requested)) {
        return requested;
    }
    // Fallback / automatic ladder: best first, never above an explicit request.
    const SimdLevel ladder[] = {SimdLevel::Avx512, SimdLevel::Avx2, SimdLevel::Sse2,
                                SimdLevel::Sve,    SimdLevel::Neon, SimdLevel::Scalar};
    bool allowed = requested == SimdLevel::Automatic;
    for (SimdLevel l : ladder) {
        if (!allowed && l == requested) allowed = true;
        if (allowed && isSimdLevelSupported(l)) return l;
    }
    // Explicit request not in ladder order (e.g. Neon on x86): best available.
    for (SimdLevel l : ladder) {
        if (isSimdLevelSupported(l)) return l;
    }
    return SimdLevel::Scalar;
}

u32 simdLaneCount(SimdLevel level) noexcept {
    const simd::KernelTable* t = simd::kernelTableIfCompiled(resolveSimdLevel(level));
    return t ? t->lanes : 1u;
}

namespace simd {

void squaredDistances(SimdLevel level, const float* ax, const float* ay, const float* az, const float* bx,
                      const float* by, const float* bz, float* out, u32 count) noexcept {
    const KernelTable& k = kernelTable(resolveSimdLevel(level));
    // Kernels require 16-float padded buffers: stream through padded stack chunks.
    constexpr u32 kChunk = 64;
    alignas(64) float a0[kChunk], a1[kChunk], a2[kChunk], b0[kChunk], b1[kChunk], b2[kChunk], o[kChunk];
    for (u32 base = 0; base < count; base += kChunk) {
        const u32 n = (count - base) < kChunk ? (count - base) : kChunk;
        for (u32 i = 0; i < kChunk; ++i) {
            const bool in = i < n;
            a0[i] = in ? ax[base + i] : 0.0f;
            a1[i] = in ? ay[base + i] : 0.0f;
            a2[i] = in ? az[base + i] : 0.0f;
            b0[i] = in ? bx[base + i] : 0.0f;
            b1[i] = in ? by[base + i] : 0.0f;
            b2[i] = in ? bz[base + i] : 0.0f;
        }
        k.squaredDistances(a0, a1, a2, b0, b1, b2, o, kChunk);
        for (u32 i = 0; i < n; ++i) out[base + i] = o[i];
    }
}

} // namespace simd

} // namespace cyvekyr
