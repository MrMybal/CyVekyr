#include "cyvekyr/core/Cpu.h"

#include "simd/SimdKernels.h"

#include <cysokl/platform/Cpu.h>

using cysokl::u8;
using cysokl::u32;

namespace cyvekyr {

namespace {

// The CPU is detected once per process by CySokl (CPUID + XGETBV on x86, HWCAP on ARM), the same
// detection CySkalyr dispatches on. Its ceiling (cysokl::setMaxCpuBackend, CYSOKL_MAX_CPU_BACKEND)
// caps CyVekyr's kernels as well. Every level gives the same bits: only the speed depends on it.
CpuFeatures fromCySokl() {
    using cysokl::CpuFeature;
    const cysokl::CpuInfo& c = cysokl::cpuInfo();
    CpuFeatures f{};
    f.x86 = c.architecture == cysokl::Architecture::X86 || c.architecture == cysokl::Architecture::X64;
    f.arm = c.architecture == cysokl::Architecture::Arm32 || c.architecture == cysokl::Architecture::Arm64;
    f.sse2 = c.has(CpuFeature::Sse2);
    f.sse41 = c.has(CpuFeature::Sse41);
    f.avx = c.has(CpuFeature::Avx);
    f.avx2 = c.has(CpuFeature::Avx2);
    f.fma = c.has(CpuFeature::Fma);
    f.avx512f = c.has(CpuFeature::Avx512F);
    f.avx512dq = c.has(CpuFeature::Avx512DQ);
    f.avx512bw = c.has(CpuFeature::Avx512BW);
    f.avx512vl = c.has(CpuFeature::Avx512VL);
    f.osAvx = c.osSupportsAvx;
    f.osAvx512 = c.osSupportsAvx512;
    f.neon = c.has(CpuFeature::Neon);
    f.sve = c.has(CpuFeature::Sve);
    f.logicalCores = c.logicalCores == 0 ? 1u : c.logicalCores;
    return f;
}

bool toBackend(SimdLevel level, cysokl::CpuBackend& out) {
    switch (level) {
    case SimdLevel::Automatic:
    case SimdLevel::Scalar: out = cysokl::CpuBackend::Scalar; return true;
    case SimdLevel::Sse2: out = cysokl::CpuBackend::Sse2; return true;
    case SimdLevel::Avx2: out = cysokl::CpuBackend::Avx2; return true;
    case SimdLevel::Avx512: out = cysokl::CpuBackend::Avx512; return true;
    case SimdLevel::Neon: out = cysokl::CpuBackend::Neon; return true;
    case SimdLevel::Sve: out = cysokl::CpuBackend::Sve; return true;
    }
    return false;
}

bool isArmBackend(cysokl::CpuBackend b) { return b == cysokl::CpuBackend::Neon || b == cysokl::CpuBackend::Sve; }

/// True if `b` is at or below the process ceiling `active` (same instruction-set family).
bool withinCeiling(cysokl::CpuBackend b, cysokl::CpuBackend active) {
    if (b == cysokl::CpuBackend::Scalar) return true;
    if (active == cysokl::CpuBackend::Scalar || isArmBackend(b) != isArmBackend(active)) return false;
    return static_cast<u8>(b) <= static_cast<u8>(active);
}

bool cpuCanRun(SimdLevel level) {
    cysokl::CpuBackend b{};
    if (!toBackend(level, b)) return false;
    if (b == cysokl::CpuBackend::Scalar) return true;
    return cysokl::cpuInfo().supports(b) && withinCeiling(b, cysokl::activeCpuBackend());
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
    static const CpuFeatures features = fromCySokl();
    return features;
}

bool isSimdLevelCompiled(SimdLevel level) noexcept {
    return simd::kernelTableIfCompiled(level) != nullptr;
}

bool isSimdLevelSupported(SimdLevel level) noexcept {
    return isSimdLevelCompiled(level) && cpuCanRun(level);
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
