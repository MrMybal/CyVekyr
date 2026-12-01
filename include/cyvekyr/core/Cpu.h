#pragma once

// SIMD dispatch of CyVekyr's own kernels. The CPU is detected by CySokl (cysokl::cpuInfo), once
// per process, and cysokl::setMaxCpuBackend() caps these kernels as it caps CySkalyr's.
// Kernels are compiled per source file (src/simd/*.cpp) with their own ISA flags; no global
// -march=native, no fast-math. resolveSimdLevel() picks the best level that is compiled in,
// supported by the running CPU / OS and not above the CySokl ceiling. Every level gives the same
// bits.

#include <cysokl/types/Primitives.h> // integers only: the SIMD units include no CySkalyr header

namespace cyvekyr {

enum class SimdLevel : cysokl::u8 {
    Automatic = 0,
    Scalar,
    Sse2,
    Avx2,
    Avx512,
    Neon,
    Sve,
};

[[nodiscard]] const char* toString(SimdLevel level) noexcept;

struct CpuFeatures {
    bool x86 = false;
    bool arm = false;
    bool sse2 = false;
    bool sse41 = false;
    bool avx = false;
    bool avx2 = false;
    bool fma = false;
    bool avx512f = false;
    bool avx512dq = false;
    bool avx512bw = false;
    bool avx512vl = false;
    bool osAvx = false;    ///< OS saves YMM state (XGETBV).
    bool osAvx512 = false; ///< OS saves ZMM/opmask state.
    bool neon = false;
    bool sve = false;
    cysokl::u32 logicalCores = 1;
};

/// Detected once (thread-safe static initialisation).
[[nodiscard]] const CpuFeatures& cpuFeatures() noexcept;

/// True if kernels for `level` were compiled into this build.
[[nodiscard]] bool isSimdLevelCompiled(SimdLevel level) noexcept;

/// True if compiled AND the current CPU/OS can execute it.
[[nodiscard]] bool isSimdLevelSupported(SimdLevel level) noexcept;

/// Resolve `Automatic` (or an unsupported request) to the best executable level.
/// An explicit supported request is returned unchanged; an unsupported one falls back downward.
[[nodiscard]] SimdLevel resolveSimdLevel(SimdLevel requested) noexcept;

/// Number of float lanes processed per kernel iteration at `level`.
[[nodiscard]] cysokl::u32 simdLaneCount(SimdLevel level) noexcept;

namespace simd {

/// Reference kernel used by contract tests to prove dispatch + bit parity:
/// out[i] = (ax[i]-bx[i])^2 + (ay[i]-by[i])^2 + (az[i]-bz[i])^2.
void squaredDistances(SimdLevel level, const float* ax, const float* ay, const float* az, const float* bx,
                      const float* by, const float* bz, float* out, cysokl::u32 count) noexcept;

} // namespace simd

} // namespace cyvekyr
