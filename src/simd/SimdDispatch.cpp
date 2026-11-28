// Runtime dispatch table selection. CYVEKYR_HAS_* are set per build by cmake/SimdTargets.cmake.
#include "simd/SimdKernels.h"

#ifndef CYVEKYR_HAS_SSE2
#define CYVEKYR_HAS_SSE2 0
#endif
#ifndef CYVEKYR_HAS_AVX2
#define CYVEKYR_HAS_AVX2 0
#endif
#ifndef CYVEKYR_HAS_AVX512
#define CYVEKYR_HAS_AVX512 0
#endif
#ifndef CYVEKYR_HAS_NEON
#define CYVEKYR_HAS_NEON 0
#endif

namespace cyvekyr::simd {

#if !CYVEKYR_HAS_SSE2
const KernelTable* sse2Kernels() noexcept { return nullptr; }
#endif
#if !CYVEKYR_HAS_AVX2
const KernelTable* avx2Kernels() noexcept { return nullptr; }
#endif
#if !CYVEKYR_HAS_AVX512
const KernelTable* avx512Kernels() noexcept { return nullptr; }
#endif
#if !CYVEKYR_HAS_NEON
const KernelTable* neonKernels() noexcept { return nullptr; }
#endif

const KernelTable* kernelTableIfCompiled(SimdLevel level) noexcept {
    switch (level) {
    case SimdLevel::Automatic:
    case SimdLevel::Scalar: return &scalarKernels();
    case SimdLevel::Sse2: return sse2Kernels();
    case SimdLevel::Avx2: return avx2Kernels();
    case SimdLevel::Avx512: return avx512Kernels();
    case SimdLevel::Neon: return neonKernels();
    case SimdLevel::Sve: return nullptr; // Reserved slot: SVE CPUs run the NEON kernels.
    }
    return nullptr;
}

const KernelTable& kernelTable(SimdLevel resolvedLevel) noexcept {
    const KernelTable* t = kernelTableIfCompiled(resolvedLevel);
    return t ? *t : scalarKernels();
}

} // namespace cyvekyr::simd
