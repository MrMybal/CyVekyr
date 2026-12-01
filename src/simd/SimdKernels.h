#pragma once

// Internal SIMD kernel table. Every ISA translation unit (Scalar/Sse2/Avx2/Avx512/Neon.cpp)
// instantiates the same templated kernels (KernelsImpl.inl) with its own vector type inside an
// anonymous namespace (no ODR/COMDAT mixing between ISA flags). Identical operation order in all
// lanes => bit-exact parity with the scalar path under strict IEEE settings.
//
// Buffer contract: every pointer is padded to a multiple of 16 floats (AlignedArray guarantees it)
// and `count` is rounded up by the caller to `kSimdPad`.

#include "cyvekyr/core/Cpu.h"

namespace cyvekyr::simd {

inline constexpr cysokl::u32 kSimdPad = 16;
[[nodiscard]] constexpr cysokl::u32 padCount(cysokl::u32 n) { return (n + kSimdPad - 1) / kSimdPad * kSimdPad; }

/// SoA inputs for the ORCA 2D line kernel (tangent plane coordinates).
struct OrcaLineInputs {
    const float* relPosX; ///< neighbour.pos - agent.pos
    const float* relPosY;
    const float* relVelX; ///< agent.vel - neighbour.vel
    const float* relVelY;
    const float* combinedRadius;
    float velX; ///< agent velocity (tangent plane)
    float velY;
    float invTimeHorizon;
    float invTimeStep;
};

struct OrcaLineOutputs {
    float* pointX;
    float* pointY;
    float* dirX;
    float* dirY;
};

/// SoA inputs for the ORCA 3D plane kernel.
struct OrcaPlaneInputs {
    const float* relPosX;
    const float* relPosY;
    const float* relPosZ;
    const float* relVelX;
    const float* relVelY;
    const float* relVelZ;
    const float* combinedRadius;
    float velX;
    float velY;
    float velZ;
    float invTimeHorizon;
    float invTimeStep;
};

struct OrcaPlaneOutputs {
    float* pointX;
    float* pointY;
    float* pointZ;
    float* normalX;
    float* normalY;
    float* normalZ;
};

struct KernelTable {
    SimdLevel level = SimdLevel::Scalar;
    cysokl::u32 lanes = 1;
    void (*squaredDistances)(const float* ax, const float* ay, const float* az, const float* bx, const float* by,
                             const float* bz, float* out, cysokl::u32 count) = nullptr;
    void (*orcaLines2D)(const OrcaLineInputs& in, const OrcaLineOutputs& out, cysokl::u32 count) = nullptr;
    void (*orcaPlanes3D)(const OrcaPlaneInputs& in, const OrcaPlaneOutputs& out, cysokl::u32 count) = nullptr;
};

const KernelTable& scalarKernels() noexcept;
const KernelTable* sse2Kernels() noexcept;
const KernelTable* avx2Kernels() noexcept;
const KernelTable* avx512Kernels() noexcept;
const KernelTable* neonKernels() noexcept;

/// nullptr if `level` is not compiled in.
const KernelTable* kernelTableIfCompiled(SimdLevel level) noexcept;
/// Table for an already-resolved level (falls back to scalar).
const KernelTable& kernelTable(SimdLevel resolvedLevel) noexcept;

} // namespace cyvekyr::simd
