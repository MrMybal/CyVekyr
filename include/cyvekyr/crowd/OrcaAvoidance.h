#pragma once

// ORCA / RVO2 reciprocal collision avoidance.
//  - 2D: ground agents (gravity tangent plane) and Surface agents (face tangent plane: neighbour
//    positions / velocities are projected in the local tangent basis of the agent's normal).
//  - 3D: flyers (spherical velocity obstacles, RVO2-3D linear programs).
// Line / plane construction runs in SIMD kernels (Scalar / SSE2 / AVX2 / AVX-512 / NEON, runtime
// dispatch, bit-identical to scalar); the small linear programs run scalar.

#include "cyvekyr/core/Cpu.h"
#include "cyvekyr/core/Types.h"

namespace cyvekyr {

struct OrcaLine {
    cyskalyr::Vec2 point;
    cyskalyr::Vec2 direction;
};

struct OrcaPlane {
    cyskalyr::Vec3 point;
    cyskalyr::Vec3 normal;
};

inline constexpr cysokl::u32 kMaxOrcaNeighbors = 32;

/// RVO2 2D: velocity closest to `pref` satisfying the lines within the max-speed disc.
/// `scratch` must hold at least `count` lines.
[[nodiscard]] cyskalyr::Vec2 solveOrca2D(const OrcaLine* lines, cysokl::u32 count, float maxSpeed, const cyskalyr::Vec2& pref, OrcaLine* scratch);

/// RVO2-3D: velocity closest to `pref` satisfying the planes within the max-speed sphere.
[[nodiscard]] cyskalyr::Vec3 solveOrca3D(const OrcaPlane* planes, cysokl::u32 count, float maxSpeed, const cyskalyr::Vec3& pref, OrcaPlane* scratch);

/// Neighbour batch in SoA (padded to 16): positions relative to the agent, velocities absolute.
struct OrcaNeighborBatch {
    float* relPosX;
    float* relPosY;
    float* relPosZ;
    float* relVelX; ///< agent.vel - neighbour.vel
    float* relVelY;
    float* relVelZ;
    float* combinedRadius;
    float* outA[6]; ///< kernel outputs
    cysokl::u32 count = 0;
};

/// Builds ORCA lines for a 2D batch (x/y of relPos/relVel used) via the dispatched kernel.
void buildOrcaLines(SimdLevel level, const OrcaNeighborBatch& batch, const cyskalyr::Vec2& vel, float timeHorizon, float timeStep,
                    OrcaLine* outLines);
/// Builds ORCA planes for a 3D batch via the dispatched kernel.
void buildOrcaPlanes(SimdLevel level, const OrcaNeighborBatch& batch, const cyskalyr::Vec3& vel, float timeHorizon, float timeStep,
                     OrcaPlane* outPlanes);

} // namespace cyvekyr
