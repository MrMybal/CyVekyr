// NEON kernels (4 lanes, AArch64 only: needs vdivq_f32 / vsqrtq_f32).
#include "simd/SimdKernels.h"

#include <arm_neon.h>

namespace {

using cyvekyr::u32;

struct V {
    static constexpr u32 W = 4;
    float32x4_t v;
    static V load(const float* p) { return {vld1q_f32(p)}; }
    void store(float* p) const { vst1q_f32(p, v); }
    static V splat(float x) { return {vdupq_n_f32(x)}; }
};
inline V operator+(V a, V b) { return {vaddq_f32(a.v, b.v)}; }
inline V operator-(V a, V b) { return {vsubq_f32(a.v, b.v)}; }
inline V operator*(V a, V b) { return {vmulq_f32(a.v, b.v)}; }
inline V operator/(V a, V b) { return {vdivq_f32(a.v, b.v)}; }
struct M {
    uint32x4_t m;
};
inline M cmpGt(V a, V b) { return {vcgtq_f32(a.v, b.v)}; }
inline M cmpLt(V a, V b) { return {vcltq_f32(a.v, b.v)}; }
inline M mand(M a, M b) { return {vandq_u32(a.m, b.m)}; }
inline V select(M m, V a, V b) { return {vbslq_f32(m.m, a.v, b.v)}; }
inline V vsqrt(V a) { return {vsqrtq_f32(a.v)}; }

#include "simd/KernelsImpl.inl"

} // namespace

namespace cyvekyr::simd {

const KernelTable* neonKernels() noexcept {
    static const KernelTable table = makeTable(SimdLevel::Neon);
    return &table;
}

} // namespace cyvekyr::simd
