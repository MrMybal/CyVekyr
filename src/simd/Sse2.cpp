// SSE2 kernels (4 lanes).
#include "simd/SimdKernels.h"

#include <emmintrin.h>

namespace {

using cyvekyr::u32;

struct V {
    static constexpr u32 W = 4;
    __m128 v;
    static V load(const float* p) { return {_mm_loadu_ps(p)}; }
    void store(float* p) const { _mm_storeu_ps(p, v); }
    static V splat(float x) { return {_mm_set1_ps(x)}; }
};
inline V operator+(V a, V b) { return {_mm_add_ps(a.v, b.v)}; }
inline V operator-(V a, V b) { return {_mm_sub_ps(a.v, b.v)}; }
inline V operator*(V a, V b) { return {_mm_mul_ps(a.v, b.v)}; }
inline V operator/(V a, V b) { return {_mm_div_ps(a.v, b.v)}; }
struct M {
    __m128 m;
};
inline M cmpGt(V a, V b) { return {_mm_cmpgt_ps(a.v, b.v)}; }
inline M cmpLt(V a, V b) { return {_mm_cmplt_ps(a.v, b.v)}; }
inline M mand(M a, M b) { return {_mm_and_ps(a.m, b.m)}; }
inline V select(M m, V a, V b) { return {_mm_or_ps(_mm_and_ps(m.m, a.v), _mm_andnot_ps(m.m, b.v))}; }
inline V vsqrt(V a) { return {_mm_sqrt_ps(a.v)}; }

#include "simd/KernelsImpl.inl"

} // namespace

namespace cyvekyr::simd {

const KernelTable* sse2Kernels() noexcept {
    static const KernelTable table = makeTable(SimdLevel::Sse2);
    return &table;
}

} // namespace cyvekyr::simd
