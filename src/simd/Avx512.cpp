// AVX-512 kernels (16 lanes). Compiled with /arch:AVX512 or -mavx512f/dq/bw/vl -mno-fma.
#include "simd/SimdKernels.h"

#include <immintrin.h>

namespace {

using cyvekyr::u32;

struct V {
    static constexpr u32 W = 16;
    __m512 v;
    static V load(const float* p) { return {_mm512_loadu_ps(p)}; }
    void store(float* p) const { _mm512_storeu_ps(p, v); }
    static V splat(float x) { return {_mm512_set1_ps(x)}; }
};
inline V operator+(V a, V b) { return {_mm512_add_ps(a.v, b.v)}; }
inline V operator-(V a, V b) { return {_mm512_sub_ps(a.v, b.v)}; }
inline V operator*(V a, V b) { return {_mm512_mul_ps(a.v, b.v)}; }
inline V operator/(V a, V b) { return {_mm512_div_ps(a.v, b.v)}; }
struct M {
    __mmask16 m;
};
inline M cmpGt(V a, V b) { return {_mm512_cmp_ps_mask(a.v, b.v, _CMP_GT_OQ)}; }
inline M cmpLt(V a, V b) { return {_mm512_cmp_ps_mask(a.v, b.v, _CMP_LT_OQ)}; }
inline M mand(M a, M b) { return {static_cast<__mmask16>(a.m & b.m)}; }
inline V select(M m, V a, V b) { return {_mm512_mask_blend_ps(m.m, b.v, a.v)}; }
inline V vsqrt(V a) { return {_mm512_sqrt_ps(a.v)}; }

#include "simd/KernelsImpl.inl"

} // namespace

namespace cyvekyr::simd {

const KernelTable* avx512Kernels() noexcept {
    static const KernelTable table = makeTable(SimdLevel::Avx512);
    return &table;
}

} // namespace cyvekyr::simd
