// AVX2 kernels (8 lanes). Compiled with /arch:AVX2 or -mavx2 -mno-fma (no contraction).
#include "simd/SimdKernels.h"

#include <immintrin.h>

namespace {

using cyvekyr::u32;

struct V {
    static constexpr u32 W = 8;
    __m256 v;
    static V load(const float* p) { return {_mm256_loadu_ps(p)}; }
    void store(float* p) const { _mm256_storeu_ps(p, v); }
    static V splat(float x) { return {_mm256_set1_ps(x)}; }
};
inline V operator+(V a, V b) { return {_mm256_add_ps(a.v, b.v)}; }
inline V operator-(V a, V b) { return {_mm256_sub_ps(a.v, b.v)}; }
inline V operator*(V a, V b) { return {_mm256_mul_ps(a.v, b.v)}; }
inline V operator/(V a, V b) { return {_mm256_div_ps(a.v, b.v)}; }
struct M {
    __m256 m;
};
inline M cmpGt(V a, V b) { return {_mm256_cmp_ps(a.v, b.v, _CMP_GT_OQ)}; }
inline M cmpLt(V a, V b) { return {_mm256_cmp_ps(a.v, b.v, _CMP_LT_OQ)}; }
inline M mand(M a, M b) { return {_mm256_and_ps(a.m, b.m)}; }
inline V select(M m, V a, V b) { return {_mm256_blendv_ps(b.v, a.v, m.m)}; }
inline V vsqrt(V a) { return {_mm256_sqrt_ps(a.v)}; }

#include "simd/KernelsImpl.inl"

} // namespace

namespace cyvekyr::simd {

const KernelTable* avx2Kernels() noexcept {
    static const KernelTable table = makeTable(SimdLevel::Avx2);
    return &table;
}

} // namespace cyvekyr::simd
