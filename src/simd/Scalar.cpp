// Scalar reference kernels (baseline ISA flags).
#include "simd/SimdKernels.h"

#include <cmath> // std::sqrt only (correctly rounded): the SIMD units include no CySkalyr header

namespace {

using cysokl::u32;

struct V {
    static constexpr u32 W = 1;
    float v;
    static V load(const float* p) { return {*p}; }
    void store(float* p) const { *p = v; }
    static V splat(float x) { return {x}; }
};
inline V operator+(V a, V b) { return {a.v + b.v}; }
inline V operator-(V a, V b) { return {a.v - b.v}; }
inline V operator*(V a, V b) { return {a.v * b.v}; }
inline V operator/(V a, V b) { return {a.v / b.v}; }
using M = bool;
inline M cmpGt(V a, V b) { return a.v > b.v; }
inline M cmpLt(V a, V b) { return a.v < b.v; }
inline M mand(M a, M b) { return a && b; }
inline V select(M m, V a, V b) { return m ? a : b; }
inline V vsqrt(V a) { return {std::sqrt(a.v)}; }

#include "simd/KernelsImpl.inl"

} // namespace

namespace cyvekyr::simd {

const KernelTable& scalarKernels() noexcept {
    static const KernelTable table = makeTable(SimdLevel::Scalar);
    return table;
}

} // namespace cyvekyr::simd
