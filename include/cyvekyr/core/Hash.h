#pragma once

// Deterministic 64-bit hashing (FNV-1a core + splitmix64 finaliser). Used for stateHash64,
// determinism proofs (1 thread == N threads, SIMD == Scalar) and cache keys.

#include "cyvekyr/core/Types.h"

#include <cstring>
#include <type_traits>

namespace cyvekyr {

inline constexpr cysokl::u64 kFnvOffset64 = 14695981039346656037ull;
inline constexpr cysokl::u64 kFnvPrime64 = 1099511628211ull;

[[nodiscard]] cysokl::u64 fnv1a64(const void* data, std::size_t size, cysokl::u64 seed = kFnvOffset64) noexcept;

[[nodiscard]] constexpr cysokl::u64 mix64(cysokl::u64 x) noexcept {
    x ^= x >> 30;
    x *= 0xBF58476D1CE4E5B9ull;
    x ^= x >> 27;
    x *= 0x94D049BB133111EBull;
    x ^= x >> 31;
    return x;
}

[[nodiscard]] constexpr cysokl::u64 hashCombine(cysokl::u64 a, cysokl::u64 b) noexcept {
    return mix64(a ^ (b + 0x9E3779B97F4A7C15ull + (a << 6) + (a >> 2)));
}

/// Incremental, order-sensitive state hasher (bit-exact on floats).
class StateHasher {
public:
    void addBytes(const void* data, std::size_t size) noexcept { h_ = fnv1a64(data, size, h_); }

    template <typename T>
    void add(const T& v) noexcept {
        static_assert(std::is_trivially_copyable_v<T>, "StateHasher::add requires trivially copyable data");
        addBytes(&v, sizeof(T));
    }
    void addFloat(float f) noexcept {
        cysokl::u32 bits = 0;
        std::memcpy(&bits, &f, sizeof(bits));
        add(bits);
    }
    void addDouble(double d) noexcept {
        cysokl::u64 bits = 0;
        std::memcpy(&bits, &d, sizeof(bits));
        add(bits);
    }
    void addFloats(const float* data, std::size_t count) noexcept { addBytes(data, count * sizeof(float)); }

    [[nodiscard]] cysokl::u64 value() const noexcept { return mix64(h_); }

private:
    cysokl::u64 h_ = kFnvOffset64;
};

} // namespace cyvekyr
