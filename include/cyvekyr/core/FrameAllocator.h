#pragma once

// 64-byte aligned storage (SoA friendly) and linear per-frame / per-thread allocators.
// Nothing here allocates after construction / reserve(): hot loops stay allocation free.

#include "cyvekyr/core/Types.h"

#include <cstring>
#include <new>
#include <type_traits>
#include <utility>
#include <vector>

namespace cyvekyr {

inline constexpr std::size_t kCacheLineSize = 64;

[[nodiscard]] void* alignedAlloc(std::size_t size, std::size_t alignment);
void alignedFree(void* ptr) noexcept;

/// Fixed-capacity, 64B-aligned array for trivially copyable element types.
template <typename T>
class AlignedArray {
    static_assert(std::is_trivially_copyable_v<T>, "AlignedArray stores trivially copyable data only");

public:
    AlignedArray() = default;
    explicit AlignedArray(std::size_t capacity) { reserve(capacity); }
    ~AlignedArray() { alignedFree(data_); }
    AlignedArray(const AlignedArray&) = delete;
    AlignedArray& operator=(const AlignedArray&) = delete;
    AlignedArray(AlignedArray&& o) noexcept { swap(o); }
    AlignedArray& operator=(AlignedArray&& o) noexcept {
        if (this != &o) {
            alignedFree(data_);
            data_ = nullptr;
            size_ = capacity_ = 0;
            swap(o);
        }
        return *this;
    }

    /// Allocates (only call outside hot loops). Contents are zero-initialised.
    void reserve(std::size_t capacity) {
        if (capacity <= capacity_) return;
        // Round byte size up to a full cache line so SIMD tails never touch foreign memory.
        const std::size_t bytes = ((capacity * sizeof(T) + kCacheLineSize - 1) / kCacheLineSize) * kCacheLineSize;
        T* n = static_cast<T*>(alignedAlloc(bytes, kCacheLineSize));
        std::memset(static_cast<void*>(n), 0, bytes);
        if (data_) {
            std::memcpy(static_cast<void*>(n), data_, size_ * sizeof(T));
            alignedFree(data_);
        }
        data_ = n;
        capacity_ = bytes / sizeof(T);
    }
    /// Never allocates; asserts capacity in debug builds via return value.
    bool resize(std::size_t n) noexcept {
        if (n > capacity_) return false;
        size_ = n;
        return true;
    }
    void fill(const T& v) noexcept {
        for (std::size_t i = 0; i < size_; ++i) data_[i] = v;
    }
    [[nodiscard]] T* data() noexcept { return data_; }
    [[nodiscard]] const T* data() const noexcept { return data_; }
    [[nodiscard]] std::size_t size() const noexcept { return size_; }
    [[nodiscard]] std::size_t capacity() const noexcept { return capacity_; }
    [[nodiscard]] T& operator[](std::size_t i) noexcept { return data_[i]; }
    [[nodiscard]] const T& operator[](std::size_t i) const noexcept { return data_[i]; }
    [[nodiscard]] T* begin() noexcept { return data_; }
    [[nodiscard]] T* end() noexcept { return data_ + size_; }
    [[nodiscard]] const T* begin() const noexcept { return data_; }
    [[nodiscard]] const T* end() const noexcept { return data_ + size_; }

private:
    void swap(AlignedArray& o) noexcept {
        std::swap(data_, o.data_);
        std::swap(size_, o.size_);
        std::swap(capacity_, o.capacity_);
    }
    T* data_ = nullptr;
    std::size_t size_ = 0;
    std::size_t capacity_ = 0;
};

/// Linear bump allocator. reset() frees everything at once; allocate() never calls the heap.
class FrameAllocator {
public:
    using Marker = std::size_t;

    FrameAllocator() = default;
    explicit FrameAllocator(std::size_t capacityBytes);
    ~FrameAllocator();
    FrameAllocator(const FrameAllocator&) = delete;
    FrameAllocator& operator=(const FrameAllocator&) = delete;
    FrameAllocator(FrameAllocator&& o) noexcept;
    FrameAllocator& operator=(FrameAllocator&& o) noexcept;

    /// Returns nullptr when exhausted (never throws, never touches the heap).
    [[nodiscard]] void* allocate(std::size_t bytes, std::size_t alignment = 16) noexcept;

    template <typename T>
    [[nodiscard]] T* allocateArray(std::size_t count) noexcept {
        static_assert(std::is_trivially_destructible_v<T>, "FrameAllocator holds trivially destructible data");
        void* p = allocate(count * sizeof(T), alignof(T) > 16 ? alignof(T) : 16);
        return static_cast<T*>(p);
    }

    void reset() noexcept { offset_ = 0; }
    [[nodiscard]] Marker mark() const noexcept { return offset_; }
    void rewind(Marker m) noexcept { offset_ = m <= offset_ ? m : offset_; }

    [[nodiscard]] std::size_t used() const noexcept { return offset_; }
    [[nodiscard]] std::size_t capacity() const noexcept { return capacity_; }
    [[nodiscard]] std::size_t highWater() const noexcept { return highWater_; }

private:
    cysokl::u8* base_ = nullptr;
    std::size_t capacity_ = 0;
    std::size_t offset_ = 0;
    std::size_t highWater_ = 0;
};

/// One FrameAllocator per job-system worker.
class ThreadFrameAllocators {
public:
    ThreadFrameAllocators() = default;
    ThreadFrameAllocators(cysokl::u32 workers, std::size_t bytesPerWorker);
    void init(cysokl::u32 workers, std::size_t bytesPerWorker);
    [[nodiscard]] FrameAllocator& forWorker(cysokl::u32 worker) noexcept { return allocators_[worker]; }
    [[nodiscard]] cysokl::u32 workerCount() const noexcept { return static_cast<cysokl::u32>(allocators_.size()); }
    void resetAll() noexcept;

private:
    std::vector<FrameAllocator> allocators_;
};

} // namespace cyvekyr
