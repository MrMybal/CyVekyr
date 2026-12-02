// Hash, aligned allocation, frame allocators and job systems.
#include <CyInsightLib/Macros.hpp>

#include "cyvekyr/core/FrameAllocator.h"
#include "cyvekyr/core/Hash.h"
#include "cyvekyr/core/JobSystem.h"
#include "cyvekyr/core/Version.h"

#include <cyskalyr/core/Approx.h>

#include <algorithm>
#include <atomic>
#include <condition_variable>
#include <cstdlib>
#include <mutex>
#include <thread>
#include <vector>

#if defined(_MSC_VER)
#include <malloc.h>
#endif

using cysokl::u8;
using cysokl::u32;
using cysokl::u64;

namespace cyvekyr {

bool libraryFloatEnvironmentIsStrict() noexcept { return cyskalyr::floatEnvironmentIsStrict(); }

// ---------------------------------------------------------------------------------------------
// Hash
// ---------------------------------------------------------------------------------------------
u64 fnv1a64(const void* data, std::size_t size, u64 seed) noexcept {
    const auto* p = static_cast<const u8*>(data);
    u64 h = seed;
    for (std::size_t i = 0; i < size; ++i) {
        h ^= p[i];
        h *= kFnvPrime64;
    }
    return h;
}

// ---------------------------------------------------------------------------------------------
// Aligned allocation
// ---------------------------------------------------------------------------------------------
void* alignedAlloc(std::size_t size, std::size_t alignment) {
    if (size == 0) size = alignment;
#if defined(_MSC_VER)
    void* p = _aligned_malloc(size, alignment);
#else
    // posix_memalign: available on every POSIX target incl. Android < API 28 (no aligned_alloc).
    const std::size_t rounded = (size + alignment - 1) / alignment * alignment;
    void* p = nullptr;
    if (posix_memalign(&p, alignment < sizeof(void*) ? sizeof(void*) : alignment, rounded) != 0) p = nullptr;
#endif
    if (!p) throw std::bad_alloc();
    return p;
}

void alignedFree(void* ptr) noexcept {
    if (!ptr) return;
#if defined(_MSC_VER)
    _aligned_free(ptr);
#else
    std::free(ptr);
#endif
}

// ---------------------------------------------------------------------------------------------
// FrameAllocator
// ---------------------------------------------------------------------------------------------
FrameAllocator::FrameAllocator(std::size_t capacityBytes) {
    if (capacityBytes > 0) {
        base_ = static_cast<u8*>(alignedAlloc(capacityBytes, kCacheLineSize));
        capacity_ = capacityBytes;
    }
}

FrameAllocator::~FrameAllocator() { alignedFree(base_); }

FrameAllocator::FrameAllocator(FrameAllocator&& o) noexcept
    : base_(o.base_), capacity_(o.capacity_), offset_(o.offset_), highWater_(o.highWater_) {
    o.base_ = nullptr;
    o.capacity_ = o.offset_ = o.highWater_ = 0;
}

FrameAllocator& FrameAllocator::operator=(FrameAllocator&& o) noexcept {
    if (this != &o) {
        alignedFree(base_);
        base_ = o.base_;
        capacity_ = o.capacity_;
        offset_ = o.offset_;
        highWater_ = o.highWater_;
        o.base_ = nullptr;
        o.capacity_ = o.offset_ = o.highWater_ = 0;
    }
    return *this;
}

void* FrameAllocator::allocate(std::size_t bytes, std::size_t alignment) noexcept {
    if (!base_ || alignment == 0) return nullptr;
    const std::uintptr_t start = reinterpret_cast<std::uintptr_t>(base_) + offset_;
    const std::uintptr_t aligned = (start + alignment - 1) & ~(static_cast<std::uintptr_t>(alignment) - 1);
    const std::size_t newOffset = static_cast<std::size_t>(aligned - reinterpret_cast<std::uintptr_t>(base_)) + bytes;
    if (newOffset > capacity_) return nullptr;
    offset_ = newOffset;
    highWater_ = std::max(highWater_, offset_);
    return reinterpret_cast<void*>(aligned);
}

ThreadFrameAllocators::ThreadFrameAllocators(u32 workers, std::size_t bytesPerWorker) { init(workers, bytesPerWorker); }

void ThreadFrameAllocators::init(u32 workers, std::size_t bytesPerWorker) {
    allocators_.clear();
    allocators_.reserve(workers);
    for (u32 i = 0; i < workers; ++i) allocators_.emplace_back(bytesPerWorker);
}

void ThreadFrameAllocators::resetAll() noexcept {
    for (auto& a : allocators_) a.reset();
}

// ---------------------------------------------------------------------------------------------
// Job systems
// ---------------------------------------------------------------------------------------------
void SerialJobSystem::parallelFor(u32 count, u32 grain, ParallelForFn fn) {
    if (count == 0) return;
    const u32 g = grain == 0 ? count : grain;
    for (u32 b = 0; b < count; b += g) fn(b, std::min(count, b + g), 0);
}

IJobSystem& defaultSerialJobSystem() noexcept {
    static SerialJobSystem serial;
    return serial;
}

struct WorkStealingJobSystem::Impl {
    struct alignas(64) Range {
        std::atomic<u32> next{0};
        u32 end = 0;
    };

    u32 workers = 1;
    std::vector<std::thread> threads;
    std::unique_ptr<Range[]> ranges;
    std::mutex mutex;
    std::condition_variable cv;
    u64 generation = 0;
    bool quit = false;
    std::atomic<u32> finished{0};

    // Current job (valid while a parallelFor is in flight).
    const ParallelForFn* fn = nullptr;
    u32 grain = 1;

    void runWorker(u32 w) {
        CYI_SCOPE("CyVekyr.Jobs.worker");
        auto drain = [&](u32 victim) {
            Range& r = ranges[victim];
            for (;;) {
                const u32 b = r.next.fetch_add(grain, std::memory_order_relaxed);
                if (b >= r.end) break;
                const u32 e = std::min(r.end, b + grain);
                (*fn)(b, e, w);
            }
        };
        drain(w);
        for (u32 k = 1; k < workers; ++k) drain((w + k) % workers); // steal
    }

    void threadMain(u32 w) {
        CYI_THREAD_NAME("CyVekyr.JobWorker");
        u64 seen = 0;
        for (;;) {
            {
                std::unique_lock<std::mutex> lock(mutex);
                cv.wait(lock, [&] { return quit || generation != seen; });
                if (quit) return;
                seen = generation;
            }
            runWorker(w);
            finished.fetch_add(1, std::memory_order_acq_rel);
        }
    }
};

WorkStealingJobSystem::WorkStealingJobSystem(u32 threadCount) : impl_(std::make_unique<Impl>()) {
    u32 n = threadCount;
    if (n == 0) {
        const unsigned hw = std::thread::hardware_concurrency();
        n = hw == 0 ? 1u : hw;
    }
    impl_->workers = n;
    impl_->ranges = std::make_unique<Impl::Range[]>(n);
    impl_->threads.reserve(n > 0 ? n - 1 : 0);
    for (u32 w = 1; w < n; ++w) {
        impl_->threads.emplace_back([this, w] { impl_->threadMain(w); });
    }
}

WorkStealingJobSystem::~WorkStealingJobSystem() {
    {
        std::lock_guard<std::mutex> lock(impl_->mutex);
        impl_->quit = true;
    }
    impl_->cv.notify_all();
    for (auto& t : impl_->threads) t.join();
}

u32 WorkStealingJobSystem::workerCount() const noexcept { return impl_->workers; }

void WorkStealingJobSystem::parallelFor(u32 count, u32 grain, ParallelForFn fn) {
    CYI_SCOPE("CyVekyr.WorkStealingJobSystem.parallelFor");

    if (count == 0) return;
    const u32 g = grain == 0 ? 1u : grain;
    Impl& s = *impl_;
    if (s.workers == 1 || count <= g) {
        for (u32 b = 0; b < count; b += g) fn(b, std::min(count, b + g), 0);
        return;
    }
    const u32 per = (count + s.workers - 1) / s.workers;
    for (u32 w = 0; w < s.workers; ++w) {
        const u32 b = std::min(count, w * per);
        s.ranges[w].next.store(b, std::memory_order_relaxed);
        s.ranges[w].end = std::min(count, b + per);
    }
    s.fn = &fn;
    s.grain = g;
    s.finished.store(0, std::memory_order_relaxed);
    {
        std::lock_guard<std::mutex> lock(s.mutex);
        ++s.generation;
    }
    s.cv.notify_all();
    s.runWorker(0);
    // Wait until every helper observed and drained this generation.
    while (s.finished.load(std::memory_order_acquire) != s.workers - 1) {
        std::this_thread::yield();
    }
    s.fn = nullptr;
}

} // namespace cyvekyr
