#pragma once

// Injectable job system. parallelFor() never allocates: the callable is passed by reference
// (FunctionRef) and worker ranges are preallocated. Results must not depend on which worker
// processes a chunk (CyVekyr guarantees stateHash64(1 thread) == stateHash64(N threads)).

#include "cyvekyr/core/Types.h"

#include <memory>
#include <type_traits>
#include <utility>

namespace cyvekyr {

template <typename Signature>
class FunctionRef;

/// Non-owning, non-allocating reference to a callable.
template <typename R, typename... Args>
class FunctionRef<R(Args...)> {
public:
    template <typename F, typename = std::enable_if_t<!std::is_same_v<std::decay_t<F>, FunctionRef>>>
    FunctionRef(F&& f) noexcept // NOLINT(google-explicit-constructor)
        : obj_(const_cast<void*>(static_cast<const void*>(&f))),
          call_([](void* o, Args... a) -> R { return (*static_cast<std::remove_reference_t<F>*>(o))(std::forward<Args>(a)...); }) {}

    R operator()(Args... a) const { return call_(obj_, std::forward<Args>(a)...); }

private:
    void* obj_ = nullptr;
    R (*call_)(void*, Args...) = nullptr;
};

using ParallelForFn = FunctionRef<void(cysokl::u32 begin, cysokl::u32 end, cysokl::u32 workerIndex)>;

class IJobSystem {
public:
    virtual ~IJobSystem() = default;
    /// Number of workers including the calling thread (worker index 0).
    [[nodiscard]] virtual cysokl::u32 workerCount() const noexcept = 0;
    /// Runs fn over [0, count) in chunks of `grain`; blocks until all chunks completed.
    virtual void parallelFor(cysokl::u32 count, cysokl::u32 grain, ParallelForFn fn) = 0;
};

/// Runs everything on the calling thread.
class SerialJobSystem final : public IJobSystem {
public:
    [[nodiscard]] cysokl::u32 workerCount() const noexcept override { return 1; }
    void parallelFor(cysokl::u32 count, cysokl::u32 grain, ParallelForFn fn) override;
};

/// Persistent thread pool. Each parallelFor splits the range into one contiguous slice per worker;
/// a worker that drains its slice steals chunks from the others (atomic fetch_add on their cursor).
class WorkStealingJobSystem final : public IJobSystem {
public:
    /// threadCount = total workers including the caller (0 => hardware concurrency).
    explicit WorkStealingJobSystem(cysokl::u32 threadCount = 0);
    ~WorkStealingJobSystem() override;
    WorkStealingJobSystem(const WorkStealingJobSystem&) = delete;
    WorkStealingJobSystem& operator=(const WorkStealingJobSystem&) = delete;

    [[nodiscard]] cysokl::u32 workerCount() const noexcept override;
    void parallelFor(cysokl::u32 count, cysokl::u32 grain, ParallelForFn fn) override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

/// Process-wide serial fallback used when no job system is injected.
[[nodiscard]] IJobSystem& defaultSerialJobSystem() noexcept;

} // namespace cyvekyr
