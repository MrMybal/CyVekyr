#pragma once

// Time-sliced priority queue: every frame, step(budget) hands out slices of the strict budget to
// jobs in (priority, FIFO) order with round-robin inside a priority; a job that cannot finish in
// its slice yields and is re-queued. A job may also ask to wait until the next frame (e.g. its
// tiles are still streaming). Jobs receive their deadline and check the clock themselves, so a
// frame never exceeds the budget by more than one check interval.

#include "cyvekyr/core/JobSystem.h"
#include "cyvekyr/core/Types.h"

#include <chrono>
#include <deque>
#include <map>

namespace cyvekyr {

enum class JobResult : cysokl::u8 {
    Done = 0,  ///< Finished: removed from the queue.
    Yield = 1, ///< More work: may run again this frame if budget remains.
    Wait = 2,  ///< Blocked on external data: skipped until the next step().
};

struct PathQueueStats {
    double lastStepMs = 0.0;
    double maxStepMs = 0.0;
    cysokl::u64 slices = 0;
    cysokl::u64 completed = 0;
    cysokl::u32 queued = 0;
};

class PathQueue {
public:
    using Clock = std::chrono::steady_clock;
    using JobFn = FunctionRef<JobResult(PathRequestId id, Clock::time_point deadline)>;

    void push(PathRequestId id, cysokl::u8 priority);
    void remove(PathRequestId id);
    [[nodiscard]] bool contains(PathRequestId id) const;
    [[nodiscard]] std::size_t size() const noexcept;

    /// Runs jobs until `budgetMs` elapsed or no runnable job remains. `sliceMs` caps one slice.
    void step(double budgetMs, double sliceMs, JobFn job);

    [[nodiscard]] const PathQueueStats& stats() const noexcept { return stats_; }

private:
    std::map<cysokl::u8, std::deque<PathRequestId>> levels_;
    PathQueueStats stats_;
};

} // namespace cyvekyr
