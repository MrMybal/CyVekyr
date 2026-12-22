#pragma once

// TileStreamer: on-demand generation / rebuild / eviction of tiles for every registered domain.
//
//  Async mode (default): background worker threads run INavDomain::buildTile (pure, thread-safe);
//  finished tiles are committed on the owning thread in update(), in canonical order, under a
//  commit budget. The game thread never waits for a build.
//  Deterministic mode: update() builds a fixed number of tiles per call through the injected
//  IJobSystem (parallel) and commits them in canonical order: identical results for any thread
//  count, useful for lockstep / replays / tests.

#include "cyvekyr/core/JobSystem.h"
#include "cyvekyr/streaming/NavInvoker.h"

#include <memory>
#include <vector>

namespace cyvekyr {

struct TileStreamerConfig {
    bool deterministic = false;
    cysokl::u32 workerThreads = 1;          ///< Async mode background builders.
    cysokl::u32 maxInFlight = 16;           ///< Async: queued + building.
    cysokl::u32 maxBuildsPerUpdate = 8;     ///< Deterministic mode.
    cysokl::u32 maxCommitsPerUpdate = 16;
    double commitBudgetMs = 2.0;    ///< Owning-thread time budget for commits per update.
    double evictAfterSeconds = 8.0; ///< Unrequested tiles older than this are evicted.
    cysokl::u32 maxEvictionsPerUpdate = 32;
};

struct TileStreamerStats {
    cysokl::u64 built = 0;
    cysokl::u64 committed = 0;
    cysokl::u64 evicted = 0;
    cysokl::u32 pending = 0;  ///< Wanted or to build again, but not in flight.
    cysokl::u32 inFlight = 0;
    cysokl::u32 wanted = 0;
    double lastCommitMs = 0.0;
    double maxBuildMs = 0.0;
};

class TileStreamer {
public:
    explicit TileStreamer(const TileStreamerConfig& config = {}, IJobSystem* jobs = nullptr);
    ~TileStreamer();
    TileStreamer(const TileStreamer&) = delete;
    TileStreamer& operator=(const TileStreamer&) = delete;

    void addDomain(INavDomain* domain);

    cysokl::u32 addInvoker(const NavInvokerDesc& desc);
    void updateInvoker(cysokl::u32 id, const cyskalyr::DVec3& position, const cyskalyr::DVec3& velocity);
    void setInvokerDesc(cysokl::u32 id, const NavInvokerDesc& desc);
    void removeInvoker(cysokl::u32 id);
    [[nodiscard]] const NavInvoker* invoker(cysokl::u32 id) const;

    /// Explicit requests (path refinement windows, flow fields...). Kept alive for ttlSeconds.
    void requestTiles(LocomotionDomain domain, const std::vector<TileKey>& keys, float priority, double ttlSeconds = 2.0);

    /// Advances time, schedules builds, commits finished tiles, evicts stale tiles. Builds again the resident tiles
    /// whose static geometry has changed, streamed or not (INavGeometryProvider::revision()).
    void update(double dt);
    /// Blocks until every wanted tile is built and committed (tools / tests).
    void flush(double maxSeconds = 30.0);
    /// Blocks until no worker reads the geometry any more: call it before the geometry changes. Builds that have not
    /// started are given up; update() schedules them again, as well as the tiles that the change concerns.
    void waitForBuilds();

    [[nodiscard]] const TileStreamerStats& stats() const noexcept;
    /// Current wanted set (sorted by priority), for debugging and tests.
    [[nodiscard]] const std::vector<TileRequest>& wanted() const noexcept;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace cyvekyr
