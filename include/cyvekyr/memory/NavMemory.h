#pragma once

// NavMemoryLayer: what one entity (agent, squad, faction, base map) remembers about the world.
// Ultra compact and shareable:
//  - explored bitset per (domain, level-0 tile): 16 bits (2.5D) or 64 bits (3D) = a few bytes/tile,
//  - remembered obstacle states (ObstacleId -> Open / Blocked / Destroyed, timestamp, confidence),
//  - learned danger / cost weights per memory cell ("under fire", "toxic", "slow").
// A layer flagged allStaticKnown() represents a base map: the full static terrain is known.

#include "cyvekyr/core/JobSystem.h"
#include "cyvekyr/core/Types.h"
#include "cyvekyr/domains/DynamicObstacle.h"

#include <string>
#include <unordered_map>
#include <vector>

namespace cyvekyr {

enum class KnownState : cysokl::u8 { Unknown = 0, Open = 1, Blocked = 2, Destroyed = 3 };

[[nodiscard]] constexpr KnownState toKnownState(ObstacleState s) {
    switch (s) {
    case ObstacleState::Open: return KnownState::Open;
    case ObstacleState::Blocked: return KnownState::Blocked;
    case ObstacleState::Destroyed: return KnownState::Destroyed;
    }
    return KnownState::Unknown;
}

[[nodiscard]] constexpr bool knownStateBlocks(KnownState s) { return s == KnownState::Blocked || s == KnownState::Destroyed; }

struct ObstacleMemory {
    ObstacleId id = kNoObstacle;
    KnownState state = KnownState::Unknown;
    double observedTime = 0.0;
    float confidence = 1.0f;
};

struct DangerMemory {
    LocomotionDomain domain = LocomotionDomain::Ground;
    MemoryCellKey cell{};
    float costMultiplier = 1.0f;
    double observedTime = 0.0;
    float confidence = 1.0f;
};

struct ExploredTile {
    LocomotionDomain domain = LocomotionDomain::Ground;
    TileKey tile{}; ///< level 0
    cysokl::u64 mask = 0;
    double lastObserved = 0.0;
};

class NavMemoryLayer {
public:
    explicit NavMemoryLayer(std::string name = {}) : name_(std::move(name)) {}

    [[nodiscard]] const std::string& name() const noexcept { return name_; }

    // ---- Exploration -------------------------------------------------------------------------
    /// Returns true if the cell was not explored before.
    bool markExplored(LocomotionDomain d, const MemoryCellKey& cell, double time);
    [[nodiscard]] bool isExplored(LocomotionDomain d, const MemoryCellKey& cell) const;
    [[nodiscard]] cysokl::u32 exploredCount(LocomotionDomain d, const TileKey& tile) const;
    [[nodiscard]] cysokl::u64 exploredMask(LocomotionDomain d, const TileKey& tile) const;
    /// Base-map layer: the whole static terrain is known.
    void setAllStaticKnown(bool v);
    [[nodiscard]] bool allStaticKnown() const noexcept { return allStatic_; }
    void forEachExplored(FunctionRef<void(const ExploredTile&)> fn) const;
    [[nodiscard]] std::size_t exploredTileCount() const noexcept { return explored_.size(); }
    void forgetExploration();

    // ---- Obstacles ---------------------------------------------------------------------------
    /// Records an observation; with `newerWins`, an older observation never overrides a newer one, nor a less certain
    /// one another of the same time. Returns true if the memory changed (not when only its time did).
    bool setObstacle(ObstacleId id, KnownState state, double time, float confidence = 1.0f, bool newerWins = true);
    [[nodiscard]] const ObstacleMemory* obstacle(ObstacleId id) const;
    bool forgetObstacle(ObstacleId id);
    [[nodiscard]] const std::vector<ObstacleMemory>& obstacles() const noexcept { return obstacles_; }
    [[nodiscard]] std::vector<ObstacleMemory>& obstaclesMutable() noexcept { return obstacles_; }

    // ---- Danger / learned costs --------------------------------------------------------------
    /// The same rules as setObstacle().
    bool setDanger(LocomotionDomain d, const MemoryCellKey& cell, float costMultiplier, double time, float confidence = 1.0f,
                   bool newerWins = true);
    [[nodiscard]] float danger(LocomotionDomain d, const MemoryCellKey& cell) const;
    [[nodiscard]] const std::vector<DangerMemory>& dangers() const noexcept { return dangers_; }
    [[nodiscard]] std::vector<DangerMemory>& dangersMutable() noexcept { return dangers_; }

    // ---- Bookkeeping -------------------------------------------------------------------------
    [[nodiscard]] cysokl::u64 revision() const noexcept { return revision_; }
    /// Bumped by setDanger() and touch().
    [[nodiscard]] cysokl::u64 dangerRevision() const noexcept { return dangerRevision_; }
    /// To call after a change made through obstaclesMutable() or dangersMutable().
    void touch() noexcept { ++revision_, ++dangerRevision_; }
    /// Approximate memory footprint in bytes.
    [[nodiscard]] std::size_t memoryBytes() const noexcept;

private:
    struct Key {
        cysokl::u8 domain;
        TileKey tile;
        bool operator==(const Key& o) const { return domain == o.domain && tile == o.tile; }
    };
    struct KeyHash {
        std::size_t operator()(const Key& k) const noexcept { return TileKeyHash{}(k.tile) * 3u + k.domain; }
    };
    std::string name_;
    std::unordered_map<Key, ExploredTile, KeyHash> explored_;
    std::vector<ObstacleMemory> obstacles_; ///< sorted by id
    std::vector<DangerMemory> dangers_;
    bool allStatic_ = false;
    cysokl::u64 revision_ = 1;
    cysokl::u64 dangerRevision_ = 1;
};

} // namespace cyvekyr
