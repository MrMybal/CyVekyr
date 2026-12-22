#pragma once

// When did the data of a tile last change? One entry per place (TileKey, level ignored): the domain revision()
// of its last commit, re-cut or eviction. Lets sliced searches and agents notice that the node ids they hold
// belong to an older version of the tile.

#include "cyvekyr/core/Types.h"

#include <algorithm>
#include <deque>
#include <unordered_map>
#include <vector>

namespace cyvekyr {

inline void sortUnique(std::vector<TileKey>& keys) {
    std::sort(keys.begin(), keys.end());
    keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
}

class TileRevisions {
public:
    void changed(const TileKey& key, cysokl::u64 revision) {
        map_[key.withLevel(0)] = revision;
        touched(key, revision);
    }

    /// The edges of a place changed, not its nodes (an off-mesh link was added).
    void touched(const TileKey& key, cysokl::u64 revision) {
        log_.push_back({key.withLevel(0), revision});
        if (log_.size() <= kMaxLog) return;
        logStart_ = std::max(logStart_, log_.front().revision);
        log_.pop_front();
    }

    /// Anything may have changed.
    void everything(cysokl::u64 revision) {
        log_.clear();
        logStart_ = revision;
    }

    /// Appends the places changed or touched after `revision`, maybe several times. False when that is too long ago.
    [[nodiscard]] bool since(cysokl::u64 revision, std::vector<TileKey>& out) const {
        if (revision < logStart_) return false;
        for (auto it = log_.rbegin(); it != log_.rend() && it->revision > revision; ++it) out.push_back(it->place);
        return true;
    }

    /// An evicted place is remembered for a while: the map must not grow with the world already visited.
    void evicted(const TileKey& key, cysokl::u64 revision) {
        changed(key, revision);
        gone_.push_back({key.withLevel(0), revision});
        if (gone_.size() <= kMaxEvicted) return;
        const Gone oldest = gone_.front();
        gone_.pop_front();
        const auto it = map_.find(oldest.place);
        if (it == map_.end() || it->second != oldest.revision) return; // built again since
        map_.erase(it);
        forgotten_ = std::max(forgotten_, oldest.revision);
    }

    /// Revision of the last change; for a place without data, a bound that never misses a change.
    [[nodiscard]] cysokl::u64 last(const TileKey& key) const {
        const auto it = map_.find(key.withLevel(0));
        return it == map_.end() ? forgotten_ : it->second;
    }

private:
    struct Gone {
        TileKey place;
        cysokl::u64 revision;
    };
    static constexpr std::size_t kMaxEvicted = 4096;
    static constexpr std::size_t kMaxLog = 4096;
    std::unordered_map<TileKey, cysokl::u64, TileKeyHash> map_;
    std::deque<Gone> gone_;
    std::deque<Gone> log_;            ///< latest changes, oldest first
    cysokl::u64 logStart_ = 0;        ///< the log is complete after this revision
    cysokl::u64 forgotten_ = 0;
};

} // namespace cyvekyr
