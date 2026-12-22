#pragma once

// The resident tiles of a domain whose static geometry has changed since they were built. They stay in use until
// they are built again (TileStreamer, INavDomain::rebuildOutdatedTiles).

#include "cyvekyr/domains/NavDomain.h"
#include "cyvekyr/geometry/NavGeometryProvider.h"

#include <algorithm>
#include <set>
#include <vector>

namespace cyvekyr {

class GeometryChanges {
public:
    explicit GeometryChanges(const INavGeometryProvider& provider) : provider_(provider), seen_(provider.revision()) {}

    [[nodiscard]] bool pending() const { return provider_.revision() != seen_; }

    /// Marks the tiles (map of key to pointer) built before the changes. `regions`: what changed; false when the
    /// provider cannot tell, and every tile is marked. Returns the number of tiles marked.
    template <typename Tiles>
    bool sync(const Tiles& tiles, std::vector<cyskalyr::DAabb>& regions, cysokl::u32& marked) {
        const cysokl::u64 now = provider_.revision();
        const bool known = provider_.changedRegionsSince(seen_, regions);
        seen_ = now;
        everywhere_ = everywhere_ || !known || changed_.size() + regions.size() > kMaxRegions;
        if (everywhere_) changed_.clear();
        else changed_.insert(changed_.end(), regions.begin(), regions.end());
        marked = 0;
        for (const auto& [key, tile] : tiles) {
            if (tile->geometryRevision == now || (known && !meets(regions, tile->geometryRead))) continue;
            marked += outdated_.insert(key).second ? 1u : 0u;
        }
        return known;
    }

    /// A build that started before the last change may already be out of date.
    void committed(const TileBuildData& tile) {
        // Also a tile that was not resident when its geometry changed.
        if (outdated_.erase(tile.key) != 0 || everywhere_ || meets(changed_, tile.geometryRead)) ++replaced_;
        if (tile.geometryRevision >= seen_) return;
        std::vector<cyskalyr::DAabb> regions;
        if (!provider_.changedRegionsSince(tile.geometryRevision, regions) || meets(regions, tile.geometryRead)) outdated_.insert(tile.key);
    }
    void evicted(const TileKey& key) { outdated_.erase(key); }

    void worldChanged() { ++replaced_; }

    /// INavDomain::staticRevision()
    [[nodiscard]] cysokl::u64 replaced() const noexcept { return replaced_; }
    [[nodiscard]] const std::set<TileKey>& outdated() const noexcept { return outdated_; }

private:
    static bool meets(const std::vector<cyskalyr::DAabb>& regions, const cyskalyr::DAabb& box) {
        return std::any_of(regions.begin(), regions.end(), [&](const cyskalyr::DAabb& r) { return cyskalyr::overlaps(r, box); });
    }

    const INavGeometryProvider& provider_;
    cysokl::u64 seen_;
    cysokl::u64 replaced_ = 0;
    std::set<TileKey> outdated_;
    static constexpr std::size_t kMaxRegions = 256;
    std::vector<cyskalyr::DAabb> changed_; ///< every region that changed, unless `everywhere_`
    bool everywhere_ = false;
};

} // namespace cyvekyr
