#pragma once

// Macro nodes and edges of a domain, numbered, read once and kept until the domain says that their place may have
// changed (INavDomain::changedPlacesSince). Reading an edge walks over the polygons of a tile; a flow field or the
// components of a world with thousands of tiles need them all, whenever one crate moves.

#include "cyvekyr/domains/NavDomain.h"

#include <algorithm>
#include <unordered_map>
#include <utility>
#include <vector>

namespace cyvekyr {

class MacroEdgeCache {
public:
    static constexpr cysokl::u32 kNone = 0xFFFFFFFFu;

    struct Edge {
        cysokl::u32 to = kNone; ///< index of a node
        float cost = 0.0f;
        ObstacleId obstacle = kNoObstacle;
        cysokl::u8 flags = 0;
    };
    struct Node {
        cyskalyr::DVec3 position{};
        ObstacleId obstacle = kNoObstacle;
        cysokl::u32 place = kNone;                  ///< index in places(), kNone for a number that is not in use
        cysokl::u32 begin = 0, middle = 0, end = 0; ///< edges that lead to it, then edges that leave it: edge(k)
        bool exists = false;
    };
    struct Place {
        TileKey key{}; ///< with the finest level built here
        cysokl::u32 first = 0, count = 0, capacity = 0; ///< its nodes, by island; a single one when it is not built
        bool built = false;
        bool read = false;
    };

    /// `everyBuiltPlace`: sync() reads all of them. Otherwise a place is read when node() asks for it.
    MacroEdgeCache(const INavDomain& domain, bool everyBuiltPlace) : domain_(domain), everyBuiltPlace_(everyBuiltPlace) {}

    /// Reads again the places that may have changed. Call it before anything else once the domain may have changed.
    void sync() {
        const cysokl::u64 now = domain_.revision();
        if (started_ && now == seen_) return;
        std::vector<TileKey> changed;
        if (!started_ || !domain_.changedPlacesSince(seen_, changed)) {
            changed.clear();
            for (const Place& p : places_) changed.push_back(p.key.withLevel(0));
            if (everyBuiltPlace_) {
                const std::size_t n = changed.size();
                domain_.builtTiles(changed);
                for (std::size_t i = n; i < changed.size(); ++i) changed[i] = changed[i].withLevel(0);
            }
            std::sort(changed.begin(), changed.end());
            changed.erase(std::unique(changed.begin(), changed.end()), changed.end());
        }
        started_ = true;
        seen_ = now;
        // The numbers of the nodes first: the edges refer to them.
        std::vector<cysokl::u32> again;
        for (const TileKey& k : changed) {
            const auto it = byKey_.find(k);
            if (it == byKey_.end()) {
                if (everyBuiltPlace_ && domain_.bestBuiltLevel(k) != 0xFF) again.push_back(reserve(k));
                continue;
            }
            renumber(places_[it->second]);
            if (places_[it->second].read || (everyBuiltPlace_ && places_[it->second].built)) again.push_back(it->second);
        }
        for (const cysokl::u32 p : again) read(p);
        compact();
    }

    /// Number of a node, kNone when its place was never met or has no such island. Thread-safe between two sync().
    [[nodiscard]] cysokl::u32 index(const MacroNodeId& n) const {
        const auto it = byKey_.find(n.tile.withLevel(0));
        return it == byKey_.end() ? kNone : inPlace(places_[it->second], n);
    }
    /// The same, for a place that may be new.
    [[nodiscard]] cysokl::u32 find(const MacroNodeId& n) { return inPlace(places_[placeOf(n.tile.withLevel(0))], n); }
    /// Place (level 0 key) in places(), kNone when it was never met.
    [[nodiscard]] cysokl::u32 placeIndex(const TileKey& place) const {
        const auto it = byKey_.find(place);
        return it == byKey_.end() ? kNone : it->second;
    }

    /// A copy: the next call may move the nodes, and the edges.
    [[nodiscard]] Node node(cysokl::u32 i) {
        const cysokl::u32 p = nodes_[i].place;
        if (p != kNone && !places_[p].read) read(p);
        return nodes_[i];
    }
    [[nodiscard]] const Edge& edge(cysokl::u32 k) const { return edges_[k]; }
    [[nodiscard]] MacroNodeId id(cysokl::u32 i) const {
        const Place& p = places_[nodes_[i].place];
        return MacroNodeId{p.key, p.built ? i - p.first : kUnknownIsland};
    }
    [[nodiscard]] cysokl::u32 placeOfNode(cysokl::u32 i) const { return nodes_[i].place; }
    [[nodiscard]] cysokl::u32 nodeCount() const noexcept { return static_cast<cysokl::u32>(nodes_.size()); }
    [[nodiscard]] const std::vector<Place>& places() const noexcept { return places_; }

    /// Bumped when nodes, the ends or the obstacles of edges change.
    [[nodiscard]] cysokl::u64 structure() const noexcept { return structure_; }
    /// Bumped when anything changes, positions and costs included.
    [[nodiscard]] cysokl::u64 content() const noexcept { return content_; }
    /// Bumped when all the nodes got new numbers: moved() gives them for the numbers before (kNone: not in use).
    [[nodiscard]] cysokl::u64 numbering() const noexcept { return numbering_; }
    [[nodiscard]] const std::vector<cysokl::u32>& moved() const noexcept { return moved_; }
    /// Numbers given up since then, in the order they were: first and count.
    [[nodiscard]] const std::vector<std::pair<cysokl::u32, cysokl::u32>>& givenUp() const noexcept { return givenUp_; }

private:
    [[nodiscard]] static cysokl::u32 inPlace(const Place& p, const MacroNodeId& n) {
        if (n.isUnknown()) return p.built ? kNone : p.first;
        return p.built && p.key.level == n.tile.level && n.island < p.count ? p.first + n.island : kNone;
    }
    [[nodiscard]] cysokl::u32 placeOf(const TileKey& k) {
        const auto it = byKey_.find(k);
        return it == byKey_.end() ? reserve(k) : it->second;
    }

    cysokl::u32 reserve(const TileKey& k) {
        const cysokl::u32 p = static_cast<cysokl::u32>(places_.size());
        places_.emplace_back().key = k;
        byKey_.emplace(k, p);
        renumber(places_[p]);
        return p;
    }

    /// Follows the level and the islands of a place. Its nodes keep their numbers as long as there is room.
    void renumber(Place& p) {
        const cysokl::u8 level = domain_.bestBuiltLevel(p.key);
        const bool built = level != 0xFF;
        const TileKey key = p.key.withLevel(built ? level : cysokl::u8{0});
        const cysokl::u32 count = built ? domain_.macroIslandCount(key) : 1u;
        if (p.capacity != 0 && built == p.built && key == p.key && count == p.count) return;
        ++structure_;
        if (p.capacity != 0) ++content_; // else nobody has seen it yet
        const cysokl::u32 self = static_cast<cysokl::u32>(&p - places_.data());
        for (cysokl::u32 i = 0; i < p.capacity; ++i) {
            Node& n = nodes_[p.first + i];
            deadEdges_ += n.end - n.begin;
            n = Node{};
        }
        if (count > p.capacity || p.capacity == 0) {
            deadNodes_ += p.capacity;
            if (p.capacity != 0) givenUp_.emplace_back(p.first, p.capacity);
            p.first = static_cast<cysokl::u32>(nodes_.size());
            p.capacity = built ? count + 2u : 1u; // room for the island of a crate
            nodes_.resize(nodes_.size() + p.capacity);
        }
        p.key = key;
        p.built = built;
        p.count = count;
        for (cysokl::u32 i = 0; i < count; ++i) nodes_[p.first + i].place = self;
    }

    void read(cysokl::u32 self) {
        const bool before = places_[self].read;
        places_[self].read = true;
        const Place p = places_[self];
        bool sameShape = before, same = before;
        for (cysokl::u32 i = 0; i < p.count; ++i) {
            const MacroNodeId me{p.key, p.built ? i : kUnknownIsland};
            const MacroNodeInfo info = domain_.macroNodeInfo(me);
            Node n;
            n.position = info.position;
            n.obstacle = info.obstacle;
            n.exists = info.exists;
            n.place = self;
            const auto append = [&] {
                for (const MacroEdge& e : scratch_) {
                    const cysokl::u32 to = find(e.to);
                    if (to != kNone) edges_.push_back({to, e.cost, e.obstacle, e.flags});
                }
            };
            n.begin = static_cast<cysokl::u32>(edges_.size());
            scratch_.clear();
            domain_.macroIncoming(me, scratch_);
            append();
            n.middle = static_cast<cysokl::u32>(edges_.size());
            scratch_.clear();
            domain_.macroNeighbors(me, scratch_);
            append();
            n.end = static_cast<cysokl::u32>(edges_.size());
            const Node old = nodes_[p.first + i];
            sameShape = sameShape && old.exists == n.exists && old.obstacle == n.obstacle && old.end - old.begin == n.end - n.begin &&
                        old.middle - old.begin == n.middle - n.begin;
            same = same && old.position == n.position;
            for (cysokl::u32 k = 0; k < n.end - n.begin && sameShape; ++k) {
                const Edge &a = edges_[old.begin + k], &b = edges_[n.begin + k];
                sameShape = a.to == b.to && a.obstacle == b.obstacle && a.flags == b.flags;
                same = same && a.cost == b.cost;
            }
            deadEdges_ += old.end - old.begin;
            nodes_[p.first + i] = n;
        }
        if (!before) return; // nobody has seen it yet
        if (!sameShape) ++structure_;
        if (!sameShape || !same) ++content_;
    }

    void compact() {
        if (deadEdges_ > 1024 + edges_.size() / 2) {
            std::vector<Edge> live;
            live.reserve(edges_.size() - deadEdges_);
            for (Node& n : nodes_) {
                const cysokl::u32 begin = static_cast<cysokl::u32>(live.size());
                live.insert(live.end(), edges_.begin() + n.begin, edges_.begin() + n.end);
                n.middle = begin + (n.middle - n.begin);
                n.end = begin + (n.end - n.begin);
                n.begin = begin;
            }
            edges_.swap(live);
            deadEdges_ = 0;
        }
        if (deadNodes_ > 1024 + nodes_.size() / 2) {
            moved_.assign(nodes_.size(), kNone);
            std::vector<Node> live(1);
            live.reserve(nodes_.size() - deadNodes_);
            for (Place& p : places_) {
                const cysokl::u32 first = static_cast<cysokl::u32>(live.size());
                for (cysokl::u32 i = 0; i < p.capacity; ++i) {
                    moved_[p.first + i] = first + i;
                    live.push_back(nodes_[p.first + i]);
                }
                p.first = first;
            }
            nodes_.swap(live);
            for (Edge& e : edges_) e.to = moved_[e.to];
            deadNodes_ = 0;
            givenUp_.clear();
            ++numbering_;
            ++structure_;
            ++content_;
        }
    }

    const INavDomain& domain_;
    bool everyBuiltPlace_;
    bool started_ = false;
    std::unordered_map<TileKey, cysokl::u32, TileKeyHash> byKey_;
    std::vector<Place> places_;
    std::vector<Node> nodes_{1}; ///< number 0 is not in use
    std::vector<Edge> edges_;
    std::vector<MacroEdge> scratch_;
    std::vector<cysokl::u32> moved_;
    std::vector<std::pair<cysokl::u32, cysokl::u32>> givenUp_;
    std::size_t deadNodes_ = 0, deadEdges_ = 0;
    cysokl::u64 seen_ = 0, structure_ = 0, content_ = 0, numbering_ = 0;
};

} // namespace cyvekyr
