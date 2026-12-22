#pragma once

// Hierarchical shared flow fields (2.5D Ground, Surface faces and 3D SVO leaves alike).
//
//  Macro layer : reverse Dijkstra from the goal over the HPA* macro graph -> every island (and
//                optimistic unknown tile) knows its distance to the goal and its next hop.
//  Fine layer  : per tile, lazily: Dijkstra over the tile's fine nodes seeded by the downhill
//                exits toward the next macro node -> every polygon / face / leaf stores the point
//                to steer to.
//  Both layers follow the edges that lead to a node (fineIncoming / macroIncoming): a one-way link
//  only serves the agents it can carry.
// One field serves thousands of agents sharing a goal. direction() is const, thread-safe and
// allocation free; a missing fine tile falls back to the macro layer and is requested through a
// lock-free ring processed later by FlowFieldManager::processRequests() (outside the hot loop).

#include "cyvekyr/domains/NavDomain.h"

#include <atomic>
#include <deque>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

namespace cyvekyr {

using FlowFieldId = cysokl::u16;
inline constexpr FlowFieldId kNoFlowField = 0;

class MacroEdgeCache;

class FlowField {
public:
    FlowField(const INavDomain& domain, const cyskalyr::DVec3& goal, const INavKnowledgeView* view = nullptr);

    /// (Re)computes the macro layer, up to `maxNodes` nodes. Fine tiles computed before are discarded.
    void computeMacro(cysokl::u32 maxNodes = 250000);
    /// Fine layer of one built tile. Returns false if the tile is unbuilt or outside the macro field.
    bool computeTile(const TileKey& tile);
    /// Computes the fine layer of every built tile reached by the macro field.
    cysokl::u32 computeAllBuiltTiles();
    [[nodiscard]] bool hasTile(const TileKey& tile) const { return tiles_.count(tile) != 0; }
    [[nodiscard]] std::size_t tileCount() const noexcept { return tiles_.size(); }
    void computedTiles(std::vector<TileKey>& out) const; ///< Appended in canonical order.
    [[nodiscard]] cysokl::u64 domainRevision() const noexcept { return domainRevision_; }
    /// True when the tiles, the obstacle states or what the view believes changed since computeMacro().
    [[nodiscard]] bool stale() const;

    /// Hot path: steering direction for an agent at `p` standing on `node`.
    /// `tileMissing` is set when only the macro fallback was available.
    bool direction(const cyskalyr::DVec3& p, const FineNodeRef& node, cyskalyr::DVec3& dir, bool& tileMissing) const;
    /// Off-mesh link that an agent standing on `node` takes next: walkable points where it leaves and lands.
    /// False when the way on is on foot. direction() steers to `from`. Allocation free.
    [[nodiscard]] bool linkAt(const FineNodeRef& node, cyskalyr::DVec3& from, cyskalyr::DVec3& to) const;
    /// Remaining distance estimate to the goal (fine if available, else macro), < 0 if unknown.
    [[nodiscard]] float distanceToGoal(const FineNodeRef& node) const;

    [[nodiscard]] const cyskalyr::DVec3& goal() const noexcept { return goal_; }
    [[nodiscard]] const INavDomain& domain() const noexcept { return domain_; }
    [[nodiscard]] std::size_t macroNodeCount() const noexcept { return reached_; }

private:
    friend class FlowFieldManager;
    struct MacroEntry {
        float dist = 3.0e38f;
        float nextDist = 0.0f;
        cysokl::u32 next = 0xFFFFFFFFu; ///< node on the way to the goal, itself for the node of the goal
        cyskalyr::DVec3 nextPos{};
    };
    struct Seen { ///< a macro node a fine tile was computed from
        MacroNodeId id{};
        cysokl::u32 index = 0xFFFFFFFFu;
        float dist = 3.0e38f;
    };
    struct Hop {
        cyskalyr::DVec3 from{}, to{};
    };
    struct TileFlow {
        std::vector<cyskalyr::DVec3> target;
        std::vector<float> dist;
        std::vector<cysokl::u32> hop; ///< per node: 1 + index in hops when the way on is an off-mesh link; empty if none is
        std::vector<Hop> hops;
        // What the tile was computed from: as long as it only shifts as a whole, the way on is the same.
        std::vector<Seen> islands;                      ///< of the tile, then across its exits
        std::vector<std::pair<ObstacleId, bool>> doors; ///< obstacles met, and whether they blocked
        cysokl::u32 own = 0;     ///< islands of the tile itself, first in `islands`
        bool goal = false;       ///< the goal is here
        float shift = 0.0f;      ///< to add to dist
        cysokl::u64 dangers = 0; ///< dangersAround()
        bool outdated = false;   ///< still right about its own ground, waiting to be computed again
    };
    using OpenEntry = std::pair<float, cysokl::u32>; ///< distance, node
    void computeWhole();
    void startAtGoal();
    /// Offers a way to node `n`, `nd` cm long, through `via` (`d` cm from the goal). True if it is shorter.
    bool offer(cysokl::u32 n, float nd, cysokl::u32 via, float d, const cyskalyr::DVec3& viaPos);
    /// Dijkstra from the nodes in open_, only to the marked ones if asked. `changes`: adds the nodes that get
    /// closer, with their distance before.
    void spread(bool onlyMarked, std::vector<OpenEntry>* changes);
    /// Follows the tiles that changed. Tiles whose nodes are void are dropped and added to `again`, those that may
    /// lead elsewhere now are marked and added to `later`. `budget`: macro nodes that may still be visited; without
    /// enough of them only the ground that changed is corrected. Returns the nodes visited.
    cysokl::u32 refresh(cysokl::u32 budget, std::vector<TileKey>& again, std::vector<TileKey>& later);
    /// Computes again the nodes of the places `near` and those whose way leads through them: the same result as
    /// computeWhole(). Gives up when they are more than `limit`. `places`: where a fine tile may see another
    /// distance than before (indices of the cache, sorted).
    bool repair(const std::vector<TileKey>& near, cysokl::u32 limit, std::vector<cysokl::u32>& places);
    /// Derives the nodes of the places that changed from what surrounds them, and nothing further.
    void patch(const std::vector<TileKey>& near);
    /// Follows the numbers of the nodes. Returns false when they are lost.
    bool followNumbers();
    void upToDate();
    void findGoal();
    void clear(cysokl::u32 n);
    void newMarks();
    void mark(cysokl::u32 n);
    [[nodiscard]] bool marked(cysokl::u32 n) const { return n < marks_.size() && marks_[n] == mark_; }
    [[nodiscard]] float distOf(cysokl::u32 n) const { return n < macro_.size() ? macro_[n].dist : 3.0e38f; }
    [[nodiscard]] bool passes(ObstacleId id); ///< and remembers it in macroDoors_
    /// Entry of a node that the field reaches, or nullptr.
    [[nodiscard]] const MacroEntry* entry(const MacroNodeId& n) const;
    [[nodiscard]] float macroDist(const MacroNodeId& n) const;
    [[nodiscard]] bool blocks(ObstacleId id) const;
    [[nodiscard]] bool sameWay(TileFlow& t) const; ///< updates its shift
    [[nodiscard]] bool sameDoors(const std::vector<std::pair<ObstacleId, bool>>& doors) const;
    void meet(std::vector<std::pair<ObstacleId, bool>>& doors, ObstacleId id) const;
    [[nodiscard]] FineNodeRef nodeOfGoal() const;
    [[nodiscard]] cysokl::u64 obstacleStateRevision() const;
    // Dangers that the view remembers. A field without a view, or that knows everything, has none.
    [[nodiscard]] cysokl::u64 dangerRevision() const;
    [[nodiscard]] float dangerOf(cysokl::u32 n); ///< multiplier of a macro node
    [[nodiscard]] float dangerAt(const cyskalyr::DVec3& p) const;
    [[nodiscard]] bool dangerIn(const std::vector<TileKey>& places) const;
    [[nodiscard]] cysokl::u64 dangersAround(const TileFlow& t) const; ///< hash of what the costs of a tile depend on

    const INavDomain& domain_;
    cyskalyr::DVec3 goal_;
    const INavKnowledgeView* view_;
    cysokl::u32 goalIndex_ = 0xFFFFFFFFu; ///< its macro node
    FineNodeRef goalNode_{};
    bool goalValid_ = false;
    std::shared_ptr<MacroEdgeCache> edges_; ///< shared by the fields of a manager on this domain; numbers the nodes
    std::vector<MacroEntry> macro_;         ///< by node of edges_
    std::size_t reached_ = 0;               ///< nodes with a distance
    std::size_t maxNodes_ = 250000;
    std::vector<std::pair<ObstacleId, bool>> macroDoors_; ///< obstacles met, and whether they blocked
    bool exact_ = false;                    ///< macro_ is what computeWhole() would give (not patched since)
    std::unordered_map<TileKey, TileFlow, TileKeyHash> tiles_;
    cysokl::u64 domainRevision_ = 0;
    cysokl::u64 obstacleStateRevision_ = 0; ///< true states; stays 0 for a field that follows beliefs
    cysokl::u64 viewRevision_ = 0;
    cysokl::u64 dangerRevision_ = 0;        ///< INavKnowledgeView::dangerRevision() of macro_
    std::vector<float> dangers_;            ///< by node of edges_, 0 when not known yet
    cysokl::u64 idsRevision_ = 0;           ///< the nodes in macro_ and tiles_ are valid up to this revision
    cysokl::u64 contentSeen_ = ~0ull;       ///< MacroEdgeCache::content(), numbering() and givenUp() of macro_
    cysokl::u64 numbering_ = 0;
    std::size_t givenUp_ = 0;
    // Kept for their memory.
    std::vector<OpenEntry> open_;
    std::vector<cysokl::u32> marks_; ///< by node: marked when equal to mark_
    cysokl::u32 mark_ = 0;
    cysokl::u32 visited_ = 0;        ///< nodes of the last spread()
    static constexpr cysokl::u32 kAlwaysRepaired = 512; ///< nodes repaired even without budget
};

class FlowFieldManager {
public:
    FlowFieldManager();
    ~FlowFieldManager();

    /// Creates a field (computes the macro layer immediately).
    FlowFieldId create(const INavDomain& domain, const cyskalyr::DVec3& goal, const INavKnowledgeView* view = nullptr);
    [[nodiscard]] FlowField* get(FlowFieldId id);
    [[nodiscard]] const FlowField* get(FlowFieldId id) const;
    [[nodiscard]] std::size_t size() const noexcept { return fields_.size(); }

    /// Capacity of the lock-free request ring (call before simulation; allocates).
    void reserveRequests(cysokl::u32 capacity);
    /// Hot path, thread-safe, allocation free. Dropped silently if the ring is full.
    void requestTile(FlowFieldId id, const TileKey& tile) const noexcept;
    /// Processes pending tile requests (deduplicated, canonical order), then the tiles that refreshStale() queued.
    /// Those beyond `maxTiles` wait for the next call. Returns tiles computed.
    cysokl::u32 processRequests(cysokl::u32 maxTiles = 64);
    /// Follows the tiles, doors and beliefs that changed since the last call. Every stale field forgets the ground
    /// that changed. The macro nodes whose way leads through it are computed again, one field after the other, until
    /// `maxMacroNodes` nodes are done (at least one field per call: the count depends on the world, not on time).
    /// Returns fields up to date again. Fine tiles that may lead elsewhere now are queued for processRequests(), and
    /// still used meanwhile.
    cysokl::u32 refreshStale(cysokl::u32 maxMacroNodes = 8192);

private:
    struct Request {
        FlowFieldId id;
        TileKey tile;
    };
    std::vector<std::unique_ptr<FlowField>> fields_;
    std::vector<Request> refreshed_; ///< fine tiles missing: dropped by refreshStale(), or requests that had to wait
    std::deque<Request> outdated_;   ///< fine tiles still used, to compute again when there is time
    std::size_t next_ = 0;           ///< field to refresh first
    [[nodiscard]] std::shared_ptr<MacroEdgeCache> edgesOf(const INavDomain& domain) const;
    std::unique_ptr<Request[]> ring_;
    cysokl::u32 ringCapacity_ = 0;
    mutable std::atomic<cysokl::u32> ringCount_{0};
};

} // namespace cyvekyr
