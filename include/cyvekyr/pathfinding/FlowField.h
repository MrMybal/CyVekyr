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
#include <memory>
#include <unordered_map>
#include <vector>

namespace cyvekyr {

using FlowFieldId = cysokl::u16;
inline constexpr FlowFieldId kNoFlowField = 0;

class FlowField {
public:
    FlowField(const INavDomain& domain, const cyskalyr::DVec3& goal, const INavKnowledgeView* view = nullptr);

    /// (Re)computes the macro layer. Fine tiles computed before are discarded.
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
    [[nodiscard]] std::size_t macroNodeCount() const noexcept { return macro_.size(); }

private:
    struct MacroEntry {
        float dist = 3.0e38f;
        cyskalyr::DVec3 nextPos{};
    };
    struct Hop {
        cyskalyr::DVec3 from{}, to{};
    };
    struct TileFlow {
        std::vector<cyskalyr::DVec3> target;
        std::vector<float> dist;
        std::vector<cysokl::u32> hop; ///< per node: 1 + index in hops when the way on is an off-mesh link; empty if none is
        std::vector<Hop> hops;
    };
    [[nodiscard]] float macroDist(const MacroNodeId& n) const;
    [[nodiscard]] bool blocks(ObstacleId id) const;

    const INavDomain& domain_;
    cyskalyr::DVec3 goal_;
    const INavKnowledgeView* view_;
    MacroNodeId goalMacro_{};
    FineNodeRef goalNode_{};
    bool goalValid_ = false;
    std::unordered_map<MacroNodeId, MacroEntry, MacroNodeIdHash> macro_;
    std::unordered_map<TileKey, TileFlow, TileKeyHash> tiles_;
    cysokl::u64 domainRevision_ = 0;
    cysokl::u64 obstacleStateRevision_ = 0; ///< true states; stays 0 for a field that follows beliefs
    cysokl::u64 viewRevision_ = 0;
    [[nodiscard]] cysokl::u64 obstacleStateRevision() const;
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
    /// Processes pending tile requests (deduplicated, canonical order). Returns tiles computed.
    cysokl::u32 processRequests(cysokl::u32 maxTiles = 64);
    /// Recomputes the stale fields (tiles, doors or beliefs changed). Returns fields refreshed. The fine tiles
    /// they had are queued for the next processRequests().
    cysokl::u32 refreshStale();

private:
    struct Request {
        FlowFieldId id;
        TileKey tile;
    };
    std::vector<std::unique_ptr<FlowField>> fields_;
    std::vector<Request> refreshed_; ///< fine tiles to compute again after refreshStale()
    std::unique_ptr<Request[]> ring_;
    cysokl::u32 ringCapacity_ = 0;
    mutable std::atomic<cysokl::u32> ringCount_{0};
};

} // namespace cyvekyr
