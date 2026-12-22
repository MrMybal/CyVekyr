#pragma once

// Incremental (time-sliceable) fine search over any INavDomain fine graph:
//  - A* + funnel / edge relaxation for Ground and Surface,
//  - Lazy Theta* (any-angle, lazy line-of-sight checks) for Volumetric3D.
// The search runs on an ISearchGraph so that NavMemory can substitute a "belief" graph (known
// fine nodes + optimistic unknown memory cells) without touching the algorithm.
// A search may be restricted to a window of tiles and stop as soon as it enters an exit tile
// (sliding LOD-2 refinement window of the AnytimePathfinder).

#include "cyvekyr/domains/NavDomain.h"

#include <chrono>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace cyvekyr {

/// Nodes with this bit set encode an unknown memory cell (tile = cell tile, low bits = sub index).
inline constexpr cysokl::u32 kUnknownCellNodeBit = 0x80000000u;
[[nodiscard]] constexpr bool isUnknownCellRef(const FineNodeRef& r) {
    return r.valid() && (r.node & kUnknownCellNodeBit) != 0;
}
[[nodiscard]] constexpr FineNodeRef unknownCellRef(const MemoryCellKey& c) {
    return FineNodeRef{c.tile, kUnknownCellNodeBit | c.sub};
}
[[nodiscard]] constexpr MemoryCellKey memoryCellOfRef(const FineNodeRef& r) {
    return MemoryCellKey{r.tile, static_cast<cysokl::u8>(r.node & 0xFFu)};
}

class ISearchGraph {
public:
    virtual ~ISearchGraph() = default;
    /// Traversable neighbours (already filtered for blocking obstacles).
    virtual void neighbors(const FineNodeRef& node, std::vector<FineEdge>& out) const = 0;
    [[nodiscard]] virtual cyskalyr::DVec3 position(const FineNodeRef& node) const = 0;
    [[nodiscard]] virtual bool anyAngle() const = 0;
    [[nodiscard]] virtual bool lineOfSight(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b) const = 0;
    /// INavDomain::revision() / tileRevision() of the graph's domain. Default: a graph that never changes.
    [[nodiscard]] virtual cysokl::u64 revision() const { return 0; }
    [[nodiscard]] virtual cysokl::u64 tileRevision(const TileKey& tile) const {
        (void)tile;
        return 0;
    }
};

/// Truth (or filter-driven) view of a domain's fine graph.
class DomainSearchGraph final : public ISearchGraph {
public:
    explicit DomainSearchGraph(const INavDomain& domain, const INavQueryFilter* filter = nullptr)
        : domain_(domain), filter_(filter) {}
    void neighbors(const FineNodeRef& node, std::vector<FineEdge>& out) const override;
    [[nodiscard]] cyskalyr::DVec3 position(const FineNodeRef& node) const override { return domain_.fineNodePosition(node); }
    [[nodiscard]] bool anyAngle() const override { return domain_.supportsAnyAngle(); }
    [[nodiscard]] bool lineOfSight(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b) const override {
        return domain_.lineOfSight(a, b, filter_);
    }
    [[nodiscard]] cysokl::u64 revision() const override { return domain_.revision(); }
    [[nodiscard]] cysokl::u64 tileRevision(const TileKey& tile) const override { return domain_.tileRevision(tile); }

private:
    const INavDomain& domain_;
    const INavQueryFilter* filter_;
    mutable std::vector<FineEdge> scratch_;
};

/// Belief graph: fine nodes in cells the agent knows (truth there), plus one optimistic node per
/// unknown memory cell (freespace assumption, cost * unknownCostMultiplier). Obstacles block only
/// if the view believes so; learned danger multiplies known edge costs.
class KnowledgeSearchGraph final : public ISearchGraph {
public:
    /// `level`: resolution level of the known nodes entered from an unknown cell.
    KnowledgeSearchGraph(const INavDomain& domain, const INavKnowledgeView& view, const cyskalyr::DVec3& heightHint,
                         cysokl::u8 level = 0)
        : domain_(domain), view_(view), hint_(heightHint), level_(level) {}
    void neighbors(const FineNodeRef& node, std::vector<FineEdge>& out) const override;
    [[nodiscard]] cyskalyr::DVec3 position(const FineNodeRef& node) const override;
    [[nodiscard]] bool anyAngle() const override { return domain_.supportsAnyAngle(); }
    [[nodiscard]] bool lineOfSight(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b) const override;
    [[nodiscard]] cysokl::u64 revision() const override { return domain_.revision(); }
    [[nodiscard]] cysokl::u64 tileRevision(const TileKey& tile) const override { return domain_.tileRevision(tile); }
    [[nodiscard]] bool known(const cyskalyr::DVec3& p) const { return view_.isCellKnown(domain_.kind(), domain_.memoryCellAt(p)); }

private:
    void push(std::vector<FineEdge>& out, const FineNodeRef& to, float cost, ObstacleId obstacle) const;
    const INavDomain& domain_;
    const INavKnowledgeView& view_;
    cyskalyr::DVec3 hint_;
    cysokl::u8 level_ = 0;
    mutable std::vector<FineEdge> scratch_;
    mutable std::vector<MemoryCellKey> cells_;
    mutable std::vector<FineNodeRef> nodes_;
};

/// Smooths a corridor that may mix real fine nodes and unknown memory cells. `filter`: obstacle filter of
/// the search that produced the corridor (nullptr => truth). False, `out` left empty: outdated corridor, see
/// INavDomain::smoothPath().
[[nodiscard]] bool smoothMixedPath(const INavDomain& domain, const ISearchGraph& graph, const std::vector<FineNodeRef>& corridor,
                     const cyskalyr::DVec3& start, const cyskalyr::DVec3& goal, std::vector<NavWaypoint>& out,
                     const INavQueryFilter* filter = nullptr);

/// Puts the agent's own position back in front of a path that starts at the free point found by
/// INavDomain::locateFree() (no-op when both are the same point).
void prependEscape(const INavDomain& domain, const NavLocation& agent, std::vector<NavWaypoint>& path);

/// Outdated: a tile that the search had entered was rebuilt, re-cut or evicted between two steps. The node ids
/// it holds are void: locate both ends and begin() again.
enum class SearchStatus : cysokl::u8 { Idle, Running, Found, Failed, Outdated };

struct FineSearchParams {
    const ISearchGraph* graph = nullptr;
    FineNodeRef startNode{};
    cyskalyr::DVec3 startPos{};
    FineNodeRef goalNode{};    ///< Optional exact target node.
    cyskalyr::DVec3 goalPos{};        ///< Heuristic target (goal or window exit point).
    std::vector<TileKey> allowedTiles; ///< Window (places, level ignored); empty = unrestricted.
    std::vector<TileKey> exitTiles;    ///< Reaching a node in one of these places ends the search.
    double heuristicWeight = 1.0;
    cysokl::u32 maxNodes = 250000;
    /// Optional per-node cost multiplier (knowledge danger/unknown weights); must be >= 0.
    const std::vector<std::pair<FineNodeRef, float>>* nodeCostScale = nullptr;
};

class FineSearch {
public:
    void begin(const FineSearchParams& params);
    /// Expands at most `maxExpansions` nodes.
    SearchStatus step(cysokl::u32 maxExpansions);
    /// Expands until `deadline` (clock checked every `checkEvery` expansions).
    SearchStatus stepUntil(std::chrono::steady_clock::time_point deadline, cysokl::u32 checkEvery = 16);
    /// Runs to completion.
    SearchStatus run() { return step(0xFFFFFFFFu); }

    [[nodiscard]] SearchStatus status() const noexcept { return status_; }
    /// Checks the tiles entered so far (step() does it first). True, status Outdated: the search or its corridor
    /// refers to an older version of a tile.
    bool checkOutdated();
    /// Start..end node chain (any-angle chain for Lazy Theta*). Valid after Found (or Failed:
    /// partial chain to the node closest to the goal).
    [[nodiscard]] const std::vector<FineNodeRef>& corridor() const noexcept { return corridor_; }
    [[nodiscard]] bool reachedGoalNode() const noexcept { return reachedGoal_; }
    [[nodiscard]] cysokl::u32 expandedCount() const noexcept { return expanded_; }
    [[nodiscard]] double pathCost() const noexcept { return endCost_; }

private:
    struct NodeData {
        double g = 1e300;
        FineNodeRef parent{};
        bool closed = false;
    };
    struct OpenEntry {
        double f;
        cysokl::u64 order;
        FineNodeRef node;
        bool operator<(const OpenEntry& o) const { // max-heap -> invert
            if (f != o.f) return f > o.f;
            return order > o.order;
        }
    };
    [[nodiscard]] bool allowed(const FineNodeRef& n) const;
    void enterTile(const FineNodeRef& n) {
        if (n.tile == lastTile_ || isUnknownCellRef(n)) return; // unknown cells hold no tile data
        lastTile_ = n.tile;
        tiles_.insert(n.tile);
    }
    [[nodiscard]] bool isExit(const FineNodeRef& n) const;
    [[nodiscard]] cyskalyr::DVec3 pos(const FineNodeRef& n) const;
    [[nodiscard]] double h(const FineNodeRef& n) const;
    [[nodiscard]] double scale(const FineNodeRef& n) const;
    void finish(const FineNodeRef& end, bool found);

    FineSearchParams p_{};
    std::unordered_map<FineNodeRef, NodeData, FineNodeRefHash> nodes_;
    std::unordered_set<TileKey, TileKeyHash> tiles_; ///< tiles of nodes_
    TileKey lastTile_{};
    cysokl::u64 graphRevision_ = 0; ///< tiles_ are unchanged up to this revision
    std::priority_queue<OpenEntry> open_;
    std::vector<FineEdge> edges_;
    std::vector<FineNodeRef> corridor_;
    SearchStatus status_ = SearchStatus::Idle;
    cysokl::u64 order_ = 0;
    cysokl::u32 expanded_ = 0;
    bool reachedGoal_ = false;
    double endCost_ = 0.0;
    FineNodeRef best_{};
    double bestH_ = 1e300;
};

/// Convenience synchronous query: locate + search + smooth (truth / filter view).
struct FinePathResult {
    bool found = false;
    std::vector<NavWaypoint> waypoints;
    std::vector<FineNodeRef> corridor;
    double length = 0.0;
    cysokl::u32 expanded = 0;
};

FinePathResult findFinePath(const INavDomain& domain, const cyskalyr::DVec3& start, const cyskalyr::DVec3& goal,
                            const INavQueryFilter* filter = nullptr, double locateRadius = 200.0);

/// Length of a waypoint polyline.
[[nodiscard]] double waypointsLength(const std::vector<NavWaypoint>& wps);

} // namespace cyvekyr
