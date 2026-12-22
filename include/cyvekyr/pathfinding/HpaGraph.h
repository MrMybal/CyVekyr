#pragma once

// HPA* over any INavDomain macro graph (multi-km, all three domains).
//
//  Level "fine"  : polygons / faces / leaves (FineSearch).
//  Level "macro" : islands of built tiles + optimistic unknown tiles (this search).
//  Level "meso/connectivity" : connected components over built islands where all unbuilt
//                  territory collapses into one virtual component -> O(1) DefinitelyBlocked.
//
// Unknown territory follows the freespace assumption: from an unknown node the search may jump
// straight to the furthest tile that is still unknown along the line to the goal, so a 20 km
// route through unstreamed terrain is answered in a handful of expansions.
// Knowledge: with an INavKnowledgeView, islands of tiles the agent has not explored are seen as
// the tile's unknown node, and obstacles block only if the agent believes so.

#include "cyvekyr/domains/NavDomain.h"

#include <chrono>
#include <queue>
#include <unordered_map>
#include <vector>

namespace cyvekyr {

enum class SearchStatusMacro : cysokl::u8 { Idle, Running, Found, Failed };

inline constexpr cysokl::u32 kUnknownComponent = 0u;  ///< Virtual component of all unbuilt territory.
inline constexpr cysokl::u32 kNoComponent = 0xFFFFFFFFu;

struct MacroPath {
    bool found = false;
    std::vector<MacroNodeId> nodes;
    std::vector<cyskalyr::DVec3> points; ///< start, node positions..., goal
    double cost = 0.0; ///< length, times the multipliers of unknown territory, links and remembered dangers
    bool usesUnknown = false;
    bool usesEstimated = false;
    std::vector<ObstacleId> obstacles; ///< Obstacles crossed while believed passable.
    cysokl::u32 expanded = 0;
    [[nodiscard]] double length() const {
        double l = 0.0;
        for (std::size_t i = 1; i < points.size(); ++i) l += distance(points[i - 1], points[i]);
        return l;
    }
};

struct MacroSearchParams {
    cyskalyr::DVec3 start{};
    cyskalyr::DVec3 goal{};
    const INavKnowledgeView* view = nullptr; ///< nullptr => omniscient truth.
    float unknownCostMultiplier = 1.0f;      ///< Used when view == nullptr.
    std::vector<MacroNodeId> banned;         ///< Nodes excluded (failed refinement windows).
    cysokl::u32 maxNodes = 200000;
    bool allowUnknownJumps = true;
};

class MacroEdgeCache;

class HpaGraph {
public:
    explicit HpaGraph(const INavDomain& domain);
    ~HpaGraph();

    [[nodiscard]] const INavDomain& domain() const noexcept { return domain_; }

    /// Brings the connectivity components up to date (call once per frame). Reads again only the tiles that changed
    /// and those around them. Returns true if the components were computed again: the graph or a door changed.
    bool updateComponents();
    [[nodiscard]] cysokl::u64 componentRevision() const noexcept { return compRevision_; }
    /// Component of a macro node: kUnknownComponent for unbuilt territory, kNoComponent if unknown id.
    [[nodiscard]] cysokl::u32 componentOf(const MacroNodeId& node, bool withObstacles) const;
    /// True if `a` and `b` provably cannot be connected (static map or with truth obstacles).
    [[nodiscard]] bool definitelyDisconnected(const MacroNodeId& a, const MacroNodeId& b, bool withObstacles) const;

    /// True if both islands are connected through BUILT tiles only (static map, certain route), both ways: one-way
    /// links do not count.
    [[nodiscard]] bool knownConnected(const MacroNodeId& a, const MacroNodeId& b) const;

    /// Maps a macro node to what `view` believes: islands of unexplored tiles become the unknown node.
    [[nodiscard]] MacroNodeId beliefNode(const MacroNodeId& node, const INavKnowledgeView* view) const;
    [[nodiscard]] bool tileKnown(const TileKey& tile, const INavKnowledgeView* view) const;
    /// Node an agent standing at `from` (in `node`) leaves from: an island covered by an obstacle that `view`
    /// blocks is replaced by the free island it can back out to within `reach` cm (INavDomain::locateFree).
    [[nodiscard]] MacroNodeId departureNode(const cyskalyr::DVec3& from, const MacroNodeId& node, const INavKnowledgeView* view,
                                            double reach = 200.0) const;

    /// Incremental macro A*. Starts again by itself when a tile it has entered was rebuilt, re-cut or evicted
    /// between two steps (island ids are void); after 8 such restarts stepUntil() ignores its deadline once.
    class Search {
    public:
        void begin(const HpaGraph& graph, const MacroSearchParams& params);
        SearchStatusMacro step(cysokl::u32 maxExpansions);
        SearchStatusMacro stepUntil(std::chrono::steady_clock::time_point deadline, cysokl::u32 checkEvery = 8);
        [[nodiscard]] SearchStatusMacro status() const noexcept { return status_; }
        [[nodiscard]] const MacroPath& result() const noexcept { return path_; }

    private:
        struct NodeData {
            double g = 1e300;
            MacroNodeId parent{};
            bool closed = false;
            cysokl::u8 edgeFlags = 0;
            ObstacleId edgeObstacle = kNoObstacle;
            float danger = 0.0f; ///< 0: not known yet
        };
        struct OpenEntry {
            double f;
            cysokl::u64 order;
            MacroNodeId node;
            bool operator<(const OpenEntry& o) const {
                if (f != o.f) return f > o.f;
                return order > o.order;
            }
        };
        void neighbors(const MacroNodeId& n, std::vector<MacroEdge>& out);
        [[nodiscard]] float dangerOf(const MacroNodeId& n);
        [[nodiscard]] cyskalyr::DVec3 pos(const MacroNodeId& n) const;
        void finish(const MacroNodeId& end);
        [[nodiscard]] bool isUnknownForView(const MacroNodeId& n) const;
        [[nodiscard]] bool outdated();

        static constexpr cysokl::u32 kMaxRestarts = 8;
        const HpaGraph* g_ = nullptr;
        MacroSearchParams p_{};
        MacroNodeId startNode_{}, goalNode_{};
        std::unordered_map<MacroNodeId, NodeData, MacroNodeIdHash> nodes_;
        std::priority_queue<OpenEntry> open_;
        std::vector<MacroEdge> scratch_;
        std::vector<MacroEdge> edges_;
        MacroPath path_;
        SearchStatusMacro status_ = SearchStatusMacro::Idle;
        cysokl::u64 order_ = 0;
        cysokl::u64 domainRevision_ = 0; ///< the tiles of nodes_ are unchanged up to this revision
        cysokl::u32 restarts_ = 0;
    };

    /// Synchronous macro query.
    [[nodiscard]] MacroPath findPath(const MacroSearchParams& params) const;

private:
    const INavDomain& domain_;
    [[nodiscard]] cysokl::u32 indexOf(const MacroNodeId& node) const; ///< in the vectors below, 0 if none
    std::unique_ptr<MacroEdgeCache> edges_;
    std::vector<cysokl::u32> compStatic_, compDynamic_, compBuilt_;
    cysokl::u64 structureSeen_ = ~0ull;
    cysokl::u64 domainRevisionSeen_ = 0;
    cysokl::u64 obstacleStateSeen_ = ~0ull;
    cysokl::u64 compRevision_ = 0;
};

} // namespace cyvekyr
