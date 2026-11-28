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

enum class SearchStatusMacro : u8 { Idle, Running, Found, Failed };

inline constexpr u32 kUnknownComponent = 0u;  ///< Virtual component of all unbuilt territory.
inline constexpr u32 kNoComponent = 0xFFFFFFFFu;

struct MacroPath {
    bool found = false;
    std::vector<MacroNodeId> nodes;
    std::vector<WorldPos> points; ///< start, node positions..., goal
    double cost = 0.0;
    bool usesUnknown = false;
    bool usesEstimated = false;
    std::vector<ObstacleId> obstacles; ///< Obstacles crossed while believed passable.
    u32 expanded = 0;
    [[nodiscard]] double length() const {
        double l = 0.0;
        for (std::size_t i = 1; i < points.size(); ++i) l += distance(points[i - 1], points[i]);
        return l;
    }
};

struct MacroSearchParams {
    WorldPos start{};
    WorldPos goal{};
    const INavKnowledgeView* view = nullptr; ///< nullptr => omniscient truth.
    float unknownCostMultiplier = 1.0f;      ///< Used when view == nullptr.
    std::vector<MacroNodeId> banned;         ///< Nodes excluded (failed refinement windows).
    u32 maxNodes = 200000;
    bool allowUnknownJumps = true;
};

class HpaGraph {
public:
    explicit HpaGraph(const INavDomain& domain);

    [[nodiscard]] const INavDomain& domain() const noexcept { return domain_; }

    /// Rebuilds connectivity components if the domain changed (amortised, call once per frame).
    /// Returns true if a rebuild happened.
    bool updateComponents();
    [[nodiscard]] u64 componentRevision() const noexcept { return compRevision_; }
    /// Component of a macro node: kUnknownComponent for unbuilt territory, kNoComponent if unknown id.
    [[nodiscard]] u32 componentOf(const MacroNodeId& node, bool withObstacles) const;
    /// True if `a` and `b` provably cannot be connected (static map or with truth obstacles).
    [[nodiscard]] bool definitelyDisconnected(const MacroNodeId& a, const MacroNodeId& b, bool withObstacles) const;

    /// True if both islands are connected through BUILT tiles only (static map, certain route).
    [[nodiscard]] bool knownConnected(const MacroNodeId& a, const MacroNodeId& b) const;

    /// Maps a macro node to what `view` believes: islands of unexplored tiles become the unknown node.
    [[nodiscard]] MacroNodeId beliefNode(const MacroNodeId& node, const INavKnowledgeView* view) const;
    [[nodiscard]] bool tileKnown(const TileKey& tile, const INavKnowledgeView* view) const;

    /// Incremental macro A*.
    class Search {
    public:
        void begin(const HpaGraph& graph, const MacroSearchParams& params);
        SearchStatusMacro step(u32 maxExpansions);
        SearchStatusMacro stepUntil(std::chrono::steady_clock::time_point deadline, u32 checkEvery = 8);
        [[nodiscard]] SearchStatusMacro status() const noexcept { return status_; }
        [[nodiscard]] const MacroPath& result() const noexcept { return path_; }

    private:
        struct NodeData {
            double g = 1e300;
            MacroNodeId parent{};
            bool closed = false;
            u8 edgeFlags = 0;
            ObstacleId edgeObstacle = kNoObstacle;
        };
        struct OpenEntry {
            double f;
            u64 order;
            MacroNodeId node;
            bool operator<(const OpenEntry& o) const {
                if (f != o.f) return f > o.f;
                return order > o.order;
            }
        };
        void neighbors(const MacroNodeId& n, std::vector<MacroEdge>& out) const;
        [[nodiscard]] WorldPos pos(const MacroNodeId& n) const;
        void finish(const MacroNodeId& end);
        [[nodiscard]] bool isUnknownForView(const MacroNodeId& n) const;

        const HpaGraph* g_ = nullptr;
        MacroSearchParams p_{};
        MacroNodeId startNode_{}, goalNode_{};
        std::unordered_map<MacroNodeId, NodeData, MacroNodeIdHash> nodes_;
        std::priority_queue<OpenEntry> open_;
        mutable std::vector<MacroEdge> scratch_;
        std::vector<MacroEdge> edges_;
        MacroPath path_;
        SearchStatusMacro status_ = SearchStatusMacro::Idle;
        u64 order_ = 0;
    };

    /// Synchronous macro query.
    [[nodiscard]] MacroPath findPath(const MacroSearchParams& params) const;

private:
    const INavDomain& domain_;
    std::unordered_map<MacroNodeId, u32, MacroNodeIdHash> compStatic_;
    std::unordered_map<MacroNodeId, u32, MacroNodeIdHash> compDynamic_;
    std::unordered_map<MacroNodeId, u32, MacroNodeIdHash> compBuilt_;
    u64 domainRevisionSeen_ = 0;
    u64 obstacleStateSeen_ = ~0ull;
    u64 compRevision_ = 0;
};

} // namespace cyvekyr
