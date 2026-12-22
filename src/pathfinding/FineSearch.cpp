#include <CyInsightLib/Macros.hpp>

#include "cyvekyr/pathfinding/FineSearch.h"

#include <cyskalyr/core/Math.h>
#include <algorithm>

#include "cyvekyr/geometry/GravityField.h"

using cysokl::u8;
using cysokl::u32;
using cysokl::u64;
using cysokl::i64;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

namespace cyvekyr {

void DomainSearchGraph::neighbors(const FineNodeRef& node, std::vector<FineEdge>& out) const {
    scratch_.clear();
    domain_.fineNeighbors(node, scratch_);
    for (const FineEdge& e : scratch_) {
        if (e.obstacle != kNoObstacle && domain_.obstacleBlocks(e.obstacle, filter_)) continue;
        out.push_back(e);
    }
}

// ---------------------------------------------------------------------------------------------
// KnowledgeSearchGraph
// ---------------------------------------------------------------------------------------------
void KnowledgeSearchGraph::push(std::vector<FineEdge>& out, const FineNodeRef& to, float cost, ObstacleId obstacle) const {
    for (const auto& e : out) {
        if (e.to == to) return;
    }
    out.push_back({to, cost, obstacle, FineEdge_None});
}

DVec3 KnowledgeSearchGraph::position(const FineNodeRef& node) const {
    if (isUnknownCellRef(node)) return domain_.memoryCellCenter(memoryCellOfRef(node), hint_);
    return domain_.fineNodePosition(node);
}

void KnowledgeSearchGraph::neighbors(const FineNodeRef& node, std::vector<FineEdge>& out) const {
    const LocomotionDomain kind = domain_.kind();
    const float unk = view_.unknownCostMultiplier();
    const DVec3 self = position(node);
    if (isUnknownCellRef(node)) {
        const MemoryCellKey cell = memoryCellOfRef(node);
        const DAabb cb = domain_.memoryCellBounds(cell);
        cells_.clear();
        domain_.memoryCellNeighbors(cell, cells_);
        for (const MemoryCellKey& n : cells_) {
            if (!domain_.tileInWorld(n.tile)) continue;
            if (!view_.isCellKnown(kind, n)) {
                const FineNodeRef r = unknownCellRef(n);
                push(out, r, static_cast<float>(distance(self, position(r))) * unk, kNoObstacle);
                continue;
            }
            // Known neighbour cell: enter through its real nodes near the shared border.
            const DAabb nb = domain_.memoryCellBounds(n);
            const double margin = (cb.upper.x - cb.lower.x) * 0.25;
            DAabb strip = cyskalyr::inflated(cb, margin);
            strip.lower = (cyskalyr::max)(strip.lower, nb.lower);
            strip.upper = (cyskalyr::min)(strip.upper, nb.upper);
            if (strip.isEmpty()) continue;
            nodes_.clear();
            domain_.fineNodesInBox(strip, level_, nodes_);
            for (const FineNodeRef& r : nodes_) {
                const ObstacleId o = domain_.fineNodeObstacle(r);
                if (o != kNoObstacle && view_.obstacleBlocks(o)) continue;
                if (!view_.isCellKnown(kind, domain_.memoryCellAt(domain_.fineNodePosition(r)))) continue;
                push(out, r, static_cast<float>(distance(self, domain_.fineNodePosition(r))) * unk, o);
            }
        }
        return;
    }
    scratch_.clear();
    domain_.fineNeighbors(node, scratch_);
    for (const FineEdge& e : scratch_) {
        if (e.obstacle != kNoObstacle && view_.obstacleBlocks(e.obstacle)) continue;
        const MemoryCellKey c = domain_.memoryCellAt(domain_.fineNodePosition(e.to));
        if (view_.isCellKnown(kind, c)) {
            out.push_back({e.to, e.cost * view_.cellCostMultiplier(kind, c), e.obstacle, e.flags});
        } else {
            const FineNodeRef r = unknownCellRef(c);
            push(out, r, static_cast<float>(distance(self, position(r))) * unk, kNoObstacle);
        }
    }
    // Frontier: a known node close to an unknown cell may step into it (optimism).
    const MemoryCellKey own = domain_.memoryCellAt(self);
    const DAabb ob = domain_.memoryCellBounds(own);
    const double reach = (ob.upper.x - ob.lower.x) * 0.5;
    cells_.clear();
    domain_.memoryCellNeighbors(own, cells_);
    for (const MemoryCellKey& n : cells_) {
        if (!domain_.tileInWorld(n.tile) || view_.isCellKnown(kind, n)) continue;
        const DAabb nb = domain_.memoryCellBounds(n);
        const DVec3 q = (cyskalyr::min)((cyskalyr::max)(self, nb.lower), nb.upper);
        if (distance(q, self) > reach) continue;
        const FineNodeRef r = unknownCellRef(n);
        push(out, r, static_cast<float>(distance(self, position(r))) * unk, kNoObstacle);
    }
}

bool KnowledgeSearchGraph::lineOfSight(const DVec3& a, const DVec3& b) const {
    const DAabb c = domain_.memoryCellBounds(domain_.memoryCellAt(a));
    const double step = std::max(25.0, (c.upper.x - c.lower.x) * 0.25);
    const u32 n = std::max<u32>(1u, static_cast<u32>(cyskalyr::ceilToI64(distance(a, b) / step)));
    // Known stretches use the real geometry, unknown stretches are assumed free.
    i64 runStart = -1;
    for (u32 i = 0; i <= n + 1; ++i) {
        const bool inside = i <= n;
        const DVec3 p = lerp(a, b, static_cast<double>(std::min(i, n)) / n);
        const bool k = inside && known(p);
        if (k && runStart < 0) runStart = i;
        if (!k && runStart >= 0) {
            const DVec3 pa = lerp(a, b, static_cast<double>(runStart) / n);
            const DVec3 pb = lerp(a, b, static_cast<double>(std::min(i, n)) / n);
            if (!domain_.lineOfSight(pa, pb, &view_)) return false;
            runStart = -1;
        }
    }
    return true;
}

bool smoothMixedPath(const INavDomain& domain, const ISearchGraph& graph, const std::vector<FineNodeRef>& corridor,
                     const DVec3& start, const DVec3& goal, std::vector<NavWaypoint>& out, const INavQueryFilter* filter) {
    bool anyUnknown = false;
    for (const auto& n : corridor) anyUnknown = anyUnknown || isUnknownCellRef(n);
    if (!anyUnknown) return domain.smoothPath(corridor, start, goal, out, filter);
    DVec3 cursor = start;
    std::vector<NavWaypoint> tmp;
    NavWaypoint first;
    first.position = start;
    first.normal = domain.upAt(start);
    first.node = corridor.empty() ? FineNodeRef{} : corridor.front();
    out.push_back(first);
    for (std::size_t i = 0; i < corridor.size();) {
        std::size_t j = i;
        const bool unknown = isUnknownCellRef(corridor[i]);
        while (j + 1 < corridor.size() && isUnknownCellRef(corridor[j + 1]) == unknown) ++j;
        const bool last = j + 1 == corridor.size();
        if (unknown) {
            for (std::size_t k = i; k <= j; ++k) {
                NavWaypoint w;
                w.position = (last && k == j) ? goal : graph.position(corridor[k]);
                w.normal = domain.upAt(w.position);
                w.node = corridor[k];
                w.flags = Waypoint_Unknown;
                out.push_back(w);
            }
            cursor = out.back().position;
        } else {
            std::vector<FineNodeRef> run(corridor.begin() + static_cast<std::ptrdiff_t>(i),
                                         corridor.begin() + static_cast<std::ptrdiff_t>(j + 1));
            const DVec3 runEnd = last ? goal : domain.fineNodePosition(corridor[j]);
            tmp.clear();
            if (!domain.smoothPath(run, cursor, runEnd, tmp, filter)) {
                out.clear();
                return false;
            }
            for (std::size_t k = 0; k < tmp.size(); ++k) {
                if (distance(out.back().position, tmp[k].position) < 1e-4) continue;
                tmp[k].flags &= ~static_cast<u32>(Waypoint_Goal);
                out.push_back(tmp[k]);
            }
            cursor = out.back().position;
        }
        i = j + 1;
    }
    out.back().flags |= Waypoint_Goal;
    for (std::size_t i = 0; i + 1 < out.size(); ++i) {
        out[i].tangentForward =
            normalizeOr(projectOnPlane(out[i + 1].position - out[i].position, out[i].normal), out[i].tangentForward, 1e-300);
    }
    return true;
}

void prependEscape(const INavDomain& domain, const NavLocation& agent, std::vector<NavWaypoint>& path) {
    if (path.empty() || distance(agent.position, path.front().position) < 1e-4) return;
    NavWaypoint w;
    w.position = agent.position;
    w.normal = agent.normal;
    w.node = agent.node;
    w.obstacle = domain.fineNodeObstacle(agent.node);
    w.tangentForward = normalizeOr(projectOnPlane(path.front().position - w.position, w.normal), w.tangentForward, 1e-300);
    path.insert(path.begin(), w);
}

void FineSearch::begin(const FineSearchParams& params) {
    p_ = params;
    nodes_.clear();
    while (!open_.empty()) open_.pop();
    corridor_.clear();
    order_ = 0;
    expanded_ = 0;
    reachedGoal_ = false;
    endCost_ = 0.0;
    tiles_.clear();
    lastTile_ = TileKey{};
    lastTile_.level = 0xFF;
    graphRevision_ = p_.graph ? p_.graph->revision() : 0;
    best_ = params.startNode;
    bestH_ = 1e300;
    if (!p_.graph || !p_.startNode.valid()) {
        status_ = SearchStatus::Failed;
        return;
    }
    NodeData& s = nodes_[p_.startNode];
    s.g = 0.0;
    s.parent = p_.startNode;
    open_.push({h(p_.startNode), order_++, p_.startNode});
    enterTile(p_.startNode);
    status_ = SearchStatus::Running;
}

bool FineSearch::checkOutdated() {
    if (status_ == SearchStatus::Outdated) return true;
    if (!p_.graph || status_ == SearchStatus::Idle) return false;
    const u64 now = p_.graph->revision();
    if (now == graphRevision_) return false;
    for (const TileKey& t : tiles_) {
        if (p_.graph->tileRevision(t) <= graphRevision_) continue;
        corridor_.clear();
        reachedGoal_ = false;
        status_ = SearchStatus::Outdated;
        return true;
    }
    graphRevision_ = now;
    return false;
}

bool FineSearch::allowed(const FineNodeRef& n) const {
    if (p_.allowedTiles.empty()) return true;
    for (const auto& k : p_.allowedTiles) {
        if (k.samePlace(n.tile)) return true;
    }
    for (const auto& k : p_.exitTiles) {
        if (k.samePlace(n.tile)) return true;
    }
    return false;
}

bool FineSearch::isExit(const FineNodeRef& n) const {
    for (const auto& k : p_.exitTiles) {
        if (k.samePlace(n.tile)) return true;
    }
    return false;
}

DVec3 FineSearch::pos(const FineNodeRef& n) const {
    if (n == p_.startNode) return p_.startPos;
    if (p_.goalNode.valid() && n == p_.goalNode) return p_.goalPos;
    return p_.graph->position(n);
}

double FineSearch::h(const FineNodeRef& n) const { return distance(pos(n), p_.goalPos) * p_.heuristicWeight; }

double FineSearch::scale(const FineNodeRef& n) const {
    if (!p_.nodeCostScale) return 1.0;
    for (const auto& e : *p_.nodeCostScale) {
        if (e.first == n) return e.second;
    }
    return 1.0;
}

void FineSearch::finish(const FineNodeRef& end, bool found) {
    corridor_.clear();
    FineNodeRef cur = end;
    for (u32 guard = 0; guard < 1000000; ++guard) {
        corridor_.push_back(cur);
        const NodeData& d = nodes_[cur];
        if (d.parent == cur) break;
        cur = d.parent;
    }
    std::reverse(corridor_.begin(), corridor_.end());
    endCost_ = nodes_[end].g;
    status_ = found ? SearchStatus::Found : SearchStatus::Failed;
}

SearchStatus FineSearch::step(u32 maxExpansions) {
    CYI_SCOPE("CyVekyr.FineSearch.step");

    if (status_ != SearchStatus::Running || checkOutdated()) return status_;
    const bool anyAngle = p_.graph->anyAngle();
    for (u32 it = 0; it < maxExpansions; ++it) {
        if (open_.empty() || nodes_.size() > p_.maxNodes) {
            finish(best_, false);
            return status_;
        }
        const OpenEntry top = open_.top();
        open_.pop();
        NodeData& cur = nodes_[top.node];
        if (cur.closed) continue;
        const FineNodeRef node = top.node;
        // Lazy Theta*: verify the optimistic parent with a line-of-sight check now.
        if (anyAngle && cur.parent != node) {
            const FineNodeRef par = cur.parent;
            if (!p_.graph->lineOfSight(pos(par), pos(node))) {
                double bestG = 1e300;
                FineNodeRef bestP = par;
                edges_.clear();
                p_.graph->neighbors(node, edges_);
                for (const FineEdge& e : edges_) {
                    auto itN = nodes_.find(e.to);
                    if (itN == nodes_.end() || !itN->second.closed) continue;
                    const double g = itN->second.g + distance(pos(e.to), pos(node)) * scale(node);
                    if (g < bestG) {
                        bestG = g;
                        bestP = e.to;
                    }
                }
                NodeData& c2 = nodes_[node];
                c2.g = bestG;
                c2.parent = bestP;
            }
        }
        NodeData& c = nodes_[node];
        c.closed = true;
        ++expanded_;
        const double hn = h(node);
        if (hn < bestH_) {
            bestH_ = hn;
            best_ = node;
        }
        if (p_.goalNode.valid() && node == p_.goalNode) {
            reachedGoal_ = true;
            finish(node, true);
            return status_;
        }
        if (!p_.exitTiles.empty() && isExit(node) && node != p_.startNode) {
            finish(node, true);
            return status_;
        }
        edges_.clear();
        p_.graph->neighbors(node, edges_);
        const double gCur = c.g;
        const FineNodeRef parentOfCur = c.parent;
        for (const FineEdge& e : edges_) {
            if (!allowed(e.to)) continue;
            enterTile(e.to);
            NodeData& nd = nodes_[e.to];
            if (nd.closed) continue;
            double g;
            FineNodeRef parent;
            if (anyAngle && parentOfCur != node) {
                // Path 2 (optimistic, verified lazily on expansion).
                g = nodes_[parentOfCur].g + distance(pos(parentOfCur), pos(e.to)) * scale(e.to);
                parent = parentOfCur;
            } else {
                g = gCur + static_cast<double>(e.cost) * scale(e.to);
                parent = node;
                if (anyAngle) g = gCur + distance(pos(node), pos(e.to)) * scale(e.to);
            }
            NodeData& nd2 = nodes_[e.to];
            if (g + 1e-10 < nd2.g) {
                nd2.g = g;
                nd2.parent = parent;
                open_.push({g + h(e.to), order_++, e.to});
            }
        }
    }
    return status_;
}

SearchStatus FineSearch::stepUntil(std::chrono::steady_clock::time_point deadline, u32 checkEvery) {
    CYI_SCOPE("CyVekyr.FineSearch.stepUntil");

    while (status_ == SearchStatus::Running) {
        step(checkEvery);
        if (std::chrono::steady_clock::now() >= deadline) break;
    }
    return status_;
}

double waypointsLength(const std::vector<NavWaypoint>& wps) {
    double l = 0.0;
    for (std::size_t i = 1; i < wps.size(); ++i) l += distance(wps[i - 1].position, wps[i].position);
    return l;
}

namespace {
FinePathResult findFinePathAt(const INavDomain& domain, const DVec3& start, const DVec3& goal, const INavQueryFilter* filter,
                              double locateRadius, u8 level) {
    FinePathResult r;
    NavLocation agent, ls, lg;
    if (!domain.locate(start, locateRadius, agent, level) || !domain.locateFree(start, locateRadius, filter, ls, level) ||
        !domain.locate(goal, locateRadius, lg, level)) {
        return r;
    }
    DomainSearchGraph graph(domain, filter);
    FineSearch search;
    FineSearchParams p;
    p.graph = &graph;
    p.startNode = ls.node;
    p.startPos = ls.position;
    p.goalNode = lg.node;
    p.goalPos = lg.position;
    search.begin(p);
    search.run();
    r.expanded = search.expandedCount();
    if (search.status() != SearchStatus::Found || !search.reachedGoalNode()) return r;
    r.corridor = search.corridor();
    if (!domain.smoothPath(r.corridor, ls.position, lg.position, r.waypoints, filter)) return r;
    r.found = true;
    prependEscape(domain, agent, r.waypoints);
    r.length = waypointsLength(r.waypoints);
    return r;
}
} // namespace

FinePathResult findFinePath(const INavDomain& domain, const DVec3& start, const DVec3& goal,
                            const INavQueryFilter* filter, double locateRadius) {
    CYI_SCOPE("CyVekyr.findFinePath");

    // Nodes of different levels are not linked: one search per level, from the finest one.
    FinePathResult r;
    u32 expanded = 0;
    for (u32 level = 0; level <= domain.maxLevel() && !r.found; ++level) {
        r = findFinePathAt(domain, start, goal, filter, locateRadius, static_cast<u8>(level));
        expanded += r.expanded;
    }
    r.expanded = expanded;
    return r;
}

} // namespace cyvekyr
