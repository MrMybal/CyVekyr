// Hierarchical flow fields.
#include <CyInsightLib/Macros.hpp>

#include "cyvekyr/pathfinding/FlowField.h"

#include "cyvekyr/core/Hash.h"
#include "cyvekyr/domains/DynamicObstacle.h"
#include "pathfinding/MacroDanger.h"
#include "pathfinding/MacroEdgeCache.h"

#include <cyskalyr/core/Math.h>

#include <algorithm>
#include <bit>
#include <functional>
#include <queue>

using cysokl::u32;
using cysokl::u64;
using cyskalyr::DVec3;

namespace cyvekyr {

FlowField::FlowField(const INavDomain& domain, const DVec3& goal, const INavKnowledgeView* view)
    : domain_(domain), goal_(goal), view_(view) {}

bool FlowField::blocks(ObstacleId id) const { return id != kNoObstacle && domain_.obstacleBlocks(id, view_); }

u64 FlowField::obstacleStateRevision() const {
    if (view_ && !view_->isOmniscient()) return 0; // unseen changes do not exist for this field
    const DynamicObstacleSet* obs = domain_.obstacles();
    return obs ? obs->stateRevision() : 0;
}

u64 FlowField::dangerRevision() const { return heedsDanger(view_) ? view_->dangerRevision() : 0; }

float FlowField::dangerOf(u32 n) {
    if (!heedsDanger(view_)) return 1.0f;
    if (n >= dangers_.size()) dangers_.resize(edges_->nodeCount(), 0.0f);
    if (dangers_[n] == 0.0f) dangers_[n] = macroDanger(domain_, *view_, edges_->id(n));
    return dangers_[n];
}

float FlowField::dangerAt(const DVec3& p) const {
    return heedsDanger(view_) ? std::max(1.0f, view_->cellCostMultiplier(domain_.kind(), domain_.memoryCellAt(p))) : 1.0f;
}

bool FlowField::dangerIn(const std::vector<TileKey>& places) const {
    if (!heedsDanger(view_)) return false;
    float cells[64];
    u32 count = 0;
    return std::any_of(places.begin(), places.end(), [&](const TileKey& k) { return placeDangers(domain_, *view_, k, cells, count); });
}

u64 FlowField::dangersAround(const TileFlow& t) const {
    if (!heedsDanger(view_)) return 0;
    std::vector<TileKey> places;
    for (const Seen& s : t.islands) places.push_back(s.id.tile.withLevel(0));
    std::sort(places.begin(), places.end());
    places.erase(std::unique(places.begin(), places.end()), places.end());
    u64 h = 0;
    for (const TileKey& k : places) {
        float cells[64];
        u32 count = 0;
        if (!placeDangers(domain_, *view_, k, cells, count)) continue;
        h = hashCombine(h, TileKeyHash{}(k));
        for (u32 i = 0; i < count; ++i) h = hashCombine(h, std::bit_cast<u32>(cells[i]));
    }
    return h;
}

bool FlowField::stale() const {
    return domainRevision_ != domain_.revision() || obstacleStateRevision_ != obstacleStateRevision() ||
           viewRevision_ != (view_ ? view_->revision() : 0);
}

const FlowField::MacroEntry* FlowField::entry(const MacroNodeId& n) const {
    if (!edges_ || numbering_ != edges_->numbering()) return nullptr;
    const u32 i = edges_->index(n);
    return distOf(i) < 3.0e38f ? &macro_[i] : nullptr;
}

float FlowField::macroDist(const MacroNodeId& n) const {
    const MacroEntry* e = entry(n);
    return e ? e->dist : 3.0e38f;
}

void FlowField::meet(std::vector<std::pair<ObstacleId, bool>>& doors, ObstacleId id) const {
    if (id == kNoObstacle) return;
    for (const auto& [o, b] : doors) {
        if (o == id) return;
    }
    doors.emplace_back(id, blocks(id));
}

bool FlowField::sameDoors(const std::vector<std::pair<ObstacleId, bool>>& doors) const {
    return std::all_of(doors.begin(), doors.end(), [&](const auto& d) { return blocks(d.first) == d.second; });
}

FineNodeRef FlowField::nodeOfGoal() const {
    NavLocation loc;
    return domain_.locate(goal_, 200.0, loc) ? loc.node : FineNodeRef{};
}

bool FlowField::passes(ObstacleId id) {
    if (id == kNoObstacle) return true;
    macroDoors_.emplace_back(id, blocks(id));
    return !macroDoors_.back().second;
}

void FlowField::newMarks() {
    if (++mark_ != 0) return;
    std::fill(marks_.begin(), marks_.end(), 0u);
    mark_ = 1;
}

void FlowField::mark(u32 n) {
    if (n >= marks_.size()) marks_.resize(edges_->nodeCount(), 0u);
    marks_[n] = mark_;
}

void FlowField::clear(u32 n) {
    if (!(distOf(n) < 3.0e38f)) return;
    macro_[n] = MacroEntry{};
    --reached_;
}

void FlowField::computeMacro(u32 maxNodes) {
    if (!edges_) edges_ = std::make_shared<MacroEdgeCache>(domain_, false);
    edges_->sync();
    tiles_.clear();
    maxNodes_ = maxNodes;
    computeWhole();
}

void FlowField::upToDate() {
    domainRevision_ = idsRevision_ = domain_.revision();
    obstacleStateRevision_ = obstacleStateRevision();
    viewRevision_ = view_ ? view_->revision() : 0;
    dangerRevision_ = dangerRevision();
    contentSeen_ = edges_->content();
    exact_ = true;
}

void FlowField::findGoal() {
    MacroNodeId id;
    goalValid_ = domain_.locateMacro(goal_, id);
    goalIndex_ = goalValid_ ? edges_->find(id) : MacroEdgeCache::kNone;
    goalValid_ = goalIndex_ != MacroEdgeCache::kNone;
    goalNode_ = nodeOfGoal();
}

void FlowField::startAtGoal() {
    if (goalIndex_ >= macro_.size()) macro_.resize(edges_->nodeCount());
    MacroEntry& g = macro_[goalIndex_];
    if (!(g.dist < 3.0e38f)) ++reached_;
    g.dist = g.nextDist = 0.0f;
    g.next = goalIndex_;
    g.nextPos = goal_;
    open_.emplace_back(0.0f, goalIndex_);
}

void FlowField::computeWhole() {
    CYI_SCOPE("CyVekyr.FlowField.computeMacro");

    macro_.assign(edges_->nodeCount(), MacroEntry{});
    reached_ = 0;
    macroDoors_.clear();
    dangers_.clear();
    open_.clear();
    numbering_ = edges_->numbering();
    givenUp_ = edges_->givenUp().size();
    findGoal();
    upToDate();
    if (!goalValid_) return;
    startAtGoal();
    spread(false, nullptr);
}

bool FlowField::offer(u32 n, float nd, u32 via, float d, const DVec3& viaPos) {
    if (n >= macro_.size()) macro_.resize(edges_->nodeCount());
    MacroEntry& me = macro_[n];
    if (nd > me.dist || n == goalIndex_) return false;
    // Of two ways of the same length, always the same one, whatever the order in which they are found.
    const bool shorter = nd < me.dist;
    if (!shorter && !(d < me.nextDist || (d == me.nextDist && edges_->id(via) < edges_->id(me.next)))) return false;
    if (!(me.dist < 3.0e38f)) ++reached_;
    me.dist = nd;
    me.nextDist = d;
    me.next = via;
    me.nextPos = viaPos;
    return shorter;
}

void FlowField::spread(bool onlyMarked, std::vector<OpenEntry>* changes) {
    const std::greater<OpenEntry> farther;
    visited_ = 0;
    std::make_heap(open_.begin(), open_.end(), farther);
    while (!open_.empty() && reached_ < maxNodes_) {
        const auto [d, u] = open_.front();
        std::pop_heap(open_.begin(), open_.end(), farther);
        open_.pop_back();
        if (d > distOf(u)) continue;
        const MacroEdgeCache::Node node = edges_->node(u);
        if (!node.exists) continue;
        ++visited_;
        if (!passes(node.obstacle)) continue;
        const DVec3 upos = u == goalIndex_ ? goal_ : node.position;
        for (u32 k = node.begin; k < node.middle; ++k) {
            const MacroEdgeCache::Edge& e = edges_->edge(k);
            if (!passes(e.obstacle) || (onlyMarked && !marked(e.to))) continue;
            const float nd = d + e.cost * edgeDanger(dangerOf(e.to), dangerOf(u)), was = distOf(e.to);
            if (!offer(e.to, nd, u, d, upos)) continue;
            if (changes) changes->emplace_back(was, e.to);
            open_.emplace_back(nd, e.to);
            std::push_heap(open_.begin(), open_.end(), farther);
        }
    }
    open_.clear();
    std::sort(macroDoors_.begin(), macroDoors_.end());
    macroDoors_.erase(std::unique(macroDoors_.begin(), macroDoors_.end()), macroDoors_.end());
}

bool FlowField::sameWay(TileFlow& t) const {
    if (!sameDoors(t.doors)) return false;
    // Every distance moved by the same amount (none where the goal is), within the precision of the floats.
    float shift = 0.0f;
    bool any = t.goal;
    for (const Seen& s : t.islands) {
        const float now = distOf(s.index);
        if ((now < 3.0e38f) != (s.dist < 3.0e38f)) return false;
        if (!(now < 3.0e38f)) continue;
        if (!any) shift = now - s.dist;
        any = true;
        if (cyskalyr::abs((now - s.dist) - shift) > 0.01f + 1.0e-6f * now) return false;
    }
    // An exit leads to an island that is closer to the goal than the one it leaves: the same ones still do.
    for (u32 i = 0; i < t.own; ++i) {
        for (const Seen& s : t.islands) {
            if ((distOf(s.index) < distOf(t.islands[i].index)) != (s.dist < t.islands[i].dist)) return false;
        }
    }
    t.shift = shift;
    return true;
}

bool FlowField::repair(const std::vector<TileKey>& near, u32 limit, std::vector<u32>& places) {
    const bool wasValid = goalValid_;
    const u32 goalWas = goalIndex_;
    findGoal();
    if (goalValid_ != wasValid || goalIndex_ != goalWas) return false;
    // Every edge that changed joins two of the places `near`. Their nodes, then all those that go through them.
    std::vector<OpenEntry> affected; // with the distance before
    u32 reached = 0;
    newMarks();
    const auto add = [&](u32 n) {
        if (marked(n)) return;
        mark(n);
        affected.emplace_back(distOf(n), n);
        if (affected.back().first < 3.0e38f) ++reached;
    };
    for (const TileKey& k : near) {
        const u32 p = edges_->placeIndex(k);
        if (p == MacroEdgeCache::kNone) continue;
        const MacroEdgeCache::Place& place = edges_->places()[p];
        for (u32 i = 0; i < place.capacity; ++i) add(place.first + i);
    }
    for (std::size_t i = 0; i < affected.size(); ++i) {
        if (reached > limit) return false;
        const auto [was, u] = affected[i];
        if (!(was < 3.0e38f)) continue;
        const MacroEdgeCache::Node node = edges_->node(u);
        for (u32 k = node.begin; k < node.middle; ++k) {
            const u32 to = edges_->edge(k).to;
            if (distOf(to) < 3.0e38f && macro_[to].next == u) add(to);
        }
    }
    const std::size_t count = affected.size();
    for (const auto& [was, n] : affected) clear(n);
    open_.clear();
    if (goalValid_ && marked(goalIndex_)) startAtGoal();
    // The ways that lead from them straight to a node that keeps its distance.
    for (std::size_t i = 0; i < count; ++i) {
        const u32 n = affected[i].second;
        const MacroEdgeCache::Node node = edges_->node(n);
        if (!node.exists || n == goalIndex_) continue;
        for (u32 k = node.middle; k < node.end; ++k) {
            const u32 to = edges_->edge(k).to;
            const float d = distOf(to);
            if (marked(to) || !(d < 3.0e38f)) continue;
            const MacroEdgeCache::Node next = edges_->node(to);
            if (!next.exists || !passes(next.obstacle)) continue;
            for (u32 b = next.begin; b < next.middle; ++b) {
                const MacroEdgeCache::Edge& e = edges_->edge(b);
                if (e.to != n || !passes(e.obstacle)) continue;
                (void)offer(n, d + e.cost * edgeDanger(dangerOf(n), dangerOf(to)), to, d, to == goalIndex_ ? goal_ : next.position);
            }
        }
        if (distOf(n) < 3.0e38f) open_.emplace_back(distOf(n), n);
    }
    // Stops at the nodes that keep their distance, unless the new way is shorter.
    spread(false, &affected);
    for (const auto& [was, n] : affected) {
        if (distOf(n) == was || edges_->placeOfNode(n) == MacroEdgeCache::kNone) continue;
        places.push_back(edges_->placeOfNode(n));
        const MacroEdgeCache::Node node = edges_->node(n);
        for (u32 k = node.begin; k < node.middle; ++k) places.push_back(edges_->placeOfNode(edges_->edge(k).to));
    }
    std::sort(places.begin(), places.end());
    places.erase(std::unique(places.begin(), places.end()), places.end());
    upToDate();
    return reached_ < maxNodes_;
}

void FlowField::patch(const std::vector<TileKey>& near) {
    newMarks();
    const auto nodesOf = [&](const TileKey& k, const auto& fn) {
        const u32 p = edges_->placeIndex(k);
        if (p == MacroEdgeCache::kNone) return;
        const MacroEdgeCache::Place& place = edges_->places()[p];
        for (u32 i = 0; i < place.capacity; ++i) fn(place.first + i);
    };
    for (const TileKey& k : near) {
        if (domain_.tileRevision(k) <= idsRevision_) continue;
        nodesOf(k, [&](u32 n) {
            clear(n);
            mark(n);
        });
    }
    exact_ = false;
    idsRevision_ = domain_.revision();
    findGoal();
    open_.clear();
    if (goalValid_ && marked(goalIndex_)) startAtGoal();
    for (const TileKey& k : near) {
        nodesOf(k, [&](u32 n) {
            if (!marked(n) && distOf(n) < 3.0e38f) open_.emplace_back(distOf(n), n);
        });
    }
    spread(true, nullptr);
}

bool FlowField::followNumbers() {
    const std::vector<std::pair<u32, u32>>& givenUp = edges_->givenUp();
    if (numbering_ != edges_->numbering()) {
        const bool known = numbering_ + 1 == edges_->numbering();
        const std::vector<u32>& moved = edges_->moved();
        std::vector<MacroEntry> now(edges_->nodeCount());
        std::size_t reached = 0;
        for (std::size_t i = 0; known && i < macro_.size(); ++i) {
            if (!(macro_[i].dist < 3.0e38f) || moved[i] == MacroEdgeCache::kNone) continue;
            MacroEntry& e = now[moved[i]] = macro_[i];
            e.next = moved[e.next];
            ++reached;
        }
        macro_.swap(now);
        dangers_.clear();
        reached_ = reached;
        goalIndex_ = known && goalValid_ ? moved[goalIndex_] : MacroEdgeCache::kNone;
        for (auto& [k, t] : tiles_) {
            for (Seen& s : t.islands) s.index = edges_->index(s.id);
        }
        numbering_ = edges_->numbering();
        givenUp_ = 0;
        if (!known) {
            givenUp_ = givenUp.size();
            return false;
        }
    }
    for (; givenUp_ < givenUp.size(); ++givenUp_) {
        for (u32 i = 0; i < givenUp[givenUp_].second; ++i) clear(givenUp[givenUp_].first + i);
    }
    return true;
}

u32 FlowField::refresh(u32 budget, std::vector<TileKey>& again, std::vector<TileKey>& later) {
    std::vector<TileKey> near; // places whose nodes or edges may have changed
    const bool known = domain_.changedPlacesSince(idsRevision_, near) && followNumbers();
    using Tiles = std::unordered_map<TileKey, TileFlow, TileKeyHash>;
    const auto outdate = [&](Tiles::iterator it) {
        if (it->second.outdated) return;
        it->second.outdated = true;
        later.push_back(it->first);
    };
    const auto follow = [&](Tiles::iterator it) {
        if (domain_.tileRevision(it->first) > idsRevision_) {
            again.push_back(it->first);
            return tiles_.erase(it);
        }
        outdate(it);
        return std::next(it);
    };
    const auto at = [&](const TileKey& place, const auto& fn) {
        for (cysokl::u8 level = 0; level <= domain_.maxLevel(); ++level) {
            const auto it = tiles_.find(place.withLevel(level));
            if (it != tiles_.end()) fn(it);
        }
    };
    const auto outdateGoal = [&](const FineNodeRef& was) {
        if (goalNode_ == was) return;
        if (was.valid()) at(was.tile, outdate);
        if (goalNode_.valid()) at(goalNode_.tile, outdate);
    };
    const FineNodeRef goalWas = goalNode_;
    if (known) {
        for (const TileKey& k : near) at(k, [&](Tiles::iterator it) { (void)follow(it); });
    } else {
        for (auto it = tiles_.begin(); it != tiles_.end();) it = follow(it);
    }
    const bool sameDangers = dangerRevision_ == dangerRevision();
    if (obstacleStateRevision_ != obstacleStateRevision() || viewRevision_ != (view_ ? view_->revision() : 0)) {
        for (auto it = tiles_.begin(); it != tiles_.end(); ++it) {
            if (!sameDoors(it->second.doors) || (!sameDangers && it->second.dangers != dangersAround(it->second))) outdate(it);
        }
    }
    if (!sameDangers || !known) dangers_.clear();
    for (const TileKey& k : near) { // islands may reach other cells now
        const u32 p = edges_->placeIndex(k);
        if (p == MacroEdgeCache::kNone) continue;
        const MacroEdgeCache::Place& place = edges_->places()[p];
        for (u32 i = place.first; i < place.first + place.capacity && i < dangers_.size(); ++i) dangers_[i] = 0.0f;
    }
    const bool sameGraph = exact_ && known && sameDangers && sameDoors(macroDoors_);
    if (sameGraph && contentSeen_ == edges_->content() && !dangerIn(near)) { // the change does not touch the macro graph
        goalNode_ = nodeOfGoal();
        upToDate();
        outdateGoal(goalWas);
        return 0;
    }
    std::vector<u32> places;
    const u32 half = static_cast<u32>(reached_ / 2);
    if (sameGraph && repair(near, std::min(half, std::max(budget, kAlwaysRepaired)), places)) {
        for (const u32 p : places) {
            at(edges_->places()[p].key, [&](Tiles::iterator it) {
                if (!it->second.outdated && !sameWay(it->second)) outdate(it);
            });
        }
        outdateGoal(goalWas);
        return visited_;
    }
    if (known && budget < reached_) {
        patch(near);
        outdateGoal(goalWas);
        return 0;
    }
    computeWhole();
    for (auto it = tiles_.begin(); it != tiles_.end(); ++it) {
        if (!it->second.outdated && !sameWay(it->second)) outdate(it);
    }
    outdateGoal(goalWas);
    return visited_;
}

bool FlowField::computeTile(const TileKey& tile) {
    CYI_SCOPE("CyVekyr.FlowField.computeTile");

    tiles_.erase(tile);
    if (!domain_.isTileBuilt(tile)) return false;
    std::vector<FineNodeRef> nodes;
    domain_.fineNodesInBox(domain_.tileBounds(tile), tile.level, nodes);
    nodes.erase(std::remove_if(nodes.begin(), nodes.end(), [&](const FineNodeRef& n) { return n.tile != tile; }), nodes.end());
    if (nodes.empty()) return false;
    u32 maxIdx = 0;
    for (const auto& n : nodes) maxIdx = std::max(maxIdx, n.node);
    TileFlow tf;
    tf.target.assign(maxIdx + 1, DVec3{});
    tf.dist.assign(maxIdx + 1, 3.0e38f);
    // An agent never enters an island farther from the goal than its own on the macro graph: the pair (macro
    // distance, fine distance) always decreases, so the field has no loop and no local minimum.
    std::vector<u32> island(maxIdx + 1, 0);
    std::vector<float> islandDist(maxIdx + 1, 3.0e38f);
    const auto distanceOf = [&](const MacroNodeId& mn) {
        for (const Seen& s : tf.islands) {
            if (s.id == mn) return s.dist;
        }
        tf.islands.push_back({mn, edges_ ? edges_->index(mn) : MacroEdgeCache::kNone, macroDist(mn)});
        return tf.islands.back().dist;
    };
    for (const FineNodeRef& n : nodes) {
        const MacroNodeId mn = domain_.macroNodeOf(n);
        island[n.node] = mn.island;
        islandDist[n.node] = distanceOf(mn);
        meet(tf.doors, domain_.fineNodeObstacle(n));
    }
    tf.own = static_cast<u32>(tf.islands.size());
    tf.goal = goalNode_.valid() && goalNode_.tile == tile;
    std::vector<FineNodeRef> linkTo(maxIdx + 1); // landing node when the way on is an off-mesh link
    const auto aim = [&](u32 n, float dist, const FineNodeRef& next, const DVec3& point, const FineEdge& e) {
        tf.dist[n] = dist;
        tf.target[n] = point;
        linkTo[n] = (e.flags & FineEdge_OffMesh) != 0 ? next : FineNodeRef{};
    };
    using E = std::pair<float, u32>;
    std::priority_queue<E, std::vector<E>, std::greater<E>> open;
    std::vector<FineEdge> edges;
    bool any = false;
    for (const FineNodeRef& n : nodes) {
        if (blocks(domain_.fineNodeObstacle(n))) continue;
        if (goalNode_.valid() && n == goalNode_) {
            tf.dist[n.node] = 0.0f;
            tf.target[n.node] = goal_;
            open.push({0.0f, n.node});
            any = true;
            continue;
        }
        edges.clear();
        domain_.fineNeighbors(n, edges);
        for (const FineEdge& e : edges) { // exits; the islands of this tile are linked by the search below
            if (e.to.tile == tile) continue;
            meet(tf.doors, e.obstacle);
            const float d2 = distanceOf(domain_.macroNodeOf(e.to));
            if (blocks(e.obstacle)) continue;
            if (!(d2 < islandDist[n.node])) continue;
            const float c = e.cost * dangerAt(domain_.fineNodePosition(e.to)) + d2;
            if (c < tf.dist[n.node]) {
                aim(n.node, c, e.to, domain_.fineNodePosition(e.to), e);
                any = true;
            }
        }
        if (tf.dist[n.node] < 3.0e38f) open.push({tf.dist[n.node], n.node});
    }
    if (!any) return false;
    while (!open.empty()) {
        const auto [d, u] = open.top();
        open.pop();
        if (d > tf.dist[u]) continue;
        const FineNodeRef uref{tile, u};
        const DVec3 upos = (goalNode_.valid() && uref == goalNode_) ? goal_ : domain_.fineNodePosition(uref);
        const float danger = dangerAt(domain_.fineNodePosition(uref));
        edges.clear();
        domain_.fineIncoming(uref, edges);
        for (const FineEdge& e : edges) {
            if (e.to.tile != tile || e.to.node > maxIdx) continue;
            if (blocks(e.obstacle)) continue;
            if (island[e.to.node] != island[u] && !(islandDist[u] < islandDist[e.to.node])) continue;
            const float nd = d + e.cost * danger;
            if (nd < tf.dist[e.to.node]) {
                aim(e.to.node, nd, uref, upos, e);
                open.push({nd, e.to.node});
            }
        }
    }
    for (u32 n = 0; n <= maxIdx; ++n) {
        const FineNodeRef from{tile, n};
        DVec3 start, end;
        if (!linkTo[n].valid() || !domain_.offMeshHop(from, linkTo[n], start, end)) continue;
        if (tf.hop.empty()) tf.hop.assign(maxIdx + 1, 0);
        tf.hops.push_back({domain_.closestPointOnNode(from, start), domain_.closestPointOnNode(linkTo[n], end)});
        tf.hop[n] = static_cast<u32>(tf.hops.size());
        tf.target[n] = tf.hops.back().from;
    }
    tf.dangers = dangersAround(tf);
    tiles_[tile] = std::move(tf);
    return true;
}

void FlowField::computedTiles(std::vector<TileKey>& out) const {
    const auto first = static_cast<std::ptrdiff_t>(out.size());
    for (const auto& [k, t] : tiles_) out.push_back(k);
    std::sort(out.begin() + first, out.end());
}

u32 FlowField::computeAllBuiltTiles() {
    std::vector<TileKey> keys;
    domain_.builtTiles(keys);
    u32 n = 0;
    for (const TileKey& k : keys) n += computeTile(k) ? 1u : 0u;
    return n;
}

bool FlowField::direction(const DVec3& p, const FineNodeRef& node, DVec3& dir, bool& tileMissing) const {
    tileMissing = false;
    if (node.valid()) {
        auto it = tiles_.find(node.tile);
        if (it != tiles_.end() && node.node < it->second.dist.size() && it->second.dist[node.node] < 3.0e38f) {
            dir = normalizeOr(it->second.target[node.node] - p, DVec3{}, 1e-300);
            if (lengthSquared(dir) == 0.0) dir = normalizeOr(goal_ - p, DVec3{}, 1e-300);
            return true;
        }
        tileMissing = it == tiles_.end();
        if (const MacroEntry* e = entry(domain_.macroNodeOf(node))) {
            dir = normalizeOr(e->nextPos - p, DVec3{}, 1e-300);
            return true;
        }
    }
    // Over a tile that is not built (far agents): the macro route through its unknown node.
    if (!node.valid()) {
        const TileKey place = domain_.tileAt(p, 0);
        const MacroEntry* e = domain_.bestBuiltLevel(place) == 0xFF ? entry(MacroNodeId{place, kUnknownIsland}) : nullptr;
        if (e) {
            dir = normalizeOr(e->nextPos - p, DVec3{}, 1e-300);
            return true;
        }
    }
    dir = normalizeOr(goal_ - p, DVec3{}, 1e-300);
    return false;
}

bool FlowField::linkAt(const FineNodeRef& node, DVec3& from, DVec3& to) const {
    if (!node.valid()) return false;
    const auto it = tiles_.find(node.tile);
    if (it == tiles_.end() || node.node >= it->second.hop.size() || it->second.hop[node.node] == 0) return false;
    const Hop& h = it->second.hops[it->second.hop[node.node] - 1];
    from = h.from;
    to = h.to;
    return true;
}

float FlowField::distanceToGoal(const FineNodeRef& node) const {
    const auto it = tiles_.find(node.tile);
    if (it != tiles_.end() && node.node < it->second.dist.size() && it->second.dist[node.node] < 3.0e38f) {
        return it->second.dist[node.node] + it->second.shift;
    }
    const float d = macroDist(domain_.macroNodeOf(node));
    return d < 3.0e38f ? d : -1.0f;
}

// ---------------------------------------------------------------------------------------------
FlowFieldManager::FlowFieldManager() { reserveRequests(4096); }
FlowFieldManager::~FlowFieldManager() = default;

std::shared_ptr<MacroEdgeCache> FlowFieldManager::edgesOf(const INavDomain& domain) const {
    for (const auto& f : fields_) {
        if (&f->domain_ == &domain) return f->edges_;
    }
    return std::make_shared<MacroEdgeCache>(domain, false);
}

FlowFieldId FlowFieldManager::create(const INavDomain& domain, const DVec3& goal, const INavKnowledgeView* view) {
    CYI_SCOPE("CyVekyr.FlowFieldManager.create");

    auto f = std::make_unique<FlowField>(domain, goal, view);
    f->edges_ = edgesOf(domain);
    f->computeMacro();
    fields_.push_back(std::move(f));
    return static_cast<FlowFieldId>(fields_.size());
}

FlowField* FlowFieldManager::get(FlowFieldId id) {
    return (id == kNoFlowField || id > fields_.size()) ? nullptr : fields_[id - 1].get();
}
const FlowField* FlowFieldManager::get(FlowFieldId id) const {
    return (id == kNoFlowField || id > fields_.size()) ? nullptr : fields_[id - 1].get();
}

void FlowFieldManager::reserveRequests(u32 capacity) {
    ring_ = std::make_unique<Request[]>(capacity);
    ringCapacity_ = capacity;
    ringCount_.store(0);
}

void FlowFieldManager::requestTile(FlowFieldId id, const TileKey& tile) const noexcept {
    const u32 slot = ringCount_.fetch_add(1, std::memory_order_relaxed);
    if (slot < ringCapacity_) ring_[slot] = Request{id, tile};
}

u32 FlowFieldManager::processRequests(u32 maxTiles) {
    CYI_SCOPE("CyVekyr.FlowFieldManager.processRequests");

    const u32 n = std::min(ringCount_.load(), ringCapacity_);
    std::vector<std::pair<FlowFieldId, TileKey>> reqs;
    reqs.reserve(n + refreshed_.size());
    for (const Request& r : refreshed_) reqs.emplace_back(r.id, r.tile);
    refreshed_.clear();
    for (u32 i = 0; i < n; ++i) reqs.emplace_back(ring_[i].id, ring_[i].tile);
    ringCount_.store(0);
    std::sort(reqs.begin(), reqs.end(), [](const auto& a, const auto& b) {
        if (a.first != b.first) return a.first < b.first;
        return a.second < b.second;
    });
    reqs.erase(std::unique(reqs.begin(), reqs.end()), reqs.end());
    u32 done = 0;
    for (const auto& [id, tile] : reqs) {
        FlowField* f = get(id);
        if (!f || f->hasTile(tile)) continue;
        if (done >= maxTiles) {
            refreshed_.push_back(Request{id, tile});
            continue;
        }
        if (f->computeTile(tile)) ++done;
    }
    // Agents still follow these ones: when there is time, in the order they were found.
    for (u32 tried = done; tried < maxTiles && !outdated_.empty();) {
        const Request r = outdated_.front();
        outdated_.pop_front();
        FlowField* f = get(r.id);
        const auto it = f->tiles_.find(r.tile);
        if (it == f->tiles_.end() || !it->second.outdated) continue; // dropped or computed since
        ++tried;
        if (f->computeTile(r.tile)) ++done;
    }
    return done;
}

u32 FlowFieldManager::refreshStale(u32 maxMacroNodes) {
    CYI_SCOPE("CyVekyr.FlowFieldManager.refreshStale");

    u32 n = 0;
    std::size_t nodes = 0;
    std::vector<TileKey> again, later;
    const std::size_t count = fields_.size(), first = next_ < count ? next_ : 0;
    std::size_t waiting = count;
    for (std::size_t k = 0; k < count; ++k) {
        const std::size_t i = (first + k) % count;
        FlowField& f = *fields_[i];
        if (!f.stale()) continue;
        f.edges_->sync();
        again.clear();
        later.clear();
        // The first field always gets through, whatever its size.
        const u32 budget = nodes == 0 ? 0xFFFFFFFFu : static_cast<u32>(maxMacroNodes - std::min<std::size_t>(nodes, maxMacroNodes));
        nodes += f.refresh(budget, again, later);
        const FlowFieldId id = static_cast<FlowFieldId>(i + 1);
        std::sort(later.begin(), later.end());
        for (const TileKey& t : again) refreshed_.push_back(Request{id, t});
        for (const TileKey& t : later) outdated_.push_back(Request{id, t});
        if (f.stale()) {
            if (waiting == count) waiting = i;
        } else {
            ++n;
        }
    }
    next_ = waiting == count ? 0 : waiting; // the first one that had to wait goes first next time
    return n;
}

} // namespace cyvekyr
