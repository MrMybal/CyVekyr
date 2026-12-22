// Hierarchical flow fields.
#include <CyInsightLib/Macros.hpp>

#include "cyvekyr/pathfinding/FlowField.h"

#include "cyvekyr/domains/DynamicObstacle.h"

#include <algorithm>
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

bool FlowField::stale() const {
    return domainRevision_ != domain_.revision() || obstacleStateRevision_ != obstacleStateRevision() ||
           viewRevision_ != (view_ ? view_->revision() : 0);
}

float FlowField::macroDist(const MacroNodeId& n) const {
    auto it = macro_.find(n);
    return it == macro_.end() ? 3.0e38f : it->second.dist;
}

void FlowField::computeMacro(u32 maxNodes) {
    CYI_SCOPE("CyVekyr.FlowField.computeMacro");

    macro_.clear();
    tiles_.clear();
    domainRevision_ = domain_.revision();
    obstacleStateRevision_ = obstacleStateRevision();
    viewRevision_ = view_ ? view_->revision() : 0;
    goalValid_ = domain_.locateMacro(goal_, goalMacro_);
    NavLocation loc;
    goalNode_ = domain_.locate(goal_, 200.0, loc) ? loc.node : FineNodeRef{};
    if (!goalValid_) return;
    using E = std::pair<float, MacroNodeId>;
    auto cmp = [](const E& a, const E& b) {
        if (a.first != b.first) return a.first > b.first;
        return b.second < a.second;
    };
    std::priority_queue<E, std::vector<E>, decltype(cmp)> open(cmp);
    MacroEntry g;
    g.dist = 0.0f;
    g.nextPos = goal_;
    macro_[goalMacro_] = g;
    open.push({0.0f, goalMacro_});
    std::vector<MacroEdge> edges;
    while (!open.empty() && macro_.size() < maxNodes) {
        const auto [d, u] = open.top();
        open.pop();
        if (d > macroDist(u)) continue;
        const MacroNodeInfo ui = domain_.macroNodeInfo(u);
        if (!ui.exists || blocks(ui.obstacle)) continue;
        const DVec3 upos = u == goalMacro_ ? goal_ : ui.position;
        edges.clear();
        domain_.macroIncoming(u, edges);
        for (const MacroEdge& e : edges) {
            if (blocks(e.obstacle)) continue;
            const float nd = d + e.cost;
            auto it = macro_.find(e.to);
            if (it != macro_.end() && it->second.dist <= nd) continue;
            MacroEntry me;
            me.dist = nd;
            me.nextPos = upos;
            macro_[e.to] = me;
            open.push({nd, e.to});
        }
    }
}

bool FlowField::computeTile(const TileKey& tile) {
    CYI_SCOPE("CyVekyr.FlowField.computeTile");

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
    for (const FineNodeRef& n : nodes) {
        const MacroNodeId mn = domain_.macroNodeOf(n);
        island[n.node] = mn.island;
        islandDist[n.node] = macroDist(mn);
    }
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
            if (e.to.tile == tile || blocks(e.obstacle)) continue;
            const float d2 = macroDist(domain_.macroNodeOf(e.to));
            if (!(d2 < islandDist[n.node])) continue;
            const float c = e.cost + d2;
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
        edges.clear();
        domain_.fineIncoming(uref, edges);
        for (const FineEdge& e : edges) {
            if (e.to.tile != tile || e.to.node > maxIdx) continue;
            if (blocks(e.obstacle)) continue;
            if (island[e.to.node] != island[u] && !(islandDist[u] < islandDist[e.to.node])) continue;
            const float nd = d + e.cost;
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
        const MacroNodeId mn = domain_.macroNodeOf(node);
        auto mit = macro_.find(mn);
        if (mit != macro_.end()) {
            dir = normalizeOr((mn == goalMacro_ ? goal_ : mit->second.nextPos) - p, DVec3{}, 1e-300);
            return true;
        }
    }
    // Over a tile that is not built (far agents): the macro route through its unknown node.
    if (!node.valid()) {
        const TileKey place = domain_.tileAt(p, 0);
        const auto mit = domain_.bestBuiltLevel(place) == 0xFF ? macro_.find(MacroNodeId{place, kUnknownIsland}) : macro_.end();
        if (mit != macro_.end()) {
            dir = normalizeOr((mit->first == goalMacro_ ? goal_ : mit->second.nextPos) - p, DVec3{}, 1e-300);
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
    auto it = tiles_.find(node.tile);
    if (it != tiles_.end() && node.node < it->second.dist.size() && it->second.dist[node.node] < 3.0e38f) return it->second.dist[node.node];
    const float d = macroDist(domain_.macroNodeOf(node));
    return d < 3.0e38f ? d : -1.0f;
}

// ---------------------------------------------------------------------------------------------
FlowFieldManager::FlowFieldManager() { reserveRequests(4096); }
FlowFieldManager::~FlowFieldManager() = default;

FlowFieldId FlowFieldManager::create(const INavDomain& domain, const DVec3& goal, const INavKnowledgeView* view) {
    CYI_SCOPE("CyVekyr.FlowFieldManager.create");

    auto f = std::make_unique<FlowField>(domain, goal, view);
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
        if (done >= maxTiles) break;
        FlowField* f = get(id);
        if (!f || f->hasTile(tile)) continue;
        if (f->computeTile(tile)) ++done;
    }
    return done;
}

u32 FlowFieldManager::refreshStale() {
    CYI_SCOPE("CyVekyr.FlowFieldManager.refreshStale");

    u32 n = 0;
    std::vector<TileKey> tiles;
    for (std::size_t i = 0; i < fields_.size(); ++i) {
        FlowField& f = *fields_[i];
        if (!f.stale()) continue;
        tiles.clear();
        f.computedTiles(tiles);
        f.computeMacro();
        for (const TileKey& t : tiles) refreshed_.push_back(Request{static_cast<FlowFieldId>(i + 1), t});
        ++n;
    }
    return n;
}

} // namespace cyvekyr
