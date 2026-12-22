// HPA* macro search, connectivity components, FastEstimate probe and the time-sliced PathQueue.
#include <CyInsightLib/Macros.hpp>

#include "cyvekyr/pathfinding/FastEstimate.h"
#include "cyvekyr/pathfinding/HpaGraph.h"
#include "cyvekyr/pathfinding/PathQueue.h"

#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/geometry/GravityField.h"
#include "pathfinding/MacroDanger.h"
#include "pathfinding/MacroEdgeCache.h"

#include <cyskalyr/core/Math.h>
#include <algorithm>

using cysokl::u8;
using cysokl::u32;
using cysokl::u64;
using cyskalyr::Vec3;
using cyskalyr::DVec3;

namespace cyvekyr {

// =============================================================================================
// HpaGraph
// =============================================================================================
HpaGraph::HpaGraph(const INavDomain& domain)
    : domain_(domain), edges_(std::make_unique<MacroEdgeCache>(domain, true)) {}
HpaGraph::~HpaGraph() = default;

bool HpaGraph::tileKnown(const TileKey& tile, const INavKnowledgeView* view) const {
    if (!view || view->knowsStaticMap()) return true;
    return view->knownCellCount(domain_.kind(), tile.withLevel(0)) * 2 >= domain_.memoryCellsPerTile();
}

MacroNodeId HpaGraph::beliefNode(const MacroNodeId& node, const INavKnowledgeView* view) const {
    if (node.isUnknown()) return MacroNodeId{node.tile.withLevel(0), kUnknownIsland};
    if (!tileKnown(node.tile, view)) return MacroNodeId{node.tile.withLevel(0), kUnknownIsland};
    return node;
}

MacroNodeId HpaGraph::departureNode(const DVec3& from, const MacroNodeId& node, const INavKnowledgeView* view, double reach) const {
    if (node.isUnknown() || !tileKnown(node.tile, view)) return node;
    const ObstacleId o = domain_.macroNodeInfo(node).obstacle;
    if (o == kNoObstacle || !domain_.obstacleBlocks(o, view)) return node;
    NavLocation free;
    return domain_.locateFree(from, reach, view, free) ? domain_.macroNodeOf(free.node) : node;
}

namespace {
struct Dsu {
    std::vector<u32> p;
    explicit Dsu(std::size_t n) : p(n) {
        for (std::size_t i = 0; i < n; ++i) p[i] = static_cast<u32>(i);
    }
    u32 find(u32 x) {
        while (p[x] != x) x = p[x] = p[p[x]];
        return x;
    }
    void unite(u32 a, u32 b) {
        a = find(a);
        b = find(b);
        if (a != b) p[std::max(a, b)] = std::min(a, b);
    }
};
} // namespace

bool HpaGraph::updateComponents() {
    CYI_SCOPE("CyVekyr.HpaGraph.updateComponents");

    const DynamicObstacleSet* obs = domain_.obstacles();
    const u64 stateRev = obs ? obs->stateRevision() : 0;
    if (domainRevisionSeen_ == domain_.revision() && obstacleStateSeen_ == stateRev) return false;
    const bool stateChanged = obstacleStateSeen_ != stateRev;
    domainRevisionSeen_ = domain_.revision();
    obstacleStateSeen_ = stateRev;
    edges_->sync();
    if (!stateChanged && structureSeen_ == edges_->structure()) return false;
    structureSeen_ = edges_->structure();
    const u32 count = edges_->nodeCount(); // 0 = virtual unknown
    Dsu dsS(count), dsD(count), dsB(count);
    const std::size_t places = edges_->places().size();
    for (std::size_t p = 0; p < places; ++p) {
        const MacroEdgeCache::Place place = edges_->places()[p];
        if (!place.built) continue;
        for (u32 i = place.first; i < place.first + place.count; ++i) {
            const MacroEdgeCache::Node node = edges_->node(i);
            const bool selfBlocks = domain_.obstacleBlocks(node.obstacle, nullptr);
            const auto joins = [&](u32 begin, u32 end, u32 backBegin, u32 backEnd) {
                for (u32 k = begin; k < end; ++k) {
                    const MacroEdgeCache::Edge& e = edges_->edge(k);
                    const u32 j = edges_->places()[edges_->placeOfNode(e.to)].built ? e.to : 0u;
                    dsS.unite(i, j);
                    bool bothWays = (e.flags & MacroEdge_OffMesh) == 0;
                    for (u32 b = backBegin; b < backEnd && !bothWays; ++b) bothWays = edges_->edge(b).to == e.to;
                    if (j != 0 && bothWays) dsB.unite(i, j);
                    if (selfBlocks || domain_.obstacleBlocks(e.obstacle, nullptr)) continue;
                    if (j != 0 && domain_.obstacleBlocks(edges_->node(j).obstacle, nullptr)) continue;
                    dsD.unite(i, j);
                }
            };
            joins(node.middle, node.end, node.begin, node.middle);
            joins(node.begin, node.middle, node.middle, node.end); // a one-way link from unbuilt territory
        }
    }
    compStatic_.resize(count);
    compDynamic_.resize(count);
    compBuilt_.resize(count);
    for (u32 i = 0; i < count; ++i) {
        compStatic_[i] = dsS.find(i); // root 0 == kUnknownComponent
        compDynamic_[i] = dsD.find(i);
        compBuilt_[i] = dsB.find(i);
    }
    ++compRevision_;
    return true;
}

u32 HpaGraph::indexOf(const MacroNodeId& node) const {
    if (node.isUnknown()) return 0;
    const u32 i = edges_->index(node);
    return i == MacroEdgeCache::kNone ? 0u : i;
}

u32 HpaGraph::componentOf(const MacroNodeId& node, bool withObstacles) const {
    if (node.isUnknown()) return kUnknownComponent;
    const u32 i = indexOf(node);
    if (i == 0 || i >= compStatic_.size()) return kNoComponent;
    return withObstacles ? compDynamic_[i] : compStatic_[i];
}

bool HpaGraph::definitelyDisconnected(const MacroNodeId& a, const MacroNodeId& b, bool withObstacles) const {
    if (domainRevisionSeen_ != domain_.revision()) return false; // stale: never claim certainty
    const DynamicObstacleSet* obs = domain_.obstacles();
    if (withObstacles && obs && obs->stateRevision() != obstacleStateSeen_) return false;
    const u32 ca = componentOf(a, withObstacles), cb = componentOf(b, withObstacles);
    if (ca == kNoComponent || cb == kNoComponent) return false;
    return ca != cb;
}

bool HpaGraph::knownConnected(const MacroNodeId& a, const MacroNodeId& b) const {
    if (domainRevisionSeen_ != domain_.revision() || a.isUnknown() || b.isUnknown()) return false;
    const u32 ia = indexOf(a), ib = indexOf(b);
    return ia != 0 && ib != 0 && std::max(ia, ib) < compBuilt_.size() && compBuilt_[ia] == compBuilt_[ib];
}

// ---------------------------------------------------------------------------------------------
bool HpaGraph::Search::isUnknownForView(const MacroNodeId& n) const { return n.isUnknown(); }

DVec3 HpaGraph::Search::pos(const MacroNodeId& n) const {
    if (n == startNode_) return p_.start;
    if (n == goalNode_) return p_.goal;
    return g_->domain_.macroNodeInfo(n).position;
}

void HpaGraph::Search::begin(const HpaGraph& graph, const MacroSearchParams& params) {
    g_ = &graph;
    p_ = params;
    nodes_.clear();
    while (!open_.empty()) open_.pop();
    path_ = MacroPath{};
    order_ = 0;
    domainRevision_ = graph.domain_.revision();
    restarts_ = 0;
    MacroNodeId s, t;
    if (!graph.domain_.locateMacro(params.start, s) || !graph.domain_.locateMacro(params.goal, t)) {
        status_ = SearchStatusMacro::Failed;
        return;
    }
    s = graph.departureNode(params.start, s, params.view);
    startNode_ = graph.beliefNode(s, params.view);
    goalNode_ = graph.beliefNode(t, params.view);
    NodeData& d = nodes_[startNode_];
    d.g = 0.0;
    d.parent = startNode_;
    open_.push({distance(params.start, params.goal), order_++, startNode_});
    status_ = SearchStatusMacro::Running;
}

float HpaGraph::Search::dangerOf(const MacroNodeId& n) {
    if (!heedsDanger(p_.view)) return 1.0f;
    float& danger = nodes_[n].danger;
    if (danger == 0.0f) danger = macroDanger(g_->domain_, *p_.view, n);
    return danger;
}

void HpaGraph::Search::neighbors(const MacroNodeId& n, std::vector<MacroEdge>& out) {
    const INavDomain& d = g_->domain_;
    const INavKnowledgeView* view = p_.view;
    const float unk = view ? view->unknownCostMultiplier() : p_.unknownCostMultiplier;
    scratch_.clear();
    d.macroNeighbors(n, scratch_);
    const DVec3 self = pos(n);
    auto banned = [&](const MacroNodeId& m) {
        return std::find(p_.banned.begin(), p_.banned.end(), m) != p_.banned.end();
    };
    const DVec3 center = d.macroNodeInfo(n).position;
    // `extra`: what the edge costs beyond its length.
    auto pushEdge = [&](const MacroNodeId& to, u8 flags, ObstacleId obstacle, float extra) {
        if (to == n || banned(to)) return;
        const bool unknown = n.isUnknown() || to.isUnknown();
        const float base = static_cast<float>(distance(self, pos(to))) + extra;
        const MacroEdge edge{to, base * (unknown ? unk : edgeDanger(dangerOf(n), dangerOf(to))),
                             static_cast<u8>(flags | (unknown ? MacroEdge_Estimated : 0)), obstacle};
        for (auto& e : out) {
            if (e.to != to) continue;
            if (edge.cost < e.cost) e = edge;
            return;
        }
        out.push_back(edge);
    };
    for (const MacroEdge& e : scratch_) {
        if (e.obstacle != kNoObstacle && d.obstacleBlocks(e.obstacle, view)) continue;
        const MacroNodeId to = g_->beliefNode(e.to, view);
        if (!to.isUnknown()) {
            const ObstacleId o = d.macroNodeInfo(to).obstacle;
            if (o != kNoObstacle && d.obstacleBlocks(o, view)) continue;
        }
        pushEdge(to, e.flags, e.obstacle, std::max(0.0f, e.cost - static_cast<float>(distance(center, d.macroNodeInfo(e.to).position))));
    }
    // Freespace jump through contiguous unknown territory toward the goal.
    if (p_.allowUnknownJumps && n.isUnknown() && d.kind() != LocomotionDomain::Surface) {
        // One sample per tile along the line (world bounds are convex: only the end points need
        // the in-world test). Cost ~0.1 us per tile, so a 20 km jump stays well under 0.1 ms.
        const double step = d.tileSize(0);
        const double len = distance(self, p_.goal);
        const u32 samples = static_cast<u32>(std::min(8192.0, cyskalyr::ceil(len / step)));
        MacroNodeId last = n;
        bool reachedGoal = d.tileInWorld(d.tileAt(p_.goal, 0));
        for (u32 i = 1; i <= samples && reachedGoal; ++i) {
            const DVec3 q = lerp(self, p_.goal, static_cast<double>(i) / samples);
            const TileKey place = d.tileAt(q, 0);
            const bool unknown = d.bestBuiltLevel(place) == 0xFF || !g_->tileKnown(place, view);
            if (!unknown) {
                reachedGoal = false;
                break;
            }
            last = MacroNodeId{place, kUnknownIsland};
        }
        const MacroNodeId target = (reachedGoal && goalNode_.isUnknown()) ? goalNode_ : last;
        if (target != n && !banned(target)) pushEdge(target, MacroEdge_Estimated, kNoObstacle, 0.0f);
    }
}

void HpaGraph::Search::finish(const MacroNodeId& end) {
    std::vector<MacroNodeId> chain;
    for (MacroNodeId c = end;;) {
        chain.push_back(c);
        const NodeData& nd = nodes_[c];
        if (nd.parent == c) break;
        if (nd.edgeFlags & MacroEdge_Estimated) path_.usesEstimated = true;
        if (nd.edgeObstacle != kNoObstacle) path_.obstacles.push_back(nd.edgeObstacle);
        c = nd.parent;
    }
    std::reverse(chain.begin(), chain.end());
    path_.found = true;
    path_.nodes = chain;
    path_.cost = nodes_[end].g;
    path_.points.push_back(p_.start);
    for (std::size_t i = 1; i + 1 < chain.size(); ++i) path_.points.push_back(pos(chain[i]));
    path_.points.push_back(p_.goal);
    for (const auto& c : chain) path_.usesUnknown = path_.usesUnknown || c.isUnknown();
    std::sort(path_.obstacles.begin(), path_.obstacles.end());
    path_.obstacles.erase(std::unique(path_.obstacles.begin(), path_.obstacles.end()), path_.obstacles.end());
    status_ = SearchStatusMacro::Found;
}

bool HpaGraph::Search::outdated() {
    const INavDomain& d = g_->domain_;
    if (d.revision() == domainRevision_) return false;
    for (const auto& [n, data] : nodes_) {
        if (d.tileRevision(n.tile) > domainRevision_) return true;
    }
    domainRevision_ = d.revision();
    return false;
}

SearchStatusMacro HpaGraph::Search::step(u32 maxExpansions) {
    CYI_SCOPE("CyVekyr.HpaGraph.Search.step");

    if (status_ != SearchStatusMacro::Running) return status_;
    if (outdated()) {
        MacroSearchParams again = p_;
        again.banned.erase(std::remove_if(again.banned.begin(), again.banned.end(), [&](const MacroNodeId& n) {
            return g_->domain_.tileRevision(n.tile) > domainRevision_; // that island may not exist any more
        }), again.banned.end());
        const u32 restarts = restarts_ + 1;
        begin(*g_, again);
        restarts_ = restarts;
        if (status_ != SearchStatusMacro::Running) return status_;
    }
    for (u32 it = 0; it < maxExpansions; ++it) {
        if (open_.empty() || nodes_.size() > p_.maxNodes) {
            status_ = SearchStatusMacro::Failed;
            return status_;
        }
        const OpenEntry top = open_.top();
        open_.pop();
        NodeData& cur = nodes_[top.node];
        if (cur.closed) continue;
        cur.closed = true;
        ++path_.expanded;
        if (top.node == goalNode_) {
            finish(top.node);
            return status_;
        }
        const double g = cur.g;
        edges_.clear();
        neighbors(top.node, edges_);
        for (const MacroEdge& e : edges_) {
            NodeData& nd = nodes_[e.to];
            if (nd.closed) continue;
            const double ng = g + e.cost;
            if (ng + 1e-7 < nd.g) {
                nd.g = ng;
                nd.parent = top.node;
                nd.edgeFlags = e.flags;
                nd.edgeObstacle = e.obstacle;
                open_.push({ng + distance(pos(e.to), p_.goal), order_++, e.to});
            }
        }
    }
    return status_;
}

SearchStatusMacro HpaGraph::Search::stepUntil(std::chrono::steady_clock::time_point deadline, u32 checkEvery) {
    while (status_ == SearchStatusMacro::Running) {
        step(checkEvery);
        // Something moves in these tiles on every frame: finish within this slice rather than never.
        if (std::chrono::steady_clock::now() >= deadline && restarts_ < kMaxRestarts) break;
    }
    return status_;
}

MacroPath HpaGraph::findPath(const MacroSearchParams& params) const {
    CYI_SCOPE("CyVekyr.HpaGraph.findPath");

    Search s;
    s.begin(*this, params);
    s.step(0xFFFFFFFFu);
    MacroPath p = s.result();
    p.found = s.status() == SearchStatusMacro::Found;
    return p;
}

// =============================================================================================
// FastEstimate
// =============================================================================================
FastEstimateResult quickPassabilityProbe(const INavDomain& domain, const HpaGraph* hpa, const DVec3& from,
                                         const DVec3& to, const AgentProfile& profile, const INavKnowledgeView* view,
                                         const ProbeOptions& opt) {
    CYI_SCOPE("CyVekyr.quickPassabilityProbe");

    const auto t0 = std::chrono::steady_clock::now();
    FastEstimateResult r;
    auto done = [&](FeasibilityState s, float conf, EstimateReason why, double dist) {
        r.state = s;
        r.confidence = conf;
        r.reason = why;
        r.estimatedDistance = static_cast<float>(dist);
        const float mult = r.usesUnknownTerritory ? (view ? view->unknownCostMultiplier() : profile.unknownAreaCostMultiplier) : 1.0f;
        r.estimatedCost = static_cast<float>(dist) * mult;
        r.elapsedUs = static_cast<float>(std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count());
        return r;
    };
    const double straight = distance(from, to);
    DVec3 dir = to - from;
    if (domain.planarTiling()) dir = projectOnPlane(dir, domain.upAt(from));
    r.initialDirection = Vec3(normalizeOr(dir, DVec3{}, 1e-300));

    MacroNodeId mg, ms;
    if (!domain.locateMacro(to, mg)) return done(FeasibilityState::DefinitelyBlocked, 1.0f, EstimateReason::GoalOutsideWorld, 0.0);
    const bool startOk = domain.locateMacro(from, ms);
    const bool omni = !view || view->isOmniscient();
    const bool knowStatic = !view || view->knowsStaticMap();
    // Goal inside solid geometry (resident, and known to the agent).
    const TileKey goalPlace = domain.tileAt(to, 0);
    const bool goalCellKnown = knowStatic || view->isCellKnown(domain.kind(), domain.memoryCellAt(to));
    if (domain.bestBuiltLevel(goalPlace) == 0 && goalCellKnown) {
        NavLocation loc;
        if (!domain.locate(to, opt.goalSnapRadius, loc)) {
            return done(FeasibilityState::DefinitelyBlocked, knowStatic ? 0.95f : 0.8f, EstimateReason::GoalInsideSolid, 0.0);
        }
    }
    // O(1) connectivity components (meso level). Only the static map gives certainty: an obstacle can open or
    // move, so a cut it causes stays below the confidence that refuses a request without any search.
    if (hpa && startOk && knowStatic) {
        ms = hpa->departureNode(from, ms, view, opt.goalSnapRadius);
        if (hpa->definitelyDisconnected(ms, mg, false)) {
            return done(FeasibilityState::DefinitelyBlocked, omni ? 1.0f : 0.95f, EstimateReason::DisconnectedComponents, 0.0);
        }
        if (omni && hpa->definitelyDisconnected(ms, mg, true)) {
            return done(FeasibilityState::DefinitelyBlocked, 0.9f, EstimateReason::DisconnectedComponents, 0.0);
        }
    }
    // Unknown / unstreamed territory along the straight line.
    bool unbuilt = false, unknown = false;
    const u32 ns = std::max<u32>(2u, opt.maxLineSamples);
    for (u32 i = 0; i <= ns; ++i) {
        const DVec3 q = lerp(from, to, static_cast<double>(i) / ns);
        if (domain.bestBuiltLevel(domain.tileAt(q, 0)) == 0xFF) unbuilt = true;
        if (!knowStatic && !view->isCellKnown(domain.kind(), domain.memoryCellAt(q))) unknown = true;
    }
    r.usesUnknownTerritory = unbuilt || unknown;
    // Trivial cases on resident data (only trusted where the agent knows the terrain).
    if (!r.usesUnknownTerritory) {
        const NavRaycastHit hit = domain.raycast(from, to, view, opt.maxRaySteps);
        if (!hit.blocked && !hit.unknown && hit.fraction >= 1.0) {
            return done(FeasibilityState::LikelyPassable, 0.97f, EstimateReason::ClearLineOfSight, straight);
        }
        if (startOk && ms == mg) return done(FeasibilityState::LikelyPassable, 0.85f, EstimateReason::SameIsland, straight * 1.3);
        if (startOk && hpa && knowStatic && hpa->knownConnected(ms, mg)) {
            return done(FeasibilityState::LikelyPassable, 0.8f, EstimateReason::SameKnownComponent, straight * 1.5);
        }
        return done(FeasibilityState::Uncertain_NeedsRefinement, 0.5f, EstimateReason::UnbuiltTiles, straight * 1.5);
    }
    return done(FeasibilityState::Uncertain_NeedsRefinement, unknown ? 0.4f : 0.5f,
                unknown ? EstimateReason::UnknownTerritory : EstimateReason::UnbuiltTiles, straight * 1.15);
}

// =============================================================================================
// PathQueue
// =============================================================================================
void PathQueue::push(PathRequestId id, u8 priority) {
    if (contains(id)) return;
    levels_[priority].push_back(id);
    stats_.queued = static_cast<u32>(size());
}

void PathQueue::remove(PathRequestId id) {
    for (auto it = levels_.begin(); it != levels_.end();) {
        auto& q = it->second;
        q.erase(std::remove(q.begin(), q.end(), id), q.end());
        it = q.empty() ? levels_.erase(it) : std::next(it);
    }
    stats_.queued = static_cast<u32>(size());
}

bool PathQueue::contains(PathRequestId id) const {
    for (const auto& [p, q] : levels_) {
        if (std::find(q.begin(), q.end(), id) != q.end()) return true;
    }
    return false;
}

std::size_t PathQueue::size() const noexcept {
    std::size_t n = 0;
    for (const auto& [p, q] : levels_) n += q.size();
    return n;
}

void PathQueue::step(double budgetMs, double sliceMs, JobFn job) {
    CYI_SCOPE("CyVekyr.PathQueue.step");

    const auto t0 = Clock::now();
    const auto frameDeadline = t0 + std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double, std::milli>(budgetMs));
    std::vector<std::pair<u8, PathRequestId>> waiting;
    for (;;) {
        if (Clock::now() >= frameDeadline) break;
        auto it = levels_.begin();
        if (it == levels_.end()) break;
        const u8 prio = it->first;
        const PathRequestId id = it->second.front();
        it->second.pop_front();
        if (it->second.empty()) levels_.erase(it);
        const auto sliceDeadline = std::min(frameDeadline, Clock::now() + std::chrono::duration_cast<Clock::duration>(
                                                                               std::chrono::duration<double, std::milli>(sliceMs)));
        ++stats_.slices;
        const JobResult res = job(id, sliceDeadline);
        if (res == JobResult::Done) {
            ++stats_.completed;
        } else if (res == JobResult::Yield) {
            levels_[prio].push_back(id); // round-robin within the priority
        } else {
            waiting.emplace_back(prio, id);
        }
    }
    for (const auto& [p, id] : waiting) levels_[p].push_back(id);
    stats_.lastStepMs = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
    stats_.maxStepMs = std::max(stats_.maxStepMs, stats_.lastStepMs);
    stats_.queued = static_cast<u32>(size());
}

} // namespace cyvekyr
