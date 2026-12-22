// AnytimePathfinder: LOD 0 estimate -> LOD 1 macro HPA* -> LOD 2 sliding fine refinement.
#include <CyInsightLib/Macros.hpp>

#include "cyvekyr/pathfinding/AnytimePathfinder.h"

#include "cyvekyr/pathfinding/FineSearch.h"
#include "cyvekyr/streaming/TileStreamer.h"

#include <cyskalyr/core/Math.h>
#include <algorithm>
#include <chrono>
#include <map>
#include <set>

using cysokl::u8;
using cysokl::u32;
using cysokl::u64;
using cyskalyr::Vec3;
using cyskalyr::DVec3;

namespace cyvekyr {

void applyTurnRadius(std::vector<NavWaypoint>& w, double radius) {
    if (radius <= 0.0 || w.size() < 3) return;
    std::vector<NavWaypoint> out;
    out.push_back(w.front());
    for (std::size_t i = 1; i + 1 < w.size(); ++i) {
        const DVec3 a = out.back().position, b = w[i].position, c = w[i + 1].position;
        const double lab = distance(a, b), lbc = distance(b, c);
        const DVec3 d1 = normalizeOr(b - a, DVec3{}, 1e-300), d2 = normalizeOr(c - b, DVec3{}, 1e-300);
        const double cosT = std::clamp(dot(d1, d2), -1.0, 1.0);
        const double theta = cyskalyr::acos(cosT);
        if (theta < 1e-3 || lab < 1e-4 || lbc < 1e-4 || (w[i].flags & Waypoint_OffMeshLink)) {
            out.push_back(w[i]);
            continue;
        }
        double t = radius * cyskalyr::tan(theta * 0.5);
        t = std::min(t, 0.5 * std::min(lab, lbc));
        const DVec3 p0 = b - d1 * t, p2 = b + d2 * t;
        for (int k = 0; k <= 6; ++k) {
            const double s = k / 6.0;
            NavWaypoint q = w[i];
            q.position = p0 * ((1 - s) * (1 - s)) + b * (2 * (1 - s) * s) + p2 * (s * s);
            q.flags &= ~static_cast<u32>(Waypoint_Goal);
            out.push_back(q);
        }
    }
    out.push_back(w.back());
    for (std::size_t i = 0; i + 1 < out.size(); ++i) {
        out[i].tangentForward = normalizeOr(out[i + 1].position - out[i].position, out[i].tangentForward, 1e-300);
    }
    w.swap(out);
}

namespace {
struct Req {
    PathState s;
    HpaGraph::Search macroSearch;
    bool macroBegun = false;
    FineSearch fine;
    std::unique_ptr<ISearchGraph> graph;
    bool fineBegun = false;
    bool searchDone = false;
    bool windowGoal = false;
    TileKey exitTile{};
    NavLocation agentLoc; ///< the agent itself; startLoc is where the search starts (they differ against an obstacle)
    NavLocation startLoc, goalLoc;
    std::vector<MacroNodeId> banned;
    double windowDist = 0.0;
    u64 viewRevision = 0;
    u64 macroRevision = 0;
    std::vector<ObstacleId> corridorObstacles;
};
} // namespace

struct AnytimePathfinder::Impl {
    AnytimeConfig cfg;
    INavDomain* domains[kLocomotionDomainCount] = {nullptr, nullptr, nullptr};
    HpaGraph* hpas[kLocomotionDomainCount] = {nullptr, nullptr, nullptr};
    std::unique_ptr<HpaGraph> ownedHpa[kLocomotionDomainCount];
    TileStreamer* streamer = nullptr;
    std::map<PathRequestId, std::unique_ptr<Req>> reqs;
    PathQueue queue;
    PathRequestId nextId = 1;

    INavDomain* domainOf(const Req& r) const { return domains[static_cast<u32>(r.s.desc.profile.domain)]; }
    HpaGraph* hpaOf(const Req& r) const { return hpas[static_cast<u32>(r.s.desc.profile.domain)]; }

    void requeue(Req& r) { queue.push(r.s.id, r.s.desc.priority); }

    /// Window along the macro polyline starting at the agent position.
    void computeWindow(Req& r, std::vector<TileKey>& tiles, DVec3& carrot) {
        const INavDomain& d = *domainOf(r);
        const u8 L = std::min(r.s.desc.profile.resolutionLevel, d.maxLevel());
        const auto& pts = r.s.macro.points;
        r.windowDist = std::max(1u, r.s.desc.profile.refineWindowTiles) * d.tileSize(L);
        // Closest point of the polyline to the agent.
        std::size_t seg = 0;
        double segT = 0.0, best = 1e300;
        for (std::size_t i = 1; i < pts.size(); ++i) {
            const DVec3 ab = pts[i] - pts[i - 1];
            const double l2 = lengthSquared(ab);
            const double t = l2 > 0 ? std::clamp(dot(r.s.agentPos - pts[i - 1], ab) / l2, 0.0, 1.0) : 0.0;
            const double dd = distance(r.s.agentPos, pts[i - 1] + ab * t);
            if (dd < best) {
                best = dd;
                seg = i;
                segT = t;
            }
        }
        std::vector<DVec3> path;
        path.push_back(r.s.agentPos);
        if (pts.size() >= 2) {
            path.push_back(pts[seg - 1] + (pts[seg] - pts[seg - 1]) * segT);
            for (std::size_t i = seg; i < pts.size(); ++i) path.push_back(pts[i]);
        }
        const double stepLen = d.tileSize(L) * 0.25;
        double remaining = r.windowDist;
        carrot = path.back();
        r.windowGoal = true;
        auto addTile = [&](const DVec3& p) {
            const TileKey k = d.tileAt(p, L);
            if (d.tileInWorld(k) && std::find(tiles.begin(), tiles.end(), k) == tiles.end()) tiles.push_back(k);
        };
        addTile(r.s.agentPos);
        const TileKey agentTile = d.tileAt(r.s.agentPos, L);
        for (std::size_t i = 1; i < path.size(); ++i) {
            const double len = distance(path[i - 1], path[i]);
            const u32 n = std::max<u32>(1u, static_cast<u32>(cyskalyr::ceilToI64(len / stepLen)));
            bool stop = false;
            for (u32 k = 1; k <= n; ++k) {
                const DVec3 q = lerp(path[i - 1], path[i], static_cast<double>(k) / n);
                remaining -= len / n;
                addTile(q);
                // The exit tile must differ from the agent tile, otherwise the search would stop
                // at the first neighbouring polygon (degenerate window, plan oscillation).
                if (remaining <= 0.0 && !d.tileAt(q, L).samePlace(agentTile)) {
                    carrot = q;
                    stop = true;
                    break;
                }
            }
            if (stop) {
                const bool atEnd = i + 1 == path.size() && distance(carrot, path.back()) < 1e-4;
                r.windowGoal = atEnd;
                break;
            }
        }
        // Lateral margin: neighbours of the corridor tiles allow local detours.
        const std::size_t corridorCount = tiles.size();
        std::vector<TileKey> nb;
        for (std::size_t i = 0; i < corridorCount; ++i) {
            nb.clear();
            d.neighborTiles(tiles[i], nb);
            for (const TileKey& n : nb) {
                if (d.tileInWorld(n) && std::find(tiles.begin(), tiles.end(), n) == tiles.end()) tiles.push_back(n);
            }
        }
        r.exitTile = d.tileAt(carrot, L);
    }

    JobResult stepReq(Req& r, PathQueue::Clock::time_point deadline) {
        const auto t0 = PathQueue::Clock::now();
        INavDomain* d = domainOf(r);
        HpaGraph* hpa = hpaOf(r);
        auto account = [&](JobResult res) {
            r.s.computeMs += std::chrono::duration<double, std::milli>(PathQueue::Clock::now() - t0).count();
            return res;
        };
        if (!d || !hpa) {
            r.s.stage = PathStage::Failed;
            return account(JobResult::Done);
        }
        for (int guard = 0; guard < 16; ++guard) {
            switch (r.s.stage) {
            case PathStage::Estimated: {
                if (!r.macroBegun) {
                    MacroSearchParams mp;
                    mp.start = r.s.agentPos;
                    mp.goal = r.s.desc.goal;
                    mp.view = r.s.desc.view;
                    mp.unknownCostMultiplier = r.s.desc.profile.unknownAreaCostMultiplier;
                    mp.banned = r.banned;
                    r.macroSearch.begin(*hpa, mp);
                    r.macroBegun = true;
                }
                const SearchStatusMacro st = r.macroSearch.stepUntil(deadline);
                if (st == SearchStatusMacro::Running) return account(JobResult::Yield);
                if (st != SearchStatusMacro::Found) {
                    r.s.stage = PathStage::Failed;
                    r.s.feasibility = FeasibilityState::DefinitelyBlocked;
                    ++r.s.version;
                    return account(JobResult::Done);
                }
                r.s.macro = r.macroSearch.result();
                r.s.macro.found = true;
                r.macroRevision = d->revision();
                if (r.s.macro.usesUnknown) r.s.flags |= PathFlag_UsesUnknownTerritory;
                else r.s.flags &= ~static_cast<u32>(PathFlag_UsesUnknownTerritory);
                r.s.feasibility = (r.s.macro.usesUnknown || r.s.macro.usesEstimated) ? FeasibilityState::Uncertain_NeedsRefinement
                                                                                     : FeasibilityState::LikelyPassable;
                r.s.stage = PathStage::Macro;
                r.fineBegun = false;
                ++r.s.version;
                break;
            }
            case PathStage::Macro: {
                // The macro route crossed territory that has been streamed since: refresh it.
                if (r.s.macro.usesUnknown && d->revision() != r.macroRevision) {
                    r.s.stage = PathStage::Estimated;
                    r.macroBegun = false;
                    break;
                }
                std::vector<TileKey> tiles;
                DVec3 carrot;
                computeWindow(r, tiles, carrot);
                std::vector<TileKey> missing;
                for (const TileKey& k : tiles) {
                    if (!d->isTileBuilt(k)) missing.push_back(k);
                }
                if (!missing.empty()) {
                    r.s.flags |= PathFlag_WaitingForTiles;
                    if (streamer) {
                        streamer->requestTiles(d->kind(), missing, cfg.tileRequestPriority, 3.0);
                        return account(JobResult::Wait);
                    }
                    if (!cfg.syncBuildWithoutStreamer) return account(JobResult::Wait);
                    d->buildTileNow(missing.front());
                    if (PathQueue::Clock::now() >= deadline) return account(JobResult::Yield);
                    break;
                }
                r.s.flags &= ~static_cast<u32>(PathFlag_WaitingForTiles);
                const INavKnowledgeView* view = r.s.desc.view;
                const bool belief = view && !view->isOmniscient();
                auto cellKnown = [&](const DVec3& p) { return !belief || view->isCellKnown(d->kind(), d->memoryCellAt(p)); };
                const double lr = r.s.desc.profile.locateRadius;
                bool located = false;
                if (!cellKnown(r.s.agentPos)) {
                    r.startLoc.node = unknownCellRef(d->memoryCellAt(r.s.agentPos));
                    r.startLoc.position = r.s.agentPos;
                    r.agentLoc = r.startLoc;
                    located = true;
                }
                bool enclosed = false;
                for (double rad = lr; rad <= lr * 8.0 && !located; rad *= 2.0) {
                    if (!d->locate(r.s.agentPos, rad, r.agentLoc)) continue;
                    located = true;
                    enclosed = !d->locateFree(r.s.agentPos, rad, view, r.startLoc);
                }
                if (!located) return account(onRefineFailure(r));
                if (enclosed) { // an obstacle covers the agent and leaves it no way out
                    r.s.stage = PathStage::Failed;
                    r.s.feasibility = FeasibilityState::DefinitelyBlocked;
                    ++r.s.version;
                    return account(JobResult::Done);
                }
                if (r.windowGoal) {
                    located = false;
                    if (!cellKnown(r.s.desc.goal)) {
                        r.goalLoc.node = unknownCellRef(d->memoryCellAt(r.s.desc.goal));
                        r.goalLoc.position = r.s.desc.goal;
                        located = true;
                    }
                    for (double rad = lr; rad <= lr * 4.0 && !located; rad *= 2.0) located = d->locate(r.s.desc.goal, rad, r.goalLoc);
                    if (!located) {
                        r.s.stage = PathStage::Failed;
                        r.s.feasibility = FeasibilityState::DefinitelyBlocked;
                        ++r.s.version;
                        return account(JobResult::Done);
                    }
                }
                if (belief) r.graph = std::make_unique<KnowledgeSearchGraph>(*d, *view, r.s.agentPos);
                else r.graph = std::make_unique<DomainSearchGraph>(*d, view);
                FineSearchParams fp;
                fp.graph = r.graph.get();
                fp.startNode = r.startLoc.node;
                fp.startPos = r.startLoc.position;
                if (r.windowGoal) {
                    fp.goalNode = r.goalLoc.node;
                    fp.goalPos = r.goalLoc.position;
                } else {
                    // Window end: target the exact node under the carrot (its unknown cell for a
                    // belief agent); only if the carrot lies in solid geometry fall back to "any
                    // node of the exit tile".
                    fp.goalPos = carrot;
                    NavLocation cl;
                    if (!cellKnown(carrot)) {
                        fp.goalNode = unknownCellRef(d->memoryCellAt(carrot));
                    } else if (d->locate(carrot, d->tileSize(r.exitTile.level) * 0.25, cl) &&
                               std::find(r.s.macro.nodes.begin(), r.s.macro.nodes.end(),
                                         hpa->beliefNode(d->macroNodeOf(cl.node), view)) != r.s.macro.nodes.end()) {
                        // Only islands of the planned macro route (never a sealed pocket nearby).
                        fp.goalNode = cl.node;
                        fp.goalPos = cl.position;
                    } else {
                        fp.exitTiles.push_back(r.exitTile);
                    }
                    r.goalLoc.position = fp.goalPos;
                }
                fp.allowedTiles = tiles;
                r.fine.begin(fp);
                r.fineBegun = true;
                r.searchDone = false;
                r.s.stage = PathStage::Refining;
                break;
            }
            case PathStage::Refining: {
                if (!r.searchDone) {
                    const SearchStatus st = r.fine.stepUntil(deadline);
                    if (st == SearchStatus::Running) return account(JobResult::Yield);
                    if (st != SearchStatus::Found) return onRefineFailure(r);
                    r.searchDone = true;
                    // Smoothing gets a fresh slice if this one is nearly spent.
                    if (PathQueue::Clock::now() + std::chrono::microseconds(150) >= deadline) return account(JobResult::Yield);
                }
                std::vector<NavWaypoint> wps;
                const auto& corr = r.fine.corridor();
                const DVec3 end = r.windowGoal ? r.goalLoc.position : r.graph->position(corr.back());
                smoothMixedPath(*d, *r.graph, corr, r.startLoc.position, end, wps, r.s.desc.view);
                prependEscape(*d, r.agentLoc, wps);
                r.corridorObstacles.clear();
                for (const FineNodeRef& n : corr) {
                    if (isUnknownCellRef(n)) continue;
                    const ObstacleId o = d->fineNodeObstacle(n);
                    if (o != kNoObstacle && std::find(r.corridorObstacles.begin(), r.corridorObstacles.end(), o) == r.corridorObstacles.end()) {
                        r.corridorObstacles.push_back(o);
                    }
                }
                if (r.s.desc.profile.minTurnRadius > 0.0f) applyTurnRadius(wps, r.s.desc.profile.minTurnRadius);
                if (!r.windowGoal && !wps.empty()) wps.back().flags &= ~static_cast<u32>(Waypoint_Goal);
                r.s.refined.swap(wps);
                r.s.refinedReachesGoal = r.windowGoal && r.fine.reachedGoalNode();
                ++r.s.refinements;
                ++r.s.version;
                if (r.s.refinedReachesGoal) {
                    r.s.stage = PathStage::Complete;
                    r.s.feasibility = FeasibilityState::ExactReady;
                } else {
                    r.s.stage = PathStage::Refined;
                    r.s.feasibility = (r.s.flags & PathFlag_UsesUnknownTerritory) ? FeasibilityState::Uncertain_NeedsRefinement
                                                                                 : FeasibilityState::LikelyPassable;
                }
                return account(JobResult::Done);
            }
            case PathStage::Refined:
            case PathStage::Complete:
            case PathStage::Failed: return account(JobResult::Done);
            }
        }
        return account(JobResult::Yield);
    }

    /// Knowledge changed (perception / shared memory): validate the active path against what the
    /// agent now believes. Broken => PathInvalidatedByDiscovery + incremental replan.
    void checkKnowledge(Req& r) {
        const INavKnowledgeView* view = r.s.desc.view;
        if (!view) return;
        const u64 rev = view->revision();
        if (rev == r.viewRevision) return;
        r.viewRevision = rev;
        INavDomain* d = domainOf(r);
        if (!d) return;
        if (r.s.stage == PathStage::Failed) { // maybe reachable now
            r.s.stage = PathStage::Estimated;
            r.macroBegun = false;
            r.banned.clear();
            r.s.replans = 0;
            requeue(r);
            return;
        }
        bool invalid = false;
        for (ObstacleId o : r.s.macro.obstacles) invalid = invalid || view->obstacleBlocks(o);
        for (ObstacleId o : r.corridorObstacles) invalid = invalid || view->obstacleBlocks(o);
        bool revealed = false;
        const auto& w = r.s.refined;
        for (std::size_t i = 0; i < w.size() && !invalid; ++i) {
            if (!(w[i].flags & Waypoint_Unknown)) continue;
            if (!view->isCellKnown(d->kind(), d->memoryCellAt(w[i].position))) continue;
            revealed = true;
            // Re-check the segments touching the revealed waypoint on the real geometry.
            for (std::size_t k = (i > 0 ? i - 1 : 0); k < std::min(i + 1, w.size() - 1) + 0 && k + 1 < w.size(); ++k) {
                const NavRaycastHit hit = d->raycast(w[k].position, w[k + 1].position, view, 4096);
                if (hit.blocked) invalid = true;
            }
        }
        if (invalid) {
            r.s.flags |= PathFlag_PathInvalidatedByDiscovery | PathFlag_Replanned;
            ++r.s.replans;
            r.banned.clear();
            r.s.stage = PathStage::Estimated;
            r.macroBegun = false;
            ++r.s.version;
            requeue(r);
        } else if (revealed && (r.s.stage == PathStage::Refined || r.s.stage == PathStage::Complete)) {
            r.s.stage = PathStage::Estimated; // quiet incremental re-plan with the new knowledge
            r.macroBegun = false;
            requeue(r);
        }
    }

    JobResult onRefineFailure(Req& r) {
        ++r.s.replans;
        r.s.flags |= PathFlag_Replanned;
        if (r.s.replans <= cfg.maxReplans && domainOf(r)->revision() != r.macroRevision) {
            r.s.stage = PathStage::Estimated; // tiles changed since the macro: plain replan
            r.macroBegun = false;
            return JobResult::Yield;
        }
        // Ban the macro node owning the unreachable window end, then replan the macro route.
        bool banned = false;
        const auto& nodes = r.s.macro.nodes;
        for (std::size_t i = 0; i < nodes.size() && !banned; ++i) {
            const bool target = r.windowGoal ? (i + 2 == nodes.size()) : nodes[i].tile.samePlace(r.exitTile);
            if (target && i > 0 && std::find(r.banned.begin(), r.banned.end(), nodes[i]) == r.banned.end()) {
                r.banned.push_back(nodes[i]);
                banned = true;
            }
        }
        if (!banned || r.s.replans > cfg.maxReplans) {
            r.s.stage = PathStage::Failed;
            r.s.feasibility = FeasibilityState::DefinitelyBlocked;
            ++r.s.version;
            return JobResult::Done;
        }
        r.s.stage = PathStage::Estimated;
        r.macroBegun = false;
        return JobResult::Yield;
    }
};

AnytimePathfinder::AnytimePathfinder(const AnytimeConfig& config) : impl_(std::make_unique<Impl>()) { impl_->cfg = config; }
AnytimePathfinder::~AnytimePathfinder() = default;

void AnytimePathfinder::setDomain(INavDomain* domain, HpaGraph* hpa) {
    if (!domain) return;
    const u32 i = static_cast<u32>(domain->kind());
    impl_->domains[i] = domain;
    if (!hpa) {
        impl_->ownedHpa[i] = std::make_unique<HpaGraph>(*domain);
        hpa = impl_->ownedHpa[i].get();
    }
    impl_->hpas[i] = hpa;
}

void AnytimePathfinder::setStreamer(TileStreamer* streamer) { impl_->streamer = streamer; }

HpaGraph* AnytimePathfinder::hpa(LocomotionDomain d) { return impl_->hpas[static_cast<u32>(d)]; }

PathRequestId AnytimePathfinder::request(const PathRequestDesc& desc) {
    CYI_SCOPE("CyVekyr.AnytimePathfinder.request");

    auto r = std::make_unique<Req>();
    r->s.id = impl_->nextId++;
    r->s.desc = desc;
    r->s.agentPos = desc.start;
    r->viewRevision = desc.view ? desc.view->revision() : 0;
    INavDomain* d = impl_->domains[static_cast<u32>(desc.profile.domain)];
    if (d) {
        r->s.estimate = quickPassabilityProbe(*d, impl_->hpas[static_cast<u32>(desc.profile.domain)], desc.start, desc.goal,
                                              desc.profile, desc.view);
        r->s.feasibility = r->s.estimate.state;
        if (r->s.estimate.usesUnknownTerritory) r->s.flags |= PathFlag_UsesUnknownTerritory;
    }
    const PathRequestId id = r->s.id;
    const bool failed = r->s.estimate.state == FeasibilityState::DefinitelyBlocked && r->s.estimate.confidence >= 0.99f;
    if (failed || !d) {
        r->s.stage = PathStage::Failed;
        CYI_LOG(Debug, "CyVekyr.Path", "Request rejected: destination blocked or navigation domain unavailable");
    }
    impl_->reqs[id] = std::move(r);
    if (!failed && d) impl_->requeue(*impl_->reqs[id]);
    return id;
}

void AnytimePathfinder::cancel(PathRequestId id) {
    CYI_SCOPE("CyVekyr.AnytimePathfinder.cancel");

    impl_->queue.remove(id);
    impl_->reqs.erase(id);
}

const PathState* AnytimePathfinder::get(PathRequestId id) const {
    auto it = impl_->reqs.find(id);
    return it == impl_->reqs.end() ? nullptr : &it->second->s;
}

void AnytimePathfinder::updateAgentPosition(PathRequestId id, const DVec3& position) {
    auto it = impl_->reqs.find(id);
    if (it == impl_->reqs.end()) return;
    Req& r = *it->second;
    r.s.agentPos = position;
    if (r.s.stage == PathStage::Refined && !r.s.refined.empty()) {
        const double left = distance(position, r.s.refined.back().position);
        if (left < impl_->cfg.reRefineFraction * r.windowDist) {
            r.s.stage = PathStage::Macro;
            impl_->requeue(r);
        }
    }
}

void AnytimePathfinder::invalidate(PathRequestId id, u32 reasonFlags) {
    CYI_SCOPE("CyVekyr.AnytimePathfinder.invalidate");

    auto it = impl_->reqs.find(id);
    if (it == impl_->reqs.end()) return;
    Req& r = *it->second;
    CYI_EVENT("CyVekyr.Path.invalidated");
    r.s.flags |= reasonFlags | PathFlag_Replanned;
    ++r.s.replans;
    r.banned.clear();
    r.s.stage = PathStage::Estimated;
    r.macroBegun = false;
    r.fineBegun = false;
    ++r.s.version;
    impl_->requeue(r);
}

void AnytimePathfinder::step(double budgetMs) {
    CYI_SCOPE("CyVekyr.AnytimePathfinder.step");

    // Note: connectivity components are NOT rebuilt here (unbounded cost); the host calls
    // updateComponents() (NavWorld does it after streaming bursts). Stale components only make
    // FastEstimate more cautious, never wrong.
    for (auto& [id, r] : impl_->reqs) impl_->checkKnowledge(*r);
    impl_->queue.step(budgetMs, impl_->cfg.sliceMs, [&](PathRequestId id, PathQueue::Clock::time_point deadline) {
        auto it = impl_->reqs.find(id);
        if (it == impl_->reqs.end()) return JobResult::Done;
        return impl_->stepReq(*it->second, deadline);
    });
}

FastEstimateResult AnytimePathfinder::estimate(PathRequestId id) const {
    const PathState* s = get(id);
    if (!s) return {};
    FastEstimateResult e = s->estimate;
    e.state = s->feasibility;
    if (s->stage == PathStage::Complete && !s->refined.empty()) {
        e.state = FeasibilityState::ExactReady;
        e.confidence = 1.0f;
        e.reason = EstimateReason::ExactPath;
        e.estimatedDistance = static_cast<float>(waypointsLength(s->refined));
        e.estimatedCost = e.estimatedDistance;
    } else if (s->stage == PathStage::Refined && !s->refined.empty()) {
        e.confidence = std::max(e.confidence, 0.85f);
        e.estimatedDistance = static_cast<float>(waypointsLength(s->refined) + distance(s->refined.back().position, s->desc.goal));
    } else if (s->macro.found) {
        e.estimatedDistance = static_cast<float>(s->macro.length());
    }
    if (!s->refined.empty() && s->refined.size() > 1) {
        e.initialDirection = Vec3(normalizeOr(s->refined[1].position - s->refined[0].position, DVec3{}, 1e-300));
    }
    return e;
}

const PathQueue& AnytimePathfinder::queue() const noexcept { return impl_->queue; }
std::size_t AnytimePathfinder::activeCount() const noexcept { return impl_->queue.size(); }

} // namespace cyvekyr
