// NavMemoryLayer, LayeredKnowledgeView, perception, merging and decay.
#include <CyInsightLib/Macros.hpp>

#include "cyvekyr/memory/KnowledgeView.h"
#include "cyvekyr/memory/MemorySync.h"
#include "cyvekyr/memory/NavMemory.h"

#include "cyvekyr/core/Hash.h"

#include <cyskalyr/core/Math.h>
#include <algorithm>
#include <bit>
#include <set>

using cysokl::u8;
using cysokl::u32;
using cysokl::u64;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

namespace cyvekyr {

// =============================================================================================
// NavMemoryLayer
// =============================================================================================
bool NavMemoryLayer::markExplored(LocomotionDomain d, const MemoryCellKey& cell, double time) {
    const Key k{static_cast<u8>(d), cell.tile.withLevel(0)};
    ExploredTile& e = explored_[k];
    e.domain = d;
    e.tile = k.tile;
    e.lastObserved = std::max(e.lastObserved, time);
    const u64 bit = 1ull << (cell.sub & 63u);
    if (e.mask & bit) return false;
    e.mask |= bit;
    ++revision_;
    return true;
}

bool NavMemoryLayer::isExplored(LocomotionDomain d, const MemoryCellKey& cell) const {
    if (allStatic_) return true;
    auto it = explored_.find(Key{static_cast<u8>(d), cell.tile.withLevel(0)});
    return it != explored_.end() && (it->second.mask & (1ull << (cell.sub & 63u))) != 0;
}

u64 NavMemoryLayer::exploredMask(LocomotionDomain d, const TileKey& tile) const {
    if (allStatic_) return ~0ull;
    auto it = explored_.find(Key{static_cast<u8>(d), tile.withLevel(0)});
    return it == explored_.end() ? 0ull : it->second.mask;
}

u32 NavMemoryLayer::exploredCount(LocomotionDomain d, const TileKey& tile) const {
    return static_cast<u32>(std::popcount(exploredMask(d, tile)));
}

void NavMemoryLayer::setAllStaticKnown(bool v) {
    if (allStatic_ != v) {
        allStatic_ = v;
        ++revision_;
    }
}

void NavMemoryLayer::forEachExplored(FunctionRef<void(const ExploredTile&)> fn) const {
    for (const auto& [k, e] : explored_) fn(e);
}

void NavMemoryLayer::forgetExploration() {
    explored_.clear();
    ++revision_;
}

namespace {
/// An older report, or one of the same time but less certain: often what an ally was told, coming back.
template <class Memory> bool knownBetter(const Memory& known, double time, float confidence) {
    return time < known.observedTime || (time == known.observedTime && confidence < known.confidence);
}
} // namespace

bool NavMemoryLayer::setObstacle(ObstacleId id, KnownState state, double time, float confidence, bool newerWins) {
    auto it = std::lower_bound(obstacles_.begin(), obstacles_.end(), id,
                               [](const ObstacleMemory& m, ObstacleId v) { return m.id < v; });
    if (it != obstacles_.end() && it->id == id) {
        if (newerWins && knownBetter(*it, time, confidence)) return false;
        if (it->state == state && it->confidence == confidence) {
            it->observedTime = std::max(it->observedTime, time); // refresh only: no revision bump
            return false;
        }
        it->state = state;
        it->observedTime = time;
        it->confidence = confidence;
    } else {
        obstacles_.insert(it, ObstacleMemory{id, state, time, confidence});
    }
    ++revision_;
    return true;
}

const ObstacleMemory* NavMemoryLayer::obstacle(ObstacleId id) const {
    auto it = std::lower_bound(obstacles_.begin(), obstacles_.end(), id,
                               [](const ObstacleMemory& m, ObstacleId v) { return m.id < v; });
    return (it != obstacles_.end() && it->id == id) ? &*it : nullptr;
}

bool NavMemoryLayer::forgetObstacle(ObstacleId id) {
    auto it = std::lower_bound(obstacles_.begin(), obstacles_.end(), id,
                               [](const ObstacleMemory& m, ObstacleId v) { return m.id < v; });
    if (it == obstacles_.end() || it->id != id) return false;
    obstacles_.erase(it);
    ++revision_;
    return true;
}

bool NavMemoryLayer::setDanger(LocomotionDomain d, const MemoryCellKey& cell, float mult, double time, float confidence,
                               bool newerWins) {
    for (auto& x : dangers_) {
        if (x.domain == d && x.cell == cell) {
            if (newerWins && knownBetter(x, time, confidence)) return false;
            if (x.costMultiplier == mult && x.confidence == confidence) {
                x.observedTime = std::max(x.observedTime, time); // refresh only, as for the obstacles
                return false;
            }
            x.costMultiplier = mult;
            x.observedTime = time;
            x.confidence = confidence;
            touch();
            return true;
        }
    }
    dangers_.push_back({d, cell, mult, time, confidence});
    touch();
    return true;
}

float NavMemoryLayer::danger(LocomotionDomain d, const MemoryCellKey& cell) const {
    for (const auto& x : dangers_) {
        if (x.domain == d && x.cell == cell) return x.costMultiplier;
    }
    return 1.0f;
}

std::size_t NavMemoryLayer::memoryBytes() const noexcept {
    return explored_.size() * (sizeof(ExploredTile) + 2 * sizeof(void*)) + obstacles_.size() * sizeof(ObstacleMemory) +
           dangers_.size() * sizeof(DangerMemory) + sizeof(*this);
}

// =============================================================================================
// LayeredKnowledgeView
// =============================================================================================
LayeredKnowledgeView::LayeredKnowledgeView(KnowledgeMode mode, const DynamicObstacleSet* truth) : mode_(mode), truth_(truth) {
    if (mode == KnowledgeMode::NaiveExplorer) unknownMult_ = 0.8f;
}

void LayeredKnowledgeView::setMode(KnowledgeMode m) noexcept {
    mode_ = m;
    ++localRevision_;
}

bool LayeredKnowledgeView::pushLayer(const NavMemoryLayer* layer) {
    if (!layer || count_ >= kMaxLayers) return false;
    layers_[count_++] = layer;
    ++localRevision_;
    return true;
}

void LayeredKnowledgeView::clearLayers() noexcept {
    count_ = 0;
    ++localRevision_;
}

KnownState LayeredKnowledgeView::believedState(ObstacleId id) const {
    const ObstacleMemory* best = nullptr;
    for (u32 i = 0; i < count_; ++i) {
        const ObstacleMemory* m = layers_[i]->obstacle(id);
        if (m && (!best || m->observedTime > best->observedTime)) best = m;
    }
    return best ? best->state : KnownState::Unknown;
}

bool LayeredKnowledgeView::obstacleBlocks(ObstacleId id) const {
    if (id == kNoObstacle) return false;
    if (mode_ == KnowledgeMode::Omniscient) return truth_ ? truth_->blocks(id) : false;
    return knownStateBlocks(believedState(id)); // unknown => optimistic
}

bool LayeredKnowledgeView::knowsStaticMap() const {
    if (mode_ == KnowledgeMode::Omniscient || mode_ == KnowledgeMode::KnownMap_DynamicFog) return true;
    for (u32 i = 0; i < count_; ++i) {
        if (layers_[i]->allStaticKnown()) return true;
    }
    return false;
}

bool LayeredKnowledgeView::isCellKnown(LocomotionDomain domain, const MemoryCellKey& cell) const {
    if (knowsStaticMap()) return true;
    for (u32 i = 0; i < count_; ++i) {
        if (layers_[i]->isExplored(domain, cell)) return true;
    }
    return false;
}

u32 LayeredKnowledgeView::knownCellCount(LocomotionDomain domain, const TileKey& tile) const {
    if (knowsStaticMap()) return 64;
    u64 m = 0;
    for (u32 i = 0; i < count_; ++i) m |= layers_[i]->exploredMask(domain, tile);
    return static_cast<u32>(std::popcount(m));
}

float LayeredKnowledgeView::cellCostMultiplier(LocomotionDomain domain, const MemoryCellKey& cell) const {
    float m = 1.0f;
    for (u32 i = 0; i < count_; ++i) m = std::max(m, layers_[i]->danger(domain, cell));
    return m;
}

void LayeredKnowledgeView::tileCostMultipliers(LocomotionDomain domain, const TileKey& tile, float* out, u32 count) const {
    std::fill(out, out + count, 1.0f);
    for (u32 i = 0; i < count_; ++i) {
        for (const DangerMemory& d : layers_[i]->dangers()) {
            if (d.domain == domain && d.cell.sub < count && d.cell.tile == tile) out[d.cell.sub] = std::max(out[d.cell.sub], d.costMultiplier);
        }
    }
}

u64 LayeredKnowledgeView::dangerRevision() const {
    u64 h = hashCombine(localRevision_, static_cast<u64>(mode_));
    for (u32 i = 0; i < count_; ++i) h = hashCombine(h, layers_[i]->dangerRevision() * 1315423911ull + i);
    return h;
}

u64 LayeredKnowledgeView::revision() const {
    u64 h = hashCombine(localRevision_, static_cast<u64>(mode_));
    for (u32 i = 0; i < count_; ++i) h = hashCombine(h, layers_[i]->revision() * 1315423911ull + i);
    // An omniscient view sees doors open and close, and obstacles come and go, as they happen.
    if (mode_ == KnowledgeMode::Omniscient && truth_) h = hashCombine(h, truth_->changeRevision());
    return h;
}

// =============================================================================================
// Sync / perception
// =============================================================================================
MergeStats mergeMemories(NavMemoryLayer& target, const NavMemoryLayer& source, const MergePolicy& policy) {
    CYI_SCOPE("CyVekyr.mergeMemories");

    MergeStats st;
    if (policy.mergeExplored) {
        source.forEachExplored([&](const ExploredTile& e) {
            for (u32 b = 0; b < 64; ++b) {
                if (!(e.mask & (1ull << b))) continue;
                if (target.markExplored(e.domain, MemoryCellKey{e.tile, static_cast<u8>(b)}, e.lastObserved)) ++st.cellsAdded;
            }
        });
        if (policy.copyBaseMapFlag && source.allStaticKnown()) target.setAllStaticKnown(true);
    }
    if (policy.mergeObstacles) {
        for (const ObstacleMemory& m : source.obstacles()) {
            if (m.confidence < policy.minConfidence) continue;
            if (target.setObstacle(m.id, m.state, m.observedTime, m.confidence * policy.confidenceScale, policy.newerTimestampWins)) {
                ++st.obstaclesUpdated;
            }
        }
    }
    if (policy.mergeDangers) {
        for (const DangerMemory& d : source.dangers()) {
            if (d.confidence < policy.minConfidence) continue;
            if (target.setDanger(d.domain, d.cell, d.costMultiplier, d.observedTime, d.confidence * policy.confidenceScale,
                                 policy.newerTimestampWins)) {
                ++st.dangersUpdated;
            }
        }
    }
    return st;
}

DecayStats decayMemory(NavMemoryLayer& layer, double now, const DecayPolicy& policy) {
    CYI_SCOPE("CyVekyr.decayMemory");

    DecayStats st;
    const double hl = std::max(1e-6, policy.halfLifeSeconds);
    auto conf = [&](double observed, float c0) {
        return static_cast<float>(c0 * cyskalyr::pow(0.5, std::max(0.0, now - observed) / hl));
    };
    auto& obs = layer.obstaclesMutable();
    const std::size_t before = obs.size();
    obs.erase(std::remove_if(obs.begin(), obs.end(), [&](const ObstacleMemory& m) { return conf(m.observedTime, m.confidence) < policy.forgetBelow; }),
              obs.end());
    st.obstaclesForgotten = static_cast<u32>(before - obs.size());
    auto& dg = layer.dangersMutable();
    const std::size_t beforeD = dg.size();
    dg.erase(std::remove_if(dg.begin(), dg.end(), [&](const DangerMemory& d) { return conf(d.observedTime, d.confidence) < policy.forgetBelow; }),
             dg.end());
    st.dangersForgotten = static_cast<u32>(beforeD - dg.size());
    if (policy.forgetExploredAfter > 0.0) {
        std::vector<ExploredTile> keep;
        u32 dropped = 0;
        layer.forEachExplored([&](const ExploredTile& e) {
            if (now - e.lastObserved > policy.forgetExploredAfter) ++dropped;
            else keep.push_back(e);
        });
        if (dropped) {
            layer.forgetExploration();
            for (const ExploredTile& e : keep) {
                for (u32 b = 0; b < 64; ++b) {
                    if (e.mask & (1ull << b)) layer.markExplored(e.domain, MemoryCellKey{e.tile, static_cast<u8>(b)}, e.lastObserved);
                }
            }
        }
        st.tilesForgotten = dropped;
    }
    if (st.obstaclesForgotten || st.dangersForgotten || st.tilesForgotten) layer.touch();
    return st;
}

ObservationResult observeArea(NavMemoryLayer& layer, const INavDomain& domain, const DVec3& eye, double radius, double time,
                              const DynamicObstacleSet* truth) {
    CYI_SCOPE("CyVekyr.observeArea");

    ObservationResult r;
    const LocomotionDomain kind = domain.kind();
    std::set<MemoryCellKey> visited;
    std::vector<MemoryCellKey> frontier;
    const MemoryCellKey seed = domain.memoryCellAt(eye);
    frontier.push_back(seed);
    visited.insert(seed);
    std::vector<MemoryCellKey> nb;
    for (std::size_t i = 0; i < frontier.size(); ++i) {
        const MemoryCellKey c = frontier[i];
        if (layer.markExplored(kind, c, time)) ++r.cellsDiscovered;
        nb.clear();
        domain.memoryCellNeighbors(c, nb);
        for (const MemoryCellKey& n : nb) {
            if (visited.count(n) || !domain.tileInWorld(n.tile)) continue;
            visited.insert(n);
            if (distance(domain.memoryCellCenter(n, eye), eye) <= radius) frontier.push_back(n);
        }
    }
    if (truth) {
        std::vector<ObstacleId> ids;
        truth->query(DAabb::fromCenterExtents(eye, {radius, radius, radius}), ids);
        for (ObstacleId id : ids) {
            if (truth->signedDistance(id, eye) > radius) continue;
            const ObstacleMemory* before = layer.obstacle(id);
            const bool wasBlocking = before && knownStateBlocks(before->state);
            const KnownState st = toKnownState(truth->state(id));
            if (layer.setObstacle(id, st, time, 1.0f, true)) ++r.obstaclesObserved;
            if (knownStateBlocks(st) && !wasBlocking) r.newlyBlocking.push_back(id);
        }
    }
    return r;
}

bool observeObstacle(NavMemoryLayer& layer, ObstacleId id, KnownState state, double time, float confidence) {
    return layer.setObstacle(id, state, time, confidence, true);
}

} // namespace cyvekyr
