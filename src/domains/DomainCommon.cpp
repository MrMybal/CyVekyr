// DynamicObstacleSet + INavDomain shared helpers.
#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/NavDomain.h"

#include <cyskalyr/core/Math.h>
#include <algorithm>
#include <set>

using cysokl::u8;
using cysokl::u32;
using cysokl::u64;
using cyskalyr::DQuat;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

namespace cyvekyr {

// ---------------------------------------------------------------------------------------------
// DynamicObstacleSet
// ---------------------------------------------------------------------------------------------
namespace {

double sdBox(const DVec3& p, const DVec3& h) {
    const DVec3 q{cyskalyr::abs(p.x) - h.x, cyskalyr::abs(p.y) - h.y, cyskalyr::abs(p.z) - h.z};
    const DVec3 qp{std::max(q.x, 0.0), std::max(q.y, 0.0), std::max(q.z, 0.0)};
    return length(qp) + std::min(std::max(q.x, std::max(q.y, q.z)), 0.0);
}

} // namespace

double DynamicObstacleSet::signedDistance(const ObstacleDesc& d, const DVec3& p) {
    const DVec3 l = cyskalyr::rotate(cyskalyr::conjugate(d.rotation), p - d.center);
    switch (d.shape) {
    case ObstacleShape::Box: return sdBox(l, d.halfExtents);
    case ObstacleShape::Cylinder: {
        const double radial = cyskalyr::sqrt(l.y * l.y + l.x * l.x) - d.radius;
        const double axial = cyskalyr::abs(l.z) - d.halfHeight;
        const double outside = cyskalyr::sqrt(std::max(radial, 0.0) * std::max(radial, 0.0) +
                                         std::max(axial, 0.0) * std::max(axial, 0.0));
        return outside + std::min(std::max(radial, axial), 0.0);
    }
    case ObstacleShape::Capsule: {
        const double z = std::clamp(l.z, -d.halfHeight, d.halfHeight);
        return length(DVec3{l.x, l.y, l.z - z}) - d.radius;
    }
    case ObstacleShape::Convex: {
        if (d.planes.empty()) return sdBox(l, d.halfExtents);
        double m = -1e300;
        for (const auto& pl : d.planes) m = std::max(m, cyskalyr::signedDistance(pl, l));
        return m;
    }
    }
    return 1e300;
}

DAabb DynamicObstacleSet::bounds(const ObstacleDesc& d) {
    DVec3 h = d.halfExtents;
    if (d.shape == ObstacleShape::Cylinder) h = {d.radius, d.radius, d.halfHeight};
    if (d.shape == ObstacleShape::Capsule) h = {d.radius, d.radius, d.halfHeight + d.radius};
    // Rotated local box -> world AABB.
    DAabb b;
    for (int i = 0; i < 8; ++i) {
        const DVec3 c{(i & 1) ? h.x : -h.x, (i & 2) ? h.y : -h.y, (i & 4) ? h.z : -h.z};
        b.expand(d.center + cyskalyr::rotate(d.rotation, c));
    }
    return b;
}

ObstacleId DynamicObstacleSet::add(const ObstacleDesc& desc) {
    Slot s;
    s.desc = desc;
    s.desc.rotation = cyskalyr::normalizeOr(desc.rotation, cyskalyr::DQuat::identity(), 0.0);
    s.bounds = bounds(s.desc);
    s.alive = true;
    // Reuse the first free slot (ids stay small and deterministic).
    std::size_t idx = slots_.size();
    for (std::size_t i = 0; i < slots_.size(); ++i) {
        if (!slots_[i].alive) {
            idx = i;
            break;
        }
    }
    if (idx == slots_.size()) slots_.push_back(s);
    else slots_[idx] = s;
    ++count_;
    ++revision_;
    dirty_.push_back({revision_, changeRevision(), s.bounds});
    return static_cast<ObstacleId>(idx + 1);
}

bool DynamicObstacleSet::remove(ObstacleId id) {
    if (id == kNoObstacle || id > slots_.size() || !slots_[id - 1].alive) return false;
    slots_[id - 1].alive = false;
    --count_;
    ++revision_;
    dirty_.push_back({revision_, changeRevision(), slots_[id - 1].bounds});
    return true;
}

bool DynamicObstacleSet::setState(ObstacleId id, ObstacleState st) {
    if (id == kNoObstacle || id > slots_.size() || !slots_[id - 1].alive) return false;
    if (slots_[id - 1].desc.state != st) {
        slots_[id - 1].desc.state = st;
        ++stateRevision_;
        if (stateDirty_.size() >= kMaxStateHistory) {
            const std::size_t half = kMaxStateHistory / 2;
            trimmedChange_ = std::max(trimmedChange_, stateDirty_[half - 1].change);
            stateDirty_.erase(stateDirty_.begin(), stateDirty_.begin() + static_cast<std::ptrdiff_t>(half));
        }
        stateDirty_.push_back({revision_, changeRevision(), slots_[id - 1].bounds});
    }
    return true;
}

bool DynamicObstacleSet::setTransform(ObstacleId id, const DVec3& center, const DQuat& rotation) {
    if (id == kNoObstacle || id > slots_.size() || !slots_[id - 1].alive) return false;
    Slot& s = slots_[id - 1];
    const DAabb old = s.bounds;
    s.desc.center = center;
    s.desc.rotation = cyskalyr::normalizeOr(rotation, cyskalyr::DQuat::identity(), 0.0);
    s.bounds = bounds(s.desc);
    ++revision_;
    dirty_.push_back({revision_, changeRevision(), old});
    dirty_.push_back({revision_, changeRevision(), s.bounds});
    return true;
}

const ObstacleDesc* DynamicObstacleSet::get(ObstacleId id) const {
    if (id == kNoObstacle || id > slots_.size() || !slots_[id - 1].alive) return nullptr;
    return &slots_[id - 1].desc;
}

bool DynamicObstacleSet::blocks(ObstacleId id) const {
    const ObstacleDesc* d = get(id);
    return d && d->state != ObstacleState::Open;
}

ObstacleState DynamicObstacleSet::state(ObstacleId id) const {
    const ObstacleDesc* d = get(id);
    return d ? d->state : ObstacleState::Open;
}

double DynamicObstacleSet::signedDistance(ObstacleId id, const DVec3& p) const {
    const ObstacleDesc* d = get(id);
    return d ? signedDistance(*d, p) : 1e300;
}

DAabb DynamicObstacleSet::bounds(ObstacleId id) const {
    if (id == kNoObstacle || id > slots_.size() || !slots_[id - 1].alive) return DAabb{};
    return slots_[id - 1].bounds;
}

void DynamicObstacleSet::query(const DAabb& region, std::vector<ObstacleId>& out) const {
    for (std::size_t i = 0; i < slots_.size(); ++i) {
        if (slots_[i].alive && cyskalyr::overlaps(slots_[i].bounds, region)) out.push_back(static_cast<ObstacleId>(i + 1));
    }
}

ObstacleId DynamicObstacleSet::firstOverlapping(const DAabb& box, double inflate, bool onlyBlocking) const {
    const DAabb q = cyskalyr::inflated(box, inflate);
    const DVec3 c = box.center();
    const DVec3 h = box.extents();
    const double halfDiag = length(h);
    for (std::size_t i = 0; i < slots_.size(); ++i) {
        const Slot& s = slots_[i];
        if (!s.alive || !cyskalyr::overlaps(s.bounds, q)) continue;
        if (onlyBlocking && s.desc.state == ObstacleState::Open) continue;
        // Conservative sphere test around the box centre, refined by the box corners' closest point.
        if (signedDistance(s.desc, c) <= halfDiag + inflate) return static_cast<ObstacleId>(i + 1);
    }
    return kNoObstacle;
}

void DynamicObstacleSet::dirtyRegionsSince(u64 sinceRevision, std::vector<DAabb>& out) const {
    for (const auto& d : dirty_) {
        if (d.revision > sinceRevision) out.push_back(d.region);
    }
}

bool DynamicObstacleSet::changedRegionsSince(u64 sinceChange, std::vector<DAabb>& out) const {
    if (sinceChange < trimmedChange_) return false;
    for (const auto* history : {&dirty_, &stateDirty_}) {
        for (const Dirty& d : *history) {
            if (d.change > sinceChange) out.push_back(d.region);
        }
    }
    return true;
}

void DynamicObstacleSet::trimDirtyHistory(u64 revision) {
    for (auto* history : {&dirty_, &stateDirty_}) {
        const auto first = std::remove_if(history->begin(), history->end(), [&](const Dirty& d) {
            if (d.revision > revision) return false;
            trimmedChange_ = std::max(trimmedChange_, d.change);
            return true;
        });
        history->erase(first, history->end());
    }
}

void DynamicObstacleSet::ids(std::vector<ObstacleId>& out) const {
    for (std::size_t i = 0; i < slots_.size(); ++i) {
        if (slots_[i].alive) out.push_back(static_cast<ObstacleId>(i + 1));
    }
}

// ---------------------------------------------------------------------------------------------
// INavDomain helpers
// ---------------------------------------------------------------------------------------------
bool INavDomain::buildTileNow(const TileKey& key) {
    if (!tileInWorld(key)) return false;
    auto data = buildTile(key);
    if (!data) return false;
    commitTile(std::move(data));
    return true;
}

u32 INavDomain::buildTilesInRegion(const DAabb& region, u8 level) {
    std::set<TileKey> keys;
    const double step = tileSize(level) * 0.5;
    const DVec3 ext = region.upper - region.lower;
    const int nx = std::max(1, cyskalyr::ceilToInt(ext.x / step) + 1);
    const int ny = std::max(1, cyskalyr::ceilToInt(ext.y / step) + 1);
    const int nz = std::max(1, cyskalyr::ceilToInt(ext.z / step) + 1);
    for (int iz = 0; iz < nz; ++iz) {
        for (int iy = 0; iy < ny; ++iy) {
            for (int ix = 0; ix < nx; ++ix) {
                const DVec3 p{std::min(region.upper.x, region.lower.x + ix * step),
                                 std::min(region.upper.y, region.lower.y + iy * step),
                                 std::min(region.upper.z, region.lower.z + iz * step)};
                const TileKey k = tileAt(p, level);
                if (tileInWorld(k)) keys.insert(k);
            }
        }
    }
    u32 built = 0;
    for (const TileKey& k : keys) {
        if (isTileBuilt(k)) continue;
        if (buildTileNow(k)) ++built;
    }
    return built;
}

bool INavDomain::lineOfSight(const DVec3& a, const DVec3& b, const INavQueryFilter* filter) const {
    const NavRaycastHit hit = raycast(a, b, filter, 1u << 20);
    return !hit.blocked && !hit.unknown;
}

bool INavDomain::locateFree(const DVec3& p, double maxDistance, const INavQueryFilter* filter, NavLocation& out, u8 level) const {
    if (!locate(p, maxDistance, out, level)) return false;
    const ObstacleId covering = fineNodeObstacle(out.node);
    if (covering == kNoObstacle || !obstacleBlocks(covering, filter)) return true;
    const DynamicObstacleSet* set = obstacles();
    if (!set) return false;
    const DVec3 from = out.position;
    const double depth = set->signedDistance(covering, from);
    const double reach = maxDistance + std::max(0.0, -depth);
    std::vector<FineNodeRef> nodes;
    fineNodesInBox(DAabb::fromCenterExtents(from, {reach, reach, reach}), out.node.tile.level, nodes);
    struct Exit {
        double d2;
        FineNodeRef node;
        DVec3 point;
    };
    std::vector<Exit> exits;
    for (const FineNodeRef& n : nodes) {
        const ObstacleId o = fineNodeObstacle(n);
        if (o != kNoObstacle && obstacleBlocks(o, filter)) continue;
        const DVec3 q = closestPointOnNode(n, from);
        const double d2 = lengthSquared(q - from);
        if (d2 <= reach * reach) exits.push_back({d2, n, q});
    }
    std::sort(exits.begin(), exits.end(), [](const Exit& a, const Exit& b) { return a.d2 != b.d2 ? a.d2 < b.d2 : a.node < b.node; });
    /// The covering obstacle lets the agent back out; every other one keeps the caller's verdict.
    struct LeavingFilter final : INavQueryFilter {
        const INavDomain* domain = nullptr;
        const INavQueryFilter* base = nullptr;
        ObstacleId leaving = kNoObstacle;
        [[nodiscard]] bool obstacleBlocks(ObstacleId id) const override { return id != leaving && domain->obstacleBlocks(id, base); }
    } leaving;
    leaving.domain = this;
    leaving.base = filter;
    leaving.leaving = covering;
    for (const Exit& e : exits) {
        bool outward = true;
        for (int k = 1; k <= 8 && outward; ++k) {
            outward = set->signedDistance(covering, lerp(from, e.point, k / 8.0)) >= depth - 1.0; // 1 cm of tolerance
        }
        if (!outward || !lineOfSight(from, e.point, &leaving)) continue;
        out.node = e.node;
        out.position = e.point;
        out.normal = fineNodeNormal(e.node);
        return true;
    }
    return false;
}

u64 INavDomain::obstacleRevisionSynced() const {
    const DynamicObstacleSet* obs = obstacles();
    return obs ? obs->revision() : 0;
}

bool INavDomain::obstacleBlocks(ObstacleId id, const INavQueryFilter* filter) const {
    if (id == kNoObstacle) return false;
    if (filter) return filter->obstacleBlocks(id);
    const DynamicObstacleSet* obs = obstacles();
    return obs ? obs->blocks(id) : false;
}

} // namespace cyvekyr
