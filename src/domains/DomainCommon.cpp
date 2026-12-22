// DynamicObstacleSet + INavDomain shared helpers.
#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/NavDomain.h"

#include <cyskalyr/core/Math.h>
#include <algorithm>
#include <functional>
#include <set>
#include <utility>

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
    if (free_.empty()) {
        if (slots_.size() + 1 >= kNextOwner) return kNoObstacle;
        slots_.emplace_back();
        free_.push_back(static_cast<ObstacleId>(slots_.size()));
    }
    // The free slot that was used the least (ids are deterministic).
    std::pop_heap(free_.begin(), free_.end(), std::greater<>{});
    const ObstacleId id = free_.back();
    free_.pop_back();
    s.id = id;
    slots_[slotOf(id)] = std::move(s);
    insertLeaf(id);
    ++count_;
    ++revision_;
    dirty_.push_back({revision_, changeRevision(), slots_[slotOf(id)].bounds});
    return id;
}

bool DynamicObstacleSet::remove(ObstacleId id) {
    Slot* s = slot(id);
    if (!s) return false;
    removeLeaf(id);
    s->id = kNoObstacle;
    if (id <= ~kNextOwner) { // else every number of this slot was given: it is not used any more
        free_.push_back(id + kNextOwner);
        std::push_heap(free_.begin(), free_.end(), std::greater<>{});
    }
    --count_;
    ++revision_;
    dirty_.push_back({revision_, changeRevision(), s->bounds});
    return true;
}

bool DynamicObstacleSet::setState(ObstacleId id, ObstacleState st) {
    Slot* s = slot(id);
    if (!s) return false;
    if (s->desc.state != st) {
        s->desc.state = st;
        ++stateRevision_;
        if (stateDirty_.size() >= kMaxStateHistory) {
            const std::size_t half = kMaxStateHistory / 2;
            trimmedChange_ = std::max(trimmedChange_, stateDirty_[half - 1].change);
            stateDirty_.erase(stateDirty_.begin(), stateDirty_.begin() + static_cast<std::ptrdiff_t>(half));
        }
        stateDirty_.push_back({revision_, changeRevision(), s->bounds});
    }
    return true;
}

bool DynamicObstacleSet::setTransform(ObstacleId id, const DVec3& center, const DQuat& rotation) {
    if (!slot(id)) return false;
    Slot& s = *slot(id);
    const DAabb old = s.bounds;
    s.desc.center = center;
    s.desc.rotation = cyskalyr::normalizeOr(rotation, cyskalyr::DQuat::identity(), 0.0);
    s.bounds = bounds(s.desc);
    removeLeaf(id);
    insertLeaf(id);
    ++revision_;
    dirty_.push_back({revision_, changeRevision(), old});
    dirty_.push_back({revision_, changeRevision(), s.bounds});
    return true;
}

const ObstacleDesc* DynamicObstacleSet::get(ObstacleId id) const {
    const Slot* s = slot(id);
    return s ? &s->desc : nullptr;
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

double DynamicObstacleSet::distanceTo(const ObstacleDesc& desc, const DVec3& a, const DVec3& b, double radius) {
    // Sphere tracing along the segment.
    const double len = distance(a, b);
    double t = 0.0;
    for (int it = 0; it < 64 && t <= len; ++it) {
        const DVec3 p = len > 0.0 ? lerp(a, b, t / len) : a;
        const double d = signedDistance(desc, p) - radius;
        if (d <= 1e-2) return t;
        t += d > 5.0 ? d : 5.0;
    }
    return -1.0;
}

DAabb DynamicObstacleSet::bounds(ObstacleId id) const {
    const Slot* s = slot(id);
    return s ? s->bounds : DAabb{};
}

// ---- Tree of boxes: insertion next to the box that grows the least, rotations that keep it balanced ----
namespace {

DAabb joined(const DAabb& a, const DAabb& b) {
    DAabb r = a;
    r.expand(b.lower);
    r.expand(b.upper);
    return r;
}

double halfArea(const DAabb& b) {
    const DVec3 e = b.upper - b.lower;
    return e.x * e.y + e.y * e.z + e.z * e.x;
}

} // namespace

u32 DynamicObstacleSet::newNode() {
    if (freeNode_ == kNone) {
        nodes_.emplace_back();
        return static_cast<u32>(nodes_.size() - 1);
    }
    const u32 n = freeNode_;
    freeNode_ = nodes_[n].parent;
    nodes_[n] = Node{};
    return n;
}

void DynamicObstacleSet::insertLeaf(ObstacleId id) {
    const DAabb& own = slots_[slotOf(id)].bounds;
    if (!cyskalyr::overlaps(own, own)) return; // not a number: nothing meets it, and it must not hide the others
    const u32 leaf = newNode();
    nodes_[leaf].box = slots_[slotOf(id)].bounds;
    nodes_[leaf].lowest = id;
    slots_[slotOf(id)].leaf = leaf;
    if (root_ == kNone) {
        root_ = leaf;
        return;
    }
    const DAabb box = nodes_[leaf].box;
    u32 sibling = root_;
    while (nodes_[sibling].height > 0) {
        const Node& n = nodes_[sibling];
        const double here = halfArea(joined(n.box, box)); // of a new parent for this node and the leaf
        const double inherited = here - halfArea(n.box);  // what every node above grows by, at least
        double cost[2];
        for (int k = 0; k < 2; ++k) {
            const Node& c = nodes_[n.child[k]];
            cost[k] = inherited + halfArea(joined(c.box, box)) - (c.height > 0 ? halfArea(c.box) : 0.0);
        }
        if (here < cost[0] && here < cost[1]) break;
        sibling = n.child[cost[0] <= cost[1] ? 0 : 1];
    }
    const u32 parent = newNode();
    const u32 above = nodes_[sibling].parent;
    nodes_[parent].parent = above;
    nodes_[parent].child[0] = sibling;
    nodes_[parent].child[1] = leaf;
    nodes_[sibling].parent = nodes_[leaf].parent = parent;
    if (above == kNone) root_ = parent;
    else nodes_[above].child[nodes_[above].child[0] == sibling ? 0 : 1] = parent;
    refit(parent);
}

void DynamicObstacleSet::removeLeaf(ObstacleId id) {
    const u32 leaf = slots_[slotOf(id)].leaf;
    if (leaf == kNone) return;
    const u32 parent = nodes_[leaf].parent;
    slots_[slotOf(id)].leaf = kNone;
    const auto release = [&](u32 n) {
        nodes_[n].parent = freeNode_;
        freeNode_ = n;
    };
    release(leaf);
    if (parent == kNone) {
        root_ = kNone;
        return;
    }
    const u32 sibling = nodes_[parent].child[nodes_[parent].child[0] == leaf ? 1 : 0];
    const u32 above = nodes_[parent].parent;
    nodes_[sibling].parent = above;
    release(parent);
    if (above == kNone) {
        root_ = sibling;
        return;
    }
    nodes_[above].child[nodes_[above].child[0] == parent ? 0 : 1] = sibling;
    refit(above);
}

/// Brings `node` and those above it up to date with their children, balanced again.
void DynamicObstacleSet::refit(u32 node) {
    const auto update = [&](u32 i) {
        Node& n = nodes_[i];
        const Node &a = nodes_[n.child[0]], &b = nodes_[n.child[1]];
        n.box = joined(a.box, b.box);
        n.lowest = std::min(a.lowest, b.lowest);
        n.height = 1 + std::max(a.height, b.height);
    };
    for (u32 i = node; i != kNone; i = nodes_[i].parent) {
        for (int k = 0; k < 2; ++k) {
            // The child `up` is two levels higher than the other: it takes the place of its parent, which takes its
            // lower child.
            const u32 up = nodes_[i].child[k];
            if (nodes_[up].height <= nodes_[nodes_[i].child[1 - k]].height + 1) continue;
            const int low = nodes_[nodes_[up].child[0]].height < nodes_[nodes_[up].child[1]].height ? 0 : 1;
            const u32 given = nodes_[up].child[low], above = nodes_[i].parent;
            nodes_[i].child[k] = given;
            nodes_[given].parent = i;
            nodes_[up].child[low] = i;
            nodes_[up].parent = above;
            nodes_[i].parent = up;
            if (above == kNone) root_ = up;
            else nodes_[above].child[nodes_[above].child[0] == i ? 0 : 1] = up;
            break;
        }
        update(i);
    }
}

void DynamicObstacleSet::query(const DAabb& region, std::vector<ObstacleId>& out) const {
    const std::ptrdiff_t first = static_cast<std::ptrdiff_t>(out.size());
    u32 stack[kStack];
    std::size_t n = 0;
    if (root_ != kNone) stack[n++] = root_;
    while (n > 0) {
        const Node& node = nodes_[stack[--n]];
        if (!cyskalyr::overlaps(node.box, region)) continue;
        if (node.height == 0) {
            out.push_back(node.lowest);
            continue;
        }
        stack[n++] = node.child[0];
        stack[n++] = node.child[1];
    }
    std::sort(out.begin() + first, out.end());
}

bool DynamicObstacleSet::touches(ObstacleId id, const DAabb& box, double inflate) const {
    const ObstacleDesc* d = get(id);
    return d && cyskalyr::overlaps(slots_[slotOf(id)].bounds, cyskalyr::inflated(box, inflate)) &&
           signedDistance(*d, box.center()) <= length(box.extents()) + inflate;
}

ObstacleId DynamicObstacleSet::firstOverlapping(const DAabb& box, double inflate, bool onlyBlocking) const {
    return lowestHit(cyskalyr::inflated(box, inflate), [&](ObstacleId id) {
        return !(onlyBlocking && slots_[slotOf(id)].desc.state == ObstacleState::Open) && touches(id, box, inflate);
    });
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
    const std::ptrdiff_t first = static_cast<std::ptrdiff_t>(out.size());
    for (const Slot& s : slots_) {
        if (s.id != kNoObstacle) out.push_back(s.id);
    }
    std::sort(out.begin() + first, out.end());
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

u32 INavDomain::rebuildOutdatedTiles() {
    (void)syncGeometry();
    std::vector<TileKey> keys;
    outdatedTiles(keys);
    u32 built = 0;
    for (const TileKey& k : keys) built += buildTileNow(k) ? 1u : 0u;
    return built;
}

u32 INavDomain::buildTilesInRegion(const DAabb& region, u8 level) {
    (void)syncGeometry();
    std::vector<TileKey> outdated;
    outdatedTiles(outdated);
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
        if (isTileBuilt(k) && !std::binary_search(outdated.begin(), outdated.end(), k)) continue;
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
