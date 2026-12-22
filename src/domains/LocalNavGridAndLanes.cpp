// LocalNavGrid (moving nested frames) and ZoneGraph (lanes).
#include "cyvekyr/domains/LocalNavGrid.h"
#include "cyvekyr/domains/ZoneGraph.h"

#include <cyskalyr/core/Math.h>
#include <algorithm>
#include <queue>

using cysokl::u32;
using cyskalyr::DQuat;
using cyskalyr::DVec3;

namespace cyvekyr {

// ---------------------------------------------------------------------------------------------
// FrameTransform / LocalNavGrid
// ---------------------------------------------------------------------------------------------
void FrameTransform::integrate(double dt) {
    pose.translation += linearVelocity * dt;
    pose.rotation = cyskalyr::integrateRotation(pose.rotation, angularVelocity, dt);
}

INavDomain* LocalNavGrid::domain(LocomotionDomain d) noexcept {
    switch (d) {
    case LocomotionDomain::Ground: return ground_.get();
    case LocomotionDomain::Surface: return surface_.get();
    case LocomotionDomain::Volumetric3D: return svo_.get();
    }
    return nullptr;
}

u32 LocalNavGrid::buildAll() {
    u32 n = 0;
    if (ground_) n += ground_->buildTilesInRegion(bounds_, 0);
    if (surface_) n += surface_->buildTilesInRegion(bounds_, 0);
    if (svo_) n += svo_->buildTilesInRegion(bounds_, 0);
    return n;
}

u32 LocalNavGridSystem::create(const LocalNavGridDesc& desc) {
    auto g = std::make_unique<LocalNavGrid>();
    g->id_ = static_cast<u32>(grids_.size() + 1);
    g->parent_ = desc.parent;
    g->frame_ = desc.frame;
    g->frame_.pose.rotation = cyskalyr::normalizeOr(desc.frame.pose.rotation, cyskalyr::DQuat::identity(), 0.0);
    g->bounds_ = desc.localBounds;
    g->gravity_ = std::make_unique<UniformGravity>(desc.localUp);
    if (desc.localGeometry) {
        if (desc.buildGround) {
            g->ground_ = std::make_unique<GroundNavMesh>(*desc.localGeometry, *g->gravity_, desc.ground, &g->obstacles_);
        }
        if (desc.buildSurface) {
            g->surface_ = std::make_unique<SurfaceNavGraph>(*desc.localGeometry, desc.surface, &g->obstacles_);
        }
        if (desc.buildVolumetric) {
            g->svo_ = std::make_unique<VolumetricSvo>(*desc.localGeometry, desc.svo, &g->obstacles_);
        }
    }
    grids_.push_back(std::move(g));
    return static_cast<u32>(grids_.size());
}

bool LocalNavGridSystem::destroy(u32 id) {
    if (id == 0 || id > grids_.size() || !grids_[id - 1]) return false;
    // Re-parent children to the destroyed grid's parent, preserving their world pose.
    const u32 parent = grids_[id - 1]->parent_;
    for (auto& g : grids_) {
        if (!g || g->parent_ != id) continue;
        const DVec3 worldPos = localToWorld(g->id_, {0, 0, 0});
        const DQuat worldRot = worldRotation(g->id_);
        g->frame_.pose.translation = parent == kWorldGrid ? worldPos : worldToLocal(parent, worldPos);
        g->frame_.pose.rotation = parent == kWorldGrid ? worldRot : cyskalyr::normalizeOr((cyskalyr::conjugate(worldRotation(parent)) * worldRot), cyskalyr::DQuat::identity(), 0.0);
        g->parent_ = parent;
    }
    grids_[id - 1].reset();
    return true;
}

LocalNavGrid* LocalNavGridSystem::grid(u32 id) {
    return (id == 0 || id > grids_.size()) ? nullptr : grids_[id - 1].get();
}
const LocalNavGrid* LocalNavGridSystem::grid(u32 id) const {
    return (id == 0 || id > grids_.size()) ? nullptr : grids_[id - 1].get();
}

DVec3 LocalNavGridSystem::localToWorld(u32 id, const DVec3& local) const {
    DVec3 p = local;
    for (const LocalNavGrid* g = grid(id); g; g = grid(g->parent_)) p = g->frame_.toParent(p);
    return p;
}

DVec3 LocalNavGridSystem::worldToLocal(u32 id, const DVec3& world) const {
    u32 chain[64];
    u32 n = 0;
    for (const LocalNavGrid* g = grid(id); g && n < 64; g = grid(g->parent_)) chain[n++] = g->id_;
    DVec3 p = world;
    for (u32 i = n; i > 0; --i) p = grid(chain[i - 1])->frame_.toLocal(p);
    return p;
}

DVec3 LocalNavGridSystem::directionToWorld(u32 id, const DVec3& d) const {
    DVec3 v = d;
    for (const LocalNavGrid* g = grid(id); g; g = grid(g->parent_)) v = g->frame_.dirToParent(v);
    return v;
}

DVec3 LocalNavGridSystem::directionToLocal(u32 id, const DVec3& d) const {
    return cyskalyr::rotate(cyskalyr::conjugate(worldRotation(id)), d);
}

DQuat LocalNavGridSystem::worldRotation(u32 id) const {
    DQuat q{};
    for (const LocalNavGrid* g = grid(id); g; g = grid(g->parent_)) q = g->frame_.pose.rotation * q;
    return cyskalyr::normalizeOr(q, cyskalyr::DQuat::identity(), 0.0);
}

DVec3 LocalNavGridSystem::transfer(u32 from, u32 to, const DVec3& p) const {
    const DVec3 w = from == kWorldGrid ? p : localToWorld(from, p);
    return to == kWorldGrid ? w : worldToLocal(to, w);
}

DVec3 LocalNavGridSystem::pointVelocityWorld(u32 id, const DVec3& local) const {
    DVec3 p = local;
    DVec3 v{};
    for (const LocalNavGrid* g = grid(id); g; g = grid(g->parent_)) {
        const FrameTransform& f = g->frame_;
        const DVec3 pp = f.toParent(p);
        v = f.dirToParent(v) + f.linearVelocity + cross(f.angularVelocity, pp - f.pose.translation);
        p = pp;
    }
    return v;
}

u32 LocalNavGridSystem::depth(u32 id) const {
    u32 d = 0;
    for (const LocalNavGrid* g = grid(id); g; g = grid(g->parent_)) ++d;
    return d;
}

u32 LocalNavGridSystem::innermostGridAt(const DVec3& world) const {
    u32 best = kWorldGrid, bestDepth = 0;
    for (const auto& g : grids_) {
        if (!g) continue;
        if (!cyskalyr::contains(g->bounds_, worldToLocal(g->id_, world))) continue;
        const u32 d = depth(g->id_);
        if (d > bestDepth) {
            bestDepth = d;
            best = g->id_;
        }
    }
    return best;
}

void LocalNavGridSystem::step(double dt) {
    for (auto& g : grids_) {
        if (g) g->frame_.integrate(dt);
    }
}

void LocalNavGridSystem::waypointsToWorld(u32 id, std::vector<NavWaypoint>& wps) const {
    for (auto& w : wps) {
        w.position = localToWorld(id, w.position);
        w.normal = directionToWorld(id, w.normal);
        w.tangentForward = directionToWorld(id, w.tangentForward);
    }
}

std::size_t LocalNavGridSystem::size() const noexcept {
    std::size_t n = 0;
    for (const auto& g : grids_) n += g ? 1u : 0u;
    return n;
}

// ---------------------------------------------------------------------------------------------
// ZoneGraph
// ---------------------------------------------------------------------------------------------
const ZoneGraph::Lane* ZoneGraph::get(LaneId id) const {
    return (id == kInvalidLane || id > lanes_.size()) ? nullptr : &lanes_[id - 1];
}

LaneId ZoneGraph::addLane(const LaneDesc& desc) {
    auto make = [&](const LaneDesc& d) {
        Lane l;
        l.desc = d;
        l.cumulative.assign(d.points.size(), 0.0);
        for (std::size_t i = 1; i < d.points.size(); ++i) {
            l.cumulative[i] = l.cumulative[i - 1] + distance(d.points[i - 1], d.points[i]);
        }
        lanes_.push_back(std::move(l));
        return static_cast<LaneId>(lanes_.size());
    };
    const LaneId fwd = make(desc);
    if (desc.bidirectional) {
        LaneDesc rev = desc;
        std::reverse(rev.points.begin(), rev.points.end());
        rev.bidirectional = false;
        const LaneId r = make(rev);
        lanes_[fwd - 1].reverse = r;
        lanes_[r - 1].reverse = fwd;
    }
    return fwd;
}

void ZoneGraph::connect(LaneId from, LaneId to) {
    if (!get(from) || !get(to)) return;
    auto& n = lanes_[from - 1].next;
    if (std::find(n.begin(), n.end(), to) == n.end()) n.push_back(to);
}

u32 ZoneGraph::autoConnect(double tolerance) {
    u32 made = 0;
    for (LaneId a = 1; a <= lanes_.size(); ++a) {
        const Lane& la = lanes_[a - 1];
        if (la.desc.points.empty()) continue;
        for (LaneId b = 1; b <= lanes_.size(); ++b) {
            if (a == b || b == la.reverse) continue;
            const Lane& lb = lanes_[b - 1];
            if (lb.desc.points.empty()) continue;
            if (distance(la.desc.points.back(), lb.desc.points.front()) <= tolerance) {
                const std::size_t before = la.next.size();
                connect(a, b);
                if (lanes_[a - 1].next.size() != before) ++made;
            }
        }
    }
    return made;
}

LaneId ZoneGraph::reverseOf(LaneId id) const {
    const Lane* l = get(id);
    return l ? l->reverse : kInvalidLane;
}

double ZoneGraph::laneLength(LaneId id) const {
    const Lane* l = get(id);
    return l && !l->cumulative.empty() ? l->cumulative.back() : 0.0;
}

const LaneDesc* ZoneGraph::lane(LaneId id) const {
    const Lane* l = get(id);
    return l ? &l->desc : nullptr;
}

const std::vector<LaneId>& ZoneGraph::successors(LaneId id) const {
    static const std::vector<LaneId> empty;
    const Lane* l = get(id);
    return l ? l->next : empty;
}

DVec3 ZoneGraph::positionAt(LaneId id, double s) const {
    const Lane* l = get(id);
    if (!l || l->desc.points.empty()) return {};
    if (l->desc.points.size() == 1) return l->desc.points[0];
    s = std::clamp(s, 0.0, l->cumulative.back());
    const auto it = std::upper_bound(l->cumulative.begin(), l->cumulative.end(), s);
    const std::size_t i = std::min<std::size_t>(static_cast<std::size_t>(it - l->cumulative.begin()), l->cumulative.size() - 1);
    const std::size_t i0 = i == 0 ? 0 : i - 1;
    const double seg = l->cumulative[i] - l->cumulative[i0];
    const double t = seg > 0.0 ? (s - l->cumulative[i0]) / seg : 0.0;
    return lerp(l->desc.points[i0], l->desc.points[i], t);
}

DVec3 ZoneGraph::tangentAt(LaneId id, double s) const {
    const double len = laneLength(id);
    const double e = std::min(50.0, len * 0.5);
    return normalizeOr(positionAt(id, std::min(len, s + e)) - positionAt(id, std::max(0.0, s - e)), DVec3{1, 0, 0}, 1e-300);
}

LaneLocation ZoneGraph::nearest(const DVec3& p, u32 requiredTags) const {
    LaneLocation best;
    double bestD = 1e300;
    for (LaneId id = 1; id <= lanes_.size(); ++id) {
        const Lane& l = lanes_[id - 1];
        if (requiredTags && (l.desc.tags & requiredTags) != requiredTags) continue;
        for (std::size_t i = 1; i < l.desc.points.size(); ++i) {
            const DVec3& a = l.desc.points[i - 1];
            const DVec3& b = l.desc.points[i];
            const DVec3 ab = b - a;
            const double len2 = lengthSquared(ab);
            const double t = len2 > 0.0 ? std::clamp(dot(p - a, ab) / len2, 0.0, 1.0) : 0.0;
            const DVec3 q = a + ab * t;
            const double d = distance(p, q);
            if (d < bestD) {
                bestD = d;
                best.lane = id;
                best.distance = l.cumulative[i - 1] + cyskalyr::sqrt(len2) * t;
                const DVec3 side = cross(DVec3{0, 0, 1}, normalizeOr(ab, DVec3{1, 0, 0}, 1e-300));
                best.lateral = dot(p - q, side);
            }
        }
    }
    return best;
}

bool ZoneGraph::findRoute(const LaneLocation& from, const LaneLocation& to, std::vector<LaneId>& route, double& length) const {
    route.clear();
    length = 0.0;
    if (!from.valid() || !to.valid()) return false;
    if (from.lane == to.lane && to.distance >= from.distance) {
        route.push_back(from.lane);
        length = to.distance - from.distance;
        return true;
    }
    const DVec3 goal = positionAt(to.lane, to.distance);
    std::vector<double> g(lanes_.size() + 1, 1e300);
    std::vector<LaneId> parent(lanes_.size() + 1, kInvalidLane);
    using E = std::pair<double, LaneId>;
    std::priority_queue<E, std::vector<E>, std::greater<E>> open;
    // Cost to reach the START of a lane.
    const double first = laneLength(from.lane) - from.distance;
    for (LaneId n : successors(from.lane)) {
        if (first < g[n]) {
            g[n] = first;
            parent[n] = from.lane;
            open.push({first + distance(positionAt(n, 0.0), goal), n});
        }
    }
    while (!open.empty()) {
        const auto [f, id] = open.top();
        open.pop();
        if (f - distance(positionAt(id, 0.0), goal) > g[id] + 1e-7) continue;
        if (id == to.lane) {
            length = g[id] + to.distance;
            route.push_back(id);
            for (LaneId c = parent[id]; c != from.lane; c = parent[c]) route.push_back(c); // `id` may be the start lane too
            route.push_back(from.lane);
            std::reverse(route.begin(), route.end());
            return true;
        }
        const double gEnd = g[id] + laneLength(id);
        for (LaneId n : successors(id)) {
            if (gEnd < g[n]) {
                g[n] = gEnd;
                parent[n] = id;
                open.push({gEnd + distance(positionAt(n, 0.0), goal), n});
            }
        }
    }
    return false;
}

bool ZoneGraph::advance(const std::vector<LaneId>& route, LaneCursor& c, double dist) const {
    while (c.routeIndex < route.size()) {
        const double len = laneLength(route[c.routeIndex]);
        if (c.s + dist <= len) {
            c.s += dist;
            return true;
        }
        dist -= (len - c.s);
        if (c.routeIndex + 1 >= route.size()) {
            c.s = len;
            return false;
        }
        ++c.routeIndex;
        c.s = 0.0;
    }
    return false;
}

DVec3 ZoneGraph::cursorPosition(const std::vector<LaneId>& route, const LaneCursor& c) const {
    if (route.empty()) return {};
    const std::size_t i = std::min(c.routeIndex, route.size() - 1);
    return positionAt(route[i], c.s);
}

void ZoneGraph::debugDraw(IDebugDraw& draw) const {
    for (const auto& l : lanes_) {
        for (std::size_t i = 1; i < l.desc.points.size(); ++i) draw.line(l.desc.points[i - 1], l.desc.points[i], debugColor(240, 200, 40));
    }
}

} // namespace cyvekyr
