// Gravity fields, geometric predicates and the in-memory BVH triangle provider.
#include <cyskalyr/core/Math.h>
#include <cyskalyr/geom/Triangle.h>
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/geometry/NavGeometryProvider.h"

#include <algorithm>
#include <array>
#include <map>
#include <utility>

using cysokl::u32;
using cyskalyr::DQuat;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

namespace cyvekyr {

// ---------------------------------------------------------------------------------------------
// Gravity
// ---------------------------------------------------------------------------------------------
UniformGravity::UniformGravity(const DVec3& upDir, double g) : up_(normalizeOr(upDir, DVec3{0.0, 0.0, 1.0}, 1e-300)), g_(g) {}

RadialGravity::RadialGravity(const DVec3& center, double surfaceRadius, double surfaceG)
    : center_(center), radius_(surfaceRadius), g_(surfaceG) {}

DVec3 RadialGravity::up(const DVec3& p) const noexcept { return normalizeOr(p - center_, DVec3{0.0, 0.0, 1.0}, 1e-300); }

double RadialGravity::magnitude(const DVec3& p) const noexcept {
    const double r = std::max(distance(p, center_), radius_ * 1e-3);
    if (r <= radius_) return g_ * (r / radius_);
    return g_ * (radius_ * radius_) / (r * r);
}

TangentFrame makeTangentFrame(const DVec3& up, const DVec3& forwardHint) noexcept {
    TangentFrame f;
    f.up = normalizeOr(up, DVec3{0.0, 0.0, 1.0}, 1e-300);
    DVec3 fwd = projectOnPlane(forwardHint, f.up);
    if (lengthSquared(fwd) < 1e-12) {
        fwd = projectOnPlane(cyskalyr::abs(f.up.y) < 0.9 ? DVec3{0.0, 1.0, 0.0} : DVec3{1.0, 0.0, 0.0}, f.up);
    }
    f.forward = normalizeOr(fwd, DVec3{0.0, 0.0, 1.0}, 1e-300);
    f.right = cross(f.up, f.forward);
    return f;
}

// ---------------------------------------------------------------------------------------------
// Providers
// ---------------------------------------------------------------------------------------------
bool INavGeometryProvider::hasGeometry(const DAabb& region) const {
    std::vector<NavTriangle> tmp;
    collectTriangles(region, tmp);
    return !tmp.empty();
}

void TriangleMeshProvider::addTriangle(const DVec3& a, const DVec3& b, const DVec3& c, u32 flags) {
    NavTriangle t;
    t.v[0] = a;
    t.v[1] = b;
    t.v[2] = c;
    t.flags = flags;
    triangles_.push_back(t);
    built_ = false;
}

void TriangleMeshProvider::addQuad(const DVec3& a, const DVec3& b, const DVec3& c, const DVec3& d, u32 su,
                                   u32 sv, u32 flags) {
    su = std::max(1u, su);
    sv = std::max(1u, sv);
    auto at = [&](double u, double v) { return lerp(lerp(a, b, u), lerp(d, c, u), v); };
    for (u32 j = 0; j < sv; ++j) {
        for (u32 i = 0; i < su; ++i) {
            const double u0 = static_cast<double>(i) / su, u1 = static_cast<double>(i + 1) / su;
            const double v0 = static_cast<double>(j) / sv, v1 = static_cast<double>(j + 1) / sv;
            const DVec3 p00 = at(u0, v0), p10 = at(u1, v0), p11 = at(u1, v1), p01 = at(u0, v1);
            addTriangle(p00, p10, p11, flags);
            addTriangle(p00, p11, p01, flags);
        }
    }
}

void TriangleMeshProvider::addBox(const DVec3& center, const DVec3& h, const DQuat& rot, u32 subdiv, bool inward,
                                  u32 flags) {
    auto P = [&](double x, double y, double z) { return center + cyskalyr::rotate(rot, DVec3{x * h.x, y * h.y, z * h.z}); };
    // Each face: cross(q1 - q0, q2 - q0) points out of the box (clockwise seen from outside, left-handed).
    const std::array<std::array<DVec3, 4>, 6> faces = {{
        {{{-1, 1, -1}, {-1, 1, 1}, {1, 1, 1}, {1, 1, -1}}},     // +Y
        {{{1, -1, -1}, {1, -1, 1}, {-1, -1, 1}, {-1, -1, -1}}}, // -Y
        {{{-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1}}},     // +Z
        {{{1, -1, -1}, {-1, -1, -1}, {-1, 1, -1}, {1, 1, -1}}}, // -Z
        {{{1, -1, -1}, {1, 1, -1}, {1, 1, 1}, {1, -1, 1}}},     // +X
        {{{-1, 1, -1}, {-1, -1, -1}, {-1, -1, 1}, {-1, 1, 1}}}, // -X
    }};
    for (const auto& f : faces) {
        DVec3 q[4];
        for (int i = 0; i < 4; ++i) q[i] = P(f[i].x, f[i].y, f[i].z);
        if (inward) addQuad(q[3], q[2], q[1], q[0], subdiv, subdiv, flags);
        else addQuad(q[0], q[1], q[2], q[3], subdiv, subdiv, flags);
    }
}

void TriangleMeshProvider::addIcosphere(const DVec3& center, double radius, u32 subdivisions, bool inward,
                                        u32 flags) {
    const double t = (1.0 + cyskalyr::sqrt(5.0)) / 2.0;
    std::vector<DVec3> v = {{0, -1, t}, {0, 1, t}, {0, -1, -t}, {0, 1, -t}, {t, 0, -1}, {t, 0, 1},
                              {-t, 0, -1}, {-t, 0, 1}, {-1, t, 0}, {1, t, 0}, {-1, -t, 0}, {1, -t, 0}};
    for (auto& p : v) p = normalizeOr(p, DVec3{0.0, 0.0, 1.0}, 1e-300);
    std::vector<std::array<u32, 3>> f = {{0, 11, 5}, {0, 5, 1},  {0, 1, 7},   {0, 7, 10}, {0, 10, 11},
                                         {1, 5, 9},  {5, 11, 4}, {11, 10, 2}, {10, 7, 6}, {7, 1, 8},
                                         {3, 9, 4},  {3, 4, 2},  {3, 2, 6},   {3, 6, 8},  {3, 8, 9},
                                         {4, 9, 5},  {2, 4, 11}, {6, 2, 10},  {8, 6, 7},  {9, 8, 1}};
    subdivisions = std::min(subdivisions, 6u);
    for (u32 s = 0; s < subdivisions; ++s) {
        std::map<std::pair<u32, u32>, u32> mid;
        auto midpoint = [&](u32 a, u32 b) {
            const auto key = std::make_pair(std::min(a, b), std::max(a, b));
            auto it = mid.find(key);
            if (it != mid.end()) return it->second;
            v.push_back(normalizeOr((v[a] + v[b]) * 0.5, DVec3{0.0, 0.0, 1.0}, 1e-300));
            const u32 idx = static_cast<u32>(v.size() - 1);
            mid.emplace(key, idx);
            return idx;
        };
        std::vector<std::array<u32, 3>> nf;
        nf.reserve(f.size() * 4);
        for (const auto& tri : f) {
            const u32 a = midpoint(tri[0], tri[1]), b = midpoint(tri[1], tri[2]), c = midpoint(tri[2], tri[0]);
            nf.push_back({tri[0], a, c});
            nf.push_back({tri[1], b, a});
            nf.push_back({tri[2], c, b});
            nf.push_back({a, b, c});
        }
        f.swap(nf);
    }
    for (const auto& tri : f) {
        const DVec3 a = center + v[tri[0]] * radius, b = center + v[tri[1]] * radius, c = center + v[tri[2]] * radius;
        if (inward) addTriangle(a, c, b, flags);
        else addTriangle(a, b, c, flags);
    }
}

void TriangleMeshProvider::addMesh(const DVec3* vertices, std::size_t vertexCount, const u32* indices,
                                   std::size_t indexCount, const DQuat& rotation, const DVec3& translation,
                                   double scale, u32 flags) {
    for (std::size_t i = 0; i + 2 < indexCount; i += 3) {
        const u32 i0 = indices[i], i1 = indices[i + 1], i2 = indices[i + 2];
        if (i0 >= vertexCount || i1 >= vertexCount || i2 >= vertexCount) continue;
        addTriangle(translation + cyskalyr::rotate(rotation, vertices[i0] * scale), translation + cyskalyr::rotate(rotation, vertices[i1] * scale),
                    translation + cyskalyr::rotate(rotation, vertices[i2] * scale), flags);
    }
}

void TriangleMeshProvider::setWorldBounds(const DAabb& bounds) {
    explicitBounds_ = bounds;
    hasExplicitBounds_ = true;
}

u32 TriangleMeshProvider::buildNode(u32 begin, u32 end, std::vector<DAabb>& triBounds,
                                    std::vector<DVec3>& centroids) {
    // Iterative build: each work item fills an already reserved node slot.
    struct Item {
        u32 node, begin, end;
    };
    std::vector<Item> work;
    nodes_.push_back({});
    work.push_back({0u, begin, end});
    while (!work.empty()) {
        const Item it = work.back();
        work.pop_back();
        DAabb b;
        DAabb cb;
        for (u32 i = it.begin; i < it.end; ++i) {
            b.expand(triBounds[order_[i]]);
            cb.expand(centroids[order_[i]]);
        }
        nodes_[it.node].bounds = b;
        const u32 n = it.end - it.begin;
        if (n <= 8) {
            nodes_[it.node].first = it.begin;
            nodes_[it.node].count = n;
            continue;
        }
        const DVec3 ext = cb.upper - cb.lower;
        const int axis = (ext.x >= ext.y && ext.x >= ext.z) ? 0 : (ext.y >= ext.z ? 1 : 2);
        const u32 midIdx = it.begin + n / 2;
        std::nth_element(order_.begin() + it.begin, order_.begin() + midIdx, order_.begin() + it.end,
                         [&](u32 a, u32 c) {
                             const double va = centroids[a][axis], vc = centroids[c][axis];
                             return va < vc || (va == vc && a < c);
                         });
        const u32 left = static_cast<u32>(nodes_.size());
        nodes_.push_back({});
        nodes_.push_back({});
        nodes_[it.node].first = left;
        nodes_[it.node].count = 0;
        work.push_back({left, it.begin, midIdx});
        work.push_back({left + 1, midIdx, it.end});
    }
    return 0;
}

void TriangleMeshProvider::build() {
    nodes_.clear();
    order_.resize(triangles_.size());
    std::vector<DAabb> triBounds(triangles_.size());
    std::vector<DVec3> centroids(triangles_.size());
    bounds_ = DAabb{};
    for (std::size_t i = 0; i < triangles_.size(); ++i) {
        order_[i] = static_cast<u32>(i);
        DAabb b;
        for (const auto& p : triangles_[i].v) b.expand(p);
        triBounds[i] = b;
        centroids[i] = (triangles_[i].v[0] + triangles_[i].v[1] + triangles_[i].v[2]) / 3.0;
        bounds_.expand(b);
    }
    if (!triangles_.empty()) {
        nodes_.reserve(triangles_.size());
        buildNode(0, static_cast<u32>(triangles_.size()), triBounds, centroids);
    }
    ++revision_;
    built_ = true;
    // What is new, in boxes of a few triangles added one after the other.
    const std::size_t step = std::max<std::size_t>(12, (triangles_.size() - builtTriangles_) / 256 + 1);
    for (std::size_t i = builtTriangles_; i < triangles_.size(); i += step) {
        DAabb region;
        for (std::size_t k = i; k < std::min(i + step, triangles_.size()); ++k) region.expand(triBounds[k]);
        added_.push_back({revision_, region});
    }
    builtTriangles_ = triangles_.size();
    if (added_.size() > kMaxAdded) {
        const std::size_t gone = added_.size() - kMaxAdded / 2;
        addedStart_ = added_[gone - 1].revision;
        added_.erase(added_.begin(), added_.begin() + static_cast<std::ptrdiff_t>(gone));
    }
}

bool TriangleMeshProvider::changedRegionsSince(cysokl::u64 sinceRevision, std::vector<DAabb>& out) const {
    if (sinceRevision < addedStart_) return false;
    for (const Added& a : added_) {
        if (a.revision > sinceRevision) out.push_back(a.region);
    }
    return true;
}

DAabb TriangleMeshProvider::worldBounds() const {
    if (hasExplicitBounds_) return explicitBounds_;
    if (bounds_.isEmpty()) return DAabb({-100, -100, -100}, {100, 100, 100});
    return cyskalyr::inflated(bounds_, padding_);
}

void TriangleMeshProvider::collectTriangles(const DAabb& region, std::vector<NavTriangle>& out) const {
    if (!built_ || nodes_.empty()) return;
    const DVec3 c = region.center(), h = region.extents();
    u32 stack[128];
    u32 sp = 0;
    stack[sp++] = 0;
    // The BVH is partitioned with std::nth_element, whose order of equal keys belongs to the
    // standard library: return the triangles in the order they were added, the same everywhere.
    std::vector<u32> hits;
    while (sp > 0) {
        const BvhNode& n = nodes_[stack[--sp]];
        if (!cyskalyr::overlaps(n.bounds, region)) continue;
        if (n.count > 0) {
            for (u32 i = 0; i < n.count; ++i) {
                const u32 index = order_[n.first + i];
                const NavTriangle& t = triangles_[index];
                if (cyskalyr::overlaps(cyskalyr::DTriangle{t.v[0], t.v[1], t.v[2]}, DAabb::fromCenterExtents(c, h))) hits.push_back(index);
            }
        } else if (sp + 2 <= 128) {
            stack[sp++] = n.first + 1;
            stack[sp++] = n.first;
        }
    }
    std::sort(hits.begin(), hits.end());
    out.reserve(out.size() + hits.size());
    for (const u32 index : hits) out.push_back(triangles_[index]);
}

bool TriangleMeshProvider::hasGeometry(const DAabb& region) const {
    if (!built_ || nodes_.empty()) return false;
    const DVec3 c = region.center(), h = region.extents();
    u32 stack[128];
    u32 sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        const BvhNode& n = nodes_[stack[--sp]];
        if (!cyskalyr::overlaps(n.bounds, region)) continue;
        if (n.count > 0) {
            for (u32 i = 0; i < n.count; ++i) {
                const NavTriangle& t = triangles_[order_[n.first + i]];
                if (cyskalyr::overlaps(cyskalyr::DTriangle{t.v[0], t.v[1], t.v[2]}, DAabb::fromCenterExtents(c, h))) return true;
            }
        } else if (sp + 2 <= 128) {
            stack[sp++] = n.first + 1;
            stack[sp++] = n.first;
        }
    }
    return false;
}

} // namespace cyvekyr
