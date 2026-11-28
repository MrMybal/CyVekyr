// Gravity fields, geometric predicates and the in-memory BVH triangle provider.
#include "cyvekyr/geometry/GeometryMath.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/geometry/NavGeometryProvider.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <utility>

namespace cyvekyr {

// ---------------------------------------------------------------------------------------------
// Gravity
// ---------------------------------------------------------------------------------------------
UniformGravity::UniformGravity(const double3& upDir, double g) : up_(normalize(upDir)), g_(g) {}

RadialGravity::RadialGravity(const WorldPos& center, double surfaceRadius, double surfaceG)
    : center_(center), radius_(surfaceRadius), g_(surfaceG) {}

double3 RadialGravity::up(const WorldPos& p) const noexcept { return normalizeOr(p - center_, double3{0.0, 1.0, 0.0}); }

double RadialGravity::magnitude(const WorldPos& p) const noexcept {
    const double r = std::max(distance(p, center_), radius_ * 1e-3);
    if (r <= radius_) return g_ * (r / radius_);
    return g_ * (radius_ * radius_) / (r * r);
}

TangentFrame makeTangentFrame(const double3& up, const double3& forwardHint) noexcept {
    TangentFrame f;
    f.up = normalizeOr(up, double3{0.0, 1.0, 0.0});
    double3 fwd = projectOnPlane(forwardHint, f.up);
    if (lengthSq(fwd) < 1e-12) {
        fwd = projectOnPlane(std::abs(f.up.x) < 0.9 ? double3{1.0, 0.0, 0.0} : double3{0.0, 0.0, 1.0}, f.up);
    }
    f.forward = normalize(fwd);
    f.right = cross(f.up, f.forward);
    return f;
}

// ---------------------------------------------------------------------------------------------
// Geometric predicates
// ---------------------------------------------------------------------------------------------
namespace geom {

namespace {
inline bool axisTest(const double3& axis, const double3& v0, const double3& v1, const double3& v2, const double3& h) {
    const double p0 = dot(v0, axis), p1 = dot(v1, axis), p2 = dot(v2, axis);
    const double r = h.x * std::abs(axis.x) + h.y * std::abs(axis.y) + h.z * std::abs(axis.z);
    const double mn = std::min(p0, std::min(p1, p2));
    const double mx = std::max(p0, std::max(p1, p2));
    return !(mn > r || mx < -r);
}
} // namespace

bool triangleOverlapsAabb(const double3& a, const double3& b, const double3& c, const double3& boxCenter,
                          const double3& h) noexcept {
    const double3 v0 = a - boxCenter, v1 = b - boxCenter, v2 = c - boxCenter;
    // Box axes
    if (std::max(v0.x, std::max(v1.x, v2.x)) < -h.x || std::min(v0.x, std::min(v1.x, v2.x)) > h.x) return false;
    if (std::max(v0.y, std::max(v1.y, v2.y)) < -h.y || std::min(v0.y, std::min(v1.y, v2.y)) > h.y) return false;
    if (std::max(v0.z, std::max(v1.z, v2.z)) < -h.z || std::min(v0.z, std::min(v1.z, v2.z)) > h.z) return false;
    const double3 e0 = v1 - v0, e1 = v2 - v1, e2 = v0 - v2;
    // Triangle normal
    const double3 n = cross(e0, e1);
    {
        const double d = dot(n, v0);
        const double r = h.x * std::abs(n.x) + h.y * std::abs(n.y) + h.z * std::abs(n.z);
        if (d > r || d < -r) return false;
    }
    const double3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const double3 edges[3] = {e0, e1, e2};
    for (const auto& ax : axes) {
        for (const auto& ed : edges) {
            const double3 axis = cross(ax, ed);
            if (lengthSq(axis) < 1e-30) continue;
            if (!axisTest(axis, v0, v1, v2, h)) return false;
        }
    }
    return true;
}

bool segmentTriangle(const double3& a, const double3& b, const double3& v0, const double3& v1, const double3& v2,
                     double& tOut) noexcept {
    const double3 dir = b - a;
    const double3 e1 = v1 - v0, e2 = v2 - v0;
    const double3 p = cross(dir, e2);
    const double det = dot(e1, p);
    if (std::abs(det) < 1e-18) return false;
    const double inv = 1.0 / det;
    const double3 s = a - v0;
    const double u = dot(s, p) * inv;
    if (u < 0.0 || u > 1.0) return false;
    const double3 q = cross(s, e1);
    const double v = dot(dir, q) * inv;
    if (v < 0.0 || u + v > 1.0) return false;
    const double t = dot(e2, q) * inv;
    if (t < 0.0 || t > 1.0) return false;
    tOut = t;
    return true;
}

double3 closestPointOnTriangle(const double3& p, const double3& a, const double3& b, const double3& c) noexcept {
    const double3 ab = b - a, ac = c - a, ap = p - a;
    const double d1 = dot(ab, ap), d2 = dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) return a;
    const double3 bp = p - b;
    const double d3 = dot(ab, bp), d4 = dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) return b;
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) return a + ab * (d1 / (d1 - d3));
    const double3 cp = p - c;
    const double d5 = dot(ab, cp), d6 = dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) return c;
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) return a + ac * (d2 / (d2 - d6));
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    const double denom = 1.0 / (va + vb + vc);
    return a + ab * (vb * denom) + ac * (vc * denom);
}

bool segmentAabb(const double3& a, const double3& b, const double3& bmin, const double3& bmax, double& tEnter,
                 double& tExit) noexcept {
    double t0 = 0.0, t1 = 1.0;
    const double3 d = b - a;
    for (int i = 0; i < 3; ++i) {
        const double o = a[i], dd = d[i], mn = bmin[i], mx = bmax[i];
        if (std::abs(dd) < 1e-300) {
            if (o < mn || o > mx) return false;
            continue;
        }
        double ta = (mn - o) / dd, tb = (mx - o) / dd;
        if (ta > tb) std::swap(ta, tb);
        t0 = std::max(t0, ta);
        t1 = std::min(t1, tb);
        if (t0 > t1) return false;
    }
    tEnter = t0;
    tExit = t1;
    return true;
}

double closestParamOnSegment(const double3& p, const double3& a, const double3& b) noexcept {
    const double3 ab = b - a;
    const double l2 = lengthSq(ab);
    if (l2 < 1e-30) return 0.0;
    return std::clamp(dot(p - a, ab) / l2, 0.0, 1.0);
}

double pointSegmentDistance(const double3& p, const double3& a, const double3& b) noexcept {
    return distance(p, lerp(a, b, closestParamOnSegment(p, a, b)));
}

double3 triangleNormal(const double3& a, const double3& b, const double3& c) noexcept {
    return normalizeOr(cross(b - a, c - a), double3{0.0, 1.0, 0.0});
}

} // namespace geom

// ---------------------------------------------------------------------------------------------
// Providers
// ---------------------------------------------------------------------------------------------
bool INavGeometryProvider::hasGeometry(const Aabb3d& region) const {
    std::vector<NavTriangle> tmp;
    collectTriangles(region, tmp);
    return !tmp.empty();
}

void TriangleMeshProvider::addTriangle(const WorldPos& a, const WorldPos& b, const WorldPos& c, u32 flags) {
    NavTriangle t;
    t.v[0] = a;
    t.v[1] = b;
    t.v[2] = c;
    t.flags = flags;
    triangles_.push_back(t);
    built_ = false;
}

void TriangleMeshProvider::addQuad(const WorldPos& a, const WorldPos& b, const WorldPos& c, const WorldPos& d, u32 su,
                                   u32 sv, u32 flags) {
    su = std::max(1u, su);
    sv = std::max(1u, sv);
    auto at = [&](double u, double v) { return lerp(lerp(a, b, u), lerp(d, c, u), v); };
    for (u32 j = 0; j < sv; ++j) {
        for (u32 i = 0; i < su; ++i) {
            const double u0 = static_cast<double>(i) / su, u1 = static_cast<double>(i + 1) / su;
            const double v0 = static_cast<double>(j) / sv, v1 = static_cast<double>(j + 1) / sv;
            const WorldPos p00 = at(u0, v0), p10 = at(u1, v0), p11 = at(u1, v1), p01 = at(u0, v1);
            addTriangle(p00, p10, p11, flags);
            addTriangle(p00, p11, p01, flags);
        }
    }
}

void TriangleMeshProvider::addBox(const WorldPos& center, const double3& h, const Quatd& rot, u32 subdiv, bool inward,
                                  u32 flags) {
    auto P = [&](double x, double y, double z) { return center + rot.rotate(double3{x * h.x, y * h.y, z * h.z}); };
    // Each face: corners counter-clockwise seen from outside.
    const std::array<std::array<double3, 4>, 6> faces = {{
        {{{1, -1, -1}, {1, 1, -1}, {1, 1, 1}, {1, -1, 1}}},     // +X
        {{{-1, -1, 1}, {-1, 1, 1}, {-1, 1, -1}, {-1, -1, -1}}}, // -X
        {{{-1, 1, -1}, {-1, 1, 1}, {1, 1, 1}, {1, 1, -1}}},     // +Y
        {{{-1, -1, 1}, {-1, -1, -1}, {1, -1, -1}, {1, -1, 1}}}, // -Y
        {{{-1, -1, 1}, {1, -1, 1}, {1, 1, 1}, {-1, 1, 1}}},     // +Z
        {{{1, -1, -1}, {-1, -1, -1}, {-1, 1, -1}, {1, 1, -1}}}, // -Z
    }};
    for (const auto& f : faces) {
        WorldPos q[4];
        for (int i = 0; i < 4; ++i) q[i] = P(f[i].x, f[i].y, f[i].z);
        if (inward) addQuad(q[3], q[2], q[1], q[0], subdiv, subdiv, flags);
        else addQuad(q[0], q[1], q[2], q[3], subdiv, subdiv, flags);
    }
}

void TriangleMeshProvider::addIcosphere(const WorldPos& center, double radius, u32 subdivisions, bool inward,
                                        u32 flags) {
    const double t = (1.0 + std::sqrt(5.0)) / 2.0;
    std::vector<double3> v = {{-1, t, 0}, {1, t, 0}, {-1, -t, 0}, {1, -t, 0}, {0, -1, t}, {0, 1, t},
                              {0, -1, -t}, {0, 1, -t}, {t, 0, -1}, {t, 0, 1}, {-t, 0, -1}, {-t, 0, 1}};
    for (auto& p : v) p = normalize(p);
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
            v.push_back(normalize((v[a] + v[b]) * 0.5));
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
        const WorldPos a = center + v[tri[0]] * radius, b = center + v[tri[1]] * radius, c = center + v[tri[2]] * radius;
        if (inward) addTriangle(a, c, b, flags);
        else addTriangle(a, b, c, flags);
    }
}

void TriangleMeshProvider::addMesh(const double3* vertices, std::size_t vertexCount, const u32* indices,
                                   std::size_t indexCount, const Quatd& rotation, const WorldPos& translation,
                                   double scale, u32 flags) {
    for (std::size_t i = 0; i + 2 < indexCount; i += 3) {
        const u32 i0 = indices[i], i1 = indices[i + 1], i2 = indices[i + 2];
        if (i0 >= vertexCount || i1 >= vertexCount || i2 >= vertexCount) continue;
        addTriangle(translation + rotation.rotate(vertices[i0] * scale), translation + rotation.rotate(vertices[i1] * scale),
                    translation + rotation.rotate(vertices[i2] * scale), flags);
    }
}

void TriangleMeshProvider::setWorldBounds(const Aabb3d& bounds) {
    explicitBounds_ = bounds;
    hasExplicitBounds_ = true;
}

u32 TriangleMeshProvider::buildNode(u32 begin, u32 end, std::vector<Aabb3d>& triBounds,
                                    std::vector<double3>& centroids) {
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
        Aabb3d b;
        Aabb3d cb;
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
        const double3 ext = cb.max - cb.min;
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
    std::vector<Aabb3d> triBounds(triangles_.size());
    std::vector<double3> centroids(triangles_.size());
    bounds_ = Aabb3d{};
    for (std::size_t i = 0; i < triangles_.size(); ++i) {
        order_[i] = static_cast<u32>(i);
        Aabb3d b;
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
}

Aabb3d TriangleMeshProvider::worldBounds() const {
    if (hasExplicitBounds_) return explicitBounds_;
    if (!bounds_.valid()) return Aabb3d::fromMinMax({-1, -1, -1}, {1, 1, 1});
    return bounds_.inflated(padding_);
}

void TriangleMeshProvider::collectTriangles(const Aabb3d& region, std::vector<NavTriangle>& out) const {
    if (!built_ || nodes_.empty()) return;
    const double3 c = region.center(), h = region.extents();
    u32 stack[128];
    u32 sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        const BvhNode& n = nodes_[stack[--sp]];
        if (!n.bounds.overlaps(region)) continue;
        if (n.count > 0) {
            for (u32 i = 0; i < n.count; ++i) {
                const NavTriangle& t = triangles_[order_[n.first + i]];
                if (geom::triangleOverlapsAabb(t.v[0], t.v[1], t.v[2], c, h)) out.push_back(t);
            }
        } else if (sp + 2 <= 128) {
            stack[sp++] = n.first + 1;
            stack[sp++] = n.first;
        }
    }
}

bool TriangleMeshProvider::hasGeometry(const Aabb3d& region) const {
    if (!built_ || nodes_.empty()) return false;
    const double3 c = region.center(), h = region.extents();
    u32 stack[128];
    u32 sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
        const BvhNode& n = nodes_[stack[--sp]];
        if (!n.bounds.overlaps(region)) continue;
        if (n.count > 0) {
            for (u32 i = 0; i < n.count; ++i) {
                const NavTriangle& t = triangles_[order_[n.first + i]];
                if (geom::triangleOverlapsAabb(t.v[0], t.v[1], t.v[2], c, h)) return true;
            }
        } else if (sp + 2 <= 128) {
            stack[sp++] = n.first + 1;
            stack[sp++] = n.first;
        }
    }
    return false;
}

} // namespace cyvekyr
