// Surface domain implementation.
#include <CyInsightLib/Macros.hpp>

#include "cyvekyr/domains/SurfaceNavGraph.h"

#include "cyvekyr/domains/DynamicObstacle.h"

#include <cyskalyr/core/Math.h>
#include <cyskalyr/core/Angle.h>
#include <cyskalyr/geom/Intersections.h>
#include <cyskalyr/geom/Triangle.h>
#include "cyvekyr/geometry/GravityField.h"
#include "domains/Grid3D.h"
#include "domains/GeometryChanges.h"
#include "domains/TileRevisions.h"

#include <algorithm>
#include <chrono>
#include <map>
#include <unordered_map>

using cysokl::u8;
using cysokl::u32;
using cysokl::u64;
using cysokl::i64;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

namespace cyvekyr {

namespace {

struct VKey {
    i64 x = 0, y = 0, z = 0;
    bool operator==(const VKey& o) const { return x == o.x && y == o.y && z == o.z; }
    bool operator<(const VKey& o) const {
        if (x != o.x) return x < o.x;
        if (y != o.y) return y < o.y;
        return z < o.z;
    }
};

struct EKey {
    VKey a, b;
    bool operator==(const EKey& o) const { return a == o.a && b == o.b; }
    bool operator<(const EKey& o) const {
        if (!(a == o.a)) return a < o.a;
        return b < o.b;
    }
};

struct EKeyHash {
    std::size_t operator()(const EKey& e) const noexcept {
        u64 h = 0x9E3779B97F4A7C15ull;
        const i64 v[6] = {e.a.x, e.a.y, e.a.z, e.b.x, e.b.y, e.b.z};
        for (i64 x : v) {
            h ^= static_cast<u64>(x) + 0x9E3779B97F4A7C15ull + (h << 6) + (h >> 2);
        }
        return static_cast<std::size_t>(h);
    }
};

EKey makeEdge(const VKey& a, const VKey& b) { return (b < a) ? EKey{b, a} : EKey{a, b}; }

struct SFace {
    DVec3 v[3]{};
    VKey k[3]{};
    DVec3 n{0, 0, 1};
    DVec3 c{};
    double area = 0.0;
    u32 island = 0;
};

struct SLink {
    FineNodeRef to{};
    DVec3 a{}, b{};
    float cost = 0.0f;
};

struct SIsland {
    DVec3 pos{};
    ObstacleId obstacle = kNoObstacle;
    std::vector<TileKey> touches;
};

struct SurfaceChunk final : TileBuildData {
    std::vector<SFace> faces;
    std::vector<u32> adjStart;
    std::vector<SLink> adj;
    std::vector<std::pair<u32, SLink>> ext;
    std::vector<std::pair<EKey, u32>> openEdges;
    std::vector<std::pair<u32, TileKey>> crossings; ///< (face, chunk that owns the face across one of its edges).
    std::vector<SIsland> islands;
    std::vector<ObstacleId> faceObstacle;
    DAabb bounds;
};

struct UF {
    std::vector<u32> p;
    explicit UF(u32 n) : p(n) {
        for (u32 i = 0; i < n; ++i) p[i] = i;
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

struct SurfaceNavGraph::Impl {
    const INavGeometryProvider& provider;
    SurfaceNavConfig cfg;
    const DynamicObstacleSet* obstacles;
    std::unordered_map<TileKey, std::unique_ptr<SurfaceChunk>, TileKeyHash> chunks;
    std::unordered_map<EKey, std::vector<FineNodeRef>, EKeyHash> registry;
    mutable std::unordered_map<TileKey, bool, TileKeyHash> presence;
    u64 revision = 1;
    TileRevisions tileRevisions;
    GeometryChanges geometry;
    u64 obstacleRevisionSeen = 0;
    DAabb world;
    double cosMax = 0.0;

    Impl(const INavGeometryProvider& p, const SurfaceNavConfig& c, const DynamicObstacleSet* o)
        : provider(p), cfg(c), obstacles(o), geometry(p) {
        world = provider.worldBounds();
        cosMax = cyskalyr::cos(cyskalyr::radians(std::min(179.9, cfg.maxDihedralDeg)));
        if (obstacles) obstacleRevisionSeen = obstacles->revision();
    }

    [[nodiscard]] VKey quantize(const DVec3& p) const {
        return {cyskalyr::roundToI64(p.x / cfg.weldEpsilon), cyskalyr::roundToI64(p.y / cfg.weldEpsilon),
                cyskalyr::roundToI64(p.z / cfg.weldEpsilon)};
    }
    [[nodiscard]] DAabb chunkBox(const TileKey& k) const { return grid3d::tileBounds(cfg.origin, cfg.chunkSize, k); }
    SurfaceChunk* chunk(const TileKey& k) {
        auto it = chunks.find(k);
        return it == chunks.end() ? nullptr : it->second.get();
    }
    const SurfaceChunk* chunk(const TileKey& k) const {
        auto it = chunks.find(k);
        return it == chunks.end() ? nullptr : it->second.get();
    }
    [[nodiscard]] bool hasGeometry(const TileKey& k) const {
        auto it = presence.find(k);
        if (it != presence.end()) return it->second;
        const bool v = provider.hasGeometry(chunkBox(k));
        presence.emplace(k, v);
        return v;
    }
    /// Longest edge of a face.
    [[nodiscard]] double faceLimit() const {
        return std::min(cfg.chunkSize, std::max(cfg.maxFaceSize, 16.0 * cfg.weldEpsilon));
    }
    /// Cuts the longest edge in the middle until every edge is within faceLimit(), and calls fn(v, k) for the parts
    /// that may touch `keep`. Whether and where an edge is cut depends only on its welded ends, so the faces on
    /// both sides of an edge, even of different chunks, still share the same edges.
    template <typename Fn>
    void splitFace(const DVec3 (&v)[3], const VKey (&k)[3], const DAabb& keep, Fn&& fn) const {
        DAabb b;
        for (const DVec3& p : v) b.expand(p);
        if (!cyskalyr::overlaps(b, keep)) return;
        const auto length2 = [&](int e) {
            const VKey &p = k[e], &q = k[(e + 1) % 3];
            return lengthSquared(DVec3{static_cast<double>(p.x - q.x), static_cast<double>(p.y - q.y), static_cast<double>(p.z - q.z)});
        };
        int e = 0;
        double longest = length2(0);
        for (int i = 1; i < 3; ++i) {
            const double l = length2(i);
            if (l > longest) {
                longest = l;
                e = i;
            }
        }
        const double limit = faceLimit() / cfg.weldEpsilon;
        if (longest <= limit * limit) return fn(v, k);
        const int p = e, q = (e + 1) % 3, r = (e + 2) % 3;
        const DVec3 mid = (v[p] + v[q]) * 0.5;
        const VKey mk{(k[p].x + k[q].x) >> 1, (k[p].y + k[q].y) >> 1, (k[p].z + k[q].z) >> 1};
        splitFace({v[p], mid, v[r]}, {k[p], mk, k[r]}, keep, fn);
        splitFace({mid, v[q], v[r]}, {mk, k[q], k[r]}, keep, fn);
    }

    [[nodiscard]] bool dihedralOk(const DVec3& a, const DVec3& b) const { return dot(a, b) >= cosMax - 1e-9; }

    std::unique_ptr<SurfaceChunk> buildStatic(const TileKey& key) const {
        const auto t0 = std::chrono::steady_clock::now();
        auto ch = std::make_unique<SurfaceChunk>();
        ch->key = key.withLevel(0);
        const DAabb box = chunkBox(key);
        const DAabb near = cyskalyr::inflated(box, cfg.agentHeight + 5.0);
        // The middle of an edge is within a third of a median of the centre: this reaches the faces across the edges.
        const DAabb reach = cyskalyr::inflated(box, std::max(cfg.agentHeight + 5.0, faceLimit() / 3.0 + 1.0));
        std::vector<NavTriangle> tris;
        ch->geometryRevision = provider.revision();
        ch->geometryRead = reach;
        provider.collectTriangles(reach, tris);
        std::vector<u32> blockers;
        for (u32 i = 0; i < tris.size(); ++i) {
            DAabb b;
            for (const DVec3& v : tris[i].v) b.expand(v);
            if (cyskalyr::overlaps(b, near)) blockers.push_back(i);
        }
        // Owned faces: centroid in [min, max), clear along the normal. The others only tell what lies across the edges.
        struct Outside {
            TileKey owner{};
            DVec3 n{};
        };
        std::vector<std::pair<EKey, Outside>> outside;
        for (u32 idx = 0; idx < tris.size(); ++idx) {
            const NavTriangle& t = tris[idx];
            if (t.flags & NavTri_NoSurface) continue;
            const DVec3 n = normalizeOr(cyskalyr::DTriangle{t.v[0], t.v[1], t.v[2]}.scaledNormal(), DVec3{0.0, 0.0, 1.0}, 1e-300);
            splitFace(t.v, {quantize(t.v[0]), quantize(t.v[1]), quantize(t.v[2])}, reach, [&](const DVec3(&v)[3], const VKey(&k)[3]) {
                SFace f;
                for (int i = 0; i < 3; ++i) {
                    f.v[i] = v[i];
                    f.k[i] = k[i];
                }
                f.n = n;
                f.c = (v[0] + v[1] + v[2]) / 3.0;
                f.area = 0.5 * length(cross(v[1] - v[0], v[2] - v[0]));
                if (f.area < 1e-4) return;
                if (f.c.x < box.lower.x || f.c.y < box.lower.y || f.c.z < box.lower.z || f.c.x >= box.upper.x || f.c.y >= box.upper.y ||
                    f.c.z >= box.upper.z) {
                    const Outside o{grid3d::tileAt(cfg.origin, cfg.chunkSize, f.c, 0), n};
                    for (int e = 0; e < 3; ++e) outside.emplace_back(makeEdge(k[e], k[(e + 1) % 3]), o);
                    return;
                }
                const cyskalyr::DSegment up{f.c + f.n * 2.0, f.c + f.n * cfg.agentHeight};
                for (const u32 j : blockers) {
                    if (j != idx && cyskalyr::intersect(up, cyskalyr::DTriangle{tris[j].v[0], tris[j].v[1], tris[j].v[2]}).hit) return;
                }
                ch->faces.push_back(f);
            });
        }
        std::stable_sort(outside.begin(), outside.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        // Internal adjacency via welded edges.
        std::map<EKey, std::vector<u32>> edgeFaces;
        for (u32 fi = 0; fi < ch->faces.size(); ++fi) {
            const SFace& f = ch->faces[fi];
            for (int e = 0; e < 3; ++e) edgeFaces[makeEdge(f.k[e], f.k[(e + 1) % 3])].push_back(fi);
        }
        std::vector<std::pair<u32, SLink>> tmp;
        for (const auto& [ek, fl] : edgeFaces) {
            if (fl.size() == 1) {
                ch->openEdges.emplace_back(ek, fl[0]);
                auto it = std::lower_bound(outside.begin(), outside.end(), ek, [](const auto& o, const EKey& k) { return o.first < k; });
                for (; it != outside.end() && it->first == ek; ++it) {
                    if (dihedralOk(ch->faces[fl[0]].n, it->second.n)) ch->crossings.emplace_back(fl[0], it->second.owner);
                }
                continue;
            }
            for (std::size_t i = 0; i < fl.size(); ++i) {
                for (std::size_t j = i + 1; j < fl.size(); ++j) {
                    const SFace& A = ch->faces[fl[i]];
                    const SFace& B = ch->faces[fl[j]];
                    if (!dihedralOk(A.n, B.n)) continue;
                    DVec3 ea{}, eb{};
                    bool foundA = false;
                    for (int k = 0; k < 3; ++k) {
                        if (A.k[k] == ek.a) ea = A.v[k];
                        if (A.k[k] == ek.b) {
                            eb = A.v[k];
                            foundA = true;
                        }
                    }
                    if (!foundA) continue;
                    const DVec3 mid = (ea + eb) * 0.5;
                    const float cost = static_cast<float>(distance(A.c, mid) + distance(mid, B.c));
                    tmp.emplace_back(fl[i], SLink{FineNodeRef{ch->key, fl[j]}, ea, eb, cost});
                    tmp.emplace_back(fl[j], SLink{FineNodeRef{ch->key, fl[i]}, ea, eb, cost});
                }
            }
        }
        std::stable_sort(tmp.begin(), tmp.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        ch->adjStart.assign(ch->faces.size() + 1, 0);
        for (const auto& e : tmp) ++ch->adjStart[e.first + 1];
        for (std::size_t i = 1; i < ch->adjStart.size(); ++i) ch->adjStart[i] += ch->adjStart[i - 1];
        for (const auto& e : tmp) ch->adj.push_back(e.second);
        // Bounds.
        DAabb b;
        for (const auto& f : ch->faces) {
            for (const auto& v : f.v) b.expand(v);
        }
        ch->bounds = !b.isEmpty() ? cyskalyr::inflated(b, cfg.agentHeight) : box;
        ch->faceObstacle.assign(ch->faces.size(), kNoObstacle);
        ch->buildMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        return ch;
    }

    /// Whether an agent somewhere on the face (raised to half its height) touches the obstacle, within a quarter
    /// of its radius: the distance changes by at most 1 cm per cm.
    [[nodiscard]] bool touches(const ObstacleDesc& d, const DVec3& a, const DVec3& b, const DVec3& c) const {
        const double reach = cfg.agentRadius + cfg.agentHeight * 0.5;
        const DVec3 m = (a + b + c) / 3.0;
        const double dist = DynamicObstacleSet::signedDistance(d, m) - reach;
        if (dist <= 0.0) return true;
        const double size = cyskalyr::sqrt(std::max({lengthSquared(a - m), lengthSquared(b - m), lengthSquared(c - m)}));
        if (dist > size || size <= std::max(1.0, cfg.agentRadius * 0.25)) return false;
        const DVec3 ab = (a + b) * 0.5, bc = (b + c) * 0.5, ca = (c + a) * 0.5;
        return touches(d, a, ab, ca) || touches(d, ab, b, bc) || touches(d, ca, bc, c) || touches(d, ab, bc, ca);
    }

    void tagObstacles(SurfaceChunk& ch) const {
        std::fill(ch.faceObstacle.begin(), ch.faceObstacle.end(), kNoObstacle);
        if (!obstacles) return;
        std::vector<ObstacleId> ids;
        obstacles->query(cyskalyr::inflated(ch.bounds, cfg.agentRadius), ids);
        for (ObstacleId id : ids) {
            const ObstacleDesc* d = obstacles->get(id);
            const DAabb ob = cyskalyr::inflated(obstacles->bounds(id), cfg.agentRadius + cfg.agentHeight);
            for (u32 i = 0; i < ch.faces.size(); ++i) {
                const SFace& f = ch.faces[i];
                if (ch.faceObstacle[i] != kNoObstacle) continue;
                DAabb b;
                for (const DVec3& v : f.v) b.expand(v);
                if (!cyskalyr::overlaps(ob, b)) continue;
                const DVec3 up = f.n * (cfg.agentHeight * 0.5);
                if (touches(*d, f.v[0] + up, f.v[1] + up, f.v[2] + up)) ch.faceObstacle[i] = id;
            }
        }
    }

    void buildIslands(SurfaceChunk& ch) const {
        const u32 n = static_cast<u32>(ch.faces.size());
        UF uf(n);
        for (u32 f = 0; f < n; ++f) {
            for (u32 l = ch.adjStart[f]; l < ch.adjStart[f + 1]; ++l) {
                if (ch.faceObstacle[f] == ch.faceObstacle[ch.adj[l].to.node]) uf.unite(f, ch.adj[l].to.node);
            }
        }
        ch.islands.clear();
        std::vector<u32> rootIsl(n, 0xFFFFFFFFu);
        std::vector<double> bestArea;
        for (u32 f = 0; f < n; ++f) {
            const u32 r = uf.find(f);
            if (rootIsl[r] == 0xFFFFFFFFu) {
                rootIsl[r] = static_cast<u32>(ch.islands.size());
                SIsland isl;
                isl.obstacle = ch.faceObstacle[f];
                isl.pos = ch.faces[f].c;
                ch.islands.push_back(isl);
                bestArea.push_back(-1.0);
            }
            const u32 id = rootIsl[r];
            ch.faces[f].island = id;
            if (ch.faces[f].area > bestArea[id]) {
                bestArea[id] = ch.faces[f].area;
                ch.islands[id].pos = ch.faces[f].c;
            }
        }
        for (const auto& [f, owner] : ch.crossings) {
            auto& t = ch.islands[ch.faces[f].island].touches;
            if (std::find(t.begin(), t.end(), owner) == t.end()) t.push_back(owner);
        }
    }

    void registerChunk(SurfaceChunk& ch) {
        for (const auto& [ek, f] : ch.openEdges) {
            auto& list = registry[ek];
            for (const FineNodeRef& other : list) {
                SurfaceChunk* oc = chunk(other.tile);
                if (!oc || oc == &ch) continue;
                const SFace& A = ch.faces[f];
                const SFace& B = oc->faces[other.node];
                if (!dihedralOk(A.n, B.n)) continue;
                DVec3 ea{}, eb{};
                for (int k = 0; k < 3; ++k) {
                    if (A.k[k] == ek.a) ea = A.v[k];
                    if (A.k[k] == ek.b) eb = A.v[k];
                }
                const DVec3 mid = (ea + eb) * 0.5;
                const float cost = static_cast<float>(distance(A.c, mid) + distance(mid, B.c));
                ch.ext.emplace_back(f, SLink{other, ea, eb, cost});
                oc->ext.emplace_back(other.node, SLink{FineNodeRef{ch.key, f}, ea, eb, cost});
                std::stable_sort(oc->ext.begin(), oc->ext.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
            }
            list.push_back(FineNodeRef{ch.key, f});
        }
        std::stable_sort(ch.ext.begin(), ch.ext.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    }

    void unregisterChunk(SurfaceChunk& ch) {
        for (const auto& [ek, f] : ch.openEdges) {
            auto it = registry.find(ek);
            if (it == registry.end()) continue;
            auto& list = it->second;
            list.erase(std::remove_if(list.begin(), list.end(), [&](const FineNodeRef& r) { return r.tile == ch.key; }),
                       list.end());
            if (list.empty()) registry.erase(it);
        }
        std::vector<TileKey> targets;
        for (const auto& e : ch.ext) {
            if (std::find(targets.begin(), targets.end(), e.second.to.tile) == targets.end()) targets.push_back(e.second.to.tile);
        }
        for (const auto& k : targets) {
            if (SurfaceChunk* oc = chunk(k)) {
                oc->ext.erase(std::remove_if(oc->ext.begin(), oc->ext.end(),
                                             [&](const auto& e) { return e.second.to.tile == ch.key; }),
                              oc->ext.end());
            }
        }
        ch.ext.clear();
    }

    template <typename Fn>
    void forLinks(const SurfaceChunk& ch, u32 f, Fn&& fn) const {
        for (u32 l = ch.adjStart[f]; l < ch.adjStart[f + 1]; ++l) fn(ch.adj[l]);
        auto range = std::equal_range(ch.ext.begin(), ch.ext.end(), std::pair<u32, SLink>{f, SLink{}},
                                      [](const auto& a, const auto& b) { return a.first < b.first; });
        for (auto it = range.first; it != range.second; ++it) fn(it->second);
    }

    bool nearestFace(const DVec3& p, double maxDist, FineNodeRef& out, DVec3& proj) const {
        double best = maxDist * maxDist;
        bool found = false;
        const auto visit = [&](const TileKey& ck, const SurfaceChunk& ch) {
            if (distanceSquared(ch.bounds, p) > best) return;
            for (u32 f = 0; f < ch.faces.size(); ++f) {
                const SFace& face = ch.faces[f];
                const DVec3 q = cyskalyr::closestPoint(cyskalyr::DTriangle{face.v[0], face.v[1], face.v[2]}, p);
                const double d2 = lengthSquared(q - p);
                if (d2 < best || (d2 == best && found && FineNodeRef{ck, f} < out)) {
                    best = d2;
                    out = FineNodeRef{ck, f};
                    proj = q;
                    found = true;
                }
            }
        };
        // Every chunk that may own a face within maxDist: a centre is within two thirds of an edge of its face.
        const double r = maxDist + faceLimit() * (2.0 / 3.0) + 1.0;
        const TileKey lo = grid3d::tileAt(cfg.origin, cfg.chunkSize, p - DVec3{r, r, r}, 0);
        const TileKey hi = grid3d::tileAt(cfg.origin, cfg.chunkSize, p + DVec3{r, r, r}, 0);
        const double keys = (hi.x - lo.x + 1.0) * (hi.y - lo.y + 1.0) * (hi.z - lo.z + 1.0);
        if (keys > static_cast<double>(chunks.size())) {
            for (const auto& [ck, ch] : chunks) visit(ck, *ch);
            return found;
        }
        TileKey k = lo;
        for (k.z = lo.z; k.z <= hi.z; ++k.z) {
            for (k.y = lo.y; k.y <= hi.y; ++k.y) {
                for (k.x = lo.x; k.x <= hi.x; ++k.x) {
                    if (const SurfaceChunk* ch = chunk(k)) visit(k, *ch);
                }
            }
        }
        return found;
    }
    [[nodiscard]] static double distanceSquared(const DAabb& b, const DVec3& p) {
        const DVec3 d{std::max({b.lower.x - p.x, 0.0, p.x - b.upper.x}), std::max({b.lower.y - p.y, 0.0, p.y - b.upper.y}),
                      std::max({b.lower.z - p.z, 0.0, p.z - b.upper.z})};
        return lengthSquared(d);
    }
};

// =============================================================================================
SurfaceNavGraph::SurfaceNavGraph(const INavGeometryProvider& provider, const SurfaceNavConfig& config,
                                 const DynamicObstacleSet* obstacles)
    : impl_(std::make_unique<Impl>(provider, config, obstacles)) {}
SurfaceNavGraph::~SurfaceNavGraph() = default;

const SurfaceNavConfig& SurfaceNavGraph::config() const noexcept { return impl_->cfg; }
u32 SurfaceNavGraph::faceCount(const TileKey& key) const {
    const SurfaceChunk* c = impl_->chunk(key.withLevel(0));
    return c ? static_cast<u32>(c->faces.size()) : 0u;
}
const DynamicObstacleSet* SurfaceNavGraph::obstacles() const { return impl_->obstacles; }

TileKey SurfaceNavGraph::tileAt(const DVec3& p, u8) const { return grid3d::tileAt(impl_->cfg.origin, impl_->cfg.chunkSize, p, 0); }
DAabb SurfaceNavGraph::tileBounds(const TileKey& key) const { return impl_->chunkBox(key); }
bool SurfaceNavGraph::tileInWorld(const TileKey& key) const {
    return key.level == 0 && key.face == 0 && cyskalyr::overlaps(impl_->chunkBox(key), impl_->world);
}
void SurfaceNavGraph::neighborTiles(const TileKey& key, std::vector<TileKey>& out) const { grid3d::neighbors(key, true, out); }
double SurfaceNavGraph::tileSize(u8) const { return impl_->cfg.chunkSize; }
bool SurfaceNavGraph::isTileBuilt(const TileKey& key) const { return impl_->chunks.count(key) != 0; }
u8 SurfaceNavGraph::bestBuiltLevel(const TileKey& key) const { return impl_->chunks.count(key.withLevel(0)) ? 0 : 0xFF; }
std::size_t SurfaceNavGraph::builtTileCount() const { return impl_->chunks.size(); }
void SurfaceNavGraph::builtTiles(std::vector<TileKey>& out) const {
    for (const auto& [k, c] : impl_->chunks) out.push_back(k);
    std::sort(out.begin(), out.end());
}
u64 SurfaceNavGraph::revision() const { return impl_->revision; }
u64 SurfaceNavGraph::tileRevision(const TileKey& key) const { return impl_->tileRevisions.last(key); }
bool SurfaceNavGraph::changedPlacesSince(u64 sinceRevision, std::vector<TileKey>& out) const {
    std::vector<TileKey> places;
    if (!impl_->tileRevisions.since(sinceRevision, places)) return false;
    sortUnique(places);
    for (std::size_t i = 0, n = places.size(); i < n; ++i) neighborTiles(TileKey(places[i]), places);
    sortUnique(places);
    out.insert(out.end(), places.begin(), places.end());
    return true;
}

std::unique_ptr<TileBuildData> SurfaceNavGraph::buildTile(const TileKey& key) const {
    CYI_SCOPE("CyVekyr.SurfaceNavGraph.buildTile");
    return impl_->buildStatic(key);
}

void SurfaceNavGraph::commitTile(std::unique_ptr<TileBuildData> data) {
    CYI_SCOPE("CyVekyr.SurfaceNavGraph.commitTile");

    if (!data) return;
    std::unique_ptr<SurfaceChunk> ch(static_cast<SurfaceChunk*>(data.release()));
    const TileKey key = ch->key;
    impl_->geometry.committed(*ch);
    if (SurfaceChunk* old = impl_->chunk(key)) impl_->unregisterChunk(*old);
    impl_->tagObstacles(*ch);
    impl_->buildIslands(*ch);
    SurfaceChunk* raw = ch.get();
    impl_->chunks[key] = std::move(ch);
    impl_->registerChunk(*raw);
    impl_->tileRevisions.changed(key, ++impl_->revision);
}

void SurfaceNavGraph::evictTile(const TileKey& key) {
    SurfaceChunk* c = impl_->chunk(key);
    if (!c) return;
    impl_->unregisterChunk(*c);
    impl_->chunks.erase(key);
    impl_->geometry.evicted(key);
    impl_->tileRevisions.evicted(key, ++impl_->revision);
}

u32 SurfaceNavGraph::syncGeometry() {
    CYI_SCOPE("CyVekyr.SurfaceNavGraph.syncGeometry");

    if (!impl_->geometry.pending()) return 0;
    std::vector<DAabb> regions;
    u32 marked = 0;
    const bool known = impl_->geometry.sync(impl_->chunks, regions, marked);
    for (auto it = impl_->presence.begin(); it != impl_->presence.end();) {
        const DAabb box = impl_->chunkBox(it->first);
        const bool changed = !known || std::any_of(regions.begin(), regions.end(), [&](const DAabb& r) { return cyskalyr::overlaps(r, box); });
        if (changed) impl_->tileRevisions.touched(it->first, impl_->revision + 1); // an unbuilt chunk may gain or lose its faces
        it = changed ? impl_->presence.erase(it) : std::next(it);
    }
    ++impl_->revision;
    const DAabb world = impl_->provider.worldBounds();
    if (!(world == impl_->world)) {
        impl_->world = world;
        std::vector<TileKey> built;
        builtTiles(built);
        for (const TileKey& k : built) {
            if (!tileInWorld(k)) evictTile(k);
        }
        impl_->geometry.worldChanged();
        impl_->tileRevisions.everything(++impl_->revision); // unbuilt places appear or disappear
    }
    return marked;
}
u64 SurfaceNavGraph::staticRevision() const { return impl_->geometry.replaced(); }
void SurfaceNavGraph::outdatedTiles(std::vector<TileKey>& out) const {
    out.insert(out.end(), impl_->geometry.outdated().begin(), impl_->geometry.outdated().end());
}

u64 SurfaceNavGraph::obstacleRevisionSynced() const { return impl_->obstacleRevisionSeen; }

u32 SurfaceNavGraph::syncObstacles() {
    CYI_SCOPE("CyVekyr.SurfaceNavGraph.syncObstacles");

    if (!impl_->obstacles || impl_->obstacles->revision() == impl_->obstacleRevisionSeen) return 0;
    std::vector<DAabb> regions;
    impl_->obstacles->dirtyRegionsSince(impl_->obstacleRevisionSeen, regions);
    impl_->obstacleRevisionSeen = impl_->obstacles->revision();
    u32 n = 0;
    for (auto& [k, c] : impl_->chunks) {
        bool hit = false;
        for (const auto& r : regions) hit = hit || cyskalyr::overlaps(c->bounds, cyskalyr::inflated(r, impl_->cfg.agentHeight));
        if (!hit) continue;
        impl_->tagObstacles(*c);
        impl_->buildIslands(*c);
        impl_->tileRevisions.changed(k, impl_->revision + 1);
        ++n;
    }
    if (n) ++impl_->revision;
    return n;
}

bool SurfaceNavGraph::locate(const DVec3& p, double maxDistance, NavLocation& out, u8) const { // a single level
    FineNodeRef r;
    DVec3 q;
    if (!impl_->nearestFace(p, maxDistance, r, q)) return false;
    out.node = r;
    out.position = q;
    out.normal = fineNodeNormal(r);
    return true;
}

void SurfaceNavGraph::fineNeighbors(const FineNodeRef& node, std::vector<FineEdge>& out) const {
    const SurfaceChunk* ch = impl_->chunk(node.tile);
    if (!ch || node.node >= ch->faces.size()) return;
    impl_->forLinks(*ch, node.node, [&](const SLink& l) {
        const SurfaceChunk* oc = impl_->chunk(l.to.tile);
        if (!oc) return;
        out.push_back({l.to, l.cost, oc->faceObstacle[l.to.node], l.to.tile == node.tile ? FineEdge_None : FineEdge_CrossTile});
    });
}

DVec3 SurfaceNavGraph::fineNodePosition(const FineNodeRef& node) const {
    const SurfaceChunk* ch = impl_->chunk(node.tile);
    return ch && node.node < ch->faces.size() ? ch->faces[node.node].c : DVec3{};
}
DVec3 SurfaceNavGraph::fineNodeNormal(const FineNodeRef& node) const {
    const SurfaceChunk* ch = impl_->chunk(node.tile);
    return ch && node.node < ch->faces.size() ? ch->faces[node.node].n : DVec3{0, 0, 1};
}
DVec3 SurfaceNavGraph::closestPointOnNode(const FineNodeRef& node, const DVec3& p) const {
    const SurfaceChunk* ch = impl_->chunk(node.tile);
    if (!ch || node.node >= ch->faces.size()) return DVec3{};
    const SFace& f = ch->faces[node.node];
    return cyskalyr::closestPoint(cyskalyr::DTriangle{f.v[0], f.v[1], f.v[2]}, p);
}
ObstacleId SurfaceNavGraph::fineNodeObstacle(const FineNodeRef& node) const {
    const SurfaceChunk* ch = impl_->chunk(node.tile);
    return ch && node.node < ch->faces.size() ? ch->faceObstacle[node.node] : kNoObstacle;
}

void SurfaceNavGraph::fineNodesInBox(const DAabb& box, u8, std::vector<FineNodeRef>& out) const {
    for (const auto& [k, ch] : impl_->chunks) {
        if (!cyskalyr::overlaps(ch->bounds, box)) continue;
        for (u32 f = 0; f < ch->faces.size(); ++f) {
            if (cyskalyr::contains(box, ch->faces[f].c)) out.push_back({k, f});
        }
    }
    std::sort(out.begin(), out.end());
}

bool SurfaceNavGraph::smoothPath(const std::vector<FineNodeRef>& corridor, const DVec3& start, const DVec3& goal,
                                 std::vector<NavWaypoint>& out, const INavQueryFilter*) const {
    // No shortcut here: every crossing stays on the edges of the corridor, which the search already filtered.
    struct Cross {
        DVec3 e0, e1, p;
        DVec3 n;
    };
    std::vector<Cross> cr;
    for (std::size_t i = 0; i + 1 < corridor.size(); ++i) {
        const SurfaceChunk* ch = impl_->chunk(corridor[i].tile);
        if (!ch || corridor[i].node >= ch->faces.size()) return false;
        bool found = false;
        impl_->forLinks(*ch, corridor[i].node, [&](const SLink& l) {
            if (found || l.to != corridor[i + 1]) return;
            found = true;
            const DVec3 n = normalizeOr(fineNodeNormal(corridor[i]) + fineNodeNormal(corridor[i + 1]), fineNodeNormal(corridor[i]), 1e-300);
            cr.push_back({l.a, l.b, (l.a + l.b) * 0.5, n});
        });
        if (!found) return false;
    }
    // Geodesic relaxation: each crossing point minimises |prev - p| + |p - next| on its edge
    // (closed form by unfolding both neighbours around the edge line).
    for (int sweep = 0; sweep < 24; ++sweep) {
        for (std::size_t i = 0; i < cr.size(); ++i) {
            const DVec3 A = i == 0 ? start : cr[i - 1].p;
            const DVec3 B = i + 1 == cr.size() ? goal : cr[i + 1].p;
            const DVec3 d = cr[i].e1 - cr[i].e0;
            const double len2 = lengthSquared(d);
            if (len2 < 1e-14) continue;
            const double tA = dot(A - cr[i].e0, d) / len2, tB = dot(B - cr[i].e0, d) / len2;
            const double hA = length(A - (cr[i].e0 + d * tA)), hB = length(B - (cr[i].e0 + d * tB));
            double t = (hA + hB) > 1e-10 ? tA + (tB - tA) * (hA / (hA + hB)) : 0.5;
            const double margin = std::min(0.45, impl_->cfg.agentRadius / cyskalyr::sqrt(len2));
            t = std::clamp(t, margin, 1.0 - margin);
            cr[i].p = cr[i].e0 + d * t;
        }
    }
    auto emit = [&](const DVec3& p, const DVec3& n, const FineNodeRef& node, u32 flags) {
        NavWaypoint w;
        w.position = p;
        w.normal = n;
        w.node = node;
        w.flags = flags;
        w.obstacle = node.valid() ? fineNodeObstacle(node) : kNoObstacle;
        out.push_back(w);
    };
    const FineNodeRef first = corridor.empty() ? FineNodeRef{} : corridor.front();
    emit(start, corridor.empty() ? DVec3{0, 0, 1} : fineNodeNormal(first), first, Waypoint_None);
    for (std::size_t i = 0; i < cr.size(); ++i) {
        // Drop crossings on flat, collinear stretches.
        const DVec3 prev = out.back().position;
        const DVec3 next = i + 1 < cr.size() ? cr[i + 1].p : goal;
        const DVec3 n0 = fineNodeNormal(corridor[i]), n1 = fineNodeNormal(corridor[i + 1]);
        const DVec3 d0 = normalizeOr(cr[i].p - prev, DVec3{}, 1e-300), d1 = normalizeOr(next - cr[i].p, DVec3{}, 1e-300);
        if (dot(n0, n1) > 0.9999 && dot(d0, d1) > 0.9999) continue;
        emit(cr[i].p, cr[i].n, corridor[i + 1], Waypoint_None);
    }
    emit(goal, corridor.empty() ? DVec3{0, 0, 1} : fineNodeNormal(corridor.back()),
         corridor.empty() ? FineNodeRef{} : corridor.back(), Waypoint_Goal);
    for (std::size_t i = 0; i < out.size(); ++i) {
        const DVec3 dir = i + 1 < out.size() ? out[i + 1].position - out[i].position
                                               : (i > 0 ? out[i].position - out[i - 1].position : DVec3{1, 0, 0});
        out[i].tangentForward = normalizeOr(projectOnPlane(dir, out[i].normal), out[i].tangentForward, 1e-300);
    }
    return true;
}

NavRaycastHit SurfaceNavGraph::raycast(const DVec3& a, const DVec3& b, const INavQueryFilter* filter,
                                       u32 maxSteps) const {
    NavRaycastHit hit;
    hit.fraction = 0.0;
    const double len = distance(a, b);
    const double stepLen = std::max(10.0, std::min(50.0, impl_->cfg.chunkSize / 64.0));
    const u32 n = std::max<u32>(1u, static_cast<u32>(cyskalyr::ceilToI64(len / stepLen)));
    const double tol = impl_->cfg.agentRadius + 30.0;
    for (u32 k = 0; k <= n; ++k) {
        if (hit.steps >= maxSteps) {
            hit.unknown = true;
            return hit;
        }
        ++hit.steps;
        const DVec3 p = lerp(a, b, static_cast<double>(k) / n);
        if (!impl_->chunk(tileAt(p, 0))) {
            hit.unknown = true;
            return hit;
        }
        FineNodeRef r;
        DVec3 q;
        if (!impl_->nearestFace(p, tol, r, q)) {
            hit.blocked = true;
            return hit;
        }
        const ObstacleId id = fineNodeObstacle(r);
        if (obstacleBlocks(id, filter)) {
            hit.blocked = true;
            hit.obstacle = id;
            return hit;
        }
        hit.fraction = static_cast<double>(k) / n;
    }
    hit.fraction = 1.0;
    return hit;
}

bool SurfaceNavGraph::locateMacro(const DVec3& p, MacroNodeId& out) const {
    const TileKey k = tileAt(p, 0);
    const SurfaceChunk* ch = impl_->chunk(k);
    if (!ch) {
        if (!tileInWorld(k) || !impl_->hasGeometry(k)) return false;
        out = MacroNodeId{k, kUnknownIsland};
        return true;
    }
    NavLocation loc;
    if (locate(p, impl_->cfg.chunkSize * 0.5, loc)) {
        out = macroNodeOf(loc.node); // of a neighbour when the centre of the face is there
        return true;
    }
    if (ch->faces.empty()) return false;
    out = MacroNodeId{k, ch->faces[0].island};
    return true;
}

MacroNodeId SurfaceNavGraph::macroNodeOf(const FineNodeRef& node) const {
    const SurfaceChunk* ch = impl_->chunk(node.tile);
    if (!ch || node.node >= ch->faces.size()) return MacroNodeId{node.tile, kUnknownIsland};
    return MacroNodeId{node.tile, ch->faces[node.node].island};
}

u32 SurfaceNavGraph::macroIslandCount(const TileKey& key) const {
    const SurfaceChunk* ch = impl_->chunk(key.withLevel(0));
    return ch ? static_cast<u32>(ch->islands.size()) : 0u;
}

bool SurfaceNavGraph::islandTouches(const TileKey& key, u32 island, const TileKey& neighbor) const {
    const SurfaceChunk* ch = impl_->chunk(key.withLevel(0));
    if (!ch || island >= ch->islands.size()) return false;
    for (const auto& k : ch->islands[island].touches) {
        if (k.samePlace(neighbor)) return true;
    }
    return false;
}

MacroNodeInfo SurfaceNavGraph::macroNodeInfo(const MacroNodeId& node) const {
    MacroNodeInfo info;
    if (node.isUnknown()) {
        info.exists = tileInWorld(node.tile) && impl_->hasGeometry(node.tile);
        info.position = impl_->chunkBox(node.tile).center();
        return info;
    }
    const SurfaceChunk* ch = impl_->chunk(node.tile);
    if (!ch || node.island >= ch->islands.size()) return info;
    info.exists = true;
    info.built = true;
    info.position = ch->islands[node.island].pos;
    info.obstacle = ch->islands[node.island].obstacle;
    return info;
}

void SurfaceNavGraph::macroNeighbors(const MacroNodeId& node, std::vector<MacroEdge>& out) const {
    const MacroNodeInfo self = macroNodeInfo(node);
    auto push = [&](const MacroNodeId& to, u8 flags, ObstacleId obstacle) {
        for (const auto& e : out) {
            if (e.to == to) return;
        }
        const MacroNodeInfo ti = macroNodeInfo(to);
        if (!ti.exists) return;
        out.push_back({to, static_cast<float>(distance(self.position, ti.position)), flags, obstacle});
    };
    std::vector<TileKey> nks;
    grid3d::neighbors(node.tile, true, nks);
    if (node.isUnknown()) {
        for (const TileKey& nk : nks) {
            const SurfaceChunk* nc = impl_->chunk(nk);
            if (!nc) {
                push(MacroNodeId{nk, kUnknownIsland}, MacroEdge_Estimated, kNoObstacle);
                continue;
            }
            for (u32 i = 0; i < nc->islands.size(); ++i) {
                if (islandTouches(nk, i, node.tile)) push(MacroNodeId{nk, i}, MacroEdge_Estimated, nc->islands[i].obstacle);
            }
        }
        return;
    }
    const SurfaceChunk* ch = impl_->chunk(node.tile);
    if (!ch) return;
    for (u32 f = 0; f < ch->faces.size(); ++f) {
        if (ch->faces[f].island != node.island) continue;
        impl_->forLinks(*ch, f, [&](const SLink& l) {
            const SurfaceChunk* oc = impl_->chunk(l.to.tile);
            if (!oc) return;
            const SFace& g = oc->faces[l.to.node];
            if (l.to.tile == node.tile && g.island == node.island) return;
            push(MacroNodeId{l.to.tile, g.island}, MacroEdge_None, oc->islands[g.island].obstacle);
        });
    }
    for (const TileKey& nk : nks) {
        if (impl_->chunk(nk) || !islandTouches(node.tile, node.island, nk)) continue;
        push(MacroNodeId{nk, kUnknownIsland}, MacroEdge_Estimated, kNoObstacle);
    }
}

MemoryCellKey SurfaceNavGraph::memoryCellAt(const DVec3& p) const {
    return grid3d::memoryCellAt(impl_->cfg.origin, impl_->cfg.chunkSize, p);
}
DAabb SurfaceNavGraph::memoryCellBounds(const MemoryCellKey& c) const {
    return grid3d::memoryCellBounds(impl_->cfg.origin, impl_->cfg.chunkSize, c);
}
DVec3 SurfaceNavGraph::memoryCellCenter(const MemoryCellKey& c, const DVec3&) const { return memoryCellBounds(c).center(); }
void SurfaceNavGraph::memoryCellNeighbors(const MemoryCellKey& c, std::vector<MemoryCellKey>& out) const {
    grid3d::memoryNeighbors(impl_->cfg.origin, impl_->cfg.chunkSize, c, out);
}

void SurfaceNavGraph::debugDraw(IDebugDraw& draw, u32 flags) const {
    if (!(flags & DebugDraw_SurfaceFaces)) return;
    std::vector<TileKey> keys;
    builtTiles(keys);
    for (const auto& k : keys) {
        const SurfaceChunk& ch = *impl_->chunk(k);
        for (u32 f = 0; f < ch.faces.size(); ++f) {
            const SFace& face = ch.faces[f];
            const DVec3 o = face.n * 2.0;
            draw.triangle(face.v[0] + o, face.v[1] + o, face.v[2] + o,
                          ch.faceObstacle[f] ? debugColor(220, 60, 60) : debugColor(80, 160, 230));
        }
    }
}

} // namespace cyvekyr
