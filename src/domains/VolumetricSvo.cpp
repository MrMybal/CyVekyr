// Volumetric3D (SVO) implementation.
#include <CyInsightLib/Macros.hpp>

#include "cyvekyr/domains/VolumetricSvo.h"

#include "cyvekyr/domains/DynamicObstacle.h"
#include <cyskalyr/core/Math.h>
#include <cyskalyr/geom/Intersections.h>
#include <cyskalyr/geom/Triangle.h>
#include "domains/Grid3D.h"
#include "domains/GeometryChanges.h"
#include "domains/TileRevisions.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <unordered_map>

using cysokl::u8;
using cysokl::u16;
using cysokl::u32;
using cysokl::u64;
using cysokl::i32;
using cyskalyr::DVec3;
using cyskalyr::DAabb;

namespace cyvekyr {

namespace {

constexpr u32 kNone = 0xFFFFFFFFu;

struct SvoNode {
    u32 firstChild = 0; ///< 0 => leaf
    u16 x = 0, y = 0, z = 0;
    u8 depth = 0;
    u8 blocked = 0;
    [[nodiscard]] bool operator==(const SvoNode&) const = default;
};

struct Bnd {
    u32 leaf;
    u16 a0, b0, a1, b1; ///< rect on the face, finest units [a0,a1) x [b0,b1)
};

struct SIsland {
    DVec3 pos{};
    std::vector<TileKey> touches;
};

struct SvoTile final : TileBuildData {
    u8 D = 6;
    double unit = 100.0;
    DVec3 minCorner{};
    std::vector<SvoNode> nodes; ///< static octree, then the nodes that split the leaves touched by obstacles
    u32 staticNodes = 0;
    std::vector<u32> leaves;   ///< free leaf -> node: the static leaves, then the parts of the split ones
    u32 staticLeaves = 0;
    std::vector<u32> split;    ///< static nodes split for the obstacles (their leaf ids are out of use)
    std::vector<ObstacleId> leafObstacle; ///< lowest obstacle touching the leaf
    std::vector<u32> tagged;   ///< leaves with an obstacle
    std::vector<u32> nodeLeaf; ///< node -> free leaf index or kNone
    std::vector<u32> adjStart, adj;                 ///< links between static leaves
    std::vector<std::pair<u32, FineNodeRef>> ext;   ///< links to the static leaves of the neighbours
    std::array<std::vector<Bnd>, 6> boundary;
    std::vector<u32> leafIsland;
    std::vector<SIsland> islands;

    [[nodiscard]] u32 sizeUnits(const SvoNode& n) const { return 1u << (D - n.depth); }
    [[nodiscard]] DAabb nodeBox(const SvoNode& n) const {
        const double s = sizeUnits(n) * unit;
        const DVec3 mn = minCorner + DVec3{n.x * unit, n.y * unit, n.z * unit};
        return DAabb(mn, mn + DVec3{s, s, s});
    }
    /// The id names a leaf that is in use (not one that obstacles have split).
    [[nodiscard]] bool live(u32 leaf) const { return leaf < leaves.size() && nodes[leaves[leaf]].firstChild == 0; }
    [[nodiscard]] DVec3 leafCenter(u32 leaf) const { return nodeBox(nodes[leaves[leaf]]).center(); }
};

// Face directions: 0 +X, 1 -X, 2 +Y, 3 -Y, 4 +Z, 5 -Z
constexpr int kAxis[6] = {0, 0, 1, 1, 2, 2};
constexpr int kSign[6] = {1, -1, 1, -1, 1, -1};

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

struct VolumetricSvo::Impl {
    const INavGeometryProvider& provider;
    SvoConfig cfg;
    const DynamicObstacleSet* obstacles;
    std::unordered_map<TileKey, std::unique_ptr<SvoTile>, TileKeyHash> tiles;
    u64 revision = 1;
    TileRevisions tileRevisions;
    GeometryChanges geometry;
    u64 obstacleRevisionSeen = 0;
    DAabb world;

    Impl(const INavGeometryProvider& p, const SvoConfig& c, const DynamicObstacleSet* o)
        : provider(p), cfg(c), obstacles(o), geometry(p) {
        world = provider.worldBounds();
        cfg.maxLevel = std::min<u8>(cfg.maxLevel, cfg.maxDepth);
        if (obstacles) obstacleRevisionSeen = obstacles->revision();
    }

    SvoTile* tile(const TileKey& k) {
        auto it = tiles.find(k);
        return it == tiles.end() ? nullptr : it->second.get();
    }
    const SvoTile* tile(const TileKey& k) const {
        auto it = tiles.find(k);
        return it == tiles.end() ? nullptr : it->second.get();
    }
    [[nodiscard]] u8 bestLevel(const TileKey& k) const {
        for (u8 l = 0; l <= cfg.maxLevel; ++l) {
            if (tiles.count(k.withLevel(l))) return l;
        }
        return 0xFF;
    }
    [[nodiscard]] const SvoTile* bestTile(const DVec3& p) const {
        const TileKey k = grid3d::tileAt(cfg.origin, cfg.tileSize, p, 0);
        const u8 l = bestLevel(k);
        return l == 0xFF ? nullptr : tile(k.withLevel(l));
    }

    std::unique_ptr<SvoTile> buildStatic(const TileKey& key) const {
        const auto t0 = std::chrono::steady_clock::now();
        auto t = std::make_unique<SvoTile>();
        t->key = key;
        t->D = static_cast<u8>(cfg.maxDepth - std::min(key.level, cfg.maxDepth));
        t->unit = cfg.tileSize / static_cast<double>(1u << t->D);
        const DAabb box = grid3d::tileBounds(cfg.origin, cfg.tileSize, key);
        t->minCorner = box.lower;
        std::vector<NavTriangle> tris;
        t->geometryRevision = provider.revision();
        t->geometryRead = cyskalyr::inflated(box, cfg.agentRadius);
        provider.collectTriangles(t->geometryRead, tris);
        tris.erase(std::remove_if(tris.begin(), tris.end(), [](const NavTriangle& tr) { return (tr.flags & NavTri_NoBlockVolume) != 0; }),
                   tris.end());
        struct Item {
            u32 node;
            std::vector<u32> tris;
        };
        std::vector<Item> stack;
        t->nodes.push_back(SvoNode{});
        {
            Item root{0, {}};
            root.tris.resize(tris.size());
            for (u32 i = 0; i < tris.size(); ++i) root.tris[i] = i;
            stack.push_back(std::move(root));
        }
        while (!stack.empty()) {
            Item it = std::move(stack.back());
            stack.pop_back();
            const SvoNode n = t->nodes[it.node];
            const DAabb nb = t->nodeBox(n);
            const DVec3 c = nb.center(), h = nb.extents() + DVec3{cfg.agentRadius, cfg.agentRadius, cfg.agentRadius};
            std::vector<u32> inside;
            for (u32 ti : it.tris) {
                const NavTriangle& tr = tris[ti];
                if (cyskalyr::overlaps(cyskalyr::DTriangle{tr.v[0], tr.v[1], tr.v[2]}, DAabb::fromCenterExtents(c, h))) inside.push_back(ti);
            }
            if (inside.empty()) continue; // free leaf
            if (n.depth == t->D) {
                t->nodes[it.node].blocked = 1;
                continue;
            }
            const u32 first = splitNode(*t, it.node);
            for (u32 ci = 0; ci < 8; ++ci) stack.push_back(Item{first + ci, inside});
        }
        t->staticNodes = static_cast<u32>(t->nodes.size());
        deriveLeaves(*t);
        t->buildMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        return t;
    }

    /// Eight children for a leaf; returns the first one.
    static u32 splitNode(SvoTile& t, u32 node) {
        const SvoNode n = t.nodes[node];
        const u32 first = static_cast<u32>(t.nodes.size());
        t.nodes[node].firstChild = first;
        const u16 half = static_cast<u16>(t.sizeUnits(n) / 2);
        for (u32 ci = 0; ci < 8; ++ci) {
            SvoNode ch;
            ch.depth = static_cast<u8>(n.depth + 1);
            ch.x = static_cast<u16>(n.x + ((ci & 1) ? half : 0));
            ch.y = static_cast<u16>(n.y + ((ci & 2) ? half : 0));
            ch.z = static_cast<u16>(n.z + ((ci & 4) ? half : 0));
            t.nodes.push_back(ch);
        }
        return first;
    }

    /// Splits the free leaves touched by obstacles down to the finest depth, so that a crate closes the air around
    /// it and not a whole empty tile, and tags those leaves. The static leaves and their links are left alone: the
    /// parts are numbered after them, and geometricNeighbors() finds their links in the octree. The cost depends on
    /// the obstacles, not on the size of the tile. Returns true when leaf ids changed.
    bool cutObstacles(SvoTile& t) const {
        for (u32 l : t.tagged) t.leafObstacle[l] = kNoObstacle;
        t.tagged.clear();
        std::vector<ObstacleId> ids;
        if (obstacles) obstacles->query(cyskalyr::inflated(grid3d::tileBounds(cfg.origin, cfg.tileSize, t.key), cfg.agentRadius), ids);
        if (ids.empty() && t.split.empty()) return false;

        const auto tail = t.nodes.begin() + static_cast<std::ptrdiff_t>(t.staticNodes);
        const std::vector<SvoNode> oldTail(tail, t.nodes.end());
        const std::vector<u32> oldSplit = std::move(t.split);
        t.split.clear();
        t.nodes.erase(tail, t.nodes.end());
        for (u32 n : oldSplit) t.nodes[n].firstChild = 0;

        struct Item {
            u32 node;
            std::vector<ObstacleId> ids; ///< ascending
        };
        std::vector<u32> island; // of the nodes added here
        std::vector<std::pair<u32, ObstacleId>> tags; // finest free node, lowest obstacle
        std::vector<Item> stack;
        stack.push_back({0, std::move(ids)});
        while (!stack.empty()) {
            Item it = std::move(stack.back());
            stack.pop_back();
            const SvoNode n = t.nodes[it.node];
            if (n.blocked) continue;
            const DAabb box = t.nodeBox(n);
            std::erase_if(it.ids, [&](ObstacleId id) { return !obstacles->touches(id, box, cfg.agentRadius); });
            if (it.ids.empty()) continue;
            u32 first = n.firstChild;
            if (first == 0) {
                if (n.depth == t.D) {
                    tags.emplace_back(it.node, it.ids.front());
                    continue;
                }
                const bool fixed = it.node < t.staticNodes;
                if (fixed) t.split.push_back(it.node);
                island.insert(island.end(), 8, fixed ? t.leafIsland[t.nodeLeaf[it.node]] : u32{island[it.node - t.staticNodes]});
                first = splitNode(t, it.node);
            }
            for (u32 ci = 0; ci < 8; ++ci) stack.push_back({first + ci, it.ids});
        }
        const bool changed = t.split != oldSplit || !std::equal(t.nodes.begin() + static_cast<std::ptrdiff_t>(t.staticNodes), t.nodes.end(),
                                                                oldTail.begin(), oldTail.end());
        if (changed) {
            t.leaves.resize(t.staticLeaves);
            t.leafIsland.resize(t.staticLeaves);
            t.nodeLeaf.resize(t.staticNodes);
            for (u32 n = t.staticNodes; n < t.nodes.size(); ++n) {
                const bool leaf = t.nodes[n].firstChild == 0;
                t.nodeLeaf.push_back(leaf ? static_cast<u32>(t.leaves.size()) : kNone);
                if (!leaf) continue;
                t.leaves.push_back(n);
                t.leafIsland.push_back(island[n - t.staticNodes]);
            }
            t.leafObstacle.resize(t.leaves.size(), kNoObstacle);
        }
        for (const auto& [node, id] : tags) {
            t.leafObstacle[t.nodeLeaf[node]] = id;
            t.tagged.push_back(t.nodeLeaf[node]);
        }
        return changed;
    }

    /// Unit box of the layer against face `f` of a node, on its outer side. False when it lies in the next tile
    /// (the box is then in that tile's units).
    static bool faceLayer(const SvoTile& t, const SvoNode& n, int f, u32 lo[3], u32 hi[3]) {
        const u32 N = 1u << t.D, s = t.sizeUnits(n);
        const u32 at[3] = {n.x, n.y, n.z};
        for (int a = 0; a < 3; ++a) {
            lo[a] = at[a];
            hi[a] = at[a] + s;
        }
        const int ax = kAxis[f];
        const bool outside = kSign[f] > 0 ? at[ax] + s >= N : at[ax] == 0;
        if (kSign[f] > 0) lo[ax] = outside ? 0 : at[ax] + s;
        else lo[ax] = (outside ? N : at[ax]) - 1;
        hi[ax] = lo[ax] + 1;
        return !outside;
    }

    static TileKey acrossFace(TileKey k, int f) {
        if (kAxis[f] == 0) k.x += kSign[f];
        if (kAxis[f] == 1) k.y += kSign[f];
        if (kAxis[f] == 2) k.z += kSign[f];
        return k;
    }

    /// Leaves sharing a face with `leaf`, read from the octrees: what adj and ext say while nothing is split.
    template <typename Fn>
    void geometricNeighbors(const SvoTile& t, u32 leaf, Fn&& fn) const {
        const SvoNode& n = t.nodes[t.leaves[leaf]];
        for (int f = 0; f < 6; ++f) {
            u32 lo[3], hi[3];
            const SvoTile* in = faceLayer(t, n, f, lo, hi) ? &t : tile(acrossFace(t.key, f));
            if (in) visitLeaves(*in, lo, hi, [&](u32 nl) { fn(*in, nl); });
        }
    }

    /// Leaves, their links, islands and borders, from the octree.
    static void deriveLeaves(SvoTile& t) {
        // Free leaves.
        t.nodeLeaf.assign(t.nodes.size(), kNone);
        for (u32 i = 0; i < t.nodes.size(); ++i) {
            if (t.nodes[i].firstChild == 0 && !t.nodes[i].blocked) {
                t.nodeLeaf[i] = static_cast<u32>(t.leaves.size());
                t.leaves.push_back(i);
            }
        }
        t.staticLeaves = static_cast<u32>(t.leaves.size());
        t.leafObstacle.assign(t.leaves.size(), kNoObstacle);
        // Internal adjacency + boundary faces.
        std::vector<std::pair<u32, u32>> pairs;
        for (u32 li = 0; li < t.leaves.size(); ++li) {
            const SvoNode& n = t.nodes[t.leaves[li]];
            for (int f = 0; f < 6; ++f) {
                u32 lo[3], hi[3];
                if (faceLayer(t, n, f, lo, hi)) {
                    visitLeaves(t, lo, hi, [&](u32 nl) { pairs.emplace_back(li, nl); });
                } else {
                    const int a1 = (kAxis[f] + 1) % 3, a2 = (kAxis[f] + 2) % 3;
                    t.boundary[static_cast<std::size_t>(f)].push_back(
                        {li, static_cast<u16>(lo[a1]), static_cast<u16>(lo[a2]), static_cast<u16>(hi[a1]), static_cast<u16>(hi[a2])});
                }
            }
        }
        std::sort(pairs.begin(), pairs.end());
        pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());
        t.adjStart.assign(t.leaves.size() + 1, 0);
        for (const auto& pr : pairs) ++t.adjStart[pr.first + 1];
        for (std::size_t i = 1; i < t.adjStart.size(); ++i) t.adjStart[i] += t.adjStart[i - 1];
        t.adj.reserve(pairs.size());
        for (const auto& pr : pairs) t.adj.push_back(pr.second);
        // Islands.
        UF uf(static_cast<u32>(t.leaves.size()));
        for (u32 li = 0; li < t.leaves.size(); ++li) {
            for (u32 k = t.adjStart[li]; k < t.adjStart[li + 1]; ++k) uf.unite(li, t.adj[k]);
        }
        t.leafIsland.assign(t.leaves.size(), 0);
        std::vector<u32> rootIsl(t.leaves.size(), kNone);
        std::vector<u32> bestSize;
        for (u32 li = 0; li < t.leaves.size(); ++li) {
            const u32 r = uf.find(li);
            if (rootIsl[r] == kNone) {
                rootIsl[r] = static_cast<u32>(t.islands.size());
                t.islands.push_back({t.leafCenter(li), {}});
                bestSize.push_back(0);
            }
            const u32 id = rootIsl[r];
            t.leafIsland[li] = id;
            const u32 sz = t.sizeUnits(t.nodes[t.leaves[li]]);
            if (sz > bestSize[id]) {
                bestSize[id] = sz;
                t.islands[id].pos = t.leafCenter(li);
            }
        }
        for (int f = 0; f < 6; ++f) {
            const TileKey nk = acrossFace(t.key.withLevel(0), f);
            for (const Bnd& b : t.boundary[static_cast<std::size_t>(f)]) {
                auto& touches = t.islands[t.leafIsland[b.leaf]].touches;
                if (std::find(touches.begin(), touches.end(), nk) == touches.end()) touches.push_back(nk);
            }
        }
    }

    /// Calls fn(leaf) for the free leaves overlapping the unit box [lo, hi).
    template <typename Fn>
    static void visitLeaves(const SvoTile& t, const u32 lo[3], const u32 hi[3], Fn&& fn) {
        u32 stack[64 * 8];
        u32 sp = 0;
        stack[sp++] = 0;
        while (sp > 0) {
            const u32 ni = stack[--sp];
            const SvoNode& n = t.nodes[ni];
            const u32 s = t.sizeUnits(n);
            const u32 nlo[3] = {n.x, n.y, n.z};
            bool ov = true;
            for (int a = 0; a < 3 && ov; ++a) ov = nlo[a] < hi[a] && nlo[a] + s > lo[a];
            if (!ov) continue;
            if (n.firstChild == 0) {
                if (!n.blocked) fn(t.nodeLeaf[ni]);
                continue;
            }
            for (u32 c = 0; c < 8 && sp < 64 * 8; ++c) stack[sp++] = n.firstChild + c;
        }
    }
    static void collect(const SvoTile& t, const u32 lo[3], const u32 hi[3], std::vector<u32>& out) {
        visitLeaves(t, lo, hi, [&](u32 leaf) { out.push_back(leaf); });
    }

    static u32 leafAt(const SvoTile& t, const DVec3& p, bool& blocked) {
        const DVec3 rel = (p - t.minCorner) / t.unit;
        const double N = static_cast<double>(1u << t.D);
        const u32 ux = static_cast<u32>(std::clamp(rel.x, 0.0, N - 1e-6));
        const u32 uy = static_cast<u32>(std::clamp(rel.y, 0.0, N - 1e-6));
        const u32 uz = static_cast<u32>(std::clamp(rel.z, 0.0, N - 1e-6));
        u32 ni = 0;
        for (;;) {
            const SvoNode& n = t.nodes[ni];
            if (n.firstChild == 0) {
                blocked = n.blocked != 0;
                return t.nodeLeaf[ni];
            }
            const u32 half = t.sizeUnits(n) / 2;
            const u32 c = ((ux >= n.x + half) ? 1u : 0u) | ((uy >= n.y + half) ? 2u : 0u) | ((uz >= n.z + half) ? 4u : 0u);
            ni = n.firstChild + c;
        }
    }

    /// First blocked-leaf entry parameter along the segment prepared in `slabs` (raySlabs of a->b)
    /// inside tile t (1e300 if none). The prepared ray gives the bits of intersect(segment, box)
    /// without a division per node.
    static double segmentHit(const SvoTile& t, const cyskalyr::DRaySlabs& slabs) {
        double best = 1e300;
        u32 stack[64 * 8];
        u32 sp = 0;
        stack[sp++] = 0;
        while (sp > 0) {
            const u32 ni = stack[--sp];
            const SvoNode& n = t.nodes[ni];
            const DAabb nb = t.nodeBox(n);
            const cyskalyr::DRayInterval span = cyskalyr::intersect(slabs, nb, 1.0);
            if (!span) continue;
            const double t0 = span.entry;
            if (t0 >= best) continue;
            if (n.firstChild == 0) {
                if (n.blocked) best = std::min(best, t0);
                continue;
            }
            for (u32 c = 0; c < 8 && sp < 64 * 8; ++c) stack[sp++] = n.firstChild + c;
        }
        return best;
    }

    void linkPair(SvoTile& A, SvoTile& B, int faceA) {
        const int faceB = faceA ^ 1;
        const u32 N = 1u << A.D;
        std::vector<u32> grid(static_cast<std::size_t>(N) * N, kNone);
        for (const Bnd& b : B.boundary[static_cast<std::size_t>(faceB)]) {
            for (u32 v = b.b0; v < b.b1; ++v) {
                for (u32 u = b.a0; u < b.a1; ++u) grid[v * N + u] = b.leaf;
            }
        }
        std::vector<u32> seen;
        for (const Bnd& a : A.boundary[static_cast<std::size_t>(faceA)]) {
            seen.clear();
            for (u32 v = a.b0; v < a.b1; ++v) {
                for (u32 u = a.a0; u < a.a1; ++u) {
                    const u32 bl = grid[v * N + u];
                    if (bl == kNone || std::find(seen.begin(), seen.end(), bl) != seen.end()) continue;
                    seen.push_back(bl);
                    A.ext.emplace_back(a.leaf, FineNodeRef{B.key, bl});
                    B.ext.emplace_back(bl, FineNodeRef{A.key, a.leaf});
                }
            }
        }
        std::sort(A.ext.begin(), A.ext.end());
        std::sort(B.ext.begin(), B.ext.end());
    }

    void unlinkAll(SvoTile& t) {
        std::vector<TileKey> targets;
        for (const auto& e : t.ext) {
            if (std::find(targets.begin(), targets.end(), e.second.tile) == targets.end()) targets.push_back(e.second.tile);
        }
        for (const auto& k : targets) {
            if (SvoTile* o = tile(k)) {
                o->ext.erase(std::remove_if(o->ext.begin(), o->ext.end(), [&](const auto& e) { return e.second.tile == t.key; }),
                             o->ext.end());
            }
        }
        t.ext.clear();
    }

    void relink(SvoTile& t) {
        unlinkAll(t);
        for (int f = 0; f < 6; ++f) {
            if (SvoTile* o = tile(acrossFace(t.key, f))) linkPair(t, *o, f);
        }
    }

    bool losTiles(const DVec3& a, const DVec3& b) const {
        DAabb seg;
        seg.expand(a);
        seg.expand(b);
        const TileKey k0 = grid3d::tileAt(cfg.origin, cfg.tileSize, seg.lower, 0);
        const TileKey k1 = grid3d::tileAt(cfg.origin, cfg.tileSize, seg.upper, 0);
        const cyskalyr::DRaySlabs slabs = cyskalyr::raySlabs(cyskalyr::DSegment{a, b});
        for (i32 z = k0.z; z <= k1.z; ++z) {
            for (i32 y = k0.y; y <= k1.y; ++y) {
                for (i32 x = k0.x; x <= k1.x; ++x) {
                    TileKey k;
                    k.x = x;
                    k.y = y;
                    k.z = z;
                    const DAabb tb = grid3d::tileBounds(cfg.origin, cfg.tileSize, k);
                    if (!cyskalyr::intersect(slabs, tb, 1.0)) continue;
                    const u8 l = bestLevel(k);
                    if (l == 0xFF) return false; // unknown space
                    if (segmentHit(*tile(k.withLevel(l)), slabs) < 1e299) return false;
                }
            }
        }
        return true;
    }
};

// =============================================================================================
VolumetricSvo::VolumetricSvo(const INavGeometryProvider& provider, const SvoConfig& config, const DynamicObstacleSet* obstacles)
    : impl_(std::make_unique<Impl>(provider, config, obstacles)) {}
VolumetricSvo::~VolumetricSvo() = default;

const SvoConfig& VolumetricSvo::config() const noexcept { return impl_->cfg; }
const DynamicObstacleSet* VolumetricSvo::obstacles() const { return impl_->obstacles; }
u32 VolumetricSvo::nodeCount(const TileKey& key) const {
    const SvoTile* t = impl_->tile(key);
    return t ? static_cast<u32>(t->nodes.size()) : 0u;
}
u32 VolumetricSvo::freeLeafCount(const TileKey& key) const {
    const SvoTile* t = impl_->tile(key);
    return t ? static_cast<u32>(t->leaves.size() - t->split.size()) : 0u;
}

bool VolumetricSvo::isBlocked(const DVec3& p, bool* unknown) const {
    const SvoTile* t = impl_->bestTile(p);
    if (unknown) *unknown = t == nullptr;
    if (!t) return false;
    bool blocked = false;
    (void)Impl::leafAt(*t, p, blocked);
    return blocked;
}

bool VolumetricSvo::leafAt(const DVec3& p, FineNodeRef& out) const {
    const SvoTile* t = impl_->bestTile(p);
    if (!t) return false;
    bool blocked = false;
    const u32 leaf = Impl::leafAt(*t, p, blocked);
    if (blocked || leaf == kNone) return false;
    out = FineNodeRef{t->key, leaf};
    return true;
}

TileKey VolumetricSvo::tileAt(const DVec3& p, u8 level) const { return grid3d::tileAt(impl_->cfg.origin, impl_->cfg.tileSize, p, level); }
DAabb VolumetricSvo::tileBounds(const TileKey& key) const { return grid3d::tileBounds(impl_->cfg.origin, impl_->cfg.tileSize, key); }
bool VolumetricSvo::tileInWorld(const TileKey& key) const {
    return key.level <= impl_->cfg.maxLevel && key.face == 0 && cyskalyr::overlaps(tileBounds(key), impl_->world);
}
void VolumetricSvo::neighborTiles(const TileKey& key, std::vector<TileKey>& out) const { grid3d::neighbors(key, false, out); }
double VolumetricSvo::tileSize(u8) const { return impl_->cfg.tileSize; }
u8 VolumetricSvo::maxLevel() const { return impl_->cfg.maxLevel; }
bool VolumetricSvo::isTileBuilt(const TileKey& key) const { return impl_->tiles.count(key) != 0; }
u8 VolumetricSvo::bestBuiltLevel(const TileKey& key) const { return impl_->bestLevel(key); }
std::size_t VolumetricSvo::builtTileCount() const { return impl_->tiles.size(); }
void VolumetricSvo::builtTiles(std::vector<TileKey>& out) const {
    for (const auto& [k, t] : impl_->tiles) out.push_back(k);
    std::sort(out.begin(), out.end());
}
u64 VolumetricSvo::revision() const { return impl_->revision; }
u64 VolumetricSvo::tileRevision(const TileKey& key) const { return impl_->tileRevisions.last(key); }
bool VolumetricSvo::changedPlacesSince(u64 sinceRevision, std::vector<TileKey>& out) const {
    std::vector<TileKey> places;
    if (!impl_->tileRevisions.since(sinceRevision, places)) return false;
    sortUnique(places);
    for (std::size_t i = 0, n = places.size(); i < n; ++i) neighborTiles(TileKey(places[i]), places);
    sortUnique(places);
    out.insert(out.end(), places.begin(), places.end());
    return true;
}

std::unique_ptr<TileBuildData> VolumetricSvo::buildTile(const TileKey& key) const {
    CYI_SCOPE("CyVekyr.VolumetricSvo.buildTile");
    return impl_->buildStatic(key);
}

void VolumetricSvo::commitTile(std::unique_ptr<TileBuildData> data) {
    CYI_SCOPE("CyVekyr.VolumetricSvo.commitTile");

    if (!data) return;
    std::unique_ptr<SvoTile> t(static_cast<SvoTile*>(data.release()));
    const TileKey key = t->key;
    impl_->geometry.committed(*t);
    if (SvoTile* old = impl_->tile(key)) impl_->unlinkAll(*old);
    (void)impl_->cutObstacles(*t);
    SvoTile* raw = t.get();
    impl_->tiles[key] = std::move(t);
    impl_->relink(*raw);
    impl_->tileRevisions.changed(key, ++impl_->revision);
}

void VolumetricSvo::evictTile(const TileKey& key) {
    SvoTile* t = impl_->tile(key);
    if (!t) return;
    impl_->unlinkAll(*t);
    impl_->tiles.erase(key);
    impl_->geometry.evicted(key);
    impl_->tileRevisions.evicted(key, ++impl_->revision);
}

u32 VolumetricSvo::syncGeometry() {
    CYI_SCOPE("CyVekyr.VolumetricSvo.syncGeometry");

    if (!impl_->geometry.pending()) return 0;
    std::vector<DAabb> regions;
    u32 marked = 0;
    (void)impl_->geometry.sync(impl_->tiles, regions, marked);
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
u64 VolumetricSvo::staticRevision() const { return impl_->geometry.replaced(); }
void VolumetricSvo::outdatedTiles(std::vector<TileKey>& out) const {
    out.insert(out.end(), impl_->geometry.outdated().begin(), impl_->geometry.outdated().end());
}

u64 VolumetricSvo::obstacleRevisionSynced() const { return impl_->obstacleRevisionSeen; }

u32 VolumetricSvo::syncObstacles() {
    CYI_SCOPE("CyVekyr.VolumetricSvo.syncObstacles");

    if (!impl_->obstacles || impl_->obstacles->revision() == impl_->obstacleRevisionSeen) return 0;
    std::vector<DAabb> regions;
    impl_->obstacles->dirtyRegionsSince(impl_->obstacleRevisionSeen, regions);
    impl_->obstacleRevisionSeen = impl_->obstacles->revision();
    ++impl_->revision;
    u32 touched = 0;
    for (auto& [k, t] : impl_->tiles) {
        const DAabb box = cyskalyr::inflated(tileBounds(k), impl_->cfg.agentRadius);
        if (std::none_of(regions.begin(), regions.end(), [&](const DAabb& r) { return cyskalyr::overlaps(r, box); })) continue;
        ++touched;
        if (impl_->cutObstacles(*t)) impl_->tileRevisions.changed(k, impl_->revision);
    }
    return touched;
}

bool VolumetricSvo::locate(const DVec3& p, double maxDistance, NavLocation& out, u8 level) const {
    const SvoTile* t = level == kFinestLevel ? impl_->bestTile(p) : impl_->tile(tileAt(p, level));
    if (!t) return false;
    bool blocked = false;
    const u32 leaf = Impl::leafAt(*t, p, blocked);
    if (!blocked && leaf != kNone) {
        out.node = FineNodeRef{t->key, leaf};
        out.position = p;
        out.normal = {0, 0, 1};
        return true;
    }
    std::vector<FineNodeRef> cands;
    fineNodesInBox(DAabb::fromCenterExtents(p, {maxDistance, maxDistance, maxDistance}), t->key.level, cands);
    double best = maxDistance * maxDistance;
    bool found = false;
    for (const auto& c : cands) {
        const SvoTile* ct = impl_->tile(c.tile);
        const DAabb b = ct->nodeBox(ct->nodes[ct->leaves[c.node]]);
        const DVec3 q = (cyskalyr::min)((cyskalyr::max)(p, b.lower), b.upper);
        const double d2 = lengthSquared(q - p);
        if (d2 <= best) {
            best = d2;
            out.node = c;
            out.position = lerp(q, b.center(), 0.25);
            found = true;
        }
    }
    out.normal = {0, 0, 1};
    return found;
}

void VolumetricSvo::fineNeighbors(const FineNodeRef& node, std::vector<FineEdge>& out) const {
    const SvoTile* t = impl_->tile(node.tile);
    if (!t || !t->live(node.node)) return;
    const DVec3 c = t->leafCenter(node.node);
    const std::size_t first = out.size();
    const auto push = [&](const SvoTile& in, u32 leaf) {
        out.push_back({FineNodeRef{in.key, leaf}, static_cast<float>(distance(c, in.leafCenter(leaf))), in.leafObstacle[leaf],
                       &in == t ? FineEdge_None : FineEdge_CrossTile});
    };
    bool stored = node.node < t->staticLeaves; // the stored links hold while no obstacle has split a leaf at either end
    for (u32 k = stored ? t->adjStart[node.node] : 0; stored && k < t->adjStart[node.node + 1]; ++k) {
        stored = t->live(t->adj[k]);
        if (stored) push(*t, t->adj[k]);
    }
    if (stored) {
        auto range = std::equal_range(t->ext.begin(), t->ext.end(), std::pair<u32, FineNodeRef>{node.node, FineNodeRef{}},
                                      [](const auto& a, const auto& b) { return a.first < b.first; });
        for (auto it = range.first; stored && it != range.second; ++it) {
            const SvoTile* o = impl_->tile(it->second.tile);
            if (!o) continue;
            stored = o->live(it->second.node);
            if (stored) push(*o, it->second.node);
        }
    }
    if (stored) return;
    out.resize(first);
    impl_->geometricNeighbors(*t, node.node, push);
}

DVec3 VolumetricSvo::fineNodePosition(const FineNodeRef& node) const {
    const SvoTile* t = impl_->tile(node.tile);
    return t && node.node < t->leaves.size() ? t->leafCenter(node.node) : DVec3{};
}
DVec3 VolumetricSvo::fineNodeNormal(const FineNodeRef&) const { return {0, 0, 1}; }
DVec3 VolumetricSvo::closestPointOnNode(const FineNodeRef& node, const DVec3& p) const {
    const SvoTile* t = impl_->tile(node.tile);
    if (!t || node.node >= t->leaves.size()) return DVec3{};
    // Slightly inside: the point belongs to this leaf, not to its neighbour.
    const DAabb b = cyskalyr::inflated(t->nodeBox(t->nodes[t->leaves[node.node]]), -0.05 * t->unit);
    return (cyskalyr::min)((cyskalyr::max)(p, b.lower), b.upper);
}
ObstacleId VolumetricSvo::fineNodeObstacle(const FineNodeRef& node) const {
    const SvoTile* t = impl_->tile(node.tile);
    return t && node.node < t->leaves.size() ? t->leafObstacle[node.node] : kNoObstacle;
}

void VolumetricSvo::fineNodesInBox(const DAabb& box, u8 level, std::vector<FineNodeRef>& out) const {
    const TileKey k0 = tileAt(box.lower, level), k1 = tileAt(box.upper, level);
    for (i32 z = k0.z; z <= k1.z; ++z) {
        for (i32 y = k0.y; y <= k1.y; ++y) {
            for (i32 x = k0.x; x <= k1.x; ++x) {
                TileKey k;
                k.x = x;
                k.y = y;
                k.z = z;
                k.level = level;
                const SvoTile* t = impl_->tile(k);
                if (!t) continue;
                const DVec3 lo = (box.lower - t->minCorner) / t->unit, hi = (box.upper - t->minCorner) / t->unit;
                const double N = static_cast<double>(1u << t->D);
                const u32 ulo[3] = {static_cast<u32>(std::clamp(cyskalyr::floor(lo.x), 0.0, N)),
                                    static_cast<u32>(std::clamp(cyskalyr::floor(lo.y), 0.0, N)),
                                    static_cast<u32>(std::clamp(cyskalyr::floor(lo.z), 0.0, N))};
                const u32 uhi[3] = {static_cast<u32>(std::clamp(cyskalyr::ceil(hi.x), 0.0, N)),
                                    static_cast<u32>(std::clamp(cyskalyr::ceil(hi.y), 0.0, N)),
                                    static_cast<u32>(std::clamp(cyskalyr::ceil(hi.z), 0.0, N))};
                std::vector<u32> leaves;
                Impl::collect(*t, ulo, uhi, leaves);
                std::sort(leaves.begin(), leaves.end());
                for (u32 l : leaves) out.push_back({k, l});
            }
        }
    }
}

bool VolumetricSvo::smoothPath(const std::vector<FineNodeRef>& corridor, const DVec3& start, const DVec3& goal,
                               std::vector<NavWaypoint>& out, const INavQueryFilter* filter) const {
    for (const FineNodeRef& n : corridor) {
        const SvoTile* t = impl_->tile(n.tile);
        if (!t || !t->live(n.node)) return false;
    }
    std::vector<DVec3> pts;
    pts.push_back(start);
    for (std::size_t i = 1; i + 1 < corridor.size(); ++i) pts.push_back(fineNodePosition(corridor[i]));
    pts.push_back(goal);
    // Greedy line-of-sight pruning: static geometry and the obstacles that `filter` blocks.
    std::vector<DVec3> pruned;
    std::size_t i = 0;
    pruned.push_back(pts[0]);
    while (i + 1 < pts.size()) {
        std::size_t j = pts.size() - 1;
        while (j > i + 1 && !lineOfSight(pts[i], pts[j], filter)) --j;
        pruned.push_back(pts[j]);
        i = j;
    }
    for (std::size_t k = 0; k < pruned.size(); ++k) {
        NavWaypoint w;
        w.position = pruned[k];
        w.normal = {0, 0, 1};
        const DVec3 dir = k + 1 < pruned.size() ? pruned[k + 1] - pruned[k] : (k > 0 ? pruned[k] - pruned[k - 1] : DVec3{1, 0, 0});
        w.tangentForward = normalizeOr(dir, DVec3{1, 0, 0}, 1e-300);
        NavLocation loc;
        if (locate(pruned[k], impl_->cfg.agentRadius * 2.0, loc, corridor.empty() ? kFinestLevel : corridor.front().tile.level)) w.node = loc.node;
        if (k + 1 == pruned.size()) w.flags = Waypoint_Goal;
        out.push_back(w);
    }
    return true;
}

bool VolumetricSvo::lineOfSight(const DVec3& a, const DVec3& b, const INavQueryFilter* filter) const {
    if (!impl_->losTiles(a, b)) return false;
    if (impl_->obstacles && impl_->obstacles->size() > 0) {
        const ObstacleId hit = impl_->obstacles->segmentHit(a, b, impl_->cfg.agentRadius,
                                                            [&](ObstacleId id) { return obstacleBlocks(id, filter); });
        if (hit != kNoObstacle) return false;
    }
    return true;
}

NavRaycastHit VolumetricSvo::raycast(const DVec3& a, const DVec3& b, const INavQueryFilter* filter, u32 maxSteps) const {
    NavRaycastHit hit;
    DAabb seg;
    seg.expand(a);
    seg.expand(b);
    const TileKey k0 = tileAt(seg.lower, 0), k1 = tileAt(seg.upper, 0);
    const cyskalyr::DRaySlabs slabs = cyskalyr::raySlabs(cyskalyr::DSegment{a, b});
    double wall = 1e300, unbuilt = 1e300;
    for (i32 z = k0.z; z <= k1.z; ++z) {
        for (i32 y = k0.y; y <= k1.y; ++y) {
            for (i32 x = k0.x; x <= k1.x; ++x) {
                if (hit.steps++ >= maxSteps) {
                    hit.unknown = true; // the tiles are not met in the order of the ray: nothing is known to be clear
                    hit.fraction = 0.0;
                    return hit;
                }
                TileKey k;
                k.x = x;
                k.y = y;
                k.z = z;
                const DAabb tb = tileBounds(k);
                const cyskalyr::DRayInterval span = cyskalyr::intersect(slabs, tb, 1.0);
                if (!span) continue;
                const u8 l = impl_->bestLevel(k);
                if (l == 0xFF) {
                    unbuilt = std::min(unbuilt, span.entry);
                    continue;
                }
                wall = std::min(wall, Impl::segmentHit(*impl_->tile(k.withLevel(l)), slabs));
            }
        }
    }
    double obstacle = 1e300;
    ObstacleId id = kNoObstacle;
    if (impl_->obstacles && impl_->obstacles->size() > 0) {
        double clear = 1.0;
        id = impl_->obstacles->closestHit(a, b, impl_->cfg.agentRadius, [&](ObstacleId o) { return obstacleBlocks(o, filter); }, clear);
        if (id != kNoObstacle) obstacle = clear;
    }
    // Only what the ray meets first counts, as in the other domains.
    const double first = std::min({wall, unbuilt, obstacle});
    if (first > 1e299) return hit;
    hit.fraction = first;
    hit.blocked = wall == first || obstacle == first;
    hit.unknown = !hit.blocked;
    if (wall != first && obstacle == first) hit.obstacle = id;
    return hit;
}

bool VolumetricSvo::locateMacro(const DVec3& p, MacroNodeId& out) const {
    const TileKey k = tileAt(p, 0);
    if (!tileInWorld(k)) return false;
    const u8 l = impl_->bestLevel(k);
    if (l == 0xFF) {
        out = MacroNodeId{k, kUnknownIsland};
        return true;
    }
    const SvoTile* t = impl_->tile(k.withLevel(l));
    if (t->leaves.empty()) return false;
    NavLocation loc;
    u32 leaf = 0;
    if (locate(p, impl_->cfg.tileSize * 0.25, loc) && loc.node.tile == t->key) leaf = loc.node.node;
    out = MacroNodeId{t->key, t->leafIsland[leaf]};
    return true;
}

MacroNodeId VolumetricSvo::macroNodeOf(const FineNodeRef& node) const {
    const SvoTile* t = impl_->tile(node.tile);
    if (!t || node.node >= t->leaves.size()) return MacroNodeId{node.tile.withLevel(0), kUnknownIsland};
    return MacroNodeId{t->key, t->leafIsland[node.node]};
}

u32 VolumetricSvo::macroIslandCount(const TileKey& key) const {
    const u8 l = impl_->bestLevel(key);
    return l == 0xFF ? 0u : static_cast<u32>(impl_->tile(key.withLevel(l))->islands.size());
}

bool VolumetricSvo::islandTouches(const TileKey& key, u32 island, const TileKey& neighbor) const {
    const SvoTile* t = impl_->tile(key);
    if (!t || island >= t->islands.size()) return false;
    for (const auto& k : t->islands[island].touches) {
        if (k.samePlace(neighbor)) return true;
    }
    return false;
}

MacroNodeInfo VolumetricSvo::macroNodeInfo(const MacroNodeId& node) const {
    MacroNodeInfo info;
    if (node.isUnknown()) {
        info.exists = tileInWorld(node.tile.withLevel(0));
        info.position = tileBounds(node.tile).center();
        return info;
    }
    const SvoTile* t = impl_->tile(node.tile);
    if (!t || node.island >= t->islands.size()) return info;
    info.exists = true;
    info.built = true;
    info.level = node.tile.level;
    info.position = t->islands[node.island].pos;
    return info;
}

void VolumetricSvo::macroNeighbors(const MacroNodeId& node, std::vector<MacroEdge>& out) const {
    const MacroNodeInfo self = macroNodeInfo(node);
    auto push = [&](const MacroNodeId& to, u8 flags) {
        for (const auto& e : out) {
            if (e.to == to) return;
        }
        const MacroNodeInfo ti = macroNodeInfo(to);
        if (!ti.exists) return;
        out.push_back({to, static_cast<float>(distance(self.position, ti.position)), flags, kNoObstacle});
    };
    std::vector<TileKey> nks;
    grid3d::neighbors(node.tile.withLevel(0), false, nks);
    const TileKey place = node.tile.withLevel(0);
    if (node.isUnknown()) {
        for (const TileKey& nk : nks) {
            if (!tileInWorld(nk)) continue;
            const u8 l = impl_->bestLevel(nk);
            if (l == 0xFF) {
                push(MacroNodeId{nk, kUnknownIsland}, MacroEdge_Estimated);
                continue;
            }
            const SvoTile* nt = impl_->tile(nk.withLevel(l));
            for (u32 i = 0; i < nt->islands.size(); ++i) {
                if (islandTouches(nt->key, i, place)) push(MacroNodeId{nt->key, i}, MacroEdge_Estimated);
            }
        }
        return;
    }
    const SvoTile* t = impl_->tile(node.tile);
    if (!t) return;
    for (const auto& e : t->ext) {
        if (t->leafIsland[e.first] != node.island) continue;
        const SvoTile* o = impl_->tile(e.second.tile);
        if (!o || impl_->bestLevel(o->key) != o->key.level) continue;
        push(MacroNodeId{o->key, o->leafIsland[e.second.node]}, MacroEdge_None);
    }
    for (const TileKey& nk : nks) {
        if (!tileInWorld(nk) || !islandTouches(t->key, node.island, nk)) continue;
        const u8 l = impl_->bestLevel(nk);
        if (l == 0xFF) {
            push(MacroNodeId{nk, kUnknownIsland}, MacroEdge_Estimated);
        } else if (l != t->key.level) {
            const SvoTile* nt = impl_->tile(nk.withLevel(l));
            for (u32 i = 0; i < nt->islands.size(); ++i) {
                if (islandTouches(nt->key, i, place)) push(MacroNodeId{nt->key, i}, MacroEdge_Estimated);
            }
        }
    }
}

MemoryCellKey VolumetricSvo::memoryCellAt(const DVec3& p) const {
    return grid3d::memoryCellAt(impl_->cfg.origin, impl_->cfg.tileSize, p);
}
DAabb VolumetricSvo::memoryCellBounds(const MemoryCellKey& c) const {
    return grid3d::memoryCellBounds(impl_->cfg.origin, impl_->cfg.tileSize, c);
}
DVec3 VolumetricSvo::memoryCellCenter(const MemoryCellKey& c, const DVec3&) const { return memoryCellBounds(c).center(); }
void VolumetricSvo::memoryCellNeighbors(const MemoryCellKey& c, std::vector<MemoryCellKey>& out) const {
    grid3d::memoryNeighbors(impl_->cfg.origin, impl_->cfg.tileSize, c, out);
}

void VolumetricSvo::debugDraw(IDebugDraw& draw, u32 flags) const {
    if (!(flags & DebugDraw_SvoLeaves)) return;
    std::vector<TileKey> keys;
    builtTiles(keys);
    for (const auto& k : keys) {
        const SvoTile& t = *impl_->tile(k);
        for (const SvoNode& n : t.nodes) {
            if (n.firstChild == 0 && n.blocked) draw.box(t.nodeBox(n), debugColor(200, 80, 80, 90));
        }
    }
}

} // namespace cyvekyr
