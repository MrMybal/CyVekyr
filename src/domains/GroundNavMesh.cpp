// Ground domain implementation (see GroundNavMesh.h for the pipeline overview).
#include <CyInsightLib/Macros.hpp>

#include "cyvekyr/domains/GroundNavMesh.h"

#include "cyvekyr/domains/DynamicObstacle.h"
#include "domains/GeometryChanges.h"
#include "domains/TileRevisions.h"
#include <cyskalyr/core/Math.h>
#include <cyskalyr/core/Angle.h>
#include <cyskalyr/geom/Triangle.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <optional>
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

/// Twice the signed area of (a, b, c) projected on the plane orthogonal to `up`: positive when
/// cross(b - a, c - a) points along `up` (the funnel's turn test).
[[nodiscard]] double triArea2(const DVec3& up, const DVec3& a, const DVec3& b, const DVec3& c) noexcept {
    return dot(up, cross(b - a, c - a));
}

constexpr u32 kNoCon = 0xFFFF;
constexpr u32 kNoPoly = 0xFFFFFFFFu;
constexpr int kDx[4] = {1, 0, -1, 0};
constexpr int kDz[4] = {0, 1, 0, -1};

i32 floorDiv(i32 a, i32 b) { return a >= 0 ? a / b : -((-a + b - 1) / b); }

struct FaceAxes {
    DVec3 n, a, b;
};
// a x b = n for every face (consistent orientation seen from outside).
const FaceAxes kFaces[6] = {
    {{0, 1, 0}, {0, 0, 1}, {1, 0, 0}},  {{0, -1, 0}, {1, 0, 0}, {0, 0, 1}}, {{0, 0, 1}, {1, 0, 0}, {0, 1, 0}},
    {{0, 0, -1}, {0, 1, 0}, {1, 0, 0}}, {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}},  {{-1, 0, 0}, {0, 0, 1}, {0, 1, 0}},
};

/// Planar or cube-sphere cell space. Cell (i, j) of level L covers continuous coords [i,i+1)x[j,j+1).
/// Heights h are relative to the planar origin or to the surface radius: spans store them as floats, which are
/// 64 cm apart at the distance from the centre of the Earth to its surface.
struct CellSpace {
    bool sphere = false;
    DVec3 origin{};
    DVec3 R{0, 1, 0}, U{0, 0, 1}, F{1, 0, 0};
    DVec3 center{};
    double radius = 100.0;
    double tileSize = 3200.0;
    u32 T0 = 64;
    u32 tilesPerFace = 1;
    double hMin = -20000.0, hMax = 20000.0;

    [[nodiscard]] u32 T(u8 L) const { return std::max<u32>(1u, T0 >> L); }
    [[nodiscard]] i32 N(u8 L) const { return static_cast<i32>(T(L) * tilesPerFace); }
    [[nodiscard]] double cs(u8 L) const {
        return sphere ? (cyskalyr::Constants<double>::pi * 0.5 * radius) / static_cast<double>(N(L)) : tileSize / static_cast<double>(T(L));
    }
    [[nodiscard]] static u8 bestFace(const DVec3& d) {
        u8 best = 0;
        double bv = -2.0;
        for (u8 f = 0; f < 6; ++f) {
            const double v = dot(d, kFaces[f].n);
            if (v > bv) {
                bv = v;
                best = f;
            }
        }
        return best;
    }
    /// face == 0xFF selects the face automatically (sphere); planar ignores it.
    void toCell(const DVec3& p, u8 L, u8& face, double& u, double& v, double& h) const {
        if (!sphere) {
            const DVec3 d = p - origin;
            const double c = cs(L);
            u = dot(d, R) / c;
            v = dot(d, F) / c;
            h = dot(d, U);
            face = 0;
            return;
        }
        const DVec3 rel = p - center;
        const double dist = length(rel);
        h = dist - radius;
        const DVec3 dir = dist > 0.0 ? rel / dist : DVec3{0.0, 0.0, 1.0};
        if (face == 0xFF) face = bestFace(dir);
        const FaceAxes& fa = kFaces[face];
        const double n = std::max(dot(dir, fa.n), 1e-6);
        const double x = dot(dir, fa.a) / n, y = dot(dir, fa.b) / n;
        const double NN = static_cast<double>(N(L));
        u = (cyskalyr::atan(x) / (cyskalyr::Constants<double>::pi * 0.5) + 0.5) * NN;
        v = (cyskalyr::atan(y) / (cyskalyr::Constants<double>::pi * 0.5) + 0.5) * NN;
    }
    [[nodiscard]] DVec3 dirAt(u8 face, double u, double v, u8 L) const {
        const double NN = static_cast<double>(N(L));
        const double al = (u / NN - 0.5) * cyskalyr::Constants<double>::pi * 0.5, be = (v / NN - 0.5) * cyskalyr::Constants<double>::pi * 0.5;
        const FaceAxes& fa = kFaces[face];
        return normalizeOr(fa.n + fa.a * cyskalyr::tan(al) + fa.b * cyskalyr::tan(be), DVec3{0.0, 0.0, 1.0}, 1e-300);
    }
    [[nodiscard]] DVec3 toWorld(u8 face, double u, double v, double h, u8 L) const {
        if (!sphere) {
            const double c = cs(L);
            return origin + R * (u * c) + F * (v * c) + U * h;
        }
        return center + dirAt(face, u, v, L) * (radius + h);
    }
    [[nodiscard]] DVec3 up(u8 face, double u, double v, u8 L) const { return sphere ? dirAt(face, u, v, L) : U; }
    [[nodiscard]] DVec3 upAtWorld(const DVec3& p) const {
        return sphere ? normalizeOr(p - center, DVec3{0, 0, 1}, 1e-300) : U;
    }
    void neighbor(u8 L, u8 face, i32 i, i32 j, int dir, u8& f2, i32& i2, i32& j2) const {
        i2 = i + kDx[dir];
        j2 = j + kDz[dir];
        f2 = face;
        if (!sphere) return;
        const i32 NN = N(L);
        if (i2 >= 0 && i2 < NN && j2 >= 0 && j2 < NN) return;
        const DVec3 d = dirAt(face, i2 + 0.5, j2 + 0.5, L);
        u8 nf = 0xFF;
        double u = 0, v = 0, h = 0;
        toCell(center + d * radius, L, nf, u, v, h);
        f2 = nf;
        i2 = std::clamp(cyskalyr::floorToInt(u), 0, NN - 1);
        j2 = std::clamp(cyskalyr::floorToInt(v), 0, NN - 1);
    }
    [[nodiscard]] TileKey tileOfCell(u8 L, u8 face, i32 i, i32 j) const {
        TileKey k;
        const i32 t = static_cast<i32>(T(L));
        k.x = floorDiv(i, t);
        k.z = floorDiv(j, t);
        k.face = face;
        k.level = L;
        return k;
    }
    void cellOf(const DVec3& p, u8 L, u8& face, i32& i, i32& j, double& h) const {
        face = 0xFF;
        double u = 0, v = 0;
        toCell(p, L, face, u, v, h);
        i = cyskalyr::floorToInt(u);
        j = cyskalyr::floorToInt(v);
        if (sphere) {
            i = std::clamp(i, 0, N(L) - 1);
            j = std::clamp(j, 0, N(L) - 1);
        }
    }
};

struct Span {
    float floor = 0.0f;
    float ceil = 0.0f;
    u32 poly = kNoPoly;
    ObstacleId obstacle = kNoObstacle;
    std::array<u16, 4> con{0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF}; ///< span of the neighbour column, kNoCon if none
    [[nodiscard]] u32 conOf(int dir) const { return con[static_cast<std::size_t>(dir)]; }
    void setCon(int dir, u32 v) { con[static_cast<std::size_t>(dir)] = static_cast<u16>(v); }
};

/// Walkable spans of a square of cell columns, from the lowest up: as many per column as there are floors.
struct SpanGrid {
    std::vector<u32> start{0}; ///< first span of each column, plus the end
    std::vector<Span> spans;

    [[nodiscard]] u32 count(u32 c) const { return start[c + 1] - start[c]; }
    [[nodiscard]] u32 index(u32 c, u32 s) const { return start[c] + s; }
    [[nodiscard]] Span& at(u32 c, u32 s) { return spans[start[c] + s]; }
    [[nodiscard]] const Span& at(u32 c, u32 s) const { return spans[start[c] + s]; }
    /// Columns are filled in order: every column up to `c` (excluded) is over.
    void closeUpTo(u32 c) { start.resize(std::max<std::size_t>(start.size(), c + std::size_t{1}), static_cast<u32>(spans.size())); }
};

struct Poly {
    u16 x0 = 0, z0 = 0, x1 = 0, z1 = 0; ///< [x0,x1) x [z0,z1) local cells
    u32 island = 0;
    ObstacleId obstacle = kNoObstacle;
    DVec3 center{};
    DVec3 up{0, 0, 1};
    double area = 0.0;
};

struct Link {
    FineNodeRef to{};
    DVec3 a{}, b{};
    float cost = 0.0f;
    u8 flags = 0;
    u32 offMesh = 0;
};

struct Island {
    DVec3 pos{};
    ObstacleId obstacle = kNoObstacle;
    std::vector<TileKey> touches;
};

struct OffAttach {
    u32 link;
    u32 poly;
    bool isStart;
    /// This end can be left (or, `incoming`, reached) through the link.
    [[nodiscard]] bool usable(const OffMeshLinkDesc& l, bool incoming) const { return isStart != incoming || l.bidirectional; }
};

struct GroundTile final : TileBuildData {
    u32 T = 0;
    u8 level = 0;
    u8 face = 0;
    i32 baseI = 0, baseJ = 0;
    SpanGrid grid;
    std::vector<Poly> polys;
    std::vector<u32> intStart;
    std::vector<Link> intLinks;
    std::vector<std::pair<u32, Link>> ext; ///< sorted by poly
    std::vector<Island> islands;
    std::vector<OffAttach> offMesh;
    DAabb bounds;

    [[nodiscard]] u32 cell(i32 lx, i32 lz) const { return static_cast<u32>(lz) * T + static_cast<u32>(lx); }
    [[nodiscard]] bool inside(i32 lx, i32 lz) const {
        return lx >= 0 && lz >= 0 && lx < static_cast<i32>(T) && lz < static_cast<i32>(T);
    }
};

struct RawSpan {
    u32 col;
    float hmin, hmax;
    u8 walk;
};

// Recast-style polygon split by an axis-aligned line (axis 0 = u, 1 = v). out1: coord <= x, out2: coord >= x.
void dividePoly(const double* in, int nin, double* out1, int& n1, double* out2, int& n2, double x, int axis) {
    double d[16];
    for (int i = 0; i < nin; ++i) d[i] = x - in[i * 3 + axis];
    int m = 0, n = 0;
    for (int i = 0, j = nin - 1; i < nin; j = i, ++i) {
        const bool ina = d[j] >= 0.0, inb = d[i] >= 0.0;
        if (ina != inb) {
            const double s = d[j] / (d[j] - d[i]);
            for (int k = 0; k < 3; ++k) {
                const double v = in[j * 3 + k] + (in[i * 3 + k] - in[j * 3 + k]) * s;
                out1[m * 3 + k] = v;
                out2[n * 3 + k] = v;
            }
            ++m;
            ++n;
            if (d[i] > 0.0) {
                for (int k = 0; k < 3; ++k) out1[m * 3 + k] = in[i * 3 + k];
                ++m;
            } else if (d[i] < 0.0) {
                for (int k = 0; k < 3; ++k) out2[n * 3 + k] = in[i * 3 + k];
                ++n;
            }
        } else {
            if (d[i] >= 0.0) {
                for (int k = 0; k < 3; ++k) out1[m * 3 + k] = in[i * 3 + k];
                ++m;
                if (d[i] != 0.0) continue;
            }
            for (int k = 0; k < 3; ++k) out2[n * 3 + k] = in[i * 3 + k];
            ++n;
        }
    }
    n1 = m;
    n2 = n;
}

struct UnionFind {
    std::vector<u32> p;
    explicit UnionFind(u32 n) : p(n) {
        for (u32 i = 0; i < n; ++i) p[i] = i;
    }
    u32 find(u32 x) {
        while (p[x] != x) {
            p[x] = p[p[x]];
            x = p[x];
        }
        return x;
    }
    void unite(u32 a, u32 b) {
        a = find(a);
        b = find(b);
        if (a == b) return;
        if (a < b) p[b] = a;
        else p[a] = b;
    }
};

bool nearlyEqual(const DVec3& a, const DVec3& b) { return cyskalyr::distanceSquared(a, b) < 1e-8; } // 1 um

} // namespace

// =============================================================================================
struct GroundNavMesh::Impl {
    const INavGeometryProvider& provider;
    const IGravityField& gravity;
    GroundNavConfig cfg;
    const DynamicObstacleSet* obstacles;
    CellSpace space;
    std::unordered_map<TileKey, std::unique_ptr<GroundTile>, TileKeyHash> tiles;
    std::vector<std::optional<OffMeshLinkDesc>> links;
    std::vector<std::array<std::vector<TileKey>, 2>> linkPlaces; ///< places within the radius of the start and end of a link
    u64 revision = 1;
    TileRevisions tileRevisions;
    GeometryChanges geometry;
    u64 obstacleRevisionSeen = 0;
    double lastCutMs = 0.0;
    std::array<i32, 4> worldRange{0, -1, 0, -1}; ///< planar tile indices: first and last x, first and last z

    Impl(const INavGeometryProvider& p, const IGravityField& g, const GroundNavConfig& c, const DynamicObstacleSet* o)
        : provider(p), gravity(g), cfg(c), obstacles(o), geometry(p) {
        const u32 levelMul = 1u << std::min<u8>(cfg.maxLevel, 6);
        u32 t0 = static_cast<u32>(std::max(1.0, cyskalyr::round(cfg.tileSize / cfg.cellSize)));
        t0 = ((t0 + levelMul - 1) / levelMul) * levelMul;
        space.T0 = t0;
        space.tileSize = cfg.tileSize;
        if (gravity.kind() == GravityKind::Radial) {
            const auto& rg = static_cast<const RadialGravity&>(gravity);
            space.sphere = true;
            space.center = rg.center();
            space.radius = rg.surfaceRadius();
            space.tilesPerFace =
                static_cast<u32>(std::max(1.0, cyskalyr::round(cyskalyr::Constants<double>::pi * 0.5 * space.radius / cfg.tileSize)));
            space.hMin = std::max(space.radius * -0.75, cfg.radialMinAltitude);
            space.hMax = cfg.radialMaxAltitude;
        } else {
            const TangentFrame tf = makeTangentFrame(gravity.up(cfg.origin), cfg.forwardHint);
            space.origin = cfg.origin;
            space.R = tf.right;
            space.U = tf.up;
            space.F = tf.forward;
            space.hMin = cfg.minHeight;
            space.hMax = cfg.maxHeight;
        }
        if (obstacles) obstacleRevisionSeen = obstacles->revision();
        setWorld(provider.worldBounds());
    }

    void setWorld(const DAabb& world) {
        if (space.sphere) return;
        double umin = 1e300, umax = -1e300, vmin = 1e300, vmax = -1e300;
        for (int corner = 0; corner < 8; ++corner) {
            const DVec3 wp{(corner & 1) ? world.upper.x : world.lower.x, (corner & 2) ? world.upper.y : world.lower.y,
                           (corner & 4) ? world.upper.z : world.lower.z};
            u8 f = 0;
            double u = 0, v = 0, h = 0;
            space.toCell(wp, 0, f, u, v, h);
            umin = std::min(umin, u);
            umax = std::max(umax, u);
            vmin = std::min(vmin, v);
            vmax = std::max(vmax, v);
        }
        const double T = static_cast<double>(space.T(0));
        worldRange = {cyskalyr::floorToInt(umin / T), cyskalyr::floorToInt(umax / T), cyskalyr::floorToInt(vmin / T),
                      cyskalyr::floorToInt(vmax / T)};
    }

    [[nodiscard]] int erodeCells(u8 L) const {
        return cyskalyr::roundToInt(cfg.agentRadius / space.cs(L));
    }
    [[nodiscard]] bool spansConnect(double fa, double ca, double fb, double cb) const {
        if (cyskalyr::abs(fa - fb) > cfg.stepHeight) return false;
        return std::min(ca, cb) - std::max(fa, fb) >= cfg.agentHeight;
    }

    GroundTile* tile(const TileKey& k) {
        auto it = tiles.find(k);
        return it == tiles.end() ? nullptr : it->second.get();
    }
    const GroundTile* tile(const TileKey& k) const {
        auto it = tiles.find(k);
        return it == tiles.end() ? nullptr : it->second.get();
    }
    [[nodiscard]] u8 bestLevel(const TileKey& k) const {
        for (u8 l = 0; l <= cfg.maxLevel; ++l) {
            if (tiles.count(k.withLevel(l))) return l;
        }
        return 0xFF;
    }

    [[nodiscard]] DAabb regionBounds(u8 face, double u0, double v0, double u1, double v1, u8 L, double hlo,
                                      double hhi) const {
        DAabb b;
        for (int iu = 0; iu <= 2; ++iu) {
            for (int iv = 0; iv <= 2; ++iv) {
                const double u = u0 + (u1 - u0) * iu * 0.5, v = v0 + (v1 - v0) * iv * 0.5;
                b.expand(space.toWorld(face, u, v, hlo, L));
                b.expand(space.toWorld(face, u, v, hhi, L));
            }
        }
        if (space.sphere) b = cyskalyr::inflated(b, cfg.tileSize * 0.05 + 100.0);
        return b;
    }

    // -----------------------------------------------------------------------------------------
    // Static build (thread-safe)
    // -----------------------------------------------------------------------------------------
    std::unique_ptr<GroundTile> buildStatic(const TileKey& key) const {
        const auto t0 = std::chrono::steady_clock::now();
        auto tileData = std::make_unique<GroundTile>();
        GroundTile& t = *tileData;
        const u8 L = key.level;
        t.key = key;
        t.level = L;
        t.face = key.face;
        t.T = space.T(L);
        t.baseI = key.x * static_cast<i32>(t.T);
        t.baseJ = key.z * static_cast<i32>(t.T);
        const int erode = erodeCells(L);
        const int pad = erode + 2;
        const i32 P = static_cast<i32>(t.T) + 2 * pad;
        const i32 oi = t.baseI - pad, oj = t.baseJ - pad; // padded origin (global cells)

        const DAabb region = regionBounds(t.face, oi, oj, oi + P, oj + P, L, space.hMin, space.hMax);
        std::vector<NavTriangle> tris;
        t.geometryRevision = provider.revision();
        t.geometryRead = region;
        provider.collectTriangles(region, tris);

        const double cosSlope = cyskalyr::cos(cyskalyr::radians(cfg.maxSlopeDeg));
        std::vector<RawSpan> raw;
        raw.reserve(tris.size() * 16);
        double inBuf[16 * 3], row[16 * 3], rest[16 * 3], cellPoly[16 * 3], tmp[16 * 3];
        for (const NavTriangle& tri : tris) {
            double vtx[9];
            bool ok = true;
            for (int k = 0; k < 3; ++k) {
                if (space.sphere) {
                    const DVec3 dir = normalizeOr(tri.v[k] - space.center, DVec3{0, 0, 1}, 1e-300);
                    if (dot(dir, kFaces[t.face].n) < 0.2) {
                        ok = false;
                        break;
                    }
                }
                u8 f = t.face;
                double u = 0, v = 0, h = 0;
                space.toCell(tri.v[k], L, f, u, v, h);
                vtx[k * 3 + 0] = u - oi;
                vtx[k * 3 + 1] = v - oj;
                vtx[k * 3 + 2] = h;
            }
            if (!ok) continue;
            const DVec3 centroid = (tri.v[0] + tri.v[1] + tri.v[2]) / 3.0;
            const DVec3 n = normalizeOr(cyskalyr::DTriangle{tri.v[0], tri.v[1], tri.v[2]}.scaledNormal(), DVec3{0.0, 0.0, 1.0}, 1e-300);
            const DVec3 up = space.upAtWorld(centroid);
            const u8 walk = (dot(n, up) >= cosSlope && !(tri.flags & NavTri_NotWalkable)) ? 1 : 0;

            double vmin = 1e300, vmax = -1e300, umin = 1e300, umax = -1e300;
            for (int k = 0; k < 3; ++k) {
                umin = std::min(umin, vtx[k * 3]);
                umax = std::max(umax, vtx[k * 3]);
                vmin = std::min(vmin, vtx[k * 3 + 1]);
                vmax = std::max(vmax, vtx[k * 3 + 1]);
            }
            if (umax < 0 || vmax < 0 || umin >= P || vmin >= P) continue;
            int n0 = 3;
            std::copy(vtx, vtx + 9, inBuf);
            if (vmin < 0) {
                int a = 0, b = 0;
                dividePoly(inBuf, n0, tmp, a, rest, b, 0.0, 1);
                std::copy(rest, rest + b * 3, inBuf);
                n0 = b;
            }
            const i32 z0 = std::max(0, cyskalyr::floorToInt(vmin));
            const i32 z1 = std::min(P - 1, cyskalyr::floorToInt(vmax));
            for (i32 z = z0; z <= z1 && n0 >= 3; ++z) {
                int nr = 0, nrest = 0;
                dividePoly(inBuf, n0, row, nr, rest, nrest, static_cast<double>(z + 1), 1);
                std::copy(rest, rest + nrest * 3, inBuf);
                n0 = nrest;
                if (nr < 3) continue;
                double ru0 = 1e300, ru1 = -1e300;
                for (int k = 0; k < nr; ++k) {
                    ru0 = std::min(ru0, row[k * 3]);
                    ru1 = std::max(ru1, row[k * 3]);
                }
                if (ru1 < 0 || ru0 >= P) continue;
                int nrow = nr;
                if (ru0 < 0) {
                    int a = 0, b = 0;
                    dividePoly(row, nrow, tmp, a, rest, b, 0.0, 0);
                    std::copy(rest, rest + b * 3, row);
                    nrow = b;
                }
                const i32 x0 = std::max(0, cyskalyr::floorToInt(ru0));
                const i32 x1 = std::min(P - 1, cyskalyr::floorToInt(ru1));
                for (i32 x = x0; x <= x1 && nrow >= 3; ++x) {
                    int nc = 0, nrr = 0;
                    dividePoly(row, nrow, cellPoly, nc, rest, nrr, static_cast<double>(x + 1), 0);
                    std::copy(rest, rest + nrr * 3, row);
                    nrow = nrr;
                    if (nc < 3) continue;
                    double hmn = 1e300, hmx = -1e300;
                    for (int k = 0; k < nc; ++k) {
                        hmn = std::min(hmn, cellPoly[k * 3 + 2]);
                        hmx = std::max(hmx, cellPoly[k * 3 + 2]);
                    }
                    if (hmx < space.hMin || hmn > space.hMax) continue;
                    raw.push_back({static_cast<u32>(z * P + x), static_cast<float>(hmn), static_cast<float>(hmx), walk});
                }
            }
        }
        std::sort(raw.begin(), raw.end(), [](const RawSpan& a, const RawSpan& b) {
            if (a.col != b.col) return a.col < b.col;
            if (a.hmin != b.hmin) return a.hmin < b.hmin;
            return a.hmax < b.hmax;
        });

        // Solid spans -> open walkable spans (padded grid).
        const std::size_t PP = static_cast<std::size_t>(P) * static_cast<std::size_t>(P);
        SpanGrid padded;
        padded.start.reserve(PP + 1);
        padded.spans.reserve(PP);
        struct Solid {
            float lo, hi;
            u8 walk;
        };
        std::vector<Solid> solids;
        const float step = static_cast<float>(cfg.stepHeight);
        for (std::size_t i = 0; i < raw.size();) {
            const u32 col = raw[i].col;
            solids.clear();
            for (; i < raw.size() && raw[i].col == col; ++i) {
                const RawSpan& r = raw[i];
                if (solids.empty() || r.hmin > solids.back().hi + 0.1f) {
                    solids.push_back({r.hmin, r.hmax, r.walk});
                } else {
                    Solid& s = solids.back();
                    if (cyskalyr::abs(r.hmax - s.hi) <= step) s.walk = static_cast<u8>(s.walk | r.walk);
                    else if (r.hmax > s.hi) s.walk = r.walk;
                    s.hi = std::max(s.hi, r.hmax);
                    s.lo = std::min(s.lo, r.hmin);
                }
            }
            padded.closeUpTo(col);
            for (std::size_t k = 0; k < solids.size(); ++k) {
                const float fl = solids[k].hi;
                const float ce = k + 1 < solids.size() ? solids[k + 1].lo : 3.0e38f;
                if (!solids[k].walk) continue;
                if (static_cast<double>(ce) - fl < cfg.agentHeight) continue;
                if (fl < space.hMin || fl > space.hMax) continue;
                Span& sp = padded.spans.emplace_back();
                sp.floor = fl;
                sp.ceil = ce;
            }
        }
        padded.closeUpTo(static_cast<u32>(PP));
        // Connectivity (padded).
        auto connectGrid = [&](SpanGrid& g, i32 W) {
            for (i32 z = 0; z < W; ++z) {
                for (i32 x = 0; x < W; ++x) {
                    const u32 c = static_cast<u32>(z * W + x);
                    for (u32 s = 0; s < g.count(c); ++s) {
                        Span& a = g.at(c, s);
                        a.con.fill(0xFFFF);
                        for (int d = 0; d < 4; ++d) {
                            const i32 nx = x + kDx[d], nz = z + kDz[d];
                            if (nx < 0 || nz < 0 || nx >= W || nz >= W) continue;
                            const u32 nc = static_cast<u32>(nz * W + nx);
                            u32 best = kNoCon;
                            double bestDh = 1e30;
                            for (u32 q = 0; q < g.count(nc); ++q) {
                                const Span& b = g.at(nc, q);
                                if (!spansConnect(a.floor, a.ceil, b.floor, b.ceil)) continue;
                                const double dh = cyskalyr::abs(static_cast<double>(a.floor) - b.floor);
                                if (dh < bestDh) {
                                    bestDh = dh;
                                    best = q;
                                }
                            }
                            a.setCon(d, best);
                        }
                    }
                }
            }
        };
        connectGrid(padded, P);

        // Erosion (Chebyshev BFS from border spans).
        std::vector<u8> keep(padded.spans.size(), 1);
        if (erode > 0) {
            std::vector<u16> dist(padded.spans.size(), 0xFFFF);
            struct Reached {
                u32 col, span; ///< column, index of the span in the grid
            };
            std::vector<Reached> queue;
            queue.reserve(PP);
            for (i32 z = 0; z < P; ++z) {
                for (i32 x = 0; x < P; ++x) {
                    const u32 c = static_cast<u32>(z * P + x);
                    for (u32 s = 0; s < padded.count(c); ++s) {
                        bool border = x == 0 || z == 0 || x == P - 1 || z == P - 1;
                        for (int d = 0; d < 4 && !border; ++d) border = padded.at(c, s).conOf(d) == kNoCon;
                        if (border) {
                            dist[padded.index(c, s)] = 0;
                            queue.push_back({c, padded.index(c, s)});
                        }
                    }
                }
            }
            for (std::size_t qi = 0; qi < queue.size(); ++qi) {
                const auto [c, si] = queue[qi];
                const i32 x = static_cast<i32>(c % static_cast<u32>(P)), z = static_cast<i32>(c / static_cast<u32>(P));
                const u16 nd = static_cast<u16>(dist[si] + 1);
                if (nd > erode) continue;
                for (int d = 0; d < 4; ++d) {
                    const u32 q = padded.spans[si].conOf(d);
                    if (q == kNoCon) continue;
                    const u32 nc = static_cast<u32>((z + kDz[d]) * P + (x + kDx[d]));
                    const u32 ni = padded.index(nc, q);
                    if (dist[ni] > nd) {
                        dist[ni] = nd;
                        queue.push_back({nc, ni});
                    }
                    // Diagonal through (d, d+1).
                    const int d2 = (d + 1) & 3;
                    const u32 q2 = padded.spans[ni].conOf(d2);
                    if (q2 == kNoCon) continue;
                    const u32 dc = static_cast<u32>((z + kDz[d] + kDz[d2]) * P + (x + kDx[d] + kDx[d2]));
                    const u32 di = padded.index(dc, q2);
                    if (dist[di] > nd) {
                        dist[di] = nd;
                        queue.push_back({dc, di});
                    }
                }
            }
            for (std::size_t i = 0; i < keep.size(); ++i) keep[i] = dist[i] >= erode ? 1 : 0;
        }

        // Extract inner T x T cells.
        const i32 Ti = static_cast<i32>(t.T);
        t.grid.start.reserve(static_cast<std::size_t>(Ti) * Ti + 1);
        float fmin = 3e38f, fmax = -3e38f;
        for (i32 z = 0; z < Ti; ++z) {
            for (i32 x = 0; x < Ti; ++x) {
                const u32 pcI = static_cast<u32>((z + pad) * P + (x + pad));
                for (u32 s = 0; s < padded.count(pcI); ++s) {
                    if (!keep[padded.index(pcI, s)]) continue;
                    const Span& sp = t.grid.spans.emplace_back(padded.at(pcI, s));
                    fmin = std::min(fmin, sp.floor);
                    fmax = std::max(fmax, sp.floor);
                }
                t.grid.closeUpTo(t.cell(x, z) + 1);
            }
        }
        t.grid.spans.shrink_to_fit();
        connectGrid(t.grid, Ti);
        if (fmin > fmax) {
            fmin = static_cast<float>(space.hMin);
            fmax = static_cast<float>(space.hMin);
        }
        t.bounds = regionBounds(t.face, t.baseI, t.baseJ, t.baseI + Ti, t.baseJ + Ti, L, fmin - 50.0,
                                fmax + cfg.agentHeight);
        t.buildMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        return tileData;
    }

    // -----------------------------------------------------------------------------------------
    // Derived data (commit / cut, owning thread)
    // -----------------------------------------------------------------------------------------
    [[nodiscard]] DVec3 cellPoint(const GroundTile& t, double lu, double lv, double h) const {
        return space.toWorld(t.face, t.baseI + lu, t.baseJ + lv, h, t.level);
    }

    void tagObstacles(GroundTile& t) const {
        for (auto& s : t.grid.spans) s.obstacle = kNoObstacle;
        if (!obstacles) return;
        std::vector<ObstacleId> ids;
        obstacles->query(cyskalyr::inflated(t.bounds, cfg.agentRadius + 50.0), ids);
        const i32 Ti = static_cast<i32>(t.T);
        for (ObstacleId id : ids) {
            const DAabb ob = cyskalyr::inflated(obstacles->bounds(id), cfg.agentRadius + space.cs(t.level));
            // Cell range covered by the obstacle bounds.
            double umin = 1e300, umax = -1e300, vmin = 1e300, vmax = -1e300;
            for (int c = 0; c < 8; ++c) {
                const DVec3 p{(c & 1) ? ob.upper.x : ob.lower.x, (c & 2) ? ob.upper.y : ob.lower.y,
                                 (c & 4) ? ob.upper.z : ob.lower.z};
                u8 f = t.face;
                double u = 0, v = 0, h = 0;
                space.toCell(p, t.level, f, u, v, h);
                umin = std::min(umin, u);
                umax = std::max(umax, u);
                vmin = std::min(vmin, v);
                vmax = std::max(vmax, v);
            }
            const i32 x0 = std::max(0, cyskalyr::floorToInt(umin) - t.baseI);
            const i32 x1 = std::min(Ti - 1, cyskalyr::floorToInt(umax) - t.baseI);
            const i32 z0 = std::max(0, cyskalyr::floorToInt(vmin) - t.baseJ);
            const i32 z1 = std::min(Ti - 1, cyskalyr::floorToInt(vmax) - t.baseJ);
            const ObstacleDesc* desc = obstacles->get(id);
            if (!desc) continue;
            for (i32 z = z0; z <= z1; ++z) {
                for (i32 x = x0; x <= x1; ++x) {
                    const u32 c = t.cell(x, z);
                    for (u32 s = 0; s < t.grid.count(c); ++s) {
                        Span& sp = t.grid.at(c, s);
                        if (sp.obstacle != kNoObstacle && sp.obstacle < id) continue;
                        bool hit = false;
                        for (double fr : {0.1, 0.5, 0.9}) {
                            const DVec3 p = cellPoint(t, x + 0.5, z + 0.5, sp.floor + cfg.agentHeight * fr);
                            if (DynamicObstacleSet::signedDistance(*desc, p) <= cfg.agentRadius) {
                                hit = true;
                                break;
                            }
                        }
                        if (hit) sp.obstacle = id;
                    }
                }
            }
        }
    }

    void buildPolys(GroundTile& t) const {
        t.polys.clear();
        for (auto& s : t.grid.spans) s.poly = kNoPoly;
        const i32 Ti = static_cast<i32>(t.T);
        const u32 maxR = std::max<u32>(1u, cfg.maxRectCells);
        std::vector<u32> rows(static_cast<std::size_t>(maxR) * maxR);
        for (i32 z = 0; z < Ti; ++z) {
            for (i32 x = 0; x < Ti; ++x) {
                const u32 c = t.cell(x, z);
                for (u32 s = 0; s < t.grid.count(c); ++s) {
                    if (t.grid.at(c, s).poly != kNoPoly) continue;
                    const ObstacleId tag = t.grid.at(c, s).obstacle;
                    // Grow along +X.
                    u32 w = 1;
                    rows[0] = s;
                    while (x + static_cast<i32>(w) < Ti && w < maxR) {
                        const u32 prevC = t.cell(x + static_cast<i32>(w) - 1, z);
                        const u32 q = t.grid.at(prevC, rows[w - 1]).conOf(0);
                        if (q == kNoCon) break;
                        const Span& ns = t.grid.at(t.cell(x + static_cast<i32>(w), z), q);
                        if (ns.poly != kNoPoly || ns.obstacle != tag) break;
                        rows[w] = q;
                        ++w;
                    }
                    // Grow along +Z.
                    u32 h = 1;
                    while (z + static_cast<i32>(h) < Ti && h < maxR) {
                        bool ok = true;
                        for (u32 k = 0; k < w && ok; ++k) {
                            const i32 cx = x + static_cast<i32>(k), cz = z + static_cast<i32>(h);
                            const u32 below = rows[(h - 1) * maxR + k];
                            const u32 q = t.grid.at(t.cell(cx, cz - 1), below).conOf(1);
                            if (q == kNoCon) {
                                ok = false;
                                break;
                            }
                            const Span& ns = t.grid.at(t.cell(cx, cz), q);
                            if (ns.poly != kNoPoly || ns.obstacle != tag) {
                                ok = false;
                                break;
                            }
                            if (k > 0 && t.grid.at(t.cell(cx - 1, cz), rows[h * maxR + k - 1]).conOf(0) != q) {
                                ok = false;
                                break;
                            }
                            rows[h * maxR + k] = q;
                        }
                        if (!ok) break;
                        ++h;
                    }
                    const u32 pid = static_cast<u32>(t.polys.size());
                    Poly p;
                    p.x0 = static_cast<u16>(x);
                    p.z0 = static_cast<u16>(z);
                    p.x1 = static_cast<u16>(x + static_cast<i32>(w));
                    p.z1 = static_cast<u16>(z + static_cast<i32>(h));
                    p.obstacle = tag;
                    for (u32 r = 0; r < h; ++r) {
                        for (u32 k = 0; k < w; ++k) {
                            t.grid.at(t.cell(x + static_cast<i32>(k), z + static_cast<i32>(r)), rows[r * maxR + k]).poly =
                                pid;
                        }
                    }
                    const u32 mx = w / 2, mz = h / 2;
                    const Span& cs = t.grid.at(t.cell(x + static_cast<i32>(mx), z + static_cast<i32>(mz)), rows[mz * maxR + mx]);
                    const double cu = x + w * 0.5, cv = z + h * 0.5;
                    p.center = cellPoint(t, cu, cv, cs.floor);
                    p.up = space.up(t.face, t.baseI + cu, t.baseJ + cv, t.level);
                    const double cellSz = space.cs(t.level);
                    p.area = w * h * cellSz * cellSz;
                    t.polys.push_back(p);
                }
            }
        }
    }

    struct EdgeRec {
        u32 pa, pb;
        u8 axis; ///< 0: edge on line u = const, 1: line v = const (local cells)
        i32 line, along;
        float h;
        [[nodiscard]] bool operator<(const EdgeRec& o) const {
            if (pa != o.pa) return pa < o.pa;
            if (pb != o.pb) return pb < o.pb;
            if (axis != o.axis) return axis < o.axis;
            if (line != o.line) return line < o.line;
            return along < o.along;
        }
    };

    template <typename Emit>
    void mergeRuns(std::vector<EdgeRec>& recs, Emit&& emit) const {
        std::sort(recs.begin(), recs.end());
        for (std::size_t i = 0; i < recs.size();) {
            std::size_t j = i + 1;
            while (j < recs.size() && recs[j].pa == recs[i].pa && recs[j].pb == recs[i].pb &&
                   recs[j].axis == recs[i].axis && recs[j].line == recs[i].line &&
                   recs[j].along == recs[j - 1].along + 1) {
                ++j;
            }
            emit(recs[i], recs[j - 1]);
            i = j;
        }
    }

    [[nodiscard]] float linkCost(const DVec3& ca, const DVec3& a, const DVec3& b, const DVec3& cb) const {
        const DVec3 mid = (a + b) * 0.5;
        return static_cast<float>(distance(ca, mid) + distance(mid, cb));
    }

    void buildInternalLinks(GroundTile& t) const {
        std::vector<EdgeRec> recs;
        const i32 Ti = static_cast<i32>(t.T);
        for (i32 z = 0; z < Ti; ++z) {
            for (i32 x = 0; x < Ti; ++x) {
                const u32 c = t.cell(x, z);
                for (u32 s = 0; s < t.grid.count(c); ++s) {
                    const Span& a = t.grid.at(c, s);
                    for (int d = 0; d < 2; ++d) {
                        const u32 q = a.conOf(d);
                        if (q == kNoCon) continue;
                        const Span& b = t.grid.at(t.cell(x + kDx[d], z + kDz[d]), q);
                        if (a.poly == b.poly || a.poly == kNoPoly || b.poly == kNoPoly) continue;
                        const float h = (a.floor + b.floor) * 0.5f;
                        if (d == 0) {
                            recs.push_back({a.poly, b.poly, 0, x + 1, z, h});
                            recs.push_back({b.poly, a.poly, 0, x + 1, z, h});
                        } else {
                            recs.push_back({a.poly, b.poly, 1, z + 1, x, h});
                            recs.push_back({b.poly, a.poly, 1, z + 1, x, h});
                        }
                    }
                }
            }
        }
        std::vector<std::pair<u32, Link>> tmp;
        mergeRuns(recs, [&](const EdgeRec& first, const EdgeRec& last) {
            Link l;
            if (first.axis == 0) {
                l.a = cellPoint(t, first.line, first.along, first.h);
                l.b = cellPoint(t, first.line, last.along + 1, last.h);
            } else {
                l.a = cellPoint(t, first.along, first.line, first.h);
                l.b = cellPoint(t, last.along + 1, first.line, last.h);
            }
            l.to = FineNodeRef{t.key, first.pb};
            l.cost = linkCost(t.polys[first.pa].center, l.a, l.b, t.polys[first.pb].center);
            tmp.emplace_back(first.pa, l);
        });
        std::stable_sort(tmp.begin(), tmp.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        t.intStart.assign(t.polys.size() + 1, 0);
        t.intLinks.clear();
        t.intLinks.reserve(tmp.size());
        for (const auto& e : tmp) ++t.intStart[e.first + 1];
        for (std::size_t i = 1; i < t.intStart.size(); ++i) t.intStart[i] += t.intStart[i - 1];
        for (const auto& e : tmp) t.intLinks.push_back(e.second);
    }

    void touchNeighbor(const GroundTile& t, i32 lx, i32 lz, int dir, std::vector<TileKey>& out) const {
        u8 f2 = 0;
        i32 i2 = 0, j2 = 0;
        space.neighbor(t.level, t.face, t.baseI + lx, t.baseJ + lz, dir, f2, i2, j2);
        TileKey nk = space.tileOfCell(t.level, f2, i2, j2);
        nk.level = 0;
        for (const auto& k : out) {
            if (k.samePlace(nk)) return;
        }
        out.push_back(nk);
    }

    void buildIslands(GroundTile& t) {
        const u32 n = static_cast<u32>(t.polys.size());
        UnionFind uf(n);
        for (u32 p = 0; p < n; ++p) {
            for (u32 li = t.intStart[p]; li < t.intStart[p + 1]; ++li) {
                const u32 q = t.intLinks[li].to.node;
                if (t.polys[p].obstacle == t.polys[q].obstacle) uf.unite(p, q);
            }
        }
        std::vector<u32> rootToIsland(n, kNoPoly);
        t.islands.clear();
        std::vector<double> bestArea;
        const i32 Ti = static_cast<i32>(t.T);
        for (u32 p = 0; p < n; ++p) {
            const u32 r = uf.find(p);
            if (rootToIsland[r] == kNoPoly) {
                rootToIsland[r] = static_cast<u32>(t.islands.size());
                Island isl;
                isl.obstacle = t.polys[p].obstacle;
                isl.pos = t.polys[p].center;
                t.islands.push_back(isl);
                bestArea.push_back(-1.0);
            }
            const u32 id = rootToIsland[r];
            Poly& poly = t.polys[p];
            poly.island = id;
            Island& isl = t.islands[id];
            if (poly.area > bestArea[id]) {
                bestArea[id] = poly.area;
                isl.pos = poly.center;
            }
            const i32 mx = (poly.x0 + poly.x1) / 2, mz = (poly.z0 + poly.z1) / 2;
            if (poly.x0 == 0) touchNeighbor(t, 0, mz, 2, isl.touches);
            if (poly.x1 == Ti) touchNeighbor(t, Ti - 1, mz, 0, isl.touches);
            if (poly.z0 == 0) touchNeighbor(t, mx, 0, 3, isl.touches);
            if (poly.z1 == Ti) touchNeighbor(t, mx, Ti - 1, 1, isl.touches);
        }
    }

    /// Poly of tile t containing p (within radius), or kNoPoly.
    u32 polyAt(const GroundTile& t, const DVec3& p, double radius, DVec3* projected = nullptr) const {
        u8 f = t.face;
        double u = 0, v = 0, h = 0;
        space.toCell(p, t.level, f, u, v, h);
        const double c = space.cs(t.level);
        const i32 r = cyskalyr::ceilToInt(radius / c);
        const i32 ci = cyskalyr::floorToInt(u) - t.baseI, cj = cyskalyr::floorToInt(v) - t.baseJ;
        double best = 1e300;
        u32 bestPoly = kNoPoly;
        for (i32 dz = -r; dz <= r; ++dz) {
            for (i32 dx = -r; dx <= r; ++dx) {
                const i32 x = ci + dx, z = cj + dz;
                if (!t.inside(x, z)) continue;
                const u32 cc = t.cell(x, z);
                for (u32 s = 0; s < t.grid.count(cc); ++s) {
                    const Span& sp = t.grid.at(cc, s);
                    if (sp.poly == kNoPoly) continue;
                    const double dh = h - sp.floor;
                    if (dh < -cfg.stepHeight - 50.0 || dh > cfg.agentHeight + 50.0) continue;
                    const double du = (dx == 0 ? 0.0 : (std::abs(dx) - 0.5) * c), dv = (dz == 0 ? 0.0 : (std::abs(dz) - 0.5) * c);
                    const double d2h = du * du + dv * dv;
                    if (r > 0 && d2h > radius * radius + 1e-5) continue;
                    const double d2 = d2h + dh * dh * 0.25;
                    if (d2 < best) {
                        best = d2;
                        bestPoly = sp.poly;
                        if (projected) {
                            const double pu = std::clamp(u - t.baseI, static_cast<double>(x), x + 0.999);
                            const double pv = std::clamp(v - t.baseJ, static_cast<double>(z), z + 0.999);
                            *projected = cellPoint(t, pu, pv, sp.floor);
                        }
                    }
                }
            }
        }
        return bestPoly;
    }

    void attachOffMesh(GroundTile& t) const {
        t.offMesh.clear();
        for (u32 i = 0; i < links.size(); ++i) {
            if (!links[i]) continue;
            const OffMeshLinkDesc& l = *links[i];
            for (int end = 0; end < 2; ++end) {
                const DVec3& p = end == 0 ? l.start : l.end;
                if (!cyskalyr::contains(cyskalyr::inflated(t.bounds, l.radius), p)) continue;
                const u32 poly = polyAt(t, p, l.radius);
                if (poly != kNoPoly) t.offMesh.push_back({i + 1, poly, end == 0});
            }
        }
        // Off-mesh destinations are macro "touches" of the island.
        for (const auto& a : t.offMesh) {
            const OffMeshLinkDesc& l = *links[a.link - 1];
            if (!a.usable(l, false)) continue;
            const DVec3& other = a.isStart ? l.end : l.start;
            TileKey nk = space.tileOfCell(0, 0, 0, 0);
            {
                u8 f = 0;
                i32 i = 0, j = 0;
                double h = 0;
                space.cellOf(other, 0, f, i, j, h);
                nk = space.tileOfCell(0, f, i, j);
            }
            auto& touches = t.islands[t.polys[a.poly].island].touches;
            bool found = false;
            for (const auto& k : touches) found = found || k.samePlace(nk);
            if (!found) touches.push_back(nk);
        }
    }

    void unlinkFrom(GroundTile& t, const TileKey& other) {
        t.ext.erase(std::remove_if(t.ext.begin(), t.ext.end(), [&](const auto& e) { return e.second.to.tile == other; }),
                    t.ext.end());
    }

    void unlinkAll(GroundTile& t) {
        std::vector<TileKey> targets;
        for (const auto& e : t.ext) {
            if (std::find(targets.begin(), targets.end(), e.second.to.tile) == targets.end()) targets.push_back(e.second.to.tile);
        }
        for (const auto& k : targets) {
            if (GroundTile* o = tile(k)) unlinkFrom(*o, t.key);
        }
        t.ext.clear();
    }

    static void sortExt(GroundTile& t) {
        std::stable_sort(t.ext.begin(), t.ext.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    }

    void linkPair(GroundTile& A, GroundTile& B) {
        const i32 Ti = static_cast<i32>(A.T);
        std::vector<EdgeRec> recs; // axis field reused as direction (0..3)
        for (int dir = 0; dir < 4; ++dir) {
            for (i32 k = 0; k < Ti; ++k) {
                const i32 lx = dir == 0 ? Ti - 1 : (dir == 2 ? 0 : k);
                const i32 lz = dir == 1 ? Ti - 1 : (dir == 3 ? 0 : k);
                u8 f2 = 0;
                i32 i2 = 0, j2 = 0;
                space.neighbor(A.level, A.face, A.baseI + lx, A.baseJ + lz, dir, f2, i2, j2);
                if (space.tileOfCell(A.level, f2, i2, j2) != B.key) continue;
                const i32 bx = i2 - B.baseI, bz = j2 - B.baseJ;
                if (!B.inside(bx, bz)) continue;
                const u32 ca = A.cell(lx, lz), cb = B.cell(bx, bz);
                for (u32 s = 0; s < A.grid.count(ca); ++s) {
                    const Span& a = A.grid.at(ca, s);
                    if (a.poly == kNoPoly) continue;
                    u32 best = kNoCon;
                    double bestDh = 1e30;
                    for (u32 q = 0; q < B.grid.count(cb); ++q) {
                        const Span& b = B.grid.at(cb, q);
                        if (b.poly == kNoPoly || !spansConnect(a.floor, a.ceil, b.floor, b.ceil)) continue;
                        const double dh = cyskalyr::abs(static_cast<double>(a.floor) - b.floor);
                        if (dh < bestDh) {
                            bestDh = dh;
                            best = q;
                        }
                    }
                    if (best == kNoCon) continue;
                    const Span& b = B.grid.at(cb, best);
                    recs.push_back({a.poly, b.poly, static_cast<u8>(dir), 0, k, (a.floor + b.floor) * 0.5f});
                }
            }
        }
        mergeRuns(recs, [&](const EdgeRec& first, const EdgeRec& last) {
            const int dir = first.axis;
            const double fixed = (dir == 0 || dir == 1) ? static_cast<double>(Ti) : 0.0;
            DVec3 a, b;
            if (dir == 0 || dir == 2) {
                a = cellPoint(A, fixed, first.along, first.h);
                b = cellPoint(A, fixed, last.along + 1, last.h);
            } else {
                a = cellPoint(A, first.along, fixed, first.h);
                b = cellPoint(A, last.along + 1, fixed, last.h);
            }
            Link la;
            la.to = FineNodeRef{B.key, first.pb};
            la.a = a;
            la.b = b;
            la.cost = linkCost(A.polys[first.pa].center, a, b, B.polys[first.pb].center);
            la.flags = FineEdge_CrossTile;
            A.ext.emplace_back(first.pa, la);
            Link lb = la;
            lb.to = FineNodeRef{A.key, first.pa};
            B.ext.emplace_back(first.pb, lb);
        });
        sortExt(A);
        sortExt(B);
    }

    /// Tiles on the four sides of a tile (without allocation: crowd agents locate themselves).
    struct Sides {
        std::array<TileKey, 4> keys{};
        u32 count = 0;
        [[nodiscard]] const TileKey* begin() const { return keys.data(); }
        [[nodiscard]] const TileKey* end() const { return keys.data() + count; }
    };
    [[nodiscard]] Sides neighborKeys(const TileKey& key) const {
        Sides out;
        const i32 Ti = static_cast<i32>(space.T(key.level));
        const i32 bi = key.x * Ti, bj = key.z * Ti;
        for (int dir = 0; dir < 4; ++dir) {
            const i32 lx = dir == 0 ? Ti - 1 : (dir == 2 ? 0 : Ti / 2);
            const i32 lz = dir == 1 ? Ti - 1 : (dir == 3 ? 0 : Ti / 2);
            u8 f2 = 0;
            i32 i2 = 0, j2 = 0;
            space.neighbor(key.level, key.face, bi + lx, bj + lz, dir, f2, i2, j2);
            const TileKey nk = space.tileOfCell(key.level, f2, i2, j2);
            if (nk != key && std::find(out.begin(), out.end(), nk) == out.end()) out.keys[out.count++] = nk;
        }
        return out;
    }

    void relinkNeighbors(GroundTile& t) {
        unlinkAll(t);
        for (const TileKey& nk : neighborKeys(t.key)) {
            if (GroundTile* o = tile(nk)) {
                unlinkFrom(*o, t.key);
                linkPair(t, *o);
            }
        }
    }

    void rebuildDerived(GroundTile& t) {
        tagObstacles(t);
        buildPolys(t);
        buildInternalLinks(t);
        buildIslands(t);
        attachOffMesh(t);
    }

    // -----------------------------------------------------------------------------------------
    // Span stepping helpers (queries)
    // -----------------------------------------------------------------------------------------
    struct SpanRef {
        const GroundTile* tile = nullptr;
        i32 gi = 0, gj = 0; ///< global cell
        u8 face = 0;
        u32 span = 0; ///< index within cell
        [[nodiscard]] const Span& s() const {
            return tile->grid.at(tile->cell(gi - tile->baseI, gj - tile->baseJ), span);
        }
    };

    /// Tile holding `p`; at the finest resident level for kFinestLevel.
    const GroundTile* tileOf(const DVec3& p, u8 L) const {
        u8 f = 0;
        i32 i = 0, j = 0;
        double h = 0;
        space.cellOf(p, L == kFinestLevel ? u8{0} : L, f, i, j, h);
        TileKey k = space.tileOfCell(L == kFinestLevel ? u8{0} : L, f, i, j);
        if (L == kFinestLevel) {
            k.level = bestLevel(k);
            if (k.level == 0xFF) return nullptr;
        }
        return tile(k);
    }

    bool findSpan(u8 L, const DVec3& p, double maxBelow, double maxAbove, SpanRef& out, bool* unknown = nullptr) const {
        const GroundTile* t = tileOf(p, L);
        if (unknown) *unknown = t == nullptr;
        if (!t) return false;
        u8 f = 0;
        i32 i = 0, j = 0;
        double h = 0;
        space.cellOf(p, t->level, f, i, j, h);
        const u32 c = t->cell(i - t->baseI, j - t->baseJ);
        double best = 1e300;
        bool found = false;
        for (u32 s = 0; s < t->grid.count(c); ++s) {
            const Span& sp = t->grid.at(c, s);
            const double dh = h - sp.floor;
            if (dh < -maxBelow || dh > maxAbove) continue;
            if (cyskalyr::abs(dh) < best) {
                best = cyskalyr::abs(dh);
                out = {t, i, j, f, s};
                found = true;
            }
        }
        return found;
    }

    /// Steps from `cur` to the 4-neighbour cell in `dir` if walkable-connected.
    bool step(const SpanRef& cur, int dir, SpanRef& out) const {
        const GroundTile& t = *cur.tile;
        const i32 lx = cur.gi - t.baseI, lz = cur.gj - t.baseJ;
        const Span& a = cur.s();
        const i32 nx = lx + kDx[dir], nz = lz + kDz[dir];
        if (t.inside(nx, nz)) {
            const u32 q = a.conOf(dir);
            if (q == kNoCon) return false;
            out = {cur.tile, cur.gi + kDx[dir], cur.gj + kDz[dir], cur.face, q};
            return true;
        }
        u8 f2 = 0;
        i32 i2 = 0, j2 = 0;
        space.neighbor(t.level, t.face, cur.gi, cur.gj, dir, f2, i2, j2);
        const GroundTile* nt = tile(space.tileOfCell(t.level, f2, i2, j2));
        if (!nt) return false;
        const u32 cb = nt->cell(i2 - nt->baseI, j2 - nt->baseJ);
        u32 best = kNoCon;
        double bestDh = 1e30;
        for (u32 q = 0; q < nt->grid.count(cb); ++q) {
            const Span& b = nt->grid.at(cb, q);
            if (!spansConnect(a.floor, a.ceil, b.floor, b.ceil)) continue;
            const double dh = cyskalyr::abs(static_cast<double>(a.floor) - b.floor);
            if (dh < bestDh) {
                bestDh = dh;
                best = q;
            }
        }
        if (best == kNoCon) return false;
        out = {nt, i2, j2, f2, best};
        return true;
    }

    /// Moves from span `cur` to the cell containing p (adjacent, incl. diagonal).
    bool moveToCell(const SpanRef& cur, u8 face, i32 gi, i32 gj, SpanRef& out) const {
        if (face == cur.face && gi == cur.gi && gj == cur.gj) {
            out = cur;
            return true;
        }
        // Try all 1- and 2-step combinations.
        for (int d = 0; d < 4; ++d) {
            SpanRef a;
            if (!step(cur, d, a)) continue;
            if (a.face == face && a.gi == gi && a.gj == gj) {
                out = a;
                return true;
            }
            for (int d2 = 0; d2 < 4; ++d2) {
                if (((d2 + 2) & 3) == d) continue;
                SpanRef b;
                if (!step(a, d2, b)) continue;
                if (b.face == face && b.gi == gi && b.gj == gj) {
                    out = b;
                    return true;
                }
            }
        }
        return false;
    }

    /// findSpan, then the 8 neighbouring cells when p sits on (or just across) a cell edge.
    bool findSpanNear(u8 L, const DVec3& p, double maxBelow, double maxAbove, SpanRef& out, bool* unknown) const {
        if (findSpan(L, p, maxBelow, maxAbove, out, unknown)) return true;
        const GroundTile* here = tileOf(p, L);
        const double e = space.cs(here ? here->level : u8{0}) * 0.12;
        const DVec3 up = space.upAtWorld(p);
        const TangentFrame tf = makeTangentFrame(up, space.F);
        for (int k = 0; k < 8; ++k) {
            const double ang = k * (cyskalyr::Constants<double>::pi * 0.25);
            const DVec3 q = p + tf.right * (cyskalyr::cos(ang) * e) + tf.forward * (cyskalyr::sin(ang) * e);
            bool unk = false;
            if (findSpan(L, q, maxBelow, maxAbove, out, &unk)) {
                if (unknown) *unknown = false;
                return true;
            }
        }
        return false;
    }

    bool spanBlocked(const SpanRef& r, const INavQueryFilter* filter, ObstacleId& id) const {
        id = r.s().obstacle;
        if (id == kNoObstacle) return false;
        if (filter) return filter->obstacleBlocks(id);
        return obstacles && obstacles->blocks(id);
    }

    /// True when going from p toward b does not bring an agent closer to an obstacle. The distance to a convex shape
    /// that does not shrink at first never does, so an agent that backs out cannot cross a thin door either.
    [[nodiscard]] bool backsOut(ObstacleId id, const DVec3& p, const DVec3& b) const {
        const DVec3 d = normalizeOr(b - p, DVec3{}, 1e-300);
        return obstacles && obstacles->signedDistance(id, p + d * 0.1) >= obstacles->signedDistance(id, p) - 1e-5;
    }

    /// Walks from a to b cell by cell, at `level` where it is resident and else at the finest level that is.
    /// With `leave`, a walk that starts on the cells of an obstacle may go on over them, away from it.
    NavRaycastHit trace(const DVec3& a, const DVec3& b, const INavQueryFilter* filter, u32 maxSteps,
                        SpanRef* lastValid, DVec3* lastPos, u8 level = kFinestLevel, bool leave = false) const {
        NavRaycastHit hit;
        hit.fraction = 0.0;
        SpanRef cur;
        bool unknown = false;
        if (!findSpanNear(level, a, cfg.stepHeight + 50.0, cfg.agentHeight, cur, &unknown)) {
            hit.blocked = !unknown;
            hit.unknown = unknown;
            return hit;
        }
        ObstacleId oid = kNoObstacle;
        const bool covered = spanBlocked(cur, filter, oid);
        leave = leave && covered;
        if (leave) hit.obstacle = oid;
        if (!covered || leave) {
            if (lastValid) *lastValid = cur;
            if (lastPos) *lastPos = a;
        }
        if (covered && !(leave && backsOut(oid, a, b))) {
            hit.blocked = true;
            hit.obstacle = oid;
            return hit;
        }
        const double len = distance(a, b);
        u8 L = cur.tile->level;
        double base = 0.0; // fraction where the current level was entered
        const auto stepsLeft = [&] {
            return std::max<u32>(1u, static_cast<u32>(cyskalyr::ceilToI64(len * (1.0 - base) / (space.cs(L) * 0.45))));
        };
        u32 n = stepsLeft();
        for (u32 k = 1; k <= n; ++k) {
            if (hit.steps >= maxSteps) {
                hit.unknown = true;
                return hit;
            }
            ++hit.steps;
            const double tt = base + (1.0 - base) * (static_cast<double>(k) / n);
            const DVec3 p = lerp(a, b, tt);
            u8 f = 0;
            i32 i = 0, j = 0;
            double h = 0;
            space.cellOf(p, L, f, i, j, h);
            const TileKey place = space.tileOfCell(L, f, i, j);
            SpanRef nxt;
            if (tile(place)) {
                if (!moveToCell(cur, f, i, j, nxt)) {
                    hit.blocked = true;
                    return hit;
                }
            } else {
                // The surface goes on in a tile of another level: same height, one cell of slope at most.
                const u8 other = bestLevel(place);
                if (other == 0xFF) {
                    hit.unknown = true;
                    return hit;
                }
                u8 ff = cur.face;
                double u = 0, v = 0, hh = 0;
                space.toCell(p, L, ff, u, v, hh);
                const double reach = cfg.stepHeight + std::max(space.cs(L), space.cs(other));
                if (!findSpan(other, space.toWorld(ff, u, v, cur.s().floor, L), reach, reach, nxt)) {
                    hit.blocked = true;
                    return hit;
                }
                L = other;
                base = tt;
                n = stepsLeft();
                k = 0;
            }
            if (!spanBlocked(nxt, filter, oid)) {
                leave = false; // out of it: no way back
            } else if (!leave || !backsOut(oid, lerp(a, b, hit.fraction), b)) {
                hit.blocked = true;
                hit.obstacle = oid;
                return hit;
            }
            cur = nxt;
            hit.fraction = tt;
            if (lastValid) *lastValid = cur;
            if (lastPos) {
                double u = 0, v = 0, hh = 0;
                u8 ff = cur.face;
                space.toCell(p, L, ff, u, v, hh);
                *lastPos = space.toWorld(cur.face, u, v, cur.s().floor, L);
            }
            if (base >= 1.0) break;
        }
        hit.fraction = 1.0;
        hit.obstacle = kNoObstacle;
        return hit;
    }

    [[nodiscard]] const Link* findLink(const GroundTile& t, u32 poly, const FineNodeRef& to) const {
        for (u32 li = t.intStart[poly]; li < t.intStart[poly + 1]; ++li) {
            if (t.intLinks[li].to == to) return &t.intLinks[li];
        }
        auto range = std::equal_range(t.ext.begin(), t.ext.end(), std::pair<u32, Link>{poly, Link{}},
                                      [](const auto& x, const auto& y) { return x.first < y.first; });
        for (auto it = range.first; it != range.second; ++it) {
            if (it->second.to == to) return &it->second;
        }
        return nullptr;
    }

    /// Cost of a link beyond its length.
    static float extraCost(const OffMeshLinkDesc& l) {
        return std::max(0.0f, static_cast<float>(distance(l.start, l.end) * (l.costMultiplier - 1.0)));
    }

    /// Off-mesh hop from (t, poly) to `to` (returns link endpoints if any).
    bool findOffMesh(const GroundTile& t, u32 poly, const FineNodeRef& to, DVec3& from, DVec3& dest) const {
        for (const auto& a : t.offMesh) {
            if (a.poly != poly) continue;
            const OffMeshLinkDesc& l = *links[a.link - 1];
            if (!a.usable(l, false)) continue;
            const DVec3& other = a.isStart ? l.end : l.start;
            FineNodeRef target;
            if (!locateAt(other, l.radius, t.level, target)) continue;
            if (target == to) {
                from = a.isStart ? l.start : l.end;
                dest = other;
                return true;
            }
        }
        return false;
    }

    bool locateAt(const DVec3& p, double maxDist, u8 L, FineNodeRef& out, DVec3* projected = nullptr) const {
        u8 f = 0;
        i32 i = 0, j = 0;
        double h = 0;
        const u8 grid = L == kFinestLevel ? u8{0} : L; // tiles have the same place at every level
        space.cellOf(p, grid, f, i, j, h);
        const TileKey k = space.tileOfCell(grid, f, i, j);
        const auto resident = [&](const TileKey& place) {
            if (L != kFinestLevel) return tile(place);
            const u8 best = bestLevel(place);
            return best == 0xFF ? nullptr : tile(place.withLevel(best));
        };
        const GroundTile* t = resident(k);
        if (t) {
            const u32 poly = polyAt(*t, p, maxDist, projected);
            if (poly != kNoPoly) {
                out = {t->key, poly};
                return true;
            }
        }
        // Neighbouring tiles (point near a border).
        for (const TileKey& nk : neighborKeys(k)) {
            const GroundTile* nt = resident(nk);
            if (!nt) continue;
            const u32 poly = polyAt(*nt, p, maxDist, projected);
            if (poly != kNoPoly) {
                out = {nt->key, poly};
                return true;
            }
        }
        return false;
    }
};

// =============================================================================================
GroundNavMesh::GroundNavMesh(const INavGeometryProvider& provider, const IGravityField& gravity,
                             const GroundNavConfig& config, const DynamicObstacleSet* obstacles)
    : impl_(std::make_unique<Impl>(provider, gravity, config, obstacles)) {}

GroundNavMesh::~GroundNavMesh() = default;

const GroundNavConfig& GroundNavMesh::config() const noexcept { return impl_->cfg; }
bool GroundNavMesh::isPlanetary() const noexcept { return impl_->space.sphere; }
double GroundNavMesh::lastCutMs() const noexcept { return impl_->lastCutMs; }
const DynamicObstacleSet* GroundNavMesh::obstacles() const { return impl_->obstacles; }

u32 GroundNavMesh::addOffMeshLink(const OffMeshLinkDesc& link) {
    impl_->links.push_back(link);
    const u32 id = static_cast<u32>(impl_->links.size());
    ++impl_->revision;
    std::array<std::vector<TileKey>, 2>& places = impl_->linkPlaces.emplace_back();
    for (const int end : {0, 1}) {
        const DVec3& p = end == 0 ? link.start : link.end;
        const TangentFrame tf = makeTangentFrame(impl_->space.upAtWorld(p), impl_->space.F);
        const int n = std::max(1, static_cast<int>(cyskalyr::ceil(link.radius / tileSize(0)))); // no place is wider than a step
        for (int i = -n; i <= n; ++i) {
            for (int j = -n; j <= n; ++j) places[end].push_back(tileAt(p + tf.right * (i * link.radius / n) + tf.forward * (j * link.radius / n), 0));
        }
        sortUnique(places[end]);
        for (const TileKey& k : places[end]) impl_->tileRevisions.touched(k, impl_->revision);
    }
    // Re-attach in tiles touching either end.
    for (auto& [k, t] : impl_->tiles) {
        if (cyskalyr::contains(cyskalyr::inflated(t->bounds, link.radius), link.start) || cyskalyr::contains(cyskalyr::inflated(t->bounds, link.radius), link.end)) {
            impl_->attachOffMesh(*t);
        }
    }
    return id;
}

bool GroundNavMesh::removeOffMeshLink(u32 id) {
    if (id == 0 || id > impl_->links.size() || !impl_->links[id - 1]) return false;
    impl_->links[id - 1].reset();
    for (auto& [k, t] : impl_->tiles) {
        impl_->buildIslands(*t);
        impl_->attachOffMesh(*t);
        impl_->tileRevisions.changed(k, impl_->revision + 1);
    }
    ++impl_->revision;
    for (const std::vector<TileKey>& places : impl_->linkPlaces[id - 1]) {
        for (const TileKey& k : places) impl_->tileRevisions.touched(k, impl_->revision);
    }
    return true;
}

const OffMeshLinkDesc* GroundNavMesh::offMeshLink(u32 id) const {
    if (id == 0 || id > impl_->links.size() || !impl_->links[id - 1]) return nullptr;
    return &*impl_->links[id - 1];
}

u32 GroundNavMesh::polyCount(const TileKey& key) const {
    const GroundTile* t = impl_->tile(key);
    return t ? static_cast<u32>(t->polys.size()) : 0u;
}

TileKey GroundNavMesh::tileAt(const DVec3& p, u8 level) const {
    u8 f = 0;
    i32 i = 0, j = 0;
    double h = 0;
    impl_->space.cellOf(p, level, f, i, j, h);
    return impl_->space.tileOfCell(level, f, i, j);
}

DAabb GroundNavMesh::tileBounds(const TileKey& key) const {
    if (const GroundTile* t = impl_->tile(key)) return t->bounds;
    const u32 T = impl_->space.T(key.level);
    const double bi = key.x * static_cast<double>(T), bj = key.z * static_cast<double>(T);
    return impl_->regionBounds(key.face, bi, bj, bi + T, bj + T, key.level, impl_->space.hMin, impl_->space.hMax);
}

bool GroundNavMesh::tileInWorld(const TileKey& key) const {
    if (key.level > impl_->cfg.maxLevel) return false;
    if (impl_->space.sphere) {
        const i32 tpf = static_cast<i32>(impl_->space.tilesPerFace);
        return key.face < 6 && key.x >= 0 && key.z >= 0 && key.x < tpf && key.z < tpf;
    }
    if (key.face != 0) return false;
    const std::array<i32, 4>& r = impl_->worldRange;
    return key.x >= r[0] && key.x <= r[1] && key.z >= r[2] && key.z <= r[3];
}

void GroundNavMesh::neighborTiles(const TileKey& key, std::vector<TileKey>& out) const {
    for (const TileKey& k : impl_->neighborKeys(key)) {
        if (std::find(out.begin(), out.end(), k) == out.end()) out.push_back(k);
    }
}
double GroundNavMesh::tileSize(u8) const { return impl_->cfg.tileSize; }
u8 GroundNavMesh::maxLevel() const { return impl_->cfg.maxLevel; }
DVec3 GroundNavMesh::upAt(const DVec3& p) const { return impl_->space.upAtWorld(p); }
bool GroundNavMesh::isTileBuilt(const TileKey& key) const { return impl_->tiles.count(key) != 0; }
u8 GroundNavMesh::bestBuiltLevel(const TileKey& key) const { return impl_->bestLevel(key); }
std::size_t GroundNavMesh::builtTileCount() const { return impl_->tiles.size(); }
void GroundNavMesh::builtTiles(std::vector<TileKey>& out) const {
    for (const auto& [k, t] : impl_->tiles) out.push_back(k);
    std::sort(out.begin(), out.end());
}
u64 GroundNavMesh::revision() const { return impl_->revision; }
u64 GroundNavMesh::tileRevision(const TileKey& key) const { return impl_->tileRevisions.last(key); }
bool GroundNavMesh::changedPlacesSince(u64 sinceRevision, std::vector<TileKey>& out) const {
    std::vector<TileKey> places;
    if (!impl_->tileRevisions.since(sinceRevision, places)) return false;
    sortUnique(places);
    const std::size_t n = places.size();
    const auto changed = [&](const TileKey& k) {
        return std::binary_search(places.begin(), places.begin() + static_cast<std::ptrdiff_t>(n), k);
    };
    // A link end leads to the closest ground, which may belong to a neighbour of its place.
    const auto near = [&](const std::vector<TileKey>& ends) {
        for (const TileKey& k : ends) {
            if (changed(k)) return true;
            for (const TileKey& nk : impl_->neighborKeys(k)) {
                if (changed(nk)) return true;
            }
        }
        return false;
    };
    std::vector<TileKey> joined;
    for (std::size_t i = 0; i < impl_->links.size() && n > 0; ++i) {
        if (!impl_->links[i]) continue;
        const auto& ends = impl_->linkPlaces[i];
        if (near(ends[0])) joined.insert(joined.end(), ends[1].begin(), ends[1].end());
        if (near(ends[1])) joined.insert(joined.end(), ends[0].begin(), ends[0].end());
    }
    for (std::size_t i = 0; i < n; ++i) {
        for (const TileKey& nk : impl_->neighborKeys(places[i])) joined.push_back(nk);
    }
    places.insert(places.end(), joined.begin(), joined.end());
    sortUnique(places);
    out.insert(out.end(), places.begin(), places.end());
    return true;
}

std::unique_ptr<TileBuildData> GroundNavMesh::buildTile(const TileKey& key) const {
    CYI_SCOPE("CyVekyr.GroundNavMesh.buildTile");
    return impl_->buildStatic(key);
}

void GroundNavMesh::commitTile(std::unique_ptr<TileBuildData> data) {
    CYI_SCOPE("CyVekyr.GroundNavMesh.commitTile");

    if (!data) return;
    std::unique_ptr<GroundTile> t(static_cast<GroundTile*>(data.release()));
    const TileKey key = t->key;
    impl_->geometry.committed(*t);
    if (GroundTile* old = impl_->tile(key)) impl_->unlinkAll(*old);
    impl_->rebuildDerived(*t);
    GroundTile* raw = t.get();
    impl_->tiles[key] = std::move(t);
    impl_->relinkNeighbors(*raw);
    impl_->tileRevisions.changed(key, ++impl_->revision);
}

void GroundNavMesh::evictTile(const TileKey& key) {
    GroundTile* t = impl_->tile(key);
    if (!t) return;
    impl_->unlinkAll(*t);
    impl_->tiles.erase(key);
    impl_->geometry.evicted(key);
    impl_->tileRevisions.evicted(key, ++impl_->revision);
}

u32 GroundNavMesh::syncGeometry() {
    CYI_SCOPE("CyVekyr.GroundNavMesh.syncGeometry");

    if (!impl_->geometry.pending()) return 0;
    std::vector<DAabb> regions;
    u32 marked = 0;
    (void)impl_->geometry.sync(impl_->tiles, regions, marked);
    const std::array<i32, 4> before = impl_->worldRange;
    impl_->setWorld(impl_->provider.worldBounds());
    if (impl_->worldRange != before) {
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
u64 GroundNavMesh::staticRevision() const { return impl_->geometry.replaced(); }
void GroundNavMesh::outdatedTiles(std::vector<TileKey>& out) const {
    out.insert(out.end(), impl_->geometry.outdated().begin(), impl_->geometry.outdated().end());
}

u64 GroundNavMesh::obstacleRevisionSynced() const { return impl_->obstacleRevisionSeen; }

u32 GroundNavMesh::syncObstacles() {
    CYI_SCOPE("CyVekyr.GroundNavMesh.syncObstacles");

    if (!impl_->obstacles) return 0;
    const u64 rev = impl_->obstacles->revision();
    if (rev == impl_->obstacleRevisionSeen) return 0;
    const auto t0 = std::chrono::steady_clock::now();
    std::vector<DAabb> regions;
    impl_->obstacles->dirtyRegionsSince(impl_->obstacleRevisionSeen, regions);
    impl_->obstacleRevisionSeen = rev;
    std::vector<GroundTile*> affected;
    for (auto& [k, t] : impl_->tiles) {
        for (const auto& r : regions) {
            if (cyskalyr::overlaps(t->bounds, cyskalyr::inflated(r, impl_->cfg.agentRadius + 50.0))) {
                affected.push_back(t.get());
                break;
            }
        }
    }
    std::sort(affected.begin(), affected.end(), [](const GroundTile* a, const GroundTile* b) { return a->key < b->key; });
    for (GroundTile* t : affected) impl_->rebuildDerived(*t);
    for (GroundTile* t : affected) impl_->relinkNeighbors(*t);
    if (!affected.empty()) ++impl_->revision;
    for (const GroundTile* t : affected) impl_->tileRevisions.changed(t->key, impl_->revision);
    impl_->lastCutMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return static_cast<u32>(affected.size());
}

bool GroundNavMesh::locate(const DVec3& p, double maxDistance, NavLocation& out, u8 level) const {
    FineNodeRef ref;
    DVec3 proj = p;
    if (!impl_->locateAt(p, maxDistance, level, ref, &proj)) return false;
    out.node = ref;
    out.position = proj;
    out.normal = impl_->space.upAtWorld(proj);
    return true;
}

void GroundNavMesh::fineNeighbors(const FineNodeRef& node, std::vector<FineEdge>& out) const { fineEdges(node, false, out); }
void GroundNavMesh::fineIncoming(const FineNodeRef& node, std::vector<FineEdge>& out) const { fineEdges(node, true, out); }

bool GroundNavMesh::offMeshHop(const FineNodeRef& from, const FineNodeRef& to, DVec3& start, DVec3& end) const {
    const GroundTile* t = impl_->tile(from.tile);
    return t && from.node < t->polys.size() && impl_->findOffMesh(*t, from.node, to, start, end);
}

/// Only the off-mesh links may have a single direction: the others are the same both ways.
void GroundNavMesh::fineEdges(const FineNodeRef& node, bool incoming, std::vector<FineEdge>& out) const {
    const GroundTile* t = impl_->tile(node.tile);
    if (!t || node.node >= t->polys.size()) return;
    const u32 p = node.node;
    for (u32 li = t->intStart[p]; li < t->intStart[p + 1]; ++li) {
        const Link& l = t->intLinks[li];
        out.push_back({l.to, l.cost, t->polys[l.to.node].obstacle, l.flags});
    }
    auto range = std::equal_range(t->ext.begin(), t->ext.end(), std::pair<u32, Link>{p, Link{}},
                                  [](const auto& x, const auto& y) { return x.first < y.first; });
    for (auto it = range.first; it != range.second; ++it) {
        const Link& l = it->second;
        const GroundTile* nt = impl_->tile(l.to.tile);
        if (!nt || l.to.node >= nt->polys.size()) continue;
        out.push_back({l.to, l.cost, nt->polys[l.to.node].obstacle, l.flags});
    }
    for (const auto& a : t->offMesh) {
        if (a.poly != p) continue;
        const OffMeshLinkDesc& l = *impl_->links[a.link - 1];
        if (!a.usable(l, incoming)) continue;
        const DVec3& from = a.isStart ? l.start : l.end;
        const DVec3& other = a.isStart ? l.end : l.start;
        FineNodeRef target;
        if (!impl_->locateAt(other, l.radius, t->level, target)) continue;
        const GroundTile* nt = impl_->tile(target.tile);
        const float cost = static_cast<float>(distance(t->polys[p].center, from) + distance(from, other) * l.costMultiplier +
                                              distance(other, nt->polys[target.node].center));
        out.push_back({target, cost, nt->polys[target.node].obstacle, FineEdge_OffMesh});
    }
}

DVec3 GroundNavMesh::fineNodePosition(const FineNodeRef& node) const {
    const GroundTile* t = impl_->tile(node.tile);
    return t && node.node < t->polys.size() ? t->polys[node.node].center : DVec3{};
}

DVec3 GroundNavMesh::fineNodeNormal(const FineNodeRef& node) const {
    const GroundTile* t = impl_->tile(node.tile);
    return t && node.node < t->polys.size() ? t->polys[node.node].up : DVec3{0, 0, 1};
}

DVec3 GroundNavMesh::closestPointOnNode(const FineNodeRef& node, const DVec3& p) const {
    const GroundTile* t = impl_->tile(node.tile);
    if (!t || node.node >= t->polys.size()) return DVec3{};
    const Poly& poly = t->polys[node.node];
    u8 f = t->face;
    double u = 0, v = 0, h = 0;
    impl_->space.toCell(p, t->level, f, u, v, h);
    // A quarter of a cell inside the border: the point belongs to this polygon, not to its neighbour.
    const double lu = std::clamp(u - t->baseI, poly.x0 + 0.25, poly.x1 - 0.25);
    const double lv = std::clamp(v - t->baseJ, poly.z0 + 0.25, poly.z1 - 0.25);
    const u32 c = t->cell(cyskalyr::floorToInt(lu), cyskalyr::floorToInt(lv));
    for (u32 s = 0; s < t->grid.count(c); ++s) {
        const Span& sp = t->grid.at(c, s);
        if (sp.poly == node.node) return impl_->cellPoint(*t, lu, lv, sp.floor);
    }
    return poly.center;
}

ObstacleId GroundNavMesh::fineNodeObstacle(const FineNodeRef& node) const {
    const GroundTile* t = impl_->tile(node.tile);
    return t && node.node < t->polys.size() ? t->polys[node.node].obstacle : kNoObstacle;
}

void GroundNavMesh::fineNodesInBox(const DAabb& box, u8 level, std::vector<FineNodeRef>& out) const {
    const auto& sp = impl_->space;
    u8 face = 0xFF;
    double cu = 0, cv = 0, ch = 0;
    sp.toCell(box.center(), level, face, cu, cv, ch);
    double umin = 1e300, umax = -1e300, vmin = 1e300, vmax = -1e300, hmin = 1e300, hmax = -1e300;
    for (int c = 0; c < 8; ++c) {
        const DVec3 p{(c & 1) ? box.upper.x : box.lower.x, (c & 2) ? box.upper.y : box.lower.y, (c & 4) ? box.upper.z : box.lower.z};
        u8 f = face;
        double u = 0, v = 0, h = 0;
        sp.toCell(p, level, f, u, v, h);
        umin = std::min(umin, u);
        umax = std::max(umax, u);
        vmin = std::min(vmin, v);
        vmax = std::max(vmax, v);
        hmin = std::min(hmin, h);
        hmax = std::max(hmax, h);
    }
    const i32 T = static_cast<i32>(sp.T(level));
    const i32 tx0 = floorDiv(cyskalyr::floorToInt(umin), T), tx1 = floorDiv(cyskalyr::floorToInt(umax), T);
    const i32 tz0 = floorDiv(cyskalyr::floorToInt(vmin), T), tz1 = floorDiv(cyskalyr::floorToInt(vmax), T);
    for (i32 tz = tz0; tz <= tz1; ++tz) {
        for (i32 tx = tx0; tx <= tx1; ++tx) {
            TileKey k;
            k.x = tx;
            k.z = tz;
            k.face = face;
            k.level = level;
            const GroundTile* t = impl_->tile(k);
            if (!t) continue;
            for (u32 p = 0; p < t->polys.size(); ++p) {
                const Poly& poly = t->polys[p];
                const double px0 = t->baseI + poly.x0, px1 = t->baseI + poly.x1;
                const double pz0 = t->baseJ + poly.z0, pz1 = t->baseJ + poly.z1;
                if (px1 < umin || px0 > umax || pz1 < vmin || pz0 > vmax) continue;
                u8 f = face;
                double u = 0, v = 0, h = 0;
                sp.toCell(poly.center, level, f, u, v, h);
                if (h < hmin - impl_->cfg.agentHeight || h > hmax + impl_->cfg.agentHeight) continue;
                out.push_back({k, p});
            }
        }
    }
}

bool GroundNavMesh::smoothPath(const std::vector<FineNodeRef>& corridor, const DVec3& start, const DVec3& goal,
                               std::vector<NavWaypoint>& out, const INavQueryFilter* filter) const {
    const auto& sp = impl_->space;
    const u8 level = corridor.empty() ? kFinestLevel : corridor.front().tile.level;
    auto emit = [&](const DVec3& p, u32 flags) {
        if (!out.empty() && nearlyEqual(out.back().position, p)) {
            out.back().flags |= flags;
            return;
        }
        NavWaypoint w;
        w.position = p;
        w.normal = sp.upAtWorld(p);
        w.flags = flags;
        out.push_back(w);
    };
    // Split the corridor into funnel segments separated by off-mesh hops.
    struct Portal {
        DVec3 l, r;
    };
    std::vector<Portal> portals;
    DVec3 segStart = start;
    emit(start, Waypoint_None);
    auto runFunnel = [&](const DVec3& segGoal) {
        portals.push_back({segGoal, segGoal});
        DVec3 apex = portals[0].l, left = portals[0].l, right = portals[0].r;
        std::size_t apexIdx = 0, leftIdx = 0, rightIdx = 0;
        for (std::size_t i = 1; i < portals.size(); ++i) {
            const DVec3& L = portals[i].l;
            const DVec3& R = portals[i].r;
            const DVec3 up = sp.upAtWorld(apex);
            // Tighten right side.
            if (triArea2(up, apex, right, R) >= 0.0) {
                if (nearlyEqual(apex, right) || triArea2(up, apex, left, R) < 0.0) {
                    right = R;
                    rightIdx = i;
                } else {
                    emit(left, Waypoint_None);
                    apex = left;
                    apexIdx = leftIdx;
                    left = right = apex;
                    leftIdx = rightIdx = apexIdx;
                    i = apexIdx;
                    continue;
                }
            }
            // Tighten left side.
            if (triArea2(up, apex, left, L) <= 0.0) {
                if (nearlyEqual(apex, left) || triArea2(up, apex, right, L) > 0.0) {
                    left = L;
                    leftIdx = i;
                } else {
                    emit(right, Waypoint_None);
                    apex = right;
                    apexIdx = rightIdx;
                    left = right = apex;
                    leftIdx = rightIdx = apexIdx;
                    i = apexIdx;
                    continue;
                }
            }
        }
        emit(segGoal, Waypoint_None);
        portals.clear();
    };
    portals.push_back({segStart, segStart});
    const auto outdated = [&out] {
        out.clear();
        return false;
    };
    for (std::size_t i = 0; i + 1 < corridor.size(); ++i) {
        const GroundTile* t = impl_->tile(corridor[i].tile);
        if (!t || corridor[i].node >= t->polys.size()) return outdated();
        const Link* l = impl_->findLink(*t, corridor[i].node, corridor[i + 1]);
        if (l) {
            const DVec3 ca = t->polys[corridor[i].node].center;
            const DVec3 cb = fineNodePosition(corridor[i + 1]);
            const DVec3 up = sp.upAtWorld(ca);
            // Shrink the portal so corners stay strictly inside walkable cells (not on cell edges).
            const double plen = distance(l->a, l->b);
            const double shrink = std::min(10.0, plen * 0.25) / std::max(plen, 1e-7);
            const DVec3 pa = lerp(l->a, l->b, shrink), pb = lerp(l->b, l->a, shrink);
            // Left endpoint has the larger signed area w.r.t. the travel direction.
            if (triArea2(up, ca, cb, pa) >= triArea2(up, ca, cb, pb)) portals.push_back({pa, pb});
            else portals.push_back({pb, pa});
            continue;
        }
        DVec3 from, dest;
        if (impl_->findOffMesh(*t, corridor[i].node, corridor[i + 1], from, dest)) {
            runFunnel(from);
            out.back().flags |= Waypoint_OffMeshLink;
            portals.push_back({dest, dest});
            emit(dest, Waypoint_None);
        } else {
            return outdated();
        }
    }
    runFunnel(goal);
    out.back().flags |= Waypoint_Goal;

    // Shortcut pass: skip funnel points whenever a navmesh ray is clear. Conservative: spans tagged
    // by any obstacle never take part in a shortcut (the corridor already decided about them).
    struct AllObstaclesBlock final : INavQueryFilter {
        [[nodiscard]] bool obstacleBlocks(ObstacleId) const override { return true; }
    } conservative;
    auto clear = [&](const DVec3& a, const DVec3& b) {
        const NavRaycastHit h = impl_->trace(a, b, &conservative, 1u << 16, nullptr, nullptr, level);
        return !h.blocked && !h.unknown && h.fraction >= 1.0;
    };
    std::vector<NavWaypoint> pruned;
    pruned.push_back(out[0]);
    for (std::size_t i = 0; i + 1 < out.size();) {
        std::size_t limit = out.size() - 1;
        if (out[i].flags & Waypoint_OffMeshLink) {
            limit = i + 1;
        } else {
            for (std::size_t k = i + 1; k < out.size(); ++k) {
                if (out[k].flags & Waypoint_OffMeshLink) {
                    limit = k;
                    break;
                }
            }
        }
        std::size_t j = i + 1;
        // Bounded: at most 8 candidates per point keeps smoothing O(n).
        for (std::size_t c = std::min(limit, i + 8); c > i + 1; --c) {
            if (clear(out[i].position, out[c].position)) {
                j = c;
                break;
            }
        }
        pruned.push_back(out[j]);
        i = j;
    }
    // Densify where the straight segment leaves the surface (terrain relief, planet curvature).
    std::vector<NavWaypoint> dense;
    dense.push_back(pruned[0]);
    auto densify = [&](auto&& self, const DVec3& a, const DVec3& b, int depth) -> void {
        if (depth >= 9 || distance(a, b) < 100.0) return;
        const DVec3 m = lerp(a, b, 0.5);
        Impl::SpanRef sr;
        DVec3 snapped = m;
        const NavRaycastHit h = impl_->trace(a, m, filter, 1u << 16, &sr, &snapped, level);
        if (h.fraction < 1.0 || distance(snapped, m) < 5.0) return;
        self(self, a, snapped, depth + 1);
        NavWaypoint w;
        w.position = snapped;
        w.normal = sp.upAtWorld(snapped);
        dense.push_back(w);
        self(self, snapped, b, depth + 1);
    };
    for (std::size_t k = 1; k < pruned.size(); ++k) {
        if (!(pruned[k - 1].flags & Waypoint_OffMeshLink)) densify(densify, pruned[k - 1].position, pruned[k].position, 0);
        dense.push_back(pruned[k]);
    }
    out.swap(dense);
    // Tangent frames + nodes.
    for (std::size_t i = 0; i < out.size(); ++i) {
        const DVec3 next = i + 1 < out.size() ? out[i + 1].position : out[i].position;
        const DVec3 prev = i > 0 ? out[i - 1].position : out[i].position;
        const DVec3 dir = i + 1 < out.size() ? next - out[i].position : out[i].position - prev;
        out[i].tangentForward = normalizeOr(projectOnPlane(dir, out[i].normal), out[i].tangentForward, 1e-300);
        FineNodeRef ref;
        if (impl_->locateAt(out[i].position, 75.0, level, ref)) {
            out[i].node = ref;
            out[i].obstacle = fineNodeObstacle(ref);
        }
    }
    return true;
}

NavRaycastHit GroundNavMesh::raycast(const DVec3& a, const DVec3& b, const INavQueryFilter* filter,
                                     u32 maxSteps) const {
    return impl_->trace(a, b, filter, maxSteps, nullptr, nullptr);
}

bool GroundNavMesh::moveAlongSurface(const DVec3& from, const DVec3& to, FineNodeRef& node, DVec3& result,
                                     const INavQueryFilter* filter) const {
    Impl::SpanRef last;
    DVec3 lastPos = from;
    const NavRaycastHit h = impl_->trace(from, to, filter, 64, &last, &lastPos, kFinestLevel, true);
    if (h.fraction <= 0.0 && (h.blocked || h.unknown) && !last.tile) {
        result = from;
        return false;
    }
    DVec3 best = lastPos;
    if (h.fraction < 1.0 && last.tile) {
        // Slide: try the two cell-space axis components of the remaining motion.
        const auto& sp = impl_->space;
        u8 f = last.face;
        const u8 L = last.tile->level;
        double u0 = 0, v0 = 0, h0 = 0, u1 = 0, v1 = 0, h1 = 0;
        sp.toCell(lastPos, L, f, u0, v0, h0);
        sp.toCell(to, L, f, u1, v1, h1);
        DVec3 cand[3] = {sp.toWorld(f, u1, v0, h0, L), sp.toWorld(f, u0, v1, h0, L), lastPos};
        int count = 2;
        ObstacleId covering = kNoObstacle;
        if (impl_->spanBlocked(last, filter, covering) && impl_->obstacles) {
            // On the cells of an obstacle: also along its side, whatever its rotation.
            const auto dist = [&](const DVec3& p) { return impl_->obstacles->signedDistance(covering, p); };
            const TangentFrame tf = makeTangentFrame(sp.upAtWorld(lastPos), sp.F);
            const DVec3 away = normalizeOr(tf.right * (dist(lastPos + tf.right) - dist(lastPos - tf.right)) +
                                               tf.forward * (dist(lastPos + tf.forward) - dist(lastPos - tf.forward)),
                                           DVec3{}, 1e-9);
            const DVec3 rest = to - lastPos;
            cand[count++] = lastPos + rest - away * std::min(0.0, dot(rest, away));
        }
        double bestGain = 0.0;
        for (int k = 0; k < count; ++k) {
            const DVec3& c = cand[k];
            Impl::SpanRef l2;
            DVec3 p2 = lastPos;
            (void)impl_->trace(lastPos, c, filter, 64, &l2, &p2, kFinestLevel, true);
            const double gain = distance(lastPos, p2);
            if (gain > bestGain + 1e-7) {
                bestGain = gain;
                best = p2;
                last = l2;
            }
        }
    }
    result = best;
    if (last.tile && last.s().poly != kNoPoly) node = FineNodeRef{last.tile->key, last.s().poly};
    return true;
}

bool GroundNavMesh::sampleSurface(const DVec3& p, double maxDelta, DVec3& out, FineNodeRef* node) const {
    Impl::SpanRef r;
    if (!impl_->findSpan(kFinestLevel, p, maxDelta, maxDelta, r)) return false;
    u8 f = r.face;
    double u = 0, v = 0, h = 0;
    impl_->space.toCell(p, r.tile->level, f, u, v, h);
    out = impl_->space.toWorld(r.face, u, v, r.s().floor, r.tile->level);
    if (node && r.s().poly != kNoPoly) *node = FineNodeRef{r.tile->key, r.s().poly};
    return true;
}

bool GroundNavMesh::locateMacro(const DVec3& p, MacroNodeId& out) const {
    const TileKey place = tileAt(p, 0);
    if (!tileInWorld(place)) return false;
    const u8 L = impl_->bestLevel(place);
    if (L == 0xFF) {
        out = MacroNodeId{place, kUnknownIsland};
        return true;
    }
    const GroundTile* t = impl_->tile(place.withLevel(L));
    if (t->polys.empty()) return false;
    u32 poly = impl_->polyAt(*t, p, impl_->space.cs(L) * 4.0 + impl_->cfg.agentRadius * 2.0);
    if (poly == kNoPoly) {
        // Nearest polygon centre in the tile.
        double best = 1e300;
        for (u32 i = 0; i < t->polys.size(); ++i) {
            const double d = distance(t->polys[i].center, p);
            if (d < best) {
                best = d;
                poly = i;
            }
        }
    }
    out = MacroNodeId{t->key, t->polys[poly].island};
    return true;
}

MacroNodeId GroundNavMesh::macroNodeOf(const FineNodeRef& node) const {
    const GroundTile* t = impl_->tile(node.tile);
    if (!t || node.node >= t->polys.size()) return MacroNodeId{node.tile.withLevel(0), kUnknownIsland};
    return MacroNodeId{t->key, t->polys[node.node].island};
}

u32 GroundNavMesh::macroIslandCount(const TileKey& key) const {
    const u8 L = impl_->bestLevel(key);
    if (L == 0xFF) return 0;
    return static_cast<u32>(impl_->tile(key.withLevel(L))->islands.size());
}

bool GroundNavMesh::islandTouches(const TileKey& key, u32 island, const TileKey& neighbor) const {
    const GroundTile* t = impl_->tile(key);
    if (!t || island >= t->islands.size()) return false;
    for (const auto& k : t->islands[island].touches) {
        if (k.samePlace(neighbor)) return true;
    }
    return false;
}

MacroNodeInfo GroundNavMesh::macroNodeInfo(const MacroNodeId& node) const {
    MacroNodeInfo info;
    if (node.isUnknown()) {
        info.exists = tileInWorld(node.tile.withLevel(0));
        const u32 T = impl_->space.T(0);
        const double h = impl_->space.sphere ? 0.0 : std::clamp(0.0, impl_->space.hMin, impl_->space.hMax);
        info.position = impl_->space.toWorld(node.tile.face, (node.tile.x + 0.5) * T, (node.tile.z + 0.5) * T, h, 0);
        info.built = false;
        return info;
    }
    const GroundTile* t = impl_->tile(node.tile);
    if (!t || node.island >= t->islands.size()) return info;
    info.exists = true;
    info.built = true;
    info.level = t->level;
    info.position = t->islands[node.island].pos;
    info.obstacle = t->islands[node.island].obstacle;
    return info;
}

void GroundNavMesh::macroNeighbors(const MacroNodeId& node, std::vector<MacroEdge>& out) const { macroEdges(node, false, out); }
void GroundNavMesh::macroIncoming(const MacroNodeId& node, std::vector<MacroEdge>& out) const { macroEdges(node, true, out); }

void GroundNavMesh::macroEdges(const MacroNodeId& node, bool incoming, std::vector<MacroEdge>& out) const {
    const Impl& I = *impl_;
    const MacroNodeInfo self = macroNodeInfo(node);
    auto push = [&](const MacroNodeId& to, u8 flags, ObstacleId obstacle, float extraCost) {
        const auto known = std::find_if(out.begin(), out.end(), [&](const MacroEdge& e) { return e.to == to; });
        if (known != out.end() && (known->flags & MacroEdge_OffMesh) == 0) return;
        const MacroNodeInfo ti = macroNodeInfo(to);
        if (!ti.exists) return;
        const MacroEdge edge{to, static_cast<float>(distance(self.position, ti.position)) + extraCost, flags, obstacle};
        if (known == out.end()) {
            out.push_back(edge);
        } else if (edge.cost < known->cost || (flags & MacroEdge_OffMesh) == 0) { // on foot, or by a cheaper link
            *known = edge;
        }
    };
    const TileKey place = node.tile.withLevel(0);
    const Impl::Sides nks = I.neighborKeys(place);
    if (node.isUnknown()) {
        for (const TileKey& nk : nks) {
            if (!tileInWorld(nk)) continue;
            const u8 L = I.bestLevel(nk);
            if (L == 0xFF) {
                push(MacroNodeId{nk, kUnknownIsland}, MacroEdge_Estimated, kNoObstacle, 0.0f);
                continue;
            }
            const GroundTile* nt = I.tile(nk.withLevel(L));
            for (u32 i = 0; i < nt->islands.size(); ++i) {
                if (islandTouches(nt->key, i, place)) push(MacroNodeId{nt->key, i}, MacroEdge_Estimated, nt->islands[i].obstacle, 0.0f);
            }
        }
        // Off-mesh links that end in this unbuilt tile: the island they start from has the edge.
        for (u32 i = 0; incoming && i < I.links.size(); ++i) {
            if (!I.links[i]) continue;
            const OffMeshLinkDesc& l = *I.links[i];
            for (const bool atStart : {false, true}) {
                if (!OffAttach{i + 1, 0, atStart}.usable(l, true) || tileAt(atStart ? l.start : l.end, 0) != place) continue;
                MacroNodeId source;
                if (locateMacro(atStart ? l.end : l.start, source) && !source.isUnknown()) {
                    push(source, MacroEdge_OffMesh, macroNodeInfo(source).obstacle, I.extraCost(l));
                }
            }
        }
        return;
    }
    const GroundTile* t = I.tile(node.tile);
    if (!t) return;
    // Intra-tile (obstacle islands) + same-level cross-tile links.
    for (u32 p = 0; p < t->polys.size(); ++p) {
        if (t->polys[p].island != node.island) continue;
        for (u32 li = t->intStart[p]; li < t->intStart[p + 1]; ++li) {
            const u32 q = t->intLinks[li].to.node;
            if (t->polys[q].island != node.island) push(MacroNodeId{t->key, t->polys[q].island}, MacroEdge_None, t->polys[q].obstacle, 0.0f);
        }
    }
    for (const auto& e : t->ext) {
        if (t->polys[e.first].island != node.island) continue;
        const GroundTile* nt = I.tile(e.second.to.tile);
        if (!nt || I.bestLevel(nt->key) != nt->level) continue;
        const Poly& q = nt->polys[e.second.to.node];
        push(MacroNodeId{nt->key, q.island}, MacroEdge_None, q.obstacle, 0.0f);
    }
    // Neighbours unbuilt or built at another level: border-contact (estimated) edges.
    for (const TileKey& nk : nks) {
        if (!tileInWorld(nk)) continue;
        if (!islandTouches(t->key, node.island, nk)) continue;
        const u8 L = I.bestLevel(nk);
        if (L == 0xFF) {
            push(MacroNodeId{nk, kUnknownIsland}, MacroEdge_Estimated, kNoObstacle, 0.0f);
        } else if (L != t->level) {
            const GroundTile* nt = I.tile(nk.withLevel(L));
            for (u32 i = 0; i < nt->islands.size(); ++i) {
                if (islandTouches(nt->key, i, place)) push(MacroNodeId{nt->key, i}, MacroEdge_Estimated, nt->islands[i].obstacle, 0.0f);
            }
        }
    }
    // Off-mesh links.
    for (const auto& a : t->offMesh) {
        if (t->polys[a.poly].island != node.island) continue;
        const OffMeshLinkDesc& l = *I.links[a.link - 1];
        if (!a.usable(l, incoming)) continue;
        const DVec3& other = a.isStart ? l.end : l.start;
        MacroNodeId target;
        if (!locateMacro(other, target) || target == node) continue;
        push(target, MacroEdge_OffMesh, kNoObstacle, I.extraCost(l));
    }
}

MemoryCellKey GroundNavMesh::memoryCellAt(const DVec3& p) const {
    u8 f = 0;
    i32 i = 0, j = 0;
    double h = 0;
    impl_->space.cellOf(p, 0, f, i, j, h);
    const TileKey k = impl_->space.tileOfCell(0, f, i, j);
    const i32 T = static_cast<i32>(impl_->space.T(0));
    const i32 lx = i - k.x * T, lz = j - k.z * T;
    MemoryCellKey m;
    m.tile = k;
    m.sub = static_cast<u8>((lx * 4 / T) + 4 * (lz * 4 / T));
    return m;
}

DAabb GroundNavMesh::memoryCellBounds(const MemoryCellKey& cell) const {
    const u32 T = impl_->space.T(0);
    const double q = T / 4.0;
    const double u0 = cell.tile.x * static_cast<double>(T) + (cell.sub % 4) * q;
    const double v0 = cell.tile.z * static_cast<double>(T) + (cell.sub / 4) * q;
    double hlo = impl_->space.hMin, hhi = impl_->space.hMax;
    if (const GroundTile* t = impl_->tile(cell.tile)) {
        u8 f = t->face;
        double u = 0, v = 0;
        impl_->space.toCell(t->bounds.lower, 0, f, u, v, hlo);
        impl_->space.toCell(t->bounds.upper, 0, f, u, v, hhi);
        if (hlo > hhi) std::swap(hlo, hhi);
    }
    return impl_->regionBounds(cell.tile.face, u0, v0, u0 + q, v0 + q, 0, hlo, hhi);
}

DVec3 GroundNavMesh::memoryCellCenter(const MemoryCellKey& cell, const DVec3& hint) const {
    const u32 T = impl_->space.T(0);
    const double q = T / 4.0;
    const double u = cell.tile.x * static_cast<double>(T) + (cell.sub % 4 + 0.5) * q;
    const double v = cell.tile.z * static_cast<double>(T) + (cell.sub / 4 + 0.5) * q;
    u8 f = cell.tile.face;
    double hu = 0, hv = 0, h = 0;
    impl_->space.toCell(hint, 0, f, hu, hv, h);
    return impl_->space.toWorld(cell.tile.face, u, v, h, 0);
}

void GroundNavMesh::memoryCellNeighbors(const MemoryCellKey& cell, std::vector<MemoryCellKey>& out) const {
    const auto& sp = impl_->space;
    const i32 T = static_cast<i32>(sp.T(0));
    const i32 q = T / 4;
    const i32 ci = cell.tile.x * T + (cell.sub % 4) * q + q / 2;
    const i32 cj = cell.tile.z * T + (cell.sub / 4) * q + q / 2;
    for (int d = 0; d < 4; ++d) {
        u8 f = cell.tile.face;
        i32 i = ci, j = cj;
        for (i32 s = 0; s < q; ++s) {
            u8 f2 = 0;
            i32 i2 = 0, j2 = 0;
            sp.neighbor(0, f, i, j, d, f2, i2, j2);
            f = f2;
            i = i2;
            j = j2;
        }
        const TileKey k = sp.tileOfCell(0, f, i, j);
        if (!tileInWorld(k)) continue;
        MemoryCellKey m;
        m.tile = k;
        const i32 lx = i - k.x * T, lz = j - k.z * T;
        m.sub = static_cast<u8>((lx * 4 / T) + 4 * (lz * 4 / T));
        out.push_back(m);
    }
}

void GroundNavMesh::debugDraw(IDebugDraw& draw, u32 flags) const {
    std::vector<TileKey> keys;
    builtTiles(keys);
    for (const TileKey& k : keys) {
        const GroundTile& t = *impl_->tile(k);
        if (flags & DebugDraw_GroundTiles) draw.box(t.bounds, debugColor(80, 80, 200, 128));
        if (!(flags & (DebugDraw_GroundPolys | DebugDraw_Obstacles))) continue;
        for (const Poly& p : t.polys) {
            if (!(flags & DebugDraw_GroundPolys) && p.obstacle == kNoObstacle) continue;
            const double h = 5.0; // cm above the polygons (debug draw)
            u8 f = t.face;
            double u = 0, v = 0, hh = 0;
            impl_->space.toCell(p.center, t.level, f, u, v, hh);
            const DVec3 a = impl_->cellPoint(t, p.x0, p.z0, hh + h), b = impl_->cellPoint(t, p.x1, p.z0, hh + h);
            const DVec3 c = impl_->cellPoint(t, p.x1, p.z1, hh + h), d = impl_->cellPoint(t, p.x0, p.z1, hh + h);
            const u32 col = p.obstacle != kNoObstacle ? debugColor(220, 60, 60) : debugColor(60, 200, 120);
            draw.line(a, b, col);
            draw.line(b, c, col);
            draw.line(c, d, col);
            draw.line(d, a, col);
        }
    }
}

} // namespace cyvekyr
