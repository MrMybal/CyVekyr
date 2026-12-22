// Mass-crowd simulator (see CrowdSimulator.h).
#include <CyInsightLib/Macros.hpp>

#include "cyvekyr/crowd/CrowdSimulator.h"

#include "cyvekyr/core/Hash.h"
#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/SurfaceNavGraph.h"
#include "cyvekyr/domains/VolumetricSvo.h"
#include "simd/SimdKernels.h"

#include <cyskalyr/core/Math.h>
#include <algorithm>
#include <chrono>
#include <vector>

using cysokl::u8;
using cysokl::u32;
using cysokl::u64;
using cysokl::i32;
using cyskalyr::Vec2;
using cyskalyr::Vec3;
using cyskalyr::DAabb;
using cyskalyr::DVec3;

namespace cyvekyr {

namespace {
CYI_COUNTER_DEFINE(activeAgents, "CyVekyr.Crowd.active", "agents");
CYI_COUNTER_DEFINE(reachedAgents, "CyVekyr.Crowd.reached", "agents");

constexpr u32 kCheckPeriod = 16;     // frames between two checks of a far agent against the navmesh
constexpr float kStuckSeconds = 2.0f; // without progress before AgentFlag_Stuck

struct Scratch {
    AlignedArray<float> buf[13];
    OrcaLine lines[kMaxOrcaNeighbors];
    OrcaLine projLines[kMaxOrcaNeighbors];
    OrcaPlane planes[kMaxOrcaNeighbors];
    OrcaPlane projPlanes[kMaxOrcaNeighbors];
    u32 nIdx[kMaxOrcaNeighbors];
    float nDist[kMaxOrcaNeighbors];
    Scratch() {
        for (auto& b : buf) {
            b.reserve(simd::padCount(kMaxOrcaNeighbors));
            (void)b.resize(simd::padCount(kMaxOrcaNeighbors));
        }
    }
};

inline void tangentBasis(const Vec3& up, Vec3& e1, Vec3& e2) {
    const Vec3 ref = cyskalyr::abs(up.y) < 0.9f ? Vec3{0.0f, 1.0f, 0.0f} : Vec3{1.0f, 0.0f, 0.0f};
    e1 = normalizeOr(cross(up, ref), Vec3{1.0f, 0.0f, 0.0f}, 1e-12f);
    e2 = cross(up, e1);
}

/// Closer than this (squared, cm2), two agents stand on the same point: no way leads from one to the other.
constexpr float kSamePoint = 1e-6f;

/// The way from agent i to agent j then: a direction drawn from both numbers, the opposite one for j. Around the axis
/// `up`, or anywhere without one.
Vec3 drawnWay(u32 i, u32 j, const Vec3* up) {
    const u64 h = mix64((static_cast<u64>(std::min(i, j)) << 32) | std::max(i, j));
    const double angle = static_cast<double>(h & 0xFFFFFFFFull) * (cyskalyr::Constants<double>::pi / 2147483648.0);
    const double z = up ? 0.0 : static_cast<double>(h >> 32) / 2147483648.0 - 1.0;
    const double r = cyskalyr::sqrt(std::max(0.0, 1.0 - z * z)) * (i < j ? 1.0 : -1.0);
    const float x = static_cast<float>(r * cyskalyr::cos(angle)), y = static_cast<float>(r * cyskalyr::sin(angle));
    if (!up) return {x, y, static_cast<float>(i < j ? z : -z)};
    Vec3 e1, e2;
    tangentBasis(*up, e1, e2);
    return e1 * x + e2 * y;
}

} // namespace

struct CrowdSimulator::Impl {
    CrowdConfig cfg;
    IJobSystem* jobs = nullptr;
    SimdLevel simd = SimdLevel::Scalar;
    const GroundNavMesh* ground = nullptr;
    bool planetary = false; ///< the up axis of the ground depends on the position
    const SurfaceNavGraph* surface = nullptr;
    const VolumetricSvo* svo = nullptr;
    FlowFieldManager* flows = nullptr;
    AgentStorage a;
    SpatialGrid grid;
    std::vector<std::unique_ptr<Scratch>> scratch;
    DVec3 viewers[16];
    u32 viewerCount = 0;
    CrowdStats stats;
    u32 frame = 0;
    /// The nodes of the agents are valid up to this revision of their domain, and compared with the obstacles up to
    /// that change.
    struct Seen {
        u64 revision = 0, change = 0;
    };
    Seen groundSeen, svoSeen;
    std::vector<DAabb> changedRegions;

    [[nodiscard]] DVec3 world(u32 i) const {
        return cfg.origin + DVec3{a.px[i], a.py[i], a.pz[i]};
    }
    void setLocal(u32 i, const DVec3& w) {
        const DVec3 l = w - cfg.origin;
        a.px[i] = static_cast<float>(l.x);
        a.py[i] = static_cast<float>(l.y);
        a.pz[i] = static_cast<float>(l.z);
    }

    /// Last position of the agent that was checked on the navmesh.
    [[nodiscard]] DVec3 checked(u32 i) const { return cfg.origin + DVec3{a.cx[i], a.cy[i], a.cz[i]}; }
    void setChecked(u32 i) {
        a.cx[i] = a.px[i];
        a.cy[i] = a.py[i];
        a.cz[i] = a.pz[i];
    }
    void setVelocity(u32 i, const DVec3& v) {
        a.vx[i] = static_cast<float>(v.x);
        a.vy[i] = static_cast<float>(v.y);
        a.vz[i] = static_cast<float>(v.z);
    }
    void clearHeld(u32 i) {
        a.held[i] = 0.0f;
        a.flags[i] &= static_cast<u8>(~AgentFlag_Stuck);
    }
    void addHeld(u32 i, float seconds) {
        a.held[i] = std::min(a.held[i] + seconds, 1.0e6f);
        if (a.held[i] >= kStuckSeconds) a.flags[i] |= AgentFlag_Stuck;
    }

    /// The up axis turns with the position on a planet. The axis given at creation is kept without a ground domain.
    void updateUp(u32 i, const DVec3& w) {
        if (!ground) return;
        const Vec3 up = Vec3(ground->upAt(w));
        a.ux[i] = up.x;
        a.uy[i] = up.y;
        a.uz[i] = up.z;
    }

    /// K nearest neighbours of the same domain (canonical order: distance, then index).
    u32 gatherNeighbors(u32 i, Scratch& s) const {
        const u32 K = std::min(cfg.maxNeighbors, kMaxOrcaNeighbors);
        const float r2 = cfg.neighborRadius * cfg.neighborRadius;
        const float inv = grid.invCellSize();
        const i32 cx = SpatialGrid::cellCoord(a.px[i], inv), cy = SpatialGrid::cellCoord(a.py[i], inv),
                  cz = SpatialGrid::cellCoord(a.pz[i], inv);
        u32 visited[27];
        u32 nv = 0, n = 0;
        const u8 dom = a.domain[i];
        for (i32 dz = -1; dz <= 1; ++dz) {
            for (i32 dy = -1; dy <= 1; ++dy) {
                for (i32 dx = -1; dx <= 1; ++dx) {
                    const u32 b = grid.bucket(cx + dx, cy + dy, cz + dz);
                    bool seen = false;
                    for (u32 k = 0; k < nv; ++k) seen = seen || visited[k] == b;
                    if (seen) continue;
                    visited[nv++] = b;
                    for (u32 slot = grid.cellBegin(b); slot < grid.cellEnd(b); ++slot) {
                        const u32 j = grid.sortedAgent(slot);
                        if (j == i || a.domain[j] != dom) continue;
                        const float ddx = a.px[j] - a.px[i], ddy = a.py[j] - a.py[i], ddz = a.pz[j] - a.pz[i];
                        const float d2 = (ddx * ddx + ddy * ddy) + ddz * ddz;
                        if (d2 >= r2) continue;
                        // Insertion into the sorted K-best list.
                        u32 pos = n;
                        while (pos > 0 && (s.nDist[pos - 1] > d2 || (s.nDist[pos - 1] == d2 && s.nIdx[pos - 1] > j))) --pos;
                        if (pos >= K) continue;
                        const u32 last = std::min(n, K - 1);
                        for (u32 q = last; q > pos; --q) {
                            s.nDist[q] = s.nDist[q - 1];
                            s.nIdx[q] = s.nIdx[q - 1];
                        }
                        s.nDist[pos] = d2;
                        s.nIdx[pos] = j;
                        if (n < K) ++n;
                    }
                }
            }
        }
        return n;
    }

    void computeVelocity(u32 i, float dt, Scratch& s) {
        if (!a.active(i)) return;
        a.nvx[i] = a.vx[i];
        a.nvy[i] = a.vy[i];
        a.nvz[i] = a.vz[i];
        if ((a.flags[i] & AgentFlag_OnLink) != 0) return; // integrate() leads it to the landing point
        // Analytical LOD: pure pos += v * dt; the field direction is refreshed 1 frame in 8.
        if (a.lod[i] == static_cast<u8>(AgentLodLevel::Lod3_Analytical) && ((frame + i) & 7u) != 0) return;
        const DVec3 pw = world(i);
        DVec3 dir{};
        double remaining = 0.0;
        const bool leaving = (a.flags[i] & AgentFlag_Leaving) != 0;
        const FlowField* f = (!leaving && flows && a.flowField[i] != kNoFlowField) ? flows->get(a.flowField[i]) : nullptr;
        if (f) {
            bool missing = false;
            f->direction(pw, a.node[i], dir, missing);
            if (missing && a.node[i].valid()) flows->requestTile(a.flowField[i], a.node[i].tile);
            DVec3 leave, land;
            if (f->linkAt(a.node[i], leave, land)) {
                // Within reach of the link: the agent's radius, and its steps until the next look at the field.
                const bool analytical = a.lod[i] == static_cast<u8>(AgentLodLevel::Lod3_Analytical);
                if (distance(pw, leave) <= a.radius[i] + a.maxSpeed[i] * dt * (analytical ? 8.0f : 1.0f)) {
                    a.flags[i] |= AgentFlag_OnLink;
                    const DVec3 l = land - cfg.origin;
                    a.lx[i] = static_cast<float>(l.x);
                    a.ly[i] = static_cast<float>(l.y);
                    a.lz[i] = static_cast<float>(l.z);
                    return;
                }
            }
            remaining = distance(pw, f->goal());
        } else if (leaving) {
            dir = normalizeOr(cfg.origin + DVec3{a.lx[i], a.ly[i], a.lz[i]} - pw, DVec3{}, 1e-300);
            remaining = 1e300; // this is not the goal
        } else {
            const DVec3 t = cfg.origin + DVec3{a.tx[i], a.ty[i], a.tz[i]};
            dir = normalizeOr(t - pw, DVec3{}, 1e-300);
            remaining = distance(pw, t);
        }
        const Vec3 up{a.ux[i], a.uy[i], a.uz[i]};
        Vec3 d = Vec3(dir);
        const LocomotionDomain dom = static_cast<LocomotionDomain>(a.domain[i]);
        if (dom != LocomotionDomain::Volumetric3D) d = normalizeOr(d - up * dot(d, up), Vec3{}, 1e-12f);
        float speed = a.maxSpeed[i];
        if (remaining < cfg.arriveRadius) {
            speed = 0.0f;
            a.flags[i] |= AgentFlag_ReachedGoal;
        } else if (remaining < cfg.arriveRadius * 4.0) {
            speed *= static_cast<float>(remaining / (cfg.arriveRadius * 4.0));
        }
        const Vec3 pref = d * speed;
        const AgentLodLevel lod = static_cast<AgentLodLevel>(a.lod[i]);
        if (lod == AgentLodLevel::Lod3_Analytical) {
            a.nvx[i] = pref.x;
            a.nvy[i] = pref.y;
            a.nvz[i] = pref.z;
            return;
        }
        if (!lodDue(lod, i, frame, cfg.lod)) return;
        const u32 n = gatherNeighbors(i, s);
        Vec3 nv = pref;
        const bool flying = dom == LocomotionDomain::Volumetric3D;
        // From the agent to its neighbour k, never zero.
        const auto wayTo = [&](u32 k) {
            const u32 j = s.nIdx[k];
            if (s.nDist[k] < kSamePoint) return drawnWay(i, j, flying ? nullptr : &up) * 0.01f;
            return Vec3{a.px[j] - a.px[i], a.py[j] - a.py[i], a.pz[j] - a.pz[i]};
        };
        if (lod == AgentLodLevel::Lod2_Far) {
            // Simplified separation (no linear program).
            Vec3 push{};
            for (u32 k = 0; k < std::min(n, 4u); ++k) {
                const u32 j = s.nIdx[k];
                const Vec3 rel = wayTo(k);
                const float dist = s.nDist[k] < kSamePoint ? 0.01f : cyskalyr::sqrt(s.nDist[k]);
                const float overlap = a.radius[i] + a.radius[j] + 20.0f - dist;
                if (overlap > 0.0f) push = push - rel * (2.0f * overlap / dist);
            }
            if (!flying) push = push - up * dot(push, up);
            nv = pref + push;
            const float l = length(nv);
            if (l > a.maxSpeed[i]) nv = nv * (a.maxSpeed[i] / l);
        } else if (n > 0) {
            OrcaNeighborBatch b;
            b.relPosX = s.buf[0].data();
            b.relPosY = s.buf[1].data();
            b.relPosZ = s.buf[2].data();
            b.relVelX = s.buf[3].data();
            b.relVelY = s.buf[4].data();
            b.relVelZ = s.buf[5].data();
            b.combinedRadius = s.buf[6].data();
            for (int k = 0; k < 6; ++k) b.outA[k] = s.buf[7 + k].data();
            b.count = n;
            const Vec3 vi{a.vx[i], a.vy[i], a.vz[i]};
            const u32 padded = simd::padCount(n);
            if (flying) {
                for (u32 k = 0; k < padded; ++k) {
                    if (k < n) {
                        const u32 j = s.nIdx[k];
                        const Vec3 rp = wayTo(k);
                        b.relPosX[k] = rp.x;
                        b.relPosY[k] = rp.y;
                        b.relPosZ[k] = rp.z;
                        b.relVelX[k] = vi.x - a.vx[j];
                        b.relVelY[k] = vi.y - a.vy[j];
                        b.relVelZ[k] = vi.z - a.vz[j];
                        b.combinedRadius[k] = a.radius[i] + a.radius[j];
                    } else {
                        b.relPosX[k] = 100000.0f;
                        b.relPosY[k] = b.relPosZ[k] = b.relVelX[k] = b.relVelY[k] = b.relVelZ[k] = 0.0f;
                        b.combinedRadius[k] = 100.0f;
                    }
                }
                buildOrcaPlanes(simd, b, vi, cfg.timeHorizon, dt, s.planes);
                nv = solveOrca3D(s.planes, n, a.maxSpeed[i], pref, s.projPlanes);
            } else {
                Vec3 e1, e2;
                tangentBasis(up, e1, e2);
                for (u32 k = 0; k < padded; ++k) {
                    if (k < n) {
                        const u32 j = s.nIdx[k];
                        const Vec3 rp = wayTo(k);
                        const Vec3 rv{vi.x - a.vx[j], vi.y - a.vy[j], vi.z - a.vz[j]};
                        b.relPosX[k] = dot(rp, e1);
                        b.relPosY[k] = dot(rp, e2);
                        b.relVelX[k] = dot(rv, e1);
                        b.relVelY[k] = dot(rv, e2);
                        b.combinedRadius[k] = a.radius[i] + a.radius[j];
                    } else {
                        b.relPosX[k] = 100000.0f;
                        b.relPosY[k] = b.relVelX[k] = b.relVelY[k] = 0.0f;
                        b.combinedRadius[k] = 100.0f;
                    }
                }
                const Vec2 v2{dot(vi, e1), dot(vi, e2)};
                buildOrcaLines(simd, b, v2, cfg.timeHorizon, dt, s.lines);
                const Vec2 r = solveOrca2D(s.lines, n, a.maxSpeed[i], Vec2{dot(pref, e1), dot(pref, e2)}, s.projLines);
                nv = e1 * r.x + e2 * r.y;
            }
        }
        a.nvx[i] = nv.x;
        a.nvy[i] = nv.y;
        a.nvz[i] = nv.z;
    }

    /// Next position of an agent on an off-mesh link: at full speed, straight to the landing point.
    DVec3 crossLink(u32 i, const DVec3& from, float dt) {
        const DVec3 end = cfg.origin + DVec3{a.lx[i], a.ly[i], a.lz[i]};
        const double left = distance(from, end), step = static_cast<double>(a.maxSpeed[i]) * dt;
        if (left > step) return from + (end - from) * (step / left);
        a.flags[i] &= static_cast<u8>(~AgentFlag_OnLink);
        DVec3 snapped;
        FineNodeRef nd;
        a.node[i] = ground && ground->sampleSurface(end, 200.0, snapped, &nd) ? nd : FineNodeRef{};
        return end;
    }

    /// Walkable point for an agent that is off the navmesh: the floor under or over it, else the closest one
    /// around it (8 m), else any floor on its vertical (far agents do not know the height of unbuilt tiles).
    bool settle(const DVec3& p, DVec3& out, FineNodeRef& nd) const {
        if (ground->bestBuiltLevel(ground->tileAt(p, 0)) == 0xFF) return false;
        if (ground->sampleSurface(p, 200.0, out, &nd)) return true;
        for (const double reach : {200.0, 400.0, 800.0}) {
            NavLocation loc;
            if (!ground->locate(p, reach, loc)) continue;
            out = loc.position;
            nd = loc.node;
            return true;
        }
        return ground->sampleSurface(p, 5000.0, out, &nd);
    }

    enum class Walk { Moved, Settled, Lost };

    /// Walks from the last checked position to `to`, sliding along walls, holes and obstacles.
    Walk walk(u32 i, const DVec3& to, bool far, DVec3& result) {
        const DVec3 base = checked(i);
        if (far && ground->bestBuiltLevel(ground->tileAt(to, 0)) == 0xFF) { // nothing to check against
            a.node[i] = FineNodeRef{};
            result = to;
            return Walk::Moved;
        }
        FineNodeRef nd = a.node[i];
        if (ground->moveAlongSurface(base, to, nd, result)) {
            a.node[i] = nd;
            return Walk::Moved;
        }
        result = base;
        if (!far && (frame + i) % kCheckPeriod != 0) return Walk::Lost;
        const bool found = settle(far ? to : base, result, nd);
        a.node[i] = found ? nd : FineNodeRef{};
        return found ? Walk::Settled : Walk::Lost;
    }

    void integrateGround(u32 i, float dt, const DVec3& v, const DVec3& from, const DVec3& to) {
        // Far agents go straight on and are checked now and then, over the whole way since the last check: they meet
        // the same walls and holes as the near ones. An agent that comes near is checked at once.
        const bool far = a.lod[i] == static_cast<u8>(AgentLodLevel::Lod3_Analytical);
        const DVec3 base = checked(i);
        const double longest = 20.0 * ground->config().cellSize;
        if (far && (frame + i) % kCheckPeriod != 0 && lengthSquared(to - base) < longest * longest) {
            setLocal(i, to);
            setVelocity(i, v);
            return;
        }
        const bool late = far || a.cx[i] != a.px[i] || a.cy[i] != a.py[i] || a.cz[i] != a.pz[i];
        DVec3 result;
        const Walk done = walk(i, to, far, result);
        setLocal(i, result);
        setChecked(i);
        endLeaving(*ground, i);
        const double speed2 = lengthSquared(v), asked2 = lengthSquared(to - base), moved2 = lengthSquared(result - base);
        const double perSecond = asked2 > 0.0 ? cyskalyr::sqrt(speed2 / asked2) : 0.0; // 1 / time since the last check
        if (done != Walk::Moved) setVelocity(i, DVec3{});
        else if (late) setVelocity(i, (result - base) * perSecond);
        else setVelocity(i, (result - from) * (dt > 0.0f ? 1.0 / dt : 0.0));
        const double slow = 0.05 * a.maxSpeed[i];
        if (done == Walk::Lost || (done == Walk::Moved && speed2 > slow * slow && moved2 < 0.01 * asked2)) {
            addHeld(i, late && perSecond > 0.0 ? static_cast<float>(1.0 / perSecond) : dt);
        } else {
            clearHeld(i);
        }
    }

    void integrate(u32 i, float dt) {
        if (!a.active(i)) return;
        const LocomotionDomain dom = static_cast<LocomotionDomain>(a.domain[i]);
        const DVec3 v{a.nvx[i], a.nvy[i], a.nvz[i]};
        const DVec3 from = world(i);
        const DVec3 to = from + v * static_cast<double>(dt);
        if (dom == LocomotionDomain::Ground && ground && (a.flags[i] & AgentFlag_OnLink) == 0) {
            integrateGround(i, dt, v, from, to);
            if (planetary) updateUp(i, world(i));
            return;
        }
        DVec3 result = to;
        if ((a.flags[i] & AgentFlag_OnLink) != 0) {
            result = crossLink(i, from, dt);
            clearHeld(i);
        } else if (dom == LocomotionDomain::Volumetric3D && svo) {
            // An agent caught in a blocked leaf (its tile was rebuilt) may fly out of it.
            if (svo->isBlocked(to) && !svo->isBlocked(from)) result = from;
            FineNodeRef nd;
            if (svo->leafAt(result, nd)) a.node[i] = nd;
            endLeaving(*svo, i);
            if (result == from && lengthSquared(v) > 0.0025 * a.maxSpeed[i] * a.maxSpeed[i]) addHeld(i, dt);
            else clearHeld(i);
        }
        setLocal(i, result);
        setChecked(i);
        if (dom == LocomotionDomain::Ground && planetary) updateUp(i, result);
        setVelocity(i, (result - from) * (dt > 0.0f ? 1.0 / dt : 0.0));
    }

    [[nodiscard]] static bool covered(const INavDomain& d, const FineNodeRef& node) {
        const ObstacleId id = node.valid() ? d.fineNodeObstacle(node) : kNoObstacle;
        return id != kNoObstacle && d.obstacleBlocks(id, nullptr);
    }

    /// An agent that an obstacle covers goes to the closest free place on its side of it, before anything else.
    void leadOut(const INavDomain& d, u32 i) {
        a.flags[i] &= static_cast<u8>(~AgentFlag_Leaving);
        if (!covered(d, a.node[i])) return;
        const DVec3 p = checked(i);
        NavLocation free;
        if (!d.locateFree(p, 200.0, nullptr, free)) return;
        // A little further than the edge of the free place, to be in it for sure.
        const DVec3 l = free.position + normalizeOr(free.position - p, DVec3{}, 1e-300) * 30.0 - cfg.origin;
        a.lx[i] = static_cast<float>(l.x);
        a.ly[i] = static_cast<float>(l.y);
        a.lz[i] = static_cast<float>(l.z);
        a.flags[i] |= AgentFlag_Leaving;
    }
    void endLeaving(const INavDomain& d, u32 i) {
        if ((a.flags[i] & AgentFlag_Leaving) != 0 && !covered(d, a.node[i])) a.flags[i] &= static_cast<u8>(~AgentFlag_Leaving);
    }

    /// Node ids are void once their tile was rebuilt, re-cut or evicted: finds the node of these agents again.
    /// Leads out those that an obstacle covers since the last call.
    template <class Locate>
    void refreshNodes(const INavDomain& d, Seen& seen, const Locate& locate) {
        const u64 now = d.revision();
        const DynamicObstacleSet* set = d.obstacles();
        const u64 change = set ? set->changeRevision() : 0;
        if (now == seen.revision && change == seen.change) return;
        changedRegions.clear();
        const bool anywhere = set && change != seen.change && !set->changedRegionsSince(seen.change, changedRegions);
        for (DAabb& r : changedRegions) r = cyskalyr::inflated(r, 300.0); // more than the clearance around an obstacle
        const u8 kind = static_cast<u8>(d.kind());
        for (u32 i = 0; i < a.count; ++i) {
            if (!a.active(i) || a.domain[i] != kind) continue;
            const bool rebuilt = !a.node[i].valid() || d.tileRevision(a.node[i].tile) > seen.revision;
            bool near = rebuilt || anywhere;
            for (std::size_t k = 0; k < changedRegions.size() && !near; ++k) near = cyskalyr::contains(changedRegions[k], checked(i));
            if (rebuilt && now != seen.revision) {
                FineNodeRef nd;
                a.node[i] = locate(checked(i), nd) ? nd : FineNodeRef{};
            }
            if (near && (a.flags[i] & AgentFlag_OnLink) == 0) leadOut(d, i);
        }
        seen = {now, change};
    }

    void updateLod(u32 i) {
        if (!a.active(i)) return;
        if (viewerCount == 0) {
            a.lod[i] = static_cast<u8>(AgentLodLevel::Lod0_Near);
            return;
        }
        const DVec3 p = world(i);
        double best = 1e300;
        for (u32 k = 0; k < viewerCount; ++k) best = std::min(best, distance(p, viewers[k]));
        a.lod[i] = static_cast<u8>(classifyLod(static_cast<float>(best), static_cast<AgentLodLevel>(a.lod[i]), cfg.lod));
    }
};

CrowdSimulator::CrowdSimulator(const CrowdConfig& config, IJobSystem* jobs) : impl_(std::make_unique<Impl>()) {
    impl_->cfg = config;
    impl_->cfg.maxNeighbors = std::min(config.maxNeighbors, kMaxOrcaNeighbors);
    impl_->a.reserve(config.capacity);
    impl_->grid.reserve(std::max(1u, config.capacity));
    setSimdLevel(config.simd);
    setJobSystem(jobs);
}

CrowdSimulator::~CrowdSimulator() = default;

void CrowdSimulator::setGround(const GroundNavMesh* g) noexcept {
    impl_->ground = g;
    impl_->planetary = g && g->isPlanetary();
    impl_->groundSeen = {};
}
void CrowdSimulator::setSurface(const SurfaceNavGraph* s) noexcept { impl_->surface = s; }
void CrowdSimulator::setVolumetric(const VolumetricSvo* s) noexcept {
    impl_->svo = s;
    impl_->svoSeen = {};
}
void CrowdSimulator::setFlowFields(FlowFieldManager* f) noexcept { impl_->flows = f; }
void CrowdSimulator::setSimdLevel(SimdLevel level) noexcept { impl_->simd = resolveSimdLevel(level); }
SimdLevel CrowdSimulator::simdLevel() const noexcept { return impl_->simd; }

void CrowdSimulator::setJobSystem(IJobSystem* jobs) {
    impl_->jobs = jobs ? jobs : &defaultSerialJobSystem();
    impl_->scratch.clear();
    for (u32 w = 0; w < impl_->jobs->workerCount(); ++w) impl_->scratch.push_back(std::make_unique<Scratch>());
}

AgentId CrowdSimulator::addAgent(const CrowdAgentDesc& d) {
    AgentStorage& a = impl_->a;
    u32 i;
    if (a.freeList.size() > 0) {
        i = a.freeList[a.freeList.size() - 1];
        (void)a.freeList.resize(a.freeList.size() - 1);
    } else {
        if (a.count >= a.cap) return AgentId{};
        i = a.count++;
    }
    impl_->setLocal(i, d.position);
    const DVec3 tl = d.target - impl_->cfg.origin;
    a.tx[i] = static_cast<float>(tl.x);
    a.ty[i] = static_cast<float>(tl.y);
    a.tz[i] = static_cast<float>(tl.z);
    a.vx[i] = a.nvx[i] = static_cast<float>(d.velocity.x);
    a.vy[i] = a.nvy[i] = static_cast<float>(d.velocity.y);
    a.vz[i] = a.nvz[i] = static_cast<float>(d.velocity.z);
    const Vec3 up = normalizeOr(Vec3(d.up), Vec3{0, 0, 1}, 1e-12f);
    a.ux[i] = up.x;
    a.uy[i] = up.y;
    a.uz[i] = up.z;
    a.radius[i] = d.radius;
    a.maxSpeed[i] = d.maxSpeed;
    a.domain[i] = static_cast<u8>(d.domain);
    a.flowField[i] = d.flowField;
    a.flags[i] = AgentFlag_Active;
    a.lod[i] = static_cast<u8>(AgentLodLevel::Lod0_Near);
    a.node[i] = FineNodeRef{};
    if (d.domain == LocomotionDomain::Ground && impl_->ground) {
        DVec3 snapped;
        FineNodeRef nd;
        if (impl_->ground->sampleSurface(d.position, 200.0, snapped, &nd)) {
            impl_->setLocal(i, snapped);
            a.node[i] = nd;
        }
        impl_->updateUp(i, d.position);
    } else if (d.domain == LocomotionDomain::Volumetric3D && impl_->svo) {
        FineNodeRef nd;
        if (impl_->svo->leafAt(d.position, nd)) a.node[i] = nd;
    }
    impl_->setChecked(i);
    impl_->clearHeld(i);
    impl_->updateLod(i);
    if (++a.generation[i] == 0) a.generation[i] = 1; // 0 means any
    return AgentId{i, a.generation[i]};
}

bool CrowdSimulator::exists(AgentId id) const {
    const AgentStorage& a = impl_->a;
    return id.value < a.count && a.active(id.value) && (id.generation == 0 || id.generation == a.generation[id.value]);
}

AgentId CrowdSimulator::agentAt(u32 index) const {
    return exists(AgentId{index}) ? AgentId{index, impl_->a.generation[index]} : AgentId{};
}

bool CrowdSimulator::removeAgent(AgentId id) {
    AgentStorage& a = impl_->a;
    if (!exists(id)) return false;
    a.flags[id.value] = 0;
    const std::size_t n = a.freeList.size();
    (void)a.freeList.resize(n + 1);
    a.freeList[n] = id.value;
    return true;
}

void CrowdSimulator::setAgentTarget(AgentId id, const DVec3& t) {
    if (!exists(id)) return;
    const DVec3 tl = t - impl_->cfg.origin;
    impl_->a.tx[id.value] = static_cast<float>(tl.x);
    impl_->a.ty[id.value] = static_cast<float>(tl.y);
    impl_->a.tz[id.value] = static_cast<float>(tl.z);
    impl_->a.flags[id.value] &= static_cast<u8>(~AgentFlag_ReachedGoal);
    impl_->clearHeld(id.value);
}

void CrowdSimulator::setAgentFlowField(AgentId id, FlowFieldId f) {
    if (!exists(id)) return;
    impl_->a.flowField[id.value] = f;
    impl_->clearHeld(id.value);
}

void CrowdSimulator::setViewers(const DVec3* v, u32 count) {
    impl_->viewerCount = std::min(count, 16u);
    for (u32 i = 0; i < impl_->viewerCount; ++i) impl_->viewers[i] = v[i];
}

void CrowdSimulator::prepare() {
    CYI_SCOPE("CyVekyr.CrowdSimulator.prepare");

    Impl& s = *impl_;
    if (s.flows) {
        s.flows->refreshStale();
        s.flows->processRequests();
    }
    if (s.ground) {
        s.refreshNodes(*s.ground, s.groundSeen, [&](const DVec3& p, FineNodeRef& nd) {
            DVec3 snapped;
            return s.ground->sampleSurface(p, 200.0, snapped, &nd);
        });
    }
    if (s.svo) s.refreshNodes(*s.svo, s.svoSeen, [&](const DVec3& p, FineNodeRef& nd) { return s.svo->leafAt(p, nd); });
    if (s.surface) {
        for (u32 i = 0; i < s.a.count; ++i) {
            if (!s.a.active(i) || s.a.domain[i] != static_cast<u8>(LocomotionDomain::Surface)) continue;
            NavLocation loc;
            if (s.surface->locate(s.world(i), 150.0, loc)) {
                s.setLocal(i, loc.position);
                s.setChecked(i);
                s.clearHeld(i);
                s.a.node[i] = loc.node;
                const Vec3 n = Vec3(loc.normal);
                s.a.ux[i] = n.x;
                s.a.uy[i] = n.y;
                s.a.uz[i] = n.z;
            } else if (s.a.lod[i] != static_cast<u8>(AgentLodLevel::Lod3_Analytical)) {
                s.a.flags[i] |= AgentFlag_Stuck; // no surface within reach
            }
        }
    }
}

void CrowdSimulator::updateCrowd(float dt) {
    CYI_SCOPE("CyVekyr.CrowdSimulator.updateCrowd");

    Impl& s = *impl_;
    const auto t0 = std::chrono::steady_clock::now();
    AgentStorage& a = s.a;
    const u32 n = a.count;
    IJobSystem& js = *s.jobs;
    // Analytical agents never look for neighbours (and are not neighbours of anybody).
    s.grid.build(a.px.data(), a.py.data(), a.pz.data(), n, s.cfg.neighborRadius, js, [&](u32 i) {
        return a.active(i) && a.lod[i] != static_cast<u8>(AgentLodLevel::Lod3_Analytical);
    });
    js.parallelFor(n, s.cfg.grain, [&](u32 b, u32 e, u32 w) {
        CYI_SCOPE("CyVekyr.Crowd.velocity_batch");
        Scratch& sc = *s.scratch[w];
        for (u32 i = b; i < e; ++i) s.computeVelocity(i, dt, sc);
    });
    js.parallelFor(n, s.cfg.grain, [&](u32 b, u32 e, u32) {
        CYI_SCOPE("CyVekyr.Crowd.integration_batch");
        for (u32 i = b; i < e; ++i) s.integrate(i, dt);
    });
    if (s.cfg.lod.updatePeriod == 0 || s.frame % s.cfg.lod.updatePeriod == 0) {
        js.parallelFor(n, s.cfg.grain, [&](u32 b, u32 e, u32) {
            for (u32 i = b; i < e; ++i) s.updateLod(i);
        });
    }
    ++s.frame;
    // Stats (serial, cheap, allocation free).
    CrowdStats& st = s.stats;
    st.active = 0;
    st.reached = 0;
    for (u32& c : st.lodCount) c = 0;
    for (u32 i = 0; i < n; ++i) {
        if (!a.active(i)) continue;
        ++st.active;
        ++st.lodCount[a.lod[i] & 3u];
        if (a.flags[i] & AgentFlag_ReachedGoal) ++st.reached;
    }
    st.frame = s.frame;
    st.lastUpdateMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    CYI_COUNTER_SET(activeAgents, st.active);
    CYI_COUNTER_SET(reachedAgents, st.reached);
}

u64 CrowdSimulator::stateHash64() const {
    const AgentStorage& a = impl_->a;
    StateHasher h;
    h.add(a.count);
    for (u32 i = 0; i < a.count; ++i) {
        h.add(a.flags[i]);
        if (!a.active(i)) continue;
        h.addFloat(a.px[i]);
        h.addFloat(a.py[i]);
        h.addFloat(a.pz[i]);
        h.addFloat(a.vx[i]);
        h.addFloat(a.vy[i]);
        h.addFloat(a.vz[i]);
        h.add(a.lod[i]);
    }
    return h.value();
}

const AgentStorage& CrowdSimulator::agents() const noexcept { return impl_->a; }
DVec3 CrowdSimulator::agentPosition(AgentId id) const { return exists(id) ? impl_->world(id.value) : DVec3{}; }
DVec3 CrowdSimulator::agentVelocity(AgentId id) const {
    if (!exists(id)) return {};
    return {impl_->a.vx[id.value], impl_->a.vy[id.value], impl_->a.vz[id.value]};
}
AgentLodLevel CrowdSimulator::agentLod(AgentId id) const {
    return exists(id) ? static_cast<AgentLodLevel>(impl_->a.lod[id.value]) : AgentLodLevel::Lod3_Analytical;
}
const CrowdStats& CrowdSimulator::stats() const noexcept { return impl_->stats; }
const CrowdConfig& CrowdSimulator::config() const noexcept { return impl_->cfg; }

} // namespace cyvekyr
