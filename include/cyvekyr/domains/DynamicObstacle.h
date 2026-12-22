#pragma once

// Fast dynamic obstacles (Box / Cylinder / Capsule / Convex). The set stores the TRUTH: shape,
// transform and state. Domains tag (cut) their navigation data with obstacle ids; whether an
// obstacle blocks is decided per query (truth state, or an agent's belief via KnowledgeView).
// Changing only the state (door opened, bridge destroyed) never requires re-cutting.

#include "cyvekyr/core/Types.h"

#include <cyskalyr/geom/Plane.h>

#include <vector>

namespace cyvekyr {

enum class ObstacleShape : cysokl::u8 { Box = 0, Cylinder = 1, Capsule = 2, Convex = 3 };

enum class ObstacleState : cysokl::u8 {
    Open = 0,      ///< Present but passable (open door, lowered barrier).
    Blocked = 1,   ///< Impassable (closed door, barricade).
    Destroyed = 2, ///< Impassable remains (destroyed bridge, collapsed tunnel).
};

struct ObstacleDesc {
    ObstacleShape shape = ObstacleShape::Box;
    cyskalyr::DVec3 center{};
    cyskalyr::DQuat rotation{};
    cyskalyr::DVec3 halfExtents{50.0, 50.0, 50.0}; ///< cm. Box; also the local bounding box of Convex.
    double radius = 50.0;               ///< Cylinder / Capsule (cm).
    double halfHeight = 50.0;           ///< Cylinder / Capsule, along local +Z (cm).
    /// Convex (local space): outward unit normals, signedDistance(plane, p) <= 0 inside every plane.
    std::vector<cyskalyr::DPlane> planes;
    ObstacleState state = ObstacleState::Blocked;
    cysokl::u32 userTag = 0;
};

class DynamicObstacleSet {
public:
    ObstacleId add(const ObstacleDesc& desc);
    bool remove(ObstacleId id);
    bool setState(ObstacleId id, ObstacleState state);
    bool setTransform(ObstacleId id, const cyskalyr::DVec3& center, const cyskalyr::DQuat& rotation);

    [[nodiscard]] const ObstacleDesc* get(ObstacleId id) const;
    [[nodiscard]] bool exists(ObstacleId id) const { return get(id) != nullptr; }
    /// Truth blocking state (unknown id => not blocking).
    [[nodiscard]] bool blocks(ObstacleId id) const;
    [[nodiscard]] ObstacleState state(ObstacleId id) const;

    /// Signed distance (approximate for Convex) from world point to the obstacle surface.
    [[nodiscard]] double signedDistance(ObstacleId id, const cyskalyr::DVec3& p) const;
    [[nodiscard]] static double signedDistance(const ObstacleDesc& d, const cyskalyr::DVec3& p);
    [[nodiscard]] cyskalyr::DAabb bounds(ObstacleId id) const;
    [[nodiscard]] static cyskalyr::DAabb bounds(const ObstacleDesc& d);

    /// Obstacles whose bounds overlap `region`, sorted by id (deterministic).
    void query(const cyskalyr::DAabb& region, std::vector<ObstacleId>& out) const;
    /// Obstacle within `inflate` of a box: exact on its world bounds, a bounding sphere of the box on its shape.
    [[nodiscard]] bool touches(ObstacleId id, const cyskalyr::DAabb& box, double inflate) const;
    /// Lowest obstacle id overlapping a box (inflated by `inflate`) at its SDF, kNoObstacle if none.
    [[nodiscard]] ObstacleId firstOverlapping(const cyskalyr::DAabb& box, double inflate, bool onlyBlocking = false) const;
    /// Segment vs obstacles (sphere-swept by `radius`); returns first blocking id per `blocking(id)`.
    template <typename BlockingFn>
    ObstacleId segmentHit(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b, double radius, BlockingFn&& blocking) const;

    /// Geometry revision (add / remove / move). State changes bump stateRevision() only.
    [[nodiscard]] cysokl::u64 revision() const noexcept { return revision_; }
    [[nodiscard]] cysokl::u64 stateRevision() const noexcept { return stateRevision_; }
    /// Regions touched by geometry changes after `sinceRevision` (old and new bounds).
    void dirtyRegionsSince(cysokl::u64 sinceRevision, std::vector<cyskalyr::DAabb>& out) const;
    /// Bumped by every change, geometry or state.
    [[nodiscard]] cysokl::u64 changeRevision() const noexcept { return revision_ + stateRevision_; }
    /// Regions touched by geometry OR state changes after `sinceChange` (a changeRevision()). False when that
    /// history is gone (trimmed): assume that anything may have changed.
    [[nodiscard]] bool changedRegionsSince(cysokl::u64 sinceChange, std::vector<cyskalyr::DAabb>& out) const;
    /// Drops dirty history older than `revision`, state changes included (call once every consumer caught up).
    void trimDirtyHistory(cysokl::u64 revision);

    [[nodiscard]] std::size_t size() const noexcept { return count_; }
    /// All live ids, ascending.
    void ids(std::vector<ObstacleId>& out) const;

private:
    struct Slot {
        ObstacleDesc desc;
        cyskalyr::DAabb bounds;
        bool alive = false;
    };
    struct Dirty {
        cysokl::u64 revision; ///< revision() after the change
        cysokl::u64 change;   ///< changeRevision() after the change
        cyskalyr::DAabb region;
    };
    static constexpr std::size_t kMaxStateHistory = 1024; ///< State changes kept when nobody trims.
    std::vector<Slot> slots_; ///< index = id - 1
    std::vector<Dirty> dirty_;      ///< geometry changes
    std::vector<Dirty> stateDirty_; ///< state changes
    std::size_t count_ = 0;
    cysokl::u64 revision_ = 0;
    cysokl::u64 stateRevision_ = 0;
    cysokl::u64 trimmedChange_ = 0; ///< Changes up to this one are no longer in the history.
};

template <typename BlockingFn>
ObstacleId DynamicObstacleSet::segmentHit(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b, double radius,
                                          BlockingFn&& blocking) const {
    cyskalyr::DAabb seg;
    seg.expand(a);
    seg.expand(b);
    seg = cyskalyr::inflated(seg, radius);
    const double len = distance(a, b);
    for (std::size_t i = 0; i < slots_.size(); ++i) {
        const Slot& s = slots_[i];
        if (!s.alive || !cyskalyr::overlaps(s.bounds, seg)) continue;
        const ObstacleId id = static_cast<ObstacleId>(i + 1);
        if (!blocking(id)) continue;
        // Sphere tracing along the segment.
        double t = 0.0;
        for (int it = 0; it < 64 && t <= len; ++it) {
            const cyskalyr::DVec3 p = len > 0.0 ? lerp(a, b, t / len) : a;
            const double d = signedDistance(s.desc, p) - radius;
            if (d <= 1e-2) return id;
            t += d > 5.0 ? d : 5.0;
        }
    }
    return kNoObstacle;
}

} // namespace cyvekyr
