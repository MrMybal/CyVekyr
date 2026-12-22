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
    /// The first ones are 1, 2, 3... A number is never given twice: agents may remember an obstacle that is gone.
    /// Returns kNoObstacle beyond about 4 million obstacles at once (or 4 billion one after the other).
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
    /// The blocking obstacle that the segment meets first (the lowest id of those met at the same place), and the
    /// clear fraction of the segment before it (1 if there is none).
    template <typename BlockingFn>
    ObstacleId closestHit(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b, double radius, BlockingFn&& blocking, double& fraction) const;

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
    static constexpr cysokl::u32 kNone = 0xFFFFFFFFu;
    struct Slot {
        ObstacleDesc desc;
        cyskalyr::DAabb bounds;
        cysokl::u32 leaf = kNone;    ///< in nodes_, none when the bounds are not numbers
        ObstacleId id = kNoObstacle; ///< the obstacle that is here, if any
    };
    // An id is the slot + 1, and above it the number of obstacles that were in this slot before.
    static constexpr cysokl::u32 kSlotBits = 22;
    static constexpr ObstacleId kNextOwner = 1u << kSlotBits;
    [[nodiscard]] static constexpr cysokl::u32 slotOf(ObstacleId id) { return (id & (kNextOwner - 1)) - 1; }
    [[nodiscard]] const Slot* slot(ObstacleId id) const {
        const cysokl::u32 s = slotOf(id);
        return s < slots_.size() && slots_[s].id == id ? &slots_[s] : nullptr;
    }
    [[nodiscard]] Slot* slot(ObstacleId id) { return const_cast<Slot*>(static_cast<const DynamicObstacleSet*>(this)->slot(id)); }
    /// Balanced tree of boxes over the obstacles alive: looking for those near a place does not read them all.
    struct Node {
        cyskalyr::DAabb box;
        ObstacleId lowest = kNoObstacle; ///< lowest id below; the obstacle itself in a leaf
        cysokl::u32 parent = kNone;
        cysokl::u32 child[2] = {kNone, kNone}; ///< none in a leaf
        cysokl::u32 height = 0;                ///< 0 in a leaf
    };
    static constexpr std::size_t kStack = 96; ///< more than the height of a balanced tree of 2^32 leaves
    void insertLeaf(ObstacleId id);
    void removeLeaf(ObstacleId id);
    void refit(cysokl::u32 node);
    cysokl::u32 newNode();
    /// Lowest id whose bounds overlap `region` and for which hit(id) is true.
    template <typename HitFn>
    ObstacleId lowestHit(const cyskalyr::DAabb& region, HitFn&& hit) const;
    /// Distance from `a` along [a, b] to an obstacle (sphere-swept by `radius`), below 0 if it is not met.
    [[nodiscard]] static double distanceTo(const ObstacleDesc& desc, const cyskalyr::DVec3& a, const cyskalyr::DVec3& b, double radius);

    struct Dirty {
        cysokl::u64 revision; ///< revision() after the change
        cysokl::u64 change;   ///< changeRevision() after the change
        cyskalyr::DAabb region;
    };
    static constexpr std::size_t kMaxStateHistory = 1024; ///< State changes kept when nobody trims.
    std::vector<Slot> slots_; ///< index = slotOf(id)
    std::vector<ObstacleId> free_;  ///< next ids of the free slots, as a heap: the lowest one first
    std::vector<Node> nodes_;
    cysokl::u32 root_ = kNone;
    cysokl::u32 freeNode_ = kNone;  ///< first of a list linked by `parent`
    std::vector<Dirty> dirty_;      ///< geometry changes
    std::vector<Dirty> stateDirty_; ///< state changes
    std::size_t count_ = 0;
    cysokl::u64 revision_ = 0;
    cysokl::u64 stateRevision_ = 0;
    cysokl::u64 trimmedChange_ = 0; ///< Changes up to this one are no longer in the history.
};

template <typename HitFn>
ObstacleId DynamicObstacleSet::lowestHit(const cyskalyr::DAabb& region, HitFn&& hit) const {
    ObstacleId best = kNoObstacle;
    cysokl::u32 stack[kStack];
    std::size_t n = 0;
    if (root_ != kNone) stack[n++] = root_;
    while (n > 0) {
        const Node& node = nodes_[stack[--n]];
        if ((best != kNoObstacle && node.lowest > best) || !cyskalyr::overlaps(node.box, region)) continue;
        if (node.height == 0) {
            if (hit(node.lowest)) best = node.lowest;
            continue;
        }
        const bool swap = nodes_[node.child[0]].lowest < nodes_[node.child[1]].lowest; // the lowest one comes out first
        stack[n++] = node.child[swap ? 1 : 0];
        stack[n++] = node.child[swap ? 0 : 1];
    }
    return best;
}

template <typename BlockingFn>
ObstacleId DynamicObstacleSet::segmentHit(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b, double radius,
                                          BlockingFn&& blocking) const {
    cyskalyr::DAabb seg;
    seg.expand(a);
    seg.expand(b);
    seg = cyskalyr::inflated(seg, radius);
    return lowestHit(seg, [&](ObstacleId id) { return blocking(id) && distanceTo(slots_[slotOf(id)].desc, a, b, radius) >= 0.0; });
}

template <typename BlockingFn>
ObstacleId DynamicObstacleSet::closestHit(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b, double radius, BlockingFn&& blocking,
                                          double& fraction) const {
    cyskalyr::DAabb seg;
    seg.expand(a);
    seg.expand(b);
    seg = cyskalyr::inflated(seg, radius);
    ObstacleId closest = kNoObstacle;
    double best = 0.0;
    (void)lowestHit(seg, [&](ObstacleId id) {
        if (!blocking(id)) return false;
        const double t = distanceTo(slots_[slotOf(id)].desc, a, b, radius);
        if (t >= 0.0 && (closest == kNoObstacle || t < best || (t == best && id < closest))) {
            closest = id;
            best = t;
        }
        return false; // see them all
    });
    const double len = distance(a, b);
    fraction = closest == kNoObstacle ? 1.0 : len > 0.0 ? best / len : 0.0;
    return closest;
}

} // namespace cyvekyr
