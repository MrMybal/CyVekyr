#pragma once

// Navigation invokers: who needs navigation data, where, and at which resolution.
// A slow invoker requests a sphere (disc for Ground) of tiles around itself. A fast invoker
// (speed > predictiveSpeedThreshold) additionally projects a forward cone/capsule of length
//     lookAhead = speed * lookAheadSeconds + speed^2 / (2 * maxDeceleration)
// and raises the tile resolution level (coarser cells / shallower SVO) with its speed: no
// micro-detail at 300 m/s, but much longer range for the same budget.

#include "cyvekyr/domains/NavDomain.h"

#include <vector>

namespace cyvekyr {

struct NavInvokerDesc {
    cyskalyr::DVec3 position{};
    cyskalyr::DVec3 velocity{};
    double radius = 4800.0;                ///< Near radius (always requested), cm.
    double predictiveSpeedThreshold = 1500.0; ///< cm/s above which the forward cone kicks in.
    double lookAheadSeconds = 2.0;
    double maxDeceleration = 1200.0;       ///< cm/s^2, braking distance term.
    double coneHalfAngleDeg = 20.0;        ///< Cone aperture at the threshold speed (narrows with speed).
    double levelSpeedStep = 4000.0;        ///< cm/s per resolution level (L = floor(log2(v / step))).
    cysokl::u32 domainMask = 0x7u;                 ///< Bit per LocomotionDomain.
    float priorityBias = 0.0f;             ///< Added to priorities (lower = sooner).
};

struct TileRequest {
    LocomotionDomain domain = LocomotionDomain::Ground;
    TileKey key{};
    float priority = 0.0f; ///< Estimated time-to-reach in seconds (+ bias). Lower = sooner.
    bool operator<(const TileRequest& o) const {
        if (priority != o.priority) return priority < o.priority;
        if (domain != o.domain) return domain < o.domain;
        return key < o.key;
    }
};

class NavInvoker {
public:
    NavInvoker() = default;
    explicit NavInvoker(const NavInvokerDesc& desc) : desc_(desc) {}

    void setDesc(const NavInvokerDesc& d) { desc_ = d; }
    void setMotion(const cyskalyr::DVec3& position, const cyskalyr::DVec3& velocity) {
        desc_.position = position;
        desc_.velocity = velocity;
    }
    [[nodiscard]] const NavInvokerDesc& desc() const noexcept { return desc_; }

    [[nodiscard]] double speed() const { return length(desc_.velocity); }
    [[nodiscard]] bool isPredictive() const { return speed() > desc_.predictiveSpeedThreshold; }
    [[nodiscard]] double lookAheadDistance() const;
    [[nodiscard]] cysokl::u8 resolutionLevel(cysokl::u8 maxLevel) const;
    [[nodiscard]] double coneHalfAngleRad() const;

    /// Appends deduplicated tile requests for `domain` (sorted by priority).
    void collectRequests(const INavDomain& domain, std::vector<TileRequest>& out) const;

private:
    NavInvokerDesc desc_{};
};

} // namespace cyvekyr
