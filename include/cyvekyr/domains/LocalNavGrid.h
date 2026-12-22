#pragma once

// Moving, nestable reference frames (ship interiors, trains, lifts, carriers). Each LocalNavGrid
// owns its own navigation domains built in LOCAL coordinates: paths stay valid while the frame
// moves/rotates; world positions are obtained by composing the parent chain on demand.

#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/SurfaceNavGraph.h"
#include "cyvekyr/domains/VolumetricSvo.h"
#include "cyvekyr/geometry/GravityField.h"

#include <cyskalyr/linear/RigidTransform.h>

#include <memory>
#include <vector>

namespace cyvekyr {

/// Pose of a frame relative to its parent (f64 rotation and translation: moving platforms and
/// vehicles carry agents far from their centre), with its velocities in the parent's space.
struct FrameTransform {
    cyskalyr::DRigidTransform pose{};
    cyskalyr::DVec3 linearVelocity{};
    cyskalyr::DVec3 angularVelocity{}; ///< axis * rad/s (parent space)

    [[nodiscard]] cyskalyr::DVec3 toParent(const cyskalyr::DVec3& local) const { return cyskalyr::transformPoint(pose, local); }
    [[nodiscard]] cyskalyr::DVec3 toLocal(const cyskalyr::DVec3& parent) const {
        return cyskalyr::inverseTransformPoint(pose, parent);
    }
    [[nodiscard]] cyskalyr::DVec3 dirToParent(const cyskalyr::DVec3& d) const { return cyskalyr::transformDirection(pose, d); }
    [[nodiscard]] cyskalyr::DVec3 dirToLocal(const cyskalyr::DVec3& d) const {
        return cyskalyr::inverseTransformDirection(pose, d);
    }
    /// Moves the pose by the velocities for `dt` (exact for constant velocities).
    void integrate(double dt);
};

inline constexpr cysokl::u32 kWorldGrid = 0;

struct LocalNavGridDesc {
    cysokl::u32 parent = kWorldGrid;
    FrameTransform frame{};
    cyskalyr::DAabb localBounds{};
    const INavGeometryProvider* localGeometry = nullptr; ///< Interior geometry in local space.
    cyskalyr::DVec3 localUp{0.0, 0.0, 1.0};
    bool buildGround = true;
    GroundNavConfig ground{};
    bool buildSurface = false;
    SurfaceNavConfig surface{};
    bool buildVolumetric = false;
    SvoConfig svo{};
};

class LocalNavGrid {
public:
    [[nodiscard]] cysokl::u32 id() const noexcept { return id_; }
    [[nodiscard]] cysokl::u32 parent() const noexcept { return parent_; }
    [[nodiscard]] FrameTransform& frame() noexcept { return frame_; }
    [[nodiscard]] const FrameTransform& frame() const noexcept { return frame_; }
    [[nodiscard]] const cyskalyr::DAabb& localBounds() const noexcept { return bounds_; }
    [[nodiscard]] GroundNavMesh* ground() noexcept { return ground_.get(); }
    [[nodiscard]] SurfaceNavGraph* surface() noexcept { return surface_.get(); }
    [[nodiscard]] VolumetricSvo* volumetric() noexcept { return svo_.get(); }
    [[nodiscard]] INavDomain* domain(LocomotionDomain d) noexcept;
    [[nodiscard]] DynamicObstacleSet& obstacles() noexcept { return obstacles_; }
    /// Builds every tile of the enabled domains over the local bounds (synchronous). Call it again when the interior
    /// geometry has changed (INavGeometryProvider::revision()): it builds again the tiles concerned.
    cysokl::u32 buildAll();

private:
    friend class LocalNavGridSystem;
    cysokl::u32 id_ = 0;
    cysokl::u32 parent_ = kWorldGrid;
    FrameTransform frame_{};
    cyskalyr::DAabb bounds_{};
    DynamicObstacleSet obstacles_;
    std::unique_ptr<UniformGravity> gravity_;
    std::unique_ptr<GroundNavMesh> ground_;
    std::unique_ptr<SurfaceNavGraph> surface_;
    std::unique_ptr<VolumetricSvo> svo_;
};

class LocalNavGridSystem {
public:
    cysokl::u32 create(const LocalNavGridDesc& desc);
    bool destroy(cysokl::u32 id);
    [[nodiscard]] LocalNavGrid* grid(cysokl::u32 id);
    [[nodiscard]] const LocalNavGrid* grid(cysokl::u32 id) const;

    [[nodiscard]] cyskalyr::DVec3 localToWorld(cysokl::u32 id, const cyskalyr::DVec3& local) const;
    [[nodiscard]] cyskalyr::DVec3 worldToLocal(cysokl::u32 id, const cyskalyr::DVec3& world) const;
    [[nodiscard]] cyskalyr::DVec3 directionToWorld(cysokl::u32 id, const cyskalyr::DVec3& d) const;
    [[nodiscard]] cyskalyr::DVec3 directionToLocal(cysokl::u32 id, const cyskalyr::DVec3& d) const;
    [[nodiscard]] cyskalyr::DQuat worldRotation(cysokl::u32 id) const;
    /// Re-expresses a point of grid `from` in grid `to` (either may be kWorldGrid).
    [[nodiscard]] cyskalyr::DVec3 transfer(cysokl::u32 from, cysokl::u32 to, const cyskalyr::DVec3& p) const;
    /// World velocity of a point fixed in grid `id` (composed rigid motions).
    [[nodiscard]] cyskalyr::DVec3 pointVelocityWorld(cysokl::u32 id, const cyskalyr::DVec3& local) const;
    /// Deepest grid whose local bounds contain the world point (kWorldGrid if none).
    [[nodiscard]] cysokl::u32 innermostGridAt(const cyskalyr::DVec3& world) const;
    [[nodiscard]] cysokl::u32 depth(cysokl::u32 id) const;
    /// Integrates every frame (relative to its parent) by dt.
    void step(double dt);
    /// Converts waypoints expressed in grid `id` into world space (positions, normals, tangents).
    void waypointsToWorld(cysokl::u32 id, std::vector<NavWaypoint>& wps) const;
    [[nodiscard]] std::size_t size() const noexcept;

private:
    std::vector<std::unique_ptr<LocalNavGrid>> grids_; ///< index = id - 1
};

} // namespace cyvekyr
