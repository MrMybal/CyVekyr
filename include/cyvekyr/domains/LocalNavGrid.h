#pragma once

// Moving, nestable reference frames (ship interiors, trains, lifts, carriers). Each LocalNavGrid
// owns its own navigation domains built in LOCAL coordinates: paths stay valid while the frame
// moves/rotates; world positions are obtained by composing the parent chain on demand.

#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/SurfaceNavGraph.h"
#include "cyvekyr/domains/VolumetricSvo.h"
#include "cyvekyr/geometry/GravityField.h"

#include <memory>
#include <vector>

namespace cyvekyr {

/// Rigid transform of a frame relative to its parent, with velocities (parent space).
struct FrameTransform {
    WorldPos position{};
    Quatd rotation{};
    double3 linearVelocity{};
    double3 angularVelocity{}; ///< axis * rad/s (parent space)

    [[nodiscard]] WorldPos toParent(const WorldPos& local) const { return position + rotation.rotate(local); }
    [[nodiscard]] WorldPos toLocal(const WorldPos& parent) const { return rotation.conjugate().rotate(parent - position); }
    [[nodiscard]] double3 dirToParent(const double3& d) const { return rotation.rotate(d); }
    [[nodiscard]] double3 dirToLocal(const double3& d) const { return rotation.conjugate().rotate(d); }
    void integrate(double dt);
};

inline constexpr u32 kWorldGrid = 0;

struct LocalNavGridDesc {
    u32 parent = kWorldGrid;
    FrameTransform frame{};
    Aabb3d localBounds{};
    const INavGeometryProvider* localGeometry = nullptr; ///< Interior geometry in local space.
    double3 localUp{0.0, 1.0, 0.0};
    bool buildGround = true;
    GroundNavConfig ground{};
    bool buildSurface = false;
    SurfaceNavConfig surface{};
    bool buildVolumetric = false;
    SvoConfig svo{};
};

class LocalNavGrid {
public:
    [[nodiscard]] u32 id() const noexcept { return id_; }
    [[nodiscard]] u32 parent() const noexcept { return parent_; }
    [[nodiscard]] FrameTransform& frame() noexcept { return frame_; }
    [[nodiscard]] const FrameTransform& frame() const noexcept { return frame_; }
    [[nodiscard]] const Aabb3d& localBounds() const noexcept { return bounds_; }
    [[nodiscard]] GroundNavMesh* ground() noexcept { return ground_.get(); }
    [[nodiscard]] SurfaceNavGraph* surface() noexcept { return surface_.get(); }
    [[nodiscard]] VolumetricSvo* volumetric() noexcept { return svo_.get(); }
    [[nodiscard]] INavDomain* domain(LocomotionDomain d) noexcept;
    [[nodiscard]] DynamicObstacleSet& obstacles() noexcept { return obstacles_; }
    /// Builds every tile of the enabled domains over the local bounds (synchronous).
    u32 buildAll();

private:
    friend class LocalNavGridSystem;
    u32 id_ = 0;
    u32 parent_ = kWorldGrid;
    FrameTransform frame_{};
    Aabb3d bounds_{};
    DynamicObstacleSet obstacles_;
    std::unique_ptr<UniformGravity> gravity_;
    std::unique_ptr<GroundNavMesh> ground_;
    std::unique_ptr<SurfaceNavGraph> surface_;
    std::unique_ptr<VolumetricSvo> svo_;
};

class LocalNavGridSystem {
public:
    u32 create(const LocalNavGridDesc& desc);
    bool destroy(u32 id);
    [[nodiscard]] LocalNavGrid* grid(u32 id);
    [[nodiscard]] const LocalNavGrid* grid(u32 id) const;

    [[nodiscard]] WorldPos localToWorld(u32 id, const WorldPos& local) const;
    [[nodiscard]] WorldPos worldToLocal(u32 id, const WorldPos& world) const;
    [[nodiscard]] double3 directionToWorld(u32 id, const double3& d) const;
    [[nodiscard]] double3 directionToLocal(u32 id, const double3& d) const;
    [[nodiscard]] Quatd worldRotation(u32 id) const;
    /// Re-expresses a point of grid `from` in grid `to` (either may be kWorldGrid).
    [[nodiscard]] WorldPos transfer(u32 from, u32 to, const WorldPos& p) const;
    /// World velocity of a point fixed in grid `id` (composed rigid motions).
    [[nodiscard]] double3 pointVelocityWorld(u32 id, const WorldPos& local) const;
    /// Deepest grid whose local bounds contain the world point (kWorldGrid if none).
    [[nodiscard]] u32 innermostGridAt(const WorldPos& world) const;
    [[nodiscard]] u32 depth(u32 id) const;
    /// Integrates every frame (relative to its parent) by dt.
    void step(double dt);
    /// Converts waypoints expressed in grid `id` into world space (positions, normals, tangents).
    void waypointsToWorld(u32 id, std::vector<NavWaypoint>& wps) const;
    [[nodiscard]] std::size_t size() const noexcept;

private:
    std::vector<std::unique_ptr<LocalNavGrid>> grids_; ///< index = id - 1
};

} // namespace cyvekyr
