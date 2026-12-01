#pragma once

// NavWorld: the main façade. Owns the three locomotion domains, the dynamic obstacle set, the
// tile streamer, HPA* graphs, the AnytimePathfinder, shared flow fields, the mass-crowd
// simulator, moving local grids and lanes.
//
//   NavWorld world(desc);
//   world.update(dt);                         // streaming, obstacle cuts, path budget, crowd
//   auto id = world.requestPath(request);     // LOD0 now, LOD1/LOD2 over the next frames
//   auto e  = world.quickProbe(from, to, profile, view); // < 50 us estimate
//   world.debugDraw(draw, DebugDraw_All);

#include "cyvekyr/core/JobSystem.h"
#include "cyvekyr/crowd/CrowdSimulator.h"
#include "cyvekyr/domains/DynamicObstacle.h"
#include "cyvekyr/domains/GroundNavMesh.h"
#include "cyvekyr/domains/LocalNavGrid.h"
#include "cyvekyr/domains/SurfaceNavGraph.h"
#include "cyvekyr/domains/VolumetricSvo.h"
#include "cyvekyr/domains/ZoneGraph.h"
#include "cyvekyr/memory/MemorySync.h"
#include "cyvekyr/pathfinding/AnytimePathfinder.h"
#include "cyvekyr/pathfinding/FastEstimate.h"
#include "cyvekyr/pathfinding/FlowField.h"
#include "cyvekyr/pathfinding/HpaGraph.h"
#include "cyvekyr/streaming/TileStreamer.h"

#include <memory>

namespace cyvekyr {

struct NavWorldDesc {
    const INavGeometryProvider* geometry = nullptr; ///< required
    const IGravityField* gravity = nullptr;         ///< nullptr => uniform, down along -Z
    bool enableGround = true;
    bool enableSurface = false;
    bool enableVolumetric = false;
    GroundNavConfig ground{};
    SurfaceNavConfig surface{};
    SvoConfig volumetric{};
    TileStreamerConfig streaming{};
    AnytimeConfig pathfinding{};
    bool enableCrowd = false;
    CrowdConfig crowd{};
    IJobSystem* jobs = nullptr;
    double pathBudgetMs = 1.0; ///< strict per-frame pathfinding budget
};

struct NavWorldFrameStats {
    double streamingMs = 0.0;
    double obstacleMs = 0.0;
    double pathMs = 0.0;
    double crowdMs = 0.0;
    cysokl::u32 tilesCut = 0;
};

class NavWorld {
public:
    explicit NavWorld(const NavWorldDesc& desc);
    ~NavWorld();
    NavWorld(const NavWorld&) = delete;
    NavWorld& operator=(const NavWorld&) = delete;

    [[nodiscard]] GroundNavMesh* ground() noexcept;
    [[nodiscard]] SurfaceNavGraph* surface() noexcept;
    [[nodiscard]] VolumetricSvo* volumetric() noexcept;
    [[nodiscard]] INavDomain* domain(LocomotionDomain d) noexcept;
    [[nodiscard]] HpaGraph* hpa(LocomotionDomain d) noexcept;
    [[nodiscard]] DynamicObstacleSet& obstacles() noexcept;
    [[nodiscard]] TileStreamer& streamer() noexcept;
    [[nodiscard]] AnytimePathfinder& pathfinder() noexcept;
    [[nodiscard]] FlowFieldManager& flowFields() noexcept;
    [[nodiscard]] CrowdSimulator* crowd() noexcept;
    [[nodiscard]] LocalNavGridSystem& localGrids() noexcept;
    [[nodiscard]] ZoneGraph& zones() noexcept;

    /// One frame: streaming -> obstacle cuts -> components -> time-sliced paths -> crowd.
    void update(double dt);
    [[nodiscard]] const NavWorldFrameStats& frameStats() const noexcept;

    PathRequestId requestPath(const PathRequestDesc& desc);
    [[nodiscard]] FastEstimateResult quickProbe(const cyskalyr::DVec3& from, const cyskalyr::DVec3& to, const AgentProfile& profile,
                                                const INavKnowledgeView* view = nullptr) const;
    ObservationResult observe(NavMemoryLayer& layer, LocomotionDomain d, const cyskalyr::DVec3& eye, double radius, double time);
    FlowFieldId createFlowField(LocomotionDomain d, const cyskalyr::DVec3& goal, const INavKnowledgeView* view = nullptr);

    void debugDraw(IDebugDraw& draw, cysokl::u32 flags) const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace cyvekyr
