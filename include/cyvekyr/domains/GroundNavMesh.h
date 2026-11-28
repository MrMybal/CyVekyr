#pragma once

// Ground domain: tiled 2.5D NavMesh generated on demand.
//
// Pipeline per tile (Recast-like, written from scratch):
//   triangles -> column rasterisation in "cell space" (polygon clipping) -> solid spans ->
//   open walkable spans (slope, clearance, step) -> connectivity -> erosion by agent radius ->
//   [commit] obstacle tagging -> greedy convex rectangles (polygons) -> portals -> islands.
//
// Cell space is planar for uniform gravity, or a cube-sphere (equal-angle gnomonic faces) for
// radial planetary gravity: every column follows the local "up", tiles live in the tangent frame
// of the planet and neighbouring tiles connect across cube faces seamlessly.
// Dynamic obstacles cut tiles quickly (re-tag + re-polygonise, no re-voxelisation). Off-mesh
// links (jumps, ladders, lifts, doors) connect arbitrary points.

#include "cyvekyr/domains/NavDomain.h"
#include "cyvekyr/geometry/GravityField.h"
#include "cyvekyr/geometry/NavGeometryProvider.h"

#include <memory>

namespace cyvekyr {

class DynamicObstacleSet;

struct GroundNavConfig {
    double tileSize = 32.0;   ///< Tile edge (metres, along the surface). Identical at every level.
    double cellSize = 0.5;    ///< Level-0 cell size; level L uses cellSize * 2^L.
    u8 maxLevel = 3;          ///< Coarsest resolution level (high-speed invokers).
    double agentRadius = 0.4;
    double agentHeight = 1.8;
    double stepHeight = 0.45;
    double maxSlopeDeg = 45.0;
    u32 maxRectCells = 16;    ///< Max polygon side (cells).
    WorldPos origin{};        ///< Planar tiling origin (cell (0,0) corner).
    double3 forwardHint{0.0, 0.0, 1.0};
    double minHeight = -200.0; ///< Planar: lowest height (along up) relative to origin.
    double maxHeight = 200.0;
    double radialMinAltitude = -20.0; ///< Planetary: altitude range relative to surface radius.
    double radialMaxAltitude = 120.0;
};

struct OffMeshLinkDesc {
    WorldPos start{};
    WorldPos end{};
    double radius = 1.0; ///< Attachment search radius at both ends.
    bool bidirectional = true;
    float costMultiplier = 1.0f;
    u32 userType = 0; ///< Jump, ladder, lift, door... (application defined)
};

class GroundNavMesh final : public INavDomain {
public:
    GroundNavMesh(const INavGeometryProvider& provider, const IGravityField& gravity, const GroundNavConfig& config = {},
                  const DynamicObstacleSet* obstacles = nullptr);
    ~GroundNavMesh() override;
    GroundNavMesh(const GroundNavMesh&) = delete;
    GroundNavMesh& operator=(const GroundNavMesh&) = delete;

    [[nodiscard]] const GroundNavConfig& config() const noexcept;
    [[nodiscard]] bool isPlanetary() const noexcept;

    u32 addOffMeshLink(const OffMeshLinkDesc& link);
    bool removeOffMeshLink(u32 id);
    [[nodiscard]] const OffMeshLinkDesc* offMeshLink(u32 id) const;

    /// Duration of the last obstacle cut (syncObstacles), milliseconds.
    [[nodiscard]] double lastCutMs() const noexcept;
    [[nodiscard]] u32 polyCount(const TileKey& key) const;

    /// Crowd helper: moves `from` toward `to` on the walkable surface (slides along walls);
    /// updates `node` and writes the constrained, height-snapped position. Allocation free.
    bool moveAlongSurface(const WorldPos& from, const WorldPos& to, FineNodeRef& node, WorldPos& result,
                          const INavQueryFilter* filter = nullptr) const;
    /// Height-snaps p onto the closest walkable span within maxDelta. Allocation free.
    bool sampleSurface(const WorldPos& p, double maxDelta, WorldPos& out, FineNodeRef* node = nullptr) const;

    // INavDomain ------------------------------------------------------------------------------
    [[nodiscard]] LocomotionDomain kind() const noexcept override { return LocomotionDomain::Ground; }
    [[nodiscard]] TileKey tileAt(const WorldPos& p, u8 level = 0) const override;
    [[nodiscard]] Aabb3d tileBounds(const TileKey& key) const override;
    [[nodiscard]] bool tileInWorld(const TileKey& key) const override;
    void neighborTiles(const TileKey& key, std::vector<TileKey>& out) const override;
    [[nodiscard]] double tileSize(u8 level) const override;
    [[nodiscard]] u8 maxLevel() const override;
    [[nodiscard]] bool planarTiling() const override { return true; }
    [[nodiscard]] double3 upAt(const WorldPos& p) const override;
    [[nodiscard]] bool isTileBuilt(const TileKey& key) const override;
    [[nodiscard]] u8 bestBuiltLevel(const TileKey& key) const override;
    [[nodiscard]] std::size_t builtTileCount() const override;
    void builtTiles(std::vector<TileKey>& out) const override;
    [[nodiscard]] u64 revision() const override;
    [[nodiscard]] std::unique_ptr<TileBuildData> buildTile(const TileKey& key) const override;
    void commitTile(std::unique_ptr<TileBuildData> data) override;
    void evictTile(const TileKey& key) override;
    u32 syncObstacles() override;
    [[nodiscard]] bool locate(const WorldPos& p, double maxDistance, NavLocation& out) const override;
    void fineNeighbors(const FineNodeRef& node, std::vector<FineEdge>& out) const override;
    [[nodiscard]] WorldPos fineNodePosition(const FineNodeRef& node) const override;
    [[nodiscard]] double3 fineNodeNormal(const FineNodeRef& node) const override;
    [[nodiscard]] ObstacleId fineNodeObstacle(const FineNodeRef& node) const override;
    void fineNodesInBox(const Aabb3d& box, u8 level, std::vector<FineNodeRef>& out) const override;
    void smoothPath(const std::vector<FineNodeRef>& corridor, const WorldPos& start, const WorldPos& goal,
                    std::vector<NavWaypoint>& out) const override;
    [[nodiscard]] NavRaycastHit raycast(const WorldPos& a, const WorldPos& b, const INavQueryFilter* filter,
                                        u32 maxSteps) const override;
    [[nodiscard]] bool locateMacro(const WorldPos& p, MacroNodeId& out) const override;
    [[nodiscard]] MacroNodeId macroNodeOf(const FineNodeRef& node) const override;
    void macroNeighbors(const MacroNodeId& node, std::vector<MacroEdge>& out) const override;
    [[nodiscard]] MacroNodeInfo macroNodeInfo(const MacroNodeId& node) const override;
    [[nodiscard]] u32 macroIslandCount(const TileKey& key) const override;
    [[nodiscard]] bool islandTouches(const TileKey& key, u32 island, const TileKey& neighbor) const override;
    [[nodiscard]] u32 memoryCellsPerTile() const override { return 16; }
    [[nodiscard]] MemoryCellKey memoryCellAt(const WorldPos& p) const override;
    [[nodiscard]] Aabb3d memoryCellBounds(const MemoryCellKey& cell) const override;
    [[nodiscard]] WorldPos memoryCellCenter(const MemoryCellKey& cell, const WorldPos& hint) const override;
    void memoryCellNeighbors(const MemoryCellKey& cell, std::vector<MemoryCellKey>& out) const override;
    [[nodiscard]] const DynamicObstacleSet* obstacles() const override;
    void debugDraw(IDebugDraw& draw, u32 flags) const override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace cyvekyr
