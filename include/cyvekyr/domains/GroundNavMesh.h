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
    double tileSize = 3200.0; ///< Tile edge (cm, along the surface). Identical at every level.
    double cellSize = 50.0;   ///< Level-0 cell size (cm); level L uses cellSize * 2^L.
    cysokl::u8 maxLevel = 3;          ///< Coarsest resolution level (high-speed invokers).
    double agentRadius = 40.0;  ///< cm
    double agentHeight = 180.0; ///< cm
    double stepHeight = 45.0;   ///< cm
    double maxSlopeDeg = 45.0;
    cysokl::u32 maxRectCells = 16;    ///< Max polygon side (cells).
    cyskalyr::DVec3 origin{};        ///< Planar tiling origin (cell (0,0) corner).
    cyskalyr::DVec3 forwardHint{1.0, 0.0, 0.0};
    double minHeight = -20000.0; ///< Planar: lowest height (along up) relative to origin (cm).
    double maxHeight = 20000.0;
    double radialMinAltitude = -2000.0; ///< Planetary: altitude range relative to surface radius (cm).
    double radialMaxAltitude = 12000.0;
};

struct OffMeshLinkDesc {
    cyskalyr::DVec3 start{};
    cyskalyr::DVec3 end{};
    double radius = 100.0; ///< Attachment search radius at both ends (cm).
    bool bidirectional = true;
    float costMultiplier = 1.0f;
    cysokl::u32 userType = 0; ///< Jump, ladder, lift, door... (application defined)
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

    cysokl::u32 addOffMeshLink(const OffMeshLinkDesc& link);
    bool removeOffMeshLink(cysokl::u32 id);
    [[nodiscard]] const OffMeshLinkDesc* offMeshLink(cysokl::u32 id) const;

    /// Duration of the last obstacle cut (syncObstacles), milliseconds.
    [[nodiscard]] double lastCutMs() const noexcept;
    [[nodiscard]] cysokl::u32 polyCount(const TileKey& key) const;

    /// Crowd helper: moves `from` toward `to` on the walkable surface (slides along walls);
    /// updates `node` and writes the constrained, height-snapped position. Allocation free.
    /// From a place that an obstacle covers, it only moves away from the obstacle or along its side.
    bool moveAlongSurface(const cyskalyr::DVec3& from, const cyskalyr::DVec3& to, FineNodeRef& node, cyskalyr::DVec3& result,
                          const INavQueryFilter* filter = nullptr) const;
    /// Height-snaps p onto the closest walkable span within maxDelta. Allocation free.
    bool sampleSurface(const cyskalyr::DVec3& p, double maxDelta, cyskalyr::DVec3& out, FineNodeRef* node = nullptr) const;

    // INavDomain ------------------------------------------------------------------------------
    [[nodiscard]] LocomotionDomain kind() const noexcept override { return LocomotionDomain::Ground; }
    [[nodiscard]] TileKey tileAt(const cyskalyr::DVec3& p, cysokl::u8 level = 0) const override;
    [[nodiscard]] cyskalyr::DAabb tileBounds(const TileKey& key) const override;
    [[nodiscard]] bool tileInWorld(const TileKey& key) const override;
    void neighborTiles(const TileKey& key, std::vector<TileKey>& out) const override;
    [[nodiscard]] double tileSize(cysokl::u8 level) const override;
    [[nodiscard]] cysokl::u8 maxLevel() const override;
    [[nodiscard]] bool planarTiling() const override { return true; }
    [[nodiscard]] cyskalyr::DVec3 upAt(const cyskalyr::DVec3& p) const override;
    [[nodiscard]] bool isTileBuilt(const TileKey& key) const override;
    [[nodiscard]] cysokl::u8 bestBuiltLevel(const TileKey& key) const override;
    [[nodiscard]] std::size_t builtTileCount() const override;
    void builtTiles(std::vector<TileKey>& out) const override;
    [[nodiscard]] cysokl::u64 revision() const override;
    [[nodiscard]] cysokl::u64 tileRevision(const TileKey& key) const override;
    [[nodiscard]] bool changedPlacesSince(cysokl::u64 sinceRevision, std::vector<TileKey>& out) const override;
    [[nodiscard]] std::unique_ptr<TileBuildData> buildTile(const TileKey& key) const override;
    void commitTile(std::unique_ptr<TileBuildData> data) override;
    void evictTile(const TileKey& key) override;
    cysokl::u32 syncGeometry() override;
    void outdatedTiles(std::vector<TileKey>& out) const override;
    [[nodiscard]] cysokl::u64 staticRevision() const override;
    cysokl::u32 syncObstacles() override;
    [[nodiscard]] cysokl::u64 obstacleRevisionSynced() const override;
    [[nodiscard]] bool locate(const cyskalyr::DVec3& p, double maxDistance, NavLocation& out,
                              cysokl::u8 level = kFinestLevel) const override;
    void fineNeighbors(const FineNodeRef& node, std::vector<FineEdge>& out) const override;
    void fineIncoming(const FineNodeRef& node, std::vector<FineEdge>& out) const override;
    [[nodiscard]] bool offMeshHop(const FineNodeRef& from, const FineNodeRef& to, cyskalyr::DVec3& start, cyskalyr::DVec3& end) const override;
    [[nodiscard]] cyskalyr::DVec3 fineNodePosition(const FineNodeRef& node) const override;
    [[nodiscard]] cyskalyr::DVec3 fineNodeNormal(const FineNodeRef& node) const override;
    [[nodiscard]] cyskalyr::DVec3 closestPointOnNode(const FineNodeRef& node, const cyskalyr::DVec3& p) const override;
    [[nodiscard]] ObstacleId fineNodeObstacle(const FineNodeRef& node) const override;
    void fineNodesInBox(const cyskalyr::DAabb& box, cysokl::u8 level, std::vector<FineNodeRef>& out) const override;
    [[nodiscard]] bool smoothPath(const std::vector<FineNodeRef>& corridor, const cyskalyr::DVec3& start, const cyskalyr::DVec3& goal,
                    std::vector<NavWaypoint>& out, const INavQueryFilter* filter = nullptr) const override;
    [[nodiscard]] NavRaycastHit raycast(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b, const INavQueryFilter* filter,
                                        cysokl::u32 maxSteps) const override;
    [[nodiscard]] bool locateMacro(const cyskalyr::DVec3& p, MacroNodeId& out) const override;
    [[nodiscard]] MacroNodeId macroNodeOf(const FineNodeRef& node) const override;
    void macroNeighbors(const MacroNodeId& node, std::vector<MacroEdge>& out) const override;
    void macroIncoming(const MacroNodeId& node, std::vector<MacroEdge>& out) const override;
    [[nodiscard]] MacroNodeInfo macroNodeInfo(const MacroNodeId& node) const override;
    [[nodiscard]] cysokl::u32 macroIslandCount(const TileKey& key) const override;
    [[nodiscard]] bool islandTouches(const TileKey& key, cysokl::u32 island, const TileKey& neighbor) const override;
    [[nodiscard]] cysokl::u32 memoryCellsPerTile() const override { return 16; }
    [[nodiscard]] MemoryCellKey memoryCellAt(const cyskalyr::DVec3& p) const override;
    [[nodiscard]] cyskalyr::DAabb memoryCellBounds(const MemoryCellKey& cell) const override;
    [[nodiscard]] cyskalyr::DVec3 memoryCellCenter(const MemoryCellKey& cell, const cyskalyr::DVec3& hint) const override;
    void memoryCellNeighbors(const MemoryCellKey& cell, std::vector<MemoryCellKey>& out) const override;
    [[nodiscard]] const DynamicObstacleSet* obstacles() const override;
    void debugDraw(IDebugDraw& draw, cysokl::u32 flags) const override;

private:
    void fineEdges(const FineNodeRef& node, bool incoming, std::vector<FineEdge>& out) const;
    void macroEdges(const MacroNodeId& node, bool incoming, std::vector<MacroEdge>& out) const;
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace cyvekyr
