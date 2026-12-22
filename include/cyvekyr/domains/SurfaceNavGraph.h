#pragma once

// Surface domain: Omni-Surface NavGraph. Every triangle is a candidate walking face whatever its
// orientation (floors, 90 deg walls, 180 deg ceilings, ship hulls, asteroids, spheres). Faces are
// connected through shared (welded) edges when the angle between their normals does not exceed
// `maxDihedralDeg`, and kept only if `agentHeight` of clearance exists along their normal. Triangles
// larger than `maxFaceSize` are split, the same way on both sides of every shared edge.
// Waypoints carry (position, surfaceNormal, tangentForward) so spiders, magnetic drones and hull
// bots can align to the surface. Built per 3D chunk on demand; chunks stitch through a global
// edge registry.

#include "cyvekyr/domains/NavDomain.h"
#include "cyvekyr/geometry/NavGeometryProvider.h"

#include <memory>

namespace cyvekyr {

class DynamicObstacleSet;

struct SurfaceNavConfig {
    double chunkSize = 1600.0;     ///< cm
    double maxDihedralDeg = 100.0; ///< 95..120 lets agents climb a floor/wall/ceiling corner.
    double agentHeight = 50.0;     ///< Clearance required along the face normal (cm).
    double agentRadius = 25.0;     ///< cm
    double weldEpsilon = 0.1;      ///< Vertex welding tolerance (cm).
    /// Larger triangles are split at build until no edge is longer (cm, at most chunkSize). Clearance is tested at
    /// the centre of the faces, and an obstacle blocks every face it touches: smaller faces follow both closer.
    double maxFaceSize = 400.0;
    cyskalyr::DVec3 origin{};
};

class SurfaceNavGraph final : public INavDomain {
public:
    SurfaceNavGraph(const INavGeometryProvider& provider, const SurfaceNavConfig& config = {},
                    const DynamicObstacleSet* obstacles = nullptr);
    ~SurfaceNavGraph() override;
    SurfaceNavGraph(const SurfaceNavGraph&) = delete;
    SurfaceNavGraph& operator=(const SurfaceNavGraph&) = delete;

    [[nodiscard]] const SurfaceNavConfig& config() const noexcept;
    [[nodiscard]] cysokl::u32 faceCount(const TileKey& key) const;
    /// Snaps `p` to the closest navigable face (crowd / controllers).
    bool projectToSurface(const cyskalyr::DVec3& p, double maxDistance, NavLocation& out) const { return locate(p, maxDistance, out); }

    [[nodiscard]] LocomotionDomain kind() const noexcept override { return LocomotionDomain::Surface; }
    [[nodiscard]] TileKey tileAt(const cyskalyr::DVec3& p, cysokl::u8 level = 0) const override;
    [[nodiscard]] cyskalyr::DAabb tileBounds(const TileKey& key) const override;
    [[nodiscard]] bool tileInWorld(const TileKey& key) const override;
    void neighborTiles(const TileKey& key, std::vector<TileKey>& out) const override;
    [[nodiscard]] double tileSize(cysokl::u8 level) const override;
    [[nodiscard]] cysokl::u8 maxLevel() const override { return 0; }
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
    [[nodiscard]] MacroNodeInfo macroNodeInfo(const MacroNodeId& node) const override;
    [[nodiscard]] cysokl::u32 macroIslandCount(const TileKey& key) const override;
    [[nodiscard]] bool islandTouches(const TileKey& key, cysokl::u32 island, const TileKey& neighbor) const override;
    [[nodiscard]] cysokl::u32 memoryCellsPerTile() const override { return 64; }
    [[nodiscard]] MemoryCellKey memoryCellAt(const cyskalyr::DVec3& p) const override;
    [[nodiscard]] cyskalyr::DAabb memoryCellBounds(const MemoryCellKey& cell) const override;
    [[nodiscard]] cyskalyr::DVec3 memoryCellCenter(const MemoryCellKey& cell, const cyskalyr::DVec3& hint) const override;
    void memoryCellNeighbors(const MemoryCellKey& cell, std::vector<MemoryCellKey>& out) const override;
    [[nodiscard]] const DynamicObstacleSet* obstacles() const override;
    void debugDraw(IDebugDraw& draw, cysokl::u32 flags) const override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace cyvekyr
