#pragma once

// Volumetric3D domain: Sparse Voxel Octree per macro-tile, generated on demand. Empty space is a
// single root leaf (tiny memory); only regions near geometry (inflated by the agent radius) are
// subdivided down to the agent resolution. Free leaves form the fine graph searched with
// Lazy Theta* (any-angle, smooth 3D trajectories). Resolution level L reduces the maximum depth
// (high-speed flyers get coarser, longer-range tiles).

#include "cyvekyr/domains/NavDomain.h"
#include "cyvekyr/geometry/NavGeometryProvider.h"

#include <memory>

namespace cyvekyr {

class DynamicObstacleSet;

struct SvoConfig {
    double tileSize = 6400.0; ///< Macro-tile edge (cm).
    cysokl::u8 maxDepth = 6;        ///< Level-0 depth (leaf = tileSize / 2^maxDepth).
    cysokl::u8 maxLevel = 3;        ///< Level L uses depth maxDepth - L.
    double agentRadius = 50.0; ///< cm
    cyskalyr::DVec3 origin{};
};

class VolumetricSvo final : public INavDomain {
public:
    VolumetricSvo(const INavGeometryProvider& provider, const SvoConfig& config = {},
                  const DynamicObstacleSet* obstacles = nullptr);
    ~VolumetricSvo() override;
    VolumetricSvo(const VolumetricSvo&) = delete;
    VolumetricSvo& operator=(const VolumetricSvo&) = delete;

    [[nodiscard]] const SvoConfig& config() const noexcept;
    [[nodiscard]] cysokl::u32 nodeCount(const TileKey& key) const;
    [[nodiscard]] cysokl::u32 freeLeafCount(const TileKey& key) const;
    /// Point query on the finest built tile: true if inside a blocked (inflated) leaf.
    /// `unknown` is set when no tile covers the point. Allocation free.
    [[nodiscard]] bool isBlocked(const cyskalyr::DVec3& p, bool* unknown = nullptr) const;
    /// Free leaf containing p on the finest built tile (allocation free, crowd hot path).
    [[nodiscard]] bool leafAt(const cyskalyr::DVec3& p, FineNodeRef& out) const;

    [[nodiscard]] LocomotionDomain kind() const noexcept override { return LocomotionDomain::Volumetric3D; }
    [[nodiscard]] TileKey tileAt(const cyskalyr::DVec3& p, cysokl::u8 level = 0) const override;
    [[nodiscard]] cyskalyr::DAabb tileBounds(const TileKey& key) const override;
    [[nodiscard]] bool tileInWorld(const TileKey& key) const override;
    void neighborTiles(const TileKey& key, std::vector<TileKey>& out) const override;
    [[nodiscard]] double tileSize(cysokl::u8 level) const override;
    [[nodiscard]] cysokl::u8 maxLevel() const override;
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
    [[nodiscard]] bool supportsAnyAngle() const override { return true; }
    [[nodiscard]] bool lineOfSight(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b, const INavQueryFilter* filter) const override;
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
