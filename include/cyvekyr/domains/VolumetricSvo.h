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
    double tileSize = 64.0; ///< Macro-tile edge (metres).
    u8 maxDepth = 6;        ///< Level-0 depth (leaf = tileSize / 2^maxDepth).
    u8 maxLevel = 3;        ///< Level L uses depth maxDepth - L.
    double agentRadius = 0.5;
    WorldPos origin{};
};

class VolumetricSvo final : public INavDomain {
public:
    VolumetricSvo(const INavGeometryProvider& provider, const SvoConfig& config = {},
                  const DynamicObstacleSet* obstacles = nullptr);
    ~VolumetricSvo() override;
    VolumetricSvo(const VolumetricSvo&) = delete;
    VolumetricSvo& operator=(const VolumetricSvo&) = delete;

    [[nodiscard]] const SvoConfig& config() const noexcept;
    [[nodiscard]] u32 nodeCount(const TileKey& key) const;
    [[nodiscard]] u32 freeLeafCount(const TileKey& key) const;
    /// Point query on the finest built tile: true if inside a blocked (inflated) leaf.
    /// `unknown` is set when no tile covers the point. Allocation free.
    [[nodiscard]] bool isBlocked(const WorldPos& p, bool* unknown = nullptr) const;
    /// Free leaf containing p on the finest built tile (allocation free, crowd hot path).
    [[nodiscard]] bool leafAt(const WorldPos& p, FineNodeRef& out) const;

    [[nodiscard]] LocomotionDomain kind() const noexcept override { return LocomotionDomain::Volumetric3D; }
    [[nodiscard]] TileKey tileAt(const WorldPos& p, u8 level = 0) const override;
    [[nodiscard]] Aabb3d tileBounds(const TileKey& key) const override;
    [[nodiscard]] bool tileInWorld(const TileKey& key) const override;
    void neighborTiles(const TileKey& key, std::vector<TileKey>& out) const override;
    [[nodiscard]] double tileSize(u8 level) const override;
    [[nodiscard]] u8 maxLevel() const override;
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
    [[nodiscard]] bool supportsAnyAngle() const override { return true; }
    [[nodiscard]] bool lineOfSight(const WorldPos& a, const WorldPos& b, const INavQueryFilter* filter) const override;
    [[nodiscard]] NavRaycastHit raycast(const WorldPos& a, const WorldPos& b, const INavQueryFilter* filter,
                                        u32 maxSteps) const override;
    [[nodiscard]] bool locateMacro(const WorldPos& p, MacroNodeId& out) const override;
    [[nodiscard]] MacroNodeId macroNodeOf(const FineNodeRef& node) const override;
    void macroNeighbors(const MacroNodeId& node, std::vector<MacroEdge>& out) const override;
    [[nodiscard]] MacroNodeInfo macroNodeInfo(const MacroNodeId& node) const override;
    [[nodiscard]] u32 macroIslandCount(const TileKey& key) const override;
    [[nodiscard]] bool islandTouches(const TileKey& key, u32 island, const TileKey& neighbor) const override;
    [[nodiscard]] u32 memoryCellsPerTile() const override { return 64; }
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
