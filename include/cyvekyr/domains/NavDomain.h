#pragma once

// INavDomain: the common contract implemented by the three first-class locomotion domains
// (GroundNavMesh, SurfaceNavGraph, VolumetricSvo). HPA*, FastEstimate, the AnytimePathfinder,
// flow fields, NavMemory and the TileStreamer are written once against this interface.
//
// Two graph levels:
//  - Macro graph: one node per connected island of a built tile (any resolution level), plus one
//    optimistic "unknown" node per unbuilt tile inside the world bounds.
//  - Fine graph: polygons (Ground), faces (Surface) or free leaves (Volumetric3D) of built tiles.
// Obstacles are never filtered inside a domain graph: edges/nodes carry obstacle ids and the
// caller's INavQueryFilter (truth or an agent's KnowledgeView) decides.

#include "cyvekyr/core/Types.h"
#include "cyvekyr/debug/DebugDraw.h"

#include <memory>
#include <vector>

namespace cyvekyr {

class DynamicObstacleSet;

/// Per-query obstacle / knowledge filter. nullptr => truth (DynamicObstacleSet state).
class INavQueryFilter {
public:
    virtual ~INavQueryFilter() = default;
    [[nodiscard]] virtual bool obstacleBlocks(ObstacleId id) const = 0;
};

/// What an agent (or a request) believes about the world. Implemented by memory/KnowledgeView;
/// consumed by HPA*, FastEstimate, the AnytimePathfinder and flow fields. nullptr => omniscient.
class INavKnowledgeView : public INavQueryFilter {
public:
    /// Sees 100% of geometry and obstacles (truth).
    [[nodiscard]] virtual bool isOmniscient() const = 0;
    /// Knows the static map everywhere (KnownMap_DynamicFog / Omniscient).
    [[nodiscard]] virtual bool knowsStaticMap() const = 0;
    /// Exploration state of one memory cell of a domain.
    [[nodiscard]] virtual bool isCellKnown(LocomotionDomain domain, const MemoryCellKey& cell) const = 0;
    /// Number of explored memory cells of a level-0 tile.
    [[nodiscard]] virtual cysokl::u32 knownCellCount(LocomotionDomain domain, const TileKey& tile) const = 0;
    /// Cost multiplier applied in unknown territory (optimistic freespace assumption).
    [[nodiscard]] virtual float unknownCostMultiplier() const = 0;
    /// Learned danger / cost multiplier of a memory cell (1 = neutral).
    [[nodiscard]] virtual float cellCostMultiplier(LocomotionDomain domain, const MemoryCellKey& cell) const = 0;
    /// The same for the first `count` memory cells of a level-0 tile. Default: one call per cell.
    virtual void tileCostMultipliers(LocomotionDomain domain, const TileKey& tile, float* out, cysokl::u32 count) const {
        for (cysokl::u32 i = 0; i < count; ++i) out[i] = cellCostMultiplier(domain, MemoryCellKey{tile, static_cast<cysokl::u8>(i)});
    }
    /// Bumped whenever any underlying memory layer changes.
    [[nodiscard]] virtual cysokl::u64 revision() const = 0;
    /// Changes at least whenever a cost multiplier does: a flow field is then computed again as a whole.
    [[nodiscard]] virtual cysokl::u64 dangerRevision() const { return revision(); }
};

enum NavWaypointFlags : cysokl::u32 {
    Waypoint_None = 0u,
    Waypoint_OffMeshLink = 1u << 0,  ///< Segment starting here follows an off-mesh link.
    Waypoint_Unknown = 1u << 1,      ///< In territory unknown to the agent (optimistic).
    Waypoint_Macro = 1u << 2,        ///< Coarse macro waypoint (not refined yet).
    Waypoint_Goal = 1u << 3,
    Waypoint_TightTurn = 1u << 4,    ///< Corner with no room for the turn radius of the profile: slow down.
};

/// Waypoint returned to agents. `normal` lets Surface agents align feet/wheels on walls and
/// ceilings; `tangentForward` is the travel direction projected in the tangent plane.
struct NavWaypoint {
    cyskalyr::DVec3 position{};
    cyskalyr::DVec3 normal{0.0, 0.0, 1.0};
    cyskalyr::DVec3 tangentForward{1.0, 0.0, 0.0};
    FineNodeRef node{};
    cysokl::u32 flags = Waypoint_None;
    ObstacleId obstacle = kNoObstacle;
};

struct NavLocation {
    FineNodeRef node{};
    cyskalyr::DVec3 position{}; ///< Projected on the navigable representation.
    cyskalyr::DVec3 normal{0.0, 0.0, 1.0};
    [[nodiscard]] bool valid() const { return node.valid(); }
};

enum MacroEdgeFlags : cysokl::u8 {
    MacroEdge_None = 0,
    MacroEdge_Estimated = 1 << 0, ///< Involves an unbuilt / coarse tile (optimistic).
    MacroEdge_OffMesh = 1 << 1,
};

struct MacroEdge {
    MacroNodeId to{};
    float cost = 0.0f;
    cysokl::u8 flags = MacroEdge_None;
    ObstacleId obstacle = kNoObstacle;
};

struct MacroNodeInfo {
    cyskalyr::DVec3 position{};
    bool exists = false;
    bool built = false; ///< false => optimistic unknown node.
    cysokl::u8 level = 0;
    ObstacleId obstacle = kNoObstacle;
};

enum FineEdgeFlags : cysokl::u8 { FineEdge_None = 0, FineEdge_OffMesh = 1 << 0, FineEdge_CrossTile = 1 << 1 };

struct FineEdge {
    FineNodeRef to{};
    float cost = 0.0f;
    ObstacleId obstacle = kNoObstacle; ///< Obstacle tagging the destination node.
    cysokl::u8 flags = FineEdge_None;
};

/// What the ray meets first: a wall, an obstacle or a tile that is not built.
struct NavRaycastHit {
    bool blocked = false;
    bool unknown = false;      ///< Ray entered an unbuilt tile before ending (no verdict past it).
    double fraction = 1.0;     ///< Clear fraction of the segment.
    ObstacleId obstacle = kNoObstacle; ///< When it is what blocks.
    cysokl::u32 steps = 0;
};

/// Opaque result of a background tile build (domain specific payload).
class TileBuildData {
public:
    virtual ~TileBuildData() = default;
    TileKey key{};
    double buildMs = 0.0;
    cysokl::u64 geometryRevision = 0; ///< INavGeometryProvider::revision() when the build started
    cyskalyr::DAabb geometryRead{};   ///< Region whose triangles were read
};

/// Level argument of the queries: the finest level resident at each place.
inline constexpr cysokl::u8 kFinestLevel = 0xFF;

class INavDomain {
public:
    virtual ~INavDomain() = default;

    [[nodiscard]] virtual LocomotionDomain kind() const noexcept = 0;

    // ---- Tiling -------------------------------------------------------------------------------
    [[nodiscard]] virtual TileKey tileAt(const cyskalyr::DVec3& p, cysokl::u8 level = 0) const = 0;
    [[nodiscard]] virtual cyskalyr::DAabb tileBounds(const TileKey& key) const = 0;
    [[nodiscard]] virtual bool tileInWorld(const TileKey& key) const = 0;
    /// Same-level neighbouring tiles (4 for Ground, 6 for SVO, 26 for Surface chunks).
    virtual void neighborTiles(const TileKey& key, std::vector<TileKey>& out) const = 0;
    [[nodiscard]] virtual double tileSize(cysokl::u8 level) const = 0;
    [[nodiscard]] virtual cysokl::u8 maxLevel() const = 0;
    /// True for 2.5D tilings (Ground): invokers then sample the tangent plane only.
    [[nodiscard]] virtual bool planarTiling() const { return false; }
    [[nodiscard]] virtual cyskalyr::DVec3 upAt(const cyskalyr::DVec3&) const { return {0.0, 0.0, 1.0}; }

    [[nodiscard]] virtual bool isTileBuilt(const TileKey& key) const = 0;
    /// Finest built level at this place (key.level ignored), 0xFF if none.
    [[nodiscard]] virtual cysokl::u8 bestBuiltLevel(const TileKey& key) const = 0;
    [[nodiscard]] virtual std::size_t builtTileCount() const = 0;
    virtual void builtTiles(std::vector<TileKey>& out) const = 0;
    /// Bumped on every commit / evict / cut.
    [[nodiscard]] virtual cysokl::u64 revision() const = 0;
    /// Value of revision() when the data of this place (key.level ignored) last changed: commit, re-cut or
    /// eviction. The node and island ids read before that change are void. Default: any change may be this one.
    [[nodiscard]] virtual cysokl::u64 tileRevision(const TileKey& key) const {
        (void)key;
        return revision();
    }
    /// Appends once every place (level 0 keys, sorted) whose nodes or edges may have changed after `sinceRevision`:
    /// the tiles that changed, their neighbours, and the places that off-mesh links join to them. Returns false when
    /// it cannot tell (too long ago, or a domain that does not follow its changes): any place may have changed.
    [[nodiscard]] virtual bool changedPlacesSince(cysokl::u64 sinceRevision, std::vector<TileKey>& out) const {
        (void)sinceRevision;
        (void)out;
        return false;
    }

    // ---- Streaming (buildTile is thread-safe and pure; commit/evict on the owning thread) -----
    [[nodiscard]] virtual std::unique_ptr<TileBuildData> buildTile(const TileKey& key) const = 0;
    virtual void commitTile(std::unique_ptr<TileBuildData> data) = 0;
    virtual void evictTile(const TileKey& key) = 0;
    /// Synchronous build + commit (tools / tests).
    bool buildTileNow(const TileKey& key);
    /// Synchronously builds every tile at `level` overlapping `region`. Returns tiles built.
    cysokl::u32 buildTilesInRegion(const cyskalyr::DAabb& region, cysokl::u8 level = 0);
    /// Follows INavGeometryProvider::revision(): the world bounds, and the resident tiles whose static geometry
    /// has changed. Returns the number of tiles newly out of date. TileStreamer::update() calls it.
    virtual cysokl::u32 syncGeometry() { return 0; }
    /// Appends (sorted) the resident tiles built from geometry that has changed since. They stay in use until
    /// commitTile() replaces them; the TileStreamer builds them again.
    virtual void outdatedTiles(std::vector<TileKey>& out) const { (void)out; }
    /// Bumped when resident tiles are replaced after such a change, or when the world bounds change: a finished path
    /// may now cross a wall, a destination that was out of reach may not be any more.
    [[nodiscard]] virtual cysokl::u64 staticRevision() const { return 0; }
    /// Without a streamer: syncGeometry(), then builds the outdated tiles on this thread. Returns their number.
    cysokl::u32 rebuildOutdatedTiles();
    /// Re-cuts tiles touched by obstacle geometry changes. Returns tiles re-cut.
    virtual cysokl::u32 syncObstacles() { return 0; }
    /// Obstacle geometry revision the resident data accounts for: DynamicObstacleSet::revision() at the last
    /// syncObstacles().
    [[nodiscard]] virtual cysokl::u64 obstacleRevisionSynced() const;

    // ---- Fine graph ---------------------------------------------------------------------------
    /// Walkable / free node nearest to `p`. `level`: resolution level of the tiles to look in; kFinestLevel takes
    /// the finest one resident at each place. Nodes of different levels are never linked: locate both ends of a
    /// fine search at the same level.
    [[nodiscard]] virtual bool locate(const cyskalyr::DVec3& p, double maxDistance, NavLocation& out,
                                      cysokl::u8 level = kFinestLevel) const = 0;
    /// locate() for an agent about to leave `p`. When an obstacle that `filter` blocks covers the point (a crate
    /// dropped against the agent, a door closed on it), `out` is the nearest free point the agent can back out to
    /// in a straight line: never through static geometry, never deeper into that obstacle, hence never to the
    /// other side of a closed door. False when there is none.
    [[nodiscard]] bool locateFree(const cyskalyr::DVec3& p, double maxDistance, const INavQueryFilter* filter, NavLocation& out,
                                  cysokl::u8 level = kFinestLevel) const;
    virtual void fineNeighbors(const FineNodeRef& node, std::vector<FineEdge>& out) const = 0;
    /// Edges that lead to `node`: `to` is the node they come from, `obstacle` its tag. The default is
    /// fineNeighbors(): override it when some links have a single direction. Searches that start from the goal
    /// (flow fields) follow these.
    virtual void fineIncoming(const FineNodeRef& node, std::vector<FineEdge>& out) const { fineNeighbors(node, out); }
    /// Ends of the off-mesh link (FineEdge_OffMesh) that goes from one node to another. False if there is none.
    [[nodiscard]] virtual bool offMeshHop(const FineNodeRef& /*from*/, const FineNodeRef& /*to*/, cyskalyr::DVec3& /*start*/,
                                          cyskalyr::DVec3& /*end*/) const {
        return false;
    }
    [[nodiscard]] virtual cyskalyr::DVec3 fineNodePosition(const FineNodeRef& node) const = 0;
    [[nodiscard]] virtual cyskalyr::DVec3 fineNodeNormal(const FineNodeRef& node) const = 0;
    /// Point of the node closest to `p` (default: its centre).
    [[nodiscard]] virtual cyskalyr::DVec3 closestPointOnNode(const FineNodeRef& node, const cyskalyr::DVec3& p) const {
        (void)p;
        return fineNodePosition(node);
    }
    [[nodiscard]] virtual ObstacleId fineNodeObstacle(const FineNodeRef& node) const = 0;
    virtual void fineNodesInBox(const cyskalyr::DAabb& box, cysokl::u8 level, std::vector<FineNodeRef>& out) const = 0;
    /// Converts a fine corridor into waypoints (funnel / edge relaxation / LOS pruning). `filter` is the
    /// one the corridor was searched with (nullptr => truth): a shortcut never crosses an obstacle it blocks.
    /// False, `out` left empty: two nodes that follow each other are no longer linked (tiles re-cut or evicted
    /// since the search), so the corridor must be searched again.
    [[nodiscard]] virtual bool smoothPath(const std::vector<FineNodeRef>& corridor, const cyskalyr::DVec3& start, const cyskalyr::DVec3& goal,
                            std::vector<NavWaypoint>& out, const INavQueryFilter* filter = nullptr) const = 0;
    /// Any-angle search support (Lazy Theta*).
    [[nodiscard]] virtual bool supportsAnyAngle() const { return false; }
    [[nodiscard]] virtual bool lineOfSight(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b, const INavQueryFilter* filter) const;
    /// Walkability / clearance ray on the resident representation (bounded by maxSteps).
    [[nodiscard]] virtual NavRaycastHit raycast(const cyskalyr::DVec3& a, const cyskalyr::DVec3& b, const INavQueryFilter* filter,
                                                cysokl::u32 maxSteps) const = 0;

    // ---- Macro graph (HPA*) -------------------------------------------------------------------
    /// Macro node at `p`: island of the finest built level, or the tile's unknown node.
    [[nodiscard]] virtual bool locateMacro(const cyskalyr::DVec3& p, MacroNodeId& out) const = 0;
    [[nodiscard]] virtual MacroNodeId macroNodeOf(const FineNodeRef& node) const = 0;
    virtual void macroNeighbors(const MacroNodeId& node, std::vector<MacroEdge>& out) const = 0;
    /// Edges that lead to `node`, like fineIncoming().
    virtual void macroIncoming(const MacroNodeId& node, std::vector<MacroEdge>& out) const { macroNeighbors(node, out); }
    [[nodiscard]] virtual MacroNodeInfo macroNodeInfo(const MacroNodeId& node) const = 0;
    /// Number of islands at the finest built level of this place (0 if unbuilt).
    [[nodiscard]] virtual cysokl::u32 macroIslandCount(const TileKey& key) const = 0;
    /// True if `island` of the built tile may connect to `neighbor` when that neighbour is
    /// unbuilt or built at a different level (border contact).
    [[nodiscard]] virtual bool islandTouches(const TileKey& key, cysokl::u32 island, const TileKey& neighbor) const = 0;

    // ---- Memory / exploration cells -----------------------------------------------------------
    [[nodiscard]] virtual cysokl::u32 memoryCellsPerTile() const = 0;
    [[nodiscard]] virtual MemoryCellKey memoryCellAt(const cyskalyr::DVec3& p) const = 0;
    [[nodiscard]] virtual cyskalyr::DAabb memoryCellBounds(const MemoryCellKey& cell) const = 0;
    [[nodiscard]] virtual cyskalyr::DVec3 memoryCellCenter(const MemoryCellKey& cell, const cyskalyr::DVec3& hint) const = 0;
    virtual void memoryCellNeighbors(const MemoryCellKey& cell, std::vector<MemoryCellKey>& out) const = 0;

    // ---- Obstacles / debug --------------------------------------------------------------------
    [[nodiscard]] virtual const DynamicObstacleSet* obstacles() const = 0;
    virtual void debugDraw(IDebugDraw& draw, cysokl::u32 flags) const = 0;

    /// Blocking decision helper: filter if any, else truth.
    [[nodiscard]] bool obstacleBlocks(ObstacleId id, const INavQueryFilter* filter) const;
};

} // namespace cyvekyr
