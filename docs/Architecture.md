# CyVekyr architecture

## Targets

| Target | Content | Dependencies |
| --- | --- | --- |
| `CyVekyr::Core` (static library) | Everything below | C++20 STL, `Threads::Threads`, `CySkalyr::CySkalyr` 0.12.0+ (which brings CySokl 0.3.1) |
| `CyVekyr::CyVekyr` | Umbrella interface (Core) | — |
| `CyVekyr::CyprismeBridge` (opt-in) | `INavGeometryProvider` over `cyprisme::extractCollisionSource` | Core, `Cyprisme::Runtime` |

## Frame, unit and base types

Cyngine's frame: +X forward, +Y right, +Z up, left-handed. **1.0 = 1 cm**: every position, length,
speed, default and tolerance is in centimetres (gravity 981 cm/s²). Front faces: `cross(b - a, c - a)`
points out of the surface (vertices clockwise seen from the front).

Vectors, boxes, rotations and integers come from CySkalyr and CySokl and are written in full in the
public API: world positions `cyskalyr::DVec3`, boxes `cyskalyr::DAabb`, rotations `cyskalyr::DQuat`,
local vectors `cyskalyr::Vec3` / `Vec2`, integers `cysokl::u32`... Far regions are named with
CySkalyr's sectors (`cyskalyr::sectorOf`, `localInSector`, `worldFromSector`, 2^16 cm).

## Layers

```
core/        Types (TileKey, MacroNodeId, FineNodeRef, MemoryCellKey, ids), Status, Version
             (libraryFloatEnvironmentIsStrict), Cpu (SIMD dispatch over CySokl's CPU detection),
             Hash (stateHash64), FrameAllocator/AlignedArray, JobSystem
geometry/    INavGeometryProvider + TriangleMeshProvider (BVH), GravityField (uniform/radial)
             (vector maths and geometric predicates: CySkalyr)
domains/     INavDomain (common contract) <- GroundNavMesh | SurfaceNavGraph | VolumetricSvo
             DynamicObstacleSet, LocalNavGridSystem, ZoneGraph
streaming/   NavInvoker (predictive cone), TileStreamer (async workers / deterministic job batches)
memory/      NavMemoryLayer, LayeredKnowledgeView (INavKnowledgeView), MemorySync
pathfinding/ FineSearch (A*/Lazy Theta*, belief graph), HpaGraph, FastEstimate, PathQueue,
             AnytimePathfinder, FlowField(Manager)
crowd/       AgentStorage (SoA), SpatialGrid, OrcaAvoidance (+ src/simd kernels), AgentLod, CrowdSimulator
world/       NavWorld façade
debug/       IDebugDraw
```

## The INavDomain contract

Every algorithm above `domains/` is written once against `INavDomain`:

- **Tiling** — `tileAt`, `tileBounds`, `neighborTiles`, levels (`maxLevel`, `bestBuiltLevel`).
- **Streaming** — `buildTile` is *pure and thread-safe* (reads the provider and config only);
  `commitTile` / `evictTile` run on the owning thread and stitch neighbours. `syncGeometry` follows
  `INavGeometryProvider::revision()`: the resident tiles that read the regions that changed become
  *outdated* and stay in use until they are built again.
- **Fine graph** — polygons (Ground), faces (Surface) or free leaves (SVO) with `fineNeighbors`,
  `smoothPath` (funnel, geodesic edge relaxation, LOS pruning), `raycast`, `lineOfSight`.
- **Macro graph** — one node per connected island of a built tile plus one optimistic *unknown*
  node per unbuilt tile in the world bounds; `islandTouches` drives estimated edges.
- **Memory cells** — 4×4 (2.5D) or 4×4×4 (3D) sub-cells of each level-0 tile for exploration bits.

Obstacles are never removed from a domain graph: nodes and edges carry `ObstacleId`s, and the
query's `INavQueryFilter` / `INavKnowledgeView` decides whether they block (truth or belief).

## Frame flow (`NavWorld::update`)

1. `TileStreamer::update` — follow the static geometry (`syncGeometry`), collect invoker + explicit
   requests, commit finished builds (budgeted), schedule new builds and the outdated tiles, evict
   stale tiles.
2. `INavDomain::syncObstacles` — re-cut tiles touched by obstacle geometry changes.
3. `HpaGraph::updateComponents` — only when tiles or the state of an obstacle changed. The macro nodes
   and edges are kept (`MacroEdgeCache`): only the places given by `INavDomain::changedPlacesSince` are
   read again.
4. `LocalNavGridSystem::step` — integrate moving frames.
5. `AnytimePathfinder::step(budget)` — knowledge checks, then time-sliced LOD 1 / LOD 2 work.
6. `CrowdSimulator::prepare` + `updateCrowd` — flow fields that follow what changed, flow tiles
   requested last frame, then the allocation-free deterministic crowd step.

## Determinism rules

- `/fp:strict` (MSVC) or `-fno-fast-math -ffp-contract=off`; no global `-march=native`.
  `cyvekyr::libraryFloatEnvironmentIsStrict()` reports whether the compiled library honours this.
- Elementary functions (`sin`, `atan`, `tan`...) are CySkalyr's exact ones, never the C library's
  (square roots are correctly rounded IEEE operations): the same bits on MSVC, GCC 13, Clang 18
  (x86-64) and Android arm64.
- The CPU is detected by CySokl; `cysokl::setMaxCpuBackend` caps CyVekyr's kernels as it caps
  CySkalyr's.
- SIMD kernels use only IEEE-exact lane operations in the same order as the scalar path
  (template kernel instantiated per ISA in its own translation unit, anonymous namespace).
- Containers are iterated in canonical order (sorted keys) wherever order matters; the geometry
  provider returns triangles in insertion order, whatever the standard library's partitioning.
- Crowd: double-buffered velocities, stable counting sort, neighbour lists sorted by
  (distance, index); per-agent work only reads the previous state.
