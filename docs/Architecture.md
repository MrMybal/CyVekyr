# CyVekyr architecture

## Targets

| Target | Content | Dependencies |
| --- | --- | --- |
| `CyVekyr::Core` | Everything below | STL C++20 + `Threads::Threads` |
| `CyVekyr::CyVekyr` | Umbrella interface (Core) | — |
| `CyVekyr::CyprismeBridge` (opt-in) | `INavGeometryProvider` over `cyprisme::extractCollisionSource` | Core, `Cyprisme::Runtime` |

## Layers

```
core/        Types (WorldPos=double3, SectorCoord, TileKey, MacroNodeId, FineNodeRef), Status,
             Cpu (runtime SIMD dispatch), Hash (stateHash64), FrameAllocator/AlignedArray, JobSystem
geometry/    INavGeometryProvider + TriangleMeshProvider (BVH), GravityField (uniform/radial), predicates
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
  `commitTile` / `evictTile` run on the owning thread and stitch neighbours.
- **Fine graph** — polygons (Ground), faces (Surface) or free leaves (SVO) with `fineNeighbors`,
  `smoothPath` (funnel, geodesic edge relaxation, LOS pruning), `raycast`, `lineOfSight`.
- **Macro graph** — one node per connected island of a built tile plus one optimistic *unknown*
  node per unbuilt tile in the world bounds; `islandTouches` drives estimated edges.
- **Memory cells** — 4×4 (2.5D) or 4×4×4 (3D) sub-cells of each level-0 tile for exploration bits.

Obstacles are never removed from a domain graph: nodes and edges carry `ObstacleId`s, and the
query's `INavQueryFilter` / `INavKnowledgeView` decides whether they block (truth or belief).

## Frame flow (`NavWorld::update`)

1. `TileStreamer::update` — collect invoker + explicit requests, commit finished builds (budgeted),
   schedule new builds, evict stale tiles.
2. `INavDomain::syncObstacles` — re-cut tiles touched by obstacle geometry changes.
3. `HpaGraph::updateComponents` — only when a domain revision changed.
4. `LocalNavGridSystem::step` — integrate moving frames.
5. `AnytimePathfinder::step(budget)` — knowledge checks, then time-sliced LOD 1 / LOD 2 work.
6. `CrowdSimulator::prepare` + `updateCrowd` — flow tiles requested last frame, then the
   allocation-free deterministic crowd step.

## Determinism rules

- `/fp:strict` (MSVC) or `-fno-fast-math -ffp-contract=off`; no global `-march=native`.
- SIMD kernels use only IEEE-exact lane operations in the same order as the scalar path
  (template kernel instantiated per ISA in its own translation unit, anonymous namespace).
- Containers are iterated in canonical order (sorted keys) wherever order matters.
- Crowd: double-buffered velocities, stable counting sort, neighbour lists sorted by
  (distance, index); per-agent work only reads the previous state.
