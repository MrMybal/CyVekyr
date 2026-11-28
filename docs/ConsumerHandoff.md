# CyVekyr — consumer handoff (Cyngine, CyOrbe, Cyphys, Cyveyl, Cyprisme)

CyVekyr 0.1.0 is ready to be consumed as an installed CMake package. This page is the contract.

## 1. Getting the package

```powershell
python scripts/build.py --install-prefix build/install                  # Core only
python scripts/build.py --preset windows-x64-cyprisme --with-cyprisme --install-prefix build/install
```

```cmake
find_package(CyVekyr 0.1 CONFIG REQUIRED)        # hint: CMAKE_PREFIX_PATH=<CyVekyr>/build/install
target_link_libraries(app PRIVATE CyVekyr::CyVekyr)
# optional, only if CyVekyr_HAS_CYPRISME_BRIDGE:
target_link_libraries(app PRIVATE CyVekyr::CyprismeBridge)
```

Exported: `CyVekyr::Core`, `CyVekyr::CyVekyr` (umbrella), `CyVekyr::CyprismeBridge` (opt-in).
Variables: `CyVekyr_DETERMINISTIC`, `CyVekyr_HAS_CYPRISME_BRIDGE`. Public dependency:
`Threads::Threads` (found automatically). Include `<cyvekyr/CyVekyr.h>`.

## 2. Threading and ownership contract

| Call | Thread | Notes |
| --- | --- | --- |
| `NavWorld::update(dt)` and everything that mutates domains, obstacles, paths, crowd | owning (game / nav) thread | single-threaded API |
| `INavDomain::buildTile` | any (TileStreamer workers) | pure, reads provider + config only |
| `INavGeometryProvider::collectTriangles / hasGeometry` | **any, concurrently** | must be thread-safe and read-only |
| `CrowdSimulator::updateCrowd` internals | injected `IJobSystem` workers | deterministic, allocation free |

Inject the engine's job system through `IJobSystem` (`workerCount()`, blocking `parallelFor`). Do not
call back into CyVekyr from inside a `parallelFor` callback.

## 3. Budgets

- `NavWorldDesc::pathBudgetMs` (default 1 ms) bounds the pathfinding work per frame.
- `TileStreamerConfig::commitBudgetMs` bounds tile commits per frame; builds run on worker threads.
- `HpaGraph::updateComponents` runs only after a domain revision change.
- `quickPassabilityProbe` / `NavWorld::quickProbe`: tens of microseconds, safe for AI evaluation loops.

## 4. Determinism

`stateHash64(1 thread) == stateHash64(N threads)` and Scalar == SIMD on the same build, given:
identical inputs, a fixed `dt`, `CYVEKYR_DETERMINISTIC=ON`, and `TileStreamerConfig::deterministic =
true` (async streaming makes tile *availability timing* depend on the machine). Lockstep across
different compilers / CPUs is not promised.

## 5. Per consumer

### Cyngine (engine runtime)
- Create one `NavWorld` per simulated world (or per LocalNavGrid interior). Feed it a geometry provider
  (Cyprisme bridge, or your own `INavGeometryProvider`).
- Register streaming sources with `streamer().addInvoker(...)` (players, cameras, fast vehicles) and
  update them every frame (`updateInvoker`).
- Gameplay: `requestPath` → poll `pathfinder().get(id)`; feed `updateAgentPosition`; react to
  `PathFlag_PathInvalidatedByDiscovery`. Use `quickProbe` for tactical decisions.
- Perception → memory: call `observe(layer, domain, eye, radius, time)` from the vision system; share
  with `mergeMemories` (squad radio, faction intel), forget with `decayMemory`.

### CyOrbe (ECS)
- Suggested components: `NavAgent { AgentId crowdId; PathRequestId path; u16 flowField; }`,
  `NavKnowledge { std::unique_ptr<NavMemoryLayer> personal; LayeredKnowledgeView view; }`,
  `NavInvokerRef { u32 id; }`.
- Systems order per frame: perception → `NavWorld::update` (streaming, paths, crowd) → copy
  `crowd()->agentPosition/Velocity` into transforms (or drive character controllers).
- Crowd agents are dense SoA indices (`AgentId`), stable until `removeAgent`; capacity is fixed in
  `CrowdConfig::capacity` (no allocation in the hot loop).

### Cyphys (physics)
- Character controllers: use `GroundNavMesh::moveAlongSurface` (or follow `NavWaypoint`s with your
  controller) — both use the same eroded walkable surface.
- Dynamic bodies that should cut the mesh → `DynamicObstacleSet::add / setTransform / setState`
  (box, cylinder, capsule, convex). Only geometry changes trigger re-cuts (~0.1–0.2 ms/tile); opening
  or closing a door is a state change.
- Moving platforms / ships: mirror Cyphys local physics grids with `LocalNavGridSystem` frames
  (`FrameTransform` position, rotation, linear and angular velocity); `pointVelocityWorld` gives the
  carried velocity of an agent standing in the frame.
- LWC: CyVekyr uses double `WorldPos` and float offsets relative to `CrowdConfig::origin`.

### Cyveyl (renderer)
- Implement `IDebugDraw` (`line`, `point`, `triangle`, `box`) on top of the debug-line renderer and call
  `NavWorld::debugDraw(draw, DebugDraw_*)` (tiles, polygons, surface faces, SVO leaves, obstacles,
  lanes, agents). Positions are absolute LWC doubles: rebase them to the camera origin.
- `CountingDebugDraw` is available for headless tools.

### Cyprisme (assets)
- `bridge::CyprismeGeometryProvider::addInstance(asset, Mat4d worldTransform, navFlags)` (or `addFile`),
  then `build()`. Uses `extractCollisionSource` with `computeWorldPositions` (double precision);
  `RenderOnly` triangles and triangles without `BlocksCollision` are skipped. Use
  `CollisionSourceMode::CookedCollisionProxy` / `DagTriangleBudget` to feed simplified geometry.
- Map Cyprisme materials to `NavTriangleFlags` (`NavTri_NotWalkable`, `NavTri_NoSurface`,
  `NavTri_NoBlockVolume`) by splitting instances per material if needed.

## 6. Known limitations (0.1.0)

- Locally exercised on Windows x64 only; Android arm64 compiles and links (NDK 27.2), Linux/macOS untested.
- Surface crowd agents are re-projected in `prepare()`, not in the hot loop; the Surface domain has a
  single resolution level.
- Closed hollow meshes generate sealed interior islands (never routed through).
- Fine flow-field targets aim at neighbouring node centres (agents slide along walls).
- One obstacle id per walkable span (the lowest id wins where obstacles overlap).
- SVE uses the NEON kernels.
