# CyVekyr — consumer handoff (Cyngine, CyOrbe, Cyphys, Cyveyl, Cyprisme)

CyVekyr 0.2.3 is consumed as an installed CMake package on the Cyngine base (CySokl 0.3.1, CySkalyr
0.12.0 or later). This page is the contract.

## 1. Building against the prefixes

Each prefix holds one flavour of CyVekyr, built against the CySkalyr / CySokl prefixes of the same
flavour (static or shared; one flavour per process):

| Target | Static | Shared dependencies |
| --- | --- | --- |
| Windows x64 (MSVC) | `build/install` | `build/install-shared` |
| Linux x64 (GCC / Clang) | `build/install-linux` | `build/install-linux-shared` |
| Android arm64-v8a (API 28) | `build/install-android-arm64-v8a` | `build/install-android-arm64-v8a-shared` |

```cmake
# CMAKE_PREFIX_PATH = <CyVekyr prefix>;<CySkalyr prefix>;<CySokl prefix>  (same flavour)
find_package(CyVekyr 0.2 CONFIG REQUIRED)   # runs find_package(CySkalyr 0.12.0 CONFIG REQUIRED) itself
target_link_libraries(app PRIVATE CyVekyr::CyVekyr)
# optional, only if CyVekyr_HAS_CYPRISME_BRIDGE:
target_link_libraries(app PRIVATE CyVekyr::CyprismeBridge)
```

- With the shared flavour on Windows, copy the CySkalyr / CySokl DLLs next to the executable
  (`$<TARGET_RUNTIME_DLLS:app>`, as `tests/consumer` does). On Android, ship `libcyskalyr.so` and
  `libcysokl.so` with the application.
- The NDK toolchain ignores `CMAKE_PREFIX_PATH` for packages: pass `-DCyVekyr_DIR=<prefix>/lib/cmake/CyVekyr`,
  `-DCySkalyr_DIR=...` and `-DCySokl_DIR=...` instead.
- The prefixes are produced by `python scripts/validate.py [--shared] --publish` (Windows, Linux) and
  `python scripts/build_android.py [--shared] --install --publish`: the package is installed to
  `build/staging/...`, a consumer is built against it, then it is copied file by file over the
  published prefix. After the dependency prefixes changed, add `--clean`.

Exported: `CyVekyr::Core` (static library), `CyVekyr::CyVekyr` (umbrella), `CyVekyr::CyprismeBridge`
(opt-in). Variables: `CyVekyr_DETERMINISTIC`, `CyVekyr_HAS_CYPRISME_BRIDGE`. Public dependencies:
`Threads::Threads`, `CySkalyr::CySkalyr` (found by the package). Include `<cyvekyr/CyVekyr.h>`.

## 2. Frame, unit and types

- Frame: +X forward, +Y right, +Z up, left-handed (Cyngine / Unreal). **1.0 = 1 cm** for every
  position, length, speed, default and tolerance (gravity 981 cm/s²).
- Front faces: `cross(b - a, c - a)` points out of the surface (vertices clockwise seen from the
  front). Cylinder and capsule obstacles stand along their local +Z.
- World positions `cyskalyr::DVec3`, boxes `cyskalyr::DAabb` (`lower` / `upper`; the empty box is
  +/-infinity), rotations `cyskalyr::DQuat` (x, y, z, w), local vectors `cyskalyr::Vec3` / `Vec2`,
  integers `cysokl::u32`... Far regions: `cyskalyr::sectorOf` / `localInSector` / `worldFromSector`
  (sectors of 2^16 cm).
- `FrameTransform` holds a `cyskalyr::DRigidTransform pose` next to `linearVelocity` and
  `angularVelocity`; convex obstacle planes are `cyskalyr::DPlane`.

```cpp
cyvekyr::TriangleMeshProvider geo;
geo.addQuad({0, 0, 0}, {6400, 0, 0}, {6400, 6400, 0}, {0, 6400, 0}, 4, 4); // 6400 cm square floor, normal +Z
geo.build();
cyvekyr::NavWorldDesc desc;
desc.geometry = &geo;                     // gravity nullptr: uniform, up +Z
cyvekyr::NavWorld world(desc);
world.ground()->buildTilesInRegion(geo.worldBounds());
const cyvekyr::FinePathResult r =
    cyvekyr::findFinePath(*world.ground(), cyskalyr::DVec3{1000, 1000, 0}, cyskalyr::DVec3{1000, 5400, 0});
```

## 3. Threading and ownership contract

| Call | Thread | Notes |
| --- | --- | --- |
| `NavWorld::update(dt)` and everything that mutates domains, obstacles, paths, crowd | owning (game / nav) thread | single-threaded API |
| `INavDomain::buildTile` | any (TileStreamer workers) | pure, reads provider + config only |
| `INavGeometryProvider::collectTriangles / hasGeometry` | **any, concurrently** | must be thread-safe and read-only |
| `CrowdSimulator::updateCrowd` internals | injected `IJobSystem` workers | deterministic, allocation free |

Inject the engine's job system through `IJobSystem` (`workerCount()`, blocking `parallelFor`). Do not
call back into CyVekyr from inside a `parallelFor` callback.

## 4. Budgets

- `NavWorldDesc::pathBudgetMs` (default 1 ms) bounds the pathfinding work per frame.
- `TileStreamerConfig::commitBudgetMs` bounds tile commits per frame; builds run on worker threads.
- `HpaGraph::updateComponents` runs only after a change of tiles or obstacle states, and reads again only the
  tiles around it. A domain of your own must override `INavDomain::changedPlacesSince` for that: the default
  reads everything again.
- `FlowFieldManager::refreshStale(maxMacroNodes)` and `processRequests(maxTiles)` bound the work on flow fields.
  They count nodes and tiles, not time: the result does not depend on the machine.
- `quickPassabilityProbe` / `NavWorld::quickProbe`: tens of microseconds, safe for AI evaluation loops.

## 5. Determinism

`stateHash64(1 thread) == stateHash64(N threads)` and Scalar == SSE2 == AVX2 == AVX-512 == NEON,
given: identical inputs, a fixed `dt`, `CYVEKYR_DETERMINISTIC=ON`, and `TileStreamerConfig::deterministic =
true` (async streaming makes tile *availability timing* depend on the machine). Elementary functions
are CySkalyr's exact ones: results are the same bits on MSVC, GCC 13, Clang 18 (x86-64) and Android
arm64 (Meta Quest 3), checked with a fingerprint program over 14 scenes. Other compilers and CPUs
(macOS, Windows ARM64) have not been checked. `cyvekyr::libraryFloatEnvironmentIsStrict()` is false
if the library was compiled with contraction or fast-math; `cysokl::setMaxCpuBackend` caps
CyVekyr's kernels as it caps CySkalyr's.

## 6. Per consumer

### Cyngine (engine runtime)
- Create one `NavWorld` per simulated world (or per LocalNavGrid interior). Feed it a geometry provider
  (Cyprisme bridge, or your own `INavGeometryProvider`).
- Static geometry that changes (a wall destroyed, a level part loaded): `streamer().waitForBuilds()`, change it,
  bump `revision()`. The next updates build the affected tiles again; active paths that the new geometry cuts are
  planned again, refused requests are searched again. Override `changedRegionsSince()`: without it, a new
  revision builds every resident tile again. `TriangleMeshProvider` and the Cyprisme bridge do it for what is
  added before a new `build()`.
- Register streaming sources with `streamer().addInvoker(...)` (players, cameras, fast vehicles) and
  update them every frame (`updateInvoker(id, position, velocity)`, cm and cm/s).
- Gameplay: `requestPath` → poll `pathfinder().get(id)`; feed `updateAgentPosition`; react to
  `PathFlag_PathInvalidatedByDiscovery`. Use `quickProbe` for tactical decisions.
- Perception → memory: call `observe(layer, domain, eye, radius, time)` from the vision system; share
  with `mergeMemories` (squad radio, faction intel), forget with `decayMemory`.

### CyOrbe (ECS)
- Suggested components: `NavAgent { AgentId crowdId; PathRequestId path; FlowFieldId flowField; }`,
  `NavKnowledge { std::unique_ptr<NavMemoryLayer> personal; LayeredKnowledgeView view; }`,
  `NavInvokerRef { cysokl::u32 id; }`.
- Systems order per frame: perception → `NavWorld::update` (streaming, paths, crowd) → copy
  `crowd()->agentPosition/Velocity` into transforms (or drive character controllers).
- `AgentId::value` is a dense SoA index, used again after `removeAgent`; `AgentId::generation` keeps an
  old id from reaching the next agent (store both; `agentAt(index)` gives the id back). Capacity is fixed in
  `CrowdConfig::capacity` (no allocation in the hot loop).

### Cyphys (physics)
- Character controllers: use `GroundNavMesh::moveAlongSurface` (or follow `NavWaypoint`s with your
  controller) — both use the same eroded walkable surface.
- Dynamic bodies that should cut the mesh → `DynamicObstacleSet::add / setTransform / setState`
  (box, cylinder, capsule, convex). Only geometry changes trigger re-cuts (~0.1–0.2 ms/tile); opening
  or closing a door is a state change.
- Moving platforms / ships: mirror Cyphys local physics grids with `LocalNavGridSystem` frames
  (`FrameTransform` pose, linear and angular velocity); `pointVelocityWorld` gives the
  carried velocity of an agent standing in the frame.
- LWC: CyVekyr uses `cyskalyr::DVec3` world positions and float offsets relative to
  `CrowdConfig::origin` for crowd agents.

### Cyveyl (renderer)
- Implement `IDebugDraw` (`line`, `point`, `triangle`, `box`) on top of the debug-line renderer and call
  `NavWorld::debugDraw(draw, DebugDraw_*)` (tiles, polygons, surface faces, SVO leaves, obstacles,
  lanes, agents). Positions are absolute `cyskalyr::DVec3`: rebase them to the camera origin.
- `CountingDebugDraw` is available for headless tools.

### Cyprisme (assets)
- Requires Cyprisme 0.4 or later (verified with 0.6.1): same frame, unit and front faces, positions
  are copied with no conversion.
- `bridge::CyprismeGeometryProvider::addInstance(asset, cyskalyr::DMat4 worldTransform, navFlags)` (or
  `addFile`), then `build()`. Uses `extractCollisionSource` with `computeWorldPositions` (double
  precision); `RenderOnly` triangles and triangles without `BlocksCollision` are skipped. Use
  `CollisionSourceMode::CookedCollisionProxy` / `DagTriangleBudget` to feed simplified geometry.
- Map Cyprisme materials to `NavTriangleFlags` (`NavTri_NotWalkable`, `NavTri_NoSurface`,
  `NavTri_NoBlockVolume`) by splitting instances per material if needed.

## 7. Known limitations (0.2.3)

- Exercised on Windows x64 (MSVC), Linux x64 (GCC 13, Clang 18) and Android arm64-v8a (Meta Quest
  3). Not covered: macOS, Windows ARM64, Debug / ASan outside Windows, the bridge on Linux / Android.
- Some thresholds are absolute lengths (obstacle sphere-tracing minimum step 5 cm and 64 iterations,
  Ground margins): converted to cm, not relative to the scale.
- Ground tile indices are `i32`: they overflow beyond about 6.9e12 cm from the origin.
- Surface crowd agents are re-projected in `prepare()`, not in the hot loop; the Surface domain has a
  single resolution level.
- Closed hollow meshes generate sealed interior islands (never routed through).
- The Surface domain follows welded faces: a wall that merely stands on a continuous floor does not cut the
  floor, paths and rays go on under it. Weld it, or make it an obstacle.
- Fine flow-field targets aim at neighbouring node centres (agents slide along walls).
- One obstacle id per walkable span (the lowest id wins where obstacles overlap).
- SVE uses the NEON kernels.
