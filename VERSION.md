# CyVekyr 0.2.3

Source version: **0.2.3**. No Alpha, Beta or Stable designation is established for this version.

## Changes since 0.2.3 (audit fixes, not released)

No file format changes and nothing has to be baked again. Programs that only call CyVekyr build
unchanged, except where they call `smoothPath()` or `smoothMixedPath()`. Paths and crowd results
differ wherever one of the defects below was met.

**API**

- `INavDomain`: `smoothPath()` returns `bool` (false: outdated corridor) and takes the obstacle filter
  of the search; new `tileRevision()`, `obstacleRevisionSynced()`, `closestPointOnNode()` (all with a
  default) and `locateFree()`. `smoothMixedPath()` changes the same way; new `prependEscape()`.
- `SearchStatus::Outdated` and `FineSearch::checkOutdated()`: a tile entered by a sliced search was
  rebuilt between two steps; locate both ends and `begin()` again. `ISearchGraph` has optional
  `revision()` and `tileRevision()`.
- `DynamicObstacleSet::changeRevision()` and `changedRegionsSince()` (geometry and states);
  `HpaGraph::departureNode()`; `FlowField::stale()` and `computedTiles()`.
- `INavDomain::locate()` and `locateFree()` take a level, `kFinestLevel` (the finest one resident) by
  default: a class that derives from `INavDomain` has to add the parameter. New `fineIncoming()`,
  `macroIncoming()` and `offMeshHop()`, with defaults. `FlowField::linkAt()`;
  `DynamicObstacleSet::touches()`.
- `AgentFlag_OnLink`, `AgentFlag_Leaving`; `AgentFlag_Stuck` is now set. `AgentStorage` has more arrays.
- `applyTurnRadius()` with a domain, `Waypoint_TightTurn`, `PathFlag_TightTurns`;
  `SurfaceNavConfig::maxFaceSize`.
- New obstacles in flight count after `syncObstacles()`, as on the ground (`NavWorld::update()` calls it).
- Static geometry: `INavGeometryProvider::changedRegionsSince()`, `TileStreamer::waitForBuilds()`,
  `INavDomain::syncGeometry()`, `outdatedTiles()`, `rebuildOutdatedTiles()`, `staticRevision()`;
  `TileBuildData` has two more fields. A provider that bumps `revision()` without overriding
  `changedRegionsSince()` gets all its resident tiles built again: before, nothing happened.
- `INavDomain::changedPlacesSince()` (default: anything may have changed). `HpaGraph` cannot be copied any
  more. `HpaGraph::knownConnected()` leaves one-way links out.
- `FlowFieldManager::refreshStale(maxMacroNodes)`; `processRequests()` keeps the requests beyond its budget.
- `DynamicObstacleSet::segmentHit()` no longer calls its predicate in the order of the ids; same result. New
  `closestHit()`.
- `ObstacleId` is no longer an index: 1, 2, 3... at first, then a number that was never given before. At most
  about 4 million obstacles at once; `add()` returns `kNoObstacle` beyond.
- `AgentId` has a `generation` next to `value`, which is still the index in `AgentStorage`. `AgentId{index}`
  still means whoever is there; store the whole id to be safe from the next owner. New
  `CrowdSimulator::exists()` and `agentAt()`, `AgentStorage::generation`.
- `INavKnowledgeView::tileCostMultipliers()` and `dangerRevision()`, with defaults;
  `NavMemoryLayer::dangerRevision()`.

**Doors, crates and tiles that change**

- The smoothing of a 3D path no longer cuts through closed doors.
- An agent with a crate against it, or standing in the margin of a closed door, gets a path that first
  backs out of the obstacle. `quickPassabilityProbe` reports a cut caused by an obstacle with a
  confidence of 0.9 instead of 1.0, so that `request()` still searches.
- A path cut by a door that closes or an obstacle that arrives is planned again and flagged
  `PathFlag_PathInvalidatedByDiscovery`, for requests without a view and omniscient ones too. If no way
  is left, the request fails and its refined points are dropped; it is searched again when something
  changes. `LayeredKnowledgeView::revision()` follows the true obstacles when omniscient.
- Flow fields follow the doors and what their view believes; crowd agents no longer turn back in an
  open doorway of the goal tile.
- A search spread over several frames is planned again when its tiles change, instead of returning
  segments through walls. After 8 plans dropped in a row the next one runs in one slice, even beyond
  the frame budget.

**Scale, planets, surfaces and flight**

- Requests, raycasts and `sampleSurface()` work where only a coarser level is resident, and across
  levels; drones too.
- No limit on the floors of a building (4 per column before). Heights of planetary tiles are measured
  from the surface: no more missing ground on a planet of the size of the Earth. Planetary paths differ
  from 0.2.3 by rounding.
- A small obstacle in flight closes the air around it, not the whole leaf of an empty tile.
- Surface: triangles with an edge over `maxFaceSize` (400 cm) are split at build; an obstacle blocks
  every face it touches, not only those whose centre it covers.
- Wide turns stay out of the walls; a turn without room for its radius is flagged.
- `ZoneGraph::findRoute()` gives every lane of a route back to the start lane.
- `VolumetricSvo::raycast()` stops at what the ray meets first, wall, obstacle or unbuilt tile, as in the other
  domains: `unknown` no longer hides a wall before it, `obstacle` and `fraction` are those of the closest one.

**Costs, dangers and memory**

- The macro route counts the cost of off-mesh links and the dangers that the view of the request remembers;
  `MacroPath::cost` includes them. Between two places the cheapest link is taken, not the first one.
- Flow fields made with a view avoid its dangers and follow them.
- Of two reports of the same time the more certain one is kept: a memory passed round no longer wears out.

**Crowds**

- The up axis of ground agents follows the planet. With a ground domain, `CrowdAgentDesc::up` is not used
  for them any more.
- Agents take off-mesh links, in the direction of the link only.
- Analytical agents are checked on the navmesh 1 frame in 16: they no longer end in a wall or over a hole.
  About 60 ns per agent instead of 30 on the same machine.
- An agent under a crate or in a closing door steps out of it; one lost off the navmesh comes back to it.
- Agents on the same point separate, in a direction drawn from their numbers.
- The position and the velocity of an agent that does not exist are zero.

**Static geometry that changes**

- `INavGeometryProvider::revision()` is followed at last: the tiles that read the changed geometry are built
  again and stay in use meanwhile, the world bounds follow, active paths that a new wall cuts are planned
  again and refused requests searched again. Also where the tiles had been evicted when the wall was built.

**Speed**

- An obstacle that moves on every frame no longer has the fields and the components recomputed as a whole:
  6 724 tiles, 8 fields and 2 000 agents, 12 to 17 ms per update instead of 420.
- Finding the obstacles near a place: 0.9 µs instead of 30 with 10 000 obstacles.

## Changes since 0.2.2 (dependency update)

The public headers and functions are those of 0.2.2 (`find_package(CyVekyr 0.2 CONFIG REQUIRED)`
accepts 0.2.3). Paths and crowd results are the same bits.

- Requires CySkalyr **0.12.0** or later (`find_package(CySkalyr 0.12.0 CONFIG REQUIRED)`, also in
  the installed package), still with CySokl **0.3.1**. CySkalyr 0.12 changes no result of 0.11;
  its shared library's SOVERSION is 0.12, so every prefix is rebuilt against it.

## Changes from 0.2.1 to 0.2.2 (dependency update, optional tracing)

The public headers and functions are those of 0.2.1 (`find_package(CyVekyr 0.2 CONFIG REQUIRED)`
accepts 0.2.2). Paths and crowd results are the same bits.

- Requires CySkalyr **0.11.1** or later (`find_package(CySkalyr 0.11.1 CONFIG REQUIRED)`, also in
  the installed package), which brings CySokl **0.3.1**. CySkalyr 0.11 changes no result of 0.10;
  its shared library's SOVERSION is 0.11, so the shared prefixes are rebuilt against it.
- Optional CyInsightLib tracing (`CYVEKYR_TRACE`, default OFF): CyVekyr's scopes, workers and
  counters in the application's session, with the `CyInsightNavigation` example. It pins
  CyInsightLib **0.1.1** (tag `v0.1.1`, commit `bc84472`, now a public repository) and an installed
  package must be 0.1.1 or later, like CySkalyr and CySokl.
- Checked with Cyprisme **0.6.1** (the bridge still accepts 0.4).

## Changes from 0.2.0 to 0.2.1 (internal, compatible)

The public headers and functions are those of 0.2.0: a program built against 0.2.0 builds against
0.2.1 unchanged (`find_package(CyVekyr 0.2 CONFIG REQUIRED)` accepts it). Paths and crowd results
are the same bits.

- Sparse voxel octree line of sight and raycast prepare the segment once (CySkalyr's ray slabs):
  about 1.9 times faster, same results.
- The 2D helpers of the ORCA solver are CySkalyr's `Vec2` functions; CyVekyr's own copies are gone.
- Built and checked against CySkalyr **0.10** and Cyprisme **0.5** (the bridge still accepts 0.4).
- The shared flavour is offered on Android (`build_android.py --shared`); scripts take `--clean`
  to rebuild everything after a dependency prefix changed.
- Time limits of the tests are reported as "LATENCY note" lines instead of failing on a loaded
  host; `CYVEKYR_STRICT_LATENCY=1` makes them failures in optimised builds.

## Changes from 0.1.0 to 0.2.0 (breaking)

CyVekyr now stands on the Cyngine base: CySokl **0.2** (base types) and CySkalyr **0.9** or later
(maths; checked with 0.10), found with `find_package(CySkalyr 0.9 CONFIG REQUIRED)`, static or
shared (one flavour per process, on Windows, Linux and Android).

- **Frame and unit.** +X forward, +Y right, +Z up, left-handed; **1.0 = 1 cm**. Every position,
  length, speed and default is in cm (gravity 981 cm/s^2). Front faces: `cross(b - a, c - a)`,
  clockwise seen from the front. Cylinder and capsule obstacles stand along their local +Z.
- **Types.** World positions are `cyskalyr::DVec3`, boxes `cyskalyr::DAabb`, rotations
  `cyskalyr::DQuat`, local vectors `cyskalyr::Vec3` / `Vec2`, integers `cysokl::u32`... written in
  full. `WorldPos`, `double3`, `Vec3d`, `Aabb3d`, `Quatd`, CyVekyr's `Vec2` / `Vec3`, its integer
  typedefs, `SectorCoord` / `kSectorSize` / `sectorDelta`, `kPi` / `degToRad` / `radToDeg` and the
  header `cyvekyr/geometry/GeometryMath.h` are removed: use CySkalyr's equivalents (sectors:
  `cyskalyr::sectorOf`, `localInSector`, `worldFromSector`, sectors of 2^16 cm).
- `FrameTransform` holds a `cyskalyr::DRigidTransform pose` next to its velocities; convex obstacle
  planes are `cyskalyr::DPlane` (`signedDistance(plane, p) <= 0` inside).
- **Determinism.** Elementary functions are CySkalyr's exact ones: the same bits on every compiler,
  operating system and CPU (verified on MSVC, GCC, Clang x86-64 and Android arm64). Triangles are
  collected in insertion order, independent of the standard library.
- The CPU is detected by CySokl; `cysokl::setMaxCpuBackend` caps CyVekyr's kernels too.
- `CyVekyr::CyprismeBridge` builds on Cyprisme **0.4** or later (Cyngine's frame and unit, no
  conversion); its placement transform is a `cyskalyr::DMat4`.
- `cyvekyr::libraryFloatEnvironmentIsStrict()` reports how the library was compiled.

## Available in the source tree

- Standalone C++20 `CyVekyr::Core` (+ umbrella `CyVekyr::CyVekyr`) with CMake package export.
- Ground (planar and planetary), Surface and Volumetric3D domains, LocalNavGrid, ZoneGraph,
  dynamic obstacles, predictive invokers, async / deterministic tile streaming.
- HPA* macro graph with connectivity components, FastEstimate probe, AnytimePathfinder (LOD 0/1/2)
  with a time-sliced PathQueue.
- Navigation memory (layers, knowledge views, merging, decay, discovery-driven replanning).
- Hierarchical flow fields, deterministic SoA crowd with ORCA 2D/3D SIMD kernels and 4 LODs.
- Optional `CyVekyr::CyprismeBridge`, four examples, regression tests, measurements and scripts.

## Known limitations

- Exercised targets: Windows x64 (MSVC 19.44, static and shared dependencies, Debug, ASan),
  Linux x64 (GCC 13, Clang 18), Android arm64-v8a (NDK r27, API 28, Meta Quest 3, static and
  shared). macOS has never been built.
- Some thresholds are absolute lengths (obstacle sphere tracing step, Ground margins), converted to
  cm but not relative to the scale.
- Ground tile indices are `i32`: beyond about 6.9e12 cm from the origin they overflow.
- Surface crowd agents are re-projected in `CrowdSimulator::prepare()` (outside the hot loop).
- Closed (hollow) meshes produce sealed interior islands; they are disconnected and never routed
  through, but consume a little memory.
- The SVE dispatch slot is reserved (SVE CPUs run the NEON kernels).

## Tracking

Report problems through the [GitHub issue tracker](https://github.com/MrMybal/CyVekyr/issues).
These notes are not an exhaustive bug list.
