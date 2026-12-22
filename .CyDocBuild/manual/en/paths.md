---
id: paths
title: Stream tiles and refine paths
description: Submit requests, interpret estimates and advance the refinement window.
section: Manual
parent: domains
order: 3
revision: 1
---

## Submit requests {#requests}

Keep the initialized geometry provider alive throughout the world lifetime. Ground is enabled by default; enable other domains in `NavWorldDesc` and select them in `request.profile.domain`. Without `NavWorldDesc::gravity`, the world uses a `UniformGravity` with +Z up.

```cpp
cyvekyr::NavWorldDesc desc;
desc.geometry = &geometry;
desc.pathBudgetMs = 1.0;
cyvekyr::NavWorld world(desc);
cyvekyr::PathRequestDesc request;
request.start = {1000, 1000, 0}; // cyskalyr::DVec3, cm
request.goal = {5400, 5400, 0};
const cyvekyr::PathRequestId id = world.requestPath(request);
world.update(1.0 / 60.0);
const cyvekyr::PathState* state = world.pathfinder().get(id);
```

Requests produce an immediate estimate. Call `world.update(dt)` each frame to advance streaming, obstacles, queued paths and the crowd. `request.profile` defaults to a human (`AgentProfile`: 40 cm radius, 180 cm height, 500 cm/s maximum speed); `spider()`, `drone()` and `fighter()` cover the other domains.

## Interpret quality {#quality}

| Result | Meaning |
| --- | --- |
| `DefinitelyBlocked` | Available knowledge establishes a blocked/disconnected destination. |
| `LikelyPassable` | Resident data supports a route; an exact path is not ready. |
| `Uncertain_NeedsRefinement` | Unknown cells, missing tiles or incomplete checks need more work. |
| `ExactReady` | The progressive request has an exact route reaching the goal. |

`PathStage` progresses through Estimated, Macro, Refining, Refined and Complete, or ends in Failed. A Refined window may stop before the goal: inspect `refinedReachesGoal`. Follow usable refined waypoints and feed `updateAgentPosition(id, position)`. Cancel requests you no longer need.

## Keep tiles resident {#streaming}

Register a `NavInvokerDesc` with `streamer().addInvoker()`, then update its position/velocity every frame. An invoker always requests its near radius (4800 cm by default). Above 1500 cm/s it becomes predictive: forward coverage extends by speed × look-ahead time (2 s) plus braking distance at 1200 cm/s², and from 8000 cm/s (twice the 4000 cm/s level step) each doubling of speed requests one coarser resolution level.

Path windows request missing tiles too. `PathFlag_WaitingForTiles` indicates a streaming wait. Workers build from immutable geometry; commits happen on the owning thread. Reserve blocking `flush()` for tools.

When static geometry changes, call `streamer().waitForBuilds()`, change it, then bump `INavGeometryProvider::revision()` (`TriangleMeshProvider::build()` does it after more `add*()` calls). The following updates build the affected tiles again. Override `changedRegionsSince()` to say where the change is; otherwise every resident tile is built again. Without a streamer, call `domain.rebuildOutdatedTiles()`.

## Obstacles and budgets {#obstacles}

Add box, cylinder, capsule or convex obstacles through `world.obstacles()`. Sizes are in centimetres and `rotation` is a `cyskalyr::DQuat`; cylinders and capsules stand along their local +Z; convex planes are `cyskalyr::DPlane` with outward normals (`signedDistance(plane, p) <= 0` inside). Geometry changes cut affected tiles; `setState` changes a door state without rebuilding its geometry. Active paths and flow fields follow both: a path that gets cut is planned again and carries `PathFlag_PathInvalidatedByDiscovery`; a request that failed is searched again after a change.

`pathBudgetMs` controls queued path work; `commitBudgetMs` controls tile commits. Other frame work has its own cost. Inspect `frameStats()` and streamer counters. For replay, use a fixed step and `TileStreamerConfig::deterministic = true`; async availability depends on scheduling.
