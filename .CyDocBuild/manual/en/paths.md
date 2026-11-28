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

Keep the initialized geometry provider alive throughout the world lifetime. Ground is enabled by default; enable other domains in `NavWorldDesc` and select them in `request.profile.domain`.

```cpp
cyvekyr::NavWorldDesc desc;
desc.geometry = &geometry;
desc.pathBudgetMs = 1.0;
cyvekyr::NavWorld world(desc);
cyvekyr::PathRequestDesc request;
request.start = {-10, 0, -10};
request.goal = {10, 0, 10};
const auto id = world.requestPath(request);
world.update(1.0 / 60.0);
const auto* state = world.pathfinder().get(id);
```

Requests produce an immediate estimate. Call `world.update(dt)` each frame to advance streaming, obstacles, queued paths and the crowd.

## Interpret quality {#quality}

| Result | Meaning |
| --- | --- |
| `DefinitelyBlocked` | Available knowledge establishes a blocked/disconnected destination. |
| `LikelyPassable` | Resident data supports a route; an exact path is not ready. |
| `Uncertain_NeedsRefinement` | Unknown cells, missing tiles or incomplete checks need more work. |
| `ExactReady` | The progressive request has an exact route reaching the goal. |

`PathStage` progresses through Estimated, Macro, Refining, Refined and Complete, or ends in Failed. A Refined window may stop before the goal: inspect `refinedReachesGoal`. Follow usable refined waypoints and feed `updateAgentPosition(id, position)`. Cancel requests you no longer need.

## Keep tiles resident {#streaming}

Register a `NavInvokerDesc` with `streamer().addInvoker()`, then update its position/velocity every frame. Predictive invokers extend forward coverage by speed × look-ahead time plus braking distance; high speed can request coarser resolution.

Path windows request missing tiles too. `PathFlag_WaitingForTiles` indicates a streaming wait. Workers build from immutable geometry; commits happen on the owning thread. Reserve blocking `flush()` for tools.

## Obstacles and budgets {#obstacles}

Add box, cylinder, capsule or convex obstacles. Geometry changes cut affected tiles; `setState` changes a door state without rebuilding its geometry.

`pathBudgetMs` controls queued path work; `commitBudgetMs` controls tile commits. Other frame work has its own cost. Inspect `frameStats()` and streamer counters. For replay, use a fixed step and `TileStreamerConfig::deterministic = true`; async availability depends on scheduling.
