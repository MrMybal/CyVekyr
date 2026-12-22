# High-speed agents and the double LOD

## Predictive invokers (`NavInvoker`)

- Near zone: disc (Ground, in the tangent plane) or sphere of `radius` (4800 cm by default).
- When `speed > predictiveSpeedThreshold` (1500 cm/s), a forward cone of length
  `lookAhead = speed·lookAheadSeconds + speed²/(2·maxDeceleration)` (2 s, 1200 cm/s²) is added; its
  aperture (20° half-angle at the threshold) narrows with speed.
- Resolution level `L = floor(log2(speed / levelSpeedStep))` (clamped; step 4000 cm/s): 20 000 cm/s
  (200 m/s) with the defaults → level 2 (200 cm Ground cells, SVO depth − 2), so the same budget
  covers a much longer range.
- Requests are prioritised by estimated time-to-reach and deduplicated across invokers.

Measured (`StreamingAndObstaclesRegression`): at 20 000 cm/s the look-ahead is 206 667 cm, level 2,
571 tiles requested, forward coverage 205 600 cm; nothing is requested farther behind than the near
radius plus 4 800 cm.

## LOD of the computation (`AnytimePathfinder`)

| LOD | When | What |
| --- | --- | --- |
| 0 | at `request()` | `quickPassabilityProbe`: state, confidence, distance, initial direction |
| 1 | first slices | HPA* macro route: islands + optimistic unknown nodes; freespace jumps through unstreamed territory |
| 2 | next slices, sliding | fine search on the next `refineWindowTiles` tiles (+ lateral margin) toward the exact node under the window's carrot; Funnel / edge relaxation / Lazy Theta*; corner arcs for `minTurnRadius`, made smaller where they would touch a wall (`Waypoint_TightTurn`) |

Everything runs inside `step(budgetMs)` through `PathQueue` (priority + round-robin, jobs receive
deadlines; jobs blocked on streaming *wait* instead of spinning). Missing window tiles are requested
from the `TileStreamer`. When the agent consumes half of the refined window, the window slides.
If tiles of the macro route changed since it was computed, it is refreshed first.

A search never outlives its tiles: `FineSearch` reports `Outdated` when a tile it has entered was
rebuilt or re-cut between two slices, and the request is planned again. After 8 such plans in a row,
the next one runs in one slice, even beyond the budget. The refined path is tested again ahead of the
agent whenever an obstacle near it moves or changes state; a failed request is searched again after
such a change.

Measured on a 2 000 000 cm (20 km) strip with 9 walls (one run, Windows x64, MSVC Release): LOD 1
in 0.038 ms (2 expansions), 209 sliding refinements, `ExactReady` at the goal, mean step 0.056 ms,
p99 0.37 ms, worst step 0.55 ms for a 1 ms budget. The budget checks of the regression are reported
as `LATENCY note` lines, not failures (`CYVEKYR_STRICT_LATENCY=1` makes them failures).

## LOD of the simulation (`AgentLod`)

| Level | Avoidance | Update |
| --- | --- | --- |
| `Lod0_Near` | ORCA (2D tangent / 3D) | every frame |
| `Lod1_Mid` | ORCA | 1 frame in `midPeriod` (2–4), staggered |
| `Lod2_Far` | separation only | 1 frame in `farPeriod` (8–16) |
| `Lod3_Analytical` | none, not in the spatial grid | `pos += v·dt`, direction refreshed 1 frame in 8, way checked on the navmesh 1 frame in 16 |

Levels come from the distance to the closest viewer (`CrowdSimulator::setViewers`) with
hysteresis, every `updatePeriod` frames; default thresholds 4000 / 12 000 / 30 000 cm.
