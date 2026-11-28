# High-speed agents and the double LOD

## Predictive invokers (`NavInvoker`)

- Near zone: disc (Ground, in the tangent plane) or sphere of `radius`.
- When `speed > predictiveSpeedThreshold`, a forward cone of length
  `lookAhead = speed·lookAheadSeconds + speed²/(2·maxDeceleration)` is added; its aperture narrows
  with speed.
- Resolution level `L = floor(log2(speed / levelSpeedStep))` (clamped): 200 m/s with the defaults
  → level 2 (2 m Ground cells, SVO depth − 2), so the same budget covers a much longer range.
- Requests are prioritised by estimated time-to-reach and deduplicated across invokers.

Measured: at 200 m/s the look-ahead is 2 067 m, level 2, 571 tiles requested, forward coverage
2 056 m, nothing more than one tile behind.

## LOD of the computation (`AnytimePathfinder`)

| LOD | When | What |
| --- | --- | --- |
| 0 | at `request()` | `quickPassabilityProbe`: state, confidence, distance, initial direction |
| 1 | first slices | HPA* macro route: islands + optimistic unknown nodes; freespace jumps through unstreamed territory |
| 2 | next slices, sliding | fine search on the next `refineWindowTiles` tiles (+ lateral margin) toward the exact node under the window's carrot; Funnel / edge relaxation / Lazy Theta*; corner arcs for `minTurnRadius` |

Everything runs inside `step(budgetMs)` through `PathQueue` (priority + round-robin, jobs receive
deadlines; jobs blocked on streaming *wait* instead of spinning). Missing window tiles are requested
from the `TileStreamer`. When the agent consumes half of the refined window, the window slides.
If tiles were streamed since the macro route was computed, it is refreshed first.

Measured on a 20 km strip with 9 walls: LOD 1 in ~0.05 ms (2 expansions), 209 sliding refinements,
`ExactReady` at the goal, mean step 0.06 ms, worst step 0.64–0.86 ms for a 1 ms budget.

## LOD of the simulation (`AgentLod`)

| Level | Avoidance | Update |
| --- | --- | --- |
| `Lod0_Near` | ORCA (2D tangent / 3D) | every frame |
| `Lod1_Mid` | ORCA | 1 frame in `midPeriod` (2–4), staggered |
| `Lod2_Far` | separation only | 1 frame in `farPeriod` (8–16) |
| `Lod3_Analytical` | none, not in the spatial grid | `pos += v·dt`, direction refreshed 1 frame in 8 |

Levels come from the distance to the closest viewer with hysteresis, every `updatePeriod` frames.
