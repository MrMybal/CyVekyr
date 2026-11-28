# Fast passability estimate

```cpp
FastEstimateResult quickPassabilityProbe(const INavDomain&, const HpaGraph*, from, to,
                                         const AgentProfile&, const INavKnowledgeView* view = nullptr,
                                         const ProbeOptions& = {});
```

| Field | Meaning |
| --- | --- |
| `state` | `DefinitelyBlocked`, `LikelyPassable`, `Uncertain_NeedsRefinement`, `ExactReady` |
| `confidence` | 0..1 |
| `estimatedDistance`, `estimatedCost` | realistic bound; cost includes the unknown-area multiplier |
| `initialDirection` | usable immediately (tangent-plane projected on Ground) |
| `usesUnknownTerritory` | the line crosses unstreamed tiles or cells unknown to the agent |
| `reason`, `elapsedUs` | why, and how long it took |

Order of tests (only resident data, nothing is built):

1. Goal outside the world → `DefinitelyBlocked` (1.0).
2. Goal tile resident, goal cell known to the agent, no walkable node near the goal →
   `DefinitelyBlocked` (`GoalInsideSolid`).
3. O(1) **components** (HpaGraph): disconnected → `DefinitelyBlocked`. Uses obstacle-aware
   components for omniscient agents, static ones for `KnownMap_DynamicFog`; never for agents that
   do not know the map.
4. Unknown / unstreamed territory along the straight line → `Uncertain_NeedsRefinement`.
5. Bounded resident ray (≤ `maxRaySteps`) clear → `LikelyPassable` (0.97).
6. Same island → `LikelyPassable` (0.85); connected through built tiles → `LikelyPassable` (0.8).

`AnytimePathfinder::estimate(id)` upgrades the answer as the request progresses and reports
`ExactReady` once the exact path reaches the goal.

Measured (resident 256–512 m maps, 24-thread host under load): mean 16–18 µs, p90 ≈ 25 µs,
p99 ≈ 28–31 µs per probe; ~30 000 probes/s on one thread with mixed queries.
