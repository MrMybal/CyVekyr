# Fast passability estimate

```cpp
FastEstimateResult quickPassabilityProbe(const INavDomain& domain, const HpaGraph* hpa,
                                         const cyskalyr::DVec3& from, const cyskalyr::DVec3& to,
                                         const AgentProfile& profile,
                                         const INavKnowledgeView* view = nullptr,
                                         const ProbeOptions& options = {});

// Positions in cm, Z up:
const FastEstimateResult r = quickPassabilityProbe(nav, &hpa, {1000, 1000, 0}, {3000, 1500, 0}, profile);
```

| Field | Meaning |
| --- | --- |
| `state` | `DefinitelyBlocked`, `LikelyPassable`, `Uncertain_NeedsRefinement`, `ExactReady` |
| `confidence` | 0..1 |
| `estimatedDistance`, `estimatedCost` | realistic bound in cm; cost includes the unknown-area multiplier |
| `initialDirection` | `cyskalyr::Vec3`, unit (zero at the goal), usable immediately (tangent-plane projected on Ground) |
| `usesUnknownTerritory` | the line crosses unstreamed tiles or cells unknown to the agent |
| `reason`, `elapsedUs` | why, and how long it took |

Order of tests (only resident data, nothing is built):

1. Goal outside the world → `DefinitelyBlocked` (1.0).
2. Goal tile resident, goal cell known to the agent, no walkable node within `goalSnapRadius`
   (200 cm) of the goal → `DefinitelyBlocked` (`GoalInsideSolid`).
3. O(1) **components** (HpaGraph): disconnected → `DefinitelyBlocked`. Uses obstacle-aware
   components for omniscient agents, static ones for `KnownMap_DynamicFog`; never for agents that
   do not know the map. A cut in the static map is certain (1.0, or 0.95 without omniscience); a cut
   caused by an obstacle is worth 0.9, below the 0.99 that refuses a request without any search. The
   start island is the one the agent can back out to when an obstacle covers it.
4. Unknown / unstreamed territory along the straight line → `Uncertain_NeedsRefinement`.
5. Bounded resident ray (≤ `maxRaySteps`, 160 by default) clear → `LikelyPassable` (0.97).
6. Same island → `LikelyPassable` (0.85); connected through built tiles → `LikelyPassable` (0.8).

`AnytimePathfinder::estimate(id)` upgrades the answer as the request progresses and reports
`ExactReady` once the exact path reaches the goal.

Measured (Windows x64, MSVC Release, 24-thread shared host): 25.5 µs mean on random pairs over a
resident 51 200 × 51 200 cm map, ~39 000 probes/s on one thread (`tests/Measurements.cpp`). One run
of the regression (4 000 random probes over a resident 25 600 × 25 600 cm area) gave a mean of
23.6 µs, p90 32.9 µs, p99 46.0 µs; its 50 µs limits are reported as `LATENCY note` lines, not
failures.
