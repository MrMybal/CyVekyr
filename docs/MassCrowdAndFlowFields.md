# Mass crowds and flow fields

## Flow fields (`FlowField`, `FlowFieldManager`)

- **Macro layer**: reverse Dijkstra from the goal over the macro graph (islands + optimistic
  unknown tiles) — distance and next hop per macro node.
- **Fine layer**: per tile, lazily, Dijkstra over the tile's fine nodes seeded by downhill exits
  toward cheaper macro nodes — a steering target per polygon / face / leaf. Inside a tile, an agent
  never enters an island farther from the goal than its own, so the field has no local minimum.
- Both layers follow the edges that lead to a node (`fineIncoming`, `macroIncoming`): a one-way
  off-mesh link only attracts the agents it can carry. `linkAt()` gives the link to take next.
- `direction()` is const, thread-safe and allocation-free; a missing fine tile falls back to the
  macro layer and is pushed into a lock-free ring processed by `processRequests()` (called by
  `CrowdSimulator::prepare`). Requests beyond its budget wait for the next call.
- `refreshStale()` follows the tiles, obstacle states and beliefs that changed (`FlowField::stale()`).
  A crate that moves only recomputes the macro nodes around it and those whose way led through it, with
  the same result as a whole computation. A fine tile is kept as long as the distances it was computed
  from move together; the others stay in use until `processRequests()` computes them again. Fields
  beyond the node budget only correct the ground that changed, and go first next time.

One moving crate, 8 fields, 2 000 agents (one core, 2026): 6 724 tiles, 420 → 12–17 ms for the whole
update; 324 tiles, 11 → 5–8 ms, mostly the crowd.

## Crowd (`CrowdSimulator`)

`updateCrowd(dt)`:

1. Hashed grid: parallel keys, stable serial counting sort (analytical agents excluded).
2. Velocities (parallel): flow field or target → preferred velocity (tangent-projected for Ground and
   Surface) → per-LOD avoidance. ORCA lines / planes come from the SIMD kernel, the RVO2 linear
   programs run scalar; only the previous state is read.
3. Integration (parallel): `GroundNavMesh::moveAlongSurface` (slides along walls, keeps the fine
   node), SVO blocked test. Analytical agents go straight on and are checked 1 frame in 16 over the
   whole way since the last check, so they meet the same walls, holes and slopes; over unbuilt tiles
   they follow the macro route. An agent off the navmesh goes to the nearest walkable point (8 m).
4. LOD reassignment every `updatePeriod` frames.

An agent within reach of an off-mesh link crosses it in a straight line at full speed
(`AgentFlag_OnLink`, landing point in `lx, ly, lz`: play the jump or the ladder from there).
`AgentFlag_Stuck` marks an agent held for 2 s by walls, holes or obstacles (not by the crowd), or
with no walkable ground around it; it clears when the agent moves or gets another goal.
When an obstacle lands on an agent or a door closes on it, `prepare()` gives it the closest free place on
its side (`AgentFlag_Leaving`); it goes there first, then follows its goal again.

Guarantees checked by `MassCrowdDeterminismRegression` on 20 000 ground agents (two crossing
streams) + 2 000 drones over 90 frames:

- `stateHash64` identical for 1 and N threads (up to 16), and for Scalar and every SIMD level the
  host supports (SSE2, AVX2, AVX-512 on x86-64, NEON on arm64);
- **0** heap allocation inside `updateCrowd()` (global `operator new` counter);
- deep overlap (> 20 % of the combined radius) among near/mid agents below 2 % (0 measured).

The hashes are also the same bits on MSVC, GCC 13, Clang 18 (x86-64) and Android arm64 (Meta Quest
3): elementary functions are CySkalyr's exact ones. `scripts/verify_simd.py` compares the crowd demo
digests of a SIMD build and a scalar-only build (see [Validation](Validation.md)).

Measured (Windows x64, MSVC Release, 24 logical cores, shared machine; 22 000 agents: one run of
the regression, other rows: `tests/Measurements.cpp`):

| Scenario | ms / frame |
| --- | --- |
| 22 000 agents (all LODs), 1 thread scalar | 16.5 |
| 22 000 agents, 16 threads scalar / AVX-512 | 1.6 / 1.7 |
| 50 000 agents, 24 threads scalar / AVX-512 | 2.0 / 1.8 |
| 100 000 agents, 24 threads scalar / AVX-512 | 3.3 / 3.0 |
| 100 000 analytical agents, 1 thread | ≈ 60 ns / agent including grid, bookkeeping and navmesh checks |

Integration notes: positions are in cm, stored as floats relative to `CrowdConfig::origin` (a
`cyskalyr::DVec3`, LWC rebasing); agent defaults are radius 35 cm, max speed 140 cm/s, up +Z;
agents of different domains never avoid each other; Surface agents are re-projected in `prepare()`.
