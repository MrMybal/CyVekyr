# Mass crowds and flow fields

## Flow fields (`FlowField`, `FlowFieldManager`)

- **Macro layer**: reverse Dijkstra from the goal over the macro graph (islands + optimistic
  unknown tiles) — distance and next hop per macro node.
- **Fine layer**: per tile, lazily, Dijkstra over the tile's fine nodes seeded by downhill exits
  toward cheaper macro nodes — a steering target per polygon / face / leaf.
- `direction()` is const, thread-safe and allocation-free; a missing fine tile falls back to the
  macro layer and is pushed into a lock-free ring processed by `processRequests()` (called by
  `CrowdSimulator::prepare`). `refreshStale()` recomputes fields whose domain changed.

## Crowd (`CrowdSimulator`)

`updateCrowd(dt)`:

1. Hashed grid: parallel keys, stable serial counting sort (analytical agents excluded).
2. Velocities (parallel): flow field or target → preferred velocity (tangent-projected for Ground and
   Surface) → per-LOD avoidance. ORCA lines / planes come from the SIMD kernel, the RVO2 linear
   programs run scalar; only the previous state is read.
3. Integration (parallel): `GroundNavMesh::moveAlongSurface` (slides along walls, keeps the fine
   node), SVO blocked test, analytical advance with periodic re-snap.
4. LOD reassignment every `updatePeriod` frames.

Guarantees checked by `MassCrowdDeterminismRegression` on 20 000 ground agents (two crossing
streams) + 2 000 drones over 90 frames:

- `stateHash64` identical for 1 and 16 threads, and for Scalar, SSE2, AVX2 and AVX-512;
- **0** heap allocation inside `updateCrowd()` (global `operator new` counter);
- 0 deep overlap (> 20 % of the combined radius) among near/mid agents.

Measured (24 logical cores, Windows, host under load):

| Scenario | ms / frame |
| --- | --- |
| 22 000 agents (all LODs), 1 thread scalar | 15–17.6 |
| 22 000 agents, 16 threads scalar / AVX-512 | 1.8–2.1 / 1.5–1.7 |
| 50 000 agents, 24 threads scalar / AVX-512 | 4.5 / 3.1 |
| 100 000 agents, 24 threads scalar / AVX-512 | 5.8 / 5.7 |
| 100 000 analytical agents, 1 thread | 5.9 (≈ 59 ns / agent including grid and bookkeeping) |

Integration notes: positions are floats relative to `CrowdConfig::origin` (LWC rebasing); agents of
different domains never avoid each other; Surface agents are re-projected in `prepare()`.
