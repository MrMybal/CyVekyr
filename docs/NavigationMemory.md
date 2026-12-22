# Navigation memory

## Layers (`NavMemoryLayer`)

- Explored bitset per (domain, level-0 tile): 16 bits (2.5D) / 64 bits (3D). ~56 bytes per explored
  tile including hash-map overhead (8 bytes of payload).
- Obstacle memories `(ObstacleId, Open/Blocked/Destroyed, observedTime, confidence)`, sorted by id.
- Learned danger / cost multipliers per memory cell.
- `setAllStaticKnown(true)` turns a layer into a base map.

## Views (`LayeredKnowledgeView` implements `INavKnowledgeView`)

Up to 4 layers stacked without copy (personal → squad → faction → base map). Cells: union of layers.
Obstacles: freshest observation wins (ties: the most personal layer).

| Mode | Static terrain | Dynamic obstacles | Unknown territory |
| --- | --- | --- | --- |
| `Omniscient` | everything | truth | — |
| `KnownMap_DynamicFog` | everything | as remembered, optimistic if never seen | — |
| `PartialMemory` | explored cells (or a base-map layer) | as remembered | freespace × multiplier |
| `NaiveExplorer` | explored cells only | as remembered | freespace × `unknownAreaCostMultiplier` (1.0 by default; 0.8 curious, 3 cautious) |

## Planning with beliefs

- **Macro (HpaGraph)**: islands of tiles the agent has not explored (< half of the cells) become the
  tile's unknown node; obstacles block only if believed so. An edge costs its length, times the cost
  of the link it takes, times the danger of the islands on either side: the geometric mean over the
  cells that the island reaches (a deadly cell can be walked round, a zone under fire cannot).
- **Fine (`KnowledgeSearchGraph`)**: real nodes in known cells, one optimistic node per unknown cell,
  frontier edges from known nodes into adjacent unknown cells; danger multiplies known edges.
  Corridors mixing both are smoothed by `smoothMixedPath` (unknown stretches flagged
  `Waypoint_Unknown`).
- **Flow fields** made with a view follow the same dangers, on the macro graph and in their tiles.
  They are computed again when `INavKnowledgeView::dangerRevision()` changes.
- Dangers do not count for `Omniscient` views. A danger learned later does not interrupt a finished
  path; it counts from the next plan on.
- **FastEstimate** never uses truth the agent does not have.

## Discovery and replanning

The game feeds perception: `observeArea(layer, domain, eye, radius, time, truth)` with `eye` a
`cyskalyr::DVec3` and `radius` in cm (explored cells + true states of obstacles in range) or
`observeObstacle(...)`. Each `AnytimePathfinder::step` compares
the view revision; if an obstacle on the macro route or the fine corridor is now believed blocking,
or a segment through newly revealed cells is blocked on the real geometry, the request gets
`PathFlag_PathInvalidatedByDiscovery` and is replanned incrementally from the agent position.

## Sharing and forgetting

- `mergeMemories(target, source, policy)` — explored cells, obstacles, dangers;
  `newerTimestampWins`, `confidenceScale` (hearsay), `minConfidence`. Of two reports of the same time
  the more certain one is kept: memories exchanged back and forth do not wear out.
- `decayMemory(layer, now, {halfLifeSeconds, forgetBelow, forgetExploredAfter})` (defaults 120 s,
  0.1, never).

Validated scenarios: a naive explorer and a dynamic-fog agent walk into a hidden barricade, get
invalidated and reach the goal through the other corridor (window sizes 3, 4, 5); a scout's report on
a destroyed bridge, merged into the squad, makes a squad mate avoid it before ever seeing it, an
older contradicting report is ignored, a newer repair report restores the bridge, and the faction's
hearsay fades after ten half-lives.
