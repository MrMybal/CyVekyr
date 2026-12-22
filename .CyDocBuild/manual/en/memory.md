---
id: memory
title: Agent knowledge and discovery
description: Compose knowledge layers, share observations and handle discovery.
section: Manual
parent: paths
order: 4
revision: 1
---

## Choose knowledge {#modes}

| Mode | Behavior |
| --- | --- |
| `Omniscient` | Actual terrain and obstacle states. |
| `KnownMap_DynamicFog` | Known static terrain; remembered dynamic obstacles. |
| `PartialMemory` | Explored cells or supplied base map, with optimistic unknown space. |
| `NaiveExplorer` | Explored cells only, with an unknown-area cost multiplier. |

A missing view means omniscient planning. Unknown space is an assumption, so an optimistic route may later be invalidated.

## Compose layers {#layers}

Keep persistent `NavMemoryLayer` objects for personal, squad, faction and base-map knowledge. `LayeredKnowledgeView` references up to four layers without copies. Exploration combines layers; freshest obstacle observations win. Timestamp ties favor the more personal layer.

`setAllStaticKnown(true)` makes a base-map layer. Danger memories and `unknownAreaCostMultiplier` bias routing toward exploration or known areas; dangers count for paths and for flow fields made with the view, except in `Omniscient` mode. Layers and views must outlive every request referencing them.

## Observe and replan {#observations}

The application decides what an agent perceives. Feed observations through `NavWorld::observe(layer, domain, eye, radius, time)` or lower-level helpers such as `observeArea`; `eye` is a `cyskalyr::DVec3` and `radius` is in centimetres. Set `PathRequestDesc::view` to the agent's view.

Fast estimates, macro paths and fine refinement use those beliefs. Newly discovered blocking geometry or obstacles can set `PathFlag_PathInvalidatedByDiscovery` and trigger replanning. Keep feeding the current agent position and consume the updated request version rather than indefinitely following cached waypoints.

## Share and forget {#sharing}

`mergeMemories(target, source, policy)` combines exploration, obstacle states and danger. `newerTimestampWins` preserves fresh reports; `confidenceScale` can model hearsay. A scout's bridge report can redirect a squad before it sees the bridge.

`decayMemory` reduces confidence and can forget old exploration. Use one simulation clock for observations, merging and decay.
