---
id: crowds
title: Crowds and flow fields
description: Configure capacity, shared goals, simulation LODs and replay.
section: Manual
parent: overview
order: 5
revision: 1
---

## Initialize {#setup}

Enable `NavWorldDesc::enableCrowd`, choose `crowd.capacity` before population creation and inject `IJobSystem` for parallel work. `CrowdAgentDesc` supplies position, radius (35 cm by default), maximum speed (140 cm/s), domain, up vector (+Z by default) and target or flow-field ID.

Different locomotion domains do not avoid one another. Physical interactions between them belong to the application.

## Share destination work {#flow}

Use `NavWorld::createFlowField(domain, goal, view)` for shared destinations and `setAgentFlowField` to assign agents. A reverse macro traversal guides global movement; fine tile fields are built lazily. Missing fine data falls back to the macro direction.

Standalone simulators need `prepare()` followed by `updateCrowd(dt)`. Preparation processes field requests and projects Surface agents; it may allocate. `NavWorld::update` performs both. The hot crowd update uses preallocated storage.

## Simulation detail {#lod}

| LOD | Avoidance |
| --- | --- |
| `Lod0_Near` | ORCA every frame. |
| `Lod1_Mid` | ORCA on staggered periods. |
| `Lod2_Far` | Periodic simplified separation. |
| `Lod3_Analytical` | Analytical advance, without avoidance or spatial-grid membership. |

Set viewers with `setViewers` to select LOD by distance and hysteresis; `AgentLodConfig` places the thresholds at 4000, 12000 and 30000 cm by default. Analytical agents suit distant simulation: their way is checked on the Ground navmesh 1 frame in 16, so between two checks they may enter a wall by a few steps, and they do not avoid each other.

Crowd agents cross off-mesh links in a straight line (`AgentFlag_OnLink`), in the direction of the link. `AgentFlag_Stuck` marks an agent held for 2 s by walls, holes or obstacles, or without walkable ground around it.

## Coordinates and determinism {#determinism}

Positions are floats relative to `CrowdConfig::origin`, a `cyskalyr::DVec3`; world positions are doubles. Choose an origin near the population and use the public accessors such as `agentPosition`.

`stateHash64()` is identical for 1 or N threads and for Scalar or any SIMD level. Given identical inputs, a fixed `dt`, `CYVEKYR_DETERMINISTIC=ON` and deterministic streaming, it also gives the same bits on MSVC, GCC and Clang (x86-64) and on Android arm64, because the elementary functions are CySkalyr's exact ones; `libraryFloatEnvironmentIsStrict()` reports whether the library was compiled for this. Runtime SIMD dispatch selects supported kernels, capped by `cysokl::setMaxCpuBackend`; SVE currently uses NEON.

Inspect `CrowdStats` for population, LOD counts, reached agents and update time. Size capacity at initialization.
