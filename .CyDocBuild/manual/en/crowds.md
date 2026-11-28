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

Enable `NavWorldDesc::enableCrowd`, choose `crowd.capacity` before population creation and inject `IJobSystem` for parallel work. `CrowdAgentDesc` supplies position, radius, speed, domain and target or flow-field ID.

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

Set viewers with `setViewers` to select LOD by distance and hysteresis. Analytical agents suit distant simulation; they do not offer close-contact collision guarantees.

## Coordinates and determinism {#determinism}

Positions are floats relative to `CrowdConfig::origin`; world positions are doubles. Choose an appropriate origin and use the public accessors.

Repeatable `stateHash64()` requires identical inputs, the same build, fixed `dt`, deterministic compiler settings and deterministic streaming. Cross-compiler/architecture parity is not promised. Runtime SIMD dispatch selects supported kernels; SVE currently uses NEON.

Inspect `CrowdStats` for population, LOD counts, reached agents and update time. Size capacity at initialization.
