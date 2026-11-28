---
id: troubleshooting
title: Troubleshoot integration
description: Resolve missing packages, stalled paths and crowd setup problems.
section: Manual
parent: integration
order: 8
revision: 1
---

## Package not found {#package}

Install the library and set the consumer's `CMAKE_PREFIX_PATH` to that installation, not the source folder. Confirm `lib/cmake/CyVekyr/CyVekyrConfig.cmake` exists. Match compiler, architecture and configuration with the static libraries. Bridge consumers also need Cyprisme.

## A route waits or fails {#route}

Verify the requested domain is enabled, geometry is built and alive, and start/goal positions lie within bounds. Check radius, slope, clearance and geometry flags. Ensure tiles are built or requested.

Read `PathStage`, flags and `refinedReachesGoal`. Advance `update` every frame and report the agent's current position. Inspect invoker positions, pending streaming counts and tile requests if waiting persists.

## Discovery blocks a passage {#discovery}

Optimistic knowledge can produce this result. Record the observation, advance pathfinding and consume the updated request version. `PathFlag_PathInvalidatedByDiscovery` denotes discovery-driven replanning. Share the report with agents that should know.

## Crowd behavior {#crowd}

Check capacity, targets/field assignments and domain pointers. Standalone users must call `prepare()`. Set viewers for appropriate LODs. Analytical agents do not avoid, and different domains do not avoid each other.

For replay, compare identical states with fixed `dt`, the same build and deterministic streaming. Async timing and different compiler/architecture builds fall outside the guarantee.

## Local manual is blank {#manual}

Extract the archive and keep `Documentation.html` with all of `DocData/`. Open the file in a browser, rather than GitHub's source view. Allow its local scripts according to browser policy and keep scripts/styles in their original relative locations.
