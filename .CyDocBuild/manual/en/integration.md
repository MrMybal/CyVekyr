---
id: integration
title: Integrate with an application
description: Use CMake targets, geometry providers and ownership contracts.
section: Manual
parent: overview
order: 6
revision: 1
---

## CMake package {#cmake}

`CyVekyr::Core` is the static core, `CyVekyr::CyVekyr` its umbrella interface and `CyVekyr::CyprismeBridge` the optional bridge. The package resolves `Threads::Threads` automatically.

```cmake
find_package(CyVekyr 0.1 CONFIG REQUIRED)
target_link_libraries(app PRIVATE CyVekyr::CyVekyr)
if(CyVekyr_HAS_CYPRISME_BRIDGE)
    target_link_libraries(app PRIVATE CyVekyr::CyprismeBridge)
endif()
```

## Geometry and ownership {#geometry}

Implement `INavGeometryProvider` or use `TriangleMeshProvider`. Build the provider before navigation and keep it alive while domains/worlds reference it. Triangle collection and geometry queries may run concurrently on tile workers: reads must be thread-safe.

The Cyprisme bridge consumes collision geometry. Render-only triangles and triangles without `BlocksCollision` are excluded. Add provider instances and call `build()` before navigation.

## Threading {#threading}

Mutate worlds, domains, obstacles, routes and crowd state only from the owning navigation/game thread. Workers build tiles from immutable inputs; commits and eviction occur on the owning thread.

An injected `IJobSystem::parallelFor` must block until all callbacks finish. Do not call back into CyVekyr from those callbacks. Geometry, gravity, views and job systems must outlive objects storing their pointers.

## Engine integration {#engine}

In an ECS, store crowd/request IDs and optional knowledge layers per agent. Run perception, update the world, then apply resulting positions and velocities to transforms/controllers.

Implement `IDebugDraw` for lines, points, triangles and boxes. `NavWorld::debugDraw` emits world-space double coordinates; rebase them relative to the camera. No graphics API is required.

Follow waypoints or use Ground movement along its surface for physical controllers. Your application handles off-mesh actions and platform attachment. Consult [options](doc:configuration) and [troubleshooting](doc:troubleshooting).
