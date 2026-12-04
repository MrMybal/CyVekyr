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

`CyVekyr::Core` is the static core, `CyVekyr::CyVekyr` its umbrella interface and `CyVekyr::CyprismeBridge` the optional bridge. The package resolves `Threads::Threads` and CySkalyr 0.12.0 or later, which brings CySokl 0.3.1. List the CyVekyr, CySkalyr and CySokl prefixes in `CMAKE_PREFIX_PATH`, all of the same flavour (static or shared): one flavour per process.

```cmake
find_package(CyVekyr 0.2 CONFIG REQUIRED)
target_link_libraries(app PRIVATE CyVekyr::CyVekyr)
if(CyVekyr_HAS_CYPRISME_BRIDGE)
    target_link_libraries(app PRIVATE CyVekyr::CyprismeBridge)
endif()
```

With the shared flavour on Windows, copy `$<TARGET_RUNTIME_DLLS:app>` next to the executable in a post-build step, as `tests/consumer/CMakeLists.txt` does. On Android, ship `libcyskalyr.so` and `libcysokl.so` with the app and give the NDK toolchain `-DCyVekyr_DIR`, `-DCySkalyr_DIR` and `-DCySokl_DIR`.

## Frame and units {#units}

CyVekyr uses Cyngine's frame and unit, shared with CySkalyr, Cyprisme and Unreal: +X forward, +Y right, +Z up, left-handed, and 1.0 = 1 cm for every position, length, speed, default and tolerance (gravity is 981 cm/s²). A triangle's front is the side `cross(b - a, c - a)` points to, so its vertices are clockwise seen from the front: a floor quad `(x0, y0) → (x1, y0) → (x1, y1) → (x0, y1)` at height z faces up.

The API writes types in full: `cyskalyr::DVec3` world positions, `cyskalyr::DAabb` boxes (`lower`, `upper`), `cyskalyr::DQuat` rotations (x, y, z, w; `fromAxisAngle` needs a unit axis), `cyskalyr::Vec3` / `Vec2` local vectors and `cysokl::u32` integers. `WorldPos`, `double3`, `Aabb3d`, `Quatd`, CyVekyr's own `Vec2` / `Vec3`, `SectorCoord` and `GeometryMath.h` are gone; for sectors use `cyskalyr::sectorOf`, `localInSector` and `worldFromSector` (sectors of 2^16 cm). Convert a scene authored in metres or Y-up once, at the boundary.

## Geometry and ownership {#geometry}

Implement `INavGeometryProvider` or use `TriangleMeshProvider`. Build the provider before navigation and keep it alive while domains/worlds reference it. Triangle collection and geometry queries may run concurrently on tile workers: reads must be thread-safe.

The Cyprisme bridge (`cyvekyr::bridge::CyprismeGeometryProvider`, Cyprisme 0.4 or later) consumes collision geometry in the same frame and unit, without conversion. Place each instance with a `cyskalyr::DMat4`, for example `addFile(path, cyskalyr::DMat4::fromTranslation(offset))`, and check the returned `Status`. Render-only triangles and triangles without `BlocksCollision` are excluded. Call `build()` after the last instance and before navigation.

## Threading {#threading}

Mutate worlds, domains, obstacles, routes and crowd state only from the owning navigation/game thread. Workers build tiles from immutable inputs; commits and eviction occur on the owning thread.

An injected `IJobSystem::parallelFor` must block until all callbacks finish. Do not call back into CyVekyr from those callbacks. Geometry, gravity, views and job systems must outlive objects storing their pointers.

## Engine integration {#engine}

In an ECS, store crowd/request IDs and optional knowledge layers per agent. Run perception, update the world, then apply resulting positions and velocities to transforms/controllers.

Implement `IDebugDraw` for lines, points, triangles and boxes. `NavWorld::debugDraw` emits world-space `cyskalyr::DVec3` coordinates in centimetres; rebase them relative to the camera. No graphics API is required.

Follow waypoints or use Ground movement along its surface for physical controllers. Your application handles off-mesh actions and platform attachment. Consult [options](doc:configuration) and [troubleshooting](doc:troubleshooting).
