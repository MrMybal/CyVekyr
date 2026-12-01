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

If CMake finds CyVekyr but not CySkalyr (or CySokl), the dependency prefixes are missing: add the CySkalyr and CySokl prefixes CyVekyr was built with to `CMAKE_PREFIX_PATH`. With the Android NDK toolchain, pass `-DCyVekyr_DIR`, `-DCySkalyr_DIR` and `-DCySokl_DIR` instead.

## Versions or flavours differ {#versions}

A link test reporting that CySkalyr or CySokl headers and libraries have different versions (the `Contracts` test, or `versions match=0` from the consumer) means objects were built against an earlier prefix. After a CySkalyr or CySokl prefix changes, rebuild everything with `python scripts/validate.py --clean` (or `build_android.py --clean`): published prefixes keep their source dates, so an incremental build can miss the change.

Do not mix flavours: every module of the process uses the CySkalyr and CySokl prefixes of the flavour CyVekyr was built with, both static or both shared. With the shared flavour, ship the DLLs (Windows) or `libcyskalyr.so` and `libcysokl.so` (Android) beside the program.

## A route waits or fails {#route}

Verify the requested domain is enabled, geometry is built and alive, and start/goal positions lie within bounds. Check radius, slope, clearance and geometry flags. Ensure tiles are built or requested.

Read `PathStage`, flags and `refinedReachesGoal`. Advance `update` every frame and report the agent's current position. Inspect invoker positions, pending streaming counts and tile requests if waiting persists.

## Scene in metres or Y-up {#units}

Routes not found, floors eroded away by a 40 cm radius, walls taken for floors or Surface agents on the wrong side usually mean the scene does not use Cyngine's frame. Convert once, at the boundary: multiply every length by 100 and remap the axes to +X forward, +Y right, +Z up. A right-handed source is mirrored by that remap: swap two vertices of each triangle so fronts still face out. Do not rescale the settings instead; every default and tolerance is in centimetres.

## A rotation is wrong {#rotation}

`cyskalyr::DQuat::fromAxisAngle` expects a unit axis: debug builds assert, other builds return a non-unit quaternion that distorts obstacles and frames. Normalise the axis first. Components are (x, y, z, w), and a positive angle about +Z turns +X toward +Y.

## Discovery blocks a passage {#discovery}

Optimistic knowledge can produce this result. Record the observation, advance pathfinding and consume the updated request version. `PathFlag_PathInvalidatedByDiscovery` denotes discovery-driven replanning. Share the report with agents that should know.

## Crowd behavior {#crowd}

Check capacity, targets/field assignments and domain pointers. Standalone users must call `prepare()`. Set viewers for appropriate LODs. Analytical agents do not avoid, and different domains do not avoid each other.

For replay, compare identical states with fixed `dt`, `CYVEKYR_DETERMINISTIC=ON` and deterministic streaming. Async timing falls outside the guarantee. If hashes differ between machines, check `libraryFloatEnvironmentIsStrict()`.

## Local manual is blank {#manual}

Extract the archive and keep `Documentation.html` with all of `DocData/`. Open the file in a browser, rather than GitHub's source view. Allow its local scripts according to browser policy and keep scripts/styles in their original relative locations.
