# CyVekyr 0.1.0

Source version: **0.1.0**. No Alpha, Beta or Stable designation is established for this version.

## Available in the source tree

- Standalone C++20 `CyVekyr::Core` (+ umbrella `CyVekyr::CyVekyr`) with CMake package export.
- Ground (planar and planetary), Surface and Volumetric3D domains, LocalNavGrid, ZoneGraph,
  dynamic obstacles, predictive invokers, async / deterministic tile streaming.
- HPA* macro graph with connectivity components, FastEstimate probe, AnytimePathfinder (LOD 0/1/2)
  with a time-sliced PathQueue.
- Navigation memory (layers, knowledge views, merging, decay, discovery-driven replanning).
- Hierarchical flow fields, deterministic SoA crowd with ORCA 2D/3D SIMD kernels and 4 LODs.
- Optional `CyVekyr::CyprismeBridge`, four examples, regression tests, measurements and scripts.
- English and French manual generated with CyDoc **0.2.0**, independently of the library version.

## Known limitations

- Windows x64 (MSVC 19.44) is the locally exercised target. Linux, macOS and Android build paths exist
  (presets, `build_android.py`) but are not certified by this version; NEON kernels were not executed.
- Determinism is guaranteed for identical inputs, build, fixed dt and the deterministic streaming
  mode; cross-compiler / cross-architecture bit parity is not promised.
- Surface crowd agents are re-projected in `CrowdSimulator::prepare()` (outside the hot loop).
- Closed (hollow) meshes produce sealed interior islands; they are disconnected and never routed
  through, but consume a little memory.
- The SVE dispatch slot is reserved (SVE CPUs run the NEON kernels).

## Tracking

Report problems through the [GitHub issue tracker](https://github.com/MrMybal/CyVekyr/issues).
These notes are not an exhaustive bug list.
