<table width="100%">
  <tr>
    <td width="300" align="left" valign="top">
      <a href="Documentation/Documentation.html#/en/overview">Manual (local HTML)</a><br>
      <a href="https://github.com/MrMybal/CyVekyr">Repository</a><br><br>
      <sub>README</sub><br>
      <a href="README.md">English</a> · <a href="README.fr.md">Français</a>
    </td>
    <td width="400" align="center" valign="middle">
      <strong>CyVekyr</strong><br><sub>C++20 navigation</sub>
    </td>
    <td width="300" align="right" valign="top">
      <p><sub>Library license</sub><br><a href="LICENSE"><strong>MIT</strong></a></p>
      <p><sub>Source version</sub><br><a href="VERSION.md"><strong>0.2.1</strong></a><br><sub>Stage not designated</sub></p>
      <p><sub>Build from source · Windows x64</sub></p>
    </td>
  </tr>
</table>

<h1 align="center">CyVekyr</h1>

Multi-scale navigation, spatial memory and crowd simulation for C++20 games and simulation tools. Developed for **Cyngine**, CyVekyr also works as a standalone library on the CySkalyr/CySokl base, with optional CyInsightLib tracing.

> **Source version 0.2.1**
>
> No Alpha, Beta or Stable designation is established. Exercised on Windows x64, Linux x64 and Android arm64 (Meta Quest 3), static and shared. Read the [version notes and known limitations](VERSION.md).

## What you can build

Use one geometry provider to guide pedestrians across terrain, surface agents along walls and ceilings, and flying agents through three-dimensional space. Request a quick feasibility estimate, then refine the route over later frames. Agents can plan from their own observations and share discoveries with a squad or faction.

For crowds heading to a common destination, shared flow fields and simulation LODs reduce repeated work. The library supplies renderer-independent debug primitives; your application owns rendering, perception, character movement and gameplay.

## Features

| Area | Available behavior |
| --- | --- |
| Ground | Tiled 2.5D NavMesh, uniform or radial planetary gravity, cube-sphere tiling, off-mesh links and dynamic obstacle cutting. |
| Surface | Graphs over floors, walls, ceilings and hulls, a configurable dihedral limit, and waypoint normals and tangents. |
| Volumetric3D | Sparse voxel octrees, Lazy Theta* path search and three-dimensional ORCA avoidance. |
| Streaming and pathfinding | Predictive invokers, HPA* macro routes, bounded fine refinement and a sliding route window. |
| Navigation memory | Omniscient, dynamic fog, partial-memory and exploration modes; personal, squad, faction and base-map layers. |
| Crowds | Aligned SoA storage, shared hierarchical flow fields, four simulation LODs and Scalar/SSE2/AVX2/AVX-512/NEON dispatch. |
| Integration | CMake package exports, moving local frames, directed lanes, an optional Cyprisme bridge and abstract debug drawing. |

CyVekyr uses Cyngine's frame and unit: +X forward, +Y right, +Z up, left-handed, **1.0 = 1 cm**; positions are `cyskalyr::DVec3` and every type comes from CySkalyr and CySokl, so nothing is converted at the boundary.

Deterministic replay requires identical inputs, a fixed time step and deterministic streaming. Elementary functions are CySkalyr's exact ones: the reference scenes give the same bits on MSVC, GCC, Clang (x86-64) and Android arm64, with 1 or N threads and with every SIMD level. Allocation-free crowd updates apply to `updateCrowd()` after setup; `prepare()` can allocate.

---

## Installation

Build from source with **CMake 3.24+**, a **C++20 compiler** and **Python 3** for the helper scripts. On Windows, the presets use **Visual Studio 2022 with Desktop development with C++**. The core uses the C++ standard library and system threads.

```powershell
git clone https://github.com/MrMybal/CyVekyr.git
cd CyVekyr
python scripts/build.py --install-prefix build/install
```

Use the installed package in your application:

```cmake
find_package(CyVekyr 0.2 CONFIG REQUIRED)
target_link_libraries(game PRIVATE CyVekyr::CyVekyr)
```

Configure the consumer with `CMAKE_PREFIX_PATH` listing the absolute paths of `build/install` and of the CySkalyr 0.9 and CySokl 0.2 prefixes it was built with (same flavour, static or shared). Include `<cyvekyr/CyVekyr.h>`. See the [integration contract](docs/ConsumerHandoff.md) for ownership and threading rules.

Open [Documentation/Documentation.html](Documentation/Documentation.html#/en/overview) from your local checkout or an extracted source archive. Keep its complete `DocData/` directory beside it. Reading requires no server or Node.js. GitHub's file browser shows HTML source; open the downloaded file in a browser to use the reader.

## Source, build and required libraries

<details>
<summary>Build options, examples and validation</summary>

```powershell
python scripts/build.py
python scripts/validate.py --scalar
python scripts/verify_simd.py
```

The default Windows test preset builds five console examples under `build/windows-x64-tests/examples/Release/`:

- `CyInsightNavigation`: application-owned trace session and a navigation/crowd capture.
- `ThreeDomainsGroundSurfaceFlight`: ground, wall/ceiling and flight routes.
- `HighSpeedPredictiveStreaming`: predictive tile requests.
- `NaiveVsSharedMemoryExploration`: discovery and memory sharing.
- `MassiveCrowd50kAgentsDemo`: a shared-goal crowd simulation.

For the optional bridge, install Cyprisme first, set `CYPRISME_PREFIX` to its installation directory, then run `python scripts/validate.py --with-cyprisme`. CMake also accepts `CYVEKYR_CYPRISME_PREFIX`.

Main options: `CYVEKYR_DETERMINISTIC`, `CYVEKYR_ENABLE_SIMD`, `CYVEKYR_ENABLE_AVX512`, `CYVEKYR_ENABLE_CYPRISME`, `CYVEKYR_CYPRISME_AUTO`, `CYVEKYR_BUILD_TESTS`, `CYVEKYR_BUILD_EXAMPLES`, `CYVEKYR_BUILD_MEASUREMENTS`, `CYVEKYR_SANITIZE_ADDRESS` and `CYVEKYR_WARNINGS_AS_ERRORS`.

Linux/macOS have Ninja `portable` and `portable-tests` presets (Linux is exercised with GCC 13 and Clang 18; macOS has never been built). Android arm64 has `python scripts/build_android.py [--shared] [--run-tests]`, which requires an NDK and runs the tests on a device through adb. `python scripts/build_deps.py --variant debug|asan` builds the dependencies for Debug and AddressSanitizer runs. See [VERSION.md](VERSION.md).

</details>

## Debugging with CyInsightLib

Configure with `-DCYVEKYR_TRACE=ON` to record CyVekyr scopes, workers and counters. The `CyInsightNavigation` example owns the session and writes a `.cytrace` capture. The default OFF mode removes the macros and runtime dependency from CyVekyr binaries.

CMake reuses the application's SDK or an installed package, otherwise fetching the guide's pinned GitHub revision. Initial configuration can therefore need access to the private repository even in OFF mode; an installed package or `FETCHCONTENT_SOURCE_DIR_CYINSIGHTLIB` supports offline builds. See the [complete guide](Documentation/Documentation.html#/en/tracing).

---

## License

CyVekyr uses the [MIT license](LICENSE). Copyright © 2026 MrMybal CyberAlien.

| Library · source | License · terms | Use / scope |
| --- | --- | --- |
| [CyInsightLib 0.1.0](https://github.com/MrMybal/CyInsightLib) | [MIT](third_party/CyInsightLib.LICENSE.txt) | Build headers; optional shared runtime for CyVekyr tracing. |
| [Cyprisme](https://github.com/MrMybal/Cyprism) | [MIT](https://github.com/MrMybal/Cyprism/blob/main/LICENSE) | Optional geometry bridge; disabled by default. |
| [CyDoc 0.2.0](https://github.com/MrMybal/CyDoc) | [MIT notice](Documentation/DocData/notices/CyDoc.LICENSE.txt) | Documentation generation and distributed HTML reader; no C++ runtime dependency. |
| [marked](https://github.com/markedjs/marked) | [MIT notice](Documentation/DocData/notices/marked.LICENSE.txt) | CyDoc Markdown generation. |
| [Prism](https://github.com/PrismJS/prism) | [MIT notice](Documentation/DocData/notices/prismjs.LICENSE.txt) | Build-time code highlighting. |
| [esbuild](https://github.com/evanw/esbuild) | [MIT notice](Documentation/DocData/notices/esbuild.LICENSE.txt) | CyDoc reader bundling. |

The core consumes CySkalyr and CySokl; tracing uses the application's common shared runtime. Retain the full notices supplied with the manual and any optional package you distribute.

## References and links

- [English manual](Documentation/Documentation.html#/en/overview) · [French manual](Documentation/Documentation.html#/fr/overview)
- [Architecture](docs/Architecture.md) · [Consumer integration](docs/ConsumerHandoff.md)
- [Source repository](https://github.com/MrMybal/CyVekyr) · [Issue tracker](https://github.com/MrMybal/CyVekyr/issues)

<details>
<summary>AI Usage</summary>

- [Documentation and project guide](Documentation/DocAI.md): public interfaces and documentation navigation.
- [Documentation build instructions](.CyDocBuild/README.md): regenerate this manual with CyDoc 0.2.0.

</details>
