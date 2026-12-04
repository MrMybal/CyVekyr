---
id: quickstart
title: Build and find a route
description: Install the package and run a complete Ground example.
section: Manual
parent: overview
order: 1
revision: 1
---

## Build the library {#build}

Install CMake 3.24+, Python 3 and a C++20 compiler. Windows presets require Visual Studio 2022 with Desktop development with C++. CyVekyr builds against installed CySkalyr (0.12.0 or later) and CySokl (0.3.1) packages: the presets look for them next to the checkout, in `../CySkalyr/build/install` and `../CySokl/build/install` (`install-linux` on Linux, with a `-shared` suffix for the shared flavour).

```powershell
git clone https://github.com/MrMybal/CyVekyr.git
cd CyVekyr
python scripts/build.py --install-prefix build/install
```

The default Windows test preset builds in Release against the static flavour; `--preset windows-x64-tests-shared` uses the shared one. On Linux the helper chooses Ninja `portable-tests` (exercised with GCC 13 and Clang 18); macOS has never been built. For Android, see [platforms](doc:configuration#platforms).

## Create a consumer {#consumer}

Save this as the consumer's `CMakeLists.txt`. Configure it with `CMAKE_PREFIX_PATH` listing the absolute CyVekyr installation directory and the CySkalyr and CySokl prefixes it was built with, all of the same flavour (static or shared).

```cmake
cmake_minimum_required(VERSION 3.24)
project(NavigationSample LANGUAGES CXX)
find_package(CyVekyr 0.2 CONFIG REQUIRED)
add_executable(navigation_sample main.cpp)
target_link_libraries(navigation_sample PRIVATE CyVekyr::CyVekyr)
```

```powershell
cmake -S . -B build "-DCMAKE_PREFIX_PATH=<CyVekyr>/build/install;<CySkalyr>/build/install;<CySokl>/build/install"
```

Replace the placeholders with absolute paths. With the shared flavour on Windows, copy the CySkalyr and CySokl DLLs next to the executable (see [CMake package](doc:integration#cmake)).

## A complete route {#route}

Save this as `main.cpp`. It lays a 64 m floor (6400 cm) facing up, generates its walkable tiles and routes between two points on it.

```cpp
#include <cyvekyr/CyVekyr.h>
#include <cstdio>

int main() {
    // Cyngine frame: +X forward, +Y right, +Z up; 1.0 = 1 cm.
    cyvekyr::TriangleMeshProvider geometry;
    geometry.addQuad({0, 0, 0}, {6400, 0, 0}, {6400, 6400, 0}, {0, 6400, 0}, 4, 4);
    geometry.build();

    cyvekyr::UniformGravity gravity; // up = +Z, 981 cm/s^2
    cyvekyr::GroundNavMesh ground(geometry, gravity);
    ground.buildTilesInRegion(geometry.worldBounds());
    const cyvekyr::FinePathResult path = cyvekyr::findFinePath(
        ground, {1000, 1000, 0}, {5400, 5400, 0});
    std::printf("found=%d waypoints=%zu length=%.1f cm\n",
                path.found, path.waypoints.size(), path.length);
    return path.found ? 0 : 1;
}
```

Build and run `navigation_sample` (under `Release/` with Visual Studio). Success prints `found=1` with a nonzero waypoint count and the length in centimetres. This synchronous example suits tools and small scenes. Use [progressive requests](doc:paths#requests) for gameplay work spread over frames.

## Explore examples {#examples}

The Windows test preset produces `ThreeDomainsGroundSurfaceFlight`, `HighSpeedPredictiveStreaming`, `NaiveVsSharedMemoryExploration` and `MassiveCrowd50kAgentsDemo` in `build/windows-x64-tests/examples/Release/` (`build/portable-tests/examples/` on Linux). They illustrate domains, predictive streaming, discovery and shared-goal crowds, all in centimetres with +Z up.
