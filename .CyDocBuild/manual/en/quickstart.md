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

Install CMake 3.24+, Python 3 and a C++20 compiler. Windows presets require Visual Studio 2022 with Desktop development with C++.

```powershell
git clone https://github.com/MrMybal/CyVekyr.git
cd CyVekyr
python scripts/build.py --install-prefix build/install
```

The default Windows test preset builds in Release. On Linux/macOS the helper chooses Ninja `portable-tests`; runtime certification is not established for those targets.

## Create a consumer {#consumer}

Save this as the consumer's `CMakeLists.txt`, with `CMAKE_PREFIX_PATH` pointing to the absolute installation directory.

```cmake
cmake_minimum_required(VERSION 3.24)
project(NavigationSample LANGUAGES CXX)
find_package(CyVekyr 0.1 CONFIG REQUIRED)
add_executable(navigation_sample main.cpp)
target_link_libraries(navigation_sample PRIVATE CyVekyr::CyVekyr)
```

## A complete route {#route}

Save this as `main.cpp`. It generates walkable tiles on a flat box and routes between two points on its upper face.

```cpp
#include <cyvekyr/CyVekyr.h>
#include <cstdio>

int main() {
    cyvekyr::TriangleMeshProvider geometry;
    geometry.addBox({0, -0.5, 0}, {16, 0.5, 16});
    geometry.build();

    cyvekyr::UniformGravity gravity;
    cyvekyr::GroundNavMesh ground(geometry, gravity);
    ground.buildTilesInRegion(geometry.worldBounds());
    const auto path = cyvekyr::findFinePath(
        ground, {-10, 0, -10}, {10, 0, 10});
    std::printf("found=%d waypoints=%zu\n",
                path.found, path.waypoints.size());
    return path.found ? 0 : 1;
}
```

Build and run `navigation_sample` (under `Release/` with Visual Studio). Success prints `found=1` with a nonzero waypoint count. This synchronous example suits tools and small scenes. Use [progressive requests](doc:paths#requests) for gameplay work spread over frames.

## Explore examples {#examples}

The Windows test preset produces `ThreeDomainsGroundSurfaceFlight`, `HighSpeedPredictiveStreaming`, `NaiveVsSharedMemoryExploration` and `MassiveCrowd50kAgentsDemo` in `build/windows-x64-tests/examples/Release/`. They illustrate domains, predictive streaming, discovery and shared-goal crowds.
