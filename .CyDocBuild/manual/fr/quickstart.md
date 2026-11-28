---
id: quickstart
title: Compiler et trouver un trajet
description: Installer le paquet et exécuter un exemple Ground complet.
section: Manuel
parent: overview
order: 1
sourceRevision: 1
---

## Compiler la bibliothèque {#build}

Installez CMake 3.24+, Python 3 et un compilateur C++20. Les presets Windows exigent Visual Studio 2022 avec Développement Desktop en C++.

```powershell
git clone https://github.com/MrMybal/CyVekyr.git
cd CyVekyr
python scripts/build.py --install-prefix build/install
```

Le preset de tests Windows par défaut compile en Release. Sous Linux/macOS, le script choisit Ninja `portable-tests` ; la certification d’exécution de ces cibles n’est pas établie.

## Créer un consommateur {#consumer}

Enregistrez ce contenu dans le `CMakeLists.txt` du consommateur, avec `CMAKE_PREFIX_PATH` pointant vers le chemin absolu d’installation.

```cmake
cmake_minimum_required(VERSION 3.24)
project(NavigationSample LANGUAGES CXX)
find_package(CyVekyr 0.1 CONFIG REQUIRED)
add_executable(navigation_sample main.cpp)
target_link_libraries(navigation_sample PRIVATE CyVekyr::CyVekyr)
```

## Un trajet complet {#route}

Enregistrez ce code dans `main.cpp`. Il génère les tuiles praticables d’une boîte plate et cherche un chemin entre deux points de sa face supérieure.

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

Compilez puis lancez `navigation_sample` (dans `Release/` avec Visual Studio). Le succès affiche `found=1` et un nombre de points non nul. Cet exemple synchrone convient aux outils et petites scènes. Utilisez les [requêtes progressives](doc:paths#requests) pour répartir le travail du jeu sur plusieurs frames.

## Explorer les exemples {#examples}

Le preset Windows produit `ThreeDomainsGroundSurfaceFlight`, `HighSpeedPredictiveStreaming`, `NaiveVsSharedMemoryExploration` et `MassiveCrowd50kAgentsDemo` dans `build/windows-x64-tests/examples/Release/`. Ils illustrent les domaines, le streaming prédictif, la découverte et les foules partageant un objectif.
