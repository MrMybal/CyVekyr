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

Installez CMake 3.24+, Python 3 et un compilateur C++20. Les presets Windows exigent Visual Studio 2022 avec Développement Desktop en C++. CyVekyr se compile contre les paquets installés de CySkalyr (0.12.0 ou ultérieure) et de CySokl (0.3.1) : les presets les cherchent à côté du dépôt, dans `../CySkalyr/build/install` et `../CySokl/build/install` (`install-linux` sous Linux, avec le suffixe `-shared` pour la variante partagée).

```powershell
git clone https://github.com/MrMybal/CyVekyr.git
cd CyVekyr
python scripts/build.py --install-prefix build/install
```

Le preset de tests Windows par défaut compile en Release contre la variante statique ; `--preset windows-x64-tests-shared` utilise la variante partagée. Sous Linux, le script choisit Ninja `portable-tests` (exercé avec GCC 13 et Clang 18) ; macOS n’a jamais été compilé. Pour Android, voir les [plateformes](doc:configuration#platforms).

## Créer un consommateur {#consumer}

Enregistrez ce contenu dans le `CMakeLists.txt` du consommateur. Configurez-le avec un `CMAKE_PREFIX_PATH` qui liste le chemin absolu d’installation de CyVekyr et les préfixes CySkalyr et CySokl utilisés pour le compiler, tous de la même variante (statique ou partagée).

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

Remplacez les emplacements entre chevrons par des chemins absolus. Avec la variante partagée sous Windows, copiez les DLL de CySkalyr et CySokl à côté de l’exécutable (voir le [paquet CMake](doc:integration#cmake)).

## Un trajet complet {#route}

Enregistrez ce code dans `main.cpp`. Il pose un sol de 64 m (6400 cm) orienté vers le haut, génère ses tuiles praticables et cherche un chemin entre deux de ses points.

```cpp
#include <cyvekyr/CyVekyr.h>
#include <cstdio>

int main() {
    // Repère Cyngine : +X avant, +Y droite, +Z haut ; 1.0 = 1 cm.
    cyvekyr::TriangleMeshProvider geometry;
    geometry.addQuad({0, 0, 0}, {6400, 0, 0}, {6400, 6400, 0}, {0, 6400, 0}, 4, 4);
    geometry.build();

    cyvekyr::UniformGravity gravity; // haut = +Z, 981 cm/s^2
    cyvekyr::GroundNavMesh ground(geometry, gravity);
    ground.buildTilesInRegion(geometry.worldBounds());
    const cyvekyr::FinePathResult path = cyvekyr::findFinePath(
        ground, {1000, 1000, 0}, {5400, 5400, 0});
    std::printf("found=%d waypoints=%zu length=%.1f cm\n",
                path.found, path.waypoints.size(), path.length);
    return path.found ? 0 : 1;
}
```

Compilez puis lancez `navigation_sample` (dans `Release/` avec Visual Studio). Le succès affiche `found=1`, un nombre de points non nul et la longueur en centimètres. Cet exemple synchrone convient aux outils et petites scènes. Utilisez les [requêtes progressives](doc:paths#requests) pour répartir le travail du jeu sur plusieurs frames.

## Explorer les exemples {#examples}

Le preset Windows produit `ThreeDomainsGroundSurfaceFlight`, `HighSpeedPredictiveStreaming`, `NaiveVsSharedMemoryExploration` et `MassiveCrowd50kAgentsDemo` dans `build/windows-x64-tests/examples/Release/` (`build/portable-tests/examples/` sous Linux). Ils illustrent les domaines, le streaming prédictif, la découverte et les foules partageant un objectif, tous en centimètres avec +Z vers le haut.
