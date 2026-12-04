---
id: integration
title: Intégrer dans une application
description: Utiliser les cibles CMake, fournisseurs de géométrie et contrats de propriété.
section: Manuel
parent: overview
order: 6
sourceRevision: 1
---

## Paquet CMake {#cmake}

`CyVekyr::Core` est le cœur statique, `CyVekyr::CyVekyr` son interface d’ensemble et `CyVekyr::CyprismeBridge` le pont optionnel. Le paquet résout `Threads::Threads` et CySkalyr 0.12.0 ou ultérieure, qui apporte CySokl 0.3.1. Listez les préfixes de CyVekyr, CySkalyr et CySokl dans `CMAKE_PREFIX_PATH`, tous de la même variante (statique ou partagée) : une seule variante par processus.

```cmake
find_package(CyVekyr 0.2 CONFIG REQUIRED)
target_link_libraries(app PRIVATE CyVekyr::CyVekyr)
if(CyVekyr_HAS_CYPRISME_BRIDGE)
    target_link_libraries(app PRIVATE CyVekyr::CyprismeBridge)
endif()
```

Avec la variante partagée sous Windows, copiez `$<TARGET_RUNTIME_DLLS:app>` à côté de l’exécutable dans une étape post-build, comme le fait `tests/consumer/CMakeLists.txt`. Sous Android, livrez `libcyskalyr.so` et `libcysokl.so` avec l’application et passez `-DCyVekyr_DIR`, `-DCySkalyr_DIR` et `-DCySokl_DIR` à la toolchain du NDK.

## Repère et unités {#units}

CyVekyr utilise le repère et l’unité de Cyngine, partagés avec CySkalyr, Cyprisme et Unreal : +X vers l’avant, +Y à droite, +Z vers le haut, main gauche, et 1.0 = 1 cm pour chaque position, longueur, vitesse, valeur par défaut et tolérance (la gravité vaut 981 cm/s²). La face avant d’un triangle est le côté vers lequel pointe `cross(b - a, c - a)` : ses sommets tournent dans le sens horaire vus de face. Un quad de sol `(x0, y0) → (x1, y0) → (x1, y1) → (x0, y1)` à la hauteur z regarde donc vers le haut.

L’API écrit les types en entier : positions monde `cyskalyr::DVec3`, boîtes `cyskalyr::DAabb` (`lower`, `upper`), rotations `cyskalyr::DQuat` (x, y, z, w ; `fromAxisAngle` exige un axe unitaire), vecteurs locaux `cyskalyr::Vec3` / `Vec2` et entiers `cysokl::u32`. `WorldPos`, `double3`, `Aabb3d`, `Quatd`, les `Vec2` / `Vec3` propres à CyVekyr, `SectorCoord` et `GeometryMath.h` ont disparu ; pour les secteurs, utilisez `cyskalyr::sectorOf`, `localInSector` et `worldFromSector` (secteurs de 2^16 cm). Convertissez une scène conçue en mètres ou en Y-up une seule fois, à la frontière.

## Géométrie et propriété {#geometry}

Implémentez `INavGeometryProvider` ou utilisez `TriangleMeshProvider`. Construisez le fournisseur avant la navigation et conservez-le pendant la vie des domaines/mondes qui le référencent. Collecte de triangles et requêtes géométriques peuvent se faire simultanément sur les workers : les lectures doivent être thread-safe.

Le pont Cyprisme (`cyvekyr::bridge::CyprismeGeometryProvider`, Cyprisme 0.4 ou ultérieure) consomme la géométrie de collision dans le même repère et la même unité, sans conversion. Placez chaque instance avec une `cyskalyr::DMat4`, par exemple `addFile(path, cyskalyr::DMat4::fromTranslation(offset))`, et vérifiez le `Status` renvoyé. Les triangles de rendu seuls et ceux sans `BlocksCollision` sont exclus. Appelez `build()` après la dernière instance et avant la navigation.

## Threading {#threading}

Modifiez mondes, domaines, obstacles, trajets et foule uniquement depuis le thread propriétaire de navigation/jeu. Les workers construisent les tuiles depuis des entrées immuables ; commits et évictions se font sur le thread propriétaire.

Le `IJobSystem::parallelFor` injecté doit attendre la fin de tous les callbacks. Ne rappelez pas CyVekyr depuis ces callbacks. Géométrie, gravité, vues et job systems doivent survivre aux objets stockant leurs pointeurs.

## Intégration moteur {#engine}

Dans un ECS, conservez les identifiants foule/requête et les éventuelles couches de connaissance par agent. Exécutez la perception, actualisez le monde puis appliquez positions et vitesses aux transformations/contrôleurs.

Implémentez `IDebugDraw` pour lignes, points, triangles et boîtes. `NavWorld::debugDraw` émet des coordonnées monde `cyskalyr::DVec3` en centimètres ; ramenez-les à l’origine caméra. Aucune API graphique n’est imposée.

Suivez les points de passage ou utilisez le déplacement sur surface Ground pour les contrôleurs physiques. L’application réalise les actions hors maillage et l’attachement aux plateformes. Consultez les [options](doc:configuration) et le [dépannage](doc:troubleshooting).
