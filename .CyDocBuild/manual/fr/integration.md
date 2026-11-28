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

`CyVekyr::Core` est le cœur statique, `CyVekyr::CyVekyr` son interface d’ensemble et `CyVekyr::CyprismeBridge` le pont optionnel. Le paquet résout automatiquement `Threads::Threads`.

```cmake
find_package(CyVekyr 0.1 CONFIG REQUIRED)
target_link_libraries(app PRIVATE CyVekyr::CyVekyr)
if(CyVekyr_HAS_CYPRISME_BRIDGE)
    target_link_libraries(app PRIVATE CyVekyr::CyprismeBridge)
endif()
```

## Géométrie et propriété {#geometry}

Implémentez `INavGeometryProvider` ou utilisez `TriangleMeshProvider`. Construisez le fournisseur avant la navigation et conservez-le pendant la vie des domaines/mondes qui le référencent. Collecte de triangles et requêtes géométriques peuvent se faire simultanément sur les workers : les lectures doivent être thread-safe.

Le pont Cyprisme consomme la géométrie de collision. Les triangles de rendu seuls et ceux sans `BlocksCollision` sont exclus. Ajoutez les instances du fournisseur et appelez `build()` avant la navigation.

## Threading {#threading}

Modifiez mondes, domaines, obstacles, trajets et foule uniquement depuis le thread propriétaire de navigation/jeu. Les workers construisent les tuiles depuis des entrées immuables ; commits et évictions se font sur le thread propriétaire.

Le `IJobSystem::parallelFor` injecté doit attendre la fin de tous les callbacks. Ne rappelez pas CyVekyr depuis ces callbacks. Géométrie, gravité, vues et job systems doivent survivre aux objets stockant leurs pointeurs.

## Intégration moteur {#engine}

Dans un ECS, conservez les identifiants foule/requête et les éventuelles couches de connaissance par agent. Exécutez la perception, actualisez le monde puis appliquez positions et vitesses aux transformations/contrôleurs.

Implémentez `IDebugDraw` pour lignes, points, triangles et boîtes. `NavWorld::debugDraw` émet des coordonnées monde en doubles ; ramenez-les à l’origine caméra. Aucune API graphique n’est imposée.

Suivez les points de passage ou utilisez le déplacement sur surface Ground pour les contrôleurs physiques. L’application réalise les actions hors maillage et l’attachement aux plateformes. Consultez les [options](doc:configuration) et le [dépannage](doc:troubleshooting).
