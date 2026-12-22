---
id: paths
title: Charger les tuiles et affiner les trajets
description: Soumettre les requêtes, interpréter les estimations et avancer le raffinement.
section: Manuel
parent: domains
order: 3
sourceRevision: 1
---

## Soumettre les requêtes {#requests}

Conservez le fournisseur de géométrie initialisé pendant toute la vie du monde. Ground est actif par défaut ; activez les autres domaines dans `NavWorldDesc` et sélectionnez-les dans `request.profile.domain`. Sans `NavWorldDesc::gravity`, le monde utilise une `UniformGravity` orientée +Z vers le haut.

```cpp
cyvekyr::NavWorldDesc desc;
desc.geometry = &geometry;
desc.pathBudgetMs = 1.0;
cyvekyr::NavWorld world(desc);
cyvekyr::PathRequestDesc request;
request.start = {1000, 1000, 0}; // cyskalyr::DVec3, cm
request.goal = {5400, 5400, 0};
const cyvekyr::PathRequestId id = world.requestPath(request);
world.update(1.0 / 60.0);
const cyvekyr::PathState* state = world.pathfinder().get(id);
```

Une demande produit une estimation immédiate. Appelez `world.update(dt)` à chaque frame pour avancer streaming, obstacles, chemins en file et foule. `request.profile` décrit par défaut un humain (`AgentProfile` : rayon de 40 cm, hauteur de 180 cm, vitesse maximale de 500 cm/s) ; `spider()`, `drone()` et `fighter()` couvrent les autres domaines.

## Interpréter la qualité {#quality}

| Résultat | Signification |
| --- | --- |
| `DefinitelyBlocked` | La connaissance disponible établit une destination bloquée ou déconnectée. |
| `LikelyPassable` | Les données résidentes indiquent un trajet possible ; le chemin exact n’est pas prêt. |
| `Uncertain_NeedsRefinement` | Cellules inconnues, tuiles absentes ou contrôles incomplets demandent du travail. |
| `ExactReady` | La requête progressive possède un trajet exact jusqu’à l’objectif. |

`PathStage` passe par Estimated, Macro, Refining, Refined puis Complete, ou finit en Failed. Une fenêtre Refined peut s’arrêter avant l’objectif : vérifiez `refinedReachesGoal`. Suivez les points affinés utilisables et alimentez `updateAgentPosition(id, position)`. Annulez les demandes inutiles.

## Garder les tuiles résidentes {#streaming}

Enregistrez un `NavInvokerDesc` avec `streamer().addInvoker()`, puis actualisez position/vitesse à chaque frame. Un invoker demande toujours son rayon proche (4800 cm par défaut). Au-delà de 1500 cm/s, il devient prédictif : la couverture avant s’allonge de vitesse × anticipation (2 s) plus la distance de freinage à 1200 cm/s², et à partir de 8000 cm/s (deux fois le pas de niveau de 4000 cm/s), chaque doublement de vitesse demande un niveau de résolution plus grossier.

Les fenêtres de trajet demandent aussi les tuiles absentes. `PathFlag_WaitingForTiles` indique une attente du streaming. Les workers construisent depuis la géométrie immuable ; les commits se font sur le thread propriétaire. Réservez `flush()`, bloquant, aux outils.

Quand la géométrie fixe change, appelez `streamer().waitForBuilds()`, modifiez-la, puis incrémentez `INavGeometryProvider::revision()` (`TriangleMeshProvider::build()` le fait après de nouveaux `add*()`). Les mises à jour suivantes reconstruisent les tuiles concernées. Redéfinissez `changedRegionsSince()` pour dire où se trouve le changement ; sinon, toutes les tuiles résidentes sont reconstruites. Sans streamer, appelez `domain.rebuildOutdatedTiles()`.

## Obstacles et budgets {#obstacles}

Ajoutez des obstacles boîte, cylindre, capsule ou convexes par `world.obstacles()`. Les dimensions sont en centimètres et `rotation` est un `cyskalyr::DQuat` ; cylindres et capsules sont dressés selon leur +Z local ; les plans convexes sont des `cyskalyr::DPlane` à normales sortantes (`signedDistance(plane, p) <= 0` à l’intérieur). Un changement géométrique découpe les tuiles concernées ; `setState` change un état de porte sans reconstruire sa géométrie. Les chemins actifs et les champs de flux suivent les deux : un chemin coupé est recalculé et porte `PathFlag_PathInvalidatedByDiscovery` ; une requête refusée est relancée après un changement.

`pathBudgetMs` contrôle la recherche en file ; `commitBudgetMs` contrôle les commits de tuiles. Le reste de la frame a son propre coût. Consultez `frameStats()` et les compteurs du streamer. Pour les replays, utilisez un pas fixe et `TileStreamerConfig::deterministic = true` ; la disponibilité asynchrone dépend de l’ordonnancement.
