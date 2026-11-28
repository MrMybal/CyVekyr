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

Conservez le fournisseur de géométrie initialisé pendant toute la vie du monde. Ground est actif par défaut ; activez les autres domaines dans `NavWorldDesc` et sélectionnez-les dans `request.profile.domain`.

```cpp
cyvekyr::NavWorldDesc desc;
desc.geometry = &geometry;
desc.pathBudgetMs = 1.0;
cyvekyr::NavWorld world(desc);
cyvekyr::PathRequestDesc request;
request.start = {-10, 0, -10};
request.goal = {10, 0, 10};
const auto id = world.requestPath(request);
world.update(1.0 / 60.0);
const auto* state = world.pathfinder().get(id);
```

Une demande produit une estimation immédiate. Appelez `world.update(dt)` à chaque frame pour avancer streaming, obstacles, chemins en file et foule.

## Interpréter la qualité {#quality}

| Résultat | Signification |
| --- | --- |
| `DefinitelyBlocked` | La connaissance disponible établit une destination bloquée ou déconnectée. |
| `LikelyPassable` | Les données résidentes indiquent un trajet possible ; le chemin exact n’est pas prêt. |
| `Uncertain_NeedsRefinement` | Cellules inconnues, tuiles absentes ou contrôles incomplets demandent du travail. |
| `ExactReady` | La requête progressive possède un trajet exact jusqu’à l’objectif. |

`PathStage` passe par Estimated, Macro, Refining, Refined puis Complete, ou finit en Failed. Une fenêtre Refined peut s’arrêter avant l’objectif : vérifiez `refinedReachesGoal`. Suivez les points affinés utilisables et alimentez `updateAgentPosition(id, position)`. Annulez les demandes inutiles.

## Garder les tuiles résidentes {#streaming}

Enregistrez un `NavInvokerDesc` avec `streamer().addInvoker()`, puis actualisez position/vitesse à chaque frame. Les invokers prédictifs étendent la couverture de vitesse × anticipation plus distance de freinage ; une haute vitesse peut demander une résolution plus grossière.

Les fenêtres de trajet demandent aussi les tuiles absentes. `PathFlag_WaitingForTiles` indique une attente du streaming. Les workers construisent depuis la géométrie immuable ; les commits se font sur le thread propriétaire. Réservez `flush()`, bloquant, aux outils.

## Obstacles et budgets {#obstacles}

Ajoutez des obstacles boîte, cylindre, capsule ou convexes. Un changement géométrique découpe les tuiles concernées ; `setState` change un état de porte sans reconstruire sa géométrie.

`pathBudgetMs` contrôle la recherche en file ; `commitBudgetMs` contrôle les commits de tuiles. Le reste de la frame a son propre coût. Consultez `frameStats()` et les compteurs du streamer. Pour les replays, utilisez un pas fixe et `TileStreamerConfig::deterministic = true` ; la disponibilité asynchrone dépend de l’ordonnancement.
