---
id: memory
title: Connaissance et découverte des agents
description: Composer les couches, partager les observations et gérer la découverte.
section: Manuel
parent: paths
order: 4
sourceRevision: 1
---

## Choisir la connaissance {#modes}

| Mode | Comportement |
| --- | --- |
| `Omniscient` | Terrain et états réels des obstacles. |
| `KnownMap_DynamicFog` | Terrain statique connu ; obstacles dynamiques mémorisés. |
| `PartialMemory` | Cellules explorées ou carte fournie, avec espace inconnu optimiste. |
| `NaiveExplorer` | Cellules explorées seules, avec multiplicateur de coût de l’inconnu. |

Sans vue, la planification est omnisciente. L’espace inconnu reste une hypothèse ; un trajet optimiste peut être invalidé ensuite.

## Composer les couches {#layers}

Conservez des `NavMemoryLayer` persistantes pour les connaissances personnelles, d’escouade, de faction et de carte de base. `LayeredKnowledgeView` référence jusqu’à quatre couches sans copie. L’exploration les combine ; les observations d’obstacles les plus récentes gagnent. À date égale, la couche la plus personnelle prime.

`setAllStaticKnown(true)` crée une carte de base. Les dangers mémorisés et `unknownAreaCostMultiplier` orientent les trajets vers l’exploration ou les zones connues ; les dangers comptent pour les chemins et pour les champs de flux créés avec la vue, sauf en mode `Omniscient`. Couches et vues doivent survivre aux requêtes qui les référencent.

## Observer et replanifier {#observations}

L’application décide ce que perçoit un agent. Fournissez les observations avec `NavWorld::observe(layer, domain, eye, radius, time)` ou les fonctions de plus bas niveau comme `observeArea` ; `eye` est un `cyskalyr::DVec3` et `radius` s’exprime en centimètres. Affectez sa vue à `PathRequestDesc::view`.

Estimations, trajets macro et raffinement utilisent ces croyances. Une géométrie ou un obstacle bloquant découvert peut poser `PathFlag_PathInvalidatedByDiscovery` et déclencher la replanification. Continuez de fournir la position actuelle et utilisez la nouvelle version de la requête au lieu de suivre indéfiniment d’anciens points.

## Partager et oublier {#sharing}

`mergeMemories(target, source, policy)` combine exploration, états d’obstacles et dangers. `newerTimestampWins` préserve les rapports récents ; `confidenceScale` modélise une information indirecte. Le rapport d’un éclaireur sur un pont peut rediriger l’escouade avant qu’elle le voie.

`decayMemory` réduit la confiance et peut oublier l’exploration ancienne. Utilisez une même horloge de simulation pour observer, fusionner et oublier.
