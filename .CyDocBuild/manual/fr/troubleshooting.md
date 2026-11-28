---
id: troubleshooting
title: Dépanner l’intégration
description: Résoudre les paquets absents, trajets bloqués et problèmes de foule.
section: Manuel
parent: integration
order: 8
sourceRevision: 1
---

## Paquet introuvable {#package}

Installez la bibliothèque et faites pointer le `CMAKE_PREFIX_PATH` du consommateur vers cette installation, pas les sources. Vérifiez `lib/cmake/CyVekyr/CyVekyrConfig.cmake`. Faites correspondre compilateur, architecture et configuration avec les bibliothèques statiques. Le pont exige aussi Cyprisme.

## Un trajet attend ou échoue {#route}

Vérifiez domaine actif, géométrie construite et vivante, départ et objectif dans les limites. Contrôlez rayon, pente, dégagement et flags géométriques. Assurez-vous que les tuiles sont construites ou demandées.

Lisez `PathStage`, les flags et `refinedReachesGoal`. Appelez `update` à chaque frame et fournissez la position actuelle. Inspectez positions des invokers, compteurs d’attente et demandes de tuiles si l’attente persiste.

## Une découverte bloque un passage {#discovery}

Une connaissance optimiste peut produire ce résultat. Enregistrez l’observation, avancez la recherche et utilisez la nouvelle version de la requête. `PathFlag_PathInvalidatedByDiscovery` désigne une replanification après découverte. Partagez le rapport avec les agents concernés.

## Comportement de foule {#crowd}

Vérifiez capacité, cibles/champs affectés et pointeurs de domaines. En usage autonome, appelez `prepare()`. Définissez les observateurs pour des LOD appropriés. Les agents analytiques ne s’évitent pas et les domaines différents ne s’évitent pas entre eux.

Pour les replays, comparez des états identiques avec `dt` fixe, même build et streaming déterministe. Ordonnancement asynchrone et builds compilateur/architecture différents sortent de la garantie.

## Manuel local vide {#manual}

Extrayez l’archive et gardez `Documentation.html` avec tout `DocData/`. Ouvrez le fichier dans un navigateur, plutôt que la vue source GitHub. Autorisez les scripts locaux selon sa politique et conservez les emplacements relatifs des scripts/styles.
