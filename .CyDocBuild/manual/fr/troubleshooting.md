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

Si CMake trouve CyVekyr mais pas CySkalyr (ou CySokl), les préfixes des dépendances manquent : ajoutez à `CMAKE_PREFIX_PATH` les préfixes CySkalyr et CySokl utilisés pour compiler CyVekyr. Avec la toolchain du NDK Android, passez plutôt `-DCyVekyr_DIR`, `-DCySkalyr_DIR` et `-DCySokl_DIR`.

## Versions ou variantes discordantes {#versions}

Un test de liaison qui signale des versions différentes entre en-têtes et bibliothèques de CySkalyr ou CySokl (le test `Contracts`, ou `versions match=0` affiché par le consommateur) indique des objets compilés contre un ancien préfixe. Après un changement de préfixe CySkalyr ou CySokl, recompilez tout avec `python scripts/validate.py --clean` (ou `build_android.py --clean`) : les préfixes publiés gardent les dates de leurs sources, et un build incrémental peut manquer le changement.

Ne mélangez pas les variantes : chaque module du processus utilise les préfixes CySkalyr et CySokl de la variante employée pour compiler CyVekyr, tous deux statiques ou tous deux partagés. Avec la variante partagée, livrez les DLL (Windows) ou `libcyskalyr.so` et `libcysokl.so` (Android) à côté du programme.

## Un trajet attend ou échoue {#route}

Vérifiez domaine actif, géométrie construite et vivante, départ et objectif dans les limites. Contrôlez rayon, pente, dégagement et flags géométriques. Assurez-vous que les tuiles sont construites ou demandées.

Lisez `PathStage`, les flags et `refinedReachesGoal`. Appelez `update` à chaque frame et fournissez la position actuelle. Inspectez positions des invokers, compteurs d’attente et demandes de tuiles si l’attente persiste.

## Scène en mètres ou en Y-up {#units}

Trajets introuvables, sols entièrement érodés par un rayon de 40 cm, murs pris pour des sols ou agents Surface du mauvais côté signalent souvent une scène hors du repère Cyngine. Convertissez une seule fois, à la frontière : multipliez chaque longueur par 100 et réordonnez les axes en +X vers l’avant, +Y à droite, +Z vers le haut. Une source en main droite est alors reflétée : permutez deux sommets de chaque triangle pour que les faces avant restent tournées vers l’extérieur. Ne compensez pas par les réglages : chaque valeur par défaut et chaque tolérance est en centimètres.

## Une rotation est fausse {#rotation}

`cyskalyr::DQuat::fromAxisAngle` attend un axe unitaire : les builds debug déclenchent une assertion, les autres renvoient un quaternion non unitaire qui déforme obstacles et repères. Normalisez l’axe d’abord. Les composantes sont (x, y, z, w), et un angle positif autour de +Z fait tourner +X vers +Y.

## Une découverte bloque un passage {#discovery}

Une connaissance optimiste peut produire ce résultat. Enregistrez l’observation, avancez la recherche et utilisez la nouvelle version de la requête. `PathFlag_PathInvalidatedByDiscovery` désigne une replanification après découverte. Partagez le rapport avec les agents concernés.

## Comportement de foule {#crowd}

Vérifiez capacité, cibles/champs affectés et pointeurs de domaines. En usage autonome, appelez `prepare()`. Définissez les observateurs pour des LOD appropriés. Les agents analytiques ne s’évitent pas et les domaines différents ne s’évitent pas entre eux.

Pour les replays, comparez des états identiques avec `dt` fixe, `CYVEKYR_DETERMINISTIC=ON` et streaming déterministe. L’ordonnancement asynchrone sort de la garantie. Si les hachages diffèrent d’une machine à l’autre, vérifiez `libraryFloatEnvironmentIsStrict()`.

## Manuel local vide {#manual}

Extrayez l’archive et gardez `Documentation.html` avec tout `DocData/`. Ouvrez le fichier dans un navigateur, plutôt que la vue source GitHub. Autorisez les scripts locaux selon sa politique et conservez les emplacements relatifs des scripts/styles.
