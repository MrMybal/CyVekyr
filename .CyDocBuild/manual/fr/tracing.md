---
id: tracing
title: Déboguer avec CyInsightLib
description: Capturer les portées, workers, compteurs et frames de navigation dans la session de votre application.
section: Manuel
parent: integration
order: 10
sourceRevision: 1
---

## Compiler une bibliothèque instrumentée {#build}

Activez `CYVEKYR_TRACE=ON` pour instrumenter CyVekyr. La valeur par défaut est OFF. L’instrumentation reste privée à l’implémentation de CyVekyr et à son pont géométrique optionnel ; elle n’instrumente pas CySkalyr, CySokl ou Cyprisme.

```powershell
cmake --preset windows-x64-tests -B build/windows-x64-trace -DCYVEKYR_TRACE=ON
cmake --build build/windows-x64-trace --config Release
build/windows-x64-trace/examples/Release/CyInsightNavigation.exe capture.cytrace
```

L’exemple possède une session, simule un monde de navigation et une foule, affiche l’empreinte de la foule et écrit la capture. Un échec du démarrage du suivi est signalé ; la navigation s’exécute quand même. Recompilez avec `-DCYVEKYR_TRACE=OFF` pour retirer l’instrumentation. L’exemple OFF réalise la même simulation sans créer de capture ni lier le runtime CyInsightLib.

## Utiliser un runtime commun {#runtime}

CMake réutilise une cible `CyInsightLib::Headers` existante, puis cherche un paquet CyInsightLib 0.1.0 installé. Sinon, il récupère la révision d’intégration `fc67532b4e4d4a848820e537b594ccb003ef3895` depuis le [dépôt privé CyInsightLib](https://github.com/MrMybal/CyInsightLib). Utilisez votre gestionnaire d’identifiants Git habituel. Aucun identifiant ne doit figurer dans les fichiers du projet ou les URL.

Le runtime récupéré est partagé. Ses réglages sont limités à sa configuration ; ils ne changent ni la variante de liaison ni le suivi des autres bibliothèques. Tous les modules instrumentés d’une application doivent résoudre le même fichier runtime. Les exécutables Windows construits ici reçoivent sa DLL à côté d’eux. Les applications Linux et Android doivent distribuer le runtime partagé avec leurs chemins de chargement habituels.

Une première configuration peut demander un accès GitHub même avec le suivi OFF, car les en-têtes du SDK restent configurés. Hors ligne, utilisez un paquet installé via `CMAKE_PREFIX_PATH` ou la surcharge CMake `FETCHCONTENT_SOURCE_DIR_CYINSIGHTLIB` pointant sur les sources de la révision figée.

## Confier la session à l’application {#session}

CyVekyr ne démarre ni n’arrête de session, n’ouvre aucun fichier de trace et ne lit pas les données en direct. Votre application le fait une seule fois pour ses bibliothèques, selon le [guide d’intégration CyInsightLib](https://github.com/MrMybal/CyInsightLib/blob/main/docs/Integration.md).

Pour consommer un paquet CyVekyr instrumenté installé, fournissez aussi une installation partagée compatible de CyInsightLib dans `CMAKE_PREFIX_PATH`. Le paquet résout cette dépendance et fournit la cible commune de règles `CyVekyr::Trace` :

```cmake
find_package(CyVekyr 0.2 CONFIG REQUIRED)
target_link_libraries(app PRIVATE CyVekyr::CyVekyr)
if(CyVekyr_TRACE_ENABLED)
    target_link_libraries(app PRIVATE CyVekyr::Trace)
endif()
```

L’application peut ensuite démarrer `cyi::Session`, délimiter ses frames et appeler `Pump()` en collecte manuelle. `Read()` peut allouer : gardez-le dans le code de contrôle ou d’interface, hors de la frame mesurée. Fermez les portées, détruisez les mondes et rejoignez les workers producteurs avant d’arrêter la session ou de décharger des modules. Ne gérez pas une session dans `DllMain` ou un destructeur statique de DLL.

Un paquet OFF installé n’exige ni runtime ni paquet SDK CyInsightLib. Les en-têtes publics de CyVekyr ne contiennent pas de macros de suivi. Pour changer l’instrumentation d’une bibliothèque précompilée, recompilez cette bibliothèque ; une définition de compilation dans l’application ne retire pas les sondes existantes.

## Lire une capture {#capture}

Les portées portent le préfixe `CyVekyr.`. Elles couvrent les mises à jour du monde, l’ordonnancement et les commits du streaming, la construction des tuiles, les recherches fines et macro, les champs de flux, la mémoire, les foules et les lots de travail. L’application délimite les frames. CyVekyr nomme ses propres threads de jobs et de construction, sans renommer ceux d’un autre système de jobs.

Les compteurs comprennent `CyVekyr.Crowd.active`, `CyVekyr.Crowd.reached`, `CyVekyr.Streaming.pending`, `CyVekyr.Streaming.in_flight`, `CyVekyr.Streaming.committed` et `CyVekyr.World.tiles_cut`. Les valeurs comprennent les temps de streaming et de recherche du monde, en millisecondes. Les requêtes rejetées et invalidations explicites émettent des événements de diagnostic.

Le suivi a un coût d’exécution et utilise des buffers par thread. Dimensionnez-les selon la charge et échauffez les producteurs avant de mesurer les allocations en régime établi. En mode OFF, les macros et leurs arguments disparaissent à la compilation. Les captures contiennent des emplacements source et des données d’exécution ; choisissez leur destination dans l’application et gardez-les hors du contrôle de sources.
