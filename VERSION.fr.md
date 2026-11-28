# CyVekyr 0.1.0

Version des sources : **0.1.0**. Aucun statut Alpha, Beta ou Stable n’est établi pour cette version.

## Disponible dans les sources

- Bibliothèque C++20 autonome `CyVekyr::Core`, cible d’ensemble `CyVekyr::CyVekyr` et export de paquet CMake.
- Domaines Ground (plan et planétaire), Surface et Volumetric3D, LocalNavGrid, ZoneGraph, obstacles dynamiques, invokers prédictifs et streaming asynchrone ou déterministe.
- Graphe macro HPA* avec composantes connexes, sonde FastEstimate, recherche anytime LOD 0/1/2 et PathQueue à budget temporel.
- Mémoire de navigation : couches, vues de connaissance, fusion, oubli et replanification après découverte.
- Champs de flux hiérarchiques, foule SoA déterministe, noyaux ORCA SIMD 2D/3D et quatre LOD de simulation.
- Pont `CyVekyr::CyprismeBridge` optionnel, quatre exemples, tests de régression et scripts.
- Manuel anglais et français généré avec CyDoc **0.2.0**, indépendant de la version de la bibliothèque.

## Limites connues

- Windows x64 (MSVC 19.44) est la cible exécutée localement. Des parcours Linux, macOS et Android existent, sans certification d’exécution ; les noyaux NEON n’ont pas été exécutés.
- Le déterminisme exige les mêmes entrées, le même build, un `dt` fixe et le streaming déterministe. La parité entre compilateurs ou architectures n’est pas promise.
- Les agents Surface sont reprojetés dans `CrowdSimulator::prepare()`, hors de la boucle critique.
- Les maillages fermés creux produisent des îlots intérieurs isolés, jamais empruntés, qui consomment de la mémoire.
- Le slot de dispatch SVE est réservé ; les processeurs SVE utilisent les noyaux NEON.

## Suivi

Les problèmes peuvent être signalés dans le [suivi GitHub](https://github.com/MrMybal/CyVekyr/issues). Ces notes ne constituent pas une liste exhaustive de bugs.
