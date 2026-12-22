---
id: crowds
title: Foules et champs de flux
description: Configurer capacité, objectifs partagés, LOD et répétabilité.
section: Manuel
parent: overview
order: 5
sourceRevision: 1
---

## Initialiser {#setup}

Activez `NavWorldDesc::enableCrowd`, choisissez `crowd.capacity` avant de créer les agents et injectez un `IJobSystem` pour paralléliser. `CrowdAgentDesc` fournit position, rayon (35 cm par défaut), vitesse maximale (140 cm/s), domaine, vecteur haut (+Z par défaut) et cible ou identifiant de champ.

Les domaines de locomotion différents ne s’évitent pas. Les interactions physiques entre eux relèvent de l’application.

## Partager le calcul vers une destination {#flow}

Utilisez `NavWorld::createFlowField(domain, goal, view)` pour une destination commune et `setAgentFlowField` pour affecter les agents. Un parcours macro inverse guide le mouvement global ; les champs fins sont créés à la demande. Sans données fines, la direction macro sert de repli.

Un simulateur autonome exige `prepare()` puis `updateCrowd(dt)`. La préparation traite les demandes de champs et projette les agents Surface ; elle peut allouer. `NavWorld::update` réalise les deux étapes. La boucle critique utilise le stockage préalloué.

## Détail de simulation {#lod}

| LOD | Évitement |
| --- | --- |
| `Lod0_Near` | ORCA à chaque frame. |
| `Lod1_Mid` | ORCA à périodes décalées. |
| `Lod2_Far` | Séparation simplifiée périodique. |
| `Lod3_Analytical` | Avancement analytique, sans évitement ni présence dans la grille. |

Définissez les observateurs avec `setViewers` pour choisir le LOD selon distance et hystérésis ; `AgentLodConfig` place les seuils à 4000, 12000 et 30000 cm par défaut. Les agents analytiques conviennent à la simulation lointaine : leur trajet est contrôlé sur le navmesh Ground 1 frame sur 16 ; entre deux contrôles ils peuvent entrer de quelques pas dans un mur, et ils ne s’évitent pas entre eux.

Les agents de foule franchissent les liens hors maillage en ligne droite (`AgentFlag_OnLink`), dans le sens du lien. `AgentFlag_Stuck` signale un agent retenu 2 s par un mur, un trou ou un obstacle, ou sans sol praticable autour de lui.

## Coordonnées et déterminisme {#determinism}

Les positions sont des floats relatifs à `CrowdConfig::origin`, un `cyskalyr::DVec3` ; les positions monde sont des doubles. Choisissez une origine proche de la population et utilisez les accesseurs publics comme `agentPosition`.

`stateHash64()` est identique avec 1 ou N threads et en Scalar comme à tout niveau SIMD. Avec les mêmes entrées, un `dt` fixe, `CYVEKYR_DETERMINISTIC=ON` et le streaming déterministe, il donne aussi les mêmes bits sous MSVC, GCC et Clang (x86-64) et sur Android arm64, car les fonctions élémentaires sont celles, exactes, de CySkalyr ; `libraryFloatEnvironmentIsStrict()` indique si la bibliothèque a été compilée pour cela. Le dispatch SIMD choisit les noyaux disponibles, plafonnés par `cysokl::setMaxCpuBackend` ; SVE utilise NEON.

Consultez `CrowdStats` pour population, effectifs LOD, agents arrivés et temps de mise à jour. Dimensionnez la capacité à l’initialisation.
