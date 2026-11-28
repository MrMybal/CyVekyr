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

Activez `NavWorldDesc::enableCrowd`, choisissez `crowd.capacity` avant de créer les agents et injectez un `IJobSystem` pour paralléliser. `CrowdAgentDesc` fournit position, rayon, vitesse, domaine et cible ou identifiant de champ.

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

Définissez les observateurs avec `setViewers` pour choisir le LOD selon distance et hystérésis. Les agents analytiques conviennent à la simulation lointaine, sans garantie de collision rapprochée.

## Coordonnées et déterminisme {#determinism}

Les positions sont des floats relatifs à `CrowdConfig::origin` ; les positions monde sont des doubles. Choisissez une origine adaptée et utilisez les accesseurs publics.

La répétabilité de `stateHash64()` exige les mêmes entrées, le même build, un `dt` fixe, les réglages numériques déterministes et le streaming déterministe. La parité entre compilateurs/architectures n’est pas promise. Le dispatch SIMD choisit les noyaux disponibles ; SVE utilise NEON.

Consultez `CrowdStats` pour population, effectifs LOD, agents arrivés et temps de mise à jour. Dimensionnez la capacité à l’initialisation.
