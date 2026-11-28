---
id: domains
title: Choisir un domaine de locomotion
description: Ground, Surface, Volumetric3D, repères mobiles et voies dirigées.
section: Manuel
parent: overview
order: 2
sourceRevision: 1
---

## Ground {#ground}

`GroundNavMesh` génère une navigation 2.5D tuilée pour les agents portés par le terrain. Il rastérise les triangles, filtre pente et dégagement, connecte les marches et érode la surface selon le rayon de l’agent. Adaptez la génération aux agents à guider.

La gravité uniforme fournit un repère plan. La gravité radiale utilise un tuilage cube-sphère autour du centre planétaire et des repères tangents entre les faces. Les chemins suivent relief et courbure planétaire.

Utilisez des liens hors maillage pour sauts, échelles, ascenseurs et portes, avec sens et multiplicateurs de coût. Votre contrôleur réalise l’action associée.

## Surface {#surface}

`SurfaceNavGraph` gère sols, murs, plafonds, coques et sphères. Les arêtes soudées connectent les faces si l’angle entre normales respecte `SurfaceNavConfig::maxDihedralDeg` ; le dégagement se mesure selon la normale.

Orientez les personnages avec position, normale et tangente des `NavWaypoint`. L’évitement utilise le plan tangent local. Surface a un seul niveau de résolution dans cette version ; la reprojection des agents de foule se fait dans `prepare()`.

## Volumetric3D {#volume}

`VolumetricSvo` gère vol, espace et déplacement sous-marin. Une tuile vide n’a qu’une feuille racine. La géométrie subdivise les régions occupées jusqu’à la profondeur configurée et est gonflée selon le rayon de l’agent. Lazy Theta* simplifie les routes par des tests de visibilité.

Choisissez `tileSize`, `maxDepth` et rayon selon les obstacles et la mémoire. Un grand monde vide n’exige pas des voxels uniformément denses.

## Repères et voies {#frames}

`LocalNavGridSystem` gère des repères mobiles imbriqués. Construisez les domaines en espace local, convertissez avec `localToWorld`/`worldToLocal` et utilisez `pointVelocityWorld` pour le déplacement porté par une plateforme. Les chemins restent locaux lorsque le repère bouge.

`ZoneGraph` représente des polylignes dirigées avec largeur, tags et limites de vitesse. `findRoute` et les curseurs de voie conviennent aux routes ou couloirs. Reliez-les aux déplacements de votre application.
