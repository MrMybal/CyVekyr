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

`GroundNavMesh` génère une navigation 2.5D tuilée pour les agents portés par le terrain. Il rastérise les triangles, filtre pente et dégagement, connecte les marches et érode la surface selon le rayon de l’agent. Les défauts de `GroundNavConfig` conviennent à un humain : tuiles de 3200 cm, cellules de 50 cm, rayon de 40 cm, hauteur de 180 cm, marche de 45 cm et pente maximale de 45°. Adaptez la génération aux agents à guider.

`UniformGravity` vaut par défaut +Z vers le haut et 981 cm/s² ; elle fournit un repère plan. `RadialGravity` utilise un tuilage cube-sphère autour du centre planétaire et des repères tangents entre les faces. Les chemins suivent relief et courbure planétaire. Seuls les triangles dont la face avant regarde vers le haut, dans la limite de pente, sont praticables.

Utilisez des liens hors maillage pour sauts, échelles, ascenseurs et portes, avec sens et multiplicateurs de coût. Votre contrôleur réalise l’action associée ; les agents de foule traversent en ligne droite.

## Surface {#surface}

`SurfaceNavGraph` gère sols, murs, plafonds, coques et sphères. Les arêtes soudées connectent les faces si l’angle entre normales respecte `SurfaceNavConfig::maxDihedralDeg` (100° par défaut) ; le dégagement (`agentHeight`, 50 cm) se mesure selon la normale avant. Autres défauts : morceaux de 1600 cm, rayon de 25 cm, tolérance de soudure de 0,1 cm. Les agents marchent sur la face avant : un intérieur demande une géométrie tournée vers l’intérieur, comme celle que produit `addBox(..., inward = true)`. Les triangles plus grands que `SurfaceNavConfig::maxFaceSize` (400 cm par défaut) sont découpés à la construction ; un obstacle bloque chaque face qu’il touche, donc des faces plus petites donnent des détours plus serrés.

Orientez les personnages avec position, normale et tangente des `NavWaypoint`. L’évitement utilise le plan tangent local. Surface a un seul niveau de résolution dans cette version ; la reprojection des agents de foule se fait dans `prepare()`.

## Volumetric3D {#volume}

`VolumetricSvo` gère vol, espace et déplacement sous-marin. Une tuile vide n’a qu’une feuille racine. La géométrie subdivise les régions occupées jusqu’à la profondeur configurée et est gonflée selon le rayon de l’agent. Lazy Theta* simplifie les routes par des tests de visibilité.

Choisissez `tileSize` (6400 cm par défaut), `maxDepth` (6, soit des feuilles de 100 cm) et `agentRadius` (50 cm) selon les obstacles et la mémoire. Un grand monde vide n’exige pas des voxels uniformément denses.

## Repères et voies {#frames}

`LocalNavGridSystem` gère des repères mobiles imbriqués. Chaque `FrameTransform` contient une `cyskalyr::DRigidTransform pose` relative à son parent, avec ses vitesses linéaire et angulaire. Construisez les domaines en espace local, convertissez avec `localToWorld`/`worldToLocal` et utilisez `pointVelocityWorld` pour le déplacement porté par une plateforme. Les chemins restent locaux lorsque le repère bouge ; `waypointsToWorld` les convertit.

`ZoneGraph` représente des polylignes dirigées avec largeur (300 cm par défaut), tags et limites de vitesse en cm/s. `findRoute` et les curseurs de voie conviennent aux routes ou couloirs. Reliez-les aux déplacements de votre application.
