---
id: overview
title: CyVekyr
description: Commencer par un trajet, puis choisir streaming, mémoire ou foules.
section: Manuel
order: 0
sourceRevision: 1
---

CyVekyr 0.2.1 est une bibliothèque C++20 de navigation et de foules pour les jeux et simulations. Conçue pour Cyngine, elle repose sur la base Cyngine : CySokl 0.2 pour les types de base et CySkalyr 0.9 ou ultérieure pour les mathématiques (vérifiée avec la 0.10.0). Elle ne demande aucune autre bibliothèque.

## Commencer {#start}

1. [Compiler et exécuter un premier trajet](doc:quickstart).
2. [Choisir un domaine de locomotion](doc:domains).
3. [Charger le terrain et affiner les trajets](doc:paths).
4. [Donner une connaissance propre aux agents](doc:memory).
5. [Guider une foule avec des champs de flux](doc:crowds).

## Frame de navigation {#frame}

```diagram
{"type":"flow","title":"Frame de navigation","description":"Géométrie et observations alimentent streaming, recherche de chemin et guidage de foule.","nodes":[{"id":"input","label":"Géométrie et observations","x":0,"y":0},{"id":"tiles","label":"Streaming et obstacles","x":240,"y":0},{"id":"paths","label":"Trajets et connaissance","x":480,"y":0},{"id":"crowd","label":"Guidage de foule","x":720,"y":0}],"edges":[{"from":"input","to":"tiles"},{"from":"tiles","to":"paths"},{"from":"paths","to":"crowd"}]}
```

Votre application fournit géométrie, perception, rendu, déplacement physique et règles de jeu. CyVekyr fournit les structures de navigation, les trajets progressifs et le guidage. Le [contrat d’intégration](doc:integration) précise la propriété des objets et le threading.

Toutes les coordonnées suivent le repère et l’unité de Cyngine : +X vers l’avant, +Y à droite, +Z vers le haut (main gauche, comme Unreal), et 1.0 = 1 cm pour chaque longueur, vitesse et valeur par défaut. Les positions monde sont des `cyskalyr::DVec3`. Lisez [repère et unités](doc:integration#units) avant d’importer une scène.

## Lire le manuel {#reader}

Utilisez l’arbre ou cherchez un symbole comme `PathStage`. Ctrl+K ouvre la recherche. Le sélecteur de langue conserve les identifiants de page entre anglais et français. Le dossier exporté complet s’ouvre localement dans un navigateur ; Node.js sert uniquement à la génération. Les [licences](doc:license) précisent les composants du lecteur.
