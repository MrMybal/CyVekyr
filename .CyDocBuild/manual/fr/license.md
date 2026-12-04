---
id: license
title: Licence et composants
description: Conditions MIT et périmètre distinct des dépendances documentaires.
section: Manuel
parent: overview
order: 9
sourceRevision: 2
---

## CyVekyr {#cyvekyr}

CyVekyr est sous licence MIT. Copyright © 2026 MrMybal CyberAlien. Conservez le texte fourni avec sources et paquets installés. Le cœur utilise la bibliothèque standard, les threads système et la base Cyngine, CySokl et CySkalyr, toutes deux sous MIT et installées séparément ; le pont Cyprisme optionnel utilise son runtime MIT installé séparément.

Le suivi optionnel utilise CyInsightLib 0.1.1 sous MIT. Sa notice est fournie dans `share/CyVekyr/licenses/`. Conservez aussi la notice du runtime partagé distribué avec votre application.

## Documentation {#documentation}

Ce manuel utilise CyDoc **0.2.0**, sous MIT, indépendamment de la version **0.2.2** de CyVekyr. La génération emploie marked pour Markdown, Prism pour la coloration et esbuild pour l’assemblage. Leurs notices complètes sont distribuées dans `DocData/notices/`.

Ces outils ne sont pas des dépendances du runtime C++. Aucun module média optionnel ni Three.js n’est inclus.

## Distribution {#distribution}

Distribuez tout `Documentation/`, avec scripts, styles et notices. CMake l’installe sous `share/CyVekyr/`. Conservez les notices de CySkalyr, de CySokl et des paquets optionnels distribués.

Utilisez le [dépôt](https://github.com/MrMybal/CyVekyr) pour les sources et le [suivi des problèmes](https://github.com/MrMybal/CyVekyr/issues) pour les signalements.
