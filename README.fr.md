<table width="100%">
  <tr>
    <td width="300" align="left" valign="top">
      <a href="Documentation/Documentation.html#/fr/overview">Manuel (HTML local)</a><br>
      <a href="https://github.com/MrMybal/CyVekyr">Dépôt</a><br><br>
      <sub>README</sub><br>
      <a href="README.md">English</a> · <a href="README.fr.md">Français</a>
    </td>
    <td width="400" align="center" valign="middle">
      <strong>CyVekyr</strong><br><sub>Navigation C++20</sub>
    </td>
    <td width="300" align="right" valign="top">
      <p><sub>Licence de la bibliothèque</sub><br><a href="LICENSE"><strong>MIT</strong></a></p>
      <p><sub>Version des sources</sub><br><a href="VERSION.fr.md"><strong>0.2.1</strong></a><br><sub>Statut non désigné</sub></p>
      <p><sub>Compilation depuis les sources · Windows x64</sub></p>
    </td>
  </tr>
</table>

<h1 align="center">CyVekyr</h1>

Navigation multi-échelle, mémoire spatiale et simulation de foules pour les jeux et outils de simulation C++20. Développé pour **Cyngine**, CyVekyr fonctionne aussi comme bibliothèque autonome, sur le socle CySkalyr/CySokl, avec un suivi CyInsightLib optionnel.

> **Version des sources 0.2.1**
>
> Aucun statut Alpha, Beta ou Stable n’est établi. Exécuté sous Windows x64, Linux x64 et Android arm64 (Meta Quest 3), en statique et en partagé. Consultez les [notes de version et limites connues](VERSION.fr.md).

## Ce que vous pouvez construire

Utilisez un même fournisseur de géométrie pour guider des piétons sur le terrain, des agents de surface sur les murs et plafonds, et des agents volants dans l’espace tridimensionnel. Demandez une estimation rapide de faisabilité, puis affinez le trajet sur les frames suivantes. Les agents peuvent planifier à partir de leurs observations et partager leurs découvertes avec une escouade ou une faction.

Pour les foules ayant une destination commune, les champs de flux partagés et les LOD de simulation réduisent les calculs répétés. La bibliothèque fournit des primitives de débogage indépendantes du moteur de rendu ; votre application gère le rendu, la perception, les déplacements physiques et les règles de jeu.

## Fonctionnalités

| Domaine | Comportement disponible |
| --- | --- |
| Ground | NavMesh 2.5D tuilé, gravité uniforme ou radiale planétaire, tuilage cube-sphère, liens hors maillage et découpe des obstacles dynamiques. |
| Surface | Graphes sur sols, murs, plafonds et coques, angle dièdre maximal configurable, normales et tangentes des points de passage. |
| Volumetric3D | Octrees de voxels creux, recherche Lazy Theta* et évitement ORCA tridimensionnel. |
| Streaming et recherche de chemin | Invokers prédictifs, routes macro HPA*, raffinement fin borné et fenêtre glissante sur le trajet. |
| Mémoire de navigation | Modes omniscient, brouillard dynamique, mémoire partielle et exploration ; couches personnelles, d’escouade, de faction et de carte de base. |
| Foules | Stockage SoA aligné, champs de flux hiérarchiques partagés, quatre LOD de simulation et dispatch Scalar/SSE2/AVX2/AVX-512/NEON. |
| Intégration | Exports CMake, repères locaux mobiles, voies dirigées, pont Cyprisme optionnel et dessin de débogage abstrait. |

CyVekyr utilise le repère et l’unité de Cyngine : +X avant, +Y droite, +Z haut, main gauche, **1.0 = 1 cm** ; les positions sont des `cyskalyr::DVec3` et tous les types viennent de CySkalyr et de CySokl : rien n’est converti à la frontière.

Une répétition déterministe exige les mêmes entrées, un pas de temps fixe et le streaming déterministe. Les fonctions élémentaires sont les fonctions exactes de CySkalyr : les scènes de référence donnent les mêmes bits sous MSVC, GCC, Clang (x86-64) et Android arm64, avec 1 ou N threads et à tous les niveaux SIMD. L’absence d’allocation concerne `updateCrowd()` après l’initialisation ; `prepare()` peut allouer.

---

## Installation

Compilez depuis les sources avec **CMake 3.24+**, un **compilateur C++20** et **Python 3** pour les scripts. Sous Windows, les presets utilisent **Visual Studio 2022 avec Développement Desktop en C++**. Le cœur utilise la bibliothèque standard C++ et les threads système.

```powershell
git clone https://github.com/MrMybal/CyVekyr.git
cd CyVekyr
python scripts/build.py --install-prefix build/install
```

Consommez le paquet installé dans votre application :

```cmake
find_package(CyVekyr 0.2 CONFIG REQUIRED)
target_link_libraries(game PRIVATE CyVekyr::CyVekyr)
```

Configurez le consommateur avec `CMAKE_PREFIX_PATH` listant les chemins absolus de `build/install` et des préfixes CySkalyr 0.9 et CySokl 0.2 avec lesquels il a été construit (même variante, statique ou partagée). Incluez `<cyvekyr/CyVekyr.h>`. Le [contrat d’intégration](docs/ConsumerHandoff.md) précise la propriété des objets et les règles de threading.

Ouvrez [Documentation/Documentation.html](Documentation/Documentation.html#/fr/overview) depuis votre copie locale ou une archive des sources extraite. Conservez tout son dossier `DocData/` à côté. La lecture ne demande ni serveur ni Node.js. Le navigateur de fichiers GitHub affiche le code HTML ; ouvrez le fichier téléchargé dans un navigateur pour utiliser le lecteur.

## Sources, compilation et bibliothèques nécessaires

<details>
<summary>Options de compilation, exemples et validation</summary>

```powershell
python scripts/build.py
python scripts/validate.py --scalar
python scripts/verify_simd.py
```

Le preset de tests Windows par défaut compile cinq exemples console dans `build/windows-x64-tests/examples/Release/` :

- `CyInsightNavigation` : session applicative et capture de navigation/foule.
- `ThreeDomainsGroundSurfaceFlight` : trajets au sol, sur murs/plafonds et en vol.
- `HighSpeedPredictiveStreaming` : demandes prédictives de tuiles.
- `NaiveVsSharedMemoryExploration` : découverte et partage de mémoire.
- `MassiveCrowd50kAgentsDemo` : foule simulée vers un objectif commun.

Pour le pont optionnel, installez d’abord Cyprisme, définissez `CYPRISME_PREFIX` avec son dossier d’installation, puis lancez `python scripts/validate.py --with-cyprisme`. CMake accepte aussi `CYVEKYR_CYPRISME_PREFIX`.

Options principales : `CYVEKYR_DETERMINISTIC`, `CYVEKYR_ENABLE_SIMD`, `CYVEKYR_ENABLE_AVX512`, `CYVEKYR_ENABLE_CYPRISME`, `CYVEKYR_CYPRISME_AUTO`, `CYVEKYR_BUILD_TESTS`, `CYVEKYR_BUILD_EXAMPLES`, `CYVEKYR_BUILD_MEASUREMENTS`, `CYVEKYR_SANITIZE_ADDRESS` et `CYVEKYR_WARNINGS_AS_ERRORS`.

Linux/macOS disposent des presets Ninja `portable` et `portable-tests` (Linux est exécuté avec GCC 13 et Clang 18 ; macOS n’a jamais été construit). Android arm64 utilise `python scripts/build_android.py [--shared] [--run-tests]`, qui exige un NDK et exécute les tests sur un appareil par adb. `python scripts/build_deps.py --variant debug|asan` construit les dépendances des exécutions Debug et AddressSanitizer. Voir [VERSION.fr.md](VERSION.fr.md).

</details>

## Débogage avec CyInsightLib

Activez `-DCYVEKYR_TRACE=ON` lors de la configuration pour enregistrer les portées, workers et compteurs de CyVekyr. L’exemple `CyInsightNavigation` possède la session et écrit une capture `.cytrace`. Le mode OFF, par défaut, retire les macros et la dépendance au runtime des binaires CyVekyr.

CMake réutilise le SDK de l’application ou un paquet installé, sinon récupère la révision GitHub figée du guide. Une première configuration peut donc demander un accès au dépôt privé, même en mode OFF ; un paquet installé ou `FETCHCONTENT_SOURCE_DIR_CYINSIGHTLIB` permet de travailler hors ligne. Voir le [guide complet](Documentation/Documentation.html#/fr/tracing).

---

## Licence

CyVekyr utilise la [licence MIT](LICENSE). Copyright © 2026 MrMybal CyberAlien.

| Bibliothèque · sources | Licence · texte | Utilisation / périmètre |
| --- | --- | --- |
| [CyInsightLib 0.1.0](https://github.com/MrMybal/CyInsightLib) | [MIT](third_party/CyInsightLib.LICENSE.txt) | En-têtes de génération ; runtime partagé optionnel pour le suivi de CyVekyr. |
| [Cyprisme](https://github.com/MrMybal/Cyprism) | [MIT](https://github.com/MrMybal/Cyprism/blob/main/LICENSE) | Pont géométrique optionnel, désactivé par défaut. |
| [CyDoc 0.2.0](https://github.com/MrMybal/CyDoc) | [Notice MIT](Documentation/DocData/notices/CyDoc.LICENSE.txt) | Génération de documentation et lecteur HTML distribué ; aucune dépendance du runtime C++. |
| [marked](https://github.com/markedjs/marked) | [Notice MIT](Documentation/DocData/notices/marked.LICENSE.txt) | Génération Markdown de CyDoc. |
| [Prism](https://github.com/PrismJS/prism) | [Notice MIT](Documentation/DocData/notices/prismjs.LICENSE.txt) | Coloration du code pendant la génération. |
| [esbuild](https://github.com/evanw/esbuild) | [Notice MIT](Documentation/DocData/notices/esbuild.LICENSE.txt) | Assemblage du lecteur CyDoc. |

Le cœur consomme CySkalyr et CySokl ; le suivi utilise un runtime partagé commun à l’application. Conservez les notices complètes fournies avec le manuel et les éventuels paquets optionnels distribués.

## Références et liens

- [Manuel anglais](Documentation/Documentation.html#/en/overview) · [Manuel français](Documentation/Documentation.html#/fr/overview)
- [Architecture](docs/Architecture.md) · [Intégration côté consommateur](docs/ConsumerHandoff.md)
- [Dépôt des sources](https://github.com/MrMybal/CyVekyr) · [Suivi des problèmes](https://github.com/MrMybal/CyVekyr/issues)

<details>
<summary>AI Usage</summary>

- [Guide de la documentation et du projet](Documentation/DocAI.md) : interfaces publiques et navigation dans le manuel.
- [Instructions de génération de la documentation](.CyDocBuild/README.md) : reconstruire le manuel avec CyDoc 0.2.0.

</details>
