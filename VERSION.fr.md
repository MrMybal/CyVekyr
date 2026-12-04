# CyVekyr 0.2.3

Version des sources : **0.2.3**. Aucun statut Alpha, Beta ou Stable n’est établi pour cette version.

## Changements depuis la 0.2.2 (mise à jour des dépendances)

Les en-têtes et fonctions publics sont ceux de la 0.2.2 (`find_package(CyVekyr 0.2 CONFIG REQUIRED)`
accepte la 0.2.3). Les chemins et les résultats de foule sont les mêmes bits.

- Exige CySkalyr **0.12.0** ou ultérieure (`find_package(CySkalyr 0.12.0 CONFIG REQUIRED)`, aussi
  dans le paquet installé), toujours avec CySokl **0.3.1**. CySkalyr 0.12 ne change aucun résultat
  de la 0.11 ; le SOVERSION de sa bibliothèque partagée est 0.12, chaque préfixe est donc
  reconstruit contre elle.

## Changements de la 0.2.1 à la 0.2.2 (mise à jour des dépendances, suivi optionnel)

Les en-têtes et fonctions publics sont ceux de la 0.2.1 (`find_package(CyVekyr 0.2 CONFIG REQUIRED)`
accepte la 0.2.2). Les chemins et les résultats de foule sont les mêmes bits.

- Exige CySkalyr **0.11.1** ou ultérieure (`find_package(CySkalyr 0.11.1 CONFIG REQUIRED)`, aussi
  dans le paquet installé), qui apporte CySokl **0.3.1**. CySkalyr 0.11 ne change aucun résultat
  de la 0.10 ; le SOVERSION de sa bibliothèque partagée est 0.11, les préfixes partagés sont donc
  reconstruits contre elle.
- Suivi CyInsightLib optionnel (`CYVEKYR_TRACE`, OFF par défaut) : portées, workers et compteurs de
  CyVekyr dans la session de l’application, avec l’exemple `CyInsightNavigation`. Il fige
  CyInsightLib **0.1.1** (tag `v0.1.1`, commit `bc84472`, dépôt désormais public) et un paquet
  installé doit être en 0.1.1 ou ultérieure, comme pour CySkalyr et CySokl.
- Vérifié avec Cyprisme **0.6.1** (le pont accepte toujours la 0.4).

## Changements de la 0.2.0 à la 0.2.1 (internes, compatibles)

Les en-têtes et fonctions publics sont ceux de la 0.2.0 : un programme construit contre la 0.2.0 se
construit contre la 0.2.1 sans changement (`find_package(CyVekyr 0.2 CONFIG REQUIRED)` l’accepte).
Les chemins et les résultats de foule sont les mêmes bits.

- La ligne de vue et le lancer de rayon dans les octrees de voxels préparent le segment une seule
  fois (dalles de rayon de CySkalyr) : environ 1,9 fois plus rapides, mêmes résultats.
- Les fonctions 2D du solveur ORCA sont celles de `Vec2` de CySkalyr ; les copies de CyVekyr sont
  retirées.
- Construit et vérifié contre CySkalyr **0.10** et Cyprisme **0.5** (le pont accepte toujours la 0.4).
- La variante partagée est proposée sous Android (`build_android.py --shared`) ; les scripts
  acceptent `--clean` pour tout reconstruire après un changement de préfixe de dépendance.
- Les limites de temps des tests sont signalées par des lignes « LATENCY note » au lieu d’échouer sur
  une machine chargée ; `CYVEKYR_STRICT_LATENCY=1` en refait des échecs dans les builds optimisés.

## Changements de la 0.1.0 à la 0.2.0 (incompatibles)

CyVekyr repose désormais sur la base Cyngine : CySokl **0.2** (types de base) et CySkalyr **0.9** ou
plus (maths ; vérifié avec la 0.10), trouvés par `find_package(CySkalyr 0.9 CONFIG REQUIRED)`, en
statique ou en partagé (une seule variante par processus, sous Windows, Linux et Android).

- **Repère et unité.** +X avant, +Y droite, +Z haut, main gauche ; **1.0 = 1 cm**. Toutes les
  positions, longueurs, vitesses et valeurs par défaut sont en cm (gravité 981 cm/s²). Faces avant :
  `cross(b - a, c - a)`, sens horaire vu de face. Les obstacles cylindre et capsule sont dressés selon
  leur +Z local.
- **Types.** Positions de monde `cyskalyr::DVec3`, boîtes `cyskalyr::DAabb`, rotations
  `cyskalyr::DQuat`, vecteurs locaux `cyskalyr::Vec3` / `Vec2`, entiers `cysokl::u32`…, écrits en
  entier. `WorldPos`, `double3`, `Vec3d`, `Aabb3d`, `Quatd`, les `Vec2` / `Vec3` et les entiers de
  CyVekyr, `SectorCoord` / `kSectorSize` / `sectorDelta`, `kPi` / `degToRad` / `radToDeg` et l’en-tête
  `cyvekyr/geometry/GeometryMath.h` sont retirés : utiliser leurs équivalents CySkalyr (secteurs :
  `cyskalyr::sectorOf`, `localInSector`, `worldFromSector`, secteurs de 2^16 cm).
- `FrameTransform` contient un `cyskalyr::DRigidTransform pose` à côté de ses vitesses ; les plans des
  obstacles convexes sont des `cyskalyr::DPlane` (`signedDistance(plan, p) <= 0` à l’intérieur).
- **Déterminisme.** Les fonctions élémentaires sont les fonctions exactes de CySkalyr : mêmes bits
  sur tout compilateur, système et processeur (vérifié sous MSVC, GCC, Clang x86-64 et Android
  arm64). Les triangles sont collectés dans leur ordre d’ajout, indépendamment de la bibliothèque
  standard.
- Le processeur est détecté par CySokl ; `cysokl::setMaxCpuBackend` plafonne aussi les noyaux de
  CyVekyr.
- `CyVekyr::CyprismeBridge` repose sur Cyprisme **0.4** ou plus (repère et unité de Cyngine, aucune
  conversion) ; sa transformation de placement est un `cyskalyr::DMat4`.
- `cyvekyr::libraryFloatEnvironmentIsStrict()` indique comment la bibliothèque a été compilée.

## Disponible dans les sources

- Bibliothèque C++20 autonome `CyVekyr::Core`, cible d’ensemble `CyVekyr::CyVekyr` et export de paquet CMake.
- Domaines Ground (plan et planétaire), Surface et Volumetric3D, LocalNavGrid, ZoneGraph, obstacles dynamiques, invokers prédictifs et streaming asynchrone ou déterministe.
- Graphe macro HPA* avec composantes connexes, sonde FastEstimate, recherche anytime LOD 0/1/2 et PathQueue à budget temporel.
- Mémoire de navigation : couches, vues de connaissance, fusion, oubli et replanification après découverte.
- Champs de flux hiérarchiques, foule SoA déterministe, noyaux ORCA SIMD 2D/3D et quatre LOD de simulation.
- Pont `CyVekyr::CyprismeBridge` optionnel, quatre exemples, tests de régression et scripts.

## Limites connues

- Cibles exécutées : Windows x64 (MSVC 19.44, dépendances statiques et partagées, Debug, ASan), Linux x64 (GCC 13, Clang 18), Android arm64-v8a (NDK r27, API 28, Meta Quest 3, statique et partagé). macOS n’a jamais été construit.
- Certains seuils sont des longueurs absolues (pas du lancer contre les obstacles, marges du sol) : convertis en cm, mais pas relatifs à l’échelle.
- Les indices de tuiles du sol sont des `i32` : ils débordent au-delà d’environ 6,9e12 cm de l’origine.
- Les agents Surface sont reprojetés dans `CrowdSimulator::prepare()`, hors de la boucle critique.
- Les maillages fermés creux produisent des îlots intérieurs isolés, jamais empruntés, qui consomment de la mémoire.
- Le slot de dispatch SVE est réservé ; les processeurs SVE utilisent les noyaux NEON.

## Suivi

Les problèmes peuvent être signalés dans le [suivi GitHub](https://github.com/MrMybal/CyVekyr/issues). Ces notes ne constituent pas une liste exhaustive de bugs.
