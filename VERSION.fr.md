# CyVekyr 0.2.0

Version des sources : **0.2.0**. Aucun statut Alpha, Beta ou Stable n’est établi pour cette version.

## Changements depuis la 0.1.0 (incompatibles)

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
