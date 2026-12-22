# CyVekyr 0.2.3

Version des sources : **0.2.3**. Aucun statut Alpha, Beta ou Stable n’est établi pour cette version.

## Changements depuis la 0.2.3 (corrections d’audit, non publiées)

Aucun format de fichier ne change et rien n’est à recuire. Un programme qui ne fait qu’appeler CyVekyr
se compile sans changement, sauf s’il appelle `smoothPath()` ou `smoothMixedPath()`. Les chemins et les
résultats de foule diffèrent là où l’un des défauts ci-dessous se produisait.

**API**

- `INavDomain` : `smoothPath()` renvoie un `bool` (faux : corridor périmé) et prend le filtre d’obstacles
  de la recherche ; nouvelles fonctions `tileRevision()`, `obstacleRevisionSynced()`,
  `closestPointOnNode()` (toutes avec une version par défaut) et `locateFree()`. `smoothMixedPath()`
  change de la même façon ; nouvelle fonction `prependEscape()`.
- `SearchStatus::Outdated` et `FineSearch::checkOutdated()` : une tuile visitée par une recherche découpée
  a été reconstruite entre deux étapes ; relocaliser les deux extrémités et refaire `begin()`.
  `ISearchGraph` a deux fonctions facultatives, `revision()` et `tileRevision()`.
- `DynamicObstacleSet::changeRevision()` et `changedRegionsSince()` (géométrie et états) ;
  `HpaGraph::departureNode()` ; `FlowField::stale()` et `computedTiles()`.
- `INavDomain::locate()` et `locateFree()` prennent un niveau, `kFinestLevel` (le plus fin présent) par
  défaut : une classe dérivée de `INavDomain` doit ajouter ce paramètre. Nouvelles fonctions
  `fineIncoming()`, `macroIncoming()` et `offMeshHop()`, avec une version par défaut.
  `FlowField::linkAt()` ; `DynamicObstacleSet::touches()`.
- `AgentFlag_OnLink`, `AgentFlag_Leaving` ; `AgentFlag_Stuck` est maintenant posé. `AgentStorage` a plus
  de tableaux.
- `applyTurnRadius()` avec un domaine, `Waypoint_TightTurn`, `PathFlag_TightTurns` ;
  `SurfaceNavConfig::maxFaceSize`.
- Un nouvel obstacle en vol compte après `syncObstacles()`, comme au sol (`NavWorld::update()` l’appelle).
- Géométrie fixe : `INavGeometryProvider::changedRegionsSince()`, `TileStreamer::waitForBuilds()`,
  `INavDomain::syncGeometry()`, `outdatedTiles()`, `rebuildOutdatedTiles()`, `staticRevision()` ;
  `TileBuildData` a deux champs de plus. Un fournisseur qui incrémente `revision()` sans redéfinir
  `changedRegionsSince()` voit toutes ses tuiles résidentes reconstruites : avant, il ne se passait rien.
- `INavDomain::changedPlacesSince()` (par défaut : tout a pu changer). `HpaGraph` ne se copie plus.
  `HpaGraph::knownConnected()` laisse de côté les liens à sens unique.
- `FlowFieldManager::refreshStale(maxMacroNodes)` ; `processRequests()` garde les demandes au-delà de son
  budget.
- `DynamicObstacleSet::segmentHit()` n’appelle plus son prédicat dans l’ordre des numéros ; même résultat.
  Nouvelle fonction `closestHit()`.
- `ObstacleId` n’est plus un indice : 1, 2, 3… au début, puis un numéro qui n’a jamais servi. Environ
  4 millions d’obstacles à la fois au plus ; au-delà, `add()` renvoie `kNoObstacle`.
- `AgentId` a une `generation` à côté de `value`, qui reste l’indice dans `AgentStorage`. `AgentId{indice}`
  désigne toujours celui qui s’y trouve ; garder l’identifiant entier pour ne pas atteindre son successeur.
  Nouvelles fonctions `CrowdSimulator::exists()` et `agentAt()`, et `AgentStorage::generation`.
- `INavKnowledgeView::tileCostMultipliers()` et `dangerRevision()`, avec une version par défaut ;
  `NavMemoryLayer::dangerRevision()`.

**Portes, caisses et tuiles qui changent**

- Le lissage d’un chemin 3D ne traverse plus les portes fermées.
- Un agent avec une caisse contre lui, ou debout dans la marge d’une porte fermée, reçoit un chemin qui
  commence par sortir de l’obstacle. `quickPassabilityProbe` annonce une coupure due à un obstacle avec une
  confiance de 0,9 au lieu de 1,0, pour que `request()` cherche quand même.
- Un chemin coupé par une porte qui se ferme ou un obstacle qui arrive est recalculé et marqué
  `PathFlag_PathInvalidatedByDiscovery`, y compris pour les requêtes sans vue ou omniscientes. S’il ne reste
  aucun passage, la requête échoue et ses points fins sont effacés ; elle est relancée dès que quelque chose
  change. `LayeredKnowledgeView::revision()` suit les vrais obstacles en mode omniscient.
- Les champs de flux suivent les portes et ce que croit leur vue ; les agents de la foule ne font plus
  demi-tour dans l’embrasure d’une porte ouverte de la tuile du but.
- Une recherche étalée sur plusieurs images est reprise quand ses tuiles changent, au lieu de renvoyer des
  segments à travers les murs. Après 8 reprises de suite, la suivante s’exécute d’un trait, même au-delà du
  budget de l’image.

**Échelle, planètes, surfaces et vol**

- Les requêtes, les lancers de rayon et `sampleSurface()` fonctionnent là où seul un niveau plus grossier
  est présent, et d’un niveau à l’autre ; les drones aussi.
- Plus de limite au nombre d’étages d’un immeuble (4 par colonne avant). Les hauteurs des tuiles
  planétaires partent de la surface : plus de sol manquant sur une planète de la taille de la Terre. Les
  chemins planétaires diffèrent de la 0.2.3 par des arrondis.
- Un petit obstacle en vol ferme l’air autour de lui, pas toute la feuille d’une tuile vide.
- Surface : les triangles dont une arête dépasse `maxFaceSize` (400 cm) sont découpés à la construction ;
  un obstacle bloque chaque face qu’il touche, et plus seulement celles dont il couvre le centre.
- Les virages larges restent hors des murs ; un virage sans place pour son rayon est signalé.
- `ZoneGraph::findRoute()` donne toutes les voies d’une route qui revient sur la voie de départ.
- `VolumetricSvo::raycast()` s’arrête à ce que le rayon rencontre en premier, mur, obstacle ou tuile non
  construite, comme dans les autres domaines : `unknown` ne cache plus un mur situé avant, `obstacle` et
  `fraction` sont ceux du plus proche.

**Coûts, dangers et mémoire**

- La route macro compte le coût des liens hors maillage et les dangers dont se souvient la vue de la requête ;
  `MacroPath::cost` les inclut. Entre deux endroits, le lien le moins cher est pris, et non le premier.
- Les champs de flux créés avec une vue évitent ses dangers et les suivent.
- De deux témoignages de même date, le plus sûr est gardé : un souvenir qui circule ne s’use plus.

**Foules**

- L’axe vertical des agents au sol suit la planète. Avec un domaine Ground, `CrowdAgentDesc::up` ne leur
  sert plus.
- Les agents prennent les liens hors maillage, dans le sens du lien seulement.
- Les agents analytiques sont contrôlés sur le navmesh 1 frame sur 16 : ils ne finissent plus dans un mur
  ou au-dessus d’un trou. Environ 60 ns par agent au lieu de 30 sur la même machine.
- Un agent sous une caisse ou dans une porte qui se ferme en sort ; un agent perdu hors du navmesh y revient.
- Les agents posés au même point se séparent, dans une direction tirée de leurs numéros.
- La position et la vitesse d’un agent qui n’existe pas sont nulles.

**Géométrie fixe qui change**

- `INavGeometryProvider::revision()` est enfin suivie : les tuiles qui lisent la géométrie modifiée sont
  reconstruites et restent utilisées en attendant, les limites du monde suivent, les chemins actifs qu’un
  nouveau mur coupe sont recalculés et les requêtes refusées relancées. Aussi là où les tuiles étaient
  évincées quand le mur a été construit.

**Vitesse**

- Un obstacle qui bouge à chaque image ne fait plus recalculer en entier les champs et les composantes :
  6 724 tuiles, 8 champs et 2 000 agents, 12 à 17 ms par mise à jour au lieu de 420.
- Trouver les obstacles près d’un endroit : 0,9 µs au lieu de 30 avec 10 000 obstacles.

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
