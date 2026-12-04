---
id: configuration
title: Options de compilation et d’exécution
description: Choisir les cibles optionnelles et régler calcul numérique et budgets.
section: Manuel
parent: integration
order: 7
sourceRevision: 2
---

## Options de compilation {#build}

| Option CMake | Défaut | Rôle |
| --- | --- | --- |
| `CYVEKYR_DETERMINISTIC` | ON | Calcul flottant strict. |
| `CYVEKYR_ENABLE_SIMD` | ON | Noyaux ISA sélectionnés à l’exécution. |
| `CYVEKYR_ENABLE_AVX512` | ON | Noyaux AVX-512 x64 optionnels. |
| `CYVEKYR_ENABLE_CYPRISME` | OFF | Pont géométrique. |
| `CYVEKYR_CYPRISME_AUTO` | OFF | Activer le pont si un paquet local existe. |
| `CYVEKYR_BUILD_TESTS` | OFF | Contrats et programmes de régression. |
| `CYVEKYR_BUILD_EXAMPLES` | OFF | Cinq exemples console. |
| `CYVEKYR_BUILD_MEASUREMENTS` | OFF | Exécutable de mesures. |
| `CYVEKYR_SANITIZE_ADDRESS` | OFF | Builds de validation avec sanitizers. |
| `CYVEKYR_TRACE` | OFF | Instrumentation CyInsightLib de CyVekyr uniquement. |
| `CYVEKYR_WARNINGS_AS_ERRORS` | OFF | Transformer les avertissements en erreurs. |

Les presets remplacent les défauts : `windows-x64-tests` active tests, exemples et avertissements bloquants ; les presets `-shared` (`windows-x64-tests-shared`, `portable-tests-shared`) utilisent les préfixes partagés de CySkalyr et CySokl. La configuration exige CySkalyr 0.12.0 ou ultérieure dans `CMAKE_PREFIX_PATH`, qui trouve lui-même CySokl 0.3.1 ; la variante du préfixe trouvé fixe celle du build. Les en-têtes CyInsightLib sont repris de l’application ou d’un paquet installé, sinon récupérés depuis la révision GitHub figée.

## Pont optionnel {#bridge}

Installez Cyprisme 0.4 ou ultérieure (vérifié avec la 0.6.1) et exposez son préfixe par `CYPRISME_PREFIX`, `CYVEKYR_CYPRISME_PREFIX` ou `CMAKE_PREFIX_PATH`. Cyprisme partage le repère et l’unité de Cyngine : les positions sont copiées telles quelles, sans conversion.

```powershell
python scripts/build.py --with-cyprisme --install-prefix build/install
```

Seuls les builds avec pont dépendent de `Cyprisme::Runtime`. Les consommateurs doivent aussi pouvoir trouver ce paquet.

## Réglages d’exécution {#runtime}

Choisissez dégagement des agents et résolution avant de générer les tuiles. Toutes les longueurs sont en centimètres et toutes les vitesses en cm/s. Les valeurs par défaut comprennent 1 ms pour `NavWorldDesc::pathBudgetMs`, 2 ms pour `TileStreamerConfig::commitBudgetMs` et le streaming asynchrone non déterministe. Chaque budget concerne son propre travail, pas toute la frame.

`CrowdConfig::capacity` vaut 20 000, `maxNeighbors` vaut 10 et `neighborRadius` 400 cm. Adaptez observateurs et périodes LOD à votre charge. `cysokl::setMaxCpuBackend` plafonne les noyaux SIMD de CyVekyr comme ceux de CySkalyr ; chaque niveau donne les mêmes bits.

## Plateformes {#platforms}

Windows x64 (MSVC 19.44), Linux x64 (GCC 13, Clang 18) et Android arm64-v8a (NDK r27, API 28, exécuté sur Meta Quest 3) sont exercés, chacun avec dépendances statiques et partagées. Utilisez une seule variante par processus. macOS n’a jamais été compilé. ARM64EC est refusé en attendant une implémentation ABI/dispatch dédiée.

`python scripts/build_android.py` compile en croisé avec un NDK (`--ndk`, `ANDROID_NDK_HOME` ou `ANDROID_NDK_ROOT`). `--shared` lie les préfixes partagés, `--run-tests` exécute les tests sur un appareil par adb, `--install` compile le consommateur contre un préfixe de staging et `--publish` copie ensuite le paquet dans `build/install-android-arm64-v8a[-shared]`. Avec la toolchain du NDK, passez `-DCyVekyr_DIR`, `-DCySkalyr_DIR` et `-DCySokl_DIR` aux consommateurs. La variante partagée exige de livrer `libcyskalyr.so` et `libcysokl.so` avec l’application.

## Valider un build {#validation}

`python scripts/validate.py` compile le preset de tests, exécute les tests jalon par jalon, installe dans un préfixe de staging et y compile un consommateur `find_package`. `--shared` utilise les préfixes partagés ; `--config Debug` et `--asan` utilisent les dépendances compilées par `python scripts/build_deps.py --variant debug` ou `--variant asan` ; `--with-cyprisme` ajoute le pont ; `--clean` recompile tout après un changement de préfixe de dépendance ; `--publish` copie le paquet validé dans `build/install[-shared]` une fois tout réussi. `python scripts/verify_simd.py` compare les builds SIMD et scalaire.

Les limites de temps (latence de la sonde, budget de frame) sont signalées par des lignes `LATENCY note` et comptées dans le bilan, sans échec, car une machine chargée peut les dépasser. Définissez `CYVEKYR_STRICT_LATENCY=1` pour qu’elles échouent sur les builds optimisés.

Le [guide de suivi](doc:tracing) explique les captures, la session applicative et le runtime partagé commun.
