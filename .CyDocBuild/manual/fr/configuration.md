---
id: configuration
title: Options de compilation et d’exécution
description: Choisir les cibles optionnelles et régler calcul numérique et budgets.
section: Manuel
parent: integration
order: 7
sourceRevision: 1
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
| `CYVEKYR_BUILD_EXAMPLES` | OFF | Quatre exemples console. |
| `CYVEKYR_BUILD_MEASUREMENTS` | OFF | Exécutable de mesures. |
| `CYVEKYR_SANITIZE_ADDRESS` | OFF | Builds de validation avec sanitizers. |
| `CYVEKYR_WARNINGS_AS_ERRORS` | OFF | Transformer les avertissements en erreurs. |

Les presets remplacent les défauts : `windows-x64-tests` active tests, exemples et avertissements bloquants. La configuration CMake ne télécharge aucune dépendance.

## Pont optionnel {#bridge}

Installez Cyprisme et exposez son préfixe par `CYPRISME_PREFIX`, `CYVEKYR_CYPRISME_PREFIX` ou `CMAKE_PREFIX_PATH`.

```powershell
python scripts/build.py --with-cyprisme --install-prefix build/install
```

Seuls les builds avec pont dépendent de `Cyprisme::Runtime`. Les consommateurs doivent aussi pouvoir trouver ce paquet.

## Réglages d’exécution {#runtime}

Choisissez dégagement des agents et résolution avant de générer les tuiles. Les valeurs par défaut comprennent 1 ms pour `NavWorldDesc::pathBudgetMs`, 2 ms pour `TileStreamerConfig::commitBudgetMs` et le streaming asynchrone non déterministe. Chaque budget concerne son propre travail, pas toute la frame.

`CrowdConfig::capacity` vaut 20 000 et `maxNeighbors` vaut 10. Adaptez observateurs et périodes LOD à votre charge.

## Plateformes {#platforms}

Windows x64 est la cible exécutée. Les presets Ninja Linux/macOS et la compilation croisée Android arm64 existent sans certification d’exécution. Android demande un NDK et `ANDROID_NDK_HOME`. ARM64EC est refusé en attendant une implémentation ABI/dispatch dédiée.
