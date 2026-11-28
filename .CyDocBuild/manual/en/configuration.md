---
id: configuration
title: Build and runtime options
description: Select optional targets and set numerical and frame budgets.
section: Manual
parent: integration
order: 7
revision: 1
---

## Build options {#build}

| CMake option | Default | Purpose |
| --- | --- | --- |
| `CYVEKYR_DETERMINISTIC` | ON | Strict floating-point behavior. |
| `CYVEKYR_ENABLE_SIMD` | ON | Runtime-dispatched ISA kernels. |
| `CYVEKYR_ENABLE_AVX512` | ON | Optional x64 AVX-512 kernels. |
| `CYVEKYR_ENABLE_CYPRISME` | OFF | Geometry bridge. |
| `CYVEKYR_CYPRISME_AUTO` | OFF | Enable bridge if a local package exists. |
| `CYVEKYR_BUILD_TESTS` | OFF | Contracts and regression programs. |
| `CYVEKYR_BUILD_EXAMPLES` | OFF | Four console examples. |
| `CYVEKYR_BUILD_MEASUREMENTS` | OFF | Measurement executable. |
| `CYVEKYR_SANITIZE_ADDRESS` | OFF | Sanitized validation builds. |
| `CYVEKYR_WARNINGS_AS_ERRORS` | OFF | Promote warnings to errors. |

Presets override defaults: `windows-x64-tests` enables tests, examples and warnings as errors. CMake configuration downloads no dependencies.

## Optional bridge {#bridge}

Install Cyprisme and expose its prefix through `CYPRISME_PREFIX`, `CYVEKYR_CYPRISME_PREFIX` or `CMAKE_PREFIX_PATH`.

```powershell
python scripts/build.py --with-cyprisme --install-prefix build/install
```

Only enabled bridge builds depend on `Cyprisme::Runtime`. Consumers must also be able to locate that package.

## Runtime settings {#runtime}

Choose agent clearance and domain resolution before tile generation. Defaults include a 1 ms `NavWorldDesc::pathBudgetMs`, 2 ms `TileStreamerConfig::commitBudgetMs` and nondeterministic async streaming. Each budget governs its own work, not the whole application frame.

`CrowdConfig::capacity` defaults to 20,000; `maxNeighbors` defaults to 10. Configure viewers and LOD periods for your workload.

## Platforms {#platforms}

Windows x64 is the exercised runtime target. Linux/macOS Ninja presets and Android arm64 cross-compilation exist without runtime certification. Android requires an NDK and `ANDROID_NDK_HOME`. ARM64EC is rejected pending a dedicated ABI/dispatch implementation.
