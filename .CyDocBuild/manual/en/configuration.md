---
id: configuration
title: Build and runtime options
description: Select optional targets and set numerical and frame budgets.
section: Manual
parent: integration
order: 7
revision: 2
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
| `CYVEKYR_BUILD_EXAMPLES` | OFF | Five console examples. |
| `CYVEKYR_BUILD_MEASUREMENTS` | OFF | Measurement executable. |
| `CYVEKYR_SANITIZE_ADDRESS` | OFF | Sanitized validation builds. |
| `CYVEKYR_TRACE` | OFF | CyInsightLib instrumentation of CyVekyr only. |
| `CYVEKYR_WARNINGS_AS_ERRORS` | OFF | Promote warnings to errors. |

Presets override defaults: `windows-x64-tests` enables tests, examples and warnings as errors; the `-shared` presets (`windows-x64-tests-shared`, `portable-tests-shared`) use the shared CySkalyr and CySokl prefixes. Configuration requires CySkalyr 0.11.1 or later on `CMAKE_PREFIX_PATH`, which finds CySokl 0.3.1 itself; the flavour of the prefix found decides the flavour of the build. CyInsightLib headers are reused from the application or an installed package, otherwise fetched from the pinned GitHub revision.

## Optional bridge {#bridge}

Install Cyprisme 0.4 or later (checked with 0.6.1) and expose its prefix through `CYPRISME_PREFIX`, `CYVEKYR_CYPRISME_PREFIX` or `CMAKE_PREFIX_PATH`. Cyprisme shares Cyngine's frame and unit: positions are copied, nothing is converted.

```powershell
python scripts/build.py --with-cyprisme --install-prefix build/install
```

Only enabled bridge builds depend on `Cyprisme::Runtime`. Consumers must also be able to locate that package.

## Runtime settings {#runtime}

Choose agent clearance and domain resolution before tile generation. Every length is in centimetres and every speed in cm/s. Defaults include a 1 ms `NavWorldDesc::pathBudgetMs`, 2 ms `TileStreamerConfig::commitBudgetMs` and nondeterministic async streaming. Each budget governs its own work, not the whole application frame.

`CrowdConfig::capacity` defaults to 20,000; `maxNeighbors` defaults to 10 and `neighborRadius` to 400 cm. Configure viewers and LOD periods for your workload. `cysokl::setMaxCpuBackend` caps CyVekyr's SIMD kernels as it caps CySkalyr's; every level gives the same bits.

## Platforms {#platforms}

Windows x64 (MSVC 19.44), Linux x64 (GCC 13, Clang 18) and Android arm64-v8a (NDK r27, API 28, run on Meta Quest 3) are exercised, each with static and shared dependencies. Use one flavour per process. macOS has never been built. ARM64EC is rejected pending a dedicated ABI/dispatch implementation.

`python scripts/build_android.py` cross-compiles with an NDK (`--ndk`, `ANDROID_NDK_HOME` or `ANDROID_NDK_ROOT`). `--shared` links the shared prefixes, `--run-tests` runs the tests on a device through adb, `--install` builds the consumer against a staging prefix and `--publish` then copies the package to `build/install-android-arm64-v8a[-shared]`. With the NDK toolchain, pass `-DCyVekyr_DIR`, `-DCySkalyr_DIR` and `-DCySokl_DIR` to consumers. The shared flavour needs `libcyskalyr.so` and `libcysokl.so` shipped with the app.

## Validate a build {#validation}

`python scripts/validate.py` builds the test preset, runs the tests milestone by milestone, installs to a staging prefix and builds a `find_package` consumer against it. `--shared` uses the shared prefixes; `--config Debug` and `--asan` use dependencies built by `python scripts/build_deps.py --variant debug` or `--variant asan`; `--with-cyprisme` adds the bridge; `--clean` rebuilds everything after a dependency prefix changed; `--publish` copies the staged package to `build/install[-shared]` once everything passed. `python scripts/verify_simd.py` compares the SIMD and scalar-only builds.

Time limits (probe latency, frame budget) are reported as `LATENCY note` lines and counted in the summary, not as failures, because a loaded host can exceed them. Set `CYVEKYR_STRICT_LATENCY=1` to make them fail on optimised builds.

The [tracing guide](doc:tracing) explains captures, application-owned sessions and the common shared runtime.
