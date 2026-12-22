# Validation

Reference measurements below use Windows x64, MSVC Release and strict floating-point flags, on a
shared 24-thread machine. Timings depend on workload, scheduling and thread count; they are
reference observations rather than performance guarantees. All lengths are in cm (Cyngine frame:
+X forward, +Y right, +Z up).

## Milestones (CTest labels)

| Label | Executable | Checks |
| --- | --- | --- |
| `jalon0` | `Contracts` (13 cases) | version and `Status`; link test (CySkalyr and CySokl headers match the linked libraries, one CySokl in the process) and strict float environment (test, CyVekyr's and CySkalyr's libraries); CPU dispatch following CySokl's ceiling (`setMaxCpuBackend`) and level resolution; SoA 64 B alignment & padding; LWC with CySkalyr sectors at 1e8 km (round trip < 0.1 cm); bit parity of squared-distance and ORCA kernels (Scalar = SSE2 = AVX2 = AVX-512 = NEON, as the host supports); hashing, frame allocator, job system coverage + 0 allocation, gravity, BVH vs brute force |
| `jalon1` | `ThreeDomainsRegression` | door funnel (5 852 cm vs 5 797 cm corner-hugging optimum), 30°/60° slopes, stairs with 30 cm vs 80 cm risers, off-mesh link, planet R = 12 000 cm (path 18 848 cm for an 18 850 cm arc, altitude within the facet error), floor → wall → ceiling and ship hull (Surface), dihedral limit, asteroid field (Lazy Theta*, path +0.6 % of the straight line, clearance > 25 cm), empty SVO tile = 1 node |
| `jalon1` | `StreamingAndObstaclesRegression` | 20 000 cm/s predictive cone (206 667 cm look-ahead, level 2), async build/commit/evict, deterministic streaming identical for 1 and 8 threads, obstacle cut (0.10 ms measured), belief vs truth planning, door state toggle without re-cut, moving train + nested lift, lanes, static geometry that changes (walls built and removed, world bounds, changes under running builds), 10 000 obstacles found fast and none missed, walls and crates on a path whose tiles were evicted, obstacle numbers never given twice |
| `jalon1` | `FrameAndUnitInvarianceRegression` | ten scenes described in the former frame (metres, Y up) and converted by one function give the paths produced before the port: same waypoint counts and flags, positions within 1e-4 cm (Ground span heights are f32; 2.4e-6 cm measured) |
| `jalon1` | `GroundScaleRegression` | requests, raycasts and drones over coarse tiles and across levels, a tower with many floors, ground, requests and a crowd agent on a planet of the size of the Earth |
| `jalon2` | `DynamicWorldRegression` | doors, crates and tiles that change during a search, a path, a flow field or a sliced smoothing, on the ground, at coarse levels and in flight; one moving crate only reads the macro graph around it |
| `jalon2` | `EdgeCasesRegression` | turn radii of 0 to 150 m at the end of a wall, floor and hull of huge triangles, crates on them, lane goal behind the agent, backing out of a crate and of a thin closed door, routes around dear links and dangers, rays that stop at the first wall, obstacle or unbuilt tile |
| `jalon2` | `FastEstimateAndLodRegression` | probe states (clear line, sealed room, hollow pillar, outside world, same component, unstreamed), probe latency (one run: mean 23.6 µs, p90 32.9 µs, p99 46.0 µs), 20 km LOD 1 macro in 0.038 ms, 20 km LOD 0 → 1 → 2 with 209 sliding refinements to `ExactReady`, frame budget 1 ms (mean 0.056 ms, worst 0.55 ms), Lazy Theta* + turn radius, PathQueue priority/round-robin |
| `jalon3` | `NavigationMemoryRegression` | layers / views basics, ~56 B per explored tile, naive explorer and dynamic-fog agent discover a hidden barricade → `PathInvalidatedByDiscovery` → reach the goal (windows 3, 4, 5), squad / faction sharing of a destroyed bridge, newer-wins, echoes that do not wear memories out, decay, knowledge-aware FastEstimate |
| `jalon4` | `MassCrowdDeterminismRegression` | tangent-plane ORCA on a wall, flow field around a wall (195/200 in the goal area), **22 000 agents: `stateHash64` identical for 1 / 16 threads and Scalar / every SIMD level of the host, 0 allocation in `updateCrowd()`, 0 deep overlap**, agents created on the same point separate, old agent numbers reach nobody, NavWorld façade |
| `jalon4` | `CrowdNavigationRegression` | a crowd round a small planet, one-way links, far agents against buildings, holes, slopes and unbuilt tiles, lost agents, agents under a crate or in a closing door |
| `jalon5` | `CyprismeBridgeRegression` (bridge preset) | cooked `.cyprisme` asset placed 10 000 km away → Ground path around a wall, render-only decal excluded, SVO from the same asset (Cyprisme 0.4 or later; run with 0.6.1) |
| `jalon5` | `Measurements` (measurements preset) | see below |

Time limits (probe latency, frame budget, cut time) are not failures: a test that exceeds one prints
a `LATENCY note` line and the summary counts them. `CYVEKYR_STRICT_LATENCY=1` turns them into
failures in optimised, non-instrumented builds.

`python scripts/validate.py [--shared] [--config Debug] [--asan] [--with-cyprisme] [--scalar]
[--measurements] [--clean] [--publish]` builds against the CySkalyr / CySokl prefixes of the chosen
flavour, runs the labels in order (stopping at the first failure), optionally the bridge, SIMD-off
and measurements presets, then installs to `build/staging/...` and builds + runs `tests/consumer`
through `find_package(CyVekyr 0.2 CONFIG REQUIRED)`. `--publish` then copies the package file by
file over the published prefix and removes headers that no longer exist. `--clean` rebuilds
everything; it is needed when the dependency prefixes changed, because published headers keep their
source dates. Debug and ASan use dependencies built by `python scripts/build_deps.py --variant
debug|asan`, which takes CySokl, CySkalyr (and optionally Cyprism) from their last commit
(`git archive`) into `build/deps`.

`python scripts/verify_simd.py` builds a SIMD and a scalar-only (`CYVEKYR_ENABLE_SIMD=OFF`)
configuration, runs the kernel parity contracts and the crowd regression, and checks that
`MassiveCrowd50kAgentsDemo 20000` prints the same digests in both: `ab4c1a104bd36423
8280ac3ab47f8511 77a1eb2bcca36d9f b0bca872812864a5 …` (the former `27dbd55a…` values belonged to
metres / Y up).

`python scripts/build_android.py [--shared] [--run-tests] [--install] [--publish] [--clean]`
cross-compiles for arm64-v8a (NDK r27, API 28, NEON kernels) against the Android prefixes of
CySkalyr and CySokl; `--run-tests` runs the tests on a device through adb, `--install` builds the
consumer against a staged package and runs it on the device.

Determinism across platforms: a fingerprint program over 14 scenes gives the same bits on MSVC,
GCC 13, Clang 18 (x86-64) and Android arm64 (Meta Quest 3). Before the port, 4 scenes differed
between platforms because of the C library's elementary functions and of `std::nth_element`.

Exercised: Windows x64 MSVC 19.44 (static, shared, Debug, ASan, bridge); Linux x64 GCC 13 and
Clang 18 under WSL (static, shared); Android arm64-v8a NDK r27 API 28 on a Meta Quest 3 (static and
shared, tests and consumer executed).

## Measurements (`tests/Measurements.cpp`)

| Measurement | Value |
| --- | --- |
| Ground tile build (3200 cm, 50 cm cells), median | 0.70 ms |
| Obstacle cutting (add, 1–2 tiles), median | 0.12 ms |
| SVO macro-tile (6400 cm, 100 cm leaves, 3 rocks) | 11.4 ms (background thread) |
| `quickPassabilityProbe`, random pairs on a 51 200 cm map | 25.5 µs mean, ~39 000 probes/s/thread |
| HPA* LOD 1, 20 km through unstreamed terrain | 0.026 ms |
| HPA* 20 km over 1 250 built coarse tiles | 0.73 ms |
| `updateCrowd` 50 000 agents, 24 threads, scalar / AVX-512 | 2.0 / 1.8 ms |
| `updateCrowd` 100 000 agents, 24 threads, scalar / AVX-512 | 3.3 / 3.0 ms |
| Analytical LOD, 100 000 agents, 1 thread | ≈ 35 ns/agent incl. grid and bookkeeping |
| SVO line of sight / raycast (separate benchmark, 20 000 segments through an asteroid field) | 0.20 / 0.22 µs per segment |

The SVO traversals prepare the segment once (ray slabs): 1.9x faster than before, same bits.

## Not covered by this validation

- macOS and Windows ARM64 (never built).
- Debug and AddressSanitizer runs outside Windows.
- The Cyprisme bridge on Linux and Android.
- Absolute length thresholds (obstacle sphere-tracing minimum step 5 cm and 64 iterations, Ground
  margins) are converted to cm but not relative to the scale; Ground tile indices (`i32`) overflow
  beyond about 6.9e12 cm from the origin; planetary cube-sphere tiles build about 15 % slower than
  before the port (exact `tan` / `atan`).
