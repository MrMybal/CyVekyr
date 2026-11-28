# Validation

Historical reference measurements below use Windows x64, MSVC Release and strict floating-point flags.
Timings depend on workload, scheduling and thread count; they are reference observations rather than performance guarantees.

## Milestones (CTest labels)

| Label | Executable | Checks |
| --- | --- | --- |
| `jalon0` | `Contracts` | SoA 64 B alignment & padding, LWC at 10^8 km (round trip < 1 mm), CPU dispatch, bit parity of squared-distance and ORCA kernels (Scalar = SSE2 = AVX2 = AVX-512), hashing, frame allocator, job system coverage + 0 allocation, gravity, BVH |
| `jalon1` | `ThreeDomainsRegression` | door funnel (58.4 m vs 58.0 optimum), 30°/60° slopes, stairs vs ledge, off-mesh link, planet R = 120 m (path 188.5 m for a 188.5 m arc, altitude within the facet error), floor → wall → ceiling and ship hull (Surface), dihedral limit, asteroid field (Lazy Theta*, path +1.5 % of the straight line, clearance > 0.25 m), empty SVO tile = 1 node |
| `jalon1` | `StreamingAndObstaclesRegression` | 200 m/s predictive cone (2 067 m look-ahead, level 2), async build/commit/evict, deterministic streaming identical for 1 and 8 threads, obstacle cut **0.11–0.19 ms**, belief vs truth planning, door state toggle without re-cut, moving train + nested lift, lanes |
| `jalon2` | `FastEstimateAndLodRegression` | probe states (clear line, sealed room, hollow pillar, outside world, same component, unstreamed), probe **mean 16–18 µs, p90 ≈ 25 µs, p99 ≈ 28–31 µs**, 20 km LOD 1 macro in **0.04–0.05 ms**, 20 km LOD 0 → 1 → 2 with 209 sliding refinements to `ExactReady`, **frame budget 1 ms: mean 0.05–0.06 ms, worst 0.64–0.86 ms**, Lazy Theta* + turn radius, PathQueue priority/round-robin |
| `jalon3` | `NavigationMemoryRegression` | layers / views basics, ~56 B per explored tile, naive explorer and dynamic-fog agent discover a hidden barricade → `PathInvalidatedByDiscovery` → reach the goal (windows 3, 4, 5), squad / faction sharing of a destroyed bridge, newer-wins, decay, knowledge-aware FastEstimate |
| `jalon4` | `MassCrowdDeterminismRegression` | tangent-plane ORCA on a wall, flow field around a wall (199/200), **22 000 agents: `stateHash64` identical for 1 / 16 threads and Scalar / SSE2 / AVX2 / AVX-512, 0 allocation in `updateCrowd()`, 0 deep overlap**, NavWorld façade |
| `jalon5` | `CyprismeBridgeRegression` (bridge preset) | cooked `.cyprisme` asset placed 10 000 km away → Ground path around a wall, render-only decal excluded, SVO from the same asset |
| `jalon5` | `Measurements` (measurements preset) | see below |

`python scripts/validate.py --with-cyprisme --scalar` runs the labels in order (stopping at the
first failure), the SIMD-off preset, then `cmake --install --prefix build/install` and builds +
runs `tests/consumer` through `find_package(CyVekyr CONFIG REQUIRED)`.

`python scripts/verify_simd.py` additionally checks that a build with `CYVEKYR_ENABLE_SIMD=OFF`
produces the same crowd hashes as the AVX-512 build (`27dbd55a28b004d0 c30275dff23f54ef …` on both).

`python scripts/build_android.py` cross-compiles `CyVekyr::Core` for arm64-v8a with NDK 27.2
(clang, `-Wall -Wextra -Wpedantic`, NEON kernels): 0 warning. The binaries were not executed on a
device.

## Measurements (`tests/Measurements.cpp`)

| Measurement | Value |
| --- | --- |
| Ground tile build (32 m, 0.5 m cells), median | 0.99 ms |
| Obstacle cutting (add, 1–2 tiles), median | 0.18 ms |
| SVO macro-tile (64 m, 1 m leaves, 3 rocks) | 25 ms (background thread) |
| `quickPassabilityProbe`, random pairs on a 512 m map | 33 µs mean, ~30 000 probes/s/thread |
| HPA* LOD 1, 20 km through unstreamed terrain | 0.036 ms |
| HPA* 20 km over 1 250 built coarse tiles | 1.2 ms |
| `updateCrowd` 50 000 agents, 24 threads, scalar / AVX-512 | 4.5 / 3.1 ms |
| `updateCrowd` 100 000 agents, 24 threads, scalar / AVX-512 | 5.8 / 5.7 ms |
| 100 000 analytical agents, 1 thread | 5.9 ms (≈ 59 ns/agent incl. grid and bookkeeping) |

## Not covered by this validation

- Execution on Linux, macOS, Android devices (build paths only; Android verified as compile + link).
- clang-cl / GCC warning levels on the tests (the library itself compiles cleanly with NDK clang).
- AddressSanitizer runs (`CYVEKYR_SANITIZE_ADDRESS` is wired but was not run here).
