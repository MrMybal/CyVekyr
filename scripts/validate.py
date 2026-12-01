#!/usr/bin/env python3
"""Full CyVekyr validation, milestone by milestone (jalon0 -> jalon5).

  1. configure + build the test preset (/W4 /WX, examples included) against the CySkalyr / CySokl
     prefixes of the chosen flavour (static by default, --shared for the shared prefixes),
  2. run CTest per milestone label, stop at the first failing milestone,
  3. optionally: Cyprisme bridge preset, scalar-only preset, measurements,
  4. install to a STAGING prefix (build/staging/...) and build a find_package(CyVekyr) consumer
     against it. The published prefix (build/install...) is only written by --publish, file by
     file, after everything passed: it is never emptied.

Debug and AddressSanitizer use the dependencies built by scripts/build_deps.py (build/deps/):
    python scripts/build_deps.py --variant debug && python scripts/validate.py --config Debug
    python scripts/build_deps.py --variant asan && python scripts/validate.py --asan
"""

import argparse
import shutil
import sys
from pathlib import Path

from _common import (CYNGINE, IS_WINDOWS, ROOT, build_dir, configure_and_build, ctest, default_test_preset,
                     dependency_prefixes, deps_variant_prefixes, die, find_tool, prefix_path, run)


def install_check(binary_dir: Path, config: str, prefix: Path, dependencies: list) -> None:
    cmake = find_tool("cmake")
    if prefix.exists():
        shutil.rmtree(prefix)  # a staging prefix only: the published one is never removed
    cmd = [cmake, "--install", binary_dir, "--prefix", prefix]
    if IS_WINDOWS:
        cmd += ["--config", config]
    run(cmd)
    consumer_build = ROOT / "build" / "consumer-check"
    if consumer_build.exists():
        shutil.rmtree(consumer_build)
    gen = ["-G", "Visual Studio 17 2022", "-A", "x64"] if IS_WINDOWS else [f"-DCMAKE_BUILD_TYPE={config}"]
    run([cmake, "-S", ROOT / "tests" / "consumer", "-B", consumer_build,
         f"-DCMAKE_PREFIX_PATH={prefix_path([prefix, *dependencies])}"] + gen)
    bcmd = [cmake, "--build", consumer_build]
    if IS_WINDOWS:
        bcmd += ["--config", config]
    run(bcmd)
    exe = consumer_build / (f"{config}/cyvekyr_consumer.exe" if IS_WINDOWS else "cyvekyr_consumer")
    run([exe])


def publish(staging: Path, published: Path) -> None:
    """Copies the checked package over the published prefix, file by file, never emptying it."""
    count = 0
    for src in sorted(p for p in staging.rglob("*") if p.is_file()):
        dst = published / src.relative_to(staging)
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        count += 1
    print(f"published {count} files to {published}")


def main() -> int:
    ap = argparse.ArgumentParser(description="Validate CyVekyr")
    ap.add_argument("--shared", action="store_true", help="build against the shared CySkalyr / CySokl prefixes")
    ap.add_argument("--config", default="Release")
    ap.add_argument("--asan", action="store_true", help="AddressSanitizer build (dependencies from build/deps/asan)")
    ap.add_argument("--with-cyprisme", action="store_true")
    ap.add_argument("--scalar", action="store_true", help="also validate the SIMD-off preset")
    ap.add_argument("--measurements", action="store_true")
    ap.add_argument("--install-prefix", default="", help="staging prefix (default build/staging/install[-shared])")
    ap.add_argument("--skip-install", action="store_true")
    ap.add_argument("--publish", action="store_true", help="after a full pass, copy the staged package to build/install[-shared]")
    args = ap.parse_args()

    variant = "asan" if args.asan else ("debug" if args.config == "Debug" else "")
    if variant and args.shared:
        die("Debug / ASan dependencies are built static only (scripts/build_deps.py)")
    if variant and args.publish:
        die("only the Release configuration is published")
    dependencies = deps_variant_prefixes(variant) if variant else dependency_prefixes(args.shared)
    for d in dependencies:
        if not (d / "lib" / "cmake").exists():
            die(f"dependency prefix missing: {d}" + (" (run scripts/build_deps.py)" if variant else ""))

    preset = default_test_preset(args.shared)
    extra = [f"-DCMAKE_PREFIX_PATH={prefix_path(dependencies)}"]
    if args.with_cyprisme:
        if IS_WINDOWS and not args.shared:
            preset = "windows-x64-cyprisme"
        else:
            extra.append("-DCYVEKYR_ENABLE_CYPRISME=ON")
        cyprism = CYNGINE / "Cyprism" / "build" / ("install" if IS_WINDOWS else "install-linux")
        extra = [f"-DCMAKE_PREFIX_PATH={prefix_path([cyprism, *dependencies])}"] + extra[1:]
    if args.asan:
        extra.append("-DCYVEKYR_SANITIZE_ADDRESS=ON")
    binary_dir = build_dir(preset).with_name(f"{preset}-{variant}") if variant else build_dir(preset)
    configure_and_build(preset, args.config, extra, binary_dir)
    for jalon in range(6):
        label = f"jalon{jalon}"
        print(f"=== {label} ===", flush=True)
        if ctest(preset, args.config, label, binary_dir) != 0:
            die(f"{label} failed: fix it before moving to the next milestone")
    if args.scalar:
        scalar = "windows-x64-scalar" if IS_WINDOWS else "portable-tests"
        scalar_dir = build_dir(scalar) if IS_WINDOWS else build_dir("portable-tests-scalar")
        scalar_extra = [f"-DCMAKE_PREFIX_PATH={prefix_path(dependencies)}", "-DCYVEKYR_ENABLE_SIMD=OFF"]
        configure_and_build(scalar, args.config, scalar_extra, scalar_dir)
        if ctest(scalar, args.config, "", scalar_dir) != 0:
            die("scalar-only build failed")
    if args.measurements:
        meas = "windows-x64-measurements" if IS_WINDOWS else preset
        meas_dir = build_dir(meas) if IS_WINDOWS else build_dir("portable-tests-measurements")
        configure_and_build(meas, args.config, [f"-DCMAKE_PREFIX_PATH={prefix_path(dependencies)}",
                                                "-DCYVEKYR_BUILD_MEASUREMENTS=ON"], meas_dir)
        exe = meas_dir / "tests" / (f"{args.config}/Measurements.exe" if IS_WINDOWS else "Measurements")
        run([exe, meas_dir / "measurements.json"])
    if args.asan and not args.skip_install:
        print("install check skipped: an instrumented library links only into instrumented programs", flush=True)
    elif not args.skip_install:
        flavour = "install" + ("" if IS_WINDOWS else "-linux") + ("-shared" if args.shared else "")
        staging = Path(args.install_prefix) if args.install_prefix else ROOT / "build" / "staging" / (variant or flavour)
        install_check(binary_dir, args.config, staging.resolve(), dependencies)
        if args.publish:
            publish(staging.resolve(), ROOT / "build" / flavour)
    print("CyVekyr validation: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
