#!/usr/bin/env python3
"""Full CyVekyr validation, milestone by milestone (jalon0 -> jalon5).

  1. configure + build the test preset (/W4 /WX, examples included),
  2. run CTest per milestone label, stop at the first failing milestone,
  3. optionally: Cyprisme bridge preset, scalar-only preset, measurements,
  4. install to build/install and build a find_package(CyVekyr) consumer against it.
"""

import argparse
import shutil
import sys

from _common import IS_WINDOWS, ROOT, build_dir, configure_and_build, ctest, default_test_preset, die, find_tool, run


def install_check(preset: str, config: str, prefix) -> None:
    cmake = find_tool("cmake")
    cmd = [cmake, "--install", build_dir(preset), "--prefix", prefix]
    if IS_WINDOWS:
        cmd += ["--config", config]
    run(cmd)
    consumer_build = ROOT / "build" / "consumer-check"
    if consumer_build.exists():
        shutil.rmtree(consumer_build)
    gen = ["-G", "Visual Studio 17 2022", "-A", "x64"] if IS_WINDOWS else []
    run([cmake, "-S", ROOT / "tests" / "consumer", "-B", consumer_build, f"-DCMAKE_PREFIX_PATH={prefix}"] + gen)
    bcmd = [cmake, "--build", consumer_build]
    if IS_WINDOWS:
        bcmd += ["--config", config]
    run(bcmd)
    exe = consumer_build / (f"{config}/cyvekyr_consumer.exe" if IS_WINDOWS else "cyvekyr_consumer")
    run([exe])


def main() -> int:
    ap = argparse.ArgumentParser(description="Validate CyVekyr")
    ap.add_argument("--preset", default=default_test_preset())
    ap.add_argument("--config", default="Release")
    ap.add_argument("--with-cyprisme", action="store_true")
    ap.add_argument("--scalar", action="store_true", help="also validate the SIMD-off preset")
    ap.add_argument("--measurements", action="store_true")
    ap.add_argument("--install-prefix", default=str(ROOT / "build" / "install"))
    ap.add_argument("--skip-install", action="store_true")
    args = ap.parse_args()

    preset = "windows-x64-cyprisme" if args.with_cyprisme and IS_WINDOWS else args.preset
    extra = ["-DCYVEKYR_ENABLE_CYPRISME=ON"] if args.with_cyprisme and not IS_WINDOWS else []
    configure_and_build(preset, args.config, extra)
    for jalon in range(6):
        label = f"jalon{jalon}"
        print(f"=== {label} ===", flush=True)
        if ctest(preset, args.config, label) != 0:
            die(f"{label} failed: fix it before moving to the next milestone")
    if args.scalar:
        scalar = "windows-x64-scalar" if IS_WINDOWS else "portable-tests"
        configure_and_build(scalar, args.config, [] if IS_WINDOWS else ["-DCYVEKYR_ENABLE_SIMD=OFF"])
        if ctest(scalar, args.config) != 0:
            die("scalar-only build failed")
    if args.measurements:
        meas = "windows-x64-measurements" if IS_WINDOWS else args.preset
        configure_and_build(meas, args.config, [] if IS_WINDOWS else ["-DCYVEKYR_BUILD_MEASUREMENTS=ON"])
        exe = build_dir(meas) / "tests" / (f"{args.config}/Measurements.exe" if IS_WINDOWS else "Measurements")
        run([exe, build_dir(meas) / "measurements.json"])
    if not args.skip_install:
        install_check(preset, args.config, args.install_prefix)
    print("CyVekyr validation: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
