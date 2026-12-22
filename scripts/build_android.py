#!/usr/bin/env python3
"""Cross-compiles CyVekyr::Core for Android arm64-v8a (NEON kernels) with the NDK CMake toolchain,
against the Android prefixes of CySkalyr and CySokl (API level 28): static by default, shared with
--shared (libcyskalyr.so and libcysokl.so are then pushed next to the programs run on the device).
With --run-tests the tests are built too, pushed to a device with adb and run there.
NDK lookup: --ndk, $ANDROID_NDK_HOME, $ANDROID_NDK_ROOT, then the newest <Android SDK>/ndk/*."""

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

from _common import CYNGINE, ROOT, die, find_tool, publish, run

TESTS = ("Contracts", "ThreeDomainsRegression", "StreamingAndObstaclesRegression", "FrameAndUnitInvarianceRegression",
         "FastEstimateAndLodRegression", "NavigationMemoryRegression", "MassCrowdDeterminismRegression",
         "GroundScaleRegression", "CrowdNavigationRegression", "DynamicWorldRegression", "EdgeCasesRegression")


def adb() -> str:
    found = shutil.which("adb")
    if found:
        return found
    for root in (os.environ.get("ANDROID_SDK_ROOT", ""), os.environ.get("ANDROID_HOME", ""),
                 str(Path.home() / "AppData" / "Local" / "Android" / "Sdk"), str(Path.home() / "Android" / "Sdk")):
        cand = Path(root) / "platform-tools" / ("adb.exe" if os.name == "nt" else "adb") if root else None
        if cand and cand.exists():
            return str(cand)
    die("adb not found")
    raise SystemExit(1)


def push_libraries(a: str, remote: str, libraries: list) -> str:
    """Pushes the shared libraries a program needs; returns the shell prefix that finds them."""
    for lib in libraries:
        subprocess.run([a, "push", str(lib), f"{remote}/{lib.name}"], check=True, capture_output=True)
    return f"LD_LIBRARY_PATH={remote} " if libraries else ""


def run_on_device(out: Path, libraries: list) -> None:
    a = adb()
    remote = "/data/local/tmp/cyvekyr-tests"
    subprocess.run([a, "shell", f"mkdir -p {remote}"], check=True)
    env = push_libraries(a, remote, libraries)
    failures = []
    for name in TESTS:
        subprocess.run([a, "push", str(out / "tests" / name), f"{remote}/{name}"], check=True, capture_output=True)
        rc = subprocess.run([a, "shell", f"chmod 755 {remote}/{name} && cd {remote} && {env}./{name}"]).returncode
        print(f"=== {name}: {'OK' if rc == 0 else 'FAILED'}", flush=True)
        if rc != 0:
            failures.append(name)
    subprocess.run([a, "shell", f"rm -rf {remote}"], check=False)
    if failures:
        die("failed on the device: " + ", ".join(failures))


def find_ndk(explicit: str) -> Path:
    for cand in (explicit, os.environ.get("ANDROID_NDK_HOME", ""), os.environ.get("ANDROID_NDK_ROOT", "")):
        if cand and (Path(cand) / "build" / "cmake" / "android.toolchain.cmake").exists():
            return Path(cand)
    sdk_roots = [os.environ.get("ANDROID_SDK_ROOT", ""), os.environ.get("ANDROID_HOME", ""),
                 str(Path.home() / "AppData" / "Local" / "Android" / "Sdk"), str(Path.home() / "Android" / "Sdk")]
    for root in sdk_roots:
        ndk_dir = Path(root) / "ndk" if root else None
        if ndk_dir and ndk_dir.is_dir():
            versions = sorted(p for p in ndk_dir.iterdir() if (p / "build" / "cmake" / "android.toolchain.cmake").exists())
            if versions:
                return versions[-1]
    die("Android NDK not found (use --ndk or set ANDROID_NDK_HOME)")
    raise SystemExit(1)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--ndk", default="")
    ap.add_argument("--abi", default="arm64-v8a")
    ap.add_argument("--platform", default="android-28")
    ap.add_argument("--shared", action="store_true", help="link the shared CySkalyr / CySokl prefixes")
    ap.add_argument("--clean", action="store_true", help="rebuild everything (after the dependency prefixes changed)")
    ap.add_argument("--run-tests", action="store_true", help="build the tests and run them on a device (adb)")
    ap.add_argument("--install", action="store_true",
                    help="install to build/staging/install-android-<abi> and build the consumer against it "
                         "(run on the device when one is connected)")
    ap.add_argument("--publish", action="store_true",
                    help="after --install passed, copy the package to build/install-android-<abi>[-shared], "
                         "file by file")
    args = ap.parse_args()
    ndk = find_ndk(args.ndk)
    cmake = find_tool("cmake")
    flavour = f"android-{args.abi}" + ("-shared" if args.shared else "")
    out = ROOT / "build" / flavour
    skalyr = CYNGINE / "CySkalyr" / "build" / f"install-{flavour}"
    sokl = CYNGINE / "CySokl" / "build" / f"install-{flavour}"
    for p in (skalyr, sokl):
        if not (p / "lib" / "cmake").exists():
            die(f"Android prefix missing: {p}")
    libraries = [skalyr / "lib" / "libcyskalyr.so", sokl / "lib" / "libcysokl.so"] if args.shared else []
    gen = []
    ninja = None
    try:
        ninja = find_tool("ninja")
    except RuntimeError:
        pass
    if ninja:
        gen = ["-G", "Ninja", f"-DCMAKE_MAKE_PROGRAM={ninja}"]
    run([cmake, "-S", ROOT, "-B", out, *gen, f"-DCMAKE_TOOLCHAIN_FILE={ndk / 'build' / 'cmake' / 'android.toolchain.cmake'}",
         f"-DANDROID_ABI={args.abi}", f"-DANDROID_PLATFORM={args.platform}", "-DCMAKE_BUILD_TYPE=Release",
         # The NDK toolchain restricts find_package to its sysroot: name both packages.
         f"-DCySkalyr_DIR={skalyr / 'lib' / 'cmake' / 'CySkalyr'}", f"-DCySokl_DIR={sokl / 'lib' / 'cmake' / 'CySokl'}",
         f"-DCYVEKYR_BUILD_TESTS={'ON' if args.run_tests else 'OFF'}", "-DCYVEKYR_WARNINGS_AS_ERRORS=ON"])
    run([cmake, "--build", out, "--parallel", *(["--clean-first"] if args.clean else [])])
    print(f"Android {args.abi} build: OK ({out})")
    if args.run_tests:
        run_on_device(out, libraries)
        print("Android tests on the device: OK")
    if args.publish and not args.install:
        die("--publish needs --install (the package is checked before it is published)")
    if args.install:
        staging = ROOT / "build" / "staging" / f"install-{flavour}"
        if staging.exists():
            shutil.rmtree(staging)  # a staging prefix only: the published one is never removed
        run([cmake, "--install", out, "--prefix", staging])
        consumer = ROOT / "build" / f"consumer-check-{flavour}"
        if consumer.exists():
            shutil.rmtree(consumer)
        run([cmake, "-S", ROOT / "tests" / "consumer", "-B", consumer, *gen,
             f"-DCMAKE_TOOLCHAIN_FILE={ndk / 'build' / 'cmake' / 'android.toolchain.cmake'}",
             f"-DANDROID_ABI={args.abi}", f"-DANDROID_PLATFORM={args.platform}", "-DCMAKE_BUILD_TYPE=Release",
             f"-DCyVekyr_DIR={staging / 'lib' / 'cmake' / 'CyVekyr'}",
             f"-DCySkalyr_DIR={skalyr / 'lib' / 'cmake' / 'CySkalyr'}", f"-DCySokl_DIR={sokl / 'lib' / 'cmake' / 'CySokl'}"])
        run([cmake, "--build", consumer, "--parallel"])
        devices = subprocess.run([adb(), "devices"], capture_output=True, text=True).stdout.splitlines()[1:]
        if any(line.strip().endswith("device") for line in devices):
            a = adb()
            remote = "/data/local/tmp/cyvekyr-consumer"
            subprocess.run([a, "shell", f"mkdir -p {remote}"], check=True)
            env = push_libraries(a, remote, libraries)
            subprocess.run([a, "push", str(consumer / "cyvekyr_consumer"), f"{remote}/cyvekyr_consumer"], check=True,
                           capture_output=True)
            rc = subprocess.run([a, "shell", f"chmod 755 {remote}/cyvekyr_consumer && cd {remote} && "
                                             f"{env}./cyvekyr_consumer"]).returncode
            subprocess.run([a, "shell", f"rm -rf {remote}"], check=False)
            if rc != 0:
                die("the consumer failed on the device")
            print("Android consumer on the device: OK")
        else:
            print("Android consumer built (no device connected: not run)")
        if args.publish:
            publish(staging, ROOT / "build" / f"install-{flavour}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
