#!/usr/bin/env python3
"""Cross-compiles CyVekyr::Core for Android arm64-v8a (NEON kernels) with the NDK CMake toolchain,
against the static Android prefixes of CySkalyr and CySokl (API level 28). With --run-tests the
tests are built too, pushed to a device with adb and run there.
NDK lookup: --ndk, $ANDROID_NDK_HOME, $ANDROID_NDK_ROOT, then the newest <Android SDK>/ndk/*.

The shared flavour is not offered: the shared Android prefix of CySokl is still 0.1.0."""

import argparse
import os
import sys
from pathlib import Path

import shutil
import subprocess

from _common import CYNGINE, ROOT, die, find_tool, run

TESTS = ("Contracts", "ThreeDomainsRegression", "StreamingAndObstaclesRegression", "FrameAndUnitInvarianceRegression",
         "FastEstimateAndLodRegression", "NavigationMemoryRegression", "MassCrowdDeterminismRegression")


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


def run_on_device(out: Path) -> None:
    a = adb()
    remote = "/data/local/tmp/cyvekyr-tests"
    subprocess.run([a, "shell", f"mkdir -p {remote}"], check=True)
    failures = []
    for name in TESTS:
        subprocess.run([a, "push", str(out / "tests" / name), f"{remote}/{name}"], check=True, capture_output=True)
        rc = subprocess.run([a, "shell", f"chmod 755 {remote}/{name} && cd {remote} && ./{name}"]).returncode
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
    ap.add_argument("--run-tests", action="store_true", help="build the tests and run them on a device (adb)")
    args = ap.parse_args()
    ndk = find_ndk(args.ndk)
    cmake = find_tool("cmake")
    out = ROOT / "build" / f"android-{args.abi}"
    skalyr = CYNGINE / "CySkalyr" / "build" / f"install-android-{args.abi}"
    sokl = CYNGINE / "CySokl" / "build" / f"install-android-{args.abi}"
    for p in (skalyr, sokl):
        if not (p / "lib" / "cmake").exists():
            die(f"Android prefix missing: {p}")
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
    run([cmake, "--build", out, "--parallel"])
    print(f"Android {args.abi} build: OK ({out})")
    if args.run_tests:
        run_on_device(out)
        print("Android tests on the device: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
