#!/usr/bin/env python3
"""Cross-compiles CyVekyr::Core for Android arm64-v8a (NEON kernels) with the NDK CMake toolchain.
NDK lookup: --ndk, $ANDROID_NDK_HOME, $ANDROID_NDK_ROOT, then the newest <Android SDK>/ndk/*."""

import argparse
import os
import sys
from pathlib import Path

from _common import ROOT, die, find_tool, run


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
    ap.add_argument("--platform", default="android-26")
    args = ap.parse_args()
    ndk = find_ndk(args.ndk)
    cmake = find_tool("cmake")
    out = ROOT / "build" / f"android-{args.abi}"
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
         "-DCYVEKYR_BUILD_TESTS=OFF"])
    run([cmake, "--build", out, "--parallel"])
    print(f"Android {args.abi} build: OK ({out})")
    return 0


if __name__ == "__main__":
    sys.exit(main())
