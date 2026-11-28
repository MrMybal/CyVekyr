#!/usr/bin/env python3
"""SIMD verification: builds the SIMD and the scalar-only configurations, runs the kernel parity
contracts (bit-exact Scalar == SSE2 == AVX2 == AVX-512 == NEON on the host) and the crowd
determinism regression (identical stateHash64 across thread counts and SIMD levels), then checks
that both builds produce the same first-frames hash in the 50k crowd demo."""

import argparse
import re
import subprocess
import sys

from _common import IS_WINDOWS, build_dir, configure_and_build, die, run


def exe(preset: str, config: str, sub: str, name: str):
    return build_dir(preset) / sub / (f"{config}/{name}.exe" if IS_WINDOWS else name)


def demo_hashes(preset: str, config: str):
    out = subprocess.run([str(exe(preset, config, "examples", "MassiveCrowd50kAgentsDemo")), "20000"], capture_output=True,
                         text=True, check=True).stdout
    return re.findall(r"hash ([0-9a-f]{16})", out)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--config", default="Release")
    args = ap.parse_args()
    simd = "windows-x64-tests" if IS_WINDOWS else "portable-tests"
    scalar = "windows-x64-scalar" if IS_WINDOWS else "portable-tests"
    configure_and_build(simd, args.config)
    for test in ("Contracts", "MassCrowdDeterminismRegression"):
        run([exe(simd, args.config, "tests", test)])
    if IS_WINDOWS:
        configure_and_build(scalar, args.config, ["-DCYVEKYR_BUILD_EXAMPLES=ON"])
        a, b = demo_hashes(simd, args.config), demo_hashes(scalar, args.config)
        print("SIMD build hashes  :", a[:4])
        print("Scalar build hashes:", b[:4])
        if a != b:
            die("SIMD and scalar-only builds diverge")
    print("SIMD verification: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
