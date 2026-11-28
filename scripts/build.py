#!/usr/bin/env python3
"""Build CyVekyr from a CMake preset, optionally with the Cyprisme bridge, and install it."""

import argparse
import sys

from _common import IS_WINDOWS, build_dir, configure_and_build, default_test_preset, find_tool, run


def main() -> int:
    ap = argparse.ArgumentParser(description="Build CyVekyr")
    ap.add_argument("--preset", default=default_test_preset())
    ap.add_argument("--config", default="Release")
    ap.add_argument("--with-cyprisme", action="store_true", help="enable CyVekyr::CyprismeBridge")
    ap.add_argument("--cyprisme-prefix", default="", help="Cyprisme install prefix (default: sibling Cyprism*/build/install)")
    ap.add_argument("--install-prefix", default="", help="run cmake --install to this prefix")
    args = ap.parse_args()

    extra = []
    if args.with_cyprisme:
        extra.append("-DCYVEKYR_ENABLE_CYPRISME=ON")
        if args.cyprisme_prefix:
            extra.append(f"-DCYVEKYR_CYPRISME_PREFIX={args.cyprisme_prefix}")
    configure_and_build(args.preset, args.config, extra)
    if args.install_prefix:
        cmd = [find_tool("cmake"), "--install", build_dir(args.preset), "--prefix", args.install_prefix]
        if IS_WINDOWS:
            cmd += ["--config", args.config]
        run(cmd)
    return 0


if __name__ == "__main__":
    sys.exit(main())
