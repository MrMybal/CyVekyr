#!/usr/bin/env python3
"""Builds CySokl, CySkalyr (and optionally Cyprism) into build/deps/<variant>/ for the
configurations their published prefixes do not provide: MSVC Debug and AddressSanitizer.

The sources are taken from each repository's LAST COMMIT (`git archive`), never from its working
tree, which may be half-way through a change. The sibling repositories are only read.

    python scripts/build_deps.py --variant debug
    python scripts/build_deps.py --variant asan --with-cyprism
    python scripts/build_deps.py --variant debug --cyskalyr-commit 1934025
"""

import argparse
import io
import subprocess
import sys
import tarfile
from pathlib import Path

from _common import CYNGINE, IS_WINDOWS, ROOT, find_tool, prefix_path, run

VARIANTS = {
    # name: (CMake configuration, sanitizer)
    "debug": ("Debug", False),
    "asan": ("Release", True),
}


def git(repo: Path, *args: str) -> bytes:
    # safe.directory: some checkouts belong to another Windows account; reading them is harmless.
    cmd = ["git", "-c", f"safe.directory={repo.as_posix()}", "-C", str(repo), *args]
    return subprocess.run(cmd, check=True, capture_output=True).stdout


def export(repo: Path, commit: str, name: str) -> tuple:
    full = git(repo, "rev-parse", "--verify", f"{commit}^{{commit}}").decode().strip()
    src = ROOT / "build" / "deps" / "src" / f"{name}-{full[:7]}"
    if not (src / "CMakeLists.txt").exists():
        src.mkdir(parents=True, exist_ok=True)
        with tarfile.open(fileobj=io.BytesIO(git(repo, "archive", "--format=tar", full))) as tar:
            tar.extractall(src)
    return src, full


def build(name: str, src: Path, variant: str, options: list, prefixes: list) -> Path:
    config, _ = VARIANTS[variant]
    cmake = find_tool("cmake")
    out = ROOT / "build" / "deps" / "build" / f"{src.name}-{variant}"
    prefix = ROOT / "build" / "deps" / variant / name
    gen = ["-G", "Visual Studio 17 2022", "-A", "x64"] if IS_WINDOWS else ["-G", "Ninja", f"-DCMAKE_BUILD_TYPE={config}"]
    run([cmake, "-S", src, "-B", out, *gen, f"-DCMAKE_PREFIX_PATH={prefix_path(prefixes)}", *options])
    run([cmake, "--build", out, "--parallel", *(["--config", config] if IS_WINDOWS else [])])
    run([cmake, "--install", out, "--prefix", prefix, *(["--config", config] if IS_WINDOWS else [])])
    return prefix


def main() -> int:
    ap = argparse.ArgumentParser(description="Build CyVekyr's dependencies for Debug / ASan")
    ap.add_argument("--variant", choices=sorted(VARIANTS), required=True)
    ap.add_argument("--cysokl-commit", default="HEAD")
    ap.add_argument("--cyskalyr-commit", default="HEAD")
    ap.add_argument("--cyprism-commit", default="HEAD")
    ap.add_argument("--with-cyprism", action="store_true")
    args = ap.parse_args()
    _, asan = VARIANTS[args.variant]
    on = lambda flag: "ON" if flag else "OFF"  # noqa: E731

    sokl_src, sokl = export(CYNGINE / "CySokl", args.cysokl_commit, "cysokl")
    sokl_prefix = build("cysokl", sokl_src, args.variant, [f"-DCYSOKL_SANITIZE_ADDRESS={on(asan)}"], [])
    skalyr_src, skalyr = export(CYNGINE / "CySkalyr", args.cyskalyr_commit, "cyskalyr")
    skalyr_prefix = build("cyskalyr", skalyr_src, args.variant, [f"-DCYSKALYR_SANITIZE_ADDRESS={on(asan)}"], [sokl_prefix])
    print(f"CySokl {sokl[:7]} -> {sokl_prefix}")
    print(f"CySkalyr {skalyr[:7]} -> {skalyr_prefix}")
    if args.with_cyprism:
        prism_src, prism = export(CYNGINE / "Cyprism", args.cyprism_commit, "cyprism")
        prism_prefix = build("cyprism", prism_src, args.variant,
                             [f"-DCYPRISME_SANITIZE_ADDRESS={on(asan)}", "-DCYPRISME_BUILD_CLI=OFF", "-DCYPRISME_BUILD_GLTF=OFF"],
                             [skalyr_prefix, sokl_prefix])
        print(f"Cyprism {prism[:7]} -> {prism_prefix}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
