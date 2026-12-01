"""Shared helpers for CyVekyr scripts (no third-party dependency)."""

import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
IS_WINDOWS = os.name == "nt"
CYNGINE = ROOT.parent  # sibling checkouts: CySkalyr, CySokl, Cyprism


def find_tool(name: str) -> str:
    found = shutil.which(name)
    if found:
        return found
    if IS_WINDOWS:
        for edition in ("Community", "Professional", "Enterprise", "BuildTools"):
            base = Path(rf"C:\Program Files\Microsoft Visual Studio\2022\{edition}\Common7\IDE\CommonExtensions\Microsoft\CMake")
            for p in (base / "CMake" / "bin" / f"{name}.exe", base / "Ninja" / f"{name}.exe"):
                if p.exists():
                    return str(p)
    raise RuntimeError(f"{name} not found in PATH or Visual Studio 2022")


def run(cmd, cwd=ROOT, check=True, env=None):
    print(">>", " ".join(str(c) for c in cmd), flush=True)
    return subprocess.run([str(c) for c in cmd], cwd=cwd, check=check, env=env)


def default_test_preset(shared: bool = False) -> str:
    base = "windows-x64-tests" if IS_WINDOWS else "portable-tests"
    return base + ("-shared" if shared else "")


def build_dir(preset: str) -> Path:
    return ROOT / "build" / preset


def dependency_prefixes(shared: bool = False) -> list:
    """Release prefixes of CySkalyr and CySokl published next to this checkout (same flavour)."""
    suffix = ("install" if IS_WINDOWS else "install-linux") + ("-shared" if shared else "")
    return [CYNGINE / "CySkalyr" / "build" / suffix, CYNGINE / "CySokl" / "build" / suffix]


def deps_variant_prefixes(variant: str) -> list:
    """Prefixes built by scripts/build_deps.py for configurations the published prefixes lack."""
    base = ROOT / "build" / "deps" / variant
    return [base / "cyskalyr", base / "cysokl"]


def prefix_path(prefixes) -> str:
    return ";".join(str(p).replace("\\", "/") for p in prefixes)


def configure_and_build(preset: str, config: str = "Release", extra=None, binary_dir=None, clean: bool = False):
    cmake = find_tool("cmake")
    out = Path(binary_dir) if binary_dir else build_dir(preset)
    cmd = [cmake, "--preset", preset] + (["-B", out] if binary_dir else []) + list(extra or [])
    run(cmd)
    cmd = [cmake, "--build", out, "--parallel"]
    if IS_WINDOWS:
        cmd += ["--config", config]
    if clean:
        # Published prefixes keep the dates of their sources: a new CySkalyr / CySokl can have older
        # header dates than the objects built against the previous one. Rebuild everything.
        cmd += ["--clean-first"]
    run(cmd)
    return out


def ctest(preset: str, config: str = "Release", label: str = "", binary_dir=None) -> int:
    out = Path(binary_dir) if binary_dir else build_dir(preset)
    cmd = [find_tool("ctest"), "--test-dir", out, "--output-on-failure"]
    if IS_WINDOWS:
        cmd += ["-C", config]
    if label:
        cmd += ["-L", label]
    return run(cmd, check=False).returncode


def publish(staging: Path, published: Path) -> None:
    """Copies a checked package over a published prefix, file by file: the prefix is never emptied,
    so a build reading it meanwhile sees a complete package. Headers of CyVekyr that the new package
    no longer has (removed APIs) are then deleted, and named."""
    count = 0
    for src in sorted(p for p in staging.rglob("*") if p.is_file()):
        dst = published / src.relative_to(staging)
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        count += 1
    removed = []
    headers = published / "include" / "cyvekyr"
    if headers.is_dir():
        for old in sorted(p for p in headers.rglob("*") if p.is_file()):
            if not (staging / old.relative_to(published)).exists():
                old.unlink()
                removed.append(old.relative_to(published).as_posix())
    print(f"published {count} files to {published}")
    for r in removed:
        print(f"  removed obsolete header {r}")


def die(msg: str) -> None:
    print("ERROR:", msg, file=sys.stderr)
    sys.exit(1)
