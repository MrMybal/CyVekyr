"""Shared helpers for CyVekyr scripts (no third-party dependency)."""

import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
IS_WINDOWS = os.name == "nt"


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


def run(cmd, cwd=ROOT, check=True):
    print(">>", " ".join(str(c) for c in cmd), flush=True)
    return subprocess.run([str(c) for c in cmd], cwd=cwd, check=check)


def default_test_preset() -> str:
    return "windows-x64-tests" if IS_WINDOWS else "portable-tests"


def build_dir(preset: str) -> Path:
    return ROOT / "build" / preset


def configure_and_build(preset: str, config: str = "Release", extra=None):
    cmake = find_tool("cmake")
    run([cmake, "--preset", preset] + list(extra or []))
    cmd = [cmake, "--build", build_dir(preset), "--parallel"]
    if IS_WINDOWS:
        cmd += ["--config", config]
    run(cmd)


def ctest(preset: str, config: str = "Release", label: str = "") -> int:
    cmd = [find_tool("ctest"), "--test-dir", build_dir(preset), "--output-on-failure"]
    if IS_WINDOWS:
        cmd += ["-C", config]
    if label:
        cmd += ["-L", label]
    return run(cmd, check=False).returncode


def die(msg: str) -> None:
    print("ERROR:", msg, file=sys.stderr)
    sys.exit(1)
