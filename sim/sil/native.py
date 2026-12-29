"""Build a piece of the robot's C++ as a library that Python can load, on Windows, Linux or macOS.

    python sim/sil/native.py       -> builds the simulator's firmware library for all six targets, as a check

One compiler for all of them: zig's clang (`pip install ziglang`), so a student needs no other tool. Used by build.py (the
whole firmware), e6_map_link_checks.py (the lidar module's program) and ../e6_floor.py (the floor sensor logic).
"""
from __future__ import annotations

import platform
import subprocess
import sys
from pathlib import Path

SIL = Path(__file__).resolve().parent
SUFFIX = {"win32": ".dll", "darwin": ".dylib"}.get(sys.platform, ".so")
TARGETS = {("win32", "x86_64"): "x86_64-windows-gnu", ("win32", "aarch64"): "aarch64-windows-gnu",
           ("linux", "x86_64"): "x86_64-linux-gnu.2.28", ("linux", "aarch64"): "aarch64-linux-gnu.2.28",
           ("darwin", "x86_64"): "x86_64-macos", ("darwin", "aarch64"): "aarch64-macos"}


def target():
    """The zig target for the Python that is running (it has to match Python, not the PC)."""
    m = platform.machine().lower()
    arch = "aarch64" if m in ("arm64", "aarch64") else "x86_64" if m in ("amd64", "x86_64") else m
    if sys.platform == "win32" and "ARM64" not in sys.version.upper():
        arch = "x86_64"                              # an x64 Python on an ARM PC still loads x64 libraries
    try:
        return TARGETS[sys.platform, arch]
    except KeyError:
        raise RuntimeError(f"The simulator has no build for {sys.platform} on {m}. Known: {sorted(TARGETS)}") from None


def compile_lib(out, sources, includes, flags=(), to=None):
    to = to or target()
    out.parent.mkdir(parents=True, exist_ok=True)
    cmd = [sys.executable, "-m", "ziglang", "c++", "-target", to, "-std=gnu++17", "-O2", "-shared", *flags,
           *([] if "windows" in to else ["-fPIC", "-fvisibility=hidden"]),
           *(f"-I{i}" for i in includes), "-o", str(out), *map(str, sources)]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True)
    except OSError as e:
        raise RuntimeError(f"The compiler did not start: {e}") from e
    if r.returncode:
        raise RuntimeError(f"Build for {to} failed:\n" + r.stderr[-6000:])
    return out


def build(out, sources, includes, deps=None, flags=("-Wall", "-Werror"), force=False):
    """The library, built again only when one of `deps` is newer."""
    deps = deps or sources
    if force or not out.exists() or any(Path(p).stat().st_mtime > out.stat().st_mtime for p in deps):
        compile_lib(out, sources, includes, flags)
    return out


if __name__ == "__main__":
    import tempfile

    import build as B
    with tempfile.TemporaryDirectory() as tmp:
        for (system, arch), to in TARGETS.items():
            p = compile_lib(Path(tmp) / f"{system}_{arch}", B.SOURCES, B.INCLUDES, B.FLAGS, to)
            print(f"{system:7} {arch:8} built, {p.stat().st_size // 1024} KB")
