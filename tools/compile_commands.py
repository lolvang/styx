"""Writes build/compile_commands.json, so that clangd (in Zed, VS Code and others) knows how each
file is compiled and can jump to definitions, find references and show errors as you type.

    python tools/compile_commands.py

Run it once, and again after upgrading zig; clangd guesses commands for files added since from
their neighbours. clangd finds the file in build/ by itself.

The commands are the clang build's: zig's target (x86_64-windows-gnu) and its own headers, read
from `zig c++ -###`, for this machine's CPU, so clangd sees the code the clang build compiles.

src/'s headers aren't self-contained: an .inl relies on the headers styx.h includes before it. So
each is given styx.h as a forced include, which makes clangd see it in context. That includes the
file twice, and the redefinitions it reports are suppressed in .clangd. The SIMD paths a build for
this CPU skips (scalar/, sse/) get the level that uses them. Test headers get test/tests.cpp the
same way, and the tests' STYX_TESTS_FROM_SRC makes tests.cpp include src/ rather than the generated
single header, so jumps land in the source.
"""

from __future__ import annotations

import json
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SKIP = ("build", ".zig-cache", "zig-out", ".git", "single_headers")


def zig_flags() -> list[str]:
    """zig's target, header folders and defines for C++, from the commands zig c++ would run."""
    with tempfile.TemporaryDirectory() as d:
        src = Path(d) / "x.cpp"
        src.write_text("int main() {}\n")
        r = subprocess.run(["zig", "c++", "-std=c++17", "-c", str(src), "-o", str(Path(d) / "x.o"), "-###"],
                           capture_output=True, text=True)
    words: list[str] = []
    for line in (r.stdout + r.stderr).splitlines():
        if '"-cc1"' in line:
            words = [w.strip('"').replace("\\\\", "\\") for w in line.split('" "')]
            break
    if not words:
        print("compile_commands.py: couldn't read zig c++ -###", file=sys.stderr)
        sys.exit(1)
    flags = ["--target=x86_64-unknown-windows-gnu", "-nostdlibinc"]
    for i, w in enumerate(words[:-1]):
        if w in ("-isystem", "-internal-isystem", "-internal-externc-isystem") and not words[i + 1].rstrip("\\/").endswith(("lib\\include", "lib/include")):
            flags += ["-isystem", words[i + 1]]
        elif w == "-D":
            flags.append("-D" + words[i + 1])
    return flags


def apple_clang_flags() -> list[str]:
    """macOS SDK sysroot for Apple clang++."""
    r = subprocess.run(["xcrun", "--show-sdk-path"], capture_output=True, text=True)
    if r.returncode != 0 or not r.stdout.strip():
        return []
    return ["-isysroot", r.stdout.strip()]


def files(pattern: str) -> list[Path]:
    return sorted(p for p in ROOT.glob(pattern) if not any(part in SKIP for part in p.relative_to(ROOT).parts))


def main() -> None:
    if sys.platform == "darwin":
        base = ["clang++", "-std=c++17", "-mcpu=native", *apple_clang_flags(), "-DSTYX_TESTS_FROM_SRC"]
    else:
        base = ["clang++", "-std=c++17", "-march=native", *zig_flags(), "-DSTYX_TESTS_FROM_SRC"]
    entries: list[dict[str, object]] = []

    def add(path: Path, extra: list[str]) -> None:
        entries.append({"directory": str(path.parent), "file": str(path), "arguments": [*base, *extra, str(path)]})

    for p in files("**/*.cpp"):
        add(p, [])
    styx_h = ROOT / "src" / "styx.h"
    for p in files("src/**/*.h") + files("src/**/*.inl"):
        if p == styx_h:
            continue
        level: list[str] = []
        parts = p.relative_to(ROOT).parts
        if "scalar" in parts:
            level = ["-DVECMATH_SCALAR"]
        elif "neon" in parts:
            level = ["-DVECMATH_NEON"]
        elif "sse" in parts and sys.platform != "darwin":
            level = ["-DVECMATH_V2"]
        add(p, ["-x", "c++-header", "-ferror-limit=0", *level, "-DVECMATH_ALIGN_CHECK", "-DSTYX_MEM_CHECK", "-include", str(styx_h)])
    tests = ROOT / "test" / "tests.cpp"
    for p in files("test/**/*.h"):
        if p.name != "catch.hpp":
            add(p, ["-x", "c++-header", "-ferror-limit=0", "-include", str(tests)])
    validations = ROOT / "validations" / "validations.cpp"
    for p in files("validations/**/*.h"):
        add(p, ["-x", "c++-header", "-ferror-limit=0", "-include", str(validations)])

    out = ROOT / "build" / "compile_commands.json"
    out.parent.mkdir(exist_ok=True)
    out.write_text(json.dumps(entries, indent=1), encoding="utf-8")
    print(f"wrote {out.relative_to(ROOT)} ({len(entries)} files)")


if __name__ == "__main__":
    main()
