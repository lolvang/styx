"""MSVC build for styx, with the same steps and options as build.zig (zig build).

    python build.py [steps...] [options...]      (or build_msvc.bat [steps...] [options...])

Steps: `python build.py -l` lists them. With no step, the test program is built but not run.
Options are build.zig's, in zig's syntax: -Dname=value, a bare -Dname for a true bool, and
--release[=mode]. `python build.py -h` lists them.

MSVC is found with vswhere (or the VCVARSALL environment variable naming vcvarsall.bat); its
environment is read once and kept in build/msvc/vcvars.json. Output goes to build/msvc/<step>/.
Standard library only.
"""

import ctypes
import io
import json
import os
import shutil
import subprocess
import sys
from collections.abc import Callable
from pathlib import Path
from typing import NoReturn

from tools import single_header

# The parsed options: -Dname values (str, or bool for bool options), plus "help" and "list".
Options = dict[str, str | bool]

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "build" / "msvc"

LEVELS: list[str] = ["scalar", "v1", "v2", "avx", "v3", "v4"]
OPTIMIZE_MODES: list[str] = ["debug", "safe", "fast", "small"]

# The project's options, as build.zig declares them: name -> (kind, help). kind is "bool",
# "string" or a list of the allowed values.
OPTIONS: dict[str, tuple[str | list[str], str]] = {
    "level": (LEVELS, "CPU level: scalar, v1, v2, avx, v3 or v4 (default v3)"),
    "fast-trig": ("bool", "Fast trigonometry (VECMATH_FAST_TRIG) instead of quality (default: on with -Dfast-simd, else off)"),
    "fast-norm": ("bool", "Fast float norm (VECMATH_FAST_NORM) instead of exact (default: on with -Dfast-simd, else off)"),
    "single-header": ("bool", "Regenerate single_headers/styx.h from src/ with quom before building the tests (default true; needs Python and quom)"),
    "fast-simd": ("bool", "Fastest SIMD algorithm per operation, not bit-identical between levels (VECMATH_FAST_SIMD; default false)"),
    "optimize": (OPTIMIZE_MODES, "Prioritize performance, safety, or binary size (default: debug; benchmarks and explorations: fast)"),
    "cpu": ("string", "Target CPU: native or a zig CPU name (x86_64, x86_64_v2, sandybridge, x86_64_v3, x86_64_v4); MSVC maps it to an -arch switch (default: none)"),
    "bench-cpu": ("string", "bench-simd-paths and bench-mixed: CPU for every SIMD level's build, e.g. native (default: each level's oldest CPU)"),
    "bench-scalar-cpu": ("string", "bench-simd-paths and bench-mixed: CPU for the scalar builds (default: the CPU of the level they are compared with)"),
}

# Each level's oldest CPU (zig's name) and the MSVC -arch switch for a zig CPU name.
LEVEL_CPU: dict[str, str] = {"scalar": "x86_64", "v1": "x86_64", "v2": "x86_64_v2", "avx": "sandybridge", "v3": "x86_64_v3", "v4": "x86_64_v4"}
CPU_ARCH: dict[str, str | None] = {"baseline": None, "x86_64": None, "x86_64_v2": None, "sandybridge": "AVX", "x86_64_v3": "AVX2", "x86_64_v4": "AVX512"}

# Compiler flags. COMMON for every program; per optimize mode the rest.
COMMON: list[str] = ["-nologo", "-std:c++17", "-fp:precise", "-W4", "-wd4201", "-wd4100", "-wd4189", "-wd4505", "-FC", "-Z7"]
DEBUG: list[str] = ["-Od", "-Oi", "-MTd"]
RELEASE: list[str] = ["-O2", "-MT", "-Zo", "-DNDEBUG"]
# The tests: as build_debug.bat / build_release.bat.
TEST_COMMON: list[str] = ["-Gv", "-GR-", "-EHsc", "-wd4702", "-DFREEGLUT_LIB_PRAGMAS=0", "-D_WIN32=1"]
TEST_DEBUG: list[str] = ["-WX"]
TEST_RELEASE: list[str] = ["-GL"]
LINK_COMMON: list[str] = ["-nologo", "/DEBUG", "-opt:ref", "kernel32.lib", "-ignore:4099"]
LINK_RELEASE: list[str] = ["/LTCG", "-incremental:no"]


class BuildError(Exception):
    pass


def fail(msg: str) -> NoReturn:
    raise BuildError(msg)


# --- command line -------------------------------------------------------------------------------

def parse_args(argv: list[str]) -> tuple[list[str], Options]:
    """Steps and options from the command line, in zig build's syntax."""
    steps: list[str] = []
    opts: Options = {}
    release: str | None = None
    for a in argv:
        if a in ("-h", "--help"):
            opts["help"] = True
        elif a in ("-l", "--list-steps"):
            opts["list"] = True
        elif a == "--release" or a.startswith("--release="):
            release = a.partition("=")[2] or "any"
        elif a.startswith("-D"):
            name, eq, value = a[2:].partition("=")
            if name not in OPTIONS:
                fail(f"invalid option: -D{name}" + (" (zig only)" if name in ("target", "dynamic-linker") else ""))
            kind = OPTIONS[name][0]
            if kind == "bool":
                if not eq:
                    value = "true"
                if value not in ("true", "false"):
                    fail(f"expected -D{name} to be a boolean; received: {value}")
                opts[name] = value == "true"
            elif not eq:
                fail(f"expected -D{name} to have a value: -D{name}=<value>")
            elif isinstance(kind, list) and value not in kind:
                fail(f"expected -D{name} to be one of {', '.join(kind)}; received: {value}")
            else:
                opts[name] = value
        elif a.startswith("-"):
            fail(f"unrecognized argument: {a}")
        else:
            steps.append(a)
    if release is not None:
        if release == "any":
            fail("the project does not declare a preferred optimization mode. choose: --release=fast, --release=safe, or --release=small")
        if release not in OPTIMIZE_MODES[1:]:
            fail(f"invalid --release mode: {release}")
        if "optimize" in opts:
            fail("--release and -Doptimize both given")
        opts["optimize"] = release
    return steps, opts


def print_help() -> None:
    print("usage: python build.py [steps...] [options...]\n")
    print("Steps:")
    print_steps()
    print("\nOptions (the same as zig build's):")
    print("  --release[=mode]             Request release mode: fast, safe or small")
    for name, (kind, text) in OPTIONS.items():
        shape = f"-D{name}" + ("=[bool]" if kind == "bool" else "=[enum]" if isinstance(kind, list) else "=[string]")
        print(f"  {shape:<28} {text}")
        if isinstance(kind, list):
            print(f"  {'':<28}   Supported values: {', '.join(kind)}")


def print_steps() -> None:
    for name, (_, text) in STEPS.items():
        print(f"  {name:<28} {text}")


# --- MSVC ---------------------------------------------------------------------------------------

def find_vcvarsall() -> Path:
    env = os.environ.get("VCVARSALL")
    if env:
        if not Path(env).is_file():
            fail(f"VCVARSALL is set to {env}, which doesn't exist")
        return Path(env)
    pf86 = os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)")
    vswhere = Path(pf86) / "Microsoft Visual Studio" / "Installer" / "vswhere.exe"
    if not vswhere.is_file():
        fail("vswhere.exe not found: install Visual Studio (or the Build Tools) with the C++ workload, or set VCVARSALL")
    r = subprocess.run([str(vswhere), "-latest", "-products", "*", "-requires", "Microsoft.VisualStudio.Component.VC.Tools.x86.x64",
                        "-property", "installationPath"], capture_output=True, text=True)
    path = r.stdout.strip().splitlines()[0] if r.stdout.strip() else ""
    vcvars = Path(path) / "VC" / "Auxiliary" / "Build" / "vcvarsall.bat"
    if not path or not vcvars.is_file():
        fail("No Visual Studio with the C++ x64 tools found (vswhere); install the C++ workload, or set VCVARSALL")
    return vcvars


def msvc_env() -> dict[str, str]:
    """The environment vcvarsall.bat x64 sets up, read once and kept in build/msvc/vcvars.json."""
    vcvars = find_vcvarsall()
    cache = OUT / "vcvars.json"
    if cache.is_file():
        try:
            data = json.loads(cache.read_text(encoding="utf-8"))
            if data.get("vcvarsall") == str(vcvars) and data.get("mtime") == vcvars.stat().st_mtime:
                cached: dict[str, str] = data["env"]
                return cached
        except (ValueError, KeyError):
            pass
    r = subprocess.run(f'cmd /d /c "call "{vcvars}" x64 >nul && set"', capture_output=True, text=True, shell=False)
    if r.returncode != 0:
        fail(f"{vcvars} x64 failed:\n{r.stdout}{r.stderr}")
    env: dict[str, str] = {}
    for line in r.stdout.splitlines():
        name, eq, value = line.partition("=")
        if eq and name:
            env[name] = value
    env["VSCMD_SKIP_SENDTELEMETRY"] = "1"
    OUT.mkdir(parents=True, exist_ok=True)
    cache.write_text(json.dumps({"vcvarsall": str(vcvars), "mtime": vcvars.stat().st_mtime, "env": env}), encoding="utf-8")
    return env


class Msvc:
    def __init__(self) -> None:
        self.env: dict[str, str] = msvc_env()
        path = next((v for k, v in self.env.items() if k.upper() == "PATH"), "")
        self.tools: dict[str, str] = {}
        for tool in ("cl", "link"):
            found = shutil.which(tool, path=path)
            if not found:
                fail(f"{tool}.exe not found in the vcvarsall environment (delete build/msvc/vcvars.json and retry)")
            self.tools[tool] = found

    def run(self, cmd: list[str], cwd: Path) -> None:
        """Runs a tool from the MSVC environment; fails with its output if it fails."""
        cmd = [self.tools.get(cmd[0], cmd[0])] + cmd[1:]
        r = subprocess.run(cmd, cwd=cwd, env=self.env, capture_output=True, text=True, errors="replace")
        out = (r.stdout + r.stderr).strip()
        # cl prints the source file's name on success; show anything else (warnings, errors).
        lines = [l for l in out.splitlines() if l.strip() and not l.strip().endswith((".cpp", ".c"))]
        if lines:
            print("\n".join(lines))
        if r.returncode != 0:
            fail(f"{Path(cmd[0]).name} failed (exit {r.returncode})")


# --- CPUs and levels ----------------------------------------------------------------------------

def host_levels() -> list[str]:
    """The levels this machine runs, from Windows' processor feature flags."""
    if sys.platform != "win32":
        fail("build.py runs on Windows only")
    k32 = ctypes.windll.kernel32

    def has(feature: int) -> bool:
        return bool(k32.IsProcessorFeaturePresent(feature))

    # PF_SSE3 13, PF_SSSE3 36, PF_SSE4_1 37, PF_SSE4_2 38, PF_AVX 39, PF_AVX2 40, PF_AVX512F 41
    levels = ["scalar", "v1"]
    if has(36) and has(37) and has(38):
        levels.append("v2")
        if has(39):
            levels.append("avx")
            if has(40):
                levels.append("v3")
                if has(41):
                    levels.append("v4")
    return levels


def arch_flags(cpu: str | None) -> list[str]:
    """The -arch switch for a zig CPU name (native: this machine's highest level)."""
    if cpu is None:
        return []
    if cpu == "native":
        cpu = LEVEL_CPU[host_levels()[-1]]
    if cpu not in CPU_ARCH:
        fail(f"unknown CPU for MSVC: {cpu} (use native, {', '.join(CPU_ARCH)})")
    arch = CPU_ARCH[cpu]
    return [f"-arch:{arch}"] if arch else []


def vecmath_macros(opts: Options, level: str) -> list[str]:
    """-D switches for the level and the fast options, as build.zig adds them."""
    macros = [f"-DVECMATH_{level.upper()}"]
    for name, macro in (("fast-trig", "VECMATH_FAST_TRIG"), ("fast-norm", "VECMATH_FAST_NORM")):
        if name in opts:
            macros.append(f"-D{macro}={1 if opts[name] else 0}")
    if opts.get("fast-simd"):
        macros.append("-DVECMATH_FAST_SIMD=1")
    return macros


def optimize_of(opts: Options, default: str) -> str:
    mode = opt_str(opts, "optimize") or default
    if mode in ("safe", "small"):
        print(f"note: MSVC has no {mode} mode; building with the release flags", file=sys.stderr)
    return mode


def opt_str(opts: Options, name: str) -> str | None:
    """A string option's value, or None when not given."""
    value = opts.get(name)
    if isinstance(value, bool):
        fail(f"-D{name} is a bool option")
    return value


# --- steps --------------------------------------------------------------------------------------

_single_header_done = False


def update_single_header(opts: Options) -> None:
    """Regenerates single_headers/styx.h from src/ (tools/single_header.py) unless
    -Dsingle-header=false; once per run of build.py."""
    global _single_header_done
    if _single_header_done or opts.get("single-header", True) is False:
        return
    _single_header_done = True
    try:
        if single_header.write(single_header.OUTPUT):
            print("single_headers/styx.h: regenerated from src/")
    except single_header.SingleHeaderError as e:
        fail(f"{e} (or build with -Dsingle-header=false)")


def build_test(msvc: Msvc, opts: Options, name: str, level: str, run: bool, cpu: str | None = None) -> None:
    """Builds test/tests.cpp for the level into build/msvc/<name>/<name>.exe, and runs it.
    cpu: the CPU to build for (default -Dcpu)."""
    update_single_header(opts)
    debug = optimize_of(opts, "debug") == "debug"
    out = OUT / name
    out.mkdir(parents=True, exist_ok=True)
    cl = (["cl"] + COMMON + (DEBUG if debug else RELEASE) + TEST_COMMON + (TEST_DEBUG if debug else TEST_RELEASE)
          + arch_flags(cpu or opt_str(opts, "cpu")) + vecmath_macros(opts, level) + ["/c", str(ROOT / "test" / "tests.cpp"), f"-Fo:{name}.obj"])
    print(f"{name}: building ({'debug' if debug else 'release'}, level {level}{f', {cpu}' if cpu else ''})")
    msvc.run(cl, out)
    link = ["link", f"{name}.obj", f"/OUT:{name}.exe", f"-PDB:{name}.pdb"] + LINK_COMMON + ([] if debug else LINK_RELEASE)
    msvc.run(link, out)
    if run:
        print(f"{name}: running")
        r = subprocess.run([str(out / f"{name}.exe")], cwd=out)
        if r.returncode != 0:
            fail(f"{name}: tests failed (exit {r.returncode})")


def step_install(msvc: Msvc, opts: Options) -> None:
    build_test(msvc, opts, "test", opt_str(opts, "level") or "v3", run=False)


def step_test(msvc: Msvc, opts: Options) -> None:
    build_test(msvc, opts, "test", opt_str(opts, "level") or "v3", run=True)


def run_all(msvc: Msvc, opts: Options, builds: list[tuple[str, str, str | None]]) -> None:
    """Builds and runs every (name, level, cpu) test program, going on after a failure as zig
    does, and fails at the end if any did."""
    failed = []
    for name, level, cpu in builds:
        try:
            build_test(msvc, opts, name, level, run=True, cpu=cpu)
        except BuildError as e:
            print(f"error: {e}", file=sys.stderr)
            failed.append(name)
    if failed:
        fail(f"failed: {', '.join(failed)}")


def target_levels(cpu: str | None) -> list[str]:
    """The levels the target CPU has: this machine's, or those of -Dcpu (a zig CPU name)."""
    if cpu is None or cpu == "native":
        return host_levels()
    top = max((l for l in LEVELS if LEVEL_CPU[l] == cpu), key=LEVELS.index, default=None)
    if top is None:
        if cpu not in CPU_ARCH:
            fail(f"unknown CPU for MSVC: {cpu} (use native, {', '.join(CPU_ARCH)})")
        top = "v1"
    return LEVELS[: LEVELS.index(top) + 1]


def step_test_all(msvc: Msvc, opts: Options) -> None:
    levels = target_levels(opt_str(opts, "cpu"))
    run_all(msvc, opts, [(f"test-{l}", l, None) for l in levels])


def step_test_min_cpu(msvc: Msvc, opts: Options) -> None:
    run_all(msvc, opts, [(f"test-min-{l}", l, LEVEL_CPU[l]) for l in LEVELS])


STEPS: dict[str, tuple[Callable[[Msvc, Options], None], str]] = {
    "install": (step_install, "Build the test program (default step)"),
    "test": (step_test, "Build and run the Catch tests"),
    "test-all": (step_test_all, "Build and run the tests for every CPU level the target CPU has"),
    "test-min-cpu": (step_test_min_cpu, "Build and run the tests for every CPU level, each built for the oldest CPU it runs on"),
}


def main(argv: list[str]) -> int:
    # Keep our lines in order with the output of the programs we run.
    if isinstance(sys.stdout, io.TextIOWrapper):
        sys.stdout.reconfigure(line_buffering=True)
    try:
        steps, opts = parse_args(argv)
        if opts.pop("help", False):
            print_help()
            return 0
        if opts.pop("list", False):
            print_steps()
            return 0
        for s in steps:
            if s not in STEPS:
                fail(f"no such step: {s} (python build.py -l lists them)")
        msvc = Msvc()
        for s in steps or ["install"]:
            STEPS[s][0](msvc, opts)
        return 0
    except BuildError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
