"""The compilers that build.py drives: each turns the same Settings into its own commands.

    Clang   the clang that zig ships (zig c++), so that zig is all there is to install
    Msvc    cl and link, found with vswhere
    Gcc     g++, on Linux

build.py says what to build (a source, the CPU, the optimize mode, the macros) and never names a
flag; every flag is here. A compiler has:

    name, exe                 its name (-Dcompiler, build/<name>/), and what its programs end in
    split_tests               whether the tests are compiled per layer, or test/tests.cpp whole
    identity()                what decides its output besides the command: its path and version
    levels(cpu)               the styx levels a CPU has, lowest first
    oldest_cpu(level)         the oldest CPU that runs a level
    compile(...), link(...)   the commands
    inputs(obj)               the files that a compile read
    run(command, log)         runs one of them

CPUs go by zig's names for every compiler: native, x86_64, x86_64_v2, sandybridge, x86_64_v3 and
x86_64_v4. Standard library only.
"""

from __future__ import annotations

import atexit
import ctypes
import gzip
import json
import os
import re
import shutil
import subprocess
import sys
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import NoReturn

if sys.platform == "win32":
    import _winapi  # GzipPipe's named pipe

ROOT = Path(__file__).resolve().parent.parent
BUILD = ROOT / "build"

# styx's CPU levels, lowest first, and x86-64's oldest CPU for each. ARM64 has scalar and neon.
LEVELS: list[str] = ["scalar", "v1", "v2", "avx", "v3", "v4"]
ARM64_LEVELS: list[str] = ["neon"]
LEVEL_CPU: dict[str, str] = {"scalar": "x86_64", "v1": "x86_64", "v2": "x86_64_v2", "avx": "sandybridge",
                             "v3": "x86_64_v3", "v4": "x86_64_v4"}


class BuildError(Exception):
    pass


def fail(msg: str) -> NoReturn:
    raise BuildError(msg)


@dataclass(frozen=True)
class Settings:
    """How a source is compiled, in no compiler's words."""
    cpu: str
    mode: str = "fast"               # debug, safe, fast or small
    macros: tuple[str, ...] = ()     # NAME=VALUE
    includes: tuple[str, ...] = ()   # folders
    tests: bool = False              # a test program: warnings are errors where the compiler is strict
    strict: bool = False             # clang: -Wall -Wextra, and warnings are errors
    asan: bool = False
    favor: str = ""                  # MSVC's -favor
    listing: bool = False            # also write the asm, where the compiler can


class Compiler:
    name = ""
    exe = ".exe" if sys.platform == "win32" else ""
    split_tests = False
    env: dict[str, str] | None = None        # what its tools run with
    program_env: dict[str, str] | None = None  # what an ASan program runs with

    def identity(self) -> list[str]:
        raise NotImplementedError

    def levels(self, cpu: str) -> list[str]:
        raise NotImplementedError

    def oldest_cpu(self, level: str) -> str:
        return LEVEL_CPU[level]

    def runs_here(self) -> bool:
        """Whether its programs are for this machine's kind of CPU and system."""
        return True

    def compile(self, source: str, obj: Path, s: Settings) -> list[str]:
        raise NotImplementedError

    def preprocess(self, source: str, s: Settings) -> list[str]:
        """The compile's command, but to write the preprocessed source to stdout."""
        command = self.compile(source, Path("unused"), s)
        return [*command[:command.index("-c")], "-E", source]

    def link(self, objs: list[Path], exe: Path, s: Settings) -> list[str]:
        raise NotImplementedError

    def inputs(self, obj: Path) -> list[str]:
        """The files the compile read, from the makefile rule it wrote (-MD)."""
        text = obj.with_name(obj.name + ".d").read_text(encoding="utf-8", errors="replace")
        rule = text.replace("\\\r\n", " ").replace("\\\n", " ")
        words = re.findall(r"(?:\\[ #]|\S)+", rule.split(": ", 1)[1])
        return [re.sub(r"\\([ #])", r"\1", w).replace("$$", "$") for w in words]

    def outputs(self, exe: Path) -> list[Path]:
        """What a link must leave."""
        return [exe]

    def run(self, command: list[str], log: list[str]) -> None:
        """Runs a compile or link and adds what it printed to log; fails if it fails."""
        r = subprocess.run(command, cwd=ROOT, env=self.env, capture_output=True, text=True, errors="replace")
        log += [l for l in (r.stdout + r.stderr).splitlines() if l.strip()]
        if r.returncode != 0:
            fail(f"{Path(command[0]).stem} failed (exit {r.returncode})")

    def compile_one(self, command: list[str], obj: Path, s: Settings, log: list[str]) -> None:
        self.run(command, log)


def macro_levels(macros: str) -> list[str]:
    """The levels a CPU has, from the macros a gcc-like compiler defines for it (-dM -E)."""
    has = set(re.findall(r"#define __(\w+?)__ ", macros)) | set(re.findall(r"#define __(ARM_NEON) ", macros))
    levels = ["scalar"]
    if "aarch64" in has:
        return levels + (["neon"] if "ARM_NEON" in has else [])
    for level, need in (("v1", "SSE2"), ("v2", "SSE4_2 SSSE3"), ("avx", "AVX"), ("v3", "AVX2 FMA"),
                        ("v4", "AVX512F AVX512BW AVX512CD AVX512DQ AVX512VL")):
        if not set(need.split()) <= has:
            break
        levels.append(level)
    return levels


# --- clang ----------------------------------------------------------------------------------------

class Clang(Compiler):
    """zig c++: clang with libc++, the undefined-behaviour checks' runtime and every target's
    headers. zig build isn't used.

    The flags are what zig build passed for the same mode, so the machine code is the same as it
    made (checked 2026-12-27 on the benchmarks, an exploration and the tests).

    zig c++ keeps a copy of every object in its local cache and never deletes one, so each run of
    build.py gives it a folder of its own and deletes that at the end; what is up to date is
    build.py's to know. zig's global cache, in its usual place, holds the C++ library built for each
    target and CPU, and grows only with those."""

    name = "clang"
    split_tests = True

    MODES = {
        "debug": ["-O0", "-fstack-protector-strong"],  # zig c++ adds -fsanitize=undefined at -O0
        "safe": ["-O2", "-D_FORTIFY_SOURCE=2", "-fstack-protector-strong", "-fsanitize=undefined",
                 "-fsanitize-trap=undefined"],
        "fast": ["-O2", "-DNDEBUG", "-fno-stack-protector", "-fno-sanitize=undefined"],
        "small": ["-Os", "-DNDEBUG", "-fno-stack-protector", "-fno-sanitize=undefined"],
    }
    # The levels' oldest CPUs without two of their tuning flags, which are wrong on the CPUs that run
    # these levels today: slow_unaligned_mem_32 (x86_64_v2, sandybridge) splits every unaligned
    # 32-byte access in two, and fast_variable_crosslane_shuffle (x86_64_v3, v4) takes vpermps for
    # cheap (Zen 5 chains, v3 float FEM tetrahedron 16.6 against 9.6 ns, avx double kernels 5%
    # slower). Clang takes its tuning from the CPU's feature list, and zig reads -mtune as the CPU.
    TUNED = {
        "x86_64_v2": "x86_64_v2-slow_unaligned_mem_32",
        "sandybridge": "sandybridge-slow_unaligned_mem_32",
        "x86_64_v3": "x86_64_v3-fast_variable_crosslane_shuffle",
        "x86_64_v4": "x86_64_v4-fast_variable_crosslane_shuffle",
    }

    def __init__(self, target: str | None = None) -> None:
        zig = shutil.which("zig")
        if zig is None:
            fail("zig not found: install zig 0.17.1 (https://ziglang.org/download/) and put it on PATH")
        self.zig = zig
        self.target = ["-target", target] if target else []
        if target:
            self.exe = ".exe" if "windows" in target else ""
        self.cache = BUILD / self.name / f"zig-cache-{os.getpid()}"
        for old in self.cache.parent.glob("zig-cache-*"):  # a run that was killed left it
            if time.time() - old.stat().st_mtime > 24 * 3600:
                shutil.rmtree(old, ignore_errors=True)
        atexit.register(shutil.rmtree, self.cache, ignore_errors=True)
        self.env = os.environ | {"ZIG_LOCAL_CACHE_DIR": str(self.cache)}
        self.macros: dict[str, str] = {}

    def identity(self) -> list[str]:
        r = subprocess.run([self.zig, "version"], capture_output=True, text=True)
        return [self.zig, r.stdout.strip()]

    def cpu_macros(self, cpu: str) -> str:
        if cpu not in self.macros:
            r = subprocess.run([self.zig, "c++", *self.target, *self.cpu(cpu), "-dM", "-E", "-x", "c++", "-"],
                               input="", env=self.env, capture_output=True, text=True)
            if r.returncode != 0:
                fail(f"zig knows no CPU {cpu} for this target:\n{r.stderr.strip()[:400]}")
            self.macros[cpu] = r.stdout
        return self.macros[cpu]

    def levels(self, cpu: str) -> list[str]:
        return macro_levels(self.cpu_macros(cpu))

    def oldest_cpu(self, level: str) -> str:
        # every ARM64 CPU has NEON
        return "baseline" if "__aarch64__" in self.cpu_macros("baseline") else LEVEL_CPU[level]

    def runs_here(self) -> bool:
        if not self.target:
            return True
        arch, system = (self.target[1].split("-") + [""])[:2]
        here = {"win32": "windows", "linux": "linux", "darwin": "macos"}.get(sys.platform, "")
        machine = "aarch64" if os.environ.get("PROCESSOR_ARCHITECTURE", "") == "ARM64" else "x86_64"
        return arch in (machine, "native") and system in (here, "native", "")

    def cpu(self, cpu: str) -> list[str]:
        return [f"-mcpu={self.TUNED.get(cpu, cpu)}"]

    def flags(self, s: Settings) -> list[str]:
        if s.asan:
            fail("-Dasan: zig ships no ASan runtime; use -Dcompiler=msvc or gcc")
        return ["-std=c++17", "-g", "-fno-omit-frame-pointer", *self.MODES[s.mode], *self.target, *self.cpu(s.cpu)]

    def compile(self, source: str, obj: Path, s: Settings) -> list[str]:
        # as Gcc.compile's
        linux = "__linux__" in self.cpu_macros(s.cpu)
        tests = ["-DCATCH_CONFIG_NO_POSIX_SIGNALS"] if s.tests and linux else []
        strict = ["-Wall", "-Wextra", "-Werror"] if s.strict else []
        return [self.zig, "c++", *self.flags(s), *strict, *tests, *(f"-D{m}" for m in s.macros), *(f"-I{i}" for i in s.includes),
                "-c", source, "-o", str(obj), "-MD", "-MF", f"{obj}.d"]

    def link(self, objs: list[Path], exe: Path, s: Settings) -> list[str]:
        # the flags again: they decide how zig builds the C++ library
        return [self.zig, "c++", *self.flags(s), *map(str, objs), "-o", str(exe)]

    def outputs(self, exe: Path) -> list[Path]:
        return [exe, exe.with_suffix(".pdb")] if exe.suffix == ".exe" else [exe]


# --- gcc ------------------------------------------------------------------------------------------

class Gcc(Compiler):
    """g++ on Linux, with the clang build's settings: frame pointers kept, no stack protector in
    release. -ffp-contract=off is what the library needs with gcc (see tools/linux/gcc-tests.sh)."""

    name = "gcc"
    MODES = {
        "debug": ["-O0"],
        "safe": ["-O2", "-fstack-protector-strong", "-fsanitize=undefined"],
        "fast": ["-O2", "-DNDEBUG", "-fno-stack-protector"],
        "small": ["-Os", "-DNDEBUG", "-fno-stack-protector"],
    }
    # sandybridge splits unaligned 32-byte accesses in two, as clang's (Clang.TUNED)
    MARCH = {"native": ["-march=native"], "x86_64": ["-march=x86-64"], "x86_64_v2": ["-march=x86-64-v2"],
             "sandybridge": ["-march=sandybridge", "-mtune=generic"], "x86_64_v3": ["-march=x86-64-v3"],
             "x86_64_v4": ["-march=x86-64-v4"]}

    def __init__(self) -> None:
        gxx = shutil.which("g++")
        if gxx is None:
            fail("g++ not found (from Windows: tools/linux/gcc.py runs it in Docker)")
        self.gxx = gxx

    def identity(self) -> list[str]:
        r = subprocess.run([self.gxx, "-dumpfullversion"], capture_output=True, text=True)
        return [self.gxx, r.stdout.strip()]

    def march(self, cpu: str) -> list[str]:
        if cpu not in self.MARCH:
            fail(f"unknown CPU for gcc: {cpu} (use {', '.join(self.MARCH)})")
        return self.MARCH[cpu]

    def levels(self, cpu: str) -> list[str]:
        r = subprocess.run([self.gxx, *self.march(cpu), "-dM", "-E", "-x", "c++", "-"], input="",
                           capture_output=True, text=True)
        return macro_levels(r.stdout)

    def flags(self, s: Settings) -> list[str]:
        return ["-std=c++17", "-g", "-fno-omit-frame-pointer", "-ffp-contract=off", "-pthread",
                *self.MODES[s.mode], *(["-fsanitize=address"] if s.asan else []), *self.march(s.cpu)]

    def compile(self, source: str, obj: Path, s: Settings) -> list[str]:
        # Catch sizes its signal stack at compile time, which newer glibcs don't allow
        tests = ["-DCATCH_CONFIG_NO_POSIX_SIGNALS"] if s.tests else []
        return [self.gxx, *self.flags(s), *tests, *(f"-D{m}" for m in s.macros), *(f"-I{i}" for i in s.includes),
                "-c", source, "-o", str(obj), "-MD", "-MF", f"{obj}.d"]

    def link(self, objs: list[Path], exe: Path, s: Settings) -> list[str]:
        return [self.gxx, *self.flags(s), *map(str, objs), "-o", str(exe)]


# --- MSVC -----------------------------------------------------------------------------------------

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
    cache = BUILD / "msvc" / "vcvars.json"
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
    cache.parent.mkdir(parents=True, exist_ok=True)
    cache.write_text(json.dumps({"vcvarsall": str(vcvars), "mtime": vcvars.stat().st_mtime, "env": env}), encoding="utf-8")
    return env


class Msvc(Compiler):
    """cl and link for x64. MSVC is found with vswhere, or the VCVARSALL environment variable."""

    name = "msvc"
    exe = ".exe"
    ARCH: dict[str, str | None] = {"baseline": None, "x86_64": None, "x86_64_v2": None, "sandybridge": "AVX",
                                   "x86_64_v3": "AVX2", "x86_64_v4": "AVX512"}
    COMMON = ["-nologo", "-std:c++17", "-fp:precise", "-W4", "-wd4201", "-wd4100", "-wd4189", "-wd4505", "-FC", "-Z7",
              "-EHsc", "-bigobj"]
    DEBUG = ["-Od", "-Oi", "-MTd"]
    # -GS-: no stack cookies (MSVC's default /GS checks every function with an array on the stack), as
    # the others compile without a stack protector, so the benchmarks compare like for like. The debug
    # builds keep them.
    RELEASE = ["-O2", "-MT", "-Zo", "-DNDEBUG", "-GS-"]
    TESTS = ["-Gv", "-GR-", "-wd4702", "-DFREEGLUT_LIB_PRAGMAS=0", "-D_WIN32=1"]
    LINK = ["-nologo", "/DEBUG", "-opt:ref", "kernel32.lib", "-ignore:4099"]

    def __init__(self) -> None:
        if sys.platform != "win32":
            fail("-Dcompiler=msvc: Windows only")
        self.env = msvc_env()
        self.program_env = self.env
        path = next((v for k, v in self.env.items() if k.upper() == "PATH"), "")
        self.tools: dict[str, str] = {}
        for tool in ("cl", "link"):
            found = shutil.which(tool, path=path)
            if not found:
                fail(f"{tool}.exe not found in the vcvarsall environment (delete build/msvc/vcvars.json and retry)")
            self.tools[tool] = found

    def identity(self) -> list[str]:
        return list(self.tools.values())  # their paths name the version

    def host_levels(self) -> list[str]:
        """The levels this machine runs, from Windows' processor feature flags."""
        k32 = ctypes.windll.kernel32

        def has(*features: int) -> bool:
            return all(k32.IsProcessorFeaturePresent(f) for f in features)

        levels = ["scalar", "v1"]
        # PF_SSSE3 36, PF_SSE4_1 37, PF_SSE4_2 38, PF_AVX 39, PF_AVX2 40, PF_AVX512F 41
        for level, need in (("v2", (36, 37, 38)), ("avx", (39,)), ("v3", (40,)), ("v4", (41,))):
            if not has(*need):
                break
            levels.append(level)
        return levels

    def levels(self, cpu: str) -> list[str]:
        if cpu == "native":
            return self.host_levels()
        if cpu not in self.ARCH:
            fail(f"unknown CPU for MSVC: {cpu} (use native, {', '.join(self.ARCH)})")
        top = max((l for l in LEVELS if LEVEL_CPU[l] == cpu), key=LEVELS.index, default="v1")
        return LEVELS[: LEVELS.index(top) + 1]

    def arch(self, cpu: str) -> list[str]:
        arch = self.ARCH[LEVEL_CPU[self.levels(cpu)[-1]]]
        return [f"-arch:{arch}"] if arch else []

    def whole_program(self, s: Settings) -> bool:
        return s.tests and s.mode != "debug"

    def compile(self, source: str, obj: Path, s: Settings) -> list[str]:
        debug = s.mode == "debug"
        flags = self.COMMON + (self.DEBUG if debug else self.RELEASE)
        if s.tests:
            flags = flags + self.TESTS + (["-WX"] if debug else ["-GL"])
        if s.asan:
            flags = flags + ["-fsanitize=address"]
        if s.favor and s.favor != "blend":
            flags = flags + [f"-favor:{s.favor}"]
        return [self.tools["cl"], *flags, *self.arch(s.cpu), *(f"-D{m}" for m in s.macros), *(f"-I{i}" for i in s.includes),
                "/c", str(ROOT / source), f"-Fo:{obj}", "/sourceDependencies", f"{obj}.d.json"]

    def preprocess(self, source: str, s: Settings) -> list[str]:
        command = self.compile(source, Path("unused"), s)
        return [*command[:command.index("/c")], "/E", str(ROOT / source)]

    def link(self, objs: list[Path], exe: Path, s: Settings) -> list[str]:
        more = [] if s.mode == "debug" else ["/LTCG", "-incremental:no"] if self.whole_program(s) else ["-incremental:no"]
        return [self.tools["link"], *map(str, objs), f"/OUT:{exe}", f"-PDB:{exe.with_suffix('.pdb')}", *self.LINK, *more]

    def inputs(self, obj: Path) -> list[str]:
        data = json.loads(obj.with_name(obj.name + ".d.json").read_text(encoding="utf-8"))["Data"]
        return [data["Source"], *data["Includes"]]

    def outputs(self, exe: Path) -> list[Path]:
        return [exe, exe.with_suffix(".pdb")]

    def compile_one(self, command: list[str], obj: Path, s: Settings, log: list[str]) -> None:
        listing = obj.with_suffix(".asm.gz")
        said: list[str] = []
        try:
            if s.listing:
                with GzipPipe(listing) as pipe:
                    self.run(command + ["-FAs", f"-Fa{pipe.name}"], said)
            else:
                listing.unlink(missing_ok=True)  # an earlier build's, no longer this program's
                self.run(command, said)
        finally:
            log += [l for l in said if not l.strip().endswith(".cpp")]  # cl's echo of the source name


class GzipPipe:
    """A named pipe that gzips what is written to it into a file, so cl's asm listing (-Fa<pipe>)
    goes to <name>.asm.gz without the plain listing touching the disk. cl opens the listing twice
    (first without writing), so INSTANCES pipe instances wait for it from the start, each on its
    own thread: an instance created only after the first connection can come too late when many
    builds run at once (cl then fails with C1083). Only one connection may write. Use as a
    context manager around the cl run."""

    INSTANCES = 4

    def __init__(self, path: Path) -> None:
        self.path = path
        # cl adds .asm to a listing name without an extension.
        self.name = f"\\\\.\\pipe\\styx-{os.getpid()}-{path.name}"
        self.lock = threading.Lock()
        self.writers: set[int] = set()  # the connections that wrote, to catch interleaved writes
        self.error: str | None = None
        self.done = False

    def __enter__(self) -> "GzipPipe":
        self.gz = gzip.open(self.path, "wb", compresslevel=6)
        # PIPE_ACCESS_INBOUND 1, PIPE_TYPE_BYTE | PIPE_WAIT 0, PIPE_UNLIMITED_INSTANCES 255
        handles = [_winapi.CreateNamedPipe(self.name, 1, 0, 255, 0, 1 << 20, 0, _winapi.NULL)
                   for _ in range(self.INSTANCES)]
        self.threads = [threading.Thread(target=self.serve, args=(h, i), daemon=True) for i, h in enumerate(handles)]
        for t in self.threads:
            t.start()
        return self

    def serve(self, h: int, i: int) -> None:
        """Waits for a connection on instance i and copies what it writes into the file."""
        try:
            try:
                _winapi.ConnectNamedPipe(h)
            except OSError:
                pass  # the client connected before ConnectNamedPipe (ERROR_PIPE_CONNECTED)
            while not self.done:
                try:
                    data, _ = _winapi.ReadFile(h, 1 << 20)
                except BrokenPipeError:
                    return
                if not data:
                    return
                with self.lock:
                    self.writers.add(i)
                    if len(self.writers) > 1:
                        self.error = "cl wrote the listing through two connections"
                        return
                    self.gz.write(data)
        finally:
            _winapi.CloseHandle(h)

    def __exit__(self, *exc: object) -> None:
        # Wake the instances cl didn't use with connections of our own, then finish.
        self.done = True
        while any(t.is_alive() for t in self.threads):
            try:
                open(self.name, "wb").close()
            except OSError:
                pass  # every waiting instance is taken
            for t in self.threads:
                t.join(0.01)
        self.gz.close()
        if self.error and exc[0] is None:
            fail(f"{self.path.name}: {self.error}")


def make(name: str, target: str | None = None) -> Compiler:
    """The compiler of that name. target: clang's, when not this machine."""
    if name == "clang":
        return Clang(target)
    return Msvc() if name == "msvc" else Gcc()
