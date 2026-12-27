"""MSVC build for styx, with the same steps and options as build.zig (zig build).

    python msvc.py [steps...] [options...]      (or build_msvc.bat [steps...] [options...])

Steps: `python msvc.py -l` lists them. With no step, the test program is built but not run.
Options are build.zig's, in zig's syntax: -Dname=value, a bare -Dname for a true bool, and
--release[=mode]. `python msvc.py -h` lists them.

MSVC is found with vswhere (or the VCVARSALL environment variable naming vcvarsall.bat); its
environment is read once and kept in build/msvc/vcvars.json. Output goes to build/msvc/<step>/.
Standard library only.
"""

import concurrent.futures
import ctypes
import gzip
import io
import json
import re
import os
import shutil
import subprocess
import sys
import threading
from collections.abc import Callable
from pathlib import Path
from typing import NoReturn

if sys.platform == "win32":
    import _winapi  # GzipPipe's named pipe; Linux imports msvc.py only for programs.json (tools/kit)

from tools import single_header

# The parsed options: -Dname values (str, or bool for bool options), plus "help", "list-steps"
# (-l) and "args" (the words after a named step).
Options = dict[str, str | bool]

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "build" / "msvc"

LEVELS: list[str] = ["scalar", "v1", "v2", "avx", "v3", "v4"]
# ARM64's levels in programs.json, which only zig.py and macos.py build: MSVC builds for x64.
ARM64_LEVELS: list[str] = ["neon"]
OPTIMIZE_MODES: list[str] = ["debug", "safe", "fast", "small"]

# The options both tools take, filled from programs.json by load_spec(): name -> (kind, help).
# kind is "bool", "string" or a list of the allowed values; help ends with the default.
OPTIONS: dict[str, tuple[str | list[str], str]] = {}

# Each level's oldest CPU (zig's name) and the MSVC -arch switch for a zig CPU name.
LEVEL_CPU: dict[str, str] = {"scalar": "x86_64", "v1": "x86_64", "v2": "x86_64_v2", "avx": "sandybridge", "v3": "x86_64_v3", "v4": "x86_64_v4"}
CPU_ARCH: dict[str, str | None] = {"baseline": None, "x86_64": None, "x86_64_v2": None, "sandybridge": "AVX", "x86_64_v3": "AVX2", "x86_64_v4": "AVX512"}

# Compiler flags. COMMON for every program; per optimize mode the rest.
COMMON: list[str] = ["-nologo", "-std:c++17", "-fp:precise", "-W4", "-wd4201", "-wd4100", "-wd4189", "-wd4505", "-FC", "-Z7"]
DEBUG: list[str] = ["-Od", "-Oi", "-MTd"]
# -GS-: no stack cookies (MSVC's default /GS checks every function with an array on the stack), as
# the zig and gcc builds compile without a stack protector, so the benchmarks compare like for like.
# The debug builds keep them.
RELEASE: list[str] = ["-O2", "-MT", "-Zo", "-DNDEBUG", "-GS-"]
# The tests' own flags, on top of COMMON and DEBUG / RELEASE. -bigobj: the one test file has more
# sections than a plain object file allows once ASan instruments it (as the benchmarks).
TEST_COMMON: list[str] = ["-Gv", "-GR-", "-EHsc", "-bigobj", "-wd4702", "-DFREEGLUT_LIB_PRAGMAS=0", "-D_WIN32=1"]
TEST_DEBUG: list[str] = ["-WX"]
TEST_RELEASE: list[str] = ["-GL"]
LINK_COMMON: list[str] = ["-nologo", "/DEBUG", "-opt:ref", "kernel32.lib", "-ignore:4099"]
LINK_RELEASE: list[str] = ["/LTCG", "-incremental:no"]


class BuildError(Exception):
    pass


def fail(msg: str) -> NoReturn:
    raise BuildError(msg)


# --- command line -------------------------------------------------------------------------------

# The steps that run things by name: the words after one (zig build: after --) are its arguments,
# -l to list, or the names separated by commas and then the programs' arguments. all builds every
# one, all run builds and runs every one.
NAMED_STEPS: tuple[str, ...] = ("explore", "validate", "simulate")
# After one of these a layer's name is -Dlayer=<name>.
TEST_STEPS: tuple[str, ...] = ("test", "test-all", "test-min-cpu")


def test_layers() -> list[str]:
    """The layers that have a test program of their own."""
    return sorted(p.stem for p in (ROOT / "test" / "layers").glob("*.cpp"))


def parse_args(argv: list[str]) -> tuple[list[str], Options]:
    """Steps and options from the command line, in zig build's syntax. After a named step
    (NAMED_STEPS), every word but -D options and --release is that step's argument, in
    opts["args"] (zig build takes them after --)."""
    steps: list[str] = []
    opts: Options = {}
    release: str | None = None
    named: list[str] | None = None
    for a in argv:
        if named is not None and not a.startswith("-D") and not a.startswith("--release") and a != "--":
            named.append(a)
        elif a == "--":
            if named is None:
                fail("-- comes after explore, validate or simulate: their names and arguments follow it")
        elif a in ("-h", "--help"):
            opts["help"] = True
        elif a in ("-l", "--list-steps"):
            opts["list-steps"] = True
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
        elif steps and steps[-1] in TEST_STEPS and a in test_layers():
            opts["layer"] = a
        else:
            steps.append(a)
            if a in NAMED_STEPS:
                named = []
                opts["args"] = named
    if "layer" in opts and opts["layer"] not in test_layers():
        fail(f"no tests for the layer {opts['layer']}: the layers are {', '.join(test_layers())}")
    if release is not None:
        if release == "any":
            fail("the project does not declare a preferred optimization mode. choose: --release=fast, --release=safe, or --release=small")
        if release not in OPTIMIZE_MODES[1:]:
            fail(f"invalid --release mode: {release}")
        if "optimize" in opts:
            fail("--release and -Doptimize both given")
        opts["optimize"] = release
    all_builds_only(opts)
    return steps, opts


def all_builds_only(opts: Options) -> None:
    """The name all builds every one without running them, as -Drun=false; all run (or run all)
    builds and runs them (the word run is dropped, the words after it are the programs' arguments)."""
    named = opts.get("args")
    if not isinstance(named, list) or not named:
        return
    if named[:2] == ["run", "all"]:
        named[:2] = ["all", "run"]  # run all is all run
    if named[0] != "all":
        return
    if len(named) > 1 and named[1] == "run":
        del named[1]
    elif "run" in opts:
        fail("all builds only, all run builds and runs: no -Drun with it")
    else:
        opts["run"] = False


def print_help() -> None:
    print("usage: python msvc.py [steps...] [options...]\n")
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

    def run(self, cmd: list[str], cwd: Path, log: list[str]) -> None:
        """Runs a tool from the MSVC environment, adding what it printed to log (cl's echo of the
        source name left out); fails if it fails."""
        cmd = [self.tools.get(cmd[0], cmd[0])] + cmd[1:]
        r = subprocess.run(cmd, cwd=cwd, env=self.env, capture_output=True, text=True, errors="replace")
        out = (r.stdout + r.stderr).strip()
        log += [l for l in out.splitlines() if l.strip() and not l.strip().endswith((".cpp", ".c"))]
        if r.returncode != 0:
            fail(f"{Path(cmd[0]).name} failed (exit {r.returncode})")


# --- CPUs and levels ----------------------------------------------------------------------------

def host_levels() -> list[str]:
    """The levels this machine runs, from Windows' processor feature flags."""
    if sys.platform != "win32":
        fail("msvc.py runs on Windows only")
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


def favor_flags(opts: Options) -> list[str]:
    """-favor:<vendor> for -Dfavor (the bench-* and programs.json steps); none for blend, the default."""
    favor = opt_str(opts, "favor")
    return [f"-favor:{favor}"] if favor and favor != "blend" else []


def vecmath_macros(opts: Options, level: str) -> list[str]:
    """-D switches for the level and the fast options, as build.zig adds them."""
    macros = [f"-DVECMATH_{level.upper()}"]
    if "fast-trig" in opts:
        macros.append(f"-DVECMATH_FAST_TRIG={1 if opts['fast-trig'] else 0}")
    if opts.get("fast-simd"):
        macros.append("-DVECMATH_FAST_SIMD=1")
    return macros


def optimize_of(opts: Options, default: str) -> str:
    mode = opt_str(opts, "optimize") or default
    if mode in ("safe", "small"):
        print(f"note: MSVC has no {mode} mode; building with the release flags", file=sys.stderr)
    return mode


def runs(opts: Options) -> bool:
    """Whether the steps run their programs (-Drun, default true)."""
    return opts.get("run") is not False


def program_args(opts: Options) -> list[str]:
    """-Dpargs as the arguments for each program a step runs, split as build.zig's splitArgs does:
    spaces separate them, a '...' or "..." part keeps its spaces and loses its quotes
    (--foo='1 2 3' is the one argument --foo=1 2 3), and there are no escapes."""
    args: list[str] = []
    arg = ""
    in_arg = False
    quote: str | None = None
    for c in opt_str(opts, "pargs") or "":
        if quote is not None:
            if c == quote:
                quote = None
            else:
                arg += c
        elif c in " \t":
            if in_arg:
                args.append(arg)
                arg = ""
                in_arg = False
        elif c in "'\"":
            quote = c
            in_arg = True
        else:
            arg += c
            in_arg = True
    if quote is not None:
        fail(f"-Dpargs: unterminated {quote}")
    if in_arg:
        args.append(arg)
    return args


def opt_str(opts: Options, name: str) -> str | None:
    """A string option's value, or None when not given."""
    value = opts.get(name)
    if isinstance(value, bool):
        fail(f"-D{name} is a bool option")
    return value


# --- steps --------------------------------------------------------------------------------------

_single_header_done = False


def update_single_header(opts: Options) -> None:
    """Regenerates the single headers in single_headers/ from src/ (tools/single_header.py)
    unless -Dsingle-header=false; once per run of msvc.py."""
    global _single_header_done
    if _single_header_done or opts.get("single-header", True) is False:
        return
    _single_header_done = True
    try:
        for name in single_header.write_all():
            print(f"single_headers/{name}: regenerated from src/")
    except single_header.SingleHeaderError as e:
        fail(f"{e} (or build with -Dsingle-header=false)")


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


class Job:
    """One program to build: out/<name>.exe with out/<name>.pdb from one source file. ltcg:
    link-time code generation for a release build (the tests' -GL). asm: also write cl's asm
    listing with source lines, gzipped, to out/<name>.asm.gz (read it with zless, zgrep or rg -z).
    label: how the build is announced, e.g. "test-v3 (debug, level v3)"."""

    def __init__(self, out: Path, name: str, flags: list[str], source: Path, debug: bool, ltcg: bool = False,
                 asm: bool = False, label: str = "") -> None:
        self.out, self.name, self.source, self.asm = out, name, source, asm
        self.label = label or name
        self.log: list[str] = []  # the tools' messages of the last build
        self.cl = ["cl"] + flags + ["/c", str(source), f"-Fo:{name}.obj"]
        self.link = ["link", f"{name}.obj", f"/OUT:{name}.exe", f"-PDB:{name}.pdb"] + LINK_COMMON
        if not debug:
            self.link += LINK_RELEASE if ltcg else ["-incremental:no"]

    def path(self, ext: str) -> Path:
        return self.out / f"{self.name}{ext}"

    def commands(self, msvc: Msvc) -> list[object]:
        """What decides the build besides the files: the tools (their paths name the MSVC
        version) and the command lines."""
        return [msvc.tools["cl"], msvc.tools["link"], self.cl, self.link, self.asm]

    def up_to_date(self, msvc: Msvc) -> bool:
        """True when the last build of this program used the same commands and no source or
        header it read (cl /sourceDependencies) changed since: out/<name>.build.json."""
        exe = self.path(".exe")
        wanted = [exe, self.path(".pdb")] + ([self.path(".asm.gz")] if self.asm else [])
        try:
            stamp = json.loads(self.path(".build.json").read_text(encoding="utf-8"))
            if stamp.get("commands") != json.loads(json.dumps(self.commands(msvc))):
                return False
            built = min(f.stat().st_mtime for f in wanted)
            return all(Path(f).stat().st_mtime <= built for f in stamp["inputs"])
        except (OSError, ValueError, KeyError, TypeError):
            return False

    def build(self, msvc: Msvc) -> list[str]:
        """Compiles and links the program; returns the tools' messages (warnings)."""
        self.out.mkdir(parents=True, exist_ok=True)
        stamp = self.path(".build.json")
        stamp.unlink(missing_ok=True)  # a failed build leaves no stamp
        log = self.log = []
        cl = self.cl + ["/sourceDependencies", f"{self.name}.deps.json"]
        if self.asm:
            with GzipPipe(self.path(".asm.gz")) as pipe:
                msvc.run(cl + ["-FAs", f"-Fa{pipe.name}"], self.out, log)
        else:
            self.path(".asm.gz").unlink(missing_ok=True)  # an earlier build's, no longer this program's
            msvc.run(cl, self.out, log)
        msvc.run(self.link, self.out, log)
        deps = json.loads(self.path(".deps.json").read_text(encoding="utf-8"))["Data"]
        inputs = [deps["Source"], *deps["Includes"]]
        stamp.write_text(json.dumps({"commands": self.commands(msvc), "inputs": inputs}), encoding="utf-8")
        return log


def build_all(msvc: Msvc, jobs: list[Job]) -> list[Job]:
    """Builds the jobs that aren't up to date, several at a time (about one per core), and
    prints each one's result with its messages when it is done. Returns the jobs that failed."""
    todo = [j for j in jobs if not j.up_to_date(msvc)]
    for j in jobs:
        if j not in todo:
            print(f"{j.label}: up to date")
    failed: list[Job] = []
    if not todo:
        return failed
    with concurrent.futures.ThreadPoolExecutor(max_workers=os.cpu_count() or 4) as pool:
        futures = {pool.submit(j.build, msvc): j for j in todo}
        for f in concurrent.futures.as_completed(futures):
            j = futures[f]
            try:
                log = f.result()
                print("\n".join([f"{j.label}: built"] + log))
            except BuildError as e:
                failed.append(j)
                print("\n".join([f"{j.label}: build failed"] + j.log), file=sys.stderr)
                print(f"error: {e}", file=sys.stderr)
    return failed


def run_program(exe: Path, name: str, stdout: Path | None = None, env: dict[str, str] | None = None,
                args: list[str] | None = None) -> None:
    """Runs a built program in its folder; fails if it fails. stdout: a file for its output. env:
    the environment (default this process's), e.g. MSVC's, whose PATH has the ASan runtime. args:
    the program's arguments."""
    print(f"{name}: running")
    cmd = [str(exe)] + (args or [])
    if stdout is None:
        r = subprocess.run(cmd, cwd=exe.parent, env=env)
    else:
        with stdout.open("wb") as f:
            r = subprocess.run(cmd, cwd=exe.parent, stdout=f, env=env)
    if r.returncode != 0:
        fail(f"{name} failed (exit {r.returncode})")


def run_tests_at_once(jobs: list[Job], env: dict[str, str] | None = None, args: list[str] | None = None) -> list[str]:
    """Runs the built test programs, several at the same time, and prints what each wrote when it is
    done. The names of those that failed."""
    if len(jobs) == 1:
        try:
            run_program(jobs[0].path(".exe"), jobs[0].name, env=env, args=args)
        except BuildError as e:
            print(f"error: {e}", file=sys.stderr)
            return [jobs[0].name]
        return []

    def one(j: Job) -> subprocess.CompletedProcess[bytes]:
        return subprocess.run([str(j.path(".exe")), *(args or [])], cwd=j.out, env=env,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT)

    failed: list[str] = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, (os.cpu_count() or 4) // 2)) as pool:
        running = {pool.submit(one, j): j for j in jobs}
        for done in concurrent.futures.as_completed(running):
            name, r = running[done].name, done.result()
            print(f"{name}: ran", flush=True)
            sys.stdout.buffer.write(r.stdout)
            sys.stdout.flush()
            if r.returncode != 0:
                print(f"error: {name} failed (exit {r.returncode})", file=sys.stderr, flush=True)
                failed.append(name)
    return failed


def test_job(opts: Options, step: str, name: str, level: str, cpu: str | None = None,
             source: str = "test/tests.cpp", default_mode: str = "debug") -> Job:
    """The test program (or the validations') for the level, as build/msvc/<step>/<name>.exe.
    cpu: the CPU to build for (default -Dcpu)."""
    debug = optimize_of(opts, default_mode) == "debug"
    flags = (COMMON + (DEBUG if debug else RELEASE) + TEST_COMMON + (TEST_DEBUG if debug else TEST_RELEASE)
             + arch_flags(cpu or target_cpu(opts)) + vecmath_macros(opts, level)
             + (["-DSTYX_MEM_POISON"] if opts.get("mem-poison") else [])
             + (["-fsanitize=address"] if opts.get("asan") else []))
    label = f"{name} ({'debug' if debug else 'release'}, level {level}{f', {cpu}' if cpu else ''})"
    return Job(OUT / step, name, flags, ROOT / source, debug, ltcg=True, label=label)


def run_tests(msvc: Msvc, opts: Options, step: str, builds: list[tuple[str, str, str | None]], run: bool = True) -> None:
    """Builds every (name, level, cpu) test program, or with -Dlayer the layer's, into build/msvc/<step>/, in parallel, then
    runs them at the same time (unless run is false or -Drun=false). Goes on after a failure as
    zig does, and fails at the end if any build or run did."""
    update_single_header(opts)
    layer = opt_str(opts, "layer")
    source = f"test/layers/{layer}.cpp" if layer else "test/tests.cpp"
    if layer:
        builds = [(f"test-{layer}" + name.removeprefix("test"), level, cpu) for name, level, cpu in builds]
    jobs = [test_job(opts, step, name, level, cpu, source=source) for name, level, cpu in builds]
    failed = [j.name for j in build_all(msvc, jobs)]
    if run and runs(opts):
        failed += run_tests_at_once([j for j in jobs if j.name not in failed],
                                    msvc.env if opts.get("asan") else None, program_args(opts))
    if failed:
        fail(f"failed: {', '.join(failed)}")


def step_install(msvc: Msvc, opts: Options) -> None:
    run_tests(msvc, opts, "test", [("test", target_level(opts), None)], run=False)


def step_test(msvc: Msvc, opts: Options) -> None:
    run_tests(msvc, opts, "test", [("test", target_level(opts), None)])


def step_test_headers(msvc: Msvc, opts: Options) -> None:
    """Every source in test/single_headers/ (one single header or a mix each), at -Dlevel and at
    scalar, built and run as zig build test-headers does."""
    update_single_header(opts)
    levels = [target_level(opts)] + ([] if target_level(opts) == "scalar" else ["scalar"])
    jobs = [
        test_job(opts, "test-headers", f"{src.stem}-{level}", level, source=f"test/single_headers/{src.name}")
        for src in sorted((ROOT / "test" / "single_headers").glob("*.cpp"))
        for level in levels
    ]
    failed = [j.name for j in build_all(msvc, jobs)]
    if runs(opts):
        failed += run_tests_at_once([j for j in jobs if j.name not in failed])
    if failed:
        fail(f"failed: {', '.join(failed)}")


def named_args(opts: Options) -> tuple[bool, list[str], list[str]]:
    """A named step's arguments: whether to list (-l first), the names (the first word, split at
    commas), and the rest for the programs."""
    args = opts.get("args")
    words = [str(a) for a in args] if isinstance(args, list) else []
    if not words:
        # zig build's form: -Dlist, or -Dnames and -Dpargs
        names = opt_str(opts, "names") or ""
        return opts.get("list") is True, [n.strip() for n in names.split(",") if n.strip()], program_args(opts)
    if opt_str(opts, "names") or opts.get("list") is True:
        fail("names after the step and -Dnames or -Dlist as well: give one")
    if words[0] in ("-l", "--list"):
        return True, [], words[1:]
    return False, [n.strip() for n in words[0].split(",") if n.strip()], words[1:]


def step_validate(msvc: Msvc, opts: Options) -> None:
    """The validations (validations/validations.cpp) for -Dlevel, release unless an optimize mode
    is given, run with the words after validate: -l, or names (a group, or all), then Catch's."""
    listing, names, rest = named_args(opts)
    if not listing and not names and runs(opts):
        fail("validate needs a name: python msvc.py validate <name>[,<name>...]; python msvc.py validate -l lists them")
    update_single_header(opts)
    job = test_job(opts, "validate", "validations", target_level(opts), source="validations/validations.cpp",
                   default_mode="fast")
    if build_all(msvc, [job]):
        fail("validations: the build failed")
    if runs(opts):
        args = ["-l"] if listing else [",".join(names), *rest]
        run_program(job.path(".exe"), "validations", env=msvc.env if opts.get("asan") else None, args=args)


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


def target_cpu(opts: Options) -> str:
    """-Dcpu, or native (this machine) as zig's default target."""
    return opt_str(opts, "cpu") or "native"


def target_level(opts: Options) -> str:
    """-Dlevel, or the highest level the target CPU has."""
    return opt_str(opts, "level") or target_levels(target_cpu(opts))[-1]


def check_cpu_options(opts: Options) -> None:
    """Fails on a CPU option naming a CPU this machine can't run, or a -Dlevel the target CPU
    lacks (owner 2026-12-05: defaults follow this machine; explicit values must run here)."""
    host = host_levels()
    for name in ("cpu", "bench-cpu", "bench-scalar-cpu"):
        cpu = opt_str(opts, name)
        if cpu is not None and cpu != "native":
            top = target_levels(cpu)[-1]
            if top not in host:
                fail(f"-D{name}={cpu}: this machine lacks {top} (it has up to {host[-1]})")
    level = opt_str(opts, "level")
    if level is not None and level not in target_levels(target_cpu(opts)):
        fail(f"-Dlevel={level}: the target CPU ({target_cpu(opts)}) lacks it (it has up to {target_levels(target_cpu(opts))[-1]})")


def step_test_all(msvc: Msvc, opts: Options) -> None:
    levels = target_levels(target_cpu(opts))
    run_tests(msvc, opts, "test-all", [(f"test-{l}", l, None) for l in levels])


def step_test_min_cpu(msvc: Msvc, opts: Options) -> None:
    run_tests(msvc, opts, "test-min-cpu", [(f"test-min-{l}", l, LEVEL_CPU[l]) for l in LEVELS])


# --- benchmarks ---------------------------------------------------------------------------------

BENCH_LEVELS: list[str] = ["v1", "v2", "avx", "v3", "v4"]


class Bench:
    """The (level, scalar) pairs of builds for the bench-* steps, as build.zig
    makes them: each level built for -Dbench-cpu (default: its oldest CPU), its scalar code for
    -Dbench-scalar-cpu (default: the level's CPU). A level the bench CPU or this machine lacks is
    left out. Each program is built once per run of msvc.py; output goes to build/msvc/<step>/."""

    def __init__(self, msvc: Msvc, opts: Options) -> None:
        self.msvc = msvc
        self.opts = opts
        self.mode = optimize_of(opts, "fast")
        self.debug = self.mode == "debug"
        bench_cpu = opt_str(opts, "bench-cpu")
        scalar_cpu = opt_str(opts, "bench-scalar-cpu")
        host = host_levels()
        self.pairs: list[tuple[str, str, str]] = []  # (level, level CPU, scalar CPU)
        skipped = ""
        for l in BENCH_LEVELS:
            cpu = bench_cpu or LEVEL_CPU[l]
            if l not in target_levels(cpu):
                skipped += f" {l} (-Dbench-cpu lacks its instructions)"
            elif l not in host:
                skipped += f" {l} (this machine lacks its instructions)"
            else:
                self.pairs.append((l, cpu, scalar_cpu or cpu))
        oldest = "each level's oldest CPU"
        self.title = (f"SIMD levels built for {bench_cpu or oldest}, "
                      f"scalar code built for {scalar_cpu or 'the same CPU as the level'}"
                      + (f", {self.mode} builds" if self.mode != "fast" else "")
                      + (f"; left out:{skipped}" if skipped else ""))
        self.built: set[str] = set()  # the programs built (or found up to date) in this run, as out/name

    def tool(self, out: Path, name: str, source: Path) -> Job:
        """A helper program (compare, the generator): always a release build."""
        return Job(out, name, COMMON + RELEASE + ["-EHsc"], source, debug=False)

    def build(self, jobs: list[Job]) -> None:
        """Builds the jobs not built yet in this run of msvc.py, in parallel; fails if any fails."""
        todo = [j for j in jobs if str(j.path("")) not in self.built]
        failed = build_all(self.msvc, todo)
        if failed:
            fail(f"failed: {', '.join(j.name for j in failed)}")
        self.built.update(str(j.path("")) for j in todo)

    def run(self, step: str, prefix: str, source: Path, title: str, extra: list[str], asm: bool,
            args: list[str] | None = None) -> None:
        """Builds every pair's programs (in parallel), runs them one after another (a scalar
        build shared by several levels runs once) with args, then compares them. With -Drun=false
        it only builds them."""
        out = OUT / step
        compare = self.tool(out, "compare", ROOT / "benchmarks" / "simd_paths" / "compare.cpp")
        jobs: dict[str, Job] = {}
        files: list[str] = []
        for level, level_cpu, scalar_cpu in self.pairs:
            for l, cpu in ((level, level_cpu), ("scalar", scalar_cpu)):
                name = f"{prefix}-{l}-{cpu}"
                files.append(str(out / f"{name}.txt"))
                if name not in jobs:
                    flags = (COMMON + (DEBUG if self.debug else RELEASE) + ["-EHsc"] + extra
                             + arch_flags(cpu) + favor_flags(self.opts) + vecmath_macros(self.opts, l))
                    jobs[name] = Job(out, name, flags, source, self.debug, asm=asm, label=f"{step}: {name} ({self.mode})")
        self.build([compare, *jobs.values()])
        if not runs(self.opts):
            return
        for name, j in jobs.items():
            run_program(j.path(".exe"), name, stdout=out / f"{name}.txt", args=args)
        r = subprocess.run([str(compare.path(".exe"))] + files + ["--title", title], cwd=out)
        if r.returncode != 0:
            fail(f"{step}: compare failed (exit {r.returncode})")

    def simd_paths(self) -> None:
        self.run("bench-simd-paths", "bench", ROOT / "benchmarks" / "simd_paths" / "simd_paths.cpp", self.title, [], asm=True)

    def mixed(self) -> None:
        """The generator writes mixed_programs.inl, which mixed.cpp includes; it is replaced only
        when its content changed, so an unchanged one doesn't make the programs rebuild."""
        out = OUT / "bench-mixed"
        generate = self.tool(out, "mixed-generate", ROOT / "benchmarks" / "mixed" / "generate.cpp")
        self.build([generate])
        inl = out / "mixed_programs.inl"
        new = out / "mixed_programs.inl.new"
        r = subprocess.run([str(generate.path(".exe")), str(new)], cwd=out)
        if r.returncode != 0:
            fail(f"mixed-generate failed (exit {r.returncode})")
        if inl.exists() and inl.read_bytes() == new.read_bytes():
            new.unlink()
        else:
            os.replace(new, inl)
        self.run("bench-mixed", "mixed", ROOT / "benchmarks" / "mixed" / "mixed.cpp", f"Mixed programs. {self.title}",
                 ["-bigobj", f"-I{out}"], asm=self.opts.get("bench-asm") is True)


    def chains(self) -> None:
        self.run("bench-chains", "chains", ROOT / "benchmarks" / "chains" / "chains.cpp", f"Kernels. {self.title}", [],
                 asm=self.opts.get("bench-asm") is True)

    def simulation(self) -> None:
        """The words after simulate: -l lists (one program, the highest level's), or the names
        then --runs <n>; not part of bench: it runs what it is told to."""
        source = ROOT / "benchmarks" / "simulation" / "simulation.cpp"
        listing, names, _ = named_args(self.opts)
        args = opts_args(self.opts)
        if listing:
            if not self.pairs:
                fail("simulate: no level this machine can run")
            level, cpu, _ = self.pairs[-1]
            out = OUT / "simulate"
            name = f"simulation-{level}-{cpu}"
            flags = (COMMON + (DEBUG if self.debug else RELEASE) + ["-EHsc"] + arch_flags(cpu)
                     + favor_flags(self.opts) + vecmath_macros(self.opts, level))
            job = Job(out, name, flags, source, self.debug, label=f"simulate: {name} ({self.mode})")
            self.build([job])
            run_program(job.path(".exe"), name, args=["-l"])
            return
        if not names and runs(self.opts):
            fail("simulate needs a name: python msvc.py simulate <name>[,<name>...] [--runs <n>]; python msvc.py simulate -l lists them")
        self.run("simulate", "simulation", source, f"Simulations. {self.title}", [],
                 asm=self.opts.get("bench-asm") is True, args=args)


def step_bench_simd_paths(msvc: Msvc, opts: Options) -> None:
    Bench(msvc, opts).simd_paths()


def step_bench_mixed(msvc: Msvc, opts: Options) -> None:
    Bench(msvc, opts).mixed()


def step_bench_chains(msvc: Msvc, opts: Options) -> None:
    Bench(msvc, opts).chains()


def opts_args(opts: Options) -> list[str]:
    """The words after a named step, as given (or -Dnames and -Dpargs)."""
    args = opts.get("args")
    if isinstance(args, list) and args:
        return [str(a) for a in args]
    names = opt_str(opts, "names")
    return ([names] if names else []) + program_args(opts)


def step_simulate(msvc: Msvc, opts: Options) -> None:
    Bench(msvc, opts).simulation()


def step_bench(msvc: Msvc, opts: Options) -> None:
    bench = Bench(msvc, opts)
    bench.simd_paths()
    bench.mixed()
    bench.chains()


# --- programs.json (the explorations) -----------------------------------------------------------

PROGRAM_FIELDS = {"step", "description", "source", "levels", "level_macro", "cpu", "min_level", "macros", "single_header", "kit"}
OPTION_FIELDS = {"name", "type", "values", "default", "help", "standard", "zig_only", "msvc_only"}
STEP_FIELDS = {"step", "group", "description", "builds", "kit"}
# The benchmark kit's entry on a step or program (tools/kit reads it; the builds only check it).
KIT_FIELDS = {"size", "seconds", "args", "options", "asm"}
KIT_SIZES = ("small", "medium", "large", "full")

# programs.json, as load_spec() read it: "options", "steps" and "programs" lists.
Spec = dict[str, list[dict[str, object]]]


def load_spec() -> Spec:
    """programs.json's options, steps and programs, checked as build.zig's Spec reads them, and
    OPTIONS filled from its options."""
    path = ROOT / "programs.json"
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as e:
        fail(f"cannot read {path.name}: {e}")
    if not isinstance(data, dict) or set(data) != {"options", "steps", "programs"}:
        fail(f"{path.name}: expected the lists options, steps and programs")
    spec: Spec = data
    for key, fields, required in (("options", OPTION_FIELDS, ("name", "type", "default", "help")),
                                  ("steps", STEP_FIELDS, ("step", "group", "description", "builds")),
                                  ("programs", PROGRAM_FIELDS, ("step", "description", "source"))):
        for entry in spec[key]:
            unknown = set(entry) - fields
            if unknown or not all(isinstance(entry.get(k), str) for k in required):
                fail(f"{path.name}: bad {key} entry {entry.get('name', entry.get('step', entry))} (unknown fields: {', '.join(sorted(unknown)) or 'none'})")
    for entry in spec["steps"] + spec["programs"]:
        if "kit" in entry:
            check_kit(entry)
    for p in spec["programs"]:
        for l in [*str_list(p, "levels"), *([p["min_level"]] if "min_level" in p else [])]:
            if l not in LEVELS + ARM64_LEVELS:
                fail(f"{path.name}: {p['step']}: unknown level {l}")
        if p.get("cpu", "target") not in ("target", "oldest"):
            fail(f"{path.name}: {p['step']}: cpu must be target or oldest, not {p['cpu']} (min_level names a level the program needs)")
    for o in spec["options"]:
        kind = o["type"]
        if o.get("zig_only") or kind == "release":
            continue
        values = o.get("values")
        shape: str | list[str] = [str(v) for v in values] if kind == "enum" and isinstance(values, list) else str(kind)
        OPTIONS[str(o["name"])] = (shape, f"{o['help']} (default: {o['default']})")
    return spec


def check_kit(entry: dict[str, object]) -> None:
    """A kit entry: the smallest run size that includes the step, our measured seconds for one
    run (clang, oldest-CPU builds), the program arguments (programs.json programs), the build
    options (bench-* steps), and the texts besides kit_ that mark a function whose asm the kit
    keeps (tools/kit/asm.py), or false for no asm."""
    kit = entry["kit"]
    if (not isinstance(kit, dict) or set(kit) - KIT_FIELDS or kit.get("size") not in KIT_SIZES
            or not isinstance(kit.get("seconds"), int)):
        fail(f"programs.json: {entry['step']}: kit needs a size ({', '.join(KIT_SIZES)}) and whole seconds, and takes args, options and asm")
    str_list(kit | {"step": entry["step"]}, "args")
    str_list(kit | {"step": entry["step"]}, "options")
    if kit.get("asm") is not False:
        str_list(kit | {"step": entry["step"]}, "asm")


def str_list(p: dict[str, object], key: str) -> list[str]:
    value = p.get(key, [])
    if not isinstance(value, list) or not all(isinstance(v, str) for v in value):
        fail(f"programs.json: {p.get('step')}: {key} must be a list of strings")
    return [str(v) for v in value]


def run_programs(msvc: Msvc, opts: Options, entries: list[dict[str, object]], args: list[str]) -> None:
    """Builds and runs a programs.json step's programs, as build.zig's addPrograms makes them:
    one program per level (<step>-<level>, with VECMATH_<LEVEL> unless level_macro is false) or
    one without levels (<step>). cpu: target (-Dcpu, default this machine) or oldest (each level's
    oldest CPU; levels this machine lacks are skipped); -Dprogram-cpu sets it for every entry, and
    with oldest a program without levels is built for the oldest CPU of the target's highest level.
    min_level: the entry is skipped when the target CPU lacks that level. -Dfavor adds /favor. Release builds (zig: ReleaseFast) with the
    entry's macros only, each with its asm listing gzipped; output in build/msvc/<step>/. Goes on
    after a failing program, as zig does, and fails at the end. The programs are built in
    parallel, then run one after another; -Drun=false only builds them."""
    host = host_levels()
    jobs: list[Job] = []
    for p in entries:
        step = str(p["step"])
        min_level = p.get("min_level")
        if isinstance(min_level, str) and min_level not in target_levels(target_cpu(opts)):
            print(f"{step}: skipped (the target CPU, {target_cpu(opts)}, lacks {min_level})")
            continue
        if p.get("single_header") is True:
            update_single_header(opts)
        cpu = opt_str(opts, "program-cpu") or str(p.get("cpu", "target"))
        macros = [f"-D{m}" for m in str_list(p, "macros")] + favor_flags(opts)
        levels = str_list(p, "levels")
        builds: list[tuple[str, list[str]]] = []  # (program name, flags)
        if not levels:
            top_cpu = LEVEL_CPU[target_levels(target_cpu(opts))[-1]] if cpu == "oldest" else target_cpu(opts)
            builds.append((step, arch_flags(top_cpu) + macros))
        for l in levels:
            if l in ARM64_LEVELS or (cpu == "oldest" and l not in host):
                continue
            level_cpu = LEVEL_CPU[l] if cpu == "oldest" else target_cpu(opts)
            level_macro = [f"-DVECMATH_{l.upper()}"] if p.get("level_macro", True) is not False else []
            builds.append((f"{step}-{l}", arch_flags(level_cpu) + level_macro + macros))
        jobs += [Job(OUT / step, name, COMMON + RELEASE + ["-EHsc"] + flags, ROOT / str(p["source"]), debug=False, asm=True)
                 for name, flags in builds]
    failed = [j.name for j in build_all(msvc, jobs)]
    if runs(opts):
        for j in jobs:
            if j.name in failed:
                continue
            try:
                run_program(j.path(".exe"), j.name, args=args)
            except BuildError as e:
                print(f"error: {e}", file=sys.stderr)
                failed.append(j.name)
    if failed:
        fail(f"failed: {', '.join(failed)}")


# The explorations: programs.json's programs by name, filled by add_steps().
EXPLORATIONS: dict[str, list[dict[str, object]]] = {}


def step_explore(msvc: Msvc, opts: Options) -> None:
    """The explorations named after explore (their programs.json entries, in file order), with
    the rest of the words as their arguments; -l lists them."""
    listing, names, rest = named_args(opts)
    if listing:
        print("Explorations (python msvc.py explore <name>[,<name>...] [program arguments]; all runs every one):")
        for name, entries in EXPLORATIONS.items():
            print(f"  {name:<28} {entries[0]['description']}")
        return
    if not names:
        fail("explore needs a name: python msvc.py explore <name>[,<name>...] [program arguments]; python msvc.py explore -l lists them")
    if "all" in names:
        names = list(EXPLORATIONS)  # every one (with -Drun=false, a check that they all build)
    for n in names:
        if n not in EXPLORATIONS:
            fail(f"no exploration named {n}; python msvc.py explore -l lists them")
    run_programs(msvc, opts, [e for n in dict.fromkeys(names) for e in EXPLORATIONS[n]], rest)


def add_steps(spec: Spec) -> None:
    """STEPS: msvc.py's own steps with their descriptions from programs.json; EXPLORATIONS:
    programs.json's programs by name (entries sharing a name run in file order)."""
    for e in spec["steps"]:
        name = str(e["step"])
        if name not in STEP_FUNCS:
            fail(f"programs.json: step {name} has no function in msvc.py")
        STEPS[name] = (STEP_FUNCS[name], str(e["description"]))
    if set(STEPS) != set(STEP_FUNCS):
        fail(f"programs.json: steps missing: {', '.join(sorted(set(STEP_FUNCS) - set(STEPS)))}")
    for p in spec["programs"]:
        name = str(p["step"])
        if name in STEPS:
            fail(f"programs.json: exploration {name} has a step's name")
        EXPLORATIONS.setdefault(name, []).append(p)


STEP_FUNCS: dict[str, Callable[[Msvc, Options], None]] = {
    "install": step_install,
    "test": step_test,
    "test-all": step_test_all,
    "test-min-cpu": step_test_min_cpu,
    "test-headers": step_test_headers,
    "bench": step_bench,
    "bench-simd-paths": step_bench_simd_paths,
    "bench-mixed": step_bench_mixed,
    "bench-chains": step_bench_chains,
    "simulate": step_simulate,
    "validate": step_validate,
    "explore": step_explore,
}

# Every step: name -> (function, description), filled by add_steps().
STEPS: dict[str, tuple[Callable[[Msvc, Options], None], str]] = {}


# --- the README's build reference (python msvc.py readme [--check]) ---------------------------

README_PARTS = ("options", "steps")
CODE_WORD = re.compile(r"[/<>_]|^-D|^--|^\w+\.\w+$")


def cell(text: str) -> str:
    """Text for a markdown table cell: words that are code (paths, macros, options, file names)
    in backticks, and | escaped so it doesn't end the cell."""
    words = []
    for w in text.split(" "):
        lead = len(w) - len(w.lstrip("("))
        core = w[lead:].rstrip(",;:)")
        tail = w[lead + len(core):]
        if len(core) > 1 and "`" not in core and CODE_WORD.search(core) and not core.startswith("bench-"):
            w = f"{w[:lead]}`{core}`{tail}"
        words.append(w)
    return " ".join(words).replace("|", "\\|")


def option_usage(o: dict[str, object]) -> str:
    """The option as typed: -Dlevel=<level>, -Dfast-trig[=false], --release[=mode]."""
    name, kind = o["name"], o["type"]
    if kind == "release":
        return "`--release[=mode]`"
    if kind == "bool":
        return f"`-D{name}`, `-D{name}=false`" if o["default"] != "true" else f"`-D{name}=false`"
    return f"`-D{name}=<{'mode' if name == 'optimize' else name}>`" if kind == "enum" else f"`-D{name}=<cpu>`" if "cpu" in str(name) else f"`-D{name}=<{name}>`"


def option_values(o: dict[str, object]) -> str:
    values = o.get("values")
    if isinstance(values, list):
        return ", ".join(f"`{v}`" for v in values)
    if o["type"] == "bool":
        return "`true`, `false`"
    return str(values or "")


def program_builds(entries: list[dict[str, object]]) -> str:
    """What a programs.json step builds, for the README: its levels and CPU, or its minimum level."""
    parts = []
    for p in entries:
        levels = str_list(p, "levels")
        if levels:
            order = sorted(levels, key=(ARM64_LEVELS + LEVELS).index, reverse=True)
            cpu = "each for its oldest CPU" if p.get("cpu") == "oldest" else "for the target CPU"
            text = f"{', '.join(order)}, {cpu}"
        else:
            text = "the target CPU"
        if "min_level" in p:
            text += f" (needs {p['min_level']} or higher, else left out)"
        macros = str_list(p, "macros")
        if macros:
            text += f", with {', '.join(macros)}"
        source = str(p["source"]).rsplit("/", 1)[-1]
        parts.append(f"{text}" if len(entries) == 1 else f"`{source}`: {text}")
    return "; ".join(parts)


def readme_part(spec: Spec, part: str) -> str:
    """The generated markdown between the README's <!-- build:<part> --> markers."""
    lines: list[str] = []
    if part == "options":
        lines += ["| Option | Values | Default | What it does |", "|---|---|---|---|"]
        for o in spec["options"]:
            lines.append(f"| {option_usage(o)} | {cell(option_values(o))} | {cell(str(o['default']))} | {cell(str(o['help']))} |")
        return "\n".join(lines)
    groups: dict[str, list[tuple[str, str, str]]] = {}
    for e in spec["steps"]:
        groups.setdefault(str(e["group"]), []).append((str(e["step"]), str(e["description"]), str(e["builds"])))
    programs: dict[str, list[dict[str, object]]] = {}
    for p in spec["programs"]:
        programs.setdefault(str(p["step"]), []).append(p)
    for group, rows in groups.items():
        lines += [f"**{group.capitalize()}**", "", "| Step | What it does | Builds |", "|---|---|---|"]
        lines += [f"| `{step}` | {cell(text)} | {cell(builds)} |" for step, text, builds in rows]
        lines.append("")
    lines += ["**The explorations, by name** (`zig build explore -- <name>`, `python msvc.py explore <name>`)", "",
              "| Name | What it does | Builds |", "|---|---|---|"]
    lines += [f"| `{step}` | {cell(str(entries[0]['description']))} | {cell(program_builds(entries))} |"
              for step, entries in programs.items()]
    lines.append("")
    return "\n".join(lines).rstrip()


def readme(spec: Spec, check: bool) -> int:
    """Writes the generated parts of README.md (between <!-- build:<part> --> and
    <!-- /build:<part> -->), or with check tells whether they are up to date."""
    path = ROOT / "README.md"
    text = path.read_text(encoding="utf-8")
    new = text
    for part in README_PARTS:
        begin, end = f"<!-- build:{part} -->", f"<!-- /build:{part} -->"
        if new.count(begin) != 1 or new.count(end) != 1:
            fail(f"README.md: needs one {begin} and one {end}")
        head, rest = new.split(begin)
        new = f"{head}{begin}\n{readme_part(spec, part)}\n{end}{rest.split(end, 1)[1]}"
    if check:
        if new != text:
            print("README.md: the build reference is out of date; run python msvc.py readme")
            return 1
        print("README.md: the build reference is up to date")
        return 0
    if new != text:
        path.write_bytes(new.encode("utf-8"))
        print("README.md: build reference updated")
    else:
        print("README.md: build reference already up to date")
    return 0


def main(argv: list[str]) -> int:
    # Keep our lines in order with the output of the programs we run.
    if isinstance(sys.stdout, io.TextIOWrapper):
        sys.stdout.reconfigure(line_buffering=True)
    try:
        spec = load_spec()
        add_steps(spec)
        if argv[:1] == ["readme"]:
            if argv[1:] not in ([], ["--check"]):
                fail("usage: python msvc.py readme [--check]")
            return readme(spec, check=argv[1:] == ["--check"])
        steps, opts = parse_args(argv)
        if opts.pop("help", False):
            print_help()
            return 0
        if opts.pop("list-steps", False):
            print_steps()
            return 0
        check_cpu_options(opts)
        program_args(opts)  # a bad -Dpargs fails before anything builds, as in zig build
        for s in steps:
            if s not in STEPS:
                fail(f"no such step: {s} (python msvc.py -l lists them)")
        msvc = Msvc()
        for s in steps or ["install"]:
            STEPS[s][0](msvc, opts)
        return 0
    except BuildError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
