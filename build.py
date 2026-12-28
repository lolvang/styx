"""Builds and runs styx's tests, validations, benchmarks and explorations, with every compiler.

    python build.py -l                                   the steps
    python build.py test -Dlevel=v3
    python build.py test physics                         the tests of one layer (test/layers/)
    python build.py test needed                          the layers and levels that a change needs
    python build.py test-all -Dcompiler=msvc             with MSVC instead of clang
    python build.py explore -l                           the explorations
    python build.py explore hull-lean small              hull-lean, run with the argument small
    python build.py explore all                          build every exploration, run none
    python build.py explore all run                      build and run every exploration
    python build.py validate hull-grid,mem-copy          two validations
    python build.py simulate local-to-world --runs 5     a simulation, five runs
    python build.py readme                               write tools/README.md's tables (--check)

-Dcompiler is clang (the one that zig ships; the default), msvc or gcc; python zig.py and python
msvc.py are short for the first two. Options are -Dname=value, a
bare -Dname for a true bool, and --release[=mode]; python build.py -h lists them. With no step, the
test program is built but not run. macOS has its own script, macos.py.

explore, validate and simulate run things by name. The words after one of them are its own, except
-D options: -l to list, or the names (separated by commas) and then the programs' arguments. all
builds every one without running it, all run (or run all) builds and runs every one.

The steps are the same for every compiler: this file says which programs there are and with which
CPU, mode and macros. What that is in a compiler's flags is in tools/compilers.py. The options, the
steps' descriptions and the explorations are in programs.json.

Programs go to build/<compiler>/<step>/, each with its PDB. What each was built from is kept beside
it (the command, and every file the compiler read), and only what changed is built again. The single
headers in single_headers/ are regenerated from src/ first (tools/single_header.py). Standard
library only.
"""

from __future__ import annotations

import concurrent.futures
import functools
import hashlib
import io
import json
import os
import re
import subprocess
import sys
import time
from collections.abc import Callable
from pathlib import Path

from tools import compilers, needed, single_header
from tools.compilers import ARM64_LEVELS, BUILD, LEVEL_CPU, LEVELS, ROOT, BuildError, Compiler, Settings, fail

# The parsed options: -Dname values (str, or bool for bool options), plus "help", "list-steps"
# (-l) and "args" (the words after a named step).
Options = dict[str, "str | bool | list[str]"]

# What the options take, filled from programs.json by load_spec(): name -> (kind, help). kind is
# "bool", "string" or a list of the allowed values; help ends with the default.
OPTIONS: dict[str, tuple[str | list[str], str]] = {}
# The options that only some compilers have.
OPTION_COMPILERS: dict[str, list[str]] = {}

# The steps that run things by name: the words after one are its arguments.
NAMED_STEPS: tuple[str, ...] = ("explore", "validate", "simulate")
# After one of these a layer's name means that layer's tests alone.
TEST_STEPS: tuple[str, ...] = ("test", "test-all", "test-min-cpu")
# How many tests a process runs, when a program's tests are run side by side.
TESTS_AT_ONCE = 4


# --- command line -------------------------------------------------------------------------------

def test_layers() -> list[str]:
    """The layers that have a test program of their own."""
    return sorted(p.stem for p in (ROOT / "test" / "layers").glob("*.cpp"))


def parse_args(argv: list[str]) -> tuple[list[str], Options]:
    """Steps and options from the command line. After a named step every word but -D options and
    --release is that step's argument, in opts["args"]."""
    steps: list[str] = []
    opts: Options = {}
    release: str | None = None
    named: list[str] | None = None
    for a in argv:
        if named is not None and not a.startswith(("-D", "--release")):
            named.append(a)
        elif a in ("-h", "--help"):
            opts["help"] = True
        elif a in ("-l", "--list-steps"):
            opts["list-steps"] = True
        elif a == "--release" or a.startswith("--release="):
            release = a.partition("=")[2] or "any"
        elif a.startswith("-D"):
            name, eq, value = a[2:].partition("=")
            if name not in OPTIONS or name == "release":
                fail(f"invalid option: -D{name} (python build.py -h lists them)")
            kind = OPTIONS[name][0]
            if kind == "bool":
                if not eq:
                    value = "true"
                if value not in ("true", "false"):
                    fail(f"expected -D{name} to be a boolean; received: {value}")
                opts[name] = value == "true"
            elif not eq:
                fail(f"expected -D{name} to have a value: -D{name}=<value>")
            elif isinstance(kind, list) and name != "cpu" and value not in kind:
                fail(f"expected -D{name} to be one of {', '.join(kind)}; received: {value}")
            else:
                opts[name] = value
        elif a.startswith("-"):
            fail(f"unrecognized argument: {a}")
        elif steps and steps[-1] in TEST_STEPS and a in test_layers():
            opts["layer"] = a
        elif steps and steps[-1] == "test" and a == "needed":
            opts["needed"] = True
        else:
            steps.append(a)
            if a in NAMED_STEPS:
                named = []
                opts["args"] = named
    if release is not None:
        modes = OPTIONS["optimize"][0]
        if release not in modes or release == "debug":
            fail("choose --release=fast, --release=safe or --release=small")
        if "optimize" in opts:
            fail("--release and -Doptimize both given")
        opts["optimize"] = release
    if named:
        all_builds_only(named, opts)
    compiler = str(opts.get("compiler", "clang"))
    for name in opts:
        if compiler not in OPTION_COMPILERS.get(name, [compiler]):
            fail(f"-D{name}: only with -Dcompiler={' or '.join(OPTION_COMPILERS[name])}")
    return steps, opts


def all_builds_only(named: list[str], opts: Options) -> None:
    """The name all builds every one without running them, as -Drun=false; all run (or run all)
    builds and runs them (the word run is dropped, the words after it are the programs' arguments)."""
    if named[:2] == ["run", "all"]:
        named[:2] = ["all", "run"]
    if named[0] != "all":
        return
    if len(named) > 1 and named[1] == "run":
        del named[1]
    elif "run" in opts:
        fail("all builds only, all run builds and runs: no -Drun with it")
    else:
        opts["run"] = False


def print_help() -> None:
    print("usage: python build.py [steps...] [options...]\n")
    print("Steps:")
    print_steps()
    print("\nOptions:")
    print("  --release[=mode]             Request release mode: fast, safe or small")
    for name, (kind, text) in OPTIONS.items():
        shape = f"-D{name}" + ("=[bool]" if kind == "bool" else "=[enum]" if isinstance(kind, list) else "=[string]")
        only = f" ({', '.join(OPTION_COMPILERS[name])} only)" if name in OPTION_COMPILERS else ""
        print(f"  {shape:<28} {text}{only}")
        if isinstance(kind, list):
            print(f"  {'':<28}   Supported values: {', '.join(kind)}")


def print_steps() -> None:
    for name, (_, text) in STEPS.items():
        print(f"  {name:<28} {text}")


def split_args(text: str) -> list[str]:
    """-Dpargs as program arguments: spaces separate them, a '...' or "..." part keeps its spaces
    and loses its quotes (--foo='1 2 3' is the one argument --foo=1 2 3), and there are no escapes."""
    args: list[str] = []
    arg: str | None = None
    quote = ""
    for c in text:
        if quote:
            if c == quote:
                quote = ""
            else:
                arg = (arg or "") + c
        elif c in " \t":
            if arg is not None:
                args.append(arg)
            arg = None
        elif c in "'\"":
            quote, arg = c, arg or ""
        else:
            arg = (arg or "") + c
    if quote:
        fail(f"-Dpargs: unterminated {quote}")
    return args + ([arg] if arg is not None else [])


# --- building -----------------------------------------------------------------------------------

@functools.lru_cache(maxsize=None)
def changed_at(file: str) -> float:
    """When a file last changed; kept, as many programs read the same headers. Files that a run of
    build.py writes itself must be written before anything that reads them is looked at."""
    try:
        return os.stat(os.path.join(ROOT, file)).st_mtime
    except OSError:
        return float("inf")  # gone: what was built from it is out of date


def read_stamp(path: Path) -> dict[str, object]:
    try:
        stamp = json.loads(path.read_text(encoding="utf-8"))
        return stamp if isinstance(stamp, dict) else {}
    except (OSError, ValueError):
        return {}


class Object:
    """One source compiled: obj, with <obj>.json saying by which command, when it began and what it
    read. Several programs may share one."""

    def __init__(self, c: Compiler, source: str, obj: Path, s: Settings) -> None:
        self.compiler, self.obj, self.settings = c, obj, s
        self.command = c.compile(source, obj, s)
        self.stamp = obj.with_name(obj.name + ".json")

    def up_to_date(self, identity: list[str]) -> bool:
        stamp = read_stamp(self.stamp)
        if stamp.get("command") != identity + self.command or not self.obj.is_file():
            return False
        if self.settings.listing and self.compiler.name == "msvc" and not self.obj.with_suffix(".asm.gz").is_file():
            return False
        began, inputs = stamp.get("began"), stamp.get("inputs")
        # a file changed while it was being compiled is newer than the start, so it counts as changed
        return isinstance(began, float) and isinstance(inputs, list) and all(changed_at(str(f)) <= began for f in inputs)

    def build(self, identity: list[str], log: list[str]) -> None:
        self.obj.parent.mkdir(parents=True, exist_ok=True)
        self.stamp.unlink(missing_ok=True)  # a failed build leaves no stamp
        began = time.time()
        self.compiler.compile_one(self.command, self.obj, self.settings, log)
        self.stamp.write_text(json.dumps({"command": identity + self.command, "began": began,
                                          "inputs": self.compiler.inputs(self.obj)}), encoding="utf-8")


class Program:
    """A program: build/<compiler>/<step>/<name>, linked from the objects of its sources. The first
    ones are of its own; shared ones come ready made."""

    def __init__(self, c: Compiler, step: str, name: str, sources: list[str], s: Settings,
                 shared: list[Object] | None = None, label: str = "") -> None:
        self.compiler, self.step, self.name = c, step, name
        self.out = BUILD / c.name / step
        self.exe = self.out / (name + c.exe)
        self.label = label or name
        own = [Object(c, src, self.out / (f"{name}.obj" if len(sources) == 1 else f"{name}-{Path(src).stem}.obj"), s)
               for src in sources]
        self.objects = own + (shared or [])
        self.command = c.link([o.obj for o in self.objects], self.exe, s)
        self.stamp = self.out / f"{name}.build.json"
        self.log: list[str] = []

    def state(self, identity: list[str]) -> dict[str, object]:
        """What the program was linked by and from: a compile's start tells its object's builds apart."""
        return {"command": identity + self.command, "objects": [read_stamp(o.stamp).get("began") for o in self.objects]}

    def up_to_date(self, identity: list[str]) -> bool:
        return read_stamp(self.stamp) == self.state(identity) and all(f.is_file() for f in self.compiler.outputs(self.exe))

    def build(self, identity: list[str]) -> None:
        self.out.mkdir(parents=True, exist_ok=True)
        self.stamp.unlink(missing_ok=True)
        self.compiler.run(self.command, self.log)
        self.stamp.write_text(json.dumps(self.state(identity)), encoding="utf-8")


def build_all(programs: list[Program]) -> list[Program]:
    """Builds what isn't up to date, about one thing per CPU at a time, each program linked when its
    objects are done, and prints each one's result with its messages. Returns those that failed."""
    if not programs:
        return []
    identity = programs[0].compiler.identity()
    objects = {o.obj: o for p in programs for o in p.objects}
    stale = {path for path, o in objects.items() if not o.up_to_date(identity)}
    failed: list[Program] = []
    waiting = {p.exe: {o.obj for o in p.objects} & stale for p in programs}
    broken: dict[Path, list[str]] = {}
    logs: dict[Path, list[str]] = {path: [] for path in stale}

    def report(p: Program, error: str = "") -> None:
        for o in p.objects:
            p.log = logs.get(o.obj, []) + p.log
            logs.pop(o.obj, None)  # a shared object's messages come once
        if error:
            failed.append(p)
            print("\n".join([f"{p.label}: build failed", *p.log, f"error: {error}"]), file=sys.stderr, flush=True)
        else:
            print("\n".join([f"{p.label}: built", *p.log]), flush=True)

    with concurrent.futures.ThreadPoolExecutor(max_workers=len(os.sched_getaffinity(0)) if hasattr(os, "sched_getaffinity")
                                               else os.cpu_count() or 4) as pool:
        running: dict[concurrent.futures.Future[None], Object | Program] = {}

        def link(p: Program) -> None:
            if p.up_to_date(identity):
                print(f"{p.label}: up to date", flush=True)
            else:
                running[pool.submit(p.build, identity)] = p

        for path in stale:
            running[pool.submit(objects[path].build, identity, logs[path])] = objects[path]
        for p in programs:
            if not waiting[p.exe]:
                link(p)
        while running:
            done, _ = concurrent.futures.wait(running, return_when=concurrent.futures.FIRST_COMPLETED)
            for f in done:
                what = running.pop(f)
                error = f.exception()
                if error is not None and not isinstance(error, BuildError):
                    raise error
                if isinstance(what, Program):
                    report(what, str(error) if error else "")
                    continue
                for p in programs:
                    if what.obj not in waiting[p.exe]:
                        continue
                    waiting[p.exe].discard(what.obj)
                    if error:
                        broken.setdefault(p.exe, []).append(str(error))
                    if not waiting[p.exe]:
                        if p.exe in broken:
                            report(p, broken[p.exe][0])
                        else:
                            link(p)
    return failed


# --- running ------------------------------------------------------------------------------------

def run_program(p: Program, args: list[str], stdout: Path | None = None) -> None:
    """Runs a built program from the repo's folder; fails if it fails. stdout: a file for its output."""
    print(f"{p.name}: running", flush=True)
    if stdout is None:
        r = subprocess.run([str(p.exe), *args], cwd=ROOT, env=p.compiler.program_env)
    else:
        with stdout.open("wb") as f:
            r = subprocess.run([str(p.exe), *args], cwd=ROOT, stdout=f, env=p.compiler.program_env)
    if r.returncode != 0:
        fail(f"{p.name} failed (exit {r.returncode})")


def run_each(programs: list[Program], args: list[str]) -> list[str]:
    """Runs the programs one after another, going on after a failure; the names of those that failed."""
    failed: list[str] = []
    for p in programs:
        try:
            run_program(p, args)
        except BuildError as e:
            print(f"error: {e}", file=sys.stderr, flush=True)
            failed.append(p.name)
    return failed


def run_at_once(programs: list[Program], args: list[str]) -> list[str]:
    """Runs the programs several at a time and prints what each wrote when it is done; the names of
    those that failed. For tests, which nothing times."""
    if len(programs) < 2:
        return run_each(programs, args)

    def one(p: Program) -> subprocess.CompletedProcess[bytes]:
        return subprocess.run([str(p.exe), *args], cwd=ROOT, env=p.compiler.program_env,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT)

    failed: list[str] = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, (os.cpu_count() or 4) // 2)) as pool:
        running = {pool.submit(one, p): p for p in programs}
        for done in concurrent.futures.as_completed(running):
            name, r = running[done].name, done.result()
            print(f"{name}: ran", flush=True)
            sys.stdout.buffer.write(r.stdout)
            sys.stdout.flush()
            if r.returncode != 0:
                print(f"error: {name} failed (exit {r.returncode})", file=sys.stderr, flush=True)
                failed.append(name)
    return failed


def test_groups(names: list[str]) -> list[list[str]]:
    """The tests that go in a process together, as Catch takes their names. It splits at a comma even
    between quotes, unless it is escaped, and understands that only in the first name of a list."""
    escaped = [re.sub(r'([\\,"])', r"\\\1", n) for n in names]
    first = [e for e, n in zip(escaped, names) if e != n]
    plain = [e for e, n in zip(escaped, names) if e == n]
    groups = [[e] for e in first]
    for g in groups:
        while plain and len(g) < TESTS_AT_ONCE:
            g.append(plain.pop())
    return groups + [plain[i:i + TESTS_AT_ONCE] for i in range(0, len(plain), TESTS_AT_ONCE)]


def run_tests(programs: list[Program]) -> list[str]:
    """Runs every test of the test programs, TESTS_AT_ONCE of a program's in a process of their own
    and many processes at a time, and prints one summary per program; the names of those that failed.
    Fails a program that didn't run exactly the tests it lists."""

    def call(p: Program, args: list[str]) -> tuple[int, str]:
        r = subprocess.run([str(p.exe), *args], cwd=ROOT, env=p.compiler.program_env,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        return r.returncode, r.stdout.decode("utf-8", errors="replace").replace("\r\n", "\n")

    def list_tests(p: Program) -> tuple[str, list[str]]:
        text = call(p, ["--list-test-names-only"])[1]
        lines = [l for l in text.splitlines() if l.strip()]
        if len(lines) < 3 or not lines[0].startswith("CPU level:") or not lines[-1].startswith("Completed in"):
            return text, []
        return lines[0], lines[1:-1]

    failed: list[str] = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, (os.cpu_count() or 4) // 2)) as pool:
        parts: dict[concurrent.futures.Future[tuple[int, str]], Program] = {}
        left: dict[str, int] = {}
        heads: dict[str, str] = {}
        count: dict[str, int] = {}
        done: dict[str, list[int]] = {p.name: [0, 0] for p in programs}  # assertions, test cases
        bad: dict[str, list[str]] = {p.name: [] for p in programs}
        for p, (head, names) in zip(programs, pool.map(list_tests, programs)):
            heads[p.name], count[p.name] = head, len(names)
            groups = test_groups(names)
            left[p.name] = len(groups)
            if not groups:
                print(f"{head}\nerror: {p.name} lists no tests", file=sys.stderr, flush=True)
                failed.append(p.name)
            for g in groups:
                parts[pool.submit(call, p, [",".join(f'"{n}"' for n in g)])] = p
        for f in concurrent.futures.as_completed(parts):
            name, (code, text) = parts[f].name, f.result()
            passed = re.search(r"^All tests passed \((\d+) assertions? in (\d+) test cases?\)", text, re.MULTILINE)
            if code == 0 and passed:
                done[name][0] += int(passed[1])
                done[name][1] += int(passed[2])
            else:
                bad[name].append(f"{text}\n(exit {code})")
            left[name] -= 1
            if left[name] > 0:
                continue
            print(f"{name}: ran\n{heads[name]}", flush=True)
            if not bad[name] and done[name][1] == count[name]:
                print(f"All tests passed ({done[name][0]} assertions in {done[name][1]} test cases)", flush=True)
                continue
            sys.stdout.buffer.write("\n".join(bad[name]).encode() + b"\n")
            sys.stdout.flush()
            if not bad[name]:
                print(f"error: {name} ran {done[name][1]} of its {count[name]} tests", file=sys.stderr, flush=True)
            print(f"error: {name} failed", file=sys.stderr, flush=True)
            failed.append(name)
    return failed


# --- steps --------------------------------------------------------------------------------------

class Build:
    """One run of build.py: the compiler, the options, and what the steps share."""

    def __init__(self, opts: Options) -> None:
        self.opts = opts
        self.compiler = compilers.make(self.text("compiler") or "clang", self.text("target"))
        self.cpu = self.text("cpu") or ("baseline" if self.foreign() else "native")
        self.levels = self.compiler.levels(self.cpu)
        self.level = self.text("level") or self.levels[-1]
        self.host = self.compiler.levels("native") if not self.foreign() else self.levels
        self.run = opts.get("run") is not False
        if self.run and not self.compiler.runs_here():
            print("note: the target is another system: its programs are built, not run", flush=True)
            self.run = False
        args = opts.get("args")
        self.words: list[str] = args if isinstance(args, list) else []
        self.pargs = split_args(self.text("pargs") or "")
        self.check()

    def text(self, name: str) -> str | None:
        value = self.opts.get(name)
        return value if isinstance(value, str) else None

    def foreign(self) -> bool:
        """Whether the target has another kind of CPU than this machine."""
        target = self.text("target")
        return target is not None and not target.startswith(("native", "x86_64"))

    def check(self) -> None:
        """Fails on a CPU that this machine can't run, or a level that the target CPU lacks (owner
        2026-12-05: defaults follow this machine; explicit values must run here)."""
        if not self.foreign():
            for name in ("cpu", "bench-cpu", "bench-scalar-cpu"):
                cpu = self.text(name)
                if cpu is not None and self.compiler.levels(cpu)[-1] not in self.host:
                    fail(f"-D{name}={cpu}: this machine lacks {self.compiler.levels(cpu)[-1]} (it has up to {self.host[-1]})")
        if self.level not in self.levels:
            fail(f"-Dlevel={self.level}: the target CPU ({self.cpu}) lacks it (it has up to {self.levels[-1]})")

    def macros(self, level: str) -> tuple[str, ...]:
        """The level's and the fast options' macros. -Dfast-trig=false defines it as 0, which keeps
        quality trigonometry with -Dfast-simd."""
        out = [f"VECMATH_{level.upper()}=1"]
        if "fast-trig" in self.opts:
            out.append(f"VECMATH_FAST_TRIG={1 if self.opts['fast-trig'] else 0}")
        if self.opts.get("fast-simd"):
            out.append("VECMATH_FAST_SIMD=1")
        return tuple(out)

    def mode(self, default: str) -> str:
        mode = self.text("optimize") or default
        if self.compiler.name == "msvc" and mode in ("safe", "small"):
            print(f"note: MSVC has no {mode} mode; building with the release flags", file=sys.stderr)
        return mode

    def named(self) -> tuple[bool, list[str], list[str]]:
        """A named step's words: whether to list (-l first), the names (the first word, split at
        commas), and the rest for the programs."""
        if not self.words:
            return False, [], self.pargs
        if self.words[0] in ("-l", "--list"):
            return True, [], self.words[1:]
        return False, [n.strip() for n in self.words[0].split(",") if n.strip()], self.words[1:] + self.pargs

    # --- tests ---

    def test_program(self, step: str, name: str, level: str, cpu: str, source: str = "", default_mode: str = "debug") -> Program:
        """A test program for the level: every test, or one source's. ASan's go in a folder apart, so
        that they can be built and run beside the others."""
        if self.opts.get("asan"):
            step += "-asan"
        c, mode = self.compiler, self.mode(default_mode)
        headers = source.startswith("test/single_headers/")
        plain = Settings(cpu=cpu, mode=mode, tests=True, strict=headers, asan=self.opts.get("asan") is True)
        macros = self.macros(level) + (("STYX_MEM_POISON=1",) if self.opts.get("mem-poison") else ())
        label = f"{name} ({mode}, level {level}, {cpu})"
        if not c.split_tests or headers:
            return Program(c, step, name, [source or "test/tests.cpp"], settings(plain, macros), label=label)
        # Catch is an object of its own, the same for every level and layer. All tests are the layers'
        # objects, so that they compile in parallel.
        catch = Settings(cpu=cpu, mode=mode, tests=True, asan=plain.asan)
        key = hashlib.sha256(repr((catch, self.text("target"))).encode()).hexdigest()[:8]
        shared = [Object(c, "test/catch.cpp", BUILD / c.name / "catch" / f"catch-{key}.obj", catch)]
        macros += ("STYX_TEST_CATCH_APART=1",)
        if source:
            return Program(c, step, name, [source], settings(plain, macros), shared, label)
        layers = [f"test/layers/{l}.cpp" for l in test_layers()]
        return Program(c, step, name, layers, settings(plain, macros + ("STYX_TEST_PART=1",)), shared, label)

    def tests(self, step: str, builds: list[tuple[str, str, str]], run: bool = True) -> None:
        """Builds a test program per (name's ending, level, CPU), or with a layer that layer's, then
        runs them at the same time. Goes on after a failure, and fails at the end if any did."""
        layer = self.text("layer")
        name = f"test-{layer}" if layer else "test"
        source = f"test/layers/{layer}.cpp" if layer else ""
        self.finish_tests([self.test_program(step, name + ending, level, cpu, source) for ending, level, cpu in builds], run, True)

    def finish_tests(self, programs: list[Program], run: bool = True, catch: bool = False) -> None:
        """catch: they are Catch programs, whose tests can run side by side (not with arguments)."""
        failed = [p.name for p in build_all(programs)]
        if run and self.run:
            built = [p for p in programs if p.name not in failed]
            failed += run_tests(built) if catch and not self.pargs else run_at_once(built, self.pargs)
        if failed:
            fail(f"failed: {', '.join(failed)}")

    def install(self) -> None:
        self.tests("test", [("", self.level, self.cpu)], run=False)

    def test(self) -> None:
        if self.opts.get("needed"):
            self.test_needed()
            return
        self.tests("test", [("", self.level, self.cpu)])

    def test_needed(self) -> None:
        """The layers whose code has changed since their tests last passed here, each at the levels
        that show the change (tools/needed.py). With -Dlevel or -Dlevels at those only."""
        layers = [l] if (l := self.text("layer")) else test_layers()
        levels = [self.level] if self.text("level") else self.levels
        if picked := self.text("levels"):
            levels = [l for l in self.levels if l in picked.split(",")]
            if len(levels) != len(picked.split(",")):
                fail(f"-Dlevels={picked}: the target CPU has {', '.join(self.levels)}")

        def program(layer: str, level: str) -> Program:
            return self.test_program("test-all", f"test-{layer}-{level}", level, self.cpu, f"test/layers/{layer}.cpp")

        builds = {v: program(layers[0], v).objects[0].settings for v in levels}
        kind = repr((self.text("target"), self.text("level"), self.text("levels"), sorted(builds.items())))
        path = needed.record_file(self.compiler, kind)
        passed = needed.load(path)
        state = needed.State(self.compiler, layers, builds)
        programs: dict[str, list[Program]] = {}
        for layer in layers:
            run, why = needed.needed(state, layer, passed.get(layer))
            if run:
                more = f" and {len(why) - 4} more" if len(why) > 4 else ""
                print(f"needed: {layer} at {', '.join(run)} ({', '.join(why[:4])}{more})", flush=True)
                programs[layer] = [program(layer, v) for v in run]
        if not programs:
            print("needed: nothing, no code has changed since the tests last passed", flush=True)
            return
        every = [p for ps in programs.values() for p in ps]
        failed = [p.name for p in build_all(every)]
        if self.run:
            built = [p for p in every if p.name not in failed]
            failed += run_at_once(built, self.pargs) if self.pargs else run_tests(built)
            if not self.pargs:  # with arguments they may have run only some of the tests
                passed |= {l: state.record(l) for l, ps in programs.items() if not {p.name for p in ps} & set(failed)}
                needed.save(path, passed)
        if failed:
            fail(f"failed: {', '.join(failed)}")

    def test_all(self) -> None:
        self.tests("test-all", [(f"-{l}", l, self.cpu) for l in self.levels])

    def test_min_cpu(self) -> None:
        levels = self.levels if self.foreign() else LEVELS
        self.tests("test-min-cpu", [(f"-min-{l}", l, self.compiler.oldest_cpu(l)) for l in levels])

    def test_headers(self) -> None:
        """Every source in test/single_headers/ (one single header or a mix each), at -Dlevel and at
        scalar, and styx.h at every level. A source checks that its headers compile alone, without
        warnings, and hold every layer they should."""
        few = list(dict.fromkeys([self.level, "scalar"]))
        self.finish_tests([
            self.test_program("test-headers", f"{src.stem}-{level}", level, self.cpu, f"test/single_headers/{src.name}")
            for src in sorted((ROOT / "test" / "single_headers").glob("*.cpp"))
            for level in (self.levels if src.stem == "styx" else few)
        ])

    def validate(self) -> None:
        """The validations for -Dlevel, release unless an optimize mode is given."""
        listing, names, rest = self.named()
        if not listing and not names and self.run:
            fail("validate needs a name: python build.py validate <name>[,<name>...]; python build.py validate -l lists them")
        p = self.test_program("validate", "validations", self.level, self.cpu, "validations/validations.cpp", "fast")
        if build_all([p]):
            fail("validations: the build failed")
        if self.run:
            run_program(p, ["-l"] if listing else [",".join(names), *rest])

    # --- benchmarks ---

    def tool(self, step: str, name: str, source: str) -> Program:
        """A helper program (compare, the generator): always a release build for this machine."""
        return Program(self.compiler, step, name, [source], Settings(cpu=self.cpu))

    def pairs(self) -> tuple[list[tuple[str, str, str]], str]:
        """The (level, its CPU, the scalar build's CPU) that the bench-* steps compare, and a title
        that says so: each level is built for its oldest CPU, next to scalar code for the same CPU,
        where the compiler has the same instructions for the scalar code as the level's code uses.
        -Dbench-cpu and -Dbench-scalar-cpu choose other CPUs. Levels that the bench CPU or this
        machine lacks are left out, and named."""
        bench_cpu, scalar_cpu = self.text("bench-cpu"), self.text("bench-scalar-cpu")
        mode = self.mode("fast")
        out: list[tuple[str, str, str]] = []
        skipped = ""
        for l in ARM64_LEVELS if self.foreign() else LEVELS[1:]:
            cpu = bench_cpu or self.compiler.oldest_cpu(l)
            if l not in self.compiler.levels(cpu):
                skipped += f" {l} (-Dbench-cpu lacks its instructions)"
            elif l not in self.host:
                skipped += f" {l} (this machine lacks its instructions)"
            else:
                out.append((l, cpu, scalar_cpu or cpu))
        title = (f"SIMD levels built for {bench_cpu or 'each level' + chr(39) + 's oldest CPU'}, "
                 f"scalar code built for {scalar_cpu or 'the same CPU as the level'}"
                 + (f", {mode} builds" if mode != "fast" else "") + (f"; left out:{skipped}" if skipped else ""))
        return out, title

    def bench_program(self, step: str, level: str, cpu: str, includes: tuple[str, ...] = ()) -> Program:
        prefix, source, _ = BENCHES[step]
        mode = self.mode("fast")
        s = Settings(cpu=cpu, mode=mode, macros=self.macros(level), includes=includes, favor=self.text("favor") or "",
                     listing=step == "bench-simd-paths" or self.opts.get("bench-asm") is True)
        name = f"{prefix}-{level}-{cpu}"
        return Program(self.compiler, step, name, [source], s, label=f"{step}: {name} ({mode})")

    def generated(self, step: str) -> tuple[str, ...]:
        """The folder of mixed_programs.inl, which mixed.cpp includes. The file is replaced only when
        its content changed, so an unchanged one doesn't make the programs rebuild."""
        if not self.compiler.runs_here():
            fail("bench-mixed: its generator can't run on this machine when it is built for -Dtarget")
        p = self.tool(step, "mixed-generate", "benchmarks/mixed/generate.cpp")
        if build_all([p]):
            fail("mixed-generate: the build failed")
        inl, new = p.out / "mixed_programs.inl", p.out / "mixed_programs.inl.new"
        r = subprocess.run([str(p.exe), str(new)], cwd=ROOT)
        if r.returncode != 0:
            fail(f"mixed-generate failed (exit {r.returncode})")
        if inl.exists() and inl.read_bytes() == new.read_bytes():
            new.unlink()
        else:
            os.replace(new, inl)
        changed_at.cache_clear()
        return (str(p.out),)

    def benches(self, steps: list[str], args: list[str]) -> None:
        """Builds every program of the steps first, so that no compile shares the CPU with a timed
        run. Then each step's run one after another (a scalar build that several levels share runs
        once), and compare puts their results side by side."""
        pairs, title = self.pairs()
        plans: list[tuple[str, Program, dict[str, Program], list[str]]] = []
        for step in steps:
            includes = self.generated(step) if step == "bench-mixed" else ()
            order: list[str] = []
            programs: dict[str, Program] = {}
            for level, level_cpu, scalar_cpu in pairs:
                for l, cpu in ((level, level_cpu), ("scalar", scalar_cpu)):
                    p = self.bench_program(step, l, cpu, includes)
                    order.append(p.name)
                    programs.setdefault(p.name, p)
            plans.append((step, self.tool(step, "compare", "benchmarks/simd_paths/compare.cpp"), programs, order))
        failed = build_all([p for _, compare, programs, _ in plans for p in (compare, *programs.values())])
        if failed:
            fail(f"failed: {', '.join(p.name for p in failed)}")
        if not self.run:
            return
        for step, compare, programs, order in plans:
            for p in programs.values():
                run_program(p, args, stdout=p.out / f"{p.name}.txt")
            files = [str(compare.out / f"{name}.txt") for name in order]
            r = subprocess.run([str(compare.exe), *files, "--title", BENCHES[step][2] + title], cwd=ROOT)
            if r.returncode != 0:
                fail(f"{step}: compare failed (exit {r.returncode})")

    def bench(self) -> None:
        self.benches(["bench-simd-paths", "bench-mixed", "bench-chains"], [])

    def bench_simd_paths(self) -> None:
        self.benches(["bench-simd-paths"], [])

    def bench_mixed(self) -> None:
        self.benches(["bench-mixed"], [])

    def bench_chains(self) -> None:
        self.benches(["bench-chains"], [])

    def simulate(self) -> None:
        """The simulations named, then --runs <n>; not part of bench: it runs what it is told to."""
        listing, names, rest = self.named()
        if listing:
            pairs, _ = self.pairs()
            if not pairs:
                fail("simulate: no level this machine can run")
            p = self.bench_program("simulate", pairs[-1][0], pairs[-1][1])
            if build_all([p]):
                fail("simulate: the build failed")
            run_program(p, ["-l"])
            return
        if not names and self.run:
            fail("simulate needs a name: python build.py simulate <name>[,<name>...] [--runs <n>]; python build.py simulate -l lists them")
        self.benches(["simulate"], [",".join(names), *rest])

    # --- explorations ---

    def explore(self) -> None:
        """The explorations named (their programs.json entries, in file order), with the rest of the
        words as their arguments. An entry is one program per level it lists (<name>-<level>, with
        VECMATH_<LEVEL> unless level_macro is false), or one without levels (<name>); always a
        release build. cpu: target (-Dcpu, default this machine) or oldest (each level's oldest CPU;
        without levels, that of the target's highest); -Dprogram-cpu sets it for every entry.
        min_level: the entry is skipped when the target CPU lacks that level."""
        listing, names, rest = self.named()
        if listing:
            print("Explorations (python build.py explore <name>[,<name>...] [program arguments]; all builds every one):")
            for name, entries in EXPLORATIONS.items():
                print(f"  {name:<28} {entries[0]['description']}")
            return
        if not names:
            fail("explore needs a name: python build.py explore <name>[,<name>...] [program arguments]; python build.py explore -l lists them")
        if "all" in names:
            names = list(EXPLORATIONS)
        for n in names:
            if n not in EXPLORATIONS:
                fail(f"no exploration named {n}; python build.py explore -l lists them")
        programs = [p for n in dict.fromkeys(names) for e in EXPLORATIONS[n] for p in self.exploration(n, e)]
        failed = [p.name for p in build_all(programs)]
        if self.run:
            failed += run_each([p for p in programs if p.name not in failed], rest)
        if failed:
            fail(f"failed: {', '.join(failed)}")

    def exploration(self, name: str, entry: dict[str, object]) -> list[Program]:
        if entry.get("min_level", "scalar") not in self.levels:
            print(f"{name}: skipped (the target CPU, {self.cpu}, lacks {entry['min_level']})")
            return []
        oldest = (self.text("program-cpu") or entry.get("cpu", "target")) == "oldest"
        levels = str_list(entry, "levels")
        out: list[Program] = []
        for l in levels or [""]:
            if l in ARM64_LEVELS and not self.foreign() or l in LEVELS[1:] and self.foreign():
                continue  # another kind of CPU's level
            if l and oldest and l not in self.host:
                continue
            macros = [f"VECMATH_{l.upper()}=1"] if l and entry.get("level_macro", True) is not False else []
            macros += [m if "=" in m else f"{m}=1" for m in str_list(entry, "macros")]
            s = Settings(cpu=self.compiler.oldest_cpu(l or self.levels[-1]) if oldest else self.cpu, macros=tuple(macros),
                         favor=self.text("favor") or "", listing=True)
            out.append(Program(self.compiler, name, f"{name}-{l}" if l else name, [str(entry["source"])], s))
        return out


def settings(s: Settings, macros: tuple[str, ...]) -> Settings:
    return Settings(cpu=s.cpu, mode=s.mode, macros=macros, tests=s.tests, strict=s.strict, asan=s.asan)


# Each benchmark's program name, source and the start of its title.
BENCHES: dict[str, tuple[str, str, str]] = {
    "bench-simd-paths": ("bench", "benchmarks/simd_paths/simd_paths.cpp", ""),
    "bench-mixed": ("mixed", "benchmarks/mixed/mixed.cpp", "Mixed programs. "),
    "bench-chains": ("chains", "benchmarks/chains/chains.cpp", "Kernels. "),
    "simulate": ("simulation", "benchmarks/simulation/simulation.cpp", "Simulations. "),
}

STEP_FUNCS: dict[str, Callable[[Build], None]] = {
    "install": Build.install,
    "test": Build.test,
    "test-all": Build.test_all,
    "test-min-cpu": Build.test_min_cpu,
    "test-headers": Build.test_headers,
    "bench": Build.bench,
    "bench-simd-paths": Build.bench_simd_paths,
    "bench-mixed": Build.bench_mixed,
    "bench-chains": Build.bench_chains,
    "simulate": Build.simulate,
    "validate": Build.validate,
    "explore": Build.explore,
}

# Every step: name -> (function, description), filled by add_steps().
STEPS: dict[str, tuple[Callable[[Build], None], str]] = {}

# The explorations: programs.json's programs by name (entries sharing a name go in file order).
EXPLORATIONS: dict[str, list[dict[str, object]]] = {}


# --- programs.json --------------------------------------------------------------------------------

PROGRAM_FIELDS = {"step", "description", "source", "levels", "level_macro", "cpu", "min_level", "macros", "kit"}
OPTION_FIELDS = {"name", "type", "values", "default", "help", "compilers"}
STEP_FIELDS = {"step", "group", "description", "builds", "kit"}
# The benchmark kit's entry on a step or program (tools/kit reads it; this only checks it).
KIT_FIELDS = {"size", "seconds", "args", "options", "asm"}
KIT_SIZES = ("small", "medium", "large", "full")

# programs.json, as load_spec() read it: "options", "steps" and "programs" lists.
Spec = dict[str, list[dict[str, object]]]


def load_spec() -> Spec:
    """programs.json's options, steps and programs, checked, and OPTIONS filled from its options."""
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
        if kind == "release":
            continue
        values = o.get("values")
        shape: str | list[str] = [str(v) for v in values] if kind == "enum" and isinstance(values, list) else str(kind)
        OPTIONS[str(o["name"])] = (shape, f"{o['help']} (default: {o['default']})")
        if "compilers" in o:
            OPTION_COMPILERS[str(o["name"])] = str_list(o, "compilers")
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


def add_steps(spec: Spec) -> None:
    """Fills STEPS with the descriptions from programs.json, and EXPLORATIONS."""
    for e in spec["steps"]:
        name = str(e["step"])
        if name not in STEP_FUNCS:
            fail(f"programs.json: step {name} has no function in build.py")
        STEPS[name] = (STEP_FUNCS[name], str(e["description"]))
    if set(STEPS) != set(STEP_FUNCS):
        fail(f"programs.json: steps missing: {', '.join(sorted(set(STEP_FUNCS) - set(STEPS)))}")
    for p in spec["programs"]:
        name = str(p["step"])
        if name in STEPS:
            fail(f"programs.json: exploration {name} has a step's name")
        EXPLORATIONS.setdefault(name, []).append(p)


# --- the build reference in tools/README.md (python build.py readme [--check]) -------------------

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
    """What a programs.json step builds, for tools/README.md: its levels and CPU, or its minimum level."""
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
    """The generated markdown between tools/README.md's <!-- build:<part> --> markers."""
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
    lines += ["**The explorations, by name** (`python build.py explore <name>`)", "",
              "| Name | What it does | Builds |", "|---|---|---|"]
    lines += [f"| `{step}` | {cell(str(entries[0]['description']))} | {cell(program_builds(entries))} |"
              for step, entries in programs.items()]
    lines.append("")
    return "\n".join(lines).rstrip()


def readme(spec: Spec, check: bool) -> int:
    """Writes the generated parts of tools/README.md (between <!-- build:<part> --> and
    <!-- /build:<part> -->), or with check tells whether they are up to date."""
    path = ROOT / "tools" / "README.md"
    text = path.read_text(encoding="utf-8")
    new = text
    for part in README_PARTS:
        begin, end = f"<!-- build:{part} -->", f"<!-- /build:{part} -->"
        if new.count(begin) != 1 or new.count(end) != 1:
            fail(f"tools/README.md: needs one {begin} and one {end}")
        head, rest = new.split(begin)
        new = f"{head}{begin}\n{readme_part(spec, part)}\n{end}{rest.split(end, 1)[1]}"
    if check:
        if new != text:
            print("tools/README.md: the build reference is out of date; run python build.py readme")
            return 1
        print("tools/README.md: the build reference is up to date")
        return 0
    if new != text:
        path.write_bytes(new.encode("utf-8"))
        print("tools/README.md: build reference updated")
    else:
        print("tools/README.md: build reference already up to date")
    return 0


def update_single_headers() -> None:
    try:
        for name in single_header.write_all():
            print(f"single_headers/{name}: regenerated from src/", flush=True)
    except single_header.SingleHeaderError as e:
        fail(f"{e} (or build with -Dsingle-header=false)")


def main(argv: list[str], compiler: str = "clang") -> int:
    """compiler: the one to use when -Dcompiler names none (zig.py and msvc.py give theirs)."""
    # Keep our lines in order with the output of the programs we run.
    if isinstance(sys.stdout, io.TextIOWrapper):
        sys.stdout.reconfigure(line_buffering=True)
    try:
        spec = load_spec()
        add_steps(spec)
        if argv[:1] == ["readme"]:
            if argv[1:] not in ([], ["--check"]):
                fail("usage: python build.py readme [--check]")
            return readme(spec, check=argv[1:] == ["--check"])
        steps, opts = parse_args([f"-Dcompiler={compiler}", *argv])
        if opts.get("help"):
            print_help()
            return 0
        if opts.get("list-steps"):
            print_steps()
            return 0
        for s in steps:
            if s not in STEPS:
                fail(f"no such step: {s} (python build.py -l lists them)")
        if sys.platform == "darwin":
            fail("on macOS use macos.py")
        build = Build(opts)
        if opts.get("single-header") is not False:
            update_single_headers()
        for s in steps or ["install"]:
            STEPS[s][0](build)
        return 0
    except BuildError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
