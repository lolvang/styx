"""Apple clang++ build driver for styx on macOS (Apple Silicon).

    python3 macos.py test                              build and run the test suite
    python3 macos.py test -Doptimize=release           release tests
    python3 macos.py test -Dmem-poison -Dasan          tests with arena poisoning and ASan
    python3 macos.py test-headers                      build and run every single_headers/ test
    python3 macos.py validate -l                       list validations
    python3 macos.py validate hull-grid,mem-copy       run validations
    python3 macos.py explore -l                        list explorations
    python3 macos.py explore address-space             build and run an exploration
    python3 macos.py bench-chains                      run a benchmark (when SIMD level exists)

Before building, the single headers in single_headers/ are regenerated from src/
(tools/single_header.py); pass -Dsingle-header=false to skip regeneration.
Outputs go to build/apple-clang/<step>/. Standard library only.
"""

from __future__ import annotations

import concurrent.futures
import json
import os
import shlex
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any, NoReturn

from tools import single_header

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "build" / "apple-clang"
NAMED_STEPS = ("explore", "validate", "simulate")
ARM64_LEVELS = ("scalar",)  # Phase 3 adds "neon"
VALID_CPUS = ("native", "apple-m1", "apple-m2", "apple-m3", "apple-m4")


def fail(msg: str) -> NoReturn:
    print(f"macos.py: error: {msg}", file=sys.stderr)
    sys.exit(1)


def clang_version() -> str:
    r = subprocess.run(["clang++", "--version"], capture_output=True, text=True)
    return r.stdout.splitlines()[0].strip() if r.stdout else "clang++"


def load_spec() -> dict[str, Any]:
    return json.loads((ROOT / "programs.json").read_text(encoding="utf-8"))


_newest: float = 0.0


def newest_source() -> float:
    global _newest
    if not _newest:
        for d in ("src", "single_headers", "test", "validations", "benchmarks", "explorations"):
            p = ROOT / d
            if not p.exists():
                continue
            for root, _, files in os.walk(p):
                for f in files:
                    mt = os.path.getmtime(os.path.join(root, f))
                    if mt > _newest:
                        _newest = mt
    return _newest


def reset_newest_source() -> None:
    global _newest
    _newest = 0.0


def level_macro(level: str) -> str:
    return f"-DVECMATH_{level.upper()}=1"


def cpu_flags(cpu: str) -> list[str]:
    if cpu not in VALID_CPUS:
        fail(f"unknown cpu '{cpu}' (expected one of {', '.join(VALID_CPUS)})")
    return [f"-mcpu={cpu}"]


def optimize_flags(mode: str, asan: bool = False) -> list[str]:
    flags = ["-std=c++17", "-g"]
    if mode in ("debug", "Debug"):
        flags += ["-O0"]
    elif mode in ("release-safe", "ReleaseSafe"):
        flags += ["-O2", "-fsanitize=undefined"]
    elif mode in ("release", "fast", "ReleaseFast"):
        flags += ["-O3", "-DNDEBUG"]
    else:
        fail(f"unknown optimize mode '{mode}' (use debug, release-safe, or release)")
    if asan:
        flags += ["-fsanitize=address", "-fno-omit-frame-pointer"]
    return flags


class Job:
    def __init__(self, out_dir: Path, name: str, source: str, flags: list[str]) -> None:
        self.exe = out_dir / name
        self.name = name
        self.cmd = ["clang++", *flags, str(ROOT / source), "-o", str(self.exe)]

    def build(self) -> bool:
        stamp = self.exe.with_name(self.exe.name + ".flags")
        line = " ".join(self.cmd)
        if (
            self.exe.exists()
            and stamp.exists()
            and stamp.read_text(encoding="utf-8") == line
            and self.exe.stat().st_mtime >= newest_source()
        ):
            print(f"{self.name}: up to date", flush=True)
            return True
        self.exe.parent.mkdir(parents=True, exist_ok=True)
        r = subprocess.run(self.cmd, capture_output=True, text=True)
        if r.returncode != 0:
            print(f"{self.name}: failed\n{r.stderr}", file=sys.stderr, flush=True)
            return False
        if r.stderr:
            print(r.stderr, file=sys.stderr, end="", flush=True)
        stamp.write_text(line, encoding="utf-8")
        print(f"{self.name}: built", flush=True)
        return True


def build_all(jobs: list[Job]) -> list[Job]:
    with concurrent.futures.ThreadPoolExecutor(os.cpu_count() or 4) as pool:
        ok = list(pool.map(Job.build, jobs))
    return [j for j, good in zip(jobs, ok) if not good]


def run_exe(exe: Path, args: list[str], stdout: Path | None = None) -> None:
    if stdout is not None:
        with stdout.open("w", encoding="utf-8") as f:
            r = subprocess.run([str(exe), *args], cwd=ROOT, stdout=f)
    else:
        r = subprocess.run([str(exe), *args], cwd=ROOT)
    if r.returncode != 0:
        fail(f"{exe.name} failed (exit {r.returncode})")


def parse_args(argv: list[str]) -> tuple[str, dict[str, str], list[str]]:
    step: str | None = None
    opts: dict[str, str] = {}
    rest: list[str] = []
    after_dd = False
    for a in argv:
        if after_dd:
            rest.append(a)
            continue
        if a == "--":
            after_dd = True
            continue
        if a.startswith("-D"):
            kv = a[2:]
            if "=" in kv:
                k, v = kv.split("=", 1)
                opts[k] = v
            else:
                opts[kv] = "true"
            continue
        if step is None:
            step = a
        else:
            rest.append(a)
    if step is None:
        step = "test"
    if "pargs" in opts:
        rest = shlex.split(opts["pargs"]) + rest
    return step, opts, rest


def opt_bool(opts: dict[str, str], name: str, default: bool) -> bool:
    if name not in opts:
        return default
    v = opts[name].lower()
    if v in ("true", "1", "yes", "on"):
        return True
    if v in ("false", "0", "no", "off"):
        return False
    fail(f"-D{name}: expected true or false, got '{opts[name]}'")


def common_macros(opts: dict[str, str]) -> list[str]:
    macros: list[str] = []
    if "fast-trig" in opts:
        macros.append(f"-DVECMATH_FAST_TRIG={1 if opt_bool(opts, 'fast-trig', False) else 0}")
    if opt_bool(opts, "fast-simd", False):
        macros.append("-DVECMATH_FAST_SIMD=1")
    if opt_bool(opts, "mem-poison", False):
        macros.append("-DSTYX_MEM_POISON=1")
    return macros


def update_single_headers(opts: dict[str, str]) -> None:
    if not opt_bool(opts, "single-header", True):
        return
    try:
        changed = single_header.write_all()
        for name in changed:
            print(f"single_headers/{name}: regenerated from src/", flush=True)
        if changed:
            reset_newest_source()
    except single_header.SingleHeaderError as e:
        fail(f"{e} (or pass -Dsingle-header=false)")


def cmd_test(opts: dict[str, str], rest: list[str]) -> None:
    level = opts.get("level", ARM64_LEVELS[-1])
    if level not in ARM64_LEVELS:
        fail(f"level '{level}' not available on ARM64 yet (available: {', '.join(ARM64_LEVELS)})")
    cpu = opts.get("cpu", "native")
    mode = opts.get("optimize", "debug")
    asan = opt_bool(opts, "asan", False)
    flags = optimize_flags(mode, asan) + cpu_flags(cpu) + [level_macro(level)] + common_macros(opts)
    job = Job(OUT / "test", f"test-{level}", "test/tests.cpp", flags)
    if build_all([job]):
        fail("test build failed")
    if opt_bool(opts, "run", True):
        run_exe(job.exe, rest)


def cmd_test_headers(opts: dict[str, str]) -> None:
    level = opts.get("level", ARM64_LEVELS[-1])
    if level not in ARM64_LEVELS:
        fail(f"level '{level}' not available on ARM64 yet (available: {', '.join(ARM64_LEVELS)})")
    cpu = opts.get("cpu", "native")
    mode = opts.get("optimize", "debug")
    asan = opt_bool(opts, "asan", False)
    base_flags = optimize_flags(mode, asan) + cpu_flags(cpu) + common_macros(opts)
    levels = [level] if level == "scalar" else [level, "scalar"]
    jobs: list[Job] = []
    for src in sorted((ROOT / "test" / "single_headers").glob("*.cpp")):
        for l in levels:
            jobs.append(
                Job(
                    OUT / "test-headers",
                    f"{src.stem}-{l}",
                    f"test/single_headers/{src.name}",
                    base_flags + [level_macro(l)],
                )
            )
    failed = build_all(jobs)
    if failed:
        fail(f"test-headers failed to build: {', '.join(j.name for j in failed)}")
    if opt_bool(opts, "run", True):
        for j in jobs:
            run_exe(j.exe, [])


def cmd_validate(opts: dict[str, str], rest: list[str]) -> None:
    level = opts.get("level", ARM64_LEVELS[-1])
    if level not in ARM64_LEVELS:
        fail(f"level '{level}' not available on ARM64 yet (available: {', '.join(ARM64_LEVELS)})")
    cpu = opts.get("cpu", "native")
    mode = opts.get("optimize", "release")
    asan = opt_bool(opts, "asan", False)
    flags = optimize_flags(mode, asan) + cpu_flags(cpu) + [level_macro(level)] + common_macros(opts)
    job = Job(OUT / "validate", f"validations-{level}", "validations/validations.cpp", flags)
    if build_all([job]):
        fail("validations build failed")
    if not opt_bool(opts, "run", True):
        return
    if not rest:
        fail("validate needs a name or -l: python3 macos.py validate <name>[,<name>...] | -l")
    run_exe(job.exe, rest)


def cmd_explore(spec: dict[str, Any], opts: dict[str, str], rest: list[str]) -> None:
    explorations = dict.fromkeys(str(p["step"]) for p in spec["programs"])
    if rest and rest[0] in ("-l", "--list"):
        for p in spec["programs"]:
            if p["step"] in explorations:
                print(f"  {p['step']:26s} {p['description']}")
                explorations.pop(p["step"], None)
        return
    if not rest:
        fail("explore needs a name or -l: python3 macos.py explore <name>[,<name>...] [args...]")
    names = [n.strip() for n in rest[0].split(",") if n.strip()]
    pargs = rest[1:]
    cpu = opts.get("cpu", "native")
    mode = opts.get("optimize", "release")
    asan = opt_bool(opts, "asan", False)
    base_flags = optimize_flags(mode, asan) + cpu_flags(cpu) + common_macros(opts)

    jobs: list[Job] = []
    for name in names:
        if name not in explorations:
            fail(f"no exploration named '{name}'; run 'python3 macos.py explore -l'")
        for p in spec["programs"]:
            if p["step"] != name:
                continue
            min_level = p.get("min_level")
            if isinstance(min_level, str) and min_level not in ARM64_LEVELS:
                print(f"{name}: skipped (requires {min_level}, not available on ARM64)")
                continue
            macros = [f"-D{m}" for m in p.get("macros", [])]
            p_levels = [l for l in p.get("levels", []) if l in ARM64_LEVELS]
            if not p.get("levels"):
                jobs.append(Job(OUT / name, name, str(p["source"]), base_flags + macros))
            elif p_levels:
                for l in p_levels:
                    lm = [level_macro(l)] if p.get("level_macro", True) is not False else []
                    jobs.append(Job(OUT / name, f"{name}-{l}", str(p["source"]), base_flags + lm + macros))
            else:
                print(f"{name}: skipped (no ARM64 levels in {p.get('levels')})")
    failed = build_all(jobs)
    if failed:
        fail(f"explore build failed: {', '.join(j.name for j in failed)}")
    if opt_bool(opts, "run", True):
        for j in jobs:
            print(f"{j.name}: running", flush=True)
            run_exe(j.exe, pargs)


def main(argv: list[str]) -> int:
    if not shutil.which("clang++"):
        fail("clang++ not found (install Xcode Command Line Tools)")
    step, opts, rest = parse_args(argv)
    if step in ("-h", "--help", "help"):
        print(__doc__)
        return 0
    update_single_headers(opts)
    spec = load_spec()
    if step == "test":
        cmd_test(opts, rest)
    elif step == "test-headers":
        cmd_test_headers(opts)
    elif step == "validate":
        cmd_validate(opts, rest)
    elif step == "explore":
        cmd_explore(spec, opts, rest)
    else:
        fail(f"unknown step '{step}' (use test, test-headers, validate, or explore)")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
