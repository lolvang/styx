"""gcc build of styx's benchmarks and explorations on Linux, with build.zig's steps and options.

    python3 tools/linux/gcc_build.py <step> [options...]       e.g. bench-chains -Dbench-cpu=native
    python3 tools/linux/gcc_build.py explore hull-lean small

The steps are the bench-* steps (bench-simd-paths, bench-mixed, bench-chains), simulate and
explore, which take names as msvc.py does (or -Dnames). The options are build.zig's, in zig's
syntax, as far as they apply to those steps: -Drun, -Dpargs, -Dnames, -Dbench-cpu,
-Dbench-scalar-cpu, -Dprogram-cpu; a CPU is native or a level's oldest CPU by zig's name
(x86_64_v3). Programs and their output go to build/gcc/<step>/ (an exploration's to
build/gcc/<name>/), named as build.zig names them, so they line up with build/clang/.

It runs on a Linux machine with g++ (the benchmark kit, tools/kit/run.py, uses it there). The
flags are those of gcc-bench.sh: zig's ReleaseFast C++ flags (-O2, NDEBUG, frame pointers kept, no
stack protector) plus -ffp-contract=off, which the library needs with gcc (see gcc-tests.sh).
sandybridge gets -mtune=generic, as there. A program is rebuilt when its flags changed or a source
file under src/, benchmarks/ or explorations/ is newer than it. Standard library only.
"""

import concurrent.futures
import os
import shutil
import subprocess
import sys
from pathlib import Path
from typing import NoReturn

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
import msvc as B  # noqa: E402  msvc.py: programs.json, the option parser, levels

OUT = ROOT / "build" / "gcc"
GXX = ["g++", "-std=c++17", "-O2", "-DNDEBUG", "-fno-omit-frame-pointer", "-fno-stack-protector",
       "-ffp-contract=off", "-pthread"]
# gcc's -march for zig's CPU names (the levels' oldest CPUs).
MARCH = {"x86_64": ["-march=x86-64"], "x86_64_v2": ["-march=x86-64-v2"],
         "sandybridge": ["-march=sandybridge", "-mtune=generic"], "x86_64_v3": ["-march=x86-64-v3"],
         "x86_64_v4": ["-march=x86-64-v4"], "native": ["-march=native"]}
BENCH = {  # step: (program prefix, source, title)
    "bench-simd-paths": ("bench", "benchmarks/simd_paths/simd_paths.cpp", ""),
    "bench-mixed": ("mixed", "benchmarks/mixed/mixed.cpp", "Mixed programs. "),
    "bench-chains": ("chains", "benchmarks/chains/chains.cpp", "Kernels. "),
    "simulate": ("simulation", "benchmarks/simulation/simulation.cpp", "Simulations. "),
}


def fail(msg: str) -> NoReturn:
    print(f"error: {msg}", file=sys.stderr)
    sys.exit(1)


def host_levels() -> list[str]:
    """styx's levels this machine has, from /proc/cpuinfo (as gcc-bench.sh decides them)."""
    flags: set[str] = set()
    for line in Path("/proc/cpuinfo").read_text().splitlines():
        if line.startswith("flags"):
            flags = set(line.split(":", 1)[1].split())
            break
    levels = ["scalar", "v1"]
    for level, need in (("v2", "ssse3 sse4_1 sse4_2 popcnt"), ("avx", "avx"), ("v3", "avx2 fma bmi1 bmi2 f16c movbe"),
                        ("v4", "avx512f avx512bw avx512cd avx512dq avx512vl")):
        if not set(need.split()) <= flags:
            break
        levels.append(level)
    return levels


def cpu_levels(cpu: str) -> list[str]:
    """The levels a CPU has: native is this machine's."""
    if cpu == "native":
        return host_levels()
    if cpu not in MARCH:
        fail(f"unknown CPU for gcc: {cpu} (use native, {', '.join(c for c in MARCH if c != 'native')})")
    top = max((l for l in B.LEVELS if B.LEVEL_CPU[l] == cpu), key=B.LEVELS.index)
    return B.LEVELS[: B.LEVELS.index(top) + 1]


_newest = 0.0


def newest_source() -> float:
    """The newest modification time of the sources the programs are built from."""
    global _newest
    if not _newest:
        for d in ("src", "benchmarks", "explorations"):
            for root, _, files in os.walk(ROOT / d):
                for f in files:
                    _newest = max(_newest, os.path.getmtime(os.path.join(root, f)))
    return _newest


class Job:
    def __init__(self, out: Path, name: str, source: str, flags: list[str]) -> None:
        self.exe = out / name
        self.name = name
        self.cmd = [*GXX, *flags, str(ROOT / source), "-o", str(self.exe)]

    def build(self) -> bool:
        """Builds the program unless it is up to date; prints what it did."""
        stamp = self.exe.with_name(self.exe.name + ".flags")
        line = " ".join(self.cmd)
        if (self.exe.exists() and stamp.exists() and stamp.read_text() == line
                and self.exe.stat().st_mtime >= newest_source()):
            print(f"{self.name}: up to date", flush=True)
            return True
        self.exe.parent.mkdir(parents=True, exist_ok=True)
        r = subprocess.run(self.cmd, capture_output=True, text=True)
        if r.returncode != 0:
            print(f"{self.name}: failed\n{r.stderr}", file=sys.stderr, flush=True)
            return False
        stamp.write_text(line)
        print(f"{self.name}: built", flush=True)
        return True


def build_all(jobs: list[Job]) -> list[Job]:
    """Builds the jobs in parallel; returns the failed ones."""
    with concurrent.futures.ThreadPoolExecutor(os.cpu_count() or 4) as pool:
        ok = list(pool.map(Job.build, jobs))
    return [j for j, good in zip(jobs, ok) if not good]


def run(exe: Path, args: list[str], stdout: Path | None = None) -> None:
    with (stdout.open("w") if stdout else open(os.devnull, "w")) as f:
        r = subprocess.run([str(exe), *args], cwd=ROOT, stdout=f if stdout else None)
    if r.returncode != 0:
        fail(f"{exe.name} failed (exit {r.returncode})")


def bench(step: str, opts: B.Options) -> None:
    """A bench-* step, as build.zig makes it: per level a build for -Dbench-cpu (default: the
    level's oldest CPU) and a scalar build for -Dbench-scalar-cpu (default: the same CPU), run one
    after another, then compare."""
    prefix, source, title = BENCH[step]
    bench_cpu = B.opt_str(opts, "bench-cpu")
    scalar_cpu = B.opt_str(opts, "bench-scalar-cpu")
    host = host_levels()
    out = OUT / step
    pairs: list[tuple[str, str, str]] = []
    skipped = ""
    for l in B.BENCH_LEVELS:
        cpu = bench_cpu or B.LEVEL_CPU[l]
        if l not in cpu_levels(cpu):
            skipped += f" {l} (-Dbench-cpu lacks its instructions)"
        elif l not in host:
            skipped += f" {l} (this machine lacks its instructions)"
        else:
            pairs.append((l, cpu, scalar_cpu or cpu))
    oldest = "each level's oldest CPU"
    title += (f"g++ {gcc_version()} -O2. SIMD levels built for {bench_cpu or oldest}, "
              f"scalar code built for {scalar_cpu or 'the same CPU as the level'}" + (f"; left out:{skipped}" if skipped else ""))
    extra: list[str] = []
    if step == "bench-mixed":
        gen = Job(out, "mixed-generate", "benchmarks/mixed/generate.cpp", [])
        if build_all([gen]):
            fail("mixed-generate failed")
        inl = out / "mixed_programs.inl"
        new = out / "mixed_programs.inl.new"
        run(gen.exe, [str(new)])
        if inl.exists() and inl.read_bytes() == new.read_bytes():
            new.unlink()
        else:
            os.replace(new, inl)
        extra = [f"-I{out}"]
    jobs: dict[str, Job] = {"compare": Job(out, "compare", "benchmarks/simd_paths/compare.cpp", [])}
    order: list[str] = []
    for level, level_cpu, s_cpu in pairs:
        for l, cpu in ((level, level_cpu), ("scalar", s_cpu)):
            name = f"{prefix}-{l}-{cpu}"
            order.append(name)
            jobs.setdefault(name, Job(out, name, source, MARCH[cpu] + [f"-DVECMATH_{l.upper()}=1"] + extra))
    failed = build_all(list(jobs.values()))
    if failed:
        fail(f"failed: {', '.join(j.name for j in failed)}")
    if not B.runs(opts):
        return
    args: list[str] = []
    if step == "simulate":
        args = B.opts_args(opts)
        if not args and B.runs(opts):
            fail("simulate needs a name: tools/linux/gcc_build.py simulate <name>[,<name>...] [--runs <n>]")
    done: set[str] = set()
    for name in order:
        if name not in done:
            run(jobs[name].exe, args, out / f"{name}.txt")
            done.add(name)
    r = subprocess.run([str(jobs["compare"].exe), *[str(out / f"{n}.txt") for n in order], "--title", title], cwd=out)
    if r.returncode != 0:
        fail(f"{step}: compare failed (exit {r.returncode})")


def gcc_version() -> str:
    return subprocess.run(["g++", "-dumpfullversion"], capture_output=True, text=True).stdout.strip()


def programs(step: str, entries: list[dict[str, object]], opts: B.Options, args: list[str]) -> None:
    """A programs.json step, as build.zig's addPrograms makes it (see msvc.py's run_programs)."""
    host = host_levels()
    jobs: list[Job] = []
    for p in entries:
        min_level = p.get("min_level")
        if isinstance(min_level, str) and min_level not in host:
            print(f"{step}: skipped (this machine lacks {min_level})")
            continue
        cpu = B.opt_str(opts, "program-cpu") or str(p.get("cpu", "target"))
        macros = [f"-D{m}" for m in B.str_list(p, "macros")]
        levels = B.str_list(p, "levels")
        if not levels:
            jobs.append(Job(OUT / step, step, str(p["source"]), MARCH[B.LEVEL_CPU[host[-1]] if cpu == "oldest" else "native"] + macros))
        for l in levels:
            if l not in host:
                continue
            level_macro = [f"-DVECMATH_{l.upper()}"] if p.get("level_macro", True) is not False else []
            jobs.append(Job(OUT / step, f"{step}-{l}", str(p["source"]), MARCH[B.LEVEL_CPU[l] if cpu == "oldest" else "native"] + level_macro + macros))
    failed = build_all(jobs)
    if B.runs(opts):
        for j in jobs:
            if j not in failed:
                print(f"{j.name}: running", flush=True)
                run(j.exe, args)
    if failed:
        fail(f"failed: {', '.join(j.name for j in failed)}")


def main(argv: list[str]) -> int:
    if not shutil.which("g++"):
        fail("g++ not found")
    spec = B.load_spec()
    steps, opts = B.parse_args(argv)
    if not steps:
        fail(f"name a step: {', '.join([*BENCH, 'explore'])}")
    for step in steps:
        if step in BENCH:
            bench(step, opts)
            continue
        if step != "explore":
            fail(f"no step {step} for gcc (the bench-* steps, simulate and explore)")
        listing, names, rest = B.named_args(opts)
        explorations = dict.fromkeys(str(p["step"]) for p in spec["programs"])
        if listing:
            for n in explorations:
                print(n)
            continue
        if not names:
            fail("explore needs a name: tools/linux/gcc_build.py explore <name>[,<name>...] [program arguments]")
        for n in dict.fromkeys(names):
            if n not in explorations:
                fail(f"no exploration named {n}")
            programs(n, [p for p in spec["programs"] if p["step"] == n], opts, rest)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
