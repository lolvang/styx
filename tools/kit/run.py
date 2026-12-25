"""Runs styx's benchmark kit on this computer and packs the results into one archive.

    python tools/kit/run.py [--size=small|medium|large|full] [--compiler=clang|msvc|gcc] [--cpu=N] [--dirty] [--list]

The kit is every step and program in programs.json with a kit entry, up to the chosen size (the
sizes nest; full, the default, is everything). The compilers are clang and MSVC on Windows, clang
and gcc on Linux. Each builds them twice: every level for its oldest CPU, as styx's own benchmark
runs are built, and every level for this CPU (clang's native target, gcc's -march=native, MSVC's
/arch of this CPU's highest level and /favor of its vendor). After each
build the programs run one after another, pinned to one of the fastest cores, and the asm of
their marked functions is extracted (tools/kit/asm.py).

The building is done by zig build (clang), python msvc.py (MSVC) and
tools/linux/gcc_build.py (gcc), with -Drun=false and the
CPU options; the bench-* steps then run through the same command, pinned, so their output is the
one styx's own runs save. The explorations' programs run directly, one output file each.

Everything goes to build/kit/<name>/, packed into build/kit/<name>.tar.xz:

    machine.json                      this computer: CPU, features, caches, OS, compilers, commit
    run.log                           each build and run: command, exit code, seconds
    <compiler>/<oldest|native>/build.txt          the build commands' output (compiler errors)
    <compiler>/<oldest|native>/<step>.txt         a bench-* step's whole output
    <compiler>/<oldest|native>/<program>.txt      an exploration program's output
    <compiler>/<oldest|native>/asm/<program>.kit.asm

The checkout must be a git clone without local changes, so every archive matches a commit; --dirty
runs anyway and machine.json records the changed files. A step that fails to build or a program
that fails is logged and the run goes on; run.log ends with the list of what failed.

The archive holds no user name, host name or path. Nothing is sent anywhere: the tester sends the
archive themselves. Standard library only, like msvc.py.
"""

import sys

if sys.version_info < (3, 10):
    sys.exit("error: the kit needs Python 3.10 or later")

import argparse
import ctypes
import datetime
import json
import os
import platform
import re
import shutil
import subprocess
import tarfile
import time
from pathlib import Path
from typing import NoReturn

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import asm  # noqa: E402  tools/kit/asm.py
import msvc as styx_build  # noqa: E402  msvc.py: programs.json, levels, Visual Studio

WINDOWS = sys.platform == "win32"
DARWIN = sys.platform == "darwin"
EXE = ".exe" if WINDOWS else ""
SIZES = styx_build.KIT_SIZES
BUILDS = ("oldest", "native")
LEVELS = styx_build.LEVELS
# The features (zig's names) that decide styx's levels and its memory paths, as machine.json lists them.
KEY_FEATURES = ["sse4_2", "ssse3", "avx", "avx2", "fma", "bmi2", "avx512f", "avx512bw", "avx512cd",
                "avx512dq", "avx512vl", "ermsb", "fsrm"]
MACOS_KEY_FEATURES = ["AdvSIMD", "FEAT_FP16", "FEAT_DotProd", "FEAT_FHM", "FEAT_SME", "FEAT_SME2"]


def fail(msg: str) -> NoReturn:
    print(f"error: {msg}", file=sys.stderr)
    sys.exit(1)


def out_text(cmd: list[str]) -> str:
    """The command's output, or nothing when it fails or isn't installed."""
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, cwd=ROOT)
    except OSError:
        return ""
    return r.stdout.strip() if r.returncode == 0 else ""


# --- the kit's entries ----------------------------------------------------------------------------

class Entry:
    """A step (bench-*) or program (exploration) with a kit entry."""

    def __init__(self, spec: dict[str, object], bench: bool) -> None:
        kit = spec["kit"]
        assert isinstance(kit, dict)
        self.step = str(spec["step"])
        self.bench = bench
        self.spec = spec
        self.size = str(kit["size"])
        self.seconds = int(kit["seconds"])
        self.args = [str(a) for a in kit.get("args", [])]
        self.options = [str(o) for o in kit.get("options", [])]
        asm_texts = kit.get("asm", [])
        self.asm = None if asm_texts is False else asm.DEFAULT_MATCH + [str(t) for t in asm_texts]

    def programs(self, levels: list[str]) -> list[str]:
        """An exploration's program names, as build.zig and msvc.py name them, for the levels
        this computer has; none when it lacks the entry's min_level."""
        min_level = self.spec.get("min_level")
        if isinstance(min_level, str) and min_level not in levels:
            return []
        entry_levels = [str(l) for l in self.spec.get("levels", [])]
        if not entry_levels:
            return [self.step]
        return [f"{self.step}-{l}" for l in entry_levels if l in levels]


def kit_entries(size: str) -> list[Entry]:
    """The entries up to size, smallest size first, in programs.json's order within a size."""
    spec = styx_build.load_spec()
    entries = [Entry(s, True) for s in spec["steps"] if "kit" in s]
    entries += [Entry(p, False) for p in spec["programs"] if "kit" in p]
    entries = [e for e in entries if SIZES.index(e.size) <= SIZES.index(size)]
    return sorted(entries, key=lambda e: SIZES.index(e.size))


# --- this computer --------------------------------------------------------------------------------

def sysctl_str(name: str) -> str:
    return out_text(["sysctl", "-n", name])


def sysctl_int(name: str) -> int:
    s = sysctl_str(name)
    return int(s) if s.isdigit() else 0


def macos_native() -> tuple[str, list[str]]:
    """Apple Silicon native CPU name and ARM64 features via sysctl."""
    probes = {
        "AdvSIMD": "hw.optional.AdvSIMD",
        "neon": "hw.optional.neon",
        "FEAT_FP16": "hw.optional.arm.FEAT_FP16",
        "FEAT_DotProd": "hw.optional.arm.FEAT_DotProd",
        "FEAT_FHM": "hw.optional.arm.FEAT_FHM",
        "FEAT_BF16": "hw.optional.arm.FEAT_BF16",
        "FEAT_I8MM": "hw.optional.arm.FEAT_I8MM",
        "FEAT_SME": "hw.optional.arm.FEAT_SME",
        "FEAT_SME2": "hw.optional.arm.FEAT_SME2",
        "FEAT_SME2p1": "hw.optional.arm.FEAT_SME2p1",
    }
    feats = [k for k, key in probes.items() if sysctl_int(key) != 0]
    return "native", feats


def macos_topology() -> tuple[list[Core], list[dict[str, object]]]:
    """Cores (grouped by Apple Silicon perf levels) and caches via sysctl."""
    cores: list[Core] = []
    nlevels = sysctl_int("hw.nperflevels")
    cpu_idx = 0
    if nlevels > 0:
        for lv in range(nlevels):
            n = sysctl_int(f"hw.perflevel{lv}.physicalcpu")
            eff = nlevels - 1 - lv  # perflevel0 is P/Super cores (highest efficiency class)
            for _ in range(n):
                cores.append(Core([cpu_idx], eff, eff))
                cpu_idx += 1
    if not cores:
        n = max(1, sysctl_int("hw.physicalcpu"))
        cores = [Core([i], 0, 0) for i in range(n)]
    line = sysctl_int("hw.cachelinesize") or 128
    caches: list[dict[str, object]] = []
    for lv in range(max(1, nlevels)):
        prefix = f"hw.perflevel{lv}." if nlevels > 0 else "hw."
        l1i = sysctl_int(prefix + "l1icachesize")
        l1d = sysctl_int(prefix + "l1dcachesize")
        l2 = sysctl_int(prefix + "l2cachesize")
        if l1i:
            caches.append({"level": 1, "type": "instruction", "kib": l1i // 1024, "line": line})
        if l1d:
            caches.append({"level": 1, "type": "data", "kib": l1d // 1024, "line": line})
        if l2:
            caches.append({"level": 2, "type": "unified", "kib": l2 // 1024, "line": line})
    return cores, caches


def zig_native() -> tuple[str, list[str]]:
    """zig's name for this CPU and its feature list (zig targets, .native.cpu)."""
    text = out_text(["zig", "targets"])
    i = text.find(".native = .{")
    m = re.search(r'\.cpu = \.\{\s*\.arch = "[^"]*",\s*\.name = "([^"]+)",\s*\.features = \.\{([^}]*)\}', text[i:]) if i >= 0 else None
    if not m:
        fail("zig targets gave no native CPU")
    return m.group(1), re.findall(r'"([^"]+)"', m.group(2))


def levels_of(features: list[str]) -> list[str]:
    """styx's levels the CPU has, as build.zig's cpuHasLevel decides them."""
    f = set(features)
    tests = {"scalar": [], "v1": ["sse2"], "v2": ["sse4_2", "ssse3"], "avx": ["avx"], "v3": ["avx2", "fma"],
             "v4": ["avx512f", "avx512bw", "avx512cd", "avx512dq", "avx512vl"]}
    if platform.machine().lower() in ("arm64", "aarch64"):
        return ["scalar", "neon"] if "neon" in f else ["scalar"]
    return [l for l in LEVELS if all(t in f for t in tests[l])]


class Core:
    """A core: its logical CPUs, its efficiency class (0 for an E core on hybrid chips) and its
    rank among the cores of that class (the OS's preferred cores rank higher)."""

    def __init__(self, cpus: list[int], efficiency: int, rank: int) -> None:
        self.cpus = cpus
        self.efficiency = efficiency
        self.rank = rank


def windows_topology() -> tuple[list[Core], list[dict[str, object]]]:
    """Cores (with their logical CPUs in group 0, efficiency class and preferred-core rank) and
    caches, from GetLogicalProcessorInformationEx and GetSystemCpuSetInformation."""
    k32 = ctypes.WinDLL("kernel32", use_last_error=True)
    size = ctypes.c_uint32(0)
    k32.GetLogicalProcessorInformationEx(0xFFFF, None, ctypes.byref(size))
    buf = ctypes.create_string_buffer(size.value)
    if not k32.GetLogicalProcessorInformationEx(0xFFFF, buf, ctypes.byref(size)):
        fail("GetLogicalProcessorInformationEx failed")
    raw = buf.raw
    u8 = lambda o: raw[o]
    u16 = lambda o: int.from_bytes(raw[o:o + 2], "little")
    u32 = lambda o: int.from_bytes(raw[o:o + 4], "little")
    u64 = lambda o: int.from_bytes(raw[o:o + 8], "little")
    cores: list[Core] = []
    caches: list[dict[str, object]] = []
    o = 0
    while o < size.value:
        kind, length = u32(o), u32(o + 4)
        if kind == 0:  # RelationProcessorCore: Flags, EfficiencyClass, 20 reserved, GroupCount, GROUP_AFFINITY[]
            mask, group = u64(o + 32), u16(o + 40)
            if group == 0:
                cores.append(Core([c for c in range(64) if mask >> c & 1], u8(o + 9), 0))
        elif kind == 2:  # RelationCache: Level, Associativity, LineSize, CacheSize, Type, ...
            ctype = ["unified", "instruction", "data", "trace"][u32(o + 16)] if u32(o + 16) < 4 else "?"
            caches.append({"level": u8(o + 8), "type": ctype, "kib": u32(o + 12) // 1024, "line": u16(o + 10)})
        o += length
    # SYSTEM_CPU_SET_INFORMATION: Size, Type, Id, Group, LogicalProcessorIndex, CoreIndex,
    # LastLevelCacheIndex, NumaNodeIndex, EfficiencyClass, AllFlags, SchedulingClass: the
    # preferred-core ranking (CPPC), higher is faster.
    k32.GetSystemCpuSetInformation(None, 0, ctypes.byref(size), None, 0)
    buf = ctypes.create_string_buffer(size.value)
    if k32.GetSystemCpuSetInformation(buf, size, ctypes.byref(size), None, 0):
        raw = buf.raw
        rank: dict[int, int] = {}
        o = 0
        while o < size.value:
            if u16(o + 12) == 0:
                rank[u8(o + 14)] = u8(o + 20)
            o += u32(o)
        for c in cores:
            c.rank = max(rank.get(cpu, 0) for cpu in c.cpus)
    return cores, caches


def linux_topology() -> tuple[list[Core], list[dict[str, object]]]:
    """Cores (their logical CPUs, ranked by maximum frequency, then by the preferred-core ranking
    where the driver gives one) and caches, from sysfs."""
    base = Path("/sys/devices/system/cpu")
    allowed = os.sched_getaffinity(0)
    by_core: dict[str, list[int]] = {}
    freq: dict[str, int] = {}
    pref: dict[str, int] = {}
    for d in sorted(base.glob("cpu[0-9]*"), key=lambda p: int(p.name[3:])):
        cpu = int(d.name[3:])
        if cpu not in allowed:
            continue
        sib = d / "topology" / "thread_siblings_list"
        key = sib.read_text().strip() if sib.exists() else str(cpu)
        by_core.setdefault(key, []).append(cpu)
        f = d / "cpufreq" / "cpuinfo_max_freq"
        freq[key] = max(freq.get(key, 0), int(f.read_text()) if f.exists() else 0)
        for r in (d / "cpufreq" / "amd_pstate_prefcore_ranking", d / "acpi_cppc" / "highest_perf"):
            if r.exists():
                pref[key] = max(pref.get(key, 0), int(r.read_text()))
                break
    # Rank: the core's maximum frequency, then its preferred-core ranking. Efficiency classes
    # aren't known on Linux (one class).
    cores = [Core(cpus, 0, freq[k] * 1000 + pref.get(k, 0)) for k, cpus in by_core.items()]
    caches: list[dict[str, object]] = []
    seen: set[tuple[str, str]] = set()
    for idx in sorted(base.glob("cpu[0-9]*/cache/index[0-9]*")):
        try:
            shared = (idx / "shared_cpu_list").read_text().strip()
            level = (idx / "level").read_text().strip()
            ctype = (idx / "type").read_text().strip().lower()
            if (shared + level, ctype) in seen:
                continue
            seen.add((shared + level, ctype))
            s = (idx / "size").read_text().strip()
            kib = int(s[:-1]) * (1024 if s.endswith("M") else 1) if s[-1] in "KM" else int(s) // 1024
            caches.append({"level": int(level), "type": ctype, "kib": kib,
                           "line": int((idx / "coherency_line_size").read_text())})
        except (OSError, ValueError):
            continue
    return cores, caches


def cache_summary(caches: list[dict[str, object]]) -> list[dict[str, object]]:
    """The caches grouped by level, type and size, with how many of each."""
    counts: dict[tuple[object, ...], int] = {}
    for c in caches:
        key = (c["level"], c["type"], c["kib"], c["line"])
        counts[key] = counts.get(key, 0) + 1
    return [{"level": k[0], "type": k[1], "kib": k[2], "line": k[3], "count": n} for k, n in sorted(counts.items(), key=lambda kv: (kv[0][0], str(kv[0][1])))]


def cpu_identity() -> dict[str, object]:
    """Vendor, name, family, model and stepping."""
    if WINDOWS:
        import winreg
        key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DESCRIPTION\System\CentralProcessor\0")
        name = str(winreg.QueryValueEx(key, "ProcessorNameString")[0]).strip()
        vendor = str(winreg.QueryValueEx(key, "VendorIdentifier")[0]).strip()
        ident = str(winreg.QueryValueEx(key, "Identifier")[0])
        nums = {k.lower(): int(v) for k, v in re.findall(r"(Family|Model|Stepping) (\d+)", ident)}
    elif DARWIN:
        name = sysctl_str("machdep.cpu.brand_string") or platform.processor() or "Apple Silicon"
        vendor = "Apple"
        nums = {}
    else:
        info: dict[str, str] = {}
        for line in Path("/proc/cpuinfo").read_text().splitlines():
            if ":" in line:
                k, v = line.split(":", 1)
                info.setdefault(k.strip(), v.strip())
            elif info:
                break
        name, vendor = info.get("model name", "?"), info.get("vendor_id", "?")
        nums = {k: int(info[f]) for k, f in (("family", "cpu family"), ("model", "model"), ("stepping", "stepping")) if info.get(f, "").isdigit()}
    return {"vendor": vendor, "name": name, **nums}


def cpu_slug(name: str) -> str:
    """The CPU's directory name, as the brain's bench.mjs makes it."""
    s = re.sub(r"\(r\)|\(tm\)|\d+-core processor|processor|cpu", "", name.lower())
    return re.sub(r"[^a-z0-9]+", "-", s).strip("-")


def os_info() -> dict[str, str]:
    if WINDOWS:
        return {"system": "Windows", "release": platform.release(), "version": platform.version()}
    if DARWIN:
        ver = platform.mac_ver()[0]
        return {"system": "Darwin", "release": platform.release(), "distribution": f"macOS {ver}" if ver else "macOS"}
    pretty = ""
    osr = Path("/etc/os-release")
    if osr.exists():
        m = re.search(r'^PRETTY_NAME="?([^"\n]*)', osr.read_text(), re.M)
        pretty = m.group(1) if m else ""
    return {"system": platform.system(), "release": platform.release(), "distribution": pretty}


# --- pinning ----------------------------------------------------------------------------------------

def choose_cpu(cores: list[Core]) -> int:
    """The first logical CPU of the best-ranked core of the fastest class, avoiding the core of
    CPU 0 (which takes most interrupts) when another ranks as high."""
    best = max((c.efficiency, c.rank) for c in cores)
    fast = [c for c in cores if (c.efficiency, c.rank) == best]
    pick = next((c for c in fast if 0 not in c.cpus), fast[0])
    return pick.cpus[0]


class Pin:
    """Pins this process to one CPU while running the programs; the commands it starts inherit
    the affinity. Building runs unpinned."""

    def __init__(self, cpu: int) -> None:
        self.cpu = cpu
        if WINDOWS:
            self.k32 = ctypes.WinDLL("kernel32", use_last_error=True)
            self.k32.GetCurrentProcess.restype = ctypes.c_void_p
            self.k32.SetProcessAffinityMask.argtypes = [ctypes.c_void_p, ctypes.c_size_t]
            self.k32.GetProcessAffinityMask.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_size_t), ctypes.POINTER(ctypes.c_size_t)]
            proc, system = ctypes.c_size_t(), ctypes.c_size_t()
            self.k32.GetProcessAffinityMask(self.k32.GetCurrentProcess(), ctypes.byref(proc), ctypes.byref(system))
            self.all: object = proc.value
        elif DARWIN:
            self.all = None
        else:
            self.all = os.sched_getaffinity(0)

    def __enter__(self) -> "Pin":
        if WINDOWS:
            if not self.k32.SetProcessAffinityMask(self.k32.GetCurrentProcess(), 1 << self.cpu):
                fail(f"cannot pin to CPU {self.cpu}")
        elif not DARWIN:
            os.sched_setaffinity(0, {self.cpu})
        return self

    def __exit__(self, *_: object) -> None:
        if WINDOWS:
            self.k32.SetProcessAffinityMask(self.k32.GetCurrentProcess(), self.all)
        elif not DARWIN:
            os.sched_setaffinity(0, self.all)  # type: ignore[arg-type]


# --- the run ----------------------------------------------------------------------------------------

class Run:
    def __init__(self, out: Path, cpu: int, levels: list[str], native_name: str, vendor: str) -> None:
        self.out = out
        self.pin = Pin(cpu)
        self.levels = levels
        self.native_name = native_name
        self.vendor = vendor
        self.log = (out / "run.log").open("w", encoding="utf-8", newline="\n")
        self.failed: list[str] = []

    def note(self, text: str) -> None:
        stamp = datetime.datetime.now().strftime("%H:%M:%S")
        print(f"[{stamp}] {text}", flush=True)
        self.log.write(f"{stamp} {text}\n")
        self.log.flush()

    def command(self, compiler: str, step: str) -> list[str]:
        """The build command of a step: zig build, msvc.py or gcc_build.py."""
        return self.command_of(compiler, [step], set())

    def command_of(self, compiler: str, steps: list[str], explorations: set[str]) -> list[str]:
        """The build command of steps, the explorations among them as explore -Dnames=..."""
        names = [s for s in steps if s in explorations]
        args = [s for s in steps if s not in explorations] + (["explore", "-Dnames=" + ",".join(names)] if names else [])
        if DARWIN and compiler == "clang":
            return [sys.executable, "macos.py", *args]
        if compiler == "clang":
            return ["zig", "build", *args]
        script = "msvc.py" if compiler == "msvc" else "tools/linux/gcc_build.py"
        return [sys.executable, script, *args]

    def build_dir(self, compiler: str) -> Path:
        return ROOT / "build" / ("apple-clang" if DARWIN and compiler == "clang" else compiler)

    def build_options(self, compiler: str, build: str) -> list[str]:
        if DARWIN and compiler == "clang":
            cpu = "apple-m1" if build == "oldest" else "native"
            return [f"-Dbench-cpu={cpu}", f"-Dcpu={cpu}"]
        if build == "oldest":
            return ["-Dprogram-cpu=oldest"]
        opts = ["-Dbench-cpu=native", "-Dprogram-cpu=target"]
        favor = {"GenuineIntel": "INTEL64", "AuthenticAMD": "AMD64"}.get(self.vendor)
        if compiler == "msvc" and favor:
            opts.append(f"-Dfavor={favor}")
        return opts

    def execute(self, what: str, cmd: list[str], output: Path, append: bool = False, counts: bool = True) -> bool:
        """Runs cmd from the repo root with its output to the file (appended to it for the
        builds), and logs it. A failure goes on the failed list unless counts is false."""
        start = time.perf_counter()
        output.parent.mkdir(parents=True, exist_ok=True)
        with output.open("ab" if append else "wb") as f:
            if append:
                f.write(f"\n==== {' '.join(cmd)}\n".encode())
                f.flush()
            rc = subprocess.run(cmd, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT).returncode
        secs = time.perf_counter() - start
        self.log.write(f"    command: {' '.join(cmd)}\n")
        self.note(f"{what}: {exit_text(rc)}, {secs:.1f} s" + (f" (see {output.relative_to(self.out).as_posix()})" if rc and append else ""))
        if rc != 0 and counts:
            self.failed.append(what)
        return rc == 0

    def bench_programs(self, compiler: str, build: str, step: str) -> list[Path]:
        """The programs a bench-* step built for this build: their names end in the CPU."""
        if DARWIN and compiler == "clang":
            cpus = {"apple-m1"} if build == "oldest" else {"native"}
        else:
            cpus = set(styx_build.LEVEL_CPU.values()) if build == "oldest" else {self.native_name if compiler == "clang" else "native"}
        d = self.build_dir(compiler) / step
        return sorted(p for p in d.glob(f"*{EXE}") if p.is_file() and p.suffix == EXE and any(p.stem.endswith("-" + c) for c in cpus)) if d.is_dir() else []

    def one_build(self, compiler: str, build: str, entries: list[Entry]) -> None:
        """Builds the entries, runs them pinned, then extracts their asm."""
        opts = self.build_options(compiler, build)
        dest = self.out / compiler / build
        log = dest / "build.txt"  # the build commands' output, with the compilers' errors
        steps = list(dict.fromkeys(e.step for e in entries))
        explorations = {e.step for e in entries if not e.bench}
        self.note(f"== {compiler}, {build} build: building {len(steps)} steps")
        built: set[str] = set()
        if compiler == "clang" and not DARWIN:
            extra = [o for e in entries for o in e.options]
            # A failure here only means a step failed: the one-by-one builds below say which.
            if self.execute(f"{compiler} {build} build", [*self.command_of(compiler, steps, explorations), "-Drun=false", *opts, *extra], log, True, False):
                built = set(steps)
            else:
                # One failing step fails the whole build: build them one by one to keep the others.
                for s in steps:
                    if self.execute(f"{compiler} {build} build {s}", [*self.command_of(compiler, [s], explorations), "-Drun=false", *opts, *extra], log, True):
                        built.add(s)
        else:
            for s in steps:
                extra = [o for e in entries if e.step == s for o in e.options]
                if self.execute(f"{compiler} {build} build {s}", [*self.command_of(compiler, [s], explorations), "-Drun=false", *opts, *extra], log, True):
                    built.add(s)
        self.note(f"== {compiler}, {build} build: running, pinned to CPU {self.pin.cpu}")
        with self.pin:
            for e in entries:
                if e.step not in built:
                    self.note(f"{compiler} {build} {e.step}: not run, its build failed")
                    continue
                if e.bench:
                    jobs = ["-j1"] if (compiler == "clang" and not DARWIN) else []
                    self.execute(f"{compiler} {build} {e.step}", [*self.command(compiler, e.step), *opts, *e.options, *jobs],
                                 dest / f"{e.step}.txt")
                    continue
                for name in e.programs(self.levels):
                    exe = self.build_dir(compiler) / e.step / f"{name}{EXE}"
                    if not exe.is_file():
                        self.note(f"{compiler} {build} {name}: not built")
                        self.failed.append(f"{compiler} {build} {name}")
                        continue
                    self.execute(f"{compiler} {build} {name}", [str(exe), *e.args], dest / f"{name}.txt")
        self.note(f"== {compiler}, {build} build: asm of the marked functions")
        for e in entries:
            if e.step not in built or e.asm is None:
                continue
            exes = self.bench_programs(compiler, build, e.step) if e.bench else [
                self.build_dir(compiler) / e.step / f"{n}{EXE}" for n in e.programs(self.levels)]
            for exe in exes:
                if not exe.is_file():
                    continue
                try:
                    asm.extract(exe, e.asm, dest / "asm")
                except SystemExit:
                    self.note(f"{compiler} {build} asm of {exe.name}: failed")
                    self.failed.append(f"asm {compiler} {build} {exe.name}")
        self.note(f"== {compiler}, {build} build: done")


def exit_text(rc: int) -> str:
    """An exit code as text: Windows' crash codes in hex (0xC0000005), Linux's signals by number."""
    if rc < 0:
        return f"killed by signal {-rc}"
    return f"exit 0x{rc:08X}" if rc > 255 else f"exit {rc}"


def toolchains(wanted: list[str]) -> dict[str, str]:
    """The compilers to use, with their versions; stops with what to install when one is missing."""
    found: dict[str, str] = {}
    if "clang" in wanted:
        if DARWIN:
            cc = out_text(["clang++", "--version"]).splitlines()[0] if shutil.which("clang++") else ""
            if not cc:
                fail("clang++ not found: install Xcode Command Line Tools (xcode-select --install)")
            found["clang"] = cc
        else:
            zig = out_text(["zig", "version"]) if shutil.which("zig") else ""
            if not zig:
                fail("zig not found: install zig 0.17.1 (https://ziglang.org/download/) and put it on PATH")
            found["clang"] = f"zig {zig}"
    if "msvc" in wanted:
        if not WINDOWS:
            fail("MSVC builds only on Windows")
        try:
            env = styx_build.msvc_env()
            found["msvc"] = f"MSVC {env.get('VCToolsVersion', '?').strip()}"
        except SystemExit:
            fail("Visual Studio's C++ build tools not found (vswhere); install them or run with --compiler=clang")
    if "gcc" in wanted:
        if WINDOWS or DARWIN:
            fail("gcc builds only on Linux")
        gcc = out_text(["g++", "-dumpfullversion"]) if shutil.which("g++") else ""
        if not gcc:
            fail("g++ not found; install it (Debian, Ubuntu: sudo apt install g++) or run with --compiler=clang")
        found["gcc"] = f"g++ {gcc}"
    if not WINDOWS and not shutil.which("objdump"):
        fail("objdump not found; install binutils:\n"
             "    sudo apt install binutils      # Debian, Ubuntu\n"
             "    sudo dnf install binutils      # Fedora\n"
             "    sudo pacman -S binutils        # Arch")
    return found


def print_sizes(passes: int) -> None:
    spec_entries = kit_entries("full")
    print(f"Kit sizes, each with the ones before it. Seconds are one pass on our computer (clang, oldest-CPU builds);")
    print(f"a run makes {passes} passes (compilers x 2 builds) and builds first, so expect several times that.")
    total = 0
    for size in SIZES:
        part = [e for e in spec_entries if e.size == size]
        total += sum(e.seconds for e in part)
        print(f"\n{size}: about {total * passes / 60:.0f} minutes of runs")
        for e in part:
            print(f"    {e.step:28} {e.seconds:4} s")


def pack(out: Path) -> Path:
    """The results as one .tar.xz: LZMA over the whole archive at once, so the many similar asm
    listings share their patterns. A small run's 73 MB packs to 3 MB (zip's deflate: 8 MB) in about
    15 s. Windows' own tar, 7-Zip and Linux's tar unpack it."""
    archive = out.parent / f"{out.name}.tar.xz"
    print(f"\nPacking {archive.name} ...", flush=True)
    with tarfile.open(archive, "w:xz") as t:
        t.add(out, arcname=out.name)
    return archive


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--size", choices=SIZES, default="full", help="how much to run (default: full)")
    ap.add_argument("--compiler", choices=["clang", "msvc", "gcc"], action="append",
                    help="only this compiler (repeatable; default: clang and MSVC on Windows, clang and gcc on Linux)")
    ap.add_argument("--cpu", type=int, help="the logical CPU to pin to (default: one of the fastest cores)")
    ap.add_argument("--dirty", action="store_true", help="run although the checkout has local changes (or isn't a git clone)")
    ap.add_argument("--list", action="store_true", help="print the sizes with their steps and our times, and stop")
    args = ap.parse_args()
    compilers = args.compiler or (["clang", "msvc"] if WINDOWS else (["clang"] if DARWIN else ["clang", "gcc"]))
    if args.list:
        print_sizes(len(compilers) * len(BUILDS))
        return

    commit = out_text(["git", "rev-parse", "HEAD"])
    # Not out_text: the status lines start with a space, which stripping would lose.
    status = subprocess.run(["git", "status", "--porcelain"], capture_output=True, text=True, cwd=ROOT) if commit else None
    changes = [l for l in status.stdout.splitlines() if l.strip()] if status else []
    if not args.dirty and (not commit or changes):
        fail("the results must match a commit: " + ("this isn't a git clone" if not commit else
             "the checkout has local changes:\n    " + "\n    ".join(changes[:20]))
             + "\nCheck out a clean commit, or run with --dirty to run anyway.")
    if WINDOWS:
        # No error dialogs from a crashing program (they would stop the run until someone clicks):
        # SEM_FAILCRITICALERRORS | SEM_NOGPFAULTERRORBOX | SEM_NOOPENFILEERRORBOX, inherited by the
        # programs the run starts. A crash is logged with its exit code instead.
        ctypes.WinDLL("kernel32").SetErrorMode(0x0001 | 0x0002 | 0x8000)
    found = toolchains(compilers)
    entries = kit_entries(args.size)
    if DARWIN:
        native_name, features = macos_native()
        levels = ["scalar", "neon"]
        cores, caches = macos_topology()
        key_features = MACOS_KEY_FEATURES
    else:
        native_name, features = zig_native()
        levels = levels_of(features)
        cores, caches = windows_topology() if WINDOWS else linux_topology()
        key_features = KEY_FEATURES
    cpu = args.cpu if args.cpu is not None else choose_cpu(cores)
    ident = cpu_identity()
    now = datetime.datetime.now()
    name = f"styx-results-{cpu_slug(str(ident['name']))}-{now:%Y%m%d-%H%M}"
    out = ROOT / "build" / "kit" / name
    if out.exists():
        shutil.rmtree(out)
    out.mkdir(parents=True)

    classes: dict[str, int] = {}
    for c in cores:
        classes[str(c.efficiency)] = classes.get(str(c.efficiency), 0) + 1
    machine = {
        "kit": {"size": args.size, "compilers": compilers, "builds": list(BUILDS), "pinned_cpu": cpu,
                "started": now.isoformat(timespec="seconds")},
        "cpu": {**ident, "zig_name": native_name, "levels": levels[1:],
                "features": {f: f in features for f in key_features},
                "cores": len(cores), "threads": sum(len(c.cpus) for c in cores),
                "core_classes": classes if len(classes) > 1 else {},
                "caches": cache_summary(caches), "all_features": sorted(features)},
        "os": os_info(),
        "styx": {"commit": commit, "local_changes": [c[3:] for c in changes]},
        "compilers": found,
        "python": platform.python_version(),
    }
    (out / "machine.json").write_text(json.dumps(machine, indent=2) + "\n", encoding="utf-8", newline="\n")
    print(json.dumps({k: v for k, v in machine.items() if k != "cpu"} | {"cpu": {k: v for k, v in machine["cpu"].items() if k != "all_features"}}, indent=2))
    print(f"\nKit size {args.size}: {len(entries)} steps, {', '.join(compilers)}, builds {', '.join(BUILDS)}; "
          f"pinned to CPU {cpu}. Please leave the computer otherwise idle.\n")

    run = Run(out, cpu, levels, native_name, str(ident["vendor"]))
    run.note(f"kit {args.size}, styx {machine['styx']['commit'][:12]}, CPU {ident['name']}, pinned to CPU {cpu}")
    for compiler in compilers:
        for build in BUILDS:
            run.one_build(compiler, build, entries)
    run.note("failed: " + (", ".join(run.failed) if run.failed else "nothing"))
    run.log.close()
    archive = pack(out)
    print(f"\nThe results: {archive}\nmachine.json (printed above) is what it says about this computer. "
          f"Please send the archive back; nothing has been sent.")


if __name__ == "__main__":
    main()
