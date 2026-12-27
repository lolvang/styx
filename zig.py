"""zig build with styx's named commands: the same command line as msvc.py, for zig build.

    python zig.py -l                                   the steps
    python zig.py test -Dlevel=v3
    python zig.py test physics                         the tests of one layer (test/layers/)
    python zig.py explore -l                           the explorations
    python zig.py explore hull-lean small              hull-lean, run with the argument small
    python zig.py explore all                          build every exploration, run none
    python zig.py explore all run                      build and run every exploration
    python zig.py validate hull-grid,mem-copy          two validations
    python zig.py simulate local-to-world --runs 5     a simulation, five runs
    python zig.py simulate all run --runs 1            every simulation, one run each
    python zig.py clean                                delete zig's cache, build nothing

explore, validate and simulate run things by name. The words after one of them are its own: -l
to list, or the names (separated by commas) and then the programs' arguments. all builds every
one without running it, all run (or run all) builds and runs every one (the arguments follow). zig 0.17's
build.zig can't see the words after `zig build <step> --` when it decides what to build, so this
script hands them over as options instead: -Dlist=true, or -Dnames=<names> and -Dpargs=<the rest>
(zig build explore -Dnames=hull-lean -Dpargs=small does the same as the second explore line).
A layer's name after test, test-all or test-min-cpu becomes -Dlayer=<name>.
Every other word, -D options and zig's own flags included, goes to zig build unchanged.

Before zig build runs, the single headers in single_headers/ are regenerated from src/
(tools/single_header.py), as msvc.py does; -Dsingle-header=false leaves them as they are.

zig never deletes anything from .zig-cache, where each compile leaves its objects, programs and
debug info. So when it holds more than CACHE_LIMIT_GB it is deleted before the build, which then
compiles anew what it needs. All of it goes at once: zig keeps a list of what it has made, and stops
with FileNotFound when only some of that is gone. Programs in build/ stay.
Standard library only.
"""

import os
import shutil
import subprocess
import sys
from pathlib import Path

from tools import single_header

ROOT = Path(__file__).resolve().parent
NAMED_STEPS = ("explore", "validate", "simulate")
TEST_STEPS = ("test", "test-all", "test-min-cpu")
CACHE = ROOT / ".zig-cache"
CACHE_LIMIT_GB = 50


def quoted(word: str) -> str:
    """A word as one part of -Dpargs, which splits at spaces: one with a space gets quotes."""
    if " " not in word and "\t" not in word:
        return word
    return f'"{word}"' if "'" in word else f"'{word}'"


def layers() -> list[str]:
    """The layers that have a test program of their own."""
    return sorted(p.stem for p in (ROOT / "test" / "layers").glob("*.cpp"))


def zig_args(argv: list[str]) -> list[str]:
    """The arguments for zig build: the named step's words turned into -Dlist, -Dnames, -Dpargs."""
    out: list[str] = []
    named: list[str] | None = None
    for a in argv:
        zig_own = a.startswith(("-D", "--release", "-j", "--summary", "--prefix", "-p")) or a == "--"
        if named is not None and not zig_own:
            named.append(a)
            continue
        if a == "--":
            continue
        if out and out[-1] in TEST_STEPS and a in layers():
            a = f"-Dlayer={a}"
        elif a.startswith("-Dlayer=") and a[len("-Dlayer="):] not in layers():
            sys.exit(f"zig.py: no tests for {a}: the layers are {', '.join(layers())}")
        out.append(a)
        if a in NAMED_STEPS:
            if named is not None:
                sys.exit("zig.py: one of explore, validate and simulate at a time")
            named = []
    if named and named[:2] == ["run", "all"]:
        named[:2] = ["all", "run"]  # run all is all run
    if named:
        if named[0] in ("-l", "--list"):
            out.append("-Dlist=true")
            named = named[1:]
        else:
            out.append(f"-Dnames={named[0]}")
            if named[0] == "all":
                # all builds every one; all run builds and runs them
                if len(named) > 1 and named[1] == "run":
                    named = named[1:]
                elif any(a.startswith("-Drun") for a in out):
                    sys.exit("zig.py: all builds only, all run builds and runs: no -Drun with it")
                else:
                    out.append("-Drun=false")
            named = named[1:]
        if named:
            if any(a.startswith("-Dpargs") for a in out):
                sys.exit("zig.py: the program arguments come after the names, not in -Dpargs as well")
            out.append("-Dpargs=" + " ".join(quoted(w) for w in named))
    return out


def update_single_headers(argv: list[str]) -> None:
    """Regenerates the single headers unless -Dsingle-header=false."""
    if "-Dsingle-header=false" in argv:
        return
    try:
        for name in single_header.write_all():
            print(f"single_headers/{name}: regenerated from src/", flush=True)
    except single_header.SingleHeaderError as e:
        sys.exit(f"zig.py: {e} (or build with -Dsingle-header=false)")


def size_gb(folder: Path) -> float:
    total = 0
    left = [str(folder)]
    while left:
        try:
            with os.scandir(left.pop()) as entries:
                for e in entries:
                    if e.is_dir(follow_symlinks=False):
                        left.append(e.path)
                    else:
                        total += e.stat(follow_symlinks=False).st_size
        except OSError:  # another build moved it meanwhile
            pass
    return total / 1e9


def drop_cache(limit_gb: float) -> None:
    """Deletes zig's cache when it is larger than the limit and no build is using it."""
    build = ROOT / "build"
    for old in build.glob("old-zig-cache-*"):  # a deletion that was interrupted
        shutil.rmtree(old, ignore_errors=True)
    size = size_gb(CACHE) if CACHE.is_dir() else 0
    if size <= limit_gb:
        return
    build.mkdir(exist_ok=True)
    old = build / f"old-zig-cache-{os.getpid()}"
    try:
        # moved first, so that no build finds half a cache. Windows refuses while a file in it is open
        # (Linux doesn't: don't start a second build there while this one deletes)
        CACHE.rename(old)
    except OSError:
        print(f"zig.py: .zig-cache holds {size:.1f} GB, but something is using it: not deleted", flush=True)
        return
    print(f"zig.py: deleting .zig-cache, {size:.1f} GB", flush=True)
    shutil.rmtree(old, ignore_errors=True)


def main(argv: list[str]) -> int:
    if argv == ["clean"]:
        drop_cache(0)
        return 0
    drop_cache(CACHE_LIMIT_GB)
    update_single_headers(argv)
    return subprocess.run(["zig", "build", *zig_args(argv)], cwd=ROOT).returncode


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
