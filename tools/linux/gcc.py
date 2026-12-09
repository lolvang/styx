"""Builds and runs the tests or the benchmarks with gcc on Linux in a Docker container (Debian
trixie, g++ 14).

    python tools/linux/gcc.py                  the tests at every CPU level, debug (-O0 -g)
    python tools/linux/gcc.py -O2              any arguments replace -O0 -g as g++ flags
                                               (every build adds -ffp-contract=off first, see
                                               gcc-tests.sh)
    python tools/linux/gcc.py bench-chains     a benchmark, as zig build bench-chains runs it with
                                               clang; also bench-simd-paths, bench-mixed, and
                                               bench for all three (see gcc-bench.sh)
    python tools/linux/gcc.py --shell          a shell in the container instead
    python tools/linux/gcc.py --clean          remove the build volume, then exit

gcc is checked on Linux only: on Windows it would need MinGW, which isn't worth the setup. Needs
Docker with Linux containers. The image (styx-gcc) is built from tools/linux/Dockerfile.gcc first;
Docker's cache makes that a no-op when nothing changed. As in linux.py, the repo is mounted
read-only and copied into the container, so the build never writes to the checkout; the copy is
kept in the Docker volume styx-gcc-work. tools/linux/gcc-tests.sh does the test builds: one test
program per level, as zig build test-all, in the container's build/gcc/test/. gcc-bench.sh builds
and runs the benchmarks in build/gcc/<step>/ and prints the comparison.
"""

import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
IMAGE = "styx-gcc"
VOLUMES = {"styx-gcc-work": "/work"}


def docker(*args: str) -> int:
    return subprocess.run(["docker", *args]).returncode


def main(argv: list[str]) -> int:
    if argv == ["--clean"]:
        return docker("volume", "rm", "-f", *VOLUMES)
    code = docker("build", "--quiet", "-t", IMAGE, "-f", str(HERE / "Dockerfile.gcc"), str(HERE))
    if code != 0:
        return code
    run = ["run", "--rm", "-v", f"{ROOT.as_posix()}:/src:ro"]
    for volume, path in VOLUMES.items():
        run += ["-v", f"{volume}:{path}"]
    if argv == ["--shell"]:
        command = ["-it", IMAGE, "sh"]
    elif argv and argv[0].startswith("bench"):
        command = [IMAGE, "styx-gcc-bench", *argv]
    else:
        command = [IMAGE, "styx-gcc-tests", *argv]
    return docker(*run, *command)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
