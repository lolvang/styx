"""Runs the zig build on Linux in a Docker container (Debian, zig 0.17.1, Python 3 and quom).

    python tools/linux/linux.py <zig build arguments>   e.g. test-all --release=fast
    python tools/linux/linux.py --shell                 a shell in the container instead
    python tools/linux/linux.py --clean                 remove the build volumes, then exit

Needs Docker with Linux containers. The image (styx-linux) is built from tools/linux/Dockerfile
first; Docker's cache makes that a no-op when the Dockerfile is unchanged. The repo is mounted
read-only and copied into the container, so the Linux build never writes to the checkout. The copy
(with .zig-cache and build/) and zig's global cache are kept in the Docker volumes styx-linux-work
and styx-linux-cache, so a rerun rebuilds only what changed. Programs end up in the container's
build/clang/<step>/, not in the checkout. Without arguments it runs zig build test-all.
"""

import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
IMAGE = "styx-linux"
VOLUMES = {"styx-linux-work": "/work", "styx-linux-cache": "/root/.cache/zig"}


def docker(*args: str) -> int:
    return subprocess.run(["docker", *args]).returncode


def main(argv: list[str]) -> int:
    if argv == ["--clean"]:
        return docker("volume", "rm", "-f", *VOLUMES)
    code = docker("build", "--quiet", "-t", IMAGE, str(HERE))
    if code != 0:
        return code
    run = ["run", "--rm", "-v", f"{ROOT.as_posix()}:/src:ro"]
    for volume, path in VOLUMES.items():
        run += ["-v", f"{volume}:{path}"]
    if argv == ["--shell"]:
        command = ["-it", IMAGE, "sh"]
    else:
        command = [IMAGE, "zig", "build", *(argv or ["test-all"])]
    return docker(*run, *command)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
