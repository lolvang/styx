"""Runs build.py on Linux, with clang, in a Docker container (Debian and zig 0.17.1).

    python tools/linux/linux.py <build.py arguments>   e.g. test-all --release=fast
    python tools/linux/linux.py --shell                 a shell in the container instead
    python tools/linux/linux.py --clean                 remove the build volumes, then exit

Needs Docker with Linux containers. The image (styx-linux) is built from tools/linux/Dockerfile
first; Docker's cache makes that a no-op when the Dockerfile is unchanged. The repo is mounted
read-only and copied into the container, so the Linux build never writes to the checkout. The copy
(with build/) and zig's global cache are kept in the Docker volumes styx-linux-work
and styx-linux-cache, so a rerun rebuilds only what changed. Programs end up in the container's
build/clang/<step>/, not in the checkout. Without arguments it runs build.py test-all.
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
    if "-Dsingle-header=false" not in argv:
        # here: the container's checkout is read-only
        sys.path.insert(0, str(ROOT))
        from tools import single_header

        try:
            for name in single_header.write_all():
                print(f"single_headers/{name}: regenerated from src/", flush=True)
        except single_header.SingleHeaderError as e:
            sys.exit(f"linux.py: {e} (or build with -Dsingle-header=false)")
    code = docker("build", "--quiet", "-t", IMAGE, str(HERE))
    if code != 0:
        return code
    run = ["run", "--rm", "-v", f"{ROOT.as_posix()}:/src:ro"]
    for volume, path in VOLUMES.items():
        run += ["-v", f"{volume}:{path}"]
    if argv == ["--shell"]:
        command = ["-it", IMAGE, "sh"]
    else:
        command = [IMAGE, "python3", "build.py", "-Dsingle-header=false",
                   *(a for a in argv or ["test-all"] if a != "-Dsingle-header=false")]
    return docker(*run, *command)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
