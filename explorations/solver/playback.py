"""The hanging chains side by side against their exact motion, as a page to watch.

    python explorations/solver/playback.py          run the truth and branch scenes (a minute or two), write the page
    python explorations/solver/playback.py --page   write the page again from the last recording

Writes build/chains.html, one file that opens in any browser.
"""

import array
import base64
import json
import pathlib
import subprocess
import sys

ROOT = pathlib.Path(__file__).resolve().parents[2]
RECORD = ROOT / "build" / "chains.txt"
PAGE = ROOT / "build" / "chains.html"


def label(name: str, previous: str) -> str:
    """The table's short names, written out: "restored" and "same" go on from the run before."""
    if name.startswith("restored"):
        return "implicit Euler, " + name
    if name.startswith("same"):
        return previous + name[len("same"):]
    return name


def clip(v: float) -> int:
    return max(-32768, min(32767, round(v)))


def packed(values: array.array) -> str:
    if sys.byteorder == "big":
        values.byteswap()
    return base64.b64encode(values.tobytes()).decode()


def read_chains() -> list[dict]:
    chains: list[dict] = []
    poses = energy = None
    runs: list[tuple] = []
    for line in RECORD.read_text().splitlines():
        kind, _, rest = line.partition(" ")
        if kind == "chain":
            links, heavy, length, parents, name = rest.split(" ", 4)
            chains.append({
                "links": int(links), "heavy": int(heavy), "length": int(length), "name": name,
                "parent": [int(p) for p in parents.split(",")], "runs": [],
            })
        elif kind == "run":
            made = chains[-1]["runs"]
            poses, energy = array.array("h"), array.array("h")
            run = {"name": label(rest, made[-1]["name"] if made else "")}
            made.append(run)
            runs.append((run, poses, energy))
        else:
            energy.append(clip(10 * float(kind)))
            poses.extend(clip(float(v)) for v in rest.split())
    for run, p, e in runs:
        run["poses"], run["energy"] = packed(p), packed(e)
    return chains


def main(argv: list[str]) -> int:
    if "--page" not in argv:
        RECORD.parent.mkdir(exist_ok=True)
        command = [sys.executable, "zig.py", "explore", "solver", "truth", "branch", f"record={RECORD.as_posix()}"]
        code = subprocess.run(command, cwd=ROOT, stdout=subprocess.DEVNULL).returncode
        if code != 0:
            return code
    template = pathlib.Path(__file__).with_name("playback.html").read_text(encoding="utf-8")
    page = template.replace("/*CHAINS*/[]", json.dumps(read_chains(), separators=(",", ":")))
    PAGE.write_text(page, encoding="utf-8")
    print(f"{PAGE}: {PAGE.stat().st_size / 1e6:.1f} MB")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
