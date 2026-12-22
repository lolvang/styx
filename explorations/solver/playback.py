"""The solver's chains side by side, as a page to watch: hanging free against their exact motion, and
touching things or themselves.

    python explorations/solver/playback.py          run the truth, branch and touch scenes (a minute or two), write the page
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
TOUCH = ROOT / "build" / "touching.txt"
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


def read_scenes() -> list[dict]:
    scenes: list[dict] = []
    runs: list[tuple] = []
    for line in TOUCH.read_text().splitlines():
        kind, _, rest = line.partition(" ")
        if kind == "scene":
            scenes.append({"name": rest[0].upper() + rest[1:], "fixed": [], "anchors": [], "bodies": [], "runs": []})
        elif kind in ("fixed", "anchor"):
            scenes[-1]["fixed" if kind == "fixed" else "anchors"].append([float(v) for v in rest.split()])
        elif kind == "box":
            scenes[-1]["bodies"].append({"half": [float(v) for v in rest.split()]})
        elif kind == "link":
            scenes[-1]["bodies"].append({"heavy": rest == "1"})
        elif kind == "take":
            poses, reads = array.array("h"), array.array("h")
            run = {"name": rest}
            scenes[-1]["runs"].append(run)
            runs.append((run, poses, reads))
        else:
            values = [float(v) for v in rest.split()]
            reads.extend(clip(10 * v) for v in values[:3])
            poses.extend(clip(v) for v in values[3:])
    for run, p, r in runs:
        run["poses"], run["reads"] = packed(p), packed(r)
    return scenes


def main(argv: list[str]) -> int:
    if "--page" not in argv:
        RECORD.parent.mkdir(exist_ok=True)
        for scenes, out in ((["truth", "branch"], RECORD), (["touch"], TOUCH)):
            command = [sys.executable, "zig.py", "explore", "solver", *scenes, f"record={out.as_posix()}"]
            code = subprocess.run(command, cwd=ROOT, stdout=subprocess.DEVNULL).returncode
            if code != 0:
                return code
    template = pathlib.Path(__file__).with_name("playback.html").read_text(encoding="utf-8")
    page = template.replace("/*CHAINS*/[]", json.dumps(read_chains(), separators=(",", ":")))
    page = page.replace("/*SCENES*/[]", json.dumps(read_scenes(), separators=(",", ":")))
    PAGE.write_text(page, encoding="utf-8")
    print(f"{PAGE}: {PAGE.stat().st_size / 1e6:.1f} MB")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
