"""The solver's scenes side by side, as a page to watch: chains hanging free against their exact
motion, chains touching things, stacks that grow until they fall, and boxes, hulls, balls, hinges and
springs.

    python explorations/solver/playback.py             record every scene, write the page (some minutes)
    python explorations/solver/playback.py --page      write the page again from the last recording
    python explorations/solver/playback.py --only grow record one kind of scene, keep the rest: touch, watch,
                                                       grow, branch or truth
    python explorations/solver/playback.py --clock     take the CPU times again, write the page

Scenes that keep moving run for 30 s. The motion is recorded several scenes at a time; the CPU times
come from a second pass, one run after another, so that they don't slow each other down.

Writes build/chains.html, one file that opens in any browser; the recordings go to build/playback.
"""

import base64
import concurrent.futures
import json
import os
import pathlib
import subprocess
import sys
import zlib

ROOT = pathlib.Path(__file__).resolve().parents[2]
RECORDS = ROOT / "build" / "playback"
PAGE = ROOT / "build" / "chains.html"
KINDS = ("touch", "watch", "grow", "branch", "truth")
PARTS = 16  # each kind of scene is recorded in this many shares


def packed(frames: bytes) -> str:
    """32-bit numbers, mostly near 0: their bytes sorted by place pack far better."""
    places = b"".join(frames[k::4] for k in range(4))
    return base64.b64encode(zlib.compress(places, 9)).decode()


def numbers(text: str) -> list[float]:
    return [float(v) for v in text.split()]


def read_record(path: pathlib.Path, pack: bool) -> dict[int, dict]:
    """The scenes of one recording (record.h has the format), by their number."""
    data = path.read_bytes()
    scenes: dict[int, dict] = {}
    scene: dict = {}
    at = 0
    while at < len(data):
        end = data.index(b"\n", at)
        kind, _, rest = data[at:end].decode().partition(" ")
        at = end + 1
        runs = scene.get("runs", [])
        if kind == "scene":
            number, _, rest = rest.partition(" ")
            group, _, name = rest.partition("|")
            scene = {"group": group, "name": name[0].upper() + name[1:], "fixed": [], "anchors": [], "bodies": [], "runs": []}
            scenes[int(number)] = scene
        elif kind == "chain":
            number, links, heavy, length, parents, name = rest.split(" ", 5)
            scene = {
                "links": int(links), "heavy": int(heavy), "length": int(length), "name": name,
                "parent": [int(p) for p in parents.split(",")], "runs": [],
            }
            scenes[int(number)] = scene
        elif kind in ("ground", "above", "rest", "grows"):
            scene[kind] = True
        elif kind == "sure":
            scene["sure"] = float(rest)
        elif kind == "fixed":
            scene["fixed"].append(numbers(rest))
        elif kind == "anchor":
            scene["anchors"].append(numbers(rest))
        elif kind == "box":
            scene["bodies"].append({"half": numbers(rest)})
        elif kind == "link":
            scene["bodies"].append({"heavy": rest == "1"})
        elif kind == "ball":
            scene["bodies"].append({"radius": float(rest)})
        elif kind == "hull":
            scene["bodies"].append({"hull": numbers(rest)})
        elif kind == "run":
            runs.append({"name": rest})
        elif kind == "frames":
            frames, values = (int(v) for v in rest.split())
            size = 4 * frames * values
            if pack:
                scene["frames"] = frames
                runs[-1]["data"] = packed(data[at:at + size])
            at += size
        elif kind == "cost":
            runs[-1]["cost"] = numbers(rest)
        else:
            raise ValueError(f"{path}: unknown line {kind!r}")
    return scenes


def solver() -> pathlib.Path:
    folder = ROOT / "build" / "clang" / "solver"
    return folder / ("solver.exe" if os.name == "nt" else "solver")


def run(kind: str, part: int, parts: int, name: str, *more: str) -> None:
    out = RECORDS / name
    command = [str(solver()), kind, f"record={out.as_posix()}", f"part={part}/{parts}", *more]
    subprocess.run(command, cwd=ROOT, stdout=subprocess.DEVNULL, check=True)


def record(kinds: tuple[str, ...]) -> None:
    for kind in kinds:
        for old in RECORDS.glob(f"{kind}-*.motion"):
            old.unlink()
    workers = max(1, min(12, (os.cpu_count() or 2) // 2))
    with concurrent.futures.ThreadPoolExecutor(workers) as pool:
        jobs = [
            pool.submit(run, kind, part, PARTS, f"{kind}-{part:02}.motion")
            for kind in kinds for part in range(PARTS)
        ]
        for job in jobs:
            job.result()


def clock(kinds: tuple[str, ...]) -> None:
    for kind in kinds:
        run(kind, 0, 1, f"{kind}.clock", "clock")


def read_all() -> dict[str, list[dict]]:
    everything = {}
    with concurrent.futures.ProcessPoolExecutor(max(1, min(12, (os.cpu_count() or 2) // 2))) as pool:
        paths = sorted(RECORDS.glob("*.motion"))
        read = list(pool.map(read_record, paths, [True] * len(paths)))
    for kind in KINDS:
        scenes: dict[int, dict] = {}
        for path, found in zip(paths, read):
            if path.name.startswith(kind + "-"):
                scenes.update(found)
        costs = read_record(RECORDS / f"{kind}.clock", False)
        if costs.keys() != scenes.keys():
            raise SystemExit(f"{kind}: the times are of other scenes than the motion; record both again")
        for number, scene in scenes.items():
            times = {r["name"]: r.get("cost") for r in costs[number]["runs"]}
            for made in scene["runs"]:
                made["cost"] = times[made["name"]]
            names = {made["name"] for made in scene["runs"]}
            wanted = {f"{level}: {solver}" for level in ("low", "middle", "high") for solver in ("soft step", "AVBD")}
            if not wanted <= names:
                raise SystemExit(f"{kind} scene {number}: it lacks the runs {sorted(wanted - names)}")
        everything[kind] = [scenes[number] for number in sorted(scenes)]
    return everything


def main(argv: list[str]) -> int:
    kinds = KINDS
    if "--only" in argv:
        kinds = tuple(argv[argv.index("--only") + 1:][:1])
        if not set(kinds) <= set(KINDS) or not kinds:
            raise SystemExit(f"--only takes one of {', '.join(KINDS)}")
    if "--page" not in argv:
        RECORDS.mkdir(parents=True, exist_ok=True)
        # builds it; the quick basics are the shortest run
        build = [sys.executable, "zig.py", "explore", "solver", "basics", "quick"]
        code = subprocess.run(build, cwd=ROOT, stdout=subprocess.DEVNULL).returncode
        if code != 0:
            return code
        if "--clock" not in argv:
            record(kinds)
        clock(kinds)
    found = read_all()
    template = pathlib.Path(__file__).with_name("playback.html").read_text(encoding="utf-8")
    chains = json.dumps(found["truth"] + found["branch"], separators=(",", ":"))
    scenes = json.dumps(found["touch"] + found["watch"] + found["grow"], separators=(",", ":"))
    page = template.replace("/*CHAINS*/[]", chains).replace("/*SCENES*/[]", scenes)
    PAGE.write_text(page, encoding="utf-8")
    print(f"{PAGE}: {PAGE.stat().st_size / 1e6:.1f} MB")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
