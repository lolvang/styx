"""The physics layer's larger scenes side by side, as a page to watch: both solvers, and fine runs of both.

    python explorations/scenes/playback.py                   record every scene, write the page
    python explorations/scenes/playback.py --only hills,...  record some of them, keep the rest
    python explorations/scenes/playback.py --clock           take the times again, write the page
    python explorations/scenes/playback.py --threads 8       with a pool of so many threads for the steps
    python explorations/scenes/playback.py --page            write the page again from the last recording

The motion is recorded several scenes at a time; the times come from a second pass, one scene after
another, so that they don't slow each other down. With --threads the times have all of them, each
tied to a core of its own, and the scenes recorded together share them, four each. More threads than
the computer has cores only slow the times down.

Writes build/scenes.html, one file that opens in any browser; the recordings go to build/scenes.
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
RECORDS = ROOT / "build" / "scenes"
PAGE = ROOT / "build" / "scenes.html"
PROGRAM = ROOT / "build" / "clang" / "scenes" / ("scenes.exe" if os.name == "nt" else "scenes")


def packed(frames: bytes) -> str:
    """32-bit numbers, mostly near 0: their bytes sorted by place pack far better."""
    places = b"".join(frames[k::4] for k in range(4))
    return base64.b64encode(zlib.compress(places, 6)).decode()


def shape(words: list[str]) -> dict:
    return {"kind": words[0], "size": [float(v) for v in words[1:]]}


def read_record(path: pathlib.Path) -> dict:
    """One scene's recording (main.cpp has the format)."""
    data = path.read_bytes()
    scene: dict = {"fixed": [], "bodies": [], "runs": []}
    at = 0
    while at < len(data):
        end = data.index(b"\n", at)
        kind, _, rest = data[at:end].decode().partition(" ")
        at = end + 1
        words = rest.split()
        if kind == "scene":
            scene["id"], _, scene["name"] = rest.partition("|")
        elif kind == "counts":
            scene["counts"] = rest
        elif kind == "view":
            scene["view"] = [float(v) for v in words]
        elif kind == "threads":
            scene["threads"] = int(words[0])
        elif kind == "roams":
            scene["roams"] = True
        elif kind == "body":
            scene["bodies"].append({"colour": int(words[0]), **shape(words[1:])})
            last = scene["bodies"][-1]
        elif kind == "fixed":
            pose = [float(v) for v in words[1:8]]
            scene["fixed"].append({"colour": int(words[0]), "pose": pose, **shape(words[8:])})
            last = scene["fixed"][-1]
        elif kind == "part":
            last.setdefault("parts", []).append({"pose": [float(v) for v in words[:7]], **shape(words[7:])})
        elif kind == "run":
            scene["runs"].append({"name": rest})
        elif kind == "frames":
            frames, values = (int(v) for v in words)
            size = 4 * frames * values
            scene["frames"] = frames
            scene["runs"][-1]["data"] = packed(data[at:at + size])
            at += size
        elif kind == "woken":
            scene["runs"][-1]["woken"] = [float(v) for v in words]
        elif kind == "rises":
            scene["runs"][-1]["rises"] = int(words[0])
        else:
            raise ValueError(f"{path}: unknown line {kind!r}")
    return scene


def run(name: str, file: str, *more: str) -> None:
    command = [str(PROGRAM), name, f"record={(RECORDS / file).as_posix()}", *more]
    subprocess.run(command, cwd=ROOT, check=True)


def report_woken(scenes: list[dict]) -> None:
    """What went far when everything was woken after the recording: it may have slept in the air."""
    print("Woken after the end, everything: how many of those asleep went further than 10 mm in a second,")
    print("and the furthest way, mm. Lower is better; what something hits meanwhile counts too.\n")
    print("| scene | run | asleep | moved | furthest | |\n|---|---|---:|---:|---:|---|")
    for scene in scenes:
        for made in scene["runs"]:
            asleep, moved, furthest = made.get("woken", (0, 0, 0))
            if asleep > 0:
                note = "LOOK AT IT" if furthest > 100 else ""
                print(f"| {scene['id']} | {made['name']} | {asleep:.0f} | {moved:.0f} | {furthest:.0f} | {note} |")
    print()


def report_rises(scenes: list[dict]) -> None:
    """The runs with a step that gave bodies far more energy than they could have."""
    print("Rises: how often a step gave bodies that touch or are joined far more energy than they could")
    print("have. AVBD takes it back at once. Lower is better, and runs that aren't here had none.\n")
    print("| scene | run | rises |\n|---|---|---:|")
    for scene in scenes:
        for made in scene["runs"]:
            if made.get("rises", 0) > 0:
                print(f"| {scene['id']} | {made['name']} | {made['rises']} |")
    print()


def workers() -> int:
    return max(1, min(8, (os.cpu_count() or 2) // 2))


def main(argv: list[str]) -> int:
    # builds it, and lists the scenes
    build = [sys.executable, "build.py", "explore", "scenes", "list"]
    if subprocess.run(build, cwd=ROOT, stdout=subprocess.DEVNULL).returncode != 0:
        print("the program doesn't build: python build.py explore scenes list")
        return 1
    listed = subprocess.run([str(PROGRAM), "list"], capture_output=True, text=True, check=True)
    names = listed.stdout.split()
    chosen = names
    if "--only" in argv:
        chosen = "".join(argv[argv.index("--only") + 1:][:1]).split(",")
        if not set(chosen) <= set(names):
            raise SystemExit(f"--only takes some of {','.join(names)}")
    threads = int("".join(argv[argv.index("--threads") + 1:][:1])) if "--threads" in argv else 0
    if "--page" not in argv:
        RECORDS.mkdir(parents=True, exist_ok=True)
        if "--clock" not in argv:
            at_once = min(workers(), max(1, threads // 4)) if threads else workers()
            shared = [f"threads={min(4, threads)}"] if threads else []
            with concurrent.futures.ThreadPoolExecutor(at_once) as pool:
                list(pool.map(lambda name: run(name, f"{name}.motion", *shared), chosen))
        for name in chosen:
            run(name, f"{name}.clock", "clock", *([f"threads={threads}", "cores"] if threads else []))
    with concurrent.futures.ProcessPoolExecutor(workers()) as pool:
        scenes = list(pool.map(read_record, [RECORDS / f"{name}.motion" for name in names]))
    for scene in scenes:
        times = read_record(RECORDS / f"{scene['id']}.clock")
        same = [r["name"] for r in times["runs"]] == [r["name"] for r in scene["runs"]]
        if not same or times["frames"] != scene["frames"]:
            raise SystemExit(f"{scene['id']}: the times are of other runs than the motion; record both again")
        for made, clocked in zip(scene["runs"], times["runs"]):
            made["times"] = clocked["data"]
        scene["threads"] = times.get("threads", 1)
    report_woken([s for s in scenes if s["id"] in chosen])
    report_rises([s for s in scenes if s["id"] in chosen])
    template = pathlib.Path(__file__).with_name("playback.html").read_text(encoding="utf-8")
    page = template.replace("/*SCENES*/[]", json.dumps(scenes, separators=(",", ":")))
    PAGE.write_text(page, encoding="utf-8")
    print(f"{PAGE}: {PAGE.stat().st_size / 1e6:.1f} MB")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
