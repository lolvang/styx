"""Every scene on every rung of the ladder of cheaper steps, to judge a change to a solver by.

    python explorations/scenes/ladder.py                     the changes since the last commit
    python explorations/scenes/ladder.py --against REV       since another one
    python explorations/scenes/ladder.py --alone             no comparison
    python explorations/scenes/ladder.py --only hills,...    some of the scenes
    python explorations/scenes/ladder.py --rungs 9,10        some of the rungs, from 0
    python explorations/scenes/ladder.py --starts 9          more starts for each, 5 by default

A change can be better with the default options and fail badly with fewer passes or longer steps,
where the solver doesn't converge. A game takes those when it has too little time. So each scene
runs on all of them (main.cpp has the ladder), from a few starts that differ slightly.

It tells two things apart. Failures are what must not get more on any rung: a scene that blows up,
bodies that are flung off, steps that give energy (also when the cap takes it back), joints torn
apart. The rest is quality. It should get better on every rung too, but lower rungs are there to
give some up, so a little worse there may be worth it. Failures are rare: when a few more or fewer
show up, run that scene and rung again with a hundred starts or more before believing it.

To compare, it builds the other version's src/ with the scenes as they are now, in build/ladder. A
change that the scenes need can't be compared this way. Writes every number to build/ladder/table.md
and prints the failures, a summary, and what quality got worse or better by more than chance: where
the middle start is beyond every one of the other version's.
"""

import collections
import concurrent.futures
import io
import os
import pathlib
import shutil
import statistics
import subprocess
import sys
import tarfile

ROOT = pathlib.Path(__file__).resolve().parents[2]
OUT = ROOT / "build" / "ladder"
EXE = "scenes.exe" if os.name == "nt" else "scenes"
FIELDS = ["lost", "rises", "gap", "overlap", "fastest", "awake", "moved", "furthest", "count", "ms"]
# what is compared, how it is told, and the least difference that is worth telling
JUDGED = {
    "gap": ("widest joint gap, mm", 1.0),
    "overlap": ("deepest overlap, mm", 10.0),
    "fastest": ("fastest body, m/s", 1.0),
    "awake": ("awake at the end", 5.0),
    "furthest": ("furthest when woken, mm", 10.0),
}
RUNGS = 12  # in main.cpp's ladder
PART = 10  # starts in one run of the program, so that many of one scene run at the same time
FAILURES = {
    "lost": "blew up or lost a body",
    "rises": "steps that gave energy",
    "flung": "runs with a body flung off",
    "torn": "runs with a joint torn apart",
}
FLUNG = (1.5, 2.0)  # times the scene's usual fastest speed, and m/s on top
TORN = 100.0  # mm
Rung = collections.namedtuple("Rung", "scene solver passes hz")


def build(where: pathlib.Path) -> pathlib.Path:
    made = subprocess.run([sys.executable, "build.py", "explore", "scenes", "list"], cwd=where, capture_output=True, text=True)
    if made.returncode != 0:
        raise SystemExit(f"the scenes don't build in {where}:\n{made.stdout[-3000:]}{made.stderr[-3000:]}")
    return where / "build" / "clang" / "scenes" / EXE


def other_version(rev: str) -> pathlib.Path:
    """The tree as it is now with the src/ of another commit."""
    where = OUT / "other"
    for part in ("src", "explorations", "tools"):
        shutil.rmtree(where / part, ignore_errors=True)
    where.mkdir(parents=True, exist_ok=True)
    listed = subprocess.run(["git", "ls-files", "-z"], cwd=ROOT, capture_output=True, check=True).stdout.decode()
    for name in filter(None, listed.split("\0")):
        if (ROOT / name).is_file() and not name.startswith(("src/", "single_headers/")):
            (where / name).parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(ROOT / name, where / name)
    packed = subprocess.run(["git", "archive", rev, "src"], cwd=ROOT, capture_output=True, check=True).stdout
    with tarfile.open(fileobj=io.BytesIO(packed)) as tar:
        tar.extractall(where, filter="data")
    return where


def run_all(jobs: list[tuple[str, pathlib.Path, str, int, int, int]]) -> dict:
    """Per version and rung, its starts' numbers by field."""
    def one(job):
        version, program, name, rung, first, starts = job
        done = subprocess.run([str(program), name, f"ladder={starts}", f"first={first}", f"rung={rung}"], capture_output=True, text=True)
        if done.returncode != 0:
            print(f"{version} {name}, rung {rung}: ended with {done.returncode} {done.stderr[-300:]}")
        return version, done.stdout

    found: dict = collections.defaultdict(lambda: collections.defaultdict(list))
    with concurrent.futures.ThreadPoolExecutor(max(1, (os.cpu_count() or 2) // 2 - 2)) as pool:
        for version, text in pool.map(one, jobs):
            for line in text.splitlines():
                w = line.split()
                if len(w) == 5 + len(FIELDS):
                    found[version][Rung(w[0], w[1], int(w[2]), int(w[3]))].append(dict(zip(FIELDS, map(float, w[5:]))))
    return found


def middle(runs: list[dict], field: str) -> float:
    return statistics.median(r[field] for r in runs)


def rung_name(r: Rung) -> str:
    return f"{'soft step' if r.solver == 'soft' else 'AVBD'}, {r.passes} at {r.hz} Hz"


def summary(found: dict, versions: list[str]) -> list[str]:
    rungs = list(dict.fromkeys((r.solver, r.passes, r.hz) for r in found[versions[-1]]))
    out = [
        "Quality over all scenes. Gap and overlap: the middle start's worst of the whole run, mm, the mean",
        "over the scenes. ms: the mean for 1/60 s, with many runs at once, so only roughly.",
        "Lower is better in all of them." + (" old -> new." if len(versions) > 1 else ""),
        "",
        "| rung | gap | overlap | ms |",
        "|---|---:|---:|---:|",
    ]
    for solver, passes, hz in rungs:
        cells = collections.defaultdict(list)
        for v in versions:
            here = [runs for r, runs in found[v].items() if (r.solver, r.passes, r.hz) == (solver, passes, hz)]
            for field in ("gap", "overlap"):
                cells[field].append(f"{statistics.mean(middle(runs, field) for runs in here):.1f}")
            cells["ms"].append(f"{statistics.mean(middle(runs, 'ms') for runs in here):.2f}")
        told = " | ".join(" -> ".join(cells[f]) for f in ("gap", "overlap", "ms"))
        out.append(f"| {rung_name(Rung('', solver, passes, hz))} | {told} |")
    return out


def usual_speeds(found: dict) -> dict[str, float]:
    """Per scene, the middle fastest speed with the default options: the higher of the solvers'."""
    usual: dict[str, float] = collections.defaultdict(float)
    first = {}
    for r in found:
        first.setdefault((r.scene, r.solver), r)
    for r in first.values():
        usual[r.scene] = max(usual[r.scene], middle(found[r], "fastest"))
    return usual


def failures_of(runs: list[dict], usual: float) -> dict[str, int]:
    return {
        "lost": int(sum(x["lost"] for x in runs)),
        "rises": int(sum(x["rises"] for x in runs)),
        "flung": sum(x["fastest"] > FLUNG[0] * usual + FLUNG[1] for x in runs),
        "torn": sum(x["gap"] > TORN for x in runs),
    }


def failures(found: dict, versions: list[str]) -> list[str]:
    usual = usual_speeds(found[versions[0]])
    rows = []
    for r in found[versions[-1]]:
        counts = [failures_of(found[v].get(r, []), usual[r.scene]) for v in versions]
        for what, told in FAILURES.items():
            told_counts = [c[what] for c in counts]
            if any(told_counts):
                grew = len(counts) > 1 and told_counts[-1] > told_counts[0]
                fell = len(counts) > 1 and told_counts[-1] < told_counts[0]
                cells = " | ".join(map(str, told_counts))
                rows.append(f"| {r.scene} | {rung_name(r)} | {told} | {cells} | {'MORE' if grew else 'fewer' if fell else ''} |")
    head = [f"| scene | rung | failure | {' | '.join(versions)} | |", "|---|---|---|" + "---:|" * len(versions) + "---|"]
    grown = sum("| MORE |" in x for x in rows)
    return [
        f"Failures{f', {grown} of them more than before' if len(versions) > 1 else ''}. All starts together, lower is better; a rung that isn't here had none.",
        "",
    ] + (head + rows if rows else ["none"])


def changes(old: dict, new: dict) -> list[str]:
    """What quality changed, apart from the failures."""
    worse, better = [], []
    for r in new:
        a, b = old.get(r, []), new[r]
        if not a:
            continue
        for field, (told, least) in JUDGED.items():
            was, now = middle(a, field), middle(b, field)
            row = f"| {r.scene} | {rung_name(r)} | {told} | {was:.1f} | {now:.1f} |"
            if now - was > least and now > max(x[field] for x in a):
                worse.append(row)
            if was - now > least and now < min(x[field] for x in a):
                better.append(row)
    head = ["| scene | rung | what | old | new |", "|---|---|---|---:|---:|"]
    out = []
    for name, rows in (("Degraded", worse), ("Improved", better)):
        out += ["", f"{name}, {len(rows)}. The middle start; lower is better in all.", ""] + (head + rows if rows else ["none"])
    return out


def table(found: dict, versions: list[str]) -> list[str]:
    out = ["| scene | rung | version | " + " | ".join(FIELDS) + " |", "|---|---|---|" + "---:|" * len(FIELDS)]
    for r in found[versions[-1]]:
        for v in versions:
            runs = found[v].get(r, [])
            if runs:
                told = [f"{sum(x[f] for x in runs):.0f}" if f in ("lost", "rises") else f"{middle(runs, f):.2f}" for f in FIELDS]
                out.append(f"| {r.scene} | {rung_name(r)} | {v} | " + " | ".join(told) + " |")
    return out


def option(argv: list[str], name: str, default: str) -> str:
    return argv[argv.index(name) + 1] if name in argv else default


def main(argv: list[str]) -> int:
    starts = int(option(argv, "--starts", "5"))
    programs = {}
    if "--alone" not in argv:
        programs["old"] = build(other_version(option(argv, "--against", "HEAD")))
    programs["new"] = build(ROOT)
    names = subprocess.run([str(programs["new"]), "list"], capture_output=True, text=True, check=True).stdout.split()
    chosen = option(argv, "--only", ",".join(names)).split(",")
    if not set(chosen) <= set(names):
        raise SystemExit(f"--only takes some of {','.join(names)}")
    # the largest first, or the last one is waited for alone
    slow = ["pyramid", "landslide", "rubble", "furniture", "journey", "wrecking"]
    chosen.sort(key=lambda n: slow.index(n) if n in slow else len(slow))
    versions = list(programs)
    rungs = [int(k) for k in option(argv, "--rungs", ",".join(map(str, range(RUNGS)))).split(",")]
    parts = [(first, min(PART, starts - first)) for first in range(0, starts, PART)]
    found = run_all([(v, programs[v], n, k, *p) for n in chosen for k in rungs for v in versions for p in parts])
    OUT.mkdir(parents=True, exist_ok=True)
    (OUT / "table.md").write_text("\n".join(table(found, versions)) + "\n", encoding="utf-8")
    print("\n".join(failures(found, versions)) + "\n")
    print("\n".join(summary(found, versions)))
    if len(versions) > 1:
        print("\n".join(changes(found["old"], found["new"])))
    print(f"\n{OUT / 'table.md'} has every scene and rung")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
