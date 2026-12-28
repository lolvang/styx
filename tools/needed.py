"""Finds which layers' tests must run again, and at which CPU levels: python build.py test needed.

Each layer's test program is preprocessed at every level, by the compiler in use and with its own
flags, and compared line by line with the text it had when the layer's tests last passed. A change to
AVX code shows only at the levels that include it, one to common code at all of them alike. So a
layer runs at the highest level and at scalar, where those have changes, and then at as many others
as it takes for every changed line to run at one of them. A changed comment is no change.

A layer that builds on a changed one runs at one level: it is there to see that the two still fit,
as the changed layer's own tests are what should find its errors.

What this can't see: code whose text is the same at every level but that goes wrong at one, by its
rounding or its number of lanes. The highest level and scalar are the two ends of that, and test-all
runs the rest.

The record is per compiler and kind of build (mode, options, CPU), in build/<compiler>/needed/. It
holds no paths of this folder, so a copy of it is good in another checkout.
"""

from __future__ import annotations

import collections
import concurrent.futures
import hashlib
import json
import os
import posixpath
import re
import subprocess
from pathlib import Path

from tools.compilers import BUILD, ROOT, Compiler, Settings, fail

# Per level, the lines each file gives, as short hashes.
Lines = dict[str, dict[str, list[str]]]

MARKER = re.compile(r'^#(?:line)? \d+ "([^"\n]*)".*\n?', re.MULTILINE)
# Catch numbers its tests and notes their lines, which a comment or a new test would change.
CATCH = re.compile(r'(?<=____C_A_T_C_H____T_E_S_T____)\d+|(?<=autoRegistrar)\d+|(?<=catch_internal_)\w+'
                   r'|(?<=SourceLineInfo\( )"[^"]*", static_cast<std::size_t>\( \d+ \)'
                   r'|(?<=SourceLineInfo\()"[^"]*", ?static_cast<std::size_t>\( ?\d+ ?\)')


def short(text: str) -> str:
    return hashlib.md5(text.encode()).hexdigest()[:10]


def lines_of(chunk: str) -> list[str]:
    """The lines of a piece of preprocessed text, each as a hash."""
    if "C_A_T_C_H" in chunk or "Catch" in chunk or "catch_internal" in chunk:
        chunk = CATCH.sub("", chunk)
    lines = (" ".join(line.split()) for line in chunk.split("\n"))
    return [short(line) for line in lines if line and not line.startswith("#pragma")]


def built_on(layers: list[str]) -> dict[str, set[str]]:
    """For each folder of src/ those it includes from, and theirs in turn."""
    direct: dict[str, set[str]] = {}
    for folder in (p for p in (ROOT / "src").iterdir() if p.is_dir()):
        uses = direct.setdefault(folder.name, set())
        for path in folder.rglob("*"):
            if path.suffix not in (".h", ".inl"):
                continue
            here = path.parent.relative_to(ROOT).as_posix()
            for name in re.findall(r'^\s*#\s*include "([^"]+)"', path.read_text(encoding="utf-8"), re.MULTILINE):
                parts = posixpath.normpath(f"{here}/{name}").split("/")
                if len(parts) > 2 and parts[0] == "src" and parts[1] != folder.name:
                    uses.add(parts[1])
    out: dict[str, set[str]] = {}
    for layer in layers:
        found: set[str] = set()
        todo = [layer]
        while todo:
            for name in direct.get(todo.pop(), set()) - found:
                found.add(name)
                todo.append(name)
        out[layer] = found - {layer}
    return out


class State:
    """What the layers' test programs hold now."""

    def __init__(self, compiler: Compiler, layers: list[str], builds: dict[str, Settings]) -> None:
        """builds: the settings per level, the highest level last."""
        self.layers = layers
        self.levels = list(builds)
        self.below = built_on(layers)
        self.commands: dict[str, dict[str, str]] = {l: {} for l in layers}
        self.lines: dict[str, Lines] = {l: {} for l in layers}
        identity = compiler.identity()
        root = os.path.normcase(ROOT) + os.sep
        chunks: dict[str, list[str]] = {}  # the layers have most of src/ in common
        names: dict[str, str] = {}

        def name_of(marker: str) -> str:
            """The file's path from the repo's folder; empty for one outside src/ and test/, or Catch."""
            if marker not in names:
                full = os.path.normpath(os.path.join(ROOT, marker.replace("\\\\", "\\")))
                inside = os.path.normcase(full).startswith(root)
                name = full[len(root):].replace("\\", "/") if inside else ""
                names[marker] = name if name.startswith(("src/", "test/")) and name != "test/catch.hpp" else ""
            return names[marker]

        def read(layer: str, level: str) -> tuple[str, str, str, dict[str, list[str]]]:
            command = compiler.preprocess(f"test/layers/{layer}.cpp", builds[level])
            r = subprocess.run([*command, "-DSTYX_TESTS_FROM_SRC=1"], cwd=ROOT, env=compiler.env, capture_output=True)
            if r.returncode != 0:
                fail(f"test/layers/{layer}.cpp at {level}: {r.stderr.decode(errors='replace').strip()[:600]}")
            text = r.stdout.decode("utf-8", errors="replace").replace("\r\n", "\n")
            files: dict[str, list[str]] = {}
            parts = MARKER.split(text)  # text, name, text, name, ...
            for marker, chunk in zip(parts[1::2], parts[2::2]):
                name = name_of(marker)
                if not name:
                    continue
                if chunk not in chunks:
                    chunks[chunk] = lines_of(chunk)
                files.setdefault(name, []).extend(chunks[chunk])
            return layer, level, short(repr(identity + [c.replace(str(ROOT), "") for c in command])), files

        with concurrent.futures.ThreadPoolExecutor(max_workers=max(1, (os.cpu_count() or 4) // 2)) as pool:
            for job in [pool.submit(read, l, v) for l in layers for v in builds]:
                layer, level, command, files = job.result()
                self.commands[layer][level] = command
                self.lines[layer][level] = files

    def own(self, layer: str) -> Lines:
        """The layer's own files, its tests, and what has no tests of its own (src/types)."""
        apart = set(self.layers) - {layer}
        return {level: {f: lines for f, lines in files.items() if f.startswith("test/") or f.split("/")[1] not in apart}
                for level, files in self.lines[layer].items()}

    def under(self, layer: str) -> dict[str, dict[str, str]]:
        """For each tested layer below it, that one's code per level as one hash."""
        return {b: {level: short(repr(sorted((f, l) for f, l in files.items() if f.startswith(f"src/{b}/"))))
                    for level, files in self.lines[layer].items()}
                for b in sorted(self.below[layer] & set(self.layers))}

    def record(self, layer: str) -> dict[str, object]:
        return {"commands": self.commands[layer], "own": self.own(layer), "under": self.under(layer)}


def pieces(name: str, before: list[str], after: list[str]) -> set[str]:
    """What differs between two versions of a file: each line added or gone, or their order."""
    count = collections.Counter(after)
    count.subtract(before)
    out = {f"{name} {line} {'+' if n > 0 else '-'}" for line, n in count.items() if n != 0}
    return out or ({f"{name} order"} if before != after else set())


def needed(state: State, layer: str, passed: dict[str, object] | None) -> tuple[list[str], list[str]]:
    """The levels at which the layer's tests must run, and why: the files or layers that changed."""
    if passed is None:
        return state.levels, ["no passed run to compare with"]
    order = list(reversed(state.levels))
    old_own: Lines = passed["own"]  # type: ignore[assignment]
    old_under: dict[str, dict[str, str]] = passed["under"]  # type: ignore[assignment]
    old_commands: dict[str, str] = passed["commands"]  # type: ignore[assignment]
    changed: dict[str, set[str]] = {level: set() for level in order}
    why: set[str] = set()
    own, under = state.own(layer), state.under(layer)
    for level in order:
        if state.commands[layer][level] != old_commands.get(level):
            changed[level].add(f"flags {level}")
            why.add("the compiler's flags")
        before, after = old_own.get(level, {}), own[level]
        for name in before.keys() | after.keys():
            found = pieces(name, before.get(name, []), after.get(name, []))
            if found:
                changed[level] |= found
                why.add(name)
    left = set().union(*changed.values())
    run: list[str] = []
    for level in (order[0], "scalar"):
        if changed.get(level) and level not in run:
            run.append(level)
            left -= changed[level]
    while left:
        run.append(max(order, key=lambda v: len(changed[v] & left)))
        left -= changed[run[-1]]
    for below in under.keys() | old_under.keys():
        at = [v for v in order if under.get(below, {}).get(v) != old_under.get(below, {}).get(v)]
        if at:
            why.add(f"{below} below it")
            if not set(at) & set(run):
                run.append(at[0])
    return run, sorted(why, key=lambda w: (w.endswith("below it"), w))


def record_file(compiler: Compiler, kind: str) -> Path:
    return BUILD / compiler.name / "needed" / f"{short(kind)}.json"


def load(path: Path) -> dict[str, dict[str, object]]:
    if not path.is_file():
        return {}
    data: dict[str, dict[str, object]] = json.loads(path.read_text(encoding="utf-8"))
    return data


def save(path: Path, records: dict[str, dict[str, object]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fresh = path.with_suffix(".new")
    fresh.write_text(json.dumps(records, separators=(",", ":")), encoding="utf-8")
    fresh.replace(path)
