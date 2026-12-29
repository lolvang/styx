"""Generates the single headers (single_headers/) from src/.

    python tools/single_header.py              write every header into single_headers/
    python tools/single_header.py <dir>        write every header into dir
    python tools/single_header.py <file>.h     write only styx.h, to that file
    python tools/single_header.py --check      exit 1 if a header in single_headers/ differs

styx.h holds everything. The subset headers (styx_vecmath.h, styx_collections.h, ...) hold one
part of styx and the layers it needs. Each layer is written as a chunk inside its own guard,
#ifndef STYX_LAYER_<NAME>, so any mix of the headers can be included together and each layer
comes in once.

A layer's chunk is its root files with their quoted includes inlined where they stand, each file
the first time it is reached. An include of a lower layer's file is dropped, since that layer's
chunk comes first in every header that has this one. The script refuses an include it can't
place: a file of a layer that isn't below the including one, a file reached first from another
part's folder, or a second include of a file first inlined inside an #if (its other branch would
get nothing). System includes (<...>) stay where they are.

Standard library only. The output has LF line endings, as the files are stored in the repo.
build.py and macos.py run it before they build.
"""

from __future__ import annotations

import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SRC = ROOT / "src"
OUTPUT_DIR = ROOT / "single_headers"
OUTPUT = OUTPUT_DIR / "styx.h"


@dataclass(frozen=True)
class Layer:
    name: str
    roots: tuple[str, ...]  # under src/, inlined in this order
    needs: tuple[str, ...]  # the layers it includes directly


# Bottom to top: each layer needs only layers above it in this list. A file belongs to the layer
# whose roots reach it first; it must lie in that layer's folder, except that base gathers its
# few files from the folders they live in.
LAYERS: tuple[Layer, ...] = (
    Layer("types", ("types/types.h",), ()),
    Layer("base", ("helpers/compiler.inl", "helpers/bits.inl", "vecmath/level.h", "memory/copy.h"), ("types",)),
    Layer("os", ("os/os.h",), ("types",)),
    Layer("memory", ("memory/memory.h",), ("types", "base", "os")),
    Layer("collections", ("collections/collections.h",), ("types", "base", "memory")),
    Layer("threads", ("threads/threads.h",), ("types", "base", "os", "memory", "collections")),
    Layer("util", ("util/utils.h",), ("types", "base", "os")),
    Layer("vecmath", ("vecmath/vecmath.h",), ("types", "base")),
    Layer("batch", ("batch/batch.h",), ("base", "vecmath")),
    Layer("algo", ("algo/algo.h",), ("types", "base", "memory", "collections", "util")),
    Layer(
        "geometric",
        ("geometric/geometric.h",),
        ("base", "os", "memory", "collections", "threads", "util", "vecmath", "batch", "algo"),
    ),
    Layer("physics", ("physics/physics.h",), ("types", "memory", "collections", "threads", "vecmath", "batch", "algo", "geometric")),
)

# Each header and the parts it is for; it holds them and every layer they need.
HEADERS: dict[str, tuple[str, ...]] = {
    "styx.h": tuple(layer.name for layer in LAYERS),
    "styx_os.h": ("os",),
    "styx_memory.h": ("memory",),
    "styx_collections.h": ("collections",),
    "styx_threads.h": ("threads",),
    "styx_util.h": ("util",),
    "styx_vecmath.h": ("vecmath",),
    "styx_batch.h": ("batch",),
    "styx_algo.h": ("algo",),
    "styx_geometric.h": ("geometric",),
    "styx_physics.h": ("physics",),
}

FOLDER_LAYER = {
    "types": "types",
    "helpers": "base",
    "os": "os",
    "memory": "memory",
    "collections": "collections",
    "threads": "threads",
    "util": "util",
    "vecmath": "vecmath",
    "batch": "batch",
    "algo": "algo",
    "geometric": "geometric",
    "physics": "physics",
}

INCLUDE = re.compile(r'^\s*#\s*include\s+"([^"]+)"')
PRAGMA_ONCE = re.compile(r"^\s*#\s*pragma\s+once\b")
OPENS = re.compile(r"^\s*#\s*if(n?def)?\b")
BRANCHES = re.compile(r"^\s*#\s*(else|elif)\b")
CLOSES = re.compile(r"^\s*#\s*endif\b")


class SingleHeaderError(Exception):
    pass


@dataclass
class Placed:
    layer: str
    conditions: tuple[str, ...]  # the open #ifs around its first inlining, outermost first


@dataclass
class Builder:
    placed: dict[Path, Placed] = field(default_factory=dict)
    chunks: dict[str, list[str]] = field(default_factory=dict)

    def inline(self, path: Path, layer: str, conditions: tuple[str, ...], out: list[str]) -> None:
        """Appends path's lines to out with its quoted includes resolved; conditions are the open
        #ifs around the include that reached it. An #if is known by its text and an #else or #elif
        branch by its whole chain's text (#if X / #else), so two blocks under the same condition
        match."""
        rel = path.relative_to(SRC).as_posix()
        local: list[str] = []
        lines = path.read_bytes().decode("utf-8").replace("\r\n", "\n").split("\n")
        for line in lines:
            if PRAGMA_ONCE.match(line):
                continue
            m = INCLUDE.match(line)
            if m is None:
                if OPENS.match(line):
                    local.append(" ".join(line.split()))
                elif BRANCHES.match(line) and local:
                    local[-1] = f"{local[-1]} / {' '.join(line.split())}"
                elif CLOSES.match(line) and local:
                    local.pop()
                out.append(line)
                continue
            target = (path.parent / m.group(1)).resolve()
            if not target.is_file():
                raise SingleHeaderError(f"{rel}: no file {m.group(1)}")
            self.reach(target, layer, conditions + tuple(local), rel, out)
        if out and out[-1] == "":
            out.pop()

    def reach(self, target: Path, layer: str, conditions: tuple[str, ...], by: str, out: list[str]) -> None:
        name = target.relative_to(SRC).as_posix()
        seen = self.placed.get(target)
        if seen is not None:
            if seen.layer != layer and seen.layer not in closure(layer):
                raise SingleHeaderError(f"{by} ({layer}) includes {name} from {seen.layer}, which {layer} doesn't need")
            if conditions[: len(seen.conditions)] != seen.conditions:
                raise SingleHeaderError(
                    f"{by} includes {name} again outside the #if it was first inlined in "
                    f"({' / '.join(seen.conditions)}); include it once"
                )
            return
        folder = FOLDER_LAYER.get(name.split("/")[0])
        if layer != "base" and folder != layer:
            raise SingleHeaderError(f"{by} ({layer}) reaches {name} first, a file of {folder}")
        self.placed[target] = Placed(layer, conditions)
        self.inline(target, layer, conditions, out)


def closure(name: str) -> list[str]:
    """The layers name needs, directly or not, bottom to top."""
    by_name = {layer.name: layer for layer in LAYERS}
    found: set[str] = set()
    todo = list(by_name[name].needs)
    while todo:
        n = todo.pop()
        if n not in found:
            found.add(n)
            todo.extend(by_name[n].needs)
    return [layer.name for layer in LAYERS if layer.name in found]


def preamble() -> list[str]:
    """src/styx.h's lines before its first quoted include: what every header starts with."""
    lines: list[str] = []
    for line in (SRC / "styx.h").read_bytes().decode("utf-8").replace("\r\n", "\n").split("\n"):
        if INCLUDE.match(line):
            break
        if not PRAGMA_ONCE.match(line):
            lines.append(line)
    while lines and lines[0] == "":
        lines.pop(0)
    while lines and lines[-1] == "":
        lines.pop()
    return lines


def generate_all() -> dict[str, str]:
    """Every header's text, by file name."""
    b = Builder()
    for layer in LAYERS:
        out: list[str] = []
        for root in layer.roots:
            path = (SRC / root).resolve()
            if path in b.placed:
                raise SingleHeaderError(f"{root}, a root of {layer.name}, is already in {b.placed[path].layer}")
            b.placed[path] = Placed(layer.name, ())
            b.inline(path, layer.name, (), out)
            out.append("")
        b.chunks[layer.name] = out
    head = preamble()
    texts: dict[str, str] = {}
    for header, parts in HEADERS.items():
        names = set(parts)
        for p in parts:
            names.update(closure(p))
        layers = [layer.name for layer in LAYERS if layer.name in names]
        lines = [
            "#pragma once",
            f"// {header}: generated from src/ by tools/single_header.py; edit src/, not this file.",
            "// Any mix of styx's single headers can be included together.",
            f"// Layers: {', '.join(layers)}.",
            "",
            *head,
            "",
        ]
        for name in layers:
            guard = f"STYX_LAYER_{name.upper()}"
            lines += [f"#ifndef {guard}", f"#define {guard}", *b.chunks[name], f"#endif // {guard}", ""]
        texts[header] = "\n".join(lines)
    return texts


def generate() -> str:
    """styx.h's text."""
    return generate_all()["styx.h"]


def write_file(path: Path, text: str) -> bool:
    """Writes text to path if it differs; returns whether it was written."""
    if path.is_file() and path.read_bytes().decode("utf-8") == text:
        return False
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(text.encode("utf-8"))
    return True


def write_all(directory: Path = OUTPUT_DIR) -> list[str]:
    """Writes every header into directory; returns the names of those that changed."""
    return [name for name, text in generate_all().items() if write_file(directory / name, text)]


def write(path: Path) -> bool:
    """Writes styx.h to path if it differs; returns whether it was written."""
    return write_file(path, generate())


def main(argv: list[str]) -> int:
    try:
        if argv == ["--check"]:
            stale = [
                name
                for name, text in generate_all().items()
                if not (OUTPUT_DIR / name).is_file() or (OUTPUT_DIR / name).read_bytes().decode("utf-8") != text
            ]
            for name in stale:
                print(f"single_headers/{name} is out of date with src/", file=sys.stderr)
            return 1 if stale else 0
        if len(argv) > 1 or (argv and argv[0].startswith("-")):
            print(__doc__, file=sys.stderr)
            return 2
        if argv and argv[0].endswith(".h"):
            write(Path(argv[0]))
        else:
            write_all(Path(argv[0]) if argv else OUTPUT_DIR)
        return 0
    except SingleHeaderError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
