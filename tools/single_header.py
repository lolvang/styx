"""Generates the single header (single_headers/styx.h) from src/styx.h with quom.

    python tools/single_header.py [output]     write the single header (default single_headers/styx.h)
    python tools/single_header.py --check      exit 1 if single_headers/styx.h differs from src/

quom writes CRLF on Windows; the output is written with LF, as the file is stored in the repo.
quom is run as `python -m quom` with this script's Python, or as the QUOM environment variable
names it. Install it with: python -m pip install --user quom

build.zig runs this script (zig build regenerates the header before building the tests) and
build.py imports it.
"""

import os
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
INPUT = ROOT / "src" / "styx.h"
OUTPUT = ROOT / "single_headers" / "styx.h"


class SingleHeaderError(Exception):
    pass


def quom_command() -> list[str]:
    exe = os.environ.get("QUOM")
    return [exe] if exe else [sys.executable, "-m", "quom"]


def generate() -> str:
    """The single header's text, with LF line endings."""
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "styx.h"
        r = subprocess.run(quom_command() + [str(INPUT), str(out)], capture_output=True, text=True)
        if r.returncode != 0 or not out.is_file():
            text = (r.stderr or r.stdout).strip()
            if "No module named quom" in text:
                text = "quom is not installed: python -m pip install --user quom (or set QUOM)"
            raise SingleHeaderError(f"quom failed: {text}")
        return out.read_bytes().decode("utf-8").replace("\r\n", "\n")


def write(path: Path) -> bool:
    """Writes the single header to path if it differs; returns whether it was written."""
    text = generate()
    if path.is_file() and path.read_bytes().decode("utf-8") == text:
        return False
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(text.encode("utf-8"))
    return True


def main(argv: list[str]) -> int:
    try:
        if argv == ["--check"]:
            current = OUTPUT.read_bytes().decode("utf-8") if OUTPUT.is_file() else ""
            if generate() == current:
                return 0
            print(f"{OUTPUT.relative_to(ROOT)} is out of date with src/", file=sys.stderr)
            return 1
        if len(argv) > 1 or (argv and argv[0].startswith("-")):
            print(__doc__, file=sys.stderr)
            return 2
        write(Path(argv[0]) if argv else OUTPUT)
        return 0
    except SingleHeaderError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
