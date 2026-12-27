"""build.py with clang, the one that zig ships: python zig.py test physics is
python build.py test physics -Dcompiler=clang. See build.py."""

import sys

import build

if __name__ == "__main__":
    sys.exit(build.main(sys.argv[1:], "clang"))
