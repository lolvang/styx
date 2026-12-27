"""build.py with MSVC: python msvc.py test physics is python build.py test physics
-Dcompiler=msvc. See build.py."""

import sys

import build

if __name__ == "__main__":
    sys.exit(build.main(sys.argv[1:], "msvc"))
