"""Extracts the asm of the functions the benchmark kit studies from built programs.

    python tools/kit/asm.py EXE... [--match TEXT...] [--out DIR]

A function is studied when its symbol contains one of the match texts: by default kit_, the
prefix that marks code in the benchmarks and explorations (see the README's kit paragraph), and
a step's kit entry can add more, such as copy_detail for the library's out-of-line copy paths.
The texts are matched in the mangled symbol, where both compilers keep identifiers whole, so one
text works for clang and MSVC and at every level.

Each EXE gives one file, DIR/<exe name>.kit.asm (default: next to the EXE). It starts with a
list of the functions found, then each function under a header line

    ;; ==== kit_copy_zmm ==== 0x...

so a search for "==== name" finds a function and "==== " steps through them. The name is read
from the symbol, qualified and with simple template arguments (styx::mem::copy_detail::large<64,
true>, kit_fixed_zmm<64>), and the list is sorted by it, so the files of clang and MSVC list the
same functions in the same order. The next line gives the symbol itself.

The disassembly is the linked program's, so it is the code that ran: dumpbin /disasm on Windows
(found through vswhere), objdump on Linux. Functions are kept whole, including what the compiler
inlined into them; calls name their target.
"""

import argparse
import functools
import glob
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

DEFAULT_MATCH = ["kit_"]


def fail(msg: str) -> None:
    print(f"error: {msg}", file=sys.stderr)
    sys.exit(1)


# --- the disassembler ---------------------------------------------------------------------------

@functools.cache
def find_dumpbin() -> str:
    found = shutil.which("dumpbin")
    if found:
        return found
    pf86 = os.environ.get("ProgramFiles(x86)", r"C:\Program Files (x86)")
    vswhere = Path(pf86) / "Microsoft Visual Studio" / "Installer" / "vswhere.exe"
    if not vswhere.is_file():
        fail("vswhere.exe not found: dumpbin comes with Visual Studio's C++ tools")
    r = subprocess.run([str(vswhere), "-latest", "-products", "*", "-property", "installationPath"],
                       capture_output=True, text=True)
    vs = r.stdout.strip().splitlines()[0] if r.stdout.strip() else ""
    tools = sorted(glob.glob(os.path.join(vs, "VC", "Tools", "MSVC", "*", "bin", "Hostx64", "x64", "dumpbin.exe")))
    if not tools:
        fail("dumpbin.exe not found in Visual Studio's C++ tools")
    return tools[-1]


def disassemble(exe: Path) -> list[str]:
    """The program's disassembly, one line per entry, function names on lines of their own
    ending in a colon (dumpbin's form; objdump's is rewritten to it)."""
    if sys.platform == "win32":
        cmd = [find_dumpbin(), "/disasm", "/nologo", str(exe)]
    elif sys.platform == "darwin":
        if not shutil.which("objdump"):
            fail("objdump not found (install Xcode Command Line Tools)")
        cmd = ["objdump", "-d", "--no-show-raw-insn", str(exe)]
    else:
        if not shutil.which("objdump"):
            fail("objdump not found (binutils)")
        cmd = ["objdump", "-d", "--no-show-raw-insn", "-M", "intel", str(exe)]
    r = subprocess.run(cmd, capture_output=True, text=True, errors="replace")
    if r.returncode != 0:
        fail(f"{cmd[0]} failed on {exe}:\n{r.stderr.strip()}")
    lines = r.stdout.splitlines()
    if sys.platform != "win32":
        # objdump: "0000000000401136 <name>:" starts a function.
        lines = [re.sub(r"^[0-9a-f]+ <(.+)>:$", r"\1:", l) for l in lines]
    return lines


def functions(lines: list[str]) -> list[tuple[str, list[str]]]:
    """(symbol, lines) of every function in a disassembly."""
    out: list[tuple[str, list[str]]] = []
    for line in lines:
        if line and not line[0].isspace() and line.endswith(":") and not line.startswith(("Dump of", "File Type", "Disassembly of")):
            out.append((line[:-1], []))
        elif out and line.strip():
            out[-1][1].append(line)
    return out


# --- readable names -----------------------------------------------------------------------------
# Enough of both manglings for the names the kit marks: qualified names, and template arguments
# that are integers, bools, builtin types or plain class names; the first argument beyond that
# shows as "...". A kit_ class local to a function (simd_paths tags each timed loop with one)
# reads "kit_tag in function<arguments>". The header's next line always has the whole symbol.

ITANIUM_BUILTIN = {"v": "void", "b": "bool", "c": "char", "a": "signed char", "h": "unsigned char", "s": "short",
                   "t": "unsigned short", "i": "int", "j": "unsigned", "l": "long", "m": "unsigned long",
                   "x": "long long", "y": "unsigned long long", "f": "float", "d": "double"}
MSVC_BUILTIN = {"M": "float", "N": "double", "H": "int", "I": "unsigned", "D": "char", "E": "unsigned char",
                "F": "short", "G": "unsigned short", "J": "long", "K": "unsigned long", "_J": "long long",
                "_K": "unsigned long long", "_N": "bool"}


def itanium_args(t: str, i: int) -> tuple[str, int]:
    """Template arguments I...E at t[i] (t[i] == "I"): their text and the index after the E."""
    args: list[str] = []
    i += 1
    while i < len(t) and t[i] != "E":
        lit = re.match(r"L([a-z])(n?\d+)E", t[i:])
        if lit:
            v = lit.group(2).replace("n", "-")
            args.append(("true" if v == "1" else "false") if lit.group(1) == "b" else v)
            i += lit.end()
        elif t[i].isdigit() or t[i] == "N":
            name, j = itanium_qualified(t, i)
            if not name:  # a substitution (S_, S1_) inside: not followed
                args.append("...")
                return "<" + ", ".join(args) + ">", len(t)
            args.append(name)
            i = j
        elif t[i] in ITANIUM_BUILTIN:
            args.append(ITANIUM_BUILTIN[t[i]])
            i += 1
        else:
            args.append("...")
            return "<" + ", ".join(args) + ">", len(t)
    return "<" + ", ".join(args) + ">", i + 1


def itanium_qualified(t: str, i: int) -> tuple[str, int]:
    """A name at t[i]: <len><id>[I...E], or N...E of those joined with ::."""
    nested = i < len(t) and t[i] == "N"
    i += 1 if nested else 0
    while nested and i < len(t) and t[i] in "KVr":
        i += 1
    parts: list[str] = []
    while i < len(t):
        m = re.match(r"\d+", t[i:])
        if not m:
            break
        n = int(m.group(0))
        part = t[i + m.end():i + m.end() + n]
        i += m.end() + n
        if i < len(t) and t[i] == "I":
            args, i = itanium_args(t, i)
            part += args
        parts.append(part)
        if not nested:
            break
    if nested and i < len(t) and t[i] == "E":
        i += 1
    return "::".join(parts), i


def itanium_readable(sym: str) -> str:
    name, _ = itanium_qualified(sym, 2)
    local = re.search(r"\d+(kit_\w+?)(?=Z|E|$)", sym)
    if "kit_" not in name and local:
        # Z <function> E <len><kit_tag>: the tag, and the function it is local to.
        tag = local.group(1)
        enc = re.search(r"Z(?=\d|N)", sym[2:])
        where = itanium_qualified(sym, 2 + enc.end())[0] if enc else ""
        return f"{tag} in {where}" if where else tag
    return name or sym


def msvc_number(code: str) -> str:
    """An MSVC-encoded integer: 0-9 stand for 1-10, else hex digits A-P up to an @."""
    neg = code.startswith("?")
    code = code[1:] if neg else code
    if code[0].isdigit():
        value = int(code[0]) + 1
    else:
        value = int("".join("%x" % (ord(c) - 65) for c in code.rstrip("@")), 16)
    return f"-{value}" if neg else str(value)


def msvc_args(rest: str) -> tuple[str, str]:
    """Template arguments up to their closing @: their text and what follows."""
    args: list[str] = []
    while rest and rest[0] != "@":
        num = re.match(r"\$0(\?)?(\d|[A-P]+@)", rest)
        cls = re.match(r"[UV](\w+)@((?:\d|[A-Za-z_]\w*@)*)@", rest)
        builtin = next((k for k in sorted(MSVC_BUILTIN, key=len, reverse=True) if rest.startswith(k)), None)
        if num:
            args.append(msvc_number((num.group(1) or "") + num.group(2)))
            rest = rest[num.end():]
        elif cls:
            scopes = [s for s in re.findall(r"[A-Za-z_]\w*", cls.group(2))]  # back references (digits) left out
            args.append("::".join(list(reversed(scopes)) + [cls.group(1)]))
            rest = rest[cls.end():]
        elif builtin:
            args.append(MSVC_BUILTIN[builtin])
            rest = rest[len(builtin):]
        else:
            args.append("...")
            return "<" + ", ".join(args) + ">", ""
    return "<" + ", ".join(args) + ">", rest[1:]


def msvc_readable(sym: str) -> str:
    """?name@scope@@... or ??$name@<args>@scope@@...: scope::name<args>."""
    local = re.match(r"\?\?\$\w+@U(kit_\w+)@\?\d\?\?\?\$(\w+)@(.*)", sym)
    if local:
        args, _ = msvc_args(local.group(3))
        return f"{local.group(1)} in {local.group(2)}{args}"
    m = re.match(r"\?(\?\$)?(\w+)@", sym)
    if not m:
        return sym
    name, rest = m.group(2), sym[m.end():]
    if m.group(1):
        args, rest = msvc_args(rest)
        name += args
    scopes: list[str] = []
    while rest and rest[0] != "@":
        s = re.match(r"(\w+)@", rest)
        if not s:
            break
        scopes.append(s.group(1))
        rest = rest[s.end():]
    return "::".join(list(reversed(scopes)) + [name])


def readable(sym: str) -> str:
    if sym.startswith("`"):  # dumpbin's own text for a name too long to keep decorated
        return sym.strip("`'")
    if sym.startswith("__Z"):
        return itanium_readable(sym[1:])
    if sym.startswith("_Z"):
        return itanium_readable(sym)
    return msvc_readable(sym) if sym.startswith("?") else sym


# --- extraction ---------------------------------------------------------------------------------

def natural(name: str) -> list[object]:
    """A sort key that orders numbers by value: kit_fixed_zmm<64> before kit_fixed_zmm<128>."""
    return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", name)]


def annotate(line: str) -> str:
    """A call or jump to a named function gets that function's readable name as a comment."""
    m = re.search(r"\b(call|jmp|bl|b)\s+(?:0x)?(?:[0-9a-f]+ <)?(\?[^\s>]+|__?Z[\w.]+)", line)
    return f"{line}  ; {readable(m.group(2))}" if m else line


def extract(exe: Path, matches: list[str], out_dir: Path | None) -> Path:
    found: list[tuple[str, str, list[str]]] = []
    for sym, body in functions(disassemble(exe)):
        if any(m in sym for m in matches):
            found.append((readable(sym), sym, body))
    found.sort(key=lambda f: natural(f[0]))
    out = (out_dir or exe.parent) / f"{exe.stem}.kit.asm"
    out.parent.mkdir(parents=True, exist_ok=True)
    width = max([len(n) for n, _, _ in found] + [8])
    text = [f";; kit asm of {exe.name}: the functions whose symbols hold {', '.join(matches)}",
            f";; {len(found)} functions; search for \"==== name\" to jump to one", ";;"]
    text += [f";;   {n.ljust(width)}  {s}" for n, s, _ in found]
    for n, s, body in found:
        text += ["", f";; ==== {n} ====", f";; symbol: {s}"] + [annotate(l) for l in body]
    out.write_text("\n".join(text) + "\n", encoding="utf-8", newline="\n")
    return out


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("exe", nargs="+", type=Path)
    ap.add_argument("--match", nargs="+", default=[], help="texts besides kit_ that mark a studied function")
    ap.add_argument("--out", type=Path, default=None, help="directory for the .kit.asm files (default: next to each program)")
    args = ap.parse_args()
    matches = DEFAULT_MATCH + [m for m in args.match if m not in DEFAULT_MATCH]
    for exe in args.exe:
        if not exe.is_file():
            fail(f"{exe}: no such program")
        out = extract(exe, matches, args.out)
        print(f"{out}")


if __name__ == "__main__":
    main()
