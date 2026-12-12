# The styx benchmark kit

The kit measures styx on your computer and packs the results into one file that you send back to us. It builds styx's benchmarks and a selection of its explorations with two compilers, runs them, and keeps the machine code of the functions we study. We use the results to see how styx's code behaves on CPUs we don't have, such as Intel cores with AVX-512.

Nothing is sent anywhere by the kit. It writes one archive on your disk, and you decide whether to send it.

## What you need

The kit builds from source, so it needs a compiler toolchain. On Windows it uses clang (through zig) and Microsoft's compiler; on Linux, clang (through zig) and gcc.

### Windows

- [git](https://git-scm.com/), to get the code.
- [Python](https://www.python.org/) 3.10 or later.
- [zig](https://ziglang.org/download/) 0.17.1, unpacked anywhere, with its folder on the PATH.
- Visual Studio 2022 or later with the workload "Desktop development with C++": either [Visual Studio Community](https://visualstudio.microsoft.com/vs/community/) (free), or, without the IDE, the Build Tools, from [Visual Studio's downloads page](https://visualstudio.microsoft.com/downloads/) under "Tools for Visual Studio", "Build Tools for Visual Studio 2026". The kit finds it by itself; no Developer prompt is needed.

---

### Linux (x86-64)

- git, Python 3.10 or later, g++ and binutils (for objdump), from your distribution:

```sh
sudo apt install git python3 g++ binutils      # Debian, Ubuntu
sudo dnf install git python3 gcc-c++ binutils  # Fedora
sudo pacman -S git python gcc binutils         # Arch
```

- [zig](https://ziglang.org/download/) 0.17.1, unpacked anywhere, with its folder on the PATH.

## Running it

Get the code at the commit we sent you, then run the kit from the repository's folder:

```sh
git clone https://github.com/lolvang/styx.git
cd styx
git checkout <commit>
python tools/kit/run.py          # on Linux: python3 tools/kit/run.py
```

Please close other programs first and leave the computer alone while it runs: the timings are only useful on an otherwise idle machine. The kit pins every timed program to one of the fastest cores, which it chooses and prints; `--cpu=<n>` picks another.

The kit only runs on a clean checkout, so the results match the commit exactly. If you changed something, it lists the changed files and stops.

## How long it takes

The full run, the default, does everything and takes about two hours on our 16-core Ryzen 9 9950X3D; a slower computer takes longer. If you can't spare that, a smaller size runs a subset we chose, the most useful parts first. Each size includes the ones before it.

```sh
python tools/kit/run.py --size=small     # about 10 minutes here
python tools/kit/run.py --size=medium    # about 35 minutes here
python tools/kit/run.py --size=large     # about 1 hour here
python tools/kit/run.py --list           # the sizes, what each holds and our times
```

The times are our estimates from the programs' run times here, plus building; only the small size has been timed whole. The run builds and runs everything four times: two compilers, each building every CPU level once for the oldest CPU that level supports and once for your CPU.

## What the archive holds

At the end the kit prints the archive's name: `build/kit/styx-results-<cpu>-<date>.tar.xz`, a few MB for the small size and more for the full one. Windows' own tar, 7-Zip and Linux's tar open it. It holds:

```
machine.json                                   this computer, see below
run.log                                        each build and run: command, exit code, seconds
<compiler>/<oldest|native>/build.txt           the build commands' output, with any compiler errors
<compiler>/<oldest|native>/<step>.txt          each benchmark's output
<compiler>/<oldest|native>/<program>.txt       each exploration program's output
<compiler>/<oldest|native>/asm/*.kit.asm       the machine code of the studied functions
```

machine.json describes the computer and the run, and the kit prints it at the start so you can see what is sent. It holds no user name, host name, file path or anything else about you:

| field | what it holds |
|---|---|
| kit | the size, the compilers, the two builds, the core the programs ran on, the start time |
| cpu | vendor, model name, family, model and stepping; zig's name for the CPU; styx's CPU levels it has; the instruction-set flags that matter to styx and the full list; cores, threads and core classes (hybrid CPUs); cache sizes |
| os | Windows or Linux, its version, and the distribution on Linux |
| styx | the commit, and the files you changed if you ran with `--dirty` |
| compilers | the versions of zig, MSVC or g++ |
| python | Python's version |

## If something fails

A program that fails to build or crashes doesn't stop the run: the kit logs it and goes on, and `run.log` ends with the list of what failed. The compiler's errors are in the archive's `build.txt`, so please send the archive anyway, with a note about what you saw.

If the kit stops before it starts, it says what is missing (zig, Visual Studio, g++ or objdump) and how to get it.
