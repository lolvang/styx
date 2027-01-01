# Building and tools

This is how styx is built, tested and benchmarked. One script, `build.py` in the repository root,
does all of it with every compiler, and this folder holds what it and the other scripts are made
of: the compilers' flags, the generator of the single headers, the Linux containers and the
benchmark kit. The library itself needs none of this: including a header from `src/` or
`single_headers/` is enough.

To build the tests and run them, with Python 3 and Zig on the PATH:

```sh
python build.py test
```

All commands here are run from the repository root.

- [Compilers and platforms](#compilers-and-platforms)
- [Requirements](#requirements)
- [Running a step](#running-a-step)
- [Common commands](#common-commands)
- [Options](#options)
- [Steps](#steps)
- [Editors](#editors)
- [The benchmark kit](#the-benchmark-kit)
- [Regenerating the single headers](#regenerating-the-single-headers)
- [Files](#files)

## Compilers and platforms

`build.py` builds and runs everything, with the same steps and options for every compiler. The
compiler is clang, the one that zig ships, unless `-Dcompiler=msvc` or `-Dcompiler=gcc` says
otherwise. `python zig.py` and `python msvc.py` are short for `python build.py` with clang and with
MSVC. clang and MSVC run on x86-64 Windows, clang and gcc on x86-64 Linux. On a Windows machine with
Docker, `python tools/linux/linux.py <step> [options]` runs it with clang in a Debian
container (see the script for its options). `python tools/linux/gcc.py [g++ flags]` builds and
runs the tests with gcc at every level the same way (debug by default, `-O2` for optimised), and
`python tools/linux/gcc.py bench-chains` (or `bench-simd-paths`, `bench-mixed`, `bench`) runs a
benchmark with gcc as `build.py` runs it with clang; gcc is built on Linux only. The benchmark
results in this repo were run on Windows unless they say otherwise. clang on Linux is the same
compiler as on Windows, so its timings should carry over roughly; to compare gcc
with clang, run both in the same container (`linux.py` and `gcc.py`), not against the Windows
numbers.

The builds are for the machine they run on unless told otherwise: the target CPU defaults to
this machine's CPU (`-Dcpu`), and the CPU level of the tests to the highest that target CPU has
(`-Dlevel`). The benchmarks instead build each level with its oldest target CPU (`-Dbench-cpu`).
A target CPU or level this machine can't run is an error, since the step would fail when it runs
the programs.

## Requirements

- **All:** Python 3, its standard library alone.
- **clang:** [Zig](https://ziglang.org/) 0.17.1 on the PATH. Only its compiler is used (`zig c++`),
  as the easiest clang to install: one folder, with the C++ library and every target's headers.
- **MSVC:** Visual Studio (or its Build Tools) with the C++ workload. `build.py` finds it with
  vswhere (or the `VCVARSALL` environment variable naming `vcvarsall.bat`), so any prompt works.
- **gcc:** g++ on the PATH.
- **macOS (Apple Silicon / ARM64):** Xcode Command Line Tools (`clang++`) and Python 3.
  `python3 macos.py <step> [options]` drives the same steps (`test`, `test-headers`, `validate`,
  `explore`, `bench`, `bench-simd-paths`, `bench-mixed`, `bench-chains`, `simulate`) with Apple
  `clang++`, writing to `build/apple-clang/<step>/`, and defaults to `VECMATH_NEON` with
  `-mcpu=native` (or `-Dcpu=apple-m1` for portable Apple Silicon builds).
- **ARM64 Linux and Windows:** clang builds the `neon` and `scalar` levels when the target is ARM64,
  also from another machine: `python build.py test-all -Dtarget=aarch64-linux-musl -Drun=false`.
  These builds are compiled, not run, so far. MSVC can't compile the NEON code: its NEON types are
  all one type, which the overloads need to tell apart.

## Running a step

```sh
python build.py <step> [options]
python build.py <step> [options] -Dcompiler=msvc
```

Three steps run things by name: `explore` the explorations, `validate` the validations and
`simulate` the simulations. The words after one of them are its own: `-l` lists the names, or
the names (separated by commas) come first and the programs' arguments after them.

```sh
python build.py explore -l
python build.py explore hull-lean small
python build.py validate hull-grid,mem-copy
python build.py simulate local-to-world --runs 5
```

Options are `-Dname=value`, or a bare `-Dname` for a true bool. `-l` lists the steps, `-h` the
options. With no step, the test program is built and not run.

Only what changed is built again: beside each program is what it was built from, the command and
every file that the compiler read. Compiles go in parallel. Programs run one after another, so that
benchmark timings don't compete; only the test steps run several at a time, and show what each wrote
when it is done.

What a step means in a compiler's flags is in `tools/compilers.py`, one class per compiler. zig
keeps a copy of every object it compiles and never deletes one, so `build.py` gives it a folder for
each run and deletes that afterwards. Its global cache holds the C++ library, built once for each
CPU and target, which is why the first build for a new one takes longer.

Every step puts its programs in `build/<compiler>/<step>/`, on Windows each with its PDB and
absolute source paths, so a debugger (RemedyBG, RAD Debugger, WinDbg or cdb) can start them from a
fixed path. `-Drun=false` builds a step without running it.

## Common commands

Debug build of the tests, run:

```sh
python build.py test
```

The tests of one layer alone, while working in it (`test-all` takes the name too):

```sh
python build.py test physics
```

Only the layers and CPU levels that the changes since its last passing run need
([how it finds them](../test/README.md#only-what-a-change-needs)):

```sh
python build.py test needed
```

Release build of the tests at every CPU level this machine has:

```sh
python build.py test-all --release=fast -Dcompiler=msvc
```

Tests at one level, with the oldest target CPU of that level:

```sh
python build.py test -Dlevel=avx -Dcpu=sandybridge
```

A benchmark, and the same benchmark with debug builds:

```sh
python build.py bench-simd-paths
```

```sh
python build.py bench-simd-paths -Doptimize=debug -Dcompiler=msvc
```

A validation, and every validation of a group (`all` runs them all):

```sh
python build.py validate hull-grid
```

```sh
python build.py validate collision -Dcompiler=msvc
```

An exploration:

```sh
python build.py explore sincos-accuracy
```

A build to debug, not run:

```sh
python build.py test -Drun=false -Dcompiler=msvc
```

## Options

<!-- build:options -->
| Option | Values | Default | What it does |
|---|---|---|---|
| `-Dcompiler=<compiler>` | `clang`, `msvc`, `gcc` | clang | The compiler: clang as zig ships it, MSVC (Windows) or gcc (Linux); programs go to `build/<compiler>/` |
| `-Dlevel=<level>` | `scalar`, `v1`, `v2`, `avx`, `v3`, `v4`, `neon` | the target CPU's highest | CPU level the tests build styx for (`VECMATH_<LEVEL>`); a level the target CPU lacks is an error |
| `-Dlevels=<levels>` |  | every level the target CPU has | The CPU levels test needed chooses from, separated by commas: `-Dlevels=scalar,v4` |
| `-Dfast-trig`, `-Dfast-trig=false` | `true`, `false` | on with `-Dfast-simd`, else off | Fast trigonometry (`VECMATH_FAST_TRIG`) instead of quality; false defines it as 0, which keeps quality trigonometry with `-Dfast-simd` |
| `-Dfast-simd`, `-Dfast-simd=false` | `true`, `false` | false | Fastest SIMD algorithm per operation, not bit-identical between levels (`VECMATH_FAST_SIMD`) |
| `-Dmem-poison`, `-Dmem-poison=false` | `true`, `false` | false | Build the tests with `STYX_MEM_POISON`: the arenas poison (under ASan) or fill with 0xDD the memory at and above their position |
| `-Dasan`, `-Dasan=false` | `true`, `false` | false | Build the tests with -fsanitize=address (AddressSanitizer); MSVC and gcc only: zig ships no ASan runtime |
| `-Dsingle-header=false` | `true`, `false` | true | Regenerate the single headers in `single_headers/` from `src/` before building |
| `-Drun=false` | `true`, `false` | true | Run the step's programs; false only builds them, each with its PDB in `build/<compiler>/<step>/`, to start in a debugger |
| `-Dpargs=<pargs>` | arguments separated by spaces, e.g. short `--runs=3` | none | Program arguments: passed to each test program the step runs (test, test-all, test-min-cpu), and to validate, simulate and explore after the words given there; split at spaces; a '...' or "..." part keeps its spaces and loses its quotes, with no escapes |
| `-Doptimize=<mode>` | `debug`, `safe`, `fast`, `small` | debug; benchmarks and explorations: fast | Optimize mode; MSVC has no safe or small mode and builds them with its release flags |
| `--release[=mode]` | `fast`, `safe`, `small` | off | The same as `-Doptimize=<mode>`; a bare `--release` is an error (the project names no preferred mode) |
| `-Dcpu=<cpu>` | `native`, `x86_64`, `x86_64_v2`, `sandybridge`, `x86_64_v3`, `x86_64_v4` | native, this machine | Target CPU: the instructions the compiler may use (MSVC: the -arch switch; clang takes any zig CPU name); a CPU this machine can't run is an error |
| `-Dtarget=<target>` | a zig target, e.g. `x86_64-linux-gnu` | native, this machine | Target OS and ABI; another system's programs are built and not run |
| `-Dbench-cpu=<cpu>` | native or a CPU name as for `-Dcpu` | each level's oldest CPU | the bench-* steps: CPU for every SIMD level's build; a CPU this machine can't run is an error |
| `-Dbench-scalar-cpu=<cpu>` | native or a CPU name as for `-Dcpu` | the CPU of the level it is compared with | the bench-* steps: CPU for the scalar builds; a CPU this machine can't run is an error |
| `-Dprogram-cpu=<program-cpu>` | `target`, `oldest` | each entry's cpu | the `programs.json` steps (explorations): build every program for the target CPU, or each level for its oldest CPU (a program without levels: the oldest CPU of the target's highest level) |
| `-Dfavor=<favor>` | `blend`, `AMD64`, `INTEL64` | blend | the bench-* and `programs.json` steps: MSVC's `/favor`, which tunes the code for one CPU vendor |
| `-Dbench-asm`, `-Dbench-asm=false` | `true`, `false` | false | bench-mixed, bench-chains and simulate: also write each program's asm listing, gzipped, with source lines, to `build/msvc/<step>/<program>.asm.gz` (MSVC only, the others write none; about 6 s more per program) |
<!-- /build:options -->

With MSVC, `-Dcpu` picks the `-arch` switch: `x86_64_v3` → `-arch:AVX2`, `x86_64_v4` →
`-arch:AVX512`, `sandybridge` → `-arch:AVX`, none for older CPUs. Debug test builds use `-W4 -WX`
on MSVC, so warnings fail them. With clang only `test-headers` does that, with `-Wall -Wextra`.

## Steps

<!-- build:steps -->
**Tests**

| Step | What it does | Builds |
|---|---|---|
| `install` | Build the test program without running it (default step) | `-Dlevel`, for the target CPU |
| `test` | Build and run the Catch tests, or one layer's: test physics; test needed runs only the layers and levels that the changes since its last run need | `-Dlevel`, for the target CPU |
| `test-all` | Build and run the tests, or one layer's, for every CPU level the target CPU has | every level the target CPU has, for the target CPU |
| `test-min-cpu` | Build and run the tests, or one layer's, for every CPU level, each built for the oldest CPU it runs on | every level, each for its oldest CPU |
| `test-headers` | Build and run `test/single_headers/`: each single header compiled alone and in mixes, each layer it holds used once, so a missing layer fails to compile; warnings are errors (clang's -Wall -Wextra, MSVC's -W4) | `-Dlevel` and scalar, and `styx.h` at every level, for the target CPU |

**Validations**

| Step | What it does | Builds |
|---|---|---|
| `validate` | Run the validations named (python `build.py` validate hull-grid,mem-copy; a group such as hull; all builds the program, all run runs every validation): the tests' checks on large inputs, run only when named; validate -l lists them | `-Dlevel`, for the target CPU, release unless an optimize mode is given |

**Benchmarks**

| Step | What it does | Builds |
|---|---|---|
| `bench` | Run every benchmark in `benchmarks/` | bench-simd-paths, then bench-mixed, then bench-chains |
| `bench-simd-paths` | Benchmark every SIMD level against scalar code (release builds) and compare them | v1 to v4 (those this machine has; on ARM64 neon), each for its oldest CPU or `-Dbench-cpu`, next to scalar code for the same CPU or `-Dbench-scalar-cpu` |
| `bench-mixed` | Benchmark generated programs of mixed operations per SIMD level against scalar code, with fitted per-operation costs | as bench-simd-paths |
| `bench-chains` | Benchmark real kernels (graphics, animation, physics, geometry, filtering) per SIMD level against scalar code, with models from each operation alone and fitted per-operation costs | as bench-simd-paths |
| `simulate` | Benchmark the long-running simulations named (python `build.py` simulate local-to-world `--runs` 5; all builds every one, all run runs them) per SIMD level against scalar code, each reported alone; simulate -l lists them; not part of bench | as bench-simd-paths |

**Explorations**

| Step | What it does | Builds |
|---|---|---|
| `explore` | Run the explorations named (python `build.py` explore hull-lean small: the names, then the programs' arguments; all builds every one, all run builds and runs them); explore -l lists them | each named exploration's programs (`programs.json`), in release |

**The explorations, by name** (`python build.py explore <name>`)

| Name | What it does | Builds |
|---|---|---|
| `sincos-bench` | Speed of the `sin/cos` variants in `explorations/sincos` | the target CPU (needs v3 or higher, else left out) |
| `address-space` | Which 1 TiB slots of the address space are in use at start-up, and where `os::reserve_at` is refused, in `explorations/address_space` | the target CPU |
| `region-dump` | A scene dumped from a region and restored or mapped in a new process: identical results, and the time against a rebuild, in `explorations/region_dump` | the target CPU |
| `atan2-bench` | Speed of styx::atan2 against std::atan2 in `explorations/atan2` | the target CPU |
| `float-shapes` | Shapes, contact queries, manifolds and hulls stored in float and computed in double, in `explorations/float_shapes` | the target CPU |
| `mixed-precision` | A float hull's support scan computed in fp32: the widened fp64 scan against an fp32 scan and an exact fp32 filter decided in fp64, accuracy and speed per level, in `explorations/mixed_precision` | v4, v3, avx, v2, v1, scalar, neon, each for its oldest CPU |
| `packed-float3` | Packed 12-byte float3 arrays against vec3f's 16 bytes in `explorations/packed_float3` | the target CPU |
| `sincos-accuracy` | Accuracy of the `sin/cos` variants in `explorations/sincos` | the target CPU (needs v1 or higher, else left out) |
| `mat4-inverse-accuracy` | Accuracy of the mat4 inverse variants in `explorations/mat4_inverse` | the target CPU (needs avx or higher, else left out) |
| `mat4-determinant-accuracy` | Accuracy of the mat4 determinant variants in `explorations/mat4_determinant` | the target CPU (needs avx or higher, else left out) |
| `quat-mul-order-accuracy` | Accuracy of the quat product's summation orders in `explorations/quat_mul_order` | the target CPU |
| `fma-accuracy` | Accuracy of the plain and fused forms of the vector operations in `explorations/fma` | the target CPU |
| `mat4-avx-paired-exact` | mat4 determinant and inverse variants against the former scalar (cofactor) formulas in `explorations/mat4_avx_paired` | v4, v3, avx, each for its oldest CPU |
| `mat4-avx-paired-speed` | mat4 determinant and inverse variants timed in `explorations/mat4_avx_paired` | v4, v3, avx, each for its oldest CPU |
| `quat-rotate-exact` | SIMD quat rotate against the scalar formula in `explorations/quat_rotate` | v3, avx, v1, for the target CPU |
| `quat-rotate-accuracy` | Accuracy of rotate and `rotate_fast` for unit and drifted quaternions in `explorations/quat_rotate` | the target CPU |
| `mat3-inverse-exact` | SIMD mat3 inverse against the scalar formula in `explorations/mat3_inverse` | v3, avx, v1, for the target CPU |
| `mat2-mul-vec-exact` | SIMD mat2 * vec2 and vec2 * mat2 against the scalar formulas in `explorations/mat2_mul_vec` | v3, avx, v1, for the target CPU |
| `mat2-add-exact` | SIMD mat2f / mat2 a + b, a - b, += and -= against the scalar formulas in `explorations/mat2_add` | v3, avx, v1, for the target CPU |
| `mat2-add-l1` | mat2 a + b loop shapes in L1 and at the bench size in `explorations/mat2_add` | the target CPU (needs v3 or higher, else left out) |
| `mat3-mul-vec-exact` | SIMD mat3 * vec3 and vec3 * mat3 against the scalar formulas in `explorations/mat3_mul_vec` | v3, avx, v1, for the target CPU |
| `avx-vec3-dot-exact` | avx / avx2 vec3 dot against the scalar formula in `explorations/avx_vec3_dot` | v3, avx, for the target CPU |
| `avx-vec4-dot-exact` | avx / avx2 vec4 and quat dot, len and norm against the scalar formulas in `explorations/avx_vec4_dot` | v3, avx, for the target CPU |
| `sse4-dot-exact` | sse4 dot / `len_sqr` against `_mm_dp_ps` in `explorations/sse4_dot` | the target CPU (needs v2 or higher, else left out), with `VECMATH_V2` |
| `sse-norm-exact` | sse4 / sse2 vec4f and quatf norm against the old formula in `explorations/sse_norm` | v2, v1, for the target CPU |
| `sse-norm-speed` | dpps, `sqrt_ps` and `sqrt_ss` norms timed in one executable in `explorations/sse_norm` | the target CPU (needs v3 or higher, else left out) |
| `fast-norm-variants` | Precision and speed of the norm variants in `explorations/fast_norm` | the target CPU (needs v3 or higher, else left out) |
| `fast-norm-soft-sqrt` | Divider-free exact sqrt in `explorations/fast_norm` | the target CPU (needs v3 or higher, else left out) |
| `fast-norm-divider` | Throughput and latency of sqrt, div and rsqrt in `explorations/fast_norm` | the target CPU (needs v3 or higher, else left out) |
| `mat4f-avx-exact` | mat4f operations against the scalar formulas in `explorations/mat4f_avx` | v4, v3, avx, v2, v1, each for its oldest CPU |
| `double-sse-exact` | double vector operations against the scalar formulas in `explorations/double_sse` | v2, v1, scalar, each for its oldest CPU |
| `mat4f-avx-speed` | mat4f a * b on scalar, sse4 and zmm code timed in `explorations/mat4f_avx` | the target CPU (needs v4 or higher, else left out) |
| `mat4-align` | mat4 (double) operations at different offsets from a 64-byte boundary in `explorations/mat4_align` | v4, v3, each for its oldest CPU |
| `mat4-inverse-zmm-exact` | mat4 and mat4f inverse with the 2x2 block products in zmm registers, against the library's bits, in `explorations/mat4_inverse_zmm` | the target CPU (needs v4 or higher, else left out) |
| `mat4-inverse-zmm-speed` | mat4 and mat4f inverse with the 2x2 block products in zmm registers, timed in `explorations/mat4_inverse_zmm` | the target CPU (needs v4 or higher, else left out) |
| `mat4-inverse-path-exact` | mat4 and mat4f inverse with a shorter critical path, against the library's bits, in `explorations/mat4_inverse_path` | v4, v3, avx, v2, v1, for the target CPU |
| `mat4-inverse-path-speed` | mat4 and mat4f inverse with a shorter critical path, timed in `explorations/mat4_inverse_path` | v4, v3, avx, v2, for the target CPU |
| `avx-float-exact` | AVX, FMA and AVX-512 candidates for mat3f, quatf and vec3f against the library's bits, in `explorations/avx_float` | v4, v3, avx, each for its oldest CPU |
| `avx-float-speed` | AVX, FMA and AVX-512 candidates for mat3f, quatf and vec3f timed against the library, in `explorations/avx_float` | v4, v3, avx, each for its oldest CPU |
| `wide-aligned-exact` | wider-register matrix code ruled out before the present alignments, against the library's bits, in `explorations/wide_aligned` | v4, v3, avx, each for its oldest CPU |
| `wide-aligned-speed` | wider-register matrix code ruled out before the present alignments, timed against the library, in `explorations/wide_aligned` | v4, v3, avx, each for its oldest CPU |
| `arena-push-speed` | styx arena pushes against `new/delete`, `malloc/free` and std::vector, timed in `explorations/arena_push` | the target CPU |
| `arena-stats-cost` | the cost of memory statistics counters on an arena's push fast path, timed in `explorations/arena_stats` | the target CPU |
| `arena-fill-speed` | ways to fill a styx arena with data (copy from an array, or compute each element) against memcpy and std::vector, timed in `explorations/arena_fill` | the target CPU |
| `mem-copy-speed` | run-time size copies (styx pieces, rep movsb, memcpy, non-temporal stores) from 16 bytes to 64 MiB, timed in `explorations/mem_copy` | v4, v3, v2, for the target CPU |
| `mem-set-speed` | mem::set against the C runtime's memset and rep stosb from 16 bytes to 100 MiB, timed in `explorations/mem_set` | v4, v3, v2, for the target CPU |
| `mem-equal-speed` | run-time size equality compares (memcmp, `str_slice's` words, overlapping blocks per factor of 4) from 0 bytes to 64 KiB, timed in `explorations/mem_equal` | v4, v3, v2, for the target CPU |
| `mem-compare-speed` | run-time size three-way compares (memcmp, big-endian words and SIMD masks per factor of 4, AVX-512 masked loads) from 0 bytes to 64 KiB, timed in `explorations/mem_equal` | v4, v3, v2, for the target CPU |
| `mem-masked-speed` | mem::copy, mem::equal and mem::compare at v4 with and without zmm (masked zmm or ymm below 64 bytes; the classes, loops and `copy_stream` up to 16 MiB), and a probe for the clock drop after one 512-bit instruction, in `explorations/mem_masked` | v4, for the target CPU |
| `arena-array-speed` | ways to grow an array on an arena (in place, by copying, a dedicated arena) against std::vector, with the bytes each wastes, timed in `explorations/arena_array` | the target CPU |
| `block-reads-speed` | reading an array kept in fixed blocks behind a directory (in order and at random indexes) against one contiguous array, timed in `explorations/block_reads` | the target CPU |
| `arena-map-speed` | open-addressing hash maps on an arena, with and without erase by marking, against `std::unordered_map` and std::map, timed in `explorations/arena_map` | the target CPU |
| `arena-string-speed` | an arena string builder and string slices against std::string and `std::string_view`, timed in `explorations/arena_string` | the target CPU |
| `collision-bench` | GJK and EPA against MPR on the thesis's five shapes over a sweep of the share of intersecting pairs, timed in `explorations/collision` | the target CPU |
| `collision-hybrid` | A depth query with MPR on the cores first and GJK or EPA from MPR's state only when needed, against `gjk_epa_contact(`) and MPR on the thesis's five shapes, timed in `explorations/collision` | the target CPU |
| `hull-memory` | Quickhull's scratch high-water mark and build time with the face mesh's lists in blocks from 16 KB down to one element (one instantiation per size), in `explorations/hull_memory` | the target CPU |
| `hull-centre` | A hull's centre of mass from support points over a levelled table of evenly spread directions, against Quickhull's exact centre, with the cost of each, in `explorations/hull_centre` | the target CPU |
| `hull-points` | A hull kept as its points only (no Quickhull, no faces), with and without an interior-point filter, against `make_hull_data`: creation, support and contact() cost, in `explorations/hull_points` | the target CPU |
| `hull-features` | Hull manifold features from the support function alone (a cone of support samples round the normal, faces checked exactly by a support call), against `make_hull_data's` faces, in `explorations/hull_features` | the target CPU |
| `hull-cells` | Per-cell candidate lists over the direction table for a points-only hull: support and feature queries on a short list instead of every point, against the full scan, in `explorations/hull_cells` | the target CPU |
| `hull-lean` | A lean Quickhull on the thesis EPA's triangle structure (no face merging), giving vertex adjacency and the exact centre, against `make_hull_data`: build cost, memory, soundness, hill-climbing support, in `explorations/hull_lean` | the target CPU |
| `hull-matrix` | Every implemented hull builder, option set and storage layout pair on the standard point sets: build time, memory, counts, error, support scan and climb, and manifold() against every implicit shape type, one table per measure, in `explorations/hull_matrix` | the target CPU |
| `hull-plain` | The plain hull build (Quickhull on plain arrays, `quickhull_options::plain_points`) for few points, with Quickhull's furthest-face, extremes-first and filter tricks switchable, against Quickhull and the grid hull on simple, noisy and larger point sets: the same hulls, and ns per build (check: checks only), in `explorations/hull_plain` | the target CPU |
| `hull-warm` | The support directions real contact() calls pass to hulls (resting, sliding, tumbling), replayed through hill climbing from vertex 0, the 26-direction table and the previous answer, in `explorations/hull_warm` | the target CPU |
| `hull-climb` | The size limit for the climbing hull support: the library's SIMD scan against its climb from the start table on `make_hull_data's` hulls from 32 to 1,024 vertices, in `explorations/hull_climb` | v4, v3, avx, v2, v1, scalar, neon, each for its oldest CPU |
| `hull-split` | EXPERIMENT: the library's split of hull faces of 5 or more corners into pieces of up to 4 corners with lowered corners, against the same hulls unsplit (the hook `STYX_HOOK_SPLIT_FACES` false): structure, build cost, convexity, the support's shortfall, the time of `gjk_epa_contact` and manifold, and their answers against the unsplit double hull with the face the manifold picks, in `explorations/hull_split` | v3, v1, neon, each for its oldest CPU |
| `combined-shapes` | Several convex parts in one body: their poses about the common centre of mass, the mass, and finding which parts of two bodies may touch, by a list or a tree, in one body's frame or in both, in `explorations/combined_shapes` | v4, v3, v1, neon, each for its oldest CPU |
| `body-contacts` | How many contacts blocks cracked into 1 to 512 pieces get, lying flat, on each other, on an edge and in a heap, how many different normals those have, and what they cost a step with one contact for each normal or one for each two parts, in `explorations/body_contacts` | v4, v3, v1, neon, each for its oldest CPU |
| `hull-cut` | A convex hull cut by planes inside a frame, straight on its faces against building each piece again with `make_hull_data`: planes in awkward places, pieces cut again and again, the time for one plane and for breaking a hull into cells, in `explorations/hull_cut` | v4, v3, v1, neon, each for its oldest CPU |
| `hull-apex` | EXPERIMENT: an apex on every hull face of 5 or more corners (a fan of triangles, lifted until convex), the same on the double hull and the float hull: structure, build cost, convexity, the support against the furthest real vertex, query time, and `gjk_epa_contact`, manifold and `cap_manifold` against the double hull, in `explorations/hull_apex` | v3, v1, neon, each for its oldest CPU |
| `float-builds` | Float hulls from rounded vertices: today's converter against an exact rebuild (and the polygon layout's angle merge on it): structure, convexity, the climb against the scan, EPA's exits and the manifold, in `explorations/float_builds` | v4, v3, avx, v2, v1, scalar, neon, each for its oldest CPU |
| `exception-lists` | EXPERIMENT: the exception faces' memory on the shapes the other explorations build, as built and turned: float hull vertices and faces, faces listed, their corners, fp32 copies, the largest face, the cones' share of directions and the size with the lists over without, in `explorations/exception_lists` | the target CPU |
| `fp32-support` | EXPERIMENT: a float hull's support in fp32 only, with and without EPA allowing for its shortfall, in `gjk_epa_contact`, contact and manifold: time, support calls, and errors against a double hull of the same values, in `explorations/fp32_support` | v4, v3, avx, v2, v1, scalar, neon, each for its oldest CPU |
| `support-scan` | The support scan on one array of vec3 against the library's on x, y and z arrays and the polygon hull's scalar loop, 8 to 16,384 points: avx strategies (transpose, hadd, blends, halves), AVX-512 ones (permutex2var, blend, gather, 8-wide arrays) and blocks without index lanes, in `explorations/support_scan` | v4, v3, avx, v2, v1, each for its oldest CPU |
| `hull-faces` | How much of `hull_data` the contact manifold's face and the debug mesh need: faces with normals, faces alone, ordered or unordered neighbours alone, normals with ordered neighbours; time, answers against today's, build cost and memory per hull, in `explorations/hull_faces` | the target CPU |
| `manifold-face` | The contact manifold's hull face: the scan of every normal against the face round the support vertex, and the simplified lean hull with the cut at the margin against the manifold before, in resting and hull-pair scenes, with the manifold's and the build's cost, in `explorations/manifold_face` | the target CPU |
| `manifold-cap` | The cap manifold: each core's part within the slab under its support plane (a hull's by walking its neighbours), the two caps intersected on the contact plane and cut at the margin, against the face manifold, in resting, stability, hull-pair and cost scenes, and the option matrix of both library manifolds, in `explorations/manifold_cap` | the target CPU |
| `solver` | The solver: a test world split along the solver's components (bodies, contacts, rows, core) with Box3D's soft step as the baseline and AVBD beside it, on stacks, a pyramid, a chain, mass ratios, a slope, drops and hulls, with the face and the cap manifold, in `explorations/solver` | the target CPU |
| `seams` | Bodies sliding over ground made of several static bodies: why they catch on the seams, and a pass over all of a body's contacts that takes out those another piece hides, on seams, gaps, uneven tops, steps, walls, ridges, hills and piles, with its cost, in `explorations/seams` | the target CPU |
| `broadphase` | Structures for the physics layer's pair search against brute force: one axis, a grid, a kd-tree, binary and eight-wide trees of boxes, rebuilt each step or kept with a margin, from 400 to 100,000 bodies, at rest, moving, asleep and waking, in `explorations/broadphase` | the target CPU |
| `scenes` | Larger scenes on the physics layer, a house under a wrecking ball, trucks, a bridge, a landslide and more, with both solvers and a fine run: what each step takes, and a recording to watch on a page, in `explorations/scenes` | the target CPU |
| `streaming` | Piles that sleep taken out of the world and put back without their contacts, then woken, hit or undermined, and bodies put back at full speed, with both solvers, in `explorations/streaming` | the target CPU |
| `swaps` | What it costs to take a part of a sleeping world out of memory and put another in: by hand, by the grid round a moving focus with 3 x 3 to 17 x 17 cells, and moving the origin, in `explorations/swaps` | the target CPU |
| `max-tree` | Finding every value of at least x: a tree of largest values in one array, 8 or 16 to a node, against a plain sweep and blocks of 64: filling, searching and changing a few of 1,000 to 1,000,000 floats, in `explorations/max_tree` | v4, v3, v1, scalar, each for its oldest CPU |
| `max-tree-extend` | Two additions to `col::scan_array`: the smallest key of each block beside the largest, for finding a range of keys, and more levels of largest keys above the blocks, up to 16,000,000 entries, in `explorations/max_tree` | v4, v3, v1, scalar, each for its oldest CPU |
| `thread-pool` | A thread pool with typed jobs that are started and waited for: what an empty loop costs, how long a loop must be before threads help, one counter or a range per thread, contacts on 1 to 16 threads with the same bits, and a second pool in the background, in `explorations/thread_pool` | the target CPU |
| `thread-pools` | Three thread pools and the library's in the same scenarios: one line per thread and group, one mailbox per thread, jobs that stay with their thread until somebody asks, and `src/threads`: empty, even and uneven loops, a single job, a tree of jobs, and threads that sleep or are kept awake, in `explorations/thread_pool` | the target CPU |
| `thread-calls` | Windows' own thread calls against C++'s: starting a thread, six ways to wake 1 to 15 that sleep, and telling Windows where to run them, in `explorations/thread_pool`; does nothing on other systems | the target CPU |
<!-- /build:steps -->

The tests, their layers and the validations are described in [test/README.md](../test/README.md)
and [validations/README.md](../validations/README.md). Every build is C++17.

The tables above are generated from `programs.json`, which `build.py` reads
too: after changing an option, a step or a program there, run `python build.py readme`
(`python build.py readme --check` tells whether the README is up to date).

## Editors

`python tools/compile_commands.py` writes `build/compile_commands.json`, which clangd (in Zed, VS
Code and others) reads to jump to definitions, find references and show errors as you type. The
commands are the clang build's, for this machine's CPU. The library's headers aren't
self-contained, so each is checked with `src/styx.h` included first, and the tests are seen with
`src/` rather than the generated single header, so jumps land in the source; `.clangd` hides the
redefinitions that the first causes. Run it once, and again after upgrading zig.

## The benchmark kit

A step or program in `programs.json` can have a `kit` entry for the benchmark kit, which runs the
benchmarks and timing explorations on other computers. The builds only check its shape:

```json
"kit": { "size": "small", "seconds": 19, "asm": ["copy_detail"] }
```

The size is the smallest kit run that includes it (`small`, `medium`, `large`, `full`; each
includes the ones before it), and the seconds are one run of it here (clang, oldest-CPU builds),
so testers can see roughly what a size costs. An entry's `args` go to a program's runs, its
`options` to a bench step's build command (simulate's `-Dnames`), and `"asm": false` skips
the asm of a step with nothing marked (bench-mixed).

The kit keeps the asm of the functions marked for study, not whole programs: those whose names
start with `kit_`, and those whose symbols hold one of the entry's `asm` texts, such as
`copy_detail` for the library's out-of-line copy paths. Every timed function of the kit's
benchmarks and explorations is marked, except bench-mixed's generated programs. To study code,
put it in a `kit_` function that isn't inlined; what the compiler inlines into it is part of its
asm. simd_paths times lambdas, so each loop gets a local struct named for it (`kit_single_mat4_mul`)
as a template argument of the function that runs it.
`tools/kit/asm.py` extracts them from a built program into a `.kit.asm` file, one header line
per function (`;; ==== name ====`, the name read from the symbol):

```sh
python tools/kit/asm.py build/clang/mem-masked-speed/mem-masked-speed-v4.exe --match copy_detail
```

`tools/kit/run.py` runs the kit; [tools/kit/README.md](kit/README.md) is the guide for the
people who run it for us (what to install, what to run, what the archive holds). Each compiler
(clang and MSVC on Windows, clang and gcc on Linux) builds the kit's steps twice: every level for
its oldest CPU (`-Dprogram-cpu=oldest`, the bench steps' default), and every level for this CPU
(`-Dbench-cpu=native`, `-Dprogram-cpu=target`, and MSVC's `-Dfavor` for the CPU's vendor). After
each build the programs run one after another, pinned to the best-ranked core, and their marked asm
is extracted. Everything is packed into one archive in `build/kit/`, together with a `machine.json`
that describes the CPU, OS and compilers (no user or host names). It runs only on a clean git
checkout, so every archive matches a commit (`--dirty` runs anyway). A step that fails to build or a
program that fails is logged and the run goes on:

```sh
python tools/kit/run.py --list           # the sizes, their steps and our times
python tools/kit/run.py --size=small     # small, medium, large or full (the default)
```

## Regenerating the single headers

The single headers in `single_headers/` are generated from `src/` by `tools/single_header.py`, so
make changes in `src/`, never in a single header. `build.py` regenerates them before
every run, which takes about 50 ms, and so does `tools/linux/linux.py` before it starts its
container. The script needs only Python's standard
library.

It writes each layer of styx (types, base, os, memory, collections, threads, util, vecmath, batch,
algo, geometric, physics) as a chunk inside its own `#ifndef STYX_LAYER_<NAME>` guard, with each
file's quoted includes inlined where they stand, and refuses an include it can't place: a file of a
layer the including one doesn't build on, or a second include of a file outside the `#if` it was
first inlined in, which would get nothing.

`-Dsingle-header=false` (either tool) skips it. By hand, `tools/single_header.py` writes them
with the LF line endings the repo keeps, and `--check` tells whether they are up to date:

```sh
python tools/single_header.py
python tools/single_header.py --check
```

What each header holds is in [single_headers/README.md](../single_headers/README.md).

## Files

| File or folder | What it is |
|---|---|
| `single_header.py` | generates `single_headers/` from `src/` (`build.py` runs it) |
| `compilers.py` | the compilers' flags: clang (`zig c++`), MSVC and gcc |
| `compile_commands.py` | writes `build/compile_commands.json` for editors |
| `linux/` | Docker images and scripts that run `build.py` and the gcc tests on Linux |
| `kit/` | the benchmark kit: `run.py`, `asm.py` and [their guide](kit/README.md) |

The build's own files are in the repository root:

| File | What it is |
|---|---|
| `build.py` | builds and runs everything: tests, validations, benchmarks, explorations |
| `zig.py`, `msvc.py` | `build.py` with clang, and with MSVC |
| `macos.py` | the Apple `clang++` build on macOS (Apple Silicon / ARM64) |
| `build_msvc.bat` | runs `msvc.py` |
| `programs.json` | the build's options, steps and programs, read by `build.py` |
