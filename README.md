# styx

A header-only C++ collection of linear algebra types and geometric functions, with SIMD
implementations (SSE2, SSE4, AVX, AVX2) next to plain scalar ones. The whole library is also
available as one amalgamated header, `single_headers/styx.h`.

## What's in it

All types live in namespace `styx`.

| Double precision (`fp64`) | Float precision (`fp32`) | |
|---|---|---|
| `vec2`, `vec3`, `vec4` | `vec2f`, `vec3f`, `vec4f` | vectors |
| `quat` | `quatf` | quaternions |
| `mat2`, `mat3`, `mat4` | `mat2f`, `mat3f`, `mat4f` | row-major matrices |

- **Vectors:** arithmetic operators (element-wise, and with scalars), `==` / `!=`, `close`,
  `dot`, `cross` (vec3), `len`, `len_sqr`, `norm`, `clamp`, `emin`, `emax`, `sgn`.
- **Quaternions:** `identity`, `rotation( axis, radians )`, `rotation_x/y/z`, `conj`,
  `rotate( vec3, quat )`, plus `dot`, `len`, `len_sqr`, `norm`, `close`, `clamp`, `emin`, `emax`,
  `sgn`. The float `norm` has an opt-in fast mode; see [Fast norm](#fast-norm).
- **Matrices:** `identity`, element-wise `+` / `-`, matrix and matrix-vector multiplication,
  `transpose`, `determinant`, `inverse`, `per_elem_mul`.
- **Trigonometry:** `sin_cos( x )` for `fp64` and `fp32`, returning `sincos_res64` /
  `sincos_res32` with `.sin` and `.cos`; see
  [Fast trigonometry](#fast-trigonometry).
- **Geometry** (`styx::geometric`): `barycentric`, `line_triangle_test`, `maxsupport`.
- **Utilities:** xorshift random generators (`styx::xor_shift::Rng32`, `Rng64`), a timer
  (`styx::timer::Timer`) and runtime CPU feature detection (`cpuinfo`).

### Converting between types

Every vector and quaternion type can be built from any other, of any length and either precision,
but only explicitly. Lanes the target type doesn't have are zeroed.

```cpp
vec3 v3( 1, 2, 3 );
vec4 v4 = vec4( v3 );   // ok: ( 1, 2, 3, 0 )
vec3 b  = vec3( v4 );   // ok: drops w
vec4f f = vec4f( v4 );  // ok: double -> float
// v4 = v3;             // does not compile: the conversion must be explicit
```

## Choosing the CPU level

One define before including styx picks the oldest CPU the code must run on. Each level may use the
instructions of the levels below it.

| Define | Adds | Oldest CPU it runs on | Float types | Double types |
|---|---|---|---|---|
| `VECMATH_SCALAR` | - | any x86-64 | scalar | scalar |
| `VECMATH_V1` | SSE2 | any x86-64 | SSE2 | SSE2 |
| `VECMATH_V2` | SSE4.2 | x86-64-v2 (Nehalem, 2008) | SSE4.1 | SSE2 |
| `VECMATH_AVX` | AVX | Sandy Bridge (2011) | SSE4.1, `mat4f` AVX | AVX |
| `VECMATH_V3` | AVX2, FMA | x86-64-v3 (Haswell, 2013) | SSE4.1, `mat4f` AVX2 | AVX2 |
| `VECMATH_V4` | AVX-512 F/BW/CD/DQ/VL | x86-64-v4 | SSE4.1, `mat4f` AVX-512 | AVX2 |

```cpp
#define VECMATH_V3
#include "styx.h"
```

Without a define, the level is taken from the compiler's target (`__AVX2__`, `__SSE4_1__`, ...):
on MSVC without `/arch` that is `V1`. Each level only needs the instructions listed, with both
MSVC and clang; for example `VECMATH_V2` compiles to code without any AVX instructions. On
clang/gcc, compile with a target that has the level's instructions (e.g. `-march=x86-64-v3` for
`V3`); a level the target lacks is a compile error. MSVC accepts the intrinsics without `/arch`.

## Speed or exact results

By default styx picks accuracy and reproducibility: every level computes each operation with the
scalar code's formulas, in the same order, so every level gives the same bits. The one split is
FMA: levels with fused multiply-add (`V3`, `V4`, and `VECMATH_SCALAR` when the compiler targets a
CPU with FMA) fuse some multiply-adds, rounding once instead of twice, so they give one set of
bits and the levels without it (`V1`, `V2`, `AVX`, and `VECMATH_SCALAR` otherwise) another. Each
set is the same on clang and MSVC, whatever CPU the build targets (a `V1` build for an FMA CPU
gives the `V1` bits): styx fuses exactly where its formulas say so (`dot`, `cross`, the matrix
products, determinants and inverses, `sin_cos`' polynomials, ...) and turns clang's own fusion
off inside the library. Your code after the header is compiled as before.
[explorations/fma](explorations/fma/README.md) lists every fused form, its accuracy and speed.

Three defines trade some of the reproducibility for speed. Each is on when defined empty or
non-zero and off when defined as 0.

| Define | Turns on | Changes |
|---|---|---|
| `VECMATH_FAST_SIMD` | itself, `VECMATH_FAST_TRIG` and `VECMATH_FAST_NORM` (each unless defined as 0) | the fastest SIMD algorithm per operation |
| `VECMATH_FAST_TRIG` | itself | `sin_cos` and the quaternion rotations |
| `VECMATH_FAST_NORM` | itself | the float `norm` |

```cpp
#define VECMATH_FAST_SIMD      // optional: fastest code everywhere
#define VECMATH_FAST_NORM 0    // optional: but keep the exact norm
#include "styx.h"
```

### Fast SIMD

Some operations have a faster SIMD algorithm that is as stable and about as precise but rounds in
another order. `VECMATH_FAST_SIMD` lets them use it, so results differ in the last bits between
levels and from the scalar code. It also turns on fast trigonometry and the fast norm (below),
unless they are defined as 0. Every operation it changes:

| Operation | Levels | Default | With `VECMATH_FAST_SIMD` | Precision | Time (ns) |
|---|---|---|---|---|---|
| mat4 `determinant` | v1, v2 | two-row Laplace expansion | expansion along row 0 with shared 2x2 subfactors, two terms per register | the same | 1.78-1.93 → 1.70-1.73 |
| mat4 `inverse` | v1, v2 | 2x2 block method | cofactors from shared 2x2 subfactors, two per register | the same | 6.6-6.8 → 5.7-6.0 |
| `sin_cos`, quat `rotation`, `rotation_x/y/z` | all | see [Fast trigonometry](#fast-trigonometry) | | | |
| float `norm` (vec2f, vec3f, vec4f, quatf) | v1-v4 | see [Fast norm](#fast-norm) | | | |

Legend: time per call in the single mode of `benchmarks/simd_paths`, default → fast, over clang
and MSVC; lower is better. "The same": both formulas have the same accuracy on random and
ill-conditioned matrices ([explorations/mat4_determinant](explorations/mat4_determinant/README.md),
[explorations/mat4_inverse](explorations/mat4_inverse/README.md)); the comparison of the two is
in [explorations/mat4_avx_paired](explorations/mat4_avx_paired/README.md).

Every other operation keeps the default code. In a build with the flag, the tests compare the
operations in this table with the scalar formulas within an error bound instead of bit for bit
(`test/vecmath/mat4_reference_test.h`; the trigonometry and norm tests use their own bounds for
each mode).

### Fast trigonometry

`sin_cos` and the quaternion rotations (`rotation`, `rotation_x/y/z`) compute sine and cosine
together with a polynomial. By default they favour quality; `VECMATH_FAST_TRIG` picks speed:

| | Default (quality) | `VECMATH_FAST_TRIG` (speed) |
|---|---|---|
| Algorithm | the same on every compiler and SIMD path | fastest per compiler |
| double | within 1 ulp near the zeros of sin/cos, 1-2 ulp from the C library elsewhere | MSVC: Intel SVML, up to ~4 ulp; clang/gcc: same as the default |
| float | computed in double and rounded: correctly rounded | MSVC: SVML; clang/gcc: float polynomial; up to 2 ulp |

The default only uses SSE2 (and FMA at the levels with FMA, where it fuses the range reduction
and the polynomials; double results follow the two FMA families above, float is correctly rounded
in both), so it works on every path. Angles beyond ±1e9 (and inf/NaN) are passed
to `std::sin` / `std::cos`. The speed difference is a few nanoseconds per call (e.g. float: about
6 ns vs 5 ns with clang), so the default suits most geometry and game code.

### Fast norm

The float `norm` divides by a square root, which is limited by the CPU's divider.
`VECMATH_FAST_NORM` makes the sse4 and sse2 paths multiply by an approximate `1 / sqrt` instead
(`rsqrt` and one Newton step):

| | Default (exact) | `VECMATH_FAST_NORM` |
|---|---|---|
| float `norm` (sse4, sse2) | `a / sqrt( s )`: up to 1.5 ulp, as the scalar code | up to 3.6 ulp, mean 0.45; length within 2 float epsilons of 1 |
| speed (Zen 5) | 1.3-1.4 ns | 0.85-1.1 ns |
| zero, denormal, inf, NaN | | the exact code, same results |
| same on every CPU | yes | no: `rsqrt` differs between Intel and AMD |

`len`, the float path and the double types are not affected. The measurements are in
[explorations/fast_norm](explorations/fast_norm/README.md).

## Building and running the tests

The tests use [Catch2](https://github.com/catchorg/Catch2) v2 (vendored as `test/catch.hpp`) and are
built from `test/tests.cpp`, which includes `single_headers/styx.h`. The test program prints which
CPU level, trig, norm and SIMD modes it was built with, then runs every test. Two slower trig accuracy sweeps
(10× the angles of the quick ones) are hidden; run them with `tests.exe "[trig]"`. The tests default to the highest level the target CPU
(the machine you build on) has. Both build setups compile as C++17.

### MSVC

With Python 3 and Visual Studio (or its Build Tools) with the C++ workload, from any prompt:

```bat
python build.py test
python build.py test --release=fast
python build.py test -Dlevel=avx
python build.py test-all
python build.py test-min-cpu
python build.py -l
```

`build.py` has the steps and options of `build.zig` above, in zig's syntax (`-l` lists the steps,
`-h` the options); `build_msvc.bat` runs it with the same arguments. It finds Visual Studio with
vswhere (or the `VCVARSALL` environment variable naming `vcvarsall.bat`) and needs only Python's
standard library. Output goes to `build\msvc\<step>\`, each program with its PDB for a debugger.
`-Dcpu` picks the `-arch` switch (`x86_64_v3` → `-arch:AVX2`, `x86_64_v4` → `-arch:AVX512`; the
default is this machine's highest). The debug build uses `-W4 -WX`, so warnings fail it. MSVC has
no safe or small mode: `--release=safe` and `--release=small` build with the release flags.

### Zig (clang)

With [Zig](https://ziglang.org/) on the PATH (tested with 0.17.1):

```sh
zig build test                        # debug build, then run the tests
zig build test --release=fast         # optimised build
zig build test -Dlevel=avx
zig build test-all                    # every CPU level this machine has
zig build test-min-cpu                # all 6 levels, each built for the oldest CPU it runs on
zig build                             # build build/clang/test/test(.exe) without running it
zig build bench-mixed -Drun=false     # build a step's programs without running them
```

- `-Dlevel`: `v4`, `v3`, `avx`, `v2`, `v1` or `scalar`; the default is the highest level the target
  CPU has, and a level it lacks is an error. `-Dfast-trig` builds with
  `VECMATH_FAST_TRIG`, `-Dfast-norm` with `VECMATH_FAST_NORM`, `-Dfast-simd` with
  `VECMATH_FAST_SIMD` (`-Dfast-trig=false` / `-Dfast-norm=false` define them as 0, which keeps
  quality trigonometry / the exact norm with `-Dfast-simd`); they work with every
  step.
- The CPU target decides which instructions are allowed; the default is the machine you build on
  (override with `-Dcpu`, e.g. `-Dcpu=x86_64_v2`; a CPU this machine can't run is an error, as
  are `-Dbench-cpu` and `-Dbench-scalar-cpu` values it can't run). `test-all` skips the levels the target CPU
  lacks. `test-min-cpu` builds each level for the oldest CPU it runs on (see the table above),
  which checks that no level uses instructions it shouldn't. `--release=fast` works with every
  step.
- Every step copies its programs to `build/clang/<step>/` (MSVC: `build\msvc\<step>\`), each with
  its PDB and absolute source paths, so a debugger such as RemedyBG or RAD Debugger can start them
  from a fixed path. `-Drun=false` (in both builds) builds a step without running it.

Both setups are tested on Windows. The code also compiles for x86-64 Linux targets.

## Benchmarks

`benchmarks/` holds programs that measure styx's speed, one folder per benchmark. They help
decide, for example, where a hand-written SIMD version pays off. `zig build bench` runs them all
with clang. Each folder has its own zig step and an MSVC script. The benchmark steps take the same
optimize options as the rest of the build but default to `--release=fast` when none is given;
`-Doptimize=debug` times debug builds.
[benchmarks/README.md](benchmarks/README.md) lists them and explains how to add one.

## Explorations

`explorations/` holds research code, one folder per topic: experiments that compare alternatives
before styx commits to one, and keep the evidence behind the decision. An example is the sin/cos
variants measured for `sin_cos`. [explorations/README.md](explorations/README.md) lists them and
explains how to add one.

## Regenerating the single header

`single_headers/styx.h` is generated from `src/` with [quom](https://github.com/Viatorus/quom), so
make changes in `src/`, never in the single header. Both builds regenerate it before building the
tests (`zig build` only when a file under `src/` changed), which needs Python and quom:

```sh
python -m pip install --user quom
```

`-Dsingle-header=false` (either build) skips it. By hand, `tools/single_header.py` writes it with
the LF line endings the repo keeps, and `--check` tells whether it is up to date:

```sh
python tools/single_header.py
python tools/single_header.py --check
```

## Layout

```
src/
  styx.h            entry point: includes vecmath, util and geometric
  vecmath/          vector, quaternion and matrix types
    vecmath.h       shared definitions and the CPU level selection
    helpers/        internal helpers used by more than one folder, by purpose (lanes.inl,
                    fma.inl, convert.inl, ...), namespace styx::helpers
    *.h             type declarations
    scalar/         the scalar code for both precisions (vec4_float.inl, vec4_double.inl)
    sse/            float types from v1: SSE2 with SSE4 branches; also the double types at
                    v1 and v2 (vec4_sse.inl next to vec4f_sse.inl)
    avx/            double types from the avx level: AVX with AVX2 branches; also mat4f from
                    the avx level (AVX2 and AVX-512 branches)
    sse/helpers/ avx/helpers/
                    internal helpers of one folder, by purpose (sums.inl, lanes.inl, dots.inl),
                    plus type-specific ones (quat_sse_helpers.inl for quat_sse.inl), in a namespace
                    per instruction set: styx::sse, styx::avx, styx::avx2 or styx::fma for helpers
                    that exist only with that set
    conversions.inl conversions from the float storage, shared by all paths
    sincos.inl      sin_cos (trigonometry), shared by all paths
  geometric/        geometric functions
  util/             random numbers, timer, CPU feature detection
single_headers/
  styx.h            generated amalgamation of src/
test/               Catch tests (tests.cpp includes the single header)
benchmarks/         speed measurements, one folder per benchmark
explorations/       research code behind design decisions, one folder per topic
build.py, build_msvc.bat   MSVC build with build.zig's steps and options
tools/single_header.py   regenerates single_headers/styx.h (both builds run it)
build.zig           Zig (clang) build
programs.json       the exploration programs, read by build.zig and build.py
.clang-format       code style
```
