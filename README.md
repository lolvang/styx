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
  [Trigonometry](#trigonometry-quality-or-speed).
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
| `VECMATH_V1` | SSE2 | any x86-64 | SSE2 | SSE2 vectors and quat, scalar matrices |
| `VECMATH_V2` | SSE4.2 | x86-64-v2 (Nehalem, 2008) | SSE4.1 | SSE2 vectors and quat, scalar matrices |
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

## Trigonometry: quality or speed

`sin_cos` and the quaternion rotations (`rotation`, `rotation_x/y/z`) compute sine and cosine
together with a polynomial. One define picks quality (the default) or speed:

| | Default (quality) | `VECMATH_FAST_TRIG` (speed) |
|---|---|---|
| Algorithm | the same on every compiler and SIMD path | fastest per compiler |
| double | within 1 ulp near the zeros of sin/cos, 1-2 ulp from the C library elsewhere | MSVC: Intel SVML, up to ~4 ulp; clang/gcc: same as the default |
| float | computed in double and rounded: correctly rounded | MSVC: SVML; clang/gcc: float polynomial; up to 2 ulp |

```cpp
#define VECMATH_FAST_TRIG   // optional: trade a little accuracy for speed
#include "styx.h"
```

The default only uses SSE2, so it works on every path. Angles beyond ±1e9 (and inf/NaN) are passed
to `std::sin` / `std::cos`. The speed difference is a few nanoseconds per call (e.g. float: about
6 ns vs 5 ns with clang), so the default suits most geometry and game code.

## Fast norm

The float `norm` divides by a square root, which is limited by the CPU's divider. Defining
`VECMATH_FAST_NORM` makes the sse4 and sse2 paths multiply by an approximate `1 / sqrt` instead
(`rsqrt` and one Newton step):

| | Default (exact) | `VECMATH_FAST_NORM` |
|---|---|---|
| float `norm` (sse4, sse2) | `a / sqrt( s )`: up to 1.5 ulp, as the scalar code | up to 3.6 ulp, mean 0.45; length within 2 float epsilons of 1 |
| speed (Zen 5) | 1.3-1.4 ns | 0.85-1.1 ns |
| zero, denormal, inf, NaN | | the exact code, same results |
| same on every CPU | yes | no: `rsqrt` differs between Intel and AMD |

```cpp
#define VECMATH_FAST_NORM   // optional: faster float norm, slightly less accurate
#include "styx.h"
```

`len`, the float path and the double types are not affected. The measurements are in
[explorations/fast_norm](explorations/fast_norm/README.md).

## Building and running the tests

The tests use [Catch2](https://github.com/catchorg/Catch2) v2 (vendored as `test/catch.hpp`) and are
built from `test/tests.cpp`, which includes `single_headers/styx.h`. The test program prints which
CPU level, trig and norm modes it was built with, then runs every test. Two slower trig accuracy sweeps
(10× the angles of the quick ones) are hidden; run them with `tests.exe "[trig]"`. The tests default to the `V3` level. Both
build setups compile as C++17.

### MSVC

From a Developer Command Prompt for Visual Studio (x64):

```bat
build_debug.bat
build_release.bat
```

Both build `build\tests.exe` and run it. The debug build uses `-W4 -WX`, so warnings fail it. To
test another CPU level, pass it as the first argument:

```bat
build_debug.bat V1
build_release.bat AVX
```

Level: `V4`, `V3` (default), `AVX`, `V2`, `V1` or `SCALAR`. Add `FAST_TRIG` and/or `FAST_NORM`
after it to build with `VECMATH_FAST_TRIG` / `VECMATH_FAST_NORM` (e.g.
`build_release.bat V3 FAST_TRIG FAST_NORM`).

### Zig (clang)

With [Zig](https://ziglang.org/) on the PATH (tested with 0.17.1):

```sh
zig build test                        # debug build, then run the tests
zig build test --release=fast         # optimised build
zig build test -Dlevel=avx
zig build test-all                    # every CPU level this machine has
zig build test-min-cpu                # all 6 levels, each built for the oldest CPU it runs on
zig build                             # build and install zig-out/bin/test(.exe)
```

- `-Dlevel`: `v4`, `v3` (default), `avx`, `v2`, `v1` or `scalar`. `-Dfast-trig` builds with
  `VECMATH_FAST_TRIG`, `-Dfast-norm` with `VECMATH_FAST_NORM`; they work with every step.
- The CPU target decides which instructions are allowed; the default is the machine you build on
  (override with `-Dcpu`, e.g. `-Dcpu=x86_64_v2`). `test-all` skips the levels the target CPU
  lacks. `test-min-cpu` builds each level for the oldest CPU it runs on (see the table above),
  which checks that no level uses instructions it shouldn't. `--release=fast` works with every
  step.

Both setups are tested on Windows. The code also compiles for x86-64 Linux targets.

## Benchmarks

`benchmarks/` holds programs that measure styx's speed, one folder per benchmark. They help
decide, for example, where a hand-written SIMD version pays off. `zig build bench` runs them all
with clang. Each folder has its own zig step and an MSVC script.
[benchmarks/README.md](benchmarks/README.md) lists them and explains how to add one.

## Explorations

`explorations/` holds research code, one folder per topic: experiments that compare alternatives
before styx commits to one, and keep the evidence behind the decision. An example is the sin/cos
variants measured for `sin_cos`. [explorations/README.md](explorations/README.md) lists them and
explains how to add one.

## Regenerating the single header

`single_headers/styx.h` is generated from `src/` with [quom](https://github.com/Viatorus/quom), so
make changes in `src/`, never in the single header. The tests include the single header, so
regenerate it before building them:

```sh
pip install quom
quom src/styx.h single_headers/styx.h
```

## Layout

```
src/
  styx.h            entry point: includes vecmath, util and geometric
  vecmath/          vector, quaternion and matrix types
    vecmath.h       shared definitions, helpers and the CPU level selection
    *.h             type declarations
    float/ sse/     float-type implementations: scalar, SSE2 with SSE4 branches; sse/ also
                    holds the double vectors and quat at v1 and v2 (vec4_sse.inl next to vec4f_sse.inl)
    double/ avx/    double-type implementations: scalar, AVX with AVX2 branches; avx/ also
                    holds mat4f from the avx level (AVX2 and AVX-512 branches)
    conversions.inl conversions from the float storage, shared by all paths
    sincos.inl      sin_cos (trigonometry), shared by all paths
  geometric/        geometric functions
  util/             random numbers, timer, CPU feature detection
single_headers/
  styx.h            generated amalgamation of src/
test/               Catch tests (tests.cpp includes the single header)
benchmarks/         speed measurements, one folder per benchmark
explorations/       research code behind design decisions, one folder per topic
build_debug.bat, build_release.bat   MSVC builds
build.zig           Zig (clang) build
.clang-format       code style
```
