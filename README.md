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
  `sgn`.
- **Matrices:** `identity`, element-wise `+` / `-`, matrix and matrix-vector multiplication,
  `transpose`, `determinant`, `inverse`, `per_elem_mul`.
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

## Choosing the SIMD paths

The float types and the double types each have their own implementation, picked with one define
per family before including styx. Without a define, the plain scalar version is used.

| Family | Define | Instructions used | Oldest CPU it runs on |
|---|---|---|---|
| float | *(none)* or `VECMATH_FLOAT` | scalar | any x86-64 |
| float | `VECMATH_SSE2` | SSE2 | any x86-64 |
| float | `VECMATH_SSE4` | SSE4.1 | x86-64-v2 (Nehalem, 2008) |
| double | *(none)* or `VECMATH_DOUBLE` | scalar / SSE2 | any x86-64 |
| double | `VECMATH_AVX` | AVX | Sandy Bridge (2011) |
| double | `VECMATH_AVX2` | AVX2 | x86-64-v3 (Haswell, 2013) |

```cpp
#define VECMATH_SSE4
#define VECMATH_AVX2
#include "styx.h"
```

Each path only needs the instructions it uses, with both MSVC and clang. For example
`VECMATH_SSE2` + `VECMATH_DOUBLE` compiles to code without any AVX instructions. On clang/gcc, compile
with a target that has the instructions of the chosen paths (e.g. `-mavx2` or `-march=x86-64-v3`
for AVX2). MSVC accepts the intrinsics without `/arch`.

## Building and running the tests

The tests use [Catch2](https://github.com/catchorg/Catch2) v2 (vendored as `test/catch.hpp`) and are
built from `test/tests.cpp`, which includes `single_headers/styx.h`. The test program prints which
SIMD paths it was built with, then runs every test. The tests default to `SSE4` + `AVX2`. Both
build setups compile as C++17.

### MSVC

From a Developer Command Prompt for Visual Studio (x64):

```bat
build_debug.bat
build_release.bat
```

Both build `build\tests.exe` and run it. The debug build uses `-W4 -WX`, so warnings fail it. To
test other SIMD paths, pass the float path and the double path as arguments:

```bat
build_debug.bat SSE2 DOUBLE
build_release.bat FLOAT AVX
```

Float path: `SSE4`, `SSE2` or `FLOAT`. Double path: `AVX2`, `AVX` or `DOUBLE`.

### Zig (clang)

With [Zig](https://ziglang.org/) on the PATH (tested with 0.17.1):

```sh
zig build test                              # debug build, then run the tests
zig build test -Doptimize=ReleaseFast       # optimised build
zig build test -Dfloat-simd=sse2 -Ddouble-simd=double
zig build test-all                          # all 9 float x double path combinations
zig build                                   # build and install zig-out/bin/test(.exe)
```

- `-Dfloat-simd`: `sse4` (default), `sse2` or `float`. `-Ddouble-simd`: `avx2` (default), `avx`
  or `double`.
- The CPU target decides which instructions are allowed; the default is the machine you build on.
  To check that a path really runs on its oldest CPU, set it with `-Dcpu`, for example:

  ```sh
  zig build test -Dcpu=baseline -Dfloat-simd=sse2 -Ddouble-simd=double
  zig build test -Dcpu=x86_64_v2 -Dfloat-simd=sse4 -Ddouble-simd=double
  zig build test -Dcpu=sandybridge -Dfloat-simd=sse4 -Ddouble-simd=avx
  zig build test -Dcpu=x86_64_v3 -Dfloat-simd=sse4 -Ddouble-simd=avx2
  ```

Both setups are tested on Windows. The code also compiles for x86-64 Linux targets.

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
    vecmath.h       shared definitions, helpers and the path selection
    *.h             type declarations
    float/ sse2/ sse4/      float-type implementations, one folder per path
    double/ avx/ avx2/      double-type implementations, one folder per path
    conversions.inl conversions from the float storage, shared by all paths
  geometric/        geometric functions
  util/             random numbers, timer, CPU feature detection
single_headers/
  styx.h            generated amalgamation of src/
test/               Catch tests (tests.cpp includes the single header)
build_debug.bat, build_release.bat   MSVC builds
build.zig           Zig (clang) build
.clang-format       code style
```
