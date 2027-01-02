# vecmath

The vector, quaternion and matrix types of styx, in double and float precision, with their
trigonometry. Everything is in namespace `styx`. Include `src/vecmath/vecmath.h`, or the single
header `single_headers/styx_vecmath.h`.

vecmath builds only on the bottom of the library: the number types, the compiler hints, the CPU
level selection and the [memory layer](../memory/README.md)'s copy. The geometry, physics and
other layers above it use these types. Two settings described here hold for the whole program,
every layer included: [the CPU level](#choosing-the-cpu-level) and
[speed or exact results](#speed-or-exact-results).

- [A small example](#a-small-example)
- [The types](#the-types)
- [Converting between types](#converting-between-types)
- [SIMD registers for other code](#simd-registers-for-other-code)
- [Choosing the CPU level](#choosing-the-cpu-level), with [Alignment](#alignment)
- [Speed or exact results](#speed-or-exact-results), with [Fast SIMD](#fast-simd) and
  [Fast trigonometry](#fast-trigonometry)
- [Files](#files)

## A small example

An object at (10, 0, 0), turned a quarter turn about the z axis, and a point on it moved to world
space:

```cpp
#include <cstdio>

#include "styx_vecmath.h"

using namespace styx;

int main() {
  const quat q = quat::rotation_z( 1.5707963267948966 ); // radians
  const vec3 local( 1, 0, 0 );

  const mat4 to_world( q, vec3( 10, 0, 0 ) );            // rotation, then translation
  const vec4 world = to_world * vec4( local, 1 );
  std::printf( "%.1f %.1f %.1f\n", world.x, world.y, world.z ); // 10.0 1.0 0.0

  const vec3 side = rotate( local, q );                  // the rotation alone
  const vec3 up   = norm( cross( local, side ) );
  std::printf( "%.1f %.1f %.1f\n", up.x, up.y, up.z );   // 0.0 0.0 1.0
}
```

## The types

| Double precision (`fp64`) | Float precision (`fp32`) | |
|---|---|---|
| `vec2`, `vec3`, `vec4` | `vec2f`, `vec3f`, `vec4f` | vectors |
| `quat` | `quatf` | quaternions |
| `mat2`, `mat3`, `mat4` | `mat2f`, `mat3f`, `mat4f` | row-major matrices |

- **Vectors:** element access `v( n )`, arithmetic operators (element-wise, and with scalars on
  either side), unary `-`, `==` / `!=`, `close`, `dot`, `cross` (vec3), `len`, `len_sqr`, `norm`,
  `clamp`, `emin`, `emax`, `sgn`, `rot_90` / `rot_n90` (vec2), `all_at_most` (vec3: whether every
  element is at most the other's), `float_below( vec3 )`, a vec3f that is never above it, and
  `is_finite` and `clamp_len( v, most )` (vec3).
- **Quaternions:** `identity`, `rotation( unit_axis, radians )`, `rotation_x/y/z`, the quaternion
  product `a * b`, `+`, `-`, scaling by a scalar, `conj`, `rotate( vec3, quat )` and the faster,
  less accurate `rotate_fast( vec3, quat )` (both need a unit quaternion), plus `dot`, `len`,
  `len_sqr`, `norm`, `close`, `clamp`, `emin`, `emax`, `sgn`, and `nlerp( a, b, along )`, which
  blends two rotations the shorter way. For `quat` also turns as vectors, an
  axis times an angle: `rotation_delta( r, r0 )` between two rotations and
  `rotation_step( q, w, h )` by an angular velocity; and `rotate_between( v, from, to )`, which
  turns a vector as one direction turns to another.
- **Matrices:** `identity`, element access `m( row, col )` and row access `m( row )`
  (both read-only, returning a copy), `m.set( row, col, v )` to change one element,
  element-wise `+` / `-`, multiplication and division by a scalar, the matrix product,
  matrix × column vector and row vector × matrix, `==` / `!=`, `close`, `transpose`,
  `determinant`, `inverse`, `per_elem_mul`. Rotation matrices from a unit quaternion:
  `mat3( q )`, `mat4( q )`, and `mat4( q, t )` for a rotation then a translation (a
  local-to-world transform).
- **Trigonometry:** `sin_cos( x )` for `fp64` and `fp32`, returning `sincos_res64` /
  `sincos_res32` with `.sin` and `.cos`; see [Fast trigonometry](#fast-trigonometry).
  `atan2( y, x )` for `fp64`, within 1-2 ulp of the C library and the same bits on every
  machine of an FMA family, as the C library's isn't (MSVC's runtime switches to its own FMA
  code on CPUs that have it).
## Converting between types

Every vector and quaternion type can be built from any other, of any length and either precision,
but only explicitly. Lanes the target type doesn't have are zeroed. Each matrix converts to the
other precision of the same size the same way (`mat4f( m )`, `mat2( m2f )`). No operator mixes
precisions: convert one operand first. Converting to and from a SIMD register is explicit too
(see [the next section](#simd-registers-for-other-code)), and the library has no implicit
constructors. The only implicit conversions are the [arenas](../memory/README.md)' to their
`arena_ref` and `typed_arena_ref<T>`.

```cpp
vec3 v3( 1, 2, 3 );
vec4 v4 = vec4( v3 );    // ok: ( 1, 2, 3, 0 )
vec4 p  = vec4( v3, 1 ); // ok: ( 1, 2, 3, 1 ), a vec3 and w
vec3 b  = vec3( v4 );    // ok: drops w
vec4f f = vec4f( v4 );   // ok: double -> float
// v4 = v3;              // does not compile: the conversion must be explicit
```

## SIMD registers for other code

The types expose only the registers their CPU level uses: an `__m128` from v1 up and an `__m256d`
from the AVX level up. Below those levels the types have no such member, constructor or
conversion, so code that needs a register the level lacks doesn't compile. This keeps a level from
ever holding a register it doesn't support (MSVC moves a bare `__m256d` with AVX instructions even
when not building for AVX), and the scalar build is plain floats and doubles.

To hand a value to other SIMD code, convert explicitly. The float types convert to `__m128`
themselves; `to128()` gives any vector's or quaternion's four floats (double types convert) and
`to256d()` its four doubles, as the storage types `vec_union_f` and `vec_union`, which convert the
same way. Below the level, read the elements instead (`.a[i]`, `.x`). On ARM64 (the NEON level)
`float32x4_t` takes the place of `__m128`, and there is no counterpart of `__m256d`.

```cpp
vec4f f( 1, 2, 3, 4 );
vec4  d( 1, 2, 3, 4 );
__m128  a = __m128( f );            // v1 and up
__m128  b = __m128( d.to128() );    // v1 and up: double -> float
__m256d c = __m256d( d.to256d() );  // avx and up
// __m128 e = f;                    // does not compile: the conversion must be explicit
```

Registers from other code go the other way through the explicit constructors and assignments.
The types take their lanes from the register, zero the lanes they don't have (w of a vec3f) and
convert precision where needed. A matrix takes one register per row (`__m128` from v1 up); a
double matrix from `__m256d` rows is built from vectors.

```cpp
__m128  r = ext_load_ps();     // any function that returns a register
__m256d q = ext_load_pd();

vec4f v( r );                  // v1 and up: x, y, z, w
vec3f p( r );                  // v1 and up: x, y, z; w is zeroed
quatf o( r );                  // v1 and up: i, j, k, r
vec4  w( r );                  // v1 and up: float -> double
v = r;                         // assignment works the same way
mat4f m( r, r, r, r );         // v1 and up: one register per row

vec4 e( q );                   // avx and up
quat t( q );                   // avx and up
mat4 n( e, e, e, e );          // rows from vectors
```

Below the level there is no register type to take. Values from elsewhere come in as elements,
either through the element constructors (`vec4f( x, y, z, w )`) or through the storage types:

```cpp
vec_union_f u;                 // every level
u.x = f[0]; u.y = f[1]; u.z = f[2]; u.w = f[3];
vec4f v( u );

vec_union d;                   // every level
d.x = g[0]; d.y = g[1]; d.z = g[2]; d.w = g[3];
vec4 e( d );
```

## Choosing the CPU level

Two separate settings decide which instructions a program with styx uses. They have different
names, and the difference matters:

- The **CPU level** picks which of styx's own SIMD code is compiled in, in every layer. It is one
  define before including styx (`-Dlevel` in styx's own builds).
- The **target CPU** is what the compiler may use for all the code it compiles, yours included:
  `-march=` on clang and gcc, `/arch:` on MSVC (`-Dcpu` in styx's own builds).

A program runs on a CPU that has the instructions of both. The levels follow the x86-64
microarchitecture levels (x86-64-v1 to x86-64-v4), with one more, `AVX`, between v2 and v3:

| Define | Instructions styx's code uses | Oldest CPUs with them | Float types | Double types |
|---|---|---|---|---|
| `VECMATH_SCALAR` | none (plain C++) | any x86-64 | scalar code | scalar code |
| `VECMATH_V1` | SSE2 | any x86-64 | sse code | sse code |
| `VECMATH_V2` | + SSE3, SSSE3, SSE4.1, SSE4.2 | x86-64-v2: Intel Nehalem (2008), AMD Bulldozer (2011) | sse code, SSE4 branches | sse code |
| `VECMATH_AVX` | + AVX | Intel Sandy Bridge (2011), AMD Bulldozer (2011) | avx code | avx code |
| `VECMATH_V3` | + AVX2, FMA | x86-64-v3: Intel Haswell (2013), AMD Excavator (2015) | avx code, AVX2 and FMA branches | avx code, AVX2 and FMA branches |
| `VECMATH_V4` | + AVX-512 F, BW, CD, DQ, VL | x86-64-v4: Intel Skylake-SP (2017), AMD Zen 4 (2022) | as `V3`; `mat4f` also AVX-512 | as `V3`; `mat4` also AVX-512 |
| `VECMATH_NEON` | ARMv8 NEON + FMA | any 64-bit ARM / Apple Silicon (M1–M5) | neon code (`float32x4_t`) | neon code (`float64x2_t`) |

Each x86 level may use the instructions of the x86 levels above it in the table. "sse code" and
"avx code" are the two families of SIMD code, the folders `src/vecmath/sse/` and
`src/vecmath/avx/`: a type uses one family at a given level, plus the branches for the newer
instruction sets the level has.

```cpp
#define VECMATH_V3
#include "styx.h"
```

Without a define, styx takes the highest level the target CPU has, from the compiler's macros
(`__AVX2__`, `__SSE4_1__`, ...). On MSVC that means `/arch:AVX512` gives `V4`, `/arch:AVX2`
`V3`, `/arch:AVX` `AVX`, and no `/arch` `V1`: MSVC has no switch for SSE4, so `V2` needs the
define.

The level and the target CPU need not match:

- **A target CPU above the level** is fine. styx runs the level's algorithms and gives the
  level's results (see [Speed or exact results](#speed-or-exact-results)), though the compiler
  may encode them with the newer instructions and use those in your own code. Built for a target
  CPU of its own level, a level needs nothing more: `VECMATH_V2` for an x86-64-v2 target
  contains no AVX instruction, on MSVC and on clang.
- **A level above the target CPU** is a compile error on clang and gcc, which compile an
  intrinsic only for a target that has it: build `V3` with `-march=x86-64-v3` or newer. MSVC
  compiles every intrinsic for any `/arch`, so there the level alone decides what the program
  needs.

### Alignment

The types need their alignment: 16 bytes for the float vectors and quaternions, 32 for the double
ones, 16 for `mat2f` and 32 for `mat2` (each packed into one register's width, no padding), and 64
for the other matrices (`mat3f` is 64 bytes and `mat3` 128 with their padding). Their `alignas`
takes care of it for variables, members and `new` (C++17). A misaligned object, from a cast into a
byte buffer, a packed struct or an allocator that ignores `alignas`, makes the SIMD code fault
with an access violation that names no cause, on clang more than on MSVC (which mostly emits
unaligned moves).

An opt-in check finds such objects: with `VECMATH_ALIGN_CHECK` defined before including styx (in
any build), every default constructor, every copy assignment and, at `V4`, the `mat4` code check
the address, and a misaligned object stops the program with a message:

```
styx: mat4 at 00007FF78FD390A0 is not 64-byte aligned (mat4 needs alignas(64) storage)
```

It is off by default, in debug builds too: it runs in every vector operation, and debug builds of
real-time code (a fixed-timestep simulation that must keep up with the clock) have to stay fast
enough to run. Turn it on when hunting a crash. Defining `VECMATH_ALIGN_FAIL( msg )` before
including styx reports it your way instead (a log, a breakpoint, an exception). The tests build
with it on. The check covers what styx writes; an object only read after being put in place by
other means (`memcpy`, a cast) is caught at its first styx assignment, or by the fault. clang's
`-fsanitize=undefined` (on in zig's debug and release-safe builds) catches the same thing at every
member access.

## Speed or exact results

These settings are for the whole program: every layer that uses these types gets the same
results from them.

By default styx picks accuracy and reproducibility: every level computes each operation with the
scalar code's formulas, in the same order, so every level gives the same bits. The one split is
FMA: levels with fused multiply-add (`V3`, `V4`, `NEON`, and `VECMATH_SCALAR` when the target CPU
has FMA) fuse some multiply-adds, rounding once instead of twice, so they give one set of bits and
the levels without it (`V1`, `V2`, `AVX`, and `VECMATH_SCALAR` otherwise) another. Each set is the
same on clang and MSVC, whatever the target CPU (a `V1` build with a target CPU that has FMA gives
the `V1` bits): styx fuses exactly where its formulas say so (`dot`, `cross`, the matrix products,
determinants and inverses, `sin_cos`' polynomials, ...) and turns clang's own fusion off inside
the library. Your code after the header is compiled as before. gcc can't be told that inside the
library alone (its optimize pragma stops the library's functions from inlining into your code),
and when optimising it fuses across statements, so with gcc compile with `-ffp-contract=off` for
these bits; without it the results are still correct but differ in the last bits.
[explorations/fma](../../explorations/fma/README.md) lists every fused form, its accuracy and speed.

Two defines trade some of the reproducibility for speed. Each is on when defined empty or
non-zero and off when defined as 0.

| Define | Turns on | Changes |
|---|---|---|
| `VECMATH_FAST_SIMD` | itself and `VECMATH_FAST_TRIG` (unless defined as 0) | the fastest SIMD algorithm per operation |
| `VECMATH_FAST_TRIG` | itself | float `sin_cos` and the quatf rotations, MSVC from `V1` up |

```cpp
#define VECMATH_FAST_SIMD      // optional: fastest code everywhere
#define VECMATH_FAST_TRIG 0    // optional: but keep quality trigonometry
#include "styx.h"
```

### Fast SIMD

Some operations have a faster SIMD algorithm that is as stable and about as precise but rounds in
another order. `VECMATH_FAST_SIMD` lets them use it, so results differ in the last bits between
levels and from the scalar code. It also turns on fast trigonometry (below), unless that is
defined as 0. Every operation it changes:

| Operation | Levels | Default | With `VECMATH_FAST_SIMD` | Precision | Time (ns) |
|---|---|---|---|---|---|
| mat4 `determinant` | V1, V2 (sse code) | two-row Laplace expansion | expansion along row 0 with shared 2x2 subfactors, two terms per register | the same | 1.82-1.96 → 1.72-1.77 |
| mat4 `inverse` | V1, V2 (sse code) | 2x2 block method | cofactors from shared 2x2 subfactors, two per register | the same | 6.5-6.7 → 5.7-6.0 |
| float `sin_cos`, quatf `rotation`, `rotation_x/y/z` | `V1` and up, MSVC only | see [Fast trigonometry](#fast-trigonometry) | | | |

Legend: ns per call in the single mode of `benchmarks/simd_paths` on an AMD Zen 5 CPU, default →
fast, the range over clang and MSVC and both levels; lower is better. "The same": both formulas
have the same accuracy on random and ill-conditioned matrices
([explorations/mat4_determinant](../../explorations/mat4_determinant/README.md),
[explorations/mat4_inverse](../../explorations/mat4_inverse/README.md)); the comparison of the two is
in [explorations/mat4_avx_paired](../../explorations/mat4_avx_paired/README.md).

Every other operation keeps the default code. In a build with the flag, the tests compare the
operations in this table with the scalar formulas within an error bound instead of bit for bit
(`test/vecmath/mat4_reference_test.h`; the trigonometry tests use their own bounds for each
mode).

---

### Fast trigonometry

`sin_cos` and the quaternion rotations (`rotation`, `rotation_x/y/z`) compute sine and cosine
together with a polynomial. By default they favour quality; `VECMATH_FAST_TRIG` picks speed:

| | Default (quality) | `VECMATH_FAST_TRIG` (speed) |
|---|---|---|
| double | within 1 ulp near the zeros of sin/cos, 1-2 ulp from the C library elsewhere | same as the default |
| float | computed in double and rounded: correctly rounded | MSVC: Intel SVML, up to 2 ulp; clang/gcc: same as the default |

Legend: the error in ulp (units in the last place of the result); fewer is more accurate. The SVML
code needs an x86 level from `V1` up; `VECMATH_SCALAR` and `VECMATH_NEON` keep the default.

The default only uses SSE2 (and FMA at the levels with FMA, where it fuses the range reduction
and the polynomials; double results follow the two FMA families above, float is correctly rounded
in both), so it works at every level, `VECMATH_SCALAR` included. Angles beyond ±1e9 (and
inf/NaN) are passed to `std::sin` / `std::cos`.

Fast trigonometry changes only float on MSVC, where SVML is about 1.5x faster. The other fast
versions lost in the chains benchmark's orbit camera kernel and were dropped: SVML double was
5-37% slower than the default, and a float polynomial on clang was 10% slower at the levels with
FMA (6-7% faster without).

## Files

| File or folder | What it holds |
|---|---|
| `vecmath.h` | the header to include: shared definitions, the speed options, and the includes that pick each type's code for the level |
| `level.h` | the CPU level selection and the `VECMATH_HAS_...` instruction sets |
| `vec2.h` ... `mat4f.h` | the types' declarations, one header per type |
| `common.inl` | what needs nothing of the level: element access, `close`, `!=`, the identities and the rotations `quat` and `quatf` make |
| `conversions.inl` | the explicit conversions every level shares (from the float storage, between the matrix precisions, and from quaternions to matrices) |
| `rotations.inl` | operations on `vec3`, `quat` and `quatf` that every level shares, such as `rotation_step` |
| `sincos.inl` | `sin_cos`, shared by every level |
| `atan2.inl` | `atan2`, shared by every level |
| `scalar/` | the code with no SIMD, used only with `VECMATH_SCALAR`; one file per type and precision (`vec4_double.inl`, `vec4_float.inl`, ...) |
| `sse/` | the code with SSE2 as its baseline, SSE4 only behind `VECMATH_HAS_SSE4`; one file per type (`vec4_sse.inl`, `vec4f_sse.inl`). `quatf` and `vec4f` have no avx file: their sse one, with FMA branches, serves every x86 level |
| `avx/` | the code with SSE2, SSE4 and AVX as its baseline, AVX2, FMA and AVX-512 only behind `VECMATH_HAS_...`; one file per type, but for `quatf` and `vec4f` |
| `neon/` | the ARM64 NEON + FMA code (`VECMATH_NEON`), one file per type, and `neon/helpers/` (namespace `styx::neon`) |
| `helpers/` | internals shared by more than one of those folders, by purpose (lanes, fma, arith, convert, the `sin_cos` polynomial, the alignment check, ...), namespace `styx::helpers` |
| `sse/helpers/`, `avx/helpers/` | internals of one folder: one file per type plus shared ones, in a namespace per instruction set (`styx::sse`, `styx::avx`, `styx::avx2`, `styx::avx512`) |
