# styx

A header-only C++17 collection of linear algebra types and geometric functions for x86-64 and
ARM64 (Apple Silicon), with hand-written SIMD code (SSE2 and SSE4, AVX and AVX2, FMA, AVX-512 on
x86-64; NEON + FMA on ARM64) next to plain scalar code. The whole library is also available as one
amalgamated header, `single_headers/styx.h`, and each part of it as a smaller single header of its
own (see Single headers below).

On x86-64, styx is built and tested on Windows with MSVC and with clang (the clang that ships with
zig), and on Linux with the same clang and with gcc. On macOS (Apple Silicon / ARM64), styx is
built and tested with Apple `clang++` via `macos.py` (`VECMATH_NEON` and `VECMATH_SCALAR`). The
few OS calls it makes (memory pages and the clock) have a Windows and a POSIX version. With gcc,
compile with `-ffp-contract=off` (see Speed or exact results).

On Windows styx doesn't include `<windows.h>`: it declares the five Win32 functions it calls
itself (`src/os/helpers/win32.h`), with the same types windows.h gives them, so none of windows.h's
macros (`min`, `max`, `near`, `far`, ...) reach your code through styx, and windows.h may still be
included before or after styx. Define `STYX_INCLUDE_WINDOWS_H` to have styx include the real
`<windows.h>` first instead; the tests do, so that styx stays free of names those macros would
break.

### Single headers

`single_headers/` holds the whole library in one file and each part of it with only what that
part needs, so code that wants the arenas or the vectors alone doesn't compile the rest:

| header | for | holds |
|---|---|---|
| `styx.h` | everything | every layer below |
| `styx_os.h` | the clock and memory pages | types, os |
| `styx_memory.h` | the arenas, copy, equal, compare | types, base, os, memory |
| `styx_collections.h` | slices, arrays, the hash maps, text | types, base, os, memory, collections |
| `styx_util.h` | random numbers, the timer, CPU detection | types, os, util |
| `styx_vecmath.h` | vectors, quaternions, matrices, trigonometry | types, base, vecmath |
| `styx_batch.h` | the SIMD scans over arrays | types, base, vecmath, batch |
| `styx_algo.h` | algorithms on indices, keys and graphs (union-find, grouping by key, sorts) | types, base, os, memory, collections, util, algo |
| `styx_geometric.h` | shapes, hulls, GJK, EPA, MPR, manifolds | types, base, os, memory, collections, util, vecmath, batch, algo, geometric |
| `styx_physics.h` | a world of rigid bodies and joints | types, base, os, memory, collections, util, vecmath, batch, algo, geometric, physics |

The layers are styx's parts in the order they build on each other. types are the number types
(int8 to uint64 of exactly their width, usize, isize, uintptr, fp32, fp64) and base the compiler
hints, the CPU level and mem::copy, which every other part uses. styx's own code uses these names
rather than the standard library's (`usize` for `std::size_t`), so a search for `std::` finds
real standard library use.

Any mix of the headers can be included, in one file or in several: each layer sits inside its own
guard (`STYX_LAYER_<NAME>`) and comes in once, so `styx_vecmath.h` and `styx_collections.h`
together share their types and base layers, and either with `styx.h` adds nothing twice. Options
such as the CPU level and the speed options must be the same for every styx header in a program,
as they are for `src/`.

## What's in it

All types live in namespace `styx`.

| Double precision (`fp64`) | Float precision (`fp32`) | |
|---|---|---|
| `vec2`, `vec3`, `vec4` | `vec2f`, `vec3f`, `vec4f` | vectors |
| `quat` | `quatf` | quaternions |
| `mat2`, `mat3`, `mat4` | `mat2f`, `mat3f`, `mat4f` | row-major matrices |

- **Vectors:** element access `v( n )`, arithmetic operators (element-wise, and with scalars on
  either side), unary `-`, `==` / `!=`, `close`, `dot`, `cross` (vec3), `len`, `len_sqr`, `norm`,
  `clamp`, `emin`, `emax`, `sgn`, and `rot_90` / `rot_n90` (vec2).
- **Quaternions:** `identity`, `rotation( axis, radians )`, `rotation_x/y/z`, the quaternion
  product `a * b`, `+`, `-`, scaling by a scalar, `conj`, `rotate( vec3, quat )` and the faster,
  less accurate `rotate_fast( vec3, quat )` (both need a unit quaternion), plus `dot`, `len`,
  `len_sqr`, `norm`, `close`, `clamp`, `emin`, `emax`, `sgn`.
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
- **Geometry** (`styx::geometric`): convex shapes placed in the world, their support
  functions, convex hulls of point sets, debug meshes for drawing them, and the distance,
  intersection and contact (depth, normal, points) of any two by GJK, EPA or MPR, see
  [Shapes](#shapes); `barycentric`, `line_triangle_test`,
  `maxsupport`.
- **Memory arenas** (`styx::mem`): fixed, growing and buffer arenas, untyped and typed; see
  [Memory arenas](#memory-arenas).
- **Collections** (`styx::col`): views (`slice<T>`, `str_slice`), arrays (`fixed_array`,
  `block_array`), rings (`ring_buffer`, `fifo_queue`, `block_ring`), a `hash_map`, finished UTF-8 text (`str`) and a `string_builder`, all on
  arenas; see [Collections](#collections).
- **OS layer** (`styx::os`): the page calls (`info`, `reserve`, `reserve_at`, `commit`,
  `decommit`, `release`) and the raw clock (`ticks`, `tick_seconds`) the rest of styx is built
  on, one function per OS call.
- **Utilities:** fast random generators, not for cryptography, in two families with the same
  interface (`Rng32` and `Rng64` in `styx::xor_shift` and `styx::split_mix`), a timer
  (`styx::timer::Timer`), `styx::util::swap`, and the CPU's features read at run time (the
  `cpuinfo` struct, in the global namespace).

### Converting between types

Every vector and quaternion type can be built from any other, of any length and either precision,
but only explicitly. Lanes the target type doesn't have are zeroed. Each matrix converts to the
other precision of the same size the same way (`mat4f( m )`, `mat2( m2f )`). No operator mixes
precisions: convert one operand first. Converting to and from a SIMD register is explicit too
(next section), and the library has no implicit constructors; the arenas' conversion
to `arena_ref` is the one implicit conversion.

```cpp
vec3 v3( 1, 2, 3 );
vec4 v4 = vec4( v3 );    // ok: ( 1, 2, 3, 0 )
vec4 p  = vec4( v3, 1 ); // ok: ( 1, 2, 3, 1 ), a vec3 and w
vec3 b  = vec3( v4 );    // ok: drops w
vec4f f = vec4f( v4 );   // ok: double -> float
// v4 = v3;              // does not compile: the conversion must be explicit
```

### SIMD registers for other code

The types expose only the registers their CPU level uses: an `__m128` from v1 up and an `__m256d`
from the AVX level up. Below those levels the types have no such member, constructor or
conversion, so code that needs a register the level lacks doesn't compile. This keeps a level from
ever holding a register it doesn't support (MSVC moves a bare `__m256d` with AVX instructions even
when not building for AVX), and the scalar build is plain floats and doubles.

To hand a value to other SIMD code, convert explicitly. The float types convert to `__m128`
themselves; `to128()` gives any type's four floats (double types convert) and `to256d()` any
type's four doubles, as the storage types `vec_union_f` and `vec_union`, which convert the same
way. Below the level, read the elements instead (`.a[i]`, `.x`).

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

Two separate settings decide which instructions a program with styx uses, and this README keeps
their names apart:

- The **CPU level** picks which of styx's own SIMD code is compiled in. It is one define before
  including styx (`-Dlevel` in styx's own builds).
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

Each level may use the instructions of the levels above it in the table. "sse code" and "avx code"
are the two families of SIMD code, the folders `src/vecmath/sse/` and `src/vecmath/avx/`: a type
uses one family at a given level, plus the branches for the newer instruction sets the level has.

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
ones, 16 for `mat2f` and 32 for `mat2` (each packed into one register's width, no padding), and
64 for the other matrices (`mat3f` is 64 bytes and `mat3` 128 with their padding). Their `alignas` takes care of it for variables, members and `new` (C++17). A
misaligned object, from a cast into a byte buffer, a packed struct or an allocator that ignores
`alignas`, makes the SIMD code fault with an access violation that names no cause, on clang more
than on MSVC (which mostly emits unaligned moves).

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
other means (`memcpy`, a cast) is caught at its first styx assignment, or by the fault. clang's `-fsanitize=undefined` (on in zig's debug and release-safe builds)
catches the same thing at every member access.

## Speed or exact results

By default styx picks accuracy and reproducibility: every level computes each operation with the
scalar code's formulas, in the same order, so every level gives the same bits. The one split is
FMA: levels with fused multiply-add (`V3`, `V4`, and `VECMATH_SCALAR` when the target CPU has
FMA) fuse some multiply-adds, rounding once instead of twice, so they give one set of bits and the
levels without it (`V1`, `V2`, `AVX`, and `VECMATH_SCALAR` otherwise) another. Each set is the
same on clang and MSVC, whatever the target CPU (a `V1` build with a target CPU that has FMA gives
the `V1` bits): styx fuses exactly where its formulas say so (`dot`, `cross`, the matrix products,
determinants and inverses, `sin_cos`' polynomials, ...) and turns clang's own fusion off inside
the library. Your code after the header is compiled as before. gcc can't be told that inside the
library alone (its optimize pragma stops the library's functions from inlining into your code),
and when optimising it fuses across statements, so with gcc compile with `-ffp-contract=off` for
these bits; without it the results are still correct but differ in the last bits.
[explorations/fma](explorations/fma/README.md) lists every fused form, its accuracy and speed.

Two defines trade some of the reproducibility for speed. Each is on when defined empty or
non-zero and off when defined as 0.

| Define | Turns on | Changes |
|---|---|---|
| `VECMATH_FAST_SIMD` | itself and `VECMATH_FAST_TRIG` (unless defined as 0) | the fastest SIMD algorithm per operation |
| `VECMATH_FAST_TRIG` | itself | float `sin_cos` and the quatf rotations, MSVC only |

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
| float `sin_cos`, quatf `rotation`, `rotation_x/y/z` | all, MSVC only | see [Fast trigonometry](#fast-trigonometry) | | | |

Legend: ns per call in the single mode of `benchmarks/simd_paths` on an AMD Zen 5 CPU, default →
fast, the range over clang and MSVC and both levels; lower is better. "The same": both formulas
have the same accuracy on random and ill-conditioned matrices
([explorations/mat4_determinant](explorations/mat4_determinant/README.md),
[explorations/mat4_inverse](explorations/mat4_inverse/README.md)); the comparison of the two is
in [explorations/mat4_avx_paired](explorations/mat4_avx_paired/README.md).

Every other operation keeps the default code. In a build with the flag, the tests compare the
operations in this table with the scalar formulas within an error bound instead of bit for bit
(`test/vecmath/mat4_reference_test.h`; the trigonometry tests use their own bounds for each
mode).

### Fast trigonometry

`sin_cos` and the quaternion rotations (`rotation`, `rotation_x/y/z`) compute sine and cosine
together with a polynomial. By default they favour quality; `VECMATH_FAST_TRIG` picks speed:

| | Default (quality) | `VECMATH_FAST_TRIG` (speed) |
|---|---|---|
| double | within 1 ulp near the zeros of sin/cos, 1-2 ulp from the C library elsewhere | same as the default |
| float | computed in double and rounded: correctly rounded | MSVC: Intel SVML, up to 2 ulp; clang/gcc: same as the default |

The default only uses SSE2 (and FMA at the levels with FMA, where it fuses the range reduction
and the polynomials; double results follow the two FMA families above, float is correctly rounded
in both), so it works at every level, `VECMATH_SCALAR` included. Angles beyond ±1e9 (and
inf/NaN) are passed to `std::sin` / `std::cos`.

Fast trigonometry changes only float on MSVC, where SVML is about 1.5x faster. The other fast
versions lost in the chains benchmark's orbit camera kernel and were dropped: SVML double was
5-37% slower than the default, and a float polynomial on clang was 10% slower at the levels with
FMA (6-7% faster without).

## Memory arenas

styx never allocates behind the caller's back: code that needs memory takes it from an arena the
caller owns. An arena hands out memory by moving a position forward (a push) and frees all of it
at once (a reset), so everything in one arena has one lifetime: pushed during one phase (a frame,
a step of an algorithm), dead together at the next reset. `pop` ends the last pushes early.

| Kind | Memory | Grows |
|---|---|---|
| `buffer_arena` | a buffer the caller owns (static, stack, another allocator) | no |
| `fixed_arena` | `bytes` from the OS, reserved and committed at creation | no |
| `growing_arena` | `cap` bytes of address space reserved, committed as it fills (`initial`, then `step` at a time) | up to `cap` |

All sizes are in bytes. A growing arena's memory never moves, so pointers into it stay valid as
it grows. `reset` is O(1) and keeps the memory; `growing_arena::reset_and_decommit` also gives the
pages above `initial` back; `release` (or the destructor) gives everything back.

Arenas can also be placed at a chosen address, and a region of arenas can be dumped and rebuilt
by a later run: see [Fixed addresses, regions and dumps](#fixed-addresses-regions-and-dumps).

- **Untyped:** `push_bytes( size, align )`, `push_bytes_zeroed`, and the `try_` forms, for raw
  bytes. For objects of any trivially destructible type, `push<T>()`, `push( value )`,
  `push_array<T>( n )`, `push_array( values, n )` (copies `n` elements from `values`) and their
  `_zeroed` and `try_` forms align and construct them in place:
  `mat4 *m = arena.push( mat4( 2.0 ) );`. Use these rather than casting `push_bytes`' result:
  C++ needs an object constructed before it is used.
- **Typed:** `typed_buffer_arena<T>`, `typed_fixed_arena<T>`, `typed_growing_arena<T>` hold one
  array of a trivially destructible `T`, sized in elements: `push()`, `push( value )`,
  `push_array( n )`, `push_array( values, n )`, the `_zeroed` and `try_` forms, `operator[]`,
  `count()`, `capacity()`, `data()`, and `begin()` / `end()` for range-for loops.
- **Refs:** `arena_ref` and `typed_arena_ref<T>` let a function push into an arena it doesn't
  own; they can't reset it. A ref must not outlive a move of its arena.
- **Pop:** `pop( bytes )` on an arena or `arena_ref`, `pop( n = 1 )` elements on a typed arena
  or `typed_arena_ref`, rewinds the position: a partial reset of the last pushes, whose memory
  the next pushes reuse. It returns false and changes nothing when less is there. It keeps the
  memory (committed pages stay committed) and isn't counted by `reset_count()`. A function can
  rewind its own pushes on a scratch arena this way before it returns. It isn't thread safe and
  pops whatever was pushed last, so it suits one owner with nothing pushed after its pushes. A
  typed arena's `last()` is its last element, or nullptr when it is empty: read an element
  through it before popping, since a popped element is poisoned like reset memory:

  ```cpp
  while( const item *t = stack.last() ) {
    use( *t );
    stack.pop();
  }
  ```
- **Growing in place:** `arena_ref::resize_last( p, old_size, new_size )` resizes the block at
  `p` in place when it is the arena's last push and the new size fits, and returns whether it
  did; on `false` nothing changed, and the caller pushes a new block and copies. A collection
  grows this way without copying while nothing has been pushed after it. `reset_count()` counts
  the arena's resets and releases, so code that keeps memory from an arena can check that it
  hasn't been reset since. `same_arena( other )` says whether two refs push into one arena, for
  functions that need their work memory apart from their output.

**A full arena.** `push…` never returns null: an arena that can't give what was asked (full, or
an OS that refuses memory) is reported through `STYX_MEM_FAIL( msg )` and the program aborts.
`try_push…` returns `nullptr` instead, for code that can handle it. By default `STYX_MEM_FAIL`
prints to stderr; define it before including styx to log, break or throw.

**Memory statistics.** Every arena has `high_water()`, the most it has held since creation
(bytes, or elements for the typed arenas), kept when it rewinds, so a push pays nothing. For
sums, give arenas a `memory_tracker` as their constructor's optional last parameter:

```cpp
styx::mem::memory_tracker render;
styx::mem::growing_arena  meshes( 1 << 20, 1 << 20, 1 << 30, &render );
styx::mem::typed_fixed_arena<particle> particles( 10000, &render );
// ...
const styx::mem::memory_report r = render.update();
// r.arenas, r.in_use, r.committed, r.reserved, each with its peak over updates
```

The arenas count nothing: `update()` reads each tracked arena's position, committed and
reserved bytes and peak, `report()` returns the last update's sums, and `for_each` visits each
arena's numbers. One tracker per subsystem gives usage per subsystem. The tracked arenas form a
list through their own states, so a tracker allocates nothing; an arena keeps its place through
moves and leaves on `release` or destruction. A tracker moves too, taking its arenas along, so a
struct holding a tracker and its arenas (tracker declared first) can be moved. `update()` and the
tracked arenas' construction, moves and destruction belong on one thread; pushes, resets and
grows may run on others meanwhile (the arenas write what `update()` reads with relaxed atomic
stores, which cost a push nothing). The sums are exact when
read; their peaks are the largest seen by an update, so a peak between two updates is missed
(`peaks`, the sum of the arenas' own exact peaks, bounds it from above).

**Debug checks** are opt-in in every build:

| Macro | Build option | What it does |
|---|---|---|
| `STYX_MEM_CHECK` | (the tests always define it) | the typed `operator[]` checks the index against `count()` and reports through `STYX_MEM_FAIL`; the collections check theirs too (see [Collections](#collections)) |
| `STYX_MEM_POISON` | `-Dmem-poison` | memory at and above the position is poisoned under ASan, so a stale or overrunning access is reported; without ASan a reset or pop fills what it frees with 0xDD |
| (ASan) | `-Dasan` (MSVC only: zig ships no ASan runtime) | builds with `-fsanitize=address` |

**Speed.** A push onto a warm typed arena costs 0.55-0.65 ns, as fast as a hand-written bump
pointer, against about 19 ns for `malloc`/`free` and 19-31 ns for `new`/`delete`. Untyped
pushes cost 0.1-0.2 ns more (they align each push). ns per 32-byte object, 10000 made and freed
per frame, fastest of 300 frames, lower is better (AMD Zen 5):

| | `typed_fixed_arena` | `malloc`/`free` | `new`/`delete` | `std::vector`, reused | new arena every frame |
|---|---:|---:|---:|---:|---:|
| clang (zig) | 0.55 | 18.5-19.0 | 18.9-30.8 | 3.37 | 4.7-4.9 |
| MSVC | 0.64 | 18.3-18.9 | 19.4 | 0.67 | 5.5-5.6 |

The last column is the cost of a cold arena (reserve, commit, first-touch page faults, release),
so keep arenas alive across frames. The program and the full results are in
[explorations/arena_push](explorations/arena_push/README.md).

### Fixed addresses, regions and dumps

A run can save its arenas and a later run can load them back with every pointer in them valid,
because everything goes back to the same virtual addresses. A scene that takes long to build
(hulls, a settled simulation) then loads in the time it takes to read the bytes, and a failing
frame can be saved and loaded again while only the code around it changes.

#### Placing an arena

The fixed and growing arenas, typed or not, take `place_at{ address }` as their first argument;
their memory then starts there. The address must be a multiple of the reserve granularity (64
KiB on Windows, a page elsewhere). 8 TiB to 64 TiB (`0x0800'0000'0000` to `0x4000'0000'0000`)
was free at start-up in every run on Windows and Linux, whatever else moved
([explorations/address_space](explorations/address_space/README.md)), so pick addresses there.

```cpp
styx::mem::fixed_arena a( styx::mem::place_at{ base }, bytes );   // aborts if the address is taken
styx::mem::placed_fixed_arena p = styx::mem::fixed_arena::try_place( styx::mem::place_at{ base }, bytes );
if( !p.placed ) { /* empty, no memory: use another address or a normal arena */ }
```

A placed arena is asked for at exactly its address, never somewhere near it: when anything in the
process holds part of the range, the constructor reports it through `STYX_MEM_FAIL` like any OS
refusal, and `try_place` returns `placed` false. `os::reserve_at` is the same at the OS layer.

---

#### Regions

An arena's bookkeeping (its position, committed end and reset count) lives in the arena object,
wherever the caller put it, and collections point at it through their arena references. A
`region` keeps that bookkeeping at its fixed address too: one reservation holding a header, the
bookkeeping of up to `max_arenas` arenas, and each arena's memory in its own slice, which grows
in place as a growing arena does (`initial == cap` makes it a fixed one).

```cpp
styx::mem::region   r( styx::mem::place_at{ base }, styx::usize( 1 ) << 30, 4 ); // 1 GiB, 4 arenas
styx::mem::arena_ref objects = r.add_arena( 1 << 16, 1 << 16, 1 << 20 );   // initial, step, cap
styx::mem::typed_arena_ref<vec3> points = r.add_typed_arena<vec3>( 1024, 1024, 1 << 20 );
world *w = objects.push<world>();
r.set_root( 0, w );    // found again after a restore with r.root( 0 )
```

References to a region's arenas stay valid when the region object moves, since nothing they
point at moves. `r.arena( i )` and `r.typed_arena<T>( i )` give an arena again by the order it
was added. The header keeps eight roots, pointers to the caller's top-level objects; one root
pointing at a struct of the caller's own holds as many as it needs. A region's arenas can be
reset one by one or all at once, and tracked by a `memory_tracker`; the region gives all its
memory back at once.

---

#### Dumps

`dump` writes a region through a write function the caller gives, and `region::restore` reads it
back through a read function; styx does no file I/O. Each takes a context pointer and returns
false when it couldn't move all the bytes:

```cpp
bool write_file( void *context, const void *data, styx::usize bytes ) {
  return std::fwrite( data, 1, bytes, static_cast<FILE *>( context ) ) == bytes;
}
bool read_file( void *context, void *data, styx::usize bytes ) {
  return std::fread( data, 1, bytes, static_cast<FILE *>( context ) ) == bytes;
}

const styx::mem::region_layout layout = { styx::geometric::layout_fingerprint(), my_version };
r.dump( write_file, out, layout );                    // false if a write failed

// later, in another run:
styx::mem::restored_region back = styx::mem::region::restore( read_file, in, layout );
if( back.status == styx::mem::region_restored ) {
  world *w = static_cast<world *>( back.r.root( 0 ) );
}
```

A dump holds a header, the region's own header and bookkeeping, and each arena's used bytes, not
its free or uncommitted space. A restore reserves the same range at the same address, checks the
bookkeeping against the region's bounds (so a damaged file can't make it write outside the
region), commits each arena and reads its bytes back. When it can't, the status says why (the
read failed, not a dump, another pointer or page size, another layout, the address in use, a
damaged dump) and nothing is left reserved. Restored arenas keep their positions, reset counts
and peaks, and grow as before.

#### What survives a restore

A restore brings back the region's bytes at their addresses, so pointers into the region stay
valid: from one arena to another, to the region's own objects, to hulls built in it. Everything
else in the new run is somewhere else (the executable, its globals, the stack, the C heap and the
libraries load at new addresses), so a region must not hold pointers to it:

| Survives | Doesn't |
|---|---|
| pointers into the region, arena references to its arenas, collections built on them, hulls and shapes whose hulls are in it | string literals (a text slice of `"abc"` points into the executable), the C heap, globals, function pointers, anything in another arena |

styx's own types store pointers only into the arena they were built in, into the arena whose
reference they hold, or to something the caller gave them (a shape's hull, a text slice's
characters), and none stores a function pointer: the hash map picks its hash by key type at
compile time. So a region keeps to the rule when its hulls, texts and arenas are its own. The
region's links to a `memory_tracker` are cleared on restore; pass a tracker to `restore` to link
it again. Nothing may push into a region while it is dumped.

A program built at a fixed load address (`-no-pie` on Linux, `/DYNAMICBASE:NO` on Windows) keeps
its code and globals at the same addresses from run to run, so stored function pointers and
literals of the same build would survive too; that is the program's choice, not something styx
relies on.

#### The layout check

A dump stays loadable while only code changes (new logic, other parameters, a fixed bug) and is
refused when the layout of something stored in it changes, since a field added or moved shifts
everything after it. `region_layout` holds two numbers:

- `styx`: styx's layout fingerprint, a hash of the sizes, alignments and member offsets of the
  types a layer can put in a region, computed at compile time. Pass the one for the highest
  layer the region holds: `mem::layout_fingerprint()` for arenas alone,
  `col::layout_fingerprint()` with collections, `geometric::layout_fingerprint()` with hulls or
  shapes. Each includes the layers below it. It changes with the CPU level only where a layout
  does (a vector type's size).
- `caller`: the caller's own version number, bumped whenever a struct it stores in the region
  changes.

A restore with either number different returns `region_layout_differs` before touching memory.
`region::restore( read, context, layout, region_skip_layout_check )` loads the dump anyway, at the
caller's risk, for when the changed struct isn't in the part being looked at; `back.dumped` says
which layout the dump was taken with. A field whose meaning changes while its layout stays passes
any check.

Mapping a dump file straight to the region's address, so pages load only when touched, was tried
and left out: it is near free on Linux, but on Windows each page faults in on its own, which made
it slower than reading the file, and arenas can't grow inside the view
([explorations/region_dump](explorations/region_dump/README.md), which also measures a restore at
13 to 15 times faster than rebuilding a scene of 64,000 shapes).

## Collections

`styx::col` holds collections that take their memory from an arena the caller owns and never
free it; what they leave behind stays until the arena's reset. Their operations on text are
free functions, found by argument-dependent lookup, like `dot( a, b )`.

```cpp
template <class T> struct slice { T *data; usize count; };   // a view of elements
template <class T> struct fixed_array;                              // capacity fixed when made
template <class T, usize BlockBytes = 4096> struct block_array; // grows in blocks
struct str_slice { const char *data; usize size; };          // a view of text
struct str : str_slice {};                                          // finished text, zero after
class string_builder;                                               // appends into an arena
template <class T, class Order, class Array> struct heap;            // first by an order at the top
template <class K, class V, usize EntriesPerBlock = 256> class hash_map;
template <class K, class V> struct fixed_unstable_map;              // erased places are reused
template <class T> struct ring_buffer;                              // index wraps around
template <class T> struct fifo_queue;                               // first in, first out
template <class T> struct block_ring;                               // blocks, oldest released first
```

**Arrays** come in three kinds, by how they may grow. None ever moves an element, so pointers to
elements stay valid until the arena's reset, and elements need only be trivially destructible.

| Kind | Grows | Memory | One slice |
|---|---|---|---|
| `fixed_array<T>` | no: its capacity is given when it is made | taken from a shared arena at once | yes |
| `mem::typed_growing_arena<T>` | up to its cap, in place | an arena of its own (an OS reservation) | yes, `view( a )` |
| `block_array<T, BlockBytes>` | without limit | blocks of `BlockBytes` (4 KB by default; 0: a size given when it is made) on a shared arena, behind a directory | no: one per block |

A fixed array suits many arrays on one arena, such as one per item of a list, when a bound is
known; pushing past it is reported through `STYX_MEM_FAIL` (`try_push` returns `nullptr`). The
dedicated array, a typed growing arena, suits a few large arrays. A block array grows on a
shared arena without copying, but every one takes at least one block, so it suits a few large
arrays whose size isn't known. Its block size is a template argument, so indexing shifts by a
constant; `block_array<T, 0>` takes the size from its constructor instead, which made Quickhull
3-15% slower. All three have `push` and `operator[]`. The two in `styx::col`
keep their state in public fields, as a slice does (`data`, `count`, `cap` on a fixed array;
`dir`, `blocks`, `count` on a block array): elements can be written into a fixed array's `data`
and counted after, and `a.count = 0` empties it; keeping the fields sensible is the caller's
job. Both have `last()` and `pop( n = 1 )`, as the typed arenas do: `pop` ends the last `n`
elements, or returns false when fewer are there; a block array also has `clear()`, which ends
all of them. A block array keeps the blocks it no longer uses, and the
next pushes fill them again, so an array emptied and refilled in a loop takes memory only for
its largest fill. A block array's `operator[]` loads its directory first, so read everything
block by block, which is as fast as a contiguous array
([explorations/block_reads](explorations/block_reads/README.md)):

```cpp
for( usize k = 0; k < particles.blocks; ++k ) {
  for( particle &p : particles.block( k ) ) {
    ...
  }
}
```

**Rings** are arrays whose index wraps around: position i is slot i % capacity, and positions
only grow, so a later element always has a higher position. Like a fixed array, each takes its
memory at once when made and never grows.

A `ring_buffer<T>` is the ring itself: a power-of-two count of slots (the capacity asked for,
rounded up), indexed by any position. A `fifo_queue<T>` keeps first in, first out order on one:
`push` at the back, `pop( n = 1 )` from the front, `front()`, `back()` and `operator[]` counted
from the front, with `first` and `next` as its public positions. A `block_ring<T>` hands out
contiguous blocks of any size and takes them back oldest first, for data that dies in the order
it was made: `try_push( n )` gives n elements or `nullptr`, and `release( p )` ends everything
before position p. A block that would cross the ring's end starts at the next lap instead.

```cpp
col::block_ring<point>       pts( arena, 4096 );
col::fifo_queue<usize> starts( arena, 256 ); // each live block's start
point *b = pts.try_push( n );                      // starts at position pts.next - n
starts.push( pts.next - n );
...
starts.pop();                                      // the oldest block is done
pts.release( starts.empty() ? pts.next : *starts.front() );
```

Quickhull keeps the points each step hands on in a block ring with a queue of the blocks. Its
faces are handled in creation order and points only move to newer faces, so the blocks die
oldest first and the ring's memory is reused through the build.

**Text is UTF-8**, so every Unicode character fits and sizes are in bytes. A `str_slice` may point
into the middle of other text, so no zero byte follows it; a `str` promises one, so its `data`
can go straight to printf, fopen or the OS, and a function that needs the zero takes a `str`.
Every `str` is a `str_slice`; a literal converts to either. A `string_builder` or
`copy( arena, s )` makes a `str` in an arena:

```cpp
styx::col::string_builder b( arena );
b.append( "kernel " );
b.append_int( k );
b.append( ',' );
b.append_fixed( ns, 3 );
const styx::col::str line = b.finish(); // zero-terminated; b is empty again
```

The builder doubles its buffer as it grows, in place while the buffer is the arena's last push
(`arena_ref::resize_last`), otherwise by copying to a new push; `finish` gives the unused bytes
back. It appends text, characters, code points, integers (a hand-written formatter) and doubles
(`append_fp64`, the shortest text that reads back the same, and `append_fixed`, as `%.*f`, both
through `std::to_chars`).

**Operations** on any `str_slice`, all free functions that never fail (positions past the end
are clamped):

- **Bytes:** `begin( s )` and `end( s )`, so a range-for walks the bytes, and `bytes( s )`, the
  same as a `slice<const char>`.
- **Pieces:** `take`, `drop`, `take_last`, `drop_last`, `sub( s, start, end )`, `trim`,
  `trim_start`, `trim_end`.
- **Searching:** `find` (a character or text), `find_last`, `contains`, `starts_with`,
  `ends_with`; `find` returns `s.size` when there is no match, so `take( s, find( s, ',' ) )` is
  the text before the first comma, or all of it.
- **Splitting:** `cut( s, sep )` returns the text before and after the first separator and
  whether there was one; a loop of cuts splits a line into fields.
- **Comparing:** `compare`, `==`, `!=`, `<` (byte order, which for UTF-8 is code point order), and
  `hash`, 64 bits for hash maps (not seeded, so not for keys an attacker picks).
- **Numbers:** `parse_int64`, `parse_uint64`, `parse_fp64` read a number at the start of the text
  as `std::from_chars` does and return its value, the rest of the text and whether it worked.
- **UTF-8:** `decode_utf8( s, i )` reads the character at byte `i` (an invalid byte reads as
  U+FFFD, one byte long, so a walk always moves on), `encode_utf8`, `valid_utf8`,
  `count_code_points`.

**The hash map** keeps its entries (key and value) in insertion order, in blocks behind a
directory, and finds them through a table of slots with open addressing and linear probing, at
most 3/4 full. Entries never move, so a pointer to a value stays valid until the arena's reset,
and iteration visits the live entries in insertion order. Nothing is taken from the arena until
the first insert; a reserve given to the constructor is a hint.

Each entry costs its own size plus the slot table's 8 bytes per slot, at 4/3 to 8/3 slots per
entry. A map that grows also leaves its old slot tables in the arena, so it takes the entry's
size plus 11 to 43 bytes per entry; a reserve that covers every insert keeps it to 11 to 21.
Entries come in blocks of `EntriesPerBlock`, so the first insert takes a whole block (4 KB for
16-byte entries) and the last block may be mostly empty. The `bytes` field says what a map has
taken.

```cpp
col::hash_map<col::str_slice, int> counts( arena );
counts["apple"] += 1;                        // added as 0 if it isn't there
if( int *n = counts.find( "pear" ) ) { ... } // nullptr if it isn't there
counts.insert( "fig", 3 );                   // {value, inserted}: an existing value is kept
counts.erase( "apple" );
for( const col::hash_map<col::str_slice, int>::entry &e : counts ) {
  use( e.key, e.value );
}
```

String keys are views: the map keeps the `str_slice`, not the characters, so they must outlive
it. Integers, enums, pointers, `str_slice` and `str` have a hash; other key types specialise
`col::key_hash<K>` and are compared with `==`.

Erasing marks the entry and never compacts: the entry stays in its block, and inserting its key
again appends a new one. When the slot table is full it is rebuilt from the live entries only,
which doubles it when nothing was erased, and the old table stays in the arena. The public fields
`count` (live entries), `appended` (entries ever appended) and `bytes` (bytes taken from the
arena) say what that leaves behind, so a caller can watch for waste and `copy_live( a, m )` the
live entries into a new map on a fresh arena when it suits. The slot table itself is private, so
its growth strategy can change.

How it compares with `std::unordered_map` on both compilers, for entities kept by id and by name,
is in [benchmarks/simulation](benchmarks/simulation/README.md#the-map-simulations): building is
2-7 times faster, finds are faster on everything but MSVC's integer hits in cache (about level),
and iteration is 3-5 times faster in cache and far more beyond it, where the std map follows a
list of nodes scattered through memory.

**The fixed unstable map** is for entries that come and go for a long time, when the most there can
be at once is known. It takes its memory when it is made, and an erased entry's place is free for
the next insert, so it never takes more.

The price is in its name: an erase moves other entries to close the gap, so it ends every pointer
to a value and every iterator. Inserts move nothing.

```cpp
col::fixed_unstable_map<uint64, uint32> joined( arena, 100 ); // room for 100 entries
++joined[key];                                                // added as 0 if it isn't there
if( uint32 *n = joined.find( key ) ) { ... }                  // valid until the next erase
joined.erase( key );                                          // moves other entries
```

| | `hash_map` | `fixed_unstable_map` |
|---|---|---|
| Capacity | grows without limit | given when it is made |
| An erased entry's memory | kept until the arena's reset | reused by the next insert |
| Pointers to values | valid until the arena's reset | valid until the next erase |
| Iteration | in insertion order | in slot order |

Inserting into a full one is reported through `STYX_MEM_FAIL`; `try_insert` gives a null value
instead. The entries sit in the slots themselves, with a 4-byte tag each, at 4/3 to 8/3 slots per
entry of the capacity. Keys are hashed and compared as `hash_map`'s are.

A `heap<T, Order>` keeps the item that comes first at the top, for work taken best first. The order
is a struct with `before( a, b )`; the items sit in a `block_array`, or in a `fixed_array` given as
the third parameter:

```cpp
struct furthest {
  bool before( const candidate &a, const candidate &b ) const { return a.dist > b.dist; }
};
col::heap<candidate, furthest> h{ col::block_array<candidate>( arena ) };
h.push( c );
const candidate best = h.pop(); // the furthest one
```

**Moving.** The arrays, the map and the builder can be moved, so a function can build one and return it;
the source is left empty, and no element moves, since they live in the arena. They can't be
copied: two would push into one buffer. Each holds an `arena_ref`, so, like any ref, it must not
outlive a move of its arena: make collections after their arena is where it will stay.

Under `STYX_MEM_CHECK`, indexing checks its bounds, a `str` made from a pointer and a size checks
for the zero, and the arrays, the map and the builder check that their arena hasn't been reset
under them. Besides the
arenas, the collections need `<charconv>` (numbers) and `<cstring>` (searching and comparing).

## Algorithms

`styx::algo` holds algorithms on indices, keys and graphs. Their results are arrays from an arena
the caller gives.

`disjoint_sets` is union-find: it tells which elements are connected, from pairs joined one at a
time, such as bodies connected by joints.

```cpp
algo::disjoint_sets s = algo::make_disjoint_sets( 6, scratch ); // 0 .. 5, each its own set
algo::join( s, 1, 2 );                                          // true
algo::join( s, 5, 2 );                                          // true
algo::join( s, 5, 1 );                                          // false: one set already, a loop
algo::find( s, 5 );                                             // 1, the set's root
algo::flatten( s );                                             // s.root is now 0 1 1 3 4 1
```

A set is named by its root, the lowest index in it, so the names don't depend on the order of the
joins. `find` shortens the way to the root as it goes, so long chains stay cheap. After `flatten`,
and until the next `join`, `s.root[i]` is the root of `i` for every element.

`group_by_key` groups items by a small key with a counting sort, in time linear in the items and
groups:

```cpp
const uint32 keys[5] = { 2, 0, algo::no_group, 2, 0 }; // no_group leaves an item out
algo::key_groups g = algo::group_by_key( { keys, 5 }, 3, scratch );
// g.first is 0 2 2 4 and g.index is 1 4 0 3: group 2 is index[first[2]] up to index[first[3]]
```

Items of one group keep their order, so `index` is also the items sorted by key. `edges_by_node`
does the same for the edges of a graph, each listed at both its ends: a body's contacts, or a
vertex's edges.

There are four sorts, by what is known of the items:

| | for | equal items keep their order | memory |
|---|---|---|---|
| `insertion_sort` | items almost in order already, or few of them | yes | none |
| `quick_sort` | anything else, by any comparison | no | none |
| `radix_sort` | many items by a number, in linear time | yes | a copy of the items, given back |
| `radix_sort_in_place` | the same with no memory to spare | no | none |

```cpp
struct by_distance {
  const fp64 *distance;
  bool   before( uint32 a, uint32 b ) const { return distance[a] < distance[b]; } // to compare
  uint64 key( uint32 i ) const { return algo::radix_key( distance[i] ); }         // to sort by
};
algo::quick_sort( indices, count, by_distance{ distance } );
algo::radix_sort( indices, count, by_distance{ distance }, scratch );
```

`quick_sort` picks its pivots at random, so no usual order of the input makes it slow. The generator
is its last parameter; the default starts the same every time, so the result is the same on every
machine. `radix_key` turns a
float into a whole number that sorts the same way.

## Shapes

`styx::geometric::shape` is a convex shape placed in the world: a core in its own local space,
turned by a unit quaternion and moved to a position. The core is one of a fixed set of kinds,
each origin-centred with its axis along y, plus a rounding radius: the shape is the core grown by
a sphere of that radius, so a point with a radius is a sphere and a segment with one a capsule.

```cpp
enum shape_type { shape_point, shape_segment, shape_rectangle, shape_disc, shape_ellipse,
                  shape_box, shape_ellipsoid, shape_cylinder, shape_frustum, shape_hull };

struct shape {
  vec3       position; // where the core's origin, its centre of mass, is
  quat       rotation; // length 1
  shape_core core;     // type, radius and params
};

shape make_box( const vec3 &position, const quat &rotation, const vec3 &half_extents,
                fp64 radius = 0 );
// ... one generator function per kind (make_point, make_segment, ..., make_frustum),
// plus make_sphere( position, radius )

vec3 support( const shape &s, const vec3 &d );         // furthest point in direction d, world
vec3 support( const shape_core &core, const vec3 &d ); // the same in the core's own space
```

Shapes are plain structs, made with the generator functions, which take the natural sizes and
the middle of the shape along its axis as the position. Rectangles, discs and ellipses lie in
the xz-plane; segments, cylinders and frustums run along y. Each core's origin is its centre of
mass, so the position is where the centre of mass ends up. For the symmetric kinds that is the
middle; a frustum (a cone when one radius is 0) has its centre of mass below the middle when it
narrows upwards, and its generator moves the core onto it, rounding included, and the position
with it.

The support function returns the point of the shape furthest in a direction, the one input that
distance and collision algorithms such as GJK need from a shape. The direction need not have
length 1. A shape is 128 bytes, aligned to 32.

The volume comes from functions, not a stored field, so the shape doesn't grow for it:

```cpp
fp64 shape_volume( const shape &s );            // the volume the queries see, rounding included
fp64 shape_volume_unrounded( const shape &s );  // the core alone; 0 for a point, segment or flat core
// ... and the same for a shape_core
```

The rounded volume follows from Steiner's formula: a convex core with volume V, surface area A
and mean width w (its average width over all directions), grown by a radius r, has the volume
V + A r + 2π w r² + 4/3 π r³. The three measures don't depend on the radius, so the volume stays
right when the radius changes. They are closed forms for most kinds. The ellipse's perimeter and
the ellipsoid's surface area are elliptic integrals (Carlson's RG), computed when those shapes are
made and kept in their parameters. Hulls store their volume, area and mean width when they are
built.

A solid hull's mean width is an estimate from 32 directions, within about 2%, which moves a
rounded hull's volume by at most about 0.9% when the radius is as large as the hull. Making it
exact walks every edge, which would add 20 to 45% to a large hull's build, so it is a separate
call: `refine_mean_width( hull, scratch )`, or the same on a hull shape.

A body for a solver needs more than the volume: its centre of mass and its inertia tensor. Those
come per unit density, so the caller multiplies the volume and the tensor by its density:

```cpp
struct mass_properties {
  fp64 volume;  // shape_volume( core ), or the unrounded volume
  vec3 centre;  // the centre of mass in the core's frame
  mat3 inertia; // about centre, in the core's frame, per unit density
};
mass_properties shape_mass_properties( const shape &s, mem::arena_ref scratch );
mass_properties shape_mass_properties_unrounded( const shape &s, mem::arena_ref scratch );
// ... and the same for a shape_core
```

The tensor is in the core's frame; R I Rᵀ with the shape's rotation gives the world's. Most kinds
have closed forms. The shapes of revolution (sphere, capsule, cylinder, frustum, disc) revolve
their rounded half cross-section about the axis. The box and lozenge split into the core, slabs,
quarter cylinders and eighths of a ball. A hull is a fan of tetrahedra, and its rounding splits into
a prism on each face, a wedge of a cylinder on each edge and a sector of a ball at each corner.
The rounded ellipse and ellipsoid have no closed form. Their rounding layer, a tube round the
ellipse's rim or a shell over the ellipsoid, is integrated by Gauss-Legendre quadrature over the
rim or the surface, with the points doubled from 16 until two counts agree to 1e-10. That takes
about 1.5 µs for an ellipse and 18 µs for an ellipsoid of moderate proportions, and up to
milliseconds for ones 1000 times longer than they are thin. Ask once per body, when it is made.

Only hulls and the rounded ellipse and ellipsoid use the scratch, and give it back. The centre is
returned rather than assumed at the origin because rounding a lopsided hull moves its centre of
mass: the added layer's centre is the surface's centroid, not the volume's. `hull_rounded_copy(
base, radius, out, scratch )` makes a copy of a built hull for one rounding radius, its vertices
moved so the rounded body's centre is at its origin. Its returned centroid is where to place a shape
of it, covering the same body as the base placed at its own centroid. It costs about a third to
four fifths of a build on large hulls and almost nothing on small ones, and it shares the base's
faces, so the base must outlive it.

### Convex hulls

There are two hulls of a point set, both built with Quickhull in an arena. `make_convex_hull` gives
the full hull, exact, with its faces as vertex lists and planes, for general use. `make_hull_data`
gives the lean hull a shape keeps, simplified within a tolerance and with only what the shape
reads, and `make_hull` places a shape of it. The shape points to the hull data and never owns it,
so many shapes can share one hull.

Every build returns the hull with its centroid: the hull's vertices are moved onto its centre of
mass, so in its own frame the centroid is 0, and the returned centroid says where that centre was
among the input points. A shape placed there covers them. The hull itself holds no placement.

```cpp
struct hull_data_placed {
  const hull_data *hull;     // nullptr when count is 0
  vec3             centroid; // the centre of mass, in the input's space
};

convex_hull_placed make_convex_hull( const vec3 *points, usize count, mem::arena_ref out,
                                     mem::arena_ref scratch );

hull_data_placed make_hull_data( const vec3 *points, usize count, mem::arena_ref out,
                                 mem::arena_ref scratch,
                                 hull_interior interior = hull_interior_unknown,
                                 fp64 tolerance = hull_default_tolerance ); // 1e-3

shape make_hull( const vec3 &position, const quat &rotation, const hull_data *hull,
                 fp64 radius = 0 );

const hull_data_placed b = make_hull_data( points, count, arena, scratch );
shape s = make_hull( b.centroid, quat::identity(), b.hull );
```

Both also come with an options struct, `quickhull_options`. The same names return the hull and
its centroid; the names ending in `_reported` (`make_convex_hull_reported`,
`make_hull_data_reported`, returning `convex_hull_reported` and `hull_data_reported`) also
return a report of the build (the points it ran on after the filter of inside points, the hull's
vertex and face counts and its dimension, and on request its error: the largest distance of an
input point outside the hull, which costs about one more build; only the `_reported` names
measure it). The options hold the interior hint, the tolerance and the
thresholds the build used to choose by itself: below how many points the lean build runs on
plain arrays (`hull_plain_points`, 250), from how many the broad phase runs (`hull_broad_points`,
250) and the filter of inside points (`hull_filter_points`, by SIMD level), and when the filter's
regions stop splitting. The plain build is Quickhull without the bucketed face mesh and the
triangle merge, for the few points of shapes built at run time: it takes 0.41 to 0.61 of the
time on boxes, prisms, polyhedra and noisy ones of 6 to 64 points. The defaults give the same hulls, bit for bit, as
the functions without options.

A count budget, `vertex_limit` or `face_limit`, stops a solid's build before the step that
would pass it, and the report's `budget_reached` says it did. With a budget each step adds the
furthest point of all, as Jolt and Box3D do, so the hull is the closest of that size this greedy
order gives; it lies inside the input, and the measured error says by how much the input stands
out. With a tolerance as well, whichever is reached first ends the build.

`cover` makes a count budget hold the input instead, as PhysX's default covering hull does
(`hull_cover_crop`): a box round the input on its principal axes, cut by the exact hull's planes,
furthest-standing first, until the next cut would pass the budget. With
`measure_error` the report's overshoot says how far the hull stands out.

Each layout also has an overload taking `grid_hull_options`, the exact grid hull (Bullet's
idea): the input is snapped to a uniform grid of `resolution` cells (10,216 by default, at most
65,536) across its bounding box's longest side, points in one cell becoming one, and the exact
hull of the grid points is built with every sign test exact in fp64. Points nearly on a plane end up exactly on
it, so noisy input gives flat faces and no slivers. Its vertices are grid points: the hull and
the input stand within half a cell's diagonal of each other (the report's error and overshoot
with `measure_error`), and `build_points` counts the distinct grid points. From
`filter_points` grid points (2,000 by default, `QH_GRID_FILTER_POINTS`) Quickhull's filter of
inside points runs on them first; the hull is the same.

A third overload takes `support_sample_options`, support sampling (Bullet's btShapeHull): the
hull of the input's support points along a fixed set of directions, built by Quickhull with the
nested `quickhull` options. The directions are the integer vectors on the surface of a cube of
half side `steps`, 24 steps² + 2 of them (98 at the default of 2), the axes and diagonals among
them. The hull has at most that many vertices, all input points, so it lies inside the input;
the report's error, with `measure_error`, is against the whole input, and `build_points` counts
the distinct support points.

`coplanar_list`, off by default, is Jolt's coplanar list: a point near a face's plane but beyond
its edges waits until the rest are added, and is then dropped if the hull has come within the
tolerance of it. The lean build's own test already covers that case, so the hull hardly changes;
the option is kept for comparison.

`merge_angle`, off by default, merges neighbouring faces of the polygon hull whose
normals are within that angle, as PhysX does after its build, while the merged face stays within
`merge_distance` of flat and convex. The vertices and the error are unchanged; round hulls get
about half the faces for 1.4 to 2.6 times the build, noisy boxes far fewer for a few percent.

`hull_thin_faces` is Box3D's thin-face check, run on a finished hull rather than in the build:
it counts the faces narrower than a width (relative to half the diagonal) and gives the
narrowest, for 1 to 5% of a build's time. Box3D fails the build at 0.001 of the extent; styx's
tolerance pruning keeps faces wide, so a thin face points at thin or degenerate input, which is
worth checking on assets before they are used.

```cpp
convex_hull_placed   make_convex_hull( const vec3 *points, usize count, mem::arena_ref out,
                                       mem::arena_ref scratch, const quickhull_options &options );
hull_data_placed     make_hull_data( const vec3 *points, usize count, mem::arena_ref out,
                                     mem::arena_ref scratch, const quickhull_options &options );

convex_hull_reported make_convex_hull_reported( const vec3 *points, usize count,
                                                mem::arena_ref out, mem::arena_ref scratch,
                                                const quickhull_options &options = quickhull_options() );
hull_data_reported   make_hull_data_reported( const vec3 *points, usize count,
                                              mem::arena_ref out, mem::arena_ref scratch,
                                              const quickhull_options &options = quickhull_options() );
```

The grid and sampling overloads below come in both names too.

A third layout, the polygon hull, is being evaluated against the lean one (its own shape type,
`shape_polygon_hull`). It is the lean hull's build, the same vertices and faces, stored as each
face's corner list and plane with no adjacency, so its support always scans the vertices and its
manifold face is read straight from its list. Its face normals are stored as the vertices are, in
separate x, y and z arrays, so the manifold finds the face facing a direction with the same SIMD
scan the support uses. `make_hull` places a shape of it too.

```cpp
polygon_hull_placed   make_polygon_hull( const vec3 *points, usize count, mem::arena_ref out,
                                         mem::arena_ref scratch,
                                         const quickhull_options &options = quickhull_options() );
polygon_hull_reported make_polygon_hull_reported( ... );
```

Either layout can be stored in float: `convert_hull_dataf` and `convert_polygon_hullf` convert a
finished hull, rounding its vertices, normals and plane offsets to fp32 and copying the rest, so
the hull's arrays take about half the memory. `make_hull` places a shape of a float hull too (its
own shape types, `shape_hullf` and `shape_polygon_hullf`), and it mixes freely with every other
kind. A float hull answers as a double hull holding the widened values would, within rounding: every
query computes in fp64, widening each value as it reads it, except the scans of its vertices and
face normals, which find their candidates in fp32 and decide them in fp64 (a margin from the
hull's largest coordinate makes the answer the same). It is not bit for bit the same: its support
climbs from fewer vertices than a double hull's at some levels (256 at avx and up, 64 at v2,
where its widening scan costs more), and the climb may then pick another of tied vertices. From 320 vertices at avx and up (112 at v1
and v2, 40 in the scalar build), where it gains on average in contact queries, such a scan takes
down to a third of the widening scan's time, less than a double hull's; below that the scan
widens. At avx and up a solid hull climbs from that size on, so there the filter serves polygon
hulls, flat hulls and face searches. The climb always widens, at up to 20% more than a double
hull (explorations/float_shapes, explorations/mixed_precision, explorations/hull_climb).

```cpp
const hull_dataf    *convert_hull_dataf( const hull_data &hull, mem::arena_ref out );
const polygon_hullf *convert_polygon_hullf( const polygon_hull &hull, mem::arena_ref out );
const hull_data     *convert_hull_data( const hull_dataf &hull, mem::arena_ref out );
const polygon_hull  *convert_polygon_hull( const polygon_hullf &hull, mem::arena_ref out );
```

The float hull is placed at the double build's centroid; the conversion keeps it. The last two
go the other way: the vertices widen exactly, the normals are normalized again in fp64 and the
polygon hull's planes recomputed through its corners, the rest copied. The double hull's supports
are the float hull's; queries that read the normals can differ by their fp32 rounding.

Float hulls of fp32 points are one call. The points are widened to fp64 in scratch, the double
build runs there up to its shared form with the options given, and the float layout is written
from the form into `out`; no double hull is written. The hull is the one the converter makes of
the double build's, bit for bit, and the centroid stays fp64, since it places the shape. Each layout has both names and every options family:

```cpp
hull_dataf_placed      make_hull_dataf( const vec3f *points, usize count, mem::arena_ref out,
                                        mem::arena_ref scratch,
                                        hull_interior interior = hull_interior_unknown,
                                        fp64 tolerance = hull_default_tolerance );
hull_dataf_reported    make_hull_dataf_reported( const vec3f *points, usize count,
                                                 mem::arena_ref out, mem::arena_ref scratch,
                                                 const quickhull_options &options = quickhull_options() );
polygon_hullf_placed   make_polygon_hullf( const vec3f *points, ... );
polygon_hullf_reported make_polygon_hullf_reported( const vec3f *points, ... );
```

The tolerance scales with the points' coordinates. Points within it of the hull are left out,
and neighbouring triangles in one plane merge into one polygon, so a box's corners, with any
number of points inside or on its faces, give eight vertices and six square faces. Points that
span no volume give a flat polygon, a segment or a point instead of a failure.

Both hulls hold the vertices as separate x, y and z arrays, which the support function compares four
at a time, each face's normal, and each vertex's neighbours along the edges. The full hull adds each
face's vertex list and plane. The lean hull instead keeps each vertex's neighbours in turn round it
and each face's first edge, so that a face is walked along the edges when the contact manifold or
the debug mesh needs its corners, plus a start table for the support function. The vertices are
moved onto the hull's centre of mass, and the centroid the build returns says where that was among
the input points: a shape placed there covers them, to within the lean hull's tolerance. The result is bit-identical
across the levels of one FMA family.

The lean hull is simplified within a tolerance: `tolerance` (1e-3 by default) times half the
points' bounding box diagonal; 0 turns it off. While Quickhull grows the hull, a point less than
that outside it so far counts as inside and is never added; the hull only grows, so such a point
stays within the tolerance of the final hull. The rest is the full hull's: the exact hull of the
points kept, coplanar triangles merged. So the lean hull lies inside the full one, by at most the
tolerance, its vertices are input points, its faces are flat to rounding and a support climb over
its edges is exact. Most points of a dense or noisy surface are never added, so it is smaller than
the full hull, and builds about as fast up to 1,000 points and faster on dense input (1.8 times on
5,000 points on a sphere, 6 times on 5,000 points on a prism). A flat side with a little noise
(scanned, remeshed, meshed in float) keeps the triangles between its kept points rather than
becoming one face; explorations/hull_repair keeps the attempts to merge such sides within the
tolerance, which cost more than they saved.

For n points, `out` gets at most 164 · n + 352 bytes for the full hull and 132 · n + 352 for the
lean one, reached when every point ends up on the hull. `scratch` has no bound as tight, since it
grows with the faces Quickhull keeps alive on the way (dead faces' slots are reused). Measured, it
needs about 25 KB at least, then about 490 bytes per point when every point ends up on the hull and
50 bytes per point when most lie inside. A growing arena is the safe choice for it.

### Debug meshes

`make_debug_mesh` turns a shape's core into a triangle mesh for drawing, in the core's own space
(draw it with the placed shape's position and rotation). Positions and normals are float, the
mesh goes to one arena and the work memory to another; passing the same arena for both fails
through `STYX_MEM_FAIL`, and all the work memory is given back before it returns.

```cpp
struct debug_mesh {
  col::slice<vec3f>  positions;
  col::slice<vec3f>  normals; // length 1, one per position
  col::slice<uint32> indices; // three per triangle, counter-clockwise seen from outside
};

debug_mesh make_debug_mesh( const shape_core &core, fp64 max_error, mem::arena_ref out,
                            mem::arena_ref scratch, uint32 max_triangles = 1 << 16 );
```

The mesh comes from the support function alone. The vertices of a sphere mesh are directions,
each maps to the shape's furthest point in it, and the sphere's triangles are kept. Points that
land on the same spot are merged, which collapses a box's corner regions onto its faces, and
triangles that collapse are dropped. Smooth parts get the sampling direction as their normal.
At sharp points (edges, corners, flat faces, rims) a triangle's corner gets the mean of the
normals of the triangles there within 30 degrees of its own, weighted by their angles: a box's
faces keep their own normals, and the side of a cylinder or cone, whose points all lie on its
two sharp rims, is shaded smooth round the axis.

The sphere is refined evenly until every edge is within the error of the shape. Most kinds start
from an octahedron. Segments, discs, ellipses, cylinders and frustums use a latitude and
longitude grid round their axis instead: on a sphere whose rings don't line up, every direction above a flat
face lands on its curved rim and the triangles there would overlap. On the grid the rim's
resolution is the number of azimuths, and an unrounded cap comes out as one fan. The mesh is
bit-identical across the levels of one FMA family.

With T the triangle budget (at least 128), `out` gets at most 84 · T + 256 bytes, about 28
bytes per triangle in practice. `scratch` needs about 22 KB at least, then up to about 165
bytes per triangle of T when the error drives refinement to the budget.

### Scene files

A scene file is a scene as text, for looking at a simulation's setup in a renderer: its shapes
with a colour each, marks drawn over them (dots, lines and arrows, such as a manifold's points
and normal), contacts for the renderer to find, and optionally a camera and a sun, in frames.
The simulation builds a `scene_file` and writes it, the renderer reads it at run time, so a new
setup needs no rebuild of the renderer. Both directions are in styx so the format is defined in
one place. The library does no file I/O: the text is built in an arena and read from a slice.

```cpp
scene_file f; // frame 0 exists from the start
uint32 add_object( scene_file &f, const shape &body, const vec3 &colour = vec3( 0.7, 0.7, 0.7 ),
                   bool casts_shadow = true, scene_style style = scene_solid );
                   // the object's index in its frame; style: scene_solid, scene_see_through,
                   // scene_outline_only
void add_dot( scene_file &f, const vec3 &at, ... );           // colour, radius in pixels
void add_line( scene_file &f, const vec3 &from, const vec3 &to, ... );   // colour, width
void add_arrow( scene_file &f, const vec3 &from, const vec3 &to, ... );  // colour, width, head
void add_contact( scene_file &f, uint32 a, uint32 b ); // objects of the frame, for the reader
void add_manifold( scene_file &f, const manifold_res &m, fp64 normal_length = 0.35, ... );
void set_camera( scene_file &f, const vec3 &eye, const vec3 &target, fp64 fov_degrees = 40 );
void set_frame_camera( scene_file &f, const vec3 &eye, const vec3 &target, fp64 fov_degrees = 40 );
void set_sun( scene_file &f, fp64 azimuth, fp64 elevation ); // degrees, 0 behind the camera
void next_frame( scene_file &f );
void set_title( scene_file &f, col::str_slice title ); // the last frame's, for a label

col::str write_scene_file( const scene_file &f, mem::arena_ref a, mem::arena_ref scratch );
scene_file_read_res read_scene_file( col::str_slice text, mem::arena_ref scratch );
                                    // { file, error (null when it read), line }
scene_frame_items frame_items( const scene_file &f, uint32 frame ); // the frame's slices
```

The format is a line per item, its fields separated by spaces; blank lines and lines starting
with `#` are skipped, and the first line is `styx-scene 1`, the format's version. Numbers are
written as the shortest text that reads back exactly, so a scene reads back as it was written.
Optional fields follow the required ones, a word and its numbers each, in any order; left out,
they take their defaults.

```
styx-scene 1
camera eye 0 3.4 7 target 0 0.2 -0.4 fov 40
sun -70 40
frame
title the library's manifold
box 0 -0.25 -1  0 0 0 1  0  7 0.25 4  colour 0.3 0.28 0.25 noshadow
point -3.2 0.5 0.6  0 0 0 1  0.5  colour 0.8 0.18 0.12
hull_data 0  4  0 0 0  1 0 0  0 1 0  0 0 1
hull 2 0.5 0  0 0 0 1  0  0  colour 0.6 0.25 0.7
dot -3.2 0 0.6 colour 1 0.85 0.05 radius 5
arrow -3.2 0 0.6 -3.2 0.35 0.6 colour 0.95 0.95 0.95 width 2 head 12
contact 1 0
```

A shape's line is its kind, then its position, rotation (a quaternion, x y z w), radius and the
core's sizes (`shape_params`), so the sizes are the core's and not the `make_*` call's: a sphere
is a `point` with a radius, and a frustum's sizes are its core's bottom and top. `scene_file.h`
lists every kind's sizes.

A hull's vertices take about 60 bytes each as text, so a hull is written once however many
objects and frames use it: a `hull_data` (or `polygon_hull_data`) line gives its vertices under
an id, and a `hull` shape's only size is that id. The writer numbers the hulls in the order the
objects first use them and writes them all before the first frame; the reader rebuilds each
once, with no simplification, which gives the same hull, and the shapes naming it share it.

A `frame` line starts a frame; items before the first one are in frame 0. A `title` line gives
the frame a title, the rest of the line, for a renderer to label the frame with. A `camera`
line before the first frame line is every frame's; after a frame line it is that frame's alone,
for a close-up in a sheet of frames. A shape's `see_through` or `outline_only` asks the renderer
to draw it faint or as its outline only, so a ground can stay in a picture of the contacts
under the shapes on it. A renderer may draw a
sequence as separate pictures or tile them. Binary versions can come later if text proves too
slow or large.

### Distance and intersection

`distance` and `gjk_intersect` work on any two shapes, of any kinds, through their support
functions, with GJK and the signed-volume method of Montanari, Petrinic and Barbieri (2017) for the
point of the simplex closest to the origin. The default intersection test, `intersect`, starts with
MPR instead (see MPR below).

```cpp
enum gjk_status : uint32 { gjk_separated, gjk_shallow, gjk_deep };

struct distance_res {
  gjk_status status;
  bool       converged;  // false: stopped at the iteration limit
  uint32     iterations;
  fp64       distance;   // radii included; minus the depth when shallow
  vec3       point_a;    // the closest points on the shapes' surfaces
  vec3       point_b;
  vec3       normal;     // from B towards A: point_a - point_b == normal * distance
};

distance_res distance( const shape &a, const shape &b, const vec3 &direction = vec3( 0, 0, 0 ) );
bool         gjk_intersect( const shape &a, const shape &b, const vec3 &direction = vec3( 0, 0, 0 ) );
```

GJK runs on the cores and adds the radii afterwards, which is exact. Rounded shapes therefore
converge as fast as their cores, and when only the radii overlap the result is still a full
answer: the status is shallow, the distance is minus the depth, and the points and normal hold.
When the cores themselves touch or overlap the status is deep, and the depth needs EPA (see
Contact below). `gjk_intersect` stops as soon as it finds a direction that separates the shapes. The
optional direction is a guess of the normal, such as last frame's.

```cpp
fp64 distance_along( const shape &a, const shape &b, const vec3 &direction );
```

`distance_along` gives how far apart the shapes are along one direction of length 1, from B towards
A, for the price of two support points. The true distance is never less, so a pair that is far
enough apart along any direction needs no GJK. The line between the two positions is a good first
guess; the normal of an earlier query is a better one.

Polyhedra and capsules come out within a few ulps of the exact distance. On curved shapes the
last support points cluster, and rounding can stop GJK before its 1e-12 relative tolerance; the
distance is then still an upper bound, and was within 1e-8 of itself in the tests. Swapping the
shapes gives the same bits, and every level of one FMA family gives the same result.

### Contact

The contact queries answer what a physics step needs: whether two shapes overlap, how deep, the
normal and the points. `contact` is the default; `gjk_epa_contact` is for when the distance of
shapes that are apart matters too (speculative contacts, time of impact).

```cpp
enum contact_status : uint32 { contact_separated, contact_shallow, contact_deep };

struct contact_res {
  contact_status status;
  bool           converged;      // false: GJK or EPA stopped before its tolerance
  bool           chosen_normal;  // deep cores with no volume between them: the normal was chosen
  uint32         mpr_iterations; // contact only
  uint32         gjk_iterations;
  uint32         epa_iterations;
  fp64           distance;       // radii and margin included; minus the depth when they overlap
  vec3           point_a;        // A's surface point: the closest, or the deepest inside B
  vec3           point_b;
  vec3           normal;         // from B towards A: point_a - point_b == normal * distance
                                 // (all 0 when contact finds the shapes apart)
};

contact_res contact( const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin = 0.01,
                     const vec3 &direction = vec3( 0, 0, 0 ) );
contact_res gjk_epa_contact( const shape &a, const shape &b, mem::arena_ref scratch,
                             fp64 margin = 0.01, const vec3 &direction = vec3( 0, 0, 0 ) );
```

`contact` starts with MPR on the cores. Each time MPR finds the origin outside the cores, it is
through a support point, and when that point lies further below than the two radii the shapes are
apart and the query ends there: such a result has status separated and nothing else (distance,
points and normal are 0). When MPR finds the origin inside the cores, its tetrahedron is all EPA
needs to start. When the cores are apart but maybe within the radii, or MPR can't decide (flat
cores, coinciding centres), GJK starts from MPR's support points, first only asking whether the
shapes intersect and then, if they do, measuring the cores' distance for the shallow depth. On the
thesis's benchmark shapes (`explorations/collision`, hybrid.cpp) it takes about 50 ns for pairs
that are apart against `gjk_epa_contact`'s 900, is 25% faster for resting shallow contacts, and
within 2% for deep ones, where EPA takes nearly all the time. For shapes that overlap the results
are `gjk_epa_contact`'s, within EPA's tolerance.

`gjk_epa_contact` runs GJK for the cores' distance first: the radii are added exactly, so separated
and shallow contacts are what `distance` returns. Only when the cores overlap does EPA (the
expanding polytope algorithm) find the depth. It starts from GJK's last simplex, grows a polytope of
support points in the scratch arena (about 60 KB, sized at once for its iteration limit, given back
before it returns) on the face mesh Quickhull uses, and pushes the face closest to the origin out
until the support point in its normal is no further out.

The margin keeps most contacts away from EPA. A box, cylinder or frustum whose radius is below the
margin is seen as its core moved in by the difference, plus that much radius: the same shape with
edges and corners rounded by the margin, so the cores only overlap once the shapes are more than
the margin deep. The stored shapes don't change, and 0 turns it off. Shapes without volume can't
move in, and ellipsoids and hulls are used as they are.

On boxes and hulls EPA ends on a face of A - B and its depth matches the separating axis test to
rounding. On curved cores it converges slowly, one support point per step: it stops within 1e-9
of the depth (relative), or at 128 iterations with `converged` false, which happened to about 1 in
400 deep pairs of curved shapes in the tests. With a float hull in the pair its bound checks allow
half of fp32's spacing at each float hull's largest coordinate, by which the stored faces may be
bent, while it still converges at fp64's tolerance. When rounding breaks the polytope near the end, EPA
keeps the last face that was right. Cores that overlap with no volume between them (crossing
segments, discs in one plane, spheres with one centre) need no move at all, so the depth is the
radii, along the direction given or a chosen one. Every level of one FMA family gives the same
bits.

### Contact manifolds

A resting box needs more than one point to stay flat. `manifold` grows `contact`'s one point into up
to four that hold the shapes together, from the same normal.

```cpp
constexpr uint32 manifold_point_room = 7; // the most points a manifold holds

struct manifold_point {
  vec3 point_a;  // on A's surface
  vec3 point_b;  // on B's surface
  fp64 distance; // along the normal; minus the depth where they overlap
};

struct manifold_res {
  contact_res    contact; // the contact it grew from
  vec3           normal;  // from B towards A: contact.normal, or the snapped face normal
  uint32         count;   // 0 when the shapes are apart, else 1 to manifold_point_room
  manifold_point points[manifold_point_room];
  vec3           found_offset; // A's position and rotation in B's space when the points were
  quat           found_turn;   // found, for the history
  uint32         still_frames; // frames in a row the pose shortcut reused them; 0: found now
};

struct manifold_history { // last frame's points, each in its own shape's space
  uint32 count = 0;
  vec3   point_a[manifold_point_room], point_b[manifold_point_room];
  vec3   normal_b;                 // the normal in B's space
  vec3   found_offset;             // the pose the points were found at
  quat   found_turn;
  uint32 still_frames = 0;
};
manifold_history manifold_history_of( const manifold_res &m, const shape &a, const shape &b );

struct manifold_options {
  fp64 snap_angle           = 0;    // radians; 0: the contact's normal
  fp64 reference_hysteresis = 0.02; // B's face is the reference only when closer by this (cosines)
  bool face_cut             = true; // face against face: cut at the margin
  fp64   still_move         = 0.02;   // the pose shortcut: times the margin; 0 turns it off
  fp64   still_angle        = 0.0017; // radians (0.1 degrees)
  uint32 still_limit        = 0;      // reused frames in a row before a new query; 0: no limit
  bool   warm_query         = true;   // with a history: GJK from last frame's normal, not MPR
  manifold_far_pick far_pick = far_pick_distance; // the reduction's second pick, or weighted by
                                                  // depth as Jolt or Box3D do
  bool   interval_clip      = false;  // Bepu's interval clipping instead of plane by plane
  bool   clip_stop          = false;  // Box3D: no more clips below 3 corners
  fp64   pick_keep          = 0.95;   // with a history: Box3D's hysteresis on each pick; 0: off
  fp64   warm_reach         = 0.5;    // old points match points within this of the margin
};

manifold_res manifold( const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin = 0.01,
                       const vec3 &direction = vec3( 0, 0, 0 ),
                       const manifold_history &history = manifold_history(),
                       const manifold_options &options = manifold_options() );
```

Each core gives the feature that faces the other along the normal: a box face, a cap, a hull face, a
rectangle, a disc or an ellipse when it lies flat, an edge for a segment, a cylinder's or a
frustum's side or a rectangle seen edge on, and a point for the rest. Caps, discs and ellipses are
polygons of eight vertices, the first at the deepest point. When either feature is a point the
manifold is the contact's point. Otherwise the polygon whose normal is closest to the normal is the
reference, A's unless B's is clearly closer, so equal faces don't swap from frame to frame; the
other feature is clipped to the prism the reference sweeps along the normal (Sutherland-Hodgman),
and each clipped point is paired with the reference's point along the normal. Face against face,
within about 11.5 degrees, the clipped polygon is also cut where it leaves the margin, so a tilted
face keeps the part of it within the margin. Points more than the margin apart are dropped, and
more than four are reduced to the deepest, the one furthest from it, the one making the largest
triangle with them, and the one furthest outside it. If the clipped points miss the contact's depth
(a curved cap between its vertices), the contact's point takes the shallowest one's place.

The points sit on the shapes the margin makes, so on a box with a radius below the margin they are
the margin in from the corners. Each pair has point_a - point_b == normal * distance, except for two
edges side by side (capsules), where the points are the edges' closest and may also differ across
the normal, by at most the margin.

explorations/manifold_face measures the cut: tilted prisms went from 44% to 100% of the poses held
up where they stand. A scanned box (a box with a little noise on its sides) lying on a side rests on
one of the triangles its side keeps, about a third of its true contact area, and is held up about a
third of the time where it should be nearly always.

With the snap angle above 0, a reference face within that angle of the normal gives its own normal,
exact for a resting box. In the tests the points stay put under small tilts and turns of a resting
box, and the deepest point matches the contact's depth within 1e-8.

It costs about 90 to 300 ns more than `contact`: 570 against 420 ns for a box resting on a box (four
points), 1,360 against 1,060 for a cylinder on its cap, 390 against 300 for a capsule lying on a box
(clang at v3, the fastest of five passes).

The options are there to be measured against each other, with the cap manifold's below; the ones
that don't pay will be removed.

### The cap manifold

`cap_manifold` gives the same result from each core's cap instead of one feature each: the core's
part within a slab under its support plane, as deep as the margin less the cores' distance. The two
caps' outlines are intersected on the contact plane, the region is cut where the gap between the
caps' surfaces exceeds the margin, and the candidates (the region's corners, the caps' points in it
and the crossings of their edges) are reduced to four as above, with up to three more that carry the
weight (below). No face is picked and neither shape
is the reference, so a contact spread over several faces of a hull, such as a round hull lying flat
or a box side with noise on it, keeps all of it. Points and spheres have no cap; with one of them
the result is `manifold`'s.

A cap of a hull of many corners costs several times a face, and most of the time the face alone
would do. So a hull gives its face along the contact normal in place of its cap, unless the face is
rough: another corner lies nearer the face's plane than `rough_limit` of the hull's mean width, and
within the manifold's reach. Each of the two shapes is decided on its own, from `face_gap`, which
the hull builders store per face. Pieces of a split face and hulls without `face_gap` always give
the cap. A higher limit gives more caps, slower and safer; 0 always gives the cap. A box needs no
such data: it gives its face where that lies within about 11.5 degrees of the normal, and its cap
where it rests on an edge or a corner.

Four points chosen to span much can miss those that carry. On an uneven side they may hang in the
air, and the shape then rocks from corner to corner and creeps. So the cap manifold also finds the
three points the shape would rest on if pressed straight down. When the four alone would let it sink
further than that, by more than `carry_sink` of how far the points reach, it adds the ones needed to
hold it, at most three.

How many points come out is yours to set. `point_limit` says it per call: 4 gives the four alone,
and each one above it lets one more in. `manifold_point_room` in `manifold.h` is the room in the
result and the history: set it to 4 and both get smaller, with nothing past the four. A solver that
sizes its arrays by it follows along. The face manifold never gives more than four.

```cpp
struct cap_manifold_options {
  bool                 prune_planes  = true; // clip only by the plane pairs that can cut
  bool                 ring_outlines = true; // outlines from the caps' rings where they are in order
  bool                 interval_outlines = false; // outlines intersected by Bepu's intervals
  cap_candidates       candidates    = cap_candidates_region;
  fp64                 warm_reach    = 0.5;  // old points match candidates within this of the margin
  fp64                 warm_keep     = 0.9;  // the seeded choice kept at this share of the area
  fp64                 still_move    = 0.02; // the pose shortcut, as manifold_options'
  fp64                 still_angle   = 0.0017;
  uint32               still_limit   = 0;
  bool                 warm_query    = true; // as manifold_options'
  manifold_far_pick    far_pick      = far_pick_distance; // as manifold_options'
  bool                 clip_stop     = false; // Box3D: no more clips below 3 corners
  fp64                 pick_keep     = 0;     // above 0: Box3D's hysteresis on each pick instead
                                              // of the warm choice
  fp64                 rough_limit   = 0.005; // a face with a corner nearer its plane than this
                                              // share of the hull's size gives the cap; 0: all do
  fp64                 touch_tilt    = 0.003; // points that would touch after a tilt this large
                                              // (radians) are chosen before the others
  uint32               point_limit   = manifold_point_room; // the most points to give, from 4
  fp64                 carry_sink    = 0.0001; // how much further the four may let it sink before
                                              // the carrying points are added; below 0: never
  cap_manifold_counts *counts        = nullptr; // sums of the caps' sizes, for measuring
};

manifold_res cap_manifold( const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin = 0.01,
                           const vec3 &direction = vec3( 0, 0, 0 ),
                           const manifold_history &history = manifold_history(),
                           const cap_manifold_options &options = cap_manifold_options() );
```

The history makes the points stable from frame to frame: the caller keeps last frame's result as a
history, and each old point seeds the reduction with the nearest candidate within half the margin
of it in either shape's space, kept when the seeded choice has at least 0.9 of the area of the
choice without it. A point fixed on A stays put in A's space while it slides over B, and the other
way round.

Its points lie within the margin up to 1e-7 of the size, its depths are exact from the caps'
planes, and it costs 1.1 to 1.9 times `manifold` on the cores and 2 to 4 times on hulls
(explorations/manifold_cap). With a history the seeded choice can leave out the deepest point.
The options are measured against each other in the manifold matrix and will be pruned.

### The pose shortcut

Both manifolds take last frame's result as a history, made by `manifold_history_of` from it and
the shapes as they were. While A has moved less than that times the
margin and turned less than the still angle in B's space since the points were found, no query
runs: the old points are put back in world space, each A point moved onto the old normal through
its B point, so the depths follow the shapes. The pose is compared with where the points were
found, not with the frame before, so a slow creep still ends in a new query. A point is dropped
only when more than the margin plus that move apart, since the cap keeps points at the margin's
edge.

At 0.2 mm and 0.1 degrees the cap at rest costs a 25th of a full one (explorations/manifold_cap,
"The pose shortcut"), with the points still within 2e-5 of the surfaces; while wobbling they are
up to 0.5 mm off, the price of not looking, and when a query does run they jump further. It is
on by default at those values; still move 0 turns it off.

The result and the history count the frames in a row the points have been reused (0 when found
anew). With the still limit above 0, the frame after that many reuses is found anew whatever the
pose; a caller can also read the count and decide, say to refresh every n-th frame or when
something else about the pair changed.

When the shortcut doesn't hold, the warm query starts the contact query from last frame's normal:
GJK, then EPA when deep, as `gjk_epa_contact`, instead of `contact`'s MPR from the shapes'
centres; the old normal then also replaces the direction argument. Sliding and wobbling it saves
60 to 300 ns a manifold with the same points. On the frame a pair comes apart it loses MPR's early
exit and finds the full distance instead: about the same cost for most shapes, up to 200 ns more
for a curved side lying down, and 40 to 300 ns more when the pair jumped far apart. That result
has no points, so the next frame's history is empty and the query is `contact` again. It is on by
default; without a history nothing changes.

### MPR

Minkowski portal refinement (Snethen's XenoCollide) is the other way to the same questions: it
casts a ray in A - B from the difference of the shapes' positions towards the origin and refines a
triangle of support points the ray crosses. It needs no memory and works on the whole shapes,
radii included.

```cpp
struct penetration_res {
  bool   intersect;
  bool   converged;
  uint32 iterations;
  fp64   distance;   // minus the depth along the normal; 0 when apart
  vec3   point_a;    // where the ray meets the boundary, on each shape
  vec3   point_b;
  vec3   normal;     // from B towards A
};

bool            mpr_intersect( const shape &a, const shape &b );
penetration_res mpr_penetration( const shape &a, const shape &b );
```

`mpr_intersect` gives the same answers as `gjk_intersect` and is 1.2 to 2.6 times faster on the
thesis's benchmark shapes (`explorations/collision`). The default test, `intersect`, is MPR on the
cores instead, with the radii added in one comparison and GJK deciding the pairs within reach of the
radii. Which is faster depends on the radii. With no or small radii `mpr_intersect` is about 6 ns
faster when the shapes are apart and up to 16% faster where many pairs come within the radii (156
against 181 ns on the thesis's shapes). With large radii (0.15 to 0.4 on cores about 0.5 across)
`intersect` is about twice as fast for shapes mostly apart (58 against 114 ns) and up to three times
near contact (66 against 200). For overlapping shapes with large radii `gjk_intersect` is faster
than both, since it stops as soon as the cores come within the radii.

```cpp
bool intersect( const shape &a, const shape &b );
```

`mpr_penetration` costs 5 to 20 times less than `gjk_epa_contact`, but its depth is measured along
the portal the ray meets, not the least one: 1 to 24% deeper on that benchmark, worst when the
centres coincide. The points are on their shapes and agree with the normal and distance along the
normal only. When A - B has no volume (flat cores without radius), MPR can't cast its ray and GJK
answers instead.

## Physics

`styx::physics` is a world of rigid bodies and joints that fall, collide, stack, swing and come to
rest. More is on its way, and the types may still change.

```cpp
using namespace styx;

// room for bodies and joints, and three arenas of their own for the contacts
physics::world w = physics::make_world( 1000, 100, arena, contacts_a, contacts_b, resting );
geometric::shape ground =
  geometric::make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 50, 1, 50 ) );
geometric::shape ball = geometric::make_sphere( vec3( 0, 3, 0 ), 0.5 );

physics::body_id  a = physics::add_body( w, ground, 0, scratch );    // no density: static
physics::body_id  b = physics::add_body( w, ball, 700, scratch );    // kg/m^3
physics::joint_id j = physics::add_ball( w, a, b, vec3( 0, 5, 0 ) ); // held at a world point

physics::find_body( w, b )->velocity = vec3( 1, 0, 0 );
physics::remove_body( w, b );                      // and its joints
bool gone = physics::find_body( w, b ) == nullptr; // true, also when a new body takes its place
```

A body and a joint are plain structs with public fields, and `bodies` and `joints` are plain arrays.
A body keeps its place for as long as it lives. An id is that place and a generation, which goes up
each time the place is freed, so an old id finds nothing instead of someone else's body. In a loop
over all of them, skip those whose `used` is false.

To remove many bodies, such as a part of the world that is left behind, give them all to
`remove_bodies`. It goes through the world's joints and contacts once instead of once per body:

```cpp
physics::remove_bodies( w, ids, count, scratch );
```

The mass and the inertia come from the shape and the density. Besides `add_ball` there are
`add_spring` and `add_hinge`, whose limits are fields of the joint. Two joined bodies don't collide,
and neither do bodies of the same `group`.

Joints turn freely unless they get friction, the most torque they hold against turning with:

```cpp
physics::find_joint( w, j )->friction = 2; // N m
```

It holds up a load that is lighter and brakes a heavier one. Without it a limp figure's joints keep
swinging, and it never comes to rest.

On a hinge it can drive instead of hold. Give it a speed, and the hinge is a motor with the friction
as the most torque it has, such as a wheel's:

```cpp
physics::joint &m = *physics::find_joint( w, axle );
m.friction        = 500; // N m
m.motor_speed     = 12;  // rad/s, B against A about the hinge's axis
```

It can also turn to a target and hold it there, a hinge to an angle and a ball joint to a pose. It
slows down on its way, so that a door shuts softly and an arm stops where it should, as long as its
torque is enough for what it carries:

```cpp
physics::joint &e = *physics::find_joint( w, elbow ); // a hinge
e.friction        = 40;  // N m
e.target_time     = 0.1; // s, in which it closes about two thirds of what is left
e.target_angle    = 1.2; // radians, from how it stood when made

physics::joint &h = *physics::find_joint( w, shoulder ); // a ball joint
h.friction        = 80;
h.target_time     = 0.1;
h.target_pose     = quat::rotation_z( 0.8 ); // the arm's rotation in the chest's frame
```

A ball joint can also be held to the reach of a neck, a shoulder or a hip. Give it the axis along the
limb and the middle of the cone that the axis is to stay in, then set how far it may tilt from there
and how far it may twist about itself:

```cpp
const physics::joint_id neck = physics::add_ball( w, chest, head, point, up, up );
physics::joint         &n    = *physics::find_joint( w, neck );
n.tilt_limit                 = true;
n.most_tilt                  = 0.9; // radians, any way
n.limit                      = true;
n.lower                      = -1.2; // the twist, from how it stood when made
n.upper                      = 1.2;
```

`tilt_angle` and `twist_angle` tell how it stands.

`step` moves the world, and everything that touched in it can be read afterwards:

```cpp
physics::step_options o; // 22 substeps, resting bodies fall asleep

for( uint32 frame = 0; frame < 60; ++frame ) {
  physics::step( w, nullptr, 1.0 / 60, o, scratch ); // nullptr: see the solvers

  for( uint32 i = 0; i < w.contacts.count; ++i ) {
    const physics::contact_pair &c = w.contacts.items[i]; // slots c.a and c.b, the manifold c.m
    if( c.from == physics::no_contact ) {                 // these two didn't touch last time
      fp64 push = 0;                                      // N s, bounces included
      for( uint32 k = 0; k < c.m.count; ++k ) {
        push += c.impulse.given[k];
      }
      // a sound, damage
    }
  }
}
```

There are no callbacks. A joint's `impulse` holds what it gave over the step in the same way, for
joints that should break.

**Sleep.** Bodies that touch or are joined, and have all been slow for half a second, fall asleep
together. A step doesn't look at them again, so 100,000 sleeping bodies cost about a microsecond.
Only joints between them still take time, about 0.5 ms for 60,000. While bodies sleep, their contacts
are in `w.resting` and not in `w.contacts`. They wake when something hits them, or when a
body or joint that held them is removed.

One body that moves keeps only those near it awake, not a whole heap or row of dominoes: a body that
has been slow for a second sleeps once all that it touches is slow too. It wakes when something
pushes it harder, or when it leaned on something that goes away. With `o.sleep.gentle_speed = 0`
they only sleep all together.

Call `wake` on a sleeping or a static body before you move, turn or reshape it or change its mass.
Steps don't look at such bodies by themselves, so without the call others would collide with it where
it was. `find_unreported( w )` finds a forgotten call, for debugging. Wake the bodies that rest on it
too when you move a static body away, and all of them after changing gravity.

**A world larger than what is loaded.** Say which part of it is there, and time stands still for all
that reaches outside:

```cpp
const fp64 endless = physics::unbounded;
w.loaded = physics::axis_box{ { -500, -endless, -500 }, { 500, endless, 500 } };
```

A body that reaches over the border is frozen where it is, `frozen` in the body, and so is
everything joined to it. What hits it bounces off, and what lies on it lies still. Move the borders
between steps as more is loaded: once all of a body and of what it is joined to is inside, it goes
on with the speed it had. Put the borders far from where anyone looks, since things may pile up
against what is frozen. A thousand moving bodies take about 4 us more per step, and a world without
borders none.

Bodies leave the world as bytes and come back from them, with their joints, their speeds and what
the contacts of the sleeping ones gave, so a pile stands as it did:

```cpp
// out: all that lies wholly outside the borders
const col::slice<physics::body_id> out = physics::find_outside( w, w.loaded, arena, scratch );
const physics::saved_bodies cell =
  physics::save_bodies( w, out.data, uint32( out.count ), hulls, arena, scratch );
if( cell.status == physics::storing_ok ) {
  physics::remove_bodies( w, out.data, uint32( out.count ), scratch );
}

// in: 500 bodies per step, so that no step takes long
physics::body_load load = physics::start_load( cell.bytes, hulls, arena );
while( physics::load_some( w, load, 500, o.contacts, scratch ) ) {
  physics::step( w, nullptr, 1.0 / 60, o, scratch );
}
```

Move the borders in before the bodies go, and out after they came. `load_bodies` loads them all at
once. Bytes that are damaged or cut short are refused (`load.status`), and the world is then left as
it was. Files, compression and what is loaded when are up to you.

Ids change when a body comes back. Give it a number of your own in `lasting_id`, which stays. Ground
that isn't among the bytes needs one too, so that a pile finds what it stood on.

Hulls are yours, so they are not among the bytes either. `hulls` is a table with a number for each
that you use, and must be there when the bodies are loaded. It is empty when there are none:

```cpp
const geometric::named_hull                  table[] = { { 1, rock.core } }; // a shape with it
const col::slice<const geometric::named_hull> hulls{ table, 1 };
```

ms per 1,000 sleeping boxes on their ground, in a world of 100,000; lower is better:

| Find | Save | Remove | Check | Load |
|-----:|-----:|-------:|------:|-----:|
| 0.03 | 0.65 |   0.15 |  0.26 |  2.2 |

They take 372 bytes per body, with their contacts.

**A grid round a focus** does all of that for you. The world is cut into cells, as many as you like,
and those round the focus, such as the player, are in memory: N x N of them for any odd N, or
N x N x N with `go.cubes`. When the focus moves into another cell, the row behind leaves and the one
ahead comes in, at most `go.bodies_per_step` bodies per step:

```cpp
physics::grid_options go;
go.side             = 50; // of a cell, m
go.around           = 2;  // cells on each side of the middle one: 5 x 5
physics::cell_grid g = physics::make_grid( go, grid_memory );

// before each step
const physics::grid_work now =
  physics::move_grid( w, g, focus, hulls, o.contacts, swapped, scratch );
focus += now.shift; // and the camera, and other positions that you keep
for( const physics::stored_place &s : now.stored ) {
  // add s.bytes at the end of what the store has for s.place
}
for( const physics::place_id &p : now.wanted ) {
  // read what the store has for p, now or over the next steps, and then
  physics::give_place( g, p, bytes ); // no bytes when it has nothing
}
for( const physics::done_place &d : now.done ) {
  // the bytes given for d.place can go, and if d.result is place_came, so can what is stored
}
swapped.reset(); // an arena of its own for what is returned
```

The grid sets `w.loaded`, so what isn't there yet stands still. A place that is slow to read delays
nothing else, and `now.to_edge` says how far the focus is from the closest border. A place that
nothing was ever stored for is asked for too, which is where to generate the world as it is explored.
Set `g.closing` to store all of it, as when the game is saved, and go on until `now.settled`.

The centre of the middle cell is always the origin, so positions are short, and as precise a million
kilometres out as at the start. When the grid moves, everything in the world is shifted by whole
cells, and `now.shift` is what was added: 0 in most steps. A shift wakes nothing and takes 0.3 ms
for 12,500 sleeping bodies. What is stored is relative to its own cell. Save `g.middle` with the
game and start from it with `go.start`; `physics::place_centre` says where a place is now.

What lies over the border between two cells has a place of its own, and comes in with whichever is
loaded first, so nothing is stored twice. Cells should be larger than anything that moves, with all
that it is joined to. Larger things, such as ground under the whole world, stay in memory.

Smaller cells and more of them load less for the same distance to the edge, and swap less at a time
but more often. Here the focus moves at 20 m/s over stacks of boxes that sleep, with 50 m from
the middle cell to the edge and up to 500 bodies per step. Lower is better, except for the closest
the focus came to an edge:

| N | Side (m) | Bodies in memory | Steps per swap, most | Slowest move_grid (ms) | Closest edge (m) |
|---:|---:|---:|---:|---:|---:|
| 3 | 50 | 12,545 | 25 | 1.5 | 36.7 |
| 5 | 25 | 8,806 | 11 | 1.1 | 44.2 |
| 9 | 12.5 | 7,217 | 5 | 0.9 | 47.3 |
| 17 | 6.25 | 6,339 | 2 | 0.7 | 48.7 |

The price is more places to read: 70 of them over 290 m with N = 3, and 3,220 with N = 17, most of
them empty. These times are from [explorations/swaps](explorations/swaps/README.md).

**Ground in pieces.** Static bodies laid side by side act as one surface: a body slides over the
seams between them without catching. It also slides over gaps of a centimetre and edges up to 5 mm
high. `o.seams.step` sets that height, and `o.seams.enabled = false` turns it off. Higher edges and
walls stop a body as they should.

**The solvers** are two, and `o.solver` picks one.

The soft step, the default, is Box3D's: contacts and joints are damped springs, and the step is cut
into substeps. More of them make both stiffer and take longer. Four contacts are solved at once, or
eight with `o.soft.lanes = 8` at the v4 level. That is faster in piles, and solves the contacts in
another order, so the results differ a little.

AVBD solves the whole step at once, by moving each body in turn to where the forces on it balance.
It holds up large differences in mass better, such as a heavy box on a light one. Bodies on joints
are solved a whole chain at a time, so long chains don't stretch, and one that swings freely keeps
its energy. AVBD remembers more of each contact, joint and body than the world does, in a state of
its own that `step` then takes:

```cpp
physics::avbd_state state = physics::make_avbd_state( w, arena, avbd_a, avbd_b, avbd_resting );
o.solver                  = physics::solver_avbd;
physics::step( w, &state, 1.0 / 60, o, scratch );
```

It goes through the bodies `o.avbd.iterations` times, fewer where they have come to rest. Where
bodies hit each other it takes three times as many passes in that step (`o.avbd.hit_passes`), so that
the push gets through a row or a pile of them. What still pushed two bodies unequally when the
iterations end is evened out in their speeds, so a ball that breaks a wall gives the bricks the
momentum it loses, within a few per cent. The soft step keeps it exactly.

The solver may change from one step to the next, in either direction: AVBD starts from the impulses
that the soft step left, and the other way round. Sleeping bodies sleep on. Bodies rest a little
deeper in each other under AVBD, so a pile that is awake settles by a few millimetres at a change.
Change when the player enters another level or region, for example, and not back and forth on its
border.

What decides how things behave belongs to the bodies and the world, so both solvers follow it: a
body's `friction`, `restitution` and `rolling` (rolling resistance, 0 from `add_body`), and the
world's `gravity` and `restitution_threshold`. The solvers' own options only say how well and how
fast they solve.

**The parts of a step** are functions of their own, for a caller who wants to do something in
between:

```cpp
physics::freeze_outside( w, scratch ); // only for a world with borders
const col::slice<physics::body_pair> pairs =
  physics::find_pairs( w, o.contacts.reach, 1.0 / 60, scratch );
physics::find_contacts( w, pairs, o.contacts, 1.0 / 60, scratch );
const uint32 *island = physics::wake_islands( w, scratch );
physics::drop_covered_contacts( w, o.seams, scratch );
physics::soft_step( w, 1.0 / 60, o.soft, scratch ); // or avbd_step
physics::sleep_islands( w, island, 1.0 / 60, o.sleep, scratch );
physics::update_boxes( w, scratch ); // for the searches further down
```

`find_pairs` gives the pairs whose bounding spheres and boxes come within the reach, sorted by
slot. A search of your own can replace it, if it gives the pairs in the same order.

`find_contacts` makes a manifold for each pair. It keeps the contacts of the search before in
`last_contacts`, and each new contact says which old one it continues, point by point, and starts
with that one's impulses.

Both look ahead by the time they are given, which `step` makes the step's own length. A fast body
that would only touch another during the step gets its contact now, as the two will meet, so the
solver stops it at the surface. Otherwise it is found when it is already inside the other, or not at
all where it goes through a thin wall in one step. With 0, or `look_ahead` in the contact options
off, only bodies that are within reach of each other now get contacts.

`drop_covered_contacts` looks at all contacts of one body together, and takes out those with an edge
in the ground that another piece covers. That costs next to nothing on ground without seams. With 200
boxes over seams it takes 28 us, where `find_contacts` takes 140.

**The broad phase** decides which bodies are close enough to compare. Every world has one, and keeps
it by itself: two trees of boxes, one of the static bodies and one of the others. A moving body has a
box a little larger than it needs, and as long as it stays inside, nothing is searched for again. The
pairs, and so the whole simulation, are the same to the bit as when every body is compared with every
other. A world can do that instead:

```cpp
physics::broad_phase_options all;
all.enabled      = false;
physics::world s = physics::make_world( 100, 0, arena, contacts_a, contacts_b, resting, all );
```

That takes less memory, and is as fast up to a couple of hundred bodies:

| bodies | at rest, with | without | flying at 2 m/s, with | without |
|---:|---:|---:|---:|---:|
| 1,000 | 0.03 | 0.18 | 0.06 | 0.16 |
| 10,000 | 0.25 | 14 | 0.6 | 14 |
| 100,000 | 3.6 | 1,400 | 12 | - |

Milliseconds per step for all of `find_pairs` and `update_boxes`, lower is better, on one thread of
an AMD Ryzen 9 9950X3D at v4 with clang. At rest: stacks of 4 boxes on ground in pieces, awake.
Asleep they take nothing that shows. Flying: every body moves, none touch for long.

The options also say how much larger the boxes are, and in how many steps a tree is rebuilt once its
boxes have grown too large or many bodies came one by one.

**Searches from one body or shape** ask the world between steps, or in the middle of one. The shape
need not be a body:

```cpp
physics::body_filter solid;
solid.kinds = physics::body_kinds_static;

// is there room for another ball here?
geometric::shape place = geometric::make_sphere( vec3( 3, 0.6, 0 ), 0.5 );
bool room = physics::find_within( w, place, 0, physics::body_filter(), scratch ).count == 0;

// the ground under a point, at most 10 m away
geometric::shape      point = geometric::make_point( vec3( 3, 4, 0 ) );
physics::closest_body under = physics::find_closest( w, point, 10, solid );
fp64                  height = under.slot == physics::no_body ? 10 : under.d.distance;

// everything one body touches where it is now, found again
const col::slice<physics::contact_pair> touched =
  physics::find_contacts_of( w, b, o.contacts, arena, scratch );
```

`find_near` gives the bodies whose bounds come within a reach of the shape, `find_within` those that
are, `find_closest` the closest one and where, and `find_pairs_of` and `find_contacts_of` what
`find_pairs` and `find_contacts` would give for one body. They ask the broad phase which bodies are
close: 0.1 to 1 us at 10,000 bodies and little more at 100,000, on the same processor. Without one
each goes through all bodies, 25 to 60 us at 10,000. The broad phase knows where the last step left
the bodies, and of those added and removed since. If you moved a body yourself, call `update_boxes`
before you search; `step` needs no such call.

Bodies and joints take their memory once, in `make_world`: 1,493 bytes for each body there is room
for, 580 of them the broad phase's, and at most 570 for each joint. Contacts take 2,336 bytes each,
in two arenas by turns, and those of sleeping bodies 2,368 in the third, with no limit but the
arenas' own; nothing else may push to those. AVBD's state takes 224 bytes more for each body, 320
for each joint and 1,024 for each contact, the contacts' again in three arenas of their own. The
scratch arena holds the most in the solver: about 1.3 KB per contact with the soft step and 5 KB
with AVBD. Each function's comment says what it takes.

A world can be moved but not copied. It points only into its arenas and at the hulls of
its shapes, so one in a `mem::region` can be dumped and restored if the hulls are there too. Pass
`physics::layout_fingerprint()` as the layout.

## Building

Two builds with the same steps and options: `zig.py` compiles with clang (zig's own) through
`zig build`, and `msvc.py` with MSVC. Both run on x86-64 Windows. The zig build also runs on x86-64 Linux; on a
Windows machine with Docker, `python tools/linux/linux.py <step> [options]` runs it in a Debian
container (see the script for its options). `python tools/linux/gcc.py [g++ flags]` builds and
runs the tests with gcc at every level the same way (debug by default, `-O2` for optimised), and
`python tools/linux/gcc.py bench-chains` (or `bench-simd-paths`, `bench-mixed`, `bench`) runs a
benchmark with gcc as the zig build runs it with clang; gcc is built on Linux only. On a Linux
machine with g++, `python3 tools/linux/gcc_build.py <step> [options]` builds and runs the bench
steps and the `programs.json` programs with gcc, with the zig build's CPU options, in
`build/gcc/<step>/` (the benchmark kit uses it). The benchmark
results in this repo were run on Windows unless they say otherwise. clang on Linux is the same
compiler as the zig build on Windows, so its timings should carry over roughly; to compare gcc
with clang, run both in the same container (`linux.py` and `gcc.py`), not against the Windows
numbers.

Both builds compile for the machine they run on unless told otherwise: the target CPU defaults to
this machine's CPU (`-Dcpu`), and the CPU level of the tests to the highest that target CPU has
(`-Dlevel`). The benchmarks instead build each level with its oldest target CPU (`-Dbench-cpu`).
A target CPU or level this machine can't run is an error, since the step would fail when it runs
the programs.

- **zig:** [Zig](https://ziglang.org/) 0.17.1 on the PATH.
- **MSVC:** Python 3 and Visual Studio (or its Build Tools) with the C++ workload. `msvc.py` finds
  Visual Studio with vswhere (or the `VCVARSALL` environment variable naming `vcvarsall.bat`), so
  any prompt works, and needs only Python's standard library.
- **macOS (Apple Silicon / ARM64):** Xcode Command Line Tools (`clang++`) and Python 3.
  `python3 macos.py <step> [options]` drives the same steps (`test`, `test-headers`, `validate`,
  `explore`, `bench`, `bench-simd-paths`, `bench-mixed`, `bench-chains`, `simulate`) with Apple
  `clang++`, writing to `build/apple-clang/<step>/`, and defaults to `VECMATH_NEON` with
  `-mcpu=native` (or `-Dcpu=apple-m1` for portable Apple Silicon builds).
- **ARM64 Linux and Windows:** `zig.py` builds the `neon` and `scalar` levels when the target is
  ARM64, also from another machine: `python zig.py test-all -Dtarget=aarch64-linux-musl -Drun=false`.
  These builds are compiled, not run, so far. MSVC can't compile the NEON code: its NEON types are
  all one type, which the overloads need to tell apart.
- **Both:** Python 3 regenerates the single headers with its standard library alone (see
  [below](#regenerating-the-single-header)).

### Running a step

```sh
python zig.py <step> [options]
python msvc.py <step> [options]
```

Three steps run things by name: `explore` the explorations, `validate` the validations and
`simulate` the simulations. The words after one of them are its own: `-l` lists the names, or
the names (separated by commas) come first and the programs' arguments after them.

```sh
python zig.py explore -l
python zig.py explore hull-lean small
python zig.py validate hull-grid,mem-copy
python zig.py simulate local-to-world --runs 5
```

`zig.py` is a thin layer over `zig build`: zig 0.17's `build.zig` can't see the words after
`zig build <step> --` when it decides what to build, so the script hands them over as options.
`zig build explore -Dnames=hull-lean -Dpargs=small` is the same as the second line above, and
`-Dlist` lists; every other word goes to `zig build` unchanged. `msvc.py` reads the words itself
and takes the `-D` form too. `build_msvc.bat <step> [options]` runs `msvc.py`. The options are the same for both, apart
from the few the table marks as one build's only (`-Dasan` exists only in `msvc.py`), in zig's
syntax: `-Dname=value`, a bare `-Dname` for a true bool. `-l` lists the steps, `-h` the options.
With no step, both build the test program without running it. Both rebuild only what changed
and compile a step's programs in parallel; the programs then run one after another, so benchmark
timings don't compete. Only the test steps with several programs run them at the same time; there
`zig.py` names the one that failed and `msvc.py` shows what each wrote. msvc.py keeps what each
program was built from in `build/msvc/<step>/<program>.build.json` (the commands, and the source and
headers cl read).

zig keeps every compile's objects, programs and debug info in `.zig-cache` and never deletes any of
it. When that folder holds more than 50 GB, `zig.py` deletes it before it builds, unless another
build is using it, and the next builds compile anew. `python zig.py clean` deletes it at once. A plain
`zig build` doesn't look.

Every step puts its programs in `build/clang/<step>/` or `build/msvc/<step>/`, on Windows each
with its PDB and absolute source paths, so a debugger (RemedyBG, RAD Debugger, WinDbg or cdb) can start them
from a fixed path. `-Drun=false` builds a step without running it.

### Editors

`python tools/compile_commands.py` writes `build/compile_commands.json`, which clangd (in Zed, VS
Code and others) reads to jump to definitions, find references and show errors as you type. The
commands are the clang build's, for this machine's CPU. The library's headers aren't
self-contained, so each is checked with `src/styx.h` included first, and the tests are seen with
`src/` rather than the generated single header, so jumps land in the source; `.clangd` hides the
redefinitions that the first causes. Run it once, and again after upgrading zig.

### Common commands

Debug build of the tests, run:

```sh
python zig.py test
```

The tests of one layer alone, while working in it (`test-all` takes the name too):

```sh
python zig.py test physics
```

Release build of the tests at every CPU level this machine has:

```sh
python msvc.py test-all --release=fast
```

Tests at one level, with the oldest target CPU of that level:

```sh
python zig.py test -Dlevel=avx -Dcpu=sandybridge
```

A benchmark, and the same benchmark with debug builds:

```sh
python zig.py bench-simd-paths
```

```sh
python msvc.py bench-simd-paths -Doptimize=debug
```

A validation, and every validation of a group (`all` runs them all):

```sh
python zig.py validate hull-grid
```

```sh
python msvc.py validate collision
```

An exploration:

```sh
python zig.py explore sincos-accuracy
```

A build to debug, not run:

```sh
python msvc.py test -Drun=false
```

### Options

<!-- build:options -->
| Option | Values | Default | What it does |
|---|---|---|---|
| `-Dlevel=<level>` | `scalar`, `v1`, `v2`, `avx`, `v3`, `v4`, `neon` | the target CPU's highest | CPU level the tests build styx for (`VECMATH_<LEVEL>`); a level the target CPU lacks is an error |
| `-Dfast-trig`, `-Dfast-trig=false` | `true`, `false` | on with `-Dfast-simd`, else off | Fast trigonometry (`VECMATH_FAST_TRIG`) instead of quality; false defines it as 0, which keeps quality trigonometry with `-Dfast-simd` |
| `-Dfast-simd`, `-Dfast-simd=false` | `true`, `false` | false | Fastest SIMD algorithm per operation, not bit-identical between levels (`VECMATH_FAST_SIMD`) |
| `-Dmem-poison`, `-Dmem-poison=false` | `true`, `false` | false | Build the tests with `STYX_MEM_POISON`: the arenas poison (under ASan) or fill with 0xDD the memory at and above their position |
| `-Dasan`, `-Dasan=false` | `true`, `false` | false | Build the tests with -fsanitize=address (AddressSanitizer); MSVC only: zig ships no ASan runtime |
| `-Dsingle-header=false` | `true`, `false` | true | Regenerate the single headers in `single_headers/` from `src/` before building (`zig.py` and `msvc.py` do it; zig build alone uses them as they are) |
| `-Drun=false` | `true`, `false` | true | Run the step's programs; false only builds them, each with its PDB in `build/<clang\|msvc>/<step>/`, to start in a debugger |
| `-Dpargs=<pargs>` | arguments separated by spaces, e.g. short `--runs=3` | none | Program arguments: passed to each test program the step runs (test, test-all, test-min-cpu); split at spaces; a '...' or "..." part keeps its spaces and loses its quotes, with no escapes. explore, validate and simulate: the programs' arguments after the names (python `zig.py` explore `<name>` `<arguments>` writes them here) |
| `-Dlayer=<layer>` | a program in `test/layers/`, e.g. physics | all tests | test, test-all and test-min-cpu: the tests of one layer alone, in a smaller program (python `zig.py` test `<layer>` writes it) |
| `-Dnames=<names>` | names separated by commas, e.g. hull-grid,mem-copy | none | explore, validate and simulate: what to run, by name (python `zig.py` explore `<names>` writes it) |
| `-Dlist`, `-Dlist=false` | `true`, `false` | false | explore, validate and simulate: list the names instead of running (python `zig.py` explore -l writes it) |
| `-Doptimize=<mode>` | `debug`, `safe`, `fast`, `small` | debug; benchmarks and explorations: fast | Optimize mode; MSVC has no safe or small mode and builds them with its release flags |
| `--release[=mode]` | `fast`, `safe`, `small` | off | The same as `-Doptimize=<mode>`; a bare `--release` is an error (the project names no preferred mode) |
| `-Dcpu=<cpu>` | `native`, `x86_64`, `x86_64_v2`, `sandybridge`, `x86_64_v3`, `x86_64_v4` | native, this machine | Target CPU: the instructions the compiler may use (MSVC: the -arch switch; zig takes any zig CPU name); a CPU this machine can't run is an error |
| `-Dtarget=<target>` | a zig target, e.g. `x86_64-linux-gnu` | native, this machine | Target OS and ABI (zig build only) |
| `-Dbench-cpu=<cpu>` | native or a CPU name as for `-Dcpu` | each level's oldest CPU | the bench-* steps: CPU for every SIMD level's build; a CPU this machine can't run is an error |
| `-Dbench-scalar-cpu=<cpu>` | native or a CPU name as for `-Dcpu` | the CPU of the level it is compared with | the bench-* steps: CPU for the scalar builds; a CPU this machine can't run is an error |
| `-Dprogram-cpu=<program-cpu>` | `target`, `oldest` | each entry's cpu | the `programs.json` steps (explorations): build every program for the target CPU, or each level for its oldest CPU (a program without levels: the oldest CPU of the target's highest level) |
| `-Dfavor=<favor>` | `blend`, `AMD64`, `INTEL64` | blend | the bench-* and `programs.json` steps: MSVC's `/favor`, which tunes the code for one CPU vendor (`msvc.py` only) |
| `-Dbench-asm`, `-Dbench-asm=false` | `true`, `false` | false | bench-mixed, bench-chains and simulate: also write each program's asm listing, gzipped, with source lines, to `build/msvc/<step>/<program>.asm.gz` (`msvc.py` only; zig build accepts it and writes none; about 6 s more per program) |
<!-- /build:options -->

`-Dtarget`, `-Dcpu` and `-Doptimize` are zig's standard options; `python zig.py -h` words them its own
way. With MSVC, `-Dcpu` picks the `-arch` switch: `x86_64_v3` → `-arch:AVX2`, `x86_64_v4` →
`-arch:AVX512`, `sandybridge` → `-arch:AVX`, none for older CPUs. Debug test builds use `-W4 -WX`
on MSVC, so warnings fail them.

### Steps

<!-- build:steps -->
**Tests**

| Step | What it does | Builds |
|---|---|---|
| `install` | Build the test program without running it (default step) | `-Dlevel`, for the target CPU |
| `test` | Build and run the Catch tests, or one layer's: test physics | `-Dlevel`, for the target CPU |
| `test-all` | Build and run the tests, or one layer's, for every CPU level the target CPU has | every level the target CPU has, for the target CPU |
| `test-min-cpu` | Build and run the tests, or one layer's, for every CPU level, each built for the oldest CPU it runs on | every level, each for its oldest CPU |
| `test-headers` | Build and run `test/single_headers/`: each single header compiled alone and in mixes, each layer it holds used once, so a missing layer fails to compile | `-Dlevel` and scalar, for the target CPU |

**Validations**

| Step | What it does | Builds |
|---|---|---|
| `validate` | Run the validations named (python `zig.py` validate hull-grid,mem-copy; a group such as hull; all builds the program, all run runs every validation): the tests' checks on large inputs, run only when named; validate -l lists them | `-Dlevel`, for the target CPU, release unless an optimize mode is given |

**Benchmarks**

| Step | What it does | Builds |
|---|---|---|
| `bench` | Run every benchmark in `benchmarks/` | bench-simd-paths, then bench-mixed, then bench-chains |
| `bench-simd-paths` | Benchmark every SIMD level against scalar code (release builds) and compare them | v1 to v4 (those this machine has; on ARM64 neon), each for its oldest CPU or `-Dbench-cpu`, next to scalar code for the same CPU or `-Dbench-scalar-cpu` |
| `bench-mixed` | Benchmark generated programs of mixed operations per SIMD level against scalar code, with fitted per-operation costs | as bench-simd-paths |
| `bench-chains` | Benchmark real kernels (graphics, animation, physics, geometry, filtering) per SIMD level against scalar code, with models from each operation alone and fitted per-operation costs | as bench-simd-paths |
| `simulate` | Benchmark the long-running simulations named (python `zig.py` simulate local-to-world `--runs` 5; all builds every one, all run runs them) per SIMD level against scalar code, each reported alone; simulate -l lists them; not part of bench | as bench-simd-paths |

**Explorations**

| Step | What it does | Builds |
|---|---|---|
| `explore` | Run the explorations named (python `zig.py` explore hull-lean small: the names, then the programs' arguments; all builds every one, all run builds and runs them); explore -l lists them | each named exploration's programs (`programs.json`), in release |

**The explorations, by name** (`zig build explore -- <name>`, `python msvc.py explore <name>`)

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
| `hull-split` | EXPERIMENT: the library's split of hull faces of 5 or more corners into pieces of up to 4 corners with lowered corners, against the same hulls unsplit (`helpers::temp_split_faces` off): structure, build cost, convexity, the support's shortfall, the time of `gjk_epa_contact` and manifold, and their answers against the unsplit double hull with the face the manifold picks, in `explorations/hull_split` | v3, v1, neon, each for its oldest CPU |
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
<!-- /build:steps -->

The tests use [Catch2](https://github.com/catchorg/Catch2) v2 (vendored as `test/catch.hpp`) and are
built from `test/tests.cpp`, which includes `single_headers/styx.h`. A layer's name after a test step
(`os`, `memory`, `collections`, `util`, `vecmath`, `batch`, `algo`, `geometric`, `physics`) builds and
runs `test/layers/<layer>.cpp` instead: the same tests of that layer alone, which compile and run
faster. The layers above a changed one use it too, so finish with all tests. The test program prints which
CPU level, trig, norm and SIMD modes it was built with, then runs every test. Two slower trig
accuracy sweeps (10× the angles of the quick ones) are hidden; run them with `test.exe "[trig]"`.

`zig.py` compiles each layer's tests as an object of its own, in parallel, and Catch
(`test/catch.cpp`) as one that it keeps, which halves the build time. The other builds compile
`test/tests.cpp` whole. The tests are quick checks of everything; the same checks at full size are
validations.

The validations (`validations/`) are the exhaustive checks: the tests' own checks on much larger
inputs, such as the grid hull against Quickhull on 3,000 points or every collision pair in many
poses. They run only by name, in release unless an optimize mode is given, so the tests stay
quick. `python zig.py validate -l` lists them; a group name (`hull`, `collision`, `memory`,
`physics`, `vecmath`) or `all` runs several. [validations/README.md](validations/README.md) explains how to
add one.
`test-min-cpu` builds each level with the oldest target CPU it runs on (see
[Choosing the CPU level](#choosing-the-cpu-level)), which checks that no level uses instructions
it shouldn't. Both builds compile as C++17.

The tables above are generated from `programs.json`, which `build.zig` and `msvc.py` read too:
after changing an option, a step or a program there, run `python msvc.py readme`
(`python msvc.py readme --check` tells whether the README is up to date).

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

`tools/kit/run.py` runs the kit; [tools/kit/README.md](tools/kit/README.md) is the guide for the
people who run it for us (what to install, what to run, what the archive holds). Each compiler (clang and MSVC on Windows, clang and gcc on Linux
through `tools/linux/gcc_build.py`) builds the kit's steps twice: every level for its oldest CPU
(`-Dprogram-cpu=oldest`, the bench steps' default), and every level for this CPU
(`-Dbench-cpu=native`, `-Dprogram-cpu=target`, and MSVC's `-Dfavor` for the CPU's vendor). After each build the programs run one after another, pinned to the best-ranked core,
and their marked asm is extracted. Everything is packed into one archive in `build/kit/`, together
with a `machine.json` that describes the CPU, OS and compilers (no user or host names). It runs only
on a clean git checkout, so every archive matches a commit (`--dirty` runs anyway). A step that
fails to build or a program that fails is logged and the run goes on:

```sh
python tools/kit/run.py --list           # the sizes, their steps and our times
python tools/kit/run.py --size=small     # small, medium, large or full (the default)
```

## Benchmarks

`benchmarks/` holds programs that measure styx's speed, one folder per benchmark. They help
decide, for example, where a hand-written SIMD version pays off. `python zig.py bench` runs them all
with clang, `python msvc.py bench` with MSVC; each benchmark also has its own step, and the
long-running simulations run by name (`python zig.py simulate -l` lists them). The benchmark
steps take the same optimize options as the rest of the build but default to `--release=fast`
when none is given; `-Doptimize=debug` times debug builds. They build every level this machine
has, each with that level's oldest target CPU, next to the scalar code built with the same target
CPU.
[benchmarks/README.md](benchmarks/README.md) lists them and explains how to add one.

### Running them on another computer

The benchmark kit runs the benchmarks and the timing explorations on someone else's computer with
one command and packs the results, with the machine code of the studied functions, into one
archive to send back. [tools/kit/README.md](tools/kit/README.md) tells them what to install and
run.

## Explorations

`explorations/` holds research code, one folder per topic: experiments that compare alternatives
before styx commits to one, and keep the evidence behind the decision. An example is the sin/cos
variants measured for `sin_cos`. Each runs by name, `python zig.py explore <name>`, and
`python zig.py explore -l` lists them. [explorations/README.md](explorations/README.md) lists them
and explains how to add one.

## Regenerating the single header

The single headers in `single_headers/` are generated from `src/` by `tools/single_header.py`, so
make changes in `src/`, never in a single header. `zig.py` and `msvc.py` regenerate them before
every run, which takes about 50 ms, and so does `tools/linux/linux.py` before it starts its
container; `zig build` on its own uses them as they are. The script needs only Python's standard
library.

It writes each layer of styx (types, base, os, memory, collections, util, vecmath, batch, algo,
geometric, physics) as a chunk inside its own `#ifndef STYX_LAYER_<NAME>` guard, with each file's quoted
includes inlined where they stand, and refuses an include it can't place: a file of a layer the
including one doesn't build on, or a second include of a file outside the `#if` it was first
inlined in, which would get nothing.

`-Dsingle-header=false` (either tool) skips it. By hand, `tools/single_header.py` writes them
with the LF line endings the repo keeps, and `--check` tells whether they are up to date:

```sh
python tools/single_header.py
python tools/single_header.py --check
```

## Layout

```
src/
  styx.h              entry point: includes every part (each part's own header includes what it
                      needs)
  types/              types.h: the number types (int8 to uint64, usize, isize, uintptr, fp32,
                      fp64), which every part includes
  helpers/            compiler.inl: the compiler hints every part uses (STYX_FORCE_INLINE,
                      STYX_NOINLINE, STYX_LIKELY); each part includes it itself, so it builds on
                      its own
  vecmath/            vector, quaternion and matrix types (namespace styx)
    vecmath.h         shared definitions, the speed options, and the includes that pick each
                      type's code for the level
    level.h           the CPU level selection and the VECMATH_HAS_... instruction sets
    vec2.h ... mat4f.h  the types' declarations, one header per type
    scalar/           the implementation with no SIMD and no instruction set beyond x86-64's
                      base; used only with VECMATH_SCALAR. One file per type and precision
                      (vec4_double.inl, vec4_float.inl, ...)
    sse/              the implementation that assumes SSE2 as its baseline; SSE4 is used only
                      behind #if defined( VECMATH_HAS_SSE4 ) checks. One file per type
                      (vec4_sse.inl for vec4, vec4f_sse.inl for vec4f)
    avx/              the implementation that assumes SSE2, SSE4 and AVX as its baseline; AVX2,
                      FMA and AVX-512 are used only behind #if defined( VECMATH_HAS_... ) checks.
                      One file per type (vec4_avx.inl for vec4, vec4f_avx.inl for vec4f)
    neon/             the ARM64 NEON + FMA implementation (VECMATH_NEON), one file per type
                      (vec4_neon.inl for vec4, vec4f_neon.inl for vec4f) and neon/helpers/
    helpers/          internals shared by more than one of those folders, by purpose (lanes,
                      fma, arith, convert, the sin_cos polynomial, the alignment check, ...),
                      namespace styx::helpers
    sse/helpers/      internals of one folder: one file per type (vec3_sse_helpers.inl for
    avx/helpers/      vec3_sse.inl, ...) plus shared ones (sse: sums; avx: lanes, dots,
                      mat2_blocks), in a namespace per instruction set: styx::sse,
                      styx::avx, styx::avx2, styx::avx512, or styx::fma for helpers that exist
                      only with FMA
    conversions.inl   the explicit conversions every level shares (from the float storage, and
                      between the matrix precisions)
    sincos.inl        sin_cos, shared by every level
    atan2.inl         atan2, shared by every level
  geometric/          geometric functions and shapes, namespace styx::geometric (geometric.h;
                      shape.h the shapes and their support functions; hull.h convex hulls;
                      debug_mesh.h meshes for drawing them; gjk.h distance and intersection;
                      contact.h contact; manifold.h contact manifolds; mpr.h MPR and
                      intersect; scene_file.h scenes as text, for a renderer;
                      shape_bytes.h shapes as bytes, to store them)
    helpers/          the shapes' internals, namespace styx::geometric::helpers
  physics/            a world of rigid bodies and joints, namespace styx::physics (world.h,
                      joints.h, contacts.h, queries.h, seams.h, soft_step.h, avbd.h, sleep.h,
                      borders.h, storing.h, grid.h, step.h, layout.h; physics.h includes them all)
    helpers/          its internals, namespace styx::physics::helpers; the solvers' lanes of four
                      doubles are in avx, sse, neon and scalar, those of eight in avx512
  memory/             the arenas, memory_tracker, copy, equal and compare, namespace styx::mem
                      (arena.h, typed_arena.h, byte_stream.h, memory_tracker.h, copy.h, equal.h,
                      compare.h; memory.h includes them all; vecmath.h includes copy.h too, for
                      the types' own copies)
    helpers/          the arenas' shared internals, namespace styx::mem::helpers
  collections/        views, arrays, the hash maps, text and the string builder on the arenas,
                      namespace styx::col (slice.h, array.h, heap.h, map.h,
                      unstable_map.h, str.h, string_builder.h;
                      collections.h includes them all)
    helpers/          their shared internals, namespace styx::col::helpers
  algo/               algorithms on indices, keys and graphs, their results in arrays from an
                      arena, namespace styx::algo (disjoint_sets.h, key_groups.h, sort.h;
                      algo.h includes them all)
  os/                 the OS calls styx is built on, Windows and POSIX, namespace styx::os
                      (memory.h, clock.h; os.h includes both; helpers/win32.h declares
                      the Win32 calls instead of including windows.h)
  util/               random numbers, timer, swap, CPU feature detection (cpuinfo..h)
single_headers/       generated from src/; don't edit
  styx.h              the whole library
  styx_<part>.h       one part and the layers it needs (see Single headers)
test/                 Catch2 tests: tests.cpp includes setup.h (the single header and Catch) and
                      every layer's *_test.h files, which are grouped like src/ (vecmath/, memory/, ...)
  layers/             per layer a header with its tests, and a program of those alone (python
                      zig.py test physics); zig builds all tests from these sources
  catch.cpp           Catch by itself, for the zig build
  single_headers/     one program per single header and a few mixes (python zig.py test-headers)
validations/          exhaustive checks: the tests' checks on large inputs, run by name
benchmarks/           speed measurements, one folder per benchmark
explorations/         research code behind design decisions, one folder per topic
tools/
  single_header.py    regenerates single_headers/ (zig.py and msvc.py run it)
  linux/              Docker images and scripts that run the zig build and the gcc tests on Linux
build.zig             the zig (clang) build
zig.py                runs zig build, with the named steps' words as options
msvc.py               the MSVC build, with build.zig's steps and options
macos.py              the Apple clang++ build on macOS (Apple Silicon / ARM64)
build_msvc.bat        runs msvc.py
programs.json         the build's options, steps and programs, read by build.zig and msvc.py
                      (and by `msvc.py readme` for the tables above)
.clang-format         code style
ATTRIBUTIONS.md       the outside sources styx uses or learned from, and their licences
```
