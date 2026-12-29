# styx source

styx is a header-only C++17 library in layers. Each layer builds only on layers above it in this
table and has a folder here, except `base`, whose few files live in `helpers/`, `vecmath/` and
`memory/`. All names are in namespace `styx`.

| Layer | What it is | Builds on |
|---|---|---|
| [types](#types) | the number types | nothing |
| [base](#base) | compiler hints, the CPU level, `mem::copy` | types |
| [os](os/README.md) | memory pages, the clock and threads | types |
| [memory](memory/README.md) | arenas, copy, equal and compare | types, base, os |
| [collections](collections/README.md) | views, arrays, hash maps, text | types, base, memory |
| [threads](threads/README.md) | a thread pool and typed jobs | types, base, os, memory, collections |
| [util](util/README.md) | random numbers, timer, swap, CPU features | types, os |
| [vecmath](vecmath/README.md) | vectors, quaternions, matrices, trigonometry | types, base |
| [batch](batch/README.md) | SIMD scans over arrays | base, vecmath |
| [algo](algo/README.md) | union-find, grouping by key, sorts | types, base, memory, collections, util |
| [geometric](geometric/README.md) | shapes, hulls, distance and contact | base, os, memory, collections, threads, util, vecmath, batch, algo |
| [physics](physics/README.md) | a world of rigid bodies and joints | types, memory, collections, threads, vecmath, batch, algo, geometric |

The table lists what each layer includes directly; what those build on comes along.

Include `styx.h` for everything, or one layer's header, such as `vecmath/vecmath.h`. The folder
`single_headers/` holds the same code with one file for everything (`styx.h`) and one per part
(`styx_<layer>.h`, with the layers it needs). types and base have none of their own.

A header smaller than a layer's, such as `memory/arena.h`, can be included alone too, but not those
of vecmath and geometric: their layer's header sets how the compiler treats floating point for all
of them, so include `vecmath/vecmath.h` or `geometric/geometric.h`.

## Public files and helpers

The files at the top of a layer's folder are its public API. A `helpers/` folder holds internals,
in a `helpers` namespace, which may change at any time. The same goes for the folders that hold
one CPU level's code (`scalar/`, `sse/`, `avx/`, `avx512/`, `neon/`).

## types

`types/types.h` defines the number types every other layer uses: `int8` to `int64` and `uint8`
to `uint64` of exactly their width, `usize`, `isize`, `uintptr`, `fp32` and `fp64`. styx's code
uses these names rather than the standard library's (`usize` for `std::size_t`), so a search for
`std::` finds real standard library use.

## base

The base layer is what several layers need and none of them should own. `helpers/compiler.inl`
has the compiler hints `STYX_FORCE_INLINE`, `STYX_NOINLINE` and `STYX_LIKELY`.
`helpers/bits.inl` has a few operations on the bits of integers, internal to styx.
`vecmath/level.h` picks the CPU level (see
[Choosing the CPU level](vecmath/README.md#choosing-the-cpu-level)), and `memory/copy.h` is
`mem::copy` (see [memory](memory/README.md)).
