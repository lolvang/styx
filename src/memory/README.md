# Memory

styx never allocates behind the caller's back: code that needs memory takes it from an arena the
caller owns. This layer, namespace `styx::mem`, holds those arenas and their statistics, regions
that a later run can load back, and a few operations on bytes: copy, equal, compare and a byte
stream.

Include `src/memory/memory.h`, or the single header `single_headers/styx_memory.h`. It builds on
the number types, the CPU level and compiler hints, and the OS layer (`src/os`). The
[collections](../collections/README.md) take their memory from these arenas.

- [Example](#example)
- [Memory arenas](#memory-arenas): the kinds, pushing and popping, a full arena, statistics,
  debug checks, speed
- [Fixed addresses, regions and dumps](#fixed-addresses-regions-and-dumps)
- [Copy, set, equal and compare](#copy-set-equal-and-compare)
- [Byte streams](#byte-streams)
- [Files](#files)

## Example

```cpp
#include "styx_memory.h"

#include <cstdio>

int main() {
  // 64 KiB committed now, 64 KiB per grow, 16 MiB at most
  styx::mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 24 );

  int *squares = arena.push_array<int>( 100 );
  for( int i = 0; i < 100; ++i ) {
    squares[i] = i * i;
  }
  std::printf( "%d, %zu bytes in use\n", squares[99], arena.pos() );

  arena.reset(); // squares is gone; the memory is kept for the next pushes
}
```

## Memory arenas

An arena hands out memory by moving a position forward (a push) and frees all of it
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

### Pushing and popping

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

---

### A full arena

`push…` never returns null: an arena that can't give what was asked (full, or
an OS that refuses memory) is reported through `STYX_MEM_FAIL( msg )` and the program aborts.
`try_push…` returns `nullptr` instead, for code that can handle it. By default `STYX_MEM_FAIL`
prints to stderr; define it before including styx to log, break or throw.

---

### Memory statistics

Every arena has `high_water()`, the most it has held since creation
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

---

### Debug checks

The checks are opt-in in every build:

| Macro | Build option | What it does |
|---|---|---|
| `STYX_MEM_CHECK` | (the tests always define it) | the typed `operator[]` checks the index against `count()` and reports through `STYX_MEM_FAIL`; the collections check theirs too (see [Collections](../collections/README.md)) |
| `STYX_MEM_POISON` | `-Dmem-poison` | memory at and above the position is poisoned under ASan, so a stale or overrunning access is reported; without ASan a reset or pop fills what it frees with 0xDD |
| (ASan) | `-Dasan` (MSVC and gcc: zig ships no ASan runtime) | builds with `-fsanitize=address` |

---

### Speed

A push onto a warm typed arena costs 0.55-0.65 ns, as fast as a hand-written bump
pointer, against about 19 ns for `malloc`/`free` and 19-31 ns for `new`/`delete`. Untyped
pushes cost 0.1-0.2 ns more (they align each push). ns per 32-byte object, 10000 made and freed
per frame, fastest of 300 frames, lower is better (AMD Zen 5):

| | `typed_fixed_arena` | `malloc`/`free` | `new`/`delete` | `std::vector`, reused | new arena every frame |
|---|---:|---:|---:|---:|---:|
| clang (zig) | 0.55 | 18.5-19.0 | 18.9-30.8 | 3.37 | 4.7-4.9 |
| MSVC | 0.64 | 18.3-18.9 | 19.4 | 0.67 | 5.5-5.6 |

The last column is the cost of a cold arena (reserve, commit, first-touch page faults, release),
so keep arenas alive across frames. The program and the full results are in
[explorations/arena_push](../../explorations/arena_push/README.md).

## Fixed addresses, regions and dumps

A run can save its arenas and a later run can load them back with every pointer in them valid,
because everything goes back to the same virtual addresses. A scene that takes long to build
(hulls, a settled simulation) then loads in the time it takes to read the bytes, and a failing
frame can be saved and loaded again while only the code around it changes.

### Placing an arena

The fixed and growing arenas, typed or not, take `place_at{ address }` as their first argument;
their memory then starts there. The address must be a multiple of the reserve granularity (64
KiB on Windows, a page elsewhere). 8 TiB to 64 TiB (`0x0800'0000'0000` to `0x4000'0000'0000`)
was free at start-up in every run on Windows and Linux, whatever else moved
([explorations/address_space](../../explorations/address_space/README.md)), so pick addresses there.

```cpp
styx::mem::fixed_arena a( styx::mem::place_at{ base }, bytes );   // aborts if the address is taken
styx::mem::placed_fixed_arena p =
  styx::mem::fixed_arena::try_place( styx::mem::place_at{ base }, bytes );
if( !p.placed ) { /* empty, no memory: use another address or a normal arena */ }
```

`try_place` is on the untyped fixed and growing arenas; the typed ones have only the constructor.

A placed arena is asked for at exactly its address, never somewhere near it: when anything in the
process holds part of the range, the constructor reports it through `STYX_MEM_FAIL` like any OS
refusal, and `try_place` returns `placed` false. `os::reserve_at` is the same at the OS layer.

---

### Regions

An arena's bookkeeping (its position, committed end and reset count) lives in the arena object,
wherever the caller put it, and collections point at it through their arena references. A
`region` keeps that bookkeeping at its fixed address too: one reservation holding a header, the
bookkeeping of up to `max_arenas` arenas, and each arena's memory in its own slice, which grows
in place as a growing arena does (`initial == cap` makes it a fixed one). The
[collections](../collections/README.md) push into these arenas as into any other.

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

### Dumps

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
damaged dump, memory the OS refused) and nothing is left reserved. Restored arenas keep their
positions, reset counts and peaks, and grow as before.

### What survives a restore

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

### The layout check

A dump stays loadable while only code changes (new logic, other parameters, a fixed bug) and is
refused when the layout of something stored in it changes, since a field added or moved shifts
everything after it. `region_layout` holds two numbers:

- `styx`: styx's layout fingerprint, a hash of the sizes, alignments and member offsets of the
  types a layer can put in a region, computed at compile time. Pass the one for the highest
  layer the region holds: `mem::layout_fingerprint()` for arenas alone,
  [`col::layout_fingerprint()`](../collections/README.md#layout-fingerprint) with collections,
  `geometric::layout_fingerprint()` with hulls or shapes, `physics::layout_fingerprint()` with a
  physics world. Each includes the layers below it. It changes with the CPU level only where a
  layout does (a vector type's size).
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
([explorations/region_dump](../../explorations/region_dump/README.md), which also measures a restore at
13 to 15 times faster than rebuilding a scene of 64,000 shapes).

## Copy, set, equal and compare

Four operations on raw bytes, without the standard library.

```cpp
mem::copy<Size>( dst, src );                   // size known when compiling, widest pieces
mem::copy<Size, MaxWidth, Align>( dst, src );  // narrower pieces; both pointers aligned
mem::copy( dst, src, n );                      // n bytes, n known at run time
mem::copy_stream( dst, src, n );               // non-temporal stores, past the cache

mem::set<Size>( dst, 0 );                      // every byte 0, size known when compiling
mem::set( dst, 0, n );                         // the same for n bytes
mem::set_stream( dst, 0, n );                  // non-temporal stores, past the cache

bool same  = mem::equal( a, b, n );            // true when the n bytes are the same
int  order = mem::compare( a, b, n );          // -1, 0 or 1, by the first byte that differs
```

`copy` lets the caller choose the width of the pieces. The width matters when the data is read
back soon: a load waits when the bytes it reads were written by more than one store still in
flight, so data that will be read with W-byte loads should be written with W-byte stores. memcpy
makes no such promise. The destination and source must not overlap.

The run-time `copy` is built for speed instead, like memcpy, and its pieces overlap. `copy_stream`
is only for copies larger than the last-level cache whose destination isn't read soon; anything
that fits in the cache is up to 4 times slower with it.

`set` gives every byte the same value, as memset does. It gains most on short lengths that vary
from call to call, and is about as fast as memset otherwise. `set_stream` is to it what
`copy_stream` is to `copy`: for clearing more than the last-level cache holds.

`compare` orders bytes as memcmp does, read as unsigned. `equal` only tells whether they are the
same, which is cheaper. Both, and the run-time `copy`, take an optional widest register as a
template argument (`mem::equal<32>( a, b, n )`): a power of two, at least 4 for `equal` and at
least 8 for `compare`, clamped to what the CPU level has.

The measurements against the C runtimes are in the headers' comments and in
[explorations/mem_copy](../../explorations/mem_copy/README.md),
[explorations/mem_set](../../explorations/mem_set/README.md) and
[explorations/mem_equal](../../explorations/mem_equal/README.md).

## Byte streams

A `byte_stream` packs numbers one after another into bytes, without padding, or reads them back.
One function that passes a record's fields in turn does both, so writing and reading can't drift
apart:

```cpp
struct ball {
  styx::fp64   radius;
  styx::uint32 colour;
};

void pass_ball( styx::mem::byte_stream &s, ball &b ) {
  styx::mem::pass( s, b.radius );
  styx::mem::pass( s, b.colour );
}

styx::uint8 bytes[64];
ball        out = { 1.5, 7 }, in = {};
styx::mem::byte_stream w = styx::mem::write_stream( bytes, sizeof bytes );
pass_ball( w, out );                          // w.at is now 12
styx::mem::byte_stream r = styx::mem::read_stream( bytes, w.at );
pass_ball( r, in );                           // in equals out; r.ended is false
```

`pass` takes a `uint8`, `uint32`, `uint64`, `int64` or `fp64`. `pass_rounded` stores an `fp64`
as an `fp32`, `pass_flag` stores a `bool` as one byte, and `pass_bytes` moves any run of bytes.

When there is no room for something passed, the stream's `ended` flag is set, nothing more moves,
and what was being read is zeroed. The bytes are the machine's own, little-endian on everything
styx supports.

`checksum( data, size )` gives a 64-bit sum of bytes, to store beside them and compare when they
are read back. It catches damage, but not someone who changes both the bytes and the sum. The size
isn't part of it, so store and compare that too.

## Files

| File | What is in it |
|---|---|
| `memory.h` | includes all of the layer's headers, and the OS layer |
| `arena.h`, `arena.inl` | the buffer, fixed and growing arenas, `arena_ref`, `place_at` |
| `typed_arena.h` | the typed arenas and `typed_arena_ref<T>` |
| `memory_tracker.h`, `memory_tracker.inl` | memory statistics over a set of arenas |
| `region.h`, `region.inl` | regions, their dumps and the memory layer's layout fingerprint |
| `copy.h` | `mem::copy` and `mem::copy_stream`; vecmath includes it too |
| `set.h` | `mem::set` and `mem::set_stream` |
| `equal.h` | `mem::equal` |
| `compare.h` | `mem::compare` |
| `byte_stream.h` | numbers packed into bytes and read back |
| `checksum.h` | a 64-bit sum of bytes, to find damage |
| `helpers/` | the arenas' and tracker's shared internals, namespace `styx::mem::helpers` |
