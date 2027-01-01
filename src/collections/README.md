# Collections

`styx::col` holds collections that take their memory from an [arena](../memory/README.md) the
caller owns and never free it; what they leave behind stays until the arena's reset. There are
slices, three kinds of growing or fixed arrays, an array to search by key, rings, a heap, two hash
maps, text and a string builder. Their operations on text are free functions, found by
argument-dependent lookup, like `dot( a, b )`.

Include `src/collections/collections.h`, or the single header
`single_headers/styx_collections.h`. It builds on the [memory](../memory/README.md) layer and the
number types.

- [Example](#example)
- [The types](#the-types)
- [Arrays](#arrays), [scan array](#scan-array), [rings](#rings), [text](#text)
- [Hash map](#hash-map), [fixed unstable map](#fixed-unstable-map), [heap](#heap)
- [Moving and checks](#moving-and-checks)
- [Layout fingerprint](#layout-fingerprint)
- [Files](#files)

## Example

```cpp
#include "styx_collections.h"

#include <cstdio>

int main() {
  styx::mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 24 );
  namespace col = styx::col;

  col::hash_map<col::str_slice, int> counts( arena );
  col::str_slice                     text = "pear,fig,pear";
  while( text.size > 0 ) {
    const col::cut_res word = col::cut( text, ',' );
    counts[word.before] += 1;
    text = word.after;
  }

  col::string_builder out( arena );
  for( const auto &e : counts ) {
    out.append( e.key );
    out.append( ' ' );
    out.append_int( e.value );
    out.append( ';' );
  }
  std::printf( "%s\n", out.finish().data ); // pear 2;fig 1;
}
```

## The types

```cpp
template <class T> struct slice { T *data; usize count; };   // a view of elements
template <class T> struct fixed_array;                              // capacity fixed when made
template <class T, usize BlockBytes = 4096> struct block_array; // grows in blocks
template <class T> struct scan_array;                               // finds keys in a range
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

A `slice<T>` is a pointer and a count: it owns nothing, has no arena and never grows.

## Arrays

Arrays come in three kinds, by how they may grow. None ever moves an element, so pointers to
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
elements, or returns false when fewer are there. Both also have `clear()`, which ends all of
them. A block array keeps the blocks it no longer uses, and the
next pushes fill them again, so an array emptied and refilled in a loop takes memory only for
its largest fill. A block array's `operator[]` loads its directory first, so read everything
block by block, which is as fast as a contiguous array
([explorations/block_reads](../../explorations/block_reads/README.md)):

```cpp
for( usize k = 0; k < particles.blocks; ++k ) {
  for( particle &p : particles.block( k ) ) {
    ...
  }
}
```

## Scan array

A `scan_array<T>` is for finding the few entries with a key in some range among many, without
reading them all: the contacts that hit hard, the timers that are due. The key is the `fp32` that
an entry starts with.

```cpp
struct hit {
  fp32   speed; // the key
  uint32 a, b;
};
col::scan_array<hit> hits( arena );
hits.push( hit{ 3, a, b } );

col::scan_search<hit> s = hits.search( 2 ); // every hit of at least 2, in the array's order
while( const hit *h = s.next() ) {
  ...
}
s = hits.search( 2, 5 );         // from 2 to 5, both included
s = hits.search( -INFINITY, 2 ); // at most 2
```

It is the entries in blocks of 64, and the largest and smallest key of each block. A search sweeps
those and reads only the blocks that may hold something. Finding 10 of 50,000 entries takes
0.14 us, where reading them all takes 4 to 5. When most blocks hold something, as for a middle
range of keys that lie in no order, it is no faster than a plain array.

`push_all( values, n )` adds many at once, and is some 5 to 9 times faster than `push` for each.
`set( i, value )` changes an entry. `resize( n )` makes room for entries that are then written
straight into the blocks, each finished with `update_block( k )`; several threads can each fill
their own blocks that way. It grows as a block array does, so entries never move, and it too keeps
its blocks when emptied.

Keys that come from an `fp64` can fall just outside a range whose ends were rounded too: round the
ends outwards, or one right at an end can be missed. A key that is NaN is never found.

The figures are from [explorations/max_tree](../../explorations/max_tree/README.md), which also
tries a tree of largest keys. That is faster only among far more entries.

## Rings

Rings are arrays whose index wraps around: position i is slot i % capacity, and positions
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

## Text

Text is UTF-8, so every Unicode character fits and sizes are in bytes. A `str_slice` may point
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

### Operations

Operations on any `str_slice`, all free functions that never fail (positions past the end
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

## Hash map

The hash map keeps its entries (key and value) in insertion order, in blocks behind a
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
is in [benchmarks/simulation](../../benchmarks/simulation/README.md#the-map-simulations): building is
2-7 times faster, finds are faster on everything but MSVC's integer hits in cache (about level),
and iteration is 3-5 times faster in cache and far more beyond it, where the std map follows a
list of nodes scattered through memory.

## Fixed unstable map

The fixed unstable map is for entries that come and go for a long time, when the most there can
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

## Heap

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

When you know how many items there can be, use the `fixed_array`: a push and a pop then take about a
sixth less time.

## Moving and checks

The arrays, rings, maps, heap and builder can be moved, so a function can build one and return it;
the source is left empty, and no element moves, since they live in the arena. They can't be copied:
two would push into one buffer. Each holds an `arena_ref`, so, like any ref, it must not outlive a
move of its arena: make collections after their arena is where it will stay.

Under `STYX_MEM_CHECK`, indexing checks its bounds, a `str` made from a pointer and a size checks
for the zero, and the arrays, rings, maps and builder check that their arena hasn't been reset
under them. Besides the arenas, the collections need `<charconv>` (numbers) and `<cstring>`
(searching and comparing).

## Layout fingerprint

`col::layout_fingerprint()` is a compile-time hash of the layouts of the collections and of the
memory layer below them. Pass it when you dump a region that holds collections, so a later run
with other layouts refuses the dump. See
[regions and dumps](../memory/README.md#fixed-addresses-regions-and-dumps).

```cpp
const styx::mem::region_layout layout = { styx::col::layout_fingerprint(), my_version };
```

## Files

| File | What is in it |
|---|---|
| `collections.h` | includes all of the layer's headers, and the memory layer |
| `slice.h` | `slice<T>`, a view of elements |
| `array.h` | `fixed_array`, `block_array`, `view` |
| `heap.h` | `heap<T, Order>` |
| `scan_array.h`, `scan_array.inl` | `scan_array<T>`, `scan_search<T>` |
| `ring.h` | `ring_buffer`, `fifo_queue`, `block_ring` |
| `map.h`, `map.inl` | `hash_map`, `key_hash`, `copy_live` |
| `unstable_map.h`, `unstable_map.inl` | `fixed_unstable_map` |
| `str.h`, `str.inl` | `str_slice`, `str` and the operations on text |
| `string_builder.h`, `string_builder.inl` | `string_builder` |
| `layout.h` | the layer's layout fingerprint |
| `helpers/` | the shared internals, namespace `styx::col::helpers` |
