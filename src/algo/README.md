# Algorithms

`styx::algo` holds algorithms on indices, keys and graphs: union-find, grouping by a small key,
and sorts. Their results are arrays from an arena the caller gives (see
[memory](../memory/README.md)). SIMD work over the elements themselves is in
[batch](../batch/README.md), and containers that live on and change are in
[collections](../collections/README.md).

Include `src/algo/algo.h` or the single header `single_headers/styx_algo.h`. The layer builds on
[types](../README.md#types), [base](../README.md#base), [os](../os/README.md),
[memory](../memory/README.md), [collections](../collections/README.md) and
[util](../util/README.md).

```cpp
#include "styx_algo.h"
#include <cstdio>

using namespace styx;

int main() {
  mem::fixed_arena scratch( 64 * 1024 );

  // Five bodies and two joints: which bodies are connected?
  algo::disjoint_sets s = algo::make_disjoint_sets( 5, scratch );
  algo::join( s, 0, 3 );
  algo::join( s, 4, 3 );
  algo::flatten( s );
  for( uint32 i = 0; i < 5; ++i ) {
    printf( "body %u is in set %u\n", i, s.root[i] ); // 0 1 2 0 0
  }
}
```

## Union-find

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

When only a few elements matter, such as the awake bodies of a large world, `make_disjoint_sets` and
`flatten` take a list of them and never touch the others. So does `edges_by_node` below.

## Grouping by key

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

## Sorting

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

## Files

| File | What it holds |
|---|---|
| `algo.h` | includes the three below |
| `disjoint_sets.h`, `.inl` | union-find |
| `key_groups.h`, `.inl` | grouping items by key, and the edges at each node of a graph |
| `sort.h`, `.inl` | the four sorts and `radix_key` |
