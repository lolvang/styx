#pragma once
#include "../memory/arena.h"
#include "../memory/copy.h"
#include "../memory/set.h"
#include "../types/types.h"
#include "../util/random.h"

namespace styx {
  namespace algo {
    // Sorts, by what is known of the items:
    //
    //   insertion_sort        almost in order already, or few items (up to about 30)
    //   quick_sort            anything else, by any comparison
    //   radix_sort            many items by a number: time linear in the count
    //   radix_sort_in_place   the same with no memory to spare
    //
    // For whole numbers below a small bound, group_by_key is a counting sort that also gives where
    // each key starts. Only radix_sort takes memory, and gives it back.
    //
    // The first two compare items through a struct that the caller gives:
    //
    //   struct by_distance {
    //     const fp64 *distance;
    //     bool before( uint32 a, uint32 b ) const {
    //       return distance[a] != distance[b] ? distance[a] < distance[b] : a < b;
    //     }
    //   };
    //   algo::quick_sort( indices, count, by_distance{ distance } );
    //
    // before() must be false for two equal items, and no key may be NaN. All of them do the
    // same steps on every machine, so the result is the same everywhere.

    // Moves each item back past those it comes before. Linear when every item is close to its
    // place, but quadratic for many items in no order. Equal items keep their order.
    template <class T, class Order>
    void insertion_sort( T *items, usize count, const Order &order );

    // About n log2 n steps on average, in whatever order the items come: each pivot is the middle
    // one of three picked by `random`, whose default starts the same every time, so runs repeat
    // exactly. Short pieces go to insertion_sort. Equal items don't keep their order, so end the
    // comparison with something that tells them apart where it matters, as the index above.
    template <class T, class Order>
    void quick_sort(
      T *items, usize count, const Order &order, split_mix::Rng64 random = split_mix::Rng64( 1 )
    );

    // Sorts by a uint32 or uint64 key of each item, 8 bits at a time; equal keys keep their order:
    //
    //   struct distance_key {
    //     const fp64 *distance;
    //     uint64 key( uint32 i ) const { return algo::radix_key( distance[i] ); }
    //   };
    //   algo::radix_sort( indices, count, distance_key{ distance }, scratch );
    //
    // Only the bits from the lowest to the highest in which the keys differ count, so keys in a
    // narrow range are cheaper. The key is asked for once per item and 8 bits, so keep it in the
    // item where there are many. scratch holds a copy of the items while it runs.
    //
    // Items of 16 bytes by a random fp64, against quick_sort: 1.3 times as fast for 64 items, 4
    // times for 1,000 and 7 for a million; a random uint32 in 8 bytes, 2.4, 9 and 19 times. Nearly
    // in order, quick_sort is faster up to a few hundred (Zen 5, v3, clang).
    template <class T, class ByKey>
    void radix_sort( T *items, usize count, const ByKey &by, mem::arena_ref scratch );

    // The same with no memory but up to 32 KB of stack, highest digit first: equal keys don't keep
    // their order, and it takes 2 to 6 times as long as radix_sort from a few hundred items on.
    // From about 1,000 items it is about twice as fast as quick_sort.
    template <class T, class ByKey>
    void radix_sort_in_place( T *items, usize count, const ByKey &by );

    // A float as a whole number that sorts the same way, for the radix sorts: negative numbers
    // first, and -0 just before 0.
    uint32 radix_key( fp32 v );
    uint64 radix_key( fp64 v );
  } // namespace algo
} // namespace styx

#include "sort.inl"
