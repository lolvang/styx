#pragma once
#include "../collections/slice.h"
#include "../memory/arena.h"
#include "../types/types.h"

namespace styx {
  namespace algo {
    // Union-find: the elements 0 .. count - 1 in sets, each alone at first, joined two sets at a
    // time. For bodies connected by joints or contacts, or faces across edges:
    //
    //   algo::disjoint_sets s = algo::make_disjoint_sets( body_count, scratch );
    //   for( each joint ) {
    //     algo::join( s, a, b );
    //   }
    //   algo::flatten( s ); // s.root[i] now names i's set
    //
    // A set is named by its root, the lowest index in it, so the names don't depend on the order
    // of the joins.
    struct disjoint_sets {
      // An element of the same set with a lower index, or the element itself at the root. After
      // flatten, and until the next join, the root of every element.
      col::slice<uint32> root;
    };

    // `count` elements, each a set of its own, 4 bytes each from the arena.
    disjoint_sets make_disjoint_sets( uint32 count, mem::arena_ref arena );

    // The same when only the elements in `of` will be asked for or joined, such as the few awake
    // bodies of a large world: the others' places are left as they were in the arena, not read or
    // written. Give flatten the same ones.
    disjoint_sets make_disjoint_sets(
      uint32 count, col::slice<const uint32> of, mem::arena_ref arena
    );

    // The root of i's set. Shortens the way there for later calls, so it writes to s.
    uint32 find( disjoint_sets &s, uint32 i );

    // Joins the sets of a and b. False when they were one set already: the pair closes a loop.
    bool join( disjoint_sets &s, uint32 a, uint32 b );

    // Makes s.root[i] the root of i's set for every i, in one pass.
    void flatten( disjoint_sets &s );

    // The same for the elements in `of`, in rising order.
    void flatten( disjoint_sets &s, col::slice<const uint32> of );
  } // namespace algo
} // namespace styx

#include "disjoint_sets.inl"
