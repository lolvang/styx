#pragma once
#include "../collections/slice.h"
#include "../memory/arena.h"
#include "../types/types.h"

namespace styx {
  namespace algo {
    // The key of an item that goes in no group.
    constexpr uint32 no_group = 0xffffffffu;

    // Items grouped by a key: those of group g are index[first[g]] up to index[first[g + 1]], in
    // increasing order.
    //
    //   const algo::key_groups by_vertex = algo::group_by_key( { corners, n }, vertices, scratch );
    //   for( uint32 k = by_vertex.first[v]; k < by_vertex.first[v + 1]; ++k ) {
    //     by_vertex.index[k]; // a corner at vertex v
    //   }
    //
    // index is also the items sorted by key, equal keys in their own order.
    struct key_groups {
      col::slice<uint32> first; // one more than there are groups
      col::slice<uint32> index; // every item but those in no group
    };

    // Groups the items 0 .. keys.count - 1 by a counting sort. Each key is below `groups`, or
    // no_group to leave the item out. The arena holds 4 bytes per item in a group and per group.
    key_groups group_by_key( col::slice<const uint32> keys, uint32 groups, mem::arena_ref arena );

    // Two nodes that belong together: bodies in contact, vertices of an edge.
    struct edge {
      uint32 a, b;
    };

    // The edges at each node: every edge is listed at both its ends, twice at a node joined to
    // itself. An end that is no_group is left out, the other one still listed.
    key_groups edges_by_node( col::slice<const edge> edges, uint32 nodes, mem::arena_ref arena );

    // The same when all ends are among `of`, in rising order, such as the few awake bodies of a
    // large world. Only first[i] and first[i + 1] for those i are set, and the others not read.
    key_groups edges_by_node(
      col::slice<const edge> edges, uint32 nodes, col::slice<const uint32> of, mem::arena_ref arena
    );
  } // namespace algo
} // namespace styx

#include "key_groups.inl"
