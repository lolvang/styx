#pragma once

namespace styx {
  namespace algo {
    namespace helpers {
      // The starts are counted two places on: summed, first[g + 1] is where group g begins, and
      // filling moves it to where g ends, so that first needs no second array.
      inline col::slice<uint32> make_counts( uint32 groups, mem::arena_ref arena ) {
        const usize n = usize( groups ) + 2;
        return { arena.push_array_zeroed<uint32>( n ), n };
      }

      inline col::slice<uint32> sum_counts( col::slice<uint32> counts, mem::arena_ref arena ) {
        for( usize g = 2; g < counts.count; ++g ) {
          counts[g] += counts[g - 1];
        }
        const uint32 total = counts[counts.count - 1];
        return { arena.push_array<uint32>( total ), total };
      }
    } // namespace helpers

    inline key_groups group_by_key(
      col::slice<const uint32> keys, uint32 groups, mem::arena_ref arena
    ) {
      const col::slice<uint32> counts = helpers::make_counts( groups, arena );
      for( usize i = 0; i < keys.count; ++i ) {
        if( keys[i] != no_group ) {
          ++counts[usize( keys[i] ) + 2];
        }
      }
      const col::slice<uint32> index = helpers::sum_counts( counts, arena );
      for( usize i = 0; i < keys.count; ++i ) {
        if( keys[i] != no_group ) {
          index[counts[usize( keys[i] ) + 1]++] = uint32( i );
        }
      }
      return { { counts.data, counts.count - 1 }, index };
    }

    inline key_groups edges_by_node(
      col::slice<const edge> edges, uint32 nodes, mem::arena_ref arena
    ) {
      const col::slice<uint32> counts = helpers::make_counts( nodes, arena );
      for( usize i = 0; i < edges.count; ++i ) {
        const edge e = edges[i];
        if( e.a != no_group ) {
          ++counts[usize( e.a ) + 2];
        }
        if( e.b != no_group ) {
          ++counts[usize( e.b ) + 2];
        }
      }
      const col::slice<uint32> index = helpers::sum_counts( counts, arena );
      for( usize i = 0; i < edges.count; ++i ) {
        const edge e = edges[i];
        if( e.a != no_group ) {
          index[counts[usize( e.a ) + 1]++] = uint32( i );
        }
        if( e.b != no_group ) {
          index[counts[usize( e.b ) + 1]++] = uint32( i );
        }
      }
      return { { counts.data, counts.count - 1 }, index };
    }
  } // namespace algo
} // namespace styx
