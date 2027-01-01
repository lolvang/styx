#pragma once

namespace styx {
  namespace algo {
    inline disjoint_sets make_disjoint_sets( uint32 count, mem::arena_ref arena ) {
      disjoint_sets s = { { arena.push_array<uint32>( count ), count } };
      for( uint32 i = 0; i < count; ++i ) {
        s.root[i] = i;
      }
      return s;
    }

    inline disjoint_sets make_disjoint_sets(
      uint32 count, col::slice<const uint32> of, mem::arena_ref arena
    ) {
      disjoint_sets s = { { arena.push_array<uint32>( count ), count } };
      for( const uint32 i : of ) {
        s.root[i] = i;
      }
      return s;
    }

    // Path halving: every other element on the way is pointed at its grandparent, which keeps a
    // way of n joins to about log n steps over many calls.
    //
    // It writes also where nothing changes. To test for that first is up to a quarter faster when
    // most are at their root, but takes up to 1.8 times as long when sets of all sizes are mixed,
    // as the CPU then often guesses the test wrong.
    inline uint32 find( disjoint_sets &s, uint32 i ) {
      const col::slice<uint32> root = s.root;
      while( root[i] != i ) {
        root[i] = root[root[i]];
        i       = root[i];
      }
      return i;
    }

    inline bool join( disjoint_sets &s, uint32 a, uint32 b ) {
      const uint32 ra = find( s, a ), rb = find( s, b );
      if( ra == rb ) {
        return false;
      }
      if( ra < rb ) {
        s.root[rb] = ra;
      } else {
        s.root[ra] = rb;
      }
      return true;
    }

    // An element points at itself or a lower index, whose root is known by the time it is reached.
    inline void flatten( disjoint_sets &s ) {
      const col::slice<uint32> root = s.root;
      for( uint32 i = 0; i < root.count; ++i ) {
        root[i] = root[root[i]];
      }
    }

    inline void flatten( disjoint_sets &s, col::slice<const uint32> of ) {
      const col::slice<uint32> root = s.root;
      for( const uint32 i : of ) {
        root[i] = root[root[i]];
      }
    }
  } // namespace algo
} // namespace styx
