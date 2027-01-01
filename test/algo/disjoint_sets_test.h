#pragma once

namespace styx {
  namespace disjoint_sets_test {
    // The roots by the slow way: every element of the higher set renamed at each join.
    inline bool plain_join( uint32 *name, uint32 count, uint32 a, uint32 b ) {
      const uint32 na = name[a], nb = name[b];
      if( na == nb ) {
        return false;
      }
      const uint32 from = na < nb ? nb : na, to = na < nb ? na : nb;
      for( uint32 i = 0; i < count; ++i ) {
        name[i] = name[i] == from ? to : name[i];
      }
      return true;
    }

    TEST_CASE( "algo_disjoint_sets_join_and_name_by_the_lowest" ) {
      mem::fixed_arena    a( 1 << 16 );
      algo::disjoint_sets s = algo::make_disjoint_sets( 6, a );
      for( uint32 i = 0; i < 6; ++i ) {
        CHECK( algo::find( s, i ) == i );
      }
      CHECK( algo::join( s, 5, 3 ) );
      CHECK( algo::join( s, 1, 2 ) );
      CHECK( algo::join( s, 2, 5 ) );
      CHECK_FALSE( algo::join( s, 3, 1 ) ); // a loop
      CHECK_FALSE( algo::join( s, 4, 4 ) );
      algo::flatten( s );
      const uint32 expected[6] = { 0, 1, 1, 1, 4, 1 };
      for( uint32 i = 0; i < 6; ++i ) {
        CHECK( s.root[i] == expected[i] );
      }
    }

    TEST_CASE( "algo_disjoint_sets_of_nothing" ) {
      mem::fixed_arena    a( 1 << 16 );
      algo::disjoint_sets s = algo::make_disjoint_sets( 0, a );
      algo::flatten( s );
      CHECK( s.root.count == 0 );
    }

    // Random joins against the slow way, from mostly apart to one set, joining on after a flatten.
    TEST_CASE( "algo_disjoint_sets_match_a_plain_version" ) {
      mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 26 );
      split_mix::Rng32   rng( 7 );
      uint32             wrong = 0;
      for( uint32 round = 0; round < 200; ++round ) {
        const usize         base  = arena.pos();
        const uint32        count = 1 + rng.next() % 60;
        const uint32        joins = rng.next() % ( 2 * count );
        algo::disjoint_sets s     = algo::make_disjoint_sets( count, arena );
        uint32             *name  = arena.push_array<uint32>( count );
        for( uint32 i = 0; i < count; ++i ) {
          name[i] = i;
        }
        for( uint32 k = 0; k < joins; ++k ) {
          const uint32 a = rng.next() % count, b = rng.next() % count;
          wrong += algo::join( s, a, b ) != plain_join( name, count, a, b ) ? 1 : 0;
          if( k == joins / 2 ) {
            algo::flatten( s );
          }
        }
        for( uint32 i = 0; i < count; ++i ) {
          wrong += algo::find( s, i ) != name[i] ? 1 : 0;
        }
        algo::flatten( s );
        for( uint32 i = 0; i < count; ++i ) {
          wrong += s.root[i] != name[i] ? 1 : 0;
        }
        arena.pop( arena.pos() - base );
      }
      CHECK( wrong == 0 );
    }

    // With only some of the elements listed, those are joined as with all of them, and the others'
    // places are never written.
    TEST_CASE( "algo_disjoint_sets_of_some_elements" ) {
      mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 26 );
      split_mix::Rng32   rng( 19 );
      uint32             wrong = 0;
      for( uint32 round = 0; round < 200; ++round ) {
        const usize  base  = arena.pos();
        const uint32 count = 1 + rng.next() % 60;
        uint32      *of    = arena.push_array<uint32>( count );
        uint32       some  = 0;
        for( uint32 i = 0; i < count; ++i ) {
          if( rng.next() % 3 == 0 ) {
            of[some++] = i;
          }
        }
        const usize mark = arena.pos();
        std::memset( arena.push_array<uint32>( count ), 0xCD, count * sizeof( uint32 ) );
        arena.pop( arena.pos() - mark );
        algo::disjoint_sets part = algo::make_disjoint_sets( count, { of, some }, arena );
        algo::disjoint_sets all  = algo::make_disjoint_sets( count, arena );
        for( uint32 k = 0; k < some; ++k ) {
          const uint32 a = of[rng.next() % some], b = of[rng.next() % some];
          wrong += algo::join( part, a, b ) != algo::join( all, a, b ) ? 1 : 0;
        }
        algo::flatten( part, { of, some } );
        algo::flatten( all );
        for( uint32 i = 0, at = 0; i < count; ++i ) {
          const bool listed = at < some && of[at] == i;
          wrong += part.root[i] != ( listed ? all.root[i] : 0xCDCDCDCDu ) ? 1 : 0;
          at += listed ? 1 : 0;
        }
        arena.pop( arena.pos() - base );
      }
      CHECK( wrong == 0 );
    }

    // Each element pointing at the one before it is the longest way there is. Without shortening
    // it, asking for every root would take 2 * 10^10 steps.
    TEST_CASE( "algo_disjoint_sets_shorten_a_long_chain" ) {
      constexpr uint32    count = 200000;
      mem::growing_arena  arena( 1 << 20, 1 << 20, 1 << 26 );
      algo::disjoint_sets s = algo::make_disjoint_sets( count, arena );
      for( uint32 i = count - 1; i > 0; --i ) {
        s.root[i] = i - 1;
      }
      uint32 wrong = 0;
      for( uint32 i = count; i-- > 0; ) {
        wrong += algo::find( s, i ) != 0 ? 1 : 0;
      }
      CHECK( wrong == 0 );
    }
  } // namespace disjoint_sets_test
} // namespace styx
