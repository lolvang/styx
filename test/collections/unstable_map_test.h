#pragma once
#include <cstdint>
#include <unordered_map>
#include <utility>

#include "map_test.h" // same_hash_key

namespace styx {
  namespace unstable_map_test {
    using namespace styx::col;
    using map_test::same_hash_key;

    TEST_CASE( "col_unstable_map_basics" ) {
      mem::fixed_arena                a( 1 << 20 );
      fixed_unstable_map<int, double> m( a, 3 );
      CHECK( m.cap == 3 );
      CHECK( m.count == 0 );
      CHECK( m.find( 1 ) == nullptr );
      CHECK( !m.erase( 1 ) );
      CHECK( m.begin() == m.end() );

      fixed_unstable_map<int, double>::insert_res r = m.insert( 7, 1.5 );
      CHECK( r.inserted );
      CHECK( *r.value == 1.5 );
      r = m.insert( 7, 2.5 ); // there already: unchanged
      CHECK( !r.inserted );
      CHECK( *r.value == 1.5 );
      m[8] += 4.0; // added as 0, then 4
      CHECK( *m.find( 8 ) == 4.0 );
      CHECK( m.insert( -1, 3.0 ).inserted );
      CHECK( m.contains( -1 ) );
      CHECK( !m.contains( 0 ) );

      // full: a new key doesn't fit, one that is there is still found
      CHECK( m.count == 3 );
      r = m.try_insert( 9, 1.0 );
      CHECK( r.value == nullptr );
      CHECK( !r.inserted );
      CHECK( *m.try_insert( 8, 0.0 ).value == 4.0 );
      CHECK( m[7] == 1.5 );
      CHECK_THROWS_AS( m.insert( 9, 1.0 ), styx_test_mem_fail );
      CHECK_THROWS_AS( m[9], styx_test_mem_fail );
      CHECK( m.count == 3 );

      CHECK( m.erase( 8 ) );
      CHECK( !m.erase( 8 ) );
      CHECK( m.insert( 9, 9.0 ).inserted );
      double sum = 0;
      for( const fixed_unstable_map<int, double>::entry &e : m ) {
        sum += e.value;
      }
      CHECK( sum == 1.5 + 3.0 + 9.0 );
      m.clear();
      CHECK( m.count == 0 );
      CHECK( m.find( 7 ) == nullptr );
      CHECK( m.begin() == m.end() );
    }

    // A map with no room is usable and always full.
    TEST_CASE( "col_unstable_map_without_room" ) {
      mem::fixed_arena             a( 1 << 16 );
      fixed_unstable_map<int, int> m( a, 0 );
      CHECK( m.find( 1 ) == nullptr );
      CHECK( m.try_insert( 1, 1 ).value == nullptr );
      CHECK( !m.erase( 1 ) );
      CHECK( m.begin() == m.end() );
    }

    TEST_CASE( "col_unstable_map_memory" ) {
      typedef fixed_unstable_map<uint64, uint32> map_t;
      const usize                                caps[7] = { 0, 1, 3, 4, 96, 97, 5000 };
      for( uint32 k = 0; k < 7; ++k ) {
        mem::growing_arena a( 1 << 16, 1 << 16, 1 << 26 );
        map_t              m( a, caps[k] );
        const usize        slots = m.mask + 1;
        CHECK( ( slots & m.mask ) == 0 );
        CHECK( slots * 3 >= caps[k] * 4 );
        CHECK( ( slots == 4 || slots * 3 < caps[k] * 8 ) );
        CHECK( a.pos() == slots * ( sizeof( map_t::entry ) + 4 ) );
      }
    }

    // Every key with the same hash: one long run of slots, erased from anywhere in it.
    TEST_CASE( "col_unstable_map_colliding_keys" ) {
      mem::fixed_arena                       a( 1 << 20 );
      fixed_unstable_map<same_hash_key, int> m( a, 24 );
      for( int first = 0; first < 24; ++first ) {
        for( int i = 0; i < 24; ++i ) {
          m.insert( same_hash_key{ i }, i * 10 );
        }
        CHECK( m.erase( same_hash_key{ first } ) );
        CHECK( m.erase( same_hash_key{ ( first + 5 ) % 24 } ) );
        int wrong = 0;
        for( int i = 0; i < 24; ++i ) {
          const int *v    = m.find( same_hash_key{ i } );
          const bool gone = i == first || i == ( first + 5 ) % 24;
          wrong += gone ? v != nullptr : v == nullptr || *v != i * 10;
        }
        CHECK( wrong == 0 );
        m.clear();
      }
    }

    // Random inserts and erases against std::unordered_map, near empty to full, with the slots
    // checked to hold the live entries and nothing else; the arena takes nothing after the start.
    TEST_CASE( "col_unstable_map_against_std" ) {
      mem::growing_arena a( 1 << 16, 1 << 16, 1 << 26 );
      split_mix::Rng32   rng( 9 );
      uint32             wrong = 0;
      for( uint32 round = 0; round < 12; ++round ) {
        const usize                        cap = 1 + round * 9; // up to 100, some 3/4 full
        fixed_unstable_map<uint32, uint32> m( a, cap );
        std::unordered_map<uint32, uint32> s;
        const usize                        taken = a.pos();
        const uint32                       keys  = uint32( cap ) * 2;
        for( uint32 k = 0; k < 8000; ++k ) {
          const uint32 key = rng.next() % keys;
          if( rng.next() % 5 < 2 ) {
            wrong += m.erase( key ) != ( s.erase( key ) == 1 );
          } else {
            const bool there = s.count( key ) == 1, fits = there || s.size() < cap;
            const fixed_unstable_map<uint32, uint32>::insert_res r = m.try_insert( key, k );
            wrong += r.inserted != ( fits && !there );
            wrong += ( r.value != nullptr ) != fits;
            if( fits ) {
              s.insert( { key, k } );
              wrong += *r.value != s[key];
            }
          }
          wrong += m.count != s.size();
          if( k % 40 == 0 ) {
            usize live = 0;
            for( const fixed_unstable_map<uint32, uint32>::entry &e : m ) {
              wrong += s.count( e.key ) != 1 || s[e.key] != e.value;
              ++live;
            }
            wrong += live != s.size();
            for( uint32 i = 0; i < keys; ++i ) {
              const uint32 *v = m.find( i );
              wrong += ( v != nullptr ) != ( s.count( i ) == 1 );
            }
          }
        }
        wrong += a.pos() != taken;
      }
      CHECK( wrong == 0 );
    }

    TEST_CASE( "col_unstable_map_move" ) {
      mem::fixed_arena             a( 1 << 16 );
      fixed_unstable_map<int, int> m( a, 8 );
      m.insert( 1, 10 );
      fixed_unstable_map<int, int> n( std::move( m ) );
      CHECK( *n.find( 1 ) == 10 );
      CHECK( m.count == 0 );
      CHECK( m.find( 1 ) == nullptr );
      CHECK( m.try_insert( 1, 1 ).value == nullptr );
      CHECK( m.begin() == m.end() );
      m.clear();
      m = std::move( n );
      CHECK( *m.find( 1 ) == 10 );
      CHECK( n.count == 0 );
    }

    // The tests define STYX_MEM_CHECK: a map used after its arena was reset is reported.
    TEST_CASE( "col_unstable_map_reset_check" ) {
      mem::fixed_arena             a( 1 << 16 );
      fixed_unstable_map<int, int> m( a, 8 );
      m.insert( 1, 10 );
      a.reset();
      CHECK_THROWS_AS( m.find( 1 ), styx_test_mem_fail );
      CHECK_THROWS_AS( m.insert( 2, 2 ), styx_test_mem_fail );
    }
  } // namespace unstable_map_test
} // namespace styx
