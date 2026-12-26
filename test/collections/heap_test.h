#pragma once
#include <type_traits>
#include <utility>

#include "../memory/arena_helpers.h" // fail_message

namespace styx {
  namespace heap_test {
    using namespace styx::col;
    using arena_test::fail_message;

    struct lowest {
      bool before( uint32 a, uint32 b ) const { return a < b; }
    };

    struct deepest {
      const fp64 *depth;
      bool        before( uint32 a, uint32 b ) const { return depth[a] > depth[b]; }
    };

    typedef heap<uint32, lowest>                       growing_heap;
    typedef heap<uint32, deepest, fixed_array<uint32>> fixed_heap;

    TEST_CASE( "col_heap_moves_but_doesnt_copy" ) {
      CHECK( !std::is_copy_constructible<growing_heap>::value );
      CHECK( std::is_nothrow_move_constructible<growing_heap>::value );
    }

    TEST_CASE( "col_heap_pops_in_order" ) {
      mem::fixed_arena a( 1 << 16 );
      growing_heap     h{ block_array<uint32>( a ) };
      const uint32     in[7] = { 5, 1, 4, 1, 9, 0, 6 }, out[7] = { 0, 1, 1, 4, 5, 6, 9 };
      for( uint32 v : in ) {
        h.push( v );
      }
      CHECK( h.count() == 7 );
      for( uint32 v : out ) {
        CHECK( h.top() == v );
        CHECK( h.pop() == v );
      }
      CHECK( h.count() == 0 );
    }

    // Pushes and pops in turn against a search for the lowest.
    TEST_CASE( "col_heap_matches_a_plain_version" ) {
      mem::fixed_arena a( 1 << 16 );
      growing_heap     h{ block_array<uint32>( a, 4096 ) };
      split_mix::Rng32 rng( 3 );
      uint32           plain[400], count = 0, wrong = 0;
      for( uint32 step = 0; step < 4000; ++step ) {
        const bool push = count == 0 || ( count < 400 && rng.next() % 100 < 52 );
        if( push ) {
          plain[count] = rng.next() % 1000;
          h.push( plain[count++] );
          continue;
        }
        uint32 at = 0;
        for( uint32 i = 1; i < count; ++i ) {
          at = plain[i] < plain[at] ? i : at;
        }
        wrong += h.pop() != plain[at] ? 1 : 0;
        plain[at] = plain[--count];
      }
      CHECK( wrong == 0 );
      CHECK( h.count() == count );
    }

    // Items that are indices, on a fixed array, put in place at once; then the top's key lowered.
    TEST_CASE( "col_heap_settles_after_its_keys_change" ) {
      mem::fixed_arena a( 1 << 16 );
      fp64             depth[6] = { 2, 7, 1, 8, 3, 5 };
      fixed_heap       h( fixed_array<uint32>( a, 6 ), deepest{ depth } );
      for( uint32 i = 0; i < 6; ++i ) {
        h.items.push( i );
      }
      h.settle();
      CHECK( h.top() == 3 );
      depth[3] = 4;
      h.settle_top();
      const uint32 out[6] = { 1, 5, 3, 4, 0, 2 };
      for( uint32 v : out ) {
        CHECK( h.pop() == v );
      }
    }

#if defined( STYX_MEM_CHECK )
    TEST_CASE( "col_heap_checks_an_empty_top" ) {
      mem::fixed_arena a( 1 << 16 );
      growing_heap     h{ block_array<uint32>( a ) };
      h.push( 1 );
      h.pop();
      CHECK( fail_message( [&] { h.top(); } ).find( "out of range" ) != std::string::npos );
    }
#endif
  } // namespace heap_test
} // namespace styx
