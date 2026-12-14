#pragma once
#include <type_traits>
#include <utility>

#include "../memory/arena_test.h" // fail_message, k_page

namespace styx {
  namespace ring_test {
    using namespace styx::col;
    using arena_test::fail_message;

    TEST_CASE( "col_rings_move_but_dont_copy" ) {
      CHECK( !std::is_copy_constructible<ring_buffer<int>>::value );
      CHECK( !std::is_copy_constructible<fifo_queue<int>>::value );
      CHECK( !std::is_copy_constructible<block_ring<int>>::value );
      CHECK( std::is_nothrow_move_constructible<ring_buffer<int>>::value );
      CHECK( std::is_nothrow_move_constructible<fifo_queue<int>>::value );
      CHECK( std::is_nothrow_move_constructible<block_ring<int>>::value );
    }

    TEST_CASE( "col_ring_buffer_wraps_its_index" ) {
      mem::fixed_arena a( 1 << 16 );
      ring_buffer<int> r( a, 5 ); // rounded up to 8 slots
      CHECK( r.cap == 8 );
      CHECK( r.mask == 7 );
      for( int i = 0; i < 8; ++i ) {
        r[std::size_t( i )] = i;
      }
      CHECK( &r[8] == &r[0] ); // position 8 is slot 0 again
      CHECK( r[13] == 5 );
      r[21] = 100; // slot 5
      CHECK( r[5] == 100 );
      ring_buffer<int> empty( a, 0 );
      CHECK( empty.cap == 0 );
      CHECK( empty.data == nullptr );
      ring_buffer<int> m( std::move( r ) );
      CHECK( m[5] == 100 );
      CHECK( r.cap == 0 );
    }

    TEST_CASE( "col_fifo_queue_first_in_first_out" ) {
      mem::fixed_arena a( 1 << 16 );
      fifo_queue<int>  q( a, 4 );
      CHECK( q.empty() );
      CHECK( q.front() == nullptr );
      CHECK( q.back() == nullptr );
      // Many laps: the positions only grow, the slots wrap.
      int pushed = 0, popped = 0;
      for( int round = 0; round < 100; ++round ) {
        while( q.count() < 4 ) {
          q.push( pushed++ );
        }
        CHECK( q.try_push( -1 ) == nullptr );
        CHECK( *q.front() == popped );
        CHECK( *q.back() == pushed - 1 );
        CHECK( q[1] == popped + 1 );
        const std::size_t n = std::size_t( round % 3 + 1 );
        CHECK( q.pop( n ) );
        popped += int( n );
      }
      CHECK( q.next == std::size_t( pushed ) );
      CHECK( q.first == std::size_t( popped ) );
      CHECK( !q.pop( 5 ) ); // fewer are there: nothing changes
      CHECK( q.first == std::size_t( popped ) );
      while( q.count() < 4 ) {
        q.push( pushed++ );
      }
      CHECK( fail_message( [&]() { q.push( 0 ); } ).find( "styx: fifo_queue full" ) == 0 );
      fifo_queue<int> m( std::move( q ) );
      CHECK( m.count() == 4 );
      CHECK( *m.front() == popped );
      CHECK( q.empty() );
      m.clear();
      CHECK( m.empty() );
      fifo_queue<int> none( a, 0 );
      CHECK( none.try_push( 1 ) == nullptr );
    }

    TEST_CASE( "col_block_ring_blocks_in_order" ) {
      mem::fixed_arena a( 1 << 16 );
      block_ring<int>  r( a, 10 );
      int             *b0 = r.try_push( 4 ); // positions 0 .. 4
      int             *b1 = r.try_push( 4 ); // 4 .. 8
      CHECK( b0 == r.data );
      CHECK( b1 == r.data + 4 );
      CHECK( r.next == 8 );
      CHECK( r.try_push( 3 ) == nullptr ); // 2 left before the end, and the start is in use
      r.release( 4 );                      // b0 ends
      int *b2 = r.try_push( 3 );           // would cross the end: the next lap, positions 10 .. 13
      CHECK( b2 == r.data );
      CHECK( r.next == 13 );
      CHECK( r.used() == 9 ); // b1, the 2 skipped elements and b2
      CHECK( r.try_push( 2 ) == nullptr );
      r.release( 10 );           // b1 and the skipped ones end
      int *b3 = r.try_push( 7 ); // 13 .. 20, up to the end
      CHECK( b3 == r.data + 3 );
      CHECK( r.next == 20 );
      r.release( 20 ); // everything ends; a block may then start anywhere
      int *b4 = r.try_push( 10 );
      CHECK( b4 == r.data );
      CHECK( r.used() == 10 );
      CHECK( r.try_push( 11 ) == nullptr ); // larger than the ring
      r.clear();
      CHECK( r.used() == 0 );
      // Nothing kept, and the block doesn't fit before the end: the skipped elements don't count.
      r.try_push( 6 );
      r.clear();
      CHECK( r.try_push( 10 ) == r.data );
      CHECK( fail_message( [&]() { r.push( 1 ); } ).find( "styx: block_ring full" ) == 0 );
      block_ring<int> m( std::move( r ) );
      CHECK( m.used() == 10 );
      CHECK( r.data == nullptr );
      block_ring<int> none( a, 0 );
      CHECK( none.try_push( 1 ) == nullptr );
    }

    // The use it was made for: blocks that die in the order they were made, each block kept in
    // a fifo_queue until it is released, the elements reading back as written.
    struct block {
      std::size_t start;
      std::size_t count;
    };

    TEST_CASE( "col_block_ring_with_a_queue_of_blocks" ) {
      mem::fixed_arena  a( 1 << 20 );
      block_ring<int>   r( a, 100 );
      fifo_queue<block> blocks( a, 128 );
      xor_shift::Rng32  rng( 7 );
      int               value = 0, expect = 0;
      bool              ok = true;
      for( int step = 0; step < 5000; ++step ) {
        const std::size_t n = std::size_t( rng.drand( 1, 20.999 ) );
        int              *b = r.try_push( n );
        if( b == nullptr ) { // full: the oldest block is read back and released
          const block old = *blocks.front();
          blocks.pop();
          for( std::size_t k = 0; k < old.count; ++k ) {
            ok = ok && r.data[( old.start + k ) % r.cap] == expect++;
          }
          r.release( blocks.empty() ? r.next : blocks.front()->start );
          continue;
        }
        const std::size_t start = r.next - n;
        ok = ok && ( blocks.empty() || start >= blocks.back()->start + blocks.back()->count );
        ok = ok && b == r.data + start % r.cap; // contiguous, where the position says
        blocks.push( block{ start, n } );
        for( std::size_t k = 0; k < n; ++k ) {
          b[k] = value++;
        }
      }
      CHECK( ok );
      CHECK( expect > 4000 );
    }
  } // namespace ring_test
} // namespace styx
