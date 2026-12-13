#pragma once
#include <cstdint>
#include <type_traits>
#include <utility>

#include "../memory/arena_test.h" // fail_message, k_page

namespace styx {
  namespace array_test {
    using namespace styx::col;
    using arena_test::fail_message;
    using arena_test::k_page;

    struct item {
      int    id;
      double value;
    };

    struct alignas( 128 ) wide {
      unsigned char bytes[128];
    };

    TEST_CASE( "col_arrays_move_but_dont_copy" ) {
      CHECK( !std::is_copy_constructible<fixed_array<int>>::value );
      CHECK( !std::is_copy_assignable<fixed_array<int>>::value );
      CHECK( !std::is_copy_constructible<block_array<int>>::value );
      CHECK( !std::is_copy_assignable<block_array<int>>::value );
      CHECK( std::is_nothrow_move_constructible<fixed_array<int>>::value );
      CHECK( std::is_nothrow_move_assignable<fixed_array<int>>::value );
      CHECK( std::is_nothrow_move_constructible<block_array<int>>::value );
      CHECK( std::is_nothrow_move_assignable<block_array<int>>::value );
    }

    // A function makes an array and returns it; the elements stay where they were pushed.
    inline fixed_array<int> squares( mem::arena_ref a, int n ) {
      fixed_array<int> f( a, std::size_t( n ) );
      for( int i = 0; i < n; ++i ) {
        f.push( i * i );
      }
      return f;
    }
    inline block_array<int, 256> evens( mem::arena_ref a, int n ) {
      block_array<int, 256> b( a );
      for( int i = 0; i < n; ++i ) {
        b.push( 2 * i );
      }
      return b;
    }

    TEST_CASE( "col_arrays_move" ) {
      mem::fixed_arena a( 1 << 16 );
      fixed_array<int> f = squares( a, 10 );
      CHECK( f.count == 10 );
      CHECK( f[9] == 81 );
      fixed_array<int> g( std::move( f ) );
      CHECK( g[3] == 9 );
      CHECK( f.data == nullptr );
      CHECK( f.count == 0 );
      CHECK( f.try_push( 1 ) == nullptr ); // the source is empty: no room
      fixed_array<int> h( a, 2 );
      h = std::move( g );
      CHECK( h.count == 10 );
      CHECK( g.count == 0 );
      h = std::move( h ); // moving to itself changes nothing
      CHECK( h.count == 10 );
      CHECK( fail_message( [&]() { h.push( 0 ); } ).find( "styx: fixed_array full" ) == 0 );

      block_array<int, 256> b = evens( a, 200 );
      CHECK( b.count == 200 );
      int                  *first = &b[0];
      block_array<int, 256> c( std::move( b ) );
      CHECK( &c[0] == first );
      CHECK( c[199] == 398 );
      CHECK( b.count == 0 );
      CHECK( b.dir == nullptr );
      b.push( 5 ); // the source starts over with blocks of its own
      CHECK( b[0] == 5 );
      CHECK( c[0] == 0 );
      block_array<int, 256> d( a );
      d = std::move( c );
      CHECK( d.count == 200 );
      d.push( 400 );
      CHECK( d[200] == 400 );
    }

    TEST_CASE( "col_fixed_array" ) {
      mem::fixed_arena  a( 4096 );
      fixed_array<item> f( a, 10 );
      CHECK( f.count == 0 );
      CHECK( f.cap == 10 );
      CHECK( a.pos() == 10 * sizeof( item ) ); // the capacity is taken at once
      for( int i = 0; i < 10; ++i ) {
        item *p = f.push( item{ i, i * 0.5 } );
        CHECK( p == f.data + i );
      }
      CHECK( f[9].id == 9 );
      CHECK( f[3].value == 1.5 );
      CHECK( f.try_push( item{ 10, 0.0 } ) == nullptr );
      CHECK(
        fail_message( [&]() { f.push(); } ).find( "styx: fixed_array full: capacity 10" ) == 0
      );
      CHECK(
        fail_message( [&]() { (void)f[10]; } ).find( "styx: fixed_array: index 10 out of range" ) ==
        0
      );
      int sum = 0;
      for( const item &e : f ) {
        sum += e.id;
      }
      CHECK( sum == 45 );
      const slice<item> v = view( f );
      CHECK( v.data == f.data );
      CHECK( v.count == 10 );
      f.count = 0; // empties it, keeping the capacity
      CHECK( f.try_push( item{ 7, 0.0 } ) == f.data );

      // Elements written into data directly, then counted.
      f.data[1] = item{ 8, 0.0 };
      f.count   = 2;
      CHECK( f[1].id == 8 );

      // Many fixed arrays share one arena.
      fixed_array<std::uint32_t> x( a, 3 );
      fixed_array<std::uint32_t> y( a, 5 );
      x.push( 1 );
      y.push( 2 );
      CHECK( y.data == x.data + 3 );
      CHECK( x[0] == 1 );
      CHECK( y[0] == 2 );

      fixed_array<wide> w( a, 2 );
      CHECK( arena_test::aligned( w.push(), 128 ) );
      fixed_array<int> none( a, 0 );
      CHECK( none.try_push( 1 ) == nullptr );
    }

    TEST_CASE( "col_fixed_array_reset_check" ) {
      mem::fixed_arena a( 4096 );
      fixed_array<int> f( a, 4 );
      f.push( 1 );
      a.reset();
      CHECK(
        fail_message( [&]() { f.push( 2 ); } ).find( "styx: fixed_array: its arena was reset" ) == 0
      );
      CHECK(
        fail_message( [&]() { (void)f[0]; } ).find( "styx: fixed_array: its arena was" ) == 0
      );
    }

    TEST_CASE( "col_block_array" ) {
      mem::growing_arena         a( k_page, k_page, 64 * 1024 * k_page );
      block_array<std::uint32_t> b( a ); // 4 KiB by default
      CHECK( b.per_block == 1024 );
      CHECK( b.shift == 10 );
      CHECK( block_array<item>::per_block == 4096 / sizeof( item ) ); // a constant
      CHECK( ( block_array<item, 16384>::per_block ) == 16384 / sizeof( item ) );
      CHECK( block_array<char[100]>::per_block == 32 );
      CHECK( block_array<char[5000]>::per_block == 1 ); // at least one
      CHECK( b.count == 0 );
      CHECK( b.blocks == 0 );
      CHECK( a.pos() == 0 ); // nothing taken until the first push

      const std::size_t n     = 20 * 1024 + 7; // 21 blocks: the directory grows 4 -> 8 -> 16 -> 32
      std::uint32_t    *first = b.push( 0 );
      for( std::size_t i = 1; i < n; ++i ) {
        b.push( std::uint32_t( i * 3 ) );
      }
      CHECK( b.count == n );
      CHECK( b.blocks == 21 );
      CHECK( b.dir_cap == 32 );
      CHECK( first == &b[0] ); // elements never move
      CHECK( *first == 0 );
      bool by_index = true;
      for( std::size_t i = 0; i < n; ++i ) {
        by_index = by_index && b[i] == std::uint32_t( i * 3 );
      }
      CHECK( by_index );

      std::size_t seen = 0;
      bool        same = true;
      for( std::size_t k = 0; k < b.blocks; ++k ) {
        const slice<std::uint32_t> s = b.block( k );
        CHECK( arena_test::aligned( s.data, 64 ) );
        for( std::uint32_t v : s ) {
          same = same && v == std::uint32_t( seen * 3 );
          ++seen;
        }
      }
      CHECK( same );
      CHECK( seen == n );
      CHECK( b.block( 20 ).count == 7 );
      CHECK( b.block( 19 ).count == 1024 );
      CHECK( fail_message( [&]() { (void)b[n]; } ).find( "styx: block_array: index" ) == 0 );
      CHECK(
        fail_message( [&]() { (void)b.block( 21 ); } ).find( "styx: block_array block: index" ) == 0
      );
    }

    // Small blocks: a power of two of elements that fits, aligned only as T needs, so blocks of
    // a few elements waste nothing on padding.
    TEST_CASE( "col_block_array_small_blocks" ) {
      mem::growing_arena             a( k_page, k_page, 64 * 1024 * k_page );
      block_array<std::uint32_t, 24> b( a ); // 4 elements of 4 bytes fit, not 8
      CHECK( b.per_block == 4 );
      CHECK( b.shift == 2 );
      for( std::uint32_t i = 0; i < 100; ++i ) {
        b.push( i * 5 );
      }
      CHECK( b.blocks == 25 );
      bool same = true;
      for( std::uint32_t i = 0; i < 100; ++i ) {
        same = same && b[i] == i * 5;
      }
      CHECK( same );
      CHECK( b.block( 24 ).count == 4 );
      CHECK( *b.last() == 495 );
      CHECK( b.pop( 3 ) );
      CHECK( b.blocks == 25 );
      CHECK( b.pop( 1 ) );
      CHECK( b.blocks == 24 );
      CHECK( *b.last() == 475 );
      // The directory's last copy and the blocks: 100 elements, 400 bytes of blocks, no padding.
      std::size_t gaps = 0;
      for( std::size_t k = 1; k < b.taken; ++k ) {
        const char *prev = static_cast<const char *>( b.dir[k - 1] );
        const char *cur  = static_cast<const char *>( b.dir[k] );
        gaps += ( cur - prev ) == 16 ? 0 : 1;
      }
      CHECK( gaps <= 4 ); // only where a new directory was pushed between two blocks
    }

    // Block size 0: the size comes from the constructor, the same layout as a fixed size.
    TEST_CASE( "col_block_array_run_time_size" ) {
      mem::growing_arena            a( k_page, k_page, 64 * 1024 * k_page );
      block_array<std::uint32_t, 0> b( a, 24 );
      block_array<std::uint32_t, 0> d( a ); // 4 KiB when no size is given
      CHECK( b.per_block == 4 );
      CHECK( b.shift == 2 );
      CHECK( d.per_block == 1024 );
      for( std::uint32_t i = 0; i < 100; ++i ) {
        b.push( i * 5 );
      }
      CHECK( b.blocks == 25 );
      bool same = true;
      for( std::uint32_t i = 0; i < 100; ++i ) {
        same = same && b[i] == i * 5;
      }
      CHECK( same );
      block_array<std::uint32_t, 0> c( std::move( b ) );
      CHECK( c.per_block == 4 );
      CHECK( c[99] == 495 );
      d = std::move( c );
      CHECK( d.per_block == 4 );
      CHECK( d[98] == 490 );

      // A size given to a fixed one must be its own.
      block_array<std::uint32_t, 4096> e( a, 4096 );
      CHECK( e.count == 0 );
      CHECK(
        fail_message(
          [&]() { block_array<std::uint32_t> f( a, 1024 ); }
        ).find( "styx: block_array: block size 1024 given, fixed at 4096" ) == 0
      );
    }

    // clear() keeps the blocks: refilling takes nothing new until it passes the largest fill.
    TEST_CASE( "col_block_array_clear" ) {
      mem::growing_arena         a( k_page, k_page, 64 * 1024 * k_page );
      block_array<std::uint32_t> b( a );
      for( std::uint32_t i = 0; i < 3000; ++i ) { // 3 blocks
        b.push( i );
      }
      const std::uint32_t *first = &b[0];
      const std::size_t    used  = a.pos();
      CHECK( b.taken == 3 );

      b.clear();
      CHECK( b.count == 0 );
      CHECK( b.blocks == 0 );
      CHECK( b.taken == 3 );
      for( std::uint32_t i = 0; i < 2500; ++i ) {
        b.push( i * 7 );
      }
      CHECK( a.pos() == used ); // the same blocks, nothing new
      CHECK( &b[0] == first );
      CHECK( b.blocks == 3 );
      CHECK( b.block( 2 ).count == 2500 - 2048 );
      bool same = true;
      for( std::size_t i = 0; i < b.count; ++i ) {
        same = same && b[i] == std::uint32_t( i * 7 );
      }
      CHECK( same );
      CHECK( fail_message( [&]() { (void)b[2500]; } ).find( "styx: block_array: index" ) == 0 );

      b.clear();
      for( std::uint32_t i = 0; i < 5000; ++i ) { // 5 blocks: two new ones
        b.push( i );
      }
      CHECK( b.taken == 5 );
      CHECK( b.blocks == 5 );
      CHECK( &b[0] == first );
      CHECK( b[4999] == 4999 );

      block_array<std::uint32_t> c( std::move( b ) ); // the kept blocks move along
      CHECK( c.taken == 5 );
      CHECK( b.taken == 0 );
      c.clear();
      c.push( 9 );
      CHECK( &c[0] == first );
    }

    // pop( n = 1 ) ends the last elements; a block array keeps the blocks it leaves.
    TEST_CASE( "col_array_pop" ) {
      mem::growing_arena a( k_page, k_page, 64 * k_page );
      fixed_array<int>   f( a, 8 );
      f.push( 1 );
      f.push( 2 );
      f.push( 3 );
      CHECK( f.last() == f.data + 2 );
      CHECK( f.pop() );
      CHECK( f.count == 2 );
      CHECK( f.push( 4 ) == f.data + 2 );
      CHECK( !f.pop( 4 ) );
      CHECK( f.count == 3 );
      CHECK( f.pop( 3 ) );
      CHECK( f.count == 0 );
      CHECK( !f.pop() );
      CHECK( f.last() == nullptr );

      block_array<std::uint32_t> b( a ); // 1024 per block
      for( std::uint32_t i = 0; i < 2049; ++i ) {
        b.push( i );
      }
      CHECK( b.blocks == 3 );
      const std::size_t used = a.pos();
      CHECK( *b.last() == 2048 );
      CHECK( b.pop() ); // the third block's only element
      CHECK( b.last() == &b[2047] );
      CHECK( b.count == 2048 );
      CHECK( b.blocks == 2 );
      CHECK( b.taken == 3 );
      CHECK( b.pop( 1024 ) );
      CHECK( b.blocks == 1 );
      CHECK( b.block( 0 ).count == 1024 );
      for( std::uint32_t i = 0; i < 1025; ++i ) {
        b.push( 7 );
      }
      CHECK( a.pos() == used ); // back into the kept blocks
      CHECK( b.blocks == 3 );
      CHECK( b[1023] == 1023 );
      CHECK( b[2048] == 7 );
      CHECK( *b.last() == 7 );
      CHECK( !b.pop( b.count + 1 ) );
      CHECK( b.pop( b.count ) );
      CHECK( b.blocks == 0 );
      CHECK( !b.pop() );
      CHECK( b.last() == nullptr );
    }

    // Arrays growing in turn on one arena each keep their own blocks.
    TEST_CASE( "col_block_arrays_interleaved" ) {
      mem::fixed_arena        a( 1 << 20 );
      block_array<item, 1024> x( a );
      block_array<item, 1024> y( a );
      for( int i = 0; i < 1000; ++i ) {
        x.push( item{ i, 0.0 } );
        y.push( item{ -i, 1.0 } );
      }
      bool ok = true;
      for( int i = 0; i < 1000; ++i ) {
        ok = ok && x[std::size_t( i )].id == i && y[std::size_t( i )].id == -i;
      }
      CHECK( ok );
      const block_array<item, 1024> &cx = x;
      CHECK( cx[999].id == 999 );
      CHECK( cx.block( 0 ).count == 64 );
    }

    TEST_CASE( "col_block_array_reset_check" ) {
      mem::fixed_arena      a( 1 << 16 );
      block_array<int, 256> b( a );
      b.push( 1 );
      a.reset();
      CHECK(
        fail_message( [&]() { b.push( 2 ); } ).find( "styx: block_array: its arena was reset" ) == 0
      );
      block_array<int> c( a ); // made after the reset: fine
      c.push( 3 );
      CHECK( c[0] == 3 );
    }

    TEST_CASE( "col_dedicated_array_view" ) {
      mem::typed_growing_arena<item> d( 16, 256, 1 << 16 );
      for( int i = 0; i < 1000; ++i ) {
        d.push( item{ i, 0.0 } );
      }
      const slice<item> v = view( d );
      CHECK( v.data == d.data() );
      CHECK( v.count == 1000 );
      CHECK( v[999].id == 999 );
      const mem::typed_growing_arena<item> &cd = d;
      CHECK( view( cd ).count == 1000 );
    }
  } // namespace array_test
} // namespace styx
