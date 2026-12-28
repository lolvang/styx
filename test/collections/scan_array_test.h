#pragma once
#include <cstring>
#include <limits>
#include <type_traits>
#include <utility>

#include "../memory/arena_helpers.h" // fail_message, k_page

namespace styx {
  namespace scan_array_test {
    using namespace styx::col;
    using arena_test::fail_message;

    struct entry4 {
      fp32 key;
    };
    struct entry16 {
      fp32   key, more;
      uint32 a, b;
    };
    struct entry24 {
      fp32   key;
      uint32 a;
      uint64 b, c;
    };
    inline void set_rest( entry4 &, uint32 ) {}
    inline void set_rest( entry16 &e, uint32 i ) {
      e.more = fp32( i );
      e.a    = i;
      e.b    = ~i;
    }
    inline void set_rest( entry24 &e, uint32 i ) {
      e.a = i;
      e.b = i * uint64( 3 );
      e.c = ~uint64( i );
    }

    constexpr fp32 k_inf = std::numeric_limits<fp32>::infinity();
    constexpr fp32 k_nan = std::numeric_limits<fp32>::quiet_NaN();

    // Mostly 0 to 1, now and then more, and the odd infinity or NaN.
    inline fp32 key_at( uint32 i ) {
      const uint64 r = styx::helpers::mix( i );
      const fp32   k = fp32( r % 1000 ) / 1000;
      switch( ( r >> 32 ) % 200 ) {
        case 0: {
          return k + 2;
        } break;
        case 1: {
          return ( r >> 48 ) % 4 == 0 ? k_nan : k;
        } break;
        case 2: {
          return ( r >> 48 ) % 4 == 0 ? k_inf : -k;
        } break;
        case 3: {
          return ( r >> 48 ) % 4 == 0 ? -k_inf : k;
        } break;
        default: {
          return k;
        } break;
      }
    }

    // Whether the search gives each entry with a key from least to most, in order, and no other.
    template <class T>
    bool finds(
      const scan_array<T> &a, scan_search<T> s, const T *expected, usize n, fp32 least, fp32 most
    ) {
      for( usize i = 0; i < n; ++i ) {
        if( expected[i].key >= least && expected[i].key <= most ) {
          if( s.next() != &a[i] || s.index != i ) {
            return false;
          }
        }
      }
      return s.next() == nullptr && s.next() == nullptr;
    }

    // What the array should hold, looked at one by one, against what searches find.
    template <class T> bool agrees( const scan_array<T> &a, const T *expected, usize n ) {
      bool ok = a.count == n && a.blocks == ( n + 63 ) / 64;
      for( usize i = 0; i < n && ok; ++i ) {
        ok = std::memcmp( &a[i], expected + i, sizeof( T ) ) == 0;
      }
      const fp32 limits[] = { -k_inf, -1, 0, 0.001f, 0.5f, 0.501f, 0.999f, 2, 2.9f, k_inf, k_nan };
      for( fp32 least : limits ) {
        for( fp32 most : limits ) {
          ok = ok && finds( a, a.search( least, most ), expected, n, least, most );
        }
        ok = ok && finds( a, a.search( least ), expected, n, least, k_inf );
      }
      for( usize k = 0; k < a.blocks; ++k ) { // exactly these, not only no less and no more
        fp32 high = -k_inf, low = k_inf;
        for( const T &e : a.block( k ) ) {
          high = e.key > high ? e.key : high;
          low  = e.key < low ? e.key : low;
        }
        ok = ok && a.largest[k] == high && a.smallest[k] == low;
      }
      return ok;
    }

    template <class T> void check_every_way_of_filling() {
      mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 26 );
      const usize        most     = 3000;
      T                 *expected = arena.push_array<T>( most );
      const auto         fill     = [&]( uint32 seed ) {
        for( uint32 i = 0; i < most; ++i ) {
          expected[i].key = key_at( i + seed );
          set_rest( expected[i], i );
        }
      };
      fill( 0 );
      for( usize n : { 0, 1, 3, 63, 64, 65, 127, 128, 1000, 1024, 1025, 2048, 3000 } ) {
        CAPTURE( n );
        scan_array<T> one( arena );
        for( usize i = 0; i < n; ++i ) {
          one.push( expected[i] );
        }
        CHECK( agrees( one, expected, n ) );

        scan_array<T> many( arena );
        for( usize i = 0, step = 1; i < n; step = step * 5 % 211 + 1 ) {
          const usize now = step < n - i ? step : n - i;
          many.push_all( expected + i, now );
          i += now;
        }
        CHECK( agrees( many, expected, n ) );

        scan_array<T> direct( arena );
        direct.resize( n );
        for( usize k = 0; k < direct.blocks; ++k ) {
          slice<T> b = direct.block( k );
          for( usize i = 0; i < b.count; ++i ) {
            b.data[i] = expected[k * 64 + i];
          }
          direct.update_block( k );
        }
        CHECK( agrees( direct, expected, n ) );
      }

      scan_array<T> a( arena );
      a.push_all( expected, most );
      for( usize n : { 2990, 2944, 2943, 1025, 1024, 64, 63, 1, 0 } ) { // shorter
        CAPTURE( n );
        CHECK( a.pop( a.count - n ) );
        CHECK( agrees( a, expected, n ) );
      }
      a.push_all( expected, 100 );
      for( uint32 i = 0; i < 2000; ++i ) { // changed one by one, up and down
        const usize at   = styx::helpers::mix( i ) % 100;
        expected[at].key = key_at( 5000 + i );
        a.set( at, expected[at] );
        if( i % 50 == 0 ) {
          CHECK( agrees( a, expected, 100 ) );
        }
      }
      CHECK( agrees( a, expected, 100 ) );
    }

    TEST_CASE( "col_scan_array_finds_what_a_plain_loop_finds" ) {
      check_every_way_of_filling<entry4>();
      check_every_way_of_filling<entry16>();
      check_every_way_of_filling<entry24>();
    }

    TEST_CASE( "col_scan_array_reuses_its_blocks" ) {
      mem::growing_arena  arena( 1 << 16, 1 << 16, 1 << 24 );
      scan_array<entry16> a( arena );
      const usize         before = arena.pos();
      a.clear();
      CHECK( a.search( 0 ).next() == nullptr );
      CHECK( arena.pos() == before ); // nothing before the first push
      a.resize( 1000 );
      for( usize k = 0; k < a.blocks; ++k ) {
        for( entry16 &e : a.block( k ) ) {
          e.key = 5;
        }
        a.update_block( k );
      }
      const entry16 *first = &a[0];
      const usize    full  = arena.pos();
      a.clear();
      CHECK( a.search( 0 ).next() == nullptr );
      for( uint32 i = 0; i < 1000; ++i ) {
        a.push( entry16{ 1, 0, i, 0 } ); // not hidden by the largest keys from before
      }
      CHECK( a.search( 2 ).next() == nullptr );
      CHECK( a.search( -k_inf, 0.5f ).next() == nullptr );
      CHECK( a.largest[0] == 1 ); // else a search reads the block for nothing
      CHECK( a.smallest[0] == 1 );
      CHECK( &a[0] == first );
      CHECK( arena.pos() == full );
      CHECK( !a.pop( 1001 ) );
      CHECK( a.count == 1000 );
      a.push( entry16{ 1, 0, 0, 0 } );
      a.set( 70, entry16{ 0.25f, 0, 70, 0 } );
      arena.push_array<char>( 1 ); // others may use the arena in between
      a.resize( 5000 );
      CHECK( &a[0] == first ); // no entry moves
      CHECK( a[999].a == 999 );
      for( usize k = 16; k < a.blocks; ++k ) {
        for( entry16 &e : a.block( k ) ) {
          e.key = 5;
        }
        a.update_block( k );
      }
      for( usize i = 1001; i < 1024; ++i ) {
        a.set( i, entry16{ 5, 0, 0, 0 } );
      }
      scan_search<entry16> low = a.search( -k_inf, 0.5f ); // the smallest keys came along
      CHECK( low.next() == &a[70] );
      CHECK( low.next() == nullptr );
    }

    TEST_CASE( "col_scan_array_on_a_full_arena" ) {
      mem::fixed_arena    arena( 1 << 14 );
      scan_array<entry16> a( arena );
      uint32              n = 0;
      while( a.try_push( entry16{ fp32( n ), 0, n, 0 } ) != nullptr ) {
        ++n;
        REQUIRE( n < 2000 );
      }
      CHECK( n > 500 );
      CHECK( n % 64 == 0 );
      CHECK( a.count == n );
      scan_search<entry16> s = a.search( fp32( n - 1 ) );
      CHECK( s.next() == &a[n - 1] );
      CHECK( s.next() == nullptr );
      CHECK( fail_message( [&]() { a.push( entry16{ 0, 0, 0, 0 } ); } ).find( "styx: " ) == 0 );
      CHECK( a.pop() );
      CHECK( a.try_push( entry16{ 1, 0, 0, 0 } ) != nullptr );
    }

    TEST_CASE( "col_scan_array_moves_but_doesnt_copy" ) {
      CHECK( !std::is_copy_constructible<scan_array<entry4>>::value );
      CHECK( !std::is_copy_assignable<scan_array<entry4>>::value );
      CHECK( std::is_nothrow_move_constructible<scan_array<entry4>>::value );
      CHECK( std::is_nothrow_move_assignable<scan_array<entry4>>::value );
      mem::fixed_arena   arena( 1 << 16 );
      scan_array<entry4> a( arena );
      a.push( entry4{ 3 } );
      scan_array<entry4> b( std::move( a ) );
      CHECK( b.search( 2 ).next() == &b[0] );
      CHECK( a.count == 0 );
      CHECK( a.search( 0 ).next() == nullptr );
      a.push( entry4{ 7 } ); // the source is a new empty array
      CHECK( a[0].key == 7 );
      CHECK( b[0].key == 3 );
      b = std::move( a );
      CHECK( b[0].key == 7 );
    }

    TEST_CASE( "col_scan_array_checks" ) {
      mem::fixed_arena   arena( 1 << 16 );
      scan_array<entry4> a( arena );
      a.push( entry4{ 3 } );
      CHECK( fail_message( [&]() { (void)a[1]; } ).find( "styx: scan_array: index" ) == 0 );
      CHECK(
        fail_message( [&]() { (void)a.block( 1 ); } ).find( "styx: scan_array block: index" ) == 0
      );
      arena.reset();
      CHECK( fail_message( [&]() { (void)a.search( 0 ); } ).find( "styx: scan_array: its" ) == 0 );
    }
  } // namespace scan_array_test
} // namespace styx
