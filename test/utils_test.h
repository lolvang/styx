#pragma once

#include <chrono>
#include <cmath> /* frexp */
#include <functional>
#include <stdio.h> /* printf */

namespace styx {
  namespace utils_test {
    struct foo {
      int32 a, b, c;
      fp64  x, y, z;
    };

    TEST_CASE( "test_swap" ) {
      using styx::util::swap;
      double a = 3.14159;
      double b = 2.7265;
      swap( a, b );
      CHECK( a == 2.7265 );
      CHECK( b == 3.14159 );

      foo t1 = { 1, 2, 3, 7.0, 8.0, 9.0 };
      foo t2 = { 10, 20, 30, 70.0, 80.0, 90.0 };
      swap( t1, t2 );
      CHECK( t1.a == 10 );
      CHECK( t1.b == 20 );
      CHECK( t1.c == 30 );
      CHECK( t2.a == 1 );
      CHECK( t2.b == 2 );
      CHECK( t2.c == 3 );
      CHECK( t1.x == 70.0 );
      CHECK( t1.y == 80.0 );
      CHECK( t1.z == 90.0 );
      CHECK( t2.x == 7.0 );
      CHECK( t2.y == 8.0 );
      CHECK( t2.z == 9.0 );
    }

#if defined( __x86_64__ ) || defined( _M_X64 )
    TEST_CASE( "cpuinfo_saved_state" ) {
      // x87, xmm, ymm, then AVX-512's masks and the two parts of zmm: all of them are needed
      CHECK( helpers::saves_state( 0x07, helpers::avx_state ) );
      CHECK( helpers::saves_state( 0xe7, helpers::avx_state ) );
      CHECK( helpers::saves_state( 0xe7, helpers::avx512_state ) );
      CHECK( !helpers::saves_state( 0x03, helpers::avx_state ) );    // xmm alone
      CHECK( !helpers::saves_state( 0x07, helpers::avx512_state ) ); // no AVX-512
      CHECK( !helpers::saves_state( 0x67, helpers::avx512_state ) ); // half of zmm missing
    }
#endif

    TEST_CASE( "Timer class gives reasonable values", "[timer]" ) {
      timer::Timer t = timer::Timer();
      CHECK( t.tick() >= 0.0 );
      CHECK( t.s_freq > 0.0 );
      CHECK( t.s_freq < 0.000005 );
    }

    // The styx integer and float types are checked by "integer_type_sizes" and
    // "fp32_fp64_are_ieee_binary32_binary64" in math_test.h; this checks the literal suffixes.
    TEST_CASE( "Integer literal suffixes give the expected sizes", "[types]" ) {
      CHECK( sizeof( 89U ) == 4 );
      CHECK( sizeof( 89ULL ) == 8 );
      CHECK( sizeof( 89 ) == 4 );
      CHECK( sizeof( 89LL ) == 8 );
    }

    void map1( int64 *a, uint32 length, std::function<int64( int64 )> transform ) {
      for( uint32 i = 0U; i < length; ++i ) {
        a[i] = transform( a[i] );
      }
    }

    template <typename T, typename C, typename Func> void map2( T *a, C length, Func func ) {
      for( C i = 0U; i < length; ++i ) {
        a[i] = func( a[i] );
      }
    }

    void map3( int64 *a, uint32 length, int64 ( *func )( int64, void * ), void *data ) {
      for( uint32 i = 0U; i < length; ++i ) {
        a[i] = func( a[i], data );
      }
    }

    bool check( int64 *foo, uint32 count, int64 bar ) {
      bool test = true;
      for( uint32 i = 0U; i < count; ++i ) {
        test = test && ( foo[i] == i * bar );
      }
      return test;
    }

    void reset( int64 *foo, uint32 count ) {
      for( uint32 i = 0U; i < count; ++i ) {
        foo[i] = int64( i );
      }
    }

    TEST_CASE( "Lambda as function param test", "[types]" ) {
      uint32 count = 5000U;
      int64 *foo   = (int64 *)malloc( sizeof( int64 ) * count );
      reset( foo, count );
      CHECK( check( foo, count, 1LL ) == true );
      timer::Timer t      = timer::Timer();
      int64        factor = 3LL;
      t.tick();
      map1( foo, count, [factor]( int64 a ) { return a * factor; } );
      fp64 time_map1 = t.tick();
      CHECK( check( foo, count, factor ) == true );
      reset( foo, count );

      t.tick();
      map2( foo, count, [factor]( int64 a ) { return a * factor; } );
      fp64 time_map2 = t.tick();
      CHECK( check( foo, count, factor ) == true );
      reset( foo, count );

      t.tick();
      map3( foo, count, []( int64 a, void *d ) { return a * ( *(int64 *)d ); }, &factor );
      fp64 time_map3 = t.tick();
      CHECK( check( foo, count, factor ) == true );

      INFO( time_map1 );
      INFO( time_map2 );
      INFO( time_map3 );
      free( foo );
    }
  } // namespace utils_test
} // namespace styx
