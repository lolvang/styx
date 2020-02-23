#pragma once
#include "catch.hpp"
#include <cmath>   /* frexp */
#include <stdio.h> /* printf */

#include "../src/util/timer.h"
#include "../src/util/types.h"
#include <functional>

namespace styx {
  namespace utils_test {
    struct foo {
      int32 a, b, c;
      fp64  x, y, z;
    };

    TEST_CASE( "test_swap" ) {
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

    TEST_CASE( "Timer class and global_tick give reasonable values", "[timer]" ) {
      auto x = timer::global_tick();
      CHECK( timer::global_tick() >= 0.0 );
      auto t = timer::Timer();
      CHECK( t.tick() >= 0.0 );
    }

    TEST_CASE( "Integer and floating point types have the right size", "[types]" ) {
      CHECK( sizeof( uint8 ) == 1 );
      CHECK( sizeof( uint16 ) == 2 );
      CHECK( sizeof( uint32 ) == 4 );
      CHECK( sizeof( uint64 ) == 8 );

      CHECK( sizeof( int8 ) == 1 );
      CHECK( sizeof( int16 ) == 2 );
      CHECK( sizeof( int32 ) == 4 );
      CHECK( sizeof( int64 ) == 8 );

      CHECK( sizeof( fp32 ) == 4 );
      CHECK( sizeof( fp64 ) == 8 );

      auto x = 89U;
      auto y = 89ULL;
      auto z = 89;
      auto w = 89LL;
      CHECK( sizeof( x ) == 4 );
      CHECK( sizeof( y ) == 8 );
      CHECK( sizeof( z ) == 4 );
      CHECK( sizeof( w ) == 8 );
    }

    void map1( int64 *a, uint32 length, std::function<int64( int64 )> transform ) {
      for( uint32 i = 0U; i < length; ++i ) {
        a[i] = transform( a[i] );
      }
    }

    template <typename T, typename C, typename Func> void map2( T *a, C length, Func func ) {
      for( auto i = 0U; i < length; ++i ) {
        a[i] = func( a[i] );
      }
    }

    void map3( int64 *a, uint32 length, int64 ( *func )( int64, void * ), void *data ) {
      for( auto i = 0U; i < length; ++i ) {
        a[i] = func( a[i], data );
      }
    }

    bool check( int64 *foo, uint32 count, int64 bar ) {
      bool test = true;
      for( auto i = 0U; i < count; ++i ) {
        test = test && ( foo[i] == i * bar );
      }
      return test;
    }

    void reset( int64 *foo, uint32 count ) {
      for( auto i = 0U; i < count; ++i ) {
        foo[i] = int64( i );
      }
    }

    TEST_CASE( "Lambda as function param test", "[types]" ) {
      auto   count = 5000U;
      int64 *foo   = (int64 *)malloc( sizeof( int64 ) * count );
      reset( foo, count );
      CHECK( check( foo, count, 1LL ) == true );

      auto factor = 3LL;
      timer::global_tick();
      map1( foo, count, [factor]( int64 a ) { return a * factor; } );
      auto time_map1 = timer::global_tick();
      CHECK( check( foo, count, factor ) == true );
      reset( foo, count );

      timer::global_tick();
      map2( foo, count, [factor]( int64 a ) { return a * factor; } );
      auto time_map2 = timer::global_tick();
      CHECK( check( foo, count, factor ) == true );
      reset( foo, count );

      timer::global_tick();
      map3(
        foo, count, []( int64 a, void *d ) { return a * ( *(int64 *)d ); }, &factor );
      auto time_map3 = timer::global_tick();
      CHECK( check( foo, count, factor ) == true );

      INFO( time_map1 );
      INFO( time_map2 );
      INFO( time_map3 );
      free( foo );
    }
  } // namespace utils_test
} // namespace styx
