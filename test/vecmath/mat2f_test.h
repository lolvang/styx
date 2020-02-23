#pragma once
#include "../../src/math.h"
#include "../../src/util/random.h"
#include "../../src/vecmath/vecmath.h"
#include "../catch.hpp"

namespace styx {
  namespace mat2f_test {
    TEST_CASE( "mat2f_create_access" ) {
      using vecmath::mat2f;
      using vecmath::vec2f;
      mat2f m0( 1, 2, 6, 7 );
      mat2f m1( vec2f( 1, 2 ), vec2f( 6, 7 ) );
      mat2f m2( m0( 0 ).to128(), m0( 1 ).to128() );
      mat2f m3( m0( 0 ).to256d(), m0( 1 ).to256d() );
      CHECK( m0 == m1 );
      CHECK( m1 == m2 );
      CHECK( m0 == m3 );
      CHECK( m0( 0 ) == vec2f( 1, 2 ) );
      CHECK( m0( 1 ) == vec2f( 6, 7 ) );
      CHECK( m0( 0, 0 ) == 1 );
      CHECK( m0( 0, 1 ) == 2 );
      CHECK( m0( 1, 0 ) == 6 );
      CHECK( m0( 1, 1 ) == 7 );
      mat2f m4( 77 );
      CHECK( m4( 0 ) == vec2f( 77, 77 ) );
      CHECK( m4( 1 ) == vec2f( 77, 77 ) );
      m4( 0 ) = vec2f( 1, 2 );
      CHECK( m4( 0 ) == vec2f( 1, 2 ) );
      m4( 0, 1 ) = 13.3f;
      CHECK( m4( 0, 1 ) == 13.3f );
    }

    TEST_CASE( "mat2f_operators" ) {
      using vecmath::mat2f;
      using vecmath::vec2f;
      vec2f r0( 1, 2 );
      vec2f r1( 5, 6 );
      vec2f r2( 9, 10 );
      vec2f r3( 13, 14 );
      mat2f A  = mat2f( r0, r1 );
      mat2f AT = transpose( A );
      mat2f B  = mat2f( r3, r2 );
      mat2f BT = transpose( B );
      mat2f I  = mat2f::identity();
      CHECK( ( A + B )( 0 ) == r0 + r3 );
      CHECK( ( A + B )( 1 ) == r1 + r2 );
      CHECK( ( A - B )( 0 ) == r0 - r3 );
      CHECK( ( A - B )( 1 ) == r1 - r2 );
      for( int i = 0; i < 2; ++i ) {
        for( int j = 0; j < 2; ++j ) {
          CHECK( ( A * B )( i, j ) == dot( A( i ), BT( j ) ) );
        }
      }
      CHECK( ( A * I ) == A );
      CHECK( A == ( I * A ) );
      CHECK( ( A / 2 )( 0, 0 ) == 0.5 );
      CHECK( ( A / 2 )( 0 ) == ( r0 / 2 ) );
      CHECK( ( A / 2 )( 1 ) == ( r1 / 2 ) );
      CHECK( ( A * 2 )( 0, 0 ) == 2 );
      CHECK( ( A * 2.0 )( 0 ) == ( r0 * 2.0 ) );
      CHECK( ( A * 2.0 )( 1 ) == ( r1 * 2.0 ) );
      CHECK( ( 4 * A )( 0, 0 ) == 4 );
      CHECK( ( 4 * A )( 0 ) == ( 4 * r0 ) );
      CHECK( ( 4 * A )( 1 ) == ( 4 * r1 ) );
      CHECK( ( A * r0 ).x == dot( A( 0 ), r0 ) );
      CHECK( ( A * r0 ).y == dot( A( 1 ), r0 ) );
      CHECK( ( r1 * B ).x == dot( BT( 0 ), r1 ) );
      CHECK( ( r1 * B ).y == dot( BT( 1 ), r1 ) );
    }

    TEST_CASE( "mat2f mutators" ) {
      using vecmath::mat2f;
      using vecmath::vec2f;
      vec2f r0( 1, 2 );
      vec2f r1( 5, 6 );
      vec2f r2( 9, 10 );
      vec2f r3( 13, 14 );
      mat2f A  = mat2f( r0, r1 );
      mat2f AT = transpose( A );
      mat2f B  = mat2f( r3, r2 );
      mat2f BT = transpose( B );
      mat2f I  = mat2f::identity();
      mat2f T  = A;
      CHECK( T == A );
      T += B;
      CHECK( T == A + B );
      T = A;
      T -= B;
      CHECK( T == A - B );
      T = A;
      T *= B;
      CHECK( T == A * B );
      T = A;
      T *= 4;
      CHECK( T == A * 4.0 );
      T = A;
      T /= 2;
      CHECK( T == A / 2 );
    }

    TEST_CASE( "mat2f functions" ) {
      using vecmath::mat2f;
      using vecmath::vec2f;
      vec2f r0( 1, 4 );
      vec2f r1( 2, 1 );
      mat2f A( r0, r1 );
      CHECK( determinant( A ) == -7 );
      vec2f v0( 3, 5 );
      vec2f v1( 1, 4 );
      mat2f B( v0, v1 );
      CHECK( determinant( B ) == 7 );
      vec2f c0( 1, 3 );
      vec2f c1( 5, 15 );
      mat2f C( c0, c1 );
      CHECK( determinant( C ) == 0 );
      mat2f invC = inverse( C );
      for( int i = 0; i < 2; ++i ) {
        for( int j = 0; j < 2; ++j ) {
          CHECK( isfinite( invC( i, j ) ) == false );
        }
      }
      mat2f invA = inverse( A );
      mat2f invB = inverse( B );
      vec2f x    = A * v0;
      CHECK( close( invA * x, v0 ) );
      if( !close( invA * x, v0 ) ) {
        CHECK( invA * x == v0 ); // add extra check if fail to show expansion
      }
      vec2f y = B * r1;
      CHECK( close( invB * y, r1 ) );
      if( !close( invB * y, r1 ) ) {
        CHECK( invB * y == r1 ); // add extra check if fail to show expansion
      }
      mat2f X = per_elem_mul( A, B );
      CHECK( X( 0 ) == vec2f( 3, 20 ) );
      CHECK( X( 1 ) == vec2f( 2, 4 ) );
    }
  } // namespace mat2f_test
} // namespace styx
