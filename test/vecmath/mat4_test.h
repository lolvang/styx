#pragma once

namespace styx {
  namespace mat4_test {
    TEST_CASE( "mat4_create_access" ) {
      mat4 m0( 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16 );
      mat4 m1(
        vec4( 1, 2, 3, 4 ), vec4( 5, 6, 7, 8 ), vec4( 9, 10, 11, 12 ), vec4( 13, 14, 15, 16 )
      );
#if defined( VECMATH_HAS_SSE2 )
      mat4 m2(
        __m128( m0( 0 ).to128() ), __m128( m0( 1 ).to128() ), __m128( m0( 2 ).to128() ),
        __m128( m0( 3 ).to128() )
      );
#else
      mat4 m2(
        vec4( m0( 0 ).to128() ), vec4( m0( 1 ).to128() ), vec4( m0( 2 ).to128() ),
        vec4( m0( 3 ).to128() )
      );
#endif
      mat4 m3( m0( 0 ).to256d(), m0( 1 ).to256d(), m0( 2 ).to256d(), m0( 3 ).to256d() );
      CHECK( m0 == m1 );
      CHECK( m1 == m2 );
      CHECK( m0 == m3 );
      CHECK( m0( 0 ) == vec4( 1, 2, 3, 4 ) );
      CHECK( m0( 1 ) == vec4( 5, 6, 7, 8 ) );
      CHECK( m0( 2 ) == vec4( 9, 10, 11, 12 ) );
      CHECK( m0( 3 ) == vec4( 13, 14, 15, 16 ) );
      CHECK( m0( 0, 0 ) == 1 );
      CHECK( m0( 0, 1 ) == 2 );
      CHECK( m0( 0, 2 ) == 3 );
      CHECK( m0( 0, 3 ) == 4 );
      CHECK( m0( 1, 0 ) == 5 );
      CHECK( m0( 1, 1 ) == 6 );
      CHECK( m0( 1, 2 ) == 7 );
      CHECK( m0( 1, 3 ) == 8 );
      CHECK( m0( 2, 0 ) == 9 );
      CHECK( m0( 2, 1 ) == 10 );
      CHECK( m0( 2, 2 ) == 11 );
      CHECK( m0( 2, 3 ) == 12 );
      CHECK( m0( 3, 0 ) == 13 );
      CHECK( m0( 3, 1 ) == 14 );
      CHECK( m0( 3, 2 ) == 15 );
      CHECK( m0( 3, 3 ) == 16 );
      mat4 m4( 77 );
      CHECK( m4( 0 ) == vec4( 77, 77, 77, 77 ) );
      CHECK( m4( 1 ) == vec4( 77, 77, 77, 77 ) );
      CHECK( m4( 2 ) == vec4( 77, 77, 77, 77 ) );
      CHECK( m4( 3 ) == vec4( 77, 77, 77, 77 ) );
      m4.set( 2, 3, 13.3 );
      CHECK( m4( 2, 3 ) == 13.3 );
      const mat4 &c = m0; // const access: row and element
      CHECK( c( 1 ) == m0( 1 ) );
      CHECK( c( 1, 0 ) == m0( 1, 0 ) );
    }

    TEST_CASE( "mat4_operators" ) {
      vec4 r0( 1, 2, 3, 4 );
      vec4 r1( 5, 6, 7, 8 );
      vec4 r2( 9, 10, 11, 12 );
      vec4 r3( 13, 14, 15, 16 );
      mat4 A  = mat4( r0, r1, r2, r3 );
      mat4 AT = transpose( A );
      mat4 B  = mat4( r3, r2, r1, r0 );
      mat4 BT = transpose( B );
      mat4 I  = mat4::identity();
      CHECK( ( A + B )( 0 ) == r0 + r3 );
      CHECK( ( A + B )( 1 ) == r1 + r2 );
      CHECK( ( A + B )( 2 ) == r2 + r1 );
      CHECK( ( A + B )( 3 ) == r0 + r3 );
      CHECK( ( A - B )( 0 ) == r0 - r3 );
      CHECK( ( A - B )( 1 ) == r1 - r2 );
      CHECK( ( A - B )( 2 ) == r2 - r1 );
      CHECK( ( A - B )( 3 ) == r3 - r0 );
      for( int i = 0; i < 4; ++i ) {
        for( int j = 0; j < 4; ++j ) {
          CHECK( ( A * B )( i, j ) == dot( A( i ), BT( j ) ) );
        }
      }
      CHECK( ( A * I ) == A );
      CHECK( A == ( I * A ) );
      CHECK( ( A / 2 )( 0, 0 ) == 0.5 );
      CHECK( ( A / 2 )( 0 ) == ( r0 / 2 ) );
      CHECK( ( A / 2 )( 1 ) == ( r1 / 2 ) );
      CHECK( ( A / 2 )( 2 ) == ( r2 / 2 ) );
      CHECK( ( A / 2 )( 3 ) == ( r3 / 2 ) );
      CHECK( ( A * 2 )( 0, 0 ) == 2 );
      CHECK( ( A * 2.0 )( 0 ) == ( r0 * 2.0 ) );
      CHECK( ( A * 2.0 )( 1 ) == ( r1 * 2.0 ) );
      CHECK( ( A * 2.0 )( 2 ) == ( r2 * 2.0 ) );
      CHECK( ( A * 2.0 )( 3 ) == ( r3 * 2.0 ) );
      CHECK( ( 4 * A )( 0, 0 ) == 4 );
      CHECK( ( 4 * A )( 0 ) == ( 4 * r0 ) );
      CHECK( ( 4 * A )( 1 ) == ( 4 * r1 ) );
      CHECK( ( 4 * A )( 2 ) == ( 4 * r2 ) );
      CHECK( ( 4 * A )( 3 ) == ( 4 * r3 ) );
      CHECK( ( A * r0 ).x == dot( A( 0 ), r0 ) );
      CHECK( ( A * r0 ).y == dot( A( 1 ), r0 ) );
      CHECK( ( A * r0 ).z == dot( A( 2 ), r0 ) );
      CHECK( ( A * r0 ).w == dot( A( 3 ), r0 ) );
      CHECK( ( r1 * B ).x == dot( BT( 0 ), r1 ) );
      CHECK( ( r1 * B ).y == dot( BT( 1 ), r1 ) );
      CHECK( ( r1 * B ).z == dot( BT( 2 ), r1 ) );
      CHECK( ( r1 * B ).w == dot( BT( 3 ), r1 ) );
    }

    TEST_CASE( "mat4 mutators" ) {
      vec4 r0( 1, 2, 3, 4 );
      vec4 r1( 5, 6, 7, 8 );
      vec4 r2( 9, 10, 11, 12 );
      vec4 r3( 13, 14, 15, 16 );
      mat4 A  = mat4( r0, r1, r2, r3 );
      mat4 AT = transpose( A );
      mat4 B  = mat4( r3, r2, r1, r0 );
      mat4 BT = transpose( B );
      mat4 I  = mat4::identity();
      mat4 T  = A;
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

    TEST_CASE( "mat4 functions" ) {
      vec4 r0( 4, 3, 2, 2 );
      vec4 r1( 0, 1, 0, -2 );
      vec4 r2( 1, -1, 3, 3 );
      vec4 r3( 2, 3, 1, 1 );
      mat4 A( r0, r1, r2, r3 );
      mat4 AT;
      for( int i = 0; i < 4; ++i ) {
        for( int j = 0; j < 4; ++j ) {
          AT.set( i, j, A( j, i ) );
        }
      }
      CHECK( transpose( A ) == AT );
      CHECK( determinant( A ) == 30 );
      vec4 v0( 4, 3, 2, 2 );
      vec4 v1( 0, 1, -3, 3 );
      vec4 v2( 0, -1, 3, 3 );
      vec4 v3( 0, 3, 1, 1 );
      mat4 B( v0, v1, v2, v3 );
      CHECK( determinant( B ) == -240 );
      vec4 c0( 1, 3, 9, 2 );
      vec4 c1( 5, 8, 4, 3 );
      // Read through volatile so the optimiser can't see that det( C ) is 0 at compile time
      // (MSVC release warns C4723 for the intended division by zero in inverse( C )).
      volatile fp64 c2w = 6;
      vec4          c2( 10, 16, 8, c2w );
      vec4          c3( 2, 3, 1, 8 );
      mat4          C( c0, c1, c2, c3 );
      CHECK( determinant( C ) == 0 );
      mat4 invC = inverse( C );
      for( int i = 0; i < 4; ++i ) {
        for( int j = 0; j < 4; ++j ) {
          CHECK( isfinite( invC( i, j ) ) == false );
        }
      }
      mat4 invA = inverse( A );
      mat4 invB = inverse( B );
      vec4 x    = A * v0;
      CHECK( close( invA * x, v0 ) );
      if( !close( invA * x, v0 ) ) {
        CHECK( invA * x == v0 );
      }
      vec4 y = B * r3;
      CHECK( close( invB * y, r3 ) );
      if( !close( invB * y, r3 ) ) {
        CHECK( invB * y == r3 );
      }
      mat4 X = per_elem_mul( A, B );
      CHECK( X( 0 ) == vec4( 16, 9, 4, 4 ) );
      CHECK( X( 1 ) == vec4( 0, 1, 0, -6 ) );
      CHECK( X( 2 ) == vec4( 0, 1, 9, 9 ) );
      CHECK( X( 3 ) == vec4( 0, 9, 1, 1 ) );
    }

    TEST_CASE( "mat4 inverse exact" ) {
      // Scale + translation and permutation matrices have exactly representable determinants and
      // inverses; every path must return them bit for bit.
      // clang-format off
      mat4 S(
        2, 0, 0,   3,
        0, 4, 0,   -8,
        0, 0, 0.5, 12,
        0, 0, 0,   1
      );
      mat4 S_inv(
        0.5, 0,    0, -1.5,
        0,   0.25, 0, 2,
        0,   0,    2, -24,
        0,   0,    0, 1
      );
      mat4 P(
        0, 1, 0, 0,
        0, 0, 0, 1,
        1, 0, 0, 0,
        0, 0, 1, 0
      );
      // clang-format on
      CHECK( determinant( S ) == 4 );
      CHECK( determinant( P ) == -1 );
      CHECK( inverse( S ) == S_inv );
      CHECK( inverse( P ) == transpose( P ) );
      CHECK( S * inverse( S ) == mat4( 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 ) );
    }

    // A NaN element makes == false and != true on every CPU level, as in the scalar code.
    TEST_CASE( "mat4_compare_nan" ) {
      for( uint32 r = 0; r < 4; ++r ) {
        for( uint32 c = 0; c < 4; ++c ) {
          mat4 a( 1 );
          a.set( r, c, std::nan( "" ) );
          CHECK_FALSE( a == a );
          CHECK( a != a );
        }
      }
    }
  } // namespace mat4_test
} // namespace styx
