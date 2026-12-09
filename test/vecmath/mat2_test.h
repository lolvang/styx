#pragma once

namespace styx {
  namespace mat2_test {
    TEST_CASE( "mat2_create_access" ) {
      mat2 m0( 1, 2, 6, 7 );
      mat2 m1( vec2( 1, 2 ), vec2( 6, 7 ) );
#if defined( VECMATH_HAS_SSE2 )
      mat2 m2( __m128( m0( 0 ).to128() ), __m128( m0( 1 ).to128() ) );
#else
      mat2 m2( vec2( m0( 0 ).to128() ), vec2( m0( 1 ).to128() ) );
#endif
      mat2 m3( m0( 0 ).to256d(), m0( 1 ).to256d() );
      CHECK( m0 == m1 );
      CHECK( m1 == m2 );
      CHECK( m0 == m3 );
      CHECK( m0( 0 ) == vec2( 1, 2 ) );
      CHECK( m0( 1 ) == vec2( 6, 7 ) );
      CHECK( m0( 0, 0 ) == 1 );
      CHECK( m0( 0, 1 ) == 2 );
      CHECK( m0( 1, 0 ) == 6 );
      CHECK( m0( 1, 1 ) == 7 );
      mat2 m4( 77 );
      CHECK( m4( 0 ) == vec2( 77, 77 ) );
      CHECK( m4( 1 ) == vec2( 77, 77 ) );
      m4.set( 0, 1, 13.3 );
      CHECK( m4( 0, 1 ) == 13.3 );
      const mat2 &c = m0; // const access: row and element
      CHECK( c( 1 ) == m0( 1 ) );
      CHECK( c( 1, 0 ) == m0( 1, 0 ) );
    }

    TEST_CASE( "mat2_operators" ) {
      vec2 r0( 1, 2 );
      vec2 r1( 5, 6 );
      vec2 r2( 9, 10 );
      vec2 r3( 13, 14 );
      mat2 A  = mat2( r0, r1 );
      mat2 AT = transpose( A );
      mat2 B  = mat2( r3, r2 );
      mat2 BT = transpose( B );
      mat2 I  = mat2::identity();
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

    TEST_CASE( "mat2 mutators" ) {
      vec2 r0( 1, 2 );
      vec2 r1( 5, 6 );
      vec2 r2( 9, 10 );
      vec2 r3( 13, 14 );
      mat2 A  = mat2( r0, r1 );
      mat2 AT = transpose( A );
      mat2 B  = mat2( r3, r2 );
      mat2 BT = transpose( B );
      mat2 I  = mat2::identity();
      mat2 T  = A;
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

    TEST_CASE( "mat2 functions" ) {
      vec2 r0( 1, 4 );
      vec2 r1( 2, 1 );
      mat2 A( r0, r1 );
      CHECK( determinant( A ) == -7 );
      vec2 v0( 3, 5 );
      vec2 v1( 1, 4 );
      mat2 B( v0, v1 );
      CHECK( determinant( B ) == 7 );
      vec2 c0( 1, 3 );
      // Read through volatile so the optimiser can't see that det( C ) is 0 at compile time
      // (MSVC release warns C4723 for the intended division by zero in inverse( C )).
      volatile fp64 c1y = 15;
      vec2          c1( 5, c1y );
      mat2          C( c0, c1 );
      CHECK( determinant( C ) == 0 );
      mat2 invC = inverse( C );
      for( int i = 0; i < 2; ++i ) {
        for( int j = 0; j < 2; ++j ) {
          CHECK( isfinite( invC( i, j ) ) == false );
        }
      }
      mat2 invA = inverse( A );
      mat2 invB = inverse( B );
      vec2 x    = A * v0;
      CHECK( close( invA * x, v0 ) );
      if( !close( invA * x, v0 ) ) {
        CHECK( invA * x == v0 ); // add extra check if fail to show expansion
      }
      vec2 y = B * r1;
      CHECK( close( invB * y, r1 ) );
      if( !close( invB * y, r1 ) ) {
        CHECK( invB * y == r1 ); // add extra check if fail to show expansion
      }
      mat2 X = per_elem_mul( A, B );
      CHECK( X( 0 ) == vec2( 3, 20 ) );
      CHECK( X( 1 ) == vec2( 2, 4 ) );
    }

    TEST_CASE( "mat2_transpose_identity_inverse" ) {
      // det( A ) = -2, so every element of the inverse and of the products is exact
      // clang-format off
      mat2 A(    1,           2,
                 3,           4 );
      mat2 AT(   1,           3,
                 2,           4 );
      mat2 invA( -2,          1,
                 fp64( 1.5 ), fp64( -0.5 ) );
      mat2 I(    1,           0,
                 0,           1 );
      // clang-format on
      CHECK( transpose( A ) == AT );
      CHECK( transpose( transpose( A ) ) == A );
      CHECK( mat2::identity() == I );
      CHECK( inverse( A ) == invA );
      CHECK( inverse( A ) * A == I );
      CHECK( A * inverse( A ) == I );
    }

    TEST_CASE( "mat2_compare" ) {
      // clang-format off
      mat2 A( 1, 2,
              3, 4 );
      // clang-format on
      mat2 B = A;
      B.set( 1, 1, 5 );
      CHECK( A != B ); // one element differs
      CHECK( A != transpose( A ) );
      CHECK_FALSE( A != A );
      CHECK_FALSE( A == B );
      CHECK( close( A, A ) );
      CHECK( close( A, A + mat2( DEPS ) ) );
      CHECK_FALSE( close( A, A + mat2( fp64( 0.001 ) ) ) );
      CHECK_FALSE( close( A, B ) );
    }

    // The rows are vec2s: their z and w must be 0 (see vec2_unused_lanes_stay_zero).
    inline bool rows_zw_zero( const mat2 &m ) {
      vec2 r0 = m( 0 );
      vec2 r1 = m( 1 );
      return r0.z == 0 && r0.w == 0 && r1.z == 0 && r1.w == 0;
    }
    inline bool zw_zero( const vec2 &v ) { return v.z == 0 && v.w == 0; }

    TEST_CASE( "mat2_unused_lanes_stay_zero" ) {
      // clang-format off
      mat2 A( 1, 2,
              3, 4 );
      mat2 B( 5, -6,
              7,  8 );
      // clang-format on
      vec2 v( 1, -1 );
      CHECK( rows_zw_zero( A ) );
      CHECK( rows_zw_zero( mat2( 3 ) ) );
      CHECK( rows_zw_zero( mat2( v, v ) ) );
#if defined( VECMATH_HAS_SSE2 )
      CHECK( rows_zw_zero( mat2( _mm_setr_ps( 1, 2, 3, 4 ), _mm_setr_ps( 5, 6, 7, 8 ) ) ) );
#endif
      CHECK( rows_zw_zero( mat2::identity() ) );
      CHECK( rows_zw_zero( A + B ) );
      CHECK( rows_zw_zero( A - B ) );
      CHECK( rows_zw_zero( A * B ) );
      CHECK( rows_zw_zero( A * fp64( 2 ) ) );
      CHECK( rows_zw_zero( fp64( 2 ) * A ) );
      CHECK( rows_zw_zero( A / fp64( 2 ) ) );
      CHECK( rows_zw_zero( transpose( A ) ) );
      CHECK( rows_zw_zero( inverse( A ) ) );
      CHECK( rows_zw_zero( per_elem_mul( A, B ) ) );
      CHECK( zw_zero( A * v ) );
      CHECK( zw_zero( v * A ) );

      mat2 T = A;
      T += B;
      CHECK( rows_zw_zero( T ) );
      T -= B;
      CHECK( rows_zw_zero( T ) );
      T *= B;
      CHECK( rows_zw_zero( T ) );
      T *= fp64( 2 );
      CHECK( rows_zw_zero( T ) );
      T /= fp64( 2 );
      CHECK( rows_zw_zero( T ) );
    }

    // A NaN element makes == false and != true on every CPU level, as in the scalar code.
    TEST_CASE( "mat2_compare_nan" ) {
      for( uint32 r = 0; r < 2; ++r ) {
        for( uint32 c = 0; c < 2; ++c ) {
          mat2 a( 1 );
          a.set( r, c, std::nan( "" ) );
          CHECK_FALSE( a == a );
          CHECK( a != a );
        }
      }
    }
  } // namespace mat2_test
} // namespace styx
