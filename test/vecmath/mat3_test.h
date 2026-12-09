#pragma once

namespace styx {
  namespace mat3_test {
    TEST_CASE( "mat3_create_access" ) {
      mat3 m0( 1, 2, 3, 5, 6, 7, 9, 10, 11 );
      mat3 m1( vec3( 1, 2, 3 ), vec3( 5, 6, 7 ), vec3( 9, 10, 11 ) );
#if defined( VECMATH_HAS_SSE2 )
      mat3 m2( __m128( m0( 0 ).to128() ), __m128( m0( 1 ).to128() ), __m128( m0( 2 ).to128() ) );
#else
      mat3 m2( vec3( m0( 0 ).to128() ), vec3( m0( 1 ).to128() ), vec3( m0( 2 ).to128() ) );
#endif
      mat3 m3( m0( 0 ).to256d(), m0( 1 ).to256d(), m0( 2 ).to256d() );
      CHECK( m0 == m1 );
      CHECK( m1 == m2 );
      CHECK( m0 == m3 );
      CHECK( m0( 0 ) == vec3( 1, 2, 3 ) );
      CHECK( m0( 1 ) == vec3( 5, 6, 7 ) );
      CHECK( m0( 2 ) == vec3( 9, 10, 11 ) );
      CHECK( m0( 0, 0 ) == 1 );
      CHECK( m0( 0, 1 ) == 2 );
      CHECK( m0( 0, 2 ) == 3 );
      CHECK( m0( 1, 0 ) == 5 );
      CHECK( m0( 1, 1 ) == 6 );
      CHECK( m0( 1, 2 ) == 7 );
      CHECK( m0( 2, 0 ) == 9 );
      CHECK( m0( 2, 1 ) == 10 );
      CHECK( m0( 2, 2 ) == 11 );
      mat3 m4( 77 );
      CHECK( m4( 0 ) == vec3( 77, 77, 77 ) );
      CHECK( m4( 1 ) == vec3( 77, 77, 77 ) );
      CHECK( m4( 2 ) == vec3( 77, 77, 77 ) );
      m4.set( 2, 1, 13.3 );
      CHECK( m4( 2, 1 ) == 13.3 );
      const mat3 &c = m0; // const access: row and element
      CHECK( c( 1 ) == m0( 1 ) );
      CHECK( c( 1, 0 ) == m0( 1, 0 ) );
    }

    TEST_CASE( "mat3_operators" ) {
      vec3 r0( 1, 2, 3 );
      vec3 r1( 5, 6, 7 );
      vec3 r2( 9, 10, 11 );
      vec3 r3( 13, 14, 15 );
      mat3 A  = mat3( r0, r1, r2 );
      mat3 AT = transpose( A );
      mat3 B  = mat3( r3, r2, r1 );
      mat3 BT = transpose( B );
      mat3 I  = mat3::identity();
      CHECK( ( A + B )( 0 ) == r0 + r3 );
      CHECK( ( A + B )( 1 ) == r1 + r2 );
      CHECK( ( A + B )( 2 ) == r2 + r1 );
      CHECK( ( A - B )( 0 ) == r0 - r3 );
      CHECK( ( A - B )( 1 ) == r1 - r2 );
      CHECK( ( A - B )( 2 ) == r2 - r1 );
      for( int i = 0; i < 3; ++i ) {
        for( int j = 0; j < 3; ++j ) {
          CHECK( ( A * B )( i, j ) == dot( A( i ), BT( j ) ) );
        }
      }
      CHECK( ( A * I ) == A );
      CHECK( A == ( I * A ) );
      CHECK( ( A / 2 )( 0, 0 ) == 0.5 );
      CHECK( ( A / 2 )( 0 ) == ( r0 / 2 ) );
      CHECK( ( A / 2 )( 1 ) == ( r1 / 2 ) );
      CHECK( ( A / 2 )( 2 ) == ( r2 / 2 ) );
      CHECK( ( A * 2 )( 0, 0 ) == 2 );
      CHECK( ( A * 2.0 )( 0 ) == ( r0 * 2.0 ) );
      CHECK( ( A * 2.0 )( 1 ) == ( r1 * 2.0 ) );
      CHECK( ( A * 2.0 )( 2 ) == ( r2 * 2.0 ) );
      CHECK( ( 4 * A )( 0, 0 ) == 4 );
      CHECK( ( 4 * A )( 0 ) == ( 4 * r0 ) );
      CHECK( ( 4 * A )( 1 ) == ( 4 * r1 ) );
      CHECK( ( 4 * A )( 2 ) == ( 4 * r2 ) );
      CHECK( ( A * r0 ).x == dot( A( 0 ), r0 ) );
      CHECK( ( A * r0 ).y == dot( A( 1 ), r0 ) );
      CHECK( ( A * r0 ).z == dot( A( 2 ), r0 ) );
      CHECK( ( r1 * B ).x == dot( BT( 0 ), r1 ) );
      CHECK( ( r1 * B ).y == dot( BT( 1 ), r1 ) );
      CHECK( ( r1 * B ).z == dot( BT( 2 ), r1 ) );
    }

    TEST_CASE( "mat3 mutators" ) {
      vec3 r0( 1, 2, 3 );
      vec3 r1( 5, 6, 7 );
      vec3 r2( 9, 10, 11 );
      vec3 r3( 13, 14, 15 );
      mat3 A  = mat3( r0, r1, r2 );
      mat3 AT = transpose( A );
      mat3 B  = mat3( r3, r2, r1 );
      mat3 BT = transpose( B );
      mat3 I  = mat3::identity();
      mat3 T  = A;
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

    TEST_CASE( "mat3 functions" ) {
      vec3 r0( 1, 4, 3 );
      vec3 r1( 2, 1, 5 );
      vec3 r2( 3, 2, 1 );
      mat3 A( r0, r1, r2 );
      CHECK( determinant( A ) == 46 );
      vec3 v0( 3, 5, 1 );
      vec3 v1( 1, 4, 2 );
      vec3 v2( 7, 1, 9 );
      mat3 B( v0, v1, v2 );
      CHECK( determinant( B ) == 100 );
      vec3 c0( 1, 3, 9 );
      vec3 c1( 5, 8, 4 );
      // Read through volatile so the optimiser can't see that det( C ) is 0 at compile time
      // (MSVC release warns C4723 for the intended division by zero in inverse( C )).
      volatile fp64 c2z = 8;
      vec3          c2( 10, 16, c2z );
      mat3          C( c0, c1, c2 );
      CHECK( determinant( C ) == 0 );
      mat3 invC = inverse( C );
      for( int i = 0; i < 3; ++i ) {
        for( int j = 0; j < 3; ++j ) {
          CHECK( isfinite( invC( i, j ) ) == false );
        }
      }
      mat3 invA = inverse( A );
      mat3 invB = inverse( B );
      vec3 x    = A * v0;
      CHECK( close( invA * x, v0 ) );
      if( !close( invA * x, v0 ) ) {
        CHECK( invA * x == v0 ); // add extra check if fail to show expansion
      }
      vec3 y = B * r2;
      CHECK( close( invB * y, r2 ) );
      if( !close( invB * y, r2 ) ) {
        CHECK( invB * y == r2 ); // add extra check if fail to show expansion
      }
      mat3 X = per_elem_mul( A, B );
      CHECK( X( 0 ) == vec3( 3, 20, 3 ) );
      CHECK( X( 1 ) == vec3( 2, 4, 10 ) );
      CHECK( X( 2 ) == vec3( 21, 2, 9 ) );
    }

    // A NaN element makes == false and != true on every CPU level, as in the scalar code.
    TEST_CASE( "mat3_compare_nan" ) {
      for( uint32 r = 0; r < 3; ++r ) {
        for( uint32 c = 0; c < 3; ++c ) {
          mat3 a( 1 );
          a.set( r, c, std::nan( "" ) );
          CHECK_FALSE( a == a );
          CHECK( a != a );
        }
      }
    }

    // The rows are vec3s: w must stay +0 after every constructor, operator and function.
    inline bool w_zero( fp64 w ) { return w == 0 && !std::signbit( w ); }
    inline bool rows_w_zero( const mat3 &m ) {
      return w_zero( m._r[0].w ) && w_zero( m._r[1].w ) && w_zero( m._r[2].w );
    }

    TEST_CASE( "mat3_unused_lanes_stay_zero" ) {
      // clang-format off
      mat3 A( 1, 2,  3,
              4, 5,  6,
              7, 8, 10 );
      mat3 B(  5, -6,  1,
               7,  8, -2,
              -3,  4,  9 );
      // clang-format on
      vec3      v( 1, -1, 2 );
      vec_union u;
      u.x = 1;
      u.y = 2;
      u.z = 3;
      u.w = 4;
      CHECK( rows_w_zero( A ) );
      CHECK( rows_w_zero( mat3( 3 ) ) );
      CHECK( rows_w_zero( mat3( v, v, v ) ) );
#if defined( VECMATH_HAS_SSE2 )
      CHECK( rows_w_zero(
        mat3( _mm_setr_ps( 1, 2, 3, 4 ), _mm_setr_ps( 5, 6, 7, 8 ), _mm_setr_ps( 9, 1, 2, 3 ) )
      ) );
#endif
      CHECK( rows_w_zero( mat3( u, u, u ) ) );
      CHECK( rows_w_zero( mat3( mat3f( 2 ) ) ) );
      CHECK( rows_w_zero( mat3::identity() ) );
      CHECK( rows_w_zero( A + B ) );
      CHECK( rows_w_zero( A - B ) );
      CHECK( rows_w_zero( A * B ) );
      CHECK( rows_w_zero( A * fp64( 2 ) ) );
      CHECK( rows_w_zero( fp64( 2 ) * A ) );
      CHECK( rows_w_zero( A / fp64( 2 ) ) );
      CHECK( rows_w_zero( transpose( A ) ) );
      CHECK( rows_w_zero( inverse( A ) ) );
      CHECK( rows_w_zero( per_elem_mul( A, B ) ) );
      CHECK( w_zero( ( A * v ).w ) );
      CHECK( w_zero( ( v * A ).w ) );
      CHECK( transpose( transpose( A ) ) == A );

      mat3 T = A;
      T += B;
      CHECK( rows_w_zero( T ) );
      T -= B;
      CHECK( rows_w_zero( T ) );
      T *= B;
      CHECK( rows_w_zero( T ) );
      T *= fp64( 2 );
      CHECK( rows_w_zero( T ) );
      T /= fp64( 2 );
      CHECK( rows_w_zero( T ) );
      T = transpose( B );
      CHECK( rows_w_zero( T ) );
    }
  } // namespace mat3_test
} // namespace styx
