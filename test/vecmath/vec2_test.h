#pragma once

namespace styx {
  namespace vec2_test {
    TEST_CASE( "vec2_to_from_128_256" ) {
      fp64 sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
           sd = fp32( 4.8893727 );
      vec2 a( sa, sb );
      CHECK( vec2( a.to256d() ) == a );
      CHECK( vec2( a.to256d() ).x == sa );
      CHECK( vec2( a.to256d() ).y == sb );
      CHECK( vec2( a.to128() ) == a );
      CHECK( vec2( a.to128() ).x == sa );
      CHECK( vec2( a.to128() ).y == sb );
    }

    TEST_CASE( "vec2_get_set" ) {
      fp64 sa = fp64( 1.2736392 ), sb = fp64( 2.4937838 ), sc = fp64( 3.6029289 ),
           sd = fp64( 4.8893727 );
      vec2 a( sa, sb );
      CHECK( a.x == sa );
      CHECK( a.y == sb );
      CHECK( a.x == a( 0 ) );
      CHECK( a.y == a( 1 ) );
      a.x = sc;
      a.y = sd;
      CHECK( a.x == sc );
      CHECK( a.y == sd );
      CHECK( a.x == a( 0 ) );
      CHECK( a.y == a( 1 ) );
    }

    TEST_CASE( "vec2_function_test" ) {
      using xor_shift::Rng32;
      Rng32 rng = Rng32( (unsigned long)time( NULL ) );
      fp64  EPS = fp64( 5e-8 );
      CHECK( EPS > 0 );
      fp64 s1 = fp64( 1 ), s2 = fp64( 2 ), s3 = fp64( 3 ), s4 = fp64( 4 ), s5 = fp64( 5 );
      fp64 s05 = fp64( 0.5 ), s25 = fp64( 25 );
      vec2 a( s1, s2 );
      vec2 b( s4, s3 );
      vec2 d( s4, s3 );
      CHECK( len_sqr( d ) == s25 );
      /* need eps as sqrt is an aproximation */
      CHECK( len( d ) <= s5 + EPS );
      CHECK( len( d ) >= s5 - EPS );
      CHECK( len( norm( a ) ) <= s1 + EPS );
      CHECK( len( norm( a ) ) >= s1 - EPS );
      vec2 e = d;
      e /= s2;
      CHECK( len_sqr( e ) == s2 * s2 + fp64( 1.5 ) * fp64( 1.5 ) );
      CHECK( len_sqr( d / e ) == fp64( 8 ) );
      CHECK( clamp( a - b, emin( a, b ), emax( a, b ) ) == vec2( a.x, a.y ) );
      CHECK( dot( a, b ) == s1 * s4 + s2 * s3 );

      CHECK( rot_90( vec2( 2, 1 ) ) == vec2( -1, 2 ) );
      CHECK( rot_n90( vec2( 2, 1 ) ) == vec2( 1, -2 ) );

      CHECK( sgn( vec2( 0.0 ) ) == vec2( 1.0 ) );
      CHECK( sgn( vec2( -0.0 ) ) == vec2( -1.0 ) );
      vec2 r( fp64( rng.frand( -8.0e10, 8.0e10 ) ), fp64( rng.frand( -8.0e10, 8.0e10 ) ) );
      vec2 sr = sgn( r );
      CHECK( sgn( r( 0 ) ) == sr( 0 ) );
      CHECK( sgn( r( 1 ) ) == sr( 1 ) );
    }

    TEST_CASE( "vec2_operator_test" ) {
      fp64 s1 = fp64( 1 ), s2 = fp64( 2 ), s3 = fp64( 3 ), s4 = fp64( 4 ), s5 = fp64( 5 ),
           s6 = fp64( 6 );
      vec2 a( s1, s2 );
      vec2 b( s3, s4 );

      CHECK( a / b == vec2( a.x / b.x, a.y / b.y ) );
      CHECK( b / a == vec2( b.x / a.x, b.y / a.y ) );
      CHECK( s5 / a == vec2( s5 / s1, s5 / s2 ) );
      CHECK( a / s5 == vec2( s1 / s5, s2 / s5 ) );

      CHECK( a * b == vec2( a.x * b.x, a.y * b.y ) );
      CHECK( b * a == vec2( b.x * a.x, b.y * a.y ) );
      CHECK( s5 * a == vec2( s5 * s1, s5 * s2 ) );
      CHECK( a * s5 == vec2( s1 * s5, s2 * s5 ) );

      CHECK( a + b == vec2( a.x + b.x, a.y + b.y ) );
      CHECK( b + a == vec2( b.x + a.x, b.y + a.y ) );
      CHECK( s5 + a == vec2( s5 + a.x, s5 + a.y ) );
      CHECK( a + s5 == vec2( s1 + s5, s2 + s5 ) );

      CHECK( a - b == vec2( a.x - b.x, a.y - b.y ) );
      CHECK( b - a == vec2( b.x - a.x, b.y - a.y ) );
      CHECK( s5 - a == vec2( s5 - s1, s5 - s2 ) );
      CHECK( a - s5 == vec2( s1 - s5, s2 - s5 ) );
    }

    TEST_CASE( "vec2_asignment_test" ) {
      fp64 s1 = fp64( 1 ), s2 = fp64( 2 ), s3 = fp64( 3 ), s4 = fp64( 4 ), s5 = fp64( 5 ),
           s6 = fp64( 6 );
      vec2 a( s1, s2 );
      vec2 b( s4, s3 );
      vec2 c = a;
      CHECK( a == c );
      c = a;
      c *= s2;
      CHECK( a * s2 == c );
      CHECK( s2 * a == c );
      c = a;
      c += s3 / s2;
      CHECK( s3 / s2 + a == c );
      CHECK( a + s3 / s2 == c );
      c = a;
      c -= s5 / s2;
      CHECK( a - s5 / s2 == c );
      c = a;
      c /= s2;
      CHECK( a / s2 == c );

      c = a;
      c += b;
      CHECK( a + b == c );
      c = a;
      c -= b;
      CHECK( a - b == c );
      c = a;
      c *= b;
      CHECK( a * b == c );
      c = a;
      c /= b;
      CHECK( a / b == c );
    }

    TEST_CASE( "vec2_unary_and_compare" ) {
      vec2 a( 1, -2 );
      vec2 b( 1, 3 );
      CHECK( -a == vec2( -1, 2 ) );
      CHECK( +a == a );
      CHECK( a != b );             // only y differs
      CHECK( a != vec2( 3, -2 ) ); // only x differs
      CHECK_FALSE( a != a );
      CHECK_FALSE( a == b );
      CHECK( close( a, a ) );
      CHECK( close( a, a + DEPS ) );
      CHECK_FALSE( close( a, a + fp64( 0.001 ) ) );
      CHECK_FALSE( close( a, b ) );
    }

    TEST_CASE( "vec2_norm_clamp_emin_emax" ) {
      CHECK( close( norm( vec2( 3, 4 ) ), vec2( fp64( 0.6 ), fp64( 0.8 ) ) ) );
      CHECK( close( norm( vec2( 0, -7 ) ), vec2( 0, -1 ) ) );
      vec2 lo( -1, -1 );
      vec2 hi( 1, 2 );
      CHECK( clamp( vec2( -5, 5 ), lo, hi ) == vec2( -1, 2 ) );
      CHECK( clamp( vec2( 5, -5 ), lo, hi ) == vec2( 1, -1 ) );
      CHECK( clamp( vec2( fp64( 0.5 ), 0 ), lo, hi ) == vec2( fp64( 0.5 ), 0 ) );
      CHECK( emin( vec2( 1, 4 ), vec2( 3, 2 ) ) == vec2( 1, 2 ) );
      CHECK( emax( vec2( 1, 4 ), vec2( 3, 2 ) ) == vec2( 3, 4 ) );
    }

    // vec2 doesn't use z and w, but they must stay 0 so that explicit conversions to vec3 / vec4
    // give zeroed lanes.
    // +0 exactly: -0 == 0, so check the sign too.
    inline bool zw_zero( const vec2 &v ) {
      return v.z == 0 && v.w == 0 && !std::signbit( v.z ) && !std::signbit( v.w );
    }

    TEST_CASE( "vec2_unused_lanes_stay_zero" ) {
      vec2 a( 1, -2 );
      vec2 b( 3, 4 );
      fp64 s = 5;
      CHECK( zw_zero( a ) );
      CHECK( zw_zero( vec2( s ) ) );
#if defined( VECMATH_HAS_SSE2 )
      CHECK( zw_zero( vec2( _mm_setr_ps( 1, 2, 3, 4 ) ) ) );
#endif
      CHECK( zw_zero( -a ) );
      CHECK( zw_zero( +a ) );
      CHECK( zw_zero( a + b ) );
      CHECK( zw_zero( a + s ) );
      CHECK( zw_zero( s + a ) );
      CHECK( zw_zero( a - b ) );
      CHECK( zw_zero( a - s ) );
      CHECK( zw_zero( s - a ) );
      CHECK( zw_zero( a * b ) );
      CHECK( zw_zero( a * s ) );
      CHECK( zw_zero( s * a ) );
      CHECK( zw_zero( a / b ) );
      CHECK( zw_zero( a / s ) );
      CHECK( zw_zero( s / a ) );
      CHECK( zw_zero( norm( a ) ) );
      CHECK( zw_zero( clamp( a, -b, b ) ) );
      CHECK( zw_zero( emin( a, b ) ) );
      CHECK( zw_zero( emax( a, b ) ) );
      CHECK( zw_zero( rot_90( a ) ) );
      CHECK( zw_zero( rot_n90( a ) ) );
      CHECK( zw_zero( sgn( a ) ) );

      // assignment overwrites all four lanes, whatever z and w held before
      vec2 c( 7, 7 );
      c.z = 7;
      c.w = 7;
      c   = a;
      CHECK( c == a );
      CHECK( zw_zero( c ) );
      c.z = 7;
      c.w = 7;
#if defined( VECMATH_HAS_SSE2 )
      c = _mm_setr_ps( 1, 2, 3, 4 );
      CHECK( c == vec2( 1, 2 ) );
      CHECK( zw_zero( c ) );
#endif

      c = a;
      c += b;
      CHECK( zw_zero( c ) );
      c += s;
      CHECK( zw_zero( c ) );
      c -= b;
      CHECK( zw_zero( c ) );
      c -= s;
      CHECK( zw_zero( c ) );
      c *= b;
      CHECK( zw_zero( c ) );
      c *= s;
      CHECK( zw_zero( c ) );
      c /= b;
      CHECK( zw_zero( c ) );
      c /= s;
      CHECK( zw_zero( c ) );

      // z and w times a negative or infinite scalar are -0 or NaN: they must be cleared
      fp64 inf = std::numeric_limits<fp64>::infinity();
      for( fp64 t : { -s, fp64( -0.0 ), inf, -inf } ) {
        CHECK( zw_zero( a * t ) );
        CHECK( zw_zero( t * a ) );
        CHECK( zw_zero( a / t ) );
        c = a;
        c *= t;
        CHECK( zw_zero( c ) );
        c = a;
        c /= t;
        CHECK( zw_zero( c ) );
      }
    }

    // A NaN element makes == false and != true on every CPU level, as in the scalar code.
    TEST_CASE( "vec2_compare_nan" ) {
      fp64 n = std::nan( "" );
      {
        vec2 a( n, 2 );
        CHECK_FALSE( a == a );
        CHECK( a != a );
      }
      {
        vec2 a( 1, n );
        CHECK_FALSE( a == a );
        CHECK( a != a );
      }
    }
  } // namespace vec2_test
} // namespace styx
