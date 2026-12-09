#pragma once

namespace styx {
  namespace vec2f_test {
    TEST_CASE( "vec2f_to_from_128_256" ) {
      fp32  sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
            sd = fp32( 4.8893727 );
      vec2f a( sa, sb );
      CHECK( vec2f( a.to256d() ) == a );
      CHECK( vec2f( a.to256d() ).x == sa );
      CHECK( vec2f( a.to256d() ).y == sb );
      CHECK( vec2f( a.to128() ) == a );
      CHECK( vec2f( a.to128() ).x == sa );
      CHECK( vec2f( a.to128() ).y == sb );
    }

    TEST_CASE( "vec2f_get_set" ) {
      fp32  sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
            sd = fp32( 4.8893727 );
      vec2f a( sa, sb );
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

    TEST_CASE( "vec2f_function_test" ) {
      using xor_shift::Rng32;
      Rng32 rng = Rng32( (unsigned long)time( NULL ) );
      fp32  EPS = fp32( 5e-8 );
      CHECK( EPS > 0 );
      fp32  s1 = fp32( 1 ), s2 = fp32( 2 ), s3 = fp32( 3 ), s4 = fp32( 4 ), s5 = fp32( 5 );
      fp32  s05 = fp32( 0.5 ), s25 = fp32( 25 );
      vec2f a( s1, s2 );
      vec2f b( s4, s3 );
      vec2f d( s4, s3 );
      CHECK( len_sqr( d ) == s25 );
      /* need eps as sqrt is an aproximation */
      CHECK( len( d ) <= s5 + EPS );
      CHECK( len( d ) >= s5 - EPS );
      CHECK( len( norm( a ) ) <= s1 + EPS );
      CHECK( len( norm( a ) ) >= s1 - EPS );
      vec2f e = d;
      e /= s2;
      CHECK( len_sqr( e ) == s2 * s2 + fp32( 1.5 ) * fp32( 1.5 ) );
      CHECK( len_sqr( d / e ) == fp32( 8 ) );
      CHECK( clamp( a - b, emin( a, b ), emax( a, b ) ) == vec2f( a.x, a.y ) );
      CHECK( dot( a, b ) == s1 * s4 + s2 * s3 );

      CHECK( rot_90( vec2f( 2, 1 ) ) == vec2f( -1, 2 ) );
      CHECK( rot_n90( vec2f( 2, 1 ) ) == vec2f( 1, -2 ) );

      CHECK( sgn( vec2f( 0.0 ) ) == vec2f( 1.0 ) );
      CHECK( sgn( vec2f( -0.0 ) ) == vec2f( -1.0 ) );
      vec2f r( fp32( rng.frand( -8.0e10, 8.0e10 ) ), fp32( rng.frand( -8.0e10, 8.0e10 ) ) );
      vec2f sr = sgn( r );
      CHECK( sgn( r( 0 ) ) == sr( 0 ) );
      CHECK( sgn( r( 1 ) ) == sr( 1 ) );
    }

    TEST_CASE( "vec2f_operator_test" ) {
      fp32  s1 = fp32( 1 ), s2 = fp32( 2 ), s3 = fp32( 3 ), s4 = fp32( 4 ), s5 = fp32( 5 ),
            s6 = fp32( 6 );
      vec2f a( s1, s2 );
      vec2f b( s3, s4 );

      CHECK( a / b == vec2f( a.x / b.x, a.y / b.y ) );
      CHECK( b / a == vec2f( b.x / a.x, b.y / a.y ) );
      CHECK( s5 / a == vec2f( s5 / s1, s5 / s2 ) );
      CHECK( a / s5 == vec2f( s1 / s5, s2 / s5 ) );

      CHECK( a * b == vec2f( a.x * b.x, a.y * b.y ) );
      CHECK( b * a == vec2f( b.x * a.x, b.y * a.y ) );
      CHECK( s5 * a == vec2f( s5 * s1, s5 * s2 ) );
      CHECK( a * s5 == vec2f( s1 * s5, s2 * s5 ) );

      CHECK( a + b == vec2f( a.x + b.x, a.y + b.y ) );
      CHECK( b + a == vec2f( b.x + a.x, b.y + a.y ) );
      CHECK( s5 + a == vec2f( s5 + a.x, s5 + a.y ) );
      CHECK( a + s5 == vec2f( s1 + s5, s2 + s5 ) );

      CHECK( a - b == vec2f( a.x - b.x, a.y - b.y ) );
      CHECK( b - a == vec2f( b.x - a.x, b.y - a.y ) );
      CHECK( s5 - a == vec2f( s5 - s1, s5 - s2 ) );
      CHECK( a - s5 == vec2f( s1 - s5, s2 - s5 ) );
    }

    TEST_CASE( "vec2f_asignment_test" ) {
      fp32  s1 = fp32( 1 ), s2 = fp32( 2 ), s3 = fp32( 3 ), s4 = fp32( 4 ), s5 = fp32( 5 ),
            s6 = fp32( 6 );
      vec2f a( s1, s2 );
      vec2f b( s4, s3 );
      vec2f c = a;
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

    TEST_CASE( "vec2f_unary_and_compare" ) {
      vec2f a( 1, -2 );
      vec2f b( 1, 3 );
      CHECK( -a == vec2f( -1, 2 ) );
      CHECK( +a == a );
      CHECK( a != b );              // only y differs
      CHECK( a != vec2f( 3, -2 ) ); // only x differs
      CHECK_FALSE( a != a );
      CHECK_FALSE( a == b );
      CHECK( close( a, a ) );
      CHECK( close( a, a + FEPS ) );
      CHECK_FALSE( close( a, a + fp32( 0.001 ) ) );
      CHECK_FALSE( close( a, b ) );
    }

    TEST_CASE( "vec2f_norm_clamp_emin_emax" ) {
      CHECK( close( norm( vec2f( 3, 4 ) ), vec2f( fp32( 0.6 ), fp32( 0.8 ) ) ) );
      CHECK( close( norm( vec2f( 0, -7 ) ), vec2f( 0, -1 ) ) );
      vec2f lo( -1, -1 );
      vec2f hi( 1, 2 );
      CHECK( clamp( vec2f( -5, 5 ), lo, hi ) == vec2f( -1, 2 ) );
      CHECK( clamp( vec2f( 5, -5 ), lo, hi ) == vec2f( 1, -1 ) );
      CHECK( clamp( vec2f( fp32( 0.5 ), 0 ), lo, hi ) == vec2f( fp32( 0.5 ), 0 ) );
      CHECK( emin( vec2f( 1, 4 ), vec2f( 3, 2 ) ) == vec2f( 1, 2 ) );
      CHECK( emax( vec2f( 1, 4 ), vec2f( 3, 2 ) ) == vec2f( 3, 4 ) );
    }

    // vec2f doesn't use z and w, but they must stay 0 so that explicit conversions to vec3 / vec4
    // give zeroed lanes.
    // +0 exactly: -0 == 0, so check the sign too.
    inline bool zw_zero( const vec2f &v ) {
      return v.z == 0 && v.w == 0 && !std::signbit( v.z ) && !std::signbit( v.w );
    }

    TEST_CASE( "vec2f_unused_lanes_stay_zero" ) {
      vec2f a( 1, -2 );
      vec2f b( 3, 4 );
      fp32  s = 5;
      CHECK( zw_zero( a ) );
      CHECK( zw_zero( vec2f( s ) ) );
#if defined( VECMATH_HAS_SSE2 )
      CHECK( zw_zero( vec2f( _mm_setr_ps( 1, 2, 3, 4 ) ) ) );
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
      vec2f c( 7, 7 );
      c.z = 7;
      c.w = 7;
      c   = a;
      CHECK( c == a );
      CHECK( zw_zero( c ) );
      c.z = 7;
      c.w = 7;
#if defined( VECMATH_HAS_SSE2 )
      c = _mm_setr_ps( 1, 2, 3, 4 );
      CHECK( c == vec2f( 1, 2 ) );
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
      fp32 inf = std::numeric_limits<fp32>::infinity();
      for( fp32 t : { -s, fp32( -0.0 ), inf, -inf } ) {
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
  } // namespace vec2f_test
} // namespace styx
