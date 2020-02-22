#pragma once
#include "../src/math.h"
#include "../src/util/random.h"
#include "../src/vecmath/vecmath.h"
#include "catch.hpp"


namespace styx {
  namespace vec2f_test {
    TEST_CASE( "vec2f_to_from_128_256" ) {
      using vecmath::vec2f;
      /*
      cast values to fp32 so that we know they can bestored exactly in
      both single and double precision
      */
      fp32 sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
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
      using vecmath::vec2f;
      fp32 sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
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
      using vecmath::vec2f;
      fp32 EPS = fp32( 5e-8 );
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
      vec2f r( fp32( util::frand( -8.0e10, 8.0e10 ) ), fp32( util::frand( -8.0e10, 8.0e10 ) ) );
      vec2f sr = sgn( r );
      CHECK( math::sgn( r( 0 ) ) == sr( 0 ) );
      CHECK( math::sgn( r( 1 ) ) == sr( 1 ) );
    }

    TEST_CASE( "vec2f_operator_test" ) {
      using vecmath::vec2f;
      fp32 s1 = fp32( 1 ), s2 = fp32( 2 ), s3 = fp32( 3 ), s4 = fp32( 4 ), s5 = fp32( 5 ),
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
      using vecmath::vec2f;
      fp32 s1 = fp32( 1 ), s2 = fp32( 2 ), s3 = fp32( 3 ), s4 = fp32( 4 ), s5 = fp32( 5 ),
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
  } // namespace vec2f_test
} // namespace styx