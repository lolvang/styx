#pragma once
#include "../src/math.h"
#include "../src/util/random.h"
#include "../src/vecmath/vecmath.h"
#include "catch.hpp"


namespace styx {
  namespace vec2_test {
    TEST_CASE( "vec2_to_from_128_256" ) {
      using vecmath::vec2;
      /*
      cast values to fp32 so that we know they can bestored exactly in
      both single and double precision
      */
      fp64 sa = fp64( fp32( 1.2736392 ) ), sb = fp64( fp32( 2.4937838 ) ),
           sc = fp64( fp32( 3.6029289 ) ), sd = fp64( fp32( 4.8893727 ) );
      vec2 a( sa, sb );
      CHECK( vec2( a.to256d() ) == a );
      CHECK( vec2( a.to256d() ).x == sa );
      CHECK( vec2( a.to256d() ).y == sb );
      CHECK( vec2( a.to128() ) == a );
      CHECK( vec2( a.to128() ).x == sa );
      CHECK( vec2( a.to128() ).y == sb );
    }

    TEST_CASE( "vec2_get_set" ) {
      using vecmath::vec2;
      fp64 sa = fp64( fp32( 1.2736392 ) ), sb = fp64( fp32( 2.4937838 ) ),
           sc = fp64( fp32( 3.6029289 ) ), sd = fp64( fp32( 4.8893727 ) );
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
      using vecmath::vec2;
      fp64 EPS = fp64( 5e-8 );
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
      vec2 r( fp64( util::frand( -8.0e10, 8.0e10 ) ), fp64( util::frand( -8.0e10, 8.0e10 ) ) );
      vec2 sr = sgn( r );
      CHECK( math::sgn( r( 0 ) ) == sr( 0 ) );
      CHECK( math::sgn( r( 1 ) ) == sr( 1 ) );
    }

    TEST_CASE( "vec2_operator_test" ) {
      using vecmath::vec2;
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
      using vecmath::vec2;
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
  } // namespace vec2_test
} // namespace styx