#pragma once
#include "../src/math.h"
#include "../src/util/random.h"
#include "../src/vecmath/vecmath.h"
#include "catch.hpp"


namespace styx {
  namespace vec3f_test {
    TEST_CASE( "vec3f_to_from_128_256" ) {
      using vecmath::vec3f;
      /*
      cast values to fp32 so that we know they can bestored exactly in
      both single and double precision
      */
      fp32 sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
           sd = fp32( 4.8893727 );
      vec3f a( sa, sb, sc );
      CHECK( vec3f( a.to256d() ) == a );
      CHECK( vec3f( a.to256d() ).x == sa );
      CHECK( vec3f( a.to256d() ).y == sb );
      CHECK( vec3f( a.to256d() ).z == sc );
      CHECK( vec3f( a.to128() ) == a );
      CHECK( vec3f( a.to128() ).x == sa );
      CHECK( vec3f( a.to128() ).y == sb );
      CHECK( vec3f( a.to128() ).z == sc );
    }

    TEST_CASE( "vec3f_get_set" ) {
      using vecmath::vec3f;
      fp32 sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
           sd = fp32( 4.8893727 );
      vec3f a( sa, sb, sc );
      CHECK( a.x == sa );
      CHECK( a.y == sb );
      CHECK( a.z == sc );
      CHECK( a.x == a( 0 ) );
      CHECK( a.y == a( 1 ) );
      CHECK( a.z == a( 2 ) );
      a.x = sd;
      a.y = sc;
      a.z = sb;
      CHECK( a.x == sd );
      CHECK( a.y == sc );
      CHECK( a.z == sb );
      CHECK( a.x == a( 0 ) );
      CHECK( a.y == a( 1 ) );
      CHECK( a.z == a( 2 ) );
    }

    TEST_CASE( "vec3f_function_test" ) {
      using vecmath::vec3f;
      fp32  EPS = fp32( 5e-8 );
      fp32  s1 = fp32( 1 ), s2 = fp32( 2 ), s3 = fp32( 3 ), s4 = fp32( 4 ), s5 = fp32( 5 );
      fp32  s05 = fp32( 0.5 );
      vec3f a( s1, s2, s3 );
      vec3f b( s4, s3, s2 );
      vec3f d( s1 );
      CHECK( len_sqr( d ) == s3 );
      /* need eps as sqrt is an aproximation */
      CHECK( len( d ) * len( d ) <= s3 + EPS );
      CHECK( len( d ) * len( d ) >= s3 - EPS );
      CHECK( len( norm( a ) ) <= s1 + EPS );
      CHECK( len( norm( a ) ) >= s1 - EPS );
      vec3f e = d;
      e /= s2;
      CHECK( len_sqr( e ) == s05 * s05 * s3 );
      CHECK( len_sqr( d / e ) == s2 * s2 * s3 );
      CHECK( clamp( a - b, emin( a, b ), emax( a, b ) ) == vec3f( a.x, a.y, b.z ) );
      CHECK( dot( a, b ) == s1 * s4 + s2 * s3 + s3 * s2 );

      CHECK( cross( vec3f( 1, 0, 0 ), vec3f( 0, 1, 0 ) ) == vec3f( 0, 0, 1 ) );
      vec3f x = norm( cross( a, b ) );
      vec3f y = norm( cross( x, a ) );
      vec3f z = norm( cross( x, y ) );
      CHECK( abs( dot( x, y ) ) <= EPS );
      CHECK( abs( dot( x, z ) ) <= EPS );
      CHECK( abs( dot( y, z ) ) <= EPS );

      CHECK( sgn( vec3f( 0.0 ) ) == vec3f( 1.0 ) );
      CHECK( sgn( vec3f( -0.0 ) ) == vec3f( -1.0 ) );
      vec3f r( fp32( util::frand( -8.0e10, 8.0e10 ) ), fp32( util::frand( -8.0e10, 8.0e10 ) ),
               fp32( util::frand( -8.0e10, 8.0e10 ) ) );
      vec3f sr = sgn( r );
      CHECK( math::sgn( r( 0 ) ) == sr( 0 ) );
      CHECK( math::sgn( r( 1 ) ) == sr( 1 ) );
      CHECK( math::sgn( r( 2 ) ) == sr( 2 ) );
    }

    TEST_CASE( "vec3f_operator_test" ) {
      using vecmath::vec3f;
      fp32 s1 = fp32( 1 ), s2 = fp32( 2 ), s3 = fp32( 3 ), s4 = fp32( 4 ), s5 = fp32( 5 ),
           s6 = fp32( 6 );
      vec3f a( s1, s2, s3 );
      vec3f b( s3, s4, s5 );

      CHECK( a / b == vec3f( a.x / b.x, a.y / b.y, a.z / b.z ) );
      CHECK( b / a == vec3f( b.x / a.x, b.y / a.y, b.z / a.z ) );
      CHECK( s5 / a == vec3f( s5 / s1, s5 / s2, s5 / s3 ) );
      CHECK( a / s5 == vec3f( s1 / s5, s2 / s5, s3 / s5 ) );

      CHECK( a * b == vec3f( a.x * b.x, a.y * b.y, a.z * b.z ) );
      CHECK( b * a == vec3f( b.x * a.x, b.y * a.y, b.z * a.z ) );
      CHECK( s5 * a == vec3f( s5 * s1, s5 * s2, s5 * s3 ) );
      CHECK( a * s5 == vec3f( s1 * s5, s2 * s5, s3 * s5 ) );

      CHECK( a + b == vec3f( a.x + b.x, a.y + b.y, a.z + b.z ) );
      CHECK( b + a == vec3f( b.x + a.x, b.y + a.y, b.z + a.z ) );
      CHECK( s5 + a == vec3f( s5 + a.x, s5 + a.y, s5 + a.z ) );
      CHECK( a + s5 == vec3f( s1 + s5, s2 + s5, s3 + s5 ) );

      CHECK( a - b == vec3f( a.x - b.x, a.y - b.y, a.z - b.z ) );
      CHECK( b - a == vec3f( b.x - a.x, b.y - a.y, b.z - a.z ) );
      CHECK( s5 - a == vec3f( s5 - s1, s5 - s2, s5 - s3 ) );
      CHECK( a - s5 == vec3f( s1 - s5, s2 - s5, s3 - s5 ) );
    }

    TEST_CASE( "vec3f_asignment_test" ) {
      using vecmath::vec3f;
      fp32 s1 = fp32( 1 ), s2 = fp32( 2 ), s3 = fp32( 3 ), s4 = fp32( 4 ), s5 = fp32( 5 ),
           s6 = fp32( 6 );
      vec3f a( s1, s2, s3 );
      vec3f b( s4, s3, s2 );
      vec3f c = a;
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
  } // namespace vec3f_test
} // namespace styx