#pragma once
#include "../src/math.h"
#include "../src/util/random.h"
#include "../src/vecmath/vecmath.h"
#include "catch.hpp"

#define _USE_MATH_DEFINES
#include <math.h>

namespace styx {
  namespace quat_test {
    TEST_CASE( "quat_to_from_128_256" ) {
      using vecmath::quat;
      /*
      cast values to fp32 so that we know they can bestored exactly in
      both single and double precision
      */
      fp64 sa = fp64( fp32( 1.2736392 ) ), sb = fp64( fp32( 2.4937838 ) ),
           sc = fp64( fp32( 3.6029289 ) ), sd = fp64( fp32( 4.8893727 ) );
      quat a( sa, sb, sc, sd );
      CHECK( quat( a.to256d() ) == a );
      CHECK( quat( a.to256d() ).i == sa );
      CHECK( quat( a.to256d() ).j == sb );
      CHECK( quat( a.to256d() ).k == sc );
      CHECK( quat( a.to256d() ).r == sd );
      CHECK( quat( a.to128() ) == a );
      CHECK( quat( a.to128() ).i == sa );
      CHECK( quat( a.to128() ).j == sb );
      CHECK( quat( a.to128() ).k == sc );
      CHECK( quat( a.to128() ).r == sd );
    }

    TEST_CASE( "quat_get_set" ) {
      using vecmath::quat;
      fp64 sa = fp64( fp32( 1.2736392 ) ), sb = fp64( fp32( 2.4937838 ) ),
           sc = fp64( fp32( 3.6029289 ) ), sd = fp64( fp32( 4.8893727 ) );
      quat a( sa, sb, sc, sd );
      CHECK( a.i == sa );
      CHECK( a.j == sb );
      CHECK( a.k == sc );
      CHECK( a.r == sd );
      CHECK( a.i == a( 0 ) );
      CHECK( a.j == a( 1 ) );
      CHECK( a.k == a( 2 ) );
      CHECK( a.r == a( 3 ) );
      a.i = sd;
      a.j = sc;
      a.k = sb;
      a.r = sa;
      CHECK( a.i == sd );
      CHECK( a.j == sc );
      CHECK( a.k == sb );
      CHECK( a.r == sa );
      CHECK( a.i == a( 0 ) );
      CHECK( a.j == a( 1 ) );
      CHECK( a.k == a( 2 ) );
      CHECK( a.r == a( 3 ) );
    }

    TEST_CASE( "quat_function_test" ) {
      using vecmath::quat;
      using vecmath::vec3;
      fp64 s1 = fp64( 1 ), s2 = fp64( 2 ), s3 = fp64( 3 ), s4 = fp64( 4 ), s5 = fp64( 5 );
      quat a( s1, s2, s3, s4 );
      quat b( s4, s3, s2, s1 );
      quat d( s1, s1, s1, s1 );
      CHECK( len_sqr( d ) == s4 );
      CHECK( len( d ) == s2 );
      CHECK( norm( d ) == quat( fp64( 0.5 ) ) );
      /* need eps as sqrt is an aproximation */
      CHECK( len( norm( a ) ) <= s1 + math::reps( s1 ) );
      CHECK( len( norm( a ) ) >= s1 - math::reps( s1 ) );
      CHECK( clamp( a - b, emin( a, b ), emax( a, b ) ) == quat( a.i, a.j, b.k, s3 ) );
      CHECK( dot( a, b ) == s1 * s4 + s2 * s3 + s3 * s2 + s4 * s1 );
      vec3 v = vecmath::rotate( vec3( 0, 1, 2 ),
                                quat::rotation( norm( vec3( 1, 0, 0 ) ), fp64( M_PI * 0.5 ) ) );
      CHECK( len( v - vec3( 0, -2, 1 ) ) < 2 * math::reps( len( v ) ) );
      v = rotate( vec3( 1, 2, 0 ), quat::rotation( norm( vec3( 0, 0, 1 ) ), fp64( M_PI * 0.5 ) ) );
      CHECK( len( v - vec3( -2, 1, 0 ) ) < 2 * math::reps( len( v ) ) );
    }

    TEST_CASE( "quat_operator_test" ) {
      using vecmath::quat;
      fp64 s1 = fp64( 1 ), s2 = fp64( 2 ), s3 = fp64( 3 ), s4 = fp64( 4 ), s5 = fp64( 5 ),
           s6 = fp64( 6 );
      quat a( s1, s2, s3, s4 );
      quat b( s3, s4, s5, s6 );
      quat ab( ( a.r * b.i + a.i * b.r + a.j * b.k - a.k * b.j ),
               ( a.r * b.j - a.i * b.k + a.j * b.r + a.k * b.i ),
               ( a.r * b.k + a.i * b.j - a.j * b.i + a.k * b.r ),
               ( a.r * b.r - a.i * b.i - a.j * b.j - a.k * b.k ) );

      quat ba( ( b.r * a.i + b.i * a.r + b.j * a.k - b.k * a.j ),
               ( b.r * a.j - b.i * a.k + b.j * a.r + b.k * a.i ),
               ( b.r * a.k + b.i * a.j - b.j * a.i + b.k * a.r ),
               ( b.r * a.r - b.i * a.i - b.j * a.j - b.k * a.k ) );


      CHECK( a * b == ab );
      CHECK( b * a == ba );
      CHECK( a * b != b * a );
      CHECK( s5 * a == quat( s5 * s1, s5 * s2, s5 * s3, s5 * s4 ) );
      CHECK( a * s5 == quat( s1 * s5, s2 * s5, s3 * s5, s4 * s5 ) );

      CHECK( a / s5 == quat( s1 / s5, s2 / s5, s3 / s5, s4 / s5 ) );

      CHECK( a + b == quat( a.i + b.i, a.j + b.j, a.k + b.k, a.r + b.r ) );
      CHECK( b + a == quat( b.i + a.i, b.j + a.j, b.k + a.k, b.r + a.r ) );
      CHECK( quat( s5 ) + a == quat( s5 + a.i, s5 + a.j, s5 + a.k, s5 + a.r ) );
      CHECK( a + quat( s5 ) == quat( s1 + s5, s2 + s5, s3 + s5, s4 + s5 ) );

      CHECK( a - b == quat( a.i - b.i, a.j - b.j, a.k - b.k, a.r - b.r ) );
      CHECK( b - a == quat( b.i - a.i, b.j - a.j, b.k - a.k, b.r - a.r ) );
      CHECK( quat( s5 ) - a == quat( s5 - s1, s5 - s2, s5 - s3, s5 - s4 ) );
      CHECK( a - quat( s5 ) == quat( s1 - s5, s2 - s5, s3 - s5, s4 - s5 ) );

      CHECK( sgn( quat( 0.0 ) ) == quat( 1.0 ) );
      CHECK( sgn( quat( -0.0 ) ) == quat( -1.0 ) );
      quat r( fp64( util::frand( -8.0e10, 8.0e10 ) ), fp64( util::frand( -8.0e10, 8.0e10 ) ),
              fp64( util::frand( -8.0e10, 8.0e10 ) ), fp64( util::frand( -8.0e10, 8.0e10 ) ) );
      quat sr = sgn( r );
      CHECK( math::sgn( r( 0 ) ) == sr( 0 ) );
      CHECK( math::sgn( r( 1 ) ) == sr( 1 ) );
      CHECK( math::sgn( r( 2 ) ) == sr( 2 ) );
      CHECK( math::sgn( r( 3 ) ) == sr( 3 ) );
    }


    TEST_CASE( "quat_asignment_test" ) {
      using vecmath::quat;
      fp64 s1 = fp64( 1 ), s2 = fp64( 2 ), s3 = fp64( 3 ), s4 = fp64( 4 ), s5 = fp64( 5 ),
           s6 = fp64( 6 );
      quat a( s1, s2, s3, s4 );
      quat b( s4, s3, s2, s1 );
      quat c = a;
      CHECK( a == c );
      c = a;
      c *= s2;
      CHECK( a * s2 == c );
      CHECK( s2 * a == c );
      c = a;
      c += quat( s3 );
      CHECK( quat( s3 ) + a == c );
      CHECK( a + quat( s3 ) == c );
      c = a;
      c -= quat( s5 );
      CHECK( a - quat( s5 ) == c );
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
    }
  } // namespace quat_test
} // namespace styx