#pragma once

namespace styx {
  namespace vec4_test {
    TEST_CASE( "vec4_to_from_128_256" ) {
      fp64 sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
           sd = fp32( 4.8893727 );
      vec4 a( sa, sb, sc, sd );
      CHECK( vec4( a.to256d() ) == a );
      CHECK( vec4( a.to256d() ).x == sa );
      CHECK( vec4( a.to256d() ).y == sb );
      CHECK( vec4( a.to256d() ).z == sc );
      CHECK( vec4( a.to256d() ).w == sd );
      CHECK( vec4( a.to128() ) == a );
      CHECK( vec4( a.to128() ).x == sa );
      CHECK( vec4( a.to128() ).y == sb );
      CHECK( vec4( a.to128() ).z == sc );
      CHECK( vec4( a.to128() ).w == sd );
    }

    TEST_CASE( "vec4_from_vec3_and_w" ) {
      vec3 v( 1.5, -2.25, 3.75 );
      CHECK( vec4( v, 4.5 ) == vec4( 1.5, -2.25, 3.75, 4.5 ) );
      CHECK( vec4( v, -0.0 ).w == 0 );
      CHECK( std::signbit( vec4( v, -0.0 ).w ) );
      CHECK( vec4( v, 1 ) == vec4( v.x, v.y, v.z, 1 ) );
    }

    TEST_CASE( "vec4_get_set" ) {
      fp64 sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
           sd = fp32( 4.8893727 );
      vec4 a( sa, sb, sc, sd );
      CHECK( a.x == sa );
      CHECK( a.y == sb );
      CHECK( a.z == sc );
      CHECK( a.w == sd );
      CHECK( a.x == a( 0 ) );
      CHECK( a.y == a( 1 ) );
      CHECK( a.z == a( 2 ) );
      CHECK( a.w == a( 3 ) );
      a.x = sd;
      a.y = sc;
      a.z = sb;
      a.w = sa;
      CHECK( a.x == sd );
      CHECK( a.y == sc );
      CHECK( a.z == sb );
      CHECK( a.w == sa );
      CHECK( a.x == a( 0 ) );
      CHECK( a.y == a( 1 ) );
      CHECK( a.z == a( 2 ) );
      CHECK( a.w == a( 3 ) );
    }

    TEST_CASE( "vec4_function_test" ) {
      fp64 s1 = fp64( 1 ), s2 = fp64( 2 ), s3 = fp64( 3 ), s4 = fp64( 4 ), s5 = fp64( 5 );
      vec4 a( s1, s2, s3, s4 );
      vec4 b( s4, s3, s2, s1 );
      vec4 d( s1, s1, s1, s1 );
      CHECK( len_sqr( d ) == s4 );
      CHECK( len( d ) == s2 );
      CHECK( norm( d ) == vec4( 0.5f ) );
      /* need eps as sqrt is an aproximation */
      CHECK( len( norm( a ) ) <= s1 + reps( s1 ) );
      CHECK( len( norm( a ) ) >= s1 - reps( s1 ) );
      CHECK( clamp( a - b, emin( a, b ), emax( a, b ) ) == vec4( a.x, a.y, b.z, s3 ) );
      CHECK( dot( a, b ) == s1 * s4 + s2 * s3 + s3 * s2 + s4 * s1 );
    }

    TEST_CASE( "vec4_operator_test" ) {
      using xor_shift::Rng32;
      Rng32 rng = Rng32( (unsigned long)time( NULL ) );
      fp64  s1 = fp64( 1 ), s2 = fp64( 2 ), s3 = fp64( 3 ), s4 = fp64( 4 ), s5 = fp64( 5 ),
            s6 = fp64( 6 );
      vec4  a( s1, s2, s3, s4 );
      vec4  b( s3, s4, s5, s6 );

      CHECK( a / b == vec4( a.x / b.x, a.y / b.y, a.z / b.z, a.w / b.w ) );
      CHECK( b / a == vec4( b.x / a.x, b.y / a.y, b.z / a.z, b.w / a.w ) );
      CHECK( s5 / a == vec4( s5 / s1, s5 / s2, s5 / s3, s5 / s4 ) );
      CHECK( a / s5 == vec4( s1 / s5, s2 / s5, s3 / s5, s4 / s5 ) );

      CHECK( a * b == vec4( a.x * b.x, a.y * b.y, a.z * b.z, a.w * b.w ) );
      CHECK( b * a == vec4( b.x * a.x, b.y * a.y, b.z * a.z, b.w * a.w ) );
      CHECK( s5 * a == vec4( s5 * s1, s5 * s2, s5 * s3, s5 * s4 ) );
      CHECK( a * s5 == vec4( s1 * s5, s2 * s5, s3 * s5, s4 * s5 ) );

      CHECK( a + b == vec4( a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w ) );
      CHECK( b + a == vec4( b.x + a.x, b.y + a.y, b.z + a.z, b.w + a.w ) );
      CHECK( s5 + a == vec4( s5 + a.x, s5 + a.y, s5 + a.z, s5 + a.w ) );
      CHECK( a + s5 == vec4( s1 + s5, s2 + s5, s3 + s5, s4 + s5 ) );

      CHECK( a - b == vec4( a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w ) );
      CHECK( b - a == vec4( b.x - a.x, b.y - a.y, b.z - a.z, b.w - a.w ) );
      CHECK( s5 - a == vec4( s5 - s1, s5 - s2, s5 - s3, s5 - s4 ) );
      CHECK( a - s5 == vec4( s1 - s5, s2 - s5, s3 - s5, s4 - s5 ) );

      CHECK( sgn( vec4( 0.0 ) ) == vec4( 1.0 ) );
      CHECK( sgn( vec4( -0.0 ) ) == vec4( -1.0 ) );
      vec4 r(
        fp64( rng.frand( -8.0e10, 8.0e10 ) ), fp64( rng.frand( -8.0e10, 8.0e10 ) ),
        fp64( rng.frand( -8.0e10, 8.0e10 ) ), fp64( rng.frand( -8.0e10, 8.0e10 ) )
      );
      vec4 sr = sgn( r );
      CHECK( sgn( r( 0 ) ) == sr( 0 ) );
      CHECK( sgn( r( 1 ) ) == sr( 1 ) );
      CHECK( sgn( r( 2 ) ) == sr( 2 ) );
      CHECK( sgn( r( 3 ) ) == sr( 3 ) );
    }

    TEST_CASE( "vec4_asignment_test" ) {
      fp64 s1 = fp64( 1 ), s2 = fp64( 2 ), s3 = fp64( 3 ), s4 = fp64( 4 ), s5 = fp64( 5 ),
           s6 = fp64( 6 );
      vec4 a( s1, s2, s3, s4 );
      vec4 b( s4, s3, s2, s1 );
      vec4 c = a;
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

    // A NaN element makes == false and != true on every CPU level, as in the scalar code.
    TEST_CASE( "vec4_compare_nan" ) {
      fp64 n = std::nan( "" );
      {
        vec4 a( n, 2, 3, 4 );
        CHECK_FALSE( a == a );
        CHECK( a != a );
      }
      {
        vec4 a( 1, n, 3, 4 );
        CHECK_FALSE( a == a );
        CHECK( a != a );
      }
      {
        vec4 a( 1, 2, n, 4 );
        CHECK_FALSE( a == a );
        CHECK( a != a );
      }
      {
        vec4 a( 1, 2, 3, n );
        CHECK_FALSE( a == a );
        CHECK( a != a );
      }
    }
  } // namespace vec4_test
} // namespace styx
