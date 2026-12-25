#pragma once

#define _USE_MATH_DEFINES
#include <math.h>

namespace styx {
  namespace quatf_test {
    TEST_CASE( "quatf_to_from_128_256" ) {
      fp32  sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
            sd = fp32( 4.8893727 );
      quatf a( sa, sb, sc, sd );
      CHECK( quatf( a.to256d() ) == a );
      CHECK( quatf( a.to256d() ).i == sa );
      CHECK( quatf( a.to256d() ).j == sb );
      CHECK( quatf( a.to256d() ).k == sc );
      CHECK( quatf( a.to256d() ).r == sd );
      CHECK( quatf( a.to128() ) == a );
      CHECK( quatf( a.to128() ).i == sa );
      CHECK( quatf( a.to128() ).j == sb );
      CHECK( quatf( a.to128() ).k == sc );
      CHECK( quatf( a.to128() ).r == sd );
    }

    TEST_CASE( "quatf_get_set" ) {
      fp32  sa = fp32( fp32( 1.2736392 ) ), sb = fp32( fp32( 2.4937838 ) ),
            sc = fp32( fp32( 3.6029289 ) ), sd = fp32( fp32( 4.8893727 ) );
      quatf a( sa, sb, sc, sd );
      quatf b( vec3f( sa, sb, sc ), sd );
      CHECK( a == b );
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

    TEST_CASE( "quatf_function_test" ) {
      fp32  s1 = fp32( 1 ), s2 = fp32( 2 ), s3 = fp32( 3 ), s4 = fp32( 4 ), s5 = fp32( 5 );
      quatf a( s1, s2, s3, s4 );
      quatf b( s4, s3, s2, s1 );
      quatf d( s1, s1, s1, s1 );
      CHECK( len_sqr( d ) == s4 );
      CHECK( len( d ) == s2 );
      CHECK( norm( d ) == quatf( fp32( 0.5 ) ) );
      /* need eps as sqrt is an aproximation */
      CHECK( len( norm( a ) ) <= s1 + reps( s1 ) );
      CHECK( len( norm( a ) ) >= s1 - reps( s1 ) );
      CHECK( clamp( a - b, emin( a, b ), emax( a, b ) ) == quatf( a.i, a.j, b.k, s3 ) );
      CHECK( dot( a, b ) == s1 * s4 + s2 * s3 + s3 * s2 + s4 * s1 );
      vec3f v =
        rotate( vec3f( 0, 1, 2 ), quatf::rotation( norm( vec3f( 1, 0, 0 ) ), fp32( M_PI * 0.5 ) ) );
      CHECK( len( v - vec3f( 0, -2, 1 ) ) < 2 * reps( len( v ) ) );
      v =
        rotate( vec3f( 1, 2, 0 ), quatf::rotation( norm( vec3f( 0, 0, 1 ) ), fp32( M_PI * 0.5 ) ) );
      CHECK( len( v - vec3f( -2, 1, 0 ) ) < 2 * reps( len( v ) ) );
      // rotate_fast rounds differently (up to about twice rotate's error)
      v = rotate_fast(
        vec3f( 0, 1, 2 ), quatf::rotation( norm( vec3f( 1, 0, 0 ) ), fp32( M_PI * 0.5 ) )
      );
      CHECK( len( v - vec3f( 0, -2, 1 ) ) < 4 * reps( len( v ) ) );
      v = rotate_fast(
        vec3f( 1, 2, 0 ), quatf::rotation( norm( vec3f( 0, 0, 1 ) ), fp32( M_PI * 0.5 ) )
      );
      CHECK( len( v - vec3f( -2, 1, 0 ) ) < 4 * reps( len( v ) ) );
    }

    // The generators over angles of both signs, past half a turn too: the vector part along the
    // axis by the half angle's sine, the last element its cosine.
    TEST_CASE( "quatf_rotation_by_any_angle" ) {
      const vec3f axis = norm( vec3f( 1, -2, 3 ) );
      for( int32 i = -24; i <= 24; ++i ) {
        const fp32  angle = fp32( i ) / 4;
        const fp32  s     = fp32( std::sin( fp64( angle ) / 2 ) ),
                    c     = fp32( std::cos( fp64( angle ) / 2 ) );
        const quatf expected[4] =
          { quatf( axis.x * s, axis.y * s, axis.z * s, c ), quatf( s, 0, 0, c ),
            quatf( 0, s, 0, c ), quatf( 0, 0, s, c ) };
        const quatf got[4] =
          { quatf::rotation( axis, angle ), quatf::rotation_x( angle ), quatf::rotation_y( angle ),
            quatf::rotation_z( angle ) };
        CAPTURE( angle );
        for( uint32 k = 0; k < 4; ++k ) {
          for( uint32 n = 0; n < 4; ++n ) {
            CHECK( std::fabs( got[k]( n ) - expected[k]( n ) ) <= fp32( 5e-7f ) );
          }
        }
      }
    }

    TEST_CASE( "quatf_operator_test" ) {
      using xor_shift::Rng32;
      Rng32 rng = Rng32( (unsigned long)time( NULL ) );
      fp32  s1 = fp32( 1 ), s2 = fp32( 2 ), s3 = fp32( 3 ), s4 = fp32( 4 ), s5 = fp32( 5 ),
            s6 = fp32( 6 );
      quatf a( s1, s2, s3, s4 );
      quatf b( s3, s4, s5, s6 );
      quatf ab(
        ( a.r * b.i + a.i * b.r + a.j * b.k - a.k * b.j ),
        ( a.r * b.j - a.i * b.k + a.j * b.r + a.k * b.i ),
        ( a.r * b.k + a.i * b.j - a.j * b.i + a.k * b.r ),
        ( a.r * b.r - a.i * b.i - a.j * b.j - a.k * b.k )
      );

      quatf ba(
        ( b.r * a.i + b.i * a.r + b.j * a.k - b.k * a.j ),
        ( b.r * a.j - b.i * a.k + b.j * a.r + b.k * a.i ),
        ( b.r * a.k + b.i * a.j - b.j * a.i + b.k * a.r ),
        ( b.r * a.r - b.i * a.i - b.j * a.j - b.k * a.k )
      );

      CHECK( a * b == ab );
      CHECK( b * a == ba );
      CHECK( a * b != b * a );
      CHECK( s5 * a == quatf( s5 * s1, s5 * s2, s5 * s3, s5 * s4 ) );
      CHECK( a * s5 == quatf( s1 * s5, s2 * s5, s3 * s5, s4 * s5 ) );

      CHECK( a / s5 == quatf( s1 / s5, s2 / s5, s3 / s5, s4 / s5 ) );

      CHECK( a + b == quatf( a.i + b.i, a.j + b.j, a.k + b.k, a.r + b.r ) );
      CHECK( b + a == quatf( b.i + a.i, b.j + a.j, b.k + a.k, b.r + a.r ) );
      CHECK( quatf( s5 ) + a == quatf( s5 + a.i, s5 + a.j, s5 + a.k, s5 + a.r ) );
      CHECK( a + quatf( s5 ) == quatf( s1 + s5, s2 + s5, s3 + s5, s4 + s5 ) );

      CHECK( a - b == quatf( a.i - b.i, a.j - b.j, a.k - b.k, a.r - b.r ) );
      CHECK( b - a == quatf( b.i - a.i, b.j - a.j, b.k - a.k, b.r - a.r ) );
      CHECK( quatf( s5 ) - a == quatf( s5 - s1, s5 - s2, s5 - s3, s5 - s4 ) );
      CHECK( a - quatf( s5 ) == quatf( s1 - s5, s2 - s5, s3 - s5, s4 - s5 ) );

      CHECK( sgn( quatf( 0.0 ) ) == quatf( 1.0 ) );
      CHECK( sgn( quatf( -0.0 ) ) == quatf( -1.0 ) );
      quatf r(
        fp32( rng.frand( -8.0e10, 8.0e10 ) ), fp32( rng.frand( -8.0e10, 8.0e10 ) ),
        fp32( rng.frand( -8.0e10, 8.0e10 ) ), fp32( rng.frand( -8.0e10, 8.0e10 ) )
      );
      quatf sr = sgn( r );
      CHECK( sgn( r( 0 ) ) == sr( 0 ) );
      CHECK( sgn( r( 1 ) ) == sr( 1 ) );
      CHECK( sgn( r( 2 ) ) == sr( 2 ) );
      CHECK( sgn( r( 3 ) ) == sr( 3 ) );
    }

    TEST_CASE( "quatf_asignment_test" ) {
      fp32  s1 = fp32( 1 ), s2 = fp32( 2 ), s3 = fp32( 3 ), s4 = fp32( 4 ), s5 = fp32( 5 ),
            s6 = fp32( 6 );
      quatf a( s1, s2, s3, s4 );
      quatf b( s4, s3, s2, s1 );
      quatf c = a;
      CHECK( a == c );
      c = a;
      c *= s2;
      CHECK( a * s2 == c );
      CHECK( s2 * a == c );
      c = a;
      c += quatf( s3 );
      CHECK( quatf( s3 ) + a == c );
      CHECK( a + quatf( s3 ) == c );
      c = a;
      c -= quatf( s5 );
      CHECK( a - quatf( s5 ) == c );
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
  } // namespace quatf_test
} // namespace styx
