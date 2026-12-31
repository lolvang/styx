#pragma once

#define _USE_MATH_DEFINES
#include <math.h>

namespace styx {
  namespace quat_test {
    TEST_CASE( "quat_to_from_128_256" ) {
      fp64 sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
           sd = fp32( 4.8893727 );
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
      fp64 sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
           sd = fp32( 4.8893727 );
      quat a( sa, sb, sc, sd );
      quat b( vec3( sa, sb, sc ), sd );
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

    TEST_CASE( "quat_function_test" ) {
      fp64 s1 = fp64( 1 ), s2 = fp64( 2 ), s3 = fp64( 3 ), s4 = fp64( 4 ), s5 = fp64( 5 );
      quat a( s1, s2, s3, s4 );
      quat b( s4, s3, s2, s1 );
      quat d( s1, s1, s1, s1 );
      CHECK( len_sqr( d ) == s4 );
      CHECK( len( d ) == s2 );
      CHECK( norm( d ) == quat( fp64( 0.5 ) ) );
      /* need eps as sqrt is an aproximation */
      CHECK( len( norm( a ) ) <= s1 + reps( s1 ) );
      CHECK( len( norm( a ) ) >= s1 - reps( s1 ) );
      CHECK( clamp( a - b, emin( a, b ), emax( a, b ) ) == quat( a.i, a.j, b.k, s3 ) );
      CHECK( dot( a, b ) == s1 * s4 + s2 * s3 + s3 * s2 + s4 * s1 );
      vec3 v =
        rotate( vec3( 0, 1, 2 ), quat::rotation( norm( vec3( 1, 0, 0 ) ), fp64( M_PI * 0.5 ) ) );
      CHECK( len( v - vec3( 0, -2, 1 ) ) < 2 * reps( len( v ) ) );
      v = rotate( vec3( 1, 2, 0 ), quat::rotation( norm( vec3( 0, 0, 1 ) ), fp64( M_PI * 0.5 ) ) );
      CHECK( len( v - vec3( -2, 1, 0 ) ) < 2 * reps( len( v ) ) );
      // rotate_fast rounds differently (up to about twice rotate's error)
      v = rotate_fast(
        vec3( 0, 1, 2 ), quat::rotation( norm( vec3( 1, 0, 0 ) ), fp64( M_PI * 0.5 ) )
      );
      CHECK( len( v - vec3( 0, -2, 1 ) ) < 4 * reps( len( v ) ) );
      v = rotate_fast(
        vec3( 1, 2, 0 ), quat::rotation( norm( vec3( 0, 0, 1 ) ), fp64( M_PI * 0.5 ) )
      );
      CHECK( len( v - vec3( -2, 1, 0 ) ) < 4 * reps( len( v ) ) );
    }

    // The generators over angles of both signs, past half a turn too: the vector part along the
    // axis by the half angle's sine, the last element its cosine.
    TEST_CASE( "quat_rotation_by_any_angle" ) {
      const vec3 axis = norm( vec3( 1, -2, 3 ) );
      for( int32 i = -24; i <= 24; ++i ) {
        const fp64 angle = fp64( i ) / 4;
        const fp64 s     = fp64( std::sin( fp64( angle ) / 2 ) ),
                   c     = fp64( std::cos( fp64( angle ) / 2 ) );
        const quat expected[4] =
          { quat( axis.x * s, axis.y * s, axis.z * s, c ), quat( s, 0, 0, c ), quat( 0, s, 0, c ),
            quat( 0, 0, s, c ) };
        const quat got[4] =
          { quat::rotation( axis, angle ), quat::rotation_x( angle ), quat::rotation_y( angle ),
            quat::rotation_z( angle ) };
        CAPTURE( angle );
        for( uint32 k = 0; k < 4; ++k ) {
          for( uint32 n = 0; n < 4; ++n ) {
            CHECK( std::fabs( got[k]( n ) - expected[k]( n ) ) <= fp64( 1e-15 ) );
          }
        }
      }
    }

    TEST_CASE( "quat_operator_test" ) {
      using xor_shift::Rng64;
      Rng64 rnd = Rng64( (uint64)time( NULL ) );
      fp64  s1 = fp64( 1 ), s2 = fp64( 2 ), s3 = fp64( 3 ), s4 = fp64( 4 ), s5 = fp64( 5 ),
            s6 = fp64( 6 );
      quat  a( s1, s2, s3, s4 );
      quat  b( s3, s4, s5, s6 );
      quat  ab(
        ( a.r * b.i + a.i * b.r + a.j * b.k - a.k * b.j ),
        ( a.r * b.j - a.i * b.k + a.j * b.r + a.k * b.i ),
        ( a.r * b.k + a.i * b.j - a.j * b.i + a.k * b.r ),
        ( a.r * b.r - a.i * b.i - a.j * b.j - a.k * b.k )
      );

      quat ba(
        ( b.r * a.i + b.i * a.r + b.j * a.k - b.k * a.j ),
        ( b.r * a.j - b.i * a.k + b.j * a.r + b.k * a.i ),
        ( b.r * a.k + b.i * a.j - b.j * a.i + b.k * a.r ),
        ( b.r * a.r - b.i * a.i - b.j * a.j - b.k * a.k )
      );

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
      quat r(
        fp64( rnd.frand( -8.0e10, 8.0e10 ) ), fp64( rnd.frand( -8.0e10, 8.0e10 ) ),
        fp64( rnd.frand( -8.0e10, 8.0e10 ) ), fp64( rnd.frand( -8.0e10, 8.0e10 ) )
      );
      quat sr = sgn( r );
      CHECK( sgn( r( 0 ) ) == sr( 0 ) );
      CHECK( sgn( r( 1 ) ) == sr( 1 ) );
      CHECK( sgn( r( 2 ) ) == sr( 2 ) );
      CHECK( sgn( r( 3 ) ) == sr( 3 ) );
    }

    TEST_CASE( "quat_asignment_test" ) {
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

    // A NaN element makes == false and != true on every CPU level, as in the scalar code.
    TEST_CASE( "quat_compare_nan" ) {
      fp64 n = std::nan( "" );
      {
        quat a( n, 2, 3, 4 );
        CHECK_FALSE( a == a );
        CHECK( a != a );
      }
      {
        quat a( 1, n, 3, 4 );
        CHECK_FALSE( a == a );
        CHECK( a != a );
      }
      {
        quat a( 1, 2, n, 4 );
        CHECK_FALSE( a == a );
        CHECK( a != a );
      }
      {
        quat a( 1, 2, 3, n );
        CHECK_FALSE( a == a );
        CHECK( a != a );
      }
    }

    TEST_CASE( "quat_rotation_step_and_delta" ) {
      xor_shift::Rng32 rng( 5 );
      fp64             worst = 0;
      for( uint32 i = 0; i < 2000; ++i ) {
        const fp64 x = rng.drand( -1, 1 ), y = rng.drand( -1, 1 ), z = rng.drand( -1, 1 );
        const vec3 axis = norm( vec3( x, y, z ) );
        // small turns too, which have a series of their own
        const fp64 angle = i % 2 == 0 ? rng.drand( 0, 3.1 ) : rng.drand( 0, 0.06 );
        const fp64 h     = rng.drand( 0.01, 2 );
        const quat q     = quat::rotation( norm( vec3( y, z, x ) ), rng.drand( -3, 3 ) );
        const quat to    = quat::rotation( axis, angle ) * q;
        const quat got   = rotation_step( q, axis * ( angle / h ), h );
        worst            = std::fmax( worst, len( got - to ) );
        worst            = std::fmax( worst, std::fabs( len( got ) - 1 ) );
        worst            = std::fmax( worst, len( rotation_delta( to, q ) - axis * angle ) );
        worst            = std::fmax( worst, len( rotation_delta( -to, q ) - axis * angle ) );
      }
      CHECK( worst < 1e-14 );
      const quat q = quat::rotation_x( 1 );
      CHECK( len( rotation_delta( q, q ) ) < 1e-15 );
      CHECK( len( rotation_step( q, vec3( 0, 0, 0 ), 1 ) - q ) < 1e-15 );
    }

    // The physics step turns bodies with these two, and gives the same bits at every level, on
    // every compiler and machine, with FMA and without it.
    TEST_CASE( "quat_rotation_step_and_delta_give_the_same_bits_everywhere" ) {
      xor_shift::Rng32 rng( 11 );
      uint64           hash = 14695981039346656037ull; // FNV-1a over 64 bits at a time
      for( uint32 i = 0; i < 4000; ++i ) {
        const fp64 x = rng.drand( -1, 1 ), y = rng.drand( -1, 1 ), z = rng.drand( -1, 1 );
        const vec3 w      = vec3( x, y, z ) * ( i % 4 == 0 ? 0.05 : 4 );
        const quat q      = norm( quat( y, z, x, 0.5 ) );
        const quat to     = rotation_step( q, w, 0.7 );
        const vec3 back   = rotation_delta( to, q );
        const fp64 all[7] = { to.x, to.y, to.z, to.w, back.x, back.y, back.z };
        for( uint32 k = 0; k < 7; ++k ) {
          uint64 bits = 0;
          std::memcpy( &bits, &all[k], 8 );
          hash = ( hash ^ bits ) * 1099511628211ull;
        }
      }
#if defined( VECMATH_HAS_FMA )
      CHECK( hash == 0xcd12022a6bdac633ull );
#else
      CHECK( hash == 0x249df37fd0574386ull );
#endif
    }

    // Against an even turn about the axis from a to b, which half way it meets.
    TEST_CASE( "quat_nlerp" ) {
      xor_shift::Rng32 rng( 7 );
      const fp64       degree   = 3.14159265358979324 / 180;
      const fp64       apart[3] = { 30 * degree, 90 * degree, 180 * degree };
      const fp64       most[3]  = { 0.034, 0.95, 8.3 };
      fp64             worst = 0, off[3] = {}, offf = 0;
      for( uint32 i = 0; i < 6000; ++i ) {
        const fp64 x = rng.drand( -1, 1 ), y = rng.drand( -1, 1 ), z = rng.drand( -1, 1 );
        const vec3 axis  = norm( vec3( x, y, z ) );
        const fp64 angle = apart[i % 3] * 0.999999, along = rng.drand( 0, 1 );
        const quat a    = quat::rotation( norm( vec3( y, z, x ) ), rng.drand( -3, 3 ) );
        const quat b    = quat::rotation( axis, angle ) * a;
        const quat got  = nlerp( a, i % 2 == 0 ? b : -b, along );
        const vec3 turn = rotation_delta( got, a );
        worst           = std::fmax( worst, std::fabs( len( got ) - 1 ) );
        worst           = std::fmax( worst, len( cross( turn, axis ) ) );
        worst           = std::fmax( worst, len( nlerp( a, b, 0 ) - a ) );
        worst           = std::fmax( worst, len( nlerp( a, b, 1 ) - b ) );
        const quat half = quat::rotation( axis, angle / 2 ) * a;
        worst           = std::fmax( worst, len( nlerp( a, b, 0.5 ) - half ) );
        off[i % 3]      = std::fmax( off[i % 3], std::fabs( dot( turn, axis ) - angle * along ) );
        const quatf f   = nlerp( quatf( a ), quatf( b ), fp32( along ) );
        offf            = std::fmax( offf, len( quat( f ) - nlerp( a, b, along ) ) );
      }
      CHECK( worst < 1e-9 );
      CHECK( offf < 1e-5 );
      for( uint32 i = 0; i < 3; ++i ) {
        CAPTURE( i, off[i] / degree );
        CHECK( off[i] < most[i] * degree );
        CHECK( off[i] > most[i] * degree * 0.8 );
      }
    }

    TEST_CASE( "quat_rotate_between" ) {
      xor_shift::Rng32 rng( 6 );
      fp64             worst = 0;
      for( uint32 i = 0; i < 1000; ++i ) {
        const fp64 x = rng.drand( -1, 1 ), y = rng.drand( -1, 1 ), z = rng.drand( -1, 1 );
        const vec3 from = norm( vec3( x, y, z ) ), side = norm( cross( from, vec3( y, z, x ) ) );
        const quat turn = quat::rotation( side, rng.drand( -2.5, 2.5 ) );
        const vec3 to   = rotate( from, turn );
        const vec3 v    = side * rng.drand( -2, 2 ) + cross( from, side ) * rng.drand( -2, 2 );
        worst = std::fmax( worst, len( rotate_between( v, from, to ) - rotate( v, turn ) ) );
      }
      CHECK( worst < 1e-13 );
      const vec3 v( 0, 2, 0 ), from( 1, 0, 0 );
      CHECK( rotate_between( v, from, -from ) == v );
    }
  } // namespace quat_test
} // namespace styx
