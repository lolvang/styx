#pragma once

namespace styx {
  namespace vec3f_test {
    TEST_CASE( "vec3f_to_from_128_256" ) {
      fp32  sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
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
      fp32  sa = fp32( 1.2736392 ), sb = fp32( 2.4937838 ), sc = fp32( 3.6029289 ),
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
      using xor_shift::Rng32;
      Rng32 rng = Rng32( (unsigned long)time( NULL ) );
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
      vec3f r(
        fp32( rng.frand( -8.0e10, 8.0e10 ) ), fp32( rng.frand( -8.0e10, 8.0e10 ) ),
        fp32( rng.frand( -8.0e10, 8.0e10 ) )
      );
      vec3f sr = sgn( r );
      CHECK( sgn( r( 0 ) ) == sr( 0 ) );
      CHECK( sgn( r( 1 ) ) == sr( 1 ) );
      CHECK( sgn( r( 2 ) ) == sr( 2 ) );
    }

    TEST_CASE( "vec3f_operator_test" ) {
      fp32  s1 = fp32( 1 ), s2 = fp32( 2 ), s3 = fp32( 3 ), s4 = fp32( 4 ), s5 = fp32( 5 ),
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
      fp32  s1 = fp32( 1 ), s2 = fp32( 2 ), s3 = fp32( 3 ), s4 = fp32( 4 ), s5 = fp32( 5 ),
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

    // vec3 doesn't use w, but it must stay +0 (explicit conversions to vec4 keep it). A
    // negative or infinite scalar times w (0) is -0 or NaN, so it must be cleared.
    TEST_CASE( "vec3f_unused_lane_stays_zero" ) {
      vec3f a( 1, -2, 3 );
      fp32  inf = std::numeric_limits<fp32>::infinity();
      for( fp32 t : { fp32( 5 ), fp32( -5 ), fp32( -0.0 ), inf, -inf } ) {
        vec3f c = a;
        c *= t;
        CHECK( ( c.w == 0 && !std::signbit( c.w ) ) );
        c = a;
        c /= t;
        CHECK( ( c.w == 0 && !std::signbit( c.w ) ) );
        vec3f p = a * t, q = t * a, r = a / t;
        CHECK( ( p.w == 0 && !std::signbit( p.w ) ) );
        CHECK( ( q.w == 0 && !std::signbit( q.w ) ) );
        CHECK( ( r.w == 0 && !std::signbit( r.w ) ) );
      }
    }

    TEST_CASE( "vec3f_all_at_most" ) {
      const vec3f a( 1, 2, 3 );
      CHECK( all_at_most( a, a ) );
      CHECK( all_at_most( a, vec3f( 1, 2, 4 ) ) );
      const fp32 nan = std::numeric_limits<fp32>::quiet_NaN();
      for( uint32 k = 0; k < 3; ++k ) {
        vec3f b = a, c = a;
        b.a[k] -= 1;
        c.a[k] = nan;
        CHECK( !all_at_most( a, b ) );
        CHECK( all_at_most( b, a ) );
        CHECK( !all_at_most( a, c ) );
        CHECK( !all_at_most( c, a ) );
      }
    }

    // The compares look at x, y and z alone, whatever w holds.
    TEST_CASE( "vec3f_compares_ignore_the_unused_lane" ) {
      const fp32 lanes[4] = { -0.0f, -1, 1, std::numeric_limits<fp32>::quiet_NaN() };
      for( fp32 w : lanes ) {
        CAPTURE( w );
        const vec3f a( 1, -2, 3 );
        vec3f       b = a, more( 1, -2, 4 );
        b.w = more.w = w;
        CHECK( ( a == b && b == a && b == b ) );
        CHECK_FALSE( ( a != b || b != a || b != b ) );
        CHECK( ( all_at_most( a, b ) && all_at_most( b, a ) && all_at_most( b, more ) ) );
        CHECK( ( b != more && more != b && !all_at_most( more, b ) ) );
      }
    }

    // Assignment overwrites all four lanes, whatever w held before: vec3f doesn't use w, but it
    // must stay +0 (see vec2f_unused_lanes_stay_zero).
    TEST_CASE( "vec3f_assignment_clears_unused_lane" ) {
      const vec3f a( 1, -2, 3 );
      vec3f       c( 7, 7, 7 );
      std::memset( static_cast<void *>( &c ), 0xFF, sizeof( c ) );
      c = a;
      CHECK( c == a );
      CHECK( !( c != a ) );
      CHECK( c.w == 0 );
      CHECK( !std::signbit( c.w ) );
      CHECK( std::memcmp( static_cast<const void *>( &c ), &a, sizeof( c ) ) == 0 );

      // What is built from it has a clean lane too.
      const vec_union_f u = c.to128();
      CHECK( ( u.a[3] == 0 && !std::signbit( u.a[3] ) ) );
      const vec3f d = c + a;
      CHECK( ( d.w == 0 && !std::signbit( d.w ) ) );
    }
  } // namespace vec3f_test
} // namespace styx
