#pragma once

#include <cstring>

// The reference loop unfused, as furthest_planes documents (clang contracts a * b + c by default).
#if defined( __clang__ ) && ( defined( __FMA__ ) || defined( __ARM_FEATURE_FMA ) )
#pragma float_control( push )
#pragma clang fp contract( off )
#define PLANES_TEST_CONTRACT_OFF
#endif

namespace styx {
  namespace batch_planes_test {

    // The loop furthest_planes documents, one point at a time.
    inline void furthest_one(
      const fp64 *p, const fp64 *nx, const fp64 *ny, const fp64 *nz, const fp64 *no, usize m,
      fp64 floor, uint32 &plane, fp64 &distance
    ) {
      plane    = uint32( m );
      distance = floor;
      for( usize k = 0; k < m; ++k ) {
        const fp64 d = ( nx[k] * p[0] + ny[k] * p[1] ) + nz[k] * p[2] - no[k];
        if( d > distance ) {
          distance = d;
          plane    = uint32( k );
        }
      }
    }

    inline bool matches(
      const fp64 *xyz, usize stride, usize n, const fp64 *nx, const fp64 *ny, const fp64 *nz,
      const fp64 *no, usize m, fp64 floor, bool few_above
    ) {
      static uint32 plane[200 + 1];
      static fp64   distance[200 + 1];
      plane[n] = 77777; // nothing written past n
      batch::furthest_planes(
        xyz, stride, n, nx, ny, nz, no, m, floor, plane, distance, few_above
      );
      bool ok = plane[n] == 77777;
      for( usize i = 0; i < n; ++i ) {
        uint32 p;
        fp64   d;
        furthest_one( xyz + i * stride, nx, ny, nz, no, m, floor, p, d );
        ok = ok && plane[i] == p && std::memcmp( &distance[i], &d, sizeof( fp64 ) ) == 0;
      }
      return ok;
    }

    TEST_CASE( "batch: furthest_planes finds the first furthest plane above each point" ) {
      static fp64      xyz[5 * 200];
      fp64             nx[20], ny[20], nz[20], no[20];
      xor_shift::Rng32 rng( 9 );
      for( usize k = 0; k < 20; ++k ) {
        const vec3 d = norm( vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) ) );
        nx[k]        = d.x;
        ny[k]        = d.y;
        nz[k]        = d.z;
        no[k]        = rng.drand( -0.2, 0.2 );
      }
      // Planes 5 and 6 repeat 2 and 3, and 17 repeats 2: a point furthest above 2 must get 2.
      nx[5] = nx[2], ny[5] = ny[2], nz[5] = nz[2], no[5] = no[2];
      nx[6] = nx[3], ny[6] = ny[3], nz[6] = nz[3], no[6] = no[3];
      nx[17] = nx[2], ny[17] = ny[2], nz[17] = nz[2], no[17] = no[2];
      for( usize stride : { usize( 4 ), usize( 5 ) } ) {
        for( usize i = 0; i < 200; ++i ) {
          for( usize j = 0; j < stride; ++j ) {
            xyz[i * stride + j] =
              j < 3 ? rng.drand( -1, 1 ) : 1e300; // past z: never read as a coordinate
          }
        }
        const usize sizes[] = { 1, 2, 3, 4, 5, 7, 8, 9, 13, 200 };
        for( usize n : sizes ) {
          for( usize m : { usize( 0 ), usize( 1 ), usize( 4 ), usize( 9 ), usize( 20 ) } ) {
            INFO( "stride " << stride << ", n = " << n << ", m = " << m );
            for( bool few_above : { false, true } ) { // the hint must not change the results
              CHECK( matches( xyz, stride, n, nx, ny, nz, no, m, 1e-9, few_above ) );
              CHECK( matches( xyz, stride, n, nx, ny, nz, no, m, -10, few_above ) ); // every point
                                                                                     // above some
              CHECK(
                matches( xyz, stride, n, nx, ny, nz, no, m, 0.5, few_above )
              ); // most points below every plane
            }
            // plane
          }
        }
      }
    }

    // few_above is a hint: it changes the speed, never the result, also when a distance is NaN.
    // Here every point lies 5 above plane 0, NaN above plane 1 and 1 below plane 2, with a floor
    // of 0: the answer is plane 0 at 5, as the documented loop gives (a NaN is never "more").
    TEST_CASE( "batch: furthest_planes with a NaN distance is the same with the hint" ) {
      const fp64 nan   = std::numeric_limits<fp64>::quiet_NaN();
      const fp64 nx[3] = { 0, 0, 0 }, ny[3] = { 0, 0, 0 }, nz[3] = { 1, 1, 1 };
      const fp64 no[3] = { -5, nan, 1 };
      fp64       xyz[4 * 9];
      for( fp64 &v : xyz ) {
        v = 0;
      }
      for( usize n : { usize( 1 ), usize( 2 ), usize( 4 ), usize( 8 ), usize( 9 ) } ) {
        INFO( "n = " << n );
        uint32 plane[2][9];
        fp64   distance[2][9];
        for( int hint = 0; hint < 2; ++hint ) {
          batch::furthest_planes(
            xyz, 4, n, nx, ny, nz, no, 3, 0, plane[hint], distance[hint], hint != 0
          );
        }
        uint32 differ = 0, wrong = 0;
        for( usize i = 0; i < n; ++i ) {
          differ += plane[0][i] != plane[1][i] || distance[0][i] != distance[1][i] ? 1 : 0;
          wrong += plane[1][i] != 0 || distance[1][i] != 5 ? 1 : 0;
        }
        CHECK( differ == 0 );
        CHECK( wrong == 0 );
        CHECK( matches( xyz, 4, n, nx, ny, nz, no, 3, 0, false ) );
        CHECK( matches( xyz, 4, n, nx, ny, nz, no, 3, 0, true ) );
      }
    }
  } // namespace batch_planes_test
} // namespace styx

#if defined( PLANES_TEST_CONTRACT_OFF )
#pragma float_control( pop )
#undef PLANES_TEST_CONTRACT_OFF
#endif
