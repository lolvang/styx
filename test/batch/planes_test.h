#pragma once

#include <cstring>

// The reference loop unfused, as furthest_planes documents (clang contracts a * b + c by default).
#if defined( __clang__ ) && defined( __FMA__ )
#pragma float_control( push )
#pragma clang fp contract( off )
#define PLANES_TEST_CONTRACT_OFF
#endif

namespace styx {
  namespace batch_planes_test {

    // The loop furthest_planes documents, one point at a time.
    inline void furthest_one(
      const fp64 *p, const fp64 *nx, const fp64 *ny, const fp64 *nz, const fp64 *no, std::size_t m,
      fp64 floor, uint32 &plane, fp64 &distance
    ) {
      plane    = uint32( m );
      distance = floor;
      for( std::size_t k = 0; k < m; ++k ) {
        const fp64 d = ( nx[k] * p[0] + ny[k] * p[1] ) + nz[k] * p[2] - no[k];
        if( d > distance ) {
          distance = d;
          plane    = uint32( k );
        }
      }
    }

    inline bool matches(
      const fp64 *xyz, std::size_t stride, std::size_t n, const fp64 *nx, const fp64 *ny,
      const fp64 *nz, const fp64 *no, std::size_t m, fp64 floor, bool few_above
    ) {
      static uint32 plane[200 + 1];
      static fp64   distance[200 + 1];
      plane[n] = 77777; // nothing written past n
      batch::furthest_planes(
        xyz, stride, n, nx, ny, nz, no, m, floor, plane, distance, few_above
      );
      bool ok = plane[n] == 77777;
      for( std::size_t i = 0; i < n; ++i ) {
        uint32 p;
        fp64   d;
        furthest_one( xyz + i * stride, nx, ny, nz, no, m, floor, p, d );
        ok = ok && plane[i] == p && std::memcmp( &distance[i], &d, sizeof( fp64 ) ) == 0;
      }
      return ok;
    }

    TEST_CASE( "batch: furthest_planes finds the first furthest plane above each point" ) {
      static fp64      xyz[5 * 200];
      fp64             nx[9], ny[9], nz[9], no[9];
      xor_shift::Rng32 rng( 9 );
      for( std::size_t k = 0; k < 9; ++k ) {
        const vec3 d = norm( vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) ) );
        nx[k]        = d.x;
        ny[k]        = d.y;
        nz[k]        = d.z;
        no[k]        = rng.drand( -0.2, 0.2 );
      }
      // Planes 5 and 6 repeat 2 and 3: a point furthest above 2 must get 2, not 5.
      nx[5] = nx[2], ny[5] = ny[2], nz[5] = nz[2], no[5] = no[2];
      nx[6] = nx[3], ny[6] = ny[3], nz[6] = nz[3], no[6] = no[3];
      for( std::size_t stride : { std::size_t( 4 ), std::size_t( 5 ) } ) {
        for( std::size_t i = 0; i < 200; ++i ) {
          for( std::size_t j = 0; j < stride; ++j ) {
            xyz[i * stride + j] =
              j < 3 ? rng.drand( -1, 1 ) : 1e300; // past z: never read as a coordinate
          }
        }
        const std::size_t sizes[] = { 1, 2, 3, 4, 5, 7, 8, 9, 13, 200 };
        for( std::size_t n : sizes ) {
          for( std::size_t m :
               { std::size_t( 0 ), std::size_t( 1 ), std::size_t( 4 ), std::size_t( 9 ) } ) {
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
  } // namespace batch_planes_test
} // namespace styx

#if defined( PLANES_TEST_CONTRACT_OFF )
#pragma float_control( pop )
#undef PLANES_TEST_CONTRACT_OFF
#endif
