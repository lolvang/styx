#pragma once

namespace styx {
  namespace batch_extremes_test {

    // The first point furthest along d (or against it), by dot products: the meaning
    // direction_extremes documents.
    inline uint32 first_furthest( const vec3 *p, std::size_t n, const vec3 &d, bool against ) {
      uint32 best = 0;
      for( std::size_t i = 1; i < n; ++i ) {
        const fp64 v = dot( d, p[i] ), b = dot( d, p[best] );
        if( against ? v < b : v > b ) {
          best = uint32( i );
        }
      }
      return best;
    }

    // Both layouts against the dot products, for 7 and 13 pairs.
    inline bool matches( const vec3 *p, std::size_t n, fp64 *x, fp64 *y, fp64 *z ) {
      for( std::size_t i = 0; i < n; ++i ) {
        x[i] = p[i].x;
        y[i] = p[i].y;
        z[i] = p[i].z;
      }
      bool ok = true;
      for( uint32 pairs : { 7u, 13u } ) {
        const batch::direction_extremes_res a = batch::direction_extremes( p, n, pairs );
        const batch::direction_extremes_res s = batch::direction_extremes( x, y, z, n, pairs );
        for( uint32 k = 0; k < batch::direction_pairs; ++k ) {
          const vec3   d     = batch::direction_of_pair( k );
          const uint32 along = k < pairs ? first_furthest( p, n, d, false ) : 0;
          const uint32 back  = k < pairs ? first_furthest( p, n, d, true ) : 0;
          ok = ok && a.along[k] == along && a.against[k] == back && s.along[k] == along &&
               s.against[k] == back;
        }
      }
      return ok;
    }

    TEST_CASE( "batch: direction_extremes finds the first point furthest each way" ) {
      static vec3      p[5000];
      static fp64      x[5000], y[5000], z[5000];
      xor_shift::Rng32 rng( 11 );
      // Sizes around the lanes' widths and both methods' ranges, at every level.
      const std::size_t sizes[] = { 1, 2, 3, 4, 5, 7, 27, 63, 64, 65, 129, 500, 1000, 5000 };
      for( std::size_t n : sizes ) {
        for( std::size_t i = 0; i < n; ++i ) {
          p[i] = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        }
        INFO( "random, n = " << n );
        CHECK( matches( p, n, x, y, z ) );
        // A lattice: many points tie along every direction, so the first one must be found.
        for( std::size_t i = 0; i < n; ++i ) {
          p[i] = vec3( fp64( i % 5 ), fp64( ( i / 5 ) % 5 ), fp64( i / 25 % 5 ) );
        }
        INFO( "lattice, n = " << n );
        CHECK( matches( p, n, x, y, z ) );
      }
    }

    TEST_CASE( "batch: direction_of_pair lists the 13 directions once each" ) {
      for( uint32 k = 0; k < batch::direction_pairs; ++k ) {
        const vec3 d = batch::direction_of_pair( k );
        CHECK( len_sqr( d ) >= 1 );
        for( uint32 j = 0; j < k; ++j ) {
          const vec3 e = batch::direction_of_pair( j );
          CHECK( !( d.x == e.x && d.y == e.y && d.z == e.z ) );
          CHECK( !( d.x == -e.x && d.y == -e.y && d.z == -e.z ) );
        }
      }
    }

    // The first point furthest along d by the formula furthest_along documents, unfused.
    inline uint32 first_along(
      const fp64 *x, const fp64 *y, const fp64 *z, std::size_t n, const vec3 &d
    ) {
      uint32 best = 0;
      fp64   b    = 0;
      for( std::size_t i = 0; i < n; ++i ) {
        const fp64 xd = x[i] * d.x, yd = y[i] * d.y,
                   zd = z[i] * d.z; // separate statements: no fusion
        const fp64 s  = xd + yd;
        const fp64 v  = s + zd;
        if( i == 0 || v > b ) {
          b    = v;
          best = uint32( i );
        }
      }
      return best;
    }

    // All three overloads: on x, y and z arrays of fp64 and of fp32 (against the fp64 answer on
    // the widened values) and on vec3s.
    TEST_CASE( "batch: furthest_along finds the first point furthest along a direction" ) {
      static fp64      x[200], y[200], z[200];
      static fp32      xf[200], yf[200], zf[200];
      static fp64      xw[200], yw[200], zw[200];
      static vec3      p[200];
      xor_shift::Rng32 rng( 13 );
      // Sizes round the lanes' widths and on both sides of every level's switch to the chains.
      const std::size_t sizes[] = { 1,  2,  3,  4,  5,  6,  7,  8,  9,  12, 13,
                                    31, 35, 36, 37, 39, 40, 41, 64, 95, 96, 200 };
      for( int lattice = 0; lattice < 2; ++lattice ) {
        for( std::size_t i = 0; i < 200; ++i ) {
          // A lattice: many points tie along the axes and diagonals, so the first must be found.
          x[i] = lattice != 0 ? fp64( i % 3 ) : rng.drand( -1, 1 );
          y[i] = lattice != 0 ? fp64( ( i / 3 ) % 3 ) : rng.drand( -1, 1 );
          z[i] = lattice != 0 ? fp64( i / 9 % 3 ) : rng.drand( -1, 1 );
          p[i] = vec3( x[i], y[i], z[i] );
          // Rounded to float; on the lattice exact, so the ties stay ties.
          xf[i] = fp32( x[i] );
          yf[i] = fp32( y[i] );
          zf[i] = fp32( z[i] );
          xw[i] = xf[i];
          yw[i] = yf[i];
          zw[i] = zf[i];
        }
        for( std::size_t n : sizes ) {
          bool ok = batch::furthest_along( x, y, z, 0, vec3( 1, 0, 0 ) ) == 0 &&
                    batch::furthest_along( p, 0, vec3( 1, 0, 0 ) ) == 0;
          for( int k = 0; k < 64; ++k ) {
            const vec3 d = lattice != 0 && k < 13 ?
                             batch::direction_of_pair( uint32( k ) ) :
                             vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
            ok = ok && batch::furthest_along( x, y, z, n, d ) == first_along( x, y, z, n, d ) &&
                 batch::furthest_along( x, y, z, n, -d ) == first_along( x, y, z, n, -d ) &&
                 batch::furthest_along( p, n, d ) == first_along( x, y, z, n, d ) &&
                 batch::furthest_along( p, n, -d ) == first_along( x, y, z, n, -d ) &&
                 batch::furthest_along( xf, yf, zf, n, d ) == first_along( xw, yw, zw, n, d ) &&
                 batch::furthest_along( xf, yf, zf, n, -d ) == first_along( xw, yw, zw, n, -d );
          }
          INFO( ( lattice != 0 ? "lattice" : "random" ) << ", n = " << n );
          CHECK( ok );
        }
      }
    }
  } // namespace batch_extremes_test
} // namespace styx
