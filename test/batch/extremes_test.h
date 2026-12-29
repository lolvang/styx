#pragma once

namespace styx {
  namespace batch_extremes_test {

    // The first point furthest along d (or against it), by dot products: the meaning
    // direction_extremes documents.
    inline uint32 first_furthest( const vec3 *p, usize n, const vec3 &d, bool against ) {
      uint32 best = 0;
      for( usize i = 1; i < n; ++i ) {
        const fp64 v = dot( d, p[i] ), b = dot( d, p[best] );
        if( against ? v < b : v > b ) {
          best = uint32( i );
        }
      }
      return best;
    }

    // Both layouts against the dot products, for 3, 7 and 13 pairs.
    inline bool matches( const vec3 *p, usize n, fp64 *x, fp64 *y, fp64 *z ) {
      for( usize i = 0; i < n; ++i ) {
        x[i] = p[i].x;
        y[i] = p[i].y;
        z[i] = p[i].z;
      }
      bool ok = true;
      for( uint32 pairs : { 3u, 7u, 13u } ) {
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
      const usize sizes[] = { 1, 2, 3, 4, 5, 7, 27, 63, 64, 65, 129, 500, 1000, 5000 };
      for( usize n : sizes ) {
        for( usize i = 0; i < n; ++i ) {
          p[i] = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        }
        INFO( "random, n = " << n );
        CHECK( matches( p, n, x, y, z ) );
        // A lattice: many points tie along every direction, so the first one must be found.
        for( usize i = 0; i < n; ++i ) {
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
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &d
    ) {
      uint32 best = 0;
      fp64   b    = 0;
      for( usize i = 0; i < n; ++i ) {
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
      const usize sizes[] = { 1,  2,  3,  4,  5,  6,  7,  8,  9,  12, 13,
                                    31, 35, 36, 37, 39, 40, 41, 64, 95, 96, 200 };
      for( int lattice = 0; lattice < 2; ++lattice ) {
        for( usize i = 0; i < 200; ++i ) {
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
        for( usize n : sizes ) {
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

    // The fp32 arrays with a bound (the fp32 filter decided in fp64 from the level's
    // filtered_from on) give the widened scan's answer exactly: on random points, on a lattice
    // along its axes and diagonals (exact ties), on a flat face seen along its normal (ties
    // below fp32's resolution), on a plane whose fp32 products cancel, at sizes round the lanes'
    // widths, the blocks and every level's switch, and with a zero, tiny or huge direction.
    TEST_CASE( "batch: furthest_along with a bound is the widened scan's answer" ) {
      static fp32       x[5000], y[5000], z[5000];
      xor_shift::Rng32  rng( 17 );
      const usize sizes[] = { 1,   7,   8,   9,   15,  16,  17,  39,   40,  41,  47,
                                    48,  49,  63,  64,  65,  87,  88,  89,   127, 128, 129,
                                    130, 135, 191, 255, 256, 257, 300, 1000, 5000 };
      const char       *names[] = { "random", "lattice", "flat face", "cancelling plane" };
      for( int kind = 0; kind < 4; ++kind ) {
        fp32 bound = 0;
        for( usize i = 0; i < 5000; ++i ) {
          if( kind == 0 ) {
            x[i] = fp32( rng.drand( -5, 5 ) );
            y[i] = fp32( rng.drand( -5, 5 ) );
            z[i] = fp32( rng.drand( -5, 5 ) );
          } else if( kind == 1 ) {
            x[i] = fp32( i % 7 ) - 3;
            y[i] = fp32( ( i / 7 ) % 7 ) - 3;
            z[i] = fp32( i / 49 % 7 ) - 3;
          } else if( kind == 2 ) {
            x[i] = fp32( rng.drand( -1, 1 ) );
            y[i] = fp32( rng.drand( -1, 1 ) );
            z[i] = fp32( 1 + 1e-7 * rng.drand( -1, 1 ) );
          } else {
            // Large coordinates on a plane across the direction: the fp32 products nearly cancel,
            // and the furthest point's fp32 value is often below the fp32 largest (about one
            // in five directions), so the margin is needed.
            const fp64 a = rng.drand( -1000, 1000 ), b = rng.drand( -1000, 1000 );
            x[i] = fp32( a );
            y[i] = fp32( b );
            z[i] = fp32( ( 1 - 0.6 * a - 0.7 * b ) / 0.9 + 1e-4 * rng.drand( -1, 1 ) );
          }
          const fp32 c[3] = { std::fabs( x[i] ), std::fabs( y[i] ), std::fabs( z[i] ) };
          for( int k = 0; k < 3; ++k ) {
            bound = c[k] > bound ? c[k] : bound;
          }
        }
        for( usize n : sizes ) {
          bool ok = batch::furthest_along( x, y, z, 0, vec3( 1, 0, 0 ), bound ) == 0 &&
                    batch::furthest_along( x, y, z, n, vec3( 0, 0, 0 ), bound ) ==
                      batch::furthest_along( x, y, z, n, vec3( 0, 0, 0 ) );
          for( int k = 0; k < 64; ++k ) {
            vec3 d;
            if( kind == 1 && k < 13 ) {
              d = batch::direction_of_pair( uint32( k ) );
            } else if( kind == 2 ) {
              d = vec3( rng.drand( -1e-7, 1e-7 ), rng.drand( -1e-7, 1e-7 ), 1 );
            } else if( kind == 3 ) {
              d = vec3(
                0.6 + rng.drand( -1e-7, 1e-7 ), 0.7 + rng.drand( -1e-7, 1e-7 ),
                0.9 + rng.drand( -1e-7, 1e-7 )
              );
            } else {
              d = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
            }
            const fp64 scale = k % 3 == 0 ? 1 : k % 3 == 1 ? 1e-200 : 1e200;
            d                = d * scale;
            ok               = ok &&
                               batch::furthest_along( x, y, z, n, d, bound ) ==
                                 batch::furthest_along( x, y, z, n, d ) &&
                               batch::furthest_along( x, y, z, n, -d, bound ) ==
                                 batch::furthest_along( x, y, z, n, -d );
          }
          INFO( names[kind] << ", n = " << n );
          CHECK( ok );
        }
      }
    }

    TEST_CASE( "batch: extents_along finds the least and the most along three directions" ) {
      xor_shift::Rng32 rng( 77 );
      fp64             x[67], y[67], z[67], xw[67], yw[67], zw[67];
      fp32             xf[67], yf[67], zf[67];
      vec3             points[67];
      vec3f            floats[67];
      uint32           wrong = 0;
      for( usize n = 1; n <= 67; ++n ) {
        for( usize i = 0; i < 67; ++i ) { // those past n are further out than all others
          const fp64 most = i < n ? 1 : 100;
          x[i]            = rng.drand( -most, most );
          y[i]            = rng.drand( -most, most );
          z[i]            = rng.drand( -most, most );
          xw[i] = xf[i] = fp32( x[i] );
          yw[i] = yf[i] = fp32( y[i] );
          zw[i] = zf[i] = fp32( z[i] );
          points[i]     = vec3( x[i], y[i], z[i] );
          floats[i]     = vec3f( xf[i], yf[i], zf[i] );
        }
        vec3 row[3];
        for( vec3 &r : row ) {
          r = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        }
        const mat3               m( row[0], row[1], row[2] );
        const batch::extents_res a = batch::extents_along( x, y, z, n, m );
        const batch::extents_res f = batch::extents_along( xf, yf, zf, n, m );
        const batch::extents_res p = batch::extents_along( points, n, m );
        const batch::extents_res q = batch::extents_along( floats, n, m );
        wrong += p.least == a.least && p.most == a.most ? 0 : 1;
        wrong += q.least == f.least && q.most == f.most ? 0 : 1;
        for( uint32 k = 0; k < 3; ++k ) {
          const vec3 &d     = row[k];
          fp64        least = 1e300, most = -1e300, least_f = 1e300, most_f = -1e300;
          for( usize i = 0; i < n; ++i ) {
            // separate statements: no fusion
            const fp64 xd = x[i] * d.x, yd = y[i] * d.y, zd = z[i] * d.z;
            const fp64 xe = xw[i] * d.x, ye = yw[i] * d.y, ze = zw[i] * d.z;
            const fp64 sd = xd + yd, se = xe + ye;
            const fp64 v = sd + zd, w = se + ze;
            least   = v < least ? v : least;
            most    = v > most ? v : most;
            least_f = w < least_f ? w : least_f;
            most_f  = w > most_f ? w : most_f;
          }
          wrong += a.least.a[k] != least || a.most.a[k] != most ? 1 : 0;
          wrong += f.least.a[k] != least_f || f.most.a[k] != most_f ? 1 : 0;
        }
      }
      CHECK( wrong == 0 );
    }
  } // namespace batch_extremes_test
} // namespace styx
