#pragma once

namespace styx {
  namespace batch_distances_test {

    // The first point at the largest distance, one point after another by the formulas distances.h
    // documents: from the line (0) or the plane (1) through a along or across d, from the plane
    // dot( d, p ) = 0.25 (2), or by the triangle with a and b (3).
    inline fp64 distance_of(
      int kind, const vec3 &p, const vec3 &a, const vec3 &b, const vec3 &d
    ) {
      fp64 r = 0;
      switch( kind ) {
        case 0: {
          const vec3 e = p - a;
          r            = len( e - d * dot( e, d ) );
        } break;
        case 1: {
          r = fabs( dot( p - a, d ) );
        } break;
        case 2: {
          r = fabs( dot( d, p ) - 0.25 );
        } break;
        case 3: {
          r = len_sqr( cross( b - a, p - a ) );
        } break;
      }
      return r;
    }

    inline batch::furthest_point one_by_one(
      int kind, const vec3 *p, usize n, const vec3 &a, const vec3 &b, const vec3 &d
    ) {
      batch::furthest_point r = { 0, -1 };
      for( usize i = 0; i < n; ++i ) {
        const fp64 v = distance_of( kind, p[i], a, b, d );
        if( v > r.distance ) {
          r = { uint32( i ), v };
        }
      }
      return r;
    }

    inline bool same( const batch::furthest_point &a, const batch::furthest_point &b ) {
      return a.index == b.index && a.distance == b.distance;
    }

    // The points as x, y and z arrays, for the other layout.
    struct arrays {
      fp64 x[200], y[200], z[200];
    };
    inline void split( const vec3 *p, usize n, arrays &a ) {
      for( usize i = 0; i < n; ++i ) {
        a.x[i] = p[i].x;
        a.y[i] = p[i].y;
        a.z[i] = p[i].z;
      }
    }

    // Random points, or a lattice, on which many points tie.
    inline void make_points( vec3 *p, usize n, bool lattice, xor_shift::Rng32 &rng ) {
      for( usize i = 0; i < n; ++i ) {
        p[i] = lattice ? vec3( fp64( i % 3 ), fp64( ( i / 3 ) % 3 ), fp64( i / 9 % 3 ) ) :
                         vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
      }
    }

    // Sizes round the lanes' widths, the chains and the switch to the lanes.
    const usize sizes[] = { 0,  1,  2,  3,  4,  5,  6,  7,  8,  9,  11, 12,
                            13, 15, 16, 17, 18, 19, 20, 23, 24, 31, 33, 200 };

    TEST_CASE( "batch: the point furthest from a line or a plane, as one by one" ) {
      static vec3      p[200];
      static arrays    q;
      static fp64      out[202];
      xor_shift::Rng32 rng( 19 );
      for( int lattice = 0; lattice < 2; ++lattice ) {
        make_points( p, 200, lattice != 0, rng );
        split( p, 200, q );
        for( usize n : sizes ) {
          bool ok = true, written = true;
          for( int k = 0; k < 40; ++k ) {
            // Every third along an axis, where the lattice ties.
            const vec3 d =
              k % 3 == 0 ?
                vec3( k % 2, ( k + 1 ) % 2, 0 ) :
                norm( vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( 0.1, 1 ) ) );
            const vec3 a = p[k], b = p[k + 40];
            // Both layouts.
            const batch::furthest_point line     = one_by_one( 0, p, n, a, b, d );
            const batch::furthest_point plane    = one_by_one( 1, p, n, a, b, d );
            const batch::furthest_point offset   = one_by_one( 2, p, n, a, b, d );
            const batch::furthest_point triangle = one_by_one( 3, p, n, a, b, d );
            ok = ok && same( batch::furthest_from_line( p, n, a, d ), line );
            ok = ok && same( batch::furthest_from_line( q.x, q.y, q.z, n, a, d ), line );
            ok = ok && same( batch::furthest_from_plane( p, n, a, d ), plane );
            ok = ok && same( batch::furthest_from_plane( q.x, q.y, q.z, n, a, d ), plane );
            ok = ok && same( batch::furthest_from_plane( p, n, d, 0.25 ), offset );
            ok = ok && same( batch::furthest_from_plane( q.x, q.y, q.z, n, d, 0.25 ), offset );
            ok = ok && same( batch::largest_triangle( p, n, a, b ), triangle );
            ok = ok && same( batch::largest_triangle( q.x, q.y, q.z, n, a, b ), triangle );
            // With the distances written: the same answer, every distance, and nothing past them.
            for( int way = 0; way < 4; ++way ) {
              const int kind = way / 2;
              out[n] = out[n + 1] = 77;
              batch::furthest_point r;
              switch( way ) {
                case 0: {
                  r = batch::furthest_from_line( p, n, a, d, out );
                } break;
                case 1: {
                  r = batch::furthest_from_line( q.x, q.y, q.z, n, a, d, out );
                } break;
                case 2: {
                  r = batch::furthest_from_plane( p, n, a, d, out );
                } break;
                default: {
                  r = batch::furthest_from_plane( q.x, q.y, q.z, n, a, d, out );
                } break;
              }
              ok      = ok && same( r, kind == 0 ? line : plane );
              written = written && out[n] == 77 && out[n + 1] == 77;
              for( usize i = 0; i < n; ++i ) {
                written = written && out[i] == distance_of( kind, p[i], a, b, d );
              }
            }
          }
          INFO( ( lattice != 0 ? "lattice" : "random" ) << ", n = " << n );
          CHECK( ok );
          CHECK( written );
        }
      }
    }

    TEST_CASE( "batch: furthest_from_point only takes points whose value reaches the floor" ) {
      static vec3      p[200];
      static arrays    q;
      static fp64      value[200];
      xor_shift::Rng32 rng( 23 );
      for( int lattice = 0; lattice < 2; ++lattice ) {
        make_points( p, 200, lattice != 0, rng );
        split( p, 200, q );
        for( usize n : sizes ) {
          bool ok = true;
          for( int k = 0; k < 40; ++k ) {
            // Values in steps of 0.1, so some equal the floor, up to one above them all.
            for( usize i = 0; i < n; ++i ) {
              value[i] = fp64( uint32( rng.drand( 0, 10 ) ) ) * 0.1;
            }
            const fp64            floor = fp64( k % 11 ) * 0.1;
            const vec3            c     = lattice != 0 ? vec3( 1, 1, 1 ) : p[k] * 0.5;
            batch::furthest_point r     = { 0, -1 };
            for( usize i = 0; i < n; ++i ) {
              const fp64 v = dot( p[i] - c, p[i] - c );
              if( value[i] >= floor && v > r.distance ) {
                r = { uint32( i ), v };
              }
            }
            ok = ok && same( batch::furthest_from_point( p, n, c, value, floor ), r );
            ok = ok && same( batch::furthest_from_point( q.x, q.y, q.z, n, c, value, floor ), r );
          }
          INFO( ( lattice != 0 ? "lattice" : "random" ) << ", n = " << n );
          CHECK( ok );
        }
      }
    }

    TEST_CASE( "batch: furthest_at_sides finds each side's furthest point" ) {
      static vec3      p[200];
      static arrays    q;
      xor_shift::Rng32 rng( 29 );
      for( int lattice = 0; lattice < 2; ++lattice ) {
        make_points( p, 200, lattice != 0, rng );
        split( p, 200, q );
        for( usize n : sizes ) {
          bool ok = true;
          for( int k = 0; k < 40 && n > 0; ++k ) {
            // From sides no point reaches to sides most do; on the lattice, points lie on them.
            const fp64 in      = lattice != 0 ? fp64( k % 4 ) - 1 : rng.drand( -0.1, 1 );
            const fp64 low     = lattice != 0 ? in : in - 1;
            const fp64 high    = lattice != 0 ? 2 - in : 1 - in;
            const fp64 side[6] = { low, high, low, high, low, high };
            const vec3 c       = lattice != 0 ? vec3( 1, 1, 1 ) : p[k] * 0.1;
            uint32     from[6], want[6];
            for( int s = 0; s < 6; ++s ) {
              from[s] = want[s] = uint32( usize( k + 7 * s ) % n );
              fp64 best         = len_sqr( p[from[s]] - c );
              for( usize i = 0; i < n; ++i ) {
                const fp64 v  = s / 2 == 0 ? p[i].x : s / 2 == 1 ? p[i].y : p[i].z;
                const bool at = s % 2 == 0 ? v <= side[s] : v >= side[s];
                if( at && len_sqr( p[i] - c ) > best ) {
                  best    = len_sqr( p[i] - c );
                  want[s] = uint32( i );
                }
              }
            }
            const batch::side_points r = batch::furthest_at_sides( p, n, c, side, from );
            const batch::side_points t =
              batch::furthest_at_sides( q.x, q.y, q.z, n, c, side, from );
            for( int s = 0; s < 6; ++s ) {
              ok = ok && r.index[s] == want[s] && t.index[s] == want[s];
            }
          }
          INFO( ( lattice != 0 ? "lattice" : "random" ) << ", n = " << n );
          CHECK( ok );
        }
      }
    }
  } // namespace batch_distances_test
} // namespace styx
