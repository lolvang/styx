// What the exception faces cost in memory on the shapes the other explorations and the tests
// build, and what that says about how often and how badly the float hull's climb can stop short.
//
// A float hull stores its vertices rounded to fp32, so a flat face of four or more corners bends
// by up to fp32's rounding and the climb can stop on it short of the true support. The exception
// faces (explorations/float_builds) list every bent face with its corners and the narrow cone of
// directions in which that can happen; after the climb, a direction in the cone of one of the
// stopping vertex's faces scans that face's corners. A face of 9 or more corners also gets fp32
// copies of its corners, for the SIMD scan.
//
// The lists' size measures the problem as well as its cost: the faces listed are the places
// where the climb can go wrong, their cones' share of all directions is how often a random
// direction lands in one, and the largest list is the most a scan must look at.
//
// Per shape, as built and turned by a random rotation, it prints the float hull's vertices and
// faces, the faces of 4 or more corners, then for the lists that leave out quads (5+, the tuned
// choice) the faces listed, their corners, the fp32 copies, the largest face, the cones' share
// of directions, the bytes, and the hull's size with the lists over its size without, and that
// ratio for the lists with quads (4+) as well. "climbs at" says at which levels the hull is large
// enough to climb; smaller hulls are scanned and need no lists.
#include <cmath>
#include <cstdio>
#include <cstring>

// The library's hooks this program sets (src/geometric/helpers/hooks.inl).
static bool split_faces = true;
#define STYX_HOOK_SPLIT_FACES() split_faces

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;
namespace gh = styx::geometric::helpers;

namespace {

  // ---- Point sets ---------------------------------------------------------------------------

  uint64 rng_state = 0x9E3779B97F4A7C15ull;

  fp64 uniform() { // in [-1, 1)
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return fp64( rng_state >> 11 ) / 9007199254740992.0 * 2 - 1;
  }

  vec3 in_ball() {
    for( ;; ) {
      const vec3 p( uniform(), uniform(), uniform() );
      if( len_sqr( p ) <= 1 && len_sqr( p ) > 1e-6 ) {
        return p;
      }
    }
  }

  vec3 on_sphere() {
    const vec3 q = in_ball();
    return q / len( q );
  }

  quat random_rotation() {
    for( ;; ) {
      const quat q( uniform(), uniform(), uniform(), uniform() );
      const fp64 l = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
      if( l > 1e-3 && l <= 1 ) {
        return norm( q );
      }
    }
  }

  enum set_kind {
    // Curved shapes and clouds (explorations/hull_matrix, hull_lean, manifold_cap).
    kind_sphere,     // on a unit sphere
    kind_ellipsoid,  // on an ellipsoid 1 x 0.5 x 0.25
    kind_ball,       // in a unit ball: most points inside
    kind_duplicates, // a sphere's points, each twice 1e-10 apart
    kind_slab,       // a unit ball squashed to 2e-3 thick
    kind_cube_cloud, // in a cube of half side 1
    // Boxes with points on their faces.
    kind_box,         // a 1 x 0.5 x 0.25 box's corners and its faces with 1e-4 noise
    kind_noisy_box,   // a 1 x 0.6 x 0.4 box: faces and corners all with 1e-4 noise
    kind_box_faces,   // a 1 x 0.7 x 0.5 box's corners, 30 points on its faces, 50 inside
    kind_lattice,     // a 10 x 10 x 10 lattice: every face full of coplanar points
    kind_prism,       // two count/2-gons of radius 0.8, 1 apart (cylinders)
    kind_exact_prism, // the same built at tolerance 0, so it keeps every rim point
    // Rounded shapes a game's content has: flat sides and strips of quads between curved parts.
    kind_rounded_box, // a 1 x 0.6 x 0.4 box rounded by 0.1: count / 8 points on each corner's
                      // octant, on a square grid of angles
    kind_capsule      // a capsule of radius 0.4 and half length 0.6: count / 2 points on each
                      // cap, rings by segments
  };

  // Exact polytopes and distorted shapes of 6 to 30 corners (explorations/hull_matrix's
  // polytopes): their corners in exact coordinates where the shape has them.
  enum polytope_kind {
    poly_none,
    poly_cuboid,
    poly_icosahedron,
    poly_cuboctahedron,
    poly_dodecahedron,
    poly_truncated_octahedron,
    poly_truncated_cube,
    poly_rhombicuboctahedron,
    poly_icosidodecahedron,
    poly_prism_n,
    poly_antiprism_n,
    poly_wedge,
    poly_jittered_octahedron,
    poly_parallelepiped,
    poly_tapered_box,
    poly_irregular_hexahedron,
    poly_rotated_box,
    poly_cut_box,
    poly_tapered_hex_prism,
    poly_sheared_hex_prism,
    poly_jittered_icosahedron,
    poly_jittered_dodecahedron,
    poly_rotated_dodecahedron
  };

  struct point_set {
    const char   *name;
    set_kind      kind;
    polytope_kind poly;
    uint32        count;
  };

  const point_set sets[] = {
    { "sphere 64", kind_sphere, poly_none, 64 },
    { "sphere 256", kind_sphere, poly_none, 256 },
    { "sphere 1000", kind_sphere, poly_none, 1000 },
    { "sphere 5000", kind_sphere, poly_none, 5000 },
    { "ellipsoid 128", kind_ellipsoid, poly_none, 128 },
    { "ellipsoid 2000", kind_ellipsoid, poly_none, 2000 },
    { "ball 1000", kind_ball, poly_none, 1000 },
    { "ball 5000", kind_ball, poly_none, 5000 },
    { "duplicates 1000", kind_duplicates, poly_none, 1000 },
    { "slab 5000", kind_slab, poly_none, 5000 },
    { "cube cloud 300", kind_cube_cloud, poly_none, 300 },
    { "box 1000", kind_box, poly_none, 1000 },
    { "noisy box 408", kind_noisy_box, poly_none, 408 },
    { "box + faces 88", kind_box_faces, poly_none, 88 },
    { "lattice 1000", kind_lattice, poly_none, 1000 },
    { "prism 16", kind_prism, poly_none, 16 },
    { "prism 32", kind_prism, poly_none, 32 },
    { "prism 64", kind_prism, poly_none, 64 },
    { "prism 128", kind_prism, poly_none, 128 },
    { "prism 256", kind_prism, poly_none, 256 },
    { "prism 512", kind_prism, poly_none, 512 },
    { "prism 1024", kind_prism, poly_none, 1024 },
    { "exact prism 64", kind_exact_prism, poly_none, 64 },
    { "exact prism 256", kind_exact_prism, poly_none, 256 },
    { "exact prism 1024", kind_exact_prism, poly_none, 1024 },
    { "rounded box 200", kind_rounded_box, poly_none, 200 },
    { "rounded box 648", kind_rounded_box, poly_none, 648 },
    { "rounded box 2048", kind_rounded_box, poly_none, 2048 },
    { "capsule 144", kind_capsule, poly_none, 144 },
    { "capsule 576", kind_capsule, poly_none, 576 },
    { "capsule 2304", kind_capsule, poly_none, 2304 },
    { "box 8", kind_box, poly_cuboid, 8 },
    { "cube 8", kind_box, poly_prism_n, 8 },
    { "antiprism 10", kind_box, poly_antiprism_n, 10 },
    { "icosahedron 12", kind_box, poly_icosahedron, 12 },
    { "cuboctahedron 12", kind_box, poly_cuboctahedron, 12 },
    { "prism 12", kind_box, poly_prism_n, 12 },
    { "dodecahedron 20", kind_box, poly_dodecahedron, 20 },
    { "trunc. oct. 24", kind_box, poly_truncated_octahedron, 24 },
    { "trunc. cube 24", kind_box, poly_truncated_cube, 24 },
    { "rhombicubo. 24", kind_box, poly_rhombicuboctahedron, 24 },
    { "antiprism 24", kind_box, poly_antiprism_n, 24 },
    { "icosidodeca. 30", kind_box, poly_icosidodecahedron, 30 },
    { "prism 48", kind_box, poly_prism_n, 48 },
    { "wedge 6", kind_box, poly_wedge, 6 },
    { "jit. octa. 6", kind_box, poly_jittered_octahedron, 6 },
    { "parallelepiped 8", kind_box, poly_parallelepiped, 8 },
    { "tapered box 8", kind_box, poly_tapered_box, 8 },
    { "irreg. hexa. 8", kind_box, poly_irregular_hexahedron, 8 },
    { "rotated box 8", kind_box, poly_rotated_box, 8 },
    { "cut box 10", kind_box, poly_cut_box, 10 },
    { "taper. hex 12", kind_box, poly_tapered_hex_prism, 12 },
    { "sheared hex 12", kind_box, poly_sheared_hex_prism, 12 },
    { "jit. icosa. 12", kind_box, poly_jittered_icosahedron, 12 },
    { "jit. dodeca. 20", kind_box, poly_jittered_dodecahedron, 20 },
    { "rot. dodeca. 20", kind_box, poly_rotated_dodecahedron, 20 },
  };

  // Every point ( +-a, +-b, +-c ) with its coordinates in each of the orders asked for (cyclic:
  // the three rotations; all: the six permutations), added to p[0 .. n) unless already there.
  uint32 add_signed( vec3 *p, uint32 n, fp64 a, fp64 b, fp64 c, bool all_orders ) {
    const int orders = all_orders ? 6 : 3;
    for( int o = 0; o < orders; ++o ) {
      for( int sgn = 0; sgn < 8; ++sgn ) {
        const fp64 x = sgn & 1 ? -a : a, y = sgn & 2 ? -b : b, z = sgn & 4 ? -c : c;
        const fp64 v[6][3] = { { x, y, z }, { y, z, x }, { z, x, y },
                               { y, x, z }, { x, z, y }, { z, y, x } };
        const vec3 q( v[o][0], v[o][1], v[o][2] );
        bool       seen = false;
        for( uint32 k = 0; k < n; ++k ) {
          seen = seen || ( p[k].x == q.x && p[k].y == q.y && p[k].z == q.z );
        }
        if( !seen ) {
          p[n++] = q;
        }
      }
    }
    return n;
  }

  // p turned by 0.7 radians round the axis ( 1, 2, 3 ).
  vec3 turned( const vec3 &p ) {
    const vec3 k = vec3( 1, 2, 3 ) / std::sqrt( 14.0 );
    const fp64 c = std::cos( 0.7 ), s = std::sin( 0.7 );
    return p * c + cross( k, p ) * s + k * ( dot( k, p ) * ( 1 - c ) );
  }

  vec3 jittered( const vec3 &p, fp64 amount ) {
    return p + vec3( uniform(), uniform(), uniform() ) * amount;
  }

  uint32 add_hexagon( vec3 *p, uint32 n, fp64 y, fp64 r, fp64 cx, fp64 cz ) {
    for( uint32 i = 0; i < 6; ++i ) {
      const fp64 a = 6.283185307179586 * fp64( i ) / 6;
      p[n++]       = vec3( cx + r * std::cos( a ), y, cz + r * std::sin( a ) );
    }
    return n;
  }

  uint32 polytope_points( const point_set &s, vec3 *p ) {
    const fp64 phi = 0.5 * ( 1 + std::sqrt( 5.0 ) );
    uint32     n   = 0;
    switch( s.poly ) {
      case poly_cuboid: {
        for( uint32 i = 0; i < 8; ++i ) {
          p[n++] = vec3( i & 1 ? 1 : -1, i & 2 ? 0.5 : -0.5, i & 4 ? 0.25 : -0.25 );
        }
      } break;
      case poly_icosahedron: {
        n = add_signed( p, n, 0, 1, phi, false );
      } break;
      case poly_cuboctahedron: {
        n = add_signed( p, n, 1, 1, 0, true );
      } break;
      case poly_dodecahedron: {
        n = add_signed( p, n, 1, 1, 1, false );
        n = add_signed( p, n, 0, 1 / phi, phi, false );
      } break;
      case poly_truncated_octahedron: {
        n = add_signed( p, n, 0, 1, 2, true );
      } break;
      case poly_truncated_cube: {
        n = add_signed( p, n, std::sqrt( 2.0 ) - 1, 1, 1, true );
      } break;
      case poly_rhombicuboctahedron: {
        n = add_signed( p, n, 1, 1, 1 + std::sqrt( 2.0 ), true );
      } break;
      case poly_icosidodecahedron: {
        n = add_signed( p, n, 0, 0, phi, false );
        n = add_signed( p, n, 0.5, 0.5 * phi, 0.5 * phi * phi, false );
      } break;
      case poly_prism_n:
      case poly_antiprism_n: {
        const uint32 m = s.count / 2;
        for( uint32 i = 0; i < s.count; ++i ) {
          const bool top = i >= m;
          const fp64 t =
            fp64( i % m ) + ( top && s.poly == poly_antiprism_n ? 0.5 : 0 ) + ( m == 4 ? 0.5 : 0 );
          const fp64 a = 6.283185307179586 * t / fp64( m );
          p[n++]       = vec3( std::cos( a ), top ? 0.5 : -0.5, std::sin( a ) );
        }
      } break;
      case poly_wedge: {
        for( uint32 i = 0; i < 6; ++i ) {
          const fp64 y    = i < 3 ? -0.5 : 0.5;
          const vec3 t[3] = { vec3( -1, 0, -0.6 ), vec3( 1, 0, -0.6 ), vec3( 0, 0, 0.8 ) };
          p[n++]          = t[i % 3] + vec3( 0.3 * y, y, 0 );
        }
      } break;
      case poly_jittered_octahedron: {
        n = add_signed( p, n, 1, 0, 0, false );
        for( uint32 i = 0; i < n; ++i ) {
          p[i] = jittered( p[i], 0.15 );
        }
      } break;
      case poly_parallelepiped:
      case poly_irregular_hexahedron:
      case poly_rotated_box:
      case poly_cut_box: {
        const vec3 h = s.poly == poly_irregular_hexahedron ? vec3( 1, 1, 1 ) :
                       s.poly == poly_parallelepiped       ? vec3( 1, 0.5, 0.5 ) :
                                                             vec3( 1, 0.5, 0.25 );
        for( uint32 i = 0; i < 8; ++i ) {
          const vec3 c( i & 1 ? h.x : -h.x, i & 2 ? h.y : -h.y, i & 4 ? h.z : -h.z );
          if( s.poly == poly_parallelepiped ) {
            p[n++] =
              vec3( c.x + 0.5 * c.y + 0.2 * c.z, 0.1 * c.x + c.y + 0.3 * c.z, 0.4 * c.y + c.z );
          } else if( s.poly == poly_irregular_hexahedron ) {
            p[n++] = jittered( c, 0.2 );
          } else if( s.poly == poly_rotated_box ) {
            p[n++] = turned( c );
          } else if( i == 7 ) {
            p[n++] = c - vec3( 0.4, 0, 0 );
            p[n++] = c - vec3( 0, 0.2, 0 );
            p[n++] = c - vec3( 0, 0, 0.1 );
          } else {
            p[n++] = c;
          }
        }
      } break;
      case poly_tapered_box: {
        for( uint32 i = 0; i < 8; ++i ) {
          const bool top = ( i & 4 ) != 0;
          const fp64 hx = top ? 0.6 : 1, hz = top ? 0.3 : 0.5;
          p[n++] = vec3(
            ( i & 1 ? hx : -hx ) + ( top ? 0.2 : 0 ), top ? 0.4 : -0.4,
            ( i & 2 ? hz : -hz ) + ( top ? 0.1 : 0 )
          );
        }
      } break;
      case poly_tapered_hex_prism: {
        n = add_hexagon( p, n, -0.5, 1, 0, 0 );
        n = add_hexagon( p, n, 0.5, 0.6, 0.2, 0 );
      } break;
      case poly_sheared_hex_prism: {
        n = add_hexagon( p, n, -0.5, 1, 0, 0 );
        n = add_hexagon( p, n, 0.5, 1, 0.4, 0.25 );
      } break;
      case poly_jittered_icosahedron: {
        n = add_signed( p, n, 0, 1, phi, false );
        for( uint32 i = 0; i < n; ++i ) {
          p[i] = jittered( p[i], 0.15 );
        }
      } break;
      case poly_jittered_dodecahedron:
      case poly_rotated_dodecahedron: {
        n = add_signed( p, n, 1, 1, 1, false );
        n = add_signed( p, n, 0, 1 / phi, phi, false );
        for( uint32 i = 0; i < n; ++i ) {
          p[i] = s.poly == poly_rotated_dodecahedron ? turned( p[i] ) : jittered( p[i], 0.1 );
        }
      } break;
      default: {
      } break;
    }
    return n;
  }

  // The set's points, turned by a random rotation when turn is set. The generator is seeded from
  // the set, so the points as built and turned are the same before the turn.
  uint32 make_points( const point_set &s, bool turn, vec3 *p ) {
    rng_state = 0x9E3779B97F4A7C15ull + s.count * 31 + uint64( s.kind ) * 7 + uint64( s.poly );
    uint32 n  = 0;
    if( s.poly != poly_none ) {
      n = polytope_points( s, p );
    } else {
      switch( s.kind ) {
        case kind_sphere:
        case kind_duplicates: {
          for( ; n < s.count; ++n ) {
            p[n] = s.kind == kind_duplicates && n % 2 == 1 ? p[n - 1] + vec3( 1e-10, 0, 0 ) :
                                                             on_sphere();
          }
        } break;
        case kind_ellipsoid: {
          for( ; n < s.count; ++n ) {
            const vec3 u = on_sphere();
            p[n]         = vec3( u.x, 0.5 * u.y, 0.25 * u.z );
          }
        } break;
        case kind_ball:
        case kind_slab: {
          for( ; n < s.count; ++n ) {
            p[n] = in_ball();
            if( s.kind == kind_slab ) {
              p[n].y *= 2e-3;
            }
          }
        } break;
        case kind_cube_cloud: {
          for( ; n < s.count; ++n ) {
            p[n] = vec3( uniform(), uniform(), uniform() );
          }
        } break;
        case kind_box:
        case kind_noisy_box:
        case kind_box_faces: {
          const vec3 h     = s.kind == kind_box       ? vec3( 1, 0.5, 0.25 ) :
                             s.kind == kind_noisy_box ? vec3( 1, 0.6, 0.4 ) :
                                                        vec3( 1, 0.7, 0.5 );
          const fp64 noise = s.kind == kind_box_faces ? 0 : 1e-4;
          for( uint32 i = 0; i < 8; ++i ) {
            p[n++] = vec3( i & 1 ? h.x : -h.x, i & 2 ? h.y : -h.y, i & 4 ? h.z : -h.z );
            if( s.kind == kind_noisy_box ) {
              p[n - 1] = jittered( p[n - 1], noise );
            }
          }
          const uint32 on_faces = s.kind == kind_box_faces ? 30 : s.count - 8;
          for( uint32 i = 0; i < on_faces; ++i ) {
            vec3       q( uniform() * h.x, uniform() * h.y, uniform() * h.z );
            const int  axis = int( i % 3 );
            const fp64 side = ( i / 3 ) % 2 ? 1.0 : -1.0;
            const fp64 off  = side + uniform() * noise;
            if( axis == 0 ) {
              q.x = off * h.x;
            } else if( axis == 1 ) {
              q.y = off * h.y;
            } else {
              q.z = off * h.z;
            }
            p[n++] = q;
          }
          if( s.kind == kind_box_faces ) {
            for( uint32 i = 0; i < 50; ++i ) {
              p[n++] = vec3( uniform() * h.x, uniform() * h.y, uniform() * h.z ) * 0.9;
            }
          }
        } break;
        case kind_lattice: {
          for( int x = 0; x < 10; ++x ) {
            for( int y = 0; y < 10; ++y ) {
              for( int z = 0; z < 10; ++z ) {
                p[n++] = vec3( x - 4.5, ( y - 4.5 ) * 0.7, ( z - 4.5 ) * 0.5 ) * 0.2;
              }
            }
          }
        } break;
        case kind_rounded_box: {
          const vec3   h( 0.9, 0.5, 0.3 );
          const uint32 m = uint32( std::sqrt( fp64( s.count / 8 ) ) + 0.5 ) - 1;
          for( uint32 o = 0; o < 8; ++o ) {
            const vec3 sg( o & 1 ? 1 : -1, o & 2 ? 1 : -1, o & 4 ? 1 : -1 );
            for( uint32 i = 0; i <= m; ++i ) {
              for( uint32 j = 0; j <= m; ++j ) {
                const fp64 t = 1.5707963267948966 * i / m, f = 1.5707963267948966 * j / m;
                const vec3 u(
                  std::sin( t ) * std::cos( f ), std::sin( t ) * std::sin( f ), std::cos( t )
                );
                p[n++] = vec3(
                  sg.x * ( h.x + 0.1 * u.x ), sg.y * ( h.y + 0.1 * u.y ), sg.z * ( h.z + 0.1 * u.z )
                );
              }
            }
          }
        } break;
        case kind_capsule: {
          // rings 0 .. m from the pole to the equator, 4 m segments: 2 ( m + 1 ) 4 m points
          uint32 m = 1;
          while( 8 * ( m + 1 ) * ( m + 1 ) <= s.count ) {
            ++m;
          }
          m -= 1;
          for( uint32 c = 0; c < 2; ++c ) {
            const fp64 side = c == 0 ? 1.0 : -1.0;
            for( uint32 i = 0; i <= m; ++i ) {
              for( uint32 j = 0; j < 4 * m; ++j ) {
                const fp64 t = 1.5707963267948966 * i / m, f = 6.283185307179586 * j / ( 4 * m );
                p[n++] = vec3(
                  0.4 * std::sin( t ) * std::cos( f ), side * ( 0.6 + 0.4 * std::cos( t ) ),
                  0.4 * std::sin( t ) * std::sin( f )
                );
              }
            }
          }
        } break;
        case kind_prism:
        case kind_exact_prism: {
          for( uint32 j = 0; j < s.count / 2; ++j ) {
            const fp64 a = 6.283185307179586 * j / ( s.count / 2 );
            p[n++]       = vec3( 0.8 * std::cos( a ), -0.5, 0.8 * std::sin( a ) );
            p[n++]       = vec3( 0.8 * std::cos( a ), 0.5, 0.8 * std::sin( a ) );
          }
        } break;
      }
    }
    if( turn ) {
      const quat q = random_rotation();
      for( uint32 i = 0; i < n; ++i ) {
        p[i] = rotate( p[i], q );
      }
    }
    return n;
  }

  // ---- Exception faces ----------------------------------------------------------------------

  // As explorations/float_builds stores one: the face's normal normalised in fp64, its cone's
  // half angle squared, and where its corners and their fp32 copies start.
  struct exception_face {
    vec3   normal;
    fp64   tilt2;
    uint32 first;
    uint32 count;
    uint32 copy;
  };

  // Faces from 9 corners also get fp32 copies of their corners, for the SIMD scan.
  const uint32 ex_copy_from = 9;

  struct ex_stats {
    uint32 listed;  // faces listed
    uint32 corners; // their corners: the ids list, and each corner's entry in its vertex's
                    // list of faces
    uint32 copies;  // fp32 copies of corners, for faces of 9 or more
    uint32 largest; // the most corners in a listed face
    fp64   share;   // the cones' share of all directions, summed over the listed faces
    usize  bytes;   // the lists' size, as explorations/float_builds counts it
  };

  // The exception lists of a float hull, every bent face of at least least_corners corners,
  // counted as make_hull_ex in explorations/float_builds builds them. ids is scratch for one
  // face's corners.
  ex_stats exception_stats( const hull_dataf &c, uint32 least_corners, uint32 *id ) {
    ex_stats r = { 0, 0, 0, 0, 0, 0 };
    for( uint32 f = 0; f < c.face_count; ++f ) {
      const uint32 n = gh::hull_face( c, f, id );
      if( n < least_corners || n < 4 ) {
        continue;
      }
      const vec3 u   = norm( vec3( c.nx[f], c.ny[f], c.nz[f] ) );
      fp64       top = -1e300, low = 1e300, rise = 1e300;
      vec3       prev( c.x[id[n - 1]], c.y[id[n - 1]], c.z[id[n - 1]] );
      vec3       p( c.x[id[0]], c.y[id[0]], c.z[id[0]] );
      for( uint32 i = 0; i < n; ++i ) {
        const uint32 j = i + 1 < n ? i + 1 : 0;
        const vec3   next( c.x[id[j]], c.y[id[j]], c.z[id[j]] );
        const fp64   dd = dot( u, p );
        top             = dd > top ? dd : top;
        low             = dd < low ? dd : low;
        const vec3 a = p - prev, b = next - p;
        const fp64 la = len( a ), lb = len( b );
        const fp64 ct   = dot( a, b ) / ( la * lb );
        const fp64 half = std::sqrt( 0.5 * ( 1 - ( ct < 1 ? ct : 1 ) ) );
        const fp64 e    = ( la < lb ? la : lb ) * half;
        rise            = e < rise ? e : rise;
        prev            = p;
        p               = next;
      }
      const fp64 bent = top - low;
      if( bent == 0 || rise <= 0 ) {
        continue;
      }
      const fp64 tilt  = 2 * bent / rise;
      const fp64 tilt2 = tilt * tilt < 1 ? tilt * tilt : 1;
      r.listed += 1;
      r.corners += n;
      r.copies += n >= ex_copy_from ? n : 0;
      r.largest = n > r.largest ? n : r.largest;
      // A cone of half angle t covers ( 1 - cos t ) / 2 of all directions.
      r.share += 0.5 * tilt2 / ( 1 + std::sqrt( 1 - tilt2 ) );
    }
    if( r.listed > 0 ) {
      r.bytes = sizeof( exception_face ) * r.listed + 4 * usize( c.vertex_count + 1 ) +
                8 * usize( r.corners ) + 12 * usize( r.copies );
    }
    return r;
  }

  // A float hull's own size: the struct, its coordinates, normals, face edges and adjacency.
  usize hull_bytes( const hull_dataf &h ) {
    return sizeof( hull_dataf ) + 12 * usize( h.padded_count ) + 12 * usize( h.face_count ) +
           8 * usize( h.face_count ) + 4 * usize( h.vertex_count + 1 ) +
           4 * usize( h.vertex_first[h.vertex_count] );
  }

  uint32 faces_from( const hull_dataf &c, uint32 least, uint32 *id ) {
    uint32 k = 0;
    for( uint32 f = 0; f < c.face_count; ++f ) {
      k += gh::hull_face( c, f, id ) >= least ? 1 : 0;
    }
    return k;
  }

} // namespace

int main() {
  split_faces = false; // measured on the hulls as built before the face split
  mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
  mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
  vec3              *pts = arena.push_array<vec3>( 6000 );
  uint32            *id  = arena.push_array<uint32>( 6000 );
  const usize        top = arena.pos();

  std::printf(
    "Exception lists per shape: the float hull from make_hull_dataf, its lists without quads "
    "(5+) and with them (4+). A float hull climbs from 256 vertices at avx and up, 64 at SSE2 and "
    "SSE4, 32 at the scalar level.\n\n"
  );
  std::printf(
    "| shape | pose | vertices | faces | faces 4+ | listed | corners | copies | largest | "
    "share | hull bytes | list bytes | ratio 5+ | ratio 4+ | climbs at |\n"
  );
  std::printf( "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|\n" );
  for( const point_set &s : sets ) {
    for( int turn = 0; turn < 2; ++turn ) {
      arena.pop( arena.pos() - top );
      scratch.reset();
      const uint32      n = make_points( s, turn == 1, pts );
      quickhull_options qh;
      if( s.kind == kind_exact_prism ) {
        qh.tolerance = 0;
      }
      const hull_data_reported b = make_hull_data_reported( pts, n, arena, scratch, qh );
      if( b.hull == nullptr || b.hull->dimension != 3 ) {
        std::printf( "| %s | %s | (not a solid hull) |\n", s.name, turn ? "turned" : "built" );
        continue;
      }
      const hull_dataf *h     = convert_hull_dataf( *b.hull, arena );
      const ex_stats    five  = exception_stats( *h, 5, id );
      const ex_stats    four  = exception_stats( *h, 4, id );
      const fp64        base  = fp64( hull_bytes( *h ) );
      const uint32      v     = h->vertex_count;
      const char       *climb = v >= 256 ? "every level" :
                                v >= 64  ? "below avx" :
                                v >= 32  ? "scalar" :
                                           "";
      std::printf(
        "| %s | %s | %u | %u | %u | %u | %u | %u | %u | %.1e | %.0f | %zu | %.3f | %.3f | %s |\n",
        s.name, turn ? "turned" : "built", h->vertex_count, h->face_count, faces_from( *h, 4, id ),
        five.listed, five.corners, five.copies, five.largest, five.share, base, five.bytes,
        ( base + fp64( five.bytes ) ) / base, ( base + fp64( four.bytes ) ) / base, climb
      );
    }
  }
  return 0;
}
