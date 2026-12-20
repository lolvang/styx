// The hull matrix (plan 9b, step 5): every builder, option set and storage layout pair that is
// implemented, built on the standard point sets and measured, one table per measure.
//
// Today there are three layouts: the full hull (convex_hull, make_convex_hull), the lean one
// (hull_data, make_hull_data: neighbours in turn round each vertex, faces walked) and the polygon
// hull (polygon_hull, make_polygon_hull: face lists and planes, no adjacency, the normals in x, y
// and z arrays for the SIMD scan). The half-edge hull and gift wrapping were dropped on
// 2026-12-18. The
// option sets are the defaults and one change each: the exact lean hull (tolerance 0), a coarse
// one (1e-2), the filter of inside points off, the broad phase off, count budgets of 32 and
// 128 vertices, Jolt's coplanar list, the angle merge at 3 degrees (the polygon hull
// only), the crop covering budget of 32 vertices (plan 9b step 7), the exact grid hull
// (grid_hull_options, Bullet's idea, at its default resolution; plan 9b step 8), and support
// sampling (support_sample_options, Bullet's btShapeHull: Quickhull on the support points of 98
// and 386 directions; plan 9b step 8). A layout or
// option set the later steps add is one more entry in `layouts` or `option_sets` below.
//
// Measures, per point set and pair:
//
//   build     ns per input point, the fastest of repeated batches of builds (50,000 points'
//             worth each) in warm arenas, the arena resets included, on os::ticks
//   memory    out and scratch bytes per input point (a fresh scratch arena's high-water mark)
//   counts    the hull's vertices and faces
//   error     the build's measured error (quickhull_options::measure_error) over half the
//             points' bounding box diagonal
//   overshoot the measured overshoot (the hull outside the input), the same way
//   support   on the lean hulls: ns per call of the scan and of the climb from the start
//             table, over 4,096 random directions, and the share of climbs that agree with the
//             scan; the polygon hull has no adjacency, so its support is the scan column
//   manifold  on the lean and polygon hulls of a sphere, a noisy box and a prism: ns per
//             manifold() against every implicit shape type and a hull, resting 1 mm deep
//             (placed along the contact normal), tilted 5 degrees and sliding, with the mean
//             point count
//
// Each section's time goes to stderr: the builds (each option set's timed builds and its report
// pass with the error, apart), the support and the manifolds.
//
// The full hull has no shape type yet, so it has no query rows. The cap manifold's quality
// measures (explorations/manifold_cap) join when the cap manifold is in the library.
//
// All storage is arenas. Arguments (python zig.py explore hull-matrix ...): "small" for a quick
// smoke run (fewer sets and repetitions), "manifold" for the manifold tables alone, "polytopes"
// for the build tables on simple shapes without noise, as a program builds them at run time:
// exact polytopes of 8 to 48 corners, and distorted ones of 6 to 20 corners and about 5 to 20
// faces (edges not orthogonal, some faces not planar).
#include <cmath>
#include <cstdio>
#include <cstring>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;

namespace {

  // Nanoseconds since tick count t0, on the library's clock (os::ticks: QueryPerformanceCounter
  // on Windows).
  fp64 ns_since( int64 t0 ) { return fp64( os::ticks() - t0 ) * os::tick_seconds() * 1e9; }

  // ---- Point sets --------------------------------------------------------------------------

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

  enum set_kind {
    kind_sphere,     // on a unit sphere
    kind_ellipsoid,  // on an ellipsoid 1 x 0.5 x 0.25
    kind_ball,       // in a unit ball: most points inside
    kind_box,        // a 1 x 0.5 x 0.25 half-extent box's faces, 1e-4 noise, and its corners
    kind_prism,      // two 32-gons 1 apart
    kind_lattice,    // an 8 x 8 x 8 lattice, repeated
    kind_duplicates, // a sphere's points, each twice 1e-10 apart
    kind_flat,       // a disc's points
    kind_line,       // points on a segment
    kind_slab,       // a unit ball squashed to 2e-3 thick: points beyond sharp edges
    // (kind_cuboid and the ones after it are the polytopes, made by polytope_points)
    // Exact polytopes without noise, the simple shapes a program builds at run time: their
    // corners only, in exact coordinates where the shape has them (polytope_points).
    kind_cuboid,               // 8: a 1 x 0.5 x 0.25 half-extent box's corners
    kind_icosahedron,          // 12
    kind_cuboctahedron,        // 12
    kind_dodecahedron,         // 20
    kind_truncated_octahedron, // 24
    kind_truncated_cube,       // 24
    kind_rhombicuboctahedron,  // 24
    kind_icosidodecahedron,    // 30
    kind_prism_n,              // two regular count/2-gons 1 apart
    kind_antiprism_n,          // two regular count/2-gons 1 apart, turned half a step
    // Distorted shapes of about 6 to 20 faces: edges not orthogonal, some faces not planar.
    kind_wedge,                 // 6: a triangular prism, sheared (5 faces)
    kind_jittered_octahedron,   // 6: corners moved up to 0.15 (8 triangles)
    kind_parallelepiped,        // 8: a box under a general linear map (6 parallelograms)
    kind_tapered_box,           // 8: the top face smaller and shifted (6 planar faces)
    kind_irregular_hexahedron,  // 8: a cube's corners moved up to 0.2 (faces not planar)
    kind_rotated_box,           // 8: the 1 x 0.5 x 0.25 box turned off the axes
    kind_cut_box,               // 10: the box with one corner cut off (7 faces)
    kind_tapered_hex_prism,     // 12: the top hexagon smaller and shifted (8 faces)
    kind_sheared_hex_prism,     // 12: the top hexagon shifted (8 faces)
    kind_jittered_icosahedron,  // 12: corners moved up to 0.15 (20 triangles)
    kind_jittered_dodecahedron, // 20: corners moved up to 0.1 (the pentagons split)
    kind_rotated_dodecahedron   // 20: turned off the axes (12 planar pentagons)
  };

  struct point_set {
    const char *name;
    set_kind    kind;
    uint32      count;
  };

  const point_set all_sets[] = {
    { "sphere 8", kind_sphere, 8 },           { "sphere 64", kind_sphere, 64 },
    { "sphere 500", kind_sphere, 500 },       { "sphere 5000", kind_sphere, 5000 },
    { "ellipsoid 500", kind_ellipsoid, 500 }, { "ellipsoid 5000", kind_ellipsoid, 5000 },
    { "ball 1000", kind_ball, 1000 },         { "ball 5000", kind_ball, 5000 },
    { "box 1000", kind_box, 1000 },           { "prism 64", kind_prism, 64 },
    { "lattice 1000", kind_lattice, 1000 },   { "duplicates 1000", kind_duplicates, 1000 },
    { "flat 500", kind_flat, 500 },           { "line 100", kind_line, 100 },
    { "slab 5000", kind_slab, 5000 },
  };

  // The polytopes argument's sets: 10 to 50 corners, no noise.
  const point_set polytope_sets[] = {
    { "box 8", kind_cuboid, 8 },
    { "cube 8", kind_prism_n, 8 },
    { "antiprism 10", kind_antiprism_n, 10 },
    { "icosahedron 12", kind_icosahedron, 12 },
    { "cuboctahedron 12", kind_cuboctahedron, 12 },
    { "prism 12", kind_prism_n, 12 },
    { "prism 16", kind_prism_n, 16 },
    { "dodecahedron 20", kind_dodecahedron, 20 },
    { "trunc. oct. 24", kind_truncated_octahedron, 24 },
    { "trunc. cube 24", kind_truncated_cube, 24 },
    { "rhombicubo. 24", kind_rhombicuboctahedron, 24 },
    { "antiprism 24", kind_antiprism_n, 24 },
    { "icosidodeca. 30", kind_icosidodecahedron, 30 },
    { "prism 48", kind_prism_n, 48 },
    { "wedge 6", kind_wedge, 6 },
    { "jit. octa. 6", kind_jittered_octahedron, 6 },
    { "parallelepiped 8", kind_parallelepiped, 8 },
    { "tapered box 8", kind_tapered_box, 8 },
    { "irreg. hexa. 8", kind_irregular_hexahedron, 8 },
    { "rotated box 8", kind_rotated_box, 8 },
    { "cut box 10", kind_cut_box, 10 },
    { "taper. hex 12", kind_tapered_hex_prism, 12 },
    { "sheared hex 12", kind_sheared_hex_prism, 12 },
    { "jit. icosa. 12", kind_jittered_icosahedron, 12 },
    { "jit. dodeca. 20", kind_jittered_dodecahedron, 20 },
    { "rot. dodeca. 20", kind_rotated_dodecahedron, 20 },
  };

  const point_set smoke_sets[] = {
    { "sphere 64", kind_sphere, 64 },
    { "ball 1000", kind_ball, 1000 },
    { "box 1000", kind_box, 1000 },
    { "flat 500", kind_flat, 500 },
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

  // p turned by 0.7 radians round the axis ( 1, 2, 3 ) (Rodrigues' formula).
  vec3 turned( const vec3 &p ) {
    const vec3 k = vec3( 1, 2, 3 ) / std::sqrt( 14.0 );
    const fp64 c = std::cos( 0.7 ), s = std::sin( 0.7 );
    return p * c + cross( k, p ) * s + k * ( dot( k, p ) * ( 1 - c ) );
  }

  // p moved by up to `amount` in each coordinate, from the set's seeded generator.
  vec3 jittered( const vec3 &p, fp64 amount ) {
    return p + vec3( uniform(), uniform(), uniform() ) * amount;
  }

  // A hexagon's corners at height y, radius r, centred at ( cx, y, cz ), into p from n.
  uint32 add_hexagon( vec3 *p, uint32 n, fp64 y, fp64 r, fp64 cx, fp64 cz ) {
    for( uint32 i = 0; i < 6; ++i ) {
      const fp64 a = 6.283185307179586 * fp64( i ) / 6;
      p[n++]       = vec3( cx + r * std::cos( a ), y, cz + r * std::sin( a ) );
    }
    return n;
  }

  // The corners of a polytope set; returns how many were made (the set's count when right).
  uint32 polytope_points( const point_set &s, vec3 *p ) {
    const fp64 phi = 0.5 * ( 1 + std::sqrt( 5.0 ) );
    uint32     n   = 0;
    rng_state      = 0x9E3779B97F4A7C15ull + s.count * 31 + uint64( s.kind );
    switch( s.kind ) {
      case kind_cuboid: {
        for( uint32 i = 0; i < 8; ++i ) {
          p[n++] = vec3( i & 1 ? 1 : -1, i & 2 ? 0.5 : -0.5, i & 4 ? 0.25 : -0.25 );
        }
      } break;
      case kind_icosahedron: {
        n = add_signed( p, n, 0, 1, phi, false );
      } break;
      case kind_cuboctahedron: {
        n = add_signed( p, n, 1, 1, 0, true );
      } break;
      case kind_dodecahedron: {
        n = add_signed( p, n, 1, 1, 1, false );
        n = add_signed( p, n, 0, 1 / phi, phi, false );
      } break;
      case kind_truncated_octahedron: {
        n = add_signed( p, n, 0, 1, 2, true );
      } break;
      case kind_truncated_cube: {
        n = add_signed( p, n, std::sqrt( 2.0 ) - 1, 1, 1, true );
      } break;
      case kind_rhombicuboctahedron: {
        n = add_signed( p, n, 1, 1, 1 + std::sqrt( 2.0 ), true );
      } break;
      case kind_icosidodecahedron: {
        n = add_signed( p, n, 0, 0, phi, false );
        n = add_signed( p, n, 0.5, 0.5 * phi, 0.5 * phi * phi, false );
      } break;
      case kind_prism_n:
      case kind_antiprism_n: {
        const uint32 m = s.count / 2;
        for( uint32 i = 0; i < s.count; ++i ) {
          const bool top = i >= m;
          const fp64 t =
            fp64( i % m ) + ( top && s.kind == kind_antiprism_n ? 0.5 : 0 ) + ( m == 4 ? 0.5 : 0 );
          const fp64 a = 6.283185307179586 * t / fp64( m );
          p[n++]       = vec3( std::cos( a ), top ? 0.5 : -0.5, std::sin( a ) );
        }
      } break;
      case kind_wedge: {
        for( uint32 i = 0; i < 6; ++i ) {
          const fp64 y    = i < 3 ? -0.5 : 0.5;
          const vec3 t[3] = { vec3( -1, 0, -0.6 ), vec3( 1, 0, -0.6 ), vec3( 0, 0, 0.8 ) };
          p[n++]          = t[i % 3] + vec3( 0.3 * y, y, 0 );
        }
      } break;
      case kind_jittered_octahedron: {
        n = add_signed( p, n, 1, 0, 0, false );
        for( uint32 i = 0; i < n; ++i ) {
          p[i] = jittered( p[i], 0.15 );
        }
      } break;
      case kind_parallelepiped:
      case kind_irregular_hexahedron:
      case kind_rotated_box:
      case kind_cut_box: {
        const vec3 h = s.kind == kind_irregular_hexahedron ? vec3( 1, 1, 1 ) :
                       s.kind == kind_parallelepiped       ? vec3( 1, 0.5, 0.5 ) :
                                                             vec3( 1, 0.5, 0.25 );
        for( uint32 i = 0; i < 8; ++i ) {
          const vec3 c( i & 1 ? h.x : -h.x, i & 2 ? h.y : -h.y, i & 4 ? h.z : -h.z );
          if( s.kind == kind_parallelepiped ) {
            p[n++] =
              vec3( c.x + 0.5 * c.y + 0.2 * c.z, 0.1 * c.x + c.y + 0.3 * c.z, 0.4 * c.y + c.z );
          } else if( s.kind == kind_irregular_hexahedron ) {
            p[n++] = jittered( c, 0.2 );
          } else if( s.kind == kind_rotated_box ) {
            p[n++] = turned( c );
          } else if( i == 7 ) {
            // the corner ( 1, 0.5, 0.25 ) cut off: three points on its edges instead
            p[n++] = c - vec3( 0.4, 0, 0 );
            p[n++] = c - vec3( 0, 0.2, 0 );
            p[n++] = c - vec3( 0, 0, 0.1 );
          } else {
            p[n++] = c;
          }
        }
      } break;
      case kind_tapered_box: {
        for( uint32 i = 0; i < 8; ++i ) {
          const bool top = ( i & 4 ) != 0;
          const fp64 hx = top ? 0.6 : 1, hz = top ? 0.3 : 0.5;
          p[n++] = vec3(
            ( i & 1 ? hx : -hx ) + ( top ? 0.2 : 0 ), top ? 0.4 : -0.4,
            ( i & 2 ? hz : -hz ) + ( top ? 0.1 : 0 )
          );
        }
      } break;
      case kind_tapered_hex_prism: {
        n = add_hexagon( p, n, -0.5, 1, 0, 0 );
        n = add_hexagon( p, n, 0.5, 0.6, 0.2, 0 );
      } break;
      case kind_sheared_hex_prism: {
        n = add_hexagon( p, n, -0.5, 1, 0, 0 );
        n = add_hexagon( p, n, 0.5, 1, 0.4, 0.25 );
      } break;
      case kind_jittered_icosahedron: {
        n = add_signed( p, n, 0, 1, phi, false );
        for( uint32 i = 0; i < n; ++i ) {
          p[i] = jittered( p[i], 0.15 );
        }
      } break;
      case kind_jittered_dodecahedron:
      case kind_rotated_dodecahedron: {
        n = add_signed( p, n, 1, 1, 1, false );
        n = add_signed( p, n, 0, 1 / phi, phi, false );
        for( uint32 i = 0; i < n; ++i ) {
          p[i] = s.kind == kind_rotated_dodecahedron ? turned( p[i] ) : jittered( p[i], 0.1 );
        }
      } break;
      default: {
      } break;
    }
    return n;
  }

  void make_points( const point_set &s, vec3 *p ) {
    if( s.kind >= kind_cuboid ) {
      const uint32 n = polytope_points( s, p );
      if( n != s.count ) {
        std::fprintf( stderr, "%s: made %u points, not %u\n", s.name, n, s.count );
      }
      return;
    }
    rng_state = 0x9E3779B97F4A7C15ull + s.count * 31 + uint64( s.kind );
    for( uint32 i = 0; i < s.count; ++i ) {
      switch( s.kind ) {
        case kind_sphere: {
          const vec3 q = in_ball();
          p[i]         = q / len( q );
        } break;
        case kind_ellipsoid: {
          const vec3 q = in_ball() / 1.0;
          const vec3 u = q / len( q );
          p[i]         = vec3( u.x, 0.5 * u.y, 0.25 * u.z );
        } break;
        case kind_ball: {
          p[i] = in_ball();
        } break;
        case kind_box: {
          vec3 q( uniform(), 0.5 * uniform(), 0.25 * uniform() );
          if( i < 8 ) {
            q = vec3( i & 1 ? 1 : -1, i & 2 ? 0.5 : -0.5, i & 4 ? 0.25 : -0.25 );
          } else {
            switch( i % 6 ) {
              case 0: {
                q.x = 1;
              } break;
              case 1: {
                q.x = -1;
              } break;
              case 2: {
                q.y = 0.5;
              } break;
              case 3: {
                q.y = -0.5;
              } break;
              case 4: {
                q.z = 0.25;
              } break;
              default: {
                q.z = -0.25;
              } break;
            }
            q = q + vec3( uniform(), uniform(), uniform() ) * 1e-4;
          }
          p[i] = q;
        } break;
        case kind_prism: {
          const fp64 a = 6.283185307179586 * fp64( i % 32 ) / 32;
          p[i]         = vec3( std::cos( a ), ( i / 32 ) % 2 ? 0.5 : -0.5, std::sin( a ) );
        } break;
        case kind_lattice: {
          const uint32 k = i % 512;
          p[i]           = vec3( fp64( k % 8 ), fp64( ( k / 8 ) % 8 ), fp64( k / 64 ) ) / 7.0 -
                           vec3( 0.5, 0.5, 0.5 );
        } break;
        case kind_duplicates: {
          if( i % 2 == 1 ) {
            p[i] = p[i - 1] + vec3( 1e-10, 0, 0 );
          } else {
            const vec3 q = in_ball();
            p[i]         = q / len( q );
          }
        } break;
        case kind_flat: {
          vec3 q = in_ball();
          q.y    = 0;
          p[i]   = q;
        } break;
        case kind_line: {
          const fp64 t = uniform();
          p[i]         = vec3( t, 2 * t, -t );
        } break;
        case kind_slab: {
          vec3 q = in_ball();
          q.y *= 2e-3;
          p[i] = q;
        } break;
        default: {
        } break;
      }
    }
  }

  fp64 half_diagonal( const vec3 *p, uint32 n ) {
    vec3 lo = p[0], hi = p[0];
    for( uint32 i = 1; i < n; ++i ) {
      lo = vec3( std::fmin( lo.x, p[i].x ), std::fmin( lo.y, p[i].y ), std::fmin( lo.z, p[i].z ) );
      hi = vec3( std::fmax( hi.x, p[i].x ), std::fmax( hi.y, p[i].y ), std::fmax( hi.z, p[i].z ) );
    }
    return 0.5 * len( hi - lo );
  }

  // ---- Layouts and option sets -------------------------------------------------------------

  enum layout_kind { layout_full, layout_lean, layout_polygons };

  struct layout {
    const char *name;
    layout_kind kind;
  };

  const layout layouts[] =
    { { "full", layout_full }, { "lean", layout_lean }, { "polygons", layout_polygons } };

  enum family_kind {
    family_quickhull = 0, // quickhull_options, the set's options
    family_grid      = 1, // grid_hull_options at its default resolution
    family_sample    = 2, // support_sample_options with the set's steps, the set's options
  };

  struct option_set {
    const char       *name;
    quickhull_options options;
    family_kind       family; // which builder family, and so which options type
    uint32            steps;  // support sampling's
  };

  constexpr int option_count = 13;
  option_set    option_sets[option_count];

  void make_option_sets() {
    for( int k = 0; k < option_count; ++k ) {
      option_sets[k].options = quickhull_options();
      option_sets[k].family  = family_quickhull;
      option_sets[k].steps   = 0;
    }
    option_sets[0].name                  = "default";
    option_sets[1].name                  = "tol 0";
    option_sets[1].options.tolerance     = 0;
    option_sets[2].name                  = "tol 1e-2";
    option_sets[2].options.tolerance     = 1e-2;
    option_sets[3].name                  = "no filter";
    option_sets[3].options.filter_points = ~std::size_t( 0 );
    option_sets[4].name                  = "no broad";
    option_sets[4].options.broad_points  = ~std::size_t( 0 );
    option_sets[5].name                  = "v32";
    option_sets[5].options.vertex_limit  = 32;
    option_sets[6].name                  = "v128";
    option_sets[6].options.vertex_limit  = 128;
    option_sets[7].name                  = "coplanar";
    option_sets[7].options.coplanar_list = true;
    option_sets[8].name                  = "merge 3";
    option_sets[8].options.merge_angle   = 3 * 3.141592653589793 / 180;
    option_sets[9].name                  = "crop 32";
    option_sets[9].options.vertex_limit  = 32;
    option_sets[9].options.cover         = hull_cover_crop;
    option_sets[10].name                 = "grid";
    option_sets[10].family               = family_grid;
    option_sets[11].name                 = "sample 98";
    option_sets[11].family               = family_sample;
    option_sets[11].steps                = 2;
    option_sets[12].name                 = "sample 386";
    option_sets[12].family               = family_sample;
    option_sets[12].steps                = 4;
  }

  // ---- Building ------------------------------------------------------------------------------

  hull_build_report build(
    layout_kind l, const vec3 *p, uint32 n, const option_set &set, bool measure, mem::arena_ref out,
    mem::arena_ref scratch
  ) {
    if( set.family == family_sample ) {
      support_sample_options sample;
      sample.steps         = set.steps;
      sample.quickhull     = set.options;
      sample.measure_error = measure;
      switch( l ) {
        case layout_full: {
          return make_convex_hull_reported( p, n, out, scratch, sample ).report;
        } break;
        case layout_polygons: {
          return make_polygon_hull_reported( p, n, out, scratch, sample ).report;
        } break;
        default: {
          return make_hull_data_reported( p, n, out, scratch, sample ).report;
        } break;
      }
    }
    if( set.family == family_grid ) {
      grid_hull_options grid;
      grid.measure_error = measure;
      switch( l ) {
        case layout_full: {
          return make_convex_hull_reported( p, n, out, scratch, grid ).report;
        } break;
        case layout_polygons: {
          return make_polygon_hull_reported( p, n, out, scratch, grid ).report;
        } break;
        default: {
          return make_hull_data_reported( p, n, out, scratch, grid ).report;
        } break;
      }
    }
    quickhull_options qh = set.options;
    qh.measure_error     = measure;
    if( l == layout_full ) {
      return make_convex_hull_reported( p, n, out, scratch, qh ).report;
    }
    if( l == layout_polygons ) {
      return make_polygon_hull_reported( p, n, out, scratch, qh ).report;
    }
    return make_hull_data_reported( p, n, out, scratch, qh ).report;
  }

  struct build_cell {
    fp64              ns_per_point;
    fp64              out_per_point;
    fp64              scratch_per_point;
    hull_build_report report;
    fp64              report_seconds; // the section timing: the report pass, with the error
    fp64              timed_seconds;  // and the timed builds
  };

  build_cell measure_build(
    layout_kind l, const vec3 *p, uint32 n, const option_set &set, int repeats
  ) {
    build_cell  c;
    const int64 start = os::ticks();
    {
      // Memory and the report, in fresh arenas, with the error measured.
      mem::growing_arena out( 1 << 16, 1 << 16, 1 << 28 );
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 28 );
      const std::size_t  before = out.pos();
      c.report                  = build( l, p, n, set, true, out, scratch );
      c.out_per_point           = fp64( out.pos() - before ) / n;
      // the error pass pushes and gives back, so the scratch peak is the build's or the pass's
      c.scratch_per_point = fp64( scratch.high_water() ) / n;
    }
    c.report_seconds         = ns_since( start ) * 1e-9;
    const int64        timed = os::ticks();
    mem::growing_arena out( 1 << 20, 1 << 20, 1 << 28 );
    mem::growing_arena scratch( 1 << 20, 1 << 20, 1 << 28 );
    // A sample is a batch of builds, 50,000 points' worth, so that it spans many clock ticks.
    const int batch = int( 50000 / n ) + 1;
    fp64      best  = 1e300;
    for( int r = 0; r < repeats; ++r ) {
      const int64 t0 = os::ticks();
      for( int b = 0; b < batch; ++b ) {
        out.reset();
        scratch.reset();
        keep_value( build( l, p, n, set, false, out, scratch ).vertex_count );
      }
      const fp64 ns = ns_since( t0 ) / batch;
      best          = ns < best ? ns : best;
    }
    c.ns_per_point  = best / n;
    c.timed_seconds = ns_since( timed ) * 1e-9;
    return c;
  }

  // ---- Support ----------------------------------------------------------------------------

  constexpr uint32 direction_count = 4096;
  vec3             directions[direction_count];

  struct support_cell {
    fp64 scan_ns;
    fp64 climb_ns;
    fp64 agree; // share of climbs equal to the scan, by dot product
  };

  NOINL uint32 kit_scan_all( const hull_data &h ) {
    uint32 s = 0;
    for( uint32 i = 0; i < direction_count; ++i ) {
      s += geometric::helpers::hull_scan( h, directions[i] );
    }
    return s;
  }

  NOINL uint32 kit_climb_all( const hull_data &h ) {
    uint32 s = 0;
    for( uint32 i = 0; i < direction_count; ++i ) {
      const vec3 &d = directions[i];
      s +=
        geometric::helpers::hull_climb( h, h.starts[geometric::helpers::hull_start_cell( d )], d );
    }
    return s;
  }

  support_cell measure_support( const hull_data &h, int repeats ) {
    support_cell c  = { 0, 0, 0 };
    uint32       ok = 0;
    for( uint32 i = 0; i < direction_count; ++i ) {
      const vec3  &d = directions[i];
      const uint32 a = geometric::helpers::hull_scan( h, d );
      const uint32 b =
        geometric::helpers::hull_climb( h, h.starts[geometric::helpers::hull_start_cell( d )], d );
      ok +=
        geometric::helpers::hull_dot( h, a, d ) == geometric::helpers::hull_dot( h, b, d ) ? 1 : 0;
    }
    c.agree   = fp64( ok ) / direction_count;
    fp64 scan = 1e300, climb = 1e300;
    for( int r = 0; r < repeats; ++r ) {
      int64 t0 = os::ticks();
      keep_value( kit_scan_all( h ) );
      fp64 ns = ns_since( t0 );
      scan    = ns < scan ? ns : scan;
      t0      = os::ticks();
      keep_value( kit_climb_all( h ) );
      ns    = ns_since( t0 );
      climb = ns < climb ? ns : climb;
    }
    c.scan_ns  = scan / direction_count;
    c.climb_ns = climb / direction_count;
    return c;
  }

  // ---- Manifolds against the other shapes --------------------------------------------------

  quat axis_angle( const vec3 &axis, fp64 angle ) {
    return quat( axis / len( axis ) * std::sin( angle / 2 ), std::cos( angle / 2 ) );
  }

  constexpr int other_count              = 10;
  const char   *other_names[other_count] = { "sphere",    "capsule", "box",       "rounded box",
                                             "cylinder",  "frustum", "ellipsoid", "disc",
                                             "rectangle", "hull" };

  shape make_other( int k, const vec3 &at, const quat &r, const hull_data *other_hull ) {
    switch( k ) {
      case 0: {
        return make_sphere( at, 0.6 );
      } break;
      case 1: {
        return make_segment( at, r, 0.5, 0.3 );
      } break;
      case 2: {
        return make_box( at, r, vec3( 0.8, 0.4, 0.6 ) );
      } break;
      case 3: {
        return make_box( at, r, vec3( 0.7, 0.3, 0.5 ), 0.1 );
      } break;
      case 4: {
        return make_cylinder( at, r, 0.4, 0.6 );
      } break;
      case 5: {
        return make_frustum( at, r, 0.8, 0.7, 0.4 );
      } break;
      case 6: {
        return make_ellipsoid( at, r, vec3( 0.8, 0.4, 0.6 ) );
      } break;
      case 7: {
        return make_disc( at, r, 0.8, 0.02 );
      } break;
      case 8: {
        return make_rectangle( at, r, 0.8, 0.6, 0.02 );
      } break;
      default: {
        return make_hull( at, r, other_hull );
      } break;
    }
  }

  enum pose_kind { pose_resting, pose_tilted, pose_sliding };
  const char *pose_names[3] = { "resting", "tilted", "sliding" };

  struct manifold_cell {
    fp64 ns;
    fp64 points; // mean count
  };

  // The hull above the other shape, 1 mm into it: started 0.5 above the other's top, then moved
  // along the contact normal by the gap gjk_epa_contact() gives plus 1 mm. Tilted turns the hull
  // 5 degrees about x; sliding moves it along x over 64 frames, 4 mm a frame, each placed so.
  // Each pose is timed over `calls` calls, so that a sample spans many clock ticks.
  shape place(
    const shape_core &h, const shape &below, const quat &r, fp64 x, fp64 top, mem::arena_ref scratch
  ) {
    const shape       a  = shape{ vec3( x, 0, 0 ), r, h };
    const fp64        lo = dot( support( a, vec3( 0, -1, 0 ) ), vec3( 0, 1, 0 ) );
    const vec3        at( x, top - lo + 0.5, 0 );
    const contact_res c = gjk_epa_contact( shape{ at, r, h }, below, scratch );
    return shape{ at - c.normal * ( c.distance + 0.001 ), r, h };
  }

  // h: the hull's core, of any hull layout.
  manifold_cell measure_manifold(
    const shape_core &h, int other, pose_kind pose, const hull_data *other_hull, int repeats
  ) {
    mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 24 );
    const quat         flat  = quat( 0, 0, 0, 1 );
    const quat         ot    = axis_angle( vec3( 0.3, 0, 1 ), 0.2 ); // the other, turned a little
    const shape        below = make_other( other, vec3( 0, 0, 0 ), ot, other_hull );
    const fp64         top   = dot( support( below, vec3( 0, 1, 0 ) ), vec3( 0, 1, 0 ) );
    const quat         r = pose == pose_tilted ? axis_angle( vec3( 1, 0, 0 ), 0.0872664626 ) : flat;
    const int          frames = pose == pose_sliding ? 64 : 1;
    const int          calls  = 256 / frames;
    shape             *poses  = scratch.push_array<shape>( frames );
    for( int f = 0; f < frames; ++f ) {
      const fp64 x = pose == pose_sliding ? 0.004 * ( f - 32 ) : 0;
      poses[f]     = place( h, below, r, x, top, scratch );
    }
    const std::size_t mark   = scratch.pos();
    uint32            points = 0;
    for( int f = 0; f < frames; ++f ) {
      points += manifold( poses[f], below, scratch ).count;
      scratch.pop( scratch.pos() - mark );
    }
    fp64 best = 1e300;
    for( int rep = 0; rep < repeats; ++rep ) {
      const int64 t0 = os::ticks();
      for( int f = 0; f < frames; ++f ) {
        for( int c = 0; c < calls; ++c ) {
          keep_value( manifold( poses[f], below, scratch ).count );
          scratch.pop( scratch.pos() - mark );
        }
      }
      const fp64 ns = ns_since( t0 );
      best          = ns < best ? ns : best;
    }
    return manifold_cell{ best / ( frames * calls ), fp64( points ) / frames };
  }

  // ---- Printing ----------------------------------------------------------------------------

  void print_header( const char *first ) {
    std::printf( "| %-16s", first );
    for( int k = 0; k < option_count; ++k ) {
      std::printf( " | %9s", option_sets[k].name );
    }
    std::printf( " |\n|---" );
    for( int k = 0; k < option_count; ++k ) {
      std::printf( "|---" );
    }
    std::printf( "|\n" );
  }

} // namespace

int main( int argc, char **argv ) {
  bool smoke = false, manifold_only = false, polytopes = false;
  for( int a = 1; a < argc; ++a ) {
    smoke         = smoke || std::strcmp( argv[a], "small" ) == 0;
    manifold_only = manifold_only || std::strcmp( argv[a], "manifold" ) == 0;
    polytopes     = polytopes || std::strcmp( argv[a], "polytopes" ) == 0;
  }
  const point_set *sets  = polytopes ? polytope_sets : smoke ? smoke_sets : all_sets;
  const int        nsets = polytopes ? int( sizeof( polytope_sets ) / sizeof( polytope_sets[0] ) ) :
                           smoke     ? int( sizeof( smoke_sets ) / sizeof( smoke_sets[0] ) ) :
                                       int( sizeof( all_sets ) / sizeof( all_sets[0] ) );
  const int        repeats = smoke ? 3 : 15;
  make_option_sets();
  for( uint32 i = 0; i < direction_count; ++i ) {
    directions[i] = in_ball();
  }

  mem::growing_arena points_arena( 1 << 20, 1 << 20, 1 << 26 );
  vec3             **points = points_arena.push_array<vec3 *>( nsets );
  for( int s = 0; s < nsets; ++s ) {
    points[s] = points_arena.push_array<vec3>( sets[s].count );
    make_points( sets[s], points[s] );
  }

  if( !manifold_only ) {
    // Every build once, kept for the tables.
    const int   nlayouts = int( sizeof( layouts ) / sizeof( layouts[0] ) );
    build_cell *cells =
      points_arena.push_array<build_cell>( std::size_t( nsets ) * nlayouts * option_count );
    for( int s = 0; s < nsets; ++s ) {
      for( int l = 0; l < nlayouts; ++l ) {
        for( int k = 0; k < option_count; ++k ) {
          cells[( s * nlayouts + l ) * option_count + k] =
            measure_build( layouts[l].kind, points[s], sets[s].count, option_sets[k], repeats );
        }
      }
    }

    for( int l = 0; l < nlayouts; ++l ) {
      std::printf(
        "\n### Build, %s hull\n\nns per input point, the fastest of %d batches of builds in "
        "warm arenas, lower is better.\n\n",
        layouts[l].name, repeats
      );
      print_header( "points" );
      for( int s = 0; s < nsets; ++s ) {
        std::printf( "| %-16s", sets[s].name );
        for( int k = 0; k < option_count; ++k ) {
          std::printf( " | %9.1f", cells[( s * nlayouts + l ) * option_count + k].ns_per_point );
        }
        std::printf( " |\n" );
      }
    }
    for( int l = 0; l < nlayouts; ++l ) {
      std::printf(
        "\n### Memory, %s hull\n\nout / scratch bytes per input point (the hull kept, "
        "and a fresh scratch arena's high-water mark with the error pass), lower is "
        "better.\n\n",
        layouts[l].name
      );
      print_header( "points" );
      for( int s = 0; s < nsets; ++s ) {
        std::printf( "| %-16s", sets[s].name );
        for( int k = 0; k < option_count; ++k ) {
          const build_cell &c = cells[( s * nlayouts + l ) * option_count + k];
          std::printf( " | %4.0f / %4.0f", c.out_per_point, c.scratch_per_point );
        }
        std::printf( " |\n" );
      }
    }
    for( int l = 0; l < nlayouts; ++l ) {
      std::printf(
        "\n### Counts, %s hull\n\nvertices / faces of the hull (a star: the count "
        "budget ended the build); fewer is cheaper at equal error.\n\n",
        layouts[l].name
      );
      print_header( "points" );
      for( int s = 0; s < nsets; ++s ) {
        std::printf( "| %-16s", sets[s].name );
        for( int k = 0; k < option_count; ++k ) {
          const hull_build_report &r = cells[( s * nlayouts + l ) * option_count + k].report;
          std::printf(
            " | %4u / %4u%s", r.vertex_count, r.face_count, r.budget_reached ? "*" : ""
          );
        }
        std::printf( " |\n" );
      }
    }
    for( int l = 0; l < nlayouts; ++l ) {
      std::printf(
        "\n### Error, %s hull\n\nthe largest distance of an input point outside the "
        "hull, over half the points' bounding box diagonal; lower is closer to the "
        "input, 0 exact.\n\n",
        layouts[l].name
      );
      print_header( "points" );
      for( int s = 0; s < nsets; ++s ) {
        const fp64 hd = half_diagonal( points[s], sets[s].count );
        std::printf( "| %-16s", sets[s].name );
        for( int k = 0; k < option_count; ++k ) {
          const hull_build_report &r = cells[( s * nlayouts + l ) * option_count + k].report;
          std::printf( " | %9.2g", r.error / hd );
        }
        std::printf( " |\n" );
      }
    }
    for( int l = 0; l < nlayouts; ++l ) {
      std::printf(
        "\n### Overshoot, %s hull\n\nthe largest distance of the hull outside the input, "
        "over half the points' bounding box diagonal; lower is closer to the input, 0 for "
        "hulls whose vertices are input points (all but the covering budgets).\n\n",
        layouts[l].name
      );
      print_header( "points" );
      for( int s = 0; s < nsets; ++s ) {
        const fp64 hd = half_diagonal( points[s], sets[s].count );
        std::printf( "| %-16s", sets[s].name );
        for( int k = 0; k < option_count; ++k ) {
          const hull_build_report &r = cells[( s * nlayouts + l ) * option_count + k].report;
          std::printf( " | %9.2g", r.overshoot < 0 ? r.overshoot : r.overshoot / hd );
        }
        std::printf( " |\n" );
      }
    }

    // The builds' time, to stderr: each option set's report pass and timed builds.
    {
      fp64 report = 0, timed = 0;
      for( int k = 0; k < option_count; ++k ) {
        fp64 r = 0, t = 0;
        for( int c = 0; c < nsets * nlayouts; ++c ) {
          r += cells[c * option_count + k].report_seconds;
          t += cells[c * option_count + k].timed_seconds;
        }
        std::fprintf(
          stderr, "time: builds, %-10s %7.1f s (report and error %6.1f s, timed %6.1f s)\n",
          option_sets[k].name, r + t, r, t
        );
        report += r;
        timed += t;
      }
      std::fprintf(
        stderr, "time: builds, all        %7.1f s (report and error %6.1f s, timed %6.1f s)\n",
        report + timed, report, timed
      );
    }
    if( polytopes ) {
      return 0; // the builds' tables only
    }
    const int64 support_start = os::ticks();

    // Support on the lean solids: the defaults and the budgets.
    std::printf(
      "\n### Support, lean hulls\n\nns per call over %u random directions: the scan / the "
      "lean hull's climb from the start table, lower is better; then the share of climbs that "
      "agree with the scan (1 is right). Solids only.\n\n",
      direction_count
    );
    const int support_sets[3] = { 0, 5, 6 };
    std::printf( "| %-16s", "points" );
    for( int k : support_sets ) {
      std::printf(
        " | %s vertices | %s scan / climb ns | agree", option_sets[k].name, option_sets[k].name
      );
    }
    std::printf( " |\n|---|---|---|---|---|---|---|---|---|---|\n" );
    for( int s = 0; s < nsets; ++s ) {
      mem::growing_arena out( 1 << 16, 1 << 16, 1 << 28 );
      mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 28 );
      bool               solid = true;
      for( int k : support_sets ) {
        solid =
          solid && make_hull_data( points[s], sets[s].count, out, scratch, option_sets[k].options )
                       .hull->dimension == 3;
      }
      if( !solid ) {
        continue;
      }
      std::printf( "| %-16s", sets[s].name );
      for( int k : support_sets ) {
        const hull_data *h =
          make_hull_data( points[s], sets[s].count, out, scratch, option_sets[k].options ).hull;
        const support_cell c = measure_support( *h, repeats );
        std::printf(
          " | %u | %.1f / %.1f | %.4f", h->vertex_count, c.scan_ns, c.climb_ns, c.agree
        );
      }
      std::printf( " |\n" );
    }

    std::fprintf( stderr, "time: support             %7.1f s\n", ns_since( support_start ) * 1e-9 );
  }
  const int64 manifold_start = os::ticks();

  // Manifolds: the default lean hull of a few shape kinds against every other shape.
  const char *hull_names[3] = { "sphere 500", "box 1000", "prism 64" };
  for( const char *hn : hull_names ) {
    int s = -1;
    for( int k = 0; k < nsets; ++k ) {
      s = std::strcmp( sets[k].name, hn ) == 0 ? k : s;
    }
    if( s < 0 ) {
      continue;
    }
    mem::growing_arena out( 1 << 16, 1 << 16, 1 << 28 );
    mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 28 );
    const quat         id = quat( 0, 0, 0, 1 );
    const shape_core   lean =
      make_hull(
        vec3( 0, 0, 0 ), id, make_hull_data( points[s], sets[s].count, out, scratch ).hull
      )
        .core;
    const shape_core poly =
      make_hull(
        vec3( 0, 0, 0 ), id, make_polygon_hull( points[s], sets[s].count, out, scratch ).hull
      )
        .core;
    const hull_data *other    = make_hull_data( points[0], sets[0].count, out, scratch ).hull;
    const char      *poses[3] = { "resting", "tilted 5 degrees", "sliding" };
    const shape_core cores[2] = { lean, poly };
    for( int p = 0; p < 3; ++p ) {
      std::printf(
        "\n### Manifold, hull of %s, %s\n\nns per manifold() / mean points for each layout, "
        "the hull 1 mm into the other shape (turned 11 degrees) from above; sliding is 4 mm a "
        "frame over 64 frames; lower ns is better. The other hull is %s's (lean).\n\n",
        hn, poses[p], sets[0].name
      );
      std::printf( "| other | lean | polygons |\n|---|---|---|\n" );
      for( int o = 0; o < other_count; ++o ) {
        std::printf( "| %-11s", other_names[o] );
        for( int c = 0; c < 2; ++c ) {
          const manifold_cell m =
            measure_manifold( cores[c], o, pose_kind( p ), other, smoke ? 3 : 9 );
          std::printf( " | %6.0f / %.2f", m.ns, m.points );
        }
        std::printf( " |\n" );
      }
    }
  }
  std::fprintf( stderr, "time: manifolds           %7.1f s\n", ns_since( manifold_start ) * 1e-9 );
  return 0;
}
