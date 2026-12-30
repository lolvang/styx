// The cap manifold (the library's cap_manifold, src/geometric/manifold.h) against the face
// manifold (manifold()).
//
// The face manifold takes one feature per shape from the contact normal (a face, an edge or a
// point) and clips one against the other. The cap manifold takes each core's cap instead: its
// part in a slab under its support plane, as deep as the margin less the cores' distance, which
// holds every point where the surfaces are within the margin. The two caps' outlines are
// intersected on the contact plane and clipped where the gap exceeds the margin; the region's
// corners, the caps' own points in it and the crossings of the caps' edges are the candidates,
// reduced to four. Round cores (points, ellipsoids) have no cap and get the face manifold.
//
// Scenes, on the hull kinds of explorations/manifold_face plus a box whose corners are noisy
// too:
//
//   resting   a hull on a ground box, one face down, tilted 0 to 8 degrees, 1 mm deep, margin
//             1 cm: area against the true contact and whether the points hold the hull up.
//   stable    a hull resting on the ground wobbles and turns slowly over 200 frames: how far
//             the points jump between frames against how far the hull moves, and how often
//             the count changes.
//   pairs     two random hulls 2 mm into each other: area on the contact plane against the
//             library's, points whose exact gap is beyond the margin, the depth error against
//             the exact gap, and whether swapping the shapes gives the same points.
//   cost      ns per manifold on resting poses.
//
// All storage is arenas. Arguments (python build.py explore manifold-cap ...): "small" for a quick
// smoke run; "profile" for the caps' sizes per call; "debug" traces one tilted scanned box;
// "pairs" traces the first pair whose cap area is under half the face manifold's; "warm" runs
// the stable scene with the frame before's points given to the reduction; "cores cost" for the
// other cores' cost table alone, "cores pmc [kind]" for a sampling profiler; "cores" (then
// "small" for a quick run) runs the other core types: capsules, plates, discs, ellipses,
// cylinders, frustums, cones and polygon hulls, with spheres and ellipsoids, which have no cap.
// "matrix" (then "small" for a quick run) runs every option set of the two manifolds on every
// row and scene, one table per measure, with a summary (plan 8b section 6); "matrix separate"
// (then "small") the warm query's cost on the frame a pair comes apart, and on a hovering pair.
// "noprune" (also after another argument) clips by every pair of planes, without first dropping
// the planes that can't cut.
#include <cmath>
#include <cstdio>
#include <cstring>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;

namespace {
  namespace gh = styx::geometric::helpers;

  quat turn( const vec3 &axis, fp64 angle ) {
    return quat( axis / len( axis ) * std::sin( angle / 2 ), std::cos( angle / 2 ) );
  }

  vec3 in_ball( xor_shift::Rng32 &rng ) {
    for( ;; ) {
      const vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
      if( dot( p, p ) <= 1 && dot( p, p ) > 1e-6 ) {
        return p;
      }
    }
  }

  vec3 random_unit( xor_shift::Rng32 &rng ) { return norm( in_ball( rng ) ); }

  quat random_rotation( xor_shift::Rng32 &rng ) {
    return norm(
      quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) )
    );
  }

  vec3 hp( const hull_data &h, uint32 v ) { return vec3( h.x[v], h.y[v], h.z[v] ); }

  // ---- The library's cap manifold, with the scenes' settings ----

  typedef gh::cap_frame frame;
  frame  make_frame( const vec3 &o, const vec3 &n ) { return gh::make_frame( o, n ); }
  uint32 hull2( const fp64 *u, const fp64 *v, uint32 n, fp64 *hu, fp64 *hv, uint32 *hi ) {
    static mem::growing_arena scratch( 1 << 20, 1 << 20, 1 << 28 );
    const usize               mark = scratch.pos();
    gh::hull_2d_item         *work = scratch.push_array<gh::hull_2d_item>( 3 * usize( n ) );
    const uint32              h    = gh::hull_2d( u, v, n, hu, hv, hi, work );
    scratch.pop( scratch.pos() - mark );
    return h;
  }
  fp64 area2( const fp64 *u, const fp64 *v, uint32 n ) { return gh::area_2d( u, v, n ); }
  bool inside2( const fp64 *u, const fp64 *v, uint32 n, fp64 x, fp64 y, fp64 in ) {
    return gh::inside_2d( u, v, n, x, y, in );
  }

  vec3 to_local( const shape &s, const vec3 &p ) {
    return rotate( p - s.position, conj( s.rotation ) );
  }

  // The settings the scenes change, and the counts the library adds to; warm holds the frame
  // before's points where a scene gives them (count 0: none).
  // The scenes before the matrix ran without the pose shortcut and the warm query, and still do.
  // Every scene measures the cap itself: no hull gives a face for it. Its README was measured
  // with 4 points and the touch_tilt of then, which stay so its numbers can be compared.
  cap_manifold_options no_shortcut() {
    cap_manifold_options o;
    o.still_move  = 0;
    o.warm_query  = false;
    o.rough_limit = 0;
    o.point_limit = 4;
    o.touch_tilt  = 0.005;
    return o;
  }
  cap_manifold_options cap_options = no_shortcut();
  cap_manifold_counts  cap_counts;
  manifold_history     warm;

  manifold_res cap_run( const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin ) {
    cap_options.counts = &cap_counts;
    return convex_cap_manifold( a, b, scratch, margin, vec3( 0, 0, 0 ), warm, cap_options );
  }

  // ---- Exact gaps, for the checks ----

  // The height along f.n of s's surface over ( u, v ) of the contact plane: its lower surface
  // (facing -n) when low, else its upper; from every face of a hull or box (no radius).
  fp64 surface( const shape &s, const frame &f, fp64 u, fp64 v, bool low ) {
    fp64 z = low ? -1e300 : 1e300;
    if( s.core.type == shape_box ) {
      const shape_params &p = s.core.params;
      const vec3          hx( p.box.half_x, p.box.half_y, p.box.half_z );
      const vec3          axes[6] = { vec3( 1, 0, 0 ),  vec3( -1, 0, 0 ), vec3( 0, 1, 0 ),
                                      vec3( 0, -1, 0 ), vec3( 0, 0, 1 ),  vec3( 0, 0, -1 ) };
      for( uint32 k = 0; k < 6; ++k ) {
        const vec3 m  = rotate( axes[k], s.rotation );
        const fp64 mn = dot( m, f.n );
        if( low ? mn < -1e-12 : mn > 1e-12 ) {
          const vec3          on = vec3( axes[k].x * hx.x, axes[k].y * hx.y, axes[k].z * hx.z );
          const gh::cap_plane c  = gh::height_plane( f, m, s.position + rotate( on, s.rotation ) );
          const fp64          h  = c.zu * u + c.zv * v + c.z0;
          z                      = low ? ( h > z ? h : z ) : ( h < z ? h : z );
        }
      }
      return z;
    }
    const hull_data &h = *s.core.params.hull.data;
    for( uint32 k = 0; k < h.face_count; ++k ) {
      const vec3 m  = rotate( h.normals[k], s.rotation );
      const fp64 mn = dot( m, f.n );
      if( low ? mn < -1e-12 : mn > 1e-12 ) {
        const vec3          on = hp( h, h.face_edges[2 * k] );
        const gh::cap_plane c  = gh::height_plane( f, m, s.position + rotate( on, s.rotation ) );
        const fp64          hh = c.zu * u + c.zv * v + c.z0;
        z                      = low ? ( hh > z ? hh : z ) : ( hh < z ? hh : z );
      }
    }
    return z;
  }

  // ---- Hulls ----

  const int   kind_count   = 7;
  const char *kind_names[] = { "sphere 64",   "sphere 256", "ellipsoid 128", "cube cloud",
                               "scanned box", "noisy box",  "prism 32" };

  uint32 make_points( int kind, xor_shift::Rng32 &rng, vec3 *out ) {
    uint32 n = 0;
    switch( kind ) {
      case 0:
      case 1: {
        const uint32 c = kind == 0 ? 64 : 256;
        for( ; n < c; ++n ) {
          out[n] = random_unit( rng );
        }
      } break;
      case 2: {
        for( ; n < 128; ++n ) {
          const vec3 p = random_unit( rng );
          out[n]       = vec3( p.x, 0.6 * p.y, 0.3 * p.z );
        }
      } break;
      case 3: {
        for( ; n < 300; ++n ) {
          out[n] = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        }
      } break;
      case 4:
      case 5: {
        // A box (1 x 0.6 x 0.4 half extents) sampled on its faces with noise of 1e-4 across
        // them; the noisy box has its corners off by up to 1e-4 too, so no point is a corner.
        for( int i = 0; i < 8; ++i ) {
          vec3 c( i & 1 ? 1 : -1, i & 2 ? 0.6 : -0.6, i & 4 ? 0.4 : -0.4 );
          if( kind == 5 ) {
            const fp64 x = rng.drand( -1e-4, 1e-4 ), y = rng.drand( -1e-4, 1e-4 );
            const fp64 z = rng.drand( -1e-4, 1e-4 );
            c += vec3( x, y, z );
          }
          out[n++] = c;
        }
        for( int i = 0; i < 400; ++i ) {
          const fp64 x = rng.drand( -1, 1 ), y = rng.drand( -0.6, 0.6 ), z = rng.drand( -0.4, 0.4 );
          vec3       p( x, y, z );
          const int  ax = i % 3;
          const fp64 s  = ( i / 3 ) % 2 ? 1 : -1;
          const fp64 j  = rng.drand( -1e-4, 1e-4 );
          if( ax == 0 ) {
            p.x = s * 1 + j;
          } else if( ax == 1 ) {
            p.y = s * 0.6 + j;
          } else {
            p.z = s * 0.4 + j;
          }
          out[n++] = p;
        }
      } break;
      case 6: {
        for( uint32 j = 0; j < 32; ++j ) {
          const fp64 a = 6.283185307179586 * j / 32;
          out[n++]     = vec3( 0.8 * std::cos( a ), -0.5, 0.8 * std::sin( a ) );
          out[n++]     = vec3( 0.8 * std::cos( a ), 0.5, 0.8 * std::sin( a ) );
        }
      } break;
    }
    return n;
  }

  // The rotation that turns the local direction from onto to.
  quat rotation_onto( const vec3 &from, const vec3 &to ) {
    const vec3 a = cross( from, to );
    const fp64 c = dot( from, to );
    if( len( a ) < 1e-12 ) {
      if( c > 0 ) {
        return quat::identity();
      }
      const vec3 p = std::fabs( from.x ) < 0.6 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 );
      return turn( cross( from, p ), 3.141592653589793 );
    }
    return turn( a, std::atan2( len( a ), c ) );
  }

  // A hull at rotation q resting on the ground (y = 0) at depth, at ( x, z ).
  shape rest( const hull_data *h, const quat &q, fp64 x, fp64 z, fp64 depth ) {
    fp64 lowest = 1e300;
    for( uint32 v = 0; v < h->vertex_count; ++v ) {
      lowest = std::fmin( lowest, rotate( hp( *h, v ), q ).y );
    }
    return make_hull( vec3( x, -lowest - depth, z ), q, h );
  }

  // The manifold by method: 0 the library's, 1 the cap's.
  manifold_res manifold_by( int m, const shape &a, const shape &b, mem::arena_ref s, fp64 margin ) {
    cap_options.candidates = cap_candidates( m > 0 ? m - 1 : 0 );
    return m == 0 ? convex_manifold( a, b, s, margin ) : cap_run( a, b, s, margin );
  }

  // Two random hulls of random kinds in random poses, 2 mm into each other, as the pairs scene
  // makes them.
  struct hull_pair {
    shape a, b;
  };
  hull_pair make_pair(
    xor_shift::Rng32 &rng, vec3 *pts, mem::arena_ref arena, mem::arena_ref scratch
  ) {
    const int        ka = int( rng.drand( 0, kind_count - 1e-9 ) );
    const int        kb = int( rng.drand( 0, kind_count - 1e-9 ) );
    uint32           n  = make_points( ka, rng, pts );
    const hull_data *ha = make_hull_data( pts, n, arena, scratch ).hull;
    n                   = make_points( kb, rng, pts );
    const hull_data *hb = make_hull_data( pts, n, arena, scratch ).hull;
    const usize      sm = scratch.pos();
    hull_pair        r;
    r.a            = make_hull( vec3( 0, 0, 0 ), random_rotation( rng ), ha );
    const vec3 dir = random_unit( rng );
    r.b            = make_hull( dir * 3, random_rotation( rng ), hb );
    for( int it = 0; it < 6; ++it ) {
      const contact_res ci = gjk_epa_contact( r.a, r.b, scratch, 0 );
      scratch.pop( scratch.pos() - sm );
      const fp64 along = dot( ci.normal, dir ) * -1;
      const fp64 step =
        ( ci.distance + 0.002 ) / ( std::fabs( along ) > 0.2 ? std::fabs( along ) : 0.2 );
      r.b = make_hull( r.b.position - dir * step, r.b.rotation, hb );
    }
    return r;
  }

  const int   method_count   = 5;
  const char *method_names[] = { "library", "cap", "vertices", "corners", "deep" };

  // ---- Other cores (the scene "cores") ----

  const int           core_kind_count   = 13;
  const char         *core_kind_names[] = { "sphere",  "ellipsoid", "capsule", "plate", "wheel",
                                            "ellipse", "cylinder",  "frustum", "cone",  "box",
                                            "hull 64", "poly 64",   "poly box" };
  const hull_data    *core_hull         = nullptr; // a 64-point sphere's hull
  const polygon_hull *core_poly         = nullptr; // the same points as a polygon hull
  const polygon_hull *core_poly_box     = nullptr; // a noisy box as a polygon hull

  // Kind k at the origin, turned by q.
  shape core_kind( int k, const quat &q ) {
    const vec3 o( 0, 0, 0 );
    switch( k ) {
      case 0:
        return make_sphere( o, 0.5 );
      case 1:
        return make_ellipsoid( o, q, vec3( 0.6, 0.4, 0.5 ) );
      case 2:
        return make_segment( o, q, 0.5, 0.2 );
      case 3:
        return make_rectangle( o, q, 0.5, 0.35, 0.02 );
      case 4:
        return make_disc( o, q, 0.5, 0.05 );
      case 5:
        return make_ellipse( o, q, 0.6, 0.35, 0.02 );
      case 6:
        return make_cylinder( o, q, 0.4, 0.4 );
      case 7:
        return make_frustum( o, q, 0.8, 0.5, 0.25 );
      case 8:
        return make_frustum( o, q, 0.8, 0.5, 0 );
      case 9:
        return make_box( o, q, vec3( 0.5, 0.3, 0.4 ) );
      case 10:
        return make_hull( o, q, core_hull );
      case 11:
        return make_hull( o, q, core_poly );
      default:
        return make_hull( o, q, core_poly_box );
    }
  }

  // The local directions a kind rests on: flat first, then on a side or edge where it has one.
  uint32 core_downs( int k, vec3 *out ) {
    const fp64 sl = std::sqrt( 0.8 * 0.8 + 0.25 * 0.25 ), sc = std::sqrt( 0.8 * 0.8 + 0.5 * 0.5 );
    switch( k ) {
      case 2: {
        out[0] = vec3( 1, 0, 0 );
        out[1] = vec3( 0, -1, 0 );
        return 2;
      }
      case 3:
      case 4:
      case 5:
      case 6: {
        out[0] = vec3( 0, -1, 0 );
        out[1] = vec3( 1, 0, 0 );
        return 2;
      }
      case 7: {
        out[0] = vec3( 0, -1, 0 );
        out[1] = vec3( 0.8 / sl, 0.25 / sl, 0 );
        return 2;
      }
      case 8: {
        out[0] = vec3( 0, -1, 0 );
        out[1] = vec3( 0.8 / sc, 0.5 / sc, 0 );
        return 2;
      }
      default: {
        out[0] = vec3( 0, -1, 0 );
        return 1;
      }
    }
  }

  // The local direction to turn down: a hull kind's random face normal, else the pose's.
  vec3 kind_down( int k, const vec3 &down, xor_shift::Rng32 &rng ) {
    if( k == 10 ) {
      return core_hull->normals[uint32( rng.drand( 0, core_hull->face_count - 1e-9 ) )];
    }
    if( k == 11 || k == 12 ) {
      const polygon_hull *h = k == 11 ? core_poly : core_poly_box;
      const uint32        f = uint32( rng.drand( 0, h->face_count - 1e-9 ) );
      return vec3( h->nx[f], h->ny[f], h->nz[f] );
    }
    return down;
  }

  // s moved so the lowest point of its contact shape (edges rounded by the 1 cm margin, as
  // contact() sees it) is depth under the ground (y = 0), at ( x, z ).
  shape rest_on_ground( shape s, fp64 x, fp64 z, fp64 depth ) {
    const shape c = gh::contact_shape( s, 0.01 );
    const vec3  low =
      c.position +
      rotate( support( c.core, rotate( vec3( 0, -1, 0 ), conj( c.rotation ) ) ), c.rotation );
    s.position = vec3( x, s.position.y - low.y - depth, z );
    return s;
  }

  // Whether a manifold's points are on both cores' facing surfaces: the core point under each
  // (point_a moved back by A's radius along n, point_b by B's) is checked by GJK against the
  // core of the contact shape, and a step of 1e-6 towards the other shape must leave it.
  struct core_check {
    int  points, out, off, side;
    fp64 err_sum, err_max;
  };

  void check_points(
    core_check &c, const manifold_res &r, const shape &a, const shape &b, fp64 margin
  ) {
    shape      ca = gh::contact_shape( a, margin ), cb = gh::contact_shape( b, margin );
    const fp64 ra = ca.core.radius, rb = cb.core.radius;
    ca.core.radius = 0;
    cb.core.radius = 0;
    const vec3 n   = r.normal;
    for( uint32 k = 0; k < r.count; ++k ) {
      const vec3         pa = r.points[k].point_a + n * ra, pb = r.points[k].point_b - n * rb;
      const distance_res da  = distance( make_point( pa ), ca );
      const distance_res db  = distance( make_point( pb ), cb );
      const fp64         err = std::fmax(
        da.status == gjk_deep ? 0 : std::fabs( da.distance ),
        db.status == gjk_deep ? 0 : std::fabs( db.distance )
      );
      const bool leave_a = distance( make_point( pa - n * 1e-6 ), ca ).status != gjk_deep;
      const bool leave_b = distance( make_point( pb + n * 1e-6 ), cb ).status != gjk_deep;
      ++c.points;
      c.out += r.points[k].distance > margin + 1e-6;
      c.off += err > 1e-6;
      c.side += !( leave_a && leave_b );
      c.err_sum += err;
      c.err_max = std::fmax( c.err_max, err );
    }
  }

  // The true contact of s on the ground, seen from above: its contact shape as the exact hull of
  // the support points of 4096 directions (rounding included), cut at the margin as the resting
  // scene cuts a hull: its vertices within the margin and its edges' crossings of it. Their
  // convex hull goes into hu / hv; its corner count.
  uint32 true_contact(
    const shape &shown, fp64 margin, fp64 *hu, fp64 *hv, mem::growing_arena &scratch
  ) {
    const shape s = gh::contact_shape( shown, margin );
    static vec3 dirs[4096], sp[4096];
    static bool made = false;
    if( !made ) {
      for( uint32 k = 0; k < 4096; ++k ) {
        const fp64 y = -1 + 2 * ( k + 0.5 ) / 4096;
        const fp64 r = std::sqrt( 1 - y * y ), t = 2.399963229728653 * k;
        dirs[k] = vec3( r * std::cos( t ), y, r * std::sin( t ) );
      }
      made = true;
    }
    for( uint32 k = 0; k < 4096; ++k ) {
      sp[k] =
        s.position + rotate( support( s.core, rotate( dirs[k], conj( s.rotation ) ) ), s.rotation );
    }
    const usize       mark = scratch.pos();
    quickhull_options exact;
    exact.tolerance           = 0;
    const hull_data_placed hb = make_hull_data( sp, 4096, scratch, scratch, exact );
    const hull_data       *h  = hb.hull;
    static fp64            u[16000], v[16000];
    uint32                 tn = 0;
    for( uint32 i = 0; i < h->vertex_count; ++i ) {
      const vec3 wv = hp( *h, i ) + hb.centroid;
      if( wv.y > margin ) {
        continue;
      }
      u[tn]   = wv.x;
      v[tn++] = wv.z;
      for( uint32 k = h->vertex_first[i]; k < h->vertex_first[i + 1] && tn < 15990; ++k ) {
        const vec3 xx = hp( *h, h->vertex_neighbours[k] ) + hb.centroid;
        if( xx.y > margin ) {
          const fp64 fr = ( margin - wv.y ) / ( xx.y - wv.y );
          u[tn]         = wv.x + ( xx.x - wv.x ) * fr;
          v[tn++]       = wv.z + ( xx.z - wv.z ) * fr;
        }
      }
    }
    scratch.pop( scratch.pos() - mark );
    return hull2( u, v, tn, hu, hv, nullptr );
  }

  // Whether the points hold s's centre of mass up: inside their polygon by 1 mm, or, when they
  // lie on a line, within 1 mm of that segment and between its ends.
  bool holds_up( const fp64 *gu, const fp64 *gv, uint32 mh, const vec3 &c ) {
    if( mh >= 3 && std::fabs( area2( gu, gv, mh ) ) > 1e-9 ) {
      return inside2( gu, gv, mh, c.x, c.z, 0.001 );
    }
    if( mh < 2 ) {
      return false;
    }
    const fp64 du = gu[1] - gu[0], dv = gv[1] - gv[0], ll = du * du + dv * dv;
    const fp64 t = ( ( c.x - gu[0] ) * du + ( c.z - gv[0] ) * dv ) / ll;
    const fp64 o = std::fabs( ( c.z - gv[0] ) * du - ( c.x - gu[0] ) * dv ) / std::sqrt( ll );
    return t >= 0 && t <= 1 && o <= 0.001;
  }

  // The hull kinds' shapes: a 64-point sphere's points as a hull and a polygon hull, and a
  // noisy box's as a polygon hull.
  void make_core_hulls(
    mem::growing_arena &arena, mem::growing_arena &scratch, xor_shift::Rng32 &rng, vec3 *pts
  ) {
    uint32 n      = make_points( 0, rng, pts );
    core_hull     = make_hull_data( pts, n, arena, scratch ).hull;
    core_poly     = make_polygon_hull( pts, n, arena, scratch ).hull;
    n             = make_points( 5, rng, pts );
    core_poly_box = make_polygon_hull( pts, n, arena, scratch ).hull;
    scratch.reset();
  }

  // Two random kinds in random poses, 2 mm into each other.
  struct core_pair {
    int   ka, kb;
    shape a, b;
  };
  core_pair make_core_pair( xor_shift::Rng32 &rng, mem::growing_arena &scratch ) {
    core_pair p;
    p.ka           = int( rng.drand( 0, core_kind_count - 1e-9 ) );
    p.kb           = int( rng.drand( 0, core_kind_count - 1e-9 ) );
    p.a            = core_kind( p.ka, random_rotation( rng ) );
    const vec3 dir = random_unit( rng );
    p.b            = core_kind( p.kb, random_rotation( rng ) );
    p.b.position   = dir * 3;
    for( int it = 0; it < 6; ++it ) {
      const contact_res ci = gjk_epa_contact( p.a, p.b, scratch, 0 );
      scratch.reset();
      const fp64 along = dot( ci.normal, dir ) * -1;
      const fp64 step =
        ( ci.distance + 0.002 ) / ( std::fabs( along ) > 0.2 ? std::fabs( along ) : 0.2 );
      p.b.position = p.b.position - dir * step;
    }
    return p;
  }

  // The cost table of the scene "cores", alone with the argument "cores cost".
  void run_cores_cost(
    bool small, fp64 margin, const shape &ground, mem::growing_arena &scratch, xor_shift::Rng32 &rng
  ) {
    std::printf(
      "\nCores, cost: ns per manifold, each kind resting 1 mm deep in each pose, tilted 0 and 3\n"
      "degrees, 400 poses per row, the fastest of 20 runs; lower is better. ratio = cap / library\n"
      "(above 1 = slower).\n\n%-10s %4s %4s %9s %9s %6s\n",
      "kind", "pose", "tilt", "library", "cap", "ratio"
    );
    static shape poses[400];
    for( int kind = 0; kind < core_kind_count; ++kind ) {
      vec3         downs[2];
      const uint32 nd = core_downs( kind, downs );
      for( uint32 pose = 0; pose < nd; ++pose ) {
        for( const fp64 tilt : { 0.0, 3.0 } ) {
          const int count = small ? 40 : 400;
          for( int t = 0; t < count; ++t ) {
            quat       q   = rotation_onto( kind_down( kind, downs[pose], rng ), vec3( 0, -1, 0 ) );
            const fp64 ang = rng.drand( 0, 6.283185307179586 );
            q =
              turn( vec3( std::cos( ang ), 0, std::sin( ang ) ), tilt * 3.141592653589793 / 180 ) *
              q;
            q = turn( vec3( 0, 1, 0 ), rng.drand( 0, 6.283185307179586 ) ) * q;
            poses[t] =
              rest_on_ground( core_kind( kind, q ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), 0.001 );
          }
          fp64 best[2] = { 1e300, 1e300 };
          for( int run = 0; run < ( small ? 2 : 20 ); ++run ) {
            for( int m = 0; m < 2; ++m ) {
              const int64 t0  = os::ticks();
              uint32      sum = 0;
              for( int t = 0; t < count; ++t ) {
                sum += manifold_by( m, poses[t], ground, scratch, margin ).count;
                scratch.reset();
              }
              const fp64 ns = fp64( os::ticks() - t0 ) * os::tick_seconds() * 1e9 / count;
              keep_value( sum );
              best[m] = ns < best[m] ? ns : best[m];
            }
          }
          std::printf(
            "%-10s %4u %4.0f %9.0f %9.0f %6.2f\n", core_kind_names[kind], pose, tilt, best[0],
            best[1], best[1] / best[0]
          );
        }
      }
    }
  }

  // The scene "cores": the other core types resting, in pairs, wobbling and timed.
  void run_cores(
    bool small, fp64 margin, const shape &ground, mem::growing_arena &arena,
    mem::growing_arena &scratch, xor_shift::Rng32 &rng, vec3 *pts
  ) {
    const char *methods[] = { "library", "cap" };
    const fp64  tilts[]   = { 0, 1, 3, 8 };
    const int   trials    = small ? 40 : 400;
    static fp64 hu[8200], hv[8200];
    make_core_hulls( arena, scratch, rng, pts );

    // ---- Resting ----
    std::printf(
      "Cores, resting: each kind on a ground box, 1 mm deep, margin 1 cm, on its flat side\n"
      "(pose 0) and on a side or edge (pose 1), tilted, %d poses per row. points = mean count;\n"
      "area = the points' area seen from above over the true contact's (the support points of\n"
      "4096 directions within the margin of the ground), mean over poses whose true area is above\n"
      "1e-6 (higher is better); held = percent of the poses the true contact holds up that the\n"
      "points hold up too (inside by 1 mm, or within 1 mm of a line of points; higher is better);\n"
      "out = percent of points more than 1e-6 beyond the margin; off = percent of points whose\n"
      "core point is more than 1e-6 from its core; side = percent whose core point is not on the\n"
      "side facing the other shape; err = the largest such distance (lower is better for all).\n\n",
      trials
    );
    std::printf( "%-10s %4s %4s |", "kind", "pose", "tilt" );
    for( const char *m : methods ) {
      std::printf( " %-55s |", m );
    }
    std::printf( " true holds\n%-20s |", "" );
    for( int m = 0; m < 2; ++m ) {
      std::printf(
        " %6s %6s %6s %6s %6s %6s %8s |", "points", "area", "held", "out", "off", "side", "err"
      );
    }
    std::printf( "\n" );
    for( int kind = 0; kind < core_kind_count; ++kind ) {
      vec3         downs[2];
      const uint32 nd = core_downs( kind, downs );
      for( uint32 pose = 0; pose < nd; ++pose ) {
        for( const fp64 tilt : tilts ) {
          fp64       sum_points[2] = {}, sum_area[2] = {};
          int        area_n = 0, holds = 0, held[2] = {};
          core_check chk[2] = {};
          for( int t = 0; t < trials; ++t ) {
            quat       q   = rotation_onto( kind_down( kind, downs[pose], rng ), vec3( 0, -1, 0 ) );
            const fp64 ang = rng.drand( 0, 6.283185307179586 );
            q =
              turn( vec3( std::cos( ang ), 0, std::sin( ang ) ), tilt * 3.141592653589793 / 180 ) *
              q;
            q = turn( vec3( 0, 1, 0 ), rng.drand( 0, 6.283185307179586 ) ) * q;
            const shape s =
              rest_on_ground( core_kind( kind, q ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), 0.001 );
            const uint32 th    = true_contact( s, margin, hu, hv, scratch );
            const fp64   tarea = th >= 3 ? std::fabs( area2( hu, hv, th ) ) : 0;
            const bool   hold = th >= 3 && inside2( hu, hv, th, s.position.x, s.position.z, 0.001 );
            holds += hold;
            area_n += tarea > 1e-6;
            for( int m = 0; m < 2; ++m ) {
              const manifold_res r = manifold_by( m, s, ground, scratch, margin );
              scratch.reset();
              check_points( chk[m], r, s, ground, margin );
              fp64 mu[4], mv[4], gu[8], gv[8];
              for( uint32 k = 0; k < r.count; ++k ) {
                mu[k] = r.points[k].point_a.x;
                mv[k] = r.points[k].point_a.z;
              }
              const uint32 mh = hull2( mu, mv, r.count, gu, gv, nullptr );
              sum_points[m] += r.count;
              if( tarea > 1e-6 ) {
                sum_area[m] += ( mh >= 3 ? std::fabs( area2( gu, gv, mh ) ) : 0 ) / tarea;
              }
              held[m] += hold && holds_up( gu, gv, mh, s.position );
            }
          }
          std::printf( "%-10s %4u %4.0f |", core_kind_names[kind], pose, tilt );
          for( int m = 0; m < 2; ++m ) {
            std::printf(
              " %6.2f %6.3f %6.1f %5.1f%% %5.1f%% %5.1f%% %8.1e |", sum_points[m] / trials,
              area_n ? sum_area[m] / area_n : 0.0, holds ? 100.0 * held[m] / holds : 0.0,
              chk[m].points ? 100.0 * chk[m].out / chk[m].points : 0.0,
              chk[m].points ? 100.0 * chk[m].off / chk[m].points : 0.0,
              chk[m].points ? 100.0 * chk[m].side / chk[m].points : 0.0, chk[m].err_max
            );
          }
          std::printf( " %5.0f%%\n", 100.0 * holds / trials );
        }
      }
    }

    // ---- Pairs ----
    const int pairs = small ? 200 : 6000;
    std::printf(
      "\nCores, pairs: two random kinds in random poses, 2 mm into each other, %d pairs. points =\n"
      "mean count; area = the points' area on the contact plane over the library's, mean over the\n"
      "pairs whose library area is above 1e-3; less / more = percent of those under half / over\n"
      "twice; out, off and side as above; err = mean and largest distance of a point's core point\n"
      "from its core (lower is better); swap = percent of pairs where convex_manifold( b, a ) "
      "gives\n"
      "other points (lower is better).\n\n",
      pairs
    );
    {
      fp64       sum_points[2] = {}, sum_area[2] = {};
      int        area_n = 0, less[2] = {}, more[2] = {}, swapped[2] = {};
      core_check chk[2]                       = {};
      int        off_by_kind[core_kind_count] = {};
      for( int t = 0; t < pairs; ++t ) {
        const core_pair cp = make_core_pair( rng, scratch );
        const int       ka = cp.ka, kb = cp.kb;
        const shape     a = cp.a, b = cp.b;
        fp64            area[2];
        for( int m = 0; m < 2; ++m ) {
          const manifold_res r = manifold_by( m, a, b, scratch, margin );
          scratch.reset();
          const manifold_res rs = manifold_by( m, b, a, scratch, margin );
          scratch.reset();
          const int off0 = chk[m].off;
          check_points( chk[m], r, a, b, margin );
          if( m == 1 && chk[m].off > off0 ) {
            off_by_kind[ka] += 1;
            off_by_kind[kb] += 1;
          }
          const frame f = make_frame( r.contact.point_b, r.normal );
          fp64        mu[4], mv[4], gu[8], gv[8];
          for( uint32 k = 0; k < r.count; ++k ) {
            mu[k] = dot( r.points[k].point_a - f.o, f.e1 );
            mv[k] = dot( r.points[k].point_a - f.o, f.e2 );
          }
          const uint32 mh = hull2( mu, mv, r.count, gu, gv, nullptr );
          area[m]         = mh >= 3 ? std::fabs( area2( gu, gv, mh ) ) : 0;
          sum_points[m] += r.count;
          bool same = r.count == rs.count;
          for( uint32 k = 0; same && k < r.count; ++k ) {
            bool found = false;
            for( uint32 j = 0; j < rs.count && !found; ++j ) {
              found = len( r.points[k].point_a - rs.points[j].point_b ) < 1e-6;
            }
            same = found;
          }
          swapped[m] += !same;
        }
        if( area[0] > 1e-3 ) {
          ++area_n;
          for( int m = 0; m < 2; ++m ) {
            sum_area[m] += area[m] / area[0];
            less[m] += area[m] < 0.5 * area[0];
            more[m] += area[m] > 2 * area[0];
          }
        }
      }
      std::printf( "  pairs with a cap point off its core, by kind:" );
      for( int k = 0; k < core_kind_count; ++k ) {
        std::printf( " %s %d,", core_kind_names[k], off_by_kind[k] );
      }
      std::printf( "\n" );
      for( int m = 0; m < 2; ++m ) {
        std::printf(
          "  %-8s points %4.2f, area %5.3f, less %4.1f%%, more %4.1f%%, out %5.2f%%, off "
          "%5.2f%%, side %5.2f%%, err %.2e / %.2e, swap %4.1f%%\n",
          methods[m], sum_points[m] / pairs, area_n ? sum_area[m] / area_n : 0.0,
          area_n ? 100.0 * less[m] / area_n : 0.0, area_n ? 100.0 * more[m] / area_n : 0.0,
          chk[m].points ? 100.0 * chk[m].out / chk[m].points : 0.0,
          chk[m].points ? 100.0 * chk[m].off / chk[m].points : 0.0,
          chk[m].points ? 100.0 * chk[m].side / chk[m].points : 0.0,
          chk[m].points ? chk[m].err_sum / chk[m].points : 0.0, chk[m].err_max,
          100.0 * swapped[m] / pairs
        );
      }
    }

    // ---- Stable, with the frame before's points ----
    std::printf(
      "\nCores, stable: each kind resting 1 mm deep in each pose wobbles by up to 0.5 degrees and\n"
      "turns 0.05 degrees per frame about the vertical, 200 frames, %d starts per pose. warm =\n"
      "the cap given the frame before's points, matched within 5 mm in either shape's space\n"
      "(kept at 0.9 of the cold area). jump = largest point move to the nearest point of the\n"
      "frame before over the shape's largest move (its support points'\n"
      "over 26 directions), mean over frames (1 = moves with the shape, lower is better); big =\n"
      "percent of frames with jump above 10; flicker = percent of frames whose count changes\n"
      "(lower is better).\n\n",
      small ? 2 : 10
    );
    std::printf( "%-10s %4s |", "kind", "pose" );
    const char *stable_names[] = { "library", "cold", "warm" };
    for( const char *m : stable_names ) {
      std::printf( " %-22s |", m );
    }
    std::printf( "\n%-15s |", "" );
    for( int m = 0; m < 3; ++m ) {
      std::printf( " %6s %6s %7s |", "jump", "big", "flicker" );
    }
    std::printf( "\n" );
    for( int kind = 0; kind < core_kind_count; ++kind ) {
      vec3         downs[2];
      const uint32 nd = core_downs( kind, downs );
      for( uint32 pose = 0; pose < nd; ++pose ) {
        fp64 jump[3] = {};
        int  big[3] = {}, flick[3] = {}, frames = 0;
        for( int start = 0; start < ( small ? 2 : 10 ); ++start ) {
          const quat   q0 = turn( vec3( 0, 1, 0 ), rng.drand( 0, 6.283185307179586 ) ) *
                            rotation_onto( kind_down( kind, downs[pose], rng ), vec3( 0, -1, 0 ) );
          const fp64   a0 = rng.drand( 0, 6.283185307179586 );
          const vec3   wob( std::cos( a0 ), 0, std::sin( a0 ) );
          manifold_res prev[3];
          vec3         prev_pa[3][4], prev_pb[3][4];
          vec3         pv_prev[26];
          for( int t = 0; t < 200; ++t ) {
            const fp64  deg  = 3.141592653589793 / 180;
            const quat  q    = turn( vec3( 0, 1, 0 ), 0.05 * deg * t ) *
                               turn( wob, 0.5 * deg * std::sin( 0.07 * t ) ) * q0;
            const shape sh   = rest_on_ground( core_kind( kind, q ), 0, 0, 0.001 );
            fp64        move = 0;
            for( int k = 0; k < 26; ++k ) {
              const int  i = k < 13 ? k : k + 1;
              const vec3 d( fp64( i / 9 - 1 ), fp64( i / 3 % 3 - 1 ), fp64( i % 3 - 1 ) );
              const vec3 wv =
                sh.position +
                rotate( support( sh.core, rotate( norm( d ), conj( sh.rotation ) ) ), sh.rotation );
              if( t > 0 ) {
                move = std::fmax( move, len( wv - pv_prev[k] ) );
              }
              pv_prev[k] = wv;
            }
            for( int m = 0; m < 3; ++m ) {
              warm.count = 0;
              if( m == 2 && t > 0 ) {
                cap_options.warm_keep  = 0.9;
                cap_options.warm_reach = ( 0.005 ) / margin;
                for( uint32 k = 0; k < prev[m].count; ++k ) {
                  warm.point_a[warm.count]   = prev_pa[m][k];
                  warm.point_b[warm.count++] = prev_pb[m][k];
                }
              }
              const manifold_res r = manifold_by( m == 0 ? 0 : 1, sh, ground, scratch, margin );
              scratch.reset();
              if( t > 0 ) {
                fp64 most = 0;
                for( uint32 k = 0; k < r.count; ++k ) {
                  fp64 near_d = 1e300;
                  for( uint32 j = 0; j < prev[m].count; ++j ) {
                    near_d =
                      std::fmin( near_d, len( r.points[k].point_a - prev[m].points[j].point_a ) );
                  }
                  most = std::fmax( most, near_d );
                }
                const fp64 ratio = move > 0 ? most / move : 0;
                jump[m] += ratio;
                big[m] += ratio > 10;
                flick[m] += r.count != prev[m].count;
              }
              prev[m] = r;
              for( uint32 k = 0; k < r.count; ++k ) {
                prev_pa[m][k] = to_local( sh, r.points[k].point_a );
                prev_pb[m][k] = to_local( ground, r.points[k].point_b );
              }
            }
            frames += t > 0;
          }
        }
        warm.count = 0;
        std::printf( "%-10s %4u |", core_kind_names[kind], pose );
        for( int m = 0; m < 3; ++m ) {
          std::printf(
            " %6.2f %5.1f%% %6.1f%% |", jump[m] / frames, 100.0 * big[m] / frames,
            100.0 * flick[m] / frames
          );
        }
        std::printf( "\n" );
      }
    }

    run_cores_cost( small, margin, ground, scratch, rng );
  }

  // The scene "cores pmc [kind]": the cap manifold alone, for a sampling profiler, over every
  // kind's (or one kind's) poses resting 1 mm deep, flat and tilted 3 degrees, and random pairs,
  // for about 10 seconds, with no clock reads.
  void run_cores_pmc(
    const char *only, fp64 margin, const shape &ground, mem::growing_arena &arena,
    mem::growing_arena &scratch, xor_shift::Rng32 &rng, vec3 *pts
  ) {
    make_core_hulls( arena, scratch, rng, pts );
    static shape pa[8192], pb[8192];
    uint32       np = 0;
    for( int kind = 0; kind <= core_kind_count; ++kind ) {
      const char *name = kind < core_kind_count ? core_kind_names[kind] : "pairs";
      if( only != nullptr && std::strcmp( only, name ) != 0 ) {
        continue;
      }
      vec3         downs[2];
      const uint32 nd = kind < core_kind_count ? core_downs( kind, downs ) : 1;
      for( uint32 pose = 0; pose < nd; ++pose ) {
        for( int t = 0; t < 200; ++t ) {
          if( kind < core_kind_count ) {
            quat       q = rotation_onto( kind_down( kind, downs[pose], rng ), vec3( 0, -1, 0 ) );
            const fp64 tilt = t % 2 ? 3.0 : 0.0, ang = rng.drand( 0, 6.283185307179586 );
            q =
              turn( vec3( std::cos( ang ), 0, std::sin( ang ) ), tilt * 3.141592653589793 / 180 ) *
              q;
            q        = turn( vec3( 0, 1, 0 ), rng.drand( 0, 6.283185307179586 ) ) * q;
            pa[np]   = rest_on_ground( core_kind( kind, q ), 0, 0, 0.001 );
            pb[np++] = ground;
          } else {
            const core_pair cp = make_core_pair( rng, scratch );
            pa[np]             = cp.a;
            pb[np++]           = cp.b;
          }
        }
      }
    }
    if( np == 0 ) {
      std::printf( "no kind named %s\n", only );
      return;
    }
    const int64 t0    = os::ticks();
    uint64      calls = 0, sum = 0;
    while( fp64( os::ticks() - t0 ) * os::tick_seconds() < 10 ) {
      for( uint32 k = 0; k < np; ++k ) {
        sum += cap_run( pa[k], pb[k], scratch, margin ).count;
        scratch.reset();
      }
      calls += np;
    }
    keep_value( sum );
    std::printf(
      "%llu calls over %u poses, %.0f ns each\n", (unsigned long long)calls, np,
      fp64( os::ticks() - t0 ) * os::tick_seconds() * 1e9 / fp64( calls )
    );
  }

  // ---- The matrix (argument "matrix", plan 8b section 6) ----
  //
  // Every option set of the two manifolds on every row in every scene, one table per scene and
  // measure. Each option set is the default with one change. A scene is a list of frames in
  // sequences; within a sequence the cap is given last frame's points (in the sets that take
  // them) and the stability measures compare each frame with the one before.

  struct option_set {
    const char          *name;
    bool                 cap;  // false: the face manifold
    bool                 warm; // given last frame's points
    manifold_options     face;
    cap_manifold_options capo;
  };

  const int  set_count = 24;
  option_set sets[set_count];

  // The default is the cap with last frame's points and the pose shortcut at the library's
  // defaults (0.2 mm and 0.1 degrees).
  void make_sets() {
    for( int k = 0; k < set_count; ++k ) {
      sets[k].cap              = k >= 2 && k != 11 && k != 13 && k != 18 && k < 20;
      sets[k].warm             = k >= 3;
      sets[k].capo.rough_limit = 0; // the cap itself, as when its README was measured
      sets[k].capo.point_limit = 4;
      sets[k].capo.touch_tilt  = 0.005;
    }
    const fp64 deg             = 3.141592653589793 / 180;
    sets[0].name               = "face";
    sets[1].name               = "face nocut";
    sets[1].face.face_cut      = false;
    sets[2].name               = "cold";
    sets[3].name               = "default";
    sets[4].name               = "no still";
    sets[4].capo.still_move    = 0;
    sets[5].name               = "no prune";
    sets[5].capo.prune_planes  = false;
    sets[6].name               = "no ring";
    sets[6].capo.ring_outlines = false;
    sets[7].name               = "vertices";
    sets[7].capo.candidates    = cap_candidates_points;
    sets[8].name               = "corners";
    sets[8].capo.candidates    = cap_candidates_vertices;
    sets[9].name               = "deep";
    sets[9].capo.candidates    = cap_candidates_deep;
    sets[10].name              = "still 1";
    sets[10].capo.still_move   = 0.1;
    sets[10].capo.still_angle  = 0.5 * deg;
    sets[11].name              = "face still";
    // From the physics engines survey: the contact query started from last frame's normal.
    sets[12].name            = "no wq";
    sets[12].capo.warm_query = false;
    sets[13].name            = "face no wq";
    sets[13].face.warm_query = false;
    // From the physics engines survey: the outlines intersected by Bepu's interval clipping.
    sets[14].name                   = "interval";
    sets[14].capo.interval_outlines = true;
    // The rest of the survey: Box3D's early stop of the clips below 3 corners; the reduction's
    // second pick weighted by depth as Jolt and Box3D do (also on the face manifold); Box3D's
    // per-pick hysteresis instead of the warm choice's whole-set check.
    sets[15].name           = "stop 3";
    sets[15].capo.clip_stop = true;
    sets[16].name           = "depth dist";
    sets[16].capo.far_pick  = far_pick_distance;
    sets[17].name           = "depth b3d";
    sets[17].capo.far_pick  = far_pick_box3d;
    sets[18].name           = "face b3d";
    sets[18].face.far_pick  = far_pick_box3d;
    sets[19].name           = "per pick";
    sets[19].capo.pick_keep = 0.95;
    // The same on the face manifold (with a history, as face still).
    sets[20].name               = "face jolt";
    sets[20].face.far_pick      = far_pick_jolt;
    sets[21].name               = "face stop 3";
    sets[21].face.clip_stop     = true;
    sets[22].name               = "face interval";
    sets[22].face.interval_clip = true;
    sets[23].name               = "face no pick";
    sets[23].face.pick_keep     = 0;
  }

  manifold_res run_set(
    const option_set &o, const shape &a, const shape &b, mem::arena_ref s, fp64 margin,
    const manifold_history &h
  ) {
    if( !o.cap ) {
      return convex_manifold(
        a, b, s, margin, vec3( 0, 0, 0 ), o.warm ? h : manifold_history(), o.face
      );
    }
    return convex_cap_manifold(
      a, b, s, margin, vec3( 0, 0, 0 ), o.warm ? h : manifold_history(), o.capo
    );
  }

  // A row of the ground scenes: a core kind in one of its poses, or a hull kind (several hulls,
  // used in turn).
  const uint32 row_hulls = 8;
  struct matrix_row {
    char             name[24];
    int              core; // the core kind, or -1
    const hull_data *hulls[row_hulls];
    vec3             down; // the core's local direction to turn down
  };

  shape row_shape( const matrix_row &r, uint32 i, const quat &q ) {
    if( r.core >= 0 ) {
      return core_kind( r.core, q );
    }
    return make_hull( vec3( 0, 0, 0 ), q, r.hulls[i % row_hulls] );
  }

  // A random resting orientation of the row: one of its faces (or its pose's side) down, turned
  // about the vertical at random.
  quat row_rest( const matrix_row &r, uint32 i, xor_shift::Rng32 &rng ) {
    vec3 d = r.down;
    if( r.core >= 0 ) {
      d = kind_down( r.core, r.down, rng );
    } else {
      const hull_data *h = r.hulls[i % row_hulls];
      d                  = h->normals[uint32( rng.drand( 0, h->face_count - 1e-9 ) )];
    }
    return turn( vec3( 0, 1, 0 ), rng.drand( 0, 6.283185307179586 ) ) *
           rotation_onto( d, vec3( 0, -1, 0 ) );
  }

  // The largest move of s's support points in 26 directions since last (updated).
  fp64 support_move( const shape &s, vec3 *last, bool first ) {
    fp64 move = 0;
    for( int k = 0; k < 26; ++k ) {
      const int  i = k < 13 ? k : k + 1;
      const vec3 d( fp64( i / 9 - 1 ), fp64( i / 3 % 3 - 1 ), fp64( i % 3 - 1 ) );
      const vec3 w =
        s.position +
        rotate( support( s.core, rotate( norm( d ), conj( s.rotation ) ) ), s.rotation );
      if( !first ) {
        move = std::fmax( move, len( w - last[k] ) );
      }
      last[k] = w;
    }
    return move;
  }

  // The largest move of a point of r (on A) to the nearest point of prev.
  fp64 point_jump( const manifold_res &r, const manifold_res &prev ) {
    fp64 most = 0;
    if( prev.count == 0 ) {
      return 0;
    }
    for( uint32 k = 0; k < r.count; ++k ) {
      fp64 nearest = 1e300;
      for( uint32 j = 0; j < prev.count; ++j ) {
        nearest = std::fmin( nearest, len( r.points[k].point_a - prev.points[j].point_a ) );
      }
      most = std::fmax( most, nearest );
    }
    return most;
  }

  // The points' convex hull on the plane through o with normal n.
  uint32 points_on_plane(
    const manifold_res &r, const vec3 &o, const vec3 &n, fp64 *gu, fp64 *gv
  ) {
    const frame f = make_frame( o, n );
    fp64        mu[4], mv[4];
    for( uint32 k = 0; k < r.count; ++k ) {
      mu[k] = dot( r.points[k].point_a - f.o, f.e1 );
      mv[k] = dot( r.points[k].point_a - f.o, f.e2 );
    }
    return hull2( mu, mv, r.count, gu, gv, nullptr );
  }

  fp64 hull_area( const fp64 *gu, const fp64 *gv, uint32 n ) {
    return n >= 3 ? std::fabs( area2( gu, gv, n ) ) : 0;
  }

  fp64 seconds_since( int64 t0 ) { return fp64( os::ticks() - t0 ) * os::tick_seconds(); }

  // A scene's frames: A and B per frame, sequences of seq frames, and per frame what the measures
  // need that doesn't depend on the option set.
  const uint32 frame_room = 1024;
  struct scene_frames {
    uint32 n, seq;
    shape  a[frame_room], b[frame_room];
    fp64   move[frame_room];  // A's largest move since the frame before (0 on a sequence's first)
    fp64   truth[frame_room]; // the true contact's area (ground scenes)
    bool   holds[frame_room]; // whether the true contact holds A up (ground scenes)
  };

  // The measures: per row and option set, one table each.
  enum measure {
    m_ns,
    m_bytes,
    m_points,
    m_area,
    m_held,
    m_bad,
    m_err,
    m_jump,
    m_big,
    m_flicker,
    m_swap,
    measure_count
  };
  const char *measure_names[]   = { "ns",  "bytes", "points", "area",    "held", "bad",
                                    "err", "jump",  "big",    "flicker", "swap" };
  const char *measure_formats[] = { " %10.0f",  " %10.0f",  " %10.2f", " %10.3f",
                                    " %9.1f%%", " %9.2f%%", " %10.1e", " %10.2f",
                                    " %9.1f%%", " %9.1f%%", " %9.1f%%" };

  const uint32 row_room = 32;
  struct scene_table {
    fp64 v[measure_count][row_room][set_count];
  };

  // ns per manifold of set o over the frames, the best of reps passes, history carried within
  // each sequence.
  fp64 time_frames(
    const option_set &o, const scene_frames &f, fp64 margin, mem::growing_arena &scratch, int reps
  ) {
    fp64   best = 1e300;
    uint32 sink = 0;
    for( int rep = 0; rep < reps; ++rep ) {
      manifold_history h;
      const int64      t0 = os::ticks();
      for( uint32 k = 0; k < f.n; ++k ) {
        if( k % f.seq == 0 ) {
          h = manifold_history();
        }
        const manifold_res r = run_set( o, f.a[k], f.b[k], scratch, margin, h );
        scratch.reset();
        if( o.warm ) {
          h = manifold_history_of( r, f.a[k], f.b[k] );
        }
        sink += r.count;
      }
      const fp64 e = seconds_since( t0 ) * 1e9 / f.n;
      best         = e < best ? e : best;
    }
    if( sink == 0xFFFFFFFF ) {
      std::printf( " " );
    }
    return best;
  }

  // Every measure of every set on one row's frames. ground: area over the true contact and held;
  // else area over the face manifold's on the contact plane, and swap.
  void measure_row(
    scene_table &t, uint32 row, const scene_frames &f, bool ground, fp64 margin,
    mem::growing_arena &scratch, int reps
  ) {
    fp64 face_area = 0;
    for( int m = 0; m < set_count; ++m ) {
      const option_set  &o = sets[m];
      manifold_history   h, hs;
      manifold_res       prev;
      core_check         chk        = {};
      fp64               sum_points = 0, sum_area = 0, sum_jump = 0;
      int                area_n = 0, holds = 0, held = 0, jumps = 0, big = 0, flicker = 0;
      int                swapped = 0;
      mem::growing_arena probe( 1 << 16, 1 << 16, 1 << 28 );
      for( uint32 k = 0; k < f.n; ++k ) {
        const bool first = k % f.seq == 0;
        if( first ) {
          h  = manifold_history();
          hs = manifold_history();
        }
        const manifold_res r = run_set( o, f.a[k], f.b[k], probe, margin, h );
        probe.reset();
        if( o.warm ) {
          h = manifold_history_of( r, f.a[k], f.b[k] );
        }
        check_points( chk, r, f.a[k], f.b[k], margin );
        sum_points += r.count;
        fp64 gu[8], gv[8];
        if( ground ) {
          const uint32 mh = points_on_plane( r, vec3( 0, 0, 0 ), vec3( 0, 1, 0 ), gu, gv );
          if( f.truth[k] > 1e-6 ) {
            sum_area += hull_area( gu, gv, mh ) / f.truth[k];
            ++area_n;
          }
          // points_on_plane's frame turns x, z; holds_up needs them as from above.
          fp64 au[8], av[8];
          fp64 mu[4], mv[4];
          for( uint32 q = 0; q < r.count; ++q ) {
            mu[q] = r.points[q].point_a.x;
            mv[q] = r.points[q].point_a.z;
          }
          const uint32 ah = hull2( mu, mv, r.count, au, av, nullptr );
          holds += f.holds[k];
          held += f.holds[k] && holds_up( au, av, ah, f.a[k].position );
        } else {
          const uint32 mh = points_on_plane( r, r.contact.point_b, r.normal, gu, gv );
          sum_area += hull_area( gu, gv, mh );
          ++area_n;
          const manifold_res rs = run_set( o, f.b[k], f.a[k], probe, margin, hs );
          probe.reset();
          if( o.warm ) {
            hs = manifold_history_of( rs, f.b[k], f.a[k] );
          }
          bool same = r.count == rs.count;
          for( uint32 q = 0; same && q < r.count; ++q ) {
            bool found = false;
            for( uint32 j = 0; j < rs.count && !found; ++j ) {
              found = len( r.points[q].point_a - rs.points[j].point_b ) < 1e-6;
            }
            same = found;
          }
          swapped += !same;
        }
        if( !first ) {
          const fp64 jump = point_jump( r, prev ) / std::fmax( f.move[k], 1e-9 );
          sum_jump += jump;
          big += jump > 10;
          flicker += r.count != prev.count;
          ++jumps;
        }
        prev = r;
      }
      fp64 *v[measure_count];
      for( int q = 0; q < measure_count; ++q ) {
        v[q] = &t.v[q][row][m];
      }
      *v[m_ns]     = time_frames( o, f, margin, scratch, reps );
      *v[m_bytes]  = fp64( probe.high_water() );
      *v[m_points] = sum_points / f.n;
      if( ground ) {
        *v[m_area] = area_n ? sum_area / area_n : 0;
        *v[m_held] = holds ? 100.0 * held / holds : 0;
        *v[m_swap] = 0;
      } else {
        if( m == 0 ) {
          face_area = sum_area;
        }
        *v[m_area] = face_area > 0 ? sum_area / face_area : 0;
        *v[m_held] = 0;
        *v[m_swap] = 100.0 * swapped / f.n;
      }
      *v[m_bad]  = chk.points ? 100.0 * ( chk.out + chk.off + chk.side ) / fp64( chk.points ) : 0;
      *v[m_err]  = chk.err_max;
      *v[m_jump] = jumps ? sum_jump / jumps : 0;
      *v[m_big]  = jumps ? 100.0 * big / jumps : 0;
      *v[m_flicker] = jumps ? 100.0 * flicker / jumps : 0;
    }
  }

  // The tables of one scene, its measures in order; and the scene's line in the summary (mean
  // over rows; ns as the geometric mean of each set's ns over the cold cap's).
  struct summary_line {
    char name[40];
    bool shown[measure_count];
    fp64 v[measure_count][set_count];
  };
  summary_line summary[16];
  uint32       summary_count = 0;

  void print_scene(
    const char *scene, const scene_table &t, const char ( *names )[24], uint32 nr, const bool *shown
  ) {
    summary_line &s = summary[summary_count++];
    std::snprintf( s.name, sizeof( s.name ), "%s", scene );
    for( int q = 0; q < measure_count; ++q ) {
      s.shown[q] = shown[q];
      if( !shown[q] ) {
        continue;
      }
      std::printf( "\n#### %s: %s\n\n%-14s", scene, measure_names[q], "" );
      for( int m = 0; m < set_count; ++m ) {
        std::printf( " %10s", sets[m].name );
      }
      std::printf( "\n" );
      for( uint32 r = 0; r < nr; ++r ) {
        std::printf( "%-14s", names[r] );
        for( int m = 0; m < set_count; ++m ) {
          std::printf( measure_formats[q], t.v[q][r][m] );
        }
        std::printf( "\n" );
      }
      for( int m = 0; m < set_count; ++m ) {
        fp64 sum = 0;
        for( uint32 r = 0; r < nr; ++r ) {
          sum += q == m_ns ? std::log( t.v[q][r][m] / t.v[q][r][2] ) : t.v[q][r][m];
        }
        s.v[q][m] = q == m_ns ? std::exp( sum / nr ) : sum / nr;
      }
    }
  }

  void print_summary() {
    std::printf(
      "\n#### Summary\n\nPer scene, the mean of each measure over the rows; ns as the geometric\n"
      "mean of ns over the cold cap's ns in the same row (below 1 = faster than cold).\n\n%-26s",
      ""
    );
    for( int m = 0; m < set_count; ++m ) {
      std::printf( " %10s", sets[m].name );
    }
    std::printf( "\n" );
    for( int q = 0; q < measure_count; ++q ) {
      for( uint32 l = 0; l < summary_count; ++l ) {
        const summary_line &s = summary[l];
        if( !s.shown[q] ) {
          continue;
        }
        char label[64];
        std::snprintf( label, sizeof( label ), "%s %s", measure_names[q], s.name );
        std::printf( "%-26s", label );
        for( int m = 0; m < set_count; ++m ) {
          std::printf( q == m_ns ? " %10.2f" : measure_formats[q], s.v[q][m] );
        }
        std::printf( "\n" );
      }
    }
  }

  enum ground_motion { motion_rest, motion_wobble, motion_slide, motion_still };

  // The frames of one ground scene for one row.
  void ground_frames(
    scene_frames &f, const matrix_row &row, ground_motion motion, fp64 amount, bool small,
    fp64 margin, const shape &ground, mem::growing_arena &scratch, xor_shift::Rng32 &rng
  ) {
    static fp64 hu[8200], hv[8200];
    static vec3 last[26];
    const fp64  deg = 3.141592653589793 / 180;
    switch( motion ) {
      case motion_rest: {
        f.seq = 1;
        f.n   = small ? 10 : 100;
      } break;
      case motion_slide: {
        f.seq = 64;
        f.n   = small ? 64 : 4 * 64;
      } break;
      default: {
        f.seq = small ? 40 : 200;
        f.n   = small ? 40 : 3 * 200;
      } break;
    }
    quat q0;
    vec3 wob, slide;
    fp64 x0 = 0, z0 = 0;
    for( uint32 k = 0; k < f.n; ++k ) {
      const uint32 t = k % f.seq, s = k / f.seq;
      if( t == 0 ) {
        q0             = row_rest( row, s, rng );
        const fp64 ang = rng.drand( 0, 6.283185307179586 );
        wob            = vec3( std::cos( ang ), 0, std::sin( ang ) );
        slide          = vec3( std::sin( ang ), 0, -std::cos( ang ) );
        x0             = rng.drand( -1, 1 );
        z0             = rng.drand( -1, 1 );
      }
      quat q     = q0;
      vec3 at    = vec3( x0, 0, z0 );
      fp64 depth = 0.001;
      switch( motion ) {
        case motion_rest: {
          q = turn( wob, amount * deg ) * q0;
        } break;
        case motion_wobble: {
          q = turn( vec3( 0, 1, 0 ), 0.05 * deg * t ) *
              turn( wob, amount * deg * std::sin( 0.07 * t ) ) * q0;
        } break;
        case motion_slide: {
          at = at + slide * ( 0.004 * t - 0.128 );
        } break;
        case motion_still: {
          q  = turn( random_unit( rng ), 1e-5 * rng.drand( 0, 1 ) ) * q0;
          at = at + vec3( rng.drand( -1e-5, 1e-5 ), 0, rng.drand( -1e-5, 1e-5 ) );
          depth += rng.drand( -1e-5, 1e-5 );
        } break;
      }
      f.a[k]          = rest_on_ground( row_shape( row, s, q ), at.x, at.z, depth );
      f.b[k]          = ground;
      f.move[k]       = support_move( f.a[k], last, t == 0 );
      const uint32 th = true_contact( f.a[k], margin, hu, hv, scratch );
      f.truth[k]      = hull_area( hu, hv, th );
      f.holds[k] = th >= 3 && inside2( hu, hv, th, f.a[k].position.x, f.a[k].position.z, 0.001 );
    }
  }

  // The frames of the pair scenes: random hull or core pairs 2 mm into each other, single or
  // with B turning 0.1 degrees a frame about its centre.
  void pair_frames(
    scene_frames &f, bool hulls, bool turning, bool small, mem::growing_arena &arena,
    mem::growing_arena &scratch, xor_shift::Rng32 &rng, vec3 *pts
  ) {
    static vec3 last[26];
    f.seq = turning ? 50 : 1;
    f.n   = turning ? ( small ? 100 : 1000 ) : ( small ? 100 : 1000 );
    vec3 axis;
    for( uint32 k = 0; k < f.n; ++k ) {
      const uint32 t = k % f.seq;
      if( t == 0 ) {
        if( hulls ) {
          const hull_pair p = make_pair( rng, pts, arena, scratch );
          f.a[k]            = p.a;
          f.b[k]            = p.b;
        } else {
          const core_pair p = make_core_pair( rng, scratch );
          f.a[k]            = p.a;
          f.b[k]            = p.b;
        }
        scratch.reset();
        axis = random_unit( rng );
      } else {
        f.a[k]          = f.a[k - 1];
        f.b[k]          = f.b[k - 1];
        f.b[k].rotation = turn( axis, 0.1 * 3.141592653589793 / 180 ) * f.b[k].rotation;
      }
      // A is still and B turns: B's move, as A sees it.
      f.move[k]  = support_move( f.b[k], last, t == 0 );
      f.truth[k] = 0;
      f.holds[k] = false;
    }
  }

  // The ground scenes' rows: each core kind from capsules on in each of its poses, then each hull
  // kind with row_hulls hulls; their names into names. The row count.
  uint32 make_rows(
    matrix_row *rows, char ( *names )[24], mem::growing_arena &arena, mem::growing_arena &scratch,
    xor_shift::Rng32 &rng, vec3 *pts
  ) {
    make_core_hulls( arena, scratch, rng, pts );
    uint32 nr = 0;
    for( int k = 2; k < core_kind_count; ++k ) {
      vec3         downs[2];
      const uint32 nd = core_downs( k, downs );
      for( uint32 p = 0; p < nd; ++p ) {
        matrix_row &r = rows[nr++];
        std::snprintf( r.name, sizeof( r.name ), nd > 1 ? "%s %u" : "%s", core_kind_names[k], p );
        r.core = k;
        r.down = downs[p];
      }
    }
    for( int k = 0; k < kind_count; ++k ) {
      matrix_row &r = rows[nr++];
      std::snprintf( r.name, sizeof( r.name ), "h %s", kind_names[k] );
      r.core = -1;
      r.down = vec3( 0, -1, 0 );
      for( uint32 i = 0; i < row_hulls; ++i ) {
        const uint32 n = make_points( k, rng, pts );
        r.hulls[i]     = make_hull_data( pts, n, arena, scratch ).hull;
        scratch.reset();
      }
    }
    for( uint32 r = 0; r < nr; ++r ) {
      std::snprintf( names[r], sizeof( names[r] ), "%s", rows[r].name );
    }
    return nr;
  }

  // ---- Separation (argument "matrix separate") ----
  //
  // The warm query's cost when a pair comes apart: each row rests 1 mm into the ground, its cap
  // manifold's history is taken, and it is lifted to a gap of 2 mm, 2 cm, 20 cm and 2 m. The
  // lifted query runs with that history, once with the warm query (GJK from the old normal, a
  // full distance) and once without (contact(), whose MPR proves the shapes apart early). Then a
  // hovering sequence: the row bobs between 1 mm deep and 2 mm above the ground, 20 frames a
  // cycle, so it separates and touches again every cycle, history carried through.
  void run_separation(
    bool small, fp64 margin, const shape &ground, mem::growing_arena &arena,
    mem::growing_arena &scratch, xor_shift::Rng32 &rng, vec3 *pts
  ) {
    make_sets();
    static matrix_row    rows[row_room];
    static char          names[row_room][24];
    const uint32         nr        = make_rows( rows, names, arena, scratch, rng, pts );
    const uint32         poses     = small ? 10 : 100;
    const int            reps      = small ? 2 : 10;
    const fp64           gaps[]    = { 0.002, 0.02, 0.2, 2 };
    const int            gap_count = 4;
    cap_manifold_options warm_o;
    warm_o.rough_limit          = 0;
    warm_o.point_limit          = 4;
    warm_o.touch_tilt           = 0.005;
    cap_manifold_options cold_o = warm_o;
    cold_o.warm_query           = false;
    static shape            lifted[gap_count][128];
    static manifold_history hist[128];
    static scene_frames     f;
    std::printf(
      "Separation: ns per cap manifold on the frame a resting pair comes apart, given the\n"
      "history of its resting frame, the best of %d passes over %u poses per row (lower is\n"
      "better). mpr = contact(), as without the warm query; warm = GJK from last frame's normal\n"
      "to the full distance. Gaps are above the ground's surface. hover = the mean ns per frame\n"
      "over a pair bobbing between 1 mm deep and 2 mm above, 20 frames a cycle, 200 frames, with\n"
      "the default (warm query) and no wq; apart = percent of its frames that are apart. The\n"
      "bob is scripted, not a solver's bounce: a rough guide until there is a solver.\n\n",
      reps, poses
    );
    std::printf( "%-16s", "" );
    for( int g = 0; g < gap_count; ++g ) {
      char head[32];
      std::snprintf( head, sizeof( head ), "%g m gap", gaps[g] );
      std::printf( " | %-15s", head );
    }
    std::printf( " | %-22s\n%-14s", "hover", "" );
    for( int g = 0; g < gap_count; ++g ) {
      std::printf( " | %7s %7s", "mpr", "warm" );
    }
    std::printf( " | %7s %7s %6s\n", "mpr", "warm", "apart" );
    for( uint32 r = 0; r < nr; ++r ) {
      // Rest poses, their histories and their lifted copies.
      for( uint32 p = 0; p < poses; ++p ) {
        const quat  q = row_rest( rows[r], p, rng );
        const shape s = rest_on_ground(
          row_shape( rows[r], p, q ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), 0.001
        );
        const manifold_res m = convex_cap_manifold( s, ground, scratch, margin );
        scratch.reset();
        hist[p] = manifold_history_of( m, s, ground );
        for( int g = 0; g < gap_count; ++g ) {
          lifted[g][p] = s;
          lifted[g][p].position.y += 0.001 + gaps[g];
        }
      }
      std::printf( "%-16s", names[r] );
      uint32 sink = 0;
      for( int g = 0; g < gap_count; ++g ) {
        for( int w = 0; w < 2; ++w ) {
          const cap_manifold_options &o    = w == 0 ? cold_o : warm_o;
          fp64                        best = 1e300;
          for( int rep = 0; rep < reps; ++rep ) {
            const int64 t0 = os::ticks();
            for( uint32 p = 0; p < poses; ++p ) {
              sink += convex_cap_manifold(
                        lifted[g][p], ground, scratch, margin, vec3( 0, 0, 0 ), hist[p], o
              )
                        .count;
              scratch.reset();
            }
            best = std::fmin( best, seconds_since( t0 ) * 1e9 / poses );
          }
          std::printf( w == 0 ? " | %7.0f" : " %7.0f", best );
        }
      }
      // Hovering.
      f.seq     = small ? 40 : 200;
      f.n       = small ? 40 : 2 * 200;
      quat   q0 = quat::identity();
      fp64   x0 = 0, z0 = 0;
      uint32 apart = 0;
      for( uint32 k = 0; k < f.n; ++k ) {
        const uint32 t = k % f.seq;
        if( t == 0 ) {
          q0 = row_rest( rows[r], k / f.seq, rng );
          x0 = rng.drand( -1, 1 );
          z0 = rng.drand( -1, 1 );
        }
        const fp64 depth = 0.0005 - 0.0015 * std::sin( 6.283185307179586 * t / 20 );
        f.a[k]           = rest_on_ground( row_shape( rows[r], k / f.seq, q0 ), x0, z0, depth );
        f.b[k]           = ground;
        apart += depth < 0;
      }
      const fp64 hover_mpr  = time_frames( sets[12], f, margin, scratch, reps );
      const fp64 hover_warm = time_frames( sets[3], f, margin, scratch, reps );
      std::printf( " | %7.0f %7.0f %5.1f%%\n", hover_mpr, hover_warm, 100.0 * apart / f.n );
      if( sink == 0xFFFFFFFF ) {
        std::printf( " " );
      }
    }
  }

  void run_matrix(
    bool small, fp64 margin, const shape &ground, mem::growing_arena &arena,
    mem::growing_arena &scratch, xor_shift::Rng32 &rng, vec3 *pts
  ) {
    make_sets();
    static matrix_row rows[row_room];
    static char       names[row_room][24];
    const uint32      nr   = make_rows( rows, names, arena, scratch, rng, pts );
    const int         reps = small ? 2 : 10;
    std::printf(
      "Matrix: every option set on every row and scene (plan 8b section 6). Each set is the\n"
      "default with one change: face = the face manifold, face nocut = without its cut at the\n"
      "margin; cold = the cap without last frame's points; default = with them (seeding the\n"
      "reduction within 5 mm, kept at 0.9 of the area) and the pose shortcut (last frame's\n"
      "points kept while the pose is within 0.2 mm and 0.1 degrees of where they were found)\n"
      "and the warm query (otherwise the contact query starts from last frame's normal);\n"
      "no still = without the shortcut; no prune = every plane pair clipped; no ring = outlines\n"
      "by the 2D hull; vertices, corners, deep = the candidate modes; still 1 = the shortcut at\n"
      "1 mm and 0.5 degrees; face still = the face manifold with last frame's result and its\n"
      "default shortcut and warm query; no wq, face no wq = the cap and the face manifold with\n"
      "the contact query from the shapes' centres (MPR) instead; interval = the outlines\n"
      "intersected by Bepu's interval clipping instead of edge by edge; stop 3 = the clips end\n"
      "below 3 corners (Box3D); depth dist = the cap's second pick by distance alone (its default\n"
      "before 2026-12-21; the default is now Jolt's, distance^2 depth^2); depth b3d, face b3d =\n"
      "the second pick weighted by depth as Box3D (distance^2 + 4 depth^2), face b3d on the face\n"
      "manifold; per pick = Box3D's 0.95 hysteresis on each pick instead of the warm\n"
      "choice's check of the whole set; face jolt, face stop 3, face interval, face no pick =\n"
      "the same on the face manifold (no pick: per pick off, the default since), given a\n"
      "history as face still. Ground scenes:\n"
      "each row (a core kind in a pose, or a hull kind, 8 hulls in turn) 1 mm into a ground box,\n"
      "margin 1 cm; rest = single\n"
      "poses, flat or tilted 3 degrees; wobble = 0.5 or 2 degrees wobble and a 0.05 degree turn\n"
      "per frame over 200 frames; slide = 4 mm a frame over 64; still = 200 frames of 1e-5 noise.\n"
      "Pair scenes: random hull or core pairs 2 mm into each other, single or B turning 0.1\n"
      "degrees a frame over 50. Measures (lower is better unless said):\n"
      "  ns       ns per manifold including the contact query, the best of %d passes\n"
      "  bytes    the scratch arena's high-water mark over the frames\n"
      "  points   mean point count\n"
      "  area     ground: the points' area from above over the true contact's (the support\n"
      "           points of 4096 directions within the margin), mean; pairs: the points' area on\n"
      "           the contact plane, summed, over the face manifold's (higher is better)\n"
      "  held     percent of the poses the true contact holds up that the points hold up\n"
      "           (higher is better)\n"
      "  bad      percent of points beyond the margin, off their core or on its far side\n"
      "  err      the largest distance of a point's core point from its core\n"
      "  jump     a point's largest move to the nearest point of the frame before over the\n"
      "           shape's largest move, mean over frames (1 = moves with the shape)\n"
      "  big      percent of frames with jump above 10\n"
      "  flicker  percent of frames whose point count changes\n"
      "  swap     percent of pairs whose points change when A and B swap\n",
      reps
    );
    static scene_frames f;
    static scene_table  t;
    struct ground_scene {
      const char   *name;
      ground_motion motion;
      fp64          amount;
    };
    const ground_scene scenes[] = {
      { "rest flat", motion_rest, 0 },      { "rest tilted 3", motion_rest, 3 },
      { "wobble 0.5", motion_wobble, 0.5 }, { "wobble 2", motion_wobble, 2 },
      { "slide", motion_slide, 0 },         { "still", motion_still, 0 },
    };
    for( const ground_scene &sc : scenes ) {
      const int64 t0 = os::ticks();
      for( uint32 r = 0; r < nr; ++r ) {
        ground_frames( f, rows[r], sc.motion, sc.amount, small, margin, ground, scratch, rng );
        measure_row( t, r, f, true, margin, scratch, reps );
      }
      const bool moving               = sc.motion != motion_rest;
      bool       shown[measure_count] = {};
      for( int q = 0; q < measure_count; ++q ) {
        shown[q] = q != m_swap && ( moving || ( q != m_jump && q != m_big && q != m_flicker ) );
      }
      print_scene( sc.name, t, names, nr, shown );
      std::fprintf( stderr, "%s: %.1f s\n", sc.name, seconds_since( t0 ) );
    }
    {
      const int64 t0            = os::ticks();
      const char  pnames[4][24] = { "hull pairs", "core pairs", "hull turning", "core turning" };
      for( uint32 r = 0; r < 4; ++r ) {
        const usize mark = arena.pos();
        pair_frames( f, r % 2 == 0, r >= 2, small, arena, scratch, rng, pts );
        measure_row( t, r, f, false, margin, scratch, reps );
        arena.pop( arena.pos() - mark );
      }
      bool shown[measure_count] = {};
      for( int q = 0; q < measure_count; ++q ) {
        shown[q] = q != m_held;
      }
      print_scene( "pairs", t, pnames, 4, shown );
      std::fprintf( stderr, "pairs: %.1f s\n", seconds_since( t0 ) );
    }
    print_summary();
  }

} // namespace

int main( int argc, char **argv ) {
  const bool small  = argc > 1 && std::strcmp( argv[1], "small" ) == 0;
  const int  trials = small || ( argc > 1 && std::strcmp( argv[1], "pairs" ) == 0 ) ? 50 : 2000;
  const fp64 margin = 0.01;
  mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
  mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
  xor_shift::Rng32   rng( 2026 );
  static vec3        pts[4096];
  static fp64        tu[8192], tv[8192], hu[8200], hv[8200];
  const shape        ground  = make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 10, 1, 10 ) );
  const fp64         tilts[] = { 0, 1, 3, 8 };

  for( int k = 1; k < argc; ++k ) {
    cap_options.prune_planes = cap_options.prune_planes && std::strcmp( argv[k], "noprune" ) != 0;
  }

  if(
    argc > 2 && std::strcmp( argv[1], "matrix" ) == 0 && std::strcmp( argv[2], "separate" ) == 0
  ) {
    run_separation(
      argc > 3 && std::strcmp( argv[3], "small" ) == 0, margin, ground, arena, scratch, rng, pts
    );
    return 0;
  }
  if( argc > 1 && std::strcmp( argv[1], "matrix" ) == 0 ) {
    run_matrix(
      argc > 2 && std::strcmp( argv[2], "small" ) == 0, margin, ground, arena, scratch, rng, pts
    );
    return 0;
  }
  if( argc > 2 && std::strcmp( argv[1], "cores" ) == 0 && std::strcmp( argv[2], "cost" ) == 0 ) {
    make_core_hulls( arena, scratch, rng, pts );
    run_cores_cost( false, margin, ground, scratch, rng );
    return 0;
  }
  if( argc > 2 && std::strcmp( argv[1], "cores" ) == 0 && std::strcmp( argv[2], "pmc" ) == 0 ) {
    run_cores_pmc( argc > 3 ? argv[3] : nullptr, margin, ground, arena, scratch, rng, pts );
    return 0;
  }
  if( argc > 1 && std::strcmp( argv[1], "cores" ) == 0 ) {
    run_cores(
      argc > 2 && std::strcmp( argv[2], "small" ) == 0, margin, ground, arena, scratch, rng, pts
    );
    return 0;
  }

  if( argc > 1 && std::strcmp( argv[1], "warm" ) == 0 ) {
    // The stable scene with the previous frame's points given to the reduction.
    const int   variants        = 6;
    const char *variant_names[] = { "library",  "cold",         "1 mm, .9",
                                    "5 mm, .9", "5 mm, keep 1", "5 mm, always" };
    const fp64  keeps[]         = { 0, 0, 0.9, 0.9, 1, 0 };
    const fp64  tols[]          = { 0, 0, 0.001, 0.005, 0.005, 0.005 };
    const fp64  wobbles[]       = { 0.5, 2 };
    std::printf(
      "Warm: the stable scene (a hull 1 mm deep wobbling by up to the given degrees and turning\n"
      "0.05 degrees per frame, 200 frames, 20 hulls per kind), the reduction given the frame\n"
      "before's points. cold = the cap without them; x mm, y = the points matched within x mm\n"
      "in either shape's space, the warm choice kept when its area is at least y of the cold\n"
      "one's (always = whatever its area). jump = largest point move to\n"
      "the nearest point of the frame before over the hull's largest vertex move, mean over\n"
      "frames (lower is better); big = percent of frames with jump above 10; area = the points'\n"
      "area seen from above over the cold choice's in the same frame, mean (higher is better);\n"
      "used = percent of manifolds that kept the warm choice; ns = mean per manifold.\n\n"
    );
    for( fp64 wobble : wobbles ) {
      std::printf( "wobble %.1f degrees\n%-14s", wobble, "kind" );
      for( int m = 0; m < variants; ++m ) {
        std::printf( " | %-31s", variant_names[m] );
      }
      std::printf( "\n%-14s", "" );
      for( int m = 0; m < variants; ++m ) {
        std::printf( " | %6s %5s %6s %5s %5s", "jump", "big", "area", "used", "ns" );
      }
      std::printf( "\n" );
      for( int kind = 0; kind < kind_count; ++kind ) {
        fp64        jump[variants] = {}, area[variants] = {}, ns[variants] = {};
        int         big[variants]  = {};
        uint64      used[variants] = {}, calls[variants] = {};
        int         frames = 0, area_frames = 0;
        const usize mark  = arena.pos();
        const int   hulls = small ? 3 : 20;
        for( int hi = 0; hi < hulls; ++hi ) {
          const uint32     n = make_points( kind, rng, pts );
          const hull_data *h = make_hull_data( pts, n, arena, scratch ).hull;
          scratch.reset();
          const uint32 fc = uint32( rng.drand( 0, h->face_count - 1e-9 ) );
          const quat   q0 = rotation_onto( h->normals[fc], vec3( 0, -1, 0 ) );
          const fp64   a0 = rng.drand( 0, 6.283185307179586 );
          const vec3   wob( std::cos( a0 ), 0, std::sin( a0 ) );
          manifold_res prev[variants];
          vec3         prev_pa[variants][4], prev_pb[variants][4];
          static vec3  pv_prev[4096];
          for( int t = 0; t < 200; ++t ) {
            const fp64  deg  = 3.141592653589793 / 180;
            const quat  q    = turn( vec3( 0, 1, 0 ), 0.05 * deg * t ) *
                               turn( wob, wobble * deg * std::sin( 0.07 * t ) ) * q0;
            const shape sh   = rest( h, q, 0, 0, 0.001 );
            fp64        move = 0;
            for( uint32 v = 0; v < h->vertex_count; ++v ) {
              const vec3 wv = sh.position + rotate( hp( *h, v ), q );
              if( t > 0 ) {
                move = std::fmax( move, len( wv - pv_prev[v] ) );
              }
              pv_prev[v] = wv;
            }
            fp64 cold_area = 0;
            for( int m = 0; m < variants; ++m ) {
              warm.count = 0;
              if( m >= 2 && t > 0 ) {
                cap_options.warm_keep  = keeps[m];
                cap_options.warm_reach = ( tols[m] ) / margin;
                for( uint32 k = 0; k < prev[m].count; ++k ) {
                  warm.point_a[warm.count]   = prev_pa[m][k];
                  warm.point_b[warm.count++] = prev_pb[m][k];
                }
              }
              const uint64       used0 = cap_counts.warm_used;
              const int64        t0    = os::ticks();
              const manifold_res r     = manifold_by( m == 0 ? 0 : 1, sh, ground, scratch, margin );
              ns[m] += fp64( os::ticks() - t0 ) * os::tick_seconds() * 1e9;
              ++calls[m];
              used[m] += cap_counts.warm_used - used0;
              scratch.reset();
              fp64 u[4], v[4], ou[8], ov[8];
              for( uint32 k = 0; k < r.count; ++k ) {
                u[k] = r.points[k].point_a.x;
                v[k] = r.points[k].point_a.z;
              }
              const uint32 hc = hull2( u, v, r.count, ou, ov, nullptr );
              const fp64   ar = hc < 3 ? 0 : std::fabs( area2( ou, ov, hc ) );
              if( m == 1 ) {
                cold_area = ar;
                area_frames += ar > 1e-12;
              }
              if( cold_area > 1e-12 ) {
                area[m] += ar / cold_area;
              }
              if( t > 0 ) {
                fp64 most = 0;
                for( uint32 k = 0; k < r.count; ++k ) {
                  fp64 near_d = 1e300;
                  for( uint32 j = 0; j < prev[m].count; ++j ) {
                    near_d =
                      std::fmin( near_d, len( r.points[k].point_a - prev[m].points[j].point_a ) );
                  }
                  most = std::fmax( most, near_d );
                }
                const fp64 ratio = move > 0 ? most / move : 0;
                jump[m] += ratio;
                big[m] += ratio > 10;
              }
              prev[m] = r;
              for( uint32 k = 0; k < r.count; ++k ) {
                prev_pa[m][k] = to_local( sh, r.points[k].point_a );
                prev_pb[m][k] = to_local( ground, r.points[k].point_b );
              }
            }
            frames += t > 0;
          }
        }
        warm.count             = 0;
        cap_options.warm_reach = ( 0.005 ) / margin;
        arena.pop( arena.pos() - mark );
        std::printf( "%-14s", kind_names[kind] );
        for( int m = 0; m < variants; ++m ) {
          if( m == 0 ) {
            std::printf(
              " | %6.2f %4.1f%% %6s %5s %5.0f", jump[m] / frames, 100.0 * big[m] / frames, "-", "-",
              ns[m] / calls[m]
            );
          } else {
            std::printf(
              " | %6.2f %4.1f%% %6.3f %4.0f%% %5.0f", jump[m] / frames, 100.0 * big[m] / frames,
              area_frames ? area[m] / area_frames : 0.0, 100.0 * fp64( used[m] ) / fp64( calls[m] ),
              ns[m] / calls[m]
            );
          }
        }
        std::printf( "\n" );
      }
      std::printf( "\n" );
    }
    return 0;
  }

  if( argc > 1 && std::strcmp( argv[1], "scene" ) == 0 ) {
    // A scene file of four hull kinds resting on the ground, tilted 1 degree, 1 mm deep, for a
    // renderer (charon) to draw: a frame per manifold and hull, the face manifold's four first,
    // each a close-up from above with its own camera and titled. The hull is see-through, so its
    // contacts with the ground show under it. The file goes to argv[2], or manifold_cap.scene.
    const char *path          = argc > 2 ? argv[2] : "manifold_cap.scene";
    const int   scene_kinds[] = { 1, 2, 5, 6 };
    const vec3  colours[] =
      { vec3( 0.8, 0.18, 0.12 ), vec3( 0.25, 0.3, 0.8 ), vec3( 0.9, 0.55, 0.1 ),
        vec3( 0.2, 0.65, 0.25 ) };
    shape hulls[4];
    for( int i = 0; i < 4; ++i ) {
      const uint32     n = make_points( scene_kinds[i], rng, pts );
      const hull_data *h = make_hull_data( pts, n, arena, scratch ).hull;
      const uint32     face =
        uint32( rng.drand( 0, h->face_count - 1e-9 ) ); // a face turned down, as the resting scene
      quat q   = rotation_onto( h->normals[face], vec3( 0, -1, 0 ) );
      q        = turn( vec3( 1, 0, 0.3 ), 1 * 3.141592653589793 / 180 ) * q;
      hulls[i] = rest( h, q, -4.5 + 3 * i, 0, 0.001 );
    }
    scene_file f;
    set_sun( f, -40, 50 );
    for( int method = 0; method < 2; ++method ) {
      for( int i = 0; i < 4; ++i ) {
        if( method != 0 || i != 0 ) {
          next_frame( f );
        }
        char title[64];
        std::snprintf(
          title, sizeof( title ), "%s: %s", method == 0 ? "face" : "cap", kind_names[scene_kinds[i]]
        );
        set_title( f, title );
        const fp64 x = -4.5 + 3 * i;
        set_frame_camera( f, vec3( x, 3.8, 4.4 ), vec3( x, 0.6, 0 ), 34 );
        add_object( f, ground, vec3( 0.55, 0.55, 0.55 ), false );
        add_object( f, hulls[i], colours[i], true, scene_see_through );
        const manifold_res m = manifold_by( method, hulls[i], ground, scratch, margin );
        add_manifold( f, m, 0.4 );
        std::printf(
          "%-14s %-8s %u points\n", kind_names[scene_kinds[i]], method == 0 ? "face" : "cap",
          m.count
        );
        scratch.reset();
      }
    }
    const col::str text = write_scene_file( f, scratch, arena );
    FILE          *out  = std::fopen( path, "wb" );
    if( out == nullptr ) {
      std::printf( "can't write %s\n", path );
      return 1;
    }
    std::fwrite( text.data, 1, text.size, out );
    std::fclose( out );
    std::printf( "wrote %s, %zu bytes\n", path, text.size );
    return 0;
  }

  if( argc > 1 && std::strcmp( argv[1], "debug" ) == 0 ) {
    const uint32     n   = make_points( 4, rng, pts );
    const hull_data *h   = make_hull_data( pts, n, arena, scratch ).hull;
    quat             q   = rotation_onto( vec3( 0, 0, -1 ), vec3( 0, -1, 0 ) );
    q                    = turn( vec3( 1, 0, 0.3 ), 1 * 3.141592653589793 / 180 ) * q;
    const shape        s = rest( h, q, 0, 0, 0.001 );
    const manifold_res r = cap_run( s, ground, scratch, margin );
    std::printf(
      "n %g %g %g, d %g, count %u\n", r.normal.x, r.normal.y, r.normal.z, r.contact.distance,
      r.count
    );
    for( uint32 k = 0; k < r.count; ++k ) {
      std::printf(
        "  %g %g %g  d %g\n", r.points[k].point_a.x, r.points[k].point_a.y, r.points[k].point_a.z,
        r.points[k].distance
      );
    }
    return 0;
  }

  if( argc > 1 && std::strcmp( argv[1], "profile" ) == 0 ) {
    // The cap's sizes per call; the time per stage is the sampling profiler's (cores pmc).
    const int profile_kinds[] = { 1, 3, 5 };
    for( int kind : profile_kinds ) {
      cap_counts = cap_manifold_counts();
      int calls  = 0;
      for( int hi = 0; hi < 20; ++hi ) {
        const uint32     n = make_points( kind, rng, pts );
        const hull_data *h = make_hull_data( pts, n, arena, scratch ).hull;
        scratch.reset();
        for( int t = 0; t < 200; ++t ) {
          const uint32 fc = uint32( rng.drand( 0, h->face_count - 1e-9 ) );
          const shape s = rest( h, rotation_onto( h->normals[fc], vec3( 0, -1, 0 ) ), 0, 0, 0.001 );
          cap_run( s, ground, scratch, margin );
          scratch.reset();
          ++calls;
        }
        arena.reset();
      }
      const cap_manifold_counts &c = cap_counts;
      std::printf(
        "%-12s cap points %.1f/%.1f, planes %.1f/%.1f, edges %.1f/%.1f, outlines %.1f/%.1f, region "
        "%.1f -> %.1f, candidates %.1f, points %.1f, outline from the ring %.1f%%\n",
        kind_names[kind], c.points_a / calls, c.points_b / calls, c.planes_a / calls,
        c.planes_b / calls, c.edges_a / calls, c.edges_b / calls, c.outline_a / calls,
        c.outline_b / calls, c.region_outlines / calls, c.region_clips / calls,
        c.candidates / calls, c.points / calls, 100 * c.ring_outlines / calls
      );
    }
    // Hull pairs, as the pairs scene makes them: 400 pairs, 10 calls each.
    cap_counts = cap_manifold_counts();
    int calls  = 0;
    for( int t = 0; t < 400; ++t ) {
      const usize     mark = arena.pos();
      const hull_pair hp2  = make_pair( rng, pts, arena, scratch );
      for( int rep = 0; rep < 10; ++rep ) {
        cap_run( hp2.a, hp2.b, scratch, margin );
        scratch.reset();
        ++calls;
      }
      arena.pop( arena.pos() - mark );
    }
    const cap_manifold_counts &c = cap_counts;
    std::printf(
      "%-12s cap points %.1f/%.1f, planes %.1f/%.1f, edges %.1f/%.1f, outlines %.1f/%.1f, region "
      "%.1f -> %.1f, candidates %.1f, points %.1f, planes kept for the clips %.1f\n",
      "hull pairs", c.points_a / calls, c.points_b / calls, c.planes_a / calls, c.planes_b / calls,
      c.edges_a / calls, c.edges_b / calls, c.outline_a / calls, c.outline_b / calls,
      c.region_outlines / calls, c.region_clips / calls, c.candidates / calls, c.points / calls,
      c.planes_kept / calls
    );
    return 0;
  }
  const bool pair_debug = argc > 1 && std::strcmp( argv[1], "pairs" ) == 0;
  // ---- Resting ----
  std::printf(
    "Resting: a hull on a ground box, one face down and tilted, 1 mm deep, margin 1 cm; %d poses\n"
    "per row, a new hull every 20. points = mean count; area = the points' area seen from above\n"
    "over the true contact's (the hull's part within the margin of the ground), mean over poses\n"
    "whose true area is above 1e-6 (higher is better); held = percent of the poses the true\n"
    "contact holds up (centre of mass over it by 1 mm) that the points hold up too (higher is\n"
    "better).\n\n",
    trials
  );
  std::printf( "%-14s %5s |", "kind", "tilt" );
  for( int m = 0; m < method_count; ++m ) {
    std::printf( " %-20s |", method_names[m] );
  }
  std::printf( " true holds\n%-14s %5s |", "", "" );
  for( int m = 0; m < method_count; ++m ) {
    std::printf( " %6s %6s %6s |", "points", "area", "held" );
  }
  std::printf( "\n" );
  for( int kind = 0; kind < kind_count; ++kind ) {
    for( const fp64 tilt : tilts ) {
      fp64             sum_points[method_count] = {}, sum_area[method_count] = {};
      int              area_n = 0, holds = 0, held[method_count] = {};
      const hull_data *h    = nullptr;
      usize            mark = arena.pos();
      for( int t = 0; t < trials; ++t ) {
        if( t % 20 == 0 ) {
          arena.pop( arena.pos() - mark );
          const uint32 n = make_points( kind, rng, pts );
          h              = make_hull_data( pts, n, arena, scratch ).hull;
          scratch.reset();
        }
        const uint32 fc  = uint32( rng.drand( 0, h->face_count - 1e-9 ) );
        quat         q   = rotation_onto( h->normals[fc], vec3( 0, -1, 0 ) );
        const fp64   ang = rng.drand( 0, 6.283185307179586 );
        q = turn( vec3( std::cos( ang ), 0, std::sin( ang ) ), tilt * 3.141592653589793 / 180 ) * q;
        q = turn( vec3( 0, 1, 0 ), rng.drand( 0, 6.283185307179586 ) ) * q;
        const fp64  x = rng.drand( -1, 1 ), z = rng.drand( -1, 1 );
        const shape s = rest( h, q, x, z, 0.001 );
        // The true contact, seen from above.
        uint32 tn = 0;
        for( uint32 v = 0; v < h->vertex_count; ++v ) {
          const vec3 wv = s.position + rotate( hp( *h, v ), q );
          if( wv.y > margin ) {
            continue;
          }
          tu[tn]   = wv.x;
          tv[tn++] = wv.z;
          for( uint32 k = h->vertex_first[v]; k < h->vertex_first[v + 1] && tn < 8000; ++k ) {
            const vec3 xx = s.position + rotate( hp( *h, h->vertex_neighbours[k] ), q );
            if( xx.y > margin ) {
              const fp64 fr = ( margin - wv.y ) / ( xx.y - wv.y );
              tu[tn]        = wv.x + ( xx.x - wv.x ) * fr;
              tv[tn++]      = wv.z + ( xx.z - wv.z ) * fr;
            }
          }
        }
        const uint32 th       = hull2( tu, tv, tn, hu, hv, nullptr );
        const fp64   tarea    = th >= 3 ? area2( hu, hv, th ) : 0;
        const bool   holds_up = inside2( hu, hv, th, s.position.x, s.position.z, 0.001 );
        holds += holds_up;
        area_n += tarea > 1e-6;
        for( int m = 0; m < method_count; ++m ) {
          const manifold_res r = manifold_by( m, s, ground, scratch, margin );
          scratch.reset();
          fp64 mu[4], mv[4], gu[8], gv[8];
          for( uint32 k = 0; k < r.count; ++k ) {
            mu[k] = r.points[k].point_a.x;
            mv[k] = r.points[k].point_a.z;
          }
          const uint32 mh = hull2( mu, mv, r.count, gu, gv, nullptr );
          sum_points[m] += r.count;
          if( tarea > 1e-6 ) {
            sum_area[m] += ( mh >= 3 ? area2( gu, gv, mh ) : 0 ) / tarea;
          }
          if( holds_up && inside2( gu, gv, mh, s.position.x, s.position.z, 0.001 ) ) {
            ++held[m];
          }
        }
      }
      arena.pop( arena.pos() - mark );
      std::printf( "%-14s %5.0f |", kind_names[kind], tilt );
      for( int m = 0; m < method_count; ++m ) {
        std::printf(
          " %6.2f %6.3f %6.1f |", sum_points[m] / trials, area_n ? sum_area[m] / area_n : 0.0,
          holds ? 100.0 * held[m] / holds : 0.0
        );
      }
      std::printf( " %5.0f%%\n", 100.0 * holds / trials );
    }
  }

  // ---- Stable ----
  std::printf(
    "\nStable: a hull rests on the ground 1 mm deep and over 200 frames wobbles by up to 0.5\n"
    "degrees and turns 0.05 degrees per frame about the vertical; 20 hulls per kind. jump = the\n"
    "largest move of a point from one frame to the next (to the nearest point of the frame\n"
    "before), over the largest move of a hull vertex, mean over frames (1 = the points move with\n"
    "the hull, lower is better); big = percent of frames where that ratio is above 10; flicker =\n"
    "percent of frames whose point count differs from the frame before (lower is better).\n\n"
  );
  std::printf( "%-14s |", "kind" );
  for( int m = 0; m < method_count; ++m ) {
    std::printf( " %-22s |", method_names[m] );
  }
  std::printf( "\n%-14s |", "" );
  for( int m = 0; m < method_count; ++m ) {
    std::printf( " %6s %6s %8s |", "jump", "big", "flicker" );
  }
  std::printf( "\n" );
  for( int kind = 0; kind < kind_count; ++kind ) {
    fp64        jump[method_count] = {};
    int         big[method_count] = {}, flick[method_count] = {}, frames = 0;
    const usize mark  = arena.pos();
    const int   hulls = small ? 3 : 20;
    for( int hi = 0; hi < hulls; ++hi ) {
      const uint32     n = make_points( kind, rng, pts );
      const hull_data *h = make_hull_data( pts, n, arena, scratch ).hull;
      scratch.reset();
      const uint32 fc = uint32( rng.drand( 0, h->face_count - 1e-9 ) );
      const quat   q0 = rotation_onto( h->normals[fc], vec3( 0, -1, 0 ) );
      const fp64   a0 = rng.drand( 0, 6.283185307179586 );
      const vec3   wob( std::cos( a0 ), 0, std::sin( a0 ) );
      manifold_res prev[method_count];
      static vec3  pv_prev[4096];
      for( int t = 0; t < 200; ++t ) {
        const fp64  deg  = 3.141592653589793 / 180;
        const quat  q    = turn( vec3( 0, 1, 0 ), 0.05 * deg * t ) *
                           turn( wob, 0.5 * deg * std::sin( 0.07 * t ) ) * q0;
        const shape s    = rest( h, q, 0, 0, 0.001 );
        fp64        move = 0;
        for( uint32 v = 0; v < h->vertex_count; ++v ) {
          const vec3 wv = s.position + rotate( hp( *h, v ), q );
          if( t > 0 ) {
            move = std::fmax( move, len( wv - pv_prev[v] ) );
          }
          pv_prev[v] = wv;
        }
        for( int m = 0; m < method_count; ++m ) {
          const manifold_res r = manifold_by( m, s, ground, scratch, margin );
          scratch.reset();
          if( t > 0 ) {
            fp64 most = 0;
            for( uint32 k = 0; k < r.count; ++k ) {
              fp64 near_d = 1e300;
              for( uint32 j = 0; j < prev[m].count; ++j ) {
                near_d =
                  std::fmin( near_d, len( r.points[k].point_a - prev[m].points[j].point_a ) );
              }
              most = std::fmax( most, near_d );
            }
            const fp64 ratio = move > 0 ? most / move : 0;
            jump[m] += ratio;
            big[m] += ratio > 10;
            flick[m] += r.count != prev[m].count;
          }
          prev[m] = r;
        }
        frames += t > 0;
      }
    }
    arena.pop( arena.pos() - mark );
    std::printf( "%-14s |", kind_names[kind] );
    for( int m = 0; m < method_count; ++m ) {
      std::printf(
        " %6.2f %5.1f%% %7.1f%% |", jump[m] / frames, 100.0 * big[m] / frames,
        100.0 * flick[m] / frames
      );
    }
    std::printf( "\n" );
  }

  // ---- Pairs ----
  std::printf(
    "\nPairs: two random hulls of the kinds above in random poses, 2 mm into each other, %d "
    "pairs.\n"
    "points = mean count; area = the points' area on the contact plane over the library's, mean\n"
    "over the pairs whose library area is above 1e-3; less / more = percent of those under half /\n"
    "over twice the library's; out = percent of points whose exact gap is more than 1e-6 beyond\n"
    "the margin (they are not in contact; lower is better); depth = mean and largest |distance -\n"
    "exact gap| over the points (lower is better); swap = percent of pairs where convex_manifold( "
    "b, a )\n"
    "gives other points than convex_manifold( a, b ) (lower is better).\n\n",
    trials * 3
  );
  {
    fp64 sum_points[method_count] = {}, sum_area[method_count] = {}, depth_sum[method_count] = {},
         depth_max[method_count] = {};
    int  area_n = 0, less[method_count] = {}, more[method_count] = {}, out[method_count] = {},
         point_n[method_count] = {}, swapped[method_count] = {};
    for( int t = 0; t < trials * 3; ++t ) {
      const usize      mark = arena.pos();
      const int        ka   = int( rng.drand( 0, kind_count - 1e-9 ) );
      const int        kb   = int( rng.drand( 0, kind_count - 1e-9 ) );
      uint32           n    = make_points( ka, rng, pts );
      const hull_data *ha   = make_hull_data( pts, n, arena, scratch ).hull;
      n                     = make_points( kb, rng, pts );
      const hull_data *hb   = make_hull_data( pts, n, arena, scratch ).hull;
      scratch.reset();
      const shape a   = make_hull( vec3( 0, 0, 0 ), random_rotation( rng ), ha );
      const vec3  dir = random_unit( rng );
      shape       b   = make_hull( dir * 3, random_rotation( rng ), hb );
      for( int it = 0; it < 6; ++it ) {
        const contact_res ci = gjk_epa_contact( a, b, scratch, 0 );
        scratch.reset();
        const fp64 along = dot( ci.normal, dir ) * -1;
        const fp64 step =
          ( ci.distance + 0.002 ) / ( std::fabs( along ) > 0.2 ? std::fabs( along ) : 0.2 );
        b = make_hull( b.position - dir * step, b.rotation, hb );
      }
      fp64 area[method_count];
      for( int m = 0; m < method_count; ++m ) {
        const manifold_res r = manifold_by( m, a, b, scratch, margin );
        scratch.reset();
        const manifold_res rs = manifold_by( m, b, a, scratch, margin );
        scratch.reset();
        const frame f = make_frame( r.contact.point_b, r.normal );
        fp64        mu[4], mv[4], gu[8], gv[8];
        for( uint32 k = 0; k < r.count; ++k ) {
          mu[k] = dot( r.points[k].point_a - f.o, f.e1 );
          mv[k] = dot( r.points[k].point_a - f.o, f.e2 );
          // The exact gap along the normal at the point's place on the contact plane.
          const fp64 ex =
            surface( a, f, mu[k], mv[k], true ) - surface( b, f, mu[k], mv[k], false );
          const fp64 de = std::fabs( r.points[k].distance - ex );
          if( ex > -1e200 && ex < 1e200 ) {
            out[m] += ex > margin + 1e-6;
            depth_sum[m] += de;
            depth_max[m] = std::fmax( depth_max[m], de );
            ++point_n[m];
          }
        }
        const uint32 mh = hull2( mu, mv, r.count, gu, gv, nullptr );
        area[m]         = mh >= 3 ? std::fabs( area2( gu, gv, mh ) ) : 0;
        sum_points[m] += r.count;
        bool same = r.count == rs.count;
        for( uint32 k = 0; same && k < r.count; ++k ) {
          bool found = false;
          for( uint32 j = 0; j < rs.count; ++j ) {
            found = found || len( r.points[k].point_a - rs.points[j].point_b ) < 1e-7;
          }
          same = found;
        }
        swapped[m] += !same;
      }
      if( pair_debug && area[0] > 1e-3 && area[1] < 0.5 * area[0] ) {
        const manifold_res r1 = cap_run( a, b, scratch, margin );
        scratch.reset();
        const manifold_res r0 = convex_manifold( a, b, scratch, margin );
        scratch.reset();
        std::printf(
          "kinds %d %d, areas %g %g, normal %g %g %g / %g %g %g\n", ka, kb, area[0], area[1],
          r0.normal.x, r0.normal.y, r0.normal.z, r1.normal.x, r1.normal.y, r1.normal.z
        );
        const frame f = make_frame( r1.contact.point_b, r1.normal );
        for( uint32 k = 0; k < r0.count; ++k ) {
          std::printf(
            "  lib uv %g %g d %g\n", dot( r0.points[k].point_a - f.o, f.e1 ),
            dot( r0.points[k].point_a - f.o, f.e2 ), r0.points[k].distance
          );
        }
        for( uint32 k = 0; k < r1.count; ++k ) {
          std::printf(
            "  cap uv %g %g d %g\n", dot( r1.points[k].point_a - f.o, f.e1 ),
            dot( r1.points[k].point_a - f.o, f.e2 ), r1.points[k].distance
          );
        }
        return 0;
      }
      if( area[0] > 1e-3 ) {
        ++area_n;
        for( int m = 0; m < method_count; ++m ) {
          sum_area[m] += area[m] / area[0];
          less[m] += area[m] < 0.5 * area[0];
          more[m] += area[m] > 2 * area[0];
        }
      }
      arena.pop( arena.pos() - mark );
    }
    for( int m = 0; m < method_count; ++m ) {
      std::printf(
        "  %-8s points %.2f, area %.3f, less %4.1f%%, more %4.1f%%, out %5.2f%%, depth %.2e / "
        "%.2e, swap %4.1f%%\n",
        method_names[m], sum_points[m] / ( trials * 3 ), area_n ? sum_area[m] / area_n : 0.0,
        area_n ? 100.0 * less[m] / area_n : 0.0, area_n ? 100.0 * more[m] / area_n : 0.0,
        point_n[m] ? 100.0 * out[m] / point_n[m] : 0.0,
        point_n[m] ? depth_sum[m] / point_n[m] : 0.0, depth_max[m],
        100.0 * swapped[m] / ( trials * 3 )
      );
    }
  }

  // ---- Cost ----
  std::printf(
    "\nCost: ns per manifold, a hull on the ground 1 mm deep, 400 poses per row, the fastest of\n"
    "20 runs; lower is better. ratio = cap / library, above 1 = slower.\n\n"
  );
  std::printf( "%-14s %5s", "kind", "tilt" );
  for( int m = 0; m < method_count; ++m ) {
    std::printf( " %9s", method_names[m] );
  }
  std::printf( "\n" );
  for( int kind = 0; kind < kind_count; ++kind ) {
    for( const fp64 tilt : { 0.0, 3.0 } ) {
      const usize      mark = arena.pos();
      static shape     poses[400];
      const hull_data *h = nullptr;
      for( int t = 0; t < 400; ++t ) {
        if( t % 20 == 0 ) {
          const uint32 n = make_points( kind, rng, pts );
          h              = make_hull_data( pts, n, arena, scratch ).hull;
          scratch.reset();
        }
        const uint32 fc  = uint32( rng.drand( 0, h->face_count - 1e-9 ) );
        quat         q   = rotation_onto( h->normals[fc], vec3( 0, -1, 0 ) );
        const fp64   ang = rng.drand( 0, 6.283185307179586 );
        q = turn( vec3( std::cos( ang ), 0, std::sin( ang ) ), tilt * 3.141592653589793 / 180 ) * q;
        poses[t] = rest( h, q, 0, 0, 0.001 );
      }
      fp64   ns[method_count];
      uint32 sink = 0;
      for( int m = 0; m < method_count; ++m ) {
        fp64 best = 1e300;
        for( int rep = 0; rep < ( small ? 2 : 20 ); ++rep ) {
          const int64 t0 = os::ticks();
          for( int t = 0; t < 400; ++t ) {
            sink += manifold_by( m, poses[t], ground, scratch, margin ).count;
            scratch.reset();
          }
          const fp64 e = fp64( os::ticks() - t0 ) * os::tick_seconds() * 1e9 / 400;
          best         = e < best ? e : best;
        }
        ns[m] = best;
      }
      std::printf( "%-14s %5.0f", kind_names[kind], tilt );
      for( int m = 0; m < method_count; ++m ) {
        std::printf( " %9.0f", ns[m] );
      }
      std::printf( "%s\n", sink == 0 ? " " : "" );
      arena.pop( arena.pos() - mark );
    }
  }
  std::printf(
    "\nCost of hull pairs: ns per manifold, two random hulls 2 mm into each other as in the pairs\n"
    "scene, 400 pairs, the fastest of 20 runs; lower is better.\n\n%-14s",
    ""
  );
  for( int m = 0; m < method_count; ++m ) {
    std::printf( " %9s", method_names[m] );
  }
  std::printf( "\n" );
  {
    const usize      mark = arena.pos();
    static hull_pair pairs[400];
    for( int t = 0; t < 400; ++t ) {
      pairs[t] = make_pair( rng, pts, arena, scratch );
    }
    uint32 sink = 0;
    std::printf( "%-14s", "hull pairs" );
    for( int m = 0; m < method_count; ++m ) {
      fp64 best = 1e300;
      for( int rep = 0; rep < ( small ? 2 : 20 ); ++rep ) {
        const int64 t0 = os::ticks();
        for( int t = 0; t < 400; ++t ) {
          sink += manifold_by( m, pairs[t].a, pairs[t].b, scratch, margin ).count;
          scratch.reset();
        }
        const fp64 e = fp64( os::ticks() - t0 ) * os::tick_seconds() * 1e9 / 400;
        best         = e < best ? e : best;
      }
      std::printf( " %9.0f", best );
    }
    std::printf( "%s\n", sink == 0 ? " " : "" );
    arena.pop( arena.pos() - mark );
  }
  return 0;
}
