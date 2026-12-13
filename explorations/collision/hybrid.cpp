// MPR first, GJK or EPA only when needed: a depth query that ends in MPR when the shapes are
// apart and hands MPR's state over when they overlap, on the thesis's shapes.
//
// MPR runs on the cores, not the rounded shapes. The shapes are the cores widened by the sum of
// the radii r, so they intersect when the cores come within r. Every time MPR finds the origin
// outside the cores, it is through a support point v of the cores' difference in some unit
// direction n: h = dot( v, n ) < 0. That also proves the rounded shapes apart when h < -r, the
// only place the radii enter. So MPR ends in one of three ways:
//   inside  the origin is in the tetrahedron of MPR's interior point v0 (the centres'
//           difference) and its portal: a polytope of core points around the origin, which is
//           all EPA needs to start, on the cores; the depth is EPA's plus r;
//   far     h < -r: the shapes are apart, no contact;
//   near    the cores are apart but maybe within r (or MPR couldn't decide): GJK on the cores,
//           from MPR's last direction, gives the distance; the depth is r minus it.
// Shapes without radius only reach "near" when they touch.
//
// The query returns whether the shapes intersect and, if so, the depth, normal and points; no
// distance when they are apart. A caller that needs the distance gains nothing from MPR and
// should call contact().
//
// Timed over the same pairs, ns per query (the fastest of `runs` passes):
//   intersection   gjk_int   intersect( a, b )
//                  mpr_int   mpr_intersect( a, b ): MPR on the rounded shapes
//                  mpr_core  MPR on the cores as above, GJK in its intersect mode when near
//   depth          contact   contact( a, b, scratch, 0 ): GJK distance, EPA when cores overlap
//                  mpr_pen   mpr_penetration: MPR's depth along its portal (an estimate)
//                  mpr+cont  mpr_intersect, then contact() from scratch when they intersect
//                  hybrid    the query above
// Checks: dis, how often mpr_core or hybrid disagree with GJK on intersection (should be 0);
// err, the largest difference of hybrid's depth from contact's (shapes about 1 across); and
// the share of hybrid queries that end in MPR (far), GJK (near) and EPA (inside).
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;
namespace gh = styx::geometric::helpers;

const int pairs_per_row = 4000;
const int rows          = 11;
const int runs          = 5;

static quat random_rotation( xor_shift::Rng32 &rng ) {
  quat q;
  do {
    q = quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
  } while( dot( q, q ) > 1 || dot( q, q ) < 1e-6 );
  return norm( q );
}

static vec3 random_unit( xor_shift::Rng32 &rng ) {
  vec3 v;
  do {
    v = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
  } while( len( v ) > 1 || len( v ) < 0.1 );
  return v / len( v );
}

static shape make_kind( int kind, const quat &q, const hull_data *hull ) {
  const vec3 o( 0, 0, 0 );
  switch( kind ) {
    case 0: {
      return make_box( o, q, vec3( 0.5, 0.4, 0.3 ) );
    } break;
    case 1: {
      return make_ellipsoid( o, q, vec3( 0.6, 0.4, 0.3 ) );
    } break;
    case 2: {
      return make_box( o, q, vec3( 0.4, 0.3, 0.2 ), 0.1 );
    } break;
    case 3: {
      return make_hull( o, q, hull );
    } break;
  }
  return make_frustum( o, q, 1.0, 0.5, 0.0 );
}

// How core MPR ends.
enum mpr_end { end_inside, end_far, end_near };

struct mpr_out {
  mpr_end       end;
  gh::mpr_state s;      // end_inside: v[0..3] is the tetrahedron around the origin
  vec3          normal; // end_far, end_near: the last direction, away from the cores' difference
};

// Whether a support point v in direction n (any length) proves the rounded shapes apart.
static bool far_apart( const gh::gjk_vertex &v, const vec3 &n, fp64 r ) {
  return dot( v.w, n ) < -r * len( n );
}

// MPR on the cores a, b with the radii r: gh::mpr_discover and the refinement of
// gh::mpr_intersect, where every "the origin is outside" also asks whether it is further than r.
static mpr_out mpr_core( const gh::gjk_shape &a, const gh::gjk_shape &b, fp64 r ) {
  mpr_out        o;
  gh::mpr_state &s = o.s;
  s.iterations     = 0;
  s.v[0].a         = a.position;
  s.v[0].b         = b.position;
  s.v[0].w         = a.position - b.position;
  const fp64 size  = len( a.position ) + len( b.position ) + 1;
  s.eps            = 64 * DBL_EPSILON * size;
  if( len( s.v[0].w ) <= s.eps ) {
    s.v[0].w = vec3( 16 * s.eps, 0, 0 ); // the centres coincide: a nearby interior point
  }
  auto outside = [&]( const gh::gjk_vertex &v, const vec3 &n ) {
    o.normal = n;
    o.end    = far_apart( v, n, r ) ? end_far : end_near;
    return o;
  };

  // Discovery.
  vec3 n = -s.v[0].w;
  s.v[1] = gh::mpr_support( a, b, n );
  if( dot( s.v[1].w, n ) <= 0 ) {
    return outside( s.v[1], n );
  }
  n = cross( s.v[0].w, s.v[1].w );
  if( len( n ) <= s.eps * len( s.v[1].w - s.v[0].w ) ) {
    o.normal = -s.v[0].w;
    o.end    = end_near; // the origin on the segment v0 v1: left to GJK (rare)
    return o;
  }
  s.v[2] = gh::mpr_support( a, b, n );
  if( dot( s.v[2].w, n ) <= 0 ) {
    return outside( s.v[2], n ); // the plane through v0, v1 and the origin has the cores behind
  }
  n = cross( s.v[1].w - s.v[0].w, s.v[2].w - s.v[0].w );
  if( dot( n, s.v[0].w ) > 0 ) {
    const gh::gjk_vertex t = s.v[1];
    s.v[1]                 = s.v[2];
    s.v[2]                 = t;
    n                      = -n;
  }
  for( ;; ) {
    if( s.iterations == gh::mpr_max_iterations ) {
      o.normal = n;
      o.end    = end_near;
      return o;
    }
    ++s.iterations;
    s.v[3] = gh::mpr_support( a, b, n );
    if( dot( s.v[3].w, n ) <= 0 ) {
      return outside( s.v[3], n );
    }
    if( dot( cross( s.v[1].w, s.v[3].w ), s.v[0].w ) < 0 ) {
      s.v[2] = s.v[3];
    } else if( dot( cross( s.v[3].w, s.v[2].w ), s.v[0].w ) < 0 ) {
      s.v[1] = s.v[3];
    } else {
      break; // a portal
    }
    n = cross( s.v[1].w - s.v[0].w, s.v[2].w - s.v[0].w );
  }

  // Refinement.
  for( ;; ) {
    n = gh::mpr_portal_normal( s );
    if( dot( s.v[1].w, n ) >= 0 ) {
      o.end    = end_inside;
      o.normal = n;
      return o;
    }
    if( s.iterations == gh::mpr_max_iterations ) {
      o.normal = n;
      o.end    = end_near;
      return o;
    }
    ++s.iterations;
    const gh::gjk_vertex v4 = gh::mpr_support( a, b, n );
    const fp64           l  = len( n );
    if( dot( v4.w, n ) < 0 || l == 0 || gh::mpr_reached( s, v4, n / l ) ) {
      return outside( v4, n ); // the support plane, or the boundary, leaves the origin out
    }
    gh::mpr_expand( s, v4 );
  }
}

static bool mpr_core_intersect( const shape &a, const shape &b ) {
  const gh::gjk_shape sa = gh::gjk_prepare( a );
  const gh::gjk_shape sb = gh::gjk_prepare( b );
  const fp64          r  = a.core.radius + b.core.radius;
  const mpr_out       m  = mpr_core( sa, sb, r );
  if( m.end != end_near ) {
    return m.end == end_inside;
  }
  return gh::gjk( sa, sb, -m.normal, r ).intersect;
}

struct depth_res {
  bool    intersect;
  mpr_end end;
  uint32  epa_iterations;
  fp64    depth;   // > 0 when they intersect
  vec3    normal;  // from B towards A
  vec3    point_a; // A's deepest point inside B, and B's inside A
  vec3    point_b;
};

// The depth query: MPR on the cores; far: done; inside: EPA from MPR's tetrahedron; near: GJK.
static depth_res hybrid( const shape &a, const shape &b, mem::arena_ref scratch ) {
  depth_res r;
  std::memset( &r, 0, sizeof r );
  const gh::gjk_shape sa = gh::gjk_prepare( a );
  const gh::gjk_shape sb = gh::gjk_prepare( b );
  const fp64          ra = a.core.radius;
  const fp64          rb = b.core.radius;
  const mpr_out       m  = mpr_core( sa, sb, ra + rb );
  r.end                  = m.end;
  if( m.end == end_far ) {
    return r;
  }
  gh::gjk_run run;
  if( m.end == end_inside ) {
    std::memset( &run, 0, sizeof run );
    run.deep  = true;
    run.count = 4;
    for( int k = 0; k < 4; ++k ) {
      run.simplex[k] = m.s.v[k];
    }
  } else {
    run = gh::gjk( sa, sb, -m.normal, -1.0 );
    if( !run.deep ) {
      const fp64 d = len( run.v );
      if( d > ra + rb ) {
        return r; // within reach of MPR's test but apart
      }
      r.intersect = true;
      r.depth     = ra + rb - d;
      r.normal    = run.v / d;
      r.point_a   = run.point_a - r.normal * ra;
      r.point_b   = run.point_b + r.normal * rb;
      return r;
    }
  }
  const gh::epa_res e = gh::epa( sa, sb, run, a.position - b.position, scratch );
  r.intersect         = true;
  r.epa_iterations    = e.iterations;
  r.depth             = e.depth + ra + rb;
  r.normal            = e.normal;
  r.point_a           = e.point_a - r.normal * ra;
  r.point_b           = e.point_b + r.normal * rb;
  return r;
}

// mpr_intersect, then contact() from scratch when they intersect.
static fp64 mpr_then_contact( const shape &a, const shape &b, mem::arena_ref scratch ) {
  if( !mpr_intersect( a, b ) ) {
    return 0;
  }
  return -contact( a, b, scratch, 0.0 ).distance;
}

volatile double g_sink;

int main() {
  mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 26 );
  mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 26 );
  xor_shift::Rng32   rng( 2010 );

  vec3 pts[50];
  for( int i = 0; i < 50; ++i ) {
    pts[i] = random_unit( rng ) * rng.drand( 0.2, 0.5 );
  }
  const hull_data *hull = make_hull_data( pts, 50, arena, arena );

  static shape xs[pairs_per_row], ys[pairs_per_row];
  std::printf( "ns per query, fastest of %d passes, lower is better.\n\n", runs );
  std::printf(
    "%5s %6s | %7s %7s %8s | %7s %7s %8s %7s | %3s %7s | %4s %4s %4s\n", "dist", "inside",
    "gjk_int", "mpr_int", "mpr_core", "contact", "mpr_pen", "mpr+cont", "hybrid", "dis", "err",
    "far", "near", "epa"
  );

  for( int row = 0; row < rows; ++row ) {
    const fp64 dist = 1.5 * row / ( rows - 1 );
    for( int i = 0; i < pairs_per_row; ++i ) {
      xs[i]          = make_kind( i % 5, random_rotation( rng ), hull );
      ys[i]          = make_kind( ( i / 5 ) % 5, random_rotation( rng ), hull );
      ys[i].position = random_unit( rng ) * dist;
    }

    int    inside = 0, dis = 0, ends[3] = { 0, 0, 0 };
    double err = 0;
    for( int i = 0; i < pairs_per_row; ++i ) {
      const bool        g = intersect( xs[i], ys[i] );
      const contact_res c = contact( xs[i], ys[i], scratch, 0.0 );
      const depth_res   h = hybrid( xs[i], ys[i], scratch );
      inside += g;
      dis += ( mpr_core_intersect( xs[i], ys[i] ) != g ) + ( h.intersect != g );
      ++ends[h.end];
      if( h.intersect && c.distance <= 0 ) {
        const double e = std::fabs( h.depth + c.distance );
        err            = e > err ? e : err;
      }
    }

    double ns[7];
    for( int k = 0; k < 7; ++k ) {
      double best = 1e30;
      for( int run = 0; run < runs; ++run ) {
        double     acc = 0;
        const auto t0  = std::chrono::steady_clock::now();
        for( int i = 0; i < pairs_per_row; ++i ) {
          switch( k ) {
            case 0: {
              acc += intersect( xs[i], ys[i] );
            } break;
            case 1: {
              acc += mpr_intersect( xs[i], ys[i] );
            } break;
            case 2: {
              acc += mpr_core_intersect( xs[i], ys[i] );
            } break;
            case 3: {
              acc += contact( xs[i], ys[i], scratch, 0.0 ).distance;
            } break;
            case 4: {
              acc += mpr_penetration( xs[i], ys[i] ).distance;
            } break;
            case 5: {
              acc += mpr_then_contact( xs[i], ys[i], scratch );
            } break;
            case 6: {
              acc += hybrid( xs[i], ys[i], scratch ).depth;
            } break;
          }
        }
        const double t =
          std::chrono::duration<double, std::nano>( std::chrono::steady_clock::now() - t0 )
            .count() /
          pairs_per_row;
        best   = t < best ? t : best;
        g_sink = acc;
      }
      ns[k] = best;
    }
    std::printf(
      "%5.2f %6.3f | %7.0f %7.0f %8.0f | %7.0f %7.0f %8.0f %7.0f | %3d %7.1e | %4.0f %4.0f %4.0f\n",
      dist, double( inside ) / pairs_per_row, ns[0], ns[1], ns[2], ns[3], ns[4], ns[5], ns[6], dis,
      err, 100.0 * ends[end_far] / pairs_per_row, 100.0 * ends[end_near] / pairs_per_row,
      100.0 * ends[end_inside] / pairs_per_row
    );
  }
  std::printf( "\nfar, near, epa: %% of hybrid queries ending in MPR, GJK and EPA.\n" );
  return 0;
}
