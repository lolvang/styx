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
// should call gjk_epa_contact().
//
// Timed over the same pairs, ns per query (the fastest of `runs` passes):
//   intersection   gjk_int   gjk_intersect( a, b )
//                  lib_int   intersect( a, b ), the library's MPR-first test
//                  mpr_sw    MPR on the cores, switching to the rounded shapes where it can't tell
//                  mpr_int   mpr_intersect( a, b ): MPR on the rounded shapes
//                  mpr_core  MPR on the cores as above, GJK in its intersect mode when near
//   depth          contact   gjk_epa_contact( a, b, scratch, 0 ): GJK distance, EPA when the
//                            cores overlap
//                  mpr_pen   mpr_penetration: MPR's depth along its portal (an estimate)
//                  mpr+cont  mpr_intersect, then gjk_epa_contact() from scratch when they
//                            intersect
//                  hybrid    the query above
//                  lib       contact(), the library's version of it
// Checks: dis, how often mpr_core or hybrid disagree with GJK on intersection (should be 0);
// err, the largest difference of hybrid's depth from gjk_epa_contact's (shapes about 1 across); and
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

// Volume cores with large radii, against each other.
static shape make_round_kind( int kind, const quat &q, const hull_data *hull, fp64 scale ) {
  const vec3 o( 0, 0, 0 );
  switch( kind ) {
    case 0: {
      return make_box( o, q, vec3( 0.3, 0.2, 0.15 ), 0.2 * scale );
    } break;
    case 1: {
      return make_cylinder( o, q, 0.25, 0.2, 0.15 * scale );
    } break;
    case 2: {
      return make_hull( o, q, hull, 0.15 * scale );
    } break;
  }
  return make_frustum( o, q, 0.7, 0.35, 0.0, 0.15 * scale );
}

// How core MPR ends.
enum mpr_end { end_inside, end_far, end_near };

struct mpr_out {
  mpr_end        end;
  gh::mpr_state  s;       // end_inside: v[0..3] is the tetrahedron around the origin
  vec3           normal;  // end_far, end_near: the last direction, away from the cores' difference
  gh::gjk_vertex seed[4]; // end_near: the support points MPR found, to start GJK from
  uint32         seeds;
};

// Whether a support point v in direction n (any length) proves the rounded shapes apart: its
// support value is below minus the part of the radii MPR has not already grown by.
static bool far_apart( const gh::gjk_vertex &v, const vec3 &n, fp64 r ) {
  return dot( v.w, n ) < -r * len( n );
}

// The support point of the cores' difference in direction d, grown by `inner` of the radii:
// a and b stay the cores' points, w is a - b + inner * d / |d|, so every vertex MPR keeps
// carries the core points GJK and EPA need.
static gh::gjk_vertex grown_support(
  const gh::gjk_shape &a, const gh::gjk_shape &b, const vec3 &d, fp64 inner
) {
  gh::gjk_vertex v = gh::minkowski_support( a, b, d );
  if( inner > 0 ) {
    const fp64 l = len( d );
    if( l > 0 ) {
      v.w += d * ( inner / l );
    }
  }
  return v;
}

// The core vertex of one MPR kept: w back to a - b.
static gh::gjk_vertex core_of( const gh::gjk_vertex &v ) {
  gh::gjk_vertex c = v;
  c.w              = v.a - v.b;
  return c;
}

// MPR on the cores a, b grown by `inner` of the radii r (0: the cores, r: the rounded shapes):
// gh::mpr_discover and the refinement of gh::mpr_intersect, where every "the origin is outside"
// also asks whether it is further than the rest of the radii, r - inner. The seeds are core
// vertices; with inner > 0, s.v keeps the grown w (core_of turns them back).
static mpr_out mpr_core( const gh::gjk_shape &a, const gh::gjk_shape &b, fp64 r, fp64 inner ) {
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
  // The origin is outside the cores, shown by support point v in direction n; the support
  // points so far, s.v[1 .. last] and v, are GJK's starting simplex if it is near.
  auto outside = [&]( const gh::gjk_vertex &v, const vec3 &n, uint32 last ) {
    o.normal = n;
    o.end    = far_apart( v, n, r - inner ) ? end_far : end_near;
    o.seeds  = 0;
    for( uint32 k = 1; k <= last; ++k ) {
      o.seed[o.seeds++] = core_of( s.v[k] );
    }
    if( last < 3 || &v != &s.v[3] ) {
      o.seed[o.seeds++] = core_of( v );
    }
    return o;
  };
  // Near without a support point that decided it (the origin on the ray, the iteration limit).
  auto undecided = [&]( const vec3 &n, uint32 last ) {
    o.normal = n;
    o.end    = end_near;
    o.seeds  = 0;
    for( uint32 k = 1; k <= last; ++k ) {
      o.seed[o.seeds++] = core_of( s.v[k] );
    }
    return o;
  };

  // Discovery.
  vec3 n = -s.v[0].w;
  s.v[1] = grown_support( a, b, n, inner );
  if( dot( s.v[1].w, n ) <= 0 ) {
    return outside( s.v[1], n, 0 );
  }
  n = cross( s.v[0].w, s.v[1].w );
  if( len( n ) <= s.eps * len( s.v[1].w - s.v[0].w ) ) {
    return undecided( -s.v[0].w, 1 ); // the origin on the segment v0 v1: left to GJK (rare)
  }
  s.v[2] = grown_support( a, b, n, inner );
  if( dot( s.v[2].w, n ) <= 0 ) {
    return outside( s.v[2], n, 1 ); // the plane through v0, v1 and the origin: the cores behind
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
      return undecided( n, 2 );
    }
    ++s.iterations;
    s.v[3] = grown_support( a, b, n, inner );
    if( dot( s.v[3].w, n ) <= 0 ) {
      return outside( s.v[3], n, 3 );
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
      return undecided( n, 3 );
    }
    ++s.iterations;
    const gh::gjk_vertex v4 = grown_support( a, b, n, inner );
    const fp64           l  = len( n );
    if( dot( v4.w, n ) < 0 || l == 0 || gh::mpr_reached( s, v4, n / l ) ) {
      return outside( v4, n, 3 ); // the support plane, or the boundary, leaves the origin out
    }
    gh::mpr_expand( s, v4 );
  }
}

static bool mpr_core_intersect( const shape &a, const shape &b ) {
  const gh::gjk_shape sa = gh::gjk_prepare( a );
  const gh::gjk_shape sb = gh::gjk_prepare( b );
  const fp64          r  = a.core.radius + b.core.radius;
  const mpr_out       m  = ::mpr_core( sa, sb, r, 0 );
  if( m.end != end_near ) {
    return m.end == end_inside;
  }
  return gh::gjk_seeded( sa, sb, m.seed, m.seeds, r, 0 ).intersect;
}

// The owner's variant of mpr_intersect: MPR on the cores, and where that can't tell (the cores
// apart but within the radii, flat cores, the origin on the ray) it carries on with the rounded
// shapes' support points instead of handing over to GJK. The portal it has stays: core points lie
// inside the rounded difference, so the inside test (a tetrahedron of points inside) and the
// outside test (a support plane of the rounded difference) stay exact. Problems in discovery
// before there is a portal start discovery again on the rounded shapes. g_switched counts the
// queries that switched, g_after their MPR iterations after the switch.
static long g_switched = 0, g_after = 0, g_switch_gjk = 0;

static bool mpr_switch_intersect( const shape &a, const shape &b ) {
  const gh::gjk_shape sa = gh::gjk_prepare( a );
  const gh::gjk_shape sb = gh::gjk_prepare( b );
  const fp64          r  = a.core.radius + b.core.radius;
  gh::mpr_state       s;
  s.iterations       = 0;
  s.v[0].a           = sa.position;
  s.v[0].b           = sb.position;
  s.v[0].w           = sa.position - sb.position;
  const fp64 size    = len( sa.position ) + len( sb.position ) + 1;
  s.eps              = 64 * DBL_EPSILON * size;
  const bool centred = len( s.v[0].w ) <= s.eps;
  if( centred ) {
    s.v[0].w = vec3( 16 * s.eps, 0, 0 );
  }
  fp64   grow   = 0;
  uint32 at     = 0; // s.iterations when it switched
  auto   to_gjk = [&]() {
    ++g_switch_gjk;
    return gjk_intersect( a, b );
  };
  // Switches to the rounded shapes; false when it already has (nothing more to switch to).
  auto do_grow = [&]() {
    if( grow > 0 || r == 0 ) {
      return false;
    }
    grow = r;
    at   = s.iterations;
    ++g_switched;
    return true;
  };
  auto done = [&]( bool res ) {
    if( grow > 0 ) {
      g_after += s.iterations - at;
    }
    return res;
  };

  // Discovery; a second pass on the rounded shapes when the first can't tell.
  vec3 n;
  for( ;; ) {
    n      = -s.v[0].w;
    s.v[1] = grown_support( sa, sb, n, grow );
    if( dot( s.v[1].w, n ) <= 0 ) {
      if( !far_apart( s.v[1], n, r - grow ) && !centred && do_grow() ) {
        continue;
      }
      return done( centred && grow == 0 ? to_gjk() : false );
    }
    n = cross( s.v[0].w, s.v[1].w );
    if( len( n ) <= s.eps * len( s.v[1].w - s.v[0].w ) ) {
      if( do_grow() ) {
        continue;
      }
      return done( to_gjk() ); // the origin on the ray (rare)
    }
    s.v[2] = grown_support( sa, sb, n, grow );
    if( dot( s.v[2].w, n ) <= s.eps * len( n ) ) {
      if( far_apart( s.v[2], n, r - grow ) ) {
        return done( false );
      }
      if( do_grow() ) {
        continue;
      }
      const gh::gjk_vertex o = grown_support( sa, sb, -n, grow );
      if( dot( o.w, -n ) <= s.eps * len( n ) && dot( s.v[2].w, n ) >= -s.eps * len( n ) ) {
        return done( to_gjk() ); // flat in that plane
      }
      return done( false );
    }
    break;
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
      return done( to_gjk() );
    }
    ++s.iterations;
    s.v[3] = grown_support( sa, sb, n, grow );
    if( dot( s.v[3].w, n ) <= s.eps * len( n ) ) {
      if( far_apart( s.v[3], n, r - grow ) || !do_grow() ) {
        return done( false );
      }
      s.v[3] = grown_support( sa, sb, n, grow ); // the same direction on the rounded shapes
      if( dot( s.v[3].w, n ) <= s.eps * len( n ) ) {
        return done( false );
      }
    }
    if( dot( cross( s.v[1].w, s.v[3].w ), s.v[0].w ) < 0 ) {
      s.v[2] = s.v[3];
    } else if( dot( cross( s.v[3].w, s.v[2].w ), s.v[0].w ) < 0 ) {
      s.v[1] = s.v[3];
    } else {
      break;
    }
    n = cross( s.v[1].w - s.v[0].w, s.v[2].w - s.v[0].w );
  }

  // Refinement.
  for( ;; ) {
    n = gh::mpr_portal_normal( s );
    if( dot( s.v[1].w, n ) >= 0 ) {
      return done( true );
    }
    if( s.iterations == gh::mpr_max_iterations ) {
      return done( to_gjk() );
    }
    ++s.iterations;
    gh::gjk_vertex v4 = grown_support( sa, sb, n, grow );
    const fp64     l  = len( n );
    if( dot( v4.w, n ) < 0 || l == 0 || gh::mpr_reached( s, v4, n / l ) ) {
      if( l == 0 || far_apart( v4, n, r - grow ) || !do_grow() ) {
        return done( false );
      }
      v4 = grown_support( sa, sb, n, grow );
      if( dot( v4.w, n ) < 0 || gh::mpr_reached( s, v4, n / l ) ) {
        return done( false );
      }
    }
    gh::mpr_expand( s, v4 );
  }
}

struct depth_res {
  bool    intersect;
  mpr_end end;
  uint32  gjk_iterations;
  uint32  epa_iterations;
  fp64    depth;   // > 0 when they intersect
  vec3    normal;  // from B towards A
  vec3    point_a; // A's deepest point inside B, and B's inside A
  vec3    point_b;
};

// What MPR runs on in the hybrid.
enum mpr_on {
  on_cores,   // the cores; the radii enter only in the far test
  on_split,   // the cores grown by each radius beyond the margin; the margin is the near band
  on_rounded, // the rounded shapes: the far test is exact, nothing is near
};

// The depth query: MPR on the cores; far: done; inside: EPA from MPR's tetrahedron; near: GJK,
// started from MPR's support points (warm) or from MPR's last direction alone (cold). The
// margin as in gjk_epa_contact(). With MPR on grown cores (on_split, on_rounded), "inside" proves
// only the grown shapes overlap: EPA starts from MPR's tetrahedron when its core points still hold
// the origin, and otherwise GJK on the cores, seeded with them, decides.
static depth_res hybrid(
  const shape &a0, const shape &b0, mem::arena_ref scratch, fp64 margin, bool warm,
  mpr_on on = on_cores
) {
  depth_res r;
  std::memset( &r, 0, sizeof r );
  const shape         a     = gh::contact_shape( a0, margin );
  const shape         b     = gh::contact_shape( b0, margin );
  const gh::gjk_shape sa    = gh::gjk_prepare( a );
  const gh::gjk_shape sb    = gh::gjk_prepare( b );
  const fp64          ra    = a.core.radius;
  const fp64          rb    = b.core.radius;
  fp64                inner = 0;
  if( on == on_rounded ) {
    inner = ra + rb;
  } else if( on == on_split ) {
    inner = ( ra > margin ? ra - margin : 0 ) + ( rb > margin ? rb - margin : 0 );
  }
  mpr_out m = ::mpr_core( sa, sb, ra + rb, inner );
  r.end     = m.end;
  if( m.end == end_far ) {
    return r;
  }
  gh::gjk_run run;
  std::memset( &run, 0, sizeof run );
  if( m.end == end_inside && inner > 0 ) {
    // MPR proved only the grown shapes overlap: its tetrahedron in core points goes to EPA if it
    // still holds the origin, else GJK on the cores from those points gives the distance.
    for( int k = 0; k < 4; ++k ) {
      m.s.v[k] = core_of( m.s.v[k] );
    }
    if( gh::gjk_closest( m.s.v, 4 ).count != 4 ) {
      r.end = end_near;
      run =
        gh::gjk_seeded( sa, sb, m.s.v + 1, 3, -1.0, 0 ); // the portal (v0 isn't a support point)
    }
  }
  if( m.end == end_inside && r.end == end_inside ) {
    run.deep  = true;
    run.count = 4;
    for( int k = 0; k < 4; ++k ) {
      run.simplex[k] = m.s.v[k];
    }
  } else if( m.end == end_near ) {
    if( warm ) {
      // GJK's intersect mode first: it stops as soon as a direction separates the cores by
      // more than the radii. Only when the shapes intersect does the distance matter; it
      // continues from that run's simplex.
      const gh::gjk_run first = gh::gjk_seeded( sa, sb, m.seed, m.seeds, ra + rb, 0 );
      if( !first.intersect ) {
        r.gjk_iterations = first.iterations;
        return r;
      }
      run = first.deep ?
              first :
              gh::gjk_seeded( sa, sb, first.simplex, first.count, -1.0, first.iterations );
    } else {
      run = gh::gjk( sa, sb, -m.normal, -1.0 );
    }
  }
  r.gjk_iterations = run.iterations;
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
  const gh::epa_res e = gh::epa( sa, sb, run, a.position - b.position, scratch );
  r.intersect         = true;
  r.epa_iterations    = e.iterations;
  r.depth             = e.depth + ra + rb;
  r.normal            = e.normal;
  r.point_a           = e.point_a - r.normal * ra;
  r.point_b           = e.point_b + r.normal * rb;
  return r;
}

// mpr_intersect, then gjk_epa_contact() from scratch when they intersect.
static fp64 mpr_then_contact(
  const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin
) {
  if( !mpr_intersect( a, b ) ) {
    return 0;
  }
  return -gjk_epa_contact( a, b, scratch, margin ).distance;
}

volatile double g_sink;

static shape xs[pairs_per_row], ys[pairs_per_row];

// One row: checks against gjk_epa_contact() and GJK, then the times.
static void run_row( const char *label, fp64 margin, mem::arena_ref scratch ) {
  int    inside = 0, dis = 0, lib_off = 0, ends[3] = { 0, 0, 0 }, full_ends[3] = { 0, 0, 0 };
  int    near_n = 0;
  double err = 0, its_contact = 0, its_cold = 0, its_warm = 0;
  for( int i = 0; i < pairs_per_row; ++i ) {
    const contact_res c    = gjk_epa_contact( xs[i], ys[i], scratch, margin );
    const depth_res   cold = hybrid( xs[i], ys[i], scratch, margin, false );
    const depth_res   warm = hybrid( xs[i], ys[i], scratch, margin, true );
    const depth_res   spl  = hybrid( xs[i], ys[i], scratch, margin, true, on_split );
    const depth_res   full = hybrid( xs[i], ys[i], scratch, margin, true, on_rounded );
    const contact_res lib  = convex_contact( xs[i], ys[i], scratch, margin );
    lib_off += ( lib.status != contact_separated ) != warm.intersect ||
               ( warm.intersect && std::fabs( lib.distance + warm.depth ) > 1e-9 );
    const bool g = c.distance <= 0;
    inside += g;
    dis += ( warm.intersect != g ) + ( cold.intersect != g ) + ( spl.intersect != g ) +
           ( full.intersect != g );
    ++ends[warm.end];
    ++full_ends[full.end];
    const depth_res *each[2] = { &spl, &full };
    for( int k = 0; k < 2; ++k ) {
      if( each[k]->intersect && g ) {
        const double e = std::fabs( each[k]->depth + c.distance );
        err            = e > err ? e : err;
      }
    }
    if( warm.end == end_near ) {
      ++near_n;
      its_contact += c.gjk_iterations;
      its_cold += cold.gjk_iterations;
      its_warm += warm.gjk_iterations;
    }
    if( warm.intersect && g ) {
      const double e = std::fabs( warm.depth + c.distance );
      err            = e > err ? e : err;
    }
  }

  double ns[8];
  for( int k = 0; k < 8; ++k ) {
    double best = 1e30;
    for( int run = 0; run < runs; ++run ) {
      double     acc = 0;
      const auto t0  = std::chrono::steady_clock::now();
      for( int i = 0; i < pairs_per_row; ++i ) {
        switch( k ) {
          case 0: {
            acc += gjk_epa_contact( xs[i], ys[i], scratch, margin ).distance;
          } break;
          case 1: {
            acc += mpr_penetration( xs[i], ys[i] ).distance;
          } break;
          case 2: {
            acc += mpr_then_contact( xs[i], ys[i], scratch, margin );
          } break;
          case 3: {
            acc += hybrid( xs[i], ys[i], scratch, margin, false ).depth;
          } break;
          case 4: {
            acc += hybrid( xs[i], ys[i], scratch, margin, true ).depth;
          } break;
          case 5: {
            acc += hybrid( xs[i], ys[i], scratch, margin, true, on_split ).depth;
          } break;
          case 6: {
            acc += hybrid( xs[i], ys[i], scratch, margin, true, on_rounded ).depth;
          } break;
          case 7: {
            acc += convex_contact( xs[i], ys[i], scratch, margin ).distance;
          } break;
        }
      }
      const double t =
        std::chrono::duration<double, std::nano>( std::chrono::steady_clock::now() - t0 ).count() /
        pairs_per_row;
      best   = t < best ? t : best;
      g_sink = acc;
    }
    ns[k] = best;
  }
  const double nn = near_n > 0 ? near_n : 1;
  std::printf(
    "%7s %6.3f | %7.0f %7.0f %8.0f %8.0f %8.0f %8.0f %8.0f %7.0f | %3d %4d %7.1e | %4.0f %4.0f "
    "%4.0f | %4.0f %4.0f %4.0f | %5.1f %5.1f %5.1f\n",
    label, double( inside ) / pairs_per_row, ns[0], ns[1], ns[2], ns[3], ns[4], ns[5], ns[6], ns[7],
    dis, lib_off, err, 100.0 * ends[end_far] / pairs_per_row,
    100.0 * ends[end_near] / pairs_per_row, 100.0 * ends[end_inside] / pairs_per_row,
    100.0 * full_ends[end_far] / pairs_per_row, 100.0 * full_ends[end_near] / pairs_per_row,
    100.0 * full_ends[end_inside] / pairs_per_row, its_contact / nn, its_cold / nn, its_warm / nn
  );
}

static void header( const char *first ) {
  std::printf(
    "%7s %6s | %7s %7s %8s %8s %8s %8s %8s %7s | %3s %4s %7s | %4s %4s %4s | %4s %4s %4s | %5s %5s "
    "%5s\n",
    first, "inside", "contact", "mpr_pen", "mpr+cont", "hyb_cold", "hyb_core", "hyb_spl",
    "hyb_full", "lib", "dis", "loff", "err", "far", "near", "epa", "far", "near", "epa", "g_con",
    "g_cld", "g_wrm"
  );
}

static void intersect_row( fp64 dist ) {
  int inside = 0, dis = 0, dis_sw = 0;
  for( int i = 0; i < pairs_per_row; ++i ) {
    const bool g = gjk_intersect( xs[i], ys[i] );
    inside += g;
    dis += ( mpr_core_intersect( xs[i], ys[i] ) != g ) + ( intersect( xs[i], ys[i] ) != g );
    dis_sw += mpr_switch_intersect( xs[i], ys[i] ) != g;
  }
  g_switched = g_after = g_switch_gjk = 0;
  for( int i = 0; i < pairs_per_row; ++i ) {
    mpr_switch_intersect( xs[i], ys[i] );
  }
  const long switched = g_switched, after = g_after, sw_gjk = g_switch_gjk;
  double     ns[5];
  for( int k = 0; k < 5; ++k ) {
    double best = 1e30;
    for( int run = 0; run < runs; ++run ) {
      double     acc = 0;
      const auto t0  = std::chrono::steady_clock::now();
      for( int i = 0; i < pairs_per_row; ++i ) {
        acc += k == 0 ? gjk_intersect( xs[i], ys[i] ) :
               k == 1 ? mpr_intersect( xs[i], ys[i] ) :
               k == 2 ? mpr_core_intersect( xs[i], ys[i] ) :
               k == 3 ? intersect( xs[i], ys[i] ) :
                        mpr_switch_intersect( xs[i], ys[i] );
      }
      const double t =
        std::chrono::duration<double, std::nano>( std::chrono::steady_clock::now() - t0 ).count() /
        pairs_per_row;
      best   = t < best ? t : best;
      g_sink = acc;
    }
    ns[k] = best;
  }
  std::printf(
    "%6.3f %6.3f | %7.0f %7.0f %8.0f %7.0f %7.0f | %3d %3d | %4.0f %5.1f %3ld\n", dist,
    double( inside ) / pairs_per_row, ns[0], ns[1], ns[2], ns[3], ns[4], dis, dis_sw,
    100.0 * switched / pairs_per_row, switched ? double( after ) / switched : 0.0, sw_gjk
  );
}

// Places ys[i] along u so that gjk_epa_contact( margin 0 ) gives the signed distance `target`.
static void place( int i, const vec3 &u, fp64 target, mem::arena_ref scratch ) {
  fp64 lo = 0, hi = 3;
  for( int k = 0; k < 60; ++k ) {
    const fp64 t   = 0.5 * ( lo + hi );
    ys[i].position = u * t;
    if( gjk_epa_contact( xs[i], ys[i], scratch, 0.0 ).distance < target ) {
      lo = t;
    } else {
      hi = t;
    }
  }
  ys[i].position = u * ( 0.5 * ( lo + hi ) );
}

int main() {
  mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 26 );
  mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 26 );
  xor_shift::Rng32   rng( 2010 );

  vec3 pts[50];
  for( int i = 0; i < 50; ++i ) {
    pts[i] = random_unit( rng ) * rng.drand( 0.2, 0.5 );
  }
  const hull_data *hull = make_hull_data( pts, 50, arena, arena ).hull;

  std::printf( "ns per query, fastest of %d passes, lower is better.\n\n", runs );
  std::printf(
    "Intersection only:\n%6s %6s | %7s %7s %8s %7s %7s | %3s %3s | %4s %5s %3s\n", "dist", "inside",
    "gjk_int", "mpr_int", "mpr_core", "lib_int", "mpr_sw", "dis", "dsw", "sw%", "after", "gjk"
  );
  for( int row = 0; row < rows; row += 2 ) {
    const fp64 dist = 1.5 * row / ( rows - 1 );
    for( int i = 0; i < pairs_per_row; ++i ) {
      xs[i]          = make_kind( i % 5, random_rotation( rng ), hull );
      ys[i]          = make_kind( ( i / 5 ) % 5, random_rotation( rng ), hull );
      ys[i].position = random_unit( rng ) * dist;
    }
    intersect_row( dist );
  }

  std::printf( "\nDepth, the sweep, margin 0:\n" );
  header( "dist" );
  for( int row = 0; row < rows; ++row ) {
    const fp64 dist = 1.5 * row / ( rows - 1 );
    for( int i = 0; i < pairs_per_row; ++i ) {
      xs[i]          = make_kind( i % 5, random_rotation( rng ), hull );
      ys[i]          = make_kind( ( i / 5 ) % 5, random_rotation( rng ), hull );
      ys[i].position = random_unit( rng ) * dist;
    }
    char label[16];
    std::snprintf( label, sizeof label, "%.2f", dist );
    run_row( label, 0.0, scratch );
  }

  std::printf( "\nDepth, resting pairs at a set distance, default margin 0.01:\n" );
  header( "gap" );
  const fp64 gaps[3] = { 0.005, -0.002, -0.02 };
  for( int g = 0; g < 3; ++g ) {
    for( int i = 0; i < pairs_per_row; ++i ) {
      xs[i] = make_kind( i % 5, random_rotation( rng ), hull );
      ys[i] = make_kind( ( i / 5 ) % 5, random_rotation( rng ), hull );
      place( i, random_unit( rng ), gaps[g], scratch );
    }
    char label[16];
    std::snprintf( label, sizeof label, "%+.3f", gaps[g] );
    run_row( label, 0.01, scratch );
  }
  std::printf(
    "\nIntersection only, resting pairs (gap as above):\n%6s %6s | %7s %7s %8s %7s %7s | %3s %3s | "
    "%4s %5s %3s\n",
    "gap", "inside", "gjk_int", "mpr_int", "mpr_core", "lib_int", "mpr_sw", "dis", "dsw", "sw%",
    "after", "gjk"
  );
  for( int g = 0; g < 3; ++g ) {
    for( int i = 0; i < pairs_per_row; ++i ) {
      xs[i] = make_kind( i % 5, random_rotation( rng ), hull );
      ys[i] = make_kind( ( i / 5 ) % 5, random_rotation( rng ), hull );
      place( i, random_unit( rng ), gaps[g], scratch );
    }
    intersect_row( gaps[g] );
  }
  std::printf(
    "\nIntersection only, volume cores with large radii:\n%6s %6s | %7s %7s %8s %7s %7s | %3s %3s "
    "| "
    "%4s %5s %3s\n",
    "dist", "inside", "gjk_int", "mpr_int", "mpr_core", "lib_int", "mpr_sw", "dis", "dsw", "sw%",
    "after", "gjk"
  );
  for( int sc = 0; sc < 2; ++sc ) {
    std::printf( "scale %.0f\n", 1.0 + sc );
    for( int row = 0; row < rows; row += 2 ) {
      const fp64 dist = ( 1.0 + ( 1.0 + sc ) * 0.4 ) * row / ( rows - 1 );
      for( int i = 0; i < pairs_per_row; ++i ) {
        xs[i]          = make_round_kind( i % 4, random_rotation( rng ), hull, 1.0 + sc );
        ys[i]          = make_round_kind( ( i / 4 ) % 4, random_rotation( rng ), hull, 1.0 + sc );
        ys[i].position = random_unit( rng ) * dist;
      }
      intersect_row( dist );
    }
  }

  std::printf(
    "\nDepth, volume cores with large radii (box 0.2, cylinder 0.15, hull 0.15, cone "
    "0.15, times the scale), margin 0.01:\n"
  );
  header( "dist" );
  const fp64 scales[2] = { 1.0, 2.0 };
  for( int sc = 0; sc < 2; ++sc ) {
    std::printf( "scale %.0f\n", scales[sc] );
    for( int row = 0; row < rows; row += 2 ) {
      const fp64 dist = ( 1.0 + scales[sc] * 0.4 ) * row / ( rows - 1 );
      for( int i = 0; i < pairs_per_row; ++i ) {
        xs[i]          = make_round_kind( i % 4, random_rotation( rng ), hull, scales[sc] );
        ys[i]          = make_round_kind( ( i / 4 ) % 4, random_rotation( rng ), hull, scales[sc] );
        ys[i].position = random_unit( rng ) * dist;
      }
      char label[16];
      std::snprintf( label, sizeof label, "%.2f", dist );
      run_row( label, 0.01, scratch );
    }
  }
  std::printf(
    "\nlib: the library contact(); loff: where it differs from hyb_core on intersection or by more "
    "than 1e-9 in depth;\ndis: any hybrid disagrees with gjk_epa_contact() on intersection; err: "
    "the largest |hybrid "
    "depth - "
    "contact depth|;\n"
    "hyb_core, hyb_spl, hyb_full: MPR on the cores, on the cores grown by the radii beyond the "
    "margin, on the rounded shapes;\n"
    "far, near, epa: %% of queries ending in MPR, GJK and EPA, first for hyb_core, then hyb_full;\n"
    "g_con, g_cld, g_wrm: mean GJK iterations over hyb_core's near pairs in gjk_epa_contact(), the "
    "cold "
    "and the warm hybrid.\n"
  );
  return 0;
}
