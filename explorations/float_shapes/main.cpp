// Shapes stored in float, computed in double: what it costs and what it changes.
//
// A styx shape is all fp64 by default: position, rotation, radius, parameters, and its hull's
// vertices and normals. Storing them as fp32 and converting to fp64 where a query reads them
// halves the memory, but every stored number is rounded once. The algorithms still run in
// double, so the question is what the rounding of the input does to their results and their
// robustness, and what the conversion costs. Converting an fp32 to fp64 is exact, so a
// float-stored shape read back is the double shape with every number rounded to float. Hulls
// are stored as the library's float hulls (hull_dataf, shape_hullf); the rest of a shape is
// rounded here, as the library has no float header.
//
//   sizes       bytes of a hull, as stored in double and in float
//   contact     contact() on random pairs of eight kinds, centres 0 to 1.5 apart, placed at
//               0, 100 and 10,000 from the origin, three ways of storing:
//                 float   everything in float
//                 local   the position stays double, the rest (rotation, radius, parameters,
//                         hull data, all relative to the shape) in float
//                 core    the pose (position, rotation) double, the core in float
//   manifold    the face manifold and the cap manifold on shapes resting on a ground box
//   hulls       make_hull_data from float-rounded input against double input; and the climbing
//               support on a float hull against a scan of its vertices
//   speed       contact() on shapes with float cores; support() on float hulls; and the
//               library's vertex scan on float against double arrays
//
// Times are the best of 7 runs.
#include "../../src/styx.h"
#include "../compiler.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

using namespace styx;
using namespace styx::geometric;

static fp64 r32( fp64 x ) { return fp64( fp32( x ) ); }
static vec3 r32( const vec3 &v ) { return vec3( r32( v.x ), r32( v.y ), r32( v.z ) ); }
static quat r32( const quat &q ) { return quat( r32( q.i ), r32( q.j ), r32( q.k ), r32( q.r ) ); }

// A turn by angle about a unit axis.
static quat axis_angle( const vec3 &axis, fp64 angle ) {
  const fp64 s = std::sin( 0.5 * angle );
  return quat( axis.x * s, axis.y * s, axis.z * s, std::cos( 0.5 * angle ) );
}

static fp64 ns_since( int64 start, fp64 per ) {
  return fp64( os::ticks() - start ) * os::tick_seconds() * 1e9 / per;
}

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

// ---- float storage ----

// A hull stored in float is the library's hull_dataf (convert_hull_dataf): its vertices and normals
// rounded, its adjacency and start table the double hull's. Shapes of it read it widened.

enum storage {
  store_double = 0,
  store_float  = 1,
  store_local  = 2,
  store_nudge  = 3,
  store_turn   = 4,
  store_raw    = 5,
  store_core   = 6
};

static const char *storage_name[7] =
  { "double",
    "float",
    "local",
    "double, A moved 1e-9",
    "double, A turned 1e-7",
    "local, rotation not renormalised",
    "core" };

// The control: shape A (only) moved by 1e-9, in double. How much the results move for an input
// change far below float's rounding, so the float rows can be read against the queries' own
// sensitivity.
static const vec3 nudge = vec3( 1, -1, 1 ) * ( 1e-9 / 1.7320508075688772 );

static const int hows[6] = { store_nudge, store_turn, store_float,
                             store_local, store_raw,  store_core };

// The second control: A turned by 1e-7 radians about a fixed axis, about what float's rounding of
// a rotation does (a quat's components to 6e-8 each). A move keeps exact ties (corners at exactly
// the same depth on a level ground); a turn breaks them, as the rounding does.
static quat turned( const quat &q ) {
  const fp64 h = 0.5e-7;
  return norm( quat( 0.6 * h, 0.0, 0.8 * h, 1.0 ) * q );
}

// The shape as it reads back from the storage. `float_hull` is the hull's float copy.
static shape stored( const shape &s, storage how, const hull_dataf *float_hull ) {
  if( how == store_double || how == store_nudge || how == store_turn ) {
    return s;
  }
  shape r = s;
  if( how == store_float ) {
    r.position = r32( s.position );
  }
  // A rotation rounded to float is off unit length by up to about 2e-8; read back, it is
  // renormalised in double (store_raw leaves it as rounded, to show why).
  if( how != store_core ) {
    r.rotation = how == store_raw ? r32( s.rotation ) : norm( r32( s.rotation ) );
  }
  r.core.radius = r32( s.core.radius );
  if( s.core.type == shape_hull ) {
    r.core = make_hull( vec3( 0, 0, 0 ), quat::identity(), float_hull, r.core.radius ).core;
  } else {
    for( int k = 0; k < 4; ++k ) {
      r.core.params.values[k] = r32( s.core.params.values[k] );
    }
  }
  return r;
}

// ---- the kinds ----

const int kinds = 8;

static const char *kind_name[kinds] = { "box",  "ellipsoid", "round box", "hull 50",
                                        "cone", "cylinder",  "capsule",   "hull 2000" };

struct hulls {
  const hull_data  *small, *big;     // 50 points in a ball, 2000 on an ellipsoid
  const hull_dataf *small_f, *big_f; // the same stored in float
};

static shape make_kind( int kind, const vec3 &p, const quat &q, const hulls &h ) {
  switch( kind ) {
    case 0: {
      return make_box( p, q, vec3( 0.5, 0.4, 0.3 ) );
    } break;
    case 1: {
      return make_ellipsoid( p, q, vec3( 0.6, 0.4, 0.3 ) );
    } break;
    case 2: {
      return make_box( p, q, vec3( 0.4, 0.3, 0.2 ), 0.1 );
    } break;
    case 3: {
      return make_hull( p, q, h.small );
    } break;
    case 4: {
      return make_frustum( p, q, 1.0, 0.5, 0.0 );
    } break;
    case 5: {
      return make_cylinder( p, q, 0.45, 0.35 );
    } break;
    case 6: {
      return make_segment( p, q, 0.35, 0.2 );
    } break;
  }
  return make_hull( p, q, h.big );
}

static const hull_dataf *float_of( const shape &s, const hulls &h ) {
  if( s.core.type != shape_hull ) {
    return nullptr;
  }
  return s.core.params.hull.data == h.small ? h.small_f : h.big_f;
}

// ---- sizes ----

static void sizes( const hull_data &h ) {
  std::printf( "\n## Sizes\n\n" );
  std::printf( "Bytes as stored (lower is better).\n\n" );
  std::printf( "| what | double | float |\n|---|---:|---:|\n" );
  const fp64 v = fp64( h.vertex_count ), f = fp64( h.face_count );
  const fp64 links = fp64( h.vertex_first[h.vertex_count] );
  const fp64 topo  = links * 4 + ( v + 1 ) * 4 + f * 8; // neighbours, firsts, face edges
  const fp64 d_geo = fp64( h.padded_count ) * 24 + f * sizeof( vec3 );
  const fp64 f_geo = fp64( h.padded_count ) * 12 + f * 12;
  // The arrays as hull_data and hull_dataf (shape.h) hold them.
  std::printf(
    "| hull 2000 (%u vertices, %u faces): coordinates and normals | %.0f | %.0f |\n",
    h.vertex_count, h.face_count, d_geo, f_geo
  );
  std::printf(
    "| the same with adjacency and face edges (uint32, unchanged) | %.0f | %.0f |\n", d_geo + topo,
    f_geo + topo
  );
}

// ---- contact ----

struct err_stats {
  int  n = 0, flips = 0, unconverged = 0, ref_unconverged = 0;
  fp64 sum_dist = 0, max_dist = 0, max_angle = 0, max_point = 0, max_input = 0;
};

static fp64 angle_deg( const vec3 &a, const vec3 &b ) {
  fp64 c = dot( a, b );
  c      = c > 1 ? 1 : ( c < -1 ? -1 : c );
  return std::acos( c ) * 57.29577951308232;
}

static void contact_part( const hulls &h, mem::arena_ref scratch ) {
  std::printf( "\n## contact()\n\n" );
  const int pairs = 20000;
  std::printf(
    "%d random pairs of the eight kinds (%s, %s, %s, %s, %s, %s, %s, %s), random rotations,\n"
    "centres 0 to 1.5 apart, both moved by the same offset from the origin. Each pair stored as\n"
    "below against the same pair in double. dist err = |distance - double's| (mean and max);\n"
    "angle = largest angle between the normals where both overlap by over 1e-3, degrees;\n"
    "point = largest move of point_a; flips = pairs whose status (apart, touching, deep) changed;\n"
    "not conv. = queries that stopped before their tolerance (double's in brackets); input =\n"
    "largest move of a stored position. Lengths in the shapes' units (about 1 across); lower is\n"
    "better everywhere.\n\n",
    pairs, kind_name[0], kind_name[1], kind_name[2], kind_name[3], kind_name[4], kind_name[5],
    kind_name[6], kind_name[7]
  );
  std::printf(
    "| offset | stored | dist err mean | dist err max | angle max | point max | flips | not conv. "
    "| input |\n|---:|---|---:|---:|---:|---:|---:|---:|---:|\n"
  );
  const fp64 offsets[3] = { 0, 100, 10000 };
  for( fp64 off : offsets ) {
    for( int how : hows ) {
      xor_shift::Rng32 rng( 2026 );
      err_stats        e;
      for( int i = 0; i < pairs; ++i ) {
        const vec3  o    = random_unit( rng ) * off;
        const fp64  dist = rng.drand( 0, 1.5 );
        const shape a    = make_kind( i % kinds, o, random_rotation( rng ), h );
        const shape b    = make_kind(
          ( i / kinds ) % kinds, o + random_unit( rng ) * dist, random_rotation( rng ), h
        );
        shape fa = stored( a, storage( how ), float_of( a, h ) );
        if( how == store_nudge ) {
          fa.position = fa.position + nudge;
        }
        if( how == store_turn ) {
          fa.rotation = turned( fa.rotation );
        }
        const shape       fb = stored( b, storage( how ), float_of( b, h ) );
        const contact_res r  = convex_contact( a, b, scratch );
        const contact_res f  = convex_contact( fa, fb, scratch );
        ++e.n;
        e.ref_unconverged += !r.converged;
        e.unconverged += !f.converged;
        e.flips += r.status != f.status;
        const fp64 input = len( fa.position - a.position ) > len( fb.position - b.position ) ?
                             len( fa.position - a.position ) :
                             len( fb.position - b.position );
        e.max_input      = input > e.max_input ? input : e.max_input;
        if( r.status != contact_separated && f.status != contact_separated ) {
          const fp64 d = std::fabs( f.distance - r.distance );
          e.sum_dist += d;
          e.max_dist = d > e.max_dist ? d : e.max_dist;
          if( r.distance < -1e-3 && f.distance < -1e-3 ) {
            const fp64 ang = angle_deg( r.normal, f.normal );
            e.max_angle    = ang > e.max_angle ? ang : e.max_angle;
          }
          const fp64 p = len( f.point_a - r.point_a );
          e.max_point  = p > e.max_point ? p : e.max_point;
        }
      }
      std::printf(
        "| %.0f | %s | %.2e | %.2e | %.2e | %.2e | %d | %d (%d) | %.2e |\n", off, storage_name[how],
        e.sum_dist / e.n, e.max_dist, e.max_angle, e.max_point, e.flips, e.unconverged,
        e.ref_unconverged, e.max_input
      );
    }
  }
}

// ---- manifolds ----

struct manifold_stats {
  int  scenes = 0, count_changed = 0;
  int  by_kind[8] = {};
  fp64 max_depth = 0, max_point = 0;
};

static void compare_manifold(
  const manifold_res &r, const manifold_res &f, const vec3 &off, int kind, manifold_stats &m
) {
  ++m.scenes;
  m.count_changed += r.count != f.count;
  m.by_kind[kind] += r.count != f.count;
  for( uint32 i = 0; i < f.count; ++i ) {
    fp64 best = 1e300, depth = 0;
    for( uint32 j = 0; j < r.count; ++j ) {
      const fp64 d = len( f.points[i].point_a - r.points[j].point_a ) +
                     len( f.points[i].point_b - r.points[j].point_b ) +
                     std::fabs( f.points[i].distance - r.points[j].distance );
      if( d < best ) {
        best  = d;
        depth = std::fabs( f.points[i].distance - r.points[j].distance );
      }
    }
    if( r.count > 0 ) {
      m.max_point = best > m.max_point ? best : m.max_point;
      m.max_depth = depth > m.max_depth ? depth : m.max_depth;
    }
  }
  (void)off;
}

static void manifold_part( const hulls &h, mem::arena_ref scratch ) {
  std::printf( "\n## Manifolds\n\n" );
  std::printf(
    "Each kind resting on a ground box (10 by 1 by 10) 1e-3 deep, in random turns about the\n"
    "vertical and small random tilts (up to 0.1 degrees), 300 scenes per kind and offset, the\n"
    "ground's top at the offset's height. Count changed = scenes whose manifold has another\n"
    "number of points than double's; point and depth = the largest move of a point and change of\n"
    "its depth against double's nearest point (nearest in both points and the depth together).\n"
    "Lower is better.\n\n"
  );
  std::printf(
    "| offset | stored | face: count changed | face: point max | face: depth max | cap: count "
    "changed | cap: point max | cap: depth max |\n|---:|---|---:|---:|---:|---:|---:|---:|\n"
  );
  char diag[2048];
  int  diag_line        = 0;
  diag[0]               = 0;
  const fp64 offsets[3] = { 0, 100, 10000 };
  for( fp64 off : offsets ) {
    for( int how : hows ) {
      xor_shift::Rng32 rng( 7 );
      manifold_stats   mf, mc;
      for( int kind = 0; kind < kinds; ++kind ) {
        for( int s = 0; s < 300; ++s ) {
          const vec3  o      = vec3( off, off, off ) * ( 1.0 / std::sqrt( 3.0 ) );
          const shape ground = make_box( o - vec3( 0, 1, 0 ), quat::identity(), vec3( 10, 1, 10 ) );
          const fp64  yaw    = rng.drand( 0, 6.283185307179586 );
          const fp64  tilt   = rng.drand( 0, 0.1 ) / 57.29577951308232;
          const quat  q = axis_angle( vec3( 0, 1, 0 ), yaw ) * axis_angle( vec3( 1, 0, 0 ), tilt );
          shape       a = make_kind( kind, o, q, h );
          // Lower it onto the ground: its lowest point 1e-3 under the top.
          const vec3 low = support( a, vec3( 0, -1, 0 ) );
          a.position     = a.position - vec3( 0, low.y - o.y + 1e-3, 0 );
          shape fa       = stored( a, storage( how ), float_of( a, h ) );
          if( how == store_nudge ) {
            fa.position = fa.position + nudge;
          }
          if( how == store_turn ) {
            fa.rotation = turned( fa.rotation );
          }
          const shape fg = stored( ground, storage( how ), nullptr );
          compare_manifold(
            convex_manifold( a, ground, scratch ), convex_manifold( fa, fg, scratch ), o, kind, mf
          );
          compare_manifold(
            convex_cap_manifold( a, ground, scratch ), convex_cap_manifold( fa, fg, scratch ), o,
            kind, mc
          );
        }
      }
      std::printf(
        "| %.0f | %s | %d of %d | %.2e | %.2e | %d of %d | %.2e | %.2e |\n", off, storage_name[how],
        mf.count_changed, mf.scenes, mf.max_point, mf.max_depth, mc.count_changed, mc.scenes,
        mc.max_point, mc.max_depth
      );
      if( mc.count_changed > 0 ) {
        diag_line += std::snprintf(
          diag + diag_line, sizeof( diag ) - diag_line, "offset %.0f, %s: cap count changed for",
          off, storage_name[how]
        );
        for( int k = 0; k < kinds; ++k ) {
          if( mc.by_kind[k] > 0 ) {
            diag_line += std::snprintf(
              diag + diag_line, sizeof( diag ) - diag_line, " %s %d,", kind_name[k], mc.by_kind[k]
            );
          }
        }
        diag_line += std::snprintf( diag + diag_line, sizeof( diag ) - diag_line, "\n" );
      }
    }
  }
  std::printf( "\n%s", diag );
}

// ---- hull generation ----

// The largest gap between two hulls' supports over many directions, relative to the size.
static fp64 support_gap(
  const hull_data_placed &a, const hull_data_placed &b, xor_shift::Rng32 &rng
) {
  fp64 worst = 0;
  for( int k = 0; k < 2000; ++k ) {
    const vec3 d = random_unit( rng );
    const vec3 pa =
      vec3( a.hull->x[0], 0, 0 ) * 0 + geometric::helpers::hull_support( *a.hull, d ) + a.centroid;
    const vec3 pb = geometric::helpers::hull_support( *b.hull, d ) + b.centroid;
    const fp64 g  = std::fabs( dot( pa - pb, d ) );
    worst         = g > worst ? g : worst;
  }
  return worst;
}

// How far outside the hull the furthest input point is, over many directions (0 when every point
// is inside).
static fp64 outside( const hull_data_placed &h, const vec3 *p, uint32 n, xor_shift::Rng32 &rng ) {
  fp64 worst = 0;
  for( int k = 0; k < 2000; ++k ) {
    const vec3 d   = random_unit( rng );
    fp64       top = -1e300;
    for( uint32 i = 0; i < n; ++i ) {
      const fp64 t = dot( p[i], d );
      top          = t > top ? t : top;
    }
    const fp64 g = top - dot( geometric::helpers::hull_support( *h.hull, d ) + h.centroid, d );
    worst        = g > worst ? g : worst;
  }
  return worst;
}

static void hull_part( mem::arena_ref arena, mem::arena_ref scratch ) {
  std::printf( "\n## Hull generation\n\n" );
  std::printf(
    "make_hull_data (default tolerance) from points given in double, and from the same points\n"
    "rounded to float, as they would be stored. Sizes about 1; at offset, every point is moved\n"
    "by the offset first (what world-space points stored in float give). gap = the largest\n"
    "difference between the two hulls' support planes over 2000 directions; outside = how far\n"
    "the furthest input point lies outside each build's hull (the lean hull leaves points out\n"
    "within its tolerance, so double's is not 0). ms = the build, the best of 7\n"
    "(the conversion included for float). Lower is better.\n\n"
  );
  std::printf(
    "| input | offset | vertices double | vertices float | gap | outside double | outside float | "
    "ms double | ms float "
    "|\n|---|---:|---:|---:|---:|---:|---:|---:|---:|\n"
  );
  const uint32     n = 2000;
  vec3            *p = arena.push_array<vec3>( n );
  vec3            *q = arena.push_array<vec3>( n );
  fp32            *s = arena.push_array<fp32>( 3 * n );
  xor_shift::Rng32 rng( 11 );
  for( int input = 0; input < 3; ++input ) {
    const fp64  offs[2] = { 0, 1000 };
    const char *name =
      input == 0 ? "on a sphere" : ( input == 1 ? "in a ball" : "box sides, 1e-9 noise" );
    for( fp64 off : offs ) {
      const vec3 o = vec3( off, -off, off ) * ( 1.0 / std::sqrt( 3.0 ) );
      for( uint32 i = 0; i < n; ++i ) {
        vec3 v;
        if( input == 0 ) {
          v = random_unit( rng ) * vec3( 1.0, 0.7, 0.5 );
        } else if( input == 1 ) {
          v = random_unit( rng ) * rng.drand( 0, 1 );
        } else {
          v      = vec3( rng.drand( -0.5, 0.5 ), rng.drand( -0.4, 0.4 ), rng.drand( -0.3, 0.3 ) );
          int ax = int( rng.drand( 0, 3 ) );
          ax     = ax > 2 ? 2 : ax;
          const fp64 side    = rng.drand( 0, 1 ) < 0.5 ? -1 : 1;
          const fp64 half[3] = { 0.5, 0.4, 0.3 };
          if( ax == 0 ) {
            v.x = side * half[0] + rng.drand( -1e-9, 1e-9 );
          } else if( ax == 1 ) {
            v.y = side * half[1] + rng.drand( -1e-9, 1e-9 );
          } else {
            v.z = side * half[2] + rng.drand( -1e-9, 1e-9 );
          }
        }
        p[i]         = v + o;
        s[3 * i]     = fp32( p[i].x );
        s[3 * i + 1] = fp32( p[i].y );
        s[3 * i + 2] = fp32( p[i].z );
      }
      fp64             t_d = 1e300, t_f = 1e300;
      hull_data_placed hd = {}, hf = {};
      for( int run = 0; run < 7; ++run ) {
        mem::arena_ref out   = arena;
        int64          start = os::ticks();
        hd                   = make_hull_data( p, n, out, scratch );
        const fp64 a         = ns_since( start, 1e6 );
        t_d                  = a < t_d ? a : t_d;
        start                = os::ticks();
        for( uint32 i = 0; i < n; ++i ) {
          q[i] = vec3( s[3 * i], s[3 * i + 1], s[3 * i + 2] );
        }
        hf           = make_hull_data( q, n, out, scratch );
        const fp64 b = ns_since( start, 1e6 );
        t_f          = b < t_f ? b : t_f;
      }
      std::printf(
        "| %s | %.0f | %u | %u | %.2e | %.2e | %.2e | %.3f | %.3f |\n", name, off,
        hd.hull->vertex_count, hf.hull->vertex_count, support_gap( hd, hf, rng ),
        outside( hd, p, n, rng ), outside( hf, p, n, rng ), t_d, t_f
      );
    }
  }

  // The climb on a rounded hull: it needs each vertex's neighbours to show the way up, which
  // rounding can break where faces were nearly flat.
  std::printf(
    "\nThe climbing support on a hull built in double and stored in float (vertices rounded, the\n"
    "adjacency kept), against a scan of the same rounded vertices, 200,000 random directions.\n"
    "misses = directions where the climb stopped on another vertex than the scan's; deficit =\n"
    "how much lower its support plane was, largest. Lower is better.\n\n"
  );
  std::printf( "| hull | vertices | misses | deficit |\n|---|---:|---:|---:|\n" );
  for( int input = 0; input < 2; ++input ) {
    const uint32 m   = input == 0 ? 4000 : 2000;
    vec3        *pts = arena.push_array<vec3>( m );
    for( uint32 i = 0; i < m; ++i ) {
      pts[i] =
        input == 0 ?
          random_unit( rng ) * vec3( 1.0, 0.7, 0.5 ) :
          vec3( rng.drand( -0.5, 0.5 ), rng.drand( -0.4, 0.4 ), rng.drand( -0.3, 0.3 ) ) * 1e-3 +
            random_unit( rng ) * 1.0;
    }
    const hull_data *hd = make_hull_data( pts, m, arena, scratch, hull_interior_unknown, 0.0 ).hull;
    const hull_dataf *hr      = convert_hull_dataf( *hd, arena );
    int               misses  = 0;
    fp64              deficit = 0;
    for( int k = 0; k < 200000; ++k ) {
      const vec3   d     = random_unit( rng );
      const uint32 scan  = geometric::helpers::hull_scan( *hr, d );
      const uint32 start = hr->starts[geometric::helpers::hull_start_cell( d )];
      const uint32 climb = geometric::helpers::hull_climb( *hr, start, d );
      if( climb != scan ) {
        const fp64 g = geometric::helpers::hull_dot( *hr, scan, d ) -
                       geometric::helpers::hull_dot( *hr, climb, d );
        if( g > 0 ) {
          ++misses;
          deficit = g > deficit ? g : deficit;
        }
      }
    }
    std::printf(
      "| %s | %u | %d | %.2e |\n",
      input == 0 ? "ellipsoid, 4000 points, tolerance 0" : "sphere with 1e-3 noise, tolerance 0",
      hd->vertex_count, misses, deficit
    );
  }
}

// ---- speed ----

NOINL fp64 contacts_double( const shape *a, const shape *b, int n, mem::arena_ref scratch ) {
  fp64 acc = 0;
  for( int i = 0; i < n; ++i ) {
    acc += convex_contact( a[i], b[i], scratch ).distance;
  }
  return acc;
}

NOINL fp64 supports( const shape &s, const vec3 *d, int n ) {
  fp64 acc = 0;
  for( int i = 0; i < n; ++i ) {
    acc += support( s, d[i & 15] ).x;
  }
  return acc;
}

static void speed_part( const hulls &h, mem::arena_ref arena, mem::arena_ref scratch ) {
  std::printf( "\n## Speed\n\n" );

  // contact() on double and on float cores.
  const int        n  = 4000;
  shape           *a  = arena.push_array<shape>( n );
  shape           *b  = arena.push_array<shape>( n );
  shape           *ca = arena.push_array<shape>( n );
  shape           *cb = arena.push_array<shape>( n );
  xor_shift::Rng32 rng( 5 );
  for( int i = 0; i < n; ++i ) {
    a[i] = make_kind( i % kinds, vec3( 0, 0, 0 ), random_rotation( rng ), h );
    b[i] = make_kind(
      ( i / kinds ) % kinds, random_unit( rng ) * rng.drand( 0, 1.5 ), random_rotation( rng ), h
    );
    ca[i] = stored( a[i], store_core, float_of( a[i], h ) );
    cb[i] = stored( b[i], store_core, float_of( b[i], h ) );
  }
  fp64 td = 1e300, tc = 1e300;
  for( int run = 0; run < 7; ++run ) {
    int64 start = os::ticks();
    keep_value( contacts_double( a, b, n, scratch ) );
    fp64 x = ns_since( start, n );
    td     = x < td ? x : td;
    start  = os::ticks();
    keep_value( contacts_double( ca, cb, n, scratch ) );
    x  = ns_since( start, n );
    tc = x < tc ? x : tc;
  }
  std::printf(
    "contact() over %d of the pairs above, ns per query, the best of 7 (lower is better).\n"
    "core: the library's float hulls (shape_hullf) and the core's numbers rounded, the pose\n"
    "double, read as they are. ratio = core / double.\n\n",
    n
  );
  std::printf( "| double | core | ratio |\n|---:|---:|---:|\n" );
  std::printf( "| %.1f | %.1f | %.3f |\n\n", td, tc, tc / td );

  // support() on the hulls.
  vec3 dirs[16];
  for( int k = 0; k < 16; ++k ) {
    dirs[k] = random_unit( rng );
  }
  std::printf(
    "support() on a placed hull shape, double hull against the library's float hull: the 50-point\n"
    "hull scans, the 2000-point one climbs. ns per call, the best of 7 (lower is better); ratio =\n"
    "float / double.\n\n"
  );
  std::printf( "| hull | vertices | double | float | ratio |\n|---|---:|---:|---:|---:|\n" );
  for( int k = 0; k < 2; ++k ) {
    const hull_data  *hd = k == 0 ? h.small : h.big;
    const hull_dataf *hf = k == 0 ? h.small_f : h.big_f;
    const quat        q  = random_rotation( rng );
    const shape       sd = make_hull( vec3( 1, 2, 3 ), q, hd );
    const shape       sf = make_hull( vec3( 1, 2, 3 ), q, hf );
    const int         m  = 1 << 18;
    fp64              bd = 1e300, bf = 1e300;
    for( int run = 0; run < 7; ++run ) {
      int64 start = os::ticks();
      keep_value( supports( sd, dirs, m ) );
      fp64 t = ns_since( start, m );
      bd     = t < bd ? t : bd;
      start  = os::ticks();
      keep_value( supports( sf, dirs, m ) );
      t  = ns_since( start, m );
      bf = t < bf ? t : bf;
    }
    std::printf(
      "| %s | %u | %.1f | %.1f | %.3f |\n", k == 0 ? "hull 50" : "hull 2000", hd->vertex_count, bd,
      bf, bf / bd
    );
  }

  // The vertex scan.
  std::printf(
    "\nThe library's vertex scan, batch::furthest_along, over n vertices in x, y and z arrays of\n"
    "fp64 and of fp32 (widened as they load). ns per scan, the best of 7, lower is better; ratio\n"
    "= float / double.\n\n"
  );
  std::printf( "| n | double | float | ratio |\n|---:|---:|---:|---:|\n" );
  const uint32 counts[5] = { 16, 64, 512, 4096, 1u << 20 };
  for( uint32 count : counts ) {
    fp64 *x = arena.push_array<fp64>( count ), *y = arena.push_array<fp64>( count ),
         *z  = arena.push_array<fp64>( count );
    fp32 *xf = arena.push_array<fp32>( count ), *yf = arena.push_array<fp32>( count ),
         *zf = arena.push_array<fp32>( count );
    for( uint32 i = 0; i < count; ++i ) {
      const vec3 v = random_unit( rng );
      x[i]         = v.x;
      y[i]         = v.y;
      z[i]         = v.z;
      xf[i]        = fp32( v.x );
      yf[i]        = fp32( v.y );
      zf[i]        = fp32( v.z );
    }
    const int reps = int( ( 1u << 24 ) / count ) + 1;
    fp64      s_d = 1e300, s_f = 1e300;
    for( int run = 0; run < 7; ++run ) {
      uint32 acc   = 0;
      int64  start = os::ticks();
      for( int r = 0; r < reps; ++r ) {
        acc += batch::furthest_along( x, y, z, count, dirs[r & 15] );
      }
      fp64 t = ns_since( start, reps );
      s_d    = t < s_d ? t : s_d;
      start  = os::ticks();
      for( int r = 0; r < reps; ++r ) {
        acc += batch::furthest_along( xf, yf, zf, count, dirs[r & 15] );
      }
      t   = ns_since( start, reps );
      s_f = t < s_f ? t : s_f;
      keep_value( acc );
    }
    std::printf( "| %u | %.1f | %.1f | %.3f |\n", count, s_d, s_f, s_f / s_d );
  }
}

int main() {
  mem::growing_arena arena( 1 << 20, 1 << 20, usize( 1 ) << 34 );
  mem::growing_arena scratch( 1 << 20, 1 << 20, usize( 1 ) << 32 );
  xor_shift::Rng32   rng( 2010 );

  hulls h;
  vec3  pts[2000];
  for( int i = 0; i < 50; ++i ) {
    pts[i] = random_unit( rng ) * rng.drand( 0.2, 0.5 );
  }
  h.small = make_hull_data( pts, 50, arena, scratch ).hull;
  for( int i = 0; i < 2000; ++i ) {
    pts[i] = random_unit( rng ) * vec3( 0.6, 0.45, 0.35 );
  }
  h.big     = make_hull_data( pts, 2000, arena, scratch ).hull;
  h.small_f = convert_hull_dataf( *h.small, arena );
  h.big_f   = convert_hull_dataf( *h.big, arena );

  std::printf( "# Shapes stored in float, computed in double\n" );
  sizes( *h.big );
  contact_part( h, scratch );
  manifold_part( h, scratch );
  hull_part( arena, scratch );
  speed_part( h, arena, scratch );
  return 0;
}
