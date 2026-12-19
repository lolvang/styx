// Shapes stored in float, computed in double: what it costs and what it changes.
//
// A styx shape is all fp64: position, rotation, radius, parameters, and its hull's vertices and
// normals. Storing them as fp32 and converting to fp64 where a query reads them halves the
// memory, but every stored number is rounded once. The algorithms still run in double, so the
// question is what the rounding of the input does to their results and their robustness, and
// what the conversion costs. Converting an fp32 to fp64 is exact, so a float-stored shape read
// back is the double shape with every number rounded to float: the accuracy parts run the
// library's double code on such rounded shapes and compare with the unrounded ones.
//
//   sizes       bytes of a shape and of a hull, as stored now and in float
//   contact     contact() on random pairs of eight kinds, centres 0 to 1.5 apart, placed at
//               0, 100 and 10,000 from the origin, two ways of storing:
//                 float   everything in float
//                 local   the position stays double, the rest (rotation, radius, parameters,
//                         hull data, all relative to the shape) in float
//   manifold    the face manifold and the cap manifold on shapes resting on a ground box
//   hulls       make_hull_data from float-rounded input against double input; and the climbing
//               support walking a float-rounded hull's vertices against a scan of them
//   speed       converting a float shape to a double one per query against the query's time;
//               the vertex scan reading float against double vertices; and a stream over many
//               shapes (bounding boxes), in cache and in memory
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

// A hull_data whose vertices, normals, volume and centroid are rounded to float; the adjacency
// and the start table are the double hull's. What a hull built in double and stored in float
// reads back as.
static const hull_data *round_hull( const hull_data &h, mem::arena_ref out ) {
  hull_data *r = out.push<hull_data>();
  *r           = h;
  fp64 *x      = out.push_array<fp64>( h.padded_count );
  fp64 *y      = out.push_array<fp64>( h.padded_count );
  fp64 *z      = out.push_array<fp64>( h.padded_count );
  for( uint32 i = 0; i < h.padded_count; ++i ) {
    x[i] = r32( h.x[i] );
    y[i] = r32( h.y[i] );
    z[i] = r32( h.z[i] );
  }
  vec3 *n = out.push_array<vec3>( h.face_count > 0 ? h.face_count : 1 );
  for( uint32 f = 0; f < h.face_count; ++f ) {
    n[f] = r32( h.normals[f] );
  }
  r->x        = x;
  r->y        = y;
  r->z        = z;
  r->normals  = n;
  r->volume   = r32( h.volume );
  r->centroid = r32( h.centroid );
  return r;
}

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

// The shape as it reads back from the storage. `rounded_hull` is the hull's rounded copy.
static shape stored( const shape &s, storage how, const hull_data *rounded_hull ) {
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
    r.core.params.hull.data = rounded_hull;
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
  const hull_data *small, *small_r; // 50 points in a ball, and rounded
  const hull_data *big, *big_r;     // 2000 points on an ellipsoid, and rounded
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

static const hull_data *rounded_of( const shape &s, const hulls &h ) {
  if( s.core.type != shape_hull ) {
    return nullptr;
  }
  return s.core.params.hull.data == h.small ? h.small_r : h.big_r;
}

// ---- sizes ----

struct float_shape {
  fp32             position[3];
  fp32             rotation[4];
  shape_type       type;
  fp32             radius;
  fp32             params[4];
  const hull_data *hull;
};

static void sizes( const hull_data &h ) {
  std::printf( "\n## Sizes\n\n" );
  std::printf( "Bytes as stored (lower is better).\n\n" );
  std::printf( "| what | double | float |\n|---|---:|---:|\n" );
  std::printf(
    "| a shape (position, rotation, core) | %zu | %zu |\n", sizeof( shape ), sizeof( float_shape )
  );
  const fp64 v = fp64( h.vertex_count ), f = fp64( h.face_count );
  const fp64 links = fp64( h.vertex_first[h.vertex_count] );
  const fp64 topo  = links * 4 + ( v + 1 ) * 4 + f * 8; // neighbours, firsts, face edges
  const fp64 d_geo = fp64( h.padded_count ) * 24 + f * sizeof( vec3 );
  const fp64 f_geo = fp64( h.padded_count ) * 12 + f * 12;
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
        shape fa = stored( a, storage( how ), rounded_of( a, h ) );
        if( how == store_nudge ) {
          fa.position = fa.position + nudge;
        }
        if( how == store_turn ) {
          fa.rotation = turned( fa.rotation );
        }
        const shape       fb = stored( b, storage( how ), rounded_of( b, h ) );
        const contact_res r  = contact( a, b, scratch );
        const contact_res f  = contact( fa, fb, scratch );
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
          shape fa       = stored( a, storage( how ), rounded_of( a, h ) );
          if( how == store_nudge ) {
            fa.position = fa.position + nudge;
          }
          if( how == store_turn ) {
            fa.rotation = turned( fa.rotation );
          }
          const shape fg = stored( ground, storage( how ), nullptr );
          compare_manifold(
            manifold( a, ground, scratch ), manifold( fa, fg, scratch ), o, kind, mf
          );
          compare_manifold(
            cap_manifold( a, ground, scratch ), cap_manifold( fa, fg, scratch ), o, kind, mc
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
static fp64 support_gap( const hull_data &a, const hull_data &b, xor_shift::Rng32 &rng ) {
  fp64 worst = 0;
  for( int k = 0; k < 2000; ++k ) {
    const vec3 d = random_unit( rng );
    const vec3 pa =
      vec3( a.x[0], 0, 0 ) * 0 + geometric::helpers::hull_support( a, d ) + a.centroid;
    const vec3 pb = geometric::helpers::hull_support( b, d ) + b.centroid;
    const fp64 g  = std::fabs( dot( pa - pb, d ) );
    worst         = g > worst ? g : worst;
  }
  return worst;
}

// How far outside the hull the furthest input point is, over many directions (0 when every point
// is inside).
static fp64 outside( const hull_data &h, const vec3 *p, uint32 n, xor_shift::Rng32 &rng ) {
  fp64 worst = 0;
  for( int k = 0; k < 2000; ++k ) {
    const vec3 d   = random_unit( rng );
    fp64       top = -1e300;
    for( uint32 i = 0; i < n; ++i ) {
      const fp64 t = dot( p[i], d );
      top          = t > top ? t : top;
    }
    const fp64 g = top - dot( geometric::helpers::hull_support( h, d ) + h.centroid, d );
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
      const hull_data *hd = nullptr, *hf = nullptr;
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
        "| %s | %.0f | %u | %u | %.2e | %.2e | %.2e | %.3f | %.3f |\n", name, off, hd->vertex_count,
        hf->vertex_count, support_gap( *hd, *hf, rng ), outside( *hd, p, n, rng ),
        outside( *hf, p, n, rng ), t_d, t_f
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
    const hull_data *hd      = make_hull_data( pts, m, arena, scratch, hull_interior_unknown, 0.0 );
    const hull_data *hr      = round_hull( *hd, arena );
    int              misses  = 0;
    fp64             deficit = 0;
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

static shape to_shape( const float_shape &f ) {
  shape s;
  s.position    = vec3( f.position[0], f.position[1], f.position[2] );
  s.rotation    = norm( quat( f.rotation[0], f.rotation[1], f.rotation[2], f.rotation[3] ) );
  s.core.type   = f.type;
  s.core.radius = f.radius;
  if( f.type == shape_hull ) {
    s.core.params.values[1] = 0;
    s.core.params.values[2] = 0;
    s.core.params.values[3] = 0;
    s.core.params.hull.data = f.hull;
  } else {
    for( int k = 0; k < 4; ++k ) {
      s.core.params.values[k] = f.params[k];
    }
  }
  return s;
}

static float_shape to_float( const shape &s ) {
  float_shape f;
  f.position[0] = fp32( s.position.x );
  f.position[1] = fp32( s.position.y );
  f.position[2] = fp32( s.position.z );
  f.rotation[0] = fp32( s.rotation.i );
  f.rotation[1] = fp32( s.rotation.j );
  f.rotation[2] = fp32( s.rotation.k );
  f.rotation[3] = fp32( s.rotation.r );
  f.type        = s.core.type;
  f.radius      = fp32( s.core.radius );
  f.hull        = s.core.type == shape_hull ? s.core.params.hull.data : nullptr;
  for( int k = 0; k < 4; ++k ) {
    f.params[k] = s.core.type == shape_hull ? 0.0f : fp32( s.core.params.values[k] );
  }
  return f;
}

NOINL fp64 contacts_double( const shape *a, const shape *b, int n, mem::arena_ref scratch ) {
  fp64 acc = 0;
  for( int i = 0; i < n; ++i ) {
    acc += contact( a[i], b[i], scratch ).distance;
  }
  return acc;
}

NOINL fp64
  contacts_float( const float_shape *a, const float_shape *b, int n, mem::arena_ref scratch ) {
  fp64 acc = 0;
  for( int i = 0; i < n; ++i ) {
    acc += contact( to_shape( a[i] ), to_shape( b[i] ), scratch ).distance;
  }
  return acc;
}

// The vertex scan both ways, the same loop: four lanes, two chains.
NOINL uint32 scan_double( const fp64 *x, const fp64 *y, const fp64 *z, uint32 n, const vec3 &d ) {
  fp64   best = -1e300;
  uint32 at   = 0;
  NO_VECTORIZE
  for( uint32 i = 0; i < n; ++i ) {
    const fp64 t = ( x[i] * d.x + y[i] * d.y ) + z[i] * d.z;
    if( t > best ) {
      best = t;
      at   = i;
    }
  }
  return at;
}

NOINL uint32 scan_float( const fp32 *x, const fp32 *y, const fp32 *z, uint32 n, const vec3 &d ) {
  fp64   best = -1e300;
  uint32 at   = 0;
  NO_VECTORIZE
  for( uint32 i = 0; i < n; ++i ) {
    const fp64 t = ( fp64( x[i] ) * d.x + fp64( y[i] ) * d.y ) + fp64( z[i] ) * d.z;
    if( t > best ) {
      best = t;
      at   = i;
    }
  }
  return at;
}

#if defined( VECMATH_HAS_AVX2 )
// The same scan four lanes wide (one chain): each lane keeps its best value and index, the lanes
// are reduced at the end. The float version converts four floats to doubles on the load.
static uint32 reduce_lanes( __m256d best, __m256i at ) {
  alignas( 32 ) fp64  b[4];
  alignas( 32 ) int64 i[4];
  _mm256_store_pd( b, best );
  _mm256_store_si256( reinterpret_cast<__m256i *>( i ), at );
  int k = 0;
  for( int l = 1; l < 4; ++l ) {
    if( b[l] > b[k] || ( b[l] == b[k] && i[l] < i[k] ) ) {
      k = l;
    }
  }
  return uint32( i[k] );
}

NOINL uint32
  scan_double_avx( const fp64 *x, const fp64 *y, const fp64 *z, uint32 n, const vec3 &d ) {
  const __m256d dx = _mm256_set1_pd( d.x ), dy = _mm256_set1_pd( d.y ), dz = _mm256_set1_pd( d.z );
  __m256d       best = _mm256_set1_pd( -1e300 );
  __m256i       at = _mm256_setzero_si256(), idx = _mm256_setr_epi64x( 0, 1, 2, 3 );
  const __m256i four = _mm256_set1_epi64x( 4 );
  for( uint32 i = 0; i < n; i += 4 ) {
    const __m256d t = _mm256_add_pd(
      _mm256_add_pd(
        _mm256_mul_pd( _mm256_loadu_pd( x + i ), dx ), _mm256_mul_pd( _mm256_loadu_pd( y + i ), dy )
      ),
      _mm256_mul_pd( _mm256_loadu_pd( z + i ), dz )
    );
    const __m256d gt = _mm256_cmp_pd( t, best, _CMP_GT_OQ );
    best             = _mm256_blendv_pd( best, t, gt );
    at               = _mm256_castpd_si256(
      _mm256_blendv_pd( _mm256_castsi256_pd( at ), _mm256_castsi256_pd( idx ), gt )
    );
    idx = _mm256_add_epi64( idx, four );
  }
  return reduce_lanes( best, at );
}

NOINL uint32
  scan_float_avx( const fp32 *x, const fp32 *y, const fp32 *z, uint32 n, const vec3 &d ) {
  const __m256d dx = _mm256_set1_pd( d.x ), dy = _mm256_set1_pd( d.y ), dz = _mm256_set1_pd( d.z );
  __m256d       best = _mm256_set1_pd( -1e300 );
  __m256i       at = _mm256_setzero_si256(), idx = _mm256_setr_epi64x( 0, 1, 2, 3 );
  const __m256i four = _mm256_set1_epi64x( 4 );
  for( uint32 i = 0; i < n; i += 4 ) {
    const __m256d t = _mm256_add_pd(
      _mm256_add_pd(
        _mm256_mul_pd( _mm256_cvtps_pd( _mm_loadu_ps( x + i ) ), dx ),
        _mm256_mul_pd( _mm256_cvtps_pd( _mm_loadu_ps( y + i ) ), dy )
      ),
      _mm256_mul_pd( _mm256_cvtps_pd( _mm_loadu_ps( z + i ) ), dz )
    );
    const __m256d gt = _mm256_cmp_pd( t, best, _CMP_GT_OQ );
    best             = _mm256_blendv_pd( best, t, gt );
    at               = _mm256_castpd_si256(
      _mm256_blendv_pd( _mm256_castsi256_pd( at ), _mm256_castsi256_pd( idx ), gt )
    );
    idx = _mm256_add_epi64( idx, four );
  }
  return reduce_lanes( best, at );
}
#endif

// World bounding boxes of boxes, as a broad phase refreshes them: |R| half + position.
struct bounds {
  fp64 lo[3], hi[3];
};

static bounds box_bounds( const vec3 &p, const quat &q, const vec3 &half ) {
  const mat3 m = mat3( q );
  bounds     b;
  for( int k = 0; k < 3; ++k ) {
    const vec3 row = m( uint32( k ) );
    const fp64 e =
      std::fabs( row.x ) * half.x + std::fabs( row.y ) * half.y + std::fabs( row.z ) * half.z;
    const fp64 c = k == 0 ? p.x : ( k == 1 ? p.y : p.z );
    b.lo[k]      = c - e;
    b.hi[k]      = c + e;
  }
  return b;
}

NOINL fp64 bounds_double( const shape *s, std::size_t n, bounds *out ) {
  for( std::size_t i = 0; i < n; ++i ) {
    const shape_params &pr = s[i].core.params;
    out[i]                 = box_bounds(
      s[i].position, s[i].rotation, vec3( pr.box.half_x, pr.box.half_y, pr.box.half_z )
    );
  }
  return out[n - 1].hi[0];
}

NOINL fp64 bounds_float( const float_shape *s, std::size_t n, bounds *out ) {
  for( std::size_t i = 0; i < n; ++i ) {
    const float_shape &f = s[i];
    out[i]               = box_bounds(
      vec3( f.position[0], f.position[1], f.position[2] ),
      quat( f.rotation[0], f.rotation[1], f.rotation[2], f.rotation[3] ),
      vec3( f.params[0], f.params[1], f.params[2] )
    );
  }
  return out[n - 1].hi[0];
}

static void speed_part( const hulls &h, mem::arena_ref arena, mem::arena_ref scratch ) {
  std::printf( "\n## Speed\n\n" );

  // Converting per query.
  const int        n  = 4000;
  shape           *a  = arena.push_array<shape>( n );
  shape           *b  = arena.push_array<shape>( n );
  float_shape     *fa = arena.push_array<float_shape>( n );
  float_shape     *fb = arena.push_array<float_shape>( n );
  xor_shift::Rng32 rng( 5 );
  for( int i = 0; i < n; ++i ) {
    a[i] = make_kind( i % kinds, vec3( 0, 0, 0 ), random_rotation( rng ), h );
    b[i] = make_kind(
      ( i / kinds ) % kinds, random_unit( rng ) * rng.drand( 0, 1.5 ), random_rotation( rng ), h
    );
    fa[i] = to_float( a[i] );
    fb[i] = to_float( b[i] );
  }
  fp64 td = 1e300, tf = 1e300;
  for( int run = 0; run < 7; ++run ) {
    int64 start = os::ticks();
    keep_value( contacts_double( a, b, n, scratch ) );
    const fp64 x = ns_since( start, n );
    td           = x < td ? x : td;
    start        = os::ticks();
    keep_value( contacts_float( fa, fb, n, scratch ) );
    const fp64 y = ns_since( start, n );
    tf           = y < tf ? y : tf;
  }
  std::printf(
    "contact() over %d of the pairs above, ns per query (lower is better); float = both shapes\n"
    "stored as float and converted to double shapes at the start of each query (the hull's\n"
    "vertices stay double here; see the scan below for them).\n\n",
    n
  );
  std::printf( "| double | float, converted | ratio |\n|---:|---:|---:|\n" );
  std::printf( "| %.1f | %.1f | %.3f |\n\n", td, tf, tf / td );

  // The vertex scan.
  std::printf(
    "The support's vertex scan over n vertices (x, y and z arrays), double against float\n"
    "converted on the load, the same scalar loop either way (the library's own scan,\n"
    "batch::furthest_along on the doubles, for scale). ns per scan, the best of 7, lower is\n"
    "better; ratio = float / double.\n\n"
  );
  std::printf(
    "| n | scalar double | scalar float | ratio | avx double | avx float | ratio | furthest_along "
    "(double) |\n|---:|---:|---:|---:|---:|---:|---:|---:|\n"
  );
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
    vec3      dirs[16];
    for( int k = 0; k < 16; ++k ) {
      dirs[k] = random_unit( rng );
    }
    fp64 s_d = 1e300, s_f = 1e300, s_l = 1e300, v_d = 1e300, v_f = 1e300;
    for( int run = 0; run < 7; ++run ) {
      uint32 acc   = 0;
      int64  start = os::ticks();
      for( int r = 0; r < reps; ++r ) {
        acc += scan_double( x, y, z, count, dirs[r & 15] );
      }
      fp64 t = ns_since( start, reps );
      s_d    = t < s_d ? t : s_d;
      start  = os::ticks();
      for( int r = 0; r < reps; ++r ) {
        acc += scan_float( xf, yf, zf, count, dirs[r & 15] );
      }
      t     = ns_since( start, reps );
      s_f   = t < s_f ? t : s_f;
      start = os::ticks();
      for( int r = 0; r < reps; ++r ) {
        acc += batch::furthest_along( x, y, z, count, dirs[r & 15] );
      }
      t   = ns_since( start, reps );
      s_l = t < s_l ? t : s_l;
#if defined( VECMATH_HAS_AVX2 )
      start = os::ticks();
      for( int r = 0; r < reps; ++r ) {
        acc += scan_double_avx( x, y, z, count, dirs[r & 15] );
      }
      t     = ns_since( start, reps );
      v_d   = t < v_d ? t : v_d;
      start = os::ticks();
      for( int r = 0; r < reps; ++r ) {
        acc += scan_float_avx( xf, yf, zf, count, dirs[r & 15] );
      }
      t   = ns_since( start, reps );
      v_f = t < v_f ? t : v_f;
#endif
      keep_value( acc );
    }
    if( scan_double( x, y, z, count, dirs[0] ) != scan_float( xf, yf, zf, count, dirs[0] ) ) {
      std::printf( "(the float scan picked another vertex)\n" );
    }
    std::printf(
      "| %u | %.1f | %.1f | %.3f | %.1f | %.1f | %.3f | %.1f |\n", count, s_d, s_f, s_f / s_d, v_d,
      v_f, v_f / v_d, s_l
    );
  }

  // Streaming over many shapes.
  std::printf(
    "\nWorld bounding boxes of n boxes, as a broad phase refreshes them every step: read each\n"
    "shape, write its box (48 bytes either way). ns per shape, the best of 7, lower is better;\n"
    "ratio = float / double. Bytes read per shape: double %zu, float %zu.\n\n",
    sizeof( shape ), sizeof( float_shape )
  );
  std::printf( "| n | double | float | ratio |\n|---:|---:|---:|---:|\n" );
  const std::size_t ns[2] = { 1024, std::size_t( 1 ) << 20 };
  for( std::size_t count : ns ) {
    shape       *sd  = arena.push_array<shape>( count );
    float_shape *sf  = arena.push_array<float_shape>( count );
    bounds      *out = arena.push_array<bounds>( count );
    for( std::size_t i = 0; i < count; ++i ) {
      sd[i] = make_box( random_unit( rng ) * 100.0, random_rotation( rng ), vec3( 0.5, 0.4, 0.3 ) );
      sf[i] = to_float( sd[i] );
    }
    const int reps = int( ( std::size_t( 1 ) << 22 ) / count ) + 1;
    fp64      bd = 1e300, bf = 1e300;
    for( int run = 0; run < 7; ++run ) {
      int64 start = os::ticks();
      for( int r = 0; r < reps; ++r ) {
        keep_value( bounds_double( sd, count, out ) );
      }
      fp64 t = ns_since( start, fp64( count ) * reps );
      bd     = t < bd ? t : bd;
      start  = os::ticks();
      for( int r = 0; r < reps; ++r ) {
        keep_value( bounds_float( sf, count, out ) );
      }
      t  = ns_since( start, fp64( count ) * reps );
      bf = t < bf ? t : bf;
    }
    std::printf( "| %zu | %.2f | %.2f | %.3f |\n", count, bd, bf, bf / bd );
  }
}

int main() {
  mem::growing_arena arena( 1 << 20, 1 << 20, std::size_t( 1 ) << 34 );
  mem::growing_arena scratch( 1 << 20, 1 << 20, std::size_t( 1 ) << 32 );
  xor_shift::Rng32   rng( 2010 );

  hulls h;
  vec3  pts[2000];
  for( int i = 0; i < 50; ++i ) {
    pts[i] = random_unit( rng ) * rng.drand( 0.2, 0.5 );
  }
  h.small = make_hull_data( pts, 50, arena, scratch );
  for( int i = 0; i < 2000; ++i ) {
    pts[i] = random_unit( rng ) * vec3( 0.6, 0.45, 0.35 );
  }
  h.big     = make_hull_data( pts, 2000, arena, scratch );
  h.small_r = round_hull( *h.small, arena );
  h.big_r   = round_hull( *h.big, arena );

  std::printf( "# Shapes stored in float, computed in double\n" );
  sizes( *h.big );
  contact_part( h, scratch );
  manifold_part( h, scratch );
  hull_part( arena, scratch );
  speed_part( h, arena, scratch );
  return 0;
}
