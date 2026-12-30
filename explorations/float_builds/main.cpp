// Float hulls from rounded vertices: today's converter against an exact rebuild.
//
// Every hull stores its vertices moved onto its centroid in fp64, so a float hull's vertices are
// those values rounded to fp32. Today's converter (convert_hull_dataf, convert_polygon_hullf)
// rounds them and keeps the double hull's faces and adjacency; on nearly flat faces the rounded
// vertices are then slightly non-convex and the climb can stop short. The plan's fix
// (plans: float builds, 0.4) rounds the vertices and builds again on them at tolerance 0, so the
// stored hull is the exact hull of what it stores. Rounding splits flat faces into triangles,
// some of them slivers, so this also tries the polygon layout's angle merge on the rebuild.
//
// Per kind and size it reports the hulls' structure and convexity, the climb against the scan,
// EPA's exits and errors in gjk_epa_contact, and the manifold against the double hull's.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

// The library's hooks this program sets (src/geometric/helpers/hooks.inl).
static unsigned epa_exit = 0; // why the last EPA run stopped, 0 when none ran
#define STYX_HOOK_EPA_EXIT( why ) epa_exit = why
static bool split_faces = true;
#define STYX_HOOK_SPLIT_FACES() split_faces

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;
namespace gh = styx::geometric::helpers;

namespace {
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
    for( ;; ) {
      const quat q(
        rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 )
      );
      const fp64 l = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
      if( l > 1e-3 && l <= 1 ) {
        return norm( q );
      }
    }
  }

  // The prism's rotation: its caps face rotate( ( 0, +-1, 0 ), prism_turn ).
  const quat prism_turn = norm( quat( 0.3, -0.5, 0.2, 0.8 ) );

  enum kind_id {
    kind_sphere = 0,
    kind_ellipsoid,
    kind_prism,
    kind_resting,
    kind_noisy_box,
    kind_exact_prism,  // a prism built at tolerance 0, so it keeps every rim point
    kind_exact_resting // those stacked cap on cap
  };

  // The double builds' options: tolerance 0 for the exact prisms, the default otherwise.
  quickhull_options build_options( int kind ) {
    quickhull_options qh;
    if( kind == kind_exact_prism || kind == kind_exact_resting ) {
      qh.tolerance = 0;
    }
    return qh;
  }

  // Points of the kind: a sphere, an ellipsoid (y 0.6, z 0.35), a prism on a target / 2-gon of
  // radius 0.8 and height 1 (8 points: a box) turned by prism_turn, or a box 1.6 by 1 by 1.2
  // with target points on its sides off them by up to 1e-4, turned the same way.
  uint32 make_points( int kind, uint32 target, xor_shift::Rng32 &rng, vec3 *out ) {
    uint32 n = 0;
    if( kind == kind_sphere || kind == kind_ellipsoid ) {
      for( ; n < target; ++n ) {
        out[n] = random_unit( rng );
        if( kind == kind_ellipsoid ) {
          out[n] = vec3( out[n].x, 0.6 * out[n].y, 0.35 * out[n].z );
        }
      }
      return n;
    }
    if( kind == kind_noisy_box ) {
      const vec3 half( 0.8, 0.5, 0.6 );
      for( int c = 0; c < 8; ++c ) {
        out[n++] = rotate(
          vec3( c & 1 ? half.x : -half.x, c & 2 ? half.y : -half.y, c & 4 ? half.z : -half.z ),
          prism_turn
        );
      }
      for( uint32 i = 0; i < target; ++i ) {
        const int  axis = int( i % 3 );
        const fp64 side = i % 2 == 0 ? 1.0 : -1.0;
        vec3       p(
          rng.drand( -half.x, half.x ), rng.drand( -half.y, half.y ), rng.drand( -half.z, half.z )
        );
        const fp64 off = side + rng.drand( -1e-4, 1e-4 );
        if( axis == 0 ) {
          p.x = off * half.x;
        } else if( axis == 1 ) {
          p.y = off * half.y;
        } else {
          p.z = off * half.z;
        }
        out[n++] = rotate( p, prism_turn );
      }
      return n;
    }
    for( uint32 j = 0; j < target / 2; ++j ) {
      const fp64 a = 6.283185307179586 * j / ( target / 2 );
      out[n++]     = rotate( vec3( 0.8 * std::cos( a ), -0.5, 0.8 * std::sin( a ) ), prism_turn );
      out[n++]     = rotate( vec3( 0.8 * std::cos( a ), 0.5, 0.8 * std::sin( a ) ), prism_turn );
    }
    return n;
  }

  // A hull's vertices rounded to fp32 as the converter stores them, widened back.
  uint32 rounded_vertices( const fp64 *x, const fp64 *y, const fp64 *z, uint32 n, vec3 *out ) {
    for( uint32 v = 0; v < n; ++v ) {
      out[v] = vec3( fp64( fp32( x[v] ) ), fp64( fp32( y[v] ) ), fp64( fp32( z[v] ) ) );
    }
    return n;
  }

  // The rebuild's vertices moved back to the rounded values it was built from: it stores them
  // minus its own centroid c, so x + c is within fp64's rounding of an fp32 value and rounds
  // back to it. mismatches counts any that don't come back to a value of `from`.
  fp64 *moved_back(
    const fp64 *x, fp64 c, uint32 padded, mem::growing_arena &a, uint32 &mismatches
  ) {
    fp64 *r = a.push_array<fp64>( padded );
    for( uint32 v = 0; v < padded; ++v ) {
      const fp64 back = x[v] + c;
      r[v]            = fp64( fp32( back ) );
      mismatches += std::fabs( r[v] - back ) > 1e-12 * ( 1 + std::fabs( back ) ) ? 1 : 0;
    }
    return r;
  }

  // The float hull of the rounded vertices rv, built again at tolerance 0.
  const hull_dataf *rebuilt_hull(
    const vec3 *rv, uint32 n, mem::growing_arena &out, mem::growing_arena &scratch,
    uint32 &mismatches
  ) {
    quickhull_options qh;
    qh.tolerance               = 0;
    const hull_data_reported b = make_hull_data_reported( rv, n, scratch, scratch, qh );
    hull_data                t = *b.hull;
    t.x = moved_back( b.hull->x, b.centroid.x, t.padded_count, scratch, mismatches );
    t.y = moved_back( b.hull->y, b.centroid.y, t.padded_count, scratch, mismatches );
    t.z = moved_back( b.hull->z, b.centroid.z, t.padded_count, scratch, mismatches );
    const hull_dataf *r = convert_hull_dataf( t, out );
    return r;
  }

  const polygon_hullf *rebuilt_polygons(
    const vec3 *rv, uint32 n, fp64 merge_angle, mem::growing_arena &out,
    mem::growing_arena &scratch, uint32 &mismatches
  ) {
    quickhull_options qh;
    qh.tolerance                  = 0;
    qh.merge_angle                = merge_angle;
    qh.merge_distance             = 1e-6;
    const polygon_hull_reported b = make_polygon_hull_reported( rv, n, scratch, scratch, qh );
    polygon_hull                t = *b.hull;
    t.x = moved_back( b.hull->x, b.centroid.x, t.padded_count, scratch, mismatches );
    t.y = moved_back( b.hull->y, b.centroid.y, t.padded_count, scratch, mismatches );
    t.z = moved_back( b.hull->z, b.centroid.z, t.padded_count, scratch, mismatches );
    return convert_polygon_hullf( t, out );
  }

  // A float polygon hull's faces, in fp64 on its stored values: each face's normal is the
  // Newell normal of its own corners. Bent: the largest spread of a face's corners along its
  // normal (0 for a flat face), relative to bound; above: the largest height of any vertex over
  // the plane through a face's highest corner, relative to bound (0 if no vertex is outside a
  // face). slivers: faces whose area is below 1e-6 of the surface.
  struct shape_check {
    fp64   bent, above;
    uint32 slivers;
  };

  shape_check check_polygons( const polygon_hullf &h ) {
    shape_check r     = { 0, 0, 0 };
    fp64        total = 0;
    fp64        areas[4096];
    for( uint32 f = 0; f < h.face_count && f < 4096; ++f ) {
      const uint32 a = h.face_first[f], e = h.face_first[f + 1];
      vec3         nn( 0, 0, 0 );
      for( uint32 i = a; i < e; ++i ) {
        const uint32 p = h.face_vertices[i];
        const uint32 q = h.face_vertices[i + 1 < e ? i + 1 : a];
        const vec3   u( h.x[p], h.y[p], h.z[p] ), w( h.x[q], h.y[q], h.z[q] );
        nn = nn + cross( u, w );
      }
      const fp64 l = len( nn );
      areas[f]     = 0.5 * l;
      total += areas[f];
      if( l == 0 ) {
        continue;
      }
      const vec3 n      = nn / l;
      fp64       offset = -1e300, lowest = 1e300;
      for( uint32 i = a; i < e; ++i ) {
        const uint32 p = h.face_vertices[i];
        const fp64   d = dot( n, vec3( h.x[p], h.y[p], h.z[p] ) );
        offset         = d > offset ? d : offset;
        lowest         = d < lowest ? d : lowest;
      }
      const fp64 bent = ( offset - lowest ) / h.bound;
      r.bent          = bent > r.bent ? bent : r.bent;
      for( uint32 v = 0; v < h.vertex_count; ++v ) {
        const fp64 above = ( dot( n, vec3( h.x[v], h.y[v], h.z[v] ) ) - offset ) / h.bound;
        r.above          = above > r.above ? above : r.above;
      }
    }
    for( uint32 f = 0; f < h.face_count && f < 4096; ++f ) {
      r.slivers += areas[f] < 1e-6 * total ? 1 : 0;
    }
    return r;
  }

  // The climb from the start table against the scan on a float hull: directions along each of
  // the double hull's face normals, each turned by 1e-9 to 1e-3, and random ones.
  struct climb_check {
    uint32 dirs, shorts;
    fp64   worst; // the largest shortfall along a unit direction
  };

  void check_climb(
    const hull_dataf &h, const hull_data &d, xor_shift::Rng32 &rng, climb_check &c
  ) {
    for( uint32 i = 0; i < 3 * d.face_count + 256; ++i ) {
      vec3 dir;
      if( i < 3 * d.face_count ) {
        const vec3 n = d.normals[i / 3];
        dir =
          i % 3 == 0 ? n : norm( n + random_unit( rng ) * std::pow( 10.0, rng.drand( -9, -3 ) ) );
      } else {
        dir = random_unit( rng );
      }
      const uint32 from = h.starts[gh::hull_start_cell( dir )];
      const uint32 a    = gh::hull_climb( h, from, dir );
      const uint32 s    = gh::hull_scan( h, dir );
      const fp64   da = gh::hull_dot( h, a, dir ), ds = gh::hull_dot( h, s, dir );
      ++c.dirs;
      if( da < ds ) {
        ++c.shorts;
        c.worst = ds - da > c.worst ? ds - da : c.worst;
      }
    }
  }

  void check_climb( const hull_data &h, xor_shift::Rng32 &rng, climb_check &c ) {
    for( uint32 i = 0; i < 3 * h.face_count + 256; ++i ) {
      vec3 dir;
      if( i < 3 * h.face_count ) {
        const vec3 n = h.normals[i / 3];
        dir =
          i % 3 == 0 ? n : norm( n + random_unit( rng ) * std::pow( 10.0, rng.drand( -9, -3 ) ) );
      } else {
        dir = random_unit( rng );
      }
      const uint32 from = h.starts[gh::hull_start_cell( dir )];
      const uint32 a    = gh::hull_climb( h, from, dir );
      const uint32 s    = gh::hull_scan( h, dir );
      const fp64   da = gh::hull_dot( h, a, dir ), ds = gh::hull_dot( h, s, dir );
      ++c.dirs;
      if( da < ds ) {
        ++c.shorts;
        c.worst = ds - da > c.worst ? ds - da : c.worst;
      }
    }
  }

  // How far the climb on a float hull can fall short along a unit direction. On a face whose
  // corners spread by `bent` along its normal, the climb can stop at a corner whose two edges
  // along the face don't rise, while a corner across the face is higher. Tilted by t from the
  // face's normal, edges of length e1, e2 at a corner that turns the outline by `turn` rise by at
  // least t min( e1, e2 ) sin( turn / 2 ) at the corner lowest along the tilt, so a stop needs t
  // below bent / that, and the shortfall is at most about
  // bent ( 1 + diameter / ( min( e1, e2 ) sin( turn / 2 ) ) ). On a many-sided face the turn is
  // small, so this grows about as ( diameter / edge )^2. The largest over the faces and corners,
  // in fp64 on the stored values.
  fp64 climb_bound( const hull_dataf &h ) {
    uint32 ids[4096];
    vec3   c[4096];
    fp64   r = 0;
    for( uint32 f = 0; f < h.face_count; ++f ) {
      const uint32 n = gh::hull_face( h, f, ids );
      vec3         nn( 0, 0, 0 );
      for( uint32 i = 0; i < n; ++i ) {
        c[i] = vec3( h.x[ids[i]], h.y[ids[i]], h.z[ids[i]] );
      }
      for( uint32 i = 0; i < n; ++i ) {
        nn = nn + cross( c[i], c[i + 1 < n ? i + 1 : 0] );
      }
      if( len( nn ) == 0 || n < 3 ) {
        continue;
      }
      const vec3 u   = norm( nn );
      fp64       top = -1e300, low = 1e300, diameter = 0, corner = 1e300;
      for( uint32 i = 0; i < n; ++i ) {
        const vec3 &p    = c[i];
        const vec3 &prev = c[i > 0 ? i - 1 : n - 1];
        const vec3 &next = c[i + 1 < n ? i + 1 : 0];
        const fp64  d    = dot( u, p );
        top              = d > top ? d : top;
        low              = d < low ? d : low;
        const vec3 a = p - prev, b = next - p;
        const fp64 la = len( a ), lb = len( b );
        // sin of half the turn: from the angle between the incoming and outgoing edges
        const fp64 cos_turn = dot( a, b ) / ( la * lb );
        const fp64 half     = std::sqrt( 0.5 * ( 1 - ( cos_turn < 1 ? cos_turn : 1 ) ) );
        const fp64 rise     = ( la < lb ? la : lb ) * half;
        corner              = rise < corner ? rise : corner;
        for( uint32 j = i + 1; j < n; ++j ) {
          const fp64 l = len( c[j] - p );
          diameter     = l > diameter ? l : diameter;
        }
      }
      const fp64 b = ( top - low ) * ( 1 + ( corner > 0 ? diameter / corner : 1e300 ) );
      r            = b > r ? b : r;
    }
    return r;
  }

  // The hulls EPA's allowance looks up: each float hull's climb bound, for hulls that climb.
  usize hull_bytes( const hull_dataf &h ) {
    return sizeof( hull_dataf ) + 12 * usize( h.padded_count ) + 12 * usize( h.face_count ) +
           8 * usize( h.face_count ) + 4 * usize( h.vertex_count + 1 ) +
           4 * usize( h.vertex_first[h.vertex_count] );
  }

  struct query {
    uint32 a, b;
    quat   ra, rb;
    vec3   offset;
  };

  // One variant's answers over the queries.
  struct answers {
    contact_res  *c;
    manifold_res *m;
    uint32        unconv; // queries with converged false
    uint32        passed; // EPA runs that stopped on passing its upper bound
    uint32        early;  // EPA runs that stopped other than converged
  };

  void collect(
    bool with_manifold, const shape_core *cores, const query *qs, uint32 nq,
    mem::growing_arena &scratch, answers &out
  ) {
    out.unconv = 0;
    out.passed = 0;
    out.early  = 0;
    for( uint32 i = 0; i < nq; ++i ) {
      const shape a{ vec3( 0, 0, 0 ), qs[i].ra, cores[qs[i].a] };
      const shape b{ qs[i].offset, qs[i].rb, cores[qs[i].b] };
      epa_exit = 0;
      if( with_manifold ) {
        out.m[i] = convex_manifold( a, b, scratch );
        out.c[i] = out.m[i].contact;
      } else {
        out.c[i] = gjk_epa_contact( a, b, scratch );
      }
      scratch.reset();
      out.unconv += out.c[i].converged ? 0 : 1;
      out.passed += epa_exit == 3 ? 1 : 0;
      out.early += epa_exit != 0 && epa_exit != 5 ? 1 : 0;
    }
  }

  // How far one variant's answers are from the reference's.
  struct errors {
    uint32 status;   // queries whose status (or manifold point count) differs
    fp64   distance; // largest |distance difference|
    fp64   normal;   // largest length of the normals' difference
    fp64   point;    // largest distance from a manifold point to the nearest matching one
  };

  errors compare( bool with_manifold, const answers &ref, const answers &other, uint32 nq ) {
    errors e = {};
    for( uint32 i = 0; i < nq; ++i ) {
      const contact_res &a = ref.c[i];
      const contact_res &b = other.c[i];
      if( a.status != b.status ) {
        ++e.status;
        continue;
      }
      const fp64 dd = std::fabs( a.distance - b.distance );
      const fp64 dn = len( a.normal - b.normal );
      e.distance    = dd > e.distance ? dd : e.distance;
      e.normal      = dn > e.normal ? dn : e.normal;
      if( with_manifold ) {
        const manifold_res &ma = ref.m[i];
        const manifold_res &mb = other.m[i];
        if( ma.count != mb.count ) {
          ++e.status;
          continue;
        }
        for( uint32 p = 0; p < ma.count; ++p ) {
          fp64 nearest = 1e300;
          for( uint32 q = 0; q < mb.count; ++q ) {
            const fp64 l = len( ma.points[p].point_a - mb.points[q].point_a );
            nearest      = l < nearest ? l : nearest;
          }
          e.point = nearest > e.point ? nearest : e.point;
        }
      }
    }
    return e;
  }

  NOINL fp64 time_queries(
    const shape_core *cores, const query *qs, uint32 nq, mem::growing_arena &scratch
  ) {
    fp64 acc = 0;
    for( uint32 i = 0; i < nq; ++i ) {
      const shape a{ vec3( 0, 0, 0 ), qs[i].ra, cores[qs[i].a] };
      const shape b{ qs[i].offset, qs[i].rb, cores[qs[i].b] };
      acc += gjk_epa_contact( a, b, scratch ).distance;
      scratch.reset();
    }
    return acc;
  }

  fp64 us_since( int64 start, fp64 calls ) {
    return fp64( os::ticks() - start ) * os::tick_seconds() * 1e6 / calls;
  }

  void run( bool quick ) {
#if defined( VECMATH_V4 )
    const char *level = "v4";
#elif defined( VECMATH_V3 )
    const char *level = "v3";
#elif defined( VECMATH_AVX )
    const char *level = "avx";
#elif defined( VECMATH_V2 )
    const char *level = "v2";
#elif defined( VECMATH_V1 )
    const char *level = "v1";
#elif defined( VECMATH_NEON )
    const char *level = "neon";
#else
    const char *level = "scalar";
#endif
    mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
    mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
    const uint32       nh = 32, nq = quick ? 128 : 2048;
    xor_shift::Rng32   rng( 2029 );
    vec3              *pts = arena.push_array<vec3>( 4096 );
    vec3              *rv  = arena.push_array<vec3>( 4096 );
    query             *qs  = arena.push_array<query>( nq ); // random pairs
    query             *qr  = arena.push_array<query>( nq ); // resting, cap on cap
    for( uint32 i = 0; i < nq; ++i ) {
      qs[i].a      = i % nh;
      qs[i].b      = ( i + 1 + i / nh ) % nh;
      qs[i].b      = qs[i].b == qs[i].a ? ( qs[i].a + 1 ) % nh : qs[i].b;
      qs[i].ra     = random_rotation( rng );
      qs[i].rb     = random_rotation( rng );
      qs[i].offset = random_unit( rng ) * rng.drand( 1.0, 2.4 );
      // B's lower cap on A's upper cap, turned by up to about 1e-3 (a quarter exactly aligned),
      // up to 1% apart or into each other.
      qr[i].a          = qs[i].a;
      qr[i].b          = qs[i].b;
      qr[i].ra         = quat( 0, 0, 0, 1 );
      const fp64 angle = i % 4 == 0 ? 0.0 : std::pow( 10.0, rng.drand( -6, -3 ) );
      const vec3 axis  = random_unit( rng );
      const fp64 s     = std::sin( angle / 2 );
      qr[i].rb         = norm( quat( axis.x * s, axis.y * s, axis.z * s, std::cos( angle / 2 ) ) );
      qr[i].offset     = rotate(
        vec3( rng.drand( -0.3, 0.3 ), 1.0 + rng.drand( -0.01, 0.01 ), rng.drand( -0.3, 0.3 ) ),
        prism_turn
      );
    }
    // Variants: 0 the double hull, 1 converted, 2 rebuilt (hull_data layout); 3 the double
    // polygon hull, 4 converted, 5 rebuilt, 6 rebuilt with the angle merge.
    answers ans[7];
    for( int v = 0; v < 7; ++v ) {
      ans[v].c = arena.push_array<contact_res>( nq );
      ans[v].m = arena.push_array<manifold_res>( nq );
    }
    const char *kinds[7] =
      { "sphere",      "ellipsoid",           "prism", "prism, resting", "noisy box",
        "exact prism", "exact prism, resting" };

    std::printf(
      "\n## Structure and build (level %s)\n\n"
      "%u hulls of each kind and size, means per hull. Vertices and faces of the double hull "
      "(D), the rounded vertices rebuilt (R) and that with the angle merge (M, polygon layout, "
      "1e-5 rad within 1e-6). C, the converter, has D's. Bent: the largest spread of a face's "
      "corners along its normal, over the hulls, relative to the hull's largest coordinate (0 = "
      "flat faces). Above: the largest height of a vertex over the plane through a face's highest "
      "corner, the same way (0 = every vertex inside every face). Slivers: faces below 1e-6 of the "
      "surface, per hull. Build: us per hull, "
      "best of 5, lower is better; last step = round, rebuild and store (hull_data layout); "
      "ratio = last step / double build. Moved back: rebuilt vertices that didn't return to "
      "an fp32 value (should be 0).\n\n"
      "| kind | points | vertices D, R | faces D, R | polygons D, R, M | bent C, R, M | above C, "
      "R, M | "
      "slivers R, M | build D | last step | ratio | moved back |\n"
      "|---|---:|---|---|---|---|---|---|---:|---:|---:|---:|\n",
      level, nh
    );
    // The rows of the later tables, kept until every kind is built.
    char   climb_rows[64][256], query_rows[64][320], manifold_rows[64][320], allow_rows[64][256];
    uint32 rows = 0;
    for( int kind = 0; kind < 7; ++kind ) {
      const uint32            sizes_round[] = { 16, 64, 128, 256, 512 };
      const uint32            sizes_prism[] = { 8, 16, 64, 128, 256 };
      const uint32            sizes_noisy[] = { 200, 1000 };
      const uint32            sizes_exact[] = { 128, 256, 512 };
      const uint32           *sizes         = kind <= kind_ellipsoid   ? sizes_round :
                                              kind == kind_noisy_box   ? sizes_noisy :
                                              kind >= kind_exact_prism ? sizes_exact :
                                                                         sizes_prism;
      const uint32            count = kind == kind_noisy_box ? 2 : kind >= kind_exact_prism ? 3 : 5;
      const bool              resting = kind == kind_resting || kind == kind_exact_resting;
      const quickhull_options qb      = build_options( kind );
      for( uint32 si = 0; si < count; ++si ) {
        const uint32       target = sizes[si];
        const usize        mark   = arena.pos();
        shape_core        *cores  = arena.push_array<shape_core>( 7 * nh );
        const hull_data  **dh     = arena.push_array<const hull_data *>( nh );
        const hull_dataf **rh     = arena.push_array<const hull_dataf *>( nh );
        const hull_dataf **ch     = arena.push_array<const hull_dataf *>( nh );
        fp64               vd = 0, vr = 0, fd = 0, fr = 0, pd = 0, pr = 0, pm = 0, sr = 0, sm = 0;
        fp64               bent[3] = { 0, 0, 0 }, above[3] = { 0, 0, 0 };
        uint32             mismatches = 0;
        fp64               t_build = 1e300, t_last = 1e300;
        const quat         one( 0, 0, 0, 1 );
        xor_shift::Rng32   prng( 77 + target + 1000 * kind );
        vec3              *all = arena.push_array<vec3>( usize( nh ) * ( target + 8 ) );
        uint32            *ns  = arena.push_array<uint32>( nh );
        for( uint32 k = 0; k < nh; ++k ) {
          ns[k] = make_points(
            kind == kind_resting || kind >= kind_exact_prism ? kind_prism : kind, target, prng,
            all + usize( k ) * ( target + 8 )
          );
        }
        for( uint32 k = 0; k < nh; ++k ) {
          const vec3      *p  = all + usize( k ) * ( target + 8 );
          const hull_data *hd = make_hull_data( p, ns[k], arena, scratch, qb ).hull;
          scratch.reset();
          const polygon_hull *hp = make_polygon_hull( p, ns[k], arena, scratch, qb ).hull;
          scratch.reset();
          const uint32 nv = rounded_vertices( hd->x, hd->y, hd->z, hd->vertex_count, rv );
          dh[k]           = hd;
          ch[k]           = convert_hull_dataf( *hd, arena );
          rh[k]           = rebuilt_hull( rv, nv, arena, scratch, mismatches );
          scratch.reset();
          const polygon_hullf *pc  = convert_polygon_hullf( *hp, arena );
          const uint32         np  = rounded_vertices( hp->x, hp->y, hp->z, hp->vertex_count, pts );
          const polygon_hullf *prb = rebuilt_polygons( pts, np, 0, arena, scratch, mismatches );
          scratch.reset();
          const polygon_hullf *pmb = rebuilt_polygons( pts, np, 1e-5, arena, scratch, mismatches );
          scratch.reset();
          cores[k]          = make_hull( vec3( 0, 0, 0 ), one, hd ).core;
          cores[nh + k]     = make_hull( vec3( 0, 0, 0 ), one, ch[k] ).core;
          cores[2 * nh + k] = make_hull( vec3( 0, 0, 0 ), one, rh[k] ).core;
          cores[3 * nh + k] = make_hull( vec3( 0, 0, 0 ), one, hp ).core;
          cores[4 * nh + k] = make_hull( vec3( 0, 0, 0 ), one, pc ).core;
          cores[5 * nh + k] = make_hull( vec3( 0, 0, 0 ), one, prb ).core;
          cores[6 * nh + k] = make_hull( vec3( 0, 0, 0 ), one, pmb ).core;
          vd += hd->vertex_count;
          vr += rh[k]->vertex_count;
          fd += hd->face_count;
          fr += rh[k]->face_count;
          pd += hp->face_count;
          pr += prb->face_count;
          pm += pmb->face_count;
          const shape_check c0    = check_polygons( *pc );
          const shape_check c1    = check_polygons( *prb );
          const shape_check c2    = check_polygons( *pmb );
          const shape_check cs[3] = { c0, c1, c2 };
          for( int v = 0; v < 3; ++v ) {
            bent[v]  = cs[v].bent > bent[v] ? cs[v].bent : bent[v];
            above[v] = cs[v].above > above[v] ? cs[v].above : above[v];
          }
          sr += c1.slivers;
          sm += c2.slivers;
        }
        // The double build against the last step, on the same hulls.
        for( int r = 0; r < 5; ++r ) {
          const usize m0    = arena.pos();
          int64       start = os::ticks();
          for( uint32 k = 0; k < nh; ++k ) {
            keep_value(
              make_hull_data( all + usize( k ) * ( target + 8 ), ns[k], arena, scratch, qb )
                .hull->vertex_count
            );
            scratch.reset();
          }
          const fp64 a = us_since( start, nh );
          arena.pop( arena.pos() - m0 );
          uint32 mm = 0;
          start     = os::ticks();
          for( uint32 k = 0; k < nh; ++k ) {
            const uint32 nv =
              rounded_vertices( dh[k]->x, dh[k]->y, dh[k]->z, dh[k]->vertex_count, rv );
            keep_value( rebuilt_hull( rv, nv, arena, scratch, mm )->vertex_count );
            scratch.reset();
          }
          const fp64 b = us_since( start, nh );
          arena.pop( arena.pos() - m0 );
          t_build = a < t_build ? a : t_build;
          t_last  = b < t_last ? b : t_last;
        }
        std::printf(
          "| %s | %u | %.0f, %.0f | %.0f, %.0f | %.0f, %.0f, %.0f | %.0e, %.0e, %.0e | %.0e, %.0e, "
          "%.0e | %.1f, %.1f | %.1f | %.1f | %.2f | %u |\n",
          kinds[kind], target, vd / nh, vr / nh, fd / nh, fr / nh, pd / nh, pr / nh, pm / nh,
          bent[0], bent[1], bent[2], above[0], above[1], above[2], sr / nh, sm / nh, t_build,
          t_last, t_last / t_build, mismatches
        );
        std::fflush( stdout );

        // The climb against the scan.
        climb_check      cc[3] = {};
        xor_shift::Rng32 crng( 5 + target );
        for( uint32 k = 0; k < nh; ++k ) {
          check_climb( *dh[k], crng, cc[0] );
          check_climb( *ch[k], *dh[k], crng, cc[1] );
          check_climb( *rh[k], *dh[k], crng, cc[2] );
        }
        std::snprintf(
          climb_rows[rows], 256, "| %s | %u | %.0f | %u | %u, %u, %u | %.0e, %.0e, %.0e |\n",
          kinds[kind], target, vd / nh, cc[0].dirs, cc[0].shorts, cc[1].shorts, cc[2].shorts,
          cc[0].worst, cc[1].worst, cc[2].worst
        );

        // gjk_epa_contact and the manifold.
        const query *q = resting ? qr : qs;
        for( int v = 0; v < 3; ++v ) {
          collect( false, cores + v * nh, q, nq, scratch, ans[v] );
        }
        const errors e1 = compare( false, ans[0], ans[1], nq );
        const errors e2 = compare( false, ans[0], ans[2], nq );
        std::snprintf(
          query_rows[rows], 320,
          "| %s | %u | %.0f | %u, %u, %u | %u, %u, %u | %u, %u | %.0e, %.0e | %.0e, %.0e |\n",
          kinds[kind], target, vd / nh, ans[0].passed, ans[1].passed, ans[2].passed, ans[0].early,
          ans[1].early, ans[2].early, e1.status, e2.status, e1.distance, e2.distance, e1.normal,
          e2.normal
        );
        for( int v = 0; v < 7; ++v ) {
          collect( true, cores + v * nh, q, nq, scratch, ans[v] );
        }
        const errors m1 = compare( true, ans[0], ans[1], nq );
        const errors m2 = compare( true, ans[0], ans[2], nq );
        const errors m4 = compare( true, ans[3], ans[4], nq );
        const errors m5 = compare( true, ans[3], ans[5], nq );
        const errors m6 = compare( true, ans[3], ans[6], nq );
        std::snprintf(
          manifold_rows[rows], 320,
          "| %s | %u | %u, %u | %.0e, %.0e | %.0e, %.0e | %u, %u, %u | %.0e, %.0e, %.0e | %.0e, "
          "%.0e, %.0e |\n",
          kinds[kind], target, m1.status, m2.status, m1.normal, m2.normal, m1.point, m2.point,
          m4.status, m5.status, m6.status, m4.normal, m5.normal, m6.normal, m4.point, m5.point,
          m6.point
        );
        // Each converter hull's climb bound against the climb's measured shortfall. (EPA's
        // allowance for it, measured here before, left the library with its hooks; the README
        // keeps those results.)
        fp64            *bounds    = arena.push_array<fp64>( nh );
        fp64             bound_top = 0, ratio_top = 0;
        xor_shift::Rng32 brng( 9 + target );
        for( uint32 k = 0; k < nh; ++k ) {
          bounds[k]       = climb_bound( *ch[k] );
          climb_check one = {};
          check_climb( *ch[k], *dh[k], brng, one );
          bound_top        = bounds[k] > bound_top ? bounds[k] : bound_top;
          const fp64 ratio = one.worst == 0 ? 0 : bounds[k] > 0 ? one.worst / bounds[k] : 1e300;
          ratio_top        = ratio > ratio_top ? ratio : ratio_top;
        }
        std::snprintf(
          allow_rows[rows], 256, "| %s | %u | %.0f | %.0e | %.2f |\n", kinds[kind], target, vd / nh,
          bound_top, ratio_top
        );
        ++rows;
        arena.pop( arena.pos() - mark );
      }
    }
    std::printf(
      "\n## The climb against the scan (level %s)\n\n"
      "Per kind and size, over the hulls: directions along each of the double hull's face "
      "normals, each also turned by 1e-9 to 1e-3, and 256 random ones. Short: directions where "
      "the climb's vertex is below the scan's along d, for the double hull (D), the converter "
      "(C) and the rebuild (R); worst: the largest shortfall along a unit d (hulls about 1 "
      "across). Lower is better.\n\n"
      "| kind | points | vertices | directions | short D, C, R | worst D, C, R |\n"
      "|---|---:|---:|---:|---|---|\n",
      level
    );
    for( uint32 r = 0; r < rows; ++r ) {
      std::printf( "%s", climb_rows[r] );
    }
    std::printf(
      "\n## gjk_epa_contact (level %s)\n\n"
      "%u queries per kind and size (the resting prisms stacked cap on cap), the library's "
      "float hulls as they are (climbing from hull_climb_verticesf). Passed: EPA runs that "
      "stopped on passing their upper bound; early: runs that stopped other than converged; for "
      "D, C and R. Against D for C and R: status changed, the largest |distance difference| and "
      "the largest length of the normals' difference. Lower is better.\n\n"
      "| kind | points | vertices | passed D, C, R | early D, C, R | status C, R | max distance C, "
      "R | max normal C, R |\n"
      "|---|---:|---:|---|---|---|---|---|\n",
      level, nq
    );
    for( uint32 r = 0; r < rows; ++r ) {
      std::printf( "%s", query_rows[r] );
    }
    std::printf(
      "\n## manifold (level %s)\n\n"
      "The same queries. hull_data layout: C and R against the double hull D; polygon layout: "
      "C, R and M against the double polygon hull. Status: queries whose status or point count "
      "differs; normal: the largest length of the normals' difference; point: the largest "
      "distance from a reference point to the nearest point of the other manifold, with the "
      "same count. Lower is better.\n\n"
      "| kind | points | status C, R | normal C, R | point C, R | polygons: status C, R, M | "
      "normal C, R, M | point C, R, M |\n"
      "|---|---:|---|---|---|---|---|---|\n",
      level
    );
    for( uint32 r = 0; r < rows; ++r ) {
      std::printf( "%s", manifold_rows[r] );
    }
    std::printf(
      "\n## The converter's climb bound (level %s)\n\n"
      "Each float hull made by the converter gets a climb bound, bent ( 1 + diameter / ( edge sin( "
      "turn / 2 ) ) ) over its faces and corners. Bound: the largest over the hulls (hulls about 1 "
      "across). Measured / bound: the largest ratio of a hull's measured climb shortfall (the "
      "climb table's directions) to its bound; at most 1 if the bound holds.\n\n"
      "| kind | points | vertices | bound | measured / bound |\n"
      "|---|---:|---:|---:|---:|\n",
      level
    );
    for( uint32 r = 0; r < rows; ++r ) {
      std::printf( "%s", allow_rows[r] );
    }
  }
  // EPA on today's float hulls (split faces, the climb reading the corners across them), as
  // the library runs it: allowing half of fp32's spacing at a float hull's largest coordinate
  // in its bound checks (helpers::epa_storage_scale), against the double hull.
  void epa_scale( bool quick ) {
#if defined( VECMATH_V4 )
    const char *level = "v4";
#elif defined( VECMATH_V3 )
    const char *level = "v3";
#elif defined( VECMATH_AVX )
    const char *level = "avx";
#elif defined( VECMATH_V2 )
    const char *level = "v2";
#elif defined( VECMATH_V1 )
    const char *level = "v1";
#elif defined( VECMATH_NEON )
    const char *level = "neon";
#else
    const char *level = "scalar";
#endif
    mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
    mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
    const uint32       nh = 32, nq = quick ? 128 : 2048;
    xor_shift::Rng32   rng( 2029 );
    query             *qs = arena.push_array<query>( nq ); // random pairs
    query             *qr = arena.push_array<query>( nq ); // resting, cap on cap
    for( uint32 i = 0; i < nq; ++i ) {
      qs[i].a          = i % nh;
      qs[i].b          = ( i + 1 + i / nh ) % nh;
      qs[i].b          = qs[i].b == qs[i].a ? ( qs[i].a + 1 ) % nh : qs[i].b;
      qs[i].ra         = random_rotation( rng );
      qs[i].rb         = random_rotation( rng );
      qs[i].offset     = random_unit( rng ) * rng.drand( 1.0, 2.4 );
      qr[i].a          = qs[i].a;
      qr[i].b          = qs[i].b;
      qr[i].ra         = quat( 0, 0, 0, 1 );
      const fp64 angle = i % 4 == 0 ? 0.0 : std::pow( 10.0, rng.drand( -6, -3 ) );
      const vec3 axis  = random_unit( rng );
      const fp64 s     = std::sin( angle / 2 );
      qr[i].rb         = norm( quat( axis.x * s, axis.y * s, axis.z * s, std::cos( angle / 2 ) ) );
      qr[i].offset     = rotate(
        vec3( rng.drand( -0.3, 0.3 ), 1.0 + rng.drand( -0.01, 0.01 ), rng.drand( -0.3, 0.3 ) ),
        prism_turn
      );
    }
    // Variants: 0 the double hull, 1 the float hull.
    answers ans[2];
    for( int v = 0; v < 2; ++v ) {
      ans[v].c = arena.push_array<contact_res>( nq );
      ans[v].m = nullptr;
    }
    std::printf(
      "\n## EPA's scale on float hulls (level %s)\n\n"
      "%u gjk_epa_contact queries per row between %u hulls; F is the library's float hull "
      "(convert_hull_dataf, EPA allowing half of fp32's spacing in its bound checks), D the double "
      "hull. EPA: "
      "mean iterations per query; early: F's runs that stopped other than converged; time: ns "
      "per query, best of 5, and F's as a ratio to D's (lower is better); distance and normal: "
      "the largest |distance difference| and normals' difference against D (lower is "
      "better).\n\n"
      "| kind | points | vertices | EPA D, F | early F | D ns | time F / D | distance | normal |\n"
      "|---|---:|---:|---|---:|---:|---:|---:|---:|\n",
      level, nq, nh
    );
    const int    kinds[6] = { kind_sphere,      kind_prism,         kind_resting,
                              kind_exact_prism, kind_exact_resting, kind_exact_resting };
    const uint32 sizes[6] = { 512, 256, 256, 256, 256, 512 };
    const char  *names[6] =
      { "sphere",
        "prism",
        "prism, resting",
        "exact prism",
        "exact prism, resting",
        "exact prism, resting" };
    for( int ki = 0; ki < 6; ++ki ) {
      const int               kind    = kinds[ki];
      const bool              resting = kind == kind_resting || kind == kind_exact_resting;
      const quickhull_options qb      = build_options( kind );
      const usize             mark    = arena.pos();
      shape_core             *cores   = arena.push_array<shape_core>( 2 * nh );
      vec3                   *p       = arena.push_array<vec3>( sizes[ki] + 8 );
      xor_shift::Rng32        prng( 77 + sizes[ki] + 1000 * kind );
      fp64                    verts = 0;
      for( uint32 k = 0; k < nh; ++k ) {
        const uint32 n = make_points(
          kind == kind_resting || kind >= kind_exact_prism ? kind_prism : kind, sizes[ki], prng, p
        );
        const hull_data  *hd = make_hull_data( p, n, arena, scratch, qb ).hull;
        const hull_dataf *hf = convert_hull_dataf( *hd, arena );
        scratch.reset();
        cores[k]      = make_hull( vec3( 0, 0, 0 ), quat( 0, 0, 0, 1 ), hd ).core;
        cores[nh + k] = make_hull( vec3( 0, 0, 0 ), quat( 0, 0, 0, 1 ), hf ).core;
        verts += hd->vertex_count;
      }
      const query *q = resting ? qr : qs;
      fp64         iters[2], ns[2];
      for( int v = 0; v < 2; ++v ) {
        const shape_core *use = v == 0 ? cores : cores + nh;
        collect( false, use, q, nq, scratch, ans[v] );
        fp64 sum = 0;
        for( uint32 i = 0; i < nq; ++i ) {
          sum += ans[v].c[i].epa_iterations;
        }
        iters[v] = sum / nq;
        ns[v]    = 1e300;
        for( int r = 0; r < 5; ++r ) {
          const int64 start = os::ticks();
          keep_value( time_queries( use, q, nq, scratch ) );
          const fp64 t = us_since( start, nq ) * 1000;
          ns[v]        = t < ns[v] ? t : ns[v];
        }
      }
      const errors e = compare( false, ans[0], ans[1], nq );
      std::printf(
        "| %s | %u | %.0f | %.2f, %.2f | %u | %.0f | %.2f | %.0e | %.0e |\n", names[ki], sizes[ki],
        verts / nh, iters[0], iters[1], ans[1].early, ns[0], ns[1] / ns[0], e.distance, e.normal
      );
      std::fflush( stdout );
      arena.pop( arena.pos() - mark );
    }
  }
} // namespace

int main( int argc, char **argv ) {
  const bool quick = argc > 2 && std::strcmp( argv[2], "quick" ) == 0;
  if( argc > 1 && std::strcmp( argv[1], "epa" ) == 0 ) {
    epa_scale( quick ); // on the hulls as the library builds them today
    return 0;
  }
  split_faces = false; // measured on the hulls as built before the face split
  run( argc > 1 && std::strcmp( argv[1], "quick" ) == 0 );
  return 0;
}
