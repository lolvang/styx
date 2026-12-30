// Split hulls: the library's split of hull faces of 5 or more corners into pieces of up to 4
// corners, with each piece's own corners lowered under its parent's planes
// (helpers::hull_split_form), against the same hulls unsplit (the hook STYX_HOOK_SPLIT_FACES
// false).
//
// Per kind and size it reports the structure and build cost, convexity and the support's
// shortfall against the furthest vertex, the time of gjk_epa_contact and manifold, and the
// answers of gjk_epa_contact, manifold and cap_manifold against the unsplit double hull's. The
// manifold uses the piece hull_feature picks (no hook), so its area is compared with the
// unsplit hull's, which uses the whole face.

#include <cmath>
#include <cstdio>
#include <cstring>

#include "../../src/types/types.h"

#include "../../src/os/os.h"

// The library's hooks this program sets (src/geometric/helpers/hooks.inl).
static unsigned epa_exit = 0; // why the last EPA run stopped, 0 when none ran
#define STYX_HOOK_EPA_EXIT( why ) epa_exit = why
static bool split_faces = true;
#define STYX_HOOK_SPLIT_FACES() split_faces
// The build's phases, in ticks: 1 to 5 the lean hull's, 6 the converter's lowering.
static styx::int64 split_ticks[7] = {};
static styx::int64 split_at       = 0;
static void        lean_phase( unsigned phase ) {
  const styx::int64 now = styx::os::ticks();
  split_ticks[phase] += now - split_at;
  split_at = now;
}
#define STYX_HOOK_LEAN_PHASE( phase ) lean_phase( phase )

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

  vec3 hp( const hull_data &h, uint32 v ) { return vec3( h.x[v], h.y[v], h.z[v] ); }
  vec3 hp( const hull_dataf &h, uint32 v ) { return vec3( h.x[v], h.y[v], h.z[v] ); }

  vec3 newell_normal( const vec3 *c, uint32 n ) {
    vec3 s( 0, 0, 0 );
    for( uint32 i = 0; i < n; ++i ) {
      const vec3 &a = c[i], &b = c[( i + 1 ) % n];
      s += vec3(
        ( a.y - b.y ) * ( a.z + b.z ), ( a.z - b.z ) * ( a.x + b.x ), ( a.x - b.x ) * ( a.y + b.y )
      );
    }
    return norm( s );
  }

  // ---- Checks
  // -----------------------------------------------------------------------------------

  fp64 largest_coordinate( const hull_data &h ) {
    fp64 b = 0;
    for( uint32 v = 0; v < h.vertex_count; ++v ) {
      b = std::fmax(
        b, std::fmax( std::fabs( h.x[v] ), std::fmax( std::fabs( h.y[v] ), std::fabs( h.z[v] ) ) )
      );
    }
    return b;
  }

  fp64 largest_coordinate( const hull_dataf &h ) {
    fp64 b = 0;
    for( uint32 v = 0; v < h.vertex_count; ++v ) {
      b = std::fmax(
        b, std::fmax(
             std::fabs( fp64( h.x[v] ) ),
             std::fmax( std::fabs( fp64( h.y[v] ) ), std::fabs( fp64( h.z[v] ) ) )
           )
      );
    }
    return b;
  }

  vec3 normal_of( const hull_data &h, uint32 f ) { return h.normals[f]; }
  vec3 normal_of( const hull_dataf &h, uint32 f ) { return vec3( h.nx[f], h.ny[f], h.nz[f] ); }

  usize hull_bytes( const hull_data &h ) {
    return sizeof( hull_data ) + 24 * usize( h.padded_count ) + 32 * usize( h.face_count ) +
           4 * usize( h.vertex_count + 1 ) +
           ( h.vertex_across != nullptr ? 8 : 4 ) * usize( h.vertex_first[h.vertex_count] );
  }

  usize hull_bytes( const hull_dataf &h ) {
    return sizeof( hull_dataf ) + 12 * usize( h.padded_count ) + 20 * usize( h.face_count ) +
           4 * usize( h.vertex_count + 1 ) +
           ( h.vertex_across != nullptr ? 8 : 4 ) * usize( h.vertex_first[h.vertex_count] );
  }

  // A copy of the hull without the corners across its faces: its climb is the plain one, which
  // stops where no neighbour is higher (the library's before the check).
  const hull_data *plain( const hull_data *h, mem::arena_ref a ) {
    hull_data *r     = a.push<hull_data>( *h );
    r->vertex_across = nullptr;
    return r;
  }

  const hull_dataf *plain( const hull_dataf *h, mem::arena_ref a ) {
    hull_dataf *r    = a.push<hull_dataf>( *h );
    r->vertex_across = nullptr;
    return r;
  }

  // Whether run() measures the plain climb (trace, checked) instead of the library's.
  bool plain_climb = false;

  // How far the hull's surface is from convex: the largest height of any vertex over a face's
  // plane through the face's highest corner, along its normal recomputed from its corners,
  // relative to the largest coordinate (0 = convex). Faces of 3 or 4 corners only: a bigger face
  // is bent by itself.
  fp64 above_of( const hull_data &h, uint32 *ids ) {
    const fp64 bound = largest_coordinate( h );
    fp64       worst = 0;
    vec3       pc[4];
    for( uint32 f = 0; f < h.face_count; ++f ) {
      const uint32 n = gh::hull_face( h, f, ids );
      if( n > 4 ) {
        continue;
      }
      for( uint32 i = 0; i < n; ++i ) {
        pc[i] = hp( h, ids[i] );
      }
      const vec3 u   = newell_normal( pc, n );
      fp64       top = -1e300;
      for( uint32 i = 0; i < n; ++i ) {
        top = std::fmax( top, dot( u, pc[i] ) );
      }
      for( uint32 v = 0; v < h.vertex_count; ++v ) {
        worst = std::fmax( worst, dot( u, hp( h, v ) ) - top );
      }
    }
    return worst / bound;
  }

  fp64 above_of( const hull_dataf &h, uint32 *ids ) {
    const fp64 bound = largest_coordinate( h );
    fp64       worst = 0;
    vec3       pc[4];
    for( uint32 f = 0; f < h.face_count; ++f ) {
      const uint32 n = gh::hull_face( h, f, ids );
      if( n > 4 ) {
        continue;
      }
      for( uint32 i = 0; i < n; ++i ) {
        pc[i] = hp( h, ids[i] );
      }
      const vec3 u   = newell_normal( pc, n );
      fp64       top = -1e300;
      for( uint32 i = 0; i < n; ++i ) {
        top = std::fmax( top, dot( u, pc[i] ) );
      }
      for( uint32 v = 0; v < h.vertex_count; ++v ) {
        worst = std::fmax( worst, dot( u, hp( h, v ) ) - top );
      }
    }
    return worst / bound;
  }

  // The support's shortfall below the furthest vertex, relative to the largest coordinate: the
  // largest, and the directions short by more than 1e-12 (double) or 1e-9 (float) of it.
  struct support_check {
    fp64   short_by;
    uint32 short_count;
  };

  support_check check_support( const hull_data &h, const vec3 *dirs, uint32 nd ) {
    const fp64    bound = largest_coordinate( h );
    support_check r     = { 0, 0 };
    for( uint32 i = 0; i < nd; ++i ) {
      const uint32 v     = gh::hull_support_from( h, dirs[i], gh::hull_no_warm ).vertex;
      const fp64   got   = dot( hp( h, v ), dirs[i] );
      fp64         truth = -1e300;
      for( uint32 w = 0; w < h.vertex_count; ++w ) {
        truth = std::fmax( truth, dot( hp( h, w ), dirs[i] ) );
      }
      const fp64 s = ( truth - got ) / bound;
      r.short_by   = std::fmax( r.short_by, s );
      r.short_count += s > 1e-12 ? 1 : 0;
    }
    return r;
  }

  // TRACE: with "trace", each float hull's worst short direction above trace_above is described:
  // where the climb stopped and where the furthest vertex is, on the rim and in height, and the
  // faces round the stop.
  bool trace_on    = false;
  fp64 trace_above = 2e-7;

  // A vertex in the prism's frame: its angle round the axis (in rim steps of 2 pi / rim) and its
  // height along the axis.
  struct rim_pos {
    fp64 step;
    fp64 height;
  };

  rim_pos rim_of( const vec3 &p, uint32 rim ) {
    const vec3 q = rotate( p, conj( prism_turn ) );
    fp64       a = std::atan2( q.z, q.x );
    a            = a < 0 ? a + 6.283185307179586 : a;
    return { a / 6.283185307179586 * rim, q.y };
  }

  void trace_case( const hull_dataf &h, const vec3 &d, uint32 v, uint32 w, fp64 s ) {
    const uint32  rim = h.vertex_count / 2;
    const vec3    dl  = rotate( d, conj( prism_turn ) );
    const rim_pos pv = rim_of( hp( h, v ), rim ), pw = rim_of( hp( h, w ), rim );
    std::printf(
      "trace: %u vertices, piece_first %u, faces %u; short %.1e; d in the prism's frame (%.3e, "
      "%.12f, %.3e)\n",
      h.vertex_count, h.piece_first, h.face_count, s, dl.x, dl.y, dl.z
    );
    std::printf(
      "  stop %u at rim step %.3f height %.9e; best %u at rim step %.3f height %.9e\n", v, pv.step,
      pv.height, w, pw.step, pw.height
    );
    // The faces round v: each from the edge v -> u, closed by walking.
    const fp64 dv = dot( hp( h, v ), d );
    uint32     ids[64];
    for( uint32 k = h.vertex_first[v]; k < h.vertex_first[v + 1]; ++k ) {
      uint32 n = 0, a = v, b = h.vertex_neighbours[k];
      ids[n++] = a;
      while( b != v && n < 64 ) {
        ids[n++]       = b;
        const uint32 c = gh::hull_after( h, b, a );
        a              = b;
        b              = c;
      }
      std::printf( "  face of %u corners:", n );
      for( uint32 i = 0; i < n && i < 8; ++i ) {
        const rim_pos pc = rim_of( hp( h, ids[i] ), rim );
        std::printf(
          " [%u step %.2f h %+.2e above %+.2e]%s", ids[i], pc.step, pc.height - pv.height,
          ( dot( hp( h, ids[i] ), d ) - dv ) / largest_coordinate( h ), ids[i] == w ? "*" : ""
        );
      }
      std::printf( "\n" );
    }
  }

  support_check check_support( const hull_dataf &h, const vec3 *dirs, uint32 nd ) {
    const fp64    bound = largest_coordinate( h );
    support_check r     = { 0, 0 };
    fp64          worst = 0;
    uint32        wi = 0, wv = 0, ww = 0;
    for( uint32 i = 0; i < nd; ++i ) {
      const uint32 v     = gh::hull_support_from( h, dirs[i], gh::hull_no_warm ).vertex;
      const fp64   got   = dot( hp( h, v ), dirs[i] );
      fp64         truth = -1e300;
      uint32       best  = v;
      for( uint32 w = 0; w < h.vertex_count; ++w ) {
        const fp64 x = dot( hp( h, w ), dirs[i] );
        if( x > truth ) {
          truth = x;
          best  = w;
        }
      }
      const fp64 s = ( truth - got ) / bound;
      r.short_by   = std::fmax( r.short_by, s );
      r.short_count += s > 1e-9 ? 1 : 0;
      if( s > worst ) {
        worst = s;
        wi    = i;
        wv    = v;
        ww    = best;
      }
    }
    if( trace_on && h.piece_first != 0 && worst > trace_above ) {
      trace_case( h, dirs[wi], wv, ww, worst );
    }
    return r;
  }

  void worst_into( support_check &acc, const support_check &c ) {
    acc.short_by = std::fmax( acc.short_by, c.short_by );
    acc.short_count += c.short_count;
  }

  struct query {
    uint32 a, b;
    quat   ra, rb;
    vec3   offset;
  };

  struct answers {
    contact_res      *c;
    manifold_res     *m;
    manifold_res     *cap;
    manifold_history *h;      // the settled manifold's history, for its time
    uint32            early;  // EPA runs that stopped other than converged
    uint32            frames; // the most frames a manifold took to settle
  };

  // The manifold's options for frames run on one pose: the pose shortcut, the warm query and
  // the pecking order off, so a frame differs from the one before only by its faces' depths.
  manifold_options settle_options() {
    manifold_options o;
    o.still_move = 0;
    o.warm_query = false;
    o.pick_keep  = 0;
    return o;
  }

  // The manifold run frame after frame on one pose, its history fed back, until its split faces'
  // depths stop rising (helpers::refine_feature): the manifold of a resting pair once settled.
  // h is the last history, frames the frames it took.
  manifold_res settled_manifold(
    const shape &a, const shape &b, mem::growing_arena &scratch, manifold_history &h, uint32 &frames
  ) {
    const manifold_options o = settle_options();
    h                        = manifold_history();
    manifold_res m           = convex_manifold( a, b, scratch, 0.01, vec3( 0, 0, 0 ), h, o );
    scratch.reset();
    frames = 1;
    while( m.refine_rising && frames < 16 ) {
      h = manifold_history_of( m, a, b );
      m = convex_manifold( a, b, scratch, 0.01, vec3( 0, 0, 0 ), h, o );
      scratch.reset();
      ++frames;
    }
    h = manifold_history_of( m, a, b );
    return m;
  }

  void collect(
    const shape_core *cores, const query *qs, uint32 nq, mem::growing_arena &scratch, answers &out
  ) {
    out.early  = 0;
    out.frames = 0;
    cap_manifold_options four; // manifold_area() below takes at most 4 points
    four.point_limit = 4;
    for( uint32 i = 0; i < nq; ++i ) {
      const shape a{ vec3( 0, 0, 0 ), qs[i].ra, cores[qs[i].a] };
      const shape b{ qs[i].offset, qs[i].rb, cores[qs[i].b] };
      epa_exit = 0;
      out.c[i] = gjk_epa_contact( a, b, scratch );
      out.early += epa_exit != 0 && epa_exit != 5 ? 1 : 0;
      scratch.reset();
      uint32 frames = 0;
      out.m[i]      = settled_manifold( a, b, scratch, out.h[i], frames );
      out.frames    = frames > out.frames ? frames : out.frames;
      out.cap[i] =
        convex_cap_manifold( a, b, scratch, 0.01, vec3( 0, 0, 0 ), manifold_history(), four );
      scratch.reset();
    }
  }

  struct errors {
    uint32 status;   // contacts whose status differs
    fp64   distance; // largest |distance difference|
    fp64   normal;   // largest length of the normals' difference
    uint32 counts;   // manifolds whose point count differs
    fp64   area;     // largest relative difference of the manifolds' areas
    uint32 cap_counts;
    fp64   cap_area;
  };

  // The area of the convex hull of a manifold's points, on the plane across its normal.
  fp64 manifold_area( const manifold_res &m ) {
    if( m.count < 3 ) {
      return 0;
    }
    const vec3 n = norm( m.normal );
    const vec3 a = std::fabs( n.x ) < 0.6 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 );
    const vec3 e = norm( cross( n, a ) ), f = cross( n, e );
    fp64       u[4], v[4];
    for( uint32 k = 0; k < m.count; ++k ) {
      u[k] = dot( m.points[k].point_a, e );
      v[k] = dot( m.points[k].point_a, f );
    }
    fp64 best = 0;
    for( uint32 i = 0; i < m.count; ++i ) {
      for( uint32 j = i + 1; j < m.count; ++j ) {
        for( uint32 k = j + 1; k < m.count; ++k ) {
          best = std::fmax(
            best,
            0.5 * std::fabs( ( u[j] - u[i] ) * ( v[k] - v[i] ) - ( u[k] - u[i] ) * ( v[j] - v[i] ) )
          );
        }
      }
    }
    if( m.count == 4 ) {
      const uint32 orders[3][4] = { { 0, 1, 2, 3 }, { 0, 2, 1, 3 }, { 0, 1, 3, 2 } };
      for( int o = 0; o < 3; ++o ) {
        fp64 s2 = 0;
        for( int k = 0; k < 4; ++k ) {
          const uint32 p = orders[o][k], q = orders[o][( k + 1 ) % 4];
          s2 += u[p] * v[q] - u[q] * v[p];
        }
        best = std::fmax( best, 0.5 * std::fabs( s2 ) );
      }
    }
    return best;
  }

  void compare_manifold(
    const manifold_res &a, const manifold_res &b, uint32 &counts, fp64 &area
  ) {
    if( a.count != b.count ) {
      ++counts;
      return;
    }
    const fp64 x = manifold_area( a ), y = manifold_area( b ), top = std::fmax( x, y );
    if( top > 1e-12 ) {
      area = std::fmax( area, std::fabs( x - y ) / top );
    }
  }

  // The manifold's area against the reference's, over queries where both have 3 or more
  // points: the smallest ratio, and the queries below 0.9 of it.
  struct area_ratio {
    fp64   least;
    uint32 below;
    uint32 compared;
  };

  area_ratio compare_area( const answers &ref, const answers &other, uint32 nq ) {
    area_ratio r = { 1, 0, 0 };
    for( uint32 i = 0; i < nq; ++i ) {
      const fp64 a = manifold_area( ref.m[i] ), b = manifold_area( other.m[i] );
      if( a <= 1e-12 || ref.m[i].count < 3 || other.m[i].count < 3 ) {
        continue;
      }
      r.least = std::fmin( r.least, b / a );
      r.below += b < 0.9 * a ? 1 : 0;
      ++r.compared;
    }
    return r;
  }

  // Each query's manifold once settled: with the settled history, the pose shortcut off.
  NOINL fp64 time_manifolds(
    const shape_core *cores, const query *qs, uint32 nq, const manifold_history *hs,
    mem::growing_arena &scratch
  ) {
    fp64                   acc = 0;
    const manifold_options o   = settle_options();
    for( uint32 i = 0; i < nq; ++i ) {
      const shape a{ vec3( 0, 0, 0 ), qs[i].ra, cores[qs[i].a] };
      const shape b{ qs[i].offset, qs[i].rb, cores[qs[i].b] };
      acc += fp64( convex_manifold( a, b, scratch, 0.01, vec3( 0, 0, 0 ), hs[i], o ).count );
      scratch.reset();
    }
    return acc;
  }

  errors compare( const answers &ref, const answers &other, uint32 nq ) {
    errors e = {};
    for( uint32 i = 0; i < nq; ++i ) {
      const contact_res &a = ref.c[i];
      const contact_res &b = other.c[i];
      if( a.status != b.status ) {
        ++e.status;
      } else {
        e.distance = std::fmax( e.distance, std::fabs( a.distance - b.distance ) );
        e.normal   = std::fmax( e.normal, len( a.normal - b.normal ) );
      }
      compare_manifold( ref.m[i], other.m[i], e.counts, e.area );
      compare_manifold( ref.cap[i], other.cap[i], e.cap_counts, e.cap_area );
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

  // The largest distance between the same vertex of two hulls, relative to the first's largest
  // coordinate.
  fp64 moved_of( const hull_data &a, const hull_data &b ) {
    fp64 m = 0;
    for( uint32 v = 0; v < a.vertex_count; ++v ) {
      m = std::fmax( m, len( hp( a, v ) - hp( b, v ) ) );
    }
    return m / largest_coordinate( a );
  }

  fp64 moved_of( const hull_dataf &a, const hull_dataf &b ) {
    fp64 m = 0;
    for( uint32 v = 0; v < a.vertex_count; ++v ) {
      m = std::fmax( m, len( hp( a, v ) - hp( b, v ) ) );
    }
    return m / largest_coordinate( a );
  }

  // Which face of A's split hull the manifold's normal picks, as hull_feature would: a piece
  // split off past the first (child), a big face's first piece (top), or another face.
  struct picks {
    uint32 child, top, other;
  };

  picks picked(
    const hull_data *const *split, const hull_data *const *whole, const query *qs,
    const manifold_res *m, uint32 nq, uint32 *ids
  ) {
    picks r = { 0, 0, 0 };
    for( uint32 i = 0; i < nq; ++i ) {
      if( m[i].count == 0 ) {
        continue;
      }
      const hull_data &h    = *split[qs[i].a];
      const vec3       l    = rotate( norm( m[i].normal ), conj( qs[i].ra ) );
      uint32           best = 0;
      fp64             top  = -2;
      for( uint32 f = 0; f < h.face_count; ++f ) {
        const fp64 d = std::fabs( dot( h.normals[f], l ) );
        if( d > top ) {
          top  = d;
          best = f;
        }
      }
      if( h.piece_first != 0 && best >= h.piece_first ) {
        ++r.child;
      } else if( h.piece_first != 0 && gh::hull_face( *whole[qs[i].a], best, ids ) >= 5 ) {
        ++r.top;
      } else {
        ++r.other;
      }
    }
    return r;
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
    query             *qs = arena.push_array<query>( nq ); // random pairs
    query             *qr = arena.push_array<query>( nq ); // resting, cap on cap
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
    // Variants: 0 the double hull unsplit (D0), 1 as the library builds it, split and lowered
    // (D), 2 D0 converted (F0), 3 D converted and lowered again (F).
    const int nvar = 4;
    answers   ans[nvar];
    for( int v = 0; v < nvar; ++v ) {
      ans[v].c   = arena.push_array<contact_res>( nq );
      ans[v].m   = arena.push_array<manifold_res>( nq );
      ans[v].cap = arena.push_array<manifold_res>( nq );
      ans[v].h   = arena.push_array<manifold_history>( nq );
    }
    const char *kinds[7] =
      { "sphere",      "ellipsoid",           "prism", "prism, resting", "noisy box",
        "exact prism", "exact prism, resting" };
    char   rows_s[64][320], rows_c[64][400], rows_q[64][400], rows_e[64][480];
    uint32 rows = 0;
    for( int kind = 0; kind < 7; ++kind ) {
      const uint32            sizes_round[] = { 64, 256, 512 };
      const uint32            sizes_prism[] = { 16, 64, 128, 256 };
      const uint32            sizes_noisy[] = { 200, 1000 };
      const uint32            sizes_exact[] = { 128, 256, 512, 1024 };
      const uint32           *sizes         = kind <= kind_ellipsoid   ? sizes_round :
                                              kind == kind_noisy_box   ? sizes_noisy :
                                              kind >= kind_exact_prism ? sizes_exact :
                                                                         sizes_prism;
      const uint32            count   = kind <= kind_ellipsoid ? 3 : kind == kind_noisy_box ? 2 : 4;
      const bool              resting = kind == kind_resting || kind == kind_exact_resting;
      const quickhull_options qb      = build_options( kind );
      for( uint32 si = 0; si < count; ++si ) {
        const uint32       target = sizes[si];
        const usize        mark   = arena.pos();
        shape_core        *cores  = arena.push_array<shape_core>( nvar * nh );
        const hull_data  **d0     = arena.push_array<const hull_data *>( nh );
        const hull_data  **d1     = arena.push_array<const hull_data *>( nh );
        const hull_dataf **f0     = arena.push_array<const hull_dataf *>( nh );
        const hull_dataf **f1     = arena.push_array<const hull_dataf *>( nh );
        vec3              *all    = arena.push_array<vec3>( usize( nh ) * ( target + 8 ) );
        uint32            *ns     = arena.push_array<uint32>( nh );
        uint32            *ids    = arena.push_array<uint32>( 8192 );
        xor_shift::Rng32   prng( 77 + target + 1000 * kind );
        const quat         one( 0, 0, 0, 1 );
        for( uint32 k = 0; k < nh; ++k ) {
          ns[k] = make_points(
            kind == kind_resting || kind >= kind_exact_prism ? kind_prism : kind, target, prng,
            all + usize( k ) * ( target + 8 )
          );
        }
        fp64 vd = 0, fd0 = 0, fd1 = 0, bd0 = 0, bd1 = 0, bf0 = 0, bf1 = 0, moved_d = 0, moved_f = 0;
        uint32        climbs[2] = { 0, 0 }, ndirs = 0;
        fp64          above[nvar] = {};
        support_check sup[nvar]   = {};
        for( uint32 k = 0; k < nh; ++k ) {
          const vec3 *pts = all + usize( k ) * ( target + 8 );
          split_faces     = false;
          d0[k]           = make_hull_data( pts, ns[k], arena, scratch, qb ).hull;
          scratch.reset();
          split_faces = true;
          d1[k]       = make_hull_data( pts, ns[k], arena, scratch, qb ).hull;
          scratch.reset();
          f0[k] = convert_hull_dataf( *d0[k], arena );
          f1[k] = convert_hull_dataf( *d1[k], arena );
          if( plain_climb ) {
            d0[k] = plain( d0[k], arena );
            d1[k] = plain( d1[k], arena );
            f0[k] = plain( f0[k], arena );
            f1[k] = plain( f1[k], arena );
          }
          cores[k]          = make_hull( vec3( 0, 0, 0 ), one, d0[k] ).core;
          cores[nh + k]     = make_hull( vec3( 0, 0, 0 ), one, d1[k] ).core;
          cores[2 * nh + k] = make_hull( vec3( 0, 0, 0 ), one, f0[k] ).core;
          cores[3 * nh + k] = make_hull( vec3( 0, 0, 0 ), one, f1[k] ).core;
          vd += d0[k]->vertex_count;
          fd0 += d0[k]->face_count;
          fd1 += d1[k]->face_count;
          bd0 += fp64( hull_bytes( *d0[k] ) );
          bd1 += fp64( hull_bytes( *d1[k] ) );
          bf0 += fp64( hull_bytes( *f0[k] ) );
          bf1 += fp64( hull_bytes( *f1[k] ) );
          if( d0[k]->vertex_count == d1[k]->vertex_count ) {
            moved_d = std::fmax( moved_d, moved_of( *d0[k], *d1[k] ) );
            moved_f = std::fmax( moved_f, moved_of( *f0[k], *f1[k] ) );
          }
          climbs[0] += gh::hull_climbs( *d0[k] ) ? 1 : 0;
          climbs[1] += gh::hull_climbs( *f0[k] ) ? 1 : 0;
          above[0] = std::fmax( above[0], above_of( *d0[k], ids ) );
          above[1] = std::fmax( above[1], above_of( *d1[k], ids ) );
          above[2] = std::fmax( above[2], above_of( *f0[k], ids ) );
          above[3] = std::fmax( above[3], above_of( *f1[k], ids ) );
          // Directions: random ones, and each big face's normal, exact and tilted by 1e-9 to
          // 1e-4.
          const uint32 nr   = quick ? 128 : 512;
          vec3        *dirs = scratch.push_array<vec3>( nr + 9 * d0[k]->face_count );
          uint32       nd   = 0;
          for( ; nd < nr; ++nd ) {
            dirs[nd] = random_unit( prng );
          }
          for( uint32 f = 0; f < d0[k]->face_count; ++f ) {
            if( gh::hull_face( *d0[k], f, ids ) < 5 ) {
              continue;
            }
            const vec3 u = d0[k]->normals[f];
            dirs[nd++]   = u;
            for( int t = 0; t < 8; ++t ) {
              dirs[nd++] =
                norm( u + cross( u, random_unit( prng ) ) * std::pow( 10.0, -9 + 5 * t / 7.0 ) );
            }
          }
          worst_into( sup[0], check_support( *d0[k], dirs, nd ) );
          worst_into( sup[1], check_support( *d1[k], dirs, nd ) );
          worst_into( sup[2], check_support( *f0[k], dirs, nd ) );
          worst_into( sup[3], check_support( *f1[k], dirs, nd ) );
          ndirs += nd;
          scratch.reset();
        }
        // Builds: make_hull_data unsplit and split, the converter on each.
        fp64 t[4] = { 1e300, 1e300, 1e300, 1e300 };
        for( int r = 0; r < 5; ++r ) {
          const usize m0 = arena.pos();
          for( int split = 0; split < 2; ++split ) {
            split_faces    = split == 1;
            const int64 s0 = os::ticks();
            for( uint32 k = 0; k < nh; ++k ) {
              keep_value(
                make_hull_data( all + usize( k ) * ( target + 8 ), ns[k], arena, scratch, qb )
                  .hull->vertex_count
              );
              scratch.reset();
            }
            t[split] = std::fmin( t[split], us_since( s0, nh ) );
          }
          split_faces = true;
          for( int split = 0; split < 2; ++split ) {
            const int64 s0 = os::ticks();
            for( uint32 k = 0; k < nh; ++k ) {
              keep_value( convert_hull_dataf( split == 1 ? *d1[k] : *d0[k], arena )->vertex_count );
            }
            t[2 + split] = std::fmin( t[2 + split], us_since( s0, nh ) );
          }
          arena.pop( arena.pos() - m0 );
        }
        std::snprintf(
          rows_s[rows], sizeof( rows_s[rows] ),
          "| %s | %u | %.0f | %.0f, %.0f | %.3f | %.3f | %.2f | %.2f | %.0e | %.0e | %u, %u |\n",
          kinds[kind], target, vd / nh, fd0 / nh, fd1 / nh, bd1 / bd0, bf1 / bf0, t[1] / t[0],
          t[3] / t[2], moved_d, moved_f, climbs[0], climbs[1]
        );
        const fp64 share = 100.0 / fp64( ndirs );
        std::snprintf(
          rows_c[rows], sizeof( rows_c[rows] ),
          "| %s | %u | %.0e, %.0e, %.0e, %.0e | %.0e, %.0e, %.0e, %.0e | %.1f, %.1f, %.1f, %.1f "
          "|\n",
          kinds[kind], target, above[0], above[1], above[2], above[3], sup[0].short_by,
          sup[1].short_by, sup[2].short_by, sup[3].short_by, sup[0].short_count * share,
          sup[1].short_count * share, sup[2].short_count * share, sup[3].short_count * share
        );
        // Queries: gjk_epa_contact and manifold, timed.
        const query *q = resting ? qr : qs;
        fp64         ns_c[nvar], ns_m[nvar];
        for( int v = 0; v < nvar; ++v ) {
          collect( cores + v * nh, q, nq, scratch, ans[v] );
          ns_c[v] = 1e300;
          ns_m[v] = 1e300;
          for( int r = 0; r < 5; ++r ) {
            int64 s0 = os::ticks();
            keep_value( time_queries( cores + v * nh, q, nq, scratch ) );
            ns_c[v] = std::fmin( ns_c[v], us_since( s0, nq ) * 1e3 );
            s0      = os::ticks();
            keep_value( time_manifolds( cores + v * nh, q, nq, ans[v].h, scratch ) );
            ns_m[v] = std::fmin( ns_m[v], us_since( s0, nq ) * 1e3 );
          }
        }
        std::snprintf(
          rows_q[rows], sizeof( rows_q[rows] ),
          "| %s | %u | %.0f, %.0f, %.0f, %.0f | %.2f, %.2f | %.0f, %.0f, %.0f, %.0f | %.2f, %.2f "
          "| %u, %u, %u, %u | %u, %u, %u, %u |\n",
          kinds[kind], target, ns_c[0], ns_c[1], ns_c[2], ns_c[3], ns_c[1] / ns_c[0],
          ns_c[3] / ns_c[2], ns_m[0], ns_m[1], ns_m[2], ns_m[3], ns_m[1] / ns_m[0],
          ns_m[3] / ns_m[2], ans[0].early, ans[1].early, ans[2].early, ans[3].early, ans[0].frames,
          ans[1].frames, ans[2].frames, ans[3].frames
        );
        const errors     e1 = compare( ans[0], ans[1], nq ), e2 = compare( ans[0], ans[2], nq ),
                         e3 = compare( ans[0], ans[3], nq );
        const area_ratio a1 = compare_area( ans[0], ans[1], nq ),
                         a3 = compare_area( ans[2], ans[3], nq );
        const picks      pk = picked( d1, d0, q, ans[1].m, nq, ids );
        std::snprintf(
          rows_e[rows], sizeof( rows_e[rows] ),
          "| %s | %u | %u, %u, %u | %.0e, %.0e, %.0e | %.0e, %.0e, %.0e | %u, %u, %u | %.2f, "
          "%.2f | %u, %u of %u, %u | %u, %u, %u | %u, %u, %u |\n",
          kinds[kind], target, e1.status, e2.status, e3.status, e1.distance, e2.distance,
          e3.distance, e1.normal, e2.normal, e3.normal, e1.counts, e2.counts, e3.counts, a1.least,
          a3.least, a1.below, a3.below, a1.compared, a3.compared, e1.cap_counts, e2.cap_counts,
          e3.cap_counts, pk.top, pk.child, pk.other
        );
        ++rows;
        std::fprintf( stderr, "%s %u done\n", kinds[kind], target );
        arena.pop( arena.pos() - mark );
      }
    }
    split_faces = true;

    std::printf(
      "\n## Structure and build (level %s)\n\n"
      "%u hulls per kind and size, means per hull. D0 the double hull unsplit, D as the library "
      "builds it (split and lowered), F0 and F their conversions. Bytes: D over D0 and F over "
      "F0, lower is better. Build: make_hull_data split over unsplit, and the converter on D "
      "over on D0, best of 5, lower is better. Moved: the largest distance of a vertex from its "
      "unsplit place, relative to the largest coordinate. Climbs: hulls of the %u that climb, "
      "D0 and F0.\n\n"
      "| kind | points | vertices | faces D0, D | bytes D/D0 | bytes F/F0 | build D/D0 | "
      "convert F/F0 | moved D | moved F | climbs |\n"
      "|---|---:|---:|---|---:|---:|---:|---:|---:|---:|---|\n",
      level, nh, nh
    );
    for( uint32 r = 0; r < rows; ++r ) {
      std::printf( "%s", rows_s[r] );
    }
    std::printf(
      "\n## Convexity and the support (level %s)\n\n"
      "Above: the largest height of any vertex over the plane of a face of 3 or 4 corners "
      "through its highest corner, relative to the largest coordinate (0 = convex; bigger faces "
      "are left out). Short: the support's largest shortfall below the furthest vertex, the "
      "same way, over random directions and each big face's normal exact and tilted by 1e-9 to "
      "1e-4. Short %%: of those directions, the share short by more than 1e-12 (double) or 1e-9 "
      "(float). Lower is better for all.\n\n"
      "| kind | points | above D0, D, F0, F | short D0, D, F0, F | short %% D0, D, F0, F |\n"
      "|---|---:|---|---|---|\n",
      level
    );
    for( uint32 r = 0; r < rows; ++r ) {
      std::printf( "%s", rows_c[r] );
    }
    std::printf(
      "\n## Query time (level %s)\n\n"
      "ns per gjk_epa_contact and per manifold, best of 5, lower is better; ratios D/D0 and "
      "F/F0, above 1 = slower. The manifold is timed settled: given the history of the frames "
      "that grew its split faces, the pose shortcut off. Early: EPA runs that stopped other "
      "than converged (of %u). Frames: the most a manifold took to settle.\n\n"
      "| kind | points | contact ns D0, D, F0, F | contact D/D0, F/F0 | manifold ns D0, D, F0, "
      "F | manifold D/D0, F/F0 | early D0, D, F0, F | frames D0, D, F0, F |\n"
      "|---|---:|---|---|---|---|---|---|\n",
      level, nq
    );
    for( uint32 r = 0; r < rows; ++r ) {
      std::printf( "%s", rows_q[r] );
    }
    std::printf(
      "\n## Against the unsplit double hull (level %s)\n\n"
      "D, F0 and F against D0 over the same queries (of %u). Status: contacts whose status "
      "differs. Distance, normal: the largest differences. Manifold counts: manifolds whose "
      "point count differs. Area: the split hull's manifold area over the unsplit one's (D over "
      "D0, F over F0) where both have 3 or more points, the smallest ratio (1 = as large, lower "
      "is worse), and the queries below 0.9 of it of those compared. Cap: cap_manifold's counts "
      "that differ. Picked: on D, the faces of the hull A that the manifold's normal picks as "
      "hull_feature does: a big face's first piece (top), a piece split off past it (child), "
      "another face. Lower is better unless said.\n\n"
      "| kind | points | status | distance | normal | manifold counts | least area D, F | "
      "below 0.9 D, F | cap counts | picked top, child, other |\n"
      "|---|---:|---|---|---|---|---|---|---|---|\n",
      level, nq
    );
    for( uint32 r = 0; r < rows; ++r ) {
      std::printf( "%s", rows_e[r] );
    }
  }

  // Where the split's time goes: per hull, in µs, the lean hull build's phases with the split,
  // make_hull_data without and with it, and the converter with its lowering.
  void phases() {
    mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
    mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
    const uint32       nh = 32, reps = 20;
    std::printf(
      "\n## Phases (µs per hull, best of %u rounds of %u hulls; lower is better)\n\n"
      "| hull | make_hull_data unsplit | split | split form | copy | lowering | neighbours, edges "
      "| "
      "starts | convert unsplit | convert split | its lowering |\n"
      "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n",
      reps, nh
    );
    const int    kinds[] = { kind_sphere,      kind_prism,       kind_prism,      kind_exact_prism,
                             kind_exact_prism, kind_exact_prism, kind_exact_prism };
    const uint32 sizes[] = { 512, 16, 64, 128, 256, 512, 1024 };
    for( int c = 0; c < 7; ++c ) {
      const int               kind   = kinds[c];
      const uint32            target = sizes[c];
      const quickhull_options qb     = build_options( kind );
      const usize             mark   = arena.pos();
      vec3                   *all    = arena.push_array<vec3>( usize( nh ) * ( target + 8 ) );
      uint32                 *ns     = arena.push_array<uint32>( nh );
      const hull_data       **d0     = arena.push_array<const hull_data *>( nh );
      const hull_data       **d1     = arena.push_array<const hull_data *>( nh );
      xor_shift::Rng32        prng( 77 + target + 1000 * kind );
      for( uint32 k = 0; k < nh; ++k ) {
        ns[k] = make_points(
          kind >= kind_exact_prism ? kind_prism : kind, target, prng,
          all + usize( k ) * ( target + 8 )
        );
        split_faces = false;
        d0[k] = make_hull_data( all + usize( k ) * ( target + 8 ), ns[k], arena, scratch, qb ).hull;
        scratch.reset();
        split_faces = true;
        d1[k] = make_hull_data( all + usize( k ) * ( target + 8 ), ns[k], arena, scratch, qb ).hull;
        scratch.reset();
      }
      fp64 best[11];
      for( int i = 0; i < 11; ++i ) {
        best[i] = 1e300;
      }
      for( uint32 r = 0; r < reps; ++r ) {
        const usize m0 = arena.pos();
        fp64        t[11];
        for( int split = 0; split < 2; ++split ) {
          split_faces = split == 1;
          for( int i = 0; i < 7; ++i ) {
            split_ticks[i] = 0;
          }
          const int64 s0 = os::ticks();
          for( uint32 k = 0; k < nh; ++k ) {
            keep_value(
              make_hull_data( all + usize( k ) * ( target + 8 ), ns[k], arena, scratch, qb )
                .hull->vertex_count
            );
            scratch.reset();
          }
          t[split] = us_since( s0, nh );
        }
        for( int i = 0; i < 5; ++i ) {
          t[2 + i] = fp64( split_ticks[i + 1] ) * os::tick_seconds() * 1e6 / nh;
        }
        for( int split = 0; split < 2; ++split ) {
          split_ticks[6] = 0;
          const int64 s0 = os::ticks();
          for( uint32 k = 0; k < nh; ++k ) {
            keep_value( convert_hull_dataf( split == 1 ? *d1[k] : *d0[k], arena )->vertex_count );
          }
          t[7 + split] = us_since( s0, nh );
        }
        t[9] = fp64( split_ticks[6] ) * os::tick_seconds() * 1e6 / nh;
        for( int i = 0; i < 10; ++i ) {
          best[i] = std::fmin( best[i], t[i] );
        }
        arena.pop( arena.pos() - m0 );
      }
      split_faces         = true;
      const char *names[] = { "sphere", "", "prism", "", "", "exact prism" };
      std::printf(
        "| %s %u | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f |\n",
        names[kind], target, best[0], best[1], best[2], best[3], best[4], best[5], best[6], best[7],
        best[8], best[9]
      );
      arena.pop( arena.pos() - mark );
    }
  }

  // TRACE: ns per support on split float hulls, plain climb against the quad check, for random
  // directions and directions within 1e-9 to 1e-4 of the upper cap's normal; best of 5.
  void supports() {
    mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
    mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
    xor_shift::Rng32   rng( 31 );
    const uint32       nd = 4096;
    vec3              *dr = arena.push_array<vec3>( nd );
    vec3              *dc = arena.push_array<vec3>( nd );
    const vec3         up = rotate( vec3( 0, 1, 0 ), prism_turn );
    for( uint32 i = 0; i < nd; ++i ) {
      dr[i] = random_unit( rng );
      dc[i] = norm( up + random_unit( rng ) * std::pow( 10.0, rng.drand( -9, -4 ) ) );
    }
    std::printf(
      "\n## Supports (ns per support, best of 5; lower is better)\n\n| hull | random plain | "
      "random across | near the cap plain | near the cap across |\n|---|---:|---:|---:|---:|\n"
    );
    const uint32 sizes[] = { 128, 256, 512, 1024 };
    for( int c = 0; c < 4; ++c ) {
      vec3            *pts = arena.push_array<vec3>( sizes[c] + 8 );
      const uint32     n   = make_points( kind_prism, sizes[c], rng, pts );
      const hull_data *d =
        make_hull_data( pts, n, arena, scratch, build_options( kind_exact_prism ) ).hull;
      const hull_dataf *f  = convert_hull_dataf( *d, arena );
      const hull_dataf *fp = plain( f, arena );
      scratch.reset();
      fp64 t[4];
      for( int k = 0; k < 4; ++k ) {
        const hull_dataf *h    = k % 2 == 1 ? f : fp;
        const vec3       *ds   = k < 2 ? dr : dc;
        fp64              best = 1e300;
        for( int r = 0; r < 5; ++r ) {
          uint32      sum = 0;
          const int64 s0  = os::ticks();
          for( uint32 i = 0; i < nd; ++i ) {
            sum += gh::hull_support_from( *h, ds[i], gh::hull_no_warm ).vertex;
          }
          best = std::fmin( best, us_since( s0, nd ) * 1000 );
          keep_value( sum );
        }
        t[k] = best;
      }
      std::printf(
        "| exact prism %u | %.1f | %.1f | %.1f | %.1f |\n", sizes[c], t[0], t[1], t[2], t[3]
      );
    }
  }

  // PROFILE: only supports on a split float 1024-prism, directions within 1e-9 to 1e-4 of the
  // upper cap's normal, for about 4 seconds; plain drops the check from the climb. For
  // pmc.mjs record, so the samples land in the climb and the check.
  void profile( bool across ) {
    mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
    mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
    xor_shift::Rng32   rng( 31 );
    const uint32       nd = 4096;
    vec3              *dc = arena.push_array<vec3>( nd );
    const vec3         up = rotate( vec3( 0, 1, 0 ), prism_turn );
    for( uint32 i = 0; i < nd; ++i ) {
      dc[i] = norm( up + random_unit( rng ) * std::pow( 10.0, rng.drand( -9, -4 ) ) );
    }
    vec3            *pts = arena.push_array<vec3>( 1024 + 8 );
    const uint32     n   = make_points( kind_prism, 1024, rng, pts );
    const hull_data *d =
      make_hull_data( pts, n, arena, scratch, build_options( kind_exact_prism ) ).hull;
    const hull_dataf *f =
      across ? convert_hull_dataf( *d, arena ) : plain( convert_hull_dataf( *d, arena ), arena );
    uint64      sum = 0, calls = 0;
    const int64 s0 = os::ticks();
    while( fp64( os::ticks() - s0 ) * os::tick_seconds() < 4.0 ) {
      for( uint32 i = 0; i < nd; ++i ) {
        sum += gh::hull_support_from( *f, dc[i], gh::hull_no_warm ).vertex;
      }
      calls += nd;
    }
    keep_value( sum );
    std::printf(
      "%s: %.1f ns per support\n", across ? "across" : "plain",
      fp64( os::ticks() - s0 ) * os::tick_seconds() * 1e9 / fp64( calls )
    );
  }

  // PROFILE: the quad climb copied with counters: climb steps, neighbours read by the climb,
  // check passes, corners across read, and check passes that found a higher corner.
  struct climb_counts {
    uint64 steps, reads, passes, across_reads, found;
  };

  uint32 counted_climb( const hull_dataf &h, uint32 v, const vec3 &d, climb_counts &c ) {
    fp64 best = gh::hull_dot( h, v, d );
    for( ;; ) {
      uint32 to = v;
      ++c.steps;
      for( uint32 k = h.vertex_first[v]; k < h.vertex_first[v + 1]; ++k ) {
        const fp64 x = gh::hull_dot( h, h.vertex_neighbours[k], d );
        ++c.reads;
        if( x > best ) {
          best = x;
          to   = h.vertex_neighbours[k];
        }
      }
      if( to == v ) {
        return v;
      }
      v = to;
    }
  }

  uint32 counted_across( const hull_dataf &h, uint32 v, const vec3 &d, climb_counts &c ) {
    for( ;; ) {
      v           = counted_climb( h, v, d, c );
      fp64   best = gh::hull_dot( h, v, d );
      uint32 to   = v;
      ++c.passes;
      for( uint32 k = h.vertex_first[v]; k < h.vertex_first[v + 1]; ++k ) {
        const uint32 w = gh::hull_after( h, h.vertex_neighbours[k], v );
        const fp64   x = gh::hull_dot( h, w, d );
        ++c.across_reads;
        if( x > best ) {
          best = x;
          to   = w;
        }
      }
      if( to == v ) {
        return v;
      }
      ++c.found;
      v = to;
    }
  }

  // PROFILE: every face round the stop, its 4th corner looked up (the first quad check).
  uint32 counted_all( const hull_dataf &h, uint32 v, const vec3 &d ) {
    for( ;; ) {
      v           = gh::hull_climb( h, v, d );
      fp64   best = gh::hull_dot( h, v, d );
      uint32 to   = v;
      for( uint32 k = h.vertex_first[v]; k < h.vertex_first[v + 1]; ++k ) {
        const uint32 c = gh::hull_after( h, h.vertex_neighbours[k], v );
        const fp64   x = gh::hull_dot( h, c, d );
        if( x > best ) {
          best = x;
          to   = c;
        }
      }
      if( to == v ) {
        return v;
      }
      v = to;
    }
  }

  void stored() {
    mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
    mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
    xor_shift::Rng32   rng( 31 );
    const uint32       nd = 4096;
    vec3              *dc = arena.push_array<vec3>( nd );
    vec3              *dr = arena.push_array<vec3>( nd );
    const vec3         up = rotate( vec3( 0, 1, 0 ), prism_turn );
    for( uint32 i = 0; i < nd; ++i ) {
      dc[i] = norm( up + random_unit( rng ) * std::pow( 10.0, rng.drand( -9, -4 ) ) );
      dr[i] = random_unit( rng );
    }
    std::printf(
      "\n## A stored 4th corner (ns per support, best of 5; lower is better)\n\n| hull, "
      "directions | plain | across, looked up | across, stored (library) | short, library |\n"
      "|---|---:|---:|---:|---:|\n"
    );
    const uint32 sizes[] = { 256, 1024 };
    for( int si = 0; si < 2; ++si ) {
      vec3            *pts = arena.push_array<vec3>( sizes[si] + 8 );
      const uint32     n   = make_points( kind_prism, sizes[si], rng, pts );
      const hull_data *d =
        make_hull_data( pts, n, arena, scratch, build_options( kind_exact_prism ) ).hull;
      const hull_dataf *lib = convert_hull_dataf( *d, arena );
      const hull_dataf *f   = plain( lib, arena );
      for( int dk = 0; dk < 2; ++dk ) {
        const vec3 *ds = dk == 0 ? dc : dr;
        fp64        t[3];
        for( int m = 0; m < 3; ++m ) {
          fp64 best = 1e300;
          for( int r = 0; r < 5; ++r ) {
            uint64      sum = 0;
            const int64 s0  = os::ticks();
            for( uint32 i = 0; i < nd; ++i ) {
              const uint32 st = f->starts[gh::hull_start_cell( ds[i] )];
              sum += m == 0 ? gh::hull_climb( *f, st, ds[i] ) :
                     m == 1 ? counted_all( *f, st, ds[i] ) :
                              gh::hull_climb( *lib, st, ds[i] );
            }
            best = std::fmin( best, us_since( s0, nd ) * 1000 );
            keep_value( sum );
          }
          t[m] = best;
        }
        fp64 worst = 0;
        for( uint32 i = 0; i < nd; ++i ) {
          const uint32 v = gh::hull_climb( *lib, f->starts[gh::hull_start_cell( ds[i] )], ds[i] );
          fp64         truth = -1e300;
          for( uint32 w = 0; w < f->vertex_count; ++w ) {
            truth = std::fmax( truth, dot( hp( *f, w ), ds[i] ) );
          }
          worst =
            std::fmax( worst, ( truth - dot( hp( *f, v ), ds[i] ) ) / largest_coordinate( *f ) );
        }
        std::printf(
          "| exact prism %u, %s | %.1f | %.1f | %.1f | %.0e |\n", sizes[si],
          dk == 0 ? "near the cap" : "random", t[0], t[1], t[2], worst
        );
      }
    }
  }

  void counts() {
    mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
    mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
    xor_shift::Rng32   rng( 31 );
    const uint32       nd = 4096;
    vec3              *dc = arena.push_array<vec3>( nd );
    vec3              *dr = arena.push_array<vec3>( nd );
    const vec3         up = rotate( vec3( 0, 1, 0 ), prism_turn );
    for( uint32 i = 0; i < nd; ++i ) {
      dc[i] = norm( up + random_unit( rng ) * std::pow( 10.0, rng.drand( -9, -4 ) ) );
      dr[i] = random_unit( rng );
    }
    std::printf(
      "\n## Climb counts per support (split float exact prisms)\n\n| hull, directions | steps | "
      "neighbours read | check passes | corners across read | passes that found one | degree of "
      "the stop |\n|---|---:|---:|---:|---:|---:|---:|\n"
    );
    const uint32 sizes[] = { 256, 1024 };
    for( int si = 0; si < 2; ++si ) {
      vec3            *pts = arena.push_array<vec3>( sizes[si] + 8 );
      const uint32     n   = make_points( kind_prism, sizes[si], rng, pts );
      const hull_data *d =
        make_hull_data( pts, n, arena, scratch, build_options( kind_exact_prism ) ).hull;
      const hull_dataf *f = convert_hull_dataf( *d, arena );
      for( int dk = 0; dk < 2; ++dk ) {
        climb_counts c   = { 0, 0, 0, 0, 0 };
        uint64       deg = 0;
        for( uint32 i = 0; i < nd; ++i ) {
          const vec3   dir = dk == 0 ? dc[i] : dr[i];
          const uint32 v   = counted_across( *f, f->starts[gh::hull_start_cell( dir )], dir, c );
          deg += f->vertex_first[v + 1] - f->vertex_first[v];
        }
        std::printf(
          "| exact prism %u, %s | %.2f | %.1f | %.2f | %.1f | %.2f | %.1f |\n", sizes[si],
          dk == 0 ? "near the cap" : "random", fp64( c.steps ) / nd, fp64( c.reads ) / nd,
          fp64( c.passes ) / nd, fp64( c.across_reads ) / nd, fp64( c.found ) / nd, fp64( deg ) / nd
        );
      }
    }
  }

  // PROFILE: the float build from vec3f points against the double build alone: time per hull
  // (32 hulls, best of 5) and the scratch arena's peak, each in a fresh arena.
  void float_build() {
    xor_shift::Rng32 rng( 77 );
    std::printf(
      "\n## The float build against the double build\n\nus per hull, best of 5 over 32 hulls, "
      "lower is better. double: make_hull_data on fp64 points; float: make_hull_dataf on the same "
      "points in fp32 (widen, double build in scratch, convert); convert: convert_hull_dataf "
      "alone. Scratch peak: KB, the scratch arena's high water for one build, lower is better.\n\n"
      "| kind | points | vertices | double | float | float / double | convert | scratch peak "
      "double | scratch peak float |\n|---|---:|---:|---:|---:|---:|---:|---:|---:|\n"
    );
    const int    kinds[3] = { kind_sphere, kind_noisy_box, kind_exact_prism };
    const char  *names[3] = { "sphere", "noisy box", "exact prism" };
    const uint32 sizes[3] = { 256, 1024, 4096 };
    for( int ki = 0; ki < 3; ++ki ) {
      for( int si = 0; si < 3; ++si ) {
        mem::growing_arena data( 1 << 20, 1 << 20, 1u << 30 );
        vec3             **pd = data.push_array<vec3 *>( 32 );
        vec3f            **pf = data.push_array<vec3f *>( 32 );
        uint32            *ns = data.push_array<uint32>( 32 );
        for( int k = 0; k < 32; ++k ) {
          pd[k] = data.push_array<vec3>( sizes[si] + 8 );
          ns[k] = make_points(
            kinds[ki] == kind_exact_prism ? kind_prism : kinds[ki], sizes[si], rng, pd[k]
          );
          pf[k] = data.push_array<vec3f>( ns[k] );
          for( uint32 i = 0; i < ns[k]; ++i ) {
            pf[k][i] = vec3f( fp32( pd[k][i].x ), fp32( pd[k][i].y ), fp32( pd[k][i].z ) );
            pd[k][i] = vec3( pf[k][i].x, pf[k][i].y, pf[k][i].z ); // the same values
          }
        }
        const quickhull_options qh    = build_options( kinds[ki] );
        fp64                    t[3]  = { 1e300, 1e300, 1e300 };
        fp64                    verts = 0;
        for( int r = 0; r < 5; ++r ) {
          for( int m = 0; m < 3; ++m ) {
            mem::growing_arena out( 1 << 20, 1 << 20, 1u << 30 );
            mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
            const hull_data  **dh = out.push_array<const hull_data *>( 32 );
            if( m == 2 ) {
              for( int k = 0; k < 32; ++k ) {
                dh[k] = make_hull_data( pd[k], ns[k], out, scratch, qh ).hull;
                scratch.reset();
              }
            }
            const int64 s0 = os::ticks();
            for( int k = 0; k < 32; ++k ) {
              if( m == 0 ) {
                keep_value( make_hull_data( pd[k], ns[k], out, scratch, qh ).hull->vertex_count );
              } else if( m == 1 ) {
                keep_value( make_hull_dataf( pf[k], ns[k], out, scratch, qh ).hull->vertex_count );
              } else {
                keep_value( convert_hull_dataf( *dh[k], out )->vertex_count );
              }
              scratch.reset();
            }
            t[m] = std::fmin( t[m], us_since( s0, 32 ) );
          }
        }
        usize peak[2];
        for( int m = 0; m < 2; ++m ) {
          mem::growing_arena out( 1 << 20, 1 << 20, 1u << 30 );
          mem::growing_arena scratch( 1 << 16, 1 << 16, 1u << 30 );
          if( m == 0 ) {
            verts = make_hull_data( pd[0], ns[0], out, scratch, qh ).hull->vertex_count;
          } else {
            keep_value( make_hull_dataf( pf[0], ns[0], out, scratch, qh ).hull->vertex_count );
          }
          peak[m] = scratch.high_water();
        }
        std::printf(
          "| %s | %u | %.0f | %.1f | %.1f | %.2f | %.1f | %.1f | %.1f |\n", names[ki], ns[0], verts,
          t[0], t[1], t[1] / t[0], t[2], fp64( peak[0] ) / 1024, fp64( peak[1] ) / 1024
        );
      }
    }
  }

  // PROFILE: a rounded copy (hull_rounded_copy) against the build it copies: time per hull (32
  // hulls, best of 5), with refine_mean_width beside it, the walk's part without the copy.
  void rounded_copy() {
    xor_shift::Rng32 rng( 77 );
    std::printf(
      "\n## A rounded copy against the build\n\nus per hull, best of 5 over 32 hulls, lower is "
      "better. build: make_hull_data; copy: hull_rounded_copy of the built hull for a radius of "
      "0.1 (the walk over faces, edges and corners, then the shifted vertices); refine: "
      "refine_mean_width alone, for scale. copy / build is the copy's cost in builds.\n\n"
      "| kind | points | vertices | build | copy | copy / build | refine |\n"
      "|---|---:|---:|---:|---:|---:|---:|\n"
    );
    const int    kinds[3] = { kind_sphere, kind_noisy_box, kind_exact_prism };
    const char  *names[3] = { "sphere", "noisy box", "exact prism" };
    const uint32 sizes[3] = { 256, 1024, 4096 };
    for( int ki = 0; ki < 3; ++ki ) {
      for( int si = 0; si < 3; ++si ) {
        mem::growing_arena data( 1 << 20, 1 << 20, 1u << 30 );
        vec3             **pd = data.push_array<vec3 *>( 32 );
        uint32            *ns = data.push_array<uint32>( 32 );
        for( int k = 0; k < 32; ++k ) {
          pd[k] = data.push_array<vec3>( sizes[si] + 8 );
          ns[k] = make_points(
            kinds[ki] == kind_exact_prism ? kind_prism : kinds[ki], sizes[si], rng, pd[k]
          );
        }
        const quickhull_options qh    = build_options( kinds[ki] );
        fp64                    t[3]  = { 1e300, 1e300, 1e300 };
        fp64                    verts = 0;
        for( int r = 0; r < 5; ++r ) {
          for( int m = 0; m < 3; ++m ) {
            mem::growing_arena out( 1 << 20, 1 << 20, 1u << 30 );
            mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
            hull_data_placed  *built = out.push_array<hull_data_placed>( 32 );
            if( m > 0 ) {
              for( int k = 0; k < 32; ++k ) {
                built[k] = make_hull_data( pd[k], ns[k], out, scratch, qh );
                scratch.reset();
              }
            }
            const int64 s0 = os::ticks();
            for( int k = 0; k < 32; ++k ) {
              if( m == 0 ) {
                keep_value( make_hull_data( pd[k], ns[k], out, scratch, qh ).hull->vertex_count );
              } else if( m == 1 ) {
                keep_value( hull_rounded_copy( built[k], 0.1, out, scratch ).hull->vertex_count );
              } else {
                refine_mean_width( *const_cast<hull_data *>( built[k].hull ), scratch );
                keep_value( built[k].hull->vertex_count );
              }
              scratch.reset();
            }
            t[m] = std::fmin( t[m], us_since( s0, 32 ) );
            if( m == 1 ) {
              verts = built[0].hull->vertex_count;
            }
          }
        }
        std::printf(
          "| %s | %u | %.0f | %.1f | %.1f | %.2f | %.1f |\n", names[ki], ns[0], verts, t[0], t[1],
          t[1] / t[0], t[2]
        );
      }
    }
  }

  // PROFILE: a small box resting on a split prism's top cap, off the centre quad the manifold
  // uses for the cap, against the same prism unsplit. The prism is upright (caps along y),
  // radius 0.8, height 1; the box sits 0.01 deep, turned to face the centre quad's edge, and
  // slides from the centre out past that edge towards the rim.
  void off_centre() {
    std::printf(
      "\n## A small box off the centre quad\n\nThe box's centre d from the cap's centre, along "
      "the line through the middle of one of the centre quad's edges (edge at e from the centre, "
      "rim at 0.8). Points: the manifold's point count; area: its area over the box's footprint "
      "on the cap (1 = the whole footprint). A is the prism, B the box. First frame: the "
      "manifold without a history; settled: run frame after frame with its history until its "
      "split face stops growing deeper, then also with the box as A. Frames: how many that "
      "took.\n\n"
      "| rim points | box half | d | where | unsplit points | unsplit area | first frame points "
      "| first frame area | settled points | settled area | frames | swapped points | swapped "
      "area | swapped frames |\n"
      "|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n"
    );
    const uint32 rims[2]   = { 256, 1024 };
    const fp64   halves[2] = { 0.04, 0.1 };
    for( int ri = 0; ri < 2; ++ri ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
      mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
      vec3              *pts = arena.push_array<vec3>( 2 * rims[ri] );
      for( uint32 j = 0; j < rims[ri]; ++j ) {
        const fp64 a   = 6.283185307179586 * j / rims[ri];
        pts[2 * j]     = vec3( 0.8 * std::cos( a ), -0.5, 0.8 * std::sin( a ) );
        pts[2 * j + 1] = vec3( 0.8 * std::cos( a ), 0.5, 0.8 * std::sin( a ) );
      }
      const quickhull_options qh = build_options( kind_exact_prism );
      split_faces                = false;
      const hull_data_placed d0  = make_hull_data( pts, 2 * rims[ri], arena, scratch, qh );
      split_faces                = true;
      const hull_data_placed d1  = make_hull_data( pts, 2 * rims[ri], arena, scratch, qh );
      scratch.reset();
      const quat  one( 0, 0, 0, 1 );
      const shape p0 = make_hull( d0.centroid, one, d0.hull );
      const shape p1 = make_hull( d1.centroid, one, d1.hull );
      // the centre quad: the split cap's feature, and the middle of its first edge
      const gh::manifold_feature f   = gh::feature( p1, vec3( 0, 1, 0 ), scratch );
      const vec3                 mid = ( f.points[0] + f.points[1 % f.count] ) * 0.5;
      const fp64                 e   = std::sqrt( mid.x * mid.x + mid.z * mid.z );
      const vec3                 u( mid.x / e, 0, mid.z / e );
      const fp64                 turn = std::atan2( u.z, u.x );
      const quat                 box_turn( 0, -std::sin( turn / 2 ), 0, std::cos( turn / 2 ) );
      scratch.reset();
      for( int hi = 0; hi < 2; ++hi ) {
        const fp64 hb = halves[hi];
        const fp64 ds[6] =
          { 0, e - hb / 2, e, e + hb + 0.01, ( e + hb + 0.8 - hb ) / 2, 0.8 - hb - 0.005 };
        for( int di = 0; di < 6; ++di ) {
          const fp64  d = ds[di];
          const char *where =
            d + hb <= e ? "inside" : ( d - hb < e ? "across the edge" : "outside" );
          const shape box =
            make_box( vec3( u.x * d, 0.5 + hb - 0.01, u.z * d ), box_turn, vec3( hb, hb, hb ) );
          const fp64         foot = 4 * hb * hb;
          const manifold_res m0   = convex_manifold( p0, box, scratch );
          scratch.reset();
          const manifold_res m1 = convex_manifold( p1, box, scratch );
          scratch.reset();
          manifold_history   h;
          uint32             f2 = 0, f3 = 0;
          const manifold_res m2 = settled_manifold( p1, box, scratch, h, f2 );
          const manifold_res m3 = settled_manifold( box, p1, scratch, h, f3 );
          std::printf(
            "| %u | %.2f | %.3f | %s | %u | %.2f | %u | %.2f | %u | %.2f | %u | %u | %.2f | %u "
            "|\n",
            rims[ri], hb, d, where, m0.count, manifold_area( m0 ) / foot, m1.count,
            manifold_area( m1 ) / foot, m2.count, manifold_area( m2 ) / foot, f2, m3.count,
            manifold_area( m3 ) / foot, f3
          );
        }
      }
      std::printf( "\nrim %u: centre quad edge at e = %.4f\n\n", rims[ri], e );
    }
  }

} // namespace

int main( int argc, char **argv ) {
  if( argc > 1 && std::strcmp( argv[1], "off-centre" ) == 0 ) {
    off_centre();
    return 0;
  }
  if( argc > 1 && std::strcmp( argv[1], "rounded-copy" ) == 0 ) {
    rounded_copy();
    return 0;
  }
  if( argc > 1 && std::strcmp( argv[1], "float-build" ) == 0 ) {
    float_build();
    return 0;
  }
  if( argc > 1 && std::strcmp( argv[1], "stored" ) == 0 ) {
    stored();
    return 0;
  }
  if( argc > 1 && std::strcmp( argv[1], "counts" ) == 0 ) {
    counts();
    return 0;
  }
  if( argc > 1 && std::strcmp( argv[1], "profile" ) == 0 ) {
    profile( !( argc > 2 && std::strcmp( argv[2], "plain" ) == 0 ) );
    return 0;
  }
  if( argc > 1 && std::strcmp( argv[1], "supports" ) == 0 ) {
    supports();
    return 0;
  }
  if( argc > 1 && std::strcmp( argv[1], "trace" ) == 0 ) {
    trace_on    = true;
    plain_climb = true;
    run( true );
    return 0;
  }
  if( argc > 1 && std::strcmp( argv[1], "phases" ) == 0 ) {
    phases();
    return 0;
  }
  const bool quick = argc > 1 && std::strcmp( argv[1], "quick" ) == 0;
  run( quick );
  return 0;
}
