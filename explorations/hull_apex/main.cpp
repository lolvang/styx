// Apex hulls: an apex on every face of 5 or more corners, so the face is a fan of triangles,
// built the same way on the double hull and the float hull.
//
// A face of many corners bends by the storage's rounding (fp32: up to about 6e-8, fp64: about
// 1e-16), and the climb can stop on it short of the true support. An apex over the face's
// corners, joined to each of them and lifted just enough that the fan is convex once the apex is
// stored, makes the hull convex across the face: the climb reaches the apex for a direction near
// the face's normal, and the apex's neighbours are exactly the face's corners. The double hull
// gets its apexes from make_hull_data's faces; the float hull is the converter's on that hull,
// each apex placed again over its corners' rounded values. The manifold sees the face, not a
// triangle: the hook STYX_HOOK_HULL_FEATURE gives an apex's ring for any of its
// fan's triangles.
//
// Per kind and size it reports the structure and build cost, convexity and the support's
// answers against the furthest real vertex, query time, and the answers of gjk_epa_contact,
// manifold and cap_manifold against the double hull's.
#include <cmath>
#include <cstdio>
#include <cstring>

// The library's hooks this program sets (src/geometric/helpers/hooks.inl).
static unsigned epa_exit = 0; // why the last EPA run stopped, 0 when none ran
#define STYX_HOOK_EPA_EXIT( why ) epa_exit = why
static unsigned long long support_calls = 0;
#define STYX_HOOK_SUPPORT_CALL() ++support_calls
static bool split_faces = true;
#define STYX_HOOK_SPLIT_FACES() split_faces
namespace styx {
  namespace geometric {
    struct hull_data;
    struct hull_dataf;
    namespace helpers {
      struct manifold_feature;
    }
  } // namespace geometric
} // namespace styx
static bool apex_faces = false; // whether the manifold gets an apex's ring for its fan
static void apex_face(
  const styx::geometric::hull_data &, styx::geometric::helpers::manifold_feature &
);
static void apex_face(
  const styx::geometric::hull_dataf &, styx::geometric::helpers::manifold_feature &
);
#define STYX_HOOK_HULL_FEATURE( hull, feature ) \
  if( apex_faces ) {                            \
    apex_face( hull, feature );                 \
  }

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

  // ---- Apex hulls ----

  // Faces from this many corners get an apex.
  const uint32 apex_from = 5;

  // A hull with apexes: its vertices from `real` on are apexes, one per face of apex_from or
  // more corners of the hull it was made from, each joined to that face's corners so the face
  // is a fan of triangles. Lift: the largest apex height over its face's corners' mean, along
  // the face's normal, relative to the hull's largest coordinate.
  struct apex_build {
    const hull_data *h;
    uint32           real;
    uint32           apexes;
    fp64             lift;
  };

  struct apex_buildf {
    const hull_dataf *h;
    uint32            real;
    fp64              lift;
    uint32            past_bound; // apexes beyond the converted hull's bound
  };

  fp64 largest_coordinate( const fp64 *x, const fp64 *y, const fp64 *z, uint32 n ) {
    fp64 b = 0;
    for( uint32 v = 0; v < n; ++v ) {
      b = std::fmax(
        b, std::fmax( std::fabs( x[v] ), std::fmax( std::fabs( y[v] ), std::fabs( z[v] ) ) )
      );
    }
    return b;
  }

  // Whether the fan of apex a over corners c[0 .. n) is convex at every edge from the apex: the
  // corner after each edge a -> c[i] lies on or under the plane of the triangle before it.
  bool fan_convex( const vec3 *c, uint32 n, const vec3 &a ) {
    for( uint32 i = 0; i < n; ++i ) {
      const vec3 &prev = c[( i + n - 1 ) % n], &cur = c[i], &next = c[( i + 1 ) % n];
      if( dot( cross( cur - prev, a - prev ), next - prev ) > 0 ) {
        return false;
      }
    }
    return true;
  }

  // The lowest height t along u over p0 at which the fan from p0 + t u over c is convex at
  // every edge from the apex. Each edge gives a + t b <= 0 with b < 0 on a convex face.
  fp64 fan_lift( const vec3 *c, uint32 n, const vec3 &p0, const vec3 &u ) {
    fp64 t = -1e300;
    for( uint32 i = 0; i < n; ++i ) {
      const vec3 &prev = c[( i + n - 1 ) % n], &cur = c[i], &next = c[( i + 1 ) % n];
      const vec3  e = cur - prev;
      const fp64  a = dot( cross( e, p0 - prev ), next - prev );
      const fp64  b = dot( cross( e, u ), next - prev );
      if( b < 0 ) {
        t = std::fmax( t, -a / b );
      }
    }
    return t == -1e300 ? 0 : t;
  }

  vec3 newell_normal( const vec3 *c, uint32 n ) {
    vec3 s( 0, 0, 0 );
    for( uint32 i = 1; i + 1 < n; ++i ) {
      s += cross( c[i] - c[0], c[i + 1] - c[0] );
    }
    return norm( s );
  }

  // How the apex is lifted: until the fan is convex (true), or only to its highest corner's
  // height along the face's normal (false).
  bool apex_convex = true;

  // The apex over corners c with normal u: lifted as apex_convex says plus a margin of `unit`
  // times the hull's largest coordinate, rounded to fp32 when to_fp32, the margin doubled until
  // the rounded apex keeps the fan convex (or stands at or over every corner along u).
  vec3 place_apex(
    const vec3 *c, uint32 n, const vec3 &u, fp64 unit, fp64 bound, bool to_fp32, fp64 &lift
  ) {
    vec3 p0( 0, 0, 0 );
    for( uint32 i = 0; i < n; ++i ) {
      p0 += c[i];
    }
    p0       = p0 / fp64( n );
    fp64 top = -1e300;
    for( uint32 i = 0; i < n; ++i ) {
      top = std::fmax( top, dot( c[i] - p0, u ) );
    }
    const fp64 t = apex_convex ? fan_lift( c, n, p0, u ) : top;
    fp64       m = unit * bound;
    vec3       a = p0;
    for( int it = 0; it < 60; ++it ) {
      a = p0 + u * ( t + m );
      if( to_fp32 ) {
        a = vec3( fp64( fp32( a.x ) ), fp64( fp32( a.y ) ), fp64( fp32( a.z ) ) );
      }
      if( apex_convex ? fan_convex( c, n, a ) : dot( a - p0, u ) >= top ) {
        break;
      }
      m *= 2;
    }
    lift = dot( a - p0, u );
    return a;
  }

  vec3 hp( const hull_data &h, uint32 v ) { return vec3( h.x[v], h.y[v], h.z[v] ); }
  vec3 hp( const hull_dataf &h, uint32 v ) { return vec3( h.x[v], h.y[v], h.z[v] ); }

  // The double hull with an apex on every face of apex_from or more corners.
  apex_build add_apexes(
    const hull_data &d, mem::growing_arena &out, mem::growing_arena &scratch
  ) {
    apex_build r = { &d, d.vertex_count, 0, 0 };
    if( d.dimension != 3 ) {
      return r;
    }
    const uint32 nv = d.vertex_count, nf = d.face_count, ne = d.vertex_first[nv];
    uint32      *cor   = scratch.push_array<uint32>( ne );
    uint32      *big   = scratch.push_array<uint32>( nf );
    uint32      *first = scratch.push_array<uint32>( nf + 1 );
    uint32       k = 0, s = 0;
    for( uint32 f = 0; f < nf; ++f ) {
      const uint32 n = gh::hull_face( d, f, cor + s );
      if( n >= apex_from ) {
        big[k]   = f;
        first[k] = s;
        s += n;
        ++k;
      }
    }
    first[k] = s;
    if( k == 0 ) {
      return r;
    }
    const uint32 v2 = nv + k, p2 = ( v2 + 3 ) & ~3u, f2 = nf + s - k, e2 = ne + 2 * s;
    fp64        *x  = out.push_array<fp64>( p2 );
    fp64        *y  = out.push_array<fp64>( p2 );
    fp64        *z  = out.push_array<fp64>( p2 );
    vec3        *nm = out.push_array<vec3>( f2 );
    uint32      *fe = out.push_array<uint32>( 2 * f2 );
    uint32      *vf = out.push_array<uint32>( v2 + 1 );
    uint32      *vn = out.push_array<uint32>( e2 );
    // Where each apex goes in its corners' lists: corner c[i] gets apex right after c[i - 1].
    uint32 *after = scratch.push_array<uint32>( ne );
    for( uint32 j = 0; j < ne; ++j ) {
      after[j] = ~0u;
    }
    for( uint32 a = 0; a < k; ++a ) {
      const uint32 n = first[a + 1] - first[a], *c = cor + first[a];
      for( uint32 i = 0; i < n; ++i ) {
        const uint32 v = c[i], prev = c[( i + n - 1 ) % n];
        for( uint32 j = d.vertex_first[v]; j < d.vertex_first[v + 1]; ++j ) {
          if( d.vertex_neighbours[j] == prev ) {
            after[j] = nv + a;
          }
        }
      }
    }
    uint32 at = 0;
    for( uint32 v = 0; v < nv; ++v ) {
      vf[v] = at;
      for( uint32 j = d.vertex_first[v]; j < d.vertex_first[v + 1]; ++j ) {
        vn[at++] = d.vertex_neighbours[j];
        if( after[j] != ~0u ) {
          vn[at++] = after[j];
        }
      }
    }
    for( uint32 a = 0; a < k; ++a ) {
      vf[nv + a]     = at;
      const uint32 n = first[a + 1] - first[a], *c = cor + first[a];
      for( uint32 i = n; i > 0; --i ) {
        vn[at++] = c[i - 1];
      }
    }
    vf[v2] = at;
    for( uint32 v = 0; v < nv; ++v ) {
      x[v] = d.x[v];
      y[v] = d.y[v];
      z[v] = d.z[v];
    }
    const fp64 bound = largest_coordinate( d.x, d.y, d.z, nv );
    vec3      *pc    = scratch.push_array<vec3>( nv );
    for( uint32 f = 0; f < nf; ++f ) {
      nm[f]         = d.normals[f];
      fe[2 * f]     = d.face_edges[2 * f];
      fe[2 * f + 1] = d.face_edges[2 * f + 1];
    }
    uint32 next_face = nf;
    for( uint32 a = 0; a < k; ++a ) {
      const uint32 n = first[a + 1] - first[a], *c = cor + first[a];
      for( uint32 i = 0; i < n; ++i ) {
        pc[i] = hp( d, c[i] );
      }
      fp64       lift = 0;
      const vec3 ap   = place_apex( pc, n, d.normals[big[a]], 0x1p-50, bound, false, lift );
      r.lift          = std::fmax( r.lift, lift / bound );
      x[nv + a]       = ap.x;
      y[nv + a]       = ap.y;
      z[nv + a]       = ap.z;
      for( uint32 i = 0; i < n; ++i ) {
        const uint32 f = i == 0 ? big[a] : next_face++;
        fe[2 * f]      = c[i];
        fe[2 * f + 1]  = c[( i + 1 ) % n];
        nm[f]          = norm( cross( pc[( i + 1 ) % n] - pc[i], ap - pc[i] ) );
      }
    }
    for( uint32 v = v2; v < p2; ++v ) {
      x[v] = x[0];
      y[v] = y[0];
      z[v] = z[0];
    }
    hull_data *h         = out.push_array<hull_data>( 1 );
    *h                   = d;
    h->x                 = x;
    h->y                 = y;
    h->z                 = z;
    h->normals           = nm;
    h->face_edges        = fe;
    h->vertex_first      = vf;
    h->vertex_neighbours = vn;
    h->vertex_across     = nullptr; // the apexes change the faces
    h->face_gap          = nullptr;
    h->vertex_count      = v2;
    h->padded_count      = p2;
    h->face_count        = f2;
    r.h                  = h;
    r.apexes             = k;
    return r;
  }

  // The float hull of an apex hull: the converter's, each apex placed again over its corners'
  // rounded values, lifted until the fan is convex once the apex is rounded too, and the fans'
  // normals recomputed from what is stored.
  apex_buildf apexes_f(
    const apex_build &a, mem::growing_arena &out, mem::growing_arena &scratch
  ) {
    const hull_dataf *c = convert_hull_dataf( *a.h, out );
    apex_buildf       r = { c, a.real, 0, 0 };
    if( a.apexes == 0 ) {
      return r;
    }
    const uint32 nv = c->vertex_count, pv = c->padded_count, nf = c->face_count;
    fp32        *x  = out.push_array<fp32>( pv );
    fp32        *y  = out.push_array<fp32>( pv );
    fp32        *z  = out.push_array<fp32>( pv );
    fp32        *nx = out.push_array<fp32>( nf );
    fp32        *ny = out.push_array<fp32>( nf );
    fp32        *nz = out.push_array<fp32>( nf );
    std::memcpy( x, c->x, 4 * pv );
    std::memcpy( y, c->y, 4 * pv );
    std::memcpy( z, c->z, 4 * pv );
    std::memcpy( nx, c->nx, 4 * nf );
    std::memcpy( ny, c->ny, 4 * nf );
    std::memcpy( nz, c->nz, 4 * nf );
    fp64 bound = 0;
    for( uint32 v = 0; v < a.real; ++v ) {
      bound = std::fmax(
        bound, std::fmax(
                 std::fabs( fp64( x[v] ) ),
                 std::fmax( std::fabs( fp64( y[v] ) ), std::fabs( fp64( z[v] ) ) )
               )
      );
    }
    vec3 *pc = scratch.push_array<vec3>( nv );
    for( uint32 ap = a.real; ap < nv; ++ap ) {
      const uint32 b = c->vertex_first[ap], e = c->vertex_first[ap + 1], n = e - b;
      for( uint32 i = 0; i < n; ++i ) {
        const uint32 v = c->vertex_neighbours[e - 1 - i]; // the ring in turn: the list reversed
        pc[i]          = vec3( x[v], y[v], z[v] );
      }
      fp64       lift = 0;
      const vec3 p    = place_apex( pc, n, newell_normal( pc, n ), 0x1p-23, bound, true, lift );
      r.lift          = std::fmax( r.lift, lift / bound );
      x[ap]           = fp32( p.x );
      y[ap]           = fp32( p.y );
      z[ap]           = fp32( p.z );
      const fp64 m = std::fmax( std::fabs( p.x ), std::fmax( std::fabs( p.y ), std::fabs( p.z ) ) );
      r.past_bound += m > fp64( c->bound ) ? 1 : 0;
    }
    uint32 ids[3];
    for( uint32 f = 0; f < nf; ++f ) {
      const uint32 u = c->face_edges[2 * f], v = c->face_edges[2 * f + 1];
      ids[0] = u;
      ids[1] = v;
      ids[2] = gh::hull_after( *c, v, u );
      if( ids[0] >= a.real || ids[1] >= a.real || ids[2] >= a.real ) {
        const vec3 p0( x[ids[0]], y[ids[0]], z[ids[0]] ), p1( x[ids[1]], y[ids[1]], z[ids[1]] );
        const vec3 p2( x[ids[2]], y[ids[2]], z[ids[2]] );
        const vec3 n = norm( cross( p1 - p0, p2 - p0 ) );
        nx[f]        = fp32( n.x );
        ny[f]        = fp32( n.y );
        nz[f]        = fp32( n.z );
      }
    }
    fp64 nb = 0;
    for( uint32 v = 0; v < nv; ++v ) {
      nb = std::fmax(
        nb, std::fmax(
              std::fabs( fp64( x[v] ) ),
              std::fmax( std::fabs( fp64( y[v] ) ), std::fabs( fp64( z[v] ) ) )
            )
      );
    }
    hull_dataf *h = out.push_array<hull_dataf>( 1 );
    *h            = *c;
    h->x          = x;
    h->y          = y;
    h->z          = z;
    h->nx         = nx;
    h->ny         = ny;
    h->nz         = nz;
    h->bound      = fp32( nb );
    if( fp64( h->bound ) < nb ) {
      h->bound = std::nextafter( fp32( nb ), 1e30f );
    }
    r.h = h;
    return r;
  }

  // ---- The manifold's face on an apex hull ----

  // The apex hulls the manifold hook knows, with their real vertex counts.
  const void *known_hulls[4096];
  uint32      known_real[4096];
  uint32      known_count = 0;

  uint32 real_of( const void *h, uint32 vertex_count ) {
    for( uint32 k = 0; k < known_count; ++k ) {
      if( known_hulls[k] == h ) {
        return known_real[k];
      }
    }
    return vertex_count;
  }
} // namespace

// The feature of the face, or of the ring of the apex whose fan it is in, with the ring's Newell
// normal.
static void apex_face( const hull_data &h, gh::manifold_feature &f ) {
  const uint32 real = real_of( &h, h.vertex_count );
  for( uint32 i = 0; i < f.count; ++i ) {
    if( f.ids[i] >= real ) {
      const uint32 a = f.ids[i], b = h.vertex_first[a], e = h.vertex_first[a + 1];
      vec3         pc[4096];
      for( uint32 j = 0; j < e - b; ++j ) {
        f.ids[j] = h.vertex_neighbours[e - 1 - j];
        pc[j]    = hp( h, f.ids[j] );
      }
      f.count  = e - b;
      f.normal = newell_normal( pc, e - b );
      return;
    }
  }
}

static void apex_face( const hull_dataf &h, gh::manifold_feature &f ) {
  const uint32 real = real_of( &h, h.vertex_count );
  for( uint32 i = 0; i < f.count; ++i ) {
    if( f.ids[i] >= real ) {
      const uint32 a = f.ids[i], b = h.vertex_first[a], e = h.vertex_first[a + 1];
      vec3         pc[4096];
      for( uint32 j = 0; j < e - b; ++j ) {
        f.ids[j] = h.vertex_neighbours[e - 1 - j];
        pc[j]    = hp( h, f.ids[j] );
      }
      f.count  = e - b;
      f.normal = newell_normal( pc, e - b );
      return;
    }
  }
}

namespace {
  // ---- Checks
  // -----------------------------------------------------------------------------------

  usize hull_bytes( const hull_data &h ) {
    return sizeof( hull_data ) + 24 * usize( h.padded_count ) + 32 * usize( h.face_count ) +
           4 * usize( h.vertex_count + 1 ) + 4 * usize( h.vertex_first[h.vertex_count] );
  }

  usize hull_bytes( const hull_dataf &h ) {
    return sizeof( hull_dataf ) + 12 * usize( h.padded_count ) + 20 * usize( h.face_count ) +
           4 * usize( h.vertex_count + 1 ) + 4 * usize( h.vertex_first[h.vertex_count] );
  }

  // The largest height of any vertex over the plane of a face through its highest corner (with
  // the face's stored normal), relative to the hull's largest real coordinate: 0 when the hull
  // is convex. fans_only: only the faces with an apex corner.
  fp64 above_of( const hull_data &h, uint32 real, bool fans_only, uint32 *ids ) {
    const fp64 bound = largest_coordinate( h.x, h.y, h.z, real );
    fp64       worst = 0;
    for( uint32 f = 0; f < h.face_count; ++f ) {
      const uint32 n   = gh::hull_face( h, f, ids );
      bool         fan = false;
      fp64         top = -1e300;
      for( uint32 i = 0; i < n; ++i ) {
        fan = fan || ids[i] >= real;
        top = std::fmax( top, dot( h.normals[f], hp( h, ids[i] ) ) );
      }
      if( fans_only && !fan ) {
        continue;
      }
      for( uint32 v = 0; v < h.vertex_count; ++v ) {
        worst = std::fmax( worst, dot( h.normals[f], hp( h, v ) ) - top );
      }
    }
    return worst / bound;
  }

  fp64 above_of( const hull_dataf &h, uint32 real, bool fans_only, uint32 *ids ) {
    fp64 bound = 0;
    for( uint32 v = 0; v < real; ++v ) {
      bound = std::fmax(
        bound, std::fmax(
                 std::fabs( fp64( h.x[v] ) ),
                 std::fmax( std::fabs( fp64( h.y[v] ) ), std::fabs( fp64( h.z[v] ) ) )
               )
      );
    }
    fp64 worst = 0;
    for( uint32 f = 0; f < h.face_count; ++f ) {
      const uint32 n   = gh::hull_face( h, f, ids );
      const vec3   u   = vec3( h.nx[f], h.ny[f], h.nz[f] );
      bool         fan = false;
      fp64         top = -1e300;
      for( uint32 i = 0; i < n; ++i ) {
        fan = fan || ids[i] >= real;
        top = std::fmax( top, dot( u, hp( h, ids[i] ) ) );
      }
      if( fans_only && !fan ) {
        continue;
      }
      for( uint32 v = 0; v < h.vertex_count; ++v ) {
        worst = std::fmax( worst, dot( u, hp( h, v ) ) - top );
      }
    }
    return worst / bound;
  }

  // The support's answers against the furthest real vertex: short when below it, over when an
  // apex is above it, relative to the hull's largest real coordinate.
  struct support_check {
    fp64   short_by;
    fp64   over_by;
    uint32 apex_answers;
  };

  support_check check_support( const hull_data &h, uint32 real, const vec3 *dirs, uint32 nd ) {
    const fp64    bound = largest_coordinate( h.x, h.y, h.z, real );
    support_check r     = { 0, 0, 0 };
    for( uint32 i = 0; i < nd; ++i ) {
      const uint32 v     = gh::hull_support_from( h, dirs[i], gh::hull_no_warm ).vertex;
      const fp64   got   = dot( hp( h, v ), dirs[i] );
      fp64         truth = -1e300;
      for( uint32 w = 0; w < real; ++w ) {
        truth = std::fmax( truth, dot( hp( h, w ), dirs[i] ) );
      }
      r.short_by = std::fmax( r.short_by, ( truth - got ) / bound );
      r.over_by  = std::fmax( r.over_by, ( got - truth ) / bound );
      r.apex_answers += v >= real ? 1 : 0;
    }
    return r;
  }

  support_check check_support( const hull_dataf &h, uint32 real, const vec3 *dirs, uint32 nd ) {
    fp64 bound = 0;
    for( uint32 v = 0; v < real; ++v ) {
      bound = std::fmax(
        bound, std::fmax(
                 std::fabs( fp64( h.x[v] ) ),
                 std::fmax( std::fabs( fp64( h.y[v] ) ), std::fabs( fp64( h.z[v] ) ) )
               )
      );
    }
    support_check r = { 0, 0, 0 };
    for( uint32 i = 0; i < nd; ++i ) {
      const uint32 v     = gh::hull_support_from( h, dirs[i], gh::hull_no_warm ).vertex;
      const fp64   got   = dot( hp( h, v ), dirs[i] );
      fp64         truth = -1e300;
      for( uint32 w = 0; w < real; ++w ) {
        truth = std::fmax( truth, dot( hp( h, w ), dirs[i] ) );
      }
      r.short_by = std::fmax( r.short_by, ( truth - got ) / bound );
      r.over_by  = std::fmax( r.over_by, ( got - truth ) / bound );
      r.apex_answers += v >= real ? 1 : 0;
    }
    return r;
  }

  void worst_into( support_check &acc, const support_check &c ) {
    acc.short_by = std::fmax( acc.short_by, c.short_by );
    acc.over_by  = std::fmax( acc.over_by, c.over_by );
    acc.apex_answers += c.apex_answers;
  }

  // ---- Queries
  // ----------------------------------------------------------------------------------

  struct query {
    uint32 a, b;
    quat   ra, rb;
    vec3   offset;
  };

  struct answers {
    contact_res  *c;
    manifold_res *m;
    manifold_res *cap;
    uint32        early; // EPA runs that stopped other than converged
  };

  void collect(
    const shape_core *cores, const query *qs, uint32 nq, mem::growing_arena &scratch, answers &out
  ) {
    out.early = 0;
    cap_manifold_options four; // manifold_area() below takes at most 4 points
    four.point_limit = 4;
    for( uint32 i = 0; i < nq; ++i ) {
      const shape a{ vec3( 0, 0, 0 ), qs[i].ra, cores[qs[i].a] };
      const shape b{ qs[i].offset, qs[i].rb, cores[qs[i].b] };
      epa_exit = 0;
      out.c[i] = gjk_epa_contact( a, b, scratch );
      out.early += epa_exit != 0 && epa_exit != 5 ? 1 : 0;
      scratch.reset();
      out.m[i] = convex_manifold( a, b, scratch );
      scratch.reset();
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
    // Variants: 0 the double hull (D), 1 with apexes (DA), 2 converted (F), 3 F's apex hull
    // (FA).
    answers ans[4];
    for( int v = 0; v < 4; ++v ) {
      ans[v].c   = arena.push_array<contact_res>( nq );
      ans[v].m   = arena.push_array<manifold_res>( nq );
      ans[v].cap = arena.push_array<manifold_res>( nq );
    }
    const char *kinds[7] =
      { "sphere",      "ellipsoid",           "prism", "prism, resting", "noisy box",
        "exact prism", "exact prism, resting" };
    char   rows_s[64][320], rows_c[64][320], rows_q[64][320], rows_e[64][400];
    uint32 rows = 0;
    apex_faces  = true;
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
        shape_core        *cores  = arena.push_array<shape_core>( 4 * nh );
        const hull_data  **dh     = arena.push_array<const hull_data *>( nh );
        apex_build        *da     = arena.push_array<apex_build>( nh );
        const hull_dataf **fh     = arena.push_array<const hull_dataf *>( nh );
        apex_buildf       *fa     = arena.push_array<apex_buildf>( nh );
        vec3              *all    = arena.push_array<vec3>( usize( nh ) * ( target + 8 ) );
        uint32            *ns     = arena.push_array<uint32>( nh );
        uint32            *ids    = arena.push_array<uint32>( 8192 );
        xor_shift::Rng32   prng( 77 + target + 1000 * kind );
        const quat         one( 0, 0, 0, 1 );
        known_count = 0;
        for( uint32 k = 0; k < nh; ++k ) {
          ns[k] = make_points(
            kind == kind_resting || kind >= kind_exact_prism ? kind_prism : kind, target, prng,
            all + usize( k ) * ( target + 8 )
          );
        }
        fp64   vd = 0, fd = 0, fda = 0, apx = 0, bd = 0, bda = 0, bf = 0, bfa = 0, lift_d = 0,
               lift_f = 0;
        uint32 past = 0, climbs[4] = { 0, 0, 0, 0 };
        fp64   above_fan[2] = { 0, 0 }, above_all[4] = { 0, 0, 0, 0 };
        support_check sup[4] = {};
        for( uint32 k = 0; k < nh; ++k ) {
          dh[k] =
            make_hull_data( all + usize( k ) * ( target + 8 ), ns[k], arena, scratch, qb ).hull;
          scratch.reset();
          da[k] = add_apexes( *dh[k], arena, scratch );
          scratch.reset();
          fh[k] = convert_hull_dataf( *dh[k], arena );
          fa[k] = apexes_f( da[k], arena, scratch );
          scratch.reset();
          known_hulls[known_count]  = da[k].h;
          known_real[known_count++] = da[k].real;
          known_hulls[known_count]  = fa[k].h;
          known_real[known_count++] = fa[k].real;
          cores[k]                  = make_hull( vec3( 0, 0, 0 ), one, dh[k] ).core;
          cores[nh + k]             = make_hull( vec3( 0, 0, 0 ), one, da[k].h ).core;
          cores[2 * nh + k]         = make_hull( vec3( 0, 0, 0 ), one, fh[k] ).core;
          cores[3 * nh + k]         = make_hull( vec3( 0, 0, 0 ), one, fa[k].h ).core;
          vd += dh[k]->vertex_count;
          fd += dh[k]->face_count;
          fda += da[k].h->face_count;
          apx += da[k].apexes;
          bd += fp64( hull_bytes( *dh[k] ) );
          bda += fp64( hull_bytes( *da[k].h ) );
          bf += fp64( hull_bytes( *fh[k] ) );
          bfa += fp64( hull_bytes( *fa[k].h ) );
          lift_d = std::fmax( lift_d, da[k].lift );
          lift_f = std::fmax( lift_f, fa[k].lift );
          past += fa[k].past_bound;
          climbs[0] += gh::hull_climbs( *dh[k] ) ? 1 : 0;
          climbs[1] += gh::hull_climbs( *da[k].h ) ? 1 : 0;
          climbs[2] += gh::hull_climbs( *fh[k] ) ? 1 : 0;
          climbs[3] += gh::hull_climbs( *fa[k].h ) ? 1 : 0;
          const uint32 real = da[k].real;
          above_fan[0]      = std::fmax( above_fan[0], above_of( *da[k].h, real, true, ids ) );
          above_fan[1]      = std::fmax( above_fan[1], above_of( *fa[k].h, real, true, ids ) );
          above_all[0]      = std::fmax( above_all[0], above_of( *dh[k], real, false, ids ) );
          above_all[1]      = std::fmax( above_all[1], above_of( *da[k].h, real, false, ids ) );
          above_all[2]      = std::fmax( above_all[2], above_of( *fh[k], real, false, ids ) );
          above_all[3]      = std::fmax( above_all[3], above_of( *fa[k].h, real, false, ids ) );
          // Directions: random ones, and each big face's normal, exact and tilted by 1e-9 to
          // 1e-4.
          const uint32 nr   = quick ? 128 : 512;
          vec3        *dirs = scratch.push_array<vec3>( nr + 9 * dh[k]->face_count );
          uint32       nd   = 0;
          for( ; nd < nr; ++nd ) {
            dirs[nd] = random_unit( prng );
          }
          for( uint32 f = 0; f < dh[k]->face_count; ++f ) {
            if( gh::hull_face( *dh[k], f, ids ) < apex_from ) {
              continue;
            }
            const vec3 u = dh[k]->normals[f];
            dirs[nd++]   = u;
            for( int t = 0; t < 8; ++t ) {
              dirs[nd++] =
                norm( u + cross( u, random_unit( prng ) ) * std::pow( 10.0, -9 + 5 * t / 7.0 ) );
            }
          }
          worst_into( sup[0], check_support( *dh[k], real, dirs, nd ) );
          worst_into( sup[1], check_support( *da[k].h, real, dirs, nd ) );
          worst_into( sup[2], check_support( *fh[k], real, dirs, nd ) );
          worst_into( sup[3], check_support( *fa[k].h, real, dirs, nd ) );
          sup[0].apex_answers = nd; // the directions' count, for the share below
          scratch.reset();
        }
        // Builds: the double build, the apex step on it, the converter, the float apex step.
        fp64 t[4] = { 1e300, 1e300, 1e300, 1e300 };
        for( int r = 0; r < 5; ++r ) {
          const usize m0 = arena.pos();
          int64       s0 = os::ticks();
          for( uint32 k = 0; k < nh; ++k ) {
            keep_value(
              make_hull_data( all + usize( k ) * ( target + 8 ), ns[k], arena, scratch, qb )
                .hull->vertex_count
            );
            scratch.reset();
          }
          t[0] = std::fmin( t[0], us_since( s0, nh ) );
          s0   = os::ticks();
          for( uint32 k = 0; k < nh; ++k ) {
            keep_value( add_apexes( *dh[k], arena, scratch ).apexes );
            scratch.reset();
          }
          t[1] = std::fmin( t[1], us_since( s0, nh ) );
          s0   = os::ticks();
          for( uint32 k = 0; k < nh; ++k ) {
            keep_value( convert_hull_dataf( *dh[k], arena )->vertex_count );
          }
          t[2] = std::fmin( t[2], us_since( s0, nh ) );
          s0   = os::ticks();
          for( uint32 k = 0; k < nh; ++k ) {
            keep_value( apexes_f( da[k], arena, scratch ).h->vertex_count );
            scratch.reset();
          }
          t[3] = std::fmin( t[3], us_since( s0, nh ) );
          arena.pop( arena.pos() - m0 );
        }
        std::snprintf(
          rows_s[rows], sizeof( rows_s[rows] ),
          "| %s | %u | %.0f | %.1f | %.0f, %.0f | %.3f | %.3f | %.3f | %.3f | %.0e | %.0e | %u "
          "| %u, %u, %u, %u |\n",
          kinds[kind], target, vd / nh, apx / nh, fd / nh, fda / nh, bda / bd, bfa / bf,
          t[1] / t[0], t[3] / t[2], lift_d, lift_f, past, climbs[0], climbs[1], climbs[2], climbs[3]
        );
        const fp64 share = 100.0 / fp64( sup[0].apex_answers );
        std::snprintf(
          rows_c[rows], sizeof( rows_c[rows] ),
          "| %s | %u | %.0e, %.0e | %.0e, %.0e, %.0e, %.0e | %.0e, %.0e, %.0e, %.0e | %.0e, "
          "%.0e | %.1f, %.1f |\n",
          kinds[kind], target, above_fan[0], above_fan[1], above_all[0], above_all[1], above_all[2],
          above_all[3], sup[0].short_by, sup[1].short_by, sup[2].short_by, sup[3].short_by,
          sup[1].over_by, sup[3].over_by, sup[1].apex_answers * share / nh,
          sup[3].apex_answers * share / nh
        );
        // Queries.
        const query *q = resting ? qr : qs;
        fp64         ns_q[4], calls[4];
        for( int v = 0; v < 4; ++v ) {
          support_calls = 0;
          collect( cores + v * nh, q, nq, scratch, ans[v] );
          ns_q[v] = 1e300;
          for( int r = 0; r < 5; ++r ) {
            const int64 s0 = os::ticks();
            support_calls  = 0;
            keep_value( time_queries( cores + v * nh, q, nq, scratch ) );
            ns_q[v]  = std::fmin( ns_q[v], us_since( s0, nq ) * 1e3 );
            calls[v] = fp64( support_calls ) / nq;
          }
        }
        std::snprintf(
          rows_q[rows], sizeof( rows_q[rows] ),
          "| %s | %u | %.0f, %.0f, %.0f, %.0f | %.3f | %.3f | %.1f, %.1f, %.1f, %.1f | %u, %u, "
          "%u, %u |\n",
          kinds[kind], target, ns_q[0], ns_q[1], ns_q[2], ns_q[3], ns_q[1] / ns_q[0],
          ns_q[3] / ns_q[2], calls[0], calls[1], calls[2], calls[3], ans[0].early, ans[1].early,
          ans[2].early, ans[3].early
        );
        const errors e1 = compare( ans[0], ans[1], nq ), e2 = compare( ans[0], ans[2], nq ),
                     e3 = compare( ans[0], ans[3], nq );
        std::snprintf(
          rows_e[rows], sizeof( rows_e[rows] ),
          "| %s | %u | %u, %u, %u | %.0e, %.0e, %.0e | %.0e, %.0e, %.0e | %u, %u, %u | %.0e, "
          "%.0e, %.0e | %u, %u, %u | %.0e, %.0e, %.0e |\n",
          kinds[kind], target, e1.status, e2.status, e3.status, e1.distance, e2.distance,
          e3.distance, e1.normal, e2.normal, e3.normal, e1.counts, e2.counts, e3.counts, e1.area,
          e2.area, e3.area, e1.cap_counts, e2.cap_counts, e3.cap_counts, e1.cap_area, e2.cap_area,
          e3.cap_area
        );
        ++rows;
        std::fprintf( stderr, "%s %u done\n", kinds[kind], target );
        arena.pop( arena.pos() - mark );
      }
    }
    apex_faces = false;

    std::printf(
      "\n## Structure and build (level %s)\n\n"
      "%u hulls per kind and size, means per hull. D the double hull, DA with apexes, F "
      "converted, FA "
      "DA converted with its apexes placed again. Bytes: DA over D and FA over F, lower is "
      "better. "
      "Build: the apex step over the build it follows (DA over make_hull_data, FA over "
      "make_hull_dataf), best of 5. Lift: the largest apex height over its face's corners' "
      "mean, "
      "relative to the largest coordinate. Past bound: FA apexes beyond the converter's bound. "
      "Climbs: hulls of the %u that climb, D, DA, F, FA.\n\n"
      "| kind | points | vertices | apexes | faces D, DA | bytes DA/D | bytes FA/F | build DA "
      "| build FA | "
      "lift D | lift F | past bound | climbs "
      "|\n|---|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---|\n",
      level, nh, nh
    );
    for( uint32 r = 0; r < rows; ++r ) {
      std::printf( "%s", rows_s[r] );
    }
    std::printf(
      "\n## Convexity and the support (level %s)\n\n"
      "Above: the largest height of any vertex over a face's plane through its highest corner, "
      "relative to the largest coordinate, over the hulls (0 = convex); fans: only the faces "
      "with an "
      "apex. Short: the support's largest shortfall below the furthest real vertex, the same "
      "way, over "
      "random directions and each big face's normal exact and tilted by 1e-9 to 1e-4. Over: "
      "the largest "
      "an apex answer stands above the furthest real vertex. Apex: %% of those directions "
      "answered by an "
      "apex. Lower is better for all.\n\n"
      "| kind | points | above fans DA, FA | above all D, DA, F, FA | short D, DA, F, FA | "
      "over DA, FA | apex "
      "%% DA, FA |\n|---|---:|---|---|---|---|---|\n",
      level
    );
    for( uint32 r = 0; r < rows; ++r ) {
      std::printf( "%s", rows_c[r] );
    }
    std::printf(
      "\n## Query time (level %s)\n\n"
      "ns per gjk_epa_contact, best of 5, D, DA, F, FA, lower is better; ratios DA/D and FA/F, "
      "above 1 = "
      "slower. Supports: support calls per query. Early: EPA runs that stopped other than "
      "converged "
      "(of %u).\n\n"
      "| kind | points | ns D, DA, F, FA | DA/D | FA/F | supports D, DA, F, FA | early D, DA, "
      "F, FA |\n"
      "|---|---:|---|---:|---:|---|---|\n",
      level, nq
    );
    for( uint32 r = 0; r < rows; ++r ) {
      std::printf( "%s", rows_q[r] );
    }
    std::printf(
      "\n## Against the double hull (level %s)\n\n"
      "DA, F and FA against D over the same queries (of %u). Status: contacts whose status "
      "differs. "
      "Distance, normal: the largest differences. Manifold, cap: manifolds (manifold(), "
      "cap_manifold()) "
      "whose point count differs, and the largest relative difference of their areas (the convex "
      "hull of the points across the normal). "
      "Lower is better.\n\n"
      "| kind | points | status | distance | normal | manifold counts | manifold area | cap "
      "counts | "
      "cap area |\n|---|---:|---|---|---|---|---|---|---|\n",
      level, nq
    );
    for( uint32 r = 0; r < rows; ++r ) {
      std::printf( "%s", rows_e[r] );
    }
  }

} // namespace

int main( int argc, char **argv ) {
  split_faces      = false; // measured on the hulls as built before the face split
  const bool quick = argc > 1 && std::strcmp( argv[1], "quick" ) == 0;
  std::printf( "\n# Apexes lifted until the fan is convex\n" );
  apex_convex = true;
  run( quick );
  std::printf( "\n# Apexes at the height of the face's highest corner\n" );
  apex_convex = false;
  run( quick );
  return 0;
}
