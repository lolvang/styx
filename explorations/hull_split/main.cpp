// Split hulls: the library's split of hull faces of 5 or more corners into pieces of up to 4
// corners, with each piece's own corners lowered under its parent's planes
// (helpers::hull_split_form), against the same hulls unsplit (helpers::temp_split_faces off).
//
// Per kind and size it reports the structure and build cost, convexity and the support's
// shortfall against the furthest vertex, the time of gjk_epa_contact and manifold, and the
// answers of gjk_epa_contact, manifold and cap_manifold against the unsplit double hull's. The
// manifold uses the piece hull_feature picks (no hook), so its area is compared with the
// unsplit hull's, which uses the whole face.

#include <cmath>
#include <cstdio>
#include <cstring>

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

  std::size_t hull_bytes( const hull_data &h ) {
    return sizeof( hull_data ) + 24 * std::size_t( h.padded_count ) +
           32 * std::size_t( h.face_count ) + 4 * std::size_t( h.vertex_count + 1 ) +
           4 * std::size_t( h.vertex_first[h.vertex_count] );
  }

  std::size_t hull_bytes( const hull_dataf &h ) {
    return sizeof( hull_dataf ) + 12 * std::size_t( h.padded_count ) +
           20 * std::size_t( h.face_count ) + 4 * std::size_t( h.vertex_count + 1 ) +
           4 * std::size_t( h.vertex_first[h.vertex_count] );
  }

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

  support_check check_support( const hull_dataf &h, const vec3 *dirs, uint32 nd ) {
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
      r.short_count += s > 1e-9 ? 1 : 0;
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
    contact_res  *c;
    manifold_res *m;
    manifold_res *cap;
    uint32        early; // EPA runs that stopped other than converged
  };

  void collect(
    const shape_core *cores, const query *qs, uint32 nq, mem::growing_arena &scratch, answers &out
  ) {
    out.early = 0;
    for( uint32 i = 0; i < nq; ++i ) {
      const shape a{ vec3( 0, 0, 0 ), qs[i].ra, cores[qs[i].a] };
      const shape b{ qs[i].offset, qs[i].rb, cores[qs[i].b] };
      gh::temp_epa_exit = 0;
      out.c[i]          = gjk_epa_contact( a, b, scratch );
      out.early += gh::temp_epa_exit != 0 && gh::temp_epa_exit != 5 ? 1 : 0;
      scratch.reset();
      out.m[i] = manifold( a, b, scratch );
      scratch.reset();
      out.cap[i] = cap_manifold( a, b, scratch );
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

  NOINL fp64 time_manifolds(
    const shape_core *cores, const query *qs, uint32 nq, mem::growing_arena &scratch
  ) {
    fp64 acc = 0;
    for( uint32 i = 0; i < nq; ++i ) {
      const shape a{ vec3( 0, 0, 0 ), qs[i].ra, cores[qs[i].a] };
      const shape b{ qs[i].offset, qs[i].rb, cores[qs[i].b] };
      acc += fp64( manifold( a, b, scratch ).count );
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
        const std::size_t  mark   = arena.pos();
        shape_core        *cores  = arena.push_array<shape_core>( nvar * nh );
        const hull_data  **d0     = arena.push_array<const hull_data *>( nh );
        const hull_data  **d1     = arena.push_array<const hull_data *>( nh );
        const hull_dataf **f0     = arena.push_array<const hull_dataf *>( nh );
        const hull_dataf **f1     = arena.push_array<const hull_dataf *>( nh );
        vec3              *all    = arena.push_array<vec3>( std::size_t( nh ) * ( target + 8 ) );
        uint32            *ns     = arena.push_array<uint32>( nh );
        uint32            *ids    = arena.push_array<uint32>( 8192 );
        xor_shift::Rng32   prng( 77 + target + 1000 * kind );
        const quat         one( 0, 0, 0, 1 );
        for( uint32 k = 0; k < nh; ++k ) {
          ns[k] = make_points(
            kind == kind_resting || kind >= kind_exact_prism ? kind_prism : kind, target, prng,
            all + std::size_t( k ) * ( target + 8 )
          );
        }
        fp64 vd = 0, fd0 = 0, fd1 = 0, bd0 = 0, bd1 = 0, bf0 = 0, bf1 = 0, moved_d = 0, moved_f = 0;
        uint32        climbs[2] = { 0, 0 }, ndirs = 0;
        fp64          above[nvar] = {};
        support_check sup[nvar]   = {};
        for( uint32 k = 0; k < nh; ++k ) {
          const vec3 *pts      = all + std::size_t( k ) * ( target + 8 );
          gh::temp_split_faces = false;
          d0[k]                = make_hull_data( pts, ns[k], arena, scratch, qb ).hull;
          scratch.reset();
          gh::temp_split_faces = true;
          d1[k]                = make_hull_data( pts, ns[k], arena, scratch, qb ).hull;
          scratch.reset();
          f0[k]             = make_hull_dataf( *d0[k], arena );
          f1[k]             = make_hull_dataf( *d1[k], arena );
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
          const std::size_t m0 = arena.pos();
          for( int split = 0; split < 2; ++split ) {
            gh::temp_split_faces = split == 1;
            const int64 s0       = os::ticks();
            for( uint32 k = 0; k < nh; ++k ) {
              keep_value(
                make_hull_data( all + std::size_t( k ) * ( target + 8 ), ns[k], arena, scratch, qb )
                  .hull->vertex_count
              );
              scratch.reset();
            }
            t[split] = std::fmin( t[split], us_since( s0, nh ) );
          }
          gh::temp_split_faces = true;
          for( int split = 0; split < 2; ++split ) {
            const int64 s0 = os::ticks();
            for( uint32 k = 0; k < nh; ++k ) {
              keep_value( make_hull_dataf( split == 1 ? *d1[k] : *d0[k], arena )->vertex_count );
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
            keep_value( time_manifolds( cores + v * nh, q, nq, scratch ) );
            ns_m[v] = std::fmin( ns_m[v], us_since( s0, nq ) * 1e3 );
          }
        }
        std::snprintf(
          rows_q[rows], sizeof( rows_q[rows] ),
          "| %s | %u | %.0f, %.0f, %.0f, %.0f | %.2f, %.2f | %.0f, %.0f, %.0f, %.0f | %.2f, %.2f "
          "| %u, %u, %u, %u |\n",
          kinds[kind], target, ns_c[0], ns_c[1], ns_c[2], ns_c[3], ns_c[1] / ns_c[0],
          ns_c[3] / ns_c[2], ns_m[0], ns_m[1], ns_m[2], ns_m[3], ns_m[1] / ns_m[0],
          ns_m[3] / ns_m[2], ans[0].early, ans[1].early, ans[2].early, ans[3].early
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
    gh::temp_split_faces = true;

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
      "F/F0, above 1 = slower. Early: EPA runs that stopped other than converged (of %u).\n\n"
      "| kind | points | contact ns D0, D, F0, F | contact D/D0, F/F0 | manifold ns D0, D, F0, "
      "F | manifold D/D0, F/F0 | early D0, D, F0, F |\n"
      "|---|---:|---|---|---|---|---|\n",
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
      const std::size_t       mark   = arena.pos();
      vec3                   *all    = arena.push_array<vec3>( std::size_t( nh ) * ( target + 8 ) );
      uint32                 *ns     = arena.push_array<uint32>( nh );
      const hull_data       **d0     = arena.push_array<const hull_data *>( nh );
      const hull_data       **d1     = arena.push_array<const hull_data *>( nh );
      xor_shift::Rng32        prng( 77 + target + 1000 * kind );
      for( uint32 k = 0; k < nh; ++k ) {
        ns[k] = make_points(
          kind >= kind_exact_prism ? kind_prism : kind, target, prng,
          all + std::size_t( k ) * ( target + 8 )
        );
        gh::temp_split_faces = false;
        d0[k] =
          make_hull_data( all + std::size_t( k ) * ( target + 8 ), ns[k], arena, scratch, qb ).hull;
        scratch.reset();
        gh::temp_split_faces = true;
        d1[k] =
          make_hull_data( all + std::size_t( k ) * ( target + 8 ), ns[k], arena, scratch, qb ).hull;
        scratch.reset();
      }
      fp64 best[11];
      for( int i = 0; i < 11; ++i ) {
        best[i] = 1e300;
      }
      for( uint32 r = 0; r < reps; ++r ) {
        const std::size_t m0 = arena.pos();
        fp64              t[11];
        for( int split = 0; split < 2; ++split ) {
          gh::temp_split_faces = split == 1;
          for( int i = 0; i < 6; ++i ) {
            gh::temp_split_ticks[i] = 0;
          }
          const int64 s0 = os::ticks();
          for( uint32 k = 0; k < nh; ++k ) {
            keep_value(
              make_hull_data( all + std::size_t( k ) * ( target + 8 ), ns[k], arena, scratch, qb )
                .hull->vertex_count
            );
            scratch.reset();
          }
          t[split] = us_since( s0, nh );
        }
        for( int i = 0; i < 5; ++i ) {
          t[2 + i] = fp64( gh::temp_split_ticks[i] ) * os::tick_seconds() * 1e6 / nh;
        }
        for( int split = 0; split < 2; ++split ) {
          gh::temp_split_ticks[5] = 0;
          const int64 s0          = os::ticks();
          for( uint32 k = 0; k < nh; ++k ) {
            keep_value( make_hull_dataf( split == 1 ? *d1[k] : *d0[k], arena )->vertex_count );
          }
          t[7 + split] = us_since( s0, nh );
        }
        t[9] = fp64( gh::temp_split_ticks[5] ) * os::tick_seconds() * 1e6 / nh;
        for( int i = 0; i < 10; ++i ) {
          best[i] = std::fmin( best[i], t[i] );
        }
        arena.pop( arena.pos() - m0 );
      }
      gh::temp_split_faces = true;
      const char *names[]  = { "sphere", "", "prism", "", "", "exact prism" };
      std::printf(
        "| %s %u | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f | %.2f |\n",
        names[kind], target, best[0], best[1], best[2], best[3], best[4], best[5], best[6], best[7],
        best[8], best[9]
      );
      arena.pop( arena.pos() - mark );
    }
  }

} // namespace

int main( int argc, char **argv ) {
  if( argc > 1 && std::strcmp( argv[1], "phases" ) == 0 ) {
    phases();
    return 0;
  }
  const bool quick = argc > 1 && std::strcmp( argv[1], "quick" ) == 0;
  run( quick );
  return 0;
}
