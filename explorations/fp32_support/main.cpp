// EXPERIMENT: a float hull's support computed in fp32 only, in contact queries.
//
// The library's float hull scans its vertices widened to fp64 (below the fp32 filter's
// threshold) or with the exact fp32 filter, so its support is the furthest vertex as fp64 finds
// it. A scan in fp32 only can pick a vertex up to about 1e-7 of the hull's size short of the
// furthest where vertices nearly tie, and EPA, which takes the smallest support value along a
// face's normal as an upper bound on the depth, then stops early. This times the three queries
// (gjk_epa_contact, contact with MPR, manifold) with the library's float hull, with its scan in
// fp32 only, and with that scan plus EPA allowing for the support's shortfall, and compares
// every answer with a double hull holding the same (widened) values. The original double hull
// against that widened one is the yardstick: the error storing the hull in fp32 costs already.
//
// The library asks the hook STYX_HOOK_FP32_SCAN which scan to use (EPA's allowance has left it);
// two more hooks count the support calls and EPA's exits.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

// The library's hooks this program sets (src/geometric/helpers/hooks.inl).
static unsigned epa_exit = 0; // why the last EPA run stopped, 0 when none ran
#define STYX_HOOK_EPA_EXIT( why ) epa_exit = why
static unsigned long long support_calls = 0;
#define STYX_HOOK_SUPPORT_CALL() ++support_calls
static bool fp32_scan = false;
#define STYX_HOOK_FP32_SCAN() fp32_scan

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

  // Points of the kind: 0 a sphere, 1 an ellipsoid (y 0.6, z 0.35), 2 a prism on an n / 2-gon of
  // radius 0.8 and height 1 (8 points: a box), turned by prism_turn.
  uint32 make_points( int kind, uint32 target, xor_shift::Rng32 &rng, vec3 *out ) {
    uint32 n = 0;
    if( kind < 2 ) {
      for( ; n < target; ++n ) {
        out[n] = random_unit( rng );
        if( kind == 1 ) {
          out[n] = vec3( out[n].x, 0.6 * out[n].y, 0.35 * out[n].z );
        }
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

  // A double hull holding a float hull's values widened.
  const hull_data *widened( const hull_dataf &h, mem::growing_arena &a ) {
    hull_data *r = a.push_array<hull_data>( 1 );
    fp64      *x = a.push_array<fp64>( h.padded_count );
    fp64      *y = a.push_array<fp64>( h.padded_count );
    fp64      *z = a.push_array<fp64>( h.padded_count );
    vec3      *n = a.push_array<vec3>( h.face_count );
    for( uint32 v = 0; v < h.padded_count; ++v ) {
      x[v] = h.x[v];
      y[v] = h.y[v];
      z[v] = h.z[v];
    }
    for( uint32 f = 0; f < h.face_count; ++f ) {
      n[f] = vec3( h.nx[f], h.ny[f], h.nz[f] );
    }
    r->x                 = x;
    r->y                 = y;
    r->z                 = z;
    r->normals           = n;
    r->face_edges        = h.face_edges;
    r->vertex_first      = h.vertex_first;
    r->vertex_neighbours = h.vertex_neighbours;
    r->vertex_across     = h.vertex_across;
    r->vertex_count      = h.vertex_count;
    r->padded_count      = h.padded_count;
    r->face_count        = h.face_count;
    r->dimension         = h.dimension;
    for( int k = 0; k < 27; ++k ) {
      r->starts[k] = h.starts[k];
    }
    r->volume     = h.volume;
    r->mean_width = h.mean_width;
    r->solid      = h.solid;
    r->surface    = h.surface;
    r->face_gap   = h.face_gap;
    return r;
  }

  struct query {
    uint32 a, b;
    quat   ra, rb;
    vec3   offset;
  };

  enum query_fn { fn_gjk_epa = 0, fn_contact = 1, fn_manifold = 2 };

  contact_res run_one(
    int fn, const shape_core *cores, const query &q, mem::growing_arena &scratch, manifold_res *m
  ) {
    const shape a{ vec3( 0, 0, 0 ), q.ra, cores[q.a] };
    const shape b{ q.offset, q.rb, cores[q.b] };
    contact_res c;
    if( fn == fn_gjk_epa ) {
      c = gjk_epa_contact( a, b, scratch );
    } else if( fn == fn_contact ) {
      c = convex_contact( a, b, scratch );
    } else {
      const manifold_res r = convex_manifold( a, b, scratch );
      c                    = r.contact;
      if( m != nullptr ) {
        *m = r;
      }
    }
    scratch.reset();
    return c;
  }

  NOINL fp64 run_all(
    int fn, const shape_core *cores, const query *qs, uint32 nq, mem::growing_arena &scratch
  ) {
    fp64 acc = 0;
    for( uint32 i = 0; i < nq; ++i ) {
      acc += run_one( fn, cores, qs[i], scratch, nullptr ).distance;
    }
    return acc;
  }

  fp64 ns_since( int64 start, fp64 calls ) {
    return fp64( os::ticks() - start ) * os::tick_seconds() * 1e9 / calls;
  }

  // One variant's answers and counts over the queries.
  struct answers {
    contact_res  *c;
    manifold_res *m;
    fp64          calls;         // support calls per query
    fp64          gjk, epa, mpr; // iterations per query
    uint32        unconv;        // queries with converged false
    uint32        early;         // EPA runs that stopped other than converged
    uint32        exits[7];      // EPA runs by epa_exit
  };

  // The early EPA stops by reason: fell, passed the upper bound, cap, horizon; "-" for none.
  const char *exits_text( const answers &a, char *buf ) {
    if( a.early == 0 ) {
      return "-";
    }
    buf[0]               = 0;
    const char *names[7] = { "", "none", "fell", "passed", "cap", "", "horizon" };
    usize       at       = 0;
    for( uint32 k = 1; k < 7; ++k ) {
      if( k != 5 && a.exits[k] != 0 ) {
        at +=
          std::snprintf( buf + at, 64 - at, "%s%s %u", at > 0 ? " " : "", names[k], a.exits[k] );
      }
    }
    return buf;
  }

  void collect(
    int fn, const shape_core *cores, const query *qs, uint32 nq, mem::growing_arena &scratch,
    answers &out
  ) {
    out.unconv = 0;
    out.early  = 0;
    for( uint32 k = 0; k < 7; ++k ) {
      out.exits[k] = 0;
    }
    const uint64 calls_from = support_calls;
    fp64         gjk = 0, epa = 0, mpr = 0;
    for( uint32 i = 0; i < nq; ++i ) {
      epa_exit = 0;
      out.c[i] = run_one( fn, cores, qs[i], scratch, fn == fn_manifold ? &out.m[i] : nullptr );
      out.unconv += out.c[i].converged ? 0 : 1;
      gjk += out.c[i].gjk_iterations;
      epa += out.c[i].epa_iterations;
      mpr += out.c[i].mpr_iterations;
      out.early += epa_exit != 0 && epa_exit != 5 ? 1 : 0;
      ++out.exits[epa_exit];
    }
    out.calls = fp64( support_calls - calls_from ) / nq;
    out.gjk   = gjk / nq;
    out.epa   = epa / nq;
    out.mpr   = mpr / nq;
  }

  // How far one variant's answers are from the reference's.
  struct errors {
    uint32 status;           // queries whose status (or manifold point count) differs
    fp64   distance, dist99; // |distance difference|: largest, 99th percentile
    fp64   normal, normal99; // length of the normals' difference
    fp64   point;            // largest distance between matching contact points (point_a)
  };

  errors compare(
    int fn, const answers &ref, const answers &other, uint32 nq, fp64 *scratch_d, fp64 *scratch_n
  ) {
    errors e = {};
    uint32 k = 0;
    for( uint32 i = 0; i < nq; ++i ) {
      const contact_res &a = ref.c[i];
      const contact_res &b = other.c[i];
      if( a.status != b.status ) {
        ++e.status;
        continue;
      }
      if( fn == fn_contact && a.status == contact_separated ) {
        continue; // contact() gives no distance for shapes beyond the radii
      }
      const fp64 dd = std::fabs( a.distance - b.distance );
      const fp64 dn = len( a.normal - b.normal );
      scratch_d[k]  = dd;
      scratch_n[k]  = dn;
      ++k;
      e.distance = dd > e.distance ? dd : e.distance;
      e.normal   = dn > e.normal ? dn : e.normal;
      fp64 dp    = len( a.point_a - b.point_a );
      if( fn == fn_manifold ) {
        const manifold_res &ma = ref.m[i];
        const manifold_res &mb = other.m[i];
        if( ma.count != mb.count ) {
          ++e.status;
          continue;
        }
        dp = 0;
        for( uint32 p = 0; p < ma.count; ++p ) {
          fp64 nearest = 1e300;
          for( uint32 q = 0; q < mb.count; ++q ) {
            const fp64 l = len( ma.points[p].point_a - mb.points[q].point_a );
            nearest      = l < nearest ? l : nearest;
          }
          dp = nearest > dp ? nearest : dp;
        }
      }
      e.point = dp > e.point ? dp : e.point;
    }
    if( k > 0 ) {
      std::sort( scratch_d, scratch_d + k );
      std::sort( scratch_n, scratch_n + k );
      const uint32 at = uint32( fp64( k - 1 ) * 0.99 );
      e.dist99        = scratch_d[at];
      e.normal99      = scratch_n[at];
    }
    return e;
  }

  void set_variant( int v ) {
    // 0 original double, 1 widened double, 2 float as the library has it, 3 fp32 scan,
    // 4 fp32 scan with EPA's allowance in its upper-bound check: since that hook left the
    // library (EPA now always allows half of fp32's spacing for float hulls in its bound checks), 4
    // runs as 3, and the README keeps its earlier results.
    fp32_scan = v >= 3;
  }

  void run( bool small ) {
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
    const uint32       nh = 32, nq = small ? 128 : 2048;
    xor_shift::Rng32   rng( 2029 );
    vec3              *pts = arena.push_array<vec3>( 4096 );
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
    answers ans[5];
    for( int v = 0; v < 5; ++v ) {
      ans[v].c = arena.push_array<contact_res>( nq );
      ans[v].m = arena.push_array<manifold_res>( nq );
    }
    fp64 *sd = arena.push_array<fp64>( nq );
    fp64 *sn = arena.push_array<fp64>( nq );

    const char  *fn_names[3] = { "gjk_epa_contact", "contact", "manifold" };
    const char  *kinds[4]    = { "sphere", "ellipsoid", "prism", "prism, resting" };
    const uint32 sizes[]     = { 8, 16, 32, 64, 128, 256, 512 };
    for( int fn = 0; fn < 3; ++fn ) {
      std::printf(
        "\n## %s (level %s)\n\n"
        "%u hulls of each kind and size, %u queries (the resting prisms stacked cap on cap). Time: "
        "ns per query, the best of 5, lower is better, for the widened double hull (W), the "
        "float hull as the library has it (F), its scan in fp32 only (S) and that with EPA's "
        "allowance in its upper-bound check (E); S / F and E / F below 1 = faster. Calls: support "
        "calls per query. Errors "
        "against W, for O (the original double hull: what fp32 storage costs), S and E: status "
        "changed (or manifold point count), the largest and 99th-percentile |distance "
        "difference|, the largest length of the normals' difference, the largest distance "
        "between contact points (the hulls are about 1 across). Unconverged and early EPA stops "
        "are counts out of the queries.\n\n"
        "| kind | points | vertices | W | F | S | E | S / F | E / F | calls F, S, E | status O, "
        "S, E | max distance O, S, E | p99 distance S, E | max normal O, S, E | max point O, S, "
        "E | unconverged F, S, E | early EPA W | early EPA S | early EPA E |\n"
        "|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---|---|---|---|---|---|---|---|---|\n",
        fn_names[fn], level, nh, nq
      );
      for( int kind = 0; kind < 4; ++kind ) {
        for( const uint32 target : sizes ) {
          if( kind >= 2 && target > 256 ) {
            continue; // the lean prism stays at about 140 vertices from here
          }
          if( kind < 2 && target < 16 ) {
            continue;
          }
          const usize mark  = arena.pos();
          shape_core *cores = arena.push_array<shape_core>( 3 * nh ); // O, W, F
          fp64        verts = 0;
          const quat  one( 0, 0, 0, 1 );
          for( uint32 k = 0; k < nh; ++k ) {
            const uint32     n  = make_points( kind >= 2 ? 2 : kind, target, rng, pts );
            const hull_data *hd = make_hull_data( pts, n, arena, scratch ).hull;
            scratch.reset();
            const hull_dataf *hf = convert_hull_dataf( *hd, arena );
            const hull_data  *hw = widened( *hf, arena );
            cores[k]             = make_hull( vec3( 0, 0, 0 ), one, hd ).core;
            cores[nh + k]        = make_hull( vec3( 0, 0, 0 ), one, hw ).core;
            cores[2 * nh + k]    = make_hull( vec3( 0, 0, 0 ), one, hf ).core;
            verts += hd->vertex_count;
          }
          const query *q = kind == 3 ? qr : qs;
          // Variants 2 to 4 run the float cores under different switches.
          const shape_core *of[5] =
            { cores, cores + nh, cores + 2 * nh, cores + 2 * nh, cores + 2 * nh };
          fp64 t[5] = { 1e300, 1e300, 1e300, 1e300, 1e300 };
          for( int r = 0; r < 5; ++r ) {
            for( int v = 1; v < 5; ++v ) {
              set_variant( v );
              const int64 start = os::ticks();
              keep_value( run_all( fn, of[v], q, nq, scratch ) );
              const fp64 x = ns_since( start, fp64( nq ) );
              t[v]         = x < t[v] ? x : t[v];
            }
          }
          for( int v = 0; v < 5; ++v ) {
            set_variant( v );
            collect( fn, of[v], q, nq, scratch, ans[v] );
          }
          std::printf( "iter %s %s %u", fn_names[fn], kinds[kind], target );
          for( int v = 0; v < 5; ++v ) {
            std::printf(
              " | %.2f %.2f %.2f %.2f", ans[v].gjk, ans[v].epa, ans[v].mpr, ans[v].calls
            );
          }
          std::printf( "\n" );
          char         b1[64], b3[64], b4[64];
          const errors eo = compare( fn, ans[1], ans[0], nq, sd, sn );
          const errors es = compare( fn, ans[1], ans[3], nq, sd, sn );
          const errors ee = compare( fn, ans[1], ans[4], nq, sd, sn );
          std::printf(
            "| %s | %u | %.0f | %.0f | %.0f | %.0f | %.0f | %.2f | %.2f | %.1f, %.1f, %.1f | %u, "
            "%u, %u | %.0e, %.0e, %.0e | %.0e, %.0e | %.0e, %.0e, %.0e | %.0e, %.0e, %.0e | %u, "
            "%u, "
            "%u | %s | %s | %s |\n",
            kinds[kind], target, verts / nh, t[1], t[2], t[3], t[4], t[3] / t[2], t[4] / t[2],
            ans[2].calls, ans[3].calls, ans[4].calls, eo.status, es.status, ee.status, eo.distance,
            es.distance, ee.distance, es.dist99, ee.dist99, eo.normal, es.normal, ee.normal,
            eo.point, es.point, ee.point, ans[2].unconv, ans[3].unconv, ans[4].unconv,
            exits_text( ans[1], b1 ), exits_text( ans[3], b3 ), exits_text( ans[4], b4 )
          );
          std::fflush( stdout );
          arena.pop( arena.pos() - mark );
        }
      }
    }
  }
  // The scans alone, each query's direction depending on the last answer (as in contact
  // queries): the widened scan, the filtered scan and the fp32 scan, ns per call.
  void chain_check() {
    mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
    mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
    xor_shift::Rng32   rng( 5 );
    vec3              *pts = arena.push_array<vec3>( 4096 );
    std::printf(
      "\n## The scans alone, chained\n\nns per call, best of 5, lower is better.\n\n"
      "| vertices | widened | filtered | fp32 | fp32 / widened |\n|---:|---:|---:|---:|---:|\n"
    );
    for( const uint32 target : { 16u, 32u, 64u, 128u, 256u } ) {
      const uint32     n  = make_points( 0, target, rng, pts );
      const hull_data *hd = make_hull_data( pts, n, arena, scratch ).hull;
      scratch.reset();
      const hull_dataf *h     = convert_hull_dataf( *hd, arena );
      const uint32      calls = 200000;
      fp64              t[3]  = { 1e300, 1e300, 1e300 };
      uint32            acc   = 0;
      for( int r = 0; r < 5; ++r ) {
        for( int v = 0; v < 3; ++v ) {
          vec3        d( 0.3, 0.5, 0.8 );
          const int64 start = os::ticks();
          for( uint32 i = 0; i < calls; ++i ) {
            uint32 k;
            if( v == 0 ) {
              k = batch::furthest_along( h->x, h->y, h->z, h->padded_count, d );
            } else if( v == 1 ) {
              k = batch::furthest_along( h->x, h->y, h->z, h->padded_count, d, h->bound );
            } else {
              k = batch::furthest_along_in_fp32( h->x, h->y, h->z, h->padded_count, d, h->bound );
            }
            acc += k;
            // the next direction: turned a little, depending on the answer
            d = vec3( d.y + 1e-3 * h->x[k], d.z, -d.x + 1e-3 * h->z[k] );
          }
          const fp64 x = ns_since( start, fp64( calls ) );
          t[v]         = x < t[v] ? x : t[v];
        }
      }
      keep_value( acc );
      std::printf(
        "| %u | %.1f | %.1f | %.1f | %.2f |\n", hd->vertex_count, t[0], t[1], t[2], t[2] / t[0]
      );
      std::fflush( stdout );
    }
  }

  // The climb from the start table against the scan on the same double hull: how often and by
  // how much the climb's vertex falls short along d.
  void climb_check() {
    mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
    mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
    xor_shift::Rng32   rng( 77 );
    vec3              *pts = arena.push_array<vec3>( 4096 );
    std::printf(
      "\n## The climb against the scan on double hulls\n\n"
      "Per kind and size: 32 hulls, 4096 directions each (half random, half within "
      "1e-3 of a cap normal). Short: directions where the climb's vertex is below the "
      "scan's along d; worst: the largest shortfall along a unit d.\n\n"
      "| kind | points | vertices | short | worst |\n|---|---:|---:|---:|---:|\n"
    );
    const char *kinds[3] = { "sphere", "ellipsoid", "prism" };
    for( int kind = 0; kind < 3; ++kind ) {
      for( const uint32 target : { 32u, 64u, 128u, 256u, 512u } ) {
        uint32 shorts = 0;
        fp64   worst = 0, verts = 0;
        for( uint32 k = 0; k < 32; ++k ) {
          const uint32     n  = make_points( kind, target, rng, pts );
          const hull_data *hd = make_hull_data( pts, n, arena, scratch ).hull;
          scratch.reset();
          verts += hd->vertex_count;
          for( uint32 i = 0; i < 4096; ++i ) {
            vec3 d = random_unit( rng );
            if( i % 2 == 1 ) {
              const vec3 cap = rotate( vec3( 0, i % 4 == 1 ? 1.0 : -1.0, 0 ), prism_turn );
              d = norm( cap + random_unit( rng ) * std::pow( 10.0, rng.drand( -9, -3 ) ) );
            }
            const uint32 c  = gh::hull_climb( *hd, hd->starts[gh::hull_start_cell( d )], d );
            const uint32 s  = gh::hull_scan( *hd, d );
            const fp64   dc = gh::hull_dot( *hd, c, d ), ds = gh::hull_dot( *hd, s, d );
            if( dc < ds ) {
              ++shorts;
              worst = ds - dc > worst ? ds - dc : worst;
            }
          }
        }
        std::printf(
          "| %s | %u | %.0f | %u | %.1e |\n", kinds[kind], target, verts / 32, shorts, worst
        );
        std::fflush( stdout );
      }
    }
  }
} // namespace

int main( int argc, char **argv ) {
  const bool small = argc > 1 && std::strcmp( argv[1], "small" ) == 0;
  if( argc > 1 && std::strcmp( argv[1], "chain" ) == 0 ) {
    chain_check();
    return 0;
  }
  if( argc > 1 && std::strcmp( argv[1], "climb" ) == 0 ) {
    climb_check();
    return 0;
  }
  run( small );
  return 0;
}
