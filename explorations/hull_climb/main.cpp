// The size limit for the climbing hull support (collision plan decision 0.13): from how many
// vertices hill climbing from the 26-direction start table beats the SIMD scan, on
// make_hull_data's hulls.
//
// Kinds, by vertex count: points on a sphere (every point a vertex), a prism on an n-gon (the
// caps are merged polygons whose vertices are linked only along the rim, the climb's worst
// case), and a cube filled with points (about 10% of them vertices at these sizes). The library's
// scan (helpers::hull_scan) and climb (helpers::hull_climb from a table filled as make_hull_data
// fills it, here built for every size) run on the same random unit directions; every climb is
// checked against the scan.
//
// All storage is arenas. Run with "small" for a quick smoke run.
#include <cmath>
#include <cstdio>
#include <cstring>

// Every solid hull climbs; the contact table makes a hull scan by leaving out its adjacency.
#define STYX_HULL_CLIMB_VERTICES 2
#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;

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

  // n points of the kind; the cube's count is chosen so the hull has about `target` vertices.
  uint32 make_points( int shape, uint32 target, xor_shift::Rng32 &rng, vec3 *out ) {
    uint32 n = 0;
    switch( shape ) {
      case 0: {
        for( ; n < target; ++n ) {
          out[n] = random_unit( rng );
        }
      } break;
      case 1: {
        for( uint32 j = 0; j < target / 2; ++j ) {
          const fp64 a = 6.283185307179586 * j / ( target / 2 );
          out[n++]     = vec3( 0.8 * std::cos( a ), -0.5, 0.8 * std::sin( a ) );
          out[n++]     = vec3( 0.8 * std::cos( a ), 0.5, 0.8 * std::sin( a ) );
        }
        const quat q = norm( quat( 0.3, -0.5, 0.2, 0.8 ) );
        for( uint32 i = 0; i < n; ++i ) {
          out[i] = rotate( out[i], q );
        }
      } break;
      case 2: {
        // A cube's hull vertex count grows about as n^(1/2.5) here; scale until close.
        const uint32 count = uint32( std::pow( fp64( target ) / 1.6, 2.2 ) );
        for( ; n < count && n < 200000; ++n ) {
          out[n] = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        }
      } break;
    }
    return n;
  }

  // Contact queries (gjk_epa_contact) between distinct hulls, each support waiting on the last
  // as GJK and EPA need it. The program is built with STYX_HULL_CLIMB_VERTICES 2, so every solid
  // hull climbs; a copy of the hull without its adjacency (vertex_neighbours null) scans. Both
  // run the same queries, on double hulls and on their float copies. A float copy that scans is
  // timed twice: as built, whose scan is the fp32 filtered one from the level's
  // extremes_level::filtered_from points, and with its bound set to 0, which makes the scan fall
  // back to the widened one at every size.
  struct query {
    uint32 a, b;
    quat   ra, rb;
    vec3   offset;
  };

  NOINL fp64 run_queries(
    const shape_core *cores, const query *qs, uint32 nq, mem::growing_arena &scratch
  ) {
    fp64 acc = 0;
    for( uint32 i = 0; i < nq; ++i ) {
      const query      &q = qs[i];
      const contact_res c = gjk_epa_contact(
        shape{ vec3( 0, 0, 0 ), q.ra, cores[q.a] }, shape{ q.offset, q.rb, cores[q.b] }, scratch
      );
      acc += c.distance;
      scratch.reset();
    }
    return acc;
  }

  fp64 ns_since( int64 start, fp64 calls ) {
    return fp64( os::ticks() - start ) * os::tick_seconds() * 1e9 / calls;
  }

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

  // Per kind (sphere, ellipsoid, prism) and point count: the mean lean-hull vertex count and ns
  // per contact query, scanning and climbing, the best of 5.
  void contacts( bool small, mem::growing_arena &arena, mem::growing_arena &scratch, vec3 *pts ) {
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
    const uint32     nh = 32, nq = small ? 256 : 2048;
    xor_shift::Rng32 rng( 2027 );
    query           *qs = arena.push_array<query>( nq );
    for( uint32 i = 0; i < nq; ++i ) {
      qs[i].a      = i % nh;
      qs[i].b      = ( i + 1 + i / nh ) % nh;
      qs[i].b      = qs[i].b == qs[i].a ? ( qs[i].a + 1 ) % nh : qs[i].b;
      qs[i].ra     = random_rotation( rng );
      qs[i].rb     = random_rotation( rng );
      qs[i].offset = random_unit( rng ) * rng.drand( 1.0, 2.4 );
    }
    std::printf(
      "\n## Contact queries (level %s)\n\n"
      "gjk_epa_contact between distinct hulls (%u of each kind and size, %u queries, offsets 1 "
      "to\n2.4, some apart and some overlapping). ns per query, the best of 5, lower is better; "
      "ratio =\nscan ns / climb ns, above 1 = the climb is faster. Float scan: widened; float "
      "filtered: the\nfp32 filtered scan from the level's threshold (%u points); filter = "
      "filtered ns / widened ns,\nbelow 1 = the filter pays. Vertices: the lean hull's, mean.\n\n"
      "| kind | points | vertices | double scan | double climb | ratio | float scan | float "
      "filtered | float climb | ratio | filter |\n"
      "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n",
      level, nh, nq, uint32( batch::helpers::extremes_level::filtered_from )
    );
    const char  *names[3] = { "sphere", "ellipsoid", "prism" };
    const uint32 sizes[]  = { 32, 48, 64, 96, 128, 192, 256, 320, 384, 512, 768, 1024, 1536 };
    for( int kind = 0; kind < 3; ++kind ) {
      for( const uint32 target : sizes ) {
        if( kind == 2 && target > 256 ) {
          continue; // the lean prism stays at about 140 vertices from here
        }
        const usize mark  = arena.pos();
        shape_core *cores = arena.push_array<shape_core>( 5 * nh );
        fp64        verts = 0;
        for( uint32 k = 0; k < nh; ++k ) {
          const uint32 n = make_points( kind == 2 ? 1 : 0, target, rng, pts );
          if( kind == 1 ) {
            for( uint32 i = 0; i < n; ++i ) {
              pts[i] = vec3( pts[i].x, 0.6 * pts[i].y, 0.35 * pts[i].z );
            }
          }
          const hull_data *hd = make_hull_data( pts, n, arena, scratch ).hull;
          scratch.reset();
          const hull_dataf *hf  = convert_hull_dataf( *hd, arena );
          hull_data        *ds  = arena.push_array<hull_data>( 1 );
          hull_dataf       *fs  = arena.push_array<hull_dataf>( 1 );
          hull_dataf       *fw  = arena.push_array<hull_dataf>( 1 );
          *ds                   = *hd;
          *fs                   = *hf;
          ds->vertex_neighbours = nullptr;
          fs->vertex_neighbours = nullptr;
          *fw                   = *fs;
          fw->bound             = 0; // out of the filter's range: the widened scan
          const quat one( 0, 0, 0, 1 );
          cores[k]          = make_hull( vec3( 0, 0, 0 ), one, ds ).core;
          cores[nh + k]     = make_hull( vec3( 0, 0, 0 ), one, hd ).core;
          cores[2 * nh + k] = make_hull( vec3( 0, 0, 0 ), one, fs ).core;
          cores[3 * nh + k] = make_hull( vec3( 0, 0, 0 ), one, hf ).core;
          cores[4 * nh + k] = make_hull( vec3( 0, 0, 0 ), one, fw ).core;
          verts += hd->vertex_count;
        }
        fp64 t[5] = { 1e300, 1e300, 1e300, 1e300, 1e300 };
        for( int run = 0; run < 5; ++run ) {
          for( int v = 0; v < 5; ++v ) {
            const int64 start = os::ticks();
            keep_value( run_queries( cores + v * nh, qs, nq, scratch ) );
            const fp64 x = ns_since( start, fp64( nq ) );
            t[v]         = x < t[v] ? x : t[v];
          }
        }
        std::printf(
          "| %s | %u | %.0f | %.0f | %.0f | %.2f | %.0f | %.0f | %.0f | %.2f | %.2f |\n",
          names[kind], target, verts / nh, t[0], t[1], t[0] / t[1], t[4], t[2], t[3], t[4] / t[3],
          t[2] / t[4]
        );
        arena.pop( arena.pos() - mark );
      }
    }
  }
} // namespace

int main( int argc, char **argv ) {
  const bool         small = argc > 1 && std::strcmp( argv[1], "small" ) == 0;
  const int          sets  = small ? 2 : 20;
  const int          dirs  = small ? 200 : 20000;
  mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
  mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
  xor_shift::Rng32   rng( 2026 );
  vec3              *pts      = arena.push_array<vec3>( 200000 );
  vec3              *ds       = arena.push_array<vec3>( usize( dirs ) );
  uint32            *ans      = arena.push_array<uint32>( usize( dirs ) );
  const char        *names[3] = { "sphere", "prism", "cube" };
  const uint32       sizes[]  = { 32, 64, 96, 128, 160, 200, 256, 384, 512, 1024 };

  std::printf(
    "Support on random unit directions, ns per call, mean, lower is better: the library's SIMD "
    "scan\n"
    "and its climb from the start table; ratio = scan ns / climb ns, above 1 = the climb is "
    "faster;\n"
    "steps: mean moves per climb; wrong: climbs not reaching the scan's distance.\n\n"
  );
  std::printf(
    "%-7s %6s %6s | %7s %7s %6s | %5s | %5s\n", "kind", "target", "verts", "scan", "climb", "ratio",
    "steps", "wrong"
  );
  for( int shape = 0; shape < 3; ++shape ) {
    for( const uint32 target : sizes ) {
      fp64 t_scan = 0, t_climb = 0, verts = 0, steps = 0;
      int  wrong = 0;
      for( int s = 0; s < sets; ++s ) {
        const usize      mark = arena.pos();
        const uint32     n    = make_points( shape, target, rng, pts );
        const hull_data *h    = make_hull_data( pts, n, arena, scratch ).hull;
        scratch.reset();
        verts += h->vertex_count;
        uint32 starts[27];
        for( int i = 0; i < 27; ++i ) {
          const vec3 d( fp64( i / 9 - 1 ), fp64( i / 3 % 3 - 1 ), fp64( i % 3 - 1 ) );
          starts[i] = i == 13 ? 0 : geometric::helpers::hull_scan( *h, d );
        }
        for( int i = 0; i < dirs; ++i ) {
          ds[i] = random_unit( rng );
        }
        uint32       acc = 0;
        timer::Timer clock;
        for( int i = 0; i < dirs; ++i ) {
          ans[i] = geometric::helpers::hull_scan( *h, ds[i] );
        }
        t_scan += clock.tick();
        for( int i = 0; i < dirs; ++i ) {
          acc += ans[i];
        }
        clock.tick();
        for( int i = 0; i < dirs; ++i ) {
          ans[i] = geometric::helpers::hull_climb(
            *h, starts[geometric::helpers::hull_start_cell( ds[i] )], ds[i]
          );
        }
        t_climb += clock.tick();
        for( int i = 0; i < dirs; ++i ) {
          const uint32 sv = geometric::helpers::hull_scan( *h, ds[i] );
          wrong += geometric::helpers::hull_dot( *h, ans[i], ds[i] ) <
                   geometric::helpers::hull_dot( *h, sv, ds[i] );
          acc += ans[i];
          // steps: a second, counted climb (untimed)
          uint32 v = starts[geometric::helpers::hull_start_cell( ds[i] )];
          for( ;; ) {
            const uint32 next = geometric::helpers::hull_climb( *h, v, ds[i] );
            if( next == v ) {
              break;
            }
            // hull_climb runs to the end; count the moves by walking one step at a time instead
            uint32 to   = v;
            fp64   best = geometric::helpers::hull_dot( *h, v, ds[i] );
            for( uint32 k = h->vertex_first[v]; k < h->vertex_first[v + 1]; ++k ) {
              const uint32 u = h->vertex_neighbours[k];
              if( geometric::helpers::hull_dot( *h, u, ds[i] ) > best ) {
                best = geometric::helpers::hull_dot( *h, u, ds[i] );
                to   = u;
              }
            }
            v = to;
            steps += 1;
          }
        }
        if( acc == 12345 ) {
          std::printf( "!" );
        }
        arena.pop( arena.pos() - mark );
      }
      const fp64 q = fp64( sets ) * dirs;
      std::printf(
        "%-7s %6u %6.0f | %7.1f %7.1f %6.2f | %5.1f | %5d\n", names[shape], target, verts / sets,
        1e9 * t_scan / q, 1e9 * t_climb / q, t_scan / t_climb, steps / q, wrong
      );
      std::fprintf( stderr, "%s %u done\n", names[shape], target );
    }
  }
  contacts( small, arena, scratch, pts );
  return 0;
}
