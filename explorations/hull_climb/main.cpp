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
} // namespace

int main( int argc, char **argv ) {
  const bool         small = argc > 1 && std::strcmp( argv[1], "small" ) == 0;
  const int          sets  = small ? 2 : 20;
  const int          dirs  = small ? 200 : 20000;
  mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
  mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
  xor_shift::Rng32   rng( 2026 );
  vec3              *pts      = arena.push_array<vec3>( 200000 );
  vec3              *ds       = arena.push_array<vec3>( std::size_t( dirs ) );
  uint32            *ans      = arena.push_array<uint32>( std::size_t( dirs ) );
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
        const std::size_t mark = arena.pos();
        const uint32      n    = make_points( shape, target, rng, pts );
        const hull_data  *h    = make_hull_data( pts, n, arena, scratch );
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
  return 0;
}
