// How much of Quickhull's scratch memory is block overhead, and what the block size costs in
// time: the same hulls built with the face mesh's lists in blocks from 16 KB down to one element
// each. Each size is its own instantiation of helpers::quickhull_sized<Large, Small>, so the
// sizes are compile-time constants as in the library's own build (4 KB / 1 KB). Smaller blocks
// round less memory up to a whole block, so the high-water mark falls towards what the build
// really holds at once; at one element per block only the directories (8 bytes per element,
// plus the copies left behind when a directory doubles) and the plain arrays remain.
//
// Large is the block size of the points, faces, processing queue and polygons; Small that of the
// search's lists (visible faces, horizon, stack, free slots, the cone being added).
//
// For each point set and count it prints two tables: scratch bytes per input point (the
// arena's high-water mark over the count) and the build time in microseconds (the fastest of a
// few builds). Every hull is checked against make_convex_hull's; a mismatch prints "!".
// Rerun it after changing Quickhull to compare against the results in the README.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;

namespace {
  using build_fn = geometric::helpers::qh_result ( * )(
    const vec3 *, usize, const geometric::helpers::qh_spread &, geometric::helpers::qh_target,
    mem::arena_ref, bool, usize
  );

  struct block_case {
    const char *name;
    build_fn    build;
  };

  const block_case cases[] = {
    { "16K/16K", &geometric::helpers::quickhull_sized<16384, 16384, geometric::helpers::fm_flat> },
    { "4K/1K",
      &geometric::helpers::quickhull_sized<4096, 1024, geometric::helpers::fm_flat> }, // the
                                                                                       // library's
    { "1K/256", &geometric::helpers::quickhull_sized<1024, 256, geometric::helpers::fm_flat> },
    { "256/64", &geometric::helpers::quickhull_sized<256, 64, geometric::helpers::fm_flat> },
    { "64/16", &geometric::helpers::quickhull_sized<64, 16, geometric::helpers::fm_flat> },
    { "1 elem", &geometric::helpers::quickhull_sized<1, 1, geometric::helpers::fm_flat> },
  };
  const int case_count = int( sizeof( cases ) / sizeof( cases[0] ) );

  const int count_sizes         = 4;
  const int counts[count_sizes] = { 100, 1000, 10000, 100000 };

  std::vector<vec3> make_points( int kind, int n, xor_shift::Rng32 &rng ) {
    std::vector<vec3> p( n );
    for( int i = 0; i < n; ++i ) {
      if( kind == 0 ) { // on a sphere: every point ends up on the hull
        vec3 v;
        do {
          v = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        } while( len( v ) > 1 || len( v ) < 0.1 );
        p[i] = v / len( v );
      } else if( kind == 1 ) { // two rings
        fp64 a = rng.drand( 0, 6.283185307179586 );
        p[i]   = vec3( cos( a ), i % 2 ? 1 : -1, sin( a ) );
      } else { // in a cube: most points inside
        p[i] = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
      }
    }
    return p;
  }

  uint64 hash_hull( const convex_hull *d ) {
    uint64 h   = 1469598103934665603ull;
    auto   mix = [&]( const void *p, usize k ) {
      const unsigned char *b = static_cast<const unsigned char *>( p );
      for( usize j = 0; j < k; ++j ) {
        h = ( h ^ b[j] ) * 1099511628211ull;
      }
    };
    mix( &d->vertex_count, sizeof d->vertex_count );
    mix( &d->face_count, sizeof d->face_count );
    mix( d->x, 8 * d->vertex_count );
    mix( d->y, 8 * d->vertex_count );
    mix( d->z, 8 * d->vertex_count );
    mix( d->face_vertices, 4 * d->face_first[d->face_count] );
    return h;
  }

  struct measured {
    double bytes_per_point;
    double us;
    bool   same;
  };

  measured measure( const block_case &c, const std::vector<vec3> &p, uint64 reference ) {
    mem::growing_arena out( 1 << 16, 1 << 16, 1ull << 33 );
    mem::growing_arena scr( 1 << 16, 1 << 16, 1ull << 33 );
    const int          builds = p.size() <= 10000 ? 7 : 3;
    double             best   = 1e30;
    const convex_hull *d      = nullptr;
    for( int r = 0; r < builds; ++r ) {
      out.reset();
      scr.reset();
      const auto t0 = std::chrono::steady_clock::now();
      d             = c.build(
                         p.data(), p.size(), geometric::helpers::qh_spread_of( p.data(), p.size(), true ),
                         geometric::helpers::qh_target{ out, true }, scr, true, geometric::hull_broad_points
      )
                        .full;
      const double us =
        std::chrono::duration<double, std::micro>( std::chrono::steady_clock::now() - t0 ).count();
      best = us < best ? us : best;
    }
    return measured{
      double( scr.high_water() ) / double( p.size() ), best, hash_hull( d ) == reference
    };
  }

  void header( const char *title ) {
    std::printf( "%s\n%-7s %7s", title, "points", "n" );
    for( int c = 0; c < case_count; ++c ) {
      std::printf( " %9s", cases[c].name );
    }
    std::printf( "\n" );
  }
} // namespace

int main() {
  std::printf(
    "fm_face %zu bytes, vec3 %zu, fm_born %zu; Large/Small block bytes per column.\n\n",
    sizeof( geometric::helpers::fm_face ), sizeof( vec3 ), sizeof( geometric::helpers::fm_born )
  );
  const char *kinds[3] = { "sphere", "rings", "cube" };
  measured    results[3][count_sizes][case_count];
  for( int kind = 0; kind < 3; ++kind ) {
    for( int t = 0; t < count_sizes; ++t ) {
      xor_shift::Rng32        rng( 7 + kind * 10 + t );
      const std::vector<vec3> p = make_points( kind, counts[t], rng );
      mem::growing_arena      out( 1 << 16, 1 << 16, 1ull << 33 );
      mem::growing_arena      scr( 1 << 16, 1 << 16, 1ull << 33 );
      const uint64 reference = hash_hull( make_convex_hull( p.data(), p.size(), out, scr ).hull );
      for( int c = 0; c < case_count; ++c ) {
        results[kind][t][c] = measure( cases[c], p, reference );
      }
    }
  }

  header( "Scratch bytes per input point, lower is better:" );
  for( int kind = 0; kind < 3; ++kind ) {
    for( int t = 0; t < count_sizes; ++t ) {
      std::printf( "%-7s %7d", kinds[kind], counts[t] );
      for( int c = 0; c < case_count; ++c ) {
        const measured &m = results[kind][t][c];
        std::printf( " %8.1f%s", m.bytes_per_point, m.same ? " " : "!" );
      }
      std::printf( "\n" );
    }
  }
  std::printf( "\n" );
  header( "Build time in us, fastest of 7 (3 at 100,000 points), lower is better:" );
  for( int kind = 0; kind < 3; ++kind ) {
    for( int t = 0; t < count_sizes; ++t ) {
      std::printf( "%-7s %7d", kinds[kind], counts[t] );
      for( int c = 0; c < case_count; ++c ) {
        std::printf( " %9.0f", results[kind][t][c].us );
      }
      std::printf( "\n" );
    }
  }
  return 0;
}
