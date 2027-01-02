// How much scratch memory a Quickhull build needs, and how long it takes: hulls of 100 to 100,000
// points on a sphere (every point ends up on the hull), on two rings, and in a cube (most points
// inside), built without the filter that drops inner points first.
//
// For each it prints the scratch bytes per input point (the arena's high-water mark over the
// count) and the build time in microseconds (the fastest of a few builds). Every hull's counts
// of vertices, faces and corners are checked against make_convex_hull's; a mismatch prints "!".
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

  // Not the coordinates' bits: they are relative to the centroid, whose last bit depends on the
  // order the faces are summed in, which the filter changes.
  bool same_counts( const convex_hull &a, const convex_hull &b ) {
    return a.vertex_count == b.vertex_count && a.face_count == b.face_count &&
           a.face_first[a.face_count] == b.face_first[b.face_count];
  }

  struct measured {
    double bytes_per_point;
    double us;
    bool   same;
  };

  measured measure( const std::vector<vec3> &p, const convex_hull &reference ) {
    mem::growing_arena out( 1 << 16, 1 << 16, 1ull << 33 );
    mem::growing_arena scr( 1 << 16, 1 << 16, 1ull << 33 );
    const int          builds = p.size() <= 10000 ? 7 : 3;
    double             best   = 1e30;
    const convex_hull *d      = nullptr;
    for( int r = 0; r < builds; ++r ) {
      out.reset();
      scr.reset();
      const auto t0     = std::chrono::steady_clock::now();
      const auto spread = geometric::helpers::qh_spread_of( p.data(), p.size(), true );
      const geometric::helpers::qh_limits limits;
      const auto                          built = geometric::helpers::quickhull_once(
        p.data(), p.size(), spread, limits, scr, true, hull_broad_points
      );
      d = geometric::helpers::hull_form_full( built.form, out, scr );
      const double us =
        std::chrono::duration<double, std::micro>( std::chrono::steady_clock::now() - t0 ).count();
      best = us < best ? us : best;
    }
    return measured{
      double( scr.high_water() ) / double( p.size() ), best, same_counts( *d, reference )
    };
  }
} // namespace

int main() {
  const char *kinds[3] = { "sphere", "rings", "cube" };
  std::printf(
    "Scratch bytes per input point and build time (fastest of 7, 3 at 100,000 points),\n"
  );
  std::printf( "lower is better:\n%-7s %7s %9s %9s\n", "points", "n", "bytes", "us" );
  for( int kind = 0; kind < 3; ++kind ) {
    for( int t = 0; t < count_sizes; ++t ) {
      xor_shift::Rng32         rng( 7 + kind * 10 + t );
      const std::vector<vec3>  p = make_points( kind, counts[t], rng );
      mem::growing_arena       out( 1 << 16, 1 << 16, 1ull << 33 );
      mem::growing_arena       scr( 1 << 16, 1 << 16, 1ull << 33 );
      const convex_hull_placed reference = make_convex_hull( p.data(), p.size(), out, scr );
      const measured           m         = measure( p, *reference.hull );
      std::printf(
        "%-7s %7d %8.1f%s %9.0f\n", kinds[kind], counts[t], m.bytes_per_point, m.same ? " " : "!",
        m.us
      );
    }
  }
  return 0;
}
