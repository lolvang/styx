#define _USE_MATH_DEFINES
#include <cstdio>
#include <cmath>
#include <chrono>
#include <vector>
#include <algorithm>
#include STYX_H
using namespace styx; using namespace styx::geometric;
static void make( int kind, int n, vec3 *p, xor_shift::Rng32 &r ) {
  for( int i = 0; i < n; ++i ) {
    vec3 d;
    switch( kind ) {
      case 0: { do { d = vec3( r.drand( -1, 1 ), r.drand( -1, 1 ), r.drand( -1, 1 ) ); } while( len( d ) < 0.1 || len( d ) > 1 ); d = norm( d ); } break; // sphere
      case 1: { do { d = vec3( r.drand( -1, 1 ), r.drand( -1, 1 ), r.drand( -1, 1 ) ); } while( len( d ) > 1 ); } break; // ball
      case 2: { d = vec3( r.drand( -1, 1 ), r.drand( -1, 1 ), r.drand( -1, 1 ) ); int ax = i % 3; ( &d.x )[ax] = r.drand( 0, 1 ) < 0.5 ? -1 : 1; } break; // cube surface
      case 3: { fp64 t = 2 * M_PI * ( i / 2 ) / ( n / 2 ); d = vec3( cos( t ), i % 2 ? 1 : -1, sin( t ) ); } break; // prism
      case 4: { d = vec3( r.drand( -1, 1 ), r.drand( -0.05, 0.05 ), r.drand( -1, 1 ) ); } break; // slab
      case 5: { do { d = vec3( r.drand( -1, 1 ), r.drand( -1, 1 ), r.drand( -1, 1 ) ); } while( len( d ) < 0.1 || len( d ) > 1 ); d = norm( d ); d = vec3( 3 * d.x, d.y, 0.5 * d.z ); } break; // ellipsoid
      case 6: { d = vec3( r.drand( -1, 1 ), r.drand( -1, 1 ), r.drand( -1, 1 ) ); int ax = i % 3; ( &d.x )[ax] = ( r.drand( 0, 1 ) < 0.5 ? -1 : 1 ) + r.drand( -1e-3, 1e-3 ); } break; // scanned box
    }
    p[i] = d;
  }
}
int main() {
  const char *names[] = { "sphere", "ball", "cube", "prism", "slab", "ellipsoid", "scanned box" };
  const int ns[] = { 40, 100, 250, 1000, 5000 };
  mem::growing_arena a( 1 << 22, 1 << 22, 1 << 28 ), s( 1 << 22, 1 << 22, 1 << 28 );
  static vec3 pts[16][5000];
  std::printf( "kind n lean_us lean_V full_us\n" );
  for( int kind = 0; kind < 7; ++kind ) for( int n : ns ) {
    xor_shift::Rng32 r( 7 ); for( int c = 0; c < 16; ++c ) make( kind, n, pts[c], r );
    int reps = std::max( 3, 400000 / n ); std::vector<double> tl, tf; uint32 V = 0;
    for( int round = 0; round < 7; ++round ) {
      auto t0 = std::chrono::steady_clock::now();
      for( int k = 0; k < reps; ++k ) { const hull_data *h = make_hull_data( pts[k & 15], n, a, s ).hull; V += h->vertex_count; a.reset(); s.reset(); }
      auto t1 = std::chrono::steady_clock::now();
      for( int k = 0; k < reps; ++k ) { const convex_hull *h = make_convex_hull( pts[k & 15], n, a, s ).hull; V += h->vertex_count & 0; a.reset(); s.reset(); }
      auto t2 = std::chrono::steady_clock::now();
      tl.push_back( std::chrono::duration<double, std::micro>( t1 - t0 ).count() / reps ); tf.push_back( std::chrono::duration<double, std::micro>( t2 - t1 ).count() / reps );
    }
    std::sort( tl.begin(), tl.end() ); std::sort( tf.begin(), tf.end() );
    uint32 v0 = 0; for( int c = 0; c < 16; ++c ) { v0 += make_hull_data( pts[c], n, a, s ).hull->vertex_count; a.reset(); s.reset(); }
    std::printf( "%s %d %.2f %.1f %.2f\n", names[kind], n, tl[3], v0 / 16.0, tf[3] );
  }
}
