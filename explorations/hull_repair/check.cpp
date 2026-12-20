#define _USE_MATH_DEFINES
#include <cstdio>
#include <cmath>
#include <map>
#include <set>
#include <vector>
#include <algorithm>
#include STYX_H
using namespace styx;
using namespace styx::geometric;
namespace gh = styx::geometric::helpers;

static const char *names[] = { "sphere",      "ball",         "cube surface", "prism",       "slab",
                               "ellipsoid",   "scanned box",  "solid cube",   "gaussian",    "stretched",
                               "clusters",    "lattice",      "noisy lattice", "long thin",  "near dups",
                               "few planes",  "far offset",   "tiny scale",   "mixed scale", "sliver tet",
                               "cospherical", "cylinder" };
static const int kinds = 22;

static vec3 unit( xor_shift::Rng32 &r ) {
  vec3 d;
  do {
    d = vec3( r.drand( -1, 1 ), r.drand( -1, 1 ), r.drand( -1, 1 ) );
  } while( len( d ) < 0.1 || len( d ) > 1 );
  return norm( d );
}
static fp64 gauss( xor_shift::Rng32 &r ) {
  fp64 u = r.drand( 1e-12, 1 ), v = r.drand( 0, 1 );
  return sqrt( -2 * log( u ) ) * cos( 2 * M_PI * v );
}

static void make( int kind, int n, vec3 *p, xor_shift::Rng32 &r ) {
  vec3 c[5];
  for( int k = 0; k < 5; ++k ) {
    c[k] = vec3( r.drand( -1, 1 ), r.drand( -1, 1 ), r.drand( -1, 1 ) );
  }
  const int side = std::max( 2, int( cbrt( n ) + 0.5 ) );
  for( int i = 0; i < n; ++i ) {
    vec3 d;
    switch( kind ) {
      case 0: { d = unit( r ); } break;
      case 1: { do { d = vec3( r.drand( -1, 1 ), r.drand( -1, 1 ), r.drand( -1, 1 ) ); } while( len( d ) > 1 ); } break;
      case 2: { d = vec3( r.drand( -1, 1 ), r.drand( -1, 1 ), r.drand( -1, 1 ) ); ( &d.x )[i % 3] = r.drand( 0, 1 ) < 0.5 ? -1 : 1; } break;
      case 3: { fp64 t = 2 * M_PI * ( i / 2 ) / std::max( 1, n / 2 ); d = vec3( cos( t ), i % 2 ? 1 : -1, sin( t ) ); } break;
      case 4: { d = vec3( r.drand( -1, 1 ), r.drand( -0.05, 0.05 ), r.drand( -1, 1 ) ); } break;
      case 5: { d = unit( r ); d = vec3( 3 * d.x, d.y, 0.5 * d.z ); } break;
      case 6: { d = vec3( r.drand( -1, 1 ), r.drand( -1, 1 ), r.drand( -1, 1 ) ); ( &d.x )[i % 3] = ( r.drand( 0, 1 ) < 0.5 ? -1 : 1 ) + r.drand( -1e-3, 1e-3 ); } break;
      case 7: { d = vec3( r.drand( -1, 1 ), r.drand( -1, 1 ), r.drand( -1, 1 ) ); } break;
      case 8: { d = vec3( gauss( r ), gauss( r ), gauss( r ) ); } break;
      case 9: { d = vec3( 10 * gauss( r ), gauss( r ), 0.1 * gauss( r ) ); } break;
      case 10: { d = c[i % 5] + vec3( gauss( r ), gauss( r ), gauss( r ) ) * 0.01; } break;
      case 11: { d = vec3( i % side, ( i / side ) % side, ( i / ( side * side ) ) % side ); } break;
      case 12: { d = vec3( i % side, ( i / side ) % side, ( i / ( side * side ) ) % side ) + vec3( r.drand( -1, 1 ), r.drand( -1, 1 ), r.drand( -1, 1 ) ) * 1e-9; } break;
      case 13: { d = vec3( 500 * r.drand( -1, 1 ), r.drand( -1, 1 ), r.drand( -1, 1 ) ); } break;
      case 14: { d = i % 2 && i > 0 ? p[i - 1] + vec3( r.drand( -1, 1 ), r.drand( -1, 1 ), r.drand( -1, 1 ) ) * 1e-10 : unit( r ); } break;
      case 15: { const int pl = i % 4; d = vec3( r.drand( -1, 1 ), r.drand( -1, 1 ), r.drand( -1e-7, 1e-7 ) ); if( pl == 1 ) d = vec3( d.z, d.x, d.y ) + vec3( 1, 0, 0 ); if( pl == 2 ) d = vec3( d.y, d.z, d.x ) + vec3( 0, 1, 0 ); if( pl == 3 ) d = vec3( d.x, d.y, d.z ) + vec3( 0, 0, 1 ); } break;
      case 16: { d = unit( r ) + vec3( 1e6, -2e6, 3e5 ); } break;
      case 17: { d = unit( r ) * 1e-6; } break;
      case 18: { d = i % 3 == 0 ? unit( r ) * 1e3 : unit( r ) * 1e-3; } break;
      case 19: { const vec3 t[4] = { vec3( 0, 0, 0 ), vec3( 1, 0, 0 ), vec3( 0.5, 1e-4, 0 ), vec3( 0.5, 0, 1e-4 ) }; d = t[i % 4] + vec3( r.drand( 0, 1e-6 ), r.drand( 0, 1e-6 ), r.drand( 0, 1e-6 ) ) * ( i >= 4 ? 1.0 : 0.0 ); } break;
      case 20: { fp64 a = 2 * M_PI * ( i % 16 ) / 16, b = M_PI * ( i / 16 + 1 ) / ( n / 16 + 2 ); d = vec3( sin( b ) * cos( a ), sin( b ) * sin( a ), cos( b ) ); } break;
      case 21: { fp64 a = r.drand( 0, 2 * M_PI ); d = vec3( cos( a ), r.drand( -2, 2 ), sin( a ) ); } break;
    }
    p[i] = d;
  }
}

static vec3 V( const hull_data &h, uint32 v ) { return vec3( h.x[v], h.y[v], h.z[v] ); }

struct result {
  int  hulls = 0, solids = 0, empty = 0;
  int  links = 0, order = 0, euler = 0, bent = 0, above = 0, deg = 0, climb = 0, support = 0;
  long climbs = 0;
};

int main( int argc, char **argv ) {
  const bool small = argc > 1;
  mem::growing_arena a( 1 << 22, 1 << 22, 1 << 30 );
  static vec3 p[6000];
  static uint32 ids[16384];
  const int sizes[] = { 4, 5, 6, 8, 12, 20, 40, 100, 300, 1000, 3000 };
  result all;
  for( int kind = 0; kind < kinds; ++kind ) {
    result r;
    for( int n : sizes ) {
      for( int seed = 1; seed <= ( small ? 3 : 12 ); ++seed ) {
        xor_shift::Rng32 rng( seed * 7919 + n * 31 + kind );
        make( kind, n, p, rng );
        if( seed % 2 == 0 ) {
          const quat q = norm( quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) ) );
          for( int i = 0; i < n; ++i ) {
            p[i] = rotate( p[i], q );
          }
        }
        const hull_data_placed hb = make_hull_data( p, n, a, a );
        const hull_data       *h  = hb.hull;
        ++r.hulls;
        if( h == nullptr || h->dimension != 3 ) {
          a.reset();
          continue;
        }
        ++r.solids;
        if( h->vertex_count < 4 || h->face_count < 4 ) {
          if( r.empty++ < 3 ) {
            std::printf( "  EMPTY %s n %d seed %d: V %u F %u\n", names[kind], n, seed, h->vertex_count, h->face_count );
          }
          a.reset();
          continue;
        }
        fp64 size = 0;
        for( uint32 v = 0; v < h->vertex_count; ++v ) {
          size = fmax( size, len( V( *h, v ) ) );
        }
        const fp64 tol = 1e-12 * fmax( size, len( hb.centroid ) );
        // faces: directed edges, each once, each with its twin
        std::map<std::pair<uint32, uint32>, uint32> left; // directed edge -> face
        bool links = true, bent = false, above = false; fp64 worst = 0; uint32 worst_c = 0;
        for( uint32 f = 0; f < h->face_count && links; ++f ) {
          const uint32 c = gh::hull_face( *h, f, ids );
          if( c < 3 || c > h->vertex_count ) {
            links = false;
            break;
          }
          fp64 hi = -1e300, lo = 1e300;
          for( uint32 k = 0; k < c; ++k ) {
            links = links && left.emplace( std::make_pair( ids[k], ids[( k + 1 ) % c] ), f ).second;
            const fp64 t = dot( h->normals[f], V( *h, ids[k] ) );
            hi = fmax( hi, t );
            lo = fmin( lo, t );
          }
          if( hi - lo > worst ) { worst = hi - lo; worst_c = c; } bent = bent || hi - lo > tol;
          for( uint32 v = 0; v < h->vertex_count; ++v ) {
            above = above || dot( h->normals[f], V( *h, v ) ) - hi > tol;
          }
        }
        for( auto &e : left ) {
          links = links && left.count( { e.first.second, e.first.first } ) == 1;
        }
        // the neighbour lists: the same edges, in turn round each vertex
        bool order = links;
        int  deg   = 0;
        long edges = 0;
        for( uint32 v = 0; v < h->vertex_count && order; ++v ) {
          const uint32 b = h->vertex_first[v], e = h->vertex_first[v + 1], k = e - b;
          deg += k < 3 ? 1 : 0;
          edges += k;
          std::set<uint32> from_faces, from_list;
          for( auto it = left.lower_bound( { v, 0 } ); it != left.end() && it->first.first == v; ++it ) {
            from_faces.insert( it->first.second );
          }
          for( uint32 i = b; i < e; ++i ) {
            from_list.insert( h->vertex_neighbours[i] );
          }
          order = from_faces == from_list && from_list.size() == k;
          // in turn: the face left of v->w[i] holds w[i+1] (one way round) for every i, or the
          // face left of w[i]->v holds w[i+1] (the other way)
          bool one = true, other = true;
          for( uint32 i = 0; i < k && order; ++i ) {
            const uint32 w = h->vertex_neighbours[b + i], x = h->vertex_neighbours[b + ( i + 1 ) % k];
            const uint32 f1 = left.count( { v, w } ) ? left[{ v, w }] : ~0u;
            const uint32 f2 = left.count( { x, v } ) ? left[{ x, v }] : ~0u;
            const uint32 g1 = left.count( { w, v } ) ? left[{ w, v }] : ~0u;
            const uint32 g2 = left.count( { v, x } ) ? left[{ v, x }] : ~0u;
            one   = one && f1 == f2;
            other = other && g1 == g2;
          }
          order = order && ( one || other );
        }
        const bool euler =
          links && int( h->vertex_count ) - int( edges / 2 ) + int( h->face_count ) == 2;
        // the climb from every start (up to 64) against the scan, and the shape's support
        std::vector<vec3> dirs;
        xor_shift::Rng32 r2( 17 + seed );
        for( int q = 0; q < ( small ? 60 : 300 ); ++q ) {
          dirs.push_back( vec3( r2.drand( -1, 1 ), r2.drand( -1, 1 ), r2.drand( -1, 1 ) ) );
        }
        for( int x = -1; x <= 1; ++x ) {
          for( int y = -1; y <= 1; ++y ) {
            for( int z = -1; z <= 1; ++z ) {
              if( x || y || z ) {
                dirs.push_back( vec3( x, y, z ) );
              }
            }
          }
        }
        for( uint32 f = 0; f < h->face_count && f < 64; ++f ) {
          dirs.push_back( h->normals[f] ); // a whole face ties
        }
        for( auto it = left.begin(); it != left.end() && dirs.size() < 600; ++it ) {
          const uint32 g = left.count( { it->first.second, it->first.first } ) ? left[{ it->first.second, it->first.first }] : it->second;
          dirs.push_back( h->normals[it->second] + h->normals[g] ); // an edge ties
        }
        const uint32 starts = std::min<uint32>( h->vertex_count, small ? 16 : 64 );
        bool         climb  = true, sup = true;
        shape        s      = make_hull( hb.centroid, quat::identity(), h );
        for( const vec3 &d : dirs ) {
          const uint32 best = gh::hull_scan( *h, d );
          const fp64   top  = dot( V( *h, best ), d );
          const fp64   slack = tol * len( d ) * 4;
          for( uint32 i = 0; i < starts; ++i ) {
            const uint32 st = uint32( ( uint64( i ) * h->vertex_count ) / starts );
            const uint32 v  = gh::hull_climb( *h, st, d );
            ++r.climbs;
            climb = climb && top - dot( V( *h, v ), d ) <= slack;
          }
          sup = sup && top + dot( hb.centroid, d ) - dot( support( s, d ), d ) <= slack;
        }
        r.links += !links;
        r.order += !order;
        r.euler += !euler;
        r.bent += bent;
        r.above += above;
        r.deg += deg > 0;
        r.climb += !climb;
        r.support += !sup;
        if( !( links && order && euler && !above && climb && sup ) || ( bent && r.bent <= 3 ) ) {
          std::printf( "  BAD %s n %d seed %d: V %u F %u ok: links %d order %d euler %d climb %d support %d; bend %.2e on a %u-gon (= %.1f x 1e-12 size), above %d\n", names[kind], n, seed, h->vertex_count, h->face_count, links, order, euler, climb, sup, worst, worst_c, worst / tol, above );
        }
        a.reset();
      }
    }
    std::printf( "%-13s %4d hulls (%4d solid, %d empty): broken links %d, neighbours out of turn %d, euler %d, bent faces %d, vertex above a face %d, under 3 neighbours %d, climb misses %d, support misses %d (%ld climbs)\n", names[kind], r.hulls, r.solids, r.empty, r.links, r.order, r.euler, r.bent, r.above, r.deg, r.climb, r.support, r.climbs );
    all.empty += r.empty; all.hulls += r.hulls; all.solids += r.solids; all.links += r.links; all.order += r.order; all.euler += r.euler; all.bent += r.bent; all.above += r.above; all.deg += r.deg; all.climb += r.climb; all.support += r.support; all.climbs += r.climbs;
  }
  std::printf( "ALL %d hulls (%d solid, %d empty): links %d, order %d, euler %d, bent %d, above %d, deg<3 %d, climb %d, support %d, %ld climbs\n", all.hulls, all.solids, all.empty, all.links, all.order, all.euler, all.bent, all.above, all.deg, all.climb, all.support, all.climbs );
}
