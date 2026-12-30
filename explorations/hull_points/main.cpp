// A hull kept as its points only (collision plan step 9, decision 0.12): no Quickhull, no faces,
// the support function scanning the input points. Against today's make_hull_data it measures
// what creation costs, how many points the support scan then goes through, what a support call
// and a contact() query cost, and that the answers stay the same.
//
// Three hulls of each point set:
//
//   quickhull  make_hull_data: the hull's vertices, faces and exact centre
//   all        every input point, copied into the padded x, y, z arrays
//   filtered   the input points less those strictly inside the polytope the support points
//              over a small direction table make (an Akl-Toussaint filter in 3D)
//
// The filter: the support points over the table's directions (14 or 26), the plain average of
// them as a centre c (a convex combination of points, so inside the hull), and for each
// triangle a, b, d of the table's triangulation the tetrahedron c, a, b, d. A point strictly
// inside one of those tetrahedra is strictly inside the hull of four of the points, so it is
// never a vertex and never a support point; dropping it changes no support answer, however the
// triangulated support points fold. Every hull is centred on the quickhull hull's exact centre,
// so the three describe the same shape and the queries can be compared.
//
// Run with "small" for a quick smoke run.
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;

namespace {
  // The library's scan, named: since decision 0.13, hull_support climbs on hulls with a start
  // table, and this exploration measures the scan.
  vec3 scan_point( const hull_data &h, const vec3 &d ) {
    const uint32 v = geometric::helpers::hull_scan( h, d );
    return vec3( h.x[v], h.y[v], h.z[v] );
  }

  struct tri {
    uint32 a, b, c;
  };

  vec3 unit( const vec3 &v ) { return v / len( v ); }

  // The direction table's first levels: 6 axes (octahedron), + 8 face centres (14), + 12 edge
  // midpoints (26), with each level's triangulation of the sphere, counter-clockwise from outside.
  struct table {
    std::vector<vec3> dirs;
    std::vector<tri>  tris14, tris26;
  };

  table make_table() {
    table            t;
    const vec3       axes[6] = { vec3( 1, 0, 0 ),  vec3( -1, 0, 0 ), vec3( 0, 1, 0 ),
                                 vec3( 0, -1, 0 ), vec3( 0, 0, 1 ),  vec3( 0, 0, -1 ) };
    std::vector<tri> oct;
    for( const vec3 &a : axes ) {
      t.dirs.push_back( a );
    }
    for( uint32 sx = 0; sx < 2; ++sx ) {
      for( uint32 sy = 0; sy < 2; ++sy ) {
        for( uint32 sz = 0; sz < 2; ++sz ) {
          tri x = { sx, 2 + sy, 4 + sz };
          if( dot( t.dirs[x.a], cross( t.dirs[x.b], t.dirs[x.c] ) ) < 0 ) {
            const uint32 b = x.b;
            x.b            = x.c;
            x.c            = b;
          }
          oct.push_back( x );
        }
      }
    }
    for( uint32 f = 0; f < 8; ++f ) {
      const tri   &x = oct[f];
      const uint32 c = uint32( t.dirs.size() );
      t.dirs.push_back( unit( t.dirs[x.a] + t.dirs[x.b] + t.dirs[x.c] ) );
      t.tris14.push_back( { x.a, x.b, c } );
      t.tris14.push_back( { x.b, x.c, c } );
      t.tris14.push_back( { x.c, x.a, c } );
    }
    auto mid = [&]( uint32 p, uint32 q ) {
      const vec3 m = unit( t.dirs[p] + t.dirs[q] );
      for( uint32 k = 14; k < t.dirs.size(); ++k ) {
        if( len( t.dirs[k] - m ) < 1e-12 ) {
          return k;
        }
      }
      t.dirs.push_back( m );
      return uint32( t.dirs.size() - 1 );
    };
    for( uint32 f = 0; f < 8; ++f ) {
      const tri   &x  = oct[f];
      const uint32 c  = 6 + f;
      const uint32 ab = mid( x.a, x.b ), bc = mid( x.b, x.c ), ca = mid( x.c, x.a );
      t.tris26.push_back( { x.a, ab, c } );
      t.tris26.push_back( { ab, x.b, c } );
      t.tris26.push_back( { x.b, bc, c } );
      t.tris26.push_back( { bc, x.c, c } );
      t.tris26.push_back( { x.c, ca, c } );
      t.tris26.push_back( { ca, x.a, c } );
    }
    return t;
  }

  // A points-only hull: the padded x, y, z arrays and a hull_data with no faces.
  struct points_hull {
    std::vector<fp64> x, y, z;
    hull_data         data;
  };

  void fill( points_hull &h, const vec3 *pts, uint32 n, const vec3 &centre ) {
    const uint32 padded = ( n + 3 ) & ~3u;
    h.x.resize( padded );
    h.y.resize( padded );
    h.z.resize( padded );
    for( uint32 i = 0; i < padded; ++i ) {
      const vec3 p = pts[i < n ? i : 0] - centre;
      h.x[i]       = p.x;
      h.y[i]       = p.y;
      h.z[i]       = p.z;
    }
    h.data              = hull_data{};
    h.data.x            = h.x.data();
    h.data.y            = h.y.data();
    h.data.z            = h.z.data();
    h.data.vertex_count = n;
    h.data.padded_count = padded;
    h.data.dimension    = 3;
  }

  uint32 support_index( const vec3 *pts, uint32 n, const vec3 &d ) {
    uint32 best = 0;
    fp64   most = dot( pts[0], d );
    for( uint32 i = 1; i < n; ++i ) {
      const fp64 v = dot( pts[i], d );
      if( v > most ) {
        most = v;
        best = i;
      }
    }
    return best;
  }

  struct plane {
    vec3 n;
    fp64 o; // inside: dot( n, p ) < o
  };

  // The points not strictly inside any tetrahedron of the centre and a triangle of support
  // points, into out; returns how many.
  uint32 filter(
    const table &t, const std::vector<tri> &tris, uint32 dir_count, const vec3 *pts, uint32 n,
    vec3 *out
  ) {
    static vec3  sp[32];
    static plane planes[64][4];
    vec3         c( 0, 0, 0 );
    fp64         size = 0;
    for( uint32 k = 0; k < dir_count; ++k ) {
      sp[k] = pts[support_index( pts, n, t.dirs[k] )];
      c += sp[k];
    }
    c /= fp64( dir_count );
    for( uint32 k = 0; k < dir_count; ++k ) {
      size = fmax( size, len( sp[k] - c ) );
    }
    const fp64 eps   = 1e-9 * size;
    uint32     count = 0;
    for( const tri &x : tris ) {
      const vec3 v[4] = { c, sp[x.a], sp[x.b], sp[x.c] };
      const fp64 vol  = dot( v[1] - v[0], cross( v[2] - v[0], v[3] - v[0] ) );
      if( fabs( vol ) <= 1e-9 * size * size * size ) {
        continue; // flat: holds no point strictly inside
      }
      for( int f = 0; f < 4; ++f ) {
        const vec3 &p = v[( f + 1 ) % 4], &q = v[( f + 2 ) % 4], &r = v[( f + 3 ) % 4];
        vec3        nn = unit( cross( q - p, r - p ) );
        fp64        o  = dot( nn, p );
        if( dot( nn, v[f] ) > o ) { // face the opposite vertex away
          nn = -nn;
          o  = -o;
        }
        planes[count][f] = { nn, o - eps };
      }
      ++count;
    }
    uint32 kept = 0;
    for( uint32 i = 0; i < n; ++i ) {
      bool inside = false;
      for( uint32 k = 0; k < count && !inside; ++k ) {
        inside = dot( planes[k][0].n, pts[i] ) < planes[k][0].o &&
                 dot( planes[k][1].n, pts[i] ) < planes[k][1].o &&
                 dot( planes[k][2].n, pts[i] ) < planes[k][2].o &&
                 dot( planes[k][3].n, pts[i] ) < planes[k][3].o;
      }
      if( !inside ) {
        out[kept++] = pts[i];
      }
    }
    return kept;
  }

  vec3 rnd( xor_shift::Rng32 &rng, fp64 r ) {
    return vec3( rng.drand( -r, r ), rng.drand( -r, r ), rng.drand( -r, r ) );
  }

  vec3 in_ball( xor_shift::Rng32 &rng ) {
    for( ;; ) {
      const vec3 p = rnd( rng, 1 );
      if( dot( p, p ) <= 1 ) {
        return p;
      }
    }
  }

  quat random_rotation( xor_shift::Rng32 &rng ) {
    for( ;; ) {
      const quat q(
        rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 )
      );
      const fp64 l = dot( q, q );
      if( l <= 1 && l > 1e-6 ) {
        return norm( q );
      }
    }
  }

  struct kind {
    const char *name;
    uint32      n;
    int         shape; // 0 cube, 1 ball, 2 sphere, 3 box with a cluster inside
  };

  const kind kinds[] = {
    { "cube 12", 12, 0 },     { "ball 50", 50, 1 },   { "ball 1000", 1000, 1 },
    { "sphere 200", 200, 2 }, { "cube 200", 200, 0 }, { "box + 500 inside", 508, 3 },
  };

  void make_points( const kind &k, xor_shift::Rng32 &rng, vec3 *out ) {
    for( uint32 i = 0; i < k.n; ++i ) {
      switch( k.shape ) {
        case 0: {
          out[i] = rnd( rng, 1 );
        } break;
        case 1: {
          out[i] = in_ball( rng );
        } break;
        case 2: {
          out[i] = unit( in_ball( rng ) + vec3( 1e-9, 0, 0 ) );
        } break;
        case 3: {
          out[i] = i < 8 ? vec3( i & 1 ? 1 : -1, i & 2 ? 0.5 : -0.5, i & 4 ? 0.3 : -0.3 ) :
                           rnd( rng, 0.25 );
        } break;
      }
    }
  }
} // namespace

int main( int argc, char **argv ) {
  const bool         small = argc > 1 && std::strcmp( argv[1], "small" ) == 0;
  const int          sets  = small ? 4 : 200;  // point sets per kind
  const int          dirs  = small ? 16 : 512; // support directions per set
  const int          pairs = small ? 4 : 200;  // contact() queries per set
  const table        t     = make_table();
  mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 );
  mem::growing_arena scratch( 1 << 20, 1 << 20, 1 << 28 );
  xor_shift::Rng32   rng( 2026 );
  static vec3        pts[1024], kept[1024];
  std::vector<vec3>  ds( dirs );
  for( vec3 &d : ds ) {
    d = unit( in_ball( rng ) + vec3( 1e-9, 0, 0 ) );
  }

  std::printf(
    "Point counts: n input points, v the quickhull hull's vertices, f14 and f26 the points\n"
    "left by the filter over 14 and 26 directions; mean over %d sets per kind.\n"
    "Creation: ns per hull, the mean over the sets; lower is better. 'all' is only the copy.\n\n",
    sets
  );
  std::printf(
    "%-17s | %5s %6s %6s %6s | %9s %6s %8s %8s\n", "kind", "n", "v", "f14", "f26", "quickhull",
    "all", "filt 14", "filt 26"
  );
  struct row {
    fp64 sup[4], con[4];
    int  wrong[4];
    fp64 worst_dist[4];
  };
  std::vector<row> rows;
  for( const kind &k : kinds ) {
    fp64 sum_v = 0, sum_f14 = 0, sum_f26 = 0;
    fp64 t_qh = 0, t_all = 0, t_f14 = 0, t_f26 = 0;
    row  r = {};
    for( int s = 0; s < sets; ++s ) {
      make_points( k, rng, pts );
      timer::Timer           clock;
      const usize            mark = arena.pos();
      const hull_data_placed qb   = make_hull_data( pts, k.n, arena, scratch );
      const hull_data *const qh   = qb.hull;
      t_qh += clock.tick();
      scratch.reset();
      const vec3  centre = qb.centroid;
      points_hull all, f14, f26;
      clock.tick();
      fill( all, pts, k.n, centre );
      t_all += clock.tick();
      const uint32 n14 = filter( t, t.tris14, 14, pts, k.n, kept );
      fill( f14, kept, n14, centre );
      t_f14 += clock.tick();
      const uint32 n26 = filter( t, t.tris26, 26, pts, k.n, kept );
      fill( f26, kept, n26, centre );
      t_f26 += clock.tick();
      sum_v += qh->vertex_count;
      sum_f14 += n14;
      sum_f26 += n26;

      // Support: the same furthest distance in every direction, and the cost per call.
      const hull_data *hs[4] = { qh, &all.data, &f14.data, &f26.data };
      for( int h = 0; h < 4; ++h ) {
        fp64 acc = 0;
        clock.tick();
        for( int rep = 0; rep < 4; ++rep ) {
          for( const vec3 &d : ds ) {
            acc += scan_point( *hs[h], d ).x;
          }
        }
        r.sup[h] += clock.tick() / ( 4 * dirs );
        for( const vec3 &d : ds ) {
          const fp64 a = dot( scan_point( *hs[0], d ), d );
          const fp64 b = dot( scan_point( *hs[h], d ), d );
          r.wrong[h] += a != b;
        }
        if( acc == 12345 ) {
          std::printf( "!" );
        }
      }

      // contact() between two copies placed at random near touching, against quickhull's.
      std::vector<shape> as( pairs ), bs( pairs );
      for( int p = 0; p < pairs; ++p ) {
        const vec3 off = unit( in_ball( rng ) + vec3( 1e-9, 0, 0 ) ) * rng.drand( 1.0, 2.4 );
        as[p]          = make_hull( vec3( 0, 0, 0 ), random_rotation( rng ), qh );
        bs[p]          = make_hull( off, random_rotation( rng ), qh );
      }
      std::vector<fp64> ref( pairs );
      for( int h = 0; h < 4; ++h ) {
        fp64 acc = 0;
        clock.tick();
        for( int p = 0; p < pairs; ++p ) {
          const shape       a = make_hull( as[p].position, as[p].rotation, hs[h] );
          const shape       b = make_hull( bs[p].position, bs[p].rotation, hs[h] );
          const contact_res c = convex_contact( a, b, scratch );
          scratch.reset();
          if( h == 0 ) {
            ref[p] = c.distance;
          } else {
            r.worst_dist[h] = fmax( r.worst_dist[h], fabs( c.distance - ref[p] ) );
          }
          acc += c.distance;
        }
        r.con[h] += clock.tick() / pairs;
        if( acc == 12345 ) {
          std::printf( "!" );
        }
      }
      arena.pop( arena.pos() - mark );
    }
    std::fprintf( stderr, "%s done\n", k.name );
    std::printf(
      "%-17s | %5u %6.1f %6.1f %6.1f | %9.0f %6.0f %8.0f %8.0f\n", k.name, k.n, sum_v / sets,
      sum_f14 / sets, sum_f26 / sets, 1e9 * t_qh / sets, 1e9 * t_all / sets, 1e9 * t_f14 / sets,
      1e9 * t_f26 / sets
    );
    rows.push_back( r );
  }

  std::printf(
    "\nSupport: ns per call, mean over %d directions x %d sets; lower is better. Wrong: calls\n"
    "whose furthest distance differs from quickhull's (should be 0).\n"
    "contact(): ns per query on pairs placed near touching, mean; worst |distance - "
    "quickhull's|.\n\n",
    dirs, sets
  );
  std::printf(
    "%-17s | %9s %6s %7s %7s | %5s | %9s %6s %7s %7s | %8s\n", "kind", "quickhull", "all",
    "filt 14", "filt 26", "wrong", "quickhull", "all", "filt 14", "filt 26", "worst"
  );
  for( usize i = 0; i < rows.size(); ++i ) {
    const row &r = rows[i];
    std::printf(
      "%-17s | %9.1f %6.1f %7.1f %7.1f | %5d | %9.0f %6.0f %7.0f %7.0f | %8.1e\n", kinds[i].name,
      1e9 * r.sup[0] / sets, 1e9 * r.sup[1] / sets, 1e9 * r.sup[2] / sets, 1e9 * r.sup[3] / sets,
      r.wrong[1] + r.wrong[2] + r.wrong[3], 1e9 * r.con[0] / sets, 1e9 * r.con[1] / sets,
      1e9 * r.con[2] / sets, 1e9 * r.con[3] / sets,
      fmax( r.worst_dist[1], fmax( r.worst_dist[2], r.worst_dist[3] ) )
    );
  }
  return 0;
}
