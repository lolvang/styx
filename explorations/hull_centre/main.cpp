// The centre of mass of a hull without building it (collision plan step 9, decision 0.12): the
// average of the point set's support points over a fixed table of evenly spread directions,
// against the exact centre Quickhull's make_hull_data computes from the hull's volume.
//
// The table comes in levels, each an even set on its own and symmetric under negation, so a
// caller can stop after any level: the 6 axes, the 8 octahedron face centres, the 12 edge
// midpoints (together the 26 directions of a 3 x 3 x 3 grid), then levels that add the midpoint
// of every edge of the previous level's triangulation of the sphere and split each triangle in
// four. The plain average gives every direction the same weight; the weighted one gives each
// direction a third of the spherical area of the triangles round it in that level's
// triangulation, so unevenly spaced directions don't pull it.
//
// The average of the support points over all directions is the Steiner point (the vertices
// weighted by their exterior angles), not the centroid; the tables say how far apart they are,
// relative to the hull's size (the furthest vertex from the exact centre). Interior points are
// never support points, so the estimate needs only the points, not the hull.
//
// The cost table compares the estimate's support scans with building the hull.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;

namespace {
  struct tri {
    uint32 a, b, c;
  };

  // The direction table, level by level: dirs[0 .. ends[k]) are the first k + 1 levels, and
  // tris[k] is level k's triangulation of the sphere.
  struct table {
    std::vector<vec3>              dirs;
    std::vector<uint32>            ends;
    std::vector<std::vector<tri>>  tris;
    std::vector<std::vector<fp64>> weights; // weights[k][i] for the directions of levels 0 .. k
  };

  vec3 unit( const vec3 &v ) { return v / len( v ); }

  // The area of the spherical triangle a, b, c (unit vectors), by Van Oosterom and Strackee.
  fp64 sphere_area( const vec3 &a, const vec3 &b, const vec3 &c ) {
    const fp64 num = fabs( dot( a, cross( b, c ) ) );
    const fp64 den = 1 + dot( a, b ) + dot( b, c ) + dot( c, a );
    return 2 * std::atan2( num, den );
  }

  void add_weights( table &t ) {
    const std::vector<tri> &ts = t.tris.back();
    std::vector<fp64>       w( t.dirs.size(), 0.0 );
    for( const tri &x : ts ) {
      const fp64 a = sphere_area( t.dirs[x.a], t.dirs[x.b], t.dirs[x.c] ) / 3;
      w[x.a] += a;
      w[x.b] += a;
      w[x.c] += a;
    }
    t.weights.push_back( w );
  }

  table make_table( int levels ) {
    table t;
    // Level 0: the axes, with the octahedron.
    const vec3 axes[6] = { vec3( 1, 0, 0 ),  vec3( -1, 0, 0 ), vec3( 0, 1, 0 ),
                           vec3( 0, -1, 0 ), vec3( 0, 0, 1 ),  vec3( 0, 0, -1 ) };
    for( const vec3 &a : axes ) {
      t.dirs.push_back( a );
    }
    std::vector<tri> oct;
    for( uint32 sx = 0; sx < 2; ++sx ) {
      for( uint32 sy = 0; sy < 2; ++sy ) {
        for( uint32 sz = 0; sz < 2; ++sz ) {
          tri x = { sx, 2 + sy, 4 + sz };
          if( dot( t.dirs[x.a], cross( t.dirs[x.b], t.dirs[x.c] ) ) < 0 ) {
            const uint32 b = x.b;
            x.b            = x.c;
            x.c            = b;
          }
          oct.push_back( x ); // counter-clockwise seen from outside
        }
      }
    }
    t.ends.push_back( 6 );
    t.tris.push_back( oct );
    add_weights( t );
    // Level 1: the face centres, each face split in three.
    std::vector<tri> three;
    for( const tri &x : oct ) {
      const uint32 c = uint32( t.dirs.size() );
      t.dirs.push_back( unit( t.dirs[x.a] + t.dirs[x.b] + t.dirs[x.c] ) );
      three.push_back( { x.a, x.b, c } );
      three.push_back( { x.b, x.c, c } );
      three.push_back( { x.c, x.a, c } );
    }
    t.ends.push_back( uint32( t.dirs.size() ) );
    t.tris.push_back( three );
    add_weights( t );
    // Level 2: the edge midpoints of the octahedron; each octant in six.
    std::vector<tri> six;
    auto             mid_index = [&]( uint32 p, uint32 q ) {
      const vec3 m = unit( t.dirs[p] + t.dirs[q] );
      for( uint32 k = 0; k < t.dirs.size(); ++k ) {
        if( len( t.dirs[k] - m ) < 1e-12 ) {
          return k;
        }
      }
      t.dirs.push_back( m );
      return uint32( t.dirs.size() - 1 );
    };
    for( uint32 f = 0; f < oct.size(); ++f ) {
      const tri   &x  = oct[f];
      const uint32 c  = 6 + f;
      const uint32 ab = mid_index( x.a, x.b ), bc = mid_index( x.b, x.c ),
                   ca = mid_index( x.c, x.a );
      six.push_back( { x.a, ab, c } );
      six.push_back( { ab, x.b, c } );
      six.push_back( { x.b, bc, c } );
      six.push_back( { bc, x.c, c } );
      six.push_back( { x.c, ca, c } );
      six.push_back( { ca, x.a, c } );
    }
    t.ends.push_back( uint32( t.dirs.size() ) );
    t.tris.push_back( six );
    add_weights( t );
    // Further levels: every edge's midpoint, each triangle in four.
    for( int level = 3; level < levels; ++level ) {
      const std::vector<tri> prev = t.tris.back();
      std::vector<tri>       next;
      const uint32           first_new = uint32( t.dirs.size() );
      auto                   mid       = [&]( uint32 p, uint32 q ) {
        const vec3 m = unit( t.dirs[p] + t.dirs[q] );
        for( uint32 k = first_new; k < t.dirs.size(); ++k ) {
          if( len( t.dirs[k] - m ) < 1e-12 ) {
            return k;
          }
        }
        t.dirs.push_back( m );
        return uint32( t.dirs.size() - 1 );
      };
      for( const tri &x : prev ) {
        const uint32 ab = mid( x.a, x.b ), bc = mid( x.b, x.c ), ca = mid( x.c, x.a );
        next.push_back( { x.a, ab, ca } );
        next.push_back( { ab, x.b, bc } );
        next.push_back( { ca, bc, x.c } );
        next.push_back( { ab, bc, ca } );
      }
      t.ends.push_back( uint32( t.dirs.size() ) );
      t.tris.push_back( next );
      add_weights( t );
    }
    return t;
  }

  // The point of pts furthest in direction d (the first on a tie).
  vec3 support_of( const vec3 *pts, uint32 n, const vec3 &d ) {
    uint32 best = 0;
    fp64   most = dot( pts[0], d );
    for( uint32 i = 1; i < n; ++i ) {
      const fp64 v = dot( pts[i], d );
      if( v > most ) {
        most = v;
        best = i;
      }
    }
    return pts[best];
  }

  // The polytope { x : dot( x, dirs[k] ) <= h[k] }, dirs[0 .. 6) the axes; its volume
  // centroid. Faces are polygons; each plane clips every face and closes the cut with a cap.
  vec3 outer_centroid(
    const vec3 *dirs, const fp64 *h, uint32 count, fp64 eps, const vec3 &inside
  ) {
    static std::vector<std::vector<vec3>> faces, next;
    static std::vector<vec3>              cut;
    faces.clear();
    const vec3 lo( -h[1], -h[3], -h[5] ), hi( h[0], h[2], h[4] );
    auto       corner = [&]( int x, int y, int z ) {
      return vec3( x ? hi.x : lo.x, y ? hi.y : lo.y, z ? hi.z : lo.z );
    };
    for( int axis = 0; axis < 3; ++axis ) {
      for( int side = 0; side < 2; ++side ) {
        std::vector<vec3> f;
        const int         quad[4][2] = { { 0, 0 }, { 1, 0 }, { 1, 1 }, { 0, 1 } };
        for( const auto &q : quad ) {
          int c[3];
          c[axis]             = side;
          c[( axis + 1 ) % 3] = q[0];
          c[( axis + 2 ) % 3] = q[1];
          f.push_back( corner( c[0], c[1], c[2] ) );
        }
        faces.push_back( f );
      }
    }
    for( uint32 k = 6; k < count; ++k ) {
      const vec3 &d = dirs[k];
      next.clear();
      cut.clear();
      bool any = false;
      for( const std::vector<vec3> &f : faces ) {
        std::vector<vec3> g;
        for( std::size_t i = 0; i < f.size(); ++i ) {
          const vec3 &a = f[i], &b = f[( i + 1 ) % f.size()];
          const fp64  da = dot( a, d ) - h[k], db = dot( b, d ) - h[k];
          if( da <= eps ) {
            g.push_back( a );
          }
          if( ( da < -eps && db > eps ) || ( da > eps && db < -eps ) ) {
            const vec3 x = a + ( b - a ) * ( da / ( da - db ) );
            g.push_back( x );
            cut.push_back( x );
          } else if( fabs( da ) <= eps ) {
            cut.push_back( a );
          }
          any = any || da > eps;
        }
        if( g.size() >= 3 ) {
          next.push_back( g );
        }
      }
      if( !any ) {
        continue;
      }
      // The cap: the cut points round their middle, in the plane. Each cut point comes from
      // two faces (an edge) or more (a vertex on the plane): keep one of each.
      {
        std::size_t kept = 0;
        for( std::size_t i = 0; i < cut.size(); ++i ) {
          bool seen = false;
          for( std::size_t j = 0; j < kept && !seen; ++j ) {
            seen = len( cut[i] - cut[j] ) <= 1e3 * eps + 1e-12;
          }
          if( !seen ) {
            cut[kept++] = cut[i];
          }
        }
        cut.resize( kept );
      }
      if( cut.size() >= 3 ) {
        vec3 m( 0, 0, 0 );
        for( const vec3 &x : cut ) {
          m += x;
        }
        m /= fp64( cut.size() );
        const vec3 u = unit( cross( d, fabs( d.x ) < 0.9 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 ) ) );
        const vec3 v = cross( d, u );
        std::sort( cut.begin(), cut.end(), [&]( const vec3 &a, const vec3 &b ) {
          return std::atan2( dot( a - m, v ), dot( a - m, u ) ) <
                 std::atan2( dot( b - m, v ), dot( b - m, u ) );
        } );
        next.push_back( cut );
      }
      faces.swap( next );
    }
    vec3 moment( 0, 0, 0 );
    fp64 volume = 0;
    for( const std::vector<vec3> &f : faces ) {
      for( std::size_t i = 1; i + 1 < f.size(); ++i ) {
        const vec3 a = f[0] - inside, b = f[i] - inside, c = f[i + 1] - inside;
        const fp64 v = fabs( dot( a, cross( b, c ) ) );
        volume += v;
        moment += ( a + b + c ) * v;
      }
    }
    return volume > 0 ? inside + moment / ( 4 * volume ) : inside;
  }

  struct estimate {
    vec3 plain;
    vec3 weighted;
    vec3 mesh;
    bool fell_back;
    vec3 outer; // the volume centroid of the support planes' polytope
  };

  // The estimate after `level` + 1 levels.
  estimate steiner( const table &t, int level, const vec3 *pts, uint32 n, bool outer_too = true ) {
    vec3                     s( 0, 0, 0 ), sw( 0, 0, 0 );
    fp64                     wsum = 0;
    const std::vector<fp64> &w    = t.weights[level];
    for( uint32 k = 0; k < t.ends[level]; ++k ) {
      const vec3 p = support_of( pts, n, t.dirs[k] );
      s += p;
      sw += p * w[k];
      wsum += w[k];
    }
    estimate e;
    e.plain    = s / fp64( t.ends[level] );
    e.weighted = sw / wsum;
    // The mesh: the support points joined by the level's triangulation, a closed surface; its
    // volume centroid by signed tetrahedra from the plain estimate (inside the hull), which the
    // signs keep right where triangles fold over.
    static vec3 sp[4096];
    for( uint32 k = 0; k < t.ends[level]; ++k ) {
      sp[k] = support_of( pts, n, t.dirs[k] ) - e.plain;
    }
    vec3 moment( 0, 0, 0 );
    fp64 volume = 0;
    for( const tri &x : t.tris[level] ) {
      const fp64 v = dot( sp[x.a], cross( sp[x.b], sp[x.c] ) );
      volume += v;
      moment += ( sp[x.a] + sp[x.b] + sp[x.c] ) * v;
    }
    e.mesh = volume > 0 ? e.plain + moment / ( 4 * volume ) : e.plain;
    // A level that misses a vertex can collapse the surface to almost no volume, and the ratio
    // runs off: the estimate must be inside every support plane found, else the Steiner point.
    bool inside = volume > 0;
    for( uint32 k = 0; k < t.ends[level] && inside; ++k ) {
      inside = dot( e.mesh - e.plain - sp[k], t.dirs[k] ) <= 0;
    }
    e.fell_back = !inside;
    if( !inside ) {
      e.mesh = e.plain;
    }
    // The outer polytope: the box of the axis planes, cut by each further support plane in
    // turn (convex clipping), and its volume centroid by tetrahedra from the plain estimate,
    // which lies inside.
    e.outer = e.plain;
    if( outer_too ) {
      static fp64 h[4096];
      fp64        big = 0;
      for( uint32 k = 0; k < t.ends[level]; ++k ) {
        h[k] = dot( sp[k] + e.plain, t.dirs[k] );
        big  = fmax( big, fabs( h[k] ) );
      }
      e.outer = outer_centroid( t.dirs.data(), h, t.ends[level], 1e-12 * big, e.plain );
    }
    return e;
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

  // A point set of the given kind, turned at random.
  uint32 make_points( int kind, xor_shift::Rng32 &rng, vec3 *out ) {
    uint32 n = 0;
    switch( kind ) {
      case 0: { // 12 points in a cube, as the tests' random hulls
        for( ; n < 12; ++n ) {
          out[n] = rnd( rng, 1.2 );
        }
      } break;
      case 1: { // 50 points in a ball
        for( ; n < 50; ++n ) {
          out[n] = in_ball( rng );
        }
      } break;
      case 2: { // 200 points on a sphere
        for( ; n < 200; ++n ) {
          out[n] = unit( in_ball( rng ) + vec3( 1e-9, 0, 0 ) );
        }
      } break;
      case 3: { // 30 points in a long flat box, 6 x 2 x 0.6
        for( ; n < 30; ++n ) {
          const vec3 p = rnd( rng, 1 );
          out[n]       = vec3( 3 * p.x, p.y, 0.3 * p.z );
        }
      } break;
      case 4: { // a tetrahedron
        for( ; n < 4; ++n ) {
          out[n] = rnd( rng, 1 );
        }
      } break;
      case 5: { // a box with one corner cut off deep
        const vec3 h( rng.drand( 0.3, 1.5 ), rng.drand( 0.3, 1.5 ), rng.drand( 0.3, 1.5 ) );
        const fp64 c = rng.drand( 0.3, 0.9 ); // how far along each edge the cut goes
        for( int k = 0; k < 7; ++k ) {
          out[n++] = vec3( k & 1 ? h.x : -h.x, k & 2 ? h.y : -h.y, k & 4 ? h.z : -h.z );
        }
        out[n++] = vec3( h.x - 2 * h.x * c, h.y, h.z );
        out[n++] = vec3( h.x, h.y - 2 * h.y * c, h.z );
        out[n++] = vec3( h.x, h.y, h.z - 2 * h.z * c );
      } break;
      case 6: { // a cone-like hull: a wide ring of 16 and an apex off to one side
        const fp64 r = rng.drand( 0.5, 1.5 ), hgt = rng.drand( 0.5, 2.5 );
        for( int k = 0; k < 16; ++k ) {
          const fp64 a = 6.283185307179586 * k / 16;
          out[n++]     = vec3( r * std::cos( a ), 0, r * std::sin( a ) );
        }
        out[n++] = vec3( rng.drand( -r, r ), hgt, 0 );
      } break;
      case 7: { // 40 points: 35 bunched in a corner, 5 spread
        for( ; n < 35; ++n ) {
          out[n] = vec3( 0.8, 0.8, 0.8 ) + rnd( rng, 0.2 );
        }
        for( ; n < 40; ++n ) {
          out[n] = rnd( rng, 1 );
        }
      } break;
    }
    const quat q = random_rotation( rng );
    for( uint32 i = 0; i < n; ++i ) {
      out[i] = rotate( out[i], q );
    }
    return n;
  }

  const char *kind_names[8] = { "cube 12",     "ball 50", "sphere 200", "long box 30",
                                "tetrahedron", "cut box", "cone 16+1",  "bunched 40" };
} // namespace

int main() {
  const int          levels = 5;
  const table        t      = make_table( levels );
  mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 );
  mem::growing_arena scratch( 1 << 20, 1 << 20, 1 << 28 );
  xor_shift::Rng32   rng( 2026 );
  static vec3        pts[256];
  const int          hulls = 1000;

  std::printf( "Directions per level (cumulative):" );
  for( int k = 0; k < levels; ++k ) {
    std::printf( " %u", t.ends[k] );
  }
  std::printf(
    "\n\nError of the estimate: |estimate - exact centre| / the hull's size (the furthest\n"
    "vertex from the exact centre), mean and worst of %d hulls per kind; lower is better.\n"
    "p: the support points' average (the Steiner point), m: the support mesh's volume centroid;\n"
    "mean: the points' average; box: their bounding box's "
    "middle.\n\n",
    hulls
  );
  std::printf( "%-12s", "kind" );
  for( int k = 0; k < levels; ++k ) {
    std::printf( " | %4u p   m  ", t.ends[k] );
  }
  std::printf( " | mean    box\n" );
  static int  falls[8][levels] = {}, bounded[8][levels] = {};
  static fp64 sum_o[8][levels] = {}, worst_o[8][levels] = {}, sum_a[8][levels] = {},
              worst_a[8][levels] = {};
  for( int kind = 0; kind < 8; ++kind ) {
    fp64 sum_p[levels] = {}, sum_w[levels] = {}, worst_p[levels] = {}, worst_w[levels] = {};
    fp64 sum_mean = 0, worst_mean = 0, sum_box = 0, worst_box = 0;
    for( int h = 0; h < hulls; ++h ) {
      const uint32           n    = make_points( kind, rng, pts );
      const std::size_t      mark = arena.pos();
      const hull_data *const hd   = make_hull_data( pts, n, arena, scratch );
      const vec3             c    = hd->centroid;
      fp64                   size = 0;
      for( uint32 i = 0; i < n; ++i ) {
        const fp64 d = len( pts[i] - c );
        size         = d > size ? d : size;
      }
      for( int k = 0; k < levels; ++k ) {
        const estimate e  = steiner( t, k, pts, n, true );
        const fp64     ep = len( e.plain - c ) / size;
        const fp64     ew = len( e.mesh - c ) / size;
        const fp64     eo = len( e.outer - c ) / size;
        const vec3     av = e.fell_back ? e.outer : ( e.mesh + e.outer ) * 0.5;
        const fp64     ea = len( av - c ) / size;
        sum_p[k] += ep;
        sum_w[k] += ew;
        sum_o[kind][k] += eo;
        sum_a[kind][k] += ea;
        falls[kind][k] += e.fell_back;
        bounded[kind][k] += len( av - c ) <= len( e.mesh - e.outer );
        worst_p[k]       = ep > worst_p[k] ? ep : worst_p[k];
        worst_w[k]       = ew > worst_w[k] ? ew : worst_w[k];
        worst_o[kind][k] = eo > worst_o[kind][k] ? eo : worst_o[kind][k];
        worst_a[kind][k] = ea > worst_a[kind][k] ? ea : worst_a[kind][k];
      }
      vec3 m( 0, 0, 0 ), lo = pts[0], hi = pts[0];
      for( uint32 i = 0; i < n; ++i ) {
        m += pts[i];
        lo = vec3( fmin( lo.x, pts[i].x ), fmin( lo.y, pts[i].y ), fmin( lo.z, pts[i].z ) );
        hi = vec3( fmax( hi.x, pts[i].x ), fmax( hi.y, pts[i].y ), fmax( hi.z, pts[i].z ) );
      }
      const fp64 em = len( m / fp64( n ) - c ) / size;
      const fp64 eb = len( ( lo + hi ) * 0.5 - c ) / size;
      sum_mean += em;
      sum_box += eb;
      worst_mean = em > worst_mean ? em : worst_mean;
      worst_box  = eb > worst_box ? eb : worst_box;
      arena.pop( arena.pos() - mark );
      scratch.reset();
    }
    for( int row = 0; row < 2; ++row ) {
      std::printf( "%-12s", row == 0 ? kind_names[kind] : "  worst" );
      std::fprintf( stderr, "kind %d done\n", kind );
      for( int k = 0; k < levels; ++k ) {
        const fp64 p = row == 0 ? sum_p[k] / hulls : worst_p[k];
        const fp64 w = row == 0 ? sum_w[k] / hulls : worst_w[k];
        std::printf( " | %.3f %.3f", p, w );
      }
      std::printf(
        " | %.3f %.3f\n", row == 0 ? sum_mean / hulls : worst_mean,
        row == 0 ? sum_box / hulls : worst_box
      );
    }
  }

  std::printf(
    "\nThe outer polytope of the support planes (o) and the average of inner and outer (a; the\n"
    "outer alone where the inner fell back), the same error, mean and worst:\n\n%-12s",
    "kind"
  );
  for( int k = 0; k < levels; ++k ) {
    std::printf( " | %4u o   a  ", t.ends[k] );
  }
  std::printf( "\n" );
  for( int kind = 0; kind < 8; ++kind ) {
    for( int row = 0; row < 2; ++row ) {
      std::printf( "%-12s", row == 0 ? kind_names[kind] : "  worst" );
      for( int k = 0; k < levels; ++k ) {
        const fp64 o = row == 0 ? sum_o[kind][k] / hulls : worst_o[kind][k];
        const fp64 a = row == 0 ? sum_a[kind][k] / hulls : worst_a[kind][k];
        std::printf( " | %.3f %.3f", o, a );
      }
      std::printf( "\n" );
    }
  }

  std::printf(
    "\nOf %d hulls per kind: f, the inner mesh fell back to the Steiner point; b, the\n"
    "average was within |inner - outer| of the exact centre (the gap bounds the error):\n\n%-12s",
    hulls, "kind"
  );
  for( int k = 0; k < levels; ++k ) {
    std::printf( " | %4u f    b  ", t.ends[k] );
  }
  std::printf( "\n" );
  for( int kind = 0; kind < 8; ++kind ) {
    std::printf( "%-12s", kind_names[kind] );
    for( int k = 0; k < levels; ++k ) {
      std::printf( " | %4d %4d", falls[kind][k], bounded[kind][k] );
    }
    std::printf( "\n" );
  }

  // Cost: points in a ball, the estimate at each level against make_hull_data.
  std::printf(
    "\nCost, points in a ball: ns per call, the fastest of 5 passes over 200 sets; lower is "
    "better.\nPer level: the inner estimate alone / inner and outer together.\n"
  );
  std::printf( "%6s | %9s", "points", "quickhull" );
  for( int k = 0; k < levels; ++k ) {
    std::printf( " | %13u dirs", t.ends[k] );
  }
  std::printf( "\n" );
  const uint32 counts[5] = { 8, 16, 50, 200, 1000 };
  static vec3  sets[200][1000];
  for( uint32 count : counts ) {
    for( int s = 0; s < 200; ++s ) {
      for( uint32 i = 0; i < count; ++i ) {
        sets[s][i] = in_ball( rng );
      }
    }
    double best[2 * levels + 1];
    for( int k = 0; k <= 2 * levels; ++k ) {
      best[k] = 1e30;
      for( int pass = 0; pass < 5; ++pass ) {
        fp64         acc = 0;
        timer::Timer clock;
        for( int s = 0; s < 200; ++s ) {
          if( k == 0 ) {
            const std::size_t mark = arena.pos();
            acc += make_hull_data( sets[s], count, arena, scratch )->centroid.x;
            arena.pop( arena.pos() - mark );
            scratch.reset();
          } else {
            const estimate e = steiner( t, ( k - 1 ) % levels, sets[s], count, k > levels );
            acc += e.mesh.x + e.outer.x;
          }
        }
        const double ns = clock.tick() * 1e9 / 200;
        best[k]         = ns < best[k] ? ns : best[k];
        if( acc == 12345 ) {
          std::printf( "!" );
        }
      }
    }
    std::printf( "%6u | %9.0f", count, best[0] );
    for( int k = 1; k <= levels; ++k ) {
      std::printf( " | %8.0f /%8.0f", best[k], best[k + levels] );
    }
    std::printf( "\n" );
  }
  return 0;
}
