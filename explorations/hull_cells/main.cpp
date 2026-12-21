// Per-cell candidate lists for a points-only hull (collision plan step 9): support and feature
// queries that look at a short list instead of every point.
//
// The cells are the 192 triangles of the direction table's level with 98 directions (the 8
// octants, each in 6, each in 4). A cell's cap is the circle round its centre direction c that
// holds the triangle, radius r. For a cap radius alpha, the cell lists every point that can be
// the support for some direction within alpha of c: p is kept unless some known support point s
// beats it over the whole cap, that is unless
//
//   max over d in the cap of ( p - s ).d  =  w.c cos alpha + |w - ( w.c ) c| sin alpha  <  0,
//   w = p - s,
//
// tested against the support points of the triangle's three corner directions (the 98 support
// scans the centre estimate does anyway). Two lists per cell:
//
//   support  alpha = r: a support query scans only its cell's list
//   feature  alpha = r + 25 degrees: every face whose normal lies within 25 degrees of the query
//            direction has all its points in the list (they are supports at its normal), so the
//            projection method on the list finds it exactly
//
// A query finds its cell from the signs (the octant) and two levels of point-in-triangle tests.
// Every answer is checked against the full scan.
//
// Run with "small" for a quick smoke run.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;

namespace {
  static int  stop_after = 99; // unused here: kept so fast_feature reads as in hull_features
  static fp64 pruned     = 0;

  vec3 unit( const vec3 &v ) { return v / len( v ); }

  vec3 support( const hull_data &h, const vec3 &d ) {
    return geometric::helpers::hull_support( h, d );
  }

  struct tri {
    uint32 a, b, c;
  };

  // The direction table to 98 directions: tris2 the 48 of level 2 (6 per octant, octant f at
  // 6f), tris3 the 192 of level 3 (each level-2 triangle i in four at 4i).
  struct table {
    std::vector<vec3> dirs;
    std::vector<tri>  tris2, tris3;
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
      t.dirs.push_back( unit( t.dirs[oct[f].a] + t.dirs[oct[f].b] + t.dirs[oct[f].c] ) );
    }
    auto mid = [&]( uint32 p, uint32 q ) {
      const vec3 m = unit( t.dirs[p] + t.dirs[q] );
      for( uint32 k = 0; k < t.dirs.size(); ++k ) {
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
      t.tris2.push_back( { x.a, ab, c } );
      t.tris2.push_back( { ab, x.b, c } );
      t.tris2.push_back( { x.b, bc, c } );
      t.tris2.push_back( { bc, x.c, c } );
      t.tris2.push_back( { x.c, ca, c } );
      t.tris2.push_back( { ca, x.a, c } );
    }
    for( const tri &x : t.tris2 ) {
      const uint32 ab = mid( x.a, x.b ), bc = mid( x.b, x.c ), ca = mid( x.c, x.a );
      t.tris3.push_back( { x.a, ab, ca } );
      t.tris3.push_back( { ab, x.b, bc } );
      t.tris3.push_back( { ca, bc, x.c } );
      t.tris3.push_back( { ab, bc, ca } );
    }
    return t;
  }

  // How far inside the spherical triangle d is: the least of its three edge tests.
  fp64 inside( const table &t, const tri &x, const vec3 &d ) {
    const vec3 &a = t.dirs[x.a], &b = t.dirs[x.b], &c = t.dirs[x.c];
    return fmin(
      dot( d, cross( a, b ) ), fmin( dot( d, cross( b, c ) ), dot( d, cross( c, a ) ) )
    );
  }

  // The level-3 triangle holding d: the octant from the signs, then the best of 6, then of 4.
  uint32 locate( const table &t, const vec3 &d ) {
    const uint32 f    = ( d.x < 0 ? 4 : 0 ) + ( d.y < 0 ? 2 : 0 ) + ( d.z < 0 ? 1 : 0 );
    uint32       best = 6 * f;
    fp64         most = inside( t, t.tris2[best], d );
    for( uint32 i = 6 * f + 1; i < 6 * f + 6 && most < 0; ++i ) {
      const fp64 v = inside( t, t.tris2[i], d );
      if( v > most ) {
        most = v;
        best = i;
      }
    }
    uint32 cell = 4 * best;
    most        = inside( t, t.tris3[cell], d );
    for( uint32 i = 4 * best + 1; i < 4 * best + 4 && most < 0; ++i ) {
      const fp64 v = inside( t, t.tris3[i], d );
      if( v > most ) {
        most = v;
        cell = i;
      }
    }
    return cell;
  }

  struct points_hull {
    std::vector<fp64> x, y, z;
    hull_data         data;
  };

  void fill( points_hull &h, const vec3 *pts, uint32 n ) {
    const uint32 padded = ( n + 3 ) & ~3u;
    h.x.resize( padded );
    h.y.resize( padded );
    h.z.resize( padded );
    for( uint32 i = 0; i < padded; ++i ) {
      const vec3 p = pts[i < n ? i : 0];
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

  struct feature {
    vec3   normal; // (0, 0, 0) for a point
    uint32 count;
    vec3   pts[64];
    uint32 support_calls;
    bool   capped;
  };

  uint32 corners( const vec3 *in, uint32 n, const vec3 &m, fp64 eps, vec3 *out ) {
    const vec3 u = unit( cross( m, fabs( m.x ) < 0.9 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 ) ) );
    const vec3 v = cross( m, u );
    struct p2 {
      fp64 x, y;
      vec3 p;
    };
    static p2 ps[8192];
    for( uint32 i = 0; i < n; ++i ) {
      ps[i] = { dot( in[i], u ), dot( in[i], v ), in[i] };
    }
    std::sort( ps, ps + n, []( const p2 &a, const p2 &b ) {
      return a.x < b.x || ( a.x == b.x && a.y < b.y );
    } );
    static p2 h[16385];
    uint32    k     = 0;
    auto      turns = [&]( const p2 &o, const p2 &a, const p2 &b ) {
      return ( a.x - o.x ) * ( b.y - o.y ) - ( a.y - o.y ) * ( b.x - o.x ) > eps;
    };
    for( uint32 i = 0; i < n; ++i ) {
      while( k >= 2 && !turns( h[k - 2], h[k - 1], ps[i] ) ) {
        --k;
      }
      h[k++] = ps[i];
    }
    for( uint32 i = n - 1, t = k + 1; i-- > 0; ) {
      while( k >= t && !turns( h[k - 2], h[k - 1], ps[i] ) ) {
        --k;
      }
      h[k++] = ps[i];
    }
    const uint32 count = k > 1 ? k - 1 : k;
    for( uint32 i = 0; i < count; ++i ) {
      out[i] = h[i].p;
    }
    return count;
  }

  feature fast_feature( const hull_data &h, const vec3 *pts, uint32 n, const vec3 &d, fp64 size ) {
    feature    f;
    const fp64 eps  = 1e-9 * size;
    f.support_calls = 1;
    f.capped        = false;
    const vec3 v0   = support( h, d );
    if( stop_after == 0 ) {
      f.normal = vec3( 0, 0, 0 );
      f.count  = 1;
      f.pts[0] = v0;
      return f;
    }
    static vec3 w[8192];
    static fp64 lat2[8192], zz[8192];
    uint32      m       = 0;
    uint32      best_q  = 0; // the furthest projection
    bool        on_flat = false;
    for( uint32 i = 0; i < n; ++i ) {
      const vec3 x  = pts[i] - v0;
      const fp64 z  = -dot( x, d );
      const fp64 l2 = dot( x, x );
      if( l2 <= eps * eps ) {
        continue;
      }
      if( z <= eps ) {
        on_flat = true;
        break;
      }
      w[m]    = x;
      zz[m]   = z;
      lat2[m] = l2 - z * z;
      if( lat2[m] * zz[best_q] * zz[best_q] > lat2[best_q] * z * z || m == 0 ) {
        best_q = m;
      }
      ++m;
    }
    vec3 face_m = d;
    if( stop_after == 1 ) {
      f.normal = vec3( 0, 0, 0 );
      f.count  = 1;
      f.pts[0] = v0;
      return f;
    }
    if( !on_flat ) {
      if( m < 2 ) {
        f.normal = vec3( 0, 0, 0 );
        f.count  = 1;
        f.pts[0] = v0;
        return f;
      }
      // The bound: the two hull edges at the furthest projection, by gift wrapping.
      const vec3 &wf = w[best_q];
      fp64        bn = 0, bd = 1; // L^2 = bn / bd
      for( int side = 0; side < 2; ++side ) {
        uint32 b = best_q == 0 ? 1 : 0;
        for( uint32 i = 0; i < m; ++i ) {
          if( i != best_q ) {
            const fp64 t = dot( wf, cross( w[b], w[i] ) );
            if( side == 0 ? t > 0 : t < 0 ) {
              b = i;
            }
          }
        }
        const vec3 mm = cross( wf, w[b] );
        const fp64 md = dot( mm, d ), mm2 = dot( mm, mm );
        // the edge line's distance^2 = md^2 / ( |m|^2 - md^2 )
        if( mm2 - md * md > 0 && md * md * bd > bn * ( mm2 - md * md ) ) {
          bn = md * md;
          bd = mm2 - md * md;
        }
      }
      static uint32 kept[8192];
      uint32        k = 0;
      for( uint32 i = 0; i < m; ++i ) {
        if( lat2[i] * bd >= bn * zz[i] * zz[i] * ( 1 - 1e-9 ) ) {
          kept[k++] = i;
        }
      }
      pruned += m - k;
      if( stop_after == 2 ) {
        f.normal = vec3( 0, 0, 0 );
        f.count  = 1;
        f.pts[0] = v0;
        return f;
      }
      // The 2D hull of the kept projections, sorted by x = w.u / z without dividing.
      const vec3 u = cross( d, fabs( d.x ) < 0.9 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 ) );
      const vec3 v = cross( d, u );
      std::sort( kept, kept + k, [&]( uint32 a, uint32 b ) {
        const fp64 xa = dot( w[a], u ) * zz[b], xb = dot( w[b], u ) * zz[a];
        return xa < xb || ( xa == xb && dot( w[a], v ) * zz[b] < dot( w[b], v ) * zz[a] );
      } );
      auto turns = [&]( uint32 o, uint32 a, uint32 b ) {
        return -dot( w[o], cross( w[a], w[b] ) ) > 0;
      };
      static uint32 hh[16384];
      uint32        c = 0;
      for( uint32 i = 0; i < k; ++i ) {
        while( c >= 2 && !turns( hh[c - 2], hh[c - 1], kept[i] ) ) {
          --c;
        }
        hh[c++] = kept[i];
      }
      for( uint32 i = k - 1, t = c + 1; i-- > 0; ) {
        while( c >= t && !turns( hh[c - 2], hh[c - 1], kept[i] ) ) {
          --c;
        }
        hh[c++] = kept[i];
      }
      if( stop_after == 3 ) {
        f.normal = vec3( 0, 0, 0 );
        f.count  = 1;
        f.pts[0] = v0;
        return f;
      }
      // The face of each hull edge; the one closest to d.
      fp64 sn = -1, sd = 1; // the best ( m.d )^2 / |m|^2 as sn / sd
      for( uint32 i = 0; i + 1 < c; ++i ) {
        // Outward as it stands: the hull runs counter-clockwise in the projection, so the
        // other points lie where dot( cross( w_a, w_b ), w ) < 0.
        const vec3 mm = cross( w[hh[i]], w[hh[i + 1]] );
        const fp64 md = dot( mm, d );
        if( md <= 0 ) {
          continue; // the origin not strictly inside: v0's cone is flat there
        }
        const fp64 mm2 = dot( mm, mm );
        if( md * md * sd > sn * mm2 ) {
          sn     = md * md;
          sd     = mm2;
          face_m = mm;
        }
      }
      if( sn < 0 ) {
        f.normal = vec3( 0, 0, 0 );
        f.count  = 1;
        f.pts[0] = v0;
        return f;
      }
      if( stop_after == 4 ) {
        f.normal = vec3( 0, 0, 0 );
        f.count  = 1;
        f.pts[0] = v0;
        return f;
      }
      face_m = unit( face_m );
      static vec3 on[8192];
      uint32      q = 0;
      on[q++]       = v0;
      for( uint32 i = 0; i < k; ++i ) {
        if( dot( face_m, w[kept[i]] ) >= -eps ) {
          on[q++] = v0 + w[kept[i]];
        }
      }
      f.normal = face_m;
      f.count  = corners( on, q, face_m, eps * size, f.pts );
      return f;
    }
    // A point on the supporting plane: the face's normal is d; gather it with one scan.
    static vec3 on[8192];
    uint32      q = 0;
    const fp64  o = dot( d, v0 );
    for( uint32 i = 0; i < n; ++i ) {
      if( dot( d, pts[i] ) >= o - eps ) {
        on[q++] = pts[i];
      }
    }
    f.normal = d;
    f.count  = corners( on, q, d, eps * size, f.pts );
    return f;
  }

  // The cell lists of one hull: per cell a support list and a feature list, each a points-only
  // hull of its own (x, y, z padded) plus the points as vec3 for the projection.
  struct cell_lists {
    std::vector<points_hull>       sup, fea;
    std::vector<std::vector<vec3>> sup_pts, fea_pts;
  };

  // Whether p may be the support for a direction within the cap ( c, cos a, sin a ), given the
  // known support points s[0 .. 3).
  bool candidate( const vec3 &p, const vec3 *s, const vec3 &c, fp64 ca, fp64 sa, fp64 eps ) {
    for( int k = 0; k < 3; ++k ) {
      const vec3 w  = p - s[k];
      const fp64 wc = dot( w, c );
      const fp64 lt = std::sqrt( fmax( 0.0, dot( w, w ) - wc * wc ) );
      if( wc * ca + lt * sa < -eps ) {
        return false;
      }
    }
    return true;
  }

  void build(
    const table &t, const std::vector<fp64> &radius, const vec3 *pts, uint32 n,
    const hull_data &all, fp64 size, cell_lists &cl
  ) {
    static vec3 sp[128];
    for( uint32 k = 0; k < t.dirs.size(); ++k ) {
      sp[k] = support( all, t.dirs[k] );
    }
    const uint32 cells = uint32( t.tris3.size() );
    cl.sup.resize( cells );
    cl.fea.resize( cells );
    cl.sup_pts.resize( cells );
    cl.fea_pts.resize( cells );
    const fp64 extra = 0.4363323129985824; // 25 degrees
    for( uint32 i = 0; i < cells; ++i ) {
      const tri &x    = t.tris3[i];
      const vec3 c    = unit( t.dirs[x.a] + t.dirs[x.b] + t.dirs[x.c] );
      const vec3 s[3] = { sp[x.a], sp[x.b], sp[x.c] };
      const fp64 r = radius[i], cs = std::cos( r ), ss = std::sin( r );
      const fp64 cf = std::cos( r + extra ), sf = std::sin( r + extra );
      cl.sup_pts[i].clear();
      cl.fea_pts[i].clear();
      for( uint32 j = 0; j < n; ++j ) {
        if( candidate( pts[j], s, c, cf, sf, 1e-12 * size ) ) {
          cl.fea_pts[i].push_back( pts[j] );
          if( candidate( pts[j], s, c, cs, ss, 1e-12 * size ) ) {
            cl.sup_pts[i].push_back( pts[j] );
          }
        }
      }
      fill( cl.sup[i], cl.sup_pts[i].data(), uint32( cl.sup_pts[i].size() ) );
      fill( cl.fea[i], cl.fea_pts[i].data(), uint32( cl.fea_pts[i].size() ) );
    }
  }

  bool same( const feature &a, const feature &b, fp64 eps ) {
    if( a.count != b.count || ( a.count > 1 && dot( a.normal, b.normal ) < 1 - 1e-12 ) ) {
      return false;
    }
    for( uint32 i = 0; i < a.count; ++i ) {
      bool found = false;
      for( uint32 j = 0; j < b.count && !found; ++j ) {
        found = len( a.pts[i] - b.pts[j] ) <= eps;
      }
      if( !found ) {
        return false;
      }
    }
    return true;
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

  vec3 random_unit( xor_shift::Rng32 &rng ) { return unit( in_ball( rng ) + vec3( 1e-9, 0, 0 ) ); }

  struct kind {
    const char *name;
    int         shape;
    uint32      n;
  };

  const kind kinds[] = {
    { "box", 0, 8 },
    { "cube 200", 1, 200 },
    { "prism 64", 2, 128 },
    { "sphere 50", 3, 50 },
    { "sphere 200", 3, 200 },
    { "sphere 1000", 3, 1000 },
    { "sphere 5000", 3, 5000 },
    { "ball 1000", 4, 1000 },
    { "ball 5000", 4, 5000 },
  };

  uint32 make_points( const kind &k, xor_shift::Rng32 &rng, vec3 *out ) {
    const vec3 h( rng.drand( 0.3, 1.5 ), rng.drand( 0.3, 1.5 ), rng.drand( 0.3, 1.5 ) );
    uint32     n = 0;
    switch( k.shape ) {
      case 0: {
        for( ; n < 8; ++n ) {
          out[n] = vec3( n & 1 ? h.x : -h.x, n & 2 ? h.y : -h.y, n & 4 ? h.z : -h.z );
        }
      } break;
      case 1: {
        for( ; n < k.n; ++n ) {
          out[n] = rnd( rng, 1 );
        }
      } break;
      case 2: {
        for( uint32 j = 0; j < k.n / 2; ++j ) {
          const fp64 a = 6.283185307179586 * j / ( k.n / 2 );
          out[n++]     = vec3( h.x * std::cos( a ), -h.y, h.x * std::sin( a ) );
          out[n++]     = vec3( h.x * std::cos( a ), h.y, h.x * std::sin( a ) );
        }
      } break;
      case 3: {
        for( ; n < k.n; ++n ) {
          out[n] = random_unit( rng );
        }
      } break;
      case 4: {
        for( ; n < k.n; ++n ) {
          out[n] = in_ball( rng );
        }
      } break;
    }
    return n;
  }
} // namespace

int main( int argc, char **argv ) {
  const bool  small = argc > 1 && std::strcmp( argv[1], "small" ) == 0;
  const int   sets  = small ? 2 : 20;
  const int   dirs  = small ? 16 : 500;
  const table t     = make_table();
  // Each cell's cap: its centre direction and the largest angle to a corner.
  std::vector<fp64> radius( t.tris3.size() );
  fp64              rmax = 0;
  for( uint32 i = 0; i < t.tris3.size(); ++i ) {
    const tri &x = t.tris3[i];
    const vec3 c = unit( t.dirs[x.a] + t.dirs[x.b] + t.dirs[x.c] );
    radius[i] =
      std::acos(
        fmin( dot( c, t.dirs[x.a] ), fmin( dot( c, t.dirs[x.b] ), dot( c, t.dirs[x.c] ) ) )
      ) *
      1.0001;
    rmax = fmax( rmax, radius[i] );
  }
  // Check the cell lookup: d must lie in its cell's cap.
  {
    xor_shift::Rng32 rng( 7 );
    int              bad = 0;
    for( int i = 0; i < 100000; ++i ) {
      const vec3   d    = random_unit( rng );
      const uint32 cell = locate( t, d );
      const tri   &x    = t.tris3[cell];
      bad += std::acos( fmin( 1.0, dot( d, unit( t.dirs[x.a] + t.dirs[x.b] + t.dirs[x.c] ) ) ) ) >
             radius[cell];
    }
    std::printf(
      "%u cells, cap radius up to %.1f degrees; cell lookup outside its cap: %d of 100000\n\n",
      uint32( t.tris3.size() ), rmax * 57.29577951308232, bad
    );
  }

  mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 );
  mem::growing_arena scratch( 1 << 20, 1 << 20, 1 << 28 );
  xor_shift::Rng32   rng( 2026 );
  static vec3        pts[8192];
  std::printf(
    "Lists: mean points per support list and per feature list; stored: all lists' points over n.\n"
    "Creation, ns per hull: make_hull_data, and the cell lists (98 support scans + the lists).\n"
    "Queries, ns per call, mean; lower is better: support by the full SIMD scan and by the cell "
    "list;\n"
    "feature (tilted directions) by the projection on all points and on the cell's feature list.\n"
    "Wrong: support answers with another furthest distance, features differing from the full "
    "one.\n\n"
  );
  std::printf(
    "%-12s %5s %5s | %6s %6s %6s | %9s %9s | %6s %6s | %7s %7s | %5s %5s\n", "kind", "n", "v",
    "sup", "feat", "stored", "quickhull", "cells", "s all", "s cell", "f all", "f cell", "wr s",
    "wr f"
  );
  for( const kind &k : kinds ) {
    fp64 sum_v = 0, sum_sup = 0, sum_fea = 0, sum_store = 0, t_qh = 0, t_build = 0;
    fp64 t_sall = 0, t_scell = 0, t_fall = 0, t_fcell = 0;
    int  wrong_s = 0, wrong_f = 0;
    for( int s = 0; s < sets; ++s ) {
      const uint32           n = make_points( k, rng, pts );
      timer::Timer           clock;
      const usize            mark = arena.pos();
      const hull_data_placed qb   = make_hull_data( pts, n, arena, scratch );
      const hull_data       *qh   = qb.hull;
      t_qh += clock.tick();
      scratch.reset();
      static vec3 local[8192];
      fp64        size = 0;
      for( uint32 i = 0; i < n; ++i ) {
        local[i] = pts[i] - qb.centroid;
        size     = fmax( size, len( local[i] ) );
      }
      points_hull all;
      fill( all, local, n );
      cell_lists cl;
      clock.tick();
      build( t, radius, local, n, all.data, size, cl );
      t_build += clock.tick();
      sum_v += qh->vertex_count;
      fp64 ls = 0, lf = 0;
      for( uint32 i = 0; i < t.tris3.size(); ++i ) {
        ls += cl.sup_pts[i].size();
        lf += cl.fea_pts[i].size();
      }
      sum_sup += ls / t.tris3.size();
      sum_fea += lf / t.tris3.size();
      sum_store += ( ls + lf ) / n;

      std::vector<vec3> rd( dirs ), td( dirs );
      for( int i = 0; i < dirs; ++i ) {
        rd[i]           = random_unit( rng );
        const vec3 m    = qh->normals[uint32( rng.drand( 0, qh->face_count - 1e-9 ) )];
        const vec3 axis = unit( cross( m, random_unit( rng ) ) );
        const fp64 a    = rng.drand( 0, 0.4363323129985824 );
        td[i]           = unit( rotate( m, quat( axis * std::sin( a / 2 ), std::cos( a / 2 ) ) ) );
      }
      static vec3 ra[8192], rc[8192];
      fp64        acc = 0;
      clock.tick();
      for( int i = 0; i < dirs; ++i ) {
        ra[i] = support( all.data, rd[i] );
      }
      t_sall += clock.tick();
      for( int i = 0; i < dirs; ++i ) {
        const uint32 cell = locate( t, rd[i] );
        rc[i]             = support( cl.sup[cell].data, rd[i] );
      }
      t_scell += clock.tick();
      for( int i = 0; i < dirs; ++i ) {
        wrong_s += dot( ra[i], rd[i] ) != dot( rc[i], rd[i] );
      }
      static feature fa[8192], fc[8192];
      clock.tick();
      for( int i = 0; i < dirs; ++i ) {
        fa[i] = fast_feature( all.data, local, n, td[i], size );
      }
      t_fall += clock.tick();
      for( int i = 0; i < dirs; ++i ) {
        const uint32 cell = locate( t, td[i] );
        fc[i]             = fast_feature(
          cl.fea[cell].data, cl.fea_pts[cell].data(), uint32( cl.fea_pts[cell].size() ), td[i], size
        );
      }
      t_fcell += clock.tick();
      for( int i = 0; i < dirs; ++i ) {
        wrong_f += !same( fa[i], fc[i], 1e-9 * size );
        acc += fa[i].pts[0].x + fc[i].pts[0].x + ra[i].x + rc[i].x;
      }
      if( acc == 12345 ) {
        std::printf( "!" );
      }
      arena.pop( arena.pos() - mark );
    }
    const fp64 q = fp64( sets ) * dirs;
    std::printf(
      "%-12s %5u %5.0f | %6.1f %6.1f %6.1f | %9.0f %9.0f | %6.1f %6.1f | %7.0f %7.0f | %5d %5d\n",
      k.name, k.n, sum_v / sets, sum_sup / sets, sum_fea / sets, sum_store / sets,
      1e9 * t_qh / sets, 1e9 * t_build / sets, 1e9 * t_sall / q, 1e9 * t_scell / q,
      1e9 * t_fall / q, 1e9 * t_fcell / q, wrong_s, wrong_f
    );
    std::fprintf( stderr, "%s done\n", k.name );
  }
  return 0;
}
