// Hull manifold features from the support function alone (collision plan step 9): the face of a
// points-only hull facing a direction n, against the exact face today's manifold takes from
// make_hull_data's faces (the face whose normal is closest to n).
//
// The method, with an exact check where the thesis's sampling used tolerances:
//
//   1. v0 = support( n ), and the support points over a cone of 8 directions 30 degrees round n:
//      v0's neighbours on the hull, ordered round n.
//   2. For each neighbouring pair a, b: the plane through v0, a, b is a face of the hull exactly
//      when the support in its normal m reaches no further than the plane. If it does reach
//      further, that support point lies between a and b round v0: insert it and check again.
//   3. Of the faces found round v0, the one whose normal is closest to n; its points are every
//      point on its plane (one scan), cornered by a 2D hull.
//
// The faces round v0 are the corners of v0's cell of the hull's normal map, the cell n lies in;
// the closest face normal is nearly always one of them, and the tables count when it is not.
//
// Run with "small" for a quick smoke run.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "../../src/styx.h"
#include "../compiler.h"
#if defined( __AVX__ )
#include <immintrin.h>
#endif

using namespace styx;
using namespace styx::geometric;

namespace {
  static int  stop_after = 99; // profiling: fast_feature returns after this stage
  static fp64 pruned     = 0;  // points the bound kept out of the sort
  vec3        unit( const vec3 &v ) { return v / len( v ); }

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

  vec3 support( const hull_data &h, const vec3 &d ) {
    return geometric::helpers::hull_support( h, d );
  }

  struct feature {
    vec3   normal; // (0, 0, 0) for a point
    uint32 count;
    vec3   pts[64];
    uint32 support_calls;
    bool   capped; // the refinement hit its limit
  };

  // The corners of coplanar points (normal m) counter-clockwise round m, collinear ones dropped.
  uint32 corners( const vec3 *in, uint32 n, const vec3 &m, fp64 eps, vec3 *out ) {
    const vec3 u = unit( cross( m, fabs( m.x ) < 0.9 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 ) ) );
    const vec3 v = cross( m, u );
    struct p2 {
      fp64 x, y;
      vec3 p;
    };
    static p2 ps[1024];
    for( uint32 i = 0; i < n; ++i ) {
      ps[i] = { dot( in[i], u ), dot( in[i], v ), in[i] };
    }
    std::sort( ps, ps + n, []( const p2 &a, const p2 &b ) {
      return a.x < b.x || ( a.x == b.x && a.y < b.y );
    } );
    static p2 h[2049];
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

  // The face of the points-only hull h (points pts, n of them) facing d, by the method above.
  feature sampled_feature(
    const hull_data &h, const vec3 *pts, uint32 n, const vec3 &d, fp64 size, fp64 cone_angle,
    uint32 samples
  ) {
    feature    f;
    const fp64 eps  = 1e-9 * size;
    f.support_calls = 1;
    f.capped        = false;
    const vec3 v0   = support( h, d );
    const vec3 u    = unit( cross( d, fabs( d.x ) < 0.9 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 ) ) );
    const vec3 v    = cross( d, u );
    // The ring: distinct support points other than v0, by angle round d.
    struct ring_point {
      fp64 angle;
      vec3 p;
    };
    std::vector<ring_point> ring;
    auto                    add = [&]( const vec3 &p ) {
      if( len( p - v0 ) <= eps ) {
        return false;
      }
      for( const ring_point &r : ring ) {
        if( len( r.p - p ) <= eps ) {
          return false;
        }
      }
      ring.push_back( { std::atan2( dot( p - v0, v ), dot( p - v0, u ) ), p } );
      return true;
    };
    const fp64 c = std::cos( cone_angle ), s = std::sin( cone_angle );
    for( uint32 i = 0; i < samples; ++i ) {
      const fp64 a = 6.283185307179586 * i / samples;
      add( support( h, d * c + ( u * std::cos( a ) + v * std::sin( a ) ) * s ) );
      ++f.support_calls;
    }
    std::sort( ring.begin(), ring.end(), []( const ring_point &a, const ring_point &b ) {
      return a.angle < b.angle;
    } );
    // Refine each gap until its plane is a face; keep the face closest to d.
    vec3 best_m( 0, 0, 0 );
    fp64 best_dot = -2;
    if( ring.size() >= 2 ) {
      for( usize i = 0; i < ring.size() && f.support_calls < 64; ) {
        const vec3 &a = ring[i].p, &b = ring[( i + 1 ) % ring.size()].p;
        vec3        m = cross( a - v0, b - v0 );
        const fp64  l = len( m );
        if( l <= eps * size || ( ring.size() == 2 && i == 1 ) ) {
          ++i; // a, b and v0 in a line, or the two-point ring's way back
          continue;
        }
        m = m / l;
        if( dot( m, d ) < 0 ) {
          m = -m;
        }
        const vec3 w = support( h, m );
        ++f.support_calls;
        if( dot( w - v0, m ) <= eps ) {
          if( dot( m, d ) > best_dot ) {
            best_dot = dot( m, d );
            best_m   = m;
          }
          ++i;
        } else if( add( w ) ) {
          // w lies between a and b round v0: re-sort and check the gap from a again.
          std::sort( ring.begin(), ring.end(), []( const ring_point &x, const ring_point &y ) {
            return x.angle < y.angle;
          } );
          for( usize k = 0; k < ring.size(); ++k ) {
            if( len( ring[k].p - a ) <= eps ) {
              i = k;
            }
          }
        } else {
          ++i; // w already in the ring: the angles don't separate it; move on
        }
      }
      f.capped = f.support_calls >= 64;
    }
    if( best_dot <= -2 ) {
      f.normal = vec3( 0, 0, 0 );
      f.count  = 1;
      f.pts[0] = v0;
      return f;
    }
    // The face: every point on the plane, cornered.
    static vec3 on[1024];
    uint32      k = 0;
    const fp64  o = dot( best_m, v0 );
    for( uint32 i = 0; i < n; ++i ) {
      if( dot( best_m, pts[i] ) >= o - eps ) {
        on[k++] = pts[i];
      }
    }
    f.normal = best_m;
    f.count  = corners( on, k, best_m, eps * size, f.pts );
    return f;
  }

  // The face round v0 = support( d ) whose normal is closest to d, from one scan: every point
  // projected from v0 onto the plane one unit below it along d, q = ( w.u, w.v ) / -w.d for
  // w = p - v0. The tangent cone at v0 becomes the 2D hull of the q, its edges the faces round v0;
  // the edge line a qx + b qy = c (c > 0, the origin inside) is the face of normal ( a, b, c ) in
  // the frame u, v, d, so the closest face is the edge furthest from the origin. A point on the
  // supporting plane itself (w.d = 0) means the face's normal is d.
  feature projected_feature(
    const hull_data &h, const vec3 *pts, uint32 n, const vec3 &d, fp64 size, bool prune
  ) {
    feature    f;
    const fp64 eps  = 1e-9 * size;
    f.support_calls = 1;
    f.capped        = false;
    const vec3 v0   = support( h, d );
    const vec3 u    = unit( cross( d, fabs( d.x ) < 0.9 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 ) ) );
    const vec3 v    = cross( d, u );
    struct p2 {
      fp64 x, y;
    };
    static p2 q[1024], hh[2048];
    uint32    m       = 0;
    bool      on_flat = false;
    for( uint32 i = 0; i < n; ++i ) {
      const vec3 w = pts[i] - v0;
      const fp64 z = dot( w, d );
      if( len( w ) <= eps ) {
        continue;
      }
      if( z >= -eps ) {
        on_flat = true;
        continue;
      }
      q[m++] = { dot( w, u ) / -z, dot( w, v ) / -z };
    }
    vec3 best_m = d;
    if( !on_flat ) {
      fp64 best = -2;
      if( m >= 2 && prune ) {
        // A lower bound L on the furthest edge's distance: the two hull edges at the furthest q,
        // found by gift wrapping; an edge at distance L or more has both ends at |q| >= L.
        uint32 furthest = 0;
        for( uint32 i = 1; i < m; ++i ) {
          if(
            q[i].x * q[i].x + q[i].y * q[i].y >
            q[furthest].x * q[furthest].x + q[furthest].y * q[furthest].y
          ) {
            furthest = i;
          }
        }
        fp64 bound = 0;
        for( int side = 0; side < 2; ++side ) {
          uint32 b = furthest == 0 ? 1 : 0;
          for( uint32 i = 0; i < m; ++i ) {
            if( i == furthest ) {
              continue;
            }
            const fp64 t = ( q[b].x - q[furthest].x ) * ( q[i].y - q[furthest].y ) -
                           ( q[b].y - q[furthest].y ) * ( q[i].x - q[furthest].x );
            if( side == 0 ? t < 0 : t > 0 ) {
              b = i;
            }
          }
          const fp64 ex = q[b].x - q[furthest].x, ey = q[b].y - q[furthest].y,
                     el = std::sqrt( ex * ex + ey * ey );
          if( el > 0 ) {
            bound = fmax( bound, fabs( ex * q[furthest].y - ey * q[furthest].x ) / el );
          }
        }
        uint32 kept = 0;
        for( uint32 i = 0; i < m; ++i ) {
          if( q[i].x * q[i].x + q[i].y * q[i].y >= bound * bound * ( 1 - 1e-9 ) ) {
            q[kept++] = q[i];
          }
        }
        pruned += m - kept;
        m = kept;
      }
      if( m >= 2 ) {
        std::sort( q, q + m, []( const p2 &a, const p2 &b ) {
          return a.x < b.x || ( a.x == b.x && a.y < b.y );
        } );
        auto turns = []( const p2 &o, const p2 &a, const p2 &b ) {
          return ( a.x - o.x ) * ( b.y - o.y ) - ( a.y - o.y ) * ( b.x - o.x ) > 0;
        };
        uint32 k = 0;
        for( uint32 i = 0; i < m; ++i ) {
          while( k >= 2 && !turns( hh[k - 2], hh[k - 1], q[i] ) ) {
            --k;
          }
          hh[k++] = q[i];
        }
        for( uint32 i = m - 1, t = k + 1; i-- > 0; ) {
          while( k >= t && !turns( hh[k - 2], hh[k - 1], q[i] ) ) {
            --k;
          }
          hh[k++] = q[i];
        }
        for( uint32 i = 0; i + 1 < k; ++i ) {
          const p2  &a = hh[i], &b = hh[i + 1];
          const fp64 nx = b.y - a.y, ny = a.x - b.x; // outward for a counter-clockwise hull
          const fp64 c = nx * a.x + ny * a.y;
          if( c <= 0 ) {
            continue; // the origin not strictly inside: v0's cone is flat there
          }
          const vec3 mm = unit( u * nx + v * ny + d * c );
          if( dot( mm, d ) > best ) {
            best   = dot( mm, d );
            best_m = mm;
          }
        }
      }
      if( best <= -2 ) {
        f.normal = vec3( 0, 0, 0 );
        f.count  = 1;
        f.pts[0] = v0;
        return f;
      }
    }
    static vec3 on[1024];
    uint32      k = 0;
    const fp64  o = dot( best_m, v0 );
    for( uint32 i = 0; i < n; ++i ) {
      if( dot( best_m, pts[i] ) >= o - eps ) {
        on[k++] = pts[i];
      }
    }
    f.normal = best_m;
    f.count  = corners( on, k, best_m, eps * size, f.pts );
    return f;
  }

  // The projection method without a division per point. With w = p - v0 and z = -w.d > 0, the
  // projected point is ( w.u, w.v ) / z, and every test on it is rewritten on w:
  //
  //   |q|^2 >= L^2               lateral^2 >= L^2 z^2, lateral^2 = |w|^2 - z^2
  //   a turn of three q          the sign of minus the triple product of their w
  //   x_a < x_b in the sort      ( w_a.u ) z_b < ( w_b.u ) z_a
  //   an edge's face             m = cross( w_a, w_b ), compared by ( m.d )^2 / |m|^2
  //
  // and the face's points are taken from the kept points, which hold them all.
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
    static vec3 w[1024];
    static fp64 lat2[1024], zz[1024];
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
      static uint32 kept[1024];
      uint32        k = 0;
      for( uint32 i = 0; i < m; ++i ) {
        if( lat2[i] * bd >= bn * zz[i] * zz[i] * ( 1 - 1e-9 ) ) {
          kept[k++] = i;
        }
      }
      pruned += m - k;
      if( k < 2 ) {
        // a copy of the furthest point taken as its own hull edge (near-duplicate points): the
        // bound then prunes everything
        f.normal = vec3( 0, 0, 0 );
        f.count  = 1;
        f.pts[0] = v0;
        return f;
      }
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
      static uint32 hh[2048];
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
      static vec3 on[1024];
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
    static vec3 on[1024];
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

#if defined( __AVX__ )
  // The divide-free projection with its passes over every point in AVX, 4 points at a time
  // straight from the hull's x, y, z arrays: pass 1 stores z and lateral^2 and keeps the furthest
  // projection per lane; pass 2 runs both gift-wrap sides at once, each lane keeping its own
  // candidate (the furthest point is a hull vertex, so "most clockwise" orders the points round it
  // and the lane winners reduce to the global one); pass 3 is the prune, a compare and a mask.
  feature simd_feature( const hull_data &h, uint32 n, const vec3 &d, fp64 size ) {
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
    const uint32              np = h.padded_count;
    alignas( 32 ) static fp64 zz[1024], lat2[1024];
    const __m256d             vx = _mm256_set1_pd( v0.x ), vy = _mm256_set1_pd( v0.y ),
                              vz = _mm256_set1_pd( v0.z );
    const __m256d             dx = _mm256_set1_pd( d.x ), dy = _mm256_set1_pd( d.y ),
                              dz = _mm256_set1_pd( d.z );
    const __m256d             e2 = _mm256_set1_pd( eps * eps ), ez = _mm256_set1_pd( eps ),
                              minus1 = _mm256_set1_pd( -1 );
    __m256d                   blat = minus1, bz2 = _mm256_set1_pd( 1 ), bidx = _mm256_set1_pd( 0 );
    __m256d                   idx = _mm256_setr_pd( 0, 1, 2, 3 ), four = _mm256_set1_pd( 4 );
    int                       flat = 0;
    for( uint32 i = 0; i < np; i += 4 ) {
      const __m256d wx = _mm256_sub_pd( _mm256_loadu_pd( h.x + i ), vx );
      const __m256d wy = _mm256_sub_pd( _mm256_loadu_pd( h.y + i ), vy );
      const __m256d wz = _mm256_sub_pd( _mm256_loadu_pd( h.z + i ), vz );
      const __m256d z  = _mm256_sub_pd(
        _mm256_setzero_pd(),
        _mm256_add_pd(
          _mm256_add_pd( _mm256_mul_pd( wx, dx ), _mm256_mul_pd( wy, dy ) ), _mm256_mul_pd( wz, dz )
        )
      );
      const __m256d l2 = _mm256_add_pd(
        _mm256_add_pd( _mm256_mul_pd( wx, wx ), _mm256_mul_pd( wy, wy ) ), _mm256_mul_pd( wz, wz )
      );
      const __m256d valid = _mm256_cmp_pd( l2, e2, _CMP_GT_OQ );
      flat |= _mm256_movemask_pd( _mm256_and_pd( valid, _mm256_cmp_pd( z, ez, _CMP_LE_OQ ) ) );
      const __m256d z2  = _mm256_mul_pd( z, z );
      const __m256d lat = _mm256_blendv_pd( minus1, _mm256_sub_pd( l2, z2 ), valid );
      _mm256_store_pd( zz + i, z );
      _mm256_store_pd( lat2 + i, lat );
      const __m256d better =
        _mm256_cmp_pd( _mm256_mul_pd( lat, bz2 ), _mm256_mul_pd( blat, z2 ), _CMP_GT_OQ );
      blat = _mm256_blendv_pd( blat, lat, better );
      bz2  = _mm256_blendv_pd( bz2, z2, better );
      bidx = _mm256_blendv_pd( bidx, idx, better );
      idx  = _mm256_add_pd( idx, four );
    }
    if( flat ) {
      // A point on the supporting plane: the face's normal is d (rare; gathered the plain way).
      static vec3 on[1024], all[1024];
      uint32      q = 0;
      const fp64  o = dot( d, v0 );
      for( uint32 i = 0; i < n; ++i ) {
        all[i] = vec3( h.x[i], h.y[i], h.z[i] );
        if( dot( d, all[i] ) >= o - eps ) {
          on[q++] = all[i];
        }
      }
      f.normal = d;
      f.count  = corners( on, q, d, eps * size, f.pts );
      return f;
    }
    alignas( 32 ) fp64 lb[4], lz[4], li[4];
    _mm256_store_pd( lb, blat );
    _mm256_store_pd( lz, bz2 );
    _mm256_store_pd( li, bidx );
    uint32 best_q = uint32( li[0] );
    fp64   bl = lb[0], bz = lz[0];
    for( int k = 1; k < 4; ++k ) {
      if( lb[k] * bz > bl * lz[k] ) {
        bl     = lb[k];
        bz     = lz[k];
        best_q = uint32( li[k] );
      }
    }
    auto wof = [&]( uint32 i ) { return vec3( h.x[i], h.y[i], h.z[i] ) - v0; };
    if( bl <= 0 ) {
      f.normal = vec3( 0, 0, 0 );
      f.count  = 1;
      f.pts[0] = v0;
      return f;
    }
    if( stop_after == 1 ) {
      f.normal = vec3( 0, 0, 0 );
      f.count  = 1;
      f.pts[0] = v0;
      return f;
    }
    // Pass 2: both gift-wrap sides, a candidate per lane, started at any other valid point.
    const vec3 wf = wof( best_q );
    uint32     b0 = 0;
    while( b0 < n && ( b0 == best_q || lat2[b0] < 0 ) ) {
      ++b0;
    }
    if( b0 >= n ) {
      f.normal = vec3( 0, 0, 0 );
      f.count  = 1;
      f.pts[0] = v0;
      return f;
    }
    const vec3    wb0 = wof( b0 );
    const __m256d fx = _mm256_set1_pd( wf.x ), fy = _mm256_set1_pd( wf.y ),
                  fz = _mm256_set1_pd( wf.z );
    __m256d       ax = _mm256_set1_pd( wb0.x ), ay = _mm256_set1_pd( wb0.y ),
                  az = _mm256_set1_pd( wb0.z );
    __m256d       cx = ax, cy = ay, cz = az;
    const __m256d zero = _mm256_setzero_pd();
    for( uint32 i = 0; i < np; i += 4 ) {
      const __m256d wx = _mm256_sub_pd( _mm256_loadu_pd( h.x + i ), vx );
      const __m256d wy = _mm256_sub_pd( _mm256_loadu_pd( h.y + i ), vy );
      const __m256d wz = _mm256_sub_pd( _mm256_loadu_pd( h.z + i ), vz );
      // t = w . cross( wf, candidate ): side a takes t > 0, side c takes t < 0
      // t = w . cross( wf, a ) = -a . g with g = cross( wf, w ), shared by both sides:
      // side a takes t > 0 (a . g < 0), side c takes t < 0 (c . g > 0)
      const __m256d gx = _mm256_sub_pd( _mm256_mul_pd( fy, wz ), _mm256_mul_pd( fz, wy ) );
      const __m256d gy = _mm256_sub_pd( _mm256_mul_pd( fz, wx ), _mm256_mul_pd( fx, wz ) );
      const __m256d gz = _mm256_sub_pd( _mm256_mul_pd( fx, wy ), _mm256_mul_pd( fy, wx ) );
      // only valid points other than the furthest one (or a copy of it) may be taken
      const __m256d qx = _mm256_sub_pd( wx, fx ), qy = _mm256_sub_pd( wy, fy ),
                    qz   = _mm256_sub_pd( wz, fz );
      const __m256d far2 = _mm256_add_pd(
        _mm256_add_pd( _mm256_mul_pd( qx, qx ), _mm256_mul_pd( qy, qy ) ), _mm256_mul_pd( qz, qz )
      );
      const __m256d ok = _mm256_and_pd(
        _mm256_cmp_pd( far2, e2, _CMP_GT_OQ ),
        _mm256_cmp_pd( _mm256_load_pd( lat2 + i ), zero, _CMP_GE_OQ )
      );
      const __m256d ag = _mm256_add_pd(
        _mm256_add_pd( _mm256_mul_pd( ax, gx ), _mm256_mul_pd( ay, gy ) ), _mm256_mul_pd( az, gz )
      );
      const __m256d cg = _mm256_add_pd(
        _mm256_add_pd( _mm256_mul_pd( cx, gx ), _mm256_mul_pd( cy, gy ) ), _mm256_mul_pd( cz, gz )
      );
      const __m256d sa = _mm256_and_pd( ok, _mm256_cmp_pd( ag, zero, _CMP_LT_OQ ) );
      const __m256d sc = _mm256_and_pd( ok, _mm256_cmp_pd( cg, zero, _CMP_GT_OQ ) );
      ax               = _mm256_blendv_pd( ax, wx, sa );
      ay               = _mm256_blendv_pd( ay, wy, sa );
      az               = _mm256_blendv_pd( az, wz, sa );
      cx               = _mm256_blendv_pd( cx, wx, sc );
      cy               = _mm256_blendv_pd( cy, wy, sc );
      cz               = _mm256_blendv_pd( cz, wz, sc );
    }
    alignas( 32 ) fp64 ox[4], oy[4], oz[4], px[4], py[4], pz[4];
    _mm256_store_pd( ox, ax );
    _mm256_store_pd( oy, ay );
    _mm256_store_pd( oz, az );
    _mm256_store_pd( px, cx );
    _mm256_store_pd( py, cy );
    _mm256_store_pd( pz, cz );
    vec3 ea( ox[0], oy[0], oz[0] ), ec( px[0], py[0], pz[0] );
    for( int k = 1; k < 4; ++k ) {
      const vec3 a( ox[k], oy[k], oz[k] ), c( px[k], py[k], pz[k] );
      if( dot( a, cross( wf, ea ) ) > 0 ) {
        ea = a;
      }
      if( dot( c, cross( wf, ec ) ) < 0 ) {
        ec = c;
      }
    }
    fp64 bn = 0, bd = 1; // L^2 = bn / bd
    for( const vec3 &e : { ea, ec } ) {
      const vec3 mm = cross( wf, e );
      const fp64 md = dot( mm, d ), mm2 = dot( mm, mm );
      if( mm2 - md * md > 0 && md * md * bd > bn * ( mm2 - md * md ) ) {
        bn = md * md;
        bd = mm2 - md * md;
      }
    }
    // Pass 3: the prune.
    static uint32 kept[1024];
    uint32        k  = 0;
    const __m256d vb = _mm256_set1_pd( bd ), vn = _mm256_set1_pd( bn * ( 1 - 1e-9 ) );
    for( uint32 i = 0; i < np; i += 4 ) {
      const __m256d z    = _mm256_load_pd( zz + i );
      const __m256d keep = _mm256_cmp_pd(
        _mm256_mul_pd( _mm256_load_pd( lat2 + i ), vb ), _mm256_mul_pd( vn, _mm256_mul_pd( z, z ) ),
        _CMP_GE_OQ
      );
      int bits = _mm256_movemask_pd( keep );
      while( bits ) {
        const int    b = CTZ( bits );
        const uint32 j = i + uint32( b );
        if( j < n ) {
          kept[k++] = j;
        }
        bits &= bits - 1;
      }
    }
    if( stop_after == 2 ) {
      f.normal = vec3( 0, 0, 0 );
      f.count  = 1;
      f.pts[0] = v0;
      return f;
    }
    if( k < 2 ) {
      f.normal = vec3( 0, 0, 0 );
      f.count  = 1;
      f.pts[0] = v0;
      return f;
    }
    // From here as fast_feature, on the kept points only.
    static vec3 w[1024];
    for( uint32 i = 0; i < k; ++i ) {
      w[i]    = wof( kept[i] );
      kept[i] = i;
      zz[i]   = -dot( w[i], d );
    }
    const vec3 u = cross( d, fabs( d.x ) < 0.9 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 ) );
    const vec3 v = cross( d, u );
    std::sort( kept, kept + k, [&]( uint32 a, uint32 b ) {
      const fp64 xa = dot( w[a], u ) * zz[b], xb = dot( w[b], u ) * zz[a];
      return xa < xb || ( xa == xb && dot( w[a], v ) * zz[b] < dot( w[b], v ) * zz[a] );
    } );
    auto turns = [&]( uint32 o, uint32 a, uint32 b ) {
      return -dot( w[o], cross( w[a], w[b] ) ) > 0;
    };
    static uint32 hh[2048];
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
    fp64 sn = -1, sd = 1;
    vec3 face_m = d;
    for( uint32 i = 0; i + 1 < c; ++i ) {
      const vec3 mm = cross( w[hh[i]], w[hh[i + 1]] );
      const fp64 md = dot( mm, d );
      if( md <= 0 ) {
        continue;
      }
      const fp64 mm2 = dot( mm, mm );
      if( md * md * sd > sn * mm2 ) {
        sn     = md * md;
        sd     = mm2;
        face_m = mm;
      }
    }
    if( sn < 0 || stop_after == 4 ) {
      f.normal = vec3( 0, 0, 0 );
      f.count  = 1;
      f.pts[0] = v0;
      return f;
    }
    face_m = unit( face_m );
    static vec3 on[1024];
    uint32      q = 0;
    on[q++]       = v0;
    for( uint32 i = 0; i < k; ++i ) {
      if( dot( face_m, w[i] ) >= -eps ) {
        on[q++] = v0 + w[i];
      }
    }
    f.normal = face_m;
    f.count  = corners( on, q, face_m, eps * size, f.pts );
    return f;
  }
  const char *const simd_name = "AVX";
#else
  // Without AVX the plain divide-free projection stands in, and the output says so.
  const char *const simd_name = "no AVX, the divide-free again";
#endif

  // The AVX version of fast_feature where there is one. pts: h's points as vec3.
  feature simd_or_fast_feature(
    const hull_data &h, const vec3 *pts, uint32 n, const vec3 &d, fp64 size
  ) {
#if defined( __AVX__ )
    (void)pts;
    return simd_feature( h, n, d, size );
#else
    return fast_feature( h, pts, n, d, size );
#endif
  }

  // The exact feature: make_hull_data's face whose normal is closest to d, cornered the same way.
  feature exact_feature( const hull_data &h, const vec3 &d, fp64 size ) {
    feature f;
    uint32  best = 0;
    fp64    most = -2;
    for( uint32 k = 0; k < h.face_count; ++k ) {
      const fp64 a = dot( h.normals[k], d );
      if( a > most ) {
        most = a;
        best = k;
      }
    }
    static vec3   in[1024];
    static uint32 ids[1 << 16];
    const uint32  n = geometric::helpers::hull_face( h, best, ids );
    for( uint32 k = 0; k < n; ++k ) {
      const uint32 i = ids[k];
      in[k]          = vec3( h.x[i], h.y[i], h.z[i] );
    }
    f.normal = h.normals[best];
    f.count  = corners( in, n, f.normal, 1e-9 * size * size, f.pts );
    return f;
  }

  bool same( const feature &a, const feature &b, fp64 eps ) {
    if( a.count != b.count || dot( a.normal, b.normal ) < 1 - 1e-12 ) {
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
    int         shape;
  };

  const kind kinds[] = {
    { "cube 12", 0 },     { "ball 50", 1 },  { "sphere 200", 2 }, { "box", 3 },
    { "box + faces", 4 }, { "prism 16", 5 }, { "cut box", 6 },
  };

  uint32 make_points( int shape, xor_shift::Rng32 &rng, vec3 *out ) {
    uint32     n = 0;
    const vec3 h( rng.drand( 0.3, 1.5 ), rng.drand( 0.3, 1.5 ), rng.drand( 0.3, 1.5 ) );
    switch( shape ) {
      case 0: {
        for( ; n < 12; ++n ) {
          out[n] = rnd( rng, 1 );
        }
      } break;
      case 1: {
        for( ; n < 50; ++n ) {
          out[n] = in_ball( rng );
        }
      } break;
      case 2: {
        for( ; n < 200; ++n ) {
          out[n] = random_unit( rng );
        }
      } break;
      case 3:
      case 4:
      case 6: {
        for( ; n < 8; ++n ) {
          out[n] = vec3( n & 1 ? h.x : -h.x, n & 2 ? h.y : -h.y, n & 4 ? h.z : -h.z );
        }
        if( shape == 4 ) { // points on the faces and inside
          for( int k = 0; k < 30; ++k ) {
            vec3 p = vec3( rng.drand( -h.x, h.x ), rng.drand( -h.y, h.y ), rng.drand( -h.z, h.z ) );
            const int axis      = k % 3;
            ( axis == 0 ? p.x :
              axis == 1 ? p.y :
                          p.z ) = ( k & 1 ? 1 : -1 ) * ( axis == 0 ? h.x :
                                                         axis == 1 ? h.y :
                                                                     h.z );
            out[n++]            = p;
          }
          for( int k = 0; k < 50; ++k ) {
            out[n++] =
              vec3( rng.drand( -h.x, h.x ), rng.drand( -h.y, h.y ), rng.drand( -h.z, h.z ) ) * 0.9;
          }
        }
        if( shape == 6 ) { // the +++ corner cut off
          const fp64 c = rng.drand( 0.3, 0.9 );
          out[7]       = vec3( h.x - 2 * h.x * c, h.y, h.z );
          out[n++]     = vec3( h.x, h.y - 2 * h.y * c, h.z );
          out[n++]     = vec3( h.x, h.y, h.z - 2 * h.z * c );
        }
      } break;
      case 5: {
        for( int k = 0; k < 16; ++k ) {
          const fp64 a = 6.283185307179586 * k / 16;
          out[n++]     = vec3( h.x * std::cos( a ), -h.y, h.x * std::sin( a ) );
          out[n++]     = vec3( h.x * std::cos( a ), h.y, h.x * std::sin( a ) );
        }
      } break;
    }
    const quat q = random_rotation( rng );
    for( uint32 i = 0; i < n; ++i ) {
      out[i] = rotate( out[i], q );
    }
    return n;
  }
} // namespace

int main( int argc, char **argv ) {
  const bool         small = argc > 1 && std::strcmp( argv[1], "small" ) == 0;
  const int          sets  = small ? 3 : 200;
  const int          dirs  = small ? 8 : 200;
  mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 );
  mem::growing_arena scratch( 1 << 20, 1 << 20, 1 << 28 );
  xor_shift::Rng32   rng( 2026 );
  static vec3        pts[1024], local[1024];

  std::printf(
    "Directions: random, and a face's normal tilted at random by up to 25 degrees (a resting\n"
    "contact). Same: the sampled face is the exact one (normal and corners); other: a face, not\n"
    "the closest; point: no face found. Out of %d directions per row.\n"
    "Calls: support calls per feature, mean; ns: per feature, mean, lower is better.\n\n",
    sets * dirs
  );
  std::printf(
    "%-12s %-7s | %6s %6s %6s %6s | %6s %6s %6s | %6s %7s %7s %7s %7s | %6s %5s\n", "kind", "dirs",
    "same", "other", "point", "capped", "p same", "other", "point", "calls", "exact", "sampled",
    "project", "pruned", "kept", "diff"
  );
  for( const kind &k : kinds ) {
    for( int mode = 0; mode < 2; ++mode ) {
      int  n_same = 0, n_other = 0, n_point = 0, n_capped = 0, p_same = 0, p_other = 0, p_point = 0;
      fp64 calls = 0, t_exact = 0, t_sampled = 0, t_proj = 0, t_prune = 0, t_fast = 0, t_simd = 0,
           kept_frac  = 0;
      int  prune_diff = 0, near_same = 0, fast_diff = 0, simd_diff = 0;
      fp64 worst_angle = 0, worst_gain = 0;
      for( int s = 0; s < sets; ++s ) {
        const uint32           n    = make_points( k.shape, rng, pts );
        const usize            mark = arena.pos();
        const hull_data_placed qb   = make_hull_data( pts, n, arena, scratch );
        const hull_data *const qh   = qb.hull;
        scratch.reset();
        for( uint32 i = 0; i < n; ++i ) {
          local[i] = pts[i] - qb.centroid;
        }
        fp64 size = 0;
        for( uint32 i = 0; i < n; ++i ) {
          size = fmax( size, len( local[i] ) );
        }
        points_hull ph;
        fill( ph, pts, n, qb.centroid );
        std::vector<vec3> ds( dirs );
        for( vec3 &d : ds ) {
          if( mode == 0 ) {
            d = random_unit( rng );
          } else {
            const vec3 m    = qh->normals[uint32( rng.drand( 0, qh->face_count - 1e-9 ) )];
            const vec3 axis = unit( cross( m, random_unit( rng ) ) );
            const fp64 a    = rng.drand( 0, 0.4363323129985824 ); // 25 degrees
            d = unit( rotate( m, quat( axis * std::sin( a / 2 ), std::cos( a / 2 ) ) ) );
          }
        }
        static feature ex[256], sa[256], pr[256], pp[256], fa[256], si[256];
        timer::Timer   clock;
        for( int i = 0; i < dirs; ++i ) {
          ex[i] = exact_feature( *qh, ds[i], size );
        }
        t_exact += clock.tick();
        for( int i = 0; i < dirs; ++i ) {
          sa[i] = sampled_feature( ph.data, local, n, ds[i], size, 0.5235987755982988, 8 );
        }
        t_sampled += clock.tick();
        for( int i = 0; i < dirs; ++i ) {
          pr[i] = projected_feature( ph.data, local, n, ds[i], size, false );
        }
        t_proj += clock.tick();
        const fp64 pruned_before = pruned;
        for( int i = 0; i < dirs; ++i ) {
          pp[i] = projected_feature( ph.data, local, n, ds[i], size, true );
        }
        t_prune += clock.tick();
        kept_frac += 1 - ( pruned - pruned_before ) / ( fp64( dirs ) * n );
        clock.tick();
        for( int i = 0; i < dirs; ++i ) {
          fa[i] = fast_feature( ph.data, local, n, ds[i], size );
        }
        t_fast += clock.tick();
        for( int i = 0; i < dirs; ++i ) {
          si[i] = simd_or_fast_feature( ph.data, local, n, ds[i], size );
        }
        t_simd += clock.tick();
        for( int i = 0; i < dirs; ++i ) {
          simd_diff +=
            !same( si[i], fa[i], 1e-9 * size ) && !( si[i].count == 1 && fa[i].count == 1 );
        }
        for( int i = 0; i < dirs; ++i ) {
          if( !same( fa[i], pp[i], 1e-9 * size ) && !( fa[i].count == 1 && pp[i].count == 1 ) ) {
            ++fast_diff;
            if( small ) {
              std::fprintf(
                stderr, "diff: counts %u %u, normal angle %.3g, pruned %s, fast %s\n", fa[i].count,
                pp[i].count, std::acos( fmin( 1.0, dot( fa[i].normal, pp[i].normal ) ) ),
                same( pp[i], ex[i], 1e-9 * size ) ? "exact" : "not exact",
                same( fa[i], ex[i], 1e-9 * size ) ? "exact" : "not exact"
              );
            }
          }
        }
        for( int i = 0; i < dirs; ++i ) {
          prune_diff +=
            !same( pp[i], pr[i], 1e-9 * size ) && !( pp[i].count == 1 && pr[i].count == 1 );
        }
        for( int i = 0; i < dirs; ++i ) {
          calls += sa[i].support_calls;
          n_capped += sa[i].capped;
          if( sa[i].count == 1 && sa[i].normal == vec3( 0, 0, 0 ) ) {
            ++n_point;
          } else if( same( sa[i], ex[i], 1e-9 * size ) ) {
            ++n_same;
          } else {
            ++n_other;
          }
          if( pr[i].count == 1 && pr[i].normal == vec3( 0, 0, 0 ) ) {
            ++p_point;
          } else if( same( pr[i], ex[i], 1e-9 * size ) ) {
            ++p_same;
          } else {
            ++p_other;
            // The angle between the found face and the closest one, and how much closer that is.
            const fp64 a = std::acos( fmin( 1.0, dot( pr[i].normal, ex[i].normal ) ) );
            worst_angle  = fmax( worst_angle, a );
            worst_gain   = fmax(
              worst_gain, std::acos( fmin( 1.0, dot( pr[i].normal, ds[i] ) ) ) -
                            std::acos( fmin( 1.0, dot( ex[i].normal, ds[i] ) ) )
            );
            near_same += a < 1e-6;
          }
        }
        arena.pop( arena.pos() - mark );
      }
      const fp64 total = fp64( sets ) * dirs;
      std::printf(
        "%-12s %-7s | %6d %6d %6d %6d | %6d %6d %6d | %6.1f %7.0f %7.0f %7.0f %7.0f | %5.1f%% "
        "%5d\n",
        k.name, mode == 0 ? "random" : "tilted", n_same, n_other, n_point, n_capped, p_same,
        p_other, p_point, calls / total, 1e9 * t_exact / total, 1e9 * t_sampled / total,
        1e9 * t_proj / total, 1e9 * t_prune / total, 100 * kept_frac / sets, prune_diff
      );
      std::printf(
        "%-12s %-7s   projected others: %d within 1e-6 rad of the closest face's normal; worst "
        "angle %.3f rad,\n"
        "                         the closest face nearer to the direction by at most %.4f rad\n",
        "", "", near_same, worst_angle, worst_gain
      );
      std::printf(
        "%-12s %-7s   divide-free: %.0f ns per feature, %d differing from the pruned projection; "
        "%s: %.0f ns, %d differing from the divide-free\n",
        "", "", 1e9 * t_fast / total, fast_diff, simd_name, 1e9 * t_simd / total, simd_diff
      );
    }
    std::fprintf( stderr, "%s done\n", k.name );
  }
  // Profile of the divide-free projection on tilted directions: ns per feature when cut off
  // after each stage, and the differences.
  std::printf(
    "\nThe projection (%s) by stage, tilted directions: ns per feature, cumulative; lower is "
    "better.\n"
    "support: v0; pass: w, z, furthest; bound: gift wrap + prune; hull: sort + 2D hull; face: the\n"
    "closest edge; rest: gather from the kept points + corners.\n\n%-12s | %8s %8s %8s %8s %8s "
    "%8s\n",
    simd_name, "kind", "support", "pass", "bound", "hull", "face", "rest"
  );
  for( const kind &k : kinds ) {
    const int         psets = small ? 3 : 100;
    std::vector<fp64> t( 6, 0.0 );
    for( int s = 0; s < psets; ++s ) {
      const uint32           n    = make_points( k.shape, rng, pts );
      const usize            mark = arena.pos();
      const hull_data_placed qb   = make_hull_data( pts, n, arena, scratch );
      const hull_data *const qh   = qb.hull;
      scratch.reset();
      fp64 size = 0;
      for( uint32 i = 0; i < n; ++i ) {
        local[i] = pts[i] - qb.centroid;
        size     = fmax( size, len( local[i] ) );
      }
      points_hull ph;
      fill( ph, pts, n, qb.centroid );
      std::vector<vec3> ds( dirs );
      for( vec3 &d : ds ) {
        const vec3 m    = qh->normals[uint32( rng.drand( 0, qh->face_count - 1e-9 ) )];
        const vec3 axis = unit( cross( m, random_unit( rng ) ) );
        const fp64 a    = rng.drand( 0, 0.4363323129985824 );
        d               = unit( rotate( m, quat( axis * std::sin( a / 2 ), std::cos( a / 2 ) ) ) );
      }
      for( int stage = 0; stage < 6; ++stage ) {
        stop_after       = stage < 5 ? stage : 99;
        fp64         acc = 0;
        timer::Timer clock;
        for( int rep = 0; rep < 3; ++rep ) {
          for( int i = 0; i < dirs; ++i ) {
            acc += simd_or_fast_feature( ph.data, local, n, ds[i], size ).pts[0].x;
          }
        }
        t[stage] += clock.tick() / ( 3.0 * dirs );
        if( acc == 12345 ) {
          std::printf( "!" );
        }
      }
      stop_after = 99;
      arena.pop( arena.pos() - mark );
    }
    std::printf( "%-12s |", k.name );
    for( int stage = 0; stage < 6; ++stage ) {
      std::printf( " %8.0f", 1e9 * t[stage] / psets );
    }
    std::printf( "\n" );
  }
  return 0;
}
