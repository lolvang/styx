// A lean Quickhull for hull adjacency (collision plan step 9): the thesis EPA's structure
// (triangles in one array, each with its three neighbours) plus Quickhull's outside-point lists,
// no face merging, and only what the queries need as output: the hull's vertices, each vertex's
// neighbours, and the exact centre. Against make_hull_data: build cost, memory, and whether the
// result is a sound hull.
//
// The build:
//
//   1. A starting tetrahedron from the extreme points; every other point goes on the outside list
//      of the first face it lies above (by more than eps), or is dropped as inside.
//   2. Take a face with points outside; its furthest point is the eye. The faces the eye sees
//      (above by more than eps) are found by a walk over the neighbour links from that face; the
//      edges between seen and unseen faces are the horizon.
//   3. One new triangle per horizon edge, joined to the unseen face across that edge and to its
//      two new neighbours (looked up by vertex, so the walk's order doesn't matter).
//   4. The seen faces' outside points go to the first new face they lie above, or are dropped.
//
// eps is 3 x 2^-52 x ( max |x| + max |y| + max |z| ), the usual floor for a plane test. Points
// within eps of the hull may be dropped; the checks allow for that. Flat faces stay split in
// triangles: their diagonals become extra vertex neighbours, which hill climbing and the ring
// projection don't mind.
//
// Checks per hull: every input point lies below every face (within a tolerance); every edge is
// convex (the neighbour's far vertex lies below the face); links are symmetric; V - E + F = 2.
// Then hill climbing over the adjacency against the full scan, cold (from the first vertex) and
// warm (directions turning 2 degrees per step, from the previous answer).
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
  vec3 unit( const vec3 &v ) { return v / len( v ); }

  struct face {
    uint32 v[3];   // counter-clockwise seen from outside
    uint32 adj[3]; // adj[i]: the face across the edge v[i] -> v[( i + 1 ) % 3]
    vec3   n;      // outward, length 1
    fp64   off;    // dot( n, p ) == off on the face
    int32  head;   // the first outside point, -1 if none
    int32  furthest;
    fp64   furthest_dist;
    bool   alive;
    uint32 visit; // the build step that last looked at it
  };

  struct lean_hull {
    std::vector<face>   faces;
    std::vector<int32>  next;  // per point: the next point on its face's outside list
    std::vector<uint32> first; // per point + 1: its neighbours are nbr[first[p] .. first[p + 1])
    std::vector<uint32> nbr;
    std::vector<uint32> verts; // the hull's vertices
    vec3                centroid;
    uint32              alive_faces;
    bool                ok; // false: the build gave up (flat input or a broken horizon)
    std::size_t         bytes;
  };

  fp64 above( const face &f, const vec3 &p ) { return dot( f.n, p ) - f.off; }

#if defined( PHASES )
  static fp64 phase[6] = {};
#define PHASE( i ) phase[i] += phase_clock.tick()
#else
#define PHASE( i )
#endif

  void set_plane( face &f, const vec3 *pts ) {
    const vec3 a = pts[f.v[0]], b = pts[f.v[1]], c = pts[f.v[2]];
    f.n   = unit( cross( b - a, c - a ) );
    f.off = dot( f.n, a );
  }

  void add_outside( lean_hull &h, uint32 fi, uint32 p, fp64 d ) {
    face &f   = h.faces[fi];
    h.next[p] = f.head;
    f.head    = int32( p );
    if( f.furthest < 0 || d > f.furthest_dist ) {
      f.furthest      = int32( p );
      f.furthest_dist = d;
    }
  }

  void build( const vec3 *pts, uint32 n, lean_hull &h ) {
    h.faces.clear();
    h.next.assign( n, -1 );
    h.ok          = false;
    h.alive_faces = 0;
#if defined( PHASES )
    timer::Timer phase_clock;
#endif
    fp64 mx = 0, my = 0, mz = 0;
    for( uint32 i = 0; i < n; ++i ) {
      mx = fmax( mx, fabs( pts[i].x ) );
      my = fmax( my, fabs( pts[i].y ) );
      mz = fmax( mz, fabs( pts[i].z ) );
    }
    const fp64 eps = 3 * 2.220446049250313e-16 * ( mx + my + mz );
    // The starting tetrahedron: the two most distant of the six axis extremes, the point
    // furthest from their line, the point furthest from that plane.
    uint32 ext[6] = { 0, 0, 0, 0, 0, 0 };
    for( uint32 i = 1; i < n; ++i ) {
      for( int a = 0; a < 3; ++a ) {
        const fp64  c  = a == 0 ? pts[i].x : a == 1 ? pts[i].y : pts[i].z;
        const vec3 &lo = pts[ext[2 * a]], &hi = pts[ext[2 * a + 1]];
        if( c < ( a == 0 ? lo.x : a == 1 ? lo.y : lo.z ) ) {
          ext[2 * a] = i;
        }
        if( c > ( a == 0 ? hi.x : a == 1 ? hi.y : hi.z ) ) {
          ext[2 * a + 1] = i;
        }
      }
    }
    uint32 i0 = 0, i1 = 0;
    fp64   best = -1;
    for( int a = 0; a < 6; ++a ) {
      for( int b = a + 1; b < 6; ++b ) {
        const fp64 d = len( pts[ext[a]] - pts[ext[b]] );
        if( d > best ) {
          best = d;
          i0   = ext[a];
          i1   = ext[b];
        }
      }
    }
    const vec3 e  = pts[i1] - pts[i0];
    uint32     i2 = i0;
    best          = -1;
    for( uint32 i = 0; i < n; ++i ) {
      const fp64 d = len( cross( pts[i] - pts[i0], e ) );
      if( d > best ) {
        best = d;
        i2   = i;
      }
    }
    const vec3 pn = cross( e, pts[i2] - pts[i0] );
    uint32     i3 = i0;
    best          = -1;
    for( uint32 i = 0; i < n; ++i ) {
      const fp64 d = fabs( dot( pts[i] - pts[i0], pn ) );
      if( d > best ) {
        best = d;
        i3   = i;
      }
    }
    if( best <= eps * len( pn ) ) {
      return; // flat (or less): not handled here
    }
    if( dot( pts[i3] - pts[i0], pn ) > 0 ) {
      std::swap( i1, i2 ); // make i0, i1, i2 counter-clockwise seen from away from i3
    }
    const uint32 tv[4][3] = { { i0, i1, i2 }, { i0, i3, i1 }, { i1, i3, i2 }, { i2, i3, i0 } };
    for( int k = 0; k < 4; ++k ) {
      face f;
      std::memcpy( f.v, tv[k], sizeof( f.v ) );
      f.head     = -1;
      f.furthest = -1;
      f.alive    = true;
      f.visit    = 0;
      set_plane( f, pts );
      h.faces.push_back( f );
    }
    // Links: find each edge's twin by brute force among the four.
    for( uint32 a = 0; a < 4; ++a ) {
      for( int i = 0; i < 3; ++i ) {
        const uint32 p = h.faces[a].v[i], q = h.faces[a].v[( i + 1 ) % 3];
        for( uint32 b = 0; b < 4; ++b ) {
          for( int j = 0; j < 3; ++j ) {
            if( h.faces[b].v[j] == q && h.faces[b].v[( j + 1 ) % 3] == p ) {
              h.faces[a].adj[i] = b;
            }
          }
        }
      }
    }
    for( uint32 i = 0; i < n; ++i ) {
      if( i == i0 || i == i1 || i == i2 || i == i3 ) {
        continue;
      }
      for( uint32 fi = 0; fi < 4; ++fi ) {
        const fp64 d = above( h.faces[fi], pts[i] );
        if( d > eps ) {
          add_outside( h, fi, i, d );
          break;
        }
      }
    }

    PHASE( 0 );
    // The expansion.
    static std::vector<uint32> seen, stack, horizon_f, created, gathered;
    static std::vector<int32>  by_a; // per point: the new face whose first vertex it is
    static std::vector<uint32> horizon_e;
    by_a.assign( n, -1 );
    uint32 step = 0;
    for( uint32 fi = 0; fi < h.faces.size(); ++fi ) {
      if( !h.faces[fi].alive || h.faces[fi].head < 0 ) {
        continue;
      }
      ++step;
      const uint32 eye = uint32( h.faces[fi].furthest );
      const vec3  &ep  = pts[eye];
      // The seen faces and the horizon, by a walk from fi.
      seen.clear();
      horizon_f.clear();
      horizon_e.clear();
      stack.clear();
      stack.push_back( fi );
      h.faces[fi].visit = step;
      seen.push_back( fi );
      while( !stack.empty() ) {
        const uint32 c = stack.back();
        stack.pop_back();
        for( int i = 0; i < 3; ++i ) {
          const uint32 nb = h.faces[c].adj[i];
          if( h.faces[nb].visit == step ) {
            continue; // seen already (an unseen neighbour is never marked)
          }
          if( above( h.faces[nb], ep ) > eps ) {
            h.faces[nb].visit = step;
            seen.push_back( nb );
            stack.push_back( nb );
          } else {
            horizon_f.push_back( c );
            horizon_e.push_back( uint32( i ) );
          }
        }
      }
      PHASE( 1 );
      // New faces, one per horizon edge: ( b, a, eye ) for the seen face's edge a -> b.
      created.clear();
      for( std::size_t k = 0; k < horizon_f.size(); ++k ) {
        const face  &s = h.faces[horizon_f[k]];
        const uint32 i = horizon_e[k];
        const uint32 a = s.v[i], b = s.v[( i + 1 ) % 3];
        const uint32 nb = s.adj[i];
        face         f;
        f.v[0]     = a;
        f.v[1]     = b;
        f.v[2]     = eye;
        f.adj[0]   = nb;
        f.head     = -1;
        f.furthest = -1;
        f.alive    = true;
        f.visit    = 0;
        set_plane( f, pts );
        const uint32 ni = uint32( h.faces.size() );
        h.faces.push_back( f );
        face &u = h.faces[nb];
        for( int j = 0; j < 3; ++j ) {
          if( u.v[j] == b && u.v[( j + 1 ) % 3] == a ) {
            u.adj[j] = ni;
          }
        }
        if(
          by_a[a] >= 0 && h.faces[uint32( by_a[a] )].alive &&
          h.faces[uint32( by_a[a] )].visit == step + 1
        ) {
          return; // a vertex twice on the horizon: not a simple loop
        }
        by_a[a]              = int32( ni );
        h.faces.back().visit = step + 1; // marks this step's new faces for the lookup
        created.push_back( ni );
      }
      // Join the new faces: the face across b -> eye starts at b.
      for( const uint32 ni : created ) {
        face       &f  = h.faces[ni];
        const int32 nx = by_a[f.v[1]];
        if( nx < 0 || h.faces[uint32( nx )].visit != step + 1 ) {
          return; // the horizon doesn't close
        }
        f.adj[1]                     = uint32( nx );
        h.faces[uint32( nx )].adj[2] = ni;
      }
      PHASE( 2 );
      ++step; // new faces now carry an old step number
      // The seen faces' outside points go to the new faces.
      gathered.clear();
      for( const uint32 s : seen ) {
        for( int32 p = h.faces[s].head; p >= 0; p = h.next[uint32( p )] ) {
          if( uint32( p ) != eye ) {
            gathered.push_back( uint32( p ) );
          }
        }
        h.faces[s].alive = false;
        h.faces[s].head  = -1;
      }
      PHASE( 3 );
      // The new faces' planes packed together, so the test reads one small array.
      static fp64  pl[4 * 4096];
      const uint32 nc = uint32( created.size() );
      for( uint32 c = 0; c < nc; ++c ) {
        const face &f = h.faces[created[c]];
        pl[4 * c]     = f.n.x;
        pl[4 * c + 1] = f.n.y;
        pl[4 * c + 2] = f.n.z;
        pl[4 * c + 3] = f.off;
      }
      for( const uint32 p : gathered ) {
        const vec3 q = pts[p];
        for( uint32 c = 0; c < nc; ++c ) {
          const fp64 d =
            pl[4 * c] * q.x + pl[4 * c + 1] * q.y + pl[4 * c + 2] * q.z - pl[4 * c + 3];
          if( d > eps ) {
            add_outside( h, created[c], p, d );
            break;
          }
        }
      }
      PHASE( 4 );
    }

    // The output: vertices, their neighbours, the centre.
    static std::vector<uint32> count;
    count.assign( n + 1, 0 );
    h.verts.clear();
    vec3 o( 0, 0, 0 );
    o = ( pts[i0] + pts[i1] + pts[i2] + pts[i3] ) / 4;
    vec3 moment( 0, 0, 0 );
    fp64 volume = 0;
    for( const face &f : h.faces ) {
      if( !f.alive ) {
        continue;
      }
      ++h.alive_faces;
      for( int i = 0; i < 3; ++i ) {
        ++count[f.v[i] + 1];
      }
      const vec3 a = pts[f.v[0]] - o, b = pts[f.v[1]] - o, c = pts[f.v[2]] - o;
      const fp64 v = dot( a, cross( b, c ) );
      volume += v;
      moment += ( a + b + c ) * v;
    }
    h.centroid = o + moment / ( 4 * volume );
    h.first.assign( n + 1, 0 );
    for( uint32 i = 0; i < n; ++i ) {
      h.first[i + 1] = h.first[i] + count[i + 1];
      if( count[i + 1] > 0 ) {
        h.verts.push_back( i );
      }
    }
    h.nbr.assign( h.first[n], 0 );
    static std::vector<uint32> fill;
    fill.assign( h.first.begin(), h.first.end() - 1 );
    for( const face &f : h.faces ) {
      if( f.alive ) {
        for( int i = 0; i < 3; ++i ) {
          h.nbr[fill[f.v[i]]++] = f.v[( i + 1 ) % 3]; // each edge once per direction
        }
      }
    }
    h.bytes = h.faces.size() * sizeof( face ) + h.next.size() * sizeof( int32 ) +
              ( h.first.size() + h.nbr.size() + h.verts.size() ) * sizeof( uint32 );
    h.ok    = true;
  }

  static int  bad_link = 0, bad_convex = 0, bad_point = 0, bad_euler = 0;
  static fp64 worst_convex = 0, worst_point = 0;

  // Soundness: points below faces, convex edges, symmetric links, Euler.
  int check( const lean_hull &h, const vec3 *pts, uint32 n, fp64 tol ) {
    int bad = 0;
    for( uint32 fi = 0; fi < h.faces.size(); ++fi ) {
      const face &f = h.faces[fi];
      if( !f.alive ) {
        continue;
      }
      for( int i = 0; i < 3; ++i ) {
        const face &g    = h.faces[f.adj[i]];
        bool        back = false;
        for( int j = 0; j < 3; ++j ) {
          back = back ||
                 ( g.adj[j] == fi && g.v[j] == f.v[( i + 1 ) % 3] && g.v[( j + 1 ) % 3] == f.v[i] );
        }
        bad += !g.alive || !back;
        bad_link += !g.alive || !back;
        // convex: g's vertex off the shared edge lies below f
        for( int j = 0; j < 3; ++j ) {
          if( g.v[j] != f.v[i] && g.v[j] != f.v[( i + 1 ) % 3] ) {
            bad += above( f, pts[g.v[j]] ) > tol;
            bad_convex += above( f, pts[g.v[j]] ) > tol;
            worst_convex = fmax( worst_convex, above( f, pts[g.v[j]] ) );
          }
        }
      }
    }
    for( uint32 i = 0; i < n; ++i ) {
      for( const face &f : h.faces ) {
        if( f.alive ) {
          worst_point = fmax( worst_point, above( f, pts[i] ) );
        }
        if( f.alive && above( f, pts[i] ) > tol ) {
          ++bad_point; // a sliver plane's rounding; the output keeps no planes
          break;
        }
      }
    }
    const int64 v = int64( h.verts.size() ), fcount = int64( h.alive_faces ), e = 3 * fcount / 2;
    bad += v - e + fcount != 2;
    bad_euler += v - e + fcount != 2;
    return bad;
  }

  uint32 hill( const lean_hull &h, const vec3 *pts, uint32 start, const vec3 &d, uint32 &steps ) {
    uint32 v    = start;
    fp64   best = dot( pts[v], d );
    for( ;; ) {
      uint32 to = v;
      for( uint32 k = h.first[v]; k < h.first[v + 1]; ++k ) {
        const fp64 x = dot( pts[h.nbr[k]], d );
        if( x > best ) {
          best = x;
          to   = h.nbr[k];
        }
      }
      if( to == v ) {
        return v;
      }
      v = to;
      ++steps;
    }
  }

  static int  stop_after = 99; // unused here: kept so fast_feature reads as in hull_features
  static fp64 pruned     = 0;

  vec3 support( const hull_data &h, const vec3 &d ) {
    return geometric::helpers::hull_support( h, d );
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


  // The feature for d from the support vertex v0's neighbours alone. The edges from v0 form a
  // pointed cone (every w = p - v0 has w.d <= 0); its facets are the faces round v0. They are
  // found by gift wrapping round the apex, divide-free: from an extreme edge o, the next edge b
  // has every other w on the inner side of the plane ( w_o, w_b ), whose normal cross( w_o, w_b )
  // is the face's outward normal. The face whose normal is closest to d is the feature's plane;
  // its polygon is the facet's three vertices plus every vertex on that plane reached from them
  // over edges (flat faces are split into triangles in the lean hull, so one facet of the cone
  // may be only part of the face).
  feature ring_feature( const lean_hull &h, const vec3 *pts, uint32 v0, const vec3 &d, fp64 size ) {
    feature    f;
    const fp64 eps  = 1e-9 * size;
    f.support_calls = 0;
    f.capped        = false;
    const vec3   p0 = pts[v0];
    const uint32 lo = h.first[v0], k = h.first[v0 + 1] - lo;
    static vec3  w[4096];
    for( uint32 i = 0; i < k; ++i ) {
      w[i] = pts[h.nbr[lo + i]] - p0;
    }
    // The extreme edge to start from: the largest angle from -d, by z^2 / |w|^2 smallest.
    uint32 o = 0;
    for( uint32 i = 1; i < k; ++i ) {
      const fp64 zi = dot( w[i], d ), zo = dot( w[o], d );
      if( zi * zi * dot( w[o], w[o] ) < zo * zo * dot( w[i], w[i] ) ) {
        o = i;
      }
    }
    const uint32 start = o;
    vec3         best_m( 0, 0, 0 );
    fp64         best = -1;
    uint32       bo = 0, bb = 0; // the chosen facet's two edges
    for( uint32 guard = 0; guard <= k; ++guard ) {
      uint32 b = o == 0 ? 1 : 0;
      for( uint32 c = 0; c < k; ++c ) {
        if( c == o || c == b ) {
          continue;
        }
        const vec3 m = cross( w[o], w[b] );
        const fp64 s = dot( m, w[c] );
        // c outside the plane, or on it (to 1e-12 of |m| |w_c|, squared) and further round: take it
        const fp64 tol2 = 1e-24 * dot( m, m ) * dot( w[c], w[c] );
        if( ( s > 0 && s * s > tol2 ) || ( s * s <= tol2 && dot( cross( w[b], w[c] ), m ) > 0 ) ) {
          b = c;
        }
      }
      const vec3 m  = cross( w[o], w[b] );
      const fp64 md = dot( m, d ) / len( m );
      if( md > best ) {
        best   = md;
        best_m = m;
        bo     = o;
        bb     = b;
      }
      o = b;
      if( o == start ) {
        break;
      }
    }
    const vec3 n = unit( best_m );
    // The face's polygon: flood from v0 over vertices on the plane.
    static uint32 face_v[4096];
    static vec3   face_p[4096];
    // seeded with the facet's own vertices: a sliver's plane may miss them by more than eps
    uint32 fc = 3;
    face_v[0] = v0;
    face_v[1] = h.nbr[lo + bo];
    face_v[2] = h.nbr[lo + bb];
    for( uint32 i = 0; i < fc; ++i ) {
      const uint32 v = face_v[i];
      for( uint32 j = h.first[v]; j < h.first[v + 1]; ++j ) {
        const uint32 u = h.nbr[j];
        if( fabs( dot( n, pts[u] - p0 ) ) > eps ) {
          continue;
        }
        bool known = false;
        for( uint32 x = 0; x < fc && !known; ++x ) {
          known = face_v[x] == u;
        }
        if( !known ) {
          face_v[fc++] = u;
        }
      }
    }
    for( uint32 i = 0; i < fc; ++i ) {
      face_p[i] = pts[face_v[i]];
    }
    f.normal = n;
    f.count  = corners( face_p, fc, n, eps, f.pts );
    return f;
  }

  // Start tables: the support vertex for a few fixed directions, chosen per query from d alone.
  // Octants: the signs of d. 26 directions: each component of d as -, 0 or + with the threshold
  // sin( 22.5 degrees ); a unit d always has a component above it, so index 13 never occurs.
  uint32 octant( const vec3 &d ) {
    return ( d.x < 0 ? 4u : 0u ) + ( d.y < 0 ? 2u : 0u ) + ( d.z < 0 ? 1u : 0u );
  }

  uint32 cell26( const vec3 &d ) {
    const fp64 t  = 0.3826834323650898;
    const int  sx = ( d.x > t ) - ( d.x < -t ), sy = ( d.y > t ) - ( d.y < -t ),
               sz = ( d.z > t ) - ( d.z < -t );
    return uint32( 9 * ( sx + 1 ) + 3 * ( sy + 1 ) + ( sz + 1 ) );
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
    uint32      n;
  };

  const kind kinds[] = {
    { "box", 0, 8 },
    { "box + faces", 1, 88 },
    { "grid 10^3", 2, 1000 },
    { "prism 64", 3, 128 },
    { "cube 200", 4, 200 },
    { "ball 1000", 5, 1000 },
    { "ball 5000", 5, 5000 },
    { "sphere 50", 6, 50 },
    { "sphere 200", 6, 200 },
    { "sphere 1000", 6, 1000 },
    { "sphere 5000", 6, 5000 },
    { "jitter 1000", 7, 1000 },
  };

  uint32 make_points( const kind &k, xor_shift::Rng32 &rng, vec3 *out ) {
    const vec3 h( rng.drand( 0.3, 1.5 ), rng.drand( 0.3, 1.5 ), rng.drand( 0.3, 1.5 ) );
    uint32     n = 0;
    switch( k.shape ) {
      case 0:
      case 1: {
        for( ; n < 8; ++n ) {
          out[n] = vec3( n & 1 ? h.x : -h.x, n & 2 ? h.y : -h.y, n & 4 ? h.z : -h.z );
        }
        if( k.shape == 1 ) { // points on the faces and inside
          for( int j = 0; j < 30; ++j ) {
            vec3 p = vec3( rng.drand( -h.x, h.x ), rng.drand( -h.y, h.y ), rng.drand( -h.z, h.z ) );
            const int axis      = j % 3;
            ( axis == 0 ? p.x :
              axis == 1 ? p.y :
                          p.z ) = ( j & 1 ? 1 : -1 ) * ( axis == 0 ? h.x :
                                                         axis == 1 ? h.y :
                                                                     h.z );
            out[n++]            = p;
          }
          for( int j = 0; j < 50; ++j ) {
            out[n++] =
              vec3( rng.drand( -h.x, h.x ), rng.drand( -h.y, h.y ), rng.drand( -h.z, h.z ) ) * 0.9;
          }
        }
      } break;
      case 2: { // a 10 x 10 x 10 lattice: every face full of coplanar points
        for( int x = 0; x < 10; ++x ) {
          for( int y = 0; y < 10; ++y ) {
            for( int z = 0; z < 10; ++z ) {
              out[n++] = vec3( ( x - 4.5 ) * h.x, ( y - 4.5 ) * h.y, ( z - 4.5 ) * h.z ) * 0.2;
            }
          }
        }
      } break;
      case 3: {
        for( uint32 j = 0; j < k.n / 2; ++j ) {
          const fp64 a = 6.283185307179586 * j / ( k.n / 2 );
          out[n++]     = vec3( h.x * std::cos( a ), -h.y, h.x * std::sin( a ) );
          out[n++]     = vec3( h.x * std::cos( a ), h.y, h.x * std::sin( a ) );
        }
      } break;
      case 4: {
        for( ; n < k.n; ++n ) {
          out[n] = rnd( rng, 1 );
        }
      } break;
      case 5: {
        for( ; n < k.n; ++n ) {
          out[n] = in_ball( rng );
        }
      } break;
      case 6: {
        for( ; n < k.n; ++n ) {
          out[n] = random_unit( rng );
        }
      } break;
      case 7: { // 500 points on a sphere, each twice, the copy moved by 1e-10
        for( ; n < k.n; n += 2 ) {
          out[n]     = random_unit( rng );
          out[n + 1] = out[n] + rnd( rng, 1e-10 );
        }
      } break;
    }
    if( k.shape != 2 ) {
      const quat q = random_rotation( rng );
      for( uint32 i = 0; i < n; ++i ) {
        out[i] = rotate( out[i], q );
      }
    }
    return n;
  }
} // namespace

int main( int argc, char **argv ) {
  const bool         small = argc > 1 && std::strcmp( argv[1], "small" ) == 0;
  const int          sets  = small ? 2 : 50;
  const int          dirs  = small ? 32 : 1000;
  mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 );
  xor_shift::Rng32   rng( 2026 );
  static vec3        pts[8192];
  static lean_hull   h;
  static char        starts[16][160], feats[16][160];
  int                kind_index = 0;

  std::printf(
    "v: hull vertices, make_hull_data / lean; build: ns per hull, mean, lower is better;\n"
    "memory: make_hull_data's scratch high-water mark / the lean build's arrays (mean), bytes per "
    "point;\n"
    "failed: lean builds that gave up; unsound: hulls failing a check; centre: worst |lean - "
    "exact| / size.\n"
    "Support, ns per call, mean: the full SIMD scan of all points, hill climbing cold (from the "
    "first\n"
    "vertex) and warm (directions turning 2 degrees per step); steps: mean moves per climb;\n"
    "wrong: climbs whose furthest distance falls short of the scan's by more than 1e-12 of the "
    "size.\n\n"
  );
  std::printf(
    "%-12s %5s | %11s | %8s %8s | %9s | %4s %4s | %8s | %6s %6s %6s | %5s %5s | %5s\n", "kind", "n",
    "v qh/lean", "qh", "lean", "mem qh/l", "fail", "uns", "centre", "scan", "cold", "warm", "st c",
    "st w", "wrong"
  );
  for( const kind &k : kinds ) {
    fp64 sum_vq = 0, sum_vl = 0, t_qh = 0, t_lean = 0, mem_qh = 0, mem_l = 0, worst_c = 0;
    fp64 t_scan = 0, t_cold = 0, t_warm = 0, st_cold = 0, st_warm = 0, miss_q = 0, miss_l = 0;
    fp64 r_scan = 0, r_first = 0, r_oct = 0, r_26 = 0, rs_first = 0, rs_oct = 0, rs_26 = 0;
    fp64 f_full = 0, f_ring = 0, f_corners = 0;
    int  diff_full = 0, diff_qh = 0;
    int  failed = 0, unsound = 0, wrong = 0, built = 0;
    mem::growing_arena scratch( 1 << 20, 1 << 20, 1 << 28 ); // fresh per kind: its high-water mark
                                                             // is this kind's
    for( int s = 0; s < sets; ++s ) {
      const uint32      n = make_points( k, rng, pts );
      timer::Timer      clock;
      const std::size_t mark = arena.pos();
      const hull_data  *qh   = make_hull_data( pts, n, arena, scratch );
      t_qh += clock.tick();
      mem_qh = fp64( scratch.high_water() ) / n;
      scratch.reset();
      clock.tick();
      build( pts, n, h );
      t_lean += clock.tick();
      sum_vq += qh->vertex_count;
      if( !h.ok ) {
        ++failed;
        arena.pop( arena.pos() - mark );
        continue;
      }
      ++built;
      sum_vl += fp64( h.verts.size() );
      mem_l += fp64( h.bytes ) / n;
      fp64 size = 0;
      for( uint32 i = 0; i < n; ++i ) {
        size = fmax( size, len( pts[i] - qh->centroid ) );
      }
      unsound += check( h, pts, n, 1e-10 * size ) > 0;
      worst_c = fmax( worst_c, len( h.centroid - qh->centroid ) / size );
      // How far outside the kept vertices' hull an input point lies, by support over random
      // directions: the most any direction's furthest input point beats its furthest vertex.
      for( int i = 0; i < 2000; ++i ) {
        const vec3 d  = random_unit( rng );
        fp64       ma = -1e300, ml = -1e300, mq = -1e300;
        for( uint32 j = 0; j < n; ++j ) {
          ma = fmax( ma, dot( pts[j], d ) );
        }
        for( const uint32 v : h.verts ) {
          ml = fmax( ml, dot( pts[v], d ) );
        }
        for( uint32 j = 0; j < qh->vertex_count; ++j ) {
          mq = fmax( mq, dot( vec3( qh->x[j], qh->y[j], qh->z[j] ) + qh->centroid, d ) );
        }
        miss_l = fmax( miss_l, ( ma - ml ) / size );
        miss_q = fmax( miss_q, ( ma - mq ) / size );
      }

      // Support: the scan, cold and warm climbs.
      std::vector<fp64> xs( ( n + 3 ) & ~3u ), ys( xs.size() ), zs( xs.size() );
      for( std::size_t i = 0; i < xs.size(); ++i ) {
        const vec3 p = pts[i < n ? i : 0];
        xs[i]        = p.x;
        ys[i]        = p.y;
        zs[i]        = p.z;
      }
      hull_data all    = hull_data{};
      all.x            = xs.data();
      all.y            = ys.data();
      all.z            = zs.data();
      all.vertex_count = n;
      all.padded_count = uint32( xs.size() );
      std::vector<vec3> ds( dirs );
      const vec3        axis = random_unit( rng );
      vec3              d    = unit( cross( axis, random_unit( rng ) ) );
      const quat turn( axis * std::sin( 0.0174532925 ), std::cos( 0.0174532925 ) ); // 2 degrees
      for( int i = 0; i < dirs; ++i ) {
        ds[i] = d;
        d     = unit( rotate( d, turn ) + random_unit( rng ) * 0.01 );
      }
      static vec3   sc[4096];
      static uint32 cold[4096], warm[4096];
      fp64          acc = 0;
      clock.tick();
      for( int i = 0; i < dirs; ++i ) {
        sc[i] = geometric::helpers::hull_support( all, ds[i] );
      }
      t_scan += clock.tick();
      uint32 steps = 0;
      for( int i = 0; i < dirs; ++i ) {
        cold[i] = hill( h, pts, h.verts[0], ds[i], steps );
      }
      t_cold += clock.tick();
      st_cold += fp64( steps ) / dirs;
      steps       = 0;
      uint32 prev = h.verts[0];
      for( int i = 0; i < dirs; ++i ) {
        warm[i] = prev = hill( h, pts, prev, ds[i], steps );
      }
      t_warm += clock.tick();
      st_warm += fp64( steps ) / dirs;
      for( int i = 0; i < dirs; ++i ) {
        const fp64 m = dot( sc[i], ds[i] );
        wrong += dot( pts[cold[i]], ds[i] ) < m - 1e-12 * size;
        wrong += dot( pts[warm[i]], ds[i] ) < m - 1e-12 * size;
        acc += sc[i].x + cold[i] + warm[i];
      }
      // Start tables on random directions (no warm start): built from the support scan.
      uint32 t8[8], t26[27] = {};
      for( uint32 f = 0; f < 8; ++f ) {
        const vec3 c( f & 4 ? -1 : 1, f & 2 ? -1 : 1, f & 1 ? -1 : 1 );
        t8[f] = hill( h, pts, h.verts[0], c, steps ); // the climb's answer is the support vertex
      }
      for( int x = -1; x <= 1; ++x ) {
        for( int y = -1; y <= 1; ++y ) {
          for( int z = -1; z <= 1; ++z ) {
            if( x != 0 || y != 0 || z != 0 ) {
              t26[9 * ( x + 1 ) + 3 * ( y + 1 ) + ( z + 1 )] =
                hill( h, pts, h.verts[0], vec3( x, y, z ), steps );
            }
          }
        }
      }
      for( int i = 0; i < dirs; ++i ) {
        ds[i] = random_unit( rng );
      }
      static uint32 r1[4096], r8[4096], r26[4096];
      clock.tick();
      for( int i = 0; i < dirs; ++i ) {
        sc[i] = geometric::helpers::hull_support( all, ds[i] );
      }
      r_scan += clock.tick();
      steps = 0;
      for( int i = 0; i < dirs; ++i ) {
        r1[i] = hill( h, pts, h.verts[0], ds[i], steps );
      }
      r_first += clock.tick();
      rs_first += fp64( steps ) / dirs;
      steps = 0;
      for( int i = 0; i < dirs; ++i ) {
        r8[i] = hill( h, pts, t8[octant( ds[i] )], ds[i], steps );
      }
      r_oct += clock.tick();
      rs_oct += fp64( steps ) / dirs;
      steps = 0;
      for( int i = 0; i < dirs; ++i ) {
        r26[i] = hill( h, pts, t26[cell26( ds[i] )], ds[i], steps );
      }
      r_26 += clock.tick();
      rs_26 += fp64( steps ) / dirs;
      // Features on directions tilted up to 25 degrees from a face normal: the projection over
      // all points against the support vertex's ring (climb from the 26-direction table).
      static vec3 td[4096];
      for( int i = 0; i < dirs; ++i ) {
        const vec3 m    = qh->normals[uint32( rng.drand( 0, qh->face_count - 1e-9 ) )];
        const vec3 axis = unit( cross( m, random_unit( rng ) ) );
        const fp64 a    = rng.drand( 0, 0.4363323129985824 );
        td[i]           = unit( rotate( m, quat( axis * std::sin( a / 2 ), std::cos( a / 2 ) ) ) );
      }
      static feature ffull[4096], fring[4096];
      clock.tick();
      for( int i = 0; i < dirs; ++i ) {
        ffull[i] = fast_feature( all, pts, n, td[i], size );
      }
      f_full += clock.tick();
      for( int i = 0; i < dirs; ++i ) {
        const uint32 v0 = hill( h, pts, t26[cell26( td[i] )], td[i], steps );
        fring[i]        = ring_feature( h, pts, v0, td[i], size );
      }
      f_ring += clock.tick();
      for( int i = 0; i < dirs; ++i ) {
        diff_full += !same( ffull[i], fring[i], 1e-9 * size );
        f_corners += fring[i].count;
        // make_hull_data's face round the same vertex closest to d
        const uint32 v0 = hill( h, pts, t26[cell26( td[i] )], td[i], steps );
        // the nearest vertex: where a point is doubled, the builders may keep different copies
        uint32 qv = 0;
        fp64   qd = 1e300;
        for( uint32 u = 0; u < qh->vertex_count; ++u ) {
          const fp64 x = len( vec3( qh->x[u], qh->y[u], qh->z[u] ) + qh->centroid - pts[v0] );
          if( x < qd ) {
            qd = x;
            qv = u;
          }
        }
        uint32 bf = 0;
        fp64   bd = -2;
        for( uint32 fi = 0; fi < qh->face_count; ++fi ) {
          for( uint32 j = qh->face_first[fi]; j < qh->face_first[fi + 1]; ++j ) {
            if( qh->face_vertices[j] == qv && dot( qh->normals[fi], td[i] ) > bd ) {
              bd = dot( qh->normals[fi], td[i] );
              bf = fi;
            }
          }
        }
        static vec3 fp_[4096];
        uint32      c = 0;
        for( uint32 j = qh->face_first[bf]; j < qh->face_first[bf + 1]; ++j ) {
          const uint32 u = qh->face_vertices[j];
          fp_[c++]       = vec3( qh->x[u], qh->y[u], qh->z[u] ) + qh->centroid;
        }
        feature ref;
        ref.normal = qh->normals[bf];
        ref.count  = corners( fp_, c, ref.normal, 1e-9 * size, ref.pts );
        diff_qh += !same( ref, fring[i], 1e-9 * size );
        acc += ffull[i].pts[0].x + fring[i].pts[0].x;
      }
      for( int i = 0; i < dirs; ++i ) {
        const fp64 m = dot( sc[i], ds[i] );
        wrong += dot( pts[r1[i]], ds[i] ) < m - 1e-12 * size;
        wrong += dot( pts[r8[i]], ds[i] ) < m - 1e-12 * size;
        wrong += dot( pts[r26[i]], ds[i] ) < m - 1e-12 * size;
        acc += r1[i] + r8[i] + r26[i] + sc[i].x;
      }
      if( acc == 12345 ) {
        std::printf( "!" );
      }
      arena.pop( arena.pos() - mark );
    }
    const fp64 b = built > 0 ? built : 1, q = b * dirs;
    std::printf(
      "%-12s %5u | %5.0f %5.0f | %8.0f %8.0f | %4.0f %4.0f | %4d %4d | %8.1e | %6.1f %6.1f %6.1f | "
      "%5.1f %5.1f | %5d\n",
      k.name, k.n, sum_vq / sets, sum_vl / b, 1e9 * t_qh / sets, 1e9 * t_lean / sets, mem_qh,
      mem_l / b, failed, unsound, worst_c, 1e9 * t_scan / q, 1e9 * t_cold / q, 1e9 * t_warm / q,
      st_cold / b, st_warm / b, wrong
    );
    std::snprintf(
      starts[kind_index++], 160, "%-12s %5u | %6.1f %6.1f %6.1f %6.1f | %5.1f %5.1f %5.1f\n",
      k.name, k.n, 1e9 * r_scan / q, 1e9 * r_first / q, 1e9 * r_oct / q, 1e9 * r_26 / q,
      rs_first / b, rs_oct / b, rs_26 / b
    );
    std::snprintf(
      feats[kind_index - 1], 160, "%-12s %5u | %8.0f %8.0f | %6.1f | %6d %6d\n", k.name, k.n,
      1e9 * f_full / q, 1e9 * f_ring / q, f_corners / q, diff_full, diff_qh
    );
#if defined( PHASES )
    std::fprintf(
      stderr,
      "  phases, ns per hull: start and output %.0f walk %.0f faces %.0f gather %.0f assign %.0f, "
      "unused %.0f\n",
      1e9 * phase[0] / sets, 1e9 * phase[1] / sets, 1e9 * phase[2] / sets, 1e9 * phase[3] / sets,
      1e9 * phase[4] / sets, 1e9 * phase[5] / sets
    );
    std::memset( phase, 0, sizeof( phase ) );
#endif
    std::fprintf(
      stderr,
      "%s done; outside the vertices' hull: quickhull %.1e lean %.1e; links %d convex %d (worst "
      "%.1e) points %d (worst %.1e) euler %d\n",
      k.name, miss_q, miss_l, bad_link, bad_convex, worst_convex, bad_point, worst_point, bad_euler
    );
    bad_link = bad_convex = bad_point = bad_euler = 0;
    worst_convex = worst_point = 0;
  }
  std::printf(
    "\nSupport on random directions (no warm start), ns per call, mean, lower is better: the full "
    "SIMD\n"
    "scan, and hill climbing from the first vertex, from an octant table (8 entries, by the signs "
    "of d)\n"
    "and from a 26-direction table; steps: mean moves per climb. Counted in wrong above.\n\n"
  );
  std::printf(
    "%-12s %5s | %6s %6s %6s %6s | %5s %5s %5s\n", "kind", "n", "scan", "first", "oct", "26",
    "st 1", "st 8", "st 26"
  );
  for( int i = 0; i < kind_index; ++i ) {
    std::printf( "%s", starts[i] );
  }
  std::printf(
    "\nFeatures on directions tilted up to 25 degrees from a face normal, ns per call, mean, lower "
    "is\n"
    "better: the divide-free projection over all points (hull_features) against the support "
    "vertex's\n"
    "ring (climb from the 26-direction table, gift wrap round it, flood the face); corners: mean "
    "per\n"
    "feature from the ring; differing: ring features unlike the full projection's, and unlike\n"
    "make_hull_data's face round the same vertex closest to d.\n\n"
  );
  std::printf(
    "%-12s %5s | %8s %8s | %6s | %6s %6s\n", "kind", "n", "full", "ring", "corn", "d full", "d qh"
  );
  for( int i = 0; i < kind_index; ++i ) {
    std::printf( "%s", feats[i] );
  }
  return 0;
}
