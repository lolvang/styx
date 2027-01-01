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
// Run with "small" for a quick smoke run. Run with "build" to only build hulls, for a profiler
// (any sampling profiler): "build [qh|lean|both] [kind]" builds each kind's
// point sets over and over for about half a second per builder, kinds whose name contains [kind]
// only, and prints ns per build. No checks run, so the samples are the builders'. A fourth
// argument "simd" makes the lean build reassign outside points 4 planes at a time, branch-free,
// and "batch" 4 points at a time across the gathered points; "small simd", "batch" and so on run
// the checks with them.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#if defined( QH_PHASES )
#include "../../src/types/types.h"

#include "../../src/os/os.h"

// The library's hook for the time of Quickhull's phases (src/geometric/helpers/hooks.inl).
static double      quickhull_ticks[7] = {};
static styx::int64 quickhull_at       = 0;
static void        quickhull_phase( unsigned phase ) {
  const styx::int64 now = styx::os::ticks();
  quickhull_ticks[phase] += double( now - quickhull_at );
  quickhull_at = now;
}
#define STYX_HOOK_QUICKHULL_PHASE( phase ) quickhull_phase( phase )
#endif

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;

namespace {
  vec3 unit( const vec3 &v ) { return v / len( v ); }

  struct face {
    uint32         v[3];   // counter-clockwise seen from outside
    uint32         adj[3]; // adj[i]: the face across the edge v[i] -> v[( i + 1 ) % 3]
    vec3           n;      // outward, length 1
    fp64           off;    // dot( n, p ) == off on the face
    int32          head;   // the first outside point, -1 if none
    int32          furthest;
    struct opoint *bucket; // "bucket" mode: the outside points, bcount of them, in the pool
    uint32         bcount;
    fp64           furthest_dist;
    bool           alive;
    uint32         visit; // the build step that last looked at it
  };

  struct lean_hull {
    std::vector<face>  faces;
    std::vector<int32> next; // per point: the next point on its face's outside list
    // The output, self-contained like make_hull_data's: the vertices' coordinates relative to the
    // centroid as x, y and z arrays padded to 4 (padding repeats vertex 0), and their neighbours
    // by vertex number: vertex v's are vnbr[vfirst[v] .. vfirst[v + 1]). verts[v] is the input
    // point it came from.
    std::vector<fp64>   vx, vy, vz;
    std::vector<uint32> vfirst, vnbr;
    std::vector<uint32> verts;
    // The same adjacency by input point, for the checks and the support tests (input_view, not
    // part of the build): point p's neighbours are nbr[first[p] .. first[p + 1]).
    std::vector<uint32> first;
    std::vector<uint32> nbr;
    vec3                centroid;
    uint32              alive_faces;
    bool                ok; // false: the build gave up (flat input or a broken horizon)
    usize               bytes;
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

  // The reassignment of outside points to the new faces: 0 tests the planes one by one and stops
  // at the first the point is above (a branch per plane), 1 tests 4 planes at a time (above_4) and
  // keeps the first hit from a bit mask (one branch per point), with a branch-free furthest-point
  // update ("simd"). 2 tests 4 points at a time against each plane, across the gathered points
  // held as x, y and z arrays ("batch", first_plane_above). 3 keeps each face's outside points,
  // coordinates copied, in one contiguous bucket ("bucket", distribute), tested as in 1.
  int reassign_mode = 0;

  // An outside point in a face's bucket: its coordinates copied, so gathering and testing read
  // the bucket in order instead of the input at scattered indices.
  struct opoint {
    fp64   x, y, z;
    uint32 i; // its index in the input
    uint32 pad;
  };

  // "bucket" mode (3): each face's outside points lie together in this arena instead of on a
  // linked list through h.next. Buckets of dead faces are abandoned; the arena is reset per build.
  mem::growing_arena bucket_pool( 1 << 20, 1 << 20, 1 << 30 );

  // Per build step, summed for the "build" mode's report: the points gathered from the seen faces
  // and the new faces they are tested against.
  fp64 stat_steps = 0, stat_gathered = 0, stat_planes = 0;

  // Which of 4 planes (normal x, y, z and offset arrays, aligned to 32) the point lies above by
  // more than eps, plane k as bit k: in one AVX register, or one plane after another without AVX.
  STYX_FORCE_INLINE uint32 above_4(
    const fp64 *nx, const fp64 *ny, const fp64 *nz, const fp64 *off, fp64 x, fp64 y, fp64 z,
    fp64 eps
  ) {
#if defined( VECMATH_HAS_AVX )
    __m256d d = _mm256_mul_pd( _mm256_load_pd( nx ), _mm256_set1_pd( x ) );
    d         = _mm256_add_pd( d, _mm256_mul_pd( _mm256_load_pd( ny ), _mm256_set1_pd( y ) ) );
    d         = _mm256_add_pd( d, _mm256_mul_pd( _mm256_load_pd( nz ), _mm256_set1_pd( z ) ) );
    d         = _mm256_sub_pd( d, _mm256_load_pd( off ) );
    return uint32( _mm256_movemask_pd( _mm256_cmp_pd( d, _mm256_set1_pd( eps ), _CMP_GT_OQ ) ) );
#else
    uint32 bits = 0;
    for( uint32 k = 0; k < 4; ++k ) {
      const fp64 d = nx[k] * x + ny[k] * y + nz[k] * z - off[k];
      bits |= uint32( d > eps ) << k;
    }
    return bits;
#endif
  }

  // A batch operation, a candidate for a future batch API: for each of `count` points (x, y and z
  // arrays, count padded to 4), the first of `planes` planes (normal x, y, z and offset arrays)
  // it lies above by more than eps, or -1, and its distance above that plane. Four points at a
  // time: the arithmetic in vec4, the "first" kept with a compare and a blend, as vec4 has no
  // masks. A group stops testing planes once its 4 points all have one.
  void first_plane_above(
    const fp64 *x, const fp64 *y, const fp64 *z, uint32 count, const fp64 *nx, const fp64 *ny,
    const fp64 *nz, const fp64 *off, uint32 planes, fp64 eps, int32 *plane_out, fp64 *dist_out
  ) {
#if defined( VECMATH_HAS_AVX )
    const __m256d e    = _mm256_set1_pd( eps );
    const __m256d none = _mm256_set1_pd( -1 );
    for( uint32 i = 0; i < count; i += 4 ) {
      const vec4 px( _mm256_load_pd( x + i ) ), py( _mm256_load_pd( y + i ) ),
        pz( _mm256_load_pd( z + i ) );
      __m256d found = none; // the plane's index as a double, -1 while none
      __m256d dist  = _mm256_setzero_pd();
      for( uint32 c = 0; c < planes; ++c ) {
        const vec4 d =
          px * vec4( nx[c] ) + py * vec4( ny[c] ) + pz * vec4( nz[c] ) - vec4( off[c] );
        const __m256d open = _mm256_cmp_pd( found, _mm256_setzero_pd(), _CMP_LT_OQ );
        const __m256d hit  = _mm256_and_pd( _mm256_cmp_pd( d.s, e, _CMP_GT_OQ ), open );
        found              = _mm256_blendv_pd( found, _mm256_set1_pd( fp64( c ) ), hit );
        dist               = _mm256_blendv_pd( dist, d.s, hit );
        if( _mm256_movemask_pd( _mm256_cmp_pd( found, _mm256_setzero_pd(), _CMP_LT_OQ ) ) == 0 ) {
          break;
        }
      }
      alignas( 32 ) fp64 f[4];
      _mm256_store_pd( f, found );
      _mm256_store_pd( dist_out + i, dist );
      for( int k = 0; k < 4; ++k ) {
        plane_out[i + k] = int32( f[k] );
      }
    }
#else
    for( uint32 i = 0; i < count; ++i ) {
      plane_out[i] = -1;
      dist_out[i]  = 0;
      for( uint32 c = 0; c < planes; ++c ) {
        const fp64 d = x[i] * nx[c] + y[i] * ny[c] + z[i] * nz[c] - off[c];
        if( d > eps ) {
          plane_out[i] = int32( c );
          dist_out[i]  = d;
          break;
        }
      }
    }
#endif
  }

  void add_outside_select( lean_hull &h, uint32 fi, uint32 p, fp64 d ) {
    face      &f      = h.faces[fi];
    const bool better = f.furthest < 0 || d > f.furthest_dist;
    h.next[p]         = f.head;
    f.head            = int32( p );
    f.furthest        = better ? int32( p ) : f.furthest;
    f.furthest_dist   = better ? d : f.furthest_dist;
  }

  // "bucket" mode: each of `count` points goes to the first of the faces it lies above by more
  // than eps (4 faces at a time, above_4), then each face gets one contiguous bucket in the pool,
  // filled in order, with its furthest point.
  // Where distribute reads its points: a gathered bucket array, or the input itself for the first
  // pass (no copy; the starting tetrahedron's 4 points are skipped).
  struct bucket_source {
    const opoint *p;
    bool          get( uint32 i, opoint &out ) const {
      out = p[i];
      return true;
    }
  };

  struct input_source {
    const vec3 *pts;
    uint32      skip[4];
    bool        get( uint32 i, opoint &out ) const {
      out = { pts[i].x, pts[i].y, pts[i].z, i, 0 };
      return i != skip[0] && i != skip[1] && i != skip[2] && i != skip[3];
    }
  };

  template <class Source>
  void distribute(
    lean_hull &h, const Source &src, uint32 count, const uint32 *faces, uint32 nf, fp64 eps
  ) {
    static int32              sel[8192];
    static uint32             cnt[4096], pos[4096];
    alignas( 32 ) static fp64 px[4096 + 4], py[4096 + 4], pz[4096 + 4], po[4096 + 4];
    const uint32              ng = ( nf + 3 ) / 4;
    for( uint32 c = 0; c < 4 * ng; ++c ) {
      const bool real = c < nf;
      px[c]           = real ? h.faces[faces[c]].n.x : 0;
      py[c]           = real ? h.faces[faces[c]].n.y : 0;
      pz[c]           = real ? h.faces[faces[c]].n.z : 0;
      po[c]           = real ? h.faces[faces[c]].off : 1e300;
    }
    for( uint32 c = 0; c < nf; ++c ) {
      cnt[c] = 0;
    }
    for( uint32 i = 0; i < count; ++i ) {
      opoint q;
      if( !src.get( i, q ) ) {
        sel[i] = -1;
        continue;
      }
      // Every group tested and the masks combined, no early exit: a step has about 5 new faces,
      // 2 groups. More than 64 faces (rare) fall back to stopping at the first hit.
      int32 c = -1;
      if( ng <= 16 ) {
        uint64 bits = 0;
        for( uint32 g = 0; g < ng; ++g ) {
          const uint32 at = 4 * g;
          bits |= uint64( above_4( px + at, py + at, pz + at, po + at, q.x, q.y, q.z, eps ) ) << at;
        }
        c = bits != 0 ? int32( CTZ( bits ) ) : -1;
      } else {
        for( uint32 g = 0; g < ng; ++g ) {
          const uint32 at = 4 * g;
          const uint32 m  = above_4( px + at, py + at, pz + at, po + at, q.x, q.y, q.z, eps );
          if( m != 0 ) {
            c = int32( at + uint32( CTZ( m ) ) );
            break;
          }
        }
      }
      sel[i] = c;
      cnt[c < 0 ? 0 : c] += c < 0 ? 0 : 1;
    }
    // One push for all the new buckets, carved in face order.
    uint32 total = 0;
    for( uint32 c = 0; c < nf; ++c ) {
      total += cnt[c];
    }
    // The buckets and furthest points are kept in small local arrays while filling, and written
    // to the faces once at the end.
    static opoint *bucket[4096];
    static int32   far_i[4096];
    static fp64    far_d[4096];
    opoint        *base = total > 0 ? bucket_pool.push_array<opoint>( total ) : nullptr;
    for( uint32 c = 0; c < nf; ++c ) {
      bucket[c] = base;
      base += cnt[c];
      far_i[c] = -1;
      far_d[c] = -1e300;
      pos[c]   = 0;
    }
    for( uint32 i = 0; i < count; ++i ) {
      const int32 c = sel[i];
      if( c < 0 ) {
        continue;
      }
      opoint q;
      src.get( i, q );
      bucket[c][pos[c]++] = q;
      const fp64 d        = px[c] * q.x + py[c] * q.y + pz[c] * q.z - po[c];
      const bool better   = d > far_d[c];
      far_i[c]            = better ? int32( q.i ) : far_i[c];
      far_d[c]            = better ? d : far_d[c];
    }
    for( uint32 c = 0; c < nf; ++c ) {
      face &f         = h.faces[faces[c]];
      f.bcount        = cnt[c];
      f.bucket        = cnt[c] > 0 ? bucket[c] : nullptr;
      f.head          = cnt[c] > 0 ? 0 : -1;
      f.furthest      = far_i[c];
      f.furthest_dist = far_d[c];
    }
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
    // Buckets pay from about 128 input points; below that their per-step setup costs more than
    // the linked lists' scattered reads (measured with "build lean ... bucket").
    const bool buckets = reassign_mode == 3 && n >= 128;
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
      f.bucket   = nullptr;
      f.bcount   = 0;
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
    if( buckets ) {
      bucket_pool.reset();
      const uint32       first4[4] = { 0, 1, 2, 3 };
      const input_source in        = { pts, { i0, i1, i2, i3 } };
      distribute( h, in, n, first4, 4, eps );
    } else {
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
      for( usize k = 0; k < horizon_f.size(); ++k ) {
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
        f.bucket   = nullptr;
        f.bcount   = 0;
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
      static opoint gathered_o[8192];
      uint32        go = 0;
      if( buckets ) {
        for( const uint32 s : seen ) {
          face &f = h.faces[s];
          for( uint32 k = 0; k < f.bcount; ++k ) {
            gathered_o[go] = f.bucket[k];
            go += f.bucket[k].i != eye ? 1 : 0;
          }
          f.alive  = false;
          f.head   = -1;
          f.bcount = 0;
        }
      } else {
        for( const uint32 s : seen ) {
          for( int32 p = h.faces[s].head; p >= 0; p = h.next[uint32( p )] ) {
            if( uint32( p ) != eye ) {
              gathered.push_back( uint32( p ) );
            }
          }
          h.faces[s].alive = false;
          h.faces[s].head  = -1;
        }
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
      stat_steps += 1;
      stat_gathered += fp64( buckets ? go : uint32( gathered.size() ) );
      stat_planes += fp64( nc );
      if( buckets ) {
        distribute( h, bucket_source{ gathered_o }, go, created.data(), nc, eps );
      } else if( reassign_mode == 2 ) {
        // The gathered points as x, y and z arrays padded to 4 (the padding repeats a point; its
        // results are ignored), the planes as arrays, then one batch call.
        alignas( 32 ) static fp64 gx[8192 + 4], gy[8192 + 4], gz[8192 + 4], gd[8192 + 4];
        alignas( 32 ) static fp64 qx[4096], qy[4096], qz[4096], qo[4096];
        static int32              gf[8192 + 4];
        const uint32              ng = uint32( gathered.size() );
        const uint32              np = ( ng + 3 ) & ~3u;
        for( uint32 i = 0; i < np; ++i ) {
          const vec3 q = pts[gathered[i < ng ? i : 0]];
          gx[i]        = q.x;
          gy[i]        = q.y;
          gz[i]        = q.z;
        }
        for( uint32 c = 0; c < nc; ++c ) {
          qx[c] = pl[4 * c];
          qy[c] = pl[4 * c + 1];
          qz[c] = pl[4 * c + 2];
          qo[c] = pl[4 * c + 3];
        }
        if( ng > 0 ) {
          first_plane_above( gx, gy, gz, np, qx, qy, qz, qo, nc, eps, gf, gd );
        }
        for( uint32 i = 0; i < ng; ++i ) {
          if( gf[i] >= 0 ) {
            add_outside_select( h, created[uint32( gf[i] )], gathered[i], gd[i] );
          }
        }
      } else if( reassign_mode == 1 && nc <= 64 ) {
        // The planes as x, y, z and offset arrays padded to 4; a padding plane (normal 0, offset
        // huge) is never above anything.
        alignas( 32 ) static fp64 px[64], py[64], pz[64], po[64];
        const uint32              ng = ( nc + 3 ) / 4;
        for( uint32 c = 0; c < 4 * ng; ++c ) {
          px[c] = c < nc ? pl[4 * c] : 0;
          py[c] = c < nc ? pl[4 * c + 1] : 0;
          pz[c] = c < nc ? pl[4 * c + 2] : 0;
          po[c] = c < nc ? pl[4 * c + 3] : 1e300;
        }
        for( const uint32 p : gathered ) {
          const vec3 q    = pts[p];
          uint64     bits = 0;
          for( uint32 g = 0; g < ng; ++g ) {
            const uint32 at = 4 * g;
            bits |= uint64( above_4( px + at, py + at, pz + at, po + at, q.x, q.y, q.z, eps ) )
                    << at;
          }
          if( bits != 0 ) {
            const uint32 c = uint32( CTZ( bits ) );
            const fp64   d = px[c] * q.x + py[c] * q.y + pz[c] * q.z - po[c];
            add_outside_select( h, created[c], p, d );
          }
        }
      } else {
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
    // The vertices, numbered in input order, and their coordinates copied.
    static std::vector<uint32> number;
    number.assign( n, 0 );
    h.verts.clear();
    for( uint32 i = 0; i < n; ++i ) {
      if( count[i + 1] > 0 ) {
        number[i] = uint32( h.verts.size() );
        h.verts.push_back( i );
      }
    }
    const uint32 nv     = uint32( h.verts.size() );
    const uint32 padded = ( nv + 3 ) & ~3u;
    h.vx.resize( padded );
    h.vy.resize( padded );
    h.vz.resize( padded );
    for( uint32 v = 0; v < padded; ++v ) {
      const vec3 q = pts[h.verts[v < nv ? v : 0]] - h.centroid;
      h.vx[v]      = q.x;
      h.vy[v]      = q.y;
      h.vz[v]      = q.z;
    }
    h.vfirst.assign( nv + 1, 0 );
    for( uint32 v = 0; v < nv; ++v ) {
      h.vfirst[v + 1] = h.vfirst[v] + count[h.verts[v] + 1];
    }
    h.vnbr.assign( h.vfirst[nv], 0 );
    static std::vector<uint32> fill;
    fill.assign( h.vfirst.begin(), h.vfirst.end() - 1 );
    for( const face &f : h.faces ) {
      if( f.alive ) {
        for( int i = 0; i < 3; ++i ) {
          h.vnbr[fill[number[f.v[i]]]++] = number[f.v[( i + 1 ) % 3]]; // each edge once per way
        }
      }
    }
    h.bytes = h.faces.size() * sizeof( face ) + h.next.size() * sizeof( int32 ) +
              3 * padded * sizeof( fp64 ) +
              ( h.vfirst.size() + h.vnbr.size() + nv ) * sizeof( uint32 );
    h.ok    = true;
  }

  // The adjacency by input point, from the compact output, for the code that reads the input
  // through it (the checks, hill climbing, the ring features).
  void input_view( lean_hull &h, uint32 n ) {
    const uint32 nv = uint32( h.verts.size() );
    h.first.assign( n + 1, 0 );
    for( uint32 v = 0; v < nv; ++v ) {
      h.first[h.verts[v] + 1] = h.vfirst[v + 1] - h.vfirst[v];
    }
    for( uint32 i = 0; i < n; ++i ) {
      h.first[i + 1] += h.first[i];
    }
    h.nbr.assign( h.first[n], 0 );
    for( uint32 v = 0; v < nv; ++v ) {
      const uint32 p = h.verts[v];
      for( uint32 k = h.vfirst[v]; k < h.vfirst[v + 1]; ++k ) {
        h.nbr[h.first[p] + ( k - h.vfirst[v] )] = h.verts[h.vnbr[k]];
      }
    }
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
    { "ellipsoid 100", 8, 100 },
    { "ellipsoid 2000", 8, 2000 },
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
      case 8: { // on an ellipsoid with axes 1, h.y / h.x and 4 h.z / h.x: all on the hull
        for( ; n < k.n; ++n ) {
          const vec3 u = random_unit( rng );
          out[n]       = vec3( u.x, u.y * h.y / h.x, u.z * 4 * h.z / h.x );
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
  // The "build" mode: hull builds only, for a profiler.
  int builds_only( int argc, char **argv ) {
    const char *which  = argc > 2 ? argv[2] : "both";
    const char *filter = argc > 3 ? argv[3] : "";
    // argv[4] "none" or "some": make_hull_data's interior hint (default unknown).
    const geometric::hull_interior hint =
      argc > 4 && std::strcmp( argv[4], "none" ) == 0 ? geometric::hull_interior_none :
      argc > 4 && std::strcmp( argv[4], "some" ) == 0 ? geometric::hull_interior_some :
                                                        geometric::hull_interior_unknown;
    const bool         do_qh = std::strcmp( which, "lean" ) != 0;
    const bool         do_l  = std::strcmp( which, "qh" ) != 0;
    constexpr int      sets  = 20;
    mem::growing_arena points( 1 << 20, 1 << 20, 1 << 28 );
    mem::growing_arena out( 1 << 20, 1 << 20, 1 << 28 );
    mem::growing_arena scratch( 1 << 20, 1 << 20, 1 << 28 );
    xor_shift::Rng32   rng( 2026 );
    static lean_hull   h;
    std::printf(
      "ns per build, mean, lower is better; per lean build step: steps per build, points gathered "
      "and new faces, mean\n%-12s %5s | %10s %10s | %6s %8s %6s\n",
      "kind", "n", "qh", "lean", "steps", "gathered", "faces"
    );
    for( const kind &k : kinds ) {
      if( std::strstr( k.name, filter ) == nullptr ) {
        continue;
      }
      points.reset();
      stat_steps = stat_gathered = stat_planes = 0;
      vec3  *set[sets];
      uint32 count[sets];
      for( int s = 0; s < sets; ++s ) {
        set[s]   = points.push_array<vec3>( 8192 );
        count[s] = make_points( k, rng, set[s] );
      }
      fp64 ns[2] = { 0, 0 };
      for( int b = 0; b < 2; ++b ) {
        if( b == 0 ? !do_qh : !do_l ) {
          continue;
        }
#if defined( QH_PHASES )
        for( int i = 0; i < 7; ++i ) {
          quickhull_ticks[i] = 0;
        }
#endif
        timer::Timer clock;
        fp64         spent = 0;
        long         built = 0;
        while( spent < 0.5 ) {
          for( int s = 0; s < sets; ++s ) {
            if( b == 0 ) {
              const hull_data *qh = make_hull_data( set[s], count[s], out, scratch, hint ).hull;
              keep_value( fp64( qh->vertex_count ) );
              out.reset();
              scratch.reset();
            } else {
              build( set[s], count[s], h );
              keep_value( fp64( h.ok ) );
            }
          }
          built += sets;
          spent += clock.tick();
        }
        ns[b] = 1e9 * spent / fp64( built );
#if defined( QH_PHASES )
        if( b == 0 ) {
          // make_hull_data's parts, ns per build (compiled with QH_PHASES): setup, the
          // extremes and the first tetrahedron, adding the extremes, the first hand-out, the steps,
          // merging, writing (with the start table).
          const fp64 per = 1e9 * os::tick_seconds() / fp64( built );
          std::printf( "  phases:" );
          for( int i = 1; i < 7; ++i ) {
            std::printf( " %9.0f", quickhull_ticks[i] * per );
            quickhull_ticks[i] = 0;
          }
          std::printf( "\n" );
        }
#endif
      }
      // One more lean build, counted alone, for the per-step numbers.
      stat_steps = stat_gathered = stat_planes = 0;
      if( do_l ) {
        build( set[0], count[0], h );
      }
      const fp64 st = stat_steps;
      std::printf(
        "%-12s %5u | %10.0f %10.0f | %6.0f %8.1f %6.1f\n", k.name, k.n, ns[0], ns[1], st,
        st > 0 ? stat_gathered / st : 0.0, st > 0 ? stat_planes / st : 0.0
      );
      std::fflush( stdout );
    }
    return 0;
  }

  // ---- The "filter" mode: how much a pruning pass catches and costs --------------------------

  // A plane, unit normal, as 4 numbers: dot( normal, p ) - offset is p's distance above it.
  struct filter_plane {
    vec3 normal;
    fp64 offset;
  };

  filter_plane plane_of( const vec3 &a, const vec3 &b, const vec3 &c, const vec3 &inner ) {
    vec3 m = norm( cross( b - a, c - a ) );
    if( dot( m, inner - a ) > 0 ) {
      m = -m;
    }
    return filter_plane{ m, dot( m, a ) };
  }

  // What every method shares: the 14 extremes, the tolerance and a tetrahedron from them, as
  // make_hull_data's broad phase picks it. False when the extremes are flat.
  struct filter_start {
    uint32 extreme[26];
    uint32 unique;
    uint32 corner[4];
    fp64   eps;
  };

  bool filter_begin( const vec3 *p, uint32 n, filter_start &st ) {
    using geometric::helpers::qh_pairs;
    const batch::direction_extremes_res found = batch::direction_extremes( p, n, qh_pairs );
    for( int k = 0; k < qh_pairs; ++k ) {
      st.extreme[k]            = found.along[k];
      st.extreme[qh_pairs + k] = found.against[k];
    }
    const fp64 mx = fmax( fabs( p[st.extreme[2]].x ), fabs( p[st.extreme[qh_pairs + 2]].x ) );
    const fp64 my = fmax( fabs( p[st.extreme[1]].y ), fabs( p[st.extreme[qh_pairs + 1]].y ) );
    const fp64 mz = fmax( fabs( p[st.extreme[0]].z ), fabs( p[st.extreme[qh_pairs]].z ) );
    st.eps        = 3 * ( mx + my + mz ) * DBL_EPSILON;
    st.unique     = 0;
    for( int a = 0; a < 2 * qh_pairs; ++a ) {
      bool seen = false;
      for( uint32 b = 0; b < st.unique; ++b ) {
        seen = seen || st.extreme[b] == st.extreme[a];
      }
      if( !seen ) {
        st.extreme[st.unique++] = st.extreme[a];
      }
    }
    const uint32 *e    = st.extreme;
    fp64          best = -1;
    for( uint32 a = 0; a < st.unique; ++a ) {
      for( uint32 b = a + 1; b < st.unique; ++b ) {
        const fp64 d = len_sqr( p[e[a]] - p[e[b]] );
        if( d > best ) {
          best         = d;
          st.corner[0] = e[a];
          st.corner[1] = e[b];
        }
      }
    }
    const vec3 a = p[st.corner[0]], u = norm( p[st.corner[1]] - a );
    best = -1;
    for( uint32 k = 0; k < st.unique; ++k ) {
      const vec3 d = p[e[k]] - a;
      const fp64 l = len_sqr( d - u * dot( d, u ) );
      if( l > best ) {
        best         = l;
        st.corner[2] = e[k];
      }
    }
    const vec3 nrm = norm( cross( p[st.corner[1]] - a, p[st.corner[2]] - a ) );
    best           = -1;
    for( uint32 k = 0; k < st.unique; ++k ) {
      const fp64 h = fabs( dot( p[e[k]] - a, nrm ) );
      if( h > best ) {
        best         = h;
        st.corner[3] = e[k];
      }
    }
    return best > st.eps;
  }

  // The tetrahedron's 4 faces (face f leaves out corner f), packed one lane per face.
  void tetra_planes( const vec3 *p, const filter_start &st, filter_plane *f ) {
    const uint32 *c = st.corner;
    for( int k = 0; k < 4; ++k ) {
      const uint32 a = c[( k + 1 ) & 3], b = c[( k + 2 ) & 3], d = c[( k + 3 ) & 3];
      f[k] = plane_of( p[a], p[b], p[d], p[c[k]] );
    }
  }

  // The idea under review (9-idea-review.md) as a filter, limited to `levels` levels of caps:
  // the tetrahedron from the 14 extremes, then each face's region (every point above its plane,
  // so a point can be in several) is split by the face's cap, the tetrahedron of the face and
  // its furthest point. A point below the cap's three new planes is inside the hull and
  // dropped; the rest go to each new face they are above, the next level's regions. At the
  // last level the regions' points are kept. A point is kept when some region kept it and none
  // dropped it. Exact as a filter at any depth: every drop is inside a tetrahedron of input
  // points. Survivors are copied to `kept`.
  struct region_point {
    fp64   x, y, z;
    uint32 index, pad;
  };

  struct region_stats {
    uint64 tests;   // point-plane tests, for the cost per level
    uint64 regions; // regions split (fast recursion)
  };

  void filter_region(
    const vec3 *p, const region_point *pts, uint32 count, uint32 a, uint32 b, uint32 c, uint32 apex,
    int levels, bool adaptive, fp64 eps, uint8 *state, mem::arena_ref scratch, region_stats &rs
  ) {
    if( levels == 0 ) {
      for( uint32 i = 0; i < count; ++i ) {
        state[pts[i].index] |= 2;
      }
      return;
    }
    state[apex] |= 2; // a corner of the caps: kept, as it is not handed on
    // The cap's three new faces (a, b, apex), (b, c, apex), (c, a, apex), each with the
    // triangle's third corner inside.
    const uint32 tri[3][3] = { { a, b, c }, { b, c, a }, { c, a, b } };
    filter_plane f[3];
    for( int j = 0; j < 3; ++j ) {
      f[j] = plane_of( p[tri[j][0]], p[tri[j][1]], p[apex], p[tri[j][2]] );
    }
    region_point *child[3];
    uint32        n[3] = { 0, 0, 0 }, best_at[3] = { 0, 0, 0 };
    fp64          best[3] = { eps, eps, eps };
    for( int j = 0; j < 3; ++j ) {
      child[j] = scratch.push_array<region_point>( count + 1 );
    }
    uint32 dropped = 0;
    for( uint32 i = 0; i < count; ++i ) {
      const region_point &q = pts[i];
      if( q.index == apex ) {
        continue;
      }
      bool any = false;
      for( int j = 0; j < 3; ++j ) {
        const fp64 d =
          f[j].normal.x * q.x + f[j].normal.y * q.y + f[j].normal.z * q.z - f[j].offset;
        const bool up  = d > eps;
        child[j][n[j]] = q;
        n[j] += up ? 1 : 0;
        const bool better = d > best[j];
        best_at[j]        = better ? q.index : best_at[j];
        best[j]           = better ? d : best[j];
        any               = any || up;
      }
      state[q.index] |= any ? 0 : 1;
      dropped += any ? 0 : 1;
    }
    rs.tests += 3 * uint64( count );
    // Adaptive: a level that dropped under 1/8 of its region ends the region (its points kept),
    // so input with every point on the hull stops paying for levels that drop nothing.
    if( adaptive && 8 * dropped < count ) {
      for( int j = 0; j < 3; ++j ) {
        for( uint32 i = 0; i < n[j]; ++i ) {
          state[child[j][i].index] |= 2;
        }
      }
      return;
    }
    for( int j = 0; j < 3; ++j ) {
      if( n[j] > 0 ) {
        filter_region(
          p, child[j], n[j], tri[j][0], tri[j][1], apex, best_at[j], levels - 1, adaptive, eps,
          state, scratch, rs
        );
      }
    }
  }

  uint32 filter_recursive(
    const vec3 *p, uint32 n, int levels, bool adaptive, vec3 *kept, uint8 *state,
    mem::arena_ref scratch, region_stats &rs
  ) {
    filter_start st;
    if( !filter_begin( p, n, st ) ) {
      return n;
    }
    filter_plane f[4];
    tetra_planes( p, st, f );
    std::memset( state, 0, n );
    region_point *reg[4];
    uint32        cnt[4] = { 0, 0, 0, 0 }, best_at[4] = { 0, 0, 0, 0 };
    fp64          best[4] = { st.eps, st.eps, st.eps, st.eps };
    for( int k = 0; k < 4; ++k ) {
      reg[k] = scratch.push_array<region_point>( n + 1 );
    }
    const vec4 NX( f[0].normal.x, f[1].normal.x, f[2].normal.x, f[3].normal.x );
    const vec4 NY( f[0].normal.y, f[1].normal.y, f[2].normal.y, f[3].normal.y );
    const vec4 NZ( f[0].normal.z, f[1].normal.z, f[2].normal.z, f[3].normal.z );
    const vec4 NO( f[0].offset, f[1].offset, f[2].offset, f[3].offset );
    for( uint32 i = 0; i < n; ++i ) {
      const vec4         d   = NX * vec4( p[i].x ) + NY * vec4( p[i].y ) + NZ * vec4( p[i].z ) - NO;
      bool               any = false;
      const region_point q{ p[i].x, p[i].y, p[i].z, i, 0 };
      for( int k = 0; k < 4; ++k ) {
        const bool up  = d( k ) > st.eps;
        reg[k][cnt[k]] = q;
        cnt[k] += up ? 1 : 0;
        const bool better = d( k ) > best[k];
        best_at[k]        = better ? i : best_at[k];
        best[k]           = better ? d( k ) : best[k];
        any               = any || up;
      }
      state[i] |= any ? 0 : 1;
    }
    rs.tests += 4 * uint64( n );
    for( int k = 0; k < 4; ++k ) {
      state[st.corner[k]] = 2; // the corners are hull vertices (on the planes, so not handed on)
      if( cnt[k] == 0 ) {
        continue;
      }
      const uint32 a = st.corner[( k + 1 ) & 3], b = st.corner[( k + 2 ) & 3],
                   c = st.corner[( k + 3 ) & 3];
      filter_region(
        p, reg[k], cnt[k], a, b, c, best_at[k], levels, adaptive, st.eps, state, scratch, rs
      );
    }
    uint32 out = 0;
    for( uint32 i = 0; i < n; ++i ) {
      kept[out] = p[i];
      out += state[i] == 2 ? 1 : 0;
    }
    return out;
  }

  // The same recursion, cheaper per test: regions hold point indices (4 bytes a copy instead
  // of 32), a point's distances to the cap's 3 planes come from one vector (the 4th lane a
  // plane nothing is above), and a region under `smallest` points ends (its points kept), as
  // Quickhull handles a few points more cheaply than another level.
  // The points whose distance is above eps, in order, into `out` (their index from `idx`, or
  // their position when `indexed` is false); the furthest's index into `best_at`. The furthest
  // in 4 independent trackers (point k in tracker k % 4), merged after: one tracker alone is a
  // compare-and-select chain of several cycles a point.
  template <bool indexed>
  uint32 compact_region(
    const fp64 *d, const uint32 *idx, uint32 count, fp64 eps, uint32 *out, uint32 &best_at
  ) {
    uint32 n = 0, at[4] = { 0, 0, 0, 0 };
    fp64   best[4] = { eps, eps, eps, eps };
    uint32 k       = 0;
    for( ; k + 4 <= count; k += 4 ) {
      for( uint32 u = 0; u < 4; ++u ) {
        const uint32 id = indexed ? idx[k + u] : k + u;
        const fp64   dk = d[k + u];
        out[n]          = id;
        n += dk > eps ? 1 : 0;
        const bool better = dk > best[u];
        at[u]             = better ? id : at[u];
        best[u]           = better ? dk : best[u];
      }
    }
    for( ; k < count; ++k ) {
      const uint32 id = indexed ? idx[k] : k;
      const fp64   dk = d[k];
      out[n]          = id;
      n += dk > eps ? 1 : 0;
      const bool better = dk > best[0];
      at[0]             = better ? id : at[0];
      best[0]           = better ? dk : best[0];
    }
    for( uint32 u = 1; u < 4; ++u ) {
      at[0]   = best[u] > best[0] ? at[u] : at[0];
      best[0] = best[u] > best[0] ? best[u] : best[0];
    }
    best_at = at[0];
    return n;
  }

#if defined( VECMATH_HAS_AVX512 )
  // The fast filter and the filter mode use AVX-512 directly.
  int64 fprof[5] = {}; // ticks: extremes and tetrahedron, top pass, region loops, rest, calls

  template <bool single>
  void filter_region_fast(
    const vec3 *p, const uint32 *idx, uint32 count, uint32 a, uint32 b, uint32 c, uint32 apex,
    int levels, bool adaptive, uint32 smallest, fp64 eps, uint8 *state, mem::arena_ref scratch,
    region_stats &rs
  ) {
    if( levels == 0 || count < smallest ) {
      for( uint32 i = 0; i < count; ++i ) {
        state[idx[i]] |= 2;
      }
      state[apex] |= 2;
      return;
    }
    state[apex] |= 2;
    const uint32 tri[3][3] = { { a, b, c }, { b, c, a }, { c, a, b } };
    filter_plane f[3];
    for( int j = 0; j < 3; ++j ) {
      f[j] = plane_of( p[tri[j][0]], p[tri[j][1]], p[apex], p[tri[j][2]] );
    }

    // Pass 1: the 3 distances per point, kept, and the points below all three dropped (inside
    // the cap). Pass 2, per new face: its points, compacted, and its furthest. Few values live
    // per loop, so nothing spills to the stack.
    uint32 *child = scratch.push_array<uint32>( 3 * usize( count + 8 ) );
    uint32  ns[3] = { 0, 0, 0 }, bs[3] = { 0, 0, 0 }, dropped = 0;
    ++rs.regions;
    // 8 points at a time with AVX-512: their coordinates gathered by index (a vec3 is 4
    // doubles), the 3 distances, then for each new face its points' indices compress-stored
    // and its furthest kept per lane (a masked max and blend), reduced after. The apex lies on
    // all three planes, so it goes to no face by itself; it is marked kept after.
    static_assert( sizeof( vec3 ) == 32, "the gather reads 4 doubles per point" );
    const double *base = &p[0].x;
    const __m512d ex   = _mm512_set1_pd( eps );
    __m512d       fx[3], fy[3], fz[3], fo[3], bestv[3];
    __m256i       besti[3];
    uint32       *cj[3];
    for( int j = 0; j < 3; ++j ) {
      fx[j]    = _mm512_set1_pd( f[j].normal.x );
      fy[j]    = _mm512_set1_pd( f[j].normal.y );
      fz[j]    = _mm512_set1_pd( f[j].normal.z );
      fo[j]    = _mm512_set1_pd( f[j].offset );
      bestv[j] = ex;
      besti[j] = _mm256_setzero_si256();
      cj[j]    = child + j * usize( count + 8 );
    }
    for( uint32 i = 0; i < count; i += 8 ) {
      const __mmask8 live =
        count - i >= 8 ? __mmask8( 0xff ) : __mmask8( ( 1u << ( count - i ) ) - 1 );
      const __m256i ids  = _mm256_maskz_loadu_epi32( live, idx + i );
      const __m256i at   = _mm256_slli_epi32( ids, 2 );
      const __m512d zero = _mm512_setzero_pd();
      const __m512d x    = _mm512_mask_i32gather_pd( zero, live, at, base, 8 );
      const __m512d y    = _mm512_mask_i32gather_pd( zero, live, at, base + 1, 8 );
      const __m512d z    = _mm512_mask_i32gather_pd( zero, live, at, base + 2, 8 );
      __m512d       d[3];
      for( int j = 0; j < 3; ++j ) {
        d[j] = _mm512_fmadd_pd(
          fx[j], x, _mm512_fmadd_pd( fy[j], y, _mm512_fmsub_pd( fz[j], z, fo[j] ) )
        );
      }
      const __m512d most = _mm512_max_pd( d[0], _mm512_max_pd( d[1], d[2] ) );
      __mmask8      up[3];
      for( int j = 0; j < 3; ++j ) {
        up[j] = _mm512_mask_cmp_pd_mask( live, d[j], ex, _CMP_GT_OQ );
      }
      if( single ) {
        // Only the furthest face (the first on a tie).
        const __mmask8 is0 = _mm512_cmp_pd_mask( d[0], most, _CMP_EQ_OQ );
        const __mmask8 is1 = __mmask8( ~is0 & _mm512_cmp_pd_mask( d[1], most, _CMP_EQ_OQ ) );
        up[0]              = __mmask8( up[0] & is0 );
        up[1]              = __mmask8( up[1] & is1 );
        up[2]              = __mmask8( up[2] & ~is0 & ~is1 );
      }
      for( int j = 0; j < 3; ++j ) {
        // Compress in a register and store all 8: the memory form of compress is microcoded
        // and slow on AMD; the buffers have 8 entries of slack.
        _mm256_storeu_si256(
          (__m256i *)( cj[j] + ns[j] ), _mm256_maskz_compress_epi32( up[j], ids )
        );
        ns[j] += uint32( _mm_popcnt_u32( up[j] ) );
        const __mmask8 better = _mm512_mask_cmp_pd_mask( up[j], d[j], bestv[j], _CMP_GT_OQ );
        bestv[j]              = _mm512_mask_mov_pd( bestv[j], better, d[j] );
        besti[j]              = _mm256_mask_mov_epi32( besti[j], better, ids );
      }
      const uint32 gone = _mm512_mask_cmp_pd_mask( live, most, ex, _CMP_LE_OQ );
      dropped += uint32( _mm_popcnt_u32( gone ) );
      // All 8 lanes, without branches: a loop over the set bits mispredicts its exit. Dead
      // lanes have index 0 (the masked load) and bit 0, so they change nothing.
      alignas( 32 ) uint32 lane_id[8];
      _mm256_store_si256( (__m256i *)lane_id, ids );
      for( uint32 u = 0; u < 8; ++u ) {
        state[lane_id[u]] |= uint8( ( gone >> u ) & 1 );
      }
    }
    for( int j = 0; j < 3; ++j ) {
      alignas( 64 ) fp64   v[8];
      alignas( 32 ) uint32 w[8];
      _mm512_store_pd( v, bestv[j] );
      _mm256_store_si256( (__m256i *)w, besti[j] );
      fp64 top = eps;
      for( int u = 0; u < 8; ++u ) {
        bs[j] = v[u] > top ? w[u] : bs[j];
        top   = v[u] > top ? v[u] : top;
      }
    }
    state[apex] = 2;
    uint32 *c0 = child, *c1 = child + count + 8, *c2 = child + 2 * ( count + 8 );
    uint32  n0 = ns[0], n1 = ns[1], n2 = ns[2];
    rs.tests += 3 * uint64( count );
    if( adaptive && 8 * dropped < count ) {
      for( uint32 i = 0; i < n0; ++i ) {
        state[c0[i]] |= 2;
      }
      for( uint32 i = 0; i < n1; ++i ) {
        state[c1[i]] |= 2;
      }
      for( uint32 i = 0; i < n2; ++i ) {
        state[c2[i]] |= 2;
      }
      return;
    }
    const uint32 *cs[3] = { c0, c1, c2 };
    for( int j = 0; j < 3; ++j ) {
      if( ns[j] > 0 ) {
        filter_region_fast<single>(
          p, cs[j], ns[j], tri[j][0], tri[j][1], apex, bs[j], levels - 1, adaptive, smallest, eps,
          state, scratch, rs
        );
      }
    }
  }

  uint32 filter_recursive_fast(
    const vec3 *p, uint32 n, int levels, bool adaptive, uint32 smallest, bool single, vec3 *kept,
    uint8 *state, mem::arena_ref scratch, region_stats &rs
  ) {
    const int64  t0 = os::ticks();
    filter_start st;
    if( !filter_begin( p, n, st ) ) {
      return n;
    }
    fprof[0] += os::ticks() - t0;
    const int64  t1 = os::ticks();
    filter_plane f[4];
    tetra_planes( p, st, f );
    std::memset( state, 0, n );
    uint32 *reg[4];
    uint32  cnt[4] = { 0, 0, 0, 0 }, best_at[4] = { 0, 0, 0, 0 };
    for( int k = 0; k < 4; ++k ) {
      reg[k] = scratch.push_array<uint32>( n + 8 );
    }
    const fp64 eps = st.eps;
    // 8 points at a time with AVX-512, as in filter_region_fast: the 4 faces' distances, each
    // face's points compress-stored and its furthest kept per lane, the points below all four
    // (inside the tetrahedron) dropped.
    const double *base = &p[0].x;
    const __m256i lane = _mm256_setr_epi32( 0, 1, 2, 3, 4, 5, 6, 7 );
    const __m512d ex   = _mm512_set1_pd( eps );
    __m512d       fx[4], fy[4], fz[4], fo[4], bestv[4];
    __m256i       besti[4];
    for( int k = 0; k < 4; ++k ) {
      fx[k]    = _mm512_set1_pd( f[k].normal.x );
      fy[k]    = _mm512_set1_pd( f[k].normal.y );
      fz[k]    = _mm512_set1_pd( f[k].normal.z );
      fo[k]    = _mm512_set1_pd( f[k].offset );
      bestv[k] = ex;
      besti[k] = _mm256_setzero_si256();
    }
    for( uint32 i = 0; i < n; i += 8 ) {
      const __mmask8 live = n - i >= 8 ? __mmask8( 0xff ) : __mmask8( ( 1u << ( n - i ) ) - 1 );
      const __m256i  ids  = _mm256_add_epi32( _mm256_set1_epi32( int( i ) ), lane );
      const __m256i  at   = _mm256_slli_epi32( lane, 2 );
      const double  *row  = base + 4 * usize( i );
      const __m512d  zero = _mm512_setzero_pd();
      const __m512d  x    = _mm512_mask_i32gather_pd( zero, live, at, row, 8 );
      const __m512d  y    = _mm512_mask_i32gather_pd( zero, live, at, row + 1, 8 );
      const __m512d  z    = _mm512_mask_i32gather_pd( zero, live, at, row + 2, 8 );
      __m512d        d[4];
      for( int k = 0; k < 4; ++k ) {
        d[k] = _mm512_fmadd_pd(
          fx[k], x, _mm512_fmadd_pd( fy[k], y, _mm512_fmsub_pd( fz[k], z, fo[k] ) )
        );
      }
      const __m512d most =
        _mm512_max_pd( _mm512_max_pd( d[0], d[1] ), _mm512_max_pd( d[2], d[3] ) );
      __mmask8 taken = 0;
      for( int k = 0; k < 4; ++k ) {
        __mmask8 up = _mm512_mask_cmp_pd_mask( live, d[k], ex, _CMP_GT_OQ );
        if( single ) {
          const __mmask8 is = __mmask8( ~taken & _mm512_cmp_pd_mask( d[k], most, _CMP_EQ_OQ ) );
          taken             = __mmask8( taken | is );
          up                = __mmask8( up & is );
        }
        _mm256_storeu_si256(
          (__m256i *)( reg[k] + cnt[k] ), _mm256_maskz_compress_epi32( up, ids )
        );
        cnt[k] += uint32( _mm_popcnt_u32( up ) );
        const __mmask8 better = _mm512_mask_cmp_pd_mask( up, d[k], bestv[k], _CMP_GT_OQ );
        bestv[k]              = _mm512_mask_mov_pd( bestv[k], better, d[k] );
        besti[k]              = _mm256_mask_mov_epi32( besti[k], better, ids );
      }
      const __mmask8 gone = _mm512_mask_cmp_pd_mask( live, most, ex, _CMP_LE_OQ );
      // 8 state bytes at once: 1 where dropped.
      const uint64 bytes = _pdep_u64( gone, 0x0101010101010101ull );
      std::memcpy( state + i, &bytes, n - i >= 8 ? 8 : n - i );
    }
    for( int k = 0; k < 4; ++k ) {
      alignas( 64 ) fp64   v[8];
      alignas( 32 ) uint32 w[8];
      _mm512_store_pd( v, bestv[k] );
      _mm256_store_si256( (__m256i *)w, besti[k] );
      fp64 top = eps;
      for( int u = 0; u < 8; ++u ) {
        best_at[k] = v[u] > top ? w[u] : best_at[k];
        top        = v[u] > top ? v[u] : top;
      }
    }
    fprof[1] += os::ticks() - t1;
    rs.tests += 4 * uint64( n );
    for( int k = 0; k < 4; ++k ) {
      state[st.corner[k]] = 2;
    }
    const int64 t2 = os::ticks();
    for( int k = 0; k < 4; ++k ) {
      if( cnt[k] == 0 ) {
        continue;
      }
      const uint32 a = st.corner[( k + 1 ) & 3], b = st.corner[( k + 2 ) & 3],
                   c = st.corner[( k + 3 ) & 3];
      if( single ) {
        filter_region_fast<true>(
          p, reg[k], cnt[k], a, b, c, best_at[k], levels, adaptive, smallest, eps, state, scratch,
          rs
        );
      } else {
        filter_region_fast<false>(
          p, reg[k], cnt[k], a, b, c, best_at[k], levels, adaptive, smallest, eps, state, scratch,
          rs
        );
      }
    }
    fprof[2] += os::ticks() - t2;
    uint32 out = 0;
    for( uint32 i = 0; i < n; ++i ) {
      kept[out] = p[i];
      out += state[i] == 2 ? 1 : 0;
    }
    fprof[3] += os::ticks() - t0;
    ++fprof[4];
    return out;
  }

  // The same pass against any polytope's planes, 4 at a time: a point is kept when it is above
  // some plane. The classification make_hull_data's broad phase does (without the hand-out).
  uint32 filter_planes(
    const vec3 *p, uint32 n, const filter_plane *f, uint32 nf, fp64 eps, vec4 *packed, vec3 *kept
  ) {
    const uint32 groups = ( nf + 3 ) / 4;
    for( uint32 g = 0; g < groups; ++g ) {
      fp64 c[4][4];
      for( uint32 l = 0; l < 4; ++l ) {
        const uint32       k = 4 * g + l;
        const filter_plane q = k < nf ? f[k] : filter_plane{ vec3( 0, 0, 0 ), DBL_MAX };
        c[0][l]              = q.normal.x;
        c[1][l]              = q.normal.y;
        c[2][l]              = q.normal.z;
        c[3][l]              = q.offset;
      }
      for( uint32 r = 0; r < 4; ++r ) {
        packed[4 * g + r] = vec4( c[r][0], c[r][1], c[r][2], c[r][3] );
      }
    }
    uint32 out = 0;
    for( uint32 i = 0; i < n; ++i ) {
      const vec4 px( p[i].x ), py( p[i].y ), pz( p[i].z );
      vec4       top = packed[0] * px + packed[1] * py + packed[2] * pz - packed[3];
      for( uint32 g = 1; g < groups; ++g ) {
        const vec4 *P = packed + 4 * g;
        top           = emax( top, P[0] * px + P[1] * py + P[2] * pz - P[3] );
      }
      const fp64 h = fmax( fmax( top( 0 ), top( 1 ) ), fmax( top( 2 ), top( 3 ) ) );
      kept[out]    = p[i];
      out += h > eps ? 1 : 0;
    }
    return out;
  }

  // The planes of the hull of some of the points (make_hull_data on them), in the input's space.
  uint32 hull_planes(
    const vec3 *p, const uint32 *which, uint32 count, filter_plane *f, mem::arena_ref out,
    mem::arena_ref scratch, uint32 &vertices
  ) {
    vec3 q[32];
    for( uint32 k = 0; k < count; ++k ) {
      q[k] = p[which[k]];
    }
    const convex_hull_placed hb = make_convex_hull( q, count, out, scratch );
    const convex_hull       *h  = hb.hull;
    vertices                    = h->vertex_count;
    for( uint32 k = 0; k < h->face_count; ++k ) {
      const uint32 v = h->face_vertices[h->face_first[k]];
      const vec3   p( h->x[v], h->y[v], h->z[v] );
      f[k] = filter_plane{ h->normals[k], dot( h->normals[k], p + hb.centroid ) };
    }
    return h->face_count;
  }

  // Polytope over the 14 extremes (as make_hull_data's broad phase builds it) or over the
  // tetrahedron and the caps' 4 apexes, then the planes pass.
  uint32 filter_polytope(
    const vec3 *p, uint32 n, bool apexes, vec3 *kept, vec4 *D, vec4 *packed, mem::arena_ref out,
    mem::arena_ref scratch, uint32 &faces
  ) {
    filter_start st;
    if( !filter_begin( p, n, st ) ) {
      return n;
    }
    uint32 which[32], count = 0;
    if( !apexes ) {
      for( uint32 k = 0; k < st.unique; ++k ) {
        which[count++] = st.extreme[k];
      }
    } else {
      // The apexes from one pass of 4 distances per point.
      filter_plane f[4];
      tetra_planes( p, st, f );
      for( uint32 k = 0; k < 4; ++k ) {
        which[count++] = st.corner[k];
      }
      const vec4 NX( f[0].normal.x, f[1].normal.x, f[2].normal.x, f[3].normal.x );
      const vec4 NY( f[0].normal.y, f[1].normal.y, f[2].normal.y, f[3].normal.y );
      const vec4 NZ( f[0].normal.z, f[1].normal.z, f[2].normal.z, f[3].normal.z );
      const vec4 NO( f[0].offset, f[1].offset, f[2].offset, f[3].offset );
      vec4       top( -DBL_MAX );
      uint32     at[4] = { 0, 0, 0, 0 };
      for( uint32 i = 0; i < n; ++i ) {
        const vec4 d = NX * vec4( p[i].x ) + NY * vec4( p[i].y ) + NZ * vec4( p[i].z ) - NO;
        for( uint32 k = 0; k < 4; ++k ) {
          at[k] = d( k ) > top( k ) ? i : at[k];
        }
        top = emax( top, d );
      }
      for( uint32 k = 0; k < 4; ++k ) {
        if( top( k ) > st.eps ) {
          which[count++] = at[k];
        }
      }
    }
    filter_plane f[64];
    uint32       vertices = 0;
    faces                 = hull_planes( p, which, count, f, out, scratch, vertices );
    (void)D;
    // Its own points lie on or inside its planes, so the pass doesn't keep them; they are
    // added after.
    uint32 left = filter_planes( p, n, f, faces, st.eps, packed, kept );
    for( uint32 k = 0; k < count; ++k ) {
      kept[left++] = p[which[k]];
    }
    (void)vertices;
    return left;
  }

  int filter_mode( int argc, char **argv ) {
    const char   *filter = argc > 2 ? argv[2] : "";
    constexpr int sets   = 20;
    // kind 0 the first recursion, 1 the fast one, 2 the 14-extreme polytope.
    struct method {
      const char *name;
      int         kind, levels;
      bool        adaptive;
      uint32      smallest;
      bool        single;
      bool        unbroad; // the build after it runs without make_hull_data's broad phase
    };
    const method method_list[] = {
      { "S3", 1, 3, false, 0, true, false },      { "S4", 1, 4, false, 0, true, false },
      { "SA8s16", 1, 8, true, 16, true, false },  { "poly14", 2, 0, false, 0, false, false },
      { "S2nb", 1, 2, false, 0, true, true },     { "S3nb", 1, 3, false, 0, true, true },
      { "S4nb", 1, 4, false, 0, true, true },     { "SA8s16nb", 1, 8, true, 16, true, true },
      { "SA8s32nb", 1, 8, true, 32, true, true }, { "poly14nb", 2, 0, false, 0, false, true },
    };
    constexpr int      methods = int( sizeof( method_list ) / sizeof( method_list[0] ) );
    mem::growing_arena points( 1 << 20, 1 << 20, 1 << 28 );
    mem::growing_arena out( 1 << 20, 1 << 20, 1 << 28 );
    mem::growing_arena scratch( 1 << 20, 1 << 20, 1 << 28 );
    xor_shift::Rng32   rng( 2026 );
    static vec3        kept[8192];
    static vec4        D[8192], packed[64];
    static uint8       state[8192];
    std::printf(
      "Pruning passes. Per kind: make_hull_data's vertices; then per method the points kept "
      "(mean over %d sets, fewer is better, never below the vertices), ns per call (mean, lower "
      "is better) and, for the recursion, plane tests per input point.\n"
      "  L3, L4: the first recursion, at most that many levels of caps\n"
      "  F2..F6: the fast recursion (indices, one vector per point); s32: regions under 32 "
      "points end; A: a region ends once a level drops under 1/8 of its points\n"
      "  S2..S8: the fast recursion with each point sent only to the face it is furthest above\n"
      "  poly14: the hull of the 14 extremes and one pass over its faces (the current broad "
      "phase's pruning, without its hand-out)\n\n",
      sets
    );
    for( const kind &k : kinds ) {
      if( std::strstr( k.name, filter ) == nullptr ) {
        continue;
      }
      points.reset();
      vec3  *set[sets];
      uint32 count[sets];
      for( int s = 0; s < sets; ++s ) {
        set[s]   = points.push_array<vec3>( 8192 );
        count[s] = make_points( k, rng, set[s] );
      }
      fp64 verts = 0;
      for( int s = 0; s < sets; ++s ) {
        verts += make_hull_data( set[s], count[s], out, scratch ).hull->vertex_count;
        out.reset();
        scratch.reset();
      }
      fp64 full = 0;
      {
        timer::Timer clock;
        fp64         spent = 0;
        long         done  = 0;
        while( spent < 0.2 ) {
          for( int s = 0; s < sets; ++s ) {
            keep_value(
              fp64( make_hull_data( set[s], count[s], out, scratch ).hull->vertex_count )
            );
            out.reset();
            scratch.reset();
          }
          done += sets;
          spent += clock.tick();
        }
        full = 1e9 * spent / fp64( done );
      }
      std::printf(
        "%-15s n %5u, vertices %6.0f, make_hull_data alone ns %9.0f\n", k.name, k.n, verts / sets,
        full
      );
      for( int m = 0; m < methods; ++m ) {
        const method &md = method_list[m];
        if( argc > 3 && std::strcmp( argv[3], md.name ) != 0 ) {
          continue;
        }
        fp64   kept_n = 0, tests = 0, ns_filter = 0, regions = 0;
        uint32 nf  = 0;
        auto   run = [&]( int s, region_stats &rs ) -> uint32 {
          if( md.kind == 0 ) {
            return filter_recursive(
              set[s], count[s], md.levels, md.adaptive, kept, state, scratch, rs
            );
          }
          if( md.kind == 1 ) {
            return filter_recursive_fast(
              set[s], count[s], md.levels, md.adaptive, md.smallest, md.single, kept, state,
              scratch, rs
            );
          }
          return filter_polytope( set[s], count[s], false, kept, D, packed, out, scratch, nf );
        };
        for( int s = 0; s < sets; ++s ) {
          region_stats rs = { 0, 0 };
          kept_n += run( s, rs );
          tests += fp64( rs.tests ) / count[s];
          regions += fp64( rs.regions );
          out.reset();
          scratch.reset();
        }
        fp64 with_build = 0;
        for( int pass = 0; pass < 2; ++pass ) {
          timer::Timer clock;
          fp64         spent = 0;
          long         done  = 0;
          while( spent < 0.2 ) {
            for( int s = 0; s < sets; ++s ) {
              region_stats rs = { 0, 0 };
              uint32       r  = run( s, rs );
              out.reset();
              scratch.reset();
              if( pass == 1 ) {
                geometric::quickhull_options options;
                if( md.unbroad ) {
                  options.broad_points = ~usize( 0 );
                }
                r = make_hull_data( kept, r, out, scratch, options ).hull->vertex_count;
                out.reset();
                scratch.reset();
              }
              keep_value( fp64( r ) );
            }
            done += sets;
            spent += clock.tick();
          }
          if( pass == 0 ) {
            ns_filter = 1e9 * spent / fp64( done );
          } else {
            with_build = 1e9 * spent / fp64( done );
          }
        }
        std::printf(
          "  %-7s kept %6.0f  ns %9.0f  with build %9.0f  tests/pt %5.1f\n", md.name, kept_n / sets,
          ns_filter, with_build, tests / sets
        );
        if( fprof[4] > 0 ) {
          const fp64 per = 1e9 * os::tick_seconds() / fp64( fprof[4] );
          std::printf(
            "          ns per call: extremes %7.0f top pass %7.0f regions %7.0f (%5.0f split, "
            "%6.1f points each) rest %7.0f\n",
            fprof[0] * per, fprof[1] * per, fprof[2] * per, regions / sets,
            regions > 0 ? ( tests / sets - 4 ) * k.n / 3 / ( regions / sets ) : 0.0,
            ( fprof[3] - fprof[0] - fprof[1] - fprof[2] ) * per
          );
        }
        for( int q = 0; q < 5; ++q ) {
          fprof[q] = 0;
        }
      }
      std::fflush( stdout );
    }
    return 0;
  }
#else
  int filter_mode( int, char ** ) {
    std::printf( "The filter mode needs AVX-512 (VECMATH_V4).\n" );
    return 1;
  }
#endif
} // namespace

int main( int argc, char **argv ) {
  // "simd" anywhere in the arguments selects the AVX reassignment, for the checks too.
  for( int i = 1; i < argc; ++i ) {
    if( std::strcmp( argv[i], "simd" ) == 0 ) {
      reassign_mode = 1;
    }
    if( std::strcmp( argv[i], "batch" ) == 0 ) {
      reassign_mode = 2;
    }
    if( std::strcmp( argv[i], "bucket" ) == 0 ) {
      reassign_mode = 3;
    }
  }
  if( argc > 1 && std::strcmp( argv[1], "build" ) == 0 ) {
    return builds_only( argc, argv );
  }
  if( argc > 1 && std::strcmp( argv[1], "filter" ) == 0 ) {
    return filter_mode( argc, argv );
  }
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
      const uint32             n = make_points( k, rng, pts );
      timer::Timer             clock;
      const usize              mark = arena.pos();
      const convex_hull_placed qb   = make_convex_hull( pts, n, arena, scratch );
      const convex_hull       *qh   = qb.hull;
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
      input_view( h, n ); // untimed: the checks' view by input point
      ++built;
      sum_vl += fp64( h.verts.size() );
      mem_l += fp64( h.bytes ) / n;
      fp64 size = 0;
      for( uint32 i = 0; i < n; ++i ) {
        size = fmax( size, len( pts[i] - qb.centroid ) );
      }
      unsound += check( h, pts, n, 1e-10 * size ) > 0;
      worst_c = fmax( worst_c, len( h.centroid - qb.centroid ) / size );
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
          mq = fmax( mq, dot( vec3( qh->x[j], qh->y[j], qh->z[j] ) + qb.centroid, d ) );
        }
        miss_l = fmax( miss_l, ( ma - ml ) / size );
        miss_q = fmax( miss_q, ( ma - mq ) / size );
      }

      // Support: the scan, cold and warm climbs.
      std::vector<fp64> xs( ( n + 3 ) & ~3u ), ys( xs.size() ), zs( xs.size() );
      for( usize i = 0; i < xs.size(); ++i ) {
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
          const fp64 x = len( vec3( qh->x[u], qh->y[u], qh->z[u] ) + qb.centroid - pts[v0] );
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
          fp_[c++]       = vec3( qh->x[u], qh->y[u], qh->z[u] ) + qb.centroid;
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
