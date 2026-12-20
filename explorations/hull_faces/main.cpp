// How much of hull_data the contact manifold's face and the debug mesh need: the same answers
// from less of the hull, and what each costs.
//
// The library keeps a hull's vertices, its faces (vertex lists, normals, plane offsets) and each
// vertex's neighbours along the edges (in face order, read only by the climbing support). The
// variants here keep less:
//
//   A  today: faces with normals. The manifold scans every normal for the one closest to d.
//   B  faces without normals: the scan computes each face's normal (a Newell sum).
//   C  ordered neighbours only: each vertex's neighbours in turn round it, so that the face
//      with corners a, v, c (in its counter-clockwise order seen from outside) has c right
//      after a in v's list. A face is then a walk: after the edge u -> v comes v's neighbour
//      after u. The manifold takes the support vertex for d, the faces round it (normal from
//      the corner a, v, c), the one closest to d, and walks it.
//   C+ as C, then a climb over the faces: move to a neighbouring face while one is closer to d.
//   D  unordered neighbours (today's lists): as C, ordering the support vertex's neighbours by
//      angle round d at query time, and walking the face by taking at each vertex the
//      neighbour after the one just left in clockwise order round the face's normal.
//   E  normals and ordered neighbours, plus each face's first two corners: A's scan, then the
//      face walked from that edge (no face lists, no offsets).
//
// The debug mesh (each face as a fan, with its normal) from A, from B, from C (one walk over
// every directed edge), from D (each vertex's neighbours ordered by angle first, then C), and
// from E (each face walked from its edge).
// Then the build: make_hull_data against ordering the neighbours from its faces and from the
// geometry alone, and the memory per hull of each layout.
//
// Timings are over distinct hulls with each query waiting on the last one's answer, as a
// contact query's support and manifold do. All storage is arenas. Run with "small" for a quick
// smoke run.
#include <cmath>
#include <cstdio>
#include <cstring>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;

namespace {
  namespace gh = styx::geometric::helpers;

  vec3 in_ball( xor_shift::Rng32 &rng ) {
    for( ;; ) {
      const vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
      if( dot( p, p ) <= 1 && dot( p, p ) > 1e-6 ) {
        return p;
      }
    }
  }

  vec3 random_unit( xor_shift::Rng32 &rng ) { return norm( in_ball( rng ) ); }

  const int    kind_count   = 4;
  const char  *kind_names[] = { "sphere", "ellipsoid", "prism", "cube" };
  const uint32 max_points   = 200000;

  // Points of the kind for a hull of about `target` vertices.
  uint32 make_points( int kind, uint32 target, xor_shift::Rng32 &rng, vec3 *out ) {
    uint32 n = 0;
    switch( kind ) {
      case 0: {
        for( ; n < target; ++n ) {
          out[n] = random_unit( rng );
        }
      } break;
      case 1: {
        for( ; n < target; ++n ) {
          const vec3 p = random_unit( rng );
          out[n]       = vec3( p.x, 0.6 * p.y, 0.3 * p.z );
        }
      } break;
      case 2: {
        const fp64 o = rng.drand( 0, 1 );
        for( uint32 j = 0; j < target / 2; ++j ) {
          const fp64 a = 6.283185307179586 * ( j + o ) / ( target / 2 );
          out[n++]     = vec3( 0.8 * std::cos( a ), -0.5, 0.8 * std::sin( a ) );
          out[n++]     = vec3( 0.8 * std::cos( a ), 0.5, 0.8 * std::sin( a ) );
        }
        const quat q = norm( quat( 0.3, -0.5, 0.2, 0.8 ) );
        for( uint32 i = 0; i < n; ++i ) {
          out[i] = rotate( out[i], q );
        }
      } break;
      case 3: {
        const uint32 count = uint32( std::pow( fp64( target ) / 1.6, 2.2 ) );
        for( ; n < count && n < max_points; ++n ) {
          out[n] = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        }
      } break;
    }
    return n;
  }

  inline vec3 hp( const convex_hull &h, uint32 v ) { return vec3( h.x[v], h.y[v], h.z[v] ); }

  // The order key of a normal n against d without a root: the sign of cos( n, d ) times its
  // square, increasing with the cosine.
  inline fp64 cos_key( const vec3 &n, const vec3 &d ) {
    const fp64 a = dot( n, d );
    return a * std::fabs( a ) / dot( n, n );
  }

  inline vec3 newell( const convex_hull &h, const uint32 *ids, uint32 count ) {
    vec3 n( 0, 0, 0 );
    vec3 p = hp( h, ids[count - 1] );
    for( uint32 k = 0; k < count; ++k ) {
      const vec3 q = hp( h, ids[k] );
      n += cross( p, q );
      p = q;
    }
    return n;
  }

  // A hull with its ordered neighbours (same counts as vertex_first).
  struct entry {
    const convex_hull *h;    // the full hull, for the layouts with face lists
    const hull_data   *lean; // the library's lean hull of the same points, for the support
    uint32            *ring;
    uint32 *face_edge; // E: per face its first two corners u, v (the face is left of u -> v)
  };

  // v's neighbour after u in the ring.
  inline uint32 ring_next( const convex_hull &h, const uint32 *ring, uint32 v, uint32 u ) {
    const uint32 b = h.vertex_first[v], e = h.vertex_first[v + 1];
    for( uint32 k = b; k < e; ++k ) {
      if( ring[k] == u ) {
        return ring[k + 1 < e ? k + 1 : b];
      }
    }
    return u;
  }

  // The rings from the faces: each corner a, v, c gives v the pair a -> c; chained from any
  // pair. Needs scratch for 2 entries per slot.
  // The rings from the faces: each corner a, v, c gives v the pair a -> c; chained from any
  // pair. in and out_ are scratch, one entry per slot; until the chain, ring[vertex_first[v]]
  // counts v's pairs.
  void order_from_faces( const convex_hull &h, uint32 *ring, uint32 *in, uint32 *out_ ) {
    const uint32 nv = h.vertex_count;
    for( uint32 v = 0; v < nv; ++v ) {
      ring[h.vertex_first[v]] = h.vertex_first[v];
    }
    for( uint32 f = 0; f < h.face_count; ++f ) {
      const uint32 b = h.face_first[f], e = h.face_first[f + 1];
      for( uint32 k = b; k < e; ++k ) {
        const uint32 a = h.face_vertices[k == b ? e - 1 : k - 1];
        const uint32 v = h.face_vertices[k];
        const uint32 c = h.face_vertices[k + 1 < e ? k + 1 : b];
        const uint32 s = ring[h.vertex_first[v]]++;
        in[s]          = a;
        out_[s]        = c;
      }
    }
    for( uint32 v = 0; v < nv; ++v ) {
      const uint32 b = h.vertex_first[v], e = h.vertex_first[v + 1];
      uint32       cur = in[b];
      for( uint32 k = b; k < e; ++k ) {
        ring[k] = cur;
        for( uint32 j = b; j < e; ++j ) {
          if( in[j] == cur ) {
            cur = out_[j];
            break;
          }
        }
      }
    }
  }

  // The pseudo-angle of ( x, y ) in [0, 4), increasing counter-clockwise.
  inline fp64 diamond( fp64 x, fp64 y ) {
    if( y >= 0 ) {
      return x >= 0 ? y / ( x + y ) : 1 - x / ( -x + y );
    }
    return x < 0 ? 2 - y / ( -x - y ) : 3 + x / ( x - y );
  }

  inline void basis( const vec3 &d, vec3 &e1, vec3 &e2 ) {
    const vec3 t = std::fabs( d.x ) < 0.6 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 );
    e1           = norm( cross( t, d ) );
    e2           = cross( d, e1 );
  }

  // v's neighbours in ring order (clockwise seen from outside along axis), from the unordered
  // list: sorted by decreasing angle round axis.
  inline uint32 sort_round( const convex_hull &h, uint32 v, const vec3 &axis, uint32 *ids ) {
    vec3 e1, e2;
    basis( axis, e1, e2 );
    const vec3   pv = hp( h, v );
    const uint32 b = h.vertex_first[v], e = h.vertex_first[v + 1];
    fp64         key[256];
    uint32       n = 0;
    for( uint32 k = b; k < e; ++k ) {
      const uint32 w = h.vertex_neighbours[k];
      const vec3   q = hp( h, w ) - pv;
      const fp64   a = diamond( dot( q, e1 ), dot( q, e2 ) );
      uint32       i = n++;
      while( i > 0 && key[i - 1] < a ) {
        key[i] = key[i - 1];
        ids[i] = ids[i - 1];
        --i;
      }
      key[i] = a;
      ids[i] = w;
    }
    return n;
  }

  void order_from_geometry( const convex_hull &h, uint32 *ring ) {
    for( uint32 v = 0; v < h.vertex_count; ++v ) {
      const vec3   pv = hp( h, v );
      const uint32 b = h.vertex_first[v], e = h.vertex_first[v + 1];
      vec3         axis( 0, 0, 0 );
      for( uint32 k = b; k < e; ++k ) {
        axis -= norm( hp( h, h.vertex_neighbours[k] ) - pv );
      }
      sort_round( h, v, norm( axis ), ring + b );
    }
  }

  // ---- The manifold's face ----

  // The face's corners go to pts, their vertices to ids; the result packs the count and the
  // first vertex so the next query can wait on it.
  struct face_out {
    vec3   pts[4096];
    uint32 ids[4096];
    uint32 count;
    vec3   normal;
  };

  inline uint32 face_answer( const face_out &o ) { return o.count * 7919u + o.ids[0]; }

  inline void emit_face( const convex_hull &h, uint32 f, face_out &o ) {
    const uint32 b = h.face_first[f];
    o.count        = h.face_first[f + 1] - b;
    for( uint32 k = 0; k < o.count; ++k ) {
      const uint32 v = h.face_vertices[b + k];
      o.ids[k]       = v;
      o.pts[k]       = hp( h, v );
    }
  }

  NOINL uint32 face_a( const entry &en, const vec3 &d, face_out &o ) {
    const convex_hull &h    = *en.h;
    uint32             best = 0;
    fp64               most = -2;
    for( uint32 k = 0; k < h.face_count; ++k ) {
      const fp64 a = dot( h.normals[k], d );
      if( a > most ) {
        most = a;
        best = k;
      }
    }
    emit_face( h, best, o );
    o.normal = h.normals[best];
    return face_answer( o );
  }

  NOINL uint32 face_b( const entry &en, const vec3 &d, face_out &o ) {
    const convex_hull &h    = *en.h;
    uint32             best = 0;
    fp64               most = -2;
    vec3               bn( 0, 0, 0 );
    for( uint32 f = 0; f < h.face_count; ++f ) {
      const uint32 b = h.face_first[f], e = h.face_first[f + 1];
      const vec3   n = newell( h, h.face_vertices + b, e - b );
      const fp64   a = cos_key( n, d );
      if( a > most ) {
        most = a;
        best = f;
        bn   = n;
      }
    }
    emit_face( h, best, o );
    o.normal = norm( bn );
    return face_answer( o );
  }

  // Walks the face left of the edge u -> v (by the rings) into o.
  inline void walk_ring(
    const convex_hull &h, const uint32 *ring, uint32 u, uint32 v, face_out &o
  ) {
    const uint32 start = u;
    uint32       n     = 0;
    o.ids[n]           = u;
    o.pts[n++]         = hp( h, u );
    while( v != start && n < 4096 ) {
      o.ids[n]         = v;
      o.pts[n++]       = hp( h, v );
      const uint32 nxt = ring_next( h, ring, v, u );
      u                = v;
      v                = nxt;
    }
    o.count = n;
  }

  // The faces round v from its ring: the best one's in and out neighbours, and its normal.
  struct ring_pick {
    uint32 in, out;
    vec3   n;
    fp64   key;
  };

  inline ring_pick pick_round(
    const convex_hull &h, uint32 v, const uint32 *ids, uint32 count, const vec3 &d
  ) {
    const vec3 pv = hp( h, v );
    ring_pick  r  = { ids[0], ids[count > 1 ? 1 : 0], vec3( 0, 0, 0 ), -2 };
    vec3       pa = hp( h, ids[0] );
    for( uint32 k = 0; k < count; ++k ) {
      const uint32 c  = ids[k + 1 < count ? k + 1 : 0];
      const vec3   pc = hp( h, c );
      const vec3   n  = cross( pv - pa, pc - pv );
      const fp64   a  = cos_key( n, d );
      if( a > r.key ) {
        r.key = a;
        r.in  = ids[k];
        r.out = c;
        r.n   = n;
      }
      pa = pc;
    }
    return r;
  }

  NOINL uint32 face_c( const entry &en, const vec3 &d, face_out &o ) {
    const convex_hull &h = *en.h;
    const uint32       v = gh::hull_support_from( *en.lean, d, gh::hull_no_warm ).vertex;
    const uint32       b = h.vertex_first[v];
    const ring_pick    r = pick_round( h, v, en.ring + b, h.vertex_first[v + 1] - b, d );
    walk_ring( h, en.ring, v, r.out, o );
    o.normal = norm( r.n );
    return face_answer( o );
  }

  NOINL uint32 face_cplus( const entry &en, const vec3 &d, face_out &o ) {
    const convex_hull &h = *en.h;
    const uint32       v = gh::hull_support_from( *en.lean, d, gh::hull_no_warm ).vertex;
    const uint32       b = h.vertex_first[v];
    const ring_pick    r = pick_round( h, v, en.ring + b, h.vertex_first[v + 1] - b, d );
    walk_ring( h, en.ring, v, r.out, o );
    vec3 bn   = r.n;
    fp64 best = r.key;
    for( int guard = 0; guard < 64; ++guard ) {
      bool   moved = false;
      uint32 mu = 0, mv = 0;
      for( uint32 i = 0; i < o.count; ++i ) {
        // The face across the edge p -> q holds q -> p; its corner q, p, r.
        const uint32 p  = o.ids[i];
        const uint32 q  = o.ids[i + 1 < o.count ? i + 1 : 0];
        const uint32 rr = ring_next( h, en.ring, p, q );
        const vec3   pp = o.pts[i];
        const vec3   n  = cross( pp - o.pts[i + 1 < o.count ? i + 1 : 0], hp( h, rr ) - pp );
        const fp64   a  = cos_key( n, d );
        if( a > best ) {
          best  = a;
          bn    = n;
          mu    = q;
          mv    = p;
          moved = true;
        }
      }
      if( !moved ) {
        break;
      }
      walk_ring( h, en.ring, mu, mv, o );
    }
    o.normal = norm( bn );
    return face_answer( o );
  }

  NOINL uint32 face_d( const entry &en, const vec3 &d, face_out &o ) {
    const convex_hull &h = *en.h;
    const uint32       v = gh::hull_support_from( *en.lean, d, gh::hull_no_warm ).vertex;
    uint32             ids[256];
    const uint32       count = sort_round( h, v, d, ids );
    const ring_pick    r     = pick_round( h, v, ids, count, d );
    const vec3         n     = norm( r.n );
    // Walk: from v to out, then at each vertex w the neighbour after the one just left in
    // clockwise order round the face's normal (the order of the rings): the smallest turn.
    vec3 e1, e2;
    basis( n, e1, e2 );
    uint32 u = v, w = r.out, c = 0;
    o.ids[c]   = v;
    o.pts[c++] = hp( h, v );
    while( w != v && c < 4096 ) {
      const vec3 pw   = hp( h, w );
      o.ids[c]        = w;
      o.pts[c++]      = pw;
      const vec3 qu   = hp( h, u ) - pw;
      const fp64 au   = diamond( dot( qu, e1 ), dot( qu, e2 ) );
      uint32     next = w;
      fp64       turn = 5;
      for( uint32 k = h.vertex_first[w]; k < h.vertex_first[w + 1]; ++k ) {
        const uint32 q = h.vertex_neighbours[k];
        if( q == u ) {
          continue;
        }
        const vec3 e = hp( h, q ) - pw;
        fp64       t = au - diamond( dot( e, e1 ), dot( e, e2 ) );
        if( t <= 0 ) {
          t += 4;
        }
        if( t < turn ) {
          turn = t;
          next = q;
        }
      }
      u = w;
      w = next;
    }
    o.count  = c;
    o.normal = n;
    return face_answer( o );
  }

  // E: the normals scan, then the face walked from its stored edge.
  NOINL uint32 face_e( const entry &en, const vec3 &d, face_out &o ) {
    const convex_hull &h    = *en.h;
    uint32             best = 0;
    fp64               most = -2;
    for( uint32 k = 0; k < h.face_count; ++k ) {
      const fp64 a = dot( h.normals[k], d );
      if( a > most ) {
        most = a;
        best = k;
      }
    }
    walk_ring( h, en.ring, en.face_edge[2 * best], en.face_edge[2 * best + 1], o );
    o.normal = h.normals[best];
    return face_answer( o );
  }

  // ---- The debug mesh ----

  struct mesh_out {
    vec3f  *pos;
    vec3f  *nor;
    uint32 *idx;
    uint8  *seen;
    uint32  corners, tris;
  };

  inline vec3f to_f( const vec3 &v ) { return vec3f( fp32( v.x ), fp32( v.y ), fp32( v.z ) ); }

  inline void fan( mesh_out &m, uint32 b, uint32 e, const vec3 &n ) {
    const vec3f nf = to_f( n );
    for( uint32 k = b; k < e; ++k ) {
      m.nor[k] = nf;
    }
    for( uint32 k = b + 1; k + 1 < e; ++k ) {
      m.idx[m.tris++] = b;
      m.idx[m.tris++] = k;
      m.idx[m.tris++] = k + 1;
    }
  }

  NOINL uint32 mesh_a( const entry &en, mesh_out &m, bool own_normals ) {
    const convex_hull &h = *en.h;
    m.tris               = 0;
    for( uint32 f = 0; f < h.face_count; ++f ) {
      const uint32 b = h.face_first[f], e = h.face_first[f + 1];
      for( uint32 k = b; k < e; ++k ) {
        m.pos[k] = to_f( hp( h, h.face_vertices[k] ) );
      }
      fan( m, b, e, own_normals ? norm( newell( h, h.face_vertices + b, e - b ) ) : h.normals[f] );
    }
    m.corners = h.face_first[h.face_count];
    return m.tris;
  }

  NOINL uint32 mesh_c( const convex_hull &h, const uint32 *ring, mesh_out &m ) {
    const uint32 slots = h.vertex_first[h.vertex_count];
    std::memset( m.seen, 0, slots );
    uint32 c = 0;
    m.tris   = 0;
    uint32 ids[4096];
    for( uint32 v = 0; v < h.vertex_count; ++v ) {
      for( uint32 k = h.vertex_first[v]; k < h.vertex_first[v + 1]; ++k ) {
        if( m.seen[k] ) {
          continue;
        }
        // The face left of v -> ring[k].
        m.seen[k]      = 1;
        const uint32 b = c;
        uint32       n = 0;
        uint32       u = v, w = ring[k];
        ids[n++] = v;
        while( w != v ) {
          ids[n++]        = w;
          const uint32 wb = h.vertex_first[w], we = h.vertex_first[w + 1];
          uint32       s = wb;
          while( ring[s] != u ) {
            ++s;
          }
          s         = s + 1 < we ? s + 1 : wb;
          m.seen[s] = 1;
          u         = w;
          w         = ring[s];
        }
        for( uint32 i = 0; i < n; ++i ) {
          m.pos[c++] = to_f( hp( h, ids[i] ) );
        }
        fan( m, b, c, norm( newell( h, ids, n ) ) );
      }
    }
    m.corners = c;
    return m.tris;
  }

  NOINL uint32 mesh_e( const entry &en, mesh_out &m ) {
    const convex_hull &h = *en.h;
    uint32             c = 0;
    m.tris               = 0;
    for( uint32 f = 0; f < h.face_count; ++f ) {
      const uint32 b = c;
      uint32       u = en.face_edge[2 * f], w = en.face_edge[2 * f + 1];
      const uint32 start = u;
      m.pos[c++]         = to_f( hp( h, u ) );
      while( w != start ) {
        m.pos[c++]       = to_f( hp( h, w ) );
        const uint32 nxt = ring_next( h, en.ring, w, u );
        u                = w;
        w                = nxt;
      }
      fan( m, b, c, h.normals[f] );
    }
    m.corners = c;
    return m.tris;
  }

  // ---- Timing ----

  struct query_set {
    const entry *hulls;
    uint32       hull_count;
    const vec3  *dirs; // query_count + 1
    uint32       query_count;
  };

  typedef uint32 ( *face_fn )( const entry &, const vec3 &, face_out & );

  fp64 time_faces( const query_set &qs, face_fn fn, face_out &o, int reps ) {
    fp64 best = 1e300;
    for( int r = 0; r < reps; ++r ) {
      uint32       prev = 0;
      timer::Timer clock;
      for( uint32 i = 0; i < qs.query_count; ++i ) {
        const uint32 j = i + ( prev >> 31 );
        prev           = fn( qs.hulls[j % qs.hull_count], qs.dirs[j], o );
      }
      const fp64 t = clock.tick() * 1e9 / qs.query_count;
      keep_value( prev );
      best = t < best ? t : best;
    }
    return best;
  }

  // Whether o's face is ref's: the same normal (to rounding).
  bool same_face( const face_out &o, const face_out &ref ) {
    return dot( o.normal, ref.normal ) > 1 - 1e-9;
  }

  std::size_t layout_bytes( const convex_hull &h, int layout ) {
    const std::size_t pos     = 24 * std::size_t( h.padded_count );
    const std::size_t normals = 24 * std::size_t( h.face_count );
    const std::size_t offsets = 8 * std::size_t( h.face_count );
    const std::size_t faces = 4 * ( std::size_t( h.face_count ) + 1 + h.face_first[h.face_count] );
    const std::size_t edges =
      4 * ( std::size_t( h.vertex_count ) + 1 + h.vertex_first[h.vertex_count] );
    switch( layout ) {
      case 0: {
        return pos + normals + offsets + faces + edges;
      }
      case 1: {
        return pos + normals + faces + edges;
      }
      case 2: {
        return pos + faces + edges;
      }
      case 3: {
        return pos + edges;
      }
      default: {
        return pos + normals + edges + 8 * std::size_t( h.face_count );
      }
    }
  }
} // namespace

int main( int argc, char **argv ) {
  const bool         small   = argc > 1 && std::strcmp( argv[1], "small" ) == 0;
  const uint32       H       = small ? 4 : 64;
  const uint32       Q       = small ? 2000 : 100000;
  const int          reps    = small ? 1 : 5;
  const uint32       sizes[] = { 16, 32, 64, 128, 256, 512, 1024 };
  mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 31 );
  mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
  xor_shift::Rng32   rng( 2026 );
  vec3              *pts  = arena.push_array<vec3>( max_points );
  vec3              *dirs = arena.push_array<vec3>( std::size_t( Q ) + 1 );
  face_out          *o    = arena.push<face_out>();
  face_out          *ref  = arena.push<face_out>();
  entry             *hs   = arena.push_array<entry>( H );
  mesh_out           m;
  const std::size_t  mesh_cap = 1 << 16;
  m.pos                       = arena.push_array<vec3f>( mesh_cap );
  m.nor                       = arena.push_array<vec3f>( mesh_cap );
  m.idx                       = arena.push_array<uint32>( 3 * mesh_cap );
  m.seen                      = arena.push_array<uint8>( mesh_cap );
  uint32 *tmp_in              = arena.push_array<uint32>( mesh_cap );
  uint32 *tmp_out             = arena.push_array<uint32>( mesh_cap );
  uint32 *tmp_ring            = arena.push_array<uint32>( mesh_cap );

  static const face_fn fns[6]   = { face_a, face_b, face_c, face_cplus, face_d, face_e };
  static const char   *fnames[] = { "A", "B", "C", "C+", "D", "E" };

  std::printf(
    "Manifold face: ns per query, best of %d runs over %u queries on %u distinct hulls, each "
    "query\nwaiting on the last; lower is better. A: normals scan, B: faces, normals computed, "
    "C: ordered\nneighbours, C+: C then a climb over faces, D: unordered neighbours. 'other' = "
    "percent of queries\nwhose face differs from A's; 'worst' = the largest angle (degrees) by "
    "which a variant's face is\nfurther from d than A's.\n",
    reps, Q, H
  );

  for( int kind = 0; kind < kind_count; ++kind ) {
    for( const uint32 target : sizes ) {
      const std::size_t mark  = arena.pos();
      fp64              verts = 0, faces = 0;
      fp64              t_build = 0, t_lean = 0, t_ofaces = 0, t_ogeom = 0;
      std::size_t       bytes[5] = { 0, 0, 0, 0, 0 };
      uint32            ring_bad = 0;
      for( uint32 i = 0; i < H; ++i ) {
        const uint32       n = make_points( kind, target, rng, pts );
        const convex_hull *h = make_convex_hull( pts, n, arena, scratch ).hull;
        scratch.reset();
        const hull_data *lean = make_hull_data( pts, n, arena, scratch ).hull;
        scratch.reset();
        {
          // Build cost: each builder again into scratch, then the two orderings.
          timer::Timer clock;
          make_convex_hull( pts, n, scratch, scratch ).hull;
          t_build += clock.tick();
          scratch.reset();
          clock.tick();
          make_hull_data( pts, n, scratch, scratch ).hull;
          t_lean += clock.tick();
          scratch.reset();
        }
        uint32      *ring = arena.push_array<uint32>( h->vertex_first[h->vertex_count] );
        timer::Timer clock;
        order_from_faces( *h, ring, tmp_in, tmp_out );
        t_ofaces += clock.tick();
        order_from_geometry( *h, tmp_ring );
        t_ogeom += clock.tick();
        // The geometric order must be the same cycle as the faces' one.
        for( uint32 v = 0; v < h->vertex_count; ++v ) {
          const uint32 b = h->vertex_first[v], e = h->vertex_first[v + 1];
          uint32       s = b;
          while( s < e && tmp_ring[s] != ring[b] ) {
            ++s;
          }
          for( uint32 k = 0; k < e - b; ++k ) {
            const uint32 g = b + ( s - b + k ) % ( e - b );
            if( s == e || tmp_ring[g] != ring[b + k] ) {
              ++ring_bad;
              break;
            }
          }
        }
        uint32 *fe = arena.push_array<uint32>( 2 * std::size_t( h->face_count ) );
        for( uint32 f = 0; f < h->face_count; ++f ) {
          fe[2 * f]     = h->face_vertices[h->face_first[f]];
          fe[2 * f + 1] = h->face_vertices[h->face_first[f] + 1];
        }
        hs[i] = { h, lean, ring, fe };
        verts += h->vertex_count;
        faces += h->face_count;
        for( int l = 0; l < 5; ++l ) {
          bytes[l] += layout_bytes( *h, l );
        }
      }

      std::printf(
        "\n%s %u: %.0f vertices, %.0f faces (mean)\n", kind_names[kind], target, verts / H,
        faces / H
      );
      std::printf(
        "  build ns per hull: make_convex_hull %.0f, make_hull_data %.0f, ring from faces %.0f, "
        "ring from geometry %.0f%s\n",
        t_build * 1e9 / H, t_lean * 1e9 / H, t_ofaces * 1e9 / H, t_ogeom * 1e9 / H,
        ring_bad ? " (geometry ring differs!)" : ""
      );
      std::printf(
        "  bytes per hull: today %zu, no offsets %zu, no normals %zu, edges only %zu, E %zu\n",
        bytes[0] / H, bytes[1] / H, bytes[2] / H, bytes[3] / H, bytes[4] / H
      );

      for( int mode = 0; mode < 2; ++mode ) {
        // mode 0: random directions; 1: tilted up to 25 degrees from a random face's normal.
        for( uint32 j = 0; j <= Q; ++j ) {
          if( mode == 0 ) {
            dirs[j] = random_unit( rng );
          } else {
            const convex_hull &h  = *hs[j % H].h;
            const uint32       f  = uint32( rng.drand( 0, h.face_count - 1e-9 ) );
            const vec3         nf = h.normals[f];
            vec3               e1, e2;
            basis( nf, e1, e2 );
            const fp64 t = std::tan( rng.drand( 0, 25 ) * 3.141592653589793 / 180 );
            const fp64 a = rng.drand( 0, 6.283185307179586 );
            dirs[j]      = norm( nf + ( e1 * std::cos( a ) + e2 * std::sin( a ) ) * t );
          }
        }
        const query_set qs = { hs, H, dirs, Q };
        fp64            ns[6];
        for( int f = 0; f < 6; ++f ) {
          ns[f] = time_faces( qs, fns[f], *o, reps );
        }
        uint32 other[6] = { 0, 0, 0, 0, 0, 0 };
        fp64   worst[6] = { 0, 0, 0, 0, 0, 0 };
        for( uint32 j = 0; j < Q; ++j ) {
          const entry &en = hs[j % H];
          face_a( en, dirs[j], *ref );
          const fp64 ca = dot( ref->normal, dirs[j] );
          for( int f = 1; f < 6; ++f ) {
            fns[f]( en, dirs[j], *o );
            if( !same_face( *o, *ref ) ) {
              ++other[f];
              const fp64 cx = dot( o->normal, dirs[j] );
              const fp64 da = std::acos( cx < 1 ? cx : 1 ) - std::acos( ca < 1 ? ca : 1 );
              const fp64 dg = da * 180 / 3.141592653589793;
              worst[f]      = dg > worst[f] ? dg : worst[f];
            }
          }
        }
        std::printf( "  %s:", mode == 0 ? "random   " : "near face" );
        for( int f = 0; f < 6; ++f ) {
          std::printf( " %s %.0f", fnames[f], ns[f] );
        }
        std::printf( " | other %%:" );
        for( int f = 1; f < 6; ++f ) {
          std::printf( " %s %.2f", fnames[f], 100.0 * other[f] / Q );
        }
        std::printf( " | worst deg:" );
        for( int f = 1; f < 6; ++f ) {
          std::printf( " %s %.2f", fnames[f], worst[f] );
        }
        std::printf( "\n" );
      }

      // Debug mesh: ns per mesh, best of reps, cycling over the hulls.
      {
        const uint32 calls  = small ? 16 : ( 4000000 / ( uint32( verts / H ) + 16 ) );
        fp64         t[5]   = { 1e300, 1e300, 1e300, 1e300, 1e300 };
        uint32       tri[5] = { 0, 0, 0, 0, 0 };
        for( int r = 0; r < reps; ++r ) {
          for( int vk = 0; vk < 5; ++vk ) {
            uint32       acc = 0;
            timer::Timer clock;
            for( uint32 c = 0; c < calls; ++c ) {
              const entry &en = hs[c % H];
              switch( vk ) {
                case 0: {
                  acc += mesh_a( en, m, false );
                } break;
                case 1: {
                  acc += mesh_a( en, m, true );
                } break;
                case 2: {
                  acc += mesh_c( *en.h, en.ring, m );
                } break;
                case 3: {
                  order_from_geometry( *en.h, tmp_ring );
                  acc += mesh_c( *en.h, tmp_ring, m );
                } break;
                case 4: {
                  acc += mesh_e( en, m );
                } break;
              }
            }
            const fp64 ns = clock.tick() * 1e9 / calls;
            keep_value( acc );
            t[vk]   = ns < t[vk] ? ns : t[vk];
            tri[vk] = acc;
          }
        }
        std::printf(
          "  debug mesh ns: A %.0f, B %.0f, C %.0f, D %.0f, E %.0f%s\n", t[0], t[1], t[2], t[3],
          t[4],
          ( tri[0] == tri[1] && tri[0] == tri[2] && tri[0] == tri[3] && tri[0] == tri[4] ) ?
            "" :
            " (triangle counts differ!)"
        );
      }
      arena.pop( arena.pos() - mark );
    }
  }
  return 0;
}
