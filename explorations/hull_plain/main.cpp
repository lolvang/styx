// The plain hull build (plan 9b, step 9's gift-wrap question): below some tens of points,
// Quickhull's general machinery (bucketed face mesh, work arrays, point blocks, the triangle
// merge) costs most of a build, and gift wrapping (dropped since) beat it on shapes whose faces
// have four or more corners. This tries a plain incremental build for few points: the grid hull's
// own build (geometric::helpers::gh_build) in fp64 with unit normals and Quickhull's tolerance, its
// faces joined into polygons as it goes out. It writes through the library's form and polygon hull,
// as make_polygon_hull does, so the times compare like for like.
//
//   hull_plain            every shape: checks against Quickhull, then the timing table
//   hull_plain <shape> <builder> <seconds>
//                         one build in a loop, for the profiler (builder: plain, furthest,
//                         extremes, filter, library, quickhull, grid)
//
// The shapes are hull_matrix's polytopes (simple shapes a program builds at run time, no noise)
// and a few round ones of 8 to 64 points.
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;

namespace {

  fp64 ns_since( int64 t0 ) { return fp64( os::ticks() - t0 ) * os::tick_seconds() * 1e9; }

  // ---- Shapes ------------------------------------------------------------------------------

  uint64 rng_state = 1;

  fp64 uniform() { // in [-1, 1)
    rng_state ^= rng_state << 13;
    rng_state ^= rng_state >> 7;
    rng_state ^= rng_state << 17;
    return fp64( rng_state >> 11 ) / 9007199254740992.0 * 2 - 1;
  }

  vec3 jittered( const vec3 &p, fp64 amount ) {
    return p + vec3( uniform(), uniform(), uniform() ) * amount;
  }

  vec3 turned( const vec3 &p ) {
    const vec3 k = vec3( 1, 2, 3 ) / std::sqrt( 14.0 );
    const fp64 c = std::cos( 0.7 ), s = std::sin( 0.7 );
    return p * c + cross( k, p ) * s + k * ( dot( k, p ) * ( 1 - c ) );
  }

  // Every ( +-a, +-b, +-c ) in its three rotations (or all six orders), once each.
  uint32 add_signed( vec3 *p, uint32 n, fp64 a, fp64 b, fp64 c, bool all_orders ) {
    const int orders = all_orders ? 6 : 3;
    for( int o = 0; o < orders; ++o ) {
      for( int sgn = 0; sgn < 8; ++sgn ) {
        const fp64 x = sgn & 1 ? -a : a, y = sgn & 2 ? -b : b, z = sgn & 4 ? -c : c;
        const fp64 v[6][3] = { { x, y, z }, { y, z, x }, { z, x, y },
                               { y, x, z }, { x, z, y }, { z, y, x } };
        const vec3 q( v[o][0], v[o][1], v[o][2] );
        bool       seen = false;
        for( uint32 k = 0; k < n; ++k ) {
          seen = seen || ( p[k].x == q.x && p[k].y == q.y && p[k].z == q.z );
        }
        if( !seen ) {
          p[n++] = q;
        }
      }
    }
    return n;
  }

  uint32 add_ring( vec3 *p, uint32 n, uint32 m, fp64 y, fp64 r, fp64 turn, fp64 cx, fp64 cz ) {
    for( uint32 i = 0; i < m; ++i ) {
      const fp64 a = 6.283185307179586 * ( fp64( i ) + turn ) / fp64( m );
      p[n++]       = vec3( cx + r * std::cos( a ), y, cz + r * std::sin( a ) );
    }
    return n;
  }

  const char *const shape_names[] = {
    "box 8",
    "cube 8",
    "wedge 6",
    "parallelepiped 8",
    "tapered box 8",
    "rotated box 8",
    "cut box 10",
    "prism 12",
    "sheared hex 12",
    "taper. hex 12",
    "prism 16",
    "dodecahedron 20",
    "rot. dodeca. 20",
    "trunc. oct. 24",
    "prism 48",
    "antiprism 10",
    "cuboctahedron 12",
    "icosidodeca. 30",
    "icosahedron 12",
    "jit. octa. 6",
    "irreg. hexa. 8",
    "jit. icosa. 12",
    "jit. dodeca. 20",
    "sphere 8",
    "sphere 16",
    "sphere 32",
    "sphere 64",
    // noisy: within or near the tolerance (1e-3 of half the bounding box diagonal)
    "box 8 jit. 1e-4",
    "box 8 jit. 1e-6",
    "box 8 dup. 16",
    "box 26 face pts",
    "box 26 face 1e-5",
    "box 26 face 1e-3",
    "prism 12 jit 1e-5",
    "dodeca. 20 1e-4",
    "sphere 64 dup. 128",
    // larger, for the crossover with Quickhull
    "sphere 128",
    "sphere 256",
    "sphere 512",
    "ball 64",
    "ball 128",
    "ball 256",
    "ball 512",
    "ball 1024",
    "cube 256",
    "cube 1024",
  };
  const int shape_count = int( sizeof( shape_names ) / sizeof( shape_names[0] ) );

  uint32 make_shape( int k, vec3 *p ) {
    const fp64 phi = 0.5 * ( 1 + std::sqrt( 5.0 ) );
    rng_state      = 0x9E3779B97F4A7C15ull + uint64( k ) * 977;
    uint32      n  = 0;
    const char *s  = shape_names[k];
    if(
      std::strcmp( s, "box 8" ) == 0 || std::strcmp( s, "rotated box 8" ) == 0 ||
      std::strcmp( s, "cube 8" ) == 0 || std::strcmp( s, "parallelepiped 8" ) == 0 ||
      std::strcmp( s, "irreg. hexa. 8" ) == 0 || std::strcmp( s, "cut box 10" ) == 0
    ) {
      const bool cube = s[0] == 'c' && s[1] == 'u';
      const vec3 h    = cube || s[0] == 'i' ? vec3( 1, 1, 1 ) :
                        s[0] == 'p'         ? vec3( 1, 0.5, 0.5 ) :
                                              vec3( 1, 0.5, 0.25 );
      for( uint32 i = 0; i < 8; ++i ) {
        const vec3 c( i & 1 ? h.x : -h.x, i & 2 ? h.y : -h.y, i & 4 ? h.z : -h.z );
        if( s[0] == 'p' ) {
          p[n++] =
            vec3( c.x + 0.5 * c.y + 0.2 * c.z, 0.1 * c.x + c.y + 0.3 * c.z, 0.4 * c.y + c.z );
        } else if( s[0] == 'i' ) {
          p[n++] = jittered( c, 0.2 );
        } else if( s[0] == 'r' ) {
          p[n++] = turned( c );
        } else if( s[1] == 'u' && s[2] == 't' && i == 7 ) {
          p[n++] = c - vec3( 0.4, 0, 0 );
          p[n++] = c - vec3( 0, 0.2, 0 );
          p[n++] = c - vec3( 0, 0, 0.1 );
        } else {
          p[n++] = c;
        }
      }
    } else if( std::strcmp( s, "wedge 6" ) == 0 ) {
      const vec3 t[3] = { vec3( -1, 0, -0.6 ), vec3( 1, 0, -0.6 ), vec3( 0, 0, 0.8 ) };
      for( uint32 i = 0; i < 6; ++i ) {
        const fp64 y = i < 3 ? -0.5 : 0.5;
        p[n++]       = t[i % 3] + vec3( 0.3 * y, y, 0 );
      }
    } else if( std::strcmp( s, "tapered box 8" ) == 0 ) {
      for( uint32 i = 0; i < 8; ++i ) {
        const bool top = ( i & 4 ) != 0;
        const fp64 hx = top ? 0.6 : 1, hz = top ? 0.3 : 0.5;
        p[n++] = vec3(
          ( i & 1 ? hx : -hx ) + ( top ? 0.2 : 0 ), top ? 0.4 : -0.4,
          ( i & 2 ? hz : -hz ) + ( top ? 0.1 : 0 )
        );
      }
    } else if( std::strncmp( s, "prism", 5 ) == 0 ) {
      const uint32 m = uint32( std::atoi( s + 6 ) ) / 2;
      n              = add_ring( p, n, m, -0.5, 1, 0, 0, 0 );
      n              = add_ring( p, n, m, 0.5, 1, 0, 0, 0 );
    } else if( std::strncmp( s, "antiprism", 9 ) == 0 ) {
      n = add_ring( p, n, 5, -0.5, 1, 0, 0, 0 );
      n = add_ring( p, n, 5, 0.5, 1, 0.5, 0, 0 );
    } else if( std::strcmp( s, "sheared hex 12" ) == 0 ) {
      n = add_ring( p, n, 6, -0.5, 1, 0, 0, 0 );
      n = add_ring( p, n, 6, 0.5, 1, 0, 0.4, 0.25 );
    } else if( std::strcmp( s, "taper. hex 12" ) == 0 ) {
      n = add_ring( p, n, 6, -0.5, 1, 0, 0, 0 );
      n = add_ring( p, n, 6, 0.5, 0.6, 0, 0.2, 0 );
    } else if( std::strstr( s, "dodeca" ) != nullptr && s[0] != 'i' ) {
      n = add_signed( p, n, 1, 1, 1, false );
      n = add_signed( p, n, 0, 1 / phi, phi, false );
      for( uint32 i = 0; i < n; ++i ) {
        p[i] = s[0] == 'r' ? turned( p[i] ) : s[0] == 'j' ? jittered( p[i], 0.1 ) : p[i];
      }
    } else if( std::strcmp( s, "trunc. oct. 24" ) == 0 ) {
      n = add_signed( p, n, 0, 1, 2, true );
    } else if( std::strcmp( s, "cuboctahedron 12" ) == 0 ) {
      n = add_signed( p, n, 1, 1, 0, true );
    } else if( std::strcmp( s, "icosidodeca. 30" ) == 0 ) {
      n = add_signed( p, n, 0, 0, phi, false );
      n = add_signed( p, n, 0.5, 0.5 * phi, 0.5 * phi * phi, false );
    } else if( std::strstr( s, "icosa" ) != nullptr ) {
      n = add_signed( p, n, 0, 1, phi, false );
      for( uint32 i = 0; s[0] == 'j' && i < n; ++i ) {
        p[i] = jittered( p[i], 0.15 );
      }
    } else if( std::strcmp( s, "jit. octa. 6" ) == 0 ) {
      n = add_signed( p, n, 1, 0, 0, false );
      for( uint32 i = 0; i < n; ++i ) {
        p[i] = jittered( p[i], 0.15 );
      }
    } else if( std::strncmp( s, "box 8 jit.", 10 ) == 0 || std::strcmp( s, "box 8 dup. 16" ) == 0 ) {
      const fp64 amount = s[6] == 'j' ? std::atof( s + 11 ) : 1e-9;
      for( uint32 i = 0; i < 8; ++i ) {
        const vec3 c( i & 1 ? 1 : -1, i & 2 ? 0.5 : -0.5, i & 4 ? 0.25 : -0.25 );
        p[n++] = jittered( c, amount );
        if( s[6] == 'd' ) {
          p[n++] = jittered( c, amount );
        }
      }
    } else if( std::strncmp( s, "box 26 face", 11 ) == 0 ) {
      // the corners, the edge middles and the face middles: coplanar points on every face
      const fp64 amount = s[11] == ' ' ? std::atof( s + 12 ) : 0;
      for( int x = -1; x <= 1; ++x ) {
        for( int y = -1; y <= 1; ++y ) {
          for( int z = -1; z <= 1; ++z ) {
            if( x != 0 || y != 0 || z != 0 ) {
              const vec3 c( x, 0.5 * y, 0.25 * z );
              const bool corner = x != 0 && y != 0 && z != 0;
              p[n++]            = corner ? c : jittered( c, amount );
            }
          }
        }
      }
    } else if( std::strcmp( s, "prism 12 jit 1e-5" ) == 0 ) {
      n = add_ring( p, n, 6, -0.5, 1, 0, 0, 0 );
      n = add_ring( p, n, 6, 0.5, 1, 0, 0, 0 );
      for( uint32 i = 0; i < n; ++i ) {
        p[i] = jittered( p[i], 1e-5 );
      }
    } else if( std::strcmp( s, "dodeca. 20 1e-4" ) == 0 ) {
      n = add_signed( p, n, 1, 1, 1, false );
      n = add_signed( p, n, 0, 1 / phi, phi, false );
      for( uint32 i = 0; i < n; ++i ) {
        p[i] = jittered( p[i], 1e-4 );
      }
    } else if( std::strcmp( s, "sphere 64 dup. 128" ) == 0 ) {
      while( n < 128 ) {
        const vec3 q( uniform(), uniform(), uniform() );
        if( len_sqr( q ) <= 1 && len_sqr( q ) > 1e-6 ) {
          p[n++] = q / len( q );
          p[n++] = jittered( q / len( q ), 1e-9 );
        }
      }
    } else if( std::strncmp( s, "ball", 4 ) == 0 ) {
      const uint32 m = uint32( std::atoi( s + 5 ) );
      while( n < m ) {
        const vec3 q( uniform(), uniform(), uniform() );
        if( len_sqr( q ) <= 1 ) {
          p[n++] = q;
        }
      }
    } else if( std::strncmp( s, "cube", 4 ) == 0 && s[5] != '8' ) {
      const uint32 m = uint32( std::atoi( s + 5 ) );
      while( n < m ) {
        p[n++] = vec3( uniform(), uniform(), uniform() );
      }
    } else if( std::strncmp( s, "sphere", 6 ) == 0 ) {
      const uint32 m = uint32( std::atoi( s + 7 ) );
      while( n < m ) {
        const vec3 q( uniform(), uniform(), uniform() );
        if( len_sqr( q ) <= 1 && len_sqr( q ) > 1e-6 ) {
          p[n++] = q / len( q );
        }
      }
    }
    return n;
  }

  // ---- The plain build ---------------------------------------------------------------------

  // A triangle of the hull: corners counter-clockwise seen from outside, the face across each
  // edge (edge e runs from v[e] to v[( e + 1 ) % 3]), its unit normal and offset, and the
  // points above it as a list through next.
  struct sh_face {
    vec3   n;
    fp64   d; // dot( n, p ) == d on the plane
    uint32 v[3];
    uint32 adj[3];
    uint32 head;
    uint32 mark;
    bool   alive;
    bool   queued;
  };

  constexpr uint32 sh_none = ~uint32( 0 );

  struct sh_rim {
    uint32 a, b, g, ge;
  };

  inline fp64 sh_height( const sh_face &f, const vec3 &p ) { return dot( f.n, p ) - f.d; }

  inline void sh_plane( sh_face &f, const vec3 *p ) {
    const vec3 a = p[f.v[0]];
    const vec3 c = cross( p[f.v[1]] - a, p[f.v[2]] - a );
    f.n          = c / len( c );
    f.d          = dot( f.n, a );
  }

  // Which of Quickhull's cheaper tricks the plain build uses.
  struct plain_options {
    bool furthest = false; // a point goes to the face it is furthest above, not the first
    bool extremes = false; // the broad phase: the 14 directions' extremes first, then the rest
    bool filter   = false; // Quickhull's filter of surely-inside points before the build
  };

  // The working state of one plain build.
  struct sh_build {
    const vec3 *p;
    uint32      n;
    fp64        eps, tol;
    sh_face    *faces;
    uint32     *spare, *next, *work, *stack, *seen, *opened, *loose, *fresh;
    sh_rim     *rim;
    uint32      spares, used, works, search;
    bool        furthest;
  };

  // Puts point q on the list of the face among faces[ list[0 .. count) ] it is above by more
  // than the tolerance (the first, or the furthest), queueing that face; inside otherwise.
  void sh_assign( sh_build &b, uint32 q, const uint32 *list, uint32 count ) {
    uint32 to  = sh_none;
    fp64   top = b.tol;
    for( uint32 j = 0; j < count; ++j ) {
      const fp64 h = sh_height( b.faces[list[j]], b.p[q] );
      if( h > top ) {
        top = h;
        to  = list[j];
        if( !b.furthest ) {
          break;
        }
      }
    }
    if( to == sh_none ) {
      return;
    }
    sh_face &f = b.faces[to];
    if( !f.queued ) {
      f.queued          = true;
      b.work[b.works++] = to;
    }
    b.next[q] = f.head;
    f.head    = q;
  }

  // Adds the queued faces' eyes until no face has points above it.
  void sh_expand( sh_build &b ) {
    while( b.works > 0 ) {
      const uint32 f0    = b.work[--b.works];
      b.faces[f0].queued = false;
      if( !b.faces[f0].alive || b.faces[f0].head == sh_none ) {
        continue;
      }
      uint32 eye = b.faces[f0].head;
      fp64   top = sh_height( b.faces[f0], b.p[eye] );
      for( uint32 q = b.next[eye]; q != sh_none; q = b.next[q] ) {
        const fp64 h = sh_height( b.faces[f0], b.p[q] );
        if( h > top ) {
          top = h;
          eye = q;
        }
      }
      ++b.search;
      const uint32 s    = b.search;
      uint32       tops = 0, seens = 0, rims = 0;
      b.faces[f0].mark = 2 * s;
      b.stack[tops++]  = f0;
      while( tops > 0 ) {
        const uint32 f  = b.stack[--tops];
        b.seen[seens++] = f;
        for( uint32 x = 0; x < 3; ++x ) {
          const uint32 g = b.faces[f].adj[x];
          if( b.faces[g].mark == 2 * s ) {
            continue;
          }
          // visible: the eye above it by more than the rounding (a coplanar neighbour stays)
          if( b.faces[g].mark != 2 * s + 1 && sh_height( b.faces[g], b.p[eye] ) > b.eps ) {
            b.faces[g].mark = 2 * s;
            b.stack[tops++] = g;
            continue;
          }
          b.faces[g].mark = 2 * s + 1;
          const uint32 u = b.faces[f].v[x], w = b.faces[f].v[( x + 1 ) % 3];
          uint32       ge = 0;
          while( !( b.faces[g].v[ge] == w && b.faces[g].v[( ge + 1 ) % 3] == u ) ) {
            ++ge;
          }
          b.rim[rims++] = sh_rim{ u, w, g, ge };
        }
      }
      uint32 looses = 0;
      for( uint32 k = 0; k < seens; ++k ) {
        sh_face &f = b.faces[b.seen[k]];
        for( uint32 q = f.head; q != sh_none; q = b.next[q] ) {
          if( q != eye ) {
            b.loose[looses++] = q;
          }
        }
        f.alive             = false;
        f.head              = sh_none;
        b.spare[b.spares++] = b.seen[k];
      }
      for( uint32 k = 0; k < rims; ++k ) {
        const bool   brand = b.spares == 0;
        const uint32 slot  = brand ? b.used++ : b.spare[--b.spares];
        sh_face     &f     = b.faces[slot];
        if( brand ) {
          f.queued = false;
        }
        f.v[0]   = b.rim[k].a;
        f.v[1]   = b.rim[k].b;
        f.v[2]   = eye;
        f.adj[0] = b.rim[k].g;
        f.head   = sh_none;
        f.mark   = 0;
        f.alive  = true;
        sh_plane( f, b.p );
        b.faces[b.rim[k].g].adj[b.rim[k].ge] = slot;
        b.opened[b.rim[k].a]                 = slot;
        b.fresh[k]                           = slot;
      }
      for( uint32 k = 0; k < rims; ++k ) {
        const uint32 f    = b.fresh[k];
        const uint32 g    = b.opened[b.rim[k].b];
        b.faces[f].adj[1] = g;
        b.faces[g].adj[2] = f;
      }
      for( uint32 k = 0; k < looses; ++k ) {
        sh_assign( b, b.loose[k], b.fresh, rims );
      }
    }
  }

  // The first tetrahedron's corners, as Quickhull picks them: the two furthest apart among
  // pair[0 .. pairs) (extremes, so that they are corners of the hull and not a point a
  // tolerance inside one), then from cand[0 .. count) the point furthest from their line and the
  // one furthest from their plane. False when they are flat within the tolerance.
  bool sh_tetrahedron(
    const vec3 *p, const uint32 *pair, uint32 pairs, const uint32 *cand, uint32 count, fp64 tol,
    uint32 *v
  ) {
    uint32 a = pair[0], b = pair[0];
    fp64   best = 0;
    for( uint32 x = 0; x < pairs; ++x ) {
      for( uint32 y = x + 1; y < pairs; ++y ) {
        const fp64 d = len_sqr( p[pair[y]] - p[pair[x]] );
        if( d > best ) {
          best = d;
          a    = pair[x];
          b    = pair[y];
        }
      }
    }
    if( best <= 0 ) {
      return false;
    }
    uint32 c = a;
    best     = 0;
    for( uint32 k = 0; k < count; ++k ) {
      const fp64 d = len_sqr( cross( p[b] - p[a], p[cand[k]] - p[a] ) );
      if( d > best ) {
        best = d;
        c    = cand[k];
      }
    }
    if( best <= 0 ) {
      return false;
    }
    sh_face base;
    base.v[0] = a;
    base.v[1] = b;
    base.v[2] = c;
    sh_plane( base, p );
    uint32 e = a;
    best     = 0;
    for( uint32 k = 0; k < count; ++k ) {
      const fp64 h = fabs( sh_height( base, p[cand[k]] ) );
      if( h > best ) {
        best = h;
        e    = cand[k];
      }
    }
    v[0] = a;
    v[1] = b;
    v[2] = c;
    v[3] = e;
    return best > tol;
  }

  // The hull of n points as the library's polygon hull: Quickhull on plain arrays, a point
  // counting as outside a face above Quickhull's default tolerance, the faces within 64
  // roundings of one plane joined into a polygon, and its centroid. The hull is nullptr when the
  // points are flat or fewer than a tetrahedron; the caller builds those with Quickhull.
  polygon_hull_placed plain_hull(
    const vec3 *input, uint32 n_input, mem::arena_ref out, mem::arena_ref scratch,
    const plain_options &o
  ) {
    if( n_input < 4 ) {
      return { nullptr, vec3( 0, 0, 0 ) };
    }
    const usize mark = scratch.pos();
    const vec3 *p    = input;
    uint32      n    = n_input;
    if( o.filter ) {
      vec3                         *kept   = scratch.push_array<vec3>( n );
      geometric::helpers::qh_spread spread = geometric::helpers::qh_spread_of( input, n, true );
      n                                    = geometric::helpers::qh_filter(
        input, n, spread, kept, 8, geometric::helpers::qh_filter_limits{ 16, 8 }, scratch
      );
      p = n < n_input ? kept : input; // nothing is written when nothing is dropped
    }
    // Tolerances as Quickhull's: the rounding from the coordinates, the lean tolerance from
    // half the bounding box diagonal.
    vec3 lo = p[0], hi = p[0];
    fp64 big = 0;
    for( uint32 i = 0; i < n; ++i ) {
      lo  = vec3( fmin( lo.x, p[i].x ), fmin( lo.y, p[i].y ), fmin( lo.z, p[i].z ) );
      hi  = vec3( fmax( hi.x, p[i].x ), fmax( hi.y, p[i].y ), fmax( hi.z, p[i].z ) );
      big = fmax( big, fabs( p[i].x ) + fabs( p[i].y ) + fabs( p[i].z ) );
    }
    sh_build b;
    b.p             = p;
    b.n             = n;
    b.eps           = 3 * big * DBL_EPSILON;
    b.tol           = fmax( hull_default_tolerance * 0.5 * len( hi - lo ), b.eps );
    b.furthest      = o.furthest;
    const fp64 flat = 64 * b.eps; // faces this close to one plane are one polygon

    // The candidates for the first tetrahedron and the first pass: the extremes, or every point.
    uint32 *cand  = scratch.push_array<uint32>( n );
    uint8  *first = scratch.push_array<uint8>( n );
    uint32  cands = 0;
    std::memset( first, 0, n );
    if( o.extremes ) {
      const int                           pairs = geometric::helpers::qh_pairs;
      const batch::direction_extremes_res ext   = batch::direction_extremes( p, n, pairs );
      for( int k = 0; k < 2 * pairs; ++k ) {
        const uint32 at = k < pairs ? ext.along[k] : ext.against[k - pairs];
        if( first[at] == 0 ) {
          first[at]     = 1;
          cand[cands++] = at;
        }
      }
    }
    // The six axis extremes, for the tetrahedron's first edge.
    uint32 axis[6] = { 0, 0, 0, 0, 0, 0 };
    for( uint32 i = 1; i < n; ++i ) {
      axis[0] = p[i].x < p[axis[0]].x ? i : axis[0];
      axis[1] = p[i].x > p[axis[1]].x ? i : axis[1];
      axis[2] = p[i].y < p[axis[2]].y ? i : axis[2];
      axis[3] = p[i].y > p[axis[3]].y ? i : axis[3];
      axis[4] = p[i].z < p[axis[4]].z ? i : axis[4];
      axis[5] = p[i].z > p[axis[5]].z ? i : axis[5];
    }
    // As Quickhull's lean start: on a noisy side the axis extreme is the noisiest point, which
    // would stay a vertex, so a point within the tolerance of the extreme ties, and of the ties
    // the one furthest from the bounding box's middle (the side's corner) is taken.
    {
      const vec3 mid      = ( lo + hi ) * 0.5;
      const fp64 bound[6] = { p[axis[0]].x + b.tol, p[axis[1]].x - b.tol, p[axis[2]].y + b.tol,
                              p[axis[3]].y - b.tol, p[axis[4]].z + b.tol, p[axis[5]].z - b.tol };
      fp64       key[6];
      for( int x = 0; x < 6; ++x ) {
        key[x] = len_sqr( p[axis[x]] - mid );
      }
      for( uint32 i = 0; i < n; ++i ) {
        const bool in[6] = { p[i].x <= bound[0], p[i].x >= bound[1], p[i].y <= bound[2],
                             p[i].y >= bound[3], p[i].z <= bound[4], p[i].z >= bound[5] };
        const fp64 k     = len_sqr( p[i] - mid );
        for( int x = 0; x < 6; ++x ) {
          if( in[x] && k > key[x] ) {
            key[x]  = k;
            axis[x] = i;
          }
        }
      }
    }
    uint32 v[4];
    for( int x = 0; o.extremes && x < 6; ++x ) {
      if( first[axis[x]] == 0 ) {
        first[axis[x]] = 1;
        cand[cands++]  = axis[x];
      }
    }
    if( !o.extremes || !sh_tetrahedron( p, axis, 6, cand, cands, b.tol, v ) ) {
      cands = 0;
      for( uint32 i = 0; i < n; ++i ) {
        cand[cands++] = i;
        first[i]      = 1;
      }
      if( !sh_tetrahedron( p, axis, 6, cand, cands, b.tol, v ) ) {
        scratch.pop( scratch.pos() - mark );
        return { nullptr, vec3( 0, 0, 0 ) }; // flat within the tolerance
      }
    }

    const uint32 room = 2 * n + 8;
    b.faces           = scratch.push_array<sh_face>( room );
    b.spare           = scratch.push_array<uint32>( room );
    b.next            = scratch.push_array<uint32>( n );
    b.work            = scratch.push_array<uint32>( room );
    b.stack           = scratch.push_array<uint32>( room );
    b.seen            = scratch.push_array<uint32>( room );
    b.rim             = scratch.push_array<sh_rim>( room );
    b.fresh           = scratch.push_array<uint32>( room );
    b.opened          = scratch.push_array<uint32>( n );
    b.loose           = scratch.push_array<uint32>( n );
    b.spares = b.used = b.works = 0;
    b.search                    = 1;

    sh_face base;
    base.v[0] = v[0];
    base.v[1] = v[1];
    base.v[2] = v[2];
    sh_plane( base, p );
    const uint32 tv[4][3] =
      { { v[0], v[1], v[2] }, { v[0], v[3], v[1] }, { v[1], v[3], v[2] }, { v[2], v[3], v[0] } };
    const bool flip = sh_height( base, p[v[3]] ) > 0;
    for( uint32 k = 0; k < 4; ++k ) {
      sh_face &f = b.faces[b.used++];
      f.v[0]     = tv[k][0];
      f.v[1]     = flip ? tv[k][2] : tv[k][1];
      f.v[2]     = flip ? tv[k][1] : tv[k][2];
      f.head     = sh_none;
      f.mark     = 0;
      f.alive    = true;
      f.queued   = false;
      sh_plane( f, p );
    }
    for( uint32 k = 0; k < 4; ++k ) {
      for( uint32 x = 0; x < 3; ++x ) {
        const uint32 u = b.faces[k].v[x], w = b.faces[k].v[( x + 1 ) % 3];
        for( uint32 j = 0; j < 4; ++j ) {
          for( uint32 g = 0; g < 3; ++g ) {
            if( b.faces[j].v[g] == w && b.faces[j].v[( g + 1 ) % 3] == u ) {
              b.faces[k].adj[x] = j;
            }
          }
        }
      }
    }
    // The first pass: the candidates (the extremes, or every point) onto the tetrahedron.
    const uint32 tet[4] = { 0, 1, 2, 3 };
    for( uint32 k = 0; k < cands; ++k ) {
      const uint32 q = cand[k];
      if( q != v[0] && q != v[1] && q != v[2] && q != v[3] ) {
        sh_assign( b, q, tet, 4 );
      }
    }
    sh_expand( b );
    // With the extremes first, the rest onto the hull of the extremes, then on.
    if( o.extremes && cands < n ) {
      uint32 lives = 0;
      for( uint32 f = 0; f < b.used; ++f ) {
        if( b.faces[f].alive ) {
          b.fresh[lives++] = f;
        }
      }
      for( uint32 i = 0; i < n; ++i ) {
        if( first[i] == 0 ) {
          sh_assign( b, i, b.fresh, lives );
        }
      }
      sh_expand( b );
    }

    // The polygons: faces within `flat` of one plane joined across edges, each group's outline
    // walked, corners on a straight edge dropped. The group's normal is the area-weighted sum.
    sh_face *faces = b.faces;
    uint32  *stack = b.stack, *seen = b.seen;
    uint32   used  = b.used;
    uint32   alive = 0;
    for( uint32 f = 0; f < used; ++f ) {
      alive += faces[f].alive ? 1 : 0;
    }
    uint32                      *group = scratch.push_array<uint32>( used );
    uint32                      *after = scratch.push_array<uint32>( n );
    uint32                      *loop  = scratch.push_array<uint32>( n + 1 );
    geometric::helpers::qh_polys polys( scratch, alive, 3 * alive );
    for( uint32 f = 0; f < used; ++f ) {
      group[f] = sh_none;
    }
    for( uint32 f0 = 0; f0 < used; ++f0 ) {
      if( !faces[f0].alive || group[f0] != sh_none ) {
        continue;
      }
      const sh_face &p0   = faces[f0];
      uint32         tops = 0, members = 0;
      group[f0]     = f0;
      stack[tops++] = f0;
      vec3 sum( 0, 0, 0 );
      while( tops > 0 ) {
        const uint32 f   = stack[--tops];
        seen[members++]  = f;
        const sh_face &t = faces[f];
        sum += cross( p[t.v[1]] - p[t.v[0]], p[t.v[2]] - p[t.v[0]] );
        for( uint32 x = 0; x < 3; ++x ) {
          const uint32 g = t.adj[x];
          if( group[g] != sh_none ) {
            continue;
          }
          bool same = true;
          for( uint32 k = 0; k < 3 && same; ++k ) {
            same = fabs( sh_height( p0, p[faces[g].v[k]] ) ) <= flat;
          }
          if( same ) {
            group[g]      = f0;
            stack[tops++] = g;
          }
        }
      }
      uint32 start = sh_none;
      for( uint32 k = 0; k < members; ++k ) {
        const sh_face &f = faces[seen[k]];
        for( uint32 x = 0; x < 3; ++x ) {
          if( group[f.adj[x]] != f0 ) {
            after[f.v[x]] = f.v[( x + 1 ) % 3];
            start         = f.v[x];
          }
        }
      }
      uint32 corners = 0;
      uint32 v       = start;
      do {
        loop[corners++] = v;
        v               = after[v];
      } while( v != start && corners <= n );
      for( uint32 k = 0; k < corners; ++k ) {
        const vec3 u = p[loop[k]] - p[loop[k == 0 ? corners - 1 : k - 1]];
        const vec3 w = p[loop[k + 1 == corners ? 0 : k + 1]] - p[loop[k]];
        if( len_sqr( cross( u, w ) ) > flat * flat * len_sqr( u ) ) {
          polys.verts.push( loop[k] );
        }
      }
      polys.close( sum / len( sum ) );
    }
    const geometric::helpers::qh_mass   mass   = geometric::helpers::qh_mass_of( p, polys );
    const geometric::helpers::qh_target target = { scratch, false, b.tol, 0, 0, true, false };
    const geometric::helpers::hull_form form =
      geometric::helpers::qh_write(
        p, n, polys, nullptr, 0, 3, mass.volume, mass.centroid, target, scratch
      )
        .form;
    const polygon_hull *r = geometric::helpers::hull_form_polygons( form, out, scratch );
    if( !out.same_arena( scratch ) ) {
      scratch.pop( scratch.pos() - mark );
    }
    return { r, form.centroid };
  }

  // ---- Builders ----------------------------------------------------------------------------

  enum builder {
    build_plain,
    build_furthest,
    build_extremes,
    build_filter,
    build_library,
    build_quickhull,
    build_grid,
    builder_count
  };
  const char *const builder_names[] = { "plain",   "furthest",  "extremes", "filter",
                                        "library", "quickhull", "grid" };

  NOINL polygon_hull_placed
    kit_build( builder b, const vec3 *p, uint32 n, mem::arena_ref out, mem::arena_ref scratch ) {
    switch( b ) {
      case build_plain:
      case build_furthest:
      case build_extremes:
      case build_filter: {
        plain_options o;
        o.furthest                  = b == build_furthest;
        o.extremes                  = b == build_extremes;
        o.filter                    = b == build_filter;
        const polygon_hull_placed h = plain_hull( p, n, out, scratch, o );
        if( h.hull != nullptr ) {
          return h;
        }
        return make_polygon_hull( p, n, out, scratch );
      } break;
      case build_library: {
        return make_polygon_hull( p, n, out, scratch );
      } break;
      case build_quickhull: {
        quickhull_options o;
        o.plain_points = 0; // the lean build's own machinery
        return make_polygon_hull( p, n, out, scratch, o );
      } break;
      default: {
        return make_polygon_hull( p, n, out, scratch, grid_hull_options() );
      } break;
    }
  }

  // The largest distance of a point outside the hull's face planes, the hull placed at its
  // centroid c.
  fp64 outside( const polygon_hull &h, const vec3 &c, const vec3 *p, uint32 n ) {
    fp64 worst = 0;
    for( uint32 i = 0; i < n; ++i ) {
      for( uint32 f = 0; f < h.face_count; ++f ) {
        const fp64 d = h.nx[f] * ( p[i].x - c.x ) + h.ny[f] * ( p[i].y - c.y ) +
                       h.nz[f] * ( p[i].z - c.z ) - h.offsets[f];
        worst        = d > worst ? d : worst;
      }
    }
    return worst;
  }

} // namespace

int main( int argc, char **argv ) {
  mem::growing_arena out( 1 << 16, 1 << 16, 1 << 26 );
  mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 26 );
  static vec3        p[1024];
  if( argc == 4 ) {
    const int k = std::atoi( argv[1] );
    builder   b = build_plain;
    for( int i = 0; i < builder_count; ++i ) {
      b = std::strcmp( argv[2], builder_names[i] ) == 0 ? builder( i ) : b;
    }
    const uint32 n     = make_shape( k, p );
    const fp64   limit = std::atof( argv[3] );
    const int64  t0    = os::ticks();
    long         built = 0;
    while( ns_since( t0 ) * 1e-9 < limit ) {
      for( int r = 0; r < 1000; ++r ) {
        keep_value( kit_build( b, p, n, out, scratch ).hull->face_count );
        out.reset();
        scratch.reset();
      }
      built += 1000;
    }
    std::printf(
      "%s, %s: %ld builds, %.0f ns each\n", shape_names[k], builder_names[b], built,
      ns_since( t0 ) / fp64( built )
    );
    return 0;
  }
  const bool skip_time = argc == 2 && std::strcmp( argv[1], "check" ) == 0;

  // Checks: every build's counts and volume against Quickhull's, and the input outside.
  std::printf(
    "### Checks\n\nvertices / faces of each build, then the plain builds' volume over "
    "Quickhull's (1 is the same hull) and the input's furthest point outside their planes, over "
    "half the bounding box diagonal (the tolerance is 1e-3).\n\n"
  );
  std::printf(
    "| shape | plain | furthest | extremes | filter | library | quickhull | grid | "
    "volume | outside |\n"
  );
  std::printf( "|---|---|---|---|---|---|---|---|---|---|---|\n" );
  int mismatches = 0;
  for( int k = 0; k < shape_count; ++k ) {
    const uint32 n  = make_shape( k, p );
    vec3         lo = p[0], hi = p[0];
    for( uint32 i = 0; i < n; ++i ) {
      lo = vec3( fmin( lo.x, p[i].x ), fmin( lo.y, p[i].y ), fmin( lo.z, p[i].z ) );
      hi = vec3( fmax( hi.x, p[i].x ), fmax( hi.y, p[i].y ), fmax( hi.z, p[i].z ) );
    }
    const fp64 size = 0.5 * len( hi - lo );
    std::printf( "| %-18s", shape_names[k] );
    uint32 counts[builder_count][2];
    fp64   volume[builder_count];
    fp64   worst = 0;
    for( int b = 0; b < builder_count; ++b ) {
      const polygon_hull_placed hb = kit_build( builder( b ), p, n, out, scratch );
      const polygon_hull       *h  = hb.hull;
      counts[b][0]                 = h->vertex_count;
      counts[b][1]                 = h->face_count;
      volume[b]                    = h->volume;
      if( b <= build_library ) {
        const fp64 o = outside( *h, hb.centroid, p, n ) / size;
        worst        = o > worst ? o : worst;
      }
      std::printf( " | %u / %u", h->vertex_count, h->face_count );
      out.reset();
      scratch.reset();
    }
    bool same = true;
    fp64 vr   = 1;
    for( int b = 0; b <= build_library; ++b ) {
      same         = same && counts[b][0] == counts[build_quickhull][0] &&
                     counts[b][1] == counts[build_quickhull][1];
      const fp64 r = volume[b] / volume[build_quickhull];
      vr           = fabs( r - 1 ) > fabs( vr - 1 ) ? r : vr;
    }
    mismatches += same ? 0 : 1;
    std::printf( " | %.6f | %.1e%s |\n", vr, worst, same ? "" : " *" );
  }
  std::printf( "\n%d shapes differ from quickhull (*)\n", mismatches );
  if( skip_time ) {
    return 0;
  }

  // Timing: ns per build, the fastest of 15 batches.
  std::printf(
    "\n### Build time\n\nns per build, the fastest of 15 batches of about 200,000 points' "
    "builds in warm arenas, lower is better.\n\n"
  );
  std::printf( "| shape | plain | furthest | extremes | filter | library | quickhull | grid |\n" );
  std::printf( "|---|---|---|---|---|---|---|---|\n" );
  for( int k = 0; k < shape_count; ++k ) {
    const uint32 n     = make_shape( k, p );
    const int    batch = n < 10 ? 20000 : int( 200000 / n );
    std::printf( "| %-18s", shape_names[k] );
    for( int b = 0; b < builder_count; ++b ) {
      fp64 best = 1e300;
      for( int rep = 0; rep < 15; ++rep ) {
        const int64 t0 = os::ticks();
        for( int r = 0; r < batch; ++r ) {
          keep_value( kit_build( builder( b ), p, n, out, scratch ).hull->face_count );
          out.reset();
          scratch.reset();
        }
        const fp64 t = ns_since( t0 ) / batch;
        best         = t < best ? t : best;
      }
      std::printf( " | %6.0f", best );
    }
    std::printf( " |\n" );
  }
  return 0;
}
