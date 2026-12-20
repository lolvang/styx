// mixed_precision: the float-shapes plan's step 5 (mixed precision). A float hull's support scan,
// batch::furthest_along on fp32 x, y and z arrays, widens every value to fp64 and computes in
// fp64. This times and checks scans that compute in fp32 instead, on the fp32 lanes batch now has
// at each level (lanes_f):
//
//   fp64        the library's scan on fp64 arrays (the double hull's, the baseline)
//   widened     the library's scan on fp32 arrays (today's float hull)
//   fp32        dot products and maximum in fp32: the fp32 answer, which can differ
//   filtered    fp32 finds every vertex whose fp64 dot product could be the largest (within twice
//               a bound on fp32's error, from the largest coordinate), then fp64 decides among
//               them, lowest index on a tie: the widened scan's answer exactly
//   filtered64  the same on fp64 arrays, rounded to fp32 as they load (the plan's 0.4 item 2)
//
// Accuracy: how often each scan's pick differs from its exact reference, and by how much; the
// filtered scans must never differ. Speed: ns per scan from 16 to a million vertices, the best of
// 7. Built once per level for its oldest CPU (programs.json), so each level's lanes are measured.
//
// The error bound: for |x|, |y|, |z| <= M and d rounded to fp32, the fp32 dot product
// ( x dx + y dy ) + z dz is within about 4 u M |d|_1 of the exact one (u = 2^-24: one rounding of
// d, the products and the two sums), fp64's within 3 u64 M |d|_1. A vertex whose fp64 value is
// the largest has an fp32 value within twice the sum of the two of the fp32 largest. The scans use
// 8 u (10 u from fp64 arrays, whose values round once more) to cover the threshold's own rounding.

#include "../../src/styx.h"
#include "../compiler.h"

#include <cmath>
#include <cstdio>

#if defined( __clang__ ) && defined( __FMA__ )
#pragma clang fp contract( off ) // the library's fp64 formula, unfused
#endif

using namespace styx;
using namespace styx::geometric;
namespace bh = styx::batch::helpers;
typedef bh::lanes_f LF;
typedef LF::reg     regf;

namespace {
#if defined( VECMATH_V4 )
  const char *level_name = "v4";
#elif defined( VECMATH_V3 )
  const char *level_name = "v3";
#elif defined( VECMATH_AVX )
  const char *level_name = "avx";
#elif defined( VECMATH_V2 )
  const char *level_name = "v2";
#elif defined( VECMATH_V1 )
  const char *level_name = "v1";
#else
  const char *level_name = "scalar";
#endif

  const fp64 unit32 = 1.0 / 16777216.0; // 2^-24

  fp64 ns_since( int64 start, fp64 per ) {
    return fp64( os::ticks() - start ) * os::tick_seconds() * 1e9 / per;
  }

  vec3 random_unit( xor_shift::Rng32 &rng ) {
    for( ;; ) {
      const vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
      const fp64 q = dot( p, p );
      if( q <= 1 && q > 1e-6 ) {
        return norm( p );
      }
    }
  }

  // ---- the points, in fp64 and rounded to fp32 ----

  struct points {
    fp64       *x, *y, *z;
    fp32       *xf, *yf, *zf;
    std::size_t n;
    fp32        bound; // the largest absolute coordinate of the fp32 values
    fp64        bound64;
  };

  points make_points( std::size_t n, mem::arena_ref arena ) {
    points p;
    p.n       = n;
    p.x       = arena.push_array<fp64>( n + 8 );
    p.y       = arena.push_array<fp64>( n + 8 );
    p.z       = arena.push_array<fp64>( n + 8 );
    p.xf      = arena.push_array<fp32>( n + 8 );
    p.yf      = arena.push_array<fp32>( n + 8 );
    p.zf      = arena.push_array<fp32>( n + 8 );
    p.bound   = 0;
    p.bound64 = 0;
    return p;
  }

  void set_point( points &p, std::size_t i, const vec3 &v ) {
    p.x[i]          = v.x;
    p.y[i]          = v.y;
    p.z[i]          = v.z;
    p.xf[i]         = fp32( v.x );
    p.yf[i]         = fp32( v.y );
    p.zf[i]         = fp32( v.z );
    const fp32 b[3] = { std::fabs( p.xf[i] ), std::fabs( p.yf[i] ), std::fabs( p.zf[i] ) };
    for( int k = 0; k < 3; ++k ) {
      p.bound = b[k] > p.bound ? b[k] : p.bound;
    }
    const fp64 c[3] = { std::fabs( v.x ), std::fabs( v.y ), std::fabs( v.z ) };
    for( int k = 0; k < 3; ++k ) {
      p.bound64 = c[k] > p.bound64 ? c[k] : p.bound64;
    }
  }

  // n random points on a sphere of radius 10: like a round hull's vertices.
  points sphere( std::size_t n, xor_shift::Rng32 &rng, mem::arena_ref arena ) {
    points p = make_points( n, arena );
    for( std::size_t i = 0; i < n; ++i ) {
      set_point( p, i, random_unit( rng ) * 10.0 );
    }
    return p;
  }

  // The points of a g x g x g grid on a cube's surface, side 2: many exact ties along the axes
  // and diagonals.
  points lattice( int g, mem::arena_ref arena ) {
    std::size_t n = 0;
    for( int i = 0; i < g; ++i ) {
      for( int j = 0; j < g; ++j ) {
        for( int k = 0; k < g; ++k ) {
          if( i == 0 || j == 0 || k == 0 || i == g - 1 || j == g - 1 || k == g - 1 ) {
            ++n;
          }
        }
      }
    }
    points      p = make_points( n, arena );
    std::size_t m = 0;
    const fp64  s = 2.0 / fp64( g - 1 );
    for( int i = 0; i < g; ++i ) {
      for( int j = 0; j < g; ++j ) {
        for( int k = 0; k < g; ++k ) {
          if( i == 0 || j == 0 || k == 0 || i == g - 1 || j == g - 1 || k == g - 1 ) {
            set_point( p, m++, vec3( i * s - 1, j * s - 1, k * s - 1 ) );
          }
        }
      }
    }
    return p;
  }

  // n points on a box's top face, z = 1 within noise: a flat face seen from nearly straight on,
  // where the values along d nearly tie.
  points flat_face( std::size_t n, fp64 noise, xor_shift::Rng32 &rng, mem::arena_ref arena ) {
    points p = make_points( n, arena );
    for( std::size_t i = 0; i < n; ++i ) {
      set_point(
        p, i, vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), 1 + noise * rng.drand( -1, 1 ) )
      );
    }
    return p;
  }

  // A real hull's vertices: make_hull_data on 2000 points of an ellipsoid, then
  // convert_hull_dataf.
  points hull_vertices( xor_shift::Rng32 &rng, mem::arena_ref arena, mem::arena_ref scratch ) {
    vec3 *pts = arena.push_array<vec3>( 2000 );
    for( int i = 0; i < 2000; ++i ) {
      const vec3 u = random_unit( rng );
      pts[i]       = vec3( u.x * 3.0, u.y * 2.0, u.z * 1.0 );
    }
    const hull_data *h = make_hull_data( pts, 2000, arena, scratch ).hull;
    points           p = make_points( h->vertex_count, arena );
    for( uint32 i = 0; i < h->vertex_count; ++i ) {
      set_point( p, i, vec3( h->x[i], h->y[i], h->z[i] ) );
    }
    return p;
  }

  // ---- the fp32 scans ----

  struct dirf {
    regf dx, dy, dz;
  };

  STYX_FORCE_INLINE dirf dir_of( const vec3 &d ) {
    dirf r;
    r.dx = LF::set1( fp32( d.x ) );
    r.dy = LF::set1( fp32( d.y ) );
    r.dz = LF::set1( fp32( d.z ) );
    return r;
  }

  // Values i to i + width - 1 along d, past n value i again (at) or all there (full).
  STYX_FORCE_INLINE regf dot_at(
    const fp32 *x, const fp32 *y, const fp32 *z, std::size_t i, std::size_t n, const dirf &d
  ) {
    return LF::add(
      LF::add( LF::mul( LF::load( x, i, n ), d.dx ), LF::mul( LF::load( y, i, n ), d.dy ) ),
      LF::mul( LF::load( z, i, n ), d.dz )
    );
  }
  STYX_FORCE_INLINE regf
    dot_full( const fp32 *x, const fp32 *y, const fp32 *z, std::size_t i, const dirf &d ) {
    return LF::add(
      LF::add( LF::mul( LF::loadu( x + i ), d.dx ), LF::mul( LF::loadu( y + i ), d.dy ) ),
      LF::mul( LF::loadu( z + i ), d.dz )
    );
  }
  STYX_FORCE_INLINE regf dot_at(
    const fp64 *x, const fp64 *y, const fp64 *z, std::size_t i, std::size_t n, const dirf &d
  ) {
    return LF::add(
      LF::add( LF::mul( LF::load( x, i, n ), d.dx ), LF::mul( LF::load( y, i, n ), d.dy ) ),
      LF::mul( LF::load( z, i, n ), d.dz )
    );
  }
  STYX_FORCE_INLINE regf
    dot_full( const fp64 *x, const fp64 *y, const fp64 *z, std::size_t i, const dirf &d ) {
    return LF::add(
      LF::add( LF::mul( LF::loadu( x + i ), d.dx ), LF::mul( LF::loadu( y + i ), d.dy ) ),
      LF::mul( LF::loadu( z + i ), d.dz )
    );
  }

  // Pass 1: the points in blocks of S (a multiple of 4 registers, at most 256 blocks), each
  // block's largest fp32 value along d into tops. Full registers wherever they fit; at the end
  // of the array the last register's window ending at n (overlapping, harmless for a maximum),
  // or with fewer points than a register the clamped load. Returns the block count.
  struct blocks {
    std::size_t size, count;
  };

  STYX_FORCE_INLINE blocks block_size( std::size_t n ) {
    const std::size_t R = 4 * LF::width;
    std::size_t       k = ( n + R * 256 - 1 ) / ( R * 256 );
    k                   = k < 2 ? 2 : k;
    blocks b;
    b.size  = R * k;
    b.count = n <= b.size ? 1 : ( n + b.size - 1 ) / b.size; // most often no division
    return b;
  }

  STYX_FORCE_INLINE fp32 block_tops(
    const fp32 *x, const fp32 *y, const fp32 *z, std::size_t n, const dirf &d, const blocks &bl,
    fp32 *tops
  ) {
    const std::size_t W   = LF::width;
    fp32              top = -HUGE_VALF;
    for( std::size_t b = 0; b < bl.count; ++b ) {
      const std::size_t s = b * bl.size, e = s + bl.size < n ? s + bl.size : n;
      regf              t[4];
      for( std::size_t r = 0; r < 4; ++r ) {
        t[r] = LF::set1( -HUGE_VALF );
      }
      std::size_t i = s;
      for( ; i + 4 * W <= e; i += 4 * W ) {
        for( std::size_t r = 0; r < 4; ++r ) {
          t[r] = LF::emax( t[r], dot_full( x, y, z, i + r * W, d ) );
        }
      }
      for( ; i + W <= e; i += W ) {
        t[0] = LF::emax( t[0], dot_full( x, y, z, i, d ) );
      }
      if( i < e ) {
        t[1] =
          LF::emax( t[1], n >= W ? dot_full( x, y, z, n - W, d ) : dot_at( x, y, z, i, n, d ) );
      }
      tops[b] = LF::hmax( LF::emax( LF::emax( t[0], t[1] ), LF::emax( t[2], t[3] ) ) );
      top     = tops[b] > top ? tops[b] : top;
    }
    return top;
  }
  STYX_FORCE_INLINE fp32 block_tops(
    const fp64 *x, const fp64 *y, const fp64 *z, std::size_t n, const dirf &d, const blocks &bl,
    fp32 *tops
  ) {
    const std::size_t W   = LF::width;
    fp32              top = -HUGE_VALF;
    for( std::size_t b = 0; b < bl.count; ++b ) {
      const std::size_t s = b * bl.size, e = s + bl.size < n ? s + bl.size : n;
      regf              t[4];
      for( std::size_t r = 0; r < 4; ++r ) {
        t[r] = LF::set1( -HUGE_VALF );
      }
      std::size_t i = s;
      for( ; i + 4 * W <= e; i += 4 * W ) {
        for( std::size_t r = 0; r < 4; ++r ) {
          t[r] = LF::emax( t[r], dot_full( x, y, z, i + r * W, d ) );
        }
      }
      for( ; i + W <= e; i += W ) {
        t[0] = LF::emax( t[0], dot_full( x, y, z, i, d ) );
      }
      if( i < e ) {
        t[1] =
          LF::emax( t[1], n >= W ? dot_full( x, y, z, n - W, d ) : dot_at( x, y, z, i, n, d ) );
      }
      tops[b] = LF::hmax( LF::emax( LF::emax( t[0], t[1] ), LF::emax( t[2], t[3] ) ) );
      top     = tops[b] > top ? tops[b] : top;
    }
    return top;
  }

  // Points i to i + W - 1 of a block ending at e whose fp32 value is at least t, as bits (bit k
  // for point i + k, none past e).
  STYX_FORCE_INLINE uint32 at_least(
    const fp32 *x, const fp32 *y, const fp32 *z, std::size_t i, std::size_t e, std::size_t n,
    const dirf &d, const regf &t
  ) {
    const std::size_t W = LF::width;
    if( i + W <= e ) {
      return LF::ge_bits( dot_full( x, y, z, i, d ), t );
    }
    if( n >= W ) {
      return LF::ge_bits( dot_full( x, y, z, n - W, d ), t ) >> ( i - ( n - W ) );
    }
    return LF::ge_bits( dot_at( x, y, z, i, n, d ), t ) & ( ( 1u << ( n - i ) ) - 1 );
  }
  STYX_FORCE_INLINE uint32 at_least(
    const fp64 *x, const fp64 *y, const fp64 *z, std::size_t i, std::size_t e, std::size_t n,
    const dirf &d, const regf &t
  ) {
    const std::size_t W = LF::width;
    if( i + W <= e ) {
      return LF::ge_bits( dot_full( x, y, z, i, d ), t );
    }
    if( n >= W ) {
      return LF::ge_bits( dot_full( x, y, z, n - W, d ), t ) >> ( i - ( n - W ) );
    }
    return LF::ge_bits( dot_at( x, y, z, i, n, d ), t ) & ( ( 1u << ( n - i ) ) - 1 );
  }

  // The fp64 value along d of point i, the library's formula: each product and sum rounded.
  STYX_FORCE_INLINE fp64 dot64( fp64 x, fp64 y, fp64 z, const vec3 &d ) {
    const fp64 a = x * d.x;
    const fp64 b = y * d.y;
    const fp64 c = z * d.z;
    const fp64 s = a + b;
    return s + c;
  }

  // fp32: the first point whose fp32 value is the largest, from the first block that holds it.
  uint32 scan_fp32( const fp32 *x, const fp32 *y, const fp32 *z, std::size_t n, const vec3 &dv ) {
    if( n == 0 ) {
      return 0;
    }
    const dirf   d  = dir_of( dv );
    const blocks bl = block_size( n );
    fp32         tops[256];
    const fp32   top = block_tops( x, y, z, n, d, bl, tops );
    const regf   t   = LF::set1( top );
    for( std::size_t b = 0; b < bl.count; ++b ) {
      if( tops[b] >= top ) {
        const std::size_t s = b * bl.size, e = s + bl.size < n ? s + bl.size : n;
        for( std::size_t i = s; i < e; i += LF::width ) {
          const uint32 bits = at_least( x, y, z, i, e, n, d, t );
          if( bits != 0 ) {
            return uint32( i ) + uint32( CTZ( bits ) );
          }
        }
      }
    }
    return 0; // only with NaN
  }

  struct pick {
    uint32 at;
    uint32 candidates; // points decided in fp64
  };

  // filtered: every point within the threshold of the fp32 largest, in the blocks that reach
  // it, decided in fp64, the first of the largest.
  pick filtered(
    const fp32 *x, const fp32 *y, const fp32 *z, std::size_t n, const vec3 &dv, fp32 bound
  ) {
    pick r = { 0, 0 };
    if( n == 0 ) {
      return r;
    }
    const dirf   d  = dir_of( dv );
    const blocks bl = block_size( n );
    fp32         tops[256];
    const fp32   top = block_tops( x, y, z, n, d, bl, tops );
    const fp64   e =
      8.0 * unit32 * bound * ( std::fabs( dv.x ) + std::fabs( dv.y ) + std::fabs( dv.z ) );
    const fp32 thr  = fp32( fp64( top ) - 2.0 * e );
    const regf t    = LF::set1( thr );
    fp64       best = -1e300;
    for( std::size_t b = 0; b < bl.count; ++b ) {
      if( tops[b] >= thr ) {
        const std::size_t s = b * bl.size, end = s + bl.size < n ? s + bl.size : n;
        for( std::size_t i = s; i < end; i += LF::width ) {
          uint32 bits = at_least( x, y, z, i, end, n, d, t );
          while( bits != 0 ) {
            const std::size_t j = i + std::size_t( CTZ( bits ) );
            bits &= bits - 1;
            const fp64 v = dot64( fp64( x[j] ), fp64( y[j] ), fp64( z[j] ), dv );
            ++r.candidates;
            if( v > best ) {
              best = v;
              r.at = uint32( j );
            }
          }
        }
      }
    }
    return r;
  }

  // filtered64: the same on fp64 arrays, rounded as they load; one more rounding in the bound.
  pick filtered(
    const fp64 *x, const fp64 *y, const fp64 *z, std::size_t n, const vec3 &dv, fp64 bound
  ) {
    pick r = { 0, 0 };
    if( n == 0 ) {
      return r;
    }
    const dirf   d  = dir_of( dv );
    const blocks bl = block_size( n );
    fp32         tops[256];
    const fp32   top = block_tops( x, y, z, n, d, bl, tops );
    const fp64   e =
      10.0 * unit32 * bound * ( std::fabs( dv.x ) + std::fabs( dv.y ) + std::fabs( dv.z ) );
    const fp32 thr  = fp32( fp64( top ) - 2.0 * e );
    const regf t    = LF::set1( thr );
    fp64       best = -1e300;
    for( std::size_t b = 0; b < bl.count; ++b ) {
      if( tops[b] >= thr ) {
        const std::size_t s = b * bl.size, end = s + bl.size < n ? s + bl.size : n;
        for( std::size_t i = s; i < end; i += LF::width ) {
          uint32 bits = at_least( x, y, z, i, end, n, d, t );
          while( bits != 0 ) {
            const std::size_t j = i + std::size_t( CTZ( bits ) );
            bits &= bits - 1;
            const fp64 v = dot64( x[j], y[j], z[j], dv );
            ++r.candidates;
            if( v > best ) {
              best = v;
              r.at = uint32( j );
            }
          }
        }
      }
    }
    return r;
  }

  // ---- accuracy ----

  void accuracy_row( const char *name, const points &p, const vec3 *dirs, int m ) {
    int    fp32_differs = 0, filtered_differs = 0, filtered64_differs = 0;
    fp64   worst = 0;
    uint64 cand = 0, cand64 = 0;
    for( int k = 0; k < m; ++k ) {
      const vec3   d  = dirs[k];
      const uint32 w  = batch::furthest_along( p.xf, p.yf, p.zf, p.n, d );
      const uint32 w6 = batch::furthest_along( p.x, p.y, p.z, p.n, d );
      const uint32 a  = scan_fp32( p.xf, p.yf, p.zf, p.n, d );
      const pick   f  = filtered( p.xf, p.yf, p.zf, p.n, d, p.bound );
      const pick   f6 = filtered( p.x, p.y, p.z, p.n, d, p.bound64 );
      cand += f.candidates;
      cand64 += f6.candidates;
      filtered_differs += f.at != w ? 1 : 0;
      filtered64_differs += f6.at != w6 ? 1 : 0;
      if( a != w ) {
        ++fp32_differs;
        const fp64 gap =
          dot64( p.xf[w], p.yf[w], p.zf[w], d ) - dot64( p.xf[a], p.yf[a], p.zf[a], d );
        const fp64 rel = gap / fp64( p.bound );
        worst          = rel > worst ? rel : worst;
      }
    }
    std::printf(
      "| %s | %zu | %d | %.1e | %d | %.2f | %d | %.2f |\n", name, p.n, fp32_differs, worst,
      filtered_differs, fp64( cand ) / m, filtered64_differs, fp64( cand64 ) / m
    );
  }

  // ---- speed ----

  NOINL uint64 run_fp64( const points &p, const vec3 *dirs, int m ) {
    uint64 acc = 0;
    for( int k = 0; k < m; ++k ) {
      acc += batch::furthest_along( p.x, p.y, p.z, p.n, dirs[k] );
    }
    return acc;
  }
  NOINL uint64 run_widened( const points &p, const vec3 *dirs, int m ) {
    uint64 acc = 0;
    for( int k = 0; k < m; ++k ) {
      acc += batch::furthest_along( p.xf, p.yf, p.zf, p.n, dirs[k] );
    }
    return acc;
  }
  NOINL uint64 run_fp32( const points &p, const vec3 *dirs, int m ) {
    uint64 acc = 0;
    for( int k = 0; k < m; ++k ) {
      acc += scan_fp32( p.xf, p.yf, p.zf, p.n, dirs[k] );
    }
    return acc;
  }
  NOINL uint64 run_filtered( const points &p, const vec3 *dirs, int m ) {
    uint64 acc = 0;
    for( int k = 0; k < m; ++k ) {
      acc += filtered( p.xf, p.yf, p.zf, p.n, dirs[k], p.bound ).at;
    }
    return acc;
  }
  NOINL uint64 run_filtered64( const points &p, const vec3 *dirs, int m ) {
    uint64 acc = 0;
    for( int k = 0; k < m; ++k ) {
      acc += filtered( p.x, p.y, p.z, p.n, dirs[k], p.bound64 ).at;
    }
    return acc;
  }

  typedef uint64 ( *runner )( const points &, const vec3 *, int );

  fp64 best_ns( runner f, const points &p, const vec3 *dirs, int m ) {
    const int reps = int( ( std::size_t( 1 ) << 23 ) / ( p.n * std::size_t( m ) ) ) + 1;
    fp64      best = 1e300;
    for( int run = 0; run < 7; ++run ) {
      const int64 start = os::ticks();
      for( int r = 0; r < reps; ++r ) {
        keep_value( f( p, dirs, m ) );
      }
      const fp64 t = ns_since( start, fp64( reps ) * m );
      best         = t < best ? t : best;
    }
    return best;
  }

  void speed_row( const char *name, const points &p, const vec3 *dirs, int m ) {
    const fp64 t64 = best_ns( run_fp64, p, dirs, m );
    const fp64 tw  = best_ns( run_widened, p, dirs, m );
    const fp64 t32 = best_ns( run_fp32, p, dirs, m );
    const fp64 tf  = best_ns( run_filtered, p, dirs, m );
    const fp64 tf6 = best_ns( run_filtered64, p, dirs, m );
    std::printf(
      "| %s | %zu | %.1f | %.1f | %.1f | %.2f | %.1f | %.2f | %.1f | %.2f |\n", name, p.n, t64, tw,
      t32, t32 / tw, tf, tf / tw, tf6, tf6 / t64
    );
  }
  // ---- the climb ----

  // A float hull's climb with fp32 comparisons, filtered and decided in fp64: at each vertex the
  // fp32 values of it and its neighbours, then only the neighbours within twice the error bound
  // of their fp32 largest decided with the library's fp64 hull_dot, in order, as the library's
  // hull_climb does. A neighbour left out is below the fp64 largest of the vertex and its
  // neighbours, so it is never the one hull_climb picks: the same path and answer exactly.
  struct climb_res {
    uint32 at;
    uint32 decided; // fp64 values computed
    uint32 seen;    // neighbours looked at
  };

  climb_res climb_filtered( const hull_dataf &h, uint32 v, const vec3 &d ) {
    climb_res  r  = { v, 0, 0 };
    const fp64 ax = std::fabs( d.x ), ay = std::fabs( d.y ), az = std::fabs( d.z );
    const fp64 t  = ax > ay ? ( ax > az ? ax : az ) : ( ay > az ? ay : az );
    const fp64 s  = 1.0 / t;
    const fp32 dx = fp32( d.x * s ), dy = fp32( d.y * s ), dz = fp32( d.z * s );
    const fp32 m    = fp32( 16.0 * unit32 * fp64( h.bound ) * ( ax + ay + az ) * s );
    fp64       best = styx::geometric::helpers::hull_dot( h, v, d );
    ++r.decided;
    for( ;; ) {
      const uint32 b = h.vertex_first[v], e = h.vertex_first[v + 1];
      fp32         g[64];
      const fp32   pv  = h.x[v] * dx;
      const fp32   qv  = h.y[v] * dy;
      const fp32   rv  = h.z[v] * dz;
      const fp32   pqv = pv + qv;
      fp32         top = pqv + rv;
      for( uint32 k = b; k < e && k - b < 64; ++k ) {
        const uint32 u  = h.vertex_neighbours[k];
        const fp32   p  = h.x[u] * dx;
        const fp32   q  = h.y[u] * dy;
        const fp32   w  = h.z[u] * dz;
        const fp32   pq = p + q;
        g[k - b]        = pq + w;
        top             = g[k - b] > top ? g[k - b] : top;
      }
      const fp32 thr = top - m;
      uint32     to  = v;
      for( uint32 k = b; k < e; ++k ) {
        ++r.seen;
        if( k - b >= 64 || g[k - b] >= thr ) {
          const uint32 u = h.vertex_neighbours[k];
          const fp64   x = styx::geometric::helpers::hull_dot( h, u, d );
          ++r.decided;
          if( x > best ) {
            best = x;
            to   = u;
          }
        }
      }
      if( to == v ) {
        r.at = v;
        return r;
      }
      v = to;
    }
  }

  // The climb in fp32 alone, then the library's fp64 climb from where it stops: the same value
  // as the library's on a convex hull, but where several vertices tie it may end at another.
  uint32 climb_fp32( const hull_dataf &h, uint32 v, const vec3 &d ) {
    const fp32 dx = fp32( d.x ), dy = fp32( d.y ), dz = fp32( d.z );
    fp32       best = h.x[v] * dx + h.y[v] * dy + h.z[v] * dz;
    for( ;; ) {
      uint32 to = v;
      for( uint32 k = h.vertex_first[v]; k < h.vertex_first[v + 1]; ++k ) {
        const uint32 u = h.vertex_neighbours[k];
        const fp32   x = h.x[u] * dx + h.y[u] * dy + h.z[u] * dz;
        if( x > best ) {
          best = x;
          to   = u;
        }
      }
      if( to == v ) {
        return styx::geometric::helpers::hull_climb( h, v, d );
      }
      v = to;
    }
  }

  struct climb_hulls {
    const hull_data  *d;
    const hull_dataf *f;
  };

  climb_hulls ellipsoid_hull(
    int count, xor_shift::Rng32 &rng, mem::arena_ref arena, mem::arena_ref scratch
  ) {
    vec3 *pts = arena.push_array<vec3>( std::size_t( count ) );
    for( int i = 0; i < count; ++i ) {
      const vec3 u = random_unit( rng );
      pts[i]       = vec3( u.x * 3.0, u.y * 2.0, u.z * 1.0 );
    }
    climb_hulls c;
    c.d = make_hull_data( pts, std::size_t( count ), arena, scratch ).hull;
    c.f = convert_hull_dataf( *c.d, arena );
    return c;
  }

  NOINL uint64 run_climb_double( const hull_data &h, const vec3 *dirs, int m ) {
    uint64 acc = 0;
    for( int k = 0; k < m; ++k ) {
      acc += styx::geometric::helpers::hull_climb(
        h, h.starts[styx::geometric::helpers::hull_start_cell( dirs[k] )], dirs[k]
      );
    }
    return acc;
  }
  NOINL uint64 run_climb_widened( const hull_dataf &h, const vec3 *dirs, int m ) {
    uint64 acc = 0;
    for( int k = 0; k < m; ++k ) {
      acc += styx::geometric::helpers::hull_climb(
        h, h.starts[styx::geometric::helpers::hull_start_cell( dirs[k] )], dirs[k]
      );
    }
    return acc;
  }
  NOINL uint64 run_climb_filtered( const hull_dataf &h, const vec3 *dirs, int m ) {
    uint64 acc = 0;
    for( int k = 0; k < m; ++k ) {
      acc +=
        climb_filtered( h, h.starts[styx::geometric::helpers::hull_start_cell( dirs[k] )], dirs[k] )
          .at;
    }
    return acc;
  }
  NOINL uint64 run_climb_fp32( const hull_dataf &h, const vec3 *dirs, int m ) {
    uint64 acc = 0;
    for( int k = 0; k < m; ++k ) {
      acc +=
        climb_fp32( h, h.starts[styx::geometric::helpers::hull_start_cell( dirs[k] )], dirs[k] );
    }
    return acc;
  }

  void climb_row( const char *name, const climb_hulls &c, const vec3 *dirs, int m ) {
    const hull_dataf &h       = *c.f;
    int               differs = 0, fp32_differs = 0;
    uint64            decided = 0, seen = 0;
    for( int k = 0; k < m; ++k ) {
      const uint32    start = h.starts[styx::geometric::helpers::hull_start_cell( dirs[k] )];
      const uint32    w     = styx::geometric::helpers::hull_climb( h, start, dirs[k] );
      const climb_res f     = climb_filtered( h, start, dirs[k] );
      differs += f.at != w ? 1 : 0;
      fp32_differs += climb_fp32( h, start, dirs[k] ) != w ? 1 : 0;
      decided += f.decided;
      seen += f.seen;
    }
    fp64 t[4] = { 1e300, 1e300, 1e300, 1e300 };
    for( int run = 0; run < 7; ++run ) {
      for( int v = 0; v < 4; ++v ) {
        const int64 start = os::ticks();
        for( int r = 0; r < 64; ++r ) {
          switch( v ) {
            case 0: {
              keep_value( run_climb_double( *c.d, dirs, m ) );
            } break;
            case 1: {
              keep_value( run_climb_widened( h, dirs, m ) );
            } break;
            case 2: {
              keep_value( run_climb_filtered( h, dirs, m ) );
            } break;
            default: {
              keep_value( run_climb_fp32( h, dirs, m ) );
            } break;
          }
        }
        const fp64 x = ns_since( start, 64.0 * m );
        t[v]         = x < t[v] ? x : t[v];
      }
    }
    std::printf(
      "| %s | %u | %d | %.2f | %d | %.1f | %.1f | %.1f | %.2f | %.1f |\n", name, h.vertex_count,
      differs, fp64( decided ) / fp64( seen ), fp32_differs, t[0], t[1], t[2], t[2] / t[1], t[3]
    );
  }

} // namespace

int main() {
  mem::growing_arena arena( 1 << 20, 1 << 20, std::size_t( 1 ) << 33 );
  mem::growing_arena scratch( 1 << 20, 1 << 20, std::size_t( 1 ) << 30 );
  xor_shift::Rng32   rng( 2012 );

  std::printf( "# Mixed precision: the float hull's scan in fp32 (level %s)\n", level_name );

  const int m    = 1024;
  vec3     *dirs = arena.push_array<vec3>( m );
  for( int k = 0; k < m; ++k ) {
    dirs[k] = random_unit( rng );
  }
  // The lattice's directions: its axes, face and space diagonals (exact ties), then random.
  vec3 *ties = arena.push_array<vec3>( m );
  int   t    = 0;
  for( int i = -1; i <= 1; ++i ) {
    for( int j = -1; j <= 1; ++j ) {
      for( int k = -1; k <= 1; ++k ) {
        if( i != 0 || j != 0 || k != 0 ) {
          ties[t++] = norm( vec3( i, j, k ) );
        }
      }
    }
  }
  for( ; t < m; ++t ) {
    ties[t] = random_unit( rng );
  }
  // Within 1e-5 of +z, onto the flat face.
  vec3 *cone = arena.push_array<vec3>( m );
  for( int k = 0; k < m; ++k ) {
    cone[k] = norm( vec3( rng.drand( -1e-5, 1e-5 ), rng.drand( -1e-5, 1e-5 ), 1 ) );
  }

  const points s16   = sphere( 16, rng, arena );
  const points s64   = sphere( 64, rng, arena );
  const points s512  = sphere( 512, rng, arena );
  const points s24   = sphere( 24, rng, arena );
  const points s32   = sphere( 32, rng, arena );
  const points s48   = sphere( 48, rng, arena );
  const points s72   = sphere( 72, rng, arena );
  const points s80   = sphere( 80, rng, arena );
  const points s96   = sphere( 96, rng, arena );
  const points s128  = sphere( 128, rng, arena );
  const points s192  = sphere( 192, rng, arena );
  const points s256  = sphere( 256, rng, arena );
  const points s384  = sphere( 384, rng, arena );
  const points s4096 = sphere( 4096, rng, arena );
  const points s1m   = sphere( std::size_t( 1 ) << 20, rng, arena );
  const points lat   = lattice( 27, arena );
  const points hull  = hull_vertices( rng, arena, scratch );
  const points face  = flat_face( 4096, 1e-7, rng, arena );

  std::printf( "\n## Accuracy\n\n" );
  std::printf(
    "Over %d directions per row (the lattice: its 26 axis and diagonal directions, then random;\n"
    "the flat face: within 1e-5 of its normal, the face's z within 1e-7 of 1).\n"
    "fp32: picks that differ from the widened scan's, and the worst shortfall of the fp32 pick's\n"
    "fp64 value, relative to the largest coordinate (lower is better). filtered and filtered64:\n"
    "picks that differ from the widened scan's and the fp64 scan's (must be 0), and the points\n"
    "decided in fp64 per scan on average (lower is cheaper).\n\n",
    m
  );
  std::printf(
    "| points | n | fp32 differs | fp32 worst | filtered differs | candidates | filtered64 "
    "differs | candidates |\n|---|---:|---:|---:|---:|---:|---:|---:|\n"
  );
  accuracy_row( "sphere", s16, dirs, m );
  accuracy_row( "sphere", s64, dirs, m );
  accuracy_row( "sphere", s4096, dirs, m );
  accuracy_row( "hull vertices", hull, dirs, m );
  accuracy_row( "cube lattice", lat, ties, m );
  accuracy_row( "flat face", face, cone, m );

  std::printf( "\n## Speed\n\n" );
  std::printf(
    "ns per scan, the best of 7, lower is better, over %d directions. fp64 on fp64 arrays;\n"
    "widened, fp32 and filtered on fp32 arrays; filtered64 on fp64 arrays. Ratios: fp32 and\n"
    "filtered against widened (today's float hull), filtered64 against fp64 (today's double\n"
    "hull); below 1 = faster.\n\n",
    m
  );
  std::printf(
    "| points | n | fp64 | widened | fp32 | ratio | filtered | ratio | filtered64 | ratio |\n"
    "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n"
  );
  speed_row( "sphere", s16, dirs, m );
  speed_row( "sphere", s24, dirs, m );
  speed_row( "sphere", s32, dirs, m );
  speed_row( "sphere", s48, dirs, m );
  speed_row( "sphere", s64, dirs, m );
  speed_row( "sphere", s72, dirs, m );
  speed_row( "sphere", s80, dirs, m );
  speed_row( "sphere", s96, dirs, m );
  speed_row( "sphere", s128, dirs, m );
  speed_row( "sphere", s192, dirs, m );
  speed_row( "sphere", s256, dirs, m );
  speed_row( "sphere", s384, dirs, m );
  speed_row( "sphere", s512, dirs, m );
  speed_row( "sphere", s4096, dirs, m );
  speed_row( "sphere", s1m, dirs, 16 );
  speed_row( "hull vertices", hull, dirs, m );
  speed_row( "cube lattice", lat, ties, 26 );
  speed_row( "flat face", face, cone, m );

  std::printf( "\n## The climb\n\n" );
  std::printf(
    "A float hull's support climb from its start table's vertex over %d directions. differs:\n"
    "the filtered climb's answers that differ from the library's float climb (must be 0);\n"
    "decided: the share of neighbours whose fp64 value it computed; fp32 differs: answers of\n"
    "the fp32 climb finished in fp64 that differ (another vertex of the same value, where\n"
    "vertices tie). ns per climb, the best of 7, lower is better: the library's double and\n"
    "float (widened) climbs, the filtered climb and the fp32 one; ratio = filtered / widened,\n"
    "below 1 = faster.\n\n",
    m
  );
  std::printf(
    "| hull | vertices | differs | decided | fp32 differs | double | widened | filtered | ratio | "
    "fp32 |\n|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n"
  );
  const int counts[3] = { 2000, 20000, 200000 };
  for( int c : counts ) {
    char name[32];
    std::snprintf( name, sizeof( name ), "ellipsoid %d", c );
    climb_row( name, ellipsoid_hull( c, rng, arena, scratch ), dirs, m );
  }
  return 0;
}
