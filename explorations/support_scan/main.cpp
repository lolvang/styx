// The support scan on one array of vec3 against separate x, y and z arrays: how fast can a scan
// over vec3s be, with each level's instructions, against the library's scan on three arrays of
// doubles (batch::furthest_along), and the polygon hull's scalar loop?
//
// Every scan returns the index of the point furthest along a direction, the lowest index among
// equals, from ( x dx + y dy ) + z dz with separate multiplies and additions, so all must agree
// bit for bit. A vec3 is [ x y z 0 ] in 32 bytes. Products first means each vec3 multiplied whole
// by [ dx dy dz 0 ]; its unused lane adds 0 to z dz, which changes no comparison.
//
//   loop       the polygon hull's face search: one vec3 at a time, scalar
//   soa        the library's batch::furthest_along on x, y and z arrays
//   aos        the library's chains on the vec3s, each 4 points (sse: 2) transposed into x, y and
//              z registers by lanes::load_aos (avx: 4 unpacks, 3 lane swaps)
//   hadd       avx and up, products first; two hadds give [ x0+y0 x1+y1 z0 z1 ] and the same
//              for points 2 and 3; two lane swaps and an add
//   hblend     as hadd, then one lane swap and one blend: [ z0 z1 s2 s3 ] + [ s0 s1 z2 z3 ]
//   ublend     as hblend with unpacks and an add in place of each hadd
//   halves     the 16-byte halves loaded into place: [ x0 y0 x2 y2 ] and the like straight from
//              memory (4 loads, 4 inserts), then 3 unpacks
//   bcast      as halves, each half broadcast from memory and two blended: 4 blends, 3 unpacks
//   soa512     v4: the library's chains on the arrays with 8 doubles a register
//   aos512     v4: 8 points, two a register, transposed by 4 permutex2var and 3 128-bit block
//              shuffles
//   blend512   v4: products first; 4 permutex2var give [ s0..s3 z0..z3 ] for points 0-3 and
//              4-7, then one block shuffle and one blend
//   gather512  v4: x, y and z of 8 points by 3 gathers
//
// Points are random unit vectors, the normals of a round hull. Each call's direction is chosen
// by the last call's answer, so the calls wait on each other as a support query's do; the time
// is the fastest of the passes, warm in cache.
//
// With "planes" it runs the plane query instead: of m planes, the one a point lies furthest above,
// with the planes as the polygon hull keeps them (vec3 normals and an offsets array), as the
// bundled hull, today's polygon hull (four arrays), and packed ([ nx ny nz o ] in one 32-byte
// value, the vec3's unused lane holding the offset), each with the library's search and chains, and
// at v4 8 a register.
//
// All storage is arenas. Run with "small" for a quick run, "lib" to time only the loop and the
// library's scans, from 2 points.
#include <cstdio>
#include <cstring>

#include "../../src/styx.h"
#include "../compiler.h"

#if defined( __clang__ ) && defined( __FMA__ )
#pragma clang fp contract( off ) // the library's formula, unfused
#endif

using namespace styx;
namespace bh = styx::batch::helpers;
using lanes  = bh::lanes;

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

  vec3 random_unit( xor_shift::Rng32 &rng ) {
    for( ;; ) {
      const vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
      const fp64 q = dot( p, p );
      if( q <= 1 && q > 1e-6 ) {
        return norm( p );
      }
    }
  }

  // Point i + k, or point i past n.
  STYX_FORCE_INLINE std::size_t clamp( std::size_t i, std::size_t k, std::size_t n ) {
    return i + k < n ? i + k : i;
  }

#if defined( VECMATH_HAS_AVX512 )
  // 8 doubles a register, as the library's lanes are written.
  struct lanes512 {
    static constexpr std::size_t width = 8;
    using reg                          = __m512d;
    using mask                         = __mmask8;
    static STYX_FORCE_INLINE reg add( const reg &a, const reg &b ) { return _mm512_add_pd( a, b ); }
    static STYX_FORCE_INLINE reg mul( const reg &a, const reg &b ) { return _mm512_mul_pd( a, b ); }
    static STYX_FORCE_INLINE reg emax( const reg &a, const reg &b ) {
      return _mm512_max_pd( a, b );
    }
    static STYX_FORCE_INLINE reg emin( const reg &a, const reg &b ) {
      return _mm512_min_pd( a, b );
    }
    static STYX_FORCE_INLINE reg  set1( fp64 a ) { return _mm512_set1_pd( a ); }
    static STYX_FORCE_INLINE mask gt( const reg &a, const reg &b ) {
      return _mm512_cmp_pd_mask( a, b, _CMP_GT_OQ );
    }
    static STYX_FORCE_INLINE mask eq( const reg &a, const reg &b ) {
      return _mm512_cmp_pd_mask( a, b, _CMP_EQ_OQ );
    }
    static STYX_FORCE_INLINE reg select( mask m, const reg &a, const reg &b ) {
      return _mm512_mask_blend_pd( m, b, a );
    }
    static STYX_FORCE_INLINE reg  hmax( const reg &a ) { return set1( _mm512_reduce_max_pd( a ) ); }
    static STYX_FORCE_INLINE reg  hmin( const reg &a ) { return set1( _mm512_reduce_min_pd( a ) ); }
    static STYX_FORCE_INLINE fp64 first( const reg &a ) { return _mm512_cvtsd_f64( a ); }
    static STYX_FORCE_INLINE uint32 bits( mask m ) { return uint32( m ); }
    static STYX_FORCE_INLINE reg    indices( std::size_t i, std::size_t e ) {
      return _mm512_setr_pd(
        fp64( i ), fp64( clamp( i, 1, e ) ), fp64( clamp( i, 2, e ) ), fp64( clamp( i, 3, e ) ),
        fp64( clamp( i, 4, e ) ), fp64( clamp( i, 5, e ) ), fp64( clamp( i, 6, e ) ),
        fp64( clamp( i, 7, e ) )
      );
    }
  };
#endif

  // ---- The values along d of L::width points: at( i, n ) past n repeats point i, full( i ) has
  // them all.

  struct along_soa {
    const fp64       *x, *y, *z;
    lanes::reg        dx, dy, dz;
    STYX_FORCE_INLINE lanes::reg at( std::size_t i, std::size_t n ) const {
      return lanes::add(
        lanes::add(
          lanes::mul( lanes::load( x, i, n ), dx ), lanes::mul( lanes::load( y, i, n ), dy )
        ),
        lanes::mul( lanes::load( z, i, n ), dz )
      );
    }
    STYX_FORCE_INLINE lanes::reg full( std::size_t i ) const {
      return lanes::add(
        lanes::add(
          lanes::mul( lanes::loadu( x + i ), dx ), lanes::mul( lanes::loadu( y + i ), dy )
        ),
        lanes::mul( lanes::loadu( z + i ), dz )
      );
    }
  };

  struct along_aos {
    const vec3       *p;
    lanes::reg        dx, dy, dz;
    STYX_FORCE_INLINE lanes::reg at( std::size_t i, std::size_t n ) const {
      lanes::reg x, y, z;
      lanes::load_aos( p, i, n, x, y, z );
      return lanes::add(
        lanes::add( lanes::mul( x, dx ), lanes::mul( y, dy ) ), lanes::mul( z, dz )
      );
    }
    STYX_FORCE_INLINE lanes::reg full( std::size_t i ) const { return at( i, i + lanes::width ); }
  };

#if defined( VECMATH_HAS_AVX )
  enum avx_way { way_hadd, way_hblend, way_ublend };

  template <int Way> struct along_products {
    const vec3 *p;
    __m256d     d; // [ dx dy dz 0 ]
    // [ x0+y0 x1+y1 z0 z1 ] from points a and b
    STYX_FORCE_INLINE __m256d pair( const vec3 &a, const vec3 &b ) const {
      const __m256d pa = _mm256_mul_pd( a.s, d ), pb = _mm256_mul_pd( b.s, d );
      if( Way == way_ublend ) {
        return _mm256_add_pd( _mm256_unpacklo_pd( pa, pb ), _mm256_unpackhi_pd( pa, pb ) );
      }
      return _mm256_hadd_pd( pa, pb );
    }
    STYX_FORCE_INLINE __m256d
      four( const vec3 &a, const vec3 &b, const vec3 &c, const vec3 &e ) const {
      const __m256d h01 = pair( a, b ), h23 = pair( c, e );
      if( Way == way_hadd ) {
        return _mm256_add_pd(
          _mm256_permute2f128_pd( h01, h23, 0x20 ), _mm256_permute2f128_pd( h01, h23, 0x31 )
        );
      }
      // [ s0 s1 z2 z3 ] + [ z0 z1 s2 s3 ]
      return _mm256_add_pd(
        _mm256_blend_pd( h01, h23, 0xC ), _mm256_permute2f128_pd( h01, h23, 0x21 )
      );
    }
    STYX_FORCE_INLINE __m256d at( std::size_t i, std::size_t n ) const {
      return four( p[i], p[clamp( i, 1, n )], p[clamp( i, 2, n )], p[clamp( i, 3, n )] );
    }
    STYX_FORCE_INLINE __m256d full( std::size_t i ) const {
      return four( p[i], p[i + 1], p[i + 2], p[i + 3] );
    }
  };

  struct along_halves {
    const fp64 *p; // the vec3s as doubles, 4 a point
    __m256d     dx, dy, dz;
    STYX_FORCE_INLINE __m256d
      four( const fp64 *a, const fp64 *b, const fp64 *c, const fp64 *e ) const {
      const __m256d ac =
        _mm256_insertf128_pd( _mm256_castpd128_pd256( _mm_loadu_pd( a ) ), _mm_loadu_pd( c ), 1 );
      const __m256d be =
        _mm256_insertf128_pd( _mm256_castpd128_pd256( _mm_loadu_pd( b ) ), _mm_loadu_pd( e ), 1 );
      const __m256d acz = _mm256_insertf128_pd(
        _mm256_castpd128_pd256( _mm_loadu_pd( a + 2 ) ), _mm_loadu_pd( c + 2 ), 1
      );
      const __m256d bez = _mm256_insertf128_pd(
        _mm256_castpd128_pd256( _mm_loadu_pd( b + 2 ) ), _mm_loadu_pd( e + 2 ), 1
      );
      const __m256d x = _mm256_unpacklo_pd( ac, be ); // [ x0 x1 x2 x3 ]
      const __m256d y = _mm256_unpackhi_pd( ac, be );
      const __m256d z = _mm256_unpacklo_pd( acz, bez );
      return _mm256_add_pd(
        _mm256_add_pd( _mm256_mul_pd( x, dx ), _mm256_mul_pd( y, dy ) ), _mm256_mul_pd( z, dz )
      );
    }
    STYX_FORCE_INLINE __m256d at( std::size_t i, std::size_t n ) const {
      return four(
        p + 4 * i, p + 4 * clamp( i, 1, n ), p + 4 * clamp( i, 2, n ), p + 4 * clamp( i, 3, n )
      );
    }
    STYX_FORCE_INLINE __m256d full( std::size_t i ) const {
      return four( p + 4 * i, p + 4 * i + 4, p + 4 * i + 8, p + 4 * i + 12 );
    }
  };
  // As halves, the 16-byte halves broadcast from memory into both lanes and blended into place:
  // [ x0 y0 x0 y0 ] and [ x2 y2 x2 y2 ] blended to [ x0 y0 x2 y2 ].
  struct along_bcast {
    const fp64                      *p;
    __m256d                          dx, dy, dz;
    static STYX_FORCE_INLINE __m256d pair( const fp64 *a, const fp64 *c ) {
      return _mm256_blend_pd(
        _mm256_broadcast_pd( reinterpret_cast<const __m128d *>( a ) ),
        _mm256_broadcast_pd( reinterpret_cast<const __m128d *>( c ) ), 0xC
      );
    }
    STYX_FORCE_INLINE __m256d
      four( const fp64 *a, const fp64 *b, const fp64 *c, const fp64 *e ) const {
      const __m256d ac = pair( a, c ), be = pair( b, e ), acz = pair( a + 2, c + 2 ),
                    bez = pair( b + 2, e + 2 );
      const __m256d x   = _mm256_unpacklo_pd( ac, be );
      const __m256d y   = _mm256_unpackhi_pd( ac, be );
      const __m256d z   = _mm256_unpacklo_pd( acz, bez );
      return _mm256_add_pd(
        _mm256_add_pd( _mm256_mul_pd( x, dx ), _mm256_mul_pd( y, dy ) ), _mm256_mul_pd( z, dz )
      );
    }
    STYX_FORCE_INLINE __m256d at( std::size_t i, std::size_t n ) const {
      return four(
        p + 4 * i, p + 4 * clamp( i, 1, n ), p + 4 * clamp( i, 2, n ), p + 4 * clamp( i, 3, n )
      );
    }
    STYX_FORCE_INLINE __m256d full( std::size_t i ) const {
      return four( p + 4 * i, p + 4 * i + 4, p + 4 * i + 8, p + 4 * i + 12 );
    }
  };
#endif

#if defined( VECMATH_HAS_AVX512 )
  struct along_soa512 {
    const fp64               *x, *y, *z;
    __m512d                   dx, dy, dz;
    STYX_FORCE_INLINE __m512d load( const fp64 *a, std::size_t i, std::size_t n ) const {
      if( i + 8 <= n ) {
        return _mm512_loadu_pd( a + i );
      }
      return _mm512_setr_pd(
        a[i], a[clamp( i, 1, n )], a[clamp( i, 2, n )], a[clamp( i, 3, n )], a[clamp( i, 4, n )],
        a[clamp( i, 5, n )], a[clamp( i, 6, n )], a[clamp( i, 7, n )]
      );
    }
    STYX_FORCE_INLINE __m512d at( std::size_t i, std::size_t n ) const {
      return _mm512_add_pd(
        _mm512_add_pd( _mm512_mul_pd( load( x, i, n ), dx ), _mm512_mul_pd( load( y, i, n ), dy ) ),
        _mm512_mul_pd( load( z, i, n ), dz )
      );
    }
    STYX_FORCE_INLINE __m512d full( std::size_t i ) const {
      return _mm512_add_pd(
        _mm512_add_pd(
          _mm512_mul_pd( _mm512_loadu_pd( x + i ), dx ),
          _mm512_mul_pd( _mm512_loadu_pd( y + i ), dy )
        ),
        _mm512_mul_pd( _mm512_loadu_pd( z + i ), dz )
      );
    }
  };

  // Points a and b in one register.
  STYX_FORCE_INLINE __m512d two( const vec3 &a, const vec3 &b ) {
    return _mm512_insertf64x4( _mm512_castpd256_pd512( a.s ), b.s, 1 );
  }

  enum avx512_way { way_transpose, way_blend };

  template <int Way> struct along_aos512 {
    const vec3 *p;
    __m512d     dx, dy, dz, d; // d: [ dx dy dz 0 dx dy dz 0 ]
    // q0 to q3: points 0-1, 2-3, 4-5, 6-7
    STYX_FORCE_INLINE __m512d eight( __m512d q0, __m512d q1, __m512d q2, __m512d q3 ) const {
      if( Way == way_transpose ) {
        const __m512i ixy = _mm512_setr_epi64( 0, 4, 8, 12, 1, 5, 9, 13 );
        const __m512i iz  = _mm512_setr_epi64( 2, 6, 10, 14, 2, 6, 10, 14 );
        const __m512d u   = _mm512_permutex2var_pd( q0, ixy, q1 ); // [ x0-3 y0-3 ]
        const __m512d v   = _mm512_permutex2var_pd( q0, iz, q1 );  // [ z0-3 z0-3 ]
        const __m512d u2  = _mm512_permutex2var_pd( q2, ixy, q3 );
        const __m512d v2  = _mm512_permutex2var_pd( q2, iz, q3 );
        const __m512d x   = _mm512_shuffle_f64x2( u, u2, 0x44 );
        const __m512d y   = _mm512_shuffle_f64x2( u, u2, 0xEE );
        const __m512d z   = _mm512_shuffle_f64x2( v, v2, 0x44 );
        return _mm512_add_pd(
          _mm512_add_pd( _mm512_mul_pd( x, dx ), _mm512_mul_pd( y, dy ) ), _mm512_mul_pd( z, dz )
        );
      }
      const __m512i is = _mm512_setr_epi64( 0, 4, 8, 12, 2, 6, 10, 14 ); // [ x0-3 z0-3 ]
      const __m512i it = _mm512_setr_epi64( 1, 5, 9, 13, 3, 7, 11, 15 ); // [ y0-3 w0-3 ]
      q0               = _mm512_mul_pd( q0, d );
      q1               = _mm512_mul_pd( q1, d );
      q2               = _mm512_mul_pd( q2, d );
      q3               = _mm512_mul_pd( q3, d );
      const __m512d u =
        _mm512_add_pd( _mm512_permutex2var_pd( q0, is, q1 ), _mm512_permutex2var_pd( q0, it, q1 ) );
      const __m512d u2 =
        _mm512_add_pd( _mm512_permutex2var_pd( q2, is, q3 ), _mm512_permutex2var_pd( q2, it, q3 ) );
      // [ s0-3 z4-7 ] + [ z0-3 s4-7 ]
      return _mm512_add_pd(
        _mm512_mask_blend_pd( 0xF0, u, u2 ), _mm512_shuffle_f64x2( u, u2, 0x4E )
      );
    }
    STYX_FORCE_INLINE __m512d at( std::size_t i, std::size_t n ) const {
      return eight(
        two( p[i], p[clamp( i, 1, n )] ), two( p[clamp( i, 2, n )], p[clamp( i, 3, n )] ),
        two( p[clamp( i, 4, n )], p[clamp( i, 5, n )] ),
        two( p[clamp( i, 6, n )], p[clamp( i, 7, n )] )
      );
    }
    STYX_FORCE_INLINE __m512d full( std::size_t i ) const {
      const fp64 *f = &p[i].x;
      return eight(
        _mm512_loadu_pd( f ), _mm512_loadu_pd( f + 8 ), _mm512_loadu_pd( f + 16 ),
        _mm512_loadu_pd( f + 24 )
      );
    }
  };

  struct along_gather512 {
    const fp64               *p; // the vec3s as doubles, 4 a point
    __m512d                   dx, dy, dz;
    STYX_FORCE_INLINE __m512d from( const fp64 *f, __m512i idx ) const {
      const __m512d x = _mm512_i64gather_pd( idx, f, 8 );
      const __m512d y = _mm512_i64gather_pd( idx, f + 1, 8 );
      const __m512d z = _mm512_i64gather_pd( idx, f + 2, 8 );
      return _mm512_add_pd(
        _mm512_add_pd( _mm512_mul_pd( x, dx ), _mm512_mul_pd( y, dy ) ), _mm512_mul_pd( z, dz )
      );
    }
    STYX_FORCE_INLINE __m512d at( std::size_t i, std::size_t n ) const {
      const __m512i idx = _mm512_setr_epi64(
        0, 4 * ( clamp( i, 1, n ) - i ), 4 * ( clamp( i, 2, n ) - i ), 4 * ( clamp( i, 3, n ) - i ),
        4 * ( clamp( i, 4, n ) - i ), 4 * ( clamp( i, 5, n ) - i ), 4 * ( clamp( i, 6, n ) - i ),
        4 * ( clamp( i, 7, n ) - i )
      );
      return from( p + 4 * i, idx );
    }
    STYX_FORCE_INLINE __m512d full( std::size_t i ) const {
      return from( p + 4 * i, _mm512_setr_epi64( 0, 4, 8, 12, 16, 20, 24, 28 ) );
    }
  };
#endif

  // The library's furthest_along_chains (batch/helpers/extremes_helpers.inl) over A's values in
  // L's registers: 2 chains of L::width lanes.
  template <class L, class A> STYX_FORCE_INLINE uint32 chains( const A &a, std::size_t n ) {
    if( n == 0 ) {
      return 0;
    }
    constexpr std::size_t C = 2, W = L::width;
    const typename L::reg iota     = L::indices( 0, W );
    const typename L::reg first    = a.at( 0, n );
    const typename L::reg first_at = L::indices( 0, n );
    const typename L::reg step     = L::set1( fp64( C * W ) );
    typename L::reg       best[C], best_at[C], at[C];
    for( std::size_t c = 0; c < C; ++c ) {
      best[c]    = first;
      best_at[c] = first_at;
      at[c]      = L::add( L::set1( fp64( ( c + 1 ) * W ) ), iota );
    }
    std::size_t i = W;
    for( ; i + C * W <= n; i += C * W ) {
      for( std::size_t c = 0; c < C; ++c ) {
        const typename L::reg  v  = a.full( i + c * W );
        const typename L::mask up = L::gt( v, best[c] );
        best[c]                   = L::select( up, v, best[c] );
        best_at[c]                = L::select( up, at[c], best_at[c] );
        at[c]                     = L::add( at[c], step );
      }
    }
    typename L::reg tail_at = L::add( L::set1( fp64( uint32( i ) ) ), iota );
    for( ; i < n; i += W ) {
      const typename L::reg  v   = a.at( i, n );
      const typename L::reg  idx = i + W <= n ? tail_at : L::indices( i, n );
      const typename L::mask up  = L::gt( v, best[0] );
      best[0]                    = L::select( up, v, best[0] );
      best_at[0]                 = L::select( up, idx, best_at[0] );
      tail_at                    = L::add( tail_at, L::set1( fp64( W ) ) );
    }
    typename L::reg top = best[0];
    for( std::size_t c = 1; c < C; ++c ) {
      top = L::emax( top, best[c] );
    }
    top                       = L::hmax( top );
    const typename L::reg big = L::set1( 4294967296.0 );
    typename L::reg       low = L::select( L::eq( best[0], top ), best_at[0], big );
    for( std::size_t c = 1; c < C; ++c ) {
      low = L::emin( low, L::select( L::eq( best[c], top ), best_at[c], big ) );
    }
    const fp64 index = L::first( L::hmin( low ) );
    return index < 4294967296.0 ? uint32( index ) : 0;
  }

  // Blocks of block_points points: only each block's largest value, in 2 chains of maxima; the
  // first block whose largest beats every earlier block's is kept, then searched for the first
  // point reaching it. No index lanes: per register one max instead of a compare, two selects
  // and an add.
  constexpr std::size_t block_points = 128;

  template <class L, class A> STYX_FORCE_INLINE uint32 blocks( const A &a, std::size_t n ) {
    if( n == 0 ) {
      return 0;
    }
    constexpr std::size_t W   = L::width;
    fp64                  top = 0;
    std::size_t           at  = 0;
    for( std::size_t b = 0; b < n; b += block_points ) {
      const std::size_t e  = b + block_points < n ? b + block_points : n;
      typename L::reg   m0 = a.at( b, n ), m1 = m0;
      std::size_t       i = b + W;
      for( ; i + 2 * W <= e; i += 2 * W ) {
        m0 = L::emax( m0, a.full( i ) );
        m1 = L::emax( m1, a.full( i + W ) );
      }
      for( ; i < e; i += W ) {
        m0 = L::emax( m0, a.at( i, e ) );
      }
      const fp64 t = L::first( L::hmax( L::emax( m0, m1 ) ) );
      if( b == 0 || t > top ) {
        top = t;
        at  = b;
      }
    }
    const typename L::reg t = L::set1( top );
    const std::size_t     e = at + block_points < n ? at + block_points : n;
    for( std::size_t i = at; i < e; i += W ) {
      const uint32 hit = L::bits( L::eq( a.at( i, e ), t ) );
      if( hit != 0 ) {
        uint32 lane = 0;
        while( ( hit >> lane & 1 ) == 0 ) {
          ++lane;
        }
        return uint32( i + lane );
      }
    }
    return uint32( at ); // only with NaN
  }

  // ---- The scans, out of line.

  struct points {
    const vec3 *p;
    const fp64 *x, *y, *z;
    std::size_t n;
  };

  NOINL uint32 kit_scan_loop( const points &s, const vec3 &d ) {
    uint32 best = 0;
    fp64   most = -DBL_MAX;
    for( std::size_t k = 0; k < s.n; ++k ) {
      const vec3 q = s.p[k];
      const fp64 a = q.x * d.x + q.y * d.y + q.z * d.z;
      if( a > most ) {
        most = a;
        best = uint32( k );
      }
    }
    return best;
  }

  NOINL uint32 kit_scan_soa( const points &s, const vec3 &d ) {
    return batch::furthest_along( s.x, s.y, s.z, s.n, d );
  }

  // The library's scan on vec3s, and its two halves forced.
  NOINL uint32 kit_scan_lib( const points &s, const vec3 &d ) {
    return batch::furthest_along( s.p, s.n, d );
  }
  NOINL uint32 kit_scan_lib_search( const points &s, const vec3 &d ) {
    const batch::helpers::along_aos a = { s.p };
    return batch::helpers::furthest_along_search( a, s.n, d );
  }
  NOINL uint32 kit_scan_lib_chains( const points &s, const vec3 &d ) {
#if defined( VECMATH_HAS_AVX512 )
    const batch::helpers::along_aos_wide a = { s.p };
#else
    const batch::helpers::along_aos a = { s.p };
#endif
    return batch::helpers::furthest_along_chains( a, s.n, d );
  }

  NOINL uint32 kit_scan_aos( const points &s, const vec3 &d ) {
    along_aos a;
    a.p  = s.p;
    a.dx = lanes::set1( d.x );
    a.dy = lanes::set1( d.y );
    a.dz = lanes::set1( d.z );
    return chains<lanes>( a, s.n );
  }

  NOINL uint32 kit_scan_soa_blocks( const points &s, const vec3 &d ) {
    along_soa a;
    a.x  = s.x;
    a.y  = s.y;
    a.z  = s.z;
    a.dx = lanes::set1( d.x );
    a.dy = lanes::set1( d.y );
    a.dz = lanes::set1( d.z );
    return blocks<lanes>( a, s.n );
  }

  NOINL uint32 kit_scan_aos_blocks( const points &s, const vec3 &d ) {
    along_aos a;
    a.p  = s.p;
    a.dx = lanes::set1( d.x );
    a.dy = lanes::set1( d.y );
    a.dz = lanes::set1( d.z );
    return blocks<lanes>( a, s.n );
  }

#if defined( VECMATH_HAS_AVX )
  NOINL uint32 kit_scan_ublend_blocks( const points &s, const vec3 &d ) {
    along_products<way_ublend> a;
    a.p = s.p;
    a.d = _mm256_setr_pd( d.x, d.y, d.z, 0.0 );
    return blocks<lanes>( a, s.n );
  }

  template <int Way> STYX_FORCE_INLINE uint32 scan_products( const points &s, const vec3 &d ) {
    along_products<Way> a;
    a.p = s.p;
    a.d = _mm256_setr_pd( d.x, d.y, d.z, 0.0 );
    return chains<lanes>( a, s.n );
  }
  NOINL uint32 kit_scan_hadd( const points &s, const vec3 &d ) {
    return scan_products<way_hadd>( s, d );
  }
  NOINL uint32 kit_scan_hblend( const points &s, const vec3 &d ) {
    return scan_products<way_hblend>( s, d );
  }
  NOINL uint32 kit_scan_ublend( const points &s, const vec3 &d ) {
    return scan_products<way_ublend>( s, d );
  }
  NOINL uint32 kit_scan_bcast( const points &s, const vec3 &d ) {
    along_bcast a;
    a.p  = &s.p[0].x;
    a.dx = _mm256_set1_pd( d.x );
    a.dy = _mm256_set1_pd( d.y );
    a.dz = _mm256_set1_pd( d.z );
    return chains<lanes>( a, s.n );
  }
  NOINL uint32 kit_scan_halves( const points &s, const vec3 &d ) {
    along_halves a;
    a.p  = &s.p[0].x;
    a.dx = _mm256_set1_pd( d.x );
    a.dy = _mm256_set1_pd( d.y );
    a.dz = _mm256_set1_pd( d.z );
    return chains<lanes>( a, s.n );
  }
#endif

#if defined( VECMATH_HAS_AVX512 )
  NOINL uint32 kit_scan_soa512( const points &s, const vec3 &d ) {
    along_soa512 a;
    a.x  = s.x;
    a.y  = s.y;
    a.z  = s.z;
    a.dx = _mm512_set1_pd( d.x );
    a.dy = _mm512_set1_pd( d.y );
    a.dz = _mm512_set1_pd( d.z );
    return chains<lanes512>( a, s.n );
  }
  template <int Way> STYX_FORCE_INLINE uint32 scan_aos512( const points &s, const vec3 &d ) {
    along_aos512<Way> a;
    a.p  = s.p;
    a.dx = _mm512_set1_pd( d.x );
    a.dy = _mm512_set1_pd( d.y );
    a.dz = _mm512_set1_pd( d.z );
    a.d  = _mm512_setr_pd( d.x, d.y, d.z, 0.0, d.x, d.y, d.z, 0.0 );
    return chains<lanes512>( a, s.n );
  }
  NOINL uint32 kit_scan_aos512( const points &s, const vec3 &d ) {
    return scan_aos512<way_transpose>( s, d );
  }
  NOINL uint32 kit_scan_blend512( const points &s, const vec3 &d ) {
    return scan_aos512<way_blend>( s, d );
  }
  NOINL uint32 kit_scan_soa512_blocks( const points &s, const vec3 &d ) {
    along_soa512 a;
    a.x  = s.x;
    a.y  = s.y;
    a.z  = s.z;
    a.dx = _mm512_set1_pd( d.x );
    a.dy = _mm512_set1_pd( d.y );
    a.dz = _mm512_set1_pd( d.z );
    return blocks<lanes512>( a, s.n );
  }
  NOINL uint32 kit_scan_aos512_blocks( const points &s, const vec3 &d ) {
    along_aos512<way_transpose> a;
    a.p  = s.p;
    a.dx = _mm512_set1_pd( d.x );
    a.dy = _mm512_set1_pd( d.y );
    a.dz = _mm512_set1_pd( d.z );
    a.d  = _mm512_setr_pd( d.x, d.y, d.z, 0.0, d.x, d.y, d.z, 0.0 );
    return blocks<lanes512>( a, s.n );
  }
  NOINL uint32 kit_scan_gather512( const points &s, const vec3 &d ) {
    along_gather512 a;
    a.p  = &s.p[0].x;
    a.dx = _mm512_set1_pd( d.x );
    a.dy = _mm512_set1_pd( d.y );
    a.dz = _mm512_set1_pd( d.z );
    return chains<lanes512>( a, s.n );
  }
#endif

  typedef uint32 ( *scan_fn )( const points &, const vec3 & );
  struct scan_entry {
    const char *name;
    scan_fn     fn;
  };
  // clang-format off
  // "lib": only the loop and the library's scans, at few points too.
  const scan_entry lib_scans[] = {
    { "loop", kit_scan_loop },
    { "soa", kit_scan_soa },
    { "lib", kit_scan_lib },
    { "lib-search", kit_scan_lib_search },
    { "lib-chains", kit_scan_lib_chains },
  };
  const scan_entry scans[] = {
    { "loop", kit_scan_loop },
    { "lib", kit_scan_lib },
    { "soa", kit_scan_soa },
    { "aos", kit_scan_aos },
    { "soa-b", kit_scan_soa_blocks },
    { "aos-b", kit_scan_aos_blocks },
#if defined( VECMATH_HAS_AVX )
    { "hadd", kit_scan_hadd },
    { "hblend", kit_scan_hblend },
    { "ublend", kit_scan_ublend },
    { "halves", kit_scan_halves },
    { "bcast", kit_scan_bcast },
    { "ublend-b", kit_scan_ublend_blocks },
#endif
#if defined( VECMATH_HAS_AVX512 )
    { "soa512", kit_scan_soa512 },
    { "aos512", kit_scan_aos512 },
    { "blend512", kit_scan_blend512 },
    { "gather512", kit_scan_gather512 },
    { "soa512-b", kit_scan_soa512_blocks },
    { "aos512-b", kit_scan_aos512_blocks },
#endif
  };
  // clang-format on
  const int all_count = int( sizeof( scans ) / sizeof( scans[0] ) );
  const int lib_count = int( sizeof( lib_scans ) / sizeof( lib_scans[0] ) );

  // ns per call, the fastest of `passes` passes of `calls` dependent calls.
  fp64 time_scan(
    scan_fn fn, const points &s, const vec3 *ds, uint32 mask, int calls, int passes
  ) {
    fp64 fastest = 1e30;
    for( int pass = 0; pass < passes; ++pass ) {
      uint32       a = 0;
      timer::Timer clock;
      for( int i = 0; i < calls; ++i ) {
        a = fn( s, ds[( uint32( i ) + a ) & mask] );
      }
      const fp64 t = clock.tick();
      keep_value( a );
      fastest = t < fastest ? t : fastest;
    }
    return 1e9 * fastest / calls;
  }
  // ---- The plane query: of m planes, the one a point lies furthest above, the largest
  // ( ( nx px + ny py ) + nz pz ) - o, the lowest index among equals. The point plays the
  // direction's part (along_dir), the planes the points'.

  struct planes {
    const vec3 *n;  // normals as the polygon hull keeps them
    const fp64 *o;  // offsets
    const fp64 *nx; // as the bundled (today's polygon) hull: four arrays
    const fp64 *ny;
    const fp64 *nz;
    const fp64 *pk; // packed: [ nx ny nz o ] per plane, 32 bytes
    std::size_t m;
  };

  NOINL uint32 plane_loop( const planes &s, const vec3 &q ) {
    uint32 best = 0;
    fp64   most = -DBL_MAX;
    for( std::size_t k = 0; k < s.m; ++k ) {
      const vec3 n = s.n[k];
      const fp64 a = ( ( n.x * q.x + n.y * q.y ) + n.z * q.z ) - s.o[k];
      if( a > most ) {
        most = a;
        best = uint32( k );
      }
    }
    return best;
  }

  typedef bh::along_dir<lanes> pdir;

  STYX_FORCE_INLINE lanes::reg plane_of(
    const lanes::reg &x, const lanes::reg &y, const lanes::reg &z, const lanes::reg &o,
    const pdir &d
  ) {
    return lanes::sub(
      lanes::add(
        lanes::add( lanes::mul( x, d.dx ), lanes::mul( y, d.dy ) ), lanes::mul( z, d.dz )
      ),
      o
    );
  }

  struct plane_soa {
    using lanes_t = lanes;
    typedef pdir      dir;
    const fp64       *nx, *ny, *nz, *o;
    STYX_FORCE_INLINE lanes::reg at( std::size_t i, std::size_t e, const dir &d ) const {
      return plane_of(
        lanes::load( nx, i, e ), lanes::load( ny, i, e ), lanes::load( nz, i, e ),
        lanes::load( o, i, e ), d
      );
    }
    STYX_FORCE_INLINE lanes::reg full( std::size_t i, const dir &d ) const {
      return plane_of(
        lanes::loadu( nx + i ), lanes::loadu( ny + i ), lanes::loadu( nz + i ),
        lanes::loadu( o + i ), d
      );
    }
  };

  struct plane_aos {
    using lanes_t = lanes;
    typedef pdir      dir;
    const vec3       *n;
    const fp64       *o;
    STYX_FORCE_INLINE lanes::reg at( std::size_t i, std::size_t e, const dir &d ) const {
      lanes::reg x, y, z;
      lanes::load_aos( n, i, e, x, y, z );
      return plane_of( x, y, z, lanes::load( o, i, e ), d );
    }
    STYX_FORCE_INLINE lanes::reg full( std::size_t i, const dir &d ) const {
      lanes::reg x, y, z;
      lanes::load_aos_full( n, i, x, y, z );
      return plane_of( x, y, z, lanes::loadu( o + i ), d );
    }
  };

  // Packed planes transposed whole: at avx 4 unpacks and 4 lane swaps give x, y, z and o of 4
  // planes; at sse 4 unpacks for 2.
  struct plane_packed {
    using lanes_t = lanes;
    typedef pdir dir;
    const fp64  *pk;
#if defined( VECMATH_HAS_AVX )
    static STYX_FORCE_INLINE lanes::reg four(
      const fp64 *a, const fp64 *b, const fp64 *c, const fp64 *e, const dir &d
    ) {
      const __m256d r0 = _mm256_load_pd( a ), r1 = _mm256_load_pd( b ), r2 = _mm256_load_pd( c ),
                    r3 = _mm256_load_pd( e );
      const __m256d t0 = _mm256_unpacklo_pd( r0, r1 ); // [ x0 x1 z0 z1 ]
      const __m256d t1 = _mm256_unpackhi_pd( r0, r1 ); // [ y0 y1 o0 o1 ]
      const __m256d t2 = _mm256_unpacklo_pd( r2, r3 );
      const __m256d t3 = _mm256_unpackhi_pd( r2, r3 );
      return plane_of(
        _mm256_permute2f128_pd( t0, t2, 0x20 ), _mm256_permute2f128_pd( t1, t3, 0x20 ),
        _mm256_permute2f128_pd( t0, t2, 0x31 ), _mm256_permute2f128_pd( t1, t3, 0x31 ), d
      );
    }
    STYX_FORCE_INLINE lanes::reg at( std::size_t i, std::size_t e, const dir &d ) const {
      return four(
        pk + 4 * i, pk + 4 * clamp( i, 1, e ), pk + 4 * clamp( i, 2, e ), pk + 4 * clamp( i, 3, e ),
        d
      );
    }
    STYX_FORCE_INLINE lanes::reg full( std::size_t i, const dir &d ) const {
      return four( pk + 4 * i, pk + 4 * i + 4, pk + 4 * i + 8, pk + 4 * i + 12, d );
    }
#else
    static STYX_FORCE_INLINE lanes::reg two( const fp64 *a, const fp64 *b, const dir &d ) {
      const __m128d a0 = _mm_load_pd( a ), a1 = _mm_load_pd( a + 2 );
      const __m128d b0 = _mm_load_pd( b ), b1 = _mm_load_pd( b + 2 );
      return plane_of(
        _mm_unpacklo_pd( a0, b0 ), _mm_unpackhi_pd( a0, b0 ), _mm_unpacklo_pd( a1, b1 ),
        _mm_unpackhi_pd( a1, b1 ), d
      );
    }
    STYX_FORCE_INLINE lanes::reg at( std::size_t i, std::size_t e, const dir &d ) const {
      return two( pk + 4 * i, pk + 4 * clamp( i, 1, e ), d );
    }
    STYX_FORCE_INLINE lanes::reg full( std::size_t i, const dir &d ) const {
      return two( pk + 4 * i, pk + 4 * i + 4, d );
    }
#endif
  };

#if defined( VECMATH_HAS_AVX512 )
  typedef bh::wide_lanes    wl;
  typedef bh::along_dir<wl> wdir;

  STYX_FORCE_INLINE __m512d plane_of512(
    const __m512d &x, const __m512d &y, const __m512d &z, const __m512d &o, const wdir &d
  ) {
    return _mm512_sub_pd(
      _mm512_add_pd(
        _mm512_add_pd( _mm512_mul_pd( x, d.dx ), _mm512_mul_pd( y, d.dy ) ),
        _mm512_mul_pd( z, d.dz )
      ),
      o
    );
  }

  STYX_FORCE_INLINE __m512d load8( const fp64 *a, std::size_t i, std::size_t e ) {
    if( i + 8 <= e ) {
      return _mm512_loadu_pd( a + i );
    }
    return _mm512_setr_pd(
      a[i], a[clamp( i, 1, e )], a[clamp( i, 2, e )], a[clamp( i, 3, e )], a[clamp( i, 4, e )],
      a[clamp( i, 5, e )], a[clamp( i, 6, e )], a[clamp( i, 7, e )]
    );
  }

  struct plane_soa512 {
    using lanes_t = wl;
    typedef wdir              dir;
    const fp64               *nx, *ny, *nz, *o;
    STYX_FORCE_INLINE __m512d at( std::size_t i, std::size_t e, const dir &d ) const {
      return plane_of512(
        load8( nx, i, e ), load8( ny, i, e ), load8( nz, i, e ), load8( o, i, e ), d
      );
    }
    STYX_FORCE_INLINE __m512d full( std::size_t i, const dir &d ) const {
      return plane_of512(
        _mm512_loadu_pd( nx + i ), _mm512_loadu_pd( ny + i ), _mm512_loadu_pd( nz + i ),
        _mm512_loadu_pd( o + i ), d
      );
    }
  };

  struct plane_aos512 {
    using lanes_t = wl;
    typedef wdir              dir;
    const vec3               *n;
    const fp64               *o;
    STYX_FORCE_INLINE __m512d at( std::size_t i, std::size_t e, const dir &d ) const {
      __m512d x, y, z;
      wl::load_aos( n, i, e, x, y, z );
      return plane_of512( x, y, z, load8( o, i, e ), d );
    }
    STYX_FORCE_INLINE __m512d full( std::size_t i, const dir &d ) const {
      __m512d x, y, z;
      wl::load_aos_full( n, i, x, y, z );
      return plane_of512( x, y, z, _mm512_loadu_pd( o + i ), d );
    }
  };

  // Packed, 8 planes two a register: 4 permutex2var and 4 block shuffles give x, y, z and o.
  struct plane_packed512 {
    using lanes_t = wl;
    typedef wdir                     dir;
    const fp64                      *pk;
    static STYX_FORCE_INLINE __m512d eight(
      const __m512d &q0, const __m512d &q1, const __m512d &q2, const __m512d &q3, const dir &d
    ) {
      const __m512i ixy = _mm512_setr_epi64( 0, 4, 8, 12, 1, 5, 9, 13 );
      const __m512i izo = _mm512_setr_epi64( 2, 6, 10, 14, 3, 7, 11, 15 );
      const __m512d u   = _mm512_permutex2var_pd( q0, ixy, q1 ); // [ x0-3 y0-3 ]
      const __m512d v   = _mm512_permutex2var_pd( q0, izo, q1 ); // [ z0-3 o0-3 ]
      const __m512d u2  = _mm512_permutex2var_pd( q2, ixy, q3 );
      const __m512d v2  = _mm512_permutex2var_pd( q2, izo, q3 );
      return plane_of512(
        _mm512_shuffle_f64x2( u, u2, 0x44 ), _mm512_shuffle_f64x2( u, u2, 0xEE ),
        _mm512_shuffle_f64x2( v, v2, 0x44 ), _mm512_shuffle_f64x2( v, v2, 0xEE ), d
      );
    }
    STYX_FORCE_INLINE __m512d two( std::size_t a, std::size_t b ) const {
      return _mm512_insertf64x4(
        _mm512_castpd256_pd512( _mm256_load_pd( pk + 4 * a ) ), _mm256_load_pd( pk + 4 * b ), 1
      );
    }
    STYX_FORCE_INLINE __m512d at( std::size_t i, std::size_t e, const dir &d ) const {
      return eight(
        two( i, clamp( i, 1, e ) ), two( clamp( i, 2, e ), clamp( i, 3, e ) ),
        two( clamp( i, 4, e ), clamp( i, 5, e ) ), two( clamp( i, 6, e ), clamp( i, 7, e ) ), d
      );
    }
    STYX_FORCE_INLINE __m512d full( std::size_t i, const dir &d ) const {
      const fp64 *f = pk + 4 * i;
      return eight(
        _mm512_loadu_pd( f ), _mm512_loadu_pd( f + 8 ), _mm512_loadu_pd( f + 16 ),
        _mm512_loadu_pd( f + 24 ), d
      );
    }
  };
#endif

  // Each layout with the library's search (few planes) and its chains.
  NOINL uint32 plane_soa_s( const planes &s, const vec3 &q ) {
    const plane_soa a = { s.nx, s.ny, s.nz, s.o };
    return bh::furthest_along_search( a, s.m, q );
  }
  NOINL uint32 plane_soa_c( const planes &s, const vec3 &q ) {
    const plane_soa a = { s.nx, s.ny, s.nz, s.o };
    return bh::furthest_along_chains( a, s.m, q );
  }
  NOINL uint32 plane_aos_s( const planes &s, const vec3 &q ) {
    const plane_aos a = { s.n, s.o };
    return bh::furthest_along_search( a, s.m, q );
  }
  NOINL uint32 plane_aos_c( const planes &s, const vec3 &q ) {
    const plane_aos a = { s.n, s.o };
    return bh::furthest_along_chains( a, s.m, q );
  }
  NOINL uint32 plane_pk_s( const planes &s, const vec3 &q ) {
    const plane_packed a = { s.pk };
    return bh::furthest_along_search( a, s.m, q );
  }
  NOINL uint32 plane_pk_c( const planes &s, const vec3 &q ) {
    const plane_packed a = { s.pk };
    return bh::furthest_along_chains( a, s.m, q );
  }
#if defined( VECMATH_HAS_AVX512 )
  NOINL uint32 plane_soa512_c( const planes &s, const vec3 &q ) {
    const plane_soa512 a = { s.nx, s.ny, s.nz, s.o };
    return bh::furthest_along_chains( a, s.m, q );
  }
  NOINL uint32 plane_aos512_c( const planes &s, const vec3 &q ) {
    const plane_aos512 a = { s.n, s.o };
    return bh::furthest_along_chains( a, s.m, q );
  }
  NOINL uint32 plane_pk512_c( const planes &s, const vec3 &q ) {
    const plane_packed512 a = { s.pk };
    return bh::furthest_along_chains( a, s.m, q );
  }
#endif

  typedef uint32 ( *plane_fn )( const planes &, const vec3 & );
  struct plane_entry {
    const char *name;
    plane_fn    fn;
  };
  // clang-format off
  const plane_entry plane_scans[] = {
    { "loop", plane_loop },
    { "soa-s", plane_soa_s },
    { "soa-c", plane_soa_c },
    { "aos-s", plane_aos_s },
    { "aos-c", plane_aos_c },
    { "pk-s", plane_pk_s },
    { "pk-c", plane_pk_c },
#if defined( VECMATH_HAS_AVX512 )
    { "soa512", plane_soa512_c },
    { "aos512", plane_aos512_c },
    { "pk512", plane_pk512_c },
#endif
  };
  // clang-format on
  const int plane_count = int( sizeof( plane_scans ) / sizeof( plane_scans[0] ) );

  planes make_planes( mem::arena_ref arena, const vec3 *n, const fp64 *o, std::size_t m ) {
    planes s;
    vec3  *nn = arena.push_array<vec3>( m );
    fp64  *oo = arena.push_array<fp64>( m );
    fp64  *xs = arena.push_array<fp64>( m ), *ys = arena.push_array<fp64>( m ),
         *zs = arena.push_array<fp64>( m );
    fp64 *pk = reinterpret_cast<fp64 *>( arena.push_array<vec3>( m ) ); // 32-byte aligned
    for( std::size_t k = 0; k < m; ++k ) {
      nn[k]         = n[k];
      oo[k]         = o[k];
      xs[k]         = n[k].x;
      ys[k]         = n[k].y;
      zs[k]         = n[k].z;
      pk[4 * k]     = n[k].x;
      pk[4 * k + 1] = n[k].y;
      pk[4 * k + 2] = n[k].z;
      pk[4 * k + 3] = o[k];
    }
    s.n  = nn;
    s.o  = oo;
    s.nx = xs;
    s.ny = ys;
    s.nz = zs;
    s.pk = pk;
    s.m  = m;
    return s;
  }

  fp64 time_plane(
    plane_fn fn, const planes &s, const vec3 *qs, uint32 mask, int calls, int passes
  ) {
    fp64 fastest = 1e30;
    for( int pass = 0; pass < passes; ++pass ) {
      uint32       a = 0;
      timer::Timer clock;
      for( int i = 0; i < calls; ++i ) {
        a = fn( s, qs[( uint32( i ) + a ) & mask] );
      }
      const fp64 t = clock.tick();
      keep_value( a );
      fastest = t < fastest ? t : fastest;
    }
    return 1e9 * fastest / calls;
  }

  // The planes of a round hull (unit normals, offsets 1 to 1.05) and query points in a ball of
  // radius 2: every layout checked against the loop, ties included, then timed.
  int run_planes( bool small ) {
    const int          passes = small ? 3 : 15;
    const uint32       nq     = 1024;
    const std::size_t  most   = 16384;
    mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
    xor_shift::Rng32   rng( 2027 );
    vec3              *n  = arena.push_array<vec3>( most );
    fp64              *o  = arena.push_array<fp64>( most );
    vec3              *qs = arena.push_array<vec3>( nq );
    for( std::size_t k = 0; k < most; ++k ) {
      n[k] = random_unit( rng );
      o[k] = 1 + 0.05 * rng.drand( 0, 1 );
    }
    for( uint32 i = 0; i < nq; ++i ) {
      qs[i] = random_unit( rng ) * ( 2 * rng.drand( 0, 1 ) );
    }
    const planes all = make_planes( arena, n, o, most );

    int wrong = 0, checks = 0;
    for( std::size_t m = 1; m <= 300; ++m ) {
      planes s = all;
      s.m      = m;
      for( uint32 k = 0; k < 64; ++k ) {
        const uint32 want = plane_loop( s, qs[k] );
        for( int j = 1; j < plane_count; ++j ) {
          const uint32 got = plane_scans[j].fn( s, qs[k] );
          if( got != want && wrong < 5 ) {
            std::printf(
              "%s: m %zu point %u: %u, the loop %u\n", plane_scans[j].name, m, k, got, want
            );
          }
          wrong += got != want;
          ++checks;
        }
      }
    }
    {
      // Ties: 600 planes repeating every 13.
      vec3 *tn = arena.push_array<vec3>( 600 );
      fp64 *to = arena.push_array<fp64>( 600 );
      for( std::size_t k = 0; k < 600; ++k ) {
        tn[k] = n[( k * 7 ) % 13];
        to[k] = o[( k * 7 ) % 13];
      }
      const planes s = make_planes( arena, tn, to, 600 );
      for( uint32 k = 0; k < 64; ++k ) {
        const uint32 want = plane_loop( s, qs[k] );
        for( int j = 1; j < plane_count; ++j ) {
          wrong += plane_scans[j].fn( s, qs[k] ) != want;
          ++checks;
        }
      }
    }
    std::printf(
      "level %s, plane query: answers differing from the loop: %d of %d\n\n", level_name, wrong,
      checks
    );

    std::printf(
      "ns per call (dependent calls, fastest of %d passes), lower is better.\n", passes
    );
    std::printf( "%6s", "planes" );
    for( int j = 0; j < plane_count; ++j ) {
      std::printf( " %8s", plane_scans[j].name );
    }
    std::printf( "\n" );
    const std::size_t sizes[] = { 4, 6, 8, 12, 16, 24, 32, 48, 64, 128, 256, 1024, 4096, 16384 };
    for( const std::size_t m : sizes ) {
      planes s        = all;
      s.m             = m;
      const int calls = int( ( small ? 2000000 : 20000000 ) / ( m + 16 ) ) + 64;
      std::printf( "%6zu", m );
      for( int j = 0; j < plane_count; ++j ) {
        std::printf( " %8.1f", time_plane( plane_scans[j].fn, s, qs, nq - 1, calls, passes ) );
      }
      std::printf( "\n" );
      std::fflush( stdout );
    }
    return 0;
  }
} // namespace

int main( int argc, char **argv ) {
  bool small = false, lib = false;
  for( int a = 1; a < argc; ++a ) {
    small = small || std::strcmp( argv[a], "small" ) == 0;
    lib   = lib || std::strcmp( argv[a], "lib" ) == 0;
    if( std::strcmp( argv[a], "planes" ) == 0 ) {
      return run_planes( small );
    }
  }
  const int          passes = small ? 3 : 15;
  const uint32       ndirs  = 1024;
  mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
  xor_shift::Rng32   rng( 2026 );
  const std::size_t  most = 16384;
  vec3              *p    = arena.push_array<vec3>( most );
  fp64              *x    = arena.push_array<fp64>( most );
  fp64              *y    = arena.push_array<fp64>( most );
  fp64              *z    = arena.push_array<fp64>( most );
  vec3              *ds   = arena.push_array<vec3>( ndirs );
  for( std::size_t i = 0; i < most; ++i ) {
    p[i] = random_unit( rng );
    x[i] = p[i].x;
    y[i] = p[i].y;
    z[i] = p[i].z;
  }
  for( uint32 i = 0; i < ndirs; ++i ) {
    ds[i] = random_unit( rng );
  }

  // Every scan agrees with the loop, on every size here and on ties (points repeated).
  int wrong = 0, checks = 0;
  for( std::size_t n = 1; n <= 300; ++n ) {
    const points s = { p, x, y, z, n };
    for( uint32 k = 0; k < 64; ++k ) {
      const uint32 want = kit_scan_loop( s, ds[k] );
      for( int j = 1; j < all_count; ++j ) {
        const uint32 got = scans[j].fn( s, ds[k] );
        if( got != want && wrong < 5 ) {
          std::printf(
            "%s: n %zu direction %u: %u, the loop %u\n", scans[j].name, n, k, got, want
          );
        }
        wrong += got != want;
        ++checks;
      }
    }
  }
  {
    vec3 *tp = arena.push_array<vec3>( 600 );
    fp64 *tx = arena.push_array<fp64>( 600 ), *ty = arena.push_array<fp64>( 600 ),
         *tz = arena.push_array<fp64>( 600 );
    for( std::size_t i = 0; i < 600; ++i ) {
      tp[i] = p[( i * 7 ) % 13];
      tx[i] = tp[i].x;
      ty[i] = tp[i].y;
      tz[i] = tp[i].z;
    }
    const points s = { tp, tx, ty, tz, 600 };
    for( uint32 k = 0; k < 64; ++k ) {
      const uint32 want = kit_scan_loop( s, ds[k] );
      for( int j = 1; j < all_count; ++j ) {
        wrong += scans[j].fn( s, ds[k] ) != want;
        ++checks;
      }
    }
  }
  std::printf(
    "level %s: answers differing from the loop: %d of %d\n\n", level_name, wrong, checks
  );

  std::printf( "ns per call (dependent calls, fastest of %d passes), lower is better.\n", passes );
  std::printf( "%6s", "points" );
  const scan_entry *timed       = lib ? lib_scans : scans;
  const int         timed_count = lib ? lib_count : all_count;
  for( int j = 0; j < timed_count; ++j ) {
    std::printf( " %10s", timed[j].name );
  }
  std::printf( "\n" );
  const std::size_t  all_sizes[] = { 8, 16, 32, 64, 128, 256, 512, 1024, 2048, 4096, 16384 };
  const std::size_t  lib_sizes[] = { 2, 4, 6, 8, 12, 16, 24, 32, 48, 64, 128, 1024, 16384 };
  const std::size_t *sizes       = lib ? lib_sizes : all_sizes;
  const int          size_count  = lib ? int( sizeof( lib_sizes ) / sizeof( lib_sizes[0] ) ) :
                                         int( sizeof( all_sizes ) / sizeof( all_sizes[0] ) );
  for( int q = 0; q < size_count; ++q ) {
    const std::size_t n     = sizes[q];
    const points      s     = { p, x, y, z, n };
    const int         calls = int( ( small ? 2000000 : 20000000 ) / ( n + 16 ) ) + 64;
    std::printf( "%6zu", n );
    for( int j = 0; j < timed_count; ++j ) {
      std::printf( " %10.1f", time_scan( timed[j].fn, s, ds, ndirs - 1, calls, passes ) );
    }
    std::printf( "\n" );
    std::fflush( stdout );
  }
  return 0;
}
