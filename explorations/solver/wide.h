#pragma once
#include "world.h"
// Doubles in lanes, for the solvers' SIMD (soft_wide.h, avbd_wide.h): f64x4, f64x8 at AVX-512, and
// vectors of them. The solvers are written once over the lane type. Below AVX f64x4 is two SSE
// registers, and four plain doubles at the scalar level.

namespace solver {
  // ---- Four lanes ----

#if defined( VECMATH_HAS_AVX )
  struct f64x4 {
    static constexpr uint32 width = 4;
    using mask                    = __m256d;
    __m256d v;

    f64x4() = default;
    f64x4( __m256d a ) : v( a ) {}
    f64x4( fp64 a ) : v( _mm256_set1_pd( a ) ) {}
  };

  STYX_FORCE_INLINE f64x4 operator+( f64x4 a, f64x4 b ) { return _mm256_add_pd( a.v, b.v ); }
  STYX_FORCE_INLINE f64x4 operator-( f64x4 a, f64x4 b ) { return _mm256_sub_pd( a.v, b.v ); }
  STYX_FORCE_INLINE f64x4 operator*( f64x4 a, f64x4 b ) { return _mm256_mul_pd( a.v, b.v ); }
  STYX_FORCE_INLINE f64x4 operator/( f64x4 a, f64x4 b ) { return _mm256_div_pd( a.v, b.v ); }
  STYX_FORCE_INLINE f64x4 lower( f64x4 a, f64x4 b ) { return _mm256_min_pd( a.v, b.v ); }
  STYX_FORCE_INLINE f64x4 higher( f64x4 a, f64x4 b ) { return _mm256_max_pd( a.v, b.v ); }
  STYX_FORCE_INLINE f64x4 root( f64x4 a ) { return _mm256_sqrt_pd( a.v ); }
  STYX_FORCE_INLINE f64x4 size_of( f64x4 a ) {
    return _mm256_andnot_pd( _mm256_set1_pd( -0.0 ), a.v );
  }
  // a b + c and c - a b, fused where the level has it
  STYX_FORCE_INLINE f64x4 mul_add( f64x4 a, f64x4 b, f64x4 c ) {
#if defined( VECMATH_HAS_FMA )
    return _mm256_fmadd_pd( a.v, b.v, c.v );
#else
    return a * b + c;
#endif
  }
  STYX_FORCE_INLINE f64x4 mul_take( f64x4 a, f64x4 b, f64x4 c ) {
#if defined( VECMATH_HAS_FMA )
    return _mm256_fnmadd_pd( a.v, b.v, c.v );
#else
    return c - a * b;
#endif
  }
  STYX_FORCE_INLINE __m256d above( f64x4 a, f64x4 b ) {
    return _mm256_cmp_pd( a.v, b.v, _CMP_GT_OQ );
  }
  STYX_FORCE_INLINE __m256d both( __m256d a, __m256d b ) { return _mm256_and_pd( a, b ); }
  STYX_FORCE_INLINE __m256d either( __m256d a, __m256d b ) { return _mm256_or_pd( a, b ); }
  // a and not b
  STYX_FORCE_INLINE __m256d only_not( __m256d a, __m256d b ) { return _mm256_andnot_pd( b, a ); }
  STYX_FORCE_INLINE uint32  bits_of( __m256d m ) { return uint32( _mm256_movemask_pd( m ) ); }
  STYX_FORCE_INLINE f64x4   pick( __m256d m, f64x4 a, f64x4 b ) {
    return _mm256_blendv_pd( b.v, a.v, m );
  }
  // a where the mask is set, else 0
  STYX_FORCE_INLINE f64x4 only( __m256d m, f64x4 a ) { return _mm256_and_pd( m, a.v ); }

  // Four doubles in a row, and the sum of the lanes.
  STYX_FORCE_INLINE f64x4 take_run( const fp64 *p ) { return _mm256_loadu_pd( p ); }
  STYX_FORCE_INLINE fp64  total_of( f64x4 a ) {
    const __m128d two =
      _mm_add_pd( _mm256_castpd256_pd128( a.v ), _mm256_extractf128_pd( a.v, 1 ) );
    return _mm_cvtsd_f64( _mm_add_sd( two, _mm_unpackhi_pd( two, two ) ) );
  }

  // The vectors at p[0..3], each as styx lays out a vec3 or a quat, turned into lanes.
  STYX_FORCE_INLINE void take4( const fp64 *const *p, f64x4 &x, f64x4 &y, f64x4 &z, f64x4 &w ) {
    const __m256d a = _mm256_loadu_pd( p[0] ), b = _mm256_loadu_pd( p[1] );
    const __m256d c = _mm256_loadu_pd( p[2] ), d = _mm256_loadu_pd( p[3] );
    const __m256d ab0 = _mm256_unpacklo_pd( a, b ), ab1 = _mm256_unpackhi_pd( a, b );
    const __m256d cd0 = _mm256_unpacklo_pd( c, d ), cd1 = _mm256_unpackhi_pd( c, d );
    x.v = _mm256_permute2f128_pd( ab0, cd0, 0x20 );
    y.v = _mm256_permute2f128_pd( ab1, cd1, 0x20 );
    z.v = _mm256_permute2f128_pd( ab0, cd0, 0x31 );
    w.v = _mm256_permute2f128_pd( ab1, cd1, 0x31 );
  }
  // And back.
  STYX_FORCE_INLINE void give4( fp64 *const *p, f64x4 x, f64x4 y, f64x4 z, f64x4 w ) {
    const __m256d xy0 = _mm256_unpacklo_pd( x.v, y.v ), xy1 = _mm256_unpackhi_pd( x.v, y.v );
    const __m256d zw0 = _mm256_unpacklo_pd( z.v, w.v ), zw1 = _mm256_unpackhi_pd( z.v, w.v );
    _mm256_storeu_pd( p[0], _mm256_permute2f128_pd( xy0, zw0, 0x20 ) );
    _mm256_storeu_pd( p[1], _mm256_permute2f128_pd( xy1, zw1, 0x20 ) );
    _mm256_storeu_pd( p[2], _mm256_permute2f128_pd( xy0, zw0, 0x31 ) );
    _mm256_storeu_pd( p[3], _mm256_permute2f128_pd( xy1, zw1, 0x31 ) );
  }
#elif defined( VECMATH_HAS_SSE2 )
  // Two registers of two.
  struct f64x4 {
    static constexpr uint32 width = 4;
    struct mask {
      __m128d low, high;
    };
    __m128d low, high;

    f64x4() = default;
    f64x4( __m128d l, __m128d h ) : low( l ), high( h ) {}
    f64x4( fp64 a ) : low( _mm_set1_pd( a ) ), high( _mm_set1_pd( a ) ) {}
  };

  STYX_FORCE_INLINE f64x4 operator+( const f64x4 &a, const f64x4 &b ) {
    return f64x4( _mm_add_pd( a.low, b.low ), _mm_add_pd( a.high, b.high ) );
  }
  STYX_FORCE_INLINE f64x4 operator-( const f64x4 &a, const f64x4 &b ) {
    return f64x4( _mm_sub_pd( a.low, b.low ), _mm_sub_pd( a.high, b.high ) );
  }
  STYX_FORCE_INLINE f64x4 operator*( const f64x4 &a, const f64x4 &b ) {
    return f64x4( _mm_mul_pd( a.low, b.low ), _mm_mul_pd( a.high, b.high ) );
  }
  STYX_FORCE_INLINE f64x4 operator/( const f64x4 &a, const f64x4 &b ) {
    return f64x4( _mm_div_pd( a.low, b.low ), _mm_div_pd( a.high, b.high ) );
  }
  STYX_FORCE_INLINE f64x4 lower( const f64x4 &a, const f64x4 &b ) {
    return f64x4( _mm_min_pd( a.low, b.low ), _mm_min_pd( a.high, b.high ) );
  }
  STYX_FORCE_INLINE f64x4 higher( const f64x4 &a, const f64x4 &b ) {
    return f64x4( _mm_max_pd( a.low, b.low ), _mm_max_pd( a.high, b.high ) );
  }
  STYX_FORCE_INLINE f64x4 root( const f64x4 &a ) {
    return f64x4( _mm_sqrt_pd( a.low ), _mm_sqrt_pd( a.high ) );
  }
  STYX_FORCE_INLINE f64x4 size_of( const f64x4 &a ) {
    const __m128d sign = _mm_set1_pd( -0.0 );
    return f64x4( _mm_andnot_pd( sign, a.low ), _mm_andnot_pd( sign, a.high ) );
  }
  STYX_FORCE_INLINE f64x4 mul_add( const f64x4 &a, const f64x4 &b, const f64x4 &c ) {
    return a * b + c;
  }
  STYX_FORCE_INLINE f64x4 mul_take( const f64x4 &a, const f64x4 &b, const f64x4 &c ) {
    return c - a * b;
  }
  STYX_FORCE_INLINE f64x4::mask above( const f64x4 &a, const f64x4 &b ) {
    return f64x4::mask{ _mm_cmpgt_pd( a.low, b.low ), _mm_cmpgt_pd( a.high, b.high ) };
  }
  STYX_FORCE_INLINE f64x4::mask both( const f64x4::mask &a, const f64x4::mask &b ) {
    return f64x4::mask{ _mm_and_pd( a.low, b.low ), _mm_and_pd( a.high, b.high ) };
  }
  STYX_FORCE_INLINE f64x4::mask either( const f64x4::mask &a, const f64x4::mask &b ) {
    return f64x4::mask{ _mm_or_pd( a.low, b.low ), _mm_or_pd( a.high, b.high ) };
  }
  STYX_FORCE_INLINE f64x4::mask only_not( const f64x4::mask &a, const f64x4::mask &b ) {
    return f64x4::mask{ _mm_andnot_pd( b.low, a.low ), _mm_andnot_pd( b.high, a.high ) };
  }
  STYX_FORCE_INLINE uint32 bits_of( const f64x4::mask &m ) {
    return uint32( _mm_movemask_pd( m.low ) | _mm_movemask_pd( m.high ) << 2 );
  }
  STYX_FORCE_INLINE __m128d pick( __m128d m, __m128d a, __m128d b ) {
    return _mm_or_pd( _mm_and_pd( m, a ), _mm_andnot_pd( m, b ) );
  }
  STYX_FORCE_INLINE f64x4 pick( const f64x4::mask &m, const f64x4 &a, const f64x4 &b ) {
    return f64x4( pick( m.low, a.low, b.low ), pick( m.high, a.high, b.high ) );
  }
  STYX_FORCE_INLINE f64x4 only( const f64x4::mask &m, const f64x4 &a ) {
    return f64x4( _mm_and_pd( m.low, a.low ), _mm_and_pd( m.high, a.high ) );
  }
  STYX_FORCE_INLINE f64x4 take_run( const fp64 *p ) {
    return f64x4( _mm_loadu_pd( p ), _mm_loadu_pd( p + 2 ) );
  }
  STYX_FORCE_INLINE fp64 total_of( const f64x4 &a ) {
    const __m128d two = _mm_add_pd( a.low, a.high );
    return _mm_cvtsd_f64( _mm_add_sd( two, _mm_unpackhi_pd( two, two ) ) );
  }
  STYX_FORCE_INLINE void take4( const fp64 *const *p, f64x4 &x, f64x4 &y, f64x4 &z, f64x4 &w ) {
    const __m128d a0 = _mm_loadu_pd( p[0] ), a1 = _mm_loadu_pd( p[0] + 2 );
    const __m128d b0 = _mm_loadu_pd( p[1] ), b1 = _mm_loadu_pd( p[1] + 2 );
    const __m128d c0 = _mm_loadu_pd( p[2] ), c1 = _mm_loadu_pd( p[2] + 2 );
    const __m128d d0 = _mm_loadu_pd( p[3] ), d1 = _mm_loadu_pd( p[3] + 2 );
    x = f64x4( _mm_unpacklo_pd( a0, b0 ), _mm_unpacklo_pd( c0, d0 ) );
    y = f64x4( _mm_unpackhi_pd( a0, b0 ), _mm_unpackhi_pd( c0, d0 ) );
    z = f64x4( _mm_unpacklo_pd( a1, b1 ), _mm_unpacklo_pd( c1, d1 ) );
    w = f64x4( _mm_unpackhi_pd( a1, b1 ), _mm_unpackhi_pd( c1, d1 ) );
  }
  STYX_FORCE_INLINE void give4(
    fp64 *const *p, const f64x4 &x, const f64x4 &y, const f64x4 &z, const f64x4 &w
  ) {
    _mm_storeu_pd( p[0], _mm_unpacklo_pd( x.low, y.low ) );
    _mm_storeu_pd( p[0] + 2, _mm_unpacklo_pd( z.low, w.low ) );
    _mm_storeu_pd( p[1], _mm_unpackhi_pd( x.low, y.low ) );
    _mm_storeu_pd( p[1] + 2, _mm_unpackhi_pd( z.low, w.low ) );
    _mm_storeu_pd( p[2], _mm_unpacklo_pd( x.high, y.high ) );
    _mm_storeu_pd( p[2] + 2, _mm_unpacklo_pd( z.high, w.high ) );
    _mm_storeu_pd( p[3], _mm_unpackhi_pd( x.high, y.high ) );
    _mm_storeu_pd( p[3] + 2, _mm_unpackhi_pd( z.high, w.high ) );
  }
#else
  struct f64x4 {
    static constexpr uint32 width = 4;
    struct mask {
      bool m[4];
    };
    fp64 v[4];

    f64x4() = default;
    f64x4( fp64 a ) {
      for( int i = 0; i < 4; ++i ) {
        v[i] = a;
      }
    }
  };

  inline f64x4 operator+( const f64x4 &a, const f64x4 &b ) {
    f64x4 r;
    for( int i = 0; i < 4; ++i ) {
      r.v[i] = a.v[i] + b.v[i];
    }
    return r;
  }
  inline f64x4 operator-( const f64x4 &a, const f64x4 &b ) {
    f64x4 r;
    for( int i = 0; i < 4; ++i ) {
      r.v[i] = a.v[i] - b.v[i];
    }
    return r;
  }
  inline f64x4 operator*( const f64x4 &a, const f64x4 &b ) {
    f64x4 r;
    for( int i = 0; i < 4; ++i ) {
      r.v[i] = a.v[i] * b.v[i];
    }
    return r;
  }
  inline f64x4 operator/( const f64x4 &a, const f64x4 &b ) {
    f64x4 r;
    for( int i = 0; i < 4; ++i ) {
      r.v[i] = a.v[i] / b.v[i];
    }
    return r;
  }
  inline f64x4 lower( const f64x4 &a, const f64x4 &b ) {
    f64x4 r;
    for( int i = 0; i < 4; ++i ) {
      r.v[i] = a.v[i] < b.v[i] ? a.v[i] : b.v[i];
    }
    return r;
  }
  inline f64x4 higher( const f64x4 &a, const f64x4 &b ) {
    f64x4 r;
    for( int i = 0; i < 4; ++i ) {
      r.v[i] = a.v[i] > b.v[i] ? a.v[i] : b.v[i];
    }
    return r;
  }
  inline f64x4 root( const f64x4 &a ) {
    f64x4 r;
    for( int i = 0; i < 4; ++i ) {
      r.v[i] = std::sqrt( a.v[i] );
    }
    return r;
  }
  inline f64x4 size_of( const f64x4 &a ) {
    f64x4 r;
    for( int i = 0; i < 4; ++i ) {
      r.v[i] = std::fabs( a.v[i] );
    }
    return r;
  }
  inline f64x4 mul_add( const f64x4 &a, const f64x4 &b, const f64x4 &c ) { return a * b + c; }
  inline f64x4 mul_take( const f64x4 &a, const f64x4 &b, const f64x4 &c ) { return c - a * b; }
  inline f64x4 pick( const f64x4::mask &m, const f64x4 &a, const f64x4 &b ) {
    f64x4 r;
    for( int i = 0; i < 4; ++i ) {
      r.v[i] = m.m[i] ? a.v[i] : b.v[i];
    }
    return r;
  }
  inline f64x4 only( const f64x4::mask &m, const f64x4 &a ) {
    f64x4 r;
    for( int i = 0; i < 4; ++i ) {
      r.v[i] = m.m[i] ? a.v[i] : 0;
    }
    return r;
  }
  inline f64x4::mask above( const f64x4 &a, const f64x4 &b ) {
    f64x4::mask r;
    for( int i = 0; i < 4; ++i ) {
      r.m[i] = a.v[i] > b.v[i];
    }
    return r;
  }
  inline f64x4::mask both( const f64x4::mask &a, const f64x4::mask &b ) {
    return f64x4::mask{
      { a.m[0] && b.m[0], a.m[1] && b.m[1], a.m[2] && b.m[2], a.m[3] && b.m[3] }
    };
  }
  inline f64x4::mask either( const f64x4::mask &a, const f64x4::mask &b ) {
    return f64x4::mask{
      { a.m[0] || b.m[0], a.m[1] || b.m[1], a.m[2] || b.m[2], a.m[3] || b.m[3] }
    };
  }
  inline f64x4::mask only_not( const f64x4::mask &a, const f64x4::mask &b ) {
    return f64x4::mask{
      { a.m[0] && !b.m[0], a.m[1] && !b.m[1], a.m[2] && !b.m[2], a.m[3] && !b.m[3] }
    };
  }
  inline uint32 bits_of( const f64x4::mask &a ) {
    return ( a.m[0] ? 1u : 0u ) | ( a.m[1] ? 2u : 0u ) | ( a.m[2] ? 4u : 0u ) |
           ( a.m[3] ? 8u : 0u );
  }
  inline f64x4 take_run( const fp64 *p ) {
    f64x4 r;
    for( int i = 0; i < 4; ++i ) {
      r.v[i] = p[i];
    }
    return r;
  }
  inline fp64 total_of( const f64x4 &a ) { return ( a.v[0] + a.v[2] ) + ( a.v[1] + a.v[3] ); }
  inline void take4( const fp64 *const *p, f64x4 &x, f64x4 &y, f64x4 &z, f64x4 &w ) {
    for( int i = 0; i < 4; ++i ) {
      x.v[i] = p[i][0];
      y.v[i] = p[i][1];
      z.v[i] = p[i][2];
      w.v[i] = p[i][3];
    }
  }
  inline void give4(
    fp64 *const *p, const f64x4 &x, const f64x4 &y, const f64x4 &z, const f64x4 &w
  ) {
    for( int i = 0; i < 4; ++i ) {
      p[i][0] = x.v[i];
      p[i][1] = y.v[i];
      p[i][2] = z.v[i];
      p[i][3] = w.v[i];
    }
  }
#endif

  // ---- Eight lanes ----

#if defined( VECMATH_HAS_AVX512 )
  struct f64x8 {
    static constexpr uint32 width = 8;
    using mask                    = __mmask8;
    __m512d v;

    f64x8() = default;
    f64x8( __m512d a ) : v( a ) {}
    f64x8( fp64 a ) : v( _mm512_set1_pd( a ) ) {}
  };

  STYX_FORCE_INLINE f64x8 operator+( f64x8 a, f64x8 b ) { return _mm512_add_pd( a.v, b.v ); }
  STYX_FORCE_INLINE f64x8 operator-( f64x8 a, f64x8 b ) { return _mm512_sub_pd( a.v, b.v ); }
  STYX_FORCE_INLINE f64x8 operator*( f64x8 a, f64x8 b ) { return _mm512_mul_pd( a.v, b.v ); }
  STYX_FORCE_INLINE f64x8 operator/( f64x8 a, f64x8 b ) { return _mm512_div_pd( a.v, b.v ); }
  STYX_FORCE_INLINE f64x8 lower( f64x8 a, f64x8 b ) { return _mm512_min_pd( a.v, b.v ); }
  STYX_FORCE_INLINE f64x8 higher( f64x8 a, f64x8 b ) { return _mm512_max_pd( a.v, b.v ); }
  STYX_FORCE_INLINE f64x8 root( f64x8 a ) { return _mm512_sqrt_pd( a.v ); }
  STYX_FORCE_INLINE f64x8 size_of( f64x8 a ) { return _mm512_abs_pd( a.v ); }
  STYX_FORCE_INLINE f64x8 mul_add( f64x8 a, f64x8 b, f64x8 c ) {
    return _mm512_fmadd_pd( a.v, b.v, c.v );
  }
  STYX_FORCE_INLINE f64x8 mul_take( f64x8 a, f64x8 b, f64x8 c ) {
    return _mm512_fnmadd_pd( a.v, b.v, c.v );
  }
  STYX_FORCE_INLINE __mmask8 above( f64x8 a, f64x8 b ) {
    return _mm512_cmp_pd_mask( a.v, b.v, _CMP_GT_OQ );
  }
  STYX_FORCE_INLINE __mmask8 both( __mmask8 a, __mmask8 b ) { return __mmask8( a & b ); }
  STYX_FORCE_INLINE __mmask8 either( __mmask8 a, __mmask8 b ) { return __mmask8( a | b ); }
  STYX_FORCE_INLINE __mmask8 only_not( __mmask8 a, __mmask8 b ) { return __mmask8( a & ~b ); }
  STYX_FORCE_INLINE uint32   bits_of( __mmask8 m ) { return m; }
  STYX_FORCE_INLINE f64x8    pick( __mmask8 m, f64x8 a, f64x8 b ) {
    return _mm512_mask_blend_pd( m, b.v, a.v );
  }
  STYX_FORCE_INLINE f64x8 only( __mmask8 m, f64x8 a ) { return _mm512_maskz_mov_pd( m, a.v ); }

  // Two vectors in one register: p[i], then p[i + 4].
  STYX_FORCE_INLINE __m512d two_of( const fp64 *const *p, int i ) {
    return _mm512_insertf64x4(
      _mm512_castpd256_pd512( _mm256_loadu_pd( p[i] ) ), _mm256_loadu_pd( p[i + 4] ), 1
    );
  }
  // The rows ( a b ) and ( c d ) of a 4 x 4 transpose in both halves at once.
  STYX_FORCE_INLINE __m512d join_low( __m512d a, __m512d b ) {
    return _mm512_permutex2var_pd( a, _mm512_setr_epi64( 0, 1, 8, 9, 4, 5, 12, 13 ), b );
  }
  STYX_FORCE_INLINE __m512d join_high( __m512d a, __m512d b ) {
    return _mm512_permutex2var_pd( a, _mm512_setr_epi64( 2, 3, 10, 11, 6, 7, 14, 15 ), b );
  }
  STYX_FORCE_INLINE void take4( const fp64 *const *p, f64x8 &x, f64x8 &y, f64x8 &z, f64x8 &w ) {
    const __m512d a = two_of( p, 0 ), b = two_of( p, 1 ), c = two_of( p, 2 ), d = two_of( p, 3 );
    const __m512d ab0 = _mm512_unpacklo_pd( a, b ), ab1 = _mm512_unpackhi_pd( a, b );
    const __m512d cd0 = _mm512_unpacklo_pd( c, d ), cd1 = _mm512_unpackhi_pd( c, d );
    x.v = join_low( ab0, cd0 );
    y.v = join_low( ab1, cd1 );
    z.v = join_high( ab0, cd0 );
    w.v = join_high( ab1, cd1 );
  }
  STYX_FORCE_INLINE void give4( fp64 *const *p, f64x8 x, f64x8 y, f64x8 z, f64x8 w ) {
    const __m512d xy0 = _mm512_unpacklo_pd( x.v, y.v ), xy1 = _mm512_unpackhi_pd( x.v, y.v );
    const __m512d zw0 = _mm512_unpacklo_pd( z.v, w.v ), zw1 = _mm512_unpackhi_pd( z.v, w.v );
    const __m512d out[4] =
      { join_low( xy0, zw0 ), join_low( xy1, zw1 ), join_high( xy0, zw0 ), join_high( xy1, zw1 ) };
    for( int i = 0; i < 4; ++i ) {
      _mm256_storeu_pd( p[i], _mm512_castpd512_pd256( out[i] ) );
      _mm256_storeu_pd( p[i + 4], _mm512_extractf64x4_pd( out[i], 1 ) );
    }
  }
  constexpr uint32 most_lanes = 8;
#else
  constexpr uint32 most_lanes = 4;
#endif

  // One lane read or written: for building the lanes and storing them back, not in the loops.
  template <class F> inline fp64 lane( const F &a, uint32 i ) {
    return reinterpret_cast<const fp64 *>( &a )[i];
  }
  template <class F> inline void set_lane( F &a, uint32 i, fp64 x ) {
    reinterpret_cast<fp64 *>( &a )[i] = x;
  }

  // ---- Vectors in lanes ----

  template <class F> struct vec3x {
    F x, y, z;
  };

  template <class F> STYX_FORCE_INLINE vec3x<F> operator+( const vec3x<F> &a, const vec3x<F> &b ) {
    return vec3x<F>{ a.x + b.x, a.y + b.y, a.z + b.z };
  }
  template <class F> STYX_FORCE_INLINE vec3x<F> operator-( const vec3x<F> &a, const vec3x<F> &b ) {
    return vec3x<F>{ a.x - b.x, a.y - b.y, a.z - b.z };
  }
  template <class F> STYX_FORCE_INLINE vec3x<F> operator*( const vec3x<F> &a, const F &s ) {
    return vec3x<F>{ a.x * s, a.y * s, a.z * s };
  }
  template <class F> STYX_FORCE_INLINE F dot( const vec3x<F> &a, const vec3x<F> &b ) {
    return mul_add( a.x, b.x, mul_add( a.y, b.y, a.z * b.z ) );
  }
  template <class F> STYX_FORCE_INLINE vec3x<F> cross( const vec3x<F> &a, const vec3x<F> &b ) {
    return vec3x<F>{
      mul_take( a.z, b.y, a.y * b.z ), mul_take( a.x, b.z, a.z * b.x ),
      mul_take( a.y, b.x, a.x * b.y )
    };
  }
  // c + a s and c - a s
  template <class F>
  STYX_FORCE_INLINE vec3x<F> mul_add( const vec3x<F> &a, const F &s, const vec3x<F> &c ) {
    return vec3x<F>{ mul_add( a.x, s, c.x ), mul_add( a.y, s, c.y ), mul_add( a.z, s, c.z ) };
  }
  template <class F>
  STYX_FORCE_INLINE vec3x<F> mul_take( const vec3x<F> &a, const F &s, const vec3x<F> &c ) {
    return vec3x<F>{ mul_take( a.x, s, c.x ), mul_take( a.y, s, c.y ), mul_take( a.z, s, c.z ) };
  }

  template <class F> STYX_FORCE_INLINE vec3x<F> take_vec3( const vec3 *const *p ) {
    const fp64 *at[F::width];
    for( uint32 i = 0; i < F::width; ++i ) {
      at[i] = reinterpret_cast<const fp64 *>( p[i] );
    }
    vec3x<F> r;
    F        w;
    take4( at, r.x, r.y, r.z, w );
    return r;
  }
  template <class F> STYX_FORCE_INLINE void give_vec3( vec3 *const *p, const vec3x<F> &a ) {
    fp64 *at[F::width];
    for( uint32 i = 0; i < F::width; ++i ) {
      at[i] = reinterpret_cast<fp64 *>( p[i] );
    }
    give4( at, a.x, a.y, a.z, F( 0.0 ) );
  }

  template <class F> struct quatx {
    F x, y, z, w;
  };

  template <class F> STYX_FORCE_INLINE quatx<F> take_quat( const quat *const *p ) {
    const fp64 *at[F::width];
    for( uint32 i = 0; i < F::width; ++i ) {
      at[i] = reinterpret_cast<const fp64 *>( p[i] );
    }
    quatx<F> r;
    take4( at, r.x, r.y, r.z, r.w );
    return r;
  }

  // v turned back by the unit quaternion q.
  template <class F>
  STYX_FORCE_INLINE vec3x<F> rotate_back( const vec3x<F> &v, const quatx<F> &q ) {
    // v + 2 w ( v x u ) + 2 u x ( u x v ), with t = 2 ( v x u )
    const vec3x<F> u = { q.x, q.y, q.z };
    const vec3x<F> c = cross( v, u );
    const vec3x<F> t = c + c;
    return mul_add( t, q.w, v ) + cross( t, u );
  }

  // A symmetric 3 x 3 matrix in lanes.
  template <class F> struct sym3x {
    F xx, xy, xz, yy, yz, zz;
  };

  template <class F> STYX_FORCE_INLINE vec3x<F> mul( const sym3x<F> &m, const vec3x<F> &v ) {
    return vec3x<F>{
      mul_add( m.xx, v.x, mul_add( m.xy, v.y, m.xz * v.z ) ),
      mul_add( m.xy, v.x, mul_add( m.yy, v.y, m.yz * v.z ) ),
      mul_add( m.xz, v.x, mul_add( m.yz, v.y, m.zz * v.z ) )
    };
  }
} // namespace solver
