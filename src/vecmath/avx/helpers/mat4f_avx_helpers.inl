#pragma once

// The helpers of avx/mat4f_avx.inl: a mat4f in the widest registers the level has (two ymm below
// v4, one zmm at v4) and the operations on it, so the mat4f operations are written once for every
// level. All the level branches are here.
namespace styx {

  namespace detail {
#if defined( VECMATH_HAS_AVX512 )
    struct mat4f_regs {
      __m512 z; // [ r0 | r1 | r2 | r3 ]
    };
#else
    struct mat4f_regs {
      __m256 lo; // [ r0 | r1 ]
      __m256 hi; // [ r2 | r3 ]
    };
#endif

    // Loads m whole.
    inline mat4f_regs m4_load( const mat4f &m ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_loadu_ps( m._r[0].a );
#else
      r.lo = _mm256_loadu_ps( m._r[0].a );
      r.hi = _mm256_loadu_ps( m._r[2].a );
#endif
      return r;
    }

    // Stores r into m whole.
    inline void m4_store( mat4f &m, const mat4f_regs &r ) {
#if defined( VECMATH_HAS_AVX512 )
      _mm512_storeu_ps( m._r[0].a, r.z );
#else
      _mm256_storeu_ps( m._r[0].a, r.lo );
      _mm256_storeu_ps( m._r[2].a, r.hi );
#endif
    }

    // A new matrix stored from r.
    inline mat4f m4_result( const mat4f_regs &r ) {
      mat4f m;
      m4_store( m, r );
      return m;
    }

    // s in every element.
    inline mat4f_regs m4_set1( fp32 s ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_set1_ps( s );
#else
      r.lo = _mm256_set1_ps( s );
      r.hi = r.lo;
#endif
      return r;
    }

    // The four rows put together.
    inline mat4f_regs m4_from_rows( __m128 r0, __m128 r1, __m128 r2, __m128 r3 ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      __m256 lo = _mm256_insertf128_ps( _mm256_castps128_ps256( r0 ), r1, 1 );
      __m256 hi = _mm256_insertf128_ps( _mm256_castps128_ps256( r2 ), r3, 1 );
      r.z       = _mm512_insertf32x8( _mm512_castps256_ps512( lo ), hi, 1 );
#else
      r.lo = _mm256_insertf128_ps( _mm256_castps128_ps256( r0 ), r1, 1 );
      r.hi = _mm256_insertf128_ps( _mm256_castps128_ps256( r2 ), r3, 1 );
#endif
      return r;
    }

    // Row K.
    template <int K> inline __m128 m4_row( const mat4f_regs &m ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm512_extractf32x4_ps( m.z, K );
#else
      const __m256 &half = K < 2 ? m.lo : m.hi;
      return K % 2 ? _mm256_extractf128_ps( half, 1 ) : _mm256_castps256_ps128( half );
#endif
    }

    // Row K in every row: [ mK | mK | mK | mK ].
    template <int K> inline mat4f_regs m4_row_everywhere( const mat4f_regs &m ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_shuffle_f32x4( m.z, m.z, K * 0x55 );
#else
      const __m256 &half = K < 2 ? m.lo : m.hi;
      r.lo               = _mm256_permute2f128_ps( half, half, ( K % 2 ) * 0x11 );
      r.hi               = r.lo;
#endif
      return r;
    }

    // Element K of each row in all of that row: row i becomes [ miK miK miK miK ].
    template <int K> inline mat4f_regs m4_splat( const mat4f_regs &m ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_permute_ps( m.z, K * 0x55 );
#else
      r.lo = _mm256_permute_ps( m.lo, K * 0x55 );
      r.hi = _mm256_permute_ps( m.hi, K * 0x55 );
#endif
      return r;
    }

    // v in every row: [ v | v | v | v ].
    inline mat4f_regs m4_vec_everywhere( __m128 v ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_broadcast_f32x4( v );
#else
      r.lo = _mm256_insertf128_ps( _mm256_castps128_ps256( v ), v, 1 );
      r.hi = r.lo;
#endif
      return r;
    }

    // Element i of v in all of row i: [ v0 v0 v0 v0 | v1 v1 v1 v1 | v2 .. | v3 .. ].
    inline mat4f_regs m4_vec_spread( __m128 v ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      __m512i index = _mm512_setr_epi32( 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2, 2, 3, 3, 3, 3 );
      r.z           = _mm512_permutexvar_ps( index, _mm512_castps128_ps512( v ) );
#else
      __m256 vv = _mm256_insertf128_ps( _mm256_castps128_ps256( v ), v, 1 ); // [ v | v ]
      r.lo      = _mm256_permutevar_ps( vv, _mm256_setr_epi32( 0, 0, 0, 0, 1, 1, 1, 1 ) );
      r.hi      = _mm256_permutevar_ps( vv, _mm256_setr_epi32( 2, 2, 2, 2, 3, 3, 3, 3 ) );
#endif
      return r;
    }

    // Element-wise a + b, a - b and a * b.
    inline mat4f_regs m4_add( const mat4f_regs &a, const mat4f_regs &b ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_add_ps( a.z, b.z );
#else
      r.lo = _mm256_add_ps( a.lo, b.lo );
      r.hi = _mm256_add_ps( a.hi, b.hi );
#endif
      return r;
    }

    inline mat4f_regs m4_sub( const mat4f_regs &a, const mat4f_regs &b ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_sub_ps( a.z, b.z );
#else
      r.lo = _mm256_sub_ps( a.lo, b.lo );
      r.hi = _mm256_sub_ps( a.hi, b.hi );
#endif
      return r;
    }

    inline mat4f_regs m4_mul( const mat4f_regs &a, const mat4f_regs &b ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_mul_ps( a.z, b.z );
#else
      r.lo = _mm256_mul_ps( a.lo, b.lo );
      r.hi = _mm256_mul_ps( a.hi, b.hi );
#endif
      return r;
    }

    // a * b + c, fused with FMA (one rounding), else a product and a sum (two).
    inline mat4f_regs m4_mul_add( const mat4f_regs &a, const mat4f_regs &b, const mat4f_regs &c ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z = _mm512_fmadd_ps( a.z, b.z, c.z );
#elif defined( VECMATH_HAS_FMA )
      r.lo = _mm256_fmadd_ps( a.lo, b.lo, c.lo );
      r.hi = _mm256_fmadd_ps( a.hi, b.hi, c.hi );
#else
      r.lo = _mm256_add_ps( _mm256_mul_ps( a.lo, b.lo ), c.lo );
      r.hi = _mm256_add_ps( _mm256_mul_ps( a.hi, b.hi ), c.hi );
#endif
      return r;
    }

    // The transpose: row i becomes column i.
    inline mat4f_regs m4_transpose( const mat4f_regs &m ) {
      mat4f_regs r;
#if defined( VECMATH_HAS_AVX512 )
      __m512i index = _mm512_setr_epi32( 0, 4, 8, 12, 1, 5, 9, 13, 2, 6, 10, 14, 3, 7, 11, 15 );
      r.z           = _mm512_permutexvar_ps( index, m.z );
#else
      // m =
      // A B C D
      // E F G H
      // I J K L
      // M N O P
      __m256 r02 = _mm256_permute2f128_ps( m.lo, m.hi, 0x20 );           // A B C D | I J K L
      __m256 r13 = _mm256_permute2f128_ps( m.lo, m.hi, 0x31 );           // E F G H | M N O P
      __m256 t0  = _mm256_unpacklo_ps( r02, r13 );                       // A E B F | I M J N
      __m256 t1  = _mm256_unpackhi_ps( r02, r13 );                       // C G D H | K O L P
      __m256 p   = _mm256_permute2f128_ps( t0, t1, 0x20 );               // A E B F | C G D H
      __m256 q   = _mm256_permute2f128_ps( t0, t1, 0x31 );               // I M J N | K O L P
      __m256 c02 = _mm256_shuffle_ps( p, q, _MM_SHUFFLE( 1, 0, 1, 0 ) ); // A E I M | C G K O
      __m256 c13 = _mm256_shuffle_ps( p, q, _MM_SHUFFLE( 3, 2, 3, 2 ) ); // B F J N | D H L P
      r.lo       = _mm256_permute2f128_ps( c02, c13, 0x20 );             // A E I M | B F J N
      r.hi       = _mm256_permute2f128_ps( c02, c13, 0x31 );             // C G K O | D H L P
#endif
      return r;
    }

    // The sum of each row, ( ( mi0 + mi1 ) + mi2 ) + mi3, as [ row 0 row 1 row 2 row 3 ].
    inline __m128 m4_row_sums( const mat4f_regs &m ) {
#if defined( VECMATH_HAS_AVX512 )
      mat4f_regs t = m4_transpose( m ); // column k of m in row k
      __m128     x = _mm512_castps512_ps128( t.z );
      __m128     s = _mm_add_ps( x, _mm512_extractf32x4_ps( t.z, 1 ) );
      s            = _mm_add_ps( s, _mm512_extractf32x4_ps( t.z, 2 ) );
      return _mm_add_ps( s, _mm512_extractf32x4_ps( t.z, 3 ) );
#else
      // Lanes below: m is [ m0 | m1 ], [ m2 | m3 ], mi = [ mix miy miz miw ].
      __m256 t0 = _mm256_unpacklo_ps( m.lo, m.hi ); // m0x m2x m0y m2y | m1x m3x m1y m3y
      __m256 t1 = _mm256_unpackhi_ps( m.lo, m.hi ); // m0z m2z m0w m2w | m1z m3z m1w m3w
      __m128 u0 = _mm256_castps256_ps128( t0 );     // m0x m2x m0y m2y
      __m128 u1 = _mm256_extractf128_ps( t0, 1 );   // m1x m3x m1y m3y
      __m128 v0 = _mm256_castps256_ps128( t1 );     // m0z m2z m0w m2w
      __m128 v1 = _mm256_extractf128_ps( t1, 1 );   // m1z m3z m1w m3w
      __m128 x  = _mm_unpacklo_ps( u0, u1 );        // m0x m1x m2x m3x
      __m128 y  = _mm_unpackhi_ps( u0, u1 );        // m0y m1y m2y m3y
      __m128 z  = _mm_unpacklo_ps( v0, v1 );        // m0z m1z m2z m3z
      __m128 w  = _mm_unpackhi_ps( v0, v1 );        // m0w m1w m2w m3w
      return _mm_add_ps( _mm_add_ps( _mm_add_ps( x, y ), z ), w );
#endif
    }

    // Whether every element of a equals the one in b (false where either is NaN).
    inline bool m4_all_equal( const mat4f_regs &a, const mat4f_regs &b ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm512_cmp_ps_mask( a.z, b.z, _CMP_EQ_OQ ) == 0xffff;
#else
      __m256 eq = _mm256_and_ps(
        _mm256_cmp_ps( a.lo, b.lo, _CMP_EQ_OQ ), _mm256_cmp_ps( a.hi, b.hi, _CMP_EQ_OQ )
      );
      return _mm256_movemask_ps( eq ) == 0xff;
#endif
    }

    // Whether any element of a differs from the one in b (true where either is NaN).
    inline bool m4_any_not_equal( const mat4f_regs &a, const mat4f_regs &b ) {
#if defined( VECMATH_HAS_AVX512 )
      return _mm512_cmp_ps_mask( a.z, b.z, _CMP_NEQ_UQ ) != 0;
#else
      __m256 ne = _mm256_or_ps(
        _mm256_cmp_ps( a.lo, b.lo, _CMP_NEQ_UQ ), _mm256_cmp_ps( a.hi, b.hi, _CMP_NEQ_UQ )
      );
      return _mm256_movemask_ps( ne ) != 0;
#endif
    }

    // a * b + c and a * b - c on four floats: fused with FMA (one rounding), else a product and a
    // sum (two), as fmadd and fmsub.
    inline __m128 mul_add_ps( __m128 a, __m128 b, __m128 c ) {
#if defined( VECMATH_HAS_FMA )
      return _mm_fmadd_ps( a, b, c );
#else
      return _mm_add_ps( _mm_mul_ps( a, b ), c );
#endif
    }

    inline __m128 mul_sub_ps( __m128 a, __m128 b, __m128 c ) {
#if defined( VECMATH_HAS_FMA )
      return _mm_fmsub_ps( a, b, c );
#else
      return _mm_sub_ps( _mm_mul_ps( a, b ), c );
#endif
    }

    // 2x2 row-major matrices [ a0 a1 a2 a3 ] = [ a0 a1 ; a2 a3 ], one per register, for inverse.
    // adjugate( a ) = [ a3 -a1 ; -a2 a0 ]. With FMA each lane fuses its first product.
    // a * b = [ a0b0+a1b2  a1b3+a0b1  a2b0+a3b2  a3b3+a2b1 ]
    inline __m128 mat2_mul( __m128 a, __m128 b ) {
      __m128 b0303 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 3, 0, 3, 0 ) ); // [ b0 b3 b0 b3 ]
      __m128 a1032 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ a1 a0 a3 a2 ]
      __m128 b2121 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return mul_add_ps( a, b0303, _mm_mul_ps( a1032, b2121 ) );
    }

    // adjugate( a ) * b = [ a3b0-a1b2  a3b1-a1b3  a0b2-a2b0  a0b3-a2b1 ]
    inline __m128 mat2_adj_mul( __m128 a, __m128 b ) {
      __m128 a3300 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 0, 0, 3, 3 ) ); // [ a3 a3 a0 a0 ]
      __m128 a1122 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 2, 1, 1 ) ); // [ a1 a1 a2 a2 ]
      __m128 b2301 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // [ b2 b3 b0 b1 ]
      return mul_sub_ps( a3300, b, _mm_mul_ps( a1122, b2301 ) );
    }

    // a * adjugate( b ) = [ a0b3-a1b2  a1b0-a0b1  a2b3-a3b2  a3b0-a2b1 ]
    inline __m128 mat2_mul_adj( __m128 a, __m128 b ) {
      __m128 b3030 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 0, 3, 0, 3 ) ); // [ b3 b0 b3 b0 ]
      __m128 a1032 = _mm_shuffle_ps( a, a, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // [ a1 a0 a3 a2 ]
      __m128 b2121 = _mm_shuffle_ps( b, b, _MM_SHUFFLE( 1, 2, 1, 2 ) ); // [ b2 b1 b2 b1 ]
      return mul_sub_ps( a, b3030, _mm_mul_ps( a1032, b2121 ) );
    }
  } // namespace detail

} // namespace styx
