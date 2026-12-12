#pragma once

// The helpers of avx/mat4_avx.inl: a mat4 (double) in the registers the level reads and writes it
// with (four ymm below v4, two zmm at v4) and the operations on it, so the mat4 operations are
// written once for every level. All the level branches are here. Namespace styx::avx, not part of
// the API: every avx level has them (the bodies differ by level).
//
// At v4 a matrix is written whole by two 64-byte stores, so a later 64-byte load of it takes the
// data straight from the store; one written by four 32-byte stores would make that load wait
// (explorations/mat4f_avx, the same rule as mat4f). Smaller loads inside one 64-byte store, such
// as a row or an element, don't wait: mat4 is 64-byte aligned, so the store never crosses a cache
// line.
namespace styx {

  namespace avx {
#if defined( VECMATH_HAS_AVX512 )
    struct mat4_regs {
      __m512d z0; // [ r0 | r1 ]
      __m512d z1; // [ r2 | r3 ]
    };
#else
    struct mat4_regs {
      __m256d r0, r1, r2, r3;
    };
#endif

    // Loads m whole.
    inline mat4_regs m4_load( const mat4 &m ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      VECMATH_CHECK_ALIGN_OF( &m, mat4 );
      r.z0 = _mm512_load_pd( m._r[0].a );
      r.z1 = _mm512_load_pd( m._r[2].a );
#else
      r.r0 = m._r[0].s;
      r.r1 = m._r[1].s;
      r.r2 = m._r[2].s;
      r.r3 = m._r[3].s;
#endif
      return r;
    }

    // Stores r into m whole. The aligned intrinsics here and in m4_load, unlike mat4f's unaligned
    // ones on helpers::assume_aligned pointers: MSVC splits an unaligned 512-bit double store into
    // two 32-byte halves where it can't see the destination (a caller's return slot, an array
    // element), and a later zmm load of it then waits on store forwarding (inverse, quat_matrix).
    inline void m4_store( mat4 &m, const mat4_regs &r ) {
#if defined( VECMATH_HAS_AVX512 )
      VECMATH_CHECK_ALIGN_OF( &m, mat4 );
      _mm512_store_pd( m._r[0].a, r.z0 );
      _mm512_store_pd( m._r[2].a, r.z1 );
#else
      m._r[0].s = r.r0;
      m._r[1].s = r.r1;
      m._r[2].s = r.r2;
      m._r[3].s = r.r3;
#endif
    }

    // A new matrix stored from r.
    inline mat4 m4_result( const mat4_regs &r ) {
      mat4 m;
      m4_store( m, r );
      return m;
    }

    // s in every element.
    inline mat4_regs m4_set1( fp64 s ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z0 = _mm512_set1_pd( s );
      r.z1 = r.z0;
#else
      r.r0 = _mm256_set1_pd( s );
      r.r1 = r.r0;
      r.r2 = r.r0;
      r.r3 = r.r0;
#endif
      return r;
    }

    // The four rows put together.
    inline mat4_regs m4_from_rows( __m256d r0, __m256d r1, __m256d r2, __m256d r3 ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z0 = _mm512_insertf64x4( _mm512_castpd256_pd512( r0 ), r1, 1 );
      r.z1 = _mm512_insertf64x4( _mm512_castpd256_pd512( r2 ), r3, 1 );
#else
      r.r0 = r0;
      r.r1 = r1;
      r.r2 = r2;
      r.r3 = r3;
#endif
      return r;
    }

    // Element-wise a + b, a - b, a * b and 0 - a.
    inline mat4_regs m4_add( const mat4_regs &a, const mat4_regs &b ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z0 = _mm512_add_pd( a.z0, b.z0 );
      r.z1 = _mm512_add_pd( a.z1, b.z1 );
#else
      r.r0 = _mm256_add_pd( a.r0, b.r0 );
      r.r1 = _mm256_add_pd( a.r1, b.r1 );
      r.r2 = _mm256_add_pd( a.r2, b.r2 );
      r.r3 = _mm256_add_pd( a.r3, b.r3 );
#endif
      return r;
    }

    inline mat4_regs m4_sub( const mat4_regs &a, const mat4_regs &b ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z0 = _mm512_sub_pd( a.z0, b.z0 );
      r.z1 = _mm512_sub_pd( a.z1, b.z1 );
#else
      r.r0 = _mm256_sub_pd( a.r0, b.r0 );
      r.r1 = _mm256_sub_pd( a.r1, b.r1 );
      r.r2 = _mm256_sub_pd( a.r2, b.r2 );
      r.r3 = _mm256_sub_pd( a.r3, b.r3 );
#endif
      return r;
    }

    inline mat4_regs m4_mul( const mat4_regs &a, const mat4_regs &b ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z0 = _mm512_mul_pd( a.z0, b.z0 );
      r.z1 = _mm512_mul_pd( a.z1, b.z1 );
#else
      r.r0 = _mm256_mul_pd( a.r0, b.r0 );
      r.r1 = _mm256_mul_pd( a.r1, b.r1 );
      r.r2 = _mm256_mul_pd( a.r2, b.r2 );
      r.r3 = _mm256_mul_pd( a.r3, b.r3 );
#endif
      return r;
    }

    // -a element-wise: the sign flipped, so -( +0 ) = -0 as in the scalar version.
    inline mat4_regs m4_neg( const mat4_regs &a ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      r.z0 = _mm512_xor_pd( a.z0, _mm512_set1_pd( -0.0 ) );
      r.z1 = _mm512_xor_pd( a.z1, _mm512_set1_pd( -0.0 ) );
#else
      __m256d sign = _mm256_set1_pd( -0.0 );
      r.r0         = _mm256_xor_pd( a.r0, sign );
      r.r1         = _mm256_xor_pd( a.r1, sign );
      r.r2         = _mm256_xor_pd( a.r2, sign );
      r.r3         = _mm256_xor_pd( a.r3, sign );
#endif
      return r;
    }

    // Whether any element of a differs from the one in b (true where either is NaN).
    inline bool m4_any_not_equal( const mat4_regs &a, const mat4_regs &b ) {
#if defined( VECMATH_HAS_AVX512 )
      __mmask8 ne0 = _mm512_cmp_pd_mask( a.z0, b.z0, _CMP_NEQ_UQ );
      __mmask8 ne1 = _mm512_cmp_pd_mask( a.z1, b.z1, _CMP_NEQ_UQ );
      return ( ne0 | ne1 ) != 0;
#else
      __m256d t0 = _mm256_cmp_pd( a.r0, b.r0, _CMP_NEQ_UQ );
      __m256d t1 = _mm256_cmp_pd( a.r1, b.r1, _CMP_NEQ_UQ );
      __m256d t2 = _mm256_cmp_pd( a.r2, b.r2, _CMP_NEQ_UQ );
      __m256d t3 = _mm256_cmp_pd( a.r3, b.r3, _CMP_NEQ_UQ );
      __m256d t  = _mm256_or_pd( _mm256_or_pd( t0, t1 ), _mm256_or_pd( t2, t3 ) );
      return _mm256_movemask_pd( t ) != 0;
#endif
    }

    // The transpose: row i becomes column i.
    inline mat4_regs m4_transpose( const mat4_regs &m ) {
      mat4_regs r;
#if defined( VECMATH_HAS_AVX512 )
      // Element j of row i is element 4 i + j of [ z0 | z1 ] (indices 8-15 pick from z1).
      __m512i c01 = _mm512_setr_epi64( 0, 4, 8, 12, 1, 5, 9, 13 );
      __m512i c23 = _mm512_setr_epi64( 2, 6, 10, 14, 3, 7, 11, 15 );
      r.z0        = _mm512_permutex2var_pd( m.z0, c01, m.z1 );
      r.z1        = _mm512_permutex2var_pd( m.z0, c23, m.z1 );
#else
      // m =
      // A B C D
      // E F G H
      // I J K L
      // M N O P
      __m256d t0 = _mm256_unpacklo_pd( m.r0, m.r1 );       // A E B F
      __m256d t1 = _mm256_unpacklo_pd( m.r2, m.r3 );       // I M J N
      __m256d t2 = _mm256_unpackhi_pd( m.r0, m.r1 );       // C G D H
      __m256d t3 = _mm256_unpackhi_pd( m.r2, m.r3 );       // K O L P
      r.r0       = _mm256_permute2f128_pd( t0, t1, 0x20 ); // A E I M
      r.r1       = _mm256_permute2f128_pd( t2, t3, 0x20 ); // B F J N
      r.r2       = _mm256_permute2f128_pd( t0, t1, 0x31 ); // C G K O
      r.r3       = _mm256_permute2f128_pd( t2, t3, 0x31 ); // D H L P
#endif
      return r;
    }

#if defined( VECMATH_HAS_AVX512 )
    // The matrix product a * b at v4, in operator*'s order: two rows of the result per zmm, element
    // k of rows 0 and 1 (2 and 3) of a in all of their half, times row k of b in both halves.
    inline mat4_regs m4_product( const mat4 &a, const mat4 &b ) {
      mat4_regs r;
      VECMATH_CHECK_ALIGN_OF( &a, mat4 );
      __m512d a01 = _mm512_load_pd( a._r[0].a ); // [ a0 | a1 ]
      __m512d a23 = _mm512_load_pd( a._r[2].a ); // [ a2 | a3 ]
      __m512d b0  = _mm512_broadcast_f64x4( b._r[0].s );
      __m512d b1  = _mm512_broadcast_f64x4( b._r[1].s );
      __m512d b2  = _mm512_broadcast_f64x4( b._r[2].s );
      __m512d b3  = _mm512_broadcast_f64x4( b._r[3].s );
      __m512d s01 = _mm512_mul_pd( _mm512_permutex_pd( a01, 0x55 ), b1 );
      __m512d s23 = _mm512_mul_pd( _mm512_permutex_pd( a23, 0x55 ), b1 );
      s01         = _mm512_fmadd_pd( _mm512_permutex_pd( a01, 0x00 ), b0, s01 );
      s23         = _mm512_fmadd_pd( _mm512_permutex_pd( a23, 0x00 ), b0, s23 );
      s01         = _mm512_fmadd_pd( _mm512_permutex_pd( a01, 0xAA ), b2, s01 );
      s23         = _mm512_fmadd_pd( _mm512_permutex_pd( a23, 0xAA ), b2, s23 );
      r.z0        = _mm512_fmadd_pd( _mm512_permutex_pd( a01, 0xFF ), b3, s01 );
      r.z1        = _mm512_fmadd_pd( _mm512_permutex_pd( a23, 0xFF ), b3, s23 );
      return r;
    }
#endif

  } // namespace avx

} // namespace styx
