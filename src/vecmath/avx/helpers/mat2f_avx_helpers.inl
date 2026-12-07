#pragma once

// The helpers of avx/mat2f_avx.inl: a mat2f in one ymm, [ r0 | r1 ] with z and w +0 in both
// halves, and the row helpers of determinant, v * m and inverse. Namespace styx::avx, not part of
// the API.
//
// Every operation that writes a mat2f writes it whole with one 32-byte store, so a later 32-byte
// load of it takes the data straight from the store; one written by two 16-byte stores would make
// that load wait (AVX-512 plan step 4.4: add then add on the stored result, 1.13 ns per matrix
// with two xmm, 0.68-0.85 with one ymm). The rows are read with 16-byte loads inside that store.
namespace styx {

  namespace avx {

    // Loads m whole (mat2f is 32-byte aligned; helpers::assume_aligned says why the intrinsic is
    // the unaligned one).
    inline __m256 m2f_load( const mat2f &m ) {
      return _mm256_loadu_ps( helpers::assume_aligned<32>( m._r[0].a ) );
    }

    // Stores r into m whole.
    inline void m2f_store( mat2f &m, const __m256 &r ) {
      _mm256_storeu_ps( helpers::assume_aligned<32>( m._r[0].a ), r );
    }

    // A new matrix stored from r.
    inline mat2f m2f_result( const __m256 &r ) {
      mat2f m;
      m2f_store( m, r );
      return m;
    }

    // [ r0 | r1 ].
    inline __m256 m2f_from_rows( const __m128 &r0, const __m128 &r1 ) {
      return _mm256_insertf128_ps( _mm256_castps128_ps256( r0 ), r1, 1 );
    }

    // All ones in x and y of both rows, +0 in z and w (and-mask for the unused lanes).
    inline __m256 m2f_mask_xy() {
      return _mm256_castsi256_ps( _mm256_setr_epi32( -1, -1, 0, 0, -1, -1, 0, 0 ) );
    }

    // m00 m11 - m01 m10 in lane 0, as the scalar version: fmsub( m00, m11, m01 m10 ).
    inline __m128 mat2f_det( const mat2f &m ) {
      __m128 r0  = m._r[0].s;                                           // [ m00 m01 0 0 ]
      __m128 r1  = m._r[1].s;                                           // [ m10 m11 0 0 ]
      __m128 r1s = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // [ m11 m10 .. ]
      __m128 p   = _mm_mul_ps( r0, r1s );                               // [ m00 m11  m01 m10 .. ]
      __m128 p1  = _mm_shuffle_ps( p, p, _MM_SHUFFLE( 1, 1, 1, 1 ) );   // [ m01 m10 .. ]
#if defined( VECMATH_HAS_FMA )
      return _mm_fmsub_ss( r0, r1s, p1 );
#else
      return _mm_sub_ss( p, p1 );
#endif
    }

    // v times b: v0 b[0] + v1 b[1] with v = [ v0 v1 .. .. ], each element broadcast and multiplied
    // by a whole row of b, added as in the scalar version (with FMA fmadd( v0, b[0], v1 b[1] )). z
    // and w are v0 0 + v1 0, -0 or NaN for negative or infinite elements, so they are cleared to
    // +0. Row k of b is b[k] = [ bk0 bk1 0 0 ].
    inline __m128 mat2f_row( const __m128 &v, const mat2f &b ) {
      __m128 v0 = _mm_shuffle_ps( v, v, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ v0 v0 v0 v0 ]
      __m128 v1 = _mm_shuffle_ps( v, v, _MM_SHUFFLE( 1, 1, 1, 1 ) ); // [ v1 v1 v1 v1 ]
#if defined( VECMATH_HAS_FMA )
      __m128 sum = _mm_fmadd_ps( v0, b._r[0].s, _mm_mul_ps( v1, b._r[1].s ) );
#else
      __m128 sum = _mm_add_ps( _mm_mul_ps( v0, b._r[0].s ), _mm_mul_ps( v1, b._r[1].s ) );
#endif
      return helpers::keep_xy_ps( sum ); // [ .. .. 0 0 ]
    }

    // a * b, both rows at once: each row of a times b as mat2f_row does, the two rows in the two
    // halves ( [ a00 a00 a00 a00 | a10 .. ] times [ b0 | b0 ], and so on).
    inline __m256 m2f_product( const mat2f &a, const mat2f &b ) {
      __m256 ra = m2f_load( a );                 // [ a0 | a1 ]
      __m256 x0 = _mm256_permute_ps( ra, 0x00 ); // [ a00 x4 | a10 x4 ]
      __m256 x1 = _mm256_permute_ps( ra, 0x55 ); // [ a01 x4 | a11 x4 ]
      __m256 b0 = _mm256_broadcast_ps( &b._r[0].s );
      __m256 b1 = _mm256_broadcast_ps( &b._r[1].s );
#if defined( VECMATH_HAS_FMA )
      __m256 sum = _mm256_fmadd_ps( x0, b0, _mm256_mul_ps( x1, b1 ) );
#else
      __m256 sum = _mm256_add_ps( _mm256_mul_ps( x0, b0 ), _mm256_mul_ps( x1, b1 ) );
#endif
      return _mm256_and_ps( sum, m2f_mask_xy() );
    }

  } // namespace avx

} // namespace styx
