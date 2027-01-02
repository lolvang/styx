#pragma once

// Lane masks and constants of the four-double registers [ x y z w ] (namespace styx::avx, not
// part of the API).

namespace styx {
  namespace avx {

    // All bits set in the named lanes, zero elsewhere.
    inline __m256d mask_xy_pd() {
      return _mm256_castsi256_pd( _mm256_setr_epi64x( -1, -1, 0, 0 ) );
    }
    inline __m256d mask_xyz_pd() {
      return _mm256_castsi256_pd( _mm256_setr_epi64x( -1, -1, -1, 0 ) );
    }

    // s in the named lanes, +0 elsewhere.
    inline __m256d set1_xy_pd( fp64 s ) {
      return _mm256_and_pd( _mm256_set1_pd( s ), mask_xy_pd() );
    }
    inline __m256d set1_xyz_pd( fp64 s ) {
      return _mm256_and_pd( _mm256_set1_pd( s ), mask_xyz_pd() );
    }

    // x with w cleared to +0: after an operation that turns the zero lane into -0 or NaN (0 s for
    // negative or infinite s, 0 / s, 0 / 0).
    inline __m256d keep_xyz_pd( const __m256d &x ) {
      return _mm256_blend_pd( x, _mm256_setzero_pd(), 0x8 );
    }

    // [ y z x w ]: x, y and z rotated one lane down, w kept. With AVX2 one lane permute; with AVX
    // only, the halves swapped ( [ z w x y ] ), blended with x ( [ z y x w ] ) and the low half's
    // two lanes swapped, all in registers.
    inline __m256d yzx_pd( const __m256d &x ) {
#if defined( VECMATH_HAS_AVX2 )
      return _mm256_permute4x64_pd( x, _MM_SHUFFLE( 3, 0, 2, 1 ) );
#else
      __m256d sw = _mm256_permute2f128_pd( x, x, 0x01 );              // [ z w x y ]
      return _mm256_permute_pd( _mm256_blend_pd( x, sw, 0x5 ), 0x9 ); // [ z y x w ] -> [ y z x w ]
#endif
    }

    // [ z x y w ]: x, y and z rotated one lane up, w kept. With AVX2 one lane permute; with AVX
    // only, the halves swapped ( [ z w x y ], the same swap as yzx_pd, so the two share it ) and
    // one in-half shuffle with x.
    inline __m256d zxy_pd( const __m256d &x ) {
#if defined( VECMATH_HAS_AVX2 )
      return _mm256_permute4x64_pd( x, _MM_SHUFFLE( 3, 1, 0, 2 ) );
#else
      __m256d sw = _mm256_permute2f128_pd( x, x, 0x01 ); // [ z w x y ]
      return _mm256_shuffle_pd( sw, x, 0xC );            // [ z x y w ]
#endif
    }

    // [ x y ], the low half.
    inline __m128d low_pd( const __m256d &x ) { return _mm256_castpd256_pd128( x ); }

    // -0 in the named lanes (sign flips with xor), +0 elsewhere.
    inline __m256d signs_xy_pd() { return _mm256_setr_pd( -0.0, -0.0, 0.0, 0.0 ); }
    inline __m256d signs_xyz_pd() { return _mm256_setr_pd( -0.0, -0.0, -0.0, 0.0 ); }
    inline __m256d signs_pd() { return _mm256_setr_pd( -0.0, -0.0, -0.0, -0.0 ); }

    // 1 in the named lanes, +0 elsewhere.
    inline __m256d ones_xy_pd() { return _mm256_setr_pd( 1.0, 1.0, 0.0, 0.0 ); }
    inline __m256d ones_xyz_pd() { return _mm256_setr_pd( 1.0, 1.0, 1.0, 0.0 ); }
    inline __m256d ones_pd() { return _mm256_setr_pd( 1.0, 1.0, 1.0, 1.0 ); }

    // Lane-wise x == y (ordered: false for NaN) and x != y (unordered: true for NaN), as the scalar
    // == and !=.
    inline __m256d cmp_eq_pd( const __m256d &x, const __m256d &y ) {
      return _mm256_cmp_pd( x, y, _CMP_EQ_OQ );
    }
    inline __m256d cmp_neq_pd( const __m256d &x, const __m256d &y ) {
      return _mm256_cmp_pd( x, y, _CMP_NEQ_UQ );
    }

  } // namespace avx
} // namespace styx
