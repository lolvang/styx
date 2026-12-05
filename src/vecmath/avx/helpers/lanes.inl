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
    inline __m256d mask_w_pd() { return _mm256_castsi256_pd( _mm256_setr_epi64x( 0, 0, 0, -1 ) ); }

    // x with w cleared to +0: after an operation that turns the zero lane into -0 or NaN (0 s for
    // negative or infinite s, 0 / s, 0 / 0).
    inline __m256d keep_xyz_pd( const __m256d &x ) {
      return _mm256_blend_pd( x, _mm256_setzero_pd(), 0x8 );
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
