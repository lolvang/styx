#pragma once

// Lane masks and constants of the 128-bit registers (namespace styx::helpers, not part of the
// API), used by the sse and the avx code. _ps: four floats [ x y z w ]; _pd: two doubles (the
// halves the sse code keeps the double types in).

// SSE registers: from v1 up only (the scalar build has none).
#if defined( VECMATH_HAS_SSE2 )
namespace styx {
  namespace helpers {

    // All bits set in the named lanes, zero elsewhere.
    inline __m128 mask_xy_ps() { return _mm_castsi128_ps( _mm_setr_epi32( -1, -1, 0, 0 ) ); }
    inline __m128 mask_xyz_ps() { return _mm_castsi128_ps( _mm_setr_epi32( -1, -1, -1, 0 ) ); }

    // s in the named lanes, +0 elsewhere.
    inline __m128 set1_xy_ps( fp32 s ) { return _mm_and_ps( _mm_set1_ps( s ), mask_xy_ps() ); }
    inline __m128 set1_xyz_ps( fp32 s ) { return _mm_and_ps( _mm_set1_ps( s ), mask_xyz_ps() ); }

    // x with the other lanes cleared to +0: after an operation that turns zero lanes into -0 or NaN
    // (0 s for negative or infinite s, 0 / s, 0 / 0).
    inline __m128 keep_xy_ps( const __m128 &x ) { return _mm_and_ps( x, mask_xy_ps() ); }
    inline __m128 keep_xyz_ps( const __m128 &x ) { return _mm_and_ps( x, mask_xyz_ps() ); }

    // -0 in the named lanes (sign flips with xor), +0 elsewhere.
    inline __m128 signs_xy_ps() { return _mm_setr_ps( -0.f, -0.f, 0.f, 0.f ); }
    inline __m128 signs_xyz_ps() { return _mm_setr_ps( -0.f, -0.f, -0.f, 0.f ); }
    inline __m128 signs_ps() { return _mm_setr_ps( -0.f, -0.f, -0.f, -0.f ); }

    // 1 in the named lanes, +0 elsewhere.
    inline __m128 ones_xy_ps() { return _mm_setr_ps( 1.f, 1.f, 0.f, 0.f ); }
    inline __m128 ones_xyz_ps() { return _mm_setr_ps( 1.f, 1.f, 1.f, 0.f ); }
    inline __m128 ones_ps() { return _mm_setr_ps( 1.f, 1.f, 1.f, 1.f ); }

    // Two doubles: -0 in both lanes, in the low or in the high lane only; 1 in both.
    inline __m128d signs_pd() { return _mm_set1_pd( -0.0 ); }
    inline __m128d signs_lo_pd() { return _mm_setr_pd( -0.0, 0.0 ); }
    inline __m128d signs_hi_pd() { return _mm_setr_pd( 0.0, -0.0 ); }
    inline __m128d ones_pd() { return _mm_set1_pd( 1.0 ); }

    // [ v0 +0 ]: lane 0 of v, the high lane +0 (the high half of a vec3, a mat3 row).
    inline __m128d zero_hi_pd( const __m128d &v ) { return _mm_move_sd( _mm_setzero_pd(), v ); }

    // [ x1 x0 ].
    inline __m128d swap_pd( const __m128d &x ) { return _mm_shuffle_pd( x, x, 0x1 ); }

  } // namespace helpers
} // namespace styx
#endif
