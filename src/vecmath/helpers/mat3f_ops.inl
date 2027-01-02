#pragma once

// What the sse and the avx code of mat3f share (namespace styx::helpers, not part of the API).

// SSE registers: from v1 up only (the scalar build has none).
#if defined( VECMATH_HAS_SSE2 )
namespace styx {
  namespace helpers {

    struct rows3_ps {
      __m128 r0, r1, r2;
    };

    // Three rows and a zero fourth one, transposed as a 4x4: their lanes 3 don't matter, and the
    // results' are +0. Lanes below: row i is [ mi0 mi1 mi2 .. ].
    inline rows3_ps transpose3_ps( const __m128 &r0, const __m128 &r1, const __m128 &r2 ) {
      __m128   zero = _mm_setzero_ps();
      __m128   m01l = _mm_unpacklo_ps( r0, r1 );   // [ m00 m10 m01 m11 ]
      __m128   m01h = _mm_unpackhi_ps( r0, r1 );   // [ m02 m12 .. .. ]
      __m128   m2l  = _mm_unpacklo_ps( r2, zero ); // [ m20 0 m21 0 ]
      __m128   m2h  = _mm_unpackhi_ps( r2, zero ); // [ m22 0 .. 0 ]
      rows3_ps t;
      t.r0 = _mm_movelh_ps( m01l, m2l ); // [ m00 m10 m20 0 ]
      t.r1 = _mm_movehl_ps( m2l, m01l ); // [ m01 m11 m21 0 ]
      t.r2 = _mm_movelh_ps( m01h, m2h ); // [ m02 m12 m22 0 ]
      return t;
    }

  } // namespace helpers
} // namespace styx
#endif
