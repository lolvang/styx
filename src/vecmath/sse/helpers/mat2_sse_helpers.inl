#pragma once

// Internal helpers of sse/mat2_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    inline mat2 mat2_rows( const __m128d &r0, const __m128d &r1 ) {
      mat2 r;
      r._r[0].h[0] = r0;
      r._r[0].h[1] = _mm_setzero_pd();
      r._r[1].h[0] = r1;
      r._r[1].h[1] = _mm_setzero_pd();
      return r;
    }

    // Row r of a * b: r0 b[0] + r1 b[1], as in the scalar version.
    inline __m128d mat2_row_mul( const __m128d &r, const mat2 &b ) {
      __m128d x = _mm_unpacklo_pd( r, r ); // [ r0 r0 ]
      __m128d y = _mm_unpackhi_pd( r, r ); // [ r1 r1 ]
      return _mm_add_pd( _mm_mul_pd( x, b._r[0].h[0] ), _mm_mul_pd( y, b._r[1].h[0] ) );
    }

  } // namespace sse
} // namespace styx
