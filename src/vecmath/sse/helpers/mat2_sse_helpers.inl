#pragma once

// Internal helpers of sse/mat2_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    inline mat2 mat2_rows( const __m128d &r0, const __m128d &r1 ) {
      mat2 r;
      r._m.h[0] = r0;
      r._m.h[1] = r1;
      return r;
    }

    // Row r of a * b: r0 b[0] + r1 b[1], as in the scalar version.
    inline __m128d mat2_row_mul( const __m128d &r, const mat2 &b ) {
      __m128d x = _mm_unpacklo_pd( r, r ); // [ r0 r0 ]
      __m128d y = _mm_unpackhi_pd( r, r ); // [ r1 r1 ]
      return _mm_add_pd( _mm_mul_pd( x, b._m.h[0] ), _mm_mul_pd( y, b._m.h[1] ) );
    }

  } // namespace sse
} // namespace styx
