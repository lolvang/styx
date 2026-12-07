#pragma once

// Sums in lane 0, in the scalar formulas' order, for the sse code of the double types (namespace
// styx::sse, not part of the API).

namespace styx {
  namespace sse {

    // Lane 0: p0 + p1 of p = [ p0 p1 ], the scalar version's sum.
    inline __m128d sum2_sd( const __m128d &p ) { return _mm_add_sd( p, _mm_unpackhi_pd( p, p ) ); }

    // Lane 0: ( p0 + p1 ) + p2 of lo = [ p0 p1 ], hi = [ p2 .. ], the scalar version's order.
    inline __m128d sum3_sd( const __m128d &lo, const __m128d &hi ) {
      return _mm_add_sd( _mm_add_sd( lo, _mm_unpackhi_pd( lo, lo ) ), hi );
    }

    // Lane 0: ( ( p0 + p1 ) + p2 ) + p3 of lo = [ p0 p1 ], hi = [ p2 p3 ], the scalar version's
    // order, so dot, len and norm of vec4 and quat are bit for bit the scalar ones.
    inline __m128d sum4_sd( const __m128d &lo, const __m128d &hi ) {
      __m128d s = _mm_add_sd( lo, _mm_unpackhi_pd( lo, lo ) ); // [ p0+p1 .. ]
      s         = _mm_add_sd( s, hi );                         // [ ( p0+p1 )+p2 .. ]
      return _mm_add_sd( s, _mm_unpackhi_pd( hi, hi ) );       // [ ( ( p0+p1 )+p2 )+p3 .. ]
    }

  } // namespace sse
} // namespace styx
