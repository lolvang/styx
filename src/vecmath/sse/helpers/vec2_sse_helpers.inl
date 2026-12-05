#pragma once

// Internal helpers of sse/vec2_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    // A vec2 with h[0] = xy and z = w = +0.
    inline vec2 vec2_xy( const __m128d &xy ) {
      vec2 r;
      r.h[0] = xy;
      r.h[1] = _mm_setzero_pd();
      return r;
    }

  } // namespace sse
} // namespace styx
