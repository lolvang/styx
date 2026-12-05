#pragma once

// Internal helpers of sse/vec3_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    inline vec3 vec3_halves( const __m128d &xy, const __m128d &zw ) {
      vec3 r;
      r.h[0] = xy;
      r.h[1] = zw;
      return r;
    }

  } // namespace sse
} // namespace styx
