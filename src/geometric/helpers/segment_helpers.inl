#pragma once
#include <cmath>

#include "../../vecmath/vecmath.h"

// Distances to a segment (namespace styx::geometric::helpers, not part of the API).

namespace styx {
  namespace geometric {
    namespace helpers {
      // Squared distance from p to the segment from a to b.
      inline fp64 segment_distance_sqr( const vec3 &p, const vec3 &a, const vec3 &b ) {
        const vec3 ab = b - a;
        const fp64 l2 = len_sqr( ab );
        fp64       t  = 0;
        if( l2 > 0 ) {
          t = dot( p - a, ab ) / l2;
          t = t < 0 ? 0 : ( t > 1 ? 1 : t );
        }
        return len_sqr( p - ( a + ab * t ) );
      }

      inline fp64 segment_distance( const vec3 &p, const vec3 &a, const vec3 &b ) {
        return std::sqrt( segment_distance_sqr( p, a, b ) );
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
