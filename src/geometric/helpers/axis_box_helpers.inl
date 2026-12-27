#pragma once
#include <cmath>

// Internals of axis_box.inl (namespace styx::geometric::helpers, not part of the API).

namespace styx {
  namespace geometric {
    namespace helpers {
      // Whether the core is the same seen from the opposite side of its origin.
      inline bool is_symmetric( shape_type type ) {
        return type != shape_frustum && type != shape_hull && type != shape_polygon_hull &&
               type != shape_hullf && type != shape_polygon_hullf;
      }

      // Larger than any box: what an empty place has, so that it meets nothing and adds nothing.
      constexpr fp32 beyond_all = 1e30f;

      // To floats, outwards. Anything further out than this is moved in to it, which keeps the
      // order of any two numbers, so boxes that met still do; and no area is more than a float
      // holds.
      constexpr fp64 furthest_box = 1e18;

      // One or two floats below x. Not std::nextafter, which is a call and ten times as slow.
      inline fp32 stepped_down( fp32 x ) { return x - ( std::fabs( x ) * 1.2e-7f + 1e-37f ); }

      inline fp32 rounded_down( fp64 x ) {
        const fp64 in = x < -furthest_box ? -furthest_box : x > furthest_box ? furthest_box : x;
        const fp32 r  = fp32( in );
        return fp64( r ) > in ? stepped_down( r ) : r;
      }
      inline fp32 rounded_up( fp64 x ) { return -rounded_down( -x ); }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
