#pragma once
#include "helpers/mpr_helpers.inl"

namespace styx {
  namespace geometric {

    inline bool mpr_intersect( const shape &a, const shape &b ) {
      return helpers::mpr_intersect( helpers::mpr_prepare( a ), helpers::mpr_prepare( b ) );
    }

    inline penetration_res mpr_penetration( const shape &a, const shape &b ) {
      const helpers::mpr_run r =
        helpers::mpr_penetration( helpers::mpr_prepare( a ), helpers::mpr_prepare( b ) );
      penetration_res p;
      p.intersect  = r.intersect;
      p.converged  = r.converged;
      p.iterations = r.iterations;
      p.distance   = -r.depth;
      p.point_a    = r.point_a;
      p.point_b    = r.point_b;
      p.normal     = r.normal;
      return p;
    }

  } // namespace geometric
} // namespace styx
