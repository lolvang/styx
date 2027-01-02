#pragma once
#include "helpers/mpr_helpers.inl"

namespace styx {
  namespace geometric {

    inline bool mpr_intersect( const shape &a, const shape &b ) {
      helpers::need_convex( a, b, "styx::geometric::mpr_intersect takes convex shapes only" );
      return helpers::mpr_intersect( helpers::mpr_prepare( a ), helpers::mpr_prepare( b ) );
    }

    inline bool intersect( const shape &a, const shape &b ) {
      if( is_combined( a.core ) || is_combined( b.core ) ) {
        return helpers::parts_within( a, b, 0 );
      }
      const helpers::gjk_shape    sa = helpers::gjk_prepare( a );
      const helpers::gjk_shape    sb = helpers::gjk_prepare( b );
      const fp64                  r  = a.core.radius + b.core.radius;
      const helpers::mpr_core_run m  = helpers::mpr_core( sa, sb, r );
      if( m.end != helpers::mpr_core_near ) {
        return m.end == helpers::mpr_core_inside;
      }
      return helpers::gjk_seeded( sa, sb, m.seed(), m.seeds, r, 0 ).intersect;
    }

    inline penetration_res mpr_penetration( const shape &a, const shape &b ) {
      helpers::need_convex( a, b, "styx::geometric::mpr_penetration takes convex shapes only" );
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
