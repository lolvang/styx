#pragma once
#include "helpers/gjk_helpers.inl"

namespace styx {
  namespace geometric {

    namespace helpers { // combined_helpers.inl
      distance_res parts_distance( const shape &a, const shape &b, fp64 reach );
      bool         parts_within( const shape &a, const shape &b, fp64 reach );
    } // namespace helpers

    inline distance_res distance( const shape &a, const shape &b, const vec3 &direction ) {
      if( is_combined( a.core ) || is_combined( b.core ) ) {
        return helpers::parts_distance( a, b, 1e300 );
      }
      const helpers::gjk_shape sa = helpers::gjk_prepare( a );
      const helpers::gjk_shape sb = helpers::gjk_prepare( b );
      return helpers::distance_of( a, b, sa, sb, helpers::gjk( sa, sb, direction, -1.0 ) );
    }

    inline distance_res distance_within(
      const shape &a, const shape &b, fp64 reach, const vec3 &direction
    ) {
      if( is_combined( a.core ) || is_combined( b.core ) ) {
        return helpers::parts_distance( a, b, reach );
      }
      const helpers::gjk_shape sa = helpers::gjk_prepare( a );
      const helpers::gjk_shape sb = helpers::gjk_prepare( b );
      const vec3               none( 0, 0, 0 );
      const fp64               slack = helpers::touch_slack( sa.position, sb.position );
      const contact_motion     m{ none, none, a.core.radius + b.core.radius + reach + slack, 0, 0 };
      const helpers::gjk_run   run = helpers::gjk( sa, sb, direction, -1.0, &m );
      if( run.apart ) {
        return distance_res{ gjk_beyond, true, run.iterations, 0, 0, reach, none, none, none };
      }
      return helpers::distance_of( a, b, sa, sb, run );
    }

    inline fp64 distance_along( const shape &a, const shape &b, const vec3 &direction ) {
      return dot( support( a, -direction ) - support( b, direction ), direction );
    }

    inline bool gjk_intersect( const shape &a, const shape &b, const vec3 &direction ) {
      return gjk_within( a, b, 0, direction );
    }

    inline bool gjk_within( const shape &a, const shape &b, fp64 reach, const vec3 &direction ) {
      if( is_combined( a.core ) || is_combined( b.core ) ) {
        return helpers::parts_within( a, b, reach );
      }
      const helpers::gjk_shape sa = helpers::gjk_prepare( a );
      const helpers::gjk_shape sb = helpers::gjk_prepare( b );
      const fp64               r  = a.core.radius + b.core.radius + reach;
      return helpers::gjk( sa, sb, direction, r ).intersect;
    }

    inline surface_point nearest_surface( const vec3 &p, const shape &s ) {
      if( s.core.type == shape_box ) {
        return helpers::nearest_on_box( p, s );
      }
      const distance_res d = distance( make_point( p ), s );
      if( d.status == gjk_deep || d.distance <= 0 ) {
        return surface_point{ 0, p };
      }
      return surface_point{ d.distance, d.point_b };
    }

  } // namespace geometric
} // namespace styx
