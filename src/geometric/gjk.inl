#pragma once
#include "helpers/gjk_helpers.inl"

namespace styx {
  namespace geometric {

    inline distance_res distance( const shape &a, const shape &b, const vec3 &direction ) {
      const helpers::gjk_shape sa  = helpers::gjk_prepare( a );
      const helpers::gjk_shape sb  = helpers::gjk_prepare( b );
      const helpers::gjk_run   run = helpers::gjk( sa, sb, direction, -1.0 );

      distance_res res;
      res.converged  = run.converged;
      res.iterations = run.iterations;
      res.distance   = 0;
      res.point_a    = vec3( 0, 0, 0 );
      res.point_b    = vec3( 0, 0, 0 );
      res.normal     = vec3( 0, 0, 0 );
      if( run.deep ) {
        res.status = gjk_deep;
        return res;
      }
      const fp64 d = len( run.v );
      res.normal   = run.v / d;
      res.point_a  = run.point_a - res.normal * a.core.radius;
      res.point_b  = run.point_b + res.normal * b.core.radius;
      res.distance = d - ( a.core.radius + b.core.radius );
      res.status = res.distance > helpers::touch_slack( sa.position, sb.position ) ? gjk_separated :
                                                                                     gjk_shallow;
      return res;
    }

    inline fp64 distance_along( const shape &a, const shape &b, const vec3 &direction ) {
      return dot( support( a, -direction ) - support( b, direction ), direction );
    }

    inline bool gjk_intersect( const shape &a, const shape &b, const vec3 &direction ) {
      const helpers::gjk_shape sa = helpers::gjk_prepare( a );
      const helpers::gjk_shape sb = helpers::gjk_prepare( b );
      const fp64               r  = a.core.radius + b.core.radius;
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
