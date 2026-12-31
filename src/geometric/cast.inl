#pragma once
#include "helpers/cast_helpers.inl"

namespace styx {
  namespace geometric {
    inline shape_motion make_motion( const shape &s, const vec3 &move, const vec3 &turn ) {
      const bool turns = turn.x != 0 || turn.y != 0 || turn.z != 0;
      const fp64 arm   = turns ? std::fmax( bound_of( s.core ) - s.core.radius, 0.0 ) : 0;
      return shape_motion{ move, turn, arm };
    }

    inline shape shape_at( const shape &s, const shape_motion &m, fp64 time ) {
      shape r    = s;
      r.position = helpers::position_at( s, m, time );
      r.rotation = rotation_step( s.rotation, m.turn, time );
      return r;
    }

    namespace helpers { // combined_helpers.inl
      cast_res parts_cast(
        const shape &a, const shape_motion &move_a, const shape &b, const shape_motion &move_b,
        const cast_options &o
      );
      ray_res parts_ray( const vec3 &from, const vec3 &move, const shape &c );
    } // namespace helpers

    inline cast_res cast(
      const shape &a, const shape_motion &move_a, const shape &b, const shape_motion &move_b,
      const cast_options &o, const vec3 &direction
    ) {
      if( is_combined( a.core ) || is_combined( b.core ) ) {
        return helpers::parts_cast( a, move_a, b, move_b, o );
      }
      return helpers::advance( a, move_a, b, move_b, o, 0.5 * o.touch, direction );
    }

    inline ray_res cast_ray( const vec3 &from, const vec3 &move, const shape &s ) {
      if( is_combined( s.core ) ) {
        return helpers::parts_ray( from, move, s );
      }
      if( s.core.type == shape_point ) {
        return helpers::ray_to_sphere( from, move, s.position, s.core.radius );
      }
      if( s.core.type == shape_box && s.core.radius == 0 ) {
        return helpers::ray_to_box( from, move, s );
      }
      const vec3         none( 0, 0, 0 );
      const shape_motion still = { none, none, 0 };
      cast_options       o;
      // On the surface to rounding. A round goes all the way to the plane that the last one found,
      // which on a flat side is the side itself. A curved one bends away from it, by far more than
      // the touch where the ray only grazes it and the rest of the way is long: then the ray stays
      // where it stopped, which is near enough.
      o.touch = 1e-9 * ( 1 + len( from - s.position ) );
      const cast_res c =
        helpers::advance( make_point( from ), shape_motion{ move, none, 0 }, s, still, o, 0, none );
      fp64       time    = c.time;
      const fp64 closing = -dot( move, c.normal );
      if( c.status == cast_touches && closing > 0 ) { // the rest, to the plane where it stopped
        const fp64 there = std::fmin( time + c.distance / closing, 1.0 );
        const bool brief = std::fabs( there - time ) * len( move ) <= 16 * o.touch;
        if( brief || distance( make_point( from + move * there ), s ).distance <= o.touch ) {
          time = there;
        }
      }
      return ray_res{ c.status, 0, time, from + move * time, c.normal };
    }
  } // namespace geometric
} // namespace styx
