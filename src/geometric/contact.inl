#pragma once
#include "helpers/epa_helpers.inl"

namespace styx {
  namespace geometric {

    inline contact_res gjk_epa_contact(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin, const vec3 &direction
    ) {
      const shape              ma  = helpers::contact_shape( a, margin );
      const shape              mb  = helpers::contact_shape( b, margin );
      const helpers::gjk_shape sa  = helpers::gjk_prepare( ma );
      const helpers::gjk_shape sb  = helpers::gjk_prepare( mb );
      const helpers::gjk_run   run = helpers::gjk( sa, sb, direction, -1.0 );
      const fp64               ra  = ma.core.radius;
      const fp64               rb  = mb.core.radius;

      contact_res res;
      res.converged      = run.converged;
      res.chosen_normal  = false;
      res.gjk_iterations = run.iterations;
      res.epa_iterations = 0;
      fp64 core          = 0; // the cores' distance, minus their depth when they overlap
      vec3 pa            = run.point_a;
      vec3 pb            = run.point_b;
      if( !run.deep ) {
        core       = len( run.v );
        res.normal = run.v / core;
      } else {
        vec3 hint = direction;
        if( hint.x == 0 && hint.y == 0 && hint.z == 0 ) {
          hint = a.position - b.position;
        }
        const helpers::epa_res e = helpers::epa( sa, sb, run, hint, scratch );
        res.converged            = res.converged && e.converged;
        res.chosen_normal        = !e.volume;
        res.epa_iterations       = e.iterations;
        core                     = -e.depth;
        res.normal               = e.normal;
        pa                       = e.point_a;
        pb                       = e.point_b;
      }
      res.point_a  = pa - res.normal * ra;
      res.point_b  = pb + res.normal * rb;
      res.distance = core - ( ra + rb );
      res.status =
        !run.deep ? ( res.distance > 0 ? contact_separated : contact_shallow ) : contact_deep;
      return res;
    }

  } // namespace geometric
} // namespace styx
