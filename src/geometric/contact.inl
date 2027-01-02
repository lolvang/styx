#pragma once
#include "helpers/epa_helpers.inl"
#include "helpers/mpr_helpers.inl"

namespace styx {
  namespace geometric {

    namespace helpers {
      // What is known before any query has run, and all that is of shapes apart without a motion.
      inline contact_res no_contact() {
        contact_res res;
        res.part_a = res.part_b = 0;
        res.status              = contact_separated;
        res.converged           = true;
        res.chosen_normal       = false;
        res.mpr_iterations      = 0;
        res.gjk_iterations      = 0;
        res.epa_iterations      = 0;
        res.distance            = 0;
        res.point_a             = vec3( 0, 0, 0 );
        res.point_b             = vec3( 0, 0, 0 );
        res.normal              = vec3( 0, 0, 0 );
        return res;
      }

      // The contact after a run to the cores' distance: where the cores overlap, EPA finds their
      // depth from the run's simplex. Fills in res; sa and sb are the shapes prepared.
      inline void contact_of_run(
        contact_res &res, const contact_shapes &with, const gjk_shape &sa, const gjk_shape &sb,
        const gjk_run &run, mem::arena_ref scratch, const vec3 &direction
      ) {
        const fp64 ra   = with.a.core.radius;
        const fp64 rb   = with.b.core.radius;
        fp64       core = 0; // the cores' distance, minus their depth when they overlap
        vec3       pa   = run.point_a;
        vec3       pb   = run.point_b;
        if( !run.deep ) {
          core             = len( run.v );
          const bool apart = core > ra + rb + touch_slack( sa.position, sb.position );
          res.status       = apart ? contact_separated : contact_shallow;
          res.normal       = run.v / core;
        } else {
          vec3 hint = direction;
          if( hint.x == 0 && hint.y == 0 && hint.z == 0 ) {
            hint = sa.position - sb.position;
          }
          const epa_res e    = epa( sa, sb, run, hint, scratch );
          res.status         = contact_deep;
          res.converged      = res.converged && e.converged;
          res.chosen_normal  = !e.volume;
          res.epa_iterations = e.iterations;
          core               = -e.depth;
          res.normal         = e.normal;
          pa                 = e.point_a;
          pb                 = e.point_b;
        }
        res.point_a  = pa - res.normal * ra;
        res.point_b  = pb + res.normal * rb;
        res.distance = core - ( ra + rb );
      }

      // gjk_epa_contact(), of the shapes with their margin.
      inline contact_res gjk_epa_query(
        const contact_shapes &with, mem::arena_ref scratch, const vec3 &direction
      ) {
        const gjk_shape sa  = gjk_prepare( with.a );
        const gjk_shape sb  = gjk_prepare( with.b );
        const gjk_run   run = gjk( sa, sb, direction, -1.0 );
        contact_res     res = no_contact();
        res.converged       = run.converged;
        res.gjk_iterations  = run.iterations;
        contact_of_run( res, with, sa, sb, run, scratch, direction );
        return res;
      }

      // convex_contact(), of the shapes with their margin.
      inline contact_res convex_query(
        const contact_shapes &with, mem::arena_ref scratch, const vec3 &direction,
        const contact_motion *motion
      ) {
        const gjk_shape sa    = gjk_prepare( with.a );
        const gjk_shape sb    = gjk_prepare( with.b );
        const fp64      radii = with.a.core.radius + with.b.core.radius;

        contact_res        res = no_contact();
        const mpr_core_run m   = mpr_core( sa, sb, radii, motion );
        res.mpr_iterations     = m.s.iterations;
        if( m.end == mpr_core_far ) {
          return res;
        }
        gjk_run run;
        if( m.end == mpr_core_inside ) {
          // MPR's tetrahedron holds the origin: all EPA needs to start.
          run.deep       = true;
          run.intersect  = true;
          run.apart      = false;
          run.converged  = true;
          run.iterations = 0;
          run.v          = vec3( 0, 0, 0 );
          run.point_a    = vec3( 0, 0, 0 );
          run.point_b    = vec3( 0, 0, 0 );
          run.count      = 4;
          for( uint32 k = 0; k < 4; ++k ) {
            run.simplex[k] = m.s.v[k];
          }
        } else {
          // Near: GJK's intersect mode first, which stops as soon as the shapes are known apart;
          // only when they intersect does it go on to the cores' distance, from that run's simplex.
          run                = gjk_seeded( sa, sb, m.seed(), m.seeds, radii, 0, motion );
          const bool unknown = !run.apart && !run.intersect; // a motion's: it ran to the distance
          if( run.intersect && !run.deep ) {
            run = gjk_seeded( sa, sb, run.simplex, run.count, -1.0, run.iterations );
          }
          res.gjk_iterations = run.iterations;
          res.converged      = run.converged;
          if( run.apart || ( unknown && motion == nullptr ) ) {
            return res;
          }
        }
        contact_of_run( res, with, sa, sb, run, scratch, direction );
        if( res.status == contact_separated && motion == nullptr ) {
          // apart after all, which is all that is asked without a motion
          res.distance = 0;
          res.point_a = res.point_b = res.normal = vec3( 0, 0, 0 );
        }
        return res;
      }
    } // namespace helpers

    inline contact_res gjk_epa_contact(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin, const vec3 &direction
    ) {
      helpers::need_convex( a, b, "styx::geometric::gjk_epa_contact takes convex shapes only" );
      return helpers::gjk_epa_query(
        helpers::contact_shapes_of( a, b, margin ), scratch, direction
      );
    }

    inline contact_res convex_contact(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin, const vec3 &direction,
      const contact_motion *motion
    ) {
      helpers::need_convex( a, b, "styx::geometric::convex_contact takes convex shapes only" );
      return helpers::convex_query(
        helpers::contact_shapes_of( a, b, margin ), scratch, direction, motion
      );
    }

  } // namespace geometric
} // namespace styx
