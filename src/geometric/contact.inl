#pragma once
#include "helpers/epa_helpers.inl"
#include "helpers/mpr_helpers.inl"

namespace styx {
  namespace geometric {

    namespace helpers {
      // gjk_epa_contact(), of the shapes with their margin.
      inline contact_res gjk_epa_query(
        const contact_shapes &with, mem::arena_ref scratch, const vec3 &direction
      ) {
        const shape    &a   = with.a;
        const shape    &b   = with.b;
        const gjk_shape sa  = gjk_prepare( a );
        const gjk_shape sb  = gjk_prepare( b );
        const gjk_run   run = gjk( sa, sb, direction, -1.0 );
        const fp64      ra  = a.core.radius;
        const fp64      rb  = b.core.radius;

        contact_res res;
        res.part_a = res.part_b = 0;
        res.converged           = run.converged;
        res.chosen_normal       = false;
        res.mpr_iterations      = 0;
        res.gjk_iterations      = run.iterations;
        res.epa_iterations      = 0;
        fp64 core               = 0; // the cores' distance, minus their depth when they overlap
        vec3 pa                 = run.point_a;
        vec3 pb                 = run.point_b;
        if( !run.deep ) {
          core       = len( run.v );
          res.normal = run.v / core;
        } else {
          vec3 hint = direction;
          if( hint.x == 0 && hint.y == 0 && hint.z == 0 ) {
            hint = a.position - b.position;
          }
          const epa_res e    = epa( sa, sb, run, hint, scratch );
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
        res.status =
          !run.deep ? ( res.distance > touch_slack( sa.position, sb.position ) ? contact_separated :
                                                                                 contact_shallow ) :
                      contact_deep;
        return res;
      }

      // convex_contact(), of the shapes with their margin.
      inline contact_res convex_query(
        const contact_shapes &with, mem::arena_ref scratch, const vec3 &direction,
        const contact_motion *motion
      ) {
        const shape    &a  = with.a;
        const shape    &b  = with.b;
        const gjk_shape sa = gjk_prepare( a );
        const gjk_shape sb = gjk_prepare( b );
        const fp64      ra = a.core.radius;
        const fp64      rb = b.core.radius;

        contact_res res;
        res.part_a = res.part_b = 0;
        res.status              = contact_separated;
        res.converged           = true;
        res.chosen_normal       = false;
        res.gjk_iterations      = 0;
        res.epa_iterations      = 0;
        res.distance            = 0;
        res.point_a             = vec3( 0, 0, 0 );
        res.point_b             = vec3( 0, 0, 0 );
        res.normal              = vec3( 0, 0, 0 );

        const mpr_core_run m = mpr_core( sa, sb, ra + rb, motion );
        res.mpr_iterations   = m.iterations;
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
          const gjk_run first = gjk_seeded( sa, sb, m.seed, m.seeds, ra + rb, 0, motion );
          res.gjk_iterations  = first.iterations;
          res.converged       = first.converged;
          if( first.apart || ( !first.intersect && motion == nullptr ) ) {
            return res;
          }
          // Not known apart nor within the radii: with a motion it ran on to the distance.
          run = first.deep || !first.intersect ?
                  first :
                  gjk_seeded( sa, sb, first.simplex, first.count, -1.0, first.iterations );
          res.gjk_iterations = run.iterations;
          res.converged      = run.converged;
        }

        fp64 core  = 0; // the cores' distance, minus their depth when they overlap
        vec3 pa    = run.point_a;
        vec3 pb    = run.point_b;
        bool apart = false;
        if( !run.deep ) {
          core  = len( run.v );
          apart = core > ra + rb + touch_slack( sa.position, sb.position );
          if( apart && motion == nullptr ) {
            return res; // apart after all
          }
          res.normal = run.v / core;
        } else {
          vec3 hint = direction;
          if( hint.x == 0 && hint.y == 0 && hint.z == 0 ) {
            hint = a.position - b.position;
          }
          const epa_res e    = epa( sa, sb, run, hint, scratch );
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
        res.status   = run.deep ? contact_deep : ( apart ? contact_separated : contact_shallow );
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
