#pragma once

#include "helpers/avbd_step_helpers.inl"

namespace styx {
  namespace physics {
    namespace helpers {
      // What is left after `steps` steps, a part of one here, of what a whole one leaves `left` of.
      // Goes by the implicit decay, which needs no pow, whose rounding differs between compilers.
      inline fp64 left_after( fp64 left, fp64 steps ) {
        return left / ( left + ( 1 - left ) * steps );
      }

      // The options for a step of h seconds: what they say of a step of 1/60 s taken down to a
      // shorter one (avbd_options). free_stop_at stays, as a length that joints may be off by.
      inline avbd_options options_for( const avbd_options &o, fp64 h ) {
        const fp64 steps = h * 60;
        if( steps >= 1 ) {
          return o;
        }
        avbd_options out         = o;
        out.tuning.overlap_left  = left_after( o.tuning.overlap_left, steps );
        out.tuning.slip_left     = left_after( o.tuning.slip_left, steps );
        out.tuning.normal_fade   = o.tuning.normal_fade * steps;
        out.tuning.asleep_growth = o.tuning.asleep_growth * steps;
        out.stop_at              = o.stop_at * steps * steps;
        return out;
      }
    } // namespace helpers

    inline avbd_state make_avbd_state(
      const world &w, mem::arena_ref memory, mem::arena_ref contacts_a, mem::arena_ref contacts_b,
      mem::arena_ref resting
    ) {
      avbd_body_memory *bodies = memory.push_array<avbd_body_memory>( w.body_capacity );
      for( uint32 i = 0; i < w.body_capacity; ++i ) {
        bodies[i] = helpers::fresh_body();
      }
      avbd_joint_memory *joints = memory.push_array_zeroed<avbd_joint_memory>( w.joint_capacity );
      return avbd_state{
        bodies,
        joints,
        0, // search
        0, // step
        avbd_contact_set{ nullptr, 0, contacts_a },
        avbd_contact_set{ nullptr, 0, contacts_b },
        avbd_contact_set{ nullptr, 0, resting }
      };
    }

    inline void avbd_step(
      world &w, avbd_state &state, fp64 dt, const avbd_options &given, mem::arena_ref scratch,
      thr::worker *threads
    ) {
      const avbd_options o = helpers::options_for( given, dt );
#if defined( VECMATH_HAS_AVX512 )
      if( o.lanes >= 8 ) {
        helpers::avbd_step_in_lanes<helpers::f64x8>( w, state, dt, o, scratch, threads );
        return;
      }
#endif
      helpers::avbd_step_in_lanes<helpers::f64x4>( w, state, dt, o, scratch, threads );
    }
  } // namespace physics
} // namespace styx
