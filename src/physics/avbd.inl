#pragma once

#include "helpers/avbd_step_helpers.inl"

namespace styx {
  namespace physics {
    inline avbd_state make_avbd_state(
      const world &w, mem::arena_ref memory, mem::arena_ref contacts_a, mem::arena_ref contacts_b
    ) {
      avbd_body_memory *bodies = memory.push_array<avbd_body_memory>( w.body_capacity );
      for( uint32 i = 0; i < w.body_capacity; ++i ) {
        bodies[i] = helpers::fresh_body();
      }
      avbd_joint_memory *joints = memory.push_array_zeroed<avbd_joint_memory>( w.joint_capacity );
      return avbd_state{
        bodies,
        joints,
        0,
        0,
        avbd_contact_set{ nullptr, 0, contacts_a },
        avbd_contact_set{ nullptr, 0, contacts_b }
      };
    }

    inline void avbd_step(
      world &w, avbd_state &state, fp64 dt, const avbd_options &o, mem::arena_ref scratch
    ) {
#if defined( VECMATH_HAS_AVX512 )
      if( o.lanes >= 8 ) {
        helpers::avbd_step_in_lanes<helpers::f64x8>( w, state, dt, o, scratch );
        return;
      }
#endif
      helpers::avbd_step_in_lanes<helpers::f64x4>( w, state, dt, o, scratch );
    }
  } // namespace physics
} // namespace styx
