#pragma once
#include <cstddef>
#include <cstdint>

#include "../geometric/layout.h"

#include "world.h"

namespace styx {
  namespace physics {
    // The layout fingerprint of the physics layer (region.h, "Layout fingerprints"): the geometric
    // layer's and the members of a world and all it holds. Pass it for a region that holds a world.
    constexpr uint64 layout_fingerprint() {
      uint64 h = geometric::layout_fingerprint();
      STYX_LAYOUT_TYPE( h, body_id );
      STYX_LAYOUT_FIELD( h, body_id, slot );
      STYX_LAYOUT_FIELD( h, body_id, generation );
      STYX_LAYOUT_TYPE( h, joint_id );
      STYX_LAYOUT_FIELD( h, joint_id, slot );
      STYX_LAYOUT_FIELD( h, joint_id, generation );
      STYX_LAYOUT_TYPE( h, joint_impulse );
      STYX_LAYOUT_FIELD( h, joint_impulse, force );
      STYX_LAYOUT_FIELD( h, joint_impulse, align );
      STYX_LAYOUT_FIELD( h, joint_impulse, limit );
      STYX_LAYOUT_TYPE( h, body );
      STYX_LAYOUT_FIELD( h, body, position );
      STYX_LAYOUT_FIELD( h, body, rotation );
      STYX_LAYOUT_FIELD( h, body, velocity );
      STYX_LAYOUT_FIELD( h, body, angular_velocity );
      STYX_LAYOUT_FIELD( h, body, inverse_mass );
      STYX_LAYOUT_FIELD( h, body, inertia_local );
      STYX_LAYOUT_FIELD( h, body, inverse_inertia_local );
      STYX_LAYOUT_FIELD( h, body, inverse_inertia );
      STYX_LAYOUT_FIELD( h, body, core );
      STYX_LAYOUT_FIELD( h, body, friction );
      STYX_LAYOUT_FIELD( h, body, restitution );
      STYX_LAYOUT_FIELD( h, body, bound );
      STYX_LAYOUT_FIELD( h, body, group );
      STYX_LAYOUT_FIELD( h, body, generation );
      STYX_LAYOUT_FIELD( h, body, used );
      STYX_LAYOUT_FIELD( h, body, gyroscopic );
      STYX_LAYOUT_FIELD( h, body, asleep );
      STYX_LAYOUT_FIELD( h, body, sleep_time );
      STYX_LAYOUT_FIELD( h, body, awake_inverse_mass );
      STYX_LAYOUT_FIELD( h, body, awake_inverse_inertia_local );
      STYX_LAYOUT_TYPE( h, joint );
      STYX_LAYOUT_FIELD( h, joint, a );
      STYX_LAYOUT_FIELD( h, joint, b );
      STYX_LAYOUT_FIELD( h, joint, local_a );
      STYX_LAYOUT_FIELD( h, joint, local_b );
      STYX_LAYOUT_FIELD( h, joint, hinge );
      STYX_LAYOUT_FIELD( h, joint, axis_a );
      STYX_LAYOUT_FIELD( h, joint, axis_b );
      STYX_LAYOUT_FIELD( h, joint, perp_a );
      STYX_LAYOUT_FIELD( h, joint, ref_a );
      STYX_LAYOUT_FIELD( h, joint, ref_b );
      STYX_LAYOUT_FIELD( h, joint, limit );
      STYX_LAYOUT_FIELD( h, joint, lower );
      STYX_LAYOUT_FIELD( h, joint, upper );
      STYX_LAYOUT_FIELD( h, joint, hertz );
      STYX_LAYOUT_FIELD( h, joint, damping_ratio );
      STYX_LAYOUT_FIELD( h, joint, impulse );
      STYX_LAYOUT_FIELD( h, joint, generation );
      STYX_LAYOUT_FIELD( h, joint, used );
      STYX_LAYOUT_TYPE( h, world );
      STYX_LAYOUT_FIELD( h, world, bodies );
      STYX_LAYOUT_FIELD( h, world, body_count );
      STYX_LAYOUT_FIELD( h, world, body_capacity );
      STYX_LAYOUT_FIELD( h, world, joints );
      STYX_LAYOUT_FIELD( h, world, joint_count );
      STYX_LAYOUT_FIELD( h, world, joint_capacity );
      STYX_LAYOUT_FIELD( h, world, gravity );
      STYX_LAYOUT_FIELD( h, world, free_bodies );
      STYX_LAYOUT_FIELD( h, world, free_body_count );
      STYX_LAYOUT_FIELD( h, world, free_joints );
      STYX_LAYOUT_FIELD( h, world, free_joint_count );
      STYX_LAYOUT_FIELD( h, world, joined );
      return h;
    }
  } // namespace physics
} // namespace styx
