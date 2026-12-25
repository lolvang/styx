#pragma once
#include <cstddef>
#include <cstdint>

#include "../geometric/layout.h"

#include "avbd.h"
#include "world.h"

namespace styx {
  namespace physics {
    // The layout fingerprint of the physics layer (region.h, "Layout fingerprints"): the geometric
    // layer's and the members of a world and an avbd_state and all they hold. Pass it for a region
    // that holds a world.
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
      STYX_LAYOUT_TYPE( h, geometric::contact_res );
      STYX_LAYOUT_TYPE( h, geometric::manifold_point );
      STYX_LAYOUT_FIELD( h, geometric::manifold_point, point_a );
      STYX_LAYOUT_FIELD( h, geometric::manifold_point, point_b );
      STYX_LAYOUT_FIELD( h, geometric::manifold_point, distance );
      STYX_LAYOUT_TYPE( h, geometric::manifold_res );
      STYX_LAYOUT_FIELD( h, geometric::manifold_res, contact );
      STYX_LAYOUT_FIELD( h, geometric::manifold_res, normal );
      STYX_LAYOUT_FIELD( h, geometric::manifold_res, count );
      STYX_LAYOUT_FIELD( h, geometric::manifold_res, points );
      STYX_LAYOUT_FIELD( h, geometric::manifold_res, found_offset );
      STYX_LAYOUT_FIELD( h, geometric::manifold_res, found_turn );
      STYX_LAYOUT_FIELD( h, geometric::manifold_res, still_frames );
      STYX_LAYOUT_FIELD( h, geometric::manifold_res, refine_depth );
      STYX_LAYOUT_FIELD( h, geometric::manifold_res, refine_rising );
      STYX_LAYOUT_TYPE( h, geometric::manifold_history );
      STYX_LAYOUT_FIELD( h, geometric::manifold_history, count );
      STYX_LAYOUT_FIELD( h, geometric::manifold_history, point_a );
      STYX_LAYOUT_FIELD( h, geometric::manifold_history, point_b );
      STYX_LAYOUT_FIELD( h, geometric::manifold_history, normal_b );
      STYX_LAYOUT_FIELD( h, geometric::manifold_history, found_offset );
      STYX_LAYOUT_FIELD( h, geometric::manifold_history, found_turn );
      STYX_LAYOUT_FIELD( h, geometric::manifold_history, still_frames );
      STYX_LAYOUT_FIELD( h, geometric::manifold_history, refine_depth );
      STYX_LAYOUT_FIELD( h, geometric::manifold_history, refine_rising );
      STYX_LAYOUT_TYPE( h, contact_impulse );
      STYX_LAYOUT_FIELD( h, contact_impulse, normal );
      STYX_LAYOUT_FIELD( h, contact_impulse, friction );
      STYX_LAYOUT_FIELD( h, contact_impulse, twist );
      STYX_LAYOUT_FIELD( h, contact_impulse, rolling );
      STYX_LAYOUT_FIELD( h, contact_impulse, given );
      STYX_LAYOUT_TYPE( h, contact_pair );
      STYX_LAYOUT_FIELD( h, contact_pair, a );
      STYX_LAYOUT_FIELD( h, contact_pair, b );
      STYX_LAYOUT_FIELD( h, contact_pair, generation_a );
      STYX_LAYOUT_FIELD( h, contact_pair, generation_b );
      STYX_LAYOUT_FIELD( h, contact_pair, m );
      STYX_LAYOUT_FIELD( h, contact_pair, h );
      STYX_LAYOUT_FIELD( h, contact_pair, local_a );
      STYX_LAYOUT_FIELD( h, contact_pair, local_b );
      STYX_LAYOUT_FIELD( h, contact_pair, normal_b );
      STYX_LAYOUT_FIELD( h, contact_pair, impulse );
      STYX_LAYOUT_FIELD( h, contact_pair, from );
      STYX_LAYOUT_FIELD( h, contact_pair, from_point );
      STYX_LAYOUT_TYPE( h, contact_set );
      STYX_LAYOUT_FIELD( h, contact_set, items );
      STYX_LAYOUT_FIELD( h, contact_set, count );
      STYX_LAYOUT_FIELD( h, contact_set, reach );
      STYX_LAYOUT_FIELD( h, contact_set, arena );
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
      STYX_LAYOUT_FIELD( h, world, contacts );
      STYX_LAYOUT_FIELD( h, world, last_contacts );
      STYX_LAYOUT_FIELD( h, world, searches );
      STYX_LAYOUT_FIELD( h, world, joined );
      STYX_LAYOUT_TYPE( h, avbd_point_memory );
      STYX_LAYOUT_FIELD( h, avbd_point_memory, lambda_n );
      STYX_LAYOUT_FIELD( h, avbd_point_memory, push );
      STYX_LAYOUT_FIELD( h, avbd_point_memory, penalty );
      STYX_LAYOUT_TYPE( h, avbd_friction_memory );
      STYX_LAYOUT_FIELD( h, avbd_friction_memory, lambda_t );
      STYX_LAYOUT_FIELD( h, avbd_friction_memory, lambda_r );
      STYX_LAYOUT_FIELD( h, avbd_friction_memory, lambda_w );
      STYX_LAYOUT_FIELD( h, avbd_friction_memory, penalty );
      STYX_LAYOUT_FIELD( h, avbd_friction_memory, rolling_penalty );
      STYX_LAYOUT_FIELD( h, avbd_friction_memory, slid );
      STYX_LAYOUT_FIELD( h, avbd_friction_memory, rolled );
      STYX_LAYOUT_FIELD( h, avbd_friction_memory, twisted );
      STYX_LAYOUT_TYPE( h, avbd_contact_memory );
      STYX_LAYOUT_FIELD( h, avbd_contact_memory, point );
      STYX_LAYOUT_FIELD( h, avbd_contact_memory, friction );
      STYX_LAYOUT_FIELD( h, avbd_contact_memory, search );
      STYX_LAYOUT_TYPE( h, avbd_joint_memory );
      STYX_LAYOUT_FIELD( h, avbd_joint_memory, lambda );
      STYX_LAYOUT_FIELD( h, avbd_joint_memory, penalty );
      STYX_LAYOUT_FIELD( h, avbd_joint_memory, side );
      STYX_LAYOUT_FIELD( h, avbd_joint_memory, search );
      STYX_LAYOUT_FIELD( h, avbd_joint_memory, generation );
      STYX_LAYOUT_TYPE( h, avbd_body_memory );
      STYX_LAYOUT_FIELD( h, avbd_body_memory, previous_velocity );
      STYX_LAYOUT_FIELD( h, avbd_body_memory, previous_angular );
      STYX_LAYOUT_FIELD( h, avbd_body_memory, last_moved );
      STYX_LAYOUT_FIELD( h, avbd_body_memory, last_turned );
      STYX_LAYOUT_FIELD( h, avbd_body_memory, left_velocity );
      STYX_LAYOUT_FIELD( h, avbd_body_memory, left_angular );
      STYX_LAYOUT_FIELD( h, avbd_body_memory, owed );
      STYX_LAYOUT_FIELD( h, avbd_body_memory, search );
      STYX_LAYOUT_FIELD( h, avbd_body_memory, generation );
      STYX_LAYOUT_FIELD( h, avbd_body_memory, taken );
      STYX_LAYOUT_FIELD( h, avbd_body_memory, has_last );
      STYX_LAYOUT_TYPE( h, avbd_contact_set );
      STYX_LAYOUT_FIELD( h, avbd_contact_set, items );
      STYX_LAYOUT_FIELD( h, avbd_contact_set, count );
      STYX_LAYOUT_FIELD( h, avbd_contact_set, arena );
      STYX_LAYOUT_TYPE( h, avbd_state );
      STYX_LAYOUT_FIELD( h, avbd_state, bodies );
      STYX_LAYOUT_FIELD( h, avbd_state, joints );
      STYX_LAYOUT_FIELD( h, avbd_state, search );
      STYX_LAYOUT_FIELD( h, avbd_state, step );
      STYX_LAYOUT_FIELD( h, avbd_state, contacts );
      STYX_LAYOUT_FIELD( h, avbd_state, spare );
      return h;
    }
  } // namespace physics
} // namespace styx
