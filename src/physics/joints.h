#pragma once

#include "world.h"

namespace styx {
  namespace physics {
    // Joints between two bodies at a world point, as the bodies stand now. Joined bodies don't
    // collide with each other, since they usually overlap at the joint; they do again when the
    // last joint between them is removed.
    //
    // Adding or removing a joint wakes both bodies. They turn against each other freely; to hold
    // them back, as a worn hinge or a neck does, set the joint's friction, N m. To drive a hinge,
    // set its motor_speed too, and to turn a joint to an angle or a pose, its target.
    //
    // A stale body id, or the same body twice, gives a zeroed id and changes nothing. A full world
    // is reported through STYX_MEM_FAIL, then abort.

    // Holds the bodies together at the point, free to turn any way about it.
    joint_id add_ball( world &w, body_id a, body_id b, const vec3 &point );

    // The same with an axis to limit its turning by, as in a neck, a shoulder or a hip: B's axis,
    // such as the one along a limb, and the middle of the cone that A holds it in, both world
    // directions as the bodies stand now, of any length but not opposite each other. Nothing is
    // held until the joint's limits are set:
    //
    //   limit, lower, upper      how far B may twist about its axis; 0 as it stands now
    //   tilt_limit, most_tilt    how far the axis may tilt from the cone's middle, any way
    //
    // The twist has no meaning where the axis points straight away from the cone's middle, so limit
    // the tilt too, to well below pi, if B could get there.
    joint_id add_ball(
      world &w, body_id a, body_id b, const vec3 &point, const vec3 &axis, const vec3 &middle
    );

    // Pulls the bodies' points there together by a spring of rest length 0, by its frequency, Hz,
    // and damping ratio (1 is critical) with the two bodies' masses.
    joint_id add_spring(
      world &w, body_id a, body_id b, const vec3 &point, fp64 hertz, fp64 damping_ratio
    );

    // Holds the bodies together at the point, free to turn about the world axis only. axis needs
    // no unit length. The angle is 0 as they stand now. To hold it within bounds, set the joint's
    // limit, lower and upper.
    joint_id add_hinge( world &w, body_id a, body_id b, const vec3 &point, const vec3 &axis );

    // Removes the joint. False for a stale id, which changes nothing.
    bool remove_joint( world &w, joint_id id );

    // The joint, or nullptr for a stale id. The pointer stays valid until the joint is removed.
    joint       *find_joint( world &w, joint_id id );
    const joint *find_joint( const world &w, joint_id id );

    // The angle that B has turned against A about a hinge's axis since it was made, radians from
    // -pi to pi.
    fp64 hinge_angle( const world &w, const joint &j );

    // How a ball joint with an axis stands, radians: how far B's axis is from the middle of the
    // cone, 0 to pi, and how far B has twisted about its axis since the joint was made, -pi to pi,
    // the tilt taken out by the shortest way.
    fp64 tilt_angle( const world &w, const joint &j );
    fp64 twist_angle( const world &w, const joint &j );
  } // namespace physics
} // namespace styx

#include "joints.inl"
