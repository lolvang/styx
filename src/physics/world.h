#pragma once

#include "../geometric/geometric.h"

#if defined( _MSC_VER )
// MSVC warns of the padding that the alignment of mat3 and vec3 gives body and world.
#pragma warning( push )
#pragma warning( disable : 4324 )
#endif

namespace styx {
  namespace physics {
    // A body or a joint in a world. It keeps its slot for as long as it lives; the slot is then
    // free for a new one, whose generation is higher, so an old id is recognised as stale. No slot
    // ever has generation 0, so a zeroed id is always stale.
    struct body_id {
      uint32 slot, generation;
    };
    struct joint_id {
      uint32 slot, generation;
    };

    // A rigid body: a shape with a mass. Its position is its shape's, and so its centre of mass.
    //
    // The fields are for the caller to read and write between steps: move a body, set its
    // velocity or change its friction. The mass goes with the inertia: set them together or not at
    // all. A sleeping body must be woken before it is changed.
    struct body {
      vec3 position; // of the centre of mass
      quat rotation; // of length 1
      vec3 velocity;
      vec3 angular_velocity;
      fp64 inverse_mass;          // 0 for a static body, and while asleep
      mat3 inertia_local;         // about the centre of mass, in the body's frame
      mat3 inverse_inertia_local; // 0 for a static body, and while asleep
      mat3 inverse_inertia;       // in the world; each step sets it from the rotation
      // the body's shape without its placement (shape_of gives the whole); a hull is borrowed and
      // must outlive the body
      geometric::shape_core core;
      fp64                  friction;    // two bodies touch with the root of their product
      fp64                  restitution; // and with the larger of these: 0 no bounce, 1 all of it
      fp64                  bound;       // no point of the shape is further from the position
      uint32                group;       // bodies of one group other than 0 don't collide
      uint32                generation;  // the slot's (body_id)
      bool                  used;        // false in a free slot, which then counts as static
      bool                  gyroscopic;  // the inertia is uneven enough to need the gyroscopic step
      // sleep: an asleep body is static to the solvers, its mass kept aside until it wakes
      bool asleep;
      fp64 sleep_time; // how long it has been slow, s
      fp64 awake_inverse_mass;
      mat3 awake_inverse_inertia_local;
    };

    // What a joint gave body A over the last step, in N s and N m s; B got the opposite.
    struct joint_impulse {
      vec3 force; // at the anchor, a world vector
      // a hinge's: the turns that keep its axes aligned, each about B's axis x A's perpendicular
      // (perp_a), and its limit's about the axis, below 0 from the lower bound, above from the
      // upper
      fp64 align[2];
      fp64 limit;
    };

    // Two bodies held together at a point: a ball joint, a hinge or a spring. Made by add_ball,
    // add_hinge and add_spring (joints.h). The limit, the spring's constants and what else a
    // caller wants to change may be written between steps.
    struct joint {
      uint32 a, b;             // the bodies' slots; a joint is removed with either of them
      vec3   local_a, local_b; // the anchor in each body's frame, from its centre of mass
      bool   hinge;            // turns about an axis only
      vec3   axis_a, axis_b;   // the hinge axis in each body's frame
      vec3   perp_a[2];        // two perpendiculars of the axis in A's frame
      vec3   ref_a, ref_b;     // a perpendicular in each frame, the same in the world at angle 0
      bool   limit;            // whether a hinge's angle is held within lower and upper
      fp64   lower, upper;     // radians, lower no more than upper, both within -pi .. pi
      // above 0 the anchors are joined by a spring of this frequency, Hz, and damping ratio, which
      // the bodies' weight can stretch, instead of held together
      fp64          hertz, damping_ratio;
      joint_impulse impulse;
      uint32        generation; // the slot's (joint_id)
      bool          used;       // false in a free slot
    };

    // Bodies and joints, all in memory taken once from the caller's arena by make_world. A plain
    // struct: to go through all bodies, look at bodies[0 .. body_count) and skip those not used.
    //
    // It points only into that arena and at the shapes' hulls, so a world in a mem::region can be
    // dumped and restored if its hulls lie in the region too (layout_fingerprint, layout.h).
    // Worlds share nothing, so separate ones can be used by separate threads. A world can be moved
    // but not copied, and holds a reference to its arena, which must stay where it is.
    struct world {
      body  *bodies;
      uint32 body_count; // slots used at some time, free ones included
      uint32 body_capacity;
      joint *joints;
      uint32 joint_count; // as body_count
      uint32 joint_capacity;
      vec3   gravity; // m/s^2; ( 0, -10, 0 ) from make_world
      // the free slots below the counts, the last freed at the end, which is the next one taken
      uint32 *free_bodies;
      uint32  free_body_count;
      uint32 *free_joints;
      uint32  free_joint_count;
      // how many joints each pair of bodies with any has, by the lower slot in the high half and
      // the other in the low half: they don't collide
      col::fixed_unstable_map<uint64, uint32> joined;
    };

    // An empty world with room for `bodies` bodies and `joints` joints. Takes from the arena
    // sizeof( body ) + 4 bytes per body, sizeof( joint ) + 4 per joint and 20 for each of the 4/3
    // to 8/3 slots per joint of `joined`, and under 200 more: 836 bytes per body and at most 538
    // per joint.
    world make_world( uint32 bodies, uint32 joints, mem::arena_ref memory );

    // Adds a body of the shape at the shape's placement, at rest, with friction 0.6 and
    // restitution 0. density is in kg/m^3 for lengths in m; at 0 the body is static, and so is one
    // whose shape has no volume, whatever its density.
    //
    // The shape's centre of mass must be at its core's origin, as the generators and hull builders
    // put it. Rounding a lopsided hull moves it; hull_rounded_copy (hull.h) moves it back.
    //
    // A full world is reported through STYX_MEM_FAIL, then abort, as a full arena is. Scratch is
    // used as by shape_mass_properties and given back.
    body_id add_body( world &w, const geometric::shape &s, fp64 density, mem::arena_ref scratch );

    // Removes the body and every joint to it. False for a stale id, which changes nothing. Looks
    // at all the world's joints.
    bool remove_body( world &w, body_id id );

    // The body, or nullptr for a stale id. The pointer stays valid until the body is removed.
    body       *find_body( world &w, body_id id );
    const body *find_body( const world &w, body_id id );

    // The id of the body in a slot in use, as joints name their bodies.
    body_id id_of_body( const world &w, uint32 slot );

    // The body's shape where it is now.
    geometric::shape shape_of( const body &b );

    // Whether nothing ever moves the body: it has no mass, and isn't merely asleep.
    bool is_static( const body &b );
  } // namespace physics
} // namespace styx

#if defined( _MSC_VER )
#pragma warning( pop )
#endif

#include "world.inl"
