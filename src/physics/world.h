#pragma once

#include "../geometric/geometric.h"
#include "../threads/pool.h"

#include "broad_phase.h"

#include <limits>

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

    // Where a body is.
    struct pose {
      vec3 position; // of the centre of mass
      quat rotation; // of length 1
    };

    // A rigid body: a shape with a mass, or several shapes that hold together
    // (geometric/combined.h). Its position is its shape's, and so its centre of mass.
    //
    // The fields are for the caller to read and write between steps: move a body, set its
    // velocity or change its friction. The mass goes with the inertia: set them together or not at
    // all. A sleeping body must be woken before it is changed. After moving bodies, call
    // update_boxes before a search from one body or shape (queries.h); a step needs no such call.
    struct body {
      vec3 position; // of the centre of mass
      quat rotation; // of length 1
      vec3 velocity;
      vec3 angular_velocity;
      fp64 inverse_mass; // 0 for a static body, and while asleep
      // The caller's own number for the body, 0 at first, which nothing here reads: it goes along
      // when the body is stored and comes back with it (storing.h), as an id can't
      uint64 lasting_id;
      // its parts when it has several, else nullptr; borrowed as a hull is. It lies here, away from
      // core, in what would else be padding
      const geometric::combined_shape *combined;
      mat3 inertia_local;         // about the centre of mass, in the body's frame
      mat3 inverse_inertia_local; // 0 for a static body, and while asleep
      mat3 inverse_inertia;       // in the world; each step sets it from the rotation
      // the body's shape without its placement (shape_of gives the whole); a hull is borrowed and
      // must outlive the body. A point when it is of several parts
      geometric::shape_core core;
      fp64                  friction;    // two bodies touch with the root of their product
      fp64                  restitution; // and with the larger of these: 0 no bounce, 1 all of it
      // Rolling resistance: how hard a contact holds against rolling, as a share of what its
      // friction can hold against twisting about its normal; two bodies touch with the larger. A
      // point counts at most 5 cm from the contact's middle, about a contact patch's size: further
      // out it would hold a box that tips about its edge. A contact of one point, such as a ball's,
      // can hold neither.
      fp64   rolling;
      fp64   bound;      // no point of the shape is further from the position
      uint32 group;      // bodies of one group other than 0 don't collide
      uint32 generation; // the slot's (body_id)
      bool   used;       // false in a free slot, which then counts as static
      bool   gyroscopic; // the inertia is uneven enough to need the gyroscopic step
      // sleep: an asleep body is static to the solvers, its mass kept aside until it wakes
      bool asleep;
      // it reaches outside world::loaded, or is joined to something that does: asleep, and nothing
      // wakes it (borders.h)
      bool   frozen;
      uint32 next_asleep; // the bodies it fell asleep with, in a ring by slot; no_island when alone
      fp64   sleep_time;  // how long it has been slow, s
      uint64 slept_at;    // the search of the step it fell asleep in, or 0 once it has moved again
      fp64   awake_inverse_mass;
      mat3   awake_inverse_inertia_local;
      vec3   frozen_velocity; // the speed a frozen body goes on with: change it here meanwhile
      vec3   frozen_angular;
    };

    // What a joint gave body A over the last step, in N s and N m s; B got the opposite.
    struct joint_impulse {
      vec3 force; // at the anchor, a world vector
      // a hinge's: the turns that keep its axes aligned, each about B's axis x A's perpendicular
      // (perp_a), and its limit's about the axis, below 0 from the lower bound, above from the
      // upper
      fp64 align[2];
      fp64 limit;    // a ball's twist limit too, about its axis
      fp64 tilt;     // a ball's tilt limit's, 0 or more, back towards the middle of the cone
      vec3 friction; // a turn, a world vector; a motor's too
    };

    // Two bodies held together at a point: a ball joint, a hinge or a spring. Made by add_ball,
    // add_hinge and add_spring (joints.h). The limit, the friction, the spring's constants and what
    // else a caller wants to change may be written between steps.
    struct joint {
      uint32 a, b;             // the bodies' slots; a joint is removed with either of them
      vec3   local_a, local_b; // the anchor in each body's frame, from its centre of mass
      bool   hinge;            // turns about an axis only
      // the axis in each body's frame: a hinge's, or for a ball with limits B's own and the middle
      // of the cone that A holds it in; 0 for a ball without
      vec3 axis_a, axis_b;
      vec3 perp_a[2];    // two perpendiculars of the axis in A's frame
      vec3 ref_a, ref_b; // a perpendicular in each frame, the same in the world at angle 0
      bool limit;        // whether a hinge's angle, or a ball's twist, stays within these:
      fp64 lower, upper; // radians, lower no more than upper, both within -pi .. pi
      bool tilt_limit;   // whether a ball's axis stays within a cone:
      fp64 most_tilt;    // radians from its middle, above 0 and well below pi
      // above 0 the anchors are joined by a spring of this frequency, Hz, and damping ratio, which
      // the bodies' weight can stretch, instead of held together
      fp64 hertz, damping_ratio;
      // N m: the most torque that the joint holds against turning with, a hinge about its axis and
      // the others any way. A load that is less stays where it is, and a greater one is braked.
      // Holding a mass m out level at r from the joint takes m g r. 0 turns freely. Wake the bodies
      // after lowering it, as what it held up may sleep
      fp64 friction;
      // rad/s: how fast the friction turns a hinge instead of holding it still, B against A about
      // the axis: a motor, and the friction the most torque it has. It keeps its bodies awake for
      // as long as it has torque left; wake them after changing it
      fp64 motor_speed;
      // Above 0 the friction turns the joint, a hinge or a ball, to its target and holds it there,
      // up to 0.01 radians off under its whole torque. It goes the faster the further it has left,
      // and closes all but about a third of that in this time, s; motor_speed, unless 0, is then
      // the fastest it goes.
      //
      // As the most torque it has, the friction must be enough for the load and to stop in that
      // time, or it swings past. Below 0.1 s, long chains of joints may keep swinging at 60 Hz.
      // Wake the bodies after changing the target
      fp64          target_time;
      fp64          target_angle; // a hinge's, radians: the shorter way, or within its limits
      quat          target_pose;  // a ball's: B's rotation in A's frame, at first as when made
      joint_impulse impulse;
      uint32        generation; // the slot's (joint_id)
      bool          used;       // false in a free slot
    };

    constexpr uint32 no_contact = 0xFFFFFFFFu;
    constexpr uint32 no_body    = 0xFFFFFFFFu; // in place of a slot
    constexpr uint32 no_island  = 0xFFFFFFFFu;
    constexpr uint8  no_point   = 0xFF;

    // A contact is two bodies that touch, or are close enough to within the next step
    // (find_contacts, contacts.h). What there is to know about one is split by who needs it, so
    // that each part of a step reads only its own.

    // Which bodies, and what contact of the search before it continues. Bodies of several parts
    // have a contact for each two parts that touch.
    struct contact_key {
      uint32 a, b;                       // the bodies' slots, a below b
      uint32 generation_a, generation_b; // and which bodies had them
      uint16 part_a, part_b;             // which part of each; 0 for a body of one shape
      // the contact of last_contacts that this one continues, or no_contact; and the point there
      // that each point continues, or no_point. With from_resting it is one of world::resting
      uint32 from;
      uint8  from_point[geometric::manifold_point_room];
      bool   from_resting;
      uint8  count; // points, 1 to manifold_point_room; a caller may set 0, for it not to push
    };

    // Where they touch, in the world.
    struct contact_manifold {
      vec3                      normal; // from B to A
      geometric::manifold_point points[geometric::manifold_point_room];
    };

    // The same on the bodies.
    struct contact_anchors {
      vec3 local_a[geometric::manifold_point_room]; // the points in A's own frame
      vec3 local_b[geometric::manifold_point_room]; // and in B's
      vec3 normal_b;                                // the normal in B's frame
    };

    // What the contact gave body A over the last step, in N s and N m s, as the next step starts
    // from it; B got the opposite.
    struct contact_impulse {
      fp64 normal[geometric::manifold_point_room]; // per point along the normal, 0 or more
      vec3 friction;                               // at the contact's centre, a world vector
      fp64 twist;                                  // about the normal
      vec3 rolling;                                // across the normal, a world vector
    };

    // How hard the bodies met, per point: what a caller reads for sounds and damage.
    struct contact_blow {
      fp64 given[geometric::manifold_point_room]; // all that it gave, a bounce too, N s
      // how fast they closed there along the normal when the contact was found, before the solver
      // stopped them, m/s; below 0 they parted
      fp64 closing[geometric::manifold_point_room];
    };

    // While one of the bodies sleeps and the other doesn't, how they touched as it fell asleep: the
    // middle of the points, in the frame of each, and the force between them, N: the largest since
    // both have been slow for long enough to sleep. The forces in a heap wander though nothing
    // moves, and what one has borne needn't wake it. A contact that came later has no force. While
    // both sleep the force stays; while both are awake it is below 0, the largest so far negated.
    struct contact_sleep {
      vec3f  middle; // in the sleeper's frame
      vec3f  under;  // and in the other's: where that part of it is now tells how far it moved
      fp64   force;
      uint32 slot; // the sleeper whose frame the middle is in; no_island without
    };

    // One contact whole.
    struct contact_pair {
      contact_key                 key;
      contact_manifold            m;
      geometric::manifold_history h; // for the next search's manifold
      contact_anchors             anchors;
      contact_impulse             impulse;
      contact_blow                blow;
      contact_sleep               sleep;
    };

    // What find_hits (hits.h) goes by, for its searches to read no more than this of most contacts:
    // rounded, and with what the step before had of the same blow.
    struct contact_hit {
      fp32 speed;   // m/s, that the fastest point which pushed closed with; below 0 if none did
      fp32 impulse; // N s
    };

    // The contacts of one search, sorted by a, then b, then their parts: contact i has place i in
    // every array.
    struct contact_set {
      contact_key                 *keys;
      contact_manifold            *manifolds;
      geometric::manifold_history *histories; // for the next search's manifolds
      contact_anchors             *anchors;
      contact_impulse             *impulses;
      contact_blow                *blows;
      contact_sleep               *sleeps;
      // by speed; empty until a solver has stored what the contacts gave
      col::scan_array<contact_hit> hits;
      uint32                       count;
      uint32                       room;  // how many the arrays hold
      usize                        bytes; // that they take in the arena
      mem::arena_ref               arena; // what they lie in
      fp64                         reach; // how far apart points may be (contact_options)
    };

    // Contact i whole, for a look at a few. A loop over all should read the arrays it needs.
    contact_pair contact_at( const contact_set &s, uint32 i );

    // The contacts of sleeping bodies with each other and with static ones, as they were when the
    // bodies fell asleep. Nothing about them changes, so no search computes them again until one of
    // the bodies wakes: they are then found anew, and continue these.
    struct resting_contact {
      uint32 next[2]; // the next one of body a that is held here, and of body b
      // the search that set it aside, its place among that one's last_contacts, and the next one
      // that the same search set aside
      uint64       search;
      uint32       place, later;
      bool         held; // false in a free place
      contact_pair contact;
    };

    struct resting_set {
      resting_contact *items;  // in no order
      uint32           count;  // places used at some time, free ones included
      uint32           held;   // contacts there are
      uint32           spare;  // the first free place, or no_contact; the next is in next[0]
      uint32           latest; // the first that the latest search set aside, or no_contact
      uint32          *first;  // per slot: a sleeping body's first contact, or no_contact
      mem::arena_ref   arena;  // what items lies in
    };

    // The slots that a step looks at, so that it needn't go through all bodies. What moves is
    // always among them. Others are for a while: what was added, put to sleep, woken or removed
    // since the last step, and what something that moves touches.
    struct active_slots {
      uint32 *slots; // `sorted` of them rising, then the latest
      uint32  count;
      uint32  sorted;
      uint8  *listed; // per slot, whether it is among them
    };

    constexpr fp64 unbounded = std::numeric_limits<fp64>::infinity();

    // The bodies that are frozen (borders.h), and for a while some that were removed.
    struct frozen_slots {
      uint32 *slots;
      uint32  count;
    };

    // Bodies and joints, in memory taken once from the caller's arena by make_world. A plain
    // struct: to go through all bodies, look at bodies[0 .. body_count) and skip those not used.
    //
    // It points only into its arenas and at the shapes' hulls, so a world in a mem::region can be
    // dumped and restored if its hulls lie in the region too (layout_fingerprint, layout.h).
    // Worlds share nothing, so separate ones can be used by separate threads. A world can be moved
    // but not copied, and holds references to its arenas, which must stay where they are.
    struct world {
      body  *bodies;
      uint32 body_count; // slots used at some time, free ones included
      uint32 body_capacity;
      joint *joints;
      uint32 joint_count; // as body_count
      uint32 joint_capacity;
      vec3   gravity;               // m/s^2; ( 0, -10, 0 ) from make_world
      fp64   restitution_threshold; // m/s, below which nothing bounces; 1 from make_world
      // the free slots below the counts, the last freed at the end, which is the next one taken
      uint32 *free_bodies;
      uint32  free_body_count;
      uint32 *free_joints;
      uint32  free_joint_count;
      // the latest search's (contacts.h), and the one's before it, which they continue; without
      // those in resting
      contact_set  contacts, last_contacts;
      resting_set  resting;  // the contacts of sleeping bodies, which are in neither
      active_slots active;   // kept by the functions here
      uint64       searches; // how many there were: tells AVBD whether it was away (avbd.h)
      // how many joints each pair of bodies with any has, by the lower slot in the high half and
      // the other in the low half: they don't collide
      col::fixed_unstable_map<uint64, uint32> joined;
      fp64        gentle_speed; // sleep_options', as the latest step had it: 0 until then
      broad_phase broad;        // kept by the functions here (broad_phase.h)
      // The part of the world that is loaded, to be changed between steps: what reaches outside is
      // frozen (borders.h). From -unbounded to unbounded at first, which freezes nothing.
      geometric::axis_box loaded;
      frozen_slots        frozen; // kept by freeze_outside
      // all that move_origin has added to the positions since make_world: a position less this is
      // the same place whenever it was read
      vec3 shifted;
    };

    // An empty world with room for `bodies` bodies and `joints` joints. Takes from the arena
    // sizeof( body ) + 17 bytes per body, sizeof( joint ) + 4 per joint and 20 for each of the 4/3
    // to 8/3 slots per joint of `joined`, and the broad phase's 486 per body and 8 for each of its
    // pairs_per_body: 1,527 bytes per body, or 913 without a broad phase, and at most 633 per
    // joint, with under 300 more in all.
    //
    // The contacts lie in two arenas that take turns, since each search reads the last one's. Give
    // them arenas of their own, growing ones as the number of contacts has no limit: nothing else
    // may push to them while the world lives. Each has room for 5/4 of the most pairs that a search
    // was given, sizeof( contact_pair ) and 9 bytes each, about 2.1 KB, of which it touches what
    // the contacts use. `resting` holds those of sleeping bodies in the same way, sizeof(
    // resting_contact ) each and slightly more than that; it keeps its size when they wake, for the
    // next ones.
    world make_world(
      uint32 bodies, uint32 joints, mem::arena_ref memory, mem::arena_ref contacts_a,
      mem::arena_ref contacts_b, mem::arena_ref resting,
      const broad_phase_options &o = broad_phase_options()
    );

    // A body to add. What has a value here can be left out.
    struct new_body {
      geometric::shape shape;   // where it is placed too
      fp64             density; // kg/m^3 for lengths in m, 0 for a static body
      // its volume and its inertia per unit density, or nullptr for the shape's own; see add_body
      const geometric::mass_properties *mass             = nullptr;
      vec3                              velocity         = vec3( 0, 0, 0 );
      vec3                              angular_velocity = vec3( 0, 0, 0 );
      fp64                              friction         = 0.6; // as body's, and these two
      fp64                              restitution      = 0;
      fp64                              rolling          = 0;
      // in place of the shape's core: the body is of these parts, placed where the shape is
      const geometric::combined_shape *combined = nullptr;
    };

    // Adds a body of the shape at the shape's placement, at rest, with friction 0.6,
    // restitution 0 and no rolling resistance. density is in kg/m^3 for lengths in m; at 0 the body
    // is static, and so is one whose shape has no volume, whatever its density.
    //
    // The shape's centre of mass must be at its core's origin, as the generators and hull builders
    // put it. Rounding a lopsided hull moves it; hull_rounded_copy (hull.h) moves it back.
    //
    // A full world is reported through STYX_MEM_FAIL, then abort, as a full arena is. Scratch is
    // given back. A hull takes about 210 bytes per vertex of it, and the broad phase, which now and
    // then makes a tree anew, up to 32 per body in the world.
    //
    // The mass and inertia are the shape's own times the density. A rounded hull's inertia is an
    // estimate, off by about 0.5% with a radius of 5% of its reach
    // (geometric::shape_mass_estimate).
    body_id add_body( world &w, const geometric::shape &s, fp64 density, mem::arena_ref scratch );

    // The same with the shape's volume and inertia per unit density given, such as the exact ones
    // of a rounded hull (geometric::shape_mass_properties), worked out once for all the bodies of
    // that hull and radius. They can be any others too: `volume` times the density is the mass, and
    // `centre` isn't read.
    body_id add_body(
      world &w, const geometric::shape &s, const geometric::mass_properties &m, fp64 density,
      mem::arena_ref scratch
    );
    body_id add_body( world &w, const new_body &b, mem::arena_ref scratch );

    // One body of several parts (geometric::make_combined), which it borrows as it does a hull.
    // Its mass is the parts' times the density: when they were combined with densities of their
    // own, in kg/m^3, that is 1.
    body_id add_body(
      world &w, const geometric::combined_placed &c, fp64 density, mem::arena_ref scratch
    );

    // The same for many bodies at once, such as the pieces of one that broke or a new part of the
    // world: they get the slots that add_body would give them in the same order, and the world
    // goes on the same. Their ids go to `ids`, one for each, unless that is nullptr.
    //
    // When they are more than about half of what the world holds, their tree of boxes is made once
    // with all of them in it: about 0.26 us each for hulls, against 0.4 one by one. Fewer take as
    // long as one by one. `threads`, the calling thread's worker in a pool, shares the work from 64
    // bodies on: 0.1 us each on 8 threads when they are many, 0.3 when they are few in a large
    // world, where finding each its place in the tree is left to one thread.
    //
    // Scratch holds up to 12 bytes per new body, and up to 64 per body in the world where the tree
    // is made anew, and is given back.
    void add_bodies(
      world &w, const new_body *bodies, uint32 count, body_id *ids, mem::arena_ref scratch,
      thr::worker *threads = nullptr
    );

    // Removes the body and every joint to it, and wakes the bodies it was joined to or touched in
    // the last search. False for a stale id, which changes nothing. Looks at all the world's joints
    // and contacts: for many bodies, call remove_bodies.
    bool remove_body( world &w, body_id id );

    // The same for many bodies at once, which looks at all joints and contacts only once. Returns
    // how many were removed; stale ids and those given twice change nothing. Scratch holds 1 byte
    // per body in the world and is given back.
    uint32 remove_bodies( world &w, const body_id *ids, uint32 count, mem::arena_ref scratch );

    // The body, or nullptr for a stale id. The pointer stays valid until the body is removed.
    body       *find_body( world &w, body_id id );
    const body *find_body( const world &w, body_id id );

    // Call this before you change the pose, velocity, mass or shape of a body that sleeps or is
    // static. Steps don't look at those by themselves, and would leave the body where it was to
    // everything that searches for it (find_unreported finds a forgotten call). One that is awake
    // needs no call.
    //
    // A sleeping body wakes, and at the next step those that it fell asleep with or is joined to
    // (sleep.h), and others that lie against it once that changes. One that is awake stays so for a
    // while yet. A frozen one stays as it is (borders.h). What rests on a static body sleeps on:
    // wake that too when you move the ground away. False for a stale id.
    bool wake( world &w, body_id id );

    // For debugging: the first slot whose body was changed while it slept or was static without a
    // call to wake, or no_body. Ask before a step. Looks at every body. Without a broad phase only
    // a mass given to a static body needs the call, and only that is found.
    uint32 find_unreported( const world &w );

    // The id of the body in a slot in use, as joints name their bodies.
    body_id id_of_body( const world &w, uint32 slot );

    // Adds `by` to the position of everything in the world: bodies, boxes, contact points and
    // w.loaded. Nothing wakes, and the next step goes on as if nothing had happened, but for the
    // rounding of positions. In a world so large that far out they get coarse, keeps those near
    // the player short: move_grid (grid.h) does it. 0.02 to 0.06 us per body.
    void move_origin( world &w, const vec3 &by );

    // Tells the broad phase where the bodies are now, for the searches in queries.h. Needed after
    // changing a body's position, rotation, core or inverse mass, or calling a solver by itself;
    // step, add_body, remove_body and find_pairs see to it themselves. Looks at the
    // bodies that move and those that wake was called for. Scratch holds 17 bytes per body, or up
    // to 49 when many are new, and is given back.
    //
    // With `threads`, the calling thread's worker in a pool, the pool's threads share the look at
    // the bodies. All that follows is the same to the bit.
    void update_boxes( world &w, mem::arena_ref scratch, thr::worker *threads = nullptr );

    // How many shapes the body has: 1, or its parts.
    uint32 part_count( const body &b );
    // One of the body's shapes where it is now. One without parts has only the first.
    geometric::shape shape_of( const body &b, uint32 part = 0 );

    // Whether nothing ever moves the body: it has no mass, and isn't merely asleep.
    bool is_static( const body &b );
  } // namespace physics
} // namespace styx

#if defined( _MSC_VER )
#pragma warning( pop )
#endif

#include "world.inl"
