#pragma once

#include "../threads/pool.h"
#include "world.h"

#if defined( _MSC_VER )
// MSVC warns of the padding that vec3's alignment gives the memory's structs.
#pragma warning( push )
#pragma warning( disable : 4324 )
#endif

namespace styx {
  namespace physics {
    // What AVBD was tuned with. Few have a reason to change these.
    //
    // Every row of a contact has a stiffness of its own, which grows while the row is off, and the
    // force found so far, which carries over to the next step. Masses are the bodies' own as the
    // row sees them, over the step squared, shared out over the bodies that the body touches, and
    // evenly over the contacts with each: two of many parts are as stiff against each other as two
    // of one part.
    struct avbd_tuning {
      // The shares of an overlap, and of how far a contact has slid, that a step leaves for later
      // ones. Correcting more at once keeps leaning piles swaying. For a step of 1/60 s; a shorter
      // one leaves more, so that the same is left after the same time. Longer ones don't leave
      // less, which would make tall piles fall over.
      fp64 overlap_left = 0.95;
      fp64 slip_left    = 0.95;
      // The share of the last step's force that a step starts with, above 0. With more than 0.91 a
      // tall pile sways further each time until it slips, so shorter steps don't keep more.
      fp64 force_kept = 0.8514;
      // The stiffnesses: where a contact's normal starts, as a multiple of the mass (friction
      // starts at 1), how much of that they grow by per metre of error and iteration, friction's
      // share of the growth, and the most they reach.
      fp64 normal_start  = 10;
      fp64 ramp          = 1000;
      fp64 friction_ramp = 0.2;
      fp64 most          = 1e6;
      fp64 normal_fade = 0.001; // the share of a normal's that fades per step, for each iteration;
                                // less in a step shorter than 1/60 s, by its length
      // Beside a body that sleeps the start may rise no more than by this share per step; less in a
      // shorter one, too. A sleeper is static, so when a light one falls asleep under a heavy one,
      // the start is all at once that of the heavy one's mass. The overlap that carried it would
      // then throw it off. Much faster is felt as a push, and wakes the sleeper again.
      fp64 asleep_growth = 0.03;
      // A body whose contacts pushed it less than this share of gravity in the last step (of 10
      // m/s^2 in a world without any) isn't carried by them. If all that it touches is lighter,
      // each then gets a stiffness by its own mass and not the body's. That would push the body
      // far harder than the light one, until the iterations converge, and so away from it. It is
      // wholly so at half the share, and fades out from there. A body that rests on lighter ones
      // needs its own stiffness. 0 never does it.
      fp64 carried_from = 0.25;
      // m/s: in the step where a contact closes faster than this, a body's stiffness is shared out
      // evenly, else lighter neighbours get less of it. The bodies that touch it, straight or
      // through others, then take more passes (avbd_options).
      fp64 impact_speed = 0.5;
      // m/s: a contact that slides slower than this holds as hard as the larger of this step's push
      // and the last one's allows, which steadies heavy loads that few iterations don't carry
      // whole. From twice this speed it goes by this step's push alone: under a body that slides
      // and tumbles the push comes and goes, and the larger of two would brake it too much.
      fp64 slide_speed = 0.1;
      // In a step with a hit, how many times stiffer one side of the pair's normals may be before
      // both sides are drawn towards the same stiffness, and from where they have it. Until the
      // iterations converge the stiffer side is pushed harder than the other, so a ball that hits
      // a wall of far lighter bricks would lose its momentum without giving it to them.
      fp64 uneven_from = 4;
      fp64 uneven_all  = 16;
      // Where the iterations of such a step still pushed two moving bodies' sides of a contact
      // unequally, by more than uneven_push m/s^2 of the heavier one's speed, the bodies on it get
      // their velocities anew from one push per contact, equal and opposite, in uneven_passes
      // passes over those contacts. So does a body that goes further than its own size in the step
      // and whose move is off by as much from what its contacts push it with. 0 passes leave the
      // velocities as the moves gave them. Where nothing hit, the few bodies of a group that speeds
      // up or slows down do from uneven_calm on, 0 never: a plank tipping over an edge under a
      // crate, say. Much less keeps heaps from coming to rest.
      fp64   uneven_push   = 20;
      fp64   uneven_calm   = 1;
      uint32 uneven_passes = 4;
      // The share of an overlap that is taken away before the solve by moving the bodies apart,
      // which gives them no speed. The part that holds a resting body's weight stays.
      fp64 push_apart = 0.95;
      // Joints: the share of an error that a step leaves for later ones, and the share of their
      // stiffnesses that a step keeps. Joined bodies that touch something have joint_closed of
      // their joints' errors taken away before the solve instead, along with their overlaps, in at
      // most joint_passes passes over them; mostly one does it, but a ring of joints takes many.
      fp64   joint_left   = 0.8;
      fp64   joint_kept   = 0.99;
      fp64   joint_closed = 0.95;
      uint32 joint_passes = 20;
      // Where the stiffnesses that hold a joint's anchors together start, as a multiple of the
      // mass. They grow with the gap, a few mm at most, so from 1 a level chain, which pulls with
      // many times its links' weight, falls freely for ten steps and stays stretched. They can
      // start this high as all that joints hold together is solved at once. Joints with a limit
      // start at 1: limbs that push off are flung about otherwise.
      fp64 joint_start = 1000;
      // Where a tree of joints is hit, by a contact or a limit that closes faster than
      // impact_speed, the passes over its contacts, joints and limits that take the impact's speed
      // before the step; 1 or more.
      uint32 impact_passes = 4;
      // How much of its speed's energy a chain that swings freely may get back for what a step
      // lost in its first step. In the others it gets all of it back.
      fp64   energy_back        = 0.2;
      uint32 restitution_passes = 2; // over the contacts, for bounces that pass through a pile
    };

    struct avbd_options {
      // The most times the bodies are gone through, 1 or more; the step's time grows with it.
      uint32 iterations = 6;
      // m: bodies that touch each other, straight or through others, are done early once an
      // iteration moved none of them further than this, a turn counted at the body's bound. 0
      // always takes them all. For a step of 1/60 s; less in a shorter one, by its length squared,
      // as what a force moves a body by.
      fp64 stop_at = 1e-5;
      // How many times an iteration goes through such bodies in a step where some of them hit each
      // other (avbd_tuning's impact_speed), before it raises the forces; 1 or more. A pile's weight
      // starts from the last step's forces, but a hit has all its way to pass in one step, and what
      // hasn't got through when the iterations end is lost. More iterations instead would raise
      // forces that the bodies haven't answered to yet, far past what the hit needs and back to
      // none, and friction with them.
      uint32 hit_passes = 3;
      // The same two for joined bodies that touch nothing, and have no limit, spring or friction.
      // They take at most `iterations` too, and 1 or more. The length is the same in shorter steps:
      // taken down as stop_at is, it cost a tenth to a quarter more, and only gaps that were well
      // under a millimetre already got smaller. The chains kept no more of their energy.
      uint32 free_iterations = 6;
      fp64   free_stop_at    = 5e-4;
      // How many bodies are solved at once, 4 or 8. 8 needs the v4 level (AVX-512), and is 4 at the
      // others. Results differ between the two by rounding.
      uint32      lanes = 4;
      avbd_tuning tuning;
    };

    // ---- What AVBD remembers from step to step ----

    struct avbd_point_memory {
      fp64 lambda_n;   // the force along the normal, 0 or less, that the next step starts from
      fp64 push;       // the whole of it at the step's end, 0 or more
      fp64 penalty[2]; // A's stiffness and B's; 0 before the point's first step
    };

    struct avbd_friction_memory {
      // the forces, as world vectors where they lie across the normal, and the twist about it
      vec3 lambda_t, lambda_r;
      fp64 lambda_w;
      fp64 penalty[2][3]; // per side, the two tangents' and the twist's
      fp64 rolling_penalty[2][2];
      // how far A has moved against B while the friction held: the slide and the roll as world
      // vectors across the normal, and the twist about it, radians
      vec3 slid, rolled;
      fp64 twisted;
    };

    struct avbd_contact_memory {
      avbd_point_memory    point[geometric::manifold_point_room];
      avbd_friction_memory friction;
      uint64               search; // the world's count of searches when it was last stepped
    };

    struct avbd_joint_memory {
      // the multipliers and each side's stiffnesses: the anchors' along x, y and z, a hinge's two
      // axes', the angle's limit and the tilt's
      fp64   lambda[7];
      fp64   penalty[2][7];
      fp64   side;   // the limit that was held: 1 the lower, -1 the upper, 0 none
      uint64 search; // as the contact's
      // The friction's torque, a world vector, and its stiffnesses, a hinge's first about its axis;
      // and while it holds, the rotation of B in A's frame that it holds.
      vec3   friction;
      quat   held;
      fp64   friction_penalty[2][3];
      uint32 generation; // of the joint it was
      bool   holds;
    };

    struct avbd_body_memory {
      vec3   previous_velocity, previous_angular; // as the last step began
      vec3   last_moved, last_turned;             // in the last step, for BDF2
      vec3   left_velocity, left_angular;         // as the last step left them
      fp64   owed;                                // energy that its free chain is to get back
      uint64 search;                              // as the contact's
      uint32 generation;                          // of the body it was
      uint32 taken;                               // the last step's iterations, on joints only
      bool   has_last; // whether last_moved is one that BDF2 may go on from
    };

    struct avbd_contact_set {
      avbd_contact_memory *items; // one per contact of the world, in its order
      uint32               count;
      mem::arena_ref       arena; // what items lies in
    };

    // The memory for one world. A plain struct that points only into its arenas, so one in a
    // mem::region is dumped and restored with its world. It can be moved but not copied.
    struct avbd_state {
      avbd_body_memory  *bodies; // by slot, with room for the world's body_capacity
      avbd_joint_memory *joints; // and for its joint_capacity
      uint64             search; // the search whose contacts it holds
      fp64               step;   // the last step's length, s
      avbd_contact_set   contacts, spare;
      avbd_contact_set   resting; // of sleeping bodies, in the places of world::resting
    };

    // The memory for w, which must be the world it is used with. Takes sizeof( avbd_body_memory )
    // per body there is room for, 224 bytes, and sizeof( avbd_joint_memory ) per joint, 320, from
    // the first arena. The contacts lie in the next two by turns, sizeof( avbd_contact_memory )
    // each, about 0.5 KB, and those of sleeping bodies in the last: give them arenas of their own,
    // as make_world's.
    avbd_state make_avbd_state(
      const world &w, mem::arena_ref memory, mem::arena_ref contacts_a, mem::arena_ref contacts_b,
      mem::arena_ref resting
    );

    // Moves the world's bodies by dt seconds, above 0, with the contacts that find_contacts found
    // where they are now (contacts.h). Search once before every step.
    //
    // It changes the bodies' poses and velocities, and the contacts' and joints' impulses. Static
    // and sleeping bodies stay where they are, and contacts between two such keep the impulses they
    // had. Nothing wakes or falls asleep here (sleep.h).
    //
    // It may take turns with soft_step from one step to the next, in either direction: the state
    // notices that it was away, and starts from the impulses the other left.
    //
    // This is Augmented Vertex Block Descent (ATTRIBUTIONS.md): one implicit step for the whole of
    // dt, found by moving each body in turn to where the forces on it balance. It holds up large
    // differences in mass better than the soft step. Bodies that touch only each other keep the
    // momentum they have together, to rounding. Bodies on joints are solved together, a whole
    // chain at a time, and one that swings freely keeps its energy.
    //
    // The result depends only on the world, the state and the options, not on addresses or on what
    // scratch held. Meanwhile scratch holds about 340 bytes per body, twice that
    // where some float free and touch, 2.7 KB per contact of four points between two bodies that
    // move, 2.1 KB more where one of them is on a joint, and 2.5 KB per joint. Bodies whose joints
    // or contacts make loops take more: 1 KB per link in a ring, and up to the square of the bodies
    // held together where many touch, 288 bytes for every two. In a step where a joined body is
    // hit, 1.5 KB more per joint and per contact of joined bodies. In one where the iterations left
    // uneven pushes, 78 bytes more per body, and 2.4 KB per contact of such. It is given back.
    //
    // With `threads`, the calling thread's worker in a pool, the pool's threads share the work: the
    // bodies one colour at a time, a colour being bodies that don't touch, and most loops before
    // and after. The result is the same to the bit, with any number of threads.
    void avbd_step(
      world &w, avbd_state &state, fp64 dt, const avbd_options &o, mem::arena_ref scratch,
      thr::worker *threads = nullptr
    );
  } // namespace physics
} // namespace styx

#include "avbd.inl"

#if defined( _MSC_VER )
#pragma warning( pop )
#endif
