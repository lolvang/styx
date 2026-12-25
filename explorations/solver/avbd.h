#pragma once
#include "soft_step.h"
#include "wide.h"
// AVBD (solver plan, step 3; plan 3-avbd.md): one implicit Euler step per frame, minimised one
// body at a time. Each body takes a Newton step on its 6x6 system: the inertial term pulls it
// towards its predicted pose, and each row touching it adds an augmented Lagrangian energy whose
// stiffness ramps up while the row is violated. After each sweep over the bodies, the rows'
// multipliers and stiffnesses are updated (the dual pass). Bodies are coloured so that no two of
// one colour share a row, and swept colour by colour (single-threaded, in the order a parallel
// sweep would take).
//
// The rows: a contact point is three (the normal, pushing only, and two tangents whose combined
// force is held to the friction cone), or with friction per manifold a pair's points, friction and
// rolling resistance are one record (avbd_contact); a ball joint is three on the difference of its
// anchors.
// Contacts are linearised once per step from the step's start (anchors and normal fixed); joints
// are evaluated at the bodies' current poses.

namespace solver {
  // The parameter sets of plan 3-avbd.md, 0.6: the paper's, the 3D demo's, and one derived from
  // each row's effective mass over h^2.
  enum avbd_params : uint32 {
    avbd_params_paper   = 0,
    avbd_params_demo    = 1,
    avbd_params_derived = 2,
  };

  // The projection of overlaps before the solve (project.h).
  struct project_options {
    bool enabled = true;
    // the overlap left (the contacts' slop is added): what the solver's own correction handles
    fp64 keep = 0;
    // the share of the overlap past keep moved, below 1 so a contact stays a contact and the
    // solver still sees it (the owner's way from an earlier engine)
    fp64 share = 0.95;
    // leave the overlap that holds a contact's load, as much as the solver says for the point's
    // last force and stiffness (held_overlap in avbd.h): it stands in for the share of the force
    // not carried over, and without it a resting pile falls again every step. Not for bodies on
    // joints: it left their gaps as they were, and a pile on hinges gained twice the energy
    bool hold = true;
    // take back the speed gravity added over the distance moved: a body that fell d into
    // another spent about d / |v| inside it (at most a step) and gained g t, which a bounce would
    // return as height
    bool speed = true;
    // the most passes over the contacts and joints of jointed bodies, stopping early once all are
    // within a tenth of a millimetre; 0 projects them as loose bodies, which opens the joints
    uint32 joint_passes = 20;
    // a joint tree with no contact and no loop solved whole, in place of the passes
    bool joint_trees = true;
    // the share of a joint's own error (its gap, a hinge's axes apart) projected away too, in
    // trees that touch something or have a limit or a spring; the solve then leaves the rest
    // alone (avbd_solve's joints_projected). 0 leaves joint errors to the solve
    fp64 joint_share = 0.95;
  };

  struct avbd_options {
    avbd_params params = avbd_params_derived;
    // how many bodies of one colour are solved at once, in SIMD lanes (avbd_wide.h): 0 for one at a
    // time, 4, or 8 at AVX-512. Bodies on joints always go one at a time, and so do all with a
    // friction cone per point or post stabilised
    uint32 lanes = 4;
    // the most a group of bodies takes (stop_at): about the time of 9 of the soft step's substeps
    // (README, "Three levels of cost")
    uint32 iterations = 6;
    // stop a group of bodies that touch or are joined before its last iteration, once a sweep moved
    // none of them by more than this (a turn counted at the body's bound), m; 0 never stops. Each
    // group stops by itself, so a box alone doesn't take the iterations of the pile beside it.
    // Tight on purpose: a pile rests at another height at each count, so one that stops at
    // another iteration every step jitters
    fp64 stop_at = 1e-5;
    // BDF2 in place of implicit Euler: the inertial target from the last two steps and the step
    // weighted as 2h/3, the velocity (3 dx_now - dx_last) / 2h; second order, so it damps a
    // motion by (w h)^2 rather than w h
    bool bdf2 = false;
    // solve each joint tree (bodies joined by ball joints and hinges) as one block per iteration:
    // one Newton step over all its bodies together, exact along the tree in linear time (leaves
    // eliminated towards the root, then back), rather than body by body
    bool tree_solve = true;
    // implicit midpoint for bodies moving smoothly: the solve finds the pose at the step's middle
    // (implicit Euler over h/2, rows evaluated there), then the step's end is twice as far and
    // the velocity 4 moved / h - v. No numerical damping for linear motion. Every body joined to
    // a contact or an active limit, through any chain of rows, takes implicit Euler, since a row
    // between a midpoint body and an end-of-step body would compare two different times.
    bool midpoint = false;
    // SHAKE-style joints: a ball joint's and a hinge's Jacobians (the force's direction) stay as
    // at the step's start, while their values follow the bodies; the force acts along the old
    // direction and closes the joint at the step's end, which keeps the swing's energy where
    // the direction at the end damps it
    bool shake = false;
    // with shake: the direction from the average of the joint's vectors (arms, axes) at the
    // step's start and as they stand (Gonzalez's discrete gradient), which can always close the
    // joint and keeps a distance's energy exactly
    bool shake_average = false;
    // trapezoidal velocities for bodies moving smoothly (the same bodies midpoint would take):
    // the solve finds the step's end with x1 = x0 + h (v0 + v1) / 2, so its target is
    // x + h v + h^2 g / 2 and its mass term 2 / h^2, and v1 = 2 (x1 - x0) / h - v0. With
    // shake_average this is the energy-momentum scheme (Simo and Gonzalez).
    bool trapezoid = false;
    // the theta-method's beta for trapezoid: x1 = x0 + h ((1 - beta) v0 + beta v1), so the
    // target is x + h v + beta h^2 g, the mass term 1 / (beta h^2) and v1 = (x1 - x0 - h (1 -
    // beta) v0) / (beta h). 1/2 is the trapezoid (no damping), 1 implicit Euler; a little above
    // 1/2 damps fast motion and barely touches slow motion.
    fp64 theta_beta = 0.5;
    // energy restoration (after Dinev, Liu and Kavan 2018): each group of bodies joined only by
    // ball joints and hinges, with no contact, active limit or spring, should keep its energy
    // (kinetic plus gravity's potential); after the step its velocities are scaled so it does,
    // giving or taking at most this share of the group's kinetic energy per step, or all of it
    // when the group stepped by BDF2. 0 turns it off. A body without a joint is left alone.
    fp64 restore = 0.2;
    // the iterations of a free joint tree, 0 for no difference: bodies joined only by ball joints
    // and hinges with no contact, active limit or spring this step (the groups restoration keeps
    // the energy of) step by BDF2 and are solved as one block (tree_solve), this many times,
    // while the rest of the world takes all its iterations. BDF2 starts one free step after a
    // touch, since its past must not reach across an impact.
    uint32 free_iterations = 6;
    // stop_at for the free trees: looser, as a chain needs its iterations in the few steps where
    // it whips round, and at 0.01 mm a swinging one never stops. At 1 mm a hit now and then opens
    // a gap of 30 mm (README, "More iterations for free joint trees")
    fp64 free_stop_at = 5e-4;
    // with tree_solve: a joint tree that touches something steps by BDF2 too, except around an
    // impact (a contact that closes this step at more than impact_speed, or a hinge's active
    // limit), where the whole tree takes implicit Euler and BDF2 starts over
    bool touch_bdf2   = true;
    fp64 impact_speed = 0.5; // m/s
    // the predicted angular velocity from Box3D's implicit gyroscopic step (for bodies far
    // enough from isotropic, as the soft step), not the angular velocity as it is
    bool gyroscopic = true;
    // rotations stepped by the exact exponential and differenced by the exact logarithm, not
    // the paper's first-order forms
    bool exact_rotation = true;
    // restitution as a pass after the solve, as the soft step's (Box2D's): points that approached
    // faster than the threshold and pushed get their bounce back
    bool restitution = true;
    // bodies touching a static body swept last
    bool statics_last = true;
    // friction per manifold (two tangents at the friction centre and a twist row, Box3D's), not
    // a cone per point
    bool friction_per_manifold = true;
    // friction per manifold: how fast its stiffnesses ramp up with the error, as a share of the
    // other rows' ramp; at 0 they stay at their start and only the multipliers build up. The ramp
    // feeds the sway of a pile that leans: the more it moves the stiffer the pull back to where
    // the pair stuck, and past about twice the start that pull makes the sway grow. At 0.2 it
    // takes a far larger lean than at 1; none at all brakes tipping boxes and lets tall piles fall
    // at 2 iterations
    fp64 friction_ramp = 0.2;
    // friction per manifold: a sticking pair keeps last step's anchors (its offset and its arms)
    // only while both are within this of the friction centre; a rolling body's anchors turn away
    // from the contact, so it is released (0 always keeps them), m
    fp64 stick_reach = 0.01;
    // friction per manifold: how far a pair has slid, twisted and rolled while its friction holds
    // is remembered and pulled back, instead of the anchors (then stick_reach has no use). What the
    // warm start loses of a force is only won back by moving, so rows that forget the move creep
    // for as long as they carry a load
    bool slip_memory = true;
    // with friction per manifold, rolling resistance as the soft step's (its `rolling`, 0 there),
    // but with each point's lever at most rolling_reach, about a contact patch's size: a longer
    // one brakes a box tipping about its edge, and none at all there lets round hulls roll away
    fp64   rolling                = 0.5;
    fp64   rolling_reach          = 0.05; // m
    fp64   restitution_threshold  = 1;    // m/s
    uint32 restitution_iterations = 2;
    // steps per frame, for an experiment: the frame's contacts are reused by each, their
    // distances stale after the first, so only joint scenes are meaningful
    uint32 steps = 1;
    fp64   alpha = 0.95; // the share of the error at the step's start left for later
    // alpha's four jobs, each its own value (step 4's split); below 0 they take alpha: the share
    // of a contact's overlap, of a sticking point's slide, and of a joint's or hinge's error left
    // for later steps, and the share of last step's multipliers carried into this one
    // With overlaps projected apart before the step (project.h) a contact's carried force is
    // mostly the weight it holds. It also holds the push that corrected an error, though, and
    // carrying more than 0.91 lets a tall pile sway further each time until it slips (0.95 after
    // 20 s, 0.92 at 50 iterations).
    // The contact share is 0.95, not 0.9, for piles that lean by about 10 mm: correcting more of
    // the overlap a step kept them swaying. It doubles the overlap a load rests on (held_overlap)
    fp64 contact_alpha = 0.95, friction_alpha = -1, joint_alpha = 0.8, warm_alpha = 0.86;
    // true: the carried share by the iteration count, 1 - 1 / iterations, and warm_alpha the most
    // of it (below 0: no most). It carried 0.67 of a pile's weight at 3 iterations, and the pile
    // crept as it found the rest again every step. The weight not carried comes from the overlap
    // the projection leaves (held_overlap)
    bool warm_by_iterations = false;
    // the carried share for joints and hinges, apart from contacts' (below 0: as contacts'): with
    // overlaps projected apart a contact's carried force is mostly the weight it holds, while a
    // joint's still holds the correction of its gap
    fp64 joint_warm_alpha         = -1;
    bool joint_warm_by_iterations = true; // joints' share by 1 - 1 / iterations
    fp64 gamma                    = 0.99; // the decay of the carried multipliers and stiffnesses
    // contacts' stiffnesses decay by their own shares (below 0: as gamma's). A normal's by this for
    // each iteration, as it grows once an iteration but decays once a step: at gamma's 0.01 few
    // iterations left contacts soft, and tall and leaning piles fell. Much slower isn't safe
    // either: a straight pyramid then creeps sideways, faster and faster. 0.001 is gamma's at 10
    fp64 normal_fade   = 0.001;
    fp64 friction_fade = 0;   // friction's and rolling resistance's, a step; any lets heaps creep
    fp64 beta          = 1e5; // the stiffness ramp, per metre of error (paper, demo)
    fp64 penalty_min = 1, penalty_max = 1e10;
    // the derived set: start stiffness, ramp and cap as multiples of the row's effective mass
    // over h^2 (the ramp per metre of error); tuned on the stack and the mass ratios
    fp64 start_scale = 1, beta_scale = 1000, max_scale = 1e6;
    // the start of a contact's normal, in place of start_scale. From 1 a pile put down at rest sank
    // while its stiffnesses ramped up, the top of 20 rows by 95 mm at 4 iterations; from 10 it
    // sinks 62. Not higher, as boxes that should tip then fall too slowly at few iterations. Not
    // friction's too: from 3 boxes slide too far
    fp64 normal_start = 10;
    // the paper's zero-energy option: solve with alpha 1, then one pass with alpha 0 that moves
    // the bodies but not their velocities
    bool post_stabilise = false;
    // a point that stuck keeps its anchors (the paper's static friction); off for an experiment
    bool stick = true;
    // the derived set's stiffness per side of a row (each body's own effective mass, so a heavy
    // body sees a stiffness in its own units), one multiplier still per row: 0 off (the row's
    // effective mass for both), 1 by each side's mass, 2 by each side's mass over its row count,
    // and step 4's alternatives to the count: 3 over its neighbouring bodies, 4 over a share
    // weighted half by the rows' last multipliers and half by count, 5 the cap alone over the
    // row count, 6 as 3 with a neighbour lighter than the body counting only as much as it weighs
    // beside it: else a large body follows the errors of the small ones lying on it and trembles.
    // Not for a joint's neighbour, nor in the step of a hit (impact_speed): until the iterations
    // converge, a row's stiffer side is pushed harder than the other. A heavy link on a light
    // one gave its joint 5% of its stiffness, and hit a stack of boxes without moving it
    uint32 per_side = 6;
    // the overlap a contact keeps, as the soft step's
    fp64            slop = 0;
    project_options project;
  };

  // One of alpha's jobs: its own value, or alpha.
  inline fp64 alpha_or( fp64 own, const avbd_options &o ) { return own >= 0 ? own : o.alpha; }

  // The alphas of an iteration: with post_stabilise 1 for the iterations and 0 for the last pass,
  // else each job's own.
  struct row_alphas {
    fp64 contact, friction, joint;
  };

  inline row_alphas alphas_of( const avbd_options &o, bool stabilising_pass ) {
    if( o.post_stabilise ) {
      const fp64 a = stabilising_pass ? 0.0 : 1.0;
      return row_alphas{ a, a, a };
    }
    return row_alphas{
      alpha_or( o.contact_alpha, o ), alpha_or( o.friction_alpha, o ), alpha_or( o.joint_alpha, o )
    };
  }

  // The share of last step's multipliers a row starts with.
  inline fp64 warm_keep( const avbd_options &o, bool joint = false ) {
    if( joint && !o.post_stabilise ) {
      if( o.joint_warm_alpha >= 0 ) {
        return o.joint_warm_alpha * o.gamma;
      }
      if( o.joint_warm_by_iterations ) {
        return ( 1 - 1.0 / fp64( o.iterations > 0 ? o.iterations : 1 ) ) * o.gamma;
      }
    }
    if( o.post_stabilise ) {
      return o.gamma;
    }
    if( o.warm_by_iterations ) {
      const fp64 rule = 1 - 1.0 / fp64( o.iterations > 0 ? o.iterations : 1 );
      return ( o.warm_alpha >= 0 ? std::fmin( rule, o.warm_alpha ) : rule ) * o.gamma;
    }
    return alpha_or( o.warm_alpha, o ) * o.gamma;
  }

  // What is left of a contact's normal stiffness, and of its friction's, after a step's decay.
  inline fp64 normal_keep( const avbd_options &o ) {
    return o.normal_fade < 0 ? o.gamma : std::fmax( 1 - o.normal_fade * o.iterations, 0.0 );
  }
  inline fp64 friction_keep( const avbd_options &o ) {
    return o.friction_fade < 0 ? o.gamma : 1 - o.friction_fade;
  }

  // The overlap that holds a contact still, as a multiple of its force over its stiffness. A step
  // starts with the share warm_keep of the last force, and the rest must come from the stiffness
  // (decayed by normal_keep) times the share of the overlap a step corrects, 1 - contact_alpha:
  //   ( 1 - warm ) f = decay k ( 1 - contact_alpha ) overlap
  // Projected away (project.h), a resting pile falls again every step to rebuild it. 0 when the
  // solve corrects no overlap, as nothing would come from it.
  inline fp64 held_overlap( const avbd_options &o ) {
    const fp64 corrects = normal_keep( o ) * ( 1 - alphas_of( o, false ).contact );
    return corrects > 0 ? ( 1 - warm_keep( o ) ) / corrects : 0;
  }

  // One alpha for all four jobs, as before the split.
  inline void set_one_alpha( avbd_options &o, fp64 a ) {
    o.alpha                    = a;
    o.contact_alpha            = a;
    o.friction_alpha           = a;
    o.joint_alpha              = a;
    o.warm_alpha               = a;
    o.warm_by_iterations       = false;
    o.joint_warm_alpha         = -1;
    o.joint_warm_by_iterations = false;
    o.normal_fade              = -1;
    o.friction_fade            = -1;
  }

  // Sets the parameters of a set, keeping the rest.
  inline void set_avbd_params( avbd_options &o, avbd_params p ) {
    o.params = p;
    switch( p ) {
      case avbd_params_paper: {
        set_one_alpha( o, 0.95 );
        o.stop_at      = 0; // a fixed count
        o.free_stop_at = 0;
        o.gamma        = 0.99;
        o.beta         = 10;
        o.penalty_min  = 1;
        o.penalty_max  = 1e10;
      } break;
      case avbd_params_demo: {
        set_one_alpha( o, 0.99 );
        o.stop_at      = 0; // a fixed count
        o.free_stop_at = 0;
        o.gamma        = 0.99;
        o.beta         = 1e5;
        o.penalty_min  = 1;
        o.penalty_max  = 1e10;
      } break;
      case avbd_params_derived: {
        o.alpha = 0.95;
        o.gamma = 0.99;
      } break;
    }
  }

  inline const char *avbd_params_name( avbd_params p ) {
    switch( p ) {
      case avbd_params_paper: {
        return "paper";
      } break;
      case avbd_params_demo: {
        return "demo";
      } break;
      case avbd_params_derived: {
        return "derived";
      } break;
    }
    return "?";
  }

  // What AVBD remembers from step to step, its own beside the world (solver plan, step 5): the
  // multipliers, the stiffnesses, the anchors of what sticks, and the bodies' last moves.
  struct avbd_point_memory {
    fp64 lambda_n;
    fp64 push;       // the whole normal force at the step's end, 0 or more
    fp64 penalty[2]; // A's side and B's; 0 before the point's first step
  };

  // Friction per point: only without friction_per_manifold. Kept apart from the points, which every
  // step reads and copies.
  struct avbd_point_friction {
    // the multipliers as a world vector, so it carries over a change of tangents
    vec3 lambda_t;
    fp64 penalty[2][2];      // per side and tangent
    vec3 anchor_a, anchor_b; // in each body's frame while the point sticks
    bool stuck;
  };

  struct avbd_points_friction {
    avbd_point_friction p[manifold_point_room];
  };

  // Friction per manifold: the tangent multipliers as a world vector, the twist's, the stiffnesses
  // per side, and the anchors in each body's frame while the pair sticks.
  struct avbd_friction_memory {
    vec3 lambda_t;
    fp64 lambda_w;
    fp64 penalty[2][3];
    vec3 lambda_r; // the rolling row's multipliers, a world vector across the normal
    fp64 rolling_penalty[2][2];
    vec3 anchor_a, anchor_b;
    // with slip_memory, how far A has moved against B while the friction held: the slide and the
    // roll as world vectors across the normal, the twist about it, radians
    vec3 slid, rolled;
    fp64 twisted;
    bool stuck;
  };

  struct avbd_contact_memory {
    avbd_point_memory    point[manifold_point_room];
    avbd_friction_memory friction;
    fp64 distance[manifold_point_room]; // the points' at the last solve's start, for the measures
  };

  struct avbd_joint_memory {
    vec3 lambda;
    vec3 penalty; // 0 before the joint's first step
    vec3 penalty_b;
    // a hinge's angular rows: multipliers, stiffnesses, and the limit side they were for
    vec3 hinge_lambda;
    vec3 hinge_penalty;
    vec3 hinge_penalty_b;
    fp64 hinge_side;
  };

  struct avbd_body_memory {
    vec3 previous_velocity; // at the last step's start, for the adaptive guess and BDF2
    vec3 previous_angular;
    vec3 last_moved; // for BDF2: last step's move and turn
    vec3 last_turned;
    bool has_last; // a step behind it: BDF2 starts each body with an implicit Euler step
    // as the last step left it: what the velocity differs by now came from outside
    vec3 left_velocity;
    vec3 left_angular;
    // the sweeps of the last step, and the energy its free joint tree is still owed
    uint32 taken;
    fp64   owed;
    uint32 solves; // how many times it was solved for since it was made
  };

  // Indexed as the world's arrays are: per body, per joint, and per contact of the latest search.
  struct avbd_state {
    uint64               search; // the world's count of searches when it last ran
    avbd_body_memory    *bodies;
    avbd_joint_memory   *joints;
    avbd_contact_memory *contacts, *next_contacts;
    // friction per point, kept only while a step uses it
    avbd_points_friction *point_friction, *next_point_friction;
    bool                  has_point_friction;
    uint32                body_count, joint_count;
    uint32                most_colours; // the most colours a step needed
    // jointed bodies' steps, and how many of them were by BDF2
    uint64 jointed_steps, second_steps;
  };

  inline avbd_point_memory fresh_point() { return avbd_point_memory{ 0, 0, { 0, 0 } }; }

  inline avbd_point_friction fresh_point_friction() {
    const vec3 none( 0, 0, 0 );
    return avbd_point_friction{ none, { { 0, 0 }, { 0, 0 } }, none, none, false };
  }

  inline avbd_contact_memory fresh_contact() {
    avbd_contact_memory c;
    for( uint32 k = 0; k < manifold_point_room; ++k ) {
      c.point[k]    = fresh_point();
      c.distance[k] = 0;
    }
    c.friction.lambda_t = vec3( 0, 0, 0 );
    c.friction.lambda_w = 0;
    c.friction.lambda_r = vec3( 0, 0, 0 );
    for( int side = 0; side < 2; ++side ) {
      for( int k = 0; k < 3; ++k ) {
        c.friction.penalty[side][k] = 0;
      }
      for( int k = 0; k < 2; ++k ) {
        c.friction.rolling_penalty[side][k] = 0;
      }
    }
    c.friction.anchor_a = vec3( 0, 0, 0 );
    c.friction.anchor_b = vec3( 0, 0, 0 );
    c.friction.slid     = vec3( 0, 0, 0 );
    c.friction.rolled   = vec3( 0, 0, 0 );
    c.friction.twisted  = 0;
    c.friction.stuck    = false;
    return c;
  }

  // The memory of the bodies' motion and of the joints emptied, as before the first step.
  inline void forget( avbd_state &s ) {
    const vec3 none( 0, 0, 0 );
    for( uint32 i = 0; i < s.body_count; ++i ) {
      avbd_body_memory &b = s.bodies[i];
      b.previous_velocity = none;
      b.previous_angular  = none;
      b.last_moved        = none;
      b.last_turned       = none;
      b.has_last          = false;
      b.left_velocity     = none;
      b.left_angular      = none;
      b.taken             = 0;
      b.owed              = 0;
    }
    for( uint32 i = 0; i < s.joint_count; ++i ) {
      s.joints[i] = avbd_joint_memory{ none, none, none, none, none, none, 0 };
    }
  }

  inline avbd_state make_avbd_state( const world &w, mem::arena_ref arena ) {
    avbd_state s;
    s.search              = 0;
    s.body_count          = w.capacity;
    s.joint_count         = w.joints.capacity;
    s.bodies              = arena.push_array<avbd_body_memory>( w.capacity );
    s.joints              = arena.push_array<avbd_joint_memory>( w.joints.capacity );
    s.contacts            = arena.push_array<avbd_contact_memory>( w.contacts.capacity );
    s.next_contacts       = arena.push_array<avbd_contact_memory>( w.contacts.capacity );
    s.point_friction      = arena.push_array<avbd_points_friction>( w.contacts.capacity );
    s.next_point_friction = arena.push_array<avbd_points_friction>( w.contacts.capacity );
    s.has_point_friction  = false;
    s.most_colours        = 0;
    s.jointed_steps = s.second_steps = 0;
    for( uint32 i = 0; i < w.capacity; ++i ) {
      s.bodies[i].solves = 0;
    }
    forget( s );
    return s;
  }

  // Another solver's impulses as this one's memory, when it takes over (carry_memory). A
  // multiplier is the force over the step h, divided by the share that a step carries over
  // (warm_keep), so that the first step starts with all of it.
  //
  // The stiffnesses start at these times the two bodies' mass over h^2, as from their usual start
  // piles are kicked and hanging chains sag and bounce. Much stiffer is worse, though not at once:
  // contacts let a pyramid creep apart when solvers take turns, and a joint near its cap makes a
  // large force of the last iteration's small error, which the next solver would start from
  // (README, "Changing solver mid-run").
  constexpr fp64 takeover_normal   = 2;
  constexpr fp64 takeover_friction = 3;
  constexpr fp64 takeover_joint    = 100;

  // The two bodies' mass over h^2, 0 between two static ones. An asleep body counts with the mass
  // it wakes with (sleep.h): the memory made now is what it wakes to.
  inline fp64 pair_stiffness( const world &w, uint32 a, uint32 b, fp64 h ) {
    const body &ba = w.bodies[a], &bb = w.bodies[b];
    const fp64  im = ( ba.asleep ? ba.awake_inverse_mass : ba.inverse_mass ) +
                     ( bb.asleep ? bb.awake_inverse_mass : bb.inverse_mass );
    return im > 0 ? 1 / ( im * h * h ) : 0;
  }

  inline avbd_contact_memory contact_from(
    const world &w, const contact_pair &c, fp64 h, const avbd_options &o
  ) {
    avbd_contact_memory m   = fresh_contact();
    const fp64          per = -1 / ( h * warm_keep( o ) );
    const fp64          k   = pair_stiffness( w, c.a, c.b, h );
    for( uint32 i = 0; i < c.m.count; ++i ) {
      avbd_point_memory &p = m.point[i];
      p.lambda_n           = c.impulse.normal[i] * per;
      p.push               = c.impulse.normal[i] / h;
      p.penalty[0] = p.penalty[1] = takeover_normal * k;
    }
    m.friction.lambda_t = c.impulse.friction * per;
    m.friction.lambda_w = c.impulse.twist * per;
    m.friction.lambda_r = c.impulse.rolling * per;
    for( int axis = 0; axis < 3; ++axis ) {
      m.friction.penalty[0][axis] = m.friction.penalty[1][axis] = takeover_friction * k;
    }
    return m;
  }

  inline avbd_joint_memory joint_from( const world &w, const joint &j, fp64 h, fp64 keep ) {
    const joint_impulse &p   = j.impulse;
    const fp64           per = 1 / ( h * keep );
    const fp64           k   = takeover_joint * pair_stiffness( w, j.a, j.b, h );
    avbd_joint_memory    m;
    m.lambda       = p.force * -per;
    m.hinge_lambda = vec3( p.align[0] * per, p.align[1] * per, -std::fabs( p.limit ) * per );
    m.hinge_side   = p.limit < 0 ? 1 : p.limit > 0 ? -1 : 0;
    m.penalty = m.penalty_b = m.hinge_penalty = m.hinge_penalty_b = vec3( k, k, k );
    return m;
  }

  // The same for friction per point: each point's share of the pair's friction, by the normals.
  inline avbd_points_friction points_friction_from(
    const world &w, const contact_pair &c, fp64 h, const avbd_options &o
  ) {
    avbd_points_friction f;
    const fp64           per = -1 / ( h * warm_keep( o ) );
    const fp64           k   = takeover_friction * pair_stiffness( w, c.a, c.b, h );
    fp64                 sum = 0;
    for( uint32 i = 0; i < c.m.count; ++i ) {
      sum += c.impulse.normal[i];
    }
    for( uint32 i = 0; i < c.m.count; ++i ) {
      avbd_point_friction &p = f.p[i];
      p                      = fresh_point_friction();
      if( sum > 0 ) {
        p.lambda_t = c.impulse.friction * ( per * c.impulse.normal[i] / sum );
      }
      for( int axis = 0; axis < 2; ++axis ) {
        p.penalty[0][axis] = p.penalty[1][axis] = k;
      }
    }
    return f;
  }

  // carry_memory's part for friction per point; from the impulses when the memory is of another
  // motion.
  inline void carry_point_friction(
    const world &w, avbd_state &s, const avbd_options &o, fp64 h, bool knows
  ) {
    for( uint32 i = 0; i < w.contacts.count; ++i ) {
      const contact_pair   &c  = w.contacts.items[i];
      avbd_points_friction &to = s.next_point_friction[i];
      if( !knows && c.from != no_contact ) {
        to = points_friction_from( w, c, h, o );
        continue;
      }
      for( uint32 k = 0; k < c.m.count; ++k ) {
        const bool fresh =
          c.from == no_contact || c.from_point[k] == no_point || !s.has_point_friction;
        to.p[k] = fresh ? fresh_point_friction() : s.point_friction[c.from].p[c.from_point[k]];
      }
    }
    avbd_points_friction *const old = s.point_friction;
    s.point_friction                = s.next_point_friction;
    s.next_point_friction           = old;
  }

  // Brings the memory to the world's latest contacts, each contact and point taking what it
  // continues had. If there were searches it didn't see, another solver ran or none did, so what it
  // remembers is of another motion: it starts from the impulses that the last step left.
  inline void carry_memory( const world &w, avbd_state &s, const avbd_options &o, fp64 h ) {
    if( s.search == w.searches ) {
      return; // the same contacts, stepped again
    }
    const bool knows = s.search + 1 == w.searches;
    if( !knows ) {
      forget( s );
      for( uint32 i = 0; i < w.joints.count; ++i ) {
        s.joints[i] = joint_from( w, w.joints.items[i], h, warm_keep( o, true ) );
      }
    }
    for( uint32 i = 0; i < w.contacts.count; ++i ) {
      const contact_pair  &c  = w.contacts.items[i];
      avbd_contact_memory &to = s.next_contacts[i];
      if( c.from == no_contact ) {
        to = fresh_contact();
        continue;
      }
      if( !knows ) {
        to = contact_from( w, c, h, o );
        continue;
      }
      const avbd_contact_memory &old = s.contacts[c.from];
      for( uint32 k = 0; k < c.m.count; ++k ) {
        to.point[k] = c.from_point[k] == no_point ? fresh_point() : old.point[c.from_point[k]];
      }
      to.friction = old.friction;
    }
    if( !o.friction_per_manifold ) {
      carry_point_friction( w, s, o, h, knows );
    }
    s.has_point_friction           = !o.friction_per_manifold;
    avbd_contact_memory *const old = s.contacts;
    s.contacts                     = s.next_contacts;
    s.next_contacts                = old;
    s.search                       = w.searches;
  }

  // A contact's points as a solve starts from them: the manifold's, moved with their bodies when
  // overlaps were projected apart (project.h).
  struct contact_points {
    manifold_point p[manifold_point_room];
  };

  // ---- 6x6 systems ----

  struct vec6 {
    fp64 v[6];
  };

  struct mat6 {
    fp64 m[6][6];
  };

  // A symmetric positive definite a as L D L^T: L below its unit diagonal, and 1 / D.
  struct factor6 {
    fp64 l[6][6];
    fp64 inv[6];
  };

  inline factor6 factor6_of( const mat6 &a ) {
    factor6 f;
    fp64    ld[6][6]; // l d
    for( int i = 0; i < 6; ++i ) {
      for( int j = 0; j < i; ++j ) {
        fp64 s = a.m[i][j];
        for( int k = 0; k < j; ++k ) {
          s -= ld[i][k] * f.l[j][k];
        }
        ld[i][j]  = s;
        f.l[i][j] = s * f.inv[j];
      }
      fp64 s = a.m[i][i];
      for( int k = 0; k < i; ++k ) {
        s -= ld[i][k] * f.l[i][k];
      }
      f.inv[i] = 1 / s;
    }
    return f;
  }

  // a x = b with a factored.
  inline vec6 solve6( const factor6 &f, const vec6 &b ) {
    vec6 y;
    for( int i = 0; i < 6; ++i ) {
      fp64 s = b.v[i];
      for( int k = 0; k < i; ++k ) {
        s -= f.l[i][k] * y.v[k];
      }
      y.v[i] = s;
    }
    vec6 x;
    for( int i = 5; i >= 0; --i ) {
      fp64 s = y.v[i] * f.inv[i];
      for( int k = i + 1; k < 6; ++k ) {
        s -= f.l[k][i] * x.v[k];
      }
      x.v[i] = s;
    }
    return x;
  }

  inline vec6 solve6( const mat6 &a, const vec6 &b ) { return solve6( factor6_of( a ), b ); }

  // The rotation from r0 to r as a vector, the shorter way: twice the vector part of
  // r conj( r0 ) (the paper's Eq. 20), or with exact the rotation's axis times its angle.
  inline vec3 rotation_delta( const quat &r, const quat &r0, bool exact ) {
    const quat d    = r * conj( r0 );
    const fp64 sign = d.w < 0 ? -1 : 1;
    const vec3 v    = vec3( d.x, d.y, d.z ) * sign;
    if( !exact ) {
      return v * 2;
    }
    const fp64 q = dot( v, v );
    if( q < 0.02 * 0.02 ) {
      // 2 asin( |v| ) / |v| by its series, to 1e-15: a step turns a body by little
      return v * ( 2 + q * ( 1.0 / 3 + q * ( 3.0 / 20 + q * ( 5.0 / 56 + q * ( 35.0 / 576 ) ) ) ) );
    }
    const fp64 sn = std::sqrt( q );
    return v * ( 2 * std::atan2( sn, d.w * sign ) / sn );
  }

  // q turned by the angular velocity w over h: the paper's normalised first-order step, or with
  // exact the rotation by the angle |w| h about w.
  inline quat rotation_step( const quat &q, const vec3 &w, fp64 h, bool exact ) {
    if( !exact ) {
      return turned( q, w, h );
    }
    const fp64 a2 = dot( w, w ) * h * h;
    if( a2 < 0.04 * 0.04 ) {
      // sine and cosine of the half angle by their series, to 1e-15
      const fp64 x    = 0.25 * a2;
      const fp64 sine = 0.5 * h * ( 1 - x * ( 1.0 / 6 - x * ( 1.0 / 120 - x * ( 1.0 / 5040 ) ) ) );
      const fp64 cosine = 1 - x * ( 0.5 - x * ( 1.0 / 24 - x * ( 1.0 / 720 ) ) );
      const quat turn   = quat( w * sine, cosine ) * q;
      // both of unit length, so one Newton step from 1 normalises to 1e-15 without a root
      const fp64 off =
        1 - ( turn.x * turn.x + turn.y * turn.y + turn.z * turn.z + turn.w * turn.w );
      return std::fabs( off ) < 1e-8 ? turn * ( 1 + 0.5 * off ) : norm( turn );
    }
    const fp64 a    = std::sqrt( a2 );
    const vec3 axis = w * ( std::sin( 0.5 * a ) / ( a / h ) );
    return norm( quat( axis, std::cos( 0.5 * a ) ) * q );
  }

  // ---- Rows ----

  enum avbd_row_kind : uint32 {
    avbd_row_contact = 0, // a contact point, without friction per manifold: normal and tangents
    avbd_row_ball    = 1, // a ball joint: the anchors' difference along x, y and z
    // a hinge's angular rows: its two axes' alignment, and its limit (one side, pushing only)
    avbd_row_hinge = 4,
  };

  struct avbd_row {
    // what every iteration reads, kept together
    avbd_row_kind kind;
    uint32        a, b;
    uint32        moving; // how many of its three rows, the first ones, have a linear Jacobian
    // a hinge's joint, and which limit its third row holds (1 the lower, -1 the upper, 0 none)
    const joint *source;
    fp64         side;
    // a soft ball joint (decision 0.8): a spring, its stiffness fixed and its damping in lambda
    bool spring;
    // the Jacobians held as at the step's start (shake, 1) or averaged with it (2)
    uint8 frozen;
    // a joint whose error was projected away before the step (joints_projected)
    bool projected;
    fp64 lambda[3];
    fp64 c0[3]; // the rows at the step's start (contact: gap and tangent offsets with the slop;
                // ball: the anchors' difference)
    // per side (0: A, 1: B); the same on both sides unless per_side
    fp64 penalty[2][3];
    fp64 friction;
    // The angular Jacobians per side, and the linear ones for A (the axes, or 0 for the twist;
    // negated for B). A contact's are set once per step; a ball row's angular ones at each
    // evaluation, from the bodies' current rotations.
    vec3 lin[3];
    vec3 ang[2][3];
    vec3 world_arm[2]; // a ball row's anchors' arms in the world
    // Joints in a tree solved as one: the row's values c at the iteration `seen` (from 1), when
    // nothing it holds has moved since; and at the iteration `built`, for a ball row, the
    // stiffness and the force both its bodies take.
    vec3   c, stiff, force;
    uint32 seen, built;
    vec3   axis[3]; // contact: the normal from B towards A, then the tangents; ball: x, y, z
    // contact: the anchors from the centres of mass at the step's start, world; ball: the
    // anchors in each body's frame
    vec3 arm_a, arm_b;
    fp64 ramp[2][3], most_penalty[2][3];
    // what only the step's start and end read
    fp64   restitution; // contact: the larger of the two bodies'
    fp64   approach;    // contact: the normal velocity at the step's start, below 0 approaching
    uint32 pair, point; // where the row is stored back: the contact and its point, or the joint
  };

  // One scalar row: its value at the step's start, its multiplier, and per side (0: A, 1: B) its
  // stiffness, the ramp and the cap.
  struct avbd_line {
    fp64 c0, lambda;
    fp64 penalty[2], ramp[2], most[2];
  };

  // A touching pair with friction per manifold: its points' normals, two tangents and the twist
  // at the friction centre, and the rolling resistance, the relative rotation about the tangents.
  // One record, as the soft step's: the points share the normal, so a body's matrix takes their
  // linear parts once, and a pile's pairs stay in the cache. All of it is linearised at the
  // step's start.
  struct avbd_contact {
    uint32 a, b;
    uint32 count; // points
    uint32 pair;  // where it is stored back
    // the bounds from the points' pushes: the tangents', the twist's and the rolling's, 0 or more
    fp64      bound_t, bound_w, bound_r;
    fp64      friction;
    vec3      normal; // from B towards A
    vec3      tangent[2];
    vec3      turn[manifold_point_room][2]; // the normals' angular Jacobians per side
    vec3      slide[2][2];                  // the tangents'
    avbd_line push[manifold_point_room];
    avbd_line drag[2];
    avbd_line twist;
    avbd_line roll[2];
    fp64 last[manifold_point_room]; // each point's whole normal force at the end of last step, 0 or
                                    // more
    fp64 lever[manifold_point_room]; // each point's distance from the friction centre
    // what only the step's start and end read
    vec3 arm_a[manifold_point_room]; // the points from the centres of mass, world
    vec3 arm_b[manifold_point_room];
    vec3 centre_a, centre_b;            // the friction centre's
    fp64 approach[manifold_point_room]; // the normal velocity, below 0 approaching
    fp64 restitution;                   // the larger of the two bodies'
  };

  // A row's values at the bodies' current poses.
  struct row_eval {
    fp64 c[3];
  };

  // The bodies' poses at the step's start, which the contacts' linearisation reads, and each
  // body's displacement from them (position, and rotation as a vector), kept current as the
  // bodies move so a contact row's value is a few dot products. A static body's stays 0.
  struct avbd_start {
    vec3 *position;
    quat *rotation;
    vec3 *moved;
    vec3 *turned;
  };

  inline void set_ball_jacobians( avbd_row &r, const world &w ) {
    r.world_arm[0] = rotate( r.arm_a, w.bodies[r.a].rotation );
    r.world_arm[1] = rotate( r.arm_b, w.bodies[r.b].rotation );
    for( int i = 0; i < 3; ++i ) {
      r.ang[0][i] = cross( r.world_arm[0], r.axis[i] );
      r.ang[1][i] = -cross( r.world_arm[1], r.axis[i] );
    }
  }

  // A ball row's values at the bodies' current poses, with only its arms refreshed (not ang).
  inline vec3 ball_error( const world &w, avbd_row &r, const row_alphas &alpha ) {
    const body &ba = w.bodies[r.a];
    const body &bb = w.bodies[r.b];
    r.world_arm[0] = rotate( r.arm_a, ba.rotation );
    r.world_arm[1] = rotate( r.arm_b, bb.rotation );
    // a spring keeps its whole stretch: it is the spring's force, not an error to spread
    const fp64 keep = r.spring ? 0 : r.projected && alpha.joint > 0 ? 1 : alpha.joint;
    return ( ba.position + r.world_arm[0] ) - ( bb.position + r.world_arm[1] ) -
           vec3( r.c0[0], r.c0[1], r.c0[2] ) * keep;
  }

  // Readies a ball row of a tree for iteration `pass`: its values, its stiffness (one for both
  // sides within the tree, see body_system_of) and its force.
  inline void build_ball(
    const world &w, avbd_row &r, const row_alphas &alpha, uint32 pass, bool within, int side
  ) {
    if( r.built == pass ) {
      return;
    }
    if( r.seen != pass ) {
      r.c = ball_error( w, r, alpha );
    }
    const fp64 *ka = r.penalty[0], *kb = r.penalty[1], *k = r.penalty[side];
    r.stiff =
      within ?
        vec3( std::sqrt( ka[0] * kb[0] ), std::sqrt( ka[1] * kb[1] ), std::sqrt( ka[2] * kb[2] ) ) :
        vec3( k[0], k[1], k[2] );
    r.force = r.stiff * r.c + vec3( r.lambda[0], r.lambda[1], r.lambda[2] );
    r.built = pass;
  }

  // A linearised row's change since the step's start: its Jacobians times the bodies' moves.
  inline fp64 moved_along( const avbd_start &st, const avbd_row &r, int i ) {
    return dot( r.lin[i], st.moved[r.a] - st.moved[r.b] ) + dot( r.ang[0][i], st.turned[r.a] ) +
           dot( r.ang[1][i], st.turned[r.b] );
  }

  // A hinge row's values at the bodies' current rotations, its Jacobians refreshed: the
  // alignments p . b (p A's perpendiculars, b B's axis), d/dA = p x b, d/dB = b x p; the limit
  // side * ( angle - bound ), d/dA = -side n, d/dB = side n.
  inline row_eval hinge_values( const world &w, avbd_row &r ) {
    row_eval     e;
    const joint &j  = *r.source;
    const quat   qa = w.bodies[r.a].rotation, qb = w.bodies[r.b].rotation;
    const vec3   b = rotate( j.axis_b, qb );
    for( int i = 0; i < 2; ++i ) {
      const vec3 p = rotate( j.perp_a[i], qa );
      e.c[i]       = dot( p, b );
      r.ang[0][i]  = cross( p, b );
      r.ang[1][i]  = cross( b, p );
    }
    e.c[2] = 0;
    if( r.side != 0 ) {
      const vec3 n = rotate( j.axis_a, qa );
      const fp64 a = hinge_angle( w, j );
      e.c[2]       = r.side > 0 ? a - j.lower : j.upper - a;
      r.ang[0][2]  = n * -r.side;
      r.ang[1][2]  = n * r.side;
    }
    return e;
  }

  // The row's values; a ball row's Jacobians are refreshed too.
  inline row_eval eval_row(
    const world &w, const avbd_start &st, avbd_row &r, const row_alphas &alpha
  ) {
    row_eval e;
    e.c[0] = e.c[1] = e.c[2] = 0;
    switch( r.kind ) {
      case avbd_row_contact: {
        for( int i = 0; i < 3; ++i ) {
          // alpha leaves part of an overlap (or of a stuck point's offset) for later steps; a gap
          // is kept whole, so a speculative point acts only once the gap closes
          const fp64 start = i == 0 ? r.c0[0] - alpha.contact * std::fmin( r.c0[0], 0.0 ) :
                                      ( 1 - alpha.friction ) * r.c0[i];
          e.c[i]           = start + moved_along( st, r, i );
        }
      } break;
      case avbd_row_hinge: {
        vec3 held[2][3];
        for( int side = 0; side < 2; ++side ) {
          for( int i = 0; i < 3; ++i ) {
            held[side][i] = r.ang[side][i];
          }
        }
        e = hinge_values( w, r );
        if( r.frozen == 1 ) {
          for( int side = 0; side < 2; ++side ) {
            for( int i = 0; i < 3; ++i ) {
              r.ang[side][i] = held[side][i];
            }
          }
        }
        if( r.frozen == 2 ) {
          const joint &j  = *r.source;
          const quat   qa = w.bodies[r.a].rotation, qb = w.bodies[r.b].rotation;
          const quat   qa0 = st.rotation[r.a], qb0 = st.rotation[r.b];
          const vec3   b = ( rotate( j.axis_b, qb ) + rotate( j.axis_b, qb0 ) ) * 0.5;
          for( int i = 0; i < 2; ++i ) {
            const vec3 p = ( rotate( j.perp_a[i], qa ) + rotate( j.perp_a[i], qa0 ) ) * 0.5;
            r.ang[0][i]  = cross( p, b );
            r.ang[1][i]  = cross( b, p );
          }
          if( r.side != 0 ) {
            const vec3 n = ( rotate( j.axis_a, qa ) + rotate( j.axis_a, qa0 ) ) * 0.5;
            r.ang[0][2]  = n * -r.side;
            r.ang[1][2]  = n * r.side;
          }
        }
        // alpha leaves part of the step's starting error for later steps, as the ball's; the
        // limit keeps a gap whole, as a contact's
        const fp64 keep = r.projected && alpha.joint > 0 ? 1 : alpha.joint;
        e.c[0] -= keep * r.c0[0];
        e.c[1] -= keep * r.c0[1];
        e.c[2] -= alpha.joint * std::fmin( r.c0[2], 0.0 );
      } break;
      case avbd_row_ball: {
        if( r.frozen != 0 ) {
          r.world_arm[0] = rotate( r.arm_a, w.bodies[r.a].rotation );
          r.world_arm[1] = rotate( r.arm_b, w.bodies[r.b].rotation );
          if( r.frozen == 2 ) {
            const vec3 m0 = ( r.world_arm[0] + rotate( r.arm_a, st.rotation[r.a] ) ) * 0.5;
            const vec3 m1 = ( r.world_arm[1] + rotate( r.arm_b, st.rotation[r.b] ) ) * 0.5;
            for( int i = 0; i < 3; ++i ) {
              r.ang[0][i] = cross( m0, r.axis[i] );
              r.ang[1][i] = -cross( m1, r.axis[i] );
            }
          }
        } else {
          set_ball_jacobians( r, w );
        }
        const vec3 d =
          ( w.bodies[r.a].position + r.world_arm[0] ) - ( w.bodies[r.b].position + r.world_arm[1] );
        // a spring keeps its whole stretch: it is the spring's force, not an error to spread
        const fp64 keep = r.spring ? 0 : r.projected && alpha.joint > 0 ? 1 : alpha.joint;
        for( int i = 0; i < 3; ++i ) {
          e.c[i] = dot( d, r.axis[i] ) - keep * r.c0[i];
        }
      } break;
    }
    return e;
  }

  struct row_force {
    fp64 f[3];
  };

  // The force each row applies in the body solve: its stiffness times its value plus its
  // multiplier, held to its bounds (the normal pushes only; the tangents within the friction cone
  // of the normal's multiplier).
  inline row_force forces_of( const avbd_row &r, const row_eval &e, const fp64 *k ) {
    row_force out;
    switch( r.kind ) {
      case avbd_row_contact: {
        out.f[0]        = std::fmin( k[0] * e.c[0] + r.lambda[0], 0.0 );
        out.f[1]        = k[1] * e.c[1] + r.lambda[1];
        out.f[2]        = k[2] * e.c[2] + r.lambda[2];
        const fp64 most = r.friction * std::fabs( r.lambda[0] );
        const fp64 l    = std::sqrt( out.f[1] * out.f[1] + out.f[2] * out.f[2] );
        if( l > most ) {
          const fp64 s = l > 0 ? most / l : 0;
          out.f[1] *= s;
          out.f[2] *= s;
        }
      } break;
      case avbd_row_ball: {
        for( int i = 0; i < 3; ++i ) {
          out.f[i] = k[i] * e.c[i] + r.lambda[i];
        }
      } break;
      case avbd_row_hinge: {
        out.f[0] = k[0] * e.c[0] + r.lambda[0];
        out.f[1] = k[1] * e.c[1] + r.lambda[1];
        out.f[2] = r.side != 0 ? std::fmin( k[2] * e.c[2] + r.lambda[2], 0.0 ) : 0;
      } break;
    }
    return out;
  }

  // The dual pass on one row: multipliers from the forces (with the smaller side's stiffness,
  // so neither side's multiplier overshoots), and each side's stiffness ramped where the force is
  // inside its bounds.
  inline void grow( avbd_row &r, int i, fp64 c ) {
    for( int side = 0; side < 2; ++side ) {
      r.penalty[side][i] =
        std::fmin( r.penalty[side][i] + r.ramp[side][i] * std::fabs( c ), r.most_penalty[side][i] );
    }
  }

  inline void update_row( avbd_row &r, const row_eval &e ) {
    fp64 k[3];
    for( int i = 0; i < 3; ++i ) {
      k[i] = std::fmin( r.penalty[0][i], r.penalty[1][i] );
    }
    switch( r.kind ) {
      case avbd_row_contact: {
        const fp64 n = std::fmin( k[0] * e.c[0] + r.lambda[0], 0.0 );
        if( n < 0 ) {
          grow( r, 0, e.c[0] );
        }
        r.lambda[0]     = n;
        fp64       t1   = k[1] * e.c[1] + r.lambda[1];
        fp64       t2   = k[2] * e.c[2] + r.lambda[2];
        const fp64 most = r.friction * std::fabs( n );
        const fp64 l    = std::sqrt( t1 * t1 + t2 * t2 );
        if( l > most ) {
          const fp64 s = l > 0 ? most / l : 0;
          t1 *= s;
          t2 *= s;
        } else {
          grow( r, 1, e.c[1] );
          grow( r, 2, e.c[2] );
        }
        r.lambda[1] = t1;
        r.lambda[2] = t2;
      } break;
      case avbd_row_ball: {
        if( r.spring ) {
          return;
        }
        for( int i = 0; i < 3; ++i ) {
          r.lambda[i] = k[i] * e.c[i] + r.lambda[i];
          grow( r, i, e.c[i] );
        }
      } break;
      case avbd_row_hinge: {
        for( int i = 0; i < 2; ++i ) {
          r.lambda[i] = k[i] * e.c[i] + r.lambda[i];
          grow( r, i, e.c[i] );
        }
        if( r.side != 0 ) {
          const fp64 f = std::fmin( k[2] * e.c[2] + r.lambda[2], 0.0 );
          if( f < 0 ) {
            grow( r, 2, e.c[2] );
          }
          r.lambda[2] = f;
        }
      } break;
    }
  }

  // ---- A pair's record ----

  inline void grow( avbd_line &l, fp64 c ) {
    for( int side = 0; side < 2; ++side ) {
      l.penalty[side] = std::fmin( l.penalty[side] + l.ramp[side] * std::fabs( c ), l.most[side] );
    }
  }

  // The friction bounds from the points, each pushing with the larger of its multiplier and last
  // step's whole force: the multiplier alone lacks what the stiffness carries, half the load at 2
  // iterations. The tangents to mu times the summed pushes, the twist to mu times each one by its
  // lever (Box3D's), the rolling to its share of mu times each one by its lever, up to the reach.
  inline void set_friction_bounds( avbd_contact &c, const avbd_options &o ) {
    fp64 total = 0, twist = 0, rolling = 0;
    for( uint32 k = 0; k < c.count; ++k ) {
      const fp64 lambda = c.push[k].lambda;
      const fp64 push   = lambda < 0 ? std::fmax( -lambda, c.last[k] ) : 0;
      total += push;
      twist += push * c.lever[k];
      rolling += push * std::fmin( c.lever[k], o.rolling_reach );
    }
    c.bound_t = c.friction * total;
    c.bound_w = c.friction * twist;
    c.bound_r = o.rolling * c.friction * rolling;
  }

  // Whether the pair's friction can push. If not its stiffness is left out of the bodies'
  // matrices, and must then be left out of the coupling between them as well, or a tree with
  // loops gets a matrix that isn't positive definite.
  inline bool grips( const avbd_contact &c ) { return c.bound_t > 0 || c.bound_w > 0; }

  // How far the pair's bodies have moved against each other since the step's start.
  struct pair_move {
    vec3 moved; // A less B
    vec3 turned_a, turned_b;
  };

  inline pair_move move_of( const avbd_start &st, const avbd_contact &c ) {
    return pair_move{ st.moved[c.a] - st.moved[c.b], st.turned[c.a], st.turned[c.b] };
  }

  // A point's gap: alpha leaves part of an overlap for later steps, and a gap is kept whole, so a
  // speculative point acts only once the gap closes. `along` is the bodies' move along the normal.
  inline fp64 gap_of(
    const avbd_contact &c, uint32 k, const pair_move &m, fp64 along, const row_alphas &alpha
  ) {
    const fp64 c0 = c.push[k].c0;
    return c0 - alpha.contact * std::fmin( c0, 0.0 ) + along + dot( c.turn[k][0], m.turned_a ) +
           dot( c.turn[k][1], m.turned_b );
  }

  // The friction lines' values: the slide along the tangents, the twist, the roll about them.
  struct slide_values {
    fp64 drag[2], twist, roll[2];
  };

  inline slide_values slide_of(
    const avbd_contact &c, const pair_move &m, const row_alphas &alpha
  ) {
    slide_values v;
    const vec3   turned = m.turned_a - m.turned_b;
    for( int i = 0; i < 2; ++i ) {
      v.drag[i] = ( 1 - alpha.friction ) * c.drag[i].c0 + dot( c.tangent[i], m.moved ) +
                  dot( c.slide[i][0], m.turned_a ) + dot( c.slide[i][1], m.turned_b );
      v.roll[i] = ( 1 - alpha.friction ) * c.roll[i].c0 + dot( c.tangent[i], turned );
    }
    v.twist = ( 1 - alpha.friction ) * c.twist.c0 + dot( c.normal, turned );
    return v;
  }

  // The dual pass on two lines whose force together is held to a bound.
  inline void update_pair( avbd_line *l, const fp64 *c, fp64 bound ) {
    fp64       f0 = std::fmin( l[0].penalty[0], l[0].penalty[1] ) * c[0] + l[0].lambda;
    fp64       f1 = std::fmin( l[1].penalty[0], l[1].penalty[1] ) * c[1] + l[1].lambda;
    const fp64 l2 = f0 * f0 + f1 * f1;
    if( l2 > bound * bound ) {
      const fp64 s = bound / std::sqrt( l2 );
      f0 *= s;
      f1 *= s;
    } else {
      grow( l[0], c[0] );
      grow( l[1], c[1] );
    }
    l[0].lambda = f0;
    l[1].lambda = f1;
  }

  // The dual pass on a pair, as update_row: the points, the bounds they give, then the friction.
  inline void update_contact(
    avbd_contact &c, const avbd_start &st, const avbd_options &o, const row_alphas &alpha
  ) {
    const pair_move m     = move_of( st, c );
    const fp64      along = dot( c.normal, m.moved );
    for( uint32 k = 0; k < c.count; ++k ) {
      avbd_line &l   = c.push[k];
      const fp64 gap = gap_of( c, k, m, along, alpha );
      l.lambda       = std::fmin( std::fmin( l.penalty[0], l.penalty[1] ) * gap + l.lambda, 0.0 );
      if( l.lambda < 0 ) {
        grow( l, gap );
      }
    }
    set_friction_bounds( c, o );
    if( !grips( c ) ) {
      c.drag[0].lambda = c.drag[1].lambda = c.twist.lambda = 0;
      c.roll[0].lambda = c.roll[1].lambda = 0;
      return;
    }
    const slide_values v = slide_of( c, m, alpha );
    update_pair( c.drag, v.drag, c.bound_t );
    update_pair( c.roll, v.roll, c.bound_r );
    const fp64 w = std::fmin( c.twist.penalty[0], c.twist.penalty[1] ) * v.twist + c.twist.lambda;
    if( std::fabs( w ) < c.bound_w ) {
      grow( c.twist, v.twist );
    }
    c.twist.lambda = std::fmin( std::fmax( w, -c.bound_w ), c.bound_w );
  }

  // The effective mass of a row with these Jacobians, from the bodies' inverse masses and world
  // inverse inertias.
  inline fp64 effective_mass(
    const body &ba, const body &bb, const vec3 &ja_ang, const vec3 &jb_ang
  ) {
    const fp64 k = ba.inverse_mass + bb.inverse_mass + dot( ja_ang, ba.inverse_inertia * ja_ang ) +
                   dot( jb_ang, bb.inverse_inertia * jb_ang );
    return k > 0 ? 1 / k : 0;
  }

  // A spring row of frequency w and damping ratio z, per axis with the effective mass m there:
  // k = m w^2 and d = 2 z m w, the force k C + d (C - C0) / h with C0 the stretch at the step's
  // start (implicit Euler's velocity), so its stiffness k + d / h and its lambda -d C0 / h, fixed
  // over the step: no ramp, no multiplier carried. For BDF2 h is its 2h/3 and `last` the bodies'
  // moves last step (else null), as its velocity is ( 3 dC - dC_last ) / 2h, so C0 counts as moved
  // by dC_last / 3; without that the damping is 1.5 times too strong at any step.
  inline void set_spring( avbd_row &r, const world &w, fp64 h, const avbd_state *last ) {
    const body  &ba    = w.bodies[r.a];
    const body  &bb    = w.bodies[r.b];
    const joint &j     = *r.source;
    const fp64   omega = 2 * 3.14159265358979323846 * j.hertz;
    for( int i = 0; i < 3; ++i ) {
      const fp64 m = effective_mass( ba, bb, r.ang[0][i], r.ang[1][i] );
      const fp64 k = m * omega * omega, d = 2 * j.damping_ratio * m * omega;
      fp64       moved = 0;
      if( last != nullptr && last->bodies[r.a].has_last ) {
        moved += dot( r.lin[i], last->bodies[r.a].last_moved ) +
                 dot( r.ang[0][i], last->bodies[r.a].last_turned );
      }
      if( last != nullptr && last->bodies[r.b].has_last ) {
        moved += dot( r.ang[1][i], last->bodies[r.b].last_turned ) -
                 dot( r.lin[i], last->bodies[r.b].last_moved );
      }
      r.lambda[i] = -d * ( r.c0[i] + moved / 3 ) / h;
      for( int side = 0; side < 2; ++side ) {
        r.penalty[side][i] = r.most_penalty[side][i] = k + d / h;
        r.ramp[side][i]                              = 0;
      }
    }
  }

  // What each side's stiffness is multiplied by: its start and ramp, and its cap.
  struct row_share {
    fp64 start[2];
    fp64 cap[2];
  };

  // What a neighbour counts for in a body's share (per_side 6): 1, or its mass over the body's
  // when it is lighter.
  inline fp64 neighbour_weight( const body &self, const body &other ) {
    return other.inverse_mass > self.inverse_mass ? self.inverse_mass / other.inverse_mass : 1;
  }

  // The share of a row between bodies a and b, by the count of rows or of neighbours at each, or
  // by the neighbours' weights. With the weights a joint counts whole, and a hit takes the count.
  inline row_share share_of(
    const world &w, const avbd_options &o, const uint32 *shared, const uint32 *neighbours,
    const fp64 *weights, uint32 a, uint32 b, bool joint, bool hit
  ) {
    const uint32 at[2] = { a, b };
    row_share    share;
    for( int side = 0; side < 2; ++side ) {
      const bool   equal = o.per_side == 3 || ( o.per_side == 6 && hit );
      const uint32 count = equal ? neighbours[at[side]] : shared[at[side]];
      share.cap[side]    = count > 0 ? 1 / fp64( count ) : 1;
      if( o.per_side == 6 && !hit && weights[at[side]] > 0 ) {
        const fp64 own = joint ? 1 : neighbour_weight( w.bodies[at[side]], w.bodies[at[1 - side]] );
        share.cap[side] = own / weights[at[side]];
      }
      share.start[side] = o.per_side == 5 ? 1 : share.cap[side];
    }
    return share;
  }

  // The same (by the count of rows) for a contact point that pushed with l last step, half by its
  // part of each body's load.
  inline row_share by_load( row_share share, const fp64 *load, uint32 a, uint32 b, fp64 l ) {
    const uint32 at[2] = { a, b };
    for( int side = 0; side < 2; ++side ) {
      if( load[at[side]] > 0 ) {
        share.start[side] = 0.5 * ( l / load[at[side]] + share.cap[side] );
        share.cap[side]   = share.start[side];
      }
    }
    return share;
  }

  // A line's stiffness at the step's start, its ramp and its cap, per side.
  struct line_stiffness {
    fp64 start[2], ramp[2], most[2];
  };

  // By the parameter set and the share (per_side 2 and up), for the angular Jacobians ja and jb
  // and the linear one's squared length ll. A static side takes the other side's, so the smaller
  // of the two is the dynamic one's.
  inline line_stiffness stiffness_of(
    const body &ba, const body &bb, const vec3 &ja, const vec3 &jb, fp64 ll, const avbd_options &o,
    fp64 h, const row_share &share, fp64 begin, fp64 ramp
  ) {
    line_stiffness out;
    if( o.params != avbd_params_derived ) {
      for( int side = 0; side < 2; ++side ) {
        out.start[side] = o.penalty_min;
        out.ramp[side]  = o.beta * ramp;
        out.most[side]  = o.penalty_max;
      }
      return out;
    }
    fp64 s[2], cap[2];
    if( o.per_side == 0 ) {
      s[0] = s[1] = cap[0] = cap[1] = effective_mass( ba, bb, ja, jb ) / ( h * h );
    } else {
      const fp64 ka = ba.inverse_mass * ll + dot( ja, ba.inverse_inertia * ja );
      const fp64 kb = bb.inverse_mass * ll + dot( jb, bb.inverse_inertia * jb );
      s[0] = cap[0] = ka > 0 ? 1 / ( ka * h * h ) : 0;
      s[1] = cap[1] = kb > 0 ? 1 / ( kb * h * h ) : 0;
      if( o.per_side >= 2 ) {
        for( int side = 0; side < 2; ++side ) {
          cap[side] = s[side] * share.cap[side];
          s[side] *= share.start[side];
        }
      }
      s[0]   = s[0] > 0 ? s[0] : s[1];
      s[1]   = s[1] > 0 ? s[1] : s[0];
      cap[0] = cap[0] > 0 ? cap[0] : cap[1];
      cap[1] = cap[1] > 0 ? cap[1] : cap[0];
    }
    for( int side = 0; side < 2; ++side ) {
      out.start[side] = begin * s[side];
      out.ramp[side]  = o.beta_scale * s[side] * ramp;
      out.most[side]  = o.max_scale * cap[side];
    }
    return out;
  }

  // Sets a row's ramps and caps, and holds its carried stiffnesses between start and cap.
  inline void set_row_stiffness(
    avbd_row &r, const world &w, const avbd_options &o, fp64 h, const row_share &share
  ) {
    for( int i = 0; i < 3; ++i ) {
      const bool           normal = r.kind == avbd_row_contact && i == 0;
      const line_stiffness k      = stiffness_of(
        w.bodies[r.a], w.bodies[r.b], r.ang[0][i], r.ang[1][i], dot( r.lin[i], r.lin[i] ), o, h,
        share, normal ? o.normal_start : o.start_scale, 1
      );
      for( int side = 0; side < 2; ++side ) {
        r.ramp[side][i]         = k.ramp[side];
        r.most_penalty[side][i] = k.most[side];
        r.penalty[side][i] =
          std::fmin( std::fmax( r.penalty[side][i], k.start[side] ), k.most[side] );
      }
    }
  }

  // The same for a pair's line.
  inline void set_line_stiffness( avbd_line &l, const line_stiffness &k ) {
    for( int side = 0; side < 2; ++side ) {
      l.ramp[side]    = k.ramp[side];
      l.most[side]    = k.most[side];
      l.penalty[side] = std::fmin( std::fmax( l.penalty[side], k.start[side] ), k.most[side] );
    }
  }

  // A contact point's three rows, from the manifold point or, while the point sticks, from its
  // anchors of the step before; its multipliers and stiffnesses carried over and decayed.
  inline avbd_row contact_row_of(
    const world &w, const contact_pair &c, const contact_points &points,
    const avbd_contact_memory &memory, const avbd_points_friction &friction, uint32 pair, uint32 k,
    const avbd_options &o
  ) {
    const body                &ba = w.bodies[c.a];
    const body                &bb = w.bodies[c.b];
    const avbd_point_memory   &s  = memory.point[k];
    const avbd_point_friction &f  = friction.p[k];
    avbd_row                   r;
    r.spring      = false;
    r.kind        = avbd_row_contact;
    r.a           = c.a;
    r.b           = c.b;
    r.pair        = pair;
    r.point       = k;
    r.axis[0]     = c.m.normal;
    r.axis[1]     = any_perpendicular( c.m.normal );
    r.axis[2]     = cross( c.m.normal, r.axis[1] );
    r.friction    = std::sqrt( ba.friction * bb.friction );
    r.restitution = std::fmax( ba.restitution, bb.restitution );
    r.moving      = 3;
    for( int i = 0; i < 3; ++i ) {
      r.lin[i] = r.axis[i];
    }
    vec3 pa, pb;
    if( f.stuck && o.stick ) {
      pa = ba.position + rotate( f.anchor_a, ba.rotation );
      pb = bb.position + rotate( f.anchor_b, bb.rotation );
      for( int i = 0; i < 3; ++i ) {
        r.c0[i] = dot( r.axis[i], pa - pb );
      }
    } else {
      // both anchors over the points' midpoint, so a new point has no tangent offset
      const manifold_point &mp  = points.p[k];
      const vec3            mid = ( mp.point_a + mp.point_b ) * 0.5;
      pa                        = mid + c.m.normal * ( mp.distance * 0.5 );
      pb                        = mid - c.m.normal * ( mp.distance * 0.5 );
      r.c0[0]                   = mp.distance;
      r.c0[1]                   = 0;
      r.c0[2]                   = 0;
    }
    r.c0[0] += o.slop;
    r.arm_a = pa - ba.position;
    r.arm_b = pb - bb.position;
    for( int i = 0; i < 3; ++i ) {
      r.ang[0][i] = cross( r.arm_a, r.axis[i] );
      r.ang[1][i] = -cross( r.arm_b, r.axis[i] );
    }
    r.approach = dot(
      r.axis[0], ( ba.velocity + cross( ba.angular_velocity, r.arm_a ) ) -
                   ( bb.velocity + cross( bb.angular_velocity, r.arm_b ) )
    );
    const fp64 keep = warm_keep( o ), rub = friction_keep( o );
    r.lambda[0] = s.lambda_n * keep;
    r.lambda[1] = dot( f.lambda_t, r.axis[1] ) * keep;
    r.lambda[2] = dot( f.lambda_t, r.axis[2] ) * keep;
    for( int side = 0; side < 2; ++side ) {
      r.penalty[side][0] = s.penalty[side] * normal_keep( o );
      r.penalty[side][1] = f.penalty[side][0] * rub;
      r.penalty[side][2] = f.penalty[side][1] * rub;
    }
    return r;
  }

  // A line with last step's multiplier and stiffnesses, decayed.
  inline avbd_line line_of( fp64 c0, fp64 lambda, fp64 penalty_a, fp64 penalty_b ) {
    avbd_line l;
    l.c0         = c0;
    l.lambda     = lambda;
    l.penalty[0] = penalty_a;
    l.penalty[1] = penalty_b;
    return l;
  }

  // A pair's record: its points from the manifold, the tangents and the twist at the friction
  // centre (the mean of the points' midpoints, or while the pair sticks its anchors of the step
  // before), all multipliers and stiffnesses carried over. Built in place, as it is large.
  inline void set_contact(
    avbd_contact &c, const world &w, const contact_pair &p, const contact_points &points,
    const avbd_contact_memory &memory, uint32 pair, const avbd_options &o
  ) {
    const body &ba   = w.bodies[p.a];
    const body &bb   = w.bodies[p.b];
    const vec3  n    = p.m.normal;
    const fp64  keep = warm_keep( o ), push = normal_keep( o ), rub = friction_keep( o );
    c.a           = p.a;
    c.b           = p.b;
    c.count       = p.m.count;
    c.pair        = pair;
    c.friction    = std::sqrt( ba.friction * bb.friction );
    c.restitution = std::fmax( ba.restitution, bb.restitution );
    c.normal      = n;
    c.tangent[0]  = any_perpendicular( n );
    c.tangent[1]  = cross( n, c.tangent[0] );
    vec3 mid[manifold_point_room], centre( 0, 0, 0 );
    for( uint32 k = 0; k < c.count; ++k ) {
      const manifold_point    &mp = points.p[k];
      const avbd_point_memory &s  = memory.point[k];
      mid[k]                      = ( mp.point_a + mp.point_b ) * 0.5;
      centre                      = centre + mid[k];
      c.arm_a[k]                  = mid[k] + n * ( mp.distance * 0.5 ) - ba.position;
      c.arm_b[k]                  = mid[k] - n * ( mp.distance * 0.5 ) - bb.position;
      c.turn[k][0]                = cross( c.arm_a[k], n );
      c.turn[k][1]                = -cross( c.arm_b[k], n );
      c.approach[k]               = dot( n, ba.velocity - bb.velocity ) +
                                    dot( c.turn[k][0], ba.angular_velocity ) +
                                    dot( c.turn[k][1], bb.angular_velocity );
      c.last[k]                   = s.push;
      c.push[k]                   = line_of(
        mp.distance + o.slop, s.lambda_n * keep, s.penalty[0] * push, s.penalty[1] * push
      );
    }
    centre = centre / fp64( c.count );
    for( uint32 k = 0; k < c.count; ++k ) {
      const vec3 d = mid[k] - centre;
      c.lever[k]   = len( d - n * dot( d, n ) );
    }
    // While the pair sticks, last step's anchors give the tangent offset and the arms, but only
    // while they are still near this step's centre: on a rolling body they have turned away from
    // the contact, and arms there would torque against the roll
    const avbd_friction_memory &held      = memory.friction;
    const bool                  remembers = o.slip_memory && o.stick;
    fp64                        offset[2] = { 0, 0 };
    c.centre_a                            = centre - ba.position;
    c.centre_b                            = centre - bb.position;
    if( remembers ) {
      offset[0] = dot( c.tangent[0], held.slid );
      offset[1] = dot( c.tangent[1], held.slid );
    } else if( memory.friction.stuck && o.stick ) {
      const vec3 pa    = ba.position + rotate( memory.friction.anchor_a, ba.rotation );
      const vec3 pb    = bb.position + rotate( memory.friction.anchor_b, bb.rotation );
      const bool holds = o.stick_reach <= 0 || ( len( pa - centre ) < o.stick_reach &&
                                                 len( pb - centre ) < o.stick_reach );
      if( holds ) {
        offset[0]  = dot( c.tangent[0], pa - pb );
        offset[1]  = dot( c.tangent[1], pa - pb );
        c.centre_a = pa - ba.position;
        c.centre_b = pb - bb.position;
      }
    }
    for( int i = 0; i < 2; ++i ) {
      c.slide[i][0] = cross( c.centre_a, c.tangent[i] );
      c.slide[i][1] = -cross( c.centre_b, c.tangent[i] );
      c.drag[i]     = line_of(
        offset[i], dot( memory.friction.lambda_t, c.tangent[i] ) * keep,
        memory.friction.penalty[0][i] * rub, memory.friction.penalty[1][i] * rub
      );
      c.roll[i] = line_of(
        remembers ? dot( held.rolled, c.tangent[i] ) : 0,
        dot( memory.friction.lambda_r, c.tangent[i] ) * keep,
        memory.friction.rolling_penalty[0][i] * rub, memory.friction.rolling_penalty[1][i] * rub
      );
    }
    c.twist = line_of(
      remembers ? held.twisted : 0, memory.friction.lambda_w * keep,
      memory.friction.penalty[0][2] * rub, memory.friction.penalty[1][2] * rub
    );
    set_friction_bounds( c, o );
  }

  inline avbd_row ball_row_of(
    const world &w, const joint &j, uint32 index, const avbd_state &as, const avbd_options &o
  ) {
    const body &ba = w.bodies[j.a];
    const body &bb = w.bodies[j.b];
    avbd_row    r;
    r.spring   = false;
    r.kind     = avbd_row_ball;
    r.a        = j.a;
    r.b        = j.b;
    r.pair     = index;
    r.point    = 0;
    r.axis[0]  = vec3( 1, 0, 0 );
    r.axis[1]  = vec3( 0, 1, 0 );
    r.axis[2]  = vec3( 0, 0, 1 );
    r.arm_a    = j.local_a;
    r.arm_b    = j.local_b;
    r.friction = 0;
    r.moving   = 3;
    r.spring   = j.hertz > 0;
    r.source   = &j;
    for( int i = 0; i < 3; ++i ) {
      r.lin[i] = r.axis[i];
    }
    set_ball_jacobians( r, w );
    const vec3 d     = ( ba.position + rotate( j.local_a, ba.rotation ) ) -
                       ( bb.position + rotate( j.local_b, bb.rotation ) );
    const fp64 keep  = warm_keep( o, true );
    const vec3 l     = as.joints[index].lambda;
    const vec3 p     = as.joints[index].penalty;
    const vec3 pb    = as.joints[index].penalty_b;
    const fp64 ls[3] = { l.x, l.y, l.z }, ps[3] = { p.x, p.y, p.z }, ds[3] = { d.x, d.y, d.z };
    const fp64 pbs[3] = { pb.x, pb.y, pb.z };
    for( int i = 0; i < 3; ++i ) {
      r.c0[i]         = ds[i];
      r.lambda[i]     = ls[i] * keep;
      r.penalty[0][i] = ps[i] * o.gamma;
      r.penalty[1][i] = pbs[i] * o.gamma;
    }
    return r;
  }

  // A hinge's angular rows: the limit side the nearer bound at the step's start; multipliers and
  // stiffnesses carried over (the limit's dropped when it changes side).
  inline avbd_row hinge_row_of(
    const world &w, const joint &j, uint32 index, const avbd_state &as, const avbd_options &o
  ) {
    avbd_row r;
    r.spring   = false;
    r.kind     = avbd_row_hinge;
    r.a        = j.a;
    r.b        = j.b;
    r.pair     = index;
    r.point    = 0;
    r.source   = &j;
    r.friction = 0;
    r.side     = 0;
    if( j.limit ) {
      const fp64 a = hinge_angle( w, j );
      r.side       = a < 0.5 * ( j.lower + j.upper ) ? 1 : -1;
    }
    r.moving = 0;
    for( int i = 0; i < 3; ++i ) {
      r.lin[i]  = vec3( 0, 0, 0 );
      r.axis[i] = vec3( 0, 0, 0 );
    }
    r.arm_a = r.arm_b = vec3( 0, 0, 0 );
    // the third row's Jacobians stay 0 without a limit, so it adds nothing
    r.ang[0][2] = r.ang[1][2] = vec3( 0, 0, 0 );
    const row_eval e0         = hinge_values( w, r );
    const fp64     keep       = warm_keep( o, true );
    const vec3     l = as.joints[index].hinge_lambda, p = as.joints[index].hinge_penalty,
                   pb    = as.joints[index].hinge_penalty_b;
    const fp64     ls[3] = { l.x, l.y, as.joints[index].hinge_side == r.side ? l.z : 0 };
    const fp64     ps[3] = { p.x, p.y, p.z }, pbs[3] = { pb.x, pb.y, pb.z };
    for( int i = 0; i < 3; ++i ) {
      r.c0[i]         = e0.c[i];
      r.lambda[i]     = ls[i] * keep;
      r.penalty[0][i] = ps[i] * o.gamma;
      r.penalty[1][i] = pbs[i] * o.gamma;
    }
    return r;
  }

  // The diagonal stand-in for a ball row's second derivative in the body's rotation (the paper's
  // Eq. 17): the column norms of the row's Hessian, times the force's size.
  inline vec3 ball_hessian_diagonal( const vec3 &arm, const vec3 &axis, fp64 f ) {
    // H = ( e r^T + r e^T ) / 2 - ( e . r ) I
    const fp64 er   = dot( axis, arm );
    const fp64 e[3] = { axis.x, axis.y, axis.z }, rr[3] = { arm.x, arm.y, arm.z };
    fp64       out[3];
    for( int c = 0; c < 3; ++c ) {
      fp64 s = 0;
      for( int i = 0; i < 3; ++i ) {
        const fp64 h = 0.5 * ( e[i] * rr[c] + rr[i] * e[c] ) - ( i == c ? er : 0 );
        s += h * h;
      }
      out[c] = std::sqrt( s ) * std::fabs( f );
    }
    return vec3( out[0], out[1], out[2] );
  }

  // A body's turning energy, 1/2 w^T I w, in its own frame.
  inline fp64 turning_energy( const body &b ) {
    const vec3 wl = rotate( b.angular_velocity, conj( b.rotation ) );
    return 0.5 * dot( wl, b.inertia_local * wl );
  }

  // ---- Joint trees that touch something ----

  // Whether a pair, or a contact point's row, hits: it closes this step at more than impact_speed.
  inline bool hits( const avbd_contact &c, fp64 impact_speed, fp64 h ) {
    for( uint32 k = 0; k < c.count; ++k ) {
      if( c.approach[k] < -impact_speed && c.push[k].c0 + c.approach[k] * h < 0 ) {
        return true;
      }
    }
    return false;
  }
  inline bool hits( const avbd_row &r, fp64 impact_speed, fp64 h ) {
    return r.approach < -impact_speed && r.c0[0] + r.approach * h < 0;
  }

  // Per body: 0 without a joint, 1 in a joint tree an impact reaches this step, 2 in one that
  // moves smoothly, touching or not. Trees are bodies joined by joints alone, so a contact
  // doesn't merge them; a static body doesn't either.
  inline uint8 *smooth_trees(
    const world &w, const avbd_contact *pairs, uint32 pair_count, const avbd_row *rows, uint32 n,
    fp64 impact_speed, fp64 h, mem::arena_ref scratch
  ) {
    uint8              *state = scratch.push_array<uint8>( w.count );
    uint8              *hit   = scratch.push_array<uint8>( w.count );
    algo::disjoint_sets trees = algo::make_disjoint_sets( w.count, scratch );
    for( uint32 i = 0; i < w.count; ++i ) {
      state[i] = 0;
      hit[i]   = 0;
    }
    for( uint32 i = 0; i < pair_count; ++i ) {
      const avbd_contact &c = pairs[i];
      if( hits( c, impact_speed, h ) ) {
        hit[c.a] = hit[c.b] = 1;
      }
    }
    for( uint32 i = 0; i < n; ++i ) {
      const avbd_row &r = rows[i];
      if( r.kind == avbd_row_contact ) {
        if( hits( r, impact_speed, h ) ) {
          hit[r.a] = hit[r.b] = 1;
        }
        continue;
      }
      state[r.a] = state[r.b] = 2;
      if( r.kind == avbd_row_hinge && r.side != 0 ) {
        hit[r.a] = hit[r.b] = 1;
      }
      if( w.bodies[r.a].inverse_mass > 0 && w.bodies[r.b].inverse_mass > 0 ) {
        algo::join( trees, r.a, r.b );
      }
    }
    algo::flatten( trees );
    for( uint32 i = 0; i < w.count; ++i ) {
      if( hit[i] ) {
        hit[trees.root[i]] = 1;
      }
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      if( w.bodies[i].inverse_mass == 0 ) {
        state[i] = 0;
      } else if( state[i] == 2 && hit[trees.root[i]] ) {
        state[i] = 1;
      }
    }
    return state;
  }

  // ---- Energy restoration ----

  // What restoration needs from before the step, per body: its group (named by its first
  // body), its energy, and for the body naming a group whether that keeps energy.
  struct restore_start {
    uint32 *group;
    uint8  *keeps;
    fp64   *energy;
  };

  inline restore_start begin_restore(
    const world &w, const avbd_contact *pairs, uint32 pair_count, const avbd_row *rows, uint32 n,
    mem::arena_ref scratch
  ) {
    algo::disjoint_sets groups = algo::make_disjoint_sets( w.count, scratch );
    restore_start       s;
    s.group       = groups.root.data;
    s.keeps       = scratch.push_array<uint8>( w.count );
    s.energy      = scratch.push_array<fp64>( w.count );
    uint8 *joined = scratch.push_array<uint8>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      const body &b = w.bodies[i];
      s.keeps[i]    = 1;
      s.energy[i]   = 0;
      joined[i]     = 0;
      if( b.inverse_mass > 0 ) {
        const fp64 m = 1 / b.inverse_mass;
        s.energy[i]  = 0.5 * m * dot( b.velocity, b.velocity ) + turning_energy( b ) -
                       m * dot( w.gravity, b.position );
      }
    }
    // the groups, from the pairs and rows between moving bodies
    for( uint32 k = 0; k < pair_count; ++k ) {
      const uint32 a = pairs[k].a, b = pairs[k].b;
      s.keeps[a] = s.keeps[b] = 0;
      if( w.bodies[a].inverse_mass > 0 && w.bodies[b].inverse_mass > 0 ) {
        algo::join( groups, a, b );
      }
    }
    for( uint32 k = 0; k < n; ++k ) {
      const avbd_row &r = rows[k];
      const bool      lossless =
        ( r.kind == avbd_row_ball && !r.spring ) || ( r.kind == avbd_row_hinge && r.side == 0 );
      if( lossless ) {
        joined[r.a] = joined[r.b] = 1;
      } else {
        s.keeps[r.a] = s.keeps[r.b] = 0;
      }
      const bool again = k > 0 && rows[k - 1].a == r.a && rows[k - 1].b == r.b; // already joined
      if( !again && w.bodies[r.a].inverse_mass > 0 && w.bodies[r.b].inverse_mass > 0 ) {
        algo::join( groups, r.a, r.b );
      }
    }
    algo::flatten( groups );
    // a group keeps its energy only if all its bodies do
    for( uint32 i = 0; i < w.count; ++i ) {
      if( !s.keeps[i] || !joined[i] ) {
        s.keeps[s.group[i]] = 0;
      }
    }
    return s;
  }

  // Gives each group that keeps its energy what the step lost, by scaling its speeds. A step by
  // BDF2 (`smooth`) gives it all back, in a whip's crack more than a quarter of the kinetic
  // energy, but never more than the group has now: what is left is `owed` for the steps after. A
  // chain that hangs nearly still seems to lose more than it has when its gaps change a little,
  // and with all of that back at once it trembled without end. Another step gives back at most
  // `share` of the kinetic energy, as the first step from rest loses as much as it has, and with
  // all of that back the speed would be sqrt( 2 ) times too high.
  inline void end_restore(
    world &w, fp64 share, const restore_start &s, const uint8 *smooth, avbd_body_memory *memory,
    mem::arena_ref scratch
  ) {
    // per group: the energy to give back, and the kinetic energy now
    fp64 *lost    = scratch.push_array<fp64>( w.count );
    fp64 *kinetic = scratch.push_array<fp64>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      lost[i] = kinetic[i] = 0;
    }
    // every body of a group holds what the group is owed
    for( uint32 i = 0; i < w.count; ++i ) {
      if( s.group[i] == i && s.keeps[i] && smooth[i] ) {
        lost[i] = memory[i].owed;
      }
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      const body  &b = w.bodies[i];
      const uint32 g = s.group[i];
      if( b.inverse_mass == 0 || !s.keeps[g] ) {
        continue;
      }
      const fp64 m = 1 / b.inverse_mass;
      const fp64 k = 0.5 * m * dot( b.velocity, b.velocity ) + turning_energy( b );
      lost[g] += s.energy[i] - ( k - m * dot( w.gravity, b.position ) );
      kinetic[g] += k;
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      body        &b = w.bodies[i];
      const uint32 g = s.group[i];
      memory[i].owed = 0;
      if( b.inverse_mass == 0 || !s.keeps[g] || kinetic[g] <= 0 ) {
        continue;
      }
      const fp64 most    = smooth[i] ? kinetic[g] : share * kinetic[g];
      const fp64 gain    = std::fmin( std::fmax( lost[g], -most ), most );
      const fp64 scale   = std::sqrt( std::fmax( kinetic[g] + gain, 0.0 ) / kinetic[g] );
      b.velocity         = b.velocity * scale;
      b.angular_velocity = b.angular_velocity * scale;
      if( smooth[i] ) {
        memory[i].owed = lost[g] - gain;
      }
    }
  }

  // ---- The body solve ----

  // One body's system: its mass term plus every row touching it, with the other bodies as they
  // stand (lower triangle of lhs only). With a parent (a joint tree), also the block coupling
  // the body to its parent: each row joining the two adds sqrt( k_body k_parent ) J_body^T
  // J_parent, so the tree's whole matrix is a sum of k J^T J terms and stays positive definite.
  constexpr uint32 never_row = 0xffffffffu;

  struct body_system {
    mat6 lhs;
    vec6 rhs;
    mat6 coupling;
  };

  // What two forces across each other are scaled by to stay within a bound together.
  inline fp64 held_share( fp64 f0, fp64 f1, fp64 bound ) {
    const fp64 l2 = f0 * f0 + f1 * f1;
    return l2 > bound * bound ? bound / std::sqrt( l2 ) : 1;
  }

  // A body's matrix and right-hand side being summed: the lower triangle in 3 x 3 blocks by rows
  // (moves, turns by moves, turns), then the two halves of the right-hand side.
  struct body_sum {
    vec3 ll[3], al[3], aa[3];
    vec3 push, twist;

    // a row's angular part, with Jacobian ja, stiffness k and force f
    void add_turn( const vec3 &ja, fp64 k, fp64 f ) {
      const vec3 kja = ja * k;
      twist          = twist + ja * f;
      aa[0]          = aa[0] + kja * ja.x;
      aa[1]          = aa[1] + kja * ja.y;
      aa[2]          = aa[2] + kja * ja.z;
    }
    // and its linear one, for a row whose linear Jacobian jl isn't 0
    void add_move( const vec3 &jl, const vec3 &ja, fp64 k, fp64 f ) {
      const vec3 kjl = jl * k;
      push           = push + jl * f;
      ll[0]          = ll[0] + kjl * jl.x;
      ll[1]          = ll[1] + kjl * jl.y;
      ll[2]          = ll[2] + kjl * jl.z;
      al[0]          = al[0] + kjl * ja.x;
      al[1]          = al[1] + kjl * ja.y;
      al[2]          = al[2] + kjl * ja.z;
    }
    // A pair's points on one side of it: they share the normal, so the linear parts are added once.
    // `within` when both bodies are in one tree: both sides then take one stiffness.
    void add_points(
      const avbd_contact &c, int side, bool within, const pair_move &m, const row_alphas &alpha
    ) {
      const fp64 along = dot( c.normal, m.moved );
      fp64       k_all = 0, f_all = 0;
      vec3       lever( 0, 0, 0 ); // the sum of k ja
      for( uint32 i = 0; i < c.count; ++i ) {
        const avbd_line &l  = c.push[i];
        const vec3       ja = c.turn[i][side];
        const fp64       k  = within ? std::sqrt( l.penalty[0] * l.penalty[1] ) : l.penalty[side];
        const fp64       f  = std::fmin( k * gap_of( c, i, m, along, alpha ) + l.lambda, 0.0 );
        add_turn( ja, k, f );
        lever = lever + ja * k;
        k_all += k;
        f_all += f;
      }
      add_shared( side == 0 ? c.normal : -c.normal, lever, k_all, f_all );
    }
    // The linear part of rows with one linear Jacobian jl: their summed k, force and k ja.
    void add_shared( const vec3 &jl, const vec3 &kja, fp64 k, fp64 f ) {
      const vec3 kjl = jl * k;
      push           = push + jl * f;
      ll[0]          = ll[0] + kjl * jl.x;
      ll[1]          = ll[1] + kjl * jl.y;
      ll[2]          = ll[2] + kjl * jl.z;
      al[0]          = al[0] + jl * kja.x;
      al[1]          = al[1] + jl * kja.y;
      al[2]          = al[2] + jl * kja.z;
    }
    // A pair's friction and rolling resistance.
    void add_slide(
      const avbd_contact &c, int side, bool within, const pair_move &m, const row_alphas &alpha
    ) {
      const slide_values v    = slide_of( c, m, alpha );
      const fp64         sign = side == 0 ? 1 : -1;
      const avbd_line   *l[5] = { &c.drag[0], &c.drag[1], &c.twist, &c.roll[0], &c.roll[1] };
      const fp64         x[5] = { v.drag[0], v.drag[1], v.twist, v.roll[0], v.roll[1] };
      fp64               k[5], f[5];
      for( int i = 0; i < 5; ++i ) {
        k[i] = within ? std::sqrt( l[i]->penalty[0] * l[i]->penalty[1] ) : l[i]->penalty[side];
        f[i] = k[i] * x[i] + l[i]->lambda;
      }
      const fp64 drag = held_share( f[0], f[1], c.bound_t );
      f[2]            = std::fmin( std::fmax( f[2], -c.bound_w ), c.bound_w );
      for( int i = 0; i < 2; ++i ) {
        const vec3 ja = c.slide[i][side];
        add_turn( ja, k[i], f[i] * drag );
        add_shared( c.tangent[i] * sign, ja * k[i], k[i], f[i] * drag );
      }
      add_turn( c.normal * sign, k[2], f[2] );
      if( c.bound_r > 0 ) {
        const fp64 roll = held_share( f[3], f[4], c.bound_r );
        add_turn( c.tangent[0] * sign, k[3], f[3] * roll );
        add_turn( c.tangent[1] * sign, k[4], f[4] * roll );
      }
    }
    // A ball row's three rows at once, for the arm r, stiffnesses k along x, y and z, and the
    // force f on this body: with Jacobians e_i and r x e_i both sums have short closed forms.
    // The last three terms are the diagonal stand-in for the second derivative
    // (ball_hessian_diagonal) of all three.
    void add_ball( const vec3 &r, const vec3 &k, const vec3 &f ) {
      push          = push + f;
      twist         = twist + cross( r, f );
      const vec3 rr = r * r, q = rr * 0.25;
      const fp64 fx = std::fabs( f.x ), fy = std::fabs( f.y ), fz = std::fabs( f.z );
      const fp64 hx =
        std::sqrt( q.y + q.z ) * fx + std::sqrt( q.x + rr.y ) * fy + std::sqrt( q.x + rr.z ) * fz;
      const fp64 hy =
        std::sqrt( q.y + rr.x ) * fx + std::sqrt( q.x + q.z ) * fy + std::sqrt( q.y + rr.z ) * fz;
      const fp64 hz =
        std::sqrt( q.z + rr.x ) * fx + std::sqrt( q.z + rr.y ) * fy + std::sqrt( q.x + q.y ) * fz;
      const vec3 kx = vec3( 0, r.z, -r.y ) * k.x; // k_x ( r x e_x ), and so on
      const vec3 ky = vec3( -r.z, 0, r.x ) * k.y;
      const vec3 kz = vec3( r.y, -r.x, 0 ) * k.z;
      ll[0]         = ll[0] + vec3( k.x, 0, 0 );
      ll[1]         = ll[1] + vec3( 0, k.y, 0 );
      ll[2]         = ll[2] + vec3( 0, 0, k.z );
      al[0]         = al[0] + vec3( 0, ky.x, kz.x );
      al[1]         = al[1] + vec3( kx.y, 0, kz.y );
      al[2]         = al[2] + vec3( kx.z, ky.z, 0 );
      aa[0]         = aa[0] + vec3( k.y * rr.z + k.z * rr.y + hx, 0, 0 );
      aa[1]         = aa[1] + vec3( -kz.x * r.x, k.x * rr.z + k.z * rr.x + hy, 0 );
      aa[2]         = aa[2] + vec3( ky.x * r.x, kx.z * r.z, k.x * rr.y + k.y * rr.x + hz );
    }
  };

  // What the solve reads of the step: its rows and pairs, and per body which of them touch it
  // (in compressed rows), its predicted pose, world inertia and the mass term's 1 / step^2.
  struct step_rows {
    avbd_contact *pairs;
    avbd_row     *rows;
    const uint32 *first_pair, *pair_index;
    const uint32 *first, *index;
    vec3         *inertial;
    quat         *turn;
    mat3         *inertia;
    fp64         *weight;
  };

  // A body's sum so far: its mass term and the pairs touching it. With a tree (null for none)
  // both sides of a pair inside it take one stiffness.
  inline body_sum touched_sum(
    const body &b, uint32 i, const step_rows &s, const avbd_start &st, const avbd_options &o,
    const row_alphas &alpha, const uint32 *tree
  ) {
    const fp64  mh = s.weight[i] / b.inverse_mass, ih2 = s.weight[i];
    const mat3 &inertia = s.inertia[i];
    body_sum    sum;
    for( uint32 q = 0; q < 3; ++q ) {
      sum.ll[q] = vec3( q == 0 ? mh : 0, q == 1 ? mh : 0, q == 2 ? mh : 0 );
      sum.al[q] = vec3( 0, 0, 0 );
      sum.aa[q] = vec3( inertia( q, 0 ), inertia( q, 1 ), inertia( q, 2 ) ) * ih2;
    }
    sum.push  = ( b.position - s.inertial[i] ) * mh;
    sum.twist = inertia * rotation_delta( b.rotation, s.turn[i], o.exact_rotation ) * ih2;
    for( uint32 k = s.first_pair[i]; k < s.first_pair[i + 1]; ++k ) {
      const avbd_contact &c      = s.pairs[s.pair_index[k]];
      const int           side   = c.a == i ? 0 : 1;
      const bool          within = tree != nullptr && tree[c.a] == tree[c.b];
      const pair_move     m      = move_of( st, c );
      sum.add_points( c, side, within, m, alpha );
      if( grips( c ) ) {
        sum.add_slide( c, side, within, m, alpha );
      }
    }
    return sum;
  }

  // Every line of a pair with both its Jacobians and the stiffness the two sides share in a tree,
  // for the blocks coupling its bodies there.
  struct coupled_line {
    vec3 lin, ang[2];
    fp64 stiff;
  };
  struct coupled_lines {
    uint32       count;
    coupled_line line[9];
  };

  inline coupled_line coupled_of(
    const avbd_line &l, const vec3 &lin, const vec3 &ja, const vec3 &jb
  ) {
    return coupled_line{ lin, { ja, jb }, std::sqrt( l.penalty[0] * l.penalty[1] ) };
  }

  inline coupled_lines lines_of( const avbd_contact &c ) {
    const vec3    none( 0, 0, 0 );
    coupled_lines out;
    out.count = 0;
    for( uint32 k = 0; k < c.count; ++k ) {
      out.line[out.count++] = coupled_of( c.push[k], c.normal, c.turn[k][0], c.turn[k][1] );
    }
    if( grips( c ) ) {
      for( int i = 0; i < 2; ++i ) {
        out.line[out.count++] = coupled_of( c.drag[i], c.tangent[i], c.slide[i][0], c.slide[i][1] );
      }
      out.line[out.count++] = coupled_of( c.twist, none, c.normal, -c.normal );
    }
    for( int i = 0; i < 2 && c.bound_r > 0; ++i ) {
      out.line[out.count++] = coupled_of( c.roll[i], none, c.tangent[i], -c.tangent[i] );
    }
    return out;
  }

  // The 6 x 6 block k J_i^T J_j of a line, for the body on `side` against the other.
  inline void add_block( mat6 &to, const coupled_line &l, int side ) {
    const vec3 jl = side == 0 ? l.lin : -l.lin, ja = l.ang[side], pa = l.ang[1 - side];
    const fp64 j[6] = { jl.x, jl.y, jl.z, ja.x, ja.y, ja.z };
    const fp64 q[6] = { -jl.x, -jl.y, -jl.z, pa.x, pa.y, pa.z };
    for( int x = 0; x < 6; ++x ) {
      for( int y = 0; y < 6; ++y ) {
        to.m[x][y] += l.stiff * j[x] * q[y];
      }
    }
  }

  inline mat6 matrix_of( const body_sum &sum ) {
    mat6 out;
    for( int q = 0; q < 3; ++q ) {
      const vec3 *blocks[2] = { sum.ll, sum.al };
      for( int half = 0; half < 2; ++half ) {
        out.m[3 * half + q][0] = blocks[half][q].x;
        out.m[3 * half + q][1] = blocks[half][q].y;
        out.m[3 * half + q][2] = blocks[half][q].z;
      }
      out.m[3 + q][3] = sum.aa[q].x;
      out.m[3 + q][4] = sum.aa[q].y;
      out.m[3 + q][5] = sum.aa[q].z;
    }
    return out;
  }

  inline vec6 side_of( const body_sum &sum ) {
    return vec6{ { sum.push.x, sum.push.y, sum.push.z, sum.twist.x, sum.twist.y, sum.twist.z } };
  }

  inline body_system body_system_of(
    world &w, const avbd_start &st, const step_rows &solved, uint32 i, const avbd_options &o,
    const row_alphas &alpha, const uint32 *parent, const uint32 *tree, const uint32 *by_ball,
    uint32 pass
  ) {
    body_system   out;
    body_sum      sum   = touched_sum( w.bodies[i], i, solved, st, o, alpha, tree );
    avbd_row     *rows  = solved.rows;
    const uint32 *first = solved.first, *index = solved.index;
    if( parent != nullptr && by_ball[i] == never_row ) {
      for( int r = 0; r < 6; ++r ) {
        for( int c = 0; c < 6; ++c ) {
          out.coupling.m[r][c] = 0;
        }
      }
      for( uint32 k = solved.first_pair[i]; k < solved.first_pair[i + 1]; ++k ) {
        const avbd_contact &c    = solved.pairs[solved.pair_index[k]];
        const int           side = c.a == i ? 0 : 1;
        if( parent[i] == ( side == 0 ? c.b : c.a ) ) {
          const coupled_lines l = lines_of( c );
          for( uint32 x = 0; x < l.count; ++x ) {
            add_block( out.coupling, l.line[x], side );
          }
        }
      }
    }
    for( uint32 k = first[i]; k < first[i + 1]; ++k ) {
      avbd_row &r    = rows[index[k]];
      const int side = r.a == i ? 0 : 1;
      // a row inside a tree, a joint or links touching: both sides take one stiffness,
      // sqrt( k_a k_b ), so the tree's forces are one energy's gradient and the coupled step
      // stays consistent
      const bool within  = parent != nullptr && tree[r.a] == tree[r.b];
      const bool edge    = within && ( parent[r.a] == r.b || parent[r.b] == r.a );
      const bool coupled = edge && parent[i] == ( side == 0 ? r.b : r.a );
      if( ( parent != nullptr || o.tree_solve ) && r.kind == avbd_row_ball && r.frozen == 0 ) {
        build_ball( w, r, alpha, pass, within, side );
        sum.add_ball( r.world_arm[side], r.stiff, side == 0 ? r.force : -r.force );
        if( coupled && by_ball[i] == never_row ) {
          // -U K U_p^T with U = ( e_s, r x e_s )
          const fp64 k3[3] = { r.stiff.x, r.stiff.y, r.stiff.z };
          for( uint32 s = 0; s < 3; ++s ) {
            const vec3 e( s == 0 ? 1 : 0, s == 1 ? 1 : 0, s == 2 ? 1 : 0 );
            const vec3 ja = cross( r.world_arm[side], e ), pa = cross( r.world_arm[1 - side], e );
            const fp64 j[6] = { e.x, e.y, e.z, ja.x, ja.y, ja.z };
            const fp64 q[6] = { e.x, e.y, e.z, pa.x, pa.y, pa.z };
            for( int x = 0; x < 6; ++x ) {
              for( int y = 0; y < 6; ++y ) {
                out.coupling.m[x][y] -= k3[s] * j[x] * q[y];
              }
            }
          }
        }
        continue;
      }
      row_eval e;
      if( parent != nullptr && r.kind == avbd_row_hinge && r.seen == pass ) {
        e.c[0] = r.c.x; // its Jacobians are still the ones it was seen with
        e.c[1] = r.c.y;
        e.c[2] = r.c.z;
      } else {
        e = eval_row( w, st, r, alpha );
        if( parent != nullptr && r.kind == avbd_row_hinge ) {
          r.c    = vec3( e.c[0], e.c[1], e.c[2] );
          r.seen = pass;
        }
      }
      fp64        shared[3] = { 0, 0, 0 };
      const fp64 *stiff     = r.penalty[side];
      if( within ) {
        for( uint32 s = 0; s < 3; ++s ) {
          shared[s] = std::sqrt( r.penalty[0][s] * r.penalty[1][s] );
        }
        stiff = shared;
      }
      const row_force f = forces_of( r, e, stiff );
      for( uint32 s = 0; s < 3; ++s ) {
        const fp64 k_s = stiff[s];
        const vec3 ja  = r.ang[side][s];
        sum.add_turn( ja, k_s, f.f[s] );
        if( s < r.moving ) {
          sum.add_move( side == 0 ? r.lin[s] : -r.lin[s], ja, k_s, f.f[s] );
        }
        if( r.kind == avbd_row_ball && !r.frozen ) {
          const vec3 g = ball_hessian_diagonal( r.world_arm[side], r.axis[s], f.f[s] );
          sum.aa[0].x += g.x;
          sum.aa[1].y += g.y;
          sum.aa[2].z += g.z;
        }
        if( coupled ) {
          add_block(
            out.coupling, coupled_line{ r.lin[s], { r.ang[0][s], r.ang[1][s] }, k_s }, side
          );
        }
      }
    }
    out.lhs = matrix_of( sum );
    out.rhs = side_of( sum );
    return out;
  }

  // A body eliminated into its parent over a ball row, H(body, parent) = -U K U_p^T with
  // U = ( I, [r]x ) for the arm r on each: D^-1 U in the first three lanes, D^-1 g in the last.
  struct ball_link {
    vec4 row[6];
  };

  // Eliminates the body with matrix d and right-hand side g, held by its arm r with stiffness k
  // to the parent's arm rp. Three directions couple them, so it takes one factorisation and four
  // right-hand sides, solved side by side, and the parent gets U_p ( K U^T D^-1 U K ) U_p^T.
  inline ball_link eliminate_ball(
    const mat6 &d, const vec6 &g, const vec3 &r, const vec3 &rp, const vec3 &k, mat6 &dp, vec6 &gp
  ) {
    const factor6 f = factor6_of( d );
    ball_link     w;
    w.row[0] = vec4( 1, 0, 0, g.v[0] );
    w.row[1] = vec4( 0, 1, 0, g.v[1] );
    w.row[2] = vec4( 0, 0, 1, g.v[2] );
    w.row[3] = vec4( 0, -r.z, r.y, g.v[3] );
    w.row[4] = vec4( r.z, 0, -r.x, g.v[4] );
    w.row[5] = vec4( -r.y, r.x, 0, g.v[5] );
    for( int i = 1; i < 6; ++i ) {
      for( int j = 0; j < i; ++j ) {
        w.row[i] = w.row[i] - w.row[j] * f.l[i][j];
      }
    }
    for( int i = 5; i >= 0; --i ) {
      w.row[i] = w.row[i] * f.inv[i];
      for( int j = i + 1; j < 6; ++j ) {
        w.row[i] = w.row[i] - w.row[j] * f.l[j][i];
      }
    }
    // K U^T ( D^-1 U, D^-1 g ), then the first three columns times K
    const vec4 *a  = w.row + 3;
    const vec4  z0 = ( w.row[0] - ( a[2] * r.y - a[1] * r.z ) ) * k.x;
    const vec4  z1 = ( w.row[1] - ( a[0] * r.z - a[2] * r.x ) ) * k.y;
    const vec4  z2 = ( w.row[2] - ( a[1] * r.x - a[0] * r.y ) ) * k.z;
    const vec3  v( z0.w, z1.w, z2.w );
    const vec3  m0 = vec3( z0.x, z0.y, z0.z ) * k;
    const vec3  m1 = vec3( z1.x, z1.y, z1.z ) * k;
    const vec3  m2 = vec3( z2.x, z2.y, z2.z ) * k;
    // t = [rp]x m by rows; the turns' block takes t [rp]x^T, whose rows are rp x t's
    const vec3 t[3] = { m2 * rp.y - m1 * rp.z, m0 * rp.z - m2 * rp.x, m1 * rp.x - m0 * rp.y };
    const vec3 m[3] = { m0, m1, m2 };
    const vec3 tw   = cross( rp, v );
    for( int i = 0; i < 3; ++i ) {
      const vec3 u = cross( rp, t[i] );
      dp.m[i][0] -= m[i].x;
      dp.m[i][1] -= m[i].y;
      dp.m[i][2] -= m[i].z;
      dp.m[3 + i][0] -= t[i].x;
      dp.m[3 + i][1] -= t[i].y;
      dp.m[3 + i][2] -= t[i].z;
      dp.m[3 + i][3] -= u.x;
      dp.m[3 + i][4] -= u.y;
      dp.m[3 + i][5] -= u.z;
    }
    gp.v[0] += v.x;
    gp.v[1] += v.y;
    gp.v[2] += v.z;
    gp.v[3] += tw.x;
    gp.v[4] += tw.y;
    gp.v[5] += tw.z;
    return w;
  }

  // The eliminated body's move from its parent's: D^-1 g + D^-1 U K U_p^T dp.
  inline vec6 ball_moves( const ball_link &w, const vec3 &rp, const vec3 &k, const vec6 &dp ) {
    const vec3 along =
      vec3( dp.v[0], dp.v[1], dp.v[2] ) - cross( rp, vec3( dp.v[3], dp.v[4], dp.v[5] ) );
    const vec4 pull( along.x * k.x, along.y * k.y, along.z * k.z, 1 );
    vec6       out;
    for( int i = 0; i < 6; ++i ) {
      out.v[i] = dot( w.row[i], pull );
    }
    return out;
  }

  // a x = b for each column of b (a symmetric positive definite, lower triangle read)
  inline mat6 solve6_columns( const factor6 &f, const mat6 &b ) {
    mat6 out;
    for( int c = 0; c < 6; ++c ) {
      vec6 col;
      for( int r = 0; r < 6; ++r ) {
        col.v[r] = b.m[r][c];
      }
      const vec6 x = solve6( f, col );
      for( int r = 0; r < 6; ++r ) {
        out.m[r][c] = x.v[r];
      }
    }
    return out;
  }

  // A joint tree whose links also touch each other has loops, and the elimination along the tree
  // can't see the rows that close them. Such a tree is solved whole, by Cholesky with each body's
  // rows stored from their first nonzero block on (the factor stays within them). The bodies go
  // from the leaves to the root, so without loops a row would reach only over its children.
  // With those rows taken body by body instead, each link closed the overlap unaware of the
  // other's move, and folded hinge chains gained up to 41% energy.
  struct loop_system {
    uint32  count; // bodies
    uint32 *start; // per body: the first body its rows reach
    usize  *at;    // per body: where its 6 rows are in m, each from column 6 start to 6 i + 5
    fp64   *m;
    fp64   *rhs; // the solution after solve_loops
  };

  // Scalar row 6 i + r; its first entry is column 6 start[i].
  inline fp64 *loop_row( const loop_system &s, uint32 i, uint32 r ) {
    return s.m + s.at[i] + usize( r ) * 6 * ( i + 1 - s.start[i] );
  }

  // Adds the coupling k J_i^T J_j of a line between its bodies A and B, at places a and b.
  inline void couple_line( const loop_system &s, const coupled_line &l, uint32 a, uint32 b ) {
    const bool   later = a > b;
    const uint32 i = later ? a : b, j = later ? b : a;
    const vec3   lin = l.lin, ta = l.ang[0], tb = l.ang[1];
    const fp64   ja[6] = { lin.x, lin.y, lin.z, ta.x, ta.y, ta.z };
    const fp64   jb[6] = { -lin.x, -lin.y, -lin.z, tb.x, tb.y, tb.z };
    for( uint32 r = 0; r < 6; ++r ) {
      fp64      *to = loop_row( s, i, r ) + usize( j - s.start[i] ) * 6;
      const fp64 kr = l.stiff * ( later ? ja[r] : jb[r] );
      for( uint32 c = 0; c < 6; ++c ) {
        to[c] += kr * ( later ? jb[c] : ja[c] );
      }
    }
  }

  // The sum of a[k] b[k] over n.
  STYX_FORCE_INLINE fp64 run_product( const fp64 *a, const fp64 *b, uint32 n ) {
    uint32 k     = 0;
    fp64   total = 0;
    if( n >= 4 ) {
      f64x4 sum = take_run( a ) * take_run( b );
      for( k = 4; k + 4 <= n; k += 4 ) {
        sum = mul_add( take_run( a + k ), take_run( b + k ), sum );
      }
      total = total_of( sum );
    }
    for( ; k < n; ++k ) {
      total += a[k] * b[k];
    }
    return total;
  }

  // Factors m in place and solves for rhs. A body's 6 rows are taken together, column by column:
  // each row's next entry waits for its last one, so six at once keep the processor busy. The
  // diagonal is left inverted.
  inline void solve_loops( const loop_system &s ) {
    for( uint32 i = 0; i < s.count; ++i ) {
      const uint32 from_y = s.start[i] * 6;
      for( uint32 x = from_y; x < 6 * i + 6; ++x ) {
        const uint32 from_x = s.start[x / 6] * 6;
        const fp64  *row_x  = loop_row( s, x / 6, x % 6 );
        const uint32 from   = std::max( from_x, from_y );
        for( uint32 r = x < 6 * i ? 0 : x - 6 * i; r < 6; ++r ) {
          fp64      *row_y = loop_row( s, i, r );
          const fp64 left =
            row_y[x - from_y] -
            run_product( row_y + ( from - from_y ), row_x + ( from - from_x ), x - from );
          row_y[x - from_y] = x == 6 * i + r ? 1 / std::sqrt( left ) : left * row_x[x - from_x];
        }
      }
      for( uint32 r = 0; r < 6; ++r ) {
        const uint32 y     = 6 * i + r;
        const fp64  *row_y = loop_row( s, i, r );
        s.rhs[y] =
          ( s.rhs[y] - run_product( row_y, s.rhs + from_y, y - from_y ) ) * row_y[y - from_y];
      }
    }
    for( uint32 y = s.count * 6; y-- > 0; ) {
      const uint32 from  = s.start[y / 6] * 6;
      const fp64  *row_y = loop_row( s, y / 6, y % 6 );
      s.rhs[y] *= row_y[y - from];
      for( uint32 k = from; k < y; ++k ) {
        s.rhs[k] -= row_y[k - from] * s.rhs[y];
      }
    }
  }

  // ---- The step ----

  // How far a solved system moves its body (6 numbers: the move and the turn), the turn counted
  // at the body's bound, m.
  inline fp64 reach_of( const vec6 &dx, const body &b ) {
    return len( vec3( dx.v[0], dx.v[1], dx.v[2] ) ) +
           len( vec3( dx.v[3], dx.v[4], dx.v[5] ) ) * b.bound;
  }

  // A contact point that comes back from the other body: its normal, its arms at the step's
  // start and the speed along the normal there (below 0 approaching).
  struct bounce_point {
    uint32 a, b;
    vec3   normal, arm_a, arm_b;
    fp64   approach, restitution;
  };

  // Gives the point its bounce by an impulse, with `pushed` its normal impulse so far, held to
  // push only. Returns the new one.
  inline fp64 bounce( world &w, const avbd_start &st, const bounce_point &p, fp64 pushed ) {
    body      &ba = w.bodies[p.a];
    body      &bb = w.bodies[p.b];
    const vec3 ra = rotate( p.arm_a, ba.rotation * conj( st.rotation[p.a] ) );
    const vec3 rb = rotate( p.arm_b, bb.rotation * conj( st.rotation[p.b] ) );
    const fp64 vn = dot(
      p.normal, ( ba.velocity + cross( ba.angular_velocity, ra ) ) -
                  ( bb.velocity + cross( bb.angular_velocity, rb ) )
    );
    const vec3 ja       = cross( ra, p.normal );
    const vec3 jb       = cross( rb, p.normal );
    const fp64 mass     = effective_mass( ba, bb, ja, jb );
    const fp64 held     = std::fmax( pushed + ( -p.restitution * p.approach - vn ) * mass, 0.0 );
    const fp64 apply    = held - pushed;
    ba.velocity         = ba.velocity + p.normal * ( apply * ba.inverse_mass );
    ba.angular_velocity = ba.angular_velocity + ba.inverse_inertia * ( ja * apply );
    bb.velocity         = bb.velocity - p.normal * ( apply * bb.inverse_mass );
    bb.angular_velocity = bb.angular_velocity - bb.inverse_inertia * ( jb * apply );
    return held;
  }

  // Friction sticks when its force is below this share of its bound. One that slides is scaled to
  // the bound itself, so compared with all of it, rounding would decide.
  constexpr fp64 below_bound = 1 - 1e-9;

  // How far a pair has slid, rolled and twisted by the step's end, each since its friction last
  // gave way: a row at its bound slips, and starts again from nothing.
  inline void store_slip( const avbd_contact &c, const pair_move &m, avbd_friction_memory &to ) {
    row_alphas moved_only = {}; // the step's own move, without what it started from
    moved_only.friction   = 1;
    const slide_values v  = slide_of( c, m, moved_only );
    const fp64         r  = std::hypot( c.roll[0].lambda, c.roll[1].lambda );
    to.slid = to.rolled = vec3( 0, 0, 0 );
    to.twisted          = 0;
    if( to.stuck ) {
      to.slid =
        c.tangent[0] * ( c.drag[0].c0 + v.drag[0] ) + c.tangent[1] * ( c.drag[1].c0 + v.drag[1] );
    }
    if( r < c.bound_r * below_bound ) {
      to.rolled =
        c.tangent[0] * ( c.roll[0].c0 + v.roll[0] ) + c.tangent[1] * ( c.roll[1].c0 + v.roll[1] );
    }
    if( std::fabs( c.twist.lambda ) < c.bound_w * below_bound ) {
      to.twisted = c.twist.c0 + v.twist;
    }
  }

  // Stores a pair back to its memory for the next step.
  inline void store_contact(
    const avbd_contact &c, avbd_contact_memory &to, const avbd_start &st, const avbd_options &o
  ) {
    const row_alphas alpha = alphas_of( o, o.post_stabilise );
    const pair_move  m     = move_of( st, c );
    const fp64       along = dot( c.normal, m.moved );
    for( uint32 k = 0; k < c.count; ++k ) {
      const avbd_line   &l = c.push[k];
      avbd_point_memory &s = to.point[k];
      // the whole push, with what the last iteration's stiffness carried
      const fp64 stiff = std::fmax( l.penalty[0], l.penalty[1] );
      s.push           = std::fmax( -l.lambda - stiff * gap_of( c, k, m, along, alpha ), 0.0 );
      s.lambda_n       = l.lambda;
      s.penalty[0]     = l.penalty[0];
      s.penalty[1]     = l.penalty[1];
    }
    const fp64 f0 = c.drag[0].lambda, f1 = c.drag[1].lambda;
    to.friction.lambda_t = c.tangent[0] * f0 + c.tangent[1] * f1;
    to.friction.lambda_w = c.twist.lambda;
    to.friction.lambda_r = c.tangent[0] * c.roll[0].lambda + c.tangent[1] * c.roll[1].lambda;
    for( int side = 0; side < 2; ++side ) {
      for( int k = 0; k < 2; ++k ) {
        to.friction.penalty[side][k]         = c.drag[k].penalty[side];
        to.friction.rolling_penalty[side][k] = c.roll[k].penalty[side];
      }
      to.friction.penalty[side][2] = c.twist.penalty[side];
    }
    to.friction.stuck = c.bound_t > 0 && std::sqrt( f0 * f0 + f1 * f1 ) < c.bound_t * below_bound;
    if( o.slip_memory ) {
      store_slip( c, m, to.friction );
    }
    to.friction.anchor_a = rotate( c.centre_a, conj( st.rotation[c.a] ) );
    to.friction.anchor_b = rotate( c.centre_b, conj( st.rotation[c.b] ) );
  }

  // The impulse that a pair gave A over `h`, from its memory: a row's force on A is minus its
  // multiplier along its Jacobian.
  inline void store_impulse(
    const avbd_contact &c, const avbd_contact_memory &m, contact_impulse &to, fp64 h
  ) {
    for( uint32 k = 0; k < c.count; ++k ) {
      to.normal[k] = std::fmax( -m.point[k].lambda_n, 0.0 ) * h;
      to.given[k]  = to.normal[k];
    }
    to.friction = m.friction.lambda_t * -h;
    to.twist    = m.friction.lambda_w * -h;
    to.rolling  = m.friction.lambda_r * -h;
  }

  // Per moving body the pairs or rows that touch it, static bodies left out.
  inline algo::key_groups touching_of(
    const world &w, const algo::edge *items, uint32 count, mem::arena_ref scratch
  ) {
    algo::edge *moving = scratch.push_array<algo::edge>( count );
    for( uint32 i = 0; i < count; ++i ) {
      const uint32 a = items[i].a, b = items[i].b;
      moving[i].a = w.bodies[a].inverse_mass > 0 ? a : algo::no_group;
      moving[i].b = w.bodies[b].inverse_mass > 0 ? b : algo::no_group;
    }
    return algo::edges_by_node( { moving, count }, w.count, scratch );
  }

  struct avbd_step_info {
    uint32 colours;
  };
} // namespace solver

#include "avbd_wide.h"

namespace solver {

  // Gives a velocity that the caller changed since the last step to the past that BDF2 goes on from
  // too, as if the body had always had it. Else the change would grow to 1.5 times itself over the
  // next steps. Before the overlaps are projected: what that takes off a velocity is left to grow,
  // as folded hinge chains gained a little more energy without.
  inline void bring_past( const world &w, avbd_state &as, fp64 h ) {
    for( uint32 i = 0; i < w.count; ++i ) {
      const body       &b = w.bodies[i];
      avbd_body_memory &m = as.bodies[i];
      if( b.inverse_mass > 0 && m.has_last ) {
        const vec3 dv       = b.velocity - m.left_velocity;
        const vec3 dw       = b.angular_velocity - m.left_angular;
        m.previous_velocity = m.previous_velocity + dv;
        m.previous_angular  = m.previous_angular + dw;
        m.last_moved        = m.last_moved + dv * h;
        m.last_turned       = m.last_turned + dw * h;
      }
    }
  }

  // One solve over dt: the bodies' poses by `iterations` sweeps, velocities from the poses. The
  // contacts start from `points`. With joints_projected, the joints of trees that touch something
  // or have a limit or a spring had their errors projected away (project.h's joint_share), so the
  // solve leaves what remains alone, an alpha of 1: correcting it would turn into speed, which
  // piles of links joined by hinges fed on. Rows, adjacency and colours in scratch, given back
  // after. Called by avbd_step (solve_step.h).
  inline avbd_step_info avbd_solve(
    world &w, const contact_points *points, fp64 dt, const avbd_options &o, bool joints_projected,
    avbd_state &as, mem::arena_ref scratch
  ) {
    contact_set &cs   = w.contacts;
    joint_set   &js   = w.joints;
    const usize  mark = scratch.pos();
    const fp64   h    = dt;
    // the mass term's step: h, or 2h/3 for BDF2 (per body, from its second step)
    const fp64 hm = h * 2 / 3;
    update_inertia( w );
    // the pairs with friction per manifold, and the other rows
    uint32 row_count = js.count, most_pairs = o.friction_per_manifold ? cs.count : 0;
    for( uint32 i = 0; i < js.count; ++i ) {
      row_count += js.items[i].hinge ? 1 : 0;
    }
    for( uint32 i = 0; i < cs.count && !o.friction_per_manifold; ++i ) {
      row_count += cs.items[i].m.count;
    }
    avbd_contact *pairs     = scratch.push_array<avbd_contact>( most_pairs + 1 );
    avbd_row     *rows      = scratch.push_array<avbd_row>( row_count + 1 );
    algo::edge   *pair_ends = scratch.push_array<algo::edge>( most_pairs + 1 );
    algo::edge   *row_ends  = scratch.push_array<algo::edge>( row_count + 1 );
    avbd_start    st;
    st.position = scratch.push_array<vec3>( w.count );
    st.rotation = scratch.push_array<quat>( w.count );
    st.moved    = scratch.push_array<vec3>( w.count );
    st.turned   = scratch.push_array<vec3>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      st.position[i] = w.bodies[i].position;
      st.rotation[i] = w.bodies[i].rotation;
      st.moved[i]    = vec3( 0, 0, 0 );
      st.turned[i]   = vec3( 0, 0, 0 );
    }
    uint32 n = 0, pair_count = 0;
    for( uint32 i = 0; i < cs.count; ++i ) {
      // nothing to move between statics or asleep bodies (sleep.h)
      if( cs.items[i].m.count == 0 || both_fixed( w, cs.items[i].a, cs.items[i].b ) ) {
        continue;
      }
      if( o.friction_per_manifold ) {
        pair_ends[pair_count] = algo::edge{ cs.items[i].a, cs.items[i].b };
        set_contact( pairs[pair_count++], w, cs.items[i], points[i], as.contacts[i], i, o );
        continue;
      }
      for( uint32 k = 0; k < cs.items[i].m.count; ++k ) {
        rows[n++] = contact_row_of(
          w, cs.items[i], points[i], as.contacts[i], as.point_friction[i], i, k, o
        );
      }
    }
    for( uint32 i = 0; i < js.count; ++i ) {
      if( both_fixed( w, js.items[i].a, js.items[i].b ) ) {
        continue;
      }
      rows[n]      = ball_row_of( w, js.items[i], i, as, o );
      rows[n].seen = rows[n].built = 0;
      ++n;
      if( js.items[i].hinge ) {
        rows[n]      = hinge_row_of( w, js.items[i], i, as, o );
        rows[n].seen = rows[n].built = 0;
        ++n;
      }
    }
    for( uint32 i = 0; i < n; ++i ) {
      row_ends[i] = algo::edge{ rows[i].a, rows[i].b };
    }
    // each dynamic body's pairs and rows (adjacency in compressed rows)
    const algo::key_groups by_pair  = touching_of( w, pair_ends, pair_count, scratch );
    const algo::key_groups by_row   = touching_of( w, row_ends, n, scratch );
    const algo::key_groups lists[2] = { by_pair, by_row };
    const algo::edge      *ends[2]  = { pair_ends, row_ends };
    const uint32          *first = by_row.first.data, *index = by_row.index.data;
    // the stiffnesses' start, ramp and cap; the carried ones held between start and cap. The
    // rows a body's stiffness is shared by count points and joints, not friction rows, so friction
    // per manifold leaves the normals as they were. The alternatives count each body's
    // neighbouring bodies, or sum its rows' last multipliers.
    uint32 *shared     = scratch.push_array<uint32>( w.count );
    uint32 *neighbours = scratch.push_array<uint32>( w.count );
    uint32 *seen       = scratch.push_array<uint32>( w.count );
    fp64   *weights    = scratch.push_array<fp64>( w.count );
    fp64   *load       = scratch.push_array<fp64>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      shared[i]     = 0;
      neighbours[i] = 0;
      weights[i]    = 0;
      seen[i]       = ~0u;
      load[i]       = 0;
    }
    for( uint32 i = 0; i < pair_count; ++i ) {
      const avbd_contact &c = pairs[i];
      shared[c.a] += c.count;
      shared[c.b] += c.count;
      for( uint32 k = 0; k < c.count && o.per_side == 4; ++k ) {
        load[c.a] += std::fabs( c.push[k].lambda );
        load[c.b] += std::fabs( c.push[k].lambda );
      }
    }
    for( uint32 i = 0; i < n; ++i ) {
      const fp64 l = std::sqrt(
        rows[i].lambda[0] * rows[i].lambda[0] + rows[i].lambda[1] * rows[i].lambda[1] +
        rows[i].lambda[2] * rows[i].lambda[2]
      );
      shared[rows[i].a] += 1;
      shared[rows[i].b] += 1;
      load[rows[i].a] += l;
      load[rows[i].b] += l;
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      // the rows first, as a neighbour on a joint counts whole even if it touches too
      for( int list = 1; list >= 0; --list ) {
        for( uint32 k = lists[list].first[i]; k < lists[list].first[i + 1]; ++k ) {
          const uint32     at    = lists[list].index[k];
          const algo::edge e     = ends[list][at];
          const uint32     other = e.a == i ? e.b : e.a;
          const bool       joint = list == 1 && rows[at].kind != avbd_row_contact;
          if( seen[other] != i ) {
            seen[other] = i;
            neighbours[i] += 1;
            weights[i] += joint ? 1 : neighbour_weight( w.bodies[i], w.bodies[other] );
          }
        }
      }
    }
    // the free joint trees, for restoration and free_iterations; a free tree's joints carry the
    // share of last step's multipliers that the iterations it took then call for: with the share
    // of the cap, a chain that stops at 2 every step trembles
    const uint32  free_count = std::min( o.free_iterations, o.iterations );
    restore_start kept       = {};
    if( o.restore > 0 || free_count > 0 || joints_projected || o.stop_at > 0 ) {
      kept = begin_restore( w, pairs, pair_count, rows, n, scratch );
    }
    uint8 *is_free = scratch.push_array<uint8>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      is_free[i] = free_count > 0 && w.bodies[i].inverse_mass > 0 && kept.keeps[kept.group[i]];
    }
    if( free_count > 0 && o.joint_warm_by_iterations && o.joint_warm_alpha < 0 ) {
      const fp64 all = 1 - 1.0 / fp64( o.iterations );
      for( uint32 i = 0; i < n; ++i ) {
        if( ( is_free[rows[i].a] || is_free[rows[i].b] ) && all > 0 ) {
          const uint32 last = as.bodies[is_free[rows[i].a] ? rows[i].a : rows[i].b].taken;
          const fp64   own  = 1 - 1.0 / fp64( last > 0 ? last : free_count );
          for( int k = 0; k < 3; ++k ) {
            rows[i].lambda[k] *= own / all;
          }
        }
      }
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      as.bodies[i].taken = 0;
    }
    // the bodies that may take BDF2 this step besides the free ones
    const uint8 *tree_state =
      smooth_trees( w, pairs, pair_count, rows, n, o.impact_speed, h, scratch );
    uint8 *second = scratch.push_array<uint8>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      second[i] = is_free[i] || ( o.touch_bdf2 && o.tree_solve && tree_state[i] == 2 ) ? 1 : 0;
    }
    // the midpoint bodies: none touching a contact or an active limit, spread over the rows
    uint8 *mid = scratch.push_array<uint8>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      mid[i] = ( o.midpoint || o.trapezoid ) && w.bodies[i].inverse_mass > 0 ? 1 : 0;
    }
    for( uint32 i = 0; i < pair_count; ++i ) {
      mid[pairs[i].a] = 0;
      mid[pairs[i].b] = 0;
    }
    for( uint32 i = 0; i < n && ( o.midpoint || o.trapezoid ); ++i ) {
      const avbd_row &r = rows[i];
      if( r.kind == avbd_row_contact || ( r.kind == avbd_row_hinge && r.side != 0 ) ) {
        mid[r.a] = 0;
        mid[r.b] = 0;
      }
    }
    for( bool changed = o.midpoint || o.trapezoid; changed; ) {
      changed = false;
      for( uint32 i = 0; i < n; ++i ) {
        const avbd_row &r = rows[i];
        if(
          w.bodies[r.a].inverse_mass > 0 && w.bodies[r.b].inverse_mass > 0 && mid[r.a] != mid[r.b]
        ) {
          mid[r.a] = 0;
          mid[r.b] = 0;
          changed  = true;
        }
      }
    }
    // scaled to the mass term's step: 2h/3 under BDF2, h/2 for midpoint bodies
    const fp64 mid_step = o.trapezoid ? h * std::sqrt( o.theta_beta ) : h / 2;
    for( uint32 i = 0; i < pair_count; ++i ) {
      avbd_contact &c       = pairs[i];
      const bool    by_bdf2 = o.bdf2 || second[c.a] || second[c.b];
      const fp64    step    = by_bdf2 ? hm : h;
      const body   &ba = w.bodies[c.a], &bb = w.bodies[c.b];
      const bool    hit   = hits( c, o.impact_speed, h );
      row_share     share = share_of( w, o, shared, neighbours, weights, c.a, c.b, false, hit );
      if( o.lanes >= 4 && o.params == avbd_params_derived && o.per_side >= 2 && o.per_side != 4 ) {
        set_pair_stiffness( c, ba, bb, o, step, share );
        continue;
      }
      for( int k = 0; k < 2; ++k ) {
        set_line_stiffness(
          c.drag[k],
          stiffness_of(
            ba, bb, c.slide[k][0], c.slide[k][1], 1, o, step, share, o.start_scale, o.friction_ramp
          )
        );
        set_line_stiffness(
          c.roll[k],
          stiffness_of( ba, bb, c.tangent[k], c.tangent[k], 0, o, step, share, o.start_scale, 1 )
        );
      }
      set_line_stiffness(
        c.twist, stiffness_of(
                   ba, bb, c.normal, c.normal, 0, o, step, share, o.start_scale, o.friction_ramp
                 )
      );
      for( uint32 k = 0; k < c.count; ++k ) {
        if( o.per_side == 4 ) {
          share = by_load(
            share_of( w, o, shared, neighbours, weights, c.a, c.b, false, hit ), load, c.a, c.b,
            std::fabs( c.push[k].lambda )
          );
        }
        set_line_stiffness(
          c.push[k],
          stiffness_of( ba, bb, c.turn[k][0], c.turn[k][1], 1, o, step, share, o.normal_start, 1 )
        );
      }
    }
    for( uint32 i = 0; i < n; ++i ) {
      avbd_row &r = rows[i];
      r.projected = joints_projected && ( r.kind == avbd_row_ball || r.kind == avbd_row_hinge ) &&
                    !kept.keeps[kept.group[w.bodies[r.a].inverse_mass > 0 ? r.a : r.b]];
      r.frozen    = o.shake && ( r.kind == avbd_row_ball || r.kind == avbd_row_hinge ) ?
                      ( o.shake_average ? 2 : 1 ) :
                      0;
      const bool touching = r.kind == avbd_row_contact;
      const bool hit      = touching && hits( r, o.impact_speed, h );
      row_share  share    = share_of( w, o, shared, neighbours, weights, r.a, r.b, !touching, hit );
      if( o.per_side == 4 && r.kind == avbd_row_contact ) {
        const fp64 l = std::sqrt(
          r.lambda[0] * r.lambda[0] + r.lambda[1] * r.lambda[1] + r.lambda[2] * r.lambda[2]
        );
        share = by_load( share, load, r.a, r.b, l );
      }
      const bool by_bdf2  = o.bdf2 || second[r.a] || second[r.b];
      const fp64 row_step = mid[r.a] || mid[r.b] ? mid_step : by_bdf2 ? hm : h;
      set_row_stiffness( r, w, o, row_step, share );
      if( r.kind == avbd_row_ball && r.spring ) {
        set_spring( r, w, row_step, by_bdf2 && !mid[r.a] && !mid[r.b] ? &as : nullptr );
      }
    }
    // greedy colouring of the dynamic bodies, in index order
    uint32 *colour  = scratch.push_array<uint32>( w.count );
    uint32  colours = 0;
    for( uint32 i = 0; i < w.count; ++i ) {
      colour[i] = 64;
      if( w.bodies[i].inverse_mass == 0 ) {
        continue;
      }
      uint64 used = 0;
      for( int list = 0; list < 2; ++list ) {
        for( uint32 k = lists[list].first[i]; k < lists[list].first[i + 1]; ++k ) {
          const algo::edge e     = ends[list][lists[list].index[k]];
          const uint32     other = e.a == i ? e.b : e.a;
          if( colour[other] < 64 && other < i ) {
            used |= uint64( 1 ) << colour[other];
          }
        }
      }
      uint32 c = 0;
      while( c < 63 && ( used & ( uint64( 1 ) << c ) ) != 0 ) {
        ++c;
      }
      colour[i] = c;
      colours   = c + 1 > colours ? c + 1 : colours;
    }
    // a body with no rows is only pulled to its predicted pose, so it is set there once below
    // and not swept
    // with statics_last, bodies touching a static body are swept after all others (still colour
    // by colour), so the ground has the last word, as Box2D solves static contacts last
    uint8 *on_static = scratch.push_array<uint8>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      on_static[i] = 0;
    }
    for( int list = 0; list < 2 && o.statics_last; ++list ) {
      for( uint32 i = 0; i < ( list == 0 ? pair_count : n ); ++i ) {
        const algo::edge e = ends[list][i];
        if( w.bodies[e.a].inverse_mass == 0 ) {
          on_static[e.b] = 1;
        }
        if( w.bodies[e.b].inverse_mass == 0 ) {
          on_static[e.a] = 1;
        }
      }
    }
    // the order: by static or not, then colour, then index
    uint8  *held = scratch.push_array<uint8>( w.count ); // touched by a pair or a row
    uint32 *key  = scratch.push_array<uint32>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      held[i] = by_pair.first[i + 1] > by_pair.first[i] || first[i + 1] > first[i] ? 1 : 0;
      key[i]  = held[i] ? on_static[i] * colours + colour[i] : algo::no_group;
    }
    const algo::key_groups swept_by = algo::group_by_key( { key, w.count }, 2 * colours, scratch );
    const uint32           most_swept = uint32( swept_by.index.count );
    uint32                *order      = swept_by.index.data;
    uint32                 count      = most_swept;
    // joint trees for tree_solve: a breadth-first search over the joint rows between moving
    // bodies; each tree's bodies in search order (parents before children), a joint closing a
    // loop left to couple as in the sweep. Trees of two or more bodies leave the colour order.
    const uint32 never     = 0xffffffffu;
    uint32      *parent    = scratch.push_array<uint32>( w.count );
    uint32      *tree_body = scratch.push_array<uint32>( w.count + 1 );
    uint32      *tree_from = scratch.push_array<uint32>( w.count + 1 );
    uint32       trees = 0, in_trees = 0;
    if( o.tree_solve || free_count > 0 ) {
      uint8 *visited = scratch.push_array<uint8>( w.count );
      for( uint32 i = 0; i < w.count; ++i ) {
        visited[i] = 0;
        parent[i]  = never;
      }
      for( uint32 root = 0; root < w.count; ++root ) {
        if( visited[root] || w.bodies[root].inverse_mass == 0 ) {
          continue;
        }
        const uint32 start    = in_trees;
        visited[root]         = 1;
        tree_body[in_trees++] = root;
        for( uint32 q = start; q < in_trees; ++q ) {
          const uint32 i = tree_body[q];
          for( uint32 k = first[i]; k < first[i + 1]; ++k ) {
            const avbd_row &r = rows[index[k]];
            if( r.kind != avbd_row_ball && r.kind != avbd_row_hinge ) {
              continue;
            }
            const uint32 j = r.a == i ? r.b : r.a;
            if( visited[j] || w.bodies[j].inverse_mass == 0 ) {
              continue;
            }
            visited[j]            = 1;
            parent[j]             = i;
            tree_body[in_trees++] = j;
          }
        }
        if( is_free[root] ? false : !o.tree_solve || in_trees - start < 2 ) {
          for( uint32 q = start; q < in_trees; ++q ) {
            parent[tree_body[q]]  = never;
            visited[tree_body[q]] = 2;
          }
          in_trees      = start; // a lone body, or a tree not to be solved as one, is swept
          visited[root] = 2;
          continue;
        }
        tree_from[trees++] = start;
      }
      tree_from[trees] = in_trees;
      uint32 swept     = 0;
      for( uint32 q = 0; q < count; ++q ) {
        if( visited[order[q]] != 1 ) {
          order[swept++] = order[q];
        }
      }
      count = swept;
    }
    mat6      *tree_lhs  = scratch.push_array<mat6>( in_trees + 1 );
    mat6      *tree_x    = scratch.push_array<mat6>( in_trees + 1 );
    vec6      *tree_rhs  = scratch.push_array<vec6>( in_trees + 1 );
    vec6      *tree_dx   = scratch.push_array<vec6>( in_trees + 1 );
    ball_link *tree_ball = scratch.push_array<ball_link>( in_trees + 1 );
    uint32    *slot      = scratch.push_array<uint32>( w.count );
    uint32    *tree      = scratch.push_array<uint32>( w.count ); // which tree, never for none
    for( uint32 i = 0; i < w.count; ++i ) {
      tree[i] = never;
    }
    for( uint32 t = 0; t < trees; ++t ) {
      for( uint32 q = tree_from[t]; q < tree_from[t + 1]; ++q ) {
        tree[tree_body[q]] = t;
      }
    }
    for( uint32 q = 0; q < in_trees; ++q ) {
      slot[tree_body[q]] = q;
    }
    // the bodies held to their parent by a ball row alone, whose elimination is short: that row
    uint32 *by_ball = scratch.push_array<uint32>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      by_ball[i] = never_row;
    }
    for( uint32 pass = 0; pass < 2 && in_trees > 0; ++pass ) {
      for( uint32 k = 0; k < n; ++k ) {
        const uint32 a = rows[k].a, b = rows[k].b;
        if( tree[a] == never || tree[a] != tree[b] ) {
          continue;
        }
        const uint32 child = parent[a] == b ? a : parent[b] == a ? b : never;
        if( child == never ) {
          continue;
        }
        const bool ball = rows[k].kind == avbd_row_ball && rows[k].frozen == 0;
        if( pass == 0 && ball ) {
          by_ball[child] = k;
        }
        if( pass == 1 && by_ball[child] != k ) {
          by_ball[child] = never_row;
        }
      }
    }
    for( uint32 k = 0; k < pair_count && in_trees > 0; ++k ) {
      const uint32 a = pairs[k].a, b = pairs[k].b;
      if( tree[a] != never && tree[a] == tree[b] && ( parent[a] == b || parent[b] == a ) ) {
        by_ball[parent[a] == b ? a : b] = never_row;
      }
    }
    // the trees with loops, their storage and the rows inside each (joints and links touching)
    loop_system *loops      = scratch.push_array<loop_system>( trees + 1 );
    uint32      *loop_first = scratch.push_array<uint32>( trees + 1 );          // into loop_rows
    uint32      *loop_rows  = scratch.push_array<uint32>( n + pair_count + 1 ); // n on: pairs
    for( uint32 t = 0; t <= trees; ++t ) {
      loops[t].count = 0;
      loop_first[t]  = 0;
    }
    for( int list = 0; list < 2 && in_trees > 0; ++list ) {
      for( uint32 k = 0; k < ( list == 0 ? pair_count : n ); ++k ) {
        const uint32 a = ends[list][k].a, b = ends[list][k].b;
        if( tree[a] != never && tree[a] == tree[b] && parent[a] != b && parent[b] != a ) {
          const uint32 t = tree[a];
          loops[t].count = tree_from[t + 1] - tree_from[t];
        }
      }
    }
    uint32 inside = 0;
    for( uint32 t = 0; t < trees; ++t ) {
      loop_system &l = loops[t];
      loop_first[t]  = inside;
      if( l.count == 0 ) {
        continue;
      }
      const uint32 last = tree_from[t + 1] - 1; // the leaves' end, first in the order
      l.start           = scratch.push_array<uint32>( l.count );
      l.at              = scratch.push_array<usize>( l.count );
      l.rhs             = scratch.push_array<fp64>( usize( l.count ) * 6 );
      for( uint32 i = 0; i < l.count; ++i ) {
        l.start[i] = i;
      }
      for( uint32 k = 0; k < n + pair_count; ++k ) {
        const algo::edge e = k < n ? row_ends[k] : pair_ends[k - n];
        if( tree[e.a] == t && tree[e.b] == t ) {
          const uint32 a = last - slot[e.a], b = last - slot[e.b];
          loop_rows[inside++]       = k;
          l.start[std::max( a, b )] = std::min( l.start[std::max( a, b )], std::min( a, b ) );
        }
      }
      usize size = 0;
      for( uint32 i = 0; i < l.count; ++i ) {
        l.at[i] = size;
        size += usize( i + 1 - l.start[i] ) * 36;
      }
      l.m = scratch.push_array<fp64>( size );
    }
    loop_first[trees] = inside;
    // the world inertias, held through the step, and the predicted poses; the bodies start from
    // VBD's adaptive guess
    mat3 *inertia  = scratch.push_array<mat3>( w.count );
    vec3 *inertial = scratch.push_array<vec3>( w.count );
    quat *turn     = scratch.push_array<quat>( w.count );
    fp64 *weight   = scratch.push_array<fp64>( w.count ); // the mass term's 1 / step^2
    // BDF2 only for bodies moving smoothly: its velocity remembers last step's move, so a body
    // stopped by a contact or a hinge's limit would come out of it at half its old speed back;
    // those take implicit Euler for the step
    uint8 *smooth = scratch.push_array<uint8>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      smooth[i] = ( o.bdf2 || second[i] ) && as.bodies[i].has_last && !mid[i] ? 1 : 0;
      as.jointed_steps += tree_state[i] != 0 ? 1 : 0;
      as.second_steps += tree_state[i] != 0 && smooth[i] ? 1 : 0;
    }
    for( uint32 i = 0; i < pair_count && o.bdf2; ++i ) {
      smooth[pairs[i].a] = 0;
      smooth[pairs[i].b] = 0;
    }
    for( uint32 i = 0; i < n && o.bdf2; ++i ) {
      const avbd_row &r = rows[i];
      if( r.kind == avbd_row_contact || ( r.kind == avbd_row_hinge && r.side != 0 ) ) {
        smooth[r.a] = 0;
        smooth[r.b] = 0;
      }
    }
    const fp64 g2 = dot( w.gravity, w.gravity );
    for( uint32 i = 0; i < w.count; ++i ) {
      body &b = w.bodies[i];
      if( b.inverse_mass == 0 ) {
        continue;
      }
      const mat3 rm = mat3( b.rotation );
      inertia[i]    = rm * b.inertia_local * transpose( rm );
      // implicit Euler over h, or over h/2 to the middle for a midpoint body
      const fp64 hs = mid[i] && !o.trapezoid ? h / 2 : h;
      inertial[i]   = b.position + b.velocity * hs + w.gravity * ( hs * hs );
      const vec3 spin =
        o.gyroscopic && b.gyroscopic ? gyroscopic_step( b, hs ) : b.angular_velocity;
      turn[i]   = rotation_step( b.rotation, spin, hs, o.exact_rotation );
      weight[i] = smooth[i] ? 1 / ( hm * hm ) : 1 / ( hs * hs );
      if( mid[i] && o.trapezoid ) {
        // x + h v + h^2 g / 2, the turn alike, against a mass term of 2 / h^2
        inertial[i] = b.position + b.velocity * h + w.gravity * ( o.theta_beta * h * h );
        const vec3 rot =
          b.angular_velocity * h + ( spin - b.angular_velocity ) * ( o.theta_beta * h );
        turn[i]   = rotation_step( b.rotation, rot, 1, o.exact_rotation );
        weight[i] = 1 / ( o.theta_beta * h * h );
      }
      if( smooth[i] ) {
        // x + dx_last / 3 + (2h/3) (4 v - v_last) / 3 + (2h/3)^2 g, and the turn alike
        inertial[i] = b.position + as.bodies[i].last_moved / 3 +
                      ( b.velocity * 4 - as.bodies[i].previous_velocity ) * ( hm / 3 ) +
                      w.gravity * ( hm * hm );
        // the gyroscopic step's change over h is an acceleration, taken as gravity is
        const vec3 rot = as.bodies[i].last_turned / 3 +
                         ( b.angular_velocity * 4 - as.bodies[i].previous_angular ) * ( hm / 3 ) +
                         ( spin - b.angular_velocity ) * ( hm * hm / h );
        turn[i]        = rotation_step( b.rotation, rot, 1, o.exact_rotation );
      }
      as.bodies[i].previous_angular = b.angular_velocity;
      const vec3 acc                = ( b.velocity - as.bodies[i].previous_velocity ) / h;
      fp64       wt                 = g2 > 0 ? dot( acc, w.gravity ) / g2 : 0;
      wt = std::isfinite( wt ) ? std::fmin( std::fmax( wt, 0.0 ), 1.0 ) : 0;
      as.bodies[i].previous_velocity = b.velocity;
      b.position                     = b.position + b.velocity * hs + w.gravity * ( wt * hs * hs );
      b.rotation                     = turn[i];
      if( !held[i] ) {
        b.position = inertial[i];
      }
      st.moved[i]  = b.position - st.position[i];
      st.turned[i] = rotation_delta( b.rotation, st.rotation[i], o.exact_rotation );
    }
    const step_rows solved = { pairs,   rows,  by_pair.first.data, by_pair.index.data,
                               first,   index, inertial,           turn,
                               inertia, weight };
    // with stop_at: the bodies of the groups that are done, whether a group moved in the sweep
    const bool stops =
      ( o.stop_at > 0 || ( free_count > 0 && o.free_stop_at > 0 ) ) && !o.post_stabilise;
    uint8 *done       = scratch.push_array<uint8>( w.count );
    uint8 *stirred    = scratch.push_array<uint8>( w.count );
    uint32 iterations = o.iterations; // fewer once every group is done
    for( uint32 i = 0; i < w.count; ++i ) {
      done[i]    = w.bodies[i].inverse_mass == 0 ? 1 : 0;
      stirred[i] = 0;
    }
    wide_sweep      wide = make_wide_sweep( w, st, solved, order, count, key, colour, o, scratch );
    const wide_stop stop = { stops, o.stop_at, kept.group, done, stirred };
    // the pairs updated one at a time: those a moving body not in lanes reads
    uint8 *by_pair_alone = scratch.push_array<uint8>( pair_count + 1 );
    for( uint32 i = 0; i < pair_count; ++i ) {
      const uint32 a = pair_ends[i].a, b = pair_ends[i].b;
      by_pair_alone[i] = ( w.bodies[a].inverse_mass > 0 && !wide.in_lanes[a] ) ||
                             ( w.bodies[b].inverse_mass > 0 && !wide.in_lanes[b] ) ?
                           1 :
                           0;
    }
    for( uint32 it = 0; it < iterations + ( o.post_stabilise ? 1 : 0 ); ++it ) {
      const row_alphas alpha = alphas_of( o, it >= o.iterations );
      const uint32     pass  = it + 1;
      // the joint trees, each as one block: every body's system with the others as they stand,
      // the leaves eliminated into their parents (Schur complements), the root solved, then the
      // moves back out to the leaves
      for( uint32 t = 0; t < trees; ++t ) {
        const uint32 from = tree_from[t], to = tree_from[t + 1];
        if( ( is_free[tree_body[from]] && it >= free_count ) || done[tree_body[from]] ) {
          continue;
        }
        for( uint32 q = from; q < to; ++q ) {
          const uint32      i = tree_body[q];
          const body_system bs =
            body_system_of( w, st, solved, i, o, alpha, parent, tree, by_ball, pass );
          tree_lhs[q] = bs.lhs;
          tree_rhs[q] = bs.rhs;
          tree_x[q]   = bs.coupling; // H(body, parent) until eliminated
        }
        const loop_system &l = loops[t];
        if( l.count > 0 ) {
          const usize size = l.at[l.count - 1] + usize( l.count - l.start[l.count - 1] ) * 36;
          for( usize k = 0; k < size; ++k ) {
            l.m[k] = 0;
          }
          for( uint32 i = 0; i < l.count; ++i ) {
            const uint32 q = to - 1 - i;
            for( uint32 r = 0; r < 6; ++r ) {
              fp64 *own        = loop_row( l, i, r ) + usize( i - l.start[i] ) * 6;
              l.rhs[6 * i + r] = tree_rhs[q].v[r];
              for( uint32 c = 0; c <= r; ++c ) {
                own[c] = tree_lhs[q].m[r][c];
              }
            }
          }
          for( uint32 k = loop_first[t]; k < loop_first[t + 1]; ++k ) {
            if( loop_rows[k] >= n ) {
              const avbd_contact &c     = pairs[loop_rows[k] - n];
              const coupled_lines lines = lines_of( c );
              for( uint32 x = 0; x < lines.count; ++x ) {
                couple_line( l, lines.line[x], to - 1 - slot[c.a], to - 1 - slot[c.b] );
              }
              continue;
            }
            avbd_row &r = rows[loop_rows[k]];
            if( r.kind == avbd_row_ball && r.frozen == 0 ) {
              set_ball_jacobians( r, w );
            }
            for( int x = 0; x < 3; ++x ) {
              const coupled_line line =
                { r.lin[x],
                  { r.ang[0][x], r.ang[1][x] },
                  std::sqrt( r.penalty[0][x] * r.penalty[1][x] ) };
              couple_line( l, line, to - 1 - slot[r.a], to - 1 - slot[r.b] );
            }
          }
          solve_loops( l );
          for( uint32 i = 0; i < l.count; ++i ) {
            for( uint32 r = 0; r < 6; ++r ) {
              tree_dx[to - 1 - i].v[r] = l.rhs[6 * i + r];
            }
          }
        }
        for( uint32 q = to - 1; q > from && l.count == 0; --q ) {
          const uint32 pq = slot[parent[tree_body[q]]];
          if( by_ball[tree_body[q]] != never_row ) {
            const avbd_row &r    = rows[by_ball[tree_body[q]]];
            const int       side = r.a == tree_body[q] ? 0 : 1;
            tree_ball[q]         = eliminate_ball(
              tree_lhs[q], tree_rhs[q], r.world_arm[side], r.world_arm[1 - side], r.stiff,
              tree_lhs[pq], tree_rhs[pq]
            );
            continue;
          }
          const mat6    hbp = tree_x[q];
          const factor6 f   = factor6_of( tree_lhs[q] );
          const mat6    x   = solve6_columns( f, hbp ); // D^-1 H(body, parent)
          const vec6    y   = solve6( f, tree_rhs[q] ); // D^-1 g
          for( int r = 0; r < 6; ++r ) {
            for( int c = 0; c <= r; ++c ) {
              fp64 sum = 0;
              for( int k = 0; k < 6; ++k ) {
                sum += hbp.m[k][r] * x.m[k][c];
              }
              tree_lhs[pq].m[r][c] -= sum;
            }
            fp64 sum = 0;
            for( int k = 0; k < 6; ++k ) {
              sum += x.m[k][r] * tree_rhs[q].v[k];
            }
            tree_rhs[pq].v[r] -= sum;
          }
          tree_x[q]   = x;
          tree_rhs[q] = y;
        }
        if( l.count == 0 ) {
          tree_dx[from] = solve6( tree_lhs[from], tree_rhs[from] );
        }
        for( uint32 q = from + 1; q < to && l.count == 0; ++q ) {
          const vec6  &dp   = tree_dx[slot[parent[tree_body[q]]]];
          const uint32 ball = by_ball[tree_body[q]];
          if( ball != never_row ) {
            const int side = rows[ball].a == tree_body[q] ? 0 : 1;
            tree_dx[q] =
              ball_moves( tree_ball[q], rows[ball].world_arm[1 - side], rows[ball].stiff, dp );
            continue;
          }
          for( int r = 0; r < 6; ++r ) {
            fp64 sum = tree_rhs[q].v[r];
            for( int k = 0; k < 6; ++k ) {
              sum -= tree_x[q].m[r][k] * dp.v[k];
            }
            tree_dx[q].v[r] = sum;
          }
        }
        for( uint32 q = from; q < to; ++q ) {
          const uint32 i  = tree_body[q];
          body        &b  = w.bodies[i];
          const vec6  &dx = tree_dx[q];
          if( stops && reach_of( dx, b ) >= ( is_free[i] ? o.free_stop_at : o.stop_at ) ) {
            stirred[kept.group[i]] = 1;
          }
          b.position = b.position - vec3( dx.v[0], dx.v[1], dx.v[2] );
          b.rotation =
            rotation_step( b.rotation, -vec3( dx.v[3], dx.v[4], dx.v[5] ), 1, o.exact_rotation );
          st.moved[i]  = b.position - st.position[i];
          st.turned[i] = rotation_delta( b.rotation, st.rotation[i], o.exact_rotation );
          ++as.bodies[i].solves;
          ++as.bodies[i].taken;
        }
      }
      // the other bodies, colour by colour
      for( uint32 run = 0; run < wide.run_count; ++run ) {
        sweep_run( wide, wide.runs[run], stop, o, as.bodies );
        for( uint32 q = wide.runs[run].single; q < wide.runs[run].single_end; ++q ) {
          const uint32 i = wide.single[q];
          if( done[i] ) {
            continue;
          }
          body &b = w.bodies[i];
          vec6  dx;
          if( first[i + 1] == first[i] ) {
            // pairs alone, as most: no joint to evaluate
            const body_sum sum = touched_sum( b, i, solved, st, o, alpha, nullptr );
            dx                 = solve6( matrix_of( sum ), side_of( sum ) );
          } else {
            const body_system bs =
              body_system_of( w, st, solved, i, o, alpha, nullptr, nullptr, nullptr, pass );
            dx = solve6( bs.lhs, bs.rhs );
          }
          if( stops && reach_of( dx, b ) >= ( is_free[i] ? o.free_stop_at : o.stop_at ) ) {
            stirred[kept.group[i]] = 1;
          }
          b.position = b.position - vec3( dx.v[0], dx.v[1], dx.v[2] );
          b.rotation =
            rotation_step( b.rotation, -vec3( dx.v[3], dx.v[4], dx.v[5] ), 1, o.exact_rotation );
          st.moved[i]  = b.position - st.position[i];
          st.turned[i] = rotation_delta( b.rotation, st.rotation[i], o.exact_rotation );
          ++as.bodies[i].solves;
          ++as.bodies[i].taken;
        }
      }
      if( it < o.iterations ) {
        update_wide( wide, done, o );
        for( uint32 i = 0; i < pair_count; ++i ) {
          if( by_pair_alone[i] && ( !done[pair_ends[i].a] || !done[pair_ends[i].b] ) ) {
            update_contact( pairs[i], st, o, alpha );
          }
        }
        for( uint32 i = 0; i < n; ++i ) {
          if( done[rows[i].a] && done[rows[i].b] ) {
            continue;
          }
          // a free tree that is done keeps its joints' multipliers
          if( it >= free_count && ( is_free[rows[i].a] || is_free[rows[i].b] ) ) {
            continue;
          }
          const bool joint = rows[i].kind == avbd_row_ball || rows[i].kind == avbd_row_hinge;
          row_eval   e;
          if( rows[i].kind == avbd_row_ball && rows[i].frozen == 0 ) {
            if( rows[i].spring && it + 1 >= iterations ) {
              continue; // nothing to update, and no iteration left to read its values
            }
            const vec3 c = ball_error( w, rows[i], alpha );
            e.c[0]       = c.x;
            e.c[1]       = c.y;
            e.c[2]       = c.z;
          } else {
            e = eval_row( w, st, rows[i], alpha );
          }
          if( joint && it + 1 < o.iterations ) {
            // the trees go first in the next iteration, so these still hold there
            rows[i].c    = vec3( e.c[0], e.c[1], e.c[2] );
            rows[i].seen = pass + 1;
          }
          update_row( rows[i], e );
        }
      }
      // never after the first sweep, which starts from a guess
      if( stops && it > 0 && it + 1 < iterations ) {
        bool any = false;
        for( uint32 i = 0; i < w.count; ++i ) {
          // a free tree out of its own iterations is done too
          if( !stirred[kept.group[i]] || ( is_free[i] && it + 1 >= free_count ) ) {
            done[i] = 1;
          }
          any = any || !done[i];
        }
        if( !any ) {
          iterations = it + 1;
        }
      }
      for( uint32 i = 0; i < w.count && stops; ++i ) {
        stirred[i] = 0;
      }
      if( it + 1 == iterations ) {
        store_wide( wide, w, st );
        for( uint32 i = 0; i < w.count; ++i ) {
          body &b = w.bodies[i];
          if( b.inverse_mass == 0 ) {
            continue;
          }
          if( mid[i] && o.trapezoid ) {
            b.velocity =
              ( st.moved[i] - b.velocity * ( h * ( 1 - o.theta_beta ) ) ) / ( o.theta_beta * h );
            b.angular_velocity =
              ( st.turned[i] - b.angular_velocity * ( h * ( 1 - o.theta_beta ) ) ) /
              ( o.theta_beta * h );
          } else if( mid[i] ) {
            // the step's end twice as far as the middle; v = 2 (x1 - x0) / h - v0
            b.velocity         = st.moved[i] * ( 4 / h ) - b.velocity;
            b.angular_velocity = st.turned[i] * ( 4 / h ) - b.angular_velocity;
            b.position         = st.position[i] + st.moved[i] * 2;
            b.rotation   = rotation_step( st.rotation[i], st.turned[i] * 2, 1, o.exact_rotation );
            st.moved[i]  = b.position - st.position[i];
            st.turned[i] = rotation_delta( b.rotation, st.rotation[i], o.exact_rotation );
          } else if( smooth[i] ) {
            b.velocity         = ( st.moved[i] * 3 - as.bodies[i].last_moved ) / ( 2 * h );
            b.angular_velocity = ( st.turned[i] * 3 - as.bodies[i].last_turned ) / ( 2 * h );
          } else {
            b.velocity         = st.moved[i] / h;
            b.angular_velocity = st.turned[i] / h;
          }
          as.bodies[i].last_moved  = st.moved[i];
          as.bodies[i].last_turned = st.turned[i];
          // with free_iterations, a step that touched something is no past for BDF2; with
          // touch_bdf2, only one with an impact isn't
          as.bodies[i].has_last = free_count == 0 || second[i] ? 1 : 0;
        }
      }
    }
    if( o.restore > 0 ) {
      end_restore( w, o.restore, kept, smooth, as.bodies, scratch );
    }
    // restitution: each point that approached faster than the threshold and pushed gets its
    // normal velocity set to -e times its approach, by impulses on top of the step's own
    // (-lambda h), the total held to push only
    fp64 *pushed  = nullptr; // the points' normal impulses so far
    bool  bounces = false;
    for( uint32 i = 0; i < w.count && o.restitution && !bounces; ++i ) {
      bounces = w.bodies[i].restitution > 0;
    }
    if( bounces ) {
      pushed = scratch.push_array<fp64>( n + usize( pair_count ) * manifold_point_room + 1 );
      for( uint32 i = 0; i < n; ++i ) {
        pushed[i] = -rows[i].lambda[0] * h;
      }
      for( uint32 i = 0; i < pair_count; ++i ) {
        for( uint32 k = 0; k < pairs[i].count; ++k ) {
          pushed[n + i * manifold_point_room + k] = -pairs[i].push[k].lambda * h;
        }
      }
      for( uint32 it = 0; it < o.restitution_iterations; ++it ) {
        for( uint32 i = 0; i < pair_count; ++i ) {
          const avbd_contact &c = pairs[i];
          for( uint32 k = 0; k < c.count && c.restitution > 0; ++k ) {
            if( c.approach[k] <= -o.restitution_threshold && c.push[k].lambda < 0 ) {
              const bounce_point p = { c.a,        c.b,           c.normal,     c.arm_a[k],
                                       c.arm_b[k], c.approach[k], c.restitution };
              pushed[n + i * manifold_point_room + k] =
                bounce( w, st, p, pushed[n + i * manifold_point_room + k] );
            }
          }
        }
        for( uint32 i = 0; i < n; ++i ) {
          const avbd_row &r = rows[i];
          if(
            r.kind == avbd_row_contact && r.restitution > 0 &&
            r.approach <= -o.restitution_threshold && r.lambda[0] < 0
          ) {
            const bounce_point p = { r.a,     r.b,        r.axis[0],    r.arm_a,
                                     r.arm_b, r.approach, r.restitution };
            pushed[i]            = bounce( w, st, p, pushed[i] );
          }
        }
      }
    }
    // store the pairs and rows back, and for the world what each gave: its force over the whole
    // step, of which this may be one of o.steps parts
    const fp64 whole = h * o.steps;
    for( uint32 i = 0; i < pair_count; ++i ) {
      const uint32 at = pairs[i].pair;
      store_contact( pairs[i], as.contacts[at], st, o );
      store_impulse( pairs[i], as.contacts[at], cs.items[at].impulse, whole );
      for( uint32 k = 0; k < pairs[i].count && pushed != nullptr; ++k ) {
        cs.items[at].impulse.given[k] +=
          pushed[n + i * manifold_point_room + k] + pairs[i].push[k].lambda * h;
      }
    }
    for( uint32 i = 0; i < n; ++i ) {
      avbd_row &r = rows[i];
      switch( r.kind ) {
        case avbd_row_contact: {
          avbd_point_memory   &s = as.contacts[r.pair].point[r.point];
          avbd_point_friction &f = as.point_friction[r.pair].p[r.point];
          s.lambda_n             = r.lambda[0];
          // the whole push, with what the last iteration's stiffness carried
          const row_eval e     = eval_row( w, st, r, alphas_of( o, o.post_stabilise ) );
          const fp64     stiff = std::fmax( r.penalty[0][0], r.penalty[1][0] );
          s.push               = std::fmax( -r.lambda[0] - stiff * e.c[0], 0.0 );
          f.lambda_t           = r.axis[1] * r.lambda[1] + r.axis[2] * r.lambda[2];
          for( int side = 0; side < 2; ++side ) {
            s.penalty[side]    = r.penalty[side][0];
            f.penalty[side][0] = r.penalty[side][1];
            f.penalty[side][1] = r.penalty[side][2];
          }
          const fp64 l = std::sqrt( r.lambda[1] * r.lambda[1] + r.lambda[2] * r.lambda[2] );
          f.stuck      = r.lambda[0] < 0 && l < r.friction * std::fabs( r.lambda[0] ) * below_bound;
          f.anchor_a   = rotate( r.arm_a, conj( st.rotation[r.a] ) );
          f.anchor_b   = rotate( r.arm_b, conj( st.rotation[r.b] ) );
          // a cone per point: their sum at the centre, its twist left out
          contact_impulse &to = cs.items[r.pair].impulse;
          if( r.point == 0 ) {
            to = no_impulse();
          }
          to.normal[r.point] = std::fmax( -r.lambda[0], 0.0 ) * whole;
          to.given[r.point] =
            to.normal[r.point] + ( pushed != nullptr ? pushed[i] + r.lambda[0] * h : 0 );
          to.friction = to.friction - f.lambda_t * whole;
        } break;
        case avbd_row_hinge: {
          joint_impulse &to              = js.items[r.pair].impulse;
          to.align[0]                    = r.lambda[0] * whole;
          to.align[1]                    = r.lambda[1] * whole;
          to.limit                       = r.lambda[2] * r.side * whole;
          as.joints[r.pair].hinge_lambda = vec3( r.lambda[0], r.lambda[1], r.lambda[2] );
          as.joints[r.pair].hinge_penalty =
            vec3( r.penalty[0][0], r.penalty[0][1], r.penalty[0][2] );
          as.joints[r.pair].hinge_penalty_b =
            vec3( r.penalty[1][0], r.penalty[1][1], r.penalty[1][2] );
          as.joints[r.pair].hinge_side = r.side;
        } break;
        case avbd_row_ball: {
          // a spring's multiplier is its damping alone; its stiffness carries the rest
          vec3 force = vec3( r.lambda[0], r.lambda[1], r.lambda[2] );
          if( r.spring ) {
            const vec3 c = ball_error( w, r, alphas_of( o, o.post_stabilise ) );
            force =
              force + vec3( c.x * r.penalty[0][0], c.y * r.penalty[0][1], c.z * r.penalty[0][2] );
          }
          js.items[r.pair].impulse.force = force * -whole;
          as.joints[r.pair].lambda       = vec3( r.lambda[0], r.lambda[1], r.lambda[2] );
          as.joints[r.pair].penalty   = vec3( r.penalty[0][0], r.penalty[0][1], r.penalty[0][2] );
          as.joints[r.pair].penalty_b = vec3( r.penalty[1][0], r.penalty[1][1], r.penalty[1][2] );
        } break;
      }
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      as.bodies[i].left_velocity = w.bodies[i].velocity;
      as.bodies[i].left_angular  = w.bodies[i].angular_velocity;
    }
    as.most_colours = colours > as.most_colours ? colours : as.most_colours;
    scratch.pop( scratch.pos() - mark );
    return avbd_step_info{ colours };
  }
} // namespace solver
