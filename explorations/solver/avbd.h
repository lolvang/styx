#pragma once
#include "soft_step.h"
// AVBD (solver plan, step 3; plan 3-avbd.md): one implicit Euler step per frame, minimised one
// body at a time. Each body takes a Newton step on its 6x6 system: the inertial term pulls it
// towards its predicted pose, and each row touching it adds an augmented Lagrangian energy whose
// stiffness ramps up while the row is violated. After each sweep over the bodies, the rows'
// multipliers and stiffnesses are updated (the dual pass). Bodies are coloured so that no two of
// one colour share a row, and swept colour by colour (single-threaded, in the order a parallel
// sweep would take).
//
// The rows: a contact point is three (the normal, pushing only, and two tangents whose combined
// force is held to the friction cone); a ball joint is three on the difference of its anchors.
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

  struct avbd_options {
    avbd_params params     = avbd_params_derived;
    uint32      iterations = 4; // about the soft step's time (README, "The same time")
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
    // touch, since its past must not reach across an impact. 3 leaves a
    // chain gaps of 7 mm at worst where 4 leaves 3, for a fifth less time.
    uint32 free_iterations = 3;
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
    // the joints of trees that touch something or have a limit or a spring had their errors
    // projected away before the step (project.h's joint_share), so the solve leaves what remains
    // alone, an alpha of 1: correcting it would turn into speed, which piles of links joined by
    // hinges fed on
    bool joints_projected = false;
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
    fp64 contact_alpha = 0.95, friction_alpha = -1, joint_alpha = 0.8, warm_alpha = 0.9;
    // the carried share by the iteration count, 1 - 1 / iterations, and warm_alpha the most of it
    // (below 0: no most): few iterations cannot rebuild a stale carried force. The weight not
    // carried comes from the overlap the projection leaves (held_overlap)
    bool warm_by_iterations = true;
    // the carried share for joints and hinges, apart from contacts' (below 0: as contacts'): with
    // overlaps projected apart a contact's carried force is mostly the weight it holds, while a
    // joint's still holds the correction of its gap
    fp64 joint_warm_alpha         = -1;
    bool joint_warm_by_iterations = true; // joints' share by 1 - 1 / iterations
    fp64 gamma                    = 0.99; // the decay of the carried multipliers and stiffnesses
    fp64 beta                     = 1e5;  // the stiffness ramp, per metre of error (paper, demo)
    fp64 penalty_min = 1, penalty_max = 1e10;
    // the derived set: start stiffness, ramp and cap as multiples of the row's effective mass
    // over h^2 (the ramp per metre of error); tuned on the stack and the mass ratios
    fp64 start_scale = 1, beta_scale = 1000, max_scale = 1e6;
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
    // row count
    uint32 per_side = 3;
    // the overlap a contact keeps, as the soft step's
    fp64 slop = 0;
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

  // The overlap that holds a contact still, as a multiple of its force over its stiffness. A step
  // starts with the share warm_keep of the last force, and the rest must come from the stiffness
  // (decayed by gamma) times the share of the overlap a step corrects, 1 - contact_alpha:
  //   ( 1 - warm ) f = gamma k ( 1 - contact_alpha ) overlap
  // Projected away (project.h), a resting pile falls again every step to rebuild it. 0 when the
  // solve corrects no overlap, as nothing would come from it.
  inline fp64 held_overlap( const avbd_options &o ) {
    const fp64 corrects = o.gamma * ( 1 - alphas_of( o, false ).contact );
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
  }

  // Sets the parameters of a set, keeping the rest.
  inline void set_avbd_params( avbd_options &o, avbd_params p ) {
    o.params = p;
    switch( p ) {
      case avbd_params_paper: {
        set_one_alpha( o, 0.95 );
        o.gamma       = 0.99;
        o.beta        = 10;
        o.penalty_min = 1;
        o.penalty_max = 1e10;
      } break;
      case avbd_params_demo: {
        set_one_alpha( o, 0.99 );
        o.gamma       = 0.99;
        o.beta        = 1e5;
        o.penalty_min = 1;
        o.penalty_max = 1e10;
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

  // What AVBD carries from step to step besides the contacts' points: per body its velocity at
  // the start of the last step (for the adaptive guess), per joint its rows' multipliers and
  // stiffnesses.
  struct avbd_state {
    vec3 *previous_velocity;
    // for BDF2: per body last step's angular velocity at its start and its move and turn
    vec3  *previous_angular;
    vec3  *last_moved;
    vec3  *last_turned;
    uint8 *has_last; // a step behind it: BDF2 starts each body with an implicit Euler step
    vec3  *joint_lambda;
    vec3  *joint_penalty; // 0 before the joint's first step
    vec3  *joint_penalty_b;
    // per hinge: its angular rows' multipliers, stiffnesses, and the limit side they were for
    vec3  *hinge_lambda;
    vec3  *hinge_penalty;
    vec3  *hinge_penalty_b;
    fp64  *hinge_side;
    uint32 capacity;
    uint32 most_colours; // the most colours a step needed
    // jointed bodies' steps, and how many of them were by BDF2
    uint64 jointed_steps, second_steps;
  };

  inline avbd_state make_avbd_state( uint32 bodies, uint32 joints, mem::arena_ref arena ) {
    avbd_state s;
    s.previous_velocity = arena.push_array<vec3>( bodies );
    s.previous_angular  = arena.push_array<vec3>( bodies );
    s.last_moved        = arena.push_array<vec3>( bodies );
    s.last_turned       = arena.push_array<vec3>( bodies );
    s.has_last          = arena.push_array<uint8>( bodies );
    s.joint_lambda      = arena.push_array<vec3>( joints );
    s.joint_penalty     = arena.push_array<vec3>( joints );
    s.joint_penalty_b   = arena.push_array<vec3>( joints );
    s.hinge_lambda      = arena.push_array<vec3>( joints );
    s.hinge_penalty     = arena.push_array<vec3>( joints );
    s.hinge_penalty_b   = arena.push_array<vec3>( joints );
    s.hinge_side        = arena.push_array<fp64>( joints );
    for( uint32 i = 0; i < bodies; ++i ) {
      s.previous_velocity[i] = vec3( 0, 0, 0 );
      s.previous_angular[i]  = vec3( 0, 0, 0 );
      s.last_moved[i]        = vec3( 0, 0, 0 );
      s.last_turned[i]       = vec3( 0, 0, 0 );
      s.has_last[i]          = 0;
    }
    for( uint32 i = 0; i < joints; ++i ) {
      s.joint_lambda[i]    = vec3( 0, 0, 0 );
      s.joint_penalty[i]   = vec3( 0, 0, 0 );
      s.joint_penalty_b[i] = vec3( 0, 0, 0 );
      s.hinge_lambda[i]    = vec3( 0, 0, 0 );
      s.hinge_penalty[i]   = vec3( 0, 0, 0 );
      s.hinge_penalty_b[i] = vec3( 0, 0, 0 );
      s.hinge_side[i]      = 0;
    }
    s.capacity      = bodies;
    s.most_colours  = 0;
    s.jointed_steps = s.second_steps = 0;
    return s;
  }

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
    const fp64 sn = len( v );
    if( sn < 1e-12 ) {
      return v * 2;
    }
    if( sn < 0.02 ) {
      // 2 asin( sn ) / sn by its series, to 1e-15: a step turns a body by little
      const fp64 q = sn * sn;
      return v * ( 2 + q * ( 1.0 / 3 + q * ( 3.0 / 20 + q * ( 5.0 / 56 + q * ( 35.0 / 576 ) ) ) ) );
    }
    return v * ( 2 * std::atan2( sn, d.w * sign ) / sn );
  }

  // q turned by the angular velocity w over h: the paper's normalised first-order step, or with
  // exact the rotation by the angle |w| h about w.
  inline quat rotation_step( const quat &q, const vec3 &w, fp64 h, bool exact ) {
    if( !exact ) {
      return turned( q, w, h );
    }
    const fp64 a = len( w ) * h;
    if( a < 1e-12 ) {
      return turned( q, w, h );
    }
    if( a < 0.04 ) {
      // sine and cosine of the half angle by their series, to 1e-15
      const fp64 x    = 0.25 * a * a;
      const fp64 sine = 0.5 * h * ( 1 - x * ( 1.0 / 6 - x * ( 1.0 / 120 - x * ( 1.0 / 5040 ) ) ) );
      const fp64 cosine = 1 - x * ( 0.5 - x * ( 1.0 / 24 - x * ( 1.0 / 720 ) ) );
      return norm( quat( w * sine, cosine ) * q );
    }
    const vec3 axis = w * ( std::sin( 0.5 * a ) / ( a / h ) );
    return norm( quat( axis, std::cos( 0.5 * a ) ) * q );
  }

  // ---- Rows ----

  enum avbd_row_kind : uint32 {
    avbd_row_contact = 0, // a contact point: the normal and two tangents
    avbd_row_ball    = 1, // a ball joint: the anchors' difference along x, y and z
    // friction per manifold: two tangents at the friction centre, and the twist about the normal
    avbd_row_friction = 2,
    // rolling resistance per manifold: the relative rotation across the normal (two rows)
    avbd_row_rolling = 3,
    // a hinge's angular rows: its two axes' alignment, and its limit (one side, pushing only)
    avbd_row_hinge = 4,
  };

  struct avbd_row {
    // what every iteration reads, kept together: a pile's rows don't fit the cache
    avbd_row_kind kind;
    uint32        a, b;
    // The rows in use (a contact point with friction per manifold has its normal only), and how
    // many of them, the first ones, have a linear Jacobian that isn't 0.
    uint32 count, moving;
    // friction per manifold: the pair's point rows (the rows just before this one), and how far
    // back the first one is; a rolling row lies after the pair's friction row
    uint32 points, back;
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
    fp64 push; // contact: the whole normal force at the end of last step, 0 or more
    fp64 friction;
    // friction and rolling rows: the bounds from the points' normal forces, each point's distance
    // from the friction centre, and the rolling row's share of the twist's bound and the longest
    // lever it counts
    fp64 bound_t, bound_w;
    fp64 lever[4];
    fp64 scale, reach;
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
    fp64   start_penalty[2][3];
    fp64   restitution; // contact: the larger of the two bodies'
    fp64   approach;    // contact: the normal velocity at the step's start, below 0 approaching
    uint32 pair, point; // where the row is stored back: the contact and its point, or the joint
  };

  // A friction or rolling row whose points don't push, so it can't either. Its stiffness is left
  // out of the bodies' matrices, and must then be left out of the coupling between them as well,
  // or a tree with loops gets a matrix that isn't positive definite.
  inline bool idle( const avbd_row &r ) {
    return ( r.kind == avbd_row_friction || r.kind == avbd_row_rolling ) && r.bound_t == 0 &&
           r.bound_w == 0;
  }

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
        for( uint32 i = 0; i < r.count; ++i ) {
          // alpha leaves part of an overlap (or of a stuck point's offset) for later steps; a gap
          // is kept whole, so a speculative point acts only once the gap closes
          const fp64 start = i == 0 ? r.c0[0] - alpha.contact * std::fmin( r.c0[0], 0.0 ) :
                                      ( 1 - alpha.friction ) * r.c0[i];
          e.c[i]           = start + moved_along( st, r, int( i ) );
        }
      } break;
      case avbd_row_friction:
      case avbd_row_rolling: {
        for( uint32 i = 0; i < r.count; ++i ) {
          e.c[i] = ( 1 - alpha.friction ) * r.c0[i] + moved_along( st, r, int( i ) );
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
        out.f[0] = std::fmin( k[0] * e.c[0] + r.lambda[0], 0.0 );
        out.f[1] = out.f[2] = 0;
        if( r.count == 3 ) {
          out.f[1]        = k[1] * e.c[1] + r.lambda[1];
          out.f[2]        = k[2] * e.c[2] + r.lambda[2];
          const fp64 most = r.friction * std::fabs( r.lambda[0] );
          const fp64 l    = std::sqrt( out.f[1] * out.f[1] + out.f[2] * out.f[2] );
          if( l > most ) {
            const fp64 s = l > 0 ? most / l : 0;
            out.f[1] *= s;
            out.f[2] *= s;
          }
        }
      } break;
      case avbd_row_friction:
      case avbd_row_rolling: {
        out.f[0]     = k[0] * e.c[0] + r.lambda[0];
        out.f[1]     = k[1] * e.c[1] + r.lambda[1];
        const fp64 l = std::sqrt( out.f[0] * out.f[0] + out.f[1] * out.f[1] );
        if( l > r.bound_t ) {
          const fp64 s = l > 0 ? r.bound_t / l : 0;
          out.f[0] *= s;
          out.f[1] *= s;
        }
        out.f[2] = r.kind == avbd_row_friction ?
                     std::fmin( std::fmax( k[2] * e.c[2] + r.lambda[2], -r.bound_w ), r.bound_w ) :
                     0;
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
        r.lambda[0] = n;
        if( r.count == 1 ) {
          return;
        }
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
      case avbd_row_friction:
      case avbd_row_rolling: {
        fp64       t1 = k[0] * e.c[0] + r.lambda[0];
        fp64       t2 = k[1] * e.c[1] + r.lambda[1];
        const fp64 l  = std::sqrt( t1 * t1 + t2 * t2 );
        if( l > r.bound_t ) {
          const fp64 s = l > 0 ? r.bound_t / l : 0;
          t1 *= s;
          t2 *= s;
        } else {
          grow( r, 0, e.c[0] );
          grow( r, 1, e.c[1] );
        }
        r.lambda[0] = t1;
        r.lambda[1] = t2;
        if( r.kind == avbd_row_rolling ) {
          return;
        }
        const fp64 w = k[2] * e.c[2] + r.lambda[2];
        if( std::fabs( w ) < r.bound_w ) {
          grow( r, 2, e.c[2] );
        }
        r.lambda[2] = std::fmin( std::fmax( w, -r.bound_w ), r.bound_w );
      } break;
    }
  }

  // A friction row's bounds from its pair's points (the rows just before it), each pushing with
  // the larger of its multiplier and last step's whole force: the multiplier alone lacks what the
  // stiffness carries, half the load at 2 iterations. The tangents to mu times the summed pushes,
  // the twist to mu times each one by its lever (Box3D's). A rolling row's is its scale times mu
  // times each one by its lever, up to its reach.
  inline void set_friction_bounds( avbd_row &f, const avbd_row *points ) {
    fp64 total = 0, twist = 0, rolling = 0;
    for( uint32 k = 0; k < f.points; ++k ) {
      const avbd_row &p    = points[k];
      const fp64      push = p.lambda[0] < 0 ? std::fmax( -p.lambda[0], p.push ) : 0;
      total += push;
      twist += push * f.lever[k];
      rolling += push * std::fmin( f.lever[k], f.reach );
    }
    f.bound_t = f.kind == avbd_row_rolling ? f.scale * f.friction * rolling : f.friction * total;
    f.bound_w = f.friction * twist;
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
      if( last != nullptr && last->has_last[r.a] ) {
        moved +=
          dot( r.lin[i], last->last_moved[r.a] ) + dot( r.ang[0][i], last->last_turned[r.a] );
      }
      if( last != nullptr && last->has_last[r.b] ) {
        moved +=
          dot( r.ang[1][i], last->last_turned[r.b] ) - dot( r.lin[i], last->last_moved[r.b] );
      }
      r.lambda[i] = -d * ( r.c0[i] + moved / 3 ) / h;
      for( int side = 0; side < 2; ++side ) {
        r.penalty[side][i] = r.start_penalty[side][i] = r.most_penalty[side][i] = k + d / h;
        r.ramp[side][i]                                                         = 0;
      }
    }
  }

  // What each side's stiffness is divided by: its start and ramp, and its cap.
  struct row_share {
    fp64 start[2];
    fp64 cap[2];
  };

  // The stiffness's start, ramp and cap for each of a row's three rows and each side, by the
  // parameter set and the share (per_side 2 and up). A static side takes the other side's, so
  // the smaller of the two is the dynamic one's.
  inline void set_row_stiffness(
    avbd_row &r, const world &w, const avbd_options &o, fp64 h, const row_share &share
  ) {
    const body &ba   = w.bodies[r.a];
    const body &bb   = w.bodies[r.b];
    const fp64  ramp = r.kind == avbd_row_friction ? o.friction_ramp : 1;
    for( int i = int( r.count ); i < 3; ++i ) {
      for( int side = 0; side < 2; ++side ) {
        r.start_penalty[side][i] = r.ramp[side][i] = r.most_penalty[side][i] = 0;
      }
    }
    for( int i = 0; i < int( r.count ); ++i ) {
      fp64 s[2], cap[2];
      if( o.per_side == 0 ) {
        s[0] = s[1] = effective_mass( ba, bb, r.ang[0][i], r.ang[1][i] ) / ( h * h );
      } else {
        const fp64 ll = dot( r.lin[i], r.lin[i] );
        const fp64 ka = ba.inverse_mass * ll + dot( r.ang[0][i], ba.inverse_inertia * r.ang[0][i] );
        const fp64 kb = bb.inverse_mass * ll + dot( r.ang[1][i], bb.inverse_inertia * r.ang[1][i] );
        s[0]          = ka > 0 ? 1 / ( ka * h * h ) : 0;
        s[1]          = kb > 0 ? 1 / ( kb * h * h ) : 0;
        if( o.per_side >= 2 ) {
          for( int side = 0; side < 2; ++side ) {
            cap[side] = s[side] / share.cap[side];
            s[side] /= share.start[side];
          }
        }
        s[0] = s[0] > 0 ? s[0] : s[1];
        s[1] = s[1] > 0 ? s[1] : s[0];
      }
      if( o.per_side < 2 ) {
        cap[0] = s[0];
        cap[1] = s[1];
      }
      cap[0] = cap[0] > 0 ? cap[0] : cap[1];
      cap[1] = cap[1] > 0 ? cap[1] : cap[0];
      for( int side = 0; side < 2; ++side ) {
        if( o.params == avbd_params_derived ) {
          r.start_penalty[side][i] = o.start_scale * s[side];
          r.ramp[side][i]          = o.beta_scale * s[side] * ramp;
          r.most_penalty[side][i]  = o.max_scale * cap[side];
        } else {
          r.start_penalty[side][i] = o.penalty_min;
          r.ramp[side][i]          = o.beta * ramp;
          r.most_penalty[side][i]  = o.penalty_max;
        }
      }
    }
  }

  // A contact point's three rows, from the manifold point or, while the point sticks, from its
  // anchors of the step before; its multipliers and stiffnesses carried over and decayed.
  inline avbd_row contact_row_of(
    const world &w, const contact_pair &c, uint32 pair, uint32 k, const avbd_options &o
  ) {
    const body          &ba = w.bodies[c.a];
    const body          &bb = w.bodies[c.b];
    const point_impulse &s  = c.impulse[k];
    avbd_row             r;
    r.spring      = false;
    r.kind        = avbd_row_contact;
    r.a           = c.a;
    r.b           = c.b;
    r.pair        = pair;
    r.point       = k;
    r.axis[0]     = c.m.normal;
    r.count       = o.friction_per_manifold ? 1 : 3;
    r.axis[1]     = r.count == 1 ? vec3( 0, 0, 0 ) : any_perpendicular( c.m.normal );
    r.axis[2]     = cross( c.m.normal, r.axis[1] );
    r.friction    = std::sqrt( ba.friction * bb.friction );
    r.restitution = std::fmax( ba.restitution, bb.restitution );
    r.moving      = r.count;
    r.points      = 0;
    for( int i = 0; i < 3; ++i ) {
      r.lin[i] = r.axis[i];
    }
    vec3 pa, pb;
    if( s.stuck && o.stick && r.count == 3 ) {
      pa = ba.position + rotate( s.anchor_a, ba.rotation );
      pb = bb.position + rotate( s.anchor_b, bb.rotation );
      for( int i = 0; i < 3; ++i ) {
        r.c0[i] = dot( r.axis[i], pa - pb );
      }
    } else {
      // both anchors over the points' midpoint, so a new point has no tangent offset
      const manifold_point &mp  = c.m.points[k];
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
    const fp64 keep = warm_keep( o );
    r.lambda[0]     = s.lambda_n * keep;
    r.push          = s.push;
    r.lambda[1]     = r.count == 3 ? dot( s.lambda_t, r.axis[1] ) * keep : 0;
    r.lambda[2]     = r.count == 3 ? dot( s.lambda_t, r.axis[2] ) * keep : 0;
    for( int i = 0; i < 3; ++i ) {
      r.penalty[0][i] = s.penalty[i] * o.gamma;
      r.penalty[1][i] = s.penalty_b[i] * o.gamma;
    }
    return r;
  }

  // A manifold's friction row: the two tangents at the friction centre (the mean of its points'
  // midpoints, or while the pair sticks its anchors of the step before) and the twist about the
  // normal; its multipliers and stiffnesses carried over per pair.
  inline avbd_row friction_row_of(
    const world &w, const contact_pair &c, uint32 pair, const avbd_options &o
  ) {
    const body &ba = w.bodies[c.a];
    const body &bb = w.bodies[c.b];
    const vec3  n  = c.m.normal;
    avbd_row    r;
    r.spring      = false;
    r.kind        = avbd_row_friction;
    r.a           = c.a;
    r.b           = c.b;
    r.pair        = pair;
    r.point       = 0;
    r.count       = 3;
    r.moving      = 2;
    r.points      = c.m.count;
    r.back        = c.m.count;
    r.scale       = 0;
    r.reach       = 0;
    r.friction    = std::sqrt( ba.friction * bb.friction );
    r.restitution = 0;
    r.approach    = 0;
    r.axis[0]     = any_perpendicular( n );
    r.axis[1]     = cross( n, r.axis[0] );
    r.axis[2]     = n;
    r.lin[0]      = r.axis[0];
    r.lin[1]      = r.axis[1];
    r.lin[2]      = vec3( 0, 0, 0 );
    vec3 centre( 0, 0, 0 );
    for( uint32 k = 0; k < c.m.count; ++k ) {
      centre = centre + ( c.m.points[k].point_a + c.m.points[k].point_b ) * 0.5;
    }
    centre = c.m.count > 0 ? centre / fp64( c.m.count ) : ba.position;
    for( uint32 k = 0; k < c.m.count; ++k ) {
      const vec3 d = ( c.m.points[k].point_a + c.m.points[k].point_b ) * 0.5 - centre;
      r.lever[k]   = len( d - n * dot( d, n ) );
    }
    // While the pair sticks, last step's anchors give the tangent offset and the arms, but only
    // while they are still near this step's centre: on a rolling body they have turned away from
    // the contact, and arms there would torque against the roll
    r.c0[0] = r.c0[1] = r.c0[2] = 0;
    r.arm_a                     = centre - ba.position;
    r.arm_b                     = centre - bb.position;
    if( c.avbd_stuck && o.stick ) {
      const vec3 pa   = ba.position + rotate( c.avbd_anchor_a, ba.rotation );
      const vec3 pb   = bb.position + rotate( c.avbd_anchor_b, bb.rotation );
      const bool near = o.stick_reach <= 0 || ( len( pa - centre ) < o.stick_reach &&
                                                len( pb - centre ) < o.stick_reach );
      if( near ) {
        r.c0[0] = dot( r.axis[0], pa - pb );
        r.c0[1] = dot( r.axis[1], pa - pb );
        r.arm_a = pa - ba.position;
        r.arm_b = pb - bb.position;
      }
    }
    for( int i = 0; i < 2; ++i ) {
      r.ang[0][i] = cross( r.arm_a, r.axis[i] );
      r.ang[1][i] = -cross( r.arm_b, r.axis[i] );
    }
    r.ang[0][2]     = n;
    r.ang[1][2]     = -n;
    const fp64 keep = warm_keep( o );
    r.lambda[0]     = dot( c.avbd_lambda_t, r.axis[0] ) * keep;
    r.lambda[1]     = dot( c.avbd_lambda_t, r.axis[1] ) * keep;
    r.lambda[2]     = c.avbd_lambda_w * keep;
    for( int side = 0; side < 2; ++side ) {
      for( int i = 0; i < 3; ++i ) {
        r.penalty[side][i] = c.avbd_penalty[side][i] * o.gamma;
      }
    }
    r.bound_t = r.bound_w = 0;
    return r;
  }

  // A manifold's rolling row: the two bodies' relative rotation about the friction row's two
  // tangents, held to the scale times mu times the twist's bound; carried per pair.
  inline avbd_row rolling_row_of(
    const avbd_row &f, const contact_pair &c, const avbd_options &o
  ) {
    avbd_row r = f;
    r.kind     = avbd_row_rolling;
    r.count    = 2;
    r.moving   = 0;
    r.back     = f.back + 1;
    r.scale    = o.rolling;
    r.reach    = o.rolling_reach;
    for( int i = 0; i < 3; ++i ) {
      r.lin[i]    = vec3( 0, 0, 0 );
      r.ang[0][i] = r.axis[i];
      r.ang[1][i] = -r.axis[i];
      r.c0[i]     = 0;
    }
    const fp64 keep = warm_keep( o );
    r.lambda[0]     = dot( c.avbd_lambda_r, r.axis[0] ) * keep;
    r.lambda[1]     = dot( c.avbd_lambda_r, r.axis[1] ) * keep;
    r.lambda[2]     = 0;
    for( int side = 0; side < 2; ++side ) {
      for( int i = 0; i < 3; ++i ) {
        r.penalty[side][i] = i < 2 ? c.avbd_rolling_penalty[side][i] * o.gamma : 0;
      }
    }
    return r;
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
    r.count    = 3;
    r.moving   = 3;
    r.points   = 0;
    r.spring   = j.hertz > 0;
    r.source   = &j;
    for( int i = 0; i < 3; ++i ) {
      r.lin[i] = r.axis[i];
    }
    set_ball_jacobians( r, w );
    const vec3 d     = ( ba.position + rotate( j.local_a, ba.rotation ) ) -
                       ( bb.position + rotate( j.local_b, bb.rotation ) );
    const fp64 keep  = warm_keep( o, true );
    const vec3 l     = as.joint_lambda[index];
    const vec3 p     = as.joint_penalty[index];
    const vec3 pb    = as.joint_penalty_b[index];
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
    r.points   = 0;
    r.back     = 0;
    r.scale    = 0;
    r.side     = 0;
    if( j.limit ) {
      const fp64 a = hinge_angle( w, j );
      r.side       = a < 0.5 * ( j.lower + j.upper ) ? 1 : -1;
    }
    r.count  = 3;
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
    const vec3     l = as.hinge_lambda[index], p = as.hinge_penalty[index],
                   pb    = as.hinge_penalty_b[index];
    const fp64     ls[3] = { l.x, l.y, as.hinge_side[index] == r.side ? l.z : 0 };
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

  // Per body: 0 without a joint, 1 in a joint tree an impact reaches this step, 2 in one that
  // moves smoothly, touching or not. Trees are bodies joined by joints alone, so a contact
  // doesn't merge them; a static body doesn't either.
  inline uint8 *smooth_trees(
    const world &w, const avbd_row *rows, uint32 n, fp64 impact_speed, fp64 h,
    mem::arena_ref scratch
  ) {
    uint8  *state = scratch.push_array<uint8>( w.count );
    uint8  *hit   = scratch.push_array<uint8>( w.count );
    uint32 *root  = scratch.push_array<uint32>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      state[i] = 0;
      hit[i]   = 0;
      root[i]  = i;
    }
    for( uint32 i = 0; i < n; ++i ) {
      const avbd_row &r = rows[i];
      if( r.kind == avbd_row_contact ) {
        if( r.approach < -impact_speed && r.c0[0] + r.approach * h < 0 ) {
          hit[r.a] = hit[r.b] = 1;
        }
        continue;
      }
      if( r.kind != avbd_row_ball && r.kind != avbd_row_hinge ) {
        continue;
      }
      state[r.a] = state[r.b] = 2;
      if( r.kind == avbd_row_hinge && r.side != 0 ) {
        hit[r.a] = hit[r.b] = 1;
      }
      if( w.bodies[r.a].inverse_mass > 0 && w.bodies[r.b].inverse_mass > 0 ) {
        uint32 x = r.a, y = r.b;
        while( root[x] != x ) {
          x = root[x];
        }
        while( root[y] != y ) {
          y = root[y];
        }
        root[x] = y;
      }
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      uint32 x = i;
      while( root[x] != x ) {
        x = root[x];
      }
      root[i] = x;
      if( hit[i] ) {
        hit[x] = 1;
      }
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      if( w.bodies[i].inverse_mass == 0 ) {
        state[i] = 0;
      } else if( state[i] == 2 && hit[root[i]] ) {
        state[i] = 1;
      }
    }
    return state;
  }

  // ---- Energy restoration ----

  // What restoration needs from before the step, per body: its group (named by one of its
  // bodies), its energy, and for the body naming a group whether that keeps energy.
  struct restore_start {
    uint32 *group;
    uint8  *keeps;
    fp64   *energy;
  };

  // The body naming i's group in a union-find forest, halving the path there on the way.
  inline uint32 group_of( uint32 *group, uint32 i ) {
    while( group[i] != i ) {
      group[i] = group[group[i]];
      i        = group[i];
    }
    return i;
  }

  inline restore_start begin_restore(
    const world &w, const avbd_row *rows, uint32 n, mem::arena_ref scratch
  ) {
    restore_start s;
    s.group       = scratch.push_array<uint32>( w.count );
    s.keeps       = scratch.push_array<uint8>( w.count );
    s.energy      = scratch.push_array<fp64>( w.count );
    uint8 *joined = scratch.push_array<uint8>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      const body &b = w.bodies[i];
      s.group[i]    = i;
      s.keeps[i]    = 1;
      s.energy[i]   = 0;
      joined[i]     = 0;
      if( b.inverse_mass > 0 ) {
        const fp64 m = 1 / b.inverse_mass;
        s.energy[i]  = 0.5 * m * dot( b.velocity, b.velocity ) + turning_energy( b ) -
                       m * dot( w.gravity, b.position );
      }
    }
    // union-find over the joint rows between moving bodies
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
        s.group[group_of( s.group, r.a )] = group_of( s.group, r.b );
      }
    }
    // a group keeps its energy only if all its bodies do
    for( uint32 i = 0; i < w.count; ++i ) {
      const uint32 x = group_of( s.group, i );
      s.group[i]     = x;
      if( !s.keeps[i] || !joined[i] ) {
        s.keeps[x] = 0;
      }
    }
    return s;
  }

  // Gives each group that keeps its energy what the step lost, by scaling its speeds. A step by
  // BDF2 (`smooth`) gives it all back: in a whip's crack, its last link going from 6 to 19 rad/s
  // within a step, it loses more than a small share of the kinetic energy (a quarter was seen).
  // Another gives back at most `share` of it, as the first step from rest loses as much as it has,
  // and with all of that back the speed would be sqrt( 2 ) times too high.
  inline void end_restore(
    world &w, fp64 share, const restore_start &s, const uint8 *smooth, mem::arena_ref scratch
  ) {
    // per group: the energy to give back, and the kinetic energy now
    fp64 *lost    = scratch.push_array<fp64>( w.count );
    fp64 *kinetic = scratch.push_array<fp64>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      lost[i] = kinetic[i] = 0;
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
      if( b.inverse_mass == 0 || !s.keeps[g] || kinetic[g] <= 0 ) {
        continue;
      }
      const fp64 most    = share * kinetic[g];
      const fp64 gain    = smooth[i] ? lost[g] : std::fmin( std::fmax( lost[g], -most ), most );
      const fp64 scale   = std::sqrt( std::fmax( kinetic[g] + gain, 0.0 ) / kinetic[g] );
      b.velocity         = b.velocity * scale;
      b.angular_velocity = b.angular_velocity * scale;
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

  inline body_system body_system_of(
    world &w, const avbd_start &st, avbd_row *rows, const uint32 *first, const uint32 *index,
    uint32 i, fp64 ih2, const vec3 &target, const quat &turn, const mat3 &inertia,
    const avbd_options &o, const row_alphas &alpha, const uint32 *parent, const uint32 *tree,
    const uint32 *by_ball, uint32 pass
  ) {
    body_system out;
    body       &b = w.bodies[i];
    const fp64  m = 1 / b.inverse_mass;
    for( int r = 0; r < 6; ++r ) {
      for( int c = 0; c < 6; ++c ) {
        out.lhs.m[r][c]      = 0;
        out.coupling.m[r][c] = 0;
      }
    }
    const vec3 dl = ( b.position - target ) * ( m * ih2 );
    const vec3 da = inertia * rotation_delta( b.rotation, turn, o.exact_rotation ) * ih2;
    // the lower triangle in 3 x 3 blocks by rows: moves, turns by moves, turns
    body_sum sum;
    for( uint32 q = 0; q < 3; ++q ) {
      sum.ll[q] = vec3( q == 0 ? m * ih2 : 0, q == 1 ? m * ih2 : 0, q == 2 ? m * ih2 : 0 );
      sum.al[q] = vec3( 0, 0, 0 );
      sum.aa[q] = vec3( inertia( q, 0 ), inertia( q, 1 ), inertia( q, 2 ) ) * ih2;
    }
    sum.push  = dl;
    sum.twist = da;
    for( uint32 k = first[i]; k < first[i + 1]; ++k ) {
      avbd_row &r    = rows[index[k]];
      const int side = r.a == i ? 0 : 1;
      if( idle( r ) ) {
        continue;
      }
      const bool friction = r.kind == avbd_row_friction || r.kind == avbd_row_rolling;
      // most rows are contacts and their friction outside any tree: no kinds to tell apart
      if( parent == nullptr && ( friction || ( r.kind == avbd_row_contact && r.count == 1 ) ) ) {
        const vec3 *ja   = r.ang[side];
        const fp64 *k_s  = r.penalty[side];
        const fp64  sign = side == 0 ? 1 : -1;
        if( r.kind == avbd_row_contact ) {
          const fp64 start = r.c0[0] - alpha.contact * std::fmin( r.c0[0], 0.0 );
          const fp64 c     = start + moved_along( st, r, 0 );
          const fp64 f     = std::fmin( k_s[0] * c + r.lambda[0], 0.0 );
          sum.add_turn( ja[0], k_s[0], f );
          sum.add_move( r.lin[0] * sign, ja[0], k_s[0], f );
          continue;
        }
        fp64 f[3] = { 0, 0, 0 };
        for( uint32 s = 0; s < r.count; ++s ) {
          const fp64 start = ( 1 - alpha.friction ) * r.c0[s];
          f[s]             = k_s[s] * ( start + moved_along( st, r, int( s ) ) ) + r.lambda[s];
        }
        const fp64 l2 = f[0] * f[0] + f[1] * f[1];
        if( l2 > r.bound_t * r.bound_t ) {
          const fp64 scale = r.bound_t / std::sqrt( l2 );
          f[0] *= scale;
          f[1] *= scale;
        }
        f[2] = std::fmin( std::fmax( f[2], -r.bound_w ), r.bound_w );
        for( uint32 s = 0; s < r.count; ++s ) {
          sum.add_turn( ja[s], k_s[s], f[s] );
        }
        for( uint32 s = 0; s < r.moving; ++s ) {
          sum.add_move( r.lin[s] * sign, ja[s], k_s[s], f[s] );
        }
        continue;
      }
      // a row inside a tree, a joint or links touching: both sides take one stiffness,
      // sqrt( k_a k_b ), so the tree's forces are one energy's gradient and the coupled step
      // stays consistent
      const bool within  = parent != nullptr && tree[r.a] == tree[r.b];
      const bool edge    = within && ( parent[r.a] == r.b || parent[r.b] == r.a );
      const bool coupled = edge && parent[i] == ( side == 0 ? r.b : r.a );
      if( parent != nullptr && r.kind == avbd_row_ball && r.frozen == 0 ) {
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
        for( uint32 s = 0; s < r.count; ++s ) {
          shared[s] = std::sqrt( r.penalty[0][s] * r.penalty[1][s] );
        }
        stiff = shared;
      }
      const row_force f = forces_of( r, e, stiff );
      for( uint32 s = 0; s < r.count; ++s ) {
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
          const vec3 jl   = side == 0 ? r.lin[s] : -r.lin[s];
          const vec3 pl   = -jl;
          const vec3 pa   = r.ang[1 - side][s];
          const fp64 j[6] = { jl.x, jl.y, jl.z, ja.x, ja.y, ja.z };
          const fp64 q[6] = { pl.x, pl.y, pl.z, pa.x, pa.y, pa.z };
          for( int x = 0; x < 6; ++x ) {
            for( int y = 0; y < 6; ++y ) {
              out.coupling.m[x][y] += k_s * j[x] * q[y];
            }
          }
        }
      }
    }
    const vec3 *blocks[2] = { sum.ll, sum.al };
    for( int q = 0; q < 3; ++q ) {
      for( int half = 0; half < 2; ++half ) {
        out.lhs.m[3 * half + q][0] = blocks[half][q].x;
        out.lhs.m[3 * half + q][1] = blocks[half][q].y;
        out.lhs.m[3 * half + q][2] = blocks[half][q].z;
      }
      out.lhs.m[3 + q][3] = sum.aa[q].x;
      out.lhs.m[3 + q][4] = sum.aa[q].y;
      out.lhs.m[3 + q][5] = sum.aa[q].z;
    }
    out.rhs.v[0] = sum.push.x;
    out.rhs.v[1] = sum.push.y;
    out.rhs.v[2] = sum.push.z;
    out.rhs.v[3] = sum.twist.x;
    out.rhs.v[4] = sum.twist.y;
    out.rhs.v[5] = sum.twist.z;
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

  // Adds the coupling k J_i^T J_j of a row between its bodies A and B, at places a and b.
  inline void couple_loop( const loop_system &s, const avbd_row &row, uint32 a, uint32 b ) {
    if( idle( row ) ) {
      return;
    }
    const bool   later = a > b;
    const uint32 i = later ? a : b, j = later ? b : a;
    for( uint32 k = 0; k < row.count; ++k ) {
      const fp64 stiff = std::sqrt( row.penalty[0][k] * row.penalty[1][k] );
      const vec3 lin = row.lin[k], ta = row.ang[0][k], tb = row.ang[1][k];
      const fp64 ja[6] = { lin.x, lin.y, lin.z, ta.x, ta.y, ta.z };
      const fp64 jb[6] = { -lin.x, -lin.y, -lin.z, tb.x, tb.y, tb.z };
      for( uint32 r = 0; r < 6; ++r ) {
        fp64      *to = loop_row( s, i, r ) + usize( j - s.start[i] ) * 6;
        const fp64 kr = stiff * ( later ? ja[r] : jb[r] );
        for( uint32 c = 0; c < 6; ++c ) {
          to[c] += kr * ( later ? jb[c] : ja[c] );
        }
      }
    }
  }

  // Factors m in place and solves for rhs.
  inline void solve_loops( const loop_system &s ) {
    const uint32 n = s.count * 6;
    for( uint32 y = 0; y < n; ++y ) {
      const uint32 from_y = s.start[y / 6] * 6;
      fp64        *row_y  = loop_row( s, y / 6, y % 6 );
      for( uint32 x = from_y; x <= y; ++x ) {
        const uint32 from_x = s.start[x / 6] * 6;
        const fp64  *row_x  = loop_row( s, x / 6, x % 6 );
        fp64         sum    = row_y[x - from_y];
        for( uint32 k = std::max( from_x, from_y ); k < x; ++k ) {
          sum -= row_y[k - from_y] * row_x[k - from_x];
        }
        row_y[x - from_y] = x == y ? std::sqrt( sum ) : sum / row_x[x - from_x];
      }
      fp64 sum = s.rhs[y];
      for( uint32 k = from_y; k < y; ++k ) {
        sum -= row_y[k - from_y] * s.rhs[k];
      }
      s.rhs[y] = sum / row_y[y - from_y];
    }
    for( uint32 y = n; y-- > 0; ) {
      const uint32 from  = s.start[y / 6] * 6;
      const fp64  *row_y = loop_row( s, y / 6, y % 6 );
      s.rhs[y] /= row_y[y - from];
      for( uint32 k = from; k < y; ++k ) {
        s.rhs[k] -= row_y[k - from] * s.rhs[y];
      }
    }
  }

  // ---- The step ----

  struct avbd_step_info {
    uint32 colours;
  };

  // One step of dt: the bodies' poses solved by `iterations` sweeps, velocities from the poses.
  // Rows, adjacency and colours in scratch, given back after.
  inline avbd_step_info avbd_step(
    world &w, contact_set &cs, joint_set &js, fp64 dt, const avbd_options &o, avbd_state &as,
    mem::arena_ref scratch
  ) {
    const usize mark = scratch.pos();
    const fp64  h    = dt;
    // the mass term's step: h, or 2h/3 for BDF2 (per body, from its second step)
    const fp64 hm = h * 2 / 3;
    update_inertia( w );
    // rows
    uint32 row_count = js.count;
    for( uint32 i = 0; i < js.count; ++i ) {
      row_count += js.items[i].hinge ? 1 : 0;
    }
    for( uint32 i = 0; i < cs.count; ++i ) {
      row_count += cs.items[i].m.count + ( o.friction_per_manifold ? 1 : 0 ) +
                   ( o.friction_per_manifold && o.rolling > 0 ? 1 : 0 );
    }
    avbd_row  *rows = scratch.push_array<avbd_row>( row_count + 1 );
    avbd_start st;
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
    uint32 n = 0;
    for( uint32 i = 0; i < cs.count; ++i ) {
      // nothing to move between statics or asleep bodies (sleep.h)
      if( both_fixed( w, cs.items[i].a, cs.items[i].b ) ) {
        continue;
      }
      for( uint32 k = 0; k < cs.items[i].m.count; ++k ) {
        rows[n++] = contact_row_of( w, cs.items[i], i, k, o );
      }
      if( o.friction_per_manifold && cs.items[i].m.count > 0 ) {
        rows[n] = friction_row_of( w, cs.items[i], i, o );
        set_friction_bounds( rows[n], rows + n - rows[n].back );
        ++n;
        if( o.rolling > 0 ) {
          rows[n] = rolling_row_of( rows[n - 1], cs.items[i], o );
          set_friction_bounds( rows[n], rows + n - rows[n].back );
          ++n;
        }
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
    // each dynamic body's rows (adjacency in compressed rows)
    uint32 *first = scratch.push_array<uint32>( w.count + 1 );
    for( uint32 i = 0; i <= w.count; ++i ) {
      first[i] = 0;
    }
    for( uint32 i = 0; i < n; ++i ) {
      first[rows[i].a + 1] += w.bodies[rows[i].a].inverse_mass > 0 ? 1 : 0;
      first[rows[i].b + 1] += w.bodies[rows[i].b].inverse_mass > 0 ? 1 : 0;
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      first[i + 1] += first[i];
    }
    uint32 *fill  = scratch.push_array<uint32>( w.count );
    uint32 *index = scratch.push_array<uint32>( first[w.count] + 1 );
    for( uint32 i = 0; i < w.count; ++i ) {
      fill[i] = first[i];
    }
    for( uint32 i = 0; i < n; ++i ) {
      if( w.bodies[rows[i].a].inverse_mass > 0 ) {
        index[fill[rows[i].a]++] = i;
      }
      if( w.bodies[rows[i].b].inverse_mass > 0 ) {
        index[fill[rows[i].b]++] = i;
      }
    }
    // the stiffnesses' start, ramp and cap; the carried ones held between start and cap. The
    // rows a body's stiffness is shared by count points and joints, not friction rows, so friction
    // per manifold leaves the normals as they were
    // The alternatives count each body's neighbouring bodies, or sum its rows' last multipliers.
    uint32 *shared     = scratch.push_array<uint32>( w.count );
    uint32 *neighbours = scratch.push_array<uint32>( w.count );
    uint32 *seen       = scratch.push_array<uint32>( w.count );
    fp64   *load       = scratch.push_array<fp64>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      shared[i]     = 0;
      neighbours[i] = 0;
      seen[i]       = ~0u;
      load[i]       = 0;
    }
    for( uint32 i = 0; i < n; ++i ) {
      if( rows[i].kind != avbd_row_friction && rows[i].kind != avbd_row_rolling ) {
        const fp64 l = std::sqrt(
          rows[i].lambda[0] * rows[i].lambda[0] + rows[i].lambda[1] * rows[i].lambda[1] +
          rows[i].lambda[2] * rows[i].lambda[2]
        );
        shared[rows[i].a] += 1;
        shared[rows[i].b] += 1;
        load[rows[i].a] += l;
        load[rows[i].b] += l;
      }
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      for( uint32 k = first[i]; k < first[i + 1]; ++k ) {
        const avbd_row &r     = rows[index[k]];
        const uint32    other = r.a == i ? r.b : r.a;
        if( r.kind != avbd_row_friction && r.kind != avbd_row_rolling && seen[other] != i ) {
          seen[other] = i;
          neighbours[i] += 1;
        }
      }
    }
    // the free joint trees, for restoration and free_iterations; a free tree's joints carry the
    // share of last step's multipliers that its own iterations call for
    const uint32  free_count = std::min( o.free_iterations, o.iterations );
    restore_start kept       = {};
    if( o.restore > 0 || free_count > 0 || o.joints_projected ) {
      kept = begin_restore( w, rows, n, scratch );
    }
    uint8 *is_free = scratch.push_array<uint8>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      is_free[i] = free_count > 0 && w.bodies[i].inverse_mass > 0 && kept.keeps[kept.group[i]];
    }
    if( free_count > 0 && o.joint_warm_by_iterations && o.joint_warm_alpha < 0 ) {
      const fp64 own = 1 - 1.0 / fp64( free_count ), all = 1 - 1.0 / fp64( o.iterations );
      for( uint32 i = 0; i < n; ++i ) {
        if( ( is_free[rows[i].a] || is_free[rows[i].b] ) && all > 0 ) {
          for( int k = 0; k < 3; ++k ) {
            rows[i].lambda[k] *= own / all;
          }
        }
      }
    }
    // the bodies that may take BDF2 this step besides the free ones
    const uint8 *tree_state = smooth_trees( w, rows, n, o.impact_speed, h, scratch );
    uint8       *second     = scratch.push_array<uint8>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      second[i] = is_free[i] || ( o.touch_bdf2 && o.tree_solve && tree_state[i] == 2 ) ? 1 : 0;
    }
    // the midpoint bodies: none touching a contact or an active limit, spread over the rows
    uint8 *mid = scratch.push_array<uint8>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      mid[i] = ( o.midpoint || o.trapezoid ) && w.bodies[i].inverse_mass > 0 ? 1 : 0;
    }
    for( uint32 i = 0; i < n && ( o.midpoint || o.trapezoid ); ++i ) {
      const avbd_row &r = rows[i];
      if(
        r.kind == avbd_row_contact || r.kind == avbd_row_friction || r.kind == avbd_row_rolling ||
        ( r.kind == avbd_row_hinge && r.side != 0 )
      ) {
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
    for( uint32 i = 0; i < n; ++i ) {
      avbd_row    &r    = rows[i];
      const uint32 b[2] = { r.a, r.b };
      r.projected = o.joints_projected && ( r.kind == avbd_row_ball || r.kind == avbd_row_hinge ) &&
                    !kept.keeps[kept.group[w.bodies[r.a].inverse_mass > 0 ? r.a : r.b]];
      r.frozen    = o.shake && ( r.kind == avbd_row_ball || r.kind == avbd_row_hinge ) ?
                      ( o.shake_average ? 2 : 1 ) :
                      0;
      const fp64 l = std::sqrt(
        r.lambda[0] * r.lambda[0] + r.lambda[1] * r.lambda[1] + r.lambda[2] * r.lambda[2]
      );
      row_share share;
      for( int side = 0; side < 2; ++side ) {
        const fp64 count  = shared[b[side]] > 0 ? fp64( shared[b[side]] ) : 1;
        share.start[side] = count;
        share.cap[side]   = count;
        if( o.per_side == 3 ) {
          share.start[side] = neighbours[b[side]] > 0 ? fp64( neighbours[b[side]] ) : 1;
          share.cap[side]   = share.start[side];
        }
        if( o.per_side == 4 && r.kind == avbd_row_contact && load[b[side]] > 0 ) {
          share.start[side] = 1 / ( 0.5 * ( l / load[b[side]] + 1 / count ) );
          share.cap[side]   = share.start[side];
        }
        if( o.per_side == 5 ) {
          share.start[side] = 1;
        }
      }
      // scaled to the mass term's step: 2h/3 under BDF2, h/2 for midpoint bodies
      const fp64 mid_step = o.trapezoid ? h * std::sqrt( o.theta_beta ) : h / 2;
      const bool by_bdf2  = o.bdf2 || second[r.a] || second[r.b];
      const fp64 row_step = mid[r.a] || mid[r.b] ? mid_step : by_bdf2 ? hm : h;
      set_row_stiffness( r, w, o, row_step, share );
      for( int side = 0; side < 2; ++side ) {
        for( int k = 0; k < 3; ++k ) {
          r.penalty[side][k] = std::fmin(
            std::fmax( r.penalty[side][k], r.start_penalty[side][k] ), r.most_penalty[side][k]
          );
        }
      }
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
      for( uint32 k = first[i]; k < first[i + 1]; ++k ) {
        const avbd_row &r     = rows[index[k]];
        const uint32    other = r.a == i ? r.b : r.a;
        if( colour[other] < 64 && other < i ) {
          used |= uint64( 1 ) << colour[other];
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
    for( uint32 i = 0; i < n && o.statics_last; ++i ) {
      if( w.bodies[rows[i].a].inverse_mass == 0 ) {
        on_static[rows[i].b] = 1;
      }
      if( w.bodies[rows[i].b].inverse_mass == 0 ) {
        on_static[rows[i].a] = 1;
      }
    }
    uint32 *order = scratch.push_array<uint32>( w.count + 1 );
    uint32  count = 0;
    for( uint8 last = 0; last < 2; ++last ) {
      for( uint32 c = 0; c < colours; ++c ) {
        for( uint32 i = 0; i < w.count; ++i ) {
          if( colour[i] == c && first[i + 1] > first[i] && on_static[i] == last ) {
            order[count++] = i;
          }
        }
      }
    }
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
    // the trees with loops, their storage and the rows inside each (joints and links touching)
    loop_system *loops      = scratch.push_array<loop_system>( trees + 1 );
    uint32      *loop_first = scratch.push_array<uint32>( trees + 1 ); // into loop_rows
    uint32      *loop_rows  = scratch.push_array<uint32>( n + 1 );
    for( uint32 t = 0; t <= trees; ++t ) {
      loops[t].count = 0;
      loop_first[t]  = 0;
    }
    for( uint32 k = 0; k < n; ++k ) {
      const uint32 a = rows[k].a, b = rows[k].b;
      if( tree[a] != never && tree[a] == tree[b] && parent[a] != b && parent[b] != a ) {
        const uint32 t = tree[a];
        loops[t].count = tree_from[t + 1] - tree_from[t];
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
      for( uint32 k = 0; k < n; ++k ) {
        if( tree[rows[k].a] == t && tree[rows[k].b] == t ) {
          const uint32 a = last - slot[rows[k].a], b = last - slot[rows[k].b];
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
      smooth[i] = ( o.bdf2 || second[i] ) && as.has_last[i] && !mid[i] ? 1 : 0;
      as.jointed_steps += tree_state[i] != 0 ? 1 : 0;
      as.second_steps += tree_state[i] != 0 && smooth[i] ? 1 : 0;
    }
    for( uint32 i = 0; i < n && o.bdf2; ++i ) {
      const avbd_row &r = rows[i];
      if(
        r.kind == avbd_row_contact || r.kind == avbd_row_friction || r.kind == avbd_row_rolling ||
        ( r.kind == avbd_row_hinge && r.side != 0 )
      ) {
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
        inertial[i] = b.position + as.last_moved[i] / 3 +
                      ( b.velocity * 4 - as.previous_velocity[i] ) * ( hm / 3 ) +
                      w.gravity * ( hm * hm );
        // the gyroscopic step's change over h is an acceleration, taken as gravity is
        const vec3 rot = as.last_turned[i] / 3 +
                         ( b.angular_velocity * 4 - as.previous_angular[i] ) * ( hm / 3 ) +
                         ( spin - b.angular_velocity ) * ( hm * hm / h );
        turn[i]        = rotation_step( b.rotation, rot, 1, o.exact_rotation );
      }
      as.previous_angular[i]  = b.angular_velocity;
      const vec3 acc          = ( b.velocity - as.previous_velocity[i] ) / h;
      fp64       wt           = g2 > 0 ? dot( acc, w.gravity ) / g2 : 0;
      wt                      = std::isfinite( wt ) ? std::fmin( std::fmax( wt, 0.0 ), 1.0 ) : 0;
      as.previous_velocity[i] = b.velocity;
      b.position              = b.position + b.velocity * hs + w.gravity * ( wt * hs * hs );
      b.rotation              = turn[i];
      if( first[i + 1] == first[i] ) {
        b.position = inertial[i];
      }
      st.moved[i]  = b.position - st.position[i];
      st.turned[i] = rotation_delta( b.rotation, st.rotation[i], o.exact_rotation );
    }
    const uint32 total = o.iterations + ( o.post_stabilise ? 1 : 0 );
    for( uint32 it = 0; it < total; ++it ) {
      const row_alphas alpha = alphas_of( o, it >= o.iterations );
      const uint32     pass  = it + 1;
      // the joint trees, each as one block: every body's system with the others as they stand,
      // the leaves eliminated into their parents (Schur complements), the root solved, then the
      // moves back out to the leaves
      for( uint32 t = 0; t < trees; ++t ) {
        const uint32 from = tree_from[t], to = tree_from[t + 1];
        if( is_free[tree_body[from]] && it >= free_count ) {
          continue;
        }
        for( uint32 q = from; q < to; ++q ) {
          const uint32      i  = tree_body[q];
          const body_system bs = body_system_of(
            w, st, rows, first, index, i, weight[i], inertial[i], turn[i], inertia[i], o, alpha,
            parent, tree, by_ball, pass
          );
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
            avbd_row &r = rows[loop_rows[k]];
            if( r.kind == avbd_row_ball && r.frozen == 0 ) {
              set_ball_jacobians( r, w );
            }
            couple_loop( l, r, to - 1 - slot[r.a], to - 1 - slot[r.b] );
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
          b.position      = b.position - vec3( dx.v[0], dx.v[1], dx.v[2] );
          b.rotation =
            rotation_step( b.rotation, -vec3( dx.v[3], dx.v[4], dx.v[5] ), 1, o.exact_rotation );
          st.moved[i]  = b.position - st.position[i];
          st.turned[i] = rotation_delta( b.rotation, st.rotation[i], o.exact_rotation );
        }
      }
      // the other bodies, colour by colour
      for( uint32 q = 0; q < count; ++q ) {
        const uint32      i  = order[q];
        body             &b  = w.bodies[i];
        const body_system bs = body_system_of(
          w, st, rows, first, index, i, weight[i], inertial[i], turn[i], inertia[i], o, alpha,
          nullptr, nullptr, nullptr, pass
        );
        const vec6 dx = solve6( bs.lhs, bs.rhs );
        b.position    = b.position - vec3( dx.v[0], dx.v[1], dx.v[2] );
        b.rotation =
          rotation_step( b.rotation, -vec3( dx.v[3], dx.v[4], dx.v[5] ), 1, o.exact_rotation );
        st.moved[i]  = b.position - st.position[i];
        st.turned[i] = rotation_delta( b.rotation, st.rotation[i], o.exact_rotation );
      }
      if( it < o.iterations ) {
        for( uint32 i = 0; i < n; ++i ) {
          if( rows[i].kind == avbd_row_friction || rows[i].kind == avbd_row_rolling ) {
            set_friction_bounds( rows[i], rows + i - rows[i].back );
            if( idle( rows[i] ) ) {
              rows[i].lambda[0] = rows[i].lambda[1] = rows[i].lambda[2] = 0;
              continue;
            }
          }
          // a free tree that is done keeps its joints' multipliers
          if( it >= free_count && ( is_free[rows[i].a] || is_free[rows[i].b] ) ) {
            continue;
          }
          if( rows[i].kind == avbd_row_contact && rows[i].count == 1 ) {
            avbd_row  &r     = rows[i]; // most rows: update_row's contact case with one row
            const fp64 start = r.c0[0] - alpha.contact * std::fmin( r.c0[0], 0.0 );
            const fp64 c     = start + moved_along( st, r, 0 );
            const fp64 k     = std::fmin( r.penalty[0][0], r.penalty[1][0] );
            r.lambda[0]      = std::fmin( k * c + r.lambda[0], 0.0 );
            if( r.lambda[0] < 0 ) {
              grow( r, 0, c );
            }
            continue;
          }
          const bool joint = rows[i].kind == avbd_row_ball || rows[i].kind == avbd_row_hinge;
          row_eval   e;
          if( rows[i].kind == avbd_row_ball && rows[i].frozen == 0 ) {
            if( rows[i].spring && it + 1 >= total ) {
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
      if( it + 1 == o.iterations ) {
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
            b.velocity         = ( st.moved[i] * 3 - as.last_moved[i] ) / ( 2 * h );
            b.angular_velocity = ( st.turned[i] * 3 - as.last_turned[i] ) / ( 2 * h );
          } else {
            b.velocity         = st.moved[i] / h;
            b.angular_velocity = st.turned[i] / h;
          }
          as.last_moved[i]  = st.moved[i];
          as.last_turned[i] = st.turned[i];
          // with free_iterations, a step that touched something is no past for BDF2; with
          // touch_bdf2, only one with an impact isn't
          as.has_last[i] = free_count == 0 || second[i] ? 1 : 0;
        }
      }
    }
    if( o.restore > 0 ) {
      end_restore( w, o.restore, kept, smooth, scratch );
    }
    // restitution: each point that approached faster than the threshold and pushed gets its
    // normal velocity set to -e times its approach, by impulses on top of the step's own
    // (-lambda h), the total held to push only
    if( o.restitution ) {
      fp64 *pushed = scratch.push_array<fp64>( n + 1 );
      for( uint32 i = 0; i < n; ++i ) {
        pushed[i] = -rows[i].lambda[0] * h;
      }
      for( uint32 it = 0; it < o.restitution_iterations; ++it ) {
        for( uint32 i = 0; i < n; ++i ) {
          const avbd_row &r = rows[i];
          if(
            r.kind != avbd_row_contact || r.restitution == 0 ||
            r.approach > -o.restitution_threshold || r.lambda[0] >= 0
          ) {
            continue;
          }
          body      &ba     = w.bodies[r.a];
          body      &bb     = w.bodies[r.b];
          const vec3 ra     = rotate( r.arm_a, ba.rotation * conj( st.rotation[r.a] ) );
          const vec3 rb     = rotate( r.arm_b, bb.rotation * conj( st.rotation[r.b] ) );
          const vec3 normal = r.axis[0];
          const fp64 vn     = dot(
            normal, ( ba.velocity + cross( ba.angular_velocity, ra ) ) -
                      ( bb.velocity + cross( bb.angular_velocity, rb ) )
          );
          const vec3 ja   = cross( ra, normal );
          const vec3 jb   = cross( rb, normal );
          const fp64 k    = ba.inverse_mass + bb.inverse_mass + dot( ja, ba.inverse_inertia * ja ) +
                            dot( jb, bb.inverse_inertia * jb );
          const fp64 p    = k > 0 ? ( -r.restitution * r.approach - vn ) / k : 0;
          const fp64 held = std::fmax( pushed[i] + p, 0.0 );
          const fp64 apply    = held - pushed[i];
          pushed[i]           = held;
          ba.velocity         = ba.velocity + normal * ( apply * ba.inverse_mass );
          ba.angular_velocity = ba.angular_velocity + ba.inverse_inertia * ( ja * apply );
          bb.velocity         = bb.velocity - normal * ( apply * bb.inverse_mass );
          bb.angular_velocity = bb.angular_velocity - bb.inverse_inertia * ( jb * apply );
        }
      }
    }
    // store the rows back
    for( uint32 i = 0; i < n; ++i ) {
      avbd_row &r = rows[i];
      switch( r.kind ) {
        case avbd_row_contact: {
          contact_pair  &c = cs.items[r.pair];
          point_impulse &s = c.impulse[r.point];
          s.lambda_n       = r.lambda[0];
          // the whole push, with what the last iteration's stiffness carried
          const row_eval e     = eval_row( w, st, r, alphas_of( o, o.post_stabilise ) );
          const fp64     stiff = std::fmax( r.penalty[0][0], r.penalty[1][0] );
          s.push               = std::fmax( -r.lambda[0] - stiff * e.c[0], 0.0 );
          s.lambda_t           = r.axis[1] * r.lambda[1] + r.axis[2] * r.lambda[2];
          for( int k = 0; k < 3; ++k ) {
            s.penalty[k]   = r.penalty[0][k];
            s.penalty_b[k] = r.penalty[1][k];
          }
          const fp64 l = std::sqrt( r.lambda[1] * r.lambda[1] + r.lambda[2] * r.lambda[2] );
          s.stuck      = r.lambda[0] < 0 && l < r.friction * std::fabs( r.lambda[0] );
          if( r.count == 3 ) {
            s.anchor_a = rotate( r.arm_a, conj( st.rotation[r.a] ) );
            s.anchor_b = rotate( r.arm_b, conj( st.rotation[r.b] ) );
          }
        } break;
        case avbd_row_friction: {
          contact_pair &c = cs.items[r.pair];
          c.avbd_lambda_t = r.axis[0] * r.lambda[0] + r.axis[1] * r.lambda[1];
          c.avbd_lambda_w = r.lambda[2];
          for( int side = 0; side < 2; ++side ) {
            for( int k = 0; k < 3; ++k ) {
              c.avbd_penalty[side][k] = r.penalty[side][k];
            }
          }
          const fp64 l    = std::sqrt( r.lambda[0] * r.lambda[0] + r.lambda[1] * r.lambda[1] );
          c.avbd_stuck    = r.bound_t > 0 && l < r.bound_t;
          c.avbd_anchor_a = rotate( r.arm_a, conj( st.rotation[r.a] ) );
          c.avbd_anchor_b = rotate( r.arm_b, conj( st.rotation[r.b] ) );
        } break;
        case avbd_row_rolling: {
          contact_pair &c = cs.items[r.pair];
          c.avbd_lambda_r = r.axis[0] * r.lambda[0] + r.axis[1] * r.lambda[1];
          for( int side = 0; side < 2; ++side ) {
            for( int k = 0; k < 2; ++k ) {
              c.avbd_rolling_penalty[side][k] = r.penalty[side][k];
            }
          }
        } break;
        case avbd_row_hinge: {
          as.hinge_lambda[r.pair]    = vec3( r.lambda[0], r.lambda[1], r.lambda[2] );
          as.hinge_penalty[r.pair]   = vec3( r.penalty[0][0], r.penalty[0][1], r.penalty[0][2] );
          as.hinge_penalty_b[r.pair] = vec3( r.penalty[1][0], r.penalty[1][1], r.penalty[1][2] );
          as.hinge_side[r.pair]      = r.side;
        } break;
        case avbd_row_ball: {
          as.joint_lambda[r.pair]    = vec3( r.lambda[0], r.lambda[1], r.lambda[2] );
          as.joint_penalty[r.pair]   = vec3( r.penalty[0][0], r.penalty[0][1], r.penalty[0][2] );
          as.joint_penalty_b[r.pair] = vec3( r.penalty[1][0], r.penalty[1][1], r.penalty[1][2] );
        } break;
      }
    }
    as.most_colours = colours > as.most_colours ? colours : as.most_colours;
    scratch.pop( scratch.pos() - mark );
    return avbd_step_info{ colours };
  }
} // namespace solver
