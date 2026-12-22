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
    uint32      iterations = 10;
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
    // friction per manifold: a sticking pair keeps last step's anchors (its offset and its arms)
    // only while both are within this of the friction centre; a rolling body's anchors turn away
    // from the contact, so it is released (0 always keeps them), m
    fp64 stick_reach = 0.01;
    // with friction per manifold, rolling resistance as the soft step's (its `rolling`, 0 there)
    fp64   rolling                = 0.5;
    fp64   restitution_threshold  = 1; // m/s
    uint32 restitution_iterations = 2;
    // steps per frame, for an experiment: the frame's contacts are reused by each, their
    // distances stale after the first, so only joint scenes are meaningful
    uint32 steps = 1;
    fp64   alpha = 0.95; // the share of the error at the step's start left for later
    // alpha's four jobs, each its own value (step 4's split); below 0 they take alpha: the share
    // of a contact's overlap, of a sticking point's slide, and of a joint's or hinge's error left
    // for later steps, and the share of last step's multipliers carried into this one
    // With overlaps projected apart before the step (project.h) a contact's carried force is
    // mostly the weight it holds, so contacts carry 0.95 at every iteration count.
    fp64 contact_alpha = 0.9, friction_alpha = -1, joint_alpha = 0.8, warm_alpha = 0.95;
    // the carried share by the iteration count, 1 - 1 / iterations (unless warm_alpha is set):
    // few iterations cannot rebuild a stale carried force, many can use more of it; the default
    // without projection before it
    bool warm_by_iterations = false;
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
    if( o.warm_by_iterations && o.warm_alpha < 0 ) {
      return ( 1 - 1.0 / fp64( o.iterations > 0 ? o.iterations : 1 ) ) * o.gamma;
    }
    return alpha_or( o.warm_alpha, o ) * o.gamma;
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
    vec3 *joint_lambda;
    vec3 *joint_penalty; // 0 before the joint's first step
    vec3 *joint_penalty_b;
    // per hinge: its angular rows' multipliers, stiffnesses, and the limit side they were for
    vec3  *hinge_lambda;
    vec3  *hinge_penalty;
    vec3  *hinge_penalty_b;
    fp64  *hinge_side;
    uint32 capacity;
    uint32 most_colours; // the most colours a step needed
  };

  inline avbd_state make_avbd_state( uint32 bodies, uint32 joints, mem::arena_ref arena ) {
    avbd_state s;
    s.previous_velocity = arena.push_array<vec3>( bodies );
    s.joint_lambda      = arena.push_array<vec3>( joints );
    s.joint_penalty     = arena.push_array<vec3>( joints );
    s.joint_penalty_b   = arena.push_array<vec3>( joints );
    s.hinge_lambda      = arena.push_array<vec3>( joints );
    s.hinge_penalty     = arena.push_array<vec3>( joints );
    s.hinge_penalty_b   = arena.push_array<vec3>( joints );
    s.hinge_side        = arena.push_array<fp64>( joints );
    for( uint32 i = 0; i < bodies; ++i ) {
      s.previous_velocity[i] = vec3( 0, 0, 0 );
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
    s.capacity     = bodies;
    s.most_colours = 0;
    return s;
  }

  // ---- 6x6 systems ----

  struct vec6 {
    fp64 v[6];
  };

  struct mat6 {
    fp64 m[6][6];
  };

  // a x = b for a symmetric positive definite a, by LDL^T.
  inline vec6 solve6( const mat6 &a, const vec6 &b ) {
    fp64 l[6][6], d[6];
    for( int i = 0; i < 6; ++i ) {
      for( int j = 0; j < i; ++j ) {
        fp64 s = a.m[i][j];
        for( int k = 0; k < j; ++k ) {
          s -= l[i][k] * l[j][k] * d[k];
        }
        l[i][j] = s / d[j];
      }
      fp64 s = a.m[i][i];
      for( int k = 0; k < i; ++k ) {
        s -= l[i][k] * l[i][k] * d[k];
      }
      d[i] = s;
    }
    vec6 y;
    for( int i = 0; i < 6; ++i ) {
      fp64 s = b.v[i];
      for( int k = 0; k < i; ++k ) {
        s -= l[i][k] * y.v[k];
      }
      y.v[i] = s;
    }
    vec6 x;
    for( int i = 5; i >= 0; --i ) {
      fp64 s = y.v[i] / d[i];
      for( int k = i + 1; k < 6; ++k ) {
        s -= l[k][i] * x.v[k];
      }
      x.v[i] = s;
    }
    return x;
  }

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
    avbd_row_kind kind;
    uint32        a, b;
    uint32        pair, point; // where the row is stored back: the contact and its point, or
                               // the joint (pair)
    vec3 axis[3];              // contact: the normal from B towards A, then the tangents; ball:
                               // x, y, z
    // contact: the anchors from the centres of mass at the step's start, world; ball: the
    // anchors in each body's frame
    vec3 arm_a, arm_b;
    fp64 c0[3]; // the rows at the step's start (contact: gap and tangent offsets with the slop;
                // ball: the anchors' difference)
    fp64 lambda[3];
    // per side (0: A, 1: B); the same on both sides unless per_side
    fp64 penalty[2][3];
    fp64 start_penalty[2][3], ramp[2][3], most_penalty[2][3];
    fp64 friction;
    fp64 restitution; // contact: the larger of the two bodies'
    fp64 approach;    // contact: the normal velocity at the step's start, below 0 approaching
    // The angular Jacobians per side (the linear ones are the axes, negated for B) and, for a
    // ball row, its anchors' arms in the world. A contact's are set once per step; a ball row's
    // at each evaluation, from the bodies' current rotations.
    vec3 ang[2][3];
    vec3 world_arm[2];
    // The rows in use (a contact point with friction per manifold has its normal only), and
    // their linear Jacobians for A (the axes, or 0 for the twist; negated for B).
    uint32 count;
    vec3   lin[3];
    // friction per manifold: the pair's point rows (the rows just before this one), each point's
    // distance from the friction centre, and the bounds from the points' normal multipliers
    uint32 points;
    fp64   lever[4];
    fp64   bound_t, bound_w;
    // friction and rolling rows: how far back the pair's first point row is, and the rolling
    // row's share of the twist's bound
    uint32 back;
    fp64   scale;
    // a hinge: its joint, and which limit its third row holds (1 the lower, -1 the upper, 0 none)
    const joint *source;
    fp64         side;
    // a soft ball joint (decision 0.8): a spring, its stiffness fixed and its damping in lambda
    bool spring;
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
        e = hinge_values( w, r );
        // alpha leaves part of the step's starting error for later steps, as the ball's; the
        // limit keeps a gap whole, as a contact's
        e.c[0] -= alpha.joint * r.c0[0];
        e.c[1] -= alpha.joint * r.c0[1];
        e.c[2] -= alpha.joint * std::fmin( r.c0[2], 0.0 );
      } break;
      case avbd_row_ball: {
        set_ball_jacobians( r, w );
        const vec3 d =
          ( w.bodies[r.a].position + r.world_arm[0] ) - ( w.bodies[r.b].position + r.world_arm[1] );
        for( int i = 0; i < 3; ++i ) {
          // a spring keeps its whole stretch: it is the spring's force, not an error to spread
          e.c[i] = dot( d, r.axis[i] ) - ( r.spring ? 0 : alpha.joint ) * r.c0[i];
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
  inline row_force forces_of( const avbd_row &r, const row_eval &e, int side ) {
    row_force   out;
    const fp64 *k = r.penalty[side];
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

  // A friction row's bounds from its pair's points (the rows just before it): the tangents to mu
  // times the summed normal multipliers, the twist to mu times each one by its lever (Box3D's).
  inline void set_friction_bounds( avbd_row &f, const avbd_row *points ) {
    fp64 total = 0, twist = 0;
    for( uint32 k = 0; k < f.points; ++k ) {
      total += std::fabs( points[k].lambda[0] );
      twist += std::fabs( points[k].lambda[0] ) * f.lever[k];
    }
    f.bound_t = f.kind == avbd_row_rolling ? f.scale * f.friction * twist : f.friction * total;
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
  // over the step: no ramp, no multiplier carried.
  inline void set_spring( avbd_row &r, const world &w, fp64 h ) {
    const body  &ba    = w.bodies[r.a];
    const body  &bb    = w.bodies[r.b];
    const joint &j     = *r.source;
    const fp64   omega = 2 * 3.14159265358979323846 * j.hertz;
    for( int i = 0; i < 3; ++i ) {
      const fp64 m = effective_mass( ba, bb, r.ang[0][i], r.ang[1][i] );
      const fp64 k = m * omega * omega, d = 2 * j.damping_ratio * m * omega;
      r.lambda[i] = -d * r.c0[i] / h;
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
    const body &ba = w.bodies[r.a];
    const body &bb = w.bodies[r.b];
    for( int i = 0; i < 3; ++i ) {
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
          r.ramp[side][i]          = o.beta_scale * s[side];
          r.most_penalty[side][i]  = o.max_scale * cap[side];
        } else {
          r.start_penalty[side][i] = o.penalty_min;
          r.ramp[side][i]          = o.beta;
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
    r.axis[1]     = any_perpendicular( c.m.normal );
    r.axis[2]     = cross( c.m.normal, r.axis[1] );
    r.friction    = std::sqrt( ba.friction * bb.friction );
    r.restitution = std::fmax( ba.restitution, bb.restitution );
    r.count       = o.friction_per_manifold ? 1 : 3;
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
    r.points      = c.m.count;
    r.back        = c.m.count;
    r.scale       = 0;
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
    r.back     = f.back + 1;
    r.scale    = o.rolling;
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
    r.count = 3;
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
    const fp64  h = dt, ih2 = 1 / ( h * h );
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
      rows[n++] = ball_row_of( w, js.items[i], i, as, o );
      if( js.items[i].hinge ) {
        rows[n++] = hinge_row_of( w, js.items[i], i, as, o );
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
    for( uint32 i = 0; i < n; ++i ) {
      avbd_row    &r    = rows[i];
      const uint32 b[2] = { r.a, r.b };
      const fp64   l    = std::sqrt(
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
      set_row_stiffness( r, w, o, h, share );
      for( int side = 0; side < 2; ++side ) {
        for( int k = 0; k < 3; ++k ) {
          r.penalty[side][k] = std::fmin(
            std::fmax( r.penalty[side][k], r.start_penalty[side][k] ), r.most_penalty[side][k]
          );
        }
      }
      if( r.kind == avbd_row_ball && r.spring ) {
        set_spring( r, w, h );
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
    // the world inertias, held through the step, and the predicted poses; the bodies start from
    // VBD's adaptive guess
    mat3      *inertia  = scratch.push_array<mat3>( w.count );
    vec3      *inertial = scratch.push_array<vec3>( w.count );
    quat      *turn     = scratch.push_array<quat>( w.count );
    const fp64 g2       = dot( w.gravity, w.gravity );
    for( uint32 i = 0; i < w.count; ++i ) {
      body &b = w.bodies[i];
      if( b.inverse_mass == 0 ) {
        continue;
      }
      const mat3 rm   = mat3( b.rotation );
      inertia[i]      = rm * b.inertia_local * transpose( rm );
      inertial[i]     = b.position + b.velocity * h + w.gravity * ( h * h );
      const vec3 spin = o.gyroscopic && b.gyroscopic ? gyroscopic_step( b, h ) : b.angular_velocity;
      turn[i]         = rotation_step( b.rotation, spin, h, o.exact_rotation );
      const vec3 acc  = ( b.velocity - as.previous_velocity[i] ) / h;
      fp64       wt   = g2 > 0 ? dot( acc, w.gravity ) / g2 : 0;
      wt              = std::isfinite( wt ) ? std::fmin( std::fmax( wt, 0.0 ), 1.0 ) : 0;
      as.previous_velocity[i] = b.velocity;
      b.position              = b.position + b.velocity * h + w.gravity * ( wt * h * h );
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
      // the primal sweep, colour by colour
      for( uint32 q = 0; q < count; ++q ) {
        const uint32 i = order[q];
        body        &b = w.bodies[i];
        const fp64   m = 1 / b.inverse_mass;
        mat6         lhs;
        vec6         rhs;
        // the lower triangle only: the system is symmetric and solve6 reads no more
        for( int r = 0; r < 6; ++r ) {
          for( int c = 0; c <= r; ++c ) {
            lhs.m[r][c] = 0;
          }
        }
        const vec3 dl = ( b.position - inertial[i] ) * ( m * ih2 );
        const vec3 da = inertia[i] * rotation_delta( b.rotation, turn[i], o.exact_rotation ) * ih2;
        rhs.v[0]      = dl.x;
        rhs.v[1]      = dl.y;
        rhs.v[2]      = dl.z;
        rhs.v[3]      = da.x;
        rhs.v[4]      = da.y;
        rhs.v[5]      = da.z;
        for( int r = 0; r < 3; ++r ) {
          lhs.m[r][r] = m * ih2;
          for( int c = 0; c <= r; ++c ) {
            lhs.m[3 + r][3 + c] = inertia[i]( uint32( r ), uint32( c ) ) * ih2;
          }
        }
        for( uint32 k = first[i]; k < first[i + 1]; ++k ) {
          avbd_row &r    = rows[index[k]];
          const int side = r.a == i ? 0 : 1;
          if( r.kind == avbd_row_friction || r.kind == avbd_row_rolling ) {
            set_friction_bounds( r, &r - r.back );
          }
          const row_eval  e = eval_row( w, st, r, alpha );
          const row_force f = forces_of( r, e, side );
          for( uint32 s = 0; s < r.count; ++s ) {
            const vec3 jl   = side == 0 ? r.lin[s] : -r.lin[s];
            const vec3 ja   = r.ang[side][s];
            const fp64 j[6] = { jl.x, jl.y, jl.z, ja.x, ja.y, ja.z };
            const fp64 k_s  = r.penalty[side][s];
            for( int x = 0; x < 6; ++x ) {
              rhs.v[x] += j[x] * f.f[s];
              const fp64 kx = k_s * j[x];
              for( int y = 0; y <= x; ++y ) {
                lhs.m[x][y] += kx * j[y];
              }
            }
            if( r.kind == avbd_row_ball ) {
              const vec3 g = ball_hessian_diagonal( r.world_arm[side], r.axis[s], f.f[s] );
              lhs.m[3][3] += g.x;
              lhs.m[4][4] += g.y;
              lhs.m[5][5] += g.z;
            }
          }
        }
        const vec6 dx = solve6( lhs, rhs );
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
          }
          update_row( rows[i], eval_row( w, st, rows[i], alpha ) );
        }
      }
      if( it + 1 == o.iterations ) {
        for( uint32 i = 0; i < w.count; ++i ) {
          body &b = w.bodies[i];
          if( b.inverse_mass == 0 ) {
            continue;
          }
          b.velocity         = st.moved[i] / h;
          b.angular_velocity = st.turned[i] / h;
        }
      }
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
      const avbd_row &r = rows[i];
      switch( r.kind ) {
        case avbd_row_contact: {
          contact_pair  &c = cs.items[r.pair];
          point_impulse &s = c.impulse[r.point];
          s.lambda_n       = r.lambda[0];
          s.lambda_t       = r.axis[1] * r.lambda[1] + r.axis[2] * r.lambda[2];
          for( int k = 0; k < 3; ++k ) {
            s.penalty[k]   = r.penalty[0][k];
            s.penalty_b[k] = r.penalty[1][k];
          }
          const fp64 l = std::sqrt( r.lambda[1] * r.lambda[1] + r.lambda[2] * r.lambda[2] );
          s.stuck      = r.lambda[0] < 0 && l < r.friction * std::fabs( r.lambda[0] );
          s.anchor_a   = rotate( r.arm_a, conj( st.rotation[r.a] ) );
          s.anchor_b   = rotate( r.arm_b, conj( st.rotation[r.b] ) );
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
