#pragma once

#include "../joints.h"
#include "avbd_body_helpers.inl"

// AVBD's joints: a joint's lines as the step begins, what they add to a body's system, the dual
// pass that updates them, and storing them back.

namespace styx {
  namespace physics {
    namespace helpers {
  // One joint as the step solves it: three lines on the difference of its anchors along x, y and z,
  // two that keep a hinge's axes along each other, and one for the nearer of its limits. They are
  // evaluated where the bodies are now, unlike a contact's, as a joint swings far in a step.
  struct avbd_joint {
    uint32       a, b;
    uint32       index;  // where it is stored back
    const joint *source;
    bool         spring; // its stiffness fixed, and its damping in the multipliers
    fp64         side;   // which limit is held: 1 the lower, -1 the upper, 0 none
    avbd_line    pin[3];
    avbd_line    align[2];
    avbd_line    stop;
    // the part of the errors at the step's start that is left for later steps
    vec3 pin_left;
    fp64 align_left[2], stop_left;
    // at the poses of the latest evaluation: the anchors' arms in the world, and the hinge lines'
    // angular Jacobians per side
    vec3 arm[2];
    vec3 turn[2][3];
    // The lines' values, and the stiffness and the force that both bodies take along x, y and z,
    // each with the pass over the bodies it holds for (from 1): nothing they depend on moved since.
    vec3   pin_value, stiff, force, hinge_value;
    uint32 pin_seen, built, hinge_seen;
  };

  // Whether a joint is in use and holds a body that moves.
  inline bool holds_moving( const world &w, const joint &j ) {
    return j.used && ( w.bodies[j.a].inverse_mass > 0 || w.bodies[j.b].inverse_mass > 0 );
  }

  inline vec3 world_axis( uint32 i ) {
    return vec3( i == 0 ? 1 : 0, i == 1 ? 1 : 0, i == 2 ? 1 : 0 );
  }

  // An anchor line's angular Jacobian for the body on `side`.
  inline vec3 pin_turn( const avbd_joint &j, uint32 i, int side ) {
    const vec3 t = cross( j.arm[side], world_axis( i ) );
    return side == 0 ? t : -t;
  }

  // How far the anchors are from each other, the arms refreshed.
  inline vec3 pin_gap( const world &w, avbd_joint &j ) {
    const body &ba = w.bodies[j.a];
    const body &bb = w.bodies[j.b];
    j.arm[0]       = rotate( j.source->local_a, ba.rotation );
    j.arm[1]       = rotate( j.source->local_b, bb.rotation );
    return ( ba.position + j.arm[0] ) - ( bb.position + j.arm[1] );
  }

  // The hinge lines' values, their Jacobians refreshed: the alignments p . b, with p A's
  // perpendiculars and b B's axis, and the angle's distance to the limit held, below 0 past it.
  inline vec3 hinge_gap( const world &w, avbd_joint &r ) {
    const joint &j  = *r.source;
    const quat   qa = w.bodies[r.a].rotation, qb = w.bodies[r.b].rotation;
    const vec3   b = rotate( j.axis_b, qb );
    fp64         c[3];
    for( int i = 0; i < 2; ++i ) {
      const vec3 p = rotate( j.perp_a[i], qa );
      c[i]         = dot( p, b );
      r.turn[0][i] = cross( p, b );
      r.turn[1][i] = cross( b, p );
    }
    c[2]         = 0;
    r.turn[0][2] = r.turn[1][2] = vec3( 0, 0, 0 );
    if( r.side != 0 ) {
      const vec3 n = rotate( j.axis_a, qa );
      const fp64 a = hinge_angle( w, j );
      c[2]         = r.side > 0 ? a - j.lower : j.upper - a;
      r.turn[0][2] = n * -r.side;
      r.turn[1][2] = n * r.side;
    }
    return vec3( c[0], c[1], c[2] );
  }

  // The same less what is left for later steps.
  inline vec3 pin_error( const world &w, avbd_joint &j ) { return pin_gap( w, j ) - j.pin_left; }
  inline vec3 hinge_error( const world &w, avbd_joint &j ) {
    return hinge_gap( w, j ) - vec3( j.align_left[0], j.align_left[1], j.stop_left );
  }

  // The joint's lines as the step begins, with the share `keep` of last step's multipliers and
  // their stiffnesses faded. The limit's multiplier is dropped when the other limit is held now.
  inline void set_joint(
    avbd_joint &r, const world &w, uint32 index, const avbd_joint_memory &m, fp64 keep,
    const avbd_tuning &t
  ) {
    const joint &j = w.joints[index];
    r.a            = j.a;
    r.b            = j.b;
    r.index        = index;
    r.source       = &j;
    r.spring       = j.hertz > 0;
    r.side         = 0;
    r.pin_seen = r.built = r.hinge_seen = 0;
    if( j.hinge && j.limit ) {
      r.side = hinge_angle( w, j ) < 0.5 * ( j.lower + j.upper ) ? 1 : -1;
    }
    const vec3 gap      = pin_gap( w, r );
    const vec3 skew     = j.hinge ? hinge_gap( w, r ) : vec3( 0, 0, 0 );
    const fp64 c[6]     = { gap.x, gap.y, gap.z, skew.x, skew.y, skew.z };
    avbd_line *lines[6] = { &r.pin[0], &r.pin[1], &r.pin[2], &r.align[0], &r.align[1], &r.stop };
    for( uint32 i = 0; i < 6; ++i ) {
      const fp64 lambda = i == 5 && m.side != r.side ? 0 : m.lambda[i];
      *lines[i]         = line_of(
        c[i], lambda * keep, m.penalty[0][i] * t.joint_kept, m.penalty[1][i] * t.joint_kept
      );
    }
  }

  // Sets a line's start, ramps and caps, and holds the stiffnesses it carried between start and
  // cap, for the angular Jacobians ja and jb and the linear one's squared length ll. As a pair's
  // (set_pair_stiffness): each side by its own body's mass over h^2, times its share.
  inline void set_line_stiffness(
    avbd_line &l, const body &ba, const body &bb, const vec3 &ja, const vec3 &jb, fp64 ll,
    const avbd_tuning &t, fp64 h, const fp64 *share
  ) {
    const fp64 ka   = ba.inverse_mass * ll + dot( ja, ba.inverse_inertia * ja );
    const fp64 kb   = bb.inverse_mass * ll + dot( jb, bb.inverse_inertia * jb );
    fp64       s[2] = { ka > 0 ? 1 / ( ka * h * h ) : 0, kb > 0 ? 1 / ( kb * h * h ) : 0 };
    s[0] *= share[0];
    s[1] *= share[1];
    // a side that can't move takes the other's
    s[0] = s[0] > 0 ? s[0] : s[1];
    s[1] = s[1] > 0 ? s[1] : s[0];
    for( int side = 0; side < 2; ++side ) {
      l.ramp[side]    = t.ramp * s[side];
      l.most[side]    = t.most * s[side];
      l.penalty[side] = std::fmin( std::fmax( l.penalty[side], s[side] ), l.most[side] );
    }
  }

  // A spring's lines, its force that of the step's end: the stiffness k + d / h, and the damping's
  // share of the stretch at the start as the multiplier, both fixed over the step. By BDF2 h is its
  // 2h/3 and `last` the bodies' last moves (else null), as its velocity remembers those: without
  // them the damping is 1.5 times too strong.
  inline void set_spring( avbd_joint &j, const world &w, fp64 h, const avbd_body_memory *last ) {
    const body &ba    = w.bodies[j.a];
    const body &bb    = w.bodies[j.b];
    const fp64  omega = 2 * 3.14159265358979323846 * j.source->hertz;
    for( uint32 i = 0; i < 3; ++i ) {
      const vec3 e = world_axis( i ), ta = pin_turn( j, i, 0 ), tb = pin_turn( j, i, 1 );
      const fp64 m = effective_mass( ba, bb, ta, tb );
      const fp64 k = m * omega * omega, d = 2 * j.source->damping_ratio * m * omega;
      fp64       moved = 0;
      if( last != nullptr && last[j.a].has_last ) {
        moved += dot( e, last[j.a].last_moved ) + dot( ta, last[j.a].last_turned );
      }
      if( last != nullptr && last[j.b].has_last ) {
        moved += dot( tb, last[j.b].last_turned ) - dot( e, last[j.b].last_moved );
      }
      avbd_line &l = j.pin[i];
      l.lambda     = -d * ( l.c0 + moved / 3 ) / h;
      l.penalty[0] = l.penalty[1] = l.most[0] = l.most[1] = k + d / h;
      l.ramp[0] = l.ramp[1] = 0;
    }
  }

  // The joint's stiffnesses for a step of h, and what of its errors the step leaves: all, where
  // they were `closed` before it (avbd_joint_overlap_helpers.inl), as closing them in the solve
  // turns into speed, which piles of links on hinges fed on. A spring's stretch is its force, not
  // an error, and a gap to a limit is kept whole.
  inline void prepare_joint(
    avbd_joint &j, const world &w, const avbd_tuning &t, fp64 h, const fp64 *share, bool closed,
    const avbd_body_memory *last
  ) {
    const body &ba = w.bodies[j.a];
    const body &bb = w.bodies[j.b];
    for( uint32 i = 0; i < 3; ++i ) {
      set_line_stiffness(
        j.pin[i], ba, bb, pin_turn( j, i, 0 ), pin_turn( j, i, 1 ), 1, t, h, share
      );
    }
    for( uint32 i = 0; i < 3; ++i ) {
      // without a limit held the last one's Jacobians are 0, and so is all of it
      avbd_line &l = i < 2 ? j.align[i] : j.stop;
      const vec3 none( 0, 0, 0 );
      const vec3 ja = j.source->hinge ? j.turn[0][i] : none;
      const vec3 jb = j.source->hinge ? j.turn[1][i] : none;
      set_line_stiffness( l, ba, bb, ja, jb, 0, t, h, share );
    }
    const fp64 left = closed ? 1 : t.joint_left;
    j.pin_left      = vec3( j.pin[0].c0, j.pin[1].c0, j.pin[2].c0 ) * ( j.spring ? 0 : left );
    j.align_left[0] = left * j.align[0].c0;
    j.align_left[1] = left * j.align[1].c0;
    j.stop_left     = t.joint_left * std::fmin( j.stop.c0, 0.0 );
    if( j.spring ) {
      set_spring( j, w, h, last );
    }
  }

  // Adds the joint to the sum of the body on `side`. `within` when both its bodies are in the tree
  // being solved.
  inline void add_joint(
    body_sum &sum, const world &w, avbd_joint &j, int side, bool within, uint32 pass
  ) {
    if( j.built != pass ) {
      if( j.pin_seen != pass ) {
        j.pin_value = pin_error( w, j );
      }
      j.stiff = vec3(
        stiffness_at( j.pin[0], side, within ), stiffness_at( j.pin[1], side, within ),
        stiffness_at( j.pin[2], side, within )
      );
      j.force =
        j.stiff * j.pin_value + vec3( j.pin[0].lambda, j.pin[1].lambda, j.pin[2].lambda );
      j.built = pass;
    }
    sum.add_pins( j.arm[side], j.stiff, side == 0 ? j.force : -j.force );
    if( !j.source->hinge ) {
      return;
    }
    if( j.hinge_seen != pass ) {
      j.hinge_value = hinge_error( w, j );
      j.hinge_seen  = pass;
    }
    const fp64 k[3] = { stiffness_at( j.align[0], side, within ),
                        stiffness_at( j.align[1], side, within ),
                        stiffness_at( j.stop, side, within ) };
    sum.add_turn( j.turn[side][0], k[0], k[0] * j.hinge_value.x + j.align[0].lambda );
    sum.add_turn( j.turn[side][1], k[1], k[1] * j.hinge_value.y + j.align[1].lambda );
    if( j.side != 0 ) {
      sum.add_turn(
        j.turn[side][2], k[2], std::fmin( k[2] * j.hinge_value.z + j.stop.lambda, 0.0 )
      );
    }
  }

  // The dual pass on a joint, after the pass before `next`. The values stay for that one, as
  // joint trees go first in it. A spring has nothing to update.
  inline void update_joint( const world &w, avbd_joint &j, uint32 next ) {
    if( !j.spring ) {
      j.pin_value     = pin_error( w, j );
      j.pin_seen      = next;
      const fp64 c[3] = { j.pin_value.x, j.pin_value.y, j.pin_value.z };
      for( int i = 0; i < 3; ++i ) {
        avbd_line &l = j.pin[i];
        l.lambda     = std::fmin( l.penalty[0], l.penalty[1] ) * c[i] + l.lambda;
        grow( l, c[i] );
      }
    }
    if( !j.source->hinge ) {
      return;
    }
    j.hinge_value   = hinge_error( w, j );
    j.hinge_seen    = next;
    const fp64 c[2] = { j.hinge_value.x, j.hinge_value.y };
    for( int i = 0; i < 2; ++i ) {
      avbd_line &l = j.align[i];
      l.lambda     = std::fmin( l.penalty[0], l.penalty[1] ) * c[i] + l.lambda;
      grow( l, c[i] );
    }
    if( j.side != 0 ) {
      avbd_line &l = j.stop;
      l.lambda     = std::fmin(
        std::fmin( l.penalty[0], l.penalty[1] ) * j.hinge_value.z + l.lambda, 0.0
      );
      if( l.lambda < 0 ) {
        grow( l, j.hinge_value.z );
      }
    }
  }

  // Stores a joint for the next step, and in the world what it gave over h.
  inline void store_joint( world &w, avbd_joint &j, avbd_joint_memory &m, fp64 h ) {
    const avbd_line *lines[6] = { &j.pin[0],   &j.pin[1],   &j.pin[2],
                                  &j.align[0], &j.align[1], &j.stop };
    for( int i = 0; i < 6; ++i ) {
      m.lambda[i]     = lines[i]->lambda;
      m.penalty[0][i] = lines[i]->penalty[0];
      m.penalty[1][i] = lines[i]->penalty[1];
    }
    m.side     = j.side;
    vec3 force = vec3( j.pin[0].lambda, j.pin[1].lambda, j.pin[2].lambda );
    if( j.spring ) {
      // the multipliers are its damping alone
      const vec3 c = pin_error( w, j );
      force        = force + vec3( c.x * j.pin[0].penalty[0], c.y * j.pin[1].penalty[0],
                                   c.z * j.pin[2].penalty[0] );
    }
    joint_impulse &to = w.joints[j.index].impulse;
    to.force          = force * -h;
    if( j.source->hinge ) {
      to.align[0] = j.align[0].lambda * h;
      to.align[1] = j.align[1].lambda * h;
      to.limit    = j.stop.lambda * j.side * h;
    }
  }
    } // namespace helpers
  } // namespace physics
} // namespace styx
