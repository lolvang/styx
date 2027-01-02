#pragma once

#include "../joints.h"
#include "avbd_body_helpers.inl"
#include "motor_helpers.inl"

// AVBD's joints: a joint's lines as the step begins, what they add to a body's system, the dual
// pass that updates them, and storing them back.

namespace styx {
  namespace physics {
    namespace helpers {
      using styx::helpers::pi;

      // The values of the lines on a joint's turning: a hinge's two alignments, how far the angle
      // is from the limit held and the tilt from its own, below 0 past them. 0 for those it doesn't
      // have.
      struct turn_values {
        fp64 align[2], stop, lean;
      };

      // One joint as the step solves it: three lines on the difference of its anchors along x, y
      // and z, two that keep a hinge's axes along each other, one for the nearer of its angle's
      // limits, and one for a ball's tilt. They are evaluated where the bodies are now, unlike a
      // contact's, as a joint swings far in a step.
      struct avbd_joint {
        uint32       a, b;
        uint32       index; // where it is stored back
        const joint *source;
        bool         spring; // its stiffness fixed, and its damping in the multipliers
        fp64         side;   // which limit is held: 1 the lower, -1 the upper, 0 none
        bool         leans;  // whether its tilt is held
        bool         turns;  // whether it has any of the lines on its turning
        avbd_line    pin[3];
        avbd_line    align[2];
        avbd_line    stop, lean;
        // The friction's lines, on how far A turns against B: about x, y and z, or for a hinge
        // about its axis as the step begins. A bound holds their forces together.
        uint32    rub_count; // 0 without friction
        fp64      driven[3]; // how far a motor is to turn B against A about them in the step
        vec3      rub_axis[3];
        avbd_line rub[3];
        vec3      rub_force, rub_stiff; // at the latest evaluation, along the axes
        // the part of the errors at the step's start that is left for later steps
        vec3 pin_left;
        fp64 align_left[2], stop_left, lean_left;
        // at the poses of the latest evaluation: the anchors' arms in the world, and the turning
        // lines' angular Jacobians per side
        vec3 arm[2];
        vec3 turn[2][4];
        // Where a ball leans on its tilt's limit, turning it sideways along the cone tilts it more
        // too, by the square of the turn: the axis of that turn, the stiffness it gives for each
        // Nm of the limit's torque, and what it was at the latest evaluation.
        vec3 sway_axis;
        fp64 sway_share, sway_stiff;
        // The lines' values, and the stiffness and the force that both bodies take along x, y and
        // z, each with the pass over the bodies it holds for (from 1): nothing they depend on moved
        // since.
        vec3        pin_value, stiff, force;
        turn_values turned;
        uint32      pin_seen, built, turned_seen;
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

      // The turning lines' values, their Jacobians refreshed: the alignments p . b, with p A's
      // perpendiculars and b B's axis, and the distances to the limits.
      inline turn_values turn_gap( const world &w, avbd_joint &r ) {
        const joint &j  = *r.source;
        const quat   qa = w.bodies[r.a].rotation, qb = w.bodies[r.b].rotation;
        turn_values  c = { { 0, 0 }, 0, 0 };
        for( int i = 0; i < 4; ++i ) {
          r.turn[0][i] = r.turn[1][i] = vec3( 0, 0, 0 );
        }
        const vec3 b = rotate( j.axis_b, qb );
        for( int i = 0; i < 2 && j.hinge; ++i ) {
          const vec3 p = rotate( j.perp_a[i], qa );
          c.align[i]   = dot( p, b );
          r.turn[0][i] = cross( p, b );
          r.turn[1][i] = cross( b, p );
        }
        if( r.side == 0 && !r.leans ) {
          return c;
        }
        ball_turn t;
        if( j.hinge ) {
          t.twist      = hinge_angle( w, j );
          t.twist_axis = rotate( j.axis_a, qa );
        } else {
          t = ball_turn_of( w, j );
        }
        if( r.side != 0 ) {
          c.stop       = r.side > 0 ? t.twist - j.lower : j.upper - t.twist;
          r.turn[0][2] = t.twist_axis * -r.side;
          r.turn[1][2] = t.twist_axis * r.side;
        }
        if( r.leans ) {
          c.lean                  = j.most_tilt - t.tilt;
          r.turn[0][3]            = t.tilt_axis;
          r.turn[1][3]            = -t.tilt_axis;
          r.sway_axis             = cross( t.twist_axis, t.tilt_axis );
          const fp64 l            = len( r.sway_axis );
          r.sway_axis             = l > 0 ? r.sway_axis / l : r.sway_axis;
          const sincos_res64 tilt = sin_cos( std::fmax( t.tilt, 1e-3 ) );
          r.sway_share            = t.tilt < pi / 2 ? tilt.cos / tilt.sin : 0;
        }
        return c;
      }

      // The same less what is left for later steps.
      inline vec3 pin_error( const world &w, avbd_joint &j ) {
        return pin_gap( w, j ) - j.pin_left;
      }
      inline turn_values turn_error( const world &w, avbd_joint &j ) {
        turn_values c = turn_gap( w, j );
        c.align[0] -= j.align_left[0];
        c.align[1] -= j.align_left[1];
        c.stop -= j.stop_left;
        c.lean -= j.lean_left;
        return c;
      }

      // Raises a line's stiffnesses to `start` times those of its bodies' masses, or the most.
      inline void start_stiffer( avbd_line &l, fp64 start, const avbd_tuning &t ) {
        for( int side = 0; side < 2; ++side ) {
          const fp64 least = start * ( l.most[side] / t.most );
          l.penalty[side]  = std::fmin( std::fmax( l.penalty[side], least ), l.most[side] );
        }
      }

      // Where friction's stiffness starts, times the other lines': from theirs, bars held out on it
      // sag 7 times as far before it holds, and it brakes less than its bound when it slips.
      constexpr fp64 rub_start = 100;

      // The friction's lines as the step begins.
      inline void set_joint_friction(
        avbd_joint &r, const world &w, const avbd_joint_memory &m, fp64 keep, const avbd_tuning &t
      ) {
        const joint &j = *r.source;
        r.rub_count    = 0;
        if( j.friction > 0 ) {
          r.rub_count = j.hinge ? 1 : 3;
        }
        r.driven[0] = r.driven[1] = r.driven[2] = 0; // until prepare_joint, which has the step
        // counted from the poses, as closing the joints' gaps before the step turns bodies too
        const quat qa = w.bodies[j.a].rotation, qb = w.bodies[j.b].rotation;
        const vec3 off =
          m.holds && !is_motor( j ) ? rotation_delta( qa * m.held, qb ) : vec3( 0, 0, 0 );
        for( uint32 i = 0; i < r.rub_count; ++i ) {
          r.rub_axis[i] = j.hinge ? rotate( j.axis_a, qa ) : world_axis( i );
          r.rub[i]      = line_of(
            dot( off, r.rub_axis[i] ), dot( m.friction, r.rub_axis[i] ) * keep,
            m.friction_penalty[0][i] * t.joint_kept, m.friction_penalty[1][i] * t.joint_kept
          );
        }
      }

      // How far the bodies have turned against each other along the friction's axes, with the share
      // `corrected` of what was left when the step began.
      inline vec3 rub_error( const avbd_joint &j, const avbd_start &st, fp64 corrected ) {
        const vec3 turned = st.move[j.a].turned - st.move[j.b].turned;
        fp64       c[3]   = { 0, 0, 0 };
        for( uint32 i = 0; i < j.rub_count; ++i ) {
          c[i] = corrected * j.rub[i].c0 + dot( j.rub_axis[i], turned ) + j.driven[i];
        }
        return vec3( c[0], c[1], c[2] );
      }

      // What a torque is scaled by to stay within the joint's friction.
      inline fp64 rub_share( const avbd_joint &j, const vec3 &f ) {
        const fp64 l2 = dot( f, f ), most = j.source->friction;
        return l2 > most * most ? most / std::sqrt( l2 ) : 1;
      }

      // The friction's torque and stiffness for the body on `side`. A torque cut to the bound takes
      // its stiffness with it: a stiff joint that slips would else hardly move in an iteration.
      inline void evaluate_rub(
        avbd_joint &j, const avbd_start &st, const avbd_tuning &t, int side, bool within
      ) {
        const vec3 c    = rub_error( j, st, 1 - t.joint_left );
        fp64       k[3] = { 0, 0, 0 }, l[3] = { 0, 0, 0 };
        for( uint32 i = 0; i < j.rub_count; ++i ) {
          k[i] = stiffness_at( j.rub[i], side, within );
          l[i] = j.rub[i].lambda;
        }
        const vec3 stiff( k[0], k[1], k[2] ), force = stiff * c + vec3( l[0], l[1], l[2] );
        const fp64 share = rub_share( j, force );
        j.rub_force      = force * share;
        j.rub_stiff      = stiff * share;
      }

      // The joint's lines as the step begins, with the share `keep` of last step's multipliers and
      // their stiffnesses faded. The limit's multiplier is dropped when the other limit is held
      // now.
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
        r.sway_stiff   = 0;
        r.pin_seen = r.built = r.turned_seen = 0;
        r.leans                              = j.tilt_limit && !j.hinge;
        r.turns                              = holds_turns( j );
        if( j.limit ) {
          const fp64 angle = j.hinge ? hinge_angle( w, j ) : twist_angle( w, j );
          r.side           = angle < 0.5 * ( j.lower + j.upper ) ? 1 : -1;
        }
        const vec3        gap  = pin_gap( w, r );
        const turn_values v    = turn_gap( w, r );
        const fp64        c[7] = { gap.x, gap.y, gap.z, v.align[0], v.align[1], v.stop, v.lean };
        avbd_line        *lines[7] = { &r.pin[0],   &r.pin[1], &r.pin[2], &r.align[0],
                                       &r.align[1], &r.stop,   &r.lean };
        for( uint32 i = 0; i < 7; ++i ) {
          const fp64 lambda = i == 5 && m.side != r.side ? 0 : m.lambda[i];
          *lines[i]         = line_of(
            c[i], lambda * keep, m.penalty[0][i] * t.joint_kept, m.penalty[1][i] * t.joint_kept
          );
        }
        set_joint_friction( r, w, m, keep, t );
      }

      // Sets a line's start, ramps and caps, and holds the stiffnesses it carried between start and
      // cap, for the angular Jacobians ja and jb and the linear one's squared length ll. As a
      // pair's (set_pair_stiffness): each side by its own body's mass over h^2, times its share.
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

      // A spring's lines, its force that of the step's end: the stiffness k + d / h, and the
      // damping's share of the stretch at the start as the multiplier, both fixed over the step. By
      // BDF2 h is its 2h/3 and `last` the bodies' last moves (else null), as its velocity remembers
      // those: without them the damping is 1.5 times too strong.
      inline void set_spring(
        avbd_joint &j, const world &w, fp64 h, const avbd_body_memory *last
      ) {
        const body &ba    = w.bodies[j.a];
        const body &bb    = w.bodies[j.b];
        const fp64  omega = 2 * pi * j.source->hertz;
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

      // How far a motor turns B against A about the friction's axes in a step to end it at its
      // speed. By BDF2 the speed is that of the last move too, as in set_spring.
      inline void set_motor( avbd_joint &j, const world &w, fp64 h, const avbd_body_memory *last ) {
        if( !is_motor( *j.source ) ) {
          return;
        }
        const bool by_a = last != nullptr && last[j.a].has_last;
        const bool by_b = last != nullptr && last[j.b].has_last;
        const vec3 none( 0, 0, 0 );
        const vec3 before =
          ( by_b ? last[j.b].last_turned : none ) - ( by_a ? last[j.a].last_turned : none );
        // h is 2/3 of the step, but for the first one, which is implicit Euler's
        const vec3 spin = motor_spin( w, *j.source, h * 3 / 2 );
        const vec3 turn = by_a || by_b ? spin * h + before / 3 : spin * ( h * 3 / 2 );
        for( uint32 i = 0; i < j.rub_count; ++i ) {
          j.driven[i] = dot( j.rub_axis[i], turn );
        }
      }

      // The joint's stiffnesses for a step of h, and what of its errors the step leaves: all, where
      // they were `closed` before it (avbd_joint_overlap_helpers.inl), as closing them in the solve
      // turns into speed, which piles of links on hinges fed on. A spring isn't closed: its stretch
      // is its force, not an error, and the solve takes some of what a sprung hinge's axes are off
      // each other. A gap to a limit is kept whole.
      inline void prepare_joint(
        avbd_joint &j, const world &w, const avbd_tuning &t, fp64 h, const fp64 *share, bool closed,
        const avbd_body_memory *last
      ) {
        const body &ba = w.bodies[j.a];
        const body &bb = w.bodies[j.b];
        // a limit's stiffness starts at the mass, and anchors held far firmer than it make it lag
        const bool limited = j.source->limit || j.source->tilt_limit;
        for( uint32 i = 0; i < 3; ++i ) {
          avbd_line &l = j.pin[i];
          set_line_stiffness( l, ba, bb, pin_turn( j, i, 0 ), pin_turn( j, i, 1 ), 1, t, h, share );
          start_stiffer( l, limited ? 1 : t.joint_start, t );
        }
        avbd_line *turning[4] = { &j.align[0], &j.align[1], &j.stop, &j.lean };
        for( uint32 i = 0; i < 4 && j.turns; ++i ) {
          // of a line that the joint doesn't have the Jacobians are 0, and so is all of it
          set_line_stiffness( *turning[i], ba, bb, j.turn[0][i], j.turn[1][i], 0, t, h, share );
        }
        for( uint32 i = 0; i < j.rub_count; ++i ) {
          avbd_line &l = j.rub[i];
          set_line_stiffness( l, ba, bb, j.rub_axis[i], -j.rub_axis[i], 0, t, h, share );
          start_stiffer( l, rub_start, t );
        }
        set_motor( j, w, h, last );
        const fp64 left = closed && !j.spring ? 1 : t.joint_left;
        j.pin_left      = vec3( j.pin[0].c0, j.pin[1].c0, j.pin[2].c0 ) * ( j.spring ? 0 : left );
        j.align_left[0] = left * j.align[0].c0;
        j.align_left[1] = left * j.align[1].c0;
        j.stop_left     = t.joint_left * std::fmin( j.stop.c0, 0.0 );
        j.lean_left     = t.joint_left * std::fmin( j.lean.c0, 0.0 );
        if( j.spring ) {
          set_spring( j, w, h, last );
        }
      }

      // Adds the joint to the sum of the body on `side`. `within` when both its bodies are in the
      // tree being solved.
      inline void add_joint(
        body_sum &sum, const world &w, avbd_joint &j, int side, bool within, const avbd_start &st,
        const avbd_tuning &t, uint32 pass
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
          evaluate_rub( j, st, t, side, within );
          j.built = pass;
        }
        sum.add_pins( j.arm[side], j.stiff, side == 0 ? j.force : -j.force );
        const fp64 rub_k[3] = { j.rub_stiff.x, j.rub_stiff.y, j.rub_stiff.z };
        const fp64 rub_f[3] = { j.rub_force.x, j.rub_force.y, j.rub_force.z };
        for( uint32 i = 0; i < j.rub_count; ++i ) {
          sum.add_turn( side == 0 ? j.rub_axis[i] : -j.rub_axis[i], rub_k[i], rub_f[i] );
        }
        if( !j.turns ) {
          return;
        }
        if( j.turned_seen != pass ) {
          j.turned      = turn_error( w, j );
          j.turned_seen = pass;
        }
        const turn_values &v = j.turned;
        for( int i = 0; i < 2 && j.source->hinge; ++i ) {
          const fp64 k = stiffness_at( j.align[i], side, within );
          sum.add_turn( j.turn[side][i], k, k * v.align[i] + j.align[i].lambda );
        }
        if( j.side != 0 ) {
          const fp64 k = stiffness_at( j.stop, side, within );
          sum.add_turn( j.turn[side][2], k, std::fmin( k * v.stop + j.stop.lambda, 0.0 ) );
        }
        if( j.leans ) {
          const fp64 k = stiffness_at( j.lean, side, within );
          sum.add_turn( j.turn[side][3], k, std::fmin( k * v.lean + j.lean.lambda, 0.0 ) );
          // by the torque that the passes have settled on, as the rest of it jumps about in a long
          // step
          j.sway_stiff = -j.lean.lambda * j.sway_share;
          sum.add_turn( side == 0 ? j.sway_axis : -j.sway_axis, j.sway_stiff, 0 );
        }
      }

      // The dual pass on a limit's line, which only pushes back.
      inline void update_limit( avbd_line &l, fp64 c ) {
        l.lambda = std::fmin( std::fmin( l.penalty[0], l.penalty[1] ) * c + l.lambda, 0.0 );
        if( l.lambda < 0 ) {
          grow( l, c );
        }
      }

      // The dual pass on a joint's friction.
      inline void update_rub( avbd_joint &j, const avbd_start &st, const avbd_tuning &t ) {
        const vec3 v    = rub_error( j, st, 1 - t.joint_left );
        const fp64 c[3] = { v.x, v.y, v.z };
        fp64       f[3] = { 0, 0, 0 };
        for( uint32 i = 0; i < j.rub_count; ++i ) {
          const avbd_line &l = j.rub[i];
          f[i]               = std::fmin( l.penalty[0], l.penalty[1] ) * c[i] + l.lambda;
        }
        const fp64 share = rub_share( j, vec3( f[0], f[1], f[2] ) );
        for( uint32 i = 0; i < j.rub_count; ++i ) {
          j.rub[i].lambda = f[i] * share;
          if( share == 1 ) {
            grow( j.rub[i], c[i] );
          }
        }
      }

      // The dual pass on a joint, after the pass before `next`. The values stay for that one, as
      // joint trees go first in it. A spring has nothing to update.
      inline void update_joint(
        const world &w, avbd_joint &j, const avbd_start &st, const avbd_tuning &t, uint32 next
      ) {
        update_rub( j, st, t );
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
        if( !j.turns ) {
          return;
        }
        j.turned      = turn_error( w, j );
        j.turned_seen = next;
        for( int i = 0; i < 2 && j.source->hinge; ++i ) {
          const fp64 c = j.turned.align[i];
          avbd_line &l = j.align[i];
          l.lambda     = std::fmin( l.penalty[0], l.penalty[1] ) * c + l.lambda;
          grow( l, c );
        }
        if( j.side != 0 ) {
          update_limit( j.stop, j.turned.stop );
        }
        if( j.leans ) {
          update_limit( j.lean, j.turned.lean );
        }
      }

      // Stores a joint for the next step, and in the world what it gave over h.
      inline void store_joint(
        world &w, avbd_joint &j, const avbd_start &st, avbd_joint_memory &m, fp64 h
      ) {
        const avbd_line *lines[7] = { &j.pin[0],   &j.pin[1], &j.pin[2], &j.align[0],
                                      &j.align[1], &j.stop,   &j.lean };
        for( int i = 0; i < 7; ++i ) {
          m.lambda[i]     = lines[i]->lambda;
          m.penalty[0][i] = lines[i]->penalty[0];
          m.penalty[1][i] = lines[i]->penalty[1];
        }
        m.side     = j.side;
        m.friction = vec3( 0, 0, 0 );
        for( uint32 i = 0; i < j.rub_count; ++i ) {
          m.friction               = m.friction + j.rub_axis[i] * j.rub[i].lambda;
          m.friction_penalty[0][i] = j.rub[i].penalty[0];
          m.friction_penalty[1][i] = j.rub[i].penalty[1];
        }
        // one that slipped holds on from where the step began, and a motor holds no place
        const fp64 bound = j.source->friction * below_bound;
        const bool holds = j.rub_count > 0 && !is_motor( *j.source ) &&
                           dot( m.friction, m.friction ) < bound * bound;
        if( holds && !m.holds ) {
          m.held = conj( st.rotation[j.a] ) * st.rotation[j.b];
        }
        m.holds = holds;

        vec3 force = vec3( j.pin[0].lambda, j.pin[1].lambda, j.pin[2].lambda );
        if( j.spring ) {
          // the multipliers are its damping alone
          const vec3 c = pin_error( w, j );
          force =
            force +
            vec3( c.x * j.pin[0].penalty[0], c.y * j.pin[1].penalty[0], c.z * j.pin[2].penalty[0] );
        }
        joint_impulse &to = w.joints[j.index].impulse;
        to.force          = force * -h;
        to.friction       = m.friction * -h;
        if( j.source->hinge ) {
          to.align[0] = j.align[0].lambda * h;
          to.align[1] = j.align[1].lambda * h;
        }
        to.limit = j.stop.lambda * j.side * h;
        to.tilt  = j.leans ? -j.lean.lambda * h : 0;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
