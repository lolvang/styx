#pragma once

#include "../../algo/algo.h"
#include "../joints.h"
#include "motor_helpers.inl"
#include "soft_spring_helpers.inl"

// The soft step's joints, solved one at a time in the order of their slots: Box3D's spherical and
// revolute joints, the anchors held by three rows solved together, a hinge's axes by two more, and
// the limits by one each. Friction goes first, so that what holds the joint gets the last word.
//
// Several threads take them in rounds: each joint in the first one after those of all joints before
// it that share a moving body with it. So the joints of a round have nothing to do with each other,
// and the result is the same as in the order of their slots. Nobody writes to a body that doesn't
// move, as many joints may hold on to it.

namespace styx {
  namespace physics {
    namespace helpers {
      // A row on B's spin less A's about an axis: the spins that a unit impulse gives, and mass.
      struct turn_row {
        vec3 axis, spin_a, spin_b;
        fp64 mass;
      };

      // The rows that hold a joint's turning, as the bodies stand: a hinge's two alignments
      // (b x p) with their values (p . b), the turn about its axis or a ball's twist, and a ball's
      // tilt, with their angles. Those the joint doesn't have are not set.
      struct joint_turns {
        turn_row align[2];
        fp64     value[2];
        turn_row turn, tilt;
        fp64     angle, tilted;
      };

      // A symmetric 3 x 3 matrix.
      struct sym3 {
        fp64 xx, xy, xz, yy, yz, zz;
      };

      struct joint_row {
        uint32 a, b;
        vec3   frame_a, frame_b; // anchors from the centres of mass, world, at prepare
        vec3   delta_centre;     // B's centre less A's at prepare
        vec3   impulse;
        // at the bodies' poses now (update_joint): the anchors, the gap and the inverse of the
        // effective mass, and the rows that hold its turning, null without any
        vec3         arm_a, arm_b, gap;
        sym3         mass;
        joint_turns *turns;
        // its joint, a hinge's alignment impulses (x, y) and the limits'
        const joint *source;
        vec3         align_impulse;
        fp64         lower_impulse, upper_impulse, tilt_impulse;
        softness     spring; // a soft joint's, at its own frequency
        // the friction's impulse, the most it may be, and the inverse of its effective mass now
        vec3           friction;
        fp64           most_friction;
        vec3           drive; // B's spin less A's that the friction holds: 0, or a motor's
        fp64           h;
        motor_softness give;
        sym3           turn_mass, turn_give; // the latter a motor's part of that inverse
      };

      inline void apply_impulse( body &a, body &b, const vec3 &ra, const vec3 &rb, const vec3 &p ) {
        if( a.inverse_mass != 0 ) {
          a.velocity         = a.velocity - p * a.inverse_mass;
          a.angular_velocity = a.angular_velocity - a.inverse_inertia * cross( ra, p );
        }
        if( b.inverse_mass != 0 ) {
          b.velocity         = b.velocity + p * b.inverse_mass;
          b.angular_velocity = b.angular_velocity + b.inverse_inertia * cross( rb, p );
        }
      }

      inline vec3 velocity_at( const body &b, const vec3 &r ) {
        return b.velocity + cross( b.angular_velocity, r );
      }

      // Turns B by the angular impulse p, and A against it.
      inline void turn_pair( body &a, body &b, const vec3 &p ) {
        if( a.inverse_mass != 0 ) {
          a.angular_velocity = a.angular_velocity - a.inverse_inertia * p;
        }
        if( b.inverse_mass != 0 ) {
          b.angular_velocity = b.angular_velocity + b.inverse_inertia * p;
        }
      }

      // The joint's rows as the step begins, for substeps of h.
      inline joint_row prepare_joint( const world &w, const joint &j, fp64 h, fp64 share ) {
        const body &ba = w.bodies[j.a];
        const body &bb = w.bodies[j.b];
        joint_row   r;
        r.a            = j.a;
        r.b            = j.b;
        r.frame_a      = rotate( j.local_a, ba.rotation );
        r.frame_b      = rotate( j.local_b, bb.rotation );
        r.delta_centre = bb.position - ba.position;
        r.impulse      = j.impulse.force * -share;
        r.source       = &j;
        r.align_impulse =
          j.hinge ? vec3( j.impulse.align[0], j.impulse.align[1], 0 ) * -share : vec3( 0, 0, 0 );
        r.lower_impulse = j.limit ? std::fmax( -j.impulse.limit * share, 0.0 ) : 0;
        r.upper_impulse = j.limit ? std::fmax( j.impulse.limit * share, 0.0 ) : 0;
        r.spring        = make_soft( j.hertz, j.damping_ratio, h );
        r.most_friction = j.friction * h;
        r.drive         = vec3( 0, 0, 0 );
        r.h             = h;
        r.give          = motor_give( j, h );
        r.friction      = clamp_len( j.impulse.friction * -share, r.most_friction );

        r.tilt_impulse = j.tilt_limit ? std::fmax( j.impulse.tilt * share, 0.0 ) : 0;
        r.turns        = nullptr;
        return r;
      }

      inline turn_row turn_row_of( const body &a, const body &b, const vec3 &axis ) {
        turn_row r;
        r.axis       = axis;
        r.spin_a     = a.inverse_inertia * axis;
        r.spin_b     = b.inverse_inertia * axis;
        const fp64 k = dot( axis, r.spin_a ) + dot( axis, r.spin_b );
        r.mass       = k > 0 ? 1 / k : 0;
        return r;
      }

      inline void turn_by( body &a, body &b, const turn_row &r, fp64 impulse ) {
        if( a.inverse_mass != 0 ) {
          a.angular_velocity = a.angular_velocity - r.spin_a * impulse;
        }
        if( b.inverse_mass != 0 ) {
          b.angular_velocity = b.angular_velocity + r.spin_b * impulse;
        }
      }

      inline joint_turns joint_turns_of( const world &w, const joint &j ) {
        joint_turns r;
        const body &ba = w.bodies[j.a];
        const body &bb = w.bodies[j.b];
        if( j.hinge ) {
          const vec3 b = rotate( j.axis_b, bb.rotation );
          for( int i = 0; i < 2; ++i ) {
            const vec3 p = rotate( j.perp_a[i], ba.rotation );
            r.align[i]   = turn_row_of( ba, bb, cross( b, p ) );
            r.value[i]   = dot( p, b );
          }
          r.turn  = turn_row_of( ba, bb, rotate( j.axis_a, ba.rotation ) );
          r.angle = j.limit ? hinge_angle( w, j ) : 0;
          return r;
        }
        const ball_turn t = ball_turn_of( w, j );
        r.turn            = turn_row_of( ba, bb, t.twist_axis );
        r.angle           = t.twist;
        r.tilt            = turn_row_of( ba, bb, t.tilt_axis );
        r.tilted          = t.tilt;
        return r;
      }

      // How hard a joint's rows close their errors in a pass.
      struct row_softness {
        fp64 mass_scale, impulse_scale, rate, inv_h;
      };

      // Keeps an angle, which grows along the row, on one side of a bound: above it with sign 1,
      // below it with -1. `left` is how far it still is from there, and held the impulse so far.
      // Speculative while short of the bound.
      inline void solve_limit(
        body &a, body &b, const turn_row &r, fp64 sign, fp64 left, const row_softness &s, fp64 &held
      ) {
        fp64 bias = left * s.inv_h, scale = 1, carried = 0;
        if( left <= 0 ) {
          bias    = left * s.rate;
          scale   = s.mass_scale;
          carried = s.impulse_scale;
        }
        const fp64 speed = sign * dot( b.angular_velocity - a.angular_velocity, r.axis );
        const fp64 dl    = r.mass > 0 ? -( speed + bias ) * r.mass * scale - carried * held : 0;
        const fp64 total = std::fmax( held + dl, 0.0 );
        turn_by( a, b, r, sign * ( total - held ) );
        held = total;
      }

      // A hinge's alignment rows and the limits, soft as the joint (use_bias) or not.
      inline void solve_turns(
        world &w, joint_row &r, const softness &soft, fp64 inv_h, bool use_bias
      ) {
        const joint       &j  = *r.source;
        body              &ba = w.bodies[r.a];
        body              &bb = w.bodies[r.b];
        const joint_turns &t  = *r.turns;
        const row_softness s =
          use_bias ? row_softness{ soft.mass_scale, soft.impulse_scale, soft.bias_rate, inv_h } :
                     row_softness{ 1, 0, 0, inv_h };
        fp64 *carried[2] = { &r.align_impulse.x, &r.align_impulse.y };
        for( int i = 0; i < 2 && j.hinge; ++i ) {
          const turn_row &row  = t.align[i];
          const fp64      cdot = dot( bb.angular_velocity - ba.angular_velocity, row.axis );
          const fp64 dl = row.mass > 0 ? -( cdot + s.rate * t.value[i] ) * row.mass * s.mass_scale -
                                           s.impulse_scale * *carried[i] :
                                         0;
          *carried[i] += dl;
          turn_by( ba, bb, row, dl );
        }
        if( j.limit ) {
          solve_limit( ba, bb, t.turn, 1, t.angle - j.lower, s, r.lower_impulse );
          solve_limit( ba, bb, t.turn, -1, j.upper - t.angle, s, r.upper_impulse );
        }
        if( j.tilt_limit && !j.hinge ) {
          solve_limit( ba, bb, t.tilt, -1, j.most_tilt - t.tilted, s, r.tilt_impulse );
        }
      }

      // Adds to k what a unit force at the arm r from a body with this inverse inertia moves the
      // point by its turning: the columns are r x (inertia (e x r)) for each axis e.
      inline void add_arm( sym3 &k, const mat3 &inertia, const vec3 &r ) {
        const vec3 x( 0, r.z, -r.y ), y( -r.z, 0, r.x ), z( r.y, -r.x, 0 ); // r x each axis
        const vec3 ix = inertia * x, iy = inertia * y, iz = inertia * z;
        k.xx += dot( x, ix );
        k.xy += dot( x, iy );
        k.xz += dot( x, iz );
        k.yy += dot( y, iy );
        k.yz += dot( y, iz );
        k.zz += dot( z, iz );
      }

      // 0 for a singular one, as of two bodies that can't turn.
      inline sym3 inverse( const sym3 &k ) {
        const fp64 a = k.yy * k.zz - k.yz * k.yz, b = k.xz * k.yz - k.xy * k.zz;
        const fp64 c = k.xy * k.yz - k.xz * k.yy, det = k.xx * a + k.xy * b + k.xz * c;
        const fp64 d = det > 0 ? 1 / det : 0;
        return sym3{
          a * d,
          b * d,
          c * d,
          ( k.xx * k.zz - k.xz * k.xz ) * d,
          ( k.xy * k.xz - k.xx * k.yz ) * d,
          ( k.xx * k.yy - k.xy * k.xy ) * d
        };
      }

      inline sym3 add( const sym3 &a, const sym3 &b ) {
        return sym3{ a.xx + b.xx, a.xy + b.xy, a.xz + b.xz, a.yy + b.yy, a.yz + b.yz, a.zz + b.zz };
      }

      // What a motor adds to the inverse k of its effective mass.
      inline sym3 give_of( const sym3 &k, const motor_softness &g ) {
        return sym3{ k.xx * g.share + g.more, k.xy * g.share, k.xz * g.share,
                     k.yy * g.share + g.more, k.yz * g.share, k.zz * g.share + g.more };
      }

      inline vec3 mul( const sym3 &m, const vec3 &v ) {
        return vec3(
          m.xx * v.x + m.xy * v.y + m.xz * v.z, m.xy * v.x + m.yy * v.y + m.yz * v.z,
          m.xz * v.x + m.yz * v.y + m.zz * v.z
        );
      }

      // What the joint's rows read of the bodies' poses. A substep's relax pass and the next one's
      // warm start and biased pass see the same poses, so this runs once for them.
      inline void update_joint( const world &w, const step_motion &st, joint_row &r ) {
        const body &ba = w.bodies[r.a];
        const body &bb = w.bodies[r.b];
        const fp64  m  = ba.inverse_mass + bb.inverse_mass;
        r.arm_a        = rotate( r.frame_a, st.turned[r.a] );
        r.arm_b        = rotate( r.frame_b, st.turned[r.b] );
        r.gap          = ( st.moved[r.b] - st.moved[r.a] ) + ( r.arm_b - r.arm_a ) + r.delta_centre;
        sym3 k         = { m, 0, 0, m, 0, m };
        add_arm( k, ba.inverse_inertia, r.arm_a );
        add_arm( k, bb.inverse_inertia, r.arm_b );
        r.mass = inverse( k );
        if( r.turns != nullptr ) {
          *r.turns = joint_turns_of( w, *r.source );
        }
        if( is_motor( *r.source ) ) {
          r.drive = motor_spin( w, *r.source, r.h );
        }
        if( r.most_friction > 0 && !r.source->hinge ) {
          const mat3 &x = ba.inverse_inertia, &y = bb.inverse_inertia;
          const sym3 free = { x( 0, 0 ) + y( 0, 0 ), x( 0, 1 ) + y( 0, 1 ), x( 0, 2 ) + y( 0, 2 ),
                              x( 1, 1 ) + y( 1, 1 ), x( 1, 2 ) + y( 1, 2 ), x( 2, 2 ) + y( 2, 2 ) };
          if( r.give.share > 0 ) {
            r.turn_give = give_of( free, r.give );
            r.turn_mass = inverse( add( free, r.turn_give ) );
          } else {
            r.turn_mass = inverse( free );
          }
        }
      }

      inline void warm_start_joint( world &w, const joint_row &r ) {
        body &ba = w.bodies[r.a];
        body &bb = w.bodies[r.b];
        apply_impulse( ba, bb, r.arm_a, r.arm_b, r.impulse );
        if( r.most_friction > 0 ) {
          turn_pair( ba, bb, r.friction );
        }
        if( r.turns == nullptr ) {
          return;
        }
        const joint_turns &t = *r.turns;
        if( r.source->hinge ) {
          turn_by( ba, bb, t.align[0], r.align_impulse.x );
          turn_by( ba, bb, t.align[1], r.align_impulse.y );
        }
        if( r.source->limit ) {
          turn_by( ba, bb, t.turn, r.lower_impulse - r.upper_impulse );
        }
        if( r.source->tilt_limit && !r.source->hinge ) {
          turn_by( ba, bb, t.tilt, -r.tilt_impulse );
        }
      }

      // What stops the bodies from turning against each other, a hinge's about its axis, up to what
      // the friction may give in a substep. A motor brings them to its speed instead.
      inline void solve_joint_friction( world &w, joint_row &r ) {
        if( !( r.most_friction > 0 ) ) {
          return;
        }
        body      &ba  = w.bodies[r.a];
        body      &bb  = w.bodies[r.b];
        const vec3 off = bb.angular_velocity - ba.angular_velocity - r.drive;
        vec3       wanted;
        if( r.source->hinge ) {
          const vec3 &n = r.turns->turn.axis;
          const fp64  m = r.turns->turn.mass, had = dot( r.friction, n );
          const fp64  give = r.give.share + r.give.more * m; // of the inverse mass
          wanted           = n * ( had - ( dot( off, n ) * m + give * had ) / ( 1 + give ) );
        } else {
          const vec3 more = r.give.share > 0 ? off + mul( r.turn_give, r.friction ) : off;
          wanted          = r.friction - mul( r.turn_mass, more );
        }
        const vec3 held = clamp_len( wanted, r.most_friction );
        turn_pair( ba, bb, held - r.friction );
        r.friction = held;
      }

      // The anchors' row. A spring is soft at its own frequency and solved in the biased pass only:
      // the relax pass must not remove its stretch, and solving it there too would damp it twice
      // over.
      inline void solve_joint(
        world &w, joint_row &r, const softness &joint_soft, bool use_bias_in
      ) {
        const bool      is_spring = r.source->hertz > 0;
        const softness &soft      = is_spring ? r.spring : joint_soft;
        const bool      use_bias  = use_bias_in || is_spring;
        if( is_spring && !use_bias_in ) {
          return;
        }
        body &ba = w.bodies[r.a];
        body &bb = w.bodies[r.b];
        vec3  bias( 0, 0, 0 );
        fp64  mass_scale = 1, impulse_scale = 0;
        if( use_bias ) {
          bias          = r.gap * soft.bias_rate;
          mass_scale    = soft.mass_scale;
          impulse_scale = soft.impulse_scale;
        }
        const vec3 cdot    = velocity_at( bb, r.arm_b ) - velocity_at( ba, r.arm_a );
        const vec3 b       = mul( r.mass, cdot + bias );
        const vec3 impulse = -b * mass_scale - r.impulse * impulse_scale;
        r.impulse          = r.impulse + impulse;
        apply_impulse( ba, bb, r.arm_a, r.arm_b, impulse );
      }

      // ---- All of them ----

      struct soft_joints {
        joint_row    *rows; // only of joints with a body to move, round by round
        uint32        count;
        const uint32 *from; // each round's first row, and the count
        uint32        rounds;
      };

      // Each joint's round, and how many there are. list_touched has been called.
      inline uint32 find_rounds(
        const world &w, const uint32 *slots, uint32 count, uint32 *round, mem::arena_ref scratch
      ) {
        const usize mark = scratch.pos();
        uint32     *next = scratch.push_array<uint32>( w.body_count ); // that a body is free in
        uint32      most = 0;
        for( uint32 i = 0; i < count; ++i ) {
          next[w.joints[slots[i]].a] = next[w.joints[slots[i]].b] = 0;
        }
        for( uint32 i = 0; i < count; ++i ) {
          const joint &j       = w.joints[slots[i]];
          const bool   moves_a = w.bodies[j.a].inverse_mass != 0;
          const bool   moves_b = w.bodies[j.b].inverse_mass != 0;
          const uint32 a = moves_a ? next[j.a] : 0, b = moves_b ? next[j.b] : 0;
          round[i] = a > b ? a : b;
          if( moves_a ) {
            next[j.a] = round[i] + 1;
          }
          if( moves_b ) {
            next[j.b] = round[i] + 1;
          }
          most = round[i] + 1 > most ? round[i] + 1 : most;
        }
        scratch.pop( scratch.pos() - mark );
        return most;
      }

      // In rounds, or all in one for a thread that takes them in order.
      inline soft_joints make_soft_joints(
        const world &w, const step_motion &st, fp64 h, fp64 share, bool in_rounds,
        mem::arena_ref scratch
      ) {
        soft_joints out;
        out.rows      = scratch.push_array<joint_row>( w.joint_count );
        uint32 *slots = scratch.push_array<uint32>( w.joint_count );
        out.count     = 0;
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( j.used && ( w.bodies[j.a].inverse_mass != 0 || w.bodies[j.b].inverse_mass != 0 ) ) {
            slots[out.count++] = i;
          }
        }
        const uint32 *order = nullptr;
        if( in_rounds && out.count > 0 ) {
          uint32 *round = scratch.push_array<uint32>( out.count );
          out.rounds    = find_rounds( w, slots, out.count, round, scratch );
          const algo::key_groups all =
            algo::group_by_key( { round, out.count }, out.rounds, scratch );
          order    = all.index.data;
          out.from = all.first.data;
        } else {
          uint32 *from = scratch.push_array<uint32>( 2 );
          from[0]      = 0;
          from[1]      = out.count;
          out.from     = from;
          out.rounds   = 1;
        }
        for( uint32 i = 0; i < out.count; ++i ) {
          const joint &j = w.joints[slots[order != nullptr ? order[i] : i]];
          joint_row   &r = out.rows[i];
          r              = prepare_joint( w, j, h, share );
          if( holds_turns( j ) ) {
            r.turns = scratch.push_array<joint_turns>( 1 );
          }
          update_joint( w, st, r );
        }
        return out;
      }

      // A substep's first pass over a joint, with the soft bias.
      inline void push_joint( world &w, joint_row &r, const softness &soft, fp64 inv_h ) {
        solve_joint_friction( w, r );
        solve_joint( w, r, soft, true );
        if( r.turns != nullptr ) {
          solve_turns( w, r, soft, inv_h, true );
        }
      }

      // Its second, at the poses now and without the bias.
      inline void relax_joint(
        world &w, const step_motion &st, joint_row &r, const softness &soft, fp64 inv_h
      ) {
        update_joint( w, st, r );
        solve_joint_friction( w, r );
        solve_joint( w, r, soft, false );
        if( r.turns != nullptr ) {
          solve_turns( w, r, soft, inv_h, false );
        }
      }

      // The impulses back to the world's joints, times the substeps n.
      inline void store_joints( world &w, const soft_joints &joints, fp64 n ) {
        for( uint32 i = 0; i < joints.count; ++i ) {
          const joint_row &r  = joints.rows[i];
          joint_impulse   &to = w.joints[r.source - w.joints].impulse;
          to.force            = r.impulse * -n;
          to.align[0]         = r.align_impulse.x * -n;
          to.align[1]         = r.align_impulse.y * -n;
          to.limit            = ( r.upper_impulse - r.lower_impulse ) * n;
          to.tilt             = r.tilt_impulse * n;
          to.friction         = r.friction * -n;
        }
      }

    } // namespace helpers
  } // namespace physics
} // namespace styx
