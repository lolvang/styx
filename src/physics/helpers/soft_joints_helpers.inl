#pragma once

#include "../joints.h"
#include "soft_spring_helpers.inl"

// The soft step's joints, solved one at a time in the order of their slots: Box3D's spherical and
// revolute joints, the anchors held by three rows solved together, a hinge's axes by two more, and
// its limits by one each. Friction goes first, so that what holds the joint gets the last word.

namespace styx {
  namespace physics {
    namespace helpers {
      // A hinge's current angular rows: the two alignment rows' axes (b x p, for B's spin less A's)
      // and values (p . b), and the limit's axis; per axis the spins a unit impulse gives, and
      // mass.
      struct hinge_rows {
        vec3 axis[2];
        fp64 value[2];
        vec3 normal;
        fp64 angle; // 0 without a limit
        vec3 spin_a[3], spin_b[3];
        fp64 mass[3];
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
        // effective mass, and a hinge's rows
        vec3        arm_a, arm_b, gap;
        sym3        mass;
        hinge_rows *rows;
        // a hinge's rows: its joint, the alignment impulses (x, y) and the limits'
        const joint *source;
        vec3         hinge_impulse;
        fp64         lower_impulse, upper_impulse;
        softness     spring; // a soft joint's, at its own frequency
        // the friction's impulse, the most it may be, and the inverse of its effective mass now
        vec3 friction;
        fp64 most_friction;
        sym3 turn_mass;
      };

      // v, shortened to a length of most.
      inline vec3 held_within( const vec3 &v, fp64 most ) {
        const fp64 l2 = dot( v, v );
        return l2 > most * most ? v * ( most / std::sqrt( l2 ) ) : v;
      }

      inline void apply_impulse( body &a, body &b, const vec3 &ra, const vec3 &rb, const vec3 &p ) {
        a.velocity         = a.velocity - p * a.inverse_mass;
        a.angular_velocity = a.angular_velocity - a.inverse_inertia * cross( ra, p );
        b.velocity         = b.velocity + p * b.inverse_mass;
        b.angular_velocity = b.angular_velocity + b.inverse_inertia * cross( rb, p );
      }

      inline vec3 velocity_at( const body &b, const vec3 &r ) {
        return b.velocity + cross( b.angular_velocity, r );
      }

      // Turns B by the angular impulse p, and A against it.
      inline void turn_pair( body &a, body &b, const vec3 &p ) {
        a.angular_velocity = a.angular_velocity - a.inverse_inertia * p;
        b.angular_velocity = b.angular_velocity + b.inverse_inertia * p;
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
        r.hinge_impulse =
          j.hinge ? vec3( j.impulse.align[0], j.impulse.align[1], 0 ) * -share : vec3( 0, 0, 0 );
        r.lower_impulse = j.limit ? std::fmax( -j.impulse.limit * share, 0.0 ) : 0;
        r.upper_impulse = j.limit ? std::fmax( j.impulse.limit * share, 0.0 ) : 0;
        r.spring        = make_soft( j.hertz, j.damping_ratio, h );
        r.most_friction = j.friction * h;
        r.friction      = held_within( j.impulse.friction * -share, r.most_friction );

        r.rows = nullptr;
        return r;
      }

      inline hinge_rows hinge_rows_of( const world &w, const joint &j ) {
        hinge_rows  r;
        const body &ba = w.bodies[j.a];
        const body &bb = w.bodies[j.b];
        const vec3  b  = rotate( j.axis_b, bb.rotation );
        for( int i = 0; i < 2; ++i ) {
          const vec3 p = rotate( j.perp_a[i], ba.rotation );
          r.axis[i]    = cross( b, p );
          r.value[i]   = dot( p, b );
        }
        r.normal = rotate( j.axis_a, ba.rotation );
        r.angle  = j.limit ? hinge_angle( w, j ) : 0;
        for( int i = 0; i < 3; ++i ) {
          const vec3 &ax = i < 2 ? r.axis[i] : r.normal;
          r.spin_a[i]    = ba.inverse_inertia * ax;
          r.spin_b[i]    = bb.inverse_inertia * ax;
          const fp64 k   = dot( ax, r.spin_a[i] ) + dot( ax, r.spin_b[i] );
          r.mass[i]      = k > 0 ? 1 / k : 0;
        }
        return r;
      }

      // A hinge's alignment rows and limits, soft as the joint (use_bias) or not, the limits
      // speculative while short of their bound.
      inline void solve_hinge(
        world &w, joint_row &r, const softness &soft, fp64 inv_h, bool use_bias
      ) {
        const joint      &j          = *r.source;
        body             &ba         = w.bodies[r.a];
        body             &bb         = w.bodies[r.b];
        const hinge_rows &h          = *r.rows;
        fp64              mass_scale = 1, impulse_scale = 0, rate = 0;
        if( use_bias ) {
          mass_scale    = soft.mass_scale;
          impulse_scale = soft.impulse_scale;
          rate          = soft.bias_rate;
        }
        fp64 *carried[2] = { &r.hinge_impulse.x, &r.hinge_impulse.y };
        for( int i = 0; i < 2; ++i ) {
          const vec3 &ax   = h.axis[i];
          const fp64  cdot = dot( bb.angular_velocity - ba.angular_velocity, ax );
          const fp64  dl = h.mass[i] > 0 ? -( cdot + rate * h.value[i] ) * h.mass[i] * mass_scale -
                                             impulse_scale * *carried[i] :
                                           0;
          *carried[i] += dl;
          ba.angular_velocity = ba.angular_velocity - h.spin_a[i] * dl;
          bb.angular_velocity = bb.angular_velocity + h.spin_b[i] * dl;
        }
        if( !j.limit ) {
          return;
        }
        for( int side = 0; side < 2; ++side ) {
          const fp64 sign = side == 0 ? 1 : -1;
          const fp64 c    = side == 0 ? h.angle - j.lower : j.upper - h.angle;
          fp64      &held = side == 0 ? r.lower_impulse : r.upper_impulse;
          fp64       bias = 0, ms = 1, is = 0;
          if( c > 0 ) {
            bias = c * inv_h;
          } else if( use_bias ) {
            bias = rate * c;
            ms   = mass_scale;
            is   = impulse_scale;
          }
          const fp64 cdot     = sign * dot( bb.angular_velocity - ba.angular_velocity, h.normal );
          const fp64 dl       = h.mass[2] > 0 ? -( cdot + bias ) * h.mass[2] * ms - is * held : 0;
          const fp64 total    = std::fmax( held + dl, 0.0 );
          const fp64 turn     = sign * ( total - held );
          ba.angular_velocity = ba.angular_velocity - h.spin_a[2] * turn;
          bb.angular_velocity = bb.angular_velocity + h.spin_b[2] * turn;
          held                = total;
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
        if( r.rows != nullptr ) {
          *r.rows = hinge_rows_of( w, *r.source );
        } else if( r.most_friction > 0 ) {
          const mat3 &x = ba.inverse_inertia, &y = bb.inverse_inertia;
          r.turn_mass = inverse(
            sym3{
              x( 0, 0 ) + y( 0, 0 ), x( 0, 1 ) + y( 0, 1 ), x( 0, 2 ) + y( 0, 2 ),
              x( 1, 1 ) + y( 1, 1 ), x( 1, 2 ) + y( 1, 2 ), x( 2, 2 ) + y( 2, 2 )
            }
          );
        }
      }

      inline void warm_start_joint( world &w, const joint_row &r ) {
        body &ba = w.bodies[r.a];
        body &bb = w.bodies[r.b];
        apply_impulse( ba, bb, r.arm_a, r.arm_b, r.impulse );
        if( r.most_friction > 0 ) {
          turn_pair( ba, bb, r.friction );
        }
        if( r.rows != nullptr ) {
          const hinge_rows &h = *r.rows;
          const fp64        l[3] =
            { r.hinge_impulse.x, r.hinge_impulse.y, r.lower_impulse - r.upper_impulse };
          for( int i = 0; i < 3; ++i ) {
            ba.angular_velocity = ba.angular_velocity - h.spin_a[i] * l[i];
            bb.angular_velocity = bb.angular_velocity + h.spin_b[i] * l[i];
          }
        }
      }

      // What stops the bodies from turning against each other, a hinge's about its axis, up to what
      // the friction may give in a substep.
      inline void solve_joint_friction( world &w, joint_row &r ) {
        if( !( r.most_friction > 0 ) ) {
          return;
        }
        body      &ba   = w.bodies[r.a];
        body      &bb   = w.bodies[r.b];
        const vec3 spin = bb.angular_velocity - ba.angular_velocity;
        vec3       wanted;
        if( r.rows != nullptr ) {
          const vec3 &n = r.rows->normal;
          wanted        = n * ( dot( r.friction, n ) - r.rows->mass[2] * dot( spin, n ) );
        } else {
          wanted = r.friction - mul( r.turn_mass, spin );
        }
        const vec3 held = held_within( wanted, r.most_friction );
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
        joint_row *rows; // only of joints with a body to move
        uint32     count;
      };

      inline soft_joints make_soft_joints(
        const world &w, const step_motion &st, fp64 h, fp64 share, mem::arena_ref scratch
      ) {
        soft_joints out;
        out.rows  = scratch.push_array<joint_row>( w.joint_count );
        out.count = 0;
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( !j.used || ( w.bodies[j.a].inverse_mass == 0 && w.bodies[j.b].inverse_mass == 0 ) ) {
            continue;
          }
          joint_row &r = out.rows[out.count++];
          r            = prepare_joint( w, j, h, share );
          if( j.hinge ) {
            r.rows = scratch.push_array<hinge_rows>( 1 );
          }
          update_joint( w, st, r );
        }
        return out;
      }

      inline void warm_start( world &w, const soft_joints &joints ) {
        for( uint32 i = 0; i < joints.count; ++i ) {
          warm_start_joint( w, joints.rows[i] );
        }
      }

      // The substep's first pass, with the soft bias.
      inline void push_joints( world &w, soft_joints &joints, const softness &soft, fp64 inv_h ) {
        for( uint32 i = 0; i < joints.count; ++i ) {
          joint_row &r = joints.rows[i];
          solve_joint_friction( w, r );
          solve_joint( w, r, soft, true );
          if( r.rows != nullptr ) {
            solve_hinge( w, r, soft, inv_h, true );
          }
        }
      }

      // Its second, at the poses now and without the bias.
      inline void relax_joints(
        world &w, const step_motion &st, soft_joints &joints, const softness &soft, fp64 inv_h
      ) {
        for( uint32 i = 0; i < joints.count; ++i ) {
          joint_row &r = joints.rows[i];
          update_joint( w, st, r );
          solve_joint_friction( w, r );
          solve_joint( w, r, soft, false );
          if( r.rows != nullptr ) {
            solve_hinge( w, r, soft, inv_h, false );
          }
        }
      }

      // The impulses back to the world's joints, times the substeps n.
      inline void store_joints( world &w, const soft_joints &joints, fp64 n ) {
        for( uint32 i = 0; i < joints.count; ++i ) {
          const joint_row &r  = joints.rows[i];
          joint_impulse   &to = w.joints[r.source - w.joints].impulse;
          to.force            = r.impulse * -n;
          to.align[0]         = r.hinge_impulse.x * -n;
          to.align[1]         = r.hinge_impulse.y * -n;
          to.limit            = ( r.upper_impulse - r.lower_impulse ) * n;
          to.friction         = r.friction * -n;
        }
      }

    } // namespace helpers
  } // namespace physics
} // namespace styx
