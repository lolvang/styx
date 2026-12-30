#pragma once

#include "world_helpers.inl"

// What the soft step's contacts and joints share: the springs, and how far the bodies have moved.

namespace styx {
  namespace physics {
    namespace helpers {
      using styx::helpers::pi;

      // A spring as Box2D makes it from a frequency and a damping ratio, for a substep of h.
      struct softness {
        fp64 bias_rate;
        fp64 mass_scale;
        fp64 impulse_scale;
      };

      inline softness make_soft( fp64 hertz, fp64 zeta, fp64 h ) {
        if( hertz == 0 ) {
          return softness{ 0, 1, 0 };
        }
        const fp64 omega = 2 * pi * hertz;
        const fp64 a1    = 2 * zeta + h * omega;
        const fp64 a2    = h * omega * a1;
        const fp64 a3    = 1 / ( 1 + a2 );
        return softness{ omega / a1, a2 * a3, a3 };
      }

      // The part of a body's turn since `start` that moves its surface: all but a round body's spin
      // about its own axle, and nothing of a ball's. A contact point goes with this, as on a body
      // that rolls the lowest point stays the lowest: turned with a wheel, it would be up its side
      // by the step's end, and the wheel in the ground.
      inline quat surface_turn( const body &b, const quat &start, const quat &turned ) {
        if( b.combined != nullptr ) {
          return turned;
        }
        if( b.core.type == geometric::shape_point ) {
          return quat::identity();
        }
        if( !is_round( b.core.type ) ) {
          return turned;
        }
        const vec3 axle  = rotate( vec3( 0, 1, 0 ), start );
        const fp64 along = dot( vec3( turned.x, turned.y, turned.z ), axle );
        const fp64 l     = std::sqrt( along * along + turned.w * turned.w );
        // turned over by half a turn: the spin is anyone's guess
        return l > 1e-9 ? turned * conj( quat( axle * ( along / l ), turned.w / l ) ) : turned;
      }

      // Per body its pose as the step began, and how far it has moved and turned since, brought up
      // to date once per substep. The motion has one place more than there are bodies: the empty
      // lanes', which never move.
      struct step_motion {
        vec3 *start_position;
        quat *start_rotation;
        vec3 *moved;
        quat *turned;
        quat *surface; // surface_turn, for the contacts
      };

      // Room for it; begin_motion fills in the bodies'.
      inline step_motion make_motion( const world &w, mem::arena_ref scratch ) {
        const uint32 count = w.body_count;
        step_motion  m;
        m.start_position = scratch.push_array<vec3>( count );
        m.start_rotation = scratch.push_array<quat>( count );
        m.moved          = scratch.push_array<vec3>( count + 1 );
        m.turned         = scratch.push_array<quat>( count + 1 );
        m.surface        = scratch.push_array<quat>( count + 1 );
        m.moved[count]   = vec3( 0, 0, 0 );
        m.turned[count]  = quat::identity();
        m.surface[count] = quat::identity();
        return m;
      }

      // Both for the active slots from `from` up to `to`.
      inline void begin_motion( const world &w, const step_motion &m, uint32 from, uint32 to ) {
        for( uint32 nth = from; nth < to; ++nth ) {
          const uint32 i      = w.active.slots[nth];
          m.start_position[i] = w.bodies[i].position;
          m.start_rotation[i] = w.bodies[i].rotation;
          m.moved[i]          = vec3( 0, 0, 0 );
          m.turned[i]         = quat::identity();
          m.surface[i]        = quat::identity();
        }
      }

      inline void update_motion( const world &w, const step_motion &m, uint32 from, uint32 to ) {
        for( uint32 nth = from; nth < to; ++nth ) {
          const uint32 i = w.active.slots[nth];
          const body  &b = w.bodies[i];
          if( b.inverse_mass > 0 ) {
            m.moved[i]   = b.position - m.start_position[i];
            m.turned[i]  = b.rotation * conj( m.start_rotation[i] );
            m.surface[i] = surface_turn( b, m.start_rotation[i], m.turned[i] );
          }
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
