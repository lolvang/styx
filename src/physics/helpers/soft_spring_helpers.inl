#pragma once

#include "world_helpers.inl"

// What the soft step's contacts and joints share: the springs, and how far the bodies have moved.

namespace styx {
  namespace physics {
    namespace helpers {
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
        const fp64 omega = 2 * 3.14159265358979323846 * hertz;
        const fp64 a1    = 2 * zeta + h * omega;
        const fp64 a2    = h * omega * a1;
        const fp64 a3    = 1 / ( 1 + a2 );
        return softness{ omega / a1, a2 * a3, a3 };
      }

      // Per body its pose as the step began, and how far it has moved and turned since, brought up
      // to date once per substep. The motion has one place more than there are bodies: the empty
      // lanes', which never move.
      struct step_motion {
        vec3 *start_position;
        quat *start_rotation;
        vec3 *moved;
        quat *turned;
      };

      inline step_motion start_motion( const world &w, mem::arena_ref scratch ) {
        const uint32 count = w.body_count;
        step_motion  m;
        m.start_position = scratch.push_array<vec3>( count );
        m.start_rotation = scratch.push_array<quat>( count );
        m.moved          = scratch.push_array<vec3>( count + 1 );
        m.turned         = scratch.push_array<quat>( count + 1 );
        for( uint32 i = 0; i < count; ++i ) {
          m.start_position[i] = w.bodies[i].position;
          m.start_rotation[i] = w.bodies[i].rotation;
        }
        for( uint32 i = 0; i <= count; ++i ) {
          m.moved[i]  = vec3( 0, 0, 0 );
          m.turned[i] = quat::identity();
        }
        return m;
      }

      inline void update_motion( const world &w, step_motion &m ) {
        for( uint32 i = 0; i < w.body_count; ++i ) {
          const body &b = w.bodies[i];
          if( b.inverse_mass > 0 ) {
            m.moved[i]  = b.position - m.start_position[i];
            m.turned[i] = b.rotation * conj( m.start_rotation[i] );
          }
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
