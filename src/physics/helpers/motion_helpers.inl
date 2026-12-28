#pragma once

#include "world_helpers.inl"

// How bodies move by themselves over a time h. Static and sleeping bodies, and free slots, have no
// mass and stay as they are. Each function takes the active slots from `from` up to `to`, a part of
// them that one thread does.

namespace styx {
  namespace physics {
    namespace helpers {
      // The inverse inertias in the world, from the rotations now.
      inline void update_inertia( world &w, uint32 from, uint32 to ) {
        for( uint32 nth = from; nth < to; ++nth ) {
          const uint32 i = w.active.slots[nth];
          body        &b = w.bodies[i];
          if( b.inverse_mass == 0 ) {
            continue;
          }
          b.inverse_inertia = world_inverse_inertia( b );
        }
      }

      inline void update_inertia( world &w ) { update_inertia( w, 0, w.active.count ); }

      // Box3D's implicit gyroscopic step: one Newton iteration on I ( w2 - w1 ) + h w2 x I w2 = 0
      // in the body's frame.
      inline vec3 gyroscopic_step( const body &b, fp64 h ) {
        const quat  back = conj( b.rotation );
        const vec3  w1   = rotate( b.angular_velocity, back );
        const mat3 &in   = b.inertia_local;
        const vec3  iw   = in * w1;
        const vec3  f    = h * cross( w1, iw );
        // J = I + h ( [w1]x I - [I w1]x )
        const mat3 wx( vec3( 0, -w1.z, w1.y ), vec3( w1.z, 0, -w1.x ), vec3( -w1.y, w1.x, 0 ) );
        const mat3 iwx( vec3( 0, -iw.z, iw.y ), vec3( iw.z, 0, -iw.x ), vec3( -iw.y, iw.x, 0 ) );
        const mat3 j  = in + h * ( wx * in - iwx );
        const vec3 w2 = w1 - inverse( j ) * f;
        return rotate( w2, b.rotation );
      }

      // Velocities by gravity over h, and the gyroscopic step.
      inline void integrate_velocities( world &w, fp64 h, uint32 from, uint32 to ) {
        for( uint32 nth = from; nth < to; ++nth ) {
          const uint32 i = w.active.slots[nth];
          body        &b = w.bodies[i];
          if( b.inverse_mass == 0 ) {
            continue;
          }
          b.velocity = b.velocity + w.gravity * h;
          if( b.gyroscopic ) {
            b.angular_velocity = gyroscopic_step( b, h );
          }
        }
      }

      // The rotation q turned by the angular velocity w over h, renormalised.
      inline quat turned( const quat &q, const vec3 &w, fp64 h ) {
        return norm( q + quat( w * ( 0.5 * h ), 0 ) * q );
      }

      inline void integrate_poses( world &w, fp64 h, uint32 from, uint32 to ) {
        for( uint32 nth = from; nth < to; ++nth ) {
          const uint32 i = w.active.slots[nth];
          body        &b = w.bodies[i];
          if( b.inverse_mass == 0 ) {
            continue;
          }
          b.position = b.position + b.velocity * h;
          b.rotation = turned( b.rotation, b.angular_velocity, h );
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
