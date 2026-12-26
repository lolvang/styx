#pragma once

#include "world_helpers.inl"

// How bodies move by themselves over a time h. Static and sleeping bodies, and free slots, have no
// mass and stay as they are.

namespace styx {
  namespace physics {
    namespace helpers {
      // The inverse inertias in the world, from the rotations now.
      inline void update_inertia( world &w ) {
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          body        &b = w.bodies[i];
          if( b.inverse_mass == 0 ) {
            continue;
          }
          b.inverse_inertia = world_inverse_inertia( b );
        }
      }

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

      // The rotation from r0 to r as a vector, the shorter way: its axis times its angle.
      inline vec3 rotation_delta( const quat &r, const quat &r0 ) {
        const quat d    = r * conj( r0 );
        const fp64 sign = d.w < 0 ? -1 : 1;
        const vec3 v    = vec3( d.x, d.y, d.z ) * sign;
        const fp64 q    = dot( v, v );
        if( q < 0.02 * 0.02 ) {
          // 2 asin( |v| ) / |v| by its series, to 1e-15: a step turns a body by little
          return v *
                 ( 2 + q * ( 1.0 / 3 + q * ( 3.0 / 20 + q * ( 5.0 / 56 + q * ( 35.0 / 576 ) ) ) ) );
        }
        const fp64 sn = std::sqrt( q );
        return v * ( 2 * std::atan2( sn, d.w * sign ) / sn );
      }

      // q turned by the angular velocity w over h: the rotation by the angle |w| h about w.
      inline quat rotation_step( const quat &q, const vec3 &w, fp64 h ) {
        const fp64 a2 = dot( w, w ) * h * h;
        if( a2 < 0.04 * 0.04 ) {
          // sine and cosine of the half angle by their series, to 1e-15
          const fp64 x = 0.25 * a2;
          const fp64 sine =
            0.5 * h * ( 1 - x * ( 1.0 / 6 - x * ( 1.0 / 120 - x * ( 1.0 / 5040 ) ) ) );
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

      // Velocities by gravity over h, and the gyroscopic step.
      inline void integrate_velocities( world &w, fp64 h ) {
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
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

      inline void integrate_poses( world &w, fp64 h ) {
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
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
