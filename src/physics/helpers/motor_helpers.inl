#pragma once

#include "../joints.h"
#include "motion_helpers.inl"

// The speed that a motor wants. Both solvers then hold it as they hold a joint's friction still.

namespace styx {
  namespace physics {
    namespace helpers {
      // How a motor with a target_time still has to turn B against A, a world vector: its axis
      // times the angle.
      inline vec3 left_to_target( const world &w, const joint &j ) {
        const quat qa = w.bodies[j.a].rotation;
        if( !j.hinge ) {
          return rotation_delta( qa * j.target_pose, w.bodies[j.b].rotation );
        }
        const fp64 pi   = 3.14159265358979323846;
        fp64       left = j.target_angle - hinge_angle( w, j );
        // the shorter way, but not through what the limits leave out
        if( !j.limit && std::fabs( left ) > pi ) {
          left -= left > 0 ? 2 * pi : -2 * pi;
        }
        return rotate( j.axis_a, qa ) * left;
      }

      // B's spin less A's that the motor is to have after a step of h, a world vector.
      inline vec3 motor_spin( const world &w, const joint &j, fp64 h ) {
        if( !( j.target_time > 0 ) ) {
          return rotate( j.axis_a, w.bodies[j.a].rotation ) * j.motor_speed;
        }
        // as at the step's end, so that a time shorter than the step doesn't throw it past
        const vec3 spin = left_to_target( w, j ) * ( 1 / ( j.target_time + h ) );
        const fp64 l2 = dot( spin, spin ), most = std::fabs( j.motor_speed );
        return most > 0 && l2 > most * most ? spin * ( most / std::sqrt( l2 ) ) : spin;
      }

      // How much a motor with a target gives way in a substep of the soft step, rad/s per N m s:
      // `more`, and a share of the inverse of its two bodies' effective mass.
      struct motor_softness {
        fp64 share, more;
      };

      // The motor is a spring with a damper, k = friction / motor_sag and d = k target_time, which
      // can't add energy: with its whole torque on it, it is motor_sag off. One that holds its
      // speed at all costs does add some: where it carries more than its two bodies, its torque
      // takes some substeps to grow, and chains of limbs trembled for good.
      //
      // The same goes for a spring too stiff for the substep, however strong the motor: so the
      // share, which is what a stiffness of 1 / h^2 per effective mass leaves.
      constexpr fp64        motor_sag = 0.01; // radians
      inline motor_softness motor_give( const joint &j, fp64 h ) {
        if( !is_motor( j ) || !( j.target_time > 0 ) ) {
          return motor_softness{ 0, 0 };
        }
        const fp64 time = j.target_time + h;
        return motor_softness{ h / time, motor_sag / ( h * j.friction * time ) };
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
