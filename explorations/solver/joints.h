#pragma once
#include "world.h"
// Making the world's joints: ball joints, springs and hinges, which both solvers solve.

namespace solver {
  inline vec3 any_perpendicular( const vec3 &n ) {
    const vec3 t = std::fabs( n.x ) < 0.6 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 );
    const vec3 u = cross( n, t );
    return u / len( u );
  }

  // Joins a and b at the world point p.
  inline void add_joint( world &w, uint32 a, uint32 b, const vec3 &p ) {
    joint_set &s = w.joints;
    joint      j;
    j.a       = a;
    j.b       = b;
    j.local_a = rotate( p - w.bodies[a].position, conj( w.bodies[a].rotation ) );
    j.local_b = rotate( p - w.bodies[b].position, conj( w.bodies[b].rotation ) );
    j.impulse = vec3( 0, 0, 0 );
    j.hinge   = false;
    j.limit   = false;
    j.lower = j.upper = 0;
    j.hinge_impulse   = vec3( 0, 0, 0 );
    j.lower_impulse = j.upper_impulse = 0;
    j.hertz = j.damping_ratio = 0;
    s.items[s.count++]        = j;
    // neighbours overlap at the joint, so they never collide with each other
    s.joined[usize( a ) * s.bodies + b] = 1;
    s.joined[usize( b ) * s.bodies + a] = 1;
  }

  // Joins a and b at the world point p by a spring of `hertz` and damping ratio `zeta` (a soft
  // ball joint of rest length 0).
  inline void add_spring( world &w, uint32 a, uint32 b, const vec3 &p, fp64 hertz, fp64 zeta ) {
    add_joint( w, a, b, p );
    joint &j        = w.joints.items[w.joints.count - 1];
    j.hertz         = hertz;
    j.damping_ratio = zeta;
  }

  // Hinges a and b at the world point p about the world axis, its angle 0 as they are now; with
  // `limit` the angle is held within lower and upper (radians).
  inline void add_hinge(
    world &w, uint32 a, uint32 b, const vec3 &p, const vec3 &axis, bool limit, fp64 lower,
    fp64 upper
  ) {
    add_joint( w, a, b, p );
    joint     &j  = w.joints.items[w.joints.count - 1];
    const quat qa = conj( w.bodies[a].rotation ), qb = conj( w.bodies[b].rotation );
    const vec3 n  = norm( axis );
    const vec3 p1 = any_perpendicular( n );
    const vec3 p2 = cross( n, p1 );
    j.hinge       = true;
    j.axis_a      = rotate( n, qa );
    j.axis_b      = rotate( n, qb );
    j.perp_a[0]   = rotate( p1, qa );
    j.perp_a[1]   = rotate( p2, qa );
    j.ref_a       = rotate( p1, qa );
    j.ref_b       = rotate( p1, qb );
    j.limit       = limit;
    j.lower       = lower;
    j.upper       = upper;
  }

  // The hinge's angle about its axis now, radians.
  inline fp64 hinge_angle( const world &w, const joint &j ) {
    const quat qa = w.bodies[j.a].rotation, qb = w.bodies[j.b].rotation;
    const vec3 n  = rotate( j.axis_a, qa );
    const vec3 ra = rotate( j.ref_a, qa ), rb = rotate( j.ref_b, qb );
    return std::atan2( dot( cross( ra, rb ), n ), dot( ra, rb ) );
  }
} // namespace solver
