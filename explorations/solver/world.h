#pragma once
#include <cmath>

#include "../../src/styx.h"

#ifdef _MSC_VER
// body's tail padding to mat3's alignment depends on the CPU level; MSVC warns about it.
#pragma warning( disable : 4324 )
#endif
// The test world, all that the solvers share: bodies with their shapes and mass properties, joints,
// contacts and gravity (solver plan, step 2, decision 0.3; step 5), and the integration of
// velocities and poses.

namespace solver {
  using namespace styx;
  using namespace styx::geometric;

  // A body posed at its centre of mass: its core's origin is the centre of mass (the generators
  // and hull_rounded_copy put it there), so the body's position is its shape's.
  struct body {
    vec3       position;
    quat       rotation;
    vec3       velocity;
    vec3       angular_velocity;
    fp64       inverse_mass;          // 0 for a static body
    mat3       inertia_local;         // about the centre of mass, in the body's frame
    mat3       inverse_inertia_local; // 0 for a static body
    mat3       inverse_inertia;       // in the world, held through a step
    shape_core core;
    fp64       friction;
    fp64       restitution;
    fp64       bound;      // a radius about the position that holds the whole shape
    bool       gyroscopic; // the inertia is far enough from isotropic for the gyroscopic step
    uint32     group;      // bodies of one group other than 0 don't collide (joined links)
    // sleep (sleep.h): an asleep body is static to the cores, its mass kept here until it wakes
    bool asleep;
    fp64 sleep_time; // how long it has been slow, s
    fp64 awake_inverse_mass;
    mat3 awake_inverse_inertia_local;
  };

  // Static for good: no mass and not asleep.
  inline bool is_static( const body &b ) { return b.inverse_mass == 0 && !b.asleep; }

  // What a joint gave A over the last step, in N s and N m s; B got the opposite. Both solvers
  // write it and can start from it.
  struct joint_impulse {
    vec3 force; // at the anchor, a world vector
    // a hinge's: the turns that keep its axes aligned, each about B's axis x A's perpendicular
    // (perp_a), and its limit's about the axis, below 0 from the lower bound, above from the upper
    fp64 align[2];
    fp64 limit;
  };

  inline joint_impulse no_joint_impulse() { return joint_impulse{ vec3( 0, 0, 0 ), { 0, 0 }, 0 }; }

  // A ball joint, or with `hinge` a hinge: the ball's anchors plus two rows keeping the bodies'
  // axes aligned, and an optional limit on the angle about the axis (Box3D's revolute joint).
  struct joint {
    uint32 a, b;
    vec3   local_a, local_b; // the anchor in each body's frame, from its centre of mass
    bool   hinge;
    vec3   axis_a, axis_b; // the hinge axis in each body's frame
    vec3   perp_a[2];      // two perpendiculars of the axis in A's frame
    vec3   ref_a, ref_b;   // a perpendicular in each frame, the same in the world at angle 0
    bool   limit;
    fp64   lower, upper; // the angle's bounds, radians
    // a soft row (decision 0.8): with hertz above 0 the anchors are joined by a spring of that
    // frequency and damping ratio, which the bodies' mass can overpower, instead of held
    fp64          hertz, damping_ratio;
    joint_impulse impulse;
  };

  struct joint_set {
    joint *items;
    uint32 count;
    uint32 capacity;
    uint32 bodies;
    uint8 *joined; // per pair a * bodies + b, both ways: joined directly, so never colliding
  };

  constexpr uint32 no_contact = 0xFFFFFFFFu;
  constexpr uint8  no_point   = 0xFF;

  // What a contact gave A over the last step, in N s and N m s; B got the opposite. Both solvers
  // write it and can start from it.
  struct contact_impulse {
    fp64 normal[manifold_point_room]; // per point, along the manifold's normal, 0 or more
    vec3 friction; // at the contact's centre, a world vector, so it carries over a new tangent
    fp64 twist;    // about the normal
    vec3 rolling;  // across the normal, a world vector
    // per point, all that it gave, a bounce too: for the caller to read. The soft step's normal[]
    // is its last substep's times the substeps, which is what the next step starts from, but not
    // what an impact in one substep gave.
    fp64 given[manifold_point_room];
  };

  inline contact_impulse no_impulse() {
    return contact_impulse{ {}, vec3( 0, 0, 0 ), 0, vec3( 0, 0, 0 ), {} };
  }

  struct contact_pair {
    uint32           a, b;                         // body indices
    manifold_res     m;                            // its normal from B towards A
    manifold_history h;                            // for next frame's manifold
    vec3             local_a[manifold_point_room]; // the points in A's own frame
    vec3             local_b[manifold_point_room]; // and in B's
    vec3             normal_b;                     // the normal in B's frame
    contact_impulse  impulse;
    uint32           from;                 // the same pair in last_contacts, or no_contact
    uint8 from_point[manifold_point_room]; // the point there that each point continues, or no_point
  };

  struct contact_set {
    contact_pair *items;
    uint32        count;
    uint32        capacity;
    uint32       *slot; // per pair a * bodies + b ( a < b ): its index in items, or no_contact
    uint32        bodies;
    fp64          reach; // how far apart its points may be (contact_options)
  };

  inline contact_set make_contact_set( uint32 capacity, uint32 bodies, mem::arena_ref arena ) {
    contact_set s;
    s.items    = arena.push_array<contact_pair>( capacity );
    s.count    = 0;
    s.capacity = capacity;
    s.bodies   = bodies;
    s.reach    = 0;
    s.slot     = arena.push_array<uint32>( usize( bodies ) * bodies );
    for( usize i = 0; i < usize( bodies ) * bodies; ++i ) {
      s.slot[i] = no_contact;
    }
    return s;
  }

  // All that the solvers share. A solver reads the bodies, the joints and the contacts, and changes
  // the bodies' poses and velocities and the impulses; what else it keeps from step to step is
  // its own (avbd_state).
  struct world {
    body       *bodies;
    uint32      count;
    uint32      capacity;
    vec3        gravity;
    joint_set   joints;
    contact_set contacts, last_contacts; // the latest search's (contacts.h) and the one before's
    uint64      searches;                // how many there were: tells a solver whether it was away
  };

  // Whether a row between a and b has nothing to move: both static or asleep.
  inline bool both_fixed( const world &w, uint32 a, uint32 b ) {
    return w.bodies[a].inverse_mass == 0 && w.bodies[b].inverse_mass == 0;
  }

  inline world make_world( uint32 capacity, uint32 contacts, mem::arena_ref arena ) {
    world w;
    w.bodies          = arena.push_array<body>( capacity );
    w.count           = 0;
    w.capacity        = capacity;
    w.gravity         = vec3( 0, -10, 0 );
    w.joints.items    = arena.push_array<joint>( capacity );
    w.joints.count    = 0;
    w.joints.capacity = capacity;
    w.joints.bodies   = capacity;
    w.joints.joined   = arena.push_array<uint8>( usize( capacity ) * capacity );
    for( usize i = 0; i < usize( capacity ) * capacity; ++i ) {
      w.joints.joined[i] = 0;
    }
    w.contacts      = make_contact_set( contacts, capacity, arena );
    w.last_contacts = make_contact_set( contacts, capacity, arena );
    w.searches      = 0;
    return w;
  }

  inline shape shape_of( const body &b ) { return shape{ b.position, b.rotation, b.core }; }

  // The largest distance from the core's origin to its surface, from the supports in 26
  // directions, enlarged by 10% for the directions between them.
  inline fp64 bound_of( const shape_core &core ) {
    fp64 most = 0;
    for( int x = -1; x <= 1; ++x ) {
      for( int y = -1; y <= 1; ++y ) {
        for( int z = -1; z <= 1; ++z ) {
          if( x == 0 && y == 0 && z == 0 ) {
            continue;
          }
          const vec3 p = support( core, vec3( x, y, z ) );
          most         = std::fmax( most, len( p ) );
        }
      }
    }
    return most * 1.1;
  }

  // Adds a body of the shape: dynamic with the density (kg/m^3), static when it is 0. Its
  // centre of mass must be at the core's origin, as the generators put it.
  inline uint32 add_body( world &w, const shape &s, fp64 density, mem::arena_ref scratch ) {
    body b;
    b.position         = s.position;
    b.rotation         = s.rotation;
    b.velocity         = vec3( 0, 0, 0 );
    b.angular_velocity = vec3( 0, 0, 0 );
    b.core             = s.core;
    b.friction         = 0.6;
    b.restitution      = 0;
    b.bound            = solver::bound_of( s.core );
    b.gyroscopic       = false;
    b.group            = 0;
    b.asleep           = false;
    b.sleep_time       = 0;
    b.inertia_local    = mat3( 0.0 );
    if( density > 0 ) {
      const mass_properties m = shape_mass_properties( s.core, scratch );
      b.inverse_mass          = 1 / ( density * m.volume );
      b.inertia_local         = m.inertia * density;
      b.inverse_inertia_local = inverse( b.inertia_local );
      // Box3D's test: the gyroscopic step only where the diagonal strays more than 0.2 from its
      // mean
      const fp64 d[3] =
        { b.inertia_local( 0, 0 ), b.inertia_local( 1, 1 ), b.inertia_local( 2, 2 ) };
      const fp64 mean = ( d[0] + d[1] + d[2] ) / 3;
      for( int i = 0; i < 3; ++i ) {
        if( std::fabs( d[i] - mean ) > 0.2 * mean ) {
          b.gyroscopic = true;
        }
      }
    } else {
      b.inverse_mass          = 0;
      b.inverse_inertia_local = mat3( 0.0 );
    }
    b.inverse_inertia             = b.inverse_inertia_local;
    b.awake_inverse_mass          = b.inverse_mass;
    b.awake_inverse_inertia_local = b.inverse_inertia_local;
    w.bodies[w.count]             = b;
    return w.count++;
  }

  // The world inverse inertia from the rotation: R I^-1 R^T.
  inline void update_inertia( world &w ) {
    for( uint32 i = 0; i < w.count; ++i ) {
      body &b = w.bodies[i];
      if( b.inverse_mass == 0 ) {
        continue;
      }
      const mat3 r      = mat3( b.rotation );
      b.inverse_inertia = r * b.inverse_inertia_local * transpose( r );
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

  // Velocities by gravity over h, and the gyroscopic step.
  inline void integrate_velocities( world &w, fp64 h ) {
    for( uint32 i = 0; i < w.count; ++i ) {
      body &b = w.bodies[i];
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
    for( uint32 i = 0; i < w.count; ++i ) {
      body &b = w.bodies[i];
      if( b.inverse_mass == 0 ) {
        continue;
      }
      b.position = b.position + b.velocity * h;
      b.rotation = turned( b.rotation, b.angular_velocity, h );
    }
  }

  // Kinetic plus potential energy (potential against y = 0).
  inline fp64 energy( const world &w ) {
    fp64 e = 0;
    for( uint32 i = 0; i < w.count; ++i ) {
      const body &b = w.bodies[i];
      if( is_static( b ) ) {
        continue;
      }
      const fp64 m  = 1 / b.awake_inverse_mass;
      const vec3 wl = rotate( b.angular_velocity, conj( b.rotation ) );
      e += 0.5 * m * dot( b.velocity, b.velocity ) + 0.5 * dot( wl, b.inertia_local * wl ) -
           m * dot( w.gravity, b.position );
    }
    return e;
  }
} // namespace solver
