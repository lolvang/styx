#pragma once

#include "avbd_body_helpers.inl"

// What bodies that touch only each other do together. The forces between them can't move their
// common centre of mass or turn them all about it, but each body moved by the forces as they were
// at its own turn, and where the iterations didn't converge those of a contact's two sides differ.
// Even two like boxes that float pressed together got 1.85 times the momentum they were pushed
// with. So such a group is moved and turned as one to where it would have gone by itself. What its
// bodies do against each other stays.

namespace styx {
  namespace physics {
    namespace helpers {
      // What a group has too much of, by its first body.
      struct free_group {
        fp64 mass;
        vec3 centre;   // times the mass until all are summed
        vec3 velocity; // the same
        vec3 turning;  // angular momentum about the centre
        mat3 inertia;  // about the centre; then its inverse
        bool held;     // by something static, or a joint
      };

      // The bodies that move and touch something, and their groups.
      struct free_groups {
        const uint32 *bodies;
        uint32        count;
        const uint32 *group; // per body, its group's first
        free_group   *items; // per body, those of the first ones used
        bool          any;
      };

      // held: per body, whether something static or a joint holds it. Joined bodies are left out,
      // as they step by BDF2 and get their energy back. From scratch 1 byte per body of the world,
      // and sizeof( free_group ) more, 320, where a group floats.
      inline free_groups find_free_groups(
        const world &w, const step_rows &s, const avbd_start &st, const uint32 *bodies,
        uint32 count, const uint32 *group, const uint8 *held, mem::arena_ref scratch
      ) {
        free_groups out   = { bodies, count, group, nullptr, false };
        uint8      *stays = scratch.push_array_zeroed<uint8>( w.body_count );
        for( uint32 q = 0; q < count; ++q ) {
          stays[group[bodies[q]]] |= held[bodies[q]];
        }
        for( uint32 q = 0; q < count && !out.any; ++q ) {
          out.any = !stays[group[bodies[q]]];
        }
        if( !out.any ) {
          return out;
        }
        out.items = scratch.push_array<free_group>( w.body_count );
        for( uint32 q = 0; q < count; ++q ) {
          const uint32 i = bodies[q];
          if( group[i] == i ) {
            free_group &g = out.items[i];
            g.mass        = 0;
            g.centre      = vec3( 0, 0, 0 );
            g.inertia     = mat3( vec3( 0, 0, 0 ), vec3( 0, 0, 0 ), vec3( 0, 0, 0 ) );
            g.held        = stays[i] != 0;
          }
        }
        for( uint32 q = 0; q < count; ++q ) {
          const uint32 i = bodies[q];
          free_group  &g = out.items[group[i]];
          const fp64   m = 1 / w.bodies[i].inverse_mass;
          g.mass += m;
          g.centre = g.centre + st.position[i] * m;
        }
        for( uint32 q = 0; q < count; ++q ) {
          free_group &g = out.items[bodies[q]];
          if( group[bodies[q]] == bodies[q] ) {
            g.centre = g.centre / g.mass;
          }
        }
        for( uint32 q = 0; q < count; ++q ) {
          const uint32 i = bodies[q];
          free_group  &g = out.items[group[i]];
          const fp64   m = 1 / w.bodies[i].inverse_mass;
          const vec3   r = st.position[i] - g.centre;
          const mat3   away( r * ( r.x * m ), r * ( r.y * m ), r * ( r.z * m ) );
          const fp64   square = dot( r, r ) * m;
          const mat3   round( vec3( square, 0, 0 ), vec3( 0, square, 0 ), vec3( 0, 0, square ) );
          g.inertia = g.inertia + s.inertia[i] + ( round - away );
        }
        for( uint32 q = 0; q < count; ++q ) {
          if( group[bodies[q]] == bodies[q] ) {
            out.items[bodies[q]].inertia = inverse( out.items[bodies[q]].inertia );
          }
        }
        return out;
      }

      // Takes from each free group's velocities what the step gave it too much, and where `moves`
      // from its poses too.
      inline void keep_momentum(
        world &w, const free_groups &f, const step_rows &s, const avbd_start &st, fp64 h, bool moves
      ) {
        for( uint32 q = 0; q < f.count; ++q ) {
          if( f.group[f.bodies[q]] == f.bodies[q] ) {
            free_group &g = f.items[f.bodies[q]];
            g.velocity = g.turning = vec3( 0, 0, 0 );
          }
        }
        for( uint32 q = 0; q < f.count; ++q ) {
          const uint32 i = f.bodies[q];
          const body  &b = w.bodies[i];
          free_group  &g = f.items[f.group[i]];
          if( g.held ) {
            continue;
          }
          const vec3 by_itself = ( s.inertial[i] - st.position[i] ) / h;
          const vec3 turned    = rotation_delta( s.turn[i], st.rotation[i] ) / h;
          const vec3 excess    = ( b.velocity - by_itself ) / b.inverse_mass;
          g.velocity           = g.velocity + excess;
          g.turning            = g.turning + cross( st.position[i] - g.centre, excess ) +
                                 s.inertia[i] * ( b.angular_velocity - turned );
        }
        for( uint32 q = 0; q < f.count; ++q ) {
          const uint32      i = f.bodies[q];
          body             &b = w.bodies[i];
          const free_group &g = f.items[f.group[i]];
          if( g.held ) {
            continue;
          }
          const vec3 spin    = g.inertia * g.turning;
          const vec3 back    = g.velocity / g.mass + cross( spin, st.position[i] - g.centre );
          b.velocity         = b.velocity - back;
          b.angular_velocity = b.angular_velocity - spin;
          if( moves ) {
            b.position = b.position - back * h;
            b.rotation = rotation_step( b.rotation, -spin, h );
          }
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
