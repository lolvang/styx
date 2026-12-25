#pragma once

#include "../avbd.h"

// What AVBD remembers from step to step, brought to the contacts of the latest search.

namespace styx {
  namespace physics {
    namespace helpers {
      inline avbd_contact_memory fresh_contact( uint64 search ) {
        const vec3          none( 0, 0, 0 );
        avbd_contact_memory c;
        for( uint32 k = 0; k < geometric::manifold_point_room; ++k ) {
          c.point[k] = avbd_point_memory{ 0, 0, { 0, 0 } };
        }
        c.friction =
          avbd_friction_memory{ none, none, 0, { { 0, 0, 0 }, { 0, 0, 0 } }, { { 0, 0 }, { 0, 0 } },
                                none, none, 0 };
        c.search = search;
        return c;
      }

      // The stiffnesses when another solver's impulses are taken over, as multiples of the two
      // bodies' mass over h^2: from their usual start piles are kicked. Much stiffer is worse,
      // though not at once, as a pyramid creeps apart when solvers take turns.
      constexpr fp64 takeover_normal   = 2;
      constexpr fp64 takeover_friction = 3;

      // The two bodies' mass over h^2, 0 between two static ones. An asleep body counts with the
      // mass it wakes with (sleep.h): the memory made now is what it wakes to.
      inline fp64 pair_stiffness( const world &w, uint32 a, uint32 b, fp64 h ) {
        const body &ba = w.bodies[a], &bb = w.bodies[b];
        const fp64  im = ( ba.asleep ? ba.awake_inverse_mass : ba.inverse_mass ) +
                         ( bb.asleep ? bb.awake_inverse_mass : bb.inverse_mass );
        return im > 0 ? 1 / ( im * h * h ) : 0;
      }

      // Another solver's impulses as this one's memory. A multiplier is the force over the step h,
      // divided by the share that a step carries over, so that the first step starts with all of
      // it.
      inline avbd_contact_memory contact_from(
        const world &w, const contact_pair &c, fp64 h, const avbd_options &o
      ) {
        avbd_contact_memory m   = fresh_contact( w.searches );
        const fp64          per = -1 / ( h * o.tuning.force_kept );
        const fp64          k   = pair_stiffness( w, c.a, c.b, h );
        for( uint32 i = 0; i < c.m.count; ++i ) {
          avbd_point_memory &p = m.point[i];
          p.lambda_n           = c.impulse.normal[i] * per;
          p.push               = c.impulse.normal[i] / h;
          p.penalty[0] = p.penalty[1] = takeover_normal * k;
        }
        m.friction.lambda_t = c.impulse.friction * per;
        m.friction.lambda_w = c.impulse.twist * per;
        m.friction.lambda_r = c.impulse.rolling * per;
        for( int axis = 0; axis < 3; ++axis ) {
          m.friction.penalty[0][axis] = m.friction.penalty[1][axis] = takeover_friction * k;
        }
        return m;
      }

      // Brings the memory to the world's bodies and latest contacts, each contact and point taking
      // what it continues had. What this solver didn't step last time remembers another motion: a
      // body then starts afresh, and a contact from the impulses that the last step left.
      inline void carry_memory( const world &w, avbd_state &s, const avbd_options &o, fp64 h ) {
        for( uint32 i = 0; i < w.body_count; ++i ) {
          avbd_body_memory &m = s.bodies[i];
          if( m.generation != w.bodies[i].generation || m.search + 1 < w.searches ) {
            m.previous_velocity = vec3( 0, 0, 0 );
            m.generation        = w.bodies[i].generation;
          }
          m.search = w.searches;
        }
        if( s.search == w.searches ) {
          return; // the same contacts, stepped again
        }
        const bool             knows = s.search + 1 == w.searches;
        const avbd_contact_set old   = s.contacts;
        avbd_contact_set       to    = s.spare;
        to.arena.pop( usize( to.count ) * sizeof( avbd_contact_memory ) );
        to.count = w.contacts.count;
        to.items = to.arena.push_array<avbd_contact_memory>( to.count );
        for( uint32 i = 0; i < to.count; ++i ) {
          const contact_pair &c = w.contacts.items[i];
          if( c.from == no_contact ) {
            to.items[i] = fresh_contact( w.searches );
            continue;
          }
          if( !knows || old.items[c.from].search != s.search ) {
            to.items[i] = contact_from( w, c, h, o );
            continue;
          }
          const avbd_contact_memory &last = old.items[c.from];
          for( uint32 k = 0; k < c.m.count; ++k ) {
            to.items[i].point[k] = c.from_point[k] == no_point ?
                                     avbd_point_memory{ 0, 0, { 0, 0 } } :
                                     last.point[c.from_point[k]];
          }
          to.items[i].friction = last.friction;
          to.items[i].search   = w.searches;
        }
        s.spare    = old;
        s.contacts = to;
        s.search   = w.searches;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
