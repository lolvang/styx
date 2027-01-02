#pragma once

#include "../avbd.h"

// What AVBD remembers from step to step, brought to the contacts of the latest search.

namespace styx {
  namespace physics {
    namespace helpers {
      inline avbd_body_memory fresh_body() {
        const vec3 none( 0, 0, 0 );
        return avbd_body_memory{ none, none, none, none, none, none, 0, 0, 0, 0, false };
      }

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
        const world &w, uint32 at, fp64 h, const avbd_options &o
      ) {
        const contact_key     &c    = w.contacts.keys[at];
        const contact_impulse &gave = w.contacts.impulses[at];
        avbd_contact_memory    m    = fresh_contact( w.searches );
        const fp64             per  = -1 / ( h * o.tuning.force_kept );
        const fp64             k    = pair_stiffness( w, c.a, c.b, h );
        for( uint32 i = 0; i < c.count; ++i ) {
          avbd_point_memory &p = m.point[i];
          p.lambda_n           = gave.normal[i] * per;
          p.push               = gave.normal[i] / h;
          p.penalty[0] = p.penalty[1] = takeover_normal * k;
        }
        m.friction.lambda_t = gave.friction * per;
        m.friction.lambda_w = gave.twist * per;
        m.friction.lambda_r = gave.rolling * per;
        for( int axis = 0; axis < 3; ++axis ) {
          m.friction.penalty[0][axis] = m.friction.penalty[1][axis] = takeover_friction * k;
        }
        return m;
      }

      // The same for a joint. Its stiffness starts higher: from the usual start hanging chains sag
      // and bounce, while closer to its cap the last iteration's small error makes a large force,
      // which the next solver would start from.
      constexpr fp64 takeover_joint = 100;
      // Its limits' stay as low as they are in joints that have been running: from as high as the
      // others, figures that are hit fly apart.
      constexpr fp64 takeover_limit = 1;

      // The share of last step's forces that joints start with. A joint's holds the correction of
      // its gap as well as its load, so fewer iterations, which leave more of that, carry less.
      inline fp64 joint_keep( const avbd_options &o ) {
        return ( 1 - 1.0 / fp64( o.iterations > 0 ? o.iterations : 1 ) ) * o.tuning.joint_kept;
      }

      inline avbd_joint_memory joint_from( const world &w, const joint &j, fp64 h, fp64 keep ) {
        const joint_impulse &p   = j.impulse;
        const fp64           per = keep > 0 ? 1 / ( h * keep ) : 0;
        const fp64           k   = pair_stiffness( w, j.a, j.b, h );
        avbd_joint_memory    m;
        m.lambda[0] = p.force.x * -per;
        m.lambda[1] = p.force.y * -per;
        m.lambda[2] = p.force.z * -per;
        m.lambda[3] = p.align[0] * per;
        m.lambda[4] = p.align[1] * per;
        m.lambda[5] = -std::fabs( p.limit ) * per;
        m.lambda[6] = -p.tilt * per;
        m.side      = 0;
        if( p.limit < 0 ) {
          m.side = 1;
        } else if( p.limit > 0 ) {
          m.side = -1;
        }
        m.friction = p.friction * -per;
        m.held     = quat::identity();
        m.holds    = false;
        for( int i = 0; i < 3; ++i ) {
          m.friction_penalty[0][i] = m.friction_penalty[1][i] = 0; // the usual start
        }
        for( int i = 0; i < 7; ++i ) {
          m.penalty[0][i] = m.penalty[1][i] = ( i < 5 ? takeover_joint : takeover_limit ) * k;
        }
        return m;
      }

      // Remembers how a step left the active bodies from `from` up to `to`, for the next one.
      inline void leave_velocities( const world &w, avbd_state &s, uint32 from, uint32 to ) {
        for( uint32 nth = from; nth < to; ++nth ) {
          const uint32 i            = w.active.slots[nth];
          s.bodies[i].left_velocity = w.bodies[i].velocity;
          s.bodies[i].left_angular  = w.bodies[i].angular_velocity;
        }
      }

      // Whether a joint gave nothing last step, as a new one.
      inline bool gave_nothing( const joint_impulse &p ) {
        return dot( p.force, p.force ) == 0 && p.align[0] == 0 && p.align[1] == 0 && p.limit == 0 &&
               p.tilt == 0 && dot( p.friction, p.friction ) == 0;
      }

      inline void carry_joints( const world &w, avbd_state &s, const avbd_options &o, fp64 h ) {
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint       &j = w.joints[i];
          avbd_joint_memory &m = s.joints[i];
          if( !j.used ) {
            continue;
          }
          const bool same = m.generation == j.generation;
          if( !same && gave_nothing( j.impulse ) ) {
            m          = avbd_joint_memory{};
            m.friction = vec3( 0, 0, 0 );
            m.held     = quat::identity();

          } else if( !same || m.search + 1 < w.searches ) {
            m = joint_from( w, j, h, joint_keep( o ) );
          }
          m.generation = j.generation;
          m.search     = w.searches;
        }
      }

      // Sets the memory of the contacts aside that the latest search did, in the same places.
      inline void set_memory_aside( const world &w, avbd_state &s, const avbd_contact_set &old ) {
        const resting_set &r  = w.resting;
        avbd_contact_set  &to = s.resting;
        for( uint32 at = r.latest; at != no_contact; at = r.items[at].later ) {
          const avbd_contact_memory &last = old.items[r.items[at].place];
          if( last.search != s.search ) {
            continue;
          }
          while( to.count <= at ) {
            // with a search that none is from, until its place is used
            avbd_contact_memory *added = to.arena.push_array<avbd_contact_memory>( 1 );
            *added                     = fresh_contact( 0 );
            to.items                   = to.count == 0 ? added : to.items;
            ++to.count;
          }
          to.items[at]        = last;
          to.items[at].search = r.items[at].search;
        }
      }

      // What a contact continues, or nullptr when this solver didn't step that last.
      inline const avbd_contact_memory *memory_before(
        const world &w, const avbd_state &s, const avbd_contact_set &old, bool knows,
        const contact_key &c
      ) {
        if( c.from_resting ) {
          const bool there = c.from < s.resting.count &&
                             s.resting.items[c.from].search == w.resting.items[c.from].search;
          return there ? &s.resting.items[c.from] : nullptr;
        }
        return knows && old.items[c.from].search == s.search ? &old.items[c.from] : nullptr;
      }

      // Brings the memory to the world's bodies, joints and latest contacts, each contact and point
      // taking what it continues had. What this solver didn't step last time remembers another
      // motion: a body then starts afresh, and a contact or a joint from the impulses that the last
      // step left.
      //
      // carry_bodies does the active bodies from `from` up to `to`, begin_carrying the joints and
      // makes room for the contacts, carry_contacts brings those from `from` up to `end`, and
      // end_carrying takes them over.
      struct carried_contacts {
        avbd_contact_set from, to;
        bool             knows; // the last search's contacts are in `from`
        uint32           count; // to bring; 0 where the same contacts are stepped again
      };

      inline void carry_bodies( const world &w, avbd_state &s, uint32 from, uint32 to ) {
        for( uint32 nth = from; nth < to; ++nth ) {
          const uint32      i = w.active.slots[nth];
          avbd_body_memory &m = s.bodies[i];
          const body       &b = w.bodies[i];
          // one that woke now goes on from where it fell asleep, at rest
          const bool woke = m.search == b.slept_at && b.inverse_mass != 0;
          if( woke ) {
            m.left_velocity = m.left_angular = vec3( 0, 0, 0 );
          }
          if( m.generation != b.generation || ( m.search + 1 < w.searches && !woke ) ) {
            m            = fresh_body();
            m.generation = b.generation;
          }
          m.search = w.searches;
        }
      }

      inline carried_contacts begin_carrying(
        const world &w, avbd_state &s, const avbd_options &o, fp64 h
      ) {
        carry_joints( w, s, o, h );
        carried_contacts c = { s.contacts, s.spare, s.search + 1 == w.searches, 0 };
        if( s.search == w.searches ) {
          return c;
        }
        if( c.knows ) {
          set_memory_aside( w, s, c.from );
        }
        c.to.arena.pop( usize( c.to.count ) * sizeof( avbd_contact_memory ) );
        c.count = c.to.count = w.contacts.count;
        c.to.items           = c.to.arena.push_array<avbd_contact_memory>( c.count );
        return c;
      }

      inline void carry_contacts(
        const world &w, const avbd_state &s, const carried_contacts &all, const avbd_options &o,
        fp64 h, uint32 from, uint32 end
      ) {
        const avbd_contact_set &to = all.to;
        for( uint32 i = from; i < end; ++i ) {
          const contact_key &c = w.contacts.keys[i];
          if( c.from == no_contact ) {
            to.items[i] = fresh_contact( w.searches );
            continue;
          }
          const avbd_contact_memory *before = memory_before( w, s, all.from, all.knows, c );
          if( before == nullptr ) {
            to.items[i] = contact_from( w, i, h, o );
            continue;
          }
          const avbd_contact_memory &last = *before;
          for( uint32 k = 0; k < c.count; ++k ) {
            to.items[i].point[k] = c.from_point[k] == no_point ?
                                     avbd_point_memory{ 0, 0, { 0, 0 } } :
                                     last.point[c.from_point[k]];
          }
          to.items[i].friction = last.friction;
          to.items[i].search   = w.searches;
        }
      }

      inline void end_carrying( const world &w, avbd_state &s, const carried_contacts &all ) {
        if( s.search != w.searches ) {
          s.spare    = all.from;
          s.contacts = all.to;
          s.search   = w.searches;
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
