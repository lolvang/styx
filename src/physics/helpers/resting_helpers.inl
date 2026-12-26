#pragma once

#include "world_helpers.inl"

// The contacts between sleeping bodies, and between them and static ones: nothing about them
// changes, so the search for contacts sets them aside until one of the bodies wakes.

namespace styx {
  namespace physics {
    namespace helpers {
      // The island a sleeping body fell asleep with, or itself when it was put to sleep by hand.
      inline uint32 island_of( const world &w, uint32 slot ) {
        const uint32 island = w.bodies[slot].island;
        return island == no_island ? slot : island;
      }

      // Per slot, whether its body moves in the step that the search is for: awake, or woken by it.
      inline uint8 *moving_bodies( const world &w, mem::arena_ref scratch ) {
        uint8 *up = scratch.push_array<uint8>( w.body_count );
        for( uint32 i = 0; i < w.body_count; ++i ) {
          const body &b = w.bodies[i];
          up[i]         = b.used && !b.asleep && !is_static( b ) ? 1 : 0;
        }
        return up;
      }

      // Whether neither body moves, and one of them only because it sleeps.
      inline bool rests( const world &w, const uint8 *up, uint32 a, uint32 b ) {
        return !up[a] && !up[b] && ( w.bodies[a].asleep || w.bodies[b].asleep );
      }

      // The contact at `place` of the last search's.
      inline void set_aside( world &w, uint32 place ) {
        const contact_pair &c  = w.last_contacts.items[place];
        resting_set        &r  = w.resting;
        uint32              at = r.spare;
        if( at != no_contact ) {
          r.spare = r.items[at].next[0];
        } else {
          void *room = r.arena.push_bytes( sizeof( resting_contact ), alignof( resting_contact ) );
          resting_contact *added = new( room ) resting_contact();
          at                     = r.count++;
          if( at == 0 ) {
            r.items = added;
          }
        }
        resting_contact &to      = r.items[at];
        const uint32     ends[2] = { c.a, c.b };
        to.contact               = c;
        to.held                  = true;
        to.search                = w.searches;
        to.place                 = place;
        to.later                 = r.latest;
        r.latest                 = at;
        ++r.held;
        for( uint32 side = 0; side < 2; ++side ) {
          to.next[side] = no_contact;
          // not a static one's: the ground's list would be as long as all the others together
          if( w.bodies[ends[side]].asleep ) {
            to.next[side]       = r.first[ends[side]];
            r.first[ends[side]] = at;
          }
        }
      }

      // The last search's contacts of bodies that rest now.
      inline void set_resting_aside( world &w, const uint8 *up ) {
        w.resting.latest = no_contact;
        for( uint32 i = 0; i < w.last_contacts.count; ++i ) {
          const contact_pair &c = w.last_contacts.items[i];
          if(
            rests( w, up, c.a, c.b ) && c.generation_a == w.bodies[c.a].generation &&
            c.generation_b == w.bodies[c.b].generation
          ) {
            set_aside( w, i );
          }
        }
      }

      // The next contact in a body's list.
      inline uint32 next_resting( const world &w, uint32 at, uint32 slot ) {
        const resting_contact &c = w.resting.items[at];
        return c.next[c.contact.a == slot ? 0 : 1];
      }

      // Where the contact lies that a pair had when it was set aside, or no_contact.
      inline uint32 resting_contact_of( const world &w, uint32 a, uint32 b ) {
        for( uint32 side = 0; side < 2; ++side ) {
          const uint32 slot = side == 0 ? a : b;
          for( uint32 at = w.resting.first[slot]; at != no_contact;
               at        = next_resting( w, at, slot ) ) {
            const contact_pair &c = w.resting.items[at].contact;
            if( c.a == a && c.b == b ) {
              return at;
            }
          }
        }
        return no_contact;
      }

      // Touches the island of `b` if that sleeps and `a` moves, or the other way round.
      inline bool touch( const world &w, const uint8 *up, uint8 *touched, uint32 a, uint32 b ) {
        const uint32 slot = up[a] ? b : a;
        if( up[a] == up[b] || !w.bodies[slot].asleep ) {
          return false;
        }
        touched[island_of( w, slot )] = 1;
        return true;
      }

      // Marks the sleeping bodies of the islands in `touched` as moving, and those of every island
      // with a joint to a body that moves.
      inline void raise_islands( const world &w, uint8 *up, uint8 *touched ) {
        bool more = true;
        while( more ) {
          more = false;
          for( uint32 i = 0; i < w.body_count; ++i ) {
            if( w.bodies[i].asleep && touched[island_of( w, i )] ) {
              up[i] = 1;
            }
          }
          for( uint32 i = 0; i < w.joint_count; ++i ) {
            if( w.joints[i].used ) {
              more = touch( w, up, touched, w.joints[i].a, w.joints[i].b ) || more;
            }
          }
        }
      }

      // The islands that wake before anything is searched for: a body of theirs was woken since the
      // last search or is gone, or one is joined to a body that is awake.
      inline void raise_woken( const world &w, uint8 *up, uint8 *touched ) {
        for( uint32 i = 0; i < w.body_count; ++i ) {
          touched[i] = 0;
        }
        for( uint32 i = 0; i < w.body_count; ++i ) {
          if( w.bodies[i].asleep || w.resting.first[i] == no_contact ) {
            continue;
          }
          touched[island_of( w, i )] = 1;
          for( uint32 at = w.resting.first[i]; at != no_contact; at = next_resting( w, at, i ) ) {
            const contact_pair &c                         = w.resting.items[at].contact;
            touched[island_of( w, c.a == i ? c.b : c.a )] = 1;
          }
        }
        raise_islands( w, up, touched );
      }

      // Gives back the contacts of the bodies that sleep no longer, or are gone: all of a body's at
      // once, as those of an island wake together. Scratch holds 4 bytes for each.
      inline void release_resting( world &w, const uint8 *up, mem::arena_ref scratch ) {
        resting_set &r     = w.resting;
        const usize  mark  = scratch.pos();
        uint32      *freed = scratch.push_array<uint32>( r.count );
        uint32       count = 0;
        for( uint32 i = 0; i < w.body_count; ++i ) {
          if( r.first[i] == no_contact || ( w.bodies[i].asleep && !up[i] ) ) {
            continue;
          }
          for( uint32 at = r.first[i]; at != no_contact; at = next_resting( w, at, i ) ) {
            if( r.items[at].held ) {
              r.items[at].held = false;
              freed[count++]   = at;
            }
          }
          r.first[i] = no_contact;
        }
        // only now, as a contact may be in both its bodies' lists
        for( uint32 i = 0; i < count; ++i ) {
          r.items[freed[i]].next[0] = r.spare;
          r.spare                   = freed[i];
        }
        r.held -= count;
        scratch.pop( scratch.pos() - mark );
      }

      // For remove_body: wakes what the body touched when it fell asleep.
      inline void wake_resting_neighbours( world &w, body_id id ) {
        for( uint32 i = 0; i < w.resting.count; ++i ) {
          const resting_contact &r = w.resting.items[i];
          const contact_pair    &c = r.contact;
          if( r.held && c.a == id.slot && c.generation_a == id.generation ) {
            wake_touched( w, c.b, c.generation_b );
          }
          if( r.held && c.b == id.slot && c.generation_b == id.generation ) {
            wake_touched( w, c.a, c.generation_a );
          }
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
