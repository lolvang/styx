#pragma once

#include "world_helpers.inl"

// The contacts between sleeping bodies, and between them and static ones: nothing about them
// changes, so the search for contacts sets them aside until one of the bodies wakes.

namespace styx {
  namespace physics {
    namespace helpers {
      constexpr uint64 no_search = ~uint64( 0 ); // of a contact that came with its bodies

      // Per slot, whether its body moves in the step that the search is for: 1 if it is awake, and
      // from when the search finds that it wakes until its pairs are searched 2, or 3 if it was
      // hit, then 1.
      inline uint8 *moving_bodies( const world &w, mem::arena_ref scratch ) {
        uint8 *up = scratch.push_array_zeroed<uint8>( w.body_count );
        for( uint32 at = 0; at < w.active.count; ++at ) {
          const uint32 i = w.active.slots[at];
          up[i]          = w.bodies[i].inverse_mass != 0 ? 1 : 0;
        }
        return up;
      }

      // Whether neither body moves yet, and one of them only because it sleeps. Those that were
      // raised count as moving from when their pairs are searched.
      inline bool rests_yet( const world &w, const uint8 *up, uint32 a, uint32 b ) {
        return up[a] != 1 && up[b] != 1 && ( w.bodies[a].asleep || w.bodies[b].asleep );
      }

      // Whether neither body moves, and one of them only because it sleeps.
      inline bool rests( const world &w, const uint8 *up, uint32 a, uint32 b ) {
        return !up[a] && !up[b] && ( w.bodies[a].asleep || w.bodies[b].asleep );
      }

      inline contact_set no_contacts( mem::arena_ref arena ) {
        return contact_set{
          nullptr, // keys
          nullptr, // manifolds
          nullptr, // histories
          nullptr, // anchors
          nullptr, // impulses
          nullptr, // blows
          nullptr, // sleeps
          col::scan_array<contact_hit>( arena ),
          0, // count
          0, // room
          0, // bytes
          arena,
          0 // reach
        };
      }

      // Holds a contact of bodies that rest, which no search has set aside yet. Its place.
      inline uint32 hold_contact( world &w, const contact_pair &c ) {
        resting_set &r  = w.resting;
        uint32       at = r.spare;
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
        const uint32     ends[2] = { c.key.a, c.key.b };
        to.contact               = c;
        to.held                  = true;
        to.search                = no_search;
        to.place                 = no_contact;
        to.later                 = no_contact;
        ++r.held;
        for( uint32 side = 0; side < 2; ++side ) {
          to.next[side] = no_contact;
          // not a static one's: the ground's list would be as long as all the others together
          if( w.bodies[ends[side]].asleep ) {
            to.next[side]       = r.first[ends[side]];
            r.first[ends[side]] = at;
          }
        }
        return at;
      }

      // The contact at `place` of the last search's.
      inline void set_aside( world &w, uint32 place ) {
        const uint32     at = hold_contact( w, contact_at( w.last_contacts, place ) );
        resting_contact &to = w.resting.items[at];
        to.search           = w.searches;
        to.place            = place;
        to.later            = w.resting.latest;
        w.resting.latest    = at;
      }

      // The last search's contacts of bodies that rest now.
      inline void set_resting_aside( world &w, const uint8 *up ) {
        w.resting.latest = no_contact;
        for( uint32 i = 0; i < w.last_contacts.count; ++i ) {
          const contact_key &c = w.last_contacts.keys[i];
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
        return c.next[c.contact.key.a == slot ? 0 : 1];
      }

      // Whether the old contact is between the pair, and not bodies since removed.
      inline bool continues( const world &w, const contact_key &old, const body_pair &p ) {
        return old.a == p.a && old.b == p.b && old.generation_a == w.bodies[p.a].generation &&
               old.generation_b == w.bodies[p.b].generation;
      }

      // Whether the contact at `at` comes before the one at `than`, by their parts.
      inline bool parts_before( const world &w, uint32 at, uint32 than ) {
        const contact_key &c = w.resting.items[at].contact.key;
        const contact_key &d = w.resting.items[than].contact.key;
        return c.part_a != d.part_a ? c.part_a < d.part_a : c.part_b < d.part_b;
      }

      // Where the contacts lie that two bodies had when those were set aside, sorted by their
      // parts. Scratch's last block: 4 bytes for each.
      inline col::slice<uint32> resting_contacts_of(
        const world &w, const body_pair &p, mem::arena_ref scratch
      ) {
        uint32 *found = nullptr;
        usize   count = 0;
        for( uint32 side = 0; side < 2 && count == 0; ++side ) { // both ends' lists have them
          const uint32 slot = side == 0 ? p.a : p.b;
          for( uint32 at = w.resting.first[slot]; at != no_contact;
               at        = next_resting( w, at, slot ) ) {
            if( !continues( w, w.resting.items[at].contact.key, p ) ) {
              continue;
            }
            uint32 *added = scratch.push_array<uint32>( 1 );
            found         = count == 0 ? added : found;
            usize i       = count++;
            for( ; i > 0 && parts_before( w, at, found[i - 1] ); --i ) {
              found[i] = found[i - 1];
            }
            found[i] = at;
          }
        }
        return col::slice<uint32>{ found, count };
      }

      // The bodies that a search finds to wake, those from `done` on not searched for yet.
      struct raised_bodies {
        uint8  *up; // moving_bodies
        uint32 *slots;
        uint32  count, done;
        // Per slot, whether its island was raised, and with which time, or raised_by_hit.
        uint8 *raised;
        fp64  *with;
      };

      constexpr fp64 raised_by_hit = -1; // below any time

      // Whether raising the slot's island again would change nothing.
      inline bool is_raised( const raised_bodies &r, uint32 slot, fp64 with ) {
        return r.raised[slot] && r.with[slot] <= with;
      }

      // Raises a body that sleeps and all that it fell asleep with. With `hit` also what those have
      // contacts set aside with (raise_neighbours), as the blow goes on to them.
      //
      // An island is touched in many places at once, so what it was raised with is kept: walking
      // round all of it for each of them would take the square of its size.
      inline void raise_island( world &w, raised_bodies &r, uint32 slot, bool hit ) {
        const fp64 time = hit ? 0 : w.bodies[slot].sleep_time, with = hit ? raised_by_hit : time;
        if( w.bodies[slot].frozen || is_raised( r, slot, with ) ) {
          return;
        }
        uint32 at = slot;
        do {
          body &b = w.bodies[at];
          if( b.asleep ) { // how long it counts as slow once awake: no longer than what woke it
            b.sleep_time = r.up[at] == 0 ? time : std::fmin( b.sleep_time, time );
            if( r.up[at] == 0 ) {
              r.slots[r.count++] = at;
            }
            if( r.up[at] != 1 ) {
              if( hit ) {
                r.up[at] = 3;
              } else if( r.up[at] == 0 ) {
                r.up[at] = 2;
              }
            }
          }
          r.raised[at] = 1;
          r.with[at]   = with;
          at           = b.next_asleep;
        } while( at != slot && at != no_island );
      }

      // The islands of which a body was woken since the last search. What is awake and in none has
      // nothing to raise, and is marked so.
      inline void raise_woken( world &w, raised_bodies &r ) {
        for( uint32 k = 0; k < w.active.count; ++k ) {
          const uint32 i = w.active.slots[k];
          if( w.bodies[i].asleep ) {
            continue;
          }
          if( w.bodies[i].next_asleep == no_island ) {
            r.raised[i] = 1;
            r.with[i]   = raised_by_hit;
          } else {
            raise_island( w, r, i, false );
          }
        }
      }

      // Those that a body which was hit, not searched for yet, has a contact set aside with, and so
      // on. The other body may be gone, as move_grid wakes nothing when it removes: then its slot
      // may be another's by now, which the blow doesn't reach.
      inline void raise_neighbours( world &w, raised_bodies &r ) {
        for( uint32 k = r.done; k < r.count; ++k ) {
          const uint32 i = r.slots[k];
          for( uint32 at = w.resting.first[i]; at != no_contact && r.up[i] == 3;
               at        = next_resting( w, at, i ) ) {
            const contact_key &c          = w.resting.items[at].contact.key;
            const uint32       other      = c.a == i ? c.b : c.a;
            const uint32       generation = c.a == i ? c.generation_b : c.generation_a;
            if( w.bodies[other].generation == generation ) {
              raise_island( w, r, other, true );
            }
          }
        }
      }

      // Marks a body's contacts as given back, and adds them to `freed`.
      inline uint32 free_contacts_of( world &w, uint32 slot, uint32 *freed, uint32 count ) {
        resting_set &r = w.resting;
        for( uint32 at = r.first[slot]; at != no_contact; at = next_resting( w, at, slot ) ) {
          if( r.items[at].held ) {
            r.items[at].held = false;
            freed[count++]   = at;
          }
        }
        r.first[slot] = no_contact;
        return count;
      }

      // Takes a contact out of the list of a body that sleeps on.
      inline void unlink_resting( world &w, uint32 at, uint32 slot ) {
        uint32 *link = &w.resting.first[slot];
        while( *link != no_contact && *link != at ) {
          resting_contact &c = w.resting.items[*link];
          link               = &c.next[c.contact.key.a == slot ? 0 : 1];
        }
        if( *link == at ) {
          *link = next_resting( w, at, slot );
        }
      }

      // Gives back what the slot's last body, which is gone, still has set aside: the search that
      // would do so doesn't look at one that sleeps.
      inline void drop_contacts_of( world &w, uint32 slot ) {
        resting_set &r = w.resting;
        while( r.first[slot] != no_contact ) {
          const uint32     at    = r.first[slot];
          resting_contact &c     = r.items[at];
          const uint32     other = c.contact.key.a == slot ? c.contact.key.b : c.contact.key.a;
          r.first[slot]          = next_resting( w, at, slot );
          unlink_resting( w, at, other );
          c.held    = false;
          c.next[0] = r.spare;
          r.spare   = at;
          --r.held;
        }
      }

      // Gives back the contacts of the bodies that sleep no longer, or are gone. Scratch holds 4
      // bytes for each.
      inline void release_resting( world &w, const raised_bodies &raised, mem::arena_ref scratch ) {
        resting_set &r     = w.resting;
        const usize  mark  = scratch.pos();
        uint32      *freed = scratch.push_array<uint32>( r.held );
        uint32       count = 0;
        for( uint32 at = 0; at < w.active.count; ++at ) {
          if( !w.bodies[w.active.slots[at]].asleep ) {
            count = free_contacts_of( w, w.active.slots[at], freed, count );
          }
        }
        for( uint32 at = 0; at < raised.count; ++at ) {
          count = free_contacts_of( w, raised.slots[at], freed, count );
        }
        // only now, as a contact may be in both its bodies' lists
        for( uint32 i = 0; i < count; ++i ) {
          const contact_key &c       = r.items[freed[i]].contact.key;
          const uint32       ends[2] = { c.a, c.b };
          for( uint32 side = 0; side < 2; ++side ) {
            if( w.bodies[ends[side]].asleep && raised.up[ends[side]] == 0 ) {
              unlink_resting( w, freed[i], ends[side] );
            }
          }
        }
        for( uint32 i = 0; i < count; ++i ) {
          r.items[freed[i]].next[0] = r.spare;
          r.spare                   = freed[i];
        }
        r.held -= count;
        scratch.pop( scratch.pos() - mark );
      }

      // For move_origin: the points of a contact in the world. The rest is relative to its bodies.
      inline void shift_points( contact_manifold &m, uint32 count, const vec3 &by ) {
        for( uint32 k = 0; k < count; ++k ) {
          m.points[k].point_a += by;
          m.points[k].point_b += by;
        }
      }

      // For remove_body: wakes what the body touched when it fell asleep.
      inline void wake_resting_neighbours( world &w, body_id id ) {
        if( w.bodies[id.slot].asleep ) {
          for( uint32 at = w.resting.first[id.slot]; at != no_contact;
               at        = next_resting( w, at, id.slot ) ) {
            const contact_key &c = w.resting.items[at].contact.key;
            if( c.a == id.slot ) {
              wake_touched( w, c.b, c.generation_b );
            } else {
              wake_touched( w, c.a, c.generation_a );
            }
          }
          return;
        }
        for( uint32 i = 0; i < w.resting.count; ++i ) {
          const resting_contact &r = w.resting.items[i];
          const contact_key     &c = r.contact.key;
          if( r.held && c.a == id.slot && c.generation_a == id.generation ) {
            wake_touched( w, c.b, c.generation_b );
          }
          if( r.held && c.b == id.slot && c.generation_b == id.generation ) {
            wake_touched( w, c.a, c.generation_a );
          }
        }
      }

      // For remove_bodies: wakes what a leaving body touched and that stays.
      inline void wake_left( world &w, const contact_key &c, const uint8 *leaving ) {
        const bool a = c.generation_a == w.bodies[c.a].generation;
        const bool b = c.generation_b == w.bodies[c.b].generation;
        if( a && b && leaving[c.a] != leaving[c.b] ) {
          wake_body( w, leaving[c.a] ? c.b : c.a );
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
