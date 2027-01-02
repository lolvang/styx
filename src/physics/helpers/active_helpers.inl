#pragma once

#include "../../algo/algo.h"
#include "world_helpers.inl"

// The slots that a step looks at (world::active), and the rings of bodies that sleep together.

namespace styx {
  namespace physics {
    namespace helpers {
      struct rising_slots {
        bool before( uint32 a, uint32 b ) const { return a < b; }
      };

      // Brings the slots into rising order: what is done to the bodies in turn, and so the result
      // to the bit, then doesn't hang on when each came in. Scratch holds 4 bytes for each new one.
      inline void sort_active( world &w, mem::arena_ref scratch ) {
        active_slots &s = w.active;
        const uint32  n = s.count - s.sorted;
        if( n == 0 ) {
          return;
        }
        const usize mark = scratch.pos();
        uint32     *late = scratch.push_array<uint32>( n );
        std::memcpy( late, s.slots + s.sorted, n * sizeof( uint32 ) );
        algo::quick_sort( late, n, rising_slots() );
        uint32 a = s.sorted, b = n, to = s.count;
        while( b > 0 ) {
          const bool old = a > 0 && s.slots[a - 1] > late[b - 1];
          s.slots[--to]  = old ? s.slots[--a] : late[--b];
        }
        s.sorted = s.count;
        scratch.pop( scratch.pos() - mark );
      }

      // Whether the next step has to look at a slot again: its body moves, or it is awake or gone
      // but still has contacts set aside, for the next search to give back.
      inline bool stays_active( const world &w, uint32 slot ) {
        const body &b = w.bodies[slot];
        return b.inverse_mass != 0 || ( !b.asleep && w.resting.first[slot] != no_contact );
      }

      // Forgets the other slots.
      inline void drop_idle( world &w ) {
        active_slots &s    = w.active;
        uint32        kept = 0, sorted = 0;
        for( uint32 at = 0; at < s.count; ++at ) {
          const uint32 i = s.slots[at];
          if( stays_active( w, i ) ) {
            s.slots[kept++] = i;
            sorted += at < s.sorted ? 1 : 0;
          } else {
            s.listed[i] = 0;
          }
        }
        s.count  = kept;
        s.sorted = sorted;
      }

      inline bool any_moves( const world &w ) {
        for( uint32 at = 0; at < w.active.count; ++at ) {
          if( w.bodies[w.active.slots[at]].inverse_mass != 0 ) {
            return true;
          }
        }
        return false;
      }

      // For a solver: has both bodies of every contact, and of every joint with a body that moves,
      // among the slots. A loop over them then meets all that it reads or writes.
      inline void list_touched( world &w, mem::arena_ref scratch ) {
        for( uint32 i = 0; i < w.contacts.count; ++i ) {
          note_active( w, w.contacts.keys[i].a );
          note_active( w, w.contacts.keys[i].b );
        }
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( j.used && ( w.bodies[j.a].inverse_mass != 0 || w.bodies[j.b].inverse_mass != 0 ) ) {
            note_active( w, j.a );
            note_active( w, j.b );
          }
        }
        sort_active( w, scratch );
      }

      // After list_touched, in rising order: all that the rest of a step may ask for by slot, so
      // that an array by slot needs to be set only for them. In a large world that mostly sleeps
      // they are few.
      inline col::slice<const uint32> listed_slots( const world &w ) {
        return { w.active.slots, w.active.count };
      }

      // A mark per slot, 0 for the listed ones and not set for the others. 1 byte per slot from
      // scratch.
      inline uint8 *clear_marks( const world &w, mem::arena_ref scratch ) {
        uint8 *marks = scratch.push_array<uint8>( w.body_count );
        for( const uint32 i : listed_slots( w ) ) {
          marks[i] = 0;
        }
        return marks;
      }

      // The listed bodies, each a set of its own, to be joined where they belong together. Flatten
      // them with listed_slots too. 4 bytes per slot from scratch.
      inline algo::disjoint_sets listed_sets( const world &w, mem::arena_ref scratch ) {
        return algo::make_disjoint_sets( w.body_count, listed_slots( w ), scratch );
      }

      inline bool both_move( const world &w, uint32 a, uint32 b ) {
        return w.bodies[a].inverse_mass != 0 && w.bodies[b].inverse_mass != 0;
      }

      // Joins two bodies' sets when both move: a static belongs to none, or the ground would make
      // one set of everything on it.
      inline void join_moving( algo::disjoint_sets &sets, const world &w, uint32 a, uint32 b ) {
        if( both_move( w, a, b ) ) {
          algo::join( sets, a, b );
        }
      }

      // The same for all the bodies that touch, in contacts with points, and for all on joints.
      inline void join_touching( algo::disjoint_sets &sets, const world &w ) {
        for( uint32 i = 0; i < w.contacts.count; ++i ) {
          const contact_key &c = w.contacts.keys[i];
          if( c.count > 0 ) {
            join_moving( sets, w, c.a, c.b );
          }
        }
      }

      inline void join_jointed( algo::disjoint_sets &sets, const world &w ) {
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( j.used ) {
            join_moving( sets, w, j.a, j.b );
          }
        }
      }

      // Per slot its island, named by the lowest one in it: the moving bodies that touch or are
      // joined, straight or through others. Set only for the listed slots. 4 bytes per slot from
      // scratch.
      inline const uint32 *find_islands( const world &w, mem::arena_ref scratch ) {
        algo::disjoint_sets islands = listed_sets( w, scratch );
        join_touching( islands, w );
        join_jointed( islands, w );
        algo::flatten( islands, listed_slots( w ) );
        return islands.root.data;
      }

      // Per slot of the whole world the lowest one it is joined to, statics too, straight or
      // through others. 4 bytes per slot from scratch.
      inline const uint32 *find_jointed( const world &w, mem::arena_ref scratch ) {
        algo::disjoint_sets joined = algo::make_disjoint_sets( w.body_count, scratch );
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          if( w.joints[i].used ) {
            algo::join( joined, w.joints[i].a, w.joints[i].b );
          }
        }
        algo::flatten( joined );
        return joined.root.data;
      }

      // The bodies on a contact, or on a joint with a body that moves, in rising order: most of a
      // step has nothing to do with the others. After list_touched, which has them all among the
      // active ones. 4 bytes for each active one from scratch.
      inline col::slice<const uint32> touched_slots( const world &w, mem::arena_ref scratch ) {
        uint32     *slots = scratch.push_array<uint32>( w.active.count + 1 );
        const usize mark  = scratch.pos();
        uint8      *on    = clear_marks( w, scratch );
        for( uint32 i = 0; i < w.contacts.count; ++i ) {
          on[w.contacts.keys[i].a] = on[w.contacts.keys[i].b] = 1;
        }
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( j.used && ( w.bodies[j.a].inverse_mass != 0 || w.bodies[j.b].inverse_mass != 0 ) ) {
            on[j.a] = on[j.b] = 1;
          }
        }
        uint32 count = 0;
        for( const uint32 i : listed_slots( w ) ) {
          slots[count] = i;
          count += on[i];
        }
        scratch.pop( scratch.pos() - mark );
        return { slots, count };
      }

      // How fast any of its points may move, m/s.
      inline fp64 speed_of( const body &b ) {
        return len( b.velocity ) + b.bound * len( b.angular_velocity );
      }

      // Whether a body that is awake wakes the sleeping ones that it touches.
      inline bool disturbs( const world &w, uint32 slot ) {
        return speed_of( w.bodies[slot] ) >= w.gentle_speed;
      }

      // Takes a body out of the ring of those it fell asleep with.
      inline void leave_island( world &w, uint32 slot ) {
        const uint32 next = w.bodies[slot].next_asleep;
        if( next == no_island ) {
          return;
        }
        uint32 before = next;
        while( w.bodies[before].next_asleep != slot ) {
          before = w.bodies[before].next_asleep;
        }
        w.bodies[before].next_asleep = next == before ? no_island : next;
        w.bodies[slot].next_asleep   = no_island;
      }

      // Takes all that are leaving, the body in `slot` among them, out of its ring in one round.
      inline void leave_island( world &w, uint32 slot, const uint8 *leaving ) {
        uint32 first = no_island, last = no_island, at = slot;
        while( at != no_island ) {
          const uint32 next        = w.bodies[at].next_asleep;
          w.bodies[at].next_asleep = no_island;
          if( !leaving[at] ) {
            if( first == no_island ) {
              first = at;
            } else {
              w.bodies[last].next_asleep = at;
            }
            last = at;
          }
          at = next == slot ? no_island : next;
        }
        if( first != last ) {
          w.bodies[last].next_asleep = first;
        }
      }

      // Wakes a body and all that it fell asleep with, and takes their ring apart.
      inline void wake_island( world &w, uint32 slot ) {
        uint32 at = slot;
        while( at != no_island ) {
          const uint32 next = w.bodies[at].next_asleep;
          if( w.bodies[at].asleep ) {
            wake_body( w, at );
          }
          w.bodies[at].next_asleep = no_island;
          at                       = next;
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
