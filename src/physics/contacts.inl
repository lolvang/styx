#pragma once
#include "helpers/contacts_helpers.inl"
#include "helpers/resting_helpers.inl"
#include <cstring>

namespace styx {
  namespace physics {
    inline col::slice<body_pair> find_pairs(
      world &w, fp64 reach, fp64 ahead, mem::arena_ref scratch
    ) {
      return w.broad.options.enabled ? helpers::find_kept_pairs( w, reach, ahead, scratch ) :
                                       helpers::compare_all( w, reach, ahead, scratch );
    }

    namespace helpers {
      // The contacts of the pairs, without those of which neither body moves.
      inline void search_pairs(
        world &w, col::slice<body_pair> pairs, const uint8 *up, const contact_options &o,
        fp64 ahead, mem::arena_ref scratch
      ) {
        const contact_set &old = w.last_contacts;
        // both lists are sorted by slots, so they are walked side by side
        uint32 next = 0;
        for( usize i = 0; i < pairs.count; ++i ) {
          const body_pair p = pairs.data[i];
          if( rests( w, up, p.a, p.b ) ) {
            continue;
          }
          while( next < old.count && comes_before( old.items[next], p ) ) {
            ++next;
          }
          const contact_pair *from = nullptr;
          uint32              at   = next;
          if( next < old.count && continues( w, old.items[next], p ) ) {
            from = &old.items[next];
          } else if( w.resting.held > 0 ) {
            at = resting_contact_of( w, p.a, p.b );
            if( at != no_contact && continues( w, w.resting.items[at].contact, p ) ) {
              from = &w.resting.items[at].contact;
            }
          }
          contact_pair c = contact_of( w, p, from, o, scratch );
          if( c.m.count == 0 && ahead > 0 ) {
            c = coming_contact( w, p, from, o, ahead, scratch );
          }
          if( c.m.count == 0 ) {
            continue;
          }
          if( from != nullptr ) {
            c.from         = at;
            c.from_resting = from != &old.items[next];
            match_points( c, *from );
            c.asleep_force  = from->asleep_force;
            c.asleep_middle = from->asleep_middle;
            c.asleep_slot   = from->asleep_slot;
          }
          add_contact( w.contacts, c );
        }
      }

      // Brings the contacts from `first` on, sorted like those before them, into their order.
      // Scratch holds them meanwhile.
      inline void merge_contacts( contact_set &s, uint32 first, mem::arena_ref scratch ) {
        const usize   mark = scratch.pos();
        uint32        b = s.count - first, a = first, to = s.count;
        contact_pair *later = scratch.push_array<contact_pair>( b );
        for( uint32 i = 0; i < b; ++i ) {
          later[i] = s.items[first + i];
        }
        while( b > 0 ) {
          const contact_pair &last = later[b - 1];
          if( a > 0 && !comes_before( s.items[a - 1], body_pair{ last.a, last.b } ) ) {
            s.items[--to] = s.items[--a];
          } else {
            s.items[--to] = last;
            --b;
          }
        }
        scratch.pop( scratch.pos() - mark );
      }
    } // namespace helpers

    inline void find_contacts(
      world &w, col::slice<body_pair> pairs, const contact_options &o, fp64 ahead,
      mem::arena_ref scratch
    ) {
      const contact_set out = helpers::emptied( w.last_contacts );
      w.last_contacts       = w.contacts;
      w.contacts            = out;
      w.contacts.reach      = o.reach;
      ++w.searches;
      const usize            mark = scratch.pos();
      helpers::raised_bodies raised;
      raised.up    = helpers::moving_bodies( w, scratch );
      raised.slots = scratch.push_array<uint32>( w.body_count );
      raised.count = raised.done = 0;
      helpers::set_resting_aside( w, raised.up );
      helpers::raise_woken( w, raised );
      helpers::search_pairs( w, pairs, raised.up, o, ahead, scratch );
      helpers::raise_touched( w, raised, 0 );
      // what wakes has contacts of its own, which may wake more
      while( raised.done < raised.count ) {
        helpers::raise_neighbours( w, raised );
        const usize                    before = scratch.pos();
        const col::slice<const uint32> fresh{
          raised.slots + raised.done, raised.count - raised.done
        };
        const uint32                found = w.contacts.count;
        const col::slice<body_pair> theirs =
          helpers::pairs_of_raised( w, raised.up, fresh, o.reach, scratch );
        helpers::search_pairs( w, theirs, raised.up, o, ahead, scratch );
        for( usize i = 0; i < fresh.count; ++i ) {
          raised.up[fresh.data[i]] = 1;
        }
        raised.done += uint32( fresh.count );
        helpers::raise_touched( w, raised, found );
        helpers::merge_contacts( w.contacts, found, scratch );
        scratch.pop( scratch.pos() - before );
      }
      helpers::release_resting( w, raised, scratch );
      for( uint32 i = 0; i < raised.count; ++i ) {
        const fp64 time = w.bodies[raised.slots[i]].sleep_time;
        helpers::wake_body( w, raised.slots[i] );
        w.bodies[raised.slots[i]].sleep_time = time;
      }
      scratch.pop( scratch.pos() - mark );
    }
  } // namespace physics
} // namespace styx
