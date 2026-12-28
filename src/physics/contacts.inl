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
      // What a search of pairs reads. None of it changes meanwhile.
      struct pair_search {
        const world           *w;
        const body_pair       *pairs;
        const uint8           *up;
        const contact_options *o;
        fp64                   ahead;
      };

      // The first contact from `from` on that doesn't come before the pair.
      inline uint32 first_not_before( const contact_set &s, uint32 from, body_pair p ) {
        uint32 to = s.count;
        while( from < to ) {
          const uint32 middle = from + ( to - from ) / 2;
          if( comes_before( s.items[middle], p ) ) {
            from = middle + 1;
          } else {
            to = middle;
          }
        }
        return from;
      }

      // The contact of one pair, without points when they have none. `next` goes along the last
      // contacts: the first that doesn't come before the pair.
      inline contact_pair search_pair(
        const pair_search &s, body_pair p, uint32 next, mem::arena_ref scratch
      ) {
        const world        &w    = *s.w;
        const contact_set  &old  = w.last_contacts;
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
        contact_pair c = contact_of( w, p, from, *s.o, scratch );
        if( c.m.count == 0 && s.ahead > 0 ) {
          c = coming_contact( w, p, from, *s.o, s.ahead, scratch );
        }
        if( c.m.count != 0 && from != nullptr ) {
          c.from         = at;
          c.from_resting = from != old.items + next;
          match_points( c, *from );
          c.asleep_force  = from->asleep_force;
          c.asleep_middle = from->asleep_middle;
          c.asleep_slot   = from->asleep_slot;
        }
        return c;
      }

      // How many pairs a thread takes at a time, and all threads together before their contacts
      // are put in a row.
      constexpr uint32 pairs_at_once = 16, pairs_a_round = 2048;

      // One round of a search on several threads.
      struct search_round {
        const pair_search *search;
        contact_pair      *found; // the contacts of each piece, from its first pair's place on
        contact_pair      *row;   // where they go
        uint32             first; // pair
        uint32             counts[pairs_a_round / pairs_at_once]; // of contacts, per piece
        uint32             starts[pairs_a_round / pairs_at_once]; // in the row
      };

      inline void search_some( void *data, uint32 from, uint32 to, thr::worker &me ) {
        search_round      &r    = **static_cast<search_round **>( data );
        const pair_search &s    = *r.search;
        const contact_set &old  = s.w->last_contacts;
        const body_pair   *some = s.pairs + r.first;
        uint32             next = first_not_before( old, 0, some[from] ), n = 0;
        for( uint32 i = from; i < to; ++i ) {
          if( rests( *s.w, s.up, some[i].a, some[i].b ) ) {
            continue;
          }
          while( next < old.count && comes_before( old.items[next], some[i] ) ) {
            ++next;
          }
          const contact_pair c = search_pair( s, some[i], next, me.scratch );
          if( c.m.count != 0 ) {
            new( r.found + from + n++ ) contact_pair( c );
          }
        }
        r.counts[from / pairs_at_once] = n;
      }

      inline void put_in_row( void *data, uint32 from, uint32 to, thr::worker & ) {
        search_round &r = **static_cast<search_round **>( data );
        for( uint32 k = from; k < to; ++k ) {
          for( uint32 i = 0; i < r.counts[k]; ++i ) {
            new( r.row + r.starts[k] + i ) contact_pair( r.found[k * pairs_at_once + i] );
          }
        }
      }

      // The same as search_pairs, on the threads of the pool that `me` is one of.
      inline void search_pairs_on(
        thr::worker &me, world &w, const pair_search &s, uint32 count, mem::arena_ref scratch
      ) {
        const usize   mark = scratch.pos();
        search_round  r;
        search_round *at = &r;
        r.search         = &s;
        r.found = scratch.push_array<contact_pair>( count < pairs_a_round ? count : pairs_a_round );
        for( r.first = 0; r.first < count; r.first += pairs_a_round ) {
          const uint32 left   = count - r.first;
          const uint32 some   = left < pairs_a_round ? left : pairs_a_round;
          const uint32 pieces = ( some + pairs_at_once - 1 ) / pairs_at_once;
          thr::run_pieces( me, search_some, at, some, pairs_at_once );
          uint32 total = 0;
          for( uint32 k = 0; k < pieces; ++k ) {
            r.starts[k] = total;
            total += r.counts[k];
          }
          r.row = add_room( w.contacts, total );
          thr::run_pieces( me, put_in_row, at, pieces, pieces / me.of->threads + 1 );
        }
        scratch.pop( scratch.pos() - mark );
      }

      // The contacts of the pairs, without those of which neither body moves.
      inline void search_pairs(
        world &w, col::slice<body_pair> pairs, const uint8 *up, const contact_options &o,
        fp64 ahead, mem::arena_ref scratch, thr::worker *me
      ) {
        const pair_search s = { &w, pairs.data, up, &o, ahead };
        if( me != nullptr && me->of->threads > 1 && pairs.count > pairs_at_once ) {
          search_pairs_on( *me, w, s, uint32( pairs.count ), scratch );
          return;
        }
        // both lists are sorted by slots, so they are walked side by side
        const contact_set &old  = w.last_contacts;
        uint32             next = 0;
        for( usize i = 0; i < pairs.count; ++i ) {
          const body_pair p = pairs.data[i];
          if( rests( w, up, p.a, p.b ) ) {
            continue;
          }
          while( next < old.count && comes_before( old.items[next], p ) ) {
            ++next;
          }
          const contact_pair c = search_pair( s, p, next, scratch );
          if( c.m.count != 0 ) {
            add_contact( w.contacts, c );
          }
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
      mem::arena_ref scratch, thr::worker *me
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
      helpers::search_pairs( w, pairs, raised.up, o, ahead, scratch, me );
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
        helpers::search_pairs( w, theirs, raised.up, o, ahead, scratch, me );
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
