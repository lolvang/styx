#pragma once
#include "helpers/contacts_helpers.inl"
#include "helpers/resting_helpers.inl"
#include <cstring>
#include <utility>

namespace styx {
  namespace physics {
    inline col::slice<body_pair> find_pairs(
      world &w, fp64 reach, fp64 ahead, mem::arena_ref scratch, thr::worker *threads
    ) {
      return w.broad.options.enabled ?
               helpers::find_kept_pairs( w, reach, ahead, scratch, threads ) :
               helpers::compare_all( w, reach, ahead, scratch );
    }

    namespace helpers {
      // What a search of pairs reads. None of it changes meanwhile.
      struct pair_search {
        const world           *w;
        const body_parts      *pairs;
        const contact_options *o;
        fp64                   ahead;
      };

      // The first contact from `from` on that doesn't come before the pair.
      inline uint32 first_not_before( const contact_set &s, uint32 from, const body_parts &p ) {
        uint32 to = s.count;
        while( from < to ) {
          const uint32 middle = from + ( to - from ) / 2;
          if( comes_before( s.keys[middle], p ) ) {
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
        const pair_search &s, const body_parts &p, uint32 next, mem::arena_ref scratch
      ) {
        const world       &w       = *s.w;
        const contact_set &last    = w.last_contacts;
        old_contact        old     = no_old_contact;
        uint32             at      = next;
        bool               resting = false;
        if( next < last.count && continues( w, last.keys[next], p ) ) {
          old = old_at( last, next );
        } else if( w.resting.held > 0 ) {
          at = resting_contact_of( w, p );
          if( at != no_contact && continues( w, w.resting.items[at].contact.key, p ) ) {
            old     = old_of( w.resting.items[at].contact );
            resting = true;
          }
        }
        const contact_options    &o = *s.o;
        const body               &a = w.bodies[p.a], &b = w.bodies[p.b];
        const grown_pair          g = grown_to( a, b, p, o.reach );
        geometric::contact_motion motion;
        if( s.ahead > 0 ) {
          motion = motion_of( a, b, p, g, s.ahead );
        }
        const geometric::manifold_res m =
          manifold_of( g, old.history, o, s.ahead > 0 ? &motion : nullptr, scratch );
        contact_pair c      = contact_from( m, g, a, b, p, o.reach );
        const vec3   normal = m.contact.normal; // 0 when they are too far apart to meet
        if( c.key.count == 0 && s.ahead > 0 && dot( normal, normal ) > 0 ) {
          c = coming_contact( a, b, p, o, s.ahead, normal, scratch );
          if( c.key.count == 0 ) {
            c = stopping_contact( a, b, p, g, m.contact, o, s.ahead, scratch );
          }
        }
        if( c.key.count != 0 && old.key != nullptr ) {
          c.key.from         = at;
          c.key.from_resting = resting;
          match_points( c, old );
          c.sleep = *old.sleep;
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
        contact_set       *to;    // where they go, in a row
        uint32             first; // pair
        uint32             counts[pairs_a_round / pairs_at_once]; // of contacts, per piece
        uint32             starts[pairs_a_round / pairs_at_once]; // their places there
      };

      inline void search_some( void *data, uint32 from, uint32 to, thr::worker &me ) {
        search_round      &r    = **static_cast<search_round **>( data );
        const pair_search &s    = *r.search;
        const contact_set &old  = s.w->last_contacts;
        const body_parts  *some = s.pairs + r.first;
        uint32             next = first_not_before( old, 0, some[from] ), n = 0;
        for( uint32 i = from; i < to; ++i ) {
          while( next < old.count && comes_before( old.keys[next], some[i] ) ) {
            ++next;
          }
          const contact_pair c = search_pair( s, some[i], next, me.scratch );
          if( c.key.count != 0 ) {
            copy_contact( r.found[from + n++], c );
          }
        }
        r.counts[from / pairs_at_once] = n;
      }

      inline void put_in_row( void *data, uint32 from, uint32 to, thr::worker & ) {
        search_round &r = **static_cast<search_round **>( data );
        for( uint32 k = from; k < to; ++k ) {
          for( uint32 i = 0; i < r.counts[k]; ++i ) {
            put_contact( *r.to, r.starts[k] + i, r.found[k * pairs_at_once + i] );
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
        r.to             = &w.contacts;
        r.found = scratch.push_array<contact_pair>( count < pairs_a_round ? count : pairs_a_round );
        for( r.first = 0; r.first < count; r.first += pairs_a_round ) {
          const uint32 left   = count - r.first;
          const uint32 some   = left < pairs_a_round ? left : pairs_a_round;
          const uint32 pieces = ( some + pairs_at_once - 1 ) / pairs_at_once;
          thr::run_pieces( me, search_some, at, some, pairs_at_once );
          for( uint32 k = 0; k < pieces; ++k ) {
            r.starts[k] = w.contacts.count;
            w.contacts.count += r.counts[k];
          }
          thr::run_pieces( me, put_in_row, at, pieces, pieces / me.of->threads + 1 );
        }
        scratch.pop( scratch.pos() - mark );
      }

      // The contacts of the pairs, without those of which neither body moves.
      inline void search_pairs(
        world &w, col::slice<body_pair> bodies, const uint8 *up, const contact_options &o,
        fp64 ahead, mem::arena_ref scratch, thr::worker *me
      ) {
        // those that rest are left out first, as a body of several parts has many
        body_pair *moving = scratch.push_array<body_pair>( bodies.count );
        usize      many   = 0;
        for( usize i = 0; i < bodies.count; ++i ) {
          moving[many] = bodies.data[i];
          many += rests( w, up, moving[many].a, moving[many].b ) ? 0 : 1;
        }
        const col::slice<body_parts> pairs = shapes_of_pairs(
          w, col::slice<const body_pair>{ moving, many }, o.reach, ahead, scratch
        );
        const pair_search s = { &w, pairs.data, &o, ahead };
        make_room( w.contacts, w.contacts.count + uint32( pairs.count ) );
        if( me != nullptr && me->of->threads > 1 && pairs.count > pairs_at_once ) {
          search_pairs_on( *me, w, s, uint32( pairs.count ), scratch );
          return;
        }
        // both lists are sorted by slots, so they are walked side by side
        const contact_set &old  = w.last_contacts;
        uint32             next = 0;
        for( usize i = 0; i < pairs.count; ++i ) {
          const body_parts &p = pairs.data[i];
          while( next < old.count && comes_before( old.keys[next], p ) ) {
            ++next;
          }
          const contact_pair c = search_pair( s, p, next, scratch );
          if( c.key.count != 0 ) {
            if( old.count >= fetch_contacts_from && c.key.from != no_contact ) {
              fetch_ahead( w.contacts, old, next, c.key.count );
            }
            put_contact( w.contacts, w.contacts.count++, c );
          }
        }
      }

      // Whether a touch by `by` would wake the body in the slot, or those that it slept with.
      inline bool would_raise( const world &w, const raised_bodies &r, uint32 slot, uint32 by ) {
        if( is_raised( r, slot, raised_by_hit ) ) {
          return false;
        }
        const body &b = w.bodies[slot];
        return ( b.asleep || b.next_asleep != no_island ) && !b.frozen && disturbs( w, by );
      }

      // Raises the islands that something fast touches in one of the pairs. The contacts are not
      // kept, as the search afterwards has all pairs, those of what is raised too. They are only
      // computed until an island is raised, so there are few.
      inline void raise_touched(
        world &w, raised_bodies &r, const pair_search &s, col::slice<body_pair> pairs,
        mem::arena_ref scratch
      ) {
        for( usize i = 0; i < pairs.count; ++i ) {
          const body_pair p = pairs.data[i];
          const bool      a = would_raise( w, r, p.a, p.b ), b = would_raise( w, r, p.b, p.a );
          if( !( a || b ) || rests_yet( w, r.up, p.a, p.b ) ) {
            continue;
          }
          const usize                  mark   = scratch.pos();
          const col::slice<body_parts> shapes = shapes_of_pairs(
            w, col::slice<const body_pair>{ &p, 1 }, s.o->reach, s.ahead, scratch
          );
          bool touch = false;
          for( usize k = 0; k < shapes.count && !touch; ++k ) {
            const uint32 next = first_not_before( w.last_contacts, 0, shapes.data[k] );
            touch             = search_pair( s, shapes.data[k], next, scratch ).key.count != 0;
          }
          scratch.pop( scratch.pos() - mark );
          if( !touch ) {
            continue;
          }
          if( a ) {
            raise_island( w, r, p.a, true );
          }
          if( b ) {
            raise_island( w, r, p.b, true );
          }
        }
      }

      // Two sorted lists of pairs in one, without those of the first that rest yet. Scratch's last
      // block.
      inline col::slice<body_pair> merge_pairs(
        const world &w, const uint8 *up, col::slice<body_pair> pairs, col::slice<body_pair> more,
        mem::arena_ref scratch
      ) {
        const by_slots by;
        body_pair     *all = scratch.push_array<body_pair>( pairs.count + more.count );
        usize          n = 0, j = 0;
        for( usize i = 0; i < pairs.count; ++i ) {
          const body_pair p = pairs.data[i];
          while( j < more.count && by.key( more.data[j] ) < by.key( p ) ) {
            all[n++] = more.data[j++];
          }
          all[n] = p;
          n += rests_yet( w, up, p.a, p.b ) ? 0 : 1;
        }
        while( j < more.count ) {
          all[n++] = more.data[j++];
        }
        return col::slice<body_pair>{ all, n };
      }

      // Raises what wakes in this search, and returns all pairs that it then has: those given,
      // and those of what is raised.
      inline col::slice<body_pair> raise_all(
        world &w, raised_bodies &r, col::slice<body_pair> pairs, const contact_options &o,
        fp64 ahead, mem::arena_ref scratch
      ) {
        const pair_search s = { &w, nullptr, &o, ahead };
        raise_woken( w, r );
        raise_touched( w, r, s, pairs, scratch );
        // what wakes touches others, which may wake more
        while( r.done < r.count ) {
          raise_neighbours( w, r );
          const col::slice<const uint32> fresh{ r.slots + r.done, r.count - r.done };
          const col::slice<body_pair> theirs = pairs_of_raised( w, r.up, fresh, o.reach, scratch );
          pairs                              = merge_pairs( w, r.up, pairs, theirs, scratch );
          for( usize i = 0; i < fresh.count; ++i ) {
            r.up[fresh.data[i]] = 1;
          }
          r.done += uint32( fresh.count );
          raise_touched( w, r, s, theirs, scratch );
        }
        return pairs;
      }
    } // namespace helpers

    inline void find_contacts(
      world &w, col::slice<body_pair> pairs, const contact_options &o, fp64 ahead,
      mem::arena_ref scratch, thr::worker *me
    ) {
      contact_set out  = std::move( w.last_contacts );
      w.last_contacts  = std::move( w.contacts );
      w.contacts       = std::move( out );
      w.contacts.count = 0;
      w.contacts.reach = o.reach;
      w.contacts.hits.clear();
      ++w.searches;
      const usize            mark = scratch.pos();
      helpers::raised_bodies raised;
      raised.up     = helpers::moving_bodies( w, scratch );
      raised.slots  = scratch.push_array<uint32>( w.body_count );
      raised.raised = scratch.push_array_zeroed<uint8>( w.body_count );
      raised.with   = scratch.push_array<fp64>( w.body_count );
      raised.count = raised.done = 0;
      helpers::set_resting_aside( w, raised.up );
      pairs = helpers::raise_all( w, raised, pairs, o, ahead, scratch );
      helpers::search_pairs( w, pairs, raised.up, o, ahead, scratch, me );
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
