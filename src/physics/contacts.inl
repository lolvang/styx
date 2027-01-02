#pragma once
#include "helpers/contacts_helpers.inl"
#include "helpers/resting_helpers.inl"
#include <atomic>
#include <cstring>
#include <new>
#include <utility>

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( push )
#pragma warning( disable : 4324 ) // padded for its alignment, as it should be
#endif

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
        const body_pair       *pairs;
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

      // The contacts that a pair had, sorted by their parts.
      struct old_contacts {
        col::slice<const geometric::manifold_history> histories;
        uint32                                        first; // of last_contacts, in a row
        const uint32 *resting;                               // where they lie in w.resting, or null
      };
      inline uint32 place_of( const old_contacts &old, usize k ) {
        return old.resting != nullptr ? old.resting[k] : old.first + uint32( k );
      }
      inline contact_parts parts_of( const world &w, const old_contacts &old, usize k ) {
        const uint32 place = place_of( old, k );
        return old.resting != nullptr ? parts_of( w.resting.items[place].contact ) :
                                        parts_at( w.last_contacts, place );
      }
      // Goes on from the k-th of them, which is o.
      inline void continue_from(
        contact_pair &c, const old_contacts &old, usize k, const contact_parts &o
      ) {
        c.key.from         = place_of( old, k );
        c.key.from_resting = old.resting != nullptr;
        match_points( c, o );
        c.sleep = *o.sleep;
      }

      // `next` is the first of last_contacts that doesn't come before the pair. Those set aside are
      // gathered in scratch: 4 bytes and a history for each.
      inline old_contacts old_contacts_of(
        const world &w, const body_pair &p, uint32 next, mem::arena_ref scratch
      ) {
        const contact_set &last = w.last_contacts;
        uint32             end  = next;
        while( end < last.count && continues( w, last.keys[end], p ) ) {
          ++end;
        }
        if( end > next || w.resting.held == 0 ) {
          return old_contacts{ { last.histories + next, end - next }, next, nullptr };
        }
        const col::slice<uint32>     at = resting_contacts_of( w, p, scratch );
        geometric::manifold_history *h =
          scratch.push_array<geometric::manifold_history>( at.count );
        for( usize i = 0; i < at.count; ++i ) {
          h[i] = w.resting.items[at.data[i]].contact.h;
        }
        return old_contacts{ { h, at.count }, 0, at.data };
      }

      // Continues the old contact of the same parts, if there is one. `at` goes along with the new
      // contacts, which are sorted as the old ones are.
      inline void continue_contact(
        const world &w, contact_pair &c, const old_contacts &old, usize &at
      ) {
        const body_parts p = { c.key.a, c.key.b, c.key.part_a, c.key.part_b };
        for( ; at < old.histories.count; ++at ) {
          const contact_parts o = parts_of( w, old, at );
          if( comes_before( *o.key, p ) ) {
            continue;
          }
          if( o.key->part_a == p.part_a && o.key->part_b == p.part_b ) {
            continue_from( c, old, at, o );
          }
          return;
        }
      }

      // Takes back the impulse of the points that moved on one of the bodies. With several parts
      // other ones may touch there now, at a slant to the last. In things that wedge into each
      // other, such as bowls in a pile, the impulses are large, and would throw them apart.
      inline void forget_moved( contact_pair &c, const contact_anchors &old ) {
        for( uint32 k = 0; k < c.key.count; ++k ) {
          const uint8 from = c.key.from_point[k];
          if( from == no_point ) {
            continue;
          }
          const fp64 on_a = len( old.local_a[from] - c.anchors.local_a[k] );
          const fp64 on_b = len( old.local_b[from] - c.anchors.local_b[k] );
          if( std::fmax( on_a, on_b ) > linear_slop ) {
            c.impulse.normal[k] = 0;
          }
        }
      }

      // The same for bodies of several parts: each contact continues the old one whose normal, as B
      // has it, is nearest, as which parts a contact names changes from step to step.
      inline void continue_merged(
        const world &w, contact_pair *found, usize count, const old_contacts &old,
        mem::arena_ref scratch
      ) {
        const usize mark  = scratch.pos();
        uint8      *taken = scratch.push_array_zeroed<uint8>( old.histories.count );
        for( usize i = 0; i < count; ++i ) {
          contact_pair &c    = found[i];
          usize         best = old.histories.count;
          fp64          most = geometric::helpers::goes_on;
          for( usize k = 0; k < old.histories.count; ++k ) {
            const fp64 along = dot( parts_of( w, old, k ).anchors->normal_b, c.anchors.normal_b );
            if( !taken[k] && along > most ) {
              most = along;
              best = k;
            }
          }
          if( best < old.histories.count ) {
            const contact_parts o = parts_of( w, old, best );
            taken[best]           = 1;
            continue_from( c, old, best, o );
            forget_moved( c, *o.anchors );
          }
        }
        scratch.pop( scratch.pos() - mark );
      }

      // A contact that comes about in the step, or in case one of its bodies is stopped, of two
      // parts that don't touch yet; without points when there is none.
      inline contact_pair ahead_contact(
        const pair_search &s, const body_pair &p, const grown_pair &g,
        const geometric::contact_res &from, mem::arena_ref scratch
      ) {
        const body      &a = s.w->bodies[p.a], &b = s.w->bodies[p.b];
        const body_parts parts = { p.a, p.b, from.part_a, from.part_b };
        contact_pair     c     = coming_contact( a, b, parts, *s.o, s.ahead, from.normal, scratch );
        if( c.key.count == 0 ) {
          c = stopping_contact( a, b, parts, g, from, *s.o, s.ahead, scratch );
        }
        return c;
      }

      // The contact as a manifold of the grown shapes.
      inline void put_grown( geometric::manifold_res &m, const contact_pair &c, fp64 by ) {
        m.normal         = c.m.normal;
        m.count          = c.key.count;
        m.contact.normal = c.m.normal;
        m.found_offset   = vec3( 0, 0, 0 );
        m.found_turn     = quat::identity();
        for( uint32 k = 0; k < m.count; ++k ) {
          m.points[k]         = c.m.points[k];
          m.points[k].point_a = m.points[k].point_a - m.normal * ( by / 2 );
          m.points[k].point_b = m.points[k].point_b + m.normal * ( by / 2 );
          m.points[k].distance -= by;
        }
      }

      // Takes out the points that are further apart than the reach, which contact_from would.
      inline void drop_apart( geometric::manifold_res &m, fp64 reach ) {
        uint32 kept = 0;
        for( uint32 k = 0; k < m.count; ++k ) {
          if( m.points[k].distance <= reach ) {
            m.points[kept++] = m.points[k];
          }
        }
        m.count = kept;
      }

      // The contacts of two bodies of which one or both have several parts: one for each normal
      // along which any of their parts touch, or are about to.
      inline col::slice<contact_pair> search_parts(
        const pair_search &s, const body_pair &p, const grown_pair &g, const old_contacts &old,
        const geometric::contact_motion *motion, mem::arena_ref scratch
      ) {
        const body                                 &a = s.w->bodies[p.a], &b = s.w->bodies[p.b];
        const contact_options                      &o   = *s.o;
        const geometric::merge_options             &how = merging( o );
        const bool                                  cap = o.kind == manifold_kind_cap;
        const geometric::helpers::manifold_question q =
          { &g.a,
            &g.b,
            contact_margin,
            vec3( 0, 0, 0 ),
            old.histories,
            cap ? nullptr : &o.face,
            cap ? &o.cap : nullptr,
            motion };
        const geometric::helpers::found_manifolds m =
          geometric::helpers::manifolds_to_merge( q, how, scratch );
        usize n = 0, coming = 0;
        for( usize i = 0; i < m.count; ++i ) {
          geometric::manifold_res &r      = m.list[i];
          const vec3               normal = r.contact.normal; // 0 when too far apart to meet
          if( r.count == 0 && dot( normal, normal ) > 0 ) {
            put_grown( r, ahead_contact( s, p, g, r.contact, scratch ), g.by );
            coming += r.count > 0 ? 1 : 0;
          } else {
            drop_apart( r, o.reach - g.by );
          }
          if( r.count > 0 && n != i ) {
            m.list[n] = r;
          }
          n += r.count > 0 ? 1 : 0;
        }
        if( coming > 0 ) {
          n =
            geometric::helpers::drop_unneeded( g.a, g.b, contact_margin, how, m.list, n, scratch );
        }
        if( !m.merged ) {
          n = geometric::helpers::merge_manifolds(
            g.a, g.b, contact_margin, how, m.list, n, old.histories, scratch
          );
        }
        contact_pair *found = scratch.push_array<contact_pair>( n );
        for( usize i = 0; i < n; ++i ) {
          new( found + i ) contact_pair( contact_from( m.list[i], g, a, b, p, 1e300 ) );
          if( coming > 0 ) {
            found[i].h.count = 0; // the next search starts anew
          }
        }
        continue_merged( *s.w, found, n, old, scratch );
        return col::slice<contact_pair>{ found, n };
      }

      // The contacts of one pair, sorted by their parts. `next` goes along the last contacts: the
      // first that doesn't come before the pair. Scratch's last block, with others before it.
      inline col::slice<contact_pair> search_pair(
        const pair_search &s, const body_pair &p, uint32 next, mem::arena_ref scratch
      ) {
        const world              &w = *s.w;
        const contact_options    &o = *s.o;
        const body               &a = w.bodies[p.a], &b = w.bodies[p.b];
        const old_contacts        old = old_contacts_of( w, p, next, scratch );
        const grown_pair          g   = grown_to( a, b, o.reach );
        geometric::contact_motion motion;
        if( s.ahead > 0 ) {
          motion = motion_of( a, b, g, s.ahead );
        }
        const geometric::contact_motion *how = s.ahead > 0 ? &motion : nullptr;
        if( merging( o ).enabled && ( is_combined( a.core ) || is_combined( b.core ) ) ) {
          return search_parts( s, p, g, old, how, scratch );
        }
        const col::slice<geometric::manifold_res> m =
          manifolds_of( g, old.histories, o, how, scratch );
        contact_pair *found = scratch.push_array<contact_pair>( m.count );
        usize         n = 0, at = 0;
        for( usize i = 0; i < m.count; ++i ) {
          const geometric::contact_res &from = m.data[i].contact;
          contact_pair                 &c =
            *new( found + n ) contact_pair( contact_from( m.data[i], g, a, b, p, o.reach ) );
          const vec3 normal = from.normal; // 0 when they are too far apart to meet
          if( c.key.count == 0 && s.ahead > 0 && dot( normal, normal ) > 0 ) {
            c = ahead_contact( s, p, g, from, scratch );
          }
          if( c.key.count != 0 ) {
            continue_contact( w, c, old, at );
            ++n;
          }
        }
        return col::slice<contact_pair>{ found, n };
      }

      // What a pool's threads search at a time weighs this much, a pair of convex bodies being 1.
      constexpr uint32 piece_weight = 16;
      // As many pairs and pieces are searched before the contacts found are put in a row.
      constexpr uint32 pairs_a_round = 2048, pieces_a_round = 512;
      constexpr uint32 chunk_room = 4; // contacts
      constexpr uint32 no_chunk   = 0xFFFFFFFFu;

      // About how long the search of a pair takes, by the parts that may touch.
      inline uint32 weight_of( const world &w, const body_pair &p ) {
        return part_count( w.bodies[p.a].core ) + part_count( w.bodies[p.b].core ) - 1;
      }

      // Two bodies can have any number of contacts, so what the pieces find lies in chunks, which
      // they take one at a time. When there are none left a piece only counts, and is searched
      // again.
      struct search_round {
        const pair_search *search;
        contact_set       *to;     // where the contacts go, in a row
        contact_pair      *found;  // chunk_room for each chunk
        uint32            *later;  // for each chunk the one that goes on
        uint32             chunks; // that there are
        // In a line of its own: all threads read those above for every contact, and each chunk
        // that is taken changes this.
        alignas( 64 ) std::atomic<uint32> taken;
        // Where the pieces' pairs end, from the first's start.
        alignas( 64 ) uint32 ends[pieces_a_round + 1];
        uint32 todo[pieces_a_round];   // pieces to search, or to put in the row
        uint32 chunk[pieces_a_round];  // each piece's first
        uint32 counts[pieces_a_round]; // of contacts, per piece
        uint32 starts[pieces_a_round]; // their places there
        bool   missed[pieces_a_round]; // had no room for all
      };

      // A piece's n-th contact, which lies in `chunk`.
      inline contact_parts found_at( const search_round &r, uint32 chunk, uint32 n ) {
        return parts_of( r.found[usize( chunk ) * chunk_room + n % chunk_room] );
      }

      inline void search_piece( search_round &r, uint32 piece, mem::arena_ref scratch ) {
        const pair_search &s    = *r.search;
        const contact_set &old  = s.w->last_contacts;
        const uint32       from = r.ends[piece], to = r.ends[piece + 1];
        const body_parts   first = { s.pairs[from].a, s.pairs[from].b, 0, 0 };
        uint32             next = first_not_before( old, 0, first ), chunk = no_chunk, n = 0;
        bool               missed = false; // kept here, as the other pieces' lie beside it
        for( uint32 i = from; i < to; ++i ) {
          const body_parts p = { s.pairs[i].a, s.pairs[i].b, 0, 0 };
          while( next < old.count && comes_before( old.keys[next], p ) ) {
            ++next;
          }
          const usize                    mark = scratch.pos();
          const col::slice<contact_pair> c    = search_pair( s, s.pairs[i], next, scratch );
          for( usize k = 0; k < c.count; ++k, ++n ) {
            if( n % chunk_room == 0 && !missed ) {
              const uint32 more = r.taken.fetch_add( 1, std::memory_order_relaxed );
              missed            = more >= r.chunks;
              ( n == 0 ? r.chunk[piece] : r.later[chunk] ) = more;
              chunk                                        = more;
            }
            if( !missed ) {
              copy_contact( found_at( r, chunk, n ), parts_of( c.data[k] ) );
            }
          }
          scratch.pop( scratch.pos() - mark );
        }
        r.counts[piece] = n;
        r.missed[piece] = missed;
      }

      inline void search_some( void *data, uint32 from, uint32 to, thr::worker &me ) {
        search_round &r = **static_cast<search_round **>( data );
        for( uint32 k = from; k < to; ++k ) {
          search_piece( r, r.todo[k], me.scratch );
        }
      }

      inline void put_in_row( void *data, uint32 from, uint32 to, thr::worker & ) {
        search_round &r = **static_cast<search_round **>( data );
        for( uint32 k = from; k < to; ++k ) {
          const uint32 piece = r.todo[k];
          uint32       chunk = r.chunk[piece];
          for( uint32 i = 0; i < r.counts[piece] && !r.missed[piece]; ++i ) {
            chunk = i > 0 && i % chunk_room == 0 ? r.later[chunk] : chunk;
            copy_contact( parts_at( *r.to, r.starts[piece] + i ), found_at( r, chunk, i ) );
          }
        }
      }

      inline void make_chunks( search_round &r, uint32 chunks, mem::arena_ref scratch ) {
        r.chunks = chunks;
        r.found  = scratch.push_array<contact_pair>( usize( chunks ) * chunk_room );
        r.later  = scratch.push_array<uint32>( chunks );
      }

      // Cuts the pairs from `first` on into the pieces of a round. How many pieces.
      inline uint32 cut_round( search_round &r, const world &w, uint32 first, uint32 count ) {
        const uint32 end    = count - first < pairs_a_round ? count : first + pairs_a_round;
        uint32       pieces = 0;
        r.ends[0]           = first;
        for( uint32 i = first; i < end && pieces < pieces_a_round; ) {
          uint32 weight = 0;
          while( i < end && weight < piece_weight ) {
            weight += weight_of( w, r.search->pairs[i++] );
          }
          r.todo[pieces]   = pieces;
          r.ends[++pieces] = i;
        }
        return pieces;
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
        // for as many contacts as pairs, or about twice what the last search found, and a chunk for
        // each piece that isn't full
        const uint64 last  = 2 * uint64( w.last_contacts.count );
        const uint64 most  = last > count ? last : count;
        const uint64 round = count > pairs_a_round ? most * pairs_a_round / count : most;
        make_chunks( r, uint32( round / chunk_room ) + pieces_a_round / 4, scratch );
        for( uint32 first = 0; first < count; ) {
          const uint32 pieces = cut_round( r, w, first, count );
          first               = r.ends[pieces];
          uint32 many         = pieces;
          bool   placed       = false;
          while( many > 0 ) {
            r.taken.store( 0, std::memory_order_relaxed );
            thr::run_pieces( me, search_some, at, many, 1 );
            if( !placed ) { // the missed ones are counted too
              uint32 all = w.contacts.count;
              for( uint32 k = 0; k < pieces; ++k ) {
                r.starts[k] = all;
                all += r.counts[k];
              }
              make_room( w.contacts, all );
              w.contacts.count = all;
              placed           = true;
            }
            thr::run_pieces( me, put_in_row, at, many, many / me.of->threads + 1 );
            uint32 again = 0, chunks = 0;
            for( uint32 k = 0; k < many; ++k ) {
              const uint32 piece = r.todo[k];
              if( r.missed[piece] ) {
                r.todo[again++] = piece;
                chunks += r.counts[piece] / chunk_room + 1;
              }
            }
            many = again;
            if( chunks > r.chunks ) { // for all of them this time
              scratch.pop( scratch.pos() - mark );
              make_chunks( r, chunks, scratch );
            }
          }
        }
        scratch.pop( scratch.pos() - mark );
      }

      // The contacts of the pairs, without those of which neither body moves.
      inline void search_pairs(
        world &w, col::slice<body_pair> bodies, const uint8 *up, const contact_options &o,
        fp64 ahead, mem::arena_ref scratch, thr::worker *me
      ) {
        body_pair *pairs = scratch.push_array<body_pair>( bodies.count );
        uint32     count = 0;
        for( usize i = 0; i < bodies.count; ++i ) {
          pairs[count] = bodies.data[i];
          count += rests( w, up, pairs[count].a, pairs[count].b ) ? 0 : 1;
        }
        uint64 weight = 0;
        for( uint32 i = 0; i < count && weight <= piece_weight; ++i ) {
          weight += weight_of( w, pairs[i] );
        }
        const pair_search s = { &w, pairs, &o, ahead };
        make_room( w.contacts, w.contacts.count + count );
        if( me != nullptr && me->of->threads > 1 && weight > piece_weight ) {
          search_pairs_on( *me, w, s, count, scratch );
          return;
        }
        // both lists are sorted by slots, so they are walked side by side
        const contact_set &old  = w.last_contacts;
        uint32             next = 0;
        for( uint32 i = 0; i < count; ++i ) {
          const body_parts p = { pairs[i].a, pairs[i].b, 0, 0 };
          while( next < old.count && comes_before( old.keys[next], p ) ) {
            ++next;
          }
          const usize                    mark = scratch.pos();
          const col::slice<contact_pair> c    = search_pair( s, pairs[i], next, scratch );
          make_room( w.contacts, w.contacts.count + uint32( c.count ) );
          for( usize k = 0; k < c.count; ++k ) {
            const contact_key &key = c.data[k].key;
            if( old.count >= fetch_contacts_from && key.from != no_contact ) {
              fetch_ahead( w.contacts, old, key.from_resting ? next : key.from, key.count );
            }
            copy_contact( parts_at( w.contacts, w.contacts.count++ ), parts_of( c.data[k] ) );
          }
          scratch.pop( scratch.pos() - mark );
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
      // computed until an island is raised, so there are few. Those found not to touch are searched
      // again too: the list of pairs is the caller's, and copying it costs more.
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
          const usize  mark  = scratch.pos();
          const uint32 next  = first_not_before( w.last_contacts, 0, body_parts{ p.a, p.b, 0, 0 } );
          const bool   touch = search_pair( s, p, next, scratch ).count != 0;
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
      const contact_options  how  = helpers::options_for_grown( o );
      helpers::raised_bodies raised;
      raised.up     = helpers::moving_bodies( w, scratch );
      raised.slots  = scratch.push_array<uint32>( w.body_count );
      raised.raised = scratch.push_array_zeroed<uint8>( w.body_count );
      raised.with   = scratch.push_array<fp64>( w.body_count );
      raised.count = raised.done = 0;
      helpers::set_resting_aside( w, raised.up );
      pairs = helpers::raise_all( w, raised, pairs, how, ahead, scratch );
      helpers::search_pairs( w, pairs, raised.up, how, ahead, scratch, me );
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

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( pop )
#endif
