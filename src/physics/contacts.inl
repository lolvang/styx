#pragma once
#include "helpers/contacts_helpers.inl"

namespace styx {
  namespace physics {
    inline col::slice<body_pair> find_pairs( const world &w, fp64 reach, mem::arena_ref scratch ) {
      const helpers::search_bodies s     = helpers::gather_bodies( w, scratch );
      const uint32                 width = uint32( batch::helpers::lanes::width );
      helpers::search_boxes        boxes = helpers::no_boxes( s.count, scratch );
      // The list is scratch's last block all along, with room for all of the next row's pairs.
      usize      count = 0, room = s.count;
      body_pair *pairs = static_cast<body_pair *>(
        scratch.push_bytes( room * sizeof( body_pair ), alignof( body_pair ) )
      );
      for( uint32 i = 0; i < s.count; ++i ) {
        if( room < count + s.count - i ) {
          room = helpers::grow_pairs( scratch, pairs, room, count + s.count );
        }
        const batch::helpers::lanes::reg at[4] = {
          batch::helpers::lanes::set1( s.x[i] ), batch::helpers::lanes::set1( s.y[i] ),
          batch::helpers::lanes::set1( s.z[i] ), batch::helpers::lanes::set1( s.bound[i] )
        };
        const uint32 a = s.slot[i];
        for( uint32 j = i + 1; j < s.count; j += width ) {
          uint32 hits = helpers::within_reach( s, at, reach, j );
          while( hits != 0 ) {
            const uint32 k = j + uint32( col::helpers::lowest_bit( hits ) );
            const uint32 b = s.slot[k];
            hits &= hits - 1;
            if(
              helpers::may_collide( w, a, b ) &&
              helpers::boxes_meet(
                helpers::box_at( boxes, i, w.bodies[a], reach ),
                helpers::box_at( boxes, k, w.bodies[b], reach )
              )
            ) {
              pairs[count++] = body_pair{ a, b };
            }
          }
        }
      }
      scratch.resize_last( pairs, room * sizeof( body_pair ), count * sizeof( body_pair ) );
      return col::slice<body_pair>{ pairs, count };
    }

    inline void find_contacts(
      world &w, col::slice<body_pair> pairs, const contact_options &o, mem::arena_ref scratch
    ) {
      const contact_set out  = helpers::emptied( w.last_contacts );
      w.last_contacts        = w.contacts;
      w.contacts             = out;
      w.contacts.reach       = o.reach;
      ++w.searches;
      const contact_set &old = w.last_contacts;
      // both lists are sorted by slots, so they are walked side by side
      uint32 next = 0;
      for( usize i = 0; i < pairs.count; ++i ) {
        const body_pair p = pairs.data[i];
        while( next < old.count && helpers::comes_before( old.items[next], p ) ) {
          ++next;
        }
        const contact_pair *from = nullptr;
        if( next < old.count && helpers::continues( w, old.items[next], p ) ) {
          from = &old.items[next];
        }
        contact_pair c = helpers::contact_of( w, p, from, o, scratch );
        if( c.m.count == 0 ) {
          continue;
        }
        if( from != nullptr ) {
          c.from = next;
          helpers::match_points( c, *from );
        }
        helpers::add_contact( w.contacts, c );
      }
    }
  } // namespace physics
} // namespace styx
