#pragma once
#include "helpers/seams_helpers.inl"

namespace styx {
  namespace physics {
    inline uint32 drop_covered_contacts( world &w, const seam_options &o, mem::arena_ref scratch ) {
      const usize  mark  = scratch.pos();
      const uint32 count = w.contacts.count;
      uint32      *key   = scratch.push_array<uint32>( count ); // the moving body, if one is static
      uint32      *cover = scratch.push_array<uint32>( count );
      uint32      *seen  = scratch.push_array_zeroed<uint32>( count );
      uint32      *place = scratch.push_array<uint32>( w.body_count ); // among the active slots
      for( uint32 at = 0; at < w.active.count; ++at ) {
        place[w.active.slots[at]] = at;
      }
      for( uint32 i = 0; i < count; ++i ) {
        const contact_pair &c        = w.contacts.items[i];
        const bool          a_static = is_static( w.bodies[c.a] );
        const uint32        m        = a_static ? c.b : c.a;
        const bool          ground   = a_static || is_static( w.bodies[c.b] );
        const bool          asleep   = w.bodies[m].asleep;
        key[i]                       = ground && !asleep ? place[m] : algo::no_group;
        // new to a body that hasn't moved: it was covered when the body fell asleep
        const bool again = ground && asleep && c.from == no_contact;
        cover[i]         = again ? i : helpers::not_covered;
      }
      const algo::key_groups by_body =
        algo::group_by_key( col::slice<const uint32>{ key, count }, w.active.count, scratch );
      helpers::search_boxes boxes = helpers::no_boxes( w.body_count, scratch );
      for( uint32 at = 0; at < w.active.count; ++at ) {
        const uint32 m     = w.active.slots[at];
        const uint32 first = by_body.first[at], held = by_body.first[at + 1] - first;
        if( held < 2 ) {
          continue;
        }
        const col::slice<const uint32> own{ by_body.index.data + first, held };
        helpers::find_covers( w, m, own, boxes, o, cover );
        helpers::open_rings( w, m, own, cover, seen );
      }
      uint32 kept = 0;
      for( uint32 i = 0; i < count; ++i ) {
        if( cover[i] != helpers::not_covered ) {
          continue;
        }
        if( kept != i ) {
          w.contacts.items[kept] = w.contacts.items[i];
        }
        ++kept;
      }
      w.contacts.arena.pop( usize( count - kept ) * sizeof( contact_pair ) );
      w.contacts.count = kept;
      scratch.pop( scratch.pos() - mark );
      return count - kept;
    }
  } // namespace physics
} // namespace styx
