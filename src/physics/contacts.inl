#pragma once
#include "helpers/contacts_helpers.inl"

namespace styx {
  namespace physics {
    inline col::slice<body_pair> find_pairs(
      world &w, fp64 reach, fp64 ahead, mem::arena_ref scratch
    ) {
      return w.broad.options.enabled ? helpers::find_kept_pairs( w, reach, ahead, scratch ) :
                                       helpers::compare_all( w, reach, ahead, scratch );
    }

    inline void find_contacts(
      world &w, col::slice<body_pair> pairs, const contact_options &o, fp64 ahead,
      mem::arena_ref scratch
    ) {
      const contact_set out = helpers::emptied( w.last_contacts );
      w.last_contacts       = w.contacts;
      w.contacts            = out;
      w.contacts.reach      = o.reach;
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
        if( c.m.count == 0 && ahead > 0 ) {
          c = helpers::coming_contact( w, p, from, o, ahead, scratch );
        }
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
