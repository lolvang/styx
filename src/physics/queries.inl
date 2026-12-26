#pragma once
#include "helpers/queries_helpers.inl"

namespace styx {
  namespace physics {
    inline col::slice<uint32> find_near(
      const world &w, const geometric::shape &s, fp64 reach, const body_filter &f,
      mem::arena_ref arena
    ) {
      const helpers::search_shape q = helpers::searched( s, reach );
      col::slice<uint32>          found{ nullptr, 0 };
      for( uint32 i = 0; i < w.body_count; ++i ) {
        const body &b = w.bodies[i];
        if( helpers::may_reach( q, b, i, f ) ) {
          helpers::add_slot( found, i, arena );
        }
      }
      return found;
    }

    inline col::slice<uint32> find_within(
      const world &w, const geometric::shape &s, fp64 reach, const body_filter &f,
      mem::arena_ref arena
    ) {
      const helpers::search_shape q = helpers::searched( s, reach );
      col::slice<uint32>          found{ nullptr, 0 };
      for( uint32 i = 0; i < w.body_count; ++i ) {
        const body &b = w.bodies[i];
        if( !helpers::may_reach( q, b, i, f ) ) {
          continue;
        }
        const geometric::shape there = shape_of( b );
        const bool             in = reach > 0 ? geometric::distance( s, there ).distance <= reach :
                                                geometric::gjk_intersect( s, there );
        if( in ) {
          helpers::add_slot( found, i, arena );
        }
      }
      return found;
    }

    inline closest_body find_closest(
      const world &w, const geometric::shape &s, fp64 reach, const body_filter &f
    ) {
      helpers::search_shape q = helpers::searched( s, reach );
      closest_body          best;
      best.slot = no_body;
      best.d    = geometric::distance_res{};
      for( uint32 i = 0; i < w.body_count; ++i ) {
        const body &b = w.bodies[i];
        if( !helpers::may_reach( q, b, i, f ) ) {
          continue;
        }
        const geometric::distance_res d = geometric::distance( s, shape_of( b ) );
        if( d.distance > reach || !helpers::is_closer( d, best ) ) {
          continue;
        }
        best.slot = i;
        best.d    = d;
        if( d.status == geometric::gjk_deep ) {
          break;
        }
        // Only what may come closer is looked at from here on. The slop is far above the rounding
        // of the bounds.
        const fp64 closer = std::fmax( d.distance, 0.0 ) + linear_slop;
        if( closer < q.reach ) {
          q = helpers::searched( s, closer );
        }
      }
      return best;
    }

    inline col::slice<body_pair> find_pairs_of(
      const world &w, body_id id, fp64 reach, mem::arena_ref arena
    ) {
      col::slice<body_pair> pairs{ nullptr, 0 };
      const body           *m = find_body( w, id );
      if( m == nullptr ) {
        return pairs;
      }
      const helpers::axis_box box = helpers::box_of( *m, reach );
      for( uint32 i = 0; i < w.body_count; ++i ) {
        const body &b = w.bodies[i];
        if(
          i == id.slot || !b.used ||
          !helpers::spheres_meet( m->position - b.position, m->bound, b.bound, reach )
        ) {
          continue;
        }
        const body_pair p = i < id.slot ? body_pair{ i, id.slot } : body_pair{ id.slot, i };
        if(
          helpers::may_collide( w, p.a, p.b ) &&
          helpers::boxes_meet( box, helpers::box_of( b, reach ) )
        ) {
          body_pair *place = arena.push_array<body_pair>( 1 );
          *place           = p;
          pairs.data       = pairs.count == 0 ? place : pairs.data;
          ++pairs.count;
        }
      }
      return pairs;
    }

    inline col::slice<contact_pair> find_contacts_of(
      const world &w, body_id id, const contact_options &o, mem::arena_ref memory,
      mem::arena_ref scratch
    ) {
      const usize                 mark  = scratch.pos();
      const col::slice<body_pair> pairs = find_pairs_of( w, id, o.reach, scratch );
      contact_set                 found{ nullptr, 0, o.reach, memory };
      for( usize i = 0; i < pairs.count; ++i ) {
        const contact_pair c = helpers::contact_of( w, pairs.data[i], nullptr, o, scratch );
        if( c.m.count > 0 ) {
          helpers::add_contact( found, c );
        }
      }
      scratch.pop( scratch.pos() - mark );
      return col::slice<contact_pair>{ found.items, found.count };
    }
  } // namespace physics
} // namespace styx
