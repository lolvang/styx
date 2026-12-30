#pragma once
#include "helpers/queries_helpers.inl"

namespace styx {
  namespace physics {
    inline col::slice<uint32> find_near(
      const world &w, const geometric::shape &s, fp64 reach, const body_filter &f,
      mem::arena_ref arena
    ) {
      return helpers::slots_reached(
        helpers::search_in( w ), helpers::searched( s, reach ), f, arena
      );
    }

    inline col::slice<uint32> find_within(
      const world &w, const geometric::shape &s, fp64 reach, const body_filter &f,
      mem::arena_ref arena
    ) {
      return helpers::all_within( helpers::search_in( w ), s, reach, f, arena );
    }

    inline closest_body find_closest(
      const world &w, const geometric::shape &s, fp64 reach, const body_filter &f
    ) {
      return helpers::closest_in( helpers::search_in( w ), s, reach, f );
    }

    inline ray_body cast_ray(
      const world &w, const vec3 &from, const vec3 &move, const body_filter &f
    ) {
      return helpers::first_on_ray( helpers::search_in( w ), from, move, f );
    }

    inline cast_body cast_shape(
      const world &w, const geometric::shape &s, const geometric::shape_motion &m,
      const body_filter &f, const geometric::cast_options &o
    ) {
      return helpers::first_in_way( helpers::search_in( w ), s, m, f, o );
    }

    inline col::slice<uint32> find_near(
      const still_world &w, const geometric::shape &s, fp64 reach, const body_filter &f,
      mem::arena_ref arena
    ) {
      return helpers::slots_reached(
        helpers::search_in( w ), helpers::searched( s, reach ), f, arena
      );
    }

    inline col::slice<uint32> find_within(
      const still_world &w, const geometric::shape &s, fp64 reach, const body_filter &f,
      mem::arena_ref arena
    ) {
      return helpers::all_within( helpers::search_in( w ), s, reach, f, arena );
    }

    inline closest_body find_closest(
      const still_world &w, const geometric::shape &s, fp64 reach, const body_filter &f
    ) {
      return helpers::closest_in( helpers::search_in( w ), s, reach, f );
    }

    inline ray_body cast_ray(
      const still_world &w, const vec3 &from, const vec3 &move, const body_filter &f
    ) {
      return helpers::first_on_ray( helpers::search_in( w ), from, move, f );
    }

    inline cast_body cast_shape(
      const still_world &w, const geometric::shape &s, const geometric::shape_motion &m,
      const body_filter &f, const geometric::cast_options &o
    ) {
      return helpers::first_in_way( helpers::search_in( w ), s, m, f, o );
    }

    inline col::slice<body_pair> find_pairs_of(
      const world &w, body_id id, fp64 reach, mem::arena_ref arena
    ) {
      const body *m = find_body( w, id );
      if( m == nullptr ) {
        return col::slice<body_pair>{ nullptr, 0 };
      }
      const helpers::search_shape q = helpers::searched( *m, reach );
      body_filter                 f;
      f.except = id.slot;
      const col::slice<uint32> found =
        helpers::slots_reached( helpers::search_in( w ), q, f, arena );
      usize count = 0;
      for( usize i = 0; i < found.count; ++i ) {
        const uint32 slot = found.data[i];
        if( helpers::may_collide( w, id.slot, slot ) ) {
          found.data[count++] = slot;
        }
      }
      // each slot becomes a pair: they are moved to the end of the pairs' memory, and the pairs
      // written from its beginning never pass them
      arena.pop( ( found.count - count ) * sizeof( uint32 ) );
      if( count == 0 ) {
        return col::slice<body_pair>{ nullptr, 0 };
      }
      arena.push_array<uint32>( count );
      std::memmove( found.data + count, found.data, count * sizeof( uint32 ) );
      body_pair *pairs = reinterpret_cast<body_pair *>( found.data );
      for( usize i = 0; i < count; ++i ) {
        const uint32 other = found.data[count + i];
        pairs[i] = other < id.slot ? body_pair{ other, id.slot } : body_pair{ id.slot, other };
      }
      return col::slice<body_pair>{ pairs, count };
    }

    inline col::slice<contact_pair> find_contacts_of(
      const world &w, body_id id, const contact_options &o, mem::arena_ref memory,
      mem::arena_ref scratch
    ) {
      const usize                 mark  = scratch.pos();
      const col::slice<body_pair> pairs = find_pairs_of( w, id, o.reach, scratch );
      col::slice<contact_pair>    found{ nullptr, 0 };
      for( usize i = 0; i < pairs.count; ++i ) {
        const usize                    before = scratch.pos();
        const col::slice<contact_pair> of_pair =
          helpers::contacts_between( w, pairs.data[i], o, scratch );
        for( usize k = 0; k < of_pair.count; ++k ) {
          contact_pair *added = memory.push( of_pair.data[k] );
          found.data          = found.count++ == 0 ? added : found.data;
        }
        scratch.pop( scratch.pos() - before );
      }
      scratch.pop( scratch.pos() - mark );
      return found;
    }
  } // namespace physics
} // namespace styx
