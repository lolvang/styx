#pragma once
#include "helpers/queries_helpers.inl"

namespace styx {
  namespace physics {
    inline col::slice<uint32> find_near(
      const world &w, const geometric::shape &s, fp64 reach, const body_filter &f,
      mem::arena_ref arena
    ) {
      return helpers::slots_reached( w, helpers::searched( s, reach ), f, arena );
    }

    inline col::slice<uint32> find_within(
      const world &w, const geometric::shape &s, fp64 reach, const body_filter &f,
      mem::arena_ref arena
    ) {
      const col::slice<uint32> close = find_near( w, s, reach, f, arena );
      usize                    count = 0;
      for( usize i = 0; i < close.count; ++i ) {
        const uint32 slot = close.data[i];
        if( helpers::is_within( s, w.bodies[slot], std::fmax( reach, 0.0 ), arena ) ) {
          close.data[count++] = slot;
        }
      }
      arena.pop( ( close.count - count ) * sizeof( uint32 ) );
      return col::slice<uint32>{ close.data, count };
    }

    inline closest_body find_closest(
      const world &w, const geometric::shape &s, fp64 reach, const body_filter &f
    ) {
      helpers::search_shape q = helpers::searched( s, reach );
      closest_body          best;
      best.slot = no_body;
      best.part = 0;
      best.d    = geometric::distance_res{};
      if( w.broad.options.enabled ) {
        const geometric::axis_boxf at = geometric::rounded_out( helpers::box_of( s, 0 ) );
        for( uint32 tree = 0; tree < 2; ++tree ) {
          const uint32 kind = tree == 0 ? body_kinds_static : body_kinds_moving;
          const uint32 root = w.broad.trees.tree[tree].root;
          if( ( f.kinds & kind ) != 0 && root != geometric::no_box ) {
            helpers::find_closest_in_node( w, root, reach, f, at, q, best );
          }
        }
        return best;
      }
      for( uint32 i = 0; i < w.body_count; ++i ) {
        helpers::try_closest( w, i, reach, f, q, best );
      }
      return best;
    }

    inline ray_body cast_ray(
      const world &w, const vec3 &from, const vec3 &move, const body_filter &f
    ) {
      ray_body best;
      best.slot = no_body;
      best.part = 0;
      best.hit  = geometric::ray_res{ geometric::cast_missed, 1, from + move, vec3( 0, 0, 0 ) };
      if( w.broad.options.enabled ) {
        const geometric::box_trees &trees = w.broad.trees;
        // more than a hit is found early by
        const geometric::axis_box box = grown( geometric::axis_box{ from, from }, linear_slop );
        geometric::box_search     q   = search_path( trees, f.kinds, box, move );
        geometric::box_met        m   = next_met( trees, q, 1 );
        for( ; m.slot != geometric::no_box; m = next_met( trees, q, best.hit.time ) ) {
          helpers::try_ray( w, m.slot, from, move, f, best );
        }
        return best;
      }
      for( uint32 i = 0; i < w.body_count; ++i ) {
        helpers::try_ray( w, i, from, move, f, best );
      }
      return best;
    }

    inline cast_body cast_shape(
      const world &w, const geometric::shape &s, const geometric::shape_motion &m,
      const body_filter &f, const geometric::cast_options &o
    ) {
      cast_body best;
      best.slot       = no_body;
      best.part       = 0;
      best.hit        = geometric::cast_res{};
      best.hit.status = geometric::cast_missed;
      best.hit.time   = 1;
      if( w.broad.options.enabled ) {
        const geometric::box_trees &trees = w.broad.trees;
        // whichever way it has turned, and as far from it as it touches
        const fp64 more = len( m.turn ) * m.arm + o.touch + linear_slop;

        geometric::box_search q = search_path( trees, f.kinds, grown( box_of( s ), more ), m.move );
        geometric::box_met    at = next_met( trees, q, 1 );
        for( ; at.slot != geometric::no_box; at = next_met( trees, q, best.hit.time ) ) {
          helpers::try_cast( w, at.slot, s, m, f, o, best );
        }
        return best;
      }
      for( uint32 i = 0; i < w.body_count; ++i ) {
        helpers::try_cast( w, i, s, m, f, o, best );
      }
      return best;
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
      f.except                       = id.slot;
      const col::slice<uint32> found = helpers::slots_reached( w, q, f, arena );
      usize                    count = 0;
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
      const usize                           mark  = scratch.pos();
      const col::slice<body_pair>           pairs = find_pairs_of( w, id, o.reach, scratch );
      col::slice<contact_pair>              found{ nullptr, 0 };
      const col::slice<const body_pair>     of{ pairs.data, pairs.count };
      const col::slice<helpers::body_parts> shapes =
        helpers::shapes_of_pairs( w, of, o.reach, 0, scratch );
      for( usize i = 0; i < shapes.count; ++i ) {
        const contact_pair c = helpers::contact_of( w, shapes.data[i], nullptr, o, scratch );
        if( c.key.count > 0 ) {
          contact_pair *added = memory.push( c );
          found.data          = found.count++ == 0 ? added : found.data;
        }
      }
      scratch.pop( scratch.pos() - mark );
      return found;
    }
  } // namespace physics
} // namespace styx
