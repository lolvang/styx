#pragma once
#include "helpers/combined_helpers.inl"

namespace styx {
  namespace geometric {
    inline combined_placed make_combined(
      const shape *given, uint32 count, mem::arena_ref out, mem::arena_ref scratch,
      const fp64 *densities
    ) {
      if( count == 0 || count > most_parts ) {
        mem::helpers::fail( "styx::geometric::make_combined: no parts, or too many" );
      }
      const usize        mark    = scratch.pos();
      combined_shape    &c       = *out.push_array<combined_shape>( 1 );
      shape             *own     = out.push_array<shape>( count );
      fp64              *far_out = out.push_array<fp64>( count );
      axis_box          *boxes   = scratch.push_array<axis_box>( count );
      helpers::part_tree t;
      t.boxes = boxes;
      t.index = scratch.push_array<uint32>( count );
      t.count = 0;
      c.mass  = helpers::mass_of_parts( given, densities, count, scratch );
      c.bound = 0;
      for( uint32 i = 0; i < count; ++i ) {
        own[i] = given[i];
        own[i].position -= c.mass.centre;
        boxes[i]   = box_of( own[i] );
        t.index[i] = i;
        c.box      = i == 0 ? boxes[i] : joined( c.box, boxes[i] );
        far_out[i] = len( own[i].position ) + bound_of( own[i].core );
        c.bound    = std::fmax( c.bound, far_out[i] );
      }
      // there are never more nodes than parts: of the leaves below a node one is full
      const uint32 room = count;
      t.nodes           = out.push_array<box_node>( room );
      helpers::make_part_node( t, 0, count );
      out.pop( ( room - t.count ) * sizeof( box_node ) );
      c.parts                 = own;
      c.bounds                = far_out;
      c.nodes                 = t.nodes;
      c.count                 = count;
      c.node_count            = t.count;
      const combined_placed r = { c.mass.centre, quat::identity(), &c };
      c.mass.centre           = vec3( 0, 0, 0 );
      scratch.pop( scratch.pos() - mark );
      return r;
    }

    inline shape part_of( const combined_placed &c, uint32 part ) {
      const shape &p = c.combined->parts[part];
      return shape{
        c.position + rotate( p.position, c.rotation ), c.rotation * p.rotation, p.core
      };
    }

    inline axis_box box_of( const combined_placed &c ) {
      const mat3 turn = mat3( c.rotation );
      const mat3 size(
        emax( turn( 0 ), -turn( 0 ) ), emax( turn( 1 ), -turn( 1 ) ), emax( turn( 2 ), -turn( 2 ) )
      );
      const box_node &n = c.combined->nodes[0];
      axis_box        b;
      for( uint32 j = 0; j < 8 && n.child[j] != no_box; ++j ) {
        const axis_box own =
          { vec3( n.lower[0][j], n.lower[1][j], n.lower[2][j] ),
            vec3( n.upper[0][j], n.upper[1][j], n.upper[2][j] ) };
        const axis_box there = helpers::turned_box( turn, size, c.position, own );
        b                    = j == 0 ? there : joined( b, there );
      }
      return b;
    }

    inline col::slice<uint32> find_parts(
      const combined_placed &a, const shape &b, const parts_reach &r, mem::arena_ref arena
    ) {
      slot_list found = no_slots( arena );
      helpers::find_near_shape(
        *a.combined, helpers::seen_from( a, b ), helpers::ways_of( r, a.rotation ), r.reach, found
      );
      algo::quick_sort( found.data, found.count, helpers::by_number() );
      arena
        .resize_last( found.data, found.room * sizeof( uint32 ), found.count * sizeof( uint32 ) );
      return col::slice<uint32>{ found.data, found.count };
    }

    inline col::slice<part_pair> find_part_pairs(
      const combined_placed &a, const combined_placed &b, const parts_reach &r, mem::arena_ref arena
    ) {
      // first the parts of B that A as a whole may reach, then A's for each of them
      const combined_placed      bs = helpers::seen_from( a, b ), as = helpers::seen_from( b, a );
      const helpers::part_ways   in_a  = helpers::ways_of( r, a.rotation );
      const parts_reach          back  = { r.reach, r.move_b, r.move_a };
      const helpers::part_ways   in_b  = helpers::ways_of( back, b.rotation );
      const axis_box            &box   = a.combined->box;
      const helpers::part_search whole = helpers::search_for(
        as.position, as.rotation, helpers::turned_box( as.position, as.rotation, box ), box, in_b,
        r.reach
      );
      slot_list near_b = no_slots( arena );
      helpers::find_in_parts( *b.combined, whole, near_b );
      arena.resize_last(
        near_b.data, near_b.room * sizeof( uint32 ), near_b.count * sizeof( uint32 )
      );
      // both numbers of a pair are kept side by side as they are found, two slots for one
      slot_list found = no_slots( arena );
      for( usize i = 0; i < near_b.count; ++i ) {
        const uint32 part = near_b.data[i];
        const usize  from = found.count;
        helpers::find_near_shape( *a.combined, part_of( bs, part ), in_a, r.reach, found );
        const usize more = found.count - from;
        for( usize k = 0; k < more; k += 8 ) { // as many again
          found.count = from + more + k;
          make_room( found );
        }
        for( usize k = more; k-- > 0; ) {
          const uint32 of_a            = found.data[from + k];
          found.data[from + 2 * k]     = of_a;
          found.data[from + 2 * k + 1] = part;
        }
        found.count = from + 2 * more;
      }
      arena
        .resize_last( found.data, found.room * sizeof( uint32 ), found.count * sizeof( uint32 ) );
      part_pair  *pairs = reinterpret_cast<part_pair *>( found.data );
      const usize count = found.count / 2;
      algo::quick_sort( pairs, count, helpers::by_parts() );
      return col::slice<part_pair>{ pairs, count };
    }

    inline part_ray cast_ray( const vec3 &from, const vec3 &move, const combined_placed &c ) {
      const quat back = conj( c.rotation );
      const vec3 at   = rotate( from - c.position, back );
      // more than a hit is found early by
      const axis_box box  = grown( axis_box{ at, at }, 1e-6 * ( 1 + len( at ) ) );
      box_search     q    = helpers::search_parts( box, rotate( move, back ) );
      part_ray       best = { no_part, { cast_missed, 1, from + move, vec3( 0, 0, 0 ) } };
      box_met        m    = helpers::next_part_met( *c.combined, q, 1 );
      for( ; m.slot != no_box; m = helpers::next_part_met( *c.combined, q, best.hit.time ) ) {
        const ray_res r = cast_ray( from, move, part_of( c, m.slot ) );
        if(
          r.status != cast_missed &&
          helpers::part_is_earlier( r.time, m.slot, best.hit.time, best.part )
        ) {
          best = part_ray{ m.slot, r };
        }
      }
      return best;
    }

    inline part_cast cast(
      const shape &a, const shape_motion &move_a, const combined_placed &b, const cast_options &o
    ) {
      const quat back = conj( b.rotation );
      const vec3 none( 0, 0, 0 );
      // whichever way it has turned, and as far from it as it touches
      const fp64 more = len( move_a.turn ) * move_a.arm + o.touch;
      const fp64 slop = 1e-6 * ( 1 + len( a.position - b.position ) );
      box_search q    = helpers::search_parts(
        grown( box_of( helpers::seen_from( b, a ) ), more + slop ), rotate( move_a.move, back )
      );
      const shape_motion still = { none, none, 0 };
      part_cast          best;
      best.part       = no_part;
      best.hit        = cast_res{};
      best.hit.status = cast_missed;
      best.hit.time   = 1;
      box_met m       = helpers::next_part_met( *b.combined, q, 1 );
      for( ; m.slot != no_box; m = helpers::next_part_met( *b.combined, q, best.hit.time ) ) {
        const cast_res r = cast( a, move_a, part_of( b, m.slot ), still, o );
        if(
          r.status != cast_missed &&
          helpers::part_is_earlier( r.time, m.slot, best.hit.time, best.part )
        ) {
          best = part_cast{ m.slot, r };
        }
      }
      return best;
    }

    inline part_distance distance_within( const shape &s, const combined_placed &c, fp64 reach ) {
      part_distance best;
      best.part     = no_part;
      best.d        = distance_res{};
      best.d.status = gjk_beyond;
      helpers::find_closest_part( s, c, 0, box_of( helpers::seen_from( c, s ) ), reach, best );
      return best;
    }
  } // namespace geometric
} // namespace styx
