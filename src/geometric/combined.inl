#pragma once
#include "helpers/combined_helpers.inl"
#include "helpers/merge_helpers.inl"

namespace styx {
  namespace geometric {
    inline const combined_shape &combined_of( const shape_core &core ) {
      return *core.params.combined.data;
    }

    inline uint32 part_count( const shape_core &core ) {
      return is_combined( core ) ? combined_of( core ).count : 1;
    }

    inline shape part_of( const shape &s, uint32 part ) {
      if( !is_combined( s.core ) ) {
        return s;
      }
      const shape &p = combined_of( s.core ).parts[part];
      shape r = { s.position + rotate( p.position, s.rotation ), s.rotation * p.rotation, p.core };
      r.core.radius += s.core.radius;
      return r;
    }

    inline shape make_combined(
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
      axis_box          *own_box = out.push_array<axis_box>( count );
      axis_box          *boxes   = scratch.push_array<axis_box>( count );
      helpers::part_tree t;
      t.boxes = boxes;
      t.index = scratch.push_array<uint32>( count );
      t.count = 0;
      c.mass  = helpers::mass_of_parts( given, densities, count, scratch );
      c.bound = 0;
      for( uint32 i = 0; i < count; ++i ) {
        if( is_combined( given[i].core ) ) {
          mem::helpers::fail( "styx::geometric::make_combined: a part is itself combined" );
        }
        own[i] = given[i];
        own[i].position -= c.mass.centre;
        boxes[i]   = box_of( own[i] );
        t.index[i] = i;
        c.box      = i == 0 ? boxes[i] : joined( c.box, boxes[i] );
        own_box[i] = helpers::own_box( own[i].core );
        far_out[i] = len( own[i].position ) + bound_of( own[i].core );
        c.bound    = std::fmax( c.bound, far_out[i] );
      }
      // there are never more nodes than parts: of the leaves below a node one is full
      const uint32 room = count;
      t.nodes           = out.push_array<box_node>( room );
      helpers::make_part_node( t, 0, count );
      out.pop( ( room - t.count ) * sizeof( box_node ) );
      c.parts        = own;
      c.bounds       = far_out;
      c.boxes        = own_box;
      c.nodes        = t.nodes;
      c.count        = count;
      c.node_count   = t.count;
      shape_params p = {};
      p.combined     = { &c };
      const shape r  = { c.mass.centre, quat::identity(), { shape_combined, 0, p } };
      c.mass.centre  = vec3( 0, 0, 0 );
      scratch.pop( scratch.pos() - mark );
      return r;
    }

    inline col::slice<uint32> find_parts(
      const shape &a, const shape &b, const parts_reach &r, mem::arena_ref arena
    ) {
      slot_list found = no_slots( arena );
      helpers::find_near_shape(
        combined_of( a.core ), helpers::seen_from( a, b ), helpers::own_box( b.core ),
        helpers::ways_of( r, a.rotation ), r.reach + a.core.radius, found
      );
      algo::quick_sort( found.data, found.count, helpers::by_number() );
      arena
        .resize_last( found.data, found.room * sizeof( uint32 ), found.count * sizeof( uint32 ) );
      return col::slice<uint32>{ found.data, found.count };
    }

    inline col::slice<part_pair> find_part_pairs(
      const shape &a, const shape &b, const parts_reach &r, mem::arena_ref arena
    ) {
      const bool several_a = is_combined( a.core ), several_b = is_combined( b.core );
      if( !several_a || !several_b ) {
        col::slice<uint32> list = { nullptr, 1 };
        if( several_a ) {
          list = find_parts( a, b, r, arena );
        } else if( several_b ) {
          list = find_parts( b, a, parts_reach{ r.reach, r.move_b, r.move_a }, arena );
        }
        part_pair *pairs = arena.push_array<part_pair>( list.count );
        for( usize i = 0; i < list.count; ++i ) {
          const uint32 part = list.data != nullptr ? list.data[i] : 0;
          pairs[i]          = several_a ? part_pair{ part, 0 } : part_pair{ 0, part };
        }
        return col::slice<part_pair>{ pairs, list.count };
      }
      // first the parts of B that A as a whole may reach, then A's for each of them
      const shape                bs = helpers::seen_from( a, b ), as = helpers::seen_from( b, a );
      const helpers::part_ways   in_a  = helpers::ways_of( r, a.rotation );
      const parts_reach          back  = { r.reach, r.move_b, r.move_a };
      const helpers::part_ways   in_b  = helpers::ways_of( back, b.rotation );
      const axis_box            &box   = combined_of( a.core ).box;
      const helpers::part_search whole = helpers::search_for(
        as.position, as.rotation, helpers::turned_box( as.position, as.rotation, box ), box, in_b,
        r.reach + a.core.radius + b.core.radius
      );
      slot_list near_b = no_slots( arena );
      helpers::find_in_parts( combined_of( b.core ), whole, near_b );
      arena.resize_last(
        near_b.data, near_b.room * sizeof( uint32 ), near_b.count * sizeof( uint32 )
      );
      // both numbers of a pair are kept side by side as they are found, two slots for one
      slot_list found = no_slots( arena );
      for( usize i = 0; i < near_b.count; ++i ) {
        const uint32 part = near_b.data[i];
        const usize  from = found.count;
        helpers::find_near_shape(
          combined_of( a.core ), part_of( bs, part ),
          grown( combined_of( b.core ).boxes[part], b.core.radius ), in_a, r.reach + a.core.radius,
          found
        );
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

    inline col::slice<contact_res> contact(
      const shape &a, const shape &b, mem::arena_ref arena, fp64 margin, const vec3 &direction,
      const contact_motion *motion
    ) {
      const col::slice<part_pair> pairs = helpers::parts_to_ask( a, b, margin, motion, arena );
      contact_res                *list  = arena.push_array<contact_res>( pairs.count );
      usize                       n     = 0;
      for( usize i = 0; i < pairs.count; ++i ) {
        const part_pair p = pairs.data[i];
        contact_res     c =
          convex_contact( part_of( a, p.a ), part_of( b, p.b ), arena, margin, direction, motion );
        if( helpers::is_told( c, motion ) ) {
          c.part_a  = uint16( p.a );
          c.part_b  = uint16( p.b );
          list[n++] = c;
        }
      }
      arena.resize_last( list, pairs.count * sizeof( contact_res ), n * sizeof( contact_res ) );
      return col::slice<contact_res>{ list, n };
    }

    inline col::slice<manifold_res> manifold(
      const shape &a, const shape &b, mem::arena_ref arena, fp64 margin, const vec3 &direction,
      col::slice<const manifold_history> last, const manifold_options &options,
      const contact_motion *motion
    ) {
      return helpers::manifolds_of(
        helpers::manifold_question{ &a, &b, margin, direction, last, &options, nullptr, motion },
        arena
      );
    }

    inline col::slice<manifold_res> cap_manifold(
      const shape &a, const shape &b, mem::arena_ref arena, fp64 margin, const vec3 &direction,
      col::slice<const manifold_history> last, const cap_manifold_options &options,
      const contact_motion *motion
    ) {
      return helpers::manifolds_of(
        helpers::manifold_question{ &a, &b, margin, direction, last, nullptr, &options, motion },
        arena
      );
    }
  } // namespace geometric
} // namespace styx
