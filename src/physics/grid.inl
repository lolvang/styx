#pragma once

#include "helpers/grid_helpers.inl"

namespace styx {
  namespace physics {
    inline cell_grid make_grid( const grid_options &o, mem::arena_ref memory ) {
      cell_grid g{ o, memory }; // the rest is 0
      g.now          = grid_place{ place_everywhere, place_absent, { nullptr, 0 } };
      const uint32 n = helpers::places_across( g );
      g.place_count  = n * n * ( o.cubes ? n : 1 ) + 1;
      g.places       = memory.push_array<grid_place>( g.place_count );
      for( uint32 i = 0; i < g.place_count; ++i ) {
        g.places[i] = grid_place{ place_everywhere, place_absent, { nullptr, 0 } };
      }
      return g;
    }

    inline grid_work move_grid(
      world &w, cell_grid &g, const vec3 &focus, col::slice<const geometric::named_hull> hulls,
      const contact_options &o, mem::arena_ref out, mem::arena_ref scratch
    ) {
      const usize         mark = scratch.pos();
      helpers::work_lists lists{ nullptr, nullptr, 0, 0 };
      grid_work           r{ { nullptr, 0 }, { nullptr, 0 }, { nullptr, 0 }, 0,
                             false,          false,          body_id{ 0, 0 } };
      lists.done = scratch.push_array<done_place>( 2 * usize( g.place_count ) );

      // The grid moves only between places and after what left the last time
      if( g.leaving_count == 0 && !g.loading ) {
        const grid_cell middle = helpers::middle_for( g, focus );
        const bool      same   = middle.at[0] == g.middle.at[0] && middle.at[1] == g.middle.at[1] &&
                                 middle.at[2] == g.middle.at[2];
        if( g.closing ? !g.emptied : !g.open || !same ) {
          helpers::put_middle( w, g, middle, !g.closing, lists, scratch );
          if( g.leaving_count == 0 ) {
            g.memory.pop( g.memory.pos() - g.mark );
          }
        }
      }
      const uint32 budget = g.options.bodies_per_step > 0 ? g.options.bodies_per_step : 1;
      const uint32 rest   = g.leaving_count - g.saved;
      lists.stored        = scratch.push_array<stored_place>( rest < budget ? rest : budget );
      uint32 left         = budget;
      if( g.leaving_count > 0 ) {
        left = helpers::go_on_leaving( w, g, left, hulls, lists, r.unstored, out, scratch );
      }
      if( g.leaving_count == 0 && g.open ) {
        r.full = helpers::go_on_loading( w, g, left, hulls, o, lists, scratch );
      }
      if( g.open ) {
        r.wanted = helpers::want_places( g, out );
      }
      helpers::grow_loaded( w, g );

      r.stored = col::slice<stored_place>{
        out.push_array<stored_place>( lists.stored, lists.stored_count ), lists.stored_count
      };
      r.done = col::slice<done_place>{
        out.push_array<done_place>( lists.done, lists.done_count ), lists.done_count
      };
      r.settled = g.leaving_count == 0 && ( g.closing ? g.emptied : g.open );
      for( uint32 i = 0; i < g.place_count && g.open; ++i ) {
        r.settled = r.settled && g.places[i].state == place_loaded;
      }
      const fp64 at[3] = { focus.x, focus.y, focus.z };
      r.to_edge        = g.any_loaded ? unbounded : -unbounded;
      for( uint32 k = 0; k < 3; ++k ) {
        r.to_edge = std::fmin( r.to_edge, at[k] - w.loaded.lower[k] );
        r.to_edge = std::fmin( r.to_edge, w.loaded.upper[k] - at[k] );
      }
      scratch.pop( scratch.pos() - mark );
      return r;
    }

    inline bool give_place( cell_grid &g, place_id place, col::slice<const uint8> bytes ) {
      if( !helpers::is_round( g, place ) ) {
        return false;
      }
      grid_place &p = helpers::place_at( g, place );
      if( p.id != place || p.state != place_wanted ) {
        return false;
      }
      p.state = place_given;
      p.bytes = bytes;
      return true;
    }
  } // namespace physics
} // namespace styx
