#pragma once

#include "helpers/hull_cut_helpers.inl"

namespace styx {
  namespace geometric {

    inline hull_halves split_hull(
      const hull_data &h, const hull_plane &plane, mem::arena_ref out, mem::arena_ref scratch,
      const hull_cut_options &options
    ) {
      const hull_piece none = { { nullptr, vec3( 0, 0, 0 ) }, nullptr };
      hull_halves      r    = { none, none, false };
      if( !helpers::hull_can_be_cut( h ) ) {
        return r;
      }
      const usize              mark  = scratch.pos();
      const fp64               on    = helpers::hull_cut_width( h );
      const hull_plane         other = { -plane.normal, -plane.offset };
      const helpers::cut_faces whole = helpers::hull_open( h, scratch );
      const helpers::cut_faces below =
        helpers::hull_cut_faces( whole, plane, on, h.face_count, scratch );
      const helpers::cut_faces above =
        helpers::hull_cut_faces( whole, other, on, h.face_count, scratch );
      if(
        helpers::hull_cut_left( below, h.face_count, options.thinnest ) &&
        helpers::hull_cut_left( above, h.face_count, options.thinnest )
      ) {
        r.below = helpers::hull_close( below, options.face_sources, out, scratch );
        r.above = helpers::hull_close( above, options.face_sources, out, scratch );
        r.cut   = true;
      }
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the pieces lie above it
      }
      return r;
    }

    inline col::slice<hull_piece> clip_hull_cells(
      const hull_data &h, const hull_cell *cells, uint32 count, mem::arena_ref out,
      mem::arena_ref scratch, const hull_cut_options &options
    ) {
      hull_piece *pieces = out.push_array<hull_piece>( count );
      for( uint32 i = 0; i < count; ++i ) {
        pieces[i] = hull_piece{ { nullptr, vec3( 0, 0, 0 ) }, nullptr };
      }
      if( !helpers::hull_can_be_cut( h ) ) {
        return { pieces, count };
      }
      const bool               one_arena = out.same_arena( scratch );
      const usize              mark      = scratch.pos();
      const fp64               on        = helpers::hull_cut_width( h );
      const helpers::cut_faces whole     = helpers::hull_open( h, scratch );
      for( uint32 i = 0; i < count; ++i ) {
        const usize        cell_mark = scratch.pos();
        helpers::cut_faces left      = whole;
        for( uint32 k = 0; k < cells[i].count && left.face_count != 0; ++k ) {
          left = helpers::hull_cut_faces( left, cells[i].planes[k], on, h.face_count + k, scratch );
        }
        if( helpers::hull_cut_left( left, h.face_count, options.thinnest ) ) {
          pieces[i] = helpers::hull_close( left, options.face_sources, out, scratch );
        }
        if( !one_arena ) {
          scratch.pop( scratch.pos() - cell_mark );
        }
      }
      if( !one_arena ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the pieces lie above it
      }
      return { pieces, count };
    }

    inline hull_piece clip_hull(
      const hull_data &h, const hull_plane *planes, uint32 count, mem::arena_ref out,
      mem::arena_ref scratch, const hull_cut_options &options
    ) {
      const hull_cell cell = { planes, count };
      return clip_hull_cells( h, &cell, 1, out, scratch, options )[0];
    }

  } // namespace geometric
} // namespace styx
