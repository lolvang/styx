#pragma once

#include "helpers/shape_cut_helpers.inl"

namespace styx {
  namespace geometric {

    inline uint32 shape_parts( const shape_core &core ) {
      switch( core.type ) {
        case shape_hull: {
          return core.params.hull.data->face_count;
        } break;
        case shape_polygon_hull: {
          return core.params.polygon_hull.data->face_count;
        } break;
        case shape_hullf: {
          return core.params.hullf.data->face_count;
        } break;
        case shape_polygon_hullf: {
          return core.params.polygon_hullf.data->face_count;
        } break;
        default: {
        } break;
      }
      return shape_part_count;
    }

    inline shape_halves split_shape(
      const shape &s, const hull_plane &plane, mem::arena_ref out, mem::arena_ref scratch,
      const shape_cut_options &options
    ) {
      const shape_piece none = { false, s, nullptr };
      shape_halves      r    = { none, none, false };
      if( !helpers::shape_can_be_cut( s.core ) ) {
        return r;
      }
      const usize              mark  = scratch.pos();
      helpers::shape_cutter    c     = helpers::make_cutter( s, options );
      const hull_plane         other = { -plane.normal, -plane.offset };
      const helpers::shape_cut below = helpers::cut_shape( c, &plane, 1, scratch );
      if( below.left ) {
        const helpers::shape_cut above = helpers::cut_shape( c, &other, 1, scratch );
        if( above.left ) {
          r.below = helpers::finish_piece( c, below, out, scratch );
          r.above = helpers::finish_piece( c, above, out, scratch );
          r.cut   = true;
        }
      }
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the pieces lie above it
      }
      return r;
    }

    inline col::slice<shape_piece> clip_shape_cells(
      const shape &s, const hull_cell *cells, uint32 count, mem::arena_ref out,
      mem::arena_ref scratch, const shape_cut_options &options
    ) {
      shape_piece *pieces = out.push_array<shape_piece>( count );
      for( uint32 i = 0; i < count; ++i ) {
        pieces[i] = shape_piece{ false, s, nullptr };
      }
      if( !helpers::shape_can_be_cut( s.core ) ) {
        return { pieces, count };
      }
      const bool            one_arena = out.same_arena( scratch );
      const usize           mark      = scratch.pos();
      helpers::shape_cutter c         = helpers::make_cutter( s, options );
      if( count > 1 ) {
        helpers::open_cutter( c, scratch ); // once for all the cells
      }
      for( uint32 i = 0; i < count; ++i ) {
        const usize              cell_mark = scratch.pos();
        const helpers::shape_cut left =
          helpers::cut_shape( c, cells[i].planes, cells[i].count, scratch );
        if( left.left ) {
          pieces[i] = helpers::finish_piece( c, left, out, scratch );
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

    inline shape_piece clip_shape(
      const shape &s, const hull_plane *planes, uint32 count, mem::arena_ref out,
      mem::arena_ref scratch, const shape_cut_options &options
    ) {
      const hull_cell cell = { planes, count };
      return clip_shape_cells( s, &cell, 1, out, scratch, options )[0];
    }

    inline shape make_hull_of(
      const shape &s, mem::arena_ref out, mem::arena_ref scratch, const shape_cut_options &options
    ) {
      if( s.core.type == shape_hull || !helpers::shape_can_be_cut( s.core ) ) {
        return s;
      }
      const usize           mark = scratch.pos();
      helpers::shape_cutter c    = helpers::make_cutter( s, options );
      c.options.face_sources     = false;
      helpers::open_cutter( c, scratch );
      const helpers::shape_cut whole = { true, false, c.local, {}, c.whole };
      const shape              r     = helpers::finish_piece( c, whole, out, scratch ).placed;
      if( !out.same_arena( scratch ) ) {
        scratch.pop( scratch.pos() - mark ); // in one arena the hull lies above it
      }
      return r;
    }

  } // namespace geometric
} // namespace styx
