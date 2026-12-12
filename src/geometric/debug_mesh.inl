#pragma once

#include "helpers/debug_mesh_helpers.inl"

namespace styx {
  namespace geometric {

    inline debug_mesh make_debug_mesh(
      const shape_core &core, fp64 max_error, mem::arena_ref out, mem::arena_ref scratch,
      uint32 max_triangles
    ) {
      if( core.type == shape_hull && core.radius == 0 && core.params.hull.data->face_count > 0 ) {
        return helpers::dm_hull_faces( *core.params.hull.data, out );
      }

      const int max_levels = 12;

      helpers::dm_sphere                s( core, scratch );
      col::block_array<helpers::dm_tri> tris( scratch );
      if( helpers::dm_start_for( core ) == helpers::dm_start_grid ) {
        // From 8 azimuths and 4 elevation steps, double whichever direction is too coarse while
        // the grid fits the budget.
        int ka = 1, ke = 1;
        for( int level = 0; level < max_levels; ++level ) {
          helpers::dm_grid_errors e      = helpers::dm_grid_error( core, ka, ke, scratch );
          int                     ka2    = ka + ( e.around > max_error ? 1 : 0 );
          int                     ke2    = ke + ( e.up > max_error ? 1 : 0 );
          uint64                  needed = ( uint64( 4 ) << ka2 ) * ( uint64( 4 ) << ke2 );
          if( ( ka2 == ka && ke2 == ke ) || needed > max_triangles ) {
            break;
          }
          ka = ka2;
          ke = ke2;
        }
        helpers::dm_grid( s, tris, ka, ke, scratch );
      } else {
        // Two levels always (128 triangles), so every side of the shape is sampled; then a level
        // at a time while some edge is further than max_error from the shape and the next level
        // fits the budget.
        const int forced_levels = 2;
        helpers::dm_octahedron( s, tris );
        for( int level = 0; level < max_levels; ++level ) {
          if(
            level >= forced_levels && ( 4 * tris.count > max_triangles ||
                                        !helpers::dm_too_coarse( s, tris, max_error, scratch ) )
          ) {
            break;
          }
          col::block_array<helpers::dm_tri> next( scratch );
          helpers::dm_split_all( s, tris, next );
          tris = std::move( next );
        }
      }
      return helpers::dm_build( s, tris, out, scratch );
    }

  } // namespace geometric
} // namespace styx
