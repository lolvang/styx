#pragma once

#include "helpers/debug_mesh_helpers.inl"

namespace styx {
  namespace geometric {

    inline debug_mesh make_debug_mesh(
      const shape_core &core, fp64 max_error, mem::arena_ref out, mem::arena_ref scratch,
      uint32 max_triangles
    ) {
      if( out.same_arena( scratch ) ) {
        mem::helpers::fail( "styx: make_debug_mesh needs a scratch arena apart from out" );
      }
      if(
        core.type == shape_hull && core.radius == 0 &&
        helpers::hull_has_faces( *core.params.hull.data )
      ) {
        return helpers::dm_hull_faces( *core.params.hull.data, out );
      }
      if(
        core.type == shape_polygon_hull && core.radius == 0 &&
        core.params.polygon_hull.data->face_count > 0
      ) {
        return helpers::dm_polygon_faces(
          helpers::polygon_view_of( *core.params.polygon_hull.data ), out
        );
      }
      if(
        core.type == shape_bundled_hull && core.radius == 0 &&
        core.params.bundled_hull.data->face_count > 0
      ) {
        return helpers::dm_polygon_faces(
          helpers::polygon_view_of( *core.params.bundled_hull.data ), out
        );
      }
      if(
        core.type == shape_half_edge_hull && core.radius == 0 &&
        core.params.half_edge_hull.data->face_count > 0
      ) {
        return helpers::dm_half_edge_faces( *core.params.half_edge_hull.data, out );
      }
      const std::size_t mark = scratch.pos();
      const debug_mesh  m    = helpers::dm_make( core, max_error, out, scratch, max_triangles );
      scratch.pop( scratch.pos() - mark );
      return m;
    }

  } // namespace geometric
} // namespace styx
