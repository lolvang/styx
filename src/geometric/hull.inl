#pragma once

#include "helpers/hull_helpers.inl"

namespace styx {
  namespace geometric {

    inline const convex_hull *make_convex_hull(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      hull_interior interior
    ) {
      if( count == 0 ) {
        return nullptr;
      }
      return helpers::quickhull(
               points, count, helpers::qh_target{ out, true }, scratch,
               interior != hull_interior_none
      )
        .full;
    }

    inline const hull_data *make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch,
      hull_interior interior, fp64 tolerance
    ) {
      if( count == 0 ) {
        return nullptr;
      }
      return helpers::quickhull(
               points, count, helpers::qh_target{ out, false, tolerance }, scratch,
               interior != hull_interior_none
      )
        .lean;
    }

  } // namespace geometric
} // namespace styx
