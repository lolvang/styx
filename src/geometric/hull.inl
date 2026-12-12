#pragma once

#include "helpers/hull_helpers.inl"

namespace styx {
  namespace geometric {

    inline const hull_data *make_hull_data(
      const vec3 *points, std::size_t count, mem::arena_ref out, mem::arena_ref scratch
    ) {
      if( count == 0 ) {
        return nullptr;
      }
      return helpers::quickhull( points, count, out, scratch );
    }

  } // namespace geometric
} // namespace styx
