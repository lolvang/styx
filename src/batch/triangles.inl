#pragma once

#include "helpers/lanes.inl"

#include "helpers/triangles_helpers.inl"

namespace styx {
  namespace batch {

    inline void fan_planes(
      const vec3 *points, const uint32 *edges, std::size_t stride, uint32 c, std::size_t n,
      vec3 *normals, fp64 *offsets
    ) {
      helpers::fan_planes( points, edges, stride, c, n, normals, offsets );
    }
  } // namespace batch
} // namespace styx
