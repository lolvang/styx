#pragma once

#include "helpers/lanes.inl"

#include "helpers/planes_helpers.inl"

namespace styx {
  namespace batch {

    inline void furthest_planes(
      const fp64 *xyz, usize stride, usize n, const fp64 *nx, const fp64 *ny, const fp64 *nz,
      const fp64 *no, usize m, fp64 floor, uint32 *plane, fp64 *distance, bool few_above
    ) {
      helpers::furthest_planes(
        xyz, stride, n, nx, ny, nz, no, m, floor, plane, distance, few_above
      );
    }
  } // namespace batch
} // namespace styx
