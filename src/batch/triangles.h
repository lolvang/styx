#pragma once

#include "../helpers/compiler.inl"
#include "../vecmath/vecmath.h"

// Operations on many triangles.

namespace styx {
  namespace batch {

    // Arrays marked padded are read and written up to n rounded up to a multiple of pad, so
    // every group of lanes is full: no clamps or partial stores. The caller makes the padding
    // valid input (repeating the last element) and ignores what is written there.
    constexpr std::size_t pad = 4;

    // The planes of a fan of n triangles sharing the corner c, by index into points: triangle i
    // is points[edges[i s]], points[edges[i s + 1]] and points[c], or A, B and C, where s is the
    // stride in uint32s (2 for a plain list of edges; more to read the edges in place from
    // records that start with them). Its plane is written to normals[i] and offsets[i]: the
    // unit normal cross( B - A, C - A ) / its length (0 for a triangle without area) and the
    // offset dot( normal, A ), the same bits as computed with vec3. The edges, normals and
    // offsets are padded (see pad). Quickhull's new faces are such a fan, round the point it
    // adds, with the horizon's edges.
    void fan_planes(
      const vec3 *points, const uint32 *edges, std::size_t stride, uint32 c, std::size_t n,
      vec3 *normals, fp64 *offsets
    );
  } // namespace batch
} // namespace styx

#include "triangles.inl"
