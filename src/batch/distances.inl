#pragma once

#include "helpers/lanes.inl"

#include "helpers/distances_helpers.inl"

namespace styx {
  namespace batch {

    inline furthest_point furthest_from_line(
      const vec3 *points, usize n, const vec3 &a, const vec3 &u, fp64 *distances
    ) {
      const helpers::from_vec3s    pts = { points };
      const helpers::line_distance m   = { a, u };
      return distances != nullptr ? helpers::furthest_measured<true>( pts, m, n, distances ) :
                                    helpers::furthest_measured<false>( pts, m, n, distances );
    }

    inline furthest_point furthest_from_line(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &a, const vec3 &u,
      fp64 *distances
    ) {
      const helpers::from_arrays   pts = { x, y, z };
      const helpers::line_distance m   = { a, u };
      return distances != nullptr ? helpers::furthest_measured<true>( pts, m, n, distances ) :
                                    helpers::furthest_measured<false>( pts, m, n, distances );
    }

    inline furthest_point furthest_from_plane(
      const vec3 *points, usize n, const vec3 &a, const vec3 &normal, fp64 *distances
    ) {
      const helpers::from_vec3s     pts = { points };
      const helpers::plane_distance m   = { a, normal };
      return distances != nullptr ? helpers::furthest_measured<true>( pts, m, n, distances ) :
                                    helpers::furthest_measured<false>( pts, m, n, distances );
    }

    inline furthest_point furthest_from_plane(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &a, const vec3 &normal,
      fp64 *distances
    ) {
      const helpers::from_arrays    pts = { x, y, z };
      const helpers::plane_distance m   = { a, normal };
      return distances != nullptr ? helpers::furthest_measured<true>( pts, m, n, distances ) :
                                    helpers::furthest_measured<false>( pts, m, n, distances );
    }

    inline furthest_point furthest_from_plane(
      const vec3 *points, usize n, const vec3 &normal, fp64 offset
    ) {
      const helpers::from_vec3s   pts = { points };
      const helpers::plane_height m   = { normal, offset };
      return helpers::furthest_measured<false>( pts, m, n, nullptr );
    }

    inline furthest_point furthest_from_plane(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &normal, fp64 offset
    ) {
      const helpers::from_arrays  pts = { x, y, z };
      const helpers::plane_height m   = { normal, offset };
      return helpers::furthest_measured<false>( pts, m, n, nullptr );
    }

    inline furthest_point largest_triangle(
      const vec3 *points, usize n, const vec3 &a, const vec3 &b
    ) {
      const helpers::from_vec3s    pts = { points };
      const helpers::triangle_size m   = { a, b - a };
      return helpers::furthest_measured<false>( pts, m, n, nullptr );
    }

    inline furthest_point largest_triangle(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &a, const vec3 &b
    ) {
      const helpers::from_arrays   pts = { x, y, z };
      const helpers::triangle_size m   = { a, b - a };
      return helpers::furthest_measured<false>( pts, m, n, nullptr );
    }

    inline side_points furthest_at_sides(
      const vec3 *points, usize n, const vec3 &c, const fp64 *side, const uint32 *from
    ) {
      const helpers::from_vec3s pts = { points };
      return helpers::furthest_at_sides( pts, n, c, side, from );
    }

    inline side_points furthest_at_sides(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &c, const fp64 *side,
      const uint32 *from
    ) {
      const helpers::from_arrays pts = { x, y, z };
      return helpers::furthest_at_sides( pts, n, c, side, from );
    }

    inline furthest_point furthest_from_point(
      const vec3 *points, usize n, const vec3 &c, const fp64 *values, fp64 floor
    ) {
      const helpers::from_vec3s     pts = { points };
      const helpers::point_distance m   = { c, values, floor };
      return helpers::furthest_measured<false>( pts, m, n, nullptr );
    }

    inline furthest_point furthest_from_point(
      const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &c, const fp64 *values,
      fp64 floor
    ) {
      const helpers::from_arrays    pts = { x, y, z };
      const helpers::point_distance m   = { c, values, floor };
      return helpers::furthest_measured<false>( pts, m, n, nullptr );
    }
  } // namespace batch
} // namespace styx
