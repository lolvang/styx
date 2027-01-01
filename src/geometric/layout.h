#pragma once
#include <cstddef>
#include <cstdint>

#include "../collections/layout.h"
#include "axis_box.h"
#include "combined.h"
#include "hull.h"
#include "shape.h"

namespace styx {
  namespace geometric {
    // The layout fingerprint of the geometric layer (region.h, "Layout fingerprints"): the
    // collections layer's, the vector math types' sizes and alignments (which the CPU level
    // changes), and the hulls' and shapes' members. Pass it for a region that holds hulls or
    // shapes.
    constexpr uint64 layout_fingerprint() {
      uint64 h = col::layout_fingerprint();
      STYX_LAYOUT_TYPE( h, vec2 );
      STYX_LAYOUT_TYPE( h, vec3 );
      STYX_LAYOUT_TYPE( h, vec4 );
      STYX_LAYOUT_TYPE( h, quat );
      STYX_LAYOUT_TYPE( h, mat2 );
      STYX_LAYOUT_TYPE( h, mat3 );
      STYX_LAYOUT_TYPE( h, mat4 );
      STYX_LAYOUT_TYPE( h, vec2f );
      STYX_LAYOUT_TYPE( h, vec3f );
      STYX_LAYOUT_TYPE( h, vec4f );
      STYX_LAYOUT_TYPE( h, quatf );
      STYX_LAYOUT_TYPE( h, mat2f );
      STYX_LAYOUT_TYPE( h, mat3f );
      STYX_LAYOUT_TYPE( h, mat4f );
      STYX_LAYOUT_TYPE( h, shape_params );
      STYX_LAYOUT_TYPE( h, second_moments );
      STYX_LAYOUT_TYPE( h, hull_data );
      STYX_LAYOUT_FIELD( h, hull_data, x );
      STYX_LAYOUT_FIELD( h, hull_data, y );
      STYX_LAYOUT_FIELD( h, hull_data, z );
      STYX_LAYOUT_FIELD( h, hull_data, normals );
      STYX_LAYOUT_FIELD( h, hull_data, face_edges );
      STYX_LAYOUT_FIELD( h, hull_data, vertex_first );
      STYX_LAYOUT_FIELD( h, hull_data, vertex_neighbours );
      STYX_LAYOUT_FIELD( h, hull_data, vertex_across );
      STYX_LAYOUT_FIELD( h, hull_data, face_gap );
      STYX_LAYOUT_FIELD( h, hull_data, vertex_count );
      STYX_LAYOUT_FIELD( h, hull_data, padded_count );
      STYX_LAYOUT_FIELD( h, hull_data, face_count );
      STYX_LAYOUT_FIELD( h, hull_data, dimension );
      STYX_LAYOUT_FIELD( h, hull_data, starts );
      STYX_LAYOUT_FIELD( h, hull_data, volume );
      STYX_LAYOUT_FIELD( h, hull_data, area );
      STYX_LAYOUT_FIELD( h, hull_data, mean_width );
      STYX_LAYOUT_FIELD( h, hull_data, solid );
      STYX_LAYOUT_FIELD( h, hull_data, surface );
      STYX_LAYOUT_FIELD( h, hull_data, piece_first );
      STYX_LAYOUT_TYPE( h, polygon_hull );
      STYX_LAYOUT_FIELD( h, polygon_hull, x );
      STYX_LAYOUT_FIELD( h, polygon_hull, y );
      STYX_LAYOUT_FIELD( h, polygon_hull, z );
      STYX_LAYOUT_FIELD( h, polygon_hull, nx );
      STYX_LAYOUT_FIELD( h, polygon_hull, ny );
      STYX_LAYOUT_FIELD( h, polygon_hull, nz );
      STYX_LAYOUT_FIELD( h, polygon_hull, offsets );
      STYX_LAYOUT_FIELD( h, polygon_hull, face_first );
      STYX_LAYOUT_FIELD( h, polygon_hull, face_vertices );
      STYX_LAYOUT_FIELD( h, polygon_hull, face_gap );
      STYX_LAYOUT_FIELD( h, polygon_hull, vertex_count );
      STYX_LAYOUT_FIELD( h, polygon_hull, padded_count );
      STYX_LAYOUT_FIELD( h, polygon_hull, face_count );
      STYX_LAYOUT_FIELD( h, polygon_hull, face_padded_count );
      STYX_LAYOUT_FIELD( h, polygon_hull, dimension );
      STYX_LAYOUT_FIELD( h, polygon_hull, volume );
      STYX_LAYOUT_FIELD( h, polygon_hull, area );
      STYX_LAYOUT_FIELD( h, polygon_hull, mean_width );
      STYX_LAYOUT_FIELD( h, polygon_hull, solid );
      STYX_LAYOUT_FIELD( h, polygon_hull, surface );
      STYX_LAYOUT_TYPE( h, hull_dataf );
      STYX_LAYOUT_FIELD( h, hull_dataf, x );
      STYX_LAYOUT_FIELD( h, hull_dataf, y );
      STYX_LAYOUT_FIELD( h, hull_dataf, z );
      STYX_LAYOUT_FIELD( h, hull_dataf, nx );
      STYX_LAYOUT_FIELD( h, hull_dataf, ny );
      STYX_LAYOUT_FIELD( h, hull_dataf, nz );
      STYX_LAYOUT_FIELD( h, hull_dataf, face_edges );
      STYX_LAYOUT_FIELD( h, hull_dataf, vertex_first );
      STYX_LAYOUT_FIELD( h, hull_dataf, vertex_neighbours );
      STYX_LAYOUT_FIELD( h, hull_dataf, vertex_across );
      STYX_LAYOUT_FIELD( h, hull_dataf, face_gap );
      STYX_LAYOUT_FIELD( h, hull_dataf, vertex_count );
      STYX_LAYOUT_FIELD( h, hull_dataf, padded_count );
      STYX_LAYOUT_FIELD( h, hull_dataf, face_count );
      STYX_LAYOUT_FIELD( h, hull_dataf, dimension );
      STYX_LAYOUT_FIELD( h, hull_dataf, starts );
      STYX_LAYOUT_FIELD( h, hull_dataf, bound );
      STYX_LAYOUT_FIELD( h, hull_dataf, volume );
      STYX_LAYOUT_FIELD( h, hull_dataf, area );
      STYX_LAYOUT_FIELD( h, hull_dataf, mean_width );
      STYX_LAYOUT_FIELD( h, hull_dataf, solid );
      STYX_LAYOUT_FIELD( h, hull_dataf, surface );
      STYX_LAYOUT_FIELD( h, hull_dataf, piece_first );
      STYX_LAYOUT_TYPE( h, polygon_hullf );
      STYX_LAYOUT_FIELD( h, polygon_hullf, x );
      STYX_LAYOUT_FIELD( h, polygon_hullf, y );
      STYX_LAYOUT_FIELD( h, polygon_hullf, z );
      STYX_LAYOUT_FIELD( h, polygon_hullf, nx );
      STYX_LAYOUT_FIELD( h, polygon_hullf, ny );
      STYX_LAYOUT_FIELD( h, polygon_hullf, nz );
      STYX_LAYOUT_FIELD( h, polygon_hullf, offsets );
      STYX_LAYOUT_FIELD( h, polygon_hullf, face_first );
      STYX_LAYOUT_FIELD( h, polygon_hullf, face_vertices );
      STYX_LAYOUT_FIELD( h, polygon_hullf, face_gap );
      STYX_LAYOUT_FIELD( h, polygon_hullf, vertex_count );
      STYX_LAYOUT_FIELD( h, polygon_hullf, padded_count );
      STYX_LAYOUT_FIELD( h, polygon_hullf, face_count );
      STYX_LAYOUT_FIELD( h, polygon_hullf, face_padded_count );
      STYX_LAYOUT_FIELD( h, polygon_hullf, dimension );
      STYX_LAYOUT_FIELD( h, polygon_hullf, bound );
      STYX_LAYOUT_FIELD( h, polygon_hullf, volume );
      STYX_LAYOUT_FIELD( h, polygon_hullf, area );
      STYX_LAYOUT_FIELD( h, polygon_hullf, mean_width );
      STYX_LAYOUT_FIELD( h, polygon_hullf, solid );
      STYX_LAYOUT_FIELD( h, polygon_hullf, surface );
      STYX_LAYOUT_TYPE( h, convex_hull );
      STYX_LAYOUT_FIELD( h, convex_hull, x );
      STYX_LAYOUT_FIELD( h, convex_hull, y );
      STYX_LAYOUT_FIELD( h, convex_hull, z );
      STYX_LAYOUT_FIELD( h, convex_hull, normals );
      STYX_LAYOUT_FIELD( h, convex_hull, offsets );
      STYX_LAYOUT_FIELD( h, convex_hull, face_first );
      STYX_LAYOUT_FIELD( h, convex_hull, face_vertices );
      STYX_LAYOUT_FIELD( h, convex_hull, vertex_first );
      STYX_LAYOUT_FIELD( h, convex_hull, vertex_neighbours );
      STYX_LAYOUT_FIELD( h, convex_hull, vertex_count );
      STYX_LAYOUT_FIELD( h, convex_hull, padded_count );
      STYX_LAYOUT_FIELD( h, convex_hull, face_count );
      STYX_LAYOUT_FIELD( h, convex_hull, dimension );
      STYX_LAYOUT_FIELD( h, convex_hull, volume );
      STYX_LAYOUT_FIELD( h, convex_hull, area );
      STYX_LAYOUT_FIELD( h, convex_hull, mean_width );
      STYX_LAYOUT_TYPE( h, shape_core );
      STYX_LAYOUT_FIELD( h, shape_core, type );
      STYX_LAYOUT_FIELD( h, shape_core, radius );
      STYX_LAYOUT_FIELD( h, shape_core, params );
      STYX_LAYOUT_TYPE( h, shape );
      STYX_LAYOUT_FIELD( h, shape, position );
      STYX_LAYOUT_FIELD( h, shape, rotation );
      STYX_LAYOUT_FIELD( h, shape, core );
      STYX_LAYOUT_TYPE( h, axis_box );
      STYX_LAYOUT_FIELD( h, axis_box, lower );
      STYX_LAYOUT_FIELD( h, axis_box, upper );
      STYX_LAYOUT_TYPE( h, axis_boxf );
      STYX_LAYOUT_FIELD( h, axis_boxf, lower );
      STYX_LAYOUT_FIELD( h, axis_boxf, upper );
      STYX_LAYOUT_TYPE( h, combined_shape );
      STYX_LAYOUT_FIELD( h, combined_shape, parts );
      STYX_LAYOUT_FIELD( h, combined_shape, bounds );
      STYX_LAYOUT_FIELD( h, combined_shape, boxes );
      STYX_LAYOUT_FIELD( h, combined_shape, nodes );
      STYX_LAYOUT_FIELD( h, combined_shape, count );
      STYX_LAYOUT_FIELD( h, combined_shape, node_count );
      STYX_LAYOUT_FIELD( h, combined_shape, box );
      STYX_LAYOUT_FIELD( h, combined_shape, bound );
      STYX_LAYOUT_FIELD( h, combined_shape, mass );
      STYX_LAYOUT_TYPE( h, box_node );
      STYX_LAYOUT_FIELD( h, box_node, lower );
      STYX_LAYOUT_FIELD( h, box_node, upper );
      STYX_LAYOUT_FIELD( h, box_node, child );
      STYX_LAYOUT_TYPE( h, box_tree );
      STYX_LAYOUT_FIELD( h, box_tree, root );
      STYX_LAYOUT_FIELD( h, box_tree, count );
      STYX_LAYOUT_FIELD( h, box_tree, added );
      STYX_LAYOUT_FIELD( h, box_tree, moves );
      STYX_LAYOUT_FIELD( h, box_tree, area );
      STYX_LAYOUT_FIELD( h, box_tree, made_area );
      STYX_LAYOUT_TYPE( h, tree_item );
      STYX_LAYOUT_FIELD( h, tree_item, box );
      STYX_LAYOUT_FIELD( h, tree_item, place );
      STYX_LAYOUT_FIELD( h, tree_item, tree );
      STYX_LAYOUT_TYPE( h, box_trees );
      STYX_LAYOUT_FIELD( h, box_trees, tree );
      STYX_LAYOUT_FIELD( h, box_trees, items );
      STYX_LAYOUT_FIELD( h, box_trees, nodes );
      STYX_LAYOUT_FIELD( h, box_trees, above );
      STYX_LAYOUT_FIELD( h, box_trees, area );
      STYX_LAYOUT_FIELD( h, box_trees, made_area );
      STYX_LAYOUT_FIELD( h, box_trees, node_count );
      STYX_LAYOUT_FIELD( h, box_trees, spare_node );
      STYX_LAYOUT_FIELD( h, box_trees, rebuild_grown );
      STYX_LAYOUT_FIELD( h, box_trees, rebuild_steps );
      STYX_LAYOUT_FIELD( h, box_trees, rebuilding );
      STYX_LAYOUT_FIELD( h, box_trees, parts );
      STYX_LAYOUT_FIELD( h, box_trees, part_count );
      STYX_LAYOUT_FIELD( h, box_trees, next_part );
      return h;
    }
  } // namespace geometric
} // namespace styx
