#pragma once

#include "hull_cut.h"

namespace styx {
  namespace geometric {

    // Shapes of any kind cut by planes: hull_cut.h's operations for a placed shape, with planes in
    // the world, whose pieces are placed shapes too. How a shape is cut depends on its kind:
    //
    // - a box cut along its sides, and a cylinder or frustum cut straight across its axis, gives
    //   shapes of the same kind,
    // - everything else gives hulls. A round shape is made into flat faces first, inside the
    //   shape, with its corners on the surface: it loses a little volume and never grows,
    // - a shape that no plane reaches is its own piece, as it was.
    //
    // A radius that rounds a solid (a box, cylinder, frustum, ellipsoid or hull) is kept: the core
    // is cut the radius short of the plane, so the piece, rounded again, ends at the plane. The
    // edges along a cut come out rounded too, which leaves a groove between two pieces, and a
    // piece thinner than twice the radius is nothing. A radius that is the shape's body (a sphere,
    // capsule, lozenge or wheel) is made into flat faces with the rest, and the pieces have none.
    //
    // Shapes without a volume are not cut: points, segments and flat shapes without a radius, and
    // flat hulls with or without one. Nor are combined shapes: cut each of their parts.

    // The parts of a shape's surface, for face_source. A hull's are its faces.
    enum shape_part : uint32 {
      shape_part_round  = 0, // what is curved: a sphere, a cylinder's side, a rounding
      shape_part_x_down = 1, // the flat sides, by the way they face in the shape's own space:
      shape_part_x_up   = 2, // a box has all six, a cylinder its caps, y_down and y_up
      shape_part_y_down = 3,
      shape_part_y_up   = 4,
      shape_part_z_down = 5,
      shape_part_z_up   = 6,
      shape_part_count  = 7,
    };
    // How many parts: the hull's face_count, or shape_part_count for the other kinds.
    uint32 shape_parts( const shape_core &core );

    struct shape_cut_options {
      // The thinnest piece wanted, measured straight in from each of its new faces. 0 keeps all.
      fp64 thinnest = 0;
      // Two limits on the flat faces made of a round shape; the first one reached decides.
      // max_error is how good they need to be: how far inside the shape they may lie, in its
      // units. 0 takes 3% of its radius, which gives a cylinder 16 sides. max_corners is what
      // they may cost: the time of a cut follows the number of corners, and a sphere needs far
      // more of them than a cylinder for the same error, so past this many the faces lie
      // further inside than max_error says. 0 sets no limit; a shape that needs more even with
      // four sides round it gets those.
      fp64   max_error   = 0;
      uint32 max_corners = 64;
      // Whether the pieces say where their faces came from (shape_piece::face_source).
      bool face_sources = false;
    };

    struct shape_piece {
      bool left; // false: nothing is left, and `placed` is not to be used
      // Where the piece is in the world. A hull made for it is in `out`; a shape that wasn't
      // reached still points to the hull it had.
      shape placed;
      // One per part of the piece (shape_parts), or nullptr when not asked for: the part of the
      // cut shape it is from, or that shape's shape_parts plus the number of the plane that made
      // it.
      const uint32 *face_source;
    };

    // The two sides of a plane. `cut` is false when the plane misses the shape, or would leave a
    // side with nothing or a piece thinner than wanted; the shape is then whole and nothing is
    // made.
    struct shape_halves {
      shape_piece below;
      shape_piece above;
      bool        cut;
    };

    // Each plane is in the world, its normal of length 1: dot( normal, p ) <= offset is below it.
    //
    // Memory: `out` gets the pieces' hulls, as make_hull_data's, and their face sources. scratch
    // is as hull_cut.h's, for the hull or the flat faces of the round shape, and given back before
    // returning unless both are the same arena.
    shape_halves split_shape(
      const shape &s, const hull_plane &plane, mem::arena_ref out, mem::arena_ref scratch,
      const shape_cut_options &options = shape_cut_options()
    );

    // What is left of the shape below all of the planes.
    shape_piece clip_shape(
      const shape &s, const hull_plane *planes, uint32 count, mem::arena_ref out,
      mem::arena_ref scratch, const shape_cut_options &options = shape_cut_options()
    );

    // clip_shape for many pieces of one shape, one per cell, in the same order: the pieces asked
    // for and no others (clip_hull_cells tells how to make cells that fill a shape).
    col::slice<shape_piece> clip_shape_cells(
      const shape &s, const hull_cell *cells, uint32 count, mem::arena_ref out,
      mem::arena_ref scratch, const shape_cut_options &options = shape_cut_options()
    );

    // The shape as a hull (shape_hull), as the cuts see it: flat faces inside it by the options'
    // max_error and max_corners, the only two it reads. A solid's rounding radius is kept, and a
    // box is exact. A shape that is one already, or that has no volume, is given back as it is.
    shape make_hull_of(
      const shape &s, mem::arena_ref out, mem::arena_ref scratch,
      const shape_cut_options &options = shape_cut_options()
    );

  } // namespace geometric
} // namespace styx

#include "shape_cut.inl"
