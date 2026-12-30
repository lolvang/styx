#pragma once

#include "../collections/collections.h"
#include "hull.h"

namespace styx {
  namespace geometric {

    // Convex hulls cut by planes, fast enough to break bodies during play. A convex hull cut by a
    // plane gives two convex hulls, so planes are enough to break one into any convex pieces. The
    // pieces are new hulls: the one that is cut is only read, since other bodies may use it.
    //
    // The cut works on the hull's faces: each is kept, dropped or shortened, and the edges left
    // open along the plane make a new face. A piece's corners are therefore the hull's own, or lie
    // on its edges, and pieces that share a plane share their corners along it. Building each
    // piece again from its points takes 1.3 to 2 times as long (explorations/hull_cut).
    //
    // Corners within a millionth of the hull's mean width of a plane count as on it and stay where
    // they are, or an edge could come out so short that rounding decides its direction. A plane
    // that cuts off less than a proper face of the hull is taken as not cutting it.
    //
    // Only solids are cut (dimension 3), with their faces to walk, as make_hull_data's have.

    // The side dot( normal, p ) <= offset is below the plane, in the hull's own space, where its
    // centre of mass is the origin. The normal has length 1.
    struct hull_plane {
      vec3 normal;
      fp64 offset;
    };

    struct hull_cut_options {
      // The thinnest piece wanted, measured straight in from each of its new faces, in the hull's
      // units. 0 keeps every piece, down to a millionth of the hull.
      fp64 thinnest = 0;
      // Whether the pieces say where their faces came from (hull_piece::face_source).
      bool face_sources = false;
    };

    struct hull_piece {
      // The piece and its centre of mass in the cut hull's space: a body at position p with
      // rotation q leaves the piece at p + rotate( q, centroid ). The hull is nullptr when nothing
      // is left.
      hull_data_placed hull;
      // One per face of the piece (its hull's face_count), or nullptr when not asked for: the face
      // of the cut hull that it is a part of, or that hull's face_count plus the number of the
      // plane that made it. It is for what goes with the faces, such as a material and texture
      // coordinates. A face that is stored in several (hull_data::piece_first) counts as the first
      // of them, both here and in the hull that was cut.
      const uint32 *face_source;
    };

    // The two sides of a plane. `cut` is false when the plane misses the hull, or would leave a
    // piece thinner than wanted: no hull is made then, and the one given is still whole.
    struct hull_halves {
      hull_piece below;
      hull_piece above;
      bool       cut;
    };

    // Memory, for a piece with n corners: `out` gets what make_hull_data gives it, and 4 bytes per
    // face with face_sources. scratch takes about 230 bytes per corner of the hull that is cut,
    // 350 more for each plane that reaches it and 550 per corner of the piece, given back before
    // returning unless both are the same arena.
    hull_halves split_hull(
      const hull_data &h, const hull_plane &plane, mem::arena_ref out, mem::arena_ref scratch,
      const hull_cut_options &options = hull_cut_options()
    );

    // What is left of the hull below all of the planes, the whole hull again when none reaches
    // it. The order of the planes doesn't matter for the piece; the work is least when the ones
    // that cut off most come first.
    hull_piece clip_hull(
      const hull_data &h, const hull_plane *planes, uint32 count, mem::arena_ref out,
      mem::arena_ref scratch, const hull_cut_options &options = hull_cut_options()
    );

    // One piece to cut out of a hull: what is below all of its planes.
    struct hull_cell {
      const hull_plane *planes;
      uint32            count;
    };

    // clip_hull for many pieces of one hull, whose faces are then read only once. One piece per
    // cell, in the same order, in `out`; a face_source counts the planes of its own cell.
    //
    // It makes the pieces asked for and no others: a part of the hull that is in no cell is gone,
    // and one that is in two cells is in both pieces. The cells fill the hull when each plane
    // between two of them is given to both, turned round for one. To keep all that lies outside a
    // convex cell with planes 0 to n - 1, add n cells: number i outside plane i (turned round) and
    // inside planes 0 to i - 1. A piece thinner than wanted is left out, so with `thinnest` there
    // can be thin gaps, but never an overlap.
    //
    // The pieces don't depend on each other: to use several threads, share the cells out between
    // calls, each with arenas of its own.
    col::slice<hull_piece> clip_hull_cells(
      const hull_data &h, const hull_cell *cells, uint32 count, mem::arena_ref out,
      mem::arena_ref scratch, const hull_cut_options &options = hull_cut_options()
    );

  } // namespace geometric
} // namespace styx

#include "hull_cut.inl"
