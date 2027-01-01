#pragma once

#include "box_tree.h"
#include "cast.h"
#include "contact.h"
#include "manifold.h"

#if defined( _MSC_VER )
// MSVC warns of the padding that the alignment of mat3 and quat gives.
#pragma warning( push )
#pragma warning( disable : 4324 )
#endif

namespace styx {
  namespace geometric {
    // Several convex shapes that hold together as one, for what isn't convex: a table, a bowl, a
    // block with a crater in it.
    //
    //   const shape parts[5] = { top, leg, leg, leg, leg }; // where they are in any one space
    //   const shape table    = make_combined( parts, 5, arena, scratch );
    //
    // It is one more kind of shape (shape_combined), which borrows this as a hull shape does its
    // hull: it must outlive the shapes of it, and many can share it.
    //
    // A core is centred on its centre of mass, and a shape says where that is. Here it is the same
    // twice over: each part is a shape, placed in the combined shape's own space, whose origin is
    // the centre of mass of all the parts together.
    //
    // Parts should touch or overlap little: where two overlap, the mass counts twice.
    //
    // The queries take it as they do any shape: boxes, rays, casts, distances and contacts, the
    // last three also between two combined ones. They run the convex query on the parts that the
    // tree leaves and say which part an answer is of. Two shapes can touch at many of their parts,
    // so contact() (contact.h) gives a list, and manifold() (manifold.h) one with a manifold for
    // each normal along which they touch.
    //
    // The core's radius is 0 as it is made. What is added to it grows every part by as much, in the
    // queries but not in the mass.
    struct combined_shape {
      const shape    *parts;
      const fp64     *bounds; // per part: none of its points is further from the origin
      const axis_box *boxes;  // per part: its box in the part's own space
      const box_node *nodes;  // a tree of the parts' boxes: the root first, each before those below
                              // it. A child is a node, or box_leaf | a part's number
      uint32          count, node_count;
      axis_box        box;   // of all the parts
      fp64            bound; // no point is further from the origin
      mass_properties mass;  // of all the parts, per unit density; the centre is 0
    };

    // What a combined core is of.
    const combined_shape &combined_of( const shape_core &core );
    // How many convex shapes a core is of: 1 unless it is combined.
    uint32 part_count( const shape_core &core );
    // One of them, where it is in the world. A convex shape is its own part 0.
    shape part_of( const shape &s, uint32 part );

    // The most parts that one can have.
    constexpr uint32 most_parts = 65535;
    constexpr uint32 no_part    = 0xFFFFFFFFu;

    // Makes one of parts that are placed in the same space, and says where in it that is: its
    // position is their common centre of mass, its rotation none. So a body made of it lies where
    // the parts did.
    //
    // densities, one for each part, tells how heavy they are to each other; nullptr for all the
    // same. The parts must be convex. The mass of a rounded hull is shape_mass_estimate's. Parts
    // without any volume count by where their boxes are, and the whole then has none.
    //
    // The hulls stay the caller's: only the parts are copied. Takes sizeof( shape ) + 56 bytes per
    // part from `out`, at most 224 more for each, and sizeof( combined_shape ). Scratch holds up
    // to 260 bytes per part and is given back. About 0.1 us per part.
    shape make_combined(
      const shape *parts, uint32 count, mem::arena_ref out, mem::arena_ref scratch,
      const fp64 *densities = nullptr
    );

    // How near parts are looked for: within `reach` of each other now, or on the way if A goes by
    // move_a and B by move_b, or only one of them does.
    struct parts_reach {
      fp64 reach  = 0;
      vec3 move_a = vec3( 0, 0, 0 );
      vec3 move_b = vec3( 0, 0, 0 );
    };

    // The parts of A, a combined shape, that may be so near to a convex shape B, by their boxes:
    // rising, and none is missed. The boxes are compared both along A's axes and along B's own, so
    // that a floor that A stands askew on isn't near to all of it.
    //
    // The list is the arena's last block, for the caller to give back: 4 bytes for each, and up to
    // twice that and 256 more while it is made.
    col::slice<uint32> find_parts(
      const shape &a, const shape &b, const parts_reach &r, mem::arena_ref arena
    );

    // The same for any two shapes: pairs of their parts, sorted by A's, then B's. Two convex ones
    // are a pair wherever they are. The arena's last block, with a list of parts before it.
    struct part_pair {
      uint32 a, b;
    };
    col::slice<part_pair> find_part_pairs(
      const shape &a, const shape &b, const parts_reach &r, mem::arena_ref arena
    );

  } // namespace geometric
} // namespace styx

#if defined( _MSC_VER )
#pragma warning( pop )
#endif

#include "combined.inl"
