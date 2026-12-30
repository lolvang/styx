#pragma once

#include "box_tree.h"
#include "cast.h"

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
    //   const shape table[5] = { top, leg, leg, leg, leg }; // where they are in any one space
    //   const combined_placed t = make_combined( table, 5, arena, scratch );
    //
    // A core is centred on its centre of mass, and a shape says where that is. Here it is the same
    // twice over: each part is a shape, placed in the combined shape's own space, whose origin is
    // the centre of mass of all the parts together.
    //
    // Parts should touch or overlap little: where two overlap, the mass counts twice.
    //
    // The queries on shapes take convex ones only. Two combined shapes touch where their parts do,
    // which can be in many places, so a caller asks which parts are close (find_part_pairs) and
    // then contact() or manifold() for each pair of them.
    struct combined_shape {
      const shape    *parts;
      const fp64     *bounds; // per part: none of its points is further from the origin
      const box_node *nodes;  // a tree of the parts' boxes: the root first, each before those below
                              // it. A child is a node, or box_leaf | a part's number
      uint32          count, node_count;
      axis_box        box;   // of all the parts
      fp64            bound; // no point is further from the origin
      mass_properties mass;  // of all the parts, per unit density; the centre is 0
    };

    // One placed in the world, as a shape is a placed core. It borrows the parts, which must
    // outlive it: many can share them.
    struct combined_placed {
      vec3                  position; // where its origin, its centre of mass, is
      quat                  rotation; // of length 1
      const combined_shape *combined;
    };

    // The most parts that one can have.
    constexpr uint32 most_parts = 65535;
    constexpr uint32 no_part    = 0xFFFFFFFFu;

    // Makes one of parts that are placed in the same space, and says where in it that is: its
    // position is their common centre of mass, its rotation none. So a body made of it lies where
    // the parts did.
    //
    // densities, one for each part, tells how heavy they are to each other; nullptr for all the
    // same. The mass of a rounded hull is shape_mass_estimate's. Parts without any volume count by
    // where their boxes are, and the whole then has none.
    //
    // The hulls stay the caller's: only the parts are copied. Takes sizeof( shape ) + 8 bytes per
    // part from `out`, at most 224 more for each, and sizeof( combined_shape ). Scratch holds up
    // to 260 bytes per part and is given back. About 0.1 us per part.
    combined_placed make_combined(
      const shape *parts, uint32 count, mem::arena_ref out, mem::arena_ref scratch,
      const fp64 *densities = nullptr
    );

    // A part where it is in the world.
    shape part_of( const combined_placed &c, uint32 part );

    // A box that holds it: the eight boxes of the root turned, not the smallest one.
    axis_box box_of( const combined_placed &c );

    // How near parts are looked for: within `reach` of each other now, or on the way if A goes by
    // move_a and B by move_b, or only one of them does.
    struct parts_reach {
      fp64 reach  = 0;
      vec3 move_a = vec3( 0, 0, 0 );
      vec3 move_b = vec3( 0, 0, 0 );
    };

    // The parts of A that may be so near to a convex shape B, by their boxes: rising, and none is
    // missed. The boxes are compared both along A's axes and along B's own, so that a floor that A
    // stands askew on isn't near to all of it.
    //
    // The list is the arena's last block, for the caller to give back: 4 bytes for each, and up to
    // twice that and 256 more while it is made.
    col::slice<uint32> find_parts(
      const combined_placed &a, const shape &b, const parts_reach &r, mem::arena_ref arena
    );

    // The same for two combined ones: pairs of their parts, sorted by A's, then B's. The arena's
    // last block, with a list of some of B's parts before it.
    struct part_pair {
      uint32 a, b;
    };
    col::slice<part_pair> find_part_pairs(
      const combined_placed &a, const combined_placed &b, const parts_reach &r, mem::arena_ref arena
    );

    // The part that a ray or a moving shape meets first, the lowest of those met at once, and how
    // (cast_ray, cast). The combined shape stands still. no_part, and missed, when it meets none.
    struct part_ray {
      uint32  part;
      ray_res hit;
    };
    struct part_cast {
      uint32   part;
      cast_res hit;
    };
    part_ray  cast_ray( const vec3 &from, const vec3 &move, const combined_placed &c );
    part_cast cast(
      const shape &a, const shape_motion &move_a, const combined_placed &b,
      const cast_options &o = cast_options()
    );

    // The part closest to a shape of those within `reach` of it, and distance( s, part ). Any part
    // whose core overlaps the shape's is closer than one that doesn't. The status is gjk_beyond,
    // and there is no part, when none is within the reach.
    struct part_distance {
      uint32       part;
      distance_res d;
    };
    part_distance distance_within( const shape &s, const combined_placed &c, fp64 reach );
  } // namespace geometric
} // namespace styx

#if defined( _MSC_VER )
#pragma warning( pop )
#endif

#include "combined.inl"
