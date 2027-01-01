#pragma once
#include "../collections/collections.h"
#include "gjk.h"

namespace styx {
  namespace geometric {
    // The contact between two shapes: whether they overlap, how deep, the normal and the points.
    // Two queries give it. convex_contact() is the default: MPR on the cores first, which ends the
    // query for shapes that are apart, then GJK or EPA only when the answer needs them, started
    // from what MPR found. gjk_epa_contact() runs GJK for the distance between the cores, then EPA
    // when the cores overlap; it is the one to use when the distance of separated shapes is
    // needed. Both add the radii exactly, so an overlap within the radii (shallow) needs no EPA.
    // EPA (the expanding polytope algorithm) builds its polytope in the scratch arena and gives
    // it back before returning.
    //
    // The margin keeps most contacts out of EPA: a box, cylinder or frustum whose radius is below
    // it is treated as its core moved in by the difference plus that much radius, so the query
    // sees the shape with its edges and corners rounded by the margin, and the cores only overlap
    // once the shapes are more than the margin deep. The stored shapes don't change. Shapes
    // without volume can't move in, and ellipsoids and hulls are used as they are. 0 turns it
    // off, and then the results are those of the exact shapes.

    enum contact_status : uint32 {
      contact_separated = 0, // the shapes are apart: distance > 0, beyond rounding
      contact_shallow   = 1, // they touch or overlap, the cores don't: distance <= 0 is minus the
                             // depth (an exact touch may come out a few ulps above 0)
      contact_deep = 2,      // the cores overlap too; EPA found the depth
    };

    // point_a - point_b == normal * distance, up to rounding, when the shapes overlap, and from
    // gjk_epa_contact() also when they are apart; the others give no distance for separated
    // shapes, and then distance, points and normal are 0, unless it was given a motion.
    struct contact_res {
      contact_status status;
      bool           converged;     // false: GJK or EPA stopped before its tolerance
      bool           chosen_normal; // deep with cores that have no volume between them (two
                                    // segments crossing, discs in one plane, spheres with one
                                    // centre): the normal is the one along which the cores
                                    // need no move, picked with the direction given
      uint32 mpr_iterations;        // convex_contact() only
      uint32 gjk_iterations;
      uint32 epa_iterations;
      uint16 part_a, part_b; // from contact(): which of A's and B's parts; else 0
      fp64   distance;       // radii and margin included; minus the depth when they overlap
      vec3   point_a;        // A's surface point: the closest, or the deepest inside B
      vec3   point_b;        // B's surface point
      vec3   normal;         // length 1, from B towards A: moving A by -distance * normal
                             // makes the shapes touch
    };

    // These two take convex shapes, which touch in one place; a combined one is reported through
    // STYX_MEM_FAIL, then abort. contact() below takes any.
    //
    // `direction` is a guess of the normal (last frame's, for example); 0 starts from the shapes'
    // positions. Memory: only a deep contact uses `scratch`, about 63 KB (EPA's lists, sized
    // at once for its 128-iteration limit, of which a query touches only what it uses), all
    // given back before returning.
    //
    // Accuracy: on boxes and hulls EPA ends on a face of A - B and the depth is exact to rounding;
    // on curved cores it converges slowly and stops within 1e-9 of the depth, relative, or at 128
    // iterations with converged false (about 1 in 400 deep pairs of curved shapes in the tests).
    contact_res gjk_epa_contact(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin = 0.01,
      const vec3 &direction = vec3( 0, 0, 0 )
    );

    // The default contact query for convex shapes: the same result as gjk_epa_contact() for shapes
    // that overlap, and status separated with nothing else for shapes that are apart. MPR runs on
    // the cores; a support point more than the radii below the origin's side proves the shapes
    // apart and ends the query. When MPR finds the origin inside the cores, its tetrahedron starts
    // EPA; when the cores are apart but maybe within the radii, GJK started from MPR's support
    // points decides, and gives the shallow depth. As measured on the thesis's shapes: about 50
    // against 900 ns for pairs that are apart, 25% faster for resting shallow contacts, within 2%
    // of gjk_epa_contact() for deep ones. Memory and accuracy as gjk_epa_contact().
    //
    // With a motion, shapes that are apart but could come together by it also get their distance,
    // points and normal, still with status separated; the normal stays 0 for those that are too
    // far apart. It is the same one run: MPR and GJK judge each direction they try by how far the
    // shapes come together along it, and go on from what they have for the distance.
    contact_res convex_contact(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin = 0.01,
      const vec3 &direction = vec3( 0, 0, 0 ), const contact_motion *motion = nullptr
    );

    // Every place where two shapes of any kind touch: convex_contact() of each two of their parts
    // that do, sorted by A's part, then B's. A table on a floor has four, one for each leg. A
    // convex shape is its own only part, so two of those have one contact or none.
    //
    // With a motion, those that are apart but could come together are there too, with status
    // separated.
    //
    // The list is the arena's last block, for the caller to give back, with the pairs of parts it
    // looked at before it: 8 bytes for each and up to 24 more, and while it runs
    // sizeof( contact_res ) for each and what convex_contact() takes.
    col::slice<contact_res> contact(
      const shape &a, const shape &b, mem::arena_ref arena, fp64 margin = 0.01,
      const vec3 &direction = vec3( 0, 0, 0 ), const contact_motion *motion = nullptr
    );
  } // namespace geometric
} // namespace styx

#include "contact.inl"
