#pragma once
#include "../collections/collections.h"
#include "gjk.h"

namespace styx {
  namespace geometric {
    // The contact between two shapes: how far apart they are or how deep they overlap, the
    // normal and the points. GJK finds the distance between the cores; the radii are added
    // exactly, so an overlap within the radii (shallow) comes from GJK alone. Only when the
    // cores themselves overlap (deep) does EPA (the expanding polytope algorithm) find the
    // depth, on a polytope it builds in the scratch arena and gives back before returning.
    //
    // The margin keeps most contacts out of EPA: a box, cylinder or frustum whose radius is below
    // it is treated as its core moved in by the difference plus that much radius, so the query
    // sees the shape with its edges and corners rounded by the margin, and the cores only overlap
    // once the shapes are more than the margin deep. The stored shapes don't change. Shapes
    // without volume can't move in, and ellipsoids and hulls are used as they are. 0 turns it
    // off, and then the results are those of the exact shapes.

    enum contact_status : uint32 {
      contact_separated = 0, // the shapes are apart: distance > 0
      contact_shallow   = 1, // they overlap, the cores don't: distance <= 0 is minus the depth
      contact_deep      = 2, // the cores overlap too; EPA found the depth
    };

    // point_a - point_b == normal * distance, up to rounding, in every status.
    struct contact_res {
      contact_status status;
      bool           converged;     // false: GJK or EPA stopped before its tolerance
      bool           chosen_normal; // deep with cores that have no volume between them (two
                                    // segments crossing, discs in one plane, spheres with one
                                    // centre): the normal is the one along which the cores
                                    // need no move, picked with the direction given
      uint32 gjk_iterations;
      uint32 epa_iterations;
      fp64   distance; // radii and margin included; minus the depth when they overlap
      vec3   point_a;  // A's surface point: the closest, or the deepest inside B
      vec3   point_b;  // B's surface point
      vec3   normal;   // length 1, from B towards A: moving A by -distance * normal
                       // makes the shapes touch
    };

    // `direction` is a guess of the normal (last frame's, for example); 0 starts from the shapes'
    // positions. Memory: only a deep contact uses `scratch`, as measured 20 to 32 KB and at
    // most about 60 KB (at EPA's 128-iteration limit), all given back before returning.
    //
    // Accuracy: on boxes and hulls EPA ends on a face of A - B and the depth is exact to rounding;
    // on curved cores it converges slowly and stops within 1e-9 of the depth, relative, or at 128
    // iterations with converged false (about 1 in 400 deep pairs of curved shapes in the tests).
    contact_res gjk_epa_contact(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin = 0.01,
      const vec3 &direction = vec3( 0, 0, 0 )
    );
  } // namespace geometric
} // namespace styx

#include "contact.inl"
