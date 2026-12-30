#pragma once

#include "../algo/algo.h"
#include "../memory/memory.h"
#include "../vecmath/vecmath.h"

namespace styx {
  namespace geometric {

    // The kinds of shape, all convex but the last. Each is a core in its own local space, with its
    // centre of mass at the origin and its axis along y; a shape's radius rounds the core (the
    // shape is the core plus a sphere of that radius). The values are fixed, so a debugger's number
    // maps to a name. The names carry a shape_ prefix since a plain enum's names live in namespace
    // geometric.
    enum shape_type : uint32 {
      shape_point         = 0, // a single point; with a radius, a sphere
      shape_segment       = 1, // a segment along y; with a radius, a capsule
      shape_rectangle     = 2, // a rectangle in the xz-plane; with a radius, a lozenge
      shape_disc          = 3, // a disc in the xz-plane; with a radius, a wheel
      shape_ellipse       = 4, // an ellipse in the xz-plane
      shape_box           = 5, // a box; with a radius, a rounded box
      shape_ellipsoid     = 6, // an ellipsoid
      shape_cylinder      = 7, // a cylinder along y
      shape_frustum       = 8, // a cone with its top cut off, along y; a cone when one radius is 0
      shape_hull          = 9, // the convex hull of a point set (hull_data); with a radius, rounded
      shape_polygon_hull  = 10, // a convex hull as polygons and planes (polygon_hull); rounded too
      shape_hullf         = 11, // shape_hull with its hull stored in fp32 (hull_dataf)
      shape_polygon_hullf = 12, // shape_polygon_hull stored in fp32 (polygon_hullf)
      shape_combined      = 13, // several convex shapes as one (combined_shape, combined.h);
                                // no radius of its own: the parts have theirs
    };
    struct combined_shape; // combined.h

    // From this many vertices a solid hull's support climbs rather than scans. Timed in contact
    // queries (gjk_epa_contact) between distinct hulls, each support waiting on the last, the
    // climb pays on average over spheres, ellipsoids and prisms from about 32 vertices at the
    // scalar level, 64 at v1, 96 at v2 and 310 at avx, v3 and v4, where the scan is vectorised
    // widest (each level built for its oldest CPU, Zen 5, clang and MSVC, explorations/hull_climb,
    // 2026-12-19). Each level gets its own limit by default. The climb and the scan may pick
    // different vertices on a tie, so results can then differ between levels near a limit:
    // defining STYX_HULL_CLIMB_VERTICES gives one limit at every level, its value, or 512 when it
    // is defined without one (or 1), for double and float hulls alike.
    //
    // hull_climb_verticesf is the same for float hulls (hull_dataf). Their scan widens each value
    // below the fp32 filter's threshold, so it costs more than a double hull's, and the climb pays
    // sooner: from about 256 vertices at avx and up and 64 at v2, the same as double hulls at v1
    // and the scalar level (same queries). So a float hull may climb where its widened double hull
    // scans, and pick another of tied vertices.
#if defined( STYX_HULL_CLIMB_VERTICES )
#if STYX_HULL_CLIMB_VERTICES + 0 > 1
    constexpr uint32 hull_climb_vertices  = STYX_HULL_CLIMB_VERTICES;
    constexpr uint32 hull_climb_verticesf = STYX_HULL_CLIMB_VERTICES;
#else
    constexpr uint32 hull_climb_vertices  = 512;
    constexpr uint32 hull_climb_verticesf = 512;
#endif
#elif defined( VECMATH_HAS_AVX )
    constexpr uint32 hull_climb_vertices  = 320;
    constexpr uint32 hull_climb_verticesf = 256;
#elif defined( VECMATH_HAS_SSE4 ) || defined( VECMATH_HAS_NEON )
    constexpr uint32 hull_climb_vertices  = 96;
    constexpr uint32 hull_climb_verticesf = 64;
#elif defined( VECMATH_HAS_SSE2 )
    constexpr uint32 hull_climb_vertices  = 64;
    constexpr uint32 hull_climb_verticesf = 64;
#else
    constexpr uint32 hull_climb_vertices  = 32;
    constexpr uint32 hull_climb_verticesf = 32;
#endif

    // The integral of p p^T over a body or a surface, p from an origin: what gives an inertia,
    // whose tensor is the trace times I less this.
    struct second_moments {
      fp64 xx, yy, zz, xy, yz, zx;
    };

    // The lean convex hull a shape keeps, made by make_hull_data (hull.h) in an arena: only what
    // the shape reads. A shape points to it and never owns it, so many shapes can share one. The
    // vertices are relative to the hull's centre of mass (its volume centroid; the centroid of
    // its area for a flat hull, the middle for a segment), so in its own frame the centroid is 0:
    // an input point p is at p - centroid, the centroid the build returns beside the hull
    // (hull_data_placed, hull.h), where a shape of it is placed.
    //
    // The vertices are kept as separate x, y and z arrays for the support function, padded to a
    // multiple of 4 with copies of vertex 0. Every hull has a start table: the support vertex for
    // each of 26 directions. A solid hull of hull_climb_vertices or more climbs along the edges
    // from the table's vertex for the direction instead of scanning every vertex
    // (helpers::hull_support); smaller hulls, and a hull_data filled by hand without
    // vertex_neighbours, scan. The climb is right from any start, so a table left zeroed only
    // makes it slower. It needs every face flat, so that the edges are the hull's own, as
    // make_hull_data's are.
    //
    // Faces are convex polygons, flat up to rounding (make_hull_data merges coplanar triangles),
    // counter-clockwise seen from outside, each with its outward normal. They have no vertex lists:
    // a face is walked along the edges, from its first edge u -> v, each next corner being the
    // current one's neighbour after the one before (helpers::hull_face). For that, each vertex's
    // neighbours are in turn round it: on a solid, a face with corners a, v, c has c right after a
    // in v's list. A flat hull has two faces, the polygon seen from each side; a segment or a point
    // has none. A hull_data filled by hand without face_edges or vertex_neighbours has no faces to
    // walk: the manifold then uses its support points.
    //
    // A solid hull with faces of 4 corners also keeps, for each neighbour slot, the corner across
    // the face that starts at that edge: for the neighbour w at entry k of v's list, the
    // neighbour after v round w. On a quad v -> w -> c -> z that is c, the corner opposite v, to
    // which v has no edge; on a triangle it is a neighbour of v. Where the climb stops it reads
    // these too, since a quad bent by rounding can hide a higher corner across it
    // (helpers::hull_climb). A hull of triangles, or one filled by hand, leaves it null.
    struct hull_data {
      const fp64   *x;                 // padded_count each
      const fp64   *y;                 //
      const fp64   *z;                 //
      const vec3   *normals;           // face_count, outward, length 1
      const uint32 *face_edges;        // 2 * face_count: face f's first edge, from vertex
                                       // face_edges[2 f] to vertex face_edges[2 f + 1]
      const uint32 *vertex_first;      // vertex_count + 1: vertex v's neighbours along edges are
      const uint32 *vertex_neighbours; // the entries vertex_first[v] up to vertex_first[v + 1]
      const uint32 *vertex_across;     // null, or as vertex_neighbours: the corner across the
                                       // face from v through that neighbour
      const fp32 *face_gap;            // face_count, or null when filled by hand: how far below
                                       // face f's plane the nearest corner not on f lies, over the
                                       // mean width the build gave; small when f is one of several
                                       // faces nearly in one plane, 0 on the pieces of a split
                                       // face and on a face with a corner of over 32 neighbours,
                                       // FLT_MAX with no other corner (a flat hull)
      uint32 vertex_count;
      uint32 padded_count; // vertex_count rounded up to a multiple of 4
      uint32 face_count;
      uint32 dimension;  // 3 a solid, 2 a flat polygon, 1 a segment, 0 a point
      uint32 starts[27]; // the support vertex for each direction with components in
                         // { -1, 0, 1 }, at 9 ( x + 1 ) + 3 ( y + 1 ) + z + 1 (13: d = 0)
      fp64 volume;       // 0 unless dimension is 3
      fp64 area;         // surface area: both sides of a flat hull, 0 for a segment or point
      fp64 mean_width;   // the average width over all directions, which with the volume and
                         // area gives the rounded volume, V + A r + 2 pi w r^2 + 4/3 pi r^3: the
                         // build estimates a solid's within about 2% (refine_mean_width, hull.h,
                         // makes it exact); a flat hull's, a quarter of its perimeter, and a
                         // segment's, half its length, are exact
      // The second moments of the hull's body and of its surface about its origin, from which
      // shape_mass_estimate takes its mass. 0 unless dimension is 3, or when filled by hand.
      second_moments solid;
      second_moments surface;
      // 0, or the first face split off a face of 5 or more corners (helpers::hull_split_form):
      // from it on, each face's last and first corners are the chord it shares with the piece
      // it was split from. Every piece of a split face, the first one in the face's place
      // included, has the whole face's normal.
      uint32 piece_first;
    };

    // A convex hull stored as polygons and planes (plan 9b's second layout), made by
    // make_polygon_hull (hull.h) in an arena; a shape points to it and never owns it. Its
    // vertices are as hull_data's: relative to the centre of mass, separate x, y and z arrays
    // padded to a multiple of 4 with copies of vertex 0. Its faces are convex polygons with their
    // corners listed, counter-clockwise seen from outside, and each has its outward normal and
    // its plane's offset (dot( normal, p ) == offset on the face). The normals are stored as the
    // vertices are, in separate x, y and z arrays padded to a multiple of 4 with copies of face 0,
    // so the manifold's search for the face whose normal is closest to a direction is the same
    // SIMD scan as the support's. There is no adjacency, so the support always scans the vertices
    // and the manifold's face is read from its list. A flat hull has two faces, the polygon seen
    // from each side; a segment or a point has none.
    struct polygon_hull {
      const fp64    *x;             // padded_count each
      const fp64    *y;             //
      const fp64    *z;             //
      const fp64    *nx;            // face_padded_count each: the outward normals, length 1
      const fp64    *ny;            //
      const fp64    *nz;            //
      const fp64    *offsets;       // face_count
      const uint32  *face_first;    // face_count + 1: face f's corners are
      const uint32  *face_vertices; // face_vertices[face_first[f] .. face_first[f + 1])
      const fp32    *face_gap;      // as hull_data's, but its faces are never split
      uint32         vertex_count;
      uint32         padded_count; // vertex_count rounded up to a multiple of 4
      uint32         face_count;
      uint32         face_padded_count; // face_count rounded up to a multiple of 4
      uint32         dimension;         // 3 a solid, 2 a flat polygon, 1 a segment, 0 a point
      fp64           volume;            // 0 unless dimension is 3
      fp64           area;              // as hull_data's
      fp64           mean_width;        //
      second_moments solid;             //
      second_moments surface;           //
    };

    // A hull_data with its vertices and normals stored in fp32, made from a finished hull_data
    // by make_hull_dataf (hull.h): about half the memory of a hull's coordinates and normals
    // (explorations/float_shapes). Every query still computes in fp64, widening each value as it
    // reads it or deciding in fp64 (the support's scan finds its candidates in fp32, with bound
    // as its margin), so a shape of it behaves as a shape of a hull_data holding the rounded
    // values would. Not bit for bit: the support climbs from fewer vertices than a double hull's
    // at some levels (hull_climb_verticesf), and may then pick another of tied vertices; a
    // different representation may change results within rounding. The normals are separate x, y
    // and z arrays rather than vectors, 12 bytes a face. The adjacency, the face edges and the
    // start table are the hull_data's, unchanged: rounding moves no vertex past another along an
    // edge, so the climb stays exact. The volume stays fp64, since it costs nothing.
    struct hull_dataf {
      const fp32    *x;                 // padded_count each
      const fp32    *y;                 //
      const fp32    *z;                 //
      const fp32    *nx;                // face_count each: the outward normals, length 1 to
      const fp32    *ny;                // float's rounding
      const fp32    *nz;                //
      const uint32  *face_edges;        // as hull_data's
      const uint32  *vertex_first;      //
      const uint32  *vertex_neighbours; //
      const uint32  *vertex_across;     //
      const fp32    *face_gap;          //
      uint32         vertex_count;
      uint32         padded_count;
      uint32         face_count;
      uint32         dimension;
      uint32         starts[27];
      fp32           bound; // the largest |x|, |y| or |z|: the support's fp32 scan's margin
      fp64           volume;
      fp64           area;        // as hull_data's, fp64
      fp64           mean_width;  //
      second_moments solid;       //
      second_moments surface;     //
      uint32         piece_first; // as hull_data's
    };

    // A polygon_hull with its vertices, normals and plane offsets stored in fp32, made by
    // make_polygon_hullf (hull.h), as hull_dataf is made from a hull_data. The offsets are
    // recomputed in fp64 from the rounded normal and a rounded corner before they are rounded
    // themselves, so each face's plane goes through its own stored corners to fp32's rounding.
    struct polygon_hullf {
      const fp32    *x;             // padded_count each
      const fp32    *y;             //
      const fp32    *z;             //
      const fp32    *nx;            // face_padded_count each
      const fp32    *ny;            //
      const fp32    *nz;            //
      const fp32    *offsets;       // face_count
      const uint32  *face_first;    // as polygon_hull's
      const uint32  *face_vertices; //
      const fp32    *face_gap;      //
      uint32         vertex_count;
      uint32         padded_count;
      uint32         face_count;
      uint32         face_padded_count;
      uint32         dimension;
      fp32           bound; // as hull_dataf's
      fp64           volume;
      fp64           area;       // as hull_data's, fp64
      fp64           mean_width; //
      second_moments solid;      //
      second_moments surface;    //
    };

    // The core's parameters, one member per shape_type. No member assumes where the origin is
    // relative to the geometry beyond what its comment says, so a generator can move the origin
    // (the frustum stores both cap heights).
    union shape_params {
      fp64 values[5]; // every parameter at once; shape_params p = {} zeroes them all
      struct {
        fp64 half_length; // the ends are at y = +-half_length
      } segment;
      struct {
        fp64 half_x, half_z;
      } rectangle;
      struct {
        fp64 radius;
      } disc;
      struct {
        fp64 radius_x, radius_z;
        // derived, computed by make_ellipse: its average width over all directions, a quarter
        // of its perimeter (an elliptic integral); change the radii only through make_ellipse
        fp64 mean_width;
      } ellipse;
      struct {
        fp64 half_x, half_y, half_z;
      } box;
      struct {
        fp64 radius_x, radius_y, radius_z;
        // derived, computed by make_ellipsoid: its surface area and its average width over all
        // directions (elliptic integrals); change the radii only through make_ellipsoid
        fp64 area, mean_width;
      } ellipsoid;
      struct {
        fp64 half_height, radius; // the caps are at y = +-half_height
      } cylinder;
      struct {
        // the caps' heights, bottom_y < top_y; make_frustum sets them from one height, so
        // that the origin is the centre of mass
        fp64 bottom_y, top_y;
        fp64 bottom_radius, top_radius; // either may be 0 (a cone)
      } frustum;
      struct {
        const hull_data *data; // borrowed: it must outlive the shape
      } hull;
      struct {
        // qualified: the member below takes the type's name
        const geometric::polygon_hull *data; // borrowed: it must outlive the shape
      } polygon_hull;
      struct {
        const hull_dataf *data; // borrowed: it must outlive the shape
      } hullf;
      struct {
        // qualified: the member below takes the type's name
        const geometric::polygon_hullf *data; // borrowed: it must outlive the shape
      } polygon_hullf;
      struct {
        const combined_shape *data; // borrowed: it must outlive the shape
      } combined;
    };

    // A shape in its own local space: what kind it is, its parameters (read the member type
    // names) and its rounding radius. Fill it through the generator functions below, so the type
    // and the parameters agree.
    struct shape_core {
      shape_type   type;
      fp64         radius;
      shape_params params;
    };

    // A shape placed in the world: its core turned by rotation and moved to position. position is
    // where the core's origin, its centre of mass, ends up. rotation must have length 1.
    struct shape {
      vec3       position;
      quat       rotation;
      shape_core core;
    };

    // Generator functions. They take the natural parameters, with position at the middle of the
    // shape's extent along its axis, and move the core onto its centre of mass themselves (only
    // the frustum moves; the other shapes are symmetric). Sizes must not be negative.
    shape make_point( const vec3 &position, fp64 radius = 0 );
    shape make_sphere( const vec3 &position, fp64 radius );
    shape make_segment(
      const vec3 &position, const quat &rotation, fp64 half_length, fp64 radius = 0
    );
    shape make_rectangle(
      const vec3 &position, const quat &rotation, fp64 half_x, fp64 half_z, fp64 radius = 0
    );
    shape make_disc(
      const vec3 &position, const quat &rotation, fp64 disc_radius, fp64 radius = 0
    );
    shape make_ellipse(
      const vec3 &position, const quat &rotation, fp64 radius_x, fp64 radius_z, fp64 radius = 0
    );
    shape make_box(
      const vec3 &position, const quat &rotation, const vec3 &half_extents, fp64 radius = 0
    );
    shape make_ellipsoid(
      const vec3 &position, const quat &rotation, const vec3 &radii, fp64 radius = 0
    );
    shape make_cylinder(
      const vec3 &position, const quat &rotation, fp64 half_height, fp64 cylinder_radius,
      fp64 radius = 0
    );
    // height must be above 0. position is the middle of the axis, half the height above the
    // bottom cap; the core moves so that the origin is the centre of mass, rounding included.
    shape make_frustum(
      const vec3 &position, const quat &rotation, fp64 height, fp64 bottom_radius, fp64 top_radius,
      fp64 radius = 0
    );

    // A shape of the hull made by make_hull_data, its centre of mass at position. With a radius
    // the centre of mass is still the core's (a rounded hull's true one is near it).
    shape make_hull(
      const vec3 &position, const quat &rotation, const hull_data *hull, fp64 radius = 0
    );
    // A shape of the polygon hull made by make_polygon_hull, the same way.
    shape make_hull(
      const vec3 &position, const quat &rotation, const polygon_hull *hull, fp64 radius = 0
    );
    // Shapes of the float hulls (make_hull_dataf, make_polygon_hullf), the same way. They behave
    // as shapes of double hulls holding the widened values (up to ties, see hull_dataf, and
    // EPA's bound checks, which allow half of fp32's spacing at the hull's largest coordinate),
    // and mix freely with every other kind: each query reads each shape through its own kind.
    shape make_hull(
      const vec3 &position, const quat &rotation, const hull_dataf *hull, fp64 radius = 0
    );
    shape make_hull(
      const vec3 &position, const quat &rotation, const polygon_hullf *hull, fp64 radius = 0
    );

    // The point of the shape furthest in direction d (support mapping): a point p of the shape
    // with dot( p, d ) as large as possible. d need not have length 1; for d = 0 the result is
    // some point of the core. The core version works in the core's local space. For a combined
    // shape it looks at every part.
    vec3 support( const shape_core &core, const vec3 &d );
    vec3 support( const shape &s, const vec3 &d );

    // A radius about the core's origin that holds the whole shape, with a little to spare for
    // rounding, here and in the supports it is compared with.
    fp64 bound_of( const shape_core &core );
    // Whether it is of several convex shapes. The queries take those too, and say which part they
    // found; what only makes sense for a convex shape says so.
    bool is_combined( const shape_core &core );
    // Whether a turn about its y axis leaves the shape as it is.
    bool is_round( shape_type type );

    // The volume the queries see, rounding included: by Steiner's formula, the core's volume V,
    // surface area A and mean width w (its average width over all directions) give the volume
    // rounded by r as V + A r + 2 pi w r^2 + 4/3 pi r^3, exact for every convex core. The
    // measures come from closed forms, from the ellipse's and ellipsoid's parameters (computed
    // when they are made) or from the hull. A solid hull's mean width is the build's estimate,
    // within about 2%, which moves the rounded volume by at most about 0.9% when the radius is
    // as large as the hull; refine_mean_width (hull.h) makes it exact. Placement changes nothing.
    fp64 shape_volume( const shape_core &core );
    fp64 shape_volume( const shape &s );
    // The core's own volume, without rounding: 0 for a point, a segment and the flat shapes;
    // the hull's stored volume for a hull.
    fp64 shape_volume_unrounded( const shape_core &core );
    fp64 shape_volume_unrounded( const shape &s );

    // A shape's mass properties per unit density: its volume, its centre of mass and its
    // inertia tensor about that centre, both in the core's frame (multiply the volume and the
    // tensor by the density; R I R^T with the shape's rotation gives the world frame). The
    // generators put a core's centre of mass at its origin, and the builds a hull's, but
    // rounding a lopsided hull moves it (hull_rounded_copy, hull.h, moves it back), so the centre
    // is given rather than assumed. A shape without volume has a zero centre and tensor.
    // Computed when asked; ask once per body. Closed forms but for the rounded ellipse and
    // ellipsoid, whose rounding layer is integrated by Gauss-Legendre quadrature to 1e-10 (about
    // 2 us for an ellipse, 20 us for an ellipsoid, more for long thin ones), with its nodes in
    // scratch. A hull's walks its faces and edges, with lists in scratch (about 50 bytes per face
    // corner). Both give the scratch back; other shapes don't touch it.
    struct mass_properties {
      fp64 volume;  // shape_volume( core ), or the unrounded volume
      vec3 centre;  // the centre of mass in the core's frame
      mat3 inertia; // about centre, in the core's frame, per unit density
    };
    mass_properties shape_mass_properties( const shape_core &core, mem::arena_ref scratch );
    mass_properties shape_mass_properties( const shape &s, mem::arena_ref scratch ); // placement
                                                                                     // changes
                                                                                     // nothing
    mass_properties shape_mass_properties_unrounded(
      const shape_core &core, mem::arena_ref scratch
    );
    mass_properties shape_mass_properties_unrounded( const shape &s, mem::arena_ref scratch );

    // The same in a few ns for a solid hull, from what its build keeps (hull_data::solid and
    // surface), where the exact one walks all of it: about 5 us at 24 vertices. Without a radius it
    // is exact up to rounding. With one the volume is shape_volume's, the centre is taken to stay
    // at the origin, and the inertia is close: over 2,000 hulls, boxes and flat ones among them, it
    // was off by 0.5% on the mean and 4.4% at most with a radius of 5% of the hull's reach, 1.3%
    // and 6.3% at 10%, 3% and 10% at 20%. Other shapes get the exact one.
    mass_properties shape_mass_estimate( const shape_core &core, mem::arena_ref scratch );
    mass_properties shape_mass_estimate( const shape &s, mem::arena_ref scratch );

  } // namespace geometric
} // namespace styx

#include "shape.inl"
