#pragma once

#include "../collections/collections.h"
#include "shape.h"

namespace styx {
  namespace geometric {

    // The side dot( normal, p ) <= offset is below the plane, in the hull's own space, where its
    // centre of mass is the origin. The normal has length 1.
    struct hull_plane {
      vec3 normal;
      fp64 offset;
    };

    // What a caller knows of its points, for make_convex_hull and make_hull_data: whether some may
    // lie inside the hull (a cloud, a mesh's vertices with inner ones) or none do (points sampled
    // on a surface). It changes only the speed, never the hull: a wrong answer costs time, no more.
    enum hull_interior : uint32 {
      hull_interior_unknown = 0, // decided by the point count: from a few hundred points the
                                 // passes that drop inside points run, and stop early where
                                 // they drop little
      hull_interior_none = 1,    // every point is on the hull: those passes are skipped, as on
                                 // such input they are pure cost
      hull_interior_some = 2,    // some points lie inside; as unknown so far (no input measured
                                 // yet runs faster with other choices)
    };

    // A convex hull with its faces, made by make_convex_hull in an arena. The vertices are kept
    // as separate x, y and z arrays, padded to a multiple of 4 with copies of vertex 0, and moved
    // onto the hull's centre of mass (its volume centroid; the centroid of its area for a flat
    // hull, the middle for a segment): an input point p is at p - centroid, the centroid the
    // build returns beside the hull.
    //
    // Faces are convex polygons (coplanar triangles merged), counter-clockwise seen from
    // outside, each with its outward normal and its plane. A flat hull has two faces, the
    // polygon seen from each side; a segment or a point has none. Each vertex has its neighbours
    // along the edges.
    struct convex_hull {
      const fp64   *x;                 // padded_count each
      const fp64   *y;                 //
      const fp64   *z;                 //
      const vec3   *normals;           // face_count, outward, length 1
      const fp64   *offsets;           // face_count: dot( normal, p ) == offset on the face
      const uint32 *face_first;        // face_count + 1: face f's vertices are the entries
      const uint32 *face_vertices;     // face_first[f] up to face_first[f + 1] here
      const uint32 *vertex_first;      // vertex_count + 1: vertex v's neighbours along edges are
      const uint32 *vertex_neighbours; // the entries vertex_first[v] up to vertex_first[v + 1]
      uint32        vertex_count;
      uint32        padded_count; // vertex_count rounded up to a multiple of 4
      uint32        face_count;
      uint32        dimension;  // 3 a solid, 2 a flat polygon, 1 a segment, 0 a point
      fp64          volume;     // 0 unless dimension is 3
      fp64          area;       // surface area: both sides of a flat hull, 0 for a segment or point
      fp64          mean_width; // the average width over all directions: estimated for a solid
                                // (refine_mean_width makes it exact), exact otherwise
    };

    // What every build returns: the hull and where it stands. A hull's vertices are relative to
    // its centre of mass, so its own centroid is 0; `centroid` is that centre in the input's
    // space, where a shape of the hull is placed (make_hull, shape.h) to cover the input points.
    // The hull itself holds no placement, so many shapes can share it. The builds named
    // ..._reported also return a report of the build (hull_build_report below).
    struct convex_hull_placed {
      const convex_hull *hull;     // nullptr when count is 0
      vec3               centroid; // the centre of mass, in the input's space
    };

    struct hull_data_placed {
      const hull_data *hull;     // nullptr when count is 0
      vec3             centroid; //
    };

    struct polygon_hull_placed {
      const polygon_hull *hull;     // nullptr when count is 0
      vec3                centroid; //
    };

    // The convex hull of `count` points, written to `out` (the work memory goes to `scratch`,
    // which may be the same arena). Quickhull, with a tolerance that scales with the points'
    // coordinates: points within it of the hull are left out, and neighbouring triangles in one
    // plane are merged into one polygon face, so a box's corners give six square faces.
    //
    // Points that span no volume give a flat hull (a convex polygon), a segment or a point, as
    // convex_hull::dimension says. nullptr when count is 0.
    //
    // Memory, for n points: `out` gets at most 164 * n + 352 bytes, reached when every point
    // ends up on the hull (fewer hull vertices, less). `scratch` has no bound as tight: it grows
    // with the faces Quickhull keeps alive on the way, which depends on the points. As measured:
    // about 25 KB at least (its lists grow in 1 and 4 KB blocks), then about 490 bytes per point
    // when every point ends up on the hull, 430 for points on two rings and 50 when most points lie
    // inside. From hull_filter_points points (1,000 at v4, 2,000 at v3, never below), unless
    // `interior` is hull_interior_none, a pass that drops points inside the hull first adds 60 to
    // 80 bytes per point (room for the survivors and its lists), kept through the build. A growing
    // arena, or a fixed one with room to spare, is the safe choice; a fixed arena that runs out
    // stops through STYX_MEM_FAIL.
    //
    // `interior`: whether some points may lie inside the hull (hull_interior above).
    convex_hull_placed make_convex_hull(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      hull_interior interior = hull_interior_unknown
    );

    // make_hull_data's default tolerance, relative to half the points' bounding box diagonal.
    constexpr fp64 hull_default_tolerance = 1e-3;

    // The lean hull a shape keeps (hull_data, shape.h) of `count` points: only the parts a
    // shape reads (no face lists and no planes), built without the steps only those need. Place
    // a shape of it with make_hull at the returned centroid to cover the input points.
    //
    // Unlike make_convex_hull's, it is simplified within a tolerance: `tolerance` (1e-3 by
    // default) times half the points' bounding box diagonal. While Quickhull grows the hull, a
    // point within the tolerance of a face (not only of its plane: past a sharp edge a point
    // can be far from the hull and still near every plane) counts as inside and is never added;
    // the hull only grows, so it stays within the tolerance of the final hull. The rest is
    // make_convex_hull's: the exact hull of the points kept, coplanar triangles merged. So the
    // hull never stands outside the input, the input stands at most the tolerance outside it,
    // its faces are flat to rounding and its edges meet in turn round every vertex, so a support
    // climb over them is exact. Most of the points on a noisy or densely sampled surface are
    // never added, which makes it both smaller and faster to build than make_convex_hull's; a
    // flat side with a little noise keeps the triangles between its kept points rather than
    // becoming one face.
    //
    // Memory, for n points: `out` gets at most 148 bytes per hull vertex plus 360. `scratch` as
    // make_convex_hull's, plus the face lists, which the full hull writes to `out`, and up to
    // about 220 bytes per hull vertex for the face gaps, given back. `interior` as
    // make_convex_hull's.
    //
    // `tolerance`: relative to half the bounding box's diagonal, as above. The default,
    // hull_default_tolerance, leaves out most points of a side with noise of 1e-4 on a unit box. 0
    // turns the simplification off: the hull then has make_convex_hull's vertices and faces, only
    // coplanar triangles merged.
    hull_data_placed make_hull_data(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      hull_interior interior = hull_interior_unknown, fp64 tolerance = hull_default_tolerance
    );

    // From this many points Quickhull starts with the broad phase (quickhull_options): the points
    // furthest in 14 directions give the tolerance and the first simplex and are added first, so
    // the first pass drops the points inside. Where it is faster on average, over six kinds of
    // input (points in a ball, on a sphere, in a cube, on an ellipsoid, a prism, a slab) and over
    // the CPU levels, building distinct hulls in a warm arena (each level built for its oldest
    // CPU, Zen 5, clang, 2026-12-16): on average it pays from about 200 points; with AVX from
    // about 100, at v1 and v2 from about 250 to 400, and at the scalar level not up to 5,000. One
    // size for every level, since the broad phase changes the hull's bits (its face order and
    // rounding, not its shape) and every level of an FMA set must give the same bits. Defining
    // QH_BROAD_POINTS sets another default.
#if !defined( QH_BROAD_POINTS )
#define QH_BROAD_POINTS 250
#endif
    constexpr usize hull_broad_points = QH_BROAD_POINTS;

    // Below this many points the lean build (make_hull_data, make_polygon_hull, the lean
    // convex_hull) runs on plain arrays (quickhull_options::plain_points): the same algorithm
    // and tolerance without the bucketed mesh and the triangle merge, in 0.41 to 0.61 of the
    // time on simple shapes of 6 to 64 points (boxes, prisms, polyhedra, noisy ones) and about
    // 0.55 on spheres up to 128 (make_polygon_hull, warm). Where many points lie inside, the
    // broad phase and the filter beat it from about 500 points, so it stops where the broad
    // phase starts (Zen 5, clang, native, 2026-12-18, explorations/hull_plain). Input thinner
    // than 32 tolerances goes to the lean build. Defining QH_PLAIN_POINTS sets another default;
    // 0 turns it off.
#if !defined( QH_PLAIN_POINTS )
#define QH_PLAIN_POINTS QH_BROAD_POINTS
#endif
    constexpr usize hull_plain_points = QH_PLAIN_POINTS;

    // From this many points a filter drops points that are surely inside the hull before the
    // build (quickhull_options). It gives the same hull either way. Below v3 its pass is a plain
    // loop, and with each level built for its oldest CPU it costs 2-25% at every size up to
    // 20,000 points, so it is off there; at v3 it breaks even at about 2,000 and at v4 at about
    // 600 (warm builds, geometric mean over six kinds of points, Zen 5, clang, 2026-12-16).
    // Without it the scratch grows where many points lie inside: a 1,000-point lattice pushes
    // 407 KB instead of 45 KB. Defining QH_FILTER_POINTS sets one default for every level.
#if !defined( QH_FILTER_POINTS )
#if defined( VECMATH_HAS_AVX512 )
#define QH_FILTER_POINTS 1000
#elif defined( VECMATH_HAS_AVX2 ) || defined( VECMATH_HAS_NEON )
#define QH_FILTER_POINTS 2000
#else
#define QH_FILTER_POINTS ( ~usize( 0 ) )
#endif
#endif
    constexpr usize hull_filter_points = QH_FILTER_POINTS;

    // How a count budget meets the input (quickhull_options::cover). Without a cover the build
    // stops adding points: the hull's vertices are input points and it lies inside them. The
    // covering hull is PhysX's: its vertices are new points and it holds the input, standing out
    // of it by the report's overshoot. (Plane shifting, PhysX's other cover, was dropped on
    // 2026-12-19: it held the input no better than the budget hull, and a version that did took
    // several budget builds for what the crop gives in one.)
    enum hull_cover : uint32 {
      hull_cover_none = 0, // stop adding at the budget (Jolt, Box3D)
      hull_cover_crop = 1, // PhysX's default: a box round the input on its principal axes, cut
                           // each time by the exact hull's plane it stands furthest beyond,
                           // until the next cut would pass the budget or none stands out by
                           // more than the tolerance. Holds the input; needs
                           // a vertex budget of at least a box's 8 (smaller ones count as 8);
                           // a face budget counts the cropped box's faces, at least 6
    };

    // How a Quickhull build runs, for the make_convex_hull and make_hull_data that take options.
    // The defaults build the same hulls, bit for bit, as the functions without options. Fields
    // that change only the speed are marked so; the others can change the hull's bits.
    struct quickhull_options {
      // Whether some points may lie inside (hull_interior). hull_interior_none skips the filter
      // and the broad phase. Speed only.
      hull_interior interior = hull_interior_unknown;

      // make_hull_data's simplification, relative to half the points' bounding box diagonal:
      // points within it of the hull are never added (make_hull_data). 0 turns it off.
      // make_convex_hull builds the exact hull and ignores it.
      fp64 tolerance = hull_default_tolerance;

      // Below this many points the lean build runs on plain arrays (hull_plain_points), unless a
      // budget or coplanar_list is set. Changes the hull's bits and may keep or drop another
      // point within the tolerance; 0 turns it off.
      usize plain_points = hull_plain_points;

      // The broad phase runs from this many points (hull_broad_points). Changes the hull's bits,
      // not its shape.
      usize broad_points = hull_broad_points;

      // The filter of inside points runs from this many points (hull_filter_points). A region of
      // it splits at most filter_levels times, and stops under filter_region_points points or
      // when a level drops under 1 / filter_stop of its points. Speed only.
      usize  filter_points        = hull_filter_points;
      uint32 filter_levels        = 8;
      uint32 filter_region_points = 16;
      uint32 filter_stop          = 8;

      // Measure the build's error into the report (hull_build_report::error): each input point
      // climbs the faces to the one a ray from the centre leaves through, and a point outside
      // searches the faces it lies above. It adds 0.3 to 1.5 times the build's own time (balls
      // and spheres of 100 to 20,000 points, Zen 5, v4, 2026-12-17).
      bool measure_error = false;

      // A count budget for a solid, 0 for none: the build stops before the step that would take
      // the hull over vertex_limit vertices or face_limit faces (counted as the triangles of the
      // build, so the merged faces may be fewer), and reports budget_reached. With a budget each
      // step adds the furthest point of all, rather than going face by face, and the broad phase
      // is off, so even a budget never reached gives other bits than none. The hull's vertices
      // are input points, so it lies inside them, and measure_error says how far the input
      // stands outside. With a tolerance too, the first reached ends the build. Limits under 4
      // count as 4; flat input ignores them.
      uint32 vertex_limit = 0;
      uint32 face_limit   = 0;

      // How the count budget meets the input (hull_cover). A covering hull is built as the
      // exact hull (tolerance 0) of its new vertices, so the tolerance only says when a cut
      // no longer counts. Off without a budget, and for flat input.
      hull_cover cover = hull_cover_none;

      // Jolt's coplanar list, for the lean build with a tolerance: a point that stands at most
      // the tolerance above its face but not within the tolerance of the hull (beyond the face's
      // edges) waits on a list instead of being added at once. Once every face's points are
      // added, the list is handed to the hull as it then is: the points it has come within the
      // tolerance of are dropped, the rest added. Fewer such points become vertices; the error
      // bound is the same. Off by default; ignored with a count budget.
      bool coplanar_list = false;

      // The angle merge, PhysX's after its build, for make_polygon_hull only (the layout that never
      // climb, so their faces need not be flat): neighbouring faces whose normals are within
      // merge_angle (radians) of their group's become one polygon, as long as the group's corners
      // stay within merge_distance of one plane (relative to half the hull's bounding box diagonal)
      // and its outline convex. Corners that make the outline concave by less than merge_distance
      // are left out of the polygon; they stay vertices, as do those inside a merged face, and
      // stand at most merge_distance above its plane. The vertices, and so support, volume and the
      // error, are unchanged. 0 turns it off.
      fp64 merge_angle    = 0;
      fp64 merge_distance = hull_default_tolerance;
    };

    // What a build made and did.
    struct hull_build_report {
      usize  input_points; // the points given
      usize  build_points; // the points the build ran on, after the filter of inside points
      uint32 vertex_count; // the hull's
      uint32 face_count;   // the hull's
      uint32 dimension;    // 3 a solid, 2 a flat polygon, 1 a segment, 0 a point
      fp64   error;        // with measure_error, the largest distance of an input point
                           // outside the hull, in the points' units (0 for the exact
                           // hull, to rounding); -1 when not measured
      bool budget_reached; // the count budget, not the tolerance, ended the build
      fp64 overshoot = -1; // with measure_error, the largest distance of the hull outside
                           // the input: 0 unless it covers (hull_cover); -1 when not
                           // measured
    };

    // A build's result with its report: the ..._placed result's hull and centroid, and the
    // report.
    struct convex_hull_reported {
      const convex_hull *hull; // nullptr when count is 0
      vec3               centroid;
      hull_build_report  report;
    };

    struct hull_data_reported {
      const hull_data  *hull; // nullptr when count is 0
      vec3              centroid;
      hull_build_report report;
    };

    struct polygon_hull_reported {
      const polygon_hull *hull; // nullptr when count is 0
      vec3                centroid;
      hull_build_report   report;
    };

    // make_convex_hull and make_hull_data with options. The plain names return the hull and its
    // centroid; the names ending in _reported also return the report, and only they measure the
    // error (measure_error is ignored by the plain names, whose result has no report). Memory as
    // the functions without options; the filter's share only when it runs. Measuring the error
    // pushes to scratch, and gives back before returning, 16 bytes per face corner, 8 per vertex,
    // 16 per face and 1.5 KB of start faces; for make_hull_data 4 more per face corner, vertex
    // and face.
    convex_hull_placed make_convex_hull(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    );
    hull_data_placed make_hull_data(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    );
    convex_hull_reported make_convex_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options = quickhull_options()
    );
    hull_data_reported make_hull_data_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options = quickhull_options()
    );

    // The hull as polygons and planes (polygon_hull, shape.h; plan 9b's second layout): the
    // vertices, each face's corner list, normal and plane, no adjacency; the normals as separate
    // x, y and z arrays, so the manifold's face search is a SIMD scan. Built as make_hull_data
    // builds the lean hull, so the options and the tolerance mean the same and it has the same
    // vertices and faces; it is the lean hull's faces stored as lists instead of walks. Memory in
    // out: the vertices, 40 bytes per face (the normals rounded up to 4 faces) and 4 per face
    // corner.
    polygon_hull_placed make_polygon_hull(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options = quickhull_options()
    );
    polygon_hull_reported make_polygon_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options = quickhull_options()
    );

    // From this many distinct grid points the grid hull runs Quickhull's filter of inside points
    // on them before its exact build (grid_hull_options::filter_points); the hull is the same.
    // On inputs with inside points it takes 0.44-0.80 of the time from 2,000 points; on surface
    // points it drops nothing and costs 2-20% more. Defining QH_GRID_FILTER_POINTS sets another
    // default.
#if !defined( QH_GRID_FILTER_POINTS )
#define QH_GRID_FILTER_POINTS 2000
#endif
    constexpr usize hull_grid_filter_points = QH_GRID_FILTER_POINTS;

    // The exact grid hull, Bullet's idea (plan 9b's third builder family): the input is snapped
    // to a uniform grid of `resolution` cells across its bounding box's longest side, points in
    // one cell becoming one point, and the exact hull of those grid points is built with no
    // tolerance at all: every sign test is exact, so points nearly on a plane become exactly on
    // it and nearly coplanar faces exactly one polygon. Noisy input thus gives flat faces and no
    // slivers. The vertices are grid points, not input points: each lies within half a cell's
    // diagonal of the input point it came from, so the hull may stand outside the input and the
    // input outside it by up to that (the report's overshoot and error, with measure_error).
    // Bullet builds by divide and conquer in 128-bit arithmetic; this builds by Quickhull in
    // fp64, exact up to a resolution of 65,536 (larger values are clamped to it). Flat input, a
    // line or one point after snapping go to Quickhull at tolerance 0. The report's
    // build_points is the number of distinct grid points. The layouts and memory are as the
    // Quickhull overloads'; scratch also takes about 70 bytes per input point, given back.
    struct grid_hull_options {
      fp64 resolution    = 10216; // cells across the longest side (Bullet's), 1 to 65,536
      bool measure_error = false; // the report's error and overshoot
      // The filter of inside points runs on the grid points from this many; 0 always, SIZE_MAX
      // never. Same hull; speed only.
      usize filter_points = hull_grid_filter_points;
    };

    convex_hull_placed make_convex_hull(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    );
    hull_data_placed make_hull_data(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    );
    polygon_hull_placed make_polygon_hull(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    );
    convex_hull_reported make_convex_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    );
    hull_data_reported make_hull_data_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    );
    polygon_hull_reported make_polygon_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    );

    // Support sampling, Bullet's btShapeHull (plan 9b's fourth builder family): the hull of the
    // input's support points in a fixed set of directions, built by Quickhull with the options
    // given. The directions are the integer vectors on the surface of a cube of half side
    // `steps`, 24 steps^2 + 2 of them (26, 98, 218, 386 for steps 1 to 4), the axes and the
    // diagonals always among them, so the hull keeps the input's bounding box. Directions of a
    // step count divide into those of its multiples, so doubling the steps never loses a point.
    // The hull has at most as many vertices as directions, all input points, so it lies inside
    // the input; the report's error says how far the input stands outside. Finding the support
    // points takes one dot product per point and direction; Quickhull then runs on the few found,
    // whose number is the report's build_points. With measure_error the error is against the
    // whole input; the overshoot is 0, or with a covering Quickhull (hull_cover) the cover's own
    // overshoot against the support points' hull, which is at least the true one. The layouts
    // and memory are as the Quickhull overloads'; scratch also takes about 36 bytes per
    // direction and 1 byte per input point, given back.
    struct support_sample_options {
      uint32            steps = 2; // the cube's half side, 1 to 64: 98 directions
      quickhull_options quickhull; // the support points' hull; its measure_error is unused
      bool              measure_error = false; // the report's error and overshoot
    };

    convex_hull_placed make_convex_hull(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &sample
    );
    hull_data_placed make_hull_data(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &sample
    );
    polygon_hull_placed make_polygon_hull(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &sample
    );
    convex_hull_reported make_convex_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &sample
    );
    hull_data_reported make_hull_data_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &sample
    );
    polygon_hull_reported make_polygon_hull_reported(
      const vec3 *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &sample
    );

    // The thin-face check, Box3D's, on a finished hull: Box3D fails a build with a face
    // narrower than 0.001 of its extent; here it is a separate check, for testing assets before
    // they are used. A face's width is, over its edges, the furthest corner from the edge's
    // line, at the edge where that is least (a triangle's least height). Widths are relative to
    // half the hull's bounding box diagonal. The tolerance pruning of make_hull_data and the
    // layouts built like it keeps faces wide, so a thin face points at thin or degenerate
    // input. About 1 to 5% of a build's time.
    struct hull_thin_report {
      uint32 thin_faces;    // the faces narrower than the width asked for
      fp64   thinnest_face; // the narrowest face's width; -1 when the hull isn't a solid
    };

    // The float hulls (hull_dataf and polygon_hullf, shape.h) of a finished hull, built by any
    // of the functions above: the vertices and normals rounded to fp32, the split pieces' corners
    // lowered again in fp32, the polygon hull's planes put through each face's furthest rounded
    // corner, the rest copied. The centroid the build returned
    // places the float hull too. Build the double hull in scratch and convert it into out, so
    // only the float one stays. Memory in out, besides the struct itself and alignment: for
    // hull_dataf 12 bytes per padded vertex, 24 per face (normals, face edges and gaps), 4 per
    // vertex plus 4 (vertex_first) and 4 per vertex neighbour (two per edge), 4 more per neighbour
    // when the hull has faces of 4 corners (vertex_across); for polygon_hullf 12 per padded vertex,
    // 12 per padded face, 12 per face (offsets, face_first and gaps) plus 4, and 4 per face corner.
    const hull_dataf    *convert_hull_dataf( const hull_data &hull, mem::arena_ref out );
    const polygon_hullf *convert_polygon_hullf( const polygon_hull &hull, mem::arena_ref out );

    // The double hulls of float hulls, the other way: the vertices widened exactly, the normals
    // widened and normalized again in fp64 (a split face's pieces keep sharing their face's
    // normal), the polygon hull's plane offsets recomputed in fp64 as the corners' largest
    // distance along the normal, the adjacency, face lists, start table and counts copied. The
    // supports are the float hull's (the same vertices and start table); queries that read the
    // normals may differ from the float hull's by the normals' fp32 rounding. The float hull's
    // centroid places the double one too. Memory in out: as the double builds' hulls of the same
    // counts.
    const hull_data    *convert_hull_data( const hull_dataf &hull, mem::arena_ref out );
    const polygon_hull *convert_polygon_hull( const polygon_hullf &hull, mem::arena_ref out );

    // The float hulls of fp32 points, in one call: the points widened to fp64 in scratch, the
    // double build up to its shared form there with the options given, and the float layout
    // written from the form into out; no double hull is written. The hull is the one
    // convert_hull_dataf or convert_polygon_hullf makes of the double build's, bit for bit:
    // every choice is the double build's on the same values, the vertices the widened points
    // less the centroid rounded to fp32 (the split pieces' corners lowered again in fp32); the
    // centroid stays fp64, since it places the shape. The report is the double build's. Memory:
    // out gets the float hull as the converter's; scratch, besides the double build's own, the
    // widened points (24 bytes per point) and an fp64 copy of the vertices and normals (24
    // bytes per padded vertex and per face), all given back unless out and scratch are one
    // arena, where they stay below the float hull.
    struct hull_dataf_placed {
      const hull_dataf *hull;     // nullptr when count is 0
      vec3              centroid; // the centre of mass, in the input's space
    };

    struct polygon_hullf_placed {
      const polygon_hullf *hull;     // nullptr when count is 0
      vec3                 centroid; //
    };

    struct hull_dataf_reported {
      const hull_dataf *hull; // nullptr when count is 0
      vec3              centroid;
      hull_build_report report;
    };

    struct polygon_hullf_reported {
      const polygon_hullf *hull; // nullptr when count is 0
      vec3                 centroid;
      hull_build_report    report;
    };

    hull_dataf_placed make_hull_dataf(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      hull_interior interior = hull_interior_unknown, fp64 tolerance = hull_default_tolerance
    );
    hull_dataf_placed make_hull_dataf(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options
    );
    polygon_hullf_placed make_polygon_hullf(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options = quickhull_options()
    );
    hull_dataf_reported make_hull_dataf_reported(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options = quickhull_options()
    );
    polygon_hullf_reported make_polygon_hullf_reported(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const quickhull_options &options = quickhull_options()
    );
    hull_dataf_placed make_hull_dataf(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    );
    polygon_hullf_placed make_polygon_hullf(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    );
    hull_dataf_reported make_hull_dataf_reported(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    );
    polygon_hullf_reported make_polygon_hullf_reported(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const grid_hull_options &options
    );
    hull_dataf_placed make_hull_dataf(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    );
    polygon_hullf_placed make_polygon_hullf(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    );
    hull_dataf_reported make_hull_dataf_reported(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    );
    polygon_hullf_reported make_polygon_hullf_reported(
      const vec3f *points, usize count, mem::arena_ref out, mem::arena_ref scratch,
      const support_sample_options &options
    );

    hull_thin_report hull_thin_faces( const convex_hull &hull, fp64 width );
    hull_thin_report hull_thin_faces( const polygon_hull &hull, fp64 width );
    // This walks the faces into lists in scratch first, given back after: 4 bytes per face
    // corner and per face.
    hull_thin_report hull_thin_faces( const hull_data &hull, fp64 width, mem::arena_ref scratch );

    // Replaces a solid hull's mean width, which its build estimates from 32 directions (within
    // about 2%; within 0.1% on rounded hulls), with the exact value: half the sum over its edges
    // of length times the angle between the two faces, over 2 pi. It walks every edge and takes
    // an arctangent at each, about 40 us on a hull of 900 vertices, which is why the builds don't.
    // A flat hull's, a segment's and a point's are exact already and stay as they are. The mean
    // width matters only to a rounded hull's volume (V + A r + 2 pi w r^2 + 4/3 pi r^3). A float
    // hull's is computed in fp64 from its widened values. Scratch: the face lists, the corners'
    // twins and the normals in fp64, given back after.
    void refine_mean_width( convex_hull &hull, mem::arena_ref scratch );
    void refine_mean_width( hull_data &hull, mem::arena_ref scratch );
    void refine_mean_width( polygon_hull &hull, mem::arena_ref scratch );
    void refine_mean_width( hull_dataf &hull, mem::arena_ref scratch );
    void refine_mean_width( polygon_hullf &hull, mem::arena_ref scratch );
    // The hull a hull shape points to, changed in place for every shape that shares it (the
    // shape holds it const; it was made non-const in an arena). Nothing for the other shapes,
    // whose measures are exact.
    void refine_mean_width( const shape &s, mem::arena_ref scratch );

    // A copy of a built hull for one rounding radius, moved so that the hull rounded by that
    // radius has its centre of mass at the copy's origin. The builds centre a hull on its own
    // centre of mass, but rounding a lopsided hull moves it (the added layer is centred on the
    // surface, not the volume), so a shape of the base hull with a radius turns about a point
    // a little off its centre of mass. The copy's vertices are the base's less s, the rounded
    // hull's centre of mass in the base's frame, and its planes are moved to match; its centroid
    // is the base's plus s, where make_hull places a shape of it with that radius to cover the
    // same body as the base placed at its own centroid. Its mean width is exact (as
    // refine_mean_width's), and its volume and area are the base's. One base can have a copy per
    // radius in use, each shared by any number of shapes; radius 0 gives an exact copy.
    //
    // Moving the vertices rounds them anew, so the copy of a lean hull lowers the corners of its
    // split faces again, as the build does: support queries on it are as good as on the base.
    //
    // The copy has new vertices (and, for the polygon layouts, plane offsets) in `out` and shares
    // everything else with the base: its normals, faces and adjacency, so the base's memory must
    // outlive it. The work walks the faces and edges as shape_mass_properties does, for the volume
    // and first moment only, with lists in scratch given back after. A null base hull gives a null
    // copy.
    hull_data_placed hull_rounded_copy(
      const hull_data_placed &base, fp64 radius, mem::arena_ref out, mem::arena_ref scratch
    );
    polygon_hull_placed hull_rounded_copy(
      const polygon_hull_placed &base, fp64 radius, mem::arena_ref out, mem::arena_ref scratch
    );
    hull_dataf_placed hull_rounded_copy(
      const hull_dataf_placed &base, fp64 radius, mem::arena_ref out, mem::arena_ref scratch
    );
    polygon_hullf_placed hull_rounded_copy(
      const polygon_hullf_placed &base, fp64 radius, mem::arena_ref out, mem::arena_ref scratch
    );

  } // namespace geometric
} // namespace styx

#include "hull.inl"
