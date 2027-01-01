# Convex hulls

This page is about building the convex hull of a point set: the two layouts and their variants, the
options of the build, the grid and sampling builders, float hulls, cutting a hull into pieces,
tolerance and memory. The builders are in `hull.h`, the cuts in `hull_cut.h`, and the hull structs
that shapes point to are in `shape.h`. Back to [the geometric layer](README.md).

- [Building a hull](#building-a-hull): the two layouts and the centroid
- [Build options](#build-options): reports, budgets, covering, merging
- [Grid hull and support sampling](#grid-hull-and-support-sampling)
- [Polygon and float hulls](#polygon-and-float-hulls)
- [Cutting a hull](#cutting-a-hull): one plane, or many pieces
- [Tolerance, storage and memory](#tolerance-storage-and-memory)

## Building a hull

There are two hulls of a point set, both built with Quickhull in an arena. `make_convex_hull` gives
the full hull, exact, with its faces as vertex lists and planes, for general use. `make_hull_data`
gives the lean hull a shape keeps, simplified within a tolerance and with only what the shape
reads, and `make_hull` places a shape of it. The shape points to the hull data and never owns it,
so many shapes can share one hull.

Every build returns the hull with its centroid: the hull's vertices are moved onto its centre of
mass, so in its own frame the centroid is 0, and the returned centroid says where that centre was
among the input points. A shape placed there covers them. The hull itself holds no placement.

```cpp
struct hull_data_placed {
  const hull_data *hull;     // nullptr when count is 0
  vec3             centroid; // the centre of mass, in the input's space
};

convex_hull_placed make_convex_hull( const vec3 *points, usize count, mem::arena_ref out,
                                     mem::arena_ref scratch,
                                     hull_interior interior = hull_interior_unknown );

hull_data_placed make_hull_data( const vec3 *points, usize count, mem::arena_ref out,
                                 mem::arena_ref scratch,
                                 hull_interior interior = hull_interior_unknown,
                                 fp64 tolerance = hull_default_tolerance ); // 1e-3

shape make_hull( const vec3 &position, const quat &rotation, const hull_data *hull,
                 fp64 radius = 0 );

const hull_data_placed b = make_hull_data( points, count, arena, scratch );
shape s = make_hull( b.centroid, quat::identity(), b.hull );
```

## Build options

Both also come with an options struct, `quickhull_options`. The same names return the hull and its
centroid; the names ending in `_reported` (`make_convex_hull_reported`, `make_hull_data_reported`,
returning `convex_hull_reported` and `hull_data_reported`) also return a report of the build (the
points it ran on after the filter of inside points, the hull's vertex and face counts and its
dimension, and on request its error: the largest distance of an input point outside the hull, which
costs about one more build; only the `_reported` names measure it). The options hold the interior
hint, the tolerance and the thresholds the build used to choose by itself: below how many points the
lean build runs on plain arrays (`hull_plain_points`, 250), from how many the broad phase runs
(`hull_broad_points`, 250) and the filter of inside points (`hull_filter_points`, by SIMD level),
and when the filter's regions stop splitting. The plain build is Quickhull without the bucketed face
mesh and the triangle merge, for the few points of shapes built at run time: it takes 0.41 to 0.61
of the time on boxes, prisms, polyhedra and noisy ones of 6 to 64 points. The defaults give the same
hulls, bit for bit, as the functions without options.

A count budget, `vertex_limit` or `face_limit`, stops a solid's build before the step that
would pass it, and the report's `budget_reached` says it did. With a budget each step adds the
furthest point of all, as Jolt and Box3D do, so the hull is the closest of that size this greedy
order gives; it lies inside the input, and the measured error says by how much the input stands
out. With a tolerance as well, whichever is reached first ends the build.

`cover` makes a count budget hold the input instead, as PhysX's default covering hull does
(`hull_cover_crop`): a box round the input on its principal axes, cut by the exact hull's planes,
furthest-standing first, until the next cut would pass the budget. With
`measure_error` the report's overshoot says how far the hull stands out.

## Grid hull and support sampling

Each layout also has an overload taking `grid_hull_options`, the exact grid hull (Bullet's idea):
the input is snapped to a uniform grid of `resolution` cells (10,216 by default, at most 65,536)
across its bounding box's longest side, points in one cell becoming one, and the exact hull of the
grid points is built with every sign test exact in fp64. Points nearly on a plane end up exactly on
it, so noisy input gives flat faces and no slivers. Its vertices are grid points: the hull and the
input stand within half a cell's diagonal of each other (the report's error and overshoot with
`measure_error`), and `build_points` counts the distinct grid points. From `filter_points` grid
points (2,000 by default, `QH_GRID_FILTER_POINTS`) Quickhull's filter of inside points runs on them
first; the hull is the same.

A third overload takes `support_sample_options`, support sampling (Bullet's btShapeHull): the
hull of the input's support points along a fixed set of directions, built by Quickhull with the
nested `quickhull` options. The directions are the integer vectors on the surface of a cube of
half side `steps`, 24 steps² + 2 of them (98 at the default of 2), the axes and diagonals among
them. The hull has at most that many vertices, all input points, so it lies inside the input;
the report's error, with `measure_error`, is against the whole input, and `build_points` counts
the distinct support points.

`coplanar_list`, off by default, is Jolt's coplanar list: a point near a face's plane but beyond
its edges waits until the rest are added, and is then dropped if the hull has come within the
tolerance of it. The lean build's own test already covers that case, so the hull hardly changes;
the option is kept for comparison.

`merge_angle`, off by default, merges neighbouring faces of the polygon hull whose
normals are within that angle, as PhysX does after its build, while the merged face stays within
`merge_distance` of flat and convex. The vertices and the error are unchanged; round hulls get
about half the faces for 1.2 to 1.7 times the build, noisy boxes far fewer for a few percent.

`hull_thin_faces` is Box3D's thin-face check, run on a finished hull rather than in the build:
it counts the faces narrower than a width (relative to half the diagonal) and gives the
narrowest, for 1 to 5% of a build's time. Box3D fails the build at 0.001 of the extent; styx's
tolerance pruning keeps faces wide, so a thin face points at thin or degenerate input, which is
worth checking on assets before they are used.

```cpp
convex_hull_placed   make_convex_hull( const vec3 *points, usize count, mem::arena_ref out,
                                       mem::arena_ref scratch, const quickhull_options &options );
hull_data_placed     make_hull_data( const vec3 *points, usize count, mem::arena_ref out,
                                     mem::arena_ref scratch, const quickhull_options &options );

convex_hull_reported make_convex_hull_reported( const vec3 *points, usize count,
                                                mem::arena_ref out, mem::arena_ref scratch,
                                    const quickhull_options &options = quickhull_options() );
hull_data_reported   make_hull_data_reported( const vec3 *points, usize count,
                                              mem::arena_ref out, mem::arena_ref scratch,
                                    const quickhull_options &options = quickhull_options() );
```

The grid and sampling overloads below come in both names too.

## Polygon and float hulls

A third layout, the polygon hull, is being evaluated against the lean one (its own shape type,
`shape_polygon_hull`). It is the lean hull's build, the same vertices and faces, stored as each
face's corner list and plane with no adjacency and no split faces, so its support always scans the
vertices and its manifold face is read straight from its list. Its face normals are stored as the
vertices are, in separate x, y and z arrays, so the manifold finds the face facing a direction with
the same SIMD scan the support uses. `make_hull` places a shape of it too.

```cpp
polygon_hull_placed   make_polygon_hull( const vec3 *points, usize count, mem::arena_ref out,
                                         mem::arena_ref scratch,
                                    const quickhull_options &options = quickhull_options() );
polygon_hull_reported make_polygon_hull_reported( ... );
```

Either layout can be stored in float: `convert_hull_dataf` and `convert_polygon_hullf` convert a
finished hull, rounding its vertices, normals and plane offsets to fp32 and copying the rest, so the
hull's arrays take about half the memory. `make_hull` places a shape of a float hull too (its own
shape types, `shape_hullf` and `shape_polygon_hullf`), and it mixes freely with every other kind. A
float hull answers as a double hull holding the widened values would, within rounding: every query
computes in fp64, widening each value as it reads it, except the scans of its vertices and face
normals, which find their candidates in fp32 and decide them in fp64 (a margin from the hull's
largest coordinate makes the answer the same). It is not bit for bit the same: its support climbs
from fewer vertices than a double hull's at some levels (256 at avx and up, 64 at v2, where its
widening scan costs more), and the climb may then pick another of tied vertices. From 320 vertices
at avx and up (112 at v1 and v2, 40 in the scalar build), where it gains on average in contact
queries, such a scan takes down to a third of the widening scan's time, less than a double hull's;
below that the scan widens. At avx and up a solid hull climbs from that size on, so there the filter
serves polygon hulls, flat hulls and face searches. The climb always widens, at up to 20% more than
a double hull (explorations/float_shapes, explorations/mixed_precision, explorations/hull_climb).

```cpp
const hull_dataf    *convert_hull_dataf( const hull_data &hull, mem::arena_ref out );
const polygon_hullf *convert_polygon_hullf( const polygon_hull &hull, mem::arena_ref out );
const hull_data     *convert_hull_data( const hull_dataf &hull, mem::arena_ref out );
const polygon_hull  *convert_polygon_hull( const polygon_hullf &hull, mem::arena_ref out );
```

The float hull is placed at the double build's centroid; the conversion keeps it. The last two
go the other way: the vertices widen exactly, the normals are normalized again in fp64 and the
polygon hull's planes recomputed through its corners, the rest copied. The double hull's supports
are the float hull's; queries that read the normals can differ by their fp32 rounding.

Float hulls of fp32 points are one call. The points are widened to fp64 in scratch, the double build
runs there up to its shared form with the options given, and the float layout is written from the
form into `out`; no double hull is written. The hull is the one the converter makes of the double
build's, bit for bit, and the centroid stays fp64, since it places the shape. Each layout has both
names and every options family:

```cpp
hull_dataf_placed      make_hull_dataf( const vec3f *points, usize count, mem::arena_ref out,
                                        mem::arena_ref scratch,
                                        hull_interior interior = hull_interior_unknown,
                                        fp64 tolerance = hull_default_tolerance );
hull_dataf_reported    make_hull_dataf_reported( const vec3f *points, usize count,
                                                 mem::arena_ref out, mem::arena_ref scratch,
                                    const quickhull_options &options = quickhull_options() );
polygon_hullf_placed   make_polygon_hullf( const vec3f *points, ... );
polygon_hullf_reported make_polygon_hullf_reported( const vec3f *points, ... );
```

## Cutting a hull

A convex hull cut by a plane gives two convex hulls, so planes are enough to break a hull into any
convex pieces. The pieces are new hulls. The one that is cut is only read, since other bodies may
use it.

```cpp
struct hull_plane {
  vec3 normal; // length 1
  fp64 offset; // dot( normal, p ) <= offset is below the plane
};

hull_halves split_hull( const hull_data &h, const hull_plane &plane, mem::arena_ref out,
                        mem::arena_ref scratch,
                        const hull_cut_options &options = hull_cut_options() );

hull_piece clip_hull( const hull_data &h, const hull_plane *planes, uint32 count,
                      mem::arena_ref out, mem::arena_ref scratch,
                      const hull_cut_options &options = hull_cut_options() );

col::slice<hull_piece> clip_hull_cells( const hull_data &h, const hull_cell *cells, uint32 count,
                                        mem::arena_ref out, mem::arena_ref scratch,
                                        const hull_cut_options &options = hull_cut_options() );
```

`split_hull` gives both sides of one plane. `clip_hull` gives the one piece that is below all of
its planes. `clip_hull_cells` gives many such pieces of one hull, one per list of planes, for a
hull that shatters.

`clip_hull_cells` makes the pieces asked for and no others, so it is up to the lists that nothing is
missing. Two ways to make lists that together fill the hull:

- Shatter it: pick points in the hull, and give each a list with the planes halfway to all the other
  points.
- Take a convex part out of it, such as a crater, whose planes are 0 to n - 1. The part is one list
  with all of them, or several when it shatters. The rest is n lists: number i is outside plane i
  (turned round) and inside planes 0 to i - 1. The first plane's piece is the largest, so begin with
  the crater's floor, and all below it stays whole.

The planes are in the hull's own space, where its centre of mass is the origin. Each piece comes
with its own centre of mass in that space, which says where to place it:

```cpp
const hull_halves r = split_hull( hull, { vec3( 1, 0, 0 ), 0.2 }, arena, scratch );
if( r.cut ) {
  // the hull was at `position` with `rotation`
  const vec3 arm = rotate( r.below.hull.centroid, rotation );
  shape      s   = make_hull( position + arm, rotation, r.below.hull.hull );
  // and moving with `velocity` and `spin`, this side moves with velocity + cross( spin, arm )
}
```

When the plane misses the hull, `cut` is false and nothing is made. The same goes for a plane that
only grazes it, and for one that would leave a piece thinner than `thinnest` in the options.
`clip_hull` instead gives the whole hull again when no plane reaches it, and a null hull when
nothing is left or the piece is too thin.

With `face_sources` in the options, each piece also says where its faces came from: the number of
the old hull's face, or that hull's face count plus the number of the plane that made it. A
renderer can keep the old faces' material and draw the new ones as the inside.

Two pieces that share a plane have the same corners along it, and their volumes add up to the
hull's. The time for both pieces of one plane, and for a hull broken into the cells round a number
of points, in us on one thread of a Ryzen 9 9950X3D, lower is better:

| Hull | One plane | 10 pieces | 30 pieces |
|---|---|---|---|
| box | 1.6 | 40 | 215 |
| rock, 23 corners | 11 | 88 | 350 |
| ball, 64 corners | 26 | 143 | 486 |

Building the pieces from their points instead takes 1.3 to 2 times as long, and moves the surface
by up to the build's tolerance (explorations/hull_cut).

## Tolerance, storage and memory

The tolerance scales with the points' coordinates. Points within it of the hull are left out,
and neighbouring triangles in one plane merge into one polygon, so a box's corners, with any
number of points inside or on its faces, give eight vertices and six square faces. Points that
span no volume give a flat polygon, a segment or a point instead of a failure.

Both hulls hold the vertices as separate x, y and z arrays, which the support function compares four
at a time, each face's normal, and each vertex's neighbours along the edges. The full hull adds each
face's vertex list and plane. The lean hull instead keeps each vertex's neighbours in turn round it
and each face's first edge, so that a face is walked along the edges when the contact manifold or
the debug mesh needs its corners, plus a start table for the support function. The vertices are
moved onto the hull's centre of mass, and the centroid the build returns says where that was among
the input points: a shape placed there covers them, to within the lean hull's tolerance. The result
is bit-identical across the levels of one FMA family.

The lean hull also splits each face of five or more corners into pieces of up to four, without
adding a vertex, so that rounding cannot stop its support climb short on a large face. Every piece
keeps the whole face's normal. The manifold starts from the first piece and grows it into the
others where needed (see [contact.md](contact.md#contact-manifolds)).

The lean hull is simplified within a tolerance: `tolerance` (1e-3 by default) times half the
points' bounding box diagonal; 0 turns it off. While Quickhull grows the hull, a point less than
that outside it so far counts as inside and is never added; the hull only grows, so such a point
stays within the tolerance of the final hull. The rest is the full hull's: the exact hull of the
points kept, coplanar triangles merged. So the lean hull lies inside the full one, by at most the
tolerance, its vertices are input points, its faces are flat to rounding and a support climb over
its edges is exact. Most points of a dense or noisy surface are never added, so it is smaller than
the full hull, and builds about as fast up to 1,000 points and faster on dense input (1.8 times on
5,000 points on a sphere, 6 times on 5,000 points on a prism). A flat side with a little noise
(scanned, remeshed, meshed in float) keeps the triangles between its kept points rather than
becoming one face; explorations/hull_repair keeps the attempts to merge such sides within the
tolerance, which cost more than they saved.

For n points, `out` gets at most 164 · n + 352 bytes for the full hull and 148 · n + 360 for the
lean one, reached when every point ends up on the hull. `scratch` has no bound as tight, since it
grows with the faces Quickhull keeps alive on the way (dead faces' slots are reused). Measured, it
needs 12 KB for 4 points, then about 750 bytes per point when every point ends up on the hull. When
most lie inside it needs about 500, and 60 to 150 from 1,000 points up (at v4), where a pass drops
them first. A growing arena is the safe choice for it.
