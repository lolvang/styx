# Geometry

The geometric layer is convex shapes and the queries between them: the shapes and their support
functions, convex hulls built from point sets, distance and intersection, contacts and contact
manifolds, meshes for debug drawing and scenes as text. It is what a physics engine asks about
two bodies, without the engine.

Everything is in the namespace `styx::geometric`; vectors and quaternions are `styx` types.
Include `src/geometric/geometric.h`, or the single header `single_headers/styx_geometric.h`. It
builds on [vecmath](../vecmath/README.md), [memory](../memory/README.md),
[collections](../collections/README.md), [threads](../threads/README.md),
[algo](../algo/README.md) and [batch](../batch/README.md). [physics](../physics/README.md) is built
on top of it.

- [Example](#example): two shapes to a contact manifold
- [Shapes](#shapes) and their support functions, volume and mass properties
- [Which query to use](#which-query-to-use)
- [Combined shapes](#combined-shapes), of several convex parts
- [Cutting shapes](#cutting-shapes), to break bodies
- [Small helpers](#small-helpers), [shapes as bytes](#shapes-as-bytes) and [files](#files)
- [hulls.md](hulls.md): convex hulls of point sets
- [contact.md](contact.md): distance, intersection, contact, manifolds and MPR
- [drawing.md](drawing.md): debug meshes and scene files

## Example

A box sunk 1 mm into the ground, and the points that hold it up:

```cpp
#include "styx_geometric.h"
#include <cstdio>

using namespace styx;
namespace geo = styx::geometric;

int main() {
  // work memory for the queries: 64 KB at first, in steps of 64 KB, at most 64 MB
  mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 26 );

  const geo::shape ground =
    geo::make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 5, 0.5, 5 ) );
  const geo::shape box =
    geo::make_box( vec3( 0, 0.499, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) );

  const geo::manifold_res m = geo::convex_manifold( box, ground, scratch );
  for( uint32 i = 0; i < m.count; ++i ) {
    const geo::manifold_point &p = m.points[i];
    std::printf( "%g %g %g  distance %g\n", p.point_a.x, p.point_a.y, p.point_a.z, p.distance );
  }
  std::printf( "normal %g %g %g\n", m.normal.x, m.normal.y, m.normal.z );

  // next frame: hand the result back as a history
  const geo::manifold_history h = geo::manifold_history_of( m, box, ground );
  const geo::manifold_res     n =
    geo::convex_manifold( box, ground, scratch, 0.01, vec3( 0, 0, 0 ), h );
  std::printf( "count %u, frames reused %u\n", n.count, n.still_frames );
}
```

It prints four points at distance -0.001 with the normal (0, 1, 0), each 0.01 (the default
margin) in from the box's corners, and then that the second call reused them.

## Shapes

`styx::geometric::shape` is a convex shape placed in the world: a core in its own local space,
turned by a unit quaternion and moved to a position. The core is one of a fixed set of kinds,
each origin-centred with its axis along y, plus a rounding radius: the shape is the core grown by
a sphere of that radius, so a point with a radius is a sphere and a segment with one a capsule.
The three kinds after the hull are other ways of storing one (see [hulls.md](hulls.md)).

```cpp
enum shape_type { shape_point, shape_segment, shape_rectangle, shape_disc, shape_ellipse,
                  shape_box, shape_ellipsoid, shape_cylinder, shape_frustum, shape_hull,
                  shape_polygon_hull, shape_hullf, shape_polygon_hullf };

struct shape {
  vec3       position; // where the core's origin, its centre of mass, is
  quat       rotation; // length 1
  shape_core core;     // type, radius and params
};

shape make_box( const vec3 &position, const quat &rotation, const vec3 &half_extents,
                fp64 radius = 0 );
// ... one generator function per kind (make_point, make_segment, ..., make_frustum),
// plus make_sphere( position, radius )

vec3 support( const shape &s, const vec3 &d );         // furthest point in direction d, world
vec3 support( const shape_core &core, const vec3 &d ); // the same in the core's own space
```

Shapes are plain structs, made with the generator functions, which take the natural sizes and
the middle of the shape along its axis as the position. Rectangles, discs and ellipses lie in
the xz-plane; segments, cylinders and frustums run along y. Each core's origin is its centre of
mass, so the position is where the centre of mass ends up. For the symmetric kinds that is the
middle; a frustum (a cone when one radius is 0) has its centre of mass below the middle when it
narrows upwards, and its generator moves the core onto it, rounding included, and the position
with it.

The support function returns the point of the shape furthest in a direction, the one input that
distance and collision algorithms such as GJK need from a shape. The direction need not have
length 1. A shape is 128 bytes, aligned to 32.

The volume comes from functions, not a stored field, so the shape doesn't grow for it:

```cpp
fp64 shape_volume( const shape &s );            // the volume the queries see, rounding included
fp64 shape_volume_unrounded( const shape &s );  // the core alone; 0 for a point, segment, flat core
// ... and the same for a shape_core
```

The rounded volume follows from Steiner's formula: a convex core with volume V, surface area A
and mean width w (its average width over all directions), grown by a radius r, has the volume
V + A r + 2π w r² + 4/3 π r³. The three measures don't depend on the radius, so the volume stays
right when the radius changes. They are closed forms for most kinds. The ellipse's perimeter and
the ellipsoid's surface area are elliptic integrals (Carlson's RG), computed when those shapes are
made and kept in their parameters. Hulls store their volume, area and mean width when they are
built.

A solid hull's mean width is an estimate from 32 directions, within about 2%, which moves a
rounded hull's volume by at most about 0.9% when the radius is as large as the hull. Making it
exact walks every edge, which would add 20 to 45% to a large hull's build, so it is a separate
call: `refine_mean_width( hull, scratch )`, or the same on a hull shape.

A body for a solver needs more than the volume: its centre of mass and its inertia tensor. Those
come per unit density, so the caller multiplies the volume and the tensor by its density:

```cpp
struct mass_properties {
  fp64 volume;  // shape_volume( core ), or the unrounded volume
  vec3 centre;  // the centre of mass in the core's frame
  mat3 inertia; // about centre, in the core's frame, per unit density
};
mass_properties shape_mass_properties( const shape &s, mem::arena_ref scratch );
mass_properties shape_mass_properties_unrounded( const shape &s, mem::arena_ref scratch );
// ... and the same for a shape_core
```

The tensor is in the core's frame; R I Rᵀ with the shape's rotation gives the world's. Most kinds
have closed forms. The shapes of revolution (sphere, capsule, cylinder, frustum, disc) revolve
their rounded half cross-section about the axis. The box and lozenge split into the core, slabs,
quarter cylinders and eighths of a ball. A hull is a fan of tetrahedra, and its rounding splits into
a prism on each face, a wedge of a cylinder on each edge and a sector of a ball at each corner.
The rounded ellipse and ellipsoid have no closed form. Their rounding layer, a tube round the
ellipse's rim or a shell over the ellipsoid, is integrated by Gauss-Legendre quadrature over the
rim or the surface, with the points doubled from 16 until two counts agree to 1e-10. That takes
about 1.5 µs for an ellipse and 18 µs for an ellipsoid of moderate proportions, and up to
milliseconds for ones 1000 times longer than they are thin. Ask once per body, when it is made.

A hull keeps what its mass needs from its build: the second moments of its body and of its surface,
96 bytes. `shape_mass_estimate` takes the same three from them in about 11 ns, whatever the hull's
size, where the exact walk takes 1.4 µs at 8 vertices, 5 at 24 and 56 at 256. Without a radius it
is exact up to rounding. With one the volume is `shape_volume`'s, the centre is taken to stay at the
origin, and the inertia is close, because how far out the edges and corners lie isn't kept.

How far the inertia tensor is off the exact one, in % of its size, over 2,000 random hulls (one in
five a box). The radius is a share of the hull's reach, its furthest point from the centre of mass.
Lower is better.

| Radius | Mean | Worst |
|---|---|---|
| 1% | 0.03 | 1.1 |
| 5% | 0.5 | 4.4 |
| 10% | 1.3 | 6.3 |
| 20% | 3.0 | 10 |
| 40% | 5.2 | 16 |

Other shapes get their exact mass from it, and so do flat hulls and hulls filled by hand.

Only hulls and the rounded ellipse and ellipsoid use the scratch, and give it back. The centre is
returned rather than assumed at the origin because rounding a lopsided hull moves its centre of
mass: the added layer's centre is the surface's centroid, not the volume's. `hull_rounded_copy(
base, radius, out, scratch )` makes a copy of a built hull for one rounding radius, its vertices
moved so the rounded body's centre is at its origin. Its returned centroid is where to place a shape
of it, covering the same body as the base placed at its own centroid. It costs about a third to
four fifths of a build on large hulls and almost nothing on small ones, and it shares the base's
faces, so the base must outlive it.

## Which query to use

All of them take convex shapes of any kind, and most take [combined ones](#combined-shapes) too.
[contact.md](contact.md) has their results, costs and accuracy.

| You want to know | Call |
|---|---|
| whether they touch or overlap | `intersect`, the default |
| the same, shapes with small or no radii | `mpr_intersect` |
| the same, overlapping shapes with large radii | `gjk_intersect` |
| cheaply, that they are far apart along a direction | `distance_along` |
| how far apart they are, and the closest points | `distance` |
| the point of a shape nearest to a point | `nearest_surface` |
| when and where moving shapes first touch | `cast` |
| where a ray enters a shape | `cast_ray` |
| depth, normal and points of an overlap | `contact`, the default; `convex_contact` for just one |
| the same, and the distance when apart | `gjk_epa_contact` |
| a rough depth, with no memory | `mpr_penetration` |
| up to four points or a few more, to rest one on the other | `manifold`, `convex_manifold` |
| the same, for round or noisy hull sides | `cap_manifold`, `convex_cap_manifold` |

## Casts

A cast tells when shapes that move first touch, and where. Asking whether they overlap after each
step misses a fast one: a bullet is before the wall in one step and behind it in the next.

```cpp
const geo::shape bullet = geo::make_sphere( vec3( -5, 0, 0 ), 0.01 );
const geo::shape wall   = geo::make_box( vec3( 0, 0, 0 ), quat::identity(), vec3( 0.001, 2, 2 ) );

// 1 km/s for a 60th of a second, at a wall 2 mm thick that stands still
const geo::shape_motion flight = geo::make_motion( bullet, vec3( 1000.0 / 60, 0, 0 ) );
const geo::shape_motion still  = geo::make_motion( wall, vec3( 0, 0, 0 ) );

const geo::cast_res hit = geo::cast( bullet, flight, wall, still );
// hit.time: the share of the motion before they touch; hit.normal: ( -1, 0, 0 )
```

Both shapes may move and turn. The time runs from 0 to 1 over the motion, and `shape_at` gives a
shape as it is at a time. The cast stops when the shapes are between half of the option `touch` and
all of it apart, 0.1 mm unless you say otherwise, so the normal and the closest points are those of
two shapes that are not yet in each other. Shapes that overlap from the start give no normal: ask
`contact`.

`cast_ray` is the same for a point against a shape that stands still. It gives where the ray enters
and the surface's normal there. Spheres and boxes without radius have formulas of their own, and all
other kinds go through the cast.

## Boxes along the axes

`axis_box.h` has the smallest box along the world's axes that holds a shape. Whether two boxes meet
is far cheaper to find out than whether two shapes do, so it is a good first question. The physics
layer's broad phase is built on it.

```cpp
struct axis_box  { vec3 lower, upper; };
struct axis_boxf { vec3f lower, upper; }; // rounded outwards, for comparing many at once

axis_box box_of( const shape &s );
axis_box grown( axis_box b, fp64 by );                         // more to every side
axis_box swept( axis_box b, const vec3 &d );                   // with all it passes as it goes d
axis_box joined( const axis_box &a, const axis_box &b );       // holds both
bool     boxes_meet( const axis_box &a, const axis_box &b );   // a shared side counts
bool     in_box( const vec3 &p, const axis_box &b, fp64 gap ); // within gap of it
```

`rounded_out` turns a box into floats so that boxes that met still do. `bound_of( core )`, in
`shape.h`, gives a radius about the core's origin that holds the whole shape instead, which stays
right however the shape turns.

## Trees of boxes

`box_tree.h` finds which of many boxes meet a given one without comparing them all. The boxes lie
in a tree with eight to a node, and a search compares all eight at once. The physics layer keeps
its bodies in such trees.

You know an item by its slot, a number below the room that the trees were made with. A `box_trees`
holds two trees, for items that you want to search apart, such as those that stand still and those
that move. An item is in one of them or in none.

```cpp
geometric::box_trees trees = geometric::make_box_trees( 10000, 1.5, 16, memory );

add_box( trees, 1, slot, rounded_out( box_of( s ) ), scratch );

geometric::slot_list found = geometric::no_slots( arena );
find_in_tree( trees, 1, rounded_out( box_of( other ) ), found ); // found.data[0 .. found.count)
```

For something that moves, or a ray, `search_path` and `next_met` hand out the items whose boxes it
meets, about in the order that it meets them. You test each and tell how early the best hit is, and
all that lies behind that is passed over:

```cpp
geometric::box_search q     = search_path( trees, 3, box, move ); // 3: both trees
fp64                  first = 1;
for( geometric::box_met m = next_met( trees, q, first ); m.slot != geometric::no_box;
     m                    = next_met( trees, q, first ) ) {
  const geometric::ray_res r = geometric::cast_ray( from, move, shape_of_item( m.slot ) );
  first                      = r.status == geometric::cast_missed ? first : r.time;
}
```

Leave `first` at 1 to get everything along the way. For a ray, `box` is the point it starts from.
The comparison is with the boxes, so give a box that turns as it goes room to turn in.

When items move, write their new boxes in `trees.items[slot].box` and give `move_boxes` the slots.
`add_boxes` puts many in at once, and `take_out_box` takes one out. Moving a box costs more than
comparing it, so give items that move a box with some room to spare, and move it only when the item
has left it.

As items move the boxes in a tree grow, and searches get slower. `tend_trees`, called once a step
or so, makes a tree anew when its boxes have grown too much, or when its items have moved many
times: where all draw together the boxes shrink, but the tree gets worse all the same. For a large
tree it does so a part at a time, so that no call takes long. The two numbers given to
`make_box_trees` are how much is too much, here 1.5 times, and over how many calls the work is
spread, here 16.

A few large items among many small ones don't slow the searches for the small ones down much: when a
tree is made, an item that is large next to the rest of a node's gets a place of its own there.

`tend_trees` and `add_boxes` can make a tree on several threads: give them a worker of your
[pool](../threads/README.md) last. The tree is the same to the bit. For 1,000 items, making the
nodes takes about 0.06 ms on one thread and 0.03 on 12.

## Combined shapes

A table, a bowl or a block with a crater in it isn't convex. `combined.h` holds the convex shapes
that such a thing is made of together as one:

```cpp
const geometric::shape parts[5] = { top, leg_1, leg_2, leg_3, leg_4 }; // in any one space
const geometric::shape table    = geometric::make_combined( parts, 5, arena, scratch );
```

What comes out is a shape like any other, of the kind `shape_combined`. It borrows its parts as a
hull shape does its hull, so many shapes can share them.

A core is centred on its centre of mass. Here that holds for the whole: each part is a shape placed
in the combined shape's own space, whose origin is the parts' common centre of mass. The result says
where that is, so `table` lies where the parts did.

These take it as they do any shape, and two combined ones too:

| Query | What it gives for a combined shape |
|---|---|
| `box_of`, `bound_of`, the volume and mass | those of all the parts together |
| `support` | the furthest point of any part, after a look at each |
| `cast_ray`, `cast` | the first part that is met |
| `distance`, `distance_within` | the closest part, or one whose core overlaps |
| `contact` | one for each two parts that touch |
| `manifold`, `cap_manifold` | one for each direction in which they touch |
| `intersect`, `gjk_intersect`, `gjk_within` | whether any part does |

The results say which part it was: `part_a` and `part_b`, or `part` for a ray, which are 0 for
convex shapes. `part_count( core )` and `part_of( shape, i )` give the parts, and a convex shape is
its own only one.

The check is one branch at the start of each query, and convex shapes take as long as before.

A table on a floor touches it with four legs, and one in a corner also touches the walls. So
`contact` and `manifold` give a list, sorted by the parts, for shapes of any kind:

```cpp
const col::slice<geometric::manifold_res> m = geometric::manifold( table, floor, arena );
for( usize i = 0; i < m.count; ++i ) {
  // m.data[i].normal is the way they touch, m.data[i].points up to four places under the legs
}

// next frame: it goes on from the same points
const col::slice<geometric::manifold_history> last =
  geometric::manifold_histories_of( { m.data, m.count }, table, floor, arena );
const col::slice<geometric::manifold_res> n = geometric::manifold(
  table, floor, arena, 0.01, vec3( 0, 0, 0 ), { last.data, last.count }
);
```

`manifold` puts the parts that touch along about the same normal together, chooses at most four of
their points, and leaves out what pushes from the seam between two parts. A block in 64 pieces then
has one manifold on a floor where its pieces have 17. `merge_options` sets how, and with `enabled`
off there is one for each two parts.

Two convex shapes touch in one place, so their list has one or none. `convex_contact` and
`convex_manifold` give that one without a list or an arena to give back. Those, `gjk_epa_contact`,
the two MPR queries, debug meshes and scene files stop through `STYX_MEM_FAIL` when they are given a
combined shape, and the cuts leave it as it is: do those a part at a time.

`find_parts` finds the parts that are close to one convex shape. The searches walk a tree of the
parts' boxes, so 512 parts of rubble cost less than twice what 32 do. A distance between two
combined shapes searches the second one's tree for each part of the first, so give the one with
fewer parts first. A cast searches both trees, so there the order doesn't matter. Making one takes
about 0.1 us per part.

Where two parts overlap, the mass counts twice, so let them touch or overlap little.
[`combined_shapes`](../../explorations/combined_shapes/README.md) has the measurements behind this.

## Small helpers

`triangle.h` has two functions for a single triangle.

```cpp
vec3 barycentric( const vec3 &p, const vec3 &a, const vec3 &b, const vec3 &c );

struct line_triangle_res {
  bool hit;         // the line crosses the triangle
  vec3 point;       // the intersection point
  vec3 barycentric; // the point's barycentric coordinates for ( a, b, c )
};
line_triangle_res line_triangle_test( const vec3 &p, const vec3 &d, const vec3 &a,
                                      const vec3 &b, const vec3 &c );
```

`barycentric` returns the weights u, v, w with p = u a + v b + w c. For p in the triangle's plane
these are its barycentric coordinates. It divides by the triple product of a, b and c, so it does
not work for a triangle whose plane goes through the origin.

`line_triangle_test` crosses the whole line through p along d, in both directions, with the
triangle. `point` and `barycentric` are 0 when it misses or the line is parallel to the triangle.

## Cutting shapes

To break a body, its shape is cut by planes. `shape_cut.h` does it for a shape of any kind: planes
in the world go in, and placed shapes come out.

```cpp
shape_halves split_shape( const shape &s, const hull_plane &plane, mem::arena_ref out,
                          mem::arena_ref scratch,
                          const shape_cut_options &options = shape_cut_options() );
shape_piece  clip_shape( const shape &s, const hull_plane *planes, uint32 count, ... );
col::slice<shape_piece> clip_shape_cells( const shape &s, const hull_cell *cells, uint32 count,
                                          ... );
```

`split_shape` gives both sides of one plane, `clip_shape` the one piece below all of its planes, and
`clip_shape_cells` one piece per list of planes. They are the hulls' own cuts
([hulls.md](hulls.md#cutting-a-hull), which also tells how to make lists that fill a shape) for
everything, and pick the way by the shape:

| Shape | Cut | Pieces |
|---|---|---|
| any | no plane reaches it | the shape as it was |
| box | along its sides | boxes |
| cylinder, frustum | straight across the axis | cylinders, frustums |
| box, cylinder, frustum, ellipsoid, hull | any other | hulls, with the same rounding radius |
| sphere, capsule, lozenge, wheel | any | hulls without a radius |

A round shape is made into flat faces inside it, with their corners on its surface, so it loses a
little volume and never grows into what it touches. `make_hull_of` does only that step.

Two limits in the options say how fine the faces are, and the first one reached decides. `max_error`
is how good they need to be: how far inside the shape they may lie, 3% of the radius by default,
which gives a cylinder 16 sides. `max_corners` is what they may cost, 64 by default and 0 for no
limit. The time of a cut follows the corners, and for the same error a sphere needs far more of them
than a cylinder. Past the limit the faces lie further inside than `max_error` says.

A sphere at the default error, with the error as a share of the radius, the volume of the hull
against the sphere's, and the time to cut it by one plane in us; a lower error and time are better,
and a volume nearer to 1:

| `max_corners` | Corners | Error | Volume | One plane |
|---|---|---|---|---|
| 32 | 26 | 0.136 | 0.768 | 6.6 |
| 64 | 62 | 0.064 | 0.891 | 13 |
| 128 | 114 | 0.037 | 0.937 | 19 |
| 0 | 182 | 0.024 | 0.960 | 26 |

A radius that rounds a solid is kept: each piece ends at the plane with its new edges rounded too.
That keeps a rounded box to 8 corners or so, and leaves a groove between two pieces.

With `face_sources` each piece says where the parts of its surface came from: a hull's parts are its
faces, and the other shapes have the flat sides along their axes and the round part
(`shape_part`). New sides have the number of the plane that made them, from the cut shape's
`shape_parts` on.

The time to cut a shape in two by one plane, and into 10 pieces, in us on one thread of a Ryzen 9
9950X3D, lower is better. The volume is the 10 pieces' against the shape's, where 1 is all of it:

| Shape | One plane | 10 pieces | Volume |
|---|---|---|---|
| box, along its sides | 0.06 | | 1.000 |
| box | 1.6 | 41 | 1.000 |
| box with a radius of 0.02 on 0.5 to 1 | 1.6 | 40 | 0.997 |
| cylinder, 16 sides | 6.3 | 64 | 0.974 |
| cone, 16 sides | 4.5 | 62 | 0.974 |
| capsule, 50 corners | 9.5 | 78 | 0.879 |
| sphere, 62 corners | 13 | 96 | 0.891 |
| hull, 23 corners | 11 | 91 | 1.000 |

## Shapes as bytes

`shape_bytes.h` stores shape cores in a
[byte stream](../memory/README.md), for a caller who saves them (physics does). A hull is not
among the bytes, only a number that stands for it, so the caller gives a table of its hulls and
their numbers.

```cpp
struct named_hull {
  uint64     name; // the caller's own, always the same for this hull
  shape_core core; // of any shape that uses the hull; its radius isn't read
};
hulls_by_data sort_by_data( col::slice<const named_hull> hulls, mem::arena_ref arena );
hulls_by_name sort_by_name( col::slice<const named_hull> hulls, mem::arena_ref arena );

bool          write_core( mem::byte_stream &s, const shape_core &core,
                          const hulls_by_data &hulls ); // at most 52 bytes
read_core_res read_core( mem::byte_stream &s, const hulls_by_name &hulls );
```

A combined shape is stored as a number too, and stands in the same table. Its parts' hulls need no
numbers.

`write_core` returns false when the core's hull is not in the table, and writes a point instead.
`read_core` returns a status (`read_core_ok`, `read_core_damaged` or `read_core_unknown`) and the
core, which is a point unless it went well. There are also `pass` functions that put a `vec3`,
`quat` or `mat3` in a stream without the padding it has in memory.

For a [memory region](../memory/README.md) that holds hulls or shapes, `layout.h` gives the
layer's `layout_fingerprint()`.

## Files

| File | What is in it |
|---|---|
| `geometric.h` | includes the layer |
| `shape.h` | the shapes, the hulls' structs, support functions, volume, mass properties |
| `axis_box.h` | boxes along the world's axes: a shape's box, and what is done with boxes |
| `box_tree.h` | trees of boxes, eight to a node, which the physics layer searches |
| `hull.h` | the hull builders ([hulls.md](hulls.md)) |
| `hull_cut.h` | hulls cut by planes, to break bodies ([hulls.md](hulls.md#cutting-a-hull)) |
| `shape_cut.h` | shapes of any kind cut by planes ([below](#cutting-shapes)) |
| `cast.h` | when moving shapes first touch, and rays |
| `combined.h` | several convex shapes as one ([above](#combined-shapes)) |
| `gjk.h` | distance and intersection with GJK |
| `contact.h` | `contact`, `convex_contact` and `gjk_epa_contact` |
| `manifold.h` | `manifold`, `cap_manifold`, those of convex shapes and their histories |
| `mpr.h` | MPR and `intersect` |
| `debug_mesh.h` | triangle meshes of shapes, for drawing ([drawing.md](drawing.md)) |
| `scene_file.h` | scenes as text, for a renderer ([drawing.md](drawing.md)) |
| `shape_bytes.h` | shapes as bytes, to store them |
| `triangle.h` | `barycentric`, `line_triangle_test` |
| `layout.h` | the layer's layout fingerprint |
| `*.inl` | the headers' implementations |
| `helpers/` | the shapes' internals, namespace `styx::geometric::helpers` |
| `avx/`, `sse/`, `neon/`, `scalar/` | a box against a tree node's eight |
