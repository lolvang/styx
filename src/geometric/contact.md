# Distance, intersection and contact

This page covers the queries between two shapes: how far apart they are, whether they overlap, the
contact (depth, normal and points), the manifolds of several points that a resting body needs, and
MPR. Which one to call for what is in [the geometric layer's README](README.md#which-query-to-use).
Back to [the geometric layer](README.md).

- [Distance and intersection](#distance-and-intersection): GJK
- [Contact](#contact): depth, normal and points
- [Contact manifolds](#contact-manifolds)
- [The cap manifold](#the-cap-manifold)
- [The pose shortcut](#the-pose-shortcut)
- [MPR](#mpr), and the default test `intersect`

## Distance and intersection

`distance` and `gjk_intersect` work on any two shapes, of any kinds, through their support
functions, with GJK and the signed-volume method of Montanari, Petrinic and Barbieri (2017) for the
point of the simplex closest to the origin. The default intersection test, `intersect`, starts with
MPR instead (see MPR below).

```cpp
enum gjk_status : uint32 { gjk_separated, gjk_shallow, gjk_deep, gjk_beyond };

struct distance_res {
  gjk_status status;
  bool       converged;  // false: stopped at the iteration limit
  uint32     iterations;
  fp64       distance;   // radii included; minus the depth when shallow
  vec3       point_a;    // the closest points on the shapes' surfaces
  vec3       point_b;
  vec3       normal;     // from B towards A: point_a - point_b == normal * distance
};

distance_res distance( const shape &a, const shape &b, const vec3 &direction = vec3( 0, 0, 0 ) );
bool         gjk_intersect( const shape &a, const shape &b,
                            const vec3 &direction = vec3( 0, 0, 0 ) );
```

GJK runs on the cores and adds the radii afterwards, which is exact. Rounded shapes therefore
converge as fast as their cores, and when only the radii overlap the result is still a full
answer: the status is shallow, the distance is minus the depth, and the points and normal hold.
When the cores themselves touch or overlap the status is deep, and the depth needs EPA (see
Contact below). `gjk_intersect` stops as soon as it finds a direction that separates the shapes. The
optional direction is a guess of the normal, such as last frame's.

```cpp
bool         gjk_within( const shape &a, const shape &b, fp64 reach,
                         const vec3 &direction = vec3( 0, 0, 0 ) );
distance_res distance_within( const shape &a, const shape &b, fp64 reach,
                              const vec3 &direction = vec3( 0, 0, 0 ) );
```

When only shapes closer than some reach matter, say so in the question. `gjk_within` answers whether
they are at most that far apart and stops as soon as it knows, either way. `distance_within` gives
what `distance` gives, to the bit, for shapes within the reach. For others it stops once it knows
that they are further apart, and the status is beyond. To find the closest of many shapes, pass the
distance of the closest so far.

```cpp
fp64 distance_along( const shape &a, const shape &b, const vec3 &direction );
```

`distance_along` gives how far apart the shapes are along one direction of length 1, from B towards
A, for the price of two support points. The true distance is never less, so a pair that is far
enough apart along any direction needs no GJK. The line between the two positions is a good first
guess; the normal of an earlier query is a better one.

Polyhedra and capsules come out within a few ulps of the exact distance. On curved shapes the
last support points cluster, and rounding can stop GJK before its 1e-12 relative tolerance; the
distance is then still an upper bound, and was within 1e-8 of itself in the tests. Swapping the
shapes gives the same bits, and every level of one FMA family gives the same result.

## Contact

The contact queries answer what a physics step needs: whether two shapes overlap, how deep, the
normal and the points. This page is about two convex shapes, which touch in one place; `contact`
and `manifold` give a list, for [combined ones](README.md#combined-shapes) too, and run these for
each two parts. `convex_contact` is the default; `gjk_epa_contact` is for when the distance of
shapes that are apart matters too (speculative contacts, time of impact).

```cpp
enum contact_status : uint32 { contact_separated, contact_shallow, contact_deep };

struct contact_res {
  contact_status status;
  bool           converged;      // false: GJK or EPA stopped before its tolerance
  bool           chosen_normal;  // deep cores with no volume between them: the normal was chosen
  uint32         mpr_iterations; // convex_contact only
  uint32         gjk_iterations;
  uint32         epa_iterations;
  fp64           distance;       // radii and margin included; minus the depth when they overlap
  vec3           point_a;        // A's surface point: the closest, or the deepest inside B
  vec3           point_b;
  vec3           normal;         // from B towards A: point_a - point_b == normal * distance
                                 // (all 0 when convex_contact finds the shapes apart)
};

contact_res convex_contact( const shape &a, const shape &b, mem::arena_ref scratch,
                            fp64 margin = 0.01, const vec3 &direction = vec3( 0, 0, 0 ) );
contact_res gjk_epa_contact( const shape &a, const shape &b, mem::arena_ref scratch,
                             fp64 margin = 0.01, const vec3 &direction = vec3( 0, 0, 0 ) );
```

`convex_contact` starts with MPR on the cores. Each time MPR finds the origin outside the cores, it
is through a support point, and when that point lies further below than the two radii the shapes are
apart and the query ends there: such a result has status separated and nothing else (distance,
points and normal are 0). When MPR finds the origin inside the cores, its tetrahedron is all EPA
needs to start. When the cores are apart but maybe within the radii, or MPR can't decide (flat
cores, coinciding centres), GJK starts from MPR's support points, first only asking whether the
shapes intersect and then, if they do, measuring the cores' distance for the shallow depth. On the
thesis's benchmark shapes (`explorations/collision`, hybrid.cpp) it takes about 50 ns for pairs that
are apart against `gjk_epa_contact`'s 900, is 25% faster for resting shallow contacts, and within 2%
for deep ones, where EPA takes nearly all the time. For shapes that overlap the results are
`gjk_epa_contact`'s, within EPA's tolerance.

`gjk_epa_contact` runs GJK for the cores' distance first: the radii are added exactly, so separated
and shallow contacts are what `distance` returns. Only when the cores overlap does EPA (the
expanding polytope algorithm) find the depth. It starts from GJK's last simplex, grows a polytope of
support points in the scratch arena (about 63 KB, sized at once for its iteration limit, given back
before it returns) on the face mesh Quickhull uses, and pushes the face closest to the origin out
until the support point in its normal is no further out.

The margin keeps most contacts away from EPA. A box, cylinder or frustum whose radius is below the
margin is seen as its core moved in by the difference, plus that much radius: the same shape with
edges and corners rounded by the margin, so the cores only overlap once the shapes are more than
the margin deep. The stored shapes don't change, and 0 turns it off. Shapes without volume can't
move in, and ellipsoids and hulls are used as they are.

On boxes and hulls EPA ends on a face of A - B and its depth matches the separating axis test to
rounding. On curved cores it converges slowly, one support point per step: it stops within 1e-9 of
the depth (relative), or at 128 iterations with `converged` false, which happened to about 1 in 400
deep pairs of curved shapes in the tests. With a float hull in the pair its bound checks allow half
of fp32's spacing at each float hull's largest coordinate, by which the stored faces may be bent,
while it still converges at fp64's tolerance. When rounding breaks the polytope near the end, EPA
keeps the last face that was right. Cores that overlap with no volume between them (crossing
segments, discs in one plane, spheres with one centre) need no move at all, so the depth is the
radii, along the direction given or a chosen one. Every level of one FMA family gives the same bits.

## Contact manifolds

A resting box needs more than one point to stay flat. `convex_manifold` grows `convex_contact`'s one
point into up to four that hold the shapes together, from the same normal.

```cpp
constexpr uint32 manifold_point_room = 7; // the most points a manifold holds

struct manifold_point {
  vec3 point_a;  // on A's surface
  vec3 point_b;  // on B's surface
  fp64 distance; // along the normal; minus the depth where they overlap
};

struct manifold_res {
  contact_res    contact; // the contact it grew from
  vec3           normal;  // from B towards A: contact.normal, or the snapped face normal
  uint32         count;   // 0 when the shapes are apart, else 1 to manifold_point_room
  manifold_point points[manifold_point_room]; // the first count; the rest are not set
  vec3           found_offset; // A's position and rotation in B's space when the points were
  quat           found_turn;   // found, for the history
  uint32         still_frames; // frames in a row the pose shortcut reused them; 0: found now
  uint8          refine_depth[2]; // how far each shape's split face may grow (A's, B's)
  bool           refine_rising;   // one of them went up
};

struct manifold_history { // last frame's points, each in its own shape's space
  uint32 count = 0;
  vec3   point_a[manifold_point_room], point_b[manifold_point_room];
  vec3   normal_b;                 // the normal in B's space
  vec3   found_offset;             // the pose the points were found at
  quat   found_turn;
  uint32 still_frames = 0;
  uint8  refine_depth[2] = { 0, 0 };
  bool   refine_rising   = false;
  uint16 part_a = 0, part_b = 0;   // of combined shapes
};
manifold_history manifold_history_of( const manifold_res &m, const shape &a, const shape &b );

struct manifold_options {
  fp64 snap_angle           = 0;    // radians; 0: the contact's normal
  fp64 reference_hysteresis = 0.02; // B's face is the reference only when closer by this (cosines)
  bool face_cut             = true; // face against face: cut at the margin
  fp64   still_move         = 0.02;   // the pose shortcut: times the margin; 0 turns it off
  fp64   still_angle        = 0.0017; // radians (0.1 degrees)
  uint32 still_limit        = 0;      // reused frames in a row before a new query; 0: no limit
  bool   warm_query         = true;   // with a history: GJK from last frame's normal, not MPR
  manifold_far_pick far_pick = far_pick_distance; // the reduction's second pick, or weighted by
                                                  // depth as Jolt or Box3D do
  bool   interval_clip      = false;  // Bepu's interval clipping instead of plane by plane
  bool   clip_stop          = false;  // Box3D: no more clips below 3 corners
  fp64   pick_keep          = 0.95;   // with a history: Box3D's hysteresis on each pick; 0: off
  fp64   warm_reach         = 0.5;    // old points match points within this of the margin
  uint32 refine_depth_most   = 6;     // how far a split face may grow
  uint32 refine_corners_most = 32;    // the most corners of a grown face
};

manifold_res convex_manifold( const shape &a, const shape &b, mem::arena_ref scratch,
                              fp64 margin = 0.01, const vec3 &direction = vec3( 0, 0, 0 ),
                              const manifold_history &history = manifold_history(),
                              const manifold_options &options = manifold_options() );
```

Each core gives the feature that faces the other along the normal: a box face, a cap, a hull face, a
rectangle, a disc or an ellipse when it lies flat, an edge for a segment, a cylinder's or a
frustum's side or a rectangle seen edge on, and a point for the rest. Caps, discs and ellipses are
polygons of eight vertices, the first at the deepest point. When either feature is a point the
manifold is the contact's point. Otherwise the polygon whose normal is closest to the normal is the
reference, A's unless B's is clearly closer, so equal faces don't swap from frame to frame; the
other feature is clipped to the prism the reference sweeps along the normal (Sutherland-Hodgman),
and each clipped point is paired with the reference's point along the normal. Face against face,
within about 11.5 degrees, the clipped polygon is also cut where it leaves the margin, so a tilted
face keeps the part of it within the margin. Points more than the margin apart are dropped, and
more than four are reduced to the deepest, the one furthest from it, the one making the largest
triangle with them, and the one furthest outside it. If the clipped points miss the contact's depth
(a curved cap between its vertices), the contact's point takes the shallowest one's place.

A lean hull's face of five or more corners is stored in pieces (see [hulls.md](hulls.md)). The
manifold takes the first piece and grows it into its neighbours where the other shape's feature
reaches past it, one level deeper per frame up to the most allowed, with the depth kept in the
history. Without a history it uses the first piece alone.

The points sit on the shapes the margin makes, so on a box with a radius below the margin they are
the margin in from the corners. Each pair has point_a - point_b == normal * distance, except for two
edges side by side (capsules), where the points are the edges' closest and may also differ across
the normal, by at most the margin.

explorations/manifold_face measures the cut: tilted prisms went from 44% to 100% of the poses held
up where they stand. A scanned box (a box with a little noise on its sides) lying on a side rests on
one of the triangles its side keeps, about a third of its true contact area, and is held up about a
third of the time where it should be nearly always.

With the snap angle above 0, a reference face within that angle of the normal gives its own normal,
exact for a resting box. In the tests the points stay put under small tilts and turns of a resting
box, and the deepest point matches the contact's depth within 1e-8.

It costs about 90 to 300 ns more than `convex_contact`: 570 against 420 ns for a box resting on a
box (four points), 1,360 against 1,060 for a cylinder on its cap, 390 against 300 for a capsule
lying on a box (clang at v3, the fastest of five passes).

The options are there to be measured against each other, with the cap manifold's below; the ones
that don't pay will be removed.

## The cap manifold

`convex_cap_manifold` gives the same result from each core's cap instead of one feature each: the
core's part within a slab under its support plane, as deep as the margin less the cores' distance.
The two caps' outlines are intersected on the contact plane, the region is cut where the gap between
the caps' surfaces exceeds the margin, and the candidates (the region's corners, the caps' points in
it and the crossings of their edges) are reduced to four as above, with up to three more that carry
the weight (below). No face is picked and neither shape is the reference, so a contact spread over
several faces of a hull, such as a round hull lying flat or a box side with noise on it, keeps all
of it. Points, spheres, ellipsoids and flat hulls have no cap; with one of them the result is
`convex_manifold`'s.

A cap of a hull of many corners costs several times a face, and most of the time the face alone
would do. So a hull gives its face along the contact normal in place of its cap, unless the face is
rough: another corner lies nearer the face's plane than `rough_limit` of the hull's mean width, and
within the manifold's reach. Each of the two shapes is decided on its own, from `face_gap`, which
the hull builders store per face. Pieces of a split face and hulls without `face_gap` always give
the cap. A higher limit gives more caps, slower and safer; 0 always gives the cap. A box needs no
such data: it gives its face where that lies within about 11.5 degrees of the normal, and its cap
where it rests on an edge or a corner.

Four points chosen to span much can miss those that carry. On an uneven side they may hang in the
air, and the shape then rocks from corner to corner and creeps. So the cap manifold also finds the
three points the shape would rest on if pressed straight down. When the four alone would let it sink
further than that, by more than `carry_sink` of how far the points reach, it adds the ones needed to
hold it, at most three.

How many points come out is yours to set. `point_limit` says it per call: 4 gives the four alone,
and each one above it lets one more in. `manifold_point_room` in `manifold.h` is the room in the
result and the history: set it to 4 and both get smaller, with nothing past the four. A solver that
sizes its arrays by it follows along. The face manifold never gives more than four.

```cpp
struct cap_manifold_options {
  bool                 prune_planes  = true; // clip only by the plane pairs that can cut
  bool                 ring_outlines = true; // outlines from the caps' rings where in order
  bool                 interval_outlines = false; // outlines intersected by Bepu's intervals
  cap_candidates       candidates    = cap_candidates_region;
  fp64                 deep_share    = 0.25; // for cap_candidates_deep
  fp64                 warm_reach    = 0.5;  // old points match candidates this near (x margin)
  fp64                 warm_keep     = 0.9;  // the seeded choice kept at this share of the area
  fp64                 still_move    = 0.02; // the pose shortcut, as manifold_options'
  fp64                 still_angle   = 0.0017;
  uint32               still_limit   = 0;
  bool                 warm_query    = true; // as manifold_options'
  manifold_far_pick    far_pick      = far_pick_jolt; // as manifold_options'
  bool                 clip_stop     = false; // Box3D: no more clips below 3 corners
  fp64                 pick_keep     = 0;     // above 0: Box3D's hysteresis on each pick instead
                                              // of the warm choice
  fp64                 rough_limit   = 0.005; // a face with a corner nearer its plane than this
                                              // share of the hull's size gives the cap; 0: all do
  fp64                 touch_tilt    = 0.003; // points that would touch after a tilt this large
                                              // (radians) are chosen before the others
  fp64                 touch_area    = 0.01;  // if they span this share of all points' area
  uint32               point_limit   = manifold_point_room; // the most points to give, from 4
  fp64                 carry_sink    = 0.0001; // how much further the four may let it sink before
                                              // the carrying points are added; below 0: never
  cap_manifold_counts *counts        = nullptr; // sums of the caps' sizes, for measuring
};

manifold_res convex_cap_manifold( const shape &a, const shape &b, mem::arena_ref scratch,
                                  fp64 margin = 0.01, const vec3 &direction = vec3( 0, 0, 0 ),
                                  const manifold_history &history = manifold_history(),
                                  const cap_manifold_options &options = cap_manifold_options() );
```

The history makes the points stable from frame to frame: the caller keeps last frame's result as a
history, and each old point seeds the reduction with the nearest candidate within half the margin
of it in either shape's space, kept when the seeded choice has at least 0.9 of the area of the
choice without it. A point fixed on A stays put in A's space while it slides over B, and the other
way round.

Its points lie within the margin up to 1e-7 of the size, its depths are exact from the caps'
planes, and it costs 1.1 to 1.9 times `convex_manifold` on the cores and 2 to 4 times on hulls
(explorations/manifold_cap). With a history the seeded choice can leave out the deepest point.
The options are measured against each other in the manifold matrix and will be pruned.

## The pose shortcut

Both manifolds take last frame's result as a history, made by `manifold_history_of` from it and the
shapes as they were. While A has moved less than the still move times the margin and turned less
than the still angle in B's space since the points were found, no query runs: the old points are put
back in world space, each A point moved onto the old normal through its B point, so the depths
follow the shapes. The pose is compared with where the points were found, not with the frame before,
so a slow creep still ends in a new query. A point is dropped only when more than the margin plus
that move apart, since the cap keeps points at the margin's edge.

At 0.2 mm and 0.1 degrees the cap at rest costs a 25th of a full one (explorations/manifold_cap,
"The pose shortcut"), with the points still within 2e-5 of the surfaces; while wobbling they are
up to 0.5 mm off, the price of not looking, and when a query does run they jump further. It is
on by default at those values; still move 0 turns it off.

The result and the history count the frames in a row the points have been reused (0 when found
anew). With the still limit above 0, the frame after that many reuses is found anew whatever the
pose; a caller can also read the count and decide, say to refresh every n-th frame or when
something else about the pair changed.

When the shortcut doesn't hold, the warm query starts the contact query from last frame's normal:
GJK, then EPA when deep, as `gjk_epa_contact`, instead of `convex_contact`'s MPR from the shapes'
centres; the old normal then also replaces the direction argument. Sliding and wobbling it saves 60
to 300 ns a manifold with the same points. On the frame a pair comes apart it loses MPR's early exit
and finds the full distance instead: about the same cost for most shapes, up to 200 ns more for a
curved side lying down, and 40 to 300 ns more when the pair jumped far apart. That result has no
points, so the next frame's history is empty and the query is `convex_contact` again. It is on by
default; without a history nothing changes.

## MPR

Minkowski portal refinement (Snethen's XenoCollide) is the other way to the same questions: it
casts a ray in A - B from the difference of the shapes' positions towards the origin and refines a
triangle of support points the ray crosses. It needs no memory and works on the whole shapes,
radii included.

```cpp
struct penetration_res {
  bool   intersect;
  bool   converged;
  uint32 iterations;
  fp64   distance;   // minus the depth along the normal; 0 when apart
  vec3   point_a;    // where the ray meets the boundary, on each shape
  vec3   point_b;
  vec3   normal;     // from B towards A
};

bool            mpr_intersect( const shape &a, const shape &b );
penetration_res mpr_penetration( const shape &a, const shape &b );
```

`mpr_intersect` gives the same answers as `gjk_intersect` and is 1.2 to 2.6 times faster on the
thesis's benchmark shapes (`explorations/collision`). The default test, `intersect`, is MPR on the
cores instead, with the radii added in one comparison and GJK deciding the pairs within reach of the
radii. Which is faster depends on the radii. With no or small radii `mpr_intersect` is about 6 ns
faster when the shapes are apart and up to 16% faster where many pairs come within the radii (156
against 181 ns on the thesis's shapes). With large radii (0.15 to 0.4 on cores about 0.5 across)
`intersect` is about twice as fast for shapes mostly apart (58 against 114 ns) and up to three times
near contact (66 against 200). For overlapping shapes with large radii `gjk_intersect` is faster
than both, since it stops as soon as the cores come within the radii.

```cpp
bool intersect( const shape &a, const shape &b );
```

`mpr_penetration` costs 5 to 20 times less than `gjk_epa_contact`, but its depth is measured along
the portal the ray meets, not the least one: 1 to 24% deeper on that benchmark, worst when the
centres coincide. The points are on their shapes and agree with the normal and distance along the
normal only. When A - B has no volume (flat cores without radius), MPR can't cast its ray and GJK
answers instead.
