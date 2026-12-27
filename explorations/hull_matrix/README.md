# Exploration: the hull matrix

Plan 9b (hull builders, layouts and options) wants every hull strategy measured side by side before any is chosen, so the losers can be removed on evidence. This exploration is that matrix. It builds every builder, option set and storage layout pair that is implemented on a fixed list of point sets, and prints one table per measure.

Today the matrix is three builder families (Quickhull, the exact grid hull and support sampling), three layouts and thirteen option sets. Gift wrapping was a fourth family until 2026-12-18 and the two plane-shifting covers (shift 32, move 32) were option sets until 2026-12-19; the sections below keep their results, and the tables were run with them. The layouts are the full hull (`convex_hull`), the lean one (`hull_data`: neighbours in turn round each vertex, faces walked from them) and the polygon hull (`polygon_hull`: each face's corner list and plane, no adjacency, its normals in x, y and z arrays), the last two shape types.

On 2026-12-18 the polygon hull with vec3 normals was dropped and the bundled hull, the same hull with its normals in x, y and z arrays, took its name (the vec3 face search and the plane query in explorations/support_scan showed the arrays never lose). The sections and results below from before then keep the old names: there "polygon" is the dropped vec3 layout and "bundled" today's polygon hull. Each later layout or option set is one more entry in the tables, so these results are the baseline the new ones are compared against.

Later the same day the half-edge hull was dropped too: it bought nothing on today's queries (see its section below), and SAT's edge queries, the one use it would serve, are better served by an edge table beside the polygon hull. Its columns stay in the results below, which are from before.

## Files

`main.cpp` holds the point sets, the layouts and the option sets as plain arrays at the top; adding a layout or an option set means adding an entry there and, for a layout, a branch in `build()`.

The point sets are spheres of 8 to 5,000 points (every point on the hull), ellipsoids, balls of 1,000 and 5,000 points (most points inside), a noisy box with exact corners, a 32-gon prism, a lattice, near-duplicate pairs 1e-10 apart, a flat disc, a segment, and a ball squashed to a slab 2e-3 thick, whose sharp edges are where the coplanar list has points to defer.

The option sets are the defaults, then one change each:

```
default    quickhull_options()
tol 0      tolerance 0: the exact lean hull
tol 1e-2   tolerance 1e-2: a coarse lean hull
no filter  filter_points off: no pass dropping inside points
no broad   broad_points off: no broad phase
v32, v128  vertex_limit 32, 128: the count budget
coplanar   coplanar_list on: Jolt's coplanar list (plan 9b step 7)
merge 3    merge_angle 3 degrees: the angle merge (plan 9b step 7), polygon and bundled hulls only
crop 32    vertex_limit 32, cover hull_cover_crop: a box cut by the exact hull's planes, PhysX's default (plan 9b step 7)
```

The full hull ignores the tolerance, so its tolerance columns repeat the defaults.

The measures:

```
build     ns per input point: the fastest of 15 batches, each 50,000 points' worth of builds
          in warm arenas (resets included), since the clock ticks every 100 ns
memory    the hull's bytes in out, and a fresh scratch arena's high-water mark, per input point
counts    the hull's vertices and faces, starred when the count budget ended the build
error     the build's measured error over half the bounding box diagonal
support   the lean solids, defaults and budgets: ns per call of the scan and of the climb from
          the start table over 4,096 random directions, and the share of climbs equal to the scan
          (the polygon hull has no adjacency, so its support is the scan column)
manifold  the lean, polygon and bundled hulls of a sphere, the noisy box and the prism, 1 mm
          into every implicit shape type and a hull (each turned 11 degrees), resting, tilted 5
          degrees and sliding 4 mm a frame over 64 frames: ns per manifold() and the mean point
          count, one table per hull and pose
```

All timing is on the library's clock, os::ticks (QueryPerformanceCounter on Windows, 100 ns a tick on the owner's machine), never std::chrono; samples are batches of calls so that each spans many ticks.

The hull is placed by the contact itself: started above the other shape, then moved along `gjk_epa_contact`'s normal by the gap plus 1 mm. Placing it by the two shapes' highest and lowest points left tilted shapes apart, since their top was beside the hull, not under it.

The full hull has no shape type yet, so it has no support or manifold rows. The cap manifold's quality measures (`manifold_cap`) join when the cap manifold is in the library.

## Running

```
python build.py explore hull-matrix
```

```
python build.py explore hull-matrix -Dcompiler=msvc
```

`-Dpargs=small` runs four point sets with fewer repetitions, as a smoke test, `-Dpargs=manifold` only the manifold tables (about a second), and `-Dpargs=polytopes` only the build tables on 26 simple shapes without noise (about 140 s). For timings, build with `-Drun=false` and run `build/clang/hull-matrix/hull-matrix.exe` pinned to one CCD.

Each section's time goes to stderr, so a run can be tuned: every option set's builds (its report pass with the error, and its timed builds, apart), then the support and the manifold sections. On 2026-12-18 a full run took 326 s: the builds 324 s, of which gift wrapping took 216 s (its 13 to 66 times slower builds of round sets, repeated to fill each 50,000-point batch), crop 32 22 s and shift 32 15 s; every other set 3 to 8 s. The report passes with the error took 2 s in all, the support 0.2 s and the manifolds 1.2 s.

## What the baseline shows

2026-12-17, clang at v4 on the owner's Zen 5 machine, styx f45ac40, pinned to the second CCD. Two runs agree within about 5% (10% for 8 points).

The count budget is by far the strongest lever on build time where most points lie on the hull. A 5,000-point sphere builds in 29 instead of 287 ns per point with 32 vertices, or 43 with 128, because the build stops after that many steps. The price is the error: 7% of half the diagonal at 32 vertices and 2% at 128, against the lean default's 0.1%.

The coarse tolerance (1e-2) is the other lever, and costs less error per unit of speed than the budget. On a 5,000-point sphere it builds at 42 ns per point to 1% error with 258 vertices. The v128 budget is a little slower (50) but has twice that error with half the vertices.

The filter of inside points and the broad phase change little at these sizes. Turning the filter off costs up to 17% on balls of 5,000 points, saves 1-4% where every point is on the hull and 20% on the noisy box. Without the broad phase most builds are 2-10% slower, the noisy box 40-75%.

Turning the broad phase off changes the lean hull a little, since the points are added in another order and the tolerance drops others: a few vertices either way on curved sets (484 against 486 on a 500-point sphere), and on a 1,000-point ball the exact hull (139 vertices, error 5e-17 against 138 and 4e-4). The filter never changes a hull.

The lean hull's memory follows its vertices: a 5,000-point sphere keeps 58 bytes per input point at the default tolerance, 7 at 1e-2 and 132 exact; the full hull keeps 164. Scratch is 550 to 1,000 bytes per input point where the points are on the hull (from 64 points; a fixed part makes it 1,700 at 8 points) and 140 to 250 in balls.

The climb agrees with the scan on every call, and beats it from about 130 vertices: 20 against 53 ns at 486 vertices, 66 against 264 at 2,210. At 64 vertices and below the scan is faster, as the library's thresholds have it.

manifold() against the implicit shapes costs 200 ns to 2.2 µs on the box and prism hulls and up to 8.6 µs on the 486-vertex sphere hull against an ellipsoid or a frustum, where the curved pair goes deep into EPA. Those two pairs are where hull-against-implicit cost stands out, and they are worth a look when the layouts are compared.

### The polygon hull (plan 9b step 6)

2026-12-17, the same machine and pinning, on the working tree after f45ac40 with step 6. Two runs agree as before.

The polygon hull is the lean build stopped at the shared form and written as face lists, so its vertices, faces, error and support answers are the lean hull's, bit for bit (a test checks it). What differs is what it keeps and how its queries read it.

Its build is the lean one within noise, a few percent faster on curved sets (156 against 162 ns per point on a 5,000-point sphere), since writing lists is cheaper than ordering each vertex's neighbours. It keeps 2 to 4 bytes per input point more than the lean hull on curved sets (its planes and lists against the lean hull's neighbour lists), and fewer on the prism, whose large faces have long lists the lean hull never stores.

manifold() is the same or a little faster on it: the median over all 119 cells is 0.97 of the lean time (0.93 on the prism, 0.96 on the box, 0.99 on the sphere), with identical point counts. The face is read from its list instead of walked, which saves the walk but nothing else; the feature search scans the normals in both.

What it loses is the climb. Its support is the scan, which the lean hull's climb beats from about 130 vertices today (66 against 264 ns at 2,210 vertices).

That crossover is not settled, because the scan is not finished. It runs 4 doubles a register with two chains at about 0.6 cycles per vertex, against a floor of about 0.375 for that width. Not yet tried: an 8-wide AVX-512 path, a float copy that picks candidates and checks them in doubles, more chains, and a scan over one array of points instead of separate x, y and z arrays (to see whether the split arrays gain or lose). The scan and climb rows, and the library's climb threshold, should be measured again once those are tried; the polygon hull's case rests on them.

The error pass now finds each face's neighbours by pairing half-edges, since the polygon hull has no vertex lists; that raised the lean hull's scratch high-water mark by 3 to 6% with the error measured, and left every error value unchanged.

---

### The bundled hull (plan 9b step 6, SIMD bundles)

2026-12-17, the same machine and pinning, on c2fc6be with the bundled hull; three runs agree.

The bundled hull is the polygon hull with its face normals in separate x, y and z arrays, padded with face 0, so the manifold's search for the face facing the contact normal is batch::furthest_along, the support's SIMD scan, instead of a loop over vec3 normals. The polygon hull's loop now uses the scan's formula, so both choose the same face; a test checks it over 400 directions on four point sets at every level.

On the 500-point sphere's hull (968 faces) every manifold() is about 370 ns faster, the median 0.79 of the polygon hull's time: 353 against 729 ns resting on a sphere, 1,057 against 1,436 on a box. That is the whole face search, which on a hull of many faces was as large as the rest of the manifold against simple shapes. On the box (6 faces) and the prism (34) nothing changes, since there the loop is already short.

It also keeps less: 53 against 60 bytes per input point on a 5,000-point sphere, since three arrays of doubles take 24 bytes a face where a vec3 takes 32. Its build is the polygon hull's within noise.

The same change would help the lean hull, whose manifold scans vec3 normals in the same loop; that is a layout change for hull_data and is left for the comparison of layouts.

---

### The half-edge hull (plan 9b step 6, half-edges)

2026-12-17, the same machine and pinning, on 9e2715b with the half-edge hull; medians of three runs.

The half-edge hull keeps each face as a loop of half-edges: each one's next round its face, the vertex it leaves and the face it bounds, with its twin at the index with the lowest bit flipped (as Box3D pairs them), plus one half-edge per vertex and per face. Its vertices, planes and bundled normals are the bundled hull's, and it is built from the same shared form, so its faces, error and manifold faces are the bundled hull's bit for bit. Its support climbs round a vertex's half-edges from the lean hull's start table.

The climb is the loss. Per call over 4,096 directions it takes 1.3 to 1.8 times the lean hull's climb on the same vertices: 35.9 against 19.8 ns on the 500-point sphere's hull, 91.6 against 68.9 on the 5,000-point one. The lean hull reads a vertex's neighbours from one contiguous run; the half-edge climb follows a chain, each step's load waiting on the one before (the twin's origin, then its next). It still beats the scan from about 130 vertices, as the lean climb does, but by less.

The manifold is the bundled hull's within noise (median ratio 1.01 over every table, 0.83 to 1.22 cell to cell), since it finds its face the same way and only walks the loop instead of reading a list. It keeps 30 to 45% more than the bundled hull, 167 against 117 bytes per input point on the 500-point sphere, 76 against 53 on the 5,000-point one, since every face corner takes 12 bytes instead of 4. Its build is a median 1.10 of the bundled hull's, the pairing of the twins.

So on today's queries the half-edge hull buys nothing the lean and bundled hulls don't: the lean hull climbs faster and the bundled hull finds and reads faces as fast in less memory. What half-edges add is the face beside each edge, which no query reads yet; the edge-face queries of SAT (Box3D, Gregorius) would, if styx gets them. A uint8 half-edge hull would make the chain's loads smaller but not shorter, so it isn't tried.

---

### The coplanar list (plan 9b step 7)

2026-12-17, the same machine and pinning, on 9017f67 with the option; medians of three runs.

Jolt's coplanar list (quickhull_options::coplanar_list, off by default) keeps a point that stands at most the tolerance above its face, but beyond that face's edges, on a list instead of adding it at once. Once every face's points are added, the list is handed to the hull as it is then: points now within the tolerance of it are dropped, the rest added in a second pass. The lean build already drops a point only when it lies within the tolerance of the hull (over its face or a neighbour's, or near an edge), which is the case the list protects, so the list only acts where that test fails.

On every point set but the slab it never acts: the same vertices, faces and error, and the build within 2% either way. On the 5,000-point slab, 2e-3 thick, it acts and does worse here: 71 vertices against 67, error 0.00049 against 0.00037 of half the diagonal, the build 1.02 to 1.03 times as long. Over 60 thin clouds per kind (slabs, discs, wedges, needles, lenses of 200 to 5,000 points, measured apart from this matrix) the mean vertex count moved by 0 to 0.8%, with about as many clouds gaining a vertex as losing one.

As an alternative to the within test rather than an extra pass, it would save at most 1 to 2% of the build on round and box-like input: the own face's test alone, without the neighbours and edges, measured 0.98 to 0.99 of the build time. The option is kept, off, as a pass to try again later.

---

### The angle merge (plan 9b step 7)

2026-12-17, the same machine and pinning, on 302b01c with the merge; medians of three runs.

The angle merge (quickhull_options::merge_angle, off by default) is PhysX's merge after its build, only for the polygon and bundled hulls, which never climb and so need no flat faces. From the largest face down, each face starts a group that takes in neighbours whose normals are within the angle of the group's, while the group's corners stay within the merge distance of one plane and its outline stays one convex polygon (shallow concave corners left out). The vertices, volume and error are the hull's, unchanged; only the faces change. The offline version for the climbing layouts (merge, flatten, rebuild) is left for later.

At 3 degrees it halves the faces on round hulls (sphere 5000: 4,416 to 2,189; ellipsoid 5000: 3,130 to 1,735) and the slab's (130 to 49), and cuts balls by 10 to 20%. Boxes, the prism, the lattice and flat input already have merged faces and don't change.

The price is in the build. On round hulls, where most faces have a neighbour within the angle, the polygon and bundled builds take 1.4 to 2.6 times as long (sphere 5000: 156 to 400 ns per point); on balls 1.24, the slab 1.12, the prism 1.11, boxes and the lattice 1.03, flat input 1.00. The lean and half-edge builds ignore the option. Most of the round hulls' cost is the merge's tries (each checks the group's flatness and chains its outline), not its setup, which is about 45 ns per point on the 5,000-point sphere after replacing a heap sort by a counting sort on the area's exponent.

Apart from the matrix, on noisy boxes and a noisy prism (noise 2e-4 to 3e-3) 1 to 10 degrees took the faces from 136 to 63-89 and from 200 to 88-149, with polygons of up to 15 corners, and a box resting on the ground got a 4-point manifold instead of 3.

---

### Covering budgets: plane shifting and cropping (plan 9b step 7)

The two plane-shifting covers were dropped on 2026-12-19, leaving the crop: it holds the input in one exact build plus cuts, where the exact shift took several budget builds and PhysX's vertex shift held the input no better than the budget hull. This section is kept as the record.

2026-12-17, the same machine and pinning, on 7c42c54 with the covers; medians of three runs, against the partial budget of 32 vertices (v32).

A partial budget hull lies inside the input, its vertices input points. The two shifts are PhysX's covering hulls (quickhull_options::cover): both push each face of a budget hull out to the furthest input point. The exact one (shift 32) takes the region those planes enclose, which holds the input to rounding; a plane intersection has about 3.5 corners per budget vertex, so it searches by halves for the largest budget whose region still fits 32 vertices. PhysX's own (move 32) moves each vertex to where three of its faces' planes meet, which keeps the count but holds the input only about as well as before.

On the round sets at 32 vertices the exact shift leaves nothing outside (error 1e-16) and stands out of the input by 0.26 to 0.36 of half the diagonal, about four times the partial hull's error the other way, since its budget hull has only about nine vertices and so 18 faces; on the slab its planes meet far out, an overshoot of 0.94. It costs 5 to 8 times the partial build (sphere 5000: 34.5 to 191 ns per point), mostly pushing faces through every input point once per probe of the search. PhysX's shift keeps 32 vertices and 60 faces, leaves 6 to 20% of the partial error outside and stands out by about as much as the partial hull's error (0.07 to 0.08 on round sets, 0.21 on the slab), for about twice the partial build. Boxes, the lattice and flat input are under the budget and barely change.

Cropping (crop 32, PhysX's default) starts from a box round the input on the principal axes of the exact hull's vertices and cuts it, each time with the exact hull's plane it stands furthest beyond, until the next cut would take it over the budget or none stands out by more than the tolerance. Every plane holds the input, so it covers by construction. Since cuts only shrink the shape, how far it stood beyond each plane is kept in a max-heap and only the top is measured again, which took a 128-vertex crop of the 5,000-point sphere from 21 to 4.6 ms with the same cuts.

At 32 vertices crop holds the input to rounding and stands out by 0.13 to 0.17 on round sets, about half the exact shift's 0.26 to 0.36 and twice PhysX's shift, and 0.06 on the slab, where the exact shift reaches 0.94. Its own cost is small (balls 1.3 to 2.8 times the partial build, the slab 1.6) but it needs the exact hull's planes, so on spheres and ellipsoids, where every point is on the exact hull, it costs 8 to 13 times the partial build (sphere 5000: 34 to 444 ns per point). It stops within the tolerance, so a noisy box comes out with 28 vertices standing out by 1e-3, where the partial budget's tolerance pruning keeps 8.

---

### Gift wrapping (plan 9b step 8)

Gift wrapping was dropped on 2026-12-18: the plain build that Quickhull now runs below 250 points (explorations/hull_plain) is faster on every simple shape, and gift wrapping has no tolerance, so noise gave it wrong hulls. This section is kept as the record.

The gift-wrap row builds with the second builder family, Bepu's, through the layouts' overloads that take gift_wrap_options. From a first face it turns a plane round each open edge to the first point it meets, which gives the next face. The points on that plane are gathered and their convex outline in the plane becomes one polygon. Points inside the outline are dropped from later searches. It builds the exact hull, so it is compared with the tolerance 0 row. It matches it on every set: the same vertices and faces.

Two details made it exact. The turn is ordered by the signed square of each point's cosine, not a cross product: a cross product can't tell 0 from 180 degrees, and on a cone's flat base it chose a face through the inside. A point counts as on the face within the rounding, plus how far the normal may be off times its distance from the edge. A face from a short edge or a thin triangle then blurs only near itself. On the duplicates set, a fixed blur across the hull swallowed real vertices.

Points a rounding apart can still leave an edge of the wrap open. When the wrap doesn't close, Quickhull's exact hull is built instead and the report's fallback is set. This happened for 3 of 12 seeds of the duplicates set, the matrix's among them.

Its cost grows with the input times the faces, since each face scans every point twice, once to turn and once to gather. So it suits shapes of few faces with many points on each: on the 64-point prism, whose faces hold 32 points each, it is quicker than Quickhull (0.8 of its time). On round input it is slow: against the tolerance 0 Quickhull it is level at 8 points, 2.2 times slower at 64, 13 at 500 and 57 to 66 at 5,000 (sphere 5000: 299 to 19,583 ns per point). Bepu's version is SIMD, which might gain 4 times. It is kept as its own family for the simple shapes.

### The exact grid hull (plan 9b step 8)

The grid row builds with the third builder family through the layouts' overloads that take grid_hull_options, at its default resolution of 10,216 cells across the bounding box's longest side (Bullet's grid). The input goes into a set keyed by its snapped cell, so points in one cell are one point. The exact hull of those grid points is then built by Quickhull with integer normals that are never normalised, so every sign test is exact in fp64 (up to a resolution of 65,536). Faces in one plane are joined exactly, and corners on a straight edge dropped. Bullet builds the same hull by divide and conquer in 128-bit arithmetic.

Its vertices are grid points, so the error and overshoot rows are no longer 0: on these sets both are about 1e-4, inside half a cell's diagonal (1.7e-4 on the unit sets). The test checks it against Quickhull at tolerance 0 on the same snapped points: the same vertices and faces.

The snapping merges what lies within a cell. The duplicates set loses its near-twins (545 vertices to 500), the noisy box's noise partly goes into flat faces (105 vertices and 206 faces to 53 and 67), and the 5,000-point sphere and ellipsoid lose a few vertices that crowd one cell (5,000 to 4,966 and 4,828). A line set off the axes turns into a thin flat polygon of 6 vertices, as its points move off the line by up to half a cell.

Against the tolerance 0 Quickhull it builds the lean hull in 0.46 to 0.62 of the time on small round sets, the prism and the duplicates (sphere 500: 180 to 110 ns per point), 0.83 to 0.97 on the box, the ball of 1,000 and the 5,000-point spheres, and is slower where Quickhull's filter of inside points pays: ball 5000 2.5 times, slab 5000 2.1, lattice 1.7, flat 500 1.4, and line 100 5.2 (6 to 31 ns per point, the flat path after the set). It had no filter of inside points then: every grid point was hashed and placed on a face's list.

Since 2026-12-19 (f0c51a1) Quickhull's recursive filter runs on the grid points from 2,000 of them (grid_hull_options::filter_points), in exact integer tests, so the hull is the same. Measured apart from the matrix on balls, slabs and lattices of 2,000 to 20,000 points it takes 0.44 to 0.80 of the time, which brings the ball of 5,000 to 0.96 of Quickhull's at tolerance 0; surface-only input pays 2 to 20%. The results below are from before it.

### Support sampling (plan 9b step 8)

The sample 98 and sample 386 rows build with the fourth builder family through the overloads that take support_sample_options, at 2 and 4 steps: the input's support points along the integer directions on a cube's surface (98 and 386 of them), then Quickhull at its default options on those. One pass over the points keeps every direction's furthest point. The hull's vertices are input points, so it lies inside the input; the overshoot is 0 and the error is what is left out.

It is a count budget whose vertices are chosen by direction rather than by distance, so it compares with v128, the furthest-first budget of 128 vertices. Medians of three pinned runs, lean hull:

| points | v128 ns | v128 error | sample 98 ns | sample 98 error | sample 386 ns | sample 386 error |
|---|---|---|---|---|---|---|
| sphere 500 | 81.7 | 0.017 | 46.9 | 0.034 | 149.3 | 0.016 |
| sphere 5000 | 51.4 | 0.019 | 15.9 | 0.031 | 56.1 | 0.011 |
| ball 5000 | 16.8 | 0.015 | 15.7 | 0.040 | 48.6 | 0.012 |
| duplicates 1000 | 66.0 | 0.018 | 29.2 | 0.036 | 97.3 | 0.013 |
| slab 5000 | 16.4 | 0.00054 | 13.1 | 0.048 | 43.0 | 0.015 |

ns is the build time per input point, lower is better; error is the largest distance of an input point outside the hull over half the bounding box diagonal, lower is better. v128 ends at 128 vertices (55 on the slab); sample 98 has at most 98 and sample 386 at most 386.

Sample 98 is the cheapest build of any set on large inputs (16 ns per point on the 5,000-point sphere, against 51 for v128 and 303 for the exact hull), but per vertex it is about half as accurate as the furthest-first budget: twice v128's error with three quarters of its vertices. Sample 386 matches v128's error with two to three times the vertices at about the same time on 5,000 points. The scan costs about 0.11 ns per point and direction, so 386 directions cost 4 times 98. Thin shapes suit it worst: the slab's 98 directions find 18 vertices, error 0.048, where v128 is exact to 5e-4. Exact shapes stay exact: the box, the lattice and the line give the exact hull, and sphere 8 too.

### The vec3 face search (the support_scan exploration)

2026-12-18, the same machine and pinning, on d1b6c0c with batch::furthest_along on vec3s; the manifold tables alone, medians of three runs.

The bundled hull's lead came from its face search being the SIMD scan while the lean and polygon hulls looped over their vec3 normals. The library now has the scan on an array of vec3 (the explorations/support_scan README), and both of those face searches use it. That makes the comparison fair: all four layouts now search their normals with the same algorithm, three arrays or vec3s.

On the 500-point sphere's hull (968 faces) the lean and polygon manifolds now take 0.80 of their earlier time, and the gap to the bundled hull is down to 2 to 4% (median ratio over the 30 cells: lean 1.04, polygon 1.02 of bundled, against 1.28 before). Resting on a sphere: 381 and 385 ns against the bundled hull's 348, where before it was 862 and 854 against 435. On the box (6 faces) and the prism (34) nothing moved, within 2%.

So the polygon and bundled hulls are now the same thing stored two ways, as expected: the bundled hull's arrays keep a small edge on large hulls (a three-array scan does fewer operations than a vec3 one) and take 24 bytes a face where a vec3 takes 32. The rest of what separated the layouts, the climb against the scan and the face walk against the list, is unchanged.

The manifold rows in the results below are from before this change.

### Simple shapes at run time (the polytopes argument)

2026-12-18, the same machine and pinning, on 9f6a2bd; the build tables alone, medians of three runs.

The point sets above are mostly round or noisy, the hulls an asset pipeline builds. A program that builds hulls at run time more often builds simple shapes: a box, a wedge, a prism, a cut corner, from their corners alone. The `polytopes` argument builds 26 of those, 6 to 48 corners and no noise. Thirteen are exact: a box and a cube, prisms and antiprisms of 10 to 48 corners, and Platonic and Archimedean solids of 12 to 30. Thirteen are distorted, so that edges aren't orthogonal and some faces aren't planar: a sheared wedge, a parallelepiped, a tapered box, a rotated box, a box with a corner cut off, tapered and sheared hexagonal prisms, a rotated dodecahedron, and an octahedron, a cube, an icosahedron and a dodecahedron with their corners moved at random by 0.1 to 0.2.

The question was whether gift wrapping earns its place on these. It does, on half of them. The split is the shape of the faces, not their regularity or their angles. Where the hull's faces are polygons of four or more corners, gift wrapping takes 0.52 to 0.62 of Quickhull's time, on every such shape, slanted, sheared or rotated alike. Where they are triangles (the icosahedron, the jittered shapes) it takes 1.06 to 1.45 times as long. Shapes with both lie between: the antiprisms, the cuboctahedron and the icosidodecahedron at 0.77 to 0.92. Gift wrapping finds a whole face per turn of its plane, so a face of many corners costs it one step where Quickhull adds its corners one by one and merges the triangles.

The table is the polygon hull's; the full and lean hulls give the same ratios to within 0.05. Gift wrapping built the same vertices and faces as Quickhull at tolerance 0 on every set.

ns per input point, the fastest of 15 batches, medians of three runs, lower is better; the ratio is gift wrapping's time over default Quickhull's, below 1 faster.

| shape | Quickhull default | Quickhull tol 0 | gift wrap | grid | sample 98 | gift / default |
|---|---|---|---|---|---|---|
| box 8 | 144.1 | 131.0 | 80.0 | 56.9 | 174.9 | 0.56 |
| parallelepiped 8 | 149.3 | 137.5 | 80.2 | 58.7 | 177.6 | 0.54 |
| tapered box 8 | 144.0 | 129.4 | 80.1 | 54.4 | 169.4 | 0.56 |
| rotated box 8 | 147.5 | 135.4 | 80.4 | 63.2 | 175.4 | 0.55 |
| wedge 6 | 145.6 | 130.9 | 82.3 | 57.8 | 176.7 | 0.57 |
| cut box 10 | 150.8 | 138.2 | 77.9 | 56.3 | 163.4 | 0.52 |
| sheared hex 12 | 148.3 | 136.6 | 78.4 | 60.4 | 173.4 | 0.53 |
| dodecahedron 20 | 150.4 | 142.4 | 80.5 | 68.4 | 176.0 | 0.54 |
| rot. dodeca. 20 | 153.1 | 143.6 | 79.9 | 75.0 | 175.0 | 0.52 |
| trunc. oct. 24 | 155.0 | 147.7 | 87.1 | 64.8 | 178.3 | 0.56 |
| prism 48 | 160.8 | 151.7 | 108.8 | 66.6 | 123.4 | 0.68 |
| cuboctahedron 12 | 147.8 | 136.9 | 115.6 | 64.6 | 172.2 | 0.78 |
| icosidodeca. 30 | 152.0 | 143.5 | 140.6 | 77.4 | 168.9 | 0.92 |
| jit. octa. 6 | 118.3 | 103.0 | 109.2 | 60.8 | 150.9 | 0.92 |
| irreg. hexa. 8 | 121.0 | 111.1 | 128.5 | 62.2 | 155.9 | 1.06 |
| icosahedron 12 | 131.4 | 116.2 | 147.1 | 69.1 | 154.3 | 1.12 |
| jit. icosa. 12 | 128.6 | 118.6 | 150.0 | 67.5 | 156.8 | 1.17 |
| jit. dodeca. 20 | 135.3 | 128.1 | 185.7 | 75.1 | 160.5 | 1.37 |

The rest of the 26 follow the same split: the cube and the other prisms with the boxes, the antiprisms between.

Two things stand beside that. First, the grid hull is faster than both on every set, about 2 times Quickhull's speed even on the triangulated shapes. Its own build is incremental like Quickhull's, but exact, on integer normals, with no tolerance to keep. It is not a replacement here: its vertices are grid points, so they move by up to half a cell, and on slanted shapes the snapping splits planar faces (the parallelepiped gets 9 faces, the hexagonal prisms 12). But it shows that an incremental build of a few points can take half of Quickhull's time, so much of Quickhull's cost on simple shapes is fixed overhead rather than the hull itself. Where that overhead goes has not been measured. Second, sampling misses corners on simple shapes (one of the cut box's ten, and on the 48-corner prism, where it is also faster since it builds fewer).

So gift wrapping was not dominated on simple shapes then. Whether it stayed depended on Quickhull's fixed cost on a handful of points. The plain build (explorations/hull_plain) brought it below gift wrapping's on every shape, and gift wrapping was dropped.

## Results

2026-12-18, support sampling added, one pinned run (the first of three), with all five layouts and sixteen option sets.

#### Build, full hull

ns per input point, the fastest of 15 batches of builds in warm arenas, lower is better.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |     123.9 |     123.5 |     123.1 |     123.6 |     121.8 |     132.0 |     131.9 |     123.0 |     123.1 |     822.1 |     284.8 |    2217.2 |     128.3 |      70.2 |     151.1 |     216.6 |
| sphere 64        |     153.7 |     155.1 |     152.8 |     156.5 |     151.9 |      94.8 |     170.6 |     152.0 |     152.3 |     598.8 |     206.5 |     609.1 |     360.3 |      89.5 |     135.3 |     194.1 |
| sphere 500       |     181.2 |     178.6 |     180.6 |     181.9 |     189.7 |      31.9 |      79.6 |     182.6 |     181.0 |     212.9 |      76.1 |     281.3 |    2317.9 |     109.2 |      46.0 |     145.8 |
| sphere 5000      |     297.9 |     293.1 |     296.5 |     296.4 |     307.5 |      29.0 |      41.3 |     299.8 |     301.4 |     193.8 |      66.4 |     447.7 |   20098.4 |     289.4 |      15.7 |      53.2 |
| ellipsoid 500    |     191.4 |     192.5 |     185.2 |     187.4 |     191.0 |      33.5 |      78.8 |     188.1 |     186.3 |     216.7 |      78.2 |     282.0 |    2309.0 |     109.1 |      40.8 |     113.8 |
| ellipsoid 5000   |     305.5 |     304.8 |     306.1 |     303.1 |     304.3 |      28.0 |      42.1 |     306.7 |     307.6 |     186.6 |      64.1 |     449.5 |   19955.0 |     282.0 |      15.4 |      52.7 |
| ball 1000        |      35.1 |      36.4 |      34.7 |      34.9 |      44.1 |      19.5 |      37.0 |      34.9 |      38.5 |     172.8 |      60.4 |      69.3 |     569.4 |      33.9 |      24.9 |      58.8 |
| ball 5000        |      20.3 |      20.4 |      20.4 |      23.2 |      21.3 |      11.0 |      15.6 |      20.3 |      20.5 |     128.2 |      47.4 |      31.8 |    1255.8 |      49.4 |      15.7 |      47.1 |
| box 1000         |      27.6 |      27.7 |      27.7 |      25.5 |      37.5 |      23.7 |      34.5 |      27.6 |      27.5 |      57.3 |      28.3 |      78.8 |     426.9 |      25.0 |      14.4 |      41.7 |
| prism 64         |     157.9 |     155.7 |     154.4 |     154.9 |     153.8 |      98.0 |     174.2 |     155.4 |     157.8 |     707.0 |     199.6 |     588.0 |     126.9 |      71.8 |      89.9 |     204.3 |
| lattice 1000     |       5.6 |       5.6 |       5.6 |       6.6 |       5.6 |       5.6 |       5.6 |       5.5 |       5.6 |      22.7 |      11.8 |      11.2 |      19.9 |      10.6 |      14.4 |      41.2 |
| duplicates 1000  |     125.1 |     122.9 |     128.9 |     118.9 |     132.7 |      30.7 |      57.6 |     124.2 |     126.0 |     228.2 |      74.8 |     183.4 |    2435.0 |      55.2 |      28.6 |      96.8 |
| flat 500         |      21.9 |      21.7 |      21.8 |      21.8 |      22.2 |      22.1 |      22.2 |      21.7 |      21.7 |      44.4 |      44.8 |      43.9 |      55.4 |      31.4 |      13.6 |      41.6 |
| line 100         |       5.4 |       5.4 |       5.3 |       5.3 |       5.3 |       5.3 |       5.3 |       5.3 |       5.3 |      10.4 |      10.4 |      10.5 |       9.8 |      30.8 |      14.2 |      44.6 |
| slab 5000        |      19.9 |      19.7 |      20.3 |      23.4 |      21.3 |      11.4 |      16.7 |      20.0 |      20.1 |     146.3 |      50.4 |      30.3 |    1182.9 |      38.6 |      13.4 |      40.7 |

#### Build, lean hull

ns per input point, the fastest of 15 batches of builds in warm arenas, lower is better.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |     145.4 |     134.2 |     145.6 |     146.2 |     144.6 |     151.9 |     153.4 |     145.8 |     145.7 |     834.2 |     291.0 |    2231.1 |     140.0 |      83.0 |     171.0 |     235.9 |
| sphere 64        |     160.9 |     160.8 |     154.1 |     162.8 |     194.0 |     103.4 |     180.9 |     160.6 |     163.3 |     602.0 |     212.5 |     619.6 |     363.4 |      95.8 |     146.2 |     204.0 |
| sphere 500       |     180.4 |     182.5 |      93.9 |     180.5 |     190.3 |      37.4 |      81.7 |     179.3 |     179.4 |     214.9 |      75.8 |     283.9 |    2331.8 |     110.4 |      47.3 |     148.5 |
| sphere 5000      |     164.9 |     303.1 |      43.5 |     159.8 |     178.0 |      35.2 |      48.9 |     165.9 |     165.2 |     192.7 |      66.6 |     452.1 |   20139.6 |     293.0 |      16.8 |      58.2 |
| ellipsoid 500    |     179.5 |     190.2 |      75.7 |     182.5 |     189.5 |      39.0 |      87.8 |     182.0 |     181.3 |     216.0 |      78.8 |     284.3 |    2349.8 |     111.5 |      41.9 |     116.1 |
| ellipsoid 5000   |     133.7 |     308.7 |      41.0 |     128.1 |     140.4 |      34.0 |      47.9 |     134.7 |     132.6 |     185.9 |      65.5 |     449.1 |   20114.3 |     294.2 |      15.9 |      53.8 |
| ball 1000        |      35.4 |      35.5 |      31.6 |      35.8 |      39.8 |      21.9 |      39.9 |      35.6 |      36.4 |     171.0 |      61.3 |      70.0 |     569.1 |      34.2 |      25.6 |      59.7 |
| ball 5000        |      20.6 |      20.7 |      16.8 |      24.0 |      22.3 |      12.1 |      16.8 |      20.2 |      20.2 |     127.4 |      46.6 |      31.3 |    1264.0 |      48.7 |      15.8 |      47.7 |
| box 1000         |      13.8 |      27.7 |      14.0 |      10.9 |      24.1 |      24.2 |      24.2 |      13.9 |      14.9 |      56.5 |      28.5 |      78.4 |     426.9 |      23.5 |      14.8 |      45.0 |
| prism 64         |     170.2 |     158.6 |     169.0 |     170.9 |     170.6 |     110.4 |     185.0 |     171.0 |     168.0 |     699.5 |     210.9 |     590.0 |     125.8 |      73.8 |      97.3 |     218.1 |
| lattice 1000     |       5.8 |       5.7 |       5.8 |       6.8 |       5.8 |       5.8 |       5.7 |       5.8 |       5.8 |      23.3 |      14.0 |       9.2 |      19.8 |       9.8 |      13.8 |      41.5 |
| duplicates 1000  |     113.5 |     126.6 |      66.1 |     108.3 |     124.5 |      37.7 |      66.1 |     116.0 |     112.0 |     227.7 |      75.8 |     183.5 |    2450.6 |      57.1 |      30.1 |      97.0 |
| flat 500         |      22.4 |      22.2 |      22.2 |      22.2 |      22.5 |      22.4 |      22.4 |      22.2 |      22.2 |      44.9 |      45.3 |      43.8 |      55.9 |      31.9 |      13.8 |      41.1 |
| line 100         |       5.9 |       5.9 |       5.9 |       5.8 |       5.8 |       5.8 |       5.8 |       5.8 |       5.8 |      11.0 |      11.0 |      11.1 |      10.3 |      31.1 |      15.1 |      44.1 |
| slab 5000        |      13.9 |      20.4 |      16.7 |      18.2 |      17.6 |      15.5 |      16.1 |      14.7 |      13.9 |     149.9 |      51.6 |      30.2 |    1170.8 |      39.3 |      14.3 |      43.0 |

#### Build, polygons hull

ns per input point, the fastest of 15 batches of builds in warm arenas, lower is better.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |     120.0 |     111.5 |     120.5 |     120.8 |     125.0 |     146.3 |     130.8 |     120.5 |     173.5 |     806.2 |     265.9 |    2197.5 |     124.1 |      63.3 |     150.2 |     211.3 |
| sphere 64        |     151.3 |     144.8 |     140.9 |     150.9 |     150.7 |      98.0 |     170.6 |     161.5 |     202.5 |     587.2 |     204.3 |     610.9 |     358.1 |      83.7 |     137.2 |     193.9 |
| sphere 500       |     175.4 |     174.7 |      90.2 |     171.5 |     182.5 |      36.9 |      80.9 |     171.4 |     299.8 |     215.8 |      74.6 |     286.2 |    2364.3 |     103.3 |      45.5 |     145.9 |
| sphere 5000      |     160.3 |     287.5 |      42.6 |     154.7 |     172.0 |      34.7 |      49.1 |     158.9 |     414.1 |     195.9 |      67.8 |     449.9 |   19933.9 |     278.5 |      17.6 |      63.6 |
| ellipsoid 500    |     171.5 |     180.7 |      73.0 |     171.4 |     180.6 |      38.3 |      82.5 |     172.5 |     316.6 |     219.5 |      77.3 |     311.7 |    2330.9 |     101.4 |      39.8 |     111.9 |
| ellipsoid 5000   |     129.4 |     298.0 |      45.4 |     127.1 |     136.0 |      34.0 |      49.2 |     131.0 |     345.6 |     191.3 |      67.3 |     462.6 |   20087.2 |     277.1 |      15.4 |      52.8 |
| ball 1000        |      36.9 |      37.3 |      33.7 |      35.0 |      41.2 |      24.7 |      41.8 |      37.3 |      46.6 |     176.5 |      60.1 |      68.9 |     568.0 |      33.2 |      25.0 |      59.7 |
| ball 5000        |      22.9 |      23.1 |      18.7 |      22.8 |      24.7 |      15.2 |      20.2 |      24.5 |      28.4 |     128.0 |      46.6 |      31.5 |    1262.6 |      49.3 |      15.8 |      46.8 |
| box 1000         |      14.0 |      29.7 |      13.8 |      10.9 |      24.2 |      24.1 |      24.2 |      13.9 |      14.3 |      56.3 |      28.2 |      77.8 |     426.3 |      22.7 |      13.8 |      41.4 |
| prism 64         |     162.1 |     153.5 |     164.4 |     161.2 |     161.1 |     103.7 |     176.3 |     161.3 |     186.0 |     697.7 |     198.1 |     576.4 |     119.0 |      67.6 |      94.4 |     210.0 |
| lattice 1000     |       7.4 |       7.3 |       7.4 |       8.5 |       9.6 |       9.7 |       9.6 |       9.6 |       9.9 |      27.6 |      12.0 |       9.1 |      19.8 |       9.5 |      13.8 |      40.8 |
| duplicates 1000  |     111.5 |     122.0 |      67.6 |     103.5 |     120.9 |      41.1 |      68.2 |     110.6 |     179.6 |     230.3 |      75.1 |     187.4 |    2459.2 |      52.5 |      28.2 |      93.3 |
| flat 500         |      21.9 |      21.9 |      21.8 |      21.8 |      22.1 |      22.3 |      21.9 |      21.7 |      21.9 |      44.4 |      44.5 |      44.3 |      54.6 |      30.9 |      13.3 |      41.3 |
| line 100         |       5.3 |       5.3 |       5.3 |       5.3 |       5.3 |       5.3 |       5.3 |       5.3 |       5.3 |      10.4 |      10.4 |      10.2 |       9.7 |      30.0 |      14.1 |      44.5 |
| slab 5000        |      17.9 |      23.9 |      20.3 |      18.1 |      21.2 |      19.1 |      20.2 |      17.7 |      19.5 |     145.9 |      50.3 |      29.5 |    1202.9 |      40.6 |      13.6 |      48.5 |

#### Build, bundled hull

ns per input point, the fastest of 15 batches of builds in warm arenas, lower is better.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |     124.0 |     110.6 |     123.1 |     123.1 |     123.4 |     129.6 |     129.9 |     123.6 |     177.2 |     799.1 |     267.7 |    2161.1 |     124.1 |      62.8 |     150.5 |     218.6 |
| sphere 64        |     154.9 |     147.8 |     142.3 |     152.6 |     152.1 |     101.7 |     177.8 |     155.9 |     211.0 |     603.3 |     207.8 |     612.2 |     361.5 |      84.3 |     138.4 |     194.6 |
| sphere 500       |     173.4 |     172.8 |      90.7 |     173.1 |     183.4 |      37.2 |      81.2 |     174.9 |     303.9 |     213.2 |      76.7 |     304.0 |    2345.7 |     102.3 |      45.1 |     142.9 |
| sphere 5000      |     156.3 |     286.8 |      42.7 |     153.9 |     172.0 |      34.5 |      49.1 |     155.2 |     422.2 |     191.5 |      65.4 |     444.1 |   20183.3 |     283.4 |      15.6 |      52.9 |
| ellipsoid 500    |     172.4 |     180.2 |      72.0 |     172.3 |     180.9 |      37.8 |      82.4 |     171.7 |     308.5 |     219.8 |      77.1 |     291.0 |    2315.0 |     104.9 |      40.2 |     112.4 |
| ellipsoid 5000   |     132.1 |     298.7 |      41.1 |     125.6 |     134.1 |      33.2 |      47.8 |     130.4 |     277.3 |     185.9 |      64.8 |     447.7 |   20246.9 |     279.7 |      15.6 |      55.0 |
| ball 1000        |      36.9 |      36.9 |      33.5 |      34.0 |      41.1 |      24.4 |      41.4 |      37.1 |      47.3 |     172.8 |      59.9 |      69.2 |     568.2 |      33.0 |      24.9 |      58.8 |
| ball 5000        |      22.7 |      23.1 |      18.8 |      23.2 |      24.7 |      15.2 |      19.9 |      23.0 |      28.9 |     128.6 |      46.9 |      31.2 |    1265.4 |      47.5 |      15.4 |      47.0 |
| box 1000         |      14.1 |      30.3 |      13.9 |      11.0 |      23.9 |      24.3 |      24.5 |      13.9 |      14.2 |      57.9 |      28.4 |      80.7 |     423.8 |      22.7 |      13.7 |      40.5 |
| prism 64         |     162.2 |     151.6 |     161.4 |     163.7 |     160.7 |     104.4 |     179.8 |     161.0 |     180.4 |     687.6 |     196.1 |     572.6 |     118.3 |      66.3 |      93.0 |     212.2 |
| lattice 1000     |       7.5 |       7.4 |       7.4 |       6.8 |       7.4 |       7.4 |       7.4 |       9.9 |       7.7 |      23.1 |      11.5 |       9.0 |      19.7 |       9.6 |      13.9 |      40.4 |
| duplicates 1000  |     109.8 |     124.5 |      67.7 |     103.5 |     122.8 |      40.7 |      67.6 |     112.7 |     172.3 |     229.5 |      75.7 |     183.6 |    2449.2 |      52.9 |      28.6 |      94.2 |
| flat 500         |      21.9 |      21.8 |      21.8 |      21.8 |      21.9 |      22.1 |      22.1 |      21.9 |      22.1 |      44.2 |      44.3 |      44.2 |      55.0 |      31.0 |      14.0 |      41.2 |
| line 100         |       5.3 |       5.4 |       5.4 |       5.3 |       5.3 |       5.3 |       5.3 |       5.3 |       5.3 |      10.4 |      10.4 |      10.4 |       9.9 |      30.1 |      14.5 |      44.1 |
| slab 5000        |      17.6 |      24.3 |      20.2 |      18.4 |      21.1 |      19.2 |      19.9 |      17.4 |      19.2 |     147.7 |      51.9 |      31.4 |    1186.1 |      37.1 |      13.2 |      47.8 |

#### Build, half-edge hull

ns per input point, the fastest of 15 batches of builds in warm arenas, lower is better.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |     189.9 |     140.8 |     154.3 |     153.0 |     154.2 |     164.4 |     163.5 |     154.5 |     154.8 |     833.4 |     299.1 |    2218.3 |     147.8 |      90.5 |     183.2 |     248.1 |
| sphere 64        |     175.9 |     171.3 |     165.3 |     174.8 |     176.2 |     113.2 |     195.1 |     171.3 |     174.3 |     592.6 |     217.2 |     620.6 |     375.2 |     143.5 |     154.5 |     216.7 |
| sphere 500       |     194.0 |     198.8 |     101.1 |     193.7 |     204.4 |      38.1 |      86.2 |     195.1 |     194.5 |     215.4 |      76.8 |     286.6 |    2434.0 |     124.4 |      49.2 |     157.5 |
| sphere 5000      |     193.1 |     364.9 |      43.7 |     186.5 |     205.6 |      34.8 |      49.6 |     206.0 |     191.8 |     191.3 |      66.0 |     450.3 |   19967.2 |     365.9 |      16.2 |      56.3 |
| ellipsoid 500    |     193.0 |     207.9 |      83.4 |     199.8 |     208.7 |      40.4 |      88.2 |     192.9 |     195.1 |     220.9 |      82.3 |     289.5 |    2454.2 |     123.3 |      45.0 |     123.1 |
| ellipsoid 5000   |     161.1 |     378.5 |      42.5 |     153.4 |     161.9 |      33.6 |      48.4 |     165.5 |     158.3 |     187.9 |      64.9 |     448.7 |   20151.6 |     361.8 |      16.1 |      53.7 |
| ball 1000        |      40.4 |      39.9 |      35.8 |      37.5 |      44.2 |      25.3 |      43.9 |      40.2 |      40.1 |     174.9 |      60.6 |      69.8 |     568.6 |      36.0 |      26.1 |      61.1 |
| ball 5000        |      25.4 |      24.6 |      19.6 |      24.6 |      26.2 |      15.2 |      20.4 |      24.5 |      24.3 |     127.6 |      46.1 |      31.4 |    1264.4 |      58.0 |      15.9 |      47.6 |
| box 1000         |      14.1 |      32.6 |      14.1 |      11.1 |      24.5 |      24.4 |      24.4 |      14.1 |      14.2 |      57.2 |      28.8 |      78.5 |     430.2 |      23.7 |      13.9 |      41.1 |
| prism 64         |     172.3 |     163.4 |     175.8 |     177.3 |     172.5 |     113.4 |     191.4 |     172.4 |     174.3 |     698.9 |     208.2 |     593.6 |     130.0 |      77.7 |     100.8 |     224.8 |
| lattice 1000     |       7.4 |       7.4 |       7.5 |       7.0 |       7.6 |       7.6 |       7.6 |       7.6 |       7.5 |      23.1 |      12.0 |       9.2 |      19.9 |       9.7 |      14.1 |      41.4 |
| duplicates 1000  |     122.6 |     132.9 |      72.9 |     115.6 |     141.2 |      53.8 |      70.1 |     121.9 |     120.1 |     229.4 |      77.0 |     190.8 |    2519.2 |      64.0 |      31.6 |     100.4 |
| flat 500         |      22.4 |      22.4 |      22.0 |      22.2 |      22.2 |      22.6 |      22.2 |      22.2 |      22.4 |      45.3 |      45.2 |      44.7 |      56.2 |      31.6 |      14.0 |      41.9 |
| line 100         |       5.9 |       5.8 |       5.8 |       5.8 |       7.0 |       5.8 |       6.7 |       5.8 |       5.8 |      10.9 |      11.0 |      11.0 |      10.4 |      31.7 |      14.9 |      44.9 |
| slab 5000        |      17.1 |      24.4 |      20.2 |      18.5 |      21.5 |      19.1 |      20.1 |      17.7 |      17.0 |     147.0 |      50.3 |      30.5 |    1178.9 |      49.7 |      13.5 |      40.8 |

#### Memory, full hull

out / scratch bytes per input point (the hull kept, and a fresh scratch arena's high-water mark with the error pass), lower is better.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |  148 / 1754 |  148 / 1754 |  148 / 1754 |  148 / 1754 |  148 / 1754 |  148 / 1852 |  148 / 1852 |  148 / 1754 |  148 / 1754 |  148 / 4780 |  148 / 6148 |  148 / 6484 |  148 / 1398 |  148 / 2444 |  148 / 2226 |  148 / 3522 |
| sphere 64        |  162 / 1019 |  162 / 1019 |  162 / 1019 |  162 / 1019 |  162 / 1019 |   80 /  761 |  162 / 1019 |  162 / 1019 |  162 / 1019 |   40 / 2011 |   80 / 2655 |   40 / 3006 |  162 /  929 |  162 / 1579 |  129 /  914 |  160 / 1255 |
| sphere 500       |  164 /  927 |  164 /  927 |  164 /  927 |  164 /  927 |  164 /  927 |   10 /  630 |   42 /  723 |  164 /  927 |  164 /  927 |    5 / 1051 |   10 / 1480 |    5 / 1958 |  164 /  890 |  164 / 1481 |   32 /  207 |   99 /  617 |
| sphere 5000      |  164 /  915 |  164 /  915 |  164 /  915 |  164 /  915 |  164 /  915 |    1 /  630 |    4 /  721 |  164 /  915 |  164 /  915 |    1 /  924 |    1 / 1325 |    1 / 1819 |  164 /  858 |  163 / 1481 |    3 /   22 |   13 /   78 |
| ellipsoid 500    |  164 /  927 |  164 /  927 |  164 /  927 |  164 /  927 |  164 /  927 |   10 /  639 |   42 /  731 |  164 /  927 |  164 /  927 |    5 / 1051 |   10 / 1480 |    5 / 1958 |  164 /  890 |  164 / 1481 |   28 /  186 |   67 /  432 |
| ellipsoid 5000   |  164 /  915 |  164 /  915 |  164 /  915 |  164 /  915 |  164 /  915 |    1 /  629 |    4 /  717 |  164 /  915 |  164 /  915 |    1 /  924 |    1 / 1325 |    1 / 1819 |  164 /  858 |  158 / 1475 |    3 /   22 |   12 /   76 |
| ball 1000        |   23 /  255 |   23 /  255 |   23 /  255 |   23 /  534 |   23 /  276 |    5 /  255 |   21 /  270 |   23 /  255 |   23 /  255 |    3 /  319 |    5 /  511 |    3 /  571 |   23 /  660 |   23 /  616 |   13 /   85 |   19 /  130 |
| ball 5000        |   11 /  144 |   11 /  144 |   11 /  144 |   11 /  541 |   11 /  144 |    1 /  150 |    4 /  159 |   11 /  144 |   11 /  144 |    1 /  156 |    1 /  268 |    1 /  299 |   11 /  612 |   11 /  502 |    3 /   21 |    7 /   46 |
| box 1000         |   17 /  463 |   17 /  463 |   17 /  463 |   17 /  530 |   17 /  460 |    5 /  485 |   17 /  490 |   17 /  463 |   17 /  463 |    1 /  488 |    1 /  851 |    3 /  928 |   17 /  651 |    7 /  804 |    2 /   25 |    2 /   35 |
| prism 64         |   78 /  985 |   78 /  985 |   78 /  985 |   78 /  985 |   78 /  985 |   50 /  765 |   78 /  985 |   78 /  985 |   78 /  985 |   40 / 1977 |   53 / 2699 |   40 / 2921 |   78 /  800 |   78 / 1483 |   40 /  620 |   78 / 1235 |
| lattice 1000     |    1 /   55 |    1 /   55 |    1 /   55 |    1 /  529 |    1 /   55 |    1 /   55 |    1 /   55 |    1 /   55 |    1 /   55 |    1 /   80 |    1 /  124 |    1 /  126 |    1 /  639 |    1 /  265 |    1 /   19 |    1 /   29 |
| duplicates 1000  |   87 /  770 |   87 /  770 |   87 /  770 |   87 /  739 |   87 /  770 |    5 /  649 |   21 /  733 |   87 /  770 |   87 /  770 |    3 /  832 |    5 / 1277 |    3 / 1591 |   87 /  770 |   82 / 1087 |   16 /  103 |   53 /  327 |
| flat 500         |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   36 |    2 /   34 |    2 /   34 |    2 /  648 |    2 /  149 |    2 /   12 |    2 /   34 |
| line 100         |    3 /    6 |    3 /    6 |    3 /    6 |    3 /    6 |    3 /    6 |    3 /    6 |    3 /    6 |    3 /    6 |    3 /    6 |    3 /   26 |    3 /   16 |    3 /    6 |    3 /    7 |    5 /  129 |    3 /   39 |    3 /  144 |
| slab 5000        |   10 /  140 |   10 /  140 |   10 /  140 |   10 /  540 |   10 /  140 |    1 /  148 |    4 /  161 |   10 /  140 |   10 /  140 |    1 /  152 |    1 /  262 |    1 /  291 |   10 /  611 |    8 /  495 |    1 /    6 |    1 /   11 |

#### Memory, lean hull

out / scratch bytes per input point (the hull kept, and a fresh scratch arena's high-water mark with the error pass), lower is better.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |  136 / 1804 |  136 / 1804 |  136 / 1804 |  136 / 1804 |  136 / 1804 |  136 / 1852 |  136 / 1852 |  136 / 1804 |  136 / 1804 |  136 / 4804 |  136 / 6172 |  136 / 6508 |  136 / 1448 |  136 / 2444 |  136 / 2276 |  136 / 3572 |
| sphere 64        |  132 / 1081 |  132 / 1081 |  122 / 1037 |  132 / 1081 |  132 / 1081 |   66 /  791 |  132 / 1081 |  132 / 1081 |  132 / 1081 |   35 / 2019 |   66 / 2668 |   35 / 3014 |  132 /  991 |  132 / 1579 |  106 /  964 |  131 / 1316 |
| sphere 500       |  128 /  975 |  132 /  991 |   59 /  668 |  128 /  975 |  128 /  973 |    9 /  625 |   34 /  716 |  128 /  975 |  128 /  975 |    4 / 1052 |    9 / 1482 |    4 / 1959 |  132 /  954 |  132 / 1481 |   26 /  219 |   80 /  654 |
| sphere 5000      |   58 /  656 |  132 /  979 |    7 /  546 |   58 /  656 |   58 /  655 |    1 /  634 |    3 /  721 |   58 /  656 |   58 /  656 |    0 /  924 |    1 / 1325 |    0 / 1819 |  132 /  922 |  131 / 1481 |    3 /   23 |   10 /   83 |
| ellipsoid 500    |  122 /  948 |  132 /  991 |   41 /  592 |  122 /  948 |  122 /  945 |    9 /  639 |   34 /  731 |  122 /  948 |  122 /  948 |    4 / 1052 |    9 / 1482 |    4 / 1959 |  132 /  954 |  132 / 1481 |   23 /  197 |   54 /  456 |
| ellipsoid 5000   |   41 /  581 |  132 /  979 |    5 /  555 |   41 /  581 |   41 /  580 |    1 /  630 |    3 /  718 |   41 /  602 |   41 /  581 |    0 /  924 |    1 / 1325 |    0 / 1819 |  132 /  922 |  127 / 1475 |    3 /   23 |   10 /   79 |
| ball 1000        |   18 /  264 |   18 /  264 |   15 /  250 |   18 /  534 |   18 /  276 |    4 /  255 |   17 /  270 |   18 /  264 |   18 /  264 |    2 /  319 |    4 /  512 |    2 /  571 |   18 /  669 |   18 /  616 |   10 /   90 |   15 /  138 |
| ball 5000        |    8 /  146 |    9 /  148 |    5 /  136 |    8 /  541 |    8 /  145 |    1 /  150 |    3 /  158 |    8 /  146 |    8 /  146 |    0 /  156 |    1 /  269 |    0 /  299 |    9 /  616 |    9 /  502 |    2 /   22 |    6 /   48 |
| box 1000         |    1 /  461 |   14 /  463 |    1 /  461 |    1 /  529 |    1 /  460 |    1 /  461 |    1 /  461 |    1 /  487 |    1 /  461 |    1 /  488 |    1 /  851 |    2 /  929 |   14 /  658 |    5 /  804 |    1 /   22 |    1 /   32 |
| prism 64         |   65 / 1019 |   65 / 1019 |   65 / 1019 |   65 / 1019 |   65 / 1019 |   44 /  789 |   65 / 1019 |   65 / 1019 |   65 / 1019 |   35 / 1985 |   45 / 2709 |   35 / 2929 |   65 /  834 |   65 / 1483 |   35 /  637 |   65 / 1269 |
| lattice 1000     |    1 /   55 |    1 /   55 |    1 /   55 |    1 /  529 |    1 /   55 |    1 /   55 |    1 /   55 |    1 /   55 |    1 /   55 |    1 /   80 |    1 /  124 |    1 /  126 |    1 /  639 |    1 /  265 |    1 /   19 |    1 /   30 |
| duplicates 1000  |   64 /  716 |   70 /  804 |   29 /  574 |   64 /  684 |   63 /  715 |    4 /  651 |   17 /  733 |   64 /  716 |   64 /  716 |    2 /  832 |    4 / 1278 |    2 / 1591 |   70 /  804 |   66 / 1087 |   13 /  109 |   42 /  346 |
| flat 500         |    2 /   35 |    2 /   35 |    2 /   35 |    2 /   35 |    2 /   35 |    2 /   35 |    2 /   35 |    2 /   35 |    2 /   35 |    2 /   36 |    2 /   35 |    2 /   35 |    2 /  648 |    2 /  149 |    2 /   12 |    2 /   34 |
| line 100         |    4 /   16 |    4 /    6 |    4 /   16 |    4 /   16 |    4 /   16 |    4 /   16 |    4 /   16 |    4 /   16 |    4 /   16 |    4 /   26 |    4 /   16 |    4 /   16 |    4 /    7 |    6 /  129 |    4 /   39 |    4 /  144 |
| slab 5000        |    2 /  132 |    8 /  144 |    1 /  132 |    2 /  538 |    2 /  132 |    1 /  133 |    1 /  133 |    2 /  151 |    2 /  132 |    0 /  152 |    1 /  263 |    0 /  291 |    8 /  614 |    7 /  495 |    0 /    7 |    1 /   11 |

#### Memory, polygons hull

out / scratch bytes per input point (the hull kept, and a fresh scratch arena's high-water mark with the error pass), lower is better.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |  128 / 1748 |  128 / 1748 |  128 / 1748 |  128 / 1748 |  128 / 1748 |  128 / 1852 |  128 / 1852 |  128 / 1748 |  128 / 2044 |  128 / 3795 |  128 / 4692 |  128 / 5028 |  128 / 1392 |  128 / 2444 |  128 / 2187 |  128 / 3483 |
| sphere 64        |  135 / 1015 |  135 / 1015 |  124 /  975 |  135 / 1015 |  135 / 1015 |   67 /  759 |  135 / 1015 |  135 / 1015 |  128 / 1382 |   32 / 1520 |   67 / 2181 |   32 / 2515 |  135 /  925 |  135 / 1579 |  108 /  782 |  133 / 1097 |
| sphere 500       |  132 /  909 |  136 /  923 |   60 /  638 |  132 /  909 |  132 /  907 |    9 /  625 |   35 /  716 |  132 /  909 |  109 / 1261 |    4 /  988 |    9 / 1420 |    4 / 1895 |  136 /  886 |  136 / 1481 |   27 /  177 |   82 /  528 |
| sphere 5000      |   60 /  626 |  136 /  911 |    7 /  546 |   60 /  626 |   60 /  625 |    1 /  634 |    3 /  721 |   60 /  626 |   37 /  776 |    0 /  918 |    1 / 1319 |    0 / 1813 |  136 /  854 |  135 / 1481 |    3 /   19 |   10 /   67 |
| ellipsoid 500    |  126 /  886 |  136 /  923 |   42 /  571 |  126 /  886 |  125 /  882 |    9 /  639 |   35 /  731 |  126 /  886 |   98 / 1217 |    4 /  988 |    9 / 1420 |    4 / 1895 |  136 /  886 |  136 / 1481 |   24 /  159 |   55 /  370 |
| ellipsoid 5000   |   43 /  570 |  136 /  911 |    5 /  555 |   43 /  570 |   42 /  559 |    1 /  630 |    3 /  718 |   43 /  602 |   28 /  668 |    0 /  918 |    1 / 1319 |    0 / 1813 |  136 /  854 |  131 / 1475 |    3 /   19 |   10 /   64 |
| ball 1000        |   19 /  254 |   19 /  255 |   15 /  242 |   19 /  534 |   19 /  276 |    4 /  255 |   17 /  270 |   19 /  259 |   17 /  305 |    2 /  287 |    4 /  481 |    2 /  539 |   19 /  659 |   19 /  616 |   11 /   73 |   16 /  113 |
| ball 5000        |    8 /  142 |    9 /  144 |    5 /  136 |    8 /  541 |    8 /  141 |    1 /  150 |    3 /  158 |    8 /  143 |    7 /  165 |    0 /  150 |    1 /  262 |    0 /  293 |    9 /  611 |    9 /  502 |    3 /   18 |    6 /   39 |
| box 1000         |    1 /  461 |   14 /  463 |    1 /  461 |    1 /  529 |    1 /  460 |    1 /  461 |    1 /  461 |    1 /  487 |    1 /  461 |    1 /  476 |    1 /  839 |    2 /  900 |   14 /  651 |    5 /  804 |    1 /   21 |    1 /   32 |
| prism 64         |   62 /  981 |   62 /  981 |   62 /  981 |   62 /  981 |   62 /  981 |   42 /  766 |   62 /  981 |   62 /  981 |   62 / 1129 |   32 / 1486 |   43 / 2199 |   32 / 2430 |   62 /  796 |   62 / 1483 |   32 /  561 |   62 / 1142 |
| lattice 1000     |    1 /   55 |    1 /   55 |    1 /   55 |    1 /  529 |    1 /   55 |    1 /   55 |    1 /   55 |    1 /   55 |    1 /   55 |    1 /   68 |    1 /  112 |    1 /  114 |    1 /  639 |    1 /  265 |    1 /   18 |    1 /   29 |
| duplicates 1000  |   66 /  683 |   72 /  768 |   30 /  574 |   66 /  652 |   65 /  682 |    4 /  651 |   17 /  733 |   66 /  683 |   54 /  858 |    2 /  800 |    4 / 1247 |    2 / 1559 |   72 /  768 |   68 / 1087 |   13 /   88 |   43 /  279 |
| flat 500         |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   36 |    2 /   34 |    2 /   34 |    2 /  648 |    2 /  149 |    1 /   12 |    2 /   33 |
| line 100         |    3 /   16 |    3 /    5 |    3 /   16 |    3 /   16 |    3 /   16 |    3 /   16 |    3 /   16 |    3 /   16 |    3 /   16 |    3 /   26 |    3 /   16 |    3 /   16 |    3 /    6 |    5 /  129 |    3 /   39 |    3 /  144 |
| slab 5000        |    2 /  132 |    8 /  140 |    1 /  132 |    2 /  538 |    2 /  132 |    1 /  133 |    1 /  133 |    2 /  151 |    1 /  132 |    0 /  146 |    1 /  256 |    0 /  285 |    8 /  610 |    7 /  495 |    0 /    6 |    1 /   10 |

#### Memory, bundled hull

out / scratch bytes per input point (the hull kept, and a fresh scratch arena's high-water mark with the error pass), lower is better.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |  120 / 1748 |  120 / 1748 |  120 / 1748 |  120 / 1748 |  120 / 1748 |  120 / 1852 |  120 / 1852 |  120 / 1748 |  120 / 2044 |  120 / 3795 |  120 / 4692 |  120 / 5028 |  120 / 1392 |  120 / 2444 |  120 / 2187 |  120 / 3483 |
| sphere 64        |  120 / 1015 |  120 / 1015 |  112 /  975 |  120 / 1015 |  120 / 1015 |   60 /  759 |  120 / 1015 |  120 / 1015 |  114 / 1382 |   32 / 1520 |   60 / 2181 |   32 / 2515 |  120 /  925 |  120 / 1579 |   96 /  782 |  119 / 1097 |
| sphere 500       |  117 /  909 |  120 /  923 |   53 /  638 |  117 /  909 |  116 /  907 |    8 /  625 |   31 /  716 |  117 /  909 |   97 / 1261 |    4 /  988 |    8 / 1420 |    4 / 1895 |  120 /  886 |  120 / 1481 |   24 /  177 |   73 /  528 |
| sphere 5000      |   53 /  626 |  120 /  911 |    6 /  546 |   53 /  626 |   53 /  625 |    1 /  634 |    3 /  721 |   53 /  626 |   33 /  776 |    0 /  918 |    1 / 1319 |    0 / 1813 |  120 /  854 |  119 / 1481 |    2 /   19 |    9 /   67 |
| ellipsoid 500    |  111 /  886 |  120 /  923 |   37 /  571 |  111 /  886 |  110 /  882 |    8 /  639 |   31 /  731 |  111 /  886 |   88 / 1217 |    4 /  988 |    8 / 1420 |    4 / 1895 |  120 /  886 |  120 / 1481 |   21 /  159 |   49 /  370 |
| ellipsoid 5000   |   38 /  570 |  120 /  911 |    4 /  555 |   38 /  570 |   37 /  559 |    1 /  630 |    3 /  718 |   38 /  602 |   25 /  668 |    0 /  918 |    1 / 1319 |    0 / 1813 |  120 /  854 |  116 / 1475 |    2 /   19 |    9 /   64 |
| ball 1000        |   17 /  254 |   17 /  255 |   14 /  242 |   17 /  534 |   17 /  276 |    4 /  255 |   15 /  270 |   17 /  259 |   15 /  305 |    2 /  287 |    4 /  481 |    2 /  539 |   17 /  659 |   17 /  616 |    9 /   73 |   14 /  113 |
| ball 5000        |    7 /  142 |    8 /  144 |    4 /  136 |    7 /  541 |    7 /  141 |    1 /  150 |    3 /  158 |    7 /  143 |    7 /  165 |    0 /  150 |    1 /  262 |    0 /  293 |    8 /  611 |    8 /  502 |    2 /   18 |    5 /   39 |
| box 1000         |    1 /  461 |   13 /  463 |    1 /  461 |    1 /  529 |    1 /  460 |    1 /  461 |    1 /  461 |    1 /  487 |    1 /  461 |    1 /  476 |    1 /  839 |    2 /  900 |   13 /  651 |    5 /  804 |    1 /   21 |    1 /   32 |
| prism 64         |   58 /  981 |   58 /  981 |   58 /  981 |   58 /  981 |   58 /  981 |   40 /  766 |   58 /  981 |   58 /  981 |   58 / 1129 |   32 / 1486 |   40 / 2199 |   32 / 2430 |   58 /  796 |   58 / 1483 |   32 /  561 |   58 / 1142 |
| lattice 1000     |    1 /   55 |    1 /   55 |    1 /   55 |    1 /  529 |    1 /   55 |    1 /   55 |    1 /   55 |    1 /   55 |    1 /   55 |    1 /   68 |    1 /  112 |    1 /  114 |    1 /  639 |    1 /  265 |    1 /   18 |    1 /   29 |
| duplicates 1000  |   58 /  683 |   64 /  768 |   26 /  574 |   58 /  652 |   58 /  682 |    4 /  651 |   15 /  733 |   58 /  683 |   48 /  858 |    2 /  800 |    4 / 1247 |    2 / 1559 |   64 /  768 |   60 / 1087 |   12 /   88 |   38 /  279 |
| flat 500         |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   34 |    2 /   36 |    2 /   34 |    2 /   34 |    2 /  648 |    2 /  149 |    2 /   12 |    2 /   33 |
| line 100         |    3 /   16 |    3 /    5 |    3 /   16 |    3 /   16 |    3 /   16 |    3 /   16 |    3 /   16 |    3 /   16 |    3 /   16 |    3 /   26 |    3 /   16 |    3 /   16 |    3 /    6 |    5 /  129 |    3 /   39 |    3 /  144 |
| slab 5000        |    2 /  132 |    7 /  140 |    1 /  132 |    2 /  538 |    2 /  132 |    1 /  133 |    1 /  133 |    2 /  151 |    1 /  132 |    0 /  146 |    1 /  256 |    0 /  285 |    7 /  610 |    6 /  495 |    0 /    6 |    1 /   10 |

#### Memory, half-edge hull

out / scratch bytes per input point (the hull kept, and a fresh scratch arena's high-water mark with the error pass), lower is better.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |  172 / 1748 |  172 / 1748 |  172 / 1748 |  172 / 1748 |  172 / 1748 |  172 / 1852 |  172 / 1852 |  172 / 1748 |  172 / 1748 |  172 / 3795 |  172 / 4692 |  172 / 5028 |  172 / 1392 |  172 / 2444 |  172 / 2187 |  172 / 3483 |
| sphere 64        |  172 / 1015 |  172 / 1015 |  160 /  975 |  172 / 1015 |  172 / 1015 |   86 /  759 |  172 / 1015 |  172 / 1015 |  172 / 1015 |   47 / 1520 |   86 / 2181 |   47 / 2515 |  172 /  925 |  172 / 1579 |  138 /  862 |  170 / 1196 |
| sphere 500       |  167 /  909 |  172 /  923 |   76 /  638 |  167 /  909 |  166 /  907 |   11 /  625 |   44 /  716 |  167 /  909 |  167 /  909 |    6 /  988 |   11 / 1420 |    6 / 1895 |  172 /  886 |  172 / 1481 |   34 /  197 |  104 /  591 |
| sphere 5000      |   76 /  626 |  172 /  911 |    9 /  546 |   76 /  626 |   76 /  625 |    1 /  634 |    4 /  721 |   76 /  626 |   76 /  626 |    1 /  918 |    1 / 1319 |    1 / 1813 |  172 /  854 |  171 / 1481 |    3 /   21 |   13 /   75 |
| ellipsoid 500    |  159 /  886 |  172 /  923 |   54 /  571 |  159 /  886 |  158 /  882 |   11 /  639 |   44 /  731 |  159 /  886 |  159 /  886 |    6 /  988 |   11 / 1420 |    6 / 1895 |  172 /  886 |  172 / 1481 |   30 /  177 |   70 /  412 |
| ellipsoid 5000   |   54 /  570 |  172 /  911 |    6 /  555 |   54 /  570 |   54 /  559 |    1 /  630 |    4 /  718 |   54 /  602 |   54 /  570 |    1 /  918 |    1 / 1319 |    1 / 1813 |  172 /  854 |  166 / 1475 |    3 /   21 |   13 /   72 |
| ball 1000        |   24 /  254 |   24 /  255 |   20 /  242 |   24 /  534 |   24 /  276 |    6 /  255 |   22 /  270 |   24 /  259 |   24 /  254 |    3 /  287 |    6 /  481 |    3 /  539 |   24 /  659 |   24 /  616 |   13 /   81 |   20 /  125 |
| ball 5000        |   11 /  142 |   11 /  144 |    6 /  136 |   11 /  541 |   10 /  141 |    1 /  150 |    4 /  158 |   11 /  143 |   11 /  142 |    1 /  150 |    1 /  262 |    1 /  293 |   11 /  611 |   11 /  502 |    3 /   20 |    7 /   44 |
| box 1000         |    1 /  461 |   18 /  463 |    1 /  461 |    1 /  529 |    1 /  460 |    1 /  461 |    1 /  461 |    1 /  487 |    1 /  461 |    1 /  476 |    1 /  839 |    3 /  900 |   18 /  651 |    7 /  804 |    1 /   21 |    1 /   32 |
| prism 64         |   88 /  981 |   88 /  981 |   88 /  981 |   88 /  981 |   88 /  981 |   59 /  766 |   88 /  981 |   88 /  981 |   88 /  981 |   47 / 1486 |   59 / 2199 |   47 / 2430 |   88 /  796 |   88 / 1483 |   47 /  589 |   88 / 1198 |
| lattice 1000     |    1 /   55 |    1 /   55 |    1 /   55 |    1 /  529 |    1 /   55 |    1 /   55 |    1 /   55 |    1 /   55 |    1 /   55 |    1 /   68 |    1 /  112 |    1 /  114 |    1 /  639 |    1 /  265 |    1 /   18 |    1 /   29 |
| duplicates 1000  |   83 /  683 |   91 /  768 |   38 /  574 |   83 /  652 |   83 /  682 |    6 /  651 |   22 /  733 |   83 /  683 |   83 /  683 |    3 /  800 |    6 / 1247 |    3 / 1559 |   91 /  768 |   86 / 1087 |   17 /   98 |   55 /  313 |
| flat 500         |    3 /   36 |    3 /   36 |    3 /   36 |    3 /   36 |    3 /   36 |    3 /   36 |    3 /   36 |    3 /   36 |    3 /   36 |    3 /   36 |    3 /   36 |    3 /   36 |    3 /  648 |    3 /  149 |    2 /   13 |    3 /   35 |
| line 100         |    4 /   16 |    4 /    5 |    4 /   16 |    4 /   16 |    4 /   16 |    4 /   16 |    4 /   16 |    4 /   16 |    4 /   16 |    4 /   26 |    4 /   16 |    4 /   16 |    4 /    6 |    8 /  129 |    4 /   39 |    4 /  144 |
| slab 5000        |    2 /  132 |   11 /  140 |    2 /  132 |    2 /  538 |    3 /  132 |    1 /  133 |    2 /  133 |    2 /  151 |    2 /  132 |    1 /  146 |    1 /  256 |    1 /  285 |   11 /  610 |    9 /  495 |    1 /    6 |    1 /   10 |

#### Counts, full hull

vertices / faces of the hull (a star: the count budget ended the build); fewer is cheaper at equal error.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |
| sphere 64        |   64 /  124 |   64 /  124 |   64 /  124 |   64 /  124 |   64 /  124 |   32 /   60* |   64 /  124 |   64 /  124 |   64 /  124 |   32 /   18* |   32 /   60* |   32 /   18* |   64 /  124 |   64 /  124 |   51 /   98 |   63 /  122 |
| sphere 500       |  500 /  996 |  500 /  996 |  500 /  996 |  500 /  996 |  500 /  996 |   32 /   60* |  128 /  252* |  500 /  996 |  500 /  996 |   32 /   18* |   32 /   60* |   32 /   18* |  500 /  996 |  500 /  996 |   98 /  192 |  304 /  604 |
| sphere 5000      | 5000 / 9996 | 5000 / 9996 | 5000 / 9996 | 5000 / 9996 | 5000 / 9996 |   32 /   60* |  128 /  252* | 5000 / 9996 | 5000 / 9996 |   32 /   18* |   32 /   60* |   32 /   18* | 5000 / 9996 | 4966 / 9928 |   98 /  192 |  386 /  768 |
| ellipsoid 500    |  500 /  996 |  500 /  996 |  500 /  996 |  500 /  996 |  500 /  996 |   32 /   60* |  128 /  252* |  500 /  996 |  500 /  996 |   32 /   18* |   32 /   60* |   32 /   18* |  500 /  996 |  500 /  996 |   87 /  170 |  206 /  408 |
| ellipsoid 5000   | 5000 / 9996 | 5000 / 9996 | 5000 / 9996 | 5000 / 9996 | 5000 / 9996 |   32 /   60* |  128 /  252* | 5000 / 9996 | 5000 / 9996 |   32 /   18* |   32 /   60* |   32 /   18* | 5000 / 9996 | 4828 / 9649 |   98 /  192 |  374 /  744 |
| ball 1000        |  139 /  274 |  139 /  274 |  139 /  274 |  139 /  274 |  139 /  274 |   32 /   60* |  128 /  252* |  139 /  274 |  139 /  274 |   32 /   18* |   32 /   60* |   32 /   18* |  139 /  274 |  139 /  274 |   78 /  152 |  115 /  226 |
| ball 5000        |  326 /  648 |  326 /  648 |  326 /  648 |  326 /  648 |  326 /  648 |   32 /   60* |  128 /  252* |  326 /  648 |  326 /  648 |   32 /   18* |   32 /   60* |   32 /   18* |  326 /  648 |  325 /  646 |   94 /  184 |  214 /  424 |
| box 1000         |  105 /  206 |  105 /  206 |  105 /  206 |  105 /  206 |  105 /  206 |   32 /   60* |  105 /  206 |  105 /  206 |  105 /  206 |    8 /    6 |    8 /    6 |   28 /   22 |  105 /  206 |   53 /   67 |   14 /   24 |   14 /   24 |
| prism 64         |   64 /   34 |   64 /   34 |   64 /   34 |   64 /   34 |   64 /   34 |   32 /   28* |   64 /   34 |   64 /   34 |   64 /   34 |   32 /   18* |   32 /   31* |   32 /   18* |   64 /   34 |   64 /   34 |   32 /   18 |   64 /   34 |
| lattice 1000     |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |
| duplicates 1000  |  545 / 1041 |  545 / 1041 |  545 / 1041 |  545 / 1041 |  545 / 1041 |   32 /   60* |  128 /  252* |  545 / 1041 |  545 / 1041 |   32 /   18* |   32 /   60* |   32 /   18* |  545 / 1041 |  500 /  996 |   97 /  190 |  323 /  642 |
| flat 500         |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   15 /    2 |   19 /    2 |
| line 100         |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    6 /    2 |    2 /    0 |    2 /    0 |
| slab 5000        |  305 /  606 |  305 /  606 |  305 /  606 |  305 /  606 |  305 /  606 |   32 /   60* |  128 /  252* |  305 /  606 |  305 /  606 |   32 /   18* |   32 /   60* |   32 /   18* |  305 /  606 |  260 /  508 |   18 /   32 |   30 /   56 |

#### Counts, lean hull

vertices / faces of the hull (a star: the count budget ended the build); fewer is cheaper at equal error.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |
| sphere 64        |   64 /  124 |   64 /  124 |   59 /  114 |   64 /  124 |   64 /  124 |   32 /   60* |   64 /  124 |   64 /  124 |   64 /  124 |   32 /   18* |   32 /   60* |   32 /   18* |   64 /  124 |   64 /  124 |   51 /   98 |   63 /  122 |
| sphere 500       |  486 /  968 |  500 /  996 |  221 /  438 |  486 /  968 |  484 /  964 |   32 /   60* |  128 /  252* |  486 /  968 |  486 /  968 |   32 /   18* |   32 /   60* |   32 /   18* |  500 /  996 |  500 /  996 |   98 /  192 |  302 /  600 |
| sphere 5000      | 2210 / 4416 | 5000 / 9996 |  258 /  512 | 2210 / 4416 | 2207 / 4410 |   32 /   60* |  128 /  252* | 2210 / 4416 | 2210 / 4416 |   32 /   18* |   32 /   60* |   32 /   18* | 5000 / 9996 | 4966 / 9928 |   98 /  192 |  386 /  768 |
| ellipsoid 500    |  463 /  922 |  500 /  996 |  156 /  308 |  463 /  922 |  460 /  916 |   32 /   60* |  128 /  252* |  463 /  922 |  463 /  922 |   32 /   18* |   32 /   60* |   32 /   18* |  500 /  996 |  500 /  996 |   87 /  170 |  204 /  404 |
| ellipsoid 5000   | 1567 / 3130 | 5000 / 9996 |  170 /  336 | 1567 / 3130 | 1556 / 3108 |   32 /   60* |  128 /  252* | 1567 / 3130 | 1567 / 3130 |   32 /   18* |   32 /   60* |   32 /   18* | 5000 / 9996 | 4828 / 9649 |   98 /  192 |  364 /  724 |
| ball 1000        |  138 /  272 |  139 /  274 |  114 /  224 |  138 /  272 |  139 /  274 |   32 /   60* |  128 /  252* |  138 /  272 |  138 /  272 |   32 /   18* |   32 /   60* |   32 /   18* |  139 /  274 |  139 /  274 |   78 /  152 |  115 /  226 |
| ball 5000        |  312 /  620 |  326 /  648 |  184 /  364 |  312 /  620 |  304 /  604 |   32 /   60* |  128 /  252* |  312 /  620 |  312 /  620 |   32 /   18* |   32 /   60* |   32 /   18* |  326 /  648 |  325 /  646 |   94 /  184 |  214 /  424 |
| box 1000         |    8 /    6 |  105 /  206 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |   28 /   22 |  105 /  206 |   53 /   67 |    8 /    6 |    8 /    6 |
| prism 64         |   64 /   34 |   64 /   34 |   64 /   34 |   64 /   34 |   64 /   34 |   32 /   30* |   64 /   34 |   64 /   34 |   64 /   34 |   32 /   18* |   32 /   31* |   32 /   18* |   64 /   34 |   64 /   34 |   32 /   18 |   64 /   34 |
| lattice 1000     |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |
| duplicates 1000  |  482 /  960 |  545 / 1041 |  220 /  436 |  482 /  960 |  480 /  956 |   32 /   60* |  128 /  252* |  482 /  960 |  482 /  960 |   32 /   18* |   32 /   60* |   32 /   18* |  545 / 1041 |  500 /  996 |   97 /  190 |  320 /  636 |
| flat 500         |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   15 /    2 |   19 /    2 |
| line 100         |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    6 /    2 |    2 /    0 |    2 /    0 |
| slab 5000        |   67 /  130 |  305 /  606 |   50 /   96 |   66 /  128 |   73 /  142 |   32 /   60* |   55 /  106 |   71 /  138 |   67 /  130 |   32 /   18* |   32 /   60* |   32 /   18* |  305 /  606 |  260 /  508 |   18 /   32 |   30 /   56 |

#### Counts, polygons hull

vertices / faces of the hull (a star: the count budget ended the build); fewer is cheaper at equal error.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |
| sphere 64        |   64 /  124 |   64 /  124 |   59 /  114 |   64 /  124 |   64 /  124 |   32 /   60* |   64 /  124 |   64 /  124 |   64 /  115 |   32 /   18* |   32 /   60* |   32 /   18* |   64 /  124 |   64 /  124 |   51 /   98 |   63 /  122 |
| sphere 500       |  486 /  968 |  500 /  996 |  221 /  438 |  486 /  968 |  484 /  964 |   32 /   60* |  128 /  252* |  486 /  968 |  486 /  742 |   32 /   18* |   32 /   60* |   32 /   18* |  500 /  996 |  500 /  996 |   98 /  192 |  302 /  600 |
| sphere 5000      | 2210 / 4416 | 5000 / 9996 |  258 /  512 | 2210 / 4416 | 2207 / 4410 |   32 /   60* |  128 /  252* | 2210 / 4416 | 2210 / 2189 |   32 /   18* |   32 /   60* |   32 /   18* | 5000 / 9996 | 4966 / 9928 |   98 /  192 |  386 /  768 |
| ellipsoid 500    |  463 /  922 |  500 /  996 |  156 /  308 |  463 /  922 |  460 /  916 |   32 /   60* |  128 /  252* |  463 /  922 |  463 /  659 |   32 /   18* |   32 /   60* |   32 /   18* |  500 /  996 |  500 /  996 |   87 /  170 |  204 /  404 |
| ellipsoid 5000   | 1567 / 3130 | 5000 / 9996 |  170 /  336 | 1567 / 3130 | 1556 / 3108 |   32 /   60* |  128 /  252* | 1567 / 3130 | 1567 / 1735 |   32 /   18* |   32 /   60* |   32 /   18* | 5000 / 9996 | 4828 / 9649 |   98 /  192 |  364 /  724 |
| ball 1000        |  138 /  272 |  139 /  274 |  114 /  224 |  138 /  272 |  139 /  274 |   32 /   60* |  128 /  252* |  138 /  272 |  138 /  244 |   32 /   18* |   32 /   60* |   32 /   18* |  139 /  274 |  139 /  274 |   78 /  152 |  115 /  226 |
| ball 5000        |  312 /  620 |  326 /  648 |  184 /  364 |  312 /  620 |  304 /  604 |   32 /   60* |  128 /  252* |  312 /  620 |  312 /  523 |   32 /   18* |   32 /   60* |   32 /   18* |  326 /  648 |  325 /  646 |   94 /  184 |  214 /  424 |
| box 1000         |    8 /    6 |  105 /  206 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |   28 /   22 |  105 /  206 |   53 /   67 |    8 /    6 |    8 /    6 |
| prism 64         |   64 /   34 |   64 /   34 |   64 /   34 |   64 /   34 |   64 /   34 |   32 /   30* |   64 /   34 |   64 /   34 |   64 /   34 |   32 /   18* |   32 /   31* |   32 /   18* |   64 /   34 |   64 /   34 |   32 /   18 |   64 /   34 |
| lattice 1000     |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |
| duplicates 1000  |  482 /  960 |  545 / 1041 |  220 /  436 |  482 /  960 |  480 /  956 |   32 /   60* |  128 /  252* |  482 /  960 |  482 /  745 |   32 /   18* |   32 /   60* |   32 /   18* |  545 / 1041 |  500 /  996 |   97 /  190 |  320 /  636 |
| flat 500         |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   15 /    2 |   19 /    2 |
| line 100         |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    6 /    2 |    2 /    0 |    2 /    0 |
| slab 5000        |   67 /  130 |  305 /  606 |   50 /   96 |   66 /  128 |   73 /  142 |   32 /   60* |   55 /  106 |   71 /  138 |   67 /   49 |   32 /   18* |   32 /   60* |   32 /   18* |  305 /  606 |  260 /  508 |   18 /   32 |   30 /   56 |

#### Counts, bundled hull

vertices / faces of the hull (a star: the count budget ended the build); fewer is cheaper at equal error.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |
| sphere 64        |   64 /  124 |   64 /  124 |   59 /  114 |   64 /  124 |   64 /  124 |   32 /   60* |   64 /  124 |   64 /  124 |   64 /  115 |   32 /   18* |   32 /   60* |   32 /   18* |   64 /  124 |   64 /  124 |   51 /   98 |   63 /  122 |
| sphere 500       |  486 /  968 |  500 /  996 |  221 /  438 |  486 /  968 |  484 /  964 |   32 /   60* |  128 /  252* |  486 /  968 |  486 /  742 |   32 /   18* |   32 /   60* |   32 /   18* |  500 /  996 |  500 /  996 |   98 /  192 |  302 /  600 |
| sphere 5000      | 2210 / 4416 | 5000 / 9996 |  258 /  512 | 2210 / 4416 | 2207 / 4410 |   32 /   60* |  128 /  252* | 2210 / 4416 | 2210 / 2189 |   32 /   18* |   32 /   60* |   32 /   18* | 5000 / 9996 | 4966 / 9928 |   98 /  192 |  386 /  768 |
| ellipsoid 500    |  463 /  922 |  500 /  996 |  156 /  308 |  463 /  922 |  460 /  916 |   32 /   60* |  128 /  252* |  463 /  922 |  463 /  659 |   32 /   18* |   32 /   60* |   32 /   18* |  500 /  996 |  500 /  996 |   87 /  170 |  204 /  404 |
| ellipsoid 5000   | 1567 / 3130 | 5000 / 9996 |  170 /  336 | 1567 / 3130 | 1556 / 3108 |   32 /   60* |  128 /  252* | 1567 / 3130 | 1567 / 1735 |   32 /   18* |   32 /   60* |   32 /   18* | 5000 / 9996 | 4828 / 9649 |   98 /  192 |  364 /  724 |
| ball 1000        |  138 /  272 |  139 /  274 |  114 /  224 |  138 /  272 |  139 /  274 |   32 /   60* |  128 /  252* |  138 /  272 |  138 /  244 |   32 /   18* |   32 /   60* |   32 /   18* |  139 /  274 |  139 /  274 |   78 /  152 |  115 /  226 |
| ball 5000        |  312 /  620 |  326 /  648 |  184 /  364 |  312 /  620 |  304 /  604 |   32 /   60* |  128 /  252* |  312 /  620 |  312 /  523 |   32 /   18* |   32 /   60* |   32 /   18* |  326 /  648 |  325 /  646 |   94 /  184 |  214 /  424 |
| box 1000         |    8 /    6 |  105 /  206 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |   28 /   22 |  105 /  206 |   53 /   67 |    8 /    6 |    8 /    6 |
| prism 64         |   64 /   34 |   64 /   34 |   64 /   34 |   64 /   34 |   64 /   34 |   32 /   30* |   64 /   34 |   64 /   34 |   64 /   34 |   32 /   18* |   32 /   31* |   32 /   18* |   64 /   34 |   64 /   34 |   32 /   18 |   64 /   34 |
| lattice 1000     |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |
| duplicates 1000  |  482 /  960 |  545 / 1041 |  220 /  436 |  482 /  960 |  480 /  956 |   32 /   60* |  128 /  252* |  482 /  960 |  482 /  745 |   32 /   18* |   32 /   60* |   32 /   18* |  545 / 1041 |  500 /  996 |   97 /  190 |  320 /  636 |
| flat 500         |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   15 /    2 |   19 /    2 |
| line 100         |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    6 /    2 |    2 /    0 |    2 /    0 |
| slab 5000        |   67 /  130 |  305 /  606 |   50 /   96 |   66 /  128 |   73 /  142 |   32 /   60* |   55 /  106 |   71 /  138 |   67 /   49 |   32 /   18* |   32 /   60* |   32 /   18* |  305 /  606 |  260 /  508 |   18 /   32 |   30 /   56 |

#### Counts, half-edge hull

vertices / faces of the hull (a star: the count budget ended the build); fewer is cheaper at equal error.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |    8 /   12 |
| sphere 64        |   64 /  124 |   64 /  124 |   59 /  114 |   64 /  124 |   64 /  124 |   32 /   60* |   64 /  124 |   64 /  124 |   64 /  124 |   32 /   18* |   32 /   60* |   32 /   18* |   64 /  124 |   64 /  124 |   51 /   98 |   63 /  122 |
| sphere 500       |  486 /  968 |  500 /  996 |  221 /  438 |  486 /  968 |  484 /  964 |   32 /   60* |  128 /  252* |  486 /  968 |  486 /  968 |   32 /   18* |   32 /   60* |   32 /   18* |  500 /  996 |  500 /  996 |   98 /  192 |  302 /  600 |
| sphere 5000      | 2210 / 4416 | 5000 / 9996 |  258 /  512 | 2210 / 4416 | 2207 / 4410 |   32 /   60* |  128 /  252* | 2210 / 4416 | 2210 / 4416 |   32 /   18* |   32 /   60* |   32 /   18* | 5000 / 9996 | 4966 / 9928 |   98 /  192 |  386 /  768 |
| ellipsoid 500    |  463 /  922 |  500 /  996 |  156 /  308 |  463 /  922 |  460 /  916 |   32 /   60* |  128 /  252* |  463 /  922 |  463 /  922 |   32 /   18* |   32 /   60* |   32 /   18* |  500 /  996 |  500 /  996 |   87 /  170 |  204 /  404 |
| ellipsoid 5000   | 1567 / 3130 | 5000 / 9996 |  170 /  336 | 1567 / 3130 | 1556 / 3108 |   32 /   60* |  128 /  252* | 1567 / 3130 | 1567 / 3130 |   32 /   18* |   32 /   60* |   32 /   18* | 5000 / 9996 | 4828 / 9649 |   98 /  192 |  364 /  724 |
| ball 1000        |  138 /  272 |  139 /  274 |  114 /  224 |  138 /  272 |  139 /  274 |   32 /   60* |  128 /  252* |  138 /  272 |  138 /  272 |   32 /   18* |   32 /   60* |   32 /   18* |  139 /  274 |  139 /  274 |   78 /  152 |  115 /  226 |
| ball 5000        |  312 /  620 |  326 /  648 |  184 /  364 |  312 /  620 |  304 /  604 |   32 /   60* |  128 /  252* |  312 /  620 |  312 /  620 |   32 /   18* |   32 /   60* |   32 /   18* |  326 /  648 |  325 /  646 |   94 /  184 |  214 /  424 |
| box 1000         |    8 /    6 |  105 /  206 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |   28 /   22 |  105 /  206 |   53 /   67 |    8 /    6 |    8 /    6 |
| prism 64         |   64 /   34 |   64 /   34 |   64 /   34 |   64 /   34 |   64 /   34 |   32 /   30* |   64 /   34 |   64 /   34 |   64 /   34 |   32 /   18* |   32 /   31* |   32 /   18* |   64 /   34 |   64 /   34 |   32 /   18 |   64 /   34 |
| lattice 1000     |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |    8 /    6 |
| duplicates 1000  |  482 /  960 |  545 / 1041 |  220 /  436 |  482 /  960 |  480 /  956 |   32 /   60* |  128 /  252* |  482 /  960 |  482 /  960 |   32 /   18* |   32 /   60* |   32 /   18* |  545 / 1041 |  500 /  996 |   97 /  190 |  320 /  636 |
| flat 500         |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   19 /    2 |   15 /    2 |   19 /    2 |
| line 100         |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    2 /    0 |    6 /    2 |    2 /    0 |    2 /    0 |
| slab 5000        |   67 /  130 |  305 /  606 |   50 /   96 |   66 /  128 |   73 /  142 |   32 /   60* |   55 /  106 |   71 /  138 |   67 /  130 |   32 /   18* |   32 /   60* |   32 /   18* |  305 /  606 |  260 /  508 |   18 /   32 |   30 /   56 |

#### Error, full hull

the largest distance of an input point outside the hull, over half the points' bounding box diagonal; lower is closer to the input, 0 exact.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |   8.7e-17 |   8.7e-17 |   8.7e-17 |   8.7e-17 |   8.7e-17 |         0 |         0 |   8.7e-17 |   8.7e-17 |   5.7e-17 |   1.7e-16 |   3.2e-16 |     3e-16 |   7.4e-05 |   8.7e-17 |   8.7e-17 |
| sphere 64        |   3.4e-17 |   3.4e-17 |   3.4e-17 |   3.4e-17 |   3.4e-17 |     0.056 |   6.8e-17 |   3.4e-17 |   3.4e-17 |   1.4e-16 |     0.022 |   1.4e-16 |     7e-16 |   7.6e-05 |     0.024 |     0.004 |
| sphere 500       |   2.4e-17 |   2.4e-17 |   2.4e-17 |   2.4e-17 |   2.4e-17 |     0.071 |     0.018 |   2.4e-17 |   2.4e-17 |         0 |     0.014 |   9.6e-17 |   6.4e-15 |   8.3e-05 |     0.034 |     0.016 |
| sphere 5000      |   6.2e-17 |   6.2e-17 |   6.2e-17 |   6.2e-17 |   2.2e-17 |     0.072 |     0.019 |   6.2e-17 |   6.2e-17 |   6.8e-17 |    0.0083 |   1.5e-16 |   2.3e-15 |   8.7e-05 |     0.031 |     0.011 |
| ellipsoid 500    |   2.3e-17 |   2.3e-17 |   2.3e-17 |   2.3e-17 |     2e-17 |     0.049 |     0.011 |   2.3e-17 |   2.3e-17 |   4.9e-17 |    0.0063 |   1.3e-16 |   1.7e-15 |   0.00012 |     0.052 |     0.024 |
| ellipsoid 5000   |   2.6e-17 |   2.6e-17 |   2.6e-17 |   2.6e-17 |   1.4e-17 |     0.053 |     0.012 |   2.6e-17 |   2.6e-17 |   1.6e-16 |      0.01 |   4.8e-17 |   1.6e-15 |   0.00013 |     0.045 |     0.022 |
| ball 1000        |     5e-17 |     5e-17 |     5e-17 |   6.6e-17 |     5e-17 |     0.068 |    0.0027 |     5e-17 |     5e-17 |   1.5e-16 |     0.015 |   1.3e-16 |   3.1e-16 |   7.3e-05 |      0.04 |     0.018 |
| ball 5000        |   3.2e-17 |   3.2e-17 |   3.2e-17 |   3.2e-17 |   4.9e-17 |     0.075 |     0.015 |   3.2e-17 |   3.2e-17 |   1.3e-16 |     0.012 |   1.3e-16 |   9.7e-16 |   7.4e-05 |      0.04 |     0.012 |
| box 1000         |   4.8e-17 |   4.8e-17 |   4.8e-17 |   4.8e-17 |   1.2e-20 |   5.9e-05 |   1.8e-20 |   4.8e-17 |   4.8e-17 |         0 |         0 |   1.9e-16 |   4.1e-16 |   0.00013 |   8.2e-05 |   8.2e-05 |
| prism 64         |         0 |         0 |         0 |         0 |         0 |     0.025 |         0 |         0 |         0 |   3.1e-16 |     0.021 |   1.5e-16 |   1.9e-17 |   1.2e-05 |     0.013 |         0 |
| lattice 1000     |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |
| duplicates 1000  |   7.1e-09 |   7.1e-09 |   7.1e-09 |   7.1e-09 |   8.7e-10 |     0.071 |     0.018 |   7.1e-09 |   7.1e-09 |   1.1e-16 |     0.011 |   1.3e-16 |   7.1e-09 |   7.6e-05 |     0.036 |     0.013 |
| flat 500         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   7.6e-05 |     0.022 |         0 |
| line 100         |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   1.8e-16 |   2.2e-16 |   2.2e-16 |
| slab 5000        |   4.7e-19 |   4.7e-19 |   4.7e-19 |   4.7e-19 |   3.1e-19 |     0.037 |    0.0019 |   4.7e-19 |   4.7e-19 |   1.6e-18 |     0.003 |   1.8e-17 |     4e-17 |   9.1e-05 |     0.048 |     0.015 |

#### Error, lean hull

the largest distance of an input point outside the hull, over half the points' bounding box diagonal; lower is closer to the input, 0 exact.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |   8.7e-17 |   8.7e-17 |   8.7e-17 |   8.7e-17 |   8.7e-17 |         0 |         0 |   8.7e-17 |   8.7e-17 |   5.7e-17 |   1.7e-16 |   3.2e-16 |     3e-16 |   7.4e-05 |   8.7e-17 |   8.7e-17 |
| sphere 64        |   3.4e-17 |   3.4e-17 |    0.0096 |   3.4e-17 |   3.4e-17 |     0.056 |   6.8e-17 |   3.4e-17 |   3.4e-17 |   1.4e-16 |     0.022 |   1.4e-16 |     7e-16 |   7.6e-05 |     0.024 |     0.004 |
| sphere 500       |   0.00099 |   2.4e-17 |    0.0099 |   0.00099 |   0.00098 |      0.07 |     0.017 |   0.00099 |   0.00099 |         0 |     0.014 |   9.6e-17 |   6.4e-15 |   8.3e-05 |     0.034 |     0.016 |
| sphere 5000      |     0.001 |   6.2e-17 |    0.0099 |     0.001 |     0.001 |     0.073 |     0.019 |     0.001 |     0.001 |   6.8e-17 |    0.0083 |   1.5e-16 |   2.3e-15 |   8.7e-05 |     0.031 |     0.011 |
| ellipsoid 500    |   0.00096 |   2.3e-17 |      0.01 |   0.00096 |   0.00093 |     0.049 |     0.011 |   0.00096 |   0.00096 |   4.9e-17 |    0.0063 |   1.3e-16 |   1.7e-15 |   0.00012 |     0.052 |     0.024 |
| ellipsoid 5000   |     0.001 |   2.6e-17 |      0.01 |     0.001 |     0.001 |      0.05 |     0.012 |     0.001 |     0.001 |   1.6e-16 |      0.01 |   4.8e-17 |   1.6e-15 |   0.00013 |     0.045 |     0.022 |
| ball 1000        |    0.0004 |     5e-17 |    0.0099 |    0.0004 |     5e-17 |     0.068 |    0.0027 |    0.0004 |    0.0004 |   1.5e-16 |     0.015 |   1.3e-16 |   3.1e-16 |   7.3e-05 |      0.04 |     0.018 |
| ball 5000        |    0.0009 |   3.2e-17 |      0.01 |    0.0009 |   0.00099 |     0.075 |     0.015 |    0.0009 |    0.0009 |   1.3e-16 |     0.012 |   1.3e-16 |   9.7e-16 |   7.4e-05 |      0.04 |     0.012 |
| box 1000         |   8.7e-05 |   4.8e-17 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |         0 |         0 |   1.9e-16 |   4.1e-16 |   0.00013 |   8.7e-05 |   8.7e-05 |
| prism 64         |   1.9e-17 |         0 |         0 |   1.9e-17 |   1.9e-17 |     0.025 |         0 |   1.9e-17 |   1.9e-17 |   3.1e-16 |     0.021 |   1.5e-16 |   1.9e-17 |   1.2e-05 |     0.013 |   1.9e-17 |
| lattice 1000     |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |
| duplicates 1000  |   0.00099 |   7.1e-09 |      0.01 |   0.00099 |   0.00099 |     0.068 |     0.018 |   0.00099 |   0.00099 |   1.1e-16 |     0.011 |   1.3e-16 |   7.1e-09 |   7.6e-05 |     0.036 |     0.013 |
| flat 500         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   7.6e-05 |     0.022 |         0 |
| line 100         |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   1.8e-16 |   2.2e-16 |   2.2e-16 |
| slab 5000        |   0.00037 |   4.7e-19 |    0.0085 |   0.00037 |   0.00055 |      0.03 |   0.00054 |   0.00049 |   0.00037 |   1.6e-18 |     0.003 |   1.8e-17 |     4e-17 |   9.1e-05 |     0.048 |     0.015 |

#### Error, polygons hull

the largest distance of an input point outside the hull, over half the points' bounding box diagonal; lower is closer to the input, 0 exact.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |   8.7e-17 |   8.7e-17 |   8.7e-17 |   8.7e-17 |   8.7e-17 |         0 |         0 |   8.7e-17 |   8.7e-17 |   5.7e-17 |   1.7e-16 |   3.2e-16 |     3e-16 |   7.4e-05 |   8.7e-17 |   8.7e-17 |
| sphere 64        |   3.4e-17 |   3.4e-17 |    0.0096 |   3.4e-17 |   3.4e-17 |     0.056 |   6.8e-17 |   3.4e-17 |   3.4e-17 |   1.4e-16 |     0.022 |   1.4e-16 |     7e-16 |   7.6e-05 |     0.024 |     0.004 |
| sphere 500       |   0.00099 |   2.4e-17 |    0.0099 |   0.00099 |   0.00098 |      0.07 |     0.017 |   0.00099 |   0.00099 |         0 |     0.014 |   9.6e-17 |   6.4e-15 |   8.3e-05 |     0.034 |     0.016 |
| sphere 5000      |     0.001 |   6.2e-17 |    0.0099 |     0.001 |     0.001 |     0.073 |     0.019 |     0.001 |     0.001 |   6.8e-17 |    0.0083 |   1.5e-16 |   2.3e-15 |   8.7e-05 |     0.031 |     0.011 |
| ellipsoid 500    |   0.00096 |   2.3e-17 |      0.01 |   0.00096 |   0.00093 |     0.049 |     0.011 |   0.00096 |   0.00096 |   4.9e-17 |    0.0063 |   1.3e-16 |   1.7e-15 |   0.00012 |     0.052 |     0.024 |
| ellipsoid 5000   |     0.001 |   2.6e-17 |      0.01 |     0.001 |     0.001 |      0.05 |     0.012 |     0.001 |     0.001 |   1.6e-16 |      0.01 |   4.8e-17 |   1.6e-15 |   0.00013 |     0.045 |     0.022 |
| ball 1000        |    0.0004 |     5e-17 |    0.0099 |    0.0004 |     5e-17 |     0.068 |    0.0027 |    0.0004 |    0.0004 |   1.5e-16 |     0.015 |   1.3e-16 |   3.1e-16 |   7.3e-05 |      0.04 |     0.018 |
| ball 5000        |    0.0009 |   3.2e-17 |      0.01 |    0.0009 |   0.00099 |     0.075 |     0.015 |    0.0009 |    0.0009 |   1.3e-16 |     0.012 |   1.3e-16 |   9.7e-16 |   7.4e-05 |      0.04 |     0.012 |
| box 1000         |   8.7e-05 |   4.8e-17 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |         0 |         0 |   1.9e-16 |   4.1e-16 |   0.00013 |   8.7e-05 |   8.7e-05 |
| prism 64         |   1.9e-17 |         0 |         0 |   1.9e-17 |   1.9e-17 |     0.025 |         0 |   1.9e-17 |   1.9e-17 |   3.1e-16 |     0.021 |   1.5e-16 |   1.9e-17 |   1.2e-05 |     0.013 |   1.9e-17 |
| lattice 1000     |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |
| duplicates 1000  |   0.00099 |   7.1e-09 |      0.01 |   0.00099 |   0.00099 |     0.068 |     0.018 |   0.00099 |   0.00099 |   1.1e-16 |     0.011 |   1.3e-16 |   7.1e-09 |   7.6e-05 |     0.036 |     0.013 |
| flat 500         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   7.6e-05 |     0.022 |         0 |
| line 100         |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   1.8e-16 |   2.2e-16 |   2.2e-16 |
| slab 5000        |   0.00037 |   4.7e-19 |    0.0085 |   0.00037 |   0.00055 |      0.03 |   0.00054 |   0.00049 |   0.00037 |   1.6e-18 |     0.003 |   1.8e-17 |     4e-17 |   9.1e-05 |     0.048 |     0.015 |

#### Error, bundled hull

the largest distance of an input point outside the hull, over half the points' bounding box diagonal; lower is closer to the input, 0 exact.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |   8.7e-17 |   8.7e-17 |   8.7e-17 |   8.7e-17 |   8.7e-17 |         0 |         0 |   8.7e-17 |   8.7e-17 |   5.7e-17 |   1.7e-16 |   3.2e-16 |     3e-16 |   7.4e-05 |   8.7e-17 |   8.7e-17 |
| sphere 64        |   3.4e-17 |   3.4e-17 |    0.0096 |   3.4e-17 |   3.4e-17 |     0.056 |   6.8e-17 |   3.4e-17 |   3.4e-17 |   1.4e-16 |     0.022 |   1.4e-16 |     7e-16 |   7.6e-05 |     0.024 |     0.004 |
| sphere 500       |   0.00099 |   2.4e-17 |    0.0099 |   0.00099 |   0.00098 |      0.07 |     0.017 |   0.00099 |   0.00099 |         0 |     0.014 |   9.6e-17 |   6.4e-15 |   8.3e-05 |     0.034 |     0.016 |
| sphere 5000      |     0.001 |   6.2e-17 |    0.0099 |     0.001 |     0.001 |     0.073 |     0.019 |     0.001 |     0.001 |   6.8e-17 |    0.0083 |   1.5e-16 |   2.3e-15 |   8.7e-05 |     0.031 |     0.011 |
| ellipsoid 500    |   0.00096 |   2.3e-17 |      0.01 |   0.00096 |   0.00093 |     0.049 |     0.011 |   0.00096 |   0.00096 |   4.9e-17 |    0.0063 |   1.3e-16 |   1.7e-15 |   0.00012 |     0.052 |     0.024 |
| ellipsoid 5000   |     0.001 |   2.6e-17 |      0.01 |     0.001 |     0.001 |      0.05 |     0.012 |     0.001 |     0.001 |   1.6e-16 |      0.01 |   4.8e-17 |   1.6e-15 |   0.00013 |     0.045 |     0.022 |
| ball 1000        |    0.0004 |     5e-17 |    0.0099 |    0.0004 |     5e-17 |     0.068 |    0.0027 |    0.0004 |    0.0004 |   1.5e-16 |     0.015 |   1.3e-16 |   3.1e-16 |   7.3e-05 |      0.04 |     0.018 |
| ball 5000        |    0.0009 |   3.2e-17 |      0.01 |    0.0009 |   0.00099 |     0.075 |     0.015 |    0.0009 |    0.0009 |   1.3e-16 |     0.012 |   1.3e-16 |   9.7e-16 |   7.4e-05 |      0.04 |     0.012 |
| box 1000         |   8.7e-05 |   4.8e-17 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |         0 |         0 |   1.9e-16 |   4.1e-16 |   0.00013 |   8.7e-05 |   8.7e-05 |
| prism 64         |   1.9e-17 |         0 |         0 |   1.9e-17 |   1.9e-17 |     0.025 |         0 |   1.9e-17 |   1.9e-17 |   3.1e-16 |     0.021 |   1.5e-16 |   1.9e-17 |   1.2e-05 |     0.013 |   1.9e-17 |
| lattice 1000     |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |
| duplicates 1000  |   0.00099 |   7.1e-09 |      0.01 |   0.00099 |   0.00099 |     0.068 |     0.018 |   0.00099 |   0.00099 |   1.1e-16 |     0.011 |   1.3e-16 |   7.1e-09 |   7.6e-05 |     0.036 |     0.013 |
| flat 500         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   7.6e-05 |     0.022 |         0 |
| line 100         |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   1.8e-16 |   2.2e-16 |   2.2e-16 |
| slab 5000        |   0.00037 |   4.7e-19 |    0.0085 |   0.00037 |   0.00055 |      0.03 |   0.00054 |   0.00049 |   0.00037 |   1.6e-18 |     0.003 |   1.8e-17 |     4e-17 |   9.1e-05 |     0.048 |     0.015 |

#### Error, half-edge hull

the largest distance of an input point outside the hull, over half the points' bounding box diagonal; lower is closer to the input, 0 exact.

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |   8.7e-17 |   8.7e-17 |   8.7e-17 |   8.7e-17 |   8.7e-17 |         0 |         0 |   8.7e-17 |   8.7e-17 |   5.7e-17 |   1.7e-16 |   3.2e-16 |     3e-16 |   7.4e-05 |   8.7e-17 |   8.7e-17 |
| sphere 64        |   3.4e-17 |   3.4e-17 |    0.0096 |   3.4e-17 |   3.4e-17 |     0.056 |   6.8e-17 |   3.4e-17 |   3.4e-17 |   1.4e-16 |     0.022 |   1.4e-16 |     7e-16 |   7.6e-05 |     0.024 |     0.004 |
| sphere 500       |   0.00099 |   2.4e-17 |    0.0099 |   0.00099 |   0.00098 |      0.07 |     0.017 |   0.00099 |   0.00099 |         0 |     0.014 |   9.6e-17 |   6.4e-15 |   8.3e-05 |     0.034 |     0.016 |
| sphere 5000      |     0.001 |   6.2e-17 |    0.0099 |     0.001 |     0.001 |     0.073 |     0.019 |     0.001 |     0.001 |   6.8e-17 |    0.0083 |   1.5e-16 |   2.3e-15 |   8.7e-05 |     0.031 |     0.011 |
| ellipsoid 500    |   0.00096 |   2.3e-17 |      0.01 |   0.00096 |   0.00093 |     0.049 |     0.011 |   0.00096 |   0.00096 |   4.9e-17 |    0.0063 |   1.3e-16 |   1.7e-15 |   0.00012 |     0.052 |     0.024 |
| ellipsoid 5000   |     0.001 |   2.6e-17 |      0.01 |     0.001 |     0.001 |      0.05 |     0.012 |     0.001 |     0.001 |   1.6e-16 |      0.01 |   4.8e-17 |   1.6e-15 |   0.00013 |     0.045 |     0.022 |
| ball 1000        |    0.0004 |     5e-17 |    0.0099 |    0.0004 |     5e-17 |     0.068 |    0.0027 |    0.0004 |    0.0004 |   1.5e-16 |     0.015 |   1.3e-16 |   3.1e-16 |   7.3e-05 |      0.04 |     0.018 |
| ball 5000        |    0.0009 |   3.2e-17 |      0.01 |    0.0009 |   0.00099 |     0.075 |     0.015 |    0.0009 |    0.0009 |   1.3e-16 |     0.012 |   1.3e-16 |   9.7e-16 |   7.4e-05 |      0.04 |     0.012 |
| box 1000         |   8.7e-05 |   4.8e-17 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |   8.7e-05 |         0 |         0 |   1.9e-16 |   4.1e-16 |   0.00013 |   8.7e-05 |   8.7e-05 |
| prism 64         |   1.9e-17 |         0 |         0 |   1.9e-17 |   1.9e-17 |     0.025 |         0 |   1.9e-17 |   1.9e-17 |   3.1e-16 |     0.021 |   1.5e-16 |   1.9e-17 |   1.2e-05 |     0.013 |   1.9e-17 |
| lattice 1000     |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |
| duplicates 1000  |   0.00099 |   7.1e-09 |      0.01 |   0.00099 |   0.00099 |     0.068 |     0.018 |   0.00099 |   0.00099 |   1.1e-16 |     0.011 |   1.3e-16 |   7.1e-09 |   7.6e-05 |     0.036 |     0.013 |
| flat 500         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   7.6e-05 |     0.022 |         0 |
| line 100         |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   2.2e-16 |   1.8e-16 |   2.2e-16 |   2.2e-16 |
| slab 5000        |   0.00037 |   4.7e-19 |    0.0085 |   0.00037 |   0.00055 |      0.03 |   0.00054 |   0.00049 |   0.00037 |   1.6e-18 |     0.003 |   1.8e-17 |     4e-17 |   9.1e-05 |     0.048 |     0.015 |

#### Overshoot, full hull

the largest distance of the hull outside the input, over half the points' bounding box diagonal; lower is closer to the input, 0 for hulls whose vertices are input points (all but the covering budgets).

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   5.4e-16 |     2e-16 |   1.3e-16 |         0 |    0.0001 |         0 |         0 |
| sphere 64        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.26 |      0.05 |      0.17 |         0 |   6.6e-05 |         0 |         0 |
| sphere 500       |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |      0.08 |      0.15 |         0 |   7.8e-05 |         0 |         0 |
| sphere 5000      |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |     0.078 |      0.14 |         0 |   8.9e-05 |         0 |         0 |
| ellipsoid 500    |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |     0.066 |      0.14 |         0 |   0.00013 |         0 |         0 |
| ellipsoid 5000   |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.36 |     0.069 |      0.13 |         0 |   0.00014 |         0 |         0 |
| ball 1000        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.27 |      0.08 |      0.15 |         0 |   7.4e-05 |         0 |         0 |
| ball 5000        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.31 |     0.082 |      0.15 |         0 |   6.6e-05 |         0 |         0 |
| box 1000         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   0.00015 |   0.00015 |   0.00097 |         0 |   0.00012 |         0 |         0 |
| prism 64         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |     0.061 |     0.026 |     0.021 |         0 |   3.7e-05 |         0 |         0 |
| lattice 1000     |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |
| duplicates 1000  |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |     0.076 |      0.14 |         0 |   8.1e-05 |         0 |         0 |
| flat 500         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   8.3e-05 |         0 |         0 |
| line 100         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   9.2e-05 |         0 |         0 |
| slab 5000        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.94 |      0.21 |      0.06 |         0 |   9.3e-05 |         0 |         0 |

#### Overshoot, lean hull

the largest distance of the hull outside the input, over half the points' bounding box diagonal; lower is closer to the input, 0 for hulls whose vertices are input points (all but the covering budgets).

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   5.4e-16 |     2e-16 |   1.3e-16 |         0 |    0.0001 |         0 |         0 |
| sphere 64        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.26 |      0.05 |      0.17 |         0 |   6.6e-05 |         0 |         0 |
| sphere 500       |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |      0.08 |      0.15 |         0 |   7.8e-05 |         0 |         0 |
| sphere 5000      |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |     0.078 |      0.14 |         0 |   8.9e-05 |         0 |         0 |
| ellipsoid 500    |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |     0.066 |      0.14 |         0 |   0.00013 |         0 |         0 |
| ellipsoid 5000   |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.36 |     0.069 |      0.13 |         0 |   0.00014 |         0 |         0 |
| ball 1000        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.27 |      0.08 |      0.15 |         0 |   7.4e-05 |         0 |         0 |
| ball 5000        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.31 |     0.082 |      0.15 |         0 |   6.6e-05 |         0 |         0 |
| box 1000         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   0.00015 |   0.00015 |   0.00097 |         0 |   0.00012 |         0 |         0 |
| prism 64         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |     0.061 |     0.026 |     0.021 |         0 |   3.7e-05 |         0 |         0 |
| lattice 1000     |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |
| duplicates 1000  |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |     0.076 |      0.14 |         0 |   8.1e-05 |         0 |         0 |
| flat 500         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   8.3e-05 |         0 |         0 |
| line 100         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   9.2e-05 |         0 |         0 |
| slab 5000        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.94 |      0.21 |      0.06 |         0 |   9.3e-05 |         0 |         0 |

#### Overshoot, polygons hull

the largest distance of the hull outside the input, over half the points' bounding box diagonal; lower is closer to the input, 0 for hulls whose vertices are input points (all but the covering budgets).

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   5.4e-16 |     2e-16 |   1.3e-16 |         0 |    0.0001 |         0 |         0 |
| sphere 64        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.26 |      0.05 |      0.17 |         0 |   6.6e-05 |         0 |         0 |
| sphere 500       |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |      0.08 |      0.15 |         0 |   7.8e-05 |         0 |         0 |
| sphere 5000      |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |     0.078 |      0.14 |         0 |   8.9e-05 |         0 |         0 |
| ellipsoid 500    |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |     0.066 |      0.14 |         0 |   0.00013 |         0 |         0 |
| ellipsoid 5000   |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.36 |     0.069 |      0.13 |         0 |   0.00014 |         0 |         0 |
| ball 1000        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.27 |      0.08 |      0.15 |         0 |   7.4e-05 |         0 |         0 |
| ball 5000        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.31 |     0.082 |      0.15 |         0 |   6.6e-05 |         0 |         0 |
| box 1000         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   0.00015 |   0.00015 |   0.00097 |         0 |   0.00012 |         0 |         0 |
| prism 64         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |     0.061 |     0.026 |     0.021 |         0 |   3.7e-05 |         0 |         0 |
| lattice 1000     |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |
| duplicates 1000  |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |     0.076 |      0.14 |         0 |   8.1e-05 |         0 |         0 |
| flat 500         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   8.3e-05 |         0 |         0 |
| line 100         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   9.2e-05 |         0 |         0 |
| slab 5000        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.94 |      0.21 |      0.06 |         0 |   9.3e-05 |         0 |         0 |

#### Overshoot, bundled hull

the largest distance of the hull outside the input, over half the points' bounding box diagonal; lower is closer to the input, 0 for hulls whose vertices are input points (all but the covering budgets).

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   5.4e-16 |     2e-16 |   1.3e-16 |         0 |    0.0001 |         0 |         0 |
| sphere 64        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.26 |      0.05 |      0.17 |         0 |   6.6e-05 |         0 |         0 |
| sphere 500       |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |      0.08 |      0.15 |         0 |   7.8e-05 |         0 |         0 |
| sphere 5000      |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |     0.078 |      0.14 |         0 |   8.9e-05 |         0 |         0 |
| ellipsoid 500    |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |     0.066 |      0.14 |         0 |   0.00013 |         0 |         0 |
| ellipsoid 5000   |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.36 |     0.069 |      0.13 |         0 |   0.00014 |         0 |         0 |
| ball 1000        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.27 |      0.08 |      0.15 |         0 |   7.4e-05 |         0 |         0 |
| ball 5000        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.31 |     0.082 |      0.15 |         0 |   6.6e-05 |         0 |         0 |
| box 1000         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   0.00015 |   0.00015 |   0.00097 |         0 |   0.00012 |         0 |         0 |
| prism 64         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |     0.061 |     0.026 |     0.021 |         0 |   3.7e-05 |         0 |         0 |
| lattice 1000     |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |
| duplicates 1000  |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |     0.076 |      0.14 |         0 |   8.1e-05 |         0 |         0 |
| flat 500         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   8.3e-05 |         0 |         0 |
| line 100         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   9.2e-05 |         0 |         0 |
| slab 5000        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.94 |      0.21 |      0.06 |         0 |   9.3e-05 |         0 |         0 |

#### Overshoot, half-edge hull

the largest distance of the hull outside the input, over half the points' bounding box diagonal; lower is closer to the input, 0 for hulls whose vertices are input points (all but the covering budgets).

| points           |   default |     tol 0 |  tol 1e-2 | no filter |  no broad |       v32 |      v128 |  coplanar |   merge 3 |  shift 32 |   move 32 |   crop 32 | gift wrap |      grid | sample 98 | sample 386 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| sphere 8         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   5.4e-16 |     2e-16 |   1.3e-16 |         0 |    0.0001 |         0 |         0 |
| sphere 64        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.26 |      0.05 |      0.17 |         0 |   6.6e-05 |         0 |         0 |
| sphere 500       |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |      0.08 |      0.15 |         0 |   7.8e-05 |         0 |         0 |
| sphere 5000      |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |     0.078 |      0.14 |         0 |   8.9e-05 |         0 |         0 |
| ellipsoid 500    |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |     0.066 |      0.14 |         0 |   0.00013 |         0 |         0 |
| ellipsoid 5000   |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.36 |     0.069 |      0.13 |         0 |   0.00014 |         0 |         0 |
| ball 1000        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.27 |      0.08 |      0.15 |         0 |   7.4e-05 |         0 |         0 |
| ball 5000        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.31 |     0.082 |      0.15 |         0 |   6.6e-05 |         0 |         0 |
| box 1000         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   0.00015 |   0.00015 |   0.00097 |         0 |   0.00012 |         0 |         0 |
| prism 64         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |     0.061 |     0.026 |     0.021 |         0 |   3.7e-05 |         0 |         0 |
| lattice 1000     |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |
| duplicates 1000  |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.29 |     0.076 |      0.14 |         0 |   8.1e-05 |         0 |         0 |
| flat 500         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   8.3e-05 |         0 |         0 |
| line 100         |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |   9.2e-05 |         0 |         0 |
| slab 5000        |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |         0 |      0.94 |      0.21 |      0.06 |         0 |   9.3e-05 |         0 |         0 |

#### Support, lean and half-edge hulls

ns per call over 4096 random directions: the scan / the lean hull's climb from the start table / the half-edge hull's climb from the same table, lower is better; then the share of the two climbs that agree with the scan (1 is right). Solids only.

| points           | default vertices | default scan / climb / half-edge ns | agree | v32 vertices | v32 scan / climb / half-edge ns | agree | v128 vertices | v128 scan / climb / half-edge ns | agree |
|---|---|---|---|---|---|---|---|---|---|
| sphere 8         | 8 | 2.6 / 7.0 / 8.1 | 1.0000, 1.0000 | 8 | 2.6 / 6.9 / 8.1 | 1.0000, 1.0000 | 8 | 2.6 / 6.9 / 8.1 | 1.0000, 1.0000 |
| sphere 64        | 64 | 8.4 / 11.3 / 14.5 | 1.0000, 1.0000 | 32 | 5.2 / 9.8 / 11.7 | 1.0000, 1.0000 | 64 | 8.4 / 11.3 / 14.3 | 1.0000, 1.0000 |
| sphere 500       | 486 | 53.2 / 19.8 / 37.1 | 1.0000, 1.0000 | 32 | 5.3 / 9.4 / 11.4 | 1.0000, 1.0000 | 128 | 15.3 / 12.6 / 15.6 | 1.0000, 1.0000 |
| sphere 5000      | 2210 | 255.6 / 69.7 / 94.5 | 1.0000, 1.0000 | 32 | 8.6 / 13.5 / 18.0 | 1.0000, 1.0000 | 128 | 22.0 / 19.0 / 26.3 | 1.0000, 1.0000 |
| ellipsoid 500    | 463 | 53.1 / 21.9 / 42.0 | 1.0000, 1.0000 | 32 | 5.4 / 10.3 / 12.7 | 1.0000, 1.0000 | 128 | 15.9 / 14.2 / 20.9 | 1.0000, 1.0000 |
| ellipsoid 5000   | 1567 | 174.0 / 57.5 / 78.8 | 1.0000, 1.0000 | 32 | 5.4 / 9.8 / 11.8 | 1.0000, 1.0000 | 128 | 15.7 / 14.2 / 18.3 | 1.0000, 1.0000 |
| ball 1000        | 138 | 16.6 / 13.8 / 18.0 | 1.0000, 1.0000 | 32 | 5.4 / 10.5 / 12.8 | 1.0000, 1.0000 | 128 | 15.6 / 13.4 / 17.4 | 1.0000, 1.0000 |
| ball 5000        | 312 | 35.2 / 17.5 / 27.8 | 1.0000, 1.0000 | 32 | 7.9 / 12.9 / 15.6 | 1.0000, 1.0000 | 128 | 21.2 / 17.2 / 21.3 | 1.0000, 1.0000 |
| box 1000         | 8 | 4.3 / 10.2 / 12.2 | 1.0000, 1.0000 | 8 | 4.2 / 9.4 / 11.3 | 1.0000, 1.0000 | 8 | 4.3 / 9.2 / 10.9 | 1.0000, 1.0000 |
| prism 64         | 64 | 12.0 / 18.9 / 25.5 | 1.0000, 1.0000 | 32 | 8.3 / 14.5 / 17.4 | 1.0000, 1.0000 | 64 | 12.6 / 18.9 / 25.4 | 1.0000, 1.0000 |
| lattice 1000     | 8 | 4.3 / 9.9 / 12.1 | 1.0000, 1.0000 | 8 | 4.3 / 9.4 / 10.5 | 1.0000, 1.0000 | 8 | 4.2 / 9.1 / 10.9 | 1.0000, 1.0000 |
| duplicates 1000  | 482 | 64.0 / 26.0 / 42.7 | 1.0000, 1.0000 | 32 | 8.2 / 12.0 / 14.7 | 1.0000, 1.0000 | 128 | 20.9 / 16.7 / 20.8 | 1.0000, 1.0000 |
| slab 5000        | 67 | 11.8 / 18.2 / 23.3 | 1.0000, 1.0000 | 32 | 8.0 / 14.3 / 17.8 | 1.0000, 1.0000 | 55 | 11.0 / 16.9 / 21.0 | 1.0000, 1.0000 |

#### Manifold, hull of sphere 500, resting

ns per manifold() / mean points for each layout, the hull 1 mm into the other shape (turned 11 degrees) from above; sliding is 4 mm a frame over 64 frames; lower ns is better. The other hull is sphere 8's (lean).

| other | lean | polygons | bundled | half-edge |
|---|---|---|---|---|
| sphere      |    862 / 1.00 |    854 / 1.00 |    435 / 1.00 |    435 / 1.00 |
| capsule     |   1016 / 1.00 |   1001 / 1.00 |    556 / 1.00 |    561 / 1.00 |
| box         |   1819 / 3.00 |   1443 / 3.00 |   1075 / 3.00 |   1304 / 3.00 |
| rounded box |   2047 / 3.00 |   1953 / 3.00 |   1605 / 3.00 |   1314 / 3.00 |
| cylinder    |   1776 / 3.00 |   1736 / 3.00 |   1377 / 3.00 |   1361 / 3.00 |
| frustum     |   6195 / 3.00 |   6309 / 3.00 |   5939 / 3.00 |   5955 / 3.00 |
| ellipsoid   |   8185 / 1.00 |   8192 / 1.00 |   7805 / 1.00 |   8163 / 1.00 |
| disc        |   1745 / 3.00 |   1787 / 3.00 |   1403 / 3.00 |   1403 / 3.00 |
| rectangle   |   1476 / 3.00 |   1491 / 3.00 |   1112 / 3.00 |   1116 / 3.00 |
| hull        |   1859 / 1.00 |   1833 / 1.00 |   1455 / 1.00 |   1456 / 1.00 |

#### Manifold, hull of sphere 500, tilted 5 degrees

ns per manifold() / mean points for each layout, the hull 1 mm into the other shape (turned 11 degrees) from above; sliding is 4 mm a frame over 64 frames; lower ns is better. The other hull is sphere 8's (lean).

| other | lean | polygons | bundled | half-edge |
|---|---|---|---|---|
| sphere      |    788 / 1.00 |    805 / 1.00 |    420 / 1.00 |    428 / 1.00 |
| capsule     |    930 / 1.00 |    950 / 1.00 |    570 / 1.00 |    569 / 1.00 |
| box         |   1636 / 3.00 |   1654 / 3.00 |   1266 / 3.00 |   1284 / 3.00 |
| rounded box |   1871 / 3.00 |   1870 / 3.00 |   1492 / 3.00 |   1497 / 3.00 |
| cylinder    |   1892 / 3.00 |   1911 / 3.00 |   1489 / 3.00 |   1497 / 3.00 |
| frustum     |   5756 / 4.00 |   5738 / 4.00 |   5361 / 4.00 |   5388 / 4.00 |
| ellipsoid   |   5055 / 2.00 |   5054 / 2.00 |   4694 / 2.00 |   4671 / 2.00 |
| disc        |   1796 / 3.00 |   1809 / 3.00 |   1444 / 3.00 |   1428 / 3.00 |
| rectangle   |   1566 / 3.00 |   1573 / 3.00 |   1192 / 3.00 |   1180 / 3.00 |
| hull        |   1970 / 1.00 |   1949 / 1.00 |   1563 / 1.00 |   1569 / 1.00 |

#### Manifold, hull of sphere 500, sliding

ns per manifold() / mean points for each layout, the hull 1 mm into the other shape (turned 11 degrees) from above; sliding is 4 mm a frame over 64 frames; lower ns is better. The other hull is sphere 8's (lean).

| other | lean | polygons | bundled | half-edge |
|---|---|---|---|---|
| sphere      |    736 / 1.00 |    757 / 1.00 |    374 / 1.00 |    381 / 1.00 |
| capsule     |    871 / 1.00 |    901 / 1.00 |    516 / 1.00 |    515 / 1.00 |
| box         |   1506 / 3.00 |   1518 / 3.00 |   1120 / 3.00 |   1126 / 3.00 |
| rounded box |   1703 / 3.00 |   1690 / 3.00 |   1301 / 3.00 |   1312 / 3.00 |
| cylinder    |   1775 / 3.34 |   1765 / 3.34 |   1387 / 3.34 |   1389 / 3.34 |
| frustum     |   5066 / 3.61 |   5055 / 3.61 |   4672 / 3.61 |   4691 / 3.61 |
| ellipsoid   |   8223 / 1.05 |   8170 / 1.05 |   7811 / 1.05 |   7879 / 1.05 |
| disc        |   1694 / 3.00 |   1736 / 3.00 |   1356 / 3.00 |   1355 / 3.00 |
| rectangle   |   1522 / 3.00 |   1513 / 3.00 |   1131 / 3.00 |   1138 / 3.00 |
| hull        |   2088 / 1.58 |   2094 / 1.58 |   1712 / 1.58 |   1702 / 1.58 |

#### Manifold, hull of box 1000, resting

ns per manifold() / mean points for each layout, the hull 1 mm into the other shape (turned 11 degrees) from above; sliding is 4 mm a frame over 64 frames; lower ns is better. The other hull is sphere 8's (lean).

| other | lean | polygons | bundled | half-edge |
|---|---|---|---|---|
| sphere      |    205 / 1.00 |    191 / 1.00 |    196 / 1.00 |    201 / 1.00 |
| capsule     |    266 / 1.00 |    252 / 1.00 |    254 / 1.00 |    257 / 1.00 |
| box         |    496 / 3.00 |    469 / 3.00 |    466 / 3.00 |    468 / 3.00 |
| rounded box |    555 / 3.00 |    519 / 3.00 |    522 / 3.00 |    529 / 3.00 |
| cylinder    |   1019 / 4.00 |    941 / 4.00 |    947 / 4.00 |    946 / 4.00 |
| frustum     |    908 / 3.00 |    867 / 3.00 |    870 / 3.00 |    868 / 3.00 |
| ellipsoid   |    745 / 1.00 |    707 / 1.00 |    712 / 1.00 |    723 / 1.00 |
| disc        |    936 / 4.00 |    871 / 4.00 |    875 / 4.00 |    885 / 4.00 |
| rectangle   |    423 / 3.00 |    397 / 3.00 |    398 / 3.00 |    403 / 3.00 |
| hull        |    505 / 1.00 |    479 / 1.00 |    482 / 1.00 |    484 / 1.00 |

#### Manifold, hull of box 1000, tilted 5 degrees

ns per manifold() / mean points for each layout, the hull 1 mm into the other shape (turned 11 degrees) from above; sliding is 4 mm a frame over 64 frames; lower ns is better. The other hull is sphere 8's (lean).

| other | lean | polygons | bundled | half-edge |
|---|---|---|---|---|
| sphere      |    255 / 1.00 |    241 / 1.00 |    241 / 1.00 |    245 / 1.00 |
| capsule     |    262 / 1.00 |    249 / 1.00 |    252 / 1.00 |    254 / 1.00 |
| box         |    457 / 3.00 |    429 / 3.00 |    431 / 3.00 |    436 / 3.00 |
| rounded box |    448 / 3.00 |    418 / 3.00 |    420 / 3.00 |    427 / 3.00 |
| cylinder    |   1331 / 4.00 |   1234 / 4.00 |   1270 / 4.00 |   1272 / 4.00 |
| frustum     |   1118 / 4.00 |   1052 / 4.00 |   1057 / 4.00 |   1060 / 4.00 |
| ellipsoid   |   1079 / 1.00 |   1376 / 1.00 |   1412 / 1.00 |   1447 / 1.00 |
| disc        |   1405 / 4.00 |   1318 / 4.00 |   1332 / 4.00 |   1354 / 4.00 |
| rectangle   |    552 / 3.00 |    512 / 3.00 |    518 / 3.00 |    518 / 3.00 |
| hull        |    566 / 1.00 |    534 / 1.00 |    543 / 1.00 |    542 / 1.00 |

#### Manifold, hull of box 1000, sliding

ns per manifold() / mean points for each layout, the hull 1 mm into the other shape (turned 11 degrees) from above; sliding is 4 mm a frame over 64 frames; lower ns is better. The other hull is sphere 8's (lean).

| other | lean | polygons | bundled | half-edge |
|---|---|---|---|---|
| sphere      |    305 / 1.00 |    280 / 1.00 |    283 / 1.00 |    284 / 1.00 |
| capsule     |    318 / 1.00 |    295 / 1.00 |    294 / 1.00 |    298 / 1.00 |
| box         |    582 / 3.00 |    535 / 3.00 |    541 / 3.00 |    546 / 3.00 |
| rounded box |    621 / 3.00 |    582 / 3.00 |    588 / 3.00 |    477 / 3.00 |
| cylinder    |   1186 / 4.00 |   1100 / 4.00 |   1102 / 4.00 |   1109 / 4.00 |
| frustum     |   1146 / 3.00 |   1091 / 3.00 |   1387 / 3.00 |   1418 / 3.00 |
| ellipsoid   |   1374 / 1.00 |    979 / 1.00 |    943 / 1.00 |    958 / 1.00 |
| disc        |   1173 / 4.00 |   1082 / 4.00 |   1093 / 4.00 |   1092 / 4.00 |
| rectangle   |    466 / 3.00 |    435 / 3.00 |    437 / 3.00 |    442 / 3.00 |
| hull        |    485 / 1.00 |    565 / 1.00 |    465 / 1.00 |    568 / 1.00 |

#### Manifold, hull of prism 64, resting

ns per manifold() / mean points for each layout, the hull 1 mm into the other shape (turned 11 degrees) from above; sliding is 4 mm a frame over 64 frames; lower ns is better. The other hull is sphere 8's (lean).

| other | lean | polygons | bundled | half-edge |
|---|---|---|---|---|
| sphere      |    536 / 1.00 |    447 / 1.00 |    434 / 1.00 |    480 / 1.00 |
| capsule     |    614 / 1.00 |    499 / 1.00 |    509 / 1.00 |    551 / 1.00 |
| box         |   1338 / 3.00 |    873 / 3.00 |    852 / 3.00 |    880 / 3.00 |
| rounded box |    807 / 3.00 |    721 / 3.00 |    717 / 3.00 |    741 / 3.00 |
| cylinder    |   1306 / 3.00 |   1187 / 3.00 |   1182 / 3.00 |   1226 / 3.00 |
| frustum     |   1332 / 3.00 |   1267 / 3.00 |   1260 / 3.00 |   1283 / 3.00 |
| ellipsoid   |   1084 / 1.00 |   1014 / 1.00 |    997 / 1.00 |   1017 / 1.00 |
| disc        |   1724 / 3.00 |   1647 / 3.00 |   1630 / 3.00 |   1666 / 3.00 |
| rectangle   |    964 / 3.00 |    866 / 3.00 |    861 / 3.00 |    886 / 3.00 |
| hull        |    782 / 1.00 |    689 / 1.00 |    684 / 1.00 |    711 / 1.00 |

#### Manifold, hull of prism 64, tilted 5 degrees

ns per manifold() / mean points for each layout, the hull 1 mm into the other shape (turned 11 degrees) from above; sliding is 4 mm a frame over 64 frames; lower ns is better. The other hull is sphere 8's (lean).

| other | lean | polygons | bundled | half-edge |
|---|---|---|---|---|
| sphere      |    401 / 1.00 |    329 / 1.00 |    321 / 1.00 |    348 / 1.00 |
| capsule     |    461 / 1.00 |    382 / 1.00 |    373 / 1.00 |    398 / 1.00 |
| box         |   1334 / 3.00 |   1216 / 3.00 |   1213 / 3.00 |   1246 / 3.00 |
| rounded box |    927 / 3.00 |    837 / 3.00 |    835 / 3.00 |    858 / 3.00 |
| cylinder    |   1530 / 3.00 |   1414 / 3.00 |   1405 / 3.00 |   1435 / 3.00 |
| frustum     |   1574 / 3.00 |   1470 / 3.00 |   1488 / 3.00 |   1498 / 3.00 |
| ellipsoid   |   1408 / 1.00 |   1341 / 1.00 |   1341 / 1.00 |   1350 / 1.00 |
| disc        |   1934 / 3.00 |   1856 / 3.00 |   2064 / 3.00 |   2384 / 3.00 |
| rectangle   |   1618 / 4.00 |   1244 / 4.00 |   1143 / 4.00 |   1177 / 4.00 |
| hull        |    784 / 1.00 |    697 / 1.00 |    688 / 1.00 |    713 / 1.00 |

#### Manifold, hull of prism 64, sliding

ns per manifold() / mean points for each layout, the hull 1 mm into the other shape (turned 11 degrees) from above; sliding is 4 mm a frame over 64 frames; lower ns is better. The other hull is sphere 8's (lean).

| other | lean | polygons | bundled | half-edge |
|---|---|---|---|---|
| sphere      |    405 / 1.00 |    333 / 1.00 |    323 / 1.00 |    374 / 1.00 |
| capsule     |    470 / 1.00 |    395 / 1.00 |    387 / 1.00 |    416 / 1.00 |
| box         |    961 / 3.00 |    864 / 3.00 |    855 / 3.00 |    885 / 3.00 |
| rounded box |    900 / 3.00 |    814 / 3.00 |    808 / 3.00 |    834 / 3.00 |
| cylinder    |   1601 / 3.00 |   1479 / 3.00 |   1471 / 3.00 |   1502 / 3.00 |
| frustum     |   1570 / 3.00 |   1427 / 3.00 |   1420 / 3.00 |   1628 / 3.00 |
| ellipsoid   |   1371 / 1.00 |   1663 / 1.00 |   1600 / 1.00 |   1552 / 1.00 |
| disc        |   2124 / 3.00 |   2147 / 3.00 |   1611 / 3.00 |   1649 / 3.00 |
| rectangle   |   1491 / 3.20 |   1453 / 3.20 |   1206 / 3.20 |   1064 / 3.20 |
| hull        |    822 / 1.00 |    724 / 1.00 |    946 / 1.00 |    961 / 1.00 |
