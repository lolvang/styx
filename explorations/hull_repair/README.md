# Exploration: repairing the lean hull's flat faces without a full rebuild

Up to commit df649b1, make_hull_data merged nearly coplanar faces within its tolerance and then made every merged face exactly flat (qh_flatten in src/geometric/helpers/hull_helpers.inl). Each corner moved outward onto its faces' planes. When every corner moved, the faces stood as they were. When one corner couldn't move, the whole hull was built again from the moved points. On curved shapes that second Quickhull ran on nearly every hull over 40 points, and it was about half the build.

This exploration tried four ways to avoid the full rebuild. All of them work, but all are slower than the rebuild, so none went into the library. What did go in is the simplest answer: no tolerance merge at all. The lean hull now keeps only the tolerance pruning inside Quickhull and the exact merge, which is faster than every repair and than df649b1, with the same vertex counts (the last section). The repairs are kept here as patches, in case merged sides are wanted again.

## Files

```
hull_repair.patch          local patches and plane intersection
caps_unmerge.patch         caps, moves bounded by distance to the faces, and unmerging
caps_unmerge_refit.patch   the same, plus refitted planes and the in-place check's failures unmerged
back_prune.patch           backward pruning: vertices removed again after the build (rejected)
bench.cpp                  lean and full build times and lean vertex counts over seven kinds of points
check.cpp                  edge links, neighbour order, flat faces, and support climbs from many starts
```

Each patch applies on its own to src/geometric/helpers/hull_helpers.inl as of commit df649b1, with the retiming of the broad phase and the filter, not to the prune-only version that replaced it. They don't apply together.

check.cpp builds lean hulls of 22 kinds of points (curved, boxy, noisy, lattices, near-duplicates, slivers, far offsets, mixed scales) at 11 sizes from 4 to 3,000 points. On each it checks that every directed edge has its twin, that each vertex's neighbours come in turn round it, Euler's formula, that every face is flat and no vertex stands above one, and that a climb from up to 64 starts reaches the top vertex in every one of 300 to 600 directions.

## Running

There is no build step. To try one patch:

```
git apply explorations/hull_repair/caps_unmerge.patch
python tools/single_header.py
```

Then compile bench.cpp against a copy of the single header, run it pinned, and compare it with the same bench built without the patch:

```
zig c++ -O2 -std=c++17 -march=native "-DSTYX_H=\"styx.h\"" bench.cpp -o bench.exe
```

hull_repair.patch tries the plane intersection first, then the local patches, then the full rebuild. To measure one of the two alone, remove the other's call in quickhull_solid.

## The experiments

### Local patches (hull_repair.patch)

The faces of corners that failed are cut out, in connected patches. Each patch is bounded by a loop of edges between corners that moved. A patch is replaced by part of the hull of its points: the loop's corners where they moved, the failed corners' old places and split points, and the vertices the merge dropped in its faces.

The loop's corners are vertices of that subhull, and the loop's edges are its edges. The part kept is chosen by a flood fill from the loop's edges, on the patch's side, without crossing the loop. This is safer than choosing faces by which corners are stable: a failed corner that ends up inside, or a point just under the ring, would fool a rule based on labels.

The result is accepted when it is locally convex everywhere, which for a closed surface means convex. Otherwise the full rebuild runs. It needed a map from each Quickhull triangle to its merged polygon, recorded in qh_polygons, and merging of near-duplicate points before each subhull.

It is correct, and the stress, random-cloud and climb checks were clean, but it is slower everywhere. The patches cover nearly the whole hull on curved shapes, because most corners fail:

| sphere, n | corners | on 3+ merged faces | 2 bent faces, move refused | on a face left unflat | faces cut / all |
|---|---|---|---|---|---|
| 250 | 247 | 7 | 22 | 60 | 235 / 432 |
| 1000 | 887 | 233 | 225 | 341 | 1241 / 1260 |
| 5000 | 2202 | 1346 | 403 | 436 | 2527 / 2527 |

Legend: corner and face counts, averaged per hull over 8 hulls; lower problem counts are better.

---

### Plane intersection (hull_repair.patch)

The lean hull becomes the intersection of the merged faces' planes. Each plane is moved out to the hull's highest vertex along its normal, found by climbing the triangle mesh. The corners come from the dual: about a point c inside, the plane n.x = o becomes the point n / (o - n.c), each face of the dual points' hull is a corner, and each face's points are the planes that meet there. The dual hull's polygons come back over the input indices, through a new pointer in qh_target.

A corner that stands more than the tolerance above one of its faces' triangles adds that triangle's plane, and the dual is built again. The result is convex and flat by construction.

It loses on vertex count. Three planes meet at a generic corner, so a plane intersection has about two corners per face. A point hull has about two triangles per vertex. Few triangles merge on curved shapes, so the vertices about double. The local caps also don't bound thin clouds: corners stood up to 1,965 tolerances out on a long thin cloud, and the random-cloud test failed.

---

### Caps and unmerging (caps_unmerge.patch)

This one attacks why corners fail, in four changes.

A corner's move used to be refused when it went more than the tolerance from the corner's old place. Along a curved side the merged faces meet at shallow angles, and the point where their planes meet lies well along the surface while only a little above it. The bound is now the move's distance from the corner's faces, as fans over their old corners. A point past a sliver's tip is still far from its faces, so slivers are still refused.

A move may go inward along a plain triangle, since the triangle tilts with its corners. Instead of testing each move, the in-place check now makes sure every old corner lies under the new faces it was on. On the rebuild path such a move keeps the old place as well.

A corner on four to eight bent faces is split into the cap their planes cut round it: k - 2 points, each where three of the planes meet, joined by k - 3 short edges. The planes in turn round the corner form a k-gon, and the cap is one triangulation of it. A triple is taken when its point lies inside the other planes. The faces are rewritten in place: each bent face gets its run of cap points, and each plain triangle at the corner the point between its two bent neighbours. Caps formed at 80 to 90% of such corners.

What blocks then is corners on exactly three merged faces whose planes meet at a shallow angle. The meeting point lies beyond the tolerance or is too ill-conditioned to trust, and splitting can't help because three planes meet in one point. So the merged face with the fewest corners at such a corner is split back into its Quickhull triangles, and qh_polygons runs again, which gives the neighbouring polygons the corners they need. This repeats for up to four rounds before the full rebuild.

All tests pass, and the hull stays within the tolerance both ways on every kind tried. The unmerging converges: the faces to split per 8 spheres of 1,000 points went 271, 65, 16, 4 over the rounds. But each round is a full pass of qh_polygons and qh_flatten, and most curved hulls still end in the rebuild, refused by the final convexity or containment check or out of rounds.

---

### Refitted planes (caps_unmerge_refit.patch)

On top of the caps and unmerging, each merged face's plane is fitted by least squares to all its group's triangle corners, instead of taken from the area normal. The fit is the covariance's eigenvector of the smallest eigenvalue, by four inverse iterations, and is kept only if it turns less than about 30 degrees. This halved the faces to split in the first round (153 instead of 271 per 8 spheres of 1,000 points). The in-place check's own failures, a fold or an old corner left out, also pick faces to split, so a hull it refuses gets another round instead of the rebuild.

Most hulls then stand in place: balls up to 1,000 points, cubes, prisms, small spheres and ellipsoids, and most slabs and scanned boxes. But the splits snowball on big curved hulls (153, 20, 650, 394 faces over the rounds on spheres of 1,000 points), and it is still 0.4 to 1.3 times df649b1's speed. Timing the phases showed why: the flatten passes themselves cost more than the rebuild they replace (on a sphere of 1,000 points: expansion 219 µs, flatten rounds 877 µs, rebuild 372 µs), and even a ball of 1,000 points that stands in place is slower than df649b1.

## Results

Lean build time and vertices, df649b1 against each experiment alone (Zen 5, clang, pinned to one core group, 2026-12-15):

| shape, n | df649b1 µs | patches µs | planes µs | caps + unmerge µs | df649b1 V | planes V | caps + unmerge V |
|---|---|---|---|---|---|---|---|
| sphere 250 | 162 | 254 | 370 | 234 | 247 | 350 | 256 |
| sphere 1000 | 701 | 2126 | 1664 | 1489 | 891 | 1659 | 1004 |
| sphere 5000 | 2026 | 9042 | 5218 | 4867 | 2210 | 4373 | 2580 |
| ball 1000 | 96 | 115 | 195 | 117 | 132 | 161 | 134 |
| cube 1000 | 76 | 104 | 88 | 88 | 68 | 87 | 69 |
| cube 5000 | 196 | 237 | 188 | 213 | 73 | 108 | 75 |
| prism 1000 | 76 | 131 | 78 | 89 | 128 | 128 | 128 |
| slab 1000 | 52 | 88 | 86 | 78 | 57 | 83 | 61 |
| ellipsoid 1000 | 547 | 1567 | 1108 | 1392 | 712 | 1386 | 862 |

Legend: µs per lean build and vertices per lean hull, lower is better for both. The local patches keep df649b1's vertex counts to within 4%. The refitted planes, measured the same way: 0.65, 0.45 and 0.42 times df649b1's speed on spheres of 250, 1,000 and 5,000 points, 0.89 on balls of 1,000, 0.66 on slabs of 1,000, 0.39 on ellipsoids of 1,000.

## What went in: prune only

The question that settled it: which part of the lean hull buys what? The vertex savings come almost entirely from the pruning inside Quickhull, where a point within the tolerance of the hull so far is never added. The tolerance merge only joins the triangles left into polygons, and every repair above exists to make those polygons flat again. Dropping the merge, the lean hull is the exact hull of the points the pruning kept, with coplanar triangles merged as in make_convex_hull: convex by construction, never outside the input, its faces flat to rounding.

| shape, n | df649b1 µs | prune only µs | speedup | df649b1 V | prune only V |
|---|---|---|---|---|---|
| sphere 250 | 162 | 61 | 2.67 | 247 | 247 |
| sphere 1000 | 701 | 276 | 2.53 | 891 | 889 |
| sphere 5000 | 2026 | 963 | 2.10 | 2210 | 2202 |
| ball 1000 | 96 | 57 | 1.68 | 132 | 133 |
| cube 1000 | 76 | 45 | 1.68 | 68 | 68 |
| cube 5000 | 196 | 161 | 1.22 | 73 | 74 |
| prism 1000 | 76 | 54 | 1.40 | 128 | 128 |
| slab 1000 | 52 | 32 | 1.60 | 57 | 57 |
| ellipsoid 1000 | 547 | 246 | 2.22 | 712 | 710 |
| scanned box 1000 | 73 | 45 | 1.63 | 69 | 74 |

Legend: µs per lean build and vertices per lean hull, lower is better for both; speedup = df649b1 µs / prune-only µs, above 1 = faster. Zen 5, clang, pinned, 2026-12-16. All 35 rows of bench.cpp are 1.04 to 2.8 times faster.

The cost is faces on noisy sides: a scanned box of 5,000 points has 167 faces instead of 125, and df649b1 didn't make it six faces either, since its rebuild merged only to 1e-12.

check.cpp found three faults on the way, two of them in the exact path, so make_convex_hull had them too; df649b1's lean rebuild had hidden them. A thin triangle's plane is only good to about eps over its shape, so the exact merge could leave a coplanar triangle out of the group round it, leaving a vertex with two neighbours where a climb stops; the merge now allows eps over the better triangle's shape near the limit, at most 64 eps. The first tetrahedron's fourth corner, the point furthest from the plane of the first three, could be one of those three when that plane comes from a needle (two pairs of near-duplicate points), and the tetrahedron then had a vertex twice; the search now skips them and needs a point clear of the normal's own error. From 250 points the first tetrahedron is chosen among the 26 axis and diagonal extremes; when none of them falls in a corner's direction (a thin tetrahedron, rotated), the fourth corner could be a copy of another corner standing 1e-6 off the plane, and as a corner of the first tetrahedron it stayed a vertex, a needle in a thick hull. The lean build now takes a corner from the extremes only when it stands more than the tolerance off, and otherwise scans all the points. The tests found one more on the needle, which now comes out flat: the first plane's normal, the cross product of two nearly parallel sides, was tilted by about 1e-6, so the flat hull's corners spread 3e-7 off its plane. It is now the cross product of the long side with only the part of the third point across it. Each fix has a test in test/geometric/hull_test.h that fails without it. After these, check.cpp is clean on 2,796 solid hulls and 36 million climbs, apart from triangles whose normals double precision can't give more exactly.

The triangles left are all from three degenerate generators. Relaxing each until nothing is flagged: near-duplicate pairs need to be 1e-2 apart instead of 1e-10 (5 or 6 points, really three places, so the solid itself is that thin); mixed scales need the small points at 1e-1 of the large ones instead of 1e-6 (4 to 6 points, again a thin solid); a noisy lattice needs noise of 1e-4 instead of 1e-9 (20 to 40 points, caps: a lattice point added before its two neighbours on a hull edge stays a vertex about the noise off the edge between them).

## Noisy sides: the start and the hand-out

On a box with exact corners and sides scanned with noise of 1e-4 (the contact manifold's test box), the prune-only hull kept 10 to 14 vertices instead of the 8 corners. Each extra vertex was a side point about the noise off its side, and they came from two places.

The first was the start. Below the broad phase the first tetrahedron's first two corners are axis extremes, and on a side that faces an axis the extreme is the noisiest point of the side, not a corner. A corner of the first tetrahedron always stays a vertex. The lean build now chooses its start among ties: a point within the tolerance of the best counts as one, and of the ties the one furthest from the bounding box's middle is taken, which on a side is its corner. The third and fourth corners only tie with points at least half as far out as the best, so a thin input still gets a sound tetrahedron. The full scan runs first as before and still decides segments and flat inputs, so a flat lean hull is the full one; its distances are kept and reused when the start keeps its corners. If the new start isn't thick enough, the scan's tetrahedron is used.

The second was the hand-out of points to faces. A point at most the tolerance above its furthest face counted as inside only if it lay over that face's triangle or within the tolerance of its edges. A side is two triangles in one plane, so a point stands equally far above both, and the first one wins the tie even when the point lies over the other. Such a point was kept as outside and later became a vertex. The test now also tries the face's three neighbours' triangles before the edge distances.

With both, all eight seeds of the 208-point box and of the 408-point box build to their 8 corners, and the merge makes them 6 faces. On bench.cpp's rows the vertex counts are the same or lower and the input still lies within the tolerance:

| shape, n | 72eed22 µs | now µs | ratio | 72eed22 V | now V |
|---|---|---|---|---|---|
| ball 40 | 3.94 | 4.32 | 1.10 | 22.9 | 22.9 |
| slab 100 | 6.03 | 6.53 | 1.08 | 29.1 | 29.2 |
| scanned box 100 | 10.07 | 10.70 | 1.06 | 45.3 | 44.8 |
| sphere 1000 | 273.7 | 281.2 | 1.03 | 889.1 | 889.1 |
| slab 1000 | 25.29 | 26.62 | 1.05 | 57.1 | 56.3 |
| scanned box 1000 | 49.21 | 49.23 | 1.00 | 74.4 | 74.4 |

Legend: µs per lean build (best of two pinned runs) and mean vertices per lean hull, lower is better for both; ratio = now µs / 72eed22 µs, above 1 = slower. Zen 5, clang at native, 2026-12-16. Over all 35 rows the geometric mean ratio is 1.06 below 250 points (the start's extra passes) and 1.02 from 250 (the neighbours' test). check.cpp stays clean.

### Backward pruning (back_prune.patch)

Before fixing the start, the extra vertices were attacked after the fact: once the hull was built, a vertex was removed again when the hull without it, its link ear-clipped into a convex cap, stayed within a share of the tolerance of it. The forward pruning got the rest of the tolerance, so the total was unchanged.

It removed the box's extra vertices (10.8 to 8.0 at a share of 0.1) but lost everywhere else: at the same total tolerance, a 5,000-point sphere kept 2,386 vertices instead of 2,213 and an ellipsoid 1,339 instead of 1,229, since the forward pass prunes more with the whole tolerance than the two do with it split. It also cost 3 to 36% of the build. It only helps on vertices that were added early and later turned out to lie nearly flat, which is what the start fix removes at its source. The patch applies to commit 72eed22.

## What would change the picture

The full rebuild is cheap next to any repair that needs several passes over the whole hull. A repair can only win if it touches just the neighbourhoods of the corners that fail. Caps and unmerging shrink those, but not enough: on a curved hull the failing corners are still spread over the whole surface.

If merged sides are wanted again (for a contact manifold that rests on a whole noisy side), the cheapest route is probably not to merge within the tolerance in the build at all, but to merge the prune-only hull's faces afterwards only where a side is large and nearly flat, so that the repair touches a few faces.
