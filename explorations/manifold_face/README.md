# Exploration: the contact manifold's hull face

The contact manifold clips against a hull face. This exploration asked two questions about it, and its answer to the second changed the library.

The first: does it matter which face? The library scans every face normal for the one closest to the contact normal. The lean hull could drop its normals if the face were found another way, from the support vertex for the contact normal: the closest of the faces round it, walked from the vertex's neighbours. explorations/hull_faces found that this face is often not the scan's, up to 39 degrees off on hulls with many nearly coplanar faces.

The second: what happens on such hulls at all? A mesh whose flat sides are a little noisy (scanned, remeshed, or meshed in float) gave Quickhull many slivers per side, and one sliver was the face the manifold clipped against, whichever way it was chosen.

## What it runs

A copy of the library's manifold, with the hull face's choice and the margin cut made parameters, on the lean hull as make_hull_data built it before (exact, only coplanar faces merged) and as it builds it now (simplified within its tolerance):

```
scan (before)       the closest normal of all, on the exact hull; the library before
round (C)           the closest of the faces round the support vertex
climb (C+)          as C, then a climb to neighbouring faces while one is closer
scan + cut          the scan, with the cut at the margin
merged + cut (lib)  the library now: the merged hull, its face's corners moved onto one plane,
                    and the cut
```

There are two scenes. In the first, a hull rests on a ground box with one of its faces turned down, tilted by 0 to 8 degrees, 1 mm into the ground with a margin of 1 cm. The true contact is the part of the exact hull within the margin of the ground: its vertices there and the points where its edges cross the margin. Each manifold is judged by its points' area seen from above, against the true contact's, and by whether its points hold the hull up (its centre of mass over them) where the true contact does.

In the second, two random hulls in random poses are placed 2 mm into each other, and each manifold is compared with the scan's. The program also times the manifold, and make_hull_data with the simplification off and on.

The hull kinds are points on a sphere (64 and 256), on an ellipsoid (1, 0.6, 0.3), 300 points in a cube, a prism on a 32-gon, and a scanned box. The scanned box is a box (1, 0.6, 0.4) sampled with 400 points on its sides, with noise of 1e-4 across them.

## Running

```
python build.py explore manifold-face
```

```
python build.py explore manifold-face -Dcompiler=msvc
```

To smoke-run it, build it and pass "small".

## Results

2026-12-15, clang at native (Zen 5), pinned, 2,000 poses per resting row and 6,000 pairs.

### The face choice alone

Choosing the face round the support vertex (C), with or without the climb (C+), changes almost nothing. Across all 24 resting rows, hulls are held up exactly as often as with the scan. At most 2.4% of manifolds get other points, and in pairs the area of face contacts never halves. Where the face differs, the clipping and the margin mostly keep the same points. So the lean hull could drop its normals and face edges without making manifolds worse.

---

### The fix: a simplified lean hull and a cut at the margin

The fix went through two designs. The first grew the manifold's face into its flat patch at query time. It worked (a scanned box from 5% to 98% of its true contact) but cost the scanned box twice the time per manifold, rebuilding the same patch on every call. The second, now in the library, simplifies the lean hull once, when it is built.

make_hull_data has a tolerance: 1e-3 of half the points' bounding box diagonal. While Quickhull grows the hull, a point less than the tolerance outside it counts as inside and is never added; the hull only grows, so the point stays within the tolerance of the final hull. Most points of a noisy side are dropped this way before they cost anything. The faces left are then merged: each candidate face, the larger first, grows a group over edges whose far corner lies within the tolerance of the group's plane, and the plane is fitted again when a face was turned away, since a sliver's own plane may tilt by more than the tolerance across a side. Vertices inside a merged face drop out with it.

A merged face was at first flat only to the tolerance, which needed two changes elsewhere. The support climb could stop on a rim vertex of a merged face while a corner across the face lay far further (on a 256-sided prism, by up to 0.13), so the lean hull listed its bent faces for the climb to check; and the manifold moved a face's corners onto the plane through the outermost of them, so that the contact's deepest point was not deeper than the polygon. Both are gone: make_hull_data now moves the merged faces' corners outward onto their planes and builds the hull of the moved points, so every face is flat to rounding.

Face against face, with the other face within about 11.5 degrees of the normal, the manifold also cuts the clipped polygon where it leaves the margin. Before, a face tilted on a larger one lost every corner past the margin and kept only the low edge. Edges and steeper faces keep their old behaviour, so a box on its edge still gets the edge's two points.

---

### Resting

Area is the manifold's area seen from above over the true contact's (1 is all of it, higher is better). Held is the percent of the poses the true contact holds up that the manifold holds up too (higher is better). True is the percent of poses the true contact holds up.

| kind | tilt | area, before | area, now | held, before | held, now | true |
|---|---|---|---|---|---|---|
| scanned box | 0 | 0.046 | 0.997 | 5.4 | 99.9 | 98 |
| scanned box | 1 | 0.024 | 0.986 | 0.0 | 96.0 | 21 |
| scanned box | 3 | 0.024 | 0.987 | n/a | n/a | 0 |
| prism 32 | 1 | 0.291 | 0.719 | 43.7 | 100 | 93 |
| prism 32 | 3 | 0.100 | 0.735 | 58.3 | 100 | 24 |
| sphere 64 | 3 | 0.050 | 0.571 | 10.1 | 69.2 | 36 |
| sphere 256 | 0 | 0.221 | 0.268 | 49.3 | 58.9 | 99 |
| cube cloud | 1 | 0.191 | 0.570 | 16.6 | 53.2 | 15 |

No row of the 24 gets worse. The scanned box rests on its whole side, and tilted prisms rest on the part of the cap within the margin instead of on the low edge. The cut does most of the work on tilted hulls, the simplified hull on the scanned box.

On curved hulls the manifold still covers less than the true contact. Sphere 256 lying on a face covers about a quarter of it and holds up 59% of the time: the part of a unit sphere within 1 cm of the ground spans several faces, and the manifold takes one. That is outside this change.

---

### Pairs

Area is over the scan's, for the face contacts: pairs whose scan area is above 1e-3, since an edge contact's points lie on a line. Less and more are the percent of those where the area is under half or over twice the scan's.

| manifold | points (mean) | area / scan's | differ | less | more |
|---|---|---|---|---|---|
| scan (before) | 2.54 | 1 | 0% | 0% | 0% |
| round (C) | 2.57 | 1.002 | 2.4% | 0% | 0.1% |
| scan + cut | 2.90 | 1.395 | 21.5% | 0% | 10.2% |
| merged + cut (lib) | 2.74 | 1.778 | 48.8% | 4.0% | 18.8% |

The 4% where the area halves are, as traced with the query-time design, the scanned box meeting a curved hull with one of its edges, its side 15 to 35 degrees off. Before, the box's face there was a sliver along that edge and gave a thin area; now it is the whole side, too steep for the cut, and the manifold gives the edge's two points, as for an exact box on its edge.

---

### Cost

The manifold, in nanoseconds for a hull on the ground, 1 mm deep, the fastest of 20 runs over 400 poses; lower is better. Ratio is now over before; above 1 is slower.

| kind | tilt | before ns | now ns | ratio |
|---|---|---|---|---|
| sphere 64 | 3 | 650 | 672 | 1.03 |
| sphere 256 | 0 | 929 | 904 | 0.97 |
| ellipsoid 128 | 3 | 800 | 807 | 1.01 |
| cube cloud | 3 | 614 | 628 | 1.02 |
| prism 32 | 3 | 684 | 708 | 1.04 |
| scanned box | 0 | 686 | 575 | 0.84 |
| scanned box | 3 | 642 | 556 | 0.87 |

The build: make_hull_data on 20 point sets per kind, nanoseconds per build (the fastest of 10 runs, lower is better), and the hull's mean vertices, faces and bytes in its arena (lower is smaller). Before is the simplification off.

| kind | before ns | now ns | ratio | vertices | faces | bytes |
|---|---|---|---|---|---|---|
| sphere 64 | 10,185 | 10,100 | 0.99 | 64 → 64 | 124 → 119 | 8,480 → 8,262 |
| sphere 256 | 58,905 | 62,760 | 1.07 | 256 → 252 | 508 → 436 | 33,824 → 30,262 |
| ellipsoid 128 | 27,765 | 29,155 | 1.05 | 128 → 127 | 252 → 225 | 16,928 → 15,642 |
| cube cloud | 11,275 | 10,390 | 0.92 | 48 → 47 | 91 → 85 | 6,365 → 6,024 |
| scanned box | 15,315 | 3,505 | 0.23 | 69 → 8 | 134 → 6 | 9,144 → 800 |
| prism 32 | 9,150 | 9,465 | 1.03 | 64 → 64 | 34 → 34 | 4,160 → 4,160 |

On denser input the tolerance pays more, as it drops points during the expansion (64 distinct point sets per row, the fastest of 5 runs, a sphere's and a slightly jittered prism's points all on the hull, a ball's mostly inside; ratio as above):

| points | sphere | ball | prism |
|---|---|---|---|
| 16 | 1.00 | 1.00 | 1.06 |
| 64 | 1.03 | 1.00 | 1.06 |
| 256 | 1.07 | 1.01 | 0.61 |
| 1,000 | 1.07 | 1.01 | 0.24 |
| 4,000 | 0.70 | 1.01 | 0.16 |

Where the build is slower, the merge costs it: points on a curved surface give many faces within the tolerance of a neighbour, which then take the polygon walk's slower path. The first merge, which tested every corner of every neighbour and refitted every group, cost up to twice the build on 4,000 points; testing only the far corner across edges already found flat, and refitting only when a face was turned away, brought it to the figures above.

---

### Since: the lean hull without the merge

The merge and the flat faces were later taken out of make_hull_data (explorations/hull_repair): making merged faces flat cost more than the merge saved, so the lean hull now keeps only the tolerance's pruning and the exact merge of coplanar triangles. Its faces are flat to rounding and a support climb over them is exact, but a noisy side is no longer one face. The same run on that build (2026-12-16, clang at native, Zen 5), "merged" in the program now meaning the pruned hull:

| kind | tilt | area, before | area, merged | area, pruned | held, before | held, merged | held, pruned | true |
|---|---|---|---|---|---|---|---|---|
| scanned box | 0 | 0.046 | 0.997 | 0.307 | 5.4 | 99.9 | 35.3 | 98 |
| scanned box | 1 | 0.024 | 0.986 | 0.356 | 0.0 | 96.0 | 27.2 | 21 |
| scanned box | 3 | 0.024 | 0.987 | 0.470 | n/a | n/a | n/a | 0 |

Area and held as in the resting table above (higher is better); before is the exact hull with the scan, merged the merged and flattened hull with the cut, pruned the pruned hull with the cut.

The scanned box gives back about two thirds of what the merge gained: it rests on one of the triangles its side keeps between its kept points. Every other row is within 0.01 of the merged hull's area, as the cut does their work. In pairs the area over the scan's is 1.54 (merged 1.78), with 4.7% of face contacts under half the scan's (4.0%). The build stays cheap: the scanned box builds in 7,015 ns against 15,855 exact (0.44), with 14 vertices and 24 faces where the merged hull had 8 and 6.

The extra vertices turned out to come from the hull's start and from how it handed points to faces (explorations/hull_repair, "Noisy sides"). With both fixed, the scanned box builds to its 8 corners and 6 faces again, and the merged hull's numbers come back:

| kind | tilt | area, before | area, pruned | area, fixed | held, before | held, pruned | held, fixed | true |
|---|---|---|---|---|---|---|---|---|
| scanned box | 0 | 0.046 | 0.307 | 0.997 | 5.4 | 35.3 | 99.9 | 98 |
| scanned box | 1 | 0.024 | 0.356 | 0.986 | 0.0 | 27.2 | 96.0 | 21 |
| scanned box | 3 | 0.024 | 0.470 | 0.987 | n/a | n/a | 100.0 | 0 |

Area and held as in the resting table above (higher is better); pruned is the prune-only hull of 72eed22, fixed the same with the start and hand-out fixed, both with the cut. The scanned box builds in 5,615 ns against 16,085 exact (0.35), in 800 bytes. A box whose corners are noisy too still keeps more than its corners, since no corner point is the corner. Rather than growing the face at query time (the first design above), explorations/manifold_cap takes the manifold from each shape's cap, its part within the margin, which rests such a box on its whole side.

## Conclusion

The face choice hardly matters, so the lean hull's normals and face edges can go if the memory is wanted. The face's flatness matters a great deal: a scanned or remeshed hull rested on one sliver of a side and fell over. Simplifying the lean hull when it is built fixes that and pays for itself where it matters: the scanned box builds 4.4 times faster, takes 11 times less memory, and its manifold is 13 to 16% faster, while hulls with nothing to simplify cost up to 7% more to build. Together with the cut at the margin, resting contacts get closer to the true contact on every kind measured.
