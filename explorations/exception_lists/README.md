# Exploration: what the exception faces cost in memory, shape by shape

A float hull stores its vertices rounded to fp32, so a flat face of four or more corners bends by up to fp32's rounding, and the climb can stop on it short of the true support. The exception faces, measured in [`float_builds`](../float_builds/README.md), list every bent face with its corners and the narrow cone of directions in which that can happen. After the climb, a direction in the cone of one of the stopping vertex's faces scans that face's corners.

This exploration builds the shapes the other explorations and the tests use and measures the lists on each. The lists' size is their cost, but it is also a measure of the problem itself. The faces listed are the places where the climb can go wrong. Their cones' share of all directions says how often a random direction lands in one, and the largest list is the most a scan has to look at.

Everything here is temporary, like the exception faces themselves: nothing in the library uses it.

## Files

`main.cpp` builds each point set with make_hull_data at the default options (the exact prisms at tolerance 0), converts it with make_hull_dataf, and counts the lists as `make_hull_ex` in `float_builds` builds them. Each set is built twice: as generated, and turned by a random rotation, because content arrives in any orientation and a turn moves exact coordinates off fp32's grid. The point sets come from:

```
hull_matrix      spheres, ellipsoids, balls, duplicates, the slab, the noisy-faced box,
                 and its polytopes but prism 16 (exact ones of 8 to 48 corners, distorted
                 ones of 6 to 20)
hull_lean        the box with points on its faces and inside, the lattice
manifold_cap     the cube cloud, the noisy box (corners noisy too)
float_builds     prisms of 16 to 1024 points, and exact prisms built at tolerance 0
new here         rounded boxes and capsules, the kind of hull a game's content has: flat
                 sides and strips of quads between curved parts
```

It prints one row per shape and pose, with these columns:

```
vertices, faces     the float hull's (faces are polygons, as hull_face walks them)
faces 4+            faces of 4 or more corners, bent or not
listed              faces in the lists without quads (5+, the tuned choice)
corners             their corners: one id each, and one entry in that vertex's list of faces
copies              fp32 copies of corners, kept for faces of 9 or more for the SIMD scan
largest             the most corners in one listed face: the longest scan
share               the listed faces' cones' share of all directions, summed
hull bytes          the float hull's own size: struct, coordinates, normals, face edges, adjacency
list bytes          the lists' size: 48 per face, 4 per vertex + 4, 8 per corner, 12 per copy
ratio 5+, ratio 4+  (hull bytes + list bytes) / hull bytes, without quads and with them
climbs at           the levels at which the hull climbs: from 256 vertices at avx and up, 64 at
                    SSE2 and SSE4, 32 at scalar; smaller hulls are scanned and need no lists
```

## Running

```
python build.py explore exception-lists
```

```
python build.py explore exception-lists -Dcompiler=msvc
```

The table is the same at every level apart from the "climbs at" column, so the program runs only at the default level. MSVC's hulls differ by a few vertices on the random sets, because its sin, cos and sqrt round differently; the picture is the same.

## Results

2026-12-20, clang at v3 on the owner's Zen 5 machine. The table below is a selection; the program prints all 112 rows.

Counts are plain counts. Share is a fraction of all directions, lower means fewer directions ever reach a scan. Bytes are bytes. Ratio is the hull's size with the lists over its size without, 1.000 = no cost, lower is better.

| shape | pose | vertices | faces | faces 4+ | listed | corners | copies | largest | share | hull bytes | list bytes | ratio 5+ | ratio 4+ | climbs at |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| sphere 5000 | turned | 2217 | 4430 | 0 | 0 | 0 | 0 | 0 | 0 | 177528 | 0 | 1.000 | 1.000 | every level |
| ellipsoid 2000 | turned | 1193 | 2382 | 0 | 0 | 0 | 0 | 0 | 0 | 95608 | 0 | 1.000 | 1.000 | every level |
| ball 5000 | turned | 305 | 606 | 0 | 0 | 0 | 0 | 0 | 0 | 24568 | 0 | 1.000 | 1.000 | every level |
| noisy box 408 | turned | 8 | 12 | 0 | 0 | 0 | 0 | 0 | 0 | 772 | 0 | 1.000 | 1.000 | |
| box 1000 | built | 8 | 6 | 6 | 0 | 0 | 0 | 0 | 0 | 604 | 0 | 1.000 | 1.000 | |
| box 1000 | turned | 8 | 6 | 6 | 0 | 0 | 0 | 0 | 0 | 604 | 0 | 1.000 | 2.013 | |
| rounded box 648 | turned | 396 | 537 | 251 | 0 | 0 | 0 | 0 | 0 | 24784 | 0 | 1.000 | 2.036 | every level |
| rounded box 2048 | built | 429 | 792 | 59 | 2 | 11 | 0 | 6 | 1.1e-10 | 32752 | 1936 | 1.059 | 1.220 | every level |
| capsule 576 | turned | 370 | 420 | 316 | 0 | 0 | 0 | 0 | 0 | 20908 | 0 | 1.000 | 2.522 | every level |
| capsule 2304 | turned | 1253 | 1585 | 917 | 0 | 0 | 0 | 0 | 0 | 74732 | 0 | 1.000 | 2.245 | every level |
| prism 64 | built | 64 | 34 | 34 | 0 | 0 | 0 | 0 | 0 | 2732 | 0 | 1.000 | 2.220 | below avx |
| prism 64 | turned | 64 | 34 | 34 | 2 | 64 | 64 | 32 | 2.4e-11 | 2732 | 1668 | 1.611 | 2.735 | below avx |
| prism 256 | turned | 160 | 121 | 43 | 2 | 160 | 160 | 80 | 6.9e-9 | 7472 | 3972 | 1.532 | 2.058 | below avx |
| prism 1024 | turned | 162 | 159 | 7 | 2 | 162 | 162 | 81 | 9.2e-9 | 8608 | 4020 | 1.467 | 1.523 | below avx |
| exact prism 256 | turned | 256 | 130 | 130 | 2 | 256 | 256 | 128 | 7.1e-9 | 10028 | 6276 | 1.626 | 2.851 | every level |
| exact prism 1024 | turned | 1024 | 514 | 514 | 2 | 1024 | 1024 | 512 | 3.1e-6 | 39212 | 24708 | 1.630 | 2.884 | every level |
| prism 12 | turned | 12 | 8 | 8 | 2 | 12 | 0 | 6 | 4.8e-15 | 756 | 276 | 1.365 | 2.127 | |
| cut box 10 | turned | 10 | 7 | 6 | 3 | 15 | 0 | 5 | 1.9e-12 | 704 | 356 | 1.506 | 1.915 | |
| trunc. oct. 24 | turned | 24 | 14 | 14 | 8 | 48 | 0 | 6 | 1.8e-13 | 1212 | 996 | 1.822 | 2.297 | |
| dodecahedron 20 | built | 20 | 12 | 12 | 12 | 60 | 0 | 5 | 1.6e-14 | 1060 | 1332 | 2.257 | 2.257 | |
| icosidodeca. 30 | built | 30 | 32 | 12 | 12 | 60 | 0 | 5 | 1.4e-13 | 1884 | 1372 | 1.728 | 1.728 | |

### Where the lists appear

Curved hulls and noisy clouds have no face of four or more corners, so they never need a list. That covers the spheres, ellipsoids, balls, duplicates, the slab, the cube cloud, the noisy box (whose noisy corners split every side into triangles) and the jittered polytopes.

Without quads, lists appear only on faces of five or more corners that rounding bends. In practice these are the caps of turned prisms and cylinders, two faces holding every vertex, at 1.47 to 1.63 times the hull. The other cases are small polytopes, whose pentagons, hexagons and octagons have coordinates off fp32's grid, at 1.3 to 2.3 times. A pentagon polytope pays even as built, because its coordinates involve the golden ratio.

An axis-aligned prism pays nothing, because its caps lie on exact fp32 values. Rounded boxes and capsules pay nothing either, because their flat parts are quads: each side of a rounded box touches each corner's patch at one point, and a capsule's side is a strip of quads. The largest rounded box keeps two small faces of 5 and 6 corners from its default-tolerance merge (1.06).

---

### Quads would cost twice the hull

With quads (4+), every box turned off the axes doubles its size (2.01), and the rounded boxes and capsules grow 2.0 to 2.5 times, since most of their faces are quads. Content is full of quads, so leaving them out is what makes the lists cheap. It costs at most fp32 storage's own scale in the answer, as `float_builds` shows.

---

### Which hulls actually need them

The lists only matter on hulls that climb; a smaller hull is scanned and its answer is exact. At avx and up (256 vertices) only the exact prisms of 256 and 1024 points carry lists among these shapes (1.63), and the largest rounded box (1.06). Below avx (64 vertices) the turned prisms of 64 to 1024 points join them, at 1.47 to 1.62. The small polytopes with the highest ratios never climb at any level.

---

### What the size says about how often and how badly

The share column is tiny: 5e-15 to 3e-6 of all directions. A random direction essentially never reaches a scan, which matches the random-pair timings in `float_builds`, where curved hulls pay nothing and prisms only 7 to 14%. The cost there comes instead from contacts resting face on face, whose directions sit on a face's normal, right inside its cone. So the share measures random queries, not resting ones: a resting cylinder on its cap hits the list on nearly every query.

How bad the bad case is shows in the largest column: the scan covers one cap, from 5 to 512 corners on these shapes. The cones widen as a face's corners close in on each other, so the exact prism of 1024 points has both the largest cone (3e-6) and the longest scan.

---

### Where the bytes go

On a prism the lists cost 8 bytes per vertex for the ids and the per-vertex face entries, 12 per vertex for the fp32 copies of the caps, and 4 per vertex for the index into the per-vertex lists, so about 24 bytes per vertex against the hull's 38. The copies are half of it. They could be dropped if the hull stored each listed face's corners as one contiguous run of its vertices. On a prism that works, since every vertex lies on exactly one cap, and a face would then be a range, not a list of ids. This was not tried.

## Conclusion

Without quads, the lists cost nothing on curved hulls, clouds, boxes, rounded boxes and capsules, and about 1.5 to 1.6 times the hull on turned prisms and cylinders, the one common content shape with large flat faces of many corners. Among hulls large enough to climb, those are the only ones that pay. Quads would double most content hulls, which is why the tuned lists leave them out.
