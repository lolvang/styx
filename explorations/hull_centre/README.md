# Exploration: a hull's centre of mass without building the hull

A hull shape's origin is its centre of mass, which make_hull_data computes exactly from the hull's faces after Quickhull. To make hulls cheap enough to create in a game's update step, this exploration tries estimates that need only the points and their support function, and compares them with the exact centre.

## Files

`main.cpp` builds 1,000 random point sets of each of eight kinds, turned at random, and compares four estimates with make_hull_data's centre. The error is the distance from the exact centre divided by the hull's size, the furthest vertex from the exact centre. It also times the estimates against make_hull_data.

The estimates come from a fixed table of directions in levels, each an even set on its own and symmetric under negation, so that a caller could stop after any level. The levels:

```
level 0   the 6 axes                                      6 directions
level 1   the 8 octahedron face centres                   14 in all
level 2   the 12 octahedron edge midpoints                26 in all (a 3 x 3 x 3 grid)
level 3+  the midpoint of every edge of the previous      98, 386
          level's triangulation, each triangle in four
```

The estimates:

```
p      the average of the support points over the directions: the Steiner point
m      the volume centroid of the closed surface the support points make when joined by
       the level's triangulation of the sphere (signed tetrahedra), checked to lie inside
       every support plane found; otherwise p
o      the volume centroid of the outer polytope: the box of the axis planes cut by each
       further direction's support plane in turn (convex clipping)
a      the average of m and o (o alone where m fell back)
mean   the average of all the points
box    the middle of the points' bounding box
```

A weighted p, each direction weighted by a third of the spherical area of its triangles, was tried too and did no better than the plain average.

## Running

```
python build.py explore hull-centre
```

```
python build.py explore hull-centre -Dcompiler=msvc
```

## Results

2026-12-13, clang at v3 on the owner's Zen 5 machine.

Error as a fraction of the hull's size, mean over 1,000 hulls with the worst below it; lower is better. The column header is the number of directions.

| kind | p 26 | m 26 | p 98 | m 98 | p 386 | m 386 | mean | box |
|---|---|---|---|---|---|---|---|---|
| 12 points in a cube | 0.071 | 0.022 | 0.054 | 0.006 | 0.052 | 0.002 | 0.090 | 0.130 |
| worst | 0.189 | 0.106 | 0.155 | 0.035 | 0.138 | 0.020 | 0.250 | 0.320 |
| 50 points in a ball | 0.050 | 0.020 | 0.025 | 0.005 | 0.019 | 0.002 | 0.071 | 0.074 |
| worst | 0.126 | 0.056 | 0.065 | 0.022 | 0.055 | 0.007 | 0.168 | 0.197 |
| 200 points on a sphere | 0.026 | 0.008 | 0.012 | 0.003 | 0.005 | 0.000 | 0.061 | 0.011 |
| worst | 0.068 | 0.024 | 0.034 | 0.008 | 0.014 | 0.001 | 0.167 | 0.041 |
| 30 points in a 6 × 2 × 0.6 box | 0.060 | 0.067 | 0.053 | 0.026 | 0.052 | 0.009 | 0.059 | 0.065 |
| worst | 0.181 | 0.702 | 0.155 | 0.177 | 0.147 | 0.050 | 0.266 | 0.188 |
| tetrahedron | 0.126 | 0.040 | 0.119 | 0.018 | 0.118 | 0.009 | 0.000 | 0.173 |
| worst | 0.312 | 0.942 | 0.290 | 0.889 | 0.286 | 0.810 | 0.000 | 0.385 |
| box with a corner cut off | 0.032 | 0.010 | 0.022 | 0.001 | 0.020 | 0.000 | 0.108 | 0.043 |
| worst | 0.088 | 0.055 | 0.061 | 0.016 | 0.054 | 0.009 | 0.144 | 0.186 |
| cone, a ring of 16 and an apex | 0.097 | 0.013 | 0.091 | 0.005 | 0.090 | 0.000 | 0.222 | 0.173 |
| worst | 0.231 | 0.136 | 0.224 | 0.055 | 0.204 | 0.015 | 0.255 | 0.331 |
| 40 points, 35 bunched in a corner | 0.089 | 0.026 | 0.077 | 0.007 | 0.076 | 0.002 | 0.572 | 0.147 |
| worst | 0.261 | 0.166 | 0.230 | 0.046 | 0.218 | 0.033 | 0.740 | 0.330 |

The mesh centroid fell back to p for tetrahedra in 172 of 1,000 hulls at 26 directions, 84 at 98 and 33 at 386; for the long box in 18 at 14 directions and 1 at 26; elsewhere only at 6 or 14 directions.

Cost for points in a ball: ns per call, the fastest of five passes over 200 point sets; lower is better.

| points | make_hull_data | 6 dirs | 14 dirs | 26 dirs | 98 dirs | 386 dirs |
|---|---|---|---|---|---|---|
| 8 | 1,094 | 64 | 138 | 249 | 936 | 3,695 |
| 16 | 2,762 | 102 | 228 | 424 | 1,586 | 6,398 |
| 50 | 8,369 | 289 | 660 | 1,216 | 4,644 | 18,460 |
| 200 | 25,358 | 1,164 | 2,662 | 5,015 | 18,890 | 74,711 |
| 1,000 | 89,637 | 6,013 | 13,689 | 25,394 | 95,586 | 379,384 |

### The outer polytope

Error as a fraction of the hull's size, mean over 1,000 hulls with the worst below it; lower is better. The column header is the number of directions.

| kind | o 26 | a 26 | o 98 | a 98 | o 386 | a 386 |
|---|---|---|---|---|---|---|
| 12 points in a cube | 0.041 | 0.025 | 0.019 | 0.010 | 0.009 | 0.005 |
| worst | 0.126 | 0.067 | 0.057 | 0.036 | 0.028 | 0.014 |
| 50 points in a ball | 0.021 | 0.017 | 0.009 | 0.006 | 0.004 | 0.002 |
| worst | 0.066 | 0.058 | 0.023 | 0.017 | 0.011 | 0.007 |
| 200 points on a sphere | 0.006 | 0.006 | 0.003 | 0.002 | 0.001 | 0.001 |
| worst | 0.018 | 0.021 | 0.008 | 0.007 | 0.004 | 0.002 |
| 30 points in a 6 × 2 × 0.6 box | 0.039 | 0.038 | 0.025 | 0.016 | 0.014 | 0.008 |
| worst | 0.129 | 0.327 | 0.096 | 0.079 | 0.076 | 0.030 |
| tetrahedron | 0.092 | 0.063 | 0.064 | 0.039 | 0.046 | 0.026 |
| worst | 0.262 | 0.514 | 0.226 | 0.497 | 0.225 | 0.427 |
| box with a corner cut off | 0.020 | 0.014 | 0.011 | 0.006 | 0.006 | 0.003 |
| worst | 0.063 | 0.041 | 0.030 | 0.017 | 0.023 | 0.012 |
| cone, a ring of 16 and an apex | 0.057 | 0.028 | 0.033 | 0.016 | 0.018 | 0.009 |
| worst | 0.174 | 0.087 | 0.120 | 0.049 | 0.077 | 0.038 |
| 40 points, 35 bunched in a corner | 0.063 | 0.037 | 0.035 | 0.018 | 0.019 | 0.010 |
| worst | 0.204 | 0.102 | 0.138 | 0.073 | 0.087 | 0.044 |

The gap between inner and outer is not a reliable error bound: the average lay within it of the exact centre in 44 to 100% of hulls, depending on kind and level.

Cost of the outer polytope, points in a ball: ns per call, the fastest of five passes over 200 point sets; lower is better. Inner alone / inner and outer together.

| points | make_hull_data | 26 dirs | 98 dirs |
|---|---|---|---|
| 8 | 1,061 | 247 / 75,483 | 926 / 621,419 |
| 50 | 8,288 | 1,216 / 84,877 | 4,688 / 1,031,585 |
| 1,000 | 88,299 | 25,084 / 104,918 | 94,753 / 1,306,769 |

The clipper is a first version: every plane is tested against every face, each face is a std::vector, the cut points are sorted with atan2 and deduplicated pairwise. Its cost says nothing yet about what a local clipper on fixed arrays would cost.

## What it shows

The Steiner point doesn't converge to the centre of mass. Support directions only ever hit vertices, never faces, so their average weights each vertex by its exterior angle, whatever the faces' areas. With more directions it settles at its own point, 0.3 to 12% of the hull's size from the centre on average and up to 31% (tetrahedra, cones and bunched points are the worst; points on a sphere, nearly symmetric, the best). Weighting the directions can't change that, since the bias is not sampling noise.

The mesh centroid does converge, because the triangulated support points are a polytope inscribed in the hull and their volume sees the faces: 1 to 7% of the size on average at 26 directions, 0.1 to 2.6% at 98, under 1% at 386. Its weakness is thin shapes whose vertices have narrow normal cones: a level that misses a vertex collapses the surface towards no volume and the ratio runs off, up to hundreds of times the size before the support-plane check. With the check it stays inside the hull, but slivers of tetrahedra are still off by up to 0.9 of their size at every level tried.

The cost is the support scans, the number of directions times the number of points, while Quickhull grows about as n log n. At 26 directions the estimate is 3.5 to 7 times cheaper than make_hull_data; at 98 directions only up to 1.8 times, and at 1,000 points it costs slightly more.

So neither inner estimate is clearly good enough to replace the exact centre on its own: the cheap levels are off by several percent, and the accurate levels cost about what Quickhull does.

The outer polytope converges more slowly than the inner mesh (2 to 6% at 98 directions against 0.1 to 2.6%) but never collapses: its worst case on tetrahedra is 0.23 of the size where the inner mesh's is 0.89. Their plain average is the best mean on every kind but the sphere, but its worst cases follow the inner mesh's failures, so a better combination would lean on the outer polytope where the inner one is unreliable (it fell back, or the two disagree by much). The clipper is far too slow as written, 75 to 1,300 µs; it needs a local version, where each plane cuts only the faces of nearby directions, before its cost can be judged.
