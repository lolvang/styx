# Exploration: hull manifold features from the support function

Today the manifold takes a hull's feature from make_hull_data's faces: the face whose normal is closest to the contact normal. A hull kept as its points only (decision 0.12, explorations/hull_points) has no faces, so this exploration finds the face from the points and the support function, and compares it with the exact face.

## Files

`main.cpp` makes 200 point sets of each of seven kinds. For each set it takes 200 directions, either random or a face's normal tilted at random by up to 25 degrees (a resting contact), and finds the feature three ways:

```
exact      make_hull_data's face whose normal is closest to the direction
sampled    the cone method: support calls on a cone round the direction, gaps refined
projected  one scan: the points projected from the support vertex, then a 2D hull
```

**The cone method** follows the thesis's idea but checks faces exactly. It takes the support vertex v0 and the support points over 8 directions on a 30-degree cone round the direction, ordered round it. For each neighbouring pair a, b, the plane through v0, a and b is a face of the hull exactly when the support in its normal reaches no further than the plane. When the support reaches further, the new point goes into the ring and the gap is checked again. The closest face found is gathered with one scan of the points.

**The projection method** uses no sampling. Every point p is projected from v0 onto the plane one unit below it along the direction d:

```
w = p - v0
q = ( dot( w, u ), dot( w, v ) ) / -dot( w, d )        (u, v, d an orthonormal frame)
```

The tangent cone of the hull at v0 becomes the 2D convex hull of the q, and each of its edges is one of the faces round v0. An edge line a x + b y = c, with the origin inside so c > 0, is the face whose normal is (a, b, c) in the frame, so the face closest to d is the edge furthest from the origin. Its points are gathered with one scan and cornered by a 2D hull.

**Pruning** makes the 2D hull cheap. The furthest q is a hull vertex, and two gift-wrapping passes give its two hull edges, the further of which sets a lower bound L on the best edge's distance. An edge at distance L or more has both ends at |q| ≥ L, so only those points go into the 2D hull's sort. The pruned and unpruned results were identical in every case.

Both methods find the closest face among the faces round v0, which are the corners of v0's cell in the hull's normal map, the cell the direction lies in. The globally closest face is nearly always one of them, and the tables count when it isn't.

**The divide-free version** (`fast_feature`) does the same without a division per point. With w = p - v0 and z = -w.d > 0, every test on a projected point becomes a test on w:

```
|q|^2 >= L^2               lateral^2 >= L^2 z^2,  lateral^2 = |w|^2 - z^2
a turn of three q          the sign of minus the triple product of their w
x_a < x_b in the sort      ( w_a.u ) z_b < ( w_b.u ) z_a
an edge's face             m = cross( w_a, w_b ), compared by ( m.d )^2 / |m|^2
```

Because the 2D hull runs counter-clockwise, cross(w_a, w_b) already points out of the hull, so no third point is needed to orient it. An early version tested a third point and failed when only two points survived the pruning. The face's points come from the kept points, which hold them all, so there is no second scan over every point.

**The AVX version** (`simd_feature`) runs the passes over every point 4 at a time, straight from the hull's x, y, z arrays, with intrinsics, since styx's vec4 has no compare or select. Pass 1 stores z and lateral² and keeps the furthest projection per lane. Pass 2 runs both gift-wrap sides at once. Each lane keeps its own candidate, and the four lane winners are reduced at the end; that is valid because the furthest point is a hull vertex, so "most clockwise round it" orders the points. Pass 2 shares one cross product per point between the two sides, since w.(wf × a) = −a.(wf × w). Pass 3 is the prune, a compare and a movemask. The furthest point and its copies are masked out of pass 2. Without that mask, a lane took the furthest point itself on a rounding error of 1e-17, never moved again, and gave a bound that pruned every point.

## Running

```
python build.py explore hull-features
```

```
python build.py explore hull-features -Dcompiler=msvc
```

To smoke-run it, which takes well under a second, build it and pass "small".

## Results

2026-12-13, clang at v3 on the owner's Zen 5 machine, 40,000 directions per row.

Counts of directions: same, the method's face is the exact one (normal and corners); other, a different face; point, no face found.

| kind | directions | cone: same | other | point | projected: same | other |
|---|---|---|---|---|---|---|
| 12 points in a cube | random | 23,021 | 1,996 | 14,983 | 39,750 | 250 |
| | tilted | 35,844 | 3,230 | 926 | 39,833 | 167 |
| 50 points in a ball | random | 30,195 | 7,281 | 2,524 | 39,729 | 271 |
| | tilted | 28,143 | 9,882 | 1,975 | 39,780 | 220 |
| 200 points on a sphere | random | 2,395 | 20,307 | 17,298 | 39,809 | 191 |
| | tilted | 1,934 | 19,031 | 19,035 | 39,810 | 190 |
| box | random | 20,116 | 0 | 19,884 | 40,000 | 0 |
| | tilted | 40,000 | 0 | 0 | 40,000 | 0 |
| box with points on its faces and inside | random | 20,173 | 0 | 19,827 | 40,000 | 0 |
| | tilted | 40,000 | 0 | 0 | 40,000 | 0 |
| prism on a 16-gon | random | 30,840 | 9,160 | 0 | 39,475 | 525 |
| | tilted | 39,623 | 377 | 0 | 39,623 | 377 |
| box with a corner cut off | random | 22,180 | 999 | 16,821 | 39,305 | 695 |
| | tilted | 39,735 | 260 | 5 | 39,781 | 219 |

The projection never returned a point. Every prism "other" is the same face, within 1e-6 rad of the exact normal: Quickhull fits a merged face's normal, while the projection takes the plane through three points. Every other "other" is a face round v0 when the closest face lies elsewhere. On tilted directions that is 0.4 to 0.6% of the random hulls, and the closest face was then up to 0.38 rad (22 degrees) nearer to the direction.

Cost in ns per feature, mean; lower is better. The cone method's support calls per feature are in the last column.

| kind | exact | cone | projected | projected, pruned | points kept by the pruning | cone: support calls |
|---|---|---|---|---|---|---|
| 12 points in a cube | 103 | 619 | 348 | 289 | 28% | 11.9 |
| 50 points in a ball | 118 | 1,084 | 1,628 | 610 | 7% | 14.6 |
| 200 points on a sphere | 281 | 4,353 | 7,693 | 1,712 | 2% | 36.5 |
| box | 100 | 530 | 236 | 221 | 50% | 11.9 |
| box with points on its faces and inside | 99 | 761 | 2,997 | 1,026 | 13% | 11.9 |
| prism on a 16-gon | 120 | 960 | 880 | 532 | 19% | 15.0 |
| box with a corner cut off | 106 | 597 | 299 | 264 | 45% | 12.3 |

These are the tilted rows; the random rows cost about the same.

### The divide-free version

Cost in ns per feature on tilted directions, mean; lower is better. Divide-free and pruned gave the same face in every direction but one (on the sphere).

| kind | pruned projection | divide-free |
|---|---|---|
| 12 points in a cube | 288 | 264 |
| 50 points in a ball | 610 | 493 |
| 200 points on a sphere | 1,714 | 1,180 |
| box | 221 | 209 |
| box with points on its faces and inside | 1,037 | 831 |
| prism on a 16-gon | 546 | 496 |
| box with a corner cut off | 272 | 250 |

Where the time goes: ns per feature with the function cut off after each stage, cumulative, 100 sets of 200 tilted directions. Neighbouring columns differ by less than the noise (about 40 ns) where a stage costs little.

| kind | support | pass | bound | hull | face | all |
|---|---|---|---|---|---|---|
| 12 points in a cube | 16 | 58 | 105 | 97 | 97 | 181 |
| 50 points in a ball | 27 | 136 | 270 | 237 | 233 | 323 |
| 200 points on a sphere | 61 | 416 | 940 | 900 | 883 | 982 |
| box | 17 | 45 | 74 | 83 | 85 | 190 |
| box with points on its faces and inside | 28 | 181 | 400 | 529 | 487 | 623 |
| prism on a 16-gon | 23 | 99 | 200 | 214 | 198 | 314 |
| box with a corner cut off | 17 | 50 | 85 | 95 | 96 | 190 |

The stages: support, v0 by the SIMD support scan; pass, w, z and the furthest projection for every point; bound, the two gift-wrap passes and the prune; hull, the sort and 2D hull of the kept points; face, the closest edge; all, with the gather from the kept points and the corners.

### The AVX version

The corners step moved to fixed arrays at the same time, which took about 40 ns off every method, the exact lookup included. Cost in ns per feature on tilted directions, mean; lower is better. AVX gave the same face as the divide-free version in every direction.

| kind | exact lookup | divide-free | AVX |
|---|---|---|---|
| 12 points in a cube | 57 | 224 | 196 |
| 50 points in a ball | 77 | 450 | 295 |
| 200 points on a sphere | 240 | 1,130 | 564 |
| box | 57 | 163 | 174 |
| box with points on its faces and inside | 60 | 788 | 600 |
| prism on a 16-gon | 76 | 446 | 338 |
| box with a corner cut off | 62 | 216 | 208 |

The AVX version by stage: ns per feature, cumulative, as above.

| kind | support | pass | bound | hull | face | all |
|---|---|---|---|---|---|---|
| 12 points in a cube | 17 | 24 | 94 | 104 | 108 | 145 |
| 50 points in a ball | 27 | 51 | 169 | 171 | 170 | 206 |
| 200 points on a sphere | 60 | 158 | 415 | 419 | 418 | 453 |
| box | 16 | 21 | 76 | 97 | 98 | 142 |
| box with points on its faces and inside | 27 | 68 | 216 | 354 | 300 | 379 |
| prism on a 16-gon | 23 | 36 | 132 | 177 | 165 | 220 |
| box with a corner cut off | 17 | 24 | 86 | 111 | 112 | 158 |

## What it shows

The cone method is not good enough. It finds the exact face on boxes and prisms tilted within 25 degrees, but on random hulls it often finds no face or the wrong one. On the sphere it finds the exact face in under 6% of directions. A 30-degree cone with 8 samples either stays inside v0's cell of the normal map, so every sample returns v0, or it jumps past v0's neighbours. Its support calls also grow with the vertex's degree, to 36 scans on the sphere.

The projection finds every face round v0 exactly, with no sampling and no tolerance on angles, and returns the closest of them. It matches the exact face in 98.3 to 100% of directions, and in every direction when the shape has large faces (boxes, prisms, cut boxes on tilted directions). The misses are faces round the support vertex when the closest face lies one cell further away.

Pruning makes it close to linear: one projection pass, two gift-wrap passes, then a sort of only 2 to 50% of the points. It costs 0.2 to 1.7 µs per feature, 2 to 6 times the exact lookup on stored faces, which is a scan of the face normals. That has to be weighed against Quickhull's creation cost: 20 to 70 µs at these sizes buys about 0.1 to 1.5 µs back per feature query.

Dropping the division saved 5 to 30%; it was never the main cost. The scalar passes over every point are: the first pass (w, z, the furthest projection) costs about 1.8 ns per point and the two gift-wrap passes about 2.6, against the SIMD support scan's 0.3. The sort and 2D hull of the kept points cost nothing measurable. On small hulls a fixed 100 ns or so goes to the corners step, which allocates two std::vectors per call. The next polish is therefore SIMD passes over the hull's x, y, z arrays, fewer of them (the bound folded into the first pass, or a looser one-pass bound), and a corners step on fixed arrays. If the per-point cost comes down to the support scan's, the sphere would take about 200 ns.

In AVX, pass 1 costs about 0.5 ns per point. The bound stage is now the largest: about 1.3 ns per point on the sphere, plus a fixed 50 to 60 ns even on 8 points. Each lane's gift-wrap candidate is a loop-carried dependency (a blend, a dot product and a compare, about 17 cycles per 4 points), so the pass runs at that latency, not at the arithmetic's throughput. The next step is two to four independent candidate sets per pass, reduced at the end, and likewise for the furthest point in pass 1. After that, the fixed costs on small hulls (reductions, the prune's mask extraction, the corners step) are the remaining overhead against the exact lookup.

Open: whether the misses matter for the manifold. Within 25 degrees they are rare (about 0.5% of random hulls, none on large-faced shapes), and the face found is a real face of the hull. A step to the neighbouring cell could remove them if needed.
