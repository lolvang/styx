# Exploration: a hull kept as its points only

Decision 0.12 of the collision plan says a hull shape starts as its points only, with no Quickhull and no faces, and gains more only when a need forces it, whether for a correct answer or for speed. This exploration measures what that costs. It looks at the cost of creating the hull, of a support call and of a contact() query, and it checks that the answers stay the same.

## Files

`main.cpp` makes 200 point sets of each of six kinds and builds three hulls of each:

```
quickhull  make_hull_data: the hull's vertices, faces and exact centre
all        every input point, copied into the padded x, y, z arrays, no faces
filtered   the input points less those the filter proves interior, no faces
```

The filter is an Akl-Toussaint filter in 3D. It takes the support points over the first levels of the direction table from explorations/hull_centre (14 or 26 directions) and their plain average as a centre. For each triangle of the table's triangulation it forms the tetrahedron of the centre and that triangle's three support points. A point strictly inside one of these tetrahedra lies strictly inside the hull of four of the points, so it is never a vertex and never a support point. Dropping it changes no support answer, even where the triangulated support points fold over.

Every hull is centred on Quickhull's exact centre, so all three describe the same shape. Support calls are compared by their furthest distance in 512 random directions, and contact() by its distance on 200 pairs placed near touching.

A points-only hull is a hull_data with only the vertex arrays filled and no faces. The library already handles that: the manifold falls back to the support point, and the debug mesh samples the support function.

## Running

```
python build.py explore hull-points
```

```
python build.py explore hull-points -Dcompiler=msvc
```

To smoke-run it, which takes well under a second, build it and pass "small".

## Results

2026-12-13, clang at v3 on the owner's Zen 5 machine. No support call gave a different furthest distance than Quickhull's hull, and every contact() distance was bit-identical to Quickhull's.

Point counts, mean over 200 sets: n input points, v the Quickhull hull's vertices, and the points left by the filter over 14 and 26 directions. Creation in ns per hull, mean; lower is better. "all" is only the copy.

| kind | n | v | filter 14 | filter 26 | make_hull_data | all | filter 14 | filter 26 |
|---|---|---|---|---|---|---|---|---|
| 12 points in a cube | 12 | 9.9 | 10.5 | 10.1 | 2,681 | 81 | 1,623 | 1,893 |
| 50 points in a ball | 50 | 26.2 | 33.4 | 28.3 | 9,437 | 331 | 7,600 | 9,520 |
| 1,000 points in a ball | 1,000 | 135.8 | 499.9 | 296.0 | 96,421 | 5,412 | 89,883 | 130,253 |
| 200 points on a sphere | 200 | 200 | 200 | 200 | 73,183 | 343 | 26,559 | 40,356 |
| 200 points in a cube | 200 | 41.0 | 119.0 | 59.9 | 20,769 | 215 | 22,408 | 26,786 |
| a box and 500 points inside | 508 | 8 | 54.6 | 8 | 6,670 | 2,500 | 11,348 | 16,320 |

Support in ns per call, mean over 512 directions and 200 sets; contact() in ns per query, mean over 200 pairs and 200 sets. Lower is better.

| kind | support: quickhull | all | filter 14 | filter 26 | contact: quickhull | all | filter 14 | filter 26 |
|---|---|---|---|---|---|---|---|---|
| 12 points in a cube | 14.9 | 14.6 | 9.5 | 6.1 | 607 | 589 | 529 | 474 |
| 50 points in a ball | 19.1 | 23.7 | 20.5 | 18.3 | 903 | 952 | 889 | 860 |
| 1,000 points in a ball | 41.9 | 230.0 | 120.4 | 77.1 | 2,965 | 7,687 | 4,836 | 3,724 |
| 200 points on a sphere | 54.8 | 54.8 | 54.8 | 54.8 | 3,958 | 3,885 | 3,805 | 3,781 |
| 200 points in a cube | 22.0 | 55.2 | 37.3 | 25.9 | 2,323 | 3,193 | 2,685 | 2,341 |
| a box and 500 points inside | 5.1 | 81.1 | 22.1 | 4.1 | 523 | 1,151 | 561 | 476 |

## What it shows

Kept as its points, a hull costs only a copy to create, 3 to 210 times less than make_hull_data (the copy's vectors are allocated each time here), and its support and contact() answers are exactly the same. The support scan is linear, about 0.2 ns per point at v3, so the only price is the interior points it scans for nothing. When the points are the hull's vertices, as on the sphere or for the cut-off pieces of a mesh, the price is nothing: the queries cost the same as on Quickhull's hull. When most points are inside (1,000 in a ball, a box with a cluster inside), support costs 2.5 to 16 times as much and contact() 1.4 to 2.6 times.

The filter brings most of that back. Over 26 directions it leaves a box with points inside with exactly its 8 corners, and the 1,000-point ball with about twice its hull's vertices. The queries then cost within 26% of what they cost on Quickhull's hull, and sometimes less. As written it costs as much as Quickhull, though, because it tests every point against every tetrahedron, 48 of them at 26 directions. A point's tetrahedron can be found from its direction from the centre, so a filter with one lookup and four plane tests per point should cost about the 26 support scans it already does. That is a few µs at 200 points against Quickhull's 20 to 70.

The unexplained detail is the filtered small cube, whose support is faster than Quickhull's with the same number of points (6.1 against 14.9 ns). The likely cause is the order of the vertices, which decides how soon the second pass of the support scan finds the winner.

So nothing that needs points alone is blocked. Which hull_data users remain is a separate question: the manifold's faces (next, cone-sampled features), the exact centre (explorations/hull_centre), and the tests' edge checks.
