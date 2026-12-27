# Exploration: per-cell candidate lists for support and feature queries

A points-only hull (explorations/hull_points) answers support and feature queries by scanning every point, about 0.3 to 0.5 ns per point in SIMD. That grows with large hulls. This exploration stores, for each cell of the direction table, the points that can matter for directions in that cell. A query then scans one short list.

## Files

`main.cpp` uses the 192 triangles of the direction table's 98-direction level as cells: the 8 octants, each split in 6, each of those in 4. A cell's cap is the circle round its centre direction c that holds the triangle, up to 16.2 degrees in radius. For a cap radius alpha, a point p is listed unless some known support point s beats it over the whole cap:

```
max over d in the cap of ( p - s ).d  =  w.c cos alpha + |w - ( w.c ) c| sin alpha  <  0,    w = p - s
```

It is tested against the support points of the triangle's three corner directions. Those come from the 98 support scans that the centre estimate already does. Each cell holds two lists:

```
support  alpha = the cap's radius: a support query scans only its cell's list
feature  alpha = the radius + 25 degrees: every face whose normal is within 25 degrees of the
         query direction has all its points in the list, so the projection method on the list
         finds it exactly
```

A query finds its cell from the signs (the octant), then the better of 6, then of 4 point-in-triangle tests. Every support answer is compared with the full scan by its furthest distance. Every feature, on directions tilted up to 25 degrees from a face, is compared with the projection on all points.

## Running

```
python build.py explore hull-cells
```

```
python build.py explore hull-cells -Dcompiler=msvc
```

To smoke-run it, which takes well under a second, build it and pass "small".

## Results

2026-12-13, clang at v3 on the owner's Zen 5 machine, 20 point sets per kind and 500 directions per set. The cell lookup was always inside its cell's cap, and every support and feature answer matched the full scan.

List lengths: mean points per support list and per feature list, and all list entries over n (how many times each point is stored). n is the input points, v the hull's vertices.

| kind | n | v | support list | feature list | stored per point |
|---|---|---|---|---|---|
| box | 8 | 8 | 2.3 | 4.1 | 151 |
| 200 points in a cube | 200 | 42 | 5.3 | 38.4 | 42 |
| prism on a 64-gon | 128 | 128 | 18.9 | 58.8 | 117 |
| 50 points on a sphere | 50 | 50 | 4.5 | 18.6 | 89 |
| 200 points on a sphere | 200 | 200 | 12.6 | 70.5 | 80 |
| 1,000 points on a sphere | 1,000 | 1,000 | 56.5 | 350 | 78 |
| 5,000 points on a sphere | 5,000 | 5,000 | 275 | 1,747 | 78 |
| 1,000 points in a ball | 1,000 | 136 | 12.3 | 138 | 29 |
| 5,000 points in a ball | 5,000 | 310 | 37.2 | 591 | 24 |

Cost in ns, lower is better: creation per hull, then queries per call, mean. Support by the full SIMD scan against the cell's list (lookup included); features by the projection method (scalar, divide-free) on all points against the cell's feature list.

| kind | make_hull_data | cell lists | support: all | support: cell | feature: all | feature: cell |
|---|---|---|---|---|---|---|
| box | 2,700 | 119,665 | 14 | 52 | 161 | 169 |
| 200 points in a cube | 22,220 | 716,605 | 54 | 61 | 1,050 | 568 |
| prism on a 64-gon | 32,565 | 568,735 | 41 | 70 | 897 | 713 |
| 50 points on a sphere | 16,590 | 320,885 | 24 | 60 | 451 | 393 |
| 200 points on a sphere | 73,735 | 1,010,135 | 56 | 69 | 1,080 | 684 |
| 1,000 points on a sphere | 410,030 | 4,583,440 | 226 | 99 | 3,913 | 2,027 |
| 5,000 points on a sphere | 2,179,585 | 21,763,625 | 1,155 | 242 | 18,128 | 8,529 |
| 1,000 points in a ball | 99,705 | 2,372,490 | 228 | 72 | 3,918 | 992 |
| 5,000 points in a ball | 366,015 | 10,573,595 | 1,146 | 97 | 18,020 | 3,154 |

## What it shows

The lists are exact, but they shrink the work by a constant factor, not to a constant size. A cap holds a fixed share of the hull's vertices. On a sphere the support lists are about 5.5% of the points and the feature lists about 35%. The ideal for these caps is about 2% and 12%: the test against three known support points is conservative.

The feature lists stay long because of the 25 degrees they must cover. Any list that guarantees every face within 25 degrees has to hold every vertex whose normal cone reaches that far, a cap of about 41 degrees. So features from cell lists stay linear in the hull's vertices, about three times cheaper than the full projection.

Support from the cell list wins from about 1,000 points: 2.3 to 12 times faster there. Below 200 points it loses, because the cell lookup costs about 40 ns as written, with cross products computed per test.

Creation costs 5 to 45 times make_hull_data, and each point is stored 24 to 150 times. Both could come down, with hierarchical cells, a tighter test and fewer cells, but not by the orders of magnitude needed to make this cheap to create.

What features really need is the faces round the support vertex, and those are its neighbours on the hull. Vertex adjacency gives them in O(degree), about 6 for typical hulls, independent of n. It also gives support by hill climbing from a warm start, in close to constant time. Adjacency needs a hull at creation, though, which is what decision 0.12 avoids. The split that follows is that hulls made in an update step are mostly small, where a scan is cheap, while large hulls are mostly assets made once, where Quickhull's adjacency is affordable.
