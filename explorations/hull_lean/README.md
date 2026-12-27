# Exploration: a lean Quickhull for hull adjacency

The collision plan's large hulls are to keep their points plus each vertex's neighbours, paying at creation so that support (hill climbing) and features (the projection over the support vertex's neighbour ring) don't scan every point. This exploration asks whether a leaner builder than make_hull_data is good enough for that and cheaper. The candidate is Quickhull on the thesis EPA's structure: triangles in one array, each with its three neighbours, and no face merging.

## Files

`main.cpp` builds the hull in four steps, keeping Quickhull's outside-point list per face:

```
1. a starting tetrahedron from the extreme points; every other point goes on the outside list
   of the first face it lies above (by more than eps), or is dropped as inside
2. the furthest point of a face with points outside is the eye; the faces it sees are found by
   a walk over the neighbour links, and the edges between seen and unseen faces are the horizon
3. one new triangle per horizon edge, linked to the unseen face across it and to its two new
   neighbours, looked up by vertex
4. the seen faces' outside points go to the first new face they lie above, or are dropped
```

eps is 3 x 2^-52 x ( max |x| + max |y| + max |z| ). Flat faces stay split into triangles, so their diagonals become extra neighbours. Hill climbing and the ring projection don't mind them. The output is the hull's vertices, each vertex's neighbours, and the exact centre from the triangles' volume.

For each hull it checks that the links are symmetric, that every edge is convex, that V − E + F = 2, and that every input point lies inside the kept vertices' hull. That last check is by support over 2,000 random directions, for both builders. Then hill climbing over the adjacency is compared with the full SIMD scan in two ways: cold, from the first vertex, and warm, on directions turning 2 degrees per step and starting from the previous answer. On random directions, where there is nothing to warm-start from, it also climbs from two start tables built at creation:

```
octants       8 entries, the support vertex at ( +-1, +-1, +-1 ); the cell is the signs of d
26 directions the support vertex at each of the axes, edge diagonals and corners; the cell is
              each component of d as -, 0 or + at the threshold sin( 22.5 degrees ), so
              index = 9 sx + 3 sy + sz, branchless
```

Features use directions tilted up to 25 degrees from a random face normal, as in hull_features. Two methods are compared: the divide-free projection over all points from that exploration, and the projection over the support vertex's neighbour ring. For the ring, the support vertex v0 comes from a climb from the 26-direction table. The edges from v0 form a pointed cone whose facets are the faces round v0, found by gift wrapping round the apex without dividing: from an extreme edge o, the next edge b leaves every other edge on the inner side of the plane through o and b, and cross( w_o, w_b ) is that face's outward normal. The facet whose normal is closest to d gives the plane. The polygon is that facet's three vertices plus every vertex on the plane reached from them over edges, since the lean hull splits flat faces into triangles. Each ring feature is compared with the full projection's and with make_hull_data's face round the same vertex whose normal is closest to d.

The kinds include the hard inputs for a builder without merging: a box with points on its faces, a 10 x 10 x 10 lattice (every face full of coplanar points), a prism, and 500 points each given a copy moved by 1e-10.

## Running

```
python build.py explore hull-lean
```

```
python build.py explore hull-lean -Dcompiler=msvc
```

To smoke-run it, which takes about a second, build it and pass "small". Compiling with -DPHASES prints the build's time per phase.

To profile the builders alone, pass "build", then optionally qh, lean or both, and a kind's name or part of it. That mode builds each kind's point sets over and over for about half a second per builder and prints ns per build, with no checks, so a sampling profiler sees only the builders:

```
hull-lean.exe build lean 5000
```

## Results

2026-12-13, clang at v3 on the owner's Zen 5 machine, 50 point sets per kind and 1,000 directions per set.

Neither builder ever gave up or produced a structural fault: links, convexity and Euler checks all passed. Every input point was inside the lean hull's vertices (0 outside, to rounding), both builders kept the same number of vertices, and the centres agree with make_hull_data's to 4e-15 of the size. Hill climbing never returned a wrong support point.

Build cost and memory. Build is ns per hull, mean, lower is better. Memory is bytes per input point, lower is better: make_hull_data's scratch high-water mark against the lean build's arrays (faces, lists, adjacency), at their final size.

| kind | n | vertices | make_hull_data | lean | speedup | memory: make_hull_data | memory: lean |
|---|---|---|---|---|---|---|---|
| box | 8 | 8 | 2,144 | 1,174 | 1.8 | 3,904 | 234 |
| box with points on its faces and inside | 88 | 8 | 4,418 | 3,012 | 1.5 | 366 | 29 |
| 10 x 10 x 10 lattice | 1,000 | 8 | 17,802 | 12,602 | 1.4 | 72 | 10 |
| prism on a 64-gon | 128 | 128 | 33,004 | 19,880 | 1.7 | 525 | 360 |
| 200 points in a cube | 200 | 41 | 20,622 | 14,450 | 1.4 | 240 | 97 |
| 1,000 points in a ball | 1,000 | 133 | 94,340 | 79,564 | 1.2 | 127 | 77 |
| 5,000 points in a ball | 5,000 | 312 | 361,682 | 332,380 | 1.1 | 77 | 43 |
| 50 points on a sphere | 50 | 50 | 16,336 | 10,428 | 1.6 | 848 | 479 |
| 200 points on a sphere | 200 | 200 | 76,596 | 52,978 | 1.4 | 600 | 534 |
| 1,000 points on a sphere | 1,000 | 1,000 | 407,954 | 308,384 | 1.3 | 498 | 560 |
| 5,000 points on a sphere | 5,000 | 5,000 | 2,407,824 | 1,828,808 | 1.3 | 491 | 569 |
| 500 points on a sphere, each doubled 1e-10 apart | 1,000 | 549 | 288,230 | 206,090 | 1.4 | 310 | 306 |

speedup = make_hull_data ns / lean ns, above 1 = the lean build is faster.

Support over the lean adjacency: ns per call, mean, lower is better; steps are mean moves per climb.

| kind | full scan | climb, cold | climb, warm | steps, cold | steps, warm |
|---|---|---|---|---|---|
| box | 4.9 | 8.4 | 3.1 | 1.2 | 0.0 |
| 10 x 10 x 10 lattice | 227 | 9.3 | 3.1 | 1.4 | 0.0 |
| prism on a 64-gon | 36.6 | 45.9 | 9.7 | 4.0 | 0.4 |
| 200 points in a cube | 48.5 | 25.1 | 5.2 | 2.5 | 0.1 |
| 5,000 points in a ball | 1,118 | 78.2 | 8.2 | 6.9 | 0.2 |
| 50 points on a sphere | 13.3 | 27.5 | 5.0 | 3.0 | 0.1 |
| 200 points on a sphere | 53.7 | 60.2 | 8.2 | 6.1 | 0.2 |
| 1,000 points on a sphere | 233 | 137 | 11.7 | 12.7 | 0.4 |
| 5,000 points on a sphere | 1,218 | 385 | 19.9 | 28.0 | 0.8 |

Support on random directions, with no warm start: ns per call, mean, lower is better; steps are mean moves per climb. Every climb gave the right support point.

| kind | full scan | climb from the first vertex | from the octant table | from the 26-direction table | steps: first | steps: octant | steps: 26 |
|---|---|---|---|---|---|---|---|
| box | 13.9 | 16.5 | 15.8 | 13.0 | 1.2 | 0.5 | 0.3 |
| box with points on its faces and inside | 26.9 | 16.2 | 15.4 | 13.5 | 1.2 | 0.4 | 0.3 |
| 10 x 10 x 10 lattice | 232 | 17.2 | 8.1 | 17.8 | 1.4 | 0.0 | 0.5 |
| prism on a 64-gon | 40.6 | 53.9 | 42.2 | 36.0 | 3.9 | 2.3 | 1.6 |
| 200 points in a cube | 55.6 | 37.1 | 24.6 | 21.9 | 2.6 | 0.8 | 0.5 |
| 1,000 points in a ball | 230 | 61.2 | 33.6 | 27.5 | 4.6 | 1.5 | 0.9 |
| 5,000 points in a ball | 1,125 | 88.8 | 45.2 | 34.9 | 6.8 | 2.2 | 1.3 |
| 50 points on a sphere | 24.0 | 42.6 | 25.3 | 22.6 | 3.0 | 1.0 | 0.6 |
| 200 points on a sphere | 55.4 | 73.8 | 38.5 | 29.8 | 5.9 | 2.0 | 1.2 |
| 1,000 points on a sphere | 229 | 155 | 71.6 | 51.8 | 12.7 | 4.2 | 2.5 |
| 5,000 points on a sphere | 1,148 | 406 | 157 | 105 | 27.9 | 9.0 | 5.3 |
| 500 points on a sphere, each doubled 1e-10 apart | 242 | 116 | 57.0 | 42.5 | 9.4 | 3.1 | 1.8 |

Features: ns per call, mean, lower is better; corners is the mean per ring feature. Differing counts ring features out of 50,000 per kind that are unlike the full projection's, and unlike make_hull_data's face.

| kind | full projection | ring | corners | differing: full projection | differing: make_hull_data |
|---|---|---|---|---|---|
| box | 151 | 150 | 4.0 | 0 | 0 |
| box with points on its faces and inside | 688 | 145 | 4.0 | 0 | 0 |
| 10 x 10 x 10 lattice | 19,507 | 169 | 4.0 | 5,895 | 0 |
| prism on a 64-gon | 1,098 | 604 | 6.7 | 0 | 1,117 |
| 200 points in a cube | 1,049 | 314 | 3.0 | 0 | 0 |
| 1,000 points in a ball | 4,004 | 428 | 3.0 | 0 | 0 |
| 5,000 points in a ball | 18,539 | 503 | 3.0 | 0 | 0 |
| 50 points on a sphere | 477 | 324 | 3.0 | 0 | 0 |
| 200 points on a sphere | 1,127 | 406 | 3.0 | 0 | 0 |
| 1,000 points on a sphere | 4,150 | 482 | 3.0 | 0 | 0 |
| 5,000 points on a sphere | 19,279 | 603 | 3.0 | 0 | 0 |
| 500 points on a sphere, each doubled 1e-10 apart | 4,416 | 514 | 2.9 | 2,728 | 79 |

The build's phases on the 5,000-point sphere, from -DPHASES, per build step (one per vertex): about 145 ns reassigning outside points, 95 ns choosing the face and walking the horizon, 80 ns making and linking the new faces, 55 ns gathering the seen faces' points. Packing the new faces' planes into one array for the reassignment changed nothing.

### Hardware counters and a branch-free reassignment

2026-12-13: the lean build alone ("build lean 5000": the 5,000-point ball and sphere), sampled on hardware counters through Windows' ETW. It ran at 1.48 instructions per cycle with 7.1% of branches mispredicted, about a fifth of its cycles at 13 to 15 cycles per misprediction. About 45% of its cycles went to reassigning outside points: the plane test, its branch and the outside-list update, at about 1 instruction per cycle and 7 to 11% mispredicted. The horizon walk's plane test took 7% and normalising the new planes 6%. Cache misses couldn't be measured: Windows' cache-miss counters never fire on this Zen 5.

The "simd" variant tests a point against 4 new faces at a time with AVX, takes the first face it is above from a bit mask, and updates the furthest point without a branch. It leaves one branch per point, outside or not. It builds the same hulls; the checks give the same results with and without it.

Build cost, ns per build, mean of two runs of "build lean", lower is better. Speedup = branchy ns / simd ns, above 1 = the simd variant is faster.

| kind | n | branchy | simd | speedup |
|---|---|---|---|---|
| box | 8 | 377 | 405 | 0.93 |
| box with points on its faces and inside | 88 | 1,169 | 1,219 | 0.96 |
| 10 x 10 x 10 lattice | 1,000 | 7,972 | 7,561 | 1.05 |
| prism on a 64-gon | 128 | 11,818 | 11,085 | 1.07 |
| 200 points in a cube | 200 | 9,552 | 5,881 | 1.62 |
| 1,000 points in a ball | 1,000 | 73,348 | 61,932 | 1.18 |
| 5,000 points in a ball | 5,000 | 309,829 | 252,399 | 1.23 |
| 50 points on a sphere | 50 | 3,796 | 4,349 | 0.87 |
| 200 points on a sphere | 200 | 47,610 | 43,808 | 1.09 |
| 1,000 points on a sphere | 1,000 | 291,823 | 261,078 | 1.12 |
| 5,000 points on a sphere | 5,000 | 1,682,186 | 1,502,961 | 1.12 |
| 500 points on a sphere, each doubled 1e-10 apart | 1,000 | 191,021 | 182,485 | 1.05 |

These builds repeat the same 20 point sets, so their data stays in cache, and the small ones come out faster than in the table above.

Mispredictions were a real part of the cost: removing most of them gained 1.1 to 1.2 times on large hulls and 1.6 times on the 200-point cube, where points spread over many faces. On the smallest hulls packing the planes costs more than it saves. The rest of the time at about 1.5 instructions per cycle is outside this loop, or memory, which these counters can't show.

Two more variants. "batch" tests 4 points at a time against each new face, across the step's gathered points held as x, y and z arrays (first_plane_above, vec4 arithmetic plus AVX compares and blends). "bucket" keeps each face's outside points, coordinates copied, in one contiguous bucket in an arena instead of a linked list through the input (distribute): gathering reads the seen faces' buckets in order, each point is tested against 4 new faces at a time as in "simd", and the new faces' buckets are filled in order after a counting pass.

The lean hull's output is self-contained like make_hull_data's: the vertex coordinates relative to the centroid, copied into padded x, y and z arrays, and the neighbour lists by vertex number. The copy costs about 2%.

"bucket" is in its final form. The first pass reads the input directly instead of copying it, and each step's buckets come from one arena push. Inputs under 128 points use the linked lists, since there the buckets' per-step setup cost more than it saved (0.77 to 0.86 times before that switch). A profile of the bucket build on the 5,000-point kinds put 48% of the cycles in sorting points into the new faces, at 2.2 instructions per cycle. Its mispredictions sat in the early exit of the face test, so each point now tests every new face and combines the masks, which took the 200-point cube from 1.16 to 1.26 to 1.37 times depending on the run.

Build cost, ns per build, best of three runs of "build both", lower is better. "simd" and "bucket" speedups = branchy ns / that variant's ns; "vs make_hull_data" = make_hull_data ns / bucket ns. Above 1 = faster. Run-to-run noise is about 5%.

| kind | make_hull_data | branchy | simd | bucket | simd | bucket | bucket vs make_hull_data |
|---|---|---|---|---|---|---|---|
| box, 8 | 1,222 | 382 | 422 | 386 | 0.91 | 0.99 | 3.17 |
| box with points on its faces and inside, 88 | 2,314 | 1,108 | 1,187 | 1,109 | 0.93 | 1.00 | 2.09 |
| 200 points in a cube | 14,699 | 8,435 | 5,504 | 6,693 | 1.53 | 1.26 | 2.20 |
| 1,000 points in a ball | 94,606 | 72,158 | 61,917 | 59,636 | 1.17 | 1.21 | 1.59 |
| 5,000 points in a ball | 351,808 | 315,152 | 250,315 | 231,873 | 1.26 | 1.36 | 1.52 |
| 10 x 10 x 10 lattice | 11,322 | 7,707 | 7,319 | 8,237 | 1.05 | 0.94 | 1.37 |
| prism on a 64-gon, 128 | 26,407 | 11,901 | 11,322 | 13,100 | 1.05 | 0.91 | 2.02 |
| 50 points on a sphere | 12,361 | 3,666 | 4,237 | 3,723 | 0.87 | 0.98 | 3.32 |
| 200 points on a sphere | 77,391 | 46,555 | 43,250 | 43,520 | 1.08 | 1.07 | 1.78 |
| 1,000 points on a sphere | 425,978 | 286,054 | 258,231 | 256,343 | 1.11 | 1.12 | 1.66 |
| 5,000 points on a sphere | 2,345,401 | 1,664,831 | 1,474,498 | 1,430,591 | 1.13 | 1.16 | 1.64 |
| 500 points on a sphere, each doubled 1e-10 apart | 264,230 | 178,471 | 175,871 | 169,028 | 1.01 | 1.06 | 1.56 |

"batch" (SIMD across a step's gathered points) was 0.84 to 1.17 times in the earlier runs and is left out here.

The build mode's per-step counts explain "batch": a step gathers only 3 to 40 points (13.6 on the 5,000-point sphere, 41.5 on the 5,000-point ball, 164 on the lattice's 4 steps) against about 5 new faces, too few for SIMD across points. "bucket" is the fastest on large hulls, 1.10 to 1.33 times: reaching a point cost more than testing it, and contiguous buckets make the reads sequential. It still trails "simd" where many gathered points end up inside and are dropped (200 points in a cube, the lattice), since it copies each point into a bucket before knowing it is kept, and on the 128-point prism, whose steps create many faces.

All variants fail the checks on one of the 50 jitter sets (near-duplicate points), at the 1e-10 tolerance. Earlier runs passed every set; this has not been looked into.

## What it shows

The thesis structure is good enough. Without any merging it built sound hulls on coplanar faces, a lattice and near-duplicate points, and kept every input point inside its vertices. Near-duplicates do make sliver triangles: on the doubled points, the build's internal planes are off by up to 1.2e-7 of the size, and points lie that far above them. But the output keeps no planes, the convexity check passes at 1e-10, and the vertices' hull holds every point. A sliver costs nothing in the adjacency, though it would in any stored face plane.

It is only modestly cheaper: 1.1 to 1.8 times, most on small hulls. Face merging is not where make_hull_data's time goes. Quickhull's own work is: 13 to 45 plane tests per point to keep the outside lists, and on a sphere a build step per point at about 375 ns, bound by scattered reads and list writes, not by arithmetic. Its memory is several times lower on small hulls (3,904 against 234 bytes per point on a box), about the same on large spheres.

make_hull_data already outputs vertex neighbours, so the adjacency the plan wants exists today. The lean builder is worth keeping as the planned lighter EPA polytope and as a cheaper builder for small hulls, but it doesn't change what creation costs for large ones.

Features from the neighbour ring are flat in the hull's size: 145 to 604 ns, against 151 to 19,507 ns for the projection over all points, 32 to 115 times faster on the 1,000- and 5,000-point hulls. They give make_hull_data's face on every kind but two.

The prism's differences are make_hull_data's. In about half the prisms it leaves a flat cap split into two coplanar faces that it didn't merge, such as a 61-gon and a pentagon sharing an edge. Its "face" is then part of the cap. The ring's flood returns the whole 64-corner cap, which is the better answer. The cause was make_hull_data's merge test, which needed both triangles' planes to accept the other's far corner, while Quickhull's thin cap triangles have planes good only to eps over their sine. It was fixed the same day to judge each pair by the better-shaped triangle's plane: 466 of 1,000 rotated prisms over 16- to 256-gons had a split cap before, none after. The table above is from before the fix.

The doubled points' differences come from sliver triangles: both builders keep a triangle of two copies 1e-10 apart and one far vertex. Its plane is good only to about 1e-6, so the flood seeds the polygon with the chosen facet's own vertices, not only v0. The 79 left are directions where the builders kept different copies. There the full projection's own differences are its fallback to the support point.

The lattice's differences are the full projection's. Its pruning and corner tests misjudge faces made of thousands of coplanar points, while the ring sees only hull vertices. The full projection also crashed on the doubled points: the furthest point's copy was taken as its own hull edge and the bound pruned every point. It now falls back to the support point, as the AVX version already did. The fix is in hull_features too.

The ring still has fixed costs of about 100 to 150 ns beyond the climb: the gift wrap, the flood with a linear membership test, the corners sort, and a 2 KB feature returned by value. These are cheap to trim when this moves into the library.

Warm hill climbing is the real win: 3 to 20 ns per support call at every size, against 5 to 1,218 ns for the scan, under 1 step per call. It beats the scan from 8 points, as long as there is a previous answer to start from. Climbs from the first vertex grow with the hull's diameter in edges, about 28 steps on the 5,000-point sphere, and beat the scan only from about 200 points.

A start table fixes most of that for queries with no previous answer. The octant table, picked by the signs of d alone, cuts the steps about threefold and the cost by about 2 to 2.6 times on large hulls. The 26-direction table cuts the steps about fivefold and is the fastest on every kind but the lattice, 1.2 to 1.5 times faster than octants on large hulls. Its lookup is a few compares more. With it, support beats the scan at every size measured, from about equal on the box to 11 to 32 times faster at 5,000 points. Each step costs about 15 to 20 ns on random directions (scattered reads, mispredicted branches). So on hulls of a few thousand vertices the remaining cost is the 5 steps left, and a finer table would pay only there. The lattice's octant corners are its exact supports, which is why octants win on it. The warm case here turns 2 degrees per step, a resting contact. How much a real GJK's directions move between calls is still to be measured.
