# Exploration: the size limit for the climbing hull support

Collision plan decision 0.13 makes a hull's support climb along its edges from a 26-direction start table once the hull has enough vertices, and scan every vertex below that. This exploration sets the limit, hull_climb_vertices in src/geometric/shape.h, by timing the library's own scan and climb on make_hull_data's hulls.

## Files

`main.cpp` builds three kinds at sizes from 32 to 1,024 target vertices, 20 hulls each:

```
sphere  points on a sphere: every point a vertex
prism   a prism on an n-gon: the caps are merged polygons whose vertices are linked only
        along the rim, so a climb crosses a cap one rim vertex per step (the worst case)
cube    a cube filled with points, the count chosen for about the target number of
        vertices (it saturates near 220)
```

On 20,000 random unit directions per hull, it runs the library's scan (helpers::hull_scan) and its climb (helpers::hull_climb) from the table entry (helpers::hull_start_cell). The table is the one make_hull_data fills, for every hull. Every climb is checked against the scan. All storage is arenas.

After that it times what sets the limit: gjk_epa_contact between distinct hulls, where each support waits on the last. For spheres, ellipsoids (y scaled by 0.6, z by 0.35) and prisms from 32 to 1,536 points it builds 32 hulls of each, double and float, and runs 2,048 queries between random pairs at random rotations and offsets of 1 to 2.4, some apart and some overlapping, the best of 5. Every query runs on the hulls as built, which climb, and on copies without their neighbour lists, which scan. A float copy that scans runs twice more: as built, whose scan is the fp32 filtered one from the level's threshold (extremes_level::filtered_from), and with its bound set to 0, which makes it fall back to the widened scan at every size. The exploration defines STYX_HULL_CLIMB_VERTICES as 2, so every solid hull climbs whatever the level's limit.

programs.json runs it at every level, each built for its oldest CPU.

## Running

```
python build.py explore hull-climb
```

```
python build.py explore hull-climb -Dcompiler=msvc
```

To smoke-run it, which takes a few seconds, build it and pass "small".

## Results

2026-12-13, clang at v3 on the owner's Zen 5 machine. Every climb reached the scan's distance.

Support cost, ns per call, mean, lower is better. Ratio = scan ns / climb ns, above 1 = the climb is faster. Steps are mean moves per climb.

| kind | vertices | scan | climb | ratio | steps |
|---|---|---|---|---|---|
| sphere | 32 | 20.0 | 22.1 | 0.90 | 0.5 |
| sphere | 64 | 25.1 | 25.0 | 1.00 | 0.7 |
| sphere | 96 | 32.0 | 26.4 | 1.21 | 0.8 |
| sphere | 128 | 38.6 | 27.4 | 1.41 | 1.0 |
| sphere | 160 | 45.5 | 28.6 | 1.59 | 1.1 |
| sphere | 200 | 54.3 | 30.2 | 1.80 | 1.2 |
| sphere | 256 | 66.4 | 32.2 | 2.06 | 1.3 |
| sphere | 384 | 94.9 | 36.1 | 2.63 | 1.6 |
| sphere | 512 | 123 | 39.2 | 3.13 | 1.8 |
| sphere | 1,024 | 235 | 49.4 | 4.76 | 2.5 |
| prism | 32 | 19.5 | 15.6 | 1.25 | 0.8 |
| prism | 64 | 24.9 | 23.3 | 1.07 | 1.5 |
| prism | 96 | 31.4 | 31.7 | 0.99 | 2.2 |
| prism | 128 | 37.9 | 38.3 | 0.99 | 2.9 |
| prism | 160 | 44.8 | 43.9 | 1.02 | 3.6 |
| prism | 200 | 52.9 | 50.2 | 1.05 | 4.5 |
| prism | 256 | 64.6 | 58.7 | 1.10 | 5.7 |
| prism | 384 | 91.6 | 78.6 | 1.17 | 8.5 |
| prism | 512 | 119 | 97.9 | 1.21 | 11.3 |
| prism | 1,024 | 249 | 180 | 1.39 | 22.6 |
| cube | 63 | 25.2 | 27.1 | 0.93 | 0.8 |
| cube | 94 | 32.0 | 30.0 | 1.07 | 1.1 |
| cube | 123 | 39.2 | 31.9 | 1.23 | 1.3 |
| cube | 138 | 42.6 | 32.5 | 1.31 | 1.3 |
| cube | 151 | 43.6 | 32.7 | 1.33 | 1.4 |
| cube | 167 | 48.1 | 34.3 | 1.40 | 1.5 |
| cube | 184 | 61.0 | 36.5 | 1.67 | 1.6 |
| cube | 218 | 62.9 | 38.8 | 1.62 | 1.7 |

## What it shows

On curved or irregular hulls the climb wins from about 64 to 96 vertices, and by 1.4 times at 128. On the prism it only breaks even from 96 to 160 vertices and wins from 200. Its caps make the climb walk the rim, which takes 4.5 steps at 200 vertices and 22.6 at 1,024.

The limit is set where the choice is better on average, not where it never loses (owner 2026-12-13): a few prism-like outliers shouldn't cost every other hull its gain. Averaged over the three kinds, the speedup is about 1.00 at 64 vertices, 1.09 at 96 and 1.22 at 128, so hull_climb_vertices is 96. From there the prism breaks even until about 200 vertices while curved and irregular hulls gain 1.1 to 1.4 times. The directions real queries pass were harder than random ones in explorations/hull_warm, where the prism took about twice the steps, so the prism-like case may lose a little there. Triangulated caps, whose diagonals cross a cap in a few steps, would remove that case.

## Later: the limit moved to 512, then per level

On 2026-12-14 the limit was timed again, this time with each support call waiting on the last answer, as in a GJK query, and on distinct hulls with a new random direction each call. This exploration runs the same 20 hulls over and over, and nothing waits on its answers, so the CPU overlaps the calls and learns the climb's branches.

Under those conditions the climb pays much later. Each step costs about 30 ns at v4: the move is a branch the CPU mispredicts, and the next vertex's loads can't start until it is resolved. The scan has a fixed trip count and never stalls that way. In gjk_epa_contact between distinct hulls, the climb pays at v4 from about 400 vertices on spheres and ellipsoids, but on prisms it still loses past 1,000. At v2 it pays on average from about 200. The limit is now 512, between the two.

A finer start table would cut the steps: with a cube map of 6 x 8 x 8 cells, the climb beat the scan from about 200 vertices, prisms included.

---

### Per level, after the simplification

On 2026-12-15, after make_hull_data started merging faces within a tolerance, the climb got slower. To stay exact on a merged face, whose corners lie up to the tolerance off one plane, it checked the corners of every polygon face round where it stopped, including exactly flat faces, such as a prism's 64-corner caps. At v4 that made a contact query on a 1,024-point prism 61,967 ns instead of 7,923 ns for the scan, so the scan won everywhere.

The lean hull now lists only its bent faces, those whose corners lie further apart along the normal than rounding explains, and the climb checks their corners only where the plain climb stops. In 240,000 random queries on spheres, ellipsoids and prisms it found the scan's distance every time, and a query costs 1.3 to 2.4 times less than before.

The same contact queries were timed at every level, each built for its oldest CPU (Zen 5, clang). The numbers are scan ns divided by climb ns, above 1 means the climb wins; the vertex counts are those of the lean hulls.

| hull, vertices | scalar | v1 | v2 | avx | v3 | v4 |
|---|---|---|---|---|---|---|
| sphere, 64 | 1.13 | 1.04 | 1.01 | 0.86 | 0.82 | 0.78 |
| sphere, 253 | 1.49 | 1.45 | 1.46 | 1.03 | 0.91 | 0.89 |
| sphere, 491 | 1.88 | 1.81 | 1.92 | 1.20 | 0.98 | 0.97 |
| sphere, 905 | 2.39 | 2.39 | 2.56 | 1.44 | 1.17 | 1.14 |
| ellipsoid, 64 | 1.08 | 1.02 | 0.98 | 0.82 | 0.76 | 0.75 |
| ellipsoid, 250 | 1.37 | 1.36 | 1.41 | 0.94 | 0.81 | 0.80 |
| ellipsoid, 476 | 1.67 | 1.68 | 1.81 | 1.07 | 0.89 | 0.84 |
| ellipsoid, 842 | 2.11 | 2.12 | 2.28 | 1.28 | 1.02 | 0.98 |
| prism, 128 | 1.10 | 1.04 | 1.00 | 0.79 | 0.71 | 0.69 |

The wider the scan's vectors, the later the climb pays, so the limit is now set per level: 64 at the scalar level and v1, 128 at v2, 384 at avx and 768 at v3 and v4. The climb and the scan may pick different vertices on a tie, so near a limit results can differ between levels; defining STYX_HULL_CLIMB_VERTICES gives one limit at every level (512 when it has no value).

---

### Per level, after the lean hull lost its merged faces

On 2026-12-16 make_hull_data stopped merging faces within its tolerance (explorations/hull_repair). Every face is now flat to rounding, so the climb no longer checks the corners of bent faces where it stops, and it got cheaper. The same contact queries, timed again at every level, each built for its oldest CPU (Zen 5, clang). The numbers are scan ns divided by climb ns, above 1 means the climb wins; the vertex counts are those of the lean hulls.

| hull, vertices | scalar | v1 | v2 | avx | v3 | v4 |
|---|---|---|---|---|---|---|
| sphere, 64 | 1.15 | 1.08 | 1.00 | 0.89 | 0.84 | 0.83 |
| sphere, 190 | 1.47 | 1.45 | 1.36 | 1.06 | 0.92 | 0.94 |
| sphere, 374 | 1.83 | 1.79 | 1.80 | 1.22 | 1.03 | 1.02 |
| sphere, 491 | 2.01 | 1.99 | 2.03 | 1.32 | 1.07 | 1.08 |
| sphere, 906 | 2.53 | 2.53 | 2.67 | 1.57 | 1.26 | 1.15 |
| ellipsoid, 64 | 1.15 | 1.06 | 0.97 | 0.89 | 0.80 | 0.80 |
| ellipsoid, 250 | 1.62 | 1.58 | 1.50 | 1.06 | 0.91 | 0.89 |
| ellipsoid, 476 | 2.00 | 1.97 | 1.90 | 1.22 | 1.02 | 0.98 |
| ellipsoid, 673 | 2.22 | 2.28 | 2.26 | 1.35 | 1.11 | 1.04 |
| prism, 128 | 1.07 | 1.01 | 0.96 | 0.79 | 0.71 | 0.70 |

The prism stays at about 128 vertices however many points its rims have: the lean build leaves out rim points within its tolerance of their neighbours. The limits move down to match: 64 at the scalar level and v1, 128 at v2, 256 at avx and 512 at v3 and v4.

---

### Per level, both compilers, after the climb's update was settled

On 2026-12-19 the contact queries moved into this exploration (above), at every level and with both compilers. They also settled how the climb compares a neighbour. Both compilers build the update "if x beats the best, take u" without a branch: a compare, a conditional move and a running maximum, so each neighbour waits on the one before. explorations/mixed_precision timed a branching form 1.5 times faster, but it repeats the same directions, and the processor learns the branches. Here a branching climb (the comparison as the inner loop's exit) was 3 to 19% slower than the branch-free one on spheres and ellipsoids with clang at every level and with MSVC from avx, and faster only on prisms, which at those levels stay below the limit. The library keeps the branch-free update.

Scan ns divided by climb ns in gjk_epa_contact on double hulls, clang / MSVC; above 1 means the climb wins. The vertex counts are those of the lean hulls.

| hull, vertices | scalar | v1 | v2 | avx | v3 | v4 |
|---|---:|---:|---:|---:|---:|---:|
| sphere, 32 | 1.09 / 1.67 | 0.98 / 0.81 | 0.87 / 0.84 | 0.76 / 0.74 | 0.78 / 0.72 | 0.77 / 0.71 |
| sphere, 64 | 1.20 / 2.05 | 1.10 / 0.95 | 0.99 / 0.91 | 0.79 / 0.76 | 0.86 / 0.83 | 0.79 / 0.72 |
| sphere, 96 | 1.31 / 2.39 | 1.22 / 1.05 | 1.12 / 1.01 | 0.84 / 0.79 | 0.84 / 0.81 | 0.83 / 0.80 |
| sphere, 253 | 1.80 / 3.19 | 1.70 / 1.44 | 1.72 / 1.43 | 1.00 / 1.00 | 0.99 / 1.01 | 1.00 / 1.01 |
| sphere, 314 | 1.98 / 3.39 | 1.87 / 1.59 | 1.84 / 1.61 | 1.04 / 1.07 | 1.10 / 1.05 | 1.04 / 1.05 |
| sphere, 373 | 2.13 / 3.61 | 2.03 / 1.72 | 2.04 / 1.76 | 1.08 / 1.12 | 1.04 / 1.14 | 1.08 / 1.14 |
| sphere, 492 | 2.45 / 3.89 | 2.33 / 1.98 | 2.29 / 2.03 | 1.18 / 1.25 | 1.10 / 1.24 | 1.17 / 1.22 |
| ellipsoid, 64 | 1.20 / 2.15 | 1.10 / 0.94 | 1.04 / 0.87 | 0.75 / 0.77 | 0.79 / 0.79 | 0.76 / 0.74 |
| ellipsoid, 96 | 1.30 / 2.44 | 1.21 / 1.01 | 1.11 / 1.00 | 0.78 / 0.79 | 0.77 / 0.80 | 0.77 / 0.79 |
| ellipsoid, 250 | 1.80 / 3.13 | 1.69 / 1.44 | 1.56 / 1.38 | 0.93 / 1.00 | 0.93 / 0.94 | 0.94 / 0.92 |
| ellipsoid, 311 | 1.96 / 3.35 | 1.89 / 1.63 | 1.85 / 1.57 | 0.97 / 1.05 | 0.96 / 0.93 | 0.99 / 0.99 |
| ellipsoid, 368 | 2.12 / 3.42 | 2.06 / 1.75 | 2.08 / 1.76 | 1.02 / 1.11 | 1.02 / 1.07 | 1.02 / 1.07 |
| prism, 96 | 1.11 / 1.28 | 1.02 / 0.92 | 0.98 / 0.93 | 0.73 / 0.71 | 0.72 / 0.73 | 0.71 / 0.73 |
| prism, 128 | 1.13 / 1.31 | 1.04 / 0.98 | 1.04 / 0.98 | 0.71 / 0.69 | 0.72 / 0.71 | 0.70 / 0.70 |
| prism, 148 | 1.11 / 1.45 | 1.03 / 0.97 | 0.98 / 0.95 | 0.66 / 0.66 | 0.68 / 0.67 | 0.66 / 0.67 |

Averaged over the kinds and both compilers, the climb breaks even at about 310 vertices at avx, v3 and v4, between 64 and 96 at v2, about 64 at v1, and wins from the smallest size at the scalar level. The limits are now 320 at avx and up, 96 at v2, 64 at v1 and 32 at the scalar level, which is told from v1 by its lack of SSE2. Float hulls share the limits for now (see the filtered scan below).

---

### The fp32 filtered scan, in the same queries

A float hull's scan finds its candidates in fp32 and decides them in fp64 from each level's threshold up (explorations/mixed_precision). Those thresholds, 88 points at avx and up, 40 at v1 and v2 and 16 in the scalar build, came from a benchmark that repeats its directions. In contact queries the filter pays much later, so on 2026-12-19 they were timed again here, against the same float hull scanning widened.

Filtered scan ns divided by widened scan ns per gjk_epa_contact on float hulls, mean of sphere and ellipsoid, clang / MSVC; below 1 means the filter pays. Below the old thresholds both columns ran the widened scan, so those rows read about 1.

| points | scalar | v1 | v2 | avx | v3 | v4 |
|---:|---:|---:|---:|---:|---:|---:|
| 32 | 1.22 / 0.69 | 1.03 / 0.98 | 1.01 / 1.02 | 0.97 / 0.99 | 1.00 / 1.01 | 0.99 / 1.01 |
| 48 | 1.15 / 0.59 | 1.15 / 1.10 | 1.19 / 1.11 | 1.01 / 0.99 | 1.00 / 0.97 | 0.98 / 1.02 |
| 64 | 1.09 / 0.55 | 1.14 / 1.06 | 1.14 / 1.06 | 1.02 / 1.06 | 1.00 / 0.97 | 1.00 / 1.06 |
| 96 | 1.06 / 0.51 | 1.02 / 0.98 | 1.04 / 0.98 | 1.29 / 1.19 | 1.24 / 1.23 | 1.27 / 1.16 |
| 128 | 0.97 / 0.48 | 0.93 / 0.90 | 0.94 / 0.89 | 1.25 / 1.17 | 1.25 / 1.19 | 1.24 / 1.14 |
| 192 | 0.91 / 0.46 | 0.81 / 0.78 | 0.77 / 0.79 | 1.11 / 1.13 | 1.15 / 1.14 | 1.14 / 1.11 |
| 256 | 0.86 / 0.46 | 0.71 / 0.70 | 0.70 / 0.69 | 1.06 / 1.10 | 1.04 / 1.02 | 1.06 / 1.08 |
| 320 | 0.83 / 0.46 | 0.67 / 0.64 | 0.62 / 0.67 | 0.96 / 1.02 | 0.99 / 1.00 | 1.00 / 1.02 |
| 384 | 0.81 / 0.47 | 0.62 / 0.59 | 0.57 / 0.60 | 0.91 / 0.99 | 0.92 / 0.95 | 0.93 / 0.96 |
| 512 | 0.77 / 0.46 | 0.57 / 0.54 | 0.52 / 0.53 | 0.80 / 0.89 | 0.82 / 0.91 | 0.88 / 0.89 |
| 768 | 0.73 / 0.49 | 0.49 / 0.46 | 0.46 / 0.46 | 0.72 / 0.80 | 0.71 / 0.80 | 0.74 / 0.78 |
| 1536 | 0.69 / 0.51 | 0.42 / 0.39 | 0.37 / 0.39 | 0.58 / 0.67 | 0.59 / 0.65 | 0.61 / 0.66 |

At avx and up the filter breaks even at about 320 points and pays from 384; at v1 and v2 it breaks even at 96 and pays from 128, prisms included. In the scalar build the compilers part: with clang it pays from 128, with MSVC at every size (about half the time), so averaged over both it breaks even at 32 and pays from 48. The thresholds are now 320 at avx and up, 112 at v1 and v2 and 40 in the scalar build. At avx and up a solid float hull climbs from 320 vertices too, so there its support never filters; polygon hulls, flat hulls and face searches still do.

Against that widened scan the float climb pays earlier than the double climb, since widening makes the float scan slower than the double one: on spheres and ellipsoids from about 160 to 192 points at avx and up, 48 to 64 at v1 and v2 and below 32 in the scalar build (scan ns / climb ns 1.04 to 1.09 at 192 points at avx and up, against 0.87 to 0.93 for double hulls). Counted over prisms too, it pays later: timed again with 160 and 224 points added, prisms of 130 to 190 vertices lose about 22% climbing at avx and up, so averaged over the three kinds the float climb breaks even at about 256 vertices there, and at about 64 at v2 (the same as double hulls at v1 and the scalar level).

Float hull query time with the widened scan divided by with the climb, the range over clang and MSVC; above 1 means the climb wins.

| level | hull | 159 vertices | 191 | 223 | 253 | 313 |
|---|---|---:|---:|---:|---:|---:|
| avx, v3, v4 | sphere, ellipsoid | 0.88-1.03 | 0.90-1.10 | 0.94-1.16 | 0.98-1.20 | 1.02-1.33 |
| avx, v3, v4 | prism | 0.76-0.82 | 0.74-0.80 | | | |

Float hulls have their own limit since (hull_climb_verticesf): 256 at avx and up and 64 at v2, the double hulls' elsewhere; it gains about 5 to 10% per query from 256 to 320 vertices at avx and up and about 5% from 64 to 96 at v2. A float hull between the two limits climbs where its widened double hull scans, so on tied vertices the two may answer differently; the owner allowed that (2026-12-19): a different representation may change results within rounding.

Rerun on 2026-12-20 after the float builds (float hulls built from fp32 points with split, lowered faces; the climb reading the corners across them; EPA allowing fp32's scale in its bound checks), every level, both compilers. Float hull query time with the widened scan divided by with the climb, mean of sphere, ellipsoid and prism at each point count (the 256-point prisms have 148 vertices), clang / MSVC; above 1 means the climb wins.

| points | scalar | v1 | v2 | avx | v3 | v4 |
|---:|---:|---:|---:|---:|---:|---:|
| 32 | 1.10 / 1.53 | 0.98 / 0.82 | 0.89 / 0.82 | 0.82 / 0.70 | 0.77 / 0.70 | 0.75 / 0.70 |
| 64 | 1.19 / 2.01 | 1.10 / 0.92 | 1.06 / 0.92 | 0.87 / 0.76 | 0.82 / 0.75 | 0.81 / 0.76 |
| 96 | 1.30 / 2.23 | 1.23 / 0.99 | 1.13 / 1.01 | 0.90 / 0.80 | 0.89 / 0.79 | 0.85 / 0.79 |
| 128 | 1.37 / 2.43 | 1.35 / 1.20 | 1.31 / 1.20 | 0.97 / 0.84 | 0.93 / 0.84 | 0.92 / 0.83 |
| 192 | 1.62 / 2.78 | 1.61 / 1.38 | 1.59 / 1.38 | 1.05 / 0.88 | 1.03 / 0.89 | 1.02 / 0.89 |
| 256 | 1.71 / 2.93 | 1.71 / 1.44 | 1.73 / 1.42 | 1.12 / 0.92 | 1.07 / 0.93 | 1.03 / 0.92 |
| 320 | 2.10 / 3.79 | 2.11 / 1.75 | 2.22 / 1.76 | 1.33 / 1.05 | 1.29 / 1.06 | 1.25 / 1.08 |

Averaged over both compilers the float climb still breaks even at about 256 points at avx and up and between 64 and 96 at v2, so hull_climb_verticesf stays. The compilers part more than before: clang's float climb pays from about 176 points at avx and up, MSVC's from about 290. Prisms lose less climbing than in the first float run (with clang about 10% against 22% at 148 to 190 vertices at avx and up).
