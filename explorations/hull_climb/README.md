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

## Running

```
python zig.py explore hull-climb
```

```
python msvc.py explore hull-climb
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
