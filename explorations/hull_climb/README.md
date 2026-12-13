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
zig build hull-climb
```

```
python build.py hull-climb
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
