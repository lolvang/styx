# Exploration: how far real support directions move, and what warm starts give

hull_lean measured hill climbing over a hull's adjacency on directions that turned 2 degrees per call, and found it nearly free from the previous answer. This exploration records the directions that contact() really passes to hulls and replays them through each way of starting a climb.

## Files

`main.cpp` uses two hulls of one kind, B fixed at the origin and A moved frame by frame in three motions, 300 frames per set and 10 sets per kind:

```
resting   A on B, its pose jittered by 0.05 degrees and 1e-4 of its size per frame
sliding   A sliding over B, 2% of its size and 0.5 degrees about y per frame
tumbling  A turning 5 degrees per frame about a fixed random axis
```

Each frame, A is first moved along the last normal to 1% of its size deep, with an untraced contact() call. Then contact() runs warm-started from the previous frame's normal, and every support direction it asks of either hull is recorded.

The recording uses an optional hook in the library: shape.inl calls STYX_HULL_SUPPORT_TRACE( data, d ) before each hull support query when the macro is defined, and compiles to nothing otherwise. Each hull's directions are then replayed in order through:

```
scan    the library's SIMD scan of every vertex (helpers::hull_scan; since decision 0.13
        hull_support climbs on hulls of 96 vertices or more)
first   hill climbing over make_hull_data's vertex neighbours from vertex 0
table   from the 26-direction start table (hull_lean)
warm    from the previous answer on this hull, across calls and frames
best    from whichever of the previous answer and the table entry is further along d
step    from the answer of the same query step (the i-th support call on this hull) in the
        previous frame
step+   from whichever of that and the table entry is further along d
```

All storage is arenas: the trace in one, the hulls and the replay's arrays in others. There is no std::vector.

## Running

```
python build.py explore hull-warm
```

```
python build.py explore hull-warm -Dcompiler=msvc
```

To smoke-run it, which takes about a second, build it and pass "small".

## Results

2026-12-13, clang at v3 on the owner's Zen 5 machine. Every climb gave the scan's support point.

Supports is support queries per contact() call, both hulls together. Angle is the mean angle in degrees between a hull's consecutive support directions, with the share of steps under 5 degrees and over 45 degrees. The remaining columns are support cost in ns per call, mean, lower is better, and climb steps, mean moves per climb.

| motion | kind | supports | angle | under 5 | over 45 | scan | first | table | warm | best | steps: table | steps: warm | steps: best |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| resting | box | 14.6 | 46.3 | 0.20 | 0.49 | 5.7 | 10.5 | 11.5 | 8.9 | 12.9 | 0.6 | 0.8 | 0.4 |
| resting | prism on a 64-gon | 18.5 | 37.8 | 0.37 | 0.40 | 33.4 | 137 | 58.2 | 88.1 | 49.1 | 6.3 | 10.1 | 4.2 |
| resting | 200 points in a cube | 20.2 | 37.9 | 0.25 | 0.38 | 9.3 | 29.8 | 19.6 | 15.9 | 21.5 | 0.9 | 1.2 | 0.6 |
| resting | 200 points on a sphere | 25.4 | 36.5 | 0.22 | 0.36 | 51.5 | 70.5 | 19.9 | 30.5 | 23.2 | 1.0 | 2.5 | 0.8 |
| resting | 1,000 points on a sphere | 33.0 | 37.0 | 0.27 | 0.36 | 237 | 129 | 31.1 | 62.0 | 33.7 | 1.9 | 5.3 | 1.6 |
| resting | 1,000 points in a ball | 25.2 | 39.9 | 0.15 | 0.39 | 35.8 | 61.3 | 20.8 | 26.9 | 24.9 | 0.9 | 2.1 | 0.7 |
| resting | 5,000 points on a sphere | 43.4 | 36.0 | 0.29 | 0.34 | 1,108 | 377 | 69.3 | 174 | 64.5 | 4.4 | 11.4 | 3.3 |
| sliding | box | 14.6 | 49.6 | 0.10 | 0.51 | 7.1 | 13.0 | 14.1 | 11.1 | 16.1 | 0.6 | 0.9 | 0.4 |
| sliding | prism on a 64-gon | 25.1 | 32.4 | 0.30 | 0.31 | 37.5 | 139 | 69.3 | 72.9 | 50.7 | 6.4 | 7.8 | 3.4 |
| sliding | 200 points in a cube | 19.4 | 40.0 | 0.18 | 0.40 | 15.9 | 32.2 | 23.1 | 20.0 | 26.0 | 0.7 | 1.2 | 0.5 |
| sliding | 200 points on a sphere | 26.0 | 37.3 | 0.20 | 0.37 | 53.8 | 69.8 | 29.3 | 39.2 | 33.1 | 1.1 | 2.5 | 0.9 |
| sliding | 1,000 points on a sphere | 32.1 | 32.8 | 0.28 | 0.32 | 227 | 164 | 48.2 | 68.3 | 46.9 | 2.5 | 4.8 | 1.7 |
| sliding | 1,000 points in a ball | 24.8 | 38.4 | 0.17 | 0.38 | 39.0 | 58.3 | 27.5 | 33.5 | 31.3 | 0.9 | 2.1 | 0.7 |
| sliding | 5,000 points on a sphere | 41.1 | 33.4 | 0.32 | 0.31 | 1,126 | 455 | 95.9 | 171 | 82.0 | 5.4 | 10.5 | 3.4 |
| tumbling | box | 13.5 | 47.2 | 0.18 | 0.50 | 6.3 | 12.3 | 14.2 | 10.0 | 16.0 | 0.6 | 0.8 | 0.4 |
| tumbling | prism on a 64-gon | 18.2 | 39.0 | 0.34 | 0.41 | 35.5 | 140 | 67.0 | 81.7 | 49.2 | 6.8 | 9.1 | 4.2 |
| tumbling | 200 points in a cube | 19.3 | 39.7 | 0.22 | 0.41 | 16.3 | 34.5 | 23.5 | 20.8 | 26.9 | 0.7 | 1.2 | 0.5 |
| tumbling | 200 points on a sphere | 25.9 | 37.0 | 0.20 | 0.36 | 52.4 | 70.4 | 27.0 | 36.7 | 31.1 | 1.0 | 2.5 | 0.9 |
| tumbling | 1,000 points on a sphere | 31.8 | 32.5 | 0.27 | 0.31 | 230 | 155 | 39.3 | 63.2 | 41.9 | 2.1 | 4.7 | 1.6 |
| tumbling | 1,000 points in a ball | 24.3 | 38.2 | 0.17 | 0.38 | 40.3 | 63.3 | 25.6 | 31.5 | 30.0 | 0.8 | 2.1 | 0.7 |
| tumbling | 5,000 points on a sphere | 41.2 | 33.1 | 0.31 | 0.31 | 1,119 | 404 | 74.6 | 167 | 71.1 | 4.2 | 10.4 | 3.2 |

The same query step one frame apart. Angle is the mean angle in degrees between a hull's i-th support direction in this frame and in the last, with the share under 5 degrees. The cost columns are ns per call, mean, lower is better, and steps are mean moves per climb.

| motion | kind | angle | under 5 | table | step | step+ | steps: table | steps: step | steps: step+ |
|---|---|---|---|---|---|---|---|---|---|
| resting | box | 2.8 | 0.93 | 10.9 | 5.3 | 10.4 | 0.6 | 0.1 | 0.0 |
| resting | prism on a 64-gon | 4.6 | 0.86 | 57.2 | 20.5 | 22.6 | 6.3 | 1.7 | 1.1 |
| resting | 200 points in a cube | 0.3 | 0.99 | 19.6 | 7.2 | 15.6 | 0.9 | 0.0 | 0.0 |
| resting | 200 points on a sphere | 1.6 | 0.96 | 21.5 | 9.3 | 17.0 | 1.0 | 0.1 | 0.1 |
| resting | 1,000 points on a sphere | 5.4 | 0.88 | 30.9 | 17.1 | 20.3 | 1.9 | 0.8 | 0.3 |
| resting | 1,000 points in a ball | 2.9 | 0.94 | 20.2 | 9.1 | 17.2 | 0.9 | 0.2 | 0.1 |
| resting | 5,000 points on a sphere | 12.3 | 0.68 | 68.5 | 68.6 | 45.2 | 4.4 | 3.9 | 1.6 |
| sliding | box | 7.5 | 0.87 | 14.1 | 6.8 | 11.7 | 0.6 | 0.1 | 0.1 |
| sliding | prism on a 64-gon | 10.2 | 0.72 | 68.8 | 34.5 | 33.5 | 6.4 | 3.0 | 1.7 |
| sliding | 200 points in a cube | 8.9 | 0.80 | 22.3 | 13.7 | 22.0 | 0.7 | 0.3 | 0.2 |
| sliding | 200 points on a sphere | 23.9 | 0.37 | 29.1 | 32.4 | 31.6 | 1.1 | 1.6 | 0.7 |
| sliding | 1,000 points on a sphere | 27.5 | 0.29 | 48.0 | 61.2 | 46.4 | 2.5 | 3.9 | 1.6 |
| sliding | 1,000 points in a ball | 22.0 | 0.42 | 27.5 | 27.7 | 29.5 | 0.9 | 1.2 | 0.5 |
| sliding | 5,000 points on a sphere | 34.4 | 0.25 | 96.1 | 172 | 85.5 | 5.4 | 10.4 | 3.8 |
| tumbling | box | 9.5 | 0.78 | 14.3 | 7.2 | 12.2 | 0.6 | 0.2 | 0.1 |
| tumbling | prism on a 64-gon | 5.9 | 0.84 | 67.1 | 22.8 | 26.2 | 6.8 | 2.2 | 1.7 |
| tumbling | 200 points in a cube | 13.1 | 0.63 | 23.9 | 16.3 | 24.3 | 0.7 | 0.5 | 0.3 |
| tumbling | 200 points on a sphere | 26.3 | 0.27 | 27.2 | 33.1 | 31.5 | 1.0 | 1.8 | 0.8 |
| tumbling | 1,000 points on a sphere | 28.1 | 0.25 | 39.3 | 59.2 | 41.4 | 2.1 | 3.9 | 1.5 |
| tumbling | 1,000 points in a ball | 22.4 | 0.37 | 25.3 | 26.7 | 29.0 | 0.8 | 1.2 | 0.5 |
| tumbling | 5,000 points on a sphere | 30.3 | 0.25 | 74.3 | 150 | 72.1 | 4.2 | 9.0 | 3.3 |

## What it shows

Real support directions jump. Within a contact() call the next direction is on average 33 to 50 degrees from the last, only 10 to 37% of steps turn less than 5 degrees, and 31 to 51% turn more than 45. MPR, GJK and EPA probe very different sides of each hull in turn, and that hardly depends on how the bodies move. The 2-degree sequence in hull_lean was far too kind: starting from the previous answer takes 2 to 11 steps, about twice the table's.

The 26-direction table is the best single start, and it doesn't need the previous answer. Taking the better of the table entry and the previous answer cuts steps by another quarter. That costs one more dot product, so it is about even in time except on the prism, where it wins clearly.

The adjacency pays from about 200 vertices. A climb from the table costs 20 to 96 ns from 200 to 5,000 vertices, against 52 to 1,126 for the scan. It loses on small hulls (a box, the cube's 42 vertices) and on the 128-vertex prism. The prism is make_hull_data's adjacency at its worst: its caps are merged 64-gons whose vertices are linked only along the rim, so a climb crosses a cap one rim vertex per step. The lean hull's triangulated caps add diagonals and would cross in a few steps.

A contact() call makes 13 to 43 support queries. At 5,000 vertices the scan's share is about 40 µs per contact, while climbing from the table brings it to about 3 µs.

Starting each query step from the same step's answer in the previous frame works only while the query takes the same path every frame. That holds for resting contacts, and for polytope-like hulls in any motion, where the queries end on the same faces: 63 to 99% of steps are under 5 degrees from last frame's, and the climb is about free (0 to 0.5 steps, 2 to 3 times faster than the table). The prism gains most, about 3 times, since the table start is weak on its rim.

It fails on dense curved hulls in motion. On spheres and the ball, sliding or tumbling, only 25 to 42% of steps are under 5 degrees and the mean angle is 22 to 34. A slightly different contact sends MPR and GJK down a different path, so step i becomes a different probe. There a per-step start is worse than the table: 172 against 96 ns on the 5,000-point sphere. Taking the better of the step answer and the table never loses much (at most 4 ns against the table) and is close to the best on every kind, but its extra dot product eats the gain on the small cases where the step start alone is best.

So warm starts help in the common case, resting and slowly moving contacts, and in practice cost nothing when guarded by the table, but no warm start beats the table on moving curved hulls. They need the previous frame's answers kept per pair and per query step: about 40 indices per hull pair, and they must survive a change in the number of steps. The 26-direction table on its own gives most of the benefit with no per-pair state.
