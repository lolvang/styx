# Exploration: how much of a hull the manifold and the debug mesh need

A hull keeps its vertices, its faces (a vertex list, a normal and a plane offset for each) and each vertex's neighbours along the edges. Only two parts of the library read the faces. The contact manifold scans every normal for the face closest to the contact normal, then copies that face's corners. The debug mesh draws every face as a fan. Nothing reads the offsets, and only the climbing support (hulls of 512 or more vertices) reads the neighbours.

This exploration asks how much of that the two users need. A face can be found from the edges alone if each vertex's neighbours are kept in turn round it, and a face's normal can be computed from its corners. The question is what each saving costs in time, and whether the answers stay the same.

## Variants

```
A   today: faces with normals; the manifold scans every normal
B   faces without normals: the scan computes each face's normal (a Newell sum)
C   ordered neighbours only: the support vertex for d, the faces round it (each normal from
    one corner), the one closest to d, then that face walked along the edges
C+  as C, then a climb over neighbouring faces while one is closer to d
D   unordered neighbours (today's lists): as C, ordering the support vertex's neighbours
    by angle round d at query time
E   normals and ordered neighbours, plus one edge per face: A's scan, then the face walked
    from its edge; no face lists, no offsets
```

In the ordered lists, a face whose corners run a, v, c (counter-clockwise seen from outside) has c right after a in v's list. A face is then a walk: after the edge u → v comes v's neighbour after u.

The debug mesh is built from A, B, C (one walk over every directed edge), D (each vertex's neighbours ordered by angle first, then as C) and E (each face walked from its edge).

## Running

```
python build.py explore hull-faces
```

```
python build.py explore hull-faces -Dcompiler=msvc
```

To smoke-run it, which takes about a second, build it and pass "small".

## Results

These are from 2026-12-14, clang at native (Zen 5), pinned to one CCD. Each row uses 64 distinct hulls, and the manifold is timed over 100,000 queries, each waiting on the last one's answer. The hull kinds are points on a sphere, on an ellipsoid (1, 0.6, 0.3), a prism on an n-gon, and points filling a cube. The cube's hulls have about 40 to 220 vertices, with many nearly coplanar faces on its sides.

### The manifold's face

ns per query on random directions, lower is better. "other" is the percent of queries whose face differs from A's, and "worst" the largest angle in degrees by which that face is further from d than A's. B and E always gave A's face.

| kind | vertices | A | B | C | C+ | D | E | other C | other C+ | worst C |
|---|---|---|---|---|---|---|---|---|---|---|
| sphere | 16 | 29 | 188 | 76 | 88 | 332 | 42 | 0.4 | 0.2 | 15 |
| sphere | 128 | 151 | 1,092 | 106 | 126 | 323 | 173 | 0.5 | 0.2 | 7 |
| sphere | 512 | 591 | 4,179 | 170 | 197 | 398 | 593 | 0.5 | 0.2 | 4 |
| ellipsoid | 16 | 30 | 189 | 78 | 91 | 551 | 43 | 3.0 | 1.2 | 31 |
| ellipsoid | 512 | 578 | 4,237 | 176 | 210 | 402 | 633 | 3.7 | 1.7 | 12 |
| prism | 16 | 21 | 103 | 47 | 63 | 183 | 27 | 0 | 0 | 0 |
| prism | 512 | 225 | 1,651 | 347 | 609 | 945 | 362 | 0 | 0 | 0 |
| cube | 39 | 58 | 382 | 93 | 117 | 347 | 69 | 3.9 | 1.5 | 25 |
| cube | 219 | 257 | 1,778 | 137 | 170 | 424 | 277 | 35 | 28 | 39 |

B costs 6 to 8 times A at every size, since it computes a normal per face. It is out.

C is faster than A from about 128 vertices on curved hulls (170 against 591 ns at 512), because it looks at the five or six faces round one vertex instead of every face. Below that it is 1.5 to 2.6 times slower, and on prisms it is slower at every size, since the support vertex sits on a cap and the walk crosses that cap's whole rim. Directions near a face normal (up to 25 degrees off) give nearly the same times and rates.

C's face is often not A's. The face whose normal is closest to d need not touch d's support vertex. Climbing over neighbouring faces (C+) halves the misses but can't remove them: closeness to d over the face normals is a nearest-point search, and face-to-face moves stop at local bests. On the cube's hulls, whose sides are many nearly coplanar slivers, a third of the queries get another face, up to 39 degrees further from d. Whether the face round the support vertex is the better reference for clipping is a separate question. As a drop-in for today's choice, C is not one.

D is C with the sorting done at query time. It is 2 to 7 times slower than C, and its walk goes wrong on flat small hulls (up to 80 degrees off).

E gives A's face every time, as it runs the same scan. Walking the face costs more than copying its list: 15 to 45% on curved hulls under 256 vertices (42 against 29 ns at 16), about nothing from 512, and 30 to 70% on prisms, whose caps of hundreds of corners are walked one search at a time.

---

### The debug mesh

ns per mesh, lower is better.

| kind | vertices | A | B | C | D | E |
|---|---|---|---|---|---|---|
| sphere | 16 | 106 | 230 | 325 | 1,072 | 158 |
| sphere | 512 | 3,870 | 8,504 | 26,410 | 87,335 | 17,721 |
| prism | 512 | 2,149 | 3,663 | 6,345 | 24,428 | 4,582 |
| cube | 219 | 1,645 | 3,589 | 11,399 | 38,798 | 7,573 |

Walking the faces costs 1.5 to 5 times today's copy with E, and 3 to 7 times with C. The finding of each next corner (a search of a vertex's list) is most of it. The mesh is made once per shape for drawing, so even C's 26 µs on a 512-vertex sphere is small next to its hull build of 115 µs.

---

### Build cost

ns per hull, lower is better. "ring from faces" is ordering the neighbours from make_hull_data's faces, as a separate pass; "from geometry" is ordering them by angle with no faces.

| kind | vertices | make_hull_data | ring from faces | ring from geometry |
|---|---|---|---|---|
| sphere | 16 | 2,430 | 564 | 1,800 |
| sphere | 512 | 115,498 | 19,347 | 64,409 |
| prism | 512 | 100,878 | 3,703 | 19,111 |
| cube | 219 | 1,066,480 | 9,117 | 30,234 |

As a separate pass, ordering from the faces costs up to 23% of a build on curved hulls. Inside the build it would replace today's pass that fills the unordered lists from the same faces, so only the difference would be added. The geometric ordering always gave the same cycles as the faces' one.

---

### Memory

Bytes per hull, lower is better. E stores two vertices per face for its edge here; a single index into the lists would do, 4 bytes per face less.

| kind | vertices | today | no offsets | no normals (B) | edges only (C, D) | E |
|---|---|---|---|---|---|---|
| sphere | 16 | 2,136 | 1,912 | 1,240 | 788 | 1,684 |
| sphere | 512 | 75,544 | 67,384 | 42,904 | 26,580 | 59,220 |
| prism | 512 | 35,920 | 33,856 | 27,664 | 20,484 | 28,740 |
| cube | 219 | 32,215 | 28,743 | 18,329 | 11,382 | 25,268 |

## Conclusion

The offsets can go with no cost: nothing reads them, and dropping them saves 11% on a curved hull.

E is the lean layout that keeps today's answers. It saves 22% on a 512-vertex sphere, 12% more than dropping the offsets alone. In exchange, the manifold is 15 to 45% slower on curved hulls under about 256 vertices and up to 70% on prisms, and the debug mesh 1.5 to 5 times slower. It needs ordered neighbours on every hull, which the climb can use as they are.

Keeping only the edges (C) cuts a curved hull to a third and makes the manifold three times faster on large curved hulls. But it changes which face the manifold clips against, often on hulls with nearly coplanar faces. It would need its own case that the face round the support vertex is the right one, tested through the contact manifold itself.
