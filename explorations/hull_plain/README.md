# Exploration: the plain hull build

Plan 9b step 9 asked whether gift wrapping should stay as a builder family. On simple shapes built at run time (hull_matrix's `polytopes` argument), it took 0.52 to 0.62 of Quickhull's time wherever the faces have four or more corners, so it was kept until something beat it there. Profiling Quickhull on an 8-corner box showed why it is slow on few points: about 21,000 instructions a build at 3.5 per cycle, almost no mispredictions, spread over setup, handing points to faces, the expansion and merging triangles into polygons. No hotspot, just general machinery that pays off on thousands of points.

This exploration tries the plain alternative: a plain incremental build for few points. It is the grid hull's own build (`helpers::gh_build`) in fp64, with unit normals and Quickhull's tolerances: a point is outside a face above the default lean tolerance (1e-3 of half the bounding box diagonal), visible above the rounding, and faces within 64 roundings of one plane are joined into a polygon as it writes out. Its first tetrahedron is picked as Quickhull's lean start picks it: the two furthest apart of the six axis extremes, where a point within the tolerance of an extreme ties and the one furthest from the bounding box's middle wins, so that a noisy side gives its corner and not its noisiest point. It writes through the library's form and polygon hull, as `make_polygon_hull` does, so the times compare like for like. Flat input and fewer than four points go to Quickhull.

Three of Quickhull's cheaper tricks can be switched on, each alone, to see where they pay:

```
furthest   a point goes to the face it stands furthest above, not the first it is above
extremes   the broad phase: the 14 directions' extremes are built first, then the rest
           go onto that hull, so most points inside drop out in one pass
filter     Quickhull's filter (qh_filter) drops points surely inside before the build
```

## Files

`main.cpp` holds the shapes, the plain build (`plain_hull`), the builders compared and the two tables.

## Running

```
python build.py explore hull-plain
```

```
python build.py explore hull-plain -Dcompiler=msvc
```

With the argument `check` it prints only the checks. For timings, build with `-Drun=false` and run `build/clang/hull-plain/hull-plain.exe` pinned to one CCD (about three minutes). With three arguments, `hull-plain <shape> <builder> <seconds>`, it runs one build in a loop for the profiler.

## Results

2026-12-18, Ryzen 9 9950X, clang through zig, native (so Quickhull's own filter runs from 1,000 points and its broad phase from 250), pinned to the second CCD, on 9f6a2bd; medians of three runs.

### The same hulls

The 46 point sets are the simple shapes, noisy ones (a box jittered by 1e-4 and 1e-6, a box with every corner twice 1e-9 apart, a box with points on its sides' edges and middles exactly or jittered by 1e-5 and 1e-3, a jittered prism and dodecahedron, a sphere with every point twice) and larger ones for the crossover (spheres, balls and cubes of random points up to 1,024).

Every plain build gives Quickhull's vertices and faces on all the simple and noisy sets. The first version took the lowest x as its first corner and kept a jittered side middle of the box as a vertex (9 vertices against 8); the lean start fixed that. On the dense sets from 128 points they differ by a few vertices (sphere 512: 496 against Quickhull's 493): points within the tolerance of the hull are kept or dropped depending on the order they come in. Both are right to the tolerance: no input point lies more than 1e-3 outside, and the volumes agree within 4e-5.

Gift wrapping has no tolerance and does worse on noise: the box with doubled corners gives 15 vertices and 26 faces, the box with jittered side points 21 and 38.

---

### Build time

ns per build, the fastest of 15 batches of about 200,000 points' builds in warm arenas, medians of three runs, lower is better. The last column is the fastest plain build's time over Quickhull's: below 1, the plain build is faster. Gift wrapping is skipped above 256 points (it is quadratic).

| shape | plain | furthest | extremes | filter | Quickhull | gift wrap | grid | best plain / Quickhull |
|---|---|---|---|---|---|---|---|---|
| box 8 | 451 | 457 | 501 | 690 | 1,173 | 649 | 454 | 0.38 |
| wedge 6 | 358 | 342 | 381 | 549 | 882 | 490 | 353 | 0.39 |
| rotated box 8 | 478 | 496 | 523 | 719 | 1,212 | 649 | 507 | 0.39 |
| cut box 10 | 608 | 609 | 656 | 880 | 1,513 | 783 | 564 | 0.40 |
| prism 12 | 700 | 724 | 772 | 1,015 | 1,819 | 958 | 668 | 0.38 |
| dodecahedron 20 | 1,246 | 1,355 | 1,363 | 1,656 | 3,085 | 1,644 | 1,328 | 0.40 |
| trunc. oct. 24 | 1,474 | 1,656 | 1,568 | 1,865 | 3,798 | 2,106 | 1,526 | 0.39 |
| prism 48 | 3,256 | 3,649 | 3,292 | 3,910 | 7,742 | 5,226 | 3,203 | 0.42 |
| icosahedron 12 | 834 | 852 | 890 | 1,115 | 1,580 | 1,820 | 846 | 0.53 |
| jit. dodeca. 20 | 1,559 | 1,691 | 1,560 | 1,934 | 2,907 | 3,710 | 1,485 | 0.54 |
| sphere 64 | 5,812 | 6,846 | 5,719 | 6,527 | 10,546 | 23,135 | 5,816 | 0.54 |
| box 8 jit. 1e-4 | 531 | 546 | 564 | 786 | 1,052 | 1,019 | 484 | 0.50 |
| box 8 dup. 16 | 630 | 626 | 683 | 904 | 1,287 | 5,236 | 495 | 0.49 |
| box 26 face 1e-5 | 669 | 676 | 828 | 1,011 | 1,644 | 3,385 | 755 | 0.41 |
| sphere 64 dup. 128 | 7,144 | 8,652 | 6,955 | 8,167 | 12,608 | 26,127 | 5,862 | 0.55 |
| sphere 128 | 12,413 | 15,035 | 12,214 | 13,193 | 22,471 | 80,764 | 12,732 | 0.54 |
| sphere 256 | 26,506 | 32,008 | 25,161 | 27,914 | 43,912 | 326,173 | 26,245 | 0.57 |
| sphere 512 | 53,972 | 72,524 | 53,225 | 56,967 | 90,800 | - | 55,210 | 0.59 |
| ball 64 | 3,058 | 3,170 | 3,124 | 3,417 | 5,019 | 10,295 | 3,065 | 0.61 |
| ball 128 | 5,814 | 6,433 | 5,446 | 5,927 | 8,065 | 25,221 | 5,495 | 0.68 |
| ball 256 | 10,253 | 11,390 | 10,381 | 9,965 | 12,050 | 80,094 | 10,038 | 0.83 |
| ball 512 | 17,665 | 20,871 | 18,545 | 16,177 | 19,775 | - | 19,389 | 0.82 |
| ball 1024 | 31,879 | 38,513 | 35,050 | 25,732 | 34,638 | - | 34,409 | 0.74 |
| cube 256 | 7,690 | 9,751 | 9,289 | 7,160 | 9,001 | 57,748 | 8,359 | 0.80 |
| cube 1024 | 26,491 | 28,660 | 30,780 | 16,943 | 24,857 | - | 24,933 | 0.68 |

The plain build is the fastest builder on every simple and noisy shape: 0.38 to 0.55 of Quickhull's time and 0.5 to 0.9 of gift wrapping's (0.12 on the doubled box). The lean start costs it about 30 to 60 ns on the smallest shapes against the first version.

Of the tricks, the furthest face never pays: 0 to 35% slower everywhere, most on dense surfaces. The extremes first cost 5 to 20% below 30 points and win 2 to 5% only on dense spheres from 128 points. The filter costs a fixed 200 to 250 ns and pays only where many points lie inside: from about 256 points in a ball or cube (cube 1,024: 16,943 against 26,491 plain).

The crossover with Quickhull is where the points lie inside. On surfaces (every point a vertex or near one) the plain plain build stays at 0.54 to 0.59 of Quickhull's time up to 512 points. In a ball or cube its lead shrinks as Quickhull's broad phase and filter start dropping points: plain, it ties at about 512 points and loses at cube 1,024 (1.07); with the filter it stays ahead.

### In the library

The plain build is now the lean build below 250 points (`quickhull_options::plain_points`, `helpers::qh_plain`), unless a count budget or the coplanar list is asked for. It also hands input thinner than 32 tolerances to the lean build: there a point at most the tolerance above every face can lie much further from the hull beyond a sharp edge (a cloud 500 times longer than thick failed the library's lean checks), and on points along a line the third corner's plane is rounding (it crashed with MSVC's rounding). The exploration's `quickhull` column sets `plain_points` to 0 for the old lean build; `library` is the default.

ns per build, as above, medians of three runs, lower is better. The last column is the library's time over the old lean build's: below 1, faster.

| shape | plain (exploration) | library | Quickhull (old lean) | gift wrap | library / old |
|---|---|---|---|---|---|
| box 8 | 459 | 503 | 1,175 | 635 | 0.43 |
| wedge 6 | 343 | 373 | 906 | 491 | 0.41 |
| cut box 10 | 602 | 671 | 1,510 | 786 | 0.44 |
| prism 12 | 699 | 780 | 1,829 | 956 | 0.43 |
| dodecahedron 20 | 1,263 | 1,335 | 3,065 | 1,678 | 0.44 |
| prism 48 | 3,119 | 3,221 | 7,850 | 5,158 | 0.41 |
| icosahedron 12 | 833 | 945 | 1,601 | 1,787 | 0.59 |
| jit. icosa. 12 | 909 | 1,000 | 1,643 | 1,813 | 0.61 |
| sphere 64 | 5,809 | 5,815 | 10,603 | 23,027 | 0.55 |
| box 8 dup. 16 | 618 | 695 | 1,331 | 5,214 | 0.52 |
| box 26 face 1e-5 | 651 | 731 | 1,688 | 3,432 | 0.43 |
| sphere 128 | 12,181 | 12,175 | 22,221 | 79,545 | 0.55 |
| ball 128 | 5,714 | 5,605 | 7,943 | 25,046 | 0.71 |
| sphere 256 | 26,306 | 43,328 | 43,540 | 322,172 | 1.00 |
| ball 1024 | 32,577 | 34,865 | 35,078 | - | 0.99 |

The library adds 30 to 110 ns to the exploration's build on the smallest shapes (the hull family's entry checks and the report). From 250 points it is the old lean build. On surfaces the plain build would still win at 256 and 512 points (0.61), but not where points lie inside, and the input's kind isn't known up front, so the limit stays at the broad phase's.

Gift wrapping is now slower than the library's default on every shape here, and wrong on noise (no tolerance), so it was dropped (2026-12-18). The tables above keep its column from these runs; the exploration no longer builds it.

## Open

The full hull (make_convex_hull, tolerance 0) still runs the full build on few points; the plain build at tolerance 0 would need the exact-coplanar handling the full build has.
