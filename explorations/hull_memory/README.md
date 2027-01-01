# Exploration: Quickhull's scratch memory

How much scratch memory a Quickhull build needs per point, and how long it takes. It is meant to be rerun after changes to Quickhull, to compare against the results below.

It began as a question about blocks: the face mesh once kept its lists in block arrays, which take memory a whole block at a time, and the program built the same hulls with block sizes from 16 KB down to one element. The mesh has since got flat lists, each taken at once with the room the points can need, and the block mesh is gone. What the comparison showed is kept last.

## Files

`main.cpp` builds hulls of 100 to 100,000 points on a sphere (every point ends up on the hull), on two rings, and in a cube (most points inside). It calls the internal build, without the filter that drops inner points first. Every hull's counts of vertices, faces and corners are checked against `make_convex_hull`'s, and a mismatch is marked with "!".

## Running

```
python build.py explore hull-memory
```

```
python build.py explore hull-memory -Dcompiler=msvc
```

## Results

2027-01-01, clang at the level of the owner's Zen 5 machine, the mesh reading the input points in place.

| points | n | scratch | time |
|---|---|---|---|
| sphere | 100 | 800 | 17 |
| sphere | 1,000 | 751 | 249 |
| sphere | 10,000 | 746 | 3,158 |
| sphere | 100,000 | 746 | 50,733 |
| rings | 100 | 855 | 17 |
| rings | 1,000 | 806 | 243 |
| rings | 10,000 | 800 | 3,053 |
| rings | 100,000 | 800 | 48,645 |
| cube | 100 | 566 | 5 |
| cube | 1,000 | 498 | 19 |
| cube | 10,000 | 506 | 108 |
| cube | 100,000 | 495 | 800 |

Legend: scratch is bytes per input point (the arena's high-water mark over the point count), time is microseconds per build (the fastest of 7, 3 at 100,000 points); lower is better for both.

The room is taken for the worst case, so a cube's points need two thirds of what a sphere's do although few of them end up on the hull. `make_convex_hull` and `make_hull_data` drop the inner points first on large input, and then need about 60 bytes per point for the cube at 10,000 points.

Before the mesh read the points in place it copied them, which took 32 bytes more per point.

## Earlier: the block mesh

These are from before the flat lists. None of the block sizes can be built any more.

2026-12-13, clang at v3 on the owner's Zen 5 machine. Every hull matched make_hull_data's.

### Memory

| points | n | 16K/16K | 4K/1K (library) | 1K/256 | 256/64 | 64/16 | 1 element |
|---|---|---|---|---|---|---|---|
| sphere | 100 | 2,173 | 648 | 530 | 519 | 572 | 911 |
| sphere | 1,000 | 612 | 498 | 495 | 513 | 568 | 908 |
| sphere | 10,000 | 499 | 489 | 495 | 526 | 599 | 924 |
| sphere | 100,000 | 486 | 487 | 494 | 522 | 592 | 1,013 |
| rings | 100 | 2,173 | 607 | 478 | 462 | 502 | 714 |
| rings | 1,000 | 547 | 440 | 435 | 450 | 489 | 662 |
| rings | 10,000 | 441 | 431 | 437 | 465 | 527 | 791 |
| rings | 100,000 | 428 | 429 | 434 | 457 | 506 | 722 |
| cube | 100 | 1,979 | 381 | 231 | 199 | 219 | 332 |
| cube | 1,000 | 228 | 87 | 77 | 75 | 84 | 113 |
| cube | 10,000 | 65 | 52 | 51 | 53 | 64 | 81 |
| cube | 100,000 | 46 | 45 | 46 | 48 | 56 | 67 |

Legend: bytes of scratch per input point (the arena's high-water mark over the point count), lower is better. The column heads are the Large / Small block sizes in bytes; "1 element" puts one element in each block.

### Time

| points | n | 16K/16K | 4K/1K (library) | 1K/256 | 256/64 | 64/16 | 1 element |
|---|---|---|---|---|---|---|---|
| sphere | 100 | 22 | 22 | 22 | 23 | 21 | 24 |
| sphere | 1,000 | 310 | 316 | 314 | 323 | 308 | 334 |
| sphere | 10,000 | 4,546 | 4,521 | 4,540 | 4,616 | 4,496 | 4,886 |
| sphere | 100,000 | 82,875 | 81,606 | 83,740 | 86,183 | 87,063 | 101,216 |
| rings | 100 | 18 | 18 | 18 | 18 | 17 | 19 |
| rings | 1,000 | 245 | 245 | 250 | 254 | 246 | 257 |
| rings | 10,000 | 3,843 | 3,810 | 3,847 | 3,945 | 3,813 | 4,109 |
| rings | 100,000 | 68,642 | 65,910 | 68,241 | 74,646 | 76,692 | 81,757 |
| cube | 100 | 7 | 8 | 7 | 8 | 7 | 8 |
| cube | 1,000 | 27 | 27 | 27 | 27 | 27 | 29 |
| cube | 10,000 | 286 | 308 | 289 | 285 | 304 | 300 |
| cube | 100,000 | 3,486 | 3,455 | 3,557 | 3,462 | 3,485 | 3,672 |

Legend: microseconds per build, the fastest of three runs of the program (each the fastest of 7 builds, 3 at 100,000 points); lower is better. Differences under about 5% are noise.

### What it shows

At large inputs the block size changes the high-water mark by under 1% between 16 KB and 1 KB: the blocks are nearly full, so what remains is what the build holds. Smaller blocks than that only make it larger, since every block costs a pointer in a directory that doubles as it grows, and the copies a doubling leaves behind stay in the arena. One element per block about doubles the memory and makes large builds 20-25% slower. Down to 1 KB blocks the time doesn't change; below that, large builds slow down by up to 15% as the directories grow, while builds up to 10,000 points stay within noise. Below about 1,000 points the blocks do matter: at 100 points the library's 4 KB blocks hold about 13 KB more than 256-byte ones would.

So for large hulls the bound is set by the data, not the blocks. For n points on a sphere it adds up, from the sizes (a face is 96 bytes, a point 32, a queue entry 8) and counts from the algorithm, to about what was measured:

| What | Bytes per point |
|---|---|
| the faces alive, about 2 per point at 96 bytes | 192 |
| the merge stage's arrays over the live faces: area vectors 64, slot maps 16, groups 8, boundary starts 16 | 104 |
| the polygons before writing: normals 64, vertices 24, starts 8 | 96 |
| the processing queue, one 8-byte entry per face ever made, about 6 per point | 48 |
| the points copied into the mesh | 32 |
| the conflict links and the loop and remap arrays | 12 |
| total, estimated | 484 |

Legend: estimated bytes of scratch per input point for points on a sphere at large n, lower is better; measured 487.

Where it could shrink, none of it tried yet. The merge stage could keep its area vectors, groups and boundary starts in the faces' own fields, which it no longer needs by then, and walk the faces in creation order through the queue instead of building slot maps (about 100 bytes per point). The face could drop its padding by keeping the normal as three doubles and the alive flag in its creation number (96 to 72 bytes, about 48 per point). And the processing queue could hand back the blocks it has passed, so it holds only the faces not yet processed instead of every face ever made (about 40 per point, and it removes the one part that grows with the faces made rather than the faces alive).
