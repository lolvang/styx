# Contacts of a body in pieces

Two bodies in pieces can touch at hundreds of pairs of their parts. This measures how many contacts
that makes for blocks cracked into 1 to 512 pieces, and what they cost a step: with one for each two
parts, and with those along one normal put together, as `manifold` does.

```
python build.py explore body-contacts
python build.py explore body-contacts grow           (or threads)
python build.py explore body-contacts grow parts     (one contact for each two parts)
```

The block is a cube with sides of 1 m, broken into the cells round random points. It lies flat on a
floor, on another block that is turned a quarter, on one of its edges, or in a heap of 36 between
walls. The numbers are from the last 40 of 140 steps of 1/60 s, those on an edge from the first one.

## How many contacts

With one for each two parts. Contacts for each pair of bodies that touch. Fewer cost less.

| pieces | flat on a floor | face to face | on an edge | heap of 36 |
|---:|---:|---:|---:|---:|
| 1 | 1.0 | 1.0 | 1.0 | 1.0 |
| 8 | 3.0 | 11.0 | 3.0 | 5.2 |
| 27 | 9.0 | 22.0 | 4.0 | 11.1 |
| 64 | 17.0 | 51.0 | 4.0 | 14.8 |
| 125 | 23.0 | 86.0 | 6.0 | 24.5 |
| 216 | 37.0 | 137.0 | 7.0 | 32.6 |
| 512 | 64.0 | 225.0 | 9.0 | 55.3 |

They grow with the surface that lies on something, not with the volume. On a floor 8 pieces have
0.38 contacts each and 512 have 0.13. So the contacts for each piece fall as a body has more, but
one pair of bodies still gets hundreds.

## How many are needed

For each pair of bodies: how many normals differ by more than 5 degrees, then the points it has now
→ the points left with four for each of those normals.

| pieces | flat on a floor | face to face | on an edge | heap of 36 |
|---:|---:|---:|---:|---:|
| 1 | 1.0, 4.0 → 4.0 | 1.0, 4.0 → 4.0 | 1.0, 2.0 → 2.0 | 1.0, 3.2 → 3.2 |
| 8 | 1.0, 12.0 → 4.0 | 1.0, 42.0 → 4.0 | 1.0, 6.0 → 4.0 | 1.1, 18.6 → 3.7 |
| 27 | 1.0, 35.0 → 4.0 | 1.0, 85.0 → 4.0 | 1.0, 7.0 → 4.0 | 1.1, 42.4 → 3.9 |
| 64 | 1.0, 64.0 → 4.0 | 1.0, 200.0 → 4.0 | 1.0, 7.0 → 4.0 | 1.1, 55.4 → 3.7 |
| 125 | 1.0, 87.0 → 4.0 | 1.0, 333.0 → 4.0 | 1.0, 12.0 → 4.0 | 1.5, 91.8 → 4.9 |
| 216 | 1.0, 138.0 → 4.0 | 1.0, 536.0 → 4.0 | 1.0, 14.0 → 4.0 | 1.4, 124.9 → 4.8 |
| 512 | 1.0, 239.0 → 4.0 | 1.0, 874.0 → 4.0 | 1.0, 16.0 → 4.0 | 1.6, 217.3 → 5.5 |

Almost every pair touches in one direction only, also in a heap. Two blocks of 512 pieces face to
face have 874 points where 4 would do.

Put together, a pair has one contact in all of these but the heap, where it has 1.1.

## What they cost

Whole step in ms on one thread, lower is better. Before is the library with a contact for each two
parts, and after with one for each normal; times is before / after, above 1 is faster.

Two blocks face to face:

| pieces | soft step, before → after | times | AVBD, before → after | times |
|---:|---:|---:|---:|---:|
| 1 | 0.007 → 0.007 | 1.0 | 0.003 → 0.003 | 1.0 |
| 8 | 0.040 → 0.007 | 5.7 | 0.018 → 0.003 | 6.0 |
| 64 | 0.222 → 0.007 | 32 | 0.102 → 0.003 | 34 |
| 512 | 2.340 → 0.007 | 334 | 1.871 → 0.003 | 624 |

At rest a block in 512 pieces costs what a whole one does: while the two hardly move, the last
points are used again without a look at the parts.

A heap of 36:

| pieces | soft step, before → after | times | AVBD, before → after | times |
|---:|---:|---:|---:|---:|
| 1 | 0.066 → 0.069 | 1.0 | 0.075 → 0.076 | 1.0 |
| 8 | 0.927 → 0.608 | 1.5 | 0.861 → 0.627 | 1.4 |
| 27 | 2.648 → 0.983 | 2.7 | 2.348 → 1.802 | 1.3 |
| 64 | 5.482 → 2.643 | 2.1 | 5.106 → 3.014 | 1.7 |
| 125 | 11.654 → 4.212 | 2.8 | 12.820 → 3.550 | 3.6 |
| 216 | 17.903 → 7.033 | 2.5 | 16.127 → 5.622 | 2.9 |
| 512 | 34.615 → 11.909 | 2.9 | 57.100 → 8.479 | 6.7 |

The heap on 8 threads:

| pieces | soft step, before → after | times | AVBD, before → after | times |
|---:|---:|---:|---:|---:|
| 1 | 0.066 → 0.064 | 1.0 | 0.056 → 0.055 | 1.0 |
| 8 | 0.518 → 0.187 | 2.8 | 0.411 → 0.169 | 2.4 |
| 27 | 1.477 → 0.258 | 5.7 | 1.109 → 0.365 | 3.0 |
| 64 | 3.399 → 0.605 | 5.6 | 2.968 → 0.616 | 4.8 |
| 125 | 7.353 → 1.023 | 7.2 | 7.031 → 0.818 | 8.6 |
| 216 | 12.248 → 1.449 | 8.5 | 9.689 → 1.276 | 7.6 |
| 512 | 25.191 → 2.393 | 10.5 | 37.989 → 1.834 | 20.7 |

What is left is the search, as the solver and the seams now cost what they do for whole blocks. The
search shares its work among the threads. The seams between parts didn't, and took two thirds of the
step on 8 threads.

The heaps don't come to lie alike, so their times differ by some tens of per cent for that alone.

## What went wrong on the way

These are easy to do again.

**The parts that are about to touch can't be thinned out by where they lie.** Only the outermost
four were kept, seen along the normal of what touched already. A part that came in from the side was
lost, and so was an inner one that would hit where the outer ones passed by. In the scene
`furniture` bodies then stayed stuck in each other in 47 runs of 100, against 15 with a contact for
each two parts. With all of them kept it was 46 of 200 against 48.

**An impulse goes on only at a point that stays on both bodies.** Along the same normal other parts
may touch in the next step, at a slant to the last. Bowls that wedge into each other carry large
impulses, and those flung them apart.

**Of points about as deep the outermost comes first.** On a flat side in pieces most points are as
deep as each other. A choice of the deepest alone takes any of them, and one in the middle leaves
three for the body to stand on.

**A point of the last step may only win by a fixed length.** Favoured by a share of the distances
between the points, it beat new ones that were 4 mm deeper, and the solver never heard of those.
