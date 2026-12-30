# Contacts of a body in pieces

A combined shape gets a contact for each two parts that touch. This measures how many that makes for
blocks cracked into 1 to 512 pieces, and what they cost a step, to tell what choosing a few points
for the body as a whole could save.

```
python build.py explore body-contacts
python build.py explore body-contacts grow     (or threads)
```

The block is a cube with sides of 1 m, broken into the cells round random points. It lies flat on a
floor, on another block that is turned a quarter, on one of its edges, or in a heap of 36 between
walls. The numbers are from the last 40 of 140 steps of 1/60 s, those on an edge from the first one.

## How many contacts

Contacts for each pair of bodies that touch. Fewer cost less.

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

## What they cost

Milliseconds a step on one thread, lower is better. The search finds the contacts, and the seams are
drop_covered_contacts. The whole step is with the solver before it.

Two blocks face to face:

| pieces | search | seams | soft step | whole step | AVBD | whole step |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 0.001 | 0.000 | 0.008 | 0.009 | 0.003 | 0.003 |
| 8 | 0.004 | 0.001 | 0.045 | 0.050 | 0.008 | 0.012 |
| 27 | 0.011 | 0.012 | 0.081 | 0.104 | 0.015 | 0.039 |
| 64 | 0.019 | 0.028 | 0.175 | 0.222 | 0.032 | 0.080 |
| 125 | 0.052 | 0.119 | 0.274 | 0.446 | 0.054 | 0.224 |
| 216 | 0.116 | 0.329 | 0.437 | 0.885 | 0.094 | 0.534 |
| 512 | 0.296 | 1.256 | 0.764 | 2.322 | 0.165 | 1.743 |

A heap of 36:

| pieces | search | seams | soft step | whole step | AVBD | whole step |
|---:|---:|---:|---:|---:|---:|---:|
| 1 | 0.023 | 0.000 | 0.042 | 0.067 | 0.031 | 0.075 |
| 8 | 0.532 | 0.177 | 0.210 | 0.925 | 0.141 | 0.956 |
| 27 | 1.501 | 0.663 | 0.457 | 2.666 | 0.268 | 2.542 |
| 64 | 2.683 | 1.824 | 0.953 | 5.300 | 0.434 | 5.156 |
| 125 | 5.965 | 3.555 | 2.427 | 11.677 | 0.716 | 9.000 |
| 216 | 7.943 | 7.302 | 3.543 | 18.250 | 0.416 | 7.296 |
| 512 | 11.901 | 16.216 | 6.760 | 34.182 | 1.046 | 25.533 |

For the finest pieces the seams cost most of all. Their time grows at least with the square of the
contacts: face to face from 216 to 512 pieces the contacts grow 1.6 times and the seams' time 3.8
times. They are looked for on one thread alone, so the more threads there are, the larger their
share.

The heap on 8 threads, whole step in ms, lower is better:

| pieces | soft step | AVBD |
|---:|---:|---:|
| 1 | 0.065 | 0.053 |
| 8 | 0.516 | 0.501 |
| 27 | 1.470 | 1.288 |
| 64 | 3.443 | 2.782 |
| 125 | 7.550 | 5.278 |
| 216 | 12.407 | 3.860 |
| 512 | 25.169 | 16.189 |

Fewer points would save in the solver and for the seams, but not in the search, which has to find
them all before it can choose.

## AVBD and heaps of fine pieces

AVBD's times for the heap are of blocks that move more than the soft step's do. Another heap, of 60
blocks of 64 pieces that start closer together, settles with the soft step. With AVBD it stays
restless, and at the v1 level it is thrown apart within a second. The cause isn't known yet.
