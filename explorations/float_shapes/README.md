# float shapes exploration

Whether styx should store its shapes in fp32 and convert them to fp64 where a query reads them, with every computation still in double. A shape is all fp64 today: its position, rotation, radius and parameters, and its hull's vertices and normals. Storing them in float halves that memory, but every stored number is rounded once.

A float converts to a double exactly, so a float-stored shape read back is the double shape with each number rounded to float. `main.cpp` runs the library's own double code on shapes rounded that way and compares the results with the unrounded shapes. That covers what the rounding does to contact queries, both manifolds and hull generation, and whether they stay robust. It also times what the conversion costs.

Three ways of storing are compared:

```
float    everything in float, the position too
local    the position stays double; the rotation, radius, parameters and hull data, all
         relative to the shape, are float
core     the pose (position and rotation) stays double; the core (radius, parameters and
         hull data) is float
```

A float rotation is read back renormalised in double; why is in "The rotation" below.

Two controls show how much the queries move on their own for tiny changes in double, so the float rows can be read against them:

```
double, A moved 1e-9     shape A moved by 1e-9, in double
double, A turned 1e-7    shape A turned by 1e-7 radians, about what float's rounding does to a rotation
```

Doing some of the computations themselves in fp32, where they are not sensitive, is a separate question and the next step (see "Left open").

## Running

From the repo root:

```sh
python zig.py explore float-shapes
python msvc.py explore float-shapes
```

---

## What it showed

2026-12-19, on the owner's Zen 5 machine, both compilers, the exploration built for the native CPU. The accuracy numbers below are clang's. MSVC's random draws differ in the last digits (its libm), but its tables tell the same story: the same sizes of error, the same rows at zero, and the same capsule count changes.

### Sizes

Bytes as stored; lower is better.

| what | double | float |
|---|---:|---:|
| a shape (position, rotation, core) | 128 | 64 |
| a hull of 1,421 vertices and 2,838 faces: coordinates and normals | 124,992 | 51,144 |
| the same hull with its adjacency and face edges (uint32, unchanged) | 187,440 | 113,592 |

A "local" shape keeps its 24-byte position in double, about 80 bytes with padding; a "core" shape keeps its rotation in double too, about 96 bytes. Either way the hull's arrays, shared by every shape of that hull and growing with its vertex count, are where most of the bytes are.

---

### Contact queries

contact() on 20,000 random pairs of eight kinds (box, ellipsoid, round box, a 50-point hull, cone, cylinder, capsule, a 2,000-point hull), centres 0 to 1.5 apart, each pair placed at an offset from the origin. Each column compares with the same pair stored in double. Lengths are in the shapes' units, about 1 across. Lower is better everywhere.

- **dist err:** how far the distance moved, mean and max.
- **angle:** the largest angle between the normals, in degrees, where both overlap by over 1e-3.
- **flips:** pairs whose status changed (apart, touching, deep).
- **not conv.:** queries that stopped before their tolerance; double's count is in brackets.
- **input:** the largest move of a stored position.

| offset | stored | dist err mean | dist err max | angle max | flips | not conv. | input |
|---:|---|---:|---:|---:|---:|---:|---:|
| 0 | control: moved 1e-9 | 2.9e-10 | 1.0e-9 | 1.8e-3 | 0 | 9 (11) | 1.0e-9 |
| 0 | control: turned 1e-7 | 5.8e-9 | 5.8e-8 | 4.2e-3 | 0 | 9 (11) | 0 |
| 0 | float | 7.8e-9 | 7.5e-8 | 4.2e-3 | 0 | 8 (11) | 7.3e-8 |
| 0 | local | 6.6e-9 | 6.3e-8 | 3.7e-3 | 0 | 10 (11) | 0 |
| 0 | core | 5.9e-9 | 4.0e-8 | 2.8e-3 | 0 | 10 (11) | 0 |
| 100 | float | 9.5e-7 | 8.5e-6 | 0.23 | 0 | 6 (5) | 5.7e-6 |
| 100 | local | 6.6e-9 | 6.3e-8 | 4.2e-3 | 0 | 5 (5) | 0 |
| 10,000 | float | 9.7e-5 | 9.2e-4 | 180 | 2 | 5 (5) | 5.5e-4 |
| 10,000 | local | 6.6e-9 | 6.3e-8 | 4.7e-3 | 0 | 5 (5) | 0 |
| 10,000 | core | 5.9e-9 | 4.0e-8 | 4.7e-3 | 0 | 5 (5) | 0 |

Local storage moves the results by what the controls do, at every offset: errors of about 1e-8 against shapes about 1 across, no status flips, and as many unconverged queries as in double. The algorithms run in double on inputs that are only slightly moved, so nothing in them gets less robust.

Storing the position in float is another matter, because its rounding grows with the distance from the origin. 100 away it is off by 6e-6 and the normals of deep contacts turn by up to 0.2°. 10,000 away it is off by 5e-4, normals flip over in near-touching pairs, and contacts change status. That is the familiar large-world problem, and it comes from storing the position in float, not from computing in float.

---

### Manifolds

Each of the eight kinds rests on a ground box (10 by 1 by 10), 1e-3 deep, in random turns about the vertical with tilts up to 0.1°: 300 scenes per kind and offset. The columns compare with double. "Count changed" is the number of scenes whose manifold has another number of points; "point" is the largest move of a point against double's nearest point, matched on both points and the depth. Lower is better.

| offset | stored | face: count changed | face: point max | cap: count changed | cap: point max |
|---:|---|---:|---:|---:|---:|
| 0 | control: moved 1e-9 | 0 of 2,400 | 2.4e-9 | 0 of 2,400 | 2.2e-2 |
| 0 | control: turned 1e-7 | 0 of 2,400 | 3.7e-2 | 0 of 2,400 | 3.7e-2 |
| 0 | float | 0 of 2,400 | 1.2e-7 | 0 of 2,400 | 2.2e-2 |
| 0 | local | 0 of 2,400 | 1.2e-7 | 0 of 2,400 | 2.2e-2 |
| 0 | core | 0 of 2,400 | 3.5e-8 | 0 of 2,400 | 2.2e-2 |
| 0 | local, rotation not renormalised | 0 of 2,400 | 1.4e-7 | 121 of 2,400 | 0.80 |
| 10,000 | float | 0 of 2,400 | 1.3e-3 | 4 of 2,400 | 2.3e-2 |
| 10,000 | local | 0 of 2,400 | 1.2e-7 | 0 of 2,400 | 2.2e-2 |

On level ground both manifolds choose among tied points, so even the controls move a point by centimetres: a different corner of a tie, not a wrong answer. Float and local storage stay within the controls.

### The rotation

A rotation rounded to float is no longer unit length; it is off by up to about 2e-8. Used as it is, it makes the cap manifold give an upright capsule on the ground 3 points instead of 2, in 121 of 300 scenes. A capsule with its radius or half-length rounded changes nothing (checked separately). Renormalising the rotation in double when it is read back, one square root per shape, removes the effect entirely, so float storage must renormalise.

That the cap manifold reacts to a rotation 2e-8 off unit length at all is worth a look on its own (styx todo).

### The pose in double, the core in float

How much does the rotation's rounding add? Keeping the rotation in double too (the "core" rows) takes the largest distance error from 6.3e-8 to 4.0e-8 and the largest move of a manifold point from 1.2e-7 to 3.5e-8. Both are far inside the controls, so in accuracy the float rotation costs little. What decides it is elsewhere:

The pose is a simulation's state, written every step. A rotation stored in float is rounded at every write, so a solver's small increments (an angular velocity times the step under about 6e-8) are lost or drift, and every read needs renormalising. A double pose avoids all of that. The core is written once, when the shape is made, and only read afterwards, so its rounding happens once and never accumulates.

Memory: a double pose costs 16 bytes a shape more than a float rotation (about 96 against 80), which is small beside a hull's arrays.

---

### Hull generation

make_hull_data (default tolerance 1e-3) on 2,000 points, given in double and given rounded to float (what float-stored input gives). Offset 1000 moves every point by 1000 first, as world-space points stored in float would be. "gap" is the largest difference between the two hulls' support planes over 2,000 directions. "outside" is how far the furthest input point lies outside each build's hull. The lean hull leaves points out within its tolerance, so double's is not 0. ms is the build, the best of 7, the conversion included for float. Lower is better.

| input | offset | vertices double | vertices float | gap | outside double | outside float | ms double | ms float |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| on an ellipsoid | 0 | 1,392 | 1,392 | 3.5e-8 | 1.1e-3 | 1.2e-3 | 0.58 | 0.58 |
| on an ellipsoid | 1000 | 1,382 | 1,381 | 1.2e-3 | 1.1e-3 | 1.2e-3 | 0.55 | 0.55 |
| in a ball | 0 | 114 | 114 | 3.9e-8 | 0 | 3.1e-8 | 0.063 | 0.060 |
| in a ball | 1000 | 107 | 107 | 4.1e-5 | 0 | 3.9e-5 | 0.054 | 0.055 |
| box sides, 1e-9 noise | 0 | 78 | 70 | 3.3e-4 | 2.9e-4 | 1.9e-4 | 0.105 | 0.094 |
| box sides, 1e-9 noise | 1000 | 79 | 72 | 1.7e-4 | 4.2e-4 | 5.0e-4 | 0.099 | 0.098 |

Every build succeeded and each stayed within its tolerance of the input, so Quickhull is as robust on float-rounded input as on double. The hulls differ by the rounding where the simplification has a clear choice, and by up to its tolerance where it has many near-equal ones (the noisy box sides, where float's rounding puts the noise on exact planes). The conversion costs nothing measurable.

The climbing support walks a hull's adjacency, so it needs the hull to stay convex along its edges. On hulls built in double with tolerance 0 and stored in float (4,000 vertices on an ellipsoid; 1,978 on a sphere with 1e-3 noise), it found the same vertex as a scan of the rounded vertices in all 200,000 random directions, on both compilers.

---

### Speed

contact() over 4,000 of the pairs above, in ns per query; lower is better. "float, converted" means both shapes are stored as float and converted to double shapes at the start of each query, with the rotation renormalised. Ratio = float / double, above 1 = float slower.

| compiler | double | float, converted | ratio |
|---|---:|---:|---:|
| clang | 1,992 | 2,054 | 1.03 |
| MSVC | 2,261 | 2,355 | 1.04 |

The support's vertex scan over n vertices (x, y and z arrays), with float vertices converted on the load and the same loop either way. ns per scan, the best of 7, lower is better; ratio = float / double. The AVX loop is one chain, four lanes; the library's batch::furthest_along on doubles (two chains) is shown for scale.

| n | clang avx double | clang avx float | ratio | MSVC avx double | MSVC avx float | ratio | furthest_along, clang |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 16 | 2.7 | 3.3 | 1.22 | 3.1 | 3.7 | 1.17 | 3.3 |
| 64 | 8.1 | 11.0 | 1.35 | 10.1 | 11.9 | 1.18 | 8.6 |
| 512 | 75.6 | 90.2 | 1.19 | 127.9 | 132.1 | 1.03 | 56.5 |
| 4,096 | 581 | 675 | 1.16 | 1,012 | 999 | 0.99 | 503 |
| 1,048,576 | 188,618 | 187,665 | 0.99 | 276,282 | 251,312 | 0.91 | 252,024 |

Updating world bounding boxes of n boxes, as a broad phase does every step, in ns per shape; ratio = float / double. Each shape reads 128 bytes in double and 64 in float.

| n | clang double | clang float | ratio | MSVC double | MSVC float | ratio |
|---:|---:|---:|---:|---:|---:|---:|
| 1,024 | 2.52 | 2.56 | 1.02 | 8.82 | 9.62 | 1.09 |
| 1,048,576 | 14.2 | 10.0 | 0.71 | 9.06 | 9.76 | 1.08 |

Float storage doesn't make anything faster in cache. Converting per query costs 3-4%. The scan pays 16-35% for its conversions with clang below about 4,000 vertices. MSVC's slower double loop hides them. Float wins only where memory sets the pace. That happens over a million shapes in a loop that does little per shape (clang's bounds at 0.71), as in the packed float3 exploration. With MSVC the bounds loop does more work per shape, so even then it is no faster.

---

## Conclusion

Storing shapes in float and computing in double costs no robustness, as long as the position stays in double (or in float relative to a nearby double origin), and a float rotation is renormalised when it is read. The simplest form keeps the whole pose in double and stores only the core in float: it needs no renormalising, keeps a solver's state exact, and moves results least. Under those rules, contact queries, both manifolds, the climbing support and Quickhull all move only by what a 1e-7 turn in double does: errors of about 1e-8 relative to the shapes' size, no status flips, no extra unconverged queries, and no failed or invalid hulls. A position in float fails where it always does: 6e-6 off at 100 units from the origin, 5e-4 at 10,000, with normals flipping in near-touching pairs.

What it buys is memory. A shape takes 96 bytes instead of 128 (80 with a float rotation), and a hull's coordinates and normals take 41% of the bytes, 61% with its adjacency. It doesn't buy speed: conversion costs 3-4% per query, and the vertex scan is up to 35% slower in cache. Only streams over very many shapes, with little work per shape, get faster.

So float storage pays where memory is the constraint: many hulls, large scenes, or a compact file format (the binary scene format the packed float3 exploration pointed to). It doesn't pay for speed. Whether styx should offer it, as stored types beside the double ones or as the default, is the owner's decision.

## Left open

The next step is to compute in float where it doesn't hurt (owner 2026-12-19, not part of this first pass). Some computations are far less sensitive than others: for example the support scans, the broad bounds, the start of GJK, or the cap's outline clipping. Those could run in fp32, with fp64 kept for the sensitive ones, such as the signed volumes, EPA's closest face and the final depth. That needs per-step error measurements like the ones here.
