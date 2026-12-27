# float shapes exploration

Whether styx should store its shapes in fp32 and convert them to fp64 where a query reads them, with every computation still in double. A shape is all fp64 today: its position, rotation, radius and parameters, and its hull's vertices and normals. Storing them in float halves that memory, but every stored number is rounded once.

A float converts to a double exactly, so a float-stored shape read back is the double shape with each number rounded to float. `main.cpp` runs the library's queries on shapes stored that way and compares the results with the unrounded shapes. That covers what the rounding does to contact queries, both manifolds and hull generation, and whether they stay robust. It also times what the conversion costs.

Since this exploration, the library has float hulls (hull_dataf and polygon_hullf, made by make_hull_dataf and make_polygon_hullf, used through shape_hullf and shape_polygon_hullf), and the exploration stores its hulls with them. The rest of a shape (its pose and its core's numbers) is rounded by the exploration itself for the accuracy tables; the library keeps shapes all fp64 (see the conclusion).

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
python build.py explore float-shapes
python build.py explore float-shapes -Dcompiler=msvc
```

---

## What it showed

2026-12-19, on the owner's Zen 5 machine, both compilers, the exploration built for the native CPU; rerun the same day on the library's float hulls, which gave the same accuracy numbers to the last digit, and again on 2026-12-20 after the float builds (float hulls written from fp32 points, EPA allowing fp32's scale in its bound checks): the accuracy numbers again to the last digit, the timings below from that run. The accuracy numbers below are clang's. MSVC's random draws differ in the last digits (its libm), but its tables tell the same story: the same sizes of error, the same rows at zero, and the same capsule count changes.

### Sizes

Bytes as stored; lower is better.

| what | double | float |
|---|---:|---:|
| a hull of 1,421 vertices and 2,838 faces: coordinates and normals | 124,992 | 51,144 |
| the same hull with its adjacency and face edges (uint32, unchanged) | 187,440 | 113,592 |

A shape itself is 128 bytes in double; all in float it would be 64, with a double pose about 96. The hull's arrays, shared by every shape of that hull and growing with its vertex count, are where most of the bytes are.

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
| on an ellipsoid | 0 | 1,392 | 1,392 | 3.5e-8 | 1.1e-3 | 1.2e-3 | 0.42 | 0.42 |
| on an ellipsoid | 1000 | 1,382 | 1,381 | 1.2e-3 | 1.1e-3 | 1.2e-3 | 0.43 | 0.43 |
| in a ball | 0 | 114 | 114 | 3.9e-8 | 0 | 3.1e-8 | 0.033 | 0.033 |
| in a ball | 1000 | 107 | 107 | 4.1e-5 | 0 | 3.9e-5 | 0.031 | 0.032 |
| box sides, 1e-9 noise | 0 | 78 | 70 | 3.3e-4 | 2.9e-4 | 1.9e-4 | 0.059 | 0.060 |
| box sides, 1e-9 noise | 1000 | 79 | 72 | 1.7e-4 | 4.2e-4 | 5.0e-4 | 0.056 | 0.057 |

Every build succeeded and each stayed within its tolerance of the input, so Quickhull is as robust on float-rounded input as on double. The hulls differ by the rounding where the simplification has a clear choice, and by up to its tolerance where it has many near-equal ones (the noisy box sides, where float's rounding puts the noise on exact planes). The conversion costs nothing measurable. The builds take 0.5 to 0.75 of their time in the first run (2026-12-19); the cause was not traced.

The climbing support walks a hull's adjacency, so it needs the hull to stay convex along its edges. On hulls built in double with tolerance 0 and stored in float (4,000 vertices on an ellipsoid; 1,978 on a sphere with 1e-3 noise), it found the same vertex as a scan of the rounded vertices in all 200,000 random directions, on both compilers.

---

### Speed

contact() over 4,000 of the pairs above, in ns per query, the best of 7; lower is better. "core" is shapes with the library's float hulls and their other core numbers rounded, the pose double, read as they are. Ratio = core / double, above 1 = slower.

| compiler | double | core | ratio |
|---|---:|---:|---:|
| clang | 2,089 | 1,986 | 0.95 |
| MSVC | 2,292 | 2,356 | 1.03 |

support() on a placed hull shape, the double hull against the library's float hull, in ns per call, the best of 7; lower is better; ratio = float / double. The small hull scans its vertices, the large one climbs. Each compiler's own draws, so the vertex counts differ.

| hull | vertices (clang, MSVC) | clang double | clang float | ratio | MSVC double | MSVC float | ratio |
|---|---|---:|---:|---:|---:|---:|---:|
| 50 points in a ball | 27, 24 | 15.7 | 16.0 | 1.02 | 13.9 | 15.8 | 1.14 |
| 2,000 on an ellipsoid | 1,421, 1,402 | 36.1 | 40.7 | 1.13 | 49.2 | 52.2 | 1.06 |

The library's vertex scan, batch::furthest_along, over n vertices in x, y and z arrays of fp64 and of fp32 (widened as they load), in ns per scan, the best of 7; lower is better; ratio = float / double.

| n | clang double | clang float | ratio | MSVC double | MSVC float | ratio |
|---:|---:|---:|---:|---:|---:|---:|
| 16 | 3.3 | 4.1 | 1.22 | 3.4 | 4.2 | 1.26 |
| 64 | 8.5 | 12.0 | 1.41 | 8.9 | 11.8 | 1.32 |
| 512 | 57.9 | 89.5 | 1.55 | 74.4 | 85.0 | 1.14 |
| 4,096 | 489 | 704 | 1.44 | 625 | 671 | 1.07 |
| 1,048,576 | 227,206 | 191,029 | 0.84 | 201,218 | 176,794 | 0.88 |

Float storage doesn't make queries faster in cache, and doesn't make them measurably slower: contact() on float cores takes the same time as on double ones (0.95 to 1.03). The support pays for the widening where it reads many vertices: the climb on the large hull by 6-13%, and the library's scan by 22-55% with clang and 7-32% with MSVC while the vertices are in cache. The scan wins only where memory sets the pace, at a million vertices (0.84 to 0.88), as in the packed float3 exploration. Making the float scan itself cheaper (fp32 dot products, say) is mixed precision's question, below.

---

## Conclusion

Storing shapes in float and computing in double costs no robustness, as long as the position stays in double (or in float relative to a nearby double origin), and a float rotation is renormalised when it is read. The simplest form keeps the whole pose in double and stores only the core in float: it needs no renormalising, keeps a solver's state exact, and moves results least. Under those rules, contact queries, both manifolds, the climbing support and Quickhull all move only by what a 1e-7 turn in double does: errors of about 1e-8 relative to the shapes' size, no status flips, no extra unconverged queries, and no failed or invalid hulls. A position in float fails where it always does: 6e-6 off at 100 units from the origin, 5e-4 at 10,000, with normals flipping in near-touching pairs.

What it buys is memory: a hull's coordinates and normals take 41% of the bytes, 61% with its adjacency. It doesn't buy speed: contact() takes the same time, the climbing support on a large hull is 6-13% slower and the vertex scan up to about 55% slower in cache. Only scans over very many vertices get faster.

So float storage pays where memory is the constraint: many hulls, large scenes, or a compact file format (the binary scene format the packed float3 exploration pointed to). It doesn't pay for speed. The owner decided to offer it beside the double types (2026-12-19): the library now has float hulls, as the pose-in-double, core-in-float form, and the hulls are most of a shape's memory. A float header for the rest of a shape (its pose and core numbers in fp32) was tried and dropped: it would save 32 to 64 bytes of a shape's 128 at no measurable cost per query (contact() converting such a header per query took the same time), and only beat double in a stream over a million shapes doing little per shape. But a shape is small, so it stays all fp64 for consistency, and float storage is for hull data only (owner 2026-12-19). The exploration no longer measures it.

## Left open

The next step is to compute in float where it doesn't hurt (owner 2026-12-19, not part of this first pass). Some computations are far less sensitive than others: for example the support scans, the broad bounds, the start of GJK, or the cap's outline clipping. Those could run in fp32, with fp64 kept for the sensitive ones, such as the signed volumes, EPA's closest face and the final depth. That needs per-step error measurements like the ones here.
