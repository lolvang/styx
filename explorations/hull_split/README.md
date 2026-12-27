# Exploration: split hulls, big faces split recursively, with lowered corners

A face of many corners bends by the storage's rounding: up to about 6e-8 in fp32, about 1e-16 in fp64. The climb can then stop on such a face short of the true support, by up to about the bend times the face's radius over its edge length. This exploration fixes that in the hull's topology, without adding a point.

Every face of 5 or more corners gets one piece of 4 corners (or 3) spread evenly round it. Each arc of the rim between two of those corners, closed by their chord, is split the same way, until the pieces have at most 4 (or 3) corners. The climb then has chords across the face at every scale, about log N levels deep.

The split alone still leaves the surface folded inward at some chords: a piece's own corners can sit above the plane of the piece across its chord. The lowered variant moves each piece's own corners (all but its chord's ends), parents first, along the face's -normal until each lies on or under the parent's planes across that chord, in steps of the storage's rounding. The cap's edge is then shaved by a few roundings, and the surface is convex at every chord.

The double hull and the float hull get the same structure. The float hulls are the converter's on the split double hulls, and the lowered float hull is lowered again in fp32 after the conversion. The manifold must see the whole face, not one piece of it, so the experiment hook `helpers::temp_feature_face` (from [`hull_apex`](../hull_apex/README.md)) returns the whole face for any piece, with the face's normal.

Everything here is temporary. The hooks are globals in the library, marked EXPERIMENT, and are off by default.

## Files

`main.cpp` measures the library's split (helpers::hull_split_form, quads, with lowering), against the same hulls built with the experiment switch `helpers::temp_split_faces` off. It builds 32 hulls of each kind and size, the kinds and queries of [`float_builds`](../float_builds/README.md), in four variants:

```
D0   the double hull unsplit
D    the double hull as the library builds it: split and lowered
F0   D0 converted
F    D converted, its pieces' corners lowered again in fp32
```

The manifold has no hook: hull_feature picks the piece whose normal is closest to the direction, and its manifold is compared with the unsplit hull's, which uses the whole face. The tables: structure and build cost, convexity and the support's shortfall, the time of gjk_epa_contact and manifold, and the answers against D0, with which face the manifold's normal picks.

The first version of `main.cpp` had its own split, compared pieces of up to 4 and up to 3 corners, and gave the manifold the whole face through the hook `helpers::temp_feature_face`. Its results are kept under "First version" below; they are not reproduced by the current `main.cpp`.

## Running

```
python build.py explore hull-split quick
```

```
python build.py explore hull-split phases
```

```
python build.py explore hull-split trace
python build.py explore hull-split supports
python build.py explore hull-split stored
python build.py explore hull-split counts
python build.py explore hull-split profile across
python build.py explore hull-split float-build
python build.py explore hull-split rounded-copy
python build.py explore hull-split off-centre
```

trace runs the quick tables on copies of the hulls without their corners across (the plain climb, as before the check) and describes each split float hull's worst short direction above 2e-7: where the climb stopped, the furthest vertex, and the faces round the stop. supports times one support, plain against the library's climb, for random directions and directions near the cap. stored adds the check with each corner across looked up in the neighbour's list instead of stored. counts reports the climb's steps and reads per support. profile spends 4 seconds on supports near the cap of a split float 1024-prism, for a hardware-counter recording; `plain` instead of `across` drops the check. float-build times make_hull_dataf on vec3f points against the double build alone, with each one's scratch peak. rounded-copy times hull_rounded_copy against the build it copies (the table in "A rounded copy" below). off-centre slides a small box over a split prism's top cap and counts the manifold's points (the table in "A small box off the centre quad" below).

The second times the build's phases only (the table in "Build time" below), through the library's timing hook `helpers::temp_split_ticks`.

## Results in the library

Quick runs (128 queries) at v1 and v3, prisms only (spheres, ellipsoids and the noisy box have no face of 5 or more corners). All tests pass with the split on, at every level and on MSVC; one test changed, the comparison of the lean hull's face count with the polygon hull's, which now counts the faces before the split.

### The shortfall, as in the first version

The support's largest shortfall below the furthest vertex, relative to the largest coordinate, level v1. Lower is better.

| hull | F0 | F |
|---|---:|---:|
| exact prism 256 | 5e-6 | 2e-7 |
| exact prism 1024 | 2e-4 | 5e-8 |
| exact prism, resting 512 | 3e-5 | 3e-8 |
| exact prism, resting 1024 | 7e-5 | 8e-8 |

The same as the first version's quads. Memory, the moves (3e-7 in fp32, 8e-16 in fp64) and the contact times match it too: contact time 0.2 to 0.6 of the unsplit hull on resting exact prisms of 512 and 1024 points. make_hull_data takes 1.2 to 1.6 times as long with the split; the converter 7 to 25 times (it is cheap; the lowering normalises a plane per corner).

---

### Without the hook, the manifold gets small pieces

hull_feature picks the face whose normal is closest to the direction, not the face under the contact. On a split cap every piece's normal is the face's plus noise, and a thin piece's is the noisiest, so the pick among them is close to random and leans to the thin pieces at the rim. Which face the manifold's normal picks on D, of 128 queries at v1:

| hull | top piece | other pieces of the face | side faces |
|---|---:|---:|---:|
| prism, resting 128 | 4 | 60 | 0 |
| prism, resting 256 | 24 | 40 | 0 |
| prism, resting 64 | 42 | 22 | 0 |
| exact prism 256 (random pairs) | 1 | 26 | 37 |

The resting stacks rest within 0.3 of the centre of a cap of radius 0.8, so these contacts are close to centred. The manifold then differs from the unsplit hull's in point count in 26 to 63 of 128 resting queries (F against D0: at most 5), and where both have 3 or more points its area drops to almost 0 at worst: a sliver's points lie nearly on a line. On random pairs 10 to 50% of the compared manifolds lose more than 10% of their area.

manifold() gets much faster, 0.01 to 0.2 of the time on resting stacks, but mostly because it clips a few points of a sliver instead of a whole cap of up to 1024.

So the split needs the face choice decided another way: the hook's whole face, or every piece given the whole face's normal so that the pieces tie and the first piece, in the face's place, wins.

---

### Every piece with its face's normal: the first piece every time

The library now gives every piece of a split face the whole face's normal. hull_feature's search takes the lowest index on a tie, at every level and on the float arrays too (batch::furthest_along), and the face's first piece keeps the face's index, below every other piece. The table above's runs again, which face the manifold's normal picks on D, of 128 queries:

| hull, level v1 | top piece | other pieces of the face | side faces |
|---|---:|---:|---:|
| prism, resting 64 | 64 | 0 | 0 |
| prism, resting 128 | 64 | 0 | 0 |
| exact prism, resting 1024 | 64 | 0 | 0 |
| exact prism 256 (random pairs) | 27 | 0 | 37 |

No other piece is picked on any hull, at v1 or v3. On the resting stacks the manifold's point count now matches the unsplit hull's in every query.

The manifold is smaller, as expected from a quad in place of the whole cap: the top quad covers 2/pi, about 64%, of a round cap, and when both shapes' faces are quads their overlap is smaller still. Where both manifolds have 3 or more points, the split hull's area over the unsplit one's is at least 0.2 to 0.46 on the resting stacks, and below 0.9 in 46 to 64 of the 64 compared. On random pairs, 7 to 19 of 128 manifolds differ in point count and about half of those compared lose more than 10% of their area. The manifold now grows the quad where the other feature reaches, which recovers much of this ("The face grown where the other feature reaches, a level per frame" below).

manifold() is much faster on large caps: 0.01 to 0.05 of the unsplit hull's time on resting exact prisms of 512 and 1024 points (3 µs against 200 to 240 µs), 0.14 to 0.17 on random pairs of 1024-prisms. The shortfalls, memory and contact times are unchanged by the normals.

---

### Why the split float hull still falls short by up to 1e-6

The lowering makes the stored cap convex: no vertex lies above the true plane of any piece. But a quad's four corners round to fp32 independently, so it bends by up to about 6e-8, and the climb has no edge to a quad's opposite corner. In every traced case (512-corner exact prisms, directions within 1e-7 to 6e-7 of the cap's normal) the climb stops at a corner of the top quad whose neighbours are all lower, while the opposite corner of one quad round it is about 1e-8 higher. That miss is the size of the bend, as expected. But the missed corner is a gateway: past it the cap keeps rising toward the furthest vertex 112 rim steps away, and the shortfall is the direction's tilt times that distance, 2e-7 to 1e-6.

A climb can stick wherever a quad's bend outweighs the gain along one rim edge, so the remaining shortfall is again bend × diameter / edge, at far fewer places than on the unsplit cap. The recursion makes three or four rings of quads before its last triangles, so these places are everywhere on the cap. Triangles have no hidden corner, which is why the triangle version of the split left no shortfall.

### The fix: the climb reads the corners across its faces

Since every face has at most 4 corners, the only corner of a face round v that v has no edge to is the one across a quad. Each solid hull with faces of 4 corners now stores it per neighbour slot: for the neighbour w at entry k of v's list, the neighbour after v round w (hull_data's and hull_dataf's vertex_across, filled by helpers::hull_form_across at build and copied by the converter). On a triangle that entry is a neighbour of v, which does no harm. Where the climb stops it reads these corners too, and climbs on from a higher one (helpers::hull_climb, both types). A hull of triangles stores nothing and climbs as before.

Testing only the face at the best neighbour, the two faces on that edge, was tried and dropped: it left shortfalls of 1e-8 to 8e-8 and one or two early EPA stops in a few rows. The quad that hides the higher corner is the top quad, which spans the cap, so its fold (about 3e-8) outweighs the slope along it. Its near corners were 1.6e-8 below the stop while the best neighbours were 1.2e-8 below, so it was not the face at the best neighbour.

With every face checked, the split float hull's shortfall is 0 on every hull at v1 and v3, and EPA never stops early:

| hull | contact ns, plain → library (v3) | plain → library (v1) | early EPA stops of 128, plain → library (v3, v1) |
|---|---:|---:|---|
| prism, resting 128 | 1834 → 1901 | 2211 → 2541 | 0 → 0, 4 → 0 |
| exact prism 512 | 3686 → 3867 | 3687 → 4053 | 2 → 0, 1 → 0 |
| exact prism 1024 | 5004 → 4917 | 4746 → 5045 | 0 → 0, 0 → 0 |
| exact prism, resting 256 | 2657 → 2916 | 2688 → 2964 | 5 → 0, 6 → 0 |
| exact prism, resting 1024 | 3656 → 4149 | 3688 → 4103 | 3 → 0, 2 → 0 |

ns per gjk_epa_contact on the split float hull, best of 5, lower is better; plain is the climb without the corners across. Contact takes 1.0 to 1.15 times as long on big-capped prisms, part of it EPA running longer on exact supports. The first version of the check looked each corner up in the neighbour's list and took 1.2 to 1.45 times as long.

One support, the cost of the lookup against the stored corner:

| exact prism 1024, v3 | plain | across, looked up | across, stored (library) |
|---|---:|---:|---:|
| near the cap | 69 to 81 | 93 to 111 | 77 to 93 |
| random | 58 to 59 | 78 | 63 to 64 |

ns per support, best of 5, two runs, lower is better. A recording of supports near the cap (pmc, Zen 5) ran at 3.4 instructions per cycle with 0.7% of branches mispredicted, so the check costs instructions rather than stalls: the stop has 4 to 11 neighbours near a split cap, and each has a corner across to read. Storing the corner removes the search; a SIMD search (one compare of 8 entries) only took 92.5 to 88.9 ns.

The price is memory: one uint32 per neighbour slot, about +30% of a split hull's bytes (18 KB on a 58 KB float 1024-prism).

---

### The float build from vec3f points

make_hull_dataf on vec3f points widens them into scratch, runs the double build there and converts the hull into out. Against make_hull_data on the same values as fp64 points (v3, Zen 5, 2026-12-20):

| kind | points | vertices | double µs | float µs | float / double | convert µs | scratch peak double KB | scratch peak float KB |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| sphere | 1024 | 910 | 276–308 | 274–306 | 0.99 | 11 | 766 | 915 |
| sphere | 4096 | 2085 | 848–931 | 809–918 | 0.95–0.99 | 27–29 | 2428 | 2825 |
| noisy box | 4104 | 8 | 58–78 | 61–82 | 1.04–1.05 | 0.2 | 1005–2198 | 1133–2326 |
| exact prism | 1024 | 1024 | 311–326 | 301–324 | 0.97–0.99 | 14–15 | 909 | 1096 |
| exact prism | 4096 | 4096 | 1605–1750 | 1601–1748 | 1.00 | 68–71 | 4963 | 5712 |

µs per hull, best of 5 over 32 hulls, two runs, lower is better; float / double below 1 = the float build faster. Scratch peak: the scratch arena's high water for one build, KB, lower is better.

The time is the double build's: the conversion is 2 to 4% of a build, inside the noise. The cost is scratch: 15 to 20% more at its peak on hulls with many vertices, from the widened points (24 bytes each) and, mostly, the double hull held in scratch until it is converted.

The float build then wrote its layout straight from the shared form (helpers::hull_form_leanf and hull_form_polygonsf), with no double hull: the same hull bit for bit, the same time, less scratch.

| kind | points | vertices | scratch peak double KB | float, converted KB | float, direct KB |
|---|---:|---:|---:|---:|---:|
| sphere | 1024 | 910 | 766 | 915 (+19%) | 876 (+14%) |
| sphere | 4096 | 2085 | 2428 | 2825 (+16%) | 2735 (+13%) |
| noisy box | 4104 | 8 | 1005–2198 | 1133–2326 | 1133–2326 |
| exact prism | 1024 | 1024 | 909 | 1096 (+21%) | 1028 (+13%) |
| exact prism | 4096 | 4096 | 4963 | 5712 (+15%) | 5441 (+10%) |

KB, the scratch arena's high water for one build, lower is better; in brackets the increase over the double build. The time stays 0.92 to 1.09 of the double build's over four runs, inside the noise.

What is left of the gap is the widened points (24 bytes per point; all of it on the noisy box, whose hull has 8 vertices) and the fp64 copy of the vertices and normals, which the fp64 lowering of the split pieces and the error measures need.

---

### A rounded copy

hull_rounded_copy moves a built hull so that the hull rounded by a radius has its centre of mass at the origin. It walks the faces, edges and corners for the rounded hull's volume and first moment, then writes the shifted vertices. Its cost against the build it copies, from `rounded-copy`:

| kind | points | vertices | build | copy | copy / build | refine |
|---|---:|---:|---:|---:|---:|---:|
| sphere | 256 | 254 | 85.1 | 67.7 | 0.79 | 34.5 |
| sphere | 1024 | 910 | 329.5 | 242.9 | 0.74 | 110.2 |
| sphere | 4096 | 2085 | 951.4 | 561.2 | 0.59 | 266.7 |
| noisy box | 264 | 8 | 8.4 | 1.1 | 0.13 | 0.3 |
| noisy box | 1032 | 8 | 28.4 | 1.1 | 0.04 | 0.3 |
| noisy box | 4104 | 8 | 107.1 | 0.9 | 0.01 | 0.4 |
| exact prism | 256 | 256 | 78.9 | 32.3 | 0.41 | 8.8 |
| exact prism | 1024 | 1024 | 311.6 | 124.9 | 0.40 | 41.3 |
| exact prism | 4096 | 4096 | 1631.1 | 584.0 | 0.36 | 226.3 |

Legend: µs per hull, best of 5 over 32 hulls (clang, native level, pinned to one CCD), lower is better. copy / build is the copy's cost in builds, below 1 = cheaper than the build. refine is refine_mean_width alone, which walks the same edges with one arctangent each.

A copy costs 0.6 to 0.8 of a build on a hull of many small faces and about 0.4 on the prism, whose build is the slower part. On hulls with few vertices it costs almost nothing. It is two to three times refine_mean_width's walk: the corners need each face's angle at them, two more arctangents per edge, and every face, edge and corner adds to the first moment. A copy is made once per hull and radius, not per build or query.

Where the time went, measured part by part on the 910-vertex sphere before the walk dropped the second moments (µs per hull, lower is better): 310 in all, of which the face lists 24, the corner twins 47, the arctangents 57 (8172 calls, about 7 ns each), the second moments 73 and the rest of the walk's arithmetic about 110. The copy needs only the volume and first moment, so its walk now skips the second moments, 24 to 30% of it; shape_mass_properties keeps them. Each edge's sine and cosine come from the normals' dot products rather than from the angle; computing them from the angle cost another 5 to 10%.

### A small box off the centre quad

The manifold gets a split cap's first piece, the quad of corners spread evenly round it, which covers 2/pi of a round cap. A small box resting on the cap but off that quad then gets no clipped points, and the manifold falls back to the contact's own point. `off-centre` shows it: an upright prism of radius 0.8 and height 1, and a cube 0.01 deep in its top cap, turned to face one of the quad's edges and slid along the line through that edge's middle, from the centre out towards the rim. The quad's edge is at 0.566 from the centre.

| box half | d | where | unsplit points | unsplit area | split points | split area |
|---:|---:|---|---:|---:|---:|---:|
| 0.04 | 0.000 | inside | 4 | 0.56 | 4 | 0.56 |
| 0.04 | 0.546 | across the edge | 4 | 0.56 | 4 | 0.47 |
| 0.04 | 0.566 | across the edge | 4 | 0.56 | 4 | 0.28 |
| 0.04 | 0.616 | outside | 4 | 0.56 | 1 | 0 |
| 0.04 | 0.683 | outside | 4 | 0.56 | 1 | 0 |
| 0.04 | 0.755 | outside | 4 | 0.56 | 1 | 0 |
| 0.10 | 0.000 | inside | 4 | 0.81 | 4 | 0.81 |
| 0.10 | 0.516 | across the edge | 4 | 0.81 | 4 | 0.63 |
| 0.10 | 0.566 | across the edge | 4 | 0.81 | 4 | 0.40 |
| 0.10 | 0.676 | outside | 4 | 0.81 | 1 | 0 |
| 0.10 | 0.695 | outside | 4 | 0.81 | 1 | 0 |

Legend: d is the box's centre's distance from the cap's centre; points is the manifold's point count, 4 at best; area is the manifold's area over the box's footprint, higher is better. Even the unsplit manifold stays under 1 because the contact margin of 0.01 turns the box into a rounded box shrunk by 0.01 on each side, whose corners the points are. The 1024-point prism gives the same table as this 256-point one, and so does swapping the shapes (the box's face as the reference, the quad clipped to it), up to 0.01 in area.

Once the box is fully outside the quad, it rests on one point and is free to rock and spin. A box across the edge keeps 4 points, but on the part over the quad only, so it is held on one side. Taking a fixed number of rings of pieces round the quad would leave a sliver at the rim, R (1 - cos(pi / m)) deep for an inscribed polygon of m corners, and pay for all its corners on every contact.

### The face grown where the other feature reaches, a level per frame

manifold() now grows a lean hull's face before clipping (helpers::refine_feature). Each edge of the face with a point of the other feature beyond it gives way to the piece across it, when that piece lies in the face's plane: a piece of the same split face rather than a real neighbour at an angle. A corner counts as in the plane down to 1e-10 of the hull's size under it for double hulls and 1e-5 for float hulls, room for the lowering. Growth goes level by level, each new edge tested once, so the face stays one convex polygon: whole where the other feature is and coarse elsewhere. Flat hulls are left as they are, since their two faces share every edge in one plane. When both faces are split, A is grown against B, B against the grown A, and A once more if B grew.

How deep a face may grow is kept from frame to frame in manifold_history, one depth per shape. Without a history it is 0: the quad, and only a test of whether growing would help. A face cut short by its depth, with an edge left that has a point of the other feature beyond it and a piece of the same face across it, asks for one level more next frame, up to manifold_options::refine_depth_most (6). A face that encompasses the other feature, or whose edges with points beyond are its real edges, keeps its depth, so a centred stack stays at 0. A higher depth costs nothing where nothing reaches past the face, since only edges with points beyond grow, so the depth never comes down while the contact lasts. refine_corners_most (32) bounds the grown face; reaching it counts as done. While a depth is rising, the pose shortcut doesn't reuse last frame's points, so a resting pair still reaches its deeper face.

`off-centre` runs the box above frame by frame with its history fed back (the pose shortcut, the warm query and the pecking order off, so frames differ only by depth). The first frame is as in the table above; it settles in 2 or 3 frames, counting the first, with 4 points and the unsplit area at every position, on both prisms and both ways round. The `quick` comparisons now take each manifold settled the same way, and time it settled: given its last history, with the pose shortcut off. At v1, double hulls, exact 1024-prisms:

| | manifold ns, resting | below 0.9, resting | frames, resting | manifold ns, random | counts differ, random | below 0.9, random | frames, random |
|---|---:|---:|---:|---:|---:|---:|---:|
| first piece only | 3153 | 55 of 64 | 1 | 3991 | 17 of 64 | 21 of 45 | 1 |
| grown every frame to 32 corners | 6543 | 19 of 64 | 1 | 4837 | 1 of 64 | 27 of 58 | 1 |
| a level per frame, settled | 6348 | 19 of 64 | 4 | 4691 | 1 of 64 | 26 of 58 | 6 |

Legend: manifold ns is manifold()'s time per query on the split double hull, lower is better; the unsplit hull's is about 267000 on the resting 1024-prisms and 38000 on random pairs of them. Below 0.9: queries whose manifold area is under 0.9 of the unsplit hull's, of those where both have 3 or more points, lower is better. Counts differ: queries whose point count differs from the unsplit hull's, lower is better. Frames: the most frames a manifold took to settle, counting the first. Resting: the stacked exact prisms; random: random pairs of exact prisms. The middle row is the version before this one, which grew every frame to 32 corners with no history.

Settled, the manifold is as good as growing every frame and costs the same, as it rebuilds the face to its depth each frame. What the history buys is the frames that don't need it: a new contact's first frame costs the quad, and a pair whose faces encompass each other never grows. The settled cost of two big caps is the 32-corner bound; a budget sweep of the every-frame version gave, on the resting 1024-prisms, 4.3, 6.5, 13.6 and 131 µs and 28, 19, 16 and 2 of 64 below 0.9 for 16, 32, 64 corners and no bound.

What is left comes from the test using the other feature's points: where both faces are still coarse, neither has a point beyond the other's edges, so neither grows, although their whole faces overlap further. Testing against the other shape's support along each edge's outward direction would see that, at the cost of a support query per edge tested.

The growth itself, timed on its own as the two feature lookups with and without it (64 queries, best of 7, ns per query, lower is better): a small box on the cap adds 0 to 150 to lookups of 170 to 610, and two split caps grown to 32 corners each add 2200 to 4300 to lookups of 300 to 1150. A narrower test was tried and dropped: each new edge testing only the other's points beyond the edge it grew across (a bit mask per edge). It made two caps slower, 4300 to 6800, because the subset needs every candidate tested, where the plain test stops at the first point beyond, and near the rim most points stay candidates.

### Build time

The phases of one build, in µs per hull, best of 20 rounds of 32 hulls, at v1 (AVX2) after the changes below; lower is better. "Unsplit" and "split" are make_hull_data with the split off and on; the next five columns are the split build's phases; the last three are make_hull_dataf on the unsplit hull, on the split hull, and its lowering alone.

| hull | unsplit | split | split form | copy | lowering | neighbours, edges | starts | convert unsplit | convert split | its lowering |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| sphere 512 | 153 | 155 | 0.11 | 0.97 | 0.01 | 7.9 | 3.0 | 3.3 | 3.3 | 0.04 |
| prism 16 | 1.49 | 1.81 | 0.12 | 0.02 | 0.11 | 0.14 | 0.14 | 0.07 | 0.26 | 0.20 |
| prism 64 | 5.6 | 6.7 | 0.35 | 0.05 | 0.58 | 0.46 | 0.43 | 0.15 | 1.05 | 0.90 |
| exact prism 256 | 51.7 | 56.6 | 1.35 | 0.22 | 2.8 | 1.9 | 1.5 | 0.56 | 5.9 | 5.1 |
| exact prism 1024 | 239 | 259 | 6.1 | 1.5 | 16.3 | 9.5 | 6.0 | 3.6 | 32.0 | 27.7 |

The split adds 8 to 11% to make_hull_data on large prisms and 20 to 25% on small ones, where it is a fraction of a microsecond; a hull with no face of 5 or more corners pays nothing. The lowering is most of it. The conversion takes 3 to 9 times as long as on the unsplit hull, but stays an eighth of the build.

Before the changes, the split added 20 to 25% on a 1024-prism (lowering 35 to 38 µs) and the converter's lowering took 38 to 47 µs. What changed:

- The planes through a chord are built once per piece and left unnormalised; a corner's move along the normal is its height over a plane divided by the plane normal's part along the face normal, with no square root.
- One rounding step is done on the bits rather than with std::nextafter.
- A piece split from an arc is found in a doubled copy of the face's ring, not a copied arc.
- The converter finds a piece's last corner as the neighbour before its second round its first, and its parent's corners the same way, so each piece takes 4 neighbour scans in two independent pairs instead of up to 6 in a chain. This saved little: the walks cost about 8 µs on a 1024-prism, the planes 3 and the fp32 lowering itself the rest, about 15 ns per corner.

Tried and dropped: moving each corner half or one rounding further than the planes need, so the rounding after the move never leaves it above and the stepping loop never runs (about half the corners take one step). It saved about 4 µs per pass on a 1024-prism, but the corners moved twice as far (3e-7 to 6e-7 in fp32) and the float hull's shortfall rose from 2e-8 to 1e-7, since a further lowered corner bends the cap more.

## First version


Quick runs (128 queries) at v1 and v3. Spheres, ellipsoids and the noisy box have no face of 5 or more corners and are unchanged; the tables below are prisms.

### Triangles with lowered corners leave no shortfall in fp32

The support's largest shortfall below the furthest vertex, relative to the largest coordinate, level v1. Lower is better; 0 means the climb found the true support for every direction.

| hull | F | FS quads | FL quads | FS triangles | FL triangles |
|---|---:|---:|---:|---:|---:|
| exact prism 128 | 9e-7 | 2e-7 | 5e-8 | 2e-7 | 0 |
| exact prism 256 | 5e-6 | 4e-6 | 2e-7 | 4e-6 | 0 |
| exact prism 512 | 6e-6 | 1e-6 | 2e-8 | 6e-6 | 0 |
| exact prism 1024 | 2e-4 | 3e-5 | 5e-8 | 6e-6 | 0 |
| exact prism, resting 1024 | 7e-5 | 3e-5 | 8e-8 | 6e-6 | 0 |
| prism 256 (148 vertices) | 5e-6 | 1e-6 | 2e-7 | 5e-6 | 0 |

FL with triangles is 0 on every row at both levels, and so is its convexity check: no vertex stands above any piece's plane. With quads the lowering takes the shortfall to the quads' own bend, a few times 1e-8. The plain split helps less than expected: its slivers' planes, taken from rounded corners, are tilted enough that vertices stand up to 1e-3 above them (FS above, exact prism 1024).

The double hulls are within a few roundings either way: D up to 3e-15, DL up to 3e-15 at v1 and 1e-16 at v3. That residue was not traced; it is at fp64's noise and under any threshold the climb's callers use.

---

### The lowering is a few roundings

Each lowered corner moved by at most 3e-7 of the largest coordinate in fp32 (FL) and 9e-16 in fp64 (DL), with quads or triangles. Almost every rim corner moves: 1006 of 1024 on the exact 1024-prism in FL. Against D, FL's distances differ by at most 5e-7 and its normals by 3e-5, with no status flips. F, whose climb stops short, differs by up to 4e-5 in distance on resting exact prisms.

---

### Memory

Bytes of the split hull over the hull it was split from, FS over F (DS over D is within 0.02). Lower is better; the lowered hulls are the same size as the split ones.

| hull | quads | triangles |
|---|---:|---:|
| prism 16 | 1.25 | 1.31 |
| exact prism 128 | 1.48 | 1.66 |
| exact prism 256 | 1.40 | 1.70 |
| exact prism 512 | 1.45 | 1.72 |
| exact prism 1024 | 1.50 | 1.73 |

That is the exception lists' 1.5 to 1.6 on turned prisms ([`exception_lists`](../exception_lists/README.md)) for quads, a little more for triangles. The vertices stay as they are; the extra bytes are the pieces' normals and edges and the chords in the neighbour lists. The largest neighbour count grows from about 4 to 12 (quads) or 18 (triangles) on a 1024-prism.

---

### Faster on large caps

ns per gjk_epa_contact on resting exact prisms, best of 5, as a ratio to the unsplit hull (DL/D, FL/F). Below 1 is faster. Quick runs are noisy by 20 to 30% on small hulls.

| hull | DL/D v1 triangles | FL/F v1 quads | FL/F v1 triangles | FL/F v3 triangles |
|---|---:|---:|---:|---:|
| exact prism, resting 256 | 0.51 | 0.77 | 0.73 | 0.68 |
| exact prism, resting 512 | 0.29 | 0.59 | 0.54 | 0.63 |
| exact prism, resting 1024 | 0.22 | 0.50 | 0.40 | 0.49 |

The chords let the climb cross a big cap in a few steps instead of walking its rim. On random prism pairs and small prisms the ratios stay within the noise. FL makes more support calls than F on resting stacks (27 against 17 per query on the 1024-prism) and is still faster.

---

### Smaller checks

The manifold() hook works: DS and DL give the same manifold counts as D on every query, and FS and FL within one or two of F's. cap_manifold walks vertices, so it sees the lowered corners: FL's cap counts differ from D's in up to 10 of 128 resting queries on the 256-prism with triangles at v1 (F: 1), and in at most 2 elsewhere. EPA stopped early in at most 6 of 128 queries for any variant, as for F.

The split step costs 0.15 to 0.5 of make_hull_data. The lowering, unoptimised, costs 15 to 20 times the converter; it normalises a plane per corner and parent corner.

### Conclusion of the first version

Splitting big faces into triangles and lowering each piece's own corners under its parent's planes makes the float hull convex across the face: the climb's shortfall is 0 on every hull measured, at a shape change of a few roundings. It needs no extra point and no list beside the hull, gives the double and float hull the same topology, costs about 1.7 times the hull's memory (quads: 1.5, with shortfalls of a few times 1e-8), and halves contact time on large resting caps.

Open: cap_manifold's counts move with the lowered corners on resting stacks; the residue of 3e-15 on double hulls; the lowering's cost; and rounded boxes and capsules, which this run does not build.
