# Exploration: the cap manifold

The library's contact manifold takes one feature per shape from the contact normal, a face, an edge or a point, and clips one against the other. A hull whose contact spans several faces gets one of them: a 256-point sphere lying on the ground covers about a quarter of its true contact (explorations/manifold_face). Three patches grew round that: the 25-degree window for flat features, the hysteresis on the reference face, and the cut at the margin for faces within about 11.5 degrees.

This exploration replaces the face with the cap: the part of each core within reach of the other shape, found from the shape's own geometry. It is what a manifold built by sampling the support function tries to find without knowing the shape.

## The algorithm

Two convex shapes touch where the gap between their surfaces, along the contact normal, is at most the margin. The gap is convex, as A's surface facing B is a convex function over the contact plane and B's a concave one, so the set where it is within the margin is one convex region. Where the gap is within the margin, each surface lies at most w above its own deepest point towards the other, w being the margin less the cores' distance along the normal. So each core's cap, its part in a slab of depth w under its support plane, holds every point of the contact.

```
contact( a, b )                       normal n, from B towards A
w = margin + radii - ( A's support along -n - B's support along n ) . n
capA = cap( core of a, -n, w )        points, edges and surface planes in the slab
capB = cap( core of b, +n, w )
R = outline( capA ) clipped by outline( capB ), on the contact plane
for each plane pa of capA, pb of capB:
  clip R to pa( q ) - pb( q ) <= margin + radii     the gap is the largest of these
candidates = R's corners
           + each cap's points inside the other's outline, gap within the margin
           + crossings of capA's edges with capB's edges, gap within the margin
heights over each candidate from the planes: A's lower surface the highest of capA's planes,
B's upper the lowest of capB's
keep four as the library does: the deepest, the furthest, the largest triangle, the furthest out
```

A hull's cap comes from a walk over its neighbours from the support vertex: the vertices in the slab, the points where their edges leave it, those edges, and the planes of the triangles round each vertex that face the other shape, each triangle taken once from its lowest-numbered corner in the slab. A box's cap comes from its corners, edges and the faces facing the other shape. Here only hulls and boxes get caps; other pairs fall back to the library's manifold.

Three things in this differ from the first design, and each was found by a failing case:

- **The slab's depth comes from the supports.** The bound needs the distance to be the difference of the two support values along the normal; contact()'s distance, from MPR, only approaches it.
- **The clip uses every pair of planes, not one cut along the outline.** Each cap rises up to w over its outline, so the outline's corners can lie up to twice w beyond the margin and the region within it wholly inside. A cut that only walks the outline then lost the region.
- **The caps' points and their edges' crossings are candidates too.** A steep side crosses the slab's floor just outside the face it bounds, so the region's corners sit at the margin and the deep corners of a face only inside it. Where an edge of one shape lies across an edge of the other, the deepest point is where they cross, seen along the normal, and nowhere else.

The cut at the margin also needs room: the slab's floor lies exactly at the margin, so the region's corners there sit at the cut to within rounding and were kept or dropped at random. The cut sits a hundred times the slab's tolerance above it.

## Running

```
python zig.py explore manifold-cap -Doptimize=ReleaseFast
```

```
python msvc.py explore manifold-cap
```

Arguments go through `-Dpargs=` (`noprune` clips by every pair of planes, for comparison): `small` for a smoke run, `profile` for the caps' sizes per call, `debug` and `pairs` for traces of single cases, `warm` for the reduction given the frame before's points, `cores` (with `small` after it for a smoke run) for the other core shapes, `cores cost` for their cost table alone, `matrix` (with `small` after it for a smoke run) for the option matrix, `cores pmc [kind]` for a sampling profiler (about 10 seconds of the cap manifold alone, all kinds or one, such as `cylinder` or `pairs`). `scene [file]` writes a scene file (styx's scene_file.h) of four hull kinds resting on the ground, a frame per manifold and hull (the face manifold's four first), each a titled close-up from above with its own camera and the hull see-through, so the contacts under it show; for a renderer such as charon (`charon manifold_cap.scene cap.png --sheet=4 --size=600x450` puts the face manifold's row over the cap's).

The keys are gone from the code (the section "Keys dropped"): the sections on feature keys, stored ids and keeping last frame's keys are the history that led there, and their arguments (`ids`, `build`, `warm pos`, `nokeys`) no longer exist.

## Results

2026-12-16, clang at native (Zen 5), unpinned. The hull kinds are those of explorations/manifold_face (points on a sphere, an ellipsoid, a cloud in a cube, a scanned box with exact corners, a 32-gon prism) and a noisy box, the scanned box with its corners off by up to 1e-4 too, so no point is a corner. Margin 1 cm.

### Resting

A hull rests on a ground box with one face turned down, tilted, 1 mm deep; 2,000 poses per row. The true contact is the hull's part within the margin of the ground, which is exactly the hull's cap; so these rows say the cap is found right, and the other scenes carry the comparison.

| kind | tilt | area, library | area, cap | held, library | held, cap | true holds |
|---|---|---|---|---|---|---|
| sphere 64 | 0 | 0.459 | 0.769 | 61.3 | 91.4 | 82 |
| sphere 256 | 0 | 0.221 | 0.651 | 51.3 | 96.8 | 99 |
| sphere 256 | 8 | 0.272 | 0.613 | 42.8 | 86.2 | 78 |
| ellipsoid 128 | 0 | 0.223 | 0.646 | 19.3 | 66.1 | 9 |
| cube cloud | 1 | 0.550 | 0.825 | 50.5 | 83.9 | 15 |
| scanned box | 1 | 1.000 | 1.000 | 100.0 | 100.0 | 19 |
| noisy box | 0 | 0.500 | 1.000 | 0.0 | 100.0 | 100 |
| prism 32 | 0 | 0.589 | 0.883 | 100.0 | 100.0 | 100 |
| prism 32 | 3 | 0.736 | 0.829 | 100.0 | 92.6 | 22 |

Legend: area is the points' area seen from above over the true contact's (1 is all of it, higher is better). Held is the percent of the poses the true contact holds up (the centre of mass over it by 1 mm) that the points hold up too (higher is better). True holds is the percent of poses the true contact holds up.

The cap gets more of the contact on every kind, 1.5 to 3 times the library's area on curved hulls, and the noisy box rests on its whole side where the library rested on a sliver and never held it up. The area stays under 1 because four points span less than the region. Of the 28 rows, three hold the hull up a little less often: the prism at 3 and 8 degrees (92.6 and 97.0% against 100) and the noisy box at 1 degree (98.7 against 100). There the reduction to four chose the region's corners at the margin over the cap's own corners.

---

### Stable

A hull rests on the ground 1 mm deep, and over 200 frames it wobbles by up to 0.5 degrees and turns 0.05 degrees per frame about the vertical; 20 hulls per kind.

| kind | jump, library | jump, cap | big, library | big, cap | flicker, library | flicker, cap |
|---|---|---|---|---|---|---|
| sphere 256 | 1.52 | 5.34 | 0.5% | 4.3% | 0.0% | 0.0% |
| ellipsoid 128 | 0.66 | 6.12 | 0.1% | 4.4% | 0.0% | 0.0% |
| cube cloud | 3.71 | 12.38 | 3.0% | 15.5% | 0.6% | 0.0% |
| scanned box | 21.97 | 22.14 | 30.1% | 30.1% | 0.0% | 0.0% |
| noisy box | 34.18 | 31.51 | 32.5% | 39.0% | 4.1% | 0.0% |
| prism 32 | 0.75 | 2.91 | 0.0% | 2.3% | 0.0% | 0.0% |

Legend: jump is the largest move of a point from one frame to the next (to the nearest point of the frame before) over the largest move of a hull vertex, mean over frames (1 = the points move with the hull, lower is better). Big is the percent of frames where that ratio is above 10, flicker the percent whose point count changes (lower is better for both).

This is where the cap loses. The library's points are vertices and clip points, which move with the hull. The cap's are mostly corners of the region at the margin, and on a nearly flat contact a small tilt moves the line where the gap reaches the margin far: its slope is the tilt. On curved hulls the points move 4 to 6 times as far as the hull, against about 1 for the library. The boxes jump about as much under both. The count never flickers, as the cap always has four points.

---

### Pairs

Two random hulls of the kinds above in random poses, 2 mm into each other, 6,000 pairs.

| manifold | points | area / library's | under half | over twice | out | depth error, mean / largest | swap |
|---|---|---|---|---|---|---|---|
| library | 2.54 | 1 | 0% | 0% | 0% | 1.7e-14 / 1.7e-10 | 0.9% |
| cap | 4.00 | 2.875 | 0% | 50.6% | 0% | 1.4e-14 / 1.5e-10 | 0.2% |

Legend: points is the mean count. Area is the points' area on the contact plane over the library's, mean over the pairs whose library area is above 1e-3; under half and over twice are percents of those pairs (more area is better, if the points are in contact). Out is the percent of points whose exact gap, from every face of both hulls, is more than 1e-6 beyond the margin (lower is better). Depth error is the difference between a point's distance and that exact gap (lower is better). Swap is the percent of pairs where swapping the shapes gives other points (lower is better).

The cap covers more of the contact in half the pairs and never less than half of the library's, every point is in contact, its depths are exact to rounding, and swapping the shapes changes the points in 0.2% of pairs against the library's 0.9%: it is symmetric by construction, where the library's reference face is not.

---

### Cost

A hull on the ground 1 mm deep, 400 poses per row, the fastest of 20 runs, pinned to CPUs 16-31.

| kind | tilt | library ns | cap ns: first → tuned → ring | speedup | ratio to library |
|---|---|---|---|---|---|
| sphere 64 | 0 | 595 | 3,278 → 1,906 → 1,693 | 1.94 | 2.85 |
| sphere 256 | 0 | 930 | 4,207 → 2,476 → 2,242 | 1.88 | 2.41 |
| sphere 256 | 3 | 1,021 | 3,572 → 2,225 → 1,983 | 1.80 | 1.94 |
| ellipsoid 128 | 0 | 792 | 4,172 → 2,415 → 2,183 | 1.91 | 2.76 |
| cube cloud | 0 | 594 | 3,626 → 2,074 → 1,911 | 1.90 | 3.22 |
| scanned box | 0 | 300 | 1,009 → 784 → 757 | 1.33 | 2.52 |
| noisy box | 0 | 430 | 1,986 → 1,280 → 1,303 | 1.52 | 3.03 |
| prism 32 | 3 | 714 | 1,537 → 1,242 → 1,206 | 1.27 | 1.69 |

Legend: ns per manifold, including the contact query (lower is better). First is the cap manifold as first written (with keys); tuned is after the changes listed below; ring is with outlines from the caps' rings as well (the version now in main.cpp; its library column). Speedup = first ns / ring ns, above 1 = faster; ratio = ring ns / library ns, above 1 = slower.

The cap now costs 1.7 to 3.2 times the library's manifold, from 1.7 to 5.6. The points are the same: area and held change by at most 0.3 points in any resting row, the pairs' depth errors stay at 1e-14 mean and 2e-10 at most.

| stage | first | tuned | ring |
|---|---|---|---|
| contact query | 615 | 606 | 607 |
| caps | 752 | 591 | 770 |
| outlines | 459 | 482 | 158 |
| outlines intersected | 155 | 107 | 96 |
| pair clips | 440 | 155 | 160 |
| candidates | 894 | 267 | 294 |
| points and reduction | 980 | 288 | 285 |

Legend: `profile`, sphere 256 lying flat, ns per call with about 20 ns of clock reads in each stage (lower is better).

What changed, in order of gain:

- **No duplicate candidates.** The region starts as one cap's outline, so its untouched corners are that cap's own points, which were added a second time and removed again by a search over all pairs. They are now skipped (34 candidates became the 19 distinct ones), which more than halves the points stage.
- **Edge pairs that can't cross are skipped.** A crossing within the margin lies in the region, so only edges that reach the region's bounding box are tested (on the ground, B's edges never do). The test itself no longer divides until a crossing is found.
- **Clips that cut nothing are skipped.** A clip first checks whether any corner lies outside, and only then copies the region and hashes the new line's key. On a curved hull resting flat the 17 pair clips leave the region as it was (15 corners before and after).
- **Each candidate is lifted once.** Its two heights are kept from the margin test instead of being evaluated through every plane again.
- **Caps are built in the shape's own space.** The contact plane is turned into the shape's frame once, so no hull point is rotated; points and edges are stored as their coordinates on the contact plane and their height, which the later stages read directly.
- **The cap walk's visited check** is a small hash set instead of a search of the walked list (a small gain).

Two attempts didn't work. Taking a cap point's own height instead of lifting it is wrong where the point lies on a face turned away from the other shape, behind the outline: depth errors rose to 8e-3 in the vertices and corners modes, so it was reverted. A branchless rank sort for the outlines (each point's place counted from all others) helped the sphere's first outline but made the boxes slower, so the outlines still sort by insertion. Their remaining cost is branch misses: the same outline sorted again takes a third of the time.

**The outlines from the caps' rings.** A cap's outline needn't be sorted: where the hull crosses the slab's floor is a plane section of a convex hull, and the floor is parallel to the contact plane, so in order round the cap those points are already a convex polygon seen straight on. The cap walk now finds one edge that leaves the slab and walks the boundary from it: round the face after that edge to the face's first corner below the floor, whose edge is the next crossing, until it is back at the start. The ring is checked for convexity, and a corner of the cap outside it, where the cap reaches past the hull's silhouette (a noisy box whose sides lean out at the bottom), replaces the ring's edges it sees. A box walks its ring the same way on the corners' fixed adjacency. Every outline in the profile came from a ring; the sort remains for a hull lying wholly within the slab. The outlines fell from 482 to 158 ns and the caps rose from 591 to 770 for the walk, about 150 ns net on the curved hulls; the noisy box, with only 8 vertices, lost 2%.

**Planes that can't cut are dropped before the pair clips.** The clips at the margin take every pair of a plane of A and a plane of B, so two curved hulls of 9 cap planes each make 81. But a plane of A less B's surface (the lowest of B's planes) is convex, so over the region it is largest at a corner: if it is within reach at every corner, no pair with that plane can cut anything, and likewise for B's planes. The region before these clips holds the final one, so dropping such planes is exact; all planes still give the heights. Pruning costs about two plane evaluations per plane and corner, so it runs only when there are more pairs than that (not for a hull on the ground box, whose single plane makes 17 pairs).

| scene | cap ns, all pairs → pruned | library ns |
|---|---|---|
| hull pairs | 4,153 → 3,964 | 1,195 |

Legend: the new hull-pair cost row: two random hulls 2 mm into each other as in the pairs scene, 400 pairs, the fastest of 20 runs, ns per manifold including the contact query, pinned to CPUs 16-31 (lower is better). Both cap columns from one build, with the argument `noprune` and without.

On hull pairs 7.5 of about 18 planes are kept, the pair clips fall from 756 to 469 ns in the profile, and the whole manifold is 5% cheaper; every other table is the same with and without. The hull pairs are where the cap costs most against the library, 3.3 times: their contact query is dearer too (869 ns in the profile), and the caps (594), the candidates (378) and the clips (469) are the cap's own.

**How much of each cap is used.** Each cap is walked to the full depth of its slab, as if the other shape were a plane at its support point. The profile now counts what lies outside the other cap's outline, where nothing can be part of the region:

| scene | A's points outside B's outline | B's outside A's | A's edges | B's edges | intersection / A's outline | / B's | planes at some candidate's height: A, B |
|---|---|---|---|---|---|---|---|
| sphere 256 on the ground | 0% | 100% | 0% | 100% | 100% | 0% | 68%, 100% |
| cube cloud on the ground | 0% | 100% | 0% | 100% | 100% | 0% | 72%, 100% |
| noisy box on the ground | 0% | 100% | 0% | 100% | 100% | 0% | 87%, 100% |
| hull pairs | 80% | 78% | 76% | 74% | 6% | 5% | 40%, 41% |

Legend: `profile`, counts summed over the calls. Points and edges outside: percent of a cap's points, and of its edges with both ends outside, that lie outside the other cap's outline on the contact plane (lower means less wasted). Intersection: the outlines' intersection's area over each outline's. Planes at a candidate's height: percent of a cap's planes that are its surface (the highest of A's, the lowest of B's) at one or more candidates. On the ground B is the ground box, a plane of 8 points whose outline holds all of A.

On the ground nothing is wasted: the ground is the plane the slab assumes. On two curved hulls the slab is far too deep: each cap's outline is 16 to 20 times the area they share, four fifths of each cap's points and three quarters of its edges lie where the other cap isn't, and three fifths of the planes are never a surface's height at any candidate. That is the work an adaptive walk would save: walking the second cap only within the first cap's outline (its edges cut where they leave it, as at the slab's floor) would drop about four fifths of the second cap, its share of the edge-crossing tests and of the pair clips, and the outline intersection itself. The first cap would still be walked whole.

**Walking the second cap within the first's outline didn't work.** It was tried and reverted. Points must all stay: dropping a cap point outside the other outline can shrink this cap's outline inside it too, since the hull's lost triangle reaches back in, so only edges and planes could go. Each edge and face was then tested against the first outline (grown by the tolerance) with a separating-axis test, and the cost of the tests was larger than what they saved:

| hull pairs, profile | both whole | A first | B first |
|---|---|---|---|
| caps and outlines | 801 | 1,064 | 1,050 |
| outline intersection | 209 | 192 | 190 |
| pair clips | 791 | 658 | 635 |
| candidates | 564 | 482 | 461 |

Legend: ns per call in the profile, which also counts the cap-use measurement (so the clips and candidates read high); lower is better. A first: A walked whole, B's edges and planes kept only where they meet A's outline.

The sum barely moved (2,365 against 2,396 and 2,336 ns), and on a hull on the ground, with the box first, the sphere's caps rose from 913 to 1,607 ns. The results were also wrong (depths off by up to 35 on hull pairs): a face was tested by the one triangle of it the walk takes the plane from, and a face with more corners than three covers more than that triangle, so faces under the region were dropped. An exact test needs each face's whole polygon, which costs more still. Which cap to walk first mattered little on hull pairs, so remembering the better order per pair between frames would not have paid either. Saving the walk itself, rather than what it emits, is tried next.

**A greedy start and a walk kept to the other outline didn't pay either.** B's walk started from the vertex nearest the contact point (stepping from the support to a neighbour nearer it, until inside A's outline), went on only from vertices inside A's outline, and stepped down to the slab's floor for an exit edge when it found none; the ring was still walked whole, since B's outline must stay exact. It was tried behind an argument `greedy` and reverted.

| hull pairs | walk whole | greedy walk |
|---|---|---|
| B's cap points | 12.7 | 12.1 |
| B's planes | 9.0 | 8.8 |
| caps and outlines, profile ns | 791 | 826 |
| cost, ns per manifold | 4,010 | 4,038 |

Legend: points and planes are means per call; ns per call in the profile, and the cost row's ns per manifold (fastest of 20 runs, pinned); lower is better for the times.

The walk was never the big part: of B's 12.7 cap points about 9.6 are the ring's, where the cap's surface crosses the slab's floor, so the walk inside visits only about three vertices on these hulls, and the inside test costs what skipping them saves. It also went wrong now and then (0.04% of the hull pairs' points outside the true contact, depths off by up to 1.4e-2): a face over the contact with no corner inside A's outline is missed, and so is a vertex whose point would have widened B's outline. Saving the ring needs B's outline clipped by A's as it is walked, which is tried next.

**Walking only the part of B's ring inside A's outline didn't pay either.** B's ring was walked from its usual start: points before the arc inside A's outline were skipped, the arc kept with the points just before and after it, and the walk stopped there. B's outline became that open chain of edges, and the intersection A's outline clipped by those edges only. A ring wholly outside A's outline meant B's outline holds A's. It was tried behind an argument `ringclip` and reverted.

| hull pairs, profile | whole ring | clipped ring |
|---|---|---|
| ring steps per walk of B | about 9.5 | 8.98 |
| B's outline corners | 9.6 | 3.3 |
| caps and outlines, ns | 787 | 804 |
| outline intersection, ns | 207 | 125 |
| candidates, ns | 577 | 521 |
| region before the pair clips, corners | 6.4 | 7.8 |

Legend: steps and corners are means per call; ns per call in the profile (lower is better).

The steps hardly fell: the walk starts where the cap's walk first left the slab, which is seldom near the arc, so it goes most of the way round before finding it; in 29% of pairs it starts inside the arc and has to go all the way round, since the arc's other end is then behind it. Only the intersection and candidates got cheaper, from the shorter outline. And the result was not exact: the region before the clips grew from 6.4 to 7.8 corners, so some of B's cutting edges were lost (two convex outlines can cross more than twice, giving more than one arc, and B's corners outside its ring were dropped). To pay, the walk would need a start on the arc and a walk both ways from it (the hull has no walk backwards round a face yet), and handling of several arcs. Both caps' stage takes 763 ns for about 19 ring steps plus the walks inside, so a step costs at most about 40 ns and likely far less; saving six of B's steps is worth at most a few percent of the hull pairs' 4,000 ns.

What didn't help in the caps: a branchless search for a neighbour's place round a vertex, and each vertex's neighbour heights computed once instead of twice. The sphere's walk visits about 114 neighbour slots at about 3 ns each, ordinary arithmetic with no hot spot.

What is left on the sphere: the contact query, a quarter, which the cap does not touch; the caps, where the default hashed keys still take each triangle's plane by a cross product (the stored face ids take about 15% off, see stored ids); the candidates and the points.

## Choosing the points from the deep part

The jumps suggested taking the points from the deep part of the region instead of its edge at the margin. Three variants of the candidates were measured beside the cap (all of them in main.cpp, chosen by the method's number):

- **vertices:** no region corners; the caps' own points (corners of the cores and the points where their edges leave the slab) and the edges' crossings, the region's corners only when there are none.
- **corners:** as vertices, without the points where edges leave the slab: only the cores' corners and the edges' crossings.
- **deep:** the region clipped again at a level a quarter of the way from the deepest candidate to the margin, and the candidates under that level.

| kind | jump: library / cap / vertices / corners / deep | resting area at tilt 0 and 3: cap / corners / deep |
|---|---|---|
| sphere 64 | 0.98 / 4.45 / 4.45 / 0.60 / 12.69 | 0.77, 0.80 / 0.53, 0.06 / 0.56, 0.09 |
| sphere 256 | 1.52 / 5.34 / 5.34 / 2.55 / 5.57 | 0.65, 0.66 / 0.38, 0.20 / 0.37, 0.10 |
| cube cloud | 3.71 / 12.38 / 12.38 / 5.13 / 25.45 | 0.77, 0.81 / 0.52, 0.04 / 0.54, 0.08 |
| scanned box | 21.97 / 22.14 / 22.14 / 20.04 / 51.69 | 1.00, 1.00 / 1.00, 0.00 / 1.00, 0.07 |
| prism 32 | 0.75 / 2.91 / 2.91 / 0.75 / 24.83 | 0.88, 0.83 / 0.59, 0.10 / 0.66, 0.10 |

Legend: jump as in the stable scene (a point's largest move between frames over the hull's largest vertex move; 1 = moves with the hull, lower is better). Area as in the resting scene (the points' area over the true contact's; higher is better).

In random pairs (area over the library's, and the percent of pairs under half of it): cap 2.88 and 0%, vertices 1.91 and 18.6%, corners 1.10 and 44.8%, deep 0.48 and 72.3%.

The vertices variant is the cap on the ground: there the region's corners are the points where the hull's edges leave the slab. The corners variant moves with the hull as the library does, but on a tilted contact few corners are within the margin and the area goes, below the library's. The deep level is worse on both: on a tilted contact the deep part is a thin sliver whose corners slide faster still.

So the jumps come from the points where edges leave the slab, and those points are what gives the area: the contact's edge at the margin really does move by the tilt's change over the tilt. Choosing other points cannot keep both. What a solver needs from a point that slides is to be recognised from one frame to the next, so the better fix is a feature key on each point (the edge it lies on, or the pair of edges that cross) for the solver's warm start, not other points.

## Feature keys

Each point carries a key naming the features it comes from, so a solver's warm start can recognise a point that slides as the same contact. A shape's hull never changes, only its placement, so keys made from vertex numbers hold for the shape's life. The keys are hashes:

```
a core's corner                      its vertex
a point where an edge leaves the slab the edge's two vertices
two edges crossing                    the two edges
the region's corner                   the two lines it lies between: an outline edge (its two cap
                                      points' keys) or a pair of planes (each a triangle's three
                                      vertices, a box's face)
the contact's point                   a fixed key
```

The clip carries the key of each edge's line, so the region's corners get theirs. Where two candidates fall on one place, the smaller key is kept, so the key does not depend on which came first. The points themselves are unchanged: every table above is the same with keys.

| kind | kept: cap / corners | keyed move: cap / corners | jump: library / cap |
|---|---|---|---|
| sphere 64 | 97.8% / 100.0% | 1.08 / 0.60 | 0.98 / 4.45 |
| sphere 256 | 97.3% / 99.4% | 0.94 / 0.52 | 1.52 / 5.34 |
| ellipsoid 128 | 97.6% / 99.7% | 1.22 / 0.51 | 0.66 / 6.12 |
| cube cloud | 96.9% / 99.6% | 4.38 / 0.67 | 3.71 / 12.38 |
| scanned box | 95.4% / 99.5% | 15.58 / 0.97 | 21.97 / 22.14 |
| noisy box | 93.8% / 99.2% | 22.53 / 0.96 | 34.18 / 31.51 |
| prism 32 | 98.0% / 100.0% | 1.70 / 0.75 | 0.75 / 2.91 |

Legend: the stable scene. Kept is the percent of points whose key was among the frame before's (higher is better). Keyed move is the largest move of such a point between frames over the hull's largest vertex move, mean over frames (1 = moves with the hull). Jump is the stable scene's measure from before, to the nearest point of the frame before, for comparison (lower is better for both). No manifold had two points with one key.

On curved hulls 97 to 98% of the cap's points keep their key from one frame to the next, and those move about as far as the hull does (0.9 to 1.2, as the library's points move). The jumps of 4 to 6 measured before are the 2 to 3% of points that are replaced each frame: the reduction to four picks another candidate. On the boxes the kept points slide far (16 to 23): their sides lie nearly flat on the ground, and the points where the sides leave the slab run along the box's edges, which is the contact really changing. Keys make those points the same contact for the warm start.

The keys cost about a tenth of the cap manifold (sphere 256 flat 3,794 to 4,180 ns), mostly the hashing of every candidate. Ids stored with the hull are the next section.

## Stored ids

A vertex already has its number and an edge its two vertices' numbers, so neither needs anything stored: with the argument `ids` their keys are those numbers with the kind and the side in the top bits, no hash. A face is the one that needs a table. The cap walks the neighbours round each vertex, and the face between neighbour u and the next one round v is not stored anywhere. So the hull gets one more array, the face of each neighbour slot, made by walking each face once. With it the cap takes each face's plane once, with the hull's own normal, instead of a plane per triangle round each vertex. The keys made of two features (crossings, region corners) are still hashes.

| kind | vertices | slots | build ns | table ns | share | table bytes | of the hull |
|---|---|---|---|---|---|---|---|
| sphere 64 | 64 | 372 | 11,544 | 728 | 6.3% | 1,486 | 19.9% |
| sphere 256 | 253 | 1,505 | 48,655 | 3,019 | 6.2% | 6,019 | 20.5% |
| ellipsoid 128 | 127 | 748 | 24,219 | 1,455 | 6.0% | 2,992 | 20.3% |
| cube cloud | 48 | 279 | 11,180 | 551 | 4.9% | 1,115 | 19.5% |
| scanned box | 8 | 24 | 5,701 | 27 | 0.5% | 96 | 13.0% |
| noisy box | 8 | 36 | 4,974 | 65 | 1.3% | 144 | 14.7% |
| prism 32 | 64 | 192 | 10,973 | 267 | 2.4% | 768 | 19.8% |

Legend: `build`, pinned to CPUs 16-31. Build ns is one make_hull_data, table ns the table made afterwards from the finished hull, both ns per hull, mean over 50 hulls of 10 builds each (lower is better). Share is table ns over build ns. Table bytes is 4 per slot (a slot is one entry of a vertex's neighbour list, about 6 per vertex); of the hull is its share of the hull's arrays.

Made after the build, the table costs 1 to 6% of it. That is an upper bound: the build's neighbour pass already visits each slot with the face it comes from, so inside the construction it is one more store per slot, carried through the pass that orders the neighbours. The memory is the larger cost, a fifth more per hull; 2 bytes per slot would do for hulls of under 65,536 faces.

| kind | caps: hashed → ids | manifold, flat: hashed → ids | manifold, 3°: hashed → ids |
|---|---|---|---|
| sphere 256 | 756 → 682 | 4,207 → 4,177 | 3,572 → 3,480 |
| cube cloud | 558 → 478 | 3,626 → 3,537 | 2,268 → 2,188 |
| noisy box | 365 → 319 | 1,986 → 1,943 | 1,450 → 1,404 |

Legend: ns, lower is better, pinned to CPUs 16-31. Caps is the cap stage of `profile` (both caps, per manifold), manifold the cap column of the cost table, flat and tilted 3 degrees.

The caps are 10 to 14% cheaper and the whole manifold 1 to 4%, 30 to 90 ns per manifold, where the keys had added about 390 ns on sphere 256 lying flat. The rest is hashing the two-feature keys of the candidates, which a vertex or face id does not remove. The points barely change (each face's own normal instead of its triangles'): area within 0.003 and held within 1.2 points in every row. Keys are kept a little more often on the boxes (scanned 95.4 to 96.6%, noisy 93.8 to 95.7%, prism 98.0 to 98.7%), since a merged face is now one key instead of one per triangle.

## Keeping last frame's keys

2026-12-19. The 2 to 3% of points that lose their key between frames on curved hulls are the reduction picking other candidates of nearly the same area. The manifold now takes the frame before's keys as an optional input, as the support takes an optional warm start, and the library stays stateless: the caller keeps the keys.

The warm choice starts from the candidates whose key is among the frame before's, fills up to four by the library's own rule from where those stand (the deepest, the furthest from the first, the largest triangle, the furthest outside it), and is kept when its area seen along the normal is at least a share of the cold choice's. The scene `warm` is the stable scene with that input, at two wobbles, comparing shares of 1, 0.95 and 0.9 with keeping the warm choice always.

| kind | kept: cold → 0.9 | jump: library, cold → 0.9 | big: cold → 0.9 | area, 0.9 | ns: cold → 0.9 |
|---|---|---|---|---|---|
| sphere 64 | 97.5 → 99.8% | 1.14, 5.80 → 2.10 | 4.4 → 1.3% | 1.016 | 1,720 → 1,805 |
| sphere 256 | 97.6 → 99.8% | 0.86, 4.60 → 1.21 | 4.1 → 0.2% | 1.036 | 2,205 → 2,308 |
| ellipsoid 128 | 97.9 → 99.8% | 1.05, 3.94 → 0.93 | 3.3 → 0.1% | 1.020 | 2,010 → 2,116 |
| cube cloud | 97.2 → 99.2% | 2.82, 12.15 → 7.00 | 17.8 → 15.5% | 1.035 | 1,891 → 1,976 |
| scanned box | 96.7 → 98.5% | 28.09, 28.26 → 24.43 | 36.8 → 37.0% | 1.013 | 1,254 → 1,348 |
| noisy box | 96.1 → 98.6% | 33.68, 23.02 → 19.85 | 34.0 → 34.1% | 1.005 | 1,390 → 1,463 |
| prism 32 | 97.4 → 99.5% | 6.67, 8.63 → 4.51 | 8.2 → 5.1% | 1.024 | 1,866 → 1,954 |

Legend: `warm`, wobble 0.5 degrees, pinned to CPUs 16-31; cold is the cap without the keys, 0.9 the warm choice kept when its area is at least 0.9 of the cold one's. Kept is the percent of points whose key was among the frame before's (higher is better). Jump is the largest move of a point to the nearest point of the frame before over the hull's largest vertex move, mean over frames (1 = the points move with the hull, lower is better); the library's is given first. Big is the percent of frames with jump above 10 (lower is better). Area is the points' area seen from above over the cold choice's in the same frame (above 1 = more). Ns is per manifold, including the contact query (lower is better).

On curved hulls the points now stay put: 99.8% keep their key, and they jump about as far as the hull moves (0.9 to 2.1, the library 0.9 to 1.1) where the cold choice jumped 4 to 6. The area doesn't drop; it grows 2 to 4%, since the library's greedy rule is not the best four and the warm choice is kept only when it is at least nearly as large. Boxes gain little: their points slide along the edges as the contact really changes, with or without keys. The cost is about 90 to 110 ns, 5%, the second fill and the two areas.

At a wobble of 2 degrees the same holds, smaller: kept 95 → 98 to 99% on curved hulls, jump 5.2 to 7.9 → 2.6 to 5.6. Between shares of 1 and 0.9 the lower one keeps more points and jumps less (sphere 64 at 0.5 degrees: 99.1% and 3.13 at 1, 99.8% and 2.10 at 0.9), and 0.95 lies between; keeping the warm choice always loses area on the boxes at 2 degrees (0.96 to 0.97 of the cold choice's), so the check stays, at 0.9.

## The other core shapes

2026-12-19. Every core type now has a cap. A point or ellipsoid has none: it gives the one point the library gives. A segment gives a line piece, a rectangle a four-corner piece, a disc or ellipse the library's ring of 8 starting at the support point, and a cylinder or frustum both end rings and the side line at the support's azimuth, with the side's tangent plane. A polygon hull gives a scan of its faces. A cap with no plane, seen edge on, gets one plane per edge, level across the line.

Three things had to change before the numbers meant anything:

- A curved ring seen edge on adds nothing. Its chords lie inside the rim, and its lowest point is the support point, which the contact already gives.
- Between the side line and an end ring the surface is curved, and the planes (the end's and the side's tangent plane) only bound its height from below. Candidates there were up to 1.6 mm off the core. A cylinder's or frustum's cap now keeps only the candidates that lie on one of its pieces, where the planes are exact.
- The library's contact rounds a shape's edges by the margin, so a sharp box tilted 7 degrees and 1 mm into the ground is reported apart. The scene now rests each shape on its contact shape, and the true contact is the exact hull of that shape's support points in 4,096 directions, cut at the margin.

The scene `cores` rests 13 kinds in their poses (flat, and on an edge or side) at tilts of 0 to 8 degrees, 200 trials per row. Then come 6,000 random pairs 2 mm into each other, the stable scene with and without the frame before's keys, and the cost.

### Exact on every core

In every row and every pair, no point lies beyond the margin, no point's core point is more than 1e-6 off its core, and none is on the side turned away. The largest error is 7.6e-10, the same as the library's. In the pairs the cap's area is 2.0 times the library's on average, under half in 3.4% of pairs and over twice in 24%. The swap rate, where manifold( b, a ) gives other points, is 6.3% against the library's 5.4%.

---

### Resting

| kind, pose | points: library → cap | held: library → cap | area: library → cap |
|---|---|---|---|
| sphere, ellipsoid | 1 → 1 | – | – |
| capsule lying, tilt 1–8 | 1.04–1.45 → 2 | 45–62 → 100% | – |
| plate, wheel, ellipse flat | 3–4 → 3–4 | the same | the same |
| wheel, ellipse on the rim, tilt 1–8 | 1 → 3 | – | 0 → 0.001–0.004 |
| cylinder, frustum on the side, tilt 1–8 | 1.06–1.58 → 3.06–4 | 38–59 → 93–100% | 0 → 0.12–0.20 |
| cone on the side, tilt 1–8 | 1.05–1.50 → 2 | 50–53 → 100% | – |
| box, tilt 3–8 | 3.09–3.31 → 4 | – | 0.78–0.91 → 0.79–0.91 |
| hull 64 on a face | 3–3.5 → 4 | 61–78 → 90–94% | 0.45–0.56 → 0.74–0.81 |
| poly 64 on a face | 3–3.4 → 4 | 56–81 → 88–97% | 0.43–0.56 → 0.74–0.81 |
| poly box on a face | 3–3.7 → 4 | – | 0.50–0.80 → 1.00 |

Legend: `cores`, 200 trials per row, ranges over the tilts named. Points is the mean count. Held is the percent of the trials where the true contact holds the centre of mass up in which the method's points hold it up too (higher is better); a dash where the true contact holds it in no trial or the method never differs. Area is the points' area seen from above over the true contact's (higher is better, 1 = all of it); a dash where the true area is about 0 (a line or a point).

Flat on a flat side, the cap gives the library's points. Where the library gives one point on a line contact, the cap gives the line. A capsule, cylinder, frustum or cone lying tilted keeps two to four points, and holds the shape up wherever the true contact does (93 to 100%, the library 38 to 62%). On hulls resting on a face, the cap covers three quarters of the contact against half, and boxes stay at four points.

---

### Stable and cost

In the stable scene the points of every flat-sided kind keep their key 97.5 to 100% of frames and move with the shape, as the library's do. A flat ellipse jumps between the long sides' points with the library and the cold cap alike (jump 121 and 111); given the frame before's keys it stops (0.82). On hull 64 and poly 64 the cold cap jumps 1.7 and 3.5 times the shape's move (the library 1.3 and 0.6), and 1.4 and 2.2 with the keys. The polygon box jumps with every method (library 13, cold 26, warm 20): it is a box made of polygons, and any of its four corners will do.

| kind | library ns | cap ns | ratio |
|---|---|---|---|
| sphere | 295–301 | 310–311 | 1.03–1.05 |
| ellipsoid | 688–689 | 806 | 1.17 |
| capsule | 262–316 | 399–658 | 1.52–2.32 |
| plate, box | 301–404 | 695–855 | 2.06–2.48 |
| wheel, ellipse | 541–1,030 | 759–1,532 | 1.16–1.84 |
| cylinder, frustum, cone | 559–1,259 | 918–1,882 | 1.49–1.93 |
| hull 64, poly 64, poly box | 398–604 | 1,074–2,346 | 2.32–4.44 |

Legend: ns per manifold including the contact query, the fastest of 20 runs of 400 poses, flat and tilted 3 degrees, pinned to CPUs 16-31; lower is better. Ratio is cap over library (above 1 = slower).

The round cores cost the library's time, since they have no cap. The others cost 1.5 to 2.5 times, the hulls 2.3 to 4.4 times as before.

## Cost, second pass

2026-12-19. The cap manifold's stages are now functions of their own, kept out of line, so a sampling profiler (hardware counters through ETW) names each: the caps, the outlines, their intersection, the pair clips, the candidates and the points. The split changes no point.

The first find was in the measuring itself. The clock reads that time each stage ran on every call, in the cost tables too, about 20 ns each, eight per call. They now run only in `profile`, so every cap cost table before this section reads 100 to 150 ns high.

The profile then has no hot spot. Over all kinds, the caps take about a quarter of the cycles, the library's contact query (GJK and MPR) about as much, and the rest is spread out: the candidates 8%, the ground box's cap 8%, the outlines' sort 5% (with 14% of the mispredicted branches), the clips 4 to 7%, hashing the keys 4 to 7%, the library's reduction 2 to 6%. On hull 64 the hull's cap walk alone is 18%.

Two cuts kept. A cap of one flat piece (a plate, a disc or an ellipse lying flat) is its own outline, as a hull's ring is, so it is no longer sorted: 40 to 80 ns on those rows. A box's corners are put on the contact plane once instead of up to four times, which measures as nothing. Two others gained nothing within the noise (about 3% between runs) and were reverted: a hull cap's triangle normals left unnormalised (no square root), and a branch-free test of whether a clip cuts.

| kind, pose | ratio before | ratio now |
|---|---|---|
| sphere, ellipsoid | 1.03–1.17 | 1.00–1.01 |
| capsule | 1.52–2.32 | 1.27–2.01 |
| plate, box | 2.06–2.47 | 1.75–2.16 |
| wheel, ellipse | 1.16–1.84 | 1.06–1.59 |
| cylinder, frustum, cone | 1.49–1.93 | 1.36–1.76 |
| hull 64 | 2.36–3.18 | 2.18–2.92 |
| poly 64 | 3.57–4.44 | 3.02–4.03 |

Legend: `cores cost`, ns per manifold including the contact query, the faster of two runs of the fastest of 20, pinned to CPUs 16-31; ratio = cap ns / library ns from the same run (above 1 = slower). Before is the table in "The other core shapes", with the clock reads; the two runs' library times differ by up to 20%, so only the ratios compare.

What would cut further is structural, and each piece is a few percent: the slot-face table for hulls (the section on stored ids: caps 10 to 14% cheaper, a fifth more memory per hull), keys hashed only for the points kept instead of for every cap point (4 to 7%), and fewer struct copies (copies and moves are about 3%).

## Last frame's points instead of keys

2026-12-19. The owner asked whether the kept points could be recognised by where they are instead of by hashed keys. Four points need no grid or set: the caller keeps last frame's points, each in the two shapes' own spaces (the point on A in A's frame, the one on B in B's), and the reduction is seeded, for each old point, with the nearest candidate within a tolerance in either space. A point fixed on A stays put in A's frame while it slides over B, and the other way round. The old points are put where they are now on each shape once, so the test is a distance per candidate. Everything else is the warm reduction as before (kept when its area is at least 0.9 of the cold choice's).

| kind | jump: cold | keys | pos 0.2 mm | pos 1 mm | pos 5 mm |
|---|---|---|---|---|---|
| sphere 64 | 5.80 | 2.10 | 5.54 | 3.39 | 2.54 |
| sphere 256 | 4.60 | 1.21 | 3.41 | 1.44 | 1.15 |
| ellipsoid 128 | 3.94 | 0.93 | 2.45 | 1.37 | 0.92 |
| cube cloud | 12.15 | 7.00 | 10.68 | 9.38 | 7.75 |
| prism 32 | 8.63 | 4.51 | 5.09 | 5.05 | 4.39 |
| sphere 64, 2 degrees | 7.91 | 5.57 | 7.20 | 6.13 | 5.43 |
| ellipsoid 128, 2 degrees | 6.99 | 3.26 | 6.46 | 5.19 | 3.54 |
| cube cloud, 2 degrees | 15.88 | 12.84 | 15.41 | 15.08 | 14.28 |

Legend: `warm pos`, wobble 0.5 degrees unless named, pinned to CPUs 16-31. Jump is the largest move of a point to the nearest point of the frame before over the hull's largest vertex move, mean over frames (1 = the points move with the hull, lower is better). Keys is the warm reduction given the frame before's keys; pos x matches the frame before's points within x (the margin is 10 mm). The boxes are the same in every column (their points slide with the contact).

At 5 mm, half the margin, positions do what keys do: the same jump on sphere 256, the ellipsoid and the prism, a little more on sphere 64 and the cube cloud, and within 10% at 2 degrees. Smaller tolerances miss the corners that slide along the surface. In the `cores` stable scene the 5 mm match equals the keys on every kind (ellipse flat 0.84 against 0.82, hull 64 1.40 against 1.41, poly 64 2.13 against 2.23). The area is the same, 1.015 to 1.036 of the cold choice's.

The matching costs about 40 ns more than comparing keys. Hashing the keys costs 2.5 to 5% of the cap (30 to 100 ns): the cap timed with every key set to 1 (argument `nokeys`, same points) is that much faster on most rows. A few rows were 100 ns slower instead (capsule 1, plate 0 flat, wheel 0 tilted) in both runs, with the same points; that stand-in is not the real removal, which would drop the keys' storage and copies through the clips too, so the saving is a lower bound.

So positions can replace keys for the warm start: about as stable at a tolerance of half the margin, slightly cheaper, and the library needs neither key output nor key input, only the points the caller already has. The tolerance is the new knob; tied to the margin it needs no tuning per shape.

## Keys dropped

2026-12-19. The owner chose to drop the keys. The cap's points, edges and planes carry none, the region's edges carry no line keys, the candidates and points none, and the reduction is seeded only from the frame before's points (within 5 mm, half the margin, kept at 0.9 of the cold area). The slot-face table and the stored ids went with them. The resting, pair and stable tables are the same as before to the last digit; only the key columns are gone.

| kind | keys ns | no keys ns | speedup | ratio to library |
|---|---|---|---|---|
| capsule | 325–587 | 290–515 | 1.12–1.17 | 1.13–1.78 |
| plate | 656–738 | 575–647 | 1.13–1.14 | 1.60–1.92 |
| wheel, ellipse | 674–1,160 | 663–1,104 | 1.01–1.10 | 1.06–1.52 |
| cylinder, frustum, cone | 850–1,432 | 781–1,359 | 1.05–1.11 | 1.32–1.66 |
| box | 658–750 | 621–666 | 1.06–1.13 | 1.66–1.72 |
| hull 64, poly 64 | 1,334–2,230 | 1,187–2,019 | 1.10–1.13 | 2.00–3.88 |
| sphere 64 on the ground | 1,288–1,624 | 1,142–1,384 | 1.13–1.17 | 2.13–2.90 |
| sphere 256 on the ground | 1,889–2,118 | 1,660–1,848 | 1.14–1.15 | 2.24–2.86 |
| scanned box on the ground | 683–875 | 611–776 | 1.12–1.13 | 1.67–2.11 |
| prism 32 on the ground | 1,051–1,113 | 962–1,031 | 1.08–1.09 | 1.59–1.79 |
| hull pairs | 4,022 | 3,704 | 1.09 | 3.40 |

Legend: ns per manifold including the contact query, the fastest of 20 runs, flat and tilted 3 degrees, both builds run one after the other pinned to CPUs 16-31 (lower is better); the core rows from `cores cost` (the faster of two runs), the hull rows from the default scene's cost table. Speedup = keys ns / no keys ns (above 1 = faster). Ratio = no keys ns / library ns (above 1 = slower).

The cap is 8 to 17% faster on everything with a cap, about twice what timing with every key set to 1 suggested: the keys' arrays, their copies through every clip and the hashing all went. In `warm` the 5 mm match keeps the jump of the section above (sphere 256 1.15, ellipsoid 0.92, sphere 64 2.54 at 0.5 degrees); keeping the seeded choice whatever its area jumps a little less but loses area on boxes at 2 degrees (0.94 to 0.98 of the cold choice's), and a share of 1 jumps more, so 0.9 stays.

## Fewer copies

2026-12-19, tried and reverted. The cap manifold copied three things per call: the result out of the work struct at the end, each cap into the work struct, and the two contact shapes into it. Building the result in place around the contact query's answer, making the two caps straight into a local pair and keeping the shapes local to the caps stage removed all three, with the same points. Timed pinned against the build before, the faster of two `cores cost` runs per build: the cap was 0.85 to 1.07 times as fast, mean 1.008 over the cores with a cap (speedup = before ns / after ns, above 1 = faster), within the ±3% noise; the hull table moved both ways as well. The profile's "copies and moves" are mostly inside the library's contact query (its GJK and contact structs), not in the cap. Reverted, as the earlier cuts without a gain.

## In the library

2026-12-19. The cap manifold moved into the library as `cap_manifold` in src/geometric/manifold.h, beside the face manifold, and this exploration now calls it. The owner's reason: the manifold matrix will add an option per idea, and as options of the library's two manifolds they don't make the exploration grow; what doesn't pay is removed from both afterwards. Both manifolds take an options struct (the face manifold's snap angle, reference hysteresis and face cut; the cap's plane pruning, ring outlines, candidate mode and warm start), last frame's points come in as a history, and the sizes the profile prints come from a counts struct named in the options.

The move changes no point. Built with MSVC, which fuses no multiply-adds, every table of `small`, `cores small` and `warm` is the same as before to the last digit. clang's tables differ in the last digits of the depth errors and areas, and in a few reductions those tip (sphere 64's jump 2.44 against 2.49 in the stable scene): clang fuses multiply-adds where it inlines, and the cap's code now inlines differently.

Gone with the move: the stage clocks (the `cores profile` argument and the time columns of `profile`; the sampling profiler names the stages, which stay out-of-line functions), the measure of how much of each cap lies outside the other's outline (section "How much of each cap is used" keeps its results), and the debug traces of the cap's internals. A cap's room for points, planes and edges is now sized from the hull's vertex count (four per vertex plus 16), not a fixed 4,096.

The library's tests check the cap on a box resting on a box, a 1,024-point round hull lying flat (4.7 times the face manifold's area) and every pair of kinds at random, with and without a history. They found one thing the scenes here never saw: with a history the seeded choice can leave out the deepest point, by up to 0.32 in deep overlaps at margin 0. A candidate option for the matrix is a seeded choice that always keeps the deepest.

## The matrix

2026-12-19. `matrix` runs every option set of both library manifolds over the same frames, one table per scene and measure, and a summary of means over the rows. Each set is the default with one change: the face manifold with and without its cut at the margin, the cap cold and with last frame's points (the default), and the cap's existing switches one at a time (no plane pruning, no ring outlines, and the three other candidate modes). The rows are the core kinds in each of their poses and the seven hull kinds, eight hulls each, on a ground box; the scenes are resting (flat, and tilted 3 degrees), wobbling (0.5 and 2 degrees), sliding 4 mm a frame, and still with 1e-5 noise in the pose, plus random hull and core pairs, single and with B turning. The full run takes 69 seconds pinned to the second CCD, clang at v3.

The summary of the full run, means over the rows. ns is the geometric mean of each set's ns over the cold cap's in the same row (below 1 = faster than cold); area is over the true contact on the ground (higher is better); held is the percent of the poses the true contact holds up that the points hold up (higher is better); jump is a point's largest move over the shape's largest move, mean over frames (lower is better); big is the percent of frames with jump above 10 (lower is better).

```
                      face  face nocut   cold  default  no prune  no ring  vertices  corners   deep
ns rest flat          0.57     0.57      1.00   1.04     1.04      1.07     1.02      0.95     1.14
ns wobble 2           0.58     0.56      1.00   1.09     1.10      1.13     1.08      0.92     1.14
ns slide              0.57     0.56      1.00   1.10     1.14      1.13     1.11      0.98     1.24
ns pairs              0.51     0.51      1.00   1.02     1.06      1.06     0.97      0.93     1.12
area rest flat        0.388    0.388     0.530  0.530    0.530     0.530    0.530     0.452    0.458
area rest tilted 3    0.448    0.090     0.552  0.552    0.552     0.552    0.552     0.101    0.049
held rest tilted 3    23.4%    11.6%     39.5%  39.5%    39.5%     39.5%    39.5%     13.0%     5.8%
held wobble 2         66.0%    50.1%     79.2%  78.7%    78.7%     78.7%    78.7%     52.4%    20.2%
jump wobble 2         22.45    15.77     24.18  12.54    12.54     12.54    12.54     11.24    14.87
jump slide            1.00     1.00      2.31   1.02     1.02      1.02     1.02      1.00     1.00
jump still            61.33    61.33     25.58  24.02    24.02     24.02    24.02      0.34    10.04
big slide             0.0%     0.0%      4.6%   0.0%     0.0%      0.0%     0.0%      0.0%     0.0%
```

The areas are low for every set on the ground because lines count: a capsule, a cylinder or a wheel on its side touches along a strip whose true area is above zero while two points have none.

### What pays

Plane pruning and ring outlines give the same points as without them and save 4 to 14% of the time, so both stay and their switches can go. The face cut doubles the face manifold's held share on tilted rests (11.6% to 23.4%) at no measurable cost, so it stays and its switch can go too.

Last frame's points pay for stability: they halve the jump while wobbling 2 degrees (24 to 12.5), bring sliding down to the shape's own move (2.31 to 1.02, big jumps 4.6% to 0) and cost 2 to 10% more. Area and held are unchanged.

---

### What doesn't

The other candidate modes lose. Vertices (the caps' points and crossings only) gives the same ground results at the same cost and less area between hull pairs (3.3 against 4.5 times the face manifold's). Corners is 5 to 9% faster but holds a tilted rest up 13% of the time against 39.5%. Deep is slower and worse everywhere. All three can go, and with them the candidate mode.

---

### The pose shortcut

2026-12-19, from the physics engines survey (PhysX, Jolt, Parry and Box2D/3D all do it). Both library manifolds got the option: while A's pose in B's space is within a move and an angle of where last frame's points were found, the points are put back in world space with their depths measured along the old normal, and no query runs. It is tried on the face manifold (face st) and on the warm cap (still), at 1 mm and 0.5 degrees, and at 0.2 mm and 0.1 degrees.

The first run dropped area on the hull rows at rest: the cap keeps points exactly at the margin's edge, and under 1e-5 of noise half of them crossed it and were dropped. A reused point is now dropped only beyond the margin plus the shortcut's own move.

The full run, means over the rows. ns is the geometric mean over the cold cap's (below 1 = faster); err is the largest distance of a point from its core in m (lower is better); held and jump as above.

```
                    cold   default  still 1  still .2  face   face st 1  face st .2
ns still            1.00   1.07     0.04     0.04      0.51   0.04       0.04
ns wobble 0.5       1.00   1.09     0.31     0.74      0.51   0.11       0.34
ns wobble 2         1.00   1.09     0.58     1.00      0.53   0.24       0.50
ns slide            1.00   1.10     1.08     1.07      0.52   0.53       0.54
held still          77.5%  77.2%    79.4%    79.4%     66.0%  66.0%      66.0%
held wobble 2       79.2%  78.7%    75.3%    78.2%     66.0%  63.9%      65.9%
err still           8.7e-10 8.7e-10 2.1e-5   2.1e-5    1.4e-15 2.1e-5    2.1e-5
err wobble 0.5      4.5e-14 4.5e-14 3.6e-3   4.7e-4    1.3e-15 3.7e-3    4.7e-4
jump still          25.58  24.02    0.13     0.13      61.33  0.12       0.12
jump wobble 0.5     3.88   3.16     10.76    10.83     3.11   7.12       5.80
```

At rest it pays as the survey said: a 25th of the time, the points no longer jitter (jump 24 to 0.13) and they hold the shape up as often. It also fixes the cap's weakness on curved sides, since the points no longer move at all. While wobbling 0.5 degrees it saves a quarter (0.2 mm) or two thirds (1 mm) of the time, at the price of points up to 0.5 or 3.6 mm off the surfaces between queries, and larger jumps when a query does run. At 2 degrees of wobble and while sliding the tighter threshold never holds and costs nothing.

0.2 mm and 0.1 degrees is now the library's default (owner 2026-12-19), with a count in the result and the history of the frames in a row the points were reused, and a limit option (off by default) after which a frame is found anew, so a caller can force a full manifold every n-th frame.

The matrix's sets now follow that default: default is the warm cap with the shortcut, no still is the warm cap without it, and every other cap set is the default with one change; face still is the face manifold given last frame's result. The rerun agrees with the run above. One trade to note: while wobbling 0.5 degrees the shortcut's points jump further when a query runs (10.8 against 3.2 times the shape's move), since they were held still in between. The older scenes (`small`, `warm`, `cores` and the rest) run without the shortcut, as they did before.

---

### The warm contact query

2026-12-19, the second set from the physics engines survey (PhysX and Parry start their queries from last frame's state). contact() walks MPR in from the shapes' centres every call; with a history and the warm query option, both manifolds instead run GJK started from last frame's normal, then EPA when deep (gjk_epa_contact()). It only runs when the pose shortcut doesn't hold, so it matters in the moving scenes.

The full run, means over the rows, ns as the geometric mean over the cold cap's (below 1 = faster); the other measures as above.

```
                 face   cold   default  warm query  face still  face wq
ns wobble 0.5    0.53   1.00   0.76     0.68        0.35        0.32
ns wobble 2      0.56   1.00   1.01     0.91        0.52        0.44
ns slide         0.56   1.00   1.11     0.91        0.56        0.44
ns pairs         0.50   1.00   1.09     1.01        0.50        0.50
area pairs       1.000  4.548  4.533    4.699       1.000       0.998
jump wobble 2    22.45  24.18  14.56    14.66       21.85       26.83
```

Per row it saves 60 to 300 ns a manifold while sliding: a capsule 505 to 351 ns, a box 614 to 441, a 64-point hull 1,664 to 1,558 (the cap), and a fifth to a third of the face manifold's time. Area, held, the errors and the stability measures are the same as without it, apart from the turning pairs, where EPA from the old normal sometimes settles on another face and the area and jumps move a little. The few rows where it is slower (a cylinder on its side and a cone while wobbling 2 degrees) are within the run's noise.

It pays and costs nothing measurable, and is now on by default (owner 2026-12-19). The matrix's sets follow: default has it, no wq and face no wq are the cap and the face manifold without it. The rerun agrees: sliding the default takes 0.91 of the cold cap's time against 1.10 without the warm query, the face manifold 0.42 against 0.54.

The owner asked what it costs when a pair comes apart, where contact()'s MPR proves the shapes apart early and the warm query instead finds the full distance. `matrix separate` lifts each row from rest to a gap of 2 mm, 2 cm, 20 cm and 2 m and times that one query with the resting frame's history, with and without the warm query (ns per manifold, the best of 10 passes over 100 poses, lower is better):

```
                 2 mm gap     2 cm gap     20 cm gap    2 m gap      hover (scripted)
                 mpr   warm   mpr   warm   mpr   warm   mpr   warm   mpr   warm
capsule 0        128   131    126   131    125   129     85   129    324   258
box              130   124    130   124    127   125     82   124    412   306
wheel 1          281   442    215   443    185   445    105   418    478   428
cylinder 1       281   462    216   458    191   447    107   424    566   543
frustum 1        309   518    249   501    228   486    124   476    782   714
hull 64          305   315    280   316    248   313    164   307   1176  1086
h sphere 256     483   447    445   449    366   453    267   445   1330  1272
h noisy box      181   232    181   232    179   231    128   231    775   714
```

For most shapes the separating frame costs about the same either way; curved sides lying down (wheel, ellipse, cylinder, frustum and cone on their side) pay up to 200 ns more, since GJK converges slowly on a curved surface, and a pair that jumped 2 m apart pays 40 to 300 ns more than MPR's early exit. It is one frame: its result has no points, so the next frame's history is empty and the query is contact() again. The hover column, a pair bobbing between 1 mm deep and 2 mm above (apart 35% of its frames), still favours the warm query on every row, by 3 to 25%. The bob is scripted, though, and a bouncing or lifting pair is to be measured again once there is a solver (owner 2026-12-19).

---

### Interval clipping of the outlines

2026-12-19, the third set from the physics engines survey. Bepu clips each of one face's edges against all of the other's edge planes at once, as an interval of the edge's length, keeping its start when inside, where it enters and where it leaves. The plan had it for the cap's edge crossings, but those pair every edge of one cap with every edge of the other, interior edges included, and those aren't half-planes; where the idea fits is the outlines' intersection, which the cap otherwise clips edge by edge (Sutherland-Hodgman), rebuilding the polygon each time. The option `interval_outlines` does it Bepu's way, with the other outline's corners put in between a leaving point and the next entry (none when both lie on one edge in order).

A library test checks it against edge-by-edge clipping on 2,000 random pairs of convex polygons, one inside the other, apart and sharing corners: the same area to 1e-12, and every corner of one on the other's boundary (where corners are shared, edge-by-edge clipping keeps one on a straight stretch that the intervals leave out). Through the cap, the points match on at least 97% of the random pairs of kinds; the rest differ by rounding that tips a reduction.

It doesn't pay. The matrix gives the same points, areas and stability, and a little more time (ns over the cold cap's, geometric mean over the rows, lower is better):

```
                 cold   default  interval
ns rest flat     1.00   1.02     1.06
ns wobble 2      1.00   0.90     0.94
ns slide         1.00   0.92     0.93
```

Per row it is slower on most shapes, by up to a quarter on a wheel or frustum lying flat (833 against 1,046 ns), whose outlines have more corners. Edge-by-edge clipping skips an edge that cuts nothing without copying, and stops as soon as the region is empty; the intervals test every pair of edge and line. Left in as an option until a solver can say more (owner 2026-12-19), but it is a candidate for removal.

---

### The rest of the survey: stop 3, depth weighting, per pick

2026-12-19, the last three sets from the physics engines survey, each an option (off by default) with a library test that it gives a result whenever the default does and points on the shapes.

Stop 3 is Box3D's early stop: the clips end once the region has fewer than 3 corners. Depth weighting is the reduction's second pick, the point furthest from the deepest, weighted by depth as Jolt (distance squared times depth squared) or Box3D (distance squared plus 4 depth squared) do; on the face manifold too. Per pick is Box3D's pecking order: each pick of the reduction favours the candidates nearest last frame's points, displaced only by one better by more than 1 / 0.95, in place of the warm choice's one check of the whole set against 0.9 of the cold area.

The matrix's means (ns over the cold cap's, lower is better; area of the points' hull in square units, higher is better; held = share of the poses held up, higher is better; jump = a point's largest move over the shape's, lower is better; flicker = share of frames whose point count changes, lower is better):

```
                       default  stop 3  depth jolt  depth b3d  per pick
ns rest flat           1.03     1.02    1.01        1.01       1.01
ns wobble 0.5          0.71     0.69    0.68        0.70       0.65
ns pairs               1.08     0.98    0.98        1.00       1.00
area rest flat         0.530    0.530   0.513       0.530      0.530
area pairs             4.699    4.699   4.456       4.699      4.682
held rest tilted 3     39.5%    39.5%   38.0%       39.5%      39.5%
held wobble 0.5        77.2%    77.2%   76.9%       77.2%      75.5%
jump wobble 0.5        10.78    10.78   8.74        10.78      14.32
flicker wobble 0.5     3.9%     3.9%    3.4%        3.9%       5.1%
```

Stop 3 changes no point and saves at most a few percent, within the noise between runs; on the cap the region rarely drops below 3 corners before the last clips. Box3D's weighting changes nothing on either manifold, since the depth within the margin is small next to the distances across a face. Jolt's weighting keeps deep points, which steadies a wobble a little but gives up 3 to 5% of the area and some held poses, the wrong trade for resting contact. Per pick is cheaper than the warm choice, which runs the reduction twice, but jumps and flickers more, since a single pick can still swap where the whole-set check keeps last frame's set.

None of them pays. They stay as options until a solver can say more (owner 2026-12-19), on the list of candidates to cut.

---

### The survey on the face manifold

The same ideas where they fit the face manifold, which clips its incident face to the prism the reference face sweeps along the normal: interval clipping (both faces seen along the normal, intersected by the cap's interval routine and put back on the incident face), stop 3 on the side-plane clips, Jolt's weighting, and per pick, which uses the history the face manifold is given for the pose shortcut and the warm query. Each set has a history, so they compare with face still (the face manifold given one). Box3D's weighting was in the earlier run and changed nothing.

```
                       face still  face jolt  face stop 3  face interval  face per pick
ns rest flat           0.57        0.58       0.58         0.59           0.57
ns wobble 2            0.45        0.45       0.44         0.45           0.46
area wobble 0.5        0.403       0.390      0.403        0.403          0.403
held wobble 2          65.9%       65.9%      65.9%        65.9%          65.7%
jump wobble 0.5        5.80        59.75      5.80         5.80           5.83
jump wobble 2          26.83       29.94      26.83        27.45          13.19
big wobble 2           31.0%       33.0%      31.0%        31.1%          29.7%
```

The legend is the one above (ns over the cold cap's; jump = a point's largest move over the shape's, lower is better; big = share of frames with a jump over a tenth of the shape's size, lower is better).

Stop 3 changes nothing again, interval clipping gives the same points a little slower, and Jolt's weighting makes the wobble far worse (a jump of 60 against 6 at half a degree), since a small change in depth moves the second pick across the face.

Per pick is the one that pays here. The face manifold had no warm seeding at all, and on the round shapes lying flat (wheel, ellipse, cylinder, frustum, cone) a 2 degree wobble made its points jump about 90 times the shape's move; per pick brings that to about 25, halving the mean, at no cost. On the cap it lost to the warm choice, which the face manifold doesn't have.

Per pick is the face manifold's default since (owner 2026-12-19, pick_keep 0.95), and the matrix's face sets with a history include it; the set "face no pick" turns it off. Run again with the default: face still 13.19 against face no pick 26.83 on the 2 degree wobble's jump, the rest within noise.

Interval clipping first lost area on an ellipse lying flat: its eight corners tie on depth, the reduction breaks ties by order, and turning the outline counter-clockwise had moved its first corner (the ring's deepest) to the end. It now keeps corner 0 first; what differences remain are exact ties in the last pick between symmetric points.

---

### What pays, all sets

The matrix is done with every set from the survey (2026-12-19). What is on by default now, and why:

```
both manifolds   pose shortcut (0.2 mm, 0.1 degrees)   at rest a 25th of the time, no jitter
both manifolds   warm contact query                     60 to 300 ns saved a frame while moving
cap              plane pruning, ring outlines           same points, 4 to 14% faster
cap              last frame's points, whole-set check   jumps halved while wobbling and sliding
face             cut at the margin                      held share on tilted rests doubled
face             per pick (0.95)                        jumps halved on round shapes rocking
```

What is off and a candidate to cut, kept as options until a solver can test them in a natural setting (owner 2026-12-19): the cap's other candidate modes (vertices, corners, deep), interval clipping on either manifold (same points, slower), stop 3 on either (changes nothing), depth weighting (Box3D's changes nothing, Jolt's loses area or makes the wobble far worse) and per pick on the cap (more jumps than the whole-set check). Since 2026-12-21 Jolt's pick is the cap's default all the same: under the solver (explorations/solver) the distance pick let 256-point sphere hulls roll off their small resting faces, taking points at the band's edge over the face's own corners, and Jolt's held them; the matrix's "depth dist" set is now the old pick. Its cost here (less area, larger jumps on the wobble, 4% of pairs changing when swapped) stands, so the choice is to be measured again with more scenes. The switches for plane pruning, ring outlines and the face cut can go as well; what they turn on stays.

With the defaults the face manifold costs about 0.57 of the cold cap's time at rest and the cap about 1.0, both falling to a 25th once still; while wobbling the face manifold takes 0.32 to 0.46 and the cap 0.70 to 0.96. The cap keeps its lead in area (0.53 against 0.39 of the true contact at rest) and held share (86% against 67% flat, 40% against 23% tilted).

---

### Open

The still scene showed the cap's real weakness, which the pose shortcut above fixes. On curved sides lying down (wheel, ellipse, cylinder and plate on their side) its points move 130 to 270 times as far as the shape does under 1e-5 noise, last frame's points don't help (they find no candidate within reach), and corners, which follows the shape, does. The face manifold's points stay put there but jump 1,500 times on the polygon box.

The cold cap also puts 2.8% of a still box's points beyond the margin or on the wrong side (by less than 1e-9; the warm one 0.08%), which the resting scenes never showed.

Left for a solver: bouncing and lifting pairs (the warm query's separating frames), the cut list above, and whether the pose shortcut's points, up to half a millimetre off the surfaces while wobbling, matter to a solver. With a history the warm choice can still leave out the deepest point (the library's tests found it in deep overlaps at margin 0).

## Conclusion

The cap finds the contact the library misses: more area on every kind, whole sides on noisy boxes, exact depths, no points out of contact, and symmetry in the two shapes. In the first exploration it was not ready for the library: its points sat at the margin and slid with small tilts, 4 to 6 times as far as the hull moved on curved hulls, and tuned it still cost 1.7 to 3.2 times as much.

Choosing the points from the deep part does not help (the section above): the sliding points are the ones that carry the contact's extent. Feature keys (the section above) make 97 to 98% of the points on curved hulls the same contact from frame to frame, moving with the hull; the rest is the reduction picking other candidates. Stored ids (the section above) take back part of the keys' cost for a fifth more memory per hull. Given the frame before's keys, the reduction keeps 99.8% of the points on curved hulls and they move with the hull, for 5% more time (the section above); the frame before's points, matched within half the margin in either shape's space, do the same without keys (the section above). The keys are now dropped (the section above): the points are unchanged and the cap is 8 to 17% faster. Every core type now has a cap (the section above): exact on all of them, the line where the library gives one point on capsules, cylinders, frustums and cones lying tilted, and three quarters of a hull face's contact against half. The cost, measured again without the stage clocks and profiled by stage (the section above), was 1.0 to 2.2 times the library's on the cores and 2.2 to 4.0 times on hulls, spread over every stage with no hot spot; without keys it is 1.0 to 1.9 times on the cores and 2.0 to 3.9 times on hulls.

The cap is now in the library beside the face manifold, both with an options struct and a history (section "In the library"), and the matrix has measured every idea from the physics engines survey on both (section "What pays, all sets"). With last frame's points, the pose shortcut and the warm contact query, the cap's points hold still at rest and move with the shape, and once a pair is still it costs a 25th of a full manifold. What is left needs a solver: the losing options to cut, and the scenes this exploration can only script.

## The points that touch go first

2026-12-23. Under a solver (explorations/solver, "The two manifolds over random hulls") round hulls resting on a small face rolled over: the reduction picks by area, and took points in the air over the face's own corners. Now it picks first among the points a tilt of `touch_tilt` (0.005 radians) would bring into contact, as long as they span at least `touch_area` (1%) of what all the points do.

| kind, tilt 0 | jump | area | held | cost ns |
|---|---|---|---|---|
| sphere 256 | 5.70 → 5.24 | 0.555 → 0.442 | 95.2 → 88.7 | 2,046 → 2,318 |
| cube cloud | 20.07 → 14.62 | 0.730 → 0.640 | 81.4 → 69.0 | 1,656 → 1,944 |

Legend: before → after, clang at v3, 2,000 poses. The points' jump between frames against the hull's (lower is better), their area over the true contact's and the percent of poses held (higher is better), ns per manifold with the contact query (lower is better).

Area and held fall, and the hulls rest better all the same: both columns count every point within the margin as holding the hull up, also those in the air. On hulls at rest under gravity, the points that touch now surround the centre of mass for 919 of 960 round hulls, from 3.

The choice also has to hold the deepest point now. Last frame's points were kept for their area alone, and a hull rolling through the ground lost its deepest point in 1,586 of 4,000 frames (the library's test "a rolling hull keeps its deepest point"), and sank. They are kept only with a point within 0.05 of the margin of the deepest.
