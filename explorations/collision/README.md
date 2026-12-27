# Exploration: GJK and EPA against MPR, and a hybrid

The thesis behind styx's collision code ("Real-time Collision Detection with Implicit Objects", Uppsala University, 2010) compared GJK with EPA against MPR on random pairs of five shapes, over a sweep of how likely the shapes are to intersect. This is that benchmark redone on styx.

## Files

`bench.cpp` makes the five shapes, each about 1 across: a box, an ellipsoid, a round box (a box core with radius 0.1), a hull of 50 random points in a ball and a cone (a frustum with a top radius of 0). Each row places 4,000 random pairs with random orientations, their centres a set distance apart in a random direction, from 0 (always overlapping) to 1.5 (almost never).

Over the same pairs it times five queries:

```
gjk_int    gjk_intersect( a, b )                  GJK, stops as soon as the answer is known
mpr_int    mpr_intersect( a, b )
contact    gjk_epa_contact( a, b, scratch, 0 )    GJK distance, then EPA when the cores overlap
contact_m  gjk_epa_contact( a, b, scratch )       the same with the default margin, 0.01
mpr_pen    mpr_penetration( a, b )
```

Each row also reports the share of pairs that intersect, the mean iterations of GJK (in contact), EPA (over the pairs that needed it) and MPR, how often MPR and GJK disagree on intersection, how many EPA or MPR runs stopped at the iteration limit, and MPR's depth over the least depth gjk_epa_contact() finds.

`hybrid.cpp` answers a depth query with MPR first and hands MPR's state to GJK or EPA only when the answer needs them. See "A hybrid" below.

## Running

```
python build.py explore collision-bench
```

```
python build.py explore collision-bench -Dcompiler=msvc
```

For the hybrid, `collision-hybrid` in place of `collision-bench`.

## Results

2026-12-12, clang at v3 on the owner's Zen 5 machine. Times are ns per query, the fastest of five passes; lower is better. The iteration columns are mean counts. Depth is MPR's depth divided by the least depth, where 1 means the same and higher means further off.

| centres apart | intersect | gjk_int | mpr_int | contact | mpr_pen | EPA iterations | MPR iterations | depth |
|---|---|---|---|---|---|---|---|---|
| 0.00 | 100% | 156 | 121 | 6,956 | 818 | 27.1 | 17.6 | 1.237 |
| 0.30 | 100% | 169 | 122 | 4,413 | 876 | 19.0 | 18.6 | 1.073 |
| 0.60 | 99% | 182 | 132 | 4,102 | 921 | 18.3 | 19.4 | 1.035 |
| 0.75 | 87% | 226 | 168 | 3,624 | 849 | 17.6 | 17.7 | 1.023 |
| 0.90 | 53% | 239 | 157 | 2,765 | 559 | 17.6 | 11.8 | 1.017 |
| 1.05 | 20% | 197 | 102 | 1,946 | 246 | 16.7 | 5.1 | 1.014 |
| 1.20 | 3.5% | 128 | 55 | 1,388 | 78 | 17.7 | 1.1 | 1.016 |
| 1.50 | 0% | 76 | 37 | 900 | 37 | | 0.0 | |

MPR answers intersection 1.2 to 2.6 times faster than GJK and never disagreed with it. Its depth costs 5 to 20 times less than gjk_epa_contact(), and comes out 1 to 24% above the least depth: it measures along the ray between the centres, which is close to the best direction when the shapes overlap a little and worst when their centres coincide.

gjk_epa_contact() is slow for two reasons. GJK's distance runs to full precision (12 iterations, about 0.9 µs) even for pairs that are far apart, where an intersection query stops after a few. And EPA costs about 220 ns per iteration against GJK's 75, and converges slowly on curved shapes: with the centres together, 149 of 4,000 EPA runs stopped at the 128-iteration limit. The margin changes nothing here, since these shapes overlap far deeper than 0.01.

---

## A hybrid: MPR first, GJK or EPA only when needed

MPR is fast at deciding whether shapes intersect, but its depth is only an estimate; GJK with EPA is exact but slower. The hybrid answers a depth query (do the shapes intersect, and if so how deep, along which normal, at which points) by running MPR first and calling GJK or EPA only when the answer needs them, starting them from what MPR already found. A query that needs the distance of separated shapes gains nothing from MPR, so it returns no distance: such a caller should call gjk_epa_contact() directly.

### How it works

MPR runs on the cores, not the rounded shapes, so that its points are points GJK and EPA can use (they work on the cores and add the radii afterwards). The margin is applied first, as gjk_epa_contact() does. The rounded shapes are the cores widened by the sum of the radii r, so they intersect when the cores come within r. Every time MPR finds the origin outside the cores, it is through a support point of the cores' difference in some unit direction, with support value h < 0; h < -r proves the rounded shapes apart too, and that one comparison is the only place the radii enter. MPR then ends in one of three ways:

```
far      h < -r: the shapes are apart, no contact; the query ends in MPR
inside   the origin is in the tetrahedron of MPR's interior point (the centres' difference) and
         its portal: core points around the origin, which is all EPA needs to start; the depth
         is EPA's plus r
near     the cores are apart but maybe within r: GJK, seeded with the support points MPR found
```

In the near case GJK starts from MPR's support points instead of a single direction (`helpers::gjk_seeded`, which `gjk()` now calls with one point): the portal and the last support point, which lie on the side of the cores facing the origin. It first runs in its intersect mode, which stops as soon as a direction separates the cores by more than the radii; only when the shapes do intersect does it go on to the distance, from that run's simplex, and the depth is r minus the distance.

### Results

`hybrid.cpp` (`collision-hybrid`) times, over the pairs of `bench.cpp` and over pairs resting at a set distance:

```
contact    gjk_epa_contact( a, b, scratch, margin )
mpr_pen    mpr_penetration: MPR's depth along its portal, an estimate
mpr+cont   mpr_intersect, then gjk_epa_contact() from scratch when the shapes intersect
hyb_cold   the hybrid with GJK started from MPR's last direction, in distance mode
hyb_warm   the hybrid as above: GJK seeded with MPR's points, intersect mode first (hyb_core in the output)
```

For intersection alone it also times the core MPR (with the seeded GJK when near) against gjk_intersect() and mpr_intersect(). The resting pairs are placed by bisection along a random direction until gjk_epa_contact() without margin gives the distance; with the default margin, which rounds the edges of boxes, cylinders and frustums by 0.01, a share of the pairs at -0.002 no longer touch.

2026-12-13, clang at v3. Times are ns per query, the fastest of five passes; lower is better. "Ends in" is the share of hybrid queries that end in MPR, GJK and EPA; the GJK iterations are mean counts over the near pairs.

**The sweep** (centres a set distance apart, margin 0):

| centres apart | intersect | contact | mpr_pen | mpr+cont | hyb_cold | hyb_warm | ends in MPR / GJK / EPA | GJK its: contact / cold / warm |
|---|---|---|---|---|---|---|---|---|
| 0.00 | 100% | 6,282 | 835 | 6,454 | 6,425 | 6,380 | 0 / 2 / 98% | 3.7 / 3.7 / 2.7 |
| 0.30 | 100% | 4,352 | 895 | 4,482 | 4,460 | 4,472 | 0 / 0 / 100% | |
| 0.60 | 99% | 3,945 | 917 | 4,074 | 3,872 | 3,893 | 1 / 1 / 98% | 10.2 / 9.2 / 5.3 |
| 0.75 | 86% | 3,540 | 849 | 3,433 | 3,217 | 3,174 | 12 / 9 / 79% | 12.9 / 12.6 / 7.5 |
| 0.90 | 54% | 2,763 | 581 | 1,971 | 1,917 | 1,841 | 40 / 19 / 41% | 13.7 / 13.4 / 7.9 |
| 1.05 | 19% | 1,902 | 246 | 674 | 704 | 646 | 74 / 14 / 12% | 12.1 / 11.9 / 6.4 |
| 1.20 | 2.7% | 1,372 | 73 | 111 | 130 | 119 | 94 / 4 / 1% | 9.4 / 9.3 / 4.9 |
| 1.50 | 0% | 919 | 38 | 38 | 48 | 47 | 100 / 0 / 0% | |

**Resting pairs** (default margin 0.01):

| distance | intersect | contact | mpr_pen | mpr+cont | hyb_cold | hyb_warm | ends in MPR / GJK / EPA | GJK its: contact / cold / warm |
|---|---|---|---|---|---|---|---|---|
| +0.005 | 0% | 2,393 | 331 | 361 | 1,265 | 404 | 44 / 56 / 0% | 16.6 / 16.3 / 3.3 |
| -0.002 | 65% | 2,454 | 1,087 | 3,005 | 2,350 | 1,832 | 12 / 72 / 16% | 17.8 / 17.4 / 9.4 |
| -0.020 | 100% | 2,939 | 1,097 | 3,673 | 2,893 | 2,856 | 0 / 52 / 48% | 14.5 / 14.1 / 11.0 |

The hybrid and the core MPR never disagreed with gjk_epa_contact() and GJK on intersection, and the hybrid's depth matched gjk_epa_contact()'s to EPA's tolerance (within 1e-9 of the depth, apart from the pairs where both stop at the iteration limit with the centres together).

### What it shows

When the shapes are apart the query costs what MPR costs: 47 against 919 ns with no pair intersecting, 11 times faster with 3% intersecting, 3 times with a fifth. Pairs that are apart but within the radii, where MPR's own test can't decide, were the expensive case: a full distance in GJK only to find them apart (1,265 ns in the +0.005 row). GJK's intersect mode, started from MPR's points, settles them in 3.3 iterations, 404 ns, close to mpr_intersect on the rounded shapes.

When the shapes intersect, the hybrid is never more than 2% slower than gjk_epa_contact() and usually faster: EPA starts from MPR's tetrahedron without gjk_epa_contact()'s GJK search for the overlap, and the shallow pairs get the distance from a seeded GJK. Shallow resting contacts, the case a physics engine sees most, run 25% faster than gjk_epa_contact(), and the deepest rows run within 2% either way, since EPA takes nearly all the time.

Seeding GJK with MPR's points saves fewer iterations than one might hope when it has to run to the distance (17.4 to 14 in an earlier run without the intersect-mode step): on curved shapes GJK spends most of its iterations converging to its 1e-12 tolerance, not finding the right region. Most of the saving comes from stopping early when the shapes are apart.

Two things still cost a little. MPR on the cores is about 6 ns slower than mpr_intersect even when every pair ends in MPR (the radius test takes a length), and up to 18% slower where the round box often comes within its radius, since those pairs go on to GJK. And an earlier version that handed the tetrahedron of the rounded shapes to EPA on the rounded shapes was 10 to 15% slower than gjk_epa_contact() with all pairs intersecting: EPA converges more slowly on rounded surfaces, which is why everything here works on the cores.

The library's versions, contact() and intersect() (collision plan step 7b), are timed beside these as lib and lib_int. They agree with hyb_core on every pair, on intersection and to 1e-9 in depth, and take the same time.

### Large radii on volume cores

The radius test is free when the radius is small, but a large radius on a core with volume might change the picture. MPR's last direction comes from the ray between the centres, so its far test proves "apart" only when the gap along that direction is wider than the radii, and more pairs fall into the band GJK has to settle. The other choice is to let MPR grow its supports by the radius, so that its far test is exact. Each vertex keeps the cores' points while its w grows by part of the radii along the direction, so the hand-over still gets core points:

```
hyb_core   MPR on the cores; the radii only in the far test (the hybrid above)
hyb_spl    MPR on the cores grown by each radius beyond the margin; the margin is the near band
hyb_full   MPR on the rounded shapes: the far test is exact, nothing is near
```

When MPR on grown cores finds the origin inside, only the grown shapes are proved to overlap. Its tetrahedron, in core points, goes to EPA if it still holds the origin; otherwise GJK on the cores, seeded with the portal, decides between EPA and the shallow depth. Seeding GJK with MPR's interior point as well gave a wrong depth (EPA stopped at once): that point is the centres' difference, not a support point.

The shapes are a round box (core 0.3 × 0.2 × 0.15, radius 0.2), a round cylinder, a round hull and a round cone (radius 0.15), and the same with the radii doubled, against each other, with the default margin.

2026-12-13, clang at v3. ns per query, the fastest of five passes; lower is better. "Ends in" is the share of queries ending in MPR, GJK and EPA, for hyb_core and then hyb_full.

**Intersection only:**

| radii | centres apart | intersect | gjk_int | mpr_int (rounded) | mpr_core |
|---|---|---|---|---|---|
| ×1 | 0.00 | 100% | 82 | 152 | 136 |
| ×1 | 0.56 | 100% | 58 | 155 | 206 |
| ×1 | 0.84 | 87% | 85 | 209 | 126 |
| ×1 | 1.12 | 10% | 94 | 99 | 61 |
| ×1 | 1.40 | 0% | 62 | 46 | 47 |
| ×2 | 0.72 | 100% | 34 | 160 | 158 |
| ×2 | 1.08 | 97% | 46 | 190 | 64 |
| ×2 | 1.44 | 15% | 72 | 113 | 56 |
| ×2 | 1.80 | 0% | 61 | 47 | 47 |

**Depth:**

| radii | centres apart | intersect | contact | hyb_core | hyb_spl | hyb_full | ends in, core | ends in, full |
|---|---|---|---|---|---|---|---|---|
| ×1 | 0.00 | 100% | 4,806 | 4,906 | 5,192 | 6,261 | 0 / 2 / 98% | 0 / 76 / 24% |
| ×1 | 0.56 | 100% | 3,052 | 2,999 | 3,054 | 3,076 | 0 / 31 / 69% | 0 / 66 / 34% |
| ×1 | 0.84 | 86% | 1,527 | 1,335 | 1,442 | 1,437 | 6 / 91 / 3% | 14 / 86 / 0% |
| ×1 | 1.12 | 11% | 989 | 136 | 191 | 186 | 83 / 17 / 0% | 89 / 11 / 0% |
| ×2 | 0.72 | 100% | 2,250 | 1,980 | 2,103 | 2,122 | 0 / 79 / 21% | 0 / 96 / 4% |
| ×2 | 1.08 | 96% | 1,046 | 976 | 1,172 | 1,175 | 1 / 99 / 0% | 4 / 96 / 0% |
| ×2 | 1.44 | 14% | 742 | 114 | 166 | 174 | 80 / 20 / 0% | 86 / 14 / 0% |

Every variant agreed with gjk_epa_contact() on intersection, and the depths matched it within 2e-9. The 6,261 at ×1, 0.00 is probably noise: mpr+cont was 6,126 in the same run and about 5,000 in others.

MPR on the cores wins here too. More pairs do end in GJK with core MPR (17 against 11% at ×1, 1.12), but proving them apart costs a few cheap iterations on the cores, while MPR on the rounded shapes refines its portal over curved surfaces for longer: 61 against 99 ns for intersection, and 136 against 186 for depth, with a tenth of the pairs intersecting. When the shapes overlap, MPR on grown shapes proves only that the grown shapes overlap, and in most deep pairs its tetrahedron misses the cores' overlap (76% with the centres together), so it needs GJK as well. Splitting the radius at the margin behaves like the full rounding, since the margin is small next to these radii.

So the radius stays out of MPR, and a separate field for the geometric radius would buy nothing. One more finding: for intersection alone, with large radii and overlapping pairs, GJK's intersect mode (34 to 96 ns) beats both MPRs (136 to 209), because it stops as soon as the cores come within the radii, which happens quickly when the radii are large.

The cost left to attack is EPA's, about 220 ns per iteration and 17 to 27 iterations on these shapes.

---

### MPR switching to the rounded shapes where the cores can't tell

The library's intersect() runs MPR on the cores and hands the pairs it can't settle to GJK. The variant here, mpr_sw, keeps to MPR: when the cores' result can't tell (the cores apart but within the radii, flat cores, the origin on the ray), it carries on with the rounded shapes' support points. Calling those pairs collisions instead would be wrong, since MPR's support value bounds the distance only along its own direction and so gives false positives.

The switch keeps the portal it has. Its core points lie inside the rounded difference, so the inside test (a tetrahedron of points inside) and the outside test (a support plane of the rounded difference) stay exact. A switch in discovery, before there is a portal, starts discovery again on the rounded shapes.

Same runs as the tables above, 2026-12-13, clang at v3, two runs that agreed within about 5%. ns per query, the fastest of five passes; lower is better. "Switched" is the share of queries that switched, "after" their mean MPR iterations after the switch. The resting pairs are the thesis's shapes placed at the given gap with gjk_epa_contact().

| shapes | centres apart or gap | intersect | mpr_int | lib_int | mpr_sw | switched | after |
|---|---|---|---|---|---|---|---|
| thesis | 0.00 | 100% | 129 | 135 | 126 | 1% | 0.0 |
| thesis | 0.90 | 53% | 163 | 186 | 177 | 18% | 2.9 |
| thesis | 1.20 | 3% | 61 | 62 | 56 | 4% | 4.3 |
| thesis, resting | +0.005 | 0% | 325 | 355 | 322 | 34% | 5.9 |
| thesis, resting | -0.002 | 100% | 365 | 407 | 369 | 36% | 6.1 |
| thesis, resting | -0.020 | 100% | 277 | 310 | 286 | 36% | 3.7 |
| large radii ×1 | 0.56 | 100% | 162 | 217 | 207 | 31% | 0.8 |
| large radii ×1 | 0.84 | 87% | 213 | 124 | 235 | 92% | 2.7 |
| large radii ×1 | 1.12 | 10% | 104 | 63 | 97 | 17% | 5.5 |
| large radii ×2 | 0.72 | 100% | 159 | 147 | 208 | 79% | 1.2 |
| large radii ×2 | 1.08 | 97% | 191 | 64 | 189 | 99% | 2.2 |

Every pair agreed with gjk_intersect().

With small radii mpr_sw is as fast as mpr_intersect (within about 5% either way) and 5 to 10% faster than intersect() on the resting pairs and in the contact band. With large radii it loses: where most pairs come within the radii it takes mpr_intersect's time, two to three times intersect()'s (235 against 124 ns, 189 against 64). Counting where the switches happen explains it. With large radii most come at MPR's first support point, before there is a portal to keep, so what follows is plain MPR on the rounded shapes, with its slow refinement over curved surfaces. GJK seeded with the cores' points settles those pairs far faster.

So mpr_sw doesn't beat what we have. With small radii it is mpr_intersect's speed by another route, and with large radii it is mpr_intersect's slowness. intersect() and mpr_intersect() stay as they are, and the documentation's advice (mpr_intersect for small or no radii) still holds.

This may come from the shapes tested rather than the method. The switches come at the first support point because the cores' difference doesn't reach the origin along the line between the centres, which is typical of these compact shapes with large radii. Long or flat shapes, such as capsules, thin boxes and elongated hulls, could move the switch later, where keeping the portal pays. Polyhedra with radii are the likeliest winners: on flat faces MPR on the cores finds its portal quickly, and the switch then only adds the radius over a few iterations. The set has one such shape now (the round hull, 50 points), so the next one should have more, with few and many vertices. mpr_sw stays in the exploration, to be measured again once it has more kinds of shape.
