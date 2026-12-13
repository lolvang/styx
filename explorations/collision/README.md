# Exploration: GJK and EPA against MPR, and a hybrid

The thesis behind styx's collision code ("Real-time Collision Detection with Implicit Objects", Uppsala University, 2010) compared GJK with EPA against MPR on random pairs of five shapes, over a sweep of how likely the shapes are to intersect. This is that benchmark redone on styx.

## Files

`bench.cpp` makes the five shapes, each about 1 across: a box, an ellipsoid, a round box (a box core with radius 0.1), a hull of 50 random points in a ball and a cone (a frustum with a top radius of 0). Each row places 4,000 random pairs with random orientations, their centres a set distance apart in a random direction, from 0 (always overlapping) to 1.5 (almost never).

Over the same pairs it times five queries:

```
gjk_int    intersect( a, b )                GJK, stops as soon as the answer is known
mpr_int    mpr_intersect( a, b )
contact    contact( a, b, scratch, 0 )      GJK distance, then EPA when the cores overlap
contact_m  contact( a, b, scratch )         the same with the default margin, 0.01
mpr_pen    mpr_penetration( a, b )
```

Each row also reports the share of pairs that intersect, the mean iterations of GJK (in contact), EPA (over the pairs that needed it) and MPR, how often MPR and GJK disagree on intersection, how many EPA or MPR runs stopped at the iteration limit, and MPR's depth over the least depth contact() finds.

`hybrid.cpp` answers a depth query with MPR first and hands MPR's state to GJK or EPA only when the answer needs them. See "A hybrid" below.

## Running

```
zig build collision-bench
```

```
python build.py collision-bench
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

MPR answers intersection 1.2 to 2.6 times faster than GJK and never disagreed with it. Its depth costs 5 to 20 times less than contact() with EPA, and comes out 1 to 24% above the least depth: it measures along the ray between the centres, which is close to the best direction when the shapes overlap a little and worst when their centres coincide.

contact() is slow for two reasons. GJK's distance runs to full precision (12 iterations, about 0.9 µs) even for pairs that are far apart, where an intersection query stops after a few. And EPA costs about 220 ns per iteration against GJK's 75, and converges slowly on curved shapes: with the centres together, 149 of 4,000 EPA runs stopped at the 128-iteration limit. The margin changes nothing here, since these shapes overlap far deeper than 0.01.

---

## A hybrid: MPR first, GJK or EPA only when needed

MPR is fast at deciding whether shapes intersect, but its depth is only an estimate; GJK with EPA is exact but slower. The hybrid answers a depth query (do the shapes intersect, and if so how deep, along which normal, at which points) by running MPR first and calling GJK or EPA only when the answer needs them. A query that needs the distance of separated shapes gains nothing from MPR, so it returns no distance: such a caller should call contact() directly.

MPR runs on the cores, not the rounded shapes, so that its state can go to GJK and EPA as it is (they work on the cores and add the radii afterwards). The rounded shapes are the cores widened by the sum of the radii r, so they intersect when the cores come within r. Every time MPR finds the origin outside the cores, it is through a support point of the cores' difference in some unit direction, with support value h < 0; h < -r proves the rounded shapes apart too, and that one comparison is the only place the radii enter. MPR then ends in one of three ways:

```
far      h < -r: the shapes are apart, no contact; the query ends in MPR
inside   the origin is in the tetrahedron of MPR's interior point (the centres' difference) and
         its portal: core points around the origin, which is all EPA needs to start; the depth
         is EPA's plus r
near     the cores are apart but maybe within r: GJK on the cores, starting from MPR's last
         direction, gives the distance, and the depth is r minus it
```

Shapes without radius reach "near" only when they touch; here only the round box has one. `hybrid.cpp` (`collision-hybrid`) times the hybrid and, for intersection alone, the same core MPR (GJK in its intersect mode when near) against the library's queries over the pairs of `bench.cpp`:

```
gjk_int    intersect( a, b )
mpr_int    mpr_intersect( a, b ): MPR on the rounded shapes
mpr_core   MPR on the cores with the radius test, GJK when near
contact    contact( a, b, scratch, 0 ): GJK distance, EPA when the cores overlap
mpr_pen    mpr_penetration: MPR's depth along its portal, an estimate
mpr+cont   mpr_intersect, then contact() from scratch when the shapes intersect
hybrid     the query above
```

2026-12-13, clang at v3.

| centres apart | intersect | gjk_int | mpr_int | mpr_core | contact | mpr_pen | mpr+cont | hybrid | ends in MPR / GJK / EPA |
|---|---|---|---|---|---|---|---|---|---|
| 0.00 | 100% | 157 | 124 | 125 | 6,325 | 828 | 6,501 | 6,430 | 0 / 2 / 98% |
| 0.30 | 100% | 172 | 124 | 123 | 4,259 | 890 | 4,410 | 4,359 | 0 / 0 / 100% |
| 0.60 | 99% | 184 | 134 | 139 | 4,066 | 922 | 4,195 | 3,968 | 1 / 1 / 98% |
| 0.75 | 87% | 224 | 168 | 197 | 3,578 | 846 | 3,462 | 3,233 | 12 / 9 / 80% |
| 0.90 | 53% | 240 | 169 | 195 | 2,736 | 562 | 1,947 | 1,885 | 40 / 19 / 41% |
| 1.05 | 20% | 192 | 100 | 116 | 1,943 | 245 | 678 | 686 | 73 / 14 / 13% |
| 1.20 | 3.5% | 128 | 56 | 61 | 1,391 | 79 | 152 | 156 | 93 / 5 / 2% |
| 1.50 | 0% | 74 | 37 | 42 | 906 | 38 | 38 | 41 | 100 / 0 / 0% |

Legend: ns per query, the fastest of five passes, lower is better; the last column is the share of hybrid queries that end in each algorithm. mpr_core and the hybrid never disagreed with GJK on intersection, and the hybrid's depth matched contact()'s to EPA's tolerance (within 1e-9 of the depth, apart from the pairs where both stop at the iteration limit with the centres together).

The hybrid gives contact()'s depth at MPR's cost when the shapes are apart: 41 against 906 ns when none intersect, 9 times faster when 3.5% do, 2.8 times at a fifth and 1.45 at a half. When they all intersect it runs within 3% of contact(), either way, since EPA takes nearly all the time; handing it MPR's tetrahedron costs nothing compared with GJK's final simplex. Against mpr_intersect followed by contact() from scratch, the hand-over saves 2 to 7% where most pairs intersect, the GJK search that contact() repeats.

Two things cost a little. MPR on the cores is about 5 ns slower than on the rounded shapes even when every pair ends in MPR (the radius test takes a length), and 15 to 17% slower in the rows where the round box often comes within its radius, since those pairs go on to GJK; the hybrid needs GJK there anyway, for the exact depth. And an earlier version that handed the tetrahedron of the rounded shapes to EPA on the rounded shapes was 10 to 15% slower than contact() with all pairs intersecting: EPA converges more slowly on rounded surfaces, which is why everything here works on the cores.

The cost left to attack is EPA's, about 220 ns per iteration and 17 to 27 iterations on these shapes.
