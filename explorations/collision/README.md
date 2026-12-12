# Exploration: GJK and EPA against MPR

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

## Running

```
zig build collision-bench
```

```
python build.py collision-bench
```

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
