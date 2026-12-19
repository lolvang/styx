# mixed precision exploration

Whether a float hull's support scan should compute in fp32. Today batch::furthest_along on fp32 x, y and z arrays widens every value to fp64 as it loads and computes in fp64, so a float hull answers exactly as the double hull of its widened values. The float-shapes exploration found that scan 25-55% slower than the double one in cache. This exploration measures scans that compute in fp32 instead, on fp32 lanes that batch now has at every level (lanes_f: 8 floats at avx and up, 4 at v1 and v2, one in the scalar build).

`main.cpp` compares five scans:

```
fp64        the library's scan on fp64 arrays (the double hull's, the baseline)
widened     the library's scan on fp32 arrays (today's float hull)
fp32        dot products and maximum in fp32: the fp32 answer, which can differ
filtered    fp32 finds every point that could be the fp64 largest, fp64 decides among them:
            the widened scan's answer exactly
filtered64  the same on fp64 arrays, rounded to fp32 as they load
```

### How the filtered scan stays exact

For coordinates at most M in size and d rounded to fp32, the fp32 dot product ( x dx + y dy ) + z dz is within about 4 u M |d|_1 of the exact value (u = 2^-24: one rounding of d, the products and the two sums), and fp64's within a far smaller bound. So a point whose fp64 value is the largest has an fp32 value within twice their sum of the fp32 largest. The scan keeps every point at least that close, computes each one's fp64 value with the library's formula, and takes the largest, the lowest index on a tie, as the library does. It uses 8 u (10 u from fp64 arrays, whose values are rounded once more) to cover the threshold's own rounding.

The scan makes two passes. The first takes the fp32 largest of each block of points (at most 256 blocks, 64 points or more each). The second revisits only the blocks that reach the threshold: on a round hull one block, from which one point goes to fp64.

---

### Inputs

```
sphere          16 to 1,048,576 random points on a sphere of radius 10: a round hull's vertices
hull vertices   a lean hull of 2,000 points on an ellipsoid (about 1,280 vertices)
cube lattice    4,058 points of a 27 x 27 x 27 grid on a cube's surface, along its 26 axis and
                diagonal directions (exact ties), then random ones
flat face       4,096 points on a square face, z within 1e-7 of 1, directions within 1e-5 of
                its normal: near-ties below fp32's resolution
```

## Running

From the repo root; each builds once per level (v4, v3, avx, v2, v1, scalar) for the level's oldest CPU:

```sh
python zig.py explore mixed-precision
python msvc.py explore mixed-precision
```

## What it showed

2026-12-19, on the owner's Zen 5 machine, both compilers, every level.

### Accuracy

The same at every level and with both compilers (these are clang's; MSVC's hull and flat face draws differ slightly). Over 1,024 directions per row. "fp32 differs" counts the fp32 scan's picks that differ from the widened scan's; "worst" is the largest shortfall of such a pick's fp64 value, relative to the largest coordinate (lower is better). "filtered differs" and "filtered64 differs" count the picks that differ from the widened and the fp64 scan's; "candidates" is how many points per scan were decided in fp64, on average (lower is cheaper).

| points | n | fp32 differs | worst | filtered differs | candidates | filtered64 differs | candidates |
|---|---:|---:|---:|---:|---:|---:|---:|
| sphere | 16 | 0 | 0 | 0 | 1.00 | 0 | 1.00 |
| sphere | 64 | 0 | 0 | 0 | 1.00 | 0 | 1.00 |
| sphere | 4,096 | 0 | 0 | 0 | 1.01 | 0 | 1.01 |
| hull vertices | 1,277 | 0 | 0 | 0 | 1.00 | 0 | 1.00 |
| cube lattice | 4,058 | 0 | 0 | 0 | 5.57 | 0 | 5.57 |
| flat face | 4,096 | 267 | 1.1e-7 | 0 | 97.3 | 0 | 138.2 |

The filtered scans never differ, at any level, with either compiler. The fp32 scan differs only where values tie to within fp32's resolution, as on the flat face, and then by about fp32's resolution: the point it picks is as far along d as the best one to 1e-7 of the hull's size. On round hulls and real hull vertices it picks the same point.

---

### Speed

ns per scan, the best of 7, lower is better, over 1,024 directions (16 on the million points, 26 on the lattice). Ratios: fp32 and filtered against widened (today's float hull), filtered64 against fp64 (today's double hull); below 1 = faster. clang, then MSVC, at v3 (the avx and v4 rows are close to it), v2 (v1 alike) and the scalar build.

clang:

| level | points | n | fp64 | widened | fp32 | ratio | filtered | ratio | filtered64 | ratio |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| v3 | sphere | 16 | 4.0 | 4.3 | 11.8 | 2.77 | 14.8 | 3.48 | 18.4 | 4.61 |
| v3 | sphere | 64 | 8.7 | 13.0 | 8.1 | 0.63 | 20.9 | 1.61 | 28.9 | 3.33 |
| v3 | sphere | 512 | 61.2 | 93.9 | 35.4 | 0.38 | 47.6 | 0.51 | 111.7 | 1.83 |
| v3 | sphere | 4,096 | 486 | 761 | 252 | 0.33 | 254 | 0.33 | 780 | 1.60 |
| v3 | sphere | 1,048,576 | 195,963 | 197,763 | 94,363 | 0.48 | 98,019 | 0.50 | 202,725 | 1.03 |
| v3 | hull vertices | 1,277 | 155.6 | 244.4 | 87.5 | 0.36 | 94.9 | 0.39 | 263.3 | 1.69 |
| v3 | cube lattice | 4,058 | 488 | 769 | 257 | 0.33 | 499 | 0.65 | 1,071 | 2.19 |
| v3 | flat face | 4,096 | 530 | 785 | 284 | 0.36 | 1,018 | 1.30 | 2,129 | 4.02 |
| v2 | sphere | 16 | 7.3 | 8.1 | 6.4 | 0.79 | 14.5 | 1.79 | 14.6 | 2.01 |
| v2 | sphere | 64 | 22.7 | 25.9 | 11.8 | 0.46 | 17.9 | 0.69 | 28.2 | 1.24 |
| v2 | sphere | 512 | 186.5 | 203.4 | 101.6 | 0.50 | 109.5 | 0.54 | 173.7 | 0.93 |
| v2 | sphere | 4,096 | 1,488 | 1,556 | 537 | 0.34 | 502 | 0.32 | 1,054 | 0.71 |
| v2 | hull vertices | 1,277 | 481.0 | 487.9 | 157.0 | 0.32 | 161.2 | 0.33 | 383.4 | 0.80 |
| v2 | flat face | 4,096 | 1,607 | 1,538 | 474 | 0.31 | 1,371 | 0.89 | 2,536 | 1.58 |
| scalar | sphere | 16 | 14.6 | 15.5 | 7.6 | 0.49 | 11.3 | 0.73 | 13.6 | 0.94 |
| scalar | sphere | 512 | 184.9 | 215.0 | 136.7 | 0.64 | 147.8 | 0.69 | 235.5 | 1.27 |
| scalar | sphere | 4,096 | 1,445 | 1,650 | 769 | 0.47 | 764 | 0.46 | 1,374 | 0.95 |

MSVC:

| level | points | n | fp64 | widened | fp32 | ratio | filtered | ratio | filtered64 | ratio |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| v3 | sphere | 16 | 3.4 | 4.2 | 9.4 | 2.23 | 14.5 | 3.46 | 17.9 | 5.32 |
| v3 | sphere | 64 | 8.7 | 11.8 | 7.9 | 0.67 | 22.3 | 1.89 | 28.3 | 3.25 |
| v3 | sphere | 512 | 73.8 | 85.4 | 34.2 | 0.40 | 46.7 | 0.55 | 126.4 | 1.71 |
| v3 | sphere | 4,096 | 622 | 674 | 237 | 0.35 | 264 | 0.39 | 775 | 1.25 |
| v3 | hull vertices | 1,280 | 189.1 | 211.8 | 86.7 | 0.41 | 95.3 | 0.45 | 268.2 | 1.42 |
| v3 | flat face | 4,096 | 619 | 677 | 230 | 0.34 | 1,002 | 1.48 | 2,197 | 3.55 |
| v2 | sphere | 16 | 9.6 | 11.1 | 6.2 | 0.56 | 11.5 | 1.04 | 21.0 | 2.18 |
| v2 | sphere | 64 | 28.7 | 33.8 | 10.9 | 0.32 | 19.6 | 0.58 | 31.8 | 1.11 |
| v2 | sphere | 512 | 214.9 | 238.7 | 73.7 | 0.31 | 83.4 | 0.35 | 156.2 | 0.73 |
| v2 | sphere | 4,096 | 1,635 | 1,880 | 461 | 0.24 | 509 | 0.27 | 1,015 | 0.62 |
| scalar | sphere | 16 | 10.1 | 13.3 | 8.2 | 0.62 | 15.2 | 1.14 | 18.3 | 1.82 |
| scalar | sphere | 512 | 367.3 | 439.5 | 219.7 | 0.50 | 230.1 | 0.52 | 352.8 | 0.96 |

From a few hundred points on, the filtered scan runs at a third to a half of today's float scan's time, at every level and with both compilers, and is faster than the double hull's scan too (at v3, 0.50 to 0.78 of fp64's time from 512 points on). Its exactness costs little there: the fp32 scan, which can differ, is barely faster on round hulls.

Below that it loses at the 8-wide levels: 3.5 times today's time at 16 points and 1.6 to 1.9 times at 64. A fixed cost of about 2 ns (setting up the blocks and the threshold) plus the second pass's mispredicted branches, which the library's tight search for few points doesn't have (a side run with one direction throughout took 4 to 7 ns off at 16 points). At v1 and v2 it loses at 16 points (1.0 to 1.8 times) and gains from 64; in the scalar build it gains from 64 on, and at 16 with clang only.

It also loses where many values nearly tie: on the flat face each scan decides about 100 points in fp64, one at a time, 1.3 to 1.6 times today's time at the 8-wide levels. Such ties come from directions almost exactly along a large flat face's normal.

filtered64, the scan of double arrays rounded as they load, is slower than the fp64 scan at the 8-wide levels (1.3 to 1.9 times from 512 points on; the conversions cost more than the narrower arithmetic saves) and faster only at v1 and v2 (0.6 to 0.9 times from 512 points on).

### The climb

A lean hull from 512 vertices on climbs instead of scanning: from the start table's vertex it moves to the neighbour furthest along d while one beats the current vertex, about 6 neighbours a step. The exploration tries the climb two more ways. "filtered" computes the fp32 values of the vertex and its neighbours, then decides in fp64 (with the library's own hull_dot) only the neighbours within twice the error bound of their fp32 largest, in order: a neighbour left out can't be the one the library's climb picks, so the path and the answer are the same. "fp32" climbs in fp32 alone and finishes with the library's fp64 climb from where it stops, which can end at another vertex of the same value where vertices tie.

Lean hulls of 2,000 to 200,000 points on an ellipsoid (the lean hull's tolerance keeps them at 1,300 to 2,000 vertices), 1,024 directions. Neither variant's answer ever differed from the library's, and the filter computed fp64 values for 16% of the neighbours.

The first run had the filtered climb 2 to 9% slower than the library's with clang and 20 to 30% faster with MSVC. clang's assembly showed why the library's climb was slow there: it turned the update "if x > best, take u" into a compare, a conditional move and a running maximum (vucomisd, cmova, vmaxsd), so every neighbour's comparison waited on the one before, a chain of several cycles per neighbour; the double climb compiled the same way. Marked as a branch expected false (STYX_UNLIKELY, 2026-12-19), the update stays a branch, which the processor predicts past: clang's climbs went from about 46 to 31 ns on 2,000 vertices, double and float alike (47 to 31 for float, 58 to 33 for float at v4). MSVC already kept a branch, so nothing changed there. Both library climbs now carry the hint; the filtered climb has it too.

ns per climb with the hint, the best of 7, lower is better. Ratio = filtered / widened (the library's float climb), below 1 = faster.

| compiler | level | vertices | double | widened | filtered | ratio | fp32 |
|---|---|---:|---:|---:|---:|---:|---:|
| clang | v3 | 1,300 | 22.6 | 24.3 | 28.3 | 1.16 | 38.1 |
| clang | v3 | 1,998 | 29.7 | 30.7 | 35.4 | 1.15 | 50.2 |
| clang | v4 | 1,979 | 31.4 | 37.0 | 37.6 | 1.02 | 54.2 |
| clang | v2 | 1,998 | 30.2 | 30.5 | 37.6 | 1.23 | 50.2 |
| clang | scalar | 1,998 | 30.2 | 30.7 | 41.4 | 1.35 | 50.5 |
| MSVC | v3 | 1,275 | 39.8 | 45.1 | 35.0 | 0.78 | 47.1 |
| MSVC | v3 | 1,977 | 53.2 | 55.3 | 40.9 | 0.74 | 58.9 |
| MSVC | v4 | 1,977 | 53.4 | 55.4 | 41.0 | 0.74 | 59.0 |
| MSVC | v2 | 1,977 | 53.0 | 50.7 | 42.0 | 0.83 | 54.9 |
| MSVC | scalar | 1,977 | 53.3 | 50.7 | 41.6 | 0.82 | 54.8 |

With clang the filtered climb now loses 2 to 35%. With MSVC it saves 17 to 26%, yet stays slower than clang's library climb. The plain fp32 climb loses everywhere: its fp64 finish costs more than its comparisons save. So the fp32 filter isn't worth it for the climb (tried and dropped); the branch was the gain, for double and float hulls alike. Why MSVC's climb takes about 50 ns against clang's 30 is left open.

## Conclusion

The exact filter works: fp32 finds the candidates, fp64 decides between them, and the answer is the widened scan's at every level, with both compilers, on every input tried, near-ties included. It makes the float hull's scan two to three times faster from a few hundred points on, faster even than the double hull's scan, so a large polygon hull or face search would gain most. At the 8-wide levels it loses below about 100 to 200 points, which is most of the lean hull's scan range (the support climbs from 512 vertices on), so the library keeps the widening scan for few points at those levels. Double hulls gain nothing from it at avx and up, and the climb gains nothing from it either (see the climb above).

The owner chose a threshold per level (2026-12-19), at the crossover where the filter gains on average rather than where it always gains, since above it the gain is large. The exploration now also times 24 to 384 points. The filter loses at 80 points and gains from 96 at the 8-wide levels (with both compilers), loses at 32 and gains from 48 at v1 and v2, and in the scalar build gains from 16 averaged over clang and MSVC. The library's batch::furthest_along on fp32 arrays with a bound uses it from 88 points at avx and up, 40 at v1 and v2 and 16 in the scalar build (each level's extremes_level::filtered_from), the widened scan below; float hulls store the bound (their largest coordinate) and use it for the support's scan and the face search.

Unlike this exploration's version, the library's scales d to a largest component of 1 for the fp32 part, so that neither a tiny nor a huge direction leaves fp32's range, and falls back to the widened scan for a zero or non-finite d or a bound out of fp32's comfortable range. Its test includes a plane of coordinates up to 1,000 seen nearly along its normal, where the fp32 products nearly cancel: there the furthest point's fp32 value is below the fp32 largest in about one direction in five, by at most 0.8 u bound |d|_1 against the margin's 16, and with no margin the test fails.
