# Exploration: a float hull's support in fp32 only, in contact queries

A float hull (hull_dataf) stores its vertices in fp32. Its support scans them widened to fp64, or with the fp32 filter that decides in fp64, so it always returns the furthest vertex as fp64 finds it. This exploration asks whether a scan in fp32 only is worth taking. Such a scan is cheaper, but where vertices nearly tie it may return one that falls short of the furthest, by at most about 8 u bound |d|₁ (u = 2⁻²⁴).

The library's answer is the yardstick. The owner decided (float-shapes plan, decision 0.5) that a float hull need not answer as the double hull does, only within rounding. So every answer is compared with a double hull holding the same widened values. The original double hull, before its values were rounded to fp32, is compared with it too: that difference is what storing the hull in fp32 costs anyway.

Everything here is temporary. The switches are hooks the library calls (src/geometric/helpers/hooks.inl), and nothing of it is meant to stay as it is.

## Files

`main.cpp` builds 32 hulls of each kind and size and runs 2,048 queries on them, the best of 5:

```
sphere          points on a sphere, 16 to 512
ellipsoid       the same scaled by 0.6 in y and 0.35 in z
prism           a prism on an n/2-gon, 8 to 256 points (8 is a box); make_hull_data
                keeps about 140 vertices of the larger ones
prism, resting  the same prisms stacked cap on cap: B's lower cap on A's upper one,
                up to 1% apart or into each other, turned by up to 1e-3 (a quarter
                exactly aligned)
```

The random pairs are at random rotations and offsets of 1 to 2.4. Each query runs through gjk_epa_contact, contact (MPR first) and manifold, in five variants:

```
O  the original double hull
W  a double hull holding the float hull's values, widened: the reference
F  the float hull as the library has it
S  F with its scan in fp32 only (the hook STYX_HOOK_FP32_SCAN)
E  S with EPA allowing for the shortfall in its upper-bound check (temp_epa_allow)
```

The fp32 scan is batch::furthest_along_in_fp32. It works in one pass, as the widened scan's chains do: each lane keeps its largest fp32 value and the index that reached it first. It does not divide d, and it falls back to the widened scan where d or the products could leave fp32's normal range.

EPA's allowance is temp_support_shortfall per shape: 8 u √3 bound for a float hull that scans in fp32, else 0. EPA adds the two shapes' allowances to its tolerance in the check that stops it once a face passes the upper bound. Its convergence test is left as it is (see the findings).

The program also counts support calls per query, unconverged queries, and EPA's early stops by reason (the hooks STYX_HOOK_SUPPORT_CALL and STYX_HOOK_EPA_EXIT). Its `chain` and `climb` arguments time the scans alone, chained, and check the climb against the scan on double hulls.

## Running

```
python build.py explore fp32-support
```

```
python build.py explore fp32-support -Dcompiler=msvc
```

programs.json runs it at every level, each built for its oldest CPU.

## Results

### Speed

Below, contact() at v3 on both compilers.

ns per query, the best of 5, lower is better. F is the float hull as the library has it; E its fp32 scan with EPA's allowance. E / F below 1 = faster. Calls: support calls per query, F → E.

| kind | points | clang F | clang E | E / F | MSVC F | MSVC E | E / F | calls F → E |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| sphere | 16 | 556 | 577 | 1.04 | 599 | 617 | 1.03 | 12.2 → 12.2 |
| sphere | 64 | 1385 | 1283 | 0.93 | 1443 | 1358 | 0.94 | 22.0 → 22.0 |
| sphere | 128 | 2084 | 1793 | 0.86 | 2180 | 1885 | 0.86 | 26.6 → 26.6 |
| sphere | 256 | 3306 | 2632 | 0.80 | 3319 | 3025 | 0.91 | 31.5 → 31.5 |
| ellipsoid | 128 | 469 | 378 | 0.81 | 498 | 437 | 0.88 | 7.4 → 7.4 |
| prism | 64 | 1103 | 983 | 0.89 | 1291 | 1421 | 1.10 | 17.1 → 17.1 |
| prism | 128 | 1496 | 1219 | 0.81 | 1744 | 1304 | 0.75 | 19.0 → 19.0 |
| prism, resting | 64 | 824 | 644 | 0.78 | 948 | 725 | 0.76 | 16.0 → 14.3 |
| prism, resting | 128 | 1097 | 755 | 0.69 | 1275 | 880 | 0.69 | 16.7 → 14.8 |

Across every level, E / F for contact() (same legend; first number clang, second MSVC):

| level | sphere 16 | sphere 64 | sphere 256 | prism 64 | prism 256 | resting 64 | resting 256 |
|---|---|---|---|---|---|---|---|
| scalar | 0.96, 0.96 | 1.01, 1.01 | 1.04, 0.99 | 1.00, 0.99 | 1.02, 0.96 | 1.02, 0.97 | 0.96, 0.99 |
| v1 | 0.95, 0.91 | 0.97, 0.99 | 1.03, 0.99 | 0.99, 0.99 | 1.00, 1.00 | 0.99, 0.98 | 0.97, 0.99 |
| v2 | 0.94, 0.92 | 0.96, 0.97 | 1.00, 1.02 | 0.93, 1.00 | 1.03, 0.99 | 0.97, 0.97 | 0.98, 0.98 |
| avx | 1.06, 1.05 | 0.95, 0.97 | 0.77, 0.94 | 0.87, 0.91 | 0.86, 1.05 | 0.80, 0.79 | 0.70, 0.91 |
| v3 | 1.04, 1.03 | 0.93, 0.94 | 0.80, 0.91 | 0.89, 1.10 | 0.86, 1.02 | 0.78, 0.76 | 0.69, 0.88 |
| v4 | 1.03, 1.04 | 0.95, 0.95 | 0.83, 0.88 | 0.89, 0.93 | 0.85, 1.09 | 0.77, 0.77 | 0.71, 0.87 |

At scalar, v1 and v2 most of these hulls climb (from 32 vertices at scalar, 64 at SSE), so the scan does not run and the ratios stay near 1. At avx and up, E gains 5–30% from 64 vertices on, and loses up to 6% at 16. Random prisms under MSVC are the exception, between 0.75 and 1.10.

Resting stacks need fewer support calls with E: about 15 against 17 per query. On the nearly flat caps, fp32 rounds many vertices to exact ties and the scan takes the first of them. The fp64 scan picks among values that differ by 1e-16, and EPA spends more iterations on the facets that makes. gjk_epa_contact and manifold gain about as much as contact().

---

### Iterations

The program also prints, per row, the mean GJK, EPA and MPR iterations and support calls per query of every variant (lines starting with "iter"). Below, gjk_epa_contact at v3 with clang, means per query, lower is cheaper. O is the original double hull, W the double hull of the fp32 values, E the fp32 scan with EPA's allowance; F matches W exactly and S matches E to 0.1.

| kind | points | GJK O, W, E | EPA O, W, E | support calls O, W, E |
|---|---:|---|---|---|
| sphere | 128 | 5.07, 5.08, 5.08 | 10.21, 10.20, 10.20 | 30.6, 30.6, 30.6 |
| ellipsoid | 128 | 7.02, 7.02, 7.02 | 1.51, 1.51, 1.51 | 17.1, 17.1, 17.1 |
| prism | 64 | 6.12, 6.47, 6.27 | 5.46, 5.86, 5.58 | 23.2, 24.7, 23.7 |
| prism | 256 | 6.87, 7.32, 7.04 | 6.55, 7.06, 6.72 | 26.8, 28.8, 27.5 |
| prism, resting | 64 | 6.64, 7.95, 7.24 | 3.03, 4.10, 3.33 | 19.4, 24.1, 21.2 |
| prism, resting | 256 | 7.29, 8.89, 7.78 | 3.58, 4.99, 3.82 | 21.7, 27.8, 23.2 |

On curved hulls every variant takes the same iterations. On prisms the fp64 run on the fp32 values (W) takes the most: rounding the vertices to fp32 makes the flat caps bumpy at about 1e-8, and fp64 GJK and EPA spend iterations on those bumps (up to 40% more EPA iterations on resting stacks than O). The fp32 scan rounds the bumps back into ties, so E lands between O and W, close to O. contact()'s MPR iterations are the same for every variant (1.3 to 2.2 a query), and so are the iterations at every level and with MSVC, within a few percent.

Where the hulls climb (scalar and v1 from 32 and 64 vertices), W and F take fewer EPA iterations than O on resting stacks of 256 points (2.83 against 3.50 at scalar), but only because the climb's short supports stop EPA early (see the climb finding).

---

### Accuracy

Errors against W where every hull scans (avx, v3 and v4, up to 256 points; both compilers), the largest over all sizes; the counts are summed over those six runs. Distances and points are in the hulls' units (they are about 1 across), the normal error is the length of the normals' difference. Lower is better. O is the cost of storing the hull in fp32.

| query | pairs | max distance O, S, E | p99 distance S, E | max normal O, S, E | unconverged F, S, E |
|---|---|---|---|---|---|
| gjk_epa_contact | random | 7e-8, 2e-3, 4e-8 | 3e-8, 3e-8 | 8e-6, 8e-2, 2e-6 | 0, 335, 0 |
| gjk_epa_contact | resting | 5e-8, 3e-7, 1e-7 | 8e-8, 6e-8 | 1e-5, 2e-5, 2e-5 | 0, 2288, 0 |
| contact | random | 8e-8, 2e-3, 4e-8 | 3e-8, 3e-8 | 5e-6, 3e-2, 1e-6 | 0, 336, 0 |
| contact | resting | 5e-8, 4e-6, 1e-7 | 1e-7, 7e-8 | 5e-6, 3e-5, 2e-5 | 0, 2471, 0 |
| manifold | random | 8e-8, 2e-3, 4e-8 | 3e-8, 3e-8 | 5e-6, 3e-2, 1e-6 | 0, 336, 0 |
| manifold | resting | 5e-8, 4e-6, 1e-7 | 8e-8, 6e-8 | 5e-6, 3e-5, 2e-5 | 0, 2471, 0 |

No variant changed a status (separated, shallow, deep). Over the same runs a manifold's point count changed in 291 queries with E, against 3,204 between O and W. On face contacts the contact points can move almost anywhere on the face (up to 0.8 for O as well), so the table leaves them out.

S alone is not usable: EPA stops early in up to 22 of 2,048 random prism queries and up to 161 of 2,048 resting ones, with distance errors up to 2e-3 and normals off by up to 0.08. Every one of those stops is EPA's check that a face passed the upper bound. With E there are none, and its errors are those of storing the hull in fp32, except the normals of resting stacks: up to 2e-5, about twice O's.

## Findings

### The allowance belongs in the upper-bound check only

The first run also put the allowance in EPA's convergence test. The tolerance then grew from 1e-9 of the depth to about 8e-7. EPA stopped sooner and saved more support calls (resting contact() at v3 took 0.47–0.64 of F's time from 32 vertices on), but normals moved by up to 1e-4 and contact points by up to 0.1. A short support only makes EPA's gap smaller, so the convergence test never needs the allowance. Only the upper bound, the smallest support value seen, is lowered by a short support.

---

### MSVC compiles ?: on doubles as branches

The first fp32 scan checked its range with the largest |d| component taken by ?:. MSVC made branches of those, which mispredict as directions change: on directions recorded from random queries (a replay since removed from main.cpp), its scan took 28 ns at 16 vertices against 14 for the widened one. On resting stacks, whose directions repeat, the gap was 2 ns. Flush-to-zero made no difference. With the check written as std::fabs and a sum, the same directions took 17 ns, as the widened scan does.

The library's filtered scan (furthest_along_filtered) has the same check, but hardly pays for it. Measured on 2026-12-30 with random directions and 112 to 4,096 points, the sum instead made MSVC's code up to 13% faster at v2, between 9% slower and 8% faster at v4, and mostly changed nothing with clang (one size of seven, 112 points at v2, got 11% faster). What changing directions do cost there, some 10 to 40 ns a call with both compilers, is mostly the second pass guessing wrong which blocks and registers hold the candidates. Listing those without branches made the scan up to 25% faster when directions change, and up to 54% slower when they repeat. It was left as it is: solid float hulls climb from fewer points than the filter starts at, so contact queries hardly ever reach it.

---

### The climb on float hulls falls short too

At scalar, where hulls of 32 vertices or more climb, W and F stop EPA early on prisms just as S does (3–37 per 2,048 queries). The fp32 scan does not run there. Counting on the queries' own support calls, the climb on the widened float values stopped short in 170–5,900 support calls per 2,048 queries, by up to 6.7e-6 along a unit d. On the original double hulls it stopped short by at most 2e-14, which is below EPA's tolerance.

Rounding the vertices to fp32 leaves the nearly flat caps slightly non-convex, so the climb can stop on a local maximum. Random directions don't show it (the `climb` check found no shortfall): EPA asks along face normals, where the cap's vertices nearly tie. This affected the library's float hulls at every level, from their climb limit up. The shortfall was about 50 times the fp32 scan's. The rerun below shows it gone.

---

### Rerun on today's float hulls

Rerun on 2026-12-20, both compilers, every level, after the float builds: the float hulls are now built from fp32 points with their faces split and lowered, the climb reads the corners across its faces, and EPA allows half of fp32's spacing at a float hull's largest coordinate in its bound checks for every float hull (explorations/float_builds). The per-shape allowance of variant E left the library with that, so E now runs as S, an fp32 scan with the library's allowance.

The library's float hull F no longer stops EPA early or leaves a query unconverged at any level, the climbing ones included: the climb's shortfall is gone. Its errors against W are those of storage, as before (largest distance 3e-7, normal 3e-5 on resting stacks).

The fp32 scan S, with the library's smaller allowance (half of fp32's spacing rather than the scan's own bound of 8 u √3 times the hull's largest coordinate), stopped EPA early in one query of 2,048 on resting prisms of 64 and 128 points at v3 and v4, in contact() and manifold, with errors within storage (distance 2e-7, normal 5e-6). Elsewhere it matches the earlier E: distances within 2e-7, normals within 2e-5 on resting stacks and 7e-6 on random pairs, no status changed.

S / F for contact(), ns per query as before (below 1 = S faster; first number clang, second MSVC):

| level | sphere 16 | sphere 64 | sphere 256 | prism 64 | prism 256 | resting 64 | resting 256 |
|---|---|---|---|---|---|---|---|
| scalar | 0.97, 0.96 | 1.00, 1.00 | 0.98, 1.02 | 0.99, 1.00 | 1.02, 0.99 | 0.99, 0.98 | 0.98, 0.97 |
| v1 | 0.97, 0.92 | 0.97, 1.05 | 0.99, 0.97 | 1.00, 0.99 | 1.02, 0.98 | 0.99, 0.98 | 0.97, 0.97 |
| v2 | 0.93, 0.93 | 0.96, 0.93 | 0.99, 1.00 | 0.98, 0.99 | 0.99, 0.96 | 0.99, 0.98 | 0.99, 1.02 |
| avx | 1.01, 1.02 | 0.92, 0.93 | 0.78, 0.90 | 0.87, 0.92 | 0.85, 1.06 | 0.83, 0.81 | 0.76, 1.01 |
| v3 | 0.99, 1.02 | 0.92, 0.93 | 0.77, 0.89 | 0.91, 0.90 | 0.84, 1.08 | 0.82, 0.83 | 0.78, 1.08 |
| v4 | 1.03, 1.02 | 0.97, 0.94 | 0.81, 0.89 | 0.93, 0.92 | 0.88, 1.07 | 0.84, 0.86 | 0.82, 1.06 |

The picture is the earlier one: from avx up the fp32 scan saves 5 to 25% from 64 vertices on with clang, and with MSVC on spheres and up to 128-point prisms, while 256-point prisms (148 vertices) under MSVC lose 6 to 8%.

## Conclusion

Not decided. The fp32 scan with EPA's allowance in its upper-bound check is as accurate as the fp32 storage itself, and 5–30% faster at avx and up from 64 vertices on, with both compilers. Taking it means adding the per-shape allowance to EPA in the library.

The float hulls' climb needed a fix either way. It got one in the float builds: the climb reads the corners across its faces, and the rerun shows no early stops on float hulls at any level. Whether to take the fp32 scan is left to mixed precision; with the library's allowance it would need its own bound in EPA's checks to lose its rare early stop.
