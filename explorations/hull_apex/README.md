# Exploration: apex hulls, one fan apex per face of 5 or more corners

A face of many corners bends by the storage's rounding: up to about 6e-8 in fp32, about 1e-16 in fp64. The climb can then stop on such a face short of the true support. This exploration tries to fix that in the hull's structure rather than with a list beside it. An apex goes on every face of 5 or more corners and is joined to each corner, so the face becomes a fan of triangles. For a direction near the face's normal the climb then reaches the apex, and the apex's neighbours are exactly the face's corners.

The double hull and the float hull get the same structure. The double hull's apexes come from make_hull_data's faces. The float hull is the converter's on that hull, with each apex placed again over its corners' rounded values. The manifold must see the face, not one triangle of it, so the experiment hook `helpers::temp_feature_face` (and `temp_feature_facef` for float hulls) in `hull_feature` returns the apex's ring for any triangle of its fan, with the ring's normal.

Everything here is temporary. The hooks are globals in the library, marked EXPERIMENT, and are off by default.

## Files

`main.cpp` builds 32 hulls of each kind and size, the kinds and queries of [`float_builds`](../float_builds/README.md): spheres, ellipsoids, prisms, the noisy box, exact prisms (tolerance 0), and the prisms stacked cap on cap. Each hull comes in four variants:

```
D    the double hull, as make_hull_data builds it
DA   D with apexes
F    D converted (make_hull_dataf)
FA   DA converted, each apex placed again on the rounded corners
```

It runs twice, with two ways of placing the apex:

```
convex   lifted along the face's normal until the fan is convex at every edge from the
         apex, then by a margin, doubled until the stored apex keeps it convex
top      lifted only to the height of the face's highest corner along its normal
```

Four tables per way: structure and build cost, convexity and the support's answers against the furthest real vertex, query time of gjk_epa_contact, and the answers of gjk_epa_contact, manifold and cap_manifold against D's.

The support check uses random directions plus each big face's normal, both exact and tilted by 1e-9 to 1e-4. The convexity check measures, for every face, how far any vertex stands above the face's plane through its highest corner.

The program runs at v3 and v1 (programs.json): the checks give the same answers at every level, and those two cover both climb limits.

## Running

```
python build.py explore hull-apex quick
```

```
python build.py explore hull-apex
```

The first is 128 queries per kind and takes about 12 minutes; the full run is 2,048.

## Results

2026-12-20, clang, quick runs at v3, v1 and the scalar level on the owner's Zen 5 machine. The structure, convexity and error tables are the same at every level; the times are noisy at 128 queries (±20% on small hulls) and are only read where the difference is larger.

### The convex fan needs a lift as large as the climb bound

This is the fault that rules out the convex apex. For the fan to be convex at the edge from the apex to a corner, the next corner must lie under the plane through the apex, the previous corner and that corner. Along a rim of many corners, three neighbouring corners are nearly in line. A corner bent by δ then needs the apex raised by about δ R / (edge × sin turn), where R is the face's size. That is the same factor as the climb bound, which the allowance (decision 0.6) already measured.

Lift is the largest apex height over its corners' mean, relative to the largest coordinate, lower is better:

| kind | points | lift, convex D | lift, convex F | lift, top D | lift, top F |
|---|---:|---:|---:|---:|---:|
| prism | 16 | 1e-15 | 2e-7 | 1e-15 | 1e-7 |
| prism | 256 (148 vertices) | 1e-13 | 1e-5 | 2e-15 | 2e-7 |
| exact prism | 256 | 2e-13 | 3e-5 | 2e-15 | 1e-7 |
| exact prism | 1024 | 3e-12 | 5e-4 | 5e-15 | 2e-7 |

So the convex apex swaps the plain climb's shortfall for an overshoot of the same size. It also covers every direction near the normal, not only the few where the climb would have stopped early. On the float hull, distances are off by up to 5e-4 on exact prisms and 1e-3 on resting ones, and 7 of 128 resting contacts change status. The double hull fares no better: its own 1e-16 bend becomes a 3e-12 lift, so the double hull's answers move by up to 4e-12 against D. That breaks the point of a double hull.

---

### The apex at the top corner is not convex and only shrinks the shortfall

Lifted only to the highest corner, the apex stays within storage's scale (2e-7). But the fan is not convex: some corners stand up to 4e-6 over a fan triangle's plane on the 1024-point prism. The climb can still stop short, though less than before.

Short is the support's largest shortfall below the furthest real vertex, relative to the largest coordinate. Distance and normal are the largest differences from D over the queries. Early is how many EPA runs of 128 stopped other than converged. Lower is better for all:

| kind | points | short F | short FA top | distance F | distance FA top | normal FA top | early F, FA top |
|---|---:|---:|---:|---:|---:|---:|---|
| prism | 256 | 5e-6 | 2e-7 | 5e-8 | 2e-7 | 1e-6 | 0, 0 |
| exact prism | 512 | 6e-6 | 5e-7 | 4e-7 | 1e-7 | 4e-6 | 0, 1 |
| exact prism | 1024 | 2e-4 | 2e-6 | 8e-6 | 2e-7 | 9e-6 | 0, 1 |
| exact prism, resting | 512 | 3e-5 | 6e-7 | 4e-5 | 5e-7 | 7e-6 | 2, 6–7 |
| exact prism, resting | 1024 | 7e-5 | 2e-6 | 4e-5 | 2e-6 | 2e-5 | 0, 4 |

That is 20 to 100 times better than the plain climb, but not the storage-scale answer the exception faces gave (9e-8). EPA also stops early more often on resting stacks (4 to 7 of 128): the apex's slight overshoot and the remaining shortfall together upset its convergence. The double hull with top apexes stays within 1e-14 of D.

---

### Memory: no saving over the exception faces

Each fan triangle is a face with its own normal and first edge, and each corner gets the apex in its neighbour list. That comes to about 32 + 8 bytes per corner on the double hull and 20 + 8 on the float hull, plus the apex itself.

Bytes are the hull with apexes over the hull without, lower is better:

| kind | points | DA / D | FA / F |
|---|---:|---:|---:|
| prism | 16 | 1.57 | 1.51 |
| prism | 128 | 1.69 | 1.70 |
| exact prism | 1024 | 1.71 | 1.73 |

On these shapes the exception faces cost 1.47 to 1.63 times the float hull, so the apex is no smaller. My estimate before the run (12 bytes plus 8 per corner) left out the triangles' normals and edges. Curved hulls and the noisy box have no face of 5 or more corners and pay nothing either way.

Building the apexes takes 0.06 to 0.25 of the double build. The float step takes 5 to 9 times the converter, but the converter is very cheap, and this step is unoptimised: it copies the arrays and walks every face.

---

### The manifold hook works

With the hook, manifold() gives the same point count as D's on every query, for every variant with apexes. Point positions and areas on resting stacks differ by a few percent, but so do the float hull's without apexes against D (by half). A cap resting on a cap has many equally good points, and the reduction to four picks among them on rounding-level differences.

cap_manifold is not covered by the hook. It walks vertices, not faces, so it sees the apex as one more point of the cap. Its point count differed from D's on up to 1 query of 128 for the double hull with apexes, and up to 7 for the float hull with top apexes, against up to 2 for the float hull without. Every reader of the hull would need to know about apexes, not only `hull_feature`.

---

### A side benefit: the double climb is faster on large caps

On resting exact prisms large enough for the double hull to climb (512 and 1024 points at v3, every size at the scalar level), the double hull with apexes answers in 0.55 to 0.65 of the time at v3 and 0.66 to 0.8 at the scalar level with top apexes (0.69 to 0.9 with convex ones). The climb no longer walks along the rim. It goes up to the apex and down to the best corner, at the cost of a few more support calls. Elsewhere the difference is within the noise.

On resting stacks the plain double hull is slower than the float hull. The float hull stops EPA early on its short supports (17 calls against 25), so its speed comes from wrong answers, as in `float_builds`.

---

### Smaller checks that passed

No apex lies outside the converter's bound, so the fp32 scan's margin still holds. No hull crossed the climb limit because of its two extra vertices, though a hull just under the limit could. Hulls too small to climb scan their vertices, apexes included: on them the apex answers 1.4% (DA) and 7% (FA) of the test directions, all within the lift.

## Conclusion

The apex can't be both convex and close. Lifted until convex, it overshoots by the climb bound, the same size as the allowance's error. That breaks the double hull too, at 4e-12. Lifted only to the top corner, it isn't convex and leaves shortfalls of up to 2e-6. Either way it costs as much memory as the exception faces. The exception faces stay the only exact fix measured.

What is worth keeping is the speed-up of the double climb on large caps (0.55 to 0.8 of the time on resting exact prisms) with the apex on the face. In the double hull the top apex costs almost nothing in accuracy (1e-14), and the hook in `hull_feature` keeps manifold() unchanged. But it costs 1.6 to 1.7 times the memory, and cap_manifold would need the same special case. If the speed matters, a cheaper shortcut that leaves the hull's faces alone is worth trying first.
