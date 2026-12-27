# Float hulls from rounded vertices

Every hull stores its vertices moved onto its centroid, in fp64, so a float hull's vertices are those values rounded to fp32. Today's converters (make_hull_dataf, make_polygon_hullf) round them and keep the double hull's faces and adjacency. On nearly flat faces the rounded vertices no longer lie in one plane, and the climb can stop on a vertex that is not the furthest (explorations/fp32_support).

This compares three ways to get a float hull from the same double hull:

- **C**, the converter: the vertices rounded, the double hull's topology kept.
- **R**, the rebuild: the vertices rounded, then built again at tolerance 0, so the hull is the exact hull of the values it stores. The double hull's centroid is kept.
- **M**, the rebuild with the polygon layout's angle merge (1e-5 rad, corners within 1e-6 of half the diagonal). Only the polygon layout has it, since it never climbs.

**D** is the double hull everything is compared against.

A last run keeps the converter's hulls and lets EPA allow for each hull's own bound on its climb's shortfall instead, which is the fp64 design at fp32's tolerance.

## Files

```
main.cpp    the builds, the checks and the tables

src/geometric/helpers/epa_helpers.inl    helpers::temp_shortfall_of, a temporary hook for each shape's allowance
```

The checked climb and the exception faces, measured below, were removed from main.cpp and the library once the climb read the corners across its faces (explorations/hull_split); their code is in git before that change. Since then every climb in this program, the plain one included, reads those corners, so a rerun no longer reproduces the tables' plain-climb shortfalls.

## Running

```
python build.py explore float-builds                    every level, clang
python build.py explore float-builds -Dcompiler=msvc    every level, MSVC
python build.py explore float-builds quick              128 queries instead of 2,048
python build.py explore float-builds epa                EPA's scale on today's float hulls (add quick for 128)
```

The main run measures the hulls as built before the face split (its hook STYX_HOOK_SPLIT_FACES answers false). The epa run uses the hulls as the library builds them today. EPA's allowance hooks (temp_shortfall_of, temp_epa_allow, temp_epa_conv_allow) have left the library, so the main run's last table now shows only the climb bound against the measured shortfall, and the epa run compares the double hull with the library's float hull; the tables below with EPA's allowance or other scales are the record of the runs made while the hooks existed.

Each kind and size has 32 hulls: spheres and ellipsoids of 16 to 512 points, prisms on 4- to 128-gons (8 to 256 points; the lean build keeps at most about 148 vertices), and boxes with 200 or 1,000 points on their sides, off them by up to 1e-4. There are 2,048 queries between random pairs, and the prisms are also stacked cap on cap, aligned to within 1e-3. The rebuild here is assembled by hand from make_hull_data and make_polygon_hull on the rounded vertices, since the library has no such builder yet.

## Results

Zen 5, clang and MSVC, every level, 2026-12-20.

### Structure

Clang at avx. Vertices and faces are means per hull. "Bent" is the largest spread of a face's corners along its normal, over the hulls, relative to the hull's largest coordinate; 0 means flat faces, lower is better. No hull had a vertex above the plane through a face's highest corner. In every build, at every level and with both compilers, every rebuilt vertex was an fp32 value.

| kind | points | vertices | faces D, R | polygons D, R, M | bent C | bent R |
|---|---:|---:|---|---|---:|---:|
| sphere | 512 | 491 | 978, 978 | 978, 978, 978 | 6e-16 | 6e-16 |
| ellipsoid | 512 | 477 | 949, 949 | 949, 949, 949 | 2e-16 | 2e-16 |
| prism | 8 | 8 | 6, 12 | 6, 12, 6 | 1e-8 | 1e-16 |
| prism | 64 | 64 | 34, 124 | 34, 124, 34 | 5e-8 | 2e-16 |
| prism | 128 | 128 | 66, 252 | 66, 252, 66 | 5e-8 | 4e-16 |
| prism | 256 | 148 | 122, 292 | 122, 292, 126 | 6e-8 | 1e-15 |
| noisy box | 200 | 8 | 6, 12 | 6, 12, 6 | 2e-8 | 2e-16 |

On curved hulls the rebuild gives the double hull's faces. On every flat face rounding bends the face by up to 6e-8. The converter keeps the face whole, but bent. The rebuild splits it into flat triangles, about twice the faces on a prism. The angle merge joins them again, except on a few faces of the 256-point prisms.

---

### The climb against the scan

Directions along each of the double hull's face normals, each also turned by 1e-9 to 1e-3, plus 256 random ones, over the 32 hulls (9,000 to 100,000 directions per row). "Short" counts directions where the climb's vertex is below the scan's; "worst" is the largest shortfall along a unit direction, on hulls about 1 across. Lower is better. All levels and both compilers give the same picture.

| kind | short D | short C | short R | worst D | worst C | worst R |
|---|---:|---:|---:|---:|---:|---:|
| sphere, ellipsoid | 0 | 0 | 0 | 0 | 0 | 0 |
| prism 16 to 256 points | 0 to 320 | 96 to 415 | 0 | 8e-16 | 2e-6 | 0 |
| noisy box | 0 to 96 | 6 to 23 | 0 | 2e-16 | 3e-8 | 0 |

The rebuild's climb never falls short, by any amount. The converter's climb falls short on every flat-faced kind, by up to 2e-6.

---

### gjk_epa_contact

The library's float hulls as they are, so they climb only from hull_climb_verticesf vertices (32 scalar, 64 at v1 and v2, 256 at avx and up), against the double hull. "Early" counts EPA runs, out of 2,048, that stopped other than converged; all of them stopped on passing their upper bound. "Distance" is the largest |distance difference|, and "normal" the largest length of the normals' difference. Lower is better. The rows are prisms at the levels where they climb (scalar, v1, v2). From avx up they scan, and C and R give the same answers.

| kind | points | early C, clang | early C, MSVC | early R | distance C | distance R | normal C | normal R |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| prism | 64 | 6 | 6 | 0 | 1e-4 to 2e-3 | 6e-8 | 5e-3 to 3e-2 | 3e-6 |
| prism | 128 | 6 | 8 | 0 | 8e-4 to 2e-3 | 5e-8 | 3e-2 to 1 | 6e-6 |
| prism | 256 | 7 | 5 | 0 | 3e-4 to 5e-4 | 6e-8 | 3e-3 to 2e-2 | 4e-6 |
| prism, resting | 64 | 12 | 12 | 0 | 5e-7 | 3e-8 | 2e-6 | 2e-6 |
| prism, resting | 128 | 15 | 15 | 0 | 3e-6 | 4e-8 | 2e-5 | 6e-6 |
| prism, resting | 256 | 26 | 35 | 0 | 6e-6 | 5e-8 | 2e-5 | 1e-5 |

On spheres, ellipsoids and boxes no build stopped early, and both float builds stayed within 7e-8 in distance and 3e-6 in normal at every level. The rebuild has no early stops anywhere, and its answers stay within what fp32 storage costs on every kind. The converter's early stops move answers by up to 2e-3 in distance, and one normal turned completely (MSVC, 128-point prisms).

---

### manifold

Each row counts queries, out of 2,048, whose status or point count differs from the double hull's (clang at avx; other levels and MSVC are within a few percent). In the hull_data layout, C and R are compared with D; in the polygon layout, C, R and M are compared with the double polygon hull. Lower is better. With equal counts, normals stayed within 5e-6 in every build. The points can still differ by up to the hull's size: when the double hull picks among near-tied corners of a large face, a rounding changes the pick, so the points column isn't shown.

| kind | points | hull_data C | hull_data R | polygons C | polygons R | polygons M |
|---|---:|---:|---:|---:|---:|---:|
| sphere | 64 | 67 | 1 | 67 | 1 | 1 |
| ellipsoid | 256 | 9 | 0 | 9 | 0 | 0 |
| prism | 8 | 1 | 419 | 1 | 419 | 0 |
| prism | 16 | 2 | 536 | 2 | 536 | 0 |
| prism | 64 | 57 | 694 | 57 | 694 | 16 |
| prism | 128 | 48 | 683 | 48 | 683 | 24 |
| prism | 256 | 51 | 632 | 51 | 632 | 403 |
| prism, resting | 16 to 256 | 0 | 963 | 0 | 963 | 0 to 612 |
| noisy box | 200 | 14 | 578 | 14 | 578 | 117 |

On curved hulls the rebuild matches the double hull's manifold in nearly every query, closer than the converter does. On flat faces it changes the manifold in 20 to 47% of queries: the reference face is a triangle of a split cap, not the whole cap. Among resting stacks 963 of 2,048 changed, at every size. The angle merge brings boxes and small prisms back, but not the 256-point prisms, where some faces stayed split.

---

### Build time

The last step is rounding, rebuilding and storing, in the hull_data layout. Its time is shown as a ratio to the double build on the same points (µs per hull, best of 5); below 1 means the last step is cheaper than the double build. The float build would cost the double build plus this step. Ranges cover every level and both compilers.

| kind | last step / double build |
|---|---:|
| sphere, ellipsoid, 16 points | 1.3 to 1.7 |
| sphere, ellipsoid, 64 to 512 points | 0.86 to 1.2 |
| prism, 8 to 128 points | 1.6 to 2.6 |
| prism, 256 points | 0.8 to 0.95 |
| noisy box, 200 and 1,000 points | 0.03 to 0.35 |

The rebuild runs on the hull's vertices only. Its cost is that of building the vertices again from nothing, so a float build costs about two to three and a half double builds, except where the input had many more points than the hull keeps.

### The converter's hulls with EPA's allowance

The fp64 hull is convex only to its own tolerance too: its faces are flat to about 1e-14, and its climb falls short by up to 8e-16 (the climb table's D). The converter's float hull is the same hull at fp32's scale. So this run keeps the converter's hulls, gives each one a bound on how far its climb can fall short, and lets EPA allow for that bound in its upper-bound check, as explorations/fp32_support did for the fp32 scan. The bound is passed in through a temporary hook in the library (helpers::temp_shortfall_of in epa_helpers.inl), and applies only to hulls that climb.

The bound comes from where the climb stops. On a face whose corners spread by `bent` along its normal, tilt the direction by t from the normal. At the corner lowest along the tilt, the two edges along the face rise by only about t × min( e1, e2 ) × sin( turn / 2 ), where `turn` is the angle the outline turns at that corner. Once that rise drops below `bent`, the climb can stop there, while the corner across the face stands higher by up to the face's diameter × t:

```
shortfall <= bent ( 1 + diameter / ( min( e1, e2 ) sin( turn / 2 ) ) )     largest over faces and corners
```

On a triangle or a quad this is about bent × diameter / edge. On a many-sided face the turn is small, so it grows about as bent × ( diameter / edge )^2. A first bound of bent × ( 1 + diameter / edge ) missed this and was exceeded 4.5 times on 64-gon caps. On fp64 hulls the same factor applies to a bend of 1e-16, so it never shows.

"Bound" is the largest bound over the hulls (hulls about 1 across). "Measured / bound" is the largest ratio of a hull's measured climb shortfall, over the climb table's directions, to its bound; it must stay at most 1. Then come gjk_epa_contact's early EPA stops, out of 2,048, and the largest distance and normal errors against the double hull, at the levels where prisms climb (scalar, v1, v2). Lower is better. The ranges cover clang and MSVC.

| kind | points | bound | measured / bound | early | distance | normal |
|---|---:|---:|---:|---:|---:|---:|
| prism | 8 | 3e-8 | 0 to 0.41 | 0 | 5e-8 | 7e-7 |
| prism | 16 | 3e-7 | 0.08 to 0.12 | 0 | 4e-8 | 1e-6 |
| prism | 64 | 5e-6 | 0.03 to 0.06 | 0 | 6e-8 | 3e-6 |
| prism | 128 | 2e-5 | 0.02 to 0.23 | 0 | 5e-8 | 6e-6 |
| prism | 256 | 8e-5 to 1e-4 | 0.01 to 0.03 | 0 | 6e-8 | 4e-6 |
| prism, resting | 64 | 5e-6 | 0.03 to 0.06 | 0 | 4e-7 to 5e-7 | 2e-6 |
| prism, resting | 128 | 2e-5 | 0.02 to 0.23 | 0 | 2e-6 to 3e-6 | 7e-6 to 2e-5 |
| prism, resting | 256 | 8e-5 to 1e-4 | 0.01 to 0.03 | 0 | 5e-6 to 6e-6 | 6e-6 to 2e-5 |
| noisy box | 200, 1,000 | 7e-8 to 2e-7 | 0.22 to 0.46 | 0 | 9e-8 | 2e-6 |

On spheres and ellipsoids the bound is about 1e-14 and nothing changes. The bound held everywhere, at every level and with both compilers. With it, EPA never stopped early. The manifold keeps the converter's whole faces, so its point counts differ from the double hull's about as rarely as the converter's did without the allowance (up to 73 of 2,048 on prisms), not in up to half the queries as with the rebuild.

The price is accuracy where the climb's shortfall is real. Resting stacks of 128- and 256-point prisms moved by up to 6e-6 in distance and 2e-5 in normal, against 5e-8 for the rebuild. EPA converges to a face whose support was short, so its answer is off by about that shortfall. From avx up these prisms scan rather than climb, and the answers stay within 6e-8. The allowance also weakens EPA's check for a broken polytope on those hulls, to 1e-4 at the 256-point prisms.

### The climb that checks its faces

The climb's error has one cause: on a face bent by rounding it stops at a corner while a corner across the same face is higher. So a climb can check the corners of the faces round the vertex where it stops, and climb on from a higher one (hull_climb_checked, switched on by a temporary temp_climb_faces; both since removed). On a hull of triangles every such corner is already a neighbour, so the check is skipped when the hull has 2 V - 4 faces, and per neighbour when its face is a triangle. This run adds prisms built at tolerance 0 (128, 256 and 512 vertices), so flat caps climb at avx and up too.

With the check, the climb never fell short on any hull, double or float, at any level with either compiler. EPA never stopped early without any allowance, and every answer stayed within 9e-8 in distance of the double hull's, as storage alone costs.

The cost is the face walk. In the table below, each time is the query time over the plain climb's on the same float hulls (gjk_epa_contact, best of 5); above 1 means slower than the plain climb. Rows cover only hulls that climb. Each range covers both compilers.

| hulls | levels | checked climb | scan |
|---|---|---:|---:|
| sphere, ellipsoid | all | 0.86 to 1.04 | |
| prism, lean (64 to 148 vertices) | scalar, v1, v2 | 1.9 to 3.0 | 0.95 to 1.35 |
| prism, lean, resting | scalar, v1, v2 | 2.4 to 3.9 | 0.95 to 2.3 |
| prism, tolerance 0 (256, 512) | avx, v3, v4 | 3.4 to 4.6 | 0.70 to 0.83 |
| prism, tolerance 0, resting | avx, v3, v4 | 4.2 to 6.3 | 0.67 to 1.9 |
| prism, tolerance 0 | scalar, v1, v2 | 2.5 to 4.5 | 0.85 to 1.6 |
| prism, tolerance 0, resting | scalar, v1, v2 | 3.2 to 6.3 | 1.3 to 3.1 |

On curved hulls the check is free. On prisms it walks the whole cap at every stop, which costs more than scanning every vertex: the checked climb lost to the scan in every row.

The scan is exact too. It wins at avx and up on random pairs of large prisms, by 17 to 30%. It loses where the climb starts next to its answer: on resting stacks, scanning took up to 1.9 times the plain climb at avx and up and up to 3.1 times at the older levels.

### The climb with exception faces

The climb can only stop short on a bent face, at one of its corners, and only when the direction lies in a narrow cone round the face's normal: within 2 bent / rise, rise being the smallest rise along an edge as in the climb bound, about 1e-5 radians on a 64-gon cap. Inside that cone the support is one of the face's corners. So each hull gets an exception list, built from the converter's hull: bent faces with their normal, cone and corner ids, plus each vertex's list of such faces. When the climb stops at a vertex, each of its exception faces whose cone holds d is searched. Faces of 9 or more corners are scanned through fp32 copies with batch::furthest_along; smaller faces are searched one corner at a time through the hull's own arrays. The exploration handed this to the float support through a temporary hook, temp_climb_fallback (since removed).

The cone test needs the face's normal to about 1e-10, so the stored fp32 normal is normalised again in fp64. With the fp32 normal as stored, its length error of about 1e-7 hid the cone, and the climb fell short again.

The table compares five ways, at every level with both compilers. Size is the exception data's bytes over the float hull's own; build is its time over the double build's. Short is the climb's worst shortfall against the scan. Distance and normal are the largest differences from the double hull's gjk_epa_contact. Query time is ns per gjk_epa_contact over the plain climb's on the same hulls, best of 5, above 1 = slower, over the prisms that climb. Supports is EPA's support calls per query over the double hull's.

| way | size | build | short | early | distance | normal | random pairs | resting stacks | supports, resting |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 4+: every bent face of 4 or more corners | up to 1.87 | up to 0.40 | 0 | 0 | 9e-8 | 2e-5 | 1.10 to 1.18 | 1.46 to 2.29 | up to 1.27 |
| 5+: of 5 or more | up to 0.63 | up to 0.17 | 6e-8 | 0 | 9e-8 | 2e-5 | 1.07 to 1.14 | 1.42 to 2.24 | up to 1.27 |
| 5+, cost only | up to 0.63 | up to 0.17 | 6e-8 | 0 | 9e-8 | 2e-5 | 1.03 to 1.08 | 1.10 to 1.37 | as plain |
| 5+, EPA converging at 1 half of fp32's spacing | up to 0.63 | up to 0.17 | 6e-8 | 0 | 2e-7 | 7e-5 | 1.03 to 1.09 | 1.16 to 1.87 | up to 1.09 |
| 5+, EPA converging at 8 halves | up to 0.63 | up to 0.17 | 6e-8 | 0 | 2e-6 | 2e-4 | 1.04 to 1.09 | 1.06 to 1.73 | up to 1.03 |

Curved hulls cost nothing in every way: no face has 4 corners, so the list is empty (0.99 to 1.05).

A prism's side quads need no list. The climb at a corner of a near parallelogram sees two of its corners, and the fourth is their sum less the first, so it can be higher only by the bend. Leaving the quads out ("5+") cut the size from up to 2.4 to 0.63 times the hull and the build to 0.17 double builds. The shortfall it leaves is at most 6e-8, fp32 storage's own scale, and EPA never stopped early on it.

"Cost only" does all the fallback's work but returns the climb's vertex, so EPA follows the plain climb's path. The fallback's own cost is then 3 to 8% on random pairs and 10 to 37% on resting stacks, where nearly every direction lies in a cap's cone and each support scans a cap. The rest of the resting stacks' cost is EPA itself. With exact supports on bent faces it needs up to 27% more support calls than on the double hull, chasing improvements of fp32's size. The plain climb's short supports end it earlier than even the double hull, which is where its speed there comes from.

Converging EPA at fp32's scale for float hulls (EPA's temporary temp_epa_conv_allow, with the allowance in its upper-bound check too) brings the support count back to the double hull's. Resting stacks drop to 1.06 to 1.87 times the plain climb, but faces resting on faces then lose accuracy in their normal: up to 7e-5 at 1 half and 2e-4 at 8. That is a separate choice for every float hull, not part of the fallback.

Tried and dropped for the resting stacks' scans. Sorting a cap's corners by height and scanning only those high enough never pruned anything: EPA's directions there tilt about 1e-6 off the normal, so the in-plane term outweighs the bend. Walking the rim from the climb's vertex while the corners stay high enough across the normal scanned about half the cap and was no faster than the SIMD scan.

### EPA's scale on today's float hulls

Rerun on 2026-12-20 with the hulls as the library builds them today (split faces, the climb reading the corners across them, so every support is exact). F is the library's float hull (convert_hull_dataf): F64 with EPA converging at fp64's scale as the library does, F1 and F8 converging at 1 or 8 halves of fp32's spacing at the hull's largest coordinate (the temporary hooks, in the upper-bound check too). D is the double hull. 2,048 gjk_epa_contact queries per row between 32 hulls; Zen 5, every level, clang and MSVC. Ranges are over the levels and both compilers.

| kind | points | EPA iterations D | F64 | F1 | F8 |
|---|---:|---:|---:|---:|---:|
| sphere | 512 | 14.6–15.2 | same | same | same |
| prism | 256 | 6.1–6.6 | 6.5–7.0 | 6.1–6.7 | 6.1–6.6 |
| prism, resting | 256 | 3.5–3.9 | 4.5–4.9 | 3.2–3.6 | 2.2–2.6 |
| exact prism | 256 | 6.7–7.3 | 7.3–7.8 | 6.8–7.4 | 6.7–7.3 |
| exact prism, resting | 256 | 4.1–4.5 | 5.1–5.6 | 3.7–4.2 | 2.7–3.1 |
| exact prism, resting | 512 | 4.6–4.9 | 5.3–5.9 | 3.9–4.4 | 2.9–3.3 |

Mean EPA iterations per query, lower is better.

| kind | points | time F64 / D | F1 / D | F8 / D | distance F64, F1, F8 | normal F64, F1, F8 |
|---|---:|---|---|---|---|---|
| sphere | 512 | 0.93–1.13 | 0.92–1.04 | 0.93–1.03 | 6e-8, 6e-8, 6e-8 | 3e-6, 3e-6, 3e-6 |
| prism | 256 | 1.02–1.21 | 0.97–1.17 | 0.98–1.12 | 2e-7, 2e-7, 7e-7 | 1e-5, 1e-5, 1e-5 |
| prism, resting | 256 | 1.06–1.68 | 1.06–1.40 | 0.80–1.29 | 2e-7, 3e-7, 1e-6 | 3e-5, 4e-5, 1e-4 |
| exact prism | 256 | 0.98–1.36 | 0.95–1.32 | 0.92–1.29 | 3e-7, 3e-7, 4e-7 | 2e-5, 2e-5, 2e-5 |
| exact prism, resting | 256 | 1.22–1.70 | 1.03–1.49 | 0.91–1.36 | 2e-7, 3e-7, 1e-6 | 6e-5, 8e-5, 1e-4 |
| exact prism, resting | 512 | 1.13–1.22 | 1.00–1.19 | 0.89–1.05 | 3e-7, 3e-7, 1e-6 | 5e-5, 5e-5, 7e-5 |

Time: ns per query as a ratio to the double hull's, best of 5, lower is better (below 1 = faster than the double hull). Distance and normal: the largest |distance difference| and the largest length of the normals' difference against the double hull, over both compilers and every level, lower is better. No EPA run stopped early in any variant.

With exact supports, EPA at fp64's scale works 15 to 30% longer on resting stacks of float hulls than on the double hull, iterating on the fp32 rounding of the faces. Converging at 1 half of fp32's spacing brings the iterations below the double hull's and the time to 1.0 to 1.5 times its, and costs almost nothing in accuracy: the float hull at fp64's scale is already 2e-5 to 6e-5 off in normal on resting stacks, from its storage, and F1 is within 1.0 to 1.5 times of that, with distances 3e-7 against 2e-7. At 8 halves the time falls further, below the double hull's on some rows, but distances grow to 1e-6 and normals to 1e-4.

The library converged at 1 half for a commit (4e8a7e6), until explorations/float_shapes showed what these hull pairs could not. Against curved shapes (ellipsoids, capsules, cones, cylinders) and fine hulls EPA never lands on an exact face, and a looser depth lets the normal turn: contact() on float shapes turned normals of deep contacts by up to 0.039°, against 0.0042° for a 1e-7 turn in double and for the same shapes before. So the convergence scale was halved step by step, with the bound checks kept at 1 half.

| convergence scale | normal angle max | resting EPA iterations F | time F / D, range | time F / D, median |
|---|---:|---|---:|---:|
| 1 | 0.039° | 3.37 / 3.77 / 4.15 | 1.0–1.5 | |
| ½ | 0.019° | 3.63 / 4.15 / 4.33 | 1.04–1.50 | 1.13 |
| ¼ | 0.016° | 3.90 / 4.41 / 4.58 | 1.06–1.54 | 1.17 |
| ⅛ | 0.0081° | 4.10 / 4.60 / 4.80 | 1.10–1.56 | 1.20 |
| 1/16 | 0.0088° | 4.33 / 4.83 / 5.11 | 1.11–1.62 | 1.23 |
| 1/24 | 0.0046° | 4.37 / 5.00 / 5.18 | 1.13–1.63 | 1.23 |
| 1/32 | 0.0047° | 4.38 / 5.01 / 5.23 | 1.13–1.63 | 1.23 |
| 1/64 | 0.0042° | 4.44 / 5.05 / 5.28 | 1.14–1.63 | 1.25 |
| 0 (bound checks only) | 0.0042° | 4.48 / 5.09 / 5.36 | 1.13–1.69 | 1.24 |

Angle: the largest angle between float and double normals in float_shapes' contact queries at offset 0, in degrees, lower is better; it is the largest of one set of pairs, so it is noisy (⅛ below 1/16). Iterations: mean EPA iterations per query on the resting prisms of 148, 256 and 512 vertices (the double hull takes 3.50 / 4.14 / 4.59), lower is cheaper. Time: EPA time on the float hull over the double hull's, over those rows at every level with clang, above 1 = slower. The last three rows ran together.

The speed comes from the first few halvings, and the normals return to the control's only from about 1/32 down, where the median time no longer moves. The library keeps the allowance in its bound checks only and converges at fp64's tolerance (owner 2026-12-20, helpers::epa_storage_scale). The epa mode compares the double hull with the library's float hull as it is; rerun so, it gives the F64 column again, both compilers, every level (the same iterations and errors, no early stops, resting time 1.11 to 1.73 of the double hull's).

## Conclusion

Five ways were measured to give a float hull exact supports or to allow for inexact ones:

| way | climb error | EPA | manifold | cost |
|---|---|---|---|---|
| rebuild at tolerance 0 | none | exact | flat faces split: up to half the queries change | build 2 to 3.5 double builds |
| converter + EPA allowance | up to bent ( diameter / edge )^2, 9e-5 bound on many-sided caps | no early stops, errors up to 6e-6 | whole faces | none per query |
| converter + checked climb | none | exact | whole faces | free on curved hulls, 1.9 to 6.3 times the query on prisms |
| converter, faced hulls scan | none | exact | whole faces | prisms: 0.7 to 3.1 times the plain climb's query |
| converter + exception faces (5+) | at most 6e-8, storage's scale | no early stops, errors at storage's scale | whole faces | build 0.17 double builds, 0.63 of the hull's bytes; free on curved hulls, 1.07 to 1.14 on random prism pairs, 1.42 to 2.24 on resting stacks (mostly EPA working longer) |

The checked climb gives exact answers and whole faces, and costs nothing on hulls of triangles. On hulls with large faces it is slower than scanning, which is also exact. So "check the faces when they are small, scan when they are large" gives exact supports for every hull. The choice can be made per hull at build time, from its largest face's corner count. The one case it slows down is resting stacks of large flat-faced hulls, where the plain climb's warm start is worth up to 3 times the scan.

The exception faces are the cheapest exact way: storage-scale answers for 7 to 14% on random prism pairs and nothing on curved hulls. On resting stacks of large flat hulls the queries take 1.4 to 2.2 times the plain climb, but only a tenth to a third of that is the fallback; the rest is EPA doing the work the plain climb's short supports cut off.

The allowance keeps that speed and pays in accuracy instead, at errors that grow with how finely a flat face is divided.

Later (explorations/hull_split): big faces are split into pieces of at most 4 corners, and each hull stores the corner across each face from every neighbour slot, which the climb reads where it stops. That is exact at 6 to 15% per support on large prisms, and replaced both the checked climb and the exception faces.
