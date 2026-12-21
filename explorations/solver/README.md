# Solver: Box3D's soft step

The first rigid-body solver on top of styx's contacts: bodies, contact pairs found from the
library's manifolds, a ball joint, and Box3D's soft step (substeps with soft contacts, relaxation
and restitution). It is the baseline the later solver ideas are compared with, on the same scenes
and measures. It is also where the face and cap manifolds are compared under a solver.

Speed is not the aim here; the code tests the ideas, and its timings only say how the pieces
compare.

```
python zig.py explore solver
python zig.py explore solver quick
python zig.py explore solver stack pyramid
python zig.py explore solver hulls rows jolt
python zig.py explore solver trace cap 240 2
python msvc.py explore solver
```

With no scene named it runs them all, each with both manifolds (face and cap) and both contact
modes. The scenes are `stack`, `pyramid`, `chain`, `ratio`, `slope`, `bounce`, `hulls` (stacks of
hulls) and `rows` (hulls side by side on the ground); every other argument is an option:

```
quick                    shorter runs and a smaller pyramid
substeps=N hertz=X damping=X notwist     the soft step's options
frozen                   the box stack's contacts kept from its first frame
nohistory nostill coldquery noseed       the manifolds' history options off
jolt box3d               the second pick weighted by depth, on both manifolds (the cap's default is Jolt's)
deep deep=X              the cap's candidates from its deep part only
unfit                    the manifold grown by the whole reach, its margin on top
trace face|cap N [S]     N frames of the box stack, or of hull kind S's stack (S + 10: its row)
```

## Components

| File | Holds |
|---|---|
| `world.h` | bodies (pose, velocities, mass and inertia from `shape_mass_properties`), gravity, the integration and the implicit gyroscopic step |
| `contacts.h` | the contact pairs: a bounding-sphere prefilter, the face or cap manifold with its history, the speculative reach, and matching each point to last frame's for warm starting |
| `soft_step.h` | the soft constraint coefficients and Box3D's soft step: contact rows, friction at a friction centre with a twist row, restitution, and a ball joint |
| `scenes.h` | the scenes: a stack, a pyramid, a chain, a light box under a heavy one, a slope, a bounce, and hulls stacked and in rows |
| `measures.h` | rest drift and jitter, joint gaps, depths, energy and timings |
| `main.cpp` | runs and the tables |

The bodies are solid, at density 1000 in SI units, under gravity 10 m/s2, stepped at 60 Hz with
4 substeps. The contacts are soft at 30 Hz with damping ratio 10 (static contacts twice as stiff
and half as damped), capped at an eighth of the substep rate; the joint at 60 Hz with damping
ratio 2. Pushing out is capped at 3 m/s and restitution applies above 1 m/s.

---

## Contact modes

The library's manifolds hold touching and overlapping shapes only, with points up to their margin
(1 cm) apart. There are two ways to keep a resting pair in contact from frame to frame:

```
speculative  points up to 2 cm apart (both shapes grown by 0.5 cm, plus the 1 cm margin), solved to touching
slop         touching points only, solved to 0.5 cm of overlap (Box2D v2's slop)
```

Speculative points also stop a landing body before it overlaps, so there is no overshoot and some
protection from tunnelling. The slop keeps resting shapes 5 mm into each other instead, which the
depth columns below show.

At first the shapes were grown by the whole 2 cm with the margin on top, so the manifolds' band
reached 3 cm and the points beyond 2 cm were dropped. That threw away the cap manifold's points at
the edge of its band; now the band ends at the reach (`unfit` brings back the old way).

---

## Results

2026-12-21, clang at native, pinned. Each scene settles for 2 s and is then measured for 10 s.
Drift is how far a watched body's position ends from where it started the measured stretch;
jitter is its mean motion from frame to frame. Energy is the change in kinetic plus potential
energy over the stretch. Matched is the share of contact points carried over from last frame. The
times are per 60 Hz step.

### A stack of 10 boxes

| manifold, contacts | top drift mm | top jitter mm | energy J | matched % | contacts ms | solver ms |
|---|---:|---:|---:|---:|---:|---:|
| face, speculative | 1.962 | 0.0100 | -0.078 | 100.0 | 0.002 | 0.009 |
| face, slop | 1.156 | 0.0052 | -0.088 | 100.0 | 0.002 | 0.009 |
| cap, speculative | 1.651 | 0.0200 | 0.815 | 100.0 | 0.002 | 0.009 |
| cap, slop | 3.142 | 0.0170 | 0.635 | 100.0 | 0.002 | 0.009 |

Legend: drift and jitter in mm, lower is better; energy in J, closer to 0 is better; matched in %,
higher is better; times in ms per step, lower is better.

The top box doesn't drift but sways: it circles a few mm sideways over several seconds without
damping out. Freezing the contacts after the first frame (`frozen`) keeps the sway, so it is not
the contact computation. More substeps take it away, and the contact softness doesn't, so it is
the soft step's few Gauss-Seidel passes not carrying the corrections through a tall stack:

| run | top drift mm | top jitter mm | solver ms |
|---|---:|---:|---:|
| 4 substeps | 2.13 | 0.011 | 0.009 |
| 8 substeps | 0.37 | 0.003 | 0.018 |
| 16 substeps | 0.15 | 0.002 | 0.035 |
| damping ratio 1 | 1.54 | 0.044 | 0.010 |
| damping ratio 0.5 | 1.74 | 0.054 | 0.009 |
| no twist row | 2.67 | 0.013 | 0.010 |

Legend: the stack on the face manifold with speculative contacts, before the band was fitted.
Drift and jitter in mm, lower is better; solver time in ms per step, lower is better. A higher
contact frequency changes nothing at 4 substeps, where the cap of an eighth of the substep rate
holds it at 30 Hz.

---

### A pyramid of 20 rows

| manifold, contacts | top drift mm | top jitter mm | bottom row drift mm | energy J | matched % | contacts ms | solver ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| face, speculative | 5.278 | 0.0341 | 0.003 | 8.164 | 100.0 | 0.126 | 0.522 |
| face, slop | 3.092 | 0.0643 | 0.005 | -16.872 | 100.0 | 0.144 | 0.385 |
| cap, speculative | 0.447 | 0.0094 | 0.004 | 11.265 | 100.0 | 0.131 | 0.512 |
| cap, slop | 0.823 | 0.0381 | 0.005 | 19.203 | 100.0 | 0.148 | 0.472 |

Legend: as for the stack; the bottom row's drift is its largest, in mm, lower is better.

---

### Hulls: stacks and rows

The hull kinds of explorations/manifold_cap scaled to about 1 m, each resting on its stable face
(the one whose plane is closest to its centre of mass): points on a sphere (256), on an ellipsoid
lying flat (128), a cloud in a cube (300), a box of 1 x 0.4 x 0.6 m sampled on its faces with its
corners off by up to 0.1 mm, and a 32-gon prism standing up. The stacks hold 5 of the flat-sided
kinds, each turned 0.1 radians from the one below (a hull on another's curved top falls on any
manifold); the rows hold 8 of each kind side by side on the ground, dropped from 1 cm.

| hull | manifold, contacts | stack drift mm | stack jitter mm | row drift mm | row jitter mm | row matched % |
|---|---|---:|---:|---:|---:|---:|
| noisy box | face, speculative | 4.293 | 0.6505 | 2.385 | 0.0099 | 74.7 |
| noisy box | face, slop | 3.597 | 0.8491 | 2.355 | 0.0098 | 74.7 |
| noisy box | cap, speculative | 0.000 | 0.0000 | 0.000 | 0.0000 | 100.0 |
| noisy box | cap, slop | 0.000 | 0.0000 | 0.000 | 0.0000 | 100.0 |
| prism 32 | face, speculative | 0.001 | 0.0000 | 0.000 | 0.0000 | 100.0 |
| prism 32 | face, slop | 3.340 | 0.3026 | 0.000 | 0.0000 | 100.0 |
| prism 32 | cap, speculative | 0.000 | 0.0000 | 0.000 | 0.0000 | 100.0 |
| prism 32 | cap, slop | 0.000 | 0.0000 | 0.000 | 0.0000 | 100.0 |
| sphere 256 | face, speculative | | | 0.000 | 0.0000 | 100.0 |
| sphere 256 | face, slop | | | 0.000 | 0.0000 | 100.0 |
| sphere 256 | cap, speculative | | | 0.590 | 0.0044 | 100.0 |
| sphere 256 | cap, slop | | | 6.312 | 0.0523 | 100.0 |

Legend: the largest drift and jitter among the hulls, in mm, lower is better; matched in %, higher
is better. The ellipsoids and clouds stand perfectly still in rows on both manifolds and are left
out.

The noisy box is where the face manifold was known to be weak: its side is many near-flat faces,
and the manifold takes one of them, so a quarter of the points change every frame and the boxes
creep 2 to 4 mm. On the cap the stack and the row don't move at all. The prisms are still on both,
but in slop mode the face manifold's prism stack wobbles.

The 256-point spheres rolled on the cap with its second pick by distance alone (36 mm
speculative, 62 mm slop). Each rests on a small face, a triangle here, and the cap's four points
were the deepest corner and three points at the edge of its band, round the neighbouring faces:
the reduction picks by area, and the band's edge gives more area than the face's other two
corners. The cap's second pick is now weighted by depth as Jolt does (distance squared times depth
squared; points that don't overlap score 0), and the spheres stay within 0.6 and 6.3 mm. Every
other cap row and stack here is unchanged but for the pyramid in slop mode, 0.82 mm instead of
0.40, and the 1:1000 holds below.

The manifold_cap exploration's own measures disagree (its smoke run, 2026-12-21): with the Jolt
pick the cap's points cover 5 to 15% less of a resting contact, jump twice as far while a hull
wobbles (7 times on the 32-gon prism), and change in 4% of random pairs when the shapes are
swapped instead of 0.7%. The default is kept for now, to be measured again with more scenes.

In the rows the cap's contact time ranges from a quarter of the face manifold's (noisy boxes,
where the face manifold's points change and its pose shortcut misses) to 8 times it (ellipsoids
and clouds, 0.008 against 0.001 ms for 8 pairs); in the box pyramid it is about the face's.

---

### A chain of 20 links

| last / others | worst gap mm | final gap mm | energy change % | solver ms |
|---:|---:|---:|---:|---:|
| 1 | 58.48 | 7.38 | -24.05 | 0.007 |
| 100 | 72.04 | 1.78 | -6.95 | 0.007 |
| 1000 | 3761.49 | 1368.96 | -47.20 | 0.007 |

Legend: capsule links joined by ball joints, released level from a static anchor, the last link
heavier by the ratio. Worst gap is the largest distance between joined anchors over the run, final
gap the largest at its end, both in mm, lower is better. Energy change in % of the starting
energy, closer to 0 is better. The links don't touch each other, so the manifold and contact mode
don't matter here.

At 1:1000 the chain comes apart by metres and loses half its energy: soft joints can't hold a mass
ratio like that in 4 substeps, a known weakness of the soft step.

---

### A light box under a heavy one

| manifold, contacts | heavy / light | light drift mm | light jitter mm | depth ground mm | depth between mm | energy J | solver ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| face, speculative | 1 | 0.000 | 0.0000 | 0.14 | 0.55 | -0.000 | 0.002 |
| face, speculative | 100 | 0.050 | 0.0003 | 7.11 | 28.21 | 6.615 | 0.002 |
| face, speculative | 1000 | 674.273 | 1.7148 | 0.07 | 0.00 | -3992932 | 0.002 |
| face, slop | 1 | 0.000 | 0.0000 | 5.14 | 5.55 | -0.000 | 0.002 |
| face, slop | 100 | 0.042 | 0.0004 | 12.00 | 32.79 | 6.421 | 0.002 |
| face, slop | 1000 | 244.088 | 1.0000 | 5.07 | 0.00 | -3897318 | 0.002 |
| cap, speculative | 1 | 0.000 | 0.0000 | 0.14 | 0.55 | -0.000 | 0.002 |
| cap, speculative | 100 | 0.025 | 0.0003 | 7.08 | 28.15 | 8.156 | 0.002 |
| cap, speculative | 1000 | 1129.257 | 3.1701 | 0.07 | 0.00 | 5169 | 0.003 |
| cap, slop | 1 | 0.000 | 0.0000 | 5.14 | 5.55 | -0.000 | 0.002 |
| cap, slop | 100 | 225.338 | 0.6457 | 5.22 | 5.30 | -533903 | 0.002 |
| cap, slop | 1000 | 741.628 | 1.5598 | 5.07 | 0.00 | -4218 | 0.002 |

Legend: drift and jitter of the light box in mm, lower is better; depths are the overlaps at the
end in mm, lower is better (0 between them means the heavy box went through or fell off); energy in
J, closer to 0 is better.

At 1:100 the depths are what soft contacts give: the heavy box's weight over the contact's
stiffness, about 7 mm at the ground and 28 mm between the boxes. At 1:1000 the heavy box pushes
through, as soft contacts are expected to.

In slop mode the cap loses the heavy box at 1:100, where the face manifold holds it: the contact
between the boxes is then 33 mm deep, more than the margin, and the cap is used little that deep.
With its second pick by distance the cap held 1:1000 in both modes, unexplained and gone with
Jolt's pick, so it was not robust.

---

### A box on a slope of 30 degrees

| manifold, contacts | mu / tan 30 | slide m | law m | off m |
|---|---:|---:|---:|---:|
| face, speculative | 1.10 | 0.0004 | 0.0000 | 0.0004 |
| face, speculative | 0.90 | 1.0268 | 1.0000 | 0.0268 |
| face, slop | 1.10 | 0.0035 | 0.0000 | 0.0035 |
| face, slop | 0.90 | 1.0533 | 1.0000 | 0.0533 |
| cap, speculative | 1.10 | 0.0004 | 0.0000 | 0.0004 |
| cap, speculative | 0.90 | 1.0259 | 1.0000 | 0.0259 |
| cap, slop | 1.10 | 0.0036 | 0.0000 | 0.0036 |
| cap, slop | 0.90 | 1.0479 | 1.0000 | 0.0479 |

Legend: the friction coefficient as a share of the slope's tangent (above 1 holds the box), the
distance slid in m and the distance Coulomb's law gives in m; off is their difference in m, lower
is better.

---

### A drop from 2 m, restitution 0.5

| manifold, contacts | body | bounce m | expected m | off m |
|---|---|---:|---:|---:|
| face, speculative | ball | 0.4830 | 0.5000 | 0.0170 |
| face, speculative | box | 0.4866 | 0.5000 | 0.0134 |
| face, slop | ball | 0.4809 | 0.5000 | 0.0191 |
| face, slop | box | 0.4837 | 0.5000 | 0.0163 |
| cap, speculative | ball | 0.4830 | 0.5000 | 0.0170 |
| cap, speculative | box | 0.5090 | 0.5000 | 0.0090 |
| cap, slop | ball | 0.4809 | 0.5000 | 0.0191 |
| cap, slop | box | 0.5064 | 0.5000 | 0.0064 |

Legend: the height of the first bounce in m against e squared times the drop height; off in m,
lower is better.

---

## The cap manifold's fixes

The first runs had the cap stack and pyramid collapse from the first frames. Tracing them found
the cap giving 4 points, but one or two at the edge of its band instead of at the boxes' corners,
so a corner held nothing and the box tipped. When two boxes are turned by about 1e-5 from each
other, a side of one turns a hair towards the other and counts in its cap; its cut at the margin
puts a corner of the region within 1e-5 of each deep corner of the face, and the reduction, which
picks by area, kept either. Freezing the contacts held the stack, and no history option changed
it, so it was the cap's choice of points.

The cap manifold now merges candidates closer than a twentieth of the margin on the contact plane
whose depths differ by more than that, keeping the deepest. Candidates as deep stay apart, so the
result doesn't depend on the shapes' order (swapping them changes 0.7% of random hull pairs, as
before). The test "cap manifold: boxes turned a hair keep their deep corners" holds the poses.

Left open, for the cap manifold:

- Jolt's second pick, now the default, against the distance pick: better at rest under the solver,
  worse on the manifold_cap measures (area, jumps, symmetry); needs more scenes.
- At margin 0 the cap fails the box stack and pyramid in slop mode.
- Deep contacts beyond the margin (the 1:100 boxes in slop mode).
- The deep candidates mode (`deep`) helps the spheres but drops a tilted box's high corner when its
  share is small, and the stack falls again.

---

## What it showed

The soft step holds a stack and a pyramid within a few mm, slides and bounces within a few percent
of the laws, and holds mass ratios of 1:100. It fails where it is expected to: at 1:1000, in joints
and contacts alike. The tall stack's sway is the solver's convergence: it falls 6 times at 8
substeps and 15 times at 16.

Speculative contacts and the slop are close. The slop drifts less in some stacks, but keeps every
resting pair 5 mm deep, creeps 10 times as far on the slope that should hold, and slides 5% too
far on the one that shouldn't.

With its fixes the cap manifold is the better one at rest here: the pyramid drifts a tenth to a
quarter as much as on the face manifold, stacks and rows of noisy boxes don't move at all where the
face manifold's creep, and curved hulls rest as still. It costs up to 8 times as much per pair on
curved hulls.
