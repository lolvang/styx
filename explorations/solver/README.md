# Solver: Box3D's soft step

The first rigid-body solver on top of styx's contacts: bodies, contact pairs found from the
library's manifolds, a ball joint, and Box3D's soft step (substeps with soft contacts, relaxation
and restitution). It is the baseline the later solver ideas are compared with, on the same scenes
and measures.

Speed is not the aim here; the code tests the ideas, and its timings only say how the pieces
compare.

```
python zig.py explore solver
python zig.py explore solver quick
python zig.py explore solver stack pyramid
python zig.py explore solver trace face 240
python msvc.py explore solver
```

With no scene named it runs them all, each with both manifolds (face and cap) and both contact
modes. `quick` shortens the runs. The experiment switches `substeps=N`, `hertz=X`, `damping=X`,
`notwist` and `frozen` change the soft step's options for a run; `trace face|cap N` prints the
stack frame by frame.

## Components

| File | Holds |
|---|---|
| `world.h` | bodies (pose, velocities, mass and inertia from `shape_mass_properties`), gravity, the integration and the implicit gyroscopic step |
| `contacts.h` | the contact pairs: a bounding-sphere prefilter, the face or cap manifold with its history, the speculative reach, and matching each point to last frame's for warm starting |
| `soft_step.h` | the soft constraint coefficients and Box3D's soft step: contact rows, friction at a friction centre with a twist row, restitution, and a ball joint |
| `scenes.h` | the scenes: a stack, a pyramid, a chain, a light box under a heavy one, a slope, a bounce |
| `measures.h` | rest drift and jitter, joint gaps, depths, energy and timings |
| `main.cpp` | runs and the tables |

The bodies are solid, at density 1000 in SI units, under gravity 10 m/s2, stepped at 60 Hz with
4 substeps. The contacts are soft at 30 Hz with damping ratio 10 (static contacts twice as stiff
and half as damped), capped at an eighth of the substep rate; the joint at 60 Hz with damping
ratio 2. Pushing out is capped at 3 m/s and restitution applies above 1 m/s.

---

## Contact modes

The library's manifolds hold touching and overlapping shapes only. There are two ways to keep a
resting pair in contact from frame to frame:

```
speculative  points up to 2 cm apart (both shapes grown by 1 cm for the manifold), solved to touching
slop         touching points only, solved to 0.5 cm of overlap (Box2D v2's slop)
```

Speculative points also stop a landing body before it overlaps, so there is no overshoot and some
protection from tunnelling. The slop keeps resting shapes 5 mm into each other instead, which the
depth columns below show.

---

## Results

Each scene settles for 2 s and is then measured for 10 s. Drift is how far a watched body's
position ends from where it started the measured stretch; jitter is its mean motion from frame to
frame. Energy is the change in kinetic plus potential energy over the stretch. Matched is the
share of contact points carried over from last frame. The times are per 60 Hz step.

### A stack of 10 boxes

| manifold, contacts | top drift mm | top jitter mm | energy J | matched % | contacts ms | solver ms |
|---|---:|---:|---:|---:|---:|---:|
| face, speculative | 2.132 | 0.0107 | -0.064 | 100.0 | 0.002 | 0.009 |
| face, slop | 1.156 | 0.0052 | -0.088 | 100.0 | 0.002 | 0.009 |
| cap, speculative | 4847 | 11.69 | -367538 | 97.3 | 0.006 | 0.007 |
| cap, slop | 11138 | 27.53 | -377655 | 96.5 | 0.007 | 0.007 |

Legend: drift and jitter in mm, lower is better; energy in J, closer to 0 is better; matched in %,
higher is better; times in ms per step, lower is better.

The cap manifold gives 3 points instead of 4 for stacked boxes, and the stack falls: a known bug
in the cap manifold, kept for when there was a solver to show it.

On the face manifold the top box doesn't drift but sways: it circles a few mm sideways over
several seconds without damping out. Freezing the contacts after the first frame (`frozen`) keeps
the sway, so it is not the contact computation. More substeps take it away, and the contact
softness doesn't, so it is the soft step's few Gauss-Seidel passes not carrying the corrections
through a tall stack:

| run | top drift mm | top jitter mm | solver ms |
|---|---:|---:|---:|
| 4 substeps | 2.13 | 0.011 | 0.009 |
| 8 substeps | 0.37 | 0.003 | 0.018 |
| 16 substeps | 0.15 | 0.002 | 0.035 |
| damping ratio 1 | 1.54 | 0.044 | 0.010 |
| damping ratio 0.5 | 1.74 | 0.054 | 0.009 |
| no twist row | 2.67 | 0.013 | 0.010 |

Legend: the stack on the face manifold with speculative contacts. Drift and jitter in mm, lower is
better; solver time in ms per step, lower is better. A higher contact frequency changes nothing at
4 substeps, where the cap of an eighth of the substep rate holds it at 30 Hz.

---

### A pyramid of 20 rows

| manifold, contacts | top drift mm | top jitter mm | bottom row drift mm | energy J | matched % | contacts ms | solver ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| face, speculative | 5.693 | 0.0378 | 0.003 | 7.542 | 100.0 | 0.140 | 0.528 |
| face, slop | 3.092 | 0.0643 | 0.005 | -16.872 | 100.0 | 0.139 | 0.388 |
| cap, speculative | 1527 | 2.607 | 8.048 | -25016 | 93.6 | 0.987 | 0.463 |
| cap, slop | 1338 | 2.296 | 15.023 | -19812 | 93.6 | 0.736 | 0.416 |

Legend: as for the stack; the bottom row's drift is its largest, in mm, lower is better.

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
| face, speculative | 1 | 0.000 | 0.0000 | 0.14 | 0.56 | -0.000 | 0.002 |
| face, speculative | 100 | 0.053 | 0.0003 | 7.22 | 28.64 | 7.019 | 0.002 |
| face, speculative | 1000 | 427.785 | 0.7643 | 0.07 | 0.00 | -4092899 | 0.002 |
| face, slop | 1 | 0.000 | 0.0000 | 5.14 | 5.55 | -0.000 | 0.002 |
| face, slop | 100 | 0.042 | 0.0004 | 12.00 | 32.79 | 6.421 | 0.002 |
| face, slop | 1000 | 244.088 | 1.0000 | 5.07 | 0.00 | -3897318 | 0.002 |
| cap, speculative | 1 | 0.000 | 0.0000 | 0.16 | 0.98 | 0.040 | 0.002 |
| cap, speculative | 100 | 90.265 | 1.6326 | 13.72 | 44.36 | -23097 | 0.002 |
| cap, speculative | 1000 | 0.038 | 0.0001 | 0.19 | 0.19 | 0.150 | 0.002 |
| cap, slop | 1 | 404.084 | 0.7936 | 5.17 | 5.51 | -12275 | 0.002 |
| cap, slop | 100 | 468.397 | 0.8879 | 5.11 | 0.00 | -6278 | 0.002 |
| cap, slop | 1000 | 1296.986 | 2.4135 | 5.11 | 0.00 | 1547 | 0.002 |

Legend: drift and jitter of the light box in mm, lower is better; depths are the overlaps at the
end in mm, lower is better (0 between them means the heavy box went through or fell off); energy in
J, closer to 0 is better.

At 1:100 the depths are what soft contacts give: the heavy box's weight over the contact's
stiffness, about 7 mm at the ground and 28 mm between the boxes. At 1:1000 the heavy box pushes
through, as soft contacts are expected to. The cap manifold with speculative contacts holds 1:1000
yet falls apart at 1:100; that is not understood yet, and waits for the cap manifold's fix.

---

### A box on a slope of 30 degrees

| manifold, contacts | mu / tan 30 | slide m | law m | off m |
|---|---:|---:|---:|---:|
| face, speculative | 1.10 | 0.0004 | 0.0000 | 0.0004 |
| face, speculative | 0.90 | 1.0256 | 1.0000 | 0.0256 |
| face, slop | 1.10 | 0.0035 | 0.0000 | 0.0035 |
| face, slop | 0.90 | 1.0533 | 1.0000 | 0.0533 |
| cap, speculative | 1.10 | 0.0004 | 0.0000 | 0.0004 |
| cap, speculative | 0.90 | 1.0258 | 1.0000 | 0.0258 |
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
| face, speculative | box | 0.4873 | 0.5000 | 0.0127 |
| face, slop | ball | 0.4809 | 0.5000 | 0.0191 |
| face, slop | box | 0.4837 | 0.5000 | 0.0163 |
| cap, speculative | ball | 0.4830 | 0.5000 | 0.0170 |
| cap, speculative | box | 0.5095 | 0.5000 | 0.0095 |
| cap, slop | ball | 0.4809 | 0.5000 | 0.0191 |
| cap, slop | box | 0.5064 | 0.5000 | 0.0064 |

Legend: the height of the first bounce in m against the e squared times the drop height; off in m,
lower is better.

---

## What it showed

The soft step holds a stack and a pyramid on the face manifold within a few mm, slides and bounces
within a few percent of the laws, and holds mass ratios of 1:100. It fails where it is expected
to: at 1:1000, in joints and contacts alike.

Speculative contacts and the slop are close. The slop drifts less in the stack and pyramid, but
keeps every resting pair 5 mm deep, creeps 10 times as far on the slope that should hold, and
slides 5% too far on the one that shouldn't.

The tall stack's sway is the solver's convergence, not the contacts: it falls 6 times at 8
substeps and 15 times at 16.

The cap manifold's 3 points on stacked boxes have to be fixed before the cap manifold can be
compared here.
