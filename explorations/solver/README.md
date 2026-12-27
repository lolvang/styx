# Solver: the soft step and AVBD

The first rigid-body solvers on top of styx's contacts: bodies, contact pairs found from the
library's manifolds, a ball joint, and two solver cores. Box3D's soft step (substeps with soft
contacts, relaxation and restitution) is the baseline; AVBD (augmented vertex block descent, one
implicit step per frame solved body by body) is the solver the plan leans towards. Both run on the
same scenes and measures, with the face and the cap manifold.

Speed is not the aim here; the code tests the ideas, and its timings only say how the pieces
compare.

```
python build.py explore solver
python build.py explore solver quick
python build.py explore solver stack pyramid
python build.py explore solver pyramid avbd iterations=20
python build.py explore solver params sweep
python build.py explore solver fair budget=0.1
python build.py explore solver hulls rows jolt
python build.py explore solver trace cap 240 2
python build.py explore solver truth branch
python build.py explore solver touch tip
python build.py explore solver -Dcompiler=msvc
python build.py explore solver mixed
python explorations/solver/playback.py
```

The last one records the scenes and writes a page to watch them on; see "Watching the scenes".

With no scene named it runs them all, each with both solvers, both manifolds (face and cap) and
both contact modes. The scenes are `basics` (a free fall, a spin, a tumble and a landing),
`stack`, `pyramid`, `chain`, `ratio`, `slope`, `slide` (a box sliding to a stop), `whirl` (a box spun on the ground), `roll` (balls rolling), `hinge` (pendulums and a door), `spring` (a ball on a spring, a chain of springs), `piles` (sleep), `overlap` (a box
spawned deep in the ground), `bounce`,
`hulls` (stacks of hulls), `rows` (hulls side by side on the ground), AVBD's own `params` (its
parameter sets) and `sweep` (its iterations), `fair` (both solvers at the same solver time),
`swap` (one solver taking over from the other) and `tip` (boxes pushed over an edge). Ten run only when named: `manifolds` (both manifolds over many
sets of random hulls), `tall` (how tall a stack stands), `grow` (a stack built by dropping boxes until
it falls), `rough` (boxes with sides uneven by 1 and 4 mm: grown stacks, stacks of 5, rows and a pit), `sizes` (hulls
of any size, with `size=X`), `levels` (the same at the page's three levels of cost), `mixed` (things of every kind in one world), `truth` (hanging chains against their exact motion), `branch` (the same with chains that
branch) and `touch` (chains that touch things).
Every other argument is an option:

```
quick                    shorter runs and a smaller pyramid
soft avbd                one solver only
lanes=N                  both solvers in SIMD lanes, N at once: 4 (default), or 8 at AVX-512 (0: one at a time; 1: the
                         soft step one at a time in the lanes' order)
substeps=N hertz=X damping=X notwist     the soft step's options
hertzshare=X             its contacts at X times the substep rate in place of 30 Hz, its joints at twice that
jointdamping=X           its joints' damping ratio (default 2)
contactreach=X           how far apart contact points may be, m (default 0.02); a contact starts 1 cm closer
iterations=N params=paper|demo|derived   AVBD's iterations and parameter set
stopat=X                 AVBD: a group of touching bodies stops before its last iteration once a sweep moved
                         none of them by more than X mm (default 0.01; 0 never, for a fixed count)
freestopat=X             the same for joint trees that touch nothing (default 0.5)
alpha=X beta=X kstart=X kramp=X kmax=X   AVBD's parameters (k...: the derived set's scales); alpha= one
                         alpha for all four jobs, as before the split
knormal=X                kstart for contacts' normals alone (default 10; kstart's is 1)
contactalpha=X frictionalpha=X jointalpha=X   AVBD's alpha per job (defaults 0.95, 0.95 and 0.8)
warmalpha=X warmrule warmfixed   the share of contacts' forces carried over: X at every count (default
                         0.86), or 1 - 1/iterations without a most
normalfade=X frictionfade=X   what contacts' carried stiffness loses: a normal's X per iteration (default
                         0.001), friction's X per step (default 0); below 0 as gamma
jointwarm=X jointwarmrule  joints' and hinges' warm share apart from contacts' (default: the rule)
noproject project avbdproject softproject   overlaps projected apart before the step: off, both
                         cores, one (default: AVBD's only)
projectshare=X projectkeep=X projectnospeed   the share of an overlap projected (0.95), the overlap
                         left unprojected (0 m), and the gained speed kept rather than taken back
projectnotrees           joint trees without contacts projected in passes too, not each solved whole
projectnohold            the overlap that holds a contact's load projected away too
post nostick             AVBD post stabilised; its points not keeping their anchors
perside=0..6             AVBD's stiffness per row (0), per side by mass (1), and over: its row count (2), its
                         neighbouring bodies (3), a load-weighted share (4), the cap only (5), its
                         neighbours by their mass (6, default; a joint's counts whole, a hit takes 3)
rolling=X                rolling resistance on the per-manifold friction, both solvers; softrolling=X and
                         avbdrolling=X set one (default 0 in the soft step, off; 0.5 in AVBD)
rollingreach=X           the longest lever a point counts with in AVBD's rolling bound, m (default 0.05)
noslipmemory             AVBD's friction per manifold not remembering how far a pair has slid, twisted and rolled
stickreach=X             with noslipmemory: how near the friction centre AVBD's sticking anchors must stay, m (default 0.01)
size=X                   the hull scenes' lengths times X (default 1), gravity and the solvers as they are
sizescene=N              one scene of `sizes`: a stack (3 noisy, 6 uneven), a row (16), the pit (20), small hulls
                         on a large one (22) and under it too (23), grown stacks (30 noisy, 31 uneven)
stillangle=X             the turn, radians, up to which a resting pair keeps its points (default 0.1 degrees)
seeds=N                  the sets of random hulls in `manifolds` (default 20, the pit half as many)
manifold=face|cap        the manifold of the scenes that run on one only (default cap)
touch=X toucharea=X      the cap manifold's touch_tilt and touch_area (default 0.003 and 0.01; touch=0 is off)
points=N carry=X         the cap manifold's point_limit (default 7; 4 to 7) and carry_sink (default 0.0001);
                         points=4 touch=0.005 is the cap manifold the tables here were measured with
rough=X                  the cap manifold's rough_limit (default 0.005): hulls and boxes give a face where it is smooth;
                         0 always the cap, as when the tables here were measured
dropgap=X dropwait=X     `grow`: mm above the stack (default 30), and s between the boxes (default 2)
budget=x                 the fair table at x seconds of solver time per simulated second only
hertzshare=f             the soft step's contact frequency f times the substep rate, joints 2f
staticslast/nostaticslast  AVBD sweeps bodies touching a static body last (default on)
manifoldfriction/pointfriction  AVBD's friction per manifold with twist and rolling rows (default), or a cone per point
restitution/norestitution  AVBD's restitution pass (default on)
gyro/nogyro exact/noexact  AVBD's gyroscopic step and exact rotations (default on)
avbdsteps=N              AVBD steps per frame (contacts reused, so for joint scenes only)
nomatchmoving            contact points that slide or roll start from nothing each step, both solvers
rate=X                   steps per second (default 60)
restore=X                the most energy AVBD gives back to a free joint tree a step, as a share of its
                         kinetic energy (default 0.2, 0 off)
free=N                   iterations for joint trees that touch nothing, solved whole by BDF2 (default 6,
                         0: as everything else)
notouchtree touchbdf2    trees that touch something: body by body with implicit Euler, or solved whole
                         and by BDF2 between impacts (default)
impact=X                 the closing speed that counts as an impact there, m/s (default 0.5)
projectjoints=N          passes projecting overlaps of jointed bodies with their joints (20, 0: without them)
projectjointshare=X      the share of a joint's error projected away too (default 0.95)
treesolve bdf2 midpoint trapezoid thetabeta=X shake shakeavg   the integration experiments on their own, for every body
links=N                  the chain scene's links (at most 31; default 20)
touchscene=N touchhinges touchstart=N   one touch scene (0 to 6), hinges for its ball joints, another start
record=FILE              with truth, branch, touch, watch or grow: a recording for the page instead of the tables
clock part=K/N recordseconds=X   a recording's times only; every Nth scene from K; its length (30 s)
frozen                   the box stack's contacts kept from its first frame
nohistory nostill coldquery noseed       the manifolds' history options off
jolt box3d               the second pick weighted by depth, on both manifolds (the cap's default is Jolt's)
deep deep=X              the cap's candidates from its deep part only
unfit                    the manifold grown by the whole reach, its margin on top
library                  every step's contacts found by the library's physics layer too, and compared to the bit;
                         so are AVBD, with hertzshare=X the soft step, and falling
                         asleep, up to the first body that does; clang needs -ffp-contract=off
trace face|cap N [S]     N frames of the box stack, or of hull kind S's stack (S + 10: its row)
```

## Components

| File | Holds |
|---|---|
| `world.h` | all that the solvers share: bodies (pose, velocities, mass and inertia from `shape_mass_properties`), joints, contacts with their impulses, and gravity; the integration and the implicit gyroscopic step |
| `joints.h` | making ball joints, springs and hinges |
| `contacts.h` | the contact pairs: a bounding-sphere prefilter, the face or cap manifold with its history, the speculative reach, and matching each point to last frame's |
| `library.h` | `library`: the scene followed by a `styx::physics` world, whose contacts, soft step and AVBD are compared with these to the bit |
| `soft_step.h` | the soft constraint coefficients and Box3D's soft step: contact rows, friction at a friction centre with a twist row, restitution, a ball joint, a spring and a hinge with limits |
| `soft_wide.h` | the soft step's contacts in SIMD lanes: pairs coloured, and those of one colour solved several at once |
| `avbd.h` | AVBD: its own memory from step to step, contact, ball-joint, spring and hinge rows, the per-body 6x6 solve and the joint tree's, BDF2 and the energy given back, the dual pass, colouring, warm starting, and its three parameter sets |
| `avbd_wide.h` | AVBD's bodies in lanes: those of one colour solved several at once; and a pair's stiffnesses, four lines at once |
| `wide.h` | four or eight doubles in lanes, and vectors of them; two SSE registers below AVX, plain doubles at the scalar level |
| `solve_step.h` | the solvers' calls on the shared world: AVBD's step (its memory brought up to date, the projection, the solve), and one that runs either solver by its kind |
| `scenes.h` | the stepping of a scene; the scenes: a stack, a pyramid, a chain, a light box under a heavy one, a slope, a bounce, and hulls stacked and in rows |
| `sleep.h` | islands by union-find over contact points and joints, and sleep: an island slow for 0.5 s made static to the cores until an awake body joins it |
| `project.h` | overlaps projected apart before AVBD's step: levelled from the statics, a share of each overlap by position, and the speed gained inside taken back; for jointed bodies together with their joints, whose errors it takes away too |
| `chain_truth.h` | the exact motion of hanging chains, with or without branches, and its checks against known results |
| `measures.h` | rest drift and jitter, joint gaps, depths, energy and timings |
| `record.h` | the recordings: a scene's bodies, each run's frames and what it cost |
| `main.cpp` | runs and the tables |
| `playback.py`, `playback.html` | record the scenes and write them into one page |

The bodies are solid, at density 1000 in SI units, under gravity 10 m/s2, stepped at 60 Hz. The
soft step takes 4 substeps. The contacts are soft at 30 Hz with damping ratio 10 (static contacts twice as stiff
and half as damped), capped at an eighth of the substep rate; the joint at 60 Hz with damping
ratio 2. Pushing out is capped at 3 m/s and restitution applies above 1 m/s.

---

## Contact modes

The library's manifolds hold touching and overlapping shapes only, with points up to their margin
(1 cm) apart. There are two ways to keep a resting pair in contact from frame to frame:

```
speculative  points up to 2 cm apart (both shapes grown by 0.5 cm, plus the 1 cm margin), solved to touching
slop         the same points, solved to 0.5 cm of overlap (Box2D v3 uses the two together)
```

Speculative points also stop a landing body before it overlaps, so there is no overshoot and some
protection from tunnelling. The slop keeps resting shapes 5 mm into each other instead, which the
depth columns below show.

The slop held touching points only at first, as Box2D v2 does, and tall piles then blew apart. Boxes
that fall together touch at a gap of exactly 0, which is no contact, so when the lowest row landed the
one above it fell on for a step, the next for two. In a pyramid of 21 rows the upper ones sank 0.4 m
into those below, and past half a box the shortest way out is sideways. With the 2 cm reach 20, 25, 30
and 40 rows stand, on both manifolds. The slop columns in the tables of the earlier steps were measured
without it.

At first the shapes were grown by the whole 2 cm with the margin on top, so the manifolds' band
reached 3 cm and the points beyond 2 cm were dropped. That threw away the cap manifold's points at
the edge of its band; now the band ends at the reach (`unfit` brings back the old way).

---

## The soft step's results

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

See "The two manifolds over random hulls" below. The first tables here had one set of random hulls per
scene, which decided their numbers: with other points the same row of spheres drifted 11 mm instead
of 0.6.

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

### A box sliding to a stop

A 1 m box resting on the ground, sent along it at 1, 5 or 10 m/s with friction 0.3 or 0.6 (`slide`).
It should stop after v^2 / ( 2 mu g ), at v / ( mu g ).

| solver, manifold, contacts | speed m/s | mu | slide m | law m | off mm | stop s | law s | side mm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| soft, face, speculative | 1 | 0.3 | 0.1645 | 0.1667 | 2.1 | 0.333 | 0.333 | 0.05 |
| avbd, face, speculative | 1 | 0.3 | 0.1582 | 0.1667 | 8.4 | 0.333 | 0.333 | 0.00 |
| soft, face, speculative | 5 | 0.3 | 4.1563 | 4.1667 | 10.4 | 1.667 | 1.667 | 0.32 |
| avbd, face, speculative | 5 | 0.3 | 4.1223 | 4.1667 | 44.4 | 1.667 | 1.667 | 0.00 |
| soft, face, speculative | 10 | 0.3 | 16.6460 | 16.6667 | 20.6 | 3.333 | 3.333 | 0.67 |
| avbd, face, speculative | 10 | 0.3 | 16.5724 | 16.6667 | 94.3 | 3.333 | 3.333 | 0.00 |
| soft, face, speculative | 10 | 0.6 | 8.3125 | 8.3333 | 20.8 | 1.667 | 1.667 | 0.79 |
| avbd, face, speculative | 10 | 0.6 | 8.2369 | 8.3333 | 96.4 | 1.667 | 1.667 | 0.00 |

Legend: slide and the law's distance in m; off, their difference, in mm, lower is better; stop,
when the speed fell below 1 cm/s, against the law's time, in s; side, how far the box strayed
sideways, in mm, lower is better. The cap manifold gives the same to within 0.2 mm and the slop
mode within 2 mm; the box never turns (under 0.002 degrees). Full table in the program's output.

Both stop at the law's time to the frame, so friction is exact in both. Both fall short by about
v h / 2 for their own step h, the first-order integrators' error, as in the free fall: velocity
is taken off before the box moves each step. For AVBD's 1/60 s that is 83 mm at 10 m/s (94
measured), for the soft step's 1/240 s substeps 21 mm (20.6). The soft step strays up to 1.7 mm
sideways, from its friction solved per manifold at the friction centre; AVBD's per-point cones
keep it straight.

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
lower is better. The soft step's; AVBD's is in step 4's restitution section.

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

## The two manifolds over random hulls

2026-12-23, clang at v3. The hull kinds of explorations/manifold_cap scaled to about 1 m, each resting
on its stable face (the one whose plane is closest to its centre of mass): points on a sphere (256), on
an ellipsoid lying flat (128), a cloud in a cube (300), a box of 1 x 0.4 x 0.6 m sampled on its faces
with its points off by up to 0.1 mm, and a 32-gon prism standing up. The stacks hold 5, each turned 0.1
radians from the one below; the rows hold 8 side by side, dropped from 1 cm; the pit has walls, and 48
hulls of every kind fall into it at random turns.

Each number is over 40 sets of hulls, 20 for the pit (`manifolds seeds=40`), measured for 10 s after
settling. "Old cap" is the cap manifold before its two fixes (next section), "cap" the one after, every hull giving its
cap (`rough=0`). Today's default gives a face where it is smooth: "A face where it is smooth" below.

The soft step:

| scene | drift mm: face | old cap | cap | most mm: face | old cap | cap |
|---|---:|---:|---:|---:|---:|---:|
| stack of noisy boxes | 15.8 | 59.4 | 0.0 | 35 | 2367 | 0 |
| stack of prisms | 0.0 | 0.0 | 0.0 | 0 | 0 | 0 |
| row of spheres | 0.2 | 19.7 | 0.5 | 4 | 302 | 20 |
| row of ellipsoids | 0.1 | 0.0 | 1.2 | 2 | 0 | 14 |
| row of cube clouds | 0.0 | 17.3 | 8.3 | 0 | 371 | 84 |
| row of noisy boxes | 2.2 | 0.0 | 0.0 | 3 | 0 | 0 |
| pit of 48 | 42.6 | 2.3 | 2.8 | 237 | 35 | 17 |

AVBD:

| scene | drift mm: face | old cap | cap | most mm: face | old cap | cap |
|---|---:|---:|---:|---:|---:|---:|
| stack of noisy boxes | 2.8 | 0.2 | 0.2 | 17 | 0 | 0 |
| stack of prisms | 0.4 | 0.1 | 0.1 | 0 | 0 | 0 |
| row of spheres | 0.0 | 5.3 | 1.8 | 0 | 85 | 4 |
| row of ellipsoids | 0.2 | 1.0 | 0.7 | 1 | 9 | 1 |
| row of cube clouds | 0.3 | 20.1 | 2.4 | 2 | 387 | 23 |
| row of noisy boxes | 0.2 | 0.0 | 0.0 | 0 | 0 | 0 |
| pit of 48 | 287 | 362 | 212 | 1559 | 1635 | 731 |

Legend: the furthest any hull got in a run, the mean over the sets and the most in any, in mm, lower is
better; speculative contacts.

Contact time in the pit, in us per step, lower is better:

| | face | old cap | cap |
|---|---:|---:|---:|
| soft step, while the hulls fall and settle | 143 | 598 | 375 |
| soft step, after | 104 | 115 | 107 |
| AVBD, while the hulls fall and settle | 146 | 882 | 556 |
| AVBD, after | 112 | 588 | 418 |

At rest the pose shortcut makes the two alike. It can't while things move, and under AVBD the pit never
quite stops.

---

### What each manifold got wrong

The face manifold takes one face of each hull. A noisy box's side is many near-flat faces, so the one
taken changes, the points jump, and the box creeps.

The cap manifold sees the whole side, but picked its four points by area. On a round hull resting on a
small face, points up to 1 cm above the ground span more than the face's own corners, so it took
those. For 957 of 960 spheres, ellipsoids and clouds at rest the points that touched didn't surround the
centre of mass; the face manifold's always did. The hull then tipped until something else touched,
and some rolled over onto another face.

Now the points that touch go first. A point counts as touching if a tilt of 0.005 radians (0.3 degrees)
would bring it down: its gap is at most that times the distance the points span. The four are chosen among
those, and a fourth from the rest when they are three. If they span under 1 % of what all the points do,
as on a box tipped onto an edge, all the points are chosen among as before.

It is an angle because a depth can't tell the two cases apart. The points beside a sphere's face take
degrees of tilt to touch, those on a noisy box's side hundredths. Counting the lowest 2 or 5 % of the margin
as touching held the spheres and broke the stacks: 7 noisy boxes instead of 15.

| tilt, radians | 0 (off) | 0.003 | 0.005 | 0.007 |
|---|---:|---:|---:|---:|
| noisy boxes stacked by dropping, soft step (higher is better) | 15.4 | 14.7 | 17.7 | 17.6 |
| rows, of 120, with a hull that moved over 10 mm, soft step (lower is better) | 120 | 3 | 11 | 25 |
| the pit's drift, mm, soft step (lower is better) | 74.7 | 19.2 | 2.8 | 7.6 |

The rows are the 40 of spheres, of ellipsoids and of clouds. All with the second fix below.

Of the 960 hulls 41 are still unsupported, 10 at a tilt of 0.003. They rest where two faces are almost in one
plane, so more than four points count as touching, and the choice by area can miss the ones that
matter.

The second fix: the cap starts from the points of the frame before, and kept them if they spanned enough,
even when none was the deepest. A hull that rolls lifts its old points and comes down on a new one, so it sank:
in the mixed scene one rolled 144 mm into the ground while its manifold said 0. Now the points kept must include
one within 0.05 of the margin of the deepest, or the four are chosen afresh.

---

### The cap is the default

Since 2026-12-23, first with every hull giving its cap, as measured here. It stacks uneven hulls 1.6 to 2.3 times as high and rests their rows and piles, while clean boxes are
the same on both. The face manifold still rests round hulls better: with the soft step none of its 120 rows had a hull that moved over
10 mm, against 11 of the cap's.

What it costs, with 100 moving bodies, in 5 random scenes each (the stacks are the same each time). Building the points, without the
contact query, which both need; us per step and its share of the whole step, lower is better:

| scene | solver | face, moving | cap, moving | face, settled | cap, settled |
|---|---|---:|---:|---:|---:|
| 20 stacks of 5 boxes | soft step | 6 (8 %) | 9 (11 %) | 6 (8 %) | 6 (8 %) |
| 20 stacks of 5 boxes | AVBD | 6 (4 %) | 9 (5 %) | 6 (4 %) | 6 (4 %) |
| boxes tumbled in a pit | soft step | 35 (18 %) | 104 (39 %) | 22 (13 %) | 27 (15 %) |
| boxes tumbled in a pit | AVBD | 33 (13 %) | 101 (29 %) | 28 (10 %) | 61 (19 %) |
| random hulls in a pit | soft step | 96 (23 %) | 1394 (80 %) | 39 (14 %) | 53 (19 %) |
| random hulls in a pit | AVBD | 99 (19 %) | 1240 (75 %) | 56 (13 %) | 682 (60 %) |

Moving is the first 3 s, settled 5 s from 10 s on. The hulls have 8 to 256 vertices, which is what the cap walks. Under AVBD the pit
never quite rests (next section), so the pose shortcut seldom helps.

The scenes that run on one manifold, and the page, use the default. The tables of AVBD's parameters and iterations and
the older sections that say "face manifold" were measured on it; `manifold=face` gives them again.

---

### A face where it is smooth

Since later on 2026-12-23 the cap manifold decides for each hull: its face along the contact normal where that is
smooth, its cap where another corner lies nearer the face's plane than 0.5 % of the hull's size (`rough_limit`,
`rough=X` here). This section and the next were measured with 4 points per manifold (`points=4 touch=0.005`); "The
points that carry" has today's. The tables above, and those of the stacks below, have every hull give its cap. Boxes, prisms and the
noisy boxes behave the same either way, and their stacks grow exactly as high.

The limit is a trade between uneven sides and speed. Boxes with sides uneven by 1 and 4 mm (`rough`), dropped one at a
time with the soft step, and a pit of 48 hulls of every kind while they fall and settle:

| limit | stood, 1 mm | stood, 4 mm | pit, soft step us | pit, AVBD us |
|---|---:|---:|---:|---:|
| the face manifold | 5.5 | 7.0 | 97 | 101 |
| 0.002 | 13.2 | 14.7 | 146 | 167 |
| 0.003 | 14.2 | 15.5 | 167 | 205 |
| 0.005, the default | 15.2 | 16.0 | 201 | 253 |
| 0.007 | 15.4 | 16.1 | 216 | 261 |
| 0.01 | 15.7 | 16.1 | 228 | 316 |
| 0, always the cap | 15.8 | 16.1 | 281 | 398 |

Stood: the boxes before the drop that ended the stack, the mean of 40, higher is better. Pit: contacts in us per step,
the mean of 10 pits (20 for the face manifold), lower is better.

With AVBD the limit makes no clear difference to the stacks: 17.5 and 12.4 boxes at the default, 16.9 and 12.5 with the
cap, 12.4 and 12.2 on the face manifold.

The 100 moving bodies of the section before, measured again. Building the points, us per step and its share of the whole
step, lower is better:

| scene | solver | face, moving | cap, moving | default, moving | face, settled | cap, settled | default, settled |
|---|---|---:|---:|---:|---:|---:|---:|
| boxes tumbled in a pit | soft step | 34 (18 %) | 98 (38 %) | 102 (38 %) | 21 (13 %) | 26 (15 %) | 26 (14 %) |
| boxes tumbled in a pit | AVBD | 34 (13 %) | 97 (28 %) | 99 (29 %) | 26 (10 %) | 59 (18 %) | 57 (18 %) |
| random hulls in a pit | soft step | 82 (20 %) | 1355 (80 %) | 759 (70 %) | 34 (13 %) | 50 (18 %) | 47 (17 %) |
| random hulls in a pit | AVBD | 79 (17 %) | 1226 (75 %) | 675 (62 %) | 48 (12 %) | 650 (60 %) | 293 (42 %) |

So hulls that move cost a little over half of what they did, and still 8 to 9 times the face manifold.

Boxes give a plain face too since 2026-12-25, where they lie within about 11.5 degrees of flat. In a pit of 100 boxes of
random sizes, us per step, the contact query included, before -> after, the mean of 3 pits, lower is better:

| solver | contacts, moving | contacts, settled |
|---|---:|---:|
| soft step, 22 substeps | 216 -> 201 | 105 -> 104 |
| AVBD | 236 -> 184 | 153 -> 116 |

The piles rest as before: of 1000 pits on the soft step, 17 still had a box move more than 1 mm between the 8th and the 12th
second, 25 before. Sending pairs of flat boxes to the face manifold is faster still but left 85, partly as it picks its
points another way. Stacks reach the same height.

How far the hulls drift, where the default differs from the cap; the furthest any got in 10 s, the mean over 40 sets (20
for the pit) and the most in any, mm, lower is better:

| scene | solver | cap | default | most: cap | default |
|---|---|---:|---:|---:|---:|
| row of spheres | AVBD | 1.8 | 1.4 | 4 | 4 |
| row of ellipsoids | AVBD | 0.7 | 0.5 | 1 | 1 |
| row of cube clouds | AVBD | 2.4 | 2.0 | 23 | 23 |
| pit of 48 | soft step | 2.8 | 7.3 | 17 | 115 |
| pit of 48 | AVBD | 212 | 111 | 731 | 559 |

The rows on the soft step are the same. Its pits moved by more than 10 mm in 2 of 20 either way; in one of them a hull
went 115 mm. A pit falls out differently with any change, so that is no trend.

---

### Uneven boxes creep

The same 40 sets with the boxes of 1 and 4 mm rough sides, 20 for the pit. The furthest any got in 10 s, the mean, mm, and
in brackets the sets where one moved over 10 mm; lower is better:

| scene | soft: face | cap | default | AVBD: face | cap | default |
|---|---:|---:|---:|---:|---:|---:|
| stack of 5, 1 mm | 1833 (40) | 7.7 (10) | 7.7 (10) | 41 (26) | 27 (30) | 27 (30) |
| stack of 5, 4 mm | 1460 (40) | 33 (31) | 33 (31) | 20 (15) | 45 (36) | 44 (36) |
| row of 8, 1 mm | 15 (20) | 24 (39) | 24 (39) | 0.6 (0) | 9.4 (14) | 9.4 (14) |
| row of 8, 4 mm | 6.6 (10) | 56 (40) | 56 (40) | 0.3 (0) | 11 (14) | 11 (14) |
| pit of 48 | 279 (20) | 77 (18) | 148 (19) | 213 (20) | 377 (20) | 312 (20) |

On the soft step the face manifold drops every stack of five, and the cap holds them. But alone on flat ground the
uneven boxes creep on the cap, 2 to 6 mm a second with the soft step, and much less on the face manifold. It is
the cap that does it, not the choice between face and cap.

---

### The points that carry

The creep came from the choice of the four points. They were picked by area among all that count as touching, and on a box
uneven by 4 mm nearly every corner of the side did, also those hanging 3 to 4 mm above the ground. When the corners that
carry the box dropped out it tipped, sank about 2 mm, was pushed up again and landed a little to the side. The box that
crept the furthest repeated the same six frames.

Three ways were tried. Counting fewer points as touching (`touch=0.0015`) stops much of it, but the soft step's stacks fall
earlier. Giving the places to the three points that carry stops the creep of single boxes, but stacks of uneven boxes fall
at 6 to 9: the three often span only a narrow triangle. Keeping the four and adding the carrying ones they miss does both,
and is the default since 2026-12-23: up to 7 points, with touch_tilt at 0.003.

Stood: the boxes before the drop that ended the stack, the mean of 40, higher is better. "Before" is `points=4
touch=0.005`; the next columns are the default with that many points at most:

| stack | solver | before | 4 | 5 | 6 | 7, the default |
|---|---|---:|---:|---:|---:|---:|
| noisy boxes | soft step | 18.0 | 15.1 | 18.3 | 18.6 | 18.7 |
| boxes, 1 mm | soft step | 15.2 | 11.2 | 14.2 | 17.9 | 17.4 |
| boxes, 4 mm | soft step | 16.0 | 13.7 | 16.5 | 16.1 | 16.1 |
| noisy boxes | AVBD | 34.5 | 34.7 | 34.8 | 34.8 | 34.8 |
| boxes, 1 mm | AVBD | 17.5 | 19.8 | 17.0 | 22.8 | 23.1 |
| boxes, 4 mm | AVBD | 12.4 | 16.4 | 14.7 | 18.1 | 18.3 |

The furthest any hull got in 10 s, the mean over 40 sets (20 for the pits), mm, lower is better:

| scene | solver | before | 4 | 5 | 6 | 7, the default |
|---|---|---:|---:|---:|---:|---:|
| stack of 5, 1 mm | soft step | 7.7 | 5.7 | 10 | 0.6 | 0.2 |
| stack of 5, 4 mm | soft step | 33 | 8.1 | 9.1 | 1.4 | 1.7 |
| row of 8, 1 mm | soft step | 24 | 24 | 14 | 1.0 | 0.7 |
| row of 8, 4 mm | soft step | 56 | 30 | 14 | 0.8 | 0.8 |
| pit of 48 | soft step | 7.3 | 4.9 | 65 | 1.2 | 1.6 |
| pit of 48, uneven boxes | soft step | 148 | 45 | 62 | 1.0 | 3.8 |
| stack of 5, 1 mm | AVBD | 27 | 6.8 | 6.6 | 1.3 | 0.6 |
| stack of 5, 4 mm | AVBD | 44 | 9.7 | 7.2 | 1.5 | 1.4 |
| row of 8, 1 mm | AVBD | 9.4 | 8.4 | 3.8 | 0.3 | 0.3 |
| row of 8, 4 mm | AVBD | 11 | 7.0 | 2.7 | 0.2 | 0.2 |
| pit of 48 | AVBD | 111 | 272 | 260 | 257 | 227 |
| pit of 48, uneven boxes | AVBD | 312 | 176 | 277 | 283 | 251 |

One thing is worse: AVBD's pit of every kind creeps further. All its pits crept then, from the friction (next section), and how
far changes with anything, but it was the lowest of all before. Six points do nearly as well as seven, five don't.

About 40 % of the touching pairs in a pit of random hulls get more than 4 points, 4.5 a pair in the mean instead of 3.8. Looking
only among the points that count as touching gives hardly fewer, and the soft step's stacks of uneven boxes then fall at 10.

The touching limit, with 7 points. Stood as above, soft step and AVBD; recomputed: the pairs a frame that can't reuse last
frame's points in settled pits of 100 random hulls, the mean of 40 pits, lower is better:

| touch | noisy | 1 mm | 4 mm | recomputed, soft step | recomputed, AVBD |
|---|---:|---:|---:|---:|---:|
| 0.0015 | 16.4, 35.2 | 17.1, 24.3 | 17.1, 20.2 | 8.7 | 72 |
| 0.002 | 16.9, 35.8 | 17.3, 23.6 | 17.0, 19.8 | 8.8 | 69 |
| 0.003, the default | 18.7, 34.8 | 17.4, 23.1 | 16.1, 18.3 | 5.9 | 66 |
| 0.004 | 19.1, 34.6 | 17.1, 23.4 | 15.3, 17.4 | 4.4 | 67 |
| 0.005 | 18.5, 34.4 | 16.6, 23.4 | 14.7, 17.4 | 6.1 | 68 |
| before: 4 points, 0.005 | 18.0, 34.5 | 15.2, 17.5 | 16.0, 12.4 | 7.0 | 67 |

What it costs, with the 100 moving bodies of the sections before, before and with the default: us per step, the mean over 20
pits on pinned cores, lower is better. Step is everything, the contact queries and the search for pairs too.

| scene | solver | points | solver | step | step, change |
|---|---|---:|---:|---:|---:|
| boxes, moving | soft step | 104 -> 126 | 59 -> 62 | 272 -> 299 | +10 % |
| boxes, moving | AVBD | 100 -> 124 | 143 -> 148 | 347 -> 380 | +9 % |
| random hulls, moving | soft step | 766 -> 781 | 64 -> 74 | 1100 -> 1135 | +3 % |
| random hulls, moving | AVBD | 698 -> 751 | 164 -> 178 | 1117 -> 1192 | +7 % |
| boxes, settled | soft step | 29 -> 36 | 79 -> 82 | 188 -> 200 | +7 % |
| boxes, settled | AVBD | 61 -> 78 | 176 -> 182 | 329 -> 356 | +8 % |
| random hulls, settled | soft step | 51 -> 59 | 100 -> 116 | 278 -> 306 | +10 % |
| random hulls, settled | AVBD | 328 -> 381 | 228 -> 246 | 756 -> 833 | +10 % |

Five pits at a time the change goes from 0 to 19 %, so take it as 3 to 10 % and not closer.

With `points=4 touch=0.005` in the new code the step takes 1 to 3 % more than before: the price of the room for 7 points
alone.

---

### The pit crept under AVBD's friction

Pits of random hulls never came to rest under AVBD's friction per manifold. Friction per point let them.

The cause: the warm start carries 86 % of a force to the next step, and friction only wins the rest back by the
bodies moving. That is harmless if the move is remembered and pulled back. The slide was, but only while the pair's anchors
stayed within 1 cm of the friction centre, which in a pit they often don't. The twist and the roll weren't at all, so
they crept for as long as they carried a load.

Now a pair remembers how far it has slid, twisted and rolled since its friction last gave way (`slip_memory`, on by
default; `noslipmemory` turns it off). All three are needed: any one
alone leaves a third of the creep or more. The hulls
that moved, of 4800 in 100 pits, during the ten seconds from 38 s; lower is better:

| pits | friction | over 1 mm | over 10 mm |
|---|---|---:|---:|
| random hulls | AVBD, before | 2297 | 168 |
| random hulls | AVBD, with slip memory | 235 | 40 |
| random hulls | AVBD, per point | 71 | 7 |
| random hulls | soft step, 22 substeps | 15 | 3 |
| uneven boxes | AVBD, before | 1274 | 112 |
| uneven boxes | AVBD, with slip memory | 97 | 21 |
| uneven boxes | AVBD, per point | 126 | 24 |

What is left is a few hulls that still find a way down: 12 of the 40 are in one pit, and 83 pits have none. The count
goes up and down with any change; per point it is 20, not 7, if AVBD never stops early.

Stacks stand as high as before, slides, spins and rolling balls change by less than 0.5 %, and the time of a step
doesn't change measurably.

---

### Hulls from 5 cm to 200 m

2026-12-23, `sizes size=X`: every length of the scenes times X, gravity and the solvers' settings as they are, and the
times longer by the root of X. The cap manifold with its defaults.

Large hulls rest as well as those of 1 m. Stacks of 5 and rows of 8, 10 sets each, soft step and AVBD: how far the worst
body moved, mm per metre of size, the mean of the sets, lower is better:

| scene | 1 m | 5 m | 25 m | 100 m | 200 m |
|---|---:|---:|---:|---:|---:|
| stack, noisy | 0.0, 0.2 | 0.0, 0.0 | 0.4, 0.2 | 0.5, 0.7 | 0.6, 1.4 |
| stack, 4 mm per metre | 0.5, 2.0 | 1.7, 2.1 | 0.9, 5.9 | 0.3, 1.4 | 0.1, 0.5 |
| row, 4 mm per metre | 1.3, 0.2 | 0.4, 0.2 | 0.6, 0.5 | 0.3, 0.2 | 0.1, 0.1 |

Overlaps hardly grow with the size: at 200 m 5 mm in the stacks and 8 in the pit with the soft step, 1.5 at most with AVBD.

Grown stacks get taller with size, but for AVBD's noisy ones, which stand highest at 25 m. Boxes that stood, the mean of
10 stacks of at most 60, soft step and AVBD, higher is better:

| boxes | 1 m | 5 m | 25 m | 100 m | 200 m |
|---|---:|---:|---:|---:|---:|
| noisy | 19.1, 34.9 | 26.6, 57.7 | 42.6, 59.9 | 59.8, 47.3 | 60.0, 53.8 |
| 4 mm per metre | 16.3, 18.1 | 20.1, 20.3 | 25.2, 23.0 | 28.8, 27.0 | 30.5, 30.3 |

In a pit large hulls cost less than small ones. 20 hulls of 1 m on a box of 100 m cost a little more at rest than on one
of 1 m, which most of them fall off. us per step on pinned cores, the mean of 6 sets, 1 m -> 100 m, lower is better:

| scene | solver | contacts, at rest | contacts, landing | solver |
|---|---|---:|---:|---:|
| pit of 48 | soft step | 70 -> 65 | 188 -> 111 | 51 -> 33 |
| pit of 48 | AVBD | 187 -> 119 | 259 -> 169 | 102 -> 80 |
| small on a large | soft step | 7 -> 12 | 29 -> 15 | 13 -> 12 |
| small on a large | AVBD | 7 -> 15 | 18 -> 19 | 21 -> 30 |

Hulls of 0.05 and 0.2 m do about as well as on the cap before the face, the carrying points and the lower touching limit
(`rough=0 points=4 touch=0.005`). Sets of 20 in which a body moved more than 1 % of its size, before -> now, lower is
better:

| scene | soft step, 0.2 m | AVBD, 0.2 m | soft step, 0.05 m | AVBD, 0.05 m |
|---|---:|---:|---:|---:|
| stack, noisy | 1 -> 6 | 0 -> 0 | 13 -> 18 | 3 -> 4 |
| stack, 4 mm per metre | 12 -> 4 | 3 -> 0 | 17 -> 13 | 18 -> 17 |
| row, 4 mm per metre | 4 -> 1 | 0 -> 0 | 3 -> 0 | 0 -> 0 |

The noisy stacks lose from `touch_tilt` 0.003 instead of 0.005. A floor under the touching gap, a tenth of the contact
margin, saves them, but AVBD's uneven stacks of 0.2 m then move in 12 sets of 40 instead of none, so it is left out.

The turn up to which a pair keeps its points (`stillangle`) moves a hull's edge further the larger the hull is. Scaling it
down with the size changes nothing: a real tilt moves the centre too, and that ends the reuse.

---

### Small hulls on a large one

`sizescene=22` drops 20 hulls of 1 m on a box of X m. Under AVBD the large box trembled, and carried the small ones along.
The stiffness was the reason: each body's was shared equally among its neighbours, so 20 small hulls took most of the
large box's stiffness from the ground, which carries it. Now a neighbour lighter than the body counts only as much as it
weighs beside it (`perside=6`, the default; `perside=3` is the equal share). A separate test on a box of 5, 25 and 100 m, with 5
sets of small hulls, in the 20 s after they have settled, equal share -> by mass, lower is better:

| box | speed of the box, mm/s | mean speed of the small, mm/s | furthest a small one moved, mm |
|---|---:|---:|---:|
| 5 m | 11.1 -> 0.01 | 1.0 to 9.3 -> 0.02 to 0.5 | 570 -> 48 |
| 25 m | 12.4 -> 0.05 | 11 to 14 -> 0.07 to 0.5 | 111 -> 34 |
| 100 m | 12.7 -> 0.02 | 11 to 15 -> 0.02 to 0.6 | 103 -> 33 |

The range is over the five kinds of hull. More iterations without the early stop help too, but cost more.

Where all bodies weigh about the same, little changes: the stack, pyramid, rows, chains and the light box under a heavy
one are the same to the last digit shown, and grown stacks within one box. In 160 pits of 48 hulls the worst one moves
275 +- 25 mm in 10 s with the equal share and 308 +- 23 by mass, no clear difference. The tables of pits above were made
with the equal share.

With small hulls under the large one too (`sizescene=23`) the soft step presses the ones beneath 330 mm into it from 25 m up:
its known limit when a heavy body rests on light ones. AVBD keeps the overlap under 5 mm.

---

### Hits, and a heavy link on a light one

A chain whose end weighs 20 times a link swings into a stack of 5 boxes. Under AVBD the stack was left standing at the
page's start, at every level and at 960 Hz. It wasn't friction: too little of the hit reached the boxes.

A contact's two sides have a stiffness each, and until the iterations converge the stiffer side is pushed harder than
the other. Sharing by mass gave the heavy end's joint to its light link 5% of the end's stiffness and the contact 95%, so
the end was stopped without the box being pushed as much. Starting the normals stiffer (`knormal=10`) made it matter more.

Now a neighbour on a joint counts whole, and a pair that hits, closing at more than 0.5 m/s (`impact=`), takes the equal
share in that step. Both are needed.

| run | before | now | soft step at the same level |
|---|---:|---:|---:|
| middle | 3.0 | 3.8 | 3.6 |
| high | 2.8 | 3.3 | 3.7 |
| fine, 960 Hz | 2.8 | 3.2 | 3.8 |

Legend: how many of the 5 boxes fall, the mean of 24 starts a little apart; closer to the soft step is better, and
AVBD with 60 iterations at 960 Hz knocks boxes over from the page's start too.

At 960 Hz with its 10 iterations the stack still stands from 4 of the 24 starts, so that run is no perfect guide for
hits. Large boxes under small hulls stay as calm as in the table above, and stacks, pyramids and slides are unchanged.

---

## How tall a stack stands

`tall` starts with the whole stack in place and watches it for 20 s. The boxes are 1 m cubes exactly on
top of each other (exact), the same up to 1 cm and 3 degrees off (placed), or the noisy box hulls, as far
off. How many of 10 still stand, by height in boxes (exact: the one there is), higher is better:

| boxes | solver, manifold | 10 | 15 | 20 | 25 | 30 | 35 | 40 | 200 |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| exact | soft, either | 1 | 1 | 0 | 0 | 0 | 0 | 0 | 0 |
| exact | AVBD, either | 1 | 1 | 1 | 1 | 1 | 1 | 1 | 1 |
| placed | soft, either | 10 | 10 | 0 | 0 | 0 | 0 | 0 | 0 |
| placed | AVBD, face | 10 | 10 | 10 | 10 | 10 | 10 | 0 | 0 |
| placed | AVBD, cap | 10 | 10 | 10 | 10 | 10 | 8 | 0 | 0 |
| noisy | soft, face | 1 | 0 | 0 | 0 | 0 | 0 | 0 | 0 |
| noisy | soft, cap | 10 | 5 | 0 | 0 | 0 | 0 | 0 | 0 |
| noisy | AVBD, face | 10 | 4 | 0 | 0 | 0 | 0 | 0 | 0 |
| noisy | AVBD, cap | 10 | 10 | 10 | 9 | 1 | 0 | 0 | 0 |

`grow` builds the stack instead: a box dropped from 3 cm above the one on top, 2 s to settle, and the
next, until the stack collapses. How many stood before the drop that ended it, the mean of 10 stacks and the
fewest to most (exact: the one there is), at most 150, higher is better:

| solver | exact: face | cap | placed: face | cap | noisy: face | cap |
|---|---:|---:|---:|---:|---:|---:|
| soft step | 20 | 19 | 18.8 (18-20) | 19.3 (18-21) | 11.0 (8-12) | 17.7 (16-19) |
| soft step, 16 substeps, stiffer | 48 | 47 | 43.6 (42-45) | 44.0 (43-46) | 15.8 (12-20) | 36.1 (34-39) |
| AVBD | 150 | 150 | 42.5 (41-44) | 42.5 (41-44) | 18.0 (15-21) | 34.6 (32-37) |

The second row is `hertzshare=0.125 substeps=16`: the contacts' frequency follows the substep rate. At the default
frequency 16 substeps don't make a stack taller. With 5 s between the boxes instead of 2 every stack
ends 10 to 20 % lower, so a stack near its limit sways slowly over rather than being knocked down.

For exact and placed boxes the manifolds are alike, and the solver sets the height. For uneven sides
the manifold matters as much as the solver: the cap's stacks grow 1.6 to 2.3 times as high. An exact
stack under AVBD stands at any height, as nothing in it ever points sideways, so it says little.

### Stack height for the same time

The page's three levels of cost, on the cap manifold (`levels`), both solvers with 4 lanes. Boxes that stood, the mean of
10 stacks and the fewest to most, higher is better; and the whole step's us, contacts too, while a stack had at most 10
boxes, lower is better:

| run | placed | noisy | us, placed | us, noisy |
|---|---:|---:|---:|---:|
| low: soft step, 8 substeps | 28.5 (28-30) | 24.5 (23-26) | 3.5 | 5.7 |
| middle: soft step, 22 | 52.9 (51-55) | 44.5 (41-49) | 7.2 | 10.2 |
| middle: AVBD, up to 6 | 49.5 (47-53) | 40.6 (38-45) | 5.6 | 7.3 |
| high: soft step, 32 | 66.4 (63-70) | 56.5 (52-60) | 9.7 | 13.8 |
| high: AVBD, up to 17 | 57.1 (54-61) | 49.3 (46-53) | 8.3 | 10.7 |

The soft step stacks 7 to 10% higher at the middle level and about 15% higher at the high one. The levels are matched
in the mixed scene; on so small a stack AVBD is 14 to 28% cheaper, as it gives the soft step's lanes little to do.

The same stacks on the face manifold, boxes that stood, higher is better:

| run | placed | noisy |
|---|---:|---:|
| low: soft step | 28.5 (28-30) | 15.8 (12-19) |
| middle: soft step | 52.9 (51-55) | 15.8 (12-21) |
| middle: AVBD | 49.5 (47-53) | 20.4 (17-24) |
| high: soft step | 66.4 (63-70) | 14.3 (11-18) |
| high: AVBD | 57.5 (54-62) | 21.1 (17-24) |

Flat boxes stand as high on either manifold, so there the solver's stiffness sets the height. Noisy ones on the face
manifold stop at 14 to 21 whatever the budget, so there the contact points do, and AVBD copes better with them. On the cap
manifold the noisy boxes are held about as well as flat ones, and the order is that of the flat boxes again.

The soft step's height is set by how stiff its contact springs are, not by how many steps it takes. Boxes that
stood, at most 60, the mean of 4 stacks, higher is better:

| soft step | placed | noisy |
|---|---:|---:|
| 60 Hz, 4 substeps, springs of 30 Hz | 19.5 | 17.5 |
| 960 Hz, 4 substeps, springs of 30 Hz (the page's fine run) | 20.0 | 17.8 |
| 960 Hz, 4 substeps, springs of 480 Hz (`hertzshare=0.125`) | 60 | 60 |

So the page's fine soft step is no guide to how high a stack should stand; its fine AVBD, which also reaches 60,
is. Springs can be no stiffer than about an eighth of the substep rate, so at 60 Hz the soft step has to buy
stiffness with substeps.

Neither's cost runs away with the height. At 24 boxes, with 12 substeps, the soft step takes 33 us per step on
placed boxes, and AVBD 29.

---

## AVBD

AVBD as the paper and its 3D demo give it, in `avbd.h` beside the soft step (solver plan, step
3). One implicit Euler step per frame, no substeps, 10 iterations when this was written (4 now, "The same time"). Each iteration sweeps the
bodies: each takes one Newton step on its 6x6 system, the inertial term pulling it towards its
predicted pose and each row touching it adding its stiffness and force. The rows' multipliers and
stiffnesses are then updated in a dual pass over all rows. Bodies are coloured greedily so that no
two of one colour share a row, and swept colour by colour on one thread, the order a parallel
sweep would take. Velocities come from the change of pose.

```
contact point   3 rows: the normal (pushes only), two tangents held to the cone mu |lambda_n|
ball joint      3 rows: the anchors' difference along x, y and z, evaluated at the current poses
hinge           the ball's 3 rows, plus 2 keeping the axes aligned and 1 limit row (pushes only)
spring          the ball's 3 rows with k = m w^2 + d / h fixed, lambda = -d C0 / h, no ramp
body solve      (M/h^2 + sum k J J^T + G) dx = -(M/h^2 (x - y) + sum f J),  6x6 LDL^T in fp64
dual pass       lambda <- clamp(k C + lambda),  k <- k + beta |C| while inside the bounds
next step       lambda <- alpha gamma lambda,   k <- max(gamma k, k_start)
```

Contacts are linearised once per step from its start: each point's anchors are fixed in the
bodies' frames, and its rows are the value at the start plus the Jacobian times the bodies' moves
since. A point whose friction stayed inside the cone keeps its anchors into the next step, so the
tangents pull it back (the paper's static friction). The ball joint's G is the diagonal of column
norms of its second derivative times the force (the paper's Eq. 17); the contacts have none. The
initial guess is VBD's adaptive one, the predicted pose with gravity scaled by how much of it the
body felt last step.

Two choices differ from the paper's text. Alpha, the share of the error at the step's start left
for later steps, is applied to overlaps only: a speculative gap is kept whole, so a point acts
only once its gap closes. Taken whole as the demo does, alpha 0.95 would treat a 2 cm gap as 1 mm
and stop bodies short. And a new point's two anchors sit over the midpoint of the manifold's
points, so it starts with no tangent offset.

---

### The parameters

The paper's set (ramp beta 10, alpha 0.95) and the demo's (beta 1e5, alpha 0.99, stiffness from 1
to 1e10) are numbers without units, made for the demos' bodies of about 1 kg. Here, with boxes of
1000 kg, the paper's lets everything fall through the ground and the demo's sinks the stack 157 mm.

The derived set scales the stiffness to the bodies' inertia. Each row keeps one multiplier (the
force is equal and opposite), but each side of it has its own stiffness, scaled by that body's
effective mass along the row over h^2, divided by how many rows the body has:

```
s_side  = m_eff,side / h^2 / rows of that body
k_start = 1 s_side      ramp = 1000 s_side per metre of error      cap = 1e6 s_side
alpha 0.95, gamma 0.99; the dual pass grows lambda by the smaller side's k C
```

So a heavy body sees a stiffness in its own units, and a body shared by many rows gives each a
share. At first the stiffness was one per row, from the row's effective mass (both bodies
together); that held the mass ratios but not the pyramid (below), and per side became the default
on 2026-12-21. The ramp and alpha were tuned on the stack and the mass ratios with the stiffness
per row; they are kept for per side.

| parameters | stack mm | pyramid mm | chain gap mm | chain energy % | 1:1000 drift mm | 1:1000 overlap mm | colours | pyramid ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| paper (beta 10, alpha 0.95) | 697746 | 699663 | 8313.73 | 665.2 | 705340 | 0.00 | 4 | 1.174 |
| demo (beta 1e5, alpha 0.99) | 156.806 | 265182 | 173.81 | -48.1 | 78.573 | 645.19 | 13 | 0.675 |
| derived (per side, ramp 1000, alpha 0.95) | 0.004 | 0.992 | 4.69 | -68.0 | 0.166 | 2.01 | 4 | 1.497 |
| derived, alpha 0.99 | 2.229 | 10.482 | 8.10 | -79.9 | 0.473 | 9.33 | 4 | 1.497 |
| derived, post stabilised | 1.540 | 16.433 | 6.21 | -82.2 | 0.014 | 0.09 | 4 | 1.644 |
| derived, stiffness per row | 0.008 | 7.183 | 8.25 | -26.3 | 0.016 | 1.91 | 4 | 1.656 |
| derived, per side by mass (no row count) | 0.022 | 14.871 | 3.84 | -60.5 | 0.077 | 0.96 | 4 | 1.731 |
| derived, ramp 10 | 2.097 | 17.224 | 43.48 | -52.6 | 1.628 | 20.10 | 4 | 1.551 |

Legend: AVBD at 10 iterations on the face manifold with speculative contacts. Stack and pyramid:
the top box's drift over 10 s, in mm; chain: the worst gap between joined anchors at 1:100, in mm,
and its energy change as a share of its starting potential energy; 1:1000: the light box's drift
and the boxes' overlap, in mm. Lower is better, energy nearer 0. Colours: the most a pyramid step
needed. ms: solver time per step in the pyramid, lower is better. A pyramid that vibrates (alpha
0.99, per row, ramp 10) moves by millimetres with the order of the sums, so its exact figure
changes with any change to the code.

Post stabilisation (solve with alpha 1, then one pass with alpha 0 that moves the bodies but not
their velocities) lands a box exactly at the slop in slop mode, but holds the stack and the
pyramid less well than alpha 0.95.

---

### The pyramid: why the stiffness is per side

With one stiffness per row, from the row's effective mass, the pyramid vibrated at 10 iterations
(its top moving 1.5 mm a frame) and sank 7 to 11 mm. The dual pass grows lambda by k C, and a box in
the pyramid shares its mass among several contacts, so once a row's stiffness passes a few times
its own m_eff / h^2 the multipliers overshoot. A cap near that fixed the pyramid but lost the mass
ratios, which need stiffness set by the heavy body, many times the light body's m_eff:

| stiffness per row, cap | stack mm | pyramid mm | chain 1:100 gap mm | 1:1000 overlap mm |
|---|---:|---:|---:|---:|
| 1 m_eff / h^2 | 0.009 | 0.084 | 505.85 | 321.29 |
| 3 m_eff / h^2 | 0.005 | 0.026 | 233.16 | 107.98 |
| 10 m_eff / h^2 | 0.004 | 0.238 | 45.13 | 31.88 |
| 1e6 m_eff / h^2 | 0.008 | 11.499 | 8.25 | 1.91 |

Legend: as the parameters table, 10 iterations; lower is better. Measured before the work cuts
below; the last row's pyramid is 7.2 mm after them.

Friction's anchors play no part (`nostick` changes nothing). A stiffness per side, by each body's
own mass and row count, serves both: the pyramid holds within 1 mm with no vibration (0.003 mm a
frame), and 1:1000 stays held. It costs elsewhere: the chain keeps less of its swing (68% lost at
1:100 against 26%), and the face manifold's hull stacks creep more (the prism stack 4.5 mm against
0.8). The row count is a rough first share (a box's points on the ground and on its neighbours
count the same) and is the next thing to refine (`perside=0` and `perside=1` give the other two).

| iterations | stack mm | pyramid mm | chain gap mm | chain energy % | 1:1000 drift mm | 1:1000 overlap mm | colours | pyramid ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 1 | 84.356 | 23497 | 32.83 | -84.1 | 0.555 | 6.62 | 12 | 0.119 |
| 2 | 8.593 | 48.240 | 14.82 | -75.9 | 0.395 | 4.65 | 4 | 0.385 |
| 4 | 1.497 | 13.646 | 9.00 | -74.4 | 0.272 | 3.25 | 4 | 0.707 |
| 10 | 0.004 | 0.992 | 4.69 | -68.0 | 0.166 | 2.01 | 4 | 1.522 |
| 20 | 0.072 | 0.026 | 2.43 | -54.3 | 0.110 | 1.36 | 4 | 2.922 |

Legend: the derived set, as the parameters table; lower is better. With the stiffness per row the
pyramid was 0.02 mm at 20 iterations and vibrated again at 40 (17.7 mm), the ramp growing per
iteration.

---

### Where the chain's energy goes

Ball joints do no work, so a chain of them should keep its energy, and the soft step does once
converged (64 substeps, frequencies scaled: under 1% lost at every mass ratio). Converged AVBD
(200 iterations) still loses 40% at 1:1 and 18% at 1:100. Two suspects were checked:

| AVBD, 200 iterations | chain 1:1 % | chain 1:100 % | chain 1:1000 % |
|---|---:|---:|---:|
| 1 step per frame, alpha 0.95 | -39.5 | -17.7 | -22.4 |
| 2 steps | -34.1 | -11.0 | -3.6 |
| 4 steps | -31.8 | -8.6 | -5.6 |
| 8 steps | -27.5 | -7.0 | -4.9 |
| 1 step, alpha 0.99 | -39.5 | -17.4 | -17.3 |
| 1 step, alpha 1 | -39.6 | -17.2 | -15.3 |
| soft step, 64 substeps scaled | -0.4 | -0.5 | -0.2 |

Legend: the chain's energy change over 10 s as a share of its starting potential energy, nearer 0
is better (`avbdsteps=N`, `alpha=`).

Alpha, the error correction, changes nothing, and step 4's rotation handling (below) changes
nothing either, so the loss isn't in AVBD's rotations. The likelier cause is implicit Euler after
all, on the chain's fast modes: a whipping chain has modes far faster than 1 / h, which implicit
Euler damps almost wholly each step, so halving the step removes little until it gets below
them. A higher-order implicit step, BDF2, was the test, and it settled it: see "Joint trees by BDF2"
below, which is how chains step now.

---

### Free fall, a spin, a tumble and a landing

| solver, contacts | fall error mm | spin energy % | spin momentum % | tumble flips | tumble energy % | tumble momentum % | landing error mm | landing jitter mm |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| soft, speculative | 20.833 | -1.137 | 0.574 | 1 of 1 | -0.796 | 0.412 | -0.069 | 0.0000 |
| avbd, speculative | 83.333 | -4.419 | 2.238 | 1 of 1 | -3.126 | 1.629 | -0.000 | 0.0000 |
| soft, slop | 20.833 | -1.137 | 0.574 | 1 of 1 | -0.796 | 0.412 | -5.068 | 0.0000 |
| avbd, slop | 83.333 | -4.419 | 2.238 | 1 of 1 | -3.126 | 1.629 | -5.067 | 0.0011 |

Legend: fall: a box's drop over 1 s less g t^2 / 2, in mm. Spin: a 1 x 2 x 3 m box turning at 1
rad/s about each axis with no gravity, the change of its kinetic energy and angular momentum over
10 s, in %. Tumble: the same box at 2 rad/s about its middle axis with 0.01 rad/s about the others,
how often its turn about that axis changes sign in 10 s against a fine RK4 solution of Euler's
equations, and its energy and momentum change, in %. Landing: a box dropped from 10 cm, its height
after 2 s less the resting height, in mm (the slop's 5 mm is expected in slop mode), and its
jitter. Closer to 0 is better.

AVBD's fall is implicit Euler's to the digit (g h^2 N (N + 1) / 2 over N steps), the soft step's
that of 4 substeps. AVBD's spin and tumble are with step 4's rotation handling (below); before it
the spin lost 11% of its energy with its momentum 55% off, and the tumble never flipped.

---

### Side by side

As step 3 left AVBD; step 4's summary below has the same table at its defaults.

| scene | soft, face | avbd, face | soft, cap | avbd, cap |
|---|---:|---:|---:|---:|
| stack, top drift mm | 1.962 | 0.004 | 1.651 | 0.004 |
| pyramid, top drift mm | 5.278 | 0.992 | 0.447 | 1.297 |
| pyramid, top jitter mm | 0.0341 | 0.0020 | 0.0094 | 0.0113 |
| noisy box stack, drift mm | 4.293 | 2.457 | 0.000 | 0.047 |
| prism stack, drift mm | 0.001 | 4.463 | 0.000 | 0.050 |
| hull rows, worst drift mm | 2.385 | 0.007 | 0.590 | 0.056 |
| chain 1:1, worst gap mm | 58.48 | 5.84 | 58.48 | 5.84 |
| chain 1:100, worst gap mm | 72.04 | 4.69 | 72.04 | 4.69 |
| chain 1:1000, worst gap mm | 3761.49 | 5.06 | 3761.49 | 5.06 |
| chain 1:1, energy % | -24.05 | -55.04 | -24.05 | -55.04 |
| 1:100, overlap between mm | 28.21 | 1.52 | 28.15 | 1.52 |
| 1:1000, light drift mm | 674.273 | 0.166 | 1129.257 | 0.166 |
| 1:1000, overlap between mm | 0.00 | 2.01 | 0.00 | 2.01 |
| slope, mu 0.9 tan 30, off mm | 26.8 | 1.4 | 25.9 | 1.4 |
| slope, mu 1.1 tan 30, slid mm | 0.4 | 0.0 | 0.4 | 0.0 |
| drop, ball, bounce off mm | 17.0 | 0.7 | 17.0 | 0.7 |
| pyramid, solver ms | 0.528 | 1.521 | 0.540 | 1.574 |

Legend: speculative contacts, AVBD's derived set at 10 iterations. Drift, jitter, gaps, overlaps
and offs in mm, lower is better (an overlap of 0 at 1:1000 means the heavy box went through or
fell off); chain energy as a share of the starting potential energy, nearer 0 is better; solver
time in ms per step, lower is better. The full tables are in the program's output.

| scene | soft, face | avbd, face | soft, cap | avbd, cap |
|---|---:|---:|---:|---:|
| stack, top drift mm | 1.156 | 0.442 | 3.142 | 0.173 |
| pyramid, top drift mm | 3.092 | 1.444 | 0.823 | 0.466 |
| noisy box stack, drift mm | 3.597 | 6.443 | 0.000 | 0.095 |
| prism stack, drift mm | 3.340 | 1.013 | 0.000 | 0.053 |
| hull rows, worst drift mm | 2.355 | 0.085 | 6.312 | 1.596 |
| 1:100, light drift mm | 0.042 | 0.102 | 225.338 | 0.102 |
| 1:1000, light drift mm | 244.088 | 0.161 | 741.628 | 0.161 |
| slope, mu 0.9 tan 30, off mm | 53.3 | 1.4 | 47.9 | 1.4 |

Legend: the same in slop mode.

AVBD holds what the soft step can't: the mass ratios, in contacts and in the chain, and it
follows the friction law 15 to 35 times as closely. The 10-box stack stands still, and the
pyramid holds within 1.5 mm, more than the cap manifold's soft step in speculative mode (0.45 mm)
and less in slop mode. It damps the chain's swing to half its energy at 10 iterations, and bounces
since step 4 gave it restitution. On the face manifold its hull stacks creep (the
prism 4.5 mm, the noisy boxes 2.5 to 6.4 mm); on the cap they stay within 0.1 mm.

At these settings AVBD costs about 3 times the soft step's solver time (single-threaded, 10
iterations of a 6x6 solve per body against 4 substeps of scalar rows), 1.5 ms for the 210-box
pyramid.

---

### The work cuts

The soft step is Box3D's, with its precomputed rows. AVBD was first written straight from the
paper, and repeated work the soft step doesn't, so to compare them at the same cost it got the
plain cuts, none changing what it computes:

- a contact row's angular Jacobians once per step (its anchors and normal are fixed through the
  step), not at each evaluation;
- each body's displacement from the step's start kept as it moves, so a contact row's value is
  a few dot products, not two quaternion products per body at each evaluation;
- the 6x6 system's lower triangle only, all the LDL^T reads (21 entries, not 36), and a ball
  row's world arms reused for its Hessian diagonal;
- a body with no rows set to its predicted pose once, not swept every iteration.

| scene, 10 iterations | before | after | speedup |
|---|---:|---:|---:|
| pyramid, solver ms per step | 2.72 | 1.52 | 1.8 |
| 1 iteration, pyramid ms | 0.146 | 0.119 | 1.2 |
| 20 iterations, pyramid ms | 5.35 | 2.92 | 1.8 |

Legend: AVBD's solver time per step in the 210-box pyramid, in ms, lower is better; speedup =
before / after, above 1 is faster. The results are the same but for the last digits (the sums
run in another order), which move the pyramids that vibrate or fall.

One AVBD iteration now costs about 1.2 soft substeps, against 2 before. What's left is the 6x6
assembly and solve themselves; SIMD and threads are step 5's.

---

### The soft step and AVBD at the same cost

Each solver gets x seconds of solver time per simulated second, scene by scene (x = 0.1: 10 s
simulated in 1 s of solver time). Its count, the soft step's substeps or AVBD's iterations, is
found from its measured cost in that scene, so a small scene gets many and the pyramid few
(`fair`, or `budget=x` for one x). The contact search, the same for both, is not counted.

The soft step runs twice. "30 Hz" is its frequencies as Box3D sets them: contacts at 30 Hz and
joints at 60 Hz, capped at 1/8 and 1/4 of the substep rate, which is those values at 4 substeps of
a 60 Hz step. "Scaled" keeps those shares of the substep rate whatever the substeps (contacts at
1/8 of it, joints at 1/4; `hertzshare=0.125`), so each substep is as stiff as one of 4.

| x | solver | stack mm | n | pyramid mm | n | chain gap mm | chain energy % | n | 1:1000 overlap mm | 1:1000 drift mm | n | x got |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.01 | soft, 30 Hz | 0.312 | 80 | 29452 | 1 | 52.29 | -8.9 | 80 | 0.00 | 557.590 | 394 | 0.009 |
| 0.01 | soft, scaled | 0.000 | 74 | 29452 | 1 | 0.67 | -0.2 | 88 | 0.03 | 0.000 | 379 | 0.009 |
| 0.01 | avbd | 0.000 | 61 | 43998 | 1 | 0.49 | -7.2 | 49 | 0.00 | 0.000 | 295 | 0.012 |
| 0.03 | soft, 30 Hz | 3.866 | 231 | 5.278 | 4 | 46.52 | -12.3 | 259 | 290.39 | 44.102 | 1166 | 0.030 |
| 0.03 | soft, scaled | 0.000 | 242 | 5.278 | 4 | 0.07 | -0.0 | 276 | 0.00 | 0.000 | 1185 | 0.031 |
| 0.03 | avbd | 0.000 | 200 | 2.029 | 2 | 0.33 | -23.1 | 142 | 0.00 | 0.000 | 1148 | 0.032 |
| 0.1 | soft, 30 Hz | 13.040 | 808 | 8.704 | 14 | 39.69 | -16.3 | 820 | 271.38 | 34.239 | 2000 | 0.088 |
| 0.1 | soft, scaled | 0.000 | 785 | 0.055 | 14 | 0.01 | 0.0 | 904 | 0.00 | 0.000 | 2000 | 0.089 |
| 0.1 | avbd | 0.000 | 672 | 0.084 | 9 | 0.04 | -18.1 | 443 | 0.00 | 0.000 | 2000 | 0.089 |
| 0.3 | soft, 30 Hz | 15.029 | 2000 | 7.185 | 41 | 27.77 | -14.6 | 2000 | 271.38 | 34.239 | 2000 | 0.204 |
| 0.3 | soft, scaled | 0.000 | 2000 | 0.000 | 41 | 0.00 | 0.0 | 2000 | 0.00 | 0.000 | 2000 | 0.204 |
| 0.3 | avbd | 0.000 | 1834 | 0.017 | 26 | 0.00 | -18.1 | 1462 | 0.00 | 0.000 | 2000 | 0.228 |

Legend: x in seconds of solver time per simulated second; the measures as in the parameters
table, in mm and %, lower is better (energy nearer 0); n the substeps or iterations used (capped
at 2000); x got the solver time actually spent per simulated second, averaged over the scenes.
Face manifold, speculative contacts; AVBD with the work cuts above and step 4's defaults (rerun
after step 4). The counts come from timings, so they vary from run to run, which matters where a
solver is near its least count: AVBD's pyramid at x = 0.03 got 1 or 2 iterations before the cuts,
3 after them, and 2 since step 4 made an iteration dearer (friction and rolling rows, the
projection), where it now holds (2.0 mm).

One AVBD iteration costs about 1.2 soft substeps. With its frequencies fixed at 30 Hz the soft
step gets worse with more substeps: the stack 15 mm at 2000, 1:1000 lost. That isn't rounding
(fp64 over a million substeps is about a nanometre) but the soft contact converging to what it
models, a 30 Hz spring with damping ratio 10, scaled by the contact's effective mass. Such a
spring sags weight / (m_eff omega^2) under load, about 0.28 mm per box: 0.276 mm times 1 + 2 + ...
+ 10 boxes is 15.2 mm for the stack, and 1000 times it is 276 mm for 1:1000, against 15.0 and 271
measured. At 4 substeps the relax pass and the springs' slow convergence keep the stack stiffer
than its springs.

Scaled with the substep rate, the soft step uses its extra substeps for convergence instead, and
at the same cost the two are close: both hold the stack still and 1:1000 at a few hundred passes.
The soft step keeps the chain's energy (AVBD loses 18 to 23%) and holds its gaps closer at 0.03
and 0.1. The pyramid is now close: the soft step 0.055 mm at x = 0.1 against AVBD's 0.084 (0.7
before step 4), AVBD 2.0 mm at x = 0.03 against 5.3, where its 2 iterations beat 4 substeps. At x =
0.01 AVBD holds the chain (0.49 mm against 0.67) and 1:1000 where the soft step at 30 Hz loses
it, and both drop the pyramid at one pass. Before AVBD's work cuts the scaled soft step won
everywhere. AVBD's mass-ratio lead holds only at the default budgets, where the soft step has 4
substeps. The share was chosen from a sweep at
x = 0.03 and 0.3: 1/32 and 1/16 lose the pyramid at 4 substeps, 1/4 and 1/2 blow up the chain;
1/8 is best in every scene.

| contact share of the substep rate | stack mm | pyramid mm | chain gap mm | chain energy % | 1:1000 drift mm |
|---|---:|---:|---:|---:|---:|
| 30 Hz (fixed) | 15.029 | 7.185 | 27.77 | -14.6 | 34.239 |
| 1/32 | 0.000 | 0.109 | 0.02 | -0.0 | 0.000 |
| 1/16 | 0.000 | 0.015 | 0.00 | -0.0 | 0.000 |
| 1/8 | 0.000 | 0.000 | 0.00 | 0.0 | 0.000 |
| 1/4 | 0.000 | 0.013 | 2.17 | 54865 | 2.239 |
| 1/2 | 0.082 | 139.497 | 1093.80 | 4.96e7 | 1064.547 |

Legend: the soft step at x = 0.3 (the pyramid at about 41 substeps, the rest at 2000), in mm and
%, lower is better (energy nearer 0). At x = 0.03 (the pyramid at 4 substeps) 1/32 and 1/16 let
the pyramid fall (27 m and 1.8 m); 1/8 is the 30 Hz default there.

---

## Step 4: the engine pieces on AVBD

Each piece is added alone and measured against AVBD as step 3 left it, then kept or dropped.

### Rotation: a gyroscopic term and exact rotation vectors

The soft step has Box3D's implicit gyroscopic step for bodies far from isotropic; AVBD had none,
and it differenced and stepped rotations by the paper's first-order forms (twice a quaternion's
vector part; a normalised q + h/2 w q). Two options, on by default since step 4: the predicted
angular velocity from the same gyroscopic step as the soft step (`gyro`, `nogyro`), and rotations
stepped by the exact exponential and differenced by the exact logarithm (`exact`, `noexact`).

| AVBD | spin energy % | spin momentum % | tumble flips | tumble energy % | tumble momentum % |
|---|---:|---:|---:|---:|---:|
| neither (step 3) | -11.111 | 55.441 | 0 of 1 | -14.286 | 7.419 |
| gyroscopic | -14.350 | 7.293 | 1 of 1 | -17.289 | 9.062 |
| exact | 0.000 | 46.146 | 0 of 1 | -0.000 | 0.317 |
| both (default) | -4.419 | 2.238 | 1 of 1 | -3.126 | 1.629 |
| soft step | -1.137 | 0.574 | 1 of 1 | -0.796 | 0.412 |

Legend: the basics table's spin and tumble, in % (nearer 0 is better) and flips against the RK4
reference.

The first-order forms lose angular speed each step: the step turns by 2 atan(w h / 2) and the
difference reads back 2 sin of half that, so w shrinks by about (w h)^2 / 8 per step, 1e-4 at 1.7
rad/s and 60 Hz, 6% of the speed over 600 steps and the spin's 11% of energy. The exact forms
remove it. Without the gyroscopic term the angular velocity stays fixed in the world while the
inertia turns, so the momentum is off and the tumble never flips; with it the tumble flips as
the reference does, and what is left (-4.4%) is the implicit gyroscopic step's own damping at
1/60 s, about four times the soft step's at four substeps. The chain doesn't change (see where the
chain's energy goes, above), and the two cost about 7% of AVBD's solver time in the pyramid (1.52 to
1.61 ms).

---

### Restitution

AVBD's velocities come from the change of pose, so a dropped body stopped dead. The soft step's
restitution pass (Box2D's) carries over after AVBD's solve: each contact point whose normal
velocity at the step's start approached faster than 1 m/s and whose normal multiplier pushed
gets impulses that set its normal velocity to minus the restitution times that approach. The
impulses start from the step's own normal impulse, -lambda h, and the total is held to push only;
two sweeps over the points. On by default (`restitution`, `norestitution`).

| solver, manifold, contacts | ball m | box m | ball off mm | box off mm |
|---|---:|---:|---:|---:|
| soft, face, speculative | 0.4830 | 0.4866 | 17.0 | 13.4 |
| avbd, face, speculative | 0.5007 | 0.4798 | 0.7 | 20.2 |
| soft, cap, speculative | 0.4830 | 0.5090 | 17.0 | 9.0 |
| avbd, cap, speculative | 0.5007 | 0.5016 | 0.7 | 1.6 |
| soft, face, slop | 0.4809 | 0.4837 | 19.1 | 16.3 |
| avbd, face, slop | 0.5004 | 0.4790 | 0.4 | 21.0 |
| soft, cap, slop | 0.4809 | 0.5064 | 19.1 | 6.4 |
| avbd, cap, slop | 0.5004 | 0.5012 | 0.4 | 1.2 |

Legend: the first bounce's height in m from a 2 m drop with restitution 0.5 (0.5 m ideal), and
how far off, in mm, lower is better. Before this AVBD's bounce was 0 everywhere.

AVBD bounces as closely as the soft step: the ball within 1 mm, which the soft step's substeps
miss by 17, and the box within 21 mm on the face manifold, as the soft step's 13 to 16. Nothing
else changes: resting and sliding contacts approach slower than the threshold.

---

### The push-out cap and static contacts last

The soft step caps how fast it pushes an overlap apart (3 m/s). A new scene, `overlap`, spawns a 1 m
box at rest overlapping the ground by 5, 20 or 50 cm:

| solver, manifold, contacts | depth m | out s | speed m/s | over mm |
|---|---:|---:|---:|---:|
| soft, face, speculative | 0.05 | 0.133 | 0.037 | 0.00 |
| avbd, face, speculative | 0.05 | 1.283 | 0.150 | 0.00 |
| soft, face, speculative | 0.20 | 0.183 | 0.168 | 0.00 |
| avbd, face, speculative | 0.20 | 1.733 | 0.600 | 0.00 |
| soft, face, speculative | 0.50 | 0.300 | 0.499 | 0.00 |
| avbd, face, speculative | 0.50 | 2.033 | 1.500 | 0.00 |
| soft, cap, speculative | 0.50 | 0.267 | 0.665 | 0.29 |
| avbd, cap, speculative | 0.50 | 2.033 | 1.500 | 0.00 |

Legend: out, the time until the overlap is under 1 mm, in s; speed, the fastest the box moved
up, in m/s; over, how far above its resting height it rose, in mm; lower is better for all. The
soft step's speed is its velocity after the relax pass, which drops the push's own velocity.
Slop mode is the same within 0.05 s and 0.05 m/s.

Neither pops. AVBD's alpha leaves 95% of an overlap for later steps, so it removes 5% per step
and moves at 3 times the depth per second, 1.5 m/s at 50 cm: the soft step's 3 m/s cap would only
act beyond 1 m of overlap, so it was not built (tried and dropped). The cost is speed: AVBD takes
1.3 s to clear 5 cm, the soft step 0.13 s.

Box2D solves contacts with static bodies after the others so the ground has the last word. In
AVBD the order is the body sweep, so bodies touching a static body are now swept after all others,
still colour by colour (`staticslast`, `nostaticslast`; on by default):

| AVBD | prism stack, face, speculative | noisy boxes, face, slop | prism stack, face, slop | pyramid, face | pyramid, cap |
|---|---:|---:|---:|---:|---:|
| in colour order | 4.463 | 6.448 | 1.013 | 1.001 | 1.436 |
| statics last | 2.028 | 2.532 | 0.591 | 0.997 | 1.786 |

Legend: the watched body's drift over 10 s, in mm, lower is better; speculative contacts but
where slop is named.

The face manifold's hull stacks creep half as much or less; the pyramid moves within the range a
change in the order of its sums gives (1.0 to 1.8 mm), and everything else is unchanged.

---

### Friction per manifold

AVBD had a friction cone per contact point. The soft step has Box3D's friction per manifold: two
tangent rows at the friction centre, bounded by mu times the points' summed normal force, and a
twist row about the normal, bounded by mu times each point's normal force by its distance from the
centre. AVBD now has the same as an option (`manifoldfriction`): each point keeps its normal row,
and one friction row per manifold carries the tangents and the twist, sticking at its centre's
anchors. Each body's stiffness is still divided among its point and joint rows only, so the
normals are as stiff as before (counting the friction row halved a lone point's stiffness and
cost the ball its bounce).

A new scene, `whirl`, spins a 1 m box on the ground about the vertical:

| solver, friction | 2 rad/s, mu 0.3 | 5, 0.3 | 10, 0.3 | 10, 0.6 |
|---|---:|---:|---:|---:|
| soft step, per manifold | 0.84 | 1.80 | 2.48 | 3.61 |
| AVBD, per point | 0.77 | 0.90 | 1.53 | 1.67 |
| AVBD, per manifold | 0.83 | 1.73 | 2.17 | 3.46 |

Legend: how far the box's turn before it stopped is off the law for friction at the face's four
corners, in degrees, lower is better; face manifold, speculative contacts. The turns are 9 to 225
degrees. All three stop within a step of the law's time and move under 0.2 mm sideways.

The rest, AVBD per point against per manifold:

| AVBD | per point | per manifold |
|---|---:|---:|
| stack drift mm | 0.004 | 0.004 |
| pyramid drift mm | 1.009 | 0.920 |
| slide at 10 m/s, mu 0.3, off mm | 94.3 | 80.3 |
| slope at mu 0.9, slid / law | 0.9986 | 0.9975 |
| prism stack, face, drift mm | 2.03 | 0.64 |
| prism stack, face, slop, drift mm | 0.59 | 3.25 |
| sphere row, cap, drift mm | 0.03 | 6.08 |
| cube cloud row, cap, drift mm | 0.05 | 2.23 |
| stack solver ms | 0.029 | 0.023 |
| pyramid solver ms | 1.81 | 1.31 |

Legend: drift over 10 s, in mm, lower is better; ms per step in the solver, lower is better;
speculative contacts but where slop is named; the slope row is the distance slid over the
law's, 1 is right.

| x | per point pyramid mm | n | per manifold pyramid mm | n |
|---:|---:|---:|---:|---:|
| 0.03 | 9.882 | 2 | 7.682 | 3 |
| 0.1 | 1.393 | 9 | 0.437 | 13 |
| 0.3 | 0.050 | 26 | 0.091 | 43 |

Legend: the same-cost pyramid, x seconds of solver time per simulated second; mm is the drift,
lower is better; n the iterations that fit.

Friction per manifold cuts AVBD's rows by a third and its time by 25 to 30%, and the pyramid at
the same cost is better at x 0.03 and 0.1. But the row of spheres and the cube clouds on the cap
manifold creep: their several cap points' cones also resisted rolling, which one friction row at
the centre does not. The soft step creeps there too (0.6 mm, 6.3 mm in slop mode), so it is the
model, not the port. It stays off by default; the per-side share (step 1.5) and a rolling term
are the places to look before switching it on.

---

### The per-side share, refined

The per-side stiffness divided each body's effective mass by its number of rows, so a box resting
on the ground with four points took a quarter of the stiffness of one resting on a single point.
Three alternatives (`perside=3` to `5`): the count of neighbouring bodies in place of rows; a
share weighted half by each row's multiplier from the last step and half by count; and the
effective mass along each row alone, with only the cap divided by the row count.

| AVBD, speculative | rows (2) | neighbours (3) | load (4) | cap only (5) |
|---|---:|---:|---:|---:|
| stack | 0.004 | 0.010 | 0.082 | 0.022 |
| pyramid | 1.009 | 0.887 | 0.626 | 20.5 |
| 1:1000, light box | 0.165 | 0.082 | 0.162 | 0.077 |
| chain 1:1, energy % | -55.0 | -55.0 | -51.9 | -59.2 |
| noisy box stack, face | 11.6 | 2.62 | 1.02 | 1.96 |
| prism stack, face | 2.03 | 0.052 | 2.92 | 0.096 |
| prism stack, face, slop | 0.59 | 0.042 | 3.42 | 2.06 |
| sphere row, cap | 0.028 | 0.430 | 0.013 | 0.430 |
| cube cloud row, cap, slop | 1.59 | 0.24 | 0.22 | 0.24 |

Legend: the watched body's drift over 10 s in mm (1:1000: the light box's), lower is better; the
chain row is its energy change in %, nearer 0 is better.

The neighbour count became the default: it holds the stack and the pyramid, halves the 1:1000
sag, and cuts the face hull stacks' creep 4 to 40 times. The chain is unchanged (each link has as
many neighbours as joints). The cap-only share loses the pyramid, and the load share the prism
stack. Two costs: the same-cost pyramid at x 0.03 fails at its 2 iterations (376 mm, from 9.9),
and the spun box on point friction turns too far, 17 degrees at 10 rad/s (from 1.5): four
points on one neighbour now each get the whole body's stiffness, and their cones stop the spin
later.

Since 2026-12-23 a lighter neighbour counts by its mass (`perside=6`): "Small hulls on a large one".

---

### Rolling resistance

Friction per manifold let the cap manifold's curved hulls creep, in both solvers. A rolling row
(`rolling=X`) holds the relative rotation across the normal, bounded by X times mu times the
points' normal forces by their distance from the friction centre (the twist's bound):

| rows on the cap manifold, friction per manifold | rolling 0 | 0.25 | 0.5 | 1 |
|---|---:|---:|---:|---:|
| soft, sphere row | 0.590 | 0.000 | 0.000 | 0.000 |
| AVBD, sphere row | 1.272 | 0.069 | 0.090 | 0.107 |
| soft, cube cloud row | 0.000 | 0.000 | 0.000 | 0.000 |
| AVBD, cube cloud row | 13.24 | 0.081 | 0.090 | 0.112 |

Legend: drift over 10 s in mm, lower is better; speculative contacts.

Both solvers then hold, so the creep was the model's missing rolling term; AVBD keeps about
0.1 mm of its own. On AVBD with friction per manifold and rolling 0.5, against its point friction,
the stack is unchanged, the pyramid 0.84 mm (0.89), the spun box 1.6 degrees off at 10 rad/s
(17.4), the slide 75 mm short at 10 m/s (95) and the sphere row 0.09 mm (0.43); the prism stack
creeps 0.26 mm (0.05). In the soft step, rolling fights the normals on flat faces, which already
hold tipping: its stack creeps 13.6 mm (2.0) and the cap manifold's 47.6 mm (1.7). It stays off in
the soft step; AVBD takes it by default (next section). A rolling ball on a single point is unaffected (its lever is 0); a sphere on the
cap manifold would roll slower.

The bound has changed since: a point's lever now counts for at most 5 cm ("Boxes tipping over an
edge" below). The tables here are from before that.

---

### AVBD's friction: per manifold with rolling, and rolling balls

AVBD now uses friction per manifold with rolling 0.5 by default. A new scene, `roll`, checks that
the rolling row does not brake real rolling: a ball of radius 0.5 m, a sphere (a point with a
radius) or a round ellipsoid, rolls down a slope of 20 degrees from rest for 2 s, and rolls along
the ground at 5 m/s for 4 s.

The scene found a fault in the per-manifold row as first built: while a pair stuck, the row moved
its arms to last step's anchors, which on a rolling ball have turned away from the contact, so
the tangent force torqued against the roll (4.2% short on the slope, 3% of the speed lost on the
ground, with or without rolling). The anchors are now kept, for the offset and the arms, only
while both are within 1 cm of this step's friction centre (`stickreach=`); a rolling ball's move
about 8 cm a step at 5 m/s and are released, a resting box keeps them.

| ball, solver, friction | slope off % | ground kept % | slip % |
|---|---:|---:|---:|
| soft step | 0.24 | 99.94 | 0.21 |
| AVBD, per point | 1.33 | 100.00 | 0.00 |
| AVBD, per manifold, anchors always kept | 4.24 | 96.99 | 0.00 |
| AVBD, per manifold, rolling 0.5, stick reach 1 cm | 0.83 | 100.00 | 0.00 |

Legend: slope off is the distance rolled against rolling without slipping, in %, lower is better;
kept is the speed after 4 s on the ground in % of the start, 100 is right; slip is the speed less
the spin times the radius in % of the speed, lower is better; face manifold, speculative
contacts. The sphere and the round ellipsoid give the same numbers: on flat ground the ellipsoid
also gets one point, so the rolling row (bounded by the points' spread) never acts on either.

Leaving rows whose bound is 0 out of the body solve was tried as well: it did nothing for the
roll once the anchors were released and let the cube clouds creep (0.4 to 16 mm in slop mode),
so it was dropped.

| AVBD | per point | per manifold, rolling 0.5 |
|---|---:|---:|
| stack drift mm | 0.010 | 0.010 |
| pyramid drift mm | 0.887 | 0.840 |
| spun box at 10 rad/s, mu 0.3, off deg | 17.37 | 1.55 |
| slide at 10 m/s, mu 0.3, off mm | 94.9 | 75.4 |
| noisy box stack, face, drift mm | 2.62 | 0.27 |
| prism stack, face, slop, drift mm | 0.04 | 0.31 |
| sphere row, cap, drift mm | 0.43 | 0.07 |
| cube cloud row, cap, slop, drift mm | 0.24 | 0.61 |
| slope at mu 0.9, slid / law | 1.003 | 1.007 |

Legend: drift over 10 s in mm, lower is better; speculative contacts but where slop is named; the
slope row is the distance slid over the law's, 1 is right.

The same-cost pyramid at x 0.1 is 1.48 mm with 9 iterations against 0.89 with 10: the rolling
rows take back the time friction per manifold saved.

---

### The hinge with limits

A hinge is a ball joint plus two rows that keep the bodies' hinge axes aligned (A's two
perpendiculars of the axis dotted with B's axis) and an optional limit on the angle about the
axis. The soft step solves them as Box3D's revolute joint does: the alignment rows soft at the
joint's frequency, the limit speculative while short of its bound and soft past it, its impulse
pushing only. In AVBD they are a row of three beside the ball's, re-evaluated at the current
rotations like the ball's; the third holds the bound nearer the step's start, pushing only, and its
multiplier is dropped when the side changes. With no limit its Jacobians are 0.

```
add_hinge( joints, world, a, b, point, axis, limit, lower, upper )   // angle 0 as they are now
hinge_angle( world, joint )                                          // radians about the axis
```

The scene `hinge` runs a bar of 1 m hinged at one end, released level, once swinging freely and
once into a stop at -60 degrees, and a door of four panels of 1 m by 2 m hinged in a row to a post
about vertical axes, each hinge held within +-45 degrees, its last panel pushed at 3 m/s, so gravity
loads the hinges across their axes.

| solver, scene | misaligned deg | past deg | gap mm | sag mm | energy % | end deg |
|---|---:|---:|---:|---:|---:|---:|
| soft, free pendulum | 0.000 | 0.000 | 0.58 | | -1.06 | |
| soft, pendulum on a stop | 0.000 | 0.015 | 4.44 | | | -60.01 |
| soft, door | 0.132 | 0.450 | 3.80 | 16.85 | | |
| AVBD, free pendulum | 0.000 | 0.000 | 0.00 | | -94.98 | |
| AVBD, pendulum on a stop | 0.000 | 0.000 | 0.03 | | | -60.00 |
| AVBD, door | 0.072 | 0.015 | 0.93 | 10.21 | | |

Legend: over 10 s, worst over the run. Misaligned is the largest angle between a hinge's two axes,
past how far an angle went beyond its limit, both in degrees; gap is the anchors' largest distance
and sag how far the door's free end dropped, in mm; lower is better for all four. Energy is the
free pendulum's change in % of the potential energy it can lose, 0 is right; end is the stopped
pendulum's angle at the end, -60 is right.

Both cores hold the axes and the limits. AVBD holds them tighter, as it holds the chain, and its
door sags less. Its free pendulum loses 95% of its energy, but that is the implicit Euler step, not
the hinge: the same bar on a ball joint loses the same, and more AVBD steps per frame lose less
(59% at 4, 32% at 10), as with the chain.

---

### Soft rows: springs

The plan's decision 0.8 gives each row a kind: hard rows (contacts, joints) ramp their stiffness
as before, soft rows are springs given in physical terms, a frequency and a damping ratio, which
the bodies' mass can overpower. The first soft row is a soft ball joint: a spring of rest length
0 between the two anchors.

```
add_spring( joints, world, a, b, point, hertz, zeta )
```

In the soft step it is the soft constraint at the spring's own frequency, solved in the biased
pass only. Solving it in the relax pass as well, as Box2D's spring joints do, doubled its damping:
the soft constraint is implicit Euler per substep, and twice per substep it lost twice as much.

In AVBD it is the ball's three rows with the stiffness fixed per axis at k = m w^2 (m the
effective mass there) plus the damping d = 2 z m w as an explicit term on the stretch's velocity,
(C - C0) / h with C0 the stretch at the step's start. That makes the row's stiffness k + d / h and
its multiplier -d C0 / h, both fixed over the step: no ramp, no dual update, nothing carried, and
no alpha, since the stretch is the spring's, not an error to spread.

A step by BDF2, which springs take now, has another velocity: h is 2h/3 there and C0 counts as moved
on by a third of the last step's change. Leaving that third out made the damping 1.5 times too strong
at any step length.

The scene `spring` hangs a ball from a static anchor at its centre by a spring and releases it at
rest there, so it drops and rings about g / w^2 below. It measures the period between upper peaks
and the decay of the peaks per period against the damped oscillator's laws.

| solver | hz | zeta | period / law | decay / law | rest mm |
|---|---:|---:|---:|---:|---:|
| soft | 1 | 0 | 1.0000 | 0.921 | (rings) |
| soft | 1 | 0.1 | 1.0024 | 0.921 | 0.18 |
| soft | 5 | 0.1 | 1.0103 | 0.660 | 0.00 |
| AVBD, implicit Euler | 1 | 0 | 1.0019 | 0.720 | (rings) |
| AVBD, implicit Euler | 1 | 0.1 | 1.0134 | 0.720 | 0.01 |
| AVBD, implicit Euler | 5 | 0.1 | 1.1289 | 0.207 | 0.00 |
| AVBD, BDF2 (default) | 1 | 0 | 1.0037 | 0.997 | (rings) |
| AVBD, BDF2 (default) | 1 | 0.1 | 1.0042 | 1.002 | 0.40 |

Legend: over 10 s at 60 Hz. Period is the time between upper peaks over the law's 2 pi / (w
sqrt(1 - z^2)), 1 is right; decay is the peaks' ratio per period over the law's exp(-z w T), 1 is
right, below 1 damps too much; rest is how far the ball ends from its rest height, in mm, lower is
better.

Both cores keep the frequency at 1 Hz, and by implicit Euler both add damping, exactly that method's: a
spring of w h per step keeps 1 / sqrt(1 + (w h)^2) of its swing, which over a period of 1 Hz is
0.92 at the soft step's substep of 1/240 s and 0.72 at AVBD's step of 1/60 s. At 5 Hz AVBD's period
is 13% long and the swing keeps a fifth of what it should per period. A spring needs a step well
under its period; AVBD's steps per frame (`avbdsteps=`) shorten it, as with its pendulum.

The chain of 20 links with joints of 30 Hz, critically damped, stretches as it should, since the
links' weight overpowers the springs: at most 86 mm per joint in the soft step, 53 mm in AVBD by
implicit Euler and 109 mm by BDF2, where AVBD at 960 Hz has 105 mm. With the last link 100 times as
heavy it is 270, 531 and 638 mm, and 738 mm at 960 Hz.

---

### Islands and sleep

The dynamic bodies joined by contact points or joints form islands, found each step by
union-find over the pairs, as Box2D builds its islands; static bodies join nothing, or the ground
would make one island of everything. A body is slow while its fastest point, its speed plus its
bound times its spin, stays under 0.05 m/s (Box2D's measure and threshold); an island whose bodies
have all been slow for 0.5 s sleeps.

Sleep sits outside both cores. A sleeping body is made static for them, its mass and inertia kept
aside and its velocities zeroed, and the cores skip every row between two bodies without mass,
so a sleeping island drops out of the solve whole. The contact search still finds a sleeping
island's points: they hold the island together, so a box landing on its top wakes every body in
it, and the matching keeps their carried impulses for the wake. Before each solve, every island
with an awake body wakes whole; after it, the slow times are counted and islands put to sleep.

```
sleep_options { enabled, speed = 0.05, time = 0.5 }   // off unless a scene turns it on
find_islands, wake_islands, sleep_islands               // sleep.h, called by step()
```

The scene `piles` has four piles of five boxes of 1 m, 4 m apart, and a box held asleep 1 m above
the first pile, woken at 2 s so it drops on it, over 10 s, run with and without sleep.

| solver, manifold, contacts | sleep s | hit pile woke | asleep again s | others woke | drift mm | from rest mm | without sleep mm | solver ms | without sleep ms |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| soft, face, speculative | 0.53 | yes | 3.37 | 0 | 0 | 5.62 | 5.93 | 0.002 | 0.019 |
| soft, cap, speculative | 0.53 | yes | 3.40 | 0 | 0 | 5.71 | 6.03 | 0.002 | 0.019 |
| avbd, face, speculative | 0.53 | yes | 3.30 | 0 | 0 | 0.50 | 0.27 | 0.005 | 0.057 |
| avbd, cap, speculative | 0.53 | yes | 3.30 | 0 | 0 | 0.50 | 0.27 | 0.005 | 0.059 |
| soft, face, slop | 0.72 | yes | 3.35 | 0 | 0 | 30.66 | 30.85 | 0.002 | 0.019 |
| avbd, face, slop | 0.58 | yes | 3.25 | 0 | 0 | 25.13 | 25.27 | 0.005 | 0.062 |
| avbd, cap, slop | 0.60 | yes | 3.22 | 0 | 0 | 26.52 | 25.27 | 0.005 | 0.058 |

Legend: sleep is when all four piles were first asleep, s; asleep again is when the hit pile slept
again after the hit (the drop lands at about 2.45 s), s; others woke counts the other piles'
bodies waking after they slept, 0 is right; drift is the furthest one of the other piles' top
boxes moved after it fell asleep, mm, 0 is right; from rest is the furthest one of the other piles'
top boxes ended from where it started, exactly at rest, with sleep and without, mm, lower is
better (in slop mode each contact sinks into its 5 mm of slop by design); solver ms is per step
with and without sleep, lower is better.

Both cores sleep the piles within 0.6 s, wake only the hit pile, and put it back to sleep about a
second after the hit. Asleep, nothing moves, and the solver time falls tenfold, though the contact
search still runs over the sleeping bodies, which a broad phase with sleeping proxies would
spare.

The run without sleep is no reference for where the piles should end: it includes the solvers'
creep. Against the exact rest, sleep cuts both ways. In the soft step it ends the piles nearer
rest (5.6 mm against 5.9), as it stops their creep. In AVBD it ends them further (0.50 mm against
0.27): the piles are still settling when they fall asleep at 0.53 s, and sleep freezes that
transient, which AVBD would have recovered from. Four AVBD steps per frame settle the piles
before they sleep (0.17 mm with sleep, 0.16 without), and so does a lower alpha in part (0.8:
0.14 against 0.08; 0.5: 0.07 against 0.04, though the hit pile in slop mode then takes until 6.2 s
to sleep again): the soft step's substeps and its full correction per substep settle it within the
half second, AVBD's one step correcting 5% of the error left does not. A longer time to sleep would
also trade some of the saving for settling first. Every other scene runs
without sleep and is unchanged.

---

### AVBD's alpha, split by job

AVBD's alpha did four jobs at once: the share of a contact's overlap left for later steps, the same
for a sticking point's slide and for a joint's or hinge's error, and the share of last step's
multipliers carried into this one (with gamma). Lowering it to 0.8 helped the resting scenes and
the chain but threw deep overlaps and weakened few-iteration stacks, so each job now has its own
value. Swept one at a time, each touched only its own scenes: joint 0.8 halved the chain's gap
and nothing else; friction lower than 0.95 only hurt the pyramids; contact and warm traded against
each other and interacted.

The carried share's best value rose with the iteration count, and swept over 1 to 40 iterations it
follows 1 - 1/iterations closely from 4 up (0.8 at 4, 0.9 at 10, 0.95 at 20, 0.98 at 40): few
iterations cannot rebuild a carried force gone stale, many can use more of it. So the warm share is
now the rule, and follows the iteration count wherever it is set, as in the same-cost table.

```
alpha: contact 0.9, friction 0.95, joint 0.8, warm 1 - 1/iterations     (was 0.95 for all four)
```

| AVBD | one alpha 0.95 | split |
|---|---:|---:|
| pyramid mm | 0.84 | 0.051 |
| pyramid, face, slop, mm | 2.18 | 0.49 |
| pyramid, cap, slop, mm | 1.22 | 0.36 |
| chain worst gap mm | 5.85 | 1.59 |
| 1:1000 overlap mm | 1.00 | 0.51 |
| cube cloud row, cap, slop, mm | 0.61 | 0.07 |
| piles from rest mm | 0.50 | 0.27 |
| stack at 2 iterations mm | 21.6 | 0.63 |
| pyramid at 4 iterations mm | 17.1 | 0.61 |
| same-cost pyramid at x 0.03 (2 iterations) mm | 172 | 1.86 |
| same-cost pyramid at x 0.1 mm | 0.84 | 0.08 |
| stack mm | 0.010 | 0.045 |
| noisy box stack, face, mm | 0.27 | 0.56 |
| door gap mm | 0.93 | 1.05 |
| box 0.5 m deep, overshoot mm | 0 | 82 |
| ball bounce off m | 0.0007 | 0.0041 |

Legend: drift over 10 s, gaps, overlaps and overshoot in mm, lower is better; the bounce is the
height reached less the expected 0.5 m, in m, lower is better; the slide, spin, roll and slope
scenes are unchanged.

The losses are small but for one: at contact 0.9 a box spawned 0.5 m deep is pushed out fast
enough to fly 82 mm. That is the overlap job, which a projection of overlaps before the solve (or
a cap on the push-out speed, as the soft step has) would take from alpha altogether. Joints would
still like a higher carried share at few iterations than the rule gives (the chain's gap at 2
iterations grows); a warm share of their own would be a fifth split. The alphas are shares per
step, so values tuned at 60 Hz may not carry to other step rates.

The section after this one takes the overlap job off alpha by a projection, which changes the
carried share again: contacts carry a fixed share there (0.95), and only joints keep the rule.
"Letting a pile rest" below settles it, and "Piles that lean" sets the contact alpha to 0.95.

---

### Overlaps projected apart before the step

The owner's idea: alpha does several jobs, and removing overlap is one a projection can do on its
own, before the solve, so alpha has less to correct. project.h moves bodies along their contacts'
normals by position only, after the contacts are found and before the step records its start, so
the move adds no velocity in AVBD (whose velocities come from the change of pose). The contacts'
points and distances move with their bodies, so the rows see the new gaps.

The order is levelled from the statics: each body's level is its distance in contacts from a
static body, contacts are taken from the lowest level up, and the upper body moves the whole
share, so a stack is pushed out from the ground up and nothing pushes down on its support. Bodies
at the same level, or in a group touching no static, share the move by inverse mass. Translation
only, one pass.

```
project_overlaps( world, contacts, keep, share, speed, h, scratch )   // project.h, from step()
move  = share * ( overlap - keep )        share 0.95, keep 0 by default (AVBD only)
speed: the body's normal velocity into the overlap less g t, t = min( d / |v|, h )
```

Three findings shaped it:

### A share below 1

Moving the whole overlap turned contacts into non-contacts, and in the soft step each frame's
lift along a slightly tilted normal walked the stack off sideways, which friction can't resist.
The owner's way from an earlier engine is to move only a share, so a contact stays a contact and
the solver still sees it. Swept from 0.2 to 1, small shares were worse than none on a deep spawn
(the solver's own push-out still ran at full strength on what was left), and 0.9 was the least
that left no overshoot.

---

### The speed gained inside the overlap

With projection the ball bounced higher than restitution allows. A ball falling 10 cm a frame
ends a frame 58 mm under the ground before its contact is found, and gains speed over those 58
mm; restitution returns 0.5 of that speed. Without projection it climbs from 58 mm down, so the
extra speed only pays back the extra depth. Lifted out by position, it kept the speed, which
showed as 10 mm too much bounce (0.25 of the 43 mm lifted). So the projection also takes back the
speed gravity added over the distance it moved, g times the time inside, at most a step. That
fixed the bounce, and it also steadied the pyramids, which had jumped between shares: the
projection had been adding energy everywhere, not just in bounces.

---

### The carried share with projection

Projecting every overlap, the pyramid fell at 2 to 4 iterations under the warm rule. Lower warm
shares made it worse; higher made it better, and a fixed 0.95 held from 2 iterations up. Without
projection, last step's contact force carries a surplus that was pushing the overlap out, and
carrying it whole pushed on after the overlap was gone, so few iterations wanted less of it; with
the overlap projected away the force is mostly the weight held, the right start at any count.
Joints had no projection then, so their force still carried the correction of their gaps, and with
0.95 the chain's gap grew from 1.59 to 2.95 mm. So joints and hinges got a warm share of their own
and keep the rule.

| AVBD | alphas split, warm rule | projected, warm 0.95, joints on the rule |
|---|---:|---:|
| stack mm | 0.045 | 0.005 |
| pyramid mm | 0.051 | 0.040 |
| pyramid, face, slop, mm | 0.49 | 0.014 |
| pyramid, cap, slop, mm | 0.36 | 0.093 |
| 1:1000 overlap mm | 0.51 | 0.00 |
| piles from rest mm | 0.27 | 0.026 |
| prism stack, face, slop, mm | 0.10 | 0.025 |
| noisy box stack, face, slop, mm | 2.1 | 0.50 |
| box 0.5 m deep, overshoot mm | 82 | 0 |
| stack at 1 iteration mm | 0.63 | 0.045 |
| chain worst gap mm | 1.59 | 1.59 |
| pyramid at 2 iterations mm | 1.86 | 2.03 |
| noisy box stack, face, mm | 0.56 | 1.25 |
| ball bounce off mm | 4.1 | 5.1 |

Legend: drift over 10 s, gaps, overlap and overshoot in mm, lower is better; the bounce is the
height reached less the expected 0.5 m, in mm, lower is better. The friction, roll, spin and slope
scenes are unchanged. The 1-iteration pyramid falls with or without projection.

A threshold (projecting only overlap past 2 or 5 mm) was robust at every iteration count without
the carried-share change, but left resting scenes as they were and is not continuous in the
overlap, so it was not taken; `projectkeep=` keeps it as an option.

The soft step has no projection: its soft contacts carry their load through the overlap (28 mm
under the box 100 times heavier), so taking it away takes the support away, and every share broke
its mass-ratio and stack scenes.

The 0.95 was judged on runs of 10 s. Over 30 s the pyramid works itself loose with it, so the default
was lowered: see "The pyramid over 30 s" and "Letting a pile rest".

---

### Step 4 in sum

Each piece was added alone, measured against AVBD as the step before left it, and kept, made an
option or dropped. Defaults are AVBD's unless the soft step is named.

| piece | verdict | default |
|---|---|---|
| gyroscopic term, exact rotation vectors | kept | on (`gyro`, `exact`) |
| restitution, as a pass after the solve | kept, both cores | on, threshold 1 m/s |
| push-out speed cap | dropped: alpha was slower than the cap | none; the projection took the job |
| static contacts last in the sweep | kept | on (`staticslast`) |
| friction per manifold | kept, with rolling | on (`manifoldfriction`) |
| per-side share by neighbours | kept | `perside=3` |
| rolling resistance | kept | 0.5 for AVBD, 0 for the soft step (its bound changed later) |
| hinge with limits | kept, both cores | when a scene adds one |
| springs as soft rows | kept, both cores | when a scene adds one |
| islands and sleep | kept, both cores | off unless a scene turns it on |
| alpha split by job | kept | contact 0.9 (0.95 later), friction 0.95, joint 0.8 |
| warm share by 1 - 1/iterations | kept for joints | contacts 0.95 with the projection (the rule up to 0.9 later) |
| overlaps projected apart | kept, AVBD only | share 0.95, no threshold |

The side-by-side table at step 4's defaults (step 3's is under "Side by side"), with one row added
for the deep overlap. AVBD's chains and rolling have changed since; the sections after this one have
their numbers.

| scene | soft, face | avbd, face | soft, cap | avbd, cap |
|---|---:|---:|---:|---:|
| stack, top drift mm | 1.962 | 0.005 | 1.651 | 0.005 |
| pyramid, top drift mm | 5.278 | 0.040 | 0.447 | 0.101 |
| pyramid, top jitter mm | 0.0341 | 0.0014 | 0.0094 | 0.0071 |
| noisy box stack, drift mm | 4.293 | 1.254 | 0.000 | 0.047 |
| prism stack, drift mm | 0.001 | 0.420 | 0.000 | 0.001 |
| hull rows, worst drift mm | 2.385 | 0.013 | 0.590 | 0.079 |
| chain 1:1, worst gap mm | 58.48 | 1.59 | 58.48 | 1.59 |
| chain 1:100, worst gap mm | 72.04 | 2.14 | 72.04 | 2.14 |
| chain 1:1000, worst gap mm | 3761.49 | 2.21 | 3761.49 | 2.21 |
| chain 1:1, energy % | -24.05 | -57.69 | -24.05 | -57.69 |
| 1:100, overlap between mm | 28.21 | 0.00 | 28.15 | 0.00 |
| 1:1000, light drift mm | 674.273 | 0.003 | 1129.257 | 0.003 |
| slope, mu 0.9 tan 30, off mm | 26.8 | 9.2 | 25.9 | 9.2 |
| drop, ball, bounce off mm | 17.0 | 5.1 | 17.0 | 5.1 |
| box 0.5 m deep, out s | 0.300 | 0.050 | 0.267 | 0.050 |
| pyramid, solver ms | 0.540 | 1.961 | 0.540 | 1.959 |

Legend: speculative contacts, AVBD at 10 iterations with step 4's defaults. Drift, jitter, gaps,
overlaps and offs in mm, lower is better; chain energy as a share of the starting potential
energy, nearer 0 is better; out, the time to clear a 0.5 m overlap, in s, lower is better; solver
time in ms per step, lower is better.

| scene | soft, face | avbd, face | soft, cap | avbd, cap |
|---|---:|---:|---:|---:|
| stack, top drift mm | 1.156 | 0.012 | 3.142 | 0.001 |
| pyramid, top drift mm | 3.092 | 0.014 | 0.823 | 0.093 |
| noisy box stack, drift mm | 3.597 | 0.503 | 0.000 | 0.100 |
| prism stack, drift mm | 3.340 | 0.025 | 0.000 | 0.133 |
| hull rows, worst drift mm | 2.355 | 0.014 | 6.312 | 0.081 |
| 1:100, light drift mm | 0.042 | 0.002 | 225.338 | 0.002 |
| 1:1000, light drift mm | 244.088 | 0.003 | 741.628 | 0.003 |
| slope, mu 0.9 tan 30, off mm | 53.3 | 13.0 | 47.9 | 12.4 |

Legend: the same in slop mode.

Against step 3's AVBD, the stack and the pyramids moved from 0.2 to 1.5 mm to 0.001 to 0.1 mm, the
face manifold's hull stacks from 1 to 6 mm to 0.03 to 1.3 mm, the chain's gaps from 5 to 6 mm to
1.6 to 2.2 mm, and a deep overlap clears in 0.05 s where it took 2 s. The costs: the chain loses
more of its swing (55% to 58%), the slope slides 0.9% too far where it slid 0.1%, and an iteration costs about a third more (1.5 to 2.0 ms in the pyramid). The soft
step's numbers are as they were: step 4 gave it restitution, the hinge, springs, sleep and
rolling as options, and no projection, which its soft contacts can't take.

---

## Chains, against their exact motion

Energy alone doesn't say whether a chain moves right, so `chain_truth.h` computes the exact motion:
the links' angles as the only unknowns, so no joint can open, stepped by RK4 at 256 steps per frame.
It is checked against results known from elsewhere: a bar's period agrees with the pendulum's law to
2e-12, energy and momentum hold to 3e-13, a hanging chain of 32 links swings at a rope's frequency
within 0.003%, and two equal branches move as one to 7e-15 rad.

A chain of ball joints is chaotic, so the error is only compared over the first 4 s.

| links | soft step | implicit Euler | with energy given back | default |
|---:|---:|---:|---:|---:|
| 1 | 0.24 | 23.80 | 1.67 | 0.24 |
| 2 | 0.29 | 28.10 | 10.95 | 1.61 |
| 5 | 0.67 | 21.09 | 5.67 | 1.71 |
| 10 | 0.59 | 10.14 | 3.88 | 0.72 |
| 20 | 0.50 | 10.52 | 3.09 | 0.32 |
| 20, the end 100 times heavier | 3.34 | 5.39 | 3.97 | 0.62 |

Legend: the links' average distance from the exact motion over 0 to 4 s, in % of the chain's length,
lower is better; equal links but where the end is heavier; started level.

| links | soft step | implicit Euler | with energy given back | default |
|---:|---:|---:|---:|---:|
| 1 | -0.22 / 0.59 | -95.47 / 0.00 | -6.96 / 0.00 | -0.17 / 0.06 |
| 2 | -2.86 / 5.42 | -55.24 / 0.12 | -0.22 / 0.52 | -0.10 / 0.44 |
| 5 | -57.53 / 24.2 | -61.35 / 1.35 | -0.05 / 3.64 | -10.52 / 0.75 |
| 10 | -50.45 / 26.9 | -59.32 / 1.31 | -0.02 / 2.92 | -0.02 / 1.69 |
| 20 | -24.05 / 58.5 | -57.69 / 1.59 | -0.01 / 6.93 | -0.01 / 3.21 |
| 20, the end 100 times heavier | -6.95 / 72.0 | -61.14 / 2.14 | -0.01 / 1.94 | -0.01 / 19.17 |

Legend: the energy's change over 10 s in % of what the chain can lose, nearer 0 is better / the worst
joint gap in mm, lower is better.

---

### Energy given back

Implicit Euler's loss can be measured each step, since only the integration loses energy in a free
chain, and given back by scaling the speeds. `restore=X` caps how much a step may give back, as a share of
the chain's kinetic energy; past 0.2 nothing visible changed. The energy then stays, but not where it was: the chain
swings on with the wrong motion, so this alone was not the answer.

A step by BDF2 gives all of it back, up to what the chain has ("Chains that hang nearly still"). When a chain cracks like a whip, its last link
goes from 6 to 19 rad/s within one step and the chain loses up to a quarter of its energy there, more
than the cap returned. The cap stays for the other steps: the first one from rest loses as much energy
as the chain has gained, and with all of it back the speed would be 1.4 times too high.

| links | capped at 0.2 | all given back |
|---|---:|---:|
| 2 | -0.1 / -0.1 | -0.1 / -0.1 |
| 5 | -18.7 / -55.2 | -0.04 / -0.04 |
| 6 | -15.6 / -70.8 | -0.04 / -0.04 |
| 10 | -3.0 / -16.0 | -0.02 / -0.02 |

Legend: the energy's change over 10 s in % of what the chain can lose, the mean / the worst of 50 to 60
starts up to 17 degrees apart per link, nearer 0 is better. The motion of the first seconds comes out the same.

---

### Joint trees by BDF2

A joint tree, bodies held together by ball joints and hinges without loops, that touches nothing
steps by BDF2, which uses the two steps before and damps far less. Solved body by body BDF2 needs
many iterations to be worth it, so the tree is solved as one block: one Newton step over all its
bodies, from the leaves to the root and back, linear in its size. Four iterations (`free=4`) then
cost less than ten body by body: 0.039 against 0.044 ms a frame at 20 links.

Four is a compromise: the gaps of a chain with a far heavier end are wider than before (19 mm
against 2).

Chains that branch behave the same:

| links | soft step | implicit Euler | with energy given back | default |
|---|---:|---:|---:|---:|
| 3, then branches of 3 and 3 | 2.81 | 14.52 | 9.45 | 4.21 |
| 5, then branches of 5 and 5 | 2.26 | 11.66 | 8.29 | 2.42 |
| 5, then branches of 5 and 1 | 1.07 | 10.65 | 3.93 | 1.06 |
| 4 levels, two links from every end | 6.51 | 19.18 | 16.28 | 12.12 |

Legend: as the first table above, equal links; % of the longest branch, lower is better.

---

## Chains that touch things

A tree that touches something is solved whole too, now with its contacts, and stays on BDF2 except
around an impact: a contact closing at more than 0.5 m/s (`impact=`) or a hinge at its limit. BDF2
would carry the speed from before the impact on, so the whole tree takes a step of implicit Euler
and BDF2 starts over. Without that test the energy rose by 11 to 48%.

A push from outside, a velocity that the caller changes between two steps, had the same trouble the
other way round. BDF2 goes on from the last move and the velocity before it, which knew nothing of
the push, and made 1.5 m/s out of 1. Free trees hid it, as they get their energy corrected. The past
is now given the push as well, as if the body had always had it, and 1 m/s comes out as 1. The
scenes here have no such pushes, so their numbers are the same.

The projection of overlaps takes some speed off too, and that is still magnified. Correcting it as
well made the folded hinge chains' energy rise by 0.27% instead of 0.09 (mean of 24 starts).

Links that touch each other close a loop, which the elimination from the leaves to the root can't
follow. Such a contact used to be left out of the coupling, so each link closed the whole overlap without
seeing the other's move, and counting it twice in the matrix only made that milder. Now a tree with loops is
solved as one matrix by Cholesky, storing each row from its first entry. Neighbours on a joint never collide.

| scene, joints | left out | solved whole |
|---|---:|---:|
| 10 links folded over themselves, ball | 0.05 / 7.9 | 0.03 / 11.4 |
| same, hinges | 1.04 / 40.7 | 0.06 / 0.9 |
| 20 loose links into a pile, ball | 0.45 / 15.6 | 0.02 / 0.5 |
| same, hinges | 0.38 / 6.2 | 0.14 / 2.4 |

Legend: the most the energy rose above an earlier low, in % of the start's, the mean / the worst of 480
starts (piles 240), lower is better. The one start at 11.4 falls to 0.3 with all the energy given back, above.

It costs where links touch: the pile takes 0.30 ms a frame instead of 0.17, with hinges 0.33 instead of 0.27.
Chains whose links don't touch each other cost the same.

| scene, 60 Hz | soft step | touching body by body | default |
|---|---:|---:|---:|
| 10 links swung into the ground | 16.9 / 159 / 0.1 | 10.5 / 13 / 2.6 | 3.1 / 13 / 1.8 |
| 5 links with a heavy end into 5 boxes | 15.5 / 129 / 0.2 | 4.7 / 12 / 15.8 | 4.8 / 12 / 0.2 |
| a loose chain of 10 dropped | 10.8 / 67 / 0.3 | 0.2 / 8 / 0.2 | 0.3 / 8 / 0.3 |
| 10 links folded over themselves | 22.4 / 55 / 1.1 | 2.1 / 8 / 0.0 | 2.7 / 10 / 0.0 |
| 20 loose links into a pile | 53.0 / 170 / 0.0 | 24.9 / 21 / 0.3 | 5.9 / 20 / 0.0 |
| the same pile, joined by hinges | 60.1 / 171 / 0.4 | 40.7 / 61 / 11.4 | 22.2 / 48 / 0.1 |
| 10 links over a box's edge | 14.5 / 18 / 0.1 | 0.9 / 6 / 0.5 | 0.9 / 7 / 0.1 |

Legend: the worst joint gap in mm / the deepest overlap in mm / the most the energy rose above an
earlier low, in % of the start's; lower is better for all three; means over 24 starts a little apart,
10 s each.

There is no exact motion for these. The soft step and AVBD at 960 Hz agree with each other and are
the reference: of the five boxes the heavy chain hits, they knock down 3.7 and 3.9, the soft step at
60 Hz 3.8 and the default 3.9.

The default's figures for that scene are now 4.3 / 10 / 1.1: the energy rises more since a hit passes all
its momentum on ("Hits, and a heavy link on a light one").

---

### Overlaps and joints projected together

The projection moved each body out of its overlaps alone and tore the joints: the chain swung into
the ground opened 86 mm. Bodies on joints are now projected together, contacts and joints in
turn for 20 passes (`projectjoints=`), every joint keeping the gap it had.

Hinged piles still gained energy, up to twelve times what they started with: the solve closed the
joints' own errors, and in a tangled pile that correction turned into speed. So 95% of a joint's
error (`projectjointshare=`) is now projected away before the step, by position, and the solve
leaves the rest alone. This applies to trees that touch something or have a limit or a spring.

---

## Boxes tipping over an edge

On the page the heavy chain hit the pile of boxes and none of them fell, or one stopped half way and
stood tilted. The chain arrived with 99.6% of its energy; it was the rolling resistance that braked
the boxes. It was bounded by the points' distance from the friction centre, and on a box standing on
its edge that is half the edge, though nothing there resists tipping.

The scene `tip` pushes one box, or three stacked, about an edge and searches the slowest push that
tips them over. The law is the energy it takes to lift the centre over the edge.

| boxes | law | soft step | AVBD, the old bound | AVBD, levers at most 5 cm |
|---|---:|---:|---:|---:|
| 1 | 2.493 | 2.511 | 2.96 | 2.593 |
| 3 | 0.698 | 0.701 | 0.81 | 0.730 |

Legend: the slowest turning that tips the boxes over, in rad/s; closest to the law is best, higher
means something brakes them; face manifold, speculative contacts.

A lever now counts for at most 5 cm (`rollingreach=`), about the size of a contact patch. Two other
bounds were tried. The points' spread across the torque's axis is 0 on an edge and tips within 2% of
the law, but it also vanishes when a round hull's points lie nearly in a line: the cube cloud row on
the cap manifold then rolled 398 mm in slop mode. A cap of 10 cm left a tilted, frozen box in one of
24 starts; 5 cm in none.

The old bound also held some resting scenes stiller than anything physical did:

| AVBD, rolling 0.5 | the old bound | levers at most 5 cm |
|---|---:|---:|
| pyramid, face | 0.040 | 0.102 |
| pyramid, cap | 0.101 | 0.401 |
| **pyramid, face, slop** | **0.014** | **138** |
| pyramid, cap, slop | 0.093 | 0.077 |
| noisy box stack, face | 1.25 | 0.57 |
| noisy box stack, face, slop | 0.50 | 1.39 |
| prism stack, face | 0.42 | 1.86 |
| prism stack, face, slop | 0.025 | 5.81 |
| cube cloud row, cap, slop | 0.069 | 0.299 |

Legend: drift over 10 s in mm, lower is better; speculative contacts but where slop is named; with
contacts carrying 0.95 of their force, the default then.

The pyramid in slop mode, the case in bold, led to the next section.

---

## The pyramid over 30 s

With contacts carrying 0.95 of their force from step to step, the pyramid of 20 rows stood still for
10 s and then worked itself loose, by 121 mm after 30 s on speculative contacts. It sways out of its
plane, back and forth over a couple of seconds and a little further each time, until friction gives way.

The carried force also holds the push that corrected an old position error. That push goes on after
the error is gone, so it overshoots. In a tall pile the sway is slow, and implicit Euler damps slow
motion too little to stop it. Whatever makes the correction stronger brings it on sooner: a lower
contact or friction alpha, a larger carried share, more iterations. The rolling bound, energy
restoration and the joint solve have no part in it. Without the projection a pyramid bent by 1 mm
does the same; with it the pile never comes quite to rest, which starts the sway sooner.

The carried share was then swept from 0.80 to 0.95 in steps of 0.01:

| carried share | pyramid | pyramid, 50 iterations | boxes tipped by the chain, of 5 | 5 prisms, moved |
|---:|---:|---:|---:|---:|
| 0.80 | 0.9 | 0.04 | 2.14 | 0.03 |
| 0.85 | 0.8 | 0.04 | 2.27 | 0.02 |
| **0.90 (taken)** | 0.7 | 0.04 | 2.42 | 1.7 |
| 0.91 | 0.7 | 0.04 | 2.51 | 1.4 |
| 0.92 | 0.6 | 33 | 2.58 | 4.1 |
| 0.94 | 0.6 | 40 | 2.46 | 7.1 |
| 0.95 (before) | 133 | 45 | 2.47 | 3.1 |

Legend: pyramid, the most any box moved sideways from 10 to 30 s in mm, lower is better, speculative
contacts, the worst of four starts bent by 0 to 10 mm on the face manifold (at 50 iterations one
start, bent by 1 mm). Boxes, the mean of 480 starts, give or take 0.08; the 960 Hz runs tip 3.6 to
3.8. Prisms, how far one moved in 30 s in mm, the mean of both manifolds and contact modes, lower is
better.

The most that holds the pyramid falls as the iterations grow: 0.94 at 4 and 10, 0.93 at 20, 0.91 at 50.
So 0.9 holds at all of them, and a little below it nothing gets better but the prisms, while fewer
boxes tip. At 3 iterations the pyramid falls with 0.9; only 0.94 held it.

In slop mode on the face manifold, no share alone held a pyramid that starts bent by even 0.1 mm: it
shifted while it settled, and from 0.84 up it went on swaying by 40 to 100 mm or more. The next
section takes that up.

---

## Letting a pile rest

With the projection a resting pile never rested. Its boxes fell a little every step and were lifted
back, which gave the top of the pyramid a false speed of 41 mm/s, close to the 50 mm/s below which a
body may sleep. Without the projection it was 0.

A step starts with a share of the last force, 0.9 times gamma, and the rest of the weight has to come
from the stiffness times the overlap the step corrects. A resting box sinks until its overlap is
just enough for that. The projection removed that overlap before every step, so the box fell again to
rebuild it. Now the projection leaves it (`projectnohold` removes it as before):

```
( 1 - warm ) * force = faded stiffness * ( 1 - contact alpha ) * overlap left
```

The force and the stiffness are the contact point's own from the last step. So this is not a
threshold and has nothing to tune: it grows from zero with the load, and a new contact is projected as before.

The carried share then followed the iterations as well, 1 - 1/iterations but at most 0.9; it is a fixed
0.86 now ("Few iterations"). With the overlap left in place and a fixed 0.9, the pyramid slid sideways at
4 to 6 iterations. The share still has to stay below about 0.9, since the sway comes from carrying too much, not from the projection: 0.95 at 20
iterations sways with the overlap left too.

| AVBD, 10 iterations | before | now |
|---|---:|---:|
| pyramid, false speed at the top, mm/s | 41 | 0.001 |
| pyramid bent by 1 mm, slop, out of its plane at 30 s | 79 | 6.8 |
| pyramid at 3 iterations | falls | stands |
| 5 prisms, face, moved | 1.5 | 0.01 |
| 5 prisms, face, slop, moved | 5.1 | 0.03 |
| 5 noisy boxes, face, moved | 1.7 | 1.1 |
| overlap under a box 100 or 1000 times heavier | 0.0 | 0.5 |
| top box hit at 10 m/s, deepest overlap | 0.9 | 1.3 |
| boxes tipped by the chain, of 5 | 2.42 | 2.26 |

Legend: with contact alpha 0.9, as it was then; in mm but where named, lower is better; moved: in 30 s. Boxes tipped: the mean of 480 starts,
give or take 0.08; the 960 Hz runs tip 3.6 to 3.8. Speculative contacts on the face manifold but where slop
is named.

On speculative contacts the pyramid comes to rest from 3 to 100 iterations, and one of 30 rows at 10 and
20. A most of 0.85 or 0.8 moved the noisy boxes more and tipped fewer boxes.

What it costs is more overlap at few iterations, where more force is missing: under the box 100 times
heavier 0.8 mm at 4 iterations, 1.5 at 2 and 2.9 at 1, all 0.01 before. A stack of 10 creeps 0.3 mm in 10 s at
2 and 4 iterations (0.04 and 0.03 before), and 11 mm at 1.

Bodies on joints
keep the old projection: over 240 starts, leaving the overlap there changed neither their gaps
nor the energy of the pile on ball joints, and the pile on hinges gained twice the energy (0.81% against
0.40%, give or take 0.14).

---

## Few iterations

With 3 iterations tall and leaning piles fell, and heaps crept. Three things were behind it.

A contact's stiffness grows once an iteration but faded once a step, by the paper's 1%. So the fewer the
iterations, the softer the contacts ended up. A normal's stiffness now fades by 0.1% for each iteration:
0.3% at 3 and the paper's 1% at 10. A slower fade isn't safe at many iterations: 0.1% a step at 10 lets the
straight pyramid of 20 rows creep 96 mm in a minute. Friction's stiffness doesn't fade at all, since any fade
let heaps creep.

The share of the force carried over was 1 - 1/iterations, so 0.67 at 3. The rest had to be found again every
step. It is 0.86 at every count now. Joints keep the paper's fade and their own share.

A new contact started with too little stiffness, 1 times the effective mass over h^2. A pile put down at rest
sank while the stiffness grew, then rose again, and its contacts were found anew as it moved. A normal's
starts at 10 times now, so the top of a straight pyramid of 20 rows sinks 62 mm at 4 iterations, not 95. Two
limits keep it from going higher:

- At 20 and 30 times, 3 stacked boxes that should tip fall 6 and 12% too slowly at 4 iterations.
- Friction still starts at 1, as at 3 times boxes slide too far.

| | 3: before | 3: now | 4: before | 4: now | 6: before | 6: now |
|---|---:|---:|---:|---:|---:|---:|
| placed boxes stacked | 28.7 | 42.7 | 33.7 | 45.0 | 42.0 | 48.3 |
| noisy boxes stacked | 23.7 | 34.7 | 28.7 | 38.3 | 35.0 | 42.3 |
| pyramid of 30 rows leaning 50 mm, moved mm | falls | 168 | 437 | 58 | 81 | 54 |
| pyramid of 20 rows leaning 50 mm, moved mm | 62 | 25 | 4.7 | 16 | 7.6 | 5.8 |
| straight pyramid of 20 rows, moved in 60 s, mm | 2.6 | 5.9 | 2.5 | 4.1 | 0.8 | 2.2 |

Legend: AVBD with the cap manifold, by iterations. Boxes stacked: the mean of 3 stacks that grow until they fall, higher
is better. Moved: how far the box that crept furthest is from where it was after 2 s, lower is better; the leaning
ones after 15 s (20 rows) and 20 s (30 rows).

It isn't better at everything. The leaning pyramid of 20 rows moves more at 4 iterations, and straight ones settle a
little more. A stack of noisy boxes on the face manifold drifts 3 to 4 times as far with the stiffer start: 5.8 mm at
4 iterations against 1.3 (means of 5 runs). On the cap manifold, the default, it drifts less: 0.6 mm against 0.75.

Boxes slide closer to the law: one pushed at 10 m/s with friction 0.6 stops 125 mm short at 4 iterations, not
158, of 8.33 m.

Nor is it much faster:

| us per step | 3: before | 3: now | 4: before | 4: now | 6: before | 6: now |
|---|---:|---:|---:|---:|---:|---:|
| mixed scene | 799 | 737 | 747 | 751 | 772 | 772 |
| straight pyramid of 20 rows, first 6 s | 458 | 460 | 456 | 465 | 508 | 499 |
| pyramid of 30 rows leaning 50 mm, first 6 s | 1306 | 1444 | 1275 | 1253 | 1262 | 1243 |

Legend: us per step, solver and contacts together, 4 lanes, the least of 9 runs, lower is better. The mixed scene
changes by up to 60 us with how it starts.

---

## Piles that lean

Some bent piles in slop still swayed or slid on the face manifold. It is the lean that does it, not the
slop: settling through the slop leans the pile by about 10 mm, one that starts at its rest depth stands
still, and one with speculative contacts sways the same way when it starts bent by 10 mm. A lean of
3 mm dies out.

Friction feeds it. A pair that sticks is pulled back towards where it first held, by a stiffness that ramps up
with the offset. Out of the pile's plane it carries nearly nothing, so while the pile barely moves the
stiffness stays at its start. A larger lean moves the pile more as it settles, the stiffness ramps up, and
somewhere between 1 and 3 times the start the pull turns the sway from dying out to growing, which ramps
it further. No point lifts or slides until the sway is tens of mm.

| friction's stiffness, contact alpha 0.90 | bent 1 mm | bent 10 mm |
|---|---:|---:|
| ramped at full speed | 0.00 | 24 |
| held at its start | 0.00 | 0.02 |
| held at 3 times its start | 8.5 | 10 |
| held at 10 times its start | 45 | 47 |

Legend: how far the top of 20 rows swings during the 6th second at 50 iterations, speculative, face manifold,
in mm, lower is better.

Correcting less of the old overlap a step stops it for these leans, so the contact alpha is 0.95 now:

| slop, face, bent by 1 mm | 0.90 | 0.93 | 0.95 (default) | 0.97 |
|---|---:|---:|---:|---:|
| 20 rows, 50 iterations | 72 | 5.7 | 2.3 | 2.2 |
| 30 rows, 10 iterations | 156, slides | 29 | 3.5 | 2.7 |
| 30 rows, 20 iterations | 39 | 2.6 | 1.1 | 0.1 |

Legend: how far the pile swings out of its plane between 10 and 30 s, in mm, lower is better.

It costs overlap, since a load needs twice as much of it at half the correction:

| speculative, face | 0.90 | 0.95 |
|---|---:|---:|
| overlap under a box 1000 times heavier, 10 iterations | 0.51 | 1.02 |
| same, 4 iterations | 0.85 | 1.70 |
| stack of 10, 10 iterations | 0.05 | 0.14 |
| same, 4 iterations | 0.29 | 0.93 |
| same, 2 iterations | 0.34 | 2.2 |
| same, 1 iteration | 11 | 51 |
| pyramid, 4 iterations | 0.4 | 2.3 |
| 5 noisy boxes | 0.8 | 2.7 |
| box 0.05 m deep, time to come out, s | 0.05 | 0.27 |

Legend: drift over 10 s and overlap in mm but where named, lower is better.

The noisy boxes wander back and forth by a few mm rather than creep, at both values, and by 0.1 mm on
the cap manifold. The free fall, slopes, slides, spins, rolling, bounces, tipping, joints and springs come out the
same, and so do the chains that touch things, over 240 to 480 starts of the tangled ones. A box 0.5 m deep
still comes out without a jump.

It doesn't cover every lean. At 10 iterations 20 rows come to rest even when bent by 100 mm, but at 50
iterations they kept swaying by 10 mm when bent by 20 mm or more, and 30 rows at 10 iterations by 2 to 36
mm. A slower ramp for friction stops the first of these, not the second.

### A slower ramp for friction

Friction's stiffness ramps up at 0.2 of the other rows' speed (`frictionramp=`). The slower the ramp, the larger
the lean it takes to start the sway:

| pyramid bent by, rows, iterations | 0 | 0.1 | 0.2 (default) | 0.3 | 0.4 | 1 |
|---|---:|---:|---:|---:|---:|---:|
| 50 mm, 20, 50 | 0.0 | 0.0 | 0.0 | 0.0 | 8.7 | 10.6 |
| 100 mm, 20, 50 | 0.0 | 0.0 | 0.0 | 8.1 | 8.7 | 10.6 |
| 50 mm, 20, 50, slop | 0.0 | 0.0 | 0.0 | 7.4 | | 8.8 |
| 50 mm, 30, 10 | 8.7 | 8.6 | 8.1 | 6.4 | 3.7 | 13.2 |

Legend: how far the top swings during the 15th second, in mm, lower is better; speculative where not named,
face manifold; an empty cell was not measured. The 30 rows sway slowly, over more than a second, so one second
flatters some: over 5 s they move by about 25 mm at 0.3 as well as at 1. No speed of the ramp fixes those; more iterations do
(0.4 mm at 20, 0.0 at 50).

It costs a little elsewhere, and no ramp at all costs more:

| scene | 0 | 0.2 (default) | 0.3 | 1 |
|---|---:|---:|---:|---:|
| push that tips 3 stacked boxes, % over the law | 7.0 | 6.2 | 5.8 | 5.0 |
| ball rolling down a slope, 2 iterations, % off the law | 14.4 | 10.6 | 9.9 | 8.4 |
| same, 4 iterations | 0.3 | 1.3 | | 2.0 |
| box held on a slope, 4 iterations, slides mm | 3.5 | 0.9 | 0.7 | 0.1 |
| pyramid of 20 rows, face, slop, 10 iterations, drift mm | 2.2 | 1.2 | 1.1 | 1.1 |

Legend: lower is better for all; an empty cell was not measured.

(At 10 iterations, before the next section's changes.) The page pushes the three boxes 6% over the law, so they tip at 1; at 0.2 they just
tip with speculative contacts and stop just short in slop, which needs 6.6%. The stacks, mass
ratios, slides, spins, bounces, deep overlaps, sleeping piles, hinges, springs and free chains come out the same
at 0.2 and 1 from 2 to 50 iterations, and so do the chains that touch things over 240 starts each.

Some scenes differ between single runs with no order over the ramp's speeds, by chance: the pyramid at 2 iterations
drifts by 5 to 430 mm at any ramp above 0 (at 0 it falls on the cap manifold), and one round hull or cube cloud in a
row on the cap manifold rolls over a facet or doesn't at 4 and 5 iterations. At 2 iterations a box that should
hold on the slope slid about 3 m in 2 s at any ramp; the next section has the cause.

---

### Friction at few iterations

At 2 iterations a box that should hold on a slope slid 3.3 m in 2 s, and a sliding box went more than twice as far
as it should. There were two causes.

A contact point kept its forces from the step before only if it had stayed within 5 mm on both bodies. The corners of a
box sliding at 5 m/s move 83 mm a step over the ground, so every step started from no force and no stiffness. A point
now matches if it stayed on either body, and a lone point always matches a lone point, as a rolling ball's moves on both
(`nomatchmoving` for the old way). The soft step gets the same points; its results hardly change.

The friction's bound came from the points' multipliers, which lack the part of the load that the stiffness carries,
half of it at 2 iterations. It now takes the larger of the multiplier and the whole force at the end of the last step.

| scene, law | 2 iterations | 4 iterations | 10 iterations |
|---|---:|---:|---:|
| box held on a 30 degree slope, slides mm, 0 | 3343 -> 2.7 | 0.9 -> 0.2 | 0.0 |
| box sliding at 5 m/s, friction 0.3, m, 4.17 | 9.68 -> 4.25 | 4.73 -> 4.11 | 4.13 -> 4.12 |
| box spinning at 5 rad/s, friction 0.3, degrees, 56.3 | 221 -> 70 | 73 -> 59 | 55 -> 55 |

Legend: before -> after, speculative contacts, face manifold; closer to the law in the first column is better.

## The same time

The times of the soft step in this section and the next are from before it was made faster itself: "The soft step, as
cheap as it goes" and "Three levels of cost" have the comparison as it is now.

AVBD's 10 iterations took a median of 2.7 times the soft step's time over the playback scenes, even after most of
the speedups here, so the two weren't compared fairly. First came the speedups that were plain to see, with the same results up to rounding: friction bounds computed once per
iteration instead of per body, a direct path for contacts and their friction, rows that can't push skipped, one
factorisation per joint tree body instead of six, short series for small rotations, and less work setting rows up.

| scene, 10 iterations | before | after | speedup |
|---|---:|---:|---:|
| pyramid of 20 rows | 2.31 | 1.35 | 1.7 |
| stack of 10 boxes | 0.032 | 0.023 | 1.4 |
| chain of 20 links | 0.040 | 0.023 | 1.7 |

Legend: ms per step in the solver, lower is better; speedup = before / after, above 1 = faster.

A point that doesn't push still adds its stiffness to its bodies. Leaving that out as well makes piles explode.

The iterations then went from 10 to 4, and those of free joint trees by BDF2 from 4 to 3 (the owner's suggestion):

| iterations, for free joint trees | median | lowest to highest | scenes within 25% |
|---|---:|---:|---:|
| 3, 3 | 1.17 | 0.77 to 6.2 | 22 of 37 |
| 4, 3 (then the default) | 1.28 | 0.85 to 6.5 | 16 of 37 |
| 4, 4 | 1.29 | 0.89 to 6.6 | 14 of 37 |

Legend: AVBD's time over the soft step's per frame, contacts included, over the playback scenes without the leaning
pyramids; 1 is the same time. The soft step runs its default, 4 substeps. The small scenes take a microsecond or two, so
theirs are rough; the playback's own recording, with more programs running beside it, gives 1.45 for the default
and 2.6 for 10 iterations.

3 is closer in time, but a stack of 5 prisms creeps by 30 mm in 30 s with it, 3 mm at 4. Joint scenes stay dearer: a
chain with a heavy end 2.4 times, springs 2.7, chains on springs 4.2 and the door 6.5; the next section brings the last
two and the chain down. With 3 iterations by BDF2 the free chain's worst gap is 7 mm instead of 3; the soft step's is 58.
The other settings, tuned at 10 iterations, were swept again at 3 and 4: none was better in every scene, so they stay.

Leaning piles want more: bent by 50 mm, 20 rows sway by 22 mm at 4 iterations and 30 by 260 mm, against 0.1 and 24 at
10. The soft step's 20 rows sway by 2 mm and its 30 fall.

At these settings, against the soft step:

| scene | soft step | AVBD |
|---|---:|---:|
| pyramid of 20 rows, drift mm | 5.3 | 2.5 |
| stack of 10 boxes, drift mm | 2.0 | 0.9 |
| light box under one 1000 times heavier, moves mm | 623, falls | 0.28 |
| push that tips 3 stacked boxes, % over the law | 1.3 | 3.3 |
| sliding boxes, worst % off the law | 2.6 | 10.3 |

Legend: lower is better for all; speculative contacts, the worse of the two manifolds; the third row over 30 s, the first two over 10 s.

### Joint trees, cheaper

The trees' cost was in three places, and none needed new settings.

Building the systems, a ball joint went through the general row code, once for each of its bodies and once more in the
dual pass. Its three rows run along x, y and z, so their sums have short closed forms, and its error and force are now
worked out once per iteration and shared.

Solving them, each link was eliminated into its parent with six right-hand sides. A ball joint couples only three
directions, so three and the link's own suffice, solved side by side, and the matrix is factored once, not twice.
Hinges and trees with loops keep the general way.

The door spent 17 of its 24 microseconds in the projection before the step: 20 passes over the joints, one joint at a
time, that still left 0.3 mm. Fewer passes were worse, and at 2 the door gained energy. A joint tree with no contact and
no loop is now solved whole there too, the least move by mass that closes all its joints (`projectnotrees` for the
passes). Trees that touch something keep the passes, since contacts only push.

| scene | before | after | soft step | times the soft step |
|---|---:|---:|---:|---:|
| free chain of 20 links | 0.019 | 0.013 | 0.007 | 2.6 -> 1.7 |
| chain of 20 links on springs | 0.029 | 0.018 | | 4.0 -> 2.9 |
| door of 4 panels | 0.026 | 0.006 | 0.004 | 6.1 -> 1.7 |

Legend: ms per step in the solver, lower is better; the last column is from the playback scenes, contacts included, 1 is
the same time.

The chains' results are the same. The door's got better: its free end sags 3.8 mm instead of 13 (the soft step's 17), and
its hinges' axes stay within 0.043 degrees instead of 0.135. Touching chains, over 100 starts each, behave as before.

### One record per touching pair

A pair of touching boxes was 6 rows of about 1 KB each: 4 points, friction, and rolling resistance. The soft step keeps
one record per pair, and now AVBD does too (`avbd_contact`). The points share their normal, so a body's matrix takes
their linear parts once, and a pair is found once per body instead of 6 times. The rest was smaller: one division per
stiffness instead of three, no roots in the small rotations, and the bodies ordered by a counting sort instead of one
pass per colour.

| mixed scene, iterations | before | after | speedup | times the soft step |
|---|---:|---:|---:|---:|
| 4 (then the default) | 0.677 | 0.420 | 1.6 | 1.55 -> 0.97 |
| 5 | 0.755 | 0.506 | 1.5 | 1.73 -> 1.16 |
| 6 | 0.867 | 0.558 | 1.6 | 1.99 -> 1.28 |

Legend: ms per step in the solver, lower is better; speedup = before / after, above 1 = faster; the soft step takes 0.435.

Over 40 playback scenes, contacts included, 4 iterations take a median of 1.14 times the soft step's time (0.73 to 3.3),
and 10 iterations 1.92. Springs are the dearest now: a ball on one about 3 times, a chain of 20 links 3.3.

The results are the same up to rounding: over 263 runs no body was more than 4e-15 m from where it was after one step.
Runs that part later do so as much when one rounding error is added to the old code.

## What more iterations change

### The error left in a step

For each scene the steps of a normal run (4 iterations) were also solved with 1000, from the same start, and the
bodies' places after each iteration compared with the last ones.

| scene | 1 | 4 | 10 | 20 | 50 |
|---|---:|---:|---:|---:|---:|
| sphere rolling down a slope | 0.15 | 0.003 | 0.000003 | 0 | 0 |
| box sliding | 0.27 | 0.010 | 0.009 | 0.009 | 0 |
| stack of 10 at rest | 0.75 | 0.70 | 0.26 | 0.20 | 0.009 |
| pyramid of 20 rows at rest | 2.4 | 2.3 | 1.9 | 0.78 | 0.35 |
| chain swung into a stack of 5, its 10 hardest steps | 32 | 23 | 16 | 11 | 2.1 |

Legend: how far the worst body is from its solved place after that many iterations, mm, lower is better; the median
over the steps, in the last row the mean of 10.

A body alone is solved after 3 or 4 iterations. A pile isn't after 20: each sweep carries a force only a body or so
further. How fast the stiffness ramps up, or whether last step's is kept, hardly changes how fast a hit on a stack is
solved.

### What looks odd between counts

A pile at rest lies still at 4 iterations without its steps being solved: it has settled where the force
missing after 4 iterations is made up by a little overlap. So each count rests at its own height (1.9 mm of overlap in
a stack of 10 at 4 iterations, 0.3 at 10), and a count that changes from step to step makes the pile jitter.

A hit is the other case. What 4 or 10 iterations leave unsolved is paid out over the next steps, which presses the
bodies together meanwhile and lets friction carry more: the stack hit by the chain tips from its lowest box
instead of losing the middle one.

The 3 boxes pushed 6% over the law tip at 4 iterations, not at 6 to 10, and again at 20. That is only where the scene's push
lies: the push it takes goes from 3.3% over the law at 4 to 6.6 at 8 and back to 3.8 at 50.

---

### Stopping early

With `stopat=X` the iterations are a cap: a group of bodies that touch or are joined stops once a sweep moved none of
them by more than X mm. The `mixed` scene tells whether that saves work: 384 moving bodies in 18 kinds of groups,
with every constraint there is, from 100 boxes alone to a pyramid, a heap and chains hitting things.

| cap | ms | ms, stopping | saved % | iterations | iterations, stopping | overlap | overlap, stopping |
|---|---:|---:|---:|---:|---:|---:|---:|
| 4 | 0.678 | 0.663 | 2 | 3.92 | 3.87 | 7.88 | 4.72 |
| 6 | 0.870 | 0.806 | 7 | 5.80 | 4.94 | 2.89 | 5.02 |
| 10 | 1.251 | 1.109 | 11 | 9.57 | 6.89 | 0.86 | 1.70 |
| 20 | 2.355 | 1.872 | 21 | 19.01 | 11.33 | 0.52 | 1.44 |
| soft step | 0.446 | | | | | 28.21 | |

Legend: ms per step in the solver (the least of 3 runs), iterations per moving body and step, and the deepest overlap in
mm after 6 s, lower is better; saved = the time without stopping less that with it, higher is better. X is 0.003 mm.

The bodies alone take 4 iterations or 5 whatever the cap, but they are the cheap ones, with one manifold each. The
pyramid, the stacks and the door run to the cap, and most of the time is theirs. The easy groups follow the
run without stopping to 0.05 mm on average at a cap of 6 and to 1.6 at 10, where a sliding or spinning box got a late
push of 29 mm that it doesn't get in the other runs. Over the scenes one by one, with a cap of 10 the mean is 5.7 iterations with the same results.

X has to be tight. At 0.01 mm the stack of 10 stops at 7 iterations in some steps and 10 in others and jitters by 0.08
mm a frame; at 0.05 mm the pyramid of 20 rows does by 0.7. Stopping body by body rather than by group jitters more
and saves no more. Piles at rest are better left to sleep.

The aim is about the soft step's time, so the caps of 10 and 20 only show what stopping can save. Around 4:

| cap | X mm | ms | times the soft step | iterations | stacks creep mm |
|---|---:|---:|---:|---:|---:|
| 4 | never stops | 0.420 | 0.97 | 3.9 | 0.01 |
| 4 | 0.01 | 0.420 | 0.97 | 3.5 | 0.01 |
| 5 | 0.01 | 0.471 | 1.08 | 4.0 | 0.004 |
| 5 | 0.05 | 0.447 | 1.03 | 3.7 | 1.3 |
| 6 | never stops | 0.558 | 1.28 | 5.8 | 0.003 |
| 6 | 0.01 | 0.504 | 1.16 | 4.5 | 0.003 |
| 6 | 0.05 | 0.456 | 1.05 | 3.9 | 2.1 |

Legend: as above, timed after "One record per touching pair" (the table before it is from before that); the soft step
takes 0.435 ms. The last column is how far a box of the 3 stacks moved at most between 6 and 10 s. Lower is better for all.

So the hard groups can have 6 iterations for 1.16 times the soft step's time, and that is the default now: at most 6,
stopping at 0.01 mm. Looser than that saves little more and lets the piles creep.

Over 40 playback scenes, contacts included, it takes a median of 1.15 times the soft step's time (0.69 to 2.6). Against
4 iterations for all, most piles creep and overlap about half as much. Two scenes got worse: the stack of 5 noisy boxes
creeps by 5.7 mm instead of 2.0, and the 3 boxes pushed 6% over the law no longer tip.

The heap and the chains go another way after the smallest change, so the deepest overlaps of two runs differ by chance
as well: stopping gives less of it at 4 and more at 6 and 10.

---

### More iterations for free joint trees

Joint trees that touch nothing step by BDF2 with a cap of their own, which was 3. A higher cap closes the joints better,
and a looser X (`freestopat=`) pays for most of it, as the iterations are needed only in the few steps where a chain whips
round:

| cap | X mm | iterations | time | worst gap mm | typical worst gap mm | off the exact motion after 2 s % |
|---|---:|---:|---:|---:|---:|---:|
| 3 (before) | 0.01 | 3.0 | 1.00 | 48.9 | 7.5 | 2.4 |
| 6 | 0.01 | 5.7 | 1.6 | 22.0 | 2.5 | 2.0 |
| 6 (default) | 0.5 | 3.2 | 1.09 | 21.6 | 4.6 | 2.1 |
| 6 | 1 | 2.7 | 0.98 | 21.5 | 6.0 | 2.0 |
| soft step | | | 0.57 | 96.7 | 35.4 | 3.0 |

Legend: 17 free chains of 2 to 20 links, with and without branches, half of them with ends 100 times heavier, over 10 s.
Time is relative to the first row, 1 is the same; the worst gap is the worst of all chains, the typical one the
geometric mean of each chain's worst. Lower is better for all. The second row is from before the fixes below.

At 1 mm, 3 of 200 starts of the heavy-ended chain that swings into a stack open a gap of up to 29 mm at the hit and
sink 51 mm in. At 0.5 none does: the worst gap is 6.3 mm, 6.9 before.

---

### Chains that hang nearly still

Started a degree or so from straight down, some chains never came to rest but trembled from step to step, where the
exact motion hardly does. More iterations made it worse. There were two causes.

The first was the energy given back. When the gaps of a chain change a little, its height does too, and next to the
energy of a chain that hardly moves that is a lot. All of it went back at once by scaling the speeds, the trembling's too.
A step now gives back at most as much as the chain's kinetic energy, and the rest is owed for the steps after. Without
owing it, some swinging chains lost nearly all their energy.

The second was the carried share of the joints' multipliers, 1 - 1 / iterations. It went by the cap, while a chain that
hangs still stops after 2. It goes by the iterations the chain took last step now.

| | trembling, median | worst | chains over 0.05 | swinging chains' energy, worst change % |
|---|---:|---:|---:|---:|
| cap 3 (before) | 0.010 | 0.98 | 16 of 72 | -0.06 |
| cap 6, X 1 mm, neither fix | 0.125 | 2.50 | 38 | -0.06 |
| only the carried share | 0.011 | 1.14 | 19 | -0.06 |
| both, but nothing owed | 0.001 | 0.13 | 2 | -100 |
| both | 0.008 | 0.10 | 3 | -0.06 |
| both, X 0.5 mm (default) | 0.006 | 0.08 | 2 | -0.06 |

Legend: 72 chains of 2 to 20 links, ends 1 to 100 times heavier, started 0.2 to 6 degrees from hanging, and 72 swinging
ones. Trembling is the links' mean third difference from frame to frame over the last 2 of 10 s, mm, lower is better: a
link that jumps back and forth by 0.1 mm gives 0.8. The energy's change is in % of what the chain can lose, nearer 0 is
better.

---

## The soft step, as cheap as it goes

AVBD had been through three rounds of speedups and the soft step through none, so the comparison was unfair. The soft step
worked many things out again that hadn't changed:

- each contact turned both bodies' rotations back to the step's start in every pass, though they change once a substep;
- the relax pass and the next substep's biased pass see the same poses, but each worked out the separations;
- every impulse took two cross products and two matrix products, by factors fixed for the whole step;
- a joint's arms, matrix and a hinge's axes were built two or three times per pose.

Each is done once now, and the points of a pair share their normal, as AVBD's do.

| mixed scene, 4 substeps | before | after | speedup |
|---|---:|---:|---:|
| soft step | 0.436 | 0.271 | 1.6 |

Legend: ms per step in the solver, lower is better; speedup = before / after, above 1 = faster.

The results are the same up to rounding. Whether a point that just touches is a gap or an overlap is decided by rounding,
and moves a box by up to 0.07 mm in the first step; with a margin of 1e-12 m on that test in both versions, no body was
more than 4e-15 m from where it was after one step, over 193 runs, nor with nine other sets of options.

---

## Three levels of cost

The two solvers' defaults don't cost the same, so they are compared at equal cost. A level is a budget for the
whole step in the mixed scene, finding the contacts included: a pile that never quite rests costs little to
solve and a lot in contacts, which the solver's time alone hides. A solver with nothing to offer at a budget is left out.

| level | soft step | AVBD | soft: solver + contacts | whole | AVBD: solver + contacts | whole |
|---|---|---|---:|---:|---:|---:|
| low, 0.5 ms | 8 substeps | - | 0.18 + 0.32 | 0.50 | - | - |
| middle, 0.8 ms | 22 substeps | up to 6 iterations, its default | 0.45 + 0.33 | 0.78 | 0.39 + 0.38 | 0.77 |
| high, 1.0 ms | 32 substeps | up to 17 iterations | 0.65 + 0.30 | 0.95 | 0.58 + 0.35 | 0.93 |

Legend: ms per step of the mixed scene with 4 lanes, the mean of 3 timings, lower is better. The scene changes by up to 10%
with how it starts.

The soft step's springs are tuned for 4 substeps. With more they get stiffer in step with the substeps, `hertzshare=0.125`,
which changes nothing at 4.

---

### Where each solver starts

Fewer iterations stop paying off below AVBD's default. A step solves faster, but its piles settle longer and find
their contacts anew, so the whole step stays at about 0.75 ms:

| AVBD iterations | 2 | 3 | 4 | 6 | 8 | 10 | 16 | 18 | 20 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| solver | 0.29 | 0.33 | 0.35 | 0.39 | 0.46 | 0.52 | 0.59 | 0.67 | 0.71 |
| whole step | 0.71 | 0.79 | 0.77 | 0.82 | 0.86 | 0.91 | 0.97 | 1.05 | 1.11 |

| soft step's substeps | 4 | 6 | 8 | 17 | 22 | 24 | 32 | 36 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| solver | 0.11 | 0.15 | 0.19 | 0.37 | 0.47 | 0.53 | 0.68 | 0.76 |
| whole step | 0.48 | 0.50 | 0.53 | 0.72 | 0.79 | 0.88 | 1.02 | 1.11 |

Legend: ms per step of the mixed scene, the mean of 3 or 6 starts, each its fastest of 2 to 4 runs, lower is better. The
columns come from three sessions a few % apart, so small steps between neighbours mean nothing.

So AVBD has no place at the low level. With 2 iterations it is less than 10% cheaper than the middle, and it breaks
down: a box pushed at 10 m/s goes 0.7 m too far, and 3 boxes that should tip fall 16% too slowly.

The soft step is at its floor there: 4 substeps, its default, save 10% on 8, but the pyramid of 30 rows that leans falls and
a box under one 100 times heavier sinks 28 mm.

---

### What each buys

| scene | low: soft | middle: soft | middle: AVBD | high: soft | high: AVBD |
|---|---:|---:|---:|---:|---:|
| stack of 10 boxes, drift mm | 0.05 | 0.00 | 0.64 | 0.00 | 0.05 |
| pyramid of 20 rows, moved in 60 s, mm | 0.1 | 0.0 | 2.2 | 0.0 | 0.7 |
| the same leaning 50 mm, moved mm | 1.2 | 0.0 | 5.8 | 0.0 | 0.9 |
| pyramid of 30 rows leaning 50 mm, moved mm | 11 | 0 | 54 | 0 | 8 |
| box sliding from 10 m/s, off the law mm | 10 | 4 | 134 | 3 | 137 |
| 3 boxes tipping, off the law % | 0.5 | 0.1 | 3.8 | 0.1 | 5.8 |
| light box under one 100 times heavier, overlap mm | 7.0 | 0.9 | 1.9 | 0.4 | 2.2 |
| the same, 1000 times heavier | 71 | 9.2 | 2.0 | 4.3 | 2.4 |
| chain of 20 links, worst gap mm | 15 | 3.0 | 2.2 | 1.1 | 2.2 |
| the same, the end 100 times heavier | 20 | 8.2 | 9.1 | 4.6 | 9.1 |
| the same, the end 1000 times heavier | 121 | 17 | 16 | 8.2 | 16 |
| chain of 20 links, energy lost % | 11 | 4.0 | 0.0 | 0.5 | 0.0 |

Legend: cap manifold, speculative contacts; lower is better for all. Moved: how far the box that crept furthest is from
where it was after 2 s, the leaning ones after 15 s (20 rows) and 20 s (30 rows).

At the same cost the soft step is better at everything that rests, slides or tips. AVBD is better under a box 1000
times heavier, and its chains keep their energy.

A larger budget helps the soft step everywhere. It helps AVBD only in piles: they creep about a third as far or less, and
stacks grow 15 to 20% higher ("Stack height for the same time"). Sliding, tipping and heavy loads stay as they
were or get slightly worse, and free chains stop at their own 6 iterations.

The levels are even in the mixed scene only. Most other scenes are small, and there AVBD is cheaper, since bodies at rest
stop early and the soft step's lanes need many contacts to fill them. Over the page's 51 scenes, free chains left out, AVBD's
median whole step takes 0.56 of the soft step's time at the middle level and 0.42 at the high one, from 0.14 to 3.4.

The fine runs are no perfect guides either. The fine soft step keeps its springs at 30 Hz, and the pyramid of 30 rows
leaning 50 mm falls with it, while the fine AVBD's stands. On the chain on springs with an end 100 times heavier the two
disagree by a factor of two on the gap, which is chaotic there ("Watching the scenes").

---

## In SIMD lanes

Both solvers work on several contacts or bodies at once: 4 by default, 8 with `lanes=8` at AVX-512, and one at a time
with `lanes=0`. The tables of the sections above were measured one at a time, except "Three levels of cost" and "Stack height
for the same time". AVBD's results are the same to rounding, but its times and all of the soft step's numbers in the others
are those of `lanes=0`.

| scene | solver | one at a time | 4 lanes | 8 lanes | speedup, 4 | speedup, 8 |
|---|---|---:|---:|---:|---:|---:|
| pyramid of 20 rows | soft step | 311 | 96 | 76 | 3.2 | 4.1 |
| pyramid of 20 rows | AVBD | 586 | 368 | 297 | 1.6 | 2.0 |
| pit of 48 hulls | soft step | 48 | 17 | 14 | 2.8 | 3.4 |
| pit of 48 hulls | AVBD | 92 | 58 | 58 | 1.6 | 1.6 |
| mixed | soft step | 273 | 111 | 92 | 2.5 | 3.0 |
| mixed | AVBD | 617 | 442 | 427 | 1.4 | 1.4 |

Legend: solver us per step, lower is better, clang on a Zen 5 core, best of 3; speedup = one at a time / in lanes, above 1 =
faster. The first two columns are built for AVX2 (x86-64-v3), 8 lanes for AVX-512 (v4). In the pit and the mixed scene the
runs drift apart, so they don't solve quite the same contacts.

Below AVX four lanes are two SSE registers. Four plain doubles, left to the compiler, were tried first. Clang makes SSE of
much of that by itself, but MSVC doesn't, and there it was slower than no lanes at all:

| scene | solver | MSVC, one at a time | MSVC, plain | MSVC, SSE | clang, one at a time | clang, plain | clang, SSE |
|---|---|---:|---:|---:|---:|---:|---:|
| pyramid of 20 rows | soft step | 347 | 367 | 169 | 313 | 171 | 149 |
| pyramid of 20 rows | AVBD | 825 | 1248 | 669 | 743 | 634 | 583 |
| pit of 48 hulls | soft step | 53 | 67 | 31 | 46 | 31 | 29 |
| pit of 48 hulls | AVBD | 148 | 241 | 116 | 105 | 111 | 100 |
| mixed | soft step | 309 | 350 | 179 | 295 | 200 | 164 |
| mixed | AVBD | 861 | 1154 | 671 | 729 | 676 | 658 |

Legend: solver us per step, lower is better, best of 2, built for SSE2 only (level v1). "Plain" and "SSE" are 4 lanes.

---

### The soft step: pairs across lanes

Two pairs can be solved together when they share no moving body. So the pairs are coloured, each taking the lowest of 64
colours that neither of its moving bodies has, and those of one colour are solved 4 or 8 at a time, with as many points
together as possible. Joints still go one at a time.

This changes the order pairs are solved in, and with it the result. The arithmetic is the same: against one pair at a time in
the same order (`lanes=1`), no step of five scenes put a body more than 1e-14 m elsewhere. What the order changes is small:

| measure | order found | by colour |
|---|---:|---:|
| stack of 10, top drift, mm | 1.8 | 2.3 |
| pyramid of 20 rows, top drift, mm | 1.9 | 3.0 |
| light box under one 100 times heavier, drift, mm | 0.009 | 0.038 |
| 40 stacks of 5 boxes, 4 mm rough, mean drift, mm | 1.69 | 0.98 |
| 20 pits of 48 hulls, mean drift, mm | 1.6 | 16.6 |
| 20 pits of 48 rough boxes, mean drift, mm | 3.8 | 1.9 |
| dropped stack of exact boxes, boxes when it falls | 19 | 21 |
| dropped stack of noisy boxes, the same, mean | 19.1 | 18.8 |

Legend: drift, lower is better; boxes in a dropped stack, higher is better. Cap manifold, speculative contacts. The pits' means
hang on one or two bodies that roll away: at 16.6 one body had moved 305 mm.

Box2D also solves the pairs with a static body last. Tried here, it was as fast, better on some sets of stacks and worse on
others, and let the light box drift 0.4 mm, so the plain rule stays.

---

### AVBD: bodies across lanes

AVBD already colours its bodies, so a colour's bodies go in lanes without changing the order, and the result is the same to
rounding. Each lane has its own sum over contacts, 6x6 system and move. A body's contacts are laid out as that body sees them,
so a sweep runs straight through memory. A pair between two bodies in lanes is held twice and its multipliers are worked out
twice, which is cheaper than finding the other copy.

One step differs by more, 7e-7 m: the pyramid's first, whose boxes touch at a gap of exactly 0. There a nudge of 1e-15 m
moves the solver without lanes by 1e-5 m.

Checking the lanes found an older fault. A contact that slides has its friction scaled to exactly the bound, and whether it
stuck was asked as "below the bound", so rounding decided. A contact that slid then started the next step as a sticking one
now and then. It has to be below the bound by a billionth now. Stacks, rows and tall stacks measure the same as before. A
chain dropped loose on a pile slides further: 77 mm after the first 6 s against 11, the median of 24 runs, though single
runs of either reach 450 mm and more.

Bodies with joints still go one at a time, and so does everything with `pointfriction` or `post`.

The other way is lanes across one body's own rows: its points four at a time, then its two friction and two rolling rows.
It needs no two bodies alike, but fills its lanes worse and has to sum across them at the end:

| scene | one at a time | across a body's rows | across bodies |
|---|---:|---:|---:|
| pyramid of 20 rows | 289 | 198 | 92 |
| pit of 48 hulls | 42 | 35 | 15 |
| mixed | 190 | 158 | 58 |

Legend: us per step spent summing the bodies' rows, 4 lanes, lower is better. Timed inside the solver, whose clock adds a
little to each.

So bodies across lanes it is. That way the sums are 3 times as fast, but AVBD as a whole gains less than the soft step. Much
of its step is not in the sweeps: building the contacts, their stiffnesses, the lanes themselves, the projection and the joint
trees. The next section takes those.

---

### AVBD outside the sweeps

A timer profile of the step alone showed two things. Much of the time went to moving records through memory: a
contact's memory took 1,888 bytes, most of it friction per point that the default doesn't use, and a pair's record 2,208. For
the pyramid's 590 pairs a step went through some 5 MB. And in the mixed scene a third of the time went to the joints.

The friction per point now has arrays of its own, which only `pointfriction` touches, and a pair's record is built where it
stays instead of being copied there. The record of what bounces is only kept when something can bounce.

The passes that hold the joints while overlaps are pushed apart went over every joint until the worst was within 0.1 mm, and
hit their limit of 20 passes in 73% of the mixed scene's steps, though 82% of the joints they looked at were within it.
Bodies that touch or hang together now make an island, and an island stops when it is within the limit itself.

Joint trees with loops through contacts are solved as one matrix. Its rows are now multiplied in lanes, and a body's six rows
are taken side by side, so that one doesn't wait for the other.

| scene | before | after | speedup |
|---|---:|---:|---:|
| pyramid of 20 rows | 342 | 315 | 1.09 |
| pit of 48 hulls | 57.6 | 55.1 | 1.05 |
| mixed | 440 | 376 | 1.17 |

Legend: AVBD us per step, 4 lanes, lower is better, clang on a Zen 5 core, built for AVX2, best of 3; speedup = before /
after, above 1 = faster. The first table of "In SIMD lanes" is from before this.

The pyramid, the pit, a free chain and bouncing bodies move bit for bit as before. In the mixed scene three groups change,
those where a chain hits something. Over 24 runs with starts nudged by up to a micrometre, the chain dropped on a pile moves
7 mm after the first 6 s against 86 (medians), and the other two the same or a little less. The joints open as far as
before, 0.31 mm on average.

Fetching the pairs' records ahead of time gave nothing. What is left is mostly the sweeps and the multipliers, 55% of the
pyramid's step.

Other layouts were tried and dropped. The sweeps already read lanes of x, of y and of z, but the pairs' records before them
are padded vectors, a point at a time. Three changes, each timed on one and the same step:

| layout | pyramid of 20 rows | pit of 48 hulls | mixed |
|---|---:|---:|---:|
| four points' geometry in lanes, built and given stiffnesses that way | -1.6% | 0% | -0.2% |
| a body's move and turn side by side | 0% | -0.5% | +0.6% |
| what only the multipliers' update reads apart from the sweeps' data | 0% | +0.9% | +0.8% |

Legend: change of AVBD's cycles per step, below 0 = faster, best of 4 to 6 rounds; differences under about 1% are noise.

Memory costs little here. With every sweep taken, a pyramid takes about 510 cycles a point while it fits the 1 MB L2 cache
(14 rows), and about 590 at 20 rows and more, up to 40. So no layout could gain more than some 15%, and only in large scenes.

---

## Watching the scenes

```
python explorations/solver/playback.py            records every scene, writes build/chains.html
python explorations/solver/playback.py --only grow records one kind of scene, keeps the rest
python explorations/solver/playback.py --page     writes the page again from the last recording
python explorations/solver/playback.py --clock    takes the CPU times again, writes the page
```

The page plays a scene's runs side by side: the free chains with the exact motion behind each, the
chains that touch things beside runs at 960 Hz, and the rest: boxes and hulls at rest, sliding,
rolling and tipping, hinges, doors and springs, on the cap manifold with speculative contacts. "Stacks built box by box" is
`grow` for the first stack, up to 75 boxes, with uneven hulls on both manifolds. The mixed scene has a
category of its own, "Everything at once", and is the one the page opens on.

Scenes that rest or keep moving run for 30 s, to show errors that build up; the ones that are over
sooner stop after 3 to 10 s. The exact motion of a longer chain is only sure for part of that: the
page says until when, which is where half the step puts the links 1% elsewhere.

Every scene has 7 runs: the soft step at the low, middle and high cost and AVBD at the middle and high ones ("Three levels
of cost"), and two fine runs at 960 Hz to compare them with, the soft step's and AVBD's with 10 iterations. The free chains have their exact motion in place of
the fine soft step. The runs are listed once, `page_runs` in `main.cpp`, which `mixed` uses too; the middle AVBD is
whatever `avbd.h` says. Other settings, such as slop, implicit Euler and 10 iterations, are only in
the tables.

Each run shows its CPU time per frame on one core, the solver's and the contacts' apart. The motion is
recorded several scenes at a time, which slows each by about half, so the times come from a second
pass that runs alone.

Two things the longer runs seemed to show were one fault and one misreading. Bent piles in slop mode are
fixed, above. The chain on springs with an end 100 times heavier ended at a gap of 405 mm where 960 Hz has
35 mm, but its motion is chaotic: it follows 3840 Hz for about 10 s, and after that the gap swings to
400 to 600 mm at any rate, so one instant says nothing.

---

## Changing solver mid-run

One solver runs for 4 s or more, then the other takes over (`swap`). The table is the half second after:
moved is how far any body got from where it was, speed the fastest any went, gap the largest joint gap,
energy the largest change in % of the swing's. The mean over 3 moments, 20 for the swinging chain; lower
is better. "alone" is the solver without a change at the same moments, "cold" throws the impulses away
at the change, and "asleep" changes while everything sleeps and wakes it a second later.

| scene | into | change | moved mm | speed mm/s | gap mm | energy % |
|---|---|---|---:|---:|---:|---:|
| stack of 10 | soft | alone | 0.65 | 1.4 | | |
| stack of 10 | soft | with impulses | 19.07 | 119.9 | | |
| stack of 10 | soft | cold | 20.24 | 207.6 | | |
| stack of 10 | soft | asleep | 19.08 | 119.5 | | |
| stack of 10 | AVBD | alone | 0.27 | 9.9 | | |
| stack of 10 | AVBD | with impulses | 13.31 | 57.9 | | |
| stack of 10 | AVBD | cold | 18.78 | 87.5 | | |
| stack of 10 | AVBD | asleep | 13.31 | 57.9 | | |
| pyramid, 20 rows | soft | alone | 0.37 | 1.3 | | |
| pyramid, 20 rows | soft | with impulses | 12.97 | 107.3 | | |
| pyramid, 20 rows | soft | cold | 15.85 | 299.8 | | |
| pyramid, 20 rows | soft | asleep | 12.97 | 107.4 | | |
| pyramid, 20 rows | AVBD | alone | 0.10 | 0.3 | | |
| pyramid, 20 rows | AVBD | with impulses | 6.46 | 28.5 | | |
| pyramid, 20 rows | AVBD | cold | 34.70 | 439.8 | | |
| pyramid, 20 rows | AVBD | asleep | 6.46 | 28.5 | | |
| hanging chain of 10 | soft | alone | 0.00 | 0.0 | 1.27 | |
| hanging chain of 10 | soft | with impulses | 2.20 | 41.9 | 1.35 | |
| hanging chain of 10 | soft | cold | 4.07 | 103.9 | 1.68 | |
| hanging chain of 10 | soft | asleep | 2.20 | 41.9 | 1.35 | |
| hanging chain of 10 | AVBD | alone | 0.00 | 0.0 | 0.68 | |
| hanging chain of 10 | AVBD | with impulses | 3.82 | 59.7 | 1.06 | |
| hanging chain of 10 | AVBD | cold | 3.86 | 64.6 | 1.04 | |
| hanging chain of 10 | AVBD | asleep | 3.82 | 59.7 | 1.06 | |
| swinging chain of 10 | soft | alone | | | 10.74 | 3.82 |
| swinging chain of 10 | soft | with impulses | | | 9.04 | 3.12 |
| swinging chain of 10 | soft | cold | | | 9.09 | 3.21 |
| swinging chain of 10 | AVBD | alone | | | 0.46 | 0.00 |
| swinging chain of 10 | AVBD | with impulses | | | 2.53 | 0.00 |
| swinging chain of 10 | AVBD | cold | | | 2.53 | 0.00 |

The impulses take away the kick, not the distance. The solvers rest at different depths: the stack's
top is 25.6 mm down under the soft step, whose springs need the overlap to carry the load, and 6.6 mm
under AVBD. A change moves it those 19 mm in the end whatever it starts from, but with the impulses it
goes there one and a half to fifteen times slower.

What sleeps through a change wakes as if it had been awake. At first it didn't: AVBD's starting stiffnesses come
from the bodies' masses ("AVBD's stiffness at a takeover", below), and a sleeping body's is set to 0. A hanging chain woke at
490 mm/s, not 60. Now they come from the mass that the body wakes with.

---

### More substeps, and the soft step's damping

At 22 substeps, with the springs following the substep rate, a change into the soft step jolts more. The
springs are 5.5 times faster, and so is their push on overlaps: a pyramid that AVBD left about 1 mm deeper per
row is thrown up. The damping ratio sets that speed and leaves the depth at rest alone.

| damping | stack of 10 mm/s | pyramid of 20 rows mm/s | out of 0.2 m, over mm |
|---:|---:|---:|---:|
| 5 | 135.7 | 769.8 | - |
| 10 | 85.5 | 540.9 | 49.0 |
| 20 | 46.0 | 328.0 | 21.0 |
| 35 | 33.6 | 203.3 | - |
| 55 | 25.1 | 133.9 | - |
| 80 | 19.1 | 93.2 | - |

mm/s: the fastest any body moved in the half second after AVBD handed over (`swap substeps=22 hertzshare=0.125
damping=X`). Over: how far above its resting height a box placed 0.2 m into the ground rose (`overlap`; - not
run). Lower is better.

The library takes 20. Everything that lies still in the mixed scene still does, tall stacks stand as high (10 of 10
noisy ones of 35, 6 of 40 against 5), and tipping and friction are unchanged. From 30 up, the pyramid of 12 rows creeps by
1.5 mm at 22 substeps where it didn't move, and a heavy box on a light one starts to rock.

For joints more damping gives little. At 4 in place of 2, a hanging chain moves at 92 mm/s after a change in
place of 122, and a swinging one gaps 0.72 mm in place of 0.50, so they keep 2.

---

### AVBD's stiffness at a takeover

The impulses alone were not enough for AVBD, which also starts with stiffnesses. From their usual start
a pyramid is kicked at about 470 mm/s and a hanging chain sags and bounces at 490. So they start at a
multiple of the two bodies' mass over the step squared: 2 for a contact's normal, 3 for its friction,
100 for a joint.

Stiffer looks as good or better after one change, and is wrong after many. With normals stiff enough to
hold each load at the depth it had, a pyramid crept apart as the solvers took turns, and one in six fell
within a minute. A joint at its cap turns the last iteration's small error into a force 150 times
the link's weight. AVBD corrects that in its next step, but a soft step that started from it opened gaps of
130 to 250 mm.

With the multiples above, and a change about every second for a minute:

| scene | with impulses | cold |
|---|---:|---:|
| stack of 10, sideways drift mm | 28.2 | 25.3 |
| pyramid of 20 rows, sideways drift mm | 25.0 | 90.7 |

The furthest any box got sideways in 56 s, the mean over 6 intervals between changes; lower is better.
Everything stands. Without changes it is 0 to 3 mm, so solvers that take turns that often still cost
something. Swinging chains of 5, 10 and 20 links keep the soft step's own gaps, 20, 26 and 64 mm at
most against 24, 27 and 59 without a change.

---

## The component map

The two solvers share one world and can be called on it in turn:

```cpp
find_contacts( w, contacts, scratch );
const uint32 *island = wake_islands( w, scratch );
soft_step( w, dt, soft_options, scratch );              // either this
avbd_step( w, avbd_state, dt, avbd_options, scratch );  // or this
sleep_islands( w, island, dt, sleep, scratch );
```

What is shared, and what each solver has for itself:

```
world          shared: bodies with poses, mass and inertia, joints, contacts, impulses, gravity
contact source shared: find_contacts, either manifold, and its options with the reach
matching       shared: each contact and point says which one of the last search it continues, and
               a solver fetches what it kept by that
islands        shared, outside the solvers: a sleeping body is static to them, and they only skip
               rows between two bodies without mass
impulses       shared: what each contact and joint gave body A over the step, in N s and N m s
memory         AVBD's own (avbd_state): multipliers, stiffnesses, sticking anchors, last moves. The
               soft step keeps nothing but the world's impulses
rows           each solver's own types and kinds: contact points, a manifold's friction, rolling,
               ball joint, hinge (two alignments and a limit side), and a spring as a soft ball
projection     inside AVBD's step; the soft step's soft contacts need their overlap
integration    the soft step's in world.h, AVBD's in its solve
stabilisation  the soft step's soft bias against AVBD's alpha
restitution    the same Box2D pass in both, on impulses after the soft step's substeps and on
               velocities from poses after AVBD's solve
scheduling     AVBD's colours of bodies; the soft step's colours of pairs when in lanes, else the order found
SIMD layouts   built inside each step from the shared world and stored back after: the soft step's
               pairs across lanes, AVBD's bodies across lanes
```

The world counts its contact searches, and AVBD's memory holds the count it last ran at. When it has
missed one, another solver ran in between and what it remembers is of another motion, so it starts
from the world's impulses instead ("Changing solver mid-run").

Each contact point has two numbers. One is what the next step starts from; for the soft step that is
its last substep's impulse times the substeps. The other is all that the point gave, a bounce too, for
the caller to read, say to play a sound by. They are the same at rest and differ at an impact.

Integration, stabilisation and restitution don't separate from the solve in AVBD, whose step is one
position-level solve, so they are options of each solver rather than components of their own.

---

## What it showed

The soft step holds a stack and a pyramid within a few mm, slides and bounces within a few percent
of the laws, and holds mass ratios of 1:100. It fails where it is expected to: at 1:1000, in joints
and contacts alike. The tall stack's sway is the solver's convergence: it falls 6 times at 8
substeps and 15 times at 16.

Speculative contacts and the slop are close. The slop drifts less in some stacks, but keeps every
resting pair 5 mm deep, creeps 10 times as far on the slope that should hold, and slides 5% too
far on the one that shouldn't.

The cap manifold is the better one for flat and nearly flat sides: the pyramid drifts a tenth to a
quarter as much as on the face manifold, and stacks of noisy boxes grow 1.6 to 2.3 times as high. With
its two fixes it holds nearly all round hulls too, and it is the default. Building its points costs about 3 times as
much on moving boxes and 13 to 15 times on moving hulls of hundreds of vertices.

AVBD with a derived set of parameters holds the mass ratios the soft step fails, in contacts and
joints, follows the friction law more closely and holds a tall stack still. Its parameters are
not physical as the paper gives them. Scaled by the row's effective mass, no one scaling held
both the pyramid and the mass ratios at 10 iterations; scaled per side, by each body's own mass
over its row count, it holds both, at some cost to the chain's swing and the face manifold's hull
stacks. At the same solver time it beat the soft step with fixed frequencies, but the soft step with its
frequencies scaled to the substep rate matched or beat it everywhere until AVBD got the plain
work cuts the soft step had from Box3D; with them the two are close, each winning some scenes.

Step 4 gave AVBD the engine pieces it lacked, and two changes of its own did most for it: alpha
split by job, and overlaps projected apart before the solve, with the speed gained inside them
taken back. Together they took its resting scenes from about a millimetre to hundredths of one,
its chain's gaps to a third, and a deep overlap from a 2 s crawl or an 82 mm fling to a clean
0.05 s. The projection also showed how the carried force works: without it, the carried share
had to fall with fewer iterations, because last step's force still pushed on an overlap that was
gone. With it the force is mostly the weight, and a share of 0.95 seemed right at any count, until
runs of 30 s showed a tall pyramid sway loose. Contacts now follow the rule up to 0.9, and the
projection leaves the overlap that stands in for the rest. The soft step
can't take the projection, since its soft contacts carry their load through the overlap. At the same
solver time the two stay close, AVBD now winning the pyramid at small budgets and the soft step
keeping the chain's energy.

The chain's lost energy was the integration step, not the solve. Implicit Euler damps the chain's
fast swinging whatever the iterations. BDF2, with each joint tree solved as one block, keeps it, at
the price of a plain iteration, and measured against the exact motion a chain of 20 equal links now
stays closer than the soft step's. Where chains touch things, an impact takes one step of implicit
Euler and BDF2 goes on after it. Watching the runs side by side found what no table had: a rolling
resistance that held boxes back from falling over, and a pyramid that only fails after 10 s.
