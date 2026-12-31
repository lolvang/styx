# Benchmark: simulation

Long-running jobs a program does, such as many frames of a scene or many timesteps of a physics
world, timed per SIMD level against scalar code as [`chains/`](../chains/README.md) does. A chains
kernel is a small computation, all of them weigh about the same, and they run as a suite. A
simulation is run on its own, chosen by name, and may take seconds: it decides its own length.
Simulations of one job done different ways report each way as a row, so the table compares them.

Every row is reported alone, in ns per its own unit (a point, a body, a timestep). Nothing is
averaged or summed across rows or simulations, since they measure different things. There are no
per-operation costs as in chains: the point is the whole job.

## Running

```sh
python build.py simulate -l
python build.py simulate local-to-world
python build.py simulate local-to-world,name-map --runs 5
```

```bat
python build.py simulate local-to-world --runs 5 -Dcompiler=msvc
```

A name is required: a comma-separated list of exact names from the table below (`-l` lists
them). Spaces around the names don't count, and a name given twice runs once. An unknown name
makes every program print the names and fail. `--runs` sets the timed runs (default 3). The
programs take the same arguments: `simulation-v3-x86_64_v3.exe local-to-world --runs 5`, and
`-l` lists.

The step is not part of `python build.py bench`, which runs the suite benchmarks. Its builds and output
are those of the other benchmarks: every level this machine has, each for its oldest CPU, next to
scalar code for the same CPU, put side by side by `simd_paths/compare.cpp`. Ten programs run, one
after another, so a simulation's total time is about ten times one program's.

## How it is timed

A run is the whole simulation, never part of it. Before each run the simulation sets up its state
again, untimed, so it may change its data as it goes: delete objects that left the world, repack
memory. The runs repeat (`--runs`) and the fastest counts. With several runs the first, cold
one (caches, branch predictors, clock speed) doesn't count; a simulation long enough to need only
one run is long enough for the cold start not to matter much.

A note per simulation and precision gives the number of runs and how long the runs took, so a
simulation's length can be checked against what was intended.

## Writing a simulation

A simulation is a function per precision that calls the runner once per row with the row's name,
the type whose code does most of the work (for the code column), its units per run, a setup
function and the run itself. Add it to the `SIMULATIONS` table with a name and a line saying what
it does, and to the table below.

Keep the optimiser from removing work: random inputs, every result stored, a compiler barrier
(`SIM_CLOBBER`) after every frame, the outputs checksummed. Turn vectorisation off on the loops
(`SIM_NO_VECTORIZE`), so a scalar build times the scalar code. Check the results against a plain
reference and print a note when they are off.

Copy what the loops read out of a struct passed by reference into locals first. Otherwise the
compiler loads each field again after every store (the store might have changed it), and each
such load waits on the store when the CPU can't rule out an overlap. In local-to-world this made
one row 0.41 or 0.74 ns per point depending only on where the struct lay on the stack; with
locals it is 0.33.

## Simulations

| Name | Rows | Unit | What it does |
|---|---|---|---|
| `local-to-world` | stored mat4, rotate, rotate_fast, quat to mat4; 1, 8 and 64 points per object | ns per point | a mesh drawn as many objects, moved to world space for 8192 frames |
| `entity-map` | build, find, iterate, iterate with a quarter erased; `col::hash_map` and `std::unordered_map`; 4,096 and 262,144 entities | ns per entity | entities by 64-bit id, moved through the map |
| `name-map` | build, find hit, find miss; `col::hash_map` and `std::unordered_map` with styx's hash and with `std::hash`; 1,024 and 65,536 names | ns per name | entities by name |
| `physics-pyramid` | for the soft step and AVBD: pairs, contacts, solver with 4 and 8 lanes | ns per moving body and step | a pyramid of 210 boxes at rest, 240 steps |
| `physics-pit` | as above | ns per moving body and step | 216 boxes, balls and hulls dropped into a pit |
| `physics-chain` | as above | ns per moving body and step | 10 chains of 20 capsules swinging, without contacts |
| `physics-mixed` | as above | ns per moving body and step | 384 bodies of every kind, in piles, chains, on hinges and springs and alone |
| `physics-worlds` | stacks, asleep, flying; 1,000, 10,000 and 100,000 bodies, up to 10,000 also all with all | ns per body and step | the search for pairs, `find_pairs` and `update_boxes`, as a world grows |
| `physics-storm` | 100 replaced, pairs, contacts, solver | ns per body and step | 8,000 fast bodies in a whirl over a town of 2,000 static boxes, 100 of them replaced each step |
| `physics-threads` | mixed, heap, stacks, storm: pairs and boxes, contacts and each solver without a pool and on 2 to 16 threads | ns per body and step | whole steps with either solver, the search for pairs and contacts and the solver shared by the threads of a pool |
| `physics-scenes` | houses, dominoes, hills, landslide, stairs, mixers, rubble, pyramid: pairs and boxes, their longest step, contacts, sleep and seams, the soft step, without a pool and on 8 threads | ns per body and step | whole steps of scenes like the demos in `explorations/scenes`, with 2,200 to 9,300 bodies |

local-to-world is instancing: one mesh of N points in local space (N = 1, 8, 64), drawn as
2048 / N objects, each placed by a unit quaternion q and a translation t. Each frame moves all
2048 points to world space, p' = R p + t, in one of four ways:

| Row | Per point |
|---|---|
| mat4 | `vec3( m * vec4( p, 1 ) )`, with the pose kept as a mat4 per object |
| rotate | `rotate( p, q ) + t` |
| rotate_fast | `rotate_fast( p, q ) + t` |
| quat to mat4 | `mat4( q, t )` once per object, then as mat4 |

At one point per object the conversion to a matrix is paid for every point; at 64 it is shared.
A run takes 5-80 ms, so the whole step takes about 20 s with clang and 30 s with MSVC.

## Results (2026-12-08, Ryzen 9 9950X3D, 3 runs)

Level code, both compilers, 1 and 64 points per object (8 points lies close to 64):

| compiler, precision, row | v1 | v2 | avx | v3 | v4 |
|---|---|---|---|---|---|
| clang float, 1 point: mat4 | 1.31 | 1.07 | 1.05 | 0.78 | 0.59 |
| clang float, 1 point: rotate | 1.65 | 1.57 | 1.52 | 1.36 | 1.38 |
| clang float, 1 point: rotate_fast | 1.27 | 1.16 | 1.11 | 0.99 | 1.00 |
| clang float, 1 point: quat to mat4 | 3.57 | 3.35 | 3.33 | 3.16 | 2.50 |
| clang float, 64 points: mat4 | 1.10 | 0.98 | 1.03 | 0.34 | 0.32 |
| clang float, 64 points: rotate | 1.45 | 1.33 | 1.32 | 1.16 | 1.16 |
| clang float, 64 points: rotate_fast | 1.10 | 1.01 | 1.00 | 0.85 | 0.85 |
| clang float, 64 points: quat to mat4 | 1.14 | 1.02 | 1.08 | 0.41 | 0.37 |
| clang double, 1 point: mat4 | 1.35 | 1.32 | 1.16 | 0.89 | 0.84 |
| clang double, 1 point: rotate | 2.47 | 2.43 | 2.18 | 1.56 | 1.56 |
| clang double, 1 point: rotate_fast | 1.87 | 1.82 | 1.75 | 1.09 | 1.09 |
| clang double, 1 point: quat to mat4 | 3.24 | 3.25 | 3.20 | 2.94 | 3.16 |
| clang double, 64 points: mat4 | 1.07 | 1.06 | 1.10 | 0.40 | 0.38 |
| clang double, 64 points: rotate | 2.22 | 2.14 | 1.84 | 1.30 | 1.30 |
| clang double, 64 points: rotate_fast | 1.59 | 1.58 | 1.45 | 0.92 | 0.91 |
| clang double, 64 points: quat to mat4 | 1.12 | 1.11 | 1.14 | 0.46 | 0.46 |
| MSVC float, 1 point: mat4 | 1.85 | 1.11 | 1.28 | 1.16 | 0.98 |
| MSVC float, 1 point: rotate | 1.87 | 1.84 | 1.57 | 1.35 | 1.36 |
| MSVC float, 1 point: rotate_fast | 1.21 | 1.29 | 1.14 | 0.99 | 1.01 |
| MSVC float, 1 point: quat to mat4 | 3.52 | 3.29 | 3.30 | 5.50 | 3.72 |
| MSVC float, 64 points: mat4 | 1.12 | 0.99 | 1.01 | 0.85 | 0.80 |
| MSVC float, 64 points: rotate | 1.60 | 1.60 | 1.53 | 1.31 | 1.31 |
| MSVC float, 64 points: rotate_fast | 1.15 | 1.16 | 1.09 | 0.94 | 0.94 |
| MSVC float, 64 points: quat to mat4 | 1.12 | 1.06 | 1.06 | 0.95 | 0.75 |
| MSVC double, 1 point: mat4 | 1.85 | 1.87 | 1.08 | 1.18 | 1.18 |
| MSVC double, 1 point: rotate | 2.52 | 2.54 | 2.18 | 1.48 | 1.46 |
| MSVC double, 1 point: rotate_fast | 2.23 | 2.16 | 1.95 | 1.11 | 1.10 |
| MSVC double, 1 point: quat to mat4 | 3.56 | 3.52 | 3.18 | 4.87 | 4.10 |
| MSVC double, 64 points: mat4 | 1.39 | 1.39 | 1.01 | 0.82 | 0.82 |
| MSVC double, 64 points: rotate | 2.17 | 2.17 | 2.11 | 1.42 | 1.43 |
| MSVC double, 64 points: rotate_fast | 1.94 | 1.93 | 1.90 | 1.03 | 1.04 |
| MSVC double, 64 points: quat to mat4 | 1.42 | 1.42 | 1.07 | 0.88 | 0.88 |

Legend: ns per world point, level code, lower is better. The scalar times and speedups are in the
benchmark's own output.

With many points per object, converting the quaternion to a matrix once and multiplying is the
fastest way at v3 and v4: from 8 points the conversion is mostly paid off, and at 64 points
`quat to mat4` costs about what a stored matrix does, about half of `rotate_fast` with clang
(0.37-0.46 against 0.85-0.92 ns) and a little less with MSVC. Below v3 the matrix product gains
less, and `rotate_fast` and the matrix are about level.

With one point per object the conversion dominates: `mat4( q, t )` and one product cost 2.5-4.1
ns (MSVC v3 aside) where `rotate_fast` costs 1.0-2.2. For a lone point, rotate the vector; for
many points under one pose, convert. `rotate_fast` beats `rotate` everywhere except that MSVC
double at v1-avx gains little (it is about level with the scalar code there, see
`explorations/quat_rotate`).

MSVC at v3 is the outlier for one point per object (4.9-5.5 ns, the scalar v3 build as well): it
calls the conversion instead of inlining it and spills the transposed rows of `mat4f`'s m*v. The
conversion used to write its elements to an array and was 12.4 ns there; it now returns the
matrix by value (`src/vecmath/conversions.inl`).

## The map simulations

entity-map and name-map time styx's hash map the way game and simulation code uses one: entities kept in a map, looked up and moved every frame. The map is what they measure; the vector work per entity (the position moved by the velocity) is the least that uses every lookup's result. Each row has `col::hash_map` next to `std::unordered_map` in the same program, so both compilers show where the map stands against their own standard library. They live in `maps.h`.

entity-map keys the entities by random 64-bit ids. A build row fills many maps of the size from empty, so it includes the map's growth. A find row looks up a quarter of the entities per frame in random order and moves each one. An iterate row moves every entity, and then again after a random quarter were erased.

name-map keys them by names of 6 to 20 characters, as a scene or a configuration is looked up by name. The lookups use copies of the names elsewhere in memory, so every hit compares bytes, and the misses are other names of the same lengths. The std maps run once with styx's string hash, which leaves only the map to compare, and once with `std::hash`, which is what std code gets.

The std maps use the standard allocator and each `col::hash_map` an arena of its own. Every kind of map makes the same updates in the same order, so the entities must end bitwise equal, and a note says so when they don't.

The step's ten programs take about 5 minutes for these two with clang (about 30 s each at 3 runs). Map code doesn't change with the SIMD level, so one level's program is enough to compare the compilers:

```bat
build\msvc\simulate\simulation-v3-x86_64_v3.exe entity-map,name-map --runs 5
```

### What they found (2026-12-11, Ryzen 9 9950X3D, v3 level, pinned to one core)

They were written to look at two weak points the map's first timings had shown on MSVC: iteration, and finds with string keys. Both were MSVC leaving small functions on the hot path as calls.

| row (float) | clang before → after | MSVC before → after | MSVC std::unordered_map |
|---|---|---|---|
| iterate, 4,096 entities | 0.46 → 0.45 | 1.28 → 0.71 | 2.31 |
| iterate, 4,096 entities, 1/4 erased | 0.54 → 0.54 | 1.32 → 0.70 | 2.37 |
| find hit, 1,024 names | 10.5 → 7.0 | 13.6 → 7.0 | 9.1 (same hash) |
| find miss, 1,024 names | 3.4 → 3.5 | 4.4 → 3.4 | 4.0 (same hash) |
| find hit, 65,536 names | 34 → 23 | 48 → 24 | 42 (same hash) |
| find by id, 4,096 entities | 2.7 → 2.6 | 2.7 → 2.7 | 2.4 |

Legend: ns per entity or name, lower is better; before is 3 runs, after 5, the fastest counting. The rows at 262,144 entities and 65,536 names wait on memory and vary by 10-30% from run to run.

Iteration: MSVC called the iterator's step for every entry and kept the iterator in memory. The step is now forced inline (`STYX_FORCE_INLINE`), which keeps the iterator in registers. clang already inlined it, so its code is unchanged. Splitting the step into an inline fast path and a separate slow path did as well on MSVC but cost clang 0.04 ns on the dense rows, so the step stays one function. MSVC still lays out the loop with more taken branches than clang, the rest of the gap.

String finds: a hit compared the key with a call to `memcmp`, which cost both compilers about 3 ns, and MSVC also called the hash out of line, passing the text through memory. Texts of up to 32 bytes are now compared by `==` itself, in two or four overlapping 8-byte words (or two 4-byte words, or three bytes), and the string hash is forced inline. The comparison has no loop: written as a loop, clang vectorised it and set it up in front of the map's probe, which made every find 0.8 ns slower, misses included. Longer texts still go to `memcmp`.

Finds by integer id were already level with the std maps on a hit in cache; misses and the rows that wait on memory favour the col map, since its probe reads one 8-byte slot where std follows a list of nodes. Building is 2-7 times faster than std on both compilers (the least for 65,536 names, the most for 4,096 entities): the map grows into its arena with no allocation per entry.

## Results: physics (2026-12-28, Ryzen 9 9950X3D, 3 runs)

One world stepped at 60 Hz with the default options, on one thread, with nothing asleep. The soft
step takes 22 substeps, AVBD up to 6 iterations. The builds are clang's, for each level's oldest
CPU.

| scene | part | scalar | v1 | v3 | v4 | v4, 8 lanes |
|---|---|---:|---:|---:|---:|---:|
| pyramid, 210 boxes | pairs | 78 | 55 | 41 | 38 | - |
| pyramid | contacts, soft step | 485 | 560 | 391 | 401 | - |
| pyramid | contacts, AVBD | 630 | 706 | 519 | 538 | - |
| pyramid | soft step | 3240 | 3129 | 1968 | 1899 | 1541 |
| pyramid | AVBD | 2013 | 2667 | 1519 | 1531 | 1363 |
| pit, 216 bodies | pairs | 206 | 156 | 108 | 104 | - |
| pit | contacts, soft step | 1130 | 1242 | 950 | 920 | - |
| pit | contacts, AVBD | 1285 | 1436 | 1146 | 1093 | - |
| pit | soft step | 1701 | 1605 | 1022 | 987 | 772 |
| pit | AVBD | 1561 | 2170 | 1202 | 1068 | 1239 |
| 10 chains of 20 | pairs | 128 | 91 | 79 | 75 | - |
| 10 chains of 20 | soft step | 1870 | 1966 | 1716 | 1671 | 1678 |
| 10 chains of 20 | AVBD | 743 | 807 | 601 | 621 | 591 |
| mixed, 384 bodies | pairs | 108 | 81 | 61 | 62 | - |
| mixed | contacts, soft step | 438 | 453 | 362 | 361 | - |
| mixed | contacts, AVBD | 499 | 489 | 408 | 423 | - |
| mixed | soft step | 1843 | 1716 | 1221 | 1186 | 990 |
| mixed | AVBD | 1330 | 1440 | 1010 | 1059 | 982 |

Legend: ns per moving body and step, lower is better. The solvers' rows are the solver alone; a step
is the pairs, the contacts and the solver together. The scalar column is built for v3's oldest CPU.
That CPU has FMA, which v1's doesn't, so v1 can be the slower of the two. -: the lanes change only
the solver.

At v4 a step of the mixed world takes 0.54 ms with the soft step in 8 lanes and 0.57 ms with AVBD,
the pairs and the contacts included. Eight lanes gain most where many contacts can be solved
together: 19 % in the pyramid for the soft step and 11 % for AVBD, and nothing for the chains, which
have no contacts. AVBD in the pit is slower with 8. Bodies hit each other there in most steps, and
AVBD takes a step with hits in three times as many passes.

MSVC's solvers take 1.09 to 1.23 times as long as clang's with the soft step, and 1.15 to 1.34 times
with AVBD (v4, 4 lanes).

### Many bodies

| world | scalar | v1 | v3 | v4 | v4, MSVC |
|---|---:|---:|---:|---:|---:|
| stacks, 1,000 bodies | 54 | 54 | 32 | 27 | 35 |
| stacks, 1,000 bodies, all with all | 407 | 320 | 174 | 166 | 176 |
| stacks, 10,000 bodies | 58 | 60 | 33 | 32 | 39 |
| stacks, 10,000 bodies, all with all | 3648 | 2302 | 1407 | 1442 | 1245 |
| stacks, 100,000 bodies | 71 | 83 | 53 | 51 | 55 |
| asleep, 1,000 bodies | 0.05 | 0.05 | 0.05 | 0.05 | 0.04 |
| asleep, 1,000 bodies, all with all | 370 | 227 | 151 | 138 | 117 |
| asleep, 10,000 bodies | 1.5 | 1.3 | 1.3 | 1.3 | 1.2 |
| asleep, 10,000 bodies, all with all | 3505 | 2345 | 1318 | 1343 | 1159 |
| asleep, 100,000 bodies | 7.6 | 6.5 | 6.4 | 6.5 | 6.2 |
| flying, 1,000 bodies | 119 | 86 | 64 | 76 | 67 |
| flying, 1,000 bodies, all with all | 379 | 254 | 140 | 143 | 114 |
| flying, 10,000 bodies | 130 | 98 | 72 | 73 | 77 |
| flying, 10,000 bodies, all with all | 3490 | 2309 | 1314 | 1428 | 1129 |
| flying, 100,000 bodies | 143 | 128 | 86 | 90 | 89 |
| storm: 100 replaced | 26 | 25 | 24 | 23 | 20 |
| storm: pairs | 240 | 208 | 175 | 187 | 178 |
| storm: contacts | 672 | 633 | 572 | 560 | 645 |
| storm: solver, 4 lanes | 558 | 567 | 423 | 425 | 469 |

Legend: ns per body and step, static bodies too, lower is better; times the bodies it is the time
per step, so 100,000 in stacks take 5.1 ms at v4. The columns are as above, and the last is MSVC's.
All with all is a world without a broad phase, which compares every body with every other. The
storm's solver is the soft step in 4 lanes.

With a broad phase the time per body hardly grows from 1,000 to 10,000 bodies. At 100,000 the bodies
no longer fit in the cache. Without one it grows with the number of bodies: at 1,000 it takes twice
as long for flying bodies and six times for stacks, at 10,000 about 20 and 45 times. Each of those
rows is checked to have found as many pairs as the one with a broad phase.

`physics-worlds` takes about 10 s a run in each of the step's ten programs, most of it untimed:
whole steps are taken in between.

### Scenes

| scene | bodies | pairs and boxes | pairs, longest step | contacts | sleep and seams | soft step |
|---|---:|---:|---:|---:|---:|---:|
| houses | 5,473 | 79 -> 25 | 226 -> 66 | 1224 -> 244 | 33 -> 31 | 1653 -> 356 |
| dominoes | 4,801 | 8.8 -> 3.9 | 113 -> 41 | 164 -> 28 | 3.4 -> 3.4 | 204 -> 49 |
| hills | 9,321 | 8.1 -> 2.9 | 41 -> 19 | 140 -> 20 | 8.3 -> 8.3 | 106 -> 45 |
| landslide | 4,462 | 205 -> 57 | 303 -> 85 | 3025 -> 470 | 33 -> 32 | 1239 -> 268 |
| stairs | 2,217 | 91 -> 25 | 258 -> 98 | 101 -> 19 | 12 -> 12 | 2388 -> 400 |
| mixers | 3,889 | 127 -> 37 | 358 -> 158 | 1414 -> 209 | 19 -> 18 | 895 -> 199 |
| rubble | 4,000 | 141 -> 31 | 207 -> 55 | 224 -> 33 | 0.92 -> 0.93 | 225 -> 40 |
| pyramid settling | 4,901 | 56 -> 16 | 345 -> 81 | 518 -> 230 | 45 -> 44 | 2061 -> 429 |
| pyramid asleep | 4,901 | 0.00 -> 0.01 | 0.04 -> 0.04 | 0.01 -> 0.01 | 0.01 -> 0.00 | 0.14 -> 0.15 |
| pyramid blown up | 4,901 | 210 -> 74 | 590 -> 291 | 1952 -> 286 | 21 -> 20 | 824 -> 176 |

Legend: ns per body and step, static bodies too, without a pool -> on 8 threads, lower is better;
2026-12-29, v4, clang, each step the fastest of 3 runs, on 8 cores, a thread on each, that are kept
awake. The steps are taken with sleep, but in the rubble, and with seams.

The mixers had crosses of two bodies then. They are one body of three parts now, 16 bodies fewer.

There are as many threads as cores, so the numbers show how well the work is shared. More threads
than that share cores, which `physics-threads` shows with 16 on the same 8. Let the program use one
CPU per core only. If it may use both, two threads can end up on one core, and the solver took 23 to
35 % longer in the pyramid.

The storm was made to try the search for pairs hard. These are closer to what a game has, and
there the search is only 2 to 5 % of a step on one thread, 6 % after the blast, and a quarter in the
rubble, where little touches. Contacts and the solver take the rest: contacts where rocks and
bricks lie in heaps, the solver in the stairs, with their 2,000 joints, and in the pyramid.

The search varies by up to 8 % between two runs of the same program. So a change to the trees that
gains a few percent doesn't show here in time. Count the nodes that the searches visit instead,
which has no noise.

A pyramid put down with gaps is a hard case for falling asleep: parts of it do and are woken again,
until all of it sleeps after about 8 s. Asleep it costs next to nothing.

The longest step for the contacts in the pyramid takes 4 ms on 8 threads, when all of it wakes, and
16 to 20 ms on one, just after the blast. While it settles, the contacts gain less from threads than
elsewhere, as reading and writing them takes most of the time.

One run of all scenes takes about a minute, without a pool and with one.

### Several threads

| world | part | alone | 2 threads | 4 | 8 | 16 |
|---|---|---:|---:|---:|---:|---:|
| mixed, 384 bodies | pairs and boxes | 70 | 49 | 44 | 40 | 40 |
| | contacts | 391 | 260 | 173 | 110 | 93 |
| | soft step | 1132 | 1015 | 966 | 894 | 905 |
| | AVBD | 770 | 660 | 619 | 596 | 557 |
| heap, 3,005 bodies | pairs and boxes | 200 | 127 | 102 | 76 | 63 |
| | contacts | 1500 | 895 | 520 | 282 | 151 |
| | soft step | 1205 | 846 | 598 | 354 | 250 |
| | AVBD | 1392 | 1115 | 805 | 548 | 382 |
| stacks, 10,000 bodies | pairs and boxes | 46 | 31 | 31 | 24 | 20 |
| | contacts | 203 | 146 | 117 | 91 | 73 |
| | soft step | 919 | 605 | 419 | 229 | 129 |
| | AVBD | 647 | 415 | 373 | 277 | 221 |
| storm, 10,001 bodies | pairs and boxes | 163 | 103 | 83 | 63 | 53 |
| | contacts | 468 | 265 | 148 | 82 | 46 |
| | soft step | 409 | 244 | 163 | 104 | 61 |
| | AVBD | 155 | 90 | 71 | 47 | 33 |

Legend: ns per body and step, static bodies too, lower is better; v4, clang, the fastest of 18 runs,
or of 15 for the pairs, on 8 cores with 16 threads that are kept awake. "Alone" is without a pool.
The steps are taken without sleep and seams.

The search for pairs, with the boxes it needs, goes 3 times as fast on 16 threads in the heap and
the storm. The threads share the look at the bodies, the search in the trees and the last check of
each pair, which together were 75 to 80 % of the time. What is left on one thread is mostly keeping
the trees good: in the storm rebuilding them takes 0.2 ms a step, and refitting their boxes 0.08.
The kept pairs are also sorted and merged by one thread.

The search goes about 10 times as fast on 16 threads in the heap and the storm. Stacks gain 3 times:
a contact is quick to compute there and is 2,160 bytes, so the threads wait for memory. Smaller or
larger rounds didn't change that by more than the noise, or cost elsewhere.

Copying only the points that a contact has does help. The table is from before that:

| contacts of | alone, before | alone, now | speedup | 8 threads, before | 8 threads, now | speedup |
|---|---:|---:|---:|---:|---:|---:|
| stacks | 206 | 145 | 1.42 | 69 | 58 | 1.19 |
| the pyramid, settling | 576 | 475 | 1.21 | 248 | 217 | 1.14 |

Legend: ns per body and step, lower is better; speedup = before / now, above 1 is faster. Medians,
with games running on the other half of the processor, so not to be compared with the table above.
The houses gain 7 % on 8 threads; the rest changes by about the noise, up to 4 %. Alone, the copying
by itself made these two 5 to 9 % slower, as the processor no longer saw what comes next: there the
gain is from asking for the contacts ahead.

Tried without a gain worth its code: vectors of 24 bytes instead of 32 in the parts that only the
next search reads, and writing those parts over the last step's.

The soft step goes 7 times as fast in the stacks and the storm, and 5 times in the heap, whose
contacts need 11 colours, the last ones with few contacts each. In mixed most colours are too few
contacts to share. A loop is shared from four threads' worth of 4 groups of contacts,
4 joints or 64 bodies: sharing loops of only two made the solver take a quarter longer in the scene
`dance`, with its 22 bodies.

AVBD goes 4 times as fast in the heap, 3 times in the stacks and 5 times in the storm. Its sweeps
take only about 30 to 50 % of its time alone. The loops before and after them, over bodies, contacts
and pairs, take as much, so sharing the sweeps by themselves would give at most twice the speed.
Pushing overlaps apart, colouring and grouping are still done on one thread, but only for the bodies
that touch something or have a joint. In the storm that is one in fourteen, and going over all of
them instead made the solver take 1.4 times as long on 16 threads. A thread has at least one group
of bodies, 8 pairs or 16 joints to update: with 4 joints the solver took a fifth longer in `dance`.

In the stacks AVBD's threads also wait for memory. The bodies' rows are therefore built straight
from the contacts and stored straight back. With a copy of every contact's points and a record of
2,144 bytes for each pair in between, as it was at first, the solver took 1.4 times as long in the
stacks and 1.2 times in the heap, on one thread as on 16.

A run varies by 5 % and more from one time to the next, the stacks the most, and 2 threads more
than that, as they may get one core or two: compare two programs by turns, with one of them in
twice, to see how much is noise.

Each part of a contact lies in an array of its own, so that a pass reads only what it needs. While
a contact was one struct of 2,432 bytes, the search took 1.2 to 1.3 times as long in the stacks,
up to 1.1 times in the heap, and the same in the storm. The solver didn't change by
more than the noise.

A note says if the bodies end anywhere else than without a pool. They never have.
