# Attributions

The outside sources styx is built on: code and constants taken from other projects, the papers and talks its algorithms follow, and the engines whose designs it learned from.

The list was put together in December 2026 from the source, the documentation, the design notes and the git history. The first commits, from 2020, name no sources, so something from then may be missing.

## Adding to this file

Add a source in the same change that uses it. Say what was used, where it is in styx, and which kind it is:

- **Taken**: code or constants from the source are in styx, as they were or adapted. Give the licence, and include its notice if it asks for that.
- **Followed**: styx's own code, written from the description of an algorithm.
- **Learned from**: an idea, a default value or a design choice, with no code taken.

## Taken: code and constants

### Catch2

The test framework, version 2.11.1, unchanged as one header in `test/catch.hpp`. Only the tests use it; the library doesn't.

Copyright (c) 2019 Two Blue Cubes Ltd. [Boost Software License 1.0](https://www.boost.org/LICENSE_1_0.txt), from [github.com/catchorg/Catch2](https://github.com/catchorg/Catch2). The header names the smaller works bundled inside it.

---

### libccd

MPR's portal discovery and refinement in `src/geometric/helpers/mpr_helpers.inl` were written after libccd's `src/mpr.c`, by Daniel Fiser. The step that replaces a corner of the portal makes the same choices in the same order. The tolerances, the handling of flat shapes, the depth and the contact points are styx's own.

BSD 3-clause licence, from [github.com/danfis/libccd](https://github.com/danfis/libccd). Its notice is at the top of `mpr_helpers.inl`, and so in the single headers that have MPR.

---

### Cephes

The polynomial coefficients of sine and cosine, and the reduction and coefficients of atan2, come from the Cephes Mathematical Library by Stephen L. Moshier. They are in `src/vecmath/helpers/sincos.inl` and `src/vecmath/atan2.inl`, and in the `sincos` and `atan2` explorations. The range reductions of sine and cosine in the library are styx's own; the exploration also has Cephes's.

From [netlib.org/cephes](https://www.netlib.org/cephes/), whose readme says the code may be used freely, without support or guarantee.

---

### splitmix64

The generators in `styx::split_mix`, in `src/util/random.inl`, are splitmix64, and its scrambling also turns `xor_shift`'s seeds into states. The same scrambling, two multiplications and three shifts, finishes the hash of map keys and strings in `src/collections/helpers/str_helpers.inl`. The whole generator makes test data in the `arena_map` and `arena_string` explorations and the `simulation` benchmark.

The C version is by Sebastiano Vigna, dedicated to the public domain: [prng.di.unimi.it/splitmix64.c](https://prng.di.unimi.it/splitmix64.c). The generator is from Guy L. Steele Jr., Doug Lea and Christine H. Flood, "Fast splittable pseudorandom number generators", OOPSLA 2014, [doi:10.1145/2660193.2660195](https://doi.org/10.1145/2660193.2660195).

---

### Real-Time Collision Detection

The tests check GJK against the closest point on a triangle (section 5.1.5) and the distance between two segments (5.1.9) from Christer Ericson, *Real-Time Collision Detection*, Morgan Kaufmann, 2005. They are in `test/geometric/gjk_test.h`. Two kernels in `benchmarks/chains` use sections 3.4 and 5.1.2.

## Followed: algorithms in the library

### Union-find

`styx::algo::disjoint_sets` in `src/algo/disjoint_sets.inl` shortens its paths by halving, after Robert E. Tarjan and Jan van Leeuwen, "Worst-case Analysis of Set Union Algorithms", Journal of the ACM 31(2), 1984, [doi:10.1145/62.2160](https://doi.org/10.1145/62.2160).

---

### Sorting

`quick_sort` in `src/algo/sort.inl` splits its pieces as C. A. R. Hoare, "Quicksort", The Computer Journal 5(1), 1962, [doi:10.1093/comjnl/5.1.10](https://doi.org/10.1093/comjnl/5.1.10), with random pivots as he suggests. `radix_sort_in_place` is the American flag sort of Peter M. McIlroy, Keith Bostic and M. Douglas McIlroy, "Engineering Radix Sort", Computing Systems 6(1), 1993. The input made against a pivot from three fixed places, in `test/algo/sort_test.h`, is after David R. Musser, "Introspective Sorting and Selection Algorithms", Software: Practice and Experience 27(8), 1997.

---

### Random generators

`styx::xor_shift` in `src/util/random.inl` builds on George Marsaglia's xorshift, "Xorshift RNGs", Journal of Statistical Software 8(14), 2003, [doi:10.18637/jss.v008.i14](https://doi.org/10.18637/jss.v008.i14).

The 32-bit generator's constants are the author's own choice from 2020, inspired by several references found online that weren't written down. No published generator with the same ones was found when this list was made.

The 64-bit generator is xorshift64\*, from Sebastiano Vigna, "An experimental exploration of Marsaglia's xorshift generators, scrambled", [arXiv:1402.6246](https://arxiv.org/abs/1402.6246). Multiplying the output but not the state, in both, is from there too. Until December 2026 it was a variant of the author's own.

The generator in `benchmarks/mixed/generate.cpp` is xorshift64\* as published.

---

### Matrix inverse

The 4x4 inverse by 2x2 blocks, at every CPU level, follows Eric Zhang, ["Fast 4x4 Matrix Inverse with SSE SIMD, Explained"](https://lxjk.github.io/2017/09/03/Fast-4x4-Matrix-Inverse-with-SSE-SIMD-Explained.html), 2017. The determinant is computed another way, see `explorations/mat4_inverse`.

---

### Carlson's elliptic integrals

The integrals behind the surface area and mean width of ellipsoids, in `src/geometric/helpers/shape_helpers.inl`, are written from B. C. Carlson, "Numerical computation of real or complex elliptic integrals", Numerical Algorithms 10, 1995, [doi:10.1007/BF02198293](https://doi.org/10.1007/BF02198293), also at [arXiv:math/9409227](https://arxiv.org/abs/math/9409227). The third integral is made from the other two by [DLMF 19.21](https://dlmf.nist.gov/19.21), and some of the paper's test values are in `test/geometric/shape_test.h`.

---

### Distance, contact and MPR

GJK is from E. G. Gilbert, D. W. Johnson and S. S. Keerthi, "A fast procedure for computing the distance between complex objects in three-dimensional space", IEEE Journal of Robotics and Automation 4(2), 1988, [doi:10.1109/56.2083](https://doi.org/10.1109/56.2083).

Its closest-point step is the signed-volume method of Mattia Montanari, Nik Petrinic and Ettore Barbieri, "Improving the GJK Algorithm for Faster and More Reliable Distance Queries Between Convex Objects", ACM Transactions on Graphics 36(3), 2017, [doi:10.1145/3083724](https://doi.org/10.1145/3083724).

EPA is Gino van den Bergen's, from *Collision Detection in Interactive 3D Environments*, Morgan Kaufmann, 2003.

MPR is Gary Snethen's, "XenoCollide: Complex Collision Made Simple", in *Game Programming Gems 7*, 2008, [xenocollide.snethen.com](http://xenocollide.snethen.com). The code was written after libccd, see above.

The collision code as a whole redoes the author's own master's thesis, "Real-time Collision Detection with Implicit Objects", Uppsala University, 2010.

---

### Convex hulls and manifolds

Quickhull is from C. Bradford Barber, David P. Dobkin and Hannu Huhdanpaa, "The Quickhull algorithm for convex hulls", ACM Transactions on Mathematical Software 22(4), 1996, [doi:10.1145/235815.235821](https://doi.org/10.1145/235815.235821).

The tolerance that scales with the points' coordinates is from Dirk Gregorius, ["Implementing QuickHull"](https://media.steampowered.com/apps/valve/2014/DirkGregorius_ImplementingQuickHull.pdf), GDC 2014.

The face manifold clips polygons as in Ivan E. Sutherland and Gary W. Hodgman, "Reentrant polygon clipping", Communications of the ACM 17(1), 1974, [doi:10.1145/360767.360802](https://doi.org/10.1145/360767.360802).

## Learned from: other libraries

styx's versions of these are its own code, written after reading how the others do it. No code from them is known to be in styx.

### Physics engines

| Engine | Licence | What styx has from it |
|---|---|---|
| [Box3D](https://github.com/erincatto/box3d), Erin Catto | MIT | the early stop when clipping a manifold, the pecking order that favours old contact points, a depth weight for the second point, the thin-face check on hulls; the soft step (see below) |
| [Box2D](https://github.com/erincatto/box2d), Erin Catto | MIT | the soft step's springs, restitution pass and speculative distance, by way of Box3D; islands and sleep; in the solver exploration also slop |
| [Jolt Physics](https://github.com/jrouwe/JoltPhysics), Jorrit Rouwe | MIT | the depth weight that is the cap manifold's default for its second point, the hull's coplanar list; like Box3D, adding the furthest point of all first |
| [PhysX](https://github.com/NVIDIA-Omniverse/PhysX), NVIDIA | BSD 3-clause | the covering hull (a box cut by the hull's planes), merging hull faces by angle; reusing a manifold while the bodies barely move, and starting queries from the last frame's state |
| [Bullet](https://github.com/bulletphysics/bullet3), Erwin Coumans and others | zlib | the exact hull on an integer grid and its default resolution, and hulls from sampled support points (`btShapeHull`) |
| [Bepu Physics v2](https://github.com/bepu/bepuphysics2), Ross Nordby | Apache 2.0 | clipping faces as intervals of their edges, the gift-wrapping hull builder; in the seams exploration, dropping a contact that leans over a neighbouring surface |
| [Parry](https://github.com/dimforge/parry), Dimforge | Apache 2.0 | with PhysX: reusing manifolds and starting from the last frame's state |

---

### Memory and collections

The arenas reserve address space and commit it as they grow, as in Ryan Fleury's "Untangling Lifetimes: The Arena Allocator", 2022. Chris Wellons's articles on arenas in C and C++ at [nullprogram.com](https://nullprogram.com) shaped them too, along with the arrays that live on them.

The string hash folds a 128-bit product to 64 bits, the mixing step of [wyhash](https://github.com/wangyi-fudan/wyhash) (Wang Yi, public domain) and [rapidhash](https://github.com/Nicoshev/rapidhash) (Nicolas De Carli, MIT). The rest of the hash is styx's own.

Joining strings by adding up the lengths first and allocating once is the idea of StrCat in [Abseil](https://github.com/abseil/abseil-cpp) (Apache 2.0).

## Explorations

### The solvers

These are in `explorations/solver`. The library's physics layer (`src/physics/`) has the soft step with its joints, the implicit gyroscopic step and the test for which bodies need it, all after Box3D, islands and sleep after Box2D, and AVBD, whose free chains get back the energy a step loses (below).

The soft step follows Box3D, which carries Box2D v3's to 3D: the substeps, the soft contacts and joints, friction per manifold, the revolute and spherical joints, and the implicit gyroscopic step. Catto's talks and articles are at [box2d.org](https://box2d.org/publications/).

AVBD is from Chris Giles, Elie Diaz and Cem Yuksel, "Augmented Vertex Block Descent", ACM Transactions on Graphics 44(4), 2025, [doi:10.1145/3731195](https://doi.org/10.1145/3731195). It was written from the paper and its [3D demo](https://github.com/savant117/avbd-demo3d) (Chris Giles, MIT), whose parameters are one of the sets it can run with.

Giving a chain back the energy a step loses is after Dimitar Dinev, Tiantian Liu and Ladislav Kavan, "Stabilizing Integrators for Real-Time Physics", ACM Transactions on Graphics 37(1), 2018, [doi:10.1145/3153420](https://doi.org/10.1145/3153420).

Two more are options tried for comparison. The energy-momentum scheme is from J. C. Simo, N. Tarnow and K. K. Wong, 1992, [doi:10.1016/0045-7825(92)90115-Z](https://doi.org/10.1016/0045-7825%2892%2990115-Z), and O. Gonzalez, 1996, [doi:10.1007/BF02440162](https://doi.org/10.1007/BF02440162). SHAKE is from J.-P. Ryckaert, G. Ciccotti and H. J. C. Berendsen, 1977, [doi:10.1016/0021-9991(77)90098-5](https://doi.org/10.1016/0021-9991%2877%2990098-5).

---

### Thread pools

`both()` in `src/threads` and the pool in `explorations/thread_pool/fork.h` keep a job with the thread that made it until an idle thread asks, after [Lace](https://github.com/trolando/lace) (Tom van Dijk and others, Apache 2.0): Tom van Dijk and Jaco van de Pol, "Lace: Non-blocking Split Deque for Work-Stealing", Euro-Par 2014 workshops. No code was copied.

## Benchmarks

The kernels in `benchmarks/chains` are textbook methods, written with styx's types. Its README describes each one.

| Kernel | Source |
|---|---|
| ray and triangle | Möller and Trumbore, "Fast, Minimum Storage Ray-Triangle Intersection", 1997, [doi:10.1080/10867651.1997.10487468](https://doi.org/10.1080/10867651.1997.10487468) |
| ray and box | Kay and Kajiya, "Ray tracing complex scenes", 1986, [doi:10.1145/15922.15916](https://doi.org/10.1145/15922.15916) |
| shading | Blinn, "Models of light reflection for computer synthesized pictures", 1977, [doi:10.1145/563858.563893](https://doi.org/10.1145/563858.563893) |
| tone mapping | Reinhard, Stark, Shirley and Ferwerda, "Photographic tone reproduction for digital images", 2002, [doi:10.1145/566654.566575](https://doi.org/10.1145/566654.566575) |
| dual quaternion skinning | Kavan, Collins, Žára and O'Sullivan, "Geometric Skinning with Approximate Dual Quaternion Blending", 2008, [doi:10.1145/1409625.1409627](https://doi.org/10.1145/1409625.1409627) |
| finite elements | Smith, de Goes and Kim, "Stable Neo-Hookean Flesh Simulation", 2018, [doi:10.1145/3180491](https://doi.org/10.1145/3180491) |
| polar decomposition | Higham, "Computing the Polar Decomposition—with Applications", 1986, [doi:10.1137/0907079](https://doi.org/10.1137/0907079) |
| gravity between bodies | Nyland, Harris and Prins, ["Fast N-Body Simulation with CUDA"](https://developer.nvidia.com/gpugems/gpugems3/part-v-physics-simulation/chapter-31-fast-n-body-simulation-cuda), *GPU Gems 3*, chapter 31 |
| Kalman filter | Welch and Bishop, ["An Introduction to the Kalman Filter"](https://techreports.cs.unc.edu/papers/95-041.pdf), UNC TR 95-041 |
| tangent frame | Lengyel, "Computing Tangent Space Basis Vectors for an Arbitrary Mesh", 2001 |
| rigid body step | Baraff, SIGGRAPH course notes on physically based modelling |
