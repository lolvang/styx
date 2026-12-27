# Benchmark: kernels (chains of operations)

`simd_paths` times one operation over and over, so the iterations overlap and only throughput
shows. `mixed` times random programs. This benchmark times the computations real code does:
49 small kernels from graphics, animation, physics, geometry and filtering, each a graph of
dependent operations with branches in it, such as a ray against a triangle or one step of a
rigid body. Each kernel runs on 16 independent inputs per pass, as code that processes an array
of objects would.

Next to each kernel's measured time the benchmark puts what its operations would cost if they
behaved as they do alone. From the kernels' times it also estimates what each operation costs
inside them. Where the two disagree, an operation costs more or less in real code than alone.

## The kernels

Six kernels come twice, with matrices and with quaternions or plain vectors (marked quat, vec2 or vec4), as real code writes them both ways, so the two forms can be compared in the same setting.

Nine kernels were added so that every operation the mixed benchmark fits is used by some kernel: vec2 a/b, len and clamp, vec3 clamp, vec4 a/b, dot, len, norm and clamp, v*m on all three matrix sizes, and the mat4 determinant.

Skinning comes four times, because its usual forms do different work. Blended matrices are used as they are, although the blend is no rotation (it shrinks: the candy-wrapper artefact), while blended quaternions are sign-aligned and normalised into a true rotation. So the plain pair (skinning, 4 bones against its quat form) compares typical code, not equal work. Two fair pairs besides:

- **Same cost and result:** skinning, 4 bones against skinning (quat, no sqrt), both blending without making a rotation of it, the quaternion side scaling by 1 / dot( q, q ) instead of normalising.
- **Same quality:** skinning, orthonormal against skinning, 4 bones (quat), both applying a rigid rotation.

`kernels.h` holds them, each written once as a template over the value types of a precision.
None branches on data: where real code would, it takes a min, a max or a sign, so every input runs
the same operations.

| Kernel | Where it comes from |
|---|---|
| vertex transform | a vertex shader on the CPU: position to clip space, normal by the normal matrix |
| vertex transform (quat) | the same with the transform as rotation quaternion, scale and translation |
| vertex transform (quat, rotate_fast) | the same with `rotate_fast` |
| skinning, 4 bones | linear blend skinning: four bone matrices blended, then position and normal |
| skinning (quat, no sqrt) | quaternion bones blended without normalising (hemisphere alignment done beforehand, per bone); the rotated position and normal divided by dot( q, q ), which gives exactly the normalised result, as `rotate` computes q v q* |
| skinning, orthonormal | the blended 3x3 rotation orthonormalised (Gram-Schmidt), translations blended |
| skinning, 4 bones (quat) | the same with quaternion bones: rotations blended along the shorter arc and normalised, translations blended |
| normal matrix | the inverse transpose of an object's linear part, and one normal through it |
| normal by inverse (row vector) | the same normal as n M⁻¹ from the left, which is (M⁻ᵀ) n without forming the transpose |
| tangent to world (mirroring) | a normal-mapping tangent to world space, its handedness flipped where the transform mirrors (the sign of the mat4 determinant), as engines pass it to shaders |
| plane-sphere cull | frustum culling: a local plane to world space as a row vector times the inverse transform, normalised, and a bounding sphere's signed distance |
| levels (RGBA) | a levels adjustment (black and white points) on an RGBA colour, clamped to [0, 1], then premultiplied alpha |
| tone map (Reinhard) | Reinhard tone mapping on the luminance (Reinhard et al. 2002), clamped to [0, 1] |
| texture coordinates and vignette | a pixel to texture coordinates (divided by the resolution, clamped) and a vignette from the distance to the centre |
| face normal and area | a triangle's normal from the cross product of two edges |
| ray-triangle | Möller and Trumbore, "Fast, minimum storage ray-triangle intersection" (1997), without the early outs |
| ray-box | the slab test (Kay and Kajiya 1986) |
| ray-sphere | the nearer root of the ray-sphere quadratic |
| Blinn-Phong | Blinn's shading model (1977) at one point and light, specular power 8 by squaring |
| look-at | a view matrix from eye, target and up, as gluLookAt builds it |
| orbit camera | a camera orientation from yaw and pitch angles (two sin_cos) and the eye at the end of its arm |
| model-view-projection | an object's MVP, the view as the inverse of the camera's matrix |
| project to screen | clip space, perspective divide, viewport |
| camera ray | a pixel's ray turned by the camera's orientation quaternion |
| bone chain, quat | local to model space along four bones of rotation, translation and scale, as animation runtimes do it |
| bone chain, mat4 | the same as matrices, then each bone's skinning matrix (times its inverse bind matrix) |
| pose blend (nlerp) | normalised lerp of two rotations along the shorter arc |
| pose blend (nlerp, vec4) | the same with the rotations as vec4, as shaders store them |
| dual quaternion skinning (vec4) | Kavan et al. 2008 in the vec4 form of GPU skinning shaders: four bones' real and dual parts blended with the signs aligned, divided by the real part's length, then position and normal |
| rigid body step | semi-implicit Euler with the quaternion derivative (Baraff, SIGGRAPH course notes) |
| world inertia | a body's world inverse inertia R I⁻¹ Rᵀ and its angular velocity |
| world inertia (quat) | the same with the orientation as a quaternion: momentum to the body frame, body inverse inertia, back |
| re-orthonormalise | Gram-Schmidt on a drifting rotation's rows |
| n-body, 3 bodies | softened gravity between three bodies, one velocity Verlet step (GPU Gems 3, chapter 31) |
| damped spring | a spring with damping between two particles (mass-spring cloth) |
| FEM triangle | stable neo-Hookean force on a linear triangle (Smith, de Goes and Kim 2018): deformation gradient, determinant, inverse, stress, nodal forces |
| FEM tetrahedron | the same in 3D |
| polar decomposition 3x3 | three Newton steps R = (R + R⁻ᵀ) / 2 (Higham 1986), as shape matching and corotational FEM use |
| polar decomposition 2x2 | the same in 2D |
| 2D collision | an edge's normal, a point's penetration and the point pushed out |
| 2D normal by inverse | an edge's normal through a 2D body's transform (rotation, scale and shear) as n M⁻¹, and the edge's start point |
| Kalman filter, 4 states | constant velocity in 2D with the whole state measured: predict and update (Welch and Bishop) |
| Kalman filter, 2 states | the same for one axis |
| barycentric | barycentric coordinates (Ericson, Real-Time Collision Detection, 3.4) |
| closest point on segment | Ericson 5.1.2, and the distance |
| project onto plane | a plane through three points and a point projected onto it |
| tangent frame | a triangle's tangent from its texture coordinates (Lengyel 2001), made orthogonal to the normal, and the handedness |
| 2D scene graph (mat3) | a node's world matrix as a 3x3 homogeneous product, and a point in it |
| 2D scene graph (vec2) | the same with each transform as a rotation-scale vector c (a complex number: `c * x + rot_90( c ) * y`) and a translation |
| sprite corners (mat2) | a sprite's four corners through a 2x2 rotation and scale |
| sprite corners (vec2) | the same with the rotation-scale vector c |

## What it prints

Each kernel is also compiled with the counting types in `count.h`. They record every operation
it does and which results it depends on, so the counts and the dependency graph come from the
kernel's own code, not from a list kept by hand. Element reads, building vectors and matrices from
parts and scalar arithmetic count as operations too. `a - b` counts as `a + b`, `s * a` as
`a * s` and `s / a` as `a / b`.

Every operation is also timed alone, in two ways:

- **op throughput**: over 64 independent inputs, minus a loop that only copies a value of the
  result type, so loads and stores mostly drop out. The copy loop stores each value straight from
  its input: copying it through a local first made the scalar mat3f cost 3-4 ns at AVX targets
  (its copy constructor stores rows 16 bytes at a time, and the 32-byte loads after it wait on
  store forwarding), which turned every mat3f operation's throughput negative.
- **op latency**: in a dependent chain, each result feeding the next. Operations that can't be
  chained alone get a cheap second operation whose latency is subtracted. Building values and
  reading elements get their throughput, because the compiler folds such round trips.

From those come two models of each kernel:

- **throughput model**: the sum of its operations' throughputs. This is what the kernel would
  cost if nothing in it waited for anything.
- **latency model**: its critical path, each operation weighted by its latency. This is what one
  kernel run would cost if nothing overlapped, not even across inputs.

Each of the three kernel tables (measured, throughput model, latency model) ends with the kernels
as a whole. **(all kernels, mean)** is the mean ns per kernel run, so its speedup is that of running
every kernel once. **(all kernels, geomean)** is their geometric mean, so its speedup is the
geometric mean of the kernels' speedups, where a cheap kernel counts as much as an expensive one.

A kernel's measured time lies between the two. The 16 independent inputs per pass let the CPU
overlap one input's chain with the next one's, as far as its window allows.

**op in kernels** is each operation's cost fitted by least squares over the kernels' times, as
relative errors. Each operation's throughput counts as a prior with a tenth of a kernel's weight.
49 kernels can't pin down some 75 operations alone. With the prior, an operation the kernels say
little about stays near its throughput, and one they do say something about moves to where they
put it. At full weight the fit stayed at the throughputs (rms error over the kernels about 30%).
At a hundredth the cheap operations went negative to absorb overlap, which no per-operation cost
can express. Loads, stores and a per-run cost are fitted too, with a weak prior of 0, so they can
come out slightly negative. They are fit terms, not measurements.

The notes give per build how far the measured times are from each model and from the fit: the
median and range of measured / model, and the fit's rms relative error. Then the fit's quality as
mixed prints it: R², the residual in ns, the effective number of parameters (how many the data
really decides, the rest is prior) and the standard error per cost. Then the operations the
kernels hardly decide: each with its data share, the part of its fitted cost that comes from the
kernels rather than the prior (below 50% listed). Last, the copy loops that were subtracted from
the throughputs.

## Running

- zig: `python build.py bench-chains` (also part of `python build.py bench`, after `bench-mixed`).
- MSVC: `python build.py bench-chains -Dcompiler=msvc`, with the same options. Output goes to
  `build\msvc\bench-chains`.

From empty caches, compiling included, it takes about 30 s with zig and 55 s with MSVC (mixed: 60 s and 95 s). The pairs of builds are those of `simd_paths`: each
level built for its oldest CPU, next to scalar code for the same CPU, and `simd_paths/compare.cpp`
puts them side by side.

## First results (2026-12-07, AMD Zen 5)

Kernel times repeat between runs to 0.5% (median) and 3% at most. The fitted costs repeat to 2-3%
for most operations. An operation that few kernels use and that overlaps well moves more between
runs (up to 30-85%), mat4 m*v for example. The fit's rms error over the kernels is 15-24% per
build: the rest is overlap, which no per-operation cost can express.

Measured time against the two models, per build at v3 and v4 (measured / model, median over the
kernels, the range in parentheses):

| Build | measured / throughput model | measured / latency model |
|---|---|---|
| clang v4 float | 1.32 (0.61-3.25) | 0.27 (0.15-0.67) |
| clang v4 double | 1.04 (0.58-2.52) | 0.31 (0.16-0.66) |
| MSVC v4 float | 1.45 (0.67-4.06) | 0.31 (0.15-0.74) |
| MSVC v4 double | 1.26 (0.55-3.58) | 0.32 (0.17-0.78) |

Legend: a kernel's measured ns divided by the model's ns. Above 1 means the kernel costs more than
the model says.

A typical kernel costs a third more than its operations alone, and a third of its critical path:
the CPU overlaps about three inputs' chains. The kernels far above their throughput model are
long dependent chains of expensive operations: the polar decompositions, the Kalman filters, the
FEM tetrahedron and the mat4 bone chain (2.5-4x). There the operations wait for each other, and the
fit puts the waiting on the operations in the chain: mat3 and mat4 inverse come out at about twice
their cost alone.

Operation costs at v4, ns per operation, lower is better: alone (throughput), in the kernels (the
fit), and in mixed's random programs (its fit), from the same day's runs:

| Operation | clang alone | clang kernels | clang mixed | MSVC alone | MSVC kernels | MSVC mixed |
|---|---|---|---|---|---|---|
| float vec3 norm | 1.20 | 1.12 | 1.04 | 1.21 | 1.15 | 1.09 |
| float quat rotate | 0.93 | 1.12 | 1.15 | 1.04 | 1.35 | 1.41 |
| float mat3 a*b | 0.38 | 0.70 | 0.59 | 0.36 | 0.70 | 0.86 |
| float mat3 inverse | 1.29 | 2.68 | 1.88 | 1.57 | 3.82 | 2.54 |
| float mat4 inverse | 2.25 | 3.77 | 2.87 | 2.33 | 4.06 | 3.00 |
| double mat3 a*b | 0.83 | 1.30 | 0.82 | 0.82 | 1.42 | 1.38 |
| double mat4 a*b | 1.02 | 1.51 | 1.02 | 1.15 | 1.83 | 1.50 |
| double mat4 inverse | 3.70 | 6.67 | 4.07 | 4.05 | 7.28 | 5.27 |

The two fits agree on the cheap and middle operations. The expensive ones come out higher in the
kernels than in mixed, because real code chains them (an inverse feeds a product feeds an
inverse), while mixed's random programs rarely do.
