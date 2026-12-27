# Exploration: quat rotate

The SIMD `rotate( vec3f, quatf )` / `rotate( vec3, quat )` used to be slower than the scalar
version on the double paths (0.58-0.77× at the same instruction set) and gained nothing on the
float paths. It computed both quaternion products by broadcasting each element of the left factor
(`_mm_set_ps1( lane( out, k ) )`, a lane extract and a broadcast each, 8 in all), multiplying by the
whole right factor, then permuting and flipping signs (6 permutes, 6 xors) before adding. The
second product waits for the first one's lanes to be extracted.

## What the library does now

The scalar formula's operations in the same order, with lane rotations instead of broadcasts.
With `rot1( x ) = [ x1 x2 x0 ]`, `rot2( x ) = [ x2 x0 x1 ]` and `r = [ ri rj rk rr ]`:

- `t = ( rr v + rot1( r ) rot2( v ) ) - rot2( r ) rot1( v )` (the vector part of `r * quat( v, 0 )`),
- `tr = -( ( ri vi + rj vj ) + rk vk )` (its real part: the three used lanes summed in lane 0, as
  vec3's `dot`, then broadcast),
- `out = ( ( rr t - tr r ) - rot1( t ) rot2( r ) ) + rot2( t ) rot1( r )`, then w set to 0.

That is 10 shuffles on sse and avx2 and 18 on avx (no 4-lane permute: rotations from
`permute2f128` + `shuffle_pd`), no lane extracts.

With FMA (v3, v4; since 2026-12-05) every product of `t` and `out` but the first of each sum is
fused into it, as the scalar code does: the sums are lane by lane, so the chain of FMAs costs no
shuffles. `tr` is vec3's fused `dot`, `fmadd( ri, vi, rj vj ) + rk vk`. The accuracy of the forms
is in `explorations/fma`.

Every product and sum is the scalar formula's, in its order, so the result is bit for bit the
scalar one. `exact.cpp` checks this over 2 000 000 random vectors and quaternions (half of them
normalised, every 7th with zero elements) on all four paths, zeros' signs included, and that w is
+0. Until 2026-12-05 `tr` added the unused lane's `rr * 0`: NaN for an infinite `rr`, and it
could turn the sign of a zero (the check then counted +0 and -0 as equal).

## Running

```sh
python build.py explore quat-rotate-exact
```

```bat
python build.py explore quat-rotate-exact -Dcompiler=msvc
```

FMA contraction is off in `exact.cpp` (`#pragma clang fp contract`; MSVC doesn't contract by
default): the reference fuses exactly where the library does (with `VECMATH_HAS_FMA`), and clang
would fuse other operations of it.

## What it showed (2026-12-04)

0 differing elements and 0 bad w on sse4 + avx2 and sse2 + avx, with clang and MSVC.

Speed (`benchmarks/simd_paths`, single mode, scalar time / SIMD time at the same instruction set):

| path | clang before | clang now | MSVC before | MSVC now |
|------|-------------:|----------:|------------:|---------:|
| sse4 | 1.08 | 1.74 | 0.98 | 1.61 |
| sse2 | 1.07 | 1.73 | 0.99 | 1.61 |
| avx  | 0.77 | 1.12 | 0.58 | 1.18 |
| avx2 | 0.72 | 1.17 | 0.71 | 1.47 |

In batch mode clang's vectorised scalar loop still wins (0.59-0.92×, was 0.37-0.60×); MSVC
doesn't vectorise it, so the SIMD version wins there too (1.19-1.64×).

## rotate_fast (2026-12-08)

The chains benchmark's "vertex transform (quat)" kernel, two rotates by one quaternion, lost to
the matrix version even though a quaternion rotation does fewer scalar operations. In SIMD the
sandwich product is about half shuffles: q, v and t each rotated twice, the dot's sum and
broadcast, the final mask, about 10 shuffles per call. On Zen the shuffles run on two of the four
FP pipes, shared with the multipliers and adders, so two rotates are bound by the FP pipes. The
matrix kernel instead waits on the divider in `norm`, with its m*v work alongside.

`rotate_fast` is the sandwich multiplied out for a unit quaternion, with u its vector part:

```
t   = 2 cross( u, v )          cross's fmsub( a, b, c d ), doubled (exact)
out = fmadd( r, t, v ) + cross( u, t )
```

Each cross is `rot1( a rot1( b ) - rot1( a ) b )` (three shuffles), and the second reuses
`rot1( u )`, so five shuffles and the broadcast of r. The sse2 double code is the scalar formula,
as vec3's cross. Every level gives the scalar formula's bits (`test/vecmath/vec_reference_test.h`).

It stays a second function, not a replacement, because it is less accurate. `accuracy.cpp`
compares both against the exact rotation by q / |q| in double-double:

| quaternions | \|q\|²−1 | rotate | rotate_fast |
|---|---|---|---|
| float, unit | 0.2 | 0.22 / 1.9 | 0.29 / 3.0 |
| float, drift 16 ulps | 16 | 8.0 / 18 | 10.8 / 34 |
| float, drift 256 ulps | 256 | 128 / 258 | 173 / 513 |
| float, 64 products, never renormalised | 3.4 | 1.7 / 17 | 2.3 / 31 |
| double, unit | 0.5 | 0.32 / 3.1 | 0.43 / 6.0 |
| double, 64 products, never renormalised | 4.9 | 2.5 / 27 | 3.3 / 53 |

Legend: error per element in ulps of |v|, mean / max, lower is better; fused forms (the plain
forms are nearly the same). |q|²−1 is the quaternions' mean drift in ulps of 1.

For |q|² = 1 + d the sandwich gives the rotation scaled by 1 + d, an error of d |R v|; the cross
form gives R v + d ( R v − v ), which is not a rotation, an error of d |R v − v|, up to 2 d |v|.
So `rotate_fast` is about 1.35× `rotate`'s error on average and up to 2×, for unit and drifted
quaternions alike, and needs a unit quaternion more strictly.

Speed, the chains kernels, level code on Zen 5:

| kernel | v1 | v2 | avx | v3 | v4 |
|---|---|---|---|---|---|
| clang float, quat rotate | 3.35 | 3.08 | 2.88 | 2.34 | 2.33 |
| clang float, quat rotate_fast | 2.60 | 2.36 | 2.25 | 1.87 | 1.83 |
| clang float, mat | 2.33 | 2.15 | 2.50 | 1.85 | 1.61 |
| clang double, quat rotate | 4.78 | 4.63 | 3.85 | 2.66 | 2.71 |
| clang double, quat rotate_fast | 3.58 | 3.57 | 3.25 | 2.01 | 2.01 |
| clang double, mat | 3.12 | 3.08 | 2.42 | 2.19 | 2.16 |
| MSVC float, quat rotate | 3.39 | 3.32 | 3.16 | 2.74 | 2.72 |
| MSVC float, quat rotate_fast | 2.37 | 2.34 | 2.20 | 1.85 | 1.90 |
| MSVC float, mat | 2.34 | 2.45 | 2.15 | 2.39 | 2.11 |
| MSVC double, quat rotate | 4.65 | 4.58 | 4.00 | 2.66 | 2.76 |
| MSVC double, quat rotate_fast | 4.79 | 4.79 | 3.72 | 2.02 | 2.01 |
| MSVC double, mat | 3.12 | 3.12 | 2.33 | 2.65 | 2.65 |

Legend: ns per kernel run (two rotates, or mat4 m*v, mat3 m*v and a norm), lower is better.

`rotate_fast` is 1.25-1.45× faster in the kernel except MSVC sse2 double (v1, v2), where it is
level (its throughput alone is 1.60 against 1.88 ns). The quat kernel now matches or beats the
matrix one at most levels. Its latency is not better: at avx and v3/v4 double the chain of lane
rotations (three operations each on avx) makes it 0.5-1.5 ns longer alone.
