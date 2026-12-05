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
zig build quat-rotate-exact
```

```bat
explorations\quat_rotate\build_msvc.bat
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
