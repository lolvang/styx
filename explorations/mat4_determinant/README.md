# Exploration: mat4 determinant

The SIMD `determinant( mat4f )` / `determinant( mat4 )` used to be slower than the scalar version
on most paths (0.2-0.95× at the same instruction set; only MSVC's sse paths reached 1.1-1.3×). It
expanded along column 3 from 2 `cross` and 4 `dot` products, each dot ending in a horizontal sum,
and gathered the four results with `_mm_set_ps` / `vec4( ... )`. This exploration checks that a
faster method is not numerically worse before the library switches to it.

## What was tried

- `scalar_determinant`: the scalar library formula (expansion along row 0, 2x2 subfactors from
  rows 1-3), copied into `accuracy.cpp`.
- `old_simd_determinant`: the old SIMD versions (sse2 and avx paths), copied into
  `old_simd_determinant.h`.
- The library's current version: the Laplace expansion along rows 0 and 1. With aij the 2x2
  minor of rows 0, 1 in columns i, j and bij the same for rows 2, 3,
  `|M| = a01 b23 - a02 b13 + a03 b12 + a12 b03 - a13 b02 + a23 b01`. The minors of neighbouring
  columns (01 12 23 30) come from each row and the row rotated by one; those of columns 02 and 13
  of both row pairs come from one product of the rows' halves. Then one multiply for the four
  products of the first kind, one for the two of the second, and a single horizontal sum: 12
  shuffles for sse and avx2 (17 for avx, which has no 4-lane permute) and no scalar gathers.

`accuracy.cpp` compares them over 200 000 random matrices per set: generic (entries in [-1, 1]),
affine transforms (rotation, scale 0.01-100, translation up to 1000), and condition numbers 1e3 to
1e12. The reference is the same expansion in double-double. It reports, in units of epsilon
(median, 99th percentile and max):

- **rel**: `|d - ref| / |ref|`. It grows with the condition number for every method;
- **scaled**: `|d - ref| / perm( |M| )`, the error relative to the sum of the 24 products'
  magnitudes. A stable method stays at a few epsilon on every set;
- **sign**: how many results have a different sign than the reference (0 counts as a sign).

It also checks 100 000 integer matrices (entries -8 .. 8, where every product and sum is exact)
for exact results, and 100 000 singular integer matrices for exactly 0.

## Running

```sh
zig build mat4-determinant-accuracy
```

```bat
explorations\mat4_determinant\build_msvc.bat
```

The program always uses the sse2 and avx paths (the old avx version needs their `vec3` / `vec4`).
A run takes a few seconds. FMA contraction is off (`#pragma clang fp contract`; MSVC doesn't
contract by default): on an FMA CPU clang fuses `a * b - c * d` in the scalar formula, which makes
its rel errors on the cond sets about 25% smaller, but that measures the compiler, not the method.

## What it showed (2026-12-04, clang and MSVC give the same numbers)

- All three have the same errors on every set, in both precisions: generic rel median 0.6-0.7 eps,
  affine p99 1 eps, scaled max below 2 eps everywhere. The new version's rel errors on the cond
  sets are slightly smaller (median 124 against 128 at cond 1e3, float), its scaled p99 slightly
  larger (0.25 against 0.21 eps); neither difference matters.
- All are exact on every integer matrix and give exactly 0 for every singular integer matrix.
- On the cond 1e6 (float) and cond 1e12 sets the determinant (about 1e-12 and 1e-24 of the
  entries' scale) is below the rounding error of the terms, so every method gets the sign wrong
  in 28-50% of the matrices: no method can do better without more precision.

Decision: the library uses the two-row Laplace expansion on all four SIMD paths. It is as
accurate as the scalar formula and 1.45-1.8× faster than the scalar code at the same instruction
set with clang, 1.6-1.8× with MSVC (`benchmarks/simd_paths`, single mode), where the old version
was 0.53-0.94× with clang. In batch mode it now matches clang's vectorised scalar loop (0.9-1.0×,
was 0.3-0.5×). (The first MSVC numbers, 2.1-2.7× and 0.2-1.3× for the old version, came from the
bench before every timed loop got its own function, when MSVC called some operations instead of
inlining them.)

Later (2026-12-04) the scalar code and the SSE2 code at v1 and v2 switched to the Laplace
expansion too, so every level gives the same bits (`explorations/mat4_avx_paired`).

## FMA (2026-12-05)

The numbers above are without FMA. At the levels with FMA (v3, v4, and the scalar level on an FMA
target) the mat4f determinant now fuses every minor, `fmsub( m0i, m1j, m0j m1i )`, and its two
halves, `fmadd( a23, b01, fmsub( a01, b23, a02 b13 ) )` and the same for the second; the mean
error drops by about 15% (`explorations/fma`). The double one (mat4) follows in a later step.
