# Exploration: mat4 inverse

The SIMD `inverse( mat4f )` / `inverse( mat4 )` used to be slower than the scalar version on
every path (0.4-0.85× at the same instruction set): it built the cofactors from 8 `cross` and 16
`dot` products and gathered them with `_mm_set_ps`. This exploration checks that a faster method
is not numerically worse before the library switches to it.

## What was tried

- `cofactor_inverse`: the scalar library formula (cofactors from shared 2x2 subfactors, one
  division), copied into `inverse_variants.h`.
- `old_simd_inverse`: the old SIMD versions (sse2 and avx paths), copied into
  `old_simd_inverse.h`.
- `block_inverse_*<false>`: the 2x2 block method (E. Zhang, "Fast 4x4 Matrix Inverse with SSE
  SIMD, Explained", 2019). With M = [ A B ; C D ] in 2x2 blocks, every block is one register;
  `|M| = |A||D| + |B||C| - tr( (A#B)(D#C) )`.
- `block_inverse_*<true>`: the same, but `|M|` is the expansion along row 0 with the adjugate's
  first column, like the scalar formula.

`accuracy.cpp` compares them and the library's current version over 200 000 random matrices per
set: generic (entries in [-1, 1]), affine transforms (rotation, scale 0.01-100, translation up to
1000), and condition numbers 1e3 to 1e12. It reports, in units of epsilon (median, 99th percentile
and max):

- **fwd** (float only): the error against a pivoted Gauss-Jordan inverse in double;
- **res**: the residual `|M X - I| / ( |M| |X| )`, computed with error-free products. A stable
  method keeps it at a few epsilon, so it shows whether an algorithm loses accuracy of its own.

It also checks that identity, diagonal, translation, permutation and 90 degree rotation matrices
invert exactly, and that a singular matrix gives only non-finite elements.

## Running

```sh
python build.py explore mat4-inverse-accuracy
```

```bat
python build.py explore mat4-inverse-accuracy -Dcompiler=msvc
```

The program always uses the sse2 and avx paths (the old versions need their `vec3f` / `vec3`). A
run takes a few seconds. The zig step builds for the native CPU, where clang contracts the scalar
formula into FMAs, which makes its errors slightly smaller than without FMA.

## What it showed (2026-12-04, clang, x86-64-v2 + AVX, no FMA)

- All variants have the same median and 99th percentile errors on every set, in both
  precisions, and the same residuals: none of them is less stable than the others. All are exact
  on the exact cases and give inf/NaN for the singular matrix.
- None pivots, so on ill-conditioned matrices they all lose to Gauss-Jordan with pivoting
  (double, cond 1e6: residual median 44 eps against 0.05).
- The only difference: for nearly singular float matrices (cond 1e6, where any float inverse is
  meaningless) the block determinant rounds to exactly 0 far more often, giving inf: 3105 of
  200 000 matrices against 53 (scalar), 76 (old SIMD) and 70 (row-0 determinant).

Decision: the library uses the block method with the row-0 determinant on all four SIMD paths.
It behaves like the scalar formula and is 1.4-2.4× faster than the scalar code at the same
instruction set (`benchmarks/simd_paths`), where the old version was 0.4-0.85×.

Later (2026-12-04) the scalar code and the SSE2 code at v1 and v2 switched to the block method
too, so every level gives the same bits (`explorations/mat4_avx_paired`).

## FMA (2026-12-05)

The numbers above are without FMA. At the levels with FMA (v3, v4, and the scalar level on an FMA
target) the mat4f and mat4 inverses now fuse every `a b - c d` and `a b + c d` of the block method on its
first product, and each block element `|D| a0 - ( .. )` as `fmsub( |D|, a0, .. )`; the mean error
drops by about 10-20% for mat4f (`explorations/fma`).
