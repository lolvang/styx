# Exploration: mat4 (double) determinant and inverse, one formula on every level

Until 2026-12-04 the mat4 (double) `determinant` and `inverse` gave different bits on different
levels. The scalar code and the SSE2 code (v1, v2) used the cofactor formulas (shared 2x2
subfactors, expansion along row 0). The avx code (avx, v3, v4) used the two-row Laplace expansion
and the 2x2 block method (`explorations/mat4_determinant`, `explorations/mat4_inverse`). The two
methods are equally accurate without FMA; only pivoting would do much better
(`explorations/mat4_inverse`).

There are two ways to make every level agree:

1. Move the avx code to the cofactor formulas, paired in registers as the SSE2 code did.
2. Move the scalar and SSE2 code to the block formulas.

This exploration measured the first. The library took the second.

## Files

- `variants.h`: the scalar cofactor formulas; the library's avx block code (`block`); the SSE2
  code's paired cofactor formulas on the 128-bit halves of the rows (`x2`); the same formulas four
  to a ymm register (`y`).
- `exact.cpp`: checks `x2` and `y` against the scalar formulas, bit for bit, over 1 000 000 random
  matrices (every 5th with a zero or -0, every 13th with an infinity), and counts how often `block`
  differs from them.
- `speed.cpp`: times each variant in batch and single mode over 128 matrices in L1. Each time is
  the fastest of 15 runs, and the whole set runs twice.

## Running

```
python build.py explore mat4-avx-paired-exact
python build.py explore mat4-avx-paired-speed
```

```
python build.py explore mat4-avx-paired-exact -Dcompiler=msvc
python build.py explore mat4-avx-paired-speed -Dcompiler=msvc
```

Both build the avx, v3 and v4 levels, each for its oldest CPU.

## Results: the cofactor formulas on avx

`x2` and `y` match the scalar formulas on every matrix at all three levels. `block` differs from
them on 69% of the determinants and 93% of the inverses, in the last bits.

Legend: ns per operation in single mode, the faster of the two runs; lower is better. "Scalar" is
the cofactor formula as the compiler builds it.

| | clang avx | clang v3 | clang v4 | MSVC avx | MSVC v3 | MSVC v4 |
|---|---:|---:|---:|---:|---:|---:|
| determinant, scalar | 2.64 | 2.52 | 2.51 | 2.68 | 2.67 | 2.90 |
| determinant, block | 1.83 | 1.62 | 1.60 | 1.81 | 1.61 | 1.58 |
| determinant, x2 | 1.66 | 1.67 | 1.64 | 1.97 | 1.98 | 1.98 |
| determinant, y | 1.77 | 1.79 | 1.72 | 1.75 | 1.70 | 1.75 |
| inverse, scalar | 10.22 | 9.16 | 8.24 | 10.72 | 11.13 | 13.04 |
| inverse, block | 5.84 | 5.51 | 5.33 | 7.79 | 7.60 | 7.90 |
| inverse, x2 | 5.49 | 5.47 | 5.48 | 7.69 | 7.53 | 6.99 |
| inverse, y | 5.56 | 5.55 | 5.34 | 7.24 | 7.28 | 7.16 |

- At 256 bits the paired cofactor formulas are as fast as the block method, not faster: within
  ±0.35 ns either way.
- MSVC is slower in this harness than in `benchmarks/simd_paths`, where its block inverse takes
  5.4 ns. Compare variants within a column, not across compilers.

So both directions cost about the same at avx and up. The deciding cost is at v1 and v2.

## Results: the block formulas on scalar and SSE2

The scalar code now uses the block formulas (`src/vecmath/scalar/mat4_double.inl`,
`src/vecmath/scalar/mat4_float.inl`). The SSE2 code (`src/vecmath/sse/mat4_sse.inl`) follows them.

**Zero signs.** The Laplace expansion's minors a03 and b03 must be written as -a30 and -b30, as the
avx code does. Writing a03 = m00 m13 - m03 m10 directly gives +0 where the avx code gives -0, since
x - x is +0 either way round. The first SSE2 version differed from the scalar code in 3541 results
for this reason. The avx code had always differed from the cofactor-based scalar code in the same
way.

**SSE2 inverse layouts.** Every version gives the scalar code's bits; they differ only in how
values sit in the two lanes.

- t1: every block element broadcast once, blocks as row registers.
- t2: `[ x_k w_k ]` and `[ y_k z_k ]` pairs: swapping A with D and B with C turns X into W and Y
  into Z, so one formula computes both lanes.
- t3: the same with `[ z_k y_k ]`, which needs only the registers X and W already use.
- t4: t3's inverse with a determinant from column pairs (`[ aij bij ]` in one register).

Legend: ns per operation in `benchmarks/simd_paths`, single mode, fastest of 5 rounds; lower is
better. "Cofactor" is the earlier SSE2 code with the paired cofactor formulas; t1 and t2 are the
ranges over two runs.

| | clang v1 | clang v2 | MSVC v1 | MSVC v2 |
|---|---:|---:|---:|---:|
| determinant, cofactor | 1.70 | 1.70 | 1.73 | 1.72 |
| determinant, block (t1-t3) | 1.82-1.86 | 1.78-1.85 | 1.92-1.93 | 1.93 |
| determinant, t4 | 2.17 | 2.11 | 2.16 | 2.15 |
| inverse, cofactor | 5.94 | 5.96 | 5.65 | 5.66 |
| inverse, first block version | 7.19 | 7.14 | 7.36 | 7.45 |
| inverse, t1 | 6.9-7.7 | 6.9-7.7 | 7.7-8.0 | 7.7-8.0 |
| inverse, t2 | 7.0-7.2 | 7.0-7.2 | 6.9 | 6.9 |
| inverse, t3 | 6.74 | 6.62-6.80 | 6.79 | 6.61 |

- t3 is in the library. It costs 0.7-1.1 ns more than the cofactor version on the inverse, and
  0.1-0.2 ns more on the determinant.
- t3 has more instructions than the cofactor version (clang v2: 197 against 180). The extra ones
  are register copies (41 `movaps` against 20) and lane shuffles; neither version spills.
- The scalar code changes little: inverse 10.68 → 12.25 ns with clang, 11.75 → 10.61 with MSVC
  (scalar build for x86-64, single mode).

## Decision

Every level uses the two-row Laplace expansion and the 2x2 block method. `determinant` and
`inverse` now give the same bits on every level (checked by `explorations/double_sse/exact.cpp`
and `explorations/mat4f_avx/exact.cpp` at all six levels, with clang and MSVC). The price is
0.7-1.1 ns on the SSE2 inverse and 0.1-0.2 ns on its determinant at v1 and v2. The paired
cofactor version stays the faster SSE2 algorithm, for a build that does not need the same bits
on every level.
