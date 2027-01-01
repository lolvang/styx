# Exploration: mat3 times vec3

The SIMD paths' `mat3 * vec3` and `vec3 * mat3` (float and double) were copies of the scalar
code: nine element products and six adds, each element written on its own. clang turned that into
reasonable SIMD code (0.91-1.22× the scalar build at the same instruction set), MSVC did not: it
multiplies element by element with memory operands, then assembles the vector with shuffles
(float) or through memory (double), and lost on every path (single mode: float `v*m` 0.69×,
`m*v` 0.94×; double `v*m` 0.85×, `m*v` 0.56×).

## What the library does now

The same register methods as mat4 (`mat4 * vec4` / `vec4 * mat4`), for three rows:

- `v * m = ( v0 m[0] + v1 m[1] ) + v2 m[2]`: broadcast each element of v and multiply-add whole
  rows. The fourth lane is `v0 * 0 + v1 * 0 + v2 * 0`, which is -0 or NaN for negative or
  infinite elements, so it is cleared to +0 (`and` with a mask on sse, `blend` with zero on avx).
- `m * v`: multiply every row by v, transpose the three products (with a zero fourth row) and add
  the transposed rows, so element i is `( pix + piy ) + piz` and w is `0 + 0 + 0 = +0`. No
  horizontal sums.

Every product and sum is the scalar formula's, in its order, so the result is bit for bit the
scalar one. `exact.cpp` checks both over 2 000 000 random matrices and vectors (every 5th with a
zero or -0 element, every 13th with an infinity), including the sign of zeros and NaN positions,
and that w is +0.

## Running

```sh
python build.py explore mat3-mul-vec-exact
```

```bat
python build.py explore mat3-mul-vec-exact -Dcompiler=msvc
```

FMA contraction is off in `exact.cpp` (`#pragma clang fp contract`; MSVC doesn't contract by
default): the reference fuses exactly where the library does (`mul_add`, fused with
`VECMATH_HAS_FMA`), and clang would fuse other products.

## FMA (2026-12-05)

At the levels with FMA (v3, v4) each element is `fmadd( x2, y2, fmadd( x0, y0, x1 y1 ) )`, and
the scalar code says so with `fmadd`. `v * m` multiply-adds the broadcast elements of v into whole
rows, as before. `m * v` needs the factors in the transposed layout, not the products: the float
version transposes m and multiply-adds its columns by the elements of v broadcast from memory
(the same shuffles, no cost). The double one first took columns 0 and 2 of m and the products
m[i].y v.y from the rows times v, which was slower than without FMA with clang (0.60 → 0.84 ns;
MSVC 0.65 → 0.66-0.69). Since 2027-01-01 it takes all three columns too, with 5 shuffles instead
of 7, and the same bits (`explorations/fma` has the times and what else was tried). w is cleared,
as in `v * m`. 0 differing elements and 0 bad w at every level, clang and MSVC.

## What it showed (2026-12-04)

0 differing elements and 0 bad w on sse4 + avx2, sse2 + avx and float + double, with clang and
MSVC.

Speed (`benchmarks/simd_paths`, single mode, scalar time / SIMD time at the same instruction set):

| | clang before | clang now | MSVC before | MSVC now |
|---|---:|---:|---:|---:|
| sse4 `m*v` | 0.99 | 1.42 | 0.94 | 1.61 |
| sse4 `v*m` | 0.91 | 1.50 | 0.70 | 1.71 |
| sse2 `m*v` | 1.03 | 1.67 | 0.93 | 1.61 |
| sse2 `v*m` | 0.92 | 1.14 | 0.69 | 1.68 |
| avx `m*v`  | 1.04 | 1.29 | 0.56 | 1.51 |
| avx `v*m`  | 1.04 | 1.43 | 0.85 | 1.16 |
| avx2 `m*v` | 1.22 | 1.83 | 0.56 | 1.57 |
| avx2 `v*m` | 1.05 | 1.19 | 0.84 | 1.19 |

Batch mode wins the same way (1.41-1.79× clang, 1.14-1.69× MSVC).
