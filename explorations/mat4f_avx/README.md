# Exploration: mat4f with AVX, AVX2 and AVX-512

Before this, every level from v1 to v4 ran the same sse code for `mat4f`: four 16-byte rows,
each operation working row by row. clang's scalar code built for AVX-512 was already faster for
`a * b`: it holds a whole `mat4f` in one zmm register.

## What the library does now

From the avx level, `mat4f` has its own code, `src/vecmath/avx/mat4f_avx.inl`, with AVX as its
baseline. The level branches are all in its helpers, `src/vecmath/avx/helpers/mat4f_avx_helpers.inl`: a
matrix in the widest registers the level has (two ymm, two rows each, below v4; one zmm at v4)
and the operations on it (load, store, element-wise math, broadcasts, transpose, row sums). The
`mat4f` operations are written once on top of them.

Every operation writes a matrix whole. That is the point of the design, not only a convenience:
a load takes its data straight from a pending store only when that store wrote all of it. A
64-byte load of a matrix just written by four 16-byte stores waits until the stores reach the
cache (`speed.cpp`'s chained modes, below). So `a * b` reads `b` whole too and spreads its rows
with lane shuffles instead of broadcasting them from memory. 16-byte loads of a matrix just
written by one 64-byte store wait only when that store crossed a cache line, which a 64-byte
aligned `mat4f` never does; `determinant` and `inverse` read their rows that way (2026-12-05).

`a * b` at v4: all of `a` in one zmm, one row per 128-bit lane. Each row of `b` goes to all
four lanes, `vpermilps` broadcasts each element of `a` within its lane, so lane i of `x * b0` is
`a[i].x * b[0]`. One multiply and three FMAs give the result. Below v4 the same runs on two ymm.
From AVX2 the sums are fused in the order clang fuses the scalar formula on an FMA CPU:

```
r = fma( a3, b3, fma( a2, b2, fma( a0, b0, a1 * b1 ) ) )
```

so the v3 and v4 code gave clang's scalar results bit for bit. Since 2026-12-04 the scalar code
writes this fused form itself with `VECMATH_HAS_FMA` (and the library turns the compiler's own
fusing off), so the scalar level on an FMA target gives these bits with MSVC too. The avx level
keeps the unfused `( ( a0 * b0 + a1 * b1 ) + a2 * b2 ) + a3 * b3`. All other operations follow the scalar
formulas bit for bit on every level.

## Files

- `exact.cpp` checks every `mat4f` operation of the library against the scalar formula it
  follows, bit for bit, over 1 000 000 random inputs (every 5th with a zero or -0 element, every
  13th with an infinity). `determinant` and `inverse` are left out: their code is the sse code on
  rows taken out of the registers. It also measures the plain and fused `a * b`'s error against
  the product in double, in ulps of the sum of the products' magnitudes (the scale of their error
  bounds; ulps of the result would blow up where the products cancel). Built with clang for an
  FMA CPU it checks that clang's fusion of the scalar formula gives the fused formula's bits.
- `speed.cpp` times six versions of `a * b` in one executable built for AVX-512: the scalar
  formula as the compiler builds it, the sse4 code, zmm versions with adds or FMAs and `b`'s rows
  broadcast from memory, one that reads `a` as four 16-byte rows, and the library's (`zmm fma
  wb`: `b` read whole). Four modes: the bench's batch and single modes, and two chained modes
  where `a + b` is stored just before the product, as four 16-byte rows or one 64-byte store.

## Running

```sh
python build.py explore mat4f-avx-exact
python build.py explore mat4f-avx-speed
```

```bat
python build.py explore mat4f-avx-exact -Dcompiler=msvc
python build.py explore mat4f-avx-speed -Dcompiler=msvc
```

zig leaves out the levels this machine lacks, and the speed comparison needs AVX-512.

## What it showed (2026-12-04)

Exact: 0 differing elements on v4, v3, avx, v2 and v1 with clang and MSVC, and on the scalar
level with MSVC. clang's fusion of the scalar formula equals the fused formula. One difference
that was there before: the SIMD code negates as `0 - x`, the scalar code as `-x`, so `-( +0 )`
is +0 on the SIMD levels and -0 in the scalar code. Since 2026-12-06 every level flips the sign
bit, and the check expects -x everywhere.

Accuracy of `a * b` over the 15.7 million finite elements (clang; MSVC within 0.02 ulp, its
random numbers differ):

| formula | max error | mean error | closer to the exact product |
|---|---:|---:|---:|
| plain | 2.17 ulp | 0.281 ulp | 2.06 million elements |
| fused | 1.95 ulp | 0.230 ulp | 4.28 million elements |

The fused formula has the lower worst case and mean, and is closer twice as often. It is not
closer in every element: in 13% of them the plain formula's roundings happen to cancel better.

`speed.cpp`, ns per product (clang / MSVC):

| version | single | chained, rows stored | chained, whole matrix stored |
|---|---:|---:|---:|
| scalar | 0.81 / 4.8 | 6.7 / 7.6 | 6.8 / 7.7 |
| sse4 | 1.96 / 2.04 | 3.9 / 6.0 | 5.6 / 6.0 |
| zmm, mul + add | 0.72 / 0.72 | 6.6 / 4.9 | 5.2 / 4.9 |
| zmm, FMA | 0.62 / 0.60 | 7.1 / 4.4 | 4.8 / 4.3 |
| zmm, FMA, a as 4 rows | 1.07 / 0.83 | 1.5 / 6.9 | 7.7 / 6.9 |
| zmm, FMA, b whole (library) | 0.64 / 0.63 | 7.5 / 1.0 | 1.05 / 1.0 |

Batch mode is within 0.06 of single for every version but clang's scalar loop (9.6 ns: its
AVX-512 code for the whole loop is much slower than one product at a time; the bench shows the
same for mat3 at v4). The library's version is the only one that stays fast when its inputs
were just written whole, which every `mat4f` operation now does. MSVC merges the sse4 add's four
16-byte adds into one zmm add and store, so its "rows stored" column is really a whole-matrix
store too; clang keeps the four stores.

The bench (`benchmarks/simd_paths`, single mode, ns, before → after; the levels' own CPUs):

| operation | clang v3 | clang v4 | MSVC v3 | MSVC v4 |
|---|---|---|---|---|
| a+b | 0.87 → 0.56 | 0.87 → 0.43 | 0.43 → 0.43 | 0.28 → 0.28 |
| a*s | 0.63 → 0.34 | 0.61 → 0.26 | 0.35 → 0.34 | 0.40 → 0.39 |
| a*b | 1.96 → 1.03 | 1.98 → 0.69 | 2.02 → 1.02 | 2.02 → 0.62 |
| m*v | 0.79 → 0.71 | 0.80 → 0.62 | 0.79 → 0.71 | 0.80 → 0.68 |
| v*m | 0.72 → 0.53 | 0.72 → 0.56 | 0.52 → 0.52 | 0.53 → 0.56 |
| transpose | 0.56 → 0.41 | 0.58 → 0.30 | 0.54 → 0.56 | 0.56 → 0.29 |
| determinant | 1.47 → 1.49 | 1.48 → 1.50 | 1.48 → 1.60 | 1.47 → 1.72 |
| inverse | 4.35 → 4.38 | 4.38 → 5.12 | 4.41 → 4.87 | 4.41 → 5.12 |

`determinant` and `inverse` pay for taking the rows out of the registers (and `inverse` for
putting its result together): extra shuffles on code already made of shuffles. Since 2026-12-05
they read their rows with 16-byte loads instead (see "Rows by 16-byte loads" below).

At the avx level, clang's numbers (e.g. transpose 0.57 → 0.98, m*v 0.79 → 1.19) come from its
Sandy Bridge tuning, which splits every unaligned 32-byte load and store into two 16-byte
halves. Built for Sandy Bridge but tuned for a current CPU (`-mtune=znver4`), the same code runs
transpose in 0.30, m*v in 0.54 and a+b in 0.61 ns. MSVC's avx level (no such tuning) matches its
v3: a*b 1.23, m*v 0.72, transpose 0.56.

Since 2026-12-07 the helpers pass the matrix pointer through `helpers::assume_aligned<64>` (in
`vecmath.h`), so clang knows the accesses are aligned and keeps them whole under that tuning too:
simd_paths at clang avx, a + b 0.91 → 0.43, a * b 1.40 → 1.05, transpose 0.94 → 0.69, m * v 1.22
→ 1.08 ns (lower is better). The aligned intrinsics would do the same for clang, but MSVC then
stopped unrolling the timed loops (v4 a + b 0.20 → 0.34 ns), so the intrinsics stay the
unaligned ones and only clang and gcc get the hint (`explorations/avx_float/README.md`).

## Rows by 16-byte loads (2026-12-05)

At v4, `determinant` and `inverse` were slower than at v3 (clang 1.5 against 1.2 ns, 5.0 against
4.1). They took their four rows out of the zmm with `vextractf32x4`, which costs more on Zen 5
than the ymm extracts at v3; clang made it worse by rewriting the `fmsub`s into a zmm `vxorps`
from memory plus a `vpermpd zmm`. Keeping the zmm load (an empty asm statement stops clang's
rewrite) was slower still: determinant 1.7 ns. Now every avx level reads the rows with four
16-byte loads, as clang already did at v3.

Store forwarding allows it for aligned matrices. `speed.cpp`'s chained mode after one 64-byte
store (`zmm add chained`, ns per product, lower is better), matrices 16 bytes off a 64-byte
boundary as in the program, then aligned:

| version | 16 bytes off | aligned |
|---|---:|---:|
| zmm fma (a whole, b rows broadcast) | 4.85 | 1.00 |
| zmm fma 4x (a as four 16-byte rows) | 7.73 | 1.49 |
| zmm fma wb (library) | 1.05 | 1.04 |

The other direction still waits when aligned: a 64-byte load after four 16-byte stores
(`chained`) 6.7-7.2 ns.

The bench (`benchmarks/simd_paths`, ns, before → after, best of two runs, lower is better):

| operation | clang v3 | clang v4 | MSVC avx | MSVC v3 | MSVC v4 |
|---|---|---|---|---|---|
| determinant single | 1.23 → 1.22 | 1.48 → 1.22 | 1.63 → 1.48 | 1.37 → 1.26 | 1.52 → 1.25 |
| inverse single | 4.14 → 4.12 | 4.99 → 3.99 | 4.89 → 4.64 | 4.61 → 4.40 | 4.96 → 4.50 |

clang's avx level is unchanged (its Sandy Bridge tuning). After a whole-matrix store, in a
scratch test (128 independent matrices, `T = a * b` then `inverse( T )` or `determinant( T )`,
ns per matrix): clang v4 9.1 → 8.05 and 3.48 → 3.0, MSVC v4 9.3 → 8.45 and 3.43 → 3.0, v3 the same
or faster on both compilers. Every level gives the same bits as before (`exact.cpp`: 0 elements
differ).

## Alignment (2026-12-04)

`mat4f` was 16-byte aligned (its rows' alignment), so a 64-byte load or store of one crossed a
cache line three times in four. The bench's buffers landed at different offsets with each
compiler (clang: inputs at 32 and 48 mod 64, output at 0; MSVC: all at 32), and that, not the
code, made clang's v4 `a + b` slower (0.43 vs 0.28 ns): the instructions are identical.

Measured with `align.cpp`, ns (clang / MSVC), offsets of a, b and out mod 64. The program put
matrices at those offsets through casts. Once `mat4f` became 64-byte aligned the compilers may
use aligned moves on it, and the program crashed at any offset but 0, so it was removed
(2026-12-12; it is in the history before that). Misaligned matrices are ruled out, so it has
nothing left to measure.

| offsets | a+b | a*b | transpose |
|---|---:|---:|---:|
| 0 0 0 | 0.21 / 0.22 | 0.62 / 0.61 | 0.19 / 0.22 |
| 32 32 32 | 0.40 / 0.42 | 0.68 / 0.68 | 0.35 / 0.29 |
| 16 16 16 | 0.41 / 0.41 | 0.68 / 0.67 | 0.35 / 0.30 |
| 0 0 32 | 0.37 / 0.46 | 0.69 / 0.71 | 0.32 / 0.35 |
| 32 48 0 | 0.61 / 0.85 | 0.67 / 0.91 | 0.33 / 0.58 |
| 32 32 0 | 0.64 / 0.87 | 0.66 / 0.91 | 0.33 / 0.58 |

Split inputs with an aligned output are the slowest case of all. With every matrix aligned the
cheap operations take half the time; `a * b` is bound by its arithmetic and gains little.

So `mat4f` is now `alignas( 64 )` on every level. Its layout stays the same on every level (only
the alignment changes, everywhere), unlike an `__m512` member, which would have existed only at
v4. Structs that hold a `mat4f` may grow padding; heap arrays get the alignment from C++17's
aligned `new`. The bench, single mode, ns, before → after:

| operation | clang v3 | clang v4 | MSVC v3 | MSVC v4 |
|---|---|---|---|---|
| a+b | 0.56 → 0.43 | 0.43 → 0.20 | 0.43 → 0.43 | 0.28 → 0.20 |
| a*s | 0.34 → 0.34 | 0.26 → 0.21 | 0.34 → 0.34 | 0.39 → 0.21 |
| a*b | 1.03 → 1.03 | 0.69 → 0.63 | 1.02 → 1.02 | 0.62 → 0.63 |
| transpose | 0.41 → 0.41 | 0.30 → 0.18 | 0.56 → 0.56 | 0.29 → 0.18 |

The other operations and levels are unchanged within the noise.

## FMA (2026-12-05)

`m * v`, `v * m`, `determinant` and `inverse` fuse too at the levels with FMA (v3, v4, and the
scalar level on an FMA target), and `exact.cpp` checks them against the fused formulas there:
`m * v` and `v * m` as `a * b`'s chain, `fma( x3, y3, fma( x2, y2, fma( x0, y0, x1 y1 ) ) )`; the
determinant and inverse fuse every `a b - c d` and `a b + c d` on its first product. `m * v`
transposes m and multiply-adds its columns (an FMA needs the factors in the transposed layout,
the plain version transposes the products). 0 differing elements at every level, clang and MSVC;
speed and accuracy in `explorations/fma`.
