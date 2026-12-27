# Exploration: mat3 inverse

The SIMD `inverse( mat3f )` / `inverse( mat3 )` were the scalar code built from SIMD `vec3`s:
the columns gathered element by element, the path's `cross` (built with `setr` and lane extracts)
and `dot` (a horizontal sum), then 9 scalar divisions. On the avx path that was slower than the
scalar code (0.75× with clang at the same instruction set); elsewhere it gained little.

## What the library does now

Rows of the inverse are the crosses of the columns over the determinant, which is the transpose
of the crosses of the rows: `c0 = cross( r1, r2 )`, `c1 = cross( r2, r0 )`, `c2 = cross( r0, r1 )`,
`det = ( c0x m00 + c1x m10 ) + c2x m20`. All in registers:

- With `rot2( x ) = [ x2 x0 x1 ]`, `d = rot2( a ) b - a rot2( b )` is `cross( a, b )` rotated by
  one, `[ cy cz cx ]`: one rotation per row, no gathers or lane extracts.
- sse rotates each `d` back and transposes `c0..c2` with a zero row.
- avx / avx2 skip the rotation back: the transpose of `d0..d2` holds rows 1, 2, 0 of the inverse.
  The determinant is then in lane 2, from the first column broadcast from memory (a load, not a
  shuffle). 15 shuffles on avx (a 3-lane rotation is 2 shuffles there), 11 on avx2.
- The finished rows are divided by `[ det det det 1 ]`: w is 0 / 1 = +0, and only the stores wait
  on the divisions.

Every product, sum and division is the scalar formula's, in its order, so the result is bit for
bit the scalar one, singular matrices included: no accuracy question to answer. `exact.cpp`
checks this over 2 000 000 random matrices (every 5th with a zero element, every 1000th singular)
on all four paths, and that w is +0 in every row.

## Why the order of the divisions matters

The three vector divisions set the pace: they alone take about 2.2 ns per matrix on the test
machine (Zen 5, double), and the scalar code built by clang runs at 2.5 ns. The first register
version divided `c0..c2` / `d0..d2` and then transposed them. It had fewer instructions than
clang's scalar loop (43 against 58 on avx) and was still slower (2.75 against 2.5 ns, 0.91×):
the transpose shuffles and the stores all waited behind the slow divisions, filled the
scheduler and kept the next matrices' independent work from starting. clang's scalar code
transposes first and divides the finished rows by `[ det det det 1 ]`; doing the same made the
SIMD version 2.5 ns on avx and 2.2 ns on avx2 (single mode). In a microbenchmark of the same
loop the two orders took 4.2 and 2.6 ns.

Lesson: when a few long-latency instructions (divisions, square roots) dominate, put them last,
so as little as possible depends on them.

## Running

```sh
python build.py explore mat3-inverse-exact
```

```bat
python build.py explore mat3-inverse-exact -Dcompiler=msvc
```

FMA contraction is off in `exact.cpp` (`#pragma clang fp contract`; MSVC doesn't contract by
default): the reference fuses exactly where the library does (`mul_add`, fused with
`VECMATH_HAS_FMA`), and clang would fuse other products.

## FMA (2026-12-05)

At the levels with FMA (v3, v4) the inverse fuses as the scalar code's `cross` and `dot`, which
fuse since 2026-12-04: each cross element `fmsub( rot2( a ), b, a rot2( b ) )` and
`det = fmadd( c0x, m00, c1x m10 ) + c2x m20`. Until then the scalar level on an FMA target gave
other bits than v3 and v4. The AVX2 branch of the double inverse is FMA only (AVX2 always comes
with FMA). 0 differing elements and 0 bad w at every level, clang and MSVC; the accuracy is in
`explorations/fma`.

## What it showed (2026-12-04)

0 differing elements and 0 bad w on sse4 + avx2 and sse2 + avx, with clang and MSVC.

Speed (`benchmarks/simd_paths`, scalar time / SIMD time at the same instruction set):

| path | clang single | MSVC single | clang batch | MSVC batch |
|------|-------------:|------------:|------------:|-----------:|
| sse4 | 1.14 → 1.34 | 1.17 → 1.94 | 0.82 → 0.96 | 1.18 → 1.95 |
| sse2 | 1.05 → 1.35 | 1.15 → 1.92 | 0.75 → 0.97 | 1.15 → 1.92 |
| avx  | 0.75 → 1.01 | 0.99 → 2.81 | 0.97 → 1.31 | 0.99 → 2.85 |
| avx2 | 0.94 → 1.24 | 0.99 → 2.88 | 0.73 → 0.92 | 0.99 → 2.91 |

clang turns the scalar formula into 128/256-bit code with the same three vector divisions, so on
avx both run at the divider's pace and tie. MSVC keeps the scalar code scalar (9 divisions), so
the SIMD version is 1.9-2.9× faster.
