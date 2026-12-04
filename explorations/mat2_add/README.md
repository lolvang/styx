# Exploration: mat2 add and subtract

The sse4 and sse2 paths' `mat2f` `a + b`, `a - b`, `+=` and `-=` were the scalar code (a loop over
the elements, or element-wise statements). clang turned it into the same loop for the sse4, sse2
and scalar builds: per row an 8-byte load of each input, `addps`, an 8-byte store of x and y and a
separate 8-byte store of zeros for z and w. Four stores per matrix.

clang sse4 measured 0.75× scalar (0.72 vs 0.54 ns) with exactly the instructions of the sse2 and
scalar builds (0.54 ns): the gap was code placement, not code.

## What the library does now

Whole rows: `r[k] = a[k] + b[k]` (and `-`) with one 16-byte `addps` / `subps` per row, so two
loads, one add and one store per row. z and w are +0 in every `mat2f`, and +0 + +0 = +0 - +0 = +0,
so they stay +0 without a mask. x and y are the same single additions as the scalar code, so the
results are the scalar ones bit for bit.

`exact.cpp` checks all four over 2 000 000 random pairs (every 5th with a zero or -0 element in
each, every 7th with an element equal in both so `x - x = +0`, every 13th with an infinity),
including the sign of zeros and NaN positions, and that z and w are +0.

## Running

```sh
zig build mat2-add-exact
```

```bat
explorations\mat2_add\build_msvc.bat
```

## What it showed (2026-12-04)

0 differing elements and 0 bad z / w on sse4, sse2 and float, with clang and MSVC.

Speed (`benchmarks/simd_paths`, scalar time / SIMD time at the same instruction set):

| mat2f a+b | clang before | clang now | MSVC before | MSVC now |
|---|---:|---:|---:|---:|
| sse4, single | 0.75 | 1.23 | 1.30 | 1.59 |
| sse2, single | 1.00 | 1.17 | 1.01 | 1.70 |
| sse4, batch | 0.75 | 1.25 | 1.26 | 1.66 |
| sse2, batch | 1.00 | 1.20 | 1.00 | 1.70 |

The SIMD loop is 0.43-0.46 ns on both compilers; scalar is 0.54 (clang) and 0.73 (MSVC).
