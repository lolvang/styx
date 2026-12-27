# Exploration: mat2 add and subtract

The SIMD paths' `mat2f` (sse4, sse2) and `mat2` (avx, avx2) `a + b`, `a - b`, `+=` and `-=` were
the scalar code (a loop over the elements, or element-wise statements). The compilers turned it
into the same loop for the SIMD and the scalar builds: per row an add of x and y, a store of them
and a separate store of zeros for z and w. Four stores per matrix.

clang sse4 measured 0.75× scalar (0.72 vs 0.54 ns) with exactly the instructions of the sse2 and
scalar builds (0.54 ns): the gap was code placement, not code.

## What the library does now

Whole rows: `r[k] = a[k] + b[k]` (and `-`) with one `addps` / `subps` (float) or 256-bit
`vaddpd` / `vsubpd` (double) per row, so two loads, one add and one store per row. z and w are +0
in every `mat2f` and `mat2`, and +0 + +0 = +0 - +0 = +0, so they stay +0 without a mask. x and y
are the same single additions as the scalar code, so the results are the scalar ones bit for bit.

`exact.cpp` checks all four for `mat2f` and `mat2` over 2 000 000 random pairs each (every 5th with
a zero or -0 element in each, every 7th with an element equal in both so `x - x = +0`, every 13th
with an infinity), including the sign of zeros and NaN positions, and that z and w are +0.

`l1.cpp` times the two double loop shapes (the scalar build's xmm add + zero stores against the
whole-row ymm add) with 64 matrices, which stay in L1, and with 1024, the bench's size.

## Running

```sh
python build.py explore mat2-add-exact
python build.py explore mat2-add-l1
```

```bat
python build.py explore mat2-add-exact -Dcompiler=msvc
python build.py explore mat2-add-l1 -Dcompiler=msvc
```

## What it showed (2026-12-04)

0 differing elements and 0 bad z / w for `mat2f` and `mat2` on sse4 + avx2, sse2 + avx and
float + double, with clang and MSVC.

Speed (`benchmarks/simd_paths`, scalar time / SIMD time at the same instruction set):

| a+b, single | clang before | clang now | MSVC before | MSVC now |
|---|---:|---:|---:|---:|
| sse4 mat2f | 0.75 | 1.23 | 1.30 | 1.59-1.70 |
| sse2 mat2f | 1.00 | 1.17 | 1.01 | 1.66-1.70 |
| avx mat2 | 1.00 | 1.00 | 1.00 | 1.01 |
| avx2 mat2 | 1.00 | 1.00 | 1.04 | 1.21 |

Batch mode is within 0.03 of these. The float SIMD loop is 0.43-0.46 ns on both compilers (scalar
0.54 clang, 0.73 MSVC).

The double `mat2` stays at 0.73 ns: the bench's three buffers of 1024 matrices (64 bytes each) are
192 KB, so every add waits on L2, whatever the loop does (MSVC avx2's 1.21× is its slower scalar
run, 0.87-0.89 ns). `l1.cpp` shows the difference once the data is in L1: 0.50 ns for the scalar
build's shape, 0.37 ns for the whole-row add (1.35×); at 1024 matrices both are 0.74 ns.
