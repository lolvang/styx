# Exploration: mat4 (double) alignment

`mat4` was 32-byte aligned (its rows' alignment). The library's double code reads and writes it
row by row in 32-byte ymm registers, which never cross a cache line at that alignment. But MSVC
built for AVX-512 merges the rows of `a + b` (and `a * s`) into 64-byte zmm loads, adds and
stores, two rows each, and those cross a cache line whenever a matrix starts 32 bytes off a
64-byte boundary. clang keeps the ymm rows.

`mat4f` had the same question (`../mat4f_avx/`, "Alignment"), for its own 64-byte code.

## Files

- `align.cpp` times the library's `a + b`, `a * b` and `transpose` with the matrices at offsets 0
  and 32 from a 64-byte boundary (through casts, since `mat4` is now 64-byte aligned). Other
  offsets crash: the rows are read with aligned 32-byte loads.

## Running

```sh
python build.py explore mat4-align
```

```bat
python build.py explore mat4-align -Dcompiler=msvc
```

zig runs v4 and v3, leaving out the levels this machine lacks.

## What it showed (2026-12-04)

`align.cpp`, ns, offsets of a, b and out mod 64:

| offsets | MSVC v4 a+b | clang v4 a+b | a*b (both, v3 and v4) | transpose (both) |
|---|---:|---:|---:|---:|
| 0 0 0 | 0.44 | 0.84 | 1.9-2.0 | 0.56-0.60 |
| 32 32 32 | 0.77 | 0.84 | same | same |
| 0 0 32 | 0.64 | 0.85 | same | same |
| 32 32 0 | 1.15 | 0.85 | same | same |
| 32 0 0 | 0.78 | 0.85 | same | same |
| 0 32 0 | 0.80 | 0.85 | same | same |

Only MSVC's merged v4 `a + b` depends on the offsets: aligned it is twice as fast as clang's ymm
code, split it is slower. At v3 (MSVC and clang) and in every other operation the offsets change
nothing within the noise.

So `mat4` is now `alignas( 64 )` on every level, like `mat4f`. Its size (128 bytes) does not
change, so neither do arrays of it; structs that hold one may grow padding. The bench
(`benchmarks/simd_paths`, v4, single mode, ns, before → after):

| operation | MSVC | clang |
|---|---|---|
| a+b | 0.88 → 0.42 | 0.86 → 0.86 |
| a*s | 0.48 → 0.38 | 0.61 → 0.61 |

The other `mat4` operations are unchanged within the noise (within 0.02 ns), on both compilers.
clang's v4 `a + b` at 0.86 against MSVC's 0.42 shows what zmm code for `mat4` at v4 could gain.
