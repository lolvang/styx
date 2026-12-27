# Exploration: a shorter critical path for the other mat4 and mat4f inverses

On 2026-12-08 the v4 mat4 (double) inverse got a shorter critical path with the same bits
(`explorations/mat4_inverse_zmm`, the `short` form): its latency fell from about 15.5 to 12 ns.
This exploration tries the same ideas on the library's other 2x2 block inverses: mat4 at v3 (ymm,
one block per register) and mat4f at v4 (zmm, four blocks per register) and below v4 (xmm, one
block per register, the same code at v1, v2, avx and v3).

Each version keeps every arithmetic operation of the library's, with the same operands, so it
gives the same bits. Only the shuffles move:

- |M| multiplies x2 x3 and z2 z3 in the lanes where they already are, by row 0 shuffled ahead of
  time to [ . . -m01 m00 ] and [ . . -m03 m02 ]. Its two halves land in lane 3 and one broadcast
  follows, where the library first gathers [ x3 x2 z3 z2 ] and then reduces it.
- The rows are formed while 1 / |M| is computed, and multiplied by it last, where the library
  multiplies the blocks first and forms the rows after.
- mat4 (ymm) and mat4f (zmm) take the shuffled inputs of D#C and A#B straight from the rows, not
  from the blocks once they are built.

The `packed` form of the xmm mat4f gathers [ x2 x3 z2 z3 ] into one register for |M| first, so it
does as many operations as the library.

On 2026-12-09 the two mat4 inverses left were added: mat4 at avx (ymm without FMA) and at v1
and v2 (xmm, sse/mat4_sse.inl without VECMATH_FAST_SIMD). They are in the section "mat4 at avx,
v2 and v1" below.

## Files

- `variants.h` holds the shortened versions.
- `exact.cpp` compares each with the library's `inverse`, bit for bit, over 1 000 000 random
  matrices per type: every 5th has a zero or -0 element, every 13th an infinity, and every 17th
  is singular. It also checks an identity, a diagonal, a translation and a permutation. It runs at
  v1, v2, avx, v3 and v4, each with the versions that level has.
- `speed.cpp` times the library and the versions in three modes over 128 matrices in L1.
  - **batch:** one inverse per loop iteration, so the compiler may overlap them.
  - **single:** four per iteration with a compiler barrier between them, as in
    `benchmarks/simd_paths`.
  - **chained:** each inverse takes the previous one's result, so the time is the latency.

  Each time is the fastest of 15 samples, and the whole set runs twice. It runs at v2, avx, v3
  and v4.

## Running

```sh
python build.py explore mat4-inverse-path-exact
python build.py explore mat4-inverse-path-speed
```

```bat
python build.py explore mat4-inverse-path-exact -Dcompiler=msvc
python build.py explore mat4-inverse-path-speed -Dcompiler=msvc
```

## What it showed (2026-12-08, Ryzen 9 9950X3D, Zen 5)

Every version gives the library's bits on every matrix at every level, with clang and with MSVC.

Legend: ns per inverse, the library → the shortened version, the faster of the two runs; lower is
better. Single measures throughput (independent inverses), chained measures latency (each inverse
waits for the last). Batch agrees with single within 0.1 ns.

| | clang single | clang chained | MSVC single | MSVC chained |
|---|---:|---:|---:|---:|
| mat4, v3 (ymm) | 5.49 → 4.96 | 13.99 → 11.68 | 5.29 → 4.80 | 13.89 → 11.38 |
| mat4f, v4 (zmm) | 2.54 → 2.59 | 12.51 → 11.10 | 2.56 → 2.25 | 12.41 → 10.19 |
| mat4f, v3 (xmm) | 3.87 → 3.99 | 12.24 → 11.07 | 4.35 → 4.20 | 12.82 → 11.81 |
| mat4f, avx (xmm) | 4.14 → 4.24 | 11.78 → 10.96 | 4.50 → 4.43 | 12.39 → 11.50 |
| mat4f, v2 (xmm) | 4.39 → 4.28 | 10.63 → 9.56 | 4.42 → 4.35 | 10.55 → 9.56 |

The `packed` xmm form, in the same units:

| | clang single | clang chained | MSVC single | MSVC chained |
|---|---:|---:|---:|---:|
| mat4f, v3 | 3.91 | 11.13 | 4.11 | 12.11 |
| mat4f, avx | 4.28 | 11.45 | 4.40 | 11.85 |
| mat4f, v2 | 4.29 | 10.03 | 4.32 | 10.06 |

### mat4 at v3

The clearest gain: 2.3-2.5 ns less latency and 9-10% more throughput on both compilers. It puts
v3 at about the latency of the v4 inverse (11.3-11.8 ns).

---

### mat4f

The latency falls by 0.8-2.2 ns at every level on both compilers. With MSVC the throughput also
improves a little everywhere. With clang it is 2-3% worse at v4 and avx and 3% worse at v3 (in
batch mode 6%), because the shortened |M| takes a few more operations.

The `packed` form keeps clang's v3 throughput within 1% of the library's, but gives back 0.3-0.5
ns of the latency gain at v2 and avx and with MSVC at v3. `short` is the better trade at every
level.

## mat4 at avx, v2 and v1 (2026-12-09)

### What changes

At avx, with no FMA and no lane permutes but vperm2f128, the library forms D#C and A#B in one
register each and then needs two vperm2f128 and a blend for each product that takes them. The
`short` form makes them straight in the two shuffles the products take, [ p0 p3 p0 p3 ] and
[ p2 p1 p2 p1 ], from the rows' halves copied into both halves of a register: twice the
arithmetic for D#C and A#B, but no lane crossing between them and the blocks. |M| is formed in
place as at v3, with its sum in lanes 2 and 3 so that one swap of halves broadcasts it, and the
rows are formed while 1 / |M| is computed. `short bcast` loads the rows' halves with
vbroadcastf128 instead of permuting them.

At v1 and v2 the library's order was already short. The `short` form takes [ dc_k ab_k ] and the
blocks' determinants straight from swapped unpacks rather than swapping them afterwards, and
divides [ 1 -1 ] by |M| rather than flipping a sign after the division. `short 2div` divides a
second time for [ -1 1 ] / |M| instead of swapping the first.

Every version gives the library's bits on every matrix, with clang and with MSVC.

---

### Results

Legend: ns per inverse, the library → the version, the faster of the two runs; lower is better.
Single measures throughput, chained latency.

| | clang batch | clang single | clang chained | MSVC batch | MSVC single | MSVC chained |
|---|---:|---:|---:|---:|---:|---:|
| mat4, avx, short | 5.49 → 5.65 | 5.61 → 5.35 | 13.67 → 11.25 | 5.98 → 5.58 | 6.23 → 5.72 | 14.38 → 11.06 |
| mat4, avx, short bcast | 5.49 → 6.21 | 5.61 → 5.96 | 13.67 → 11.63 | 5.98 → 5.21 | 6.23 → 5.15 | 14.38 → 11.59 |
| mat4, v2, short | 6.33 → 6.30 | 6.34 → 6.20 | 11.40 → 10.74 | 6.16 → 6.18 | 6.26 → 6.19 | 11.39 → 10.69 |
| mat4, v2, short 2div | 6.33 → 6.41 | 6.34 → 6.37 | 11.40 → 10.78 | 6.16 → 6.39 | 6.26 → 6.39 | 11.39 → 10.78 |

At avx, `short` takes 2.4-3.3 ns off the latency on both compilers, and puts it at the v3
inverse's (11.4-11.8 ns). Its throughput is 4-8% better, except clang's batch mode, 3% worse.
`short bcast` is the fastest with MSVC in throughput, but 6-13% slower than the library with
clang and 0.4-0.5 ns behind `short` in latency, so `short` is the better trade.

At v2, `short` takes about 0.7 ns off the latency, and its throughput is within 1% of the library's
or better. The second division costs throughput and gains nothing.

v1 was checked for bits but not timed; it runs the same code as v2.

## In the library

All three `short` forms replaced the library's on 2026-12-08: mat4 at v3 in
`src/vecmath/avx/mat4_avx.inl`, mat4f at v4 and below v4 in `src/vecmath/avx/mat4f_avx.inl`, and
mat4f at v1 and v2 in `src/vecmath/sse/mat4f_sse.inl` (the same order without FMA). The tests
pass at every level with zig and MSVC, debug and release, and with gcc. `mat4f-avx-exact` still
finds the scalar formulas' bits at every level, and `mat4-inverse-zmm-exact` the library's.
The two mat4 `short` forms of 2026-12-09 (not `short bcast` or `short 2div`) replaced the
library's the same day: mat4 at avx in `src/vecmath/avx/mat4_avx.inl`, with D#C and A#B made by
`avx::mat2_adj_mul_shuffled` in `src/vecmath/avx/helpers/mat2_blocks.inl` (its former avx block
products went unused and were removed), and mat4 at v1 and v2 in `src/vecmath/sse/mat4_sse.inl`.
The tests pass at every level with zig and MSVC, debug and release, and with gcc.

In `speed.cpp` the library now times as the `short` forms did, so `exact.cpp` compares them
with themselves; it stays as the record of the check made before the move. In the single mode of
`benchmarks/simd_paths` the default v1 and v2 mat4 inverse now takes 6.5 ns with clang (6.8-6.9
before) and 6.7 with MSVC.

### Against VECMATH_FAST_SIMD at v2

With `VECMATH_FAST_SIMD` the v1 and v2 mat4 inverse uses cofactors from shared 2x2 subfactors
instead of the block method (`explorations/mat4_avx_paired`), with other bits in the last places.
The shorter default leaves it this much ahead, measured on 2026-12-09 with `speed.cpp` built with
and without the macro, and with `benchmarks/simd_paths`.

Legend: ns per inverse, the default → fast SIMD, the faster of two runs; lower is better. Single
measures throughput, chained latency.

| | clang single | clang chained | MSVC single | MSVC chained | simd_paths single, clang | simd_paths single, MSVC |
|---|---:|---:|---:|---:|---:|---:|
| mat4, v2 | 6.16 → 5.55 | 10.74 → 9.38 | 6.01 → 5.58 | 10.80 → 9.37 | 6.47 → 6.01 | 6.71 → 5.65 |

Fast SIMD still takes 7-16% less time per independent inverse and about 1.4 ns (13%) less
latency. Before the shorter default it took 12-17% less time in `simd_paths` (5.7-6.0 against
6.8-6.9 ns).
