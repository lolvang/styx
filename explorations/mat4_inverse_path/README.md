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
zig build mat4-inverse-path-exact
zig build mat4-inverse-path-speed
```

```bat
python build.py mat4-inverse-path-exact
python build.py mat4-inverse-path-speed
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

## In the library

All three `short` forms replaced the library's on 2026-12-08: mat4 at v3 in
`src/vecmath/avx/mat4_avx.inl`, mat4f at v4 and below v4 in `src/vecmath/avx/mat4f_avx.inl`, and
mat4f at v1 and v2 in `src/vecmath/sse/mat4f_sse.inl` (the same order without FMA). The tests
pass at every level with zig and MSVC, debug and release, and with gcc. `mat4f-avx-exact` still
finds the scalar formulas' bits at every level, and `mat4-inverse-zmm-exact` the library's.
In `speed.cpp` the library now times as the `short` forms did, so `exact.cpp` compares them
with themselves; it stays as the record of the check made before the move.
