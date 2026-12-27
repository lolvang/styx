# Exploration: mat4 and mat4f inverse with the block products in zmm registers

The library's `inverse` for mat4 (double) and mat4f uses the 2x2 block method
(`explorations/mat4_inverse`). Each 2x2 block sits in its own register: a ymm of four doubles, or
an xmm of four floats. At v4 a zmm holds two double blocks or four float blocks, so two or four
block products could be computed in one instruction. This exploration checks whether that is
faster, and whether it can keep the library's bits.

The determinant uses the two-row Laplace expansion, not the block products, so it has nothing to
share and isn't part of this.

## Files

- `variants.h` holds the zmm versions.
  - The mat4 (double) version keeps two blocks per zmm, paired so that one instruction computes
    two of the four products: X with W and Y with Z. The library's ymm helpers become zmm twins
    that shuffle within each 256-bit half. It comes in two forms that differ only in how the
    block pairs are built from the rows. `permutes` builds each of the four pairs with its own
    two-register permute. `swaps` builds two of them and gets the other two by swapping their
    halves.
  - The mat4f version keeps all four blocks in one zmm. The four block products then take one
    multiply and one fused multiply-add. Two of them multiply by an adjugate, which needs a
    different shuffle of the second factor and a subtraction instead of an addition. A
    per-lane variable shuffle picks the right second factor in each lane. The subtraction
    becomes an addition of the negated product, which gives the same bits. The block determinants,
    the determinant of the matrix and the scaling by its reciprocal also run on all four blocks
    at once.
  - Two more mat4 forms, `short` and `direct` (added 2026-12-08), do the same arithmetic as
    `permutes` with the permutes moved off the critical path; see the last section.
- `exact.cpp` compares each zmm version with the library's `inverse`, bit for bit. It runs over
  1 000 000 random matrices per type: every 5th has a zero or -0 element, every 13th an infinity,
  and every 17th is singular. It also checks four matrices whose inverses are exact: an identity,
  a diagonal, a translation and a permutation.
- `speed.cpp` times the library and the zmm versions in three modes over 128 matrices in L1.
  - **batch:** one inverse per loop iteration, so the compiler may overlap them.
  - **single:** four per iteration with a compiler barrier between them, as in
    `benchmarks/simd_paths`.
  - **chained:** each inverse takes the previous one's result, so the time is the latency.

  Each time is the fastest of 15 samples, and the whole set runs twice.

## Running

Both need a CPU with AVX-512 and build for this machine's CPU.

```sh
python build.py explore mat4-inverse-zmm-exact
python build.py explore mat4-inverse-zmm-speed
```

```bat
python build.py explore mat4-inverse-zmm-exact -Dcompiler=msvc
python build.py explore mat4-inverse-zmm-speed -Dcompiler=msvc
```

## What it showed (2026-12-06, Ryzen 9 9950X3D, Zen 5)

All three zmm versions give the library's bits on every matrix, with clang and with MSVC.

Legend: ns per inverse, the faster of the two runs; lower is better. Batch and single measure
throughput (independent inverses), chained measures latency (each inverse waits for the last).
The speedup is the library's time divided by the zmm version's; above 1 is faster.

| | clang library → zmm | speedup | MSVC library → zmm | speedup |
|---|---:|---:|---:|---:|
| mat4f, batch | 3.99 → 2.67 | 1.49 | 4.43 → 2.65 | 1.67 |
| mat4f, single | 4.07 → 2.54 | 1.60 | 4.53 → 2.62 | 1.73 |
| mat4f, chained | 13.76 → 12.57 | 1.09 | 13.76 → 12.50 | 1.10 |
| mat4, batch (permutes) | 4.60 → 4.29 | 1.07 | 5.32 → 4.16 | 1.28 |
| mat4, single (permutes) | 4.71 → 4.25 | 1.11 | 5.56 → 4.14 | 1.34 |
| mat4, chained (permutes) | 14.72 → 15.40 | 0.96 | 16.36 → 15.89 | 1.03 |

The `swaps` form of mat4 was no better than `permutes` anywhere. With clang it ran within
0.05 ns of `permutes`. With MSVC it was 0.3 ns slower in single mode and 0.9 ns slower chained.

The two runs agreed within 0.2 ns everywhere.

### mat4f

Four blocks per zmm pays off clearly. Throughput is 1.5-1.7 times the library's on both
compilers, and the two compilers now agree, where the library's version was 0.4-0.5 ns slower
with MSVC. The latency improves by about 1.2 ns. The whole inverse is one chain of zmm
instructions, where the library's runs four xmm chains side by side and combines them.

### mat4 (double)

Two blocks per zmm halves the number of block-product instructions, but the pairs cost
two-register permutes to build. Throughput gains 7-11% with clang and 28-34% with MSVC, which
brings MSVC level with clang. Latency barely moves: 0.7 ns worse with clang and 0.5 ns better
with MSVC. The permutes that build the pairs and pick out the rows sit on the critical path,
where the library uses cheaper in-lane shuffles.

## In the library

Both moved into the library at v4 on 2026-12-06: the mat4f version into
`src/vecmath/avx/mat4f_avx.inl`, and the `permutes` form of mat4 into `src/vecmath/avx/mat4_avx.inl`,
with its zmm block products in `src/vecmath/avx/helpers/mat2_blocks.inl`. The tests pass at every
level with zig and MSVC, debug and release, and on Linux. `mat4f-avx-exact` still finds the same
bits as the scalar formulas at every level.

`benchmarks/simd_paths` at v4 agrees with the times above. Legend: ns per inverse, before → after,
lower is better.

| | clang single | clang batch | MSVC single | MSVC batch |
|---|---:|---:|---:|---:|
| mat4f | 4.00 → 2.63 | 4.05 → 2.67 | 4.49 → 2.67 | 4.52 → 2.66 |
| mat4 | 4.65 → 4.34 | 4.88 → 4.35 | 5.48 → 4.27 | 5.49 → 4.36 |

`benchmarks/mixed` at v4, where the inverse runs inside mixed programs, shows the same. Legend:
ns per inverse (a fitted cost) and per whole program run (measured), before → after, lower is
better.

| | clang inverse | clang whole program | MSVC inverse | MSVC whole program |
|---|---:|---:|---:|---:|
| float | 4.46 → 2.85 | 2.89 → 2.74 | 5.04 → 2.97 | 3.16 → 2.96 |
| double | 4.75 → 4.09 | 3.71 → 3.68 | 6.27 → 5.17 | 4.18 → 4.08 |

Since the library now holds these versions, `exact.cpp` compares them with themselves; it stays
as the record of the check that was made before the move. (From 2026-12-08 the library's mat4
inverse is the `short` form of the last section.)

## A shorter critical path for mat4 (2026-12-08)

In the chains benchmark the library's v4 mat4 inverse was about 2 ns slower than the ymm version
when each inverse waits on the last (clang 13.8 -> 15.6 ns, MSVC 14.1 -> 16.4), although its
throughput was better. Its critical path held several lane-crossing permutes of about 3 cycles
each: one to swap the halves of A#B and D#C, one per shuffle of them in the block products, one to
gather x2 x3 z2 z3 for the determinant, one more in its reduction, and two to form the rows after
the scaling by 1 / |M|.

The `short` form keeps every arithmetic operation, with the same operands in the same order, and
moves those permutes off the path:

- the shuffled inputs of A#B and D#C are taken straight from M's rows, one permute each
- Y and Z are made as [ Z | Y ], so A#B and D#C need no swap of halves
- |M| multiplies x2 x3 and z2 z3 where they already are (the same lanes of the two registers) by
  row 0 shuffled ahead of time, so only the final broadcast crosses lanes
- the rows are formed while 1 / |M| is computed, and multiplied by it last

The `direct` form also makes A#B and D#C in the two shuffles the block products need, straight
from M's rows. It saves one more permute on the path but adds six to the work.

Both give the library's bits on every matrix, with clang and with MSVC.

Legend: ns per inverse, run 1 / run 2; lower is better. Batch and single measure throughput,
chained measures latency.

| | clang batch | clang single | clang chained | MSVC batch | MSVC single | MSVC chained |
|---|---:|---:|---:|---:|---:|---:|
| permutes (the library) | 4.34 / 4.34 | 4.30 / 4.29 | 15.39 / 15.37 | 4.19 / 4.19 | 4.20 / 4.21 | 15.92 / 15.85 |
| short | 3.85 / 3.76 | 3.97 / 3.95 | 12.17 / 12.16 | 3.90 / 3.86 | 3.90 / 3.89 | 11.59 / 11.54 |
| direct | 4.13 / 4.10 | 4.15 / 4.13 | 12.25 / 12.23 | 4.17 / 4.15 | 4.15 / 4.15 | 11.98 / 11.99 |

`short` cuts the latency by 3.2 ns with clang and 4.3 ns with MSVC, which puts it below the ymm
version's (about 14 ns), and its throughput improves too, by 7-11%. `direct` is no faster chained
and slower in throughput, so the extra permutes cost more than the one they save.

`short` replaced `permutes` in `src/vecmath/avx/mat4_avx.inl` on 2026-12-08, and the zmm
adjugate product it no longer needs left `src/vecmath/avx/helpers/mat2_blocks.inl`. The tests pass
at every level with zig and MSVC, debug and release, and every form here still gives the library's
bits. In this program the library now times as `short` did: clang 3.7 batch and 12.0 chained,
MSVC 3.7 and 11.6 (ns per inverse, lower is better).
