# Exploration: quat product summation order

Each lane of the quaternion product `a * b` (double) is a sum of four products. Before, the levels
added them in different orders: the scalar and SSE2 code as written in the formula,
`( ( ar bi + ai br ) + aj bk ) - ak bj`, the avx code as `ro + ( ko + ( jo + io ) )`. So the avx
results differed from the scalar ones in the last bit. Here ro is ar times an element of b, and
io, jo and ko are ai, aj and ak times one, with the formula's signs.

Every level now uses the same order, picked for the SIMD code rather than for the scalar code: the
scalar order costs the avx code permutes, while the avx orders cost the scalar and SSE2 code
nothing.

quatf (float) had the same mismatch, its sse code adding `ro + ( ko + ( jo + io ) )` and its
scalar code the formula's order; since 2026-12-05 it adds pairwise too. With FMA (v3, v4, the
scalar level on an FMA target) each pair is fused on its first product,
`fmadd( ar, b., io ) + fmadd( aj, b., ko )`; see `explorations/fma`.

## What was tried

- **chain**: `ro + ( ko + ( jo + io ) )`, the old avx order.
- **pairwise**: `( ro + io ) + ( jo + ko )`. One add fewer in a row, and a smaller error bound
  (two roundings per term instead of up to three).
- First, the scalar order on avx: the products of permuted elements of a and b, 7 cross-lane
  permutes instead of 3. Bit for bit, but 0.02-0.3 ns slower than the old avx code (clang avx
  0.76 → 0.89 ns, MSVC avx 0.77 → 1.05). Blending the old three permuted products into the
  scalar order was slower still (clang v3 1.05 ns).

Both orders were written in the scalar, SSE2 and avx code and checked with
`explorations/double_sse/exact.cpp`: 0 differing results at every level (scalar, v1, v2, avx, v3,
v4) with clang and MSVC.

The scalar code writes every lane as a plain sum with the minus signs on the a factor
(`aj * bk + -ak * bj`): `-x * y` is `-( x * y )` exactly, and adding it gives the bits of
subtracting `x * y`. With all four lanes of the same shape clang vectorises the chain order
(clang `*=` at v3 1.22 → 0.86 ns). `*=` stays element by element: `*this = *this * o` cost MSVC
4.3 ns instead of 1.8 at v1 and v2.

## How to run

`accuracy.cpp` compares the three orders (the old scalar order, chain, pairwise) against a
double-double reference, over 2 000 000 products per set.

```sh
python build.py explore quat-mul-order-accuracy
```

```bat
python build.py explore quat-mul-order-accuracy -Dcompiler=msvc
```

The speeds come from `benchmarks/simd_paths` with a `quat *=` line added and every other
operation left out, each order built at every level for the level's oldest CPU (clang:
`x86_64`, `x86_64_v2`, `sandybridge`, `x86_64_v3`, `x86_64_v4`; MSVC: no `-arch`, `AVX`, `AVX2`,
`AVX512`), next to the scalar code built for the same CPU.

## What it showed (2026-12-04)

Accuracy (clang; MSVC's random numbers differ, the ranking is the same):

Legend: the error of each lane divided by 2^-52 |a| |b| (the size of the products), mean and
max over all lanes, lower is better; correctly rounded = share of lanes equal to the reference
rounded to double, higher is better.

| inputs | old scalar order | chain | pairwise |
|---|---|---|---|
| elements in [-1, 1] | 0.151 / 1.50, 51.0% | 0.151 / 1.50, 51.0% | 0.147 / 1.18, 51.8% |
| unit quaternions | 0.149 / 1.09, 50.4% | 0.149 / 1.09, 50.4% | 0.146 / 0.95, 51.3% |
| a near conj( b ) (lanes cancel) | 0.125 / 1.46, 17.7% | 0.131 / 1.64, 17.7% | 0.130 / 1.26, 18.1% |

Speed, SIMD code, single mode:

Legend: ns per operation, minimum of 7 runs, lower is better; each cell is
old / chain / pairwise, where old is the code before this change (scalar order on v1/v2, chain on
avx/v3/v4).

| level | clang `a*b` | clang `*=` | MSVC `a*b` | MSVC `*=` |
|---|---|---|---|---|
| v1 | 1.27 / 1.23 / 1.23 | 1.28 / 1.24 / 1.21 | 1.31 / 1.29 / 1.30 | 1.34 / 1.28 / 1.28 |
| v2 | 1.22 / 1.08 / 1.07 | 1.25 / 1.09 / 1.06 | 1.33 / 1.31 / 1.30 | 1.34 / 1.28 / 1.27 |
| avx | 0.73 / 0.73 / 0.72 | 0.74 / 0.74 / 0.76 | 0.74 / 0.75 / 0.76 | 1.41 / 1.41 / 1.38 |
| v3 | 0.75 / 0.76 / 0.73 | 0.76 / 0.78 / 0.76 | 0.72 / 0.73 / 0.69 | 1.18 / 1.23 / 1.18 |
| v4 | 0.72 / 0.73 / 0.72 | 0.76 / 0.73 / 0.71 | 0.69 / 0.68 / 0.67 | 1.18 / 1.18 / 1.16 |

Speed, scalar code (`VECMATH_SCALAR`) built for each level's CPU, single mode:

Legend: as above; old is the scalar order as the formula was written.

| CPU of | clang `a*b` | clang `*=` | MSVC `a*b` | MSVC `*=` |
|---|---|---|---|---|
| v1 | 1.40 / 1.31 / 1.47 | 1.55 / 1.34 / 1.51 | 1.76 / 1.69 / 1.79 | 1.79 / 1.69 / 1.82 |
| v2 | 1.48 / 1.24 / 1.56 | 1.35 / 1.27 / 1.60 | 1.76 / 1.69 / 1.78 | 1.79 / 1.70 / 1.82 |
| avx | 1.01 / 1.02 / 1.25 | 1.32 / 1.00 / 1.26 | 1.42 / 1.47 / 1.47 | 1.45 / 1.49 / 1.50 |
| v3 | 0.82 / 0.83 / 1.43 | 1.22 / 0.86 / 1.45 | 1.42 / 1.49 / 1.48 | 1.46 / 1.50 / 1.50 |
| v4 | 0.83 / 0.71 / 1.44 | 1.05 / 0.72 / 1.46 | 1.76 / 1.61 / 1.64 | 1.71 / 1.65 / 1.70 |

Batch mode shows the same: the SIMD orders within 0.02 ns of each other, clang's scalar pairwise
0.61 ns against 0.55 for chain at v3 and v4.

- On the SIMD code the two orders are equal within the noise, pairwise equal or slightly faster in
  most cells (v3: clang 0.76 → 0.73, MSVC 0.73 → 0.69 ns).
- In the scalar code clang vectorises the chain order (4-wide, three FMAs at v3) but not the
  pairwise one: with FMA its lanes fold the signs into different instructions (`fmadd`, `fmsub`,
  `fnmadd`) and stop looking alike. Splitting the sums into separate statements did not help.
- Pairwise is slightly more accurate: about 3% lower mean error and a 15-25% lower maximum.

Decision: pairwise on every level. The SIMD code is what runs on x86 (every x86-64 CPU has at
least the v1 code), and ARM is meant to get a NEON path; the scalar code is the reference build,
and its loss under clang is a vectorisation detail of that build.
