# Exploration: fast float norm (VECMATH_FAST_NORM, dropped 2026-12-07)

`norm( a ) = a / sqrt( s )`, `s = dot( a, a )`. On the sse paths a float `norm` costs a square
root and a division, both on the divider, and the loop is bound by it: 1.26-1.43 ns per `norm` on
the test machine (Zen 5), about the cost of a bare `sqrt` + `div` loop (1.28 ns). This looks for
a faster way that is still accurate enough, and where it lands. The library had it as an opt-in
`VECMATH_FAST_NORM` from 2026-12-04 to 2026-12-07; [Dropped](#dropped-2026-12-07) says why it went.

## The divider (`divider.cpp`)

Throughput (independent inputs) / latency (dependent chain), ns:

| | float (128-bit) | double (256-bit) |
|---|---|---|
| sqrt | 0.81 / 2.5 | 1.35 / 3.6 |
| div | 0.45 / 1.8 | 0.71 / 2.3 |
| sqrt then div | 1.28 / 4.3 | 2.07 / 5.9 |
| rsqrt (12 bits) | 0.12 / 0.7 | - |
| mul | 0.12 / 0.5 | - |

`sqrtps` and `divps` are already the fastest exact instructions; `sqrtss` costs the same as
`sqrtps`, and a 256-bit `sqrtpd` the same as two 128-bit ones. Only leaving the divider helps.

## Exact square root without the divider (`soft_sqrt.cpp`)

rsqrt, Newton steps and Markstein's FMA correction give a correctly rounded square root for
double (0 of 16 000 000 differ from `sqrtpd`) but not for float with one step (13 427 of
33 000 000 differ). It is faster in throughput (float norm 0.80 against 1.24 ns) but slower in
latency (5.9 against 4.3 ns), needs FMA (the sse paths have none), and for double the norm only
goes from 2.0 to 1.7 ns while its latency doubles. Not used.

## Reciprocal variants (`variants.cpp`)

Error of each result element in ulps against `a / sqrt( s )` with the same `s` (computed with
extra precision), and `|len( norm( a ) ) - 1|` in float epsilons, over 2 000 000 random vectors
(elements in [-1, 1] scaled by 2^-30 .. 2^30):

| float (sse, no FMA) | element ulp max / mean | \|len - 1\| max / mean | throughput / latency ns |
|---|---|---|---|
| `a / sqrt( s )` (exact) | 1.46 / 0.35 | 1.24 / 0.25 | 1.43 / 6.5 |
| `a * ( 1 / sqrt( s ) )` | 1.94 / 0.42 | 1.50 / 0.30 | 1.43 / 7.0 |
| `a * rsqrt( s )` | 4273 / 746 | 2167 / 523 | 0.37 / 3.5 |
| `a * rsqrt` + 1 Newton step | 3.49 / 0.44 | 1.95 / 0.31 | 0.78 / 5.6 |
| `a * rsqrt` + 2 Newton steps | 2.36 / 0.40 | 1.58 / 0.28 | 1.18 / 7.8 |

The exact version is itself 1.46 ulp off at worst (two roundings). Multiplying by `1 / sqrt`
gains nothing: it is still two divider operations. rsqrt alone is far too coarse. One Newton
step, `y ( 1.5 - 0.5 s y^2 )`, gives a mean error close to the exact version's (0.44 against
0.35 ulp), at most 3.5 ulp, and a result whose length is within 2 float epsilons of 1, at 1.8×
the throughput. A second step costs most of the gain.

For double (AVX2, FMA), rsqrt from a float seed needs three Newton steps: 1.89 ulp at most, 1.91
against 2.05 ns throughput, but 11.6 against 8.4 ns latency. Not worth it; double keeps the
exact code.

### Guarding the edge cases

rsqrt is only accurate for positive normal `s`: zero, denormals, infinity and NaN give results
different from (or worse than) `a / sqrt( s )`. One integer compare on the bits of `s` picks the
exact code for everything else, so those inputs give exactly the old results. Measured with the
guard: 0.83 / 5.75 ns (0.78 / 5.6 without); when every input takes the exact code, 4.66 ns
(branch and divider); with 1 input in 16 taking it at random, 1.54 ns, still faster than the
exact version on the same data (2.33 ns).

`rsqrtps` is not the same instruction on Intel and AMD (only its 1.5 × 2^-12 relative error
bound is specified), so the fast results can differ between CPU vendors.

## What the library did (2026-12-04 to 2026-12-07)

With `VECMATH_FAST_NORM` defined, the float `norm` of the sse4 and sse2 paths (later also the avx
paths; vec2f, vec3f, vec4f, quatf) multiplied by rsqrt with one Newton step when `s` is a positive normal float, and
divides by the square root otherwise. Without it (the default) `norm` is unchanged. `len` keeps
the square root in both modes: `s * rsqrt( s )` with a Newton step was no faster for vec3 and
vec4 (0.86-0.94 against 0.82 ns: the multiplies fill the FP pipes as fast as the divider runs),
only 15% faster for vec2, and 3.5 ulp off. The float path and the double paths ignore the
macro.

The sse4 fast `norm` sums `s` with shuffles (as `dot`) rather than `dpps`: without the divider
in the way, the `dpps` latency shows (vec4 1.11 against 0.93 ns).

`accuracy.cpp` (removed with the feature; it is in the git history) checked the library's fast
`norm` against the exact version: errors over 2 000 000 random vectors per type, and exact
equality on zero, tiny, huge, infinite and NaN inputs (those whose sum of squares is outside the
fast code's range; combinations of them with ordinary values whose sum is in range were skipped).

## Running

```sh
python build.py explore fast-norm-variants
python build.py explore fast-norm-soft-sqrt
python build.py explore fast-norm-divider
```

```bat
python build.py explore fast-norm-variants -Dcompiler=msvc
python build.py explore fast-norm-soft-sqrt -Dcompiler=msvc
python build.py explore fast-norm-divider -Dcompiler=msvc
```

`variants.cpp`, `soft_sqrt.cpp` and `divider.cpp` need AVX2 + FMA (`min_level` v3); their compiler
hints (no inlining, no vectorising, barriers) come from [`../compiler.h`](../compiler.h), so clang
and MSVC both build them.

## What it showed (2026-12-04)

`accuracy.cpp`, the worse of clang and MSVC (their inputs differ slightly: the standard
libraries' random distributions differ):

| | element ulp max / mean | same bits as exact | \|len - 1\| max / mean (eps) |
|---|---|---|---|
| vec2f | 3.47 / 0.49 | 53% | 1.85 / 0.32 |
| vec3f | 3.40 / 0.45 | 56% | 1.92 / 0.31 |
| vec4f, quatf | 3.62 / 0.44 | 57% | 1.94 / 0.31 |

0 differences from the exact version on the edge cases (5324 vectors), on both paths.

2026-12-05: the edge check now skips the 362 combinations whose sum of squares is in the fast
range (e.g. 0.5 with zeros): they are ordinary inputs and only matched the exact bits by chance.
`rsqrt14` (AVX-512, exactly specified, so the same on Intel and AMD) instead of `rsqrt` at v4
broke that chance (100 elements 1 ulp off) and a library test (`len( norm( 1, 2, 3 ) )` 1 ulp
above 1). Its errors were lower (element max 3.62 -> 2.84 ulp, mean 0.441 -> 0.426), but on
Zen 5 its latency is 0.87 ns against `rsqrt`'s 0.71 and the v4 fast norms got 0.04-0.13 ns
slower, so it is not used.

Speed (`benchmarks/simd_paths`, single mode, ns; clang for x86_64_v2, MSVC without `-arch`):

| | clang sse4 | clang sse2 | MSVC sse4 | MSVC sse2 | scalar clang / MSVC |
|---|---|---|---|---|---|
| vec2 norm exact | 1.43 | 1.42 | 1.33 | 1.32 | 1.33 / 1.34 |
| vec2 norm fast | 0.91 | 0.90 | 0.85 | 0.93 | |
| vec3 norm exact | 1.26 | 1.42 | 1.34 | 1.34 | 1.71 / 1.69 |
| vec3 norm fast | 1.10 | 1.08 | 1.02 | 1.03 | |
| vec4 norm exact | 1.26 | 1.42 | 1.27 | 1.33 | 1.33 / 1.33 |
| vec4 norm fast | 0.97 | 0.92 | 0.94 | 0.92 | |
| quat norm exact | 1.27 | 1.41 | 1.38 | 1.34 | 1.33 / 1.33 |
| quat norm fast | 0.99 | 0.96 | 0.94 | 0.93 | |

The fast `norm` is 1.15-1.6× the exact one (1.3× or more except clang sse4 vec3) and
1.35-1.65× the scalar code, which uses the exact
formula. Decision: opt-in, because the default stays as accurate as the scalar code and the same
on every CPU.

## Dropped (2026-12-07)

The speedups above come from `simd_paths`, whose loop runs one `norm` after another on
independent inputs, so it is bound by the divider. In real code the divider is rarely the limit.
The `chains` benchmark (49 kernels as they appear in graphics, animation and physics code, which
overlap a few inputs and are limited by how many instructions get through) measured the fast
norm 1.2-1.3x slower in every kernel that normalises, on both compilers and every level, and float
kernels as a whole 5-7% slower:

| clang v3, ns per kernel run | exact | fast |
|---|---|---|
| pose blend (nlerp) | 1.90 | 2.40 |
| camera ray | 2.16 | 2.82 |
| vertex transform | 1.86 | 2.43 |
| re-orthonormalise | 4.82 | 5.38 |

Legend: ns per kernel run on an AMD Zen 5, lower is better.

The fast path is about twelve instructions (a move to an integer register and a range check, then
rsqrt, five multiplies and adds, a broadcast and the final multiply) against three for the exact
one (sqrt, a broadcast and a divide). No reshaping gets it under the exact one's count: the
Newton step alone is four floating-point operations with or without FMA, and rsqrt without it is
only 12 bits. It only wins where the divider is the bottleneck, so the option was removed.
