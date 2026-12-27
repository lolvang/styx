# sin/cos explorations

The code that led to `sin_cos` in `src/vecmath/sincos.inl`. It compares the C library, Intel SVML
(MSVC), x87 `fsincos` (clang inline asm) and several polynomial variants, for speed and for
accuracy. It predates the library's API rules, so it still uses out-parameters.

- `sincos_poly.h`: all polynomial variants:
  - float and double;
  - range reductions: in float, in double, Cephes' 3-part π/4, an exact 5-part split, FMA;
  - float computed through double;
  - `_checked` versions that fall back to `std` for huge angles.
- `sincos_bench.cpp`: speed of every variant (std, SVML, x87, the polynomials), as throughput and
  as latency in ns per sin+cos call. Every lane of every result is stored and checked against a
  reference, so the optimiser can't drop work.
- `accuracy.cpp`: maximum and mean error in ulp per angle range. It uses random angles and angles
  within a few ulp of the zeros of sin/cos, where an inexact range reduction shows.

## Running

Zig (clang), from the repo root:

```sh
python build.py explore sincos-bench
python build.py explore sincos-accuracy
python build.py explore sincos-accuracy -Dcpu=x86_64   # SSE2 only: the branches without FMA/AVX
```

MSVC (the same steps and options; `sincos-bench` needs AVX2, its `min_level` is v3):

```bat
python build.py explore sincos-bench -Dcompiler=msvc
python build.py explore sincos-accuracy -Dcompiler=msvc
```

## What it showed

- SSE and AVX have no sin/cos instruction. SVML's `_mm_sin_ps` and the like are library calls,
  and clang calls `std::sin` and `std::cos` separately.
- A polynomial with a double-precision Cephes reduction is fast but can be off by millions of ulp
  near the zeros of sin/cos. An exact reduction keeps every range within 1 ulp:
  - with FMA: π/4 as the sum of three doubles;
  - without FMA: π/4 in five parts, each short enough that multiplying it by the octant is exact.
- Float computed through the double algorithm and rounded once is correctly rounded. It costs
  about 1-2 ns per call more than the float polynomial.
- SVML is the fastest on MSVC but up to 2 ulp off for float and 3-4 ulp for double, and its
  results differ from clang's.

That is why styx defaults to the shared double algorithm (quality) on every compiler, and
`VECMATH_FAST_TRIG` switches to SVML on MSVC or the float polynomial on clang.

Narrowed 2026-12-07: measured in a real kernel (chains' orbit camera, two `sin_cos` per run),
SVML double was 5-37% slower than the default and clang's float polynomial 10% slower at the
levels with FMA (6-7% faster without it), while SVML float was 1.4-1.7x faster. `VECMATH_FAST_TRIG`
now changes only float on MSVC; the clang float polynomial was removed from the library and
stays here as a variant.

Since 2026-12-05 styx also fuses the polynomials at the levels with FMA (`VECMATH_HAS_FMA`): the
variant "FMA red. + poly" (`sincos_pd_fma_fpoly`) has the same accuracy and is about 15% faster
(`explorations/fma`, sin_cos).
