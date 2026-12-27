# Exploration: avx vec4 and quat dot

The avx and avx2 paths' `dot`, `len_sqr`, `len` and `norm` of `vec4` and `quat` summed the
products with a cross-lane `vperm2f128` and two 256-bit `vhaddpd`: `( p0 + p1 ) + ( p2 + p3 )`.
The scalar code sums `( ( p0 + p1 ) + p2 ) + p3`, so the results were not the scalar ones bit for
bit. Speed was at parity with scalar (`dot` 0.73 ns, 1.0×).

## What the library does now

`sum4_sd` (in `vecmath.h`, avx and avx2 builds only) adds the products in the scalar order on the
128-bit halves:

```
lo = low half of p             [ p0 p1 ]
hi = high half of p            [ p2 p3 ]   (vextractf128)
s  = lo + unpackhi( lo, lo )   p0 + p1
s  = s + hi                    ( p0 + p1 ) + p2
s  = s + unpackhi( hi, hi )    ( ( p0 + p1 ) + p2 ) + p3
```

- `dot` = `sum4_sd( a * b )`, `len_sqr` = `dot( a, a )`.
- `len` = `sqrtsd` of the sum (the old one took a 256-bit `vsqrtpd` of four copies).
- `norm` = `a / l` with `l` the `sqrtsd` of the sum broadcast to four lanes (`vmovddup` +
  `vinsertf128` on avx, `vbroadcastsd` on avx2): one square root, then the scalar version's
  four divides.

`exact.cpp` checks all four for `vec4` and `quat` over 4 000 000 random pairs (half with elements
in [-100, 100], half scaled by 2^-500 .. 2^500, with zeros of both signs, infinities, NaN, a
denormal and a large value mixed in, and every 11th pair all -0 products), and counts how often the
old `dot` differed from the scalar formula.

With FMA (v3, v4; since 2026-12-04) `dot4_sd` replaces `sum4_sd`: the same order with the first
pair fused, `( fmadd( a0, b0, a1 b1 ) + p2 ) + p3`, as in the scalar formula. `exact.cpp` compares
with that formula at v3 (`std::fma`); the old version is still compared with the plain dot.

## Running

```sh
python build.py explore avx-vec4-dot-exact
```

```bat
python build.py explore avx-vec4-dot-exact -Dcompiler=msvc
```

## What it showed (2026-12-04)

0 differences from the scalar formulas for `dot`, `len_sqr`, `len` and `norm` (every element) of
`vec4` and `quat` on avx and avx2, with clang and MSVC. The old `dot` differed in about 345 000 of
4 000 000 (almost all from the same-magnitude half; the inputs differ slightly between the clang
and MSVC standard libraries).

Speed (`benchmarks/simd_paths`, scalar time / SIMD time at the same instruction set):

| vec4 dot | clang before | clang now | MSVC before | MSVC now |
|---|---:|---:|---:|---:|
| avx, single | 1.01 | 2.06 | 1.01 | 2.03 |
| avx2, single | 1.01 | 2.00 | 0.99 | 2.06 |
| avx, batch | 1.01 | 2.00 | 1.00 | 2.03 |
| avx2, batch | 0.44 | 0.94 | 0.99 | 1.97 |

`dot` went from 0.73 to 0.36 ns: one 128-bit extract and two in-lane unpacks instead of a
cross-lane permute and two 256-bit horizontal adds. `len` and `norm` stay at parity (0.97-1.01×):
they are bound by the square root and the divides. clang's batch mode vectorises the scalar loop
across elements on avx2 (and for `len` / `norm` on both paths), which still wins there.
