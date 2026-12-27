# Exploration: avx vec3 dot

The avx and avx2 paths' `dot( vec3 )` and `len_sqr( vec3 )` used the vec4 code: a 256-bit
multiply, a cross-lane `vperm2f128` and two 256-bit `vhaddpd`, summing `( p0 + p1 ) + ( p2 + p3 )`
with `p3 = 0`. That took 0.73 ns, as long as vec4's `dot`, while the scalar code took 0.56 ns:
0.77× with both clang and MSVC.

## What the library does now

```
p  = a * b                   [ p0 p1 p2 0 ]   (256-bit)
lo = low half of p           [ p0 p1 ]
hi = high half of p          [ p2 0 ]         (vextractf128)
s  = lo + unpackhi( lo, lo ) p0 + p1
s  = s + hi                  ( p0 + p1 ) + p2
```

Two scalar adds on the 128-bit halves instead of two 256-bit horizontal adds, and the order is
the scalar formula's `( ax bx + ay by ) + az bz`. `len_sqr` is `dot( a, a )`. `len` and `norm`
keep their code: they are bound by the square root (and division).

The old version added `p2 + 0` before the pair sum, which turns a -0 into +0: when every product
is -0 the scalar formula gives -0 and the old version +0. The new one is the scalar formula bit for
bit. `exact.cpp` checks `dot` and `len_sqr` over 4 000 000 random pairs (elements scaled by
2^-500 .. 2^500, with zeros of both signs, infinities, NaN, a denormal and a large value mixed in,
and every 11th pair all -0 products), and counts how often the old version differed.

With FMA (v3, v4; since 2026-12-04) the first pair is fused as in the scalar formula,
`fmadd( ax, bx, ay by ) + az bz` (`dot3_sd` in `vecmath.h`), and `exact.cpp` compares with that
formula there (`std::fma`); the old version is still compared with the plain one.

## Running

```sh
python build.py explore avx-vec3-dot-exact
```

```bat
python build.py explore avx-vec3-dot-exact -Dcompiler=msvc
```

## What it showed (2026-12-04)

0 differences from the scalar formula for `dot` and `len_sqr` on avx and avx2, with clang and
MSVC; the old `dot` differed in 363 637 of 4 000 000 (the all -0 pairs).

Speed (`benchmarks/simd_paths`, scalar time / SIMD time at the same instruction set):

| vec3 dot | clang before | clang now | MSVC before | MSVC now |
|---|---:|---:|---:|---:|
| avx, single | 0.77 | 1.67 | 0.76 | 1.84 |
| avx2, single | 0.78 | 1.70 | 0.77 | 1.65 |
| avx, batch | 0.74 | 1.38 | 0.74 | 1.77 |
| avx2, batch | 0.44 | 0.89 | 0.75 | 1.60 |

clang's batch mode vectorises the scalar loop across elements on avx2, which still wins slightly.
