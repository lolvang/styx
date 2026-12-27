# Exploration: sse4 dot

The sse4 path's `dot( vec3f )`, `dot( vec4f )`, `dot( quatf )` and `len_sqr` used `_mm_dp_ps( a, b,
0xff )`. On the test machine (Zen 5) `dpps` is slow: the sse4 `dot` took 1.26 ns, 0.43-0.57×
the scalar code at the same instruction set, while the sse2 path, which multiplies and adds the
halves with shuffles, was 1.9-2.6×.

## What the library does now

Multiply, add each element to its neighbour (`movehdup`, SSE3), add the two pair sums:

```
p = a * b                  [ p0 p1 p2 p3 ]
s = p + movehdup( p )      [ p0+p1 .. p2+p3 .. ]
s = s + movehl( s )        ( p0 + p1 ) + ( p2 + p3 )
```

`dpps` with mask 0xff sums in exactly this order, so the results are bit for bit the old ones,
and for `vec3f` (w = 0) the scalar formula's `( ax bx + ay by ) + az bz`. `len_sqr` is now
`dot( a, a )`.

`len` and `norm` kept `dpps` (`norm` of vec4f and quatf no longer does: see
[`sse_norm`](../sse_norm/README.md)). Both are bound by the divider: `len` by its square root (0.82 ns,
the same as the scalar code), `norm` by a square root and a division (1.25-1.4 ns, a bare
`sqrt` + `div` loop takes 1.23-1.31 ns). The `dpps` latency hides behind them. Replacing it was
tried (2026-12-04): `len` with the sum above and `sqrt_ss` stayed at 0.82 ns; `norm` with a
broadcast sum (shuffle + add twice) went from 1.25 to 1.40 ns with clang and MSVC, and a
microbenchmark of five ways to build the sum put them all within noise of the `sqrt` + `div`
floor. In a loop bound by long-latency operations, fewer instructions waiting behind them beats a
faster but longer sum. Only a reciprocal (multiply by `1 / sqrt`, or `rsqrt`) would remove a
divider operation, and it changes the results.

`exact.cpp` checks this over 4 000 000 random pairs, with zeros of both signs, infinities, NaN, a
denormal and a large value mixed in.

With FMA (v3, v4; since 2026-12-04) the sse4 code fuses these sums as the scalar formulas are
(`dot3_fma_ss`, `dot4_fma_ss` in `vecmath.h`: `vec3f` `fmadd( ax, bx, ay by ) + az bz`, `vec4f`
and `quatf` `fmadd( ax, bx, ay by ) + fmadd( az, bz, aw bw )`), so they no longer match `dpps`;
this check builds at v2. `len` and `norm` use the fused sum and `sqrt_ss` there instead of
`dpps`. Also since then `dot( vec3f )` adds `( p0 + p1 ) + p2` without the w lane: `p2 + p3`
turned a -0 `p2` into +0, so a dot of -0 products gave +0 where the scalar code gives -0.

## Running

```sh
python build.py explore sse4-dot-exact
```

```bat
python build.py explore sse4-dot-exact -Dcompiler=msvc
```

## What it showed (2026-12-04)

0 results differing from `_mm_dp_ps` and 0 `vec3f` results differing from the scalar formula,
with clang and MSVC.

Speed (`benchmarks/simd_paths`, single mode, scalar time / SIMD time at the same instruction set):

| sse4 | clang before | clang now | MSVC before | MSVC now |
|------|-------------:|----------:|------------:|---------:|
| vec3 dot | 0.43 | 1.86 | 0.45 | 1.97 |
| vec4 dot | 0.57 | 1.95 | 0.58 | 2.61 |

clang compiles sse4 and sse2 vec4 `dot` to the same instructions; the remaining gap between them
(0.37 against 0.28 ns) moves with code placement, not with the code.
