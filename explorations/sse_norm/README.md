# Exploration: sse4 / sse2 norm

`norm( vec4f )` and `norm( quatf )` divide by the length. Both are bound by the divider (a square
root and a division), so on the test machine (Zen 5) every form sits near the same floor, about
1.3 ns. The bench still put them at 0.93-0.94× the scalar code:

- sse4 used `a / sqrt( _mm_dp_ps( a, a, 0xff ) )`. MSVC ran it at 1.42 ns, clang at 1.26.
- sse2 summed with shuffles, then `_mm_set_ps1( _mm_cvtss_f32( _mm_sqrt_ps( s ) ) )`. MSVC ran
  it at 1.31 ns, clang at 1.41.

## What the library does now

Both paths sum the squares as `dot` does, take `_mm_sqrt_ss` of the sum and broadcast the result:

```
s = ( p0 + p1 ) + ( p2 + p3 )   in lane 0 (sse4: movehdup / movehl, sse2: shuffles)
l = sqrt_ss( s )
a / [ l l l l ]
```

`_mm_dp_ps( .., 0xff )` sums in the same order, so the results are bit for bit the old ones on
both paths.

Why not `dpps`: its speed depends on the loop, not on the code around it. In `speed.cpp` two
identical copies of the `dpps` loop in one executable ran anywhere from 1.22 to 1.49 ns, from copy
to copy and run to run, on both compilers. The same loop alone in an executable of its own still
ran 1.40 ns with MSVC (so the size of the bench executable is not the cause), and random input
data changed nothing. The sum forms stay within 0.03 ns.

Why `sqrt_ss` and not `sqrt_ps`: with `sqrt_ps`, clang moves the broadcast in front of the square
root (two `shufps` and an `addps`, then `sqrtps` of four equal lanes). That ran at 1.39-1.45 ns
on clang every time. `sqrt_ss` makes the broadcast depend on the root, and clang keeps the order.

With FMA (v3, v4; since 2026-12-04) the norm's sum is fused as the scalar formula is
(`dot4_fma_ss` in `vecmath.h`); this check builds without FMA and compares the unfused sum.

## Running

```sh
python build.py explore sse-norm-exact
python build.py explore sse-norm-speed
```

```bat
python build.py explore sse-norm-exact -Dcompiler=msvc
python build.py explore sse-norm-speed -Dcompiler=msvc
```

## What it showed (2026-12-04)

`exact.cpp`: 0 results differing from `a / sqrt( ( p0 + p1 ) + ( p2 + p3 ) )` over 4 000 000
random vectors per type, with zeros of both signs, infinities, NaN, a denormal and a large value
mixed in, on the sse4 and sse2 paths, with clang and MSVC.

`speed.cpp`, ns per norm, two copies of each loop, two runs:

| Form | clang (x86-64-v3) | MSVC (AVX2) |
|------|------------------:|------------:|
| `dpps` | 1.24-1.49 | 1.28-1.43 |
| sum, `sqrt_ps`, broadcast | 1.40-1.46 | 1.33-1.37 |
| sum, `sqrt_ss`, broadcast | 1.30-1.34 | 1.33-1.36 |

(Two builds of the program; within a build the sum forms move by at most 0.03 ns, `dpps` by up
to 0.2.)

Bench (`benchmarks/simd_paths`, float single mode, scalar time / SIMD time at the same instruction
set): every vec4 and quat norm row on sse4 and sse2 is now 0.98-1.02×, with clang and MSVC, at
1.30-1.33 ns (before: 0.93-1.06×, 1.26-1.43 ns).
