# Exploration: double vectors on SSE2 (v1 and v2)

Below the avx level the double types ran the scalar code. Step 3 of the CPU-level work gives them
SSE2 code, one type group at a time; this covers vec2, vec3, vec4 (`src/vecmath/sse/vec2_sse.inl`,
`vec3_sse.inl`, `vec4_sse.inl`) and quat (`quat_sse.inl`).

## What the library does now

At v1 and v2 a double vector or quat works on the two 128-bit halves of its storage, `h[0] = [ x y ]` and
`h[1] = [ z w ]`. vec2 needs only the low half; vec3 does its z lane with the `_sd` forms, which
leave w as it is (+0). Every operation follows the scalar formula bit for bit:

- `dot`, `len_sqr`, `len` and `norm` add the products in the scalar order (`( p0 + p1 ) + p2 ...`)
  with `_sd` adds; `norm` takes one square root and divides by it, as the scalar code does.
- Negation flips the sign bit (`-x`, so `-( +0 )` is -0, as in the scalar code; the avx code
  computes `0 - x`).
- `==` and `!=` use unordered compares, so a NaN lane makes `==` false and `!=` true, as in the
  scalar code.

quat `a * b` and `rotate` add their terms in the scalar order too. Where the scalar code
subtracts a product, the SSE code may add the negated product, or add `s * r` for `-tr * r`, which
gives the same bits.

`vec3 cross` keeps the scalar formula: clang builds it with an unaligned load of `[ y z ]` and two
shuffles, and no SSE version was faster (below). There are no SSE4.1 branches: nothing in these
types needs one.

## Files

- `exact.cpp` checks every vec2, vec3, vec4 and quat operation against the scalar formula, bit for bit
  on all four lanes (unused lanes must be +0), over 1 000 000 random input triples with zeros, -0,
  infinities and NaNs mixed in, plus `rot_90`, `rot_n90`, `cross`, quat `a * b`, `rotate`, `conj` and the conversions.

## Running

```sh
zig build double-sse-exact
```

```bat
explorations\double_sse\build_msvc.bat
```

Both run v2, v1 and the scalar level (where the check checks itself).

## What it showed (2026-12-04)

Exact: 0 differing results at v2, v1 and the scalar level with clang and MSVC. Built at v3 the same
check finds the avx code's two known differences: negation as `0 - x`, and `==` / `!=` on NaN lanes
(the avx code compares ordered, so vectors with a NaN compare equal).

The bench (`benchmarks/simd_paths`, single mode, ns, each level against the scalar code built for
the same CPU):

| operation | clang v1 | clang v2 | MSVC v1 | MSVC v2 |
|---|---|---|---|---|
| vec2 dot | 0.37 → 0.19 | 0.38 → 0.19 | 0.36 → 0.19 | 0.36 → 0.19 |
| vec3 dot | 0.54 → 0.38 | 0.55 → 0.38 | 0.55 → 0.36 | 0.55 → 0.37 |
| vec4 dot | 0.71 → 0.38 | 0.72 → 0.39 | 0.71 → 0.37 | 0.71 → 0.37 |
| vec2 clamp | 0.33 → 0.34 | 0.33 → 0.34 | 0.67 → 0.34 | 0.67 → 0.34 |
| vec3 clamp | 0.60 → 0.60 | 0.60 → 0.61 | 0.88 → 0.61 | 0.88 → 0.62 |
| vec4 clamp | 0.55 → 0.61 | 0.55 → 0.60 | 1.20 → 0.61 | 1.20 → 0.62 |
| vec2 a+b, a*s | 0.26 → 0.26 | 0.26 → 0.26 | 0.28 → 0.25 | 0.28 → 0.26 |

`len`, `norm` and the divisions are bound by the square root and the divider and do not change.
clang's vec4 `a+b`, `a*s` and `clamp` read 0.06 ns slower (e.g. `a+b` 0.37 → 0.43), but its
loops for `a+b` are the same instructions in both builds, only ordered differently: the bench's
per-executable placement effect, not the code.

`vec3 cross`, ns (clang v1, clang v2, MSVC v1; scalar 0.46, 0.63, 0.64):

| version | clang v1 | clang v2 | MSVC v1 |
|---|---:|---:|---:|
| products on shuffled halves (6 shuffles) | 0.70 | 0.72 | 0.79 |
| 4 shuffles, z with `_sd` products | 0.73 | 0.73 | 0.70 |
| `[ y z ]` by unaligned loads, 2 shuffles | 0.64 | 0.64 | 0.60 |

### quat (2026-12-04)

Exact: 0 differing results at v2, v1 and the scalar level with clang and MSVC. Built at v3, the
check also shows that the avx quat `a * b` adds its four terms in another order than the scalar
code (`ro + ( ko + ( jo + io ) )`), so it differs in the last bit.

The bench, single mode, ns, scalar → sse (the bench has `a * b`, `norm` and `rotate` for quat):

| operation | clang v1 | clang v2 | MSVC v1 | MSVC v2 |
|---|---|---|---|---|
| quat a*b | 1.41 → 1.32 | 1.50 → 1.26 | 1.74 → 1.34 | 1.76 → 1.34 |
| quat norm | 2.74 → 2.80 | 2.73 → 2.76 | 2.74 → 2.71 | 2.74 → 2.71 |
| quat rotate | 2.11 → 2.27 | 2.07 → 2.07 | 2.40 → 2.14 | 2.40 → 2.14 |

`norm` is bound by the square root and the divider. `rotate` first summed `-tr` with `_sd` adds and
negated it; summing it in both lanes and adding `s * r` instead was faster on both compilers
(scratch bench, ns, clang v1 / MSVC v1: 2.41 → 2.17 / 2.26 → 2.10). clang's scalar `rotate` at v1
stays 0.16 ns faster in the bench (in the scratch bench the two were equal); MSVC gains 1.12×, so
the SSE code stays.
