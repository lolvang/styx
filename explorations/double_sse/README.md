# Exploration: double vectors on SSE2 (v1 and v2)

Below the avx level the double types ran the scalar code. Step 3 of the CPU-level work gives them
SSE2 code, one type group at a time; this covers vec2, vec3, vec4 (`src/vecmath/sse/vec2_sse.inl`,
`vec3_sse.inl`, `vec4_sse.inl`), quat (`quat_sse.inl`), mat2, mat3 and mat4 (`mat2_sse.inl`,
`mat3_sse.inl`, `mat4_sse.inl`).

## What the library does now

At v1 and v2 a double vector or quat works on the two 128-bit halves of its storage, `h[0] = [ x y ]` and
`h[1] = [ z w ]`. vec2 needs only the low half; vec3 does its z lane with the `_sd` forms, which
leave w as it is (+0). Every operation follows the scalar formula bit for bit:

- `dot`, `len_sqr`, `len` and `norm` add the products in the scalar order (`( p0 + p1 ) + p2 ...`)
  with `_sd` adds; `norm` takes one square root and divides by it, as the scalar code does.
- Negation flips the sign bit (`-x`, so `-( +0 )` is -0, as in the scalar code; the avx code
  computed `0 - x` until 2026-12-06 and now flips the sign bit too).
- `==` and `!=` use unordered compares, so a NaN lane makes `==` false and `!=` true, as in the
  scalar code.

quat `a * b` and `rotate` add their terms in the scalar order too. Where the scalar code
subtracts a product, the SSE code may add the negated product, or add `s * r` for `-tr * r`, which
gives the same bits.

`vec3 cross` keeps the scalar formula: clang builds it with an unaligned load of `[ y z ]` and two
shuffles, and no SSE version was faster (below). There are no SSE4.1 branches: nothing in these
types needs one.

Since 2026-12-04 the vector operations' `dot`, `len_sqr`, `len`, `norm` and `cross` are fused
with FMA, and since 2026-12-05 quat `a * b`, `*=` and `rotate` and the mat2 and mat3 `a * b`,
`*=`, `m * v`, `v * m`, `determinant` and `inverse`, and the same mat4 operations, so
`exact.cpp`'s references for them fuse with `VECMATH_HAS_FMA` (`std::fma`). Built at
avx, v3 and v4 (outside `python build.py explore double-sse-exact`) it reported only `-a` and quat `conj`: the
avx code negated as `0 - a`, which gives +0 for a +0 element where the scalar `-a` gives -0. Since
2026-12-06 the avx code flips the sign bit too.

## Files

- `exact.cpp` checks every vec2, vec3, vec4, quat, mat2, mat3 and mat4 operation against the scalar formula, bit for bit
  on all four lanes (unused lanes must be +0), over 1 000 000 random input triples with zeros, -0,
  infinities and NaNs mixed in, plus `rot_90`, `rot_n90`, `cross`, quat `a * b`, `rotate`, `conj` and the conversions.

## Running

```sh
python build.py explore double-sse-exact
```

```bat
python build.py explore double-sse-exact -Dcompiler=msvc
```

Both run v2, v1 and the scalar level (where the check checks itself).

## What it showed (2026-12-04)

Exact: 0 differing results at v2, v1 and the scalar level with clang and MSVC. Built at v3 the same
check finds the avx code's known differences, such as negation as `0 - x`. It also found that the
avx `==` / `!=` compared ordered, so vectors with a NaN compared equal; they now compare unordered,
as here.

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
check also showed that the avx quat `a * b` added its four terms in another order than the scalar
code (`ro + ( ko + ( jo + io ) )`), so it differed in the last bit. Every level now adds them as
`( ro + io ) + ( jo + ko )`; see `explorations/quat_mul_order`.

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

### mat2 and mat3 (2026-12-04)

A matrix row is a `vec_union` like a vector: mat2 works on the low halves (the high ones stay +0),
mat3 on both, with the `_sd` forms or a final `[ z +0 ]` move where lane 3 could become -0 or NaN.
`a * b` and `v * m` broadcast the elements of the left row; `m * v` adds the row products
transposed; `mat3 inverse` takes the crosses of the rows in registers and transposes them, as the
avx code does. Exact: 0 differing results at v2, v1 and the scalar level with clang and MSVC.

The bench, single mode, ns, scalar → sse:

| operation | clang v1 | clang v2 | MSVC v1 | MSVC v2 |
|---|---|---|---|---|
| mat2 a*s | 0.42 → 0.41 | 0.43 → 0.44 | 0.46 → 0.42 | 0.46 → 0.42 |
| mat2 a*b | 0.78 → 0.76 | 0.75 → 0.69 | 0.98 → 0.77 | 0.98 → 0.77 |
| mat2 m*v | 0.47 → 0.37 | 0.44 → 0.45 | 0.69 → 0.32 | 0.69 → 0.32 |
| mat2 v*m | 0.45 → 0.34 | 0.44 → 0.44 | 0.47 → 0.36 | 0.46 → 0.35 |
| mat2 transpose | 0.77 → 0.36 | 0.72 → 0.36 | 0.73 → 0.38 | 0.73 → 0.38 |
| mat2 inverse | 1.43 → 1.44 | 1.43 → 1.44 | 2.81 → 1.44 | 2.82 → 1.44 |
| mat3 a+b | 1.39 → 1.30 | 1.37 → 1.27 | 1.43 → 1.29 | 1.43 → 1.29 |
| mat3 a*s | 0.95 → 0.88 | 0.97 → 0.85 | 0.99 → 0.88 | 1.00 → 0.88 |
| mat3 a*b | 2.29 → 2.46 | 2.17 → 2.26 | 3.10 → 2.52 | 3.09 → 2.51 |
| mat3 m*v | 0.99 → 0.83 | 1.01 → 0.92 | 1.19 → 0.83 | 1.19 → 0.83 |
| mat3 v*m | 0.90 → 0.81 | 0.91 → 0.90 | 0.89 → 0.82 | 0.89 → 0.81 |
| mat3 transpose | 1.17 → 0.78 | 1.17 → 0.76 | 1.08 → 0.75 | 1.08 → 0.75 |
| mat3 inverse | 4.22 → 4.31 | 4.26 → 4.26 | 6.33 → 4.28 | 6.36 → 4.27 |

- `mat2 a+b` (and `a-b`, `+=`, `-=`) keeps the scalar formula: the SSE version gained on neither
  compiler (clang 0.96×, MSVC 0.99×). Both `determinant`s keep it too, as on every level.
- `mat3 a*b` is 4-7 % slower than clang's scalar build, but MSVC gains 1.23×, so it stays.
- `mat3 v*m` first used the `_sd` forms on the high half, as `a * b` does; at v2 clang then loaded
  each element of `v` twice (`movddup` and `movsd` from memory) and the loop was load-bound
  (1.07 ns, against 0.78 at v1). The broadcasts at full width with a final `[ z +0 ]` move bring it
  to 0.90; the same change made `a * b` slower (MSVC 2.52 → 2.79), so `a * b` keeps the `_sd`
  forms.
- `mat3 inverse` is bound by the divider (six `divpd`/`divsd` against three `vdivpd` for avx);
  clang's scalar build is as fast.

### mat4 (2026-12-04)

Each row on its two halves. `a * b`, `v * m` and `m * v` as for mat3. `determinant` and `inverse`
use the two-row Laplace expansion and the 2x2 block method, the formulas the scalar code and every
other level use (`explorations/mat4_avx_paired`). The inverse pairs the blocks X with W and Z with
Y in one register (`[ x_k w_k ]`, `[ z_k y_k ]`), so it needs no broadcasts.
Exact: 0 differing results at v2, v1 and the scalar level with clang and MSVC.

Legend: `scalar ns → sse ns (speedup)`. ns = time per operation in the bench's single mode
(`benchmarks/simd_paths`), lower is better; speedup = scalar ns / sse ns, above 1× the sse code is
faster. Scalar = the `VECMATH_SCALAR` build of the same compiler for the same CPU. MSVC builds v1
and v2 with the same instructions for these types, so its column is v1 (v2 within 0.02 ns).

| operation | clang v1 | clang v2 | MSVC v1 |
|---|---|---|---|
| mat4 transpose | 2.07 → 1.08 (1.92×) | 2.06 → 1.08 (1.91×) | 2.05 → 1.09 (1.88×) |
| mat4 determinant | 2.96 → 1.86 (1.59×) | 2.96 → 1.78 (1.66×) | 2.78 → 1.92 (1.45×) |
| mat4 inverse | 12.25 → 6.75 (1.81×) | 13.92 → 6.62 (2.10×) | 10.61 → 6.82 (1.55×) |
| mat4 m*v | 1.56 → 1.29 (1.21×) | 1.27 → 1.20 (1.06×) | 1.95 → 1.29 (1.51×) |
| mat4 v*m | 1.11 → 1.00 (1.11×) | 1.12 → 1.20 (0.93×) | 1.17 → 0.99 (1.18×) |
| mat4 a*b | 4.38 → 4.42 (0.99×) | 3.91 → 3.76 (1.04×) | 4.98 → 4.61 (1.08×) |

- `determinant` and `inverse` were measured again after the switch to the block formulas
  (2026-12-04). The earlier SSE code kept the scalar cofactor formulas paired in registers and was
  faster at these levels (1.70-1.72 and 5.70-5.98 ns); `explorations/mat4_avx_paired` has the
  comparison.
- The element-wise operations (`a ± b`, `±=`, `-m`, `a * s`, `/ s`, `per_elem_mul`) keep the scalar
  formulas. In SSE, `a + b` ran the same 8 loads, adds and stores as clang's scalar build but
  slower (1.75 against 1.46 ns, the loads grouped before the stores; the avx code shows the same
  0.86× at v3 and v4), and MSVC gained 1.01-1.06×. `a * s` must be written element by element:
  through the 16-value constructor (pairs of `setr` here) MSVC took 1.82 ns against 1.15.
