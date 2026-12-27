# Exploration: mat2 times vec2

The SIMD paths' `mat2 * vec2` and `vec2 * mat2` (float and double) were copies of the scalar
code. MSVC lost on `v*m` on every path (single mode: sse 0.75×, avx 0.80-0.82×).

## What the library does now

All four keep the scalar formula's products and order, so the results are bit for bit the scalar
ones.

- sse `v * m`: broadcast v0 and v1 (two shuffles), `v0 m[0] + v1 m[1]` on whole rows, then z and w
  cleared to +0 with a mask (they are `v0 * 0 + v1 * 0`: -0 or NaN for negative or infinite
  elements). A first version put both rows in one register and multiplied once
  (`[ v0 v0 v1 v1 ] * [ m00 m01 m10 m11 ]`, then added the halves): one multiply fewer but four
  shuffles, and MSVC only reached 0.91×; the shuffles were the bottleneck.
- sse `m * v`: both rows in one register times `[ v0 v1 v0 v1 ]`, then the even and odd products
  added (two shuffles against a zero register, so z and w are +0).
- avx `v * m`: on the 128-bit halves (a mat2 row is `[ mk0 mk1 0 0 ]`), v0 and v1 broadcast from
  memory (`vmovddup`, as MSVC does for the scalar code and as mat4's avx `v*m` does), zero-extended
  to 256 bits.
- avx `m * v`: both rows times v on the 128-bit halves, products of each row added via unpacks.

`exact.cpp` checks both products over 2 000 000 random matrices and vectors (every 5th with a
zero or -0 element, every 13th with an infinity), including the sign of zeros and NaN positions,
and that z and w are +0.

## Running

```sh
python build.py explore mat2-mul-vec-exact
```

```bat
python build.py explore mat2-mul-vec-exact -Dcompiler=msvc
```

## What it showed (2026-12-04)

0 differing elements and 0 bad z / w on sse4 + avx2, sse2 + avx and float + double, with clang
and MSVC.

Speed (`benchmarks/simd_paths`, single mode, scalar time / SIMD time at the same instruction set):

| | clang before | clang now | MSVC before | MSVC now |
|---|---:|---:|---:|---:|
| sse4 `m*v` | 1.20 | 1.46 | 1.14 | 1.56 |
| sse4 `v*m` | 1.00 | 1.08 | 0.75 | 1.23 |
| sse2 `m*v` | 1.20 | 1.59 | 1.14 | 1.56 |
| sse2 `v*m` | 1.00 | 1.08 | 0.75 | 1.23 |
| avx `m*v`  | 1.64 | 1.43 | 1.18 | 1.39 |
| avx `v*m`  | 0.84 | 0.98 | 0.80 | 1.04 |
| avx2 `m*v` | 1.02 | 0.96 | 1.18 | 1.41 |
| avx2 `v*m` | 1.02 | 1.00 | 0.82 | 1.02 |

The double `v*m` is at parity: MSVC compiles the scalar code to the same broadcast loads,
multiplies and add. clang avx2 `m*v` moved from 0.47 to 0.50 ns (0.96×). clang compiles the
scalar `m*v` for x86_64_v3 differently: it transposes the rows to columns (two unpacks),
broadcasts v0 and v1 from memory and computes `col0 v0 + col1 v1` with a multiply and an FMA
(`-ffp-contract=on` fuses the scalar formula). That is one floating-point operation fewer than the
SIMD version's two multiplies and `vhaddpd` (clang's merge of the unpacks and add), but more
instructions, and the fused result is not the unfused formula bit for bit. Without FMA the column
method costs more than the row method used here.

## FMA (2026-12-05)

At the levels with FMA (v3, v4) both products fuse their first product, `fmadd( x0, y0, x1 y1 )`,
and the scalar code says so with `fmadd`. An FMA needs its factors in the transposed layout, not
the products: the double `m*v` multiply-adds column 0 of m (one unpack) with the broadcast v0 into
the products m[i].y v1 (unpacked from the rows times v, as before). The float `m*v` keeps both
rows in one register and moves the odd products under the even ones, added by the even lanes'
FMA. Both cost a little at v3 and v4 (double: clang 0.41 → 0.42-0.44 ns, MSVC 0.29 → 0.33; float:
clang 0.29 → 0.35, MSVC 0.34 → 0.35). 0 differing elements at every level, clang and MSVC; speed
and accuracy in `explorations/fma`.
