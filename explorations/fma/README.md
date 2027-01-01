# Exploration: FMA

At the levels with fused multiply-add (`v3`, `v4`, and the scalar level when the compiler targets
a CPU with FMA, see `VECMATH_HAS_FMA` in `vecmath.h`) styx fuses chosen multiply-adds, rounding
once instead of twice. The scalar code writes each one with `fmadd`, `fmsub` or `fnmadd`, which
are one FMA instruction there and a plain multiply and add elsewhere; the SIMD code fuses the
same products with the FMA intrinsics. So every level with FMA gives one set of bits, and every
level without it the other, on clang and MSVC alike.

For each operation the fused form is picked for the SIMD layout: it must not be less accurate
than the plain one, and without FMA it must be the order the other levels already use. This
folder keeps the accuracy measurements and speeds behind each choice, in the order the operations
were converted (2026-12-04 to 2026-12-05). Inside the library clang's own contraction is off on
targets with FMA (`#pragma clang fp contract( off )` in `vecmath.h`), so only these forms fuse.

## Vectors and quaternions (2026-12-04)

| Operation | Fused form | Without FMA |
|---|---|---|
| `dot`, `len_sqr`, `len`, `norm` of vec2, vec2f | `fmadd( ax, bx, ay by )` | `ax bx + ay by` |
| the same of vec3, vec3f | `fmadd( ax, bx, ay by ) + az bz` | `( ax bx + ay by ) + az bz` |
| the same of vec4, quat | `( fmadd( ax, bx, ay by ) + az bz ) + aw bw` | `( ( ax bx + ay by ) + az bz ) + aw bw` |
| the same of vec4f, quatf | `fmadd( ax, bx, ay by ) + fmadd( az, bz, aw bw )` | `( ax bx + ay by ) + ( az bz + aw bw )` |
| vec3, vec3f `cross` | each element `fmsub( a, b, c d )` | `a b - c d` |

`len` and `norm` take the square root of `dot( a, a )`; `norm` divides each element by it.

- **First pair only.** The first version fused every product into the sum (a chain:
  `fmadd( az, bz, fmadd( ax, bx, ay by ) )`). In SIMD code each further fused product needs its
  elements of a and b moved to lane 0 and waits for the previous FMA, and `dot` got 40-60% slower
  at v3 (table below). Fusing the first pair needs no extra shuffle: the FMA takes the place of
  the first add. The chain is more accurate on average, but not by much.
- **vec4f and quatf add two pairs**, as their sse code always has (the order of `_mm_dp_ps`), and
  fuse each pair: the same instructions with the first add an FMA. Their scalar code summed in a
  chain until this change, so the scalar level gave other bits than the sse levels; it now adds
  the pairs too.
- **vec3f's sse `dot` adds `( p0 + p1 ) + p2`**, no longer `( p0 + p1 ) + ( p2 + p3 )`: with
  `p3 = +0` from the unused lane, a dot of -0 products gave +0 where the scalar code gives -0.
  The test now has all -0 vectors.
- **clang must not fuse on its own.** It fuses `x + a * b` within one statement when the target
  has FMA, also at levels without `VECMATH_HAS_FMA` (v1, v2 and avx built for a v3 CPU, as
  `python build.py test-all` does). So the scalar code's plain products after the first pair are their
  own statements, the plain `fmadd` fallbacks compute the product as their own statement, and the
  SSE2 vec3 `cross` (plain C at v1 and v2) names its products. MSVC never fuses at `-fp:precise`.

### Accuracy

`accuracy.cpp` computes each form with `std::fma` (so it runs on any CPU) against a
double-double reference, over 2 000 000 random inputs per line: elements in [-1, 1], and a
cancelling set (for `dot` b nearly orthogonal to a, the result about 1e-3 of the products' size;
for `cross` b nearly parallel to a).

| Operation | Set | plain | first pair | chain | pairs |
|---|---|---|---|---|---|
| float dot, 3 elements | random | 0.200 / 1.33 | **0.184 / 1.26** | 0.164 / 1.21 | |
| float dot, 4 elements | random | 0.189 / 1.21 | 0.185 / 1.43 | 0.160 / 1.43 | **0.169 / 1.17** |
| double dot, 3 elements | random | 0.200 / 1.30 | **0.184 / 1.25** | 0.164 / 1.25 | |
| double dot, 4 elements | random | 0.194 / 1.60 | **0.185 / 1.46** | 0.160 / 1.55 | 0.169 / 1.12 |
| float dot, 3 elements | cancelling | 0.129 / 0.70 | **0.109 / 0.69** | 0.092 / 0.48 | |
| float dot, 4 elements | cancelling | 0.131 / 0.85 | 0.116 / 0.85 | 0.092 / 0.62 | **0.107 / 0.85** |
| double dot, 3 elements | cancelling | 0.129 / 0.71 | **0.109 / 0.71** | 0.092 / 0.51 | |
| double dot, 4 elements | cancelling | 0.129 / 0.79 | **0.116 / 0.79** | 0.092 / 0.63 | 0.107 / 0.79 |

Legend: error in units of eps times the sum of the products' magnitudes (eps = 2^-23 for float,
2^-52 for double), mean / max over the set; lower is better. Bold: the form styx uses.

With 2 elements every fused form is `fmadd( a0, b0, a1 b1 )`: mean 0.202 → 0.170 (random) and
0.121 → 0.091 (cancelling) for both types, and `cross` the same (each element is a 2-element
difference). Every chosen form has a lower mean error than the plain one and no higher maximum.

### Speed

| Operation | clang HEAD | clang chain | clang styx | MSVC HEAD | MSVC styx |
|---|---|---|---|---|---|
| float vec3 `dot` | 0.26 | 0.36 | 0.29 | 0.27 | 0.28-0.29 |
| double vec3 `dot` | 0.26 | 0.37 | 0.29 | 0.25 | 0.28 |
| double vec4 `dot` | 0.35 | 0.54-0.55 | 0.38 | 0.34-0.35 | 0.38-0.39 |
| float vec4 `dot` | 0.26-0.27 | | 0.29 (pairs) | 0.27 | 0.29-0.30 (pairs) |
| double vec2 `dot` | 0.36-0.38 | | 0.20 | 0.36 | 0.19 |
| float vec3 `norm` | 1.24-1.26 | | 1.31 | 1.25-1.26 | 1.32 |
| float vec2 `norm` | 1.39-1.40 | | 1.31 | 1.31-1.32 | 1.31-1.32 |
| float vec3 `cross` | 0.32 | | 0.28 | 0.36 | 0.32 |
| double vec3 `cross` | 0.34-0.40 | | 0.34-0.42 | 0.40 | 0.35 |

Legend: ns per call at v3 and v4 (range over the two levels), single mode of
`benchmarks/simd_paths`, the fastest of two runs; lower is better. HEAD is the code before this
change (commit 3ae52ad); chain is the first version, which fused every product.

- **The fused `dot` stays 0.02-0.04 ns behind the plain one** on both compilers: an FMA takes a
  cycle longer than the add it replaces. Fusing the second product onto the first instead
  (`fmadd( ay, by, ax bx )`, so the FMA takes `p0` from lane 0 without a shuffle) was tried and
  was slower with MSVC (float vec3 `dot` 0.32, double vec2 `dot` 0.24 ns): it moves elements of
  both inputs, two shuffles where the first pair needs one.
- **MSVC loaded the inputs again for the FMA.** Given references to `a` and `b`, it read them from
  memory once for the multiply and again for the FMA, four loads per dot instead of two, and the
  double vec3 `dot` took 0.36 ns. The helpers in `vecmath.h` copy `a` and `b` to locals first,
  which keeps them in registers (0.28 ns). clang makes the same code either way.
- **float vec3 `norm`** used `dpps` until this change; the fused sum costs more instructions
  (0.06 ns). Its square root is now taken in lane 0 before the broadcast, as vec4f's `norm` does:
  MSVC broadcast first and took the square root of four lanes (1.41 ns); clang makes the same code
  either way.
- **double vec2 `dot`** got faster because its avx code now sums the 128-bit half (`dot2_sd`)
  instead of a 256-bit `vhaddpd`, also at the avx level (0.36 → 0.20 ns). The other `len` and
  `norm` wait for the square root and division and kept their speed.
- Nothing changed at v1 and v2 beyond code placement: loops with the same instructions as before
  moved by up to 0.35 ns in batch mode.

## Quaternions (2026-12-05)

| Operation | Fused form | Without FMA |
|---|---|---|
| quat, quatf `a * b`, `*=` (each lane) | `fmadd( ar, b., io ) + fmadd( aj, b., ko )` | `( ro + io ) + ( jo + ko )` |
| quat, quatf `rotate`: `t` (each element) | `fnmadd( rk, vj, fmadd( rr, vi, rj vk ) )` | `( rr vi + rj vk ) - rk vj` |
| `rotate`: `tr` | `-( fmadd( ri, vi, rj vj ) + rk vk )` | `-( ( ri vi + rj vj ) + rk vk )` |
| `rotate`: result (each element) | `fmadd( tk, rj, fnmadd( tj, rk, fmsub( ti, rr, tr ri ) ) )` | `( ( ti rr - tr ri ) - tj rk ) + tk rj` |

ro is ar times an element of b; io, jo and ko are ai, aj and ak times one, with the formula's
signs on the a factor (`-x * y` is `-( x * y )` exactly).

- **The product fuses each pair**, keeping the pairwise order every level already uses
  (`explorations/quat_mul_order`). The SIMD code permutes b instead of the products and puts the
  signs on the broadcast a elements, so `jo` is a product of two registers and can be fused:
  2 multiplies, 2 FMAs and 1 add instead of 4 multiplies and 3 adds.
- **`rotate` fuses every product of `t` and of the result** (a chain): unlike `dot`, every sum is
  lane by lane, so the chain costs no shuffles and replaces 5 of the 7 multiplies. `tr` is vec3's
  fused `dot`.
- **quatf `a * b` gave other bits on the sse levels than in the scalar code**, for every level
  (pre-existing): the sse code added `ro + ( ko + ( jo + io ) )`, the scalar code the formula's
  order. Both now add pairwise, as quat does.
- **`rotate`'s `tr` summed all four lanes** at v1, v2 and avx (pre-existing), adding the unused
  lane's `rr * 0`: NaN for an infinite `rr`, and the sign of a zero could flip. It now sums the
  three used lanes in lane 0, `( p0 + p1 ) + p2` as the scalar code does, then broadcasts: one more
  shuffle on sse, two on avx (table below). Setting the unused lane's product to -0 and keeping
  the four-lane sum (`p2 + -0` is `p2`) was tried and was slower still (clang: float `rotate` at v1
  1.50 ns, double at avx 1.96 ns).
- `rotation` and `rotation_x/y/z` have no sums to fuse.

### Accuracy

| Operation | Set | plain | fused (styx) | first pair |
|---|---|---|---|---|
| float `a * b` | random | 0.189 / 1.26 | **0.169 / 1.22** | |
| double `a * b` | random | 0.189 / 1.25 | **0.169 / 1.18** | |
| float `a * b` | near the identity | 0.158 / 1.18 | **0.135 / 1.15** | |
| double `a * b` | near the identity | 0.158 / 1.24 | **0.135 / 1.14** | |
| float `rotate` | random r | 0.224 / 1.93 | **0.191 / 1.73** | 0.211 / 1.73 |
| double `rotate` | random r | 0.224 / 2.08 | **0.191 / 2.08** | 0.211 / 2.08 |
| float `rotate` | unit r | 0.224 / 1.80 | **0.190 / 1.67** | 0.211 / 1.74 |
| double `rotate` | unit r | 0.224 / 1.82 | **0.190 / 1.82** | 0.211 / 1.82 |

Legend: error in units of eps (2^-23 float, 2^-52 double) times the sum of the lane's products'
magnitudes (`a * b`) or times |r|^2 |v| (`rotate`), mean / max over 500 000 inputs per line; lower
is better. Bold: the form styx uses. Elements in [-1, 1]; "near the identity" is a near
conj( b ) / |b|^2, so the vector lanes cancel. "first pair" fuses only the first product of each
of `rotate`'s sums.

### Speed

| Operation | level | clang HEAD → styx | MSVC HEAD → styx |
|---|---|---|---|
| float `a * b` | v3, v4 | 0.66-0.69 → 0.51-0.58 | 0.70-0.72 → 0.53-0.59 |
| double `a * b` | v3, v4 | 0.74-0.76 → 0.59-0.65 | 0.69-0.73 → 0.54-0.60 |
| float `rotate` | v3, v4 | 1.27 → 1.07-1.09 | 1.42 → 1.19 |
| double `rotate` | v3, v4 | 1.36-1.38 → 1.31-1.32 | 1.56-1.57 → 1.33-1.34 |
| float `rotate` | v1, v2 | 1.34-1.35 → 1.38-1.40 | 1.46 → 1.51 |
| float `rotate` | avx | 1.27 → 1.30 | 1.42 → 1.43 |
| double `rotate` | avx | 1.69 → 1.85 | 1.84 → 1.97 |

Legend: ns per call, single mode of `benchmarks/simd_paths`, the fastest of two runs (a range:
over the two levels); lower is better. HEAD is the code before this change (commit 6e8ab4c).

At v3 and v4 the fused product and `rotate` are 10-25% faster: fewer instructions (FMAs replace
multiplies and adds) and, in `rotate`, no extra shuffles. The rows at v1, v2 and avx are the cost
of the `tr` fix, no fusion: float `rotate` 2-4%, double `rotate` at avx 7-9% (two more shuffles
without AVX2's broadcast). The double `rotate` at v1 and v2 (SSE2, scalar-like code) and the
`*=` operators (not in the bench) are unchanged or use the same code as `a * b`.

## mat2 and mat3 (2026-12-05)

| Operation | Fused form | Without FMA |
|---|---|---|
| mat2, mat2f `a * b`, `*=`, `m * v`, `v * m` (each element) | `fmadd( x0, y0, x1 y1 )` | `x0 y0 + x1 y1` |
| mat3, mat3f the same | `fmadd( x2, y2, fmadd( x0, y0, x1 y1 ) )` | `( x0 y0 + x1 y1 ) + x2 y2` |
| mat2, mat2f `determinant`, det in `inverse` | `fmsub( m00, m11, m01 m10 )` | `m00 m11 - m01 m10` |
| mat3, mat3f `determinant` | each product's last multiply fused into the sum, in order | `aei + bfg + cdh - ceg - bdi - afh` |
| mat3, mat3f `inverse` | the crosses and det as vec3's fused `cross` and `dot` | the same unfused |

x and y are a row of the left factor and a column of the right one. The mat3 determinant in full:
`fnmadd( af, h, fnmadd( bd, i, fnmadd( ce, g, fmadd( cd, h, fmadd( ae, i, bf g ) ) ) ) )`.

- **The sums are lane by lane in the SIMD code** (`a * b` and `v * m` broadcast an element and
  multiply whole rows), so fusing every product but the first costs no shuffles. This is clang's
  fusion of the scalar formula, and the form mat4f `a * b` already uses: before this change clang
  gave these bits at v3 and v4 for `a * b` and `determinant`, which are scalar code there.
- **`a * b` and `*=` use the `v * m` code row by row** (row i of a times b), at every avx and sse
  level. They were scalar loops (the double ones at the avx levels, the float ones everywhere);
  written with the helpers they got slower (clang mat3f at v1 2.32 → 3.34 ns, MSVC double mat3 at
  avx 2.74 → 3.74 ns), and the old loop can't stay at the levels without FMA: clang contracts it
  when built for a CPU with FMA (`python build.py test-all`). The SIMD rows are 7-60% faster than the
  old loops, with FMA or without (table).
- **`m * v` needs the factors in the transposed layout**, not the products: column 0 (and for
  mat3 column 2) of m is multiply-added with the broadcast v.x (v.z) into the products m[i].y v.y,
  which are still taken from the rows times v and transposed after the multiply. mat3f takes all
  three columns (no cost); mat2f keeps its two rows in one register and moves the odd products
  under the even ones, added by the even lanes' FMA. w is cleared, since 0 times an infinite
  element is NaN.
- **The double mat3 `m * v` is slower with clang at v3 and v4** (0.60 → 0.84 ns; MSVC 0.65 →
  0.66-0.69): clang reloads m's rows for the column shuffles, and the loads limit it. The bench
  takes a new matrix per call, the worst case: with one matrix for many vectors the transpose can
  be hoisted. Tried: all three columns (0.92 ns in a micro benchmark), columns by `permute4x64`
  (0.87), fusing inside each row then gathering (1.14), and vec3's dot form
  `fmadd( x, vx, y vy ) + z vz` (clang 0.72, MSVC 0.77 ns). The chain, the form of the other
  operations, stayed.
  Replaced 2027-01-01, same bits: all three columns with 5 shuffles. Rows 0 and 2 share a
  register first (`permute2f128`), so one `unpacklo` and one `unpackhi` with row 1 give columns 0
  and 1, and column 2 takes an `unpacklo` of rows 0 and 1 and a `permute2f128`. In a micro
  benchmark:

  | Case | clang | MSVC |
  |---|---|---|
  | a new matrix per product | 0.80 → 0.56 | 0.65 → 0.57 |
  | one matrix, many vectors | 0.46 → 0.36 | 0.53 → 0.35 |
  | a chain, each product times the next matrix | 3.15 → 2.91 | 3.34 → 2.95 |
  | the matrix just computed | 0.83 → 0.82 | 0.88 → 0.84 |

  Legend: ns per product at v4, the fastest of 300 runs; lower is better. v3 is the same within
  0.04 ns. Also tried: `permutex2var` at v4 (0.82 with clang), the columns from single elements
  (1.09) and row 2's low half in both lanes (0.95, or 0.62 with the blends before the unpacks).
  Without FMA the columns are slower in a chain with MSVC (2.6 → 3.3), so the avx level keeps
  transposing the products.
- **The mat3 `inverse` fuses as the scalar code's `cross` and `dot`**, which fuse since the
  vectors' step: until now the scalar level on an FMA target gave other bits than v3 and v4 there
  (MSVC `/arch:AVX2`: `double_sse` reported 1 636 104 differences), now none. The AVX2 branch of
  the double inverse is FMA only (AVX2 always comes with FMA).
- The double sse code (v1, v2) is unchanged; its scalar determinants call the helpers, so clang
  can't fuse them when built for a CPU with FMA (`python build.py test-all`).
- The cofactor determinant `a ( ei - fh ) + b ( fg - di ) + c ( dh - eg )` with fused crosses and
  dot (the inverse's det) is more accurate still, and has 9 multiplies instead of 12, but it
  would change the results of the levels without FMA too, so it is left as an option (table).

### Accuracy

The sums are the 2- and 3-element dots above (2 elements: the one fused form; 3 elements: the
chain, 0.164 / 1.21 against plain 0.200 / 1.33 for random floats), `determinant` of mat2 and the
inverse's crosses are `cross`'s `a b - c d`. The mat3 determinant:

| Type | Set | plain | fused chain (styx) | cofactor | cofactor fused |
|---|---|---|---|---|---|
| float | random | 0.222 / 2.03 | **0.195 / 2.13** | 0.208 / 1.85 | 0.184 / 1.62 |
| double | random | 0.222 / 2.03 | **0.195 / 2.03** | 0.208 / 1.79 | 0.184 / 1.79 |
| float | nearly singular | 0.164 / 1.22 | **0.139 / 1.11** | 0.141 / 1.28 | 0.117 / 0.96 |
| double | nearly singular | 0.164 / 1.10 | **0.139 / 0.97** | 0.141 / 1.08 | 0.117 / 1.04 |

Legend: error in units of eps (2^-23 float, 2^-52 double) times the sum of the six products'
magnitudes, mean / max over 2 000 000 matrices per line; lower is better. Bold: the form styx
uses. Elements in [-1, 1]; "nearly singular" has row 2 = row 0 + row 1 plus noise of 1e-3. The
chain's float max on random matrices is one worst case, 0.1 eps above plain; its mean is lower.

### Speed

| Operation | level | clang HEAD → styx | MSVC HEAD → styx |
|---|---|---|---|
| float mat2 `a * b` | v1, v2, avx | 0.76-0.78 → 0.63-0.70 | 1.03-1.10 → 0.64-0.71 |
| float mat2 `a * b` | v3, v4 | 0.77-0.80 → 0.54 | 1.09 → 0.57-0.58 |
| float mat3 `a * b` | v1, v2, avx | 1.76-2.32 → 1.22-1.48 | 2.62-2.66 → 1.32-1.48 |
| float mat3 `a * b` | v3, v4 | 1.74-1.75 → 1.19 | 2.50-2.96 → 1.05-1.06 |
| double mat2 `a * b` | avx | 0.76 → 0.71 | 0.95 → 0.63 |
| double mat2 `a * b` | v3, v4 | 0.77-0.79 → 0.67-0.69 | 0.95-0.96 → 0.61 |
| double mat3 `a * b` | avx, v3, v4 | 1.74-1.76 → 1.21-1.22 | 2.52-2.74 → 1.21-1.22 |
| float mat3 `v * m` | v3, v4 | 0.56-0.57 → 0.56 | 0.44 → 0.40 |
| float mat3 `inverse` | v3, v4 | 1.94-2.00 → 1.80-1.87 | 2.05-2.06 → 1.88-1.89 |
| float mat2 `m * v` | v3, v4 | 0.29 → 0.35 | 0.34 → 0.35 |
| double mat2 `m * v` | v3, v4 | 0.41 → 0.42-0.44 | 0.29 → 0.33 |
| double mat3 `m * v` | v3, v4 | 0.60 → 0.84 | 0.64-0.65 → 0.66-0.69 |

Legend: ns per call, single mode of `benchmarks/simd_paths`, the fastest of two runs (a range:
over the levels named); lower is better. HEAD is the code before this change (commit 8f6b3c7).
The other mat2 and mat3 rows (`determinant`, the double `inverse`, mat3f `m * v`, `v * m`) and
the double sse code at v1 and v2 stay within 0.04 ns.

## mat4f (2026-12-05)

| Operation | Fused form | Without FMA |
|---|---|---|
| `m * v`, `v * m` (each element) | `fmadd( x3, y3, fmadd( x2, y2, fmadd( x0, y0, x1 y1 ) ) )`, as `a * b` | `( ( x0 y0 + x1 y1 ) + x2 y2 ) + x3 y3` |
| `determinant`: the 2x2 minors | `fmsub( m0i, m1j, m0j m1i )` | `m0i m1j - m0j m1i` |
| `determinant`: the sum | `fmadd( a23, b01, fmsub( a01, b23, a02 b13 ) ) + fmadd( a03, b12, fmsub( a12, b03, a13 b02 ) )` | `( ( a01 b23 - a02 b13 ) + a23 b01 ) + ( ( a12 b03 - a13 b02 ) + a03 b12 )` |
| `inverse` | every `a b - c d` and `a b + c d` of the block method fused on its first product, each block element `fmsub( \|D\|, a0, .. )` | the same unfused |

x and y are a row of the left factor and a column of the right one; aij and bij are the minors of
rows 0, 1 and 2, 3. mat4 (double) uses the same forms (next section).

- **The determinant fuses its last two products too** (`+ s2 s3` in the table below): more
  accurate than fusing only the minors and s0, s1, and no slower (two `movehl` instead of a mask
  and a `movehl`).
- **The inverse's lanes fuse in their own order**: `B (D#C)` gives `b1 dc3 + b0 dc1` in lane 1,
  so the scalar code fuses `b1 dc3` there (`x1 = fmsub( |D|, a1, fmadd( b1, dc3, b0 dc1 ) )`).
  Its |M| is `fmsub( a0, x3, a1 x2 ) + fmsub( b0, z3, b1 z2 )`: one more shuffle to put lanes 0
  and 2 of the fused pair sums together.
- **`m * v` transposes m instead of the products** (an FMA needs its factors in the transposed
  layout): at v3 with the same 8 shuffles that transposed the products, straight into 128-bit
  columns (the 256-bit `m4_transpose` plus row extracts was slower: clang 0.94, MSVC 1.15 ns), at
  v4 with one `permutexvar`. The elements of v are broadcast from memory (MSVC 0.83 ns with
  shuffles).
- **`v * m` is slower with clang at v3 and v4** (0.54 → 0.73 ns): clang turns the broadcasts into
  loads, 8 loads per call with m's rows, where the plain code took 3 (one wide product of all
  rows, then the row sums). Computing it from the whole-matrix registers didn't help: clang made
  the same code. MSVC is faster (0.53 → 0.46). The bench takes a new matrix per call; with m in
  registers the row loads go.

### Accuracy

| Type | Set | plain | minors, s0 s1 | + s2 s3 (styx) |
|---|---|---|---|---|
| float | random | 0.283 / 14.3 | 0.248 / 8.98 | **0.240 / 8.98** |
| double | random | 0.284 / 15.9 | 0.249 / 9.62 | **0.240 / 9.62** |
| float | nearly singular | 0.264 / 15.3 | 0.220 / 9.52 | **0.213 / 9.39** |
| double | nearly singular | 0.264 / 31.8 | 0.221 / 15.3 | **0.213 / 15.3** |

Legend: determinant error in units of eps (2^-23 float, 2^-52 double) times the sum of the six
minor products' magnitudes, mean / max over 1 000 000 matrices per line; lower is better. Bold:
the form styx uses. Elements in [-1, 1]; "nearly singular" has row 3 = rows 0 + 1 + 2 plus noise
of 1e-3. The reference is the minors and their products in double-double. The double rows are
mat4's (next section).

| Set | plain | fused (styx) |
|---|---|---|
| well conditioned | 0.168 / 3.55 | **0.136 / 2.64** |
| elements in [-1, 1] | 1.52 / 139 055 | **1.35 / 137 132** |

Legend: mat4f inverse, error of each element in units of eps (2^-23) times the largest element
of the inverse, mean / max over 500 000 matrices; lower is better. The reference is Gauss-Jordan
elimination in double. "Well conditioned" adds 4 to the diagonal; the random set has some nearly
singular matrices, which give the large maxima for both forms.

The sums of `m * v` and `v * m` are the 4-element chain of `dot` above.

### Speed

| Operation | level | clang HEAD → styx | MSVC HEAD → styx |
|---|---|---|---|
| `m * v` | v3 | 0.72 → 0.71 | 0.72 → 0.71 |
| `m * v` | v4 | 0.63 → 0.58 | 0.67 → 0.64 |
| `v * m` | v3 | 0.54 → 0.73 | 0.53 → 0.46 |
| `v * m` | v4 | 0.56 → 0.73 | 0.57 → 0.47 |
| `determinant` | v3 | 1.51 → 1.23 | 1.62 → 1.38 |
| `determinant` | v4 | 1.51 → 1.46 | 1.73 → 1.52 |
| `inverse` | v3 | 4.42 → 4.12 | 4.89 → 4.62 |
| `inverse` | v4 | 4.98 → 5.02 | 5.24 → 4.94 |

Legend: ns per call, single mode of `benchmarks/simd_paths`, the fastest of two runs; lower is
better. HEAD is the code before this change (commit 68c9f7c). The levels without FMA (v1, v2,
avx) and the other mat4f operations stay within 0.06 ns.

## mat4 (2026-12-05)

mat4 (double) fuses `a * b`, `*=`, `m * v`, `v * m`, `determinant` and `inverse` with the same
forms as mat4f (tables above), in the scalar code and in the avx code at v3 and v4. The avx (no
FMA) branch is unchanged. The determinant's accuracy is in the double rows of the mat4f table:
mean 0.284 → 0.240, max 15.9 → 9.62 for random matrices, and the max halves for nearly singular
ones (31.8 → 15.3).

- **`m * v` transposes m**, as in mat4f: `unpacklo`/`unpackhi` and `permute2f128` give the four
  columns, the elements of v are broadcast from memory, then `c1 v1` and three FMAs.
- **The determinant needs no blend**: the minors are `fmsub`, and the sum is one 256-bit `fmsub`
  and one 128-bit `fmadd` on the high halves.
- **The inverse's |M|** fuses the pair sums in one `fmadd` (`r0 col0` plus the swapped products),
  then adds lanes 0 and 2, as in mat4f.
- **Scalar `*=` had its own unfused loop**: it now calls `a * b`, like mat4f's.

### Speed

| Operation | level | clang HEAD → styx | MSVC HEAD → styx |
|---|---|---|---|
| `a * b` | v3 | 2.02 → 2.00 | 2.02 → 2.02 |
| `a * b` | v4 | 1.95 → 1.98 | 1.93 → 2.02 |
| `m * v` | v3 | 0.80 → 0.76 | 0.80 → 0.76 |
| `m * v` | v4 | 0.80 → 0.76 | 0.80 → 0.76 |
| `v * m` | v3 | 0.77 → 0.76 | 0.74 → 0.74 |
| `v * m` | v4 | 0.74 → 0.77 | 0.74 → 0.71 |
| `determinant` | v3 | 1.65 → 1.64 | 1.63 → 1.56 |
| `determinant` | v4 | 1.65 → 1.65 | 1.65 → 1.56 |
| `inverse` | v3 | 5.52 → 5.12 | 5.56 → 5.31 |
| `inverse` | v4 | 5.50 → 5.41 | 5.54 → 5.31 |

Legend: ns per call, double single mode of `benchmarks/simd_paths`, the fastest of two runs;
lower is better. HEAD is the code before this change (commit a5081f7). The levels without FMA
(v1, v2, avx) and the other mat4 operations stay within 0.06 ns, except MSVC avx `inverse`
(6.09 → 6.25), whose code did not change.

## sin_cos, contraction and the rest (2026-12-05)

- **`sin_cos` picked its reduction by the target, not the level**: `__FMA__` (MSVC `__AVX2__`),
  so a v1, v2 or avx build for a CPU with FMA used the FMA reduction and gave the FMA family's
  double bits. It now keys on `VECMATH_HAS_FMA`. A hash of 2 000 000 results per build gives two
  values for double, one for v1, v2, avx (for x86-64 and for x86-64-v3 CPUs) and scalar without
  FMA, one for v3, v4 and scalar with FMA, the same on clang and MSVC; float (computed in double
  and rounded) gives one value everywhere.
- **`sin_cos` fuses its polynomials** with `VECMATH_HAS_FMA`: every Horner step
  `fmadd( y, z, c )` and the last `ys z x + x`. Same accuracy, faster:

| Variant | max / mean ulp, sin | max / mean ulp, cos | ns per call (throughput) | ns per call (latency) |
|---|---|---|---|---|
| FMA reduction, plain polynomial | 1-2 / 0.113-0.163 | 1-2 / 0.163-0.165 | 5.16 | 22.92 |
| FMA reduction, fused polynomial (styx) | **1 / 0.116-0.164** | **1 / 0.163-0.165** | **4.30** | **21.13** |

Legend: double error against the C library over 5 angle ranges (|x| < pi to 1e9), the range of
the per-range values; ns per call of 4 sin + 4 cos lanes, SSE2 with FMA, clang at x86-64-v3, the
fastest of two runs of `python build.py explore sincos-bench`; lower is better. Float through double stays
correctly rounded (0 ulp) with both. `explorations/sincos` has the variant
(`sincos_pd_fma_fpoly`).

- **The contraction pragma**: `vecmath.h` turns clang's contraction off for the library on
  targets with FMA (`float_control( push )` ... `pop`, so user code is unaffected). Without FMA
  the pragma would only change clang's vectorising (mat3f `a * b` at v1: 2.3 → 3.5 ns), and there
  is nothing to fuse. With every operation fused explicitly it costs nothing: the bench at v1-v4
  is within noise of the previous step. A check of the test suite's IR (clang, x86-64-v3 CPU, v1,
  v3 and scalar) finds no `fmuladd` left in any library function.
- **`util`'s `Rng::frand( lower, upper )`** was the last implicit fusion (`frand() * range +
  lower`, outside `vecmath.h`): the product is now its own statement, plain on every compiler.
- **`geometric`** (`barycentric`, `line_triangle_test`) has no multiply-add of its
  own: it fuses through `dot` and `cross`.

## Running

```sh
python build.py explore fma-accuracy
```

```bat
python build.py explore fma-accuracy -Dcompiler=msvc
```

The bit-for-bit checks are in the tests (`test/vecmath/vec_reference_test.h` for the vectors and
quaternions, the quaternion product and `rotate` included, `test/vecmath/mat_reference_test.h`
for mat2 and mat3, `test/vecmath/mat4_reference_test.h` for mat4 and mat4f) and in the explorations
that check an operation at every level (`double_sse`, `avx_vec3_dot`, `avx_vec4_dot`,
`quat_rotate`, `mat2_mul_vec`, `mat3_mul_vec`, `mat3_inverse`, `mat4f_avx`), whose references
fuse with `VECMATH_HAS_FMA`.
