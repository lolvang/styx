# Exploration: FMA

At the levels with fused multiply-add (`v3`, `v4`, and the scalar level when the compiler targets
a CPU with FMA, see `VECMATH_HAS_FMA` in `vecmath.h`) styx fuses chosen multiply-adds, rounding
once instead of twice. The scalar code writes each one with `fmadd`, `fmsub` or `fnmadd`, which
are one FMA instruction there and a plain multiply and add elsewhere; the SIMD code fuses the
same products with the FMA intrinsics. So every level with FMA gives one set of bits, and every
level without it the other, on clang and MSVC alike.

For each operation the fused form is picked for the SIMD layout: it must not be less accurate
than the plain one, and without FMA it must be the order the other levels already use. This
folder keeps the accuracy measurements and speeds behind each choice. Operations are added step
by step (the order is in the library's README, "Speed or exact results").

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
  `zig build test-all` does). So the scalar code's plain products after the first pair are their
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

## Running

```sh
zig build fma-accuracy
```

```bat
explorations\fma\build_msvc.bat
```

The bit-for-bit checks are in the tests (`test/vecmath/vec_reference_test.h` for the vectors and
quaternions, `test/vecmath/mat4_reference_test.h` for mat4f `a * b`) and in the explorations
that check an operation at every level (`double_sse`, `avx_vec3_dot`, `avx_vec4_dot`,
`mat4f_avx`), whose references fuse with `VECMATH_HAS_FMA`.
