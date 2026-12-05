# Explorations

Research code: experiments that compare ways of implementing something before styx commits to
one, and that keep the evidence behind a decision. None of it is part of the library or the tests.
It may break the library's rules (out-parameters, `auto`) and code style, because it measures
alternatives rather than shipping one.

Each exploration has its own folder with its sources, an MSVC build script and a README. The README
says what was tried, how to run it and what it showed.

| Folder | Explores | Zig (clang) | MSVC |
|---|---|---|---|
| [`sincos/`](sincos/README.md) | sin/cos variants for `sin_cos`: speed and accuracy | `zig build sincos-bench`, `zig build sincos-accuracy` | `explorations\sincos\build_msvc.bat` |
| [`mat4_inverse/`](mat4_inverse/README.md) | mat4 `inverse` methods: accuracy of the old SIMD version, the scalar formula and the 2x2 block method | `zig build mat4-inverse-accuracy` | `explorations\mat4_inverse\build_msvc.bat` |
| [`mat4_determinant/`](mat4_determinant/README.md) | mat4 `determinant` methods: accuracy of the old SIMD version, the scalar formula and the two-row Laplace expansion | `zig build mat4-determinant-accuracy` | `explorations\mat4_determinant\build_msvc.bat` |
| [`quat_rotate/`](quat_rotate/README.md) | quat `rotate` with lane rotations instead of broadcasts: bit for bit the scalar formula on every SIMD path | `zig build quat-rotate-exact` | `explorations\quat_rotate\build_msvc.bat` |
| [`mat3_inverse/`](mat3_inverse/README.md) | mat3 `inverse` from row crosses in registers: bit for bit the scalar formula on every SIMD path | `zig build mat3-inverse-exact` | `explorations\mat3_inverse\build_msvc.bat` |
| [`mat2_mul_vec/`](mat2_mul_vec/README.md) | mat2 `m*v` and `v*m` in registers (row broadcasts; both rows in one register): bit for bit the scalar formulas on every SIMD path | `zig build mat2-mul-vec-exact` | `explorations\mat2_mul_vec\build_msvc.bat` |
| [`mat2_add/`](mat2_add/README.md) | mat2f / mat2 `a+b`, `a-b`, `+=`, `-=` on whole rows on every SIMD path (z and w stay +0): bit for bit the scalar formulas; double add is L2-bound at the bench size, 1.35x in L1 | `zig build mat2-add-exact`, `zig build mat2-add-l1` | `explorations\mat2_add\build_msvc.bat` |
| [`mat3_mul_vec/`](mat3_mul_vec/README.md) | mat3 `m*v` and `v*m` in registers (row broadcasts, transposed products): bit for bit the scalar formulas on every SIMD path | `zig build mat3-mul-vec-exact` | `explorations\mat3_mul_vec\build_msvc.bat` |
| [`sse4_dot/`](sse4_dot/README.md) | sse4 `dot` / `len_sqr` with shuffles and adds instead of `_mm_dp_ps`: bit for bit the old results | `zig build sse4-dot-exact` | `explorations\sse4_dot\build_msvc.bat` |
| [`avx_vec3_dot/`](avx_vec3_dot/README.md) | avx / avx2 `dot( vec3 )` on the 128-bit halves instead of 256-bit hadds: bit for bit the scalar formula | `zig build avx-vec3-dot-exact` | `explorations\avx_vec3_dot\build_msvc.bat` |
| [`avx_vec4_dot/`](avx_vec4_dot/README.md) | avx / avx2 `dot`, `len_sqr`, `len` and `norm` of vec4 and quat summed in the scalar order on the 128-bit halves: bit for bit the scalar formulas, `dot` 2× faster | `zig build avx-vec4-dot-exact` | `explorations\avx_vec4_dot\build_msvc.bat` |
| [`sse_norm/`](sse_norm/README.md) | sse4 / sse2 `norm` of vec4f and quatf with the dot sum and `sqrt_ss` instead of `_mm_dp_ps` / a broadcast `sqrt_ps`: bit for bit the old results, steady speed on both compilers | `zig build sse-norm-exact`, `zig build sse-norm-speed` | `explorations\sse_norm\build_msvc.bat` |
| [`fast_norm/`](fast_norm/README.md) | float `norm` with rsqrt and a Newton step instead of sqrt and division (`VECMATH_FAST_NORM`): accuracy, speed, the divider's limits | `zig build fast-norm-accuracy` (and `-variants`, `-soft-sqrt`, `-divider`) | `explorations\fast_norm\build_msvc.bat` |
| [`mat4f_avx/`](mat4f_avx/README.md) | `mat4f` on whole-matrix registers from the avx level (two ymm, one zmm at v4), `a * b` with FMA from AVX2: bit for bit the scalar formulas (fused `a * b`: clang's fusion), store forwarding, speed, 64-byte alignment | `zig build mat4f-avx-exact`, `zig build mat4f-avx-speed`, `zig build mat4f-avx-align` | `explorations\mat4f_avx\build_msvc.bat` |
| [`double_sse/`](double_sse/README.md) | the double types on SSE2 at v1 and v2: bit for bit the scalar formulas; `dot` 2×, MSVC `clamp` 2×, quat `a * b` 1.1-1.3×, transposes 1.4-2×, MSVC mat2/mat3 `inverse` 1.5-2×, mat4 `inverse` 1.55-2.1× and `determinant` 1.45-1.65× | `zig build double-sse-exact` | `explorations\double_sse\build_msvc.bat` |
| [`mat4_align/`](mat4_align/README.md) | `mat4` (double) at 64-byte alignment: MSVC's v4 `a + b` (merged into zmm) twice as fast aligned, nothing else changes | `zig build mat4-align` | `explorations\mat4_align\build_msvc.bat` |
| [`quat_mul_order/`](quat_mul_order/README.md) | the summation order of the quat `a * b` lanes: one order on every level, so all levels give the same bits; pairwise `( ro + io ) + ( jo + ko )` as fast as the old avx chain on SIMD and slightly more accurate | `zig build quat-mul-order-accuracy` | `explorations\quat_mul_order\build_msvc.bat` |
| [`mat4_avx_paired/`](mat4_avx_paired/README.md) | mat4 (double) `determinant` and `inverse`: the scalar cofactor formulas paired in avx registers against the 2x2 block method, and the switch of the scalar and SSE2 code to the block formulas so every level gives the same bits | `zig build mat4-avx-paired-exact`, `zig build mat4-avx-paired-speed` | `explorations\mat4_avx_paired\build_msvc.bat` |
| [`fma/`](fma/README.md) | fused multiply-add at the levels with FMA (v3, v4, scalar on an FMA target): which products each operation fuses, the accuracy of the plain and fused forms, and the speed | `zig build fma-accuracy` | `explorations\fma\build_msvc.bat` |

Run the MSVC scripts from a Developer Command Prompt (x64); they write to `build\<folder>`.

## Adding an exploration

1. Add a folder here with the sources, a `README.md` (what was tried, how to run it, what it
   showed) and a `build_msvc.bat`.
2. In `programs.json` (repo root), add an entry per program: the step name (`<name>-…`), a
   description, the source, and optionally the levels, the CPU (`target`, the build's target CPU,
   which defaults to this machine, or `oldest`, each level's oldest CPU), the lowest level the
   program needs (`min_level`; the step is left out on a target CPU without it) and extra macros.
   `build.zig` and `build.py` make the steps from it; the comment above `addPrograms` in
   `build.zig` explains each field. Timing code that needs compiler hints (no inlining, no
   vectorising, barriers) uses the macros in [`compiler.h`](compiler.h), so clang and MSVC both
   build it.
3. Add a row to the table above.
4. When it leads to a decision, put the conclusion in its README, so the reason stays next to
   the evidence.
