# Explorations

Research code: experiments that compare ways of implementing something before styx commits to
one, and that keep the evidence behind a decision. None of it is part of the library or the tests.
It may break the library's rules (out-parameters, `auto`) and code style, because it measures
alternatives rather than shipping one.

Each exploration has its own folder with its sources and a README. The README
says what was tried, how to run it and what it showed.

| Folder | Explores | Zig (clang) | MSVC |
|---|---|---|---|
| [`sincos/`](sincos/README.md) | sin/cos variants for `sin_cos`: speed and accuracy | `zig build sincos-bench`, `zig build sincos-accuracy` | `python build.py sincos-bench`, `python build.py sincos-accuracy` |
| [`mat4_inverse/`](mat4_inverse/README.md) | mat4 `inverse` methods: accuracy of the old SIMD version, the scalar formula and the 2x2 block method | `zig build mat4-inverse-accuracy` | `python build.py mat4-inverse-accuracy` |
| [`mat4_determinant/`](mat4_determinant/README.md) | mat4 `determinant` methods: accuracy of the old SIMD version, the scalar formula and the two-row Laplace expansion | `zig build mat4-determinant-accuracy` | `python build.py mat4-determinant-accuracy` |
| [`quat_rotate/`](quat_rotate/README.md) | quat `rotate` with lane rotations instead of broadcasts: bit for bit the scalar formula on every SIMD path; `rotate_fast` (two cross products): 1.25-1.45× faster, about 1.35× the error (up to 2×) | `zig build quat-rotate-exact`, `zig build quat-rotate-accuracy` | `python build.py quat-rotate-exact`, `python build.py quat-rotate-accuracy` |
| [`mat3_inverse/`](mat3_inverse/README.md) | mat3 `inverse` from row crosses in registers: bit for bit the scalar formula on every SIMD path | `zig build mat3-inverse-exact` | `python build.py mat3-inverse-exact` |
| [`mat2_mul_vec/`](mat2_mul_vec/README.md) | mat2 `m*v` and `v*m` in registers (row broadcasts; both rows in one register): bit for bit the scalar formulas on every SIMD path | `zig build mat2-mul-vec-exact` | `python build.py mat2-mul-vec-exact` |
| [`mat2_add/`](mat2_add/README.md) | mat2f / mat2 `a+b`, `a-b`, `+=`, `-=` on whole rows on every SIMD path (z and w stay +0): bit for bit the scalar formulas; double add is L2-bound at the bench size, 1.35x in L1 | `zig build mat2-add-exact`, `zig build mat2-add-l1` | `python build.py mat2-add-exact`, `python build.py mat2-add-l1` |
| [`mat3_mul_vec/`](mat3_mul_vec/README.md) | mat3 `m*v` and `v*m` in registers (row broadcasts, transposed products): bit for bit the scalar formulas on every SIMD path | `zig build mat3-mul-vec-exact` | `python build.py mat3-mul-vec-exact` |
| [`sse4_dot/`](sse4_dot/README.md) | sse4 `dot` / `len_sqr` with shuffles and adds instead of `_mm_dp_ps`: bit for bit the old results | `zig build sse4-dot-exact` | `python build.py sse4-dot-exact` |
| [`avx_vec3_dot/`](avx_vec3_dot/README.md) | avx / avx2 `dot( vec3 )` on the 128-bit halves instead of 256-bit hadds: bit for bit the scalar formula | `zig build avx-vec3-dot-exact` | `python build.py avx-vec3-dot-exact` |
| [`avx_vec4_dot/`](avx_vec4_dot/README.md) | avx / avx2 `dot`, `len_sqr`, `len` and `norm` of vec4 and quat summed in the scalar order on the 128-bit halves: bit for bit the scalar formulas, `dot` 2× faster | `zig build avx-vec4-dot-exact` | `python build.py avx-vec4-dot-exact` |
| [`sse_norm/`](sse_norm/README.md) | sse4 / sse2 `norm` of vec4f and quatf with the dot sum and `sqrt_ss` instead of `_mm_dp_ps` / a broadcast `sqrt_ps`: bit for bit the old results, steady speed on both compilers | `zig build sse-norm-exact`, `zig build sse-norm-speed` | `python build.py sse-norm-exact`, `python build.py sse-norm-speed` |
| [`fast_norm/`](fast_norm/README.md) | float `norm` with rsqrt and a Newton step instead of sqrt and division: accuracy, speed, the divider's limits; was `VECMATH_FAST_NORM`, dropped 2026-12-07 (slower in real kernels) | `zig build fast-norm-variants` (and `-soft-sqrt`, `-divider`) | `python build.py fast-norm-variants` (and `-soft-sqrt`, `-divider`) |
| [`mat4f_avx/`](mat4f_avx/README.md) | `mat4f` on whole-matrix registers from the avx level (two ymm, one zmm at v4), `a * b` with FMA from AVX2: bit for bit the scalar formulas (fused `a * b`: clang's fusion), store forwarding, speed, 64-byte alignment | `zig build mat4f-avx-exact`, `zig build mat4f-avx-speed`, `zig build mat4f-avx-align` | `python build.py mat4f-avx-exact`, `python build.py mat4f-avx-speed`, `python build.py mat4f-avx-align` |
| [`double_sse/`](double_sse/README.md) | the double types on SSE2 at v1 and v2: bit for bit the scalar formulas; `dot` 2×, MSVC `clamp` 2×, quat `a * b` 1.1-1.3×, transposes 1.4-2×, MSVC mat2/mat3 `inverse` 1.5-2×, mat4 `inverse` 1.55-2.1× and `determinant` 1.45-1.65× | `zig build double-sse-exact` | `python build.py double-sse-exact` |
| [`mat4_align/`](mat4_align/README.md) | `mat4` (double) at 64-byte alignment: MSVC's v4 `a + b` (merged into zmm) twice as fast aligned, nothing else changes | `zig build mat4-align` | `python build.py mat4-align` |
| [`quat_mul_order/`](quat_mul_order/README.md) | the summation order of the quat `a * b` lanes: one order on every level, so all levels give the same bits; pairwise `( ro + io ) + ( jo + ko )` as fast as the old avx chain on SIMD and slightly more accurate | `zig build quat-mul-order-accuracy` | `python build.py quat-mul-order-accuracy` |
| [`mat4_avx_paired/`](mat4_avx_paired/README.md) | mat4 (double) `determinant` and `inverse`: the scalar cofactor formulas paired in avx registers against the 2x2 block method, and the switch of the scalar and SSE2 code to the block formulas so every level gives the same bits | `zig build mat4-avx-paired-exact`, `zig build mat4-avx-paired-speed` | `python build.py mat4-avx-paired-exact`, `python build.py mat4-avx-paired-speed` |
| [`mat4_inverse_zmm/`](mat4_inverse_zmm/README.md) | mat4 and mat4f `inverse` at v4 with the 2x2 block products in zmm registers (two double or four float blocks per register), against the library's bits and speed | `zig build mat4-inverse-zmm-exact`, `zig build mat4-inverse-zmm-speed` | `python build.py mat4-inverse-zmm-exact`, `python build.py mat4-inverse-zmm-speed` |
| [`mat4_inverse_path/`](mat4_inverse_path/README.md) | mat4 `inverse` below v4 and mat4f `inverse` at every level with the shorter critical path of the v4 mat4 inverse: the same bits, 0.7-3.3 ns less latency | `zig build mat4-inverse-path-exact`, `zig build mat4-inverse-path-speed` | `python build.py mat4-inverse-path-exact`, `python build.py mat4-inverse-path-speed` |
| [`avx_float/`](avx_float/README.md) | AVX, FMA and AVX-512 candidates for the float types' avx code (mat3f `a * b`, `a + b` and `inverse` on ymm/zmm, quatf `a * b` in two ymm, broadcasts from memory, v4 write masks): all give the library's bits; only mat3f `a * b` gains much (1.3-1.6×), and only if every mat3f writer stores rows 0-1 with one 32-byte store | `zig build avx-float-exact`, `zig build avx-float-speed` | `python build.py avx-float-exact`, `python build.py avx-float-speed` |
| [`fma/`](fma/README.md) | fused multiply-add at the levels with FMA (v3, v4, scalar on an FMA target): which products each operation fuses, the accuracy of the plain and fused forms, and the speed | `zig build fma-accuracy` | `python build.py fma-accuracy` |
| [`arena_push/`](arena_push/README.md) | styx arena pushes against `new`/`delete`, `malloc`/`free` and `std::vector`: a typed push 0.55-0.64 ns warm, as fast as a hand-written bump pointer and 30× cheaper than the heap; the typed fast path that skips the alignment step, and the untyped one that aligns the position instead of the address | `zig build arena-push-speed` | `python build.py arena-push-speed` |
| [`arena_stats/`](arena_stats/README.md) | the cost of memory statistics counters on an arena's push: a locked atomic add 4 ns per push (7×), a plain, `thread_local` or relaxed-store counter 0.02-0.2 ns; a high-water mark kept at rewind and a relaxed-store `pos` for polling are free | `zig build arena-stats-cost` | `python build.py arena-stats-cost` |
| [`arena_fill/`](arena_fill/README.md) | ways to fill an arena with data: `push_array( src, n )` copies as fast as `memcpy` in cache; one `push_array( n )` plus a write loop beats a push per element by up to 2×; zeroing before overwriting costs up to 1.9×; `push_array( src, n )` copies types with a trivial copy constructor with `mem::copy`: on MSVC 2.7x faster than `memcpy` in L3, 20% slower beyond it | `zig build arena-fill-speed` | `python build.py arena-fill-speed` |
| [`mem_copy/`](mem_copy/README.md) | run-time size copies from 16 bytes to 64 MiB: styx's pieces and large path against `rep movsb`, memcpy and non-temporal stores; `rep movsb` dropped (slow below 32 KiB, non-temporal at a few MiB on Zen 5), the unrolled large path from 256 bytes (MSVC 1.7x at 4 KiB), non-temporal stores only beyond the L3 (`mem::copy_stream`); backwards when dst and src 4K-alias | `zig build mem-copy-speed` | `python build.py mem-copy-speed` |
| [`arena_array/`](arena_array/README.md) | growing an array on an arena against `std::vector`: growing in place while the array is the arena's last allocation pushes as fast as a dedicated arena (1.2 ns per 32-byte element beyond the cache) with only unused capacity as waste; arrays growing in turn can't, and copy (3.6-4 ns, 2.7× the data); fixed 16 KiB blocks behind a directory fix that (1.5 ns, no waste) but give up the contiguous slice and waste a block per small array; a factor of 1.5 wastes more than 2; memcpy and per-element copies cost the same, mat4 included | `zig build arena-array-speed` | `python build.py arena-array-speed` |
| [`arena_map/`](arena_map/README.md) | open-addressing hash maps on an arena against `std::unordered_map` and `std::map`: builds 2-20× faster, finds 1.3-2.6× faster beyond the cache with integer keys, close with string keys; erase by marking costs nothing on hits, a mark in the slot's tag makes erased-key misses cheaper beyond the cache, a mark by the entry makes them cheaper in cache; growing by doubling leaves the arena at about 8× the live data; fixed blocks behind a directory cut that to 4.5× (entries in blocks) or 2.9× (slots too, by extendible hashing), for hits 5-30% slower beyond the cache and, with slot blocks, slower growth | `zig build arena-map-speed` | `python build.py arena-map-speed` |
| [`arena_string/`](arena_string/README.md) | a string builder and slices on an arena against `std::string`, `string_view`, `to_chars`, `snprintf` and streams: joins and generated lines 2.5-7× faster than `std::string`; growing in place with doubling beats exact growth and copying; styx's `mem::copy` is 1.3-3× slower than `memcpy` for short appends | `zig build arena-string-speed` | `python build.py arena-string-speed` |

Both builds take the same steps and options. build.py finds Visual Studio itself and writes to
`build\msvc\<step>`, with each program's asm listing gzipped (`zless`, `rg -z`).

## Adding an exploration

1. Add a folder here with the sources and a `README.md` (what was tried, how to run it, what it
   showed).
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
