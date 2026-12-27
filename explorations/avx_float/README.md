# avx_float: AVX, FMA and AVX-512 candidates for the float types' avx code

The float types vec2f, vec3f, vec4f, quatf and mat3f got their avx files as copies of their sse
code. This exploration tries the places in those copies where AVX or a newer instruction set
might do better, and checks each candidate against the library's bits and speed.

Every candidate must give exactly the library's results: the same products and sums, fused the
same way, with only the registers or instructions changed. All of them do, on clang and MSVC, at
the avx, v3 and v4 levels (2,000,000 random inputs each, with zeros of both signs, denormals,
infinities and NaNs mixed in).

## Candidates

The code is in `variants.h`.

```
mat3f a + b        rows 0-1 in one ymm, row 2 in an xmm
mat3f a * b        rows 0-1 of the product in one ymm, from a 32-byte load of a's rows 0-1
                   or from two 16-byte loads and an insert
mat3f inverse      the three result rows divided in a ymm and an xmm (2 divisions, not 3);
                   also with the first two cross products paired in one ymm; at v4 all three
                   rows divided in one zmm
quatf a * b        two of the four partial products per ymm, b permuted per half with
                   _mm256_permutevar_ps, then the halves added
quatf a * b        the library's code with the elements of a broadcast from memory
vec3f v * s, sgn   v4 only: a write mask instead of an and, one ternary-logic op for sgn
```

## Running it

```
python build.py explore avx-float-exact
python build.py explore avx-float-speed
python build.py explore avx-float-exact -Dcompiler=msvc
python build.py explore avx-float-speed -Dcompiler=msvc
```

Each level is built for its oldest CPU, so the compiler has only the level's instructions. The
speed program times each operation over 128 inputs in four modes. Batch and single measure
throughput (single puts a compiler barrier between calls, as `benchmarks/simd_paths` does).
Chained feeds each result into the next call and measures latency. Fresh first stores the input
with the library's negation, which writes a mat3f as three 16-byte rows, and then runs the
operation on it; its time includes the negation.

## Results

Measured on an AMD Zen 5 CPU (Ryzen 9 9950X3D), zig 0.17.1 (clang 22) and MSVC, 2026-12-07.

Legend: ns per operation, the fastest of 15 samples, library → candidate; lower is better.
Two runs agreed within 0.05 ns except where noted.

### mat3f a * b, rows 0-1 in one ymm (32-byte load)

| Level | Compiler | batch | chained | fresh |
|---|---|---|---|---|
| avx | clang | 1.23 → 0.98 | 2.72 → 2.41 | 2.02 → 1.46 |
| v3 | clang | 1.16 → 0.74 | 2.87 → 2.69 | 1.96 → 5.76 |
| v4 | clang | 1.19 → 0.77 | 2.88 → 2.73 | 1.96 → 5.70 |
| avx | MSVC | 1.32 → 0.92 | 2.77 → 4.38 | 1.82 → 5.56 |
| v3 | MSVC | 1.07 → 0.79 | 2.77 → 4.16 | 1.40 → 1.20 |
| v4 | MSVC | 1.04 → 0.79 | 2.78 → 4.14 | 1.40 → 1.20 |

Throughput improves by 1.3-1.6× everywhere. Two things stand in the way. First, the 32-byte load
waits whenever rows 0 and 1 were just written by two separate 16-byte stores (the fresh column:
2.9× slower). Whether that happens depends on the writer and on the compiler: clang at avx
splits the load in two, MSVC at v3 and v4 apparently merges the negation's stores. Second, MSVC's
latency gets 1.5× worse.

The insert variant does not avoid the stall on clang, which merges the two loads into one 32-byte
load anyway. On MSVC it avoids the stall (fresh 1.82 → 1.40 at avx) but keeps only part of the
throughput gain (1.32 → 1.01) and still adds latency (2.77 → 3.35).

### mat3f a + b, rows 0-1 in one ymm

Clang at v3 and v4 gains throughput (0.62 → 0.45), but the fresh case stalls (1.07 → 3.6). MSVC
gains nothing (0.44 → 0.45) and its latency goes from 0.38 to 1.73 ns.

### mat3f inverse

| Variant | clang avx | clang v3 | clang v4 | MSVC avx | MSVC v3 | MSVC v4 |
|---|---|---|---|---|---|---|
| 2 divisions | 2.06 → 2.21 | 1.80 → 1.84 | 1.79 → 1.62 | 2.09 → 2.10 | 1.91 → 1.91 | 1.91 → 1.91 |
| paired crosses, 2 divisions | 2.06 → 2.42 | 1.80 → 1.91 | 1.79 → 1.67 | 2.09 → 2.17 | 1.91 → 2.06 | 1.91 → 2.06 |
| zmm division | | | 1.79 → 1.64 | | | 1.91 → 2.13 |

Legend: ns per inverse in batch mode, library → candidate; lower is better.

Only clang at v4 gains (10%). Pairing the crosses costs more in inserts and extracts than it
saves, and its fresh time on clang is 10.5 ns, because clang loads rows 1 and 2 with one 32-byte
load.

### quatf a * b

| Variant | clang avx | clang v3 | clang v4 | MSVC avx | MSVC v3 | MSVC v4 |
|---|---|---|---|---|---|---|
| two ymm, batch | 0.76 → 0.61 | 0.52 → 0.50 | 0.50 → 0.61 | 0.70 → 0.60 | 0.52 → 0.57 | 0.47 → 0.56 |
| two ymm, chained | 2.54 → 3.05 | 2.47 → 2.80 | 2.44 → 2.80 | 3.04 → 3.91 | 2.93 → 3.93 | 2.92 → 3.87 |
| broadcast, batch | 0.76 → 0.75 | 0.52 → 0.51 | 0.50 → 0.48 | 0.70 → 0.71 | 0.52 → 0.57 | 0.47 → 0.48 |

Legend: ns per product, library → candidate; lower is better.

Two ymm helps throughput only at the avx level, where there is no FMA (about 15-20%), and costs
20-30% latency on every level: the cross-half extract and add sit on the critical path. Broadcasts
from memory change nothing: the compilers already emit them where they help.

### vec3f at v4: write mask and ternary logic

Throughput is the same (0.19 ns for `v * s`, 0.11-0.18 for `sgn`). MSVC's chained latency
improves (`v * s` 0.65 → 0.27, `sgn` 0.80 → 0.19), because MSVC reloads the mask constant in the
library's loop; clang's does not change.

A third form, the plain product followed by a zero-masked move (`_mm_maskz_mov_ps`), is what one
generic "clear the padding" helper would give. It gains nothing on MSVC (chained 0.64 ns, as the
library): MSVC doesn't fold the move into the product. Only the op under the write mask itself
helps.

## Conclusions

None of the candidates is a clear win to move into the library as it stands.

The one with real potential is mat3f `a * b` with rows 0 and 1 in one ymm, 1.3-1.6× the
throughput. It only pays off if every operation that writes a mat3f stores rows 0 and 1 with one
32-byte store, as the mat2f and mat4f avx code already does for their whole matrices; otherwise a
product that follows another mat3f operation can stall at 3× the cost. That is a change to every
mat3f writer (constructors included) and needs a check in the `mixed` benchmark, plus a look at
MSVC's 1.5× worse latency. The same layout would also make the ymm `a + b` safe, but that gains
nothing on MSVC.

The v4 write mask and ternary logic are small, safe and help only MSVC's latency; they are worth
doing only together with a wider pass over the and-mask operations of vec2f and vec3f.

The inverse variants (10% on clang v4 only), the two-ymm quaternion product (avx level only, with
worse latency) and the broadcasts from memory are not worth it.

## In the library (2026-12-07)

mat3f's avx code now follows the rule above: every writer stores rows 0 and 1 with one 32-byte
store, `a * b` computes them in one ymm, and the element-wise operations use a ymm and an xmm.
mat3f got its own copy constructor at every level: MSVC copied a mat3f with the implicit one as
three 16-byte moves, and in `benchmarks/mixed` the product of a copied input then took 3.83 ns
instead of 1.06.

`inverse` divides rows 0 and 1 in one ymm, as they are stored. With three xmm divisions joined
for the store, MSVC put the insert between them and took about 5% longer than the old three-row
code. While mat3f was only 16-byte aligned, clang under a tuning that marks unaligned 32-byte
accesses as slow split the store, and with an explicit ymm division it then divided row 1 a
second time in an xmm, 7% slower; the 32-byte alignment below ended that. A small probe with
the same loop for each store pattern, mat3f still 16-byte aligned, ns per inverse, lower is
better:

| Build | three row stores (old) | xmm divisions, one 32-byte store | ymm division |
|---|---|---|---|
| MSVC avx | 2.07 | 2.17 | 2.09 |
| MSVC v3 | 1.89 | 1.99 | 1.90 |
| MSVC v4 | 1.89 | 1.99 | 1.88 |
| clang avx | 2.05 | 2.03 | 2.18 |
| clang v3 | 1.84 | 1.82 | 1.83 |
| clang v4 | 1.78 | 1.63 | 1.63 |

Legend: ns per inverse in a batch loop over 128 matrices, fastest of 15 samples. Clang v3 and v4
already divide in a ymm in the middle column, so it matches the last one. A padded 64-byte
output gave the same times, so lines split by the 32-byte stores are not the cause.

The clang avx row above is built for Sandy Bridge, the avx level's oldest CPU. Other avx-level
targets, same probe, clang with the library's xmm divisions → an explicit ymm division:

| Target (`-mcpu`) | divisions it emits | ns |
|---|---|---|
| sandybridge | 3 xmm, stores split | 2.02 → 2.20 |
| ivybridge | 3 xmm, stores split | 2.02 → 2.20 |
| x86_64_v2+avx | 3 xmm, stores split | 2.04 → 2.20 |
| btver2 | 1 ymm + 1 xmm | 2.03 → 2.03 |
| x86_64+avx | 1 ymm + 1 xmm | 2.02 → 2.03 |
| bdver1, bdver2 | 1 ymm + 1 xmm | (FMA4 code, does not run on Zen 5) |

Legend: ns per inverse in a batch loop, AMD Zen 5, lower is better. The split follows clang's
slow_unaligned_mem_32 tuning feature, not the CPU: sandybridge without it joins the divisions,
x86_64+avx with it splits them. At x86_64_v3, x86_64_v4 and znver5 clang joins them too.

### 32-byte alignment

mat3f was made `alignas( 32 )`, at every level, with 16 explicit padding bytes: 64 bytes instead of
48. The avx helpers load and store rows 0 and 1 with 32-byte accesses that clang knows are
aligned (see "Telling clang the alignment" below), and clang keeps them whole under every tuning
above, sandybridge included, so the explicit ymm division in `inverse` works for every compiler
and needs no compiler check.

| Operation | clang avx | clang v3 | clang v4 | MSVC avx | MSVC v3 | MSVC v4 |
|---|---|---|---|---|---|---|
| a + b | 0.67 → 0.44 | 0.44 → 0.43 | 0.45 → 0.44 | 0.45 → 0.45 | 0.45 → 0.45 | 0.45 → 0.46 |
| a * s | 0.48 → 0.39 | 0.39 → 0.39 | 0.39 → 0.40 | 0.36 → 0.38 | 0.45 → 0.44 | 0.45 → 0.44 |
| a * b | 0.97 → 0.79 | 0.74 → 0.74 | 0.76 → 0.77 | 0.91 → 0.93 | 0.78 → 0.76 | 0.78 → 0.77 |
| inverse | 2.05 → 2.06 | 1.86 → 1.85 | 1.65 → 1.64 | 2.12 → 2.12 | 1.97 → 1.96 | 1.97 → 1.94 |

Legend: `benchmarks/simd_paths`, batch mode, ns per operation, 16-byte → 32-byte aligned; lower
is better. Clang at the avx level (Sandy Bridge tuning) now gets the ymm gains the other builds
already had. Clang's `m * v` moved 0.60 → 0.77 at avx and 0.77 → 0.59 at v3 with unchanged code:
the same code-placement swing as before. The other mat3f operations moved by 3% or less.

In `benchmarks/mixed` the whole float programs take the same time (clang 3.42 → 3.41, 2.98 →
2.99, 2.69 → 2.69 ns; MSVC 3.55 → 3.58, 3.34 → 3.37, 2.98 → 2.99 ns for avx, v3, v4; mean over
1920 programs, lower is better), so the larger matrix costs nothing measurable there. The
per-operation fits moved within ±10%, about their standard error, except clang avx `a + b` and
`a * s`, 1.1-1.2× faster.

### 64-byte alignment

An array of 32-byte aligned mat3f can start 32 bytes into a cache line, and then every matrix
crosses one. Measured with arrays at both offsets (128 matrices in L1, ns per operation, offset 0
→ offset 32, lower is better): clang avx `a + b` 0.40 → 0.41, `a * b` 0.77 → 0.78, the rest of
`a + b`, `a * b`, `inverse`, negation and `m * v` within 0.01 on clang and MSVC, avx to v4. So on
Zen 5 the crossing costs 0-3% from L1.

mat3f is now `alignas( 64 )`, like mat4f. Its size stays 64 bytes, and every matrix sits in one
cache line wherever the array starts. simd_paths and mixed did not move (within 2% per operation,
whole programs within 1%), as expected: their buffers already started on 64-byte boundaries.

The isolated operations in `benchmarks/simd_paths`, batch mode, before → after:

| Operation | clang avx | clang v3 | clang v4 | MSVC avx | MSVC v3 | MSVC v4 |
|---|---|---|---|---|---|---|
| a * b | 1.21 → 0.98 | 1.19 → 0.74 | 1.19 → 0.77 | 1.31 → 0.92 | 1.05 → 0.77 | 1.04 → 0.78 |
| a + b | 0.64 → 0.66 | 0.64 → 0.44 | 0.63 → 0.44 | 0.44 → 0.45 | 0.44 → 0.46 | 0.43 → 0.46 |
| a * s | 0.49 → 0.48 | 0.49 → 0.39 | 0.49 → 0.38 | 0.45 → 0.36 | 0.45 → 0.45 | 0.45 → 0.45 |
| inverse | 2.03 → 2.05 | 1.87 → 1.86 | 1.81 → 1.65 | 2.07 → 2.12 | 1.91 → 1.97 | 1.91 → 1.97 |

Legend: ns per operation, AMD Zen 5, lower is better. MSVC's inverse in single mode is back to
the old times (2.08, 1.89, 1.89); the batch loop keeps 0.05 ns of the gap, with the same code as
the probe but not unrolled. The other mat3f operations moved by 3% or
less, except clang's `m * v` at v3 (0.57 → 0.77), whose code did not change and whose v4 build
of the same code did not move: most likely code placement.

In `benchmarks/mixed`, where operations feed each other as in a program, the gains shrink and the
operations that read single rows lose a little. The whole float programs take the same time:

| Level | clang | MSVC |
|---|---|---|
| avx | 3.38 → 3.43 | 3.53 → 3.55 |
| v3 | 2.99 → 2.99 | 3.33 → 3.35 |
| v4 | 2.72 → 2.70 | 2.96 → 2.99 |

Legend: ns per program run, the mean over 1920 float programs, lower is better.

Per operation (least-squares fit, standard error 0.03-0.09 ns), `a * b` went 1.01-1.10× faster on
clang and 1.16-1.28× on MSVC, `a + b` 1.2-1.3× faster except on clang at avx, and `m * v`,
`v * m` and `determinant` 5-10% slower. The ymm division in `inverse` made MSVC's inverse in
`mixed` 1.06-1.07× faster than with three xmm divisions (avx 2.65 → 2.51, v3 2.43 → 2.28, v4 2.42
→ 2.26 ns) and left clang's unchanged.

### mat2f and mat4f, and telling clang the alignment

A scan of every type's size, alignment and widest access found two more matrices whose 32-byte
accesses clang split under the Sandy Bridge tuning. mat2f (32 bytes) was only 16-byte aligned and
is now `alignas( 32 )`, which adds no padding. mat4f was already 64-byte aligned, but its helpers
used the unaligned intrinsics, and clang does not take the alignment from the type. The vectors
and the double types access no more than their own size at their own alignment, so nothing of
theirs can split.

The aligned intrinsics (`_mm256_load_ps` and friends) fix clang, but MSVC then stopped unrolling
the timed loops: with the same three instructions per matrix, mat4f `a + b` at v4 went from 0.20
to 0.34 ns and mat2f `a * b` at avx from 0.41 to 0.76. So the helpers keep the unaligned
intrinsics and pass the pointer through `helpers::assume_aligned<N>` (in `vecmath.h`): clang and
gcc get `__builtin_assume_aligned`, MSVC the plain pointer and its old code. mat3f uses the same.

| Operation | before | after |
|---|---|---|
| mat2f a + b | 0.46 | 0.18 |
| mat2f a * s | 0.37 | 0.21 |
| mat2f a * b | 0.49 | 0.40 |
| mat2f inverse | 0.75 | 0.65 |
| mat4f a + b | 0.91 | 0.43 |
| mat4f a * s | 0.65 | 0.35 |
| mat4f a * b | 1.40 | 1.05 |
| mat4f v * m | 0.76 | 0.59 |
| mat4f transpose | 0.94 | 0.69 |

Legend: `benchmarks/simd_paths` batch mode, clang at the avx level (Sandy Bridge), ns per
operation, lower is better. Clang at v3 and v4 and MSVC at every level kept their times: their
code is the same apart from `vmovaps` for `vmovups`, and the moves of up to 0.08 ns in either
direction there show up in operations whose code did not change too (code placement). In
`benchmarks/mixed` the whole float programs took the same time on both compilers (within 1%).

### mat2 (double): a decision that rested on the old alignment

A search of the code and the plans for choices made around the old alignment found nothing in
the float code: its 16-byte row loads are there for store forwarding and for the cost of taking
rows out of a wide register, which the alignment does not change. It found one in the double
code. mat2 is 64 bytes and was only 32-byte aligned, and MSVC at v4 merges its `a + b` into one
zmm, which crosses a cache line whenever an array of mat2 starts 32 bytes into one:

| Build | offset 0 | offset 32 |
|---|---|---|
| MSVC v4, a + b | 0.23 | 0.39 |
| clang v4, a + b | 0.41 | 0.42 |
| MSVC avx, a + b | 0.43 | 0.44 |

Legend: ns per operation over 128 matrices in L1, the arrays' offset from a 64-byte boundary;
lower is better. `a * b`, `a * s`, `m * v` and `inverse` did not depend on the offset.

mat2 is now `alignas( 64 )` at every level; its size stays 64 bytes. simd_paths and mixed did not
move (their buffers already started on 64-byte boundaries). The AVX-512 plan's step 4.4
(2026-12-05) had also measured mat2 in one zmm and mat3 (double) as zmm + ymm, and rejected both
because their accesses crossed lines at 32-byte alignment; MSVC's merged `a + b` (0.23 against
clang's two ymm at 0.41) suggests mat2 in one zmm at v4 is worth measuring again now.

### vec2f and vec3f at v4: write masks (2026-12-11)

The vec2f and vec3f avx code now uses the write mask and the ternary logic at v4, for every
operation that cleared the padding with an and: sums and differences with a scalar, products and
quotients with a scalar or a vector, `norm`'s division and `sgn` (`src/vecmath/avx/helpers/
keep_ps.inl`). Below v4 the code is the same as before. The constructors keep their and: a masked
move measured no better.

In `benchmarks/chains`, MSVC's v4 float kernels got 5% faster (geomean of 53 kernels, 3.51 ->
3.33 ns), the vec2 ones most (2D scene graph 1.24 -> 0.90, sprite corners 1.38 -> 1.03), and none
more than 3% slower. Clang's did not move (0.990, against 0.986 for its unchanged v3 code).
Pinned to one core, one run each.
