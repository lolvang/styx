# mem_copy: copies of a size known at run time

`speed.cpp` times ways to copy n bytes from 16 bytes to 64 MiB, to decide how `styx::mem::copy( dst, src, n )` copies large blocks. Each variant is an out-of-line function, and a sample copies the same source to the same destination over and over, so sizes up to the caches run from them. The CPU is an AMD Ryzen 9 9950X3D (Zen 5, 96 MiB L3 on the V-cache CCD), 2026-12-08.

```sh
python build.py explore mem-copy-speed
python build.py explore mem-copy-speed -Dcompiler=msvc
```

The variants are styx's exact pieces (the layout of the compile-time copy, which the run-time copy used below 256 bytes until 2026-12-11), its large path (an unaligned head, then aligned pieces four per loop, then an overlapping last piece), one `rep movsb`, the C runtime's memcpy, non-temporal stores (`mem::copy_stream`), and `mem::copy` as it is. Each runs with source and destination 64-byte aligned, and with the destination 13 and the source 7 bytes past a boundary.

## What came out

`rep movsb` was the plan for large copies and was dropped. It costs 2 ns for even the smallest copy, 6-7 ns from 128 bytes and 10-15 ns when unaligned, and catches up only around 32 KiB, where every variant runs at the L2's speed. From a few MiB, Zen 5's `rep movsb` switches to non-temporal stores: aligned 4-16 MiB copies then take twice as long as plain stores, because the data would still have fit this CPU's L3. MSVC's memcpy does the same even unaligned.

Non-temporal stores pay only beyond the last-level cache: at 64 MiB they are about 15% faster than plain stores, at 16 MiB and below up to 4x slower (and 100-250 ns for copies that fit L1, where the plain ones take 1-5). Which sizes those are depends on the machine, so `mem::copy` never uses them, and `mem::copy_stream` is there for callers that know.

The large path is for MSVC: it doesn't unroll the plain piece loop, so its pieces ran at half memcpy's speed from about 1 KiB (v3 aligned 4 KiB: pieces 23.7 ns, large 14.2). clang unrolls the piece loop itself, and the large path changes little there. Below 256 bytes pieces, large path and memcpy are within noise of each other on both compilers, so `copy_large_min` is 256: every vecmath type is smaller and keeps the exact layout of the compile-time copy.

The unaligned case first looked like memcpy's: 20-30% faster than styx at 1-16 KiB. That came from the placement, not the alignment. Both buffers started at the same offset in their pages, so dst +13 was 6 bytes ahead of src +7 modulo 4 KiB, and every load matched, in its low 12 bits, a store made just before. The CPU then makes the load wait (4K aliasing). With src moved 2 KiB further into its page, styx is as fast as memcpy or faster at every size. The benchmark now runs both placements.

## 4K aliasing (2026-12-10)

A sweep over the distance from src to dst modulo 4 KiB (scratch program, 1 KiB to 64 KiB, src at 0, 7 or 32 bytes into its line) showed the slow case is dst 1 to 63 bytes ahead of src. Below that window (dst behind src, or level with it) and above it, the loads never wait. Inside it, copying forwards from dst's boundary costs 30-50% more at 8 KiB.

Two remedies were measured. Starting the pieces at src's boundary (aligned loads, split stores) helps when src is line-aligned: up to 25% at 1 KiB, little when it isn't. Copying backwards helps more: each load then matches a store not made yet. From 4 to 24 KiB it is 20-40% faster on both compilers at v3 and v4 (clang v4 8 KiB: 44.7 to 30.7 ns, v3: 54.5 to 36.2). Below 4 KiB it is mixed, and from 32 KiB it is 40-50% slower for every placement, once source and destination no longer fit the 48 KiB L1 and the prefetchers, which favour ascending addresses, decide the speed.

So the large path copies backwards in the window from 4 to 16 KiB (16 so that it still fits a 32 KiB L1), and aligns to src in the window outside that range. The check is one subtraction and a compare per large copy. copy_stream keeps dst aligned, as non-temporal stores need it.

After the change, ns per copy, lower is better, memcpy / mem::copy:

```
                  aligned           unaligned         4K-aliased
clang v4  4 KiB   12.3 / 12.2       22.8 / 18.4       27.0 / 19.2
clang v4 16 KiB   47.1 / 46.3       73.2 / 53.9       74.6 / 54.6
MSVC  v4  4 KiB   16.8 / 15.1       18.4 / 22.3       22.9 / 23.4
MSVC  v4 16 KiB   54.9 / 47.1       57.7 / 58.1      104.6 / 53.9
MSVC  v4  4 MiB  142,323 / 53,548  143,589 / 55,863  142,603 / 54,025
MSVC  v4 64 MiB  2.70 / 3.31 ms    2.81 / 3.50 ms    2.88 / 3.57 ms
```

memcpy now wins two cases. Beyond the L3 on MSVC, its non-temporal stores are 20% faster (callers who know their copy is that large use copy_stream). At v2 the C runtime picks its AVX code at run time while styx's v2 code may only use SSE, about 2-3x faster up to 64 KiB. On clang at v3 a few cells (aligned 8 KiB: 23.9 against 30.8 ns) move by up to 25% between builds with identical loops; MSVC's v3 loop showed the same (28 against 36 ns for two copies of one function), so that is code placement, not the copy.

## Short random lengths (2026-12-11)

Below `copy_large_min` the run-time copy used to copy whole pieces of the level's width from the start and then the tail by the bits of n: a piece of 32, 16, 8, 4, 2 and 1 bytes, each behind a branch on its bit. With random lengths those branches are taken or not at random, and a string builder's appends of 6 to 20 bytes ran 1.3-3x slower with it than with memcpy (explorations/arena_string).

It now copies as zig's memcpy does. One branch per factor of 4 in n picks a width V of 4, 16 or 64 bytes (below 16, 64 and 256), and four blocks of V cover any n from V to 4 V without a further branch: one at the start, one at V or 0, one ending there before the end and one at the end, overlapping where they meet. A block wider than the level's register is a fixed run of pieces, so no class has a loop. Below 4 bytes it moves the last, middle and first byte. A first version with two pieces per power of 2, a branch per width from 1 byte up, was 2-2.7x slower than memcpy for 16 to 64 bytes; one with a loop of whole pieces above 4 W lost 2-3x at 0 to 255 bytes below v4, where the loop's exit mispredicted.

Both the short copy and the large path are out-of-line calls, as memcpy is. Inlined into the caller, clang saved the large path's registers on every short copy (0.3-0.5 ns) and stopped inlining the string builder's append around the copy, which made the builder slower than with the old copy.

The table below runs on its own with the argument `short`: `python build.py explore mem-copy-speed short` (MSVC: `-Dcompiler=msvc`). Each copy takes the next of 65536 lengths drawn evenly from a range; with 4096 lengths repeated, the branch predictor learned part of the sequence and times moved by up to 2x between runs and builds. dst is 13 and src 7 bytes past a boundary, 2 KiB apart in their pages.

ns per copy, lower is better, pinned to CPU 16; pieces = the old copy (kept in speed.cpp), copy = `mem::copy` now, memcpy = the C runtime's (zig's compiler_rt memcpy on clang, the UCRT's on MSVC). clang / MSVC:

| bytes | level | pieces | memcpy | copy |
|---|---|---:|---:|---:|
| 0-8 | v2 | 7.20 / 7.03 | 3.91 / 6.74 | 3.88 / 3.64 |
| 0-8 | v3 | 7.23 / 7.80 | 3.97 / 6.67 | 3.81 / 3.70 |
| 0-8 | v4 | 7.22 / 7.58 | 4.02 / 6.83 | 3.86 / 3.56 |
| 6-20 | v2 | 8.76 / 8.24 | 2.84 / 6.17 | 2.87 / 2.87 |
| 6-20 | v3 | 8.29 / 8.70 | 2.96 / 6.51 | 2.82 / 2.75 |
| 6-20 | v4 | 8.45 / 8.49 | 2.81 / 5.91 | 2.96 / 2.91 |
| 16-64 | v2 | 13.02 / 12.30 | 1.20 / 3.42 | 1.43 / 1.57 |
| 16-64 | v3 | 12.82 / 12.62 | 1.22 / 3.41 | 1.75 / 1.56 |
| 16-64 | v4 | 12.07 / 12.15 | 1.21 / 3.37 | 1.41 / 1.56 |
| 0-255 | v2 | 16.16 / 14.54 | 2.76 / 7.72 | 3.43 / 3.13 |
| 0-255 | v3 | 16.48 / 16.06 | 2.75 / 7.81 | 2.80 / 2.84 |
| 0-255 | v4 | 17.47 / 16.62 | 2.73 / 7.53 | 2.72 / 2.62 |

The new copy is 1.9-9x faster than the old one, within 0.7 ns of zig's memcpy on clang and 1.9-2.9x as fast as MSVC's memcpy. At fixed lengths, where every branch predicts, the old copy wrote fewer stores and stays up to about 1 ns faster on clang from 64 to 224 bytes (v2 aligned 64 bytes: 1.53 against 2.18 ns), since each class always writes four whole blocks; on MSVC the new one is up to 0.5 ns slower at v2 and mostly faster at v3 and v4.

The overlapping pieces drop a promise the copy used to make: below `copy_large_min` the run-time copy wrote the same stores as the compile-time one, so a load of one of those pieces read back at once forwarded from one store. Now a load may span two stores and wait. Data read back at once should be copied with its size known at compile time.

## Masked copies below 64 bytes at v4 (2026-12-11)

AVX-512 can load and store a register under a mask of bytes, and a masked-off byte is neither read nor written, even when it lies on a page that isn't mapped. So at v4 any n below 64 is one masked load and one masked store under the mask of the low n bits, with no branch on the length at all. The masked variant in `speed.cpp` (short table, v4 only) does that below 64 bytes and calls `mem::copy` above; `mem::copy` now does the same in its short path.

ns per copy at v4, random lengths, lower is better, pinned to CPU 16; `mem::copy` before → after, clang / MSVC:

| bytes | clang | MSVC |
|---|---:|---:|
| 0-8 | 4.01 → 0.93 | 3.85 → 1.11 |
| 0-16 | 3.19 → 0.93 | 2.91 → 1.09 |
| 6-20 | 2.96 → 1.30 | 2.95 → 1.11 |
| 16-32 | 1.51 → 1.32 | 1.48 → 1.13 |
| 16-64 | 1.79 → 1.07 | 1.60 → 1.39 |
| 0-63 | 1.94 → 1.32 | 2.07 → 1.11 |
| 0-128 | 3.99 → 3.90 | 3.95 → 3.68 |
| 0-255 | 2.81 → 2.96 | 2.71 → 2.66 |

Below 64 bytes the copy is 1.1-4.3 times faster and now ahead of zig's memcpy at every short range but 16-32 bytes on clang (0.97 against 1.32 ns). From 0 to 255 bytes the lengths at 64 and above still take the classes, and the branch on n < 64 is new, so those ranges move by less than the noise. At fixed sizes, where every branch predicts, 16 to 48 bytes stay at 0.95 ns on clang and 0.94-1.13 on MSVC.

## Fixed 64 to 255 bytes (2026-12-11)

At a fixed length every branch predicts, and the classes' four blocks of 64 then cost stores: at v2 a block is four 16-byte pieces, so 64 bytes take 16 stores where 4 would do. Splitting 64-127 off into two blocks of 64 halves them and fixes the fixed rows (clang v2 aligned, 64 bytes: 2.28 → 1.33 ns, 96: 2.34 → 1.32), but the extra branch on n < 128 mispredicts on random lengths: 0 to 255 random bytes went from 3.42 to 4.51 ns on clang at v2, 3.17 to 4.47 on MSVC, and 2.91 to 3.94 on clang at v4. It was not kept: for a length known only at run time the classes stay, and a length that is the same at every call loses up to about 1 ns there.

A length the compiler knows is a different case, since its branches cost nothing. On clang and gcc `mem::copy( d, s, n )` with a constant n takes the classes inline (since styx a15f103), and the compilers kept every overlapping store, so 64-255 bytes were 1.3-2x as slow as `memcpy` of the same constant. That path now copies whole pieces of the register width from the start and one overlapping piece ending at n, a loop of constant count that unrolls to the fewest stores.

The program's "constant" argument times it: each length is its own function with the constant inside. ns per copy on clang, aligned placement, lower is better; `copy(n)` before → after, against `memcpy( d, s, N )` and `mem::copy<N>` in the after run:

| bytes | level | copy(n) before → after | memcpy | copy<N> |
|---:|---|---:|---:|---:|
| 64 | v2 | 2.06 → 1.12 | 0.97 | 1.13 |
| 96 | v2 | 2.06 → 1.07 | 1.03 | 1.13 |
| 128 | v2 | 2.06 → 1.20 | 1.12 | 1.28 |
| 192 | v2 | 2.07 → 1.69 | 1.12 | 1.66 |
| 80 | v3 | 1.53 → 0.82 | 1.09 | 1.12 |
| 255 | v3 | 1.57 → 1.25 | 1.30 | 1.75 |
| 96 | v4 | 1.39 → 1.12 | 1.12 | 1.11 |
| 160 | v4 | 1.44 → 1.13 | 1.14 | 1.12 |

Below 64 bytes all three were already at about 1.1 ns. At v2 from 160 bytes `copy(n)` matches `mem::copy<N>` but stays behind `memcpy` (1.43-2.10 against 1.12-1.28 ns). MSVC has no `__builtin_constant_p`, so there a constant length still takes the run-time copy.

## Numbers

These tables are from 2026-12-08, before the 4K-aliasing change; their unaligned placement is the 4K-aliased one.

ns per copy, fastest of five samples, lower is better. pieces: the exact pieces; large: the large path at every size; copy: `mem::copy` as committed (large path from 256 bytes); stream: `mem::copy_stream`.

clang, v4, aligned:

| bytes | pieces | large | movsb | memcpy | stream | copy |
|---|---:|---:|---:|---:|---:|---:|
| 64 B | 1.11 | 1.18 | 2.09 | 1.49 | 1.49 | 1.12 |
| 256 B | 1.67 | 1.49 | 6.73 | 1.89 | 94.60 | 1.25 |
| 1 KiB | 3.89 | 4.18 | 10.06 | 5.29 | 118 | 3.80 |
| 4 KiB | 11.82 | 12.10 | 18.41 | 14.76 | 216 | 11.77 |
| 16 KiB | 46.56 | 46.98 | 54.34 | 47.14 | 528 | 45.49 |
| 1 MiB | 14,197 | 14,156 | 14,073 | 14,008 | 35,385 | 13,447 |
| 4 MiB | 52,958 | 52,309 | 126,848 | 56,952 | 139,014 | 52,300 |
| 16 MiB | 339,042 | 309,331 | 553,741 | 272,333 | 571,659 | 326,636 |
| 64 MiB | 2,989,239 | 3,063,569 | 2,539,830 | 2,973,652 | 2,591,114 | 3,048,784 |

clang, v4, unaligned:

| bytes | pieces | large | movsb | memcpy | stream | copy |
|---|---:|---:|---:|---:|---:|---:|
| 64 B | 1.13 | 1.19 | 10.38 | 2.50 | 1.30 | 1.12 |
| 256 B | 2.09 | 2.28 | 15.59 | 2.17 | 252 | 2.22 |
| 1 KiB | 5.20 | 5.40 | 18.85 | 4.74 | 245 | 5.25 |
| 4 KiB | 28.07 | 23.92 | 38.06 | 19.13 | 271 | 22.26 |
| 16 KiB | 87.08 | 79.13 | 104 | 65.69 | 575 | 77.29 |
| 1 MiB | 13,495 | 13,545 | 12,575 | 13,483 | 34,764 | 14,309 |
| 4 MiB | 62,575 | 60,855 | 56,073 | 60,108 | 142,719 | 62,911 |
| 16 MiB | 318,359 | 338,606 | 302,827 | 338,612 | 562,180 | 306,505 |
| 64 MiB | 3,010,580 | 3,053,431 | 2,862,217 | 2,937,486 | 2,586,495 | 3,053,350 |

MSVC, v3, aligned (the effect of the large path's unrolling):

| bytes | pieces | large | movsb | memcpy | stream | copy |
|---|---:|---:|---:|---:|---:|---:|
| 64 B | 1.83 | 1.48 | 2.07 | 1.86 | 2.39 | 1.46 |
| 256 B | 2.29 | 2.68 | 6.82 | 3.24 | 264 | 1.73 |
| 1 KiB | 5.89 | 5.92 | 9.77 | 5.88 | 147 | 3.96 |
| 4 KiB | 23.66 | 14.24 | 17.69 | 16.57 | 252 | 14.08 |
| 16 KiB | 101 | 53.26 | 53.65 | 54.16 | 247 | 57.57 |
| 1 MiB | 13,286 | 13,027 | 12,957 | 12,853 | 34,767 | 13,220 |
| 4 MiB | 54,419 | 56,583 | 135,614 | 139,414 | 139,875 | 62,200 |
| 16 MiB | 343,503 | 326,122 | 552,902 | 559,228 | 571,706 | 404,478 |
| 64 MiB | 2,995,225 | 2,926,114 | 2,461,242 | 2,438,523 | 2,510,338 | 2,838,102 |

MSVC, v2, aligned (16-byte pieces against the C runtime's AVX):

| bytes | pieces | large | movsb | memcpy | stream | copy |
|---|---:|---:|---:|---:|---:|---:|
| 64 B | 1.66 | 1.67 | 2.07 | 1.62 | 232 | 1.94 |
| 256 B | 4.22 | 2.41 | 6.76 | 1.93 | 190 | 2.41 |
| 1 KiB | 12.08 | 10.77 | 8.74 | 4.27 | 142 | 7.37 |
| 4 KiB | 53.24 | 27.60 | 17.49 | 16.82 | 254 | 28.04 |
| 16 KiB | 202 | 148 | 63.11 | 63.16 | 642 | 149 |
| 1 MiB | 14,308 | 13,948 | 13,138 | 12,866 | 34,896 | 14,438 |
| 4 MiB | 62,839 | 63,086 | 103,281 | 139,594 | 140,408 | 62,119 |
| 16 MiB | 376,116 | 372,452 | 564,331 | 564,427 | 567,045 | 364,730 |
| 64 MiB | 3,047,186 | 3,148,695 | 2,551,342 | 2,547,559 | 2,680,083 | 3,108,630 |
