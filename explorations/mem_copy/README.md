# mem_copy: copies of a size known at run time

`speed.cpp` times ways to copy n bytes from 16 bytes to 64 MiB, to decide how `styx::mem::copy( dst, src, n )` copies large blocks. Each variant is an out-of-line function, and a sample copies the same source to the same destination over and over, so sizes up to the caches run from them. The CPU is an AMD Ryzen 9 9950X3D (Zen 5, 96 MiB L3 on the V-cache CCD), 2026-12-08.

```sh
zig build mem-copy-speed
python build.py mem-copy-speed
```

The variants are styx's exact pieces (the layout of the compile-time copy), its large path (an unaligned head, then aligned pieces four per loop, then an overlapping last piece), one `rep movsb`, the C runtime's memcpy, non-temporal stores (`mem::copy_stream`), and `mem::copy` as it is. Each runs with source and destination 64-byte aligned, and with the destination 13 and the source 7 bytes past a boundary.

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
