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

memcpy still wins two cases. With an unaligned source at 1-16 KiB it is 20-30% faster than styx at v3 and v4 (clang v4 4 KiB: 19.1 against 22.3 ns), and at v2 it is about 2x faster from 512 bytes, because the C runtime picks its AVX code at run time while styx's v2 code may only use SSE.

## Numbers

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
