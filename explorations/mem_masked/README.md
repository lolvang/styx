# mem_masked: the v4 short paths with zmm or ymm masks

At v4, `mem::copy`, `mem::equal` and `mem::compare` handle every length below 64 bytes with one AVX-512 masked operation on a zmm register (since 2026-12-11; explorations/mem_copy and mem_equal). On Intel's Skylake-SP and Cascade Lake, even light 512-bit instructions can lower the core's clock for a while, and a short copy now and then inside scalar code could slow everything around it. AVX512VL has the same byte masks on 256-bit ymm registers, which don't trigger that drop. `masked.cpp` asks whether the ymm form is as fast, and carries a probe for the clock drop to run on Intel. The CPU here is an AMD Ryzen 9 9950X3D (Zen 5), 2026-12-11.

```sh
python build.py explore mem-masked-speed
python build.py explore mem-masked-speed -Dcompiler=msvc
python build.py explore mem-masked-speed clock    # one part: copy, equal, compare, large or clock
```

The program builds at v4 only.

## The variants

Four variants of each operation. From 64 bytes up, each falls back to the library: zmm at MaxWidth 64, the other three at MaxWidth 32, so the ymm variants hold no 512-bit instruction at all.

```
classes   the library at MaxWidth 32: the factor-of-4 classes on ymm, no masks (a v3 build's code)
zmm       one masked zmm operation below 64 bytes, as the library at v4
ymm2      two masked ymm operations below 64 bytes, bytes 0-31 and 32-63, with no branch on n:
          the masks are the low and high halves of the 64-bit mask of n bytes
ymm1      a branch on n <= 32: one masked ymm operation, or two plain ymm registers overlapping
```

zmm, ymm2 and ymm1 are written out in the timed function itself. classes calls the library, which jumps once more to its out-of-line short path; a first run that let zmm do the same made it look 0.4 ns slower than ymm2.

Each variant is checked against memcpy and memcmp at every length up to 300 bytes, every offset of 0 to 3 and every position of one difference, both ways round. The copies must leave every byte outside the n untouched.

## What came out

ns per call at v4, random lengths (65536 lengths drawn evenly from the range), lower is better, pinned to CPU 16; clang / MSVC, the first of two runs, which agreed to about 0.2 ns, except MSVC's compare with equal bytes, where the second run was up to 2.6 ns slower in some rows for every variant:

| bytes | operation | classes | zmm | ymm2 | ymm1 |
|---|---|---:|---:|---:|---:|
| 0-16 | copy | 3.54 / 3.54 | 1.11 / 1.03 | 1.14 / 1.14 | 1.14 / 1.32 |
| 16-63 | copy | 1.73 / 1.88 | 1.15 / 1.31 | 1.14 / 1.13 | 3.20 / 2.98 |
| 0-63 | copy | 2.44 / 2.76 | 1.13 / 1.31 | 1.14 / 1.32 | 1.41 / 1.44 |
| 0-16 | equal, equal bytes | 3.71 / 3.64 | 1.12 / 1.12 | 1.23 / 1.50 | 0.99 / 1.31 |
| 0-63 | equal, equal bytes | 2.53 / 2.79 | 1.15 / 1.30 | 1.32 / 1.50 | 1.43 / 1.63 |
| 1-63 | equal, one difference | 3.22 / 3.17 | 1.14 / 1.30 | 1.31 / 1.50 | 3.56 / 3.81 |
| 0-63 | compare, equal bytes | 2.84 / 3.02 | 1.40 / 1.50 | 1.49 / 1.64 | 1.48 / 1.50 |
| 1-63 | compare, one difference | 4.24 / 4.71 | 1.39 / 1.45 | 1.48 / 1.63 | 5.19 / 3.70 |
| 0-255 | copy | 3.27 / 3.69 | 3.46 / 3.42 | 3.48 / 3.65 | 3.57 / 3.58 |
| 0-255 | equal, equal bytes | 3.47 / 3.76 | 3.36 / 3.40 | 3.60 / 3.57 | 3.68 / 3.74 |
| 0-255 | compare, equal bytes | 4.03 / 5.01 | 3.81 / 4.34 | 3.90 / 5.44 | 4.17 / 5.49 |

Below 64 bytes ymm2 is as fast as zmm for copy and 0.1-0.4 ns slower for equal and compare, one more load per side and one more compare. ymm1 loses 2-4 ns wherever its branch on n <= 32 is random (16-63, and 1-63 with a difference), so the branch-free pair is the ymm form to use. Up to 255 bytes, where the lengths from 64 take the library's classes, the variants are within the noise of one another, except compare on MSVC, where the zmm classes are 1.1 ns faster.

At fixed sizes below 64 bytes all three masked variants take 0.75-1.5 ns, with the odd single cell at 2.0-2.3. From 64 bytes the copies show something else. zmm's fallback, the library's classes at MaxWidth 64, takes 2.6-2.8 ns at 64 and 128 bytes on both compilers, against 2.0-2.1 for the classes at MaxWidth 32. With the destination 13 bytes past a line boundary, every 64-byte store splits across two cache lines, and a 32-byte store only every other time. That may be the cause of the todo on clang's fixed 64-224 byte copies, which it doesn't settle. For equal, zmm's classes are faster from 64 bytes (1.9 against 2.3 ns on clang), since loads take a split line more cheaply than stores.

### The clock probe

The probe times a scalar chain in slices of about 0.9 us for about 3.6 ms. That runs right after one call of a trigger, following 5 ms of scalar code. The triggers are nothing, a masked ymm copy, a masked zmm copy, and eight FMAs on ymm or on zmm. Each window's time per slice is divided by the time with no trigger, the median of 15 trials. On a core that lowers its clock for 512-bit code, the zmm rows should rise above 1 from a few microseconds on, and stay there for up to about 2 ms.

On Zen 5 every row stays within 1.000 ± 0.03 in every window, on both compilers, as expected, since Zen has no such clock levels. The first window is 1-3% high after every trigger, ymm included, which is the trigger call itself. The longest slice of any trial (55-120 us) is the same with no trigger, so it is interrupts, not a stall.

## Without zmm at every size (2026-12-11)

Since zmm is the library's whole v4 path and ymm2 the same path with no zmm (masked ymm below 64 bytes, the library at MaxWidth 32 above), the large tables (`-Dpargs=large`) compare just those two at every size where the library has zmm code:

- the classes from 64 to 255 bytes and the loops from 256 bytes, with random lengths up to 4 KiB;
- fixed sizes from 256 bytes to 16 MiB, including `copy_stream`;
- compare and equal of 16 MiB stopping at one flipped bit, as compare.cpp's flip table;
- the compile-time copies `mem::copy<Size>` of 64 to 256 bytes against `mem::copy<Size, 32>`.

In every table, ratio = zmm ns / ymm ns, below 1 = zmm faster; pinned to CPU 16, clang / MSVC, the first of two runs. The second run agreed to about 0.05 except where noted.

| case | clang | MSVC |
|---|---:|---:|
| copy, random 64-255 | 0.82 | 0.78 |
| copy, random 256-1023 | 0.82 | 0.89 |
| copy, random 1024-4095 | 0.82 | 0.81 |
| equal, random 256-1023, equal bytes | 1.22 (1.49) | 1.48 |
| equal, random 1024-4095, one difference | 0.87 | 0.89 |
| compare, random 64-255 | 0.98 | 0.75 |
| compare, random 256-1023, one difference | 0.83 | 0.83 |
| compile-time copy of 256 bytes | 0.84 | 0.78 |
| copy, 16 KiB | 0.73 | 0.77 |
| copy, 256 KiB | 0.89 | 0.88 |
| copy, 1-16 MiB | 0.97-1.05 | 0.98-1.01 |
| copy_stream, 16 KiB-16 MiB | 0.99-1.01 | 0.99-1.04 |
| equal and compare, 1-256 KiB | 0.68-0.80 | 0.67-0.80 |
| equal and compare, 16 MiB | 1.24-1.27 (1.10-1.14) | 1.25-1.30 (1.13-1.26) |
| flip at 512-1023 bytes, equal and compare | 1.72, 1.52 (1.07) | 1.61, 1.55 |
| flip at 4 KiB-256 KiB, equal and compare | 0.71-0.81 | 0.71-0.82 |
| flip at 1-8 MiB | 0.85-1.00 | 0.90-1.00 |

Absolute numbers for a few of those rows (ns per call, lower is better; zmm → ymm, clang): copy, random 1024-4095 bytes 16.97 → 20.67; equal of 16 KiB 96.7 → 142.2 (169 → 115 GB/s); compare stopping 8-16 KiB in 85.1 → 120.6.

So zmm is worth 10-30% wherever the data sits in L1 or L2: copies of 64 bytes to 256 KiB are 0.73-0.9 of the ymm time, and equal and compare over 1-256 KiB 0.67-0.82. Beyond the L2 both are bound by the caches and memory and come out level. copy_stream is level everywhere, since its stores go to memory. Two places favour ymm on both compilers. The first is equal with equal bytes at 256-1023 bytes, and the flips at 512-1023 bytes, 1.2-1.7 times slower with zmm, which is the long loop's exit mispredicting at its second step (the flip README section of mem_equal saw the same bucket at v4). The second is equal and compare of 16 MiB, where ymm was 1.1-1.3 times faster in both runs, not explained here.

What the asm showed: in the MSVC build no ymm-path function holds a zmm instruction. In the clang build one does. clang merged the two 32-byte compares of each 64-byte block in `compare_detail::short_n<32>` (64 to 255 bytes) into one zmm compare. So with clang, code written for ymm can still run zmm at v4 unless the build turns 512-bit registers off (`-mno-evex512`, or zig's CPU feature `-evex512`). zig's own memcpy and memset hold zmm too, and so do the harness's setup loops in both builds, which don't run inside the timed loops.

### Reading it

On Zen 5, dropping zmm from copy, equal and compare would cost at most 0.4 ns below 64 bytes and 10-30% from 64 bytes to 256 KiB, and nothing beyond the L2. That is a large share of the gain the v4 path has over v3 for these operations (mem_equal's flip table: v3 103-113 GB/s, v4 120-152 in L2).

Whether it pays to drop it depends on the cores that lower their clock for 512-bit code. A drop of 10-20% for up to about 2 ms after a short copy would cost every scalar instruction around it more than zmm saves in a short call. A long copy or compare in L2 would come out about level. So this needs the clock probe and these tables on such a core (the benchmark kit plan's first case).
