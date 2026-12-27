# mem_equal: equality of a size known at run time

`speed.cpp` times ways to tell whether n bytes are the same, to decide whether styx should compare bytes itself rather than call the C runtime's memcmp. It led to `styx::mem::equal( a, b, n )` in `src/memory/equal.h`, and `compare.cpp`, which asks the same for an order, to `styx::mem::compare( a, b, n )` in `src/memory/compare.h`. The CPU is an AMD Ryzen 9 9950X3D (Zen 5), pinned to one core, 2026-12-11.

```sh
python build.py explore mem-equal-speed
python build.py explore mem-equal-speed -Dcompiler=msvc
python build.py explore mem-equal-speed short
```

The last command runs only the random lengths.

## The variants

The first variant is the C runtime's memcmp, compared with zero. With clang that is zig's memcmp; with MSVC it is the UCRT's.

The second, words, is what `str_slice`'s `==` already did before this exploration. Up to 32 bytes it compares two or four overlapping 8-byte words, two overlapping 4-byte words, or three bytes, with no loop. Above 32 bytes it calls memcmp.

The third, quad, is built like the run-time `mem::copy` below 256 bytes. One branch per factor of 4 in n picks blocks of 4, 16 or 64 bytes. Four blocks cover any n from the block size to four times it, overlapping where they meet; each block is XORed with its partner, the four results are ORed together, and one test tells whether any bit differs. A block wider than the level's register is a run of registers. Below 4 bytes it compares the first, middle and last byte. From 256 bytes a loop compares four registers per step and stops at the first difference, and four registers ending at the end finish the compare.

Each variant is an out-of-line function, so all pay the same call. The program first checks every variant against memcmp at every length up to 600 bytes, with one difference at every position.

---

### How it is timed

The random-length tables take each compare's length from 65,536 lengths drawn evenly from a range, as a hash map's keys give them, so the branch predictor can't learn the sequence (see explorations/mem_copy). The equal table compares equal bytes, as a map hit does. The differ table puts one difference at a random position within the length, as a key of the same size with another text does. Both start at varying, unaligned offsets within a 2 KiB window.

The fixed-size table compares equal bytes of one size over and over, a at 7 bytes past a page boundary and b at 13 bytes, 2 KiB further into its page.

## What came out

quad wins almost everywhere, on both compilers and at every level. Where it loses, it loses by less than a nanosecond. At fixed sizes, where every branch is predicted, words is up to 0.55 ns faster at a few sizes up to 32 bytes, and MSVC's memcmp is up to 0.4 ns faster at 64 and 96 bytes at v2, where a 64-byte block is four 16-byte registers. With random lengths words is ahead by 0.1 ns at most, in a few MSVC rows up to 32 bytes.

clang's memcmp, zig's, takes 0.19-0.20 ns per byte from 64 bytes up, about one byte per clock cycle, as a byte loop would. From 255 bytes quad is 14-19 times faster at v2, 19-24 at v3 and 28-37 at v4. MSVC's memcmp is vectorised: from 256 bytes quad is 1.1-1.2 times faster at v2, 1.6-1.75 at v3 and 2.1-2.5 at v4, as its registers widen.

Random lengths hurt memcmp most: 6 to 35 ns where quad takes 1.1 to 4.8. The words variant is as fast as quad up to 32 bytes, and as slow as memcmp from there.

Within quad, lengths that cross a class boundary cost more: 6 to 20 bytes take 2.8-3.2 ns, because the branch at 16 is taken at random, while 16 to 32 bytes, all in one class, take 1.3-1.7.

Random lengths at v3, ns per compare, lower is better; clang / MSVC:

| bytes | memcmp | words | quad |
|---|---:|---:|---:|
| equal, 0-8 | 6.32 / 6.85 | 4.38 / 4.26 | 4.05 / 3.78 |
| equal, 0-16 | 7.30 / 11.05 | 4.78 / 4.76 | 2.95 / 2.74 |
| equal, 6-20 | 8.59 / 11.94 | 3.13 / 3.18 | 3.12 / 2.82 |
| equal, 16-32 | 10.53 / 13.59 | 1.78 / 1.73 | 1.30 / 1.47 |
| equal, 16-64 | 13.83 / 16.15 | 12.26 / 11.87 | 1.34 / 1.56 |
| equal, 0-128 | 17.97 / 17.22 | 18.13 / 15.64 | 4.03 / 3.85 |
| equal, 0-255 | 29.29 / 19.12 | 29.57 / 18.01 | 2.68 / 2.47 |
| differ, 1-8 | 6.98 / 6.55 | 1.61 / 1.99 | 1.35 / 1.33 |
| differ, 1-16 | 7.85 / 9.88 | 1.34 / 1.41 | 1.33 / 1.13 |
| differ, 6-20 | 8.23 / 10.33 | 3.06 / 3.16 | 2.89 / 2.83 |
| differ, 16-32 | 9.45 / 11.50 | 1.74 / 1.47 | 1.29 / 1.48 |
| differ, 16-64 | 11.04 / 13.55 | 9.74 / 10.27 | 1.32 / 1.55 |
| differ, 1-128 | 13.46 / 13.49 | 13.10 / 12.00 | 2.27 / 1.68 |
| differ, 1-255 | 20.27 / 13.69 | 19.95 / 13.10 | 2.96 / 2.85 |

v2 and v4 give the same picture; quad's equal 0-128 and 0-255 rows are 0.8-1.3 ns slower at v2, whose 16-byte registers make a 64-byte block four of them.

Fixed sizes of equal bytes at v3, ns per compare, lower is better; memcmp → quad, clang and MSVC:

| bytes | clang | MSVC |
|---:|---:|---:|
| 8 | 2.47 → 1.12 | 2.21 → 0.92 |
| 32 | 5.17 → 1.31 | 3.14 → 1.11 |
| 64 | 11.16 → 2.23 | 3.19 → 2.22 |
| 255 | 53.78 → 2.23 | 5.11 → 2.21 |
| 1,024 | 193.7 → 9.9 | 16.0 → 10.1 |
| 4,096 | 780.6 → 37.8 | 60.3 → 36.4 |
| 65,536 | 12,223 → 579 | 1,013 → 578 |

---

### In the hash map

`str_slice`'s `==` keeps its own words up to 32 bytes, inline, and calls `mem::equal` above that, where it used to call memcmp. Calling `mem::equal` for every length instead made the hash map's hits slower, since the inline words need no call. The numbers come from benchmarks/simulation's name-map (names of 6 to 20 bytes, v3, pinned, 5 runs, the fastest counting).

ns per name, lower is better; float rows; inline words → `mem::equal` for every length:

| row | clang | MSVC |
|---|---:|---:|
| find hit, 1,024 names | 6.69 → 8.35 | 6.86-7.00 → 7.64-7.67 |
| find miss, 1,024 names | 3.21-3.24 → 3.26 | 3.34-3.35 → 3.34-3.36 |
| find hit, 65,536 names | 23.2 → 26.6-27.1 | 23.6-23.7 → 25.6-26.1 |

Each cell is two runs of the same build; a range gives both. The misses mostly differ in length or hash, so they rarely compare bytes.

At v4, after `mem::equal` took one masked compare below 64 bytes, the inline words still win (2026-12-11, styx 7920fa3, one run of each build, `-Dsim-runs=5`). ns per name, lower is better; inline words → `mem::equal` for every length, float / double:

| row | clang | MSVC |
|---|---:|---:|
| find hit, 1,024 names | 6.75 → 7.44 / 6.91 → 7.55 | 7.03 → 7.18 / 7.70 → 7.32 |
| find hit, 65,536 names | 22.89 → 24.10 / 24.03 → 23.64 | 24.55 → 22.59 / 23.90 → 23.36 |

The small map, where the compare is a visible share of a hit, is 0.15-0.7 ns slower with the call, except MSVC double, whose inline run (7.70) was slow against the same row's other builds (7.15-7.28). In the large map the cache misses dominate and the rows move both ways. Below v4 the call costs 0.7-2 ns per hit, as before. So `==` keeps its words up to 32 bytes at every level.

`starts_with`, `ends_with` and the substring `find` call `mem::equal` too. `compare` and `<` need an order, not only equality; they call `mem::compare` (below).

---

### Masked compares below 64 bytes at v4 (2026-12-11)

At v4, a masked load reads only the bytes its mask selects, so any n below 64 is one compare of two masked loads under the mask of the low n bits, with no branch on the length. The masked variant does that and takes quad from 64 bytes; `mem::equal` now does the same. styx in the tables is `mem::equal` as the library has it.

ns per compare at v4, random lengths, lower is better, pinned to CPU 16; `mem::equal` before → after, clang / MSVC:

| bytes | equal, clang | equal, MSVC | differ, clang | differ, MSVC |
|---|---:|---:|---:|---:|
| 0-8 (1-8) | 4.19 → 1.31 | 4.01 → 1.31 | 1.52 → 1.05 | 1.49 → 1.30 |
| 0-16 (1-16) | 3.08 → 1.05 | 3.06 → 1.31 | 1.60 → 1.31 | 1.65 → 1.31 |
| 6-20 | 3.32 → 1.31 | 3.10 → 1.13 | 3.33 → 1.18 | 3.03 → 1.31 |
| 16-32 | 1.53 → 1.34 | 1.68 → 1.14 | 1.53 → 1.32 | 1.32 → 1.12 |
| 16-64 | 1.50 → 1.61 | 1.44 → 1.43 | 1.81 → 1.64 | 1.44 → 1.24 |
| 0-63 (1-63) | 2.10 → 1.33 | 1.55 → 1.31 | 2.82 → 1.11 | 2.64 → 1.30 |
| 0-128 (1-128) | 4.61 → 3.85 | 4.22 → 3.59 | 2.88 → 3.30 | 2.29 → 1.84-2.51 |
| 0-255 (1-255) | 3.02 → 2.97 | 2.80 → 2.75 | 3.16 → 3.04 | 3.08 → 2.90 |

Below 64 bytes every range takes 1.05-1.34 ns, up to 3.2 times faster. The one loss is differing bytes of 1 to 128: clang 3.30-3.33 ns over three runs against 2.88 before, where half the lengths take the masked compare and half the classes. MSVC's time for that range moved between 1.84 and 2.51 ns from run to run. At fixed sizes up to 63 bytes `mem::equal` takes 0.94-1.34 ns, as before.

## A three-way compare (2026-12-11)

`compare.cpp` asks the same question for an order: negative, zero or positive by the first differing byte, read as unsigned, as memcmp gives it. It would serve `str_slice`'s `compare` and `<`, and so sorting by name. Its variants return -1, 0 or 1, and the program checks each against memcmp's sign at every length up to 600, at every position of one difference, both ways round. It runs with `python build.py explore mem-compare-speed` (MSVC: `-Dcompiler=msvc`), and with `-Dpargs=short` only the random lengths.

The random tables are those of the equality program, except that a differing test compares with a smaller or a greater byte at random, so the sign can't be predicted.

---

### The variants

quad keeps `mem::equal`'s classes. Below 4 bytes the first, middle and last byte form one big-endian number; from 4 to 15 bytes two overlapping words are read big-endian (byte-swapped) and compared as numbers, so the first differing byte decides. From 16 to 255 bytes four blocks of 16 or 64 bytes each give a mask of differing bytes. From 256 bytes a loop of four registers stops at the first difference.

The first version took the first differing byte as the least of each block's start plus its lowest set bit. MSVC compiled that with branches on which block differs, which mispredict when the difference falls at random: 7-13 ns for differing bytes of 16 to 64, where clang took 2.7. The blocks now start at 0, q, 2 q and n - V, with q a third of n - V rounded up, so they are in ascending order and no gap is wider than a block. The first block in that order with a difference then holds the first differing byte, and a chain of conditional moves from the last block to the first picks it with no branch; the final sign is computed with no branch either. That brought MSVC to 3.5 ns, and made equal bytes of fixed sizes 16 to 63 about 0.6 ns slower on clang (1.74 to 2.33), the cost of four masks and their bit scans where one test sufficed.

At v4 two more variants use AVX-512 masked loads, which leave the bytes past n unread, so a compare below 64 bytes is one load pair, one masked compare and one bit scan with no branch on the length. masked loops that 64 bytes at a time; hybrid uses one masked compare below 64 bytes and quad from there.

---

### What came out

Random lengths at v3, ns per compare, lower is better; memcmp → quad, clang and MSVC:

| bytes | clang | MSVC |
|---|---:|---:|
| equal, 0-8 | 6.77 → 4.52 | 7.16 → 5.05 |
| equal, 0-16 | 7.97 → 4.19 | 11.53 → 4.69 |
| equal, 6-20 | 9.04 → 3.83 | 12.40 → 4.43 |
| equal, 16-64 | 14.55 → 2.91 | 16.44 → 3.55 |
| equal, 0-255 | 34.70 → 3.53 | 19.40 → 5.17 |
| differ, 1-8 | 7.25 → 1.28 | 7.46 → 1.64 |
| differ, 1-16 | 8.32 → 3.29 | 10.04 → 3.47 |
| differ, 6-20 | 9.09 → 4.81 | 10.71 → 5.52 |
| differ, 16-64 | 11.36 → 2.90 | 13.73 → 3.58 |
| differ, 1-255 | 20.76 → 4.09 | 13.82 → 5.57 |

With random lengths quad is 1.4-10 times faster than memcmp on both compilers and at every level. The lengths that cross the branch at 16 cost most (differ 6-20: about 5 ns), as with equality.

At v4 hybrid takes 1.4-1.8 ns for every random range below 64 bytes, equal or not, where quad takes 1.3-5.2 (its 1.3 only for differing bytes below 8); above that it is quad. masked alone loses from 64 bytes, where its loop exits at random (1-255 differing: 8.5 ns).

At fixed sizes, where every branch predicts, clang's memcmp (zig's) is again a byte loop and quad is far ahead (64 bytes: 13.9 → 2.7 ns at v3; 4 KiB: 819 → 37). MSVC's memcmp is close at fixed sizes: at 16 to 63 bytes it is up to 1.1 ns faster than quad (33 bytes: 1.86 against 2.98 at v3), and at v2 it is 1.2-1.9 times faster from 64 bytes, since the UCRT picks its AVX2 code at run time where v2 code may only use SSE. At v3 and v4 quad is 1.3-2.3 times faster from 256 bytes.

So a styx compare pays on clang everywhere, and on MSVC for random lengths and from 256 bytes at v3 and v4; at v2 on MSVC it loses at fixed sizes from 64 bytes. (With the long loop the library got later, see below, MSVC v2 from 256 bytes turned into a win as well: 1.03-1.37 times faster than memcmp, 4.09 against 5.61 ns at 256 bytes and 962 against 1,062 at 64 KiB; it still loses at fixed sizes of 64 to 255 bytes, 6.4 against 3.1-5.5 ns.)

---

### In the library

`mem::compare( a, b, n )` in `src/memory/compare.h` is hybrid at v4 and quad at the other SIMD levels; at the scalar level its blocks from 16 bytes are a loop of big-endian 8-byte words. The v4 masked path takes the sign from the vectors' own compares at the lowest differing bit, so it reads no byte past n, even for n = 0 (the exploration's hybrid reads byte 0 then). `str_slice`'s `compare` and `<` call it in place of memcmp. The program's `styx` column times the library's version: within 0.3 ns of quad and hybrid in every random row.

---

### Large compares that stop at a difference

The tables above compare equal bytes beyond 255 bytes, where every compare runs to the end. The flip table (`-Dpargs=flip`, and the end of a full run) looks at the other case: two copies of 16 MiB of random bytes, one bit of b flipped at a random position, and the time of one compare of all 16 MiB against how far in the flip is. The positions fall in buckets of a power of 2, from 64 bytes to 16 MiB, drawn at random within the bucket, so the compares can't learn where they stop. A batch of trials is timed together, the fastest of five counting, and every compare must report a difference.

The first loop for 256 bytes and more tested each of its four registers with a branch. It was 7-27 times faster than clang's memcmp in cache from 512 bytes, but slower than MSVC's at v2 at nearly every position (0.74-0.89 of its speed from 128 bytes), where the UCRT runs AVX2 code. Testing each step of four registers once, as `mem::equal` does, made the loop itself faster (MSVC v2: 1.1-1.2 times memcmp's speed from 4 KiB), but searching the differing step register by register with branches cost 4-8 ns from 256 bytes to 2 KiB, since which register holds the difference is random. The library now tests each step once and picks the first differing byte of the step that differs with the conditional-move chain of quad, which kept the loop's gain and brought the small positions back to the first version's times or below (clang v3 at 128-255 bytes: 12.8 → 7.8 ns), except MSVC v4 at 512 bytes to 1 KiB (15.0 → 26.0).

ns per compare by the position of the flip, lower is better; memcmp → `mem::compare`:

| flip at bytes | clang v3 | MSVC v2 | MSVC v3 | MSVC v4 |
|---|---:|---:|---:|---:|
| 64-127 | 25.9 → 7.7 | 10.9 → 7.8 | 10.0 → 8.1 | 9.7 → 8.1 |
| 256-511 | 88.2 → 13.6 | 14.0 → 16.1 | 13.2 → 13.0 | 13.9 → 9.3 |
| 1-2 KiB | 301.5 → 23.7 | 33.8 → 33.2 | 30.6 → 24.3 | 34.5 → 25.5 |
| 4-8 KiB | 1,152 → 65.0 | 120.9 → 100.5 | 101.5 → 65.9 | 118.6 → 48.7 |
| 64-128 KiB | 18,106 → 891 | 1,771 → 1,453 | 1,520 → 888 | 1,766 → 692 |
| 1-2 MiB | 292,771 → 22,537 | 29,110 → 25,015 | 27,011 → 22,257 | 29,690 → 22,563 |
| 8-16 MiB | 2,266,003 → 204,256 | 285,378 → 215,266 | 240,178 → 225,825 | 249,000 → 198,891 |

Both grow linearly with the position and the rows are steady, so the noise the batches leave is small. clang's memcmp runs at a flat 5.3-5.5 GB/s from 2 KiB. `mem::compare` reaches 61-68 GB/s at v2, 103-113 at v3 and 120-152 at v4 while both buffers fit the 1 MiB L2 (positions up to 512 KiB), and 50-80 GB/s beyond it, where the L3 sets the pace. MSVC's memcmp runs at 55-65 GB/s at every level, as the UCRT picks its code at run time.

Against MSVC, `mem::compare` is 1.2 times faster at v2 from 2 KiB, 1.5-1.7 at v3 and 2.4-2.7 at v4 from 4 KiB while the data is in L2, and 1.1-1.6 times beyond it. It loses only a little in a few buckets below 1 KiB: 0.87-0.93 of memcmp's speed at v2 from 128 bytes to 1 KiB, and 0.80 at v4 for 512 bytes to 1 KiB. That bucket held at 25.1 and 25.5 ns over two more runs (memcmp 20.4-20.7), against 9.5 one bucket lower, where the difference always lies in the second 256-byte step. From 512 bytes it lies in the third or fourth at random, so the loop's exit mispredicts; that the cost is larger than with a branch per register (15.0 ns) is likely because the one test per step resolves later, after four XORs and their ORs. Not looked into further.
