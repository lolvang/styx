# mem_equal: equality of a size known at run time

`speed.cpp` times ways to tell whether n bytes are the same, to decide whether styx should compare bytes itself rather than call the C runtime's memcmp. It led to `styx::mem::equal( a, b, n )` in `src/memory/equal.h`. The CPU is an AMD Ryzen 9 9950X3D (Zen 5), pinned to one core, 2026-12-11.

```sh
zig build mem-equal-speed
python build.py mem-equal-speed
zig build mem-equal-speed -Dpargs=short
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

`starts_with`, `ends_with` and the substring `find` call `mem::equal` too. `compare` and `<` still call memcmp, since they need an order, not only equality.
