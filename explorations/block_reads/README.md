# Exploration: reading an array kept in blocks

What reading costs when an array's elements sit in fixed blocks behind a directory of block pointers, against one contiguous array. `arena_array` measured the growth side of blocks: no element ever moves and nothing is wasted when arrays grow in turn. This measures what a block array gives up when it is read.

This belongs to step 6 of the collections plan, before the block array is added to `styx::col`.

## Files

- `speed.cpp` builds the same elements three ways, one contiguous array and blocks of 4 KiB and of 16 KiB (a power of two of elements: 1,024 or 4,096 uint32, 128 or 512 particles), and times reading them.

The reads:

- `contiguous ptr`: a pointer loop over the contiguous array.
- `contiguous index`: `a[i]` for every `i`.
- `blocks index`: `a[i]` as `dir[i >> shift][i & mask]`, a directory load per element.
- `blocks blocks`: block by block, a pointer loop over each block. This is how iteration over a block array works.

Two patterns read the same elements: `scan` sums every element once in order, and `random` sums `n` reads at random indexes from a precomputed list. The element types are `uint32` and `particle`, a 32-byte struct whose `id` is summed. The data takes 12 KiB (in L1), 384 KiB (in L2) and 96 MiB (beyond the 32 MiB L3).

A sample is enough passes to read at least 16 MiB, the time is the fastest of the samples, and every table runs twice; the two runs agreed within a few percent.

## Running

```sh
python build.py explore block-reads-speed
python build.py explore block-reads-speed -Dcompiler=msvc
```

The numbers below were taken pinned to one core of the CCD with the 32 MiB L3 (AMD Ryzen 9 9950X3D), with `-Drun=false` and the exe started through `start /affinity`.

## Results

Every cell is clang / MSVC, ns per element read, run 1; lower is better.

### Scan

| data | contiguous ptr | contiguous index | blocks_4k index | blocks_4k blocks | blocks_16k blocks |
|---|---:|---:|---:|---:|---:|
| uint32, 12 KiB | 0.006 / 0.008 | 0.006 / 0.009 | 0.362 / 0.184 | 0.008 / 0.009 | 0.007 / 0.009 |
| uint32, 384 KiB | 0.013 / 0.015 | 0.015 / 0.015 | 0.383 / 0.183 | 0.014 / 0.015 | 0.015 / 0.015 |
| uint32, 96 MiB | 0.060 / 0.064 | 0.060 / 0.056 | 0.479 / 0.187 | 0.057 / 0.058 | 0.056 / 0.057 |
| particle, 12 KiB | 0.110 / 0.192 | 0.111 / 0.122 | 0.360 / 0.273 | 0.123 / 0.099 | 0.097 / 0.114 |
| particle, 384 KiB | 0.184 / 0.184 | 0.185 / 0.121 | 0.380 / 0.272 | 0.188 / 0.117 | 0.187 / 0.120 |
| particle, 96 MiB | 0.581 / 0.541 | 0.587 / 0.501 | 1.289 / 0.568 | 0.495 / 0.509 | 0.547 / 0.493 |

Legend: ns per element read, clang / MSVC; lower is better. `blocks_16k index` matches `blocks_4k index` within 1% everywhere and is left out.

---

### Random

| data | contiguous | blocks_4k | blocks_16k |
|---|---:|---:|---:|
| uint32, 12 KiB | 0.182 / 0.186 | 0.391 / 0.195 | 0.391 / 0.215 |
| uint32, 384 KiB | 0.217 / 0.232 | 0.433 / 0.242 | 0.431 / 0.248 |
| uint32, 96 MiB | 2.411 / 1.580 | 3.105 / 3.617 | 3.111 / 3.620 |
| particle, 12 KiB | 0.191 / 0.158 | 0.391 / 0.234 | 0.393 / 0.234 |
| particle, 384 KiB | 0.223 / 0.201 | 0.440 / 0.265 | 0.439 / 0.274 |
| particle, 96 MiB | 2.308 / 2.464 | 3.044 / 4.334 | 3.047 / 4.213 |

Legend: ns per element read at a random index, clang / MSVC; lower is better.

## Observations

### Iterating block by block costs nothing

Reading block by block, with a pointer loop inside each block, is as fast as reading one contiguous array on both compilers and at every size: 0.85-1.32 times the contiguous pointer loop on clang, where the larger ratios are the smallest absolute times (0.008 against 0.006 ns), and 0.52-1.11 times on MSVC, where the contiguous pointer loop over particles is itself slower than the index loop. The loop inside a block vectorises like the contiguous one, and one directory load per block is nothing against 128 to 4,096 elements. So a block array that iterates through its blocks reads as fast as a contiguous array.

---

### Indexing element by element is what costs

Indexing every element through the directory, `dir[i >> shift][i & mask]`, stops the compilers vectorising the sum and adds a load per element. For uint32 that is 0.18-0.48 ns per element against 0.006-0.064: 3 to 62 times slower. For particle, where the contiguous loop is slower too, it is 1.05-3.3 times. So a block array's `operator[]` is fine for a few lookups, but a loop over all elements must go block by block.

---

### Random reads pay the directory load

At random indexes the block arrays take 1.05-2.3 times as long as the contiguous array: about 0.2 ns more per read in cache on clang, 0.01-0.08 ns on MSVC, and 0.7-2 ns more beyond the cache, where the directory load and the element load both risk a miss. The block size makes no difference.

---

### What follows for styx

A block array should offer iteration by blocks (each block a slice) as its main way to read everything, and `operator[]` for lookups. 4 KiB and 16 KiB blocks read alike, so the block size can be chosen for the growth side alone, where `arena_array` found 16 KiB slightly better for large arrays and either one far too big for small ones.
