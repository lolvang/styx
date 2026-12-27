# Exploration: growing an array on an arena

What it costs to push onto an array whose final size isn't known, when the memory comes from an arena, and how many bytes each way of growing leaves behind. An arena never frees, so a block that an array outgrows stays used until the arena's reset. A heap-backed `std::vector` frees it instead, but pays for the heap.

This is step 2 of the collections plan, alongside `arena_map` and `arena_string`. It measures; the choices are made after all three.

## Files

- `speed.cpp` times each way of growing for three patterns and two element types, and the cost of moving the elements when an array grows by copying.

The arena arrays here are prototypes, not styx code. Each is a pointer, a count and a capacity on a small bump arena over one block of a styx fixed arena. The bump arena can extend its last allocation, which styx's arenas can't do yet.

The ways of growing:

- `vector`: a new `std::vector` per fill, so the heap allocates and frees.
- `vector_reused`: one `std::vector` per array, cleared and filled again, so it keeps its capacity.
- `vector_reserved`: a new `std::vector` with `reserve( n )` first, as if the size were known.
- `copy_x2`: the arena array doubles its capacity and always copies to a new block.
- `in_place_x2`: the same, but when the array is the arena's last allocation it is extended in place instead.
- `in_place_x1.5`: the same with a growth factor of 1.5.
- `dedicated`: one styx `typed_growing_arena` per array. It never moves; it commits pages as it grows. The arenas are made once, outside the timing, and reset before each fill.
- `blocks_4k`: fixed blocks of about 4 KiB (a power of two of elements: 1,024 uint32 or 128 particles) and a directory of block pointers. Growing adds a block, and copies only the directory when it is full (it doubles); no element ever moves, so pointers to elements stay valid, but the array is no longer one contiguous slice.
- `blocks_16k`: the same with 16 KiB blocks.
- `known_size`: one push of the final size, then a write per element.

The patterns, each pushing the same total number of elements:

- `single`: one array.
- `interleaved`: 8 arrays pushed in turn, so none stays the arena's last allocation.
- `many_small`: arrays of 1 to 200 elements built one after another, like the count array per kernel in benchmarks/chains.

The element types are `uint32` and `particle`, a plain 32-byte struct. The data takes 12 KiB (in L1), 384 KiB (in L2) and, for particle, 96 MiB (beyond the 32 MiB L3 of the CCD the benchmarks run on). The counts are 3/4 of a power of two, so a doubling array's final capacity isn't an exact fit.

The element path compares two ways to move the elements when an array grows by copying: `memcpy` (as a relocation trait would allow) and `per_element` (each element copy-constructed with placement new). It runs for particle and for mat4, which has its own copy constructor and so isn't trivially copyable.

A sample is enough fills to push at least 8 MiB, the time is the fastest of the samples, and every table runs twice.

## Running

```sh
python build.py explore arena-array-speed
```

```bat
python build.py explore arena-array-speed -Dcompiler=msvc
```

Both build it in release and run it. The largest size needs about 1.5 GB of memory.

## Results (2026-12-10)

Ryzen 9 9950X3D (Zen 5), level v4, pinned to CPU 16 (the CCD with 32 MiB of L3), with nothing else running. Each cell is the better of the two runs, clang / MSVC.

### Growth, particle

ns per element pushed, lower is better, clang / MSVC, for 12 KiB, 384 KiB and 96 MiB of data. waste is the bytes held after the fill divided by the bytes of the elements, at 384 KiB (1.00 = none, lower is better). It is the same on both compilers for the arena arrays; the vectors grow by 2 on clang and 1.5 on MSVC. A dash means the variant didn't run: 96 MiB of many_small would need 31,000 dedicated arenas.

**single** (one array):

| method | 12 KiB | 384 KiB | 96 MiB | waste |
|---|---:|---:|---:|---:|
| vector | 3.85 / 2.18 | 4.67 / 1.53 | 13.07 / 13.15 | 1.33 / 1.48 |
| vector_reused | 3.35 / 1.28 | 3.35 / 1.24 | 3.43 / 1.39 | 1.33 / 1.48 |
| vector_reserved | 3.45 / 0.71 | 3.36 / 0.66 | 7.15 / 4.64 | 1.00 |
| copy_x2 | 0.74 / 0.83 | 0.82 / 0.89 | 3.92 / 3.54 | 2.67 |
| in_place_x2 | 0.78 / 0.67 | 0.74 / 0.65 | 1.22 / 1.16 | 1.33 |
| in_place_x1.5 | 0.62 / 0.69 | 0.59 / 0.65 | 1.15 / 1.18 | 1.42 |
| dedicated | 0.60 / 0.66 | 0.58 / 0.65 | 1.25 / 1.19 | 1.00 |
| blocks_4k | 0.63 / 0.67 | 0.68 / 0.69 | 1.20 / 1.22 | 1.01 |
| blocks_16k | 0.76 / 0.67 | 0.76 / 0.76 | 1.17 / 1.11 | 1.00 |
| known_size | 0.18 / 0.55 | 0.19 / 0.55 | 1.40 / 1.14 | 1.00 |

**interleaved** (8 arrays in turn):

| method | 12 KiB | 384 KiB | 96 MiB | waste |
|---|---:|---:|---:|---:|
| vector | 6.37 / 7.48 | 4.11 / 4.04 | 12.27 / 13.40 | 1.33 / 1.04 |
| vector_reused | 3.64 / 1.28 | 3.66 / 1.27 | 3.72 / 1.46 | 1.33 / 1.04 |
| vector_reserved | 3.82 / 1.25 | 3.45 / 0.83 | 6.52 / 4.19 | 1.00 |
| copy_x2 | 1.01 / 1.14 | 1.08 / 1.21 | 3.57 / 3.74 | 2.66 |
| in_place_x2 | 1.06 / 1.16 | 1.08 / 1.20 | 4.00 / 3.77 | 2.66 |
| in_place_x1.5 | 1.27 / 1.42 | 1.83 / 1.94 | 6.07 / 5.92 | 4.48 |
| dedicated | 0.83 / 0.90 | 0.87 / 0.95 | 1.66 / 1.66 | 1.00 |
| blocks_4k | 0.88 / 1.00 | 0.90 / 1.03 | 2.00 / 2.27 | 1.01 |
| blocks_16k | 0.89 / 0.97 | 0.91 / 1.00 | 1.51 / 1.52 | 1.00 |
| known_size | 0.46 / 0.56 | 0.46 / 0.61 | 1.25 / 1.27 | 1.00 |

**many_small** (arrays of 1 to 200 elements, one after another):

| method | 12 KiB | 384 KiB | 96 MiB | waste |
|---|---:|---:|---:|---:|
| vector | 2.84 / 4.46 | 3.83 / 3.88 | 4.02 / 4.25 | 1.42 / 1.24 |
| vector_reused | 0.59 / 0.83 | 0.63 / 0.81 | 0.68 / 0.81 | - |
| vector_reserved | 0.75 / 1.12 | 1.26 / 1.39 | 2.24 / 2.66 | 1.00 |
| copy_x2 | 0.94 / 0.99 | 1.08 / 1.06 | 5.05 / 4.99 | 2.80 |
| in_place_x2 | 0.72 / 0.86 | 0.80 / 0.87 | 2.75 / 2.79 | 1.42 |
| in_place_x1.5 | 0.78 / 0.83 | 0.83 / 0.87 | 2.43 / 2.25 | 1.21 |
| dedicated | 0.64 / 0.83 | 0.75 / 0.82 | - | 1.52 |
| blocks_4k | 0.79 / 0.85 | 0.83 / 0.84 | 3.16 / 3.06 | 1.71 |
| blocks_16k | 0.74 / 0.74 | 0.79 / 0.73 | 3.00 / 2.98 | 5.27 |
| known_size | 0.21 / 0.78 | 0.20 / 0.79 | 1.25 / 1.24 | 1.00 |

vector_reused keeps only 8 vectors for many_small, so its waste says nothing there. At 96 MiB the many_small waste is 1.75 for blocks_4k and 5.13 for blocks_16k; the other rows keep their 384 KiB value.

---

### Growth, uint32

ns per element pushed at 384 KiB, clang / MSVC, lower is better; waste as above. The 12 KiB size gives the same picture. With many_small the blocks waste far more for uint32 than for particles, since a block holds 1,024 or 4,096 elements and the arrays average 100: 10.5 for blocks_4k and 41.5 for blocks_16k.

| method | single | interleaved | many_small | waste, single |
|---|---:|---:|---:|---:|
| vector | 0.95 / 0.92 | 1.02 / 0.86 | 3.08 / 2.79 | 1.33 / 1.41 |
| vector_reused | 0.65 / 1.25 | 0.70 / 1.25 | 0.35 / 0.48 | 1.33 / 1.41 |
| vector_reserved | 0.64 / 0.24 | 0.69 / 0.39 | 0.71 / 0.86 | 1.00 |
| copy_x2 | 0.28 / 0.40 | 0.52 / 0.54 | 0.50 / 0.49 | 2.67 |
| in_place_x2 | 0.25 / 0.24 | 0.52 / 0.61 | 0.41 / 0.41 | 1.33 |
| in_place_x1.5 | 0.25 / 0.24 | 0.61 / 0.63 | 0.44 / 0.43 | 1.35 |
| dedicated | 0.37 / 0.37 | 0.57 / 0.58 | 0.54 / 0.53 | 1.00 |
| blocks_4k | 0.38 / 0.37 | 0.57 / 0.63 | 0.46 / 0.42 | 1.01 |
| blocks_16k | 0.36 / 0.32 | 0.57 / 0.63 | 0.46 / 0.41 | 1.00 |
| known_size | 0.01 / 0.18 | 0.15 / 0.14 | 0.07 / 0.27 | 1.00 |

---

### Element path

ns per element pushed, clang / MSVC, lower is better, when the elements are moved with memcpy or copy-constructed one by one.

| method | particle 384 KiB, single | particle 384 KiB, interleaved | mat4 384 KiB, single | mat4 384 KiB, interleaved | mat4 96 MiB, single |
|---|---:|---:|---:|---:|---:|
| copy_x2 memcpy | 0.82 / 0.90 | 1.08 / 1.20 | 1.59 / 1.73 | 2.15 / 2.45 | 16.92 / 13.17 |
| copy_x2 per_element | 0.97 / 1.06 | 1.18 / 1.29 | 1.68 / 1.83 | 2.08 / 2.27 | 14.11 / 13.93 |
| in_place_x2 memcpy | 0.75 / 0.65 | 1.07 / 1.20 | 0.60 / 0.74 | 2.12 / 2.47 | 4.65 / 4.50 |
| in_place_x2 per_element | 0.58 / 0.66 | 1.18 / 1.30 | 0.60 / 0.74 | 2.10 / 2.29 | 4.60 / 4.48 |

## Observations

### One array growing

When the array stays the arena's last allocation, growing in place makes every grow a position bump: in_place_x2 pushes as fast as a dedicated arena beyond the cache (1.2 ns per particle at 96 MiB, like known_size and the blocks). Its only waste is the unused capacity at the end, 1.33 here.

In cache the growing arrays all take 0.6-0.8 ns per particle, and differences of up to 0.2 ns there are not meaningful: the element path table times the same in-place loop (nothing is ever copied in single) at 0.75 and 0.58 ns on clang, and this run has in_place_x2 at 0.74-0.78 on clang where the previous run had 0.57-0.60.

Copying instead (copy_x2) costs little in cache but three times as much beyond it (3.5-3.9 ns per particle at 96 MiB), and leaves 2.67 times the data in the arena.

---

### Several arrays growing in turn

Growing in place never applies here, so in_place_x2 is copy_x2: 3.6-4.0 ns per particle at 96 MiB, waste 2.66. A dedicated arena per array stays at 1.7 ns with no waste. A growth factor of 1.5 is worse on both counts: more copies and up to 4.5 times the data.

Blocks fix this case without an arena per array. blocks_16k pushes at 1.5 ns per particle at 96 MiB, as fast as the dedicated arenas and 2.4-2.6 times faster than copying, with no waste; blocks_4k takes 2.0-2.3 ns, a new block (and its first touch) every 128 particles instead of every 512. In cache the blocks take 0.9-1.0 ns against 1.0-1.2 for copying and 0.8-0.95 for dedicated arenas.

---

### Many small arrays one after another

Each array is the arena's last allocation while it grows, so in place works: 0.7-0.9 ns per particle in cache, waste 1.21-1.46, all of it unused capacity. Beyond the cache, the arrays' unused capacity spreads the data and the pushes take 2.3-2.8 ns against 1.2 for known sizes. A dedicated arena per small array commits at least a page each (waste 1.5-2), and at this size it would take tens of thousands of arenas.

Blocks are the wrong shape here: every array takes at least one whole block. They push as fast as in place in cache, slower beyond it (3.0-3.2 ns against 2.8), and waste 1.7-5.3 for particles and 10-42 for uint32.

---

### Against std::vector

A new vector per fill costs 2-13 ns per particle; the arena arrays 0.6-1.2 in cache. With libc++ (clang) every vector push of a 32-byte element costs about 3.3-3.8 ns, even reserved or reused; MSVC's costs 0.66-1.4. That is the libc++ push_back cost already seen in `arena_push`. Beyond the cache a new vector costs 12 ns per element, likely because the heap returns its pages and they are faulted in again on every fill (not checked); a reused vector or an arena keeps them.

---

### The element path

Moving the elements with memcpy or copy-constructing them one by one shows no consistent winner, for particle and for mat4, whose copy constructor is styx's own. The two differ by up to 20-30% either way, and as much in in_place_x2 single, which never copies, so those differences are noise of code placement. The asm wasn't checked, but the timings suggest both compilers turn the per-element loop into wide copies. The choice between a relocation trait and per-element copies is about code, not speed, for these types.

---

### known_size

clang fills a known-size uint32 array in 0.01 ns per element, MSVC in 0.18; clang likely vectorises the fill and MSVC doesn't (asm not checked). In cache a size known up front is 3-25 times faster than any growing array on clang, and 1.2-4 times on MSVC, except for many small particle arrays, where it is no faster there. Beyond the cache it is no faster than growing in place or the blocks (1.1-1.4 ns per particle); why was not checked.

---

### What the blocks don't show

The blocks are timed for pushing only. Reading by index costs a directory load and a divide by a power of two, and a loop over the elements runs block by block; neither was measured.
