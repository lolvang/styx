# Exploration: hash maps on an arena

What open-addressing hash maps whose memory comes from a styx arena cost against `std::unordered_map` and `std::map`: insert, find hit, find miss and iteration, for 64-bit integer keys and short string keys, from a few hundred keys to well beyond the L3 cache. It also tries erase by marking, where nothing is removed or moved and a mark says an element is gone, with the mark in three places; and block layouts, where the map keeps its data in fixed blocks and a directory so that growing copies less. It reports the bytes the arena hands out as the tables grow. It measures only; the design is decided elsewhere (the collections plan, step 3).

## Files

- `speed.cpp` holds the prototype maps and times them. Every arena map uses linear probing and one `growing_arena`. Growth leaves the old arrays in the arena.

  The arena maps with one contiguous table (a power-of-two slot count; growth doubles the table and rehashes):
  - `index 3/4`: a slot is a 32-bit entry index and a 32-bit hash tag (8 bytes); entries (key, value) live in an append-only array; at most 3/4 of the slots used; no erase.
  - `index 7/8`: the same, at most 7/8 of the slots used.
  - `inline 3/4`: the slot holds key, value and the hash tag itself, with no entry array, to show what the index indirection costs; no erase.
  - `mark array`: `index 3/4` with erase by marking in a separate byte array, one byte per entry, checked after the key matches. Inserting an erased key revives its entry.
  - `mark entry`: the mark is a byte inside the entry, in the padding after the value (the entry stays 16 bytes for integer keys and 24 for string keys). Inserting an erased key revives its entry.
  - `mark tag`: erase clears bit 0 of the slot's hash tag (live tags have it set), so the slot never matches again and find has no extra check; a byte per entry as in `mark array` serves iteration. Inserting an erased key appends a new entry.

  The mark variants drop marked entries when they rebuild: the table doubles when more than half the entries are live, and is rebuilt at the same size otherwise.

  The block layouts, both without erase:
  - `block entries`: `index 3/4` with the entries in fixed blocks of 256 and a directory of block pointers. Growing never copies an entry, only the directory when it is full; the slot table still doubles, re-hashing the keys from the entries where they lie. Entry blocks are allocated as they fill, also when reserved.
  - `block slots`: `block entries`, and the slots too in fixed blocks of 512 slots (4 KiB), found through a directory indexed by the top bits of the hash (extendible hashing). A block that would pass 3/4 full splits in two by the next hash bit, so growing moves one block's slots, re-hashing their keys from the entries; the directory doubles when a block's depth reaches it. A reserve sizes the directory for all keys.

  The std references:
  - `std::unordered_map, same hash`: the arena maps' hash, through a custom hasher.
  - `std::unordered_map, std::hash`: the library's default hash.
  - `std::unordered_map, string_view, same hash`: string keys only; `std::string_view` keys, so the characters aren't copied, as in the arena maps.
  - `std::map`.

  Integer keys are `splitmix64` outputs, hashed with the `splitmix64` finalizer. String keys are distinct random names of 6 to 20 characters from `[a-z0-9_]`, like operation names; the arena maps store them as a pointer and a 32-bit length into one pool (16 bytes), the std maps as `std::string` (or `std::string_view`). One string hash serves every map: 8 bytes at a time with a multiply per word (the last 1 to 8 bytes as overlapping loads), then the `splitmix64` finalizer. Values are 32-bit.

  Each map is built from the same keys in the same order, and queried with the same shuffled arrays: every inserted key (find hit), as many never-inserted keys (find miss). The lookups are independent of each other, so their latencies can overlap. For the erase table, a random quarter of the keys is erased (std: erased for real) and the queries are the live keys, the erased keys and the never-inserted keys; two maps without erase give the comparison, one built from the live keys only and one holding all keys.

  A sample calls the timed function often enough to take at least 5 ms (Windows' clock ticks every 100 ns), after an untimed call that warms the caches and a timed one that sets the call count. A cell is the fastest of 15, 9 or 5 samples (by size). The whole set runs three times, each run building its maps anew, so their pages land elsewhere, and the tables show the median of the three. Every map's results are checked (sums of the values found, sizes, a re-insert test of the three mark variants) before it is timed. The program takes about 25 minutes.

  The sizes are 300 keys (the real use: names in a benchmark), 56,000 and 3,600,000. The two large ones lie between 3/4 and 7/8 of a power of two, so after growing the 3/4 maps use twice the slots of the 7/8 maps: load 0.43 against 0.85. At 300 keys every map has 512 slots, load 0.59. At 3,600,000 keys every map takes well over 100 MB, beyond any L3. An earlier version used 900,000 keys, whose maps are 20-40 MB, about the size of the 32 MB L3 the runs use; the share of a map that fit in it changed with where its pages landed, and rows differed by up to 50% between runs.

## Running

```sh
python build.py explore arena-map-speed
```

```bat
python build.py explore arena-map-speed -Dcompiler=msvc
```

Both build it in release and run it.

A full run takes about 25 minutes on clang, 97% of it at 3,600,000 keys. With the argument `kit` (`-Dpargs=kit`), used by the benchmark kit, it takes 3 samples instead of 5 at that size and leaves `std::map` out there. That halves the run: `std::map` alone took 31% of it, and only confirmed that a tree is far slower beyond the cache (711-970 ns per find). Fewer samples lose little, since the noise at that size comes from where the pages land, which differs between the three runs rather than between samples.

## Results (2026-12-10)

Ryzen 9 9950X3D (Zen 5, 1 MiB L2 per core), serial runs pinned to CPU 16, on the CCD with 32 MiB L3.

How steady the medians are: two separate clang processes, each giving the median of three runs, differ by a median of 1-2.5% per cell at 300 and 56,000 keys and at 3,600,000 string keys (90th percentile 2-11%), and by a median of 10% (90th percentile 26%) at 3,600,000 integer keys, which wait on DRAM. A difference of less than about 10% at 3,600,000 integer keys is within that noise. Each program prints a spread per row: the largest difference between its three runs in % of the median.

### Time

ns per operation, the median of three runs, clang / MSVC; lower is better. Insert is per key, building the map from empty without and with a reserve for all keys; for the std maps it includes the destructor at the end (an arena map's free is the next reset). Find is per lookup. Iterate is per element visited (for the erase tables, per live element; for "all keys", per element of all). A dash: not applicable (`std::map` has no reserve; in the "all keys" map the erased quarter would hit).

**uint64 keys, 300** (no erase)

| map | insert, growing | insert, reserved | find hit | find miss | iterate |
|---|---:|---:|---:|---:|---:|
| index 3/4 | 3.51 / 3.36 | 1.93 / 1.56 | 1.41 / 1.47 | 1.37 / 1.59 | 0.06 / 0.20 |
| index 7/8 | 4.25 / 4.08 | 2.07 / 1.56 | 1.43 / 1.46 | 1.41 / 1.59 | 0.06 / 0.20 |
| inline 3/4 | 3.85 / 3.23 | 2.18 / 1.52 | 1.39 / 1.50 | 1.68 / 1.98 | 0.43 / 0.33 |
| block entries | 4.95 / 4.18 | 3.75 / 2.93 | 1.56 / 1.72 | 1.39 / 1.70 | 0.08 / 0.20 |
| block slots | 3.92 / 2.01 | 3.94 / 2.01 | 1.77 / 1.87 | 1.58 / 1.89 | 0.08 / 0.20 |
| mark array | 3.84 / 3.69 | 2.13 / 1.90 | 1.50 / 1.66 | 1.40 / 1.73 | 0.19 / 0.26 |
| mark entry | 3.72 / 3.52 | 2.01 / 1.59 | 1.48 / 1.55 | 1.38 / 1.58 | 0.22 / 0.22 |
| mark tag | 3.83 / 3.64 | 2.09 / 1.58 | 1.42 / 1.46 | 1.37 / 1.58 | 0.19 / 0.26 |
| std::unordered_map, same hash | 35.60 / 30.00 | 30.53 / 28.67 | 2.52 / 1.32 | 3.91 / 1.02 | 0.72 / 0.73 |
| std::unordered_map, std::hash | 34.44 / 31.18 | 30.35 / 30.46 | 2.39 / 2.38 | 3.95 / 1.85 | 0.73 / 0.74 |
| std::map | 25.06 / 27.35 | - | 2.34 / 2.86 | 2.35 / 2.64 | 1.37 / 1.54 |

**uint64 keys, 300** (a quarter erased)

| map | find hit | find miss, erased key | find miss, never inserted | iterate |
|---|---:|---:|---:|---:|
| mark array | 1.52 / 1.69 | 1.34 / 1.65 | 1.41 / 1.73 | 0.25 / 0.30 |
| mark entry | 1.50 / 1.57 | 1.43 / 1.46 | 1.38 / 1.58 | 0.26 / 0.50 |
| mark tag | 1.46 / 1.49 | 2.01 / 2.34 | 1.38 / 1.59 | 0.25 / 0.30 |
| std::unordered_map, same hash | 2.34 / 1.31 | 3.87 / 0.99 | 3.52 / 1.00 | 0.73 / 0.74 |
| index 3/4, live keys only | 1.34 / 1.38 | 1.06 / 1.19 | 1.08 / 1.21 | 0.06 / 0.21 |
| index 3/4, all keys | 1.43 / 1.49 | - | 1.37 / 1.58 | 0.06 / 0.20 |

**uint64 keys, 56,000** (no erase)

| map | insert, growing | insert, reserved | find hit | find miss | iterate |
|---|---:|---:|---:|---:|---:|
| index 3/4 | 17.57 / 16.26 | 3.98 / 3.37 | 3.96 / 4.30 | 6.99 / 7.31 | 0.06 / 0.22 |
| index 7/8 | 17.66 / 16.54 | 8.45 / 7.76 | 8.52 / 8.95 | 18.81 / 18.80 | 0.09 / 0.18 |
| inline 3/4 | 20.22 / 19.23 | 4.80 / 3.76 | 3.64 / 3.93 | 7.89 / 8.45 | 0.59 / 5.01 |
| block entries | 19.09 / 18.15 | 6.82 / 4.88 | 6.18 / 4.55 | 7.92 / 7.35 | 0.10 / 0.20 |
| block slots | 24.31 / 22.63 | 6.44 / 4.52 | 4.69 / 5.04 | 7.73 / 7.94 | 0.09 / 0.21 |
| mark array | 17.84 / 17.18 | 4.35 / 3.49 | 4.51 / 4.55 | 7.08 / 7.30 | 0.22 / 0.24 |
| mark entry | 17.69 / 16.80 | 4.14 / 3.42 | 4.15 / 4.35 | 7.15 / 7.17 | 0.20 / 0.21 |
| mark tag | 17.90 / 17.54 | 4.33 / 3.66 | 4.04 / 4.19 | 7.18 / 7.31 | 0.22 / 0.24 |
| std::unordered_map, same hash | 74.59 / 58.45 | 53.63 / 48.62 | 7.26 / 6.82 | 11.37 / 7.56 | 7.27 / 6.69 |
| std::unordered_map, std::hash | 71.62 / 61.91 | 51.82 / 51.19 | 6.69 / 9.57 | 9.96 / 10.60 | 7.33 / 6.53 |
| std::map | 139.64 / 140.72 | - | 81.62 / 98.91 | 92.18 / 100.09 | 11.03 / 9.93 |

**uint64 keys, 56,000** (a quarter erased)

| map | find hit | find miss, erased key | find miss, never inserted | iterate |
|---|---:|---:|---:|---:|
| mark array | 3.97 / 4.06 | 2.59 / 2.87 | 7.11 / 7.21 | 0.28 / 0.30 |
| mark entry | 3.28 / 3.92 | 2.46 / 2.50 | 7.09 / 7.21 | 0.25 / 2.10 |
| mark tag | 3.15 / 3.73 | 3.06 / 6.99 | 7.39 / 7.15 | 0.28 / 0.30 |
| std::unordered_map, same hash | 6.35 / 4.60 | 4.58 / 2.43 | 8.61 / 6.52 | 7.59 / 6.98 |
| index 3/4, live keys only | 5.43 / 5.87 | 1.99 / 3.65 | 10.12 / 10.20 | 0.06 / 0.18 |
| index 3/4, all keys | 2.97 / 3.60 | - | 7.26 / 7.07 | 0.06 / 0.18 |

**uint64 keys, 3,600,000** (no erase)

| map | insert, growing | insert, reserved | find hit | find miss | iterate |
|---|---:|---:|---:|---:|---:|
| index 3/4 | 47.31 / 47.40 | 18.91 / 16.39 | 25.55 / 25.24 | 17.73 / 18.83 | 0.24 / 0.29 |
| index 7/8 | 40.43 / 40.59 | 23.44 / 25.36 | 33.71 / 36.84 | 53.53 / 62.82 | 0.23 / 0.27 |
| inline 3/4 | 42.00 / 40.73 | 21.90 / 18.08 | 15.21 / 16.80 | 19.80 / 22.92 | 0.65 / 5.37 |
| block entries | 50.76 / 52.63 | 24.10 / 22.71 | 27.15 / 28.26 | 16.51 / 18.73 | 0.22 / 0.29 |
| block slots | 61.10 / 68.06 | 29.77 / 23.75 | 30.21 / 32.82 | 19.56 / 22.09 | 0.30 / 0.58 |
| mark array | 52.44 / 51.76 | 20.92 / 17.33 | 27.11 / 29.55 | 17.41 / 18.19 | 0.95 / 0.36 |
| mark entry | 46.83 / 45.39 | 20.07 / 15.90 | 25.95 / 24.56 | 17.29 / 17.48 | 0.25 / 0.28 |
| mark tag | 52.61 / 52.75 | 20.32 / 17.15 | 24.37 / 24.75 | 17.03 / 17.99 | 0.89 / 0.38 |
| std::unordered_map, same hash | 443.06 / 353.20 | 273.04 / 240.67 | 44.45 / 37.86 | 46.34 / 30.95 | 77.92 / 77.24 |
| std::unordered_map, std::hash | 475.89 / 346.93 | 285.24 / 242.10 | 31.61 / 59.03 | 39.13 / 47.00 | 79.88 / 77.44 |
| std::map | 862.16 / 921.15 | - | 711.09 / 969.87 | 830.67 / 967.85 | 101.18 / 78.40 |

**uint64 keys, 3,600,000** (a quarter erased)

| map | find hit | find miss, erased key | find miss, never inserted | iterate |
|---|---:|---:|---:|---:|
| mark array | 28.83 / 29.43 | 25.92 / 28.74 | 18.67 / 18.89 | 1.30 / 2.14 |
| mark entry | 26.98 / 25.93 | 25.42 / 25.49 | 17.96 / 18.20 | 1.97 / 2.17 |
| mark tag | 26.08 / 24.40 | 26.93 / 29.32 | 17.99 / 17.92 | 1.30 / 2.15 |
| std::unordered_map, same hash | 43.70 / 35.12 | 43.50 / 26.39 | 43.07 / 27.16 | 84.35 / 82.34 |
| index 3/4, live keys only | 27.11 / 26.90 | 28.40 / 30.94 | 29.60 / 31.97 | 0.23 / 0.26 |
| index 3/4, all keys | 25.25 / 25.74 | - | 17.66 / 17.92 | 0.24 / 0.28 |

**string keys, 300** (no erase)

| map | insert, growing | insert, reserved | find hit | find miss | iterate |
|---|---:|---:|---:|---:|---:|
| index 3/4 | 7.52 / 6.82 | 3.77 / 2.96 | 6.43 / 6.87 | 3.42 / 3.11 | 0.06 / 0.21 |
| index 7/8 | 8.83 / 8.23 | 3.74 / 3.02 | 6.30 / 6.80 | 3.42 / 3.10 | 0.09 / 0.21 |
| inline 3/4 | 7.69 / 7.12 | 3.64 / 3.12 | 5.86 / 6.52 | 3.76 / 3.43 | 0.49 / 0.33 |
| block entries | 8.62 / 7.72 | 4.68 / 3.46 | 6.67 / 7.23 | 3.44 / 3.11 | 0.09 / 0.21 |
| block slots | 5.13 / 3.79 | 5.14 / 3.81 | 6.98 / 7.77 | 3.50 / 3.48 | 0.09 / 0.21 |
| mark array | 7.83 / 7.01 | 3.93 / 3.01 | 6.61 / 6.89 | 3.42 / 3.13 | 0.20 / 0.39 |
| mark entry | 7.64 / 7.06 | 3.81 / 3.02 | 6.48 / 6.93 | 3.43 / 3.10 | 0.24 / 0.21 |
| mark tag | 7.83 / 7.05 | 3.91 / 3.01 | 6.32 / 6.81 | 3.41 / 3.11 | 0.19 / 0.39 |
| std::unordered_map, same hash | 34.26 / 41.52 | 30.61 / 41.14 | 8.02 / 5.68 | 5.32 / 3.00 | 0.72 / 0.74 |
| std::unordered_map, std::hash | 37.60 / 43.86 | 32.92 / 42.68 | 8.39 / 7.96 | 5.88 / 5.45 | 0.73 / 0.74 |
| std::unordered_map, string_view, same hash | 34.31 / 25.11 | 30.33 / 25.07 | 7.65 / 4.90 | 5.16 / 2.43 | 0.72 / 0.74 |
| std::map | 34.51 / 51.42 | - | 12.16 / 21.65 | 11.11 / 20.53 | 1.37 / 1.57 |

**string keys, 300** (a quarter erased)

| map | find hit | find miss, erased key | find miss, never inserted | iterate |
|---|---:|---:|---:|---:|
| mark array | 6.60 / 6.84 | 6.53 / 6.94 | 3.43 / 3.13 | 0.26 / 0.49 |
| mark entry | 6.47 / 6.95 | 6.41 / 6.92 | 3.43 / 3.11 | 0.25 / 0.26 |
| mark tag | 6.32 / 6.76 | 4.78 / 4.69 | 3.43 / 3.11 | 0.26 / 0.49 |
| std::unordered_map, same hash | 7.79 / 5.43 | 4.95 / 2.90 | 4.99 / 2.87 | 0.74 / 0.75 |
| index 3/4, live keys only | 6.21 / 6.66 | 2.93 / 2.50 | 2.87 / 2.44 | 0.06 / 0.22 |
| index 3/4, all keys | 6.36 / 6.83 | - | 3.42 / 3.10 | 0.06 / 0.21 |

**string keys, 56,000** (no erase)

| map | insert, growing | insert, reserved | find hit | find miss | iterate |
|---|---:|---:|---:|---:|---:|
| index 3/4 | 33.46 / 33.84 | 10.70 / 10.50 | 21.37 / 37.77 | 16.88 / 15.99 | 0.13 / 0.20 |
| index 7/8 | 29.74 / 28.46 | 14.95 / 14.17 | 25.52 / 37.13 | 27.40 / 27.21 | 0.14 / 0.20 |
| inline 3/4 | 37.68 / 38.00 | 12.09 / 11.04 | 21.00 / 44.30 | 18.39 / 24.03 | 0.72 / 5.19 |
| block entries | 34.36 / 34.68 | 11.81 / 11.20 | 21.76 / 35.46 | 16.94 / 16.05 | 0.15 / 0.22 |
| block slots | 45.86 / 45.04 | 12.06 / 11.33 | 22.57 / 37.69 | 17.93 / 17.82 | 0.16 / 0.23 |
| mark array | 34.04 / 36.08 | 11.10 / 10.87 | 21.88 / 44.38 | 17.17 / 16.43 | 0.23 / 0.37 |
| mark entry | 34.05 / 36.10 | 10.77 / 10.20 | 21.93 / 43.30 | 16.74 / 16.21 | 0.20 / 0.22 |
| mark tag | 33.56 / 35.48 | 10.73 / 10.75 | 21.52 / 40.39 | 17.28 / 16.26 | 0.23 / 0.37 |
| std::unordered_map, same hash | 71.62 / 97.23 | 50.30 / 76.69 | 28.02 / 25.82 | 19.92 / 24.93 | 7.93 / 7.21 |
| std::unordered_map, std::hash | 70.86 / 102.02 | 49.62 / 77.05 | 28.36 / 26.96 | 19.01 / 28.14 | 7.92 / 7.10 |
| std::unordered_map, string_view, same hash | 67.50 / 63.31 | 48.59 / 46.13 | 29.42 / 28.47 | 20.41 / 18.44 | 7.10 / 6.40 |
| std::map | 153.38 / 245.06 | - | 108.82 / 219.27 | 119.19 / 196.34 | 11.75 / 10.47 |

**string keys, 56,000** (a quarter erased)

| map | find hit | find miss, erased key | find miss, never inserted | iterate |
|---|---:|---:|---:|---:|
| mark array | 21.58 / 40.29 | 20.79 / 35.12 | 17.11 / 16.44 | 0.29 / 0.50 |
| mark entry | 21.71 / 39.92 | 20.72 / 33.85 | 16.78 / 16.29 | 0.26 / 0.29 |
| mark tag | 21.62 / 37.15 | 18.32 / 16.93 | 17.10 / 16.27 | 0.30 / 0.50 |
| std::unordered_map, same hash | 25.97 / 23.31 | 14.15 / 18.20 | 16.48 / 21.65 | 8.25 / 7.45 |
| index 3/4, live keys only | 23.27 / 33.94 | 17.55 / 16.59 | 20.07 / 19.25 | 0.09 / 0.20 |
| index 3/4, all keys | 21.68 / 52.18 | - | 16.84 / 16.16 | 0.13 / 0.20 |

**string keys, 3,600,000** (no erase)

| map | insert, growing | insert, reserved | find hit | find miss | iterate |
|---|---:|---:|---:|---:|---:|
| index 3/4 | 89.35 / 86.65 | 38.03 / 30.92 | 158.06 / 181.47 | 64.06 / 54.32 | 0.36 / 0.41 |
| index 7/8 | 67.13 / 61.17 | 41.06 / 37.53 | 159.13 / 192.57 | 171.58 / 160.22 | 0.38 / 0.42 |
| inline 3/4 | 105.23 / 97.23 | 44.35 / 34.06 | 114.41 / 131.82 | 72.84 / 60.81 | 1.33 / 5.34 |
| block entries | 82.38 / 82.45 | 42.05 / 33.86 | 151.67 / 191.38 | 64.45 / 52.99 | 0.44 / 0.41 |
| block slots | 172.24 / 143.86 | 47.05 / 36.77 | 161.84 / 189.42 | 66.04 / 59.07 | 0.54 / 0.77 |
| mark array | 89.96 / 88.03 | 39.97 / 32.62 | 166.40 / 189.23 | 66.17 / 56.16 | 1.40 / 0.44 |
| mark entry | 93.06 / 82.51 | 38.14 / 30.98 | 158.04 / 181.99 | 64.56 / 53.48 | 0.52 / 0.37 |
| mark tag | 88.40 / 84.67 | 38.75 / 31.22 | 157.11 / 173.91 | 63.87 / 53.73 | 1.19 / 0.46 |
| std::unordered_map, same hash | 544.06 / 433.64 | 324.25 / 294.50 | 194.28 / 139.82 | 113.54 / 82.27 | 87.68 / 75.72 |
| std::unordered_map, std::hash | 529.24 / 434.25 | 315.90 / 303.39 | 191.24 / 158.38 | 115.28 / 99.00 | 88.33 / 75.13 |
| std::unordered_map, string_view, same hash | 485.86 / 353.23 | 295.50 / 237.05 | 211.55 / 147.49 | 122.99 / 78.60 | 82.10 / 73.28 |
| std::map | 906.37 / 1,232.30 | - | 811.93 / 1,198.62 | 922.31 / 1,188.45 | 105.38 / 76.38 |

**string keys, 3,600,000** (a quarter erased)

| map | find hit | find miss, erased key | find miss, never inserted | iterate |
|---|---:|---:|---:|---:|
| mark array | 165.60 / 186.79 | 163.39 / 182.42 | 64.63 / 54.88 | 1.89 / 2.15 |
| mark entry | 165.66 / 179.29 | 159.98 / 175.47 | 62.72 / 52.82 | 1.97 / 2.08 |
| mark tag | 157.70 / 178.11 | 84.55 / 76.75 | 68.87 / 52.01 | 1.99 / 2.18 |
| std::unordered_map, same hash | 193.77 / 128.41 | 94.05 / 72.94 | 96.02 / 71.45 | 91.62 / 79.74 |
| index 3/4, live keys only | 154.97 / 173.53 | 118.98 / 116.00 | 117.61 / 118.46 | 0.33 / 0.36 |
| index 3/4, all keys | 156.72 / 182.91 | - | 64.74 / 51.99 | 0.42 / 0.41 |

### Memory

Bytes the arena handed out after inserting all keys, KiB, growing / reserved, the same for both compilers; lower is better. Growing counts the old tables, entry arrays and directories left behind. Live data is keys plus 4-byte values: 12 bytes per integer key, 20 per string key (the slice, not its characters).

| map | uint64, 300 | uint64, 56,000 | uint64, 3,600,000 | string, 300 | string, 56,000 | string, 3,600,000 |
|---|---:|---:|---:|---:|---:|---:|
| index 3/4 | 19.8 / 10.0 | 5,120 / 2,560 | 327,680 / 163,840 | 25.8 / 13.0 | 6,656 / 3,328 | 425,984 / 212,992 |
| index 7/8 | 21.8 / 11.0 | 2,816 / 1,408 | 180,224 / 90,112 | 28.8 / 14.5 | 3,712 / 1,856 | 237,568 / 118,784 |
| inline 3/4 | 15.9 / 8.0 | 4,096 / 2,048 | 262,144 / 131,072 | 23.8 / 12.0 | 6,144 / 3,072 | 393,216 / 196,608 |
| block entries | 16.1 / 12.1 | 2,928 / 1,902 | 187,580 / 121,916 | 20.1 / 16.1 | 3,366 / 2,340 | 215,706 / 150,042 |
| block slots | 12.2 / 12.1 | 1,924 / 1,920 | 123,182 / 123,068 | 16.2 / 16.1 | 2,358 / 2,358 | 151,280 / 151,194 |
| mark array | 20.6 / 10.4 | 5,312 / 2,656 | 339,968 / 169,984 | 26.5 / 13.4 | 6,848 / 3,424 | 438,272 / 219,136 |
| mark entry | 19.8 / 10.0 | 5,120 / 2,560 | 327,680 / 163,840 | 25.8 / 13.0 | 6,656 / 3,328 | 425,984 / 212,992 |
| mark tag | 20.6 / 10.4 | 5,312 / 2,656 | 339,968 / 169,984 | 26.5 / 13.4 | 6,848 / 3,424 | 438,272 / 219,136 |
| live data | 3.5 | 656 | 42,188 | 5.9 | 1,094 | 70,312 |

Churn: insert all keys, then four rounds of erasing a random quarter of the live keys and inserting as many new keys, so the live count ends where it started. Entries in the final array (live and marked), slots, and the bytes the arena handed out in KiB, with the factor over the live data; lower is better. `mark array` and `mark tag` are equal; `mark entry` is 3-4% smaller.

| keys | entries | slots | arena, uint64 | arena, string |
|---|---:|---:|---:|---:|
| 300 | 450 | 1,024 | 41.3 (11.8x) | 53.3 (9.1x) |
| 56,000 | 56,000 | 131,072 | 7,968 (12.1x) | 10,272 (9.4x) |
| 3,600,000 | 4,500,000 | 16,777,216 | 679,936 (16.1x) | 876,544 (12.5x) |

## Observations

### Against the std containers

Building an arena map costs between a twentieth and a half of building a `std::unordered_map`. With 300 integer keys, 3.4-3.5 ns per key growing and 1.6-1.9 reserved, against 30-36 and 29-31 for `std::unordered_map`; with 3,600,000 keys, 47 growing and 16-19 reserved against 353-476 and 241-285. The std times include freeing the nodes, which the arena does in its next reset.

Lookups are closer. In cache with integer keys, every arena map finds in 1.4-2.0 ns; `std::unordered_map` with the same hash takes 2.5 ns on clang (3.9 for a miss) but only 1.3 (1.0 for a miss) on MSVC, faster than the arena maps there. With 3,600,000 integer keys `index 3/4` takes 25 ns per hit and 18-19 per miss, against 32-59 and 31-47 for `std::unordered_map` and 711-970 for `std::map`.

With string keys the gap closes or turns. At 56,000 keys, clang finds a hit in 21.4 ns in `index 3/4` against 28.0 in `std::unordered_map`; MSVC takes 37.8 against 25.8. At 3,600,000 keys clang takes 158 against 194, MSVC 181 against 140. The arena maps' string find is 77% slower on MSVC than on clang at 56,000 keys, for the same source; why was not looked into (the key compare calls `memcmp` and is a candidate). A string hit beyond the cache waits on the slot, the entry and the key's characters, three dependent misses; a miss mostly stops at the slots (54-64 ns).

Iterating is 0.06-0.4 ns per element over the index maps' entry array, against 0.7-1.6 in cache and 73-105 beyond it for the std node containers.

The default `std::hash` for integers is the identity on libc++ and FNV-1a over the bytes on MSVC. With these random keys the identity costs nothing: on clang it finds faster than the mixing hash at 3,600,000 keys (31.6 against 44.5 ns), while MSVC's FNV-1a is slower (59.0 against 37.9).

Copying the key matters for `std::unordered_map` on MSVC, whose `std::string` keeps up to 15 characters inline: building with `std::string` keys costs 41.5 ns per key at 300 keys against 25.1 with `std::string_view`. libc++ keeps 22 characters inline, every key here, and the two are equal on clang.

---

### What the index indirection costs

Storing key and value in the slot (`inline 3/4`) saves the dependent load of the entry: with 3,600,000 keys, 114-132 ns per string hit against 158-181 for `index 3/4`, and 15-17 ns per integer hit against 25. Everything that walks slots gets slower, since an inline slot is 16 or 24 bytes instead of 8: misses take 20-23 ns against 18-19 (integer keys, 3,600,000), a reserved insert 18-22 against 16-19, and iteration has to scan every slot, empty or not.

That scan costs 0.4-1.3 ns per element on clang and, beyond 300 keys, 5.0-5.4 ns on MSVC, against 0.06-0.4 for the entry array. In cache, with integer keys, the two layouts find at the same speed.

`inline 3/4` takes 20% less arena memory than `index 3/4` for integer keys (16 bytes per slot against 8 per slot plus 16 per entry for 3/4 of the slots) and 8% less for string keys.

---

### Load 7/8 against 3/4

At 56,000 integer keys, `index 7/8` runs at load 0.85 in half the slots of `index 3/4` (load 0.43): 8.5-9.0 ns per hit against 4.0-4.3 and 18.8 per miss against 7.0-7.3, for 55% of the arena memory. At 3,600,000 keys the hits cost 34-37 ns against 25 and the misses 54-63 against 18-19. With linear probing, a miss walks to the end of its cluster, and the clusters grow fast with the load.

A growing 7/8 map inserts 15-30% faster at 3,600,000 keys (it rehashed one table less): 40.4-40.6 ns against 47.3-47.4 with integer keys, 61-67 against 87-89 with string keys. Reserved, it is slower: 7.8-8.5 against 3.4-4.0 ns at 56,000 integer keys, 23-25 against 16-19 at 3,600,000.

---

### The marks without erasures

With nothing erased, the three mark variants cost within a few tenths of a ns of `index 3/4` for find and insert in cache, and within the run-to-run noise beyond it. The check shows in iteration: 0.19-0.39 ns per element against 0.06-0.2 in cache, and on clang at 3,600,000 keys 0.9-1.4 for `mark array` and `mark tag` against 0.24-0.36.

`mark entry` adds no memory: the byte fits in the entry's padding for both key types. `mark array` and `mark tag` add one byte per entry, 4% for integer keys at load 0.43.

---

### With a quarter erased

Hits cost about the same in the three mark variants as in the same table with nothing erased ("all keys"): within about 1 ns in cache, and within the noise at 3,600,000 keys (24-29 ns against 25-26 for integer keys). So does a miss on a never-inserted key: the marked entries occupy their slots as before.

A miss on an erased key differs by placement. `mark array` and `mark entry` find the key, load its entry, compare it and then read the mark, so the miss costs what a hit costs: 160-182 ns with 3,600,000 string keys, against 52-69 for a never-inserted key. `mark tag` never matches the erased slot, so the probe goes on to an empty slot: 77-85 ns there. With integer keys, whose compare needs no load of characters, the three are equal at 3,600,000 keys (25-29 ns); in cache, stopping at a match is cheaper than walking on, and `mark tag` takes 2.0-2.3 ns against 1.3-1.7 at 300 keys and 3.1-7.0 against 2.5-2.9 at 56,000.

The table built from the live keys only is smaller (load 0.64 against 0.43 at 56,000 and 3,600,000), so it is not the same table without the dead keys: at 56,000 integer keys its hits are slower than the full table's (5.4-5.9 against 3.0-3.6 ns), and at 3,600,000 keys its misses are (28-32 against 18 for integer keys, 116-119 against 52-65 for string keys). The dead keys' own cost is the difference between the mark variants and "all keys", which is within noise.

Iterating over the live elements with a quarter of the entries marked is 0.25-0.5 ns per element in cache, with one outlier of 2.1 (MSVC, `mark entry`, 56,000 integer keys), and 1.3-2.2 ns at 3,600,000 keys for all three variants. The marks are random, so a branch on them mispredicts about a quarter of the time; which loops the compilers made branch-free was not checked in the asm.

Two clang results of the earlier runs with 900,000 keys, slow hits in the 300-string erase table and slow `mark tag` misses with 900,000 string keys, did not come back with the warm-up call and the median of three runs.

---

### Block layouts

Blocks change the memory most. Grown, `index 3/4` holds 7.8 times the live integer data, `block entries` 4.5 times and `block slots` 2.9 times; for string keys 6.1, 3.1 and 2.2. `block slots` takes the same whether it grew or was reserved, and less grown than `index 3/4` reserved (3.9 and 3.0 times), because its entry blocks are allocated as they fill instead of for 3/4 of the slots, and nothing is left behind but small directories. Its load still swings like a doubling table's (0.43 at 56,000 and 3,600,000 keys): with a uniform hash the blocks fill together and split within a short stretch.

The entry directory costs little on lookups. Hits take 0.15-0.25 ns more at 300 integer keys, 27-28 ns against 25 at 3,600,000 (within the noise there), and the same at 3,600,000 string keys; misses never read an entry and are unchanged. Growing inserts take 7-12% more with integer keys (18.2-19.1 against 16.3-17.6 at 56,000, 51-53 against 47 at 3,600,000) and 5-8% less with 3,600,000 string keys (82 against 87-89), whose 24-byte entries cost more to copy. Reserved inserts are slower, 23-24 against 16-19 at 3,600,000 integer keys and 2.9-3.8 against 1.6-1.9 at 300, because the entry blocks are still allocated one by one.

The slot directory costs more. Hits take 0.3-0.4 ns more at 300 integer keys, 4.7-5.0 against 4.0-4.3 at 56,000 and 30-33 against 25 at 3,600,000; string hits 2-5% more. A slot block holds 512 slots, so the directory has a pointer per 512 slots (about 16,000 at 3,600,000 keys, 128-256 KiB), which fits in L2 but adds a dependent load before the probe.

Growing is slower with `block slots` beyond 300 keys: 23-24 ns per key against 16-18 at 56,000 integer keys, 61-68 against 47 at 3,600,000, and 144-172 against 87-89 with 3,600,000 string keys. Each split re-hashes its keys from the entries, one random entry load per key, while the doubling table reads the entries in order. Whether keeping more hash bits in the slot, so a split needs no entry, would remove that was not checked. With 300 keys `block slots` grows fastest on MSVC (2.0 ns against 3.4, and 3.8 against 6.8 with string keys) and with string keys on clang (5.1 against 7.5), since its first blocks hold all 300 keys and nothing grows.
