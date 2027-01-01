# mem_set: setting a size known at run time

`speed.cpp` times `styx::mem::set( dst, value, n )` and `set_stream` against the C runtime's memset and one `rep stosb`, from 16 bytes to 100 MiB. The CPU is an AMD Ryzen 9 9950X3D (Zen 5), pinned to the cores without the V-cache, 2027-01-01. Each number is the faster of two runs.

```sh
python build.py explore mem-set-speed
python build.py explore mem-set-speed -Dcompiler=msvc
```

`mem::set` is built as the run-time `mem::copy` is ([mem_copy](../mem_copy/README.md)): four overlapping blocks per factor of 4 in n below 256 bytes, one masked store below 64 bytes at v4, and aligned registers four per loop from 256 bytes.

## Lengths that vary

Each call takes the next of 65,536 lengths drawn evenly from the range, 13 bytes past a 64-byte boundary. ns per call, memset → `mem::set`, lower is better:

| bytes | clang v2 | clang v3 | clang v4 | MSVC v2 | MSVC v3 | MSVC v4 |
|---|---:|---:|---:|---:|---:|---:|
| 0-8 | 3.87 → 3.83 | 3.86 → 3.78 | 3.88 → 0.92 | 6.76 → 3.52 | 7.15 → 3.64 | 6.77 → 0.93 |
| 0-16 | 4.79 → 2.79 | 4.77 → 2.91 | 5.22 → 1.02 | 6.80 → 2.67 | 6.99 → 2.63 | 6.81 → 1.28 |
| 6-20 | 3.56 → 2.85 | 3.52 → 2.83 | 3.74 → 0.92 | 6.46 → 2.77 | 6.48 → 2.59 | 6.37 → 0.92 |
| 16-64 | 3.09 → 1.40 | 3.05 → 1.40 | 3.07 → 1.35 | 5.74 → 1.57 | 5.73 → 1.55 | 5.64 → 1.04 |
| 0-63 | 3.82 → 1.98 | 3.93 → 1.98 | 4.08 → 0.92 | 4.51 → 1.37 | 4.75 → 1.70 | 4.55 → 1.28 |
| 0-128 | 4.11 → 4.14 | 4.16 → 4.13 | 4.35 → 3.51 | 7.18 → 3.86 | 7.30 → 3.74 | 7.14 → 3.25 |
| 0-255 | 6.72 → 2.92 | 6.70 → 2.71 | 6.84 → 2.41 | 8.03 → 2.52 | 8.16 → 2.28 | 8.01 → 2.04 |

## Lengths that repeat

The same length each time, 13 bytes past a 64-byte boundary. ns per call, memset → `mem::set`, lower is better:

| size | clang v2 | clang v3 | clang v4 | MSVC v2 | MSVC v3 | MSVC v4 |
|---|---:|---:|---:|---:|---:|---:|
| 16 B | 1.26 → 1.29 | 1.23 → 1.29 | 1.23 → 1.11 | 0.92 → 1.10 | 1.07 → 1.10 | 0.90 → 0.92 |
| 64 B | 1.18 → 2.12 | 1.29 → 1.38 | 1.30 → 1.29 | 1.66 → 1.29 | 1.84 → 0.92 | 1.68 → 0.92 |
| 256 B | 1.60 → 2.18 | 1.61 → 1.83 | 1.84 → 1.64 | 1.84 → 1.46 | 1.92 → 1.62 | 1.89 → 1.09 |
| 512 B | 2.07 → 3.39 | 2.25 → 2.19 | 2.03 → 2.19 | 2.04 → 2.00 | 2.02 → 2.33 | 2.00 → 1.82 |
| 1 KiB | 3.51 → 6.32 | 3.48 → 3.39 | 3.47 → 3.48 | 3.18 → 3.45 | 3.18 → 3.29 | 3.18 → 3.27 |
| 4 KiB | 16.13 → 27.75 | 16.24 → 16.00 | 16.15 → 16.05 | 16.96 → 17.04 | 17.36 → 16.89 | 17.26 → 15.70 |
| 16 KiB | 50.63 → 96.29 | 50.54 → 50.39 | 50.59 → 50.10 | 51.66 → 63.62 | 51.95 → 62.65 | 51.71 → 50.10 |
| 1 MiB | 4,872 → 5,969 | 4,484 → 4,619 | 4,634 → 4,662 | 4,603 → 5,125 | 5,831 → 5,412 | 4,331 → 4,512 |
| 16 MiB | 113,700 → 117,925 | 109,125 → 108,250 | 102,800 → 114,550 | 229,100 → 111,675 | 223,900 → 110,475 | 227,500 → 100,775 |
| 100 MiB | 3,066,225 → 2,899,675 | 3,013,275 → 2,781,850 | 3,070,800 → 3,077,225 | 1,449,975 → 2,863,450 | 1,437,925 → 3,158,750 | 1,427,800 → 2,984,100 |

## Past the cache

`mem::set_stream` uses non-temporal stores. A plain store first reads the line it writes to from memory, and the line is written back later; a non-temporal one skips the read. µs per call at v4, lower is better, 13 bytes past a 64-byte boundary; the cores used have 32 MiB of L3:

| size | memset, clang | memset, MSVC | `mem::set` | `mem::set_stream` |
|---|---:|---:|---:|---:|
| 1 MiB | 4.7 | 4.7 | 4.6 | 14.1 |
| 16 MiB | 139.1 | 224.5 | 149.4 | 228.0 |
| 32 MiB | 470.8 | 449.1 | 480.4 | 457.2 |
| 48 MiB | 899.5 | 720.4 | 989.3 | 685.6 |
| 64 MiB | 1,562.5 | 915.5 | 1,560.8 | 906.0 |
| 100 MiB | 2,898.8 | 1,424.1 | 2,969.7 | 1,441.7 |

It pays from 48 MiB, by 1.4 times there and 2 times at 100 MiB, and costs 1.5 to 3 times as much while the memory would still have fit. So the caller picks, as with `copy_stream`.

## Where memset stays ahead

At v2 with clang from 64 bytes, by up to two times until the memory no longer fits the closest caches. Its memset uses wider registers than the 16 bytes that styx's v2 code may use; `mem::copy` has the same gap. MSVC's is ahead by up to a quarter, around 16 KiB.

Beyond the last-level cache with MSVC, whose memset bypasses the cache by itself from a few MiB. That suits 100 MiB but makes 16 MiB, which would still have fit, about twice as slow. `mem::set` doesn't choose it, as which sizes those are depends on the machine; use `set_stream`.

`rep stosb` takes a flat 1.5 ns up to about 128 bytes on this CPU, and 7 to 8 ns from 256. It isn't used: other CPUs are much slower with short ones.
