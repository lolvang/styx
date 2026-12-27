# Exploration: ways to fill an arena with data

What it costs to put data into an arena, counting the writes, not only the push: copying an
existing array in, or computing each element, for a small and a large element type, in cache
and beyond it. `explorations/arena_push` times the push itself (each push writes one computed
32-byte object, in L2); this one asks which way of filling is fastest.

## Files

- `speed.cpp` times each method filling n elements of `particle` (a plain 32-byte struct) and
  `mat4` (128 bytes, styx's own type), with n chosen so the array is 256 KiB (in L2) or
  8 MiB (in L3) or 256 MiB (well beyond the L3 cache, so memory bandwidth limits it).

  Copy, from a source array of n elements:
  - `push_array_copy`: typed arena, `push_array( src, n )`, one push that copy-constructs each
    element.
  - `push_each_copy`: typed arena, `push( src[i] )` n times.
  - `array_then_assign`: typed arena, `push_array( n )`, then `dst[i] = src[i]`.
  - `untyped_copy`: untyped arena, `push_array( src, n )`.
  - `uninit_copy`: untyped arena, `push_bytes`, then `std::uninitialized_copy`.
  - `bytes_memcpy`: untyped arena, `push_bytes`, then `memcpy`. Copies bytes without
    constructing objects, so formally only for trivially copyable types; a reference.
  - `vector_assign`: a reused `std::vector`, `assign( src, src + n )`.
  - `raw_memcpy`: the floor, `memcpy` into a plain array.

  Generate, each element computed in the loop (`make( i )`):
  - `push_each_make`: typed arena, `push( make( i ) )` n times.
  - `array_then_write`: typed arena, `push_array( n )`, then `dst[i] = make( i )`.
  - `zeroed_then_write`: the same with `push_array_zeroed( n )`.
  - `untyped_each_make`: untyped arena, `push( make( i ) )` n times.
  - `vector_push_back`: a reused `std::vector`, `clear`, then `push_back` n times.
  - `raw_write`: the floor, `dst[i] = make( i )` into a plain array.

  All arenas and the plain array share one destination buffer (typed and untyped buffer arenas
  over it), so every method writes the same memory; the vector has its own. A sample is enough
  fills to write at least 8 MiB (Windows' clock ticks every 100 ns, longer than one 256 KiB
  fill), the time is the fastest of the samples, and the whole set runs twice.

## Running

```sh
python build.py explore arena-fill-speed
```

```bat
python build.py explore arena-fill-speed -Dcompiler=msvc
```

Both build it in release. The large arrays need about 800 MB of memory.

## What it showed (2026-12-06)

The tables below are from before the change at the end of this section, when
`push_array( src, n )` copied with a loop for every type. Ryzen 9 9950X3D (Zen 5), level v4. ns per element, the better of the two runs, lower is better;
clang / MSVC. GB/s in the text is bytes written per ns (reads not counted), higher is better.

**In L2 (256 KiB):**

| method | particle (32 B) | mat4 (128 B) |
|---|---:|---:|
| push_array_copy | 0.195 / 0.210 | 0.749 / 0.775 |
| push_each_copy | 0.475 / 0.486 | 0.963 / 1.108 |
| array_then_assign | 0.285 / 0.293 | 0.783 / 0.793 |
| untyped_copy | 0.195 / 0.206 | 0.755 / 0.780 |
| uninit_copy | 0.195 / 0.196 | 0.760 / 0.778 |
| bytes_memcpy | 0.189 / 0.196 | 0.757 / 0.772 |
| vector_assign | 0.198 / 0.203 | 0.761 / 0.771 |
| raw_memcpy | 0.189 / 0.195 | 0.761 / 0.764 |
| push_each_make | 0.736 / 0.655 | 0.749 / 1.004 |
| array_then_write | 0.462 / 0.551 | 0.577 / 0.508 |
| zeroed_then_write | 0.569 / 0.673 | 0.987 / 0.977 |
| untyped_each_make | 0.734 / 0.708 | 0.697 / 1.033 |
| vector_push_back | 3.458 / 0.660 | 1.332 / 0.792 |
| raw_write | 0.450 / 0.554 | 0.560 / 0.639 |

**Beyond L3 (256 MiB):**

| method | particle (32 B) | mat4 (128 B) |
|---|---:|---:|
| push_array_copy | 1.717 / 1.620 | 6.458 / 6.201 |
| push_each_copy | 1.619 / 1.653 | 6.502 / 6.300 |
| array_then_assign | 1.599 / 1.609 | 6.359 / 6.491 |
| untyped_copy | 1.708 / 1.618 | 6.430 / 6.231 |
| uninit_copy | 1.568 / 1.190 | 6.709 / 4.863 |
| bytes_memcpy | 1.569 / 1.190 | 6.588 / 4.746 |
| vector_assign | 1.638 / 1.216 | 6.406 / 6.377 |
| raw_memcpy | 1.549 / 1.198 | 6.451 / 4.764 |
| push_each_make | 1.255 / 1.271 | 5.623 / 4.613 |
| array_then_write | 1.260 / 1.276 | 4.953 / 4.245 |
| zeroed_then_write | 2.328 / 1.681 | 9.538 / 6.242 |
| untyped_each_make | 1.257 / 1.262 | 5.739 / 5.417 |
| vector_push_back | 3.374 / 1.286 | 5.244 / 4.676 |
| raw_write | 1.244 / 1.272 | 5.457 / 5.323 |

Beyond L3 the runs differ more: the MSVC mat4 generate rows moved up to 1.3 ns between the
two runs, the other mat4 rows up to 0.4, the particle rows up to 0.15.

### Copying an existing array

In cache, `push_array( src, n )` copies as fast as `memcpy`: about 165-170 GB/s on both
compilers and both types, typed or untyped. The compilers turn its copy-construct loop into the
same wide moves. Pushing element by element (`push_each_copy`) costs 1.3-2.4× as much, since
every push goes through the position in memory (see `explorations/arena_push`).
`push_array( n )` followed by an assignment loop sits in between for the small struct.

Beyond the cache every method is limited by memory, about 20 GB/s written, except MSVC's
`memcpy` (and `std::uninitialized_copy`, which calls it for types with a trivial copy
constructor): 26-27 GB/s, 25-30% faster than the arena's copy loop. It most likely writes large
blocks with non-temporal stores, which skip reading the destination into the cache first; not
checked in the asm. clang's (zig's) `memcpy` doesn't here.

So `push_array( src, n )` now calls `memcpy` itself for types with a trivial copy constructor,
as `std::uninitialized_copy` does (`helpers::place_copies`); other types keep the loop, one
copy constructor per element. styx's types all have trivial copy constructors. After the
change, ns per element, lower is better, the better of two runs:

| method, size | clang before → after | MSVC before → after | MSVC `raw_memcpy`, same run |
|---|---:|---:|---:|
| `push_array_copy`, particle in L2 | 0.195 → 0.190 | 0.210 → 0.186 | 0.188 |
| `push_array_copy`, mat4 in L2 | 0.749 → 0.757 | 0.775 → 0.746 | 0.757 |
| `push_array_copy`, particle beyond L3 | 1.717 → 1.765 | 1.620 → 1.247 | 1.289 |
| `push_array_copy`, mat4 beyond L3 | 6.458 → 7.311 | 6.201 → 5.258 | 5.310 |

On MSVC the arena copy now runs as fast as `memcpy` everywhere, 23-25% faster than before
beyond the cache. On clang the same code as before comes out of both forms; its beyond-L3 rows
were slower for every method in the second run (`raw_memcpy` 1.549 → 1.667 and 6.451 → 7.610
too), so that is the machine, not the change.

### mem::copy instead of memcpy (2026-12-10)

For the std-free goal, `push_array( src, n )` copies trivially copyable types with `mem::copy` since 2026-12-10, and the 8 MiB size (in L3) was added. ns per particle (32 bytes), the better of two runs, lower is better, memcpy → mem::copy:

| size | clang | MSVC |
|---|---:|---:|
| 256 KiB (L2) | 0.190 → 0.188 | 0.188 → 0.188 |
| 8 MiB (L3) | 0.415 → 0.389 | 1.051 → 0.389 |
| 256 MiB (memory) | 1.739 → 1.782 | 1.345 → 1.644 |

MSVC's memcpy switches to non-temporal stores already at 8 MiB, which fits this CPU's L3, so there `mem::copy` is 2.7x faster; beyond the L3 the same stores make memcpy about 20% faster. clang's results are within noise. mat4 isn't trivially copyable (its copy constructor is styx's own since 2026-12-08), so it still takes the element loop, with the same times as before.

### Computing each element

In cache, one `push_array( n )` and a plain write loop beat a push per element: clang particle
0.74 → 0.46 ns, MSVC mat4 1.00 → 0.51. It matches the plain array (`raw_write`): the loop has no
position to carry from one element to the next. Beyond the cache it doesn't matter: every
method writes about 25 GB/s.

`push_array_zeroed` before writing every element is pure waste: it writes the memory twice,
1.3-1.9× the time beyond the cache. Zero only what the code doesn't overwrite.

The untyped `push( value )` costs the same as the typed one.

### std::vector

`vector_assign` copies as fast as `memcpy`. `push_back` is the known libc++ case (see
`explorations/arena_push`): with clang 3.4 ns per particle in cache, against 0.66 on MSVC, which
matches an arena push.

### Takeaways

- To fill an arena from an existing array, use `push_array( src, n )`: as fast as `memcpy`, in
  cache and beyond it (it is `memcpy` for types with a trivial copy constructor).
- To compute many elements, push the whole array once and write it in a loop, rather than
  pushing one element at a time.
- Don't zero memory that is about to be overwritten.
- Large copies on MSVC: `memcpy` writes 25-30% faster than a copy loop, which is why
  `push_array( src, n )` uses it.
