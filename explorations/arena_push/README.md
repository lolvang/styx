# Exploration: arena pushes against new, malloc and std::vector

What a push onto a styx arena costs next to the usual ways to get memory for many small objects
that all die together (a frame's particles, one step of an algorithm).

## Files

- `speed.cpp` times frames: each frame makes N = 10000 32-byte `particle` objects, reads the last
  one and frees them all. The methods:
  - `typed_fixed`: `typed_fixed_arena<particle>`, `push( value )` N times, then `reset`.
  - `typed_growing`: `typed_growing_arena<particle>`, its pages committed by earlier frames.
  - `typed_ref`: the same pushes through a `typed_arena_ref`, in a function kept out of line.
  - `untyped_fixed`: `fixed_arena`, `push_bytes` and placement new.
  - `vector_reused`: one `std::vector`, `push_back` N times, then `clear` (it keeps its capacity).
  - `vector_fresh`: a new `std::vector` each frame, growing by `push_back`.
  - `vector_reserved`: a new `std::vector` each frame, `reserve( N )` first.
  - `new_delete`: `new particle` N times, then `delete` each.
  - `malloc_free`: `malloc` N times, then `free` each.
  - `raw_bump`: the floor, a hand-written bump pointer over a plain array (a bounds check, no
    alignment step).
  - `raw_align_base`, `raw_align_nobase`: a hand-written untyped push with the alignment step,
    relative to the data's address (as the arenas did) and on the position alone.
  - `fixed_cold`, `growing_cold`: a new arena every frame, so each frame pays the reserve, the
    commit, the page faults of first touch and the release.

  A time is the fastest of 300 frames; the whole set runs twice, so a time that moves between
  runs shows up as such.

## Running

```sh
python build.py explore arena-push-speed
```

```bat
python build.py explore arena-push-speed -Dcompiler=msvc
```

Both build it in release, like every program.

## What it showed (2026-12-06)

ns per object (lower is better), fastest frame of 300, run 1 / run 2 where they differ. Three
states of the library: the first version, after the typed fast path, and after the untyped
alignment step was shortened (both below); the other rows are from the last run:

| method | clang first | typed path | untyped step | MSVC first | typed path | untyped step |
|---|---:|---:|---:|---:|---:|---:|
| typed_fixed | 0.79 | 0.55 | 0.55 | 0.92 | 0.62 | 0.64 |
| typed_growing | 0.81 | 0.55 | 0.55 | 0.93 | 0.62 | 0.63 |
| typed_ref | 0.82 | 0.57 | 0.73 | 0.94 | 0.66 | 0.65 |
| untyped_fixed | 0.81 | 0.83 | 0.73 | 0.93 | 0.93 | 0.74 |
| raw_bump | | | 0.56 | | | 0.65 |
| raw_align_base | | | 0.74 | | | 0.92 |
| raw_align_nobase | | | 0.73 | | | 0.66 |
| vector_reused | | | 3.37 | | | 0.67 |
| vector_reserved | | | 3.17 | | | 0.64 |
| vector_fresh | | | 14.9 / 3.65 | | | 14.1 / 1.37 |
| new_delete | | | 30.8 / 18.9 | | | 19.4 |
| malloc_free | | | 18.5-19.0 | | | 18.3-18.9 |
| fixed_cold | | | 4.7-4.9 | | | 5.5-5.6 |
| growing_cold | | | 4.5-4.7 | | | 5.0-5.7 |

- A warm typed arena push costs 0.55 ns (clang) / 0.64 ns (MSVC), the same as the hand-written
  bump pointer: 30× cheaper than `new`/`delete` or `malloc`/`free` per object. An untyped push
  costs 0.73 ns on both.
- A cold arena (made and released every frame) costs about 5 ns per object, almost all of it the
  page faults of first touch. Still 4× cheaper than `malloc`; keep arenas alive across frames.

### The typed fast path

The first typed arenas were 0.25-0.3 ns above `raw_bump`: every push rounded the position up
to the alignment (`aligned_pos`). A typed arena doesn't need that: its data starts aligned to `T`
and every push is a whole number of elements, so the next push always starts at the position.
The typed pushes use `push_packed` / `try_push_packed`
(`src/memory/helpers/typed_arena_helpers.inl`), which only check the fit and fall back to the
untyped slow path.

### The untyped alignment step

The pushes of one frame form a chain: each needs the previous push's position. The arenas
aligned the address, `( ( data + pos + mask ) & ~mask ) - data`, then added the size: five
operations from one position to the next. Aligning the position alone, `( pos + mask ) & ~mask`,
is three, and is enough when the data is aligned at least as much as the push. The raw rows
show the difference on MSVC (0.92 → 0.66 ns); clang lands at 0.73 either way in this build,
though an earlier build of the same source had `raw_align_nobase` at 0.60.

What the library does now (`src/memory/helpers/arena_helpers.inl`):

- `arena_state::data_align` holds the largest power of two the data is a multiple of: a page
  or more for the OS arenas, and for a buffer arena whatever the caller's pointer happens to be.
  A push aligned to at most that aligns the position alone; a larger one calls the old
  address-relative form, kept out of line. Nothing changes for callers: a buffer arena still
  starts at the caller's pointer.
- Rewriting the address form branch-free (`r = data & mask`, then `( ( pos + ( r + mask ) ) &
  ~mask ) - r`) didn't help: both compilers re-associate it back to five operations.
- With the branch inline, MSVC kept the speed but clang laid the push out with two taken jumps
  each (one around the alignment, one around the slow path) and gained nothing.
  `STYX_MEM_LIKELY` (`__builtin_expect`; nothing on MSVC, which lays it out well) on the fit
  and the alignment check makes the push straight-line code.
- The typed `push` forms no longer test the pointer for null before constructing (`place`
  instead of `construct`): a push never returns null, but the test on `data + pos` made clang
  branch around the stores. `push_fail` is `[[noreturn]]`.

So `untyped_fixed` went 0.83 → 0.73 ns on clang and 0.93 → 0.74 on MSVC.

### What is left: the position goes through memory

The compiler stores the position after every push and loads it again for the next, because the
object stores in between might alias the arena's state (they go through a pointer it can't see
the target of). That store-to-load round trip is now most of a push's cost. clang's
`typed_ref` (0.73) and `typed_fixed` (0.55) are the same instructions, differing only in
addressing the state through a register or a global, so how fast the CPU forwards the store
decides it. `__restrict` can't help: it scopes to one function, and the stores are in the caller.
Code that makes many objects at once avoids the chain with one `push_array( n )` and a plain
loop over the result.

### std::vector

A reused or reserved `std::vector` on MSVC matches `raw_bump`. With clang (libc++ from zig) it
is 5× slower; the cause is not known yet (libc++'s hardening checks are a suspect).
`vector_fresh` and `new_delete` change between runs: the heap is warmer the second time.
