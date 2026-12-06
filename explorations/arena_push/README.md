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
  - `fixed_cold`, `growing_cold`: a new arena every frame, so each frame pays the reserve, the
    commit, the page faults of first touch and the release.

  A time is the fastest of 300 frames; the whole set runs twice, so a time that moves between
  runs shows up as such.

## Running

```sh
zig build arena-push-speed
```

```bat
python build.py arena-push-speed
```

Both build it in release, like every program.

## What it showed (2026-12-06)

ns per object (lower is better), fastest frame of 300, run 1 / run 2 where they differ. The
typed rows have two columns: before and after the typed fast path (below); the other rows are
from the run after it:

| method | clang (zig) before | clang after | MSVC before | MSVC after |
|---|---:|---:|---:|---:|
| typed_fixed | 0.79 | 0.55 | 0.92 | 0.62 |
| typed_growing | 0.81 | 0.55 | 0.93 | 0.62 |
| typed_ref | 0.82 | 0.57 | 0.94 | 0.66 |
| untyped_fixed | | 0.83 | | 0.93 |
| raw_bump | | 0.55 | | 0.65 |
| vector_reused | | 3.37 | | 0.65 |
| vector_reserved | | 3.17 | | 0.71 |
| vector_fresh | | 15.1 / 3.67 | | 14.0 / 1.32 |
| new_delete | | 32.2 / 18.9 | | 19.9 |
| malloc_free | | 18.8 | | 18.7 |
| fixed_cold | | 5.3-5.6 | | 5.5 |
| growing_cold | | 5.4 | | 5.3-5.4 |

- A warm typed arena push costs 0.55 ns (clang) / 0.62 ns (MSVC), the same as the hand-written
  bump pointer: 30× cheaper than `new`/`delete` or `malloc`/`free` per object. The arena kinds
  and the `typed_arena_ref` cost the same. An untyped push costs 0.3 ns more (the alignment
  step, below).
- A cold arena (made and released every frame) costs about 5 ns per object, almost all of it the
  page faults of first touch. Still 4× cheaper than `malloc`; keep arenas alive across frames.
- Before the fast path, the typed arenas were 0.25-0.3 ns above `raw_bump` on both compilers:
  every push rounded the position up to the alignment (`aligned_pos`). A typed arena doesn't
  need that: its data starts aligned to `T` and every push is a whole number of elements, so the
  next push always starts at the position. The typed pushes now use `push_packed` /
  `try_push_packed` (`src/memory/helpers/typed_arena_helpers.inl`), which only check the fit
  and fall back to the untyped slow path, and the gap is gone. Untyped pushes keep the
  alignment step, since their sizes and alignments vary.
- A reused or reserved `std::vector` on MSVC matches `raw_bump`. With clang (libc++ from zig) it
  is 4× slower than on MSVC; the cause is not known yet (libc++'s hardening checks are a
  suspect).
- `vector_fresh` and `new_delete` change between runs: the heap is warmer the second time.
