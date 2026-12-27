# Exploration: the cost of memory statistics on an arena's push

Before styx keeps memory statistics (bytes in use, committed and reserved, their peaks), this
measures what counting would cost on the one path that must stay cheap: the push.

## Files

- `cost.cpp` copies the typed push as styx builds it (`helpers::push_packed`: a fit check,
  `pos += size`, the slow path out of line) onto a plain state, and adds one way of counting per
  method:
  - `none`: the push as it is.
  - `relaxed_pos`: no counting, but `pos` written with a relaxed atomic store (compiler
    intrinsics), so a tracker on another thread may poll it.
  - `high_water`: a per-arena high-water mark of `pos`, updated on every push.
  - `global_plain`: a program-wide in-use counter, a plain global `+= size` on every push.
  - `thread_local`: the same counter as a `thread_local` (no atomics; summed over threads when
    reported).
  - `atomic_relaxed`: the same counter as `std::atomic`, `fetch_add( relaxed )` on every push.
  - `atomic_store`: `std::atomic` with one writer: a relaxed load, an add and a relaxed store, no
    lock.

  Each runs on a state in a global, as a `typed_fixed_arena` held as a global, and through a
  pointer in an out-of-line function, as a `typed_arena_ref` passed down. Frames as in
  `../arena_push`: N = 10000 32-byte objects, fastest of 300 frames, the set run twice.

## Running

```sh
python build.py explore arena-stats-cost
```

```bat
python build.py explore arena-stats-cost -Dcompiler=msvc
```

## What it showed (2026-12-06)

ns per push (lower is better), run 1 / run 2. `relaxed_pos` was added in a second build, whose
other rows matched these within clang's layout noise (its pointer column moves by up to 0.15 ns
from build to build, e.g. `none` 0.55 → 0.71-0.74):

| counting | clang, global | clang, pointer | MSVC, global | MSVC, pointer |
|---|---:|---:|---:|---:|
| none | 0.19 / 0.18 | 0.54 / 0.55 | 0.62 / 0.65 | 0.71 / 0.74 |
| relaxed_pos | 0.54 / 0.55 | 0.55 / 0.55 | 0.65 / 0.65 | 0.65 / 0.65 |
| high_water | 0.19 / 0.18 | 0.63 / 0.64 | 0.65 / 0.66 | 0.75 / 0.75 |
| global_plain | 0.18 / 0.18 | 0.65 / 0.64 | 0.75 / 0.75 | 0.75 / 0.75 |
| thread_local | 0.18 / 0.18 | 0.73 / 0.73 | 0.79 / 0.78 | 0.79 / 0.79 |
| atomic_relaxed | 4.09 / 4.09 | 4.04 / 4.04 | 4.29 / 4.37 | 4.29 / 4.39 |
| atomic_store | 0.61 / 0.62 | 0.62 / 0.64 | 0.71 / 0.74 | 0.73 / 0.74 |

- clang's global column is not what styx gets. With the state in a global, clang proves that the
  object stores can't touch it, keeps `pos` in a register and vectorises the loop. The library's
  `typed_fixed` in `../arena_push` costs 0.55 ns, so the pointer column is the realistic one.
- A locked atomic add (`fetch_add`, `lock xadd`) costs about 4 ns per push, 7× the push itself
  and a fifth of `malloc`. A thread-safe program-wide counter updated on every push is out.
- Every other way of counting costs 0.02-0.2 ns per push (3-35 %): one more load, add and store
  next to the position's own. Acceptable behind an opt-in switch, but not free, and only correct
  when one thread updates the counter (a plain or relaxed-store counter shared by threads loses
  updates).
- A per-arena high-water mark costs nothing if it isn't kept on the push: `pos` only grows
  between rewinds, so updating the mark when the arena rewinds (`reset`, `rewind_to`) and taking
  `max( mark, pos )` when asked gives the exact mark.
- Writing `pos` with a relaxed atomic store costs nothing on the realistic path: 0.55 ns on
  clang and 0.65 on MSVC, as the library's push today. On x86-64 a relaxed store is a plain
  `mov`; it only stops clang keeping `pos` in a register in the global loop, which the library
  doesn't get anyway.

So statistics come from polling, not counting: a tracker the user registers arenas with reads
each arena's `pos`, committed and reserved bytes and its high-water mark (kept at rewind) when
asked, with relaxed atomic loads; the arenas write those fields with relaxed stores. The push
costs the same as without statistics, and the per-arena numbers are exact; only a program-wide
peak between two polls is missed.
