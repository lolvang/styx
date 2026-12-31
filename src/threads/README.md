# Threads: a pool and jobs

`styx::thr` hands out work to other threads: loops cut into pieces, and jobs that are started now
and waited for later, as promises in TypeScript. Nothing in it needs C++20 coroutines.

Include `src/threads/threads.h` or the single header `single_headers/styx_threads.h`. The layer
builds on [types](../README.md#types), [base](../README.md#base), [os](../os/README.md),
[memory](../memory/README.md) and [collections](../collections/README.md). With gcc or clang on
Linux, compile with `-pthread`.

```cpp
#include "styx_threads.h"
#include <cstdio>

using namespace styx;

struct range {
  uint32 from, to;
};

uint64 sum_of( const range &r, thr::worker & ) {
  uint64 sum = 0;
  for( uint32 i = r.from; i < r.to; ++i ) {
    sum += i;
  }
  return sum;
}

int main() {
  mem::growing_arena arena( 1 << 20, 1 << 20, usize( 1 ) << 30 );
  thr::pool          p( arena );     // a thread per CPU, with this one
  thr::worker       &me = p.outside; // this thread

  // one job, while this thread does something else
  thr::job<uint64> j = thr::start( me, sum_of, { 0, 1000 }, arena );
  uint64           s = thr::wait( me, j );

  // many at once, with the results in order
  const range              parts[2] = { { 0, 500 }, { 500, 1000 } };
  const col::slice<uint64> r        = thr::run_all( me, sum_of, { parts, 2 }, arena );
  printf( "%llu %llu\n", s, r[0] + r[1] ); // 499500 499500
}
```

## Jobs

A job is a function from an argument struct to a result. It is also given the thread it runs on:

```cpp
cell_data load_cell( const load_args &a, thr::worker &me );
```

| Call | What it does |
|---|---|
| `start` | starts one job and goes on |
| `start_all` | starts one for each argument in a slice and goes on |
| `wait` | waits for one of these, and gives the result or the results |
| `wait_all` | waits for any number, of any kinds |
| `is_done` | tells whether `wait` would return at once |
| `run_all` | `start_all` and `wait` in one, a little cheaper |
| `both` | calls a function with two arguments, for work that splits itself |

Every call says which thread asks: `pool::outside` for the one that made the pool, and the `me` it
was given for a job. A job may start others and wait for them.

Results lie in the arena given to `start`. It must stay as it is until the job was waited for, and
every job must be waited for, by the thread that started it.

**Waiting helps.** Whoever waits does what nobody has begun with of what it waits for, and the jobs
that the thread at work on it has started for that. It does nothing else, so it can't get stuck in
something unrelated, and nothing depends on a thread that sleeps.

**There is a limit.** Each thread can have 64 single jobs under way that no thread was free for when
they were started, and the pool 32 calls of `start_all` and `run_all`. Beyond that, `start` does the
job itself before it returns. To load a hundred files, use one `start_all`.

### Work that splits itself

For a sort, or a walk down a tree, `both` calls a function with two arguments, and gives both
results. The function calls it again for its own halves:

```cpp
uint64 sum_of( const range &r, thr::worker &me ) {
  if( r.to - r.from <= 100 ) {
    return sum_alone( r );
  }
  const uint32           m = ( r.from + r.to ) / 2;
  const thr::two<uint64> s = thr::both( me, sum_of, { r.from, m }, { m, r.to } );
  return s.a + s.b;
}
```

It needs no arena, and costs a few ns when no other thread is without work: the second half stays
with its thread until another one asks.

The thread notices that at its next `both`. So it is the wrong call for two long jobs that don't
split further: use `start` for one of them.

### Memory that a job will read

`start_all` and `run_all` can take a function that asks for the memory of a job a few places ahead:

```cpp
void fetch_shapes( const contact_args &a ) {
  thr::fetch( a.a, sizeof( shape ) );
  thr::fetch( a.b, sizeof( shape ) );
}

thr::run_all( me, find_contact, arguments, arena, 0, fetch_shapes );
```

This made 200,000 contacts 9 to 13 % faster when their shapes lay spread out in memory. For arrays
in order, or tiny jobs, it makes things slower.

## Loops

`run_pieces` is the loop below the jobs. It calls a function for ranges of indices, and copies up
to 32 bytes of data to each thread:

```cpp
void move( void *data, uint32 from, uint32 to, thr::worker &me );

thr::run_pieces( me, move, bodies, count, grain );
```

The grain is how many indices a thread takes at a time. For a short loop with even work,
`count / p.threads` is best: one piece each. For uneven work, or from about 10 us, let there be
several pieces per thread; 0 gives some 8 each.

## The threads

```cpp
struct pool_options {
  uint32       threads;      // with the one that made the pool; 0: one per CPU. At most 64
  fp64         spin;         // s that a thread without work keeps looking before it sleeps: 50 us
  os::priority level;        // of the pool's own threads
  uint32       jobs_ahead;   // how far ahead to call a job's fetch function: 4
  usize        scratch_room; // bytes each thread's scratch may grow to: 1 GiB
  bool         own_cores;    // ties each thread to a core of its own: false
};
```

Each thread has an arena for temporary data, `me.scratch`, that is put back after every job.

Different kinds of work can have a pool each. Loading files gets one with low priority, so that it
gives way to the simulation's. With normal priority the threads keep what they start with: on Linux
that of the thread that made the pool.

### A core for each thread

Most cores run two threads at once, each then slower than alone. With 8 threads on 8 such cores,
Windows puts two on one core at times though another core has nothing to do. `own_cores` ties each
thread to a core, and lets the OS choose between the core's two CPUs:

```cpp
thr::pool_options o;
o.threads   = os::core_count();
o.own_cores = true;
thr::pool p( arena, o );
```

| a physics step, 8 threads on 8 cores | as they come | own cores | speedup |
|---|---:|---:|---:|
| alone | 3.98 | 3.10 | 1.28 |
| beside 1 busy thread | 3.90 | 3.32 | 1.18 |
| beside 4 | 3.92 | 3.44 | 1.14 |

Legend: ms per step, lower is better; speedup above 1 = faster. Means over the pyramid of 4,900
boxes in [`physics-scenes`](../../benchmarks/simulation/README.md), two runs each, on Windows with a
game open on the other half. The longest steps were 11 to 12 ms as they come, and with own cores 8
to 9 alone, but up to 21 beside others.

It is off unless asked for, as it changes what the caller's thread may do:

- The thread that makes the pool is tied too, until the pool ends. Without that most of the gain is
  lost.
- Use it for one pool at a time, as each begins at the first core.
- On Linux, threads that the tied one starts meanwhile are tied with it: make other pools first.
- With more threads than cores there is nothing to gain. On macOS it does nothing.

### Keeping them awake

A thread without work sleeps after 50 us, and the next loop then has to do without it for some 20
us. Before a part of the program with many small jobs, wake the threads and keep them looking:

```cpp
thr::keep_awake( p, true );
// many small jobs
thr::keep_awake( p, false );
```

The call takes 1.7 us and the threads are awake after about 20. They use their CPUs fully until the
second call. The calls can be nested: the threads may sleep when each has had its second one.

Leave some CPUs free when you do this. With 16 threads kept awake on 16 CPUs, Windows now and then
stopped one of them for 10 ms or more, and all that waited for it stood still. That made the worst
physics step in [`scenes`](../../explorations/scenes/README.md) 4 to 15 times as long. With 12
threads kept awake, or with 16 that may sleep, it never happened.

## What it costs

| | 2 threads | 4 | 8 | 16 |
|---|---:|---:|---:|---:|
| a loop with an empty piece per thread | 0.08 | 0.15 | 0.22 | 0.32 |

Legend: us, lower is better. Clang, Ryzen 9 9950X3D, on one half of it (8 cores with 16 threads),
as all numbers here.

| the loop alone, us | 8 threads | 16 |
|---:|---:|---:|
| 1 | 1.6 | 1.5 |
| 2 | 2.3 | 2.4 |
| 5 | 4.0 | 4.8 |
| 20 | 5.7 | 9.2 |
| 20, 4 pieces per thread | 6.4 | 10 |
| 100, 4 pieces per thread | 7.7 | 15 |

Legend: speedup = time without the pool / with it, above 1 = faster. Even loops with the threads
kept awake, one piece per thread unless it says otherwise.

| each job, ns | alone | 2 threads | 16 threads |
|---:|---:|---:|---:|
| 100 | 180 | 184 | 186 |
| 200 | 390 | 283 | 270 to 340 |
| 500 | 1,000 | 587 | 580 |

Legend: ns until both are done when the caller starts one job and does another as long itself;
lower is better. "Alone" is the caller doing both. So handing over a job pays from about 0.1 us.

| each leaf, ns | alone | `start`: 4 threads | 16 | `both`: 4 threads | 16 |
|---:|---:|---:|---:|---:|---:|
| 0 | 3 | 7.5 | 3.6 | 3.3 | 1.8 |
| 30 | 19 | 13 | 4.9 | 10 | 3.5 |
| 100 | 90 | 30 | 9.3 | 27 | 8.2 |
| 1,000 | 1,000 | 256 | 68 | 254 | 68 |

Legend: ns per leaf of a tree of jobs with 4,096 leaves, lower is better. Every split is a `start`
and a `wait`, or a `both`. "Alone" is plain recursion.

How these compare with other ways to build a pool is in
[explorations/thread_pool](../../explorations/thread_pool/README.md).

## How it works

**A loop** is a message to each thread, in a cache line of that thread's own, and one counter that
all watch. A thread takes pieces from its own part and then from the others', and counts what it did
in its own line. The one who waits adds up the counts. Nobody takes a lock.

**A single job** goes to one thread that is looking for work, in its mailbox, so no other thread is
disturbed. If none is, it goes into the starter's own queue, where the first thread without work
finds it.

**The second half of a `both`** goes on a stack of the thread's own. Another thread that finds
nothing to do asks, and at the next `both` the lower half of the stack, which holds the largest
parts, is shared. After [Lace](https://github.com/trolando/lace), see
[ATTRIBUTIONS](../../ATTRIBUTIONS.md).

**Sleeping threads** wait at one semaphore. The caller wakes one of them, and that one wakes the
rest. Which ones wake can't be chosen, so when a loop has fewer pieces than there are threads and
some sleep, the threads look through each other's parts too.

## Files

| File or folder | What it holds |
|---|---|
| `threads.h` | includes the two below |
| `pool.h`, `.inl` | the pool, `run_pieces`, `keep_awake`, `fetch` |
| `jobs.h`, `.inl` | the typed jobs |
| `helpers/` | the messages, and how they are passed |
