# Exploration: a thread pool with typed jobs

How to hand out work to other threads so that it is pleasant to write, cheap enough for the short
loops of a physics step, and gives the same results on any number of threads.

- `pool.h`: the pool, and the jobs on top of it.
- `threads.h`: what it needs from Windows and Linux: sleeping until a value changes, and priority.
- `main.cpp`: the checks, then the measurements.

## The interface

A job is a function from an argument struct to a result. It can be started and waited for later, as
a promise in TypeScript, or run at once:

```cpp
cell_data load_cell( const load_args &a, thr::worker &me );

thr::pool    p( arena, options );
thr::worker &me = p.outside; // the thread that made the pool

// one job; start() doesn't block
thr::job<cell_data> j = thr::start( me, load_cell, { "a.bin", 7 }, arena );
cell_data          &c = thr::wait( me, j );

// many of one kind, with the results in the arguments' order
thr::jobs<contact>  js = thr::start_all( me, find_contact, arguments, arena );
col::slice<contact> cs = thr::wait( me, js );

// several kinds; the results are then in j and js
thr::wait_all( me, j, js );

// starts and waits
col::slice<contact> cs = thr::run_all( me, find_contact, arguments, arena );
```

The pool has threads and no types. The types belong to each call, so one pool runs jobs of any kind.

Every call says which thread asks. A job is given its own `worker`, with a scratch arena that no
other thread uses, and passes it on when it starts jobs itself.

Results lie in the arena given, which the calling thread takes room from before the jobs start. The
arena must stay as it is until they were waited for.

**Waiting helps.** C++17 can't put a function aside as `await` does, so `wait` holds its thread. It
takes pieces of what it waits for meanwhile, and of nothing else, so it can't get stuck in something
long. That is also why a job can wait for jobs of its own without the pool running out of threads.

**Several pools.** A pool has a number of threads, a time to keep looking for work before a thread
sleeps, and a priority. Work of different kinds, such as a step and loading, gets a pool each.

## How it works

Many jobs are one group: a function, a count, and how many to take at a time. Opening a group is one
write, that every thread sees.

A thread that is free writes in a cache line of its own which group it enters, and then looks
whether that is still open. The one who waits closes the group first, and then looks through the
threads' lines until none is in it. As each writes before it looks, one of them always sees the
other. So nobody takes a lock, and a group can lie on the stack of the function that waits for it.

Each thread has its own part of a group, counted in a line of its own, and takes from the others'
when it is done. A group with fewer pieces than threads has one counter for all.

At most 32 groups can be under way at once. Beyond that `start` does the work itself.

## Running

```sh
python build.py explore thread-pool
```

It checks the pool first: random mixes of all calls above, jobs within jobs too, on 1 to 16 threads
that sleep at once or spin, with every result compared and every job counted. No faults with clang
or MSVC, nor in 360,000 rounds of the longer check (`thread-pool check`). Clang's thread sanitizer
finds nothing on Linux, and does find a race that was planted.

## Results (2026-12-28, Ryzen 9 9950X3D, one half: 8 cores with 16 threads; clang, v4)

### An empty loop

| threads | threads still looking | with a lock | threads asleep |
|---:|---:|---:|---:|
| 2 | 0.1 | 0.1 | 1.6 |
| 4 | 0.2 to 0.3 | 0.3 | 4.8 |
| 8 | 0.5 | 0.8 | 10 |
| 16 | 0.9 | 2.0 | 20 |

Legend: us from the call until all are done, with one empty piece per thread, median; lower is
better. A thread falls asleep when it has found nothing for 50 us. "With a lock" is the first
version of this pool, with a locked queue and one count of the threads inside, which is no longer
here.

---

### How long a loop must be

| alone, us | 2 threads | 4 | 8 | 16 | with a lock: 4 | 8 | 16 |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 1.2 | 1.3 | 1.7 | 1.7 | 1.0 | 1.5 | 0.8 | 0.4 |
| 2.3 | 1.8 | 2.1 | 2.3 | 2.1 | 1.9 | 1.3 | 0.6 |
| 4.8 | 1.5 | 2.4 | 3.2 | 3.4 | 2.3 | 2.4 | 1.1 |
| 12 | 2.0 | 2.4 | 4.3 | 6.3 | 2.3 | 4.0 | 2.5 |
| 42 | 1.7 | 3.4 | 6.4 | 11 | 3.3 | 6.1 | 7.9 |
| 200 | 2.0 | 3.8 | 7.5 | 14 | 3.8 | 7.3 | 13 |
| 1,000 | 2.0 | 3.9 | 7.9 | 16 | 3.9 | 7.7 | 15 |

Legend: speedup = time on one thread without the pool / time with it, above 1 = faster. Loops come
right after one another. The clock moves in steps of 0.1 us, so the shortest loops are rough.

---

### One counter, or a range for each thread

| states | work | alone | counter, 1 | 8 | 64 | ranges, 1 | 8 | 64 |
|---:|---|---:|---:|---:|---:|---:|---:|---:|
| 1,000 | even | 2.3 | 16 | 2.7 | 1.1 | 4.0 | 1.2 | 0.9 |
| 1,000 | uneven | 7.0 | 19 | 3.5 | 3.8 | 4.6 | 2.2 | 3.5 |
| 20,000 | even | 2.0 | 15 | 2.4 | 0.68 | 3.5 | 0.78 | 0.41 |
| 20,000 | uneven | 7.0 | 16 | 3.0 | 1.4 | 4.2 | 1.5 | 1.3 |
| 200,000 | even | 2.6 | 18 | 2.4 | 0.61 | 3.4 | 0.78 | 0.38 |
| 200,000 | uneven | 7.3 | 19 | 3.0 | 1.3 | 4.2 | 1.6 | 1.3 |

Legend: ns per state and pass, for 20 passes over the same 128-byte states on 8 threads, taken 1, 8
or 64 at a time; lower is better. Uneven: the last tenth takes ten times as long. With ranges each
thread has its own part, the same in every pass, and takes from the others' when it is done.

---

### Contacts

| pairs | loop | 1 thread | 2 | 4 | 8 | 16 | speedup at 8, 16 |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 100 | 0.055 | 0.054 | 0.028 | 0.017 | 0.011 | 0.006 | 5.1, 9.2 |
| 1,000 | 0.57 | 0.56 | 0.40 | 0.17 | 0.11 | 0.053 | 5.3, 11 |
| 10,000 | 6.3 | 6.1 | 4.2 | 1.9 | 1.1 | 0.57 | 5.8, 11 |

Legend: ms for `run_all` over boxes and balls that touch or almost do, the fastest of 10 to 60;
lower is better. The loop is without the pool. The points have the same bits in all columns, with
both compilers.

---

### One job, and a pool in the background

To start one job that does nothing and wait for it takes 0.1 us with 2 threads, 0.4 with 8 and 0.7
with 16. `start` itself takes at most 0.2.

| the other pool | mean | median | 1 in 100 |
|---|---:|---:|---:|
| none | 14.3 | 13.6 | 23 |
| 2 threads, normal priority | 17.3 | 16.7 | 76 |
| 2 threads, low priority | 16.6 | 16.6 | 51 |
| 2 threads, normal, and the step's high | 16.9 | 16.7 | 71 |

Legend: us per loop with 200 us of work, on 16 threads that fill all 16 CPUs, while another pool
computes; lower is better. The last column is what 1 loop in 100 exceeds. With MSVC the means are
14.7, 17.8, 16.0 and 16.4.

## What it shows

**The interface costs nothing that shows.** `run_all` on one thread takes as long as a plain loop.

**What costs is threads writing to the same line.** Only one can do so at a time, so that part grows
with the threads while the work shrinks. With a line for each thread an empty loop takes half as
long on 8 and 16 threads as with a lock and shared counts.

**A loop pays from about a microsecond.** From 2 us 8 threads are as good as 4 or better, which they
weren't with the lock, and from 5 us all 16 help.

**Threads that may not join a loop are still in the way.** 4 threads of a pool of 16 give 1.5 at 2.3
us, where a pool of 4 gives 2.1. A loop of 2 us is as fast on all 16, so a limit is seldom needed.

**Threads must not sleep between a step's loops.** Waking 8 takes 10 us instead of 1. Looking for 50
us before sleeping is as good as looking forever, as long as the loops come close together.

**Pieces shouldn't be tiny.** Below some 100 ns each, handing them out takes longer than the work.
By default a group is cut into about 8 pieces per thread.

**A range per thread is worth it**, most for small pieces: 1.6 to 5 times faster than one counter
when 1 or 8 are taken at a time, and up to 1.6 times with 64. It is what `run_all` does.

**Priority helps a little.** A pool that computes makes the step's loops some 20 % slower at normal
priority and 10 to 16 % at low, and the slowest ones shorter. A pool that mostly waits for a disk
wasn't measured.

## Not tried

- Both halves of the processor. The shared counters then travel between the halves.
- A real solver's colours.
- ARM.
