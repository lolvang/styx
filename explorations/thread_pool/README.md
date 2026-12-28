# Exploration: a thread pool with typed jobs

How to hand out work to other threads so that it is pleasant to write, cheap enough for the short
loops of a physics step, and gives the same results on any number of threads.

- `pool.h`: the pool, and the jobs on top of it.
- `threads.h`: what it needs from Windows and Linux: sleeping until a value changes, and priority.
- `lines.h`: what it takes to move cache lines between two cores, without a pool.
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

**Fetching ahead.** `start_all` and `run_all` can take a function that asks for the memory a job
will read. The pool calls it for the job 4 places ahead of the one a thread is at:

```cpp
void fetch_shapes( const contact_args &a ) {
  thr::fetch( a.a, sizeof( shape ) );
  thr::fetch( a.b, sizeof( shape ) );
}

thr::run_all( me, find_contact, arguments, arena, 0, fetch_shapes );
```

## How it works

Many jobs are one group: a function, a count, and how many to take at a time. The one who opens it
writes a message to each thread, in a cache line of that thread's own:

```
pieces left | function | the call's own data | count | grain |
whose parts to look through | turn | done
```

So one trip between the cores brings a thread all it needs. It takes pieces from its own line, and
then from the others'. Last it adds what it has done to the count in its own line. The one who waits
adds up all the counts until they reach the group's total.

Nobody checks in or out, and nobody takes a lock. A piece that is taken but not yet counted keeps
the group from ending, so a message is never overwritten while somebody reads it.

**Who looks for more work.** To look through the others' lines costs as much as all the rest. In a
loop that is waited for at once, with at most one piece per thread, only the one who waits does it.
It takes what threads that sleep or are late haven't begun. With more pieces everyone looks, as
uneven work needs it.

At most 32 groups can be under way at once. Beyond that `start` does the work itself. The call's own
data is at most 32 bytes, which the jobs fill with four pointers.

## Running

```sh
python build.py explore thread-pool
```

It checks the pool first: random mixes of all calls above, jobs within jobs too, on 1 to 16 threads
that sleep at once or spin, with every result compared and every job counted, and pools that end
while their threads start or fall asleep. No faults with clang or MSVC, nor in 360,000 rounds of the
longer check (`thread-pool check`).

Clang's thread sanitizer finds nothing on Linux in 98,000 rounds on 1 to 16 threads, and does find
each of three races that were planted.

The check of ending pools is there because of a fault in the versions before this one. A thread
looked whether the pool was ending before it read the counter it sleeps on, so an end in between was
missed and the thread slept forever. With that order the check hangs within 5,000 pools.

## Results (2026-12-28, Ryzen 9 9950X3D, one half: 8 cores with 16 threads; clang, v4)

### The least it can cost

| | one line | 4 more, a chain | 4, known | 16, a chain | 16, known |
|---|---:|---:|---:|---:|---:|
| another core | 82 | 169 | 115 | 365 | 138 |
| the same core | 36 | 69 | 72 | 95 | 69 |

Legend: ns there and back between two threads, without a pool; lower is better. "More" are lines
that the first has just written and the second reads. In a chain each tells where the next is; known
are those whose addresses the second has from the start.

---

### An empty loop

| threads | still looking | the version before | with a lock | asleep |
|---:|---:|---:|---:|---:|
| 2 | 0.08 to 0.13 | 0.10 | 0.1 | 1.7 |
| 4 | 0.16 | 0.23 | 0.3 | 4.6 |
| 8 | 0.24 | 0.50 | 0.8 | 10 |
| 16 | 0.34 | 0.85 | 2.0 | 20 |

Legend: us from the call until all are done, with one empty piece per thread, median; lower is
better. A thread falls asleep when it has found nothing for 50 us. "With a lock" is the first
version of this pool. The version before this one had no lock, but a thread needed 5 lines after one
another to begin, and checked in and out of each group.

| threads | all look for more | only the one who waits |
|---:|---:|---:|
| 2 | 0.09 to 0.14 | 0.08 |
| 4 | 0.22 | 0.16 |
| 8 | 0.42 | 0.24 |
| 16 | 0.69 | 0.34 |

Legend: the same loop and unit, with this version's threads looking through the others' lines at the
end or not.

Two more steps gave nothing and were removed: a thread that watches its own line instead of the
counter all share, and asking for all lines at once before writing them.

---

### How long a loop must be

| alone, us | 2 threads | 4 | 8 | 16 | 1 piece each: 8 | 16 | before: 8 | 16 |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.35 | 1.0 | 0.8 | 0.6 | 0.4 | 1.2 | 1.0 | 0.7 | 0.4 |
| 0.6 | 0.9 | 1.2 | 1.0 | 0.7 | 1.7 | 1.6 | 1.1 | 0.7 |
| 0.95 | 1.0 | 1.6 | 1.5 | 1.0 | 2.3 | 2.3 | 1.5 | 1.3 |
| 2.3 | 1.0 | 2.1 | 2.6 | 2.2 | 3.1 | 3.7 | 2.5 | 2.3 |
| 4.8 | 1.0 | 2.4 | 3.2 | 3.8 | 3.4 | 4.7 | 3.0 | 3.7 |
| 12 | 1.2 | 2.6 | 4.2 | 6.2 | 4.5 | 4.5 to 7.7 | 4.2 | 4.2 |
| 42 | 1.7 | 3.4 | 6.4 | 11 | 6.6 | 6.6 to 12 | 6.5 | 11 |
| 200 | 1.9 | 3.8 | 7.5 | 12 to 14 | 7.4 | 7.2 to 15 | 7.4 | 14 |
| 1,000 | 2.0 | 4.0 | 7.9 | 13 to 16 | 7.9 | 7.0 to 16 | 7.9 | 16 |

Legend: speedup = time on one thread without the pool / time with it, above 1 = faster. Loops come
right after one another, with 4 pieces per thread or with 1. "Before" is the version before this
one, with 1 piece each. Means of two runs, or both where they differ much.

---

### Data the caller has just written

| states | lie | work for each | no fetch | all first | 8 ahead |
|---:|---|---|---:|---:|---:|
| 64 | spread | 3 ns | 0.4 | 0.3 | 0.4 |
| 512 | in a row | 3 ns | 0.9 to 1.5 | 0.8 | 0.6 |
| 512 | spread | 3 ns | 1.6 | 0.7 | 0.7 |
| 512 | spread | 100 ns | 7.0 | 6.1 | 6.1 |
| 4,096 | in a row | 3 ns | 2.9 | 3.4 | 2.8 |
| 4,096 | spread | 3 ns | 11 | 8.2 | 2.9 |
| 4,096 | spread | 100 ns | 54 | 52 | 47 |
| 16,384 | in a row | 3 ns | 11 | 13 | 11 |
| 16,384 | spread | 3 ns | 46 | 28 | 11 |
| 16,384 | spread | 100 ns | 219 | 202 | 186 |

Legend: us for a loop on 8 threads over 64-byte states, one piece each; lower is better. Each
state's work needs the result of the one before, so a core can't overlap the reads by itself.
Spread: one state in each KB, in no order. "All first" asks for the whole piece when it starts, "8
ahead" always for the state 8 places on. In a row with 100 ns of work all three are the same.

---

### Jobs that point to their data

| pairs | job | shapes | 1 thread | 8 | 16 |
|---:|---|---|---:|---:|---:|
| 10,000 | contact | spread | 655 -> 613 | 108 -> 108 | 56 -> 58 |
| 200,000 | contact | in a row | 648 -> 664 | 114 -> 116 | 62 -> 62 |
| 200,000 | contact | spread | 747 -> 650 | 132 -> 118 | 71 -> 65 |
| 10,000 | bounds | spread | 1.1 -> 2.4 | 0.5 -> 0.7 | 0.3 -> 0.5 |
| 200,000 | bounds | spread | 6.0 -> 11 | 2.7 -> 4.2 | 1.9 -> 3.1 |

Legend: ns per job, without fetching -> with the shapes fetched 4 jobs ahead; lower is better. A
contact is a whole collision test of two shapes. Bounds only compares the distance between them.
Spread: the pairs come in another order than their shapes. 1,000 pairs show no difference for
contacts.

---

### Contacts

| pairs | loop | 1 thread | 2 | 4 | 8 | 16 | speedup at 8, 16 |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 100 | 0.053 | 0.053 | 0.036 | 0.018 | 0.010 | 0.006 | 5.2, 8.8 |
| 1,000 | 0.57 | 0.57 | 0.35 | 0.18 | 0.10 | 0.054 | 5.9, 11 |
| 10,000 | 6.1 | 6.2 | 4.0 | 2.1 | 1.0 | 0.61 | 6.0, 10 |

Legend: ms for `run_all` over boxes and balls that touch or almost do, the fastest of 10 to 60;
lower is better. The loop is without the pool. The points have the same bits in all columns, with
both compilers.

---

### One job, and a pool in the background

To start one job that does nothing and wait for it takes 0.1 to 0.2 us with 2 threads, and 0.3 with
8 or 16, where the version before took 0.5 and 0.8. `start` itself takes at most 0.1.

| the other pool | mean | median | 1 in 100 |
|---|---:|---:|---:|
| none | 14.2 | 13.5 | 25 |
| 2 threads, normal priority | 17.4 | 16.6 | 76 |
| 2 threads, low priority | 16.4 | 16.5 | 45 |
| 2 threads, normal, and the step's high | 15.6 | 14.6 | 40 |

Legend: us per loop with 200 us of work, on 16 threads that fill all 16 CPUs, while another pool
computes; lower is better. The last column is what 1 loop in 100 exceeds. Means of two runs.

## What it shows

**The interface costs nothing that shows.** `run_all` on one thread takes as long as a plain loop.

**What costs is the trips between cores, not the message.** A trip there and back takes 80 ns, and a
loop on 2 threads takes little more. With the whole message in one line, no check in and out, and
nobody looking for work that isn't there, 16 threads need 0.34 us instead of 0.85.

**The largest step was to not look.** Reading the others' lines at the end was half of the time that
was left with 8 and 16 threads.

**A loop pays from half a microsecond**, if it is cut into one piece per thread. From 2 us all 16
threads help. With 4 pieces each it takes about twice as much work to be as good.

**One piece each is only for short, even loops.** One thread that is late then holds up all, which
halved the speed on 16 threads in some runs. From about 10 us several pieces are safer, and
`run_all` makes 8 unless told otherwise.

**Fetching ahead pays when the data is spread out and too much for the caches.** Contacts became 9
to 13 % faster with 200,000 pairs, and no faster when the shapes lie in the pairs' order or there
are few. Where each step waits for the one before it can be 4 times faster.

**Not everything first.** To ask for the whole piece at once is as good for some 64 states each, but
for large pieces it is far behind asking 8 ahead: the first lines are gone before they are used. For
states in a row it makes things worse.

**Not for tiny jobs.** Asking costs more than it saves when the jobs don't depend on each other. The
core overlaps such reads by itself, and bounds became up to twice as slow.

**Threads must not sleep between a step's loops.** Waking 8 takes 10 us instead of 1. Looking for 50
us before sleeping is as good as looking forever, as long as the loops come close together.

**Pieces shouldn't be tiny.** Below some 100 ns each, handing them out takes longer than the work.
By default a group is cut into about 8 pieces per thread.

**A part per thread is worth it.** The version before was also measured with one counter for all.
With small pieces that was 1.6 to 5 times slower, so it is gone.

**Priority helps a little.** A pool that computes makes the step's loops some 20 % slower at normal
priority, and 10 to 15 % when it has low priority or the step has high. The slowest loops are
shorter too, but vary between runs. A pool that mostly waits for a disk wasn't measured.

## Not tried

- Both halves of the processor. The shared counters then travel between the halves.
- A real solver's colours.
- ARM.
