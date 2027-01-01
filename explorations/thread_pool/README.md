# Exploration: a thread pool with typed jobs

How to hand out work to other threads so that it is pleasant to write, cheap enough for the short
loops of a physics step, and gives the same results on any number of threads.

The pool in the library, [src/threads](../../src/threads/README.md), is made from what this showed;
see "The library's pool". Here everything is in namespace `trial`.

- `pool.h`: the pool, and the jobs on top of it.
- `threads.h`: what it needs from Windows and Linux: sleeping until a value changes, and priority.
- `lines.h`: what it takes to move cache lines between two cores, without a pool.
- `main.cpp`: the checks, then the measurements.
- `mail.h`, `fork.h`: two other ways to hand over work, see "Three pools compared".
- `compare.cpp`: checks and measures all three and the library's in the same scenarios.
- `calls.cpp`: Windows' own thread calls against C++'s.

## The interface

A job is a function from an argument struct to a result. It can be started and waited for later, as
a promise in TypeScript, or run at once:

```cpp
cell_data load_cell( const load_args &a, trial::worker &me );

trial::pool    p( arena, options );
trial::worker &me = p.outside; // the thread that made the pool

// one job; start() doesn't block
trial::job<cell_data> j = trial::start( me, load_cell, { "a.bin", 7 }, arena );
cell_data          &c = trial::wait( me, j );

// many of one kind, with the results in the arguments' order
trial::jobs<contact>  js = trial::start_all( me, find_contact, arguments, arena );
col::slice<contact> cs = trial::wait( me, js );

// several kinds; the results are then in j and js
trial::wait_all( me, j, js );

// starts and waits
col::slice<contact> cs = trial::run_all( me, find_contact, arguments, arena );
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

**Keeping awake.** Before a part of the program with many small jobs, wake the threads and keep them
looking for work until it is over:

```cpp
trial::keep_awake( p, true );
// many small jobs
trial::keep_awake( p, false );
```

**Fetching ahead.** `start_all` and `run_all` can take a function that asks for the memory a job
will read. The pool calls it for the job 4 places ahead of the one a thread is at:

```cpp
void fetch_shapes( const contact_args &a ) {
  trial::fetch( a.a, sizeof( shape ) );
  trial::fetch( a.b, sizeof( shape ) );
}

trial::run_all( me, find_contact, arguments, arena, 0, fetch_shapes );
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

```sh
python build.py explore thread-pools
```

The second one compares the three pools and the library's. `thread-calls` measures the system calls.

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

**Threads must not sleep between a step's loops.** Waking 8 takes 10 us instead of 1. Even when the
loops then come close together they can be slow for several ms, see "Keep awake" below.

**Pieces shouldn't be tiny.** Below some 100 ns each, handing them out takes longer than the work.
By default a group is cut into about 8 pieces per thread.

**A part per thread is worth it.** The version before was also measured with one counter for all.
With small pieces that was 1.6 to 5 times slower, so it is gone.

**Priority helps a little.** A pool that computes makes the step's loops some 20 % slower at normal
priority, and 10 to 15 % when it has low priority or the step has high. The slowest loops are
shorter too, but vary between runs. A pool that mostly waits for a disk wasn't measured.

## Three pools compared

What a survey of other pools suggested was built and measured (2026-12-28, same computer), as
options of this pool or as pools of their own:

- **today**: `pool.h`, as described above.
- **mail**: each thread has one mailbox. The giver holds free threads and writes only to those, so a
  single job goes to one thread. It is taken back if that thread hasn't begun when it is waited for.
- **fork**: a job stays with the thread that made it, which runs it as a plain call unless an idle
  thread has asked for work. Loops are cut in half in the same way.

Random loops, single jobs and trees of jobs, on 1 to 16 threads that sleep, spin or are kept awake,
show no faults with clang or MSVC. The thread sanitizer finds nothing in them, and does find a race
planted in each of the two new pools.

All tables are the means of two runs with clang. Except where they say otherwise, the threads are
kept awake.

---

### Keep awake

| alone, us | 8 threads: may sleep | kept awake | 16 threads: may sleep | kept awake |
|---:|---:|---:|---:|---:|
| 1 | 1.2 | 1.3 | 1.1 | 1.2 |
| 2 | 1.7 | 2.0 | 1.7 | 2.0 |
| 5 | 2.8 | 3.7 | 2.9 | 4.7 |
| 20 | 4.5 | 6.4 | 4.3 | 11.3 |
| 100 | 7.2 | 7.8 | 14.2 | 15.0 |

Legend: today's pool, speedup = time on one thread without the pool / time with it, above 1 =
faster. Even loops close after one another, with one piece per thread. "May sleep" is after 50 us
without work; the threads had slept before the loops began.

Few or none slept during the loops on the left. What seems to happen is that Windows puts two woken
threads on the same CPU, where one waits until the other gives way, and its piece with it. In
separate runs that lasted for up to 1,500 loops and sometimes all 3,000. With each thread tied to a
CPU of its own it was over within 500 every time. Threads that stay awake are left where they are.

| | asleep | kept awake | the call |
|---|---:|---:|---:|
| 8 threads | 10 | 0.3 | 10 |
| 16 threads | 20 | 0.4 | 20 |

Legend: us, lower is better: an empty loop after 200 us without any, and what `keep_awake` itself
takes when all threads sleep. Turning it off costs nothing that shows.

The caller's own work, computing or adding up 1 MB, was at most 2 % slower beside 15 threads that
only look for work.

---

### Loops

| | empty, us: 2 threads | 4 | 8 | 16 | 2 us alone: 8 | 16 | 20 us alone: 8 | 16 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| today | 0.09 | 0.19 | 0.23 | 0.32 | 2.0 | 2.0 | 6.4 | 11.3 |
| today, lines 128 bytes apart | 0.09 | 0.18 | 0.23 | 0.33 | 2.0 | 1.9 | 6.5 | 11.3 |
| mail | 0.10 | 0.15 | 0.24 | 0.38 | 2.1 | 1.8 | 6.4 | 10.7 |
| fork | 0.00 | 0.03 | 0.07 | 0.20 | 0.8 | 0.7 | 4.4 | 5.4 |

Legend: the first four columns are us per empty loop, lower is better. The last four are speedups of
even loops, above 1 = faster. Today and mail cut the loop into one piece per thread. The fork pool's
empty loops are fast because the caller mostly does them alone.

| | 5 us alone: 8 threads | 16 | 20 us: 8 | 16 | 100 us: 8 | 16 |
|---|---:|---:|---:|---:|---:|---:|
| today, 1 piece per thread | 1.2 | 1.9 | 1.5 | 2.4 | 1.8 | 3.0 |
| today, 4 pieces | 2.6 | 3.1 | 3.4 | 5.8 | 4.2 | 8.1 |
| mail, 4 pieces | 2.6 | 2.9 | 3.4 | 5.9 | 4.2 | 8.1 |
| fork | 1.8 | 1.8 | 2.7 | 3.4 | 4.9 | 4.9 |

Legend: speedup of loops where the last tenth of the items takes ten times as long, above 1 =
faster.

---

### A single job

| each takes, ns | alone | 2 threads: today | mail | fork | 16 threads: today | mail | fork |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 | 0 | 105 | 99 | 4 | 340 | 192 | 46 |
| 50 | 66 | 164 | 136 | 111 | 366 | 197 | 195 |
| 100 | 165 | 220 | 170 | 215 | 382 | 242 | 277 |
| 200 | 365 | 292 | 269 | 334 | 469 | 359 | 413 |
| 500 | 978 | 583 | 566 | 716 | 777 | 647 | 805 |
| 1,000 | 2,000 | 1,100 | 1,058 | 1,421 | 1,280 | 1,151 | 1,584 |

Legend: ns until both are done, when the caller hands over one job and does another as long itself;
lower is better. "Alone" is the caller doing both, without a pool.

---

### Jobs that start jobs

| | empty: 1 thread | 2 | 8 | 16 | 100 ns: 1 thread | 2 | 8 | 16 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| no pool | 2.6 | | | | 90 | | | |
| today | 6.5 | 57 | 36 | 22 | 97 | 99 | 39 | 29 |
| mail | 7.1 | 13 | 9.6 | 11 | 94 | 56 | 23 | 17 |
| fork | 5.4 | 3.4 | 2.0 | 1.6 | 94 | 52 | 14 | 8.1 |

Legend: ns per leaf in a tree with 4,096 leaves, where each split hands over one half as a job;
lower is better. The leaves do nothing, or about 100 ns of work.

---

### What each idea gave

| idea | result |
|---|---|
| lines 128 bytes apart | nothing |
| no shared bell | nothing for loops |
| a single job to one thread, which can be taken back | 0.11 to 0.17 us less on 16 threads |
| a job that stays until somebody asks | trees of jobs 3.6 times as fast as today on 16 threads |
| loops cut when somebody asks | 0.4 to 0.8 times as fast as today's, on most loops |
| keep awake | up to 2.6 times as fast, and no waking inside the section |
| each woken thread wakes two more | the caller is held for 3.3 us instead of 10 to 20 |
| one line per core | without a pool: no faster on 16 threads, slower on 8 |

**Today's way is the one to keep for loops.** Nothing beats it by more than the noise when the loop
has any work in it.

**Handing one job to one thread is worth taking over.** It then pays from about 100 ns with 2
threads and 200 with 16, against about 150 and 300 today. Today `start` writes to all threads and
wakes them all, for one job.

**The fork pool is for work that divides itself**, as building a tree. For a job beside something
long it is the worst: the job stays private until the caller forks or waits, so an idle thread that
asks too late gets nothing.

**Threads that wait shouldn't look too often.** In the fork pool each look disturbs the busy thread.
Eight pauses between looks instead of one made a single job on 16 threads several times cheaper. In
the other two pools it gave nothing clear.

**Waking in a chain frees the caller, not the threads.** The caller does the empty pieces of those
still asleep. How soon all 16 are awake wasn't measured.

## Windows' own thread calls

The pools here start their threads with `std::thread` and sleep with `WaitOnAddress`. Would other
calls be faster?

| 15 sleeping threads, woken by | the call | the first runs | all run |
|---|---:|---:|---:|
| `WaitOnAddress`, wake all | 18.4 | 18.5 | 22.0 |
| `std::condition_variable` | 18.3 | 18.3 | 21.9 |
| an address each, each wakes two more | 2.6 | 7.2 | 18.9 |
| a semaphore | 7.7 | 10.3 | 12.1 |
| a semaphore, the first wakes the rest | 1.5 | 11.7 | 15.7 |

Legend: us from the start of the call until it returns, and until the threads run; medians, lower is
better.

**A semaphore is the best way to wake many**, as one call wakes them all. When the first thread
wakes the rest, the caller goes on after 1.5 us.

**But one semaphore can't choose whom it wakes** (added 2027-01-01). A loop for 4 of 16 threads had
to wake all, and the 12 others looked for work for 50 us before they slept again. Since then each
thread of the library's pool has a semaphore of its own, and a loop wakes those with a part:

| After a sleep, pieces of 20 us | one semaphore, us | one each, us |
|---|---:|---:|
| 4 pieces, on 4 of 16 threads | 41 | 32 |
| 8 pieces, on 8 of 16 | 44 | 37 |
| 16 pieces, on all 16 | 45 | 45 |
| 64 pieces, on all 16 | 106 | 107 |

Legend: median us per loop, the mean of two runs; lower is better. The CPU time of all threads
together goes from some 740 to 240 us per loop on 4 threads.

Each thread that wakes wakes four more. With two each, waking all 16 took some 10% longer, and the
same when the first wakes all the others, as that is then a call for each.

**Starting a thread takes 70 to 85 us with all three**: `std::thread`, `_beginthreadex` and
`CreateThread`. The first two use the third.

| 20 us loops after a sleep, 16 threads | alone | beside 4 busy threads |
|---|---:|---:|
| as they come | 1.6, 2.8 | 3.6, 5.4 |
| each tied to a CPU | 2.4, 2.9 | 4.4, 22 |
| a CPU set each | 1.9, 2.8 | 3.5, 14 |
| an ideal processor each | 1.6, 2.5 | 3.7, 5.4 |
| no power saving ("high QoS") | 1.6, 2.5 | 3.6, 5.7 |
| high priority | 1.6, 2.7 | 3.6, 4.9 |

Legend: us per loop in bursts of 200, the median and what the slowest tenth of the bursts exceeds;
lower is better. Differences below about 0.5 are noise.

**Don't tell Windows where threads should run.** The hints do nothing that shows. Tying threads to
CPUs makes the slowest bursts 3 to 4 times slower as soon as something else runs.

That holds for a thread on every CPU, and for a single CPU each. With one thread per core it does
pay to tie each to its core, both CPUs of it: see `own_cores` in [the
library](../../src/threads/README.md#a-core-for-each-thread).

## The library's pool

It takes loops from `pool.h`, single jobs from `mail.h`, work that splits itself from `fork.h`, and
the semaphore. All of it runs on the same threads.

Three things are new. A job that no thread is free for goes into the starting thread's own queue.
Whoever waits helps with the jobs that the thread it waits for has started. And what never changes
in the pool has a cache line apart from what does.

| | `pool.h` | `mail.h` | `fork.h` | library |
|---|---:|---:|---:|---:|
| empty loop, us | 0.32 | 0.39 | 0.21 | 0.33 |
| empty loop, all asleep, us | 20 | 20 | 22 | 2.0 |
| one empty job, ns | 335 | 175 | 35 | 16 to 73 |
| one job of 500 ns beside the caller's own, ns | 770 | 650 | 800 | 580 |
| tree of empty jobs, ns per leaf | 21 | 11 | 1.4 | 3.7, `both` 1.8 |
| tree of 100 ns jobs, ns per leaf | 29 | 18 | 8 | 10, `both` 8 |

Legend: 16 threads that are kept awake, except in the second row; lower is better. Means of two runs
with clang. In the fork pool's empty loop and the library's empty job, the caller mostly does the
work itself before another thread gets to it.

**One shared queue was a mistake.** With it a tree of 100 ns jobs took 75 ns per leaf on 16 threads,
as all of them wrote to the same line.

**One pool is enough.** On trees the fork pool was 2 to 4 times faster than the library's for tiny
jobs, and 1.3 times for jobs of 1 us on 4 threads or more. The help of those who wait closed the
second gap: 1 us jobs on 4 threads went from 313 to 256 ns per leaf. `both` closes the first from
about 30 ns per leaf, except on 2 threads. It adds one more stack per thread rather than a pool, and
loops cost the same as without it.

**A pointer on the wrong line was the other mistake.** With the pool's pointers beside a counter
that each loop changes, an empty loop took 0.50 us instead of 0.32.

## Not tried

- Both halves of the processor. The shared counters then travel between the halves.
- A real solver's colours.
- ARM.
