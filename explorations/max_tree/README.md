# Exploration: a tree of largest values in one array

How to find every value of at least x without looking at all of them. The first use in mind is the
contacts of a physics step that closed faster than some speed, of which there may be very many, and
few that matter.

`main.cpp` compares four ways to keep the same floats, and `extend.cpp`, at the end, two additions
to what came out of it. All give the indices found, rising.

- **sweep**: the values alone, 64 compared at a time.
- **blocks**: also the largest of each 64 values, in an array that is swept first.
- **tree 8** and **tree 16**: the largest of each 8 or 16 values, then of each 8 or 16 of those, up
  to one node. 16 floats are a cache line.
- **depth 16**: tree 16 searched branch by branch. The others go level by level.

The tree is one block of memory without pointers. The levels lie after each other, and where a
node's children are follows from its own place:

```cpp
children of value i of a level = values i * W to i * W + W - 1 of the level below
```

For n values it takes n / 15 more with 16 to a node, and n / 7 with 8.

## Running

```sh
python build.py explore max-tree
python build.py explore max-tree -Dcompiler=msvc
```

It first checks every way against looking at each value, for 24 sizes from 1 to 70,001: filled in
order, built after, and with values changed one by one. All agree, at v4, v3, v1 and scalar with
both compilers.

## Results (2026-12-28, Ryzen 9 9950X3D, one core of the CCD with 32 MiB L3, clang, v4)

### Filling

| values | array | blocks | tree 8 | tree 16 | blocks, after | tree 8, after | tree 16, after |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 50,000 | 0.11 | 0.26 | 0.82 | 0.52 | 0.017 | 0.040 | 0.026 |
| 1,000,000 | 0.13 | 0.26 | 0.83 | 0.52 | 0.037 | 0.059 | 0.046 |

Legend: ns per value, lower is better. The first four append the values one by one and keep up the
levels above as they go. "After" is a pass that builds only the levels above, once all values are in
place; add it to the array's time.

A pass afterwards doesn't mind in which order the values came. Keeping the levels up while appending
is slow here because of how it is written, as the next table shows for the blocks.

---

### Writing the blocks as the values come

| values | alone | test | no branch | one | four |
|---:|---:|---:|---:|---:|---:|
| 49,984 | 0.11 | 0.22 | 0.64 | 0.16 | 0.11 |
| 999,936 | 0.13 | 0.22 | 0.64 | 0.17 | 0.13 |

Legend: ns per value, lower is better.

- **alone**: the values without anything more.
- **test**: after each value, whether it was the block's last; if so, the largest of the block.
- **no branch**: each value is compared with its block's largest, in memory.
- **one**: a loop over each block, with its largest so far in a register.
- **four**: the same with four largest, each for every fourth value, joined at the block's end.

With four, the largest of each 64 comes for free. The test after each value takes as long as the
values themselves. Taking it away by comparing in memory is worse, as each value then waits for the
one before to be written and read again.

---

### Entries that say what the value belongs to

A list of hits needs more than the speed. Here an entry is 16 bytes: the speed, the impulse and the
two bodies. The entries found are copied out.

| entries | layout | write, ns each | 10 found, us | 1 % found, us |
|---:|---|---:|---:|---:|
| 49,984 | together | 0.63 | 5.2 | 5.9 |
| 49,984 | together, blocks | 0.59 | 0.080 | 3.1 |
| 49,984 | speeds apart | 0.76 | 1.2 | 1.3 |
| 49,984 | speeds apart, blocks | 0.69 | 0.046 | 0.95 |
| 49,984 | scan_array, push | 1.66 | 0.14 | 4.1 |
| 49,984 | scan_array, push_all | 0.21 | 0.15 | 4.6 |
| 49,984 | scan_array, in blocks | 0.25 | 0.14 | 4.5 |
| 999,936 | together | 0.70 | 174 | 211 |
| 999,936 | together, blocks | 0.67 | 0.56 | 209 |
| 999,936 | speeds apart | 0.87 | 31 | 57 |
| 999,936 | speeds apart, blocks | 0.83 | 0.53 | 50 |
| 999,936 | scan_array, push | 1.72 | 0.61 | 138 |
| 999,936 | scan_array, push_all | 0.31 | 0.51 | 172 |
| 999,936 | scan_array, in blocks | 0.45 | 0.51 | 142 |

Legend: writing in ns per entry, a search in microseconds; lower is better. "Together" is one array
of whole entries. "Apart" has the speeds in an array of their own as well. "Blocks" has the largest
speed of each 64, written with four as above, and reads a block as soon as it is found.

"scan_array" is `styx::col::scan_array`, which came out of this. It is "together, blocks" with the
blocks behind pointers, so that it can grow. It was measured in a later run, and is filled one by
one, all at once, or straight into its blocks.

---

### Searching

| values | found | sweep | blocks | tree 8 | tree 16 | depth 16 |
|---:|---:|---:|---:|---:|---:|---:|
| 50,000 | 0 | 0.79 | 0.009 | 0.003 | 0.002 | 0.001 |
| 50,000 | 10 | 0.82 | 0.024 | 0.037 | 0.027 | 0.055 |
| 50,000 | 500 | 0.83 | 0.85 | 0.93 | 0.69 | 1.4 |
| 50,000 | 500, in runs of 32 | 0.92 | 0.21 | 0.27 | 0.23 | 0.30 |
| 50,000 | 5,000 | 2.1 | 2.9 | 4.8 | 3.8 | 5.3 |
| 1,000,000 | 0 | 34 | 0.26 | 0.003 | 0.002 | 0.001 |
| 1,000,000 | 10 | 33 | 0.27 | 0.047 | 0.037 | 0.098 |
| 1,000,000 | 1,000 | 35 | 2.0 | 2.9 | 2.2 | 6.1 |
| 1,000,000 | 10,000 | 36 | 43 | 20 | 15 | 27 |

Legend: microseconds per search, lower is better.

---

### Changing some values between searches

| values | changed | sweep | blocks | tree 8 | tree 16 |
|---:|---:|---:|---:|---:|---:|
| 50,000 | 10 | 0.80 | 0.11 | 0.16 | 0.12 |
| 50,000 | 500 | 0.92 | 0.45 | 1.1 | 0.63 |
| 50,000 | 5,000 | 2.1 | 3.3 | 9.6 | 4.8 |
| 1,000,000 | 10 | 34 | 2.1 | 2.9 | 2.3 |
| 1,000,000 | 10,000 | 49 | 28 | 42 | 38 |

Legend: microseconds for changing that many values one by one and then a search that finds 0.1 % of
all, lower is better.

## What it shows

**The search is sublinear, as hoped.** For 10 hits, tree 16 is 30 times faster than the sweep among
50,000 values, and 900 times among a million. From about 1 % of hits spread over the array, the
sweep is as fast at 50,000.

**Blocks of 64 are as good as the tree up to some 100,000 values** (a guess, between the sizes
measured). They build faster, change faster and are simpler. The tree wins with a million values and
few hits (0.04 against 0.27 us), as the blocks' own array is then long.

**The blocks cost nothing to keep up when written block by block**, so they pay from the first
search. Built in a pass afterwards, for 50,000 bare values, they take as long as one sweep.

**With whole entries, blocks are worth more**, as a sweep has to pass by what it doesn't compare: 65
times faster for 10 of 50,000. The speeds in an array of their own make a search with blocks
slightly faster still, but writing them takes 5 us more at that size, which is over a hundred
searches.

**Of the trees, 16 to a node is better than 8, and level by level better than branch by branch.**

At v3, v1 and scalar the sweep takes 1.1, 2.0 and 4.4 us instead of 0.8 at 50,000 values, and tree
16 takes 0.03 to 0.06.

MSVC's figures agree but for one thing: it writes whole entries faster, in 0.27 ns, and those with
blocks in 0.42. That is 7 us more for 50,000, where a search saves 4, so there the blocks pay from
the second search.

**Growing costs little.** `scan_array` finds 10 of 50,000 in 0.14 us against 0.08 with the entries
in one piece. Pushing one by one takes 1 ns more each, as every push reads the block's largest
that the last one wrote; filling whole blocks avoids that, and is faster than the loops above.

For the contacts of a step this means one array of whole entries, and one with the largest speed of
each 64. A step with that many contacts takes some 150 ms, so what counts most is that the entries
aren't the contacts themselves, of 2.4 KB each.

## Two additions to `scan_array` (2026-12-29)

`extend.cpp` tries two things that `scan_array` could also do. Its entries are 16 bytes, of which
the key is the first four, in blocks of 64.

```sh
python build.py explore max-tree-extend
python build.py explore max-tree-extend ranges
python build.py explore max-tree-extend levels
python build.py explore max-tree-extend costs
```

Every way is compared with looking at each entry. All agree, at v4, v3, v1 and scalar with clang
and MSVC.

### A range of keys, with the smallest key of each block

To find the keys from a to b, `scan_array` can only give all from a up, and the caller leaves out
those above b. There are two ways to do better: compare each key with both ends at once, and also
keep the smallest key of each block, so that blocks which lie wholly above b are skipped.

| keys | range | discard | both ends | and smallest key | blocks read | with smallest |
|---|---|---:|---:|---:|---:|---:|
| random | top 1 % | 5.6 | 3.9 | 4.0 | 48 % | 48 % |
| random | 50 to 51 % | 18.8 | 6.9 | 7.0 | 100 % | 100 % |
| random | bottom 1 % | 31.3 | 6.9 | 3.8 | 100 % | 47 % |
| random | bottom 0.02 % | 27.6 | 6.3 | 0.14 | 100 % | 1.3 % |
| patches | 90 to 91 % | 3.2 | 1.2 | 0.84 | 14 % | 7 % |
| patches | 50 to 51 % | 14.4 | 4.0 | 1.4 | 56 % | 13 % |
| rising | 50 to 51 % | 13.9 | 3.4 | 0.34 | 51 % | 2 % |
| heap | top 1 % | 1.2 | 1.0 | 1.1 | 10 % | 10 % |
| heap | 90 to 91 % | 10.5 | 6.6 | 6.7 | 95 % | 94 % |
| heap | 50 to 51 % | 19.3 | 7.1 | 7.1 | 100 % | 100 % |

Legend: microseconds per search of 50,000 entries, lower is better; clang, v4. A range is given by
the share of keys below its ends, so 1 % is 500 entries. Reading every entry takes 6.1 to 6.8.
"Patches" are 300 neighbours at a time that are much alike, "rising" are keys that grow as they
come, as times do, and "heap" is how fast the contacts of a heap in the physics layer closed, in
their order.

**Comparing with both ends at once is the gain, and needs nothing stored.** It takes a fifth
to two thirds of the time wherever many keys lie above the range.

**The smallest key helps in two cases**: for the lowest keys, and where neighbours are alike. It
doesn't help in the middle of keys that lie at random, as nearly every block of 64 then has one
below the range and one above. The contacts of the heap are like that too.

Filling takes 0.32 ns per entry with both keys, 0.28 with only the largest and 0.21 with none.
For 50,000 entries the smallest key costs 2 us per fill.

`scan_array` has both since this: `search( a, b )` compares both ends, and each block keeps its
smallest key. Finding everything from a up takes as long as before.

| entries | fill | before | with the smallest key |
|---:|---|---:|---:|
| 49,984 | push | 1.70 | 1.76 |
| 49,984 | push_all | 0.21 | 0.23 |
| 49,984 | in blocks | 0.26 | 0.28 |

Legend: ns per entry of 16 bytes, lower is better; clang, v4. It stays this close because the four
running largest and smallest keys are in one register each. As eight numbers of their own, writing
in blocks took 0.38.

---

### A second level above the blocks

The first level has the largest key of each 64 entries, as today. A second level summarises the
first: each of its keys stands for 256, 512, 1,024 or 4,096 entries. A search sweeps the second
level, then the first level's keys under those that are large enough, then the blocks.

What it adds to making the array, from `costs`:

| entries | write all | + 256 | + 512 | + 1,024 | + 4,096 | + 1,024, share |
|---:|---:|---:|---:|---:|---:|---:|
| 1,000 | 0.252 | 0.0030 | 0.0030 | 0.0020 | 0.0060 | 0.8 % |
| 5,000 | 1.36 | 0.012 | 0.0080 | 0.0070 | 0.010 | 0.5 % |
| 50,000 | 14.0 | 0.108 | 0.078 | 0.059 | 0.052 | 0.4 % |
| 200,000 | 57.2 | 0.413 | 0.281 | 0.217 | 0.169 | 0.4 % |
| 1,000,000 | 329 | 2.49 | 1.39 | 1.26 | 0.835 | 0.4 % |
| 16,000,000 | 13,147 | 32.2 | 21.9 | 16.8 | 13.4 | 0.1 % |

Legend: microseconds, lower is better; clang, v4. "Write all" is the entries and the first level,
the others what making the second level takes on top. The share is of "write all".

What it does to a search. Each search in a row finds another number of entries, from half to one
and a half of what the table says, and "any" mixes all the rows above it, as a caller doesn't know
how many there will be:

| entries | keys | found | 64 only | + 256 | + 512 | + 1,024 | + 4,096 |
|---:|---|---:|---:|---:|---:|---:|---:|
| 5,000 | random | 0 | 0.0029 | 0.0022 | 0.0019 | 0.0019 | 0.0018 |
| 5,000 | random | 10 | 0.100 | 0.103 | 0.100 | 0.103 | 0.104 |
| 5,000 | random | 100 | 0.754 | 0.738 | 0.750 | 0.756 | 0.757 |
| 5,000 | random | 1,000 | 1.26 | 1.32 | 1.37 | 1.32 | 1.32 |
| 5,000 | random | any | 0.460 | 0.455 | 0.466 | 0.462 | 0.466 |
| 50,000 | random | 0 | 0.018 | 0.0066 | 0.0043 | 0.0030 | 0.0018 |
| 50,000 | random | 10 | 0.129 | 0.133 | 0.125 | 0.121 | 0.120 |
| 50,000 | random | 100 | 1.27 | 1.21 | 1.23 | 1.28 | 1.32 |
| 50,000 | random | 1,000 | 7.99 | 7.96 | 8.65 | 8.17 | 8.18 |
| 50,000 | random | 10,000 | 15.2 | 16.3 | 16.1 | 15.3 | 15.2 |
| 50,000 | random | any | 5.14 | 5.43 | 5.41 | 5.14 | 5.07 |
| 50,000 | heap | 0 | 0.018 | 0.0066 | 0.0043 | 0.0029 | 0.0018 |
| 50,000 | heap | 10 | 0.119 | 0.121 | 0.114 | 0.108 | 0.106 |
| 50,000 | heap | 100 | 0.452 | 0.464 | 0.440 | 0.455 | 0.446 |
| 50,000 | heap | 1,000 | 2.53 | 2.63 | 2.71 | 2.66 | 2.65 |
| 50,000 | heap | 10,000 | 14.9 | 16.1 | 16.0 | 15.2 | 15.0 |
| 50,000 | heap | any | 2.05 | 2.37 | 2.43 | 2.28 | 2.23 |
| 1,000,000 | random | 0 | 0.395 | 0.108 | 0.052 | 0.027 | 0.0077 |
| 1,000,000 | random | 10 | 0.546 | 0.250 | 0.188 | 0.162 | 0.148 |
| 1,000,000 | random | 100 | 1.82 | 1.98 | 1.82 | 1.77 | 1.69 |
| 1,000,000 | random | 1,000 | 22.3 | 21.4 | 21.0 | 21.7 | 23.0 |
| 1,000,000 | random | 10,000 | 156 | 151 | 159 | 158 | 157 |
| 1,000,000 | random | any | 15.1 | 14.5 | 15.1 | 15.0 | 15.1 |
| 16,000,000 | random | 0 | 6.77 | 1.67 | 0.839 | 0.428 | 0.109 |
| 16,000,000 | random | 10 | 7.09 | 1.97 | 1.09 | 0.659 | 0.269 |
| 16,000,000 | random | 100 | 9.31 | 4.09 | 3.05 | 2.58 | 2.36 |
| 16,000,000 | random | 1,000 | 29.5 | 32.4 | 31.1 | 30.2 | 29.3 |
| 16,000,000 | random | 10,000 | 415 | 389 | 388 | 399 | 462 |
| 16,000,000 | random | any | 68.1 | 61.1 | 60.8 | 59.5 | 65.8 |

Legend: microseconds per search, lower is better; clang, v4, the mean of two runs. "Heap" are the
closing speeds of contacts, where large ones lie together.

**Making it is close to free**: 0.1 to 0.8 % of writing the entries with 1,024, less than the unrest
between two runs of the whole.

**It only speeds up searches that find little.** With nothing found, a level of 1,024 is 6 times
faster at 50,000 entries and 16 times at 16 million. From about a hundred found, reading the blocks
is nearly all of the time, and up to a million entries the level neither helps nor hurts much.

**For the contacts of a heap it makes the mixed searches slower**, 2.28 us against 2.05 at 50,000
entries with 1,024, and those that find about 1,000 by 5 %.

**What it saves is small beside the filling.** At 50,000 entries a search that finds nothing saves
0.015 us and the level takes 0.06 to make, so it is behind until the fourth search after each fill,
where a fill takes 14. At a million it is ahead from the fourth too, by 0.4 us a search against 330.

So `scan_array` stays without it. It would be a structure of its own, for a large set of things that
each have a magnitude, are known by their index and change rarely: made once, updated as single
magnitudes change, and searched often:

| entries | changed | 64 only | + 128 | + 256 | + 512 | + 1,024 | + 2,048 | + 4,096 | all |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 50,000 | 10 | 0.16 | 0.19 | 0.18 | 0.18 | 0.18 | 0.17 | 0.17 | 0.18 |
| 1,000,000 | 10 | 0.84 | 0.59 | 0.42 | 0.37 | 0.33 | 0.36 | 0.34 | 0.40 |
| 16,000,000 | 10 | 8.2 | 4.4 | 2.5 | 1.4 | 0.97 | 0.65 | 0.51 | 0.49 |
| 16,000,000 | 1,000 | 33 | 29 | 29 | 26 | 26 | 25 | 25 | 26 |

Legend: microseconds for changing so many keys at random places, one by one, and then one search
that finds 10, lower is better. From `levels`, whose search with levels is slower than
the one in `costs`.
