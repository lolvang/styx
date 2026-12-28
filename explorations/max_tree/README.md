# Exploration: a tree of largest values in one array

How to find every value of at least x without looking at all of them. The first use in mind is the
contacts of a physics step that closed faster than some speed, of which there may be very many, and
few that matter.

`main.cpp` compares four ways to keep the same floats. All give the indices found, rising.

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
